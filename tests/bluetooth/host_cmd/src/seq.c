/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* A sequence of HCI commands that one operation goes through. The cases use
 * what starting a scanner takes as their example: stop it if it runs, set the
 * random address unless the controller has it, set the parameters, enable.
 * They cover the order and the leaving out of steps, the ways in which a
 * sequence ends before its last command and what is on record of the
 * controller then, that nothing gets in between the commands, two callers at
 * once, return parameters that the next step uses, responses that a step keeps
 * or ends the sequence by, a step that the controller may refuse, and a
 * caller that waits for the whole of it on a workqueue.
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_cmd_op.h"
#include "hci_core.h"

#include "driver.h"

/* The parameters of the scanner, in units of 0.625 ms, and the other ones
 * that a case gives a scanner that runs
 */
#define SCAN_INTERVAL  0x0060U
#define SCAN_WINDOW    0x0030U
#define OTHER_INTERVAL 0x0040U
#define OTHER_WINDOW   0x0020U

/* A scripted response that comes later than test_settle() returns, so that a
 * case sees the Host while it waits for it
 */
#define RSP_DELAY_MS 50U

/* The parameter byte that the first step of a sequence that reads sends,
 * which the test controller gives back
 */
#define READ_PARAM 0x77U

/* What a module that scans keeps of the controller: whether it scans, and
 * the random address that it has. The copy of the address is what the
 * controller has while the flag for it is set.
 */
enum {
	SCAN_FLAG_SCANNING,
	SCAN_FLAG_ADDR_VALID,
	SCAN_NUM_FLAGS,
};

static struct {
	ATOMIC_DEFINE(flags, SCAN_NUM_FLAGS);
	bt_addr_t ctlr_addr;
} scanner;

/* A request to scan with the parameters that it holds. It is the caller's,
 * and it is all that a request takes: the operation that goes through the
 * commands, the future that the caller waits for, and the parameters, which
 * the commands take from here when they are sent.
 */
struct scan_req {
	struct bt_hci_cmd_future cmd;
	bt_addr_t addr;
	uint16_t interval;
	uint16_t window;
};

static struct scan_req *scan_req_of(struct bt_hci_cmd_op *op)
{
	return CONTAINER_OF(op, struct scan_req, cmd.op);
}

/* For a test that has something to do while the first encoder runs */
static K_SEM_DEFINE(disable_encode_sem, 0, 1);
static K_SEM_DEFINE(disable_encode_gate, 0, 1);
static bool is_disable_encode_held;

/* The parameters cannot be changed while the controller scans */
static int scan_disable_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	struct bt_hci_cp_le_set_scan_enable *cp;

	ARG_UNUSED(op);

	if (!atomic_test_bit(scanner.flags, SCAN_FLAG_SCANNING)) {
		return BT_HCI_CMD_SKIP;
	}

	if (is_disable_encode_held) {
		is_disable_encode_held = false;
		k_sem_give(&disable_encode_sem);

		/* Only the reset of a case that has failed lets it go
		 * otherwise
		 */
		if (k_sem_take(&disable_encode_gate, K_FOREVER) != 0) {
			return -ECANCELED;
		}
	}

	cp = net_buf_add(buf, sizeof(*cp));
	cp->enable = BT_HCI_LE_SCAN_DISABLE;
	cp->filter_dup = BT_HCI_LE_SCAN_FILTER_DUP_DISABLE;

	return 0;
}

static int scan_addr_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	struct scan_req *req = scan_req_of(op);

	if (atomic_test_bit(scanner.flags, SCAN_FLAG_ADDR_VALID) &&
	    bt_addr_eq(&req->addr, &scanner.ctlr_addr)) {
		return BT_HCI_CMD_SKIP;
	}

	/* Not known to be what the controller has until it has responded */
	atomic_clear_bit(scanner.flags, SCAN_FLAG_ADDR_VALID);
	bt_addr_copy(&scanner.ctlr_addr, &req->addr);

	(void)net_buf_add_mem(buf, &req->addr, sizeof(req->addr));

	return 0;
}

static int scan_param_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	struct scan_req *req = scan_req_of(op);
	struct bt_hci_cp_le_set_scan_param *cp;

	cp = net_buf_add(buf, sizeof(*cp));
	(void)memset(cp, 0, sizeof(*cp));
	cp->scan_type = BT_HCI_LE_SCAN_PASSIVE;
	cp->interval = sys_cpu_to_le16(req->interval);
	cp->window = sys_cpu_to_le16(req->window);
	cp->addr_type = BT_HCI_OWN_ADDR_RANDOM;

	return 0;
}

static int scan_enable_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	struct bt_hci_cp_le_set_scan_enable *cp;

	ARG_UNUSED(op);

	cp = net_buf_add(buf, sizeof(*cp));
	cp->enable = BT_HCI_LE_SCAN_ENABLE;
	cp->filter_dup = BT_HCI_LE_SCAN_FILTER_DUP_ENABLE;

	return 0;
}

/* The flags follow the controller: each changes when the command that it is
 * about gets its response, wherever the sequence ends.
 */
static const struct bt_hci_cmd_state_set scan_disabled = {
	.target = scanner.flags,
	.bit = SCAN_FLAG_SCANNING,
	.val = false,
};

static const struct bt_hci_cmd_state_set scan_enabled = {
	.target = scanner.flags,
	.bit = SCAN_FLAG_SCANNING,
	.val = true,
};

static const struct bt_hci_cmd_state_set scan_addr_set = {
	.target = scanner.flags,
	.bit = SCAN_FLAG_ADDR_VALID,
	.val = true,
};

enum {
	SCAN_STEP_DISABLE,
	SCAN_STEP_ADDR,
	SCAN_STEP_PARAM,
	SCAN_STEP_ENABLE,
};

/* Starting the scanner and giving a running one other parameters are the
 * same sequence: each step sends what is missing when it is its turn.
 */
static const struct bt_hci_cmd_step scan_start_steps[] = {
	[SCAN_STEP_DISABLE] = {
		.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
		.encode = scan_disable_encode,
		.state = &scan_disabled,
	},
	[SCAN_STEP_ADDR] = {
		.opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS,
		.encode = scan_addr_encode,
		.state = &scan_addr_set,
	},
	[SCAN_STEP_PARAM] = {
		.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		.encode = scan_param_encode,
	},
	[SCAN_STEP_ENABLE] = {
		.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
		.encode = scan_enable_encode,
		.state = &scan_enabled,
	},
};

static const struct bt_hci_cmd_seq scan_start_seq = BT_HCI_CMD_SEQ_INIT(scan_start_steps, NULL);

/* Start scanning without waiting for it. The parameters are taken over into
 * the request before the call returns, and the future of the request resolves
 * once the controller has responded to the last command, or the one that
 * failed.
 */
static int scan_start_async(struct scan_req *req, const bt_addr_t *addr, uint16_t interval,
			    uint16_t window)
{
	if (bt_hci_cmd_op_is_pending(&req->cmd.op)) {
		return -EBUSY;
	}

	bt_addr_copy(&req->addr, addr);
	req->interval = interval;
	req->window = window;

	return bt_hci_cmd_send_seq_future(&req->cmd, &scan_start_seq);
}

/* The same for a caller that waits: one call, one result, and nothing of the
 * request outlives the call. It returns what a function that sends the
 * commands one by one with bt_hci_cmd_send_sync() returns.
 */
static int scan_start(const bt_addr_t *addr, uint16_t interval, uint16_t window)
{
	struct scan_req req = {0};
	int err;

	err = scan_start_async(&req, addr, interval, window);
	if (err != 0) {
		return err;
	}

	return bt_hci_cmd_wait(&req.cmd);
}

static const bt_addr_t addr_a = {{0x01, 0x02, 0x03, 0x04, 0x05, 0x06}};
static const bt_addr_t addr_b = {{0x11, 0x12, 0x13, 0x14, 0x15, 0x16}};

/* The commands of the sequences among what the controller has been given */
static bool is_seq_cmd(uint16_t opcode)
{
	return opcode == BT_HCI_OP_LE_SET_RANDOM_ADDRESS || opcode == BT_HCI_OP_LE_SET_SCAN_PARAM ||
	       opcode == BT_HCI_OP_LE_SET_SCAN_ENABLE || opcode == BT_HCI_OP_READ_BD_ADDR ||
	       opcode == TEST_OPCODE;
}

static void expect_sent(const uint16_t *opcodes, size_t count)
{
	size_t found = 0U;

	zassert_true(test_log_len <= ARRAY_SIZE(test_log), "More commands than the log holds");

	for (unsigned int idx = 0U; idx < test_log_len; idx++) {
		if (!is_seq_cmd(test_log[idx])) {
			continue;
		}

		zassert_true(found < count, "Command 0x%04x was not expected", test_log[idx]);
		zassert_equal(test_log[idx], opcodes[found], "Command %zu is 0x%04x, not 0x%04x",
			      found, test_log[idx], opcodes[found]);
		found++;
	}

	zassert_equal(found, count, "%zu commands, not %zu", found, count);
}

#define EXPECT_SENT(...)                                                                           \
	do {                                                                                       \
		static const uint16_t expected[] = {__VA_ARGS__};                                  \
												   \
		expect_sent(expected, ARRAY_SIZE(expected));                                       \
	} while (false)

/* A request for the cases that look at how far it got */
static struct scan_req request;

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	test_driver_reset();

	if (!bt_is_ready()) {
		zassert_ok(bt_enable(NULL), "Bluetooth init failed");
	}

	(void)memset(&scanner, 0, sizeof(scanner));
	(void)memset(&request, 0, sizeof(request));
	is_disable_encode_held = false;
	k_sem_reset(&disable_encode_sem);
	k_sem_reset(&disable_encode_gate);
	test_log_len = 0U;
}

/* Callers of the cases that have more than one, on stacks of their own. They
 * run below the test thread, which is cooperative, so a caller runs while the
 * case waits.
 */
#define CALLER_MAX        2U
#define CALLER_STACK_SIZE 2048U
#define CALLER_PRIO       K_PRIO_PREEMPT(1)

static K_THREAD_STACK_ARRAY_DEFINE(caller_stacks, CALLER_MAX, CALLER_STACK_SIZE);
static struct k_thread caller_threads[CALLER_MAX];
static int caller_err[CALLER_MAX];

/* How many of the callers a case has started */
static size_t caller_cnt;

static void caller_start(uintptr_t idx, k_thread_entry_t entry)
{
	(void)k_thread_create(&caller_threads[idx], caller_stacks[idx],
			      K_THREAD_STACK_SIZEOF(caller_stacks[idx]), entry, (void *)idx, NULL,
			      NULL, CALLER_PRIO, 0, K_NO_WAIT);
	caller_cnt = MAX(caller_cnt, idx + 1U);
}

static void after(void *fixture)
{
	ARG_UNUSED(fixture);

	/* An encoder that a case holds lets go, and the disable ends what is
	 * on its way, which lets the callers of a case that failed return.
	 * Some cases disable on their own.
	 */
	is_disable_encode_held = false;
	k_sem_give(&disable_encode_gate);
	test_cmd_bufs_release();
	if (bt_is_ready()) {
		test_driver_release();
		zassert_ok(bt_disable(), "Bluetooth disable failed");
	}

	test_driver_reset();

	for (size_t idx = 0U; idx < caller_cnt; idx++) {
		zassert_ok(k_thread_join(&caller_threads[idx], TEST_TIMEOUT),
			   "Caller %zu did not return", idx);
	}

	caller_cnt = 0U;
}

ZTEST_SUITE(cmd_seq, test_with_reset, NULL, before, after, NULL);

static bool scanning(void)
{
	return atomic_test_bit(scanner.flags, SCAN_FLAG_SCANNING);
}

/* The address that the controller has according to the record of it */
static bool ctlr_has(const bt_addr_t *addr)
{
	return atomic_test_bit(scanner.flags, SCAN_FLAG_ADDR_VALID) &&
	       bt_addr_eq(&scanner.ctlr_addr, addr);
}

static void recover(void)
{
	zassert_ok(bt_disable(), "Bluetooth disable failed");
	test_driver_reset();
	zassert_ok(bt_enable(NULL), "Bluetooth init failed");
}

/* The commands that are needed, in order, and one result at the end */
static ZTEST(cmd_seq, test_all_steps)
{
	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");

	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
	zassert_true(ctlr_has(&addr_a), "The address is not on record");
}

/* Each step decides when it is its turn whether it has something to send:
 * for a scanner that runs, the same sequence stops it first and leaves the
 * address out, which the controller has.
 */
static ZTEST(cmd_seq, test_steps_by_state)
{
	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	test_log_len = 0U;

	zassert_ok(scan_start(&addr_a, OTHER_INTERVAL, OTHER_WINDOW),
		   "Scanning did not start again");

	EXPECT_SENT(BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
}

/* A command that the controller refuses ends the sequence there. The caller
 * learns which one it was, and what the commands before it have changed
 * stays recorded: the scanner is off, and the controller has the new address.
 */
static ZTEST(cmd_seq, test_step_fails)
{
	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	test_log_len = 0U;

	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_other.status = BT_HCI_ERR_CMD_DISALLOWED;

	zassert_ok(scan_start_async(&request, &addr_b, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");

	EXPECT_SENT(BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_LE_SET_RANDOM_ADDRESS,
		    BT_HCI_OP_LE_SET_SCAN_PARAM);
	zassert_equal(request.cmd.result, BT_HCI_ERR_CMD_DISALLOWED, "The result is %d",
		      request.cmd.result);
	zassert_equal(bt_hci_cmd_wait(&request.cmd), -EACCES,
		      "A refused command was not reported");
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), SCAN_STEP_PARAM,
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_false(scanning(), "Scanning although it was stopped");
	zassert_true(ctlr_has(&addr_b), "The address is not on record");
}

/* A command that the driver does not take ends the sequence as well, and
 * the next one is not held up by it.
 */
static ZTEST(cmd_seq, test_send_fails)
{
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_other.send_err = -ENODEV;

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, -EIO, "The result is %d", request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), SCAN_STEP_PARAM,
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_true(ctlr_has(&addr_a), "The address is not on record");
	zassert_false(scanning(), "Scanning without the command for it");

	test_other.send_err = 0;

	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
}

/* A command that gets no response ends the sequence when the command
 * deadline passes. What the commands before it have changed is on record,
 * and after a restart of the Host a sequence goes through again.
 */
static ZTEST(cmd_seq, test_not_answered)
{
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_other.delay = K_FOREVER;

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_PAST_DEADLINE),
		   "The sequence did not complete");
	zassert_equal(request.cmd.result, -ETIMEDOUT, "The result is %d",
		      request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), SCAN_STEP_PARAM,
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_true(ctlr_has(&addr_a), "The address is not on record");

	/* The next sequence is not held up by what is left of this one */
	recover();
	(void)memset(&scanner, 0, sizeof(scanner));
	test_log_len = 0U;

	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
}

/* bt_disable() resets the controller with a command like any other, which
 * does not get in between either: a sequence that is on its way is finished
 * first.
 */
static ZTEST(cmd_seq, test_finished_before_disable)
{
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.delay = K_MSEC(RSP_DELAY_MS);

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	zassert_ok(bt_disable(), "Bluetooth disable failed");

	zassert_ok(test_future_wait(&request.cmd, K_NO_WAIT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_equal(test_log[3], BT_HCI_OP_RESET, "Command 0x%04x followed the sequence",
		      test_log[3]);
}

static K_SEM_DEFINE(competitor_done, 0, 1);
static int competitor_err;

static void competitor_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	competitor_err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_BD_ADDR, NULL, NULL);
	k_sem_give(&competitor_done);
}

static K_WORK_DEFINE(competitor_work, competitor_handler);

/* Nothing gets in between the commands of a sequence: a synchronous command
 * that was queued while the first one was outstanding is sent after the last
 * one. Its sender is on the system workqueue.
 */
static ZTEST(cmd_seq, test_not_interrupted)
{
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.delay = K_FOREVER;

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	k_sem_reset(&competitor_done);
	zassert_true(k_work_submit(&competitor_work) >= 0, "Starting the other sender failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	test_cmd_respond(&test_other);

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_ok(k_sem_take(&competitor_done, TEST_TIMEOUT), "The other sender did not finish");
	zassert_ok(competitor_err, "The other command failed");

	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_READ_BD_ADDR);
}

/* An encoder runs without the lock of the command queue, so a command can be
 * queued while the first command of a sequence is being encoded. It is sent
 * after the sequence, as the queue was empty when the sequence got its turn.
 */
static ZTEST(cmd_seq, test_queued_while_encoding)
{
	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	test_log_len = 0U;

	is_disable_encode_held = true;
	zassert_ok(scan_start_async(&request, &addr_a, OTHER_INTERVAL, OTHER_WINDOW),
		   "Starting failed");
	zassert_ok(k_sem_take(&disable_encode_sem, TEST_TIMEOUT), "The encoder did not run");

	k_sem_reset(&competitor_done);
	zassert_true(k_work_submit(&competitor_work) >= 0, "Starting the other sender failed");
	test_settle();
	zassert_equal(test_log_len, 0U, "A command was sent under the encoder");

	k_sem_give(&disable_encode_gate);

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_ok(k_sem_take(&competitor_done, TEST_TIMEOUT), "The other sender did not finish");
	zassert_ok(competitor_err, "The other command failed");

	EXPECT_SENT(BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_READ_BD_ADDR);
}

/* A sequence that is given up lets go of what it has held back. The
 * controller keeps the buffer of the command that it has responded to, the
 * sender behind the sequence has a buffer for its command, and the test takes
 * what else the pool has: nothing is left for the next command of the
 * sequence, the command deadline gives the sequence up, and the other command
 * is sent.
 */
static ZTEST(cmd_seq, test_given_up_lets_go)
{
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.delay = K_FOREVER;
	test_other.keep = true;

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();

	k_sem_reset(&competitor_done);
	zassert_true(k_work_submit(&competitor_work) >= 0, "Starting the other sender failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	zassert_true(test_cmd_bufs_hold() > 0U, "No command buffer was free");

	test_cmd_respond(&test_other);

	zassert_ok(test_future_wait(&request.cmd, TEST_PAST_DEADLINE),
		   "The sequence was not given up");
	zassert_equal(request.cmd.result, -ENOBUFS, "The result is %d",
		      request.cmd.result);
	zassert_ok(k_sem_take(&competitor_done, TEST_TIMEOUT),
		   "The other sender is still held back");
	zassert_ok(competitor_err, "The other command failed");

	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_READ_BD_ADDR);
}

/* Two callers at once: each has its request on its own stack, and the
 * sequences go one after the other. The second one finds the scanner as the
 * first one left it.
 */
static void caller_entry(void *p1, void *p2, void *p3)
{
	uintptr_t idx = (uintptr_t)p1;

	ARGS_UNUSED(p2, p3);

	caller_err[idx] = scan_start(&addr_a, (idx == 0U) ? SCAN_INTERVAL : OTHER_INTERVAL,
				     OTHER_WINDOW);
}

static ZTEST(cmd_seq, test_two_callers)
{
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.delay = K_FOREVER;

	for (uintptr_t idx = 0U; idx < ARRAY_SIZE(caller_threads); idx++) {
		caller_err[idx] = -EINPROGRESS;
		caller_start(idx, caller_entry);

		/* The first caller is to have sent its first command, and the
		 * second one to have queued its sequence, before the next
		 * step
		 */
		test_settle();
	}

	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);
	test_cmd_respond(&test_other);

	ARRAY_FOR_EACH(caller_threads, idx) {
		zassert_ok(k_thread_join(&caller_threads[idx], TEST_TIMEOUT),
			   "Caller %zu did not return", idx);
		zassert_ok(caller_err[idx], "Caller %zu failed", idx);
	}

	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_LE_SET_SCAN_ENABLE,
		    BT_HCI_OP_LE_SET_SCAN_PARAM, BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
}

static int blocker_err;

static void blocker_entry(void *p1, void *p2, void *p3)
{
	ARGS_UNUSED(p1, p2, p3);

	blocker_err = bt_hci_cmd_send_sync(TEST_OPCODE, NULL, NULL);
}

/* The steps decide by what they find when the sequence starts, which is when
 * no command is ahead of it, not when it is queued: the address that the
 * controller gets while another command is outstanding is left out.
 */
static ZTEST(cmd_seq, test_starts_when_nothing_is_ahead)
{
	test_cmd.delay = K_FOREVER;

	blocker_err = -EINPROGRESS;
	caller_start(0U, blocker_entry);
	test_settle();
	EXPECT_SENT(TEST_OPCODE);

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(TEST_OPCODE);

	bt_addr_copy(&scanner.ctlr_addr, &addr_a);
	atomic_set_bit(scanner.flags, SCAN_FLAG_ADDR_VALID);
	test_cmd_respond(&test_cmd);

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_ok(k_thread_join(&caller_threads[0], TEST_TIMEOUT), "The other sender is stuck");
	zassert_ok(blocker_err, "The other command failed");

	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_LE_SET_SCAN_PARAM, BT_HCI_OP_LE_SET_SCAN_ENABLE);
}

static int late_err;

static void late_entry(void *p1, void *p2, void *p3)
{
	ARGS_UNUSED(p1, p2, p3);

	late_err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_BD_ADDR, NULL, NULL);
}

/* A sequence waits for the command that is queued when it becomes the next
 * operation, and not for one that is queued later: senders that keep the
 * command queue filled do not keep a sequence from starting.
 */
static ZTEST(cmd_seq, test_not_held_up_by_later_command)
{
	test_cmd.delay = K_FOREVER;

	blocker_err = -EINPROGRESS;
	caller_start(0U, blocker_entry);
	test_settle();
	zassert_ok(bt_hci_cmd_send(BT_HCI_OP_READ_BD_ADDR, NULL),
		   "Queuing the command ahead failed");

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();

	late_err = -EINPROGRESS;
	caller_start(1U, late_entry);
	test_settle();
	EXPECT_SENT(TEST_OPCODE);

	test_cmd_respond(&test_cmd);

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_ok(k_thread_join(&caller_threads[0], TEST_TIMEOUT), "The first sender is stuck");
	zassert_ok(k_thread_join(&caller_threads[1], TEST_TIMEOUT), "The later sender is stuck");
	zassert_ok(late_err, "The later command failed");

	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_READ_BD_ADDR, BT_HCI_OP_LE_SET_RANDOM_ADDRESS,
		    BT_HCI_OP_LE_SET_SCAN_PARAM, BT_HCI_OP_LE_SET_SCAN_ENABLE,
		    BT_HCI_OP_READ_BD_ADDR);
}

/* A sequence that is between two of its commands gets the command buffer that
 * is freed next, also when a thread waits for a buffer and the buffer that was
 * freed before it went to the sequence: nothing else is sent until the
 * sequence has completed, so the thread could not send its command either.
 */
static ZTEST(cmd_seq, test_gets_buffer_before_waiting_thread)
{
	test_cmd.delay = K_FOREVER;
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.delay = K_FOREVER;

	blocker_err = -EINPROGRESS;
	caller_start(0U, blocker_entry);
	test_settle();

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	zassert_true(test_cmd_bufs_hold() > 0U, "No command buffer was free");

	/* The buffer of the command ahead goes to the first command of the sequence */
	test_cmd_respond(&test_cmd);
	zassert_ok(k_thread_join(&caller_threads[0], TEST_TIMEOUT), "The first sender is stuck");
	test_settle();
	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	/* Waits for a command buffer */
	late_err = -EINPROGRESS;
	caller_start(1U, late_entry);
	test_settle();

	test_cmd_respond(&test_other);

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_ok(k_thread_join(&caller_threads[1], TEST_TIMEOUT), "The waiting sender is stuck");
	zassert_ok(late_err, "The command of the waiting sender failed");

	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_READ_BD_ADDR);
}

static int disable_err;

static void disable_entry(void *p1, void *p2, void *p3)
{
	ARGS_UNUSED(p1, p2, p3);

	disable_err = bt_disable();
}

/* bt_disable() ends a sequence that has not started: none of its commands
 * follows the reset of the controller. The caller of bt_disable() is a
 * thread that the TX processor preempts, so the TX processor runs between
 * the response to the reset and the rest of bt_disable().
 */
static ZTEST(cmd_seq, test_not_started_after_disable)
{
	test_cmd.delay = K_MSEC(RSP_DELAY_MS);

	blocker_err = -EINPROGRESS;
	caller_start(0U, blocker_entry);
	test_settle();

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();

	disable_err = -EINPROGRESS;
	caller_start(1U, disable_entry);
	zassert_ok(k_thread_join(&caller_threads[1], TEST_TIMEOUT), "bt_disable() is stuck");
	zassert_ok(disable_err, "Bluetooth disable failed");

	zassert_ok(test_future_wait(&request.cmd, K_NO_WAIT), "The sequence was not handed back");
	zassert_equal(request.cmd.result, -EHOSTDOWN, "The result is %d",
		      request.cmd.result);
	zassert_ok(k_thread_join(&caller_threads[0], TEST_TIMEOUT), "The other sender is stuck");
	zassert_ok(blocker_err, "The other command failed");
	EXPECT_SENT(TEST_OPCODE);
}

/* bt_disable() gets the command buffer that is freed while it holds back the
 * operations. The controller has one command, the test takes what else the
 * pool has, and a sequence and the reset of bt_disable() both wait for a
 * buffer: the buffer of the first command goes to the reset, and bt_disable()
 * ends the sequence.
 */
static ZTEST(cmd_seq, test_disable_gets_freed_buffer)
{
	test_cmd.delay = K_FOREVER;

	blocker_err = -EINPROGRESS;
	caller_start(0U, blocker_entry);
	test_settle();
	EXPECT_SENT(TEST_OPCODE);

	(void)test_cmd_bufs_hold();

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();

	disable_err = -EINPROGRESS;
	caller_start(1U, disable_entry);
	test_settle();

	test_cmd_respond(&test_cmd);

	zassert_ok(k_thread_join(&caller_threads[1], TEST_TIMEOUT), "bt_disable() is stuck");
	zexpect_ok(disable_err, "Bluetooth disable failed");
	zassert_ok(test_future_wait(&request.cmd, K_NO_WAIT), "The sequence was not handed back");
	zexpect_equal(request.cmd.result, -EHOSTDOWN, "The result is %d",
		      request.cmd.result);
	zassert_ok(k_thread_join(&caller_threads[0], TEST_TIMEOUT), "The other sender is stuck");
	zexpect_ok(blocker_err, "The other command failed");
	EXPECT_SENT(TEST_OPCODE);
}

/* The handler of the response to the command ahead keeps that the controller
 * has the address. It lets the TX processor run before it does, as a second
 * CPU would, or a driver thread that the TX processor preempts.
 */
static int addr_kept_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp)
{
	ARGS_UNUSED(op, rp);

	bt_tx_irq_raise();
	/* The TX processor runs here, with the response half applied */
	test_settle();

	bt_addr_copy(&scanner.ctlr_addr, &addr_a);
	atomic_set_bit(scanner.flags, SCAN_FLAG_ADDR_VALID);

	return 0;
}

/* Nothing is ahead of a sequence either while the response to the command
 * before it is being handled: the steps find what that response changes.
 */
static ZTEST(cmd_seq, test_starts_after_response)
{
	static const struct bt_hci_cmd_desc ahead_cmd = {
		.opcode = TEST_OPCODE,
		.rsp = addr_kept_rsp,
	};
	struct bt_hci_cmd_future ahead = { 0 };

	test_cmd.delay = K_FOREVER;

	zassert_ok(bt_hci_cmd_send_future(&ahead, &ahead_cmd), "Sending failed");
	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(TEST_OPCODE);

	test_cmd_respond(&test_cmd);

	zassert_ok(bt_hci_cmd_wait(&ahead), "The command ahead failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);

	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_LE_SET_SCAN_PARAM, BT_HCI_OP_LE_SET_SCAN_ENABLE);
}

static K_SEM_DEFINE(workq_done, 0, 1);
static int workq_err;

static void workq_start_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	workq_err = scan_start(&addr_b, SCAN_INTERVAL, SCAN_WINDOW);
	k_sem_give(&workq_done);
}

static K_WORK_DEFINE(workq_start_work, workq_start_handler);

/* The whole sequence can be waited for on the Bluetooth workqueue, as a
 * single synchronous command can: nothing between its commands needs that
 * queue. The controller takes its time over the parameters.
 */
static ZTEST(cmd_seq, test_waited_for_on_bluetooth_workqueue)
{
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_other.delay = K_MSEC(RSP_DELAY_MS);

	k_sem_reset(&workq_done);
	zassert_true(bt_work_submit(&workq_start_work) >= 0, "Submitting work failed");
	zassert_ok(k_sem_take(&workq_done, TEST_TIMEOUT), "The work item did not finish");
	zassert_ok(workq_err, "Scanning did not start");

	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
}

/* A sequence that reads and then writes: the handler of the first step keeps
 * what the controller responded with, which the encoder of the second finds.
 */
#define READ_RP_LEN 2U

struct read_obj {
	struct bt_hci_cmd_future cmd;
	/* What the test controller gives back of the first parameter byte */
	uint8_t kept;
};

static struct read_obj read_write;

static int read_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	ARG_UNUSED(op);

	(void)net_buf_add_u8(buf, READ_PARAM);

	return 0;
}

static int read_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp)
{
	if (rp->len < 1U + READ_RP_LEN) {
		return -EMSGSIZE;
	}

	/* The first byte is the status */
	CONTAINER_OF(op, struct read_obj, cmd.op)->kept = rp->data[1];

	return 0;
}

static int write_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	(void)net_buf_add_u8(buf, CONTAINER_OF(op, struct read_obj, cmd.op)->kept + 1U);

	return 0;
}

static const struct bt_hci_cmd_step read_write_steps[] = {
	{
		.opcode = TEST_OPCODE,
		.encode = read_encode,
		.rsp = read_rsp,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		.encode = write_encode,
	},
};

static const struct bt_hci_cmd_seq read_write_seq = BT_HCI_CMD_SEQ_INIT(read_write_steps, NULL);

static ZTEST(cmd_seq, test_read_then_write)
{
	/* The test command gives back the first parameter byte that it got */
	test_cmd.rp_len = READ_RP_LEN;
	test_cmd.echo = true;
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;

	(void)memset(&read_write, 0, sizeof(read_write));
	zassert_ok(bt_hci_cmd_send_seq_future(&read_write.cmd, &read_write_seq),
		   "Sending the sequence failed");
	zassert_ok(test_future_wait(&read_write.cmd, TEST_TIMEOUT),
		   "The sequence did not complete");
	zassert_equal(read_write.cmd.result, 0, "The result is %d", read_write.cmd.result);

	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_LE_SET_SCAN_PARAM);
	zassert_equal(test_other_params[0], READ_PARAM + 1U, "The second command was given 0x%02x",
		      test_other_params[0]);
}

/* A response with fewer return parameters than the step states ends the
 * sequence there, and the handler of the step is not called.
 */
static ZTEST(cmd_seq, test_short_response)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = TEST_OPCODE,
			.encode = read_encode,
			.rsp = read_rsp,
			.rp_len = 1U + READ_RP_LEN + 1U,
		},
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
			.encode = write_encode,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);

	test_cmd.rp_len = READ_RP_LEN;
	test_cmd.echo = true;

	(void)memset(&read_write, 0, sizeof(read_write));
	zassert_ok(bt_hci_cmd_send_seq_future(&read_write.cmd, &seq),
		   "Sending the sequence failed");
	zassert_ok(test_future_wait(&read_write.cmd, TEST_TIMEOUT),
		   "The sequence did not complete");
	zexpect_equal(read_write.cmd.result, -EMSGSIZE, "The result is %d",
		      read_write.cmd.result);
	zexpect_equal(read_write.kept, 0U, "The handler was called");

	EXPECT_SENT(TEST_OPCODE);
}

/* A sequence whose steps all have nothing to send completes at once, without
 * a command: stopping a scanner that does not run.
 */
static ZTEST(cmd_seq, test_nothing_to_send)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
			.encode = scan_disable_encode,
			.state = &scan_disabled,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);

	zassert_ok(bt_hci_cmd_send_seq_future(&request.cmd, &seq), "Sending failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_equal(test_log_len, 0U, "The controller got %u commands", test_log_len);
}

/* A cancel between two commands ends the sequence there: the command that it
 * was at is not sent, and the ones before it stay done. The controller gives
 * no credit with its response to the first command, which is what holds the
 * second one back.
 */
static ZTEST(cmd_seq, test_canceled_between_steps)
{
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.ncmd = 0U;

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	zassert_ok(bt_hci_cmd_op_cancel(&request.cmd.op), "The cancel was refused");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The future did not resolve");
	zassert_equal(request.cmd.result, -ECANCELED, "The result is %d",
		      request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), SCAN_STEP_PARAM,
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_true(ctlr_has(&addr_a), "The address is not on record");
	zassert_false(scanning(), "Scanning after a cancel");

	test_credit_grant();
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);
}

/* An encoder that is held like scan_disable_encode() and then has nothing to
 * send
 */
static int held_skip_encode(struct net_buf *buf, struct bt_hci_cmd_op *op)
{
	ARG_UNUSED(buf);
	ARG_UNUSED(op);

	k_sem_give(&disable_encode_sem);

	if (k_sem_take(&disable_encode_gate, K_FOREVER) != 0) {
		return -ECANCELED;
	}

	return BT_HCI_CMD_SKIP;
}

#if defined(CONFIG_BT_ASYNC_API)
static int unnumbered_plan(struct bt_hci_cmd_op *op, const struct bt_hci_cmd_step *step)
{
	ARG_UNUSED(op);

	return (step->plan == 0U) ? 0 : BT_HCI_CMD_SKIP;
}

/* The encoder of a step that the plan leaves out is not called */
static ZTEST(cmd_seq, test_plan)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
			.encode = held_skip_encode,
			.plan = 1U,
		},
		{
			.opcode = BT_HCI_OP_READ_BD_ADDR,
		},
	};
	static struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);

	seq.plan = unnumbered_plan;
	zassert_ok(bt_hci_cmd_send_seq_future(&request.cmd, &seq), "Sending failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	EXPECT_SENT(BT_HCI_OP_READ_BD_ADDR);
	zassert_equal(k_sem_count_get(&disable_encode_sem), 0U, "The encoder was called");
}
#endif /* CONFIG_BT_ASYNC_API */

/* A cancel while the last encoder runs comes too late when that encoder has
 * nothing to send: the sequence has got through all of its steps, which its
 * completion tells.
 */
static ZTEST(cmd_seq, test_canceled_with_nothing_left)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
			.encode = held_skip_encode,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);

	zassert_ok(bt_hci_cmd_send_seq_future(&request.cmd, &seq), "Sending failed");
	zassert_ok(k_sem_take(&disable_encode_sem, TEST_TIMEOUT), "The encoder did not run");
	zassert_equal(bt_hci_cmd_op_cancel(&request.cmd.op), -EINPROGRESS,
		      "The cancel did not find the encoder running");

	k_sem_give(&disable_encode_gate);

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), ARRAY_SIZE(steps),
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_equal(test_log_len, 0U, "The controller got %u commands", test_log_len);
}

/* The completion of a sequence through a callback, which is told once */
/* Counts beyond one, so that a second call is seen */
static K_SEM_DEFINE(seq_cb_sem, 0, 10);
static int seq_cb_result;
static uint8_t seq_cb_step;

static void seq_cb(struct bt_hci_cmd_op *op, int result)
{
	seq_cb_result = result;
	seq_cb_step = bt_hci_cmd_op_step(op);
	k_sem_give(&seq_cb_sem);
}

static ZTEST(cmd_seq, test_callback_told_once)
{
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(scan_start_steps, seq_cb);

	k_sem_reset(&seq_cb_sem);
	bt_addr_copy(&request.addr, &addr_a);

	zassert_ok(bt_hci_cmd_send_seq_cb(&request.cmd.op, &seq), "Sending the sequence failed");
	zassert_ok(k_sem_take(&seq_cb_sem, TEST_TIMEOUT), "The callback did not run");
	test_settle();

	zassert_equal(k_sem_count_get(&seq_cb_sem), 0U, "The callback ran again");
	zassert_equal(seq_cb_result, 0, "The result is %d", seq_cb_result);
	zassert_equal(seq_cb_step, ARRAY_SIZE(scan_start_steps), "Told at step %u", seq_cb_step);
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
}

/* What a command has changed is on record once the controller has responded
 * to it, also when the sequence is canceled before its next command gets its
 * turn: the controller has the address of the canceled request, so the next
 * request for the address that it had before sets that one again. The next
 * command is kept from its turn by the host lock, which it is encoded with.
 */
static ZTEST(cmd_seq, test_recorded_before_cancel)
{
	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	test_log_len = 0U;

	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.delay = K_FOREVER;

	zassert_ok(scan_start_async(&request, &addr_b, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_LE_SET_RANDOM_ADDRESS);

	bt_dev_lock();
	test_cmd_respond(&test_other);
	zassert_ok(bt_hci_cmd_op_cancel(&request.cmd.op), "The cancel was refused");
	bt_dev_unlock();

	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The future did not resolve");
	zassert_equal(request.cmd.result, -ECANCELED, "The result is %d",
		      request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), SCAN_STEP_PARAM,
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_true(ctlr_has(&addr_b), "The address is not on record");

	test_other.delay = K_NO_WAIT;

	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start again");
	EXPECT_SENT(BT_HCI_OP_LE_SET_SCAN_ENABLE, BT_HCI_OP_LE_SET_RANDOM_ADDRESS,
		    BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(ctlr_has(&addr_a), "The address is not on record");
}

/* The handler of a step can end the sequence with a result of its own, for an
 * response that makes the rest pointless. The controller has done what the
 * command asked for all the same, which is on record.
 */
static int refuse_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp)
{
	ARGS_UNUSED(op, rp);

	return -ENODEV;
}

static ZTEST(cmd_seq, test_step_ends_sequence)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = TEST_OPCODE,
			.state = &scan_enabled,
			.rsp = refuse_rsp,
		},
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);
	static struct bt_hci_cmd_future req;

	zassert_ok(bt_hci_cmd_send_seq_future(&req, &seq), "Sending the sequence failed");
	zassert_ok(test_future_wait(&req, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(req.result, -ENODEV, "The result is %d", req.result);
	zassert_equal(bt_hci_cmd_op_step(&req.op), 0U, "The sequence stopped at step %u",
		      bt_hci_cmd_op_step(&req.op));
	zassert_true(scanning(), "What the command did is not on record");
	EXPECT_SENT(TEST_OPCODE);
}

/* A sequence that has nothing to send gives its callback success, also when
 * the operation was used for a command that failed before.
 */
static ZTEST(cmd_seq, test_nothing_to_send_after_failure)
{
	static const struct bt_hci_cmd_seq failing = BT_HCI_CMD_SEQ_INIT(scan_start_steps, seq_cb);
	static const struct bt_hci_cmd_step stop_steps[] = {
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
			.encode = scan_disable_encode,
			.state = &scan_disabled,
		},
	};
	static const struct bt_hci_cmd_seq stop = BT_HCI_CMD_SEQ_INIT(stop_steps, seq_cb);

	k_sem_reset(&seq_cb_sem);
	bt_addr_copy(&request.addr, &addr_a);
	test_other_opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS;
	test_other.status = BT_HCI_ERR_CMD_DISALLOWED;

	zassert_ok(bt_hci_cmd_send_seq_cb(&request.cmd.op, &failing),
		   "Sending the sequence failed");
	zassert_ok(k_sem_take(&seq_cb_sem, TEST_TIMEOUT), "The callback did not run");
	zassert_equal(seq_cb_result, BT_HCI_ERR_CMD_DISALLOWED, "The result is %d", seq_cb_result);

	zassert_ok(bt_hci_cmd_send_seq_cb(&request.cmd.op, &stop), "Sending the sequence failed");
	zassert_ok(k_sem_take(&seq_cb_sem, TEST_TIMEOUT), "The callback did not run");
	zassert_equal(seq_cb_result, 0, "The result is %d", seq_cb_result);
	zassert_equal(seq_cb_step, ARRAY_SIZE(stop_steps), "Told at step %u", seq_cb_step);
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS);
}

/* The callback of a sequence finds what the handler of its last step has kept
 * of the return parameters in the object of the operation.
 */
static uint8_t seq_cb_rp;

static void seq_rp_cb(struct bt_hci_cmd_op *op, int result)
{
	seq_cb_rp = CONTAINER_OF(op, struct read_obj, cmd.op)->kept;
	seq_cb(op, result);
}

static ZTEST(cmd_seq, test_callback_reads_answer)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		},
		{
			.opcode = TEST_OPCODE,
			.encode = read_encode,
			.rsp = read_rsp,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, seq_rp_cb);
	static struct read_obj read;

	/* The response to the first command is a Command Status event, which
	 * has no return parameters for a handler.
	 */
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_cmd.rp_len = READ_RP_LEN;
	test_cmd.echo = true;
	k_sem_reset(&seq_cb_sem);

	(void)memset(&read, 0, sizeof(read));
	zassert_ok(bt_hci_cmd_send_seq_cb(&read.cmd.op, &seq), "Sending the sequence failed");
	zassert_ok(k_sem_take(&seq_cb_sem, TEST_TIMEOUT), "The callback did not run");
	zassert_equal(seq_cb_result, 0, "The result is %d", seq_cb_result);
	zassert_equal(seq_cb_rp, READ_PARAM, "The callback read 0x%02x", seq_cb_rp);
}

/* What the handler of a step was told: the status, and what it kept of the
 * return parameters
 */
static uint8_t rsp_kept;
static uint16_t rsp_len;
static uint8_t rsp_status;

static int keep_answer(struct bt_hci_cmd_op *op, struct net_buf *rp)
{
	rsp_status = bt_hci_cmd_op_status(op);
	if (rsp_status != BT_HCI_ERR_SUCCESS) {
		return 0;
	}

	rsp_len = rp->len;

	/* The first byte is the status */
	rsp_kept = (rp->len > 1U) ? rp->data[1] : 0U;

	return 0;
}

/* A step whose command the controller need not support: a refusal does not
 * end the sequence, the handler is told of it, and nothing is recorded.
 */
static ZTEST(cmd_seq, test_optional_step_refused)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = TEST_OPCODE,
			.encode = read_encode,
			.state = &scan_enabled,
			.rsp = keep_answer,
			.flags = BT_HCI_CMD_STEP_OPTIONAL,
		},
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);

	test_cmd.status = BT_HCI_ERR_UNKNOWN_CMD;
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	rsp_kept = 0U;
	rsp_len = 0U;
	rsp_status = BT_HCI_ERR_SUCCESS;

	zassert_ok(bt_hci_cmd_send_seq_future(&request.cmd, &seq), "Sending the sequence failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zassert_equal(request.cmd.result, 0, "The result is %d", request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), ARRAY_SIZE(steps),
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_equal(rsp_status, BT_HCI_ERR_UNKNOWN_CMD, "The handler was told 0x%02x",
		      rsp_status);
	zassert_equal(rsp_len, 0U, "The handler kept return parameters");
	zassert_false(scanning(), "A refused command is on record");
	EXPECT_SENT(TEST_OPCODE, BT_HCI_OP_LE_SET_SCAN_PARAM);
}

/* A refusal of the last command that a sequence sends is not its result
 * either, also for a callback, which is told the result as the operation
 * keeps it
 */
static ZTEST(cmd_seq, test_optional_step_refused_last)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		},
		{
			.opcode = TEST_OPCODE,
			.encode = read_encode,
			.rsp = keep_answer,
			.flags = BT_HCI_CMD_STEP_OPTIONAL,
		},
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,
			.encode = scan_disable_encode,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, seq_cb);

	test_cmd.status = BT_HCI_ERR_UNKNOWN_CMD;
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	rsp_status = BT_HCI_ERR_SUCCESS;
	k_sem_reset(&seq_cb_sem);

	/* The last step has nothing to send: the scanner does not run */
	zassert_ok(bt_hci_cmd_send_seq_cb(&request.cmd.op, &seq), "Sending the sequence failed");
	zassert_ok(k_sem_take(&seq_cb_sem, TEST_TIMEOUT), "The callback did not run");
	zassert_equal(seq_cb_result, 0, "The result is %d", seq_cb_result);
	zassert_equal(seq_cb_step, ARRAY_SIZE(steps), "Told at step %u", seq_cb_step);
	zassert_equal(rsp_status, BT_HCI_ERR_UNKNOWN_CMD, "The handler was told 0x%02x",
		      rsp_status);
	EXPECT_SENT(BT_HCI_OP_LE_SET_SCAN_PARAM, TEST_OPCODE);
}

static int end_on_refusal(struct bt_hci_cmd_op *op, struct net_buf *rp)
{
	ARG_UNUSED(rp);

	return (bt_hci_cmd_op_status(op) == BT_HCI_ERR_SUCCESS) ? 0 : -EACCES;
}

/* The handler of an optional step can end the sequence on a refusal: the
 * sequence completes with what the handler returned, and the operation keeps
 * the status that the controller responded with.
 */
static ZTEST(cmd_seq, test_optional_step_ended_by_handler)
{
	static const struct bt_hci_cmd_step steps[] = {
		{
			.opcode = TEST_OPCODE,
			.rsp = end_on_refusal,
			.flags = BT_HCI_CMD_STEP_OPTIONAL,
		},
		{
			.opcode = BT_HCI_OP_LE_SET_SCAN_PARAM,
		},
	};
	static const struct bt_hci_cmd_seq seq = BT_HCI_CMD_SEQ_INIT(steps, NULL);

	test_cmd.status = BT_HCI_ERR_UNKNOWN_CMD;

	zassert_ok(bt_hci_cmd_send_seq_future(&request.cmd, &seq), "Sending the sequence failed");
	zassert_ok(test_future_wait(&request.cmd, TEST_TIMEOUT), "The sequence did not complete");
	zexpect_equal(request.cmd.result, -EACCES, "The result is %d", request.cmd.result);
	zexpect_equal(bt_hci_cmd_op_status(&request.cmd.op), BT_HCI_ERR_UNKNOWN_CMD,
		      "The status is 0x%02x", bt_hci_cmd_op_status(&request.cmd.op));
	EXPECT_SENT(TEST_OPCODE);
}

static K_SEM_DEFINE(syswq_done, 0, 1);
static int syswq_err;

static void syswq_start_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	syswq_err = scan_start(&addr_b, SCAN_INTERVAL, SCAN_WINDOW);
	k_sem_give(&syswq_done);
}

static K_WORK_DEFINE(syswq_start_work, syswq_start_handler);

/* The whole sequence can be waited for on the system workqueue. The
 * controller takes its time over the parameters.
 */
static ZTEST(cmd_seq, test_waited_for_on_system_workqueue)
{
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_other.delay = K_FOREVER;

	k_sem_reset(&syswq_done);
	zassert_true(k_work_submit(&syswq_start_work) >= 0, "Submitting work failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM);
	zassert_equal(k_sem_count_get(&syswq_done), 0U, "The waiter returned early");

	test_cmd_respond(&test_other);

	zassert_ok(k_sem_take(&syswq_done, TEST_TIMEOUT), "The work item did not finish");
	zassert_ok(syswq_err, "Scanning did not start");
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
	zassert_true(scanning(), "Not scanning");
}

/* Without a reset of the controller bt_disable() sends no command, and what
 * is on its way is handed back when the HCI transport is closed: a sequence
 * ends at the command that the controller has not responded to.
 */
ZTEST_SUITE(cmd_seq_no_reset, test_without_reset, NULL, before, after, NULL);

static ZTEST(cmd_seq_no_reset, test_ended_by_disable)
{
	test_other_opcode = BT_HCI_OP_LE_SET_SCAN_PARAM;
	test_other.delay = K_FOREVER;

	zassert_ok(scan_start_async(&request, &addr_a, SCAN_INTERVAL, SCAN_WINDOW),
		   "Starting failed");
	test_settle();
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM);

	zassert_ok(bt_disable(), "Bluetooth disable failed");

	zassert_ok(test_future_wait(&request.cmd, K_NO_WAIT), "The sequence was not handed back");
	zassert_equal(request.cmd.result, -EHOSTDOWN, "The result is %d",
		      request.cmd.result);
	zassert_equal(bt_hci_cmd_op_step(&request.cmd.op), SCAN_STEP_PARAM,
		      "The sequence stopped at step %u", bt_hci_cmd_op_step(&request.cmd.op));
	zassert_true(ctlr_has(&addr_a), "The address is not on record");

	/* The next sequence is not held up by what is left of this one */
	test_driver_reset();
	zassert_ok(bt_enable(NULL), "Bluetooth init failed");
	(void)memset(&scanner, 0, sizeof(scanner));
	test_log_len = 0U;

	zassert_ok(scan_start(&addr_a, SCAN_INTERVAL, SCAN_WINDOW), "Scanning did not start");
	EXPECT_SENT(BT_HCI_OP_LE_SET_RANDOM_ADDRESS, BT_HCI_OP_LE_SET_SCAN_PARAM,
		    BT_HCI_OP_LE_SET_SCAN_ENABLE);
}
