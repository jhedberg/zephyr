/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* Starting and stopping the scanner with asynchronous operations: their order, from wherever they
 * are submitted, their results, and which reports the application gets.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"
#include "keys.h"
#include "scan.h"

#include "ops.h"

ZTEST_SUITE(gap_async_scan, NULL, NULL, ops_before, ops_after, NULL);

TEST_OP_DEFINE(start_op, "start");
TEST_OP_DEFINE(stop_op, "stop");
TEST_OP_DEFINE(again_op, "again");

static int start(void)
{
	return bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &start_op.op);
}

static int stop(void)
{
	return bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op.op);
}

static int stop_sync(void)
{
	return bt_le_scan_stop();
}

static int start_again(void)
{
	return bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &again_op.op);
}

static ZTEST(gap_async_scan, test_start_stop)
{
	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	EXPECT_CMDS(SCAN_START);
	zexpect_true(ctlr.scanning);
	zexpect_true(bt_le_explicit_scanner_running());

	zassert_ok(start_again());
	EXPECT_EVENTS("again=-EALREADY");
	EXPECT_CMDS("");

	ctlr_report_legacy(&test_peer);
	EXPECT_EVENTS("r");

	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	EXPECT_CMDS(SCAN_STOP);
	zexpect_false(ctlr.scanning);

	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	EXPECT_CMDS("");
}

/* What is wrong with the arguments is told by the call, and no completion follows */
static ZTEST(gap_async_scan, test_arguments)
{
	BT_ASYNC_OP_DEFINE(no_done, NULL);
	struct bt_le_scan_param param = *BT_LE_SCAN_PASSIVE;

	param.window = param.interval + 1U;
	zexpect_equal(bt_le_scan_start_async(BT_DEV_DEFAULT, &param, &start_op.op), -EINVAL);
	zexpect_equal(bt_le_scan_start_async(BT_DEV_DEFAULT, NULL, &start_op.op), -EINVAL);
	zexpect_equal(bt_le_scan_start_async(NULL, BT_LE_SCAN_PASSIVE, &start_op.op), -EINVAL);
	zexpect_equal(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, NULL), -EINVAL);
	zexpect_equal(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &no_done),
		      -EINVAL);
	zexpect_equal(bt_le_scan_stop_async(NULL, &stop_op.op), -EINVAL);
	/* Another controller than the only one */
	zexpect_equal(bt_le_scan_stop_async((struct bt_dev *)&stop_op, &stop_op.op), -EINVAL);
	zexpect_equal(bt_le_scan_stop_async(BT_DEV_DEFAULT, NULL), -EINVAL);
	EXPECT_EVENTS("");
	EXPECT_CMDS("");
}

static __noinline void start_from_stack(void)
{
	struct bt_le_scan_param param = {
		.type = BT_LE_SCAN_TYPE_PASSIVE,
		.interval = 0x0123U,
		.window = 0x0045U,
	};

	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, &param, &start_op.op));
	/* The operation has not started: that takes the Bluetooth workqueue */
	(void)memset(&param, 0xff, sizeof(param));
	compiler_barrier();
}

/* The parameters are copied, so that the macros for them can be used, which are gone when the
 * function returns
 */
static ZTEST(gap_async_scan, test_parameters_copied)
{
	const uint8_t *param;

	/* No operation starts before this lock is given back, and this thread does not wait */
	k_sched_lock();
	start_from_stack();
	k_sched_unlock();

	EXPECT_EVENTS("start=0");
	param = ctlr_param("SP");
	zassert_not_null(param);
	if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
		const struct bt_hci_cp_le_set_ext_scan_param *cp = (const void *)param;

		zexpect_equal(sys_le16_to_cpu(cp->p[0].interval), 0x0123U);
		zexpect_equal(sys_le16_to_cpu(cp->p[0].window), 0x0045U);
	} else {
		const struct bt_hci_cp_le_set_scan_param *cp = (const void *)param;

		zexpect_equal(sys_le16_to_cpu(cp->interval), 0x0123U);
		zexpect_equal(sys_le16_to_cpu(cp->window), 0x0045U);
	}
}

/* Start, stop, start with other parameters, while the first response is withheld: every operation
 * has the result, and the controller gets the commands, as if each had been waited for.
 */
static ZTEST(gap_async_scan, test_queued)
{
	ctlr_hold("SP");
	zassert_ok(start());
	zassert_ok(stop());
	zassert_ok(start_again());
	zexpect_equal(start(), -EBUSY, "The operation is in progress");
	ctlr_held_wait();
	EXPECT_EVENTS("");
	EXPECT_CMDS("R SP");

	ctlr_release();
	EXPECT_EVENTS("start=0 stop=0 again=0");
	EXPECT_CMDS("S1 " SCAN_STOP " " SCAN_START_AGAIN);
	zexpect_true(ctlr.scanning);
	zexpect_true(bt_le_scan_active_scanner_running());
}

/* The same, with the stop canceled: the second start then finds the scanner running */
static ZTEST(gap_async_scan, test_queued_cancel)
{
	ctlr_hold("SP");
	zassert_ok(start());
	zassert_ok(stop());
	zassert_ok(start_again());
	ctlr_held_wait();

	/* The application is told at once: nothing waits for the operation before it */
	bt_async_cancel(&stop_op.op);
	EXPECT_EVENTS("stop=-ECANCELED");

	ctlr_release();
	EXPECT_EVENTS("start=0 again=-EALREADY");
	EXPECT_CMDS(SCAN_START);
	zexpect_false(bt_le_scan_active_scanner_running());
}

/* The same, with the controller refusing one of the commands */
static ZTEST(gap_async_scan, test_queued_refused)
{
	static const struct {
		const char *cmd;
		const char *events;
	} cases[] = {
		/* The start fails: the stop has nothing to do */
		{"R", "start=-EACCES stop=0 again=0"},
		{"SP", "start=-EACCES stop=0 again=0"},
		{"S1", "start=-EACCES stop=0 again=0"},
		/* The stop fails. The scanner is not wanted any more, and the next start stops it
		 * first.
		 */
		{"S0", "start=0 stop=-EACCES again=0"},
	};

	ARRAY_FOR_EACH_PTR(cases, c) {
		zassert_ok(bt_disable());
		zassert_ok(bt_enable(NULL));

		ctlr_refuse(c->cmd, BT_HCI_ERR_CMD_DISALLOWED);
		zassert_ok(start());
		zassert_ok(stop());
		zassert_ok(start_again());
		EXPECT_EVENTS(c->events);
		zexpect_true(ctlr_has_refused(), "%s not sent", c->cmd);
		zexpect_true(ctlr.scanning, "%s: not scanning", c->cmd);
		zexpect_true(bt_le_scan_active_scanner_running(), "%s: not scanning", c->cmd);
	}
}

/* A start is given up before its next command. It is too late once the scanner is enabled, and for
 * a stop: the result is what it would have been.
 */
static ZTEST(gap_async_scan, test_cancel_stages)
{
	static const struct {
		const char *cmd;
		const char *events;
	} cases[] = {
		{"R", "start=-ECANCELED"},
		{"SP", "start=-ECANCELED"},
		{"S1", "start=0"},
	};

	ARRAY_FOR_EACH_PTR(cases, c) {
		zassert_ok(bt_disable());
		zassert_ok(bt_enable(NULL));

		ctlr_hold(c->cmd);
		zassert_ok(start());
		ctlr_held_wait();
		bt_async_cancel(&start_op.op);
		EXPECT_EVENTS("");
		ctlr_release();
		EXPECT_EVENTS(c->events);
		zexpect_equal(ctlr.scanning, strcmp(c->cmd, "S1") == 0, "%s", c->cmd);
		zexpect_equal(bt_le_explicit_scanner_running(), ctlr.scanning, "%s", c->cmd);

		if (!ctlr.scanning) {
			zassert_ok(start());
			EXPECT_EVENTS("start=0");
		}

		ctlr_hold("S0");
		zassert_ok(stop());
		ctlr_held_wait();
		bt_async_cancel(&stop_op.op);
		EXPECT_EVENTS("");
		ctlr_release();
		EXPECT_EVENTS("stop=0");
		zexpect_false(ctlr.scanning);
	}
}

static void stop_and_start(struct test_op *op)
{
	ARG_UNUSED(op);

	zexpect_ok(stop());
	zexpect_ok(start_again());
}

static void start_from_isr(const void *arg)
{
	ARG_UNUSED(arg);

	/* A cancel can come from anywhere */
	bt_async_cancel(&start_op.op);
	bt_async_cancel(&stop_op.op);
}

/* From a completion callback, from the Bluetooth workqueue and from the system workqueue */
static ZTEST(gap_async_scan, test_contexts)
{
	start_op.then = stop_and_start;
	zassert_ok(start());
	EXPECT_EVENTS("start=0 stop=0 again=0");
	start_op.then = NULL;
	EXPECT_CMDS(SCAN_START " " SCAN_STOP " " SCAN_START_AGAIN);

	zassert_ok(call_on_workq(stop));
	zassert_ok(call_on_workq(start));
	EXPECT_EVENTS("stop=0 start=0");
	EXPECT_CMDS(SCAN_STOP " " SCAN_START_AGAIN);

	irq_offload(start_from_isr, NULL);
	EXPECT_EVENTS("");
}

static void stop_on_report(const bt_addr_le_t *addr)
{
	ARG_UNUSED(addr);

	/* The second report comes before the turn of the operation */
	(void)stop();
}

/* Reports are delivered until the stop has its turn, and none after it has completed. Those that
 * wait are dropped with it.
 */
static ZTEST(gap_async_scan, test_reports_after_stop)
{
	zassert_ok(start());
	EXPECT_EVENTS("start=0");

	on_report = stop_on_report;
	k_sched_lock();
	ctlr_report_legacy(&test_peer);
	ctlr_report_legacy(&test_peer);
	ctlr_report_legacy(&test_peer);
	k_sched_unlock();

	settle();
	{
		const char *events = events_get();

		zexpect_not_null(strstr(events, "stop=0"), "%s", events);
		zexpect_is_null(strstr(events, "stop=0 r"), "A report after the stop: %s", events);
	}

	ctlr_report_legacy(&test_peer);
	EXPECT_EVENTS("");
}

/* The scanner is stopped and started again while reports wait to be handled: none of the first run
 * comes after the completion of the stop
 */
static ZTEST(gap_async_scan, test_reports_before_response)
{
	zassert_ok(start());
	EXPECT_EVENTS("start=0");

	ctlr_hold("S0");
	zassert_ok(stop());
	zassert_ok(start_again());
	ctlr_held_wait();
	workq_hold();
	/* The Bluetooth workqueue handles one at a time, with other work in between */
	for (unsigned int i = 0U; i < 6U; i++) {
		ctlr_report_legacy(&test_peer);
	}
	ctlr_release();
	workq_release();
	EXPECT_EVENTS("stop=0 again=0");
}

/* The first report comes right behind the response: the application is told in order */
static ZTEST(gap_async_scan, test_report_with_response)
{
	ctlr_hold("S1");
	zassert_ok(start());
	ctlr_held_wait();
	k_sched_lock();
	ctlr_release();
	ctlr_report_legacy(&test_peer);
	/* With the commands of the first one still on their way */
	zassert_ok(stop());
	k_sched_unlock();
	settle();
	{
		const char *events = events_get();

		zexpect_true(strcmp(events, "start=0 r stop=0") == 0 ||
				     strcmp(events, "start=0 stop=0") == 0,
			     "%s", events);
	}

	zexpect_false(ctlr.scanning);
}

static K_SEM_DEFINE(runner_sem, 0, 1);

static void runner_block(const bt_addr_le_t *addr)
{
	ARG_UNUSED(addr);

	(void)k_sem_take(&runner_sem, K_FOREVER);
}

/* The callbacks are held up while a scan ends and the next one starts. The application is told in
 * order, and the report of the new scan comes after the completion of its start.
 */
static ZTEST(gap_async_scan, test_blocked_callback)
{
	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	on_report = runner_block;
	ctlr_report_legacy(&test_peer);
	EXPECT_EVENTS("r");
	on_report = NULL;

	zassert_ok(stop());
	zassert_ok(start_again());
	EXPECT_EVENTS("");
	k_sem_give(&runner_sem);
	EXPECT_EVENTS("stop=0 again=0");
	ctlr_report_legacy(&test_peer);
	EXPECT_EVENTS("r");
}

/* Nothing waits for the controller on the Bluetooth workqueue: callbacks are invoked, and a
 * synchronous function in one of them is refused
 */
static ZTEST(gap_async_scan, test_callbacks_during_start)
{
	static const char *const cmds[] = {"R", "SP", "S1"};

	ARRAY_FOR_EACH(cmds, i) {
		zassert_ok(bt_disable());
		zassert_ok(bt_enable(NULL));

		ctlr_hold(cmds[i]);
		zassert_ok(start());
		ctlr_held_wait();
		zexpect_equal(call_on_workq(stop_sync), -EBUSY, "%s", cmds[i]);
		ctlr_release();
		EXPECT_EVENTS("start=0");
		zexpect_ok(call_on_workq(stop_sync));
		zexpect_false(ctlr.scanning, "%s", cmds[i]);
	}
}

/* Somebody else uses the scanner, which is stopped to give it the parameters of the application. If
 * that fails or is given up, it runs again.
 */
static ZTEST(gap_async_scan, test_other_user)
{
	zassert_ok(bt_le_scan_user_add(BT_LE_SCAN_USER_PER_SYNC));
	zassert_true(ctlr.scanning);
	(void)ctlr_log();

	ctlr_refuse("SP", BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(start_again());
	EXPECT_EVENTS("again=-EACCES");
	zexpect_true(ctlr.scanning, "%s", ctlr_log());

	ctlr_hold("SP");
	zassert_ok(start_again());
	ctlr_held_wait();
	bt_async_cancel(&again_op.op);
	ctlr_release();
	EXPECT_EVENTS("again=-ECANCELED");
	zexpect_true(ctlr.scanning, "%s", ctlr_log());
	zexpect_false(bt_le_explicit_scanner_running());

	/* The other one is gone by the time that the operation is through */
	ctlr_hold("SP");
	zassert_ok(start_again());
	ctlr_held_wait();
	zassert_ok(bt_le_scan_user_remove(BT_LE_SCAN_USER_PER_SYNC));
	ctlr_release();
	EXPECT_EVENTS("again=0");
	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	zexpect_false(ctlr.scanning);
}

static int other_user_add(void)
{
	return bt_le_scan_user_add(BT_LE_SCAN_USER_PER_SYNC);
}

/* Somebody else wants the scanner when an operation is about to start it, which waits for a change
 * of the resolving list
 */
static ZTEST(gap_async_scan, test_other_user_while_starting)
{
	struct bt_keys *keys = bt_keys_get_type(BT_KEYS_IRK, BT_ID_DEFAULT, &test_peer);

	zassert_not_null(keys);
	(void)memset(keys->irk.val, 1, sizeof(keys->irk.val));
	keys->state |= BT_KEYS_ID_PENDING_ADD;
	atomic_set_bit(bt_dev.flags, BT_DEV_ID_PENDING);

	ctlr_hold("L+");
	zassert_ok(start());
	ctlr_held_wait();
	call_start(0U, other_user_add);
	/* Nobody waits, and it does not start the scanner as well */
	zexpect_ok(call_wait(0U));
	ctlr_release();
	EXPECT_EVENTS("start=0");
	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	zexpect_true(ctlr.scanning);
	zexpect_ok(bt_le_scan_user_remove(BT_LE_SCAN_USER_PER_SYNC));
	zexpect_false(ctlr.scanning);
}

/* A synchronous function does not get into the middle of an operation */
static ZTEST(gap_async_scan, test_sync_stop_during_start)
{
	static const char *const cmds[] = {"SP", "S1"};

	ARRAY_FOR_EACH(cmds, i) {
		ctlr_hold(cmds[i]);
		zassert_ok(start());
		ctlr_held_wait();
		zexpect_equal(stop_sync(), -EBUSY);
		ctlr_release();
		EXPECT_EVENTS("start=0");
		zexpect_ok(stop_sync());
		zexpect_false(ctlr.scanning, "%s", cmds[i]);
	}
}

/* An operation does not get into the middle of a synchronous function either: it starts later */
static ZTEST(gap_async_scan, test_start_during_sync_stop)
{
	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	ctlr_hold("S0");
	call_start(0U, stop_sync);
	ctlr_held_wait();
	zassert_ok(start());
	EXPECT_EVENTS("");
	ctlr_release();
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("start=0");
	zexpect_true(ctlr.scanning);
}

static int create_sync(void)
{
	struct bt_conn *conn = NULL;

	return bt_conn_le_create(&test_peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				 &conn);
}

static int adv_sync(void)
{
	return bt_le_adv_start(BT_LE_ADV_NCONN, NULL, 0U, NULL, 0U);
}

/* The initiator and, without extended advertising or with privacy, the advertiser have the same
 * random address as the scanner. The synchronous functions that set it are refused too.
 */
static ZTEST(gap_async_scan, test_sync_with_same_address)
{
	const bool adv_has_same = !IS_ENABLED(CONFIG_BT_EXT_ADV) || IS_ENABLED(CONFIG_BT_PRIVACY);

	ctlr_hold("S1");
	zassert_ok(start());
	ctlr_held_wait();
	zexpect_equal(create_sync(), -EBUSY);
	if (adv_has_same) {
		zexpect_equal(adv_sync(), -EBUSY);
	}

	ctlr_release();
	EXPECT_EVENTS("start=0");
	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	zexpect_ok(adv_sync());
}

static struct {
	int err;
	bool is_scanning;
} stopped, started;

static void restart_on_report(const bt_addr_le_t *addr)
{
	ARG_UNUSED(addr);

	on_report = NULL;
	stopped.err = bt_le_scan_stop();
	stopped.is_scanning = ctlr.scanning;
	started.err = bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL);
	started.is_scanning = ctlr.scanning;
}

static int adv_start_identity(void)
{
	return bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY,
					       BT_GAP_ADV_FAST_INT_MIN_2,
					       BT_GAP_ADV_FAST_INT_MAX_2, NULL),
			       NULL, 0U, NULL, 0U);
}

/* Without operations, synchronous functions do what they return, also in a callback while another
 * thread is in the middle of one
 */
static ZTEST(gap_async_scan, test_sync_in_callback)
{
	zassert_ok(bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL));
	on_report = restart_on_report;
	ctlr_hold(IS_ENABLED(CONFIG_BT_EXT_ADV) ? "AP:0" : "AP");
	call_start(0U, adv_start_identity);
	ctlr_held_wait();
	ctlr_report_legacy(&test_peer);
	settle();
	ctlr_release();
	zexpect_ok(call_wait(0U));
	settle();

	zexpect_ok(stopped.err);
	zexpect_false(stopped.is_scanning, "Stopped later");
	zexpect_ok(started.err);
	zexpect_true(started.is_scanning, "Started later");
}

/* The random numbers of the controller are for an address, which only a start may need */
static ZTEST(gap_async_scan, test_stop_without_rand)
{
	unsigned int count;

	Z_TEST_SKIP_IFDEF(CONFIG_BT_HOST_CRYPTO_PRNG);

	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	count = ctlr.rand_count;
	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	zexpect_equal(ctlr.rand_count, count);
}

#define THREAD_OPS 8U

static struct test_op thread_ops[2][THREAD_OPS];

static int hammer(unsigned int idx)
{
	int err = 0;

	ARRAY_FOR_EACH_PTR(thread_ops[idx], op) {
		*op = (struct test_op){
			.op = BT_ASYNC_OP_INIT(test_op_done),
			.name = "x",
		};
		(void)k_sem_init(&op->done, 0U, 1U);
	}

	for (uint8_t i = 0U; i < THREAD_OPS; i++) {
		struct bt_async_op *op = &thread_ops[idx][i].op;

		err |= (i % 2U == 0U)
			       ? bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, op)
			       : bt_le_scan_stop_async(BT_DEV_DEFAULT, op);
		k_yield();
	}

	return err;
}

static int hammer_0(void)
{
	return hammer(0U);
}

static int hammer_1(void)
{
	return hammer(1U);
}

static const struct bt_le_scan_param limited_param = {
	.type = BT_LE_SCAN_TYPE_PASSIVE,
	.interval = BT_GAP_SCAN_FAST_INTERVAL,
	.window = BT_GAP_SCAN_FAST_WINDOW,
	.timeout = 10U,
};

static void limited_start_again(void)
{
	on_scan_timeout = NULL;
	zexpect_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, &limited_param, &start_op.op));
}

/* A scan that has ended by its timeout is started again where the application is told of that, with
 * the same parameters: there is nothing to change but that the controller does not scan
 */
static ZTEST(gap_async_scan, test_start_in_timeout)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_BT_EXT_ADV);

	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, &limited_param, &start_op.op));
	EXPECT_EVENTS("start=0");
	on_scan_timeout = limited_start_again;
	k_sleep(K_MSEC(10 * limited_param.timeout));
	ctlr_scan_timeout();
	EXPECT_EVENTS("T start=0");
	zexpect_true(ctlr.scanning, "%s", ctlr_log());
}

/* Two threads at once: each operation completes, and the last one leaves the scanner as it wants
 * it
 */
static ZTEST(gap_async_scan, test_two_threads)
{
	call_start(0U, hammer_0);
	call_start(1U, hammer_1);
	zassert_ok(call_wait(0U));
	zassert_ok(call_wait(1U));

	ARRAY_FOR_EACH(thread_ops, idx) {
		ARRAY_FOR_EACH_PTR(thread_ops[idx], op) {
			int result = test_op_wait(op);

			zexpect_true(result == 0 || result == -EALREADY, "Result %d", result);
		}
	}

	zexpect_false(ctlr.scanning);
	zexpect_false(bt_le_explicit_scanner_running());
}
