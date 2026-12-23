/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* Connecting with an asynchronous operation, and giving that up: the order with the scanner and
 * with the callbacks of the connection, a cancel at every stage, and every way in which it fails.
 * Then the asynchronous disconnect of a connection that bt_conn_le_create() creates.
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
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common/rpa.h"
#include "conn_internal.h"
#include "hci_core.h"
#include "id.h"
#include "keys.h"
#include "scan.h"

#include "ops.h"

TEST_OP_DEFINE(start_op, "start");
TEST_OP_DEFINE(stop_op, "stop");
TEST_OP_DEFINE(connect_op, "connect");
TEST_OP_DEFINE(second_op, "second");
TEST_OP_DEFINE(disconnect_op, "disconnect");

static struct bt_conn *conn;
static struct bt_conn *second_conn;

static void after(void *fixture)
{
	if (conn != NULL) {
		bt_conn_unref(conn);
		conn = NULL;
	}

	ops_after(fixture);
	zassert_is_null(second_conn);
}

ZTEST_SUITE(gap_async_connect, NULL, NULL, ops_before, after, NULL);

static int connect(void)
{
	return bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
					   BT_LE_CONN_PARAM_DEFAULT, &conn, &connect_op.op);
}

static int connect_second(void)
{
	const bt_addr_le_t addr = {
		.type = BT_ADDR_LE_RANDOM,
		.a.val = {0x11U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
	};

	return bt_conn_le_connect_async(BT_DEV_DEFAULT, &addr, BT_CONN_LE_CREATE_CONN,
					   BT_LE_CONN_PARAM_DEFAULT, &second_conn, &second_op.op);
}

static int disconnect(void)
{
	return bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &disconnect_op.op);
}

/* Wait until the controller looks for the peer */
static void connecting(void)
{
	zassert_ok(connect());
	EXPECT_EVENTS("");
	zassert_true(ctlr.initiating);
	zassert_is_null(conn, "Written before the connection is up");
	(void)ctlr_log();
}

static struct bt_conn *pending(void)
{
	struct bt_conn *found = bt_conn_lookup_addr_le(BT_ID_DEFAULT, &test_peer);

	zassert_not_null(found);

	return found;
}

static ZTEST(gap_async_connect, test_connect)
{
	zassert_ok(connect());
	EXPECT_EVENTS("");
	EXPECT_CMDS(CREATE);
	zexpect_is_null(conn, "Written before the connection is up");

	/* The operations behind it do not wait for the peer */
	zassert_ok(bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op.op));
	EXPECT_EVENTS("stop=0");

	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("connect=0 C=0");
	zassert_not_null(conn);

	/* There is a connection to this peer, and the reference to it stays */
	bt_conn_unref(conn);
	conn = NULL;
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-EISCONN");
	zexpect_is_null(conn);
	EXPECT_CMDS("");
}

/* A central can tell a peer that it is connected to from a mistake */
static ZTEST(gap_async_connect, test_peer_in_use)
{
	struct bt_conn *found;

	connecting();
	zassert_ok(bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
					    BT_LE_CONN_PARAM_DEFAULT, &second_conn,
					    &second_op.op));
	EXPECT_EVENTS("second=-EISCONN");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("connect=0 C=0");

	zassert_ok(disconnect());
	settle();
	found = bt_conn_ref(conn);
	bt_conn_unref(conn);
	conn = NULL;
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-EISCONN");
	ctlr_disconnect();
	EXPECT_EVENTS("disconnect=0 D=19");
	bt_conn_unref(found);
}

static ZTEST(gap_async_connect, test_arguments)
{
	const struct bt_le_conn_param invalid = BT_LE_CONN_PARAM_INIT(1U, 1U, 0U, 1U);

	zexpect_equal(bt_conn_le_connect_async(NULL, &test_peer, BT_CONN_LE_CREATE_CONN,
						  BT_LE_CONN_PARAM_DEFAULT, &conn, &connect_op.op),
		      -EINVAL);
	zexpect_equal(bt_conn_le_connect_async(BT_DEV_DEFAULT, NULL, BT_CONN_LE_CREATE_CONN,
						  BT_LE_CONN_PARAM_DEFAULT, &conn, &connect_op.op),
		      -EINVAL);
	zexpect_equal(bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
						  &invalid, &conn, &connect_op.op),
		      -EINVAL);
	zexpect_equal(bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
						  BT_LE_CONN_PARAM_DEFAULT, NULL, &connect_op.op),
		      -EINVAL);
	EXPECT_EVENTS("");
	EXPECT_CMDS("");
}

static __noinline void connect_from_stack(void)
{
	struct bt_conn_le_create_param create_param = {
		.interval = 0x0234U,
		.window = 0x0056U,
	};
	struct bt_le_conn_param conn_param = {
		.interval_min = 0x0011U,
		.interval_max = 0x0022U,
		.latency = 3U,
		.timeout = 444U,
	};
	bt_addr_le_t addr = test_peer;

	zassert_ok(bt_conn_le_connect_async(BT_DEV_DEFAULT, &addr, &create_param, &conn_param,
					       &conn, &connect_op.op));
	(void)memset(&create_param, 0xff, sizeof(create_param));
	(void)memset(&conn_param, 0xff, sizeof(conn_param));
	(void)memset(&addr, 0xff, sizeof(addr));
	compiler_barrier();
}

/* The address of a report is that of the Host, and gone when the callback returns */
static ZTEST(gap_async_connect, test_parameters_copied)
{
	const void *param;

	k_sched_lock();
	connect_from_stack();
	k_sched_unlock();
	settle();

	param = ctlr_param("I");
	zassert_not_null(param);
	if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
		const struct bt_hci_cp_le_ext_create_conn *cp = param;

		zexpect_true(bt_addr_le_eq(&cp->peer_addr, &test_peer));
		zexpect_equal(sys_le16_to_cpu(cp->p[0].scan_interval), 0x0234U);
		zexpect_equal(sys_le16_to_cpu(cp->p[0].conn_interval_max), 0x0022U);
		zexpect_equal(sys_le16_to_cpu(cp->p[0].supervision_timeout), 444U);
	} else {
		const struct bt_hci_cp_le_create_conn *cp = param;

		zexpect_true(bt_addr_le_eq(&cp->peer_addr, &test_peer));
		zexpect_equal(sys_le16_to_cpu(cp->scan_interval), 0x0234U);
		zexpect_equal(sys_le16_to_cpu(cp->conn_interval_max), 0x0022U);
		zexpect_equal(sys_le16_to_cpu(cp->supervision_timeout), 444U);
	}
}

static void connect_on_report(const bt_addr_le_t *addr)
{
	zexpect_true(bt_addr_le_eq(addr, &test_peer));

	/* -EBUSY for a report that comes before the stop has its turn */
	if (bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op.op) == 0) {
		zexpect_ok(bt_conn_le_connect_async(BT_DEV_DEFAULT, addr, BT_CONN_LE_CREATE_CONN,
						       BT_LE_CONN_PARAM_DEFAULT, &conn,
						       &connect_op.op));
	}
}

/* What a central does: it stops the scanner and connects in the callback for a report,
 * without waiting for either, and scans again when the connection has gone
 */
static ZTEST(gap_async_connect, test_central)
{
	/* A controller that cannot do both at the same time */
	bt_dev.le.states = 0U;

	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &start_op.op));
	EXPECT_EVENTS("start=0");
	EXPECT_CMDS(SCAN_START);

	/* One after the other */
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-EAGAIN");
	EXPECT_CMDS("");

	on_report = connect_on_report;
	ctlr_report_legacy(&test_peer);
	EXPECT_EVENTS("r stop=0");
	EXPECT_CMDS(SCAN_STOP " " CREATE_AGAIN);

	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("connect=0 C=0");
	ctlr_disconnect();
	EXPECT_EVENTS("D=19");
	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &start_op.op));
	EXPECT_EVENTS("start=0");
}

/* The controller has given up the first attempt, but the event that ends it is yet to come */
static ZTEST(gap_async_connect, test_second_behind_cancel)
{
	connecting();
	ctlr_hold("IC");
	bt_async_cancel(&connect_op.op);
	ctlr_held_wait();
	zassert_ok(connect_second());
	ctlr_release();
	/* The event that ends the first attempt does not tell which one it is for */
	EXPECT_EVENTS("second=-EALREADY");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");

	zassert_ok(connect_second());
	EXPECT_EVENTS("");
	bt_async_cancel(&second_op.op);
	settle();
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("second=-ECANCELED");
}

/* An attempt is judged by what the one before it has left */
static ZTEST(gap_async_connect, test_queued)
{
	ctlr_hold("I");
	zassert_ok(connect());
	zassert_ok(connect_second());
	zexpect_equal(connect(), -EBUSY);
	ctlr_held_wait();
	EXPECT_EVENTS("");
	ctlr_release();
	EXPECT_EVENTS("second=-EALREADY");
	zexpect_is_null(second_conn);
	EXPECT_CMDS(CREATE);
}

/* The event comes right behind the response: the application is told in order */
static ZTEST(gap_async_connect, test_event_with_response)
{
	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	k_sched_lock();
	ctlr_release();
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	k_sched_unlock();
	EXPECT_EVENTS("connect=0 C=0");
}

static struct bt_conn *seen_conn;

static void conn_check(struct bt_conn *c, uint8_t err)
{
	ARG_UNUSED(err);

	seen_conn = conn;
	zexpect_equal_ptr(c, conn, "The connection is not the one that was written");
}

/* The connection is written before the callback of the connection, for an application that compares
 * the two
 */
static ZTEST(gap_async_connect, test_output_before_event)
{
	BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);
	int err = -EIO;

	on_connected = conn_check;
	seen_conn = NULL;

	ctlr_hold("I");
	zassert_ok(bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
					       BT_LE_CONN_PARAM_DEFAULT, &conn, &op));
	ctlr_held_wait();
	k_sched_lock();
	ctlr_release();
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	k_sched_unlock();
	zexpect_ok(bt_async_wait(&op, K_FOREVER, &err));
	zexpect_ok(err);
	EXPECT_EVENTS("C=0");
	zexpect_not_null(seen_conn);
}

/* A cancel at every stage: queued, before the command that creates the connection, with that at the
 * controller, and while that looks for the peer
 */
static ZTEST(gap_async_connect, test_cancel_stages)
{
	ctlr_hold("SP");
	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &start_op.op));
	zassert_ok(connect());
	ctlr_held_wait();
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("connect=-ECANCELED");
	ctlr_release();
	EXPECT_EVENTS("start=0");
	EXPECT_CMDS(SCAN_START);
	zassert_ok(bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op.op));
	EXPECT_EVENTS("stop=0");
	EXPECT_CMDS("S0");

	/* The controller has not responded: it is told once it has */
	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("");
	EXPECT_CMDS("I");
	ctlr_release();
	EXPECT_CMDS("IC");
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");

	connecting();
	bt_async_cancel(&connect_op.op);
	EXPECT_CMDS("IC");
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");
	zexpect_is_null(conn);

	/* The driver does not send the cancel at first */
	connecting();
	ctlr_send_fail("IC");
	bt_async_cancel(&connect_op.op);
	(void)k_sleep(K_MSEC(1100));
	EXPECT_CMDS("IC IC");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");

	/* The connection was faster */
	connecting();
	ctlr_refuse("IC", BT_HCI_ERR_CMD_DISALLOWED);
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("connect=0 C=0");
	zexpect_not_null(conn);
}

static void end_by_cancel(void)
{
	bt_async_cancel(&connect_op.op);
}

static void end_by_timeout(void)
{
	(void)k_sleep(K_SECONDS(CONFIG_BT_CREATE_CONN_TIMEOUT));
}

static void end_by_disconnect(void)
{
	struct bt_conn *found = pending();

	zassert_ok(bt_conn_disconnect(found, BT_HCI_ERR_REMOTE_USER_TERM_CONN));
	bt_conn_unref(found);
}

/* An attempt is given up at each point of its commands, in each way. The controller either does not
 * get to look for the peer, or is told once to stop.
 */
static ZTEST(gap_async_connect, test_given_up_at_each_point)
{
	static const struct {
		void (*end)(void);
		int result;
	} ends[] = {
		{end_by_cancel, -ECANCELED},
		{end_by_timeout, -ETIMEDOUT},
		{end_by_disconnect, -ECANCELED},
	};

	if (!IS_ENABLED(CONFIG_BT_PRIVACY)) {
		/* The identity is a random address: the scanner has another one */
		zassert_ok(bt_disable());
		ctlr_has_public_addr = false;
		zassert_ok(bt_enable(NULL));
	}

	ARRAY_FOR_EACH_PTR(ends, e) {
		/* Before the command that creates the connection */
		if (IS_ENABLED(CONFIG_BT_PRIVACY)) {
			atomic_clear_bit(bt_dev.flags, BT_DEV_RPA_VALID);
		} else {
			zassert_ok(bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL));
			zassert_ok(bt_le_scan_stop());
		}

		settle();
		(void)ctlr_log();
		ctlr_hold("R");
		zassert_ok(connect());
		ctlr_held_wait();
		e->end();
		EXPECT_EVENTS("");
		ctlr_release();
		zexpect_equal(test_op_wait(&connect_op), e->result);
		EXPECT_CMDS("R");

		/* Before the response to that */
		ctlr_hold("I");
		zassert_ok(connect());
		ctlr_held_wait();
		e->end();
		EXPECT_CMDS("I");
		ctlr_release();
		EXPECT_CMDS("IC");
		ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
		zexpect_equal(test_op_wait(&connect_op), e->result);

		/* While the controller looks for the peer */
		zassert_ok(connect());
		EXPECT_CMDS("I");
		e->end();
		EXPECT_CMDS("IC");
		ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
		zexpect_equal(test_op_wait(&connect_op), e->result);

		settle();
		zexpect_false(ctlr.initiating || atomic_test_bit(bt_dev.flags, BT_DEV_INITIATING));
		(void)events_get();
	}
}

static int connect_sync(void)
{
	struct bt_conn *created = NULL;

	return bt_conn_le_create(&test_peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				 &created);
}

/* Nothing waits for the controller on the Bluetooth workqueue, neither to create the connection nor
 * to give that up
 */
static ZTEST(gap_async_connect, test_callbacks_during_commands)
{
	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	zexpect_equal(call_on_workq(connect_sync), -EBUSY);
	ctlr_release();
	settle();

	ctlr_hold("IC");
	bt_async_cancel(&connect_op.op);
	ctlr_held_wait();
	zexpect_equal(call_on_workq(connect_sync), -EBUSY);
	ctlr_release();
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");
}

static int disconnect_sync(void)
{
	return bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

/* An attempt of the synchronous function is given up, by a thread and by its timeout, while
 * commands are on their way for an operation
 */
static ZTEST(gap_async_connect, test_sync_attempt_given_up)
{
	const struct bt_le_adv_param *param =
		BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY, BT_GAP_ADV_FAST_INT_MIN_2,
				BT_GAP_ADV_FAST_INT_MAX_2, NULL);

	for (unsigned int by_timeout = 0U; by_timeout < 2U; by_timeout++) {
		zassert_ok(bt_conn_le_create(&test_peer, BT_CONN_LE_CREATE_CONN,
					     BT_LE_CONN_PARAM_DEFAULT, &conn));
		if (by_timeout != 0U) {
			(void)k_sleep(K_SECONDS(CONFIG_BT_CREATE_CONN_TIMEOUT - 1));
		}

		settle();
		(void)ctlr_log();
		ctlr_hold(IS_ENABLED(CONFIG_BT_EXT_ADV) ? "AP:0" : "AP");
		zassert_ok(bt_le_adv_start_async(BT_DEV_DEFAULT, param, NULL, 0U, NULL, 0U,
						 &start_op.op));
		ctlr_held_wait();
		if (by_timeout != 0U) {
			(void)k_sleep(K_SECONDS(2));
		} else {
			call_start(0U, disconnect_sync);
			settle();
		}

		ctlr_release();
		settle();
		if (by_timeout == 0U) {
			zexpect_ok(call_wait(0U));
		}

		ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
		EXPECT_EVENTS("start=0 C=2");
		zexpect_false(ctlr.initiating);
		zexpect_true(ctlr.adv[0].enabled);
		zassert_ok(bt_le_adv_stop());
		bt_conn_unref(conn);
		conn = NULL;
	}
}

/* A cancel before the command of the creation, which waits behind that for the address */
static ZTEST(gap_async_connect, test_cancel_before_command)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_BT_PRIVACY);

	ctlr_hold("R");
	zassert_ok(connect());
	ctlr_held_wait();
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("");
	ctlr_release();
	EXPECT_EVENTS("connect=-ECANCELED");
	EXPECT_CMDS("R");
	zexpect_is_null(conn);

	/* Nothing is left of it */
	connecting();
}

/* The controller refuses the creation, or does not get it. No callback follows. */
static ZTEST(gap_async_connect, test_refused)
{
	ctlr_refuse("I", BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-ECONNREFUSED");
	zexpect_is_null(conn);

	ctlr_send_fail("I");
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-EIO");
	zexpect_is_null(conn);

	/* It fails after it was accepted */
	connecting();
	ctlr_initiator_end(BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	EXPECT_EVENTS("connect=-ECONNREFUSED");
	zexpect_is_null(conn);

	connecting();
}

/* The time given for it passes, also while the controller has not responded, and while the cancel
 * is not sent
 */
static ZTEST(gap_async_connect, test_timeout)
{
	connecting();
	(void)k_sleep(K_SECONDS(CONFIG_BT_CREATE_CONN_TIMEOUT));
	EXPECT_EVENTS("");
	EXPECT_CMDS("IC");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ETIMEDOUT");
	zexpect_is_null(conn);

	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	(void)k_sleep(K_SECONDS(CONFIG_BT_CREATE_CONN_TIMEOUT));
	EXPECT_EVENTS("");
	ctlr_release();
	settle();
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ETIMEDOUT");

	connecting();
	ctlr_send_fail("IC");
	(void)k_sleep(K_SECONDS(CONFIG_BT_CREATE_CONN_TIMEOUT));
	(void)k_sleep(K_MSEC(1100));
	EXPECT_CMDS("IC IC");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ETIMEDOUT");
}

/* No connection object is free */
static ZTEST(gap_async_connect, test_no_object)
{
	struct bt_conn *objs[CONFIG_BT_MAX_CONN];

	/* The object of an advertiser counts too */
	zassert_ok(bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, NULL, 0U, NULL, 0U));
	ARRAY_FOR_EACH(objs, i) {
		const bt_addr_le_t addr = {
			.type = BT_ADDR_LE_RANDOM,
			.a.val = {(uint8_t)i, 0x77U, 0x77U, 0x77U, 0x77U, 0xc6U},
		};

		objs[i] = bt_conn_add_le(BT_ID_DEFAULT, &addr);
	}

	(void)ctlr_log();
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-ENOMEM");
	zexpect_is_null(conn);
	EXPECT_CMDS("");

	ARRAY_FOR_EACH(objs, i) {
		if (objs[i] != NULL) {
			bt_conn_unref(objs[i]);
		}
	}

	connecting();
}

/* The synchronous function is refused while the operation is starting the initiator */
static int create_sync(void)
{
	const bt_addr_le_t addr = {
		.type = BT_ADDR_LE_RANDOM,
		.a.val = {0x21U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
	};

	return bt_conn_le_create(&addr, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				 &second_conn);
}

static ZTEST(gap_async_connect, test_sync_during_start)
{
	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	call_start(0U, create_sync);
	settle();
	ctlr_release();
	zexpect_equal(call_wait(0U), -EBUSY);
	zexpect_is_null(second_conn);
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("connect=0 C=0");
}

/* An operation does not start in the middle of the synchronous function either */
static ZTEST(gap_async_connect, test_during_sync)
{
	ctlr_hold("I");
	call_start(0U, create_sync);
	ctlr_held_wait();
	zassert_ok(connect());
	EXPECT_EVENTS("");
	ctlr_release();
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("connect=-EALREADY");
	bt_conn_drop(&second_conn);
}

static int scan_sync(void)
{
	return bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL);
}

#if !defined(CONFIG_BT_EXT_ADV)
static int adv_async(void)
{
	return bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, NULL, 0U, NULL, 0U,
				     &second_op.op);
}
#endif /* !CONFIG_BT_EXT_ADV */

#if !defined(CONFIG_BT_EXT_ADV) || defined(CONFIG_BT_PRIVACY)
static int adv_sync(void)
{
	return bt_le_adv_start(BT_LE_ADV_NCONN, NULL, 0U, NULL, 0U);
}
#endif /* !CONFIG_BT_EXT_ADV || CONFIG_BT_PRIVACY */

/* bt_le_adv_stop() also gives the scanner a new address */
#define ADV_STOP_SETS_ADDR (!IS_ENABLED(CONFIG_BT_EXT_ADV) && !IS_ENABLED(CONFIG_BT_PRIVACY))

/* The scanner, the initiator and, without extended advertising or with privacy, the advertiser have
 * one random address in common. A synchronous function that sets it is refused while an operation
 * for another one of them is being started, which has set it.
 */
static ZTEST(gap_async_connect, test_sync_with_same_address)
{
	static const struct {
		const char *cmd;
		int (*submit)(void);
		int (*sync)(void);
		int ret;
	} cases[] = {
		{"I", connect, scan_sync, -EBUSY},
		{"I", connect, bt_le_adv_stop, ADV_STOP_SETS_ADDR ? -EBUSY : 0},
#if !defined(CONFIG_BT_EXT_ADV) || defined(CONFIG_BT_PRIVACY)
		{"I", connect, adv_sync, -EBUSY},
#endif /* !CONFIG_BT_EXT_ADV || CONFIG_BT_PRIVACY */
#if !defined(CONFIG_BT_EXT_ADV)
		{"A1", adv_async, scan_sync, -EBUSY},
		{"A1", adv_async, create_sync, -EBUSY},
#endif /* !CONFIG_BT_EXT_ADV */
	};

	ARRAY_FOR_EACH(cases, i) {
		ctlr_hold(cases[i].cmd);
		zassert_ok(cases[i].submit());
		ctlr_held_wait();
		call_start(0U, cases[i].sync);
		settle();
		ctlr_release();
		zexpect_equal(call_wait(0U), cases[i].ret, "%zu", i);

		zassert_ok(bt_disable());
		zassert_ok(bt_enable(NULL));
		settle();
		(void)events_get();
	}
}

static void disconnect_each(struct bt_conn *c, void *data)
{
	ARG_UNUSED(data);

	zexpect_ok(bt_conn_disconnect_async(c, BT_HCI_ERR_REMOTE_USER_TERM_CONN,
					    &disconnect_op.op));
}

/* An operation for a connection that a thread is creating, and that the controller refuses then:
 * only the function returns that, no callback tells it
 */
static ZTEST(gap_async_connect, test_disconnect_refused_creation)
{
	ctlr_refuse("I", BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	ctlr_hold("I");
	call_start(0U, create_sync);
	ctlr_held_wait();
	bt_conn_foreach(BT_CONN_TYPE_LE, disconnect_each, NULL);
	EXPECT_EVENTS("");
	ctlr_release();
	zexpect_equal(call_wait(0U), -ECONNREFUSED);
	EXPECT_EVENTS("disconnect=0");
	/* The cancel came too late */
	ctlr.disallowed = 0U;
}

/* The attempt ends when an operation is just about to give it up: nothing is left to do then */
static ZTEST(gap_async_connect, test_disconnect_meets_end)
{
	struct bt_conn *found;

	connecting();
	found = pending();
	/* The operation has seen that it is an attempt, and does not get further */
	bt_dev_lock();
	zassert_ok(bt_conn_disconnect_async(found, BT_HCI_ERR_REMOTE_USER_TERM_CONN,
					    &disconnect_op.op));
	settle();
	found->err = BT_HCI_ERR_UNKNOWN_CONN_ID;
	bt_conn_set_state(found, BT_CONN_DISCONNECTED);
	bt_dev_unlock();
	EXPECT_EVENTS("connect=-ECANCELED disconnect=0");
	zexpect_equal(atomic_get(&found->ref), 1);
	bt_conn_unref(found);
}

static int adv_identity_sync(void)
{
	return bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY,
					       BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2,
					       NULL),
			       NULL, 0U, NULL, 0U);
}

/* An attempt is given up while a thread is in the middle of a synchronous function: the Host waits
 * for the end of that before it sends a command of its own
 */
static ZTEST(gap_async_connect, test_given_up_during_sync)
{
	connecting();
	ctlr_hold(IS_ENABLED(CONFIG_BT_EXT_ADV) ? "AP:0" : "AP");
	call_start(0U, adv_identity_sync);
	ctlr_held_wait();
	(void)ctlr_log();
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("");
	EXPECT_CMDS("");
	ctlr_release();
	zexpect_ok(call_wait(0U));
	EXPECT_CMDS(COND_CODE_1(CONFIG_BT_EXT_ADV, ("AD:0 A1:0 IC"), ("AD A1 IC")));
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");
}

static int then_result;

static void scan_then(struct test_op *op)
{
	ARG_UNUSED(op);

	then_result = bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL);
}

/* An operation that has failed is not in the way of a synchronous function in its callback */
static ZTEST(gap_async_connect, test_sync_in_callback)
{
	then_result = -EINPROGRESS;
	connect_op.then = scan_then;
	ctlr_refuse("I", BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-ECONNREFUSED");
	connect_op.then = NULL;
	zexpect_ok(then_result);
	zexpect_true(ctlr.scanning);
	zassert_ok(bt_le_scan_stop());
}

/* The connection can be looked up while it is being created. Whoever gives it up that way ends the
 * operation.
 */
static ZTEST(gap_async_connect, test_given_up_by_other)
{
	struct bt_conn *found;

	connecting();
	found = pending();
	zassert_ok(bt_conn_disconnect(found, BT_HCI_ERR_REMOTE_USER_TERM_CONN));
	EXPECT_CMDS("IC");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");
	bt_conn_unref(found);

	/* The same with an operation, which completes when there is nothing left */
	connecting();
	found = pending();
	zassert_ok(bt_conn_disconnect_async(found, BT_HCI_ERR_REMOTE_USER_TERM_CONN,
					    &disconnect_op.op));
	EXPECT_CMDS("IC");
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED disconnect=0");
	bt_conn_unref(found);
}

/* Creates a connection with the synchronous function, which leaves the object to the application */
static void creating(void)
{
	zassert_ok(bt_conn_le_create(&test_peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				     &conn));
	settle();
	(void)ctlr_log();
}

static ZTEST(gap_async_connect, test_disconnect)
{
	creating();
	zassert_ok(disconnect());
	EXPECT_CMDS("IC");
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("disconnect=0 C=2");

	/* It has gone */
	zassert_ok(disconnect());
	EXPECT_EVENTS("disconnect=0");
}

/* The connection comes up before the controller gets the cancel, which it refuses. It is
 * disconnected then.
 */
static ZTEST(gap_async_connect, test_disconnect_too_late)
{
	creating();
	ctlr_refuse("IC", BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(disconnect());
	EXPECT_CMDS("IC");
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_CMDS("D");
	EXPECT_EVENTS("C=0");
	ctlr_disconnect();
	EXPECT_EVENTS("disconnect=0 D=19");
}

/* A cancel of the disconnect while that ends an attempt: what becomes of it is not known before the
 * controller has given up, or has accepted to take down what has come up
 */
static ZTEST(gap_async_connect, test_disconnect_cancelled)
{
	creating();
	zassert_ok(disconnect());
	settle();
	bt_async_cancel(&disconnect_op.op);
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("disconnect=0 C=2");
	bt_conn_unref(conn);
	conn = NULL;

	creating();
	ctlr_refuse("IC", BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(disconnect());
	settle();
	bt_async_cancel(&disconnect_op.op);
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("C=0 disconnect=-EINPROGRESS");
	ctlr_disconnect();
	EXPECT_EVENTS("D=19");
}

/* The connection has come up, and the Host has not handled that when the operation is submitted */
static ZTEST(gap_async_connect, test_disconnect_meets_connection)
{
	creating();
	k_sched_lock();
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	zassert_ok(disconnect());
	k_sched_unlock();
	EXPECT_CMDS("D");
	ctlr_disconnect();
	EXPECT_EVENTS("C=0 disconnect=0 D=19");
}

/* The time for the creation passes while the controller holds back its response to the cancel */
static ZTEST(gap_async_connect, test_disconnect_and_timeout)
{
	struct bt_conn_le_create_param param = *BT_CONN_LE_CREATE_CONN;

	param.timeout = 10U;
	zassert_ok(bt_conn_le_create(&test_peer, &param, BT_LE_CONN_PARAM_DEFAULT, &conn));
	settle();
	(void)ctlr_log();

	ctlr_hold("IC");
	zassert_ok(disconnect());
	ctlr_held_wait();
	(void)k_sleep(K_MSEC(200));
	EXPECT_EVENTS("");
	ctlr_release();
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("disconnect=0 C=2");
	EXPECT_CMDS("IC");
}

/* A bond that has got its identity. The controller is to have it in its resolving list. */
static const struct bt_keys *bond_add(uint8_t idx)
{
	const bt_addr_le_t addr = {
		.type = BT_ADDR_LE_RANDOM,
		.a.val = {idx, 0x22U, 0x33U, 0x44U, 0x55U, 0xc0U},
	};
	struct bt_keys *keys;

	keys = bt_keys_get_type(BT_KEYS_IRK, BT_ID_DEFAULT, &addr);
	zassert_not_null(keys);
	(void)memset(keys->irk.val, idx + 1U, sizeof(keys->irk.val));
	bt_id_add(keys);

	return keys;
}

/* More bonds than the resolving list can hold: the Host looks for the peer with the scanner */
static void host_resolving_set(void)
{
	for (uint8_t idx = 0U; idx < CONFIG_BT_MAX_PAIRED; idx++) {
		(void)bond_add(idx);
	}

	settle();
	zassert_true(bt_dev.le.rl_entries > bt_dev.le.rl_size, "The controller resolves");
	(void)ctlr_log();
}

static ZTEST(gap_async_connect, test_host_resolving)
{
	host_resolving_set();

	zassert_ok(connect());
	EXPECT_EVENTS("");
	EXPECT_CMDS(SCAN_START);

	/* A second one is refused, and does not take the scanner from the first one */
	zassert_ok(connect_second());
	EXPECT_EVENTS("second=-EALREADY");
	EXPECT_CMDS("");

	ctlr_report_legacy(&test_peer);
	settle();
	EXPECT_CMDS("S0 I");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("connect=0 C=0");
}

static int scan_stop_sync(void)
{
	return bt_le_scan_stop();
}

/* The peer has been found: nothing waits for the commands that create the connection then, and the
 * attempt can be given up between them
 */
static ZTEST(gap_async_connect, test_host_resolving_found)
{
	host_resolving_set();

	/* While the scanner is being stopped */
	zassert_ok(connect());
	settle();
	ctlr_hold("S0");
	ctlr_report_legacy(&test_peer);
	ctlr_held_wait();
	(void)ctlr_log();
	zexpect_equal(call_on_workq(scan_stop_sync), -EBUSY);
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("connect=-ECANCELED");
	ctlr_release();
	EXPECT_CMDS("");

	/* While the controller is told to create the connection */
	zassert_ok(connect());
	settle();
	(void)ctlr_log();
	ctlr_hold("I");
	ctlr_report_legacy(&test_peer);
	ctlr_held_wait();
	EXPECT_CMDS("S0 I");
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("");
	ctlr_release();
	EXPECT_CMDS("IC");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("connect=-ECANCELED");

	/* The controller refuses to */
	zassert_ok(connect());
	settle();
	ctlr_refuse("I", BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	ctlr_report_legacy(&test_peer);
	EXPECT_EVENTS("connect=-ECONNREFUSED");
	zexpect_false(ctlr.scanning || ctlr.initiating);
}

static int disconnect_pending(void)
{
	struct bt_conn *found = pending();
	int err = bt_conn_disconnect(found, BT_HCI_ERR_REMOTE_USER_TERM_CONN);

	bt_conn_unref(found);

	return err;
}

/* It ends whatever the reason is that somebody gives it up with */
static ZTEST(gap_async_connect, test_host_resolving_no_reason)
{
	struct bt_conn *found;

	host_resolving_set();
	zassert_ok(connect());
	settle();
	found = pending();
	zassert_ok(bt_conn_disconnect(found, BT_HCI_ERR_SUCCESS));
	bt_conn_unref(found);
	EXPECT_EVENTS("connect=-ECANCELED");
	zexpect_false(ctlr.scanning);
}

/* An attempt that has not got to the controller ends where it is given up, and that can be a thread
 * of the application
 */
static ZTEST(gap_async_connect, test_host_resolving_given_up)
{
	host_resolving_set();

	/* While the scanner is being started: that goes on, and it is stopped */
	ctlr_hold("SP");
	zassert_ok(connect());
	ctlr_held_wait();
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("connect=-ECANCELED");
	ctlr_release();
	EXPECT_EVENTS("");
	zexpect_false(ctlr.scanning);
	(void)ctlr_log();

	/* The scanner is refused */
	ctlr_refuse("S1", BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(connect());
	EXPECT_EVENTS("connect=-EACCES");

	/* The Host looks for the peer */
	zassert_ok(connect());
	EXPECT_EVENTS("");
	zexpect_true(ctlr.scanning);
	bt_async_cancel(&connect_op.op);
	EXPECT_EVENTS("connect=-ECANCELED");
	zexpect_false(ctlr.scanning);

	zassert_ok(connect());
	(void)k_sleep(K_SECONDS(CONFIG_BT_CREATE_CONN_TIMEOUT));
	EXPECT_EVENTS("connect=-ETIMEDOUT");
	zexpect_false(ctlr.scanning);

	/* By another thread, also before the scanner runs */
	zassert_ok(connect());
	settle();
	call_start(0U, disconnect_pending);
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("connect=-ECANCELED");
	zexpect_false(ctlr.scanning);

	ctlr_hold("SP");
	zassert_ok(connect());
	ctlr_held_wait();
	call_start(0U, disconnect_pending);
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("connect=-ECANCELED");
	ctlr_release();
	settle();
	zexpect_false(ctlr.scanning);
	zexpect_is_null(conn);

	/* With the synchronous function and an operation to give it up */
	zassert_ok(bt_conn_le_create(&test_peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				     &conn));
	zassert_ok(disconnect());
	EXPECT_EVENTS("disconnect=0 C=19");
	zexpect_false(ctlr.scanning);
	bt_conn_unref(conn);
	conn = NULL;

	/* By somebody who has looked it up, in the other way */
	zassert_ok(connect());
	settle();
	{
		struct bt_conn *found = pending();

		zassert_ok(bt_conn_disconnect_async(found, BT_HCI_ERR_REMOTE_USER_TERM_CONN,
						    &disconnect_op.op));
		bt_conn_unref(found);
	}
	EXPECT_EVENTS("connect=-ECANCELED disconnect=0");
	zexpect_false(ctlr.scanning);
}
