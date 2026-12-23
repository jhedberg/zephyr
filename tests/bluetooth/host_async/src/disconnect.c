/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr.h"
#include "host/conn_internal.h"
#include "host/hci_core.h"

#define REASON BT_HCI_ERR_REMOTE_USER_TERM_CONN

/* Longer than the Host waits for the response to a command */
#define PAST_DEADLINE K_SECONDS(11)

static struct bt_conn *conn;

static void disconnect_before(void *fixture)
{
	test_before(fixture);
	conn = test_connect(0U);
}

static void disconnect_after(void *fixture)
{
	test_after(fixture);
	bt_conn_drop(&conn);
}

/* The Controller holds its response to the scripted command back */
static void hold_disconnect(uint8_t status)
{
	ctlr_script.opcode = BT_HCI_OP_DISCONNECT;
	ctlr_script.status = status;
	ctlr_script.is_held = true;
}

static uint8_t conn_state(void)
{
	struct bt_conn_info info;

	zassert_ok(bt_conn_get_info(conn, &info));

	return info.state;
}

static ZTEST(async_disconnect, test_completes_when_down)
{
	struct test_op op;

	test_op_init(&op);
	ctlr_hold_disconn(true);
	hold_disconnect(BT_HCI_ERR_SUCCESS);

	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	test_settle();
	zassert_equal(atomic_get(&ctlr_script.count), 1);
	zexpect_equal(op.count, 0U, "Completed before the Controller had responded");

	ctlr_script_respond();
	test_settle();
	zexpect_equal(op.count, 0U, "Completed before the connection was down");

	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_LOCALHOST_TERM_CONN);
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
	zexpect_true(op.seq < test_conn_events.disconnected_seq);
}

static ZTEST(async_disconnect, test_completes_before_event)
{
	struct test_op op;

	test_op_init(&op);

	/* The response and the event come back to back */
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zassert_equal(test_conn_events.disconnected, 1U);
	zexpect_true(op.seq < test_conn_events.disconnected_seq);
}

static ZTEST(async_disconnect, test_refused_by_controller)
{
	struct test_op op;

	test_op_init(&op);
	hold_disconnect(BT_HCI_ERR_CMD_DISALLOWED);
	ctlr_script.is_held = false;

	/* What bt_conn_disconnect() can only log */
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), -EACCES);
	zexpect_equal(conn_state(), BT_CONN_STATE_CONNECTED);

	ctlr_script.opcode = 0U;
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
}

static ZTEST(async_disconnect, test_not_sent)
{
	struct test_op op;

	test_op_init(&op);
	ctlr_script.opcode = BT_HCI_OP_DISCONNECT;
	ctlr_script.send_err = -EIO;

	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), -EIO);
	zexpect_equal(conn_state(), BT_CONN_STATE_CONNECTED);
}

static ZTEST(async_disconnect, test_unknown_to_controller)
{
	struct test_op op;

	test_op_init(&op);
	hold_disconnect(BT_HCI_ERR_UNKNOWN_CONN_ID);
	ctlr_script.is_held = false;

	/* The connection is gone, so this is a success */
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
	zexpect_true(op.seq < test_conn_events.disconnected_seq);
}

static ZTEST(async_disconnect, test_peer_is_first)
{
	struct test_op op;

	test_op_init(&op);

	/* While the Controller has the command */
	hold_disconnect(BT_HCI_ERR_UNKNOWN_CONN_ID);
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	test_settle();
	ctlr_disconn_complete(CTLR_HANDLE(0), REASON);
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
	zexpect_true(op.seq < test_conn_events.disconnected_seq);

	/* The late response has no operation any more */
	ctlr_script_respond();
	test_settle();
	zexpect_equal(op.count, 1U);

	/* It is down already */
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(atomic_get(&ctlr_script.count), 1);
}

static ZTEST(async_disconnect, test_two)
{
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);

	/* The second one is judged by what the first one has left: here a connection that is up */
	hold_disconnect(BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &a.op));
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &b.op));
	test_settle();
	zexpect_equal(atomic_get(&ctlr_script.count), 1);

	ctlr_script_respond();
	zexpect_equal(test_op_wait(&a), -EACCES);
	test_settle();
	zexpect_equal(b.count, 0U);
	zexpect_equal(atomic_get(&ctlr_script.count), 2);

	/* and here one that is going. It is down before the second one has its turn. */
	ctlr_hold_disconn(true);
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &a.op));
	ctlr_script.status = BT_HCI_ERR_SUCCESS;
	ctlr_script_respond();
	test_settle();
	zexpect_equal(a.count + b.count, 1U, "Completed before the connection was down");
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_LOCALHOST_TERM_CONN);
	zexpect_equal(test_op_wait(&b), 0);
	zexpect_equal(test_op_wait(&a), 0);
	test_settle();
	zexpect_equal(atomic_get(&ctlr_script.count), 2);
	zexpect_true(a.seq < test_conn_events.disconnected_seq);
}

static struct k_sem workq_release;

static void workq_wait(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)k_sem_take(&workq_release, K_FOREVER);
}

static struct test_op first_op;
static struct test_op next_op;

static void disconnect_next(struct test_op *op)
{
	ARG_UNUSED(op);

	zexpect_ok(bt_conn_disconnect_async(conn, REASON, &next_op.op));
}

static void disconnect_and_cancel(struct k_work *work)
{
	ARG_UNUSED(work);

	zexpect_ok(bt_conn_disconnect_async(conn, REASON, &first_op.op));
	bt_async_cancel(&first_op.op);
}

/* An operation has completed already when the connection goes, but its callback has not been
 * invoked yet, and submits another one
 */
static ZTEST(async_disconnect, test_submits_when_down)
{
	struct k_work wait_work, work;

	test_op_init(&next_op);
	test_op_init(&first_op);
	first_op.then = disconnect_next;

	/* The Host handles the event first, then the operation is submitted, and then the Host
	 * tells of the disconnection
	 */
	(void)k_sem_init(&workq_release, 0U, 1U);
	k_work_init(&wait_work, workq_wait);
	k_work_init(&work, disconnect_and_cancel);
	zassert_true(bt_work_submit(&wait_work) >= 0);
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	test_settle();
	zassert_true(bt_work_submit(&work) >= 0);
	k_sem_give(&workq_release);
	test_settle();

	zexpect_equal(first_op.result, -ECANCELED);
	zexpect_equal(next_op.result, 0);
	zassert_equal(test_conn_events.disconnected, 1U);
	zexpect_true(next_op.seq < test_conn_events.disconnected_seq);
}

/* The controller has accepted the request, and then tells that the disconnection has failed */
static ZTEST(async_disconnect, test_fails_when_accepted)
{
	struct test_op op;

	test_op_init(&op);
	ctlr_hold_disconn(true);
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	test_settle();
	zexpect_equal(op.count, 0U);
	ctlr_disconn_failed(CTLR_HANDLE(0), BT_HCI_ERR_CMD_DISALLOWED);
	zexpect_equal(test_op_wait(&op), -EACCES);
	zexpect_equal(conn_state(), BT_CONN_STATE_CONNECTED);

	ctlr_hold_disconn(false);
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
}

static ZTEST(async_disconnect, test_joins_sync_disconnect)
{
	struct test_op op;

	test_op_init(&op);

	/* bt_conn_disconnect() has sent the command, whose response is what the operation is for */
	hold_disconnect(BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(bt_conn_disconnect(conn, REASON));
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	test_settle();
	zexpect_equal(op.count, 0U);
	zexpect_equal(atomic_get(&ctlr_script.count), 1);

	/* A cancel does not decide what the controller has yet to: the connection can stay up */
	bt_async_cancel(&op.op);
	test_settle();
	zexpect_equal(op.count, 0U);

	ctlr_script_respond();
	zexpect_equal(test_op_wait(&op), -EACCES);
	zexpect_equal(conn_state(), BT_CONN_STATE_CONNECTED);

	/* And when it accepts, the connection goes without the operation */
	ctlr_hold_disconn(true);
	ctlr_script.status = BT_HCI_ERR_SUCCESS;
	zassert_ok(bt_conn_disconnect(conn, REASON));
	test_settle();
	ctlr_script_respond();
	test_settle();
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	test_settle();
	bt_async_cancel(&op.op);
	zexpect_equal(test_op_wait(&op), -EINPROGRESS);
	zexpect_equal(atomic_get(&ctlr_script.count), 2);
}

static ZTEST(async_disconnect, test_cancel)
{
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);
	hold_disconnect(BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &a.op));
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &b.op));
	test_settle();

	/* One that waits for its turn is cancelled, one that is with the Controller is not */
	bt_async_cancel(&b.op);
	bt_async_cancel(&a.op);
	zexpect_equal(test_op_wait(&b), -ECANCELED);
	test_settle();
	zexpect_equal(a.count, 0U);

	ctlr_script_respond();
	zexpect_equal(test_op_wait(&a), -EACCES);
	test_settle();
	zexpect_equal(atomic_get(&ctlr_script.count), 1);
}

/* The wait for a peer that does not respond: the application gets its operation back, and the
 * connection goes down without it
 */
static ZTEST(async_disconnect, test_cancel_accepted)
{
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);
	ctlr_hold_disconn(true);
	hold_disconnect(BT_HCI_ERR_SUCCESS);

	/* Before the response, which decides whether the connection stays up */
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &a.op));
	test_settle();
	bt_async_cancel(&a.op);
	test_settle();
	zexpect_equal(a.count, 0U);
	ctlr_script_respond();
	zexpect_equal(test_op_wait(&a), -EINPROGRESS);

	/* After it, for another operation that has joined */
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &b.op));
	test_settle();
	zexpect_equal(b.count, 0U);
	bt_async_cancel(&b.op);
	zexpect_equal(test_op_wait(&b), -EINPROGRESS);
	zexpect_equal(test_conn_events.disconnected, 0U);

	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_LOCALHOST_TERM_CONN);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
	zexpect_equal(atomic_get(&ctlr_script.count), 1);
	zexpect_equal(a.count + b.count, 2U);
}

static ZTEST(async_disconnect, test_refused_call)
{
	struct test_op op;

	test_op_init(&op);
	zexpect_equal(bt_conn_disconnect_async(conn, BT_HCI_ERR_SUCCESS, &op.op), -EINVAL);
	zexpect_equal(bt_conn_disconnect_async(conn, REASON, NULL), -EINVAL);
	test_settle();
	zexpect_equal(op.count, 0U);
	zexpect_equal(conn_state(), BT_CONN_STATE_CONNECTED);
}

static ZTEST(async_disconnect, test_submission_does_not_wait)
{
	const uint8_t value = 0U;
	struct test_op op;

	test_op_init(&op);

	/* The Host holds its lock while the driver sends */
	ctlr_block_send(true);
	zassert_ok(bt_gatt_write_without_response(conn, 1U, &value, sizeof(value),
						  false));
	test_settle();
	zassert_true(ctlr_is_send_blocked());

	zassert_ok(bt_conn_disconnect_async(conn, REASON, &op.op));
	bt_async_cancel(&op.op);

	ctlr_block_send(false);
	zexpect_equal(test_op_wait(&op), -ECANCELED);
}

static ZTEST(async_disconnect, test_disable)
{
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);
	ctlr_hold_disconn(true);

	zassert_ok(bt_conn_disconnect_async(conn, REASON, &a.op));
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &b.op));
	zassert_ok(bt_disable());

	/* Which of the two bt_disable() has ended is not the point */
	zexpect_equal(a.count, 1U);
	zexpect_equal(b.count, 1U);
	zexpect_not_equal(a.result, TEST_NO_RESULT);
	zexpect_not_equal(b.result, TEST_NO_RESULT);
	zexpect_equal(bt_conn_disconnect_async(conn, REASON, &a.op), -EHOSTDOWN);
}

static ZTEST(async_disconnect, test_controller_lost)
{
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);
	ctlr_set_silent(true);

	zassert_ok(bt_conn_disconnect_async(conn, REASON, &a.op));
	zassert_ok(bt_conn_disconnect_async(conn, REASON, &b.op));
	k_sleep(PAST_DEADLINE);

	/* Neither an assertion, as for a synchronous command, nor an operation that never ends */
	zexpect_equal(a.count, 1U);
	zexpect_equal(a.result, -EHOSTDOWN);
	zexpect_equal(b.count, 1U);
	zexpect_equal(b.result, -EHOSTDOWN);
	zexpect_equal(bt_conn_disconnect_async(conn, REASON, &a.op), -EHOSTDOWN);
}

static struct test_op nested;

static void disconnect_nested(struct bt_conn *c)
{
	zassert_ok(bt_conn_disconnect_async(c, REASON, &nested.op));
}

/* A peripheral that advertises to one peer has an object for the connection before that is up */
static ZTEST(async_disconnect, test_not_established)
{
	const bt_addr_le_t peer = {
		.type = BT_ADDR_LE_RANDOM,
		.a.val = {0x33U, 0x00U, 0x00U, 0x00U, 0x00U, 0xc0U},
	};
	struct bt_conn *pending;
	struct test_op op;

	test_op_init(&op);
	zassert_ok(bt_le_adv_start(BT_LE_ADV_CONN_DIR(&peer), NULL, 0U, NULL, 0U));
	pending = bt_conn_lookup_state_le(BT_ID_DEFAULT, &peer, BT_CONN_ADV_DIR_CONNECTABLE);
	zassert_not_null(pending);
	zassert_ok(bt_conn_disconnect_async(pending, REASON, &op.op));
	zexpect_equal(test_op_wait(&op), -EAGAIN);
	bt_conn_unref(pending);
	zexpect_ok(bt_le_adv_stop());
}

static ZTEST(async_disconnect, test_from_connected)
{
	test_op_init(&nested);
	test_conn_events.on_connected = disconnect_nested;
	test_link_up(1U);
	zexpect_equal(test_op_wait(&nested), 0);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
}

ZTEST_SUITE(async_disconnect, NULL, NULL, disconnect_before, disconnect_after, NULL);
