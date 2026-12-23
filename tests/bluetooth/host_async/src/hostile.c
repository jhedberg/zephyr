/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* Several operations of different kinds at a time, ended in every way at every point that the peer
 * lets a test stop at. Whatever happens, each of them completes exactly once.
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>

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
#include "peer.h"

/* A value that takes several requests with the default ATT_MTU */
#define LONG_LEN 50U

/* One more than the requests that the operations below take */
#define STAGE_CNT 16U

static struct bt_conn *conns[CONFIG_BT_MAX_CONN];

/* What the operations of a connection use */
static struct {
	struct bt_gatt_read_params read;
	struct bt_gatt_write_params write;
	struct bt_gatt_subscribe_params sub;
	struct bt_gatt_discover_params discover;
	struct bt_gatt_read_params last_read;
} params[CONFIG_BT_MAX_CONN];

enum {
	OP_READ,
	OP_WRITE,
	OP_SUBSCRIBE,
	OP_DISCOVER,
	OP_LAST_READ,
	OP_DISCONNECT,
	OP_CNT,
};

static struct test_op ops[CONFIG_BT_MAX_CONN][OP_CNT];

static const uint8_t value[LONG_LEN];

static uint8_t read_func(struct bt_conn *conn, uint8_t err, struct bt_gatt_read_params *p,
			 const void *data, uint16_t len)
{
	return BT_GATT_ITER_CONTINUE;
}

static uint8_t discover_func(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			     struct bt_gatt_discover_params *p)
{
	return BT_GATT_ITER_CONTINUE;
}

static uint8_t notify_func(struct bt_conn *conn, struct bt_gatt_subscribe_params *p,
			   const void *data, uint16_t len)
{
	return BT_GATT_ITER_CONTINUE;
}

/* Submits one operation of each kind on a connection, without waiting for any of them */
static void submit_all(unsigned int idx, bool with_disconnect)
{
	params[idx].read = (struct bt_gatt_read_params){
		.func = read_func,
		.handle_count = 1U,
		.single.handle = PEER_VAL_HANDLE,
	};
	params[idx].write = (struct bt_gatt_write_params){
		.handle = PEER_VAL_HANDLE,
		.data = value,
		.length = sizeof(value),
	};
	params[idx].sub = (struct bt_gatt_subscribe_params){
		.notify = notify_func,
		.value_handle = PEER_VAL_HANDLE,
		.ccc_handle = PEER_CCC_HANDLE,
		.value = BT_GATT_CCC_NOTIFY,
	};
	params[idx].discover = (struct bt_gatt_discover_params){
		.func = discover_func,
		.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE,
		.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE,
		.type = BT_GATT_DISCOVER_PRIMARY,
	};
	params[idx].last_read = params[idx].read;

	for (size_t i = 0U; i < OP_CNT; i++) {
		test_op_init(&ops[idx][i]);
	}

	zassert_ok(bt_gatt_read_async(conns[idx], &params[idx].read, &ops[idx][OP_READ].op));
	zassert_ok(bt_gatt_write_async(conns[idx], &params[idx].write, &ops[idx][OP_WRITE].op));
	zassert_ok(bt_gatt_subscribe_async(conns[idx], &params[idx].sub,
					   &ops[idx][OP_SUBSCRIBE].op));
	zassert_ok(bt_gatt_discover_async(conns[idx], &params[idx].discover,
					  &ops[idx][OP_DISCOVER].op));
	zassert_ok(bt_gatt_read_async(conns[idx], &params[idx].last_read,
				      &ops[idx][OP_LAST_READ].op));
	if (with_disconnect) {
		zassert_ok(bt_conn_disconnect_async(conns[idx], BT_HCI_ERR_REMOTE_USER_TERM_CONN,
						    &ops[idx][OP_DISCONNECT].op));
	}
}

/* Every operation has completed once, with 0 or the given result, or without its connection if one
 * of them was to disconnect that, and has. A cancel does not hold that up once it has started.
 */
static void check_all(unsigned int idx, bool with_disconnect, int err, unsigned int stage)
{
	const bool is_disconnected =
		with_disconnect && (ops[idx][OP_DISCONNECT].result == 0 ||
				    ops[idx][OP_DISCONNECT].result == -EINPROGRESS);

	for (size_t i = 0U; i < (with_disconnect ? OP_CNT : OP_DISCONNECT); i++) {
		zexpect_equal(ops[idx][i].count, 1U, "Operation %zu of %u completed %u times in %u",
			      i, idx, ops[idx][i].count, stage);
		zexpect_true(ops[idx][i].result == 0 || ops[idx][i].result == err ||
			     (is_disconnected && ops[idx][i].result ==
						 ((i == OP_DISCONNECT) ? -EINPROGRESS : -ENOTCONN)),
			     "Operation %zu of %u completed with %d in %u", i, idx,
			     ops[idx][i].result, stage);
	}
}

/* Lets the peer respond to this many requests of the first connection */
static void respond(unsigned int count)
{
	while (count > 0U && peer_respond(CTLR_HANDLE(0))) {
		test_settle();
		count--;
	}
}

static void hostile_after(void *fixture)
{
	test_after(fixture);

	ARRAY_FOR_EACH_PTR(conns, conn) {
		if (*conn != NULL) {
			bt_conn_drop(conn);
		}
	}
}

static ZTEST(async_hostile, test_link_lost_at_every_stage)
{
	for (unsigned int stage = 0U; stage < STAGE_CNT; stage++) {
		peer_reset();
		peer.is_held = true;
		conns[0] = test_connect(0U);
		submit_all(0U, false);
		if (stage > 0U) {
			test_settle();
			respond(stage - 1U);
		}

		/* The first one is before anything has been started */
		ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
		test_settle();
		check_all(0U, false, -ENOTCONN, stage);

		for (size_t i = 0U; i < OP_DISCONNECT; i++) {
			zexpect_true(ops[0][i].seq < test_conn_events.disconnected_seq,
				     "Operation %zu completed after disconnected in %u", i, stage);
		}

		bt_conn_drop(&conns[0]);
		test_settle();
	}
}

static ZTEST(async_hostile, test_cancel_at_every_stage)
{
	for (unsigned int stage = 0U; stage < STAGE_CNT; stage++) {
		peer_reset();
		peer.is_held = true;
		conns[0] = test_connect(0U);
		submit_all(0U, true);
		if (stage > 0U) {
			test_settle();
			respond(stage - 1U);
		}

		for (size_t i = 0U; i < OP_CNT; i++) {
			bt_async_cancel(&ops[0][i].op);
			/* And once more, which must not cancel the end of a write */
			bt_async_cancel(&ops[0][i].op);
		}

		test_settle();
		peer.is_held = false;
		respond(STAGE_CNT);
		test_settle();
		check_all(0U, true, -ECANCELED, stage);

		/* No part of the write is left with the peer */
		if (ops[0][OP_WRITE].result == -ECANCELED) {
			zexpect_equal(peer.val_len, 4U, "The peer has written in %u", stage);
		}

		if (ops[0][OP_DISCONNECT].result != 0) {
			ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
		}

		test_settle();
		bt_conn_drop(&conns[0]);
		test_settle();
	}
}

static ZTEST(async_hostile, test_disable_at_every_stage)
{
	for (unsigned int stage = 0U; stage < STAGE_CNT; stage++) {
		peer_reset();
		peer.is_held = true;
		conns[0] = test_connect(0U);
		submit_all(0U, false);
		if (stage > 0U) {
			test_settle();
			respond(stage - 1U);
		}

		zassert_ok(bt_disable());
		check_all(0U, false, -EHOSTDOWN, stage);

		if (ops[0][OP_SUBSCRIBE].result == 0) {
			/* The Host has the subscription until its callback has been told */
			test_settle();
		}

		/* What the operations have used is gone */
		(void)memset(ops, 0xa5, sizeof(ops));
		(void)memset(params, 0xa5, sizeof(params));

		bt_conn_drop(&conns[0]);
		zassert_ok(bt_enable(NULL));
		test_settle();
	}
}

static ZTEST(async_hostile, test_disconnect_behind_everything)
{
	/* The disconnect waits only for its turn, so what is under way ends with it */
	conns[0] = test_connect(0U);
	submit_all(0U, true);
	test_settle();
	check_all(0U, true, -ENOTCONN, 0U);
	zexpect_equal(ops[0][OP_DISCONNECT].result, 0);
	zexpect_equal(test_conn_events.disconnected, 1U);
}

static ZTEST(async_hostile, test_disable_with_all_connections)
{
	peer.is_held = true;
	ARRAY_FOR_EACH(conns, i) {
		conns[i] = test_connect(i);
	}

	ARRAY_FOR_EACH(conns, i) {
		submit_all(i, false);
	}

	test_settle();
	zassert_ok(bt_disable());

	ARRAY_FOR_EACH(conns, i) {
		check_all(i, false, -EHOSTDOWN, 0U);
	}
}

static int disable_err;
static unsigned int completed_in_callback;

static void disable_in_callback(struct test_op *op)
{
	ARG_UNUSED(op);

	disable_err = bt_disable();
	completed_in_callback = 0U;

	ARRAY_FOR_EACH(conns, i) {
		for (size_t j = 0U; j < OP_DISCONNECT; j++) {
			completed_in_callback += ops[i][j].count;
		}
	}
}

static ZTEST(async_hostile, test_disable_in_callback_with_all_connections)
{
	peer.is_held = true;
	disable_err = TEST_NO_RESULT;
	ARRAY_FOR_EACH(conns, i) {
		conns[i] = test_connect(i);
		submit_all(i, false);
	}

	ops[0][OP_READ].then = disable_in_callback;
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();

	zassert_ok(disable_err);
	zexpect_equal(completed_in_callback, 1U, "Callbacks nested in the one that disables");
	ARRAY_FOR_EACH(conns, i) {
		check_all(i, false, -EHOSTDOWN, 0U);
	}
}

static struct test_op nested[4];
static struct bt_gatt_read_params nested_params[4];

/* Submits a read from wherever it is called */
static void submit_nested(size_t idx)
{
	if (nested[idx].count > 0U || nested[idx].op.done == NULL) {
		return;
	}

	nested_params[idx] = (struct bt_gatt_read_params){
		.func = read_func,
		.handle_count = 1U,
		.single.handle = PEER_VAL_HANDLE,
	};
	(void)bt_gatt_read_async(conns[0], &nested_params[idx], &nested[idx].op);
}

static uint8_t read_func_submits(struct bt_conn *conn, uint8_t err, struct bt_gatt_read_params *p,
				 const void *data, uint16_t len)
{
	/* On the Bluetooth workqueue */
	submit_nested(0U);

	return BT_GATT_ITER_CONTINUE;
}

static void done_submits(struct test_op *op)
{
	submit_nested(1U);
}

static void work_submits(struct k_work *work)
{
	submit_nested(2U);
}

static void disconnected_submits(struct bt_conn *conn)
{
	submit_nested(3U);
}

static ZTEST(async_hostile, test_submit_from_every_context)
{
	static K_WORK_DEFINE(work, work_submits);
	struct bt_gatt_read_params read = {
		.func = read_func_submits,
		.handle_count = 1U,
		.single.handle = PEER_VAL_HANDLE,
	};
	struct test_op op;

	conns[0] = test_connect(0U);
	ARRAY_FOR_EACH_PTR(nested, n) {
		test_op_init(n);
	}

	test_op_init(&op);
	op.then = done_submits;
	test_conn_events.on_disconnected = disconnected_submits;
	zassert_ok(bt_gatt_read_async(conns[0], &read, &op.op));
	zassert_true(k_work_submit(&work) >= 0);
	test_settle();

	for (size_t i = 0U; i < 3U; i++) {
		zexpect_equal(nested[i].count, 1U, "Context %zu", i);
		zexpect_equal(nested[i].result, 0, "Context %zu", i);
	}

	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	test_settle();
	zexpect_equal(nested[3].count, 1U);
	zexpect_equal(nested[3].result, -ENOTCONN);
}

static uint8_t read_func_disables(struct bt_conn *conn, uint8_t err, struct bt_gatt_read_params *p,
				  const void *data, uint16_t len)
{
	disable_err = bt_disable();

	return BT_GATT_ITER_CONTINUE;
}

static ZTEST(async_hostile, test_disable_in_data_callback)
{
	struct bt_gatt_read_params read = {
		.func = read_func_disables,
		.handle_count = 1U,
		.single.handle = PEER_VAL_HANDLE,
	};
	BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);
	int result;

	/* The operation that the callback is part of ends when it has returned, and not before */
	disable_err = TEST_NO_RESULT;
	peer.val_len = LONG_LEN;
	conns[0] = test_connect(0U);
	zassert_ok(bt_gatt_read_async(conns[0], &read, &op));
	zassert_ok(bt_async_wait(&op, TEST_TIMEOUT, &result));
	zexpect_equal(result, -EHOSTDOWN);
	zexpect_equal(disable_err, 0);
}

ZTEST_SUITE(async_hostile, NULL, NULL, test_before, hostile_after, NULL);
