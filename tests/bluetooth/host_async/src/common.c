/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr.h"
#include "host/hci_core.h"
#include "peer.h"

struct test_conn_record test_conn_events;

static unsigned int seq;

static void test_op_done(struct bt_async_op *op, int result)
{
	struct test_op *test = CONTAINER_OF(op, struct test_op, op);

	test->result = result;
	test->count++;
	test->seq = test_seq_next();
	test->is_in_host = bt_is_work_thread();
	k_sem_give(&test->done);

	if (test->then != NULL) {
		test->then(test);
	}
}

void test_op_init(struct test_op *op)
{
	*op = (struct test_op){
		.op = BT_ASYNC_OP_INIT(test_op_done),
		.result = TEST_NO_RESULT,
	};
	(void)k_sem_init(&op->done, 0U, K_SEM_MAX_LIMIT);
}

int test_op_wait(struct test_op *op)
{
	zassert_ok(k_sem_take(&op->done, TEST_TIMEOUT), "Operation %p did not complete", &op->op);

	return op->result;
}

void test_settle(void)
{
	k_msleep(1);
}

unsigned int test_seq_next(void)
{
	return ++seq;
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	test_conn_events.connected++;

	if (test_conn_events.on_connected != NULL) {
		test_conn_events.on_connected(conn);
	}
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	test_conn_events.disconnected++;
	test_conn_events.reason = reason;
	test_conn_events.disconnected_seq = test_seq_next();

	if (test_conn_events.on_disconnected != NULL) {
		test_conn_events.on_disconnected(conn);
	}
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
};

static bt_addr_le_t peer_addr(unsigned int idx)
{
	return (bt_addr_le_t){
		.type = BT_ADDR_LE_RANDOM,
		.a = { .val = { (uint8_t)(idx + 1U), 0x00, 0x00, 0x00, 0x00, 0xc0 } },
	};
}

void test_link_up(unsigned int idx)
{
	const bt_addr_le_t addr = peer_addr(idx);
	const unsigned int count = test_conn_events.connected;

	/* The advertiser is where a connection in the peripheral role gets its object from */
	zassert_ok(bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, NULL, 0U, NULL, 0U));
	ctlr_le_conn_complete(CTLR_HANDLE(idx), BT_HCI_ROLE_PERIPHERAL, BT_HCI_ERR_SUCCESS, &addr);
	test_settle();
	zassert_equal(test_conn_events.connected, count + 1U, "No connection");
}

struct bt_conn *test_connect(unsigned int idx)
{
	const bt_addr_le_t addr = peer_addr(idx);
	struct bt_conn *conn;

	test_link_up(idx);
	conn = bt_conn_lookup_addr_le(BT_ID_DEFAULT, &addr);
	zassert_not_null(conn);

	return conn;
}

void test_before(void *fixture)
{
	ARG_UNUSED(fixture);

	ctlr_reset();
	peer_reset();
	test_conn_events = (struct test_conn_record){ 0 };

	zassert_ok(bt_enable(NULL));
	test_settle();
	zassert_true(bt_is_ready());
}

void test_after(void *fixture)
{
	int err;

	ARG_UNUSED(fixture);

	/* A failed test may have left the Controller in any state */
	ctlr_reset();

	err = bt_disable();
	zassert_true(err == 0 || err == -EALREADY, "Not disabled (err %d)", err);
	test_settle();

	zassert_true(sys_slist_is_empty(&bt_dev.async.ops), "Operations left");
	zassert_equal(ctlr_error_cnt(), 0U);
}
