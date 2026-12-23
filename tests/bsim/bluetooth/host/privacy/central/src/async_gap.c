/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* A central and a peripheral that connect again and again, with asynchronous operations that are
 * started in callbacks, while their private addresses rotate. The peripheral leaves the central
 * without an answer for longer than an address lasts in between, so that the central has to pause
 * the creation of the connection for its new address.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/util.h>

#include "babblekit/testcase.h"
#include "bstests.h"

#define RPA_TIMEOUT_S 1U
#define CONNECTIONS   6U

/* The first advertising event of the peripheral is over by then, and the second one not */
#define ADV_BREAK_AFTER K_MSEC(20)
#define ADV_BREAK       K_MSEC(2500)

static K_SEM_DEFINE(done_sem, 0, 1);

static void op_done(struct bt_async_op *op, int result)
{
	TEST_ASSERT(result == 0, "An operation failed (%d)", result);
}

static BT_ASYNC_OP_DEFINE(start_op, op_done);
static BT_ASYNC_OP_DEFINE(stop_op, op_done);
static BT_ASYNC_OP_DEFINE(conn_op, op_done);

static struct bt_conn *conn;
static unsigned int connected_cnt;
static unsigned int disconnected_cnt;

/* The central */

static bt_addr_le_t last_addr;
static unsigned int addr_cnt;
static int64_t create_ms;
static int64_t longest_ms;

static void scan(void)
{
	int err;

	err = bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE_CONTINUOUS, &start_op);
	TEST_ASSERT(err == 0, "Scanning not started (err %d)", err);
}

static void recv(const struct bt_le_scan_recv_info *info, struct net_buf_simple *buf)
{
	int err;

	ARG_UNUSED(buf);

	if ((info->adv_props & BT_GAP_ADV_PROP_CONNECTABLE) == 0U ||
	    (info->adv_props & BT_GAP_ADV_PROP_SCAN_RESPONSE) != 0U) {
		return;
	}

	err = bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op);
	if (err == -EBUSY) {
		/* The report before this one has got here */
		return;
	}

	TEST_ASSERT(err == 0, "Scanner not stopped (err %d)", err);

	if (!bt_addr_le_eq(info->addr, &last_addr)) {
		bt_addr_le_copy(&last_addr, info->addr);
		addr_cnt++;
	}

	create_ms = k_uptime_get();
	err = bt_conn_le_connect_async(BT_DEV_DEFAULT, info->addr, BT_CONN_LE_CREATE_CONN,
				       BT_LE_CONN_PARAM_DEFAULT, &conn, &conn_op);
	TEST_ASSERT(err == 0, "No connection attempt (err %d)", err);
}

static void central_connected(struct bt_conn *c, uint8_t err)
{
	int ret;

	TEST_ASSERT(err == 0U, "Not connected (err 0x%02x)", err);
	TEST_ASSERT(c == conn, "Connected before the operation has written the connection");

	connected_cnt++;
	longest_ms = MAX(longest_ms, k_uptime_get() - create_ms);

	ret = bt_conn_disconnect_async(c, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &conn_op);
	TEST_ASSERT(ret == 0, "Not disconnecting (err %d)", ret);
}

static void central_disconnected(struct bt_conn *c, uint8_t reason)
{
	disconnected_cnt++;
	bt_conn_unref(conn);
	conn = NULL;

	if (disconnected_cnt == CONNECTIONS) {
		k_sem_give(&done_sem);
	} else {
		scan();
	}
}

static struct bt_conn_cb central_cb = {
	.connected = central_connected,
	.disconnected = central_disconnected,
};

static struct bt_le_scan_cb scan_cb = {
	.recv = recv,
};

static void enable(struct bt_conn_cb *cb)
{
	int err;

	err = bt_conn_cb_register(cb);
	TEST_ASSERT(err == 0, "Callbacks not registered (err %d)", err);
	err = bt_enable(NULL);
	TEST_ASSERT(err == 0, "Bluetooth init failed (err %d)", err);
	err = bt_le_set_rpa_timeout(RPA_TIMEOUT_S);
	TEST_ASSERT(err == 0, "Failed to set the RPA timeout (err %d)", err);
}

static void central_main(void)
{
	int err;

	enable(&central_cb);
	err = bt_le_scan_cb_register(&scan_cb);
	TEST_ASSERT(err == 0, "Callbacks not registered (err %d)", err);

	scan();
	(void)k_sem_take(&done_sem, K_FOREVER);

	TEST_ASSERT(connected_cnt == CONNECTIONS, "%u connections", connected_cnt);
	TEST_ASSERT(addr_cnt > 1U, "The peripheral has kept its address");
	TEST_ASSERT(longest_ms > (int64_t)RPA_TIMEOUT_S * MSEC_PER_SEC,
		    "No creation has outlasted an address (%lld ms)", longest_ms);

	err = bt_disable();
	TEST_ASSERT(err == 0, "Disabling failed (err %d)", err);

	TEST_PASS("Central done");
}

/* The peripheral */

/* The central looks for the address that it has got a report from. A private one of the peripheral
 * would not last for the break.
 */
static bool has_break;
static bool is_in_break;

static void adv_start(void)
{
	const struct bt_le_adv_param param = {
		.id = BT_ID_DEFAULT,
		.options = BT_LE_ADV_OPT_CONN | (has_break ? BT_LE_ADV_OPT_USE_IDENTITY : 0U),
		.interval_min = BT_GAP_ADV_FAST_INT_MIN_1,
		.interval_max = BT_GAP_ADV_FAST_INT_MAX_1,
	};
	int err;

	err = bt_le_adv_start_async(BT_DEV_DEFAULT, &param, NULL, 0U, NULL, 0U, &start_op);
	TEST_ASSERT(err == 0, "Advertising not started (err %d)", err);
}

static void adv_break_end(struct k_work *work)
{
	is_in_break = false;
	adv_start();
}

static K_WORK_DELAYABLE_DEFINE(adv_break_end_work, adv_break_end);

static void adv_break_begin(struct k_work *work)
{
	int err;

	if (connected_cnt != disconnected_cnt) {
		/* The advertiser has got a connection already */
		return;
	}

	is_in_break = true;
	err = bt_le_adv_stop_async(BT_DEV_DEFAULT, &stop_op);
	TEST_ASSERT(err == 0, "Advertising not stopped (err %d)", err);
	(void)k_work_schedule(&adv_break_end_work, ADV_BREAK);
}

static K_WORK_DELAYABLE_DEFINE(adv_break_begin_work, adv_break_begin);

static void peripheral_connected(struct bt_conn *c, uint8_t err)
{
	TEST_ASSERT(err == 0U, "Not connected (err 0x%02x)", err);
	connected_cnt++;
	/* No break if it has just begun */
	is_in_break = false;
	(void)k_work_cancel_delayable(&adv_break_end_work);
}

static void peripheral_disconnected(struct bt_conn *c, uint8_t reason)
{
	disconnected_cnt++;
}

/* The object of the last connection is free: the advertiser needs one */
static void peripheral_recycled(void)
{
	if (is_in_break) {
		/* The object is that of the advertiser that has been stopped */
		return;
	}

	if (disconnected_cnt == CONNECTIONS) {
		k_sem_give(&done_sem);
		return;
	}

	has_break = !has_break;
	adv_start();
	if (has_break) {
		(void)k_work_schedule(&adv_break_begin_work, ADV_BREAK_AFTER);
	}
}

static struct bt_conn_cb peripheral_cb = {
	.connected = peripheral_connected,
	.disconnected = peripheral_disconnected,
	.recycled = peripheral_recycled,
};

static void peripheral_main(void)
{
	int err;

	enable(&peripheral_cb);
	adv_start();
	(void)k_sem_take(&done_sem, K_FOREVER);

	err = bt_disable();
	TEST_ASSERT(err == 0, "Disabling failed (err %d)", err);

	TEST_PASS("Peripheral done");
}

static const struct bst_test_instance async_gap_tests[] = {
	{
		.test_id = "async_gap_central",
		.test_descr = "Scans and connects in callbacks that do not wait",
		.test_main_f = central_main,
	},
	{
		.test_id = "async_gap_peripheral",
		.test_descr = "Advertises in callbacks that do not wait",
		.test_main_f = peripheral_main,
	},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_async_gap_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, async_gap_tests);
}
