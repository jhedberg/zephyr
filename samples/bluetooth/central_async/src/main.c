/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* A central that has no thread of its own: each step starts the next one in its completion
 * callback, and nothing waits.
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/printk.h>

/* How long the central looks for the device that it has seen, in units of 10 ms */
#define CONNECT_TIMEOUT 500U

/* Only devices that are close */
#define RSSI_MIN -50

#define RUN_TIME K_SECONDS(60)

static struct bt_conn *conn;

static void scan_done(struct bt_async_op *op, int result)
{
	printk("Scanning (result %d)\n", result);
}

static void scan(void)
{
	static BT_ASYNC_OP_DEFINE(op, scan_done);
	int err;

	err = bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &op);
	if (err != 0 && err != -EHOSTDOWN) {
		printk("Scanning not started (%d)\n", err);
	}
}

static void disconnect_done(struct bt_async_op *op, int result)
{
	/* The disconnected callback goes on. An error leaves the connection up. */
	printk("Disconnected (result %d)\n", result);
}

static void connect_done(struct bt_async_op *op, int result)
{
	int err;

	if (result != 0) {
		/* -ETIMEDOUT: the device is not there any more. No connection to release. */
		printk("Not connected (result %d)\n", result);
		scan();
		return;
	}

	printk("Connected: %s\n", bt_conn_dst_str(conn));

	/* The operation is free again: use it for the next step */
	bt_async_op_init(op, disconnect_done);
	err = bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, op);
	if (err != 0) {
		printk("Disconnecting not started (%d)\n", err);
	}
}

static void scan_stop_done(struct bt_async_op *op, int result)
{
	/* If the scanner has not stopped and the controller needs that, connecting fails */
}

static void device_found(const struct bt_le_scan_recv_info *info, struct net_buf_simple *buf)
{
	static BT_ASYNC_OP_DEFINE(stop_op, scan_stop_done);
	static struct bt_async_op conn_op;
	struct bt_conn_le_create_param param = *BT_CONN_LE_CREATE_CONN;
	int err;

	if (info->adv_type != BT_GAP_ADV_TYPE_ADV_IND || info->rssi < RSSI_MIN) {
		return;
	}

	/* The two are carried out one after the other. Reports can still come until the scanner
	 * has stopped, with the first operation in progress: -EBUSY.
	 */
	err = bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op);
	if (err == 0) {
		param.timeout = CONNECT_TIMEOUT;
		bt_async_op_init(&conn_op, connect_done);
		err = bt_conn_le_connect_async(BT_DEV_DEFAULT, info->addr, &param,
					       BT_LE_CONN_PARAM_DEFAULT, &conn, &conn_op);
	}

	if (err != 0 && err != -EBUSY) {
		printk("Connecting not started (%d)\n", err);
	}
}

static void disconnected(struct bt_conn *c, uint8_t reason)
{
	printk("Disconnected: %s, reason 0x%02x\n", bt_conn_dst_str(c), reason);

	/* All operations of the connection have completed */
	bt_conn_drop(&conn);
	scan();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.disconnected = disconnected,
};

int main(void)
{
	static struct bt_le_scan_cb scan_callbacks = {
		.recv = device_found,
	};
	int err;

	err = bt_enable(NULL);
	if (err != 0) {
		printk("Bluetooth init failed (%d)\n", err);
		return 0;
	}

	(void)bt_le_scan_cb_register(&scan_callbacks);
	scan();

	/* The thread is free for something else, or could end here */
	k_sleep(RUN_TIME);

	/* Ends what is in progress. All callbacks for that have returned when this has. */
	err = bt_disable();
	printk("Bluetooth disabled (%d)\n", err);

	return 0;
}
