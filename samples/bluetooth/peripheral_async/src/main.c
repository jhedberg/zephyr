/*
 * SPDX-FileCopyrightText: Copyright (c) 2027 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#define MEASURE_INTERVAL K_MSEC(100)

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID16_ALL, BT_UUID_16_ENCODE(BT_UUID_ESS_VAL)),
};

static const struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

/* In hundredths of a degree Celsius */
static atomic_t temperature = ATOMIC_INIT(2000);

static ssize_t read_temperature(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
				uint16_t len, uint16_t offset)
{
	const int16_t value = sys_cpu_to_le16((int16_t)atomic_get(&temperature));

	return bt_gatt_attr_read(conn, attr, buf, len, offset, &value, sizeof(value));
}

BT_GATT_SERVICE_DEFINE(ess_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_ESS),
	BT_GATT_CHARACTERISTIC(BT_UUID_TEMPERATURE, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ, read_temperature, NULL, NULL),
	BT_GATT_CCC(NULL, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

#define TEMPERATURE_ATTR (&ess_svc.attrs[1])

static struct peer_state {
	struct bt_conn *conn;
	struct bt_async_op op;
	atomic_t is_busy;
	/* The value that the operation has borrowed */
	int16_t value;
} peers[CONFIG_BT_MAX_CONN];

static void notify_peer(struct peer_state *peer)
{
	const struct bt_gatt_notify_params params = {
		.attr = TEMPERATURE_ATTR,
		.data = &peer->value,
		.len = sizeof(peer->value),
	};
	int err;

	if (!atomic_cas(&peer->is_busy, 0, 1)) {
		/* The peer has not got the last value. notify_done() sends the new one. */
		bt_async_cancel(&peer->op);
		return;
	}

	peer->value = sys_cpu_to_le16((int16_t)atomic_get(&temperature));
	err = bt_gatt_notify_async(peer->conn, &params, &peer->op);
	if (err != 0) {
		(void)atomic_clear(&peer->is_busy);
		printk("Notification refused (err %d)\n", err);
	}
}

static void notify_done(struct bt_async_op *op, int result)
{
	struct peer_state *peer = CONTAINER_OF(op, struct peer_state, op);
	const int16_t newest = sys_cpu_to_le16((int16_t)atomic_get(&temperature));

	(void)atomic_clear(&peer->is_busy);

	if (result == -ECANCELED || (result == 0 && peer->value != newest)) {
		notify_peer(peer);
	} else if (result != 0) {
		printk("Not notified (err %d)\n", result);
	} else {
		/* The peer has the newest value */
	}
}

static void adv_start(struct k_work *work)
{
	int err;

	ARG_UNUSED(work);

	err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
	/* -ENOMEM: the recycled callback follows when there is a connection object again */
	if (err != 0 && err != -EALREADY && err != -ENOMEM) {
		printk("Advertising not started (err %d)\n", err);
	}
}

static K_WORK_DEFINE(adv_work, adv_start);

static void adv_again(void)
{
	(void)k_work_submit(&adv_work);
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	struct peer_state *peer = &peers[bt_conn_index(conn)];

	if (err != 0U) {
		return;
	}

	printk("Connected\n");
	bt_async_op_init(&peer->op, notify_done);
	peer->conn = conn;

	/* There may be another peer */
	adv_again();
}

/* The operation of the peer has completed before this */
static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	printk("Disconnected, reason 0x%02x %s\n", reason, bt_hci_err_to_str(reason));
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = adv_again,
};

static void notify_if_subscribed(struct bt_conn *conn, void *data)
{
	ARG_UNUSED(data);

	if (bt_gatt_is_subscribed(conn, TEMPERATURE_ATTR, BT_GATT_CCC_NOTIFY)) {
		notify_peer(&peers[bt_conn_index(conn)]);
	}
}

static void measure(struct k_work *work)
{
	static int step = 1;
	const atomic_val_t last = atomic_add(&temperature, step);

	if (last > 2500 || last < 1500) {
		step = (last > 2500) ? -1 : 1;
	}

	bt_conn_foreach(BT_CONN_TYPE_LE, notify_if_subscribed, NULL);

	(void)k_work_schedule(k_work_delayable_from_work(work), MEASURE_INTERVAL);
}

static K_WORK_DELAYABLE_DEFINE(measure_work, measure);

int main(void)
{
	int err;

	err = bt_enable(NULL);
	if (err != 0) {
		printk("Bluetooth init failed (err %d)\n", err);
		return 0;
	}

	adv_again();
	(void)k_work_schedule(&measure_work, MEASURE_INTERVAL);

	return 0;
}
