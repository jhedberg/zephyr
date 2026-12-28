/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* A central for heart rate sensors that has no thread of its own: each step starts the next one in
 * its completion callback, and nothing waits. The main thread only has to start again if the
 * controller stops responding.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/settings/settings.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

/* How long the central looks for the sensor that it has seen, in units of 10 ms */
#define CONNECT_TIMEOUT 500U

/* How long a sensor has for all that is done with it before the first measurement */
#define SETUP_TIMEOUT K_SECONDS(10)

#define RUN_TIME K_SECONDS(60)

/* The "Reset Energy Expended" value of the Heart Rate Control Point characteristic */
#define RESET_ENERGY_EXPENDED 0x01U

/* The Host uses them until the discovery has completed: BT_UUID_HRS would be gone by then, as it is
 * on the stack of the function that starts that
 */
static const struct bt_uuid_16 service_uuid = BT_UUID_INIT_16(BT_UUID_HRS_VAL);
static const struct bt_uuid_16 ccc_uuid = BT_UUID_INIT_16(BT_UUID_GATT_CCC_VAL);

/* What is needed for a connection. The Host uses parts of it while an operation is in progress. */
static struct {
	struct bt_conn *conn;
	/* One operation is enough for steps that follow each other */
	struct bt_async_op op;
	struct bt_gatt_discover_params discover;
	struct bt_gatt_subscribe_params subscribe;
	struct bt_gatt_write_params write;
	/* Set when the discovery starts, which two callbacks can do at the same time */
	atomic_t is_discovered;
} session;

/* Protects session.conn, which the setup timeout reads in another thread */
static struct k_spinlock session_lock;

/* The main thread waits for it */
static K_SEM_DEFINE(controller_lost, 0, 1);

/* For the result of each operation, and of each call that starts one */
static void check_controller(int err)
{
	/* bt_disable() also ends operations with this error: see main() */
	if (err == -EHOSTDOWN) {
		k_sem_give(&controller_lost);
	}
}

static struct bt_async_op *next(bt_async_done_t done)
{
	/* No operation is in progress with it: this is called where the one before has completed */
	bt_async_op_init(&session.op, done);

	return &session.op;
}

static void disconnect_done(struct bt_async_op *op, int result)
{
	/* The disconnected callback goes on. An error leaves the connection up. */
	printk("Disconnected (result %d)\n", result);
	check_controller(result);
}

/* A step did not start or has failed. The connection may be gone: then it is what is told next. */
static void give_up(const char *step, int err)
{
	/* Not that of the steps: the security_changed callback can get here again before the
	 * connection is down. The function returns -EBUSY then.
	 */
	static BT_ASYNC_OP_DEFINE(op, disconnect_done);

	printk("%s failed (%d)\n", step, err);

	if (err != -ENOTCONN && err != -EHOSTDOWN) {
		err = bt_conn_disconnect_async(session.conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &op);
	}

	check_controller(err);
}

static void setup_timeout(struct k_work *work)
{
	/* Not a part of the session: this thread can start it when the connection is just gone */
	static BT_ASYNC_OP_DEFINE(op, disconnect_done);
	struct bt_conn *conn = NULL;
	k_spinlock_key_t key;
	int err;

	key = k_spin_lock(&session_lock);
	if (session.conn != NULL) {
		conn = bt_conn_ref(session.conn);
	}
	k_spin_unlock(&session_lock, key);

	if (conn != NULL) {
		printk("The sensor does not respond\n");
		/* This does not wait for the operation that is in progress, and ends it */
		err = bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &op);
		check_controller(err);
		bt_conn_unref(conn);
	}
}

static K_WORK_DELAYABLE_DEFINE(setup_work, setup_timeout);

static void write_done(struct bt_async_op *op, int result)
{
	/* The error of a sensor that does not have this is a positive number */
	printk("Energy expended reset (result %d)\n", result);
	(void)k_work_cancel_delayable(&setup_work);
	check_controller(result);
}

static uint8_t measured(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
			const void *data, uint16_t len)
{
	const uint8_t *measurement = data;

	/* Octet 0 has the flags, octet 1 the rate, or its lower half if bit 0 is set */
	if (data != NULL && len >= 2U) {
		printk("%u bpm\n", measurement[1]);
	}

	return BT_GATT_ITER_CONTINUE;
}

static void subscribe_done(struct bt_async_op *op, int result)
{
	static const uint8_t value = RESET_ENERGY_EXPENDED;
	int err = result;

	if (err == 0) {
		session.write.data = &value;
		session.write.length = sizeof(value);
		err = bt_gatt_write_async(session.conn, &session.write, next(write_done));
	}

	if (err != 0) {
		give_up("Subscribe", err);
	}
}

static uint8_t ccc_found(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			 struct bt_gatt_discover_params *params)
{
	session.subscribe.ccc_handle = attr->handle;

	return BT_GATT_ITER_STOP;
}

static void ccc_done(struct bt_async_op *op, int result)
{
	int err = (session.subscribe.ccc_handle != 0U) ? result : -ENOENT;

	if (err == 0) {
		session.subscribe.notify = measured;
		session.subscribe.value = BT_GATT_CCC_NOTIFY;
		/* If the sensor was bonded, the Host would keep the parameters for the next
		 * connection
		 */
		atomic_set_bit(session.subscribe.flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);
		err = bt_gatt_subscribe_async(session.conn, &session.subscribe,
					      next(subscribe_done));
	}

	if (err != 0) {
		give_up("Discovery of the CCC descriptor", err);
	}
}

static uint8_t chrc_found(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			  struct bt_gatt_discover_params *params)
{
	const struct bt_gatt_chrc *chrc = attr->user_data;

	if (bt_uuid_cmp(chrc->uuid, BT_UUID_HRS_MEASUREMENT) == 0) {
		session.subscribe.value_handle = chrc->value_handle;
	} else if (bt_uuid_cmp(chrc->uuid, BT_UUID_HRS_CONTROL_POINT) == 0) {
		session.write.handle = chrc->value_handle;
	} else {
		/* Not used here */
	}

	return BT_GATT_ITER_CONTINUE;
}

static void chrc_done(struct bt_async_op *op, int result)
{
	int err = (session.subscribe.value_handle != 0U && session.write.handle != 0U) ? result
										      : -ENOENT;

	if (err == 0) {
		session.discover.type = BT_GATT_DISCOVER_DESCRIPTOR;
		session.discover.uuid = &ccc_uuid.uuid;
		session.discover.start_handle = session.subscribe.value_handle + 1U;
		session.discover.func = ccc_found;
		err = bt_gatt_discover_async(session.conn, &session.discover, next(ccc_done));
	}

	if (err != 0) {
		give_up("Discovery of the characteristics", err);
	}
}

static uint8_t service_found(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			     struct bt_gatt_discover_params *params)
{
	const struct bt_gatt_service_val *service = attr->user_data;

	/* For the next discovery, which starts when this one has completed */
	params->start_handle = attr->handle + 1U;
	params->end_handle = service->end_handle;
	params->type = BT_GATT_DISCOVER_CHARACTERISTIC;

	return BT_GATT_ITER_STOP;
}

static void service_done(struct bt_async_op *op, int result)
{
	int err = (session.discover.type == BT_GATT_DISCOVER_CHARACTERISTIC) ? result : -ENOENT;

	if (err == 0) {
		session.discover.uuid = NULL;
		session.discover.func = chrc_found;
		err = bt_gatt_discover_async(session.conn, &session.discover, next(chrc_done));
	}

	if (err != 0) {
		give_up("Discovery of the service", err);
	}
}

static void discover(void)
{
	int err;

	if (atomic_set(&session.is_discovered, 1) != 0) {
		return;
	}

	session.discover.type = BT_GATT_DISCOVER_PRIMARY;
	session.discover.uuid = &service_uuid.uuid;
	session.discover.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	session.discover.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	session.discover.func = service_found;

	err = bt_gatt_discover_async(session.conn, &session.discover, next(service_done));
	if (err != 0) {
		give_up("Discovery", err);
	}
}

/* This callback has no order against completions, and is also invoked when the encryption changes
 * later
 */
static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	if (conn != session.conn || atomic_get(&session.is_discovered) != 0) {
		return;
	}

	if (err != BT_SECURITY_ERR_SUCCESS) {
		give_up("Security", -EACCES);
	} else {
		printk("Security level %u\n", level);
		discover();
	}
}

static void scan_done(struct bt_async_op *op, int result)
{
	printk("Scanning (result %d)\n", result);
	check_controller(result);
}

static void scan(void)
{
	static BT_ASYNC_OP_DEFINE(op, scan_done);
	int err;

	err = bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &op);
	if (err != 0 && err != -EHOSTDOWN) {
		printk("Scanning not started (%d)\n", err);
	}

	check_controller(err);
}

static void connect_done(struct bt_async_op *op, int result)
{
	int err;

	if (result != 0) {
		/* -ETIMEDOUT: the sensor is not there any more. No connection to release. */
		printk("Not connected (result %d)\n", result);
		scan();
		return;
	}

	printk("Connected: %s\n", bt_conn_dst_str(session.conn));
	(void)k_work_schedule(&setup_work, SETUP_TIMEOUT);

	/* This has no operation: the security_changed callback goes on, unless the sensor has asked
	 * for it already
	 */
	err = bt_conn_set_security(session.conn, BT_SECURITY_L2);
	if (err != 0) {
		give_up("Security", err);
	} else if (bt_conn_get_security(session.conn) >= BT_SECURITY_L2) {
		discover();
	} else {
		/* On its way */
	}
}

static bool find_hrs(struct bt_data *data, void *user_data)
{
	bool *is_found = user_data;

	if (data->type != BT_DATA_UUID16_SOME && data->type != BT_DATA_UUID16_ALL) {
		return true;
	}

	for (size_t i = 0U; i + sizeof(uint16_t) <= data->data_len; i += sizeof(uint16_t)) {
		*is_found = *is_found || sys_get_le16(&data->data[i]) == BT_UUID_HRS_VAL;
	}

	return !*is_found;
}

static bool is_sensor(struct net_buf_simple *buf)
{
	bool is_found = false;

	bt_data_parse(buf, find_hrs, &is_found);

	return is_found;
}

static void scan_stop_done(struct bt_async_op *op, int result)
{
	/* If the scanner has not stopped and the controller needs that, connecting fails */
	check_controller(result);
}

static void device_found(const struct bt_le_scan_recv_info *info, struct net_buf_simple *buf)
{
	static BT_ASYNC_OP_DEFINE(stop_op, scan_stop_done);
	struct bt_conn_le_create_param param = *BT_CONN_LE_CREATE_CONN;
	int err;

	if (info->adv_type != BT_GAP_ADV_TYPE_ADV_IND || !is_sensor(buf)) {
		return;
	}

	/* The two are carried out one after the other. Reports can still come until the scanner
	 * has stopped, with the first operation in progress: -EBUSY.
	 */
	err = bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op);
	if (err == 0) {
		param.timeout = CONNECT_TIMEOUT;
		err = bt_conn_le_connect_async(BT_DEV_DEFAULT, info->addr, &param,
					       BT_LE_CONN_PARAM_DEFAULT, &session.conn,
					       next(connect_done));
	}

	if (err != 0 && err != -EBUSY) {
		printk("Connecting not started (%d)\n", err);
	}

	check_controller(err);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	k_spinlock_key_t key;

	printk("Disconnected: %s, reason 0x%02x\n", bt_conn_dst_str(conn), reason);
	(void)k_work_cancel_delayable(&setup_work);

	/* All operations of the connection have completed, and the Host uses nothing of the session
	 * any more: this is where it would be released if it had been allocated
	 */
	key = k_spin_lock(&session_lock);
	session.conn = NULL;
	k_spin_unlock(&session_lock, key);
	(void)memset(&session, 0, sizeof(session));
	bt_conn_unref(conn);

	scan();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.disconnected = disconnected,
	.security_changed = security_changed,
};

int main(void)
{
	static struct bt_le_scan_cb scan_callbacks = {
		.recv = device_found,
	};
	const k_timepoint_t end = sys_timepoint_calc(RUN_TIME);
	bool is_lost;
	int err;

	(void)bt_le_scan_cb_register(&scan_callbacks);

	do {
		err = bt_enable(NULL);
		if (err != 0) {
			printk("Bluetooth init failed (%d)\n", err);
			return 0;
		}

		/* bt_disable() clears the identity */
		err = settings_load();
		if (err != 0) {
			printk("Loading the settings failed (%d)\n", err);
		}

		/* The callbacks of the last run have given it as well */
		k_sem_reset(&controller_lost);
		scan();

		/* Nothing works any more when the controller has stopped responding. The functions
		 * that end that wait, so they are called here and not in a callback.
		 */
		is_lost = k_sem_take(&controller_lost, sys_timepoint_timeout(end)) == 0;

		/* Ends what is in progress. All completion callbacks have returned when this has,
		 * but the disconnected callback can still come.
		 */
		err = bt_disable();
		printk("Bluetooth disabled (%d)\n", err);
	} while (is_lost && err == 0);

	return 0;
}
