/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* The asynchronous operations of the Host with a real peer: the GATT client procedures, on the
 * unenhanced and on enhanced ATT bearers, the SDUs of an L2CAP channel, and a disconnect. What the
 * Host does when an operation is ended early is covered by tests/bluetooth/host_async.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/att.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/l2cap.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include "babblekit/flags.h"
#include "babblekit/testcase.h"
#include "bstests.h"

#include "async_api.h"

#define SVC_UUID    BT_UUID_DECLARE_16(0xfff0)
#define LONG_UUID   BT_UUID_DECLARE_16(0xfff1)
#define SECRET_UUID BT_UUID_DECLARE_16(0xfff2)
#define NOTIFY_UUID BT_UUID_DECLARE_16(0xfff3)

/* The index of the attribute behind the characteristic declaration of NOTIFY_UUID */
#define NOTIFY_ATTR 6U

/* The ATT_MTU of an LE connection before it is exchanged */
#define DEFAULT_ATT_MTU 23U

/* Several times the ATT_MTU */
#define LONG_LEN      300U
/* More than the Host has ATT buffers and requests */
#define READ_CNT      20U
#define NOTIFY_CNT    5U
#define NOTIFY_PERIOD K_MSEC(20)

#define PSM     0x0080U
#define SDU_CNT 10U
/* More than one segment */
#define SDU_LEN 200U

DEFINE_FLAG_STATIC(flag_connected);
DEFINE_FLAG_STATIC(flag_disconnected);
DEFINE_FLAG_STATIC(flag_chan_connected);

static struct bt_conn *conn;
static atomic_t completed_cnt;

static uint8_t long_value[LONG_LEN];

/* The server */

static ssize_t read_long(struct bt_conn *c, const struct bt_gatt_attr *attr, void *buf,
			 uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(c, attr, buf, len, offset, long_value, sizeof(long_value));
}

static ssize_t write_long(struct bt_conn *c, const struct bt_gatt_attr *attr, const void *buf,
			  uint16_t len, uint16_t offset, uint8_t flags)
{
	if ((flags & BT_GATT_WRITE_FLAG_PREPARE) != 0U) {
		return 0;
	}

	if (offset + len > sizeof(long_value)) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
	}

	(void)memcpy(&long_value[offset], buf, len);

	return len;
}

static ssize_t read_secret(struct bt_conn *c, const struct bt_gatt_attr *attr, void *buf,
			   uint16_t len, uint16_t offset)
{
	const uint8_t secret = 0x5aU;

	return bt_gatt_attr_read(c, attr, buf, len, offset, &secret, sizeof(secret));
}

DEFINE_FLAG_STATIC(flag_notify);

static void ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	if (value == BT_GATT_CCC_NOTIFY) {
		SET_FLAG(flag_notify);
	} else {
		UNSET_FLAG(flag_notify);
	}
}

BT_GATT_SERVICE_DEFINE(async_svc,
	BT_GATT_PRIMARY_SERVICE(SVC_UUID),
	BT_GATT_CHARACTERISTIC(LONG_UUID, BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_READ | BT_GATT_PERM_WRITE | BT_GATT_PERM_PREPARE_WRITE,
			       read_long, write_long, NULL),
	BT_GATT_CHARACTERISTIC(SECRET_UUID, BT_GATT_CHRC_READ, BT_GATT_PERM_READ_ENCRYPT,
			       read_secret, NULL, NULL),
	BT_GATT_CHARACTERISTIC(NOTIFY_UUID, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL, NULL,
			       NULL),
	BT_GATT_CCC(ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE)
);

static unsigned int sdu_rx_cnt;

static int chan_recv(struct bt_l2cap_chan *c, struct net_buf *buf)
{
	TEST_ASSERT(buf->len == SDU_LEN && buf->data[0] == sdu_rx_cnt,
		    "SDU %u with %u octets, starting with %u", sdu_rx_cnt, buf->len, buf->data[0]);
	sdu_rx_cnt++;

	return 0;
}

/* The Host counts the segments of an SDU in the user data */
NET_BUF_POOL_DEFINE(sdu_rx_pool, 2, BT_L2CAP_SDU_BUF_SIZE(SDU_LEN), sizeof(uint16_t), NULL);

static struct net_buf *chan_alloc_buf(struct bt_l2cap_chan *c)
{
	return net_buf_alloc(&sdu_rx_pool, K_NO_WAIT);
}

static void chan_connected(struct bt_l2cap_chan *c)
{
	SET_FLAG(flag_chan_connected);
}

static void chan_sent(struct bt_l2cap_chan *c)
{
	TEST_FAIL("The channel was told of an SDU that has an operation");
}

static const struct bt_l2cap_chan_ops chan_ops = {
	.connected = chan_connected,
	.alloc_buf = chan_alloc_buf,
	.recv = chan_recv,
	.sent = chan_sent,
};

static struct bt_l2cap_le_chan chan = {
	.chan.ops = &chan_ops,
	.rx.mtu = SDU_LEN,
};

static int chan_accept(struct bt_conn *c, struct bt_l2cap_server *server,
		       struct bt_l2cap_chan **out)
{
	*out = &chan.chan;

	return 0;
}

/* Both devices */

static void connected(struct bt_conn *c, uint8_t err)
{
	TEST_ASSERT(err == 0U, "Not connected (err 0x%02x)", err);

	if (conn == NULL) {
		conn = bt_conn_ref(c);
	}

	SET_FLAG(flag_connected);
}

static void disconnected(struct bt_conn *c, uint8_t reason)
{
	SET_FLAG(flag_disconnected);
}

static struct bt_conn_cb conn_cb = {
	.connected = connected,
	.disconnected = disconnected,
};

static void start(void)
{
	int err = bt_enable(NULL);

	TEST_ASSERT(err == 0, "Enable failed (err %d)", err);

	err = bt_conn_cb_register(&conn_cb);
	TEST_ASSERT(err == 0, "Callbacks not registered (err %d)", err);
}

static void server_main(void)
{
	static struct bt_l2cap_server server = {
		.psm = PSM,
		.accept = chan_accept,
		.sec_level = BT_SECURITY_L1,
	};
	uint8_t count = 0U;
	int err;

	start();

	err = bt_l2cap_server_register(&server);
	TEST_ASSERT(err == 0, "Server not registered (err %d)", err);

	err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, NULL, 0U, NULL, 0U);
	TEST_ASSERT(err == 0, "Advertiser not started (err %d)", err);

	while (!IS_FLAG_SET(flag_disconnected)) {
		if (IS_FLAG_SET(flag_notify)) {
			(void)bt_gatt_notify(NULL, &async_svc.attrs[NOTIFY_ATTR], &count,
					     sizeof(count));
			count++;
		}

		k_sleep(NOTIFY_PERIOD);
	}

	TEST_ASSERT(sdu_rx_cnt == SDU_CNT, "%u of %u SDUs received", sdu_rx_cnt, SDU_CNT);
	bt_conn_drop(&conn);

	TEST_PASS("Server done");
}

/* The client. It has one operation that it waits for, for what it does step by step. */
static BT_ASYNC_OP_DEFINE(wait_op, BT_ASYNC_WAITABLE);

static int op_result(void)
{
	int result;
	int err;

	err = bt_async_wait(&wait_op, K_FOREVER, &result);
	TEST_ASSERT(err == 0, "Nothing to wait for (err %d)", err);

	return result;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *ad)
{
	int err;

	if (type != BT_GAP_ADV_TYPE_ADV_IND) {
		return;
	}

	err = bt_le_scan_stop();
	if (err != 0) {
		/* An earlier report has got here */
		return;
	}

	err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT, &conn);
	TEST_ASSERT(err == 0, "No connection attempt (err %d)", err);
}

static uint16_t found_handle;
static uint16_t found_end_handle;

static uint8_t discover_func(struct bt_conn *c, const struct bt_gatt_attr *attr,
			     struct bt_gatt_discover_params *params)
{
	TEST_ASSERT(attr != NULL, "Told the end of a discovery");

	if (params->type == BT_GATT_DISCOVER_PRIMARY) {
		const struct bt_gatt_service_val *svc = attr->user_data;

		found_handle = attr->handle;
		found_end_handle = svc->end_handle;
	} else if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
		found_handle = bt_gatt_attr_value_handle(attr);
	} else {
		found_handle = attr->handle;
	}

	return BT_GATT_ITER_STOP;
}

static uint16_t discover(uint8_t type, const struct bt_uuid *uuid, uint16_t start_handle,
			 uint16_t end_handle)
{
	struct bt_gatt_discover_params params = {
		.func = discover_func,
		.uuid = uuid,
		.type = type,
		.start_handle = start_handle,
		.end_handle = end_handle,
	};
	int err;

	found_handle = 0U;
	err = bt_gatt_discover_async(conn, &params, &wait_op);
	TEST_ASSERT(err == 0, "Discovery not started (err %d)", err);
	err = op_result();
	TEST_ASSERT(err == 0, "Discovery failed (err %d)", err);
	TEST_ASSERT(found_handle != 0U, "Nothing found");

	return found_handle;
}

static uint8_t read_value[LONG_LEN];
static size_t read_len;

static uint8_t read_func(struct bt_conn *c, uint8_t err, struct bt_gatt_read_params *params,
			 const void *data, uint16_t len)
{
	TEST_ASSERT(err == 0U && data != NULL, "Told an error or the end of a read");
	TEST_ASSERT(read_len + len <= sizeof(read_value), "Too much data");
	(void)memcpy(&read_value[read_len], data, len);
	read_len += len;

	return BT_GATT_ITER_CONTINUE;
}

static int read_handle(uint16_t handle)
{
	struct bt_gatt_read_params params = {
		.func = read_func,
		.handle_count = 1U,
		.single.handle = handle,
	};
	int err;

	read_len = 0U;
	err = bt_gatt_read_async(conn, &params, &wait_op);
	TEST_ASSERT(err == 0, "Read not started (err %d)", err);

	return op_result();
}

static void read_done(struct bt_async_op *op, int result)
{
	TEST_ASSERT(result == 0, "Read failed (err %d)", result);
	(void)atomic_inc(&completed_cnt);
}

static atomic_t parallel_read_len;

static uint8_t parallel_read_func(struct bt_conn *c, uint8_t err,
				  struct bt_gatt_read_params *params, const void *data,
				  uint16_t len)
{
	(void)atomic_add(&parallel_read_len, len);

	return BT_GATT_ITER_CONTINUE;
}

/* Reads a long value many times at once, from one thread that waits for none of them */
static void read_many(uint16_t handle)
{
	static struct bt_gatt_read_params params[READ_CNT];
	static struct bt_async_op ops[READ_CNT];

	(void)atomic_clear(&completed_cnt);
	(void)atomic_clear(&parallel_read_len);

	ARRAY_FOR_EACH(ops, i) {
		int err;

		params[i] = (struct bt_gatt_read_params){
			.func = parallel_read_func,
			.handle_count = 1U,
			.single.handle = handle,
		};
		bt_async_op_init(&ops[i], read_done);
		err = bt_gatt_read_async(conn, &params[i], &ops[i]);
		TEST_ASSERT(err == 0, "Read %zu not started (err %d)", i, err);
	}

	while (atomic_get(&completed_cnt) < READ_CNT) {
		k_sleep(K_MSEC(10));
	}

	TEST_ASSERT(atomic_get(&parallel_read_len) == READ_CNT * LONG_LEN, "%ld octets read",
		    atomic_get(&parallel_read_len));
}

static atomic_t notify_cnt;
static atomic_t unsubscribed_cnt;

static uint8_t notify_func(struct bt_conn *c, struct bt_gatt_subscribe_params *params,
			   const void *data, uint16_t len)
{
	(void)atomic_inc((data != NULL) ? &notify_cnt : &unsubscribed_cnt);

	return BT_GATT_ITER_CONTINUE;
}

static void notifications(uint16_t handle, uint16_t end_handle)
{
	static struct bt_gatt_subscribe_params params;
	int err;

	params = (struct bt_gatt_subscribe_params){
		.notify = notify_func,
		.value = BT_GATT_CCC_NOTIFY,
		.value_handle = handle,
		.ccc_handle = discover(BT_GATT_DISCOVER_DESCRIPTOR, BT_UUID_GATT_CCC, handle + 1U,
				       end_handle),
	};

	err = bt_gatt_subscribe_async(conn, &params, &wait_op);
	TEST_ASSERT(err == 0, "Subscribe not started (err %d)", err);
	err = op_result();
	TEST_ASSERT(err == 0, "Subscribe failed (err %d)", err);

	while (atomic_get(&notify_cnt) < NOTIFY_CNT) {
		k_sleep(NOTIFY_PERIOD);
	}

	err = bt_gatt_unsubscribe_async(conn, &params, &wait_op);
	TEST_ASSERT(err == 0, "Unsubscribe not started (err %d)", err);
	err = op_result();
	TEST_ASSERT(err == 0, "Unsubscribe failed (err %d)", err);
	TEST_ASSERT(atomic_get(&unsubscribed_cnt) == 1, "End of the subscription not told once");
}

NET_BUF_POOL_DEFINE(sdu_tx_pool, SDU_CNT, BT_L2CAP_SDU_BUF_SIZE(SDU_LEN),
		    CONFIG_BT_CONN_TX_USER_DATA_SIZE, NULL);

static struct bt_async_op sdu_ops[SDU_CNT];

static void sdu_done(struct bt_async_op *op, int result)
{
	const atomic_val_t idx = atomic_inc(&completed_cnt);

	TEST_ASSERT(result == 0, "SDU not sent (err %d)", result);
	TEST_ASSERT(op == &sdu_ops[idx], "SDU %ld completed out of order", idx);
}

static void send_sdus(void)
{
	int err;

	err = bt_l2cap_chan_connect(conn, &chan.chan, PSM);
	TEST_ASSERT(err == 0, "Channel not connected (err %d)", err);
	WAIT_FOR_FLAG(flag_chan_connected);

	(void)atomic_clear(&completed_cnt);
	ARRAY_FOR_EACH(sdu_ops, i) {
		struct net_buf *buf = net_buf_alloc(&sdu_tx_pool, K_NO_WAIT);

		TEST_ASSERT(buf != NULL, "No buffer for SDU %zu", i);
		net_buf_reserve(buf, BT_L2CAP_SDU_CHAN_SEND_RESERVE);
		(void)memset(net_buf_add(buf, SDU_LEN), (int)i, SDU_LEN);

		bt_async_op_init(&sdu_ops[i], sdu_done);
		err = bt_l2cap_chan_send_async(&chan.chan, buf, &sdu_ops[i]);
		TEST_ASSERT(err == 0, "SDU %zu refused (err %d)", i, err);
	}

	while (atomic_get(&completed_cnt) < SDU_CNT) {
		k_sleep(K_MSEC(10));
	}
}

static void read_ended(struct bt_async_op *op, int result)
{
	TEST_ASSERT(result == 0 || result == -ENOTCONN, "Read ended with %d", result);
	TEST_ASSERT(!IS_FLAG_SET(flag_disconnected), "Completed after the disconnected callback");
	(void)atomic_inc(&completed_cnt);
}

/* A disconnect while a long value is read */
static void disconnect(uint16_t handle)
{
	static BT_ASYNC_OP_DEFINE(op, read_ended);
	static struct bt_gatt_read_params params;
	int err;

	params = (struct bt_gatt_read_params){
		.func = parallel_read_func,
		.handle_count = 1U,
		.single.handle = handle,
	};

	(void)atomic_clear(&completed_cnt);
	err = bt_gatt_read_async(conn, &params, &op);
	TEST_ASSERT(err == 0, "Read not started (err %d)", err);
	err = bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &wait_op);
	TEST_ASSERT(err == 0, "Disconnect not started (err %d)", err);
	err = op_result();
	TEST_ASSERT(err == 0, "Not disconnected (err %d)", err);

	WAIT_FOR_FLAG(flag_disconnected);
	TEST_ASSERT(atomic_get(&completed_cnt) == 1, "The read did not end");
}

static void client_main(void)
{
	static uint8_t value[LONG_LEN];
	struct bt_gatt_write_params write;
	uint16_t long_handle;
	uint16_t secret_handle;
	uint16_t notify_handle;
	uint16_t start_handle;
	uint16_t end_handle;
	int err;

	start();

	err = bt_le_scan_start(BT_LE_SCAN_PASSIVE, device_found);
	TEST_ASSERT(err == 0, "Scanner not started (err %d)", err);
	WAIT_FOR_FLAG(flag_connected);

	err = bt_gatt_exchange_mtu_async(conn, &wait_op);
	TEST_ASSERT(err == 0, "MTU exchange not started (err %d)", err);
	err = op_result();
	TEST_ASSERT(err == 0, "MTU exchange failed (err %d)", err);
	TEST_ASSERT(bt_gatt_get_mtu(conn) > DEFAULT_ATT_MTU, "ATT_MTU %u",
		    bt_gatt_get_mtu(conn));

	start_handle = discover(BT_GATT_DISCOVER_PRIMARY, SVC_UUID, BT_ATT_FIRST_ATTRIBUTE_HANDLE,
				BT_ATT_LAST_ATTRIBUTE_HANDLE);
	end_handle = found_end_handle;
	long_handle = discover(BT_GATT_DISCOVER_CHARACTERISTIC, LONG_UUID, start_handle,
			       end_handle);
	secret_handle = discover(BT_GATT_DISCOVER_CHARACTERISTIC, SECRET_UUID, start_handle,
				 end_handle);
	notify_handle = discover(BT_GATT_DISCOVER_CHARACTERISTIC, NOTIFY_UUID, start_handle,
				 end_handle);

	/* The host of the peer writes the value when it has got all parts */
	ARRAY_FOR_EACH(value, i) {
		value[i] = (uint8_t)i;
	}
	write = (struct bt_gatt_write_params){
		.handle = long_handle,
		.data = value,
		.length = sizeof(value),
	};
	err = bt_gatt_write_async(conn, &write, &wait_op);
	TEST_ASSERT(err == 0, "Write not started (err %d)", err);
	err = op_result();
	TEST_ASSERT(err == 0, "Write failed (err %d)", err);

	err = read_handle(long_handle);
	TEST_ASSERT(err == 0, "Read failed (err %d)", err);
	TEST_ASSERT(read_len == sizeof(value) && memcmp(read_value, value, sizeof(value)) == 0,
		    "Another value than what was written");

	read_many(long_handle);
	notifications(notify_handle, end_handle);
	send_sdus();

	/* The peer asks for encryption: the Host pairs, and sends the request again */
	err = read_handle(secret_handle);
	TEST_ASSERT(err == 0, "Read of the secret failed (err %d)", err);
	TEST_ASSERT(read_len == 1U && read_value[0] == 0x5aU, "Not the secret");
	TEST_ASSERT(bt_conn_get_security(conn) >= BT_SECURITY_L2, "Not encrypted");

	/* With enhanced bearers, which come up with the encryption */
	while (IS_ENABLED(CONFIG_BT_EATT) && bt_eatt_count(conn) < CONFIG_BT_EATT_MAX) {
		k_sleep(K_MSEC(100));
	}
	read_many(long_handle);

	disconnect(long_handle);
	bt_conn_drop(&conn);

	err = bt_disable();
	TEST_ASSERT(err == 0, "Disable failed (err %d)", err);

	TEST_PASS("Client done");
}

static const struct bst_test_instance test_def[] = {
	{
		.test_id = "async_api_client",
		.test_descr = "Asynchronous operations with a peer",
		.test_main_f = client_main,
	},
	{
		.test_id = "async_api_server",
		.test_descr = "The peer of async_api_client",
		.test_main_f = server_main,
	},
	BSTEST_END_MARKER
};

struct bst_test_list *test_async_api_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, test_def);
}
