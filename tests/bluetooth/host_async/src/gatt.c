/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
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
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr.h"
#include "host/att_internal.h"
#include "host/conn_internal.h"
#include "host/keys.h"
#include "host/l2cap_internal.h"
#include "peer.h"

/* Longer than a peer may take to respond to an ATT request */
#define PAST_ATT_TIMEOUT K_SECONDS(31)

/* A value that takes several requests with the default ATT_MTU */
#define LONG_LEN 50U

/* An enhanced bearer of the peer */
#define EATT_CID 0x0041U
#define EATT_MTU BT_L2CAP_ECRED_MIN_MTU
/* What fits into a Prepare Write Request there */
#define EATT_PART_LEN (EATT_MTU - 5U)

static struct bt_conn *conn;

/* What the callbacks were told */
static uint8_t data[PEER_VAL_MAX];
static size_t data_len;
static unsigned int data_cnt;
static uint16_t handles[8];
static unsigned int attr_cnt;
static unsigned int notify_cnt;
static unsigned int unsubscribed_cnt;
static unsigned int unsubscribed_seq;
/* Told the end or an error, or invoked at all if it should not be */
static unsigned int unexpected_cnt;

static uint8_t iter;
static void (*in_data)(void);

static void gatt_before(void *fixture)
{
	data_len = 0U;
	data_cnt = 0U;
	attr_cnt = 0U;
	notify_cnt = 0U;
	unsubscribed_cnt = 0U;
	unexpected_cnt = 0U;
	iter = BT_GATT_ITER_CONTINUE;
	in_data = NULL;

	test_before(fixture);
	conn = test_connect(0U);
}

static void gatt_after(void *fixture)
{
	test_after(fixture);
	bt_conn_drop(&conn);
	zexpect_equal(unexpected_cnt, 0U, "A callback was told more than data");
}

static uint8_t read_func(struct bt_conn *c, uint8_t err, struct bt_gatt_read_params *params,
			 const void *buf, uint16_t len)
{
	if (c != conn || err != 0U || buf == NULL) {
		unexpected_cnt++;
		return BT_GATT_ITER_STOP;
	}

	data_cnt++;
	if (data_len + len <= sizeof(data)) {
		(void)memcpy(&data[data_len], buf, len);
		data_len += len;
	}

	if (in_data != NULL) {
		in_data();
	}

	return iter;
}

static uint8_t discover_func(struct bt_conn *c, const struct bt_gatt_attr *attr,
			     struct bt_gatt_discover_params *params)
{
	if (c != conn || attr == NULL) {
		unexpected_cnt++;
		return BT_GATT_ITER_STOP;
	}

	handles[attr_cnt++ % ARRAY_SIZE(handles)] = attr->handle;
	if (in_data != NULL) {
		in_data();
	}

	return iter;
}

static void write_func(struct bt_conn *c, uint8_t err, struct bt_gatt_write_params *params)
{
	unexpected_cnt++;
}

static void subscribe_func(struct bt_conn *c, uint8_t err, struct bt_gatt_subscribe_params *params)
{
	unexpected_cnt++;
}

static uint8_t notify_func(struct bt_conn *c, struct bt_gatt_subscribe_params *params,
			   const void *buf, uint16_t len)
{
	if (buf == NULL) {
		unsubscribed_cnt++;
		unsubscribed_seq = test_seq_next();
		return BT_GATT_ITER_STOP;
	}

	notify_cnt++;

	return iter;
}

static struct bt_gatt_read_params read_params(void)
{
	return (struct bt_gatt_read_params){
		.func = read_func,
		.handle_count = 1U,
		.single.handle = PEER_VAL_HANDLE,
	};
}

static void long_value(void)
{
	peer.val_len = LONG_LEN;
	for (size_t i = 0U; i < LONG_LEN; i++) {
		peer.val[i] = (uint8_t)i;
	}
}

static ZTEST(async_gatt, test_read)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op;

	test_op_init(&op);
	peer.val[0] = 0x5aU;

	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(data_cnt, 1U);
	zexpect_equal(data_len, 4U);
	zexpect_equal(data[0], 0x5aU);
	zexpect_true(op.is_in_host);
}

static ZTEST(async_gatt, test_read_long)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op;

	test_op_init(&op);
	long_value();

	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(data_cnt, 3U);
	zexpect_equal(data_len, LONG_LEN);
	zexpect_mem_equal(data, peer.val, LONG_LEN);
}

static ZTEST(async_gatt, test_read_stop)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op;

	test_op_init(&op);
	long_value();
	iter = BT_GATT_ITER_STOP;

	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(data_cnt, 1U);
	test_settle();
	zexpect_equal(atomic_get(&peer.req_count), 1);
}

static ZTEST(async_gatt, test_read_by_uuid)
{
	struct bt_gatt_read_params params = {
		.func = read_func,
		.by_uuid = {
			.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE,
			.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE,
			.uuid = BT_UUID_DECLARE_16(PEER_CHRC_UUID),
		},
	};
	struct test_op op;

	test_op_init(&op);

	/* The peer ends the read with an error response, after the last value */
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(data_cnt, 1U);
	zexpect_equal(atomic_get(&peer.req_count), 2);

	/* Nothing to read at all */
	params.by_uuid.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	params.by_uuid.uuid = BT_UUID_DECLARE_16(PEER_SVC_UUID);
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_ATTRIBUTE_NOT_FOUND);
	zexpect_equal(data_cnt, 1U);
}

static ZTEST(async_gatt, test_errors)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op;

	test_op_init(&op);

	/* An error of the peer is positive, whatever its value */
	peer.err = BT_ATT_ERR_READ_NOT_PERMITTED;
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_READ_NOT_PERMITTED);
	peer.err = 0xffU;
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0xff);
	peer.err = 0U;

	/* A response that is malformed is not an error that the peer has sent */
	params = (struct bt_gatt_read_params){
		.func = read_func,
		.by_uuid = {
			.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE,
			.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE,
			.uuid = BT_UUID_DECLARE_16(PEER_CHRC_UUID),
		},
	};
	/* Read By Type Response with a value of the attribute handle 0 */
	(void)memcpy(peer.raw_rsp, (const uint8_t[]){0x09U, 0x04U, 0x00U, 0x00U, 0x01U, 0x02U}, 6U);
	peer.raw_rsp_len = 6U;
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -EBADMSG);
	zexpect_equal(data_cnt, 0U);
}

static ZTEST(async_gatt, test_timeout)
{
	struct bt_gatt_read_params params = read_params();
	struct bt_gatt_read_params second_params = read_params();
	struct test_op op, second;

	test_op_init(&op);
	test_op_init(&second);
	peer.is_held = true;

	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zassert_ok(bt_gatt_read_async(conn, &second_params, &second.op));
	k_sleep(PAST_ATT_TIMEOUT);

	zexpect_equal(op.count, 1U);
	zexpect_equal(op.result, -ETIMEDOUT);
	/* The Host has given up the connection for that */
	zexpect_equal(second.count, 1U);
	zexpect_equal(second.result, -ENOTCONN);
	zexpect_equal(test_conn_events.disconnected, 1U);
	zexpect_true(second.seq < test_conn_events.disconnected_seq);
	zexpect_equal(atomic_get(&peer.req_count), 1);
}

static ZTEST(async_gatt, test_discover)
{
	struct bt_gatt_discover_params params = {
		.func = discover_func,
		.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE,
		.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE,
		.type = BT_GATT_DISCOVER_PRIMARY,
	};
	struct test_op op;

	test_op_init(&op);

	/* The end of the range is an error response for the Host, and a success for the caller */
	zassert_ok(bt_gatt_discover_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zassert_equal(attr_cnt, 2U);
	zexpect_equal(handles[0], PEER_SVC_HANDLE);
	zexpect_equal(handles[1], PEER_SVC2_HANDLE);

	/* So is a service that is not there */
	params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	params.uuid = BT_UUID_DECLARE_16(PEER_CHRC_UUID);
	zassert_ok(bt_gatt_discover_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(attr_cnt, 2U);

	params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	params.uuid = NULL;
	params.type = BT_GATT_DISCOVER_CHARACTERISTIC;
	zassert_ok(bt_gatt_discover_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zassert_equal(attr_cnt, 3U);
	zexpect_equal(handles[2], PEER_CHRC_HANDLE);

	params.start_handle = PEER_VAL_HANDLE;
	params.type = BT_GATT_DISCOVER_DESCRIPTOR;
	iter = BT_GATT_ITER_STOP;
	zassert_ok(bt_gatt_discover_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zassert_equal(attr_cnt, 4U);
	zexpect_equal(handles[3], PEER_CCC_HANDLE);

	/* An error that bt_gatt_discover() cannot tell from the end of the range */
	params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	peer.err = BT_ATT_ERR_INSUFFICIENT_RESOURCES;
	zassert_ok(bt_gatt_discover_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_INSUFFICIENT_RESOURCES);
	peer.err = 0U;

	/* What the arguments alone do not tell is a result */
	params.type = BT_GATT_DISCOVER_STD_CHAR_DESC;
	zassert_ok(bt_gatt_discover_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -EINVAL);
}

static ZTEST(async_gatt, test_write)
{
	const uint8_t value[] = {0x01, 0x02, 0x03};
	struct bt_gatt_write_params params = {
		.func = write_func,
		.handle = PEER_VAL_HANDLE,
		.data = value,
		.length = sizeof(value),
	};
	struct test_op op;

	test_op_init(&op);

	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(peer.val_len, sizeof(value));
	zexpect_mem_equal(peer.val, value, sizeof(value));

	params.func = NULL;
	params.handle = PEER_SVC_HANDLE;
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_INVALID_HANDLE);
}

static struct bt_gatt_write_params long_write_params(void)
{
	static uint8_t value[LONG_LEN];

	for (size_t i = 0U; i < sizeof(value); i++) {
		value[i] = (uint8_t)(i + 1U);
	}

	return (struct bt_gatt_write_params){
		.handle = PEER_VAL_HANDLE,
		.data = value,
		.length = sizeof(value),
	};
}

static ZTEST(async_gatt, test_write_long)
{
	struct bt_gatt_write_params params = long_write_params();
	const void *value = params.data;
	struct test_op op;

	test_op_init(&op);

	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(peer.val_len, LONG_LEN);
	zexpect_mem_equal(peer.val, value, LONG_LEN);
}

static ZTEST(async_gatt, test_write_long_twice)
{
	struct bt_gatt_write_params params[2] = {long_write_params(), long_write_params()};
	const size_t second_len = LONG_LEN - 10U;
	struct test_op ops[2];

	/* The peer has one queue for the parts, and executes all of it: they must not mix */
	params[1].length = second_len;
	ARRAY_FOR_EACH(ops, i) {
		test_op_init(&ops[i]);
		zassert_ok(bt_gatt_write_async(conn, &params[i], &ops[i].op));
	}

	zexpect_equal(test_op_wait(&ops[0]), 0);
	zexpect_equal(peer.req_log[3], BT_ATT_OP_EXEC_WRITE_REQ);
	zexpect_equal(test_op_wait(&ops[1]), 0);
	zexpect_equal(peer.val_len, second_len);
}

/* A write in parts only keeps another one waiting */
static ZTEST(async_gatt, test_read_during_long_write)
{
	struct bt_gatt_write_params write = long_write_params();
	struct bt_gatt_read_params read = read_params();
	struct test_op write_op, read_op;

	test_op_init(&write_op);
	test_op_init(&read_op);
	peer.is_held = true;
	zassert_ok(bt_gatt_write_async(conn, &write, &write_op.op));
	zassert_ok(bt_gatt_read_async(conn, &read, &read_op.op));
	test_settle();
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&write_op), 0);
	zexpect_equal(peer.req_log[1], BT_ATT_OP_READ_REQ);
	zexpect_equal(read_op.count, 1U);
	zexpect_equal(peer.val_len, LONG_LEN);
}

static ZTEST(async_gatt, test_write_long_refused)
{
	struct bt_gatt_write_params params = long_write_params();
	unsigned int count;
	struct test_op op;

	test_op_init(&op);

	/* The peer takes the first part and refuses the second */
	peer.is_held = true;
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	peer.is_held = false;
	peer.err = BT_ATT_ERR_PREPARE_QUEUE_FULL;
	peer.err_op = BT_ATT_OP_PREPARE_WRITE_REQ;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_PREPARE_QUEUE_FULL);

	/* It has been told to drop the first part before the operation has completed */
	count = atomic_get(&peer.req_count);
	zassert_equal(count, 3U);
	zexpect_equal(peer.req_log[count - 1U], BT_ATT_OP_EXEC_WRITE_REQ);
	zexpect_equal(peer.val_len, 4U, "The peer has written the value");
}

static ZTEST(async_gatt, test_exchange_mtu)
{
	struct test_op op;

	test_op_init(&op);
	peer.mtu = 65U;

	zassert_ok(bt_gatt_exchange_mtu_async(conn, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(bt_gatt_get_mtu(conn), MIN(65U, BT_LOCAL_ATT_MTU_UATT));

	zassert_ok(bt_gatt_exchange_mtu_async(conn, &op.op));
	zexpect_equal(test_op_wait(&op), -EALREADY);
}

static struct bt_gatt_subscribe_params sub_params(void)
{
	return (struct bt_gatt_subscribe_params){
		.notify = notify_func,
		.subscribe = subscribe_func,
		.value_handle = PEER_VAL_HANDLE,
		.ccc_handle = PEER_CCC_HANDLE,
		.value = BT_GATT_CCC_NOTIFY,
	};
}

static ZTEST(async_gatt, test_subscribe)
{
	struct bt_gatt_subscribe_params params = sub_params();
	const uint8_t value = 1U;
	struct test_op op;

	test_op_init(&op);

	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(peer.ccc, BT_GATT_CCC_NOTIFY);

	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);

	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -EALREADY);

	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(peer.ccc, 0U);
	zexpect_equal(unsubscribed_cnt, 1U);
	zexpect_true(unsubscribed_seq < op.seq);

	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);

	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -EINVAL);
	zexpect_equal(unsubscribed_cnt, 1U);
}

static ZTEST(async_gatt, test_subscribe_refused)
{
	struct bt_gatt_subscribe_params params = sub_params();
	const uint8_t value = 1U;
	struct test_op op;

	test_op_init(&op);
	peer.err = BT_ATT_ERR_AUTHORIZATION;

	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_AUTHORIZATION);
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 0U);
	zexpect_equal(unsubscribed_cnt, 0U, "The end of a subscription that there was not");
}

static ZTEST(async_gatt, test_subscribe_twice)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct bt_gatt_subscribe_params second_params = sub_params();
	struct test_op op;

	test_op_init(&op);

	/* The second subscription to a value needs no request, which bt_gatt_subscribe() has no
	 * way to tell
	 */
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zassert_ok(bt_gatt_subscribe_async(conn, &second_params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(atomic_get(&peer.req_count), 1);

	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(atomic_get(&peer.req_count), 1);
	zassert_ok(bt_gatt_unsubscribe_async(conn, &second_params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(atomic_get(&peer.req_count), 2);
	zexpect_equal(unsubscribed_cnt, 2U);
}

static ZTEST(async_gatt, test_subscribe_then_unsubscribe)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct test_op sub, unsub;

	test_op_init(&sub);
	test_op_init(&unsub);

	/* The parameters are those of the first one until it completes */
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &sub.op));
	zexpect_equal(bt_gatt_unsubscribe_async(conn, &params, &unsub.op), -EBUSY);
	zexpect_equal(test_op_wait(&sub), 0);
	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &unsub.op));
	zexpect_equal(test_op_wait(&unsub), 0);
	zexpect_equal(peer.ccc, 0U);
	zexpect_equal(atomic_get(&peer.req_count), 2);
}

#if defined(CONFIG_BT_GATT_AUTO_DISCOVER_CCC)
static ZTEST(async_gatt, test_subscribe_discovers_ccc)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct bt_gatt_discover_params disc_params = { 0 };
	struct test_op op;

	test_op_init(&op);
	params.ccc_handle = BT_GATT_AUTO_DISCOVER_CCC_HANDLE;
	params.end_handle = PEER_CCC_HANDLE;
	params.disc_params = &disc_params;

	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(peer.ccc, BT_GATT_CCC_NOTIFY);
	zexpect_equal(params.ccc_handle, PEER_CCC_HANDLE);

	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);

	/* No descriptor, and an error while looking for it */
	params = sub_params();
	params.ccc_handle = BT_GATT_AUTO_DISCOVER_CCC_HANDLE;
	params.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	params.value_handle = PEER_SVC2_HANDLE;
	params.disc_params = &disc_params;
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -ENOENT);

	peer.err = BT_ATT_ERR_AUTHORIZATION;
	params.value_handle = PEER_VAL_HANDLE;
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), BT_ATT_ERR_AUTHORIZATION);
	peer.err = 0U;

	/* It can be tried again */
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
}
#endif /* CONFIG_BT_GATT_AUTO_DISCOVER_CCC */

/* More requests than the pools of the Host have room for */
#define MANY (CONFIG_BT_ATT_TX_COUNT * 3)

static ZTEST(async_gatt, test_many_from_one_thread)
{
	static struct bt_gatt_read_params params[MANY];
	static struct test_op ops[MANY];

	/* The peer responds only when all of them have been accepted */
	peer.is_held = true;
	ARRAY_FOR_EACH(ops, i) {
		test_op_init(&ops[i]);
		params[i] = read_params();
		zassert_ok(bt_gatt_read_async(conn, &params[i], &ops[i].op));
	}

	test_settle();
	zexpect_equal(atomic_get(&peer.req_count), 1);
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));

	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(test_op_wait(&ops[i]), 0);
		zexpect_true(i == 0U || ops[i - 1U].seq < ops[i].seq, "Out of order at %zu", i);
	}

	zexpect_equal(data_cnt, MANY);
}

static void sync_read_done(struct bt_conn *c, uint8_t err, struct bt_gatt_write_params *params)
{
}

static ZTEST(async_gatt, test_buffers_held_by_sync_requests)
{
	static struct bt_gatt_write_params writes[CONFIG_BT_ATT_TX_COUNT];
	struct bt_gatt_read_params params = read_params();
	const uint8_t value = 0U;
	struct test_op op;

	test_op_init(&op);

	/* The operation is queued ahead of synchronous requests that have all the buffers: they are
	 * sent first, or none of them ever is
	 */
	peer.is_held = true;
	ARRAY_FOR_EACH(writes, i) {
		writes[i] = (struct bt_gatt_write_params){
			.func = sync_read_done,
			.handle = PEER_VAL_HANDLE,
			.data = &value,
			.length = sizeof(value),
		};
	}

	for (size_t i = 0U; i < ARRAY_SIZE(writes) - 1U; i++) {
		zassert_ok(bt_gatt_write(conn, &writes[i]));
	}

	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	test_settle();
	zassert_ok(bt_gatt_write(conn, &writes[ARRAY_SIZE(writes) - 1U]));
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(atomic_get(&peer.req_count), CONFIG_BT_ATT_TX_COUNT + 1);
}

static ZTEST(async_gatt, test_same_params)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);
	peer.is_held = true;

	zassert_ok(bt_gatt_read_async(conn, &params, &a.op));
	zexpect_equal(bt_gatt_read_async(conn, &params, &b.op), -EBUSY);
	zexpect_equal(bt_gatt_read(conn, &params), -EBUSY);
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&a), 0);
}

static ZTEST(async_gatt, test_cancel_queued)
{
	struct bt_gatt_read_params params[3] = {read_params(), read_params(), read_params()};
	struct test_op ops[3];

	ARRAY_FOR_EACH(ops, i) {
		test_op_init(&ops[i]);
	}

	peer.is_held = true;
	ARRAY_FOR_EACH(ops, i) {
		zassert_ok(bt_gatt_read_async(conn, &params[i], &ops[i].op));
	}

	/* The first one waits for its response, the others wait for the bearer */
	test_settle();
	bt_async_cancel(&ops[1].op);
	zexpect_equal(test_op_wait(&ops[1]), -ECANCELED);

	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&ops[0]), 0);
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&ops[2]), 0);
	zexpect_equal(atomic_get(&peer.req_count), 2);
	zexpect_equal(data_cnt, 2U);
}

static ZTEST(async_gatt, test_cancel_sent)
{
	struct bt_gatt_read_params params = read_params();
	struct bt_gatt_write_params write = long_write_params();
	struct test_op op;

	test_op_init(&op);
	peer.is_held = true;

	/* A read has no effect on the peer, so it can be given up. The late response is not taken
	 * for that of the next request.
	 */
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	test_settle();
	bt_async_cancel(&op.op);
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	test_settle();
	zexpect_equal(atomic_get(&peer.req_count), 1);
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	zexpect_equal(data_cnt, 0U);
	zexpect_equal(op.count, 1U);
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(data_cnt, 1U);

	/* A write may have been done */
	write.length = 1U;
	zassert_ok(bt_gatt_write_async(conn, &write, &op.op));
	test_settle();
	bt_async_cancel(&op.op);
	test_settle();
	zexpect_equal(op.count, 2U);
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), 0);
}

static ZTEST(async_gatt, test_cancel_long_write)
{
	struct bt_gatt_write_params params = long_write_params();
	struct test_op op;

	test_op_init(&op);
	peer.is_held = true;

	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	test_settle();
	bt_async_cancel(&op.op);
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();

	/* The peer has the first part, and drops it */
	zassert_equal(atomic_get(&peer.req_count), 2);
	zexpect_equal(peer.req_log[1], BT_ATT_OP_EXEC_WRITE_REQ);
	zexpect_equal(op.count, 0U, "Completed before the peer has dropped the part");
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	zexpect_equal(peer.val_len, 4U);
}

static ZTEST(async_gatt, test_security_needed)
{
	struct bt_gatt_read_params params[2] = {read_params(), read_params()};
	struct test_op ops[2];

	if (!IS_ENABLED(CONFIG_BT_ATT_RETRY_ON_SEC_ERR)) {
		ztest_test_skip();
	}

	/* The Host asks for a higher security level and keeps the request for a second try, which
	 * can be cancelled: the peer has not done anything
	 */
	test_op_init(&ops[0]);
	test_op_init(&ops[1]);
	peer.err = BT_ATT_ERR_AUTHENTICATION;
	zassert_ok(bt_gatt_read_async(conn, &params[0], &ops[0].op));
	zassert_ok(bt_gatt_read_async(conn, &params[1], &ops[1].op));
	test_settle();
	zexpect_equal(ops[0].count, 0U);
	zexpect_equal(atomic_get(&peer.req_count), 1);

	peer.err = 0U;
	bt_async_cancel(&ops[0].op);
	zexpect_equal(test_op_wait(&ops[0]), -ECANCELED);
	zexpect_equal(test_op_wait(&ops[1]), 0);
	zexpect_equal(atomic_get(&peer.req_count), 2);
}

static struct bt_async_op *op_to_cancel;

static void cancel_in_data(void)
{
	bt_async_cancel(op_to_cancel);
}

static ZTEST(async_gatt, test_cancel_in_data_callback)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op;

	test_op_init(&op);
	long_value();
	op_to_cancel = &op.op;
	in_data = cancel_in_data;

	zassert_ok(bt_gatt_read_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	test_settle();
	zexpect_equal(data_cnt, 1U);
	zexpect_equal(atomic_get(&peer.req_count), 1);
}

static ZTEST(async_gatt, test_cancel_exchange_mtu)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op, other;

	test_op_init(&op);
	test_op_init(&other);
	peer.is_held = true;

	zassert_ok(bt_gatt_read_async(conn, &params, &other.op));
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &op.op));
	test_settle();
	bt_async_cancel(&op.op);
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));

	/* It has had no effect: the exchange is still to be done */
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
}

static ZTEST(async_gatt, test_disconnected)
{
	struct bt_gatt_read_params params[3] = {read_params(), read_params(), read_params()};
	struct bt_gatt_subscribe_params sub = sub_params();
	struct test_op ops[3], sub_op, late;

	ARRAY_FOR_EACH(ops, i) {
		test_op_init(&ops[i]);
	}
	test_op_init(&sub_op);
	test_op_init(&late);
	peer.is_held = true;

	/* One with the peer, one that waits for the bearer, one in a queue that a subscription
	 * holds up, and that subscription
	 */
	zassert_ok(bt_gatt_read_async(conn, &params[0], &ops[0].op));
	zassert_ok(bt_gatt_read_async(conn, &params[1], &ops[1].op));
	zassert_ok(bt_gatt_subscribe_async(conn, &sub, &sub_op.op));
	zassert_ok(bt_gatt_read_async(conn, &params[2], &ops[2].op));
	test_settle();

	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	test_settle();
	zassert_equal(test_conn_events.disconnected, 1U);

	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(ops[i].count, 1U);
		zexpect_equal(ops[i].result, -ENOTCONN);
		zexpect_true(ops[i].seq < test_conn_events.disconnected_seq);
	}
	zexpect_equal(sub_op.count, 1U);
	zexpect_equal(sub_op.result, -ENOTCONN);
	zexpect_equal(unsubscribed_cnt, 0U);

	/* The connection is not there any more, but its object is */
	zassert_ok(bt_gatt_read_async(conn, &params[0], &late.op));
	zexpect_equal(test_op_wait(&late), -ENOTCONN);
}

static int disconnect(struct test_op *op)
{
	return bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &op->op);
}

/* The peer does not respond to a subscribe, which no operation gets past but the one that ends the
 * connection
 */
static ZTEST(async_gatt, test_disconnect_during_subscribe)
{
	struct bt_gatt_subscribe_params sub = sub_params();
	struct bt_gatt_read_params read = read_params();
	struct test_op sub_op, read_op, disconnect_op;

	test_op_init(&sub_op);
	test_op_init(&read_op);
	test_op_init(&disconnect_op);
	peer.is_held = true;

	zassert_ok(bt_gatt_subscribe_async(conn, &sub, &sub_op.op));
	zassert_ok(bt_gatt_read_async(conn, &read, &read_op.op));
	test_settle();
	zassert_ok(disconnect(&disconnect_op));
	zexpect_equal(test_op_wait(&disconnect_op), 0);
	test_settle();
	zexpect_equal(sub_op.result, -ENOTCONN);
	zexpect_equal(read_op.result, -ENOTCONN);
	zexpect_equal(atomic_get(&peer.req_count), 1);
	zexpect_equal(test_conn_events.disconnected, 1U);
}

static struct test_op after_ops[3];

static void after_next(struct test_op *op)
{
	static struct bt_gatt_read_params read;

	if (op == &after_ops[0]) {
		read = read_params();
		zexpect_ok(bt_gatt_read_async(conn, &read, &after_ops[1].op));
	} else if (op == &after_ops[1]) {
		zexpect_ok(disconnect(&after_ops[2]));
	} else {
		/* The last one */
	}
}

/* A completion callback goes on with the next operation, and the connection is gone. All of them
 * complete before the application is told that, and can release the memory that they are in.
 */
static ZTEST(async_gatt, test_submit_when_disconnected)
{
	struct bt_gatt_read_params read = read_params();

	ARRAY_FOR_EACH_PTR(after_ops, op) {
		test_op_init(op);
		op->then = after_next;
	}

	peer.is_held = true;
	zassert_ok(bt_gatt_read_async(conn, &read, &after_ops[0].op));
	test_settle();
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	test_settle();
	zassert_equal(test_conn_events.disconnected, 1U);

	zexpect_equal(after_ops[0].result, -ENOTCONN);
	zexpect_equal(after_ops[1].result, -ENOTCONN);
	zexpect_equal(after_ops[2].result, 0);
	ARRAY_FOR_EACH(after_ops, i) {
		zexpect_equal(after_ops[i].count, 1U, "Operation %zu", i);
		zexpect_true(after_ops[i].seq < test_conn_events.disconnected_seq, "Operation %zu",
			     i);
	}
}

/* The parameters are the caller's when the operation has completed: nothing may refer to them */
static struct bt_gatt_subscribe_params own_params;

static void own_params_poison(struct test_op *op)
{
	(void)memset(&own_params, 0xa5, sizeof(own_params));
}

static bool own_params_are_poisoned(void)
{
	const uint8_t *byte = (const uint8_t *)&own_params;

	for (size_t i = 0U; i < sizeof(own_params); i++) {
		if (byte[i] != 0xa5U) {
			return false;
		}
	}

	return true;
}

/* A notification comes before the response to the subscribe, and the application wants no more. The
 * operation goes on until the peer has been told, and is the last to use the parameters.
 */
static ZTEST(async_gatt, test_stop_before_subscribed)
{
	const uint8_t value = 1U;
	struct test_op op;

	test_op_init(&op);
	op.then = own_params_poison;
	own_params = sub_params();
	iter = BT_GATT_ITER_STOP;
	peer.is_held = true;

	zassert_ok(bt_gatt_subscribe_async(conn, &own_params, &op.op));
	test_settle();
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);
	zexpect_equal(op.count, 0U, "Completed with a request on its way");

	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U, "Told although it has stopped");

	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	zexpect_equal(op.count, 0U, "Completed before the peer was told");
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	test_settle();
	zexpect_equal(peer.ccc, 0U);
	zexpect_equal(atomic_get(&peer.req_count), 2);
	zexpect_equal(unsubscribed_cnt, 0U);
	zexpect_equal(unexpected_cnt, 0U);
	zexpect_true(own_params_are_poisoned(), "Written after the completion");

	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);
}

/* The same when the peer has refused the subscription, and when the connection goes */
static ZTEST(async_gatt, test_stop_before_failure)
{
	const uint8_t value = 1U;
	struct test_op op;

	test_op_init(&op);
	op.then = own_params_poison;
	iter = BT_GATT_ITER_STOP;
	peer.is_held = true;
	peer.err = BT_ATT_ERR_AUTHORIZATION;

	own_params = sub_params();
	zassert_ok(bt_gatt_subscribe_async(conn, &own_params, &op.op));
	test_settle();
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	zexpect_equal(atomic_get(&peer.req_count), 1);
	zexpect_true(own_params_are_poisoned());

	own_params = sub_params();
	zassert_ok(bt_gatt_subscribe_async(conn, &own_params, &op.op));
	test_settle();
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	zexpect_equal(test_op_wait(&op), -ENOTCONN);
	test_settle();
	zexpect_true(own_params_are_poisoned());
	zexpect_equal(unsubscribed_cnt, 0U);
}

static void subscribed_func(struct bt_conn *c, uint8_t err, struct bt_gatt_subscribe_params *params)
{
}

/* A subscribe of the synchronous function is on its way when the operation has its turn: as with
 * bt_gatt_unsubscribe(), what counts is that there is no subscription in the end
 */
static ZTEST(async_gatt, test_unsubscribe_during_sync_subscribe)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct test_op op;

	test_op_init(&op);
	params.subscribe = subscribed_func;
	peer.is_held = true;

	zassert_ok(bt_gatt_subscribe(conn, &params));
	test_settle();
	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(peer.ccc, 0U);
	zexpect_equal(unsubscribed_cnt, 1U);
	zexpect_true(unsubscribed_seq < op.seq);
}

/* The parameters are those of an operation: every synchronous function refuses them, and changes
 * nothing. Here the request waits for the bearer, so there is something to change.
 */
static ZTEST(async_gatt, test_params_of_operation)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct bt_gatt_read_params read = read_params();
	const uint8_t value = 1U;
	struct test_op first, op, second;

	test_op_init(&first);
	test_op_init(&op);
	test_op_init(&second);
	peer.is_held = true;

	zassert_ok(bt_gatt_read_async(conn, &read, &first.op));
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	test_settle();

	zexpect_equal(bt_gatt_unsubscribe(conn, &params), -EBUSY);
	zexpect_equal(bt_gatt_subscribe(conn, &params), -EBUSY);
	zexpect_equal(bt_gatt_resubscribe(BT_ID_DEFAULT, bt_conn_get_dst(conn), &params), -EBUSY);
	bt_gatt_cancel(conn, &params);
	zexpect_equal(params.value, BT_GATT_CCC_NOTIFY);

	/* Nor can another operation have them */
	zexpect_equal(bt_gatt_unsubscribe_async(conn, &params, &second.op), -EBUSY);
	zexpect_equal(bt_gatt_read(conn, &read), -EBUSY);
	zexpect_equal(bt_gatt_read_async(conn, &read, &second.op), -EBUSY);

	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&first), 0);
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(peer.ccc, BT_GATT_CCC_NOTIFY);
	zexpect_equal(second.count, 0U);
	zexpect_equal(unsubscribed_cnt, 0U);
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);

	zassert_ok(bt_gatt_unsubscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
}

static uint8_t sync_read_func(struct bt_conn *c, uint8_t err, struct bt_gatt_read_params *params,
			      const void *buf, uint16_t len)
{
	data_cnt += (buf != NULL) ? 1U : 0U;

	return BT_GATT_ITER_CONTINUE;
}

/* The other way round: a synchronous procedure uses the parameters, and goes on with them. The
 * operation does not become the one that the response is for.
 */
static ZTEST(async_gatt, test_params_of_sync_procedure)
{
	struct bt_gatt_read_params read = read_params();
	struct bt_gatt_subscribe_params sub = sub_params();
	struct test_op op;

	test_op_init(&op);
	read.func = sync_read_func;
	sub.subscribe = NULL;
	peer.is_held = true;

	zassert_ok(bt_gatt_read(conn, &read));
	zassert_ok(bt_gatt_read_async(conn, &read, &op.op));
	zexpect_equal(test_op_wait(&op), -EBUSY);
	(void)memset(&op, 0xa5, sizeof(op));
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	zexpect_equal(data_cnt, 1U);

	test_op_init(&op);
	zassert_ok(bt_gatt_subscribe(conn, &sub));
	zassert_ok(bt_gatt_subscribe_async(conn, &sub, &op.op));
	zexpect_equal(test_op_wait(&op), -EALREADY);
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	zexpect_equal(peer.ccc, BT_GATT_CCC_NOTIFY);

	zassert_ok(bt_gatt_unsubscribe_async(conn, &sub, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
}

static struct bt_gatt_discover_params chain_params;
static int chain_ret;

static void chain_sync_discover(void)
{
	chain_params.start_handle = PEER_CHRC_HANDLE;
	chain_ret = bt_gatt_discover(conn, &chain_params);
}

/* How a discovery is chained with the synchronous function, in the callback for data. The operation
 * is about to complete, and must not have a request then.
 */
static ZTEST(async_gatt, test_sync_function_in_data_callback)
{
	struct test_op op;

	test_op_init(&op);
	chain_ret = TEST_NO_RESULT;
	chain_params = (struct bt_gatt_discover_params){
		.func = discover_func,
		.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE,
		.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE,
		.type = BT_GATT_DISCOVER_ATTRIBUTE,
	};
	in_data = chain_sync_discover;
	iter = BT_GATT_ITER_STOP;

	zassert_ok(bt_gatt_discover_async(conn, &chain_params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	(void)memset(&op, 0xa5, sizeof(op));
	test_settle();
	zexpect_equal(chain_ret, -EBUSY);
	zexpect_equal(attr_cnt, 1U);
	zexpect_equal(atomic_get(&peer.req_count), 1);
}

static unsigned int exchanged_cnt;

static void exchanged_func(struct bt_conn *c, uint8_t err, struct bt_gatt_exchange_params *params)
{
	exchanged_cnt++;
}

/* The MTU is being exchanged already: the operation completes when that has ended, and the MTU is
 * the new one then
 */
static ZTEST(async_gatt, test_exchange_mtu_joins)
{
	struct bt_gatt_exchange_params params = { .func = exchanged_func };
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);
	exchanged_cnt = 0U;
	peer.mtu = 65U;
	peer.is_held = true;

	zassert_ok(bt_gatt_exchange_mtu(conn, &params));
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &a.op));
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &b.op));
	test_settle();
	zexpect_equal(a.count + b.count, 0U, "Completed before the exchange has ended");

	/* The exchange goes on without the operation */
	bt_async_cancel(&b.op);
	zexpect_equal(test_op_wait(&b), -EINPROGRESS);

	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&a), 0);
	zexpect_equal(exchanged_cnt, 1U);
	zexpect_equal(bt_gatt_get_mtu(conn), MIN(65U, BT_LOCAL_ATT_MTU_UATT));

	zassert_ok(bt_gatt_exchange_mtu_async(conn, &b.op));
	zexpect_equal(test_op_wait(&b), -EALREADY);
}

/* The exchange that an operation waits for is given up by somebody else: the peer has not responded
 * with an error, and the operation has not been cancelled
 */
static ZTEST(async_gatt, test_exchange_mtu_joins_cancelled)
{
	struct bt_gatt_exchange_params params = { .func = exchanged_func };
	struct bt_gatt_read_params read = read_params();
	struct test_op a, b, other;

	test_op_init(&a);
	test_op_init(&b);
	test_op_init(&other);
	peer.is_held = true;

	/* The request of the first one is not sent before the peer has responded to the read */
	zassert_ok(bt_gatt_read_async(conn, &read, &other.op));
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &a.op));
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &b.op));
	test_settle();
	bt_async_cancel(&a.op);
	zexpect_equal(test_op_wait(&a), -ECANCELED);
	zexpect_equal(test_op_wait(&b), -EINPROGRESS);
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&other), 0);

	zassert_ok(bt_gatt_exchange_mtu(conn, &params));
	zassert_ok(bt_gatt_exchange_mtu_async(conn, &b.op));
	test_settle();
	bt_gatt_cancel(conn, &params);
	zexpect_equal(test_op_wait(&b), -EINPROGRESS);
}

static ZTEST(async_gatt, test_no_connection_object)
{
	struct bt_gatt_read_params params = read_params();
	struct test_op op;

	test_op_init(&op);
	zexpect_equal(bt_gatt_read_async(NULL, &params, &op.op), -EINVAL);
	zexpect_equal(bt_gatt_exchange_mtu_async(NULL, &op.op), -EINVAL);
	zexpect_equal(bt_conn_disconnect_async(NULL, BT_HCI_ERR_REMOTE_USER_TERM_CONN, &op.op),
		      -EINVAL);
}

static uint8_t write_err;
static unsigned int written_cnt;

static void written_func(struct bt_conn *c, uint8_t err, struct bt_gatt_write_params *params)
{
	write_err = err;
	written_cnt++;
}

static struct bt_gatt_write_params write_params_of(const void *buf, uint16_t len)
{
	return (struct bt_gatt_write_params){
		.func = written_func,
		.handle = PEER_VAL_HANDLE,
		.data = buf,
		.length = len,
	};
}

/* The peer sends the response to another kind of request, and the Host disconnects */
static ZTEST(async_gatt, test_response_of_other_request)
{
	const uint8_t value = 1U;
	struct bt_gatt_write_params params = write_params_of(&value, sizeof(value));
	struct test_op op;

	test_op_init(&op);
	peer.raw_rsp[0] = BT_ATT_OP_READ_RSP;
	peer.raw_rsp_len = 2U;
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -ENOTCONN);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
}

/* The peer has one queue for the parts of long writes, and an operation gets it for itself: the one
 * that comes later is refused, whether it is synchronous or not
 */
static ZTEST(async_gatt, test_long_writes)
{
	static uint8_t value[LONG_LEN];
	const uint8_t short_value = 1U;
	struct bt_gatt_write_params params = write_params_of(value, sizeof(value));
	struct bt_gatt_write_params sync = write_params_of(value, sizeof(value));
	struct bt_gatt_write_params sync_short = write_params_of(&short_value, 1U);
	struct test_op op;

	test_op_init(&op);
	written_cnt = 0U;
	(void)memset(value, 0x33, sizeof(value));
	peer.is_held = true;

	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	test_settle();
	zexpect_equal(bt_gatt_write(conn, &sync), -EBUSY);
	/* One in a single request does not use the queue */
	zexpect_ok(bt_gatt_write(conn, &sync_short));
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(written_cnt, 1U);

	/* The other way round */
	peer.is_held = true;
	sync = write_params_of(value, sizeof(value));
	params = write_params_of(value, sizeof(value));
	zassert_ok(bt_gatt_write(conn, &sync));
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -EBUSY);
	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	test_settle();
	zexpect_equal(written_cnt, 2U);
	zexpect_equal(write_err, 0U);

	/* It is free again */
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_ok(bt_gatt_write(conn, &sync));
	test_settle();
	zexpect_equal(written_cnt, 3U);
}

/* The peer connects an enhanced bearer, which gets requests before the other one. It is no part of
 * what peer.c knows. Returns the CID that the Host has for it.
 */
static uint16_t eatt_up(void)
{
	const struct {
		struct bt_l2cap_sig_hdr hdr;
		uint16_t psm;
		uint16_t mtu;
		uint16_t mps;
		uint16_t credits;
		uint16_t scid;
	} __packed pdu = {
		.hdr = {
			.code = BT_L2CAP_ECRED_CONN_REQ,
			.ident = 1U,
			.len = sys_cpu_to_le16(sizeof(pdu) - sizeof(pdu.hdr)),
		},
		.psm = sys_cpu_to_le16(BT_EATT_PSM),
		.mtu = sys_cpu_to_le16(EATT_MTU),
		/* An SDU with the largest ATT PDU in one packet */
		.mps = sys_cpu_to_le16(EATT_MTU + BT_L2CAP_SDU_HDR_SIZE),
		.credits = sys_cpu_to_le16(10U),
		.scid = sys_cpu_to_le16(EATT_CID),
	};

	/* It needs an encrypted connection */
	conn->sec_level = BT_SECURITY_L2;
	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_LE_SIG, &pdu, sizeof(pdu));
	test_settle();
	zassert_equal(atomic_clear(&peer.other_count), 1);

	return BT_L2CAP_LE_CHAN(bt_l2cap_le_lookup_tx_cid(conn, EATT_CID))->rx.cid;
}

/* The unenhanced bearer goes before the connection does. A cancel takes the requests back from ATT
 * then as well, so that nothing uses the operations when the connection goes.
 */
static ZTEST(async_gatt, test_cancel_without_unenhanced_bearer)
{
	static const uint8_t unexpected = BT_ATT_OP_WRITE_RSP;
	struct bt_gatt_read_params params[3];
	struct test_op ops[3];

	Z_TEST_SKIP_IFNDEF(CONFIG_BT_EATT);

	(void)eatt_up();
	peer.is_held = true;
	ctlr_hold_disconn(true);

	/* One for each bearer, and one that waits */
	ARRAY_FOR_EACH(ops, i) {
		test_op_init(&ops[i]);
		params[i] = read_params();
		zassert_ok(bt_gatt_read_async(conn, &params[i], &ops[i].op));
	}

	test_settle();
	zassert_equal(peer.other_cid, EATT_CID);
	zassert_equal(atomic_get(&peer.req_count), 1);

	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_ATT, &unexpected, sizeof(unexpected));
	test_settle();
	zexpect_equal(ops[0].count, 0U);
	zexpect_equal(ops[1].count, 1U);
	zexpect_equal(ops[2].count, 0U);

	bt_async_cancel(&ops[0].op);
	bt_async_cancel(&ops[2].op);
	zexpect_equal(test_op_wait(&ops[0]), -ECANCELED);
	zexpect_equal(test_op_wait(&ops[2]), -ECANCELED);
	(void)memset(ops, 0xa5, sizeof(ops));

	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_LOCALHOST_TERM_CONN);
	test_settle();
	zexpect_equal(test_conn_events.disconnected, 1U);
}

/* The peer stops responding in the middle of a write in parts */
static ZTEST(async_gatt, test_long_write_timeout)
{
	struct bt_gatt_write_params params = long_write_params();
	struct test_op op;

	test_op_init(&op);
	peer.is_held = true;
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	test_settle();
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	(void)k_sleep(PAST_ATT_TIMEOUT);
	zexpect_equal(op.count, 1U);
	zexpect_equal(op.result, -ETIMEDOUT);
}

/* The bearer goes in the middle of a write in two parts, and the connection stays: the peer is told
 * on the other one to drop what it has got, also if that is open for the request on its way
 */
static void long_write_loses_bearer(unsigned int responses)
{
	static const uint8_t value[2U * EATT_PART_LEN];
	struct {
		uint16_t sdu_len;
		uint8_t op;
		uint16_t handle;
		uint16_t offset;
		uint8_t value[EATT_PART_LEN];
	} __packed rsp = {
		.sdu_len = sys_cpu_to_le16(sizeof(rsp) - sizeof(rsp.sdu_len)),
		.op = BT_ATT_OP_PREPARE_WRITE_RSP,
		.handle = sys_cpu_to_le16(PEER_VAL_HANDLE),
	};
	struct {
		struct bt_l2cap_sig_hdr hdr;
		struct bt_l2cap_disconn_req req;
	} __packed disconn = {
		.hdr = {
			.code = BT_L2CAP_DISCONN_REQ,
			.ident = 2U,
			.len = sys_cpu_to_le16(sizeof(disconn.req)),
		},
		.req.scid = sys_cpu_to_le16(EATT_CID),
	};
	struct bt_gatt_write_params params = {
		.handle = PEER_VAL_HANDLE,
		.data = value,
		.length = sizeof(value),
	};
	struct test_op op;
	uint16_t cid;

	test_op_init(&op);
	(void)atomic_clear(&peer.other_count);
	(void)atomic_clear(&peer.req_count);
	cid = eatt_up();
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	test_settle();
	zassert_equal(peer.other_cid, EATT_CID);

	for (unsigned int i = 0U; i < responses; i++) {
		rsp.offset = sys_cpu_to_le16(i * EATT_PART_LEN);
		ctlr_l2cap_rx(CTLR_HANDLE(0), cid, &rsp, sizeof(rsp));
		test_settle();
	}

	zassert_equal(op.count, 0U, "%u", responses);
	zassert_equal(atomic_get(&peer.req_count), 0);

	disconn.req.dcid = sys_cpu_to_le16(cid);
	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_LE_SIG, &disconn, sizeof(disconn));
	zexpect_equal(test_op_wait(&op), -ECONNRESET);
	zexpect_equal(atomic_get(&peer.req_count), 1, "%u", responses);
	zexpect_equal(peer.req_log[0], BT_ATT_OP_EXEC_WRITE_REQ);
	zexpect_equal(test_conn_events.disconnected, 0U);
}

static ZTEST(async_gatt, test_long_write_loses_bearer)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_BT_EATT);

	/* After the first and the second part, and after the request to execute them */
	for (unsigned int responses = 0U; responses <= 2U; responses++) {
		long_write_loses_bearer(responses);
	}
}

/* The subscriptions to a bonded peer outlive the connection, if they are not volatile */
static ZTEST(async_gatt, test_bonded_peer_returns)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct bt_gatt_subscribe_params volatile_params = sub_params();
	const bt_addr_le_t addr = *bt_conn_get_dst(conn);
	const uint8_t value = 1U;
	struct test_op op;

	test_op_init(&op);
	zassert_not_null(bt_keys_get_type(BT_KEYS_LTK_P256, BT_ID_DEFAULT, &addr));
	atomic_set_bit(volatile_params.flags, BT_GATT_SUBSCRIBE_FLAG_VOLATILE);

	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);
	zassert_ok(bt_gatt_subscribe_async(conn, &volatile_params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);

	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	test_settle();
	zexpect_equal(unsubscribed_cnt, 1U);
	(void)memset(&volatile_params, 0xa5, sizeof(volatile_params));
	bt_conn_drop(&conn);

	conn = test_connect(0U);
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), -EALREADY);

	zassert_ok(bt_unpair(BT_ID_DEFAULT, &addr));
	zexpect_equal(unsubscribed_cnt, 2U);
}

/* bt_unpair() ends the subscription before the peer has responded, and tells that once */
static ZTEST(async_gatt, test_unpair_during_subscribe)
{
	struct bt_gatt_subscribe_params params = sub_params();
	struct test_op op;

	test_op_init(&op);
	ctlr_hold_disconn(true);
	peer.is_held = true;

	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	test_settle();
	zassert_ok(bt_unpair(BT_ID_DEFAULT, bt_conn_get_dst(conn)));
	zexpect_equal(unsubscribed_cnt, 1U);
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_LOCALHOST_TERM_CONN);
	zexpect_equal(test_op_wait(&op), -ENOTCONN);
	zexpect_equal(unsubscribed_cnt, 1U);
}

ZTEST_SUITE(async_gatt, NULL, NULL, gatt_before, gatt_after, NULL);

static uint8_t sync_long_value[LONG_LEN];
static struct bt_gatt_write_params sync_long;
static int sync_long_ret;

static void sync_long_entry(void *p1, void *p2, void *p3)
{
	ARGS_UNUSED(p1, p2, p3);

	sync_long_ret = bt_gatt_write(conn, &sync_long);
}

/* A synchronous long write waits for a request. The operation that comes meanwhile gets the queue
 * of the peer.
 */
static ZTEST(async_gatt, test_long_write_during_sync)
{
	static struct bt_gatt_write_params writes[CONFIG_BT_ATT_TX_COUNT];
	static K_THREAD_STACK_DEFINE(stack, 2048);
	static struct k_thread thread;
	static uint8_t value[LONG_LEN];
	const uint8_t short_value = 1U;
	struct bt_gatt_write_params params = write_params_of(value, sizeof(value));
	struct test_op op;

	test_op_init(&op);
	written_cnt = 0U;
	peer.is_held = true;

	ARRAY_FOR_EACH_PTR(writes, write) {
		*write = write_params_of(&short_value, sizeof(short_value));
		zassert_ok(bt_gatt_write(conn, write));
	}

	sync_long = write_params_of(sync_long_value, sizeof(sync_long_value));
	(void)k_thread_create(&thread, stack, K_THREAD_STACK_SIZEOF(stack), sync_long_entry, NULL,
			      NULL, NULL, K_PRIO_PREEMPT(1), 0, K_NO_WAIT);
	test_settle();
	zassert_ok(bt_gatt_write_async(conn, &params, &op.op));
	test_settle();

	/* The first response frees the request that the thread waits for */
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zassert_ok(k_thread_join(&thread, TEST_TIMEOUT));
	zexpect_equal(sync_long_ret, -EBUSY, "%d", sync_long_ret);

	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), 0);
	test_settle();
	zexpect_equal(written_cnt, CONFIG_BT_ATT_TX_COUNT);
}

/* The application has subscribed, and submits that once more with the same parameters. Before it is
 * the turn of the operation, it stops the subscription in the callback for a notification.
 */
static ZTEST(async_gatt, test_stop_before_second_subscribe)
{
	/* One of the two lasts until the connection goes */
	static struct bt_gatt_subscribe_params params, other_params;
	const uint8_t value = 0x5aU;
	struct test_op op, other_op;

	test_op_init(&op);
	test_op_init(&other_op);
	params = sub_params();
	/* The Host unsubscribes with the synchronous function, whose result nobody asks for */
	params.subscribe = NULL;
	other_params = sub_params();
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	zexpect_equal(test_op_wait(&op), 0);

	/* The one ahead of it is a subscription to something else, which waits for the peer */
	peer.is_held = true;
	other_params.value_handle = PEER_CHRC_HANDLE;
	zassert_ok(bt_gatt_subscribe_async(conn, &other_params, &other_op.op));
	zassert_ok(bt_gatt_subscribe_async(conn, &params, &op.op));
	test_settle();

	iter = BT_GATT_ITER_STOP;
	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U);

	peer.is_held = false;
	zexpect_true(peer_respond(CTLR_HANDLE(0)));
	zexpect_equal(test_op_wait(&op), -ECANCELED);
	test_settle();
	zexpect_equal(unsubscribed_cnt, 1U);

	peer_notify(CTLR_HANDLE(0), &value, sizeof(value));
	test_settle();
	zexpect_equal(notify_cnt, 1U, "Told although it has stopped");
}
