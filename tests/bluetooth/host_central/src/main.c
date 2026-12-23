/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* A central, with a controller and a peer in the test */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "host/att_internal.h"
#include "host/conn_internal.h"
#include "host/hci_core.h"
#include "host/id.h"
#include "host/keys.h"
#include "host/l2cap_internal.h"

#define DT_DRV_COMPAT zephyr_bt_hci_test

/* The largest return parameters, those of Read Local Supported Commands */
#define RP_SIZE sizeof(struct bt_hci_rp_read_supported_commands)

#define TEST_CONN_HANDLE 0x0001U
#define TEST_TIMEOUT     K_SECONDS(1)

#define RPA_TIMEOUT_S 10U

static const struct device *const hci_dev = DEVICE_DT_GET(DT_DRV_INST(0));

static const bt_addr_le_t peer = {
	.type = BT_ADDR_LE_RANDOM,
	.a.val = {0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
};

/* The commands for a connection, and what the controller or the driver does with them */
static struct test_cmd {
	uint16_t opcode;
	/* Status of the responses */
	uint8_t status;
	/* How often the driver is to fail to send it */
	unsigned int send_failures;
	/* How often the controller has got it */
	unsigned int count;
} create_cmd, cancel_cmd;

static bool is_scanning;

/* That of the event which tells that a connection is down */
static uint8_t disconn_status;

static void *evt_create(struct net_buf **buf, uint8_t evt, uint8_t len)
{
	struct bt_hci_evt_hdr *hdr;

	*buf = bt_buf_get_evt(evt, false, K_FOREVER);
	hdr = net_buf_add(*buf, sizeof(*hdr));
	hdr->evt = evt;
	hdr->len = len;

	return memset(net_buf_add(*buf, len), 0, len);
}

static void disconn_complete_send(void)
{
	struct bt_hci_evt_disconn_complete *evt;
	struct net_buf *buf;

	evt = evt_create(&buf, BT_HCI_EVT_DISCONN_COMPLETE, sizeof(*evt));
	evt->status = disconn_status;
	evt->handle = sys_cpu_to_le16(TEST_CONN_HANDLE);
	evt->reason = BT_HCI_ERR_LOCALHOST_TERM_CONN;
	bt_hci_recv(hci_dev, buf);
}

static int cmd_handle(struct net_buf *cmd)
{
	const struct bt_hci_cmd_hdr *hdr = net_buf_pull_mem(cmd, sizeof(*hdr));
	const uint16_t opcode = sys_le16_to_cpu(hdr->opcode);
	struct test_cmd *test_cmds[] = {&create_cmd, &cancel_cmd};
	struct bt_hci_evt_cmd_complete *cc;
	struct net_buf *buf;
	uint8_t *rp;

	if (opcode == BT_HCI_OP_HOST_NUM_COMPLETED_PACKETS) {
		/* Has no response */
		return 0;
	}

	ARRAY_FOR_EACH(test_cmds, i) {
		if (test_cmds[i]->opcode == opcode && test_cmds[i]->send_failures > 0U) {
			test_cmds[i]->send_failures--;
			return -EIO;
		}
	}

	cc = evt_create(&buf, BT_HCI_EVT_CMD_COMPLETE, sizeof(*cc) + RP_SIZE);
	cc->ncmd = 1U;
	cc->opcode = hdr->opcode;
	/* The first one is the status */
	rp = (uint8_t *)&cc[1];

	ARRAY_FOR_EACH(test_cmds, i) {
		if (test_cmds[i]->opcode == opcode) {
			test_cmds[i]->count++;
			rp[0] = test_cmds[i]->status;
		}
	}

	switch (opcode) {
	case BT_HCI_OP_READ_LOCAL_FEATURES:
		/* LE supported, BR/EDR not supported */
		((struct bt_hci_rp_read_local_features *)rp)->features[4] = BIT(5) | BIT(6);
		break;
	case BT_HCI_OP_READ_SUPPORTED_COMMANDS:
		(void)memset(((struct bt_hci_rp_read_supported_commands *)rp)->commands, 0xff,
			     sizeof(((struct bt_hci_rp_read_supported_commands *)rp)->commands));
		break;
	case BT_HCI_OP_READ_BD_ADDR:
		(void)memset(&((struct bt_hci_rp_read_bd_addr *)rp)->bdaddr, 0x11,
			     sizeof(bt_addr_t));
		break;
	case BT_HCI_OP_LE_READ_LOCAL_FEATURES:
		((struct bt_hci_rp_le_read_local_features *)rp)->features[0] =
			BIT(BT_LE_FEAT_BIT_ENC) | BIT(BT_LE_FEAT_BIT_PRIVACY);
		if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
			((struct bt_hci_rp_le_read_local_features *)rp)->features[1] =
				BIT(BT_LE_FEAT_BIT_EXT_ADV - 8);
		}

		break;
	case BT_HCI_OP_LE_READ_BUFFER_SIZE:
		((struct bt_hci_rp_le_read_buffer_size *)rp)->le_max_len = sys_cpu_to_le16(27U);
		((struct bt_hci_rp_le_read_buffer_size *)rp)->le_max_num = 3U;
		break;
	case BT_HCI_OP_LE_READ_SUPP_STATES:
		(void)memset(((struct bt_hci_rp_le_read_supp_states *)rp)->le_states, 0xff, 8U);
		break;
	case BT_HCI_OP_LE_READ_RL_SIZE:
		((struct bt_hci_rp_le_read_rl_size *)rp)->rl_size = CONFIG_BT_MAX_PAIRED - 1U;
		break;
	case BT_HCI_OP_LE_SET_SCAN_ENABLE:
	case BT_HCI_OP_LE_SET_EXT_SCAN_ENABLE:
		/* The first parameter of both */
		is_scanning = cmd->data[0] != BT_HCI_LE_SCAN_DISABLE;
		break;
	default:
		break;
	}

	bt_hci_recv(hci_dev, buf);

	if (opcode == BT_HCI_OP_DISCONNECT) {
		disconn_complete_send();
	}

	return 0;
}

static int driver_open(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 0;
}

static int driver_close(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 0;
}

static int driver_send(const struct device *dev, struct net_buf *buf)
{
	int err = 0;

	ARG_UNUSED(dev);

	/* The requests to the peer are not looked at: each test sends one at a time */
	if (net_buf_pull_u8(buf) == BT_HCI_H4_CMD) {
		err = cmd_handle(buf);
	}

	if (err == 0) {
		net_buf_unref(buf);
	}

	return err;
}

static DEVICE_API(bt_hci, driver_api) = {
	.open = driver_open,
	.close = driver_close,
	.send = driver_send,
};

static struct bt_hci_driver_data driver_data;
static const struct bt_hci_driver_config driver_config = BT_DT_HCI_DRIVER_CONFIG_INST_GET(0);

DEVICE_DT_INST_DEFINE(0, NULL, NULL, &driver_data, &driver_config, POST_KERNEL,
		      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &driver_api);

static void conn_complete_send(uint8_t status)
{
	struct le_conn_complete {
		struct bt_hci_evt_le_meta_event meta;
		struct bt_hci_evt_le_conn_complete cc;
	} __packed;
	struct le_conn_complete *evt;
	struct net_buf *buf;

	evt = evt_create(&buf, BT_HCI_EVT_LE_META_EVENT, sizeof(*evt));
	evt->meta.subevent = BT_HCI_EVT_LE_CONN_COMPLETE;
	evt->cc.status = status;
	evt->cc.handle = sys_cpu_to_le16(TEST_CONN_HANDLE);
	evt->cc.role = BT_HCI_ROLE_CENTRAL;
	bt_addr_le_copy(&evt->cc.peer_addr, &peer);
	evt->cc.interval = sys_cpu_to_le16(BT_GAP_INIT_CONN_INT_MIN);
	evt->cc.supv_timeout = sys_cpu_to_le16(BT_GAP_MS_TO_CONN_TIMEOUT(4000U));
	bt_hci_recv(hci_dev, buf);
}

static K_SEM_DEFINE(connected_sem, 0, 1);
static K_SEM_DEFINE(disconnected_sem, 0, 1);
static uint8_t connected_err;
static struct bt_conn *conn;

static void connected(struct bt_conn *c, uint8_t err)
{
	ARG_UNUSED(c);

	connected_err = err;
	k_sem_give(&connected_sem);
}

static void disconnected(struct bt_conn *c, uint8_t reason)
{
	ARGS_UNUSED(c, reason);

	k_sem_give(&disconnected_sem);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
};

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	create_cmd = (struct test_cmd){
		.opcode = IS_ENABLED(CONFIG_BT_EXT_ADV) ? BT_HCI_OP_LE_EXT_CREATE_CONN
							: BT_HCI_OP_LE_CREATE_CONN,
	};
	cancel_cmd = (struct test_cmd){ .opcode = BT_HCI_OP_LE_CREATE_CONN_CANCEL };
	is_scanning = false;
	disconn_status = BT_HCI_ERR_SUCCESS;
	k_sem_reset(&connected_sem);
	k_sem_reset(&disconnected_sem);

	zassert_ok(bt_enable(NULL));
	zassert_ok(bt_le_set_rpa_timeout(RPA_TIMEOUT_S));
}

static void conn_put(void)
{
	if (conn != NULL) {
		bt_conn_drop(&conn);
	}
}

static void after(void *fixture)
{
	ARG_UNUSED(fixture);

	zassert_ok(bt_disable());
	conn_put();
}

ZTEST_SUITE(host_central, NULL, NULL, before, after, NULL);

static int create(uint16_t timeout)
{
	struct bt_conn_le_create_param param = *BT_CONN_LE_CREATE_CONN;

	/* In units of 10 ms, 0 for the default */
	param.timeout = timeout;

	return bt_conn_le_create(&peer, &param, BT_LE_CONN_PARAM_DEFAULT, &conn);
}

static int create_auto(void)
{
	return bt_conn_le_create_auto(BT_CONN_LE_CREATE_CONN_AUTO, BT_LE_CONN_PARAM_DEFAULT);
}

/* The application is told that the creation has ended, and can start the next one */
static void creation_end_expect(uint8_t err)
{
	zassert_ok(k_sem_take(&connected_sem, TEST_TIMEOUT), "The application was not told");
	zassert_equal(connected_err, err, "Told error 0x%02x", connected_err);
	conn_put();
	zassert_ok(create(0U), "The next creation was refused");
}

/* The controller can end the creation of a connection with any error */
static ZTEST(host_central, test_creation_fails)
{
	zassert_ok(create(0U));
	conn_complete_send(BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	creation_end_expect(BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	conn_complete_send(BT_HCI_ERR_CONN_FAIL_TO_ESTAB);
	creation_end_expect(BT_HCI_ERR_CONN_FAIL_TO_ESTAB);
}

static ZTEST(host_central, test_auto_creation_fails)
{
	zassert_ok(create_auto());
	conn_complete_send(BT_HCI_ERR_CONN_FAIL_TO_ESTAB);
	creation_end_expect(BT_HCI_ERR_CONN_FAIL_TO_ESTAB);
}

/* For a new private address, the Host cancels the creation and starts it again, which the
 * controller refuses
 */
static void restart_refused(void)
{
	create_cmd.status = BT_HCI_ERR_CMD_DISALLOWED;
	k_sleep(K_MSEC(RPA_TIMEOUT_S * MSEC_PER_SEC + 100U));
	zassert_equal(cancel_cmd.count, 1U, "Cancelled %u times", cancel_cmd.count);
	conn_complete_send(BT_HCI_ERR_UNKNOWN_CONN_ID);
	zassert_ok(k_sem_take(&connected_sem, TEST_TIMEOUT), "The application was not told");
	zassert_equal(create_cmd.count, 2U, "Created %u times", create_cmd.count);

	create_cmd.status = BT_HCI_ERR_SUCCESS;
	k_sem_give(&connected_sem);
	creation_end_expect(BT_HCI_ERR_UNSPECIFIED);
}

static ZTEST(host_central, test_creation_not_restarted)
{
	zassert_ok(create(UINT16_MAX));
	restart_refused();
}

static ZTEST(host_central, test_auto_creation_not_restarted)
{
	zassert_ok(create_auto());
	restart_refused();
}

/* The Host resolves the addresses, as the resolving list of the controller is too small for the
 * bonds. It then looks for the peer with the scanner before it creates the connection.
 */
static void host_resolving_set(void)
{
	for (uint8_t i = 0U; i < CONFIG_BT_MAX_PAIRED; i++) {
		const bt_addr_le_t addr = {
			.type = BT_ADDR_LE_RANDOM,
			.a.val = {i, 0x22U, 0x33U, 0x44U, 0x55U, 0xc0U},
		};
		struct bt_keys *keys = bt_keys_get_type(BT_KEYS_IRK, BT_ID_DEFAULT, &addr);

		zassert_not_null(keys);
		(void)memset(keys->irk.val, i + 1U, sizeof(keys->irk.val));
		bt_id_add(keys);
	}
}

/* The timeout of a creation includes the time that the Host looks for the peer */
static ZTEST(host_central, test_peer_not_found)
{
	host_resolving_set();
	zassert_ok(create(50U));
	zassert_true(is_scanning, "The Host does not look for the peer");

	creation_end_expect(BT_HCI_ERR_UNKNOWN_CONN_ID);
	zassert_equal(create_cmd.count, 0U, "Created without a peer");
}

/* The driver does not send the cancel, and the Host tries again each second */
static void cancel_expect(void)
{
	k_sleep(K_MSEC(2 * MSEC_PER_SEC + 100));
	zassert_equal(cancel_cmd.count, 1U, "Cancelled %u times", cancel_cmd.count);

	conn_complete_send(BT_HCI_ERR_UNKNOWN_CONN_ID);
	creation_end_expect(BT_HCI_ERR_UNKNOWN_CONN_ID);
}

/* The time for a creation has passed */
static ZTEST(host_central, test_cancel_not_sent)
{
	cancel_cmd.send_failures = 2U;
	zassert_ok(create(1U));
	cancel_expect();
}

static ZTEST(host_central, test_disconnect_not_sent)
{
	cancel_cmd.send_failures = 2U;
	zassert_ok(create(UINT16_MAX));
	zassert_ok(bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN));
	cancel_expect();
}

/* An automatic creation goes on, and can be stopped again */
static ZTEST(host_central, test_auto_stop_not_sent)
{
	cancel_cmd.send_failures = 1U;
	zassert_ok(create_auto());
	zassert_equal(bt_conn_create_auto_stop(), -EIO);
	zassert_equal(create_auto(), -EALREADY);
	zassert_ok(bt_conn_create_auto_stop());
	zassert_equal(cancel_cmd.count, 1U, "Cancelled %u times", cancel_cmd.count);
}

/* It is not sent again if the controller refuses it */
static ZTEST(host_central, test_cancel_refused)
{
	cancel_cmd.status = BT_HCI_ERR_UNSPECIFIED;
	zassert_ok(create(50U));
	k_sleep(TEST_TIMEOUT);
	zassert_equal(cancel_cmd.count, 1U, "Cancelled %u times", cancel_cmd.count);
}

static void adv_report_send(void)
{
	struct le_adv_report {
		struct bt_hci_evt_le_meta_event meta;
		struct bt_hci_evt_le_advertising_report report;
		struct bt_hci_evt_le_advertising_info info;
		int8_t rssi;
	} __packed;
	struct le_adv_report *evt;
	struct net_buf *buf;

	evt = evt_create(&buf, BT_HCI_EVT_LE_META_EVENT, sizeof(*evt));
	evt->meta.subevent = BT_HCI_EVT_LE_ADVERTISING_REPORT;
	evt->report.num_reports = 1U;
	evt->info.evt_type = BT_HCI_ADV_IND;
	bt_addr_le_copy(&evt->info.addr, &peer);
	bt_hci_recv(hci_dev, buf);
}

/* A connection is refused while the Host looks for the peer of another one, and that goes on */
static ZTEST(host_central, test_second_creation)
{
	const bt_addr_le_t second_peer = {
		.type = BT_ADDR_LE_RANDOM,
		.a.val = {0x07U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
	};
	struct bt_conn *second = NULL;

	host_resolving_set();
	zassert_ok(create(0U));

	zassert_equal(bt_conn_le_create(&second_peer, BT_CONN_LE_CREATE_CONN,
					BT_LE_CONN_PARAM_DEFAULT, &second), -EALREADY);
	zassert_is_null(second);
	zassert_equal(create_auto(), -EINVAL);
	zassert_true(is_scanning, "The Host does not look for the peer any more");
	zassert_equal(create_cmd.count, 0U, "Created without a peer");

	adv_report_send();
	k_sleep(K_TICKS(1));
	conn_complete_send(BT_HCI_ERR_SUCCESS);
	zassert_ok(k_sem_take(&connected_sem, TEST_TIMEOUT), "Not connected");
	zassert_equal(connected_err, 0U, "Told error 0x%02x", connected_err);
}

static void connect(void)
{
	zassert_ok(create(0U));
	conn_complete_send(BT_HCI_ERR_SUCCESS);
	zassert_ok(k_sem_take(&connected_sem, TEST_TIMEOUT), "Not connected");
	zassert_equal(connected_err, 0U, "Told error 0x%02x", connected_err);
}

/* A connection that the controller fails to end stays up, and can be disconnected again */
static ZTEST(host_central, test_disconnect_fails)
{
	struct bt_conn_info info;

	connect();
	disconn_status = BT_HCI_ERR_UNSPECIFIED;
	zassert_ok(bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN));
	k_sleep(K_TICKS(1));
	zassert_ok(bt_conn_get_info(conn, &info));
	zassert_equal(info.state, BT_CONN_STATE_CONNECTED);

	disconn_status = BT_HCI_ERR_SUCCESS;
	zassert_ok(bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN));
	zassert_ok(k_sem_take(&disconnected_sem, TEST_TIMEOUT), "Not disconnected");
}

/* An ATT PDU from the peer */
static void att_recv(const uint8_t *pdu, uint16_t len)
{
	struct bt_l2cap_hdr *hdr;
	struct bt_hci_acl_hdr *acl;
	struct net_buf *buf;

	/* The Host has sent the request */
	k_sleep(K_TICKS(1));

	buf = bt_buf_get_rx(BT_BUF_ACL_IN, K_FOREVER);
	acl = net_buf_add(buf, sizeof(*acl));
	acl->handle = sys_cpu_to_le16(bt_acl_handle_pack(TEST_CONN_HANDLE, BT_ACL_START));
	acl->len = sys_cpu_to_le16(sizeof(*hdr) + len);
	hdr = net_buf_add(buf, sizeof(*hdr));
	hdr->len = sys_cpu_to_le16(len);
	hdr->cid = sys_cpu_to_le16(BT_L2CAP_CID_ATT);
	net_buf_add_mem(buf, pdu, len);
	bt_hci_recv(hci_dev, buf);
}

static K_SEM_DEFINE(req_done_sem, 0, 1);
static uint8_t req_err;

static void write_func(struct bt_conn *c, uint8_t err, struct bt_gatt_write_params *params)
{
	ARGS_UNUSED(c, params);

	req_err = err;
	k_sem_give(&req_done_sem);
}

static uint8_t value_write(const uint8_t *rsp, uint16_t rsp_len)
{
	static const uint8_t value = 0x5aU;
	static struct bt_gatt_write_params params;

	params = (struct bt_gatt_write_params){
		.func = write_func,
		.handle = 0x0010U,
		.data = &value,
		.length = sizeof(value),
	};
	zassert_ok(bt_gatt_write(conn, &params));
	att_recv(rsp, rsp_len);
	zassert_ok(k_sem_take(&req_done_sem, TEST_TIMEOUT), "The write has not ended");

	return req_err;
}

/* Only the opcode that belongs to a request ends it with success */
static ZTEST(host_central, test_unexpected_response)
{
	static const uint8_t write_rsp[] = {BT_ATT_OP_WRITE_RSP};
	static const uint8_t read_rsp[] = {BT_ATT_OP_READ_RSP, 0x5aU};
	static const uint8_t confirm[] = {BT_ATT_OP_CONFIRM};

	connect();
	zassert_equal(value_write(write_rsp, sizeof(write_rsp)), 0U);
	zassert_not_equal(value_write(read_rsp, sizeof(read_rsp)), 0U);
	zassert_ok(k_sem_take(&disconnected_sem, TEST_TIMEOUT), "Not disconnected");
	conn_put();

	connect();
	zassert_not_equal(value_write(confirm, sizeof(confirm)), 0U);
	zassert_ok(k_sem_take(&disconnected_sem, TEST_TIMEOUT), "Not disconnected");
}

static uint8_t read_func(struct bt_conn *c, uint8_t err, struct bt_gatt_read_params *params,
			 const void *data, uint16_t length)
{
	ARGS_UNUSED(c, params, length);

	if (data == NULL) {
		req_err = err;
		k_sem_give(&req_done_sem);
	}

	return BT_GATT_ITER_CONTINUE;
}

static uint8_t read_by_uuid(const uint8_t *rsp, uint16_t rsp_len)
{
	static const struct bt_uuid_16 uuid = BT_UUID_INIT_16(BT_UUID_GAP_DEVICE_NAME_VAL);
	static struct bt_gatt_read_params params;

	params = (struct bt_gatt_read_params){
		.func = read_func,
		.by_uuid.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE,
		.by_uuid.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE,
		.by_uuid.uuid = &uuid.uuid,
	};

	connect();
	zassert_ok(bt_gatt_read(conn, &params));
	att_recv(rsp, rsp_len);
	zassert_ok(k_sem_take(&req_done_sem, TEST_TIMEOUT), "The read has not ended");

	return req_err;
}

/* A handle in the response that is outside of the range of the request, here 0 */
static ZTEST(host_central, test_read_by_uuid_range)
{
	static const uint8_t rsp[] = {BT_ATT_OP_READ_TYPE_RSP, 0x03U, 0x00U, 0x00U, 0x5aU};

	zassert_equal(read_by_uuid(rsp, sizeof(rsp)), BT_ATT_ERR_UNLIKELY);
}

/* A response that has the length of the values, and no value */
static ZTEST(host_central, test_read_by_uuid_empty)
{
	static const uint8_t rsp[] = {BT_ATT_OP_READ_TYPE_RSP, 0x03U};

	zassert_equal(read_by_uuid(rsp, sizeof(rsp)), BT_ATT_ERR_INVALID_PDU);
}

/* A response that is shorter than the length of the value in it */
static ZTEST(host_central, test_read_by_uuid_partial)
{
	static const uint8_t rsp[] = {BT_ATT_OP_READ_TYPE_RSP, 0x08U, 0x01U, 0x00U, 0x5aU};

	zassert_equal(read_by_uuid(rsp, sizeof(rsp)), BT_ATT_ERR_INVALID_PDU);
}

#if defined(CONFIG_BT_EXT_ADV)
static K_SEM_DEFINE(scan_timeout_sem, 0, 1);

static void scan_timeout(void)
{
	k_sem_give(&scan_timeout_sem);
}

static void scan_timeout_send(void)
{
	struct bt_hci_evt_le_meta_event *evt;
	struct net_buf *buf;

	evt = evt_create(&buf, BT_HCI_EVT_LE_META_EVENT, sizeof(*evt));
	evt->subevent = BT_HCI_EVT_LE_SCAN_TIMEOUT;
	bt_hci_recv(hci_dev, buf);
}

/* The timeout of a scan that was stopped comes when the next one has started, which it does not
 * end. That has no timeout, or one that has not passed.
 */
static ZTEST(host_central, test_late_scan_timeout)
{
	static struct bt_le_scan_cb cb = {
		.timeout = scan_timeout,
	};
	static const uint16_t next_timeouts[] = {0U, 100U};
	struct bt_le_scan_param param = *BT_LE_SCAN_PASSIVE;

	zassert_ok(bt_le_scan_cb_register(&cb));

	ARRAY_FOR_EACH(next_timeouts, i) {
		param.timeout = 100U;
		zassert_ok(bt_le_scan_start(&param, NULL));
		k_sleep(K_MSEC(10 * param.timeout));
		zassert_ok(bt_le_scan_stop());
		param.timeout = next_timeouts[i];
		zassert_ok(bt_le_scan_start(&param, NULL));
		scan_timeout_send();
		zexpect_not_ok(k_sem_take(&scan_timeout_sem, K_MSEC(100)), "Told too early");
		zexpect_true(is_scanning, "The second scan has ended");
		if (param.timeout == 0U) {
			zassert_ok(bt_le_scan_stop());
		}
	}

	k_sleep(K_MSEC(10 * param.timeout));
	scan_timeout_send();
	zexpect_ok(k_sem_take(&scan_timeout_sem, TEST_TIMEOUT), "The application was not told");
	bt_le_scan_cb_unregister(&cb);
}
#endif /* CONFIG_BT_EXT_ADV */
