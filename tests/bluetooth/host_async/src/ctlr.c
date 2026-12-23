/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/autoconf.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "ctlr.h"
#include "host/conn_internal.h"
#include "host/l2cap_internal.h"

#define DT_DRV_COMPAT zephyr_bt_hci_test

/* LMP features, page 0 byte 4: BR/EDR Not Supported and LE Supported (Controller) */
#define LMP_FEAT_4_NO_BREDR BIT(5)
#define LMP_FEAT_4_LE       BIT(6)

/* The largest return parameters that the Host reads */
#define RP_SIZE sizeof(struct bt_hci_rp_read_supported_commands)

/* The packets that the Controller takes at a time */
#define ACL_MAX_NUM 4U

/* bt_hci_recv() runs the handlers of the Host's priority events on this stack */
#define RX_STACK_SIZE 2048U

/* The supervision timeout of a connection, which no test lets pass */
#define SUPV_TIMEOUT_MS 4000U

static const struct device *const dev = DEVICE_DT_GET(DT_DRV_INST(0));

static K_FIFO_DEFINE(rx_fifo);

static atomic_t unreported[CTLR_HANDLE_COUNT];
static atomic_t error_cnt;
static bool is_completed_held;
static bool is_disconn_held;
static bool is_silent;

/* The connection that the last HCI Disconnect command was for */
static uint16_t disconnect_handle;

static K_SEM_DEFINE(send_sem, 0, 1);
static atomic_t is_send_to_block;
static atomic_t is_send_blocked;

struct ctlr_cmd_script ctlr_script;

ctlr_cmd_fn ctlr_on_cmd;
ctlr_acl_fn ctlr_on_acl;
static struct net_buf *held_rsp;

void *ctlr_evt_create(struct net_buf **buf, uint8_t evt, uint8_t len)
{
	struct bt_hci_evt_hdr *hdr;

	*buf = bt_buf_get_evt(evt, false, K_FOREVER);
	hdr = net_buf_add(*buf, sizeof(*hdr));
	hdr->evt = evt;
	hdr->len = len;

	return memset(net_buf_add(*buf, len), 0, len);
}

void *ctlr_meta_create(struct net_buf **buf, uint8_t subevent, uint8_t len)
{
	struct bt_hci_evt_le_meta_event *meta;

	meta = ctlr_evt_create(buf, BT_HCI_EVT_LE_META_EVENT, sizeof(*meta) + len);
	meta->subevent = subevent;

	return &meta[1];
}

void ctlr_evt_send(struct net_buf *evt)
{
	k_fifo_put(&rx_fifo, evt);
}

/* Returns the return parameters. The first one is the status. */
static uint8_t *cmd_complete(struct net_buf **buf, uint16_t opcode)
{
	struct bt_hci_evt_cmd_complete *cc;

	cc = ctlr_evt_create(buf, BT_HCI_EVT_CMD_COMPLETE, sizeof(*cc) + RP_SIZE);
	cc->ncmd = 1U;
	cc->opcode = sys_cpu_to_le16(opcode);

	return (uint8_t *)&cc[1];
}

static struct net_buf *cmd_status(uint16_t opcode, uint8_t status)
{
	struct bt_hci_evt_cmd_status *cs;
	struct net_buf *evt;

	cs = ctlr_evt_create(&evt, BT_HCI_EVT_CMD_STATUS, sizeof(*cs));
	cs->status = status;
	cs->ncmd = 1U;
	cs->opcode = sys_cpu_to_le16(opcode);

	return evt;
}

static void disconnect_respond(uint8_t status)
{
	ctlr_evt_send(cmd_status(BT_HCI_OP_DISCONNECT, status));

	if (status == BT_HCI_ERR_SUCCESS && !is_disconn_held) {
		ctlr_disconn_complete(disconnect_handle, BT_HCI_ERR_LOCALHOST_TERM_CONN);
	}
}

void ctlr_script_respond(void)
{
	struct net_buf *evt;

	if (ctlr_script.opcode == BT_HCI_OP_DISCONNECT) {
		disconnect_respond(ctlr_script.status);
		return;
	}

	*cmd_complete(&evt, ctlr_script.opcode) = ctlr_script.status;
	ctlr_evt_send(evt);
}

/* What the Host asks the Controller for */
static void rp_fill(uint16_t opcode, uint8_t *rp)
{
	/* Any public address */
	static const bt_addr_t addr = { .val = { 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6 } };

	switch (opcode) {
	case BT_HCI_OP_READ_LOCAL_FEATURES:
		((struct bt_hci_rp_read_local_features *)rp)->features[4] =
			LMP_FEAT_4_NO_BREDR | LMP_FEAT_4_LE;
		break;
	case BT_HCI_OP_READ_SUPPORTED_COMMANDS:
		(void)memset(((struct bt_hci_rp_read_supported_commands *)rp)->commands, 0xff,
			     sizeof(((struct bt_hci_rp_read_supported_commands *)rp)->commands));
		break;
	case BT_HCI_OP_READ_BD_ADDR:
		bt_addr_copy(&((struct bt_hci_rp_read_bd_addr *)rp)->bdaddr, &addr);
		break;
	case BT_HCI_OP_LE_READ_BUFFER_SIZE: {
		struct bt_hci_rp_le_read_buffer_size *size = (void *)rp;

		size->le_max_len = sys_cpu_to_le16(CTLR_ACL_MAX_LEN);
		size->le_max_num = ACL_MAX_NUM;
		break;
	}
	case BT_HCI_OP_LE_READ_SUPP_STATES:
		(void)memset(((struct bt_hci_rp_le_read_supp_states *)rp)->le_states, 0xff,
			     sizeof(((struct bt_hci_rp_le_read_supp_states *)rp)->le_states));
		break;
	default:
		break;
	}
}

/* The model of a suite says what becomes of the command */
static int cmd_model(uint16_t opcode, const struct net_buf *cmd)
{
	struct net_buf *evt;
	struct ctlr_rsp rsp = {
		.rp = cmd_complete(&evt, opcode),
	};
	int err;

	rp_fill(opcode, rsp.rp);
	err = ctlr_on_cmd(opcode, cmd->data, (uint8_t)cmd->len, &rsp);
	rsp.rp[0] = rsp.status;

	if (err == 0 && (opcode == BT_HCI_OP_DISCONNECT || opcode == BT_HCI_OP_LE_CREATE_CONN ||
			 opcode == BT_HCI_OP_LE_EXT_CREATE_CONN)) {
		net_buf_unref(evt);
		evt = cmd_status(opcode, rsp.status);
	}

	if (err != 0) {
		net_buf_unref(evt);
	} else if (rsp.is_held) {
		held_rsp = evt;
	} else {
		ctlr_evt_send(evt);
	}

	return err;
}

void ctlr_release(void)
{
	if (held_rsp != NULL) {
		ctlr_evt_send(net_buf_take(&held_rsp));
	}
}

/* Returns an error if the driver does not send the command */
static int cmd_handle(struct net_buf *cmd)
{
	struct bt_hci_cmd_hdr *hdr = net_buf_pull_mem(cmd, sizeof(*hdr));
	uint16_t opcode = sys_le16_to_cpu(hdr->opcode);
	struct net_buf *evt;

	if (opcode == ctlr_script.opcode && ctlr_script.send_err != 0) {
		return ctlr_script.send_err;
	}

	if (opcode == BT_HCI_OP_DISCONNECT) {
		const struct bt_hci_cp_disconnect *cp = (const void *)cmd->data;

		disconnect_handle = sys_le16_to_cpu(cp->handle);
	}

	if (is_silent) {
		return 0;
	}

	if (opcode == ctlr_script.opcode) {
		(void)atomic_inc(&ctlr_script.count);
		if (!ctlr_script.is_held) {
			ctlr_script_respond();
		}

		return 0;
	}

	if (opcode == BT_HCI_OP_HOST_NUM_COMPLETED_PACKETS) {
		/* Has no response */
		return 0;
	}

	if (ctlr_on_cmd != NULL) {
		return cmd_model(opcode, cmd);
	}

	if (opcode == BT_HCI_OP_DISCONNECT) {
		disconnect_respond(BT_HCI_ERR_SUCCESS);
		return 0;
	}

	rp_fill(opcode, cmd_complete(&evt, opcode));
	ctlr_evt_send(evt);

	return 0;
}

static void completed_report(void)
{
	ARRAY_FOR_EACH(unreported, idx) {
		struct bt_hci_evt_num_completed_packets *ev;
		atomic_val_t count = atomic_clear(&unreported[idx]);
		struct net_buf *evt;

		if (count == 0) {
			continue;
		}

		ev = ctlr_evt_create(&evt, BT_HCI_EVT_NUM_COMPLETED_PACKETS,
				sizeof(*ev) + sizeof(ev->h[0]));
		ev->num_handles = 1U;
		ev->h[0].handle = sys_cpu_to_le16(CTLR_HANDLE(idx));
		ev->h[0].count = sys_cpu_to_le16((uint16_t)count);

		ctlr_evt_send(evt);
	}
}

static void acl_handle(struct net_buf *acl)
{
	struct bt_hci_acl_hdr *hdr = net_buf_pull_mem(acl, sizeof(*hdr));
	uint16_t handle = sys_le16_to_cpu(hdr->handle);
	uint8_t flags = bt_acl_flags(handle);

	handle = bt_acl_handle(handle);
	if (handle == 0U || handle > CTLR_HANDLE_COUNT) {
		(void)atomic_inc(&error_cnt);
		return;
	}

	if (atomic_get(&is_send_to_block) != 0) {
		atomic_set(&is_send_blocked, 1);
		(void)k_sem_take(&send_sem, K_FOREVER);
		atomic_set(&is_send_blocked, 0);
	}

	(void)atomic_inc(&unreported[handle - 1U]);
	if (ctlr_on_acl != NULL) {
		ctlr_on_acl(handle, bt_acl_flags_pb(flags) != BT_ACL_CONT, acl->data, acl->len);
	}

	if (!is_completed_held) {
		completed_report();
	}
}

static int driver_open(const struct device *hci)
{
	ARG_UNUSED(hci);

	return 0;
}

static int driver_close(const struct device *hci)
{
	ARG_UNUSED(hci);

	/* Nothing of an earlier session reaches the next one */
	net_buf_fifo_purge(&rx_fifo);
	net_buf_drop(&held_rsp);

	return 0;
}

static int driver_send(const struct device *hci, struct net_buf *buf)
{
	uint8_t type = net_buf_pull_u8(buf);

	ARG_UNUSED(hci);

	if (type == BT_HCI_H4_CMD) {
		int err = cmd_handle(buf);

		if (err != 0) {
			/* The buffer stays with the caller */
			return err;
		}
	} else if (type == BT_HCI_H4_ACL) {
		acl_handle(buf);
	} else {
		(void)atomic_inc(&error_cnt);
	}

	net_buf_unref(buf);

	return 0;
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

static void rx_thread(void *p1, void *p2, void *p3)
{
	ARGS_UNUSED(p1, p2, p3);

	while (true) {
		struct net_buf *buf = k_fifo_get(&rx_fifo, K_FOREVER);

		if (bt_hci_recv_err(dev, buf) != 0) {
			(void)atomic_inc(&error_cnt);
			net_buf_unref(buf);
		}
	}
}

K_THREAD_DEFINE(ctlr_rx, RX_STACK_SIZE, rx_thread, NULL, NULL, NULL,
		K_PRIO_COOP(CONFIG_BT_DRIVER_RX_HIGH_PRIO), 0, 0);

void ctlr_le_conn_complete(uint16_t handle, uint8_t role, uint8_t status, const bt_addr_le_t *peer)
{
	struct bt_hci_evt_le_conn_complete *ev;
	struct net_buf *evt;

	ev = ctlr_meta_create(&evt, BT_HCI_EVT_LE_CONN_COMPLETE, sizeof(*ev));
	ev->status = status;
	ev->handle = sys_cpu_to_le16(handle);
	ev->role = role;
	bt_addr_le_copy(&ev->peer_addr, peer);
	ev->interval = sys_cpu_to_le16(BT_GAP_INIT_CONN_INT_MIN);
	ev->supv_timeout = sys_cpu_to_le16(BT_GAP_MS_TO_CONN_TIMEOUT(SUPV_TIMEOUT_MS));

	ctlr_evt_send(evt);
}

static void disconn_evt_send(uint16_t handle, uint8_t status, uint8_t reason)
{
	struct bt_hci_evt_disconn_complete *ev;
	struct net_buf *evt;

	ev = ctlr_evt_create(&evt, BT_HCI_EVT_DISCONN_COMPLETE, sizeof(*ev));
	ev->status = status;
	ev->handle = sys_cpu_to_le16(handle);
	ev->reason = reason;

	ctlr_evt_send(evt);
}

void ctlr_disconn_complete(uint16_t handle, uint8_t reason)
{
	/* The packets of a connection that has gone are not reported any more */
	(void)atomic_clear(&unreported[handle - 1U]);
	disconn_evt_send(handle, BT_HCI_ERR_SUCCESS, reason);
}

void ctlr_disconn_failed(uint16_t handle, uint8_t status)
{
	disconn_evt_send(handle, status, 0U);
}

void ctlr_l2cap_rx(uint16_t handle, uint16_t cid, const void *pdu, size_t len)
{
	struct net_buf *buf = bt_buf_get_rx(BT_BUF_ACL_IN, K_FOREVER);
	struct bt_hci_acl_hdr *acl = net_buf_add(buf, sizeof(*acl));
	struct bt_l2cap_hdr *hdr = net_buf_add(buf, sizeof(*hdr));

	acl->handle = sys_cpu_to_le16(bt_acl_handle_pack(handle, BT_ACL_START));
	acl->len = sys_cpu_to_le16((uint16_t)(sizeof(*hdr) + len));
	hdr->len = sys_cpu_to_le16((uint16_t)len);
	hdr->cid = sys_cpu_to_le16(cid);
	(void)net_buf_add_mem(buf, pdu, len);

	k_fifo_put(&rx_fifo, buf);
}

void ctlr_hold_completed(bool is_held)
{
	is_completed_held = is_held;
	if (!is_held) {
		completed_report();
	}
}

void ctlr_hold_disconn(bool is_held)
{
	is_disconn_held = is_held;
}

void ctlr_set_silent(bool silent)
{
	is_silent = silent;
}

void ctlr_block_send(bool is_blocked)
{
	atomic_set(&is_send_to_block, is_blocked ? 1 : 0);

	if (is_blocked) {
		k_sem_reset(&send_sem);
	} else if (atomic_get(&is_send_blocked) != 0) {
		k_sem_give(&send_sem);
	} else {
		/* Nothing is being sent */
	}
}

bool ctlr_is_send_blocked(void)
{
	return atomic_get(&is_send_blocked) != 0;
}

void ctlr_reset(void)
{
	ARRAY_FOR_EACH(unreported, idx) {
		(void)atomic_clear(&unreported[idx]);
	}

	ctlr_block_send(false);
	ctlr_script = (struct ctlr_cmd_script){ 0 };
	is_completed_held = false;
	is_disconn_held = false;
	is_silent = false;
}

uint32_t ctlr_error_cnt(void)
{
	return (uint32_t)atomic_get(&error_cnt);
}
