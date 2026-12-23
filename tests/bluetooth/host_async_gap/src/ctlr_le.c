/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "ctlr.h"
#include "ctlr_le.h"
#include "ops.h"

/* Enough for the bonds of a test. Without a resolving list, the Host resolves the addresses. */
#define RL_SIZE 3U

#define NAME_SIZE 16U

struct ctlr_state ctlr;
bool ctlr_has_public_addr = true;

static char log_str[512];
static char returned_str[sizeof(log_str)];

static char refuse_name[NAME_SIZE];
static uint8_t refuse_status;
static char hold_name[NAME_SIZE];
static char fail_name[NAME_SIZE];
static K_SEM_DEFINE(held_sem, 0, 1);

static bool has_scan_params;
/* The own address types in the parameters */
static uint8_t scan_own_type;
static uint8_t adv_own_type[CTLR_SETS];

/* See ctlr_param() */
static struct {
	const char *name;
	uint8_t val[UINT8_MAX];
	bool is_set;
} params[] = {
	{.name = "S1"},
	{.name = "SP"},
	{.name = "I"},
	{.name = "AP"},
	{.name = "A1"},
};

static void param_record(const char *name, const uint8_t *val, uint8_t len)
{
	const size_t name_len = strcspn(name, ":");

	ARRAY_FOR_EACH_PTR(params, p) {
		if (strlen(p->name) == name_len && strncmp(name, p->name, name_len) == 0) {
			(void)memcpy(p->val, val, len);
			p->is_set = true;
		}
	}
}

const void *ctlr_param(const char *name)
{
	ARRAY_FOR_EACH_PTR(params, p) {
		if (strcmp(name, p->name) == 0) {
			return p->is_set ? p->val : NULL;
		}
	}

	return NULL;
}

static void log_add(const char *name)
{
	const size_t len = strlen(log_str);

	(void)snprintf(&log_str[len], sizeof(log_str) - len, "%s%s", (len > 0U) ? " " : "", name);
}

const char *ctlr_log(void)
{
	(void)strcpy(returned_str, log_str);
	log_str[0] = '\0';

	return returned_str;
}

static void name_set(char *dst, const char *name)
{
	zassert_true(strlen(name) < NAME_SIZE, "Too long: %s", name);
	(void)strcpy(dst, name);
}

void ctlr_refuse(const char *name, uint8_t status)
{
	name_set(refuse_name, name);
	refuse_status = status;
}

bool ctlr_has_refused(void)
{
	return refuse_name[0] == '\0';
}

void ctlr_send_fail(const char *name)
{
	name_set(fail_name, name);
}

void ctlr_hold(const char *name)
{
	k_sem_reset(&held_sem);
	name_set(hold_name, name);
}

void ctlr_held_wait(void)
{
	zassert_ok(k_sem_take(&held_sem, K_SECONDS(1)), "%s was not sent, but: %s", hold_name,
		   log_str);
}

/* The name of a command, empty for one that is not written down */
static void cmd_name(uint16_t opcode, const uint8_t *param, char name[NAME_SIZE])
{
	/* The handle of the advertising set that the command is for */
	int set = -1;
	const char *base;

	switch (opcode) {
	case BT_HCI_OP_LE_SET_SCAN_ENABLE:
	case BT_HCI_OP_LE_SET_EXT_SCAN_ENABLE:
		base = (param[0] != 0U) ? "S1" : "S0";
		break;
	case BT_HCI_OP_LE_SET_SCAN_PARAM:
	case BT_HCI_OP_LE_SET_EXT_SCAN_PARAM:
		base = "SP";
		break;
	case BT_HCI_OP_LE_SET_ADV_ENABLE:
		base = (param[0] != 0U) ? "A1" : "A0";
		break;
	case BT_HCI_OP_LE_SET_EXT_ADV_ENABLE:
		base = (param[0] != 0U) ? "A1" : "A0";
		set = param[2];
		break;
	case BT_HCI_OP_LE_SET_ADV_PARAM:
		base = "AP";
		break;
	case BT_HCI_OP_LE_SET_EXT_ADV_PARAM:
		base = "AP";
		set = param[0];
		break;
	case BT_HCI_OP_LE_SET_ADV_DATA:
		base = "AD";
		break;
	case BT_HCI_OP_LE_SET_EXT_ADV_DATA:
		base = "AD";
		set = param[0];
		break;
	case BT_HCI_OP_LE_SET_SCAN_RSP_DATA:
		base = "AS";
		break;
	case BT_HCI_OP_LE_SET_EXT_SCAN_RSP_DATA:
		base = "AS";
		set = param[0];
		break;
	case BT_HCI_OP_LE_REMOVE_ADV_SET:
		base = "AX";
		set = param[0];
		break;
	case BT_HCI_OP_LE_SET_RANDOM_ADDRESS:
		base = "R";
		break;
	case BT_HCI_OP_LE_SET_ADV_SET_RANDOM_ADDR:
		base = "R";
		set = param[0];
		break;
	case BT_HCI_OP_LE_ADD_DEV_TO_RL:
		base = "L+";
		break;
	case BT_HCI_OP_LE_CREATE_CONN:
	case BT_HCI_OP_LE_EXT_CREATE_CONN:
		base = "I";
		break;
	case BT_HCI_OP_LE_CREATE_CONN_CANCEL:
		base = "IC";
		break;
	case BT_HCI_OP_DISCONNECT:
		base = "D";
		break;
	default:
		base = "";
		break;
	}

	if (set >= 0) {
		(void)snprintf(name, NAME_SIZE, "%s:%d", base, set);
	} else {
		(void)snprintf(name, NAME_SIZE, "%s", base);
	}
}

/* Whether a role can be enabled with this own address type: a random address has to be set */
static bool own_addr_is_set(uint8_t own_type, const bt_addr_t *random_addr)
{
	return (own_type != BT_HCI_OWN_ADDR_RANDOM && own_type != BT_HCI_OWN_ADDR_RPA_OR_RANDOM) ||
	       !bt_addr_eq(random_addr, BT_ADDR_ANY);
}

/* The Controller has the data of a set, with this fragment */
static void data_set(uint8_t *dst, uint16_t *dst_len, const uint8_t *data, uint8_t len, uint8_t op)
{
	if (op == BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA || op == BT_HCI_LE_EXT_ADV_OP_FIRST_FRAG) {
		*dst_len = 0U;
	}

	if (*dst_len + len <= BT_GAP_ADV_MAX_EXT_ADV_DATA_LEN) {
		(void)memcpy(&dst[*dst_len], data, len);
		*dst_len += len;
	}
}

static uint8_t scan_apply(uint16_t opcode, const uint8_t *param)
{
	switch (opcode) {
	case BT_HCI_OP_LE_SET_SCAN_ENABLE:
	case BT_HCI_OP_LE_SET_EXT_SCAN_ENABLE:
		/* The first parameter of both */
		if (param[0] != 0U && !has_scan_params) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		if (param[0] != 0U && !own_addr_is_set(scan_own_type, &ctlr.random_addr)) {
			return BT_HCI_ERR_INVALID_PARAM;
		}

		ctlr.scanning = (param[0] != 0U);
		return BT_HCI_ERR_SUCCESS;
	default:
		/* The parameters */
		if (ctlr.scanning) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		scan_own_type =
			(opcode == BT_HCI_OP_LE_SET_SCAN_PARAM)
				? ((const struct bt_hci_cp_le_set_scan_param *)param)->addr_type
				: ((const struct bt_hci_cp_le_set_ext_scan_param *)param)
					  ->own_addr_type;
		has_scan_params = true;
		return BT_HCI_ERR_SUCCESS;
	}
}

static uint8_t adv_apply(uint16_t opcode, const uint8_t *param)
{
	switch (opcode) {
	case BT_HCI_OP_LE_SET_ADV_PARAM:
		if (ctlr.adv[0].enabled) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		ctlr.adv[0].exists = true;
		adv_own_type[0] = ((const struct bt_hci_cp_le_set_adv_param *)param)->own_addr_type;
		return BT_HCI_ERR_SUCCESS;
	case BT_HCI_OP_LE_SET_ADV_DATA:
		data_set(ctlr.adv[0].ad.val, &ctlr.adv[0].ad.len, &param[1], param[0],
			 BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA);
		return BT_HCI_ERR_SUCCESS;
	case BT_HCI_OP_LE_SET_SCAN_RSP_DATA:
		data_set(ctlr.adv[0].sd.val, &ctlr.adv[0].sd.len, &param[1], param[0],
			 BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA);
		return BT_HCI_ERR_SUCCESS;
	default:
		/* The parameter of the enable */
		if (!ctlr.adv[0].exists) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		if (param[0] != 0U && !own_addr_is_set(adv_own_type[0], &ctlr.random_addr)) {
			return BT_HCI_ERR_INVALID_PARAM;
		}

		ctlr.adv[0].enabled = (param[0] != 0U);
		return BT_HCI_ERR_SUCCESS;
	}
}

/* The commands of an advertising set, whose handle is the first parameter but for the enable */
static uint8_t set_apply(uint16_t opcode, const uint8_t *param)
{
	const struct bt_hci_cp_le_set_ext_adv_enable *enable = (const void *)param;

	switch (opcode) {
	case BT_HCI_OP_LE_SET_EXT_ADV_PARAM:
		if (ctlr.adv[param[0]].enabled) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		ctlr.adv[param[0]].exists = true;
		adv_own_type[param[0]] =
			((const struct bt_hci_cp_le_set_ext_adv_param *)param)->own_addr_type;
		return BT_HCI_ERR_SUCCESS;
	case BT_HCI_OP_LE_SET_EXT_ADV_DATA:
	case BT_HCI_OP_LE_SET_EXT_SCAN_RSP_DATA:
	{
		const struct bt_hci_cp_le_set_ext_adv_data *cp = (const void *)param;

		if (ctlr.adv[cp->handle].enabled &&
		    cp->op != BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		if (opcode == BT_HCI_OP_LE_SET_EXT_ADV_DATA) {
			data_set(ctlr.adv[cp->handle].ad.val, &ctlr.adv[cp->handle].ad.len,
				 cp->data, cp->len, cp->op);
		} else {
			data_set(ctlr.adv[cp->handle].sd.val, &ctlr.adv[cp->handle].sd.len,
				 cp->data, cp->len, cp->op);
		}

		return BT_HCI_ERR_SUCCESS;
	}
	case BT_HCI_OP_LE_SET_ADV_SET_RANDOM_ADDR:
		if (!ctlr.adv[param[0]].exists) {
			return BT_HCI_ERR_UNKNOWN_ADV_IDENTIFIER;
		}

		if (ctlr.adv[param[0]].enabled) {
			/* Allowed for a set that is not connectable, but the address would then
			 * change before the data does
			 */
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		bt_addr_copy(&ctlr.adv[param[0]].addr, (const bt_addr_t *)&param[1]);
		return BT_HCI_ERR_SUCCESS;
	case BT_HCI_OP_LE_REMOVE_ADV_SET:
		if (ctlr.adv[param[0]].enabled) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		(void)memset(&ctlr.adv[param[0]], 0, sizeof(ctlr.adv[0]));
		return BT_HCI_ERR_SUCCESS;
	default: {
		const uint8_t set = enable->s[0].handle;

		if (!ctlr.adv[set].exists) {
			return BT_HCI_ERR_UNKNOWN_ADV_IDENTIFIER;
		}

		if (enable->enable != 0U &&
		    !own_addr_is_set(adv_own_type[set], &ctlr.adv[set].addr)) {
			return BT_HCI_ERR_INVALID_PARAM;
		}

		ctlr.adv[set].enabled = (enable->enable != 0U);
		ctlr.adv[set].duration = sys_le16_to_cpu(enable->s[0].duration);
		ctlr.adv[set].max_events = enable->s[0].max_ext_adv_evts;
		return BT_HCI_ERR_SUCCESS;
	}
	}
}

static uint8_t init_apply(uint16_t opcode, const uint8_t *param)
{
	const bt_addr_le_t *peer;
	uint8_t own_type;

	if (opcode == BT_HCI_OP_LE_CREATE_CONN_CANCEL) {
		if (!ctlr.initiating) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		/* The event follows, see ctlr_initiator_end() */
		ctlr.initiating = false;
		return BT_HCI_ERR_SUCCESS;
	}

	if (opcode == BT_HCI_OP_LE_CREATE_CONN) {
		const struct bt_hci_cp_le_create_conn *cp = (const void *)param;

		own_type = cp->own_addr_type;
		peer = &cp->peer_addr;
	} else {
		const struct bt_hci_cp_le_ext_create_conn *cp = (const void *)param;

		own_type = cp->own_addr_type;
		peer = &cp->peer_addr;
	}

	if (ctlr.initiating) {
		return BT_HCI_ERR_CMD_DISALLOWED;
	}

	if (!own_addr_is_set(own_type, &ctlr.random_addr) || peer->type > BT_ADDR_LE_RANDOM) {
		return BT_HCI_ERR_INVALID_PARAM;
	}

	ctlr.initiating = true;

	return BT_HCI_ERR_SUCCESS;
}

/* Does what a command says, or tells why the Controller does not */
static uint8_t cmd_apply(uint16_t opcode, const uint8_t *param)
{
	switch (opcode) {
	case BT_HCI_OP_RESET:
		(void)memset(&ctlr, 0, sizeof(ctlr));
		has_scan_params = false;
		return BT_HCI_ERR_SUCCESS;
	case BT_HCI_OP_LE_SET_SCAN_ENABLE:
	case BT_HCI_OP_LE_SET_EXT_SCAN_ENABLE:
	case BT_HCI_OP_LE_SET_SCAN_PARAM:
	case BT_HCI_OP_LE_SET_EXT_SCAN_PARAM:
		return scan_apply(opcode, param);
	case BT_HCI_OP_LE_SET_ADV_PARAM:
	case BT_HCI_OP_LE_SET_ADV_DATA:
	case BT_HCI_OP_LE_SET_SCAN_RSP_DATA:
	case BT_HCI_OP_LE_SET_ADV_ENABLE:
		return adv_apply(opcode, param);
	case BT_HCI_OP_LE_SET_EXT_ADV_PARAM:
	case BT_HCI_OP_LE_SET_EXT_ADV_DATA:
	case BT_HCI_OP_LE_SET_EXT_SCAN_RSP_DATA:
	case BT_HCI_OP_LE_SET_ADV_SET_RANDOM_ADDR:
	case BT_HCI_OP_LE_REMOVE_ADV_SET:
	case BT_HCI_OP_LE_SET_EXT_ADV_ENABLE:
		return set_apply(opcode, param);
	case BT_HCI_OP_LE_SET_RANDOM_ADDRESS:
		if (ctlr.scanning || ctlr.initiating ||
		    (!IS_ENABLED(CONFIG_BT_EXT_ADV) && ctlr.adv[0].enabled)) {
			return BT_HCI_ERR_CMD_DISALLOWED;
		}

		bt_addr_copy(&ctlr.random_addr, (const bt_addr_t *)param);
		return BT_HCI_ERR_SUCCESS;
	case BT_HCI_OP_LE_CREATE_CONN:
	case BT_HCI_OP_LE_EXT_CREATE_CONN:
	case BT_HCI_OP_LE_CREATE_CONN_CANCEL:
		return init_apply(opcode, param);
	default:
		return BT_HCI_ERR_SUCCESS;
	}
}

/* What the Controller tells of itself, on top of what ctlr.c does */
static void rp_fill(uint16_t opcode, uint8_t *rp)
{
	switch (opcode) {
	case BT_HCI_OP_LE_READ_LOCAL_FEATURES: {
		uint8_t *features = ((struct bt_hci_rp_le_read_local_features *)rp)->features;

		features[BT_LE_FEAT_BIT_ENC / 8U] |= BIT(BT_LE_FEAT_BIT_ENC % 8U);
		features[BT_LE_FEAT_BIT_PRIVACY / 8U] |= BIT(BT_LE_FEAT_BIT_PRIVACY % 8U);
		if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
			features[BT_LE_FEAT_BIT_EXT_ADV / 8U] |= BIT(BT_LE_FEAT_BIT_EXT_ADV % 8U);
			features[BT_LE_FEAT_BIT_DECISION_ADV_FILTER / 8U] |=
				BIT(BT_LE_FEAT_BIT_DECISION_ADV_FILTER % 8U);
		}
		break;
	}
	case BT_HCI_OP_READ_BD_ADDR:
		if (!ctlr_has_public_addr) {
			(void)memset(&((struct bt_hci_rp_read_bd_addr *)rp)->bdaddr, 0,
				     sizeof(bt_addr_t));
		}
		break;
	case BT_HCI_OP_LE_RAND: {
		static uint8_t next;

		ctlr.rand_count++;
		ARRAY_FOR_EACH(((struct bt_hci_rp_le_rand *)rp)->rand, i) {
			next = (uint8_t)(next * 5U + 0x3bU);
			((struct bt_hci_rp_le_rand *)rp)->rand[i] = next;
		}
		break;
	}
	case BT_HCI_OP_LE_READ_RL_SIZE:
		((struct bt_hci_rp_le_read_rl_size *)rp)->rl_size = RL_SIZE;
		break;
	case BT_HCI_OP_LE_READ_MAX_ADV_DATA_LEN:
		((struct bt_hci_rp_le_read_max_adv_data_len *)rp)->max_adv_data_len =
			sys_cpu_to_le16(BT_GAP_ADV_MAX_EXT_ADV_DATA_LEN);
		break;
	default:
		break;
	}
}

static int cmd_recv(uint16_t opcode, const uint8_t *param, uint8_t len, struct ctlr_rsp *rsp)
{
	char name[NAME_SIZE];

	rp_fill(opcode, rsp->rp);
	cmd_name(opcode, param, name);
	if (name[0] == '\0') {
		rsp->status = cmd_apply(opcode, param);
		return 0;
	}

	log_add(name);
	param_record(name, param, len);

	if (strcmp(name, fail_name) == 0) {
		fail_name[0] = '\0';
		return -EIO;
	}

	if (strcmp(name, refuse_name) == 0) {
		refuse_name[0] = '\0';
		rsp->status = refuse_status;
	} else {
		rsp->status = cmd_apply(opcode, param);
		ctlr.disallowed += (rsp->status != BT_HCI_ERR_SUCCESS) ? 1U : 0U;
	}

	if (strcmp(name, hold_name) == 0) {
		hold_name[0] = '\0';
		rsp->is_held = true;
		k_sem_give(&held_sem);
	}

	return 0;
}

void ctlr_le_reset(void)
{
	ctlr_on_cmd = cmd_recv;
	log_str[0] = '\0';
	refuse_name[0] = '\0';
	hold_name[0] = '\0';
	fail_name[0] = '\0';
	k_sem_reset(&held_sem);
	ctlr.disallowed = 0U;
	ARRAY_FOR_EACH_PTR(params, p) {
		p->is_set = false;
		(void)memset(p->val, 0, sizeof(p->val));
	}
}

void ctlr_report_legacy(const bt_addr_le_t *addr)
{
	struct legacy_report {
		struct bt_hci_evt_le_advertising_report hdr;
		struct bt_hci_evt_le_advertising_info info;
		int8_t rssi;
	} __packed;
	struct legacy_report *report;
	struct net_buf *evt;

	report = ctlr_meta_create(&evt, BT_HCI_EVT_LE_ADVERTISING_REPORT, sizeof(*report));
	report->hdr.num_reports = 1U;
	report->info.evt_type = BT_HCI_ADV_IND;
	bt_addr_le_copy(&report->info.addr, addr);
	ctlr_evt_send(evt);
}

void ctlr_scan_timeout(void)
{
	struct net_buf *evt;

	ctlr.scanning = false;
	(void)ctlr_meta_create(&evt, BT_HCI_EVT_LE_SCAN_TIMEOUT, 0U);
	ctlr_evt_send(evt);
}

void ctlr_initiator_end(uint8_t status)
{
	ctlr.initiating = false;
	ctlr_le_conn_complete(CTLR_HANDLE(0), BT_HCI_ROLE_CENTRAL, status, &test_peer);
}

void ctlr_disconnect(void)
{
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

void ctlr_adv_timeout(uint8_t handle)
{
	struct bt_hci_evt_le_adv_set_terminated *terminated;
	struct net_buf *evt;

	ctlr.adv[handle].enabled = false;
	terminated = ctlr_meta_create(&evt, BT_HCI_EVT_LE_ADV_SET_TERMINATED, sizeof(*terminated));
	terminated->status = BT_HCI_ERR_ADV_TIMEOUT;
	terminated->adv_handle = handle;
	ctlr_evt_send(evt);
}

void ctlr_connect(void)
{
	ctlr.adv[0].enabled = false;
	ctlr_le_conn_complete(CTLR_HANDLE(0), BT_HCI_ROLE_PERIPHERAL, BT_HCI_ERR_SUCCESS,
			      &test_peer);
}
