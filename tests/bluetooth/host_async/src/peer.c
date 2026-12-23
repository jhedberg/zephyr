/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/att.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "ctlr.h"
#include "host/att_internal.h"
#include "host/conn_internal.h"
#include "host/l2cap_internal.h"
#include "peer.h"

#define VAL_LEN_DEFAULT 4U
#define MTU_DEFAULT     23U
/* The largest L2CAP PDU of the tests, and its header */
#define RX_MAX          (CTLR_ACL_MAX_LEN * 2U)

struct peer_state peer;

/* The PDU that is being received, and the request that waits for peer_respond(), per connection */
static struct {
	uint8_t rx[RX_MAX];
	size_t rx_len;
	uint8_t req[CTLR_ACL_MAX_LEN];
	size_t req_len;
	uint8_t prep[PEER_VAL_MAX];
	size_t prep_end;
} links[CTLR_HANDLE_COUNT];

NET_BUF_SIMPLE_DEFINE_STATIC(rsp, CTLR_ACL_MAX_LEN);

static void rsp_error(const uint8_t *req, uint16_t handle, uint8_t err)
{
	net_buf_simple_reset(&rsp);
	(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_ERROR_RSP);
	(void)net_buf_simple_add_u8(&rsp, req[0]);
	net_buf_simple_add_le16(&rsp, handle);
	(void)net_buf_simple_add_u8(&rsp, err);
}

/* Services with the UUID of the request, or all of them if that is 0 */
static bool rsp_services(uint16_t start, uint16_t uuid, bool has_uuids)
{
	static const struct {
		uint16_t start;
		uint16_t end;
		uint16_t uuid;
	} svcs[] = {
		{PEER_SVC_HANDLE, PEER_CCC_HANDLE, PEER_SVC_UUID},
		{PEER_SVC2_HANDLE, PEER_SVC2_HANDLE, PEER_SVC2_UUID},
	};
	bool is_found = false;

	ARRAY_FOR_EACH_PTR(svcs, svc) {
		if (svc->start < start || (uuid != 0U && svc->uuid != uuid)) {
			continue;
		}

		net_buf_simple_add_le16(&rsp, svc->start);
		net_buf_simple_add_le16(&rsp, svc->end);
		if (has_uuids) {
			net_buf_simple_add_le16(&rsp, svc->uuid);
		}

		is_found = true;
	}

	return is_found;
}

static uint8_t build_rsp(uint16_t conn_handle, const uint8_t *req, size_t len)
{
	const uint16_t arg = (len >= 3U) ? sys_get_le16(&req[1]) : 0U;
	const size_t payload = peer.mtu - 1U;

	net_buf_simple_reset(&rsp);

	switch (req[0]) {
	case BT_ATT_OP_MTU_REQ:
		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_MTU_RSP);
		net_buf_simple_add_le16(&rsp, peer.mtu);
		return 0U;
	case BT_ATT_OP_READ_GROUP_REQ:
		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_READ_GROUP_RSP);
		(void)net_buf_simple_add_u8(&rsp, 6U);
		return rsp_services(arg, 0U, true) ? 0U : BT_ATT_ERR_ATTRIBUTE_NOT_FOUND;
	case BT_ATT_OP_FIND_TYPE_REQ:
		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_FIND_TYPE_RSP);
		return rsp_services(arg, sys_get_le16(&req[7]), false) ?
		       0U : BT_ATT_ERR_ATTRIBUTE_NOT_FOUND;
	case BT_ATT_OP_READ_TYPE_REQ: {
		const uint16_t uuid = sys_get_le16(&req[5]);

		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_READ_TYPE_RSP);
		if (uuid == BT_UUID_GATT_CHRC_VAL && arg <= PEER_CHRC_HANDLE) {
			(void)net_buf_simple_add_u8(&rsp, 7U);
			net_buf_simple_add_le16(&rsp, PEER_CHRC_HANDLE);
			(void)net_buf_simple_add_u8(&rsp, 0x1aU);
			net_buf_simple_add_le16(&rsp, PEER_VAL_HANDLE);
			net_buf_simple_add_le16(&rsp, PEER_CHRC_UUID);
			return 0U;
		}

		if (uuid == PEER_CHRC_UUID && arg <= PEER_VAL_HANDLE) {
			(void)net_buf_simple_add_u8(&rsp, 2U + VAL_LEN_DEFAULT);
			net_buf_simple_add_le16(&rsp, PEER_VAL_HANDLE);
			(void)net_buf_simple_add_mem(&rsp, peer.val, VAL_LEN_DEFAULT);
			return 0U;
		}

		return BT_ATT_ERR_ATTRIBUTE_NOT_FOUND;
	}
	case BT_ATT_OP_FIND_INFO_REQ:
		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_FIND_INFO_RSP);
		(void)net_buf_simple_add_u8(&rsp, BT_ATT_INFO_16);
		if (arg <= PEER_CCC_HANDLE) {
			net_buf_simple_add_le16(&rsp, PEER_CCC_HANDLE);
			net_buf_simple_add_le16(&rsp, BT_UUID_GATT_CCC_VAL);
			return 0U;
		}

		return BT_ATT_ERR_ATTRIBUTE_NOT_FOUND;
	case BT_ATT_OP_READ_REQ:
	case BT_ATT_OP_READ_BLOB_REQ: {
		const size_t offset = (req[0] == BT_ATT_OP_READ_BLOB_REQ) ?
				      sys_get_le16(&req[3]) : 0U;

		if (arg != PEER_VAL_HANDLE) {
			return BT_ATT_ERR_INVALID_HANDLE;
		}

		if (offset > peer.val_len) {
			return BT_ATT_ERR_INVALID_OFFSET;
		}

		/* The response opcodes follow those of the requests */
		(void)net_buf_simple_add_u8(&rsp, req[0] + 1U);
		(void)net_buf_simple_add_mem(&rsp, &peer.val[offset],
					     MIN(payload, peer.val_len - offset));
		return 0U;
	}
	case BT_ATT_OP_WRITE_REQ:
		if (arg == PEER_CCC_HANDLE) {
			peer.ccc = sys_get_le16(&req[3]);
		} else if (arg == PEER_VAL_HANDLE && len - 3U <= sizeof(peer.val)) {
			peer.val_len = len - 3U;
			(void)memcpy(peer.val, &req[3], peer.val_len);
		} else {
			return BT_ATT_ERR_INVALID_HANDLE;
		}

		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_WRITE_RSP);
		return 0U;
	case BT_ATT_OP_PREPARE_WRITE_REQ: {
		const size_t offset = sys_get_le16(&req[3]);

		if (offset + len - 5U > PEER_VAL_MAX) {
			return BT_ATT_ERR_INVALID_OFFSET;
		}

		(void)memcpy(&links[conn_handle - 1U].prep[offset], &req[5], len - 5U);
		links[conn_handle - 1U].prep_end = offset + len - 5U;
		(void)net_buf_simple_add_mem(&rsp, req, len);
		rsp.data[0] = BT_ATT_OP_PREPARE_WRITE_RSP;
		return 0U;
	}
	case BT_ATT_OP_EXEC_WRITE_REQ:
		if (req[1] == BT_ATT_FLAG_EXEC) {
			peer.val_len = links[conn_handle - 1U].prep_end;
			(void)memcpy(peer.val, links[conn_handle - 1U].prep, peer.val_len);
		}

		links[conn_handle - 1U].prep_end = 0U;
		(void)net_buf_simple_add_u8(&rsp, BT_ATT_OP_EXEC_WRITE_RSP);
		return 0U;
	default:
		return BT_ATT_ERR_NOT_SUPPORTED;
	}
}

static void respond(uint16_t handle, const uint8_t *req, size_t len)
{
	uint8_t err = 0U;

	if (peer.raw_rsp_len > 0U) {
		ctlr_l2cap_rx(handle, BT_L2CAP_CID_ATT, peer.raw_rsp, peer.raw_rsp_len);
		peer.raw_rsp_len = 0U;
		return;
	}

	if (peer.err != 0U && (peer.err_op == 0U || peer.err_op == req[0])) {
		err = peer.err;
	} else {
		err = build_rsp(handle, req, len);
	}

	if (err != 0U) {
		rsp_error(req, (len >= 3U) ? sys_get_le16(&req[1]) : 0U, err);
	}

	ctlr_l2cap_rx(handle, BT_L2CAP_CID_ATT, rsp.data, rsp.len);
}

bool peer_respond(uint16_t handle)
{
	const size_t len = links[handle - 1U].req_len;

	if (len == 0U) {
		return false;
	}

	links[handle - 1U].req_len = 0U;
	respond(handle, links[handle - 1U].req, len);

	return true;
}

/* Every request has an even opcode without the command flag, which the PDUs that the Host sends
 * unasked have, except Handle Value Confirmation
 */
static bool is_request(uint8_t op)
{
	return (op & 1U) == 0U && (op & 0x40U) == 0U && op != BT_ATT_OP_CONFIRM;
}

static void pdu_rx(uint16_t handle, uint16_t cid, const uint8_t *pdu, uint16_t len)
{
	if (cid == BT_L2CAP_CID_ATT && is_request(pdu[0])) {
		const atomic_val_t idx = atomic_inc(&peer.req_count);

		if (idx < PEER_REQ_LOG_MAX) {
			peer.req_log[idx] = pdu[0];
		}

		if (peer.is_held) {
			(void)memcpy(links[handle - 1U].req, pdu, len);
			links[handle - 1U].req_len = len;
		} else {
			respond(handle, pdu, len);
		}

		return;
	}

	peer.other_cid = cid;
	peer.other_len = len;
	(void)memcpy(peer.other, pdu, MIN(len, sizeof(peer.other)));
	(void)atomic_inc(&peer.other_count);
}

static void peer_acl_rx(uint16_t handle, bool is_start, const uint8_t *data, uint16_t len)
{
	const struct bt_l2cap_hdr *hdr = (const void *)links[handle - 1U].rx;
	size_t *rx_len = &links[handle - 1U].rx_len;

	if (is_start) {
		*rx_len = 0U;
	}

	if (*rx_len + len > RX_MAX) {
		return;
	}

	(void)memcpy(&links[handle - 1U].rx[*rx_len], data, len);
	*rx_len += len;

	if (*rx_len >= sizeof(*hdr) && *rx_len == sizeof(*hdr) + sys_le16_to_cpu(hdr->len)) {
		pdu_rx(handle, sys_le16_to_cpu(hdr->cid), (const uint8_t *)&hdr[1],
		       sys_le16_to_cpu(hdr->len));
	}
}

void peer_notify(uint16_t handle, const void *data, uint16_t len)
{
	uint8_t pdu[3U + PEER_VAL_MAX];

	pdu[0] = BT_ATT_OP_NOTIFY;
	sys_put_le16(PEER_VAL_HANDLE, &pdu[1]);
	(void)memcpy(&pdu[3], data, len);
	ctlr_l2cap_rx(handle, BT_L2CAP_CID_ATT, pdu, 3U + len);
}

void peer_reset(void)
{
	ctlr_on_acl = peer_acl_rx;
	(void)memset(&peer, 0, sizeof(peer));
	peer.mtu = MTU_DEFAULT;
	peer.val_len = VAL_LEN_DEFAULT;

	ARRAY_FOR_EACH_PTR(links, link) {
		(void)memset(link, 0, sizeof(*link));
	}
}
