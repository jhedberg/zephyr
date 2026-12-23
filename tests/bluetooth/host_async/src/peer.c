/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "ctlr.h"
#include "host/conn_internal.h"
#include "host/l2cap_internal.h"
#include "peer.h"

/* The largest L2CAP PDU of the tests, and its header */
#define RX_MAX (CTLR_ACL_MAX_LEN * 2U)

struct peer_state peer;

/* The PDU that is being received, per connection */
static struct {
	uint8_t rx[RX_MAX];
	size_t rx_len;
} links[CTLR_HANDLE_COUNT];

static void pdu_rx(uint16_t cid, const uint8_t *pdu, uint16_t len)
{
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
		pdu_rx(sys_le16_to_cpu(hdr->cid), (const uint8_t *)&hdr[1],
		       sys_le16_to_cpu(hdr->len));
	}
}

void peer_reset(void)
{
	ctlr_on_acl = peer_acl_rx;
	(void)memset(&peer, 0, sizeof(peer));
	(void)memset(links, 0, sizeof(links));
}
