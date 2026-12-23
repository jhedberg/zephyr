/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TESTS_BLUETOOTH_HOST_ASYNC_SRC_PEER_H_
#define TESTS_BLUETOOTH_HOST_ASYNC_SRC_PEER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/sys/atomic.h>

/* The peer of every connection: a GATT server that responds to each ATT request at once, with
 * the same attributes on all connections, unless a test tells it otherwise. It takes everything
 * else that the Host sends.
 */

/* Its first service has one characteristic with a CCC descriptor, its second service has none,
 * and there are no attributes behind that
 */
#define PEER_SVC_UUID    0xfff0U
#define PEER_CHRC_UUID   0xfff1U
#define PEER_SVC2_UUID   0xfff2U
#define PEER_SVC_HANDLE  0x0001U
#define PEER_CHRC_HANDLE 0x0002U
#define PEER_VAL_HANDLE  0x0003U
#define PEER_CCC_HANDLE  0x0004U
#define PEER_SVC2_HANDLE 0x0005U

#define PEER_VAL_MAX     128U
#define PEER_REQ_LOG_MAX 32U

struct peer_state {
	/* The value of the characteristic, zeroes and with the length of a short read at first */
	uint8_t val[PEER_VAL_MAX];
	size_t val_len;
	/* What was written to the CCC descriptor last */
	uint16_t ccc;
	/* ATT_MTU that the peer supports */
	uint16_t mtu;

	/* The requests got since peer_reset(), and their opcodes */
	atomic_t req_count;
	uint8_t req_log[PEER_REQ_LOG_MAX];

	/* The peer does not respond to requests, but keeps the last one of a connection for
	 * peer_respond()
	 */
	bool is_held;
	/* Responds with this error to requests with the opcode err_op, or to all if that is 0 */
	uint8_t err;
	uint8_t err_op;
	/* Sends this instead of the response to the next request, if the length is not 0 */
	uint8_t raw_rsp[23];
	uint8_t raw_rsp_len;

	/* The PDUs of the Host that are not ATT requests: how many, and the last one with its
	 * L2CAP channel
	 */
	atomic_t other_count;
	uint16_t other_cid;
	uint16_t other_len;
	uint8_t other[8];
};

extern struct peer_state peer;

/* Responds to the request that the peer has kept for the connection. Returns false if there is
 * none: a response that nobody has asked for would make the Host disconnect.
 */
bool peer_respond(uint16_t handle);

/* A notification of the characteristic */
void peer_notify(uint16_t handle, const void *data, uint16_t len);

void peer_reset(void);

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_SRC_PEER_H_ */
