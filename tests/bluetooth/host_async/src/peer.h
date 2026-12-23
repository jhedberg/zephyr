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

/* The peer of every connection, which takes what the Host sends */
struct peer_state {
	/* The PDUs of the Host: how many, and the last one with its L2CAP channel */
	atomic_t other_count;
	uint16_t other_cid;
	uint16_t other_len;
	uint8_t other[8];
};

extern struct peer_state peer;

void peer_reset(void);

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_SRC_PEER_H_ */
