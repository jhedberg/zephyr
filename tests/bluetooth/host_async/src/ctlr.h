/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TESTS_BLUETOOTH_HOST_ASYNC_SRC_CTLR_H_
#define TESTS_BLUETOOTH_HOST_ASYNC_SRC_CTLR_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/autoconf.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/sys/atomic.h>

/* A Controller for the Host under test. What it sends reaches the Host from the receive thread
 * of its HCI driver, as with a real driver. It responds to every command with success, except to
 * the one that a test scripts.
 */

/* The connection handles that the Controller knows */
#define CTLR_HANDLE_COUNT CONFIG_BT_MAX_CONN
#define CTLR_HANDLE(idx)  ((uint16_t)((idx) + 1U))

/* The largest ACL packet: every PDU of the tests fits */
#define CTLR_ACL_MAX_LEN 251U

/* The command that the test scripts, by its opcode: 0 for none, after ctlr_reset() */
struct ctlr_cmd_script {
	uint16_t opcode;
	/* Status of the response, which is a Command Status event for HCI Disconnect and a
	 * Command Complete event for every other command
	 */
	uint8_t status;
	/* The response waits for ctlr_script_respond() */
	bool is_held;
	/* What the driver returns instead of taking the command, if not 0 */
	int send_err;
	/* How often the Controller has got the command */
	atomic_t count;
};

extern struct ctlr_cmd_script ctlr_script;

/* Responds to the scripted command, which the Controller has got */
void ctlr_script_respond(void);

/* An LE Connection Complete event of a connection in the peripheral role */
void ctlr_le_conn_complete(uint16_t handle, const bt_addr_le_t *peer);

/* A Disconnection Complete event. The Controller sends one itself after it has responded to HCI
 * Disconnect with success, unless ctlr_hold_disconn() was called.
 */
void ctlr_disconn_complete(uint16_t handle, uint8_t reason);
/* One with an error: the connection stays up */
void ctlr_disconn_failed(uint16_t handle, uint8_t status);
void ctlr_hold_disconn(bool is_held);

/* While silent, the Controller does not respond to commands */
void ctlr_set_silent(bool is_silent);

/* While blocked, the driver does not return from send() with an ACL packet. The Host holds its
 * lock for that time.
 */
void ctlr_block_send(bool is_blocked);

/* The driver is in send() with an ACL packet, blocked */
bool ctlr_is_send_blocked(void);

/* Back to a Controller that does all of the above at once */
void ctlr_reset(void);

/* How often the driver or the Controller could not do what it was to do */
uint32_t ctlr_error_cnt(void);

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_SRC_CTLR_H_ */
