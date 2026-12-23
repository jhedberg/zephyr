/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_CTLR_LE_H_
#define TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_CTLR_LE_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/gap.h>

#include "ctlr.h"

/* What the Controller of ctlr.h does with the commands for scanning, advertising and connecting: it
 * keeps the state that they are about, refuses what the Core Specification has it refuse in that
 * state, and writes down what it gets.
 */

#define CTLR_SETS 4U

struct ctlr_state {
	bool scanning;
	bool initiating;
	/* The random address, for all but the advertising sets */
	bt_addr_t random_addr;
	/* Legacy advertising, or one per set */
	struct {
		bool exists;
		bool enabled;
		uint16_t duration;
		uint8_t max_events;
		bt_addr_t addr;
		/* Advertising data, with all fragments */
		struct {
			uint8_t val[BT_GAP_ADV_MAX_EXT_ADV_DATA_LEN];
			uint16_t len;
		} ad, sd;
	} adv[CTLR_SETS];
	/* Commands that the Host should not have sent in this state */
	unsigned int disallowed;
	/* How often it has asked for random numbers */
	unsigned int rand_count;
};

/* Read by the tests, and written by the Controller. An HCI Reset clears it. */
extern struct ctlr_state ctlr;

/* Whether the Controller has a public address, which is the identity address then. Otherwise the
 * Host makes up a static random one.
 */
extern bool ctlr_has_public_addr;

/* Forgets what a test has asked for, and what the Controller has written down */
void ctlr_le_reset(void);

/* The commands since the last call, with a space between two:
 *
 *  S0 S1     scan disable, enable         SP  scan parameters
 *  A0 A1     advertising disable, enable  AP AD AS  its parameters, data and scan response data
 *  AX        advertising set removed
 *  R         random address               L+  peer added to the resolving list
 *  I IC      create connection, cancel    D   disconnect
 *
 * The commands of an advertising set have its handle behind them: A1:0.
 */
const char *ctlr_log(void);

/* The parameters of the last command with this name but for the handle, or NULL if there was none.
 * Kept for S1, SP, I, AP and A1.
 */
const void *ctlr_param(const char *name);

/* Refuses the next command with this name */
void ctlr_refuse(const char *name, uint8_t status);

/* It has been refused */
bool ctlr_has_refused(void);

/* The driver does not send the next command with this name */
void ctlr_send_fail(const char *name);

/* Holds the response to the next command with this name back */
void ctlr_hold(const char *name);

/* Waits for that command */
void ctlr_held_wait(void);

/* An advertiser that can be connected to, with this address */
void ctlr_report_legacy(const bt_addr_le_t *addr);

/* The time for scanning has passed */
void ctlr_scan_timeout(void);

/* The creation of a connection has ended, with the peer at index 0 of ctlr.h if that is a success
 */
void ctlr_initiator_end(uint8_t status);

/* That connection is down */
void ctlr_disconnect(void);

/* The time for a set has passed */
void ctlr_adv_timeout(uint8_t handle);

/* A central has connected to the legacy advertiser, which has ended with that */
void ctlr_connect(void);

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_CTLR_LE_H_ */
