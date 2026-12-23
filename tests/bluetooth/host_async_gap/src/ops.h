/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_OPS_H_
#define TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_OPS_H_

#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr_le.h"

/* An operation that writes its result to the events, see EXPECT_EVENTS() */
struct test_op {
	struct bt_async_op op;
	const char *name;
	/* Runs in the callback, if set */
	void (*then)(struct test_op *op);
	struct k_sem done;
	int result;
};

#define TEST_OP_DEFINE(_var, _name)                                                                \
	static struct test_op _var = {                                                             \
		.op = BT_ASYNC_OP_INIT(test_op_done),                                              \
		.name = _name,                                                                     \
		.done = Z_SEM_INITIALIZER((_var).done, 0, K_SEM_MAX_LIMIT),                        \
	}

void test_op_done(struct bt_async_op *op, int result);

/* Wait for the completion callback and get the result */
int test_op_wait(struct test_op *op);

/* The address of the peer that ctlr_initiator_end() connects to, and of one that reports */
extern const bt_addr_le_t test_peer;

/* What the application has been told since the last check, with a space between two:
 *
 *  name=result  an operation, an error by its name    C=error  D=reason  the connection callbacks
 *  r            a report                              T        the timeout of the scanner
 *
 * Every thread that was ready has run before.
 */
#define EXPECT_EVENTS(_expected)                                                                   \
	do {                                                                                       \
		const char *_events;                                                               \
												   \
		settle();                                                                          \
		_events = events_get();                                                            \
		zassert_str_equal(_events, _expected, "Told \"%s\", expected \"%s\"", _events,     \
				  _expected);                                                      \
	} while (false)

const char *events_get(void);
void events_add(const char *name);
void events_add_num(const char *name, int num);
void events_add_err(const char *name, int err);

/* Runs in the callback for a report, if set */
extern void (*on_report)(const bt_addr_le_t *addr);

/* Runs in the callback for the timeout of the scanner, if set */
extern void (*on_scan_timeout)(void);

/* Run in the callbacks of a connection, if set */
extern void (*on_connected)(struct bt_conn *conn, uint8_t err);
extern void (*on_disconnected)(struct bt_conn *conn);

/* For the suites: common_before() and common_after(), and nothing left of a case */
void ops_before(void *fixture);
void ops_after(void *fixture);

/* The commands that start the scanner, stop it, and create a connection. Without privacy, the
 * scanner gets a new address whenever it is started. An RPA stays for as long as it is valid.
 */
#define SCAN_START       "R SP S1"
#define SCAN_START_AGAIN COND_CODE_1(CONFIG_BT_PRIVACY, ("SP S1"), ("R SP S1"))
#define SCAN_STOP        "S0"
#define CREATE           COND_CODE_1(CONFIG_BT_PRIVACY, ("R I"), ("I"))
#define CREATE_AGAIN     "I"

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_OPS_H_ */
