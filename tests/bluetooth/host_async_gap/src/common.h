/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_COMMON_H_
#define TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_COMMON_H_

#include <stdbool.h>

#include <zephyr/ztest.h>

#include "ctlr.h"
#include "ctlr_le.h"

/** How the suites use a function of the Host that waits for the controller */
typedef int (*call_fn_t)(void);

/** Set up and tear down a case: Bluetooth enabled and nothing going on */
void common_before(void *fixture);
void common_after(void *fixture);

/** Let every thread run until it waits */
void settle(void);

/** Call @p fn on a thread of its own. @p idx is 0, 1 or 2. */
void call_start(unsigned int idx, call_fn_t fn);

/** Whether the function of call_start() has returned */
bool call_has_returned(unsigned int idx);

/** Wait until the function of call_start() has returned, and get what it did */
int call_wait(unsigned int idx);

/** Call @p fn on the Bluetooth workqueue, as an event handler or a callback of
 *  the application does, and get what it returned
 */
int call_on_workq(call_fn_t fn);

/** Keep the Bluetooth workqueue busy, so that what the controller sends waits there */
void workq_hold(void);

/** Let it go on, once all of that has arrived */
void workq_release(void);

/** Check which LE commands have been sent since the last check, see ctlr_log() */
#define EXPECT_CMDS(_expected)                                                                     \
	do {                                                                                       \
		const char *_sent;                                                                 \
												   \
		settle();                                                                          \
		_sent = ctlr_log();                                                                \
		zassert_str_equal(_sent, _expected, "Sent \"%s\", expected \"%s\"", _sent,         \
				  _expected);                                                      \
	} while (false)

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_GAP_SRC_COMMON_H_ */
