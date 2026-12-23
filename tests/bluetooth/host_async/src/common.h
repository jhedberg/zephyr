/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TESTS_BLUETOOTH_HOST_ASYNC_SRC_COMMON_H_
#define TESTS_BLUETOOTH_HOST_ASYNC_SRC_COMMON_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

/* How long a test waits for something that needs no time to pass: it only turns a hang into a
 * failure
 */
#define TEST_TIMEOUT K_SECONDS(1)

/* No operation has been told a result yet: no error of the Host has this value */
#define TEST_NO_RESULT (-9999)

/* An operation with a completion callback that records what it is told */
struct test_op {
	struct bt_async_op op;
	/* Runs in the callback after the record has been made, if set */
	void (*then)(struct test_op *op);
	struct k_sem done;
	int result;
	unsigned int count;
	/* The completions of all operations are numbered in the order of the callbacks */
	unsigned int seq;
	/* The callback was invoked in the thread of the Host's other callbacks */
	bool is_in_host;
};

/* Before the first use, or when it is not in progress */
void test_op_init(struct test_op *op);

/* Waits for the completion and returns the result. A test that calls this from its own thread
 * fails if there is none.
 */
int test_op_wait(struct test_op *op);

/* Lets everything that is ready to run do so: the test has a preemptible thread, and time passes
 * only when all others have nothing left to do
 */
void test_settle(void);

/* The callbacks of a connection */
struct test_conn_record {
	unsigned int connected;
	unsigned int disconnected;
	uint8_t reason;
	/* See test_op.seq, of the last disconnected callback */
	unsigned int disconnected_seq;
	/* Run in the callbacks, if set */
	void (*on_connected)(struct bt_conn *conn);
	void (*on_disconnected)(struct bt_conn *conn);
};

extern struct test_conn_record test_conn_events;

/* The next number for test_op.seq */
unsigned int test_seq_next(void);

/* Brings up the connection with an index below CONFIG_BT_MAX_CONN, and returns when its connected
 * callback has returned
 */
void test_link_up(unsigned int idx);

/* The same for a connection that stays up. Returns a reference. */
struct bt_conn *test_connect(unsigned int idx);

/* Before and after every test of a suite: a Host that is enabled, and one that is disabled, with
 * no operation left
 */
void test_before(void *fixture);
void test_after(void *fixture);

#endif /* TESTS_BLUETOOTH_HOST_ASYNC_SRC_COMMON_H_ */
