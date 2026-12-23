/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* The public headers of the asynchronous operations in C++, and an object with one as a member */

#include <errno.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/iso.h>
#include <zephyr/bluetooth/l2cap.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

extern "C" {
#include "common.h"
}

namespace
{
/* A standard-layout base: the callback gets from the operation to the object */
struct Operation {
	bt_async_op op = BT_ASYNC_OP_INIT(&Operation::completed);
	k_sem done{};
	int result{};

	Operation()
	{
		(void)k_sem_init(&done, 0U, 1U);
	}

	static void completed(bt_async_op *op, int result)
	{
		Operation *self = CONTAINER_OF(op, Operation, op);

		self->result = result;
		k_sem_give(&self->done);
	}
};

BT_ASYNC_OP_DEFINE(static_op, BT_ASYNC_WAITABLE);
} /* namespace */

ZTEST(async_cxx, test_operation)
{
	bt_conn *conn = test_connect(0U);
	Operation operation;
	int result;

	zassert_ok(bt_gatt_exchange_mtu_async(conn, &operation.op));
	zassert_ok(k_sem_take(&operation.done, TEST_TIMEOUT));
	zexpect_equal(operation.result, 0);

	zassert_ok(bt_gatt_exchange_mtu_async(conn, &static_op));
	zassert_ok(bt_async_wait(&static_op, TEST_TIMEOUT, &result));
	zexpect_equal(result, -EALREADY);

	bt_conn_unref(conn);
}

ZTEST_SUITE(async_cxx, NULL, NULL, test_before, test_after, NULL);
