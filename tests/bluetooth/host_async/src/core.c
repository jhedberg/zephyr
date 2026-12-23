/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* What all asynchronous operations have in common, with a function of the test's own: it starts
 * operations as the Host's functions do, but completes them when the test says so.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr.h"
#include "host/async_internal.h"
#include "host/hci_core.h"

#define STARTED_MAX 8U

/* The operations that have started, in order */
static struct bt_async_op *started[STARTED_MAX];
static unsigned int started_cnt;

/* What the function does with an operation when it starts, and how often it was to abort one */
static bool is_immediate;
static bool is_cancellable;
static unsigned int abort_cnt;
static int abort_err;

static int test_start(struct bt_async_op *op)
{
	__ASSERT_NO_MSG(bt_is_work_thread());

	started[started_cnt++ % STARTED_MAX] = op;

	return is_immediate ? 0 : BT_ASYNC_PENDING;
}

static void test_abort(struct bt_async_op *op, int err)
{
	abort_cnt++;
	abort_err = err;

	if (is_cancellable) {
		bt_async_complete(op, err);
	}
}

static const struct bt_async_proc test_proc = {
	.start = test_start,
	.abort = test_abort,
};

static int test_async(struct bt_async_op *op)
{
	return bt_async_submit(op, &test_proc, NULL, 0U);
}

static void core_before(void *fixture)
{
	(void)memset(started, 0, sizeof(started));
	started_cnt = 0U;
	is_immediate = false;
	is_cancellable = false;
	abort_cnt = 0U;

	test_before(fixture);
}

static ZTEST(async_core, test_callback)
{
	struct test_op op;

	test_op_init(&op);
	zassert_ok(test_async(&op.op));
	test_settle();
	zassert_equal(started[0], &op.op, "Not started");
	zexpect_equal(op.count, 0U, "Completed on its own");

	bt_async_complete(&op.op, -EIO);
	zassert_equal(test_op_wait(&op), -EIO);
	test_settle();
	zexpect_equal(op.count, 1U);
	zexpect_true(op.is_in_host, "Not in the thread of the callbacks");
}

static ZTEST(async_core, test_refused)
{
	BT_ASYNC_OP_DEFINE(no_callback, NULL);
	struct test_op op;

	test_op_init(&op);

	zexpect_equal(test_async(&no_callback), -EINVAL);
	zexpect_equal(test_async(NULL), -EINVAL);

	/* Every state of an operation that is in progress */
	zassert_ok(test_async(&op.op));
	zexpect_equal(test_async(&op.op), -EBUSY);
	test_settle();
	zexpect_equal(test_async(&op.op), -EBUSY);
	bt_async_complete(&op.op, 0);
	test_settle();

	zexpect_equal(started_cnt, 1U, "A refused submission had an effect");
	zexpect_equal(op.count, 1U);

	zassert_ok(bt_disable());
	zexpect_equal(test_async(&op.op), -EHOSTDOWN);
	test_settle();
	zexpect_equal(op.count, 1U);
}

static ZTEST(async_core, test_order)
{
	struct test_op ops[3];

	ARRAY_FOR_EACH_PTR(ops, op) {
		test_op_init(op);
		zassert_ok(test_async(&op->op));
	}

	test_settle();

	zassert_equal(started_cnt, ARRAY_SIZE(ops));
	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(started[i], &ops[i].op, "%zu out of order", i);
	}

	/* In the order in which they complete */
	bt_async_complete(&ops[2].op, 0);
	zexpect_equal(test_op_wait(&ops[2]), 0);
	bt_async_complete(&ops[0].op, 0);
	bt_async_complete(&ops[1].op, 0);
	zexpect_equal(test_op_wait(&ops[1]), 0);
	zexpect_true(ops[2].seq < ops[0].seq && ops[0].seq < ops[1].seq);
}

static void submit_again(struct test_op *op)
{
	if (op->count < 5U) {
		zassert_ok(test_async(&op->op));
	}
}

static ZTEST(async_core, test_restart_in_callback)
{
	struct test_op op;

	test_op_init(&op);
	op.then = submit_again;
	is_immediate = true;

	zassert_ok(test_async(&op.op));
	test_settle();
	zexpect_equal(op.count, 5U);
	zexpect_equal(started_cnt, 5U);
}

static ZTEST(async_core, test_cancel)
{
	struct test_op a, b;

	test_op_init(&a);
	test_op_init(&b);

	/* Not in progress */
	bt_async_cancel(&a.op);

	/* Waiting for its turn: it is not started */
	k_sched_lock();
	zassert_ok(test_async(&a.op));
	zassert_ok(test_async(&b.op));
	bt_async_cancel(&b.op);
	k_sched_unlock();
	zexpect_equal(test_op_wait(&b), -ECANCELED);
	zexpect_equal(abort_cnt, 0U);
	zexpect_equal(started_cnt, 1U);

	/* Started, and can be cancelled no more */
	bt_async_cancel(&a.op);
	bt_async_cancel(&a.op);
	test_settle();
	zexpect_equal(abort_cnt, 1U);
	zexpect_equal(abort_err, -ECANCELED);
	zexpect_equal(a.count, 0U);
	bt_async_complete(&a.op, 0);
	zexpect_equal(test_op_wait(&a), 0);

	/* Completed */
	bt_async_cancel(&a.op);
	test_settle();
	zexpect_equal(a.count, 1U);

	/* Started, and can be cancelled. The cancel before does not stick. */
	is_cancellable = true;
	zassert_ok(test_async(&a.op));
	test_settle();
	bt_async_cancel(&a.op);
	zexpect_equal(test_op_wait(&a), -ECANCELED);

	/* While its callback waits */
	zassert_ok(test_async(&a.op));
	test_settle();
	k_sched_lock();
	bt_async_complete(&a.op, 0);
	bt_async_cancel(&a.op);
	k_sched_unlock();
	zexpect_equal(test_op_wait(&a), 0);
	zexpect_equal(a.count, 3U);
	zexpect_equal(abort_cnt, 2U);
}

static void complete_isr(const void *op)
{
	bt_async_complete((struct bt_async_op *)op, 0);
}

static ZTEST(async_core, test_complete_in_isr)
{
	struct test_op op;

	test_op_init(&op);
	zassert_ok(test_async(&op.op));
	test_settle();

	irq_offload(complete_isr, &op.op);
	zexpect_equal(test_op_wait(&op), 0);
}

/* An operation in memory that is gone with its completion */
static struct {
	struct test_op op;
	bool is_freed;
} heap;

static void free_op(struct test_op *op)
{
	(void)memset(op, 0xa5, sizeof(*op));
	heap.is_freed = true;
}

static ZTEST(async_core, test_free_in_callback)
{
	struct test_op other;

	test_op_init(&heap.op);
	test_op_init(&other);
	heap.op.then = free_op;
	heap.is_freed = false;

	zassert_ok(test_async(&heap.op.op));
	zassert_ok(test_async(&other.op));
	test_settle();
	bt_async_complete(&heap.op.op, 0);
	test_settle();
	zassert_true(heap.is_freed);

	for (size_t i = 0U; i < sizeof(heap.op); i++) {
		zassert_equal(((uint8_t *)&heap.op)[i], 0xa5, "Touched at %zu", i);
	}

	bt_async_complete(&other.op, 0);
	zexpect_equal(test_op_wait(&other), 0);
}

static ZTEST(async_core, test_disable)
{
	struct test_op active, queued;

	test_op_init(&active);
	test_op_init(&queued);

	zassert_ok(test_async(&active.op));
	test_settle();

	k_sched_lock();
	zassert_ok(test_async(&queued.op));
	bt_async_down();
	k_sched_unlock();
	zassert_ok(bt_disable());

	/* Without waiting for anything */
	zexpect_equal(active.count, 1U);
	zexpect_equal(active.result, -EHOSTDOWN);
	zexpect_equal(queued.count, 1U);
	zexpect_equal(queued.result, -EHOSTDOWN);
	zexpect_equal(started_cnt, 1U, "Started an operation to end it");

	/* All of it works again after the next enable */
	zassert_ok(bt_enable(NULL));
	is_immediate = true;
	zassert_ok(test_async(&active.op));
	test_settle();
	zexpect_equal(active.result, 0);
}

static struct test_op disable_other;
static unsigned int disable_other_count;
static int disable_err;

static void disable_bt(struct test_op *op)
{
	ARG_UNUSED(op);

	disable_err = bt_disable();
	disable_other_count = disable_other.count;
}

static ZTEST(async_core, test_disable_in_callback)
{
	struct test_op op;

	test_op_init(&op);
	test_op_init(&disable_other);
	op.then = disable_bt;

	zassert_ok(test_async(&op.op));
	zassert_ok(test_async(&disable_other.op));
	test_settle();
	bt_async_complete(&op.op, 0);
	test_settle();

	zassert_ok(disable_err);
	zexpect_equal(disable_other_count, 0U, "Nested in the callback");
	zexpect_equal(disable_other.count, 1U);
	zexpect_equal(disable_other.result, -EHOSTDOWN);
}

static struct k_sem workq_release;

static void workq_wait(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)k_sem_take(&workq_release, K_FOREVER);
}

/* A callback may wait for what comes after bt_disable(), as long as no operation is in progress */
static ZTEST(async_core, test_disable_with_blocked_callback)
{
	struct k_work work;

	k_work_init(&work, workq_wait);
	(void)k_sem_init(&workq_release, 0U, 1U);
	zassert_true(bt_work_submit(&work) >= 0);
	test_settle();

	zassert_ok(bt_disable());
	k_sem_give(&workq_release);
	test_settle();
}

static ZTEST(async_core, test_failed_disable)
{
	struct test_op active, queued;

	test_op_init(&active);
	test_op_init(&queued);

	/* A disable that the Controller refuses changes nothing */
	zassert_ok(test_async(&active.op));
	test_settle();
	ctlr_script.opcode = BT_HCI_OP_RESET;
	ctlr_script.status = BT_HCI_ERR_UNSPECIFIED;
	zassert_not_equal(bt_disable(), 0);
	zexpect_equal(active.count, 0U);
	ctlr_script.opcode = 0U;

	bt_async_complete(&active.op, 0);
	zexpect_equal(test_op_wait(&active), 0);
	zassert_ok(test_async(&queued.op));
	test_settle();
	zexpect_equal(started_cnt, 2U, "Operations do not start any more");
	bt_async_complete(&queued.op, 0);
	zexpect_equal(test_op_wait(&queued), 0);
}

ZTEST_SUITE(async_core, NULL, NULL, core_before, test_after, NULL);
