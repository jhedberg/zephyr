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

static ZTEST(async_core, test_wait)
{
	BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);
	int result;

	/* Not submitted */
	zexpect_equal(bt_async_wait(&op, K_FOREVER, &result), -EINVAL);

	zassert_ok(test_async(&op));
	zexpect_equal(bt_async_wait(&op, K_MSEC(1), &result), -EAGAIN);
	bt_async_complete(&op, -EIO);
	zassert_ok(bt_async_wait(&op, TEST_TIMEOUT, &result));
	zexpect_equal(result, -EIO);
	zexpect_equal(bt_async_wait(&op, K_FOREVER, &result), -EINVAL);

	/* A result that nobody has asked for is not taken for the next one */
	bt_async_op_init(&op, BT_ASYNC_WAITABLE);
	zassert_ok(test_async(&op));
	test_settle();
	bt_async_complete(&op, -EIO);
	test_settle();
	zassert_ok(test_async(&op));
	test_settle();
	zexpect_equal(bt_async_wait(&op, K_NO_WAIT, &result), -EAGAIN);
	bt_async_complete(&op, 0);
	zassert_ok(bt_async_wait(&op, TEST_TIMEOUT, &result));
	zexpect_equal(result, 0);

	/* Refused */
	zassert_ok(bt_disable());
	zassert_equal(test_async(&op), -EHOSTDOWN);
	zexpect_equal(bt_async_wait(&op, K_FOREVER, &result), -EINVAL);
}

static struct bt_async_op *late_op;
static int64_t late_ticks;

static void complete_late(struct k_work *work)
{
	ARG_UNUSED(work);

	late_ticks = k_uptime_ticks();
	bt_async_complete(late_op, -EIO);
}

static K_WORK_DELAYABLE_DEFINE(complete_late_work, complete_late);

/* A timeout that ends before, with or after the completion loses neither the result nor the
 * wakeup
 */
static ZTEST(async_core, test_wait_timeout_race)
{
	unsigned int num_late = 0U;

	for (unsigned int i = 0U; i < 9U; i++) {
		BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);
		int result = 0;
		int err;

		late_op = &op;
		zassert_ok(test_async(&op));
		(void)k_work_schedule(&complete_late_work, K_TICKS(1U + i % 3U));

		err = bt_async_wait(&op, K_TICKS(1U + i / 3U), &result);
		if (err != 0) {
			zassert_equal(err, -EAGAIN);
			num_late++;
			zassert_ok(bt_async_wait(&op, TEST_TIMEOUT, &result));
		}

		/* By the completion, and not later by the timeout of either wait */
		zassert_equal(k_uptime_ticks(), late_ticks, "Not woken");
		zassert_equal(result, -EIO);
		zassert_equal(bt_async_wait(&op, K_FOREVER, &result), -EINVAL);
	}

	zexpect_true(num_late > 0U && num_late < 9U, "%u timeouts", num_late);
}

struct waiting_thread {
	struct bt_async_op op;
	struct k_thread thread;
	int err;
	int result;
};

static void wait_in_thread(void *p1, void *p2, void *p3)
{
	struct waiting_thread *waiting = p1;

	ARGS_UNUSED(p2, p3);

	waiting->err = bt_async_wait(&waiting->op, K_FOREVER, &waiting->result);
}

/* Each thread is only told of its own operation */
static ZTEST(async_core, test_wait_threads)
{
	static K_THREAD_STACK_ARRAY_DEFINE(stacks, 2, 1024 + CONFIG_TEST_EXTRA_STACK_SIZE);
	static struct waiting_thread waiting[2];

	ARRAY_FOR_EACH(waiting, i) {
		waiting[i].err = -EBADMSG;
		bt_async_op_init(&waiting[i].op, BT_ASYNC_WAITABLE);
		zassert_ok(test_async(&waiting[i].op));
		(void)k_thread_create(&waiting[i].thread, stacks[i],
				      K_THREAD_STACK_SIZEOF(stacks[i]), wait_in_thread, &waiting[i],
				      NULL, NULL, K_PRIO_PREEMPT(0), 0U, K_NO_WAIT);
	}
	test_settle();

	bt_async_complete(&waiting[1].op, -EIO);
	zassert_ok(k_thread_join(&waiting[1].thread, TEST_TIMEOUT));
	zexpect_ok(waiting[1].err);
	zexpect_equal(waiting[1].result, -EIO);
	zexpect_equal(k_thread_join(&waiting[0].thread, K_NO_WAIT), -EBUSY, "Woken for good");

	bt_async_complete(&waiting[0].op, -EALREADY);
	zassert_ok(k_thread_join(&waiting[0].thread, TEST_TIMEOUT));
	zexpect_ok(waiting[0].err);
	zexpect_equal(waiting[0].result, -EALREADY);
}

static ZTEST(async_core, test_refused)
{
	BT_ASYNC_OP_DEFINE(no_callback, NULL);
	struct test_op op;
	int result;

	test_op_init(&op);

	zexpect_equal(test_async(&no_callback), -EINVAL);
	zexpect_equal(test_async(NULL), -EINVAL);

	/* Every state of an operation that is in progress */
	zassert_ok(test_async(&op.op));
	zexpect_equal(test_async(&op.op), -EBUSY);
	test_settle();
	zexpect_equal(test_async(&op.op), -EBUSY);
	/* It has a completion callback */
	zexpect_equal(bt_async_wait(&op.op, K_FOREVER, &result), -EINVAL);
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
	BT_ASYNC_OP_DEFINE(waited, BT_ASYNC_WAITABLE);
	struct test_op active, queued;
	int result;

	test_op_init(&active);
	test_op_init(&queued);

	zassert_ok(test_async(&active.op));
	zassert_ok(test_async(&waited));
	test_settle();

	k_sched_lock();
	zassert_ok(test_async(&queued.op));
	bt_async_down();
	k_sched_unlock();
	zassert_ok(bt_disable());

	/* Without waiting for anything */
	zexpect_ok(bt_async_wait(&waited, K_NO_WAIT, &result));
	zexpect_equal(result, -EHOSTDOWN);
	zexpect_equal(active.count, 1U);
	zexpect_equal(active.result, -EHOSTDOWN);
	zexpect_equal(queued.count, 1U);
	zexpect_equal(queued.result, -EHOSTDOWN);
	zexpect_equal(started_cnt, 2U, "Started an operation to end it");

	/* All of it works again after the next enable */
	zassert_ok(bt_enable(NULL));
	is_immediate = true;
	zassert_ok(test_async(&active.op));
	test_settle();
	zexpect_equal(active.result, 0);
}

static ZTEST(async_core, test_poll)
{
	static struct {
		struct bt_async_poll_op member;
	} polled = {
		.member = BT_ASYNC_POLL_OP_INIT(polled.member),
	};
	struct bt_async_poll_op poll_op;
	struct k_sem sem;
	struct k_poll_event events[] = {
		BT_ASYNC_POLL_EVENT_INITIALIZER(&polled.member),
		BT_ASYNC_POLL_EVENT_INITIALIZER(&poll_op),
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SEM_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY, &sem),
	};
	int result;

	bt_async_poll_op_init(&poll_op);
	(void)k_sem_init(&sem, 0U, 1U);
	zassert_ok(test_async(&polled.member.op));
	zassert_ok(test_async(&poll_op.op));
	zexpect_equal(k_poll(events, ARRAY_SIZE(events), K_MSEC(1)), -EAGAIN);
	zexpect_equal(bt_async_poll_result(&poll_op, &result), -EAGAIN);

	/* What else the thread waits for, and one of the operations while the thread sleeps */
	k_sem_give(&sem);
	zassert_ok(k_poll(events, ARRAY_SIZE(events), TEST_TIMEOUT));
	zexpect_equal(events[2].state, K_POLL_STATE_SEM_AVAILABLE);
	zassert_ok(k_sem_take(&sem, K_NO_WAIT));
	events[2].state = K_POLL_STATE_NOT_READY;

	late_op = &poll_op.op;
	(void)k_work_schedule(&complete_late_work, K_MSEC(1));
	zassert_ok(k_poll(events, ARRAY_SIZE(events), TEST_TIMEOUT));
	zexpect_equal(events[0].state, K_POLL_STATE_NOT_READY);
	zexpect_equal(events[1].state, K_POLL_STATE_SIGNALED);
	zexpect_equal(bt_async_poll_result(&polled.member, &result), -EAGAIN);
	zassert_ok(bt_async_poll_result(&poll_op, &result));
	zexpect_equal(result, -EIO);
	zexpect_equal(bt_async_poll_result(&poll_op, &result), -EAGAIN, "Returned twice");

	bt_async_complete(&polled.member.op, 0);
	zassert_ok(k_poll(events, 1, TEST_TIMEOUT));
	zassert_ok(bt_async_poll_result(&polled.member, &result));
	zexpect_equal(result, 0);

	/* The next completion, not the last one */
	events[1].state = K_POLL_STATE_NOT_READY;
	zassert_ok(test_async(&poll_op.op));
	zexpect_equal(k_poll(&events[1], 1, K_MSEC(1)), -EAGAIN);
	is_cancellable = true;
	bt_async_cancel(&poll_op.op);
	zassert_ok(k_poll(&events[1], 1, TEST_TIMEOUT));
	zassert_ok(bt_async_poll_result(&poll_op, &result));
	zexpect_equal(result, -ECANCELED);
}

static struct test_op disable_other;
static BT_ASYNC_OP_DEFINE(disable_waited, BT_ASYNC_WAITABLE);
static int disable_waited_err;
static unsigned int disable_other_count;
static int disable_err;

static void disable_bt(struct test_op *op)
{
	ARG_UNUSED(op);

	disable_err = bt_disable();
	disable_other_count = disable_other.count;
	disable_waited_err = bt_async_wait(&disable_waited, K_NO_WAIT, &(int){0});
}

static ZTEST(async_core, test_disable_in_callback)
{
	struct test_op op;

	test_op_init(&op);
	test_op_init(&disable_other);
	op.then = disable_bt;

	zassert_ok(test_async(&op.op));
	zassert_ok(test_async(&disable_other.op));
	zassert_ok(test_async(&disable_waited));
	test_settle();
	bt_async_complete(&op.op, 0);
	test_settle();

	zassert_ok(disable_err);
	zexpect_ok(disable_waited_err, "No result when bt_disable() returned");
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

/* Mesh does not know that the scanner can be refused */
static ZTEST(async_core, test_mesh)
{
	struct test_op op;

	Z_TEST_SKIP_IFNDEF(CONFIG_BT_MESH);

	test_op_init(&op);
	zexpect_equal(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &op.op), -ENOTSUP);
	zexpect_equal(bt_le_scan_stop_async(BT_DEV_DEFAULT, &op.op), -ENOTSUP);
	zexpect_ok(bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL));
}

static ZTEST(async_core, test_dev_default)
{
	static struct bt_dev *const dev = BT_DEV_DEFAULT;

	zexpect_equal(dev, &bt_dev);
}

ZTEST_SUITE(async_core, NULL, NULL, core_before, test_after, NULL);
