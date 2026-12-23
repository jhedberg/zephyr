/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* bt_disable(), and a controller that stops responding, at every stage of an operation */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"

#include "ops.h"

ZTEST_SUITE(gap_async_disable, NULL, NULL, ops_before, ops_after, NULL);

TEST_OP_DEFINE(op, "op");
TEST_OP_DEFINE(queued_op, "queued");
TEST_OP_DEFINE(spare_op, "spare");

static int scan_start(void)
{
	return bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &op.op);
}

static int scan_stop(void)
{
	return bt_le_scan_stop_async(BT_DEV_DEFAULT, &op.op);
}

static int scan_first(void)
{
	return bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL);
}

/* Every command of every operation */
static const struct {
	const char *cmd;
	int (*before)(void);
	int (*submit)(void);
} stages[] = {
	{"R", NULL, scan_start},
	{"SP", NULL, scan_start},
	{"S1", NULL, scan_start},
	{"S0", scan_first, scan_stop},
};

/* Bring an operation to the stage: the controller has the command and holds its response back.
 * Another operation is submitted behind it.
 */
static void stage_enter(size_t i)
{
	zassert_ok(bt_disable());
	zassert_ok(bt_enable(NULL));
	settle();
	ctlr_le_reset();

	if (stages[i].before != NULL) {
		zassert_ok(stages[i].before());
	}

	ctlr_hold(stages[i].cmd);
	zassert_ok(stages[i].submit());
	ctlr_held_wait();
	k_sem_reset(&queued_op.done);
	zassert_ok(bt_le_scan_stop_async(BT_DEV_DEFAULT, &queued_op.op));
	(void)events_get();
	k_sem_reset(&op.done);
}

static int disable(void)
{
	return bt_disable();
}

static ZTEST(gap_async_disable, test_every_stage)
{
	ARRAY_FOR_EACH(stages, i) {
		int result;

		stage_enter(i);
		call_start(0U, disable);
		zexpect_false(call_has_returned(0U), "Stage %zu", i);
		/* No operation is accepted, and the ones that were stay what they are */
		zexpect_equal(bt_le_scan_stop_async(BT_DEV_DEFAULT, &spare_op.op), -EHOSTDOWN,
			      "Stage %zu", i);
		ctlr_release();
		zexpect_ok(call_wait(0U), "Stage %zu", i);

		/* Everything has completed when the call returns */
		zexpect_ok(k_sem_take(&op.done, K_NO_WAIT), "Stage %zu", i);
		zexpect_ok(k_sem_take(&queued_op.done, K_NO_WAIT), "Stage %zu", i);
		result = op.result;
		zexpect_true(result == 0 || result == -EHOSTDOWN, "Stage %zu: %d", i, result);
		zexpect_equal(queued_op.result, -EHOSTDOWN, "Stage %zu", i);
		zexpect_true(sys_slist_is_empty(&bt_dev.async.ops), "Stage %zu", i);

		zexpect_equal(stages[i].submit(), -EHOSTDOWN, "Stage %zu", i);

		/* Nothing is left of it: the same works after the next enable */
		zassert_ok(bt_enable(NULL));
		settle();
		if (stages[i].before != NULL) {
			zassert_ok(stages[i].before());
		}

		k_sem_reset(&op.done);
		zassert_ok(stages[i].submit(), "Stage %zu", i);
		zexpect_ok(test_op_wait(&op), "Stage %zu", i);
	}
}

/* The controller does not respond any more. That is a result: the operations complete after the
 * command deadline.
 */
static ZTEST(gap_async_disable, test_every_stage_silent)
{
	ARRAY_FOR_EACH(stages, i) {
		stage_enter(i);
		(void)k_sleep(HCI_CMD_TIMEOUT);
		(void)k_sleep(K_SECONDS(1));

		zexpect_ok(k_sem_take(&op.done, K_NO_WAIT), "Stage %zu", i);
		zexpect_ok(k_sem_take(&queued_op.done, K_NO_WAIT), "Stage %zu", i);
		zexpect_equal(op.result, -EHOSTDOWN, "Stage %zu: %d", i, op.result);
		zexpect_equal(queued_op.result, -EHOSTDOWN, "Stage %zu", i);
		zexpect_equal(stages[i].submit(), -EHOSTDOWN, "Stage %zu", i);

		ctlr_release();
		settle();
	}
}

/* The driver does not send the command */
static ZTEST(gap_async_disable, test_every_stage_send_fails)
{
	ARRAY_FOR_EACH(stages, i) {
		zassert_ok(bt_disable());
		zassert_ok(bt_enable(NULL));
		settle();
		ctlr_le_reset();
		if (stages[i].before != NULL) {
			zassert_ok(stages[i].before());
		}

		k_sem_reset(&op.done);
		ctlr_send_fail(stages[i].cmd);
		zassert_ok(stages[i].submit());
		zexpect_equal(test_op_wait(&op), -EIO, "Stage %zu: %d", i, op.result);
	}
}

static int disabled_result;

static void disable_then(struct test_op *test)
{
	ARG_UNUSED(test);

	disabled_result = bt_disable();
	events_add("disabled");
}

/* From the callback of an operation, with others behind it: these complete after that callback has
 * returned
 */
static ZTEST(gap_async_disable, test_from_callback)
{
	disabled_result = -EINPROGRESS;
	op.then = disable_then;
	k_sched_lock();
	zassert_ok(scan_start());
	zassert_ok(bt_le_scan_stop_async(BT_DEV_DEFAULT, &queued_op.op));
	k_sched_unlock();
	settle();
	op.then = NULL;
	zexpect_ok(disabled_result);
	zexpect_true(test_op_wait(&queued_op) == 0 || queued_op.result == -EHOSTDOWN);
	{
		const char *events = events_get();

		zexpect_true(strncmp(events, "op=0 disabled queued=", 21U) == 0, "%s", events);
	}
}
