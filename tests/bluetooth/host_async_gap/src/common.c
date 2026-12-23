/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"

#include "common.h"
#include "ctlr.h"
#include "ctlr_le.h"

#define CALLERS           3U
#define CALLER_STACK_SIZE 4096U
/* Below the test thread, which is cooperative: a caller runs while the test waits */
#define CALLER_PRIO       K_PRIO_PREEMPT(1)

static K_THREAD_STACK_ARRAY_DEFINE(caller_stacks, CALLERS, CALLER_STACK_SIZE);

static struct {
	struct k_thread thread;
	bool started;
	bool returned;
	int ret;
} callers[CALLERS];

void settle(void)
{
	/* No time passes on native_sim while a thread runs, so a sleep of one
	 * tick returns only once every thread that was ready waits
	 */
	(void)k_sleep(K_TICKS(1));
}

static void caller_entry(void *p1, void *p2, void *p3)
{
	unsigned int idx = POINTER_TO_UINT(p1);
	call_fn_t fn = (call_fn_t)p2;

	ARG_UNUSED(p3);

	callers[idx].ret = fn();
	callers[idx].returned = true;
}

void call_start(unsigned int idx, call_fn_t fn)
{
	callers[idx].returned = false;
	callers[idx].started = true;
	(void)k_thread_create(&callers[idx].thread, caller_stacks[idx],
			      K_THREAD_STACK_SIZEOF(caller_stacks[idx]), caller_entry,
			      UINT_TO_POINTER(idx), (void *)fn, NULL, CALLER_PRIO, 0, K_NO_WAIT);
}

bool call_has_returned(unsigned int idx)
{
	settle();

	return callers[idx].returned;
}

int call_wait(unsigned int idx)
{
	zassert_ok(k_thread_join(&callers[idx].thread, K_SECONDS(1)), "Caller %u is stuck", idx);
	callers[idx].started = false;

	return callers[idx].ret;
}

static K_SEM_DEFINE(workq_sem, 0, 1);
static call_fn_t workq_fn;
static int workq_ret;

static void workq_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	workq_ret = workq_fn();
	k_sem_give(&workq_sem);
}

static K_WORK_DEFINE(workq_work, workq_handler);

int call_on_workq(call_fn_t fn)
{
	struct k_work_sync sync;

	workq_fn = fn;
	zassert_true(bt_work_submit(&workq_work) >= 0, "Submitting work failed");
	zassert_ok(k_sem_take(&workq_sem, K_SECONDS(1)), "The Bluetooth workqueue is stuck");
	(void)k_work_flush(&workq_work, &sync);

	return workq_ret;
}

static K_SEM_DEFINE(hold_sem, 0, 1);

static void hold_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)k_sem_take(&hold_sem, K_FOREVER);
}

static K_WORK_DEFINE(hold_work, hold_handler);

void workq_hold(void)
{
	zassert_true(bt_work_submit(&hold_work) >= 0, "Submitting work failed");
	settle();
}

void workq_release(void)
{
	settle();
	k_sem_give(&hold_sem);
	settle();
}

void common_before(void *fixture)
{
	ARG_UNUSED(fixture);

	ctlr_reset();
	/* See ctlr_disconnect() */
	ctlr_hold_disconn(true);
	ctlr_le_reset();
	zassert_ok(bt_enable(NULL), "Bluetooth init failed");
	settle();
	ctlr_le_reset();
}

void common_after(void *fixture)
{
	unsigned int disallowed = ctlr.disallowed;

	ARG_UNUSED(fixture);

	ctlr_le_reset();
	ctlr_has_public_addr = true;
	ctlr_release();
	(void)bt_disable();

	ARRAY_FOR_EACH(callers, idx) {
		if (callers[idx].started) {
			(void)k_thread_join(&callers[idx].thread, K_SECONDS(1));
			callers[idx].started = false;
		}
	}

	zassert_equal(disallowed, 0U, "The controller had to refuse %u commands", disallowed);
}
