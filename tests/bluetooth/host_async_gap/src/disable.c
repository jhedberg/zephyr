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
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"

#include "ops.h"

static struct bt_conn *conn;

static void after(void *fixture)
{
	if (conn != NULL) {
		bt_conn_unref(conn);
		conn = NULL;
	}

	ops_after(fixture);
}

ZTEST_SUITE(gap_async_disable, NULL, NULL, ops_before, after, NULL);

TEST_OP_DEFINE(op, "op");
TEST_OP_DEFINE(queued_op, "queued");
TEST_OP_DEFINE(spare_op, "spare");

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
};

static int scan_start(void)
{
	return bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &op.op);
}

static int scan_stop(void)
{
	return bt_le_scan_stop_async(BT_DEV_DEFAULT, &op.op);
}

static int adv_start(void)
{
	return bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad),
				     NULL, 0U, &op.op);
}

static int adv_stop(void)
{
	return bt_le_adv_stop_async(BT_DEV_DEFAULT, &op.op);
}

static int connect(void)
{
	return bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
					BT_LE_CONN_PARAM_DEFAULT, &conn, &op.op);
}

static int connect_and_cancel(void)
{
	int err = connect();

	if (err == 0) {
		settle();
		bt_async_cancel(&op.op);
	}

	return err;
}

static int scan_first(void)
{
	return bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL);
}

static int adv_first(void)
{
	return bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), NULL, 0U);
}

#define A(_cmd) COND_CODE_1(CONFIG_BT_EXT_ADV, (_cmd ":0"), (_cmd))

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
	{A("AP"), NULL, adv_start},
	{A("AD"), NULL, adv_start},
	{A("AS"), NULL, adv_start},
	{A("A1"), NULL, adv_start},
	{A("A0"), adv_first, adv_stop},
#if defined(CONFIG_BT_PRIVACY)
	{"R", NULL, connect},
#endif /* CONFIG_BT_PRIVACY */
	{"I", NULL, connect},
	{"IC", NULL, connect_and_cancel},
};

/* What the operation of the stage completes with when the controller does what it is asked for */
static int stage_result(size_t i)
{
	settle();
	if (stages[i].submit == connect) {
		ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	} else if (stages[i].submit == connect_and_cancel) {
		ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	} else {
		/* It completes with its commands */
	}

	return test_op_wait(&op);
}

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

static void conn_put(void)
{
	if (conn != NULL) {
		bt_conn_unref(conn);
		conn = NULL;
	}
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
		zexpect_true(result == 0 || conn == NULL, "Stage %zu", i);

		conn_put();
		zexpect_equal(stages[i].submit(), -EHOSTDOWN, "Stage %zu", i);

		/* Nothing is left of it: the same works after the next enable */
		zassert_ok(bt_enable(NULL));
		settle();
		if (stages[i].before != NULL) {
			zassert_ok(stages[i].before());
		}

		k_sem_reset(&op.done);
		zassert_ok(stages[i].submit(), "Stage %zu", i);
		zexpect_equal(stage_result(i),
			      (stages[i].submit == connect_and_cancel) ? -ECANCELED : 0,
			      "Stage %zu", i);
		conn_put();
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
		conn_put();
		zexpect_equal(stages[i].submit(), -EHOSTDOWN, "Stage %zu", i);

		ctlr_release();
		settle();
	}
}

/* The driver does not send the command. The one that ends an attempt is sent again, see
 * gap_async_connect.
 */
static ZTEST(gap_async_disable, test_every_stage_send_fails)
{
	ARRAY_FOR_EACH(stages, i) {
		if (stages[i].submit == connect_and_cancel) {
			continue;
		}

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
		conn_put();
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

/* An attempt to connect ends with that, and does not count as given up by somebody */
static ZTEST(gap_async_disable, test_from_callback_during_attempt)
{
	struct bt_conn *conn = NULL;

	k_sem_reset(&queued_op.done);
	zassert_ok(bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, BT_CONN_LE_CREATE_CONN,
					    BT_LE_CONN_PARAM_DEFAULT, &conn, &queued_op.op));
	settle();
	zassert_true(ctlr.initiating);

	disabled_result = -EINPROGRESS;
	op.then = disable_then;
	zassert_ok(bt_le_scan_stop_async(BT_DEV_DEFAULT, &op.op));
	settle();
	op.then = NULL;
	zexpect_ok(disabled_result);
	zexpect_equal(test_op_wait(&queued_op), -EHOSTDOWN);
	zexpect_is_null(conn);
}
