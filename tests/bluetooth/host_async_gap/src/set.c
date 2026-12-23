/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* Advertising sets with asynchronous operations */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/decision.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"

#include "ops.h"

TEST_OP_DEFINE(create_op, "create");
TEST_OP_DEFINE(param_op, "param");
TEST_OP_DEFINE(data_op, "data");
TEST_OP_DEFINE(start_op, "start");
TEST_OP_DEFINE(stop_op, "stop");
TEST_OP_DEFINE(delete_op, "delete");

static struct bt_le_ext_adv *set;

static void before(void *fixture)
{
	set = NULL;
	ops_before(fixture);
}

ZTEST_SUITE(gap_async_set, NULL, NULL, before, ops_after, NULL);

/* The address of the new set, and that of its start */
#define CREATE_SET COND_CODE_1(CONFIG_BT_PRIVACY, ("AP:0 R:0"), ("AP:0"))
#define START_SET  "A1:0"

static const uint8_t val[] = {0xaaU, 0xbbU};
static const struct bt_data data[] = {
	BT_DATA(BT_DATA_MANUFACTURER_DATA, val, sizeof(val)),
};

/* Much more than one command can hold, in elements that cross the limits of the commands */
static uint8_t long_val[3][200];
static const struct bt_data long_data[] = {
	BT_DATA(BT_DATA_MANUFACTURER_DATA, long_val[0], sizeof(long_val[0])),
	BT_DATA(BT_DATA_SVC_DATA16, long_val[1], sizeof(long_val[1])),
	BT_DATA(BT_DATA_SVC_DATA32, long_val[2], sizeof(long_val[2])),
};

static int create_with(uint32_t options)
{
	return bt_le_ext_adv_create_async(BT_DEV_DEFAULT,
					  BT_LE_ADV_PARAM(BT_LE_ADV_OPT_EXT_ADV | options,
							  BT_GAP_ADV_FAST_INT_MIN_2,
							  BT_GAP_ADV_FAST_INT_MAX_2, NULL),
					  NULL, &set, &create_op.op);
}

static int create(void)
{
	return create_with(BT_LE_ADV_OPT_CONN);
}

static ZTEST(gap_async_set, test_life)
{
	const struct bt_le_ext_adv_start_param limited = {
		.timeout = 100U,
		.num_events = 5U,
	};

	zassert_ok(create());
	EXPECT_EVENTS("create=0");
	EXPECT_CMDS(CREATE_SET);
	zassert_not_null(set);

	zassert_ok(bt_le_ext_adv_set_data_async(set, data, 1U, NULL, 0U, &data_op.op));
	zassert_ok(bt_le_ext_adv_start_async(set, &limited, &start_op.op));
	EXPECT_EVENTS("data=0 start=0");
	EXPECT_CMDS("AD:0 " START_SET);
	zexpect_true(ctlr.adv[0].enabled);
	zexpect_equal(ctlr.adv[0].duration, 100U);
	zexpect_equal(ctlr.adv[0].max_events, 5U);
	zexpect_equal(ctlr.adv[0].ad.len, sizeof(val) + 2U);

	/* It advertises: these are not possible now */
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	zassert_ok(bt_le_ext_adv_update_param_async(set, BT_LE_EXT_ADV_NCONN, &param_op.op));
	zassert_ok(bt_le_ext_adv_delete_async(set, &delete_op.op));
	EXPECT_EVENTS("start=-EALREADY param=-EINVAL delete=-EINVAL");
	EXPECT_CMDS("");

	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	zassert_ok(bt_le_ext_adv_update_param_async(set, BT_LE_EXT_ADV_NCONN, &param_op.op));
	zassert_ok(bt_le_ext_adv_delete_async(set, &delete_op.op));
	EXPECT_EVENTS("stop=0 param=0 delete=0");
	zexpect_false(ctlr.adv[0].exists);
}

/* Several sets at once, and one more than there are */
static ZTEST(gap_async_set, test_no_set)
{
	static struct test_op ops[CONFIG_BT_EXT_ADV_MAX_ADV_SET + 1U];
	struct bt_le_ext_adv *sets[ARRAY_SIZE(ops)] = { NULL };

	ARRAY_FOR_EACH(ops, i) {
		ops[i] = (struct test_op){
			.op = BT_ASYNC_OP_INIT(test_op_done),
			.name = "x",
		};
		(void)k_sem_init(&ops[i].done, 0U, 1U);
		zassert_ok(bt_le_ext_adv_create_async(BT_DEV_DEFAULT, BT_LE_EXT_ADV_NCONN, NULL,
						      &sets[i], &ops[i].op));
	}

	EXPECT_EVENTS("x=0 x=0 x=0 x=-ENOMEM");
	zexpect_is_null(sets[CONFIG_BT_EXT_ADV_MAX_ADV_SET]);
	zexpect_not_equal(sets[0], sets[1]);
}

/* A set is deleted with operations for it behind that: they find that it is gone, and do not touch
 * a set that has got its place
 */
static ZTEST(gap_async_set, test_deleted)
{
	struct bt_le_ext_adv *old;

	zassert_ok(create());
	EXPECT_EVENTS("create=0");
	(void)ctlr_log();
	old = set;

	zassert_ok(bt_le_ext_adv_delete_async(old, &delete_op.op));
	zassert_ok(bt_le_ext_adv_set_data_async(old, data, 1U, NULL, 0U, &data_op.op));
	zassert_ok(bt_le_ext_adv_start_async(old, NULL, &start_op.op));
	zassert_ok(bt_le_ext_adv_stop_async(old, &stop_op.op));
	zassert_ok(bt_le_ext_adv_update_param_async(old, BT_LE_EXT_ADV_NCONN, &param_op.op));
	zassert_ok(create());
	EXPECT_EVENTS("delete=0 data=-EINVAL start=-EINVAL stop=-EINVAL param=-EINVAL create=0");
	EXPECT_CMDS("AX:0 " CREATE_SET);
	zexpect_false(ctlr.adv[0].enabled);
	zexpect_equal(ctlr.adv[0].ad.len, 0U);
}

/* The data takes several commands. It is the same as from the synchronous function. */
static ZTEST(gap_async_set, test_fragments)
{
	static uint8_t expected[BT_GAP_ADV_MAX_EXT_ADV_DATA_LEN];
	uint16_t len;

	ARRAY_FOR_EACH(long_val, i) {
		for (size_t j = 0U; j < sizeof(long_val[i]); j++) {
			long_val[i][j] = (uint8_t)(i * 7U + j);
		}
	}

	zassert_ok(create_with(BT_LE_ADV_OPT_NONE));
	EXPECT_EVENTS("create=0");
	zassert_ok(bt_le_ext_adv_set_data(set, long_data, ARRAY_SIZE(long_data), NULL, 0U));
	len = ctlr.adv[0].ad.len;
	zassert_equal(len, 3U * (sizeof(long_val[0]) + 2U));
	(void)memcpy(expected, ctlr.adv[0].ad.val, len);
	ctlr.adv[0].ad.len = 0U;
	(void)ctlr_log();

	zassert_ok(bt_le_ext_adv_set_data_async(set, long_data, ARRAY_SIZE(long_data), NULL, 0U,
						&data_op.op));
	EXPECT_EVENTS("data=0");
	EXPECT_CMDS("AD:0 AD:0 AD:0");
	zexpect_equal(ctlr.adv[0].ad.len, len);
	zexpect_mem_equal(ctlr.adv[0].ad.val, expected, len);

	/* The second one is refused, and what follows starts from the beginning */
	ctlr_hold("AD:0");
	zassert_ok(bt_le_ext_adv_set_data_async(set, long_data, ARRAY_SIZE(long_data), NULL, 0U,
						&data_op.op));
	ctlr_held_wait();
	ctlr_refuse("AD:0", BT_HCI_ERR_CMD_DISALLOWED);
	ctlr_release();
	EXPECT_EVENTS("data=-EACCES");
	EXPECT_CMDS("AD:0 AD:0");

	zassert_ok(bt_le_ext_adv_set_data_async(set, long_data, ARRAY_SIZE(long_data), NULL, 0U,
						&data_op.op));
	EXPECT_EVENTS("data=0");
	zexpect_mem_equal(ctlr.adv[0].ad.val, expected, len);

	/* Not while the set advertises */
	zassert_ok(bt_le_ext_adv_start(set, NULL));
	zassert_ok(bt_le_ext_adv_set_data_async(set, long_data, ARRAY_SIZE(long_data), NULL, 0U,
						&data_op.op));
	EXPECT_EVENTS("data=-EAGAIN");
}

/* The data that the type of the set does not have, and more than the controller can hold */
static ZTEST(gap_async_set, test_data_refused)
{
	static const struct bt_data too_long[] = {
		BT_DATA(BT_DATA_MANUFACTURER_DATA, long_val[0], sizeof(long_val[0])),
		BT_DATA(BT_DATA_MANUFACTURER_DATA, long_val[1], sizeof(long_val[1])),
	};

	zassert_ok(create());
	EXPECT_EVENTS("create=0");
	zassert_ok(bt_le_ext_adv_set_data_async(set, NULL, 0U, data, 1U, &data_op.op));
	EXPECT_EVENTS("data=-ENOTSUP");

	bt_dev.le.max_adv_data_len = 300U;
	zassert_ok(bt_le_ext_adv_set_data_async(set, too_long, ARRAY_SIZE(too_long), NULL, 0U,
						&data_op.op));
	EXPECT_EVENTS("data=-EDOM");
}

/* The controller refuses each of the commands in turn */
static ZTEST(gap_async_set, test_refused)
{
	ctlr_refuse("AP:0", BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(create());
	EXPECT_EVENTS("create=-EACCES");
	zexpect_is_null(set);

	if (IS_ENABLED(CONFIG_BT_PRIVACY)) {
		ctlr_refuse("R:0", BT_HCI_ERR_CMD_DISALLOWED);
		zassert_ok(create());
		EXPECT_EVENTS("create=-EACCES");
		zexpect_is_null(set);
	}

	zassert_ok(create());
	EXPECT_EVENTS("create=0");
	zassert_not_null(set);

	ctlr_refuse("A1:0", BT_HCI_ERR_CONN_LIMIT_EXCEEDED);
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	EXPECT_EVENTS("start=-ECONNREFUSED");
	zexpect_false(ctlr.adv[0].enabled);
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	EXPECT_EVENTS("start=0");

	ctlr_refuse("A0:0", BT_HCI_ERR_HW_FAILURE);
	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	EXPECT_EVENTS("stop=-EIO");

	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	EXPECT_EVENTS("stop=0");
	zexpect_false(ctlr.adv[0].enabled);

	ctlr_refuse("AX:0", BT_HCI_ERR_CMD_DISALLOWED);
	zassert_ok(bt_le_ext_adv_delete_async(set, &delete_op.op));
	zassert_ok(bt_le_ext_adv_delete_async(set, &stop_op.op));
	EXPECT_EVENTS("delete=-EACCES stop=0");
}

/* The set ends by itself while the operation that stops it is on its way */
static ZTEST(gap_async_set, test_ends_meanwhile)
{
	const struct bt_le_ext_adv_start_param limited = {
		.timeout = 100U,
	};

	zassert_ok(create_with(BT_LE_ADV_OPT_NONE));
	zassert_ok(test_op_wait(&create_op));
	zassert_ok(bt_le_ext_adv_start_async(set, &limited, &start_op.op));
	EXPECT_EVENTS("create=0 start=0");

	k_sched_lock();
	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	ctlr_adv_timeout(0U);
	k_sched_unlock();
	EXPECT_EVENTS("stop=0");
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	EXPECT_EVENTS("start=0");
	zexpect_true(ctlr.adv[0].enabled);
}

/* The set has ended by itself, and the Host has not handled that yet when it is stopped and started
 * again: it is the first run that has ended
 */
static ZTEST(gap_async_set, test_end_before_response)
{
	zassert_ok(create_with(BT_LE_ADV_OPT_NONE));
	zassert_ok(test_op_wait(&create_op));
	zassert_ok(bt_le_ext_adv_start_async(set, BT_LE_EXT_ADV_START_PARAM(100, 0),
					     &start_op.op));
	EXPECT_EVENTS("create=0 start=0");

	ctlr_hold("A0:0");
	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	ctlr_held_wait();
	workq_hold();
	/* The Bluetooth workqueue handles one at a time, with other work in between */
	for (unsigned int i = 0U; i < 4U; i++) {
		ctlr_report_legacy(&test_peer);
	}
	ctlr_adv_timeout(0U);
	ctlr_release();
	workq_release();
	EXPECT_EVENTS("stop=0 start=0");
	zexpect_true(ctlr.adv[0].enabled);

	/* The Host knows that it is started */
	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	EXPECT_EVENTS("stop=0");
	zexpect_false(ctlr.adv[0].enabled);
}

/* A cancel keeps a set from being started until the controller has been told to. It is too late for
 * the other operations once they have started.
 */
static ZTEST(gap_async_set, test_cancel)
{
	ctlr_hold("AP:0");
	zassert_ok(create());
	ctlr_held_wait();
	bt_async_cancel(&create_op.op);
	EXPECT_EVENTS("");
	ctlr_release();
	EXPECT_EVENTS("create=0");
	zassert_not_null(set);

	ctlr_hold("AD:0");
	zassert_ok(bt_le_ext_adv_set_data_async(set, data, 1U, NULL, 0U, &data_op.op));
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	ctlr_held_wait();
	bt_async_cancel(&start_op.op);
	bt_async_cancel(&data_op.op);
	ctlr_release();
	EXPECT_EVENTS("start=-ECANCELED data=0");
	zexpect_false(ctlr.adv[0].enabled);

	/* It has had its address with its parameters. The next time, it gets a new one. */
	(void)ctlr_log();
	zassert_ok(bt_le_ext_adv_update_param_async(set, BT_LE_EXT_ADV_NCONN, &param_op.op));
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	EXPECT_EVENTS("param=0 start=0 stop=0");
	EXPECT_CMDS(COND_CODE_1(CONFIG_BT_PRIVACY, ("AP:0 A1:0 A0:0"), ("R:0 AP:0 A1:0 A0:0")));

	if (!IS_ENABLED(CONFIG_BT_PRIVACY)) {
		ctlr_hold("R:0");
		zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
		ctlr_held_wait();
		bt_async_cancel(&start_op.op);
		ctlr_release();
		EXPECT_EVENTS("start=-ECANCELED");
		EXPECT_CMDS("R:0");
	}

	ctlr_hold("A1:0");
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	ctlr_held_wait();
	bt_async_cancel(&start_op.op);
	ctlr_release();
	EXPECT_EVENTS("start=0");
	zexpect_true(ctlr.adv[0].enabled);
}

static struct bt_le_ext_adv *lost_set;

static int sync_delete(void)
{
	return bt_le_ext_adv_delete(lost_set);
}

static int sync_set_stop(void)
{
	return bt_le_ext_adv_stop(lost_set);
}

static int sync_set_data(void)
{
	return bt_le_ext_adv_set_data(lost_set, data, ARRAY_SIZE(data), NULL, 0U);
}

static int sync_set_start(void)
{
	return bt_le_ext_adv_start(lost_set, BT_LE_EXT_ADV_START_DEFAULT);
}

/* An operation has the set until it completes: no synchronous function gets in between */
static ZTEST(gap_async_set, test_sync_during_operation)
{
	int (*const calls[])(void) = {sync_set_data, sync_set_start, sync_delete};

	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_CONN, NULL, &lost_set));
	ctlr_hold("AD:0");
	zassert_ok(bt_le_ext_adv_set_data_async(lost_set, data, ARRAY_SIZE(data), NULL, 0U,
						&data_op.op));
	ctlr_held_wait();
	ARRAY_FOR_EACH(calls, i) {
		zexpect_equal(calls[i](), -EBUSY, "%zu", i);
	}

	ctlr_release();
	EXPECT_EVENTS("data=0");
	ARRAY_FOR_EACH(calls, i) {
		if (calls[i] == sync_delete) {
			zexpect_ok(sync_set_stop());
		}

		zexpect_ok(calls[i](), "%zu", i);
	}
}

/* Nothing waits for the controller on the Bluetooth workqueue, where a synchronous function for the
 * set is refused too
 */
static ZTEST(gap_async_set, test_callbacks_during_operations)
{
	static const char *const cmds[] = {"AP:0", "AD:0", "A1:0", "A0:0", "AX:0"};

	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &lost_set));
	ARRAY_FOR_EACH(cmds, i) {
		ctlr_hold(cmds[i]);
		zassert_ok(bt_le_ext_adv_update_param_async(lost_set, BT_LE_EXT_ADV_NCONN,
							    &param_op.op));
		zassert_ok(bt_le_ext_adv_set_data_async(lost_set, data, ARRAY_SIZE(data), NULL, 0U,
							&data_op.op));
		zassert_ok(bt_le_ext_adv_start_async(lost_set, NULL, &start_op.op));
		zassert_ok(bt_le_ext_adv_stop_async(lost_set, &stop_op.op));
		if (i == ARRAY_SIZE(cmds) - 1U) {
			zassert_ok(bt_le_ext_adv_delete_async(lost_set, &delete_op.op));
		}

		ctlr_held_wait();
		zexpect_equal(call_on_workq(sync_set_stop), -EBUSY, "%s", cmds[i]);
		ctlr_release();
		settle();
	}

	zexpect_ok(delete_op.result);
	zexpect_false(ctlr.adv[0].exists);
}

static struct bt_le_ext_adv *other_set;

static int sync_other_set_start(void)
{
	return bt_le_ext_adv_start(other_set, BT_LE_EXT_ADV_START_DEFAULT);
}

/* A synchronous function for another set is not refused */
static ZTEST(gap_async_set, test_sync_on_other_set)
{
	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &lost_set));
	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &other_set));

	ctlr_hold("A1:0");
	zassert_ok(bt_le_ext_adv_start_async(lost_set, NULL, &start_op.op));
	ctlr_held_wait();
	call_start(0U, sync_other_set_start);
	settle();
	ctlr_release();
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("start=0");
	zexpect_true(ctlr.adv[0].enabled && ctlr.adv[1].enabled);
}

/* A thread is in the middle of a synchronous function: an operation for the same set waits until
 * that has returned, and the ones behind it keep their places
 */
static ZTEST(gap_async_set, test_during_sync)
{
	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &lost_set));
	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &other_set));

	ctlr_hold("A1:0");
	call_start(0U, sync_set_start);
	ctlr_held_wait();
	zassert_ok(bt_le_ext_adv_stop_async(lost_set, &stop_op.op));
	zassert_ok(bt_le_ext_adv_start_async(other_set, NULL, &start_op.op));
	EXPECT_EVENTS("");
	(void)ctlr_log();
	ctlr_release();
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("stop=0 start=0");
	EXPECT_CMDS("A0:0 A1:1");
}

static void set_sent(struct bt_le_ext_adv *adv, struct bt_le_ext_adv_sent_info *info)
{
	ARGS_UNUSED(adv, info);

	events_add("S");
}

/* The set has ended as soon as the controller has responded to its start */
static ZTEST(gap_async_set, test_sent_behind_start)
{
	static const struct bt_le_ext_adv_cb cb = { .sent = set_sent };

	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, &cb, &lost_set));
	ctlr_hold("A1:0");
	zassert_ok(bt_le_ext_adv_start_async(lost_set, BT_LE_EXT_ADV_START_PARAM(100, 0),
					     &start_op.op));
	ctlr_held_wait();
	k_sched_lock();
	ctlr_release();
	ctlr_adv_timeout(0U);
	k_sched_unlock();
	EXPECT_EVENTS("start=0 S");
	zassert_ok(bt_le_ext_adv_delete(lost_set));
}

#if defined(CONFIG_BT_DECISION_BASED_ADV_FILTERING)
/* It has a tag that belongs to the address: the operation has no command for that of a new one */
static ZTEST(gap_async_set, test_decision_data)
{
	static const uint8_t key[BT_LE_DECISION_KEY_SIZE];

	zassert_ok(create_with(BT_LE_ADV_OPT_DECISION_PDUS));
	EXPECT_EVENTS("create=0");
	zassert_ok(bt_le_ext_adv_set_decision_data(set, &(struct bt_le_decision_data){.key = key}));
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	zassert_ok(bt_le_ext_adv_stop_async(set, &stop_op.op));
	EXPECT_EVENTS("start=0 stop=0");

	(void)k_sleep(K_SECONDS(CONFIG_BT_RPA_TIMEOUT));
	settle();
	(void)ctlr_log();
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	EXPECT_EVENTS("start=-ENOTSUP");
	EXPECT_CMDS("");
	zexpect_ok(bt_le_ext_adv_start(set, NULL));
	zexpect_ok(bt_le_ext_adv_stop(set));

	/* It gets the next address with its parameters, and the tag is still the old one */
	(void)k_sleep(K_SECONDS(CONFIG_BT_RPA_TIMEOUT));
	zassert_ok(bt_le_ext_adv_update_param_async(
		set,
		BT_LE_ADV_PARAM(BT_LE_ADV_OPT_EXT_ADV | BT_LE_ADV_OPT_DECISION_PDUS,
				BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, NULL),
		&param_op.op));
	zassert_ok(bt_le_ext_adv_start_async(set, NULL, &start_op.op));
	EXPECT_EVENTS("param=0 start=-ENOTSUP");
	zexpect_ok(bt_le_ext_adv_start(set, NULL));
}
#endif /* CONFIG_BT_DECISION_BASED_ADV_FILTERING */
