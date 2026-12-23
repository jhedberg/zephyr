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
TEST_OP_DEFINE(delete_op, "delete");

static struct bt_le_ext_adv *set;

static void before(void *fixture)
{
	set = NULL;
	ops_before(fixture);
}

ZTEST_SUITE(gap_async_set, NULL, NULL, before, ops_after, NULL);

/* The parameters and the address of the new set */
#define CREATE_SET COND_CODE_1(CONFIG_BT_PRIVACY, ("AP:0 R:0"), ("AP:0"))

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
	zassert_ok(bt_le_ext_adv_update_param_async(old, BT_LE_EXT_ADV_NCONN, &param_op.op));
	zassert_ok(create());
	EXPECT_EVENTS("delete=0 data=-EINVAL param=-EINVAL create=0");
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
