/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* The private addresses rotate in the middle of an operation */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"

#include "ops.h"

#define TIMEOUT_S 2U

static void before(void *fixture)
{
	struct bt_le_oob oob;

	ops_before(fixture);
	zassert_ok(bt_le_set_rpa_timeout(TIMEOUT_S));
	zassert_ok(bt_le_oob_get_local(BT_ID_DEFAULT, &oob));
	settle();
	(void)ctlr_log();
}

static void after(void *fixture)
{
	(void)bt_le_set_rpa_timeout(CONFIG_BT_RPA_TIMEOUT);
	ops_after(fixture);
}

ZTEST_SUITE(gap_async_rpa, NULL, NULL, before, after, NULL);

TEST_OP_DEFINE(op, "op");
TEST_OP_DEFINE(stop_op, "stop");

static void rotate(void)
{
	(void)k_sleep(K_SECONDS(TIMEOUT_S));
	settle();
}

/* While the scanner is started: it runs with the new address in the end */
static ZTEST(gap_async_rpa, test_scan_start)
{
	static const char *const cmds[] = {"SP", "S1"};

	ARRAY_FOR_EACH(cmds, i) {
		bt_addr_t addr;

		ctlr_hold(cmds[i]);
		zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &op.op));
		ctlr_held_wait();
		bt_addr_copy(&addr, &ctlr.random_addr);
		rotate();
		EXPECT_EVENTS("");
		ctlr_release();
		EXPECT_EVENTS("op=0");
		zexpect_true(ctlr.scanning, "%s", cmds[i]);
		zexpect_false(bt_addr_eq(&addr, &ctlr.random_addr), "%s", cmds[i]);

		zassert_ok(bt_le_scan_stop_async(BT_DEV_DEFAULT, &stop_op.op));
		EXPECT_EVENTS("stop=0");
	}
}

/* The controller refuses the new address, or does not get it: nothing starts with the one that has
 * expired
 */
static ZTEST(gap_async_rpa, test_start_without_new_address)
{
	for (unsigned int fails = 0U; fails < 2U; fails++) {
		bt_addr_t expired;

		bt_addr_copy(&expired, &ctlr.random_addr);
		rotate();
		if (fails == 0U) {
			ctlr_refuse("R", BT_HCI_ERR_CMD_DISALLOWED);
		} else {
			ctlr_send_fail("R");
		}

		zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &op.op));
		zexpect_equal(test_op_wait(&op), (fails == 0U) ? -EACCES : -EIO, "%d", op.result);
		zexpect_false(ctlr.scanning);

		/* The next one has a new address, whoever has asked for that */
		zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &op.op));
		zexpect_ok(test_op_wait(&op));
		zexpect_true(ctlr.scanning);
		zexpect_false(bt_addr_eq(&expired, &ctlr.random_addr), "The expired one is used");
		zassert_ok(bt_le_scan_stop());
		settle();
		(void)events_get();
	}
}

static int oob_get(void)
{
	struct bt_le_oob oob;

	return bt_le_oob_get_local(BT_ID_DEFAULT, &oob);
}

/* A thread asks for a new address while commands are on their way for an operation, and a callback
 * on the Bluetooth workqueue does the same: both are refused, and nothing is held up
 */
static ZTEST(gap_async_rpa, test_rotation_asked_for_twice)
{
	(void)k_sleep(K_SECONDS(1));
	ctlr_hold("SP");
	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &op.op));
	ctlr_held_wait();
	call_start(0U, oob_get);
	zexpect_equal(call_wait(0U), -EBUSY);
	zexpect_equal(call_on_workq(oob_get), -EBUSY);
	ctlr_release();
	EXPECT_EVENTS("op=0");
	zexpect_ok(call_on_workq(oob_get));
}
