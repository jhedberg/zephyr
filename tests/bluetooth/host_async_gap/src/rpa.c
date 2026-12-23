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

static struct bt_conn *conn;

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
	if (conn != NULL) {
		bt_conn_unref(conn);
		conn = NULL;
	}

	ops_after(fixture);
}

ZTEST_SUITE(gap_async_rpa, NULL, NULL, before, after, NULL);

TEST_OP_DEFINE(op, "op");
TEST_OP_DEFINE(stop_op, "stop");
TEST_OP_DEFINE(second_op, "second");

/* An attempt to connect that lasts for several addresses */
static int connect(void)
{
	struct bt_conn_le_create_param param = *BT_CONN_LE_CREATE_CONN;

	param.timeout = 10U * TIMEOUT_S * 100U;

	return bt_conn_le_connect_async(BT_DEV_DEFAULT, &test_peer, &param,
					BT_LE_CONN_PARAM_DEFAULT, &conn, &op.op);
}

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

#if defined(CONFIG_BT_EXT_ADV)
#define ADV_ADDR "R:0"
#define ADV_ADDR_OF_CTLR (&ctlr.adv[0].addr)
#else
#define ADV_ADDR "R"
#define ADV_ADDR_OF_CTLR (&ctlr.random_addr)
#endif /* CONFIG_BT_EXT_ADV */

static int scan_start(void)
{
	return bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, &op.op);
}

static int adv_start(void)
{
	return bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, NULL, 0U, NULL, 0U, &op.op);
}

/* The controller refuses the new address, or does not get it: nothing starts with the one that has
 * expired
 */
static ZTEST(gap_async_rpa, test_start_without_new_address)
{
	static const struct {
		const char *cmd;
		int (*start)(void);
	} starts[] = {
		{"R", scan_start},
		{ADV_ADDR, adv_start},
	};

	ARRAY_FOR_EACH_PTR(starts, s) {
		for (unsigned int fails = 0U; fails < 2U; fails++) {
			const bt_addr_t *const addr = (s->start == adv_start) ? ADV_ADDR_OF_CTLR
									     : &ctlr.random_addr;
			bt_addr_t expired;

			bt_addr_copy(&expired, addr);
			rotate();
			if (fails == 0U) {
				ctlr_refuse(s->cmd, BT_HCI_ERR_CMD_DISALLOWED);
			} else {
				ctlr_send_fail(s->cmd);
			}

			zassert_ok(s->start());
			zexpect_equal(test_op_wait(&op), (fails == 0U) ? -EACCES : -EIO, "%s: %d",
				      s->cmd, op.result);
			zexpect_false(ctlr.scanning || ctlr.adv[0].enabled);

			/* The next one has a new address, whoever has asked for that */
			zassert_ok(s->start());
			settle();
			zexpect_true(ctlr.scanning || ctlr.adv[0].enabled);
			zexpect_false(bt_addr_eq(&expired, addr), "The expired address is used");
			zassert_ok(bt_le_scan_stop());
			zassert_ok(bt_le_adv_stop());
			settle();
			(void)events_get();
		}
	}
}

/* Before the controller has responded to the command that creates the connection: the creation goes
 * on with the address that it has
 */
static ZTEST(gap_async_rpa, test_connect_with_response_held)
{
	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	rotate();
	ctlr_release();
	EXPECT_EVENTS("");
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("op=0 C=0");
}

static int oob_get(void)
{
	struct bt_le_oob oob;

	return bt_le_oob_get_local(BT_ID_DEFAULT, &oob);
}

/* While the controller looks for the peer: the creation is paused and goes on with the new address,
 * which the application is not told
 */
static ZTEST(gap_async_rpa, test_connect)
{
	bt_addr_t addr;

	zassert_ok(connect());
	settle();
	bt_addr_copy(&addr, &ctlr.random_addr);
	(void)ctlr_log();

	rotate();
	EXPECT_CMDS("IC R");
	/* Nothing waits for the controller on the Bluetooth workqueue for that */
	ctlr_hold("I");
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	ctlr_held_wait();
	zexpect_equal(call_on_workq(oob_get), -EBUSY);
	ctlr_release();
	EXPECT_EVENTS("");
	EXPECT_CMDS("I");
	zexpect_false(bt_addr_eq(&addr, &ctlr.random_addr));

	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("op=0 C=0");
}

/* The address changes as soon as the commands of an attempt are through, and the next attempt is
 * submitted behind it. The controller has given the first one up by then, but that goes on.
 */
static ZTEST(gap_async_rpa, test_second_behind_rotation)
{
	const bt_addr_le_t addr = {
		.type = BT_ADDR_LE_RANDOM,
		.a.val = {0x11U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
	};
	struct bt_conn *second_conn = NULL;

	ctlr_hold("I");
	zassert_ok(connect());
	ctlr_held_wait();
	rotate();
	zassert_ok(bt_conn_le_connect_async(BT_DEV_DEFAULT, &addr, BT_CONN_LE_CREATE_CONN,
					    BT_LE_CONN_PARAM_DEFAULT, &second_conn,
					    &second_op.op));
	ctlr_release();
	EXPECT_EVENTS("second=-EALREADY");
	zexpect_false(ctlr.initiating);

	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	settle();
	zexpect_true(ctlr.initiating);
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("op=0 C=0");
}

/* The creation is given up while it is paused */
static ZTEST(gap_async_rpa, test_cancel_while_paused)
{
	zassert_ok(connect());
	settle();
	(void)ctlr_log();
	rotate();
	EXPECT_CMDS("IC R");

	/* The Host does not know that there is nothing to cancel any more, and is refused */
	bt_async_cancel(&op.op);
	EXPECT_EVENTS("");
	EXPECT_CMDS("IC");
	ctlr.disallowed = 0U;
	ctlr_initiator_end(BT_HCI_ERR_UNKNOWN_CONN_ID);
	EXPECT_EVENTS("op=-ECANCELED");
	EXPECT_CMDS("");
	zexpect_false(ctlr.initiating);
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

#if defined(CONFIG_BT_EXT_ADV)
TEST_OP_DEFINE(data_op, "data");

static uint8_t val[] = {0x01U};
static const struct bt_data data[] = {
	BT_DATA(BT_DATA_MANUFACTURER_DATA, val, sizeof(val)),
};

/* What the callback for the end of an address does */
static void (*on_expired)(struct bt_le_ext_adv *adv);

static bool expired(struct bt_le_ext_adv *adv)
{
	if (on_expired != NULL) {
		on_expired(adv);
	}

	return true;
}

static void set_data(struct bt_le_ext_adv *adv)
{
	zexpect_ok(bt_le_ext_adv_set_data(adv, data, ARRAY_SIZE(data), NULL, 0U));
}

static void set_data_async(struct bt_le_ext_adv *adv)
{
	zexpect_ok(bt_le_ext_adv_set_data_async(adv, data, ARRAY_SIZE(data), NULL, 0U,
						&data_op.op));
}

static void do_connect(struct bt_le_ext_adv *adv)
{
	ARG_UNUSED(adv);

	/* Creating the connection ends that address as well */
	on_expired = NULL;
	zexpect_ok(connect());
}

static void set_start(void (*fn)(struct bt_le_ext_adv *adv))
{
	static const struct bt_le_ext_adv_cb cb = {
		.rpa_expired = expired,
	};
	struct bt_le_ext_adv *adv = NULL;

	on_expired = fn;
	zassert_ok(bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, &cb, &adv));
	zassert_ok(bt_le_ext_adv_start(adv, NULL));
	settle();
	(void)ctlr_log();
}

/* Data for the new address is there before the set runs with that if the synchronous function sets
 * it. An operation is carried out after the rotation, whichever thread that is in.
 */
static ZTEST(gap_async_rpa, test_data_in_rpa_expired)
{
	set_start(set_data);
	rotate();
	EXPECT_CMDS("A0:0 AD:0 R R:0 A1:0");

	on_expired = set_data_async;
	rotate();
	EXPECT_EVENTS("data=0");
	EXPECT_CMDS("A0:0 R R:0 A1:0 AD:0");

	call_start(0U, oob_get);
	zexpect_ok(call_wait(0U));
	EXPECT_EVENTS("data=0");
	EXPECT_CMDS("A0:0 R R:0 A1:0 AD:0");
}

/* That needs a new address as well, unless it comes after the rotation */
static ZTEST(gap_async_rpa, test_connect_in_rpa_expired)
{
	set_start(do_connect);
	rotate();
	EXPECT_EVENTS("");
	zassert_true(ctlr.initiating);
	ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	EXPECT_EVENTS("op=0 C=0");
}

/* A new address is refused while an operation creates a set as well */
static ZTEST(gap_async_rpa, test_rotation_asked_for_during_create)
{
	struct bt_le_ext_adv *adv = NULL;

	ctlr_hold("AP:0");
	zassert_ok(bt_le_ext_adv_create_async(BT_DEV_DEFAULT, BT_LE_EXT_ADV_NCONN, NULL, &adv,
					      &op.op));
	ctlr_held_wait();
	call_start(0U, oob_get);
	zexpect_equal(call_wait(0U), -EBUSY);
	ctlr_release();
	EXPECT_EVENTS("op=0");
	zexpect_ok(oob_get());
}

/* A set that is started, stopped and deleted while the rotation has it paused */
static ZTEST(gap_async_rpa, test_set_while_paused)
{
	struct bt_le_ext_adv *adv = NULL;

	zassert_ok(bt_le_ext_adv_create_async(BT_DEV_DEFAULT, BT_LE_EXT_ADV_NCONN, NULL, &adv,
					      &op.op));
	zassert_ok(test_op_wait(&op));
	zassert_ok(bt_le_ext_adv_start_async(adv, NULL, &op.op));
	zassert_ok(test_op_wait(&op));
	(void)events_get();

	ctlr_hold("A0:0");
	rotate();
	ctlr_held_wait();
	zassert_ok(bt_le_ext_adv_stop_async(adv, &stop_op.op));
	zassert_ok(bt_le_ext_adv_delete_async(adv, &op.op));
	EXPECT_EVENTS("");
	ctlr_release();
	EXPECT_EVENTS("stop=0 op=0");
	zexpect_false(ctlr.adv[0].exists);
}
#endif /* CONFIG_BT_EXT_ADV */
