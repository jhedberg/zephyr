/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* The legacy advertiser with asynchronous operations */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "conn_internal.h"
#include "hci_core.h"

#include "ops.h"

ZTEST_SUITE(gap_async_adv, NULL, NULL, ops_before, ops_after, NULL);

TEST_OP_DEFINE(start_op, "start");
TEST_OP_DEFINE(stop_op, "stop");
TEST_OP_DEFINE(again_op, "again");
TEST_OP_DEFINE(update_op, "update");

/* The Host sends the commands for sets with the handle behind them */
#define A(_cmd) COND_CODE_1(CONFIG_BT_EXT_ADV, (_cmd ":0"), (_cmd))

#define START_CONN                                                                                 \
	COND_CODE_1(CONFIG_BT_EXT_ADV,                                                             \
		    (COND_CODE_1(CONFIG_BT_PRIVACY, ("R AP:0 R:0 AD:0 AS:0 A1:0"),                 \
				 ("AP:0 AD:0 AS:0 A1:0"))),                                        \
		    (COND_CODE_1(CONFIG_BT_PRIVACY, ("R AP AD AS A1"), ("AP AD AS A1"))))

static const uint8_t ad_flags[] = {BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR};
static const struct bt_data ad[] = {
	BT_DATA(BT_DATA_FLAGS, ad_flags, sizeof(ad_flags)),
};
static const struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, "name", 4U),
};

static int start(void)
{
	return bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), sd,
				     ARRAY_SIZE(sd), &start_op.op);
}

static int start_nconn(void)
{
	return bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, ad, ARRAY_SIZE(ad), NULL, 0U,
				     &again_op.op);
}

static int stop(void)
{
	return bt_le_adv_stop_async(BT_DEV_DEFAULT, &stop_op.op);
}

static ZTEST(gap_async_adv, test_start_stop)
{
	static const uint8_t ad_expected[] = {2U, BT_DATA_FLAGS,
					      BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR};
	static const uint8_t sd_expected[] = {5U, BT_DATA_NAME_COMPLETE, 'n', 'a', 'm', 'e'};

	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	EXPECT_CMDS(START_CONN);
	zexpect_true(ctlr.adv[0].enabled);
	zexpect_mem_equal(ctlr.adv[0].ad.val, ad_expected, sizeof(ad_expected));
	zexpect_mem_equal(ctlr.adv[0].sd.val, sd_expected, sizeof(sd_expected));

	zassert_ok(start_nconn());
	EXPECT_EVENTS("again=-EALREADY");
	EXPECT_CMDS("");

	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	EXPECT_CMDS(A("A0"));
	zexpect_false(ctlr.adv[0].enabled);

	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	EXPECT_CMDS("");
}

/* Start, update, stop and start with other parameters, one behind the other */
static ZTEST(gap_async_adv, test_queued)
{
	ctlr_hold(A("AP"));
	zassert_ok(start());
	zassert_ok(bt_le_adv_update_data_async(BT_DEV_DEFAULT, sd, ARRAY_SIZE(sd), NULL, 0U,
					       &update_op.op));
	zassert_ok(stop());
	zassert_ok(bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_CONN_FAST_2, NULL, 0U, NULL, 0U,
					 &again_op.op));
	zexpect_equal(start(), -EBUSY);
	ctlr_held_wait();
	EXPECT_EVENTS("");
	ctlr_release();
	EXPECT_EVENTS("start=0 update=0 stop=0 again=0");
	zexpect_true(ctlr.adv[0].enabled);
}

static __noinline void start_from_stack(void)
{
	bt_addr_le_t peer = test_peer;
	struct bt_le_adv_param param = {
		.id = BT_ID_DEFAULT,
		.options = BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY,
		.interval_min = 0x0123U,
		.interval_max = 0x0456U,
		.peer = &peer,
	};

	zassert_ok(bt_le_adv_start_async(BT_DEV_DEFAULT, &param, NULL, 0U, NULL, 0U, &start_op.op));
	(void)memset(&param, 0xff, sizeof(param));
	(void)memset(&peer, 0xff, sizeof(peer));
	compiler_barrier();
}

/* The parameters and the address of the peer are copied */
static ZTEST(gap_async_adv, test_parameters_copied)
{
	const void *param;

	k_sched_lock();
	start_from_stack();
	k_sched_unlock();

	EXPECT_EVENTS("start=0");
	param = ctlr_param("AP");
	zassert_not_null(param);
	if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
		const struct bt_hci_cp_le_set_ext_adv_param *cp = param;

		zexpect_equal(sys_get_le24(cp->prim_min_interval), 0x0123U);
		zexpect_true(bt_addr_le_eq(&cp->peer_addr, &test_peer));
	} else {
		const struct bt_hci_cp_le_set_adv_param *cp = param;

		zexpect_equal(sys_le16_to_cpu(cp->min_interval), 0x0123U);
		zexpect_true(bt_addr_le_eq(&cp->direct_addr, &test_peer));
	}
}

/* The controller refuses one of the commands: nothing of the start is left */
static ZTEST(gap_async_adv, test_refused)
{
	static const char *const cmds[] = {A("AP"), A("AD"), A("AS"), A("A1")};

	ARRAY_FOR_EACH(cmds, i) {
		zassert_ok(bt_disable());
		zassert_ok(bt_enable(NULL));

		ctlr_refuse(cmds[i], BT_HCI_ERR_CMD_DISALLOWED);
		zassert_ok(start());
		EXPECT_EVENTS("start=-EACCES");
		zexpect_true(ctlr_has_refused(), "%s not sent", cmds[i]);
		zexpect_false(ctlr.adv[0].enabled, "%s: advertising", cmds[i]);

		ctlr_send_fail(cmds[i]);
		zassert_ok(start());
		EXPECT_EVENTS("start=-EIO");

		zassert_ok(start());
		EXPECT_EVENTS("start=0");
		zexpect_true(ctlr.adv[0].enabled, "%s: not advertising", cmds[i]);
	}
}

/* Data that does not fit is found before anything is sent */
static ZTEST(gap_async_adv, test_too_long)
{
	static const uint8_t val[BT_GAP_ADV_MAX_ADV_DATA_LEN];
	static const struct bt_data too_long[] = {
		BT_DATA(BT_DATA_MANUFACTURER_DATA, val, sizeof(val)),
	};

	zassert_ok(bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, too_long, 1U, NULL, 0U,
					 &start_op.op));
	EXPECT_EVENTS("start=-EINVAL");
	EXPECT_CMDS("");

	zexpect_equal(bt_le_adv_start(BT_LE_ADV_NCONN, too_long, 1U, NULL, 0U), -EINVAL);

	zassert_ok(start());
	EXPECT_EVENTS("start=0");
}

static ZTEST(gap_async_adv, test_update_data)
{
	static const uint8_t expected[] = {3U, BT_DATA_MANUFACTURER_DATA, 0xaaU, 0xbbU};
	static const uint8_t val[] = {0xaaU, 0xbbU};
	static const struct bt_data data[] = {
		BT_DATA(BT_DATA_MANUFACTURER_DATA, val, sizeof(val)),
	};
	int err;

	zassert_ok(bt_le_adv_update_data_async(BT_DEV_DEFAULT, data, 1U, NULL, 0U, &update_op.op));
	err = test_op_wait(&update_op);
	zexpect_equal(err, bt_le_adv_update_data(data, 1U, NULL, 0U));
	zexpect_true(err < 0);

	zassert_ok(start());
	zassert_ok(bt_le_adv_update_data_async(BT_DEV_DEFAULT, data, 1U, sd, 1U, &update_op.op));
	(void)test_op_wait(&update_op);
	(void)events_get();
	EXPECT_CMDS(START_CONN " " A("AD") " " A("AS"));
	zexpect_mem_equal(ctlr.adv[0].ad.val, expected, sizeof(expected));

	ctlr_refuse(A("AS"), BT_HCI_ERR_INVALID_PARAM);
	zassert_ok(bt_le_adv_update_data_async(BT_DEV_DEFAULT, data, 1U, sd, 1U, &update_op.op));
	EXPECT_EVENTS("update=-EINVAL");
	zexpect_true(ctlr.adv[0].enabled);
}

/* A cancel keeps the advertiser from being started until the controller has been told to */
static ZTEST(gap_async_adv, test_cancel_stages)
{
	static const char *const cmds[] = {A("AP"), A("AD"), A("AS"), A("A1")};

	ARRAY_FOR_EACH(cmds, i) {
		ctlr_hold(cmds[i]);
		zassert_ok(start());
		ctlr_held_wait();
		bt_async_cancel(&start_op.op);
		EXPECT_EVENTS("");
		ctlr_release();
		zexpect_equal(test_op_wait(&start_op),
			      (i == ARRAY_SIZE(cmds) - 1U) ? 0 : -ECANCELED, "%s", cmds[i]);
		zexpect_equal(ctlr.adv[0].enabled, i == ARRAY_SIZE(cmds) - 1U, "%s", cmds[i]);
		(void)events_get();

		zassert_ok(stop());
		EXPECT_EVENTS("stop=0");
		zexpect_false(ctlr.adv[0].enabled);
	}
}

/* No connection object is free for a connectable advertiser: the last one is that of a connection
 * that the application still refers to
 */
static ZTEST(gap_async_adv, test_no_object)
{
	struct bt_conn *objs[CONFIG_BT_MAX_CONN + 1U];

	ARRAY_FOR_EACH(objs, i) {
		const bt_addr_le_t addr = {
			.type = BT_ADDR_LE_RANDOM,
			.a.val = {(uint8_t)i, 0x77U, 0x77U, 0x77U, 0x77U, 0xc6U},
		};

		objs[i] = bt_conn_add_le(BT_ID_DEFAULT, &addr);
	}

	zassert_ok(start());
	EXPECT_EVENTS("start=-ENOMEM");
	zassert_ok(start_nconn());
	EXPECT_EVENTS("again=0");
	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");

	ARRAY_FOR_EACH(objs, i) {
		if (objs[i] != NULL) {
			bt_conn_unref(objs[i]);
		}
	}

	zassert_ok(start());
	EXPECT_EVENTS("start=0");
}

/* A peer connects as soon as the advertiser is enabled */
static ZTEST(gap_async_adv, test_connection_with_response)
{
	/* The Host waits for the end of the advertising set then, which comes later */
	Z_TEST_SKIP_IFDEF(CONFIG_BT_EXT_ADV);

	ctlr_hold(A("A1"));
	zassert_ok(start());
	ctlr_held_wait();
	k_sched_lock();
	ctlr_release();
	ctlr_connect();
	k_sched_unlock();
	EXPECT_EVENTS("start=0 C=0");
	zassert_ok(start_nconn());
	EXPECT_EVENTS("again=0");
}

/* A central has connected just before the advertiser was stopped, or that has ended by itself, and
 * the Host has not handled that yet when it is started again. That is not taken for the end of the
 * second run. The Host disconnects the central, as bt_le_adv_stop() has it do.
 */
static ZTEST(gap_async_adv, test_end_before_response)
{
	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	ctlr_hold(A("A0"));
	zassert_ok(stop());
	zassert_ok(start());
	ctlr_held_wait();
	workq_hold();
	/* The Bluetooth workqueue handles one at a time, with other work in between */
	for (unsigned int i = 0U; i < 4U; i++) {
		ctlr_report_legacy(&test_peer);
	}
	if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
		ctlr_adv_timeout(0U);
	} else {
		ctlr_connect();
	}

	ctlr_release();
	workq_release();
	EXPECT_EVENTS("stop=0 start=0");
	zexpect_true(ctlr.adv[0].enabled);

	/* The Host knows that it is started */
	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	zexpect_false(ctlr.adv[0].enabled);
}

/* A central has connected, and the Host has not told the application so when the advertiser, which
 * has ended with that, is stopped and started again: nothing of the first run comes after the stop
 */
static ZTEST(gap_async_adv, test_connection_before_stop)
{
	Z_TEST_SKIP_IFDEF(CONFIG_BT_EXT_ADV);

	zassert_ok(start());
	EXPECT_EVENTS("start=0");
	workq_hold();
	for (unsigned int i = 0U; i < 4U; i++) {
		ctlr_report_legacy(&test_peer);
	}

	ctlr_connect();
	settle();
	zassert_ok(stop());
	zassert_ok(start_nconn());
	workq_release();
	EXPECT_EVENTS("C=0 stop=0 again=0");
	zexpect_true(ctlr.adv[0].enabled);
}

/* The data is borrowed: the Host reads it when it is the turn of its command */
static ZTEST(gap_async_adv, test_data_borrowed)
{
	static uint8_t val[] = {0x01U};
	static struct bt_data data[] = {
		BT_DATA(BT_DATA_MANUFACTURER_DATA, val, sizeof(val)),
	};

	ctlr_hold(A("AP"));
	zassert_ok(bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, data, 1U, NULL, 0U,
					 &start_op.op));
	ctlr_held_wait();
	val[0] = 0x02U;
	ctlr_release();
	EXPECT_EVENTS("start=0");
	zexpect_equal(ctlr.adv[0].ad.val[2], 0x02U);
}

static int update_sync(void)
{
	return bt_le_adv_update_data(ad, ARRAY_SIZE(ad), NULL, 0U);
}

/* Nothing waits for the controller on the Bluetooth workqueue, where a synchronous function for the
 * advertiser is refused too
 */
static ZTEST(gap_async_adv, test_callbacks_during_operations)
{
	static const char *const cmds[] = {A("AP"), A("AD"), A("AS"), A("A1"), A("A0")};

	ARRAY_FOR_EACH(cmds, i) {
		ctlr_hold(cmds[i]);
		zassert_ok(start());
		zassert_ok(stop());
		ctlr_held_wait();
		zexpect_equal(call_on_workq(update_sync), -EBUSY, "%s", cmds[i]);
		ctlr_release();
		EXPECT_EVENTS("start=0 stop=0");
	}
}

TEST_OP_DEFINE(scan_op, "scan");

/* The scanner and the advertiser have one address: it changes for both of them, and the scanner
 * goes on if that fails
 */
static ZTEST(gap_async_adv, test_address_of_scanner)
{
	static const struct {
		const char *refused;
		const char *start;
		const char *stop;
	} cases[] = {
		{"S0", "S0", "A0 S0"},
		{"R", "S0 R S1", "A0 S0 R S1"},
		/* The Host starts the scanner again after the operation */
		{"S1", "S0 R S1 R SP S1", "A0 S0 R S1 R SP S1"},
	};
	bt_addr_t addr;

	if (IS_ENABLED(CONFIG_BT_EXT_ADV) || IS_ENABLED(CONFIG_BT_PRIVACY)) {
		ztest_test_skip();
	}

	zassert_ok(bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL));
	bt_addr_copy(&addr, &ctlr.random_addr);
	(void)ctlr_log();

	zassert_ok(start_nconn());
	EXPECT_EVENTS("again=0");
	EXPECT_CMDS("S0 R S1 AP AD A1");
	zexpect_false(bt_addr_eq(&addr, &ctlr.random_addr));
	bt_addr_copy(&addr, &ctlr.random_addr);

	zassert_ok(stop());
	EXPECT_EVENTS("stop=0");
	EXPECT_CMDS("A0 S0 R S1");
	zexpect_false(bt_addr_eq(&addr, &ctlr.random_addr));

	ARRAY_FOR_EACH_PTR(cases, c) {
		ctlr_refuse(c->refused, BT_HCI_ERR_HW_FAILURE);
		zassert_ok(start_nconn());
		EXPECT_EVENTS("again=-EIO");
		EXPECT_CMDS(c->start);
		zexpect_true(ctlr.scanning, "%s", c->refused);
		zexpect_false(ctlr.adv[0].enabled, "%s", c->refused);

		zassert_ok(bt_le_adv_start(BT_LE_ADV_NCONN, NULL, 0U, NULL, 0U));
		(void)ctlr_log();
		ctlr_refuse(c->refused, BT_HCI_ERR_HW_FAILURE);
		zassert_ok(stop());
		EXPECT_EVENTS("stop=0");
		EXPECT_CMDS(c->stop);
		zexpect_true(ctlr.scanning, "%s", c->refused);
		zexpect_false(ctlr.adv[0].enabled, "%s", c->refused);
	}

	zassert_ok(bt_le_scan_stop());
}

/* The Host stops limited advertising by itself, but not in the middle of an operation that has the
 * random address
 */
static ZTEST(gap_async_adv, test_limited_ends_during_scan_start)
{
	static const uint8_t flags = BT_LE_AD_LIMITED | BT_LE_AD_NO_BREDR;
	static const struct bt_data data[] = {
		BT_DATA(BT_DATA_FLAGS, &flags, sizeof(flags)),
	};

	zassert_ok(bt_le_adv_start(BT_LE_ADV_NCONN, data, ARRAY_SIZE(data), NULL, 0U));
	(void)k_sleep(K_SECONDS(CONFIG_BT_LIM_ADV_TIMEOUT - 1));
	ctlr_hold("SP");
	zassert_ok(bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, &scan_op.op));
	ctlr_held_wait();
	(void)k_sleep(K_SECONDS(2));
	ctlr_release();
	EXPECT_EVENTS("scan=0");
	(void)k_sleep(K_MSEC(100));
	zexpect_false(ctlr.adv[0].enabled);
	zexpect_true(ctlr.scanning);
}

/* No synchronous function gets into the middle of an operation */
static ZTEST(gap_async_adv, test_sync_during_start)
{
	static const char *const cmds[] = {A("AP"), A("AD"), A("A1")};

	ARRAY_FOR_EACH(cmds, i) {
		ctlr_hold(cmds[i]);
		zassert_ok(start());
		ctlr_held_wait();
		zexpect_equal(bt_le_adv_stop(), -EBUSY);
		zexpect_equal(bt_le_adv_start(BT_LE_ADV_NCONN, NULL, 0U, NULL, 0U), -EBUSY);
		zexpect_equal(bt_le_adv_update_data(ad, 1U, NULL, 0U), -EBUSY);
		ctlr_release();
		EXPECT_EVENTS("start=0");
		zexpect_true(ctlr.adv[0].enabled, "%s", cmds[i]);
		zassert_ok(bt_le_adv_stop());
		zexpect_false(ctlr.adv[0].enabled, "%s", cmds[i]);
	}
}
