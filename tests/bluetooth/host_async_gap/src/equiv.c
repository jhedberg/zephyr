/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* Each function that has an asynchronous form, on every path that the controller, the driver or the
 * state of the Host can lead it: the operation completes with what the synchronous function
 * returns, with the same commands and parameters sent by then, and leaves the same behind.
 * Connecting is compared up to the connection.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr_le.h"

/* That of ctlr_initiator_end() */
static const bt_addr_le_t peer = {
	.type = BT_ADDR_LE_RANDOM,
	.a.val = {0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
};

static const bt_addr_le_t other_peer = {
	.type = BT_ADDR_LE_RANDOM,
	.a.val = {0x11U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
};

static struct bt_conn *conn;
static struct bt_conn *other_conn;
static struct bt_le_ext_adv *set;

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
};

static const struct bt_data ad_limited[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_LIMITED | BT_LE_AD_NO_BREDR),
};

static uint8_t long_val[2][200];
static const struct bt_data ad_long[] = {
	BT_DATA(BT_DATA_MANUFACTURER_DATA, long_val[0], sizeof(long_val[0])),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, long_val[1], sizeof(long_val[1])),
};

#define A(_cmd) COND_CODE_1(CONFIG_BT_EXT_ADV, (_cmd ":0"), (_cmd))

#define DIRECTED                                                                                   \
	BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY,                      \
			BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, &peer)
#define DIRECTED_HIGH_DUTY BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN, 0, 0, &peer)
#define INVALID            BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN, 1, 1, NULL)
#define SET_CONN                                                                                   \
	BT_LE_ADV_PARAM(BT_LE_ADV_OPT_EXT_ADV | BT_LE_ADV_OPT_CONN, BT_GAP_ADV_FAST_INT_MIN_2,     \
			BT_GAP_ADV_FAST_INT_MAX_2, NULL)

typedef void (*async_fn_t)(struct bt_async_op *op, int *ret);

/* Defines the synchronous call and the asynchronous one with the same arguments */
#define CALL(_name, _sync_call, _async_call)                                                       \
	static void _name(int *ret)                                                                \
	{                                                                                          \
		*ret = _sync_call;                                                                 \
	}                                                                                          \
												   \
	static void _name##_async(struct bt_async_op *op, int *ret)                                \
	{                                                                                          \
		*ret = _async_call;                                                                \
	}

typedef void (*sync_fn_t)(int *ret);

CALL(scan_passive, bt_le_scan_start(BT_LE_SCAN_PASSIVE, NULL),
	bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_PASSIVE, op))
CALL(scan_active, bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL),
	bt_le_scan_start_async(BT_DEV_DEFAULT, BT_LE_SCAN_ACTIVE, op))
CALL(scan_stop, bt_le_scan_stop(), bt_le_scan_stop_async(BT_DEV_DEFAULT, op))
CALL(create,
	bt_conn_le_create(&peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT, &conn),
	bt_conn_le_connect_async(BT_DEV_DEFAULT, &peer, BT_CONN_LE_CREATE_CONN,
		BT_LE_CONN_PARAM_DEFAULT, &conn, op))
CALL(create_invalid,
	bt_conn_le_create(&peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM(1, 1, 0, 1), &conn),
	bt_conn_le_connect_async(BT_DEV_DEFAULT, &peer, BT_CONN_LE_CREATE_CONN,
		BT_LE_CONN_PARAM(1, 1, 0, 1), &conn, op))
CALL(adv_conn, bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, 1U, ad, 1U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_CONN_FAST_1, ad, 1U, ad, 1U, op))
CALL(adv_nconn, bt_le_adv_start(BT_LE_ADV_NCONN, ad, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, ad, 1U, NULL, 0U, op))
CALL(adv_scan, bt_le_adv_start(BT_LE_ADV_NCONN, ad, 1U, ad, 1U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, ad, 1U, ad, 1U, op))
CALL(adv_directed, bt_le_adv_start(DIRECTED, ad, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, DIRECTED, ad, 1U, NULL, 0U, op))
CALL(adv_directed_high_duty, bt_le_adv_start(DIRECTED_HIGH_DUTY, ad, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, DIRECTED_HIGH_DUTY, ad, 1U, NULL, 0U, op))
CALL(adv_invalid, bt_le_adv_start(INVALID, ad, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, INVALID, ad, 1U, NULL, 0U, op))
CALL(adv_limited, bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad_limited, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_CONN_FAST_1, ad_limited, 1U, NULL, 0U, op))
CALL(adv_too_long, bt_le_adv_start(BT_LE_ADV_NCONN, ad_long, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT, BT_LE_ADV_NCONN, ad_long, 1U, NULL, 0U, op))
CALL(adv_identity, bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY,
		BT_GAP_ADV_FAST_INT_MIN_2,
		BT_GAP_ADV_FAST_INT_MAX_2, NULL),
		ad, 1U, NULL, 0U),
	bt_le_adv_start_async(BT_DEV_DEFAULT,
		BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY, BT_GAP_ADV_FAST_INT_MIN_2,
		BT_GAP_ADV_FAST_INT_MAX_2, NULL),
		ad, 1U, NULL, 0U, op))
CALL(adv_update, bt_le_adv_update_data(ad, 1U, ad, 1U),
	bt_le_adv_update_data_async(BT_DEV_DEFAULT, ad, 1U, ad, 1U, op))
CALL(adv_stop, bt_le_adv_stop(), bt_le_adv_stop_async(BT_DEV_DEFAULT, op))
#if defined(CONFIG_BT_EXT_ADV)
CALL(set_create, bt_le_ext_adv_create(SET_CONN, NULL, &set),
	bt_le_ext_adv_create_async(BT_DEV_DEFAULT, SET_CONN, NULL, &set, op))
CALL(set_create_invalid,
	bt_le_ext_adv_create(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CODED, BT_GAP_ADV_FAST_INT_MIN_2,
		BT_GAP_ADV_FAST_INT_MAX_2, NULL),
		NULL, &set),
	bt_le_ext_adv_create_async(BT_DEV_DEFAULT,
		BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CODED, BT_GAP_ADV_FAST_INT_MIN_2,
		BT_GAP_ADV_FAST_INT_MAX_2, NULL),
		NULL, &set, op))
CALL(set_param, bt_le_ext_adv_update_param(set, BT_LE_EXT_ADV_NCONN),
	bt_le_ext_adv_update_param_async(set, BT_LE_EXT_ADV_NCONN, op))
CALL(set_data, bt_le_ext_adv_set_data(set, ad, 1U, NULL, 0U),
	bt_le_ext_adv_set_data_async(set, ad, 1U, NULL, 0U, op))
CALL(set_data_long, bt_le_ext_adv_set_data(set, ad_long, 2U, NULL, 0U),
	bt_le_ext_adv_set_data_async(set, ad_long, 2U, NULL, 0U, op))
CALL(set_data_scan, bt_le_ext_adv_set_data(set, NULL, 0U, ad, 1U),
	bt_le_ext_adv_set_data_async(set, NULL, 0U, ad, 1U, op))
CALL(set_start, bt_le_ext_adv_start(set, NULL), bt_le_ext_adv_start_async(set, NULL, op))
CALL(set_create_nconn, bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &set),
	bt_le_ext_adv_create_async(BT_DEV_DEFAULT, BT_LE_EXT_ADV_NCONN, NULL, &set, op))
CALL(set_stop, bt_le_ext_adv_stop(set), bt_le_ext_adv_stop_async(set, op))
CALL(set_delete, bt_le_ext_adv_delete(set), bt_le_ext_adv_delete_async(set, op))

static void set_create_and_start(int *ret)
{
	set_create(ret);
	if (*ret == 0) {
		set_start(ret);
	}
}

/* All sets are in use */
static void sets_use(int *ret)
{
	struct bt_le_ext_adv *sets[CONFIG_BT_EXT_ADV_MAX_ADV_SET];

	*ret = 0;
	ARRAY_FOR_EACH(sets, i) {
		*ret |= bt_le_ext_adv_create(BT_LE_EXT_ADV_NCONN, NULL, &sets[i]);
	}
}
#endif /* CONFIG_BT_EXT_ADV */

static void create_other(int *ret)
{
	*ret = bt_conn_le_create(&other_peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				 &other_conn);
}

/* There is a connection to the peer, which the application does not refer to any more */
static void connect(int *ret)
{
	*ret = bt_conn_le_create(&peer, BT_CONN_LE_CREATE_CONN, BT_LE_CONN_PARAM_DEFAULT,
				 &other_conn);
	if (*ret == 0) {
		settle();
		ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
		settle();
	}
}

/* Every object of a connection is in use: that of this connection and that of an advertiser */
static void connect_and_advertise(int *ret)
{
	connect(ret);
	if (*ret == 0) {
		adv_conn(ret);
	}
}

#if !defined(CONFIG_BT_PRIVACY) || defined(CONFIG_BT_EXT_ADV)
static void scan_and_advertise(int *ret)
{
	scan_active(ret);
	if (*ret == 0) {
		adv_nconn(ret);
	}
}
#endif /* !CONFIG_BT_PRIVACY || CONFIG_BT_EXT_ADV */

struct equiv_case {
	const char *name;
	sync_fn_t before;
	sync_fn_t sync;
	async_fn_t async;
	/* The command that the controller refuses with this status, or that is not sent */
	const char *refuse;
	uint8_t status;
	const char *fail;
};

/* Without anything that goes wrong, and with each of the commands */
#define CASE(_before, _call)                                                                       \
	{                                                                                          \
		.name = #_call "/" #_before,                                                       \
		.before = _before,                                                                 \
		.sync = _call,                                                                     \
		.async = _call##_async,                                                            \
	}
#define CASE_REFUSE(_before, _call, _cmd, _status)                                                 \
	{                                                                                          \
		.name = #_call "/" #_before "/" _cmd "/" #_status,                                 \
		.before = _before,                                                                 \
		.sync = _call,                                                                     \
		.async = _call##_async,                                                            \
		.refuse = _cmd,                                                                    \
		.status = _status,                                                                 \
	}
#define CASE_FAIL(_before, _call, _cmd)                                                            \
	{                                                                                          \
		.name = #_call "/" #_before "/" _cmd "/not sent",                                  \
		.before = _before,                                                                 \
		.sync = _call,                                                                     \
		.async = _call##_async,                                                            \
		.fail = _cmd,                                                                      \
	}
#define CASES_CMD(_before, _call, _cmd)                                                            \
	CASE_REFUSE(_before, _call, _cmd, BT_HCI_ERR_CMD_DISALLOWED),                              \
	CASE_REFUSE(_before, _call, _cmd, BT_HCI_ERR_INVALID_PARAM),                               \
	CASE_REFUSE(_before, _call, _cmd, BT_HCI_ERR_CONN_LIMIT_EXCEEDED),                         \
	CASE_REFUSE(_before, _call, _cmd, BT_HCI_ERR_HW_FAILURE),                                  \
	CASE_FAIL(_before, _call, _cmd)

static const struct equiv_case cases[] = {
	CASE(NULL, scan_passive),
	CASE(NULL, scan_active),
	CASE(scan_active, scan_passive),
	CASE(create, scan_passive),
	CASE(adv_nconn, scan_active),
	CASE(adv_identity, scan_active),
	CASES_CMD(NULL, scan_passive, "R"),
	CASES_CMD(NULL, scan_passive, "SP"),
	CASES_CMD(NULL, scan_passive, "S1"),
	CASE(NULL, scan_stop),
	CASE(scan_passive, scan_stop),
	CASES_CMD(scan_passive, scan_stop, "S0"),

	CASE(NULL, create),
	CASE(NULL, create_invalid),
	CASE(connect, create),
	CASE(connect_and_advertise, create),
	CASE(create_other, create),
	CASE(scan_active, create),
#if !defined(CONFIG_BT_PRIVACY) || defined(CONFIG_BT_EXT_ADV)
	/* Else, the controller does not allow the new address, and the synchronous function goes on
	 * nevertheless
	 */
	CASE(adv_identity, create),
#endif /* !CONFIG_BT_PRIVACY || CONFIG_BT_EXT_ADV */
	CASES_CMD(NULL, create, "I"),

	CASE(NULL, adv_conn),
	CASE(NULL, adv_nconn),
	CASE(NULL, adv_scan),
	CASE(NULL, adv_directed),
	CASE(NULL, adv_directed_high_duty),
	CASE(NULL, adv_invalid),
	CASE(NULL, adv_limited),
	CASE(NULL, adv_too_long),
	CASE(NULL, adv_identity),
	CASE(adv_nconn, adv_conn),
	CASE(scan_active, adv_conn),
	CASE(scan_active, adv_nconn),
#if !defined(CONFIG_BT_EXT_ADV) && !defined(CONFIG_BT_PRIVACY)
	CASE_REFUSE(scan_active, adv_nconn, "R", BT_HCI_ERR_CMD_DISALLOWED),
	CASE_REFUSE(scan_and_advertise, adv_stop, "R", BT_HCI_ERR_CMD_DISALLOWED),
#endif /* !CONFIG_BT_EXT_ADV && !CONFIG_BT_PRIVACY */
	CASE(connect, adv_directed),
	CASES_CMD(NULL, adv_conn, A("AP")),
	CASES_CMD(NULL, adv_conn, A("AD")),
	CASES_CMD(NULL, adv_conn, A("AS")),
	CASES_CMD(NULL, adv_conn, A("A1")),
	CASE(NULL, adv_update),
	CASE(adv_conn, adv_update),
	CASE(adv_nconn, adv_update),
	CASES_CMD(adv_conn, adv_update, A("AD")),
	CASES_CMD(adv_conn, adv_update, A("AS")),
	CASE(NULL, adv_stop),
	CASE(adv_conn, adv_stop),
#if !defined(CONFIG_BT_PRIVACY) || defined(CONFIG_BT_EXT_ADV)
	CASE(scan_and_advertise, adv_stop),
#endif /* !CONFIG_BT_PRIVACY || CONFIG_BT_EXT_ADV */
	CASES_CMD(adv_conn, adv_stop, A("A0")),

#if defined(CONFIG_BT_EXT_ADV)
	CASE(NULL, set_create),
	CASE(NULL, set_create_invalid),
	CASE(sets_use, set_create),
	CASES_CMD(NULL, set_create, "AP:0"),
	CASE(set_create, set_param),
	CASE(set_create_and_start, set_param),
	CASES_CMD(set_create, set_param, "AP:0"),
	CASE(set_create, set_data),
	CASE(set_create, set_data_long),
	CASE(set_create, set_data_scan),
	CASE(set_create_and_start, set_data),
	CASE(set_create_and_start, set_data_long),
	CASES_CMD(set_create, set_data, "AD:0"),
	CASES_CMD(set_create, set_data_long, "AD:0"),
	CASE(set_create, set_start),
	CASE(set_create_and_start, set_start),
	CASES_CMD(set_create, set_start, "A1:0"),
	CASE(NULL, set_create_nconn),
	CASE(set_create_nconn, set_start),
	CASE(set_create, set_stop),
	CASE(set_create_and_start, set_stop),
	CASES_CMD(set_create_and_start, set_stop, "A0:0"),
	CASE(set_create, set_delete),
	CASE(set_create_and_start, set_delete),
	CASES_CMD(set_create, set_delete, "AX:0"),
#endif /* CONFIG_BT_EXT_ADV */
};

struct outcome {
	int err;
	/* What had been sent when the call returned, or the operation completed, and what followed
	 */
	char cmds[64];
	char later[64];
	/* What the controller does, and whether the application has got an object */
	char state[64];
	/* The advertising sets that the controller has */
	char sets[16];
	/* The parameters and the data that it has got, without the addresses */
	uint32_t hash;
};

static void conn_put(struct bt_conn **c)
{
	if (*c != NULL) {
		bt_conn_unref(*c);
		*c = NULL;
	}
}

static void hash_add(uint32_t *hash, const void *data, size_t len)
{
	const uint8_t *val = data;

	for (size_t i = 0U; i < len; i++) {
		*hash = *hash * 31U + val[i];
	}
}

static uint32_t ctlr_hash(void)
{
	static const char *const names[] = {"SP", "S1", "I", "AP", "A1"};
	uint32_t hash = 0U;

	ARRAY_FOR_EACH(names, i) {
		const void *param = ctlr_param(names[i]);

		hash_add(&hash, (param != NULL) ? param : "", (param != NULL) ? UINT8_MAX : 1U);
	}

	ARRAY_FOR_EACH_PTR(ctlr.adv, adv) {
		hash_add(&hash, &adv->ad, sizeof(adv->ad));
		hash_add(&hash, &adv->sd, sizeof(adv->sd));
	}

	return hash;
}

/* The connection comes up as soon as the controller looks for the peer */
static void peer_found(struct outcome *out, bool is_connecting)
{
	settle();
	(void)snprintf(out->cmds, sizeof(out->cmds), "%s", ctlr_log());
	if (is_connecting) {
		ctlr_initiator_end(BT_HCI_ERR_SUCCESS);
	}
}

static void run(const struct equiv_case *c, bool is_async, struct outcome *out)
{
	*out = (struct outcome){0};

	ctlr_le_reset();
	(void)bt_disable();
	settle();
	conn_put(&conn);
	conn_put(&other_conn);
	set = NULL;
	zassert_ok(bt_enable(NULL), "%s", c->name);
	settle();

	if (c->before != NULL) {
		int err;

		c->before(&err);
		zassert_ok(err, "%s", c->name);
		settle();
	}

	(void)ctlr_log();
	if (c->refuse != NULL) {
		ctlr_refuse(c->refuse, c->status);
	}
	if (c->fail != NULL) {
		ctlr_send_fail(c->fail);
	}

	if (is_async) {
		BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);

		c->async(&op, &out->err);
		if (out->err == 0) {
			bool is_done = false;

			if (c->sync == create) {
				settle();
				is_done = bt_async_wait(&op, K_NO_WAIT, &out->err) == 0;
				peer_found(out, !is_done);
			}

			if (!is_done) {
				(void)bt_async_wait(&op, K_FOREVER, &out->err);
			}
		}
	} else {
		c->sync(&out->err);
	}

	if (c->sync == create) {
		if (!is_async) {
			peer_found(out, out->err == 0);
		}
	} else {
		(void)snprintf(out->cmds, sizeof(out->cmds), "%s", ctlr_log());
	}

	settle();
	(void)snprintf(out->later, sizeof(out->later), "%s", ctlr_log());
	(void)snprintf(out->state, sizeof(out->state), "s%d i%d a%d%d%d c%d o%d", ctlr.scanning,
		       ctlr.initiating, ctlr.adv[0].enabled, ctlr.adv[1].enabled,
		       ctlr.adv[2].enabled, conn != NULL, set != NULL);
	(void)snprintf(out->sets, sizeof(out->sets), "%d%d%d%d", ctlr.adv[0].exists,
		       ctlr.adv[1].exists, ctlr.adv[2].exists, ctlr.adv[3].exists);
	out->hash = ctlr_hash();

	zexpect_true(c->refuse == NULL || ctlr_has_refused(), "%s: not sent", c->name);
}

static void before(void *fixture)
{
	common_before(fixture);
}

static void after(void *fixture)
{
	common_after(fixture);
	settle();
	conn_put(&conn);
	conn_put(&other_conn);
}

ZTEST_SUITE(gap_async_equiv, NULL, NULL, before, after, NULL);

/* Whether the identity of the Host is a public address or a static random one */
static void compare_all(bool is_public)
{
	ARRAY_FOR_EACH_PTR(cases, c) {
		struct outcome sync;
		struct outcome async;

		ctlr_has_public_addr = is_public;
		run(c, false, &sync);
		run(c, true, &async);

		if (c->sync == create && async.err == -EISCONN) {
			/* bt_conn_le_create() does not tell this from a mistake */
			async.err = -EINVAL;
		}

		zexpect_equal(async.err, sync.err, "%s: %d, synchronous %d", c->name, async.err,
			      sync.err);
		zexpect_str_equal(async.later, sync.later, "%s: then \"%s\", synchronous \"%s\"",
				  c->name, async.later, sync.later);
		zexpect_str_equal(async.state, sync.state, "%s: %s, synchronous %s", c->name,
				  async.state, sync.state);

		if (sync.err != 0 && async.cmds[0] == '\0') {
			/* The operation has found what is wrong before it has sent anything */
			continue;
		}

		zexpect_str_equal(async.cmds, sync.cmds, "%s: sent \"%s\", synchronous \"%s\"",
				  c->name, async.cmds, sync.cmds);
		zexpect_str_equal(async.sets, sync.sets, "%s: sets %s, synchronous %s", c->name,
				  async.sets, sync.sets);
		zexpect_equal(async.hash, sync.hash, "%s: not the same parameters", c->name);
	}
}

static ZTEST(gap_async_equiv, test_public_identity)
{
	compare_all(true);
}

static ZTEST(gap_async_equiv, test_random_identity)
{
	compare_all(false);
}
