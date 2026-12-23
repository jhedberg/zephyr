/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/* Each function that has an asynchronous form, on every path that the controller, the driver or the
 * state of the Host can lead it: the operation completes with what the synchronous function
 * returns, with the same commands and parameters sent by then, and leaves the same behind.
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

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
};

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

static void adv_nconn(int *ret)
{
	*ret = bt_le_adv_start(BT_LE_ADV_NCONN, ad, 1U, NULL, 0U);
}

static void adv_identity(int *ret)
{
	*ret = bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY,
					       BT_GAP_ADV_FAST_INT_MIN_2,
					       BT_GAP_ADV_FAST_INT_MAX_2, NULL),
			       ad, 1U, NULL, 0U);
}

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
	CASE(adv_nconn, scan_active),
	CASE(adv_identity, scan_active),
	CASES_CMD(NULL, scan_passive, "R"),
	CASES_CMD(NULL, scan_passive, "SP"),
	CASES_CMD(NULL, scan_passive, "S1"),
	CASE(NULL, scan_stop),
	CASE(scan_passive, scan_stop),
	CASES_CMD(scan_passive, scan_stop, "S0"),
};

struct outcome {
	int err;
	/* What had been sent when the call returned, or the operation completed, and what followed
	 */
	char cmds[64];
	char later[64];
	/* What the controller does */
	char state[64];
	/* The parameters and the data that it has got, without the addresses */
	uint32_t hash;
};

static void hash_add(uint32_t *hash, const void *data, size_t len)
{
	const uint8_t *val = data;

	for (size_t i = 0U; i < len; i++) {
		*hash = *hash * 31U + val[i];
	}
}

static uint32_t ctlr_hash(void)
{
	static const char *const names[] = {"SP", "S1"};
	uint32_t hash = 0U;

	ARRAY_FOR_EACH(names, i) {
		const void *param = ctlr_param(names[i]);

		hash_add(&hash, (param != NULL) ? param : "", (param != NULL) ? UINT8_MAX : 1U);
	}

	return hash;
}

static void run(const struct equiv_case *c, bool is_async, struct outcome *out)
{
	*out = (struct outcome){0};

	ctlr_le_reset();
	(void)bt_disable();
	settle();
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
			(void)bt_async_wait(&op, K_FOREVER, &out->err);
		}
	} else {
		c->sync(&out->err);
	}

	(void)snprintf(out->cmds, sizeof(out->cmds), "%s", ctlr_log());
	settle();
	(void)snprintf(out->later, sizeof(out->later), "%s", ctlr_log());
	(void)snprintf(out->state, sizeof(out->state), "s%d a%d%d%d", ctlr.scanning,
		       ctlr.adv[0].enabled, ctlr.adv[1].enabled, ctlr.adv[2].enabled);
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
