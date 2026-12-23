/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "hci_core.h"

#include "ops.h"

static struct k_spinlock events_lock;
static char events_str[256];

const bt_addr_le_t test_peer = {
	.type = BT_ADDR_LE_RANDOM,
	.a.val = {0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0xc6U},
};

void (*on_report)(const bt_addr_le_t *addr);
void (*on_scan_timeout)(void);
void (*on_connected)(struct bt_conn *conn, uint8_t err);
void (*on_disconnected)(struct bt_conn *conn);

void events_add(const char *name)
{
	k_spinlock_key_t key = k_spin_lock(&events_lock);
	size_t len = strlen(events_str);

	(void)snprintf(&events_str[len], sizeof(events_str) - len, "%s%s", (len > 0U) ? " " : "",
		       name);

	k_spin_unlock(&events_lock, key);
}

void events_add_err(const char *name, int err)
{
	static const struct {
		int err;
		const char *name;
	} names[] = {
		{EACCES, "EACCES"},
		{EAGAIN, "EAGAIN"},
		{EALREADY, "EALREADY"},
		{EBUSY, "EBUSY"},
		{ECANCELED, "ECANCELED"},
		{ECONNREFUSED, "ECONNREFUSED"},
		{EDOM, "EDOM"},
		{EHOSTDOWN, "EHOSTDOWN"},
		{EINPROGRESS, "EINPROGRESS"},
		{EINVAL, "EINVAL"},
		{EIO, "EIO"},
		{EISCONN, "EISCONN"},
		{ENOMEM, "ENOMEM"},
		{ENOTCONN, "ENOTCONN"},
		{ENOTSUP, "ENOTSUP"},
		{ETIMEDOUT, "ETIMEDOUT"},
	};
	char str[32];

	ARRAY_FOR_EACH_PTR(names, n) {
		if (err == -n->err) {
			(void)snprintf(str, sizeof(str), "%s=-%s", name, n->name);
			events_add(str);
			return;
		}
	}

	events_add_num(name, err);
}

void events_add_num(const char *name, int num)
{
	char str[32];

	(void)snprintf(str, sizeof(str), "%s=%d", name, num);
	events_add(str);
}

const char *events_get(void)
{
	static char ret[sizeof(events_str)];
	k_spinlock_key_t key = k_spin_lock(&events_lock);

	(void)strcpy(ret, events_str);
	events_str[0] = '\0';

	k_spin_unlock(&events_lock, key);

	return ret;
}

void test_op_done(struct bt_async_op *op, int result)
{
	struct test_op *test = CONTAINER_OF(op, struct test_op, op);

	test->result = result;
	events_add_err(test->name, result);
	k_sem_give(&test->done);

	if (test->then != NULL) {
		test->then(test);
	}
}

int test_op_wait(struct test_op *op)
{
	unsigned int count = 0U;

	/* With those of earlier submissions that nobody has waited for */
	settle();
	while (k_sem_take(&op->done, K_NO_WAIT) == 0) {
		count++;
	}

	if (count == 0U) {
		zassert_ok(k_sem_take(&op->done, K_SECONDS(1)), "Operation %s did not complete",
			   op->name);
	}

	return op->result;
}

static void recv(const struct bt_le_scan_recv_info *info, struct net_buf_simple *buf)
{
	ARG_UNUSED(buf);

	events_add("r");
	if (on_report != NULL) {
		on_report(info->addr);
	}
}

static void scan_timeout(void)
{
	events_add("T");
	if (on_scan_timeout != NULL) {
		on_scan_timeout();
	}
}

static struct bt_le_scan_cb scan_cb = {
	.recv = recv,
	.timeout = scan_timeout,
};

static void connected(struct bt_conn *conn, uint8_t err)
{
	events_add_num("C", err);
	if (on_connected != NULL) {
		on_connected(conn, err);
	}
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	events_add_num("D", reason);
	if (on_disconnected != NULL) {
		on_disconnected(conn);
	}
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected,
	.disconnected = disconnected,
};

static void conn_check(struct bt_conn *conn, void *data)
{
	int *count = data;

	ARG_UNUSED(conn);

	(*count)++;
}

void ops_before(void *fixture)
{
	on_report = NULL;
	on_scan_timeout = NULL;
	on_connected = NULL;
	on_disconnected = NULL;

	common_before(fixture);
	(void)bt_le_scan_cb_register(&scan_cb);
	(void)events_get();
}

void ops_after(void *fixture)
{
	int count = 0;

	common_after(fixture);
	settle();
	(void)events_get();

	zassert_true(sys_slist_is_empty(&bt_dev.async.ops), "Operations left");
	bt_conn_foreach(BT_CONN_TYPE_ALL, conn_check, &count);
	zassert_equal(count, 0, "%d connection objects left", count);
}
