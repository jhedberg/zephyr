/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/util.h>

#include "async_internal.h"
#include "conn_internal.h"
#include "gap_async.h"
#include "hci_cmd_op.h"
#include "hci_core.h"
#include "id.h"
#include "scan.h"

LOG_MODULE_REGISTER(bt_gap_async, CONFIG_BT_LOG_LEVEL);

/* bt_dev.gap_async.op is the operation that commands are on their way for. It only changes on the
 * Bluetooth workqueue, and with the host lock held, as the encoders read it.
 */
static void op_set(struct bt_async_op *op)
{
	bt_dev_lock();
	bt_dev.gap_async.op = op;
	bt_dev_unlock();
}

int bt_gap_async_send(struct bt_async_op *op, const struct bt_hci_cmd_seq *seq,
		      bt_gap_async_next_t next)
{
	int err;

	__ASSERT_NO_MSG(bt_is_work_thread());

	bt_dev.gap_async.next = next;
	bt_async_cmds_begin(op);
	op_set(op);

	err = bt_hci_cmd_send_seq_cb(&bt_dev.gap_async.cmd, seq);
	if (err == 0) {
		return BT_ASYNC_PENDING;
	}

	/* It is idle, as there is one of these operations at a time */
	__ASSERT_NO_MSG(err != -EBUSY);

	op_set(NULL);
	bt_async_cmds_end();

	return (next != NULL) ? next(op, err) : err;
}

int bt_gap_async_wait(struct bt_async_op *op, bt_gap_async_next_t next)
{
	__ASSERT_NO_MSG(bt_is_work_thread());

	if (sys_slist_is_empty(&bt_dev.rx_queue)) {
		return (next != NULL) ? next(op, 0) : 0;
	}

	bt_dev.gap_async.next = next;
	bt_async_cmds_begin(op);
	op_set(op);
	bt_dev.gap_async.rx_before_rsp = (uint32_t)atomic_get(&bt_dev.gap_async.rx_queued);
	bt_dev.gap_async.result = 0;
	bt_dev.gap_async.is_done = true;

	return BT_ASYNC_PENDING;
}

/* What a synchronous function gets from its wait */
static int cmds_result(int result)
{
	if (bt_async_is_down()) {
		return -EHOSTDOWN;
	}

	return (result > 0) ? bt_hci_status_to_errno((uint8_t)result) : result;
}

/* What the Host does for an attempt to connect is over. An error ends the attempt. */
static void host_end(int err)
{
#if defined(CONFIG_BT_CENTRAL)
	struct bt_conn *conn = bt_dev.gap_async.conn;

	bt_dev.gap_async.conn = NULL;
	if (err != 0 && err != -EHOSTDOWN) {
		bt_conn_attempt_failed(conn, err);
	}

	bt_conn_unref(conn);
#else
	ARG_UNUSED(err);
#endif /* CONFIG_BT_CENTRAL */
}

static bool is_host_op(const struct bt_async_op *op)
{
#if defined(CONFIG_BT_CENTRAL)
	return op == &bt_dev.gap_async.host_op;
#else
	ARG_UNUSED(op);

	return false;
#endif /* CONFIG_BT_CENTRAL */
}

/* bt_dev.gap_async.rx_queued and the others: what a scanner has reported before it was stopped must
 * not be taken for something of the next run. The same goes for the connection and the end of an
 * advertiser. So an operation goes on when every packet that was queued before its last response
 * has been handled.
 */
void bt_gap_async_rx_queued(void)
{
	(void)atomic_inc(&bt_dev.gap_async.rx_queued);
}

void bt_gap_async_rsp(const struct bt_hci_cmd_op *cmd)
{
	if (cmd == &bt_dev.gap_async.cmd) {
		bt_dev.gap_async.rx_before_rsp = (uint32_t)atomic_get(&bt_dev.gap_async.rx_queued);
	}
}

void bt_gap_async_rx_handled(void)
{
	(void)atomic_inc(&bt_dev.gap_async.rx_handled);
}

static bool rx_is_handled(void)
{
	const uint32_t handled = (uint32_t)atomic_get(&bt_dev.gap_async.rx_handled);

	/* They wrap around. This runs between two packets, so none is left if the queue is empty.
	 */
	return sys_slist_is_empty(&bt_dev.rx_queue) ||
	       (int32_t)(handled - bt_dev.gap_async.rx_before_rsp) >= 0;
}

void bt_gap_async_done(struct bt_hci_cmd_op *cmd, int result)
{
	if (result != 0) {
		LOG_DBG("Step %u failed (%d)", bt_hci_cmd_op_step(cmd), result);
	}

	bt_dev.gap_async.result = result;
	bt_dev.gap_async.is_done = true;
	bt_gap_async_go_on();
}

void bt_gap_async_go_on(void)
{
	const bt_gap_async_next_t next = bt_dev.gap_async.next;
	struct bt_async_op *op = bt_dev.gap_async.op;
	int result = bt_dev.gap_async.result;

	if (!bt_dev.gap_async.is_done || !rx_is_handled()) {
		return;
	}

	bt_dev.gap_async.is_done = false;
	op_set(NULL);

	if (op != NULL) {
		result = cmds_result(result);
		if (next != NULL) {
			result = next(op, result);
		}
	}

	if (bt_dev.gap_async.op != NULL) {
		/* It goes on with other commands */
		return;
	}

	/* Others have their turn, with the completion callback first */
	bt_async_cmds_end();

	if (is_host_op(op)) {
		host_end(result);
	} else if (op != NULL) {
		bt_async_complete(op, result);
		bt_async_deliver();
	} else {
		/* bt_gap_async_abort() has ended it */
	}
}

void bt_gap_async_abort(struct bt_async_op *op, int err)
{
	if (err != -EHOSTDOWN || bt_dev.gap_async.op != op) {
		/* The encoders look for a cancel */
		return;
	}

	/* The commands that are on their way complete without the operation */
	op_set(NULL);

	if (bt_dev.gap_async.next != NULL) {
		(void)bt_dev.gap_async.next(op, -EHOSTDOWN);
		__ASSERT(bt_dev.gap_async.op == NULL, "Operation %p goes on", op);
	}

	if (is_host_op(op)) {
		host_end(-EHOSTDOWN);
	}
}

#if defined(CONFIG_BT_CENTRAL)
void bt_gap_async_host_start(const struct bt_async_proc *proc, struct bt_conn *conn)
{
	struct bt_async_op *op = &bt_dev.gap_async.host_op;
	int err;

	__ASSERT_NO_MSG(bt_is_work_thread());
	__ASSERT_NO_MSG(bt_dev.gap_async.op == NULL && bt_dev.gap_async.conn == NULL);

	op->_priv.proc = proc;
	bt_dev.gap_async.conn = bt_conn_ref(conn);
	err = proc->start(op);
	if (err != BT_ASYNC_PENDING) {
		host_end(err);
	}
}
#endif /* CONFIG_BT_CENTRAL */

void bt_gap_async_down(void)
{
#if defined(CONFIG_BT_CENTRAL)
	bt_gap_async_abort(&bt_dev.gap_async.host_op, -EHOSTDOWN);
#endif /* CONFIG_BT_CENTRAL */
}

int bt_gap_async_plan(struct bt_hci_cmd_op *cmd, const struct bt_hci_cmd_step *step)
{
	const struct bt_async_op *op = bt_dev.gap_async.op;

	ARG_UNUSED(cmd);
	BT_DEV_LOCK_ASSERT();

	if ((bt_dev.gap_async.steps & step->plan) == 0U) {
		return BT_HCI_CMD_SKIP;
	}

	if (op == NULL || ((bt_dev.gap_async.steps & BT_GAP_ASYNC_CAN_CANCEL) != 0U &&
			   bt_async_is_cancelled(op))) {
		return -ECANCELED;
	}

	bt_dev.gap_async.step = step->plan;

	return 0;
}

void bt_gap_async_deferred(uint8_t what)
{
	if (IS_ENABLED(CONFIG_BT_PRIVACY) && (what & BT_ASYNC_DEFER_RPA) != 0U) {
		bt_id_rpa_timeout();
	}

	if (IS_ENABLED(CONFIG_BT_SMP) && (what & BT_ASYNC_DEFER_ID) != 0U) {
		bt_id_pending_keys_update();
	}

	if (IS_ENABLED(CONFIG_BT_CENTRAL) && (what & BT_ASYNC_DEFER_INITIATOR) != 0U) {
		bt_le_initiator_go_on();
	}

	if (IS_ENABLED(CONFIG_BT_OBSERVER) && (what & BT_ASYNC_DEFER_SCAN) != 0U) {
		int err = bt_le_scan_user_remove(BT_LE_SCAN_USER_NONE);

		if (err != 0) {
			LOG_WRN("Error while updating the scanner (%d)", err);
		}
	}
}
