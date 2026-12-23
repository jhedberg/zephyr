/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>

#include "async_internal.h"
#include "hci_core.h"

LOG_MODULE_REGISTER(bt_async, CONFIG_BT_LOG_LEVEL);

/* bt_async_op._priv.state. All but the first are in bt_dev.async.ops. */
enum {
	/* The caller's */
	OP_IDLE,
	/* Accepted */
	OP_QUEUED,
	/* Started */
	OP_ACTIVE,
	/* Completed, to be handed back */
	OP_DONE,
};

/* bt_async_op._priv.flags */
/* The abort function has to be called */
#define OP_FLAG_ABORT BIT(0)

/* bt_dev.async.state */
enum {
	/* Operations are refused, and the ones that there are end with -EHOSTDOWN */
	ASYNC_DOWN,
	/* bt_disable() has begun: operations are refused, and do not start */
	ASYNC_HELD,
	ASYNC_OPEN,
};

static struct bt_async_op *op_of(sys_snode_t *node)
{
	return CONTAINER_OF(node, struct bt_async_op, _priv.node);
}

static void work_submit(void)
{
	__maybe_unused int err = bt_work_submit(&bt_dev.async.work);

	__ASSERT(err >= 0, "Work not submitted (err %d)", err);
}

/* The first operation in a state, and with a flag if that is not 0, or NULL. Called with the lock
 * held.
 */
static struct bt_async_op *op_find(uint8_t state, uint8_t flag)
{
	sys_snode_t *node;

	SYS_SLIST_FOR_EACH_NODE(&bt_dev.async.ops, node) {
		struct bt_async_op *op = op_of(node);

		if (op->_priv.state == state && (op->_priv.flags & flag) == flag) {
			return op;
		}
	}

	return NULL;
}

/* Called with the lock held, on an operation that is queued or active. The work item is submitted
 * once the lock has been released.
 */
static void op_set_done(struct bt_async_op *op, int result)
{
	if (bt_dev.async.state == ASYNC_DOWN && result == -ETIMEDOUT) {
		/* What a command returns that a lost Controller has not responded to */
		result = -EHOSTDOWN;
	}

	op->_priv.result = (int16_t)result;
	op->_priv.state = OP_DONE;
}

int bt_async_submit(struct bt_async_op *op, const struct bt_async_proc *proc, const void *args,
		    size_t args_len)
{
	k_spinlock_key_t key;
	int err = 0;

	__ASSERT(!k_is_in_isr(), "Asynchronous operation %p submitted from an interrupt", op);
	__ASSERT_NO_MSG(args_len <= sizeof(op->_priv.args));

	if (op == NULL || op->done == NULL) {
		return -EINVAL;
	}

	key = k_spin_lock(&bt_dev.async.lock);

	if (op->_priv.state != OP_IDLE) {
		err = -EBUSY;
	} else if (bt_dev.async.state != ASYNC_OPEN) {
		err = -EHOSTDOWN;
	} else {
		op->_priv.proc = proc;
		op->_priv.flags = 0U;
		op->_priv.state = OP_QUEUED;
		if (args_len > 0U) {
			(void)memcpy(op->_priv.args, args, args_len);
		}

		sys_slist_append(&bt_dev.async.ops, &op->_priv.node);
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	if (err == 0) {
		/* The operation may have completed already */
		work_submit();
	}

	return err;
}

void bt_async_complete(struct bt_async_op *op, int result)
{
	k_spinlock_key_t key;

	key = k_spin_lock(&bt_dev.async.lock);

	if (op->_priv.state == OP_ACTIVE) {
		op_set_done(op, result);
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	work_submit();
}

void bt_async_cancel(struct bt_async_op *op)
{
	bool is_in_progress = true;
	k_spinlock_key_t key;

	key = k_spin_lock(&bt_dev.async.lock);

	if (op->_priv.state == OP_QUEUED) {
		op_set_done(op, -ECANCELED);
	} else if (op->_priv.state == OP_ACTIVE) {
		op->_priv.flags |= OP_FLAG_ABORT;
	} else {
		/* Not in progress, or it has completed */
		is_in_progress = false;
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	if (is_in_progress) {
		work_submit();
	}
}

void bt_async_deliver(void)
{
	struct bt_async_op *op;
	k_spinlock_key_t key;
	bool is_nested;

	__ASSERT_NO_MSG(bt_is_work_thread());

	key = k_spin_lock(&bt_dev.async.lock);

	/* Another one is under way if a completion callback has called bt_disable() */
	is_nested = bt_dev.async.is_delivering;

	while ((op = op_find(OP_DONE, 0U)) != NULL) {
		const bt_async_done_t done = op->done;
		const int result = op->_priv.result;

		(void)sys_slist_find_and_remove(&bt_dev.async.ops, &op->_priv.node);
		/* The operation is the caller's from here on */
		op->_priv.state = OP_IDLE;
		bt_dev.async.is_delivering = true;

		k_spin_unlock(&bt_dev.async.lock, key);

		done(op, result);

		key = k_spin_lock(&bt_dev.async.lock);
	}

	bt_dev.async.is_delivering = is_nested;

	k_spin_unlock(&bt_dev.async.lock, key);
}

/* Calls the abort function of the active operations: of those that were cancelled, or of all */
static void ops_abort(int err)
{
	const uint8_t flag = (err == -ECANCELED) ? OP_FLAG_ABORT : 0U;

	while (true) {
		struct bt_async_op *op;
		k_spinlock_key_t key;

		key = k_spin_lock(&bt_dev.async.lock);

		op = op_find(OP_ACTIVE, flag);
		if (op != NULL) {
			op->_priv.flags &= ~OP_FLAG_ABORT;
		}

		k_spin_unlock(&bt_dev.async.lock, key);

		if (op == NULL) {
			return;
		}

		if (op->_priv.proc->abort != NULL) {
			op->_priv.proc->abort(op, err);
		}

		if (err != -ECANCELED) {
			bt_async_complete(op, err);
		}
	}
}

static void ops_abort_all(void)
{
	struct bt_async_op *op;
	k_spinlock_key_t key;

	key = k_spin_lock(&bt_dev.async.lock);

	while ((op = op_find(OP_QUEUED, 0U)) != NULL) {
		op_set_done(op, -EHOSTDOWN);
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	ops_abort(-EHOSTDOWN);
}

static struct bt_async_op *op_start_next(void)
{
	struct bt_async_op *op = NULL;
	k_spinlock_key_t key;

	key = k_spin_lock(&bt_dev.async.lock);

	/* None starts while bt_disable() is under way, or after the controller was lost */
	if (bt_dev.async.state == ASYNC_OPEN) {
		op = op_find(OP_QUEUED, 0U);
	}

	if (op != NULL) {
		op->_priv.state = OP_ACTIVE;
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	return op;
}

static bool async_is_down(void)
{
	k_spinlock_key_t key;
	bool is_down;

	key = k_spin_lock(&bt_dev.async.lock);
	is_down = bt_dev.async.state == ASYNC_DOWN;
	k_spin_unlock(&bt_dev.async.lock, key);

	return is_down;
}

/* Starts the next operation. Returns false if there is none. */
static bool op_run_next(void)
{
	struct bt_async_op *op;
	int result;

	op = op_start_next();
	if (op == NULL) {
		return false;
	}

	LOG_DBG("op %p", op);

	result = op->_priv.proc->start(op);
	if (result != BT_ASYNC_PENDING) {
		bt_async_complete(op, result);
	}

	return true;
}

/* Sets bt_dev.async.state. The work item has something to do then if there are operations. Without
 * them, bt_disable() does not wait for the callbacks on the workqueue.
 */
static void state_set(uint8_t state)
{
	k_spinlock_key_t key;
	bool has_ops;

	key = k_spin_lock(&bt_dev.async.lock);

	/* A controller that was lost stays so until Bluetooth is enabled again */
	if (state != ASYNC_HELD || bt_dev.async.state == ASYNC_OPEN) {
		bt_dev.async.state = state;
	}

	has_ops = !sys_slist_is_empty(&bt_dev.async.ops) || bt_dev.async.is_delivering;

	k_spin_unlock(&bt_dev.async.lock, key);

	if (has_ops) {
		work_submit();
	}
}

void bt_async_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (async_is_down()) {
		ops_abort_all();
	} else {
		ops_abort(-ECANCELED);
	}

	bt_async_deliver();

	if (op_run_next()) {
		bt_async_deliver();

		/* One operation per run, as the workqueue has other work */
		work_submit();
	}
}

void bt_async_open(void)
{
	/* The operations that a failed bt_disable() has held back go on */
	state_set(ASYNC_OPEN);
}

/* Waits for the work item, and so for what it is doing already. As all operations are carried out
 * and handed back on its workqueue, nothing else is doing so when it has run.
 */
static void work_flush(void)
{
	if (!bt_is_work_thread()) {
		struct k_work_sync sync;

		(void)k_work_flush(&bt_dev.async.work, &sync);
	}
}

void bt_async_close(void)
{
	state_set(ASYNC_HELD);
	work_flush();
}

void bt_async_down(void)
{
	state_set(ASYNC_DOWN);
}

void bt_async_abort_all(void)
{
	state_set(ASYNC_DOWN);

	if (bt_is_work_thread()) {
		/* The completion callbacks come after the callback that has called this */
		ops_abort_all();
	} else {
		work_flush();
	}
}

void bt_async_op_init(struct bt_async_op *op, bt_async_done_t done)
{
	*op = (struct bt_async_op)BT_ASYNC_OP_INIT(done);
}
