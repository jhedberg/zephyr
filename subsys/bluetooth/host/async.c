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
#include "conn_internal.h"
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
/* Completed, and bt_async_wait() has not returned the result yet */
#define OP_FLAG_RESULT BIT(1)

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

static bool op_has_waiter(const struct bt_async_op *op)
{
	return op->done == BT_ASYNC_WAITABLE;
}

#if defined(CONFIG_POLL)
/* The completion callback of struct bt_async_poll_op */
void bt_priv_async_raise(struct bt_async_op *op, int result)
{
	struct bt_async_poll_op *poll_op = CONTAINER_OF(op, struct bt_async_poll_op, op);

	/* It is the thread's from here on */
	(void)k_poll_signal_raise(&poll_op->poll_signal, result);
}
#endif /* CONFIG_POLL */

/* Only its address is used */
void bt_priv_async_wait(struct bt_async_op *op, int result)
{
	ARG_UNUSED(result);

	__ASSERT(false, "Operation %p has no completion callback", op);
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

/* The first operation that has completed, or the first of those that a thread waits for, or NULL.
 * Called with the lock held.
 */
static struct bt_async_op *op_find_done(bool only_waiters)
{
	sys_snode_t *node;

	SYS_SLIST_FOR_EACH_NODE(&bt_dev.async.ops, node) {
		struct bt_async_op *op = op_of(node);

		if (op->_priv.state == OP_DONE && (!only_waiters || op_has_waiter(op))) {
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

/* conn is the connection that the operation is for, or NULL */
static int op_submit(struct bt_conn *conn, struct bt_async_op *op, const struct bt_async_proc *proc,
		     const void *args, size_t args_len)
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
		op->_priv.conn = conn;
		/* A result that nobody has asked for is gone */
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

int bt_async_submit(struct bt_async_op *op, const struct bt_async_proc *proc, const void *args,
		    size_t args_len)
{
	return op_submit(NULL, op, proc, args, args_len);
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

int bt_async_conn_submit(struct bt_conn *conn, struct bt_async_op *op,
			 const struct bt_async_proc *proc, const void *args, size_t args_len)
{
	int err;

	if (bt_conn_ref(conn) == NULL) {
		/* The caller has no reference to it */
		return -EINVAL;
	}

	err = op_submit(conn, op, proc, args, args_len);
	if (err != 0) {
		bt_conn_unref(conn);
	}

	return err;
}

/* The first operation for the connection that has started with proc and has not completed, or NULL.
 * Called with the lock held.
 */
static struct bt_async_op *conn_op_find(struct bt_conn *conn, const struct bt_async_proc *proc)
{
	sys_snode_t *node;

	SYS_SLIST_FOR_EACH_NODE(&bt_dev.async.ops, node) {
		struct bt_async_op *op = op_of(node);

		if (op->_priv.state == OP_ACTIVE && op->_priv.conn == conn &&
		    op->_priv.proc == proc) {
			return op;
		}
	}

	return NULL;
}

void bt_async_conn_complete(struct bt_conn *conn, const struct bt_async_proc *proc, int result)
{
	struct bt_async_op *op;
	k_spinlock_key_t key;

	key = k_spin_lock(&bt_dev.async.lock);

	while ((op = conn_op_find(conn, proc)) != NULL) {
		op_set_done(op, result);
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	work_submit();
}

struct bt_async_op *bt_async_conn_find(struct bt_conn *conn, const struct bt_async_proc *proc)
{
	struct bt_async_op *op;
	k_spinlock_key_t key;

	key = k_spin_lock(&bt_dev.async.lock);
	op = conn_op_find(conn, proc);
	k_spin_unlock(&bt_dev.async.lock, key);

	return op;
}

/* Completes all operations for a connection that is gone, which is what they were for. Returns
 * whether there were any.
 */
static bool conn_ops_end(struct bt_conn *conn)
{
	bool has_ops = false;
	k_spinlock_key_t key;
	sys_snode_t *node;

	key = k_spin_lock(&bt_dev.async.lock);

	SYS_SLIST_FOR_EACH_NODE(&bt_dev.async.ops, node) {
		struct bt_async_op *op = op_of(node);

		if (op->_priv.conn == conn && op->_priv.state != OP_DONE) {
			op_set_done(op, 0);
			has_ops = true;
		}
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	return has_ops;
}

void bt_async_conn_end_all(struct bt_conn *conn)
{
	(void)conn_ops_end(conn);

	/* The completion callbacks can submit others for the connection, also those of operations
	 * that had completed before this
	 */
	do {
		bt_async_deliver();
	} while (conn_ops_end(conn));
}

/* Wakes the threads in bt_async_wait(), each of which looks at its own operation */
static void waiters_wake(void)
{
	/* The mutex keeps this from coming between a thread's look at its operation and its wait.
	 * None of these can fail.
	 */
	(void)k_mutex_lock(&bt_dev.async.wait_lock, K_FOREVER);
	(void)k_condvar_broadcast(&bt_dev.async.wait_cond);
	(void)k_mutex_unlock(&bt_dev.async.wait_lock);
}

static void ops_deliver(bool only_waiters)
{
	struct bt_async_op *op;
	k_spinlock_key_t key;
	bool is_nested;

	__ASSERT_NO_MSG(bt_is_work_thread());

	key = k_spin_lock(&bt_dev.async.lock);

	/* Another one is under way if a completion callback has called bt_disable() */
	is_nested = bt_dev.async.is_delivering;

	while ((op = op_find_done(only_waiters)) != NULL) {
		const bt_async_done_t done = op->done;
		struct bt_conn *conn = op->_priv.conn;
		const int result = op->_priv.result;
		const bool has_waiter = op_has_waiter(op);

		(void)sys_slist_find_and_remove(&bt_dev.async.ops, &op->_priv.node);
		bt_dev.async.is_delivering = true;

		k_spin_unlock(&bt_dev.async.lock, key);

		if (conn != NULL) {
			bt_conn_unref(conn);
		}

		key = k_spin_lock(&bt_dev.async.lock);

		/* The operation is the caller's from here on */
		op->_priv.state = OP_IDLE;
		op->_priv.flags = has_waiter ? OP_FLAG_RESULT : 0U;

		k_spin_unlock(&bt_dev.async.lock, key);

		if (has_waiter) {
			waiters_wake();
		} else {
			done(op, result);
		}

		key = k_spin_lock(&bt_dev.async.lock);
	}

	bt_dev.async.is_delivering = is_nested;

	k_spin_unlock(&bt_dev.async.lock, key);
}

void bt_async_deliver(void)
{
	ops_deliver(false);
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

/* Whether another operation for the same connection is in progress: those behind it are judged by
 * what it has left. Called with the lock held.
 */
static bool op_is_held(const struct bt_async_op *op)
{
	sys_snode_t *node;

	SYS_SLIST_FOR_EACH_NODE(&bt_dev.async.ops, node) {
		const struct bt_async_op *other = op_of(node);

		if (op->_priv.conn != NULL && other->_priv.conn == op->_priv.conn &&
		    other->_priv.state == OP_ACTIVE) {
			return true;
		}
	}

	return false;
}

/* Whether the operation has its turn. There is none while bt_disable() is under way, or after the
 * controller was lost. Called with the lock held.
 */
static bool op_can_start(const struct bt_async_op *op)
{
	return op->_priv.state == OP_QUEUED && bt_dev.async.state == ASYNC_OPEN && !op_is_held(op);
}

static struct bt_async_op *op_start_next(void)
{
	struct bt_async_op *op = NULL;
	k_spinlock_key_t key;
	sys_snode_t *node;

	key = k_spin_lock(&bt_dev.async.lock);

	SYS_SLIST_FOR_EACH_NODE(&bt_dev.async.ops, node) {
		if (op_can_start(op_of(node))) {
			op = op_of(node);
			op->_priv.state = OP_ACTIVE;
			break;
		}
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
		ops_abort_all();

		/* The completion callbacks come after the callback that has called this */
		ops_deliver(true);
	} else {
		work_flush();
	}
}

#if defined(CONFIG_ASSERT)
/* The calling thread is one of the application, and not one that the operations or their callbacks
 * run in, or that runs other work of the Host
 */
static bool thread_can_wait(void)
{
	return !bt_is_work_thread() && k_current_get() != k_work_queue_thread_get(&k_sys_work_q);
}
#endif /* CONFIG_ASSERT */

/* Gets the result of an operation once */
static int result_take(struct bt_async_op *op, int *result)
{
	k_spinlock_key_t key;
	int err = 0;

	key = k_spin_lock(&bt_dev.async.lock);

	if (op->_priv.state != OP_IDLE) {
		err = -EAGAIN;
	} else if ((op->_priv.flags & OP_FLAG_RESULT) == 0U) {
		err = -EINVAL;
	} else {
		op->_priv.flags = 0U;
		*result = op->_priv.result;
	}

	k_spin_unlock(&bt_dev.async.lock, key);

	return err;
}

int bt_async_wait(struct bt_async_op *op, k_timeout_t timeout, int *result)
{
	const k_timepoint_t end = sys_timepoint_calc(timeout);
	bool is_over = false;
	int err;

	__ASSERT(K_TIMEOUT_EQ(timeout, K_NO_WAIT) || thread_can_wait(),
		 "Operation %p is waited for in a callback or work item of the Host", op);

	if (!op_has_waiter(op)) {
		return -EINVAL;
	}

	if (K_TIMEOUT_EQ(timeout, K_NO_WAIT)) {
		return result_take(op, result);
	}

	(void)k_mutex_lock(&bt_dev.async.wait_lock, K_FOREVER);

	err = result_take(op, result);
	while (err == -EAGAIN && !is_over) {
		/* Woken for each operation that a thread waits for */
		is_over = k_condvar_wait(&bt_dev.async.wait_cond, &bt_dev.async.wait_lock,
					 sys_timepoint_timeout(end)) != 0;
		err = result_take(op, result);
	}

	(void)k_mutex_unlock(&bt_dev.async.wait_lock);

	return err;
}

void bt_async_op_init(struct bt_async_op *op, bt_async_done_t done)
{
	*op = (struct bt_async_op)BT_ASYNC_OP_INIT(done);
}
