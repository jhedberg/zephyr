/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SUBSYS_BLUETOOTH_HOST_ASYNC_INTERNAL_H_
#define ZEPHYR_SUBSYS_BLUETOOTH_HOST_ASYNC_INTERNAL_H_

/* The asynchronous operations of the application, struct bt_async_op, inside the Host.
 *
 * A public function that starts an operation passes it to bt_async_submit(), with a struct
 * bt_async_proc that says how the Host carries it out. That takes a spinlock and nothing else.
 * Everything after that is done on the Bluetooth workqueue: bt_dev.async.work starts the
 * operations in the order in which they were accepted.
 *
 * That is also where operations are handed back, by bt_async_deliver(), whichever thread has
 * completed them. The callbacks of the events of the Controller come from this workqueue as well,
 * so the completion of an operation comes before them if bt_async_deliver() is called before they
 * are. And so an operation in progress stays valid on this workqueue until the next call of
 * bt_async_deliver(), also if it has completed.
 */

#include <stdbool.h>
#include <stddef.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

/* Returned by bt_async_proc.start: no result, bt_async_complete() is called later */
#define BT_ASYNC_PENDING (INT16_MAX + 1)

/* How the Host carries out the operations of a public function, a constant */
struct bt_async_proc {
	/* Carries out the operation, or starts to: its turn has come. Runs on the Bluetooth
	 * workqueue without the host lock (bt_dev_lock()), and may wait for the Controller.
	 * Returns the result, or BT_ASYNC_PENDING. An argument or a state that does not allow the
	 * operation is a result like any other.
	 */
	int (*start)(struct bt_async_op *op);

	/* Ends an operation for which start has returned BT_ASYNC_PENDING before its time. Runs on
	 * the Bluetooth workqueue without the host lock.
	 *
	 * With err -ECANCELED, the application has asked for it: the function completes the
	 * operation if it can, at once or later, and does nothing otherwise. With err -EHOSTDOWN,
	 * the operation is completed when the function has returned, which takes it out of what
	 * refers to it. NULL if there is nothing to do.
	 */
	void (*abort)(struct bt_async_op *op, int err);
};

/* The arguments that bt_async_submit() has copied into the operation */
#define BT_ASYNC_ARGS(_op, _type) ((_type *)(void *)(_op)->_priv.args)
#define BT_ASYNC_ARGS_CHECK(_type)                                                                 \
	BUILD_ASSERT(sizeof(_type) <= sizeof(((struct bt_async_op *)NULL)->_priv.args),            \
		     "The arguments do not fit into the operation")

/* Accepts an operation, from any thread. args_len bytes of args are copied into the operation
 * before the workqueue can see it. Returns what the documentation of the asynchronous operations
 * says for every function: 0, -EINVAL, -EBUSY or -EHOSTDOWN.
 */
int bt_async_submit(struct bt_async_op *op, const struct bt_async_proc *proc, const void *args,
		    size_t args_len);

/* The same for an operation for a connection, with a reference to that until it is handed back */
int bt_async_conn_submit(struct bt_conn *conn, struct bt_async_op *op,
			 const struct bt_async_proc *proc, const void *args, size_t args_len);

/* Completes an operation that has started, from any context. Only the first call after a start
 * counts. The operation must be known to be in progress, as it is on the Bluetooth workqueue until
 * bt_async_deliver() is called: elsewhere it is not to be touched after this.
 */
void bt_async_complete(struct bt_async_op *op, int result);

/* Completes the operations for the connection that have started with proc. Called in any thread. */
void bt_async_conn_complete(struct bt_conn *conn, const struct bt_async_proc *proc, int result);

/* The first of them, or NULL. The operation is valid on the Bluetooth workqueue. */
struct bt_async_op *bt_async_conn_find(struct bt_conn *conn, const struct bt_async_proc *proc);

/* Completes all operations for a connection that is gone, with success, and hands them back, with
 * those that their completion callbacks submit. There is none left then, unless another thread
 * goes on to submit some. Called on the Bluetooth workqueue before the callback that tells of the
 * disconnection.
 */
void bt_async_conn_end_all(struct bt_conn *conn);

/* Hands back all operations that have completed, on the Bluetooth workqueue. Called before the
 * callback of an event that the application is to be told after them. They would be handed back by
 * bt_dev.async.work otherwise.
 */
void bt_async_deliver(void);

/* The Host is ready: operations are accepted */
void bt_async_open(void);

/* bt_disable() has begun: operations are refused, and those that have not started stay where they
 * are, for bt_async_open() if the disable fails, or bt_async_abort_all(). Waits for the one that
 * is being started, unless that calls this.
 */
void bt_async_close(void);

/* Completes all operations with -EHOSTDOWN, after bt_async_close(), and hands them back. Those with
 * a completion callback only follow later if this is called on the Bluetooth workqueue, where a
 * callback is what has called bt_disable().
 */
void bt_async_abort_all(void);

/* The Controller has stopped responding, or was reset: refuses and completes all operations, from
 * any context, without waiting for it.
 */
void bt_async_down(void);

/* The handler of bt_dev.async.work */
void bt_async_work_handler(struct k_work *work);

#endif /* ZEPHYR_SUBSYS_BLUETOOTH_HOST_ASYNC_INTERNAL_H_ */
