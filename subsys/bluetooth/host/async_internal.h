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
 * bt_async_deliver(), also if it has completed, and beyond that while it is pinned.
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

	/* Releases what the operation still owns, or NULL. Runs on the Bluetooth workqueue
	 * without the host lock, right before the operation is handed back.
	 */
	void (*drop)(struct bt_async_op *op);

	/* It is there to end the connection, so it has succeeded when that is gone. The operations
	 * behind it for the same connection start when it has completed, and it does not wait for
	 * others itself but those that are for the same: a peer that does not respond cannot keep
	 * it from starting.
	 */
	bool ends_conn;

	/* Whether an operation in progress keeps another one with the same description, for the
	 * same connection, from starting. NULL if none does. Called under a spinlock.
	 */
	bool (*holds)(const struct bt_async_op *op, const struct bt_async_op *next);

	/* What an operation that is not for a connection changes, see bt_async_sync_begin(), or
	 * NULL. Called under a spinlock.
	 */
	const void *(*object)(const struct bt_async_op *op);

	/* It sets the address of the object */
	bool sets_addr;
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

/* Keeps an operation from being handed back while code of the application runs that is part of it,
 * as a callback for the data of a read: that code may do something that completes the operation,
 * and have others handed back. An operation is pinned for its start function too. Only used on the
 * Bluetooth workqueue.
 */
void bt_async_pin(struct bt_async_op *op);

/* Returns true if the operation goes on, or false if it has completed */
bool bt_async_unpin(struct bt_async_op *op);

/* The application has asked for a cancel since the operation was accepted */
bool bt_async_is_cancelled(const struct bt_async_op *op);

/* Whether the operation is one that the caller looks for. Called under a spinlock. */
typedef bool (*bt_async_match_t)(struct bt_async_op *op, const void *arg);

/* An operation that has been accepted and has not completed matches. Called in any thread. */
bool bt_async_any(bt_async_match_t match, const void *arg);

/* Completes the operations for the connection that have started with proc, and for which match, if
 * that is not NULL, returns true. Called in any thread.
 */
void bt_async_conn_complete(struct bt_conn *conn, const struct bt_async_proc *proc,
			    bt_async_match_t match, const void *arg, int result);

/* The same for those that have not started */
void bt_async_conn_flush(struct bt_conn *conn, const struct bt_async_proc *proc,
			 bt_async_match_t match, const void *arg, int err);

/* The first of those that have started, or NULL. The operation is valid on the Bluetooth
 * workqueue, or for as long as something else keeps it from completing.
 */
struct bt_async_op *bt_async_conn_find(struct bt_conn *conn, const struct bt_async_proc *proc,
				       bt_async_match_t match, const void *arg);

/* Completes all operations for a connection that is gone, or that has not come up, from any thread.
 * Followed by bt_async_deliver() before the callback that tells of that.
 */
void bt_async_conn_end(struct bt_conn *conn);

/* The same on the Bluetooth workqueue, for a connection that is gone: hands them back as well, with
 * those that their completion callbacks submit. There is none left then, unless another thread
 * goes on to submit some.
 */
void bt_async_conn_end_all(struct bt_conn *conn);

/* Hands back all operations that have completed, on the Bluetooth workqueue. Called before the
 * callback of an event that the application is to be told after them. They would be handed back by
 * bt_dev.async.work otherwise.
 */
void bt_async_deliver(void);

/* Commands are on their way for the operation that is being started, or are not any more. Until
 * then it is not finished being started: see bt_async_sync_begin() and bt_async_host_begin(). The
 * Host can also do that by itself, see bt_gap_async_host_start().
 */
void bt_async_cmds_begin(struct bt_async_op *op);
void bt_async_cmds_end(void);

/* bt_disable() has torn down the Host, or the controller has stopped responding */
bool bt_async_is_down(void);

/* What bt_async_proc.object returns, if not an advertising set */
#define BT_ASYNC_SCANNER    UINT_TO_POINTER(1U)
#define BT_ASYNC_INITIATOR  UINT_TO_POINTER(2U)
#define BT_ASYNC_ADVERTISER UINT_TO_POINTER(3U)

/* For bt_async_sync_begin(): whatever the operation changes */
#define BT_ASYNC_ANY UINT_TO_POINTER(4U)

/* A synchronous function that scans, advertises or connects begins. No operation that does starts
 * before it calls bt_async_sync_end(): they keep their places, and nobody waits. Called in any
 * thread.
 *
 * Returns -EBUSY if an operation that changes the same object is being started, also when its
 * commands are on their way. object can be NULL to not be refused. The scanner, the initiator and,
 * with privacy or without extended advertising, the advertiser have one random address in common:
 * with sets_addr, -EBUSY is also returned if an operation that sets that is being started for
 * another one of them.
 */
int bt_async_sync_begin(const void *object, bool sets_addr);

/* What the Host does by itself, and puts off for an operation or a synchronous function */
#define BT_ASYNC_DEFER_SCAN      BIT(0) /* Has the scanner run as its users want */
#define BT_ASYNC_DEFER_ID        BIT(1) /* Changes the resolving list, see BT_DEV_ID_PENDING */
#define BT_ASYNC_DEFER_INITIATOR BIT(2) /* Creates a connection, or goes on with that */
#define BT_ASYNC_DEFER_RPA       BIT(3) /* Changes the private addresses */

/* The Host is about to do one of these. Returns false if it has to wait for an operation that is
 * being started or, on the Bluetooth workqueue, for a synchronous function that another thread is
 * in the middle of. It is done on that workqueue afterwards then, before another operation starts.
 * Otherwise, bt_async_sync_end() follows, as after bt_async_sync_begin(). Called in any thread.
 */
bool bt_async_host_begin(uint8_t what);

/* What was put off has been done meanwhile */
void bt_async_host_done(uint8_t what);

/* Does what was put off, on the Bluetooth workqueue */
void bt_gap_async_deferred(uint8_t what);

/* The operation whose commands have completed goes on, on the Bluetooth workqueue, unless something
 * that the controller has sent before the last response still waits to be handled. This is called
 * again when that has been.
 */
void bt_gap_async_go_on(void);

/* bt_disable() has torn down the Host, or the controller has stopped responding: what the Host does
 * by itself, see bt_gap_async_host_start(), ends as the operations do
 */
void bt_gap_async_down(void);

/* Returns the result, for the function to return */
int bt_async_sync_end(int result);

/* The code of a public function that has to look out for operations: a function of its own that the
 * public one calls. In a build without operations it is the public one, so that is as if there were
 * none. BT_ASYNC_INNER_FN() defines it, and BT_ASYNC_INNER() is its name.
 */
#if defined(CONFIG_BT_ASYNC_API)
#define BT_ASYNC_INNER(_name)    _name##_inner
#define BT_ASYNC_INNER_FN(_name) static int _name##_inner
#else
#define BT_ASYNC_INNER(_name)    _name
#define BT_ASYNC_INNER_FN(_name) int _name
#endif /* CONFIG_BT_ASYNC_API */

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
