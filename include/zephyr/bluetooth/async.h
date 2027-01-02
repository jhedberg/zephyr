/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Asynchronous Bluetooth operations
 */

#ifndef ZEPHYR_INCLUDE_BLUETOOTH_ASYNC_H_
#define ZEPHYR_INCLUDE_BLUETOOTH_ASYNC_H_

/**
 * @brief Asynchronous Bluetooth operations
 *
 * @defgroup bt_async Asynchronous operations
 * @ingroup bluetooth
 * @since 4.6
 * @version 0.1.0
 *
 * The functions of the Host whose names end in @c _async start an operation and return without
 * waiting for it. They need @kconfig{CONFIG_BT_ASYNC_API}, and take a struct bt_async_op as their
 * last argument, which the caller owns and in which the Host keeps all that the operation needs.
 * The rules below are the same for all of them.
 *
 * <b>Submission.</b> Such a function may be called from any thread, which includes the callbacks
 * of the Host, the completion callback of another operation and work items, but not from an
 * interrupt handler. It does not wait for the Controller, the peer or a buffer. An error that can
 * be told at once is returned by the call. Each function lists its own, and these have the same
 * meaning everywhere:
 *
 * - 0: The operation is accepted. It completes exactly once, whatever happens to it.
 * - -EINVAL: An argument is invalid, which includes an object of a type that the function is not
 *   for, or the @c done member of the operation is NULL.
 * - -EBUSY: The operation is in progress, or another one has borrowed the parameters of the GATT
 *   procedure.
 * - -EHOSTDOWN: Bluetooth is not enabled, is being disabled, or the Controller has stopped
 *   responding.
 * - -ENOTCONN: The connection or the channel is not up, or is being disconnected.
 * - -ENOTSUP: The Host, or the build, does not support what the arguments ask for.
 *
 * A call that returns an error changes nothing, and no completion follows. What depends on the
 * state of the Host, of an object or of the peer, such as the security of a connection, is judged
 * once more when the turn of the operation has come. So an operation completes with an error that
 * the call could have returned only if that state has changed since. A completion callback can
 * therefore submit its operation again whatever the result is: if it would fail at once, the call
 * is refused.
 *
 * <b>Order.</b> An operation that is accepted after a disconnect of the same connection waits until
 * that has completed, and is judged by the state that it finds then, also if the disconnect has
 * failed. Once it has started, only another disconnect is accepted. Others for one connection can
 * be in progress side by side, and which of them wait for each other is not part of the API, unless
 * the functions say so. What is to come after the completion of one, such as a disconnect after the
 * last data, is submitted then.
 *
 * While an operation has borrowed the parameters of a GATT procedure, all other functions refuse
 * them with -EBUSY. An operation is refused as well while a synchronous procedure is using them.
 * The same holds for a synchronous write and an operation that writes, on one connection and in
 * several parts each: the later one is refused with -EBUSY.
 *
 * <b>Completion.</b> Each function lists its own results. 0 is success, and a negative value an
 * error number. These have the same meaning everywhere:
 *
 * - -ECANCELED: bt_async_cancel() has ended the operation. What it was for has not happened, and
 *   will not.
 * - -EINPROGRESS: bt_async_cancel() has ended the operation when what it was for could not be
 *   stopped any more. That goes on without the operation.
 * - -ENOTCONN: The connection or the channel was gone or being disconnected, or went before the
 *   operation had completed.
 * - -EHOSTDOWN: bt_disable() ended the operation, or the Controller has stopped responding. That
 *   takes precedence over -ENOTCONN. In the second case nothing works before a thread of the
 *   application has called bt_disable(), which does not wait for the Controller then, and
 *   bt_enable(). Any other synchronous function that waits for a command in such a thread raises an
 *   assertion, as it does without operations.
 *
 * The completion comes before the callbacks for what it leads to that the function names. Any other
 * callback can come first. The callbacks that are part of a procedure always come before its
 * completion: those for the data of a read and a discovery, and bt_gatt_cb.att_mtu_updated, also
 * for the ATT_MTU that a new connection starts with. Notifications can come before and after the
 * completion of a subscribe.
 *
 * All operations of a connection complete before its bt_conn_cb.disconnected callback: the
 * application can release there the memory that they are in, and what they have borrowed. From the
 * time that the Host ends them, each call for the connection returns -ENOTCONN, in the completion
 * callbacks and in any other thread.
 *
 * <b>Being told.</b> The completion callback of an operation, bt_async_op.done, is invoked as other
 * callbacks of the Host are, see
 * @rstref{Callback execution contexts <bluetooth_callback_contexts>}. What a completion callback
 * can depend on, and what not, is described with @ref bt_async_done_t. For an operation with
 * @ref BT_ASYNC_WAITABLE, a thread of the application waits with bt_async_wait().
 *
 * <b>Lifetime.</b> From a call that returned 0 until the completion, the operation belongs to the
 * Host. So does what the function documents as borrowed, such as the value of a notification: it
 * must stay where it is and must not be changed. Nothing else ends this, neither a cancel nor a
 * timeout of the caller. Arguments that are not documented as borrowed are copied. The operation
 * belongs to the caller again when the completion callback is invoked, and the callback can submit
 * it again or free it. With @ref BT_ASYNC_WAITABLE, this is so when bt_async_wait() has returned 0.
 *
 * <b>bt_disable().</b> No operation is accepted from the time that bt_disable() has started to
 * tear down the Host. When it has returned with success, every operation has its result. Called
 * from a thread of the application, it has also waited for the completion callbacks to return, so
 * all operations belong to their owners, and the caller must not hold what the callbacks wait for.
 * Called from a callback of the Host or from a work item, it may not be able to wait for them: an
 * operation whose callback has not been invoked yet still belongs to the Host then, as does one
 * whose own callback for data has called bt_disable(), until that has returned. An operation with
 * @ref BT_ASYNC_WAITABLE has its result in all other cases.
 *
 * If bt_disable() fails before the Host has been torn down, for example because the Controller
 * refuses to be reset, the operations stay in progress. It has discarded what the Host had received
 * and not handled yet: an operation that was waiting for that only completes when bt_disable() is
 * called again and succeeds. If bt_disable() fails because the HCI driver cannot be closed, which
 * comes last, the operations have completed with -EHOSTDOWN, and none is accepted before
 * bt_disable() and bt_enable() have succeeded.
 * @{
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Circular: bt_async_done_t takes a pointer to the operation, which has a bt_async_done_t */
struct bt_async_op;

/** @brief Completion callback of an asynchronous operation.
 *
 *  Invoked once for each time that the operation was accepted. The operation belongs to the caller
 *  again: the callback can submit it again, submit others, or release the memory that it is in.
 *  It can be invoked before the call that submitted the operation has returned.
 *
 *  It is a callback of the Host like the others, and may block under the conditions that
 *  @rstref{Callback execution contexts <bluetooth_callback_contexts>} describes. It must not wait
 *  for anything that takes another callback or completion of the Host, and so not wait with
 *  bt_async_wait().
 *
 *  Which thread invokes it is not part of the API and may change, and so its priority and its
 *  stack. Nor does an application depend on the Host doing nothing else until the callback has
 *  returned.
 *
 *  Completion callbacks for one controller are invoked one at a time. The next one waits until the
 *  callback has returned, and so does every callback that comes after it in the order that
 *  @ref bt_async describes. Any other callback of the Host can be invoked meanwhile in another
 *  thread, so what both use needs protection.
 *
 *  @param op     The operation. CONTAINER_OF() finds the object that it is part of.
 *  @param result Result of the operation: 0, or one of the errors that the function lists.
 */
typedef void (*bt_async_done_t)(struct bt_async_op *op, int result);

/** @cond INTERNAL_HIDDEN */
/* The size, in words, of the arguments that a function keeps in the operation. The structures are
 * in the source files of the functions.
 */
#define BT_PRIV_ASYNC_ARG_WORDS 9
/** @endcond */

/** @cond INTERNAL_HIDDEN */
void bt_priv_async_wait(struct bt_async_op *op, int result);
void bt_priv_async_raise(struct bt_async_op *op, int result);
/** @endcond */

/** @brief Make an operation waitable.
 *
 *  Passed in place of a completion callback. A thread gets the result with bt_async_wait().
 *  Starting the operation never blocks.
 */
#define BT_ASYNC_WAITABLE bt_priv_async_wait

/** @brief Asynchronous operation.
 *
 *  Its owner initializes it once, before the first use, with BT_ASYNC_OP_DEFINE(),
 *  BT_ASYNC_OP_INIT() or bt_async_op_init(). The same operation can then be used again and again,
 *  for different functions and objects, but only for one at a time. It must not be moved or copied
 *  while it is in progress. The size and the content of its private part are not part of the API.
 *
 *  The completion callback is told the result. With @ref BT_ASYNC_WAITABLE in its place, a
 *  thread gets the result with bt_async_wait():
 *
 *  @code{.c}
 *  BT_ASYNC_OP_DEFINE(op, BT_ASYNC_WAITABLE);
 *  int result;
 *  int err;
 *
 *  err = bt_foo_async(foo, &op);
 *  if (err == 0) {
 *          (void)bt_async_wait(&op, K_FOREVER, &result);
 *  }
 *  @endcode
 *
 *  A function that has the operation on its stack must not return before bt_async_wait() has
 *  returned 0. To give up after some time, it cancels the operation, and then waits without a
 *  timeout. How long that can take is up to the function that the operation was submitted with. The
 *  result can be what it would have been without the cancel:
 *
 *  @code{.c}
 *  if (bt_async_wait(&op, K_SECONDS(1), &result) == -EAGAIN) {
 *          bt_async_cancel(&op);
 *          (void)bt_async_wait(&op, K_FOREVER, &result);
 *  }
 *  @endcode
 *
 *  The operation has its result before the callbacks that come after the completion are invoked,
 *  but the thread may only run after them: the @c disconnected callback of a connection, for
 *  example, can come before the thread learns that the disconnect has completed. So that callback
 *  must not release an operation that a thread waits for.
 */
struct bt_async_op {
	/** Completion callback, or @ref BT_ASYNC_WAITABLE. Not to be changed while the operation
	 *  is in progress.
	 */
	bt_async_done_t done;

	/** @cond INTERNAL_HIDDEN */
	struct {
		sys_snode_t node;
		const struct bt_async_proc *proc;
		/* The connection that the operation is for, or NULL */
		struct bt_conn *conn;
		int16_t result;
		uint8_t state;
		uint8_t flags;
		/* For the function that the operation is for, as is args */
		uint8_t step;
		uint8_t pins;
		uintptr_t args[BT_PRIV_ASYNC_ARG_WORDS];
	} _priv;
	/** @endcond */
};

/** @brief Initializer of an asynchronous operation.
 *
 *  For one that is a part of a static object, for example.
 *
 *  @param _done Completion callback, a @ref bt_async_done_t, or @ref BT_ASYNC_WAITABLE.
 */
#define BT_ASYNC_OP_INIT(_done) { .done = (_done) }

/** @brief Define and initialize an asynchronous operation.
 *
 *  @code{.c}
 *  static BT_ASYNC_OP_DEFINE(op, op_done);
 *  @endcode
 *
 *  @param _name Name of the struct bt_async_op.
 *  @param _done Completion callback, a @ref bt_async_done_t, or @ref BT_ASYNC_WAITABLE.
 */
#define BT_ASYNC_OP_DEFINE(_name, _done) struct bt_async_op _name = BT_ASYNC_OP_INIT(_done)

/** @brief Initialize an asynchronous operation.
 *
 *  For one that is a part of an object that the application allocates, for example. Not to be
 *  called while the operation is in progress.
 *
 *  @param op   Operation.
 *  @param done Completion callback, or @ref BT_ASYNC_WAITABLE.
 */
void bt_async_op_init(struct bt_async_op *op, bt_async_done_t done);

/** @brief Wait for an operation, or check whether it has completed.
 *
 *  Each result is returned once. One thread at a time does that, before it submits the operation
 *  again and before it releases it.
 *
 *  The thread must not be aborted while it is in this function.
 *
 *  A callback of the Host, or a work item on the system workqueue, may hold up what the operation
 *  needs to complete, and must not wait: it can only check, with K_NO_WAIT. In a build with
 *  assertions, a wait on the Bluetooth workqueue or the system workqueue is found, but not one in a
 *  callback that is invoked in another thread.
 *
 *  @param[in]  op      Operation with @ref BT_ASYNC_WAITABLE, which a function has accepted.
 *  @param[in]  timeout How long to wait.
 *  @param[out] result  Result of the operation, if 0 is returned.
 *
 *  @retval 0       The operation has completed, and belongs to the caller again.
 *  @retval -EAGAIN The operation has not completed within @p timeout. It goes on.
 *  @retval -EINVAL There is nothing to wait for: the operation has a completion callback, was not
 *                  accepted, or its result has been returned already. A result that has not been
 *                  returned stays there until the operation is accepted again, also if that is
 *                  refused in between.
 */
int bt_async_wait(struct bt_async_op *op, k_timeout_t timeout, int *result);

/** @brief Cancel an asynchronous operation.
 *
 *  A request, which can come too late. The operation completes in either case, and its result
 *  tells: -ECANCELED or -EINPROGRESS as described for all operations, or what it would have been
 *  without the cancel. An operation that has not started is not started any more. For one that
 *  has, the function that it was submitted with documents what a cancel does, and what the
 *  operation can still wait for.
 *
 *  Nothing happens to an operation that is not in progress. The caller makes sure that the
 *  operation has not been released, and that it has not been submitted again since the caller
 *  decided to cancel it, as this call would then cancel the new one. If its completion callback
 *  submits it again, the operation is cancelled in a completion callback, or the callback submits
 *  it once more when the result is -ECANCELED.
 *
 *  Can be called from any context.
 *
 *  @param op The operation.
 */
void bt_async_cancel(struct bt_async_op *op);

/** @brief Asynchronous operation that a thread waits for with k_poll().
 *
 *  For a thread that waits for several operations, or for other things at the same time. The
 *  operation in it is what the functions take that start one. It has a completion callback of the
 *  Host, which raises the signal next to it:
 *
 *  @code{.c}
 *  static BT_ASYNC_POLL_OP_DEFINE(poll_op);
 *  struct k_poll_event events[] = {
 *          BT_ASYNC_POLL_EVENT_INITIALIZER(&poll_op),
 *          K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_MSGQ_DATA_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY,
 *                                   &msgq),
 *  };
 *
 *  err = bt_foo_async(foo, &poll_op.op);
 *  ...
 *  (void)k_poll(events, ARRAY_SIZE(events), K_FOREVER);
 *  if (bt_async_poll_result(&poll_op, &result) == 0) {
 *          ...
 *  }
 *  @endcode
 *
 *  It is used again after bt_async_poll_result() has returned 0. The threads that must not wait are
 *  the same as for bt_async_wait().
 *
 *  Needs @kconfig{CONFIG_POLL}.
 */
struct bt_async_poll_op {
	/** Operation. Its completion callback is not to be changed. */
	struct bt_async_op op;

	/** Raised with the result when the operation has completed */
	struct k_poll_signal poll_signal;
};

/** @brief Initializer of an operation for k_poll().
 *
 *  @param _obj The struct bt_async_poll_op that is initialized.
 */
#define BT_ASYNC_POLL_OP_INIT(_obj)                                                                \
	{                                                                                          \
		.op = BT_ASYNC_OP_INIT(bt_priv_async_raise),                                       \
		.poll_signal = K_POLL_SIGNAL_INITIALIZER((_obj).poll_signal),                      \
	}

/** @brief Define and initialize an operation for k_poll().
 *
 *  @code{.c}
 *  static BT_ASYNC_POLL_OP_DEFINE(poll_op);
 *  @endcode
 *
 *  @param _name Name of the struct bt_async_poll_op.
 */
#define BT_ASYNC_POLL_OP_DEFINE(_name) struct bt_async_poll_op _name = BT_ASYNC_POLL_OP_INIT(_name)

/** @brief Initializer of the event for k_poll() that an operation has completed.
 *
 *  @param _poll_op Pointer to the struct bt_async_poll_op.
 */
#define BT_ASYNC_POLL_EVENT_INITIALIZER(_poll_op)                                                  \
	K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY,                      \
				 &(_poll_op)->poll_signal)

/** @brief Initialize an operation for k_poll().
 *
 *  Not to be called while the operation is in progress.
 *
 *  @param poll_op Operation for k_poll().
 */
static inline void bt_async_poll_op_init(struct bt_async_poll_op *poll_op)
{
	bt_async_op_init(&poll_op->op, bt_priv_async_raise);
	k_poll_signal_init(&poll_op->poll_signal);
}

/** @brief Get the result of an operation for k_poll(), if it has completed.
 *
 *  Never waits. Each result is returned once, before the operation is submitted again.
 *
 *  @param[in]  poll_op Operation for k_poll().
 *  @param[out] result  Result of the operation, if 0 is returned.
 *
 *  @retval 0       The operation has completed, and belongs to the caller again.
 *  @retval -EAGAIN The operation has not completed, or its result has been returned already.
 */
static inline int bt_async_poll_result(struct bt_async_poll_op *poll_op, int *result)
{
	unsigned int signaled;

	k_poll_signal_check(&poll_op->poll_signal, &signaled, result);
	if (signaled == 0U) {
		return -EAGAIN;
	}

	k_poll_signal_reset(&poll_op->poll_signal);

	return 0;
}

#ifdef __cplusplus
}
#endif

/** @} */

#endif /* ZEPHYR_INCLUDE_BLUETOOTH_ASYNC_H_ */
