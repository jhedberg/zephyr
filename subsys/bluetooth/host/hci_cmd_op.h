/* hci_cmd_op.h - Bluetooth host asynchronous HCI command operation */

/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SUBSYS_BLUETOOTH_HOST_HCI_CMD_OP_H_
#define ZEPHYR_SUBSYS_BLUETOOTH_HOST_HCI_CMD_OP_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/net_buf.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>


/* This header is kept free of host-only Kconfig dependencies so that
 * conn_internal.h can embed the operation in struct bt_conn in any build.
 */

struct bt_hci_cmd_op;
struct bt_hci_cmd_state_set;

/** @brief Parameter encoder of an asynchronous HCI command.
 *
 *  Called when the command has been given a command buffer. The buffer is
 *  empty, with headroom reserved for the packet indicator and the HCI command
 *  header: add the command parameters with the net_buf API. The buffer holds
 *  up to @kconfig{CONFIG_BT_BUF_CMD_TX_SIZE} bytes of parameters.
 *
 *  Runs on the TX processor with the host lock (bt_dev_lock()) held, so the
 *  encoder can safely read state that is only written with that lock held.
 *  The encoder must not block or send commands. While it runs, bt_hci_cmd_op_cancel()
 *  cannot hand the operation back to the caller.
 *
 *  The encoder finds its context, the object that the operation is embedded
 *  in, with CONTAINER_OF(). An operation has no context pointer, as that would
 *  add a word to every object that has an operation.
 *
 *  @param buf Command buffer to fill.
 *  @param op  The operation.
 *
 *  @return 0 when the parameters have been added, or a negative error number
 *          when the command no longer applies and must not be sent. The
 *          operation then completes with -ECANCELED.
 */
typedef int (*bt_hci_cmd_encode_t)(struct net_buf *buf, struct bt_hci_cmd_op *op);

/** @brief Handler of the return parameters of an asynchronous HCI command.
 *
 *  Called when the controller has responded to the command with success, or
 *  has refused the command of a step with BT_HCI_CMD_STEP_OPTIONAL. For a
 *  Command Complete event, @p rp holds its return parameters, starting with
 *  the status; for a Command Status event, @p rp is empty. It is called before
 *  the command buffer is released and before the operation is handed back.
 *  bt_hci_cmd_op_status() already returns the status at this point.
 *
 *  Runs in the context where the response arrives: the receive context of the
 *  HCI driver, with the scheduler locked. That can be inside the driver's
 *  send() while the TX processor holds the host lock. The handler must not
 *  block, send commands or keep a pointer to @p rp. It copies what it needs
 *  into the object that the operation is embedded in, for the owner to read
 *  after the operation has been handed back. Writing state that other threads
 *  read needs its own synchronization.
 *
 *  @param op The operation, see bt_hci_cmd_encode_t for its context.
 *  @param rp The return parameters, as many as the controller sent: check
 *            their length before reading them.
 *
 *  @return 0 when the return parameters have been accepted, or a negative
 *          error number when they cannot be used, for example because they
 *          are too short. The operation then completes with that error.
 */
typedef int (*bt_hci_cmd_rsp_t)(struct bt_hci_cmd_op *op, struct net_buf *rp);

/** @brief Completion callback of an asynchronous HCI command.
 *
 *  Runs on the Bluetooth workqueue. The operation belongs to the caller again
 *  when the callback is invoked: the callback may send it again, or release
 *  the object that it is embedded in.
 *
 *  The callback may block, like the event handlers on that workqueue:
 *  responses are processed without the workqueue, so the callback can send a
 *  synchronous command or wait for an operation. While it blocks, the received
 *  events and the completions queued after it are delayed.
 *
 *  @param op     The operation, see bt_hci_cmd_encode_t for its context.
 *  @param result Result of the command, see bt_hci_cmd_send_cb().
 */
typedef void (*bt_hci_cmd_cb_t)(struct bt_hci_cmd_op *op, int result);

/** @brief Description of an asynchronous HCI command.
 *
 *  The parts that are the same for every use of a command. Define it once, as
 *  a constant with static storage duration, next to its encoder, its return
 *  parameter handler and its callback:
 *
 *  @code{.c}
 *  static const struct bt_hci_cmd_desc foo_cmd = {
 *          .opcode = BT_HCI_OP_FOO,
 *          .encode = foo_encode,
 *          .rsp = foo_rsp,
 *          .done = foo_done,
 *  };
 *  @endcode
 */
struct bt_hci_cmd_desc {
	/** Command OpCode */
	uint16_t opcode;
	/** Parameter encoder, or NULL for a command without parameters */
	bt_hci_cmd_encode_t encode;
	/** Handler of the return parameters, or NULL when they are not wanted */
	bt_hci_cmd_rsp_t rsp;
	/** Completion callback of bt_hci_cmd_send_cb(), or NULL when no
	 *  notification is needed. A failure is then only logged, and only an
	 *  operation that is never released can be sent without a callback.
	 */
	bt_hci_cmd_cb_t done;
};

/** @brief Asynchronous HCI command operation.
 *
 *  The caller-owned state of one command in progress. The command buffer is
 *  taken from the command pool only when the command is dispatched, so the
 *  sending functions neither block nor allocate.
 *
 *  An operation that is all zeroes is idle, so a static variable, or a member
 *  of an object that is zeroed when it is allocated, needs no initialization.
 *
 *  From a successful send call until the operation is handed back to the
 *  caller (its callback is about to run, its future is resolved, or
 *  bt_hci_cmd_op_cancel() returns 0), the operation and the data that its
 *  encoder uses belong to the command engine and must stay valid. Only the
 *  hand-back ends this period; a timeout in the caller does not.
 *
 *  The operation is therefore a member of the object that the command applies
 *  to, kept alive by a reference taken before the send call, or a static
 *  variable when the command applies to no object. The encoder and the
 *  callback find that object with CONTAINER_OF(). An operation on the stack is
 *  only allowed as described for bt_hci_cmd_send_future().
 */
struct bt_hci_cmd_op {
	/** @cond INTERNAL_HIDDEN */
	sys_snode_t node;
	const struct bt_hci_cmd_desc *desc;
	uint8_t state:4,
		kind:3,
		seq:1;
	uint8_t step;
	uint8_t status;
	uint8_t err;
	/** @endcond */
};

/** @brief What the encoder of a step returns to leave its command out.
 *
 *  See struct bt_hci_cmd_step.
 */
#define BT_HCI_CMD_SKIP 1

/** @brief Flag of a step whose command may fail.
 *
 *  For a command that the controller need not support. When the controller
 *  refuses the command of the step, the handler of the step is told, with
 *  the status in bt_hci_cmd_op_status() and the return parameters that came
 *  with the refusal, and unless it ends the sequence, the sequence goes on
 *  with the next step as after a success: the refusal is not what the
 *  sequence completes with. A failure of another kind, such as a timeout,
 *  still ends the sequence.
 */
#define BT_HCI_CMD_STEP_OPTIONAL BIT(0)

/** @brief Flag of a step that sends its command as often as it needs.
 *
 *  For something that is there several times, such as the advertising sets.
 *  After the response to its command, the step is encoded again, and the
 *  sequence goes on with the next step when the encoder returns
 *  BT_HCI_CMD_SKIP. The encoder has to come to that point by itself, also
 *  when the controller refuses the command of a step that is optional too.
 */
#define BT_HCI_CMD_STEP_REPEAT BIT(1)

/** @brief One command of a sequence, see struct bt_hci_cmd_seq. */
struct bt_hci_cmd_step {
	/** Command OpCode */
	uint16_t opcode;
	/** Number of bytes of return parameters, the status included, that
	 *  the handler reads without checking their length. A successful
	 *  response with fewer ends the sequence with -EMSGSIZE, and the
	 *  handler is not called.
	 */
	uint8_t rp_len;
	/** BT_HCI_CMD_STEP_OPTIONAL and BT_HCI_CMD_STEP_REPEAT, or 0 */
	uint8_t flags;
	/** Parameter encoder, or NULL for a command without parameters. It
	 *  may also return BT_HCI_CMD_SKIP, without having added anything,
	 *  when the step has nothing to send: the sequence goes on with the
	 *  next one.
	 */
	bt_hci_cmd_encode_t encode;
	/** Flag that the Host keeps of what the command changes, or NULL.
	 *  It gets its value when the controller responds to the command with
	 *  success, whatever becomes of the sequence after that, and before
	 *  anything that the controller sends after that response is processed.
	 */
	const struct bt_hci_cmd_state_set *state;
	/** Handler of the return parameters, or NULL when they are not wanted.
	 *  It is called before the flag of the step is applied and before the
	 *  next step is encoded, which sees what it has kept, and it can end
	 *  the sequence, see bt_hci_cmd_rsp_t.
	 */
	bt_hci_cmd_rsp_t rsp;
#if defined(CONFIG_BT_ASYNC_API)
	/** For bt_hci_cmd_seq.plan. Only the sequences of the asynchronous API
	 *  have one, and it makes every step larger.
	 */
	uint16_t plan;
#endif /* CONFIG_BT_ASYNC_API */
};

/** @brief Decides whether a step of a sequence is taken.
 *
 *  Called right before the encoder of the step, as that is. For the commands
 *  that depend on what the sequence is used for, so that their encoders only
 *  add the parameters.
 *
 *  @param op   The operation, see bt_hci_cmd_encode_t for its context.
 *  @param step The step.
 *
 *  @return 0 for the encoder to be called, or what an encoder returns to
 *          leave its command out or to end the sequence.
 */
typedef int (*bt_hci_cmd_plan_t)(struct bt_hci_cmd_op *op, const struct bt_hci_cmd_step *step);

/** @brief Description of a sequence of HCI commands.
 *
 *  For a procedure that takes several commands, such as setting parameters
 *  and then enabling what they are for. One operation goes through the steps
 *  in order and completes once: with the result of the first command that
 *  failed, or that the handler of its step ended the sequence with, after
 *  which nothing more of the sequence is sent, or with 0 after the last one.
 *  bt_hci_cmd_op_step() tells how far it got. No other command is sent
 *  between two commands of a sequence, except HCI Host Number Of Completed
 *  Packets: the flow control of commands does not apply to it and it gets no
 *  response, so it cannot be the command of a step either. A step that has
 *  an LE command to send ends the sequence with -ENOTSUP if the controller
 *  does not support LE.
 *
 *  A sequence starts when no command is ahead of it. It does not wait for
 *  the commands that are queued with bt_hci_cmd_send() or
 *  bt_hci_cmd_send_sync() after the TX processor has found it to be the next
 *  operation to get its command, so senders that keep the queue filled do not
 *  hold it up. One of those commands can still be sent before the sequence
 *  starts.
 *
 *  Every command is encoded when it is its turn: an encoder sees what the
 *  commands before it have changed, and what the handlers of their steps have
 *  kept of their return parameters. The command engine takes the operation
 *  from one step to the next. Nothing in between needs the Bluetooth
 *  workqueue, so a completion through a future can be waited for there, as
 *  that of a single command can.
 *
 *  What the Host keeps of the controller follows the responses of the
 *  controller, not the encoders. A sequence can end between any two of its
 *  commands, by a failure or by a cancel, so an encoder never records what
 *  the command before it has done. A step names the flag that its command
 *  changes instead, see bt_hci_cmd_step.state. For a value that a command
 *  sets, the flag says that the copy that the Host has of the value is what
 *  the controller has: the encoder of the step clears the flag, writes the
 *  copy and adds it to the command, and the response of the controller sets
 *  the flag again. The same encoder leaves its command out when the copy has
 *  the flag and the value that is wanted. The copy is state that the host
 *  lock protects, which every encoder runs with.
 *
 *  Define the description and its steps as constants with static storage
 *  duration, and send the operation with one of the bt_hci_cmd_send_seq_*()
 *  calls:
 *
 *  @code{.c}
 *  static const struct bt_hci_cmd_step foo_start_steps[] = {
 *          {
 *                  .opcode = BT_HCI_OP_SET_FOO_PARAM,
 *                  .encode = foo_param_encode,
 *          },
 *          {
 *                  .opcode = BT_HCI_OP_SET_FOO_ENABLE,
 *                  .encode = foo_enable_encode,
 *                  .state = &foo_enabled,
 *          },
 *  };
 *
 *  static const struct bt_hci_cmd_seq foo_start =
 *          BT_HCI_CMD_SEQ_INIT(foo_start_steps, foo_start_done);
 *
 *  err = bt_hci_cmd_send_seq_cb(&foo->op, &foo_start);
 *  @endcode
 */
struct bt_hci_cmd_seq {
	/** What the operation of a sequence has for a description. Only the
	 *  completion callback is used of it, which is told once.
	 */
	struct bt_hci_cmd_desc desc;
	/** The commands, in the order in which they are sent: at least one */
	const struct bt_hci_cmd_step *steps;
	/** Decides which commands are sent, or NULL if only the encoders do */
	bt_hci_cmd_plan_t plan;
	/** Number of commands */
	uint8_t num_steps;
};

/** @brief Initializer of a struct bt_hci_cmd_seq.
 *
 *  @param _steps Array of struct bt_hci_cmd_step, of 1 to 255 elements, which
 *                the build checks.
 *  @param _done  Completion callback, see bt_hci_cmd_desc.done.
 */
#define BT_HCI_CMD_SEQ_INIT(_steps, _done)                                                         \
	{                                                                                          \
		.desc = { .done = (_done) },                                                       \
		.steps = (_steps),                                                                 \
		.num_steps = ARRAY_SIZE(_steps) +                                                  \
			     ZERO_OR_COMPILE_ERROR(ARRAY_SIZE(_steps) >= 1U &&                     \
						   ARRAY_SIZE(_steps) <= UINT8_MAX),               \
	}

/** @brief Asynchronous HCI command operation that a thread waits for.
 *
 *  For bt_hci_cmd_send_future(), bt_hci_cmd_send_seq_future() and
 *  bt_hci_cmd_wait(). It is resolved with the result when the operation is
 *  handed back.
 */
struct bt_hci_cmd_future {
	/** The operation */
	struct bt_hci_cmd_op op;
	/** @cond INTERNAL_HIDDEN */
	/* Given once, when the result is there */
	struct k_sem sem;
	int result;
	/** @endcond */
};

/** @brief Send an HCI command and get its completion through a callback.
 *
 *  The command is queued without a buffer, and the callback of @p desc is
 *  invoked on the Bluetooth workqueue when the command completes. Nothing in
 *  this call blocks or allocates.
 *
 *  After a call that returns 0, @p op and the data that its encoder uses
 *  belong to the command engine until the callback is invoked or
 *  bt_hci_cmd_op_cancel() returns 0. @p op is therefore part of the object
 *  that the command applies to, kept alive by a reference that the caller
 *  takes before this call and releases in the callback, or a static variable
 *  (see struct bt_hci_cmd_op).
 *
 *  The callback gets one of these results:
 *
 *  - 0 or a positive HCI status: the controller responded with that status.
 *  - A negative error number returned by the return parameter handler of
 *    @p desc: the controller responded with success, see bt_hci_cmd_rsp_t.
 *  - -ECANCELED: the encoder refused the operation, or bt_hci_cmd_op_cancel()
 *    was called while the encoder ran. The command was not sent.
 *  - -EIO: the HCI driver failed to send the command, so the controller will
 *    not respond to it.
 *  - -ENOBUFS: the command could not be sent before the command deadline,
 *    because no command buffer became available or the TX processor did not
 *    run. The command was not sent.
 *  - -ETIMEDOUT: the controller did not respond to the command.
 *  - -EHOSTDOWN: the HCI transport was closed, or the controller stopped
 *    responding, before the command completed. The command was not sent,
 *    unless it had already been passed to the HCI driver. An operation
 *    that has not got its command when bt_disable() resets the controller
 *    does not get it any more. An operation whose command is queued, and a
 *    sequence that is on its way, are sent before the reset.
 *
 *  The return parameters of the command go to the return parameter handler of
 *  @p desc, if it has one.
 *
 *  A call that fails changes nothing: no completion is delivered for it, and
 *  an earlier send of the same operation stays pending.
 *
 *  @param op   Idle operation: all zeroes, or handed back after an earlier
 *              send.
 *  @param desc Description of the command. It has to stay valid until the
 *              operation is handed back.
 *
 *  @retval 0 The command has been queued.
 *  @retval -EBUSY The operation is pending.
 *  @retval -EHOSTDOWN The HCI transport is not open, or the controller has
 *                     stopped responding to commands.
 *  @retval -ENOTSUP The command is an LE command and the controller does not
 *                   support LE.
 */
int bt_hci_cmd_send_cb(struct bt_hci_cmd_op *op, const struct bt_hci_cmd_desc *desc);

/** @brief Send an HCI command and get its completion through a future.
 *
 *  Like bt_hci_cmd_send_cb(), but the completion resolves @p future, which
 *  this call initializes, with the result. A cancel resolves it with
 *  -ECANCELED. The callback of @p desc is not used.
 *
 *  The sender or another thread waits for the result with bt_hci_cmd_wait(),
 *  once for each send. If that is not in the function that sends the command,
 *  @p future is part of the object that the command applies to, as for
 *  bt_hci_cmd_send_cb(). It has to stay valid until bt_hci_cmd_wait() has
 *  returned, and is not sent again before: the operation stops being pending
 *  just before the future is resolved.
 *
 *  To send a command and wait for its result in the same function, use
 *  bt_hci_cmd_send_sync(). A @p future on the stack is only for the cases that
 *  bt_hci_cmd_send_sync() does not cover:
 *
 *  - the synchronous variant of a function whose asynchronous variant uses
 *    the same operation,
 *  - a command whose encoder reads its parameters when the command is
 *    dispatched, and refuses them if they no longer apply.
 *
 *  A function that has @p future on its stack must not return before
 *  bt_hci_cmd_wait() has. Every operation is eventually handed back, so that
 *  wait has no timeout.
 *
 *  @param future Idle future: all zeroes, or one whose result an earlier wait
 *                has returned.
 *  @param desc   Description of the command.
 *
 *  @return As bt_hci_cmd_send_cb().
 */
int bt_hci_cmd_send_future(struct bt_hci_cmd_future *future, const struct bt_hci_cmd_desc *desc);

/** @brief Send a sequence of HCI commands and get its completion through a
 *         callback.
 *
 *  As bt_hci_cmd_send_cb(), for the commands of @p seq. The callback is told
 *  once, see struct bt_hci_cmd_seq. The return parameters of a command go to
 *  the handler of its step, if it has one.
 *
 *  After a call that returns 0, @p op and what the encoders and the handlers
 *  of the steps use belong to the command engine until the callback is
 *  invoked or bt_hci_cmd_op_cancel() returns 0. @p op is therefore part of
 *  the object that the sequence is about, as for bt_hci_cmd_send_cb().
 *
 *  @param op  Operation, idle: all zeroes, or handed back by an earlier send.
 *  @param seq Description of the sequence. It, its steps and the flags that
 *             they name have to stay valid until the completion is handed
 *             back.
 *
 *  @return As bt_hci_cmd_send_cb().
 */
int bt_hci_cmd_send_seq_cb(struct bt_hci_cmd_op *op, const struct bt_hci_cmd_seq *seq);

/** @brief Send a sequence of HCI commands and get its completion through a
 *         future.
 *
 *  As bt_hci_cmd_send_future(), for the commands of @p seq. @p future is part
 *  of the object that the sequence is about, as for bt_hci_cmd_send_seq_cb().
 *  It and what the encoders and the handlers of the steps use have to stay
 *  valid until bt_hci_cmd_wait() has returned.
 *
 *  A sequence has no synchronous send call: a function that waits for one
 *  where it sends it has @p future on its stack, under the rules that
 *  bt_hci_cmd_send_future() gives for that.
 *
 *  @param future Idle future, as for bt_hci_cmd_send_future().
 *  @param seq    Description of the sequence, as for bt_hci_cmd_send_seq_cb().
 *
 *  @return As bt_hci_cmd_send_cb().
 */
int bt_hci_cmd_send_seq_future(struct bt_hci_cmd_future *future, const struct bt_hci_cmd_seq *seq);

/** @brief Wait for a future and get what a synchronous command returns.
 *
 *  Blocks until the operation has been handed back, after which @p future
 *  belongs to the caller again, and returns what bt_hci_cmd_send_sync() would
 *  return. Each result is returned once. Can be called wherever
 *  bt_hci_cmd_send_sync() can be called. That includes the Bluetooth
 *  workqueue and the system workqueue.
 *
 *  A controller that has stopped responding is handled as in
 *  bt_hci_cmd_send_sync(), with an assertion. bt_hci_cmd_op_status() still
 *  returns the status that the controller responded with.
 *
 *  @param future Future that a send call has accepted.
 *
 *  @return 0 on success, or a negative error number: one of those below, or
 *          another negative result of bt_hci_cmd_send_cb().
 *  @retval 0 The controller responded with success.
 *  @retval -ECONNREFUSED The controller responded with Connection Limit
 *                        Exceeded.
 *  @retval -ENOMEM The controller responded with Connection Rejected due to
 *                  Limited Resources.
 *  @retval -EINVAL The controller responded with Invalid HCI Command
 *                  Parameters.
 *  @retval -EACCES The controller responded with Command Disallowed.
 *  @retval -ENOSPC The controller responded with Limit Reached.
 *  @retval -EIO The controller responded with another error, or the HCI
 *               driver failed to send the command.
 */
int bt_hci_cmd_wait(struct bt_hci_cmd_future *future);

/** @brief Convert a completion result to what bt_hci_cmd_send_sync() returns.
 *
 *  For a callback that handles its completion the way bt_hci_cmd_wait()
 *  does: a controller that has stopped responding is handled as in
 *  bt_hci_cmd_send_sync(), and an HCI status from the controller is converted
 *  to an error number.
 *
 *  @param op     Operation that has been handed back.
 *  @param result Result that the operation was handed back with.
 *
 *  @return As bt_hci_cmd_wait().
 */
int bt_hci_cmd_op_result(const struct bt_hci_cmd_op *op, int result);

/** @brief Check whether an asynchronous HCI command operation is pending.
 *
 *  @param op Operation.
 *
 *  @return true from a successful send call until the operation is handed
 *          back. It becomes false just before the future is resolved or the
 *          callback is invoked, so false does not mean that the result has
 *          been collected.
 */
bool bt_hci_cmd_op_is_pending(const struct bt_hci_cmd_op *op);

/** @brief Cancel an asynchronous HCI command that has not been sent yet.
 *
 *  Can be called from any context. HCI has no way to recall a command, so a
 *  command that has been passed to the HCI driver can only be waited for.
 *
 *  A sequence is queued between two of its commands, and a cancel ends it
 *  there: the commands that the controller has responded to stay done, with
 *  the flags of their steps, and bt_hci_cmd_op_step() returns the index of the
 *  step whose command is not sent. While a command of the sequence is with
 *  the controller, a cancel changes nothing: the sequence goes on with its
 *  next step after the response.
 *
 *  @param op Operation.
 *
 *  @retval 0 The operation was still queued and belongs to the caller again.
 *            The command is never sent. A callback is not invoked; a future
 *            has been resolved with -ECANCELED.
 *  @retval -EINPROGRESS The command has been passed to the HCI driver, its
 *                       completion is about to be delivered, or its encoder
 *                       is running: wait for the completion. If the encoder
 *                       is running, the command is not sent and the
 *                       operation completes with -ECANCELED. A sequence
 *                       that has no command left to send completes with 0
 *                       instead, as it has got through all of its steps.
 *  @retval -EALREADY The operation is not pending. Its future may not have
 *                    been resolved yet, so the future has to stay valid
 *                    until it is.
 */
int bt_hci_cmd_op_cancel(struct bt_hci_cmd_op *op);

/** @brief How far an operation has got in a sequence of commands.
 *
 *  @param op Operation that was sent with a struct bt_hci_cmd_seq.
 *
 *  @return In the encoder of a step, the index of that step. In a completion,
 *          the number of steps that the sequence has got through: all of them
 *          for a result of 0, and otherwise the index of the step that the
 *          result is about.
 */
static inline uint8_t bt_hci_cmd_op_step(const struct bt_hci_cmd_op *op)
{
	return op->step;
}

/** @brief Controller status of the last completion of an operation.
 *
 *  Valid after the operation has been handed back with a result of 0 or more,
 *  or with an error from its return parameter handler, until the operation is
 *  sent again.
 *
 *  @param op Operation.
 *
 *  @return HCI status that the controller responded with.
 */
static inline uint8_t bt_hci_cmd_op_status(const struct bt_hci_cmd_op *op)
{
	return op->status;
}

#endif /* ZEPHYR_SUBSYS_BLUETOOTH_HOST_HCI_CMD_OP_H_ */
