/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SUBSYS_BLUETOOTH_HOST_GAP_ASYNC_H_
#define ZEPHYR_SUBSYS_BLUETOOTH_HOST_GAP_ASYNC_H_

/* The asynchronous operations that scan, as sequences of HCI commands that nothing waits for
 * (struct bt_hci_cmd_seq).
 *
 * One of them is carried out at a time. Its start function (struct bt_async_proc) checks what it
 * finds, changes what the Host wants, plans which steps of a sequence are needed, and sends that.
 * The state that the Host keeps of the controller follows the responses of the controller, so that
 * it is right wherever the sequence ends.
 *
 * The sequence, and all that the handlers of the responses need, is in bt_dev.gap_async and not in
 * the operation, which the application gets back at once when bt_disable() ends it or the
 * controller has stopped responding. Only the encoders use the arguments of the operation: they run
 * with the host lock, which is held to detach it.
 *
 * Nothing else changes the scanner, the initiator or the random address while the sequence is on
 * its way: synchronous functions are refused, see bt_async_sync_begin(), and what the Host does by
 * itself waits for its end, see bt_async_host_begin().
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/sys/util.h>

#include "async_internal.h"
#include "hci_cmd_op.h"

/* What bt_dev.gap_async.steps is made of: the steps that are to be sent, which have these bits in
 * their bt_hci_cmd_step.plan, and how
 */
#define BT_GAP_ASYNC_ADDR         BIT(0)
#define BT_GAP_ASYNC_SCAN_STOP    BIT(1)
#define BT_GAP_ASYNC_SCAN_START   BIT(2)
#define BT_GAP_ASYNC_RPA_TIMEOUT  BIT(3)

/* The address is an RPA */
#define BT_GAP_ASYNC_ADDR_IS_RPA  BIT(29)
/* bt_async_cancel() ends the sequence before its next command */
#define BT_GAP_ASYNC_CAN_CANCEL   BIT(31)

/* Goes on with an operation when its commands have completed, on the Bluetooth workqueue without
 * the host lock. err is what a synchronous function gets from its wait, -ECANCELED after a cancel,
 * or -EHOSTDOWN if bt_disable() has ended the operation or the controller has stopped responding:
 * the function then takes back what the operation has changed, sends nothing and returns err.
 * Returns the result of the operation, or what bt_gap_async_send() has returned.
 */
typedef int (*bt_gap_async_next_t)(struct bt_async_op *op, int err);

/* Sends commands for the operation, in its start function or in next. The completion callback of
 * the sequence is bt_gap_async_done(). Returns BT_ASYNC_PENDING, or what next returns for the error
 * if they cannot be sent. With NULL for next, the operation completes with the commands.
 */
int bt_gap_async_send(struct bt_async_op *op, const struct bt_hci_cmd_seq *seq,
		      bt_gap_async_next_t next);

/* The same without a command: the operation goes on when all that the controller has sent by now
 * has been handled. Called in its start function.
 */
int bt_gap_async_wait(struct bt_async_op *op, bt_gap_async_next_t next);

void bt_gap_async_done(struct bt_hci_cmd_op *cmd, int result);

/* A packet of the controller is put on bt_dev.rx_queue, a command has its response, and a packet
 * has been handled, or dropped. The first two are called in the context of the driver.
 */
void bt_gap_async_rx_queued(void);
void bt_gap_async_rsp(const struct bt_hci_cmd_op *cmd);
void bt_gap_async_rx_handled(void);

/* bt_async_proc.abort of these operations */
void bt_gap_async_abort(struct bt_async_op *op, int err);

/* bt_hci_cmd_seq.plan of a sequence whose steps have a plan. What the operation borrows from the
 * application is valid while their encoders run, in bt_dev.gap_async.op.
 */
int bt_gap_async_plan(struct bt_hci_cmd_op *cmd, const struct bt_hci_cmd_step *step);

#define BT_GAP_ASYNC_SEQ_INIT(_steps)                                                              \
	{                                                                                          \
		.desc = { .done = bt_gap_async_done },                                             \
		.steps = (_steps),                                                                 \
		.plan = bt_gap_async_plan,                                                         \
		.num_steps = ARRAY_SIZE(_steps),                                                   \
	}

/* The two steps that set the random address, and the timeout of RPAs after that */
int bt_id_async_addr_encode(struct net_buf *buf, struct bt_hci_cmd_op *op);
int bt_id_async_addr_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp);
int bt_id_async_rpa_timeout_encode(struct net_buf *buf, struct bt_hci_cmd_op *op);
int bt_id_async_rpa_timeout_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp);

#define BT_ID_ASYNC_ADDR_STEPS                                                                     \
	{                                                                                          \
		.opcode = BT_HCI_OP_LE_SET_RANDOM_ADDRESS,                                         \
		.plan = BT_GAP_ASYNC_ADDR,                                                         \
		.encode = bt_id_async_addr_encode,                                                 \
		.rsp = bt_id_async_addr_rsp,                                                       \
		.flags = BT_HCI_CMD_STEP_OPTIONAL,                                                 \
	},                                                                                         \
	IF_ENABLED(CONFIG_BT_RPA_TIMEOUT_DYNAMIC, ({                                               \
		.opcode = BT_HCI_OP_LE_SET_RPA_TIMEOUT,                                            \
		.plan = BT_GAP_ASYNC_RPA_TIMEOUT,                                                  \
		.encode = bt_id_async_rpa_timeout_encode,                                          \
		.rsp = bt_id_async_rpa_timeout_rsp,                                                \
		.flags = BT_HCI_CMD_STEP_OPTIONAL,                                                 \
	},))

/* Plans the address for the scanner, as bt_id_set_scan_own_addr() */
int bt_id_async_scan_own_addr(uint8_t *own_addr_type);

#endif /* ZEPHYR_SUBSYS_BLUETOOTH_HOST_GAP_ASYNC_H_ */
