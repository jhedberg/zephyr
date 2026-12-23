/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SUBSYS_BLUETOOTH_HOST_GAP_ASYNC_H_
#define ZEPHYR_SUBSYS_BLUETOOTH_HOST_GAP_ASYNC_H_

/* The asynchronous operations that scan, advertise and connect, as sequences of HCI commands that
 * nothing waits for (struct bt_hci_cmd_seq).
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
 * Nothing else changes the scanner, the initiator, the random address or the advertiser that the
 * operation is about while the sequence is on its way: synchronous functions are refused, see
 * bt_async_sync_begin(), and what the Host does by itself waits for its end, see
 * bt_async_host_begin().
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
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
#define BT_GAP_ASYNC_CONN_CREATE  BIT(4)
/* The address of an advertising set, and that of one that the controller does not know yet */
#define BT_GAP_ASYNC_SET_ADDR     BIT(5)
#define BT_GAP_ASYNC_NEW_SET_ADDR BIT(6)
#define BT_GAP_ASYNC_ADV_PARAM    BIT(7)
#define BT_GAP_ASYNC_ADV_PARAM_V2 BIT(8)
#define BT_GAP_ASYNC_ADV_DATA     BIT(9)
#define BT_GAP_ASYNC_SCAN_RSP     BIT(10)
#define BT_GAP_ASYNC_SET_REMOVE   BIT(11)
#define BT_GAP_ASYNC_ADV_START    BIT(12)
#define BT_GAP_ASYNC_ADV_STOP     BIT(13)

/* The controller has the advertising data */
#define BT_GAP_ASYNC_ADV_DATA_SET  BIT(28)
/* The address is an RPA */
#define BT_GAP_ASYNC_ADDR_IS_RPA   BIT(29)
/* The scanner can do with the address that there is if the controller refuses a new one, because
 * another role has it
 */
#define BT_GAP_ASYNC_ADDR_FOR_SCAN BIT(30)
/* bt_async_cancel() ends the sequence before its next command */
#define BT_GAP_ASYNC_CAN_CANCEL    BIT(31)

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

/* The Host goes on with an attempt to connect by itself, on the Bluetooth workqueue: it does what
 * proc says as if that was an operation, about bt_dev.gap_async.conn. An error as its result ends
 * the attempt.
 *
 * Called in the start function of an operation, or after bt_async_host_begin().
 */
void bt_gap_async_host_start(const struct bt_async_proc *proc, struct bt_conn *conn);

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

/* For the two steps, with the legacy commands, around the one that gives another role a new address
 * which the scanner has as well. They are planned if that runs.
 */
extern const struct bt_hci_cmd_state_set bt_le_scan_async_stopped;
extern const struct bt_hci_cmd_state_set bt_le_scan_async_started;
int bt_le_scan_async_enable_encode(struct net_buf *buf, struct bt_hci_cmd_op *op);
int bt_le_scan_async_start_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp);
void bt_le_scan_async_pause(void);

/* The random address of the advertising set that the operation is about, bt_dev.gap_async.adv */
int bt_id_async_set_addr_encode(struct net_buf *buf, struct bt_hci_cmd_op *op);
int bt_id_async_set_addr_rsp(struct bt_hci_cmd_op *op, struct net_buf *rp);

/* Plans the address for the command that creates a connection, as bt_id_set_create_conn_own_addr()
 * without a new RPA. The own address type is in bt_dev.gap_async then.
 */
int bt_id_async_create_conn_own_addr(void);

/* Plans the address for the parameters of an advertiser, as bt_id_set_adv_own_addr(). The own
 * address type is in bt_dev.gap_async then.
 */
int bt_id_async_adv_own_addr(struct bt_le_ext_adv *adv, uint32_t options, bool dir_adv);

/* Plans a private address for a set, as bt_id_set_adv_private_addr() */
int bt_id_async_set_private_addr(struct bt_le_ext_adv *adv, uint32_t options);

/* Plans a new address for the scanner after bt_le_adv_stop(), if that runs and had the one of the
 * advertiser
 */
void bt_id_async_adv_stopped(void);

#endif /* ZEPHYR_SUBSYS_BLUETOOTH_HOST_GAP_ASYNC_H_ */
