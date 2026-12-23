/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/bluetooth/async.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/l2cap.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "ctlr.h"
#include "host/conn_internal.h"
#include "host/l2cap_internal.h"
#include "peer.h"

/* Longer than the Host waits for the response to a command, and for a signalling buffer */
#define PAST_DEADLINE    K_SECONDS(11)
#define PAST_PDU_TIMEOUT K_SECONDS(3)

/* The dynamic channel: its PSM, what the peer calls it, and the peer's signalling identifier */
#define PSM        0x0080U
#define PEER_CID   0x0040U
#define PEER_IDENT 0x80U
#define PEER_MTU   64U
/* An SDU of the largest size takes three segments of this */
#define PEER_MPS   30U

#define SDU_CNT 4U

/* Counts the buffers that are free */
static K_SEM_DEFINE(sdu_free, SDU_CNT, SDU_CNT);

/* Runs when a buffer is free again, if set */
static void (*on_sdu_free)(void);

static void sdu_destroy(struct net_buf *buf)
{
	net_buf_destroy(buf);
	k_sem_give(&sdu_free);
	if (on_sdu_free != NULL) {
		on_sdu_free();
	}
}

NET_BUF_POOL_FIXED_DEFINE(sdu_pool, SDU_CNT, BT_L2CAP_SDU_BUF_SIZE(PEER_MTU),
			  CONFIG_BT_CONN_TX_USER_DATA_SIZE, sdu_destroy);

static struct bt_conn *conn;
static struct bt_l2cap_le_chan chan;
static struct bt_l2cap_le_chan second_chan;

/* The one that the peer connects next */
static struct bt_l2cap_le_chan *next_chan = &chan;

static unsigned int sent_cnt;
static unsigned int disconnected_seq;
static unsigned int released_seq;

static void chan_sent(struct bt_l2cap_chan *c)
{
	sent_cnt++;
}

static void chan_disconnected(struct bt_l2cap_chan *c)
{
	disconnected_seq = test_seq_next();
}

/* Runs in the released callback, if set */
static void (*on_released)(void);

static void chan_released(struct bt_l2cap_chan *c)
{
	released_seq = test_seq_next();
	if (on_released != NULL) {
		on_released();
	}

	/* The channel is the application's: nothing may refer to it any more. An SDU is too large
	 * for one with all zeroes.
	 */
	(void)memset(BT_L2CAP_LE_CHAN(c), (on_released != NULL) ? 0x00 : 0xa5,
		     sizeof(struct bt_l2cap_le_chan));
}

static int chan_recv(struct bt_l2cap_chan *c, struct net_buf *buf)
{
	return 0;
}

static const struct bt_l2cap_chan_ops chan_ops = {
	.sent = chan_sent,
	.disconnected = chan_disconnected,
	.released = chan_released,
	.recv = chan_recv,
};

static int chan_accept(struct bt_conn *c, struct bt_l2cap_server *server,
		       struct bt_l2cap_chan **out)
{
	(void)memset(next_chan, 0, sizeof(*next_chan));
	next_chan->chan.ops = &chan_ops;
	*out = &next_chan->chan;

	return 0;
}

static void next_chan_up(uint16_t cid, uint16_t credits)
{
	const struct {
		struct bt_l2cap_sig_hdr hdr;
		struct bt_l2cap_le_conn_req req;
	} __packed pdu = {
		.hdr = {
			.code = BT_L2CAP_LE_CONN_REQ,
			.ident = PEER_IDENT,
			.len = sys_cpu_to_le16(sizeof(pdu.req)),
		},
		.req = {
			.psm = sys_cpu_to_le16(PSM),
			.scid = sys_cpu_to_le16(cid),
			.mtu = sys_cpu_to_le16(PEER_MTU),
			.mps = sys_cpu_to_le16(PEER_MPS),
			.credits = sys_cpu_to_le16(credits),
		},
	};

	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_LE_SIG, &pdu, sizeof(pdu));
	test_settle();
	zassert_equal(next_chan->state, BT_L2CAP_CONNECTED);
	(void)atomic_clear(&peer.other_count);
}

static void chan_up(uint16_t credits)
{
	next_chan_up(PEER_CID, credits);
}

static void give_credits(uint16_t credits)
{
	const struct {
		struct bt_l2cap_sig_hdr hdr;
		struct bt_l2cap_le_credits ind;
	} __packed pdu = {
		.hdr = {
			.code = BT_L2CAP_LE_CREDITS,
			.ident = PEER_IDENT,
			.len = sys_cpu_to_le16(sizeof(pdu.ind)),
		},
		.ind = {
			.cid = sys_cpu_to_le16(PEER_CID),
			.credits = sys_cpu_to_le16(credits),
		},
	};

	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_LE_SIG, &pdu, sizeof(pdu));
	test_settle();
}

static struct net_buf *sdu(uint16_t len)
{
	struct net_buf *buf;

	zassert_ok(k_sem_take(&sdu_free, K_NO_WAIT), "A buffer was not given back");
	buf = net_buf_alloc(&sdu_pool, K_NO_WAIT);
	zassert_not_null(buf);
	net_buf_reserve(buf, BT_L2CAP_SDU_CHAN_SEND_RESERVE);
	(void)memset(net_buf_add(buf, len), 0x11, len);

	return buf;
}

static void *l2cap_setup(void)
{
	static struct bt_l2cap_server server = {
		.psm = PSM,
		.accept = chan_accept,
	};

	zassert_ok(bt_l2cap_server_register(&server));

	return NULL;
}

static void l2cap_before(void *fixture)
{
	sent_cnt = 0U;
	disconnected_seq = 0U;
	released_seq = 0U;
	on_sdu_free = NULL;
	on_released = NULL;
	next_chan = &chan;

	test_before(fixture);
	conn = test_connect(0U);
}

static void l2cap_after(void *fixture)
{
	test_after(fixture);
	bt_conn_drop(&conn);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT, "Buffers lost");
}

/* A channel that does not connect ends in the thread of the application, which is not one that
 * hands operations back
 */
static ZTEST(async_l2cap, test_connect_fails)
{
	static const struct bt_l2cap_chan_ops ops = {
		.recv = chan_recv,
	};
	struct bt_l2cap_le_chan out_chan = {
		.chan.ops = &ops,
		.required_sec_level = BT_SECURITY_L4,
	};

	zexpect_not_equal(bt_l2cap_chan_connect(conn, &out_chan.chan, PSM), 0);
}

static ZTEST(async_l2cap, test_send)
{
	struct test_op op;

	test_op_init(&op);
	chan_up(10U);
	ctlr_hold_completed(true);

	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(PEER_MTU), &op.op));
	test_settle();
	zexpect_equal(atomic_get(&peer.other_count), 3, "Not in three segments");
	zexpect_equal(peer.other_cid, PEER_CID);
	zexpect_equal(op.count, 0U, "Completed before the Controller had completed the packets");

	ctlr_hold_completed(false);
	zexpect_equal(test_op_wait(&op), 0);
	zexpect_equal(sent_cnt, 0U, "The channel was told as well");
}

static ZTEST(async_l2cap, test_mixed_with_sync)
{
	struct test_op ops[2];

	test_op_init(&ops[0]);
	test_op_init(&ops[1]);
	chan_up(10U);

	zassert_ok(bt_l2cap_chan_send(&chan.chan, sdu(4U)));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(PEER_MTU), &ops[0].op));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[1].op));
	zexpect_equal(test_op_wait(&ops[0]), 0);
	zexpect_equal(test_op_wait(&ops[1]), 0);
	zassert_ok(bt_l2cap_chan_send(&chan.chan, sdu(4U)));
	test_settle();
	zexpect_equal(sent_cnt, 2U);
	zexpect_true(ops[0].seq < ops[1].seq);
}

static ZTEST(async_l2cap, test_refused_call)
{
	struct net_buf *buf = sdu(PEER_MTU);
	struct test_op op;

	test_op_init(&op);
	zexpect_equal(bt_l2cap_chan_send_async(NULL, buf, &op.op), -EINVAL);

	chan_up(10U);
	zexpect_equal(bt_l2cap_chan_send_async(&chan.chan, NULL, &op.op), -EINVAL);
	zexpect_equal(bt_l2cap_chan_send_async(&chan.chan, buf, NULL), -EINVAL);

	zexpect_equal(bt_l2cap_chan_send_async(&chan.chan, net_buf_ref(buf), &op.op), -EINVAL);
	net_buf_unref(buf);

	/* The buffer is still the caller's */
	zexpect_equal(buf->ref, 1U);
	zexpect_equal(buf->len, PEER_MTU);
	net_buf_unref(buf);
	test_settle();
	zexpect_equal(op.count, 0U);
}

static ZTEST(async_l2cap, test_cancel)
{
	struct test_op ops[3];

	ARRAY_FOR_EACH(ops, i) {
		test_op_init(&ops[i]);
	}

	/* The credits are used up by the first two segments of the first SDU */
	chan_up(2U);
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(PEER_MTU), &ops[0].op));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[1].op));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[2].op));
	test_settle();
	zexpect_equal(atomic_get(&peer.other_count), 2);

	/* The peer has a part of the first one, and nothing of the second */
	bt_async_cancel(&ops[0].op);
	bt_async_cancel(&ops[1].op);
	zexpect_equal(test_op_wait(&ops[1]), -ECANCELED);
	test_settle();
	zexpect_equal(ops[0].count, 0U);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT - 2U);

	give_credits(2U);
	zexpect_equal(test_op_wait(&ops[0]), 0);
	zexpect_equal(test_op_wait(&ops[2]), 0);
	zexpect_equal(atomic_get(&peer.other_count), 4);

	/* Nor of one that waits for its first credit */
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[0].op));
	test_settle();
	bt_async_cancel(&ops[0].op);
	zexpect_equal(test_op_wait(&ops[0]), -ECANCELED);
	give_credits(1U);
	zexpect_equal(atomic_get(&peer.other_count), 4);
}

/* The Host gives up a channel when it has no buffer for the credits that the peer is to get, on the
 * Bluetooth workqueue or in a thread of the application. An operation ends with the SDU that is
 * dropped then, and is not taken for one that gets the same buffer on another channel.
 */
static void shut_down(bool is_in_app)
{
	/* An SDU of one octet in one packet */
	static const uint8_t pdu[] = {0x01U, 0x00U, 0x5aU};
	struct net_buf *bufs[CONFIG_BT_L2CAP_TX_BUF_COUNT];
	struct test_op op, second;

	test_op_init(&op);
	test_op_init(&second);
	chan_up(0U);
	next_chan = &second_chan;
	next_chan_up(PEER_CID + 1U, 10U);
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op.op));
	test_settle();
	zassert_equal(op.count, 0U);

	ARRAY_FOR_EACH(bufs, i) {
		bufs[i] = bt_l2cap_create_pdu_timeout(NULL, 0, K_NO_WAIT);
		zassert_not_null(bufs[i]);
	}

	if (is_in_app) {
		/* As if this was the buffer of an SDU that has been received */
		zassert_ok(bt_l2cap_chan_recv_complete(&chan.chan, sdu(1U)));
	} else {
		ctlr_l2cap_rx(CTLR_HANDLE(0), chan.rx.cid, pdu, sizeof(pdu));
	}

	(void)k_sleep(PAST_PDU_TIMEOUT);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT);
	zexpect_equal(op.count, 1U);
	zexpect_equal(op.result, -ENOTCONN);

	zassert_ok(bt_l2cap_chan_send_async(&second_chan.chan, sdu(4U), &second.op));
	test_settle();
	zexpect_equal(second.count, 1U);
	zexpect_equal(second.result, 0);

	ARRAY_FOR_EACH(bufs, i) {
		net_buf_unref(bufs[i]);
	}
}

static ZTEST(async_l2cap, test_shut_down)
{
	shut_down(false);
}

static ZTEST(async_l2cap, test_shut_down_in_thread)
{
	shut_down(true);
}

/* One SDU that the Controller has, one that is sent in part, one that waits */
static void send_three(struct test_op ops[3])
{
	for (size_t i = 0U; i < 3U; i++) {
		test_op_init(&ops[i]);
	}

	chan_up(2U);
	ctlr_hold_completed(true);
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[0].op));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(PEER_MTU), &ops[1].op));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[2].op));
	test_settle();
	zassert_equal(atomic_get(&peer.other_count), 2);
}

static ZTEST(async_l2cap, test_connection_lost)
{
	struct test_op ops[3];

	send_three(ops);
	ctlr_disconn_complete(CTLR_HANDLE(0), BT_HCI_ERR_CONN_TIMEOUT);
	test_settle();

	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(ops[i].count, 1U, "SDU %zu", i);
		zexpect_equal(ops[i].result, -ENOTCONN);
		zexpect_true(ops[i].seq < disconnected_seq);
	}
	zexpect_true(disconnected_seq < released_seq);
}

/* The peer disconnects the channel, and the connection stays up */
static void chan_down(void)
{
	const struct {
		struct bt_l2cap_sig_hdr hdr;
		struct bt_l2cap_disconn_req req;
	} __packed pdu = {
		.hdr = {
			.code = BT_L2CAP_DISCONN_REQ,
			.ident = PEER_IDENT,
			.len = sys_cpu_to_le16(sizeof(pdu.req)),
		},
		.req = {
			.dcid = sys_cpu_to_le16(chan.rx.cid),
			.scid = sys_cpu_to_le16(PEER_CID),
		},
	};

	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_LE_SIG, &pdu, sizeof(pdu));
}

static struct test_op late_op;

static void send_late(void)
{
	/* What the thread has seen before the channel was gone */
	chan.chan.conn = conn;
	chan.state = BT_L2CAP_CONNECTED;
	(void)atomic_clear(chan.chan.status);
	zexpect_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &late_op.op));
}

/* The channel goes while a thread is in the function that sends on it, and the released callback
 * waits for that thread before it gives the channel back: the operation finds no channel
 */
static ZTEST(async_l2cap, test_released_during_submission)
{
	test_op_init(&late_op);
	chan_up(10U);
	on_released = send_late;
	chan_down();
	zexpect_equal(test_op_wait(&late_op), -ENOTCONN);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT);
}

static void send_after(struct test_op *op)
{
	if (op != &late_op) {
		zexpect_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &late_op.op));
	}
}

/* A completion callback sends the next SDU, and the channel is gone: that completes as well before
 * the application is told
 */
static ZTEST(async_l2cap, test_send_when_disconnected)
{
	struct test_op op;

	test_op_init(&op);
	test_op_init(&late_op);
	op.then = send_after;
	chan_up(0U);
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op.op));
	test_settle();
	chan_down();
	zexpect_equal(test_op_wait(&op), -ENOTCONN);
	zexpect_equal(test_op_wait(&late_op), -ENOTCONN);
	test_settle();
	zexpect_true(late_op.seq < disconnected_seq);
}

static ZTEST(async_l2cap, test_channel_disconnected)
{
	struct {
		struct bt_l2cap_sig_hdr hdr;
		struct bt_l2cap_disconn_rsp rsp;
	} __packed pdu;
	struct test_op ops[3];

	/* All of them end with the channel, also the one that the Controller has */
	send_three(ops);
	zassert_ok(bt_l2cap_chan_disconnect(&chan.chan));
	test_settle();
	zassert_equal(peer.other_cid, BT_L2CAP_CID_LE_SIG);
	zassert_equal(peer.other_len, sizeof(pdu));

	/* The response has the layout of the request */
	(void)memcpy(&pdu, peer.other, sizeof(pdu));
	zassert_equal(pdu.hdr.code, BT_L2CAP_DISCONN_REQ);
	pdu.hdr.code = BT_L2CAP_DISCONN_RSP;
	ctlr_l2cap_rx(CTLR_HANDLE(0), BT_L2CAP_CID_LE_SIG, &pdu, sizeof(pdu));

	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(test_op_wait(&ops[i]), -ENOTCONN, "SDU %zu", i);
	}

	test_settle();
	ARRAY_FOR_EACH(ops, i) {
		zexpect_true(ops[i].seq < disconnected_seq, "SDU %zu", i);
		(void)memset(&ops[i], 0xa5, sizeof(ops[i]));
	}

	/* What the Controller reports now has no operation any more */
	ctlr_hold_completed(false);
	test_settle();
}

static ZTEST(async_l2cap, test_disable)
{
	struct test_op ops[3];

	send_three(ops);
	zassert_ok(bt_disable());

	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(ops[i].count, 1U, "SDU %zu", i);
		zexpect_equal(ops[i].result, -EHOSTDOWN);
	}
}

static ZTEST(async_l2cap, test_controller_lost)
{
	struct test_op ops[3], disconnect;

	/* The connection stays, and with it what the Controller has not completed: that must not
	 * refer to the operations any more
	 */
	send_three(ops);
	test_op_init(&disconnect);
	ctlr_set_silent(true);
	zassert_ok(bt_conn_disconnect_async(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN,
					    &disconnect.op));
	k_sleep(PAST_DEADLINE);

	ARRAY_FOR_EACH(ops, i) {
		zexpect_equal(ops[i].count, 1U, "SDU %zu", i);
		zexpect_equal(ops[i].result, -EHOSTDOWN);
		(void)memset(&ops[i], 0, sizeof(ops[i]));
	}
	zexpect_equal(disconnect.result, -EHOSTDOWN);
	ctlr_hold_completed(false);
	test_settle();
}

static ZTEST(async_l2cap, test_submission_does_not_wait)
{
	struct test_op ops[2];

	test_op_init(&ops[0]);
	test_op_init(&ops[1]);
	chan_up(10U);

	/* The Host holds its lock while the driver sends */
	ctlr_block_send(true);
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[0].op));
	test_settle();
	zassert_true(ctlr_is_send_blocked());
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &ops[1].op));

	ctlr_block_send(false);
	zexpect_equal(test_op_wait(&ops[0]), 0);
	zexpect_equal(test_op_wait(&ops[1]), 0);
}

static void send_again(struct test_op *op)
{
	if (op->count < 5U) {
		zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op->op));
	}
}

static ZTEST(async_l2cap, test_send_in_completion_callback)
{
	struct test_op op;

	test_op_init(&op);
	op.then = send_again;
	chan_up(10U);
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op.op));
	test_settle();
	zexpect_equal(op.count, 5U);
	zexpect_equal(atomic_get(&peer.other_count), 5);
}

static struct test_op next_op;

static void sdu_next(void)
{
	struct net_buf *buf;

	on_sdu_free = NULL;
	buf = sdu(4U);
	zexpect_ok(bt_l2cap_chan_send_async(&chan.chan, buf, &next_op.op));
}

/* The destroy callback of the pool sends the next SDU. A cancel can give the buffer back in the
 * thread that calls it.
 */
static ZTEST(async_l2cap, test_send_in_destroy_callback)
{
	struct test_op op;

	test_op_init(&op);
	test_op_init(&next_op);
	chan_up(10U);

	k_sched_lock();
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op.op));
	on_sdu_free = sdu_next;
	bt_async_cancel(&op.op);
	k_sched_unlock();

	zexpect_equal(test_op_wait(&op), -ECANCELED);
	zexpect_equal(test_op_wait(&next_op), 0);
}

/* The state of the channel is a result, and the buffer is the Host's in any case */
static ZTEST(async_l2cap, test_not_connected)
{
	struct test_op op;

	test_op_init(&op);
	(void)memset(&chan, 0, sizeof(chan));
	chan.chan.ops = &chan_ops;
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op.op));
	zexpect_equal(test_op_wait(&op), -ENOTCONN);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT);

	/* While it is being connected */
	zassert_ok(bt_l2cap_chan_connect(conn, &chan.chan, PSM));
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(4U), &op.op));
	zexpect_equal(test_op_wait(&op), -ENOTCONN);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT);
}

static ZTEST(async_l2cap, test_too_large)
{
	struct test_op op;

	test_op_init(&op);
	chan_up(10U);
	chan.tx.mtu = PEER_MTU - 1U;
	zassert_ok(bt_l2cap_chan_send_async(&chan.chan, sdu(PEER_MTU), &op.op));
	zexpect_equal(test_op_wait(&op), -EMSGSIZE);
	zexpect_equal(k_sem_count_get(&sdu_free), SDU_CNT);
}

ZTEST_SUITE(async_l2cap, NULL, l2cap_setup, l2cap_before, l2cap_after, NULL);
