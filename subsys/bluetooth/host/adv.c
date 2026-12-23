/*
 * Copyright (c) 2017-2026 Nordic Semiconductor ASA
 * Copyright (c) 2015-2016 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/autoconf.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/buf.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <sys/types.h>

#include "addr_internal.h"
#include "common/bt_str.h"
#include "conn_internal.h"
#include "hci_core.h"
#include "id.h"
#include "scan.h"
#include "adv.h"
#include "async_internal.h"
#include "gap_async.h"
#include "hci_cmd_op.h"

#define LOG_LEVEL CONFIG_BT_HCI_CORE_LOG_LEVEL
LOG_MODULE_REGISTER(bt_adv);

struct bt_ad {
	/* Pointer to an LTV structure */
	const struct bt_data *data;
	/* Number of elements in @p data */
	size_t len;
};

struct ad_stream {
	/* ad is a two dimensional array of struct bt_data elements. */
	const struct bt_ad *ad;
	/* The number of struct bt_ad elements. */
	size_t ad_len;

	/* The current index in the array of struct bt_ad elements */
	size_t ad_index;
	/* The current index in the array of ad.data elements */
	size_t data_index;

	/* Current LTV offset contains the data offset in the ad[x].data[y].data value array
	 * The length and type are included in this offset.
	 */
	uint16_t current_ltv_offset;

	/* The remaining size of total ad[i].data[j].data_len + 2 for LTV header */
	size_t remaining_size;
};

static int ad_stream_new(struct ad_stream *stream,
			 const struct bt_ad *ad, size_t ad_len)
{
	(void)memset(stream, 0, sizeof(*stream));
	stream->ad = ad;
	stream->ad_len = ad_len;

	for (size_t i = 0; i < ad_len; i++) {
		for (size_t j = 0; j < ad[i].len; j++) {
			/* LTV length + type + value */
			stream->remaining_size += ad[i].data[j].data_len + 2;

			if (stream->remaining_size > BT_GAP_ADV_MAX_EXT_ADV_DATA_LEN) {
				return -EINVAL;
			}
		}
	}

	return 0;
}

/**
 * @brief Returns true if the current stream is empty.
 *
 * @param stream AD stream, @ref ad_stream_new
 *
 * @returns true if the stream is now empty.
 */
static bool ad_stream_is_empty(const struct ad_stream *stream)
{
	return stream->remaining_size == 0;
}

/**
 * @brief Returns the bt_data structure that is currently being read
 *
 * If the structure has been fully read, the function iterates to the next
 *
 * @param stream AD stream, @ref ad_stream_new
 *
 * @returns The current LTV structure or NULL if there are no left.
 */
static const struct bt_data *ad_stream_current_ltv_update(struct ad_stream *stream)
{
	const struct bt_data *current_ltv = &stream->ad[stream->ad_index].data[stream->data_index];
	const bool done_reading_ltv = (stream->current_ltv_offset == current_ltv->data_len + 2);

	if (done_reading_ltv) {
		stream->current_ltv_offset = 0;

		if (stream->data_index + 1 == stream->ad[stream->ad_index].len) {
			stream->data_index = 0;
			stream->ad_index++;
		} else {
			stream->data_index++;
		}
	}

	if (stream->ad_index == stream->ad_len) {
		return NULL;
	} else {
		return &stream->ad[stream->ad_index].data[stream->data_index];
	}
}

/**
 * @brief Read at max buf_len data from the flattened AD stream.
 *
 * The read data can contain multiple LTV AD structures.
 *
 * @param stream  AD stream, @ref ad_stream_new
 * @param buf     Buffer where the data will be put
 * @param buf_len Buffer length
 *
 * @returns The number of bytes read from the stream written to the provided buffer
 */
static uint8_t ad_stream_read(struct ad_stream *stream, uint8_t *buf, uint8_t buf_len)
{
	uint8_t read_len = 0;

	while (read_len < buf_len) {
		const struct bt_data *current_ltv = ad_stream_current_ltv_update(stream);

		if (!current_ltv) {
			break;
		}

		if (stream->current_ltv_offset == 0) {
			buf[read_len] = current_ltv->data_len + 1;
			stream->current_ltv_offset++;
			read_len++;
		} else if (stream->current_ltv_offset == 1) {
			buf[read_len] = current_ltv->type;
			stream->current_ltv_offset++;
			read_len++;
		} else {
			const size_t remaining_data_len =
					current_ltv->data_len - stream->current_ltv_offset + 2;
			const size_t size_to_copy = MIN(buf_len - read_len, remaining_data_len);

			(void)memcpy(&buf[read_len],
				&current_ltv->data[stream->current_ltv_offset - 2],
				size_to_copy);
			stream->current_ltv_offset += size_to_copy;
			read_len += size_to_copy;
		}
	}

	__ASSERT_NO_MSG(stream->remaining_size >= read_len);
	stream->remaining_size -= read_len;

	return read_len;
}

#if defined(CONFIG_BT_EXT_ADV)
static struct bt_le_ext_adv adv_pool[CONFIG_BT_EXT_ADV_MAX_ADV_SET];
#endif /* defined(CONFIG_BT_EXT_ADV) */


#if defined(CONFIG_BT_EXT_ADV)
uint8_t bt_le_ext_adv_get_index(const struct bt_le_ext_adv *adv)
{
	__ASSERT(IS_ARRAY_ELEMENT(adv_pool, adv), "Invalid bt_adv pointer");

	return (uint8_t)ARRAY_INDEX(adv_pool, adv);
}

static struct bt_le_ext_adv *adv_new(void)
{
	struct bt_le_ext_adv *adv = NULL;
	int i;

	for (i = 0; i < ARRAY_SIZE(adv_pool); i++) {
		if (!atomic_test_bit(adv_pool[i].flags, BT_ADV_CREATED)) {
			adv = &adv_pool[i];
			break;
		}
	}

	if (!adv) {
		return NULL;
	}

	/* A timeout armed after the previous advertising ended can still be scheduled */
	bt_le_lim_adv_cancel_timeout(adv);
	(void)memset(adv, 0, sizeof(*adv));
	atomic_set_bit(adv_pool[i].flags, BT_ADV_CREATED);
	adv->handle = i;

#if defined(CONFIG_BT_PER_ADV_RSP_REASSEMBLY)
	net_buf_simple_init_with_data(&adv->pawr_rsp_reassembly.buf,
				      adv->pawr_rsp_reassembly.reassembly_data,
				      BT_PER_ADV_RSP_REASSEMBLY_BUF_SIZE);

	net_buf_simple_reset(&adv->pawr_rsp_reassembly.buf);
#endif /* CONFIG_BT_PER_ADV_RSP_REASSEMBLY */

	return adv;
}

static void adv_delete(struct bt_le_ext_adv *adv)
{
	atomic_clear_bit(adv->flags, BT_ADV_CREATED);
}

#if defined(CONFIG_BT_BROADCASTER)
struct bt_le_ext_adv *bt_hci_adv_lookup_handle(uint8_t handle)
{
	if (handle < ARRAY_SIZE(adv_pool) &&
	    atomic_test_bit(adv_pool[handle].flags, BT_ADV_CREATED)) {
		return &adv_pool[handle];
	}

	return NULL;
}
#endif /* CONFIG_BT_BROADCASTER */
#endif /* defined(CONFIG_BT_EXT_ADV) */

void bt_le_ext_adv_foreach(void (*func)(struct bt_le_ext_adv *adv, void *data),
			   void *data)
{
#if defined(CONFIG_BT_EXT_ADV)
	for (size_t i = 0; i < ARRAY_SIZE(adv_pool); i++) {
		if (atomic_test_bit(adv_pool[i].flags, BT_ADV_CREATED)) {
			func(&adv_pool[i], data);
		}
	}
#else
	func(&bt_dev.adv, data);
#endif /* defined(CONFIG_BT_EXT_ADV) */
}

static void clear_ext_adv_instance(struct bt_le_ext_adv *adv, void *data)
{
	bt_le_lim_adv_cancel_timeout(adv);
	memset(adv, 0, sizeof(*adv));
#if defined(CONFIG_BT_ASYNC_API) && defined(CONFIG_BT_EXT_ADV)
	/* The commands of an operation that are still on their way keep to this set */
	adv->handle = bt_le_ext_adv_get_index(adv);
#endif /* CONFIG_BT_ASYNC_API && CONFIG_BT_EXT_ADV */
}

void bt_adv_reset_adv_pool(void)
{
	bt_le_ext_adv_foreach(clear_ext_adv_instance, NULL);
	(void)memset(&bt_dev.adv, 0, sizeof(bt_dev.adv));
}

static int adv_create_legacy(void)
{
#if defined(CONFIG_BT_EXT_ADV)
	if (bt_dev.adv) {
		return -EALREADY;
	}

	bt_dev.adv = adv_new();
	if (bt_dev.adv == NULL) {
		return -ENOMEM;
	}
#endif
	return 0;
}

void bt_le_adv_delete_legacy(void)
{
#if defined(CONFIG_BT_EXT_ADV)
	if (bt_dev.adv) {
		atomic_clear_bit(bt_dev.adv->flags, BT_ADV_CREATED);
		bt_dev.adv = NULL;
	}
#endif
}

struct bt_le_ext_adv *bt_le_adv_lookup_legacy(void)
{
#if defined(CONFIG_BT_EXT_ADV)
	return bt_dev.adv;
#else
	return &bt_dev.adv;
#endif
}

int bt_le_adv_set_enable_legacy(struct bt_le_ext_adv *adv, bool enable)
{
	struct net_buf *buf;
	struct bt_hci_cmd_state_set state;
	int err;

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	if (enable) {
		net_buf_add_u8(buf, BT_HCI_LE_ADV_ENABLE);
	} else {
		net_buf_add_u8(buf, BT_HCI_LE_ADV_DISABLE);
	}

	bt_hci_cmd_state_set_init(buf, &state, adv->flags, BT_ADV_ENABLED, enable);

	err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_ADV_ENABLE, net_buf_take_plain(&buf), NULL);
	if (err) {
		return err;
	}

	return 0;
}

static void ext_adv_enable_add(struct net_buf *buf, const struct bt_le_ext_adv *adv, bool enable,
			       const struct bt_le_ext_adv_start_param *param)
{
	net_buf_add_u8(buf, enable ? BT_HCI_LE_ADV_ENABLE : BT_HCI_LE_ADV_DISABLE);
	net_buf_add_u8(buf, 1);

	net_buf_add_u8(buf, adv->handle);
	net_buf_add_le16(buf, param ? param->timeout : 0);
	net_buf_add_u8(buf, param ? param->num_events : 0);
}

int bt_le_adv_set_enable_ext(struct bt_le_ext_adv *adv,
			 bool enable,
			 const struct bt_le_ext_adv_start_param *param)
{
	struct net_buf *buf;
	struct bt_hci_cmd_state_set state;
	int err;

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	ext_adv_enable_add(buf, adv, enable, param);
	bt_hci_cmd_state_set_init(buf, &state, adv->flags, BT_ADV_ENABLED, enable);

	err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_EXT_ADV_ENABLE, net_buf_take_plain(&buf), NULL);
	if (err) {
		return err;
	}

	return 0;
}

int bt_le_adv_set_enable(struct bt_le_ext_adv *adv, bool enable)
{
	if (IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	    BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		return bt_le_adv_set_enable_ext(adv, enable, NULL);
	}

	return bt_le_adv_set_enable_legacy(adv, enable);
}

#define ADV_OPT_DECISION_ALL                                                                       \
	(BT_LE_ADV_OPT_DECISION_PDUS | BT_LE_ADV_OPT_DECISION_ADVA | BT_LE_ADV_OPT_DECISION_ADI)

static bool valid_adv_decision_param(const struct bt_le_adv_param *param)
{
	const uint32_t options = param->options;

	if ((options & ADV_OPT_DECISION_ALL) == 0U) {
		return true;
	}

	if (!IS_ENABLED(CONFIG_BT_DECISION_BASED_ADV_FILTERING) ||
	    (options & BT_LE_ADV_OPT_DECISION_PDUS) == 0U ||
	    (options & BT_LE_ADV_OPT_EXT_ADV) == 0U || param->peer != NULL) {
		return false;
	}

	/* Anonymous advertising omits the address from all PDUs, including decision PDUs */
	if ((options & BT_LE_ADV_OPT_DECISION_ADVA) != 0U &&
	    (options & BT_LE_ADV_OPT_ANONYMOUS) != 0U) {
		return false;
	}

	return true;
}

static bool valid_adv_ext_param(const struct bt_le_adv_param *param)
{
	const bool is_ext_adv = (param->options & BT_LE_ADV_OPT_EXT_ADV) != 0U;

	if (!valid_adv_decision_param(param)) {
		return false;
	}

	if (IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	    BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {

		if (param->peer && !is_ext_adv && !(param->options & BT_LE_ADV_OPT_CONN)) {
			/* Cannot do directed non-connectable advertising
			 * without extended advertising.
			 */
			return false;
		}

		if (param->peer && is_ext_adv &&
		    !(param->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY)) {
			/* High duty cycle directed connectable advertising
			 * shall not be used with Extended Advertising.
			 */
			return false;
		}

		if (!is_ext_adv &&
		    param->options & (BT_LE_ADV_OPT_NO_2M | BT_LE_ADV_OPT_CODED |
				      BT_LE_ADV_OPT_ANONYMOUS | BT_LE_ADV_OPT_USE_TX_POWER)) {
			/* Extended options require extended advertising. */
			return false;
		}

		/* For non-ext-adv we ignore the param->sid */
		if (is_ext_adv && param->sid > BT_GAP_SID_MAX) {
			LOG_DBG("Invalid SID 0x%02X", param->sid);
			return false;
		}
	}

	if (IS_ENABLED(CONFIG_BT_PRIVACY) &&
	    param->peer &&
	    (param->options & BT_LE_ADV_OPT_USE_IDENTITY) &&
	    (param->options & BT_LE_ADV_OPT_DIR_ADDR_RPA)) {
		/* own addr type used for both RPAs in directed advertising. */
		return false;
	}

	if (param->id >= bt_dev.id_count ||
	    bt_addr_le_eq(&bt_dev.id_addr[param->id], BT_ADDR_LE_ANY)) {
		return false;
	}

	if (!(param->options & BT_LE_ADV_OPT_CONN)) {
		/*
		 * BT Core 4.2 [Vol 2, Part E, 7.8.5]
		 * The Advertising_Interval_Min and Advertising_Interval_Max
		 * shall not be set to less than 0x00A0 (100 ms) if the
		 * Advertising_Type is set to ADV_SCAN_IND or ADV_NONCONN_IND.
		 */
		if (bt_dev.hci_version < BT_HCI_VERSION_5_0 &&
		    param->interval_min < 0x00a0) {
			return false;
		}
	}

	if ((param->options & (BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY |
			       BT_LE_ADV_OPT_DIR_ADDR_RPA)) &&
	    !param->peer) {
		return false;
	}

	if ((param->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY) ||
	    !param->peer) {
		uint32_t interval_max_limit = BT_LE_ADV_INTERVAL_MAX;

		if (is_ext_adv) {
			/* BT Core [Vol 4, Part E, 7.8.53]: extended advertising uses
			 * a 24-bit interval with a permitted range of 0x000020 to
			 * 0xFFFFFF (~10485s), not the legacy 0x4000 ceiling.
			 */
			interval_max_limit = BT_HCI_LE_PRIM_ADV_INTERVAL_MAX;
		}

		if (param->interval_min > param->interval_max ||
		    param->interval_min < BT_LE_ADV_INTERVAL_MIN ||
		    param->interval_max > interval_max_limit) {
			return false;
		}
	}

	if ((param->options & BT_LE_ADV_OPT_DISABLE_CHAN_37) &&
	    (param->options & BT_LE_ADV_OPT_DISABLE_CHAN_38) &&
	    (param->options & BT_LE_ADV_OPT_DISABLE_CHAN_39)) {
		return false;
	}

	return true;
}

static bool valid_adv_param(const struct bt_le_adv_param *param)
{
	if (param->options & BT_LE_ADV_OPT_EXT_ADV) {
		return false;
	}

	if (param->peer && !(param->options & BT_LE_ADV_OPT_CONN)) {
		return false;
	}

	return valid_adv_ext_param(param);
}

/* A directed advertisement with an RPA target can only be received by a peer
 * that supports address resolution, so when the peer's Central Address
 * Resolution characteristic value is known (see
 * CONFIG_BT_GATT_AUTO_READ_CENTRAL_ADDR_RES), advertising that the peer would
 * be unable to receive is refused. An unknown value does not refuse, as
 * recommended by Core 6.3, Vol 3, Part C, 12.4.
 */
static bool adv_peer_addr_res_ok(const struct bt_le_adv_param *param)
{
	if (!IS_ENABLED(CONFIG_BT_GATT_AUTO_READ_CENTRAL_ADDR_RES)) {
		/* The answer is never known without the option, and this
		 * avoids depending on the key storage when there is none.
		 */
		return true;
	}

	if (param->peer == NULL ||
	    (param->options & BT_LE_ADV_OPT_DIR_ADDR_RPA) == 0) {
		return true;
	}

	return bt_le_bond_addr_res_support(param->id, param->peer) !=
	       BT_LE_ADDR_RES_SUPPORT_NO;
}

static int set_data_add_complete(uint8_t *set_data, uint8_t set_data_len_max,
			const struct bt_ad *ad, size_t ad_len, uint8_t *data_len)
{
	uint8_t set_data_len = 0;

	for (size_t i = 0; i < ad_len; i++) {
		const struct bt_data *data = ad[i].data;

		for (size_t j = 0; j < ad[i].len; j++) {
			size_t len = data[j].data_len;
			uint8_t type = data[j].type;

			/* Check if ad fit in the remaining buffer */
			if ((set_data_len + len + 2) > set_data_len_max) {
				ssize_t shortened_len = set_data_len_max -
							(set_data_len + 2);

				if (!(type == BT_DATA_NAME_COMPLETE &&
				      shortened_len > 0)) {
					LOG_ERR("Too big advertising data");
					return -EINVAL;
				}

				type = BT_DATA_NAME_SHORTENED;
				len = shortened_len;
			}

			set_data[set_data_len++] = len + 1;
			set_data[set_data_len++] = type;

			memcpy(&set_data[set_data_len], data[j].data, len);
			set_data_len += len;
		}
	}

	*data_len = set_data_len;
	return 0;
}

static int adv_data_add(struct net_buf *buf, const struct bt_ad *ad, size_t ad_len)
{
	struct bt_hci_cp_le_set_adv_data *set_data;

	set_data = net_buf_add(buf, sizeof(*set_data));
	(void)memset(set_data, 0, sizeof(*set_data));

	return set_data_add_complete(set_data->data, BT_GAP_ADV_MAX_ADV_DATA_LEN, ad, ad_len,
				     &set_data->len);
}

static int hci_set_ad(uint16_t hci_op, const struct bt_ad *ad, size_t ad_len)
{
	struct net_buf *buf;
	int err;

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	err = adv_data_add(buf, ad, ad_len);
	if (err) {
		net_buf_unref(buf);
		return err;
	}

	return bt_hci_cmd_send_sync(hci_op, net_buf_take_plain(&buf), NULL);
}

/* All of the data in one command */
static int ext_adv_data_add(struct net_buf *buf, const struct bt_le_ext_adv *adv,
			    size_t total_data_len, const struct bt_ad *ad, size_t ad_len)
{
	struct bt_hci_cp_le_set_ext_adv_data *set_data;
	size_t cmd_size;
	int err;

	/* Provide the opportunity to truncate the complete name */
	if (!atomic_test_bit(adv->flags, BT_ADV_EXT_ADV) &&
	    total_data_len > BT_GAP_ADV_MAX_ADV_DATA_LEN) {
		total_data_len = BT_GAP_ADV_MAX_ADV_DATA_LEN;
	}

	cmd_size = sizeof(*set_data) + total_data_len;

	set_data = net_buf_add(buf, cmd_size);
	(void)memset(set_data, 0, cmd_size);

	err = set_data_add_complete(set_data->data, total_data_len,
				    ad, ad_len, &set_data->len);
	if (err) {
		return err;
	}

	set_data->handle = adv->handle;
	set_data->op = BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA;
	set_data->frag_pref = BT_HCI_LE_EXT_ADV_FRAG_DISABLED;

	return 0;
}

static int hci_set_adv_ext_complete(struct bt_le_ext_adv *adv, uint16_t hci_op,
				    size_t total_data_len, const struct bt_ad *ad, size_t ad_len)
{
	struct net_buf *buf;
	int err;

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	err = ext_adv_data_add(buf, adv, total_data_len, ad, ad_len);
	if (err) {
		net_buf_unref(buf);
		return err;
	}

	return bt_hci_cmd_send_sync(hci_op, net_buf_take_plain(&buf), NULL);
}

/* The next part of data that takes several commands */
static void ext_adv_fragment_add(struct net_buf *buf, const struct bt_le_ext_adv *adv,
				 struct ad_stream *stream, bool is_first)
{
	const size_t data_len = MIN(BT_HCI_LE_EXT_ADV_FRAG_MAX_LEN, stream->remaining_size);
	struct bt_hci_cp_le_set_ext_adv_data *set_data;

	set_data = net_buf_add(buf, sizeof(*set_data) + data_len);

	set_data->handle = adv->handle;
	set_data->frag_pref = BT_HCI_LE_EXT_ADV_FRAG_ENABLED;
	set_data->len = ad_stream_read(stream, set_data->data, data_len);

	if (is_first && ad_stream_is_empty(stream)) {
		set_data->op = BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA;
	} else if (is_first) {
		set_data->op = BT_HCI_LE_EXT_ADV_OP_FIRST_FRAG;
	} else if (ad_stream_is_empty(stream)) {
		set_data->op = BT_HCI_LE_EXT_ADV_OP_LAST_FRAG;
	} else {
		set_data->op = BT_HCI_LE_EXT_ADV_OP_INTERM_FRAG;
	}
}

static int hci_set_adv_ext_fragmented(struct bt_le_ext_adv *adv, uint16_t hci_op,
				      const struct bt_ad *ad, size_t ad_len)
{
	int err;
	struct ad_stream stream;
	bool is_first_iteration = true;

	err = ad_stream_new(&stream, ad, ad_len);
	if (err) {
		return err;
	}

	while (!ad_stream_is_empty(&stream)) {
		struct net_buf *buf;

		buf = bt_hci_cmd_alloc(K_FOREVER);
		if (!buf) {
			return -ENOBUFS;
		}

		ext_adv_fragment_add(buf, adv, &stream, is_first_iteration);

		err = bt_hci_cmd_send_sync(hci_op, net_buf_take_plain(&buf), NULL);
		if (err) {
			return err;
		}

		is_first_iteration = false;
	}

	return 0;
}

/* Whether the set can have the data now. Returns the length of that. */
static int ext_adv_data_check(const struct bt_le_ext_adv *adv, const struct bt_ad *ad,
			      size_t ad_len, size_t *len)
{
	size_t total_len_bytes = 0;

	for (size_t i = 0; i < ad_len; i++) {
		for (size_t j = 0; j < ad[i].len; j++) {
			total_len_bytes += ad[i].data[j].data_len + 2;
		}
	}

	if ((total_len_bytes > BT_HCI_LE_EXT_ADV_FRAG_MAX_LEN) &&
	    atomic_test_bit(adv->flags, BT_ADV_ENABLED)) {
		/* It is not allowed to set advertising data in multiple
		 * operations while the advertiser is running.
		 */
		return -EAGAIN;
	}

	if (total_len_bytes > bt_dev.le.max_adv_data_len) {
		LOG_WRN("adv or scan rsp data too large (%zu > max %u)", total_len_bytes,
			bt_dev.le.max_adv_data_len);
		return -EDOM;
	}

	*len = total_len_bytes;

	return 0;
}

static int hci_set_ad_ext(struct bt_le_ext_adv *adv, uint16_t hci_op,
			  const struct bt_ad *ad, size_t ad_len)
{
	size_t total_len_bytes;
	int err;

	err = ext_adv_data_check(adv, ad, ad_len, &total_len_bytes);
	if (err != 0) {
		return err;
	}

	if (total_len_bytes <= BT_HCI_LE_EXT_ADV_FRAG_MAX_LEN) {
		/* If possible, set all data at once.
		 * This allows us to update advertising data while advertising.
		 */
		return hci_set_adv_ext_complete(adv, hci_op, total_len_bytes, ad, ad_len);
	} else {
		return hci_set_adv_ext_fragmented(adv, hci_op, ad, ad_len);
	}

	return 0;
}

static int set_ad(struct bt_le_ext_adv *adv, const struct bt_ad *ad,
		  size_t ad_len)
{
	if (IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	    BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		return hci_set_ad_ext(adv, BT_HCI_OP_LE_SET_EXT_ADV_DATA,
				      ad, ad_len);
	}

	return hci_set_ad(BT_HCI_OP_LE_SET_ADV_DATA, ad, ad_len);
}

static int set_sd(struct bt_le_ext_adv *adv, const struct bt_ad *sd,
		  size_t sd_len)
{
	if (IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	    BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		return hci_set_ad_ext(adv, BT_HCI_OP_LE_SET_EXT_SCAN_RSP_DATA,
				      sd, sd_len);
	}

	return hci_set_ad(BT_HCI_OP_LE_SET_SCAN_RSP_DATA, sd, sd_len);
}

#if defined(CONFIG_BT_PER_ADV)
static int hci_set_per_adv_data(const struct bt_le_ext_adv *adv,
				const struct bt_data *ad, size_t ad_len)
{
	int err;
	struct ad_stream stream;
	struct bt_ad d = { .data = ad, .len = ad_len };
	bool is_first_iteration = true;

	err = ad_stream_new(&stream, &d, 1);
	if (err) {
		return err;
	}

	while (!ad_stream_is_empty(&stream)) {
		struct bt_hci_cp_le_set_per_adv_data *set_data;
		struct net_buf *buf;
		const size_t data_len = MIN(BT_HCI_LE_PER_ADV_FRAG_MAX_LEN, stream.remaining_size);
		const size_t cmd_size = sizeof(*set_data) + data_len;

		buf = bt_hci_cmd_alloc(K_FOREVER);
		if (!buf) {
			return -ENOBUFS;
		}

		set_data = net_buf_add(buf, cmd_size);
		(void)memset(set_data, 0, cmd_size);

		set_data->handle = adv->handle;
		set_data->len = ad_stream_read(&stream, set_data->data, data_len);

		if (is_first_iteration && ad_stream_is_empty(&stream)) {
			set_data->op = BT_HCI_LE_EXT_ADV_OP_COMPLETE_DATA;
		} else if (is_first_iteration) {
			set_data->op = BT_HCI_LE_EXT_ADV_OP_FIRST_FRAG;
		} else if (ad_stream_is_empty(&stream)) {
			set_data->op = BT_HCI_LE_EXT_ADV_OP_LAST_FRAG;
		} else {
			set_data->op = BT_HCI_LE_EXT_ADV_OP_INTERM_FRAG;
		}

		err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_PER_ADV_DATA, net_buf_take_plain(&buf),
					   NULL);
		if (err) {
			return err;
		}

		is_first_iteration = false;
	}

	return 0;
}
#endif /* CONFIG_BT_PER_ADV */

static bool ad_is_limited(const struct bt_data *ad, size_t ad_len)
{
	size_t i;

	for (i = 0; i < ad_len; i++) {
		if (ad[i].type == BT_DATA_FLAGS &&
		    ad[i].data_len == sizeof(uint8_t) &&
		    ad[i].data != NULL) {
			if (ad[i].data[0] & BT_LE_AD_LIMITED) {
				return true;
			}
		}
	}

	return false;
}

static inline bool adv_is_directed(const struct bt_le_ext_adv *adv)
{
	/* The advertiser is assumed to be directed when the peer address has
	 * been set.
	 */
	return !bt_addr_le_eq(&adv->target_addr, BT_ADDR_LE_ANY);
}

static int le_adv_update(struct bt_le_ext_adv *adv,
			 const struct bt_data *ad, size_t ad_len,
			 const struct bt_data *sd, size_t sd_len,
			 bool ext_adv, bool scannable)
{
	int err;
	struct bt_ad wrapper;

	if (!(ext_adv && scannable)) {
		wrapper.data = ad;
		wrapper.len = ad_len;

		err = set_ad(adv, &wrapper, 1);
		if (err) {
			return err;
		}
	}

	if (scannable) {
		wrapper.data = sd;
		wrapper.len = sd_len;

		err = set_sd(adv, &wrapper, 1);
		if (err) {
			return err;
		}
	}

	atomic_set_bit(adv->flags, BT_ADV_DATA_SET);
	return 0;
}

#if defined(CONFIG_BT_LIM_ADV)
static void adv_timeout(struct k_work *work);

/* The timeout runs from when the advertising data got the flag */
static void lim_adv_timeout_update(struct bt_le_ext_adv *adv, const struct bt_data *ad,
				   size_t ad_len)
{
	/* Directed advertising ignores the data */
	if (adv_is_directed(adv)) {
		return;
	}

	if (!ad_is_limited(ad, ad_len)) {
		bt_le_lim_adv_cancel_timeout(adv);
		return;
	}

	if (!k_work_delayable_is_pending(&adv->lim_adv_timeout_work)) {
		k_work_init_delayable(&adv->lim_adv_timeout_work, adv_timeout);
		(void)bt_work_reschedule(&adv->lim_adv_timeout_work,
					 K_SECONDS(CONFIG_BT_LIM_ADV_TIMEOUT));
	}
}
#endif /* CONFIG_BT_LIM_ADV */

BT_ASYNC_INNER_FN(bt_le_adv_update_data)(
	const struct bt_data *ad, size_t ad_len, const struct bt_data *sd, size_t sd_len)
{
	struct bt_le_ext_adv *adv = bt_le_adv_lookup_legacy();
	struct bt_ad wrapper;
	int err;

	if (!adv) {
		return -EINVAL;
	}

	if (!atomic_test_bit(adv->flags, BT_ADV_ENABLED)) {
		return -EAGAIN;
	}

	/* Nothing would end the limited discoverable mode. Directed advertising
	 * ignores the data.
	 */
	if (!IS_ENABLED(CONFIG_BT_LIM_ADV) && !adv_is_directed(adv) && ad_is_limited(ad, ad_len)) {
		return -ENOTSUP;
	}

	wrapper.data = ad;
	wrapper.len = ad_len;

	err = set_ad(adv, &wrapper, 1);
	if (err != 0) {
		return err;
	}

#if defined(CONFIG_BT_LIM_ADV)
	/* The Controller has the advertising data, also if the scan response then fails */
	lim_adv_timeout_update(adv, ad, ad_len);
#endif /* CONFIG_BT_LIM_ADV */

	if (atomic_test_bit(adv->flags, BT_ADV_SCANNABLE)) {
		wrapper.data = sd;
		wrapper.len = sd_len;

		err = set_sd(adv, &wrapper, 1);
		if (err != 0) {
			return err;
		}
	}

	return 0;
}

static uint8_t get_filter_policy(uint32_t options)
{
	if (!IS_ENABLED(CONFIG_BT_FILTER_ACCEPT_LIST)) {
		return BT_LE_ADV_FP_NO_FILTER;
	} else if ((options & BT_LE_ADV_OPT_FILTER_SCAN_REQ) &&
		   (options & BT_LE_ADV_OPT_FILTER_CONN)) {
		return BT_LE_ADV_FP_FILTER_BOTH;
	} else if (options & BT_LE_ADV_OPT_FILTER_SCAN_REQ) {
		return BT_LE_ADV_FP_FILTER_SCAN_REQ;
	} else if (options & BT_LE_ADV_OPT_FILTER_CONN) {
		return BT_LE_ADV_FP_FILTER_CONN_IND;
	} else {
		return BT_LE_ADV_FP_NO_FILTER;
	}
}

static uint8_t get_adv_channel_map(uint32_t options)
{
	uint8_t channel_map = 0x07;

	if (options & BT_LE_ADV_OPT_DISABLE_CHAN_37) {
		channel_map &= ~0x01;
	}

	if (options & BT_LE_ADV_OPT_DISABLE_CHAN_38) {
		channel_map &= ~0x02;
	}

	if (options & BT_LE_ADV_OPT_DISABLE_CHAN_39) {
		channel_map &= ~0x04;
	}

	return channel_map;
}

static bool adv_is_high_duty_dir(const struct bt_le_ext_adv *adv)
{
	return atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE) && adv_is_directed(adv) &&
	       (adv->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY) == 0U;
}

static void high_duty_dir_enabled(struct bt_le_ext_adv *adv, void *data)
{
	struct bt_le_ext_adv **found = data;

	if (atomic_test_bit(adv->flags, BT_ADV_ENABLED) && adv_is_high_duty_dir(adv)) {
		*found = adv;
	}
}

static struct bt_le_ext_adv *adv_high_duty_dir_lookup(void)
{
	struct bt_le_ext_adv *adv = NULL;

	bt_le_ext_adv_foreach(high_duty_dir_enabled, &adv);

	return adv;
}

static int le_adv_start_add_conn(const struct bt_le_ext_adv *adv,
				 struct bt_conn **out_conn)
{
	struct bt_conn *conn;

	bt_dev.adv_conn_id = adv->id;

	if (!adv_is_directed(adv)) {
		/* Undirected advertising */
		conn = bt_conn_add_le(adv->id, BT_ADDR_LE_NONE);
		if (!conn) {
			return -ENOMEM;
		}

		bt_conn_set_state(conn, BT_CONN_ADV_CONNECTABLE);
		*out_conn = conn;
		return 0;
	}

	if (bt_drv_quirk_no_adv_term_on_dir_timeout() &&
	    (adv->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY) == 0U &&
	    adv_high_duty_dir_lookup() != NULL) {
		/* The connection complete event reporting the timeout names no advertising set */
		return -EBUSY;
	}

	if (bt_conn_exists_le(adv->id, &adv->target_addr)) {
		return -EINVAL;
	}

	conn = bt_conn_add_le(adv->id, &adv->target_addr);
	if (!conn) {
		return -ENOMEM;
	}

	bt_conn_set_state(conn, BT_CONN_ADV_DIR_CONNECTABLE);
	*out_conn = conn;
	return 0;
}

static void le_adv_stop_free_conn(const struct bt_le_ext_adv *adv, uint8_t status)
{
	struct bt_conn *conn;

	if (!adv_is_directed(adv)) {
		conn = bt_conn_lookup_state_le(adv->id, BT_ADDR_LE_NONE,
					       BT_CONN_ADV_CONNECTABLE);
	} else {
		conn = bt_conn_lookup_state_le(adv->id, &adv->target_addr,
					       BT_CONN_ADV_DIR_CONNECTABLE);
	}

	if (conn) {
		conn->err = status;
		bt_conn_set_state(conn, BT_CONN_DISCONNECTED);
		bt_conn_unref(conn);
	}
}

/* What keeps an advertiser from being started with these parameters */
static int adv_start_check(const struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param)
{
	if (!atomic_test_bit(bt_dev.flags, BT_DEV_READY)) {
		return -EAGAIN;
	}

	if (!bt_dev_le_supported()) {
		return -ENOTSUP;
	}

	if (!valid_adv_param(param)) {
		return -EINVAL;
	}

	if (!adv_peer_addr_res_ok(param)) {
		return -ENOTSUP;
	}

	if (!(IS_ENABLED(CONFIG_BT_EXT_ADV) && BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) &&
	    !bt_id_adv_random_addr_check(param)) {
		return -EINVAL;
	}

	return atomic_test_bit(adv->flags, BT_ADV_ENABLED) ? -EALREADY : 0;
}

static void adv_target_addr_set(struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param)
{
	bt_addr_le_copy(&adv->target_addr, (param->peer != NULL) ? param->peer : BT_ADDR_LE_ANY);
}

/* Whether the advertiser is scannable with these parameters and the legacy commands */
static bool adv_param_scannable(const struct bt_le_adv_param *param, bool has_scan_data)
{
	if (param->options & BT_LE_ADV_OPT_CONN) {
		return param->peer == NULL;
	}

	return (param->options & BT_LE_ADV_OPT_SCANNABLE) || has_scan_data;
}

/* The legacy command that sets the parameters */
static void adv_param_add(struct net_buf *buf, const struct bt_le_adv_param *param,
			  bool has_scan_data, uint8_t own_addr_type)
{
	struct bt_hci_cp_le_set_adv_param *set_param;

	set_param = net_buf_add(buf, sizeof(*set_param));
	(void)memset(set_param, 0, sizeof(*set_param));

	set_param->min_interval = sys_cpu_to_le16(param->interval_min);
	set_param->max_interval = sys_cpu_to_le16(param->interval_max);
	set_param->channel_map  = get_adv_channel_map(param->options);
	set_param->filter_policy = get_filter_policy(param->options);
	set_param->own_addr_type = own_addr_type;

	if (param->options & BT_LE_ADV_OPT_CONN) {
		if (param->peer != NULL) {
			if (param->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY) {
				set_param->type = BT_HCI_ADV_DIRECT_IND_LOW_DUTY;
			} else {
				set_param->type = BT_HCI_ADV_DIRECT_IND;
			}

			bt_addr_le_copy(&set_param->direct_addr, param->peer);
		} else {
			set_param->type = BT_HCI_ADV_IND;
		}
	} else if (adv_param_scannable(param, has_scan_data)) {
		set_param->type = BT_HCI_ADV_SCAN_IND;
	} else {
		set_param->type = BT_HCI_ADV_NONCONN_IND;
	}
}

/* The advertiser has the parameters */
static void adv_param_applied(struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param,
			      bool has_scan_data)
{
#if defined(CONFIG_BT_EXT_ADV)
	adv->sid = BT_GAP_SID_INVALID;
#endif /* CONFIG_BT_EXT_ADV */

	adv->options = param->options;

	atomic_set_bit_to(adv->flags, BT_ADV_CONNECTABLE, param->options & BT_LE_ADV_OPT_CONN);

	atomic_set_bit_to(adv->flags, BT_ADV_SCANNABLE, adv_param_scannable(param, has_scan_data));

	atomic_set_bit_to(adv->flags, BT_ADV_USE_IDENTITY,
			  param->options & BT_LE_ADV_OPT_USE_IDENTITY);
}

static int adv_start_legacy(struct bt_le_ext_adv *adv,
			   const struct bt_le_adv_param *param,
			   const struct bt_data *ad, size_t ad_len,
			   const struct bt_data *sd, size_t sd_len)
{
	bool dir_adv = (param->peer != NULL);
	struct bt_conn *conn = NULL;
	uint8_t own_addr_type;
	struct net_buf *buf;
	int err;

	err = adv_start_check(adv, param);
	if (err != 0) {
		return err;
	}

	/* Add any IRK keys that are still pending (e.g. loaded from settings
	 * but not yet pushed to the controller RL) before advertising begins.
	 */
	if (IS_ENABLED(CONFIG_BT_SMP) && atomic_test_bit(bt_dev.flags, BT_DEV_ID_PENDING)) {
		bt_id_pending_keys_update();
	}

	atomic_clear_bit(bt_dev.flags, BT_DEV_RPA_VALID);

	adv->id = param->id;
	bt_dev.adv_conn_id = adv->id;

	err = bt_id_set_adv_own_addr(adv, param->options, dir_adv, &own_addr_type);
	if (err) {
		return err;
	}

	adv_target_addr_set(adv, param);

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	adv_param_add(buf, param, sd != NULL, own_addr_type);

	err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_ADV_PARAM, net_buf_take_plain(&buf), NULL);
	if (err) {
		return err;
	}

	bt_id_save_adv_addr(adv, own_addr_type);

	if (!dir_adv) {
		err = le_adv_update(adv, ad, ad_len, sd, sd_len, false,
				    adv_param_scannable(param, sd != NULL));
		if (err) {
			return err;
		}
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && (param->options & BT_LE_ADV_OPT_CONN)) {
		err = le_adv_start_add_conn(adv, &conn);
		if (err) {
			return err;
		}
	}

	/* Advertising that ended can have left its timeout scheduled. Cancelled only here, as a
	 * start that fails earlier leaves advertising paused for an address update as it was.
	 */
	bt_le_lim_adv_cancel_timeout(adv);

	err = bt_le_adv_set_enable(adv, true);
	if (err) {
		LOG_ERR("Failed to start advertiser");
		if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && conn) {
			bt_conn_set_state(conn, BT_CONN_DISCONNECTED);
			bt_conn_unref(conn);
		}

		return err;
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && conn) {
		/* If undirected connectable advertiser we have created a
		 * connection object that we don't yet give to the application.
		 * Since we don't give the application a reference to manage in
		 * this case, we need to release this reference here
		 */
		bt_conn_unref(conn);
	}

	adv_param_applied(adv, param, sd != NULL);

	return 0;
}

static bool valid_adv_tx_power(const struct bt_le_adv_param *param)
{
	return (param->options & BT_LE_ADV_OPT_TX_POWER) == 0U ||
	       IN_RANGE(param->tx_power, BT_HCI_LE_ADV_TX_POWER_MIN, BT_HCI_LE_ADV_TX_POWER_MAX);
}

static uint16_t ext_adv_param_opcode(void)
{
	return (IS_ENABLED(CONFIG_BT_EXT_ADV_CODING_SELECTION) &&
		BT_FEAT_LE_ADV_CODING_SEL(bt_dev.le.features))
		       ? BT_HCI_OP_LE_SET_EXT_ADV_PARAM_V2
		       : BT_HCI_OP_LE_SET_EXT_ADV_PARAM;
}

/* Whether an advertising set is scannable with these parameters */
static bool ext_adv_param_scannable(const struct bt_le_adv_param *param, bool has_scan_data)
{
	if ((param->options & BT_LE_ADV_OPT_SCANNABLE) || has_scan_data) {
		return true;
	}

	/* When using non-extended adv packets then undirected
	 * advertising has to be scannable as well.
	 * We didn't require this option to be set before, so
	 * it is implicitly set instead in this case.
	 */
	return (param->options & BT_LE_ADV_OPT_CONN) && param->peer == NULL &&
	       !(param->options & BT_LE_ADV_OPT_EXT_ADV);
}

/* The command that sets the parameters */
static void ext_adv_param_add(struct net_buf *buf, const struct bt_le_ext_adv *adv,
			      const struct bt_le_adv_param *param, bool has_scan_data,
			      uint8_t own_addr_type)
{
	const uint16_t opcode = ext_adv_param_opcode();
	const uint16_t size = (opcode == BT_HCI_OP_LE_SET_EXT_ADV_PARAM_V2)
				      ? sizeof(struct bt_hci_cp_le_set_ext_adv_param_v2)
				      : sizeof(struct bt_hci_cp_le_set_ext_adv_param);
	const bool is_ext_adv = (param->options & BT_LE_ADV_OPT_EXT_ADV) != 0U;
	struct bt_hci_cp_le_set_ext_adv_param_v2 *cp;
	const bool dir_adv = param->peer != NULL;
	uint16_t props = 0;

	cp = net_buf_add(buf, size);
	(void)memset(cp, 0, size);

	cp->handle = adv->handle;
	sys_put_le24(param->interval_min, cp->prim_min_interval);
	sys_put_le24(param->interval_max, cp->prim_max_interval);
	cp->prim_channel_map = get_adv_channel_map(param->options);
	cp->own_addr_type = own_addr_type;
	cp->filter_policy = get_filter_policy(param->options);
	cp->tx_power = (param->options & BT_LE_ADV_OPT_TX_POWER) != 0U ?
		       param->tx_power : BT_HCI_LE_ADV_TX_POWER_NO_PREF;
	cp->prim_adv_phy = BT_HCI_LE_PHY_1M;

	if (is_ext_adv && !(param->options & BT_LE_ADV_OPT_NO_2M)) {
		cp->sec_adv_phy = BT_HCI_LE_PHY_2M;
	} else {
		cp->sec_adv_phy = BT_HCI_LE_PHY_1M;
	}

	if (param->options & BT_LE_ADV_OPT_CODED) {
		cp->prim_adv_phy = BT_HCI_LE_PHY_CODED;
		cp->sec_adv_phy = BT_HCI_LE_PHY_CODED;

		if (IS_ENABLED(CONFIG_BT_EXT_ADV_CODING_SELECTION) &&
		    opcode == BT_HCI_OP_LE_SET_EXT_ADV_PARAM_V2) {
			uint8_t adv_phy_opt;

			if (param->options & BT_LE_ADV_OPT_REQUIRE_S8_CODING) {
				adv_phy_opt = BT_HCI_LE_ADV_PHY_OPTION_REQUIRE_S8;
			} else if (param->options & BT_LE_ADV_OPT_REQUIRE_S2_CODING) {
				adv_phy_opt = BT_HCI_LE_ADV_PHY_OPTION_REQUIRE_S2;
			} else {
				adv_phy_opt = BT_HCI_LE_ADV_PHY_OPTION_NO_REQUIRED;
			}

			cp->prim_adv_phy_opt = adv_phy_opt;
			cp->sec_adv_phy_opt = adv_phy_opt;
		}
	}

	if (!is_ext_adv) {
		props |= BT_HCI_LE_ADV_PROP_LEGACY;
	}

	if (param->options & BT_LE_ADV_OPT_USE_TX_POWER) {
		props |= BT_HCI_LE_ADV_PROP_TX_POWER;
	}

	if (param->options & BT_LE_ADV_OPT_ANONYMOUS) {
		props |= BT_HCI_LE_ADV_PROP_ANON;
	}

	if (param->options & BT_LE_ADV_OPT_DECISION_PDUS) {
		props |= BT_HCI_LE_ADV_PROP_DECISION;
	}

	if (param->options & BT_LE_ADV_OPT_DECISION_ADVA) {
		props |= BT_HCI_LE_ADV_PROP_DECISION_ADVA;
	}

	if (param->options & BT_LE_ADV_OPT_DECISION_ADI) {
		props |= BT_HCI_LE_ADV_PROP_DECISION_ADI;
	}

	if (param->options & BT_LE_ADV_OPT_NOTIFY_SCAN_REQ) {
		cp->scan_req_notify_enable = BT_HCI_LE_ADV_SCAN_REQ_ENABLE;
	}

	if (param->options & BT_LE_ADV_OPT_CONN) {
		props |= BT_HCI_LE_ADV_PROP_CONN;
	}

	if (ext_adv_param_scannable(param, has_scan_data)) {
		props |= BT_HCI_LE_ADV_PROP_SCAN;
	}

	if (dir_adv) {
		props |= BT_HCI_LE_ADV_PROP_DIRECT;
		if (!(param->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY)) {
			props |= BT_HCI_LE_ADV_PROP_HI_DC_CONN;
		}

		bt_addr_le_copy(&cp->peer_addr, param->peer);
	}

	if (is_ext_adv) {
		cp->sid = param->sid;
	} else {
		/* The SID is ignored for legacy advertising, but 0 keeps the parameter valid */
		cp->sid = 0U;
	}

	cp->sec_adv_max_skip = param->secondary_max_skip;

	cp->props = sys_cpu_to_le16(props);
}

/* The set has the parameters, and its address */
static void ext_adv_param_applied(struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param,
				  bool has_scan_data, uint8_t own_addr_type)
{
	const bool is_ext_adv = (param->options & BT_LE_ADV_OPT_EXT_ADV) != 0U;

	adv->options = param->options;
#if defined(CONFIG_BT_EXT_ADV)
	/* Only set SID for extended advertising sets, else set BT_GAP_SID_INVALID for legacy adv */
	if (is_ext_adv) {
		adv->sid = param->sid;
	} else {
		adv->sid = BT_GAP_SID_INVALID;
	}
#endif /* CONFIG_BT_EXT_ADV */

	bt_id_save_adv_addr(adv, own_addr_type);

	atomic_set_bit_to(adv->flags, BT_ADV_CONNECTABLE, param->options & BT_LE_ADV_OPT_CONN);

	atomic_set_bit_to(adv->flags, BT_ADV_SCANNABLE,
			  ext_adv_param_scannable(param, has_scan_data));

	atomic_set_bit_to(adv->flags, BT_ADV_USE_IDENTITY,
			  param->options & BT_LE_ADV_OPT_USE_IDENTITY);

	atomic_set_bit_to(adv->flags, BT_ADV_EXT_ADV, is_ext_adv);

	atomic_set_bit_to(adv->flags, BT_ADV_RANDOM_ADDR_UPDATED,
			  own_addr_type == BT_HCI_OWN_ADDR_RANDOM);
}

static int le_ext_adv_param_set(struct bt_le_ext_adv *adv,
				const struct bt_le_adv_param *param,
				bool  has_scan_data)
{
	struct net_buf *buf, *rsp;
	uint8_t own_addr_type;
	int err;

	if (!valid_adv_tx_power(param)) {
		return -EINVAL;
	}

	err = bt_id_set_adv_own_addr(adv, param->options, param->peer != NULL, &own_addr_type);
	if (err) {
		return err;
	}

	adv_target_addr_set(adv, param);

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	ext_adv_param_add(buf, adv, param, has_scan_data, own_addr_type);

	err = bt_hci_cmd_send_sync(ext_adv_param_opcode(), net_buf_take_plain(&buf), &rsp);
	if (err) {
		return err;
	}

#if defined(CONFIG_BT_EXT_ADV)
	struct bt_hci_rp_le_set_ext_adv_param *rp = (void *)rsp->data;

	adv->tx_power = rp->tx_power;
#endif /* defined(CONFIG_BT_EXT_ADV) */

	net_buf_drop(&rsp);

	atomic_set_bit(adv->flags, BT_ADV_PARAMS_SET);

	if (atomic_test_and_clear_bit(adv->flags, BT_ADV_RANDOM_ADDR_PENDING)) {
		err = bt_id_set_adv_random_addr(adv, &adv->adv_addr.a);
		if (err) {
			return err;
		}
	}

	ext_adv_param_applied(adv, param, has_scan_data, own_addr_type);

	return 0;
}

static int adv_start_ext(struct bt_le_ext_adv *adv,
			const struct bt_le_adv_param *param,
			const struct bt_data *ad, size_t ad_len,
			const struct bt_data *sd, size_t sd_len)
{
	struct bt_le_ext_adv_start_param start_param = {
		.timeout = 0,
		.num_events = 0,
	};
	bool dir_adv = (param->peer != NULL);
	struct bt_conn *conn = NULL;
	int err;

	err = adv_start_check(adv, param);
	if (err != 0) {
		return err;
	}

	if (IS_ENABLED(CONFIG_BT_SMP) && atomic_test_bit(bt_dev.flags, BT_DEV_ID_PENDING)) {
		bt_id_pending_keys_update();
	}

	adv->id = param->id;

	err = le_ext_adv_param_set(adv, param, sd != NULL);
	if (err) {
		return err;
	}

	if (!dir_adv) {
		if (IS_ENABLED(CONFIG_BT_EXT_ADV)) {
			err = bt_le_ext_adv_set_data(adv, ad, ad_len, sd, sd_len);
			if (err) {
				return err;
			}
		}
	} else {
		if (!(param->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY)) {
			start_param.timeout =
				BT_GAP_ADV_HIGH_DUTY_CYCLE_MAX_TIMEOUT;
			atomic_set_bit(adv->flags, BT_ADV_LIMITED);
		}
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && (param->options & BT_LE_ADV_OPT_CONN)) {
		err = le_adv_start_add_conn(adv, &conn);
		if (err) {
			return err;
		}
	}

	err = bt_le_adv_set_enable_ext(adv, true, &start_param);
	if (err) {
		LOG_ERR("Failed to start advertiser");
		if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && conn) {
			bt_conn_set_state(conn, BT_CONN_DISCONNECTED);
			bt_conn_unref(conn);
		}

		return err;
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && conn) {
		/* If undirected connectable advertiser we have created a
		 * connection object that we don't yet give to the application.
		 * Since we don't give the application a reference to manage in
		 * this case, we need to release this reference here
		 */
		bt_conn_unref(conn);
	}

	return 0;
}

#if defined(CONFIG_BT_LIM_ADV)
void bt_le_lim_adv_cancel_timeout(struct bt_le_ext_adv *adv)
{
	(void)k_work_cancel_delayable(&adv->lim_adv_timeout_work);
}
#endif /* CONFIG_BT_LIM_ADV */

BT_ASYNC_INNER_FN(bt_le_adv_start)(
	const struct bt_le_adv_param *param, const struct bt_data *ad, size_t ad_len,
	const struct bt_data *sd, size_t sd_len)
{
	struct bt_le_ext_adv *adv;
	int err;

	/* Nothing would end the limited discoverable mode. Directed advertising
	 * ignores the data.
	 */
	if (!IS_ENABLED(CONFIG_BT_LIM_ADV) && param->peer == NULL && ad_is_limited(ad, ad_len)) {
		return -ENOTSUP;
	}

	err = adv_create_legacy();
	if (err) {
		return err;
	}

	adv = bt_le_adv_lookup_legacy();

	if (IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	    BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		err = adv_start_ext(adv, param, ad, ad_len, sd, sd_len);
	} else {
		err = adv_start_legacy(adv, param, ad, ad_len, sd, sd_len);
	}

	if (err != 0) {
		bt_le_adv_delete_legacy();
		return err;
	}

#if defined(CONFIG_BT_LIM_ADV)
	if (param->peer == NULL && ad_is_limited(ad, ad_len)) {
		k_work_init_delayable(&adv->lim_adv_timeout_work, adv_timeout);
		bt_work_reschedule(&adv->lim_adv_timeout_work,
				   K_SECONDS(CONFIG_BT_LIM_ADV_TIMEOUT));
	}
#endif /* CONFIG_BT_LIM_ADV */

	return 0;
}

/* A set paused for an RPA update counts as started: the rotation resumes it, and may have its
 * enable command pending. The rotation sets BT_ADV_PAUSED_FOR_RPA_UPDATE before its disable
 * command clears BT_ADV_ENABLED, and clears it after its enable command has set BT_ADV_ENABLED,
 * so every snapshot of the flags of a started set has one of the two. Two separate reads can miss
 * both.
 */
#define ADV_STARTED_MASK (ATOMIC_MASK(BT_ADV_PAUSED_FOR_RPA_UPDATE) | ATOMIC_MASK(BT_ADV_ENABLED))

BUILD_ASSERT(BT_ADV_PAUSED_FOR_RPA_UPDATE / ATOMIC_BITS == BT_ADV_ENABLED / ATOMIC_BITS,
	     "One atomic operation must cover both flags");

/* Clears BT_ADV_PAUSED_FOR_RPA_UPDATE, which cancels the resume of a paused set, and reports
 * whether the set was started, from the same snapshot of the flags.
 */
static bool adv_begin_stop(struct bt_le_ext_adv *adv)
{
	const atomic_val_t not_paused = (atomic_val_t)~ATOMIC_MASK(BT_ADV_PAUSED_FOR_RPA_UPDATE);
	const atomic_val_t old =
		atomic_and(ATOMIC_ELEM(adv->flags, BT_ADV_PAUSED_FOR_RPA_UPDATE), not_paused);

	return ((unsigned long)old & ADV_STARTED_MASK) != 0UL;
}

BT_ASYNC_INNER_FN(bt_le_adv_stop)(void)
{
	struct bt_le_ext_adv *adv = bt_le_adv_lookup_legacy();
	int err;

	if (!adv) {
		LOG_ERR("No valid legacy adv to stop");
		return 0;
	}

	bt_le_lim_adv_cancel_timeout(adv);

	/* A paused set is stopped like an enabled one, see bt_le_ext_adv_stop() */
	if (!adv_begin_stop(adv)) {
		/* Legacy advertiser exists, but is not currently advertising.
		 * This happens when keep advertising behavior is active but
		 * no conn object is available to do connectable advertising.
		 */
		bt_le_adv_delete_legacy();
		return 0;
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) &&
	    atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		le_adv_stop_free_conn(adv, 0);
	}

	if (IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	    BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		err = bt_le_adv_set_enable_ext(adv, false, NULL);
		if (err) {
			return err;
		}
	} else {
		err = bt_le_adv_set_enable_legacy(adv, false);
		if (err) {
			return err;
		}
	}

	bt_le_adv_delete_legacy();

#if defined(CONFIG_BT_OBSERVER)
	if (!(IS_ENABLED(CONFIG_BT_EXT_ADV) &&
	      BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) &&
	    !IS_ENABLED(CONFIG_BT_PRIVACY) &&
	    !IS_ENABLED(CONFIG_BT_SCAN_WITH_IDENTITY)) {
		/* If scan is ongoing set back NRPA */
		if (atomic_test_bit(bt_dev.flags, BT_DEV_SCANNING)) {
			bt_le_scan_set_enable(BT_HCI_LE_SCAN_DISABLE);
			bt_id_set_private_addr(BT_ID_DEFAULT);
			bt_le_scan_set_enable(BT_HCI_LE_SCAN_ENABLE);
		}
	}
#endif /* defined(CONFIG_BT_OBSERVER) */

	return 0;
}

#if defined(CONFIG_BT_EXT_ADV)
int bt_le_ext_adv_get_info(const struct bt_le_ext_adv *adv,
			   struct bt_le_ext_adv_info *info)
{
	if (!IS_ARRAY_ELEMENT(adv_pool, adv)) {
		LOG_DBG("adv %p is a valid pointer from bt_le_ext_adv_create", adv);
		return -EINVAL;
	}

	if (!atomic_test_bit(adv->flags, BT_ADV_CREATED)) {
		LOG_DBG("Advertising set %p is not created", adv);
		return -EINVAL;
	}

	if (info == NULL) {
		LOG_DBG("info is NULL");
		return -EINVAL;
	}

	info->id = adv->id;
	info->sid = adv->sid;
	info->tx_power = adv->tx_power;
	info->addr = &adv->adv_addr;

	if (atomic_test_bit(adv->flags, BT_ADV_ENABLED)) {
		info->ext_adv_state = BT_LE_EXT_ADV_STATE_ENABLED;
	} else {
		info->ext_adv_state = BT_LE_EXT_ADV_STATE_DISABLED;
	}

	if (IS_ENABLED(CONFIG_BT_PER_ADV)) {
		if (atomic_test_bit(adv->flags, BT_PER_ADV_ENABLED)) {
			info->per_adv_state = BT_LE_PER_ADV_STATE_ENABLED;
		} else if (atomic_test_bit(adv->flags, BT_PER_ADV_PARAMS_SET)) {
			info->per_adv_state = BT_LE_PER_ADV_STATE_DISABLED;
		} else {
			info->per_adv_state = BT_LE_PER_ADV_STATE_NONE;
		}
	} else {
		info->per_adv_state = BT_LE_PER_ADV_STATE_NONE;
	}

	return 0;
}

static bool adv_decision_supported(const struct bt_le_adv_param *param)
{
	return !IS_ENABLED(CONFIG_BT_DECISION_BASED_ADV_FILTERING) ||
	       (param->options & ADV_OPT_DECISION_ALL) == 0U || bt_le_decision_supported();
}

/* A set that the controller does not know yet */
static int ext_adv_new(const struct bt_le_adv_param *param, const struct bt_le_ext_adv_cb *cb,
		       struct bt_le_ext_adv **out_adv)
{
	struct bt_le_ext_adv *adv;

	if (!atomic_test_bit(bt_dev.flags, BT_DEV_READY)) {
		return -EAGAIN;
	}

	if (!bt_dev_le_supported()) {
		return -ENOTSUP;
	}

	if (out_adv == NULL) {
		LOG_DBG("out_adv is NULL");

		return -EINVAL;
	}

	if (!valid_adv_ext_param(param)) {
		return -EINVAL;
	}

	if (!adv_peer_addr_res_ok(param) || !adv_decision_supported(param)) {
		return -ENOTSUP;
	}

	adv = adv_new();
	if (!adv) {
		return -ENOMEM;
	}

	adv->id = param->id;
	adv->cb = cb;
	*out_adv = adv;

	return 0;
}

BT_ASYNC_INNER_FN(bt_le_ext_adv_create)(
	const struct bt_le_adv_param *param, const struct bt_le_ext_adv_cb *cb,
	struct bt_le_ext_adv **out_adv)
{
	struct bt_le_ext_adv *adv;
	int err;

	err = ext_adv_new(param, cb, (out_adv != NULL) ? &adv : NULL);
	if (err != 0) {
		return err;
	}

	err = le_ext_adv_param_set(adv, param, false);
	if (err) {
		adv_delete(adv);
		return err;
	}

	*out_adv = adv;
	return 0;
}

/* Reads both flags in one snapshot, see ADV_STARTED_MASK */
static bool adv_is_started(const struct bt_le_ext_adv *adv)
{
	return ((unsigned long)atomic_get(ATOMIC_ELEM(adv->flags, BT_ADV_PAUSED_FOR_RPA_UPDATE)) &
		ADV_STARTED_MASK) != 0UL;
}

static int ext_adv_update_param_check(const struct bt_le_ext_adv *adv,
				      const struct bt_le_adv_param *param)
{
	if (!valid_adv_ext_param(param)) {
		return -EINVAL;
	}

	if (!adv_peer_addr_res_ok(param) || !adv_decision_supported(param)) {
		return -ENOTSUP;
	}

	if (IS_ENABLED(CONFIG_BT_PER_ADV) &&
	    atomic_test_bit(adv->flags, BT_PER_ADV_PARAMS_SET)) {
		/* If params for per adv has been set, do not allow setting
		 * connectable, scanable or use legacy adv
		 */
		if (param->options & BT_LE_ADV_OPT_CONN ||
		    param->options & BT_LE_ADV_OPT_SCANNABLE ||
		    !(param->options & BT_LE_ADV_OPT_EXT_ADV) ||
		    param->options & BT_LE_ADV_OPT_ANONYMOUS) {
			return -EINVAL;
		}
	}

	return adv_is_started(adv) ? -EINVAL : 0;
}

BT_ASYNC_INNER_FN(bt_le_ext_adv_update_param)(
	struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param)
{
	int err;

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	err = ext_adv_update_param_check(adv, param);
	if (err != 0) {
		return err;
	}

	if (param->id != adv->id) {
		atomic_clear_bit(adv->flags, BT_ADV_RPA_VALID);
	}

	return le_ext_adv_param_set(adv, param, false);
}

/* Whether a set that is started gets a private address, unless it has one that is still valid.
 *
 * With privacy that is also asked for when the set holds a valid RPA: it then only restarts the RPA
 * timer, which stops at a rotation while nothing uses an RPA.
 */
static bool ext_adv_start_has_private_addr(const struct bt_le_ext_adv *adv)
{
	if (atomic_test_bit(adv->flags, BT_ADV_USE_IDENTITY) ||
	    (atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE) && !IS_ENABLED(CONFIG_BT_PRIVACY))) {
		return false;
	}

	return !atomic_test_bit(adv->flags, BT_ADV_RANDOM_ADDR_UPDATED) ||
	       atomic_test_bit(adv->flags, BT_PER_ADV_ENABLED) || IS_ENABLED(CONFIG_BT_PRIVACY);
}

BT_ASYNC_INNER_FN(bt_le_ext_adv_start)(
	struct bt_le_ext_adv *adv, const struct bt_le_ext_adv_start_param *param)
{
	struct bt_conn *conn = NULL;
	int err = 0;

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	if (adv_is_started(adv)) {
		return -EALREADY;
	}

	if (IS_ENABLED(CONFIG_BT_SMP) && atomic_test_bit(bt_dev.flags, BT_DEV_ID_PENDING)) {
		bt_id_pending_keys_update();
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) &&
	    atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		err = le_adv_start_add_conn(adv, &conn);
		if (err) {
			return err;
		}
	}

	/* Before the address setup, which leaves the RPA of a limited set alone */
	atomic_set_bit_to(adv->flags, BT_ADV_LIMITED, param &&
			  (param->timeout > 0 || param->num_events > 0));

	if (ext_adv_start_has_private_addr(adv)) {
		err = bt_id_set_adv_private_addr(adv, adv->options);
	}

	/* The next start takes another one */
	atomic_clear_bit(adv->flags, BT_ADV_RANDOM_ADDR_UPDATED);

	/* A Resolvable Tag generated for another address would let observers link the two
	 * addresses.
	 */
	if (IS_ENABLED(CONFIG_BT_DECISION_BASED_ADV_FILTERING) && err == 0 &&
	    bt_le_decision_tag_in_use(adv)) {
		err = bt_le_decision_data_sync(adv);
	}

	if (err == 0) {
		err = bt_le_adv_set_enable_ext(adv, true, param);
	}

	if (err) {
		LOG_ERR("Failed to start advertiser");
		atomic_clear_bit(adv->flags, BT_ADV_LIMITED);
		if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && conn) {
			bt_conn_set_state(conn, BT_CONN_DISCONNECTED);
			bt_conn_unref(conn);
		}

		return err;
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && conn) {
		/* If undirected connectable advertiser we have created a
		 * connection object that we don't yet give to the application.
		 * Since we don't give the application a reference to manage in
		 * this case, we need to release this reference here
		 */
		bt_conn_unref(conn);
	}

	return 0;
}

BT_ASYNC_INNER_FN(bt_le_ext_adv_stop)(struct bt_le_ext_adv *adv)
{
	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	bt_le_lim_adv_cancel_timeout(adv);

	/* A set paused for an RPA update is stopped like an enabled one: the rotation may have its
	 * enable command pending, which the disable command below then follows.
	 */
	if (!adv_begin_stop(adv)) {
		return 0;
	}

	if (atomic_test_and_clear_bit(adv->flags, BT_ADV_LIMITED)) {
		bt_id_adv_limited_stopped(adv);

#if defined(CONFIG_BT_SMP)
		bt_id_pending_keys_update();
#endif
	}

	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) &&
	    atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		le_adv_stop_free_conn(adv, 0);
	}

	return bt_le_adv_set_enable_ext(adv, false, NULL);
}

BT_ASYNC_INNER_FN(bt_le_ext_adv_set_data)(
	struct bt_le_ext_adv *adv, const struct bt_data *ad, size_t ad_len,
	const struct bt_data *sd, size_t sd_len)
{
	bool ext_adv, scannable;

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	ext_adv = atomic_test_bit(adv->flags, BT_ADV_EXT_ADV);
	scannable = atomic_test_bit(adv->flags, BT_ADV_SCANNABLE);

	if (ext_adv) {
		if ((scannable && ad_len) ||
		    (!scannable && sd_len)) {
			return -ENOTSUP;
		}
	}

	return le_adv_update(adv, ad, ad_len, sd, sd_len, ext_adv, scannable);
}

BT_ASYNC_INNER_FN(bt_le_ext_adv_delete)(struct bt_le_ext_adv *adv)
{
	struct bt_hci_cp_le_remove_adv_set *cp;
	struct net_buf *buf;
	int err;

	if (!BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	/* Advertising set should be stopped first */
	if (adv_is_started(adv)) {
		return -EINVAL;
	}

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		LOG_WRN("No HCI buffers");
		return -ENOBUFS;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	cp->handle = adv->handle;

	err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_REMOVE_ADV_SET, net_buf_take_plain(&buf), NULL);
	if (err) {
		return err;
	}

	if (IS_ENABLED(CONFIG_BT_DECISION_BASED_ADV_FILTERING)) {
		bt_le_decision_data_clear(adv);
	}

	adv_delete(adv);

	return 0;
}
#endif /* defined(CONFIG_BT_EXT_ADV) */

#if defined(CONFIG_BT_LIM_ADV)
#define ADV_TIMEOUT_RETRY_MS 10

static void adv_timeout(struct k_work *work)
{
	int err = 0;
	struct k_work_delayable *dwork;
	struct bt_le_ext_adv *adv;

	dwork = k_work_delayable_from_work(work);
	adv = CONTAINER_OF(dwork, struct bt_le_ext_adv, lim_adv_timeout_work);

#if defined(CONFIG_BT_EXT_ADV)
	if (adv == bt_dev.adv) {
		err = bt_le_adv_stop();
	} else {
		err = bt_le_ext_adv_stop(adv);
	}
#else
	err = bt_le_adv_stop();
#endif
	if (IS_ENABLED(CONFIG_BT_ASYNC_API) && err == -EBUSY) {
		/* An operation is being started that does not let it in between */
		(void)bt_work_reschedule(dwork, K_MSEC(ADV_TIMEOUT_RETRY_MS));
		return;
	}

	if (err) {
		LOG_WRN("Failed to stop advertising: %d", err);
	}
}
#endif /* CONFIG_BT_LIM_ADV */

#if defined(CONFIG_BT_PER_ADV)
int bt_le_per_adv_set_param(struct bt_le_ext_adv *adv,
			    const struct bt_le_per_adv_param *param)
{
#if defined(CONFIG_BT_PER_ADV_RSP)
	/* The v2 struct can be used even if we end up sending a v1 command
	 * because they have the same layout for the common fields.
	 * V2 simply adds fields at the end of the v1 command.
	 */
	struct bt_hci_cp_le_set_per_adv_param_v2 *cp;
#else
	struct bt_hci_cp_le_set_per_adv_param *cp;
#endif /* CONFIG_BT_PER_ADV_RSP */

	uint16_t opcode;
	uint16_t size;
	struct net_buf *buf;
	int err;
	uint16_t props = 0;

	if (IS_ENABLED(CONFIG_BT_PER_ADV_RSP) && BT_FEAT_LE_PAWR_ADVERTISER(bt_dev.le.features)) {
		opcode = BT_HCI_OP_LE_SET_PER_ADV_PARAM_V2;
		size = sizeof(struct bt_hci_cp_le_set_per_adv_param_v2);
	} else if (BT_FEAT_LE_EXT_PER_ADV(bt_dev.le.features)) {
		opcode = BT_HCI_OP_LE_SET_PER_ADV_PARAM;
		size = sizeof(struct bt_hci_cp_le_set_per_adv_param);
	} else {
		return -ENOTSUP;
	}

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	if (atomic_test_bit(adv->flags, BT_ADV_SCANNABLE)) {
		return -EINVAL;
	} else if (atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		return -EINVAL;
	} else if (!atomic_test_bit(adv->flags, BT_ADV_EXT_ADV)) {
		return -EINVAL;
	}

	if (param->interval_min < BT_GAP_PER_ADV_MIN_INTERVAL ||
	    param->interval_max > BT_GAP_PER_ADV_MAX_INTERVAL ||
	    param->interval_min > param->interval_max) {
		return -EINVAL;
	}

	if (!BT_FEAT_LE_PER_ADV_ADI_SUPP(bt_dev.le.features) &&
	    (param->options & BT_LE_PER_ADV_OPT_INCLUDE_ADI)) {
		return -ENOTSUP;
	}

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	cp = net_buf_add(buf, size);
	(void)memset(cp, 0, size);

	cp->handle = adv->handle;
	cp->min_interval = sys_cpu_to_le16(param->interval_min);
	cp->max_interval = sys_cpu_to_le16(param->interval_max);

	if (param->options & BT_LE_PER_ADV_OPT_USE_TX_POWER) {
		props |= BT_HCI_LE_ADV_PROP_TX_POWER;
	}

	cp->props = sys_cpu_to_le16(props);

#if defined(CONFIG_BT_PER_ADV_RSP)
	if (opcode == BT_HCI_OP_LE_SET_PER_ADV_PARAM_V2) {
		cp->num_subevents = param->num_subevents;
		cp->subevent_interval = param->subevent_interval;
		cp->response_slot_delay = param->response_slot_delay;
		cp->response_slot_spacing = param->response_slot_spacing;
		cp->num_response_slots = param->num_response_slots;
	}
#endif /* CONFIG_BT_PER_ADV_RSP */

	err = bt_hci_cmd_send_sync(opcode, net_buf_take_plain(&buf), NULL);
	if (err) {
		return err;
	}

	if (param->options & BT_LE_PER_ADV_OPT_INCLUDE_ADI) {
		atomic_set_bit(adv->flags, BT_PER_ADV_INCLUDE_ADI);
	} else {
		atomic_clear_bit(adv->flags, BT_PER_ADV_INCLUDE_ADI);
	}

	atomic_set_bit(adv->flags, BT_PER_ADV_PARAMS_SET);

	return 0;
}

int bt_le_per_adv_set_data(const struct bt_le_ext_adv *adv,
			   const struct bt_data *ad, size_t ad_len)
{
	size_t total_len_bytes = 0;

	if (!BT_FEAT_LE_EXT_PER_ADV(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	if (!atomic_test_bit(adv->flags, BT_PER_ADV_PARAMS_SET)) {
		return -EINVAL;
	}

	if (ad_len != 0 && ad == NULL) {
		return -EINVAL;
	}

	for (size_t i = 0; i < ad_len; i++) {
		total_len_bytes += ad[i].data_len + 2;
	}

	if ((total_len_bytes > BT_HCI_LE_PER_ADV_FRAG_MAX_LEN) &&
	    atomic_test_bit(adv->flags, BT_PER_ADV_ENABLED)) {
		/* It is not allowed to set periodic advertising data
		 * in multiple operations while it is running.
		 */
		return -EINVAL;
	}

	return hci_set_per_adv_data(adv, ad, ad_len);
}

int bt_le_per_adv_update_did(const struct bt_le_ext_adv *adv)
{
	struct bt_hci_cp_le_set_per_adv_data *cp;
	struct net_buf *buf;

	if (!BT_FEAT_LE_PER_ADV_ADI_SUPP(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	if (adv == NULL) {
		return -EINVAL;
	}

	if (!atomic_test_bit(adv->flags, BT_PER_ADV_ENABLED)) {
		return -EINVAL;
	}

	if (!atomic_test_bit(adv->flags, BT_PER_ADV_INCLUDE_ADI)) {
		return -EINVAL;
	}

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (buf == NULL) {
		return -ENOBUFS;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	(void)memset(cp, 0, sizeof(*cp));

	cp->handle = adv->handle;
	cp->op = BT_HCI_LE_EXT_ADV_OP_UNCHANGED_DATA;

	return bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_PER_ADV_DATA, net_buf_take_plain(&buf), NULL);
}

int bt_le_per_adv_set_subevent_data(const struct bt_le_ext_adv *adv, uint8_t num_subevents,
				    const struct bt_le_per_adv_subevent_data_params *params)
{
	struct bt_hci_cp_le_set_pawr_subevent_data *cp;
	struct bt_hci_cp_le_set_pawr_subevent_data_element *element;
	struct net_buf *buf;
	size_t cmd_length = sizeof(*cp);

	if (!BT_FEAT_LE_PAWR_ADVERTISER(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	for (size_t i = 0; i < num_subevents; i++) {
		cmd_length += sizeof(struct bt_hci_cp_le_set_pawr_subevent_data_element);
		cmd_length += params[i].data->len;
	}

	if (cmd_length > 0xFF) {
		return -EINVAL;
	}

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	cp->adv_handle = adv->handle;
	cp->num_subevents = num_subevents;

	for (size_t i = 0; i < num_subevents; i++) {
		element = net_buf_add(buf, sizeof(*element));
		element->subevent = params[i].subevent;
		element->response_slot_start = params[i].response_slot_start;
		element->response_slot_count = params[i].response_slot_count;
		element->subevent_data_length = params[i].data->len;
		net_buf_add_mem(buf, params[i].data->data, params[i].data->len);
	}

	return bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_PER_ADV_SUBEVENT_DATA,
				    net_buf_take_plain(&buf), NULL);
}

static int bt_le_per_adv_enable(struct bt_le_ext_adv *adv, bool enable)
{
	struct bt_hci_cp_le_set_per_adv_enable *cp;
	struct net_buf *buf;
	struct bt_hci_cmd_state_set state;
	int err;

	if (!BT_FEAT_LE_EXT_PER_ADV(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	if (adv == NULL) {
		LOG_DBG("adv is NULL");

		return -EINVAL;
	}

	/* TODO: We could setup some default ext adv params if not already set*/
	if (!atomic_test_bit(adv->flags, BT_PER_ADV_PARAMS_SET)) {
		return -EINVAL;
	}

	if (atomic_test_bit(adv->flags, BT_PER_ADV_ENABLED) == enable) {
		return -EALREADY;
	}

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	(void)memset(cp, 0, sizeof(*cp));

	cp->handle = adv->handle;

	if (enable) {
		cp->enable = BT_HCI_LE_SET_PER_ADV_ENABLE_ENABLE;

		if (atomic_test_bit(adv->flags, BT_PER_ADV_INCLUDE_ADI)) {
			cp->enable |= BT_HCI_LE_SET_PER_ADV_ENABLE_ADI;
		}
	} else {
		cp->enable = 0U;
	}

	bt_hci_cmd_state_set_init(buf, &state, adv->flags,
				  BT_PER_ADV_ENABLED, enable);

	err = bt_hci_cmd_send_sync(BT_HCI_OP_LE_SET_PER_ADV_ENABLE, net_buf_take_plain(&buf), NULL);
	if (err) {
		return err;
	}

	return 0;
}

int bt_le_per_adv_start(struct bt_le_ext_adv *adv)
{
	return bt_le_per_adv_enable(adv, true);
}

int bt_le_per_adv_stop(struct bt_le_ext_adv *adv)
{
	return bt_le_per_adv_enable(adv, false);
}

#if defined(CONFIG_BT_PER_ADV_RSP)
void bt_hci_le_per_adv_subevent_data_request(struct net_buf *buf)
{
	struct bt_hci_evt_le_per_adv_subevent_data_request *evt;
	struct bt_le_per_adv_data_request request;
	struct bt_le_ext_adv *adv;

	if (buf->len < sizeof(struct bt_hci_evt_le_per_adv_subevent_data_request)) {
		LOG_ERR("Invalid data request");

		return;
	}

	evt = net_buf_pull_mem(buf, sizeof(struct bt_hci_evt_le_per_adv_subevent_data_request));
	adv = bt_hci_adv_lookup_handle(evt->adv_handle);
	if (!adv) {
		LOG_ERR("Unknown advertising handle %d", evt->adv_handle);

		return;
	}

	request.start = evt->subevent_start;
	request.count = evt->subevent_data_count;

	if (adv->cb && adv->cb->pawr_data_request) {
		adv->cb->pawr_data_request(adv, &request);
	}
}

#if defined(CONFIG_BT_PER_ADV_RSP_REASSEMBLY)
static void pawr_rsp_reassembly_reset(struct pawr_rsp_reassembly *reassembly)
{
	net_buf_simple_reset(&reassembly->buf);
	reassembly->report_truncated = false;
}

static bool pawr_rsp_reassembly_active(const struct pawr_rsp_reassembly *reassembly)
{
	return reassembly->buf.len != 0 || reassembly->report_truncated;
}
#endif /* CONFIG_BT_PER_ADV_RSP_REASSEMBLY */

void bt_hci_le_per_adv_response_report(struct net_buf *buf)
{
	struct bt_hci_evt_le_per_adv_response_report *evt;
	struct bt_hci_evt_le_per_adv_response *response;
	struct bt_le_ext_adv *adv;
	struct bt_le_per_adv_response_info info;
	struct net_buf_simple data;

	if (buf->len < sizeof(struct bt_hci_evt_le_per_adv_response_report)) {
		LOG_ERR("Invalid response report");

		return;
	}

	evt = net_buf_pull_mem(buf, sizeof(struct bt_hci_evt_le_per_adv_response_report));
	adv = bt_hci_adv_lookup_handle(evt->adv_handle);
	if (!adv) {
		LOG_ERR("Unknown advertising handle %d", evt->adv_handle);

		return;
	}

	info.subevent = evt->subevent;
	info.tx_status = evt->tx_status;

	for (uint8_t i = 0; i < evt->num_responses; i++) {
		if (buf->len < sizeof(struct bt_hci_evt_le_per_adv_response)) {
			LOG_ERR("Invalid response report");

			return;
		}

		response = net_buf_pull_mem(buf, sizeof(struct bt_hci_evt_le_per_adv_response));
		info.tx_power = response->tx_power;
		info.rssi = response->rssi;
		info.cte_type = bt_get_df_cte_type(response->cte_type);
		info.response_slot = response->response_slot;

		if (buf->len < response->data_length) {
			LOG_ERR("Invalid response report");

			return;
		}

#if defined(CONFIG_BT_PER_ADV_RSP_REASSEMBLY)
		if (pawr_rsp_reassembly_active(&adv->pawr_rsp_reassembly) &&
		    (adv->pawr_rsp_reassembly.subevent != info.subevent ||
		     adv->pawr_rsp_reassembly.response_slot != info.response_slot)) {
			/* A partial chain is buffered (or was truncated) for a
			 * different response. Discard its state and start
			 * reassembling the new one.
			 */
			LOG_WRN("Response reassembly interrupted, discarding");
			pawr_rsp_reassembly_reset(&adv->pawr_rsp_reassembly);
		}
#endif

		if (response->data_status == BT_HCI_LE_ADV_EVT_TYPE_DATA_STATUS_PARTIAL) {
#if defined(CONFIG_BT_PER_ADV_RSP_REASSEMBLY)
			if (net_buf_simple_tailroom(&adv->pawr_rsp_reassembly.buf) <
			    response->data_length) {
				/* The fragment does not fit. Mark the chain truncated so
				 * the remaining fragments, including the terminating
				 * COMPLETE fragment, are dropped instead of reported.
				 */
				LOG_WRN("Response reassembly buffer overflow, discarding");
				net_buf_simple_reset(&adv->pawr_rsp_reassembly.buf);
				adv->pawr_rsp_reassembly.subevent = info.subevent;
				adv->pawr_rsp_reassembly.response_slot = info.response_slot;
				adv->pawr_rsp_reassembly.report_truncated = true;
				(void)net_buf_pull_mem(buf, response->data_length);
			} else {
				/* Record the response identity on the first fragment and
				 * buffer the data. The reassembled data is only reported
				 * once the matching COMPLETE report arrives.
				 */
				adv->pawr_rsp_reassembly.subevent = info.subevent;
				adv->pawr_rsp_reassembly.response_slot = info.response_slot;
				net_buf_simple_add_mem(&adv->pawr_rsp_reassembly.buf,
						       net_buf_pull_mem(buf, response->data_length),
						       response->data_length);
			}
#else
			LOG_WRN("Incomplete response report received, discarding");
			(void)net_buf_pull_mem(buf, response->data_length);
#endif /* CONFIG_BT_PER_ADV_RSP_REASSEMBLY */
		} else if (response->data_status == BT_HCI_LE_ADV_EVT_TYPE_DATA_STATUS_RX_FAILED) {
#if defined(CONFIG_BT_PER_ADV_RSP_REASSEMBLY)
			/* Reception failed, drop any partial chain in progress. */
			pawr_rsp_reassembly_reset(&adv->pawr_rsp_reassembly);
#endif /* CONFIG_BT_PER_ADV_RSP_REASSEMBLY */
			(void)net_buf_pull_mem(buf, response->data_length);

			if (adv->cb && adv->cb->pawr_response) {
				adv->cb->pawr_response(adv, &info, NULL);
			}
		} else if (response->data_status == BT_HCI_LE_ADV_EVT_TYPE_DATA_STATUS_COMPLETE) {
#if defined(CONFIG_BT_PER_ADV_RSP_REASSEMBLY)
			if (adv->pawr_rsp_reassembly.report_truncated ||
			    net_buf_simple_tailroom(&adv->pawr_rsp_reassembly.buf) <
				    response->data_length) {
				/* The chain was already truncated, or the final fragment
				 * does not fit. Drop the chain instead of reporting a
				 * partial response as if it were complete.
				 */
				LOG_WRN("Response reassembly buffer overflow, discarding");
				(void)net_buf_pull_mem(buf, response->data_length);
			} else if (adv->pawr_rsp_reassembly.buf.len != 0) {
				/* Final fragment of a buffered chain. */
				net_buf_simple_add_mem(&adv->pawr_rsp_reassembly.buf,
						       net_buf_pull_mem(buf, response->data_length),
						       response->data_length);

				if (adv->cb && adv->cb->pawr_response) {
					adv->cb->pawr_response(adv, &info,
							       &adv->pawr_rsp_reassembly.buf);
				}
			} else {
				/* Self-contained COMPLETE, no buffered chain. */
				net_buf_simple_init_with_data(
					&data, net_buf_pull_mem(buf, response->data_length),
					response->data_length);

				if (adv->cb && adv->cb->pawr_response) {
					adv->cb->pawr_response(adv, &info, &data);
				}
			}

			pawr_rsp_reassembly_reset(&adv->pawr_rsp_reassembly);
#else
			net_buf_simple_init_with_data(&data,
						      net_buf_pull_mem(buf, response->data_length),
						      response->data_length);

			if (adv->cb && adv->cb->pawr_response) {
				adv->cb->pawr_response(adv, &info, &data);
			}
#endif /* CONFIG_BT_PER_ADV_RSP_REASSEMBLY */
		} else {
			LOG_ERR("Invalid data status %d", response->data_status);
			(void)net_buf_pull_mem(buf, response->data_length);
		}
	}
}
#endif /* CONFIG_BT_PER_ADV_RSP */

#if defined(CONFIG_BT_PER_ADV_SYNC_TRANSFER_SENDER)
int bt_le_per_adv_set_info_transfer(const struct bt_le_ext_adv *adv,
				    const struct bt_conn *conn,
				    uint16_t service_data)
{
	struct bt_hci_cp_le_per_adv_set_info_transfer *cp;
	struct net_buf *buf;


	if (!BT_FEAT_LE_EXT_PER_ADV(bt_dev.le.features)) {
		return -ENOTSUP;
	} else if (!BT_FEAT_LE_PAST_SEND(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	buf = bt_hci_cmd_alloc(K_FOREVER);
	if (!buf) {
		return -ENOBUFS;
	}

	cp = net_buf_add(buf, sizeof(*cp));
	(void)memset(cp, 0, sizeof(*cp));

	cp->conn_handle = sys_cpu_to_le16(conn->handle);
	cp->adv_handle = adv->handle;
	cp->service_data = sys_cpu_to_le16(service_data);

	return bt_hci_cmd_send_sync(BT_HCI_OP_LE_PER_ADV_SET_INFO_TRANSFER,
				    net_buf_take_plain(&buf), NULL);
}
#endif /* CONFIG_BT_PER_ADV_SYNC_TRANSFER_SENDER */
#endif /* CONFIG_BT_PER_ADV */

#if defined(CONFIG_BT_EXT_ADV)
#if defined(CONFIG_BT_BROADCASTER)
static void adv_set_terminated(struct bt_le_ext_adv *adv,
			       const struct bt_hci_evt_le_adv_set_terminated *evt)
{
	uint16_t conn_handle = sys_le16_to_cpu(evt->conn_handle);
#if defined(CONFIG_BT_CONN) && (CONFIG_BT_EXT_ADV_MAX_ADV_SET > 1)
	bool was_adv_enabled;
#endif

	bt_le_lim_adv_cancel_timeout(adv);

#if defined(CONFIG_BT_CONN) && (CONFIG_BT_EXT_ADV_MAX_ADV_SET > 1)
	was_adv_enabled = atomic_test_bit(adv->flags, BT_ADV_ENABLED);
#endif

	atomic_clear_bit(adv->flags, BT_ADV_ENABLED);
	/* A set whose pause failed advertises until it ends here: nothing is left to resume */
	atomic_clear_bit(adv->flags, BT_ADV_PAUSED_FOR_RPA_UPDATE);

#if defined(CONFIG_BT_CONN) && (CONFIG_BT_EXT_ADV_MAX_ADV_SET > 1)
	bt_dev.adv_conn_id = adv->id;
	for (int i = 0; i < ARRAY_SIZE(bt_dev.cached_conn_complete); i++) {
		if (bt_dev.cached_conn_complete[i].valid &&
		    bt_dev.cached_conn_complete[i].evt.handle == evt->conn_handle) {
			if (was_adv_enabled) {
				/* Process the cached connection complete event with the
				 * advertising set context.
				 *
				 * If the advertiser has been stopped before the connection
				 * complete event has been raised to the application, we
				 * discard the event.
				 */
				bt_hci_le_enh_conn_complete(&bt_dev.cached_conn_complete[i].evt,
							    adv);
			}
			bt_dev.cached_conn_complete[i].valid = false;
		}
	}
#endif

	if (evt->status && IS_ENABLED(CONFIG_BT_PERIPHERAL) &&
	    atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		/* This will call connected callback for high duty cycle
		 * directed advertiser timeout.
		 */
		le_adv_stop_free_conn(adv, evt->status);
	}

	if (IS_ENABLED(CONFIG_BT_CONN) && !evt->status) {
		struct bt_conn *conn = bt_conn_lookup_handle(conn_handle, BT_CONN_TYPE_LE);

		if (conn) {
			if (IS_ENABLED(CONFIG_BT_PRIVACY) &&
			    !atomic_test_bit(adv->flags, BT_ADV_USE_IDENTITY)) {
				/* Set Responder address unless already set */
				conn->le.resp_addr.type = BT_ADDR_LE_RANDOM;
				if (bt_addr_eq(&conn->le.resp_addr.a, BT_ADDR_ANY)) {
					bt_addr_copy(&conn->le.resp_addr.a,
						     &adv->adv_addr.a);
				}
			} else if (adv->options & BT_LE_ADV_OPT_USE_NRPA) {
				bt_addr_le_copy(&conn->le.resp_addr,
						&adv->adv_addr);
			} else {
				bt_addr_le_copy(&conn->le.resp_addr,
					&bt_dev.id_addr[conn->id]);
			}

			if (adv->cb && adv->cb->connected) {
				struct bt_le_ext_adv_connected_info info = {
					.conn = conn,
				};

				adv->cb->connected(adv, &info);
			}

			bt_conn_unref(conn);
		}
	}

	if (atomic_test_and_clear_bit(adv->flags, BT_ADV_LIMITED)) {
		bt_id_adv_limited_stopped(adv);

#if defined(CONFIG_BT_SMP)
		bt_id_pending_keys_update();
#endif

		/* Status success means a connection, not the limit, ended advertising */
		if (evt->status != BT_HCI_ERR_SUCCESS && adv->cb != NULL && adv->cb->sent != NULL) {
			struct bt_le_ext_adv_sent_info info = {
				.num_sent = evt->num_completed_ext_adv_evts,
			};

			adv->cb->sent(adv, &info);
		}
	}

	if (adv == bt_dev.adv) {
		bt_le_adv_delete_legacy();
	}
}

void bt_hci_le_adv_set_terminated(struct net_buf *buf)
{
	struct bt_hci_evt_le_adv_set_terminated *evt;
	struct bt_le_ext_adv *adv;

	evt = (void *)buf->data;
	adv = bt_hci_adv_lookup_handle(evt->adv_handle);

	LOG_DBG("status 0x%02x %s adv_handle %u conn_handle 0x%02x num %u", evt->status,
		bt_hci_err_to_str(evt->status), evt->adv_handle, sys_le16_to_cpu(evt->conn_handle),
		evt->num_completed_ext_adv_evts);

	if (adv == NULL) {
		LOG_ERR("No valid adv for handle %u", evt->adv_handle);
		return;
	}

	if (bt_drv_quirk_no_adv_term_on_dir_timeout() && evt->status == BT_HCI_ERR_ADV_TIMEOUT &&
	    adv_is_high_duty_dir(adv)) {
		/* The connection complete event ends the set too, so the quirk must not be set */
		LOG_WRN("Set terminated despite the no-adv-term-on-dir-timeout quirk");
	}

	adv_set_terminated(adv, evt);
}

void bt_le_adv_high_duty_timeout(void)
{
	struct bt_hci_evt_le_adv_set_terminated evt = {
		.status = BT_HCI_ERR_ADV_TIMEOUT,
		/* No connection was created, so no valid handle */
		.conn_handle = sys_cpu_to_le16(UINT16_MAX),
	};
	struct bt_le_ext_adv *adv;

	adv = adv_high_duty_dir_lookup();
	if (adv == NULL) {
		LOG_DBG("No high duty cycle directed advertising set");
		return;
	}

	LOG_DBG("adv_handle %u", adv->handle);

	evt.adv_handle = adv->handle;

	adv_set_terminated(adv, &evt);
}

void bt_hci_le_scan_req_received(struct net_buf *buf)
{
	struct bt_hci_evt_le_scan_req_received *evt;
	struct bt_le_ext_adv *adv;

	evt = (void *)buf->data;
	adv = bt_hci_adv_lookup_handle(evt->handle);

	LOG_DBG("handle %u peer %s%s", evt->handle, bt_addr_le_str(&evt->addr),
		bt_addr_le_is_resolved(&evt->addr) ? " (resolved)" : "");

	if (!adv) {
		LOG_ERR("No valid adv");
		return;
	}

	if (adv->cb && adv->cb->scanned) {
		struct bt_le_ext_adv_scanned_info info;
		bt_addr_le_t id_addr;

		if (bt_addr_le_is_resolved(&evt->addr)) {
			bt_addr_le_copy_resolved(&id_addr, &evt->addr);
		} else {
			bt_addr_le_copy(&id_addr,
					bt_lookup_id_addr(adv->id, &evt->addr));
		}

		info.addr = &id_addr;
		adv->cb->scanned(adv, &info);
	}
}
#endif /* defined(CONFIG_BT_BROADCASTER) */
#endif /* defined(CONFIG_BT_EXT_ADV) */

#if defined(CONFIG_BT_ASYNC_API)
/* Whether bt_le_adv_stop() gives the scanner a new address, if that runs. With extended
 * advertising, they have none in common.
 */
#define ADV_STOP_SETS_ADDR                                                                         \
	(IS_ENABLED(CONFIG_BT_OBSERVER) && !IS_ENABLED(CONFIG_BT_PRIVACY) &&                       \
	 !IS_ENABLED(CONFIG_BT_SCAN_WITH_IDENTITY))

/* The synchronous functions, next to operations */
int bt_le_adv_update_data(const struct bt_data *ad, size_t ad_len,
			  const struct bt_data *sd, size_t sd_len)
{
	int err = bt_async_sync_begin(BT_ASYNC_ADVERTISER, false);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_adv_update_data)(
					  ad, ad_len, sd, sd_len));
}

int bt_le_adv_start(const struct bt_le_adv_param *param,
		    const struct bt_data *ad, size_t ad_len,
		    const struct bt_data *sd, size_t sd_len)
{
	int err = bt_async_sync_begin(BT_ASYNC_ADVERTISER, true);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_adv_start)(
					  param, ad, ad_len, sd, sd_len));
}

int bt_le_adv_stop(void)
{
	int err = bt_async_sync_begin(BT_ASYNC_ADVERTISER, ADV_STOP_SETS_ADDR);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_adv_stop)());
}

#if defined(CONFIG_BT_EXT_ADV)
int bt_le_ext_adv_create(const struct bt_le_adv_param *param, const struct bt_le_ext_adv_cb *cb,
			 struct bt_le_ext_adv **out_adv)
{
	/* Never refused, but no operation gets the same set meanwhile */
	(void)bt_async_sync_begin(NULL, false);

	return bt_async_sync_end(BT_ASYNC_INNER(bt_le_ext_adv_create)(param, cb, out_adv));
}

int bt_le_ext_adv_update_param(struct bt_le_ext_adv *adv,
			       const struct bt_le_adv_param *param)
{
	int err = bt_async_sync_begin(adv, false);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_ext_adv_update_param)(
					  adv, param));
}

int bt_le_ext_adv_start(struct bt_le_ext_adv *adv,
			const struct bt_le_ext_adv_start_param *param)
{
	int err = bt_async_sync_begin(adv, false);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_ext_adv_start)(
					  adv, param));
}

int bt_le_ext_adv_stop(struct bt_le_ext_adv *adv)
{
	int err = bt_async_sync_begin(adv, false);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_ext_adv_stop)(adv));
}

int bt_le_ext_adv_set_data(struct bt_le_ext_adv *adv,
			   const struct bt_data *ad, size_t ad_len,
			   const struct bt_data *sd, size_t sd_len)
{
	int err = bt_async_sync_begin(adv, false);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_ext_adv_set_data)(
					  adv, ad, ad_len, sd, sd_len));
}

int bt_le_ext_adv_delete(struct bt_le_ext_adv *adv)
{
	int err = bt_async_sync_begin(adv, false);

	return (err != 0) ? err : bt_async_sync_end(BT_ASYNC_INNER(bt_le_ext_adv_delete)(adv));
}
#endif /* CONFIG_BT_EXT_ADV */

/* The arguments of the operations. Each has a struct of its own, made of what it needs. */

struct adv_async_param {
	struct bt_le_adv_param param;
	/* What param.peer points to */
	bt_addr_le_t peer;
};

/* Advertising data and scan response data */
struct adv_async_data {
	const struct bt_data *ad;
	const struct bt_data *sd;
	uint8_t ad_len;
	uint8_t sd_len;
};

static void adv_async_param_set(struct adv_async_param *args, const struct bt_le_adv_param *param)
{
	args->param = *param;
	if (param->peer != NULL) {
		bt_addr_le_copy(&args->peer, param->peer);
	}
}

/* The parameters in the arguments of an operation, which stay where they are from its start */
static const struct bt_le_adv_param *adv_async_param_get(struct adv_async_param *args)
{
	if (args->param.peer != NULL) {
		args->param.peer = &args->peer;
	}

	return &args->param;
}

static bool adv_async_data_set(struct adv_async_data *args, const struct bt_data *ad, size_t ad_len,
			       const struct bt_data *sd, size_t sd_len)
{
	if (ad_len > UINT8_MAX || sd_len > UINT8_MAX) {
		return false;
	}

	args->ad = ad;
	args->ad_len = (uint8_t)ad_len;
	args->sd = sd;
	args->sd_len = (uint8_t)sd_len;

	return true;
}

/* The operation is about this advertiser. What else it is to send is planned after this. */
static void adv_plan(struct bt_le_ext_adv *adv, uint32_t steps)
{
	bt_dev.gap_async.adv = adv;
	bt_dev.gap_async.fragment = 0U;
	bt_dev.gap_async.addr_err = 0;
	bt_dev.gap_async.steps = steps;
}

/* The step for the parameters. The controller gets one of the two commands for a set. */
static uint32_t adv_param_step(void)
{
	return (ext_adv_param_opcode() == BT_HCI_OP_LE_SET_EXT_ADV_PARAM_V2)
		       ? BT_GAP_ASYNC_ADV_PARAM_V2
		       : BT_GAP_ASYNC_ADV_PARAM;
}

static void adv_async_conn_free(const struct bt_le_ext_adv *adv)
{
	if (IS_ENABLED(CONFIG_BT_PERIPHERAL) && atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		le_adv_stop_free_conn(adv, 0U);
	}
}

/* The connection that a connectable advertiser can lead to. It stays until adv_async_conn_free(),
 * or until the connection is up.
 */
static int adv_async_conn_add(const struct bt_le_ext_adv *adv)
{
	struct bt_conn *conn;
	int err;

	if (!IS_ENABLED(CONFIG_BT_PERIPHERAL) || !atomic_test_bit(adv->flags, BT_ADV_CONNECTABLE)) {
		return 0;
	}

	err = le_adv_start_add_conn(adv, &conn);
	if (err == 0) {
		bt_conn_unref(conn);
	}

	return err;
}

/* Whether legacy advertising can have the data: all of it, or with the name shortened */
static int adv_data_check(const struct bt_ad *ad)
{
	uint8_t data[BT_GAP_ADV_MAX_ADV_DATA_LEN];
	uint8_t len;

	return set_data_add_complete(data, sizeof(data), ad, 1U, &len);
}

/* Legacy advertising has its data in one command. The controller has that now, whatever becomes of
 * the scan response data.
 */
static int adv_data_rsp(struct bt_hci_cmd_op *cmd, struct net_buf *buf)
{
	ARGS_UNUSED(cmd, buf);

	bt_dev.gap_async.steps |= BT_GAP_ASYNC_ADV_DATA_SET;

	return 0;
}

static int adv_enable_rsp(struct bt_hci_cmd_op *cmd, struct net_buf *buf)
{
	ARGS_UNUSED(cmd, buf);

	atomic_set_bit_to(bt_dev.gap_async.adv->flags, BT_ADV_ENABLED,
			  (bt_dev.gap_async.steps & BT_GAP_ASYNC_ADV_START) != 0U);

	return 0;
}

/* The data that the step which is encoded has */
static struct bt_ad adv_step_data(void)
{
	const struct adv_async_data *args = bt_dev.gap_async.adv_data;
	const bool is_scan_rsp = bt_dev.gap_async.step == BT_GAP_ASYNC_SCAN_RSP;

	return (struct bt_ad){
		.data = is_scan_rsp ? args->sd : args->ad,
		.len = is_scan_rsp ? args->sd_len : args->ad_len,
	};
}

static inline bool ext_adv_cmds_used(void)
{
	return IS_ENABLED(CONFIG_BT_EXT_ADV) && BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features);
}

#if !defined(CONFIG_BT_EXT_ADV) || defined(CONFIG_BT_EXT_ADV_LEGACY_SUPPORT)
/* The encoders of the steps with the legacy commands */
static int adv_param_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	ARG_UNUSED(cmd);
	adv_param_add(buf, bt_dev.gap_async.adv_param,
		      (bt_dev.gap_async.steps & BT_GAP_ASYNC_SCAN_RSP) != 0U,
		      bt_dev.gap_async.own_addr_type);

	return 0;
}

static int adv_data_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	const struct bt_ad ad = adv_step_data();

	ARG_UNUSED(cmd);

	return adv_data_add(buf, &ad, 1U);
}

static int adv_enable_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	ARG_UNUSED(cmd);
	(void)net_buf_add_u8(buf, (bt_dev.gap_async.steps & BT_GAP_ASYNC_ADV_START) != 0U
					  ? BT_HCI_LE_ADV_ENABLE
					  : BT_HCI_LE_ADV_DISABLE);

	return 0;
}

#if defined(CONFIG_BT_OBSERVER)
#define ADV_SCAN_STOP_STEP                                                                         \
	{                                                                                          \
		.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,                                            \
		.plan = BT_GAP_ASYNC_SCAN_STOP,                                                    \
		.encode = bt_le_scan_async_enable_encode,                                          \
		.state = &bt_le_scan_async_stopped,                                                \
	},
#define ADV_SCAN_START_STEP                                                                        \
	{                                                                                          \
		.opcode = BT_HCI_OP_LE_SET_SCAN_ENABLE,                                            \
		.plan = BT_GAP_ASYNC_SCAN_START,                                                   \
		.encode = bt_le_scan_async_enable_encode,                                          \
		.state = &bt_le_scan_async_started,                                                \
		.rsp = bt_le_scan_async_start_rsp,                                                 \
	},
#else
#define ADV_SCAN_STOP_STEP
#define ADV_SCAN_START_STEP
#endif /* CONFIG_BT_OBSERVER */

/* In the order of the synchronous functions: the scanner gets the new address too if it runs. The
 * enable command comes last, before the events of the advertiser.
 */
static const struct bt_hci_cmd_step adv_steps[] = {
	ADV_SCAN_STOP_STEP
	BT_ID_ASYNC_ADDR_STEPS
	ADV_SCAN_START_STEP
	{
		.opcode = BT_HCI_OP_LE_SET_ADV_PARAM,
		.plan = BT_GAP_ASYNC_ADV_PARAM,
		.encode = adv_param_encode,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_ADV_DATA,
		.plan = BT_GAP_ASYNC_ADV_DATA,
		.encode = adv_data_encode,
		.rsp = adv_data_rsp,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_SCAN_RSP_DATA,
		.plan = BT_GAP_ASYNC_SCAN_RSP,
		.encode = adv_data_encode,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_ADV_ENABLE,
		.plan = BT_GAP_ASYNC_ADV_START,
		.encode = adv_enable_encode,
		.rsp = adv_enable_rsp,
	},
};

static const struct bt_hci_cmd_seq adv_seq = BT_GAP_ASYNC_SEQ_INIT(adv_steps);

/* The scanner gets a new address when the advertiser does not have that any more */
static const struct bt_hci_cmd_step adv_stop_steps[] = {
	{
		.opcode = BT_HCI_OP_LE_SET_ADV_ENABLE,
		.plan = BT_GAP_ASYNC_ADV_STOP,
		.encode = adv_enable_encode,
		.rsp = adv_enable_rsp,
	},
	ADV_SCAN_STOP_STEP
	BT_ID_ASYNC_ADDR_STEPS
	ADV_SCAN_START_STEP
};

static const struct bt_hci_cmd_seq adv_stop_seq = BT_GAP_ASYNC_SEQ_INIT(adv_stop_steps);
#endif /* !CONFIG_BT_EXT_ADV || CONFIG_BT_EXT_ADV_LEGACY_SUPPORT */

#if defined(CONFIG_BT_EXT_ADV)
/* The encoders of ext_adv_steps */
static int ext_adv_param_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	ARG_UNUSED(cmd);
	ext_adv_param_add(buf, bt_dev.gap_async.adv, bt_dev.gap_async.adv_param,
			  (bt_dev.gap_async.steps & BT_GAP_ASYNC_SCAN_RSP) != 0U,
			  bt_dev.gap_async.own_addr_type);

	return 0;
}

static int ext_adv_param_rsp(struct bt_hci_cmd_op *cmd, struct net_buf *buf)
{
	const struct bt_hci_rp_le_set_ext_adv_param *rp = (const void *)buf->data;
	struct bt_le_ext_adv *adv = bt_dev.gap_async.adv;

	ARG_UNUSED(cmd);

	adv->tx_power = rp->tx_power;
	atomic_set_bit(adv->flags, BT_ADV_PARAMS_SET);

	return 0;
}

/* Called again until all of the data has been sent */
static int ext_adv_data_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	const struct bt_le_ext_adv *adv = bt_dev.gap_async.adv;
	const struct bt_ad ad = adv_step_data();
	struct ad_stream stream;
	size_t len;
	int err;

	ARG_UNUSED(cmd);

	err = ext_adv_data_check(adv, &ad, 1U, &len);
	if (err != 0) {
		return err;
	}

	if (len <= BT_HCI_LE_EXT_ADV_FRAG_MAX_LEN) {
		bt_dev.gap_async.steps &= ~bt_dev.gap_async.step;
		return ext_adv_data_add(buf, adv, len, &ad, 1U);
	}

	err = ad_stream_new(&stream, &ad, 1U);
	if (err != 0) {
		return err;
	}

	/* The commands before this one have had what comes first */
	for (uint8_t i = 0U; i < bt_dev.gap_async.fragment; i++) {
		ext_adv_fragment_add(buf, adv, &stream, false);
		(void)net_buf_remove_mem(buf, buf->len);
	}

	ext_adv_fragment_add(buf, adv, &stream, bt_dev.gap_async.fragment == 0U);
	bt_dev.gap_async.fragment++;
	if (ad_stream_is_empty(&stream)) {
		bt_dev.gap_async.steps &= ~bt_dev.gap_async.step;
		bt_dev.gap_async.fragment = 0U;
	}

	return 0;
}

static int ext_adv_remove_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	ARG_UNUSED(cmd);
	(void)net_buf_add_u8(buf, bt_dev.gap_async.adv->handle);

	return 0;
}

static int ext_adv_enable_encode(struct net_buf *buf, struct bt_hci_cmd_op *cmd)
{
	const bool enable = (bt_dev.gap_async.steps & BT_GAP_ASYNC_ADV_START) != 0U;

	ARG_UNUSED(cmd);
	ext_adv_enable_add(buf, bt_dev.gap_async.adv, enable,
			   enable ? &bt_dev.gap_async.adv_start : NULL);

	return 0;
}

/* In the order of the synchronous functions. What enables a set is the last one, so that the
 * operation completes with the response to it, before the events of the set.
 */
static const struct bt_hci_cmd_step ext_adv_steps[] = {
	/* For the advertiser that is not a set of the application, with privacy */
	BT_ID_ASYNC_ADDR_STEPS
	{
		.opcode = BT_HCI_OP_LE_SET_ADV_SET_RANDOM_ADDR,
		.plan = BT_GAP_ASYNC_SET_ADDR,
		.encode = bt_id_async_set_addr_encode,
		.rsp = bt_id_async_set_addr_rsp,
	},
	/* The controller gets one of the two commands for the parameters */
	{
		.opcode = BT_HCI_OP_LE_SET_EXT_ADV_PARAM,
		.plan = BT_GAP_ASYNC_ADV_PARAM,
		.encode = ext_adv_param_encode,
		.rsp = ext_adv_param_rsp,
		.rp_len = sizeof(struct bt_hci_rp_le_set_ext_adv_param),
	},
	{
		.opcode = BT_HCI_OP_LE_SET_EXT_ADV_PARAM_V2,
		.plan = BT_GAP_ASYNC_ADV_PARAM_V2,
		.encode = ext_adv_param_encode,
		.rsp = ext_adv_param_rsp,
		.rp_len = sizeof(struct bt_hci_rp_le_set_ext_adv_param),
	},
	{
		.opcode = BT_HCI_OP_LE_SET_ADV_SET_RANDOM_ADDR,
		.plan = BT_GAP_ASYNC_NEW_SET_ADDR,
		.encode = bt_id_async_set_addr_encode,
		.rsp = bt_id_async_set_addr_rsp,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_EXT_ADV_DATA,
		.plan = BT_GAP_ASYNC_ADV_DATA,
		.encode = ext_adv_data_encode,
		.rsp = adv_data_rsp,
		.flags = BT_HCI_CMD_STEP_REPEAT,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_EXT_SCAN_RSP_DATA,
		.plan = BT_GAP_ASYNC_SCAN_RSP,
		.encode = ext_adv_data_encode,
		.flags = BT_HCI_CMD_STEP_REPEAT,
	},
	{
		.opcode = BT_HCI_OP_LE_REMOVE_ADV_SET,
		.plan = BT_GAP_ASYNC_SET_REMOVE,
		.encode = ext_adv_remove_encode,
	},
	{
		.opcode = BT_HCI_OP_LE_SET_EXT_ADV_ENABLE,
		.plan = BT_GAP_ASYNC_ADV_START | BT_GAP_ASYNC_ADV_STOP,
		.encode = ext_adv_enable_encode,
		.rsp = adv_enable_rsp,
	},
};

static const struct bt_hci_cmd_seq ext_adv_seq = BT_GAP_ASYNC_SEQ_INIT(ext_adv_steps);
#endif /* CONFIG_BT_EXT_ADV */

/* Sends what is planned for the advertiser that is not a set of the application */
static int adv_async_send(struct bt_async_op *op, bt_gap_async_next_t next)
{
	const struct bt_hci_cmd_seq *seq = NULL;

#if defined(CONFIG_BT_EXT_ADV)
	seq = &ext_adv_seq;
#endif /* CONFIG_BT_EXT_ADV */

#if !defined(CONFIG_BT_EXT_ADV) || defined(CONFIG_BT_EXT_ADV_LEGACY_SUPPORT)
	if (!ext_adv_cmds_used()) {
		seq = (bt_dev.gap_async.steps & BT_GAP_ASYNC_ADV_STOP) != 0U ? &adv_stop_seq
									     : &adv_seq;
	}
#endif /* !CONFIG_BT_EXT_ADV || CONFIG_BT_EXT_ADV_LEGACY_SUPPORT */

	return bt_gap_async_send(op, seq, next);
}

/* Plans the steps for the data, as le_adv_update() does with legacy PDUs */
static int adv_async_data_plan(const struct adv_async_data *args, bool scannable)
{
	const struct bt_ad ad = {
		.data = args->ad,
		.len = args->ad_len,
	};
	const struct bt_ad sd = {
		.data = args->sd,
		.len = args->sd_len,
	};
	int err;

	bt_dev.gap_async.steps |= BT_GAP_ASYNC_ADV_DATA;
	err = adv_data_check(&ad);
	if (err == 0 && scannable) {
		bt_dev.gap_async.steps |= BT_GAP_ASYNC_SCAN_RSP;
		err = adv_data_check(&sd);
	}

	return err;
}

/* The scanner may have been stopped for an address that then was refused, as another role has it.
 * It runs again after the operation.
 */
static void adv_async_scan_restore(void)
{
	if (IS_ENABLED(CONFIG_BT_OBSERVER)) {
		(void)bt_le_scan_user_remove(BT_LE_SCAN_USER_NONE);
	}
}

static int adv_start_next(struct bt_async_op *op, int err)
{
	struct bt_le_ext_adv *adv = bt_dev.gap_async.adv;

	ARG_UNUSED(op);

	if (err == -EHOSTDOWN) {
		return err;
	}

	if (bt_dev.gap_async.addr_err != 0) {
		err = bt_dev.gap_async.addr_err;
	}

	if (err != 0) {
		LOG_DBG("Advertising is not started (%d)", err);
		adv_async_conn_free(adv);
		bt_le_adv_delete_legacy();
		adv_async_scan_restore();

		return err;
	}

	bt_id_save_adv_addr(adv, bt_dev.gap_async.own_addr_type);
	if (bt_dev.gap_async.adv_param->peer == NULL) {
		atomic_set_bit(adv->flags, BT_ADV_DATA_SET);
	}

	/* Advertising that ended can have left its timeout scheduled */
	bt_le_lim_adv_cancel_timeout(adv);
#if defined(CONFIG_BT_LIM_ADV)
	lim_adv_timeout_update(adv, bt_dev.gap_async.adv_data->ad,
			       bt_dev.gap_async.adv_data->ad_len);
#endif /* CONFIG_BT_LIM_ADV */

	return 0;
}

/* What bt_le_adv_start() changes before it sends the first command, and what it is to send */
static int adv_start_plan(struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param,
			  const struct adv_async_data *data)
{
	/* Directed advertising has none */
	const bool has_scan_data = data->sd != NULL && param->peer == NULL;
	int err;

	err = adv_start_check(adv, param);
	if (err == 0 && ext_adv_cmds_used() && !valid_adv_tx_power(param)) {
		err = -EINVAL;
	}

	if (err != 0) {
		return err;
	}

	adv->id = param->id;
	adv_target_addr_set(adv, param);
	adv_plan(adv, BT_GAP_ASYNC_CAN_CANCEL | adv_param_step() | BT_GAP_ASYNC_ADV_START);
	bt_dev.gap_async.adv_param = param;
	bt_dev.gap_async.adv_data = data;

	if (!ext_adv_cmds_used()) {
		/* The advertiser gets a new address */
		atomic_clear_bit(bt_dev.flags, BT_DEV_RPA_VALID);
	}

	err = bt_id_async_adv_own_addr(adv, param->options, param->peer != NULL);
	if (err != 0) {
		return err;
	}

	/* For what is planned below. The advertiser is not used before it is enabled. */
	if (ext_adv_cmds_used()) {
		ext_adv_param_applied(adv, param, has_scan_data, bt_dev.gap_async.own_addr_type);
	} else {
		adv_param_applied(adv, param, has_scan_data);
	}

#if defined(CONFIG_BT_EXT_ADV)
	bt_dev.gap_async.adv_start = (struct bt_le_ext_adv_start_param){ 0 };
	if (param->peer != NULL && (param->options & BT_LE_ADV_OPT_DIR_MODE_LOW_DUTY) == 0U) {
		bt_dev.gap_async.adv_start.timeout = BT_GAP_ADV_HIGH_DUTY_CYCLE_MAX_TIMEOUT;
		atomic_set_bit(adv->flags, BT_ADV_LIMITED);
	}
#endif /* CONFIG_BT_EXT_ADV */

	if (param->peer == NULL) {
		err = adv_async_data_plan(data, atomic_test_bit(adv->flags, BT_ADV_SCANNABLE));
		if (err != 0) {
			return err;
		}
	}

	return adv_async_conn_add(adv);
}

struct adv_start_args {
	struct adv_async_param param;
	struct adv_async_data data;
};

BT_ASYNC_ARGS_CHECK(struct adv_start_args);

static int adv_start_async(struct bt_async_op *op)
{
	struct adv_start_args *args = BT_ASYNC_ARGS(op, struct adv_start_args);
	const struct bt_le_adv_param *param = adv_async_param_get(&args->param);
	int err;

	/* As in bt_le_adv_start() */
	if (!IS_ENABLED(CONFIG_BT_LIM_ADV) && param->peer == NULL &&
	    ad_is_limited(args->data.ad, args->data.ad_len)) {
		return -ENOTSUP;
	}

	if (IS_ENABLED(CONFIG_BT_SMP)) {
		/* Before anything is sent, as it is put off after that */
		bt_id_pending_keys_update();
	}

	err = adv_create_legacy();
	if (err != 0) {
		return err;
	}

	err = adv_start_plan(bt_le_adv_lookup_legacy(), param, &args->data);
	if (err != 0) {
		bt_le_adv_delete_legacy();
		return err;
	}

	return adv_async_send(op, adv_start_next);
}

/* There is one legacy advertiser, which does not have to be there yet */
static const void *adv_async_object(const struct bt_async_op *op)
{
	ARG_UNUSED(op);

	return BT_ASYNC_ADVERTISER;
}

int bt_priv_le_adv_start_async(const struct bt_le_adv_param *param, const struct bt_data *ad,
			       size_t ad_len, const struct bt_data *sd, size_t sd_len,
			       struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = adv_start_async,
		.abort = bt_gap_async_abort,
		.object = adv_async_object,
		.sets_addr = true,
	};
	struct adv_start_args args = { 0 };

	if (param == NULL || !adv_async_data_set(&args.data, ad, ad_len, sd, sd_len)) {
		return -EINVAL;
	}

	adv_async_param_set(&args.param, param);

	return bt_async_submit(op, &proc, &args, sizeof(args));
}

static int adv_update_data_next(struct bt_async_op *op, int err)
{
	ARG_UNUSED(op);

#if defined(CONFIG_BT_LIM_ADV)
	/* Also if the scan response data then was refused */
	if (err != -EHOSTDOWN && (bt_dev.gap_async.steps & BT_GAP_ASYNC_ADV_DATA_SET) != 0U) {
		lim_adv_timeout_update(bt_dev.gap_async.adv, bt_dev.gap_async.adv_data->ad,
				       bt_dev.gap_async.adv_data->ad_len);
	}
#endif /* CONFIG_BT_LIM_ADV */

	return err;
}

static int adv_update_data_async(struct bt_async_op *op)
{
	const struct adv_async_data *args = BT_ASYNC_ARGS(op, const struct adv_async_data);
	struct bt_le_ext_adv *adv = bt_le_adv_lookup_legacy();
	int err;

	if (adv == NULL) {
		return -EINVAL;
	}

	if (!atomic_test_bit(adv->flags, BT_ADV_ENABLED)) {
		return -EAGAIN;
	}

	/* As in bt_le_adv_update_data() */
	if (!IS_ENABLED(CONFIG_BT_LIM_ADV) && !adv_is_directed(adv) &&
	    ad_is_limited(args->ad, args->ad_len)) {
		return -ENOTSUP;
	}

	adv_plan(adv, 0U);
	bt_dev.gap_async.adv_data = args;
	err = adv_async_data_plan(args, atomic_test_bit(adv->flags, BT_ADV_SCANNABLE));

	return (err != 0) ? err : adv_async_send(op, adv_update_data_next);
}

int bt_priv_le_adv_update_data_async(const struct bt_data *ad, size_t ad_len,
				     const struct bt_data *sd, size_t sd_len,
				     struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = adv_update_data_async,
		.abort = bt_gap_async_abort,
		.object = adv_async_object,
	};
	struct adv_async_data args = { 0 };

	if (!adv_async_data_set(&args, ad, ad_len, sd, sd_len)) {
		return -EINVAL;
	}

	return bt_async_submit(op, &proc, &args, sizeof(args));
}

static int adv_stop_next(struct bt_async_op *op, int err)
{
	if (err == -EHOSTDOWN) {
		return err;
	}

	if (!atomic_test_bit(bt_dev.gap_async.adv->flags, BT_ADV_ENABLED)) {
		/* What can have failed is to give the scanner a new address */
		bt_le_adv_delete_legacy();
		adv_async_scan_restore();

		return 0;
	}

	return err;
}

static int adv_stop_async(struct bt_async_op *op)
{
	struct bt_le_ext_adv *adv = bt_le_adv_lookup_legacy();

	if (adv == NULL) {
		return 0;
	}

	bt_le_lim_adv_cancel_timeout(adv);
	adv_plan(adv, BT_GAP_ASYNC_ADV_STOP);
	if (!adv_begin_stop(adv)) {
		/* What it was ended by, such as a connection, may still have to be handled */
		return bt_gap_async_wait(op, adv_stop_next);
	}

	adv_async_conn_free(adv);
	if (!ext_adv_cmds_used()) {
		bt_id_async_adv_stopped();
	}

	return adv_async_send(op, adv_stop_next);
}

int bt_priv_le_adv_stop_async(struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = adv_stop_async,
		.abort = bt_gap_async_abort,
		.object = adv_async_object,
		.sets_addr = ADV_STOP_SETS_ADDR,
	};

	return bt_async_submit(op, &proc, NULL, 0U);
}

#if defined(CONFIG_BT_EXT_ADV)
/* As le_ext_adv_param_set() */
static int ext_adv_param_plan(struct bt_le_ext_adv *adv, const struct bt_le_adv_param *param)
{
	int err;

	if (!valid_adv_tx_power(param)) {
		return -EINVAL;
	}

	adv_plan(adv, adv_param_step());
	bt_dev.gap_async.adv_param = param;
	err = bt_id_async_adv_own_addr(adv, param->options, param->peer != NULL);
	if (err != 0) {
		return err;
	}

	adv_target_addr_set(adv, param);

	return 0;
}

/* The result of the commands for a set: only bt_disable() can have cleared the set meanwhile */
static int ext_adv_result(int err)
{
	return atomic_test_bit(bt_dev.gap_async.adv->flags, BT_ADV_CREATED) ? err : -EHOSTDOWN;
}

static int ext_adv_param_next(struct bt_async_op *op, int err)
{
	ARG_UNUSED(op);

	err = ext_adv_result(err);
	if (err == 0) {
		ext_adv_param_applied(bt_dev.gap_async.adv, bt_dev.gap_async.adv_param, false,
				      bt_dev.gap_async.own_addr_type);
	}

	return err;
}

struct ext_adv_create_args {
	struct adv_async_param param;
	const struct bt_le_ext_adv_cb *cb;
	/* Where the application wants the set */
	struct bt_le_ext_adv **adv;
};

BT_ASYNC_ARGS_CHECK(struct ext_adv_create_args);

static int ext_adv_create_next(struct bt_async_op *op, int err)
{
	struct bt_le_ext_adv *adv = bt_dev.gap_async.adv;

	err = ext_adv_param_next(op, err);
	if (err != 0) {
		adv_delete(adv);
		return err;
	}

	*BT_ASYNC_ARGS(op, const struct ext_adv_create_args)->adv = adv;

	return 0;
}

/* The set is that of the operation alone until it has completed */
static const void *ext_adv_create_object(const struct bt_async_op *op)
{
	ARG_UNUSED(op);

	return NULL;
}

static int ext_adv_create_async(struct bt_async_op *op)
{
	struct ext_adv_create_args *args = BT_ASYNC_ARGS(op, struct ext_adv_create_args);
	const struct bt_le_adv_param *param = adv_async_param_get(&args->param);
	struct bt_le_ext_adv *adv;
	int err;

	err = ext_adv_new(param, args->cb, &adv);
	if (err != 0) {
		return err;
	}

	err = ext_adv_param_plan(adv, param);
	if (err != 0) {
		adv_delete(adv);
		return err;
	}

	return bt_gap_async_send(op, &ext_adv_seq, ext_adv_create_next);
}

int bt_priv_le_ext_adv_create_async(const struct bt_le_adv_param *param,
				    const struct bt_le_ext_adv_cb *cb, struct bt_le_ext_adv **adv,
				    struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = ext_adv_create_async,
		.abort = bt_gap_async_abort,
		.object = ext_adv_create_object,
	};
	struct ext_adv_create_args args = {
		.cb = cb,
		.adv = adv,
	};

	if (param == NULL || adv == NULL) {
		return -EINVAL;
	}

	adv_async_param_set(&args.param, param);

	return bt_async_submit(op, &proc, &args, sizeof(args));
}

/* The set comes first in the arguments of every operation that is about one */
static struct bt_le_ext_adv *ext_adv_async_get(const struct bt_async_op *op)
{
	return *BT_ASYNC_ARGS(op, struct bt_le_ext_adv *const);
}

static const void *ext_adv_async_object(const struct bt_async_op *op)
{
	return ext_adv_async_get(op);
}

static int ext_adv_submit(const struct bt_le_ext_adv *adv, struct bt_async_op *op,
			  const struct bt_async_proc *proc, const void *args, size_t args_len)
{
	if (adv == NULL) {
		LOG_DBG("adv is NULL");
		return -EINVAL;
	}

	return bt_async_submit(op, proc, args, args_len);
}

/* An operation before this one may have deleted the set */
static bool ext_adv_is_gone(const struct bt_le_ext_adv *adv)
{
	return !atomic_test_bit(adv->flags, BT_ADV_CREATED);
}

struct ext_adv_param_args {
	struct bt_le_ext_adv *adv;
	struct adv_async_param param;
};

BT_ASYNC_ARGS_CHECK(struct ext_adv_param_args);
BUILD_ASSERT(offsetof(struct ext_adv_param_args, adv) == 0U);

static int ext_adv_update_param_async(struct bt_async_op *op)
{
	struct ext_adv_param_args *args = BT_ASYNC_ARGS(op, struct ext_adv_param_args);
	const struct bt_le_adv_param *param = adv_async_param_get(&args->param);
	struct bt_le_ext_adv *adv = args->adv;
	int err;

	if (ext_adv_is_gone(adv)) {
		return -EINVAL;
	}

	err = ext_adv_update_param_check(adv, param);
	if (err != 0) {
		return err;
	}

	if (param->id != adv->id) {
		atomic_clear_bit(adv->flags, BT_ADV_RPA_VALID);
	}

	err = ext_adv_param_plan(adv, param);
	if (err != 0) {
		return err;
	}

	return bt_gap_async_send(op, &ext_adv_seq, ext_adv_param_next);
}

int bt_le_ext_adv_update_param_async(struct bt_le_ext_adv *adv,
				     const struct bt_le_adv_param *param, struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = ext_adv_update_param_async,
		.abort = bt_gap_async_abort,
		.object = ext_adv_async_object,
	};
	struct ext_adv_param_args args = {
		.adv = adv,
	};

	if (param == NULL) {
		return -EINVAL;
	}

	adv_async_param_set(&args.param, param);

	return ext_adv_submit(adv, op, &proc, &args, sizeof(args));
}

struct ext_adv_data_args {
	struct bt_le_ext_adv *adv;
	struct adv_async_data data;
};

BT_ASYNC_ARGS_CHECK(struct ext_adv_data_args);
BUILD_ASSERT(offsetof(struct ext_adv_data_args, adv) == 0U);

/* What keeps the set from having the data, or a step for it */
static int ext_adv_data_plan(const struct bt_le_ext_adv *adv, const struct bt_data *data,
			     size_t data_len, uint32_t step)
{
	const struct bt_ad ad = {
		.data = data,
		.len = data_len,
	};
	size_t len;
	int err;

	err = ext_adv_data_check(adv, &ad, 1U, &len);

	if (err == 0 && !atomic_test_bit(adv->flags, BT_ADV_EXT_ADV)) {
		err = adv_data_check(&ad);
	}

	bt_dev.gap_async.steps |= step;

	return err;
}

static int ext_adv_set_data_next(struct bt_async_op *op, int err)
{
	ARG_UNUSED(op);

	err = ext_adv_result(err);
	if (err == 0) {
		atomic_set_bit(bt_dev.gap_async.adv->flags, BT_ADV_DATA_SET);
	}

	return err;
}

static int ext_adv_set_data_async(struct bt_async_op *op)
{
	const struct ext_adv_data_args *args = BT_ASYNC_ARGS(op, const struct ext_adv_data_args);
	const struct adv_async_data *data = &args->data;
	struct bt_le_ext_adv *adv = args->adv;
	bool ext_adv, scannable;
	int err = 0;

	if (ext_adv_is_gone(adv)) {
		return -EINVAL;
	}

	ext_adv = atomic_test_bit(adv->flags, BT_ADV_EXT_ADV);
	scannable = atomic_test_bit(adv->flags, BT_ADV_SCANNABLE);

	if (ext_adv && ((scannable && data->ad_len > 0U) || (!scannable && data->sd_len > 0U))) {
		return -ENOTSUP;
	}

	adv_plan(adv, 0U);
	bt_dev.gap_async.adv_data = data;

	if (!(ext_adv && scannable)) {
		err = ext_adv_data_plan(adv, data->ad, data->ad_len, BT_GAP_ASYNC_ADV_DATA);
	}

	if (err == 0 && scannable) {
		err = ext_adv_data_plan(adv, data->sd, data->sd_len, BT_GAP_ASYNC_SCAN_RSP);
	}

	return (err != 0) ? err : bt_gap_async_send(op, &ext_adv_seq, ext_adv_set_data_next);
}

int bt_le_ext_adv_set_data_async(struct bt_le_ext_adv *adv, const struct bt_data *ad, size_t ad_len,
				 const struct bt_data *sd, size_t sd_len, struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = ext_adv_set_data_async,
		.abort = bt_gap_async_abort,
		.object = ext_adv_async_object,
	};
	struct ext_adv_data_args args = {
		.adv = adv,
	};

	if (!adv_async_data_set(&args.data, ad, ad_len, sd, sd_len)) {
		return -EINVAL;
	}

	return ext_adv_submit(adv, op, &proc, &args, sizeof(args));
}

static int ext_adv_start_next(struct bt_async_op *op, int err)
{
	struct bt_le_ext_adv *adv = bt_dev.gap_async.adv;

	ARG_UNUSED(op);

	err = ext_adv_result(err);
	if (err != 0) {
		LOG_DBG("Set %u is not started (%d)", adv->handle, err);
		atomic_clear_bit(adv->flags, BT_ADV_LIMITED);
		adv_async_conn_free(adv);
	}

	return err;
}

struct ext_adv_start_args {
	struct bt_le_ext_adv *adv;
	struct bt_le_ext_adv_start_param param;
};

BT_ASYNC_ARGS_CHECK(struct ext_adv_start_args);
BUILD_ASSERT(offsetof(struct ext_adv_start_args, adv) == 0U);

static int ext_adv_start_async(struct bt_async_op *op)
{
	const struct ext_adv_start_args *args = BT_ASYNC_ARGS(op, const struct ext_adv_start_args);
	struct bt_le_ext_adv *adv = args->adv;
	int err;

	if (ext_adv_is_gone(adv)) {
		return -EINVAL;
	}

	if (adv_is_started(adv)) {
		return -EALREADY;
	}

	if (IS_ENABLED(CONFIG_BT_SMP)) {
		/* Before anything is sent, as it is put off after that */
		bt_id_pending_keys_update();
	}

	err = adv_async_conn_add(adv);
	if (err != 0) {
		return err;
	}

	/* Before the address, which stays for as long as a limited set runs */
	atomic_set_bit_to(adv->flags, BT_ADV_LIMITED,
			  args->param.timeout > 0U || args->param.num_events > 0U);

	adv_plan(adv, BT_GAP_ASYNC_CAN_CANCEL | BT_GAP_ASYNC_ADV_START);
	bt_dev.gap_async.adv_start = args->param;
	if (ext_adv_start_has_private_addr(adv)) {
		err = bt_id_async_set_private_addr(adv, adv->options);
	}

	/* The next start takes another one */
	atomic_clear_bit(adv->flags, BT_ADV_RANDOM_ADDR_UPDATED);

	if (IS_ENABLED(CONFIG_BT_DECISION_BASED_ADV_FILTERING) && err == 0 &&
	    (bt_le_decision_tag_is_old(adv) ||
	     (bt_le_decision_tag_in_use(adv) &&
	      (bt_dev.gap_async.steps &
	       (BT_GAP_ASYNC_SET_ADDR | BT_GAP_ASYNC_NEW_SET_ADDR)) != 0U))) {
		/* A new address takes a new tag, for which there is no step. It can be new since
		 * bt_le_ext_adv_update_param_async().
		 */
		err = -ENOTSUP;
	}

	return (err != 0) ? ext_adv_start_next(op, err)
			  : bt_gap_async_send(op, &ext_adv_seq, ext_adv_start_next);
}

int bt_le_ext_adv_start_async(struct bt_le_ext_adv *adv,
			      const struct bt_le_ext_adv_start_param *param, struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = ext_adv_start_async,
		.abort = bt_gap_async_abort,
		.object = ext_adv_async_object,
	};
	struct ext_adv_start_args args = {
		.adv = adv,
	};

	if (param != NULL) {
		args.param = *param;
	}

	return ext_adv_submit(adv, op, &proc, &args, sizeof(args));
}

static int ext_adv_stop_async(struct bt_async_op *op)
{
	struct bt_le_ext_adv *adv = ext_adv_async_get(op);
	int err;

	if (ext_adv_is_gone(adv)) {
		return -EINVAL;
	}

	if (!adv_begin_stop(adv)) {
		/* What it was ended by may still have to be handled */
		return bt_gap_async_wait(op, NULL);
	}

	if (atomic_test_and_clear_bit(adv->flags, BT_ADV_LIMITED)) {
		bt_id_adv_limited_stopped(adv);
	}

	adv_async_conn_free(adv);
	adv_plan(adv, BT_GAP_ASYNC_ADV_STOP);
	err = bt_gap_async_send(op, &ext_adv_seq, NULL);

	if (IS_ENABLED(CONFIG_BT_SMP)) {
		/* What a limited set has kept from being done: when it has stopped */
		bt_id_pending_keys_update();
	}

	return err;
}

int bt_le_ext_adv_stop_async(struct bt_le_ext_adv *adv, struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = ext_adv_stop_async,
		.abort = bt_gap_async_abort,
		.object = ext_adv_async_object,
	};

	return ext_adv_submit(adv, op, &proc, &adv, sizeof(adv));
}

static int ext_adv_delete_next(struct bt_async_op *op, int err)
{
	struct bt_le_ext_adv *adv = bt_dev.gap_async.adv;

	ARG_UNUSED(op);

	if (err == 0) {
		if (IS_ENABLED(CONFIG_BT_DECISION_BASED_ADV_FILTERING)) {
			bt_le_decision_data_clear(adv);
		}

		adv_delete(adv);
	}

	return err;
}

static int ext_adv_delete_async(struct bt_async_op *op)
{
	struct bt_le_ext_adv *adv = ext_adv_async_get(op);

	if (!BT_DEV_FEAT_LE_EXT_ADV(bt_dev.le.features)) {
		return -ENOTSUP;
	}

	/* It is to be stopped first */
	if (ext_adv_is_gone(adv) || adv_is_started(adv)) {
		return -EINVAL;
	}

	adv_plan(adv, BT_GAP_ASYNC_SET_REMOVE);

	return bt_gap_async_send(op, &ext_adv_seq, ext_adv_delete_next);
}

int bt_le_ext_adv_delete_async(struct bt_le_ext_adv *adv, struct bt_async_op *op)
{
	static const struct bt_async_proc proc = {
		.start = ext_adv_delete_async,
		.abort = bt_gap_async_abort,
		.object = ext_adv_async_object,
	};

	return ext_adv_submit(adv, op, &proc, &adv, sizeof(adv));
}
#endif /* CONFIG_BT_EXT_ADV */
#endif /* CONFIG_BT_ASYNC_API */
