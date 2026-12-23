/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>

#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "async_internal.h"
#include "hci_core.h"
#include "id.h"
#include "scan.h"

LOG_MODULE_REGISTER(bt_gap_async, CONFIG_BT_LOG_LEVEL);

void bt_gap_async_deferred(uint8_t what)
{
	if (IS_ENABLED(CONFIG_BT_SMP) && (what & BT_ASYNC_DEFER_ID) != 0U) {
		bt_id_pending_keys_update();
	}

	if (IS_ENABLED(CONFIG_BT_CENTRAL) && (what & BT_ASYNC_DEFER_INITIATOR) != 0U) {
		bt_le_initiator_go_on();
	}

	if (IS_ENABLED(CONFIG_BT_OBSERVER) && (what & BT_ASYNC_DEFER_SCAN) != 0U) {
		int err = bt_le_scan_user_remove(BT_LE_SCAN_USER_NONE);

		if (err != 0) {
			LOG_WRN("Error while updating the scanner (%d)", err);
		}
	}
}
