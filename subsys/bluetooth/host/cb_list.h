/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SUBSYS_BLUETOOTH_HOST_CB_LIST_H_
#define ZEPHYR_SUBSYS_BLUETOOTH_HOST_CB_LIST_H_

/* Lists of callback structures that applications register. A structure can be registered and
 * unregistered in any thread, also from a callback, while the Host goes through the list on
 * another thread. No lock is held while a callback runs, so one that has begun can still be
 * running in another thread when the structure has been unregistered.
 */

#include <stdbool.h>
#include <stddef.h>

#include <zephyr/sys/slist.h>

/* A walk through a list */
struct bt_cb_iter {
	sys_snode_t node;
	const sys_slist_t *list;
	/* The structure whose callback runs */
	sys_snode_t *cur;
	/* What follows cur, if cur has been removed from the list */
	sys_snode_t *next;
	bool is_cur_removed;
	/* Offset of the list node in the structures */
	size_t offset;
};

/* Returns false if the structure is on the list already */
bool bt_cb_list_add(sys_slist_t *list, sys_snode_t *node);

/* Returns false if the structure is not on the list */
bool bt_cb_list_remove(sys_slist_t *list, sys_snode_t *node);

void bt_cb_iter_begin(struct bt_cb_iter *iter, sys_slist_t *list, size_t offset);

/* The next structure, or NULL at the end of the list, which also ends the walk */
void *bt_cb_iter_next(struct bt_cb_iter *iter);

/* Ends a walk before the end of the list */
void bt_cb_iter_end(struct bt_cb_iter *iter);

/* Go through a list of callback structures. _cb is a pointer to the structure, of which
 * _member is the list node, and _iter a struct bt_cb_iter. Before the loop is left with
 * break or return, bt_cb_iter_end() has to be called.
 */
#define BT_CB_LIST_FOREACH(_list, _iter, _cb, _member)                                             \
	for (bt_cb_iter_begin(&(_iter), _list, offsetof(__typeof__(*(_cb)), _member)),             \
	     (_cb) = bt_cb_iter_next(&(_iter));                                                    \
	     (_cb) != NULL; (_cb) = bt_cb_iter_next(&(_iter)))

#endif /* ZEPHYR_SUBSYS_BLUETOOTH_HOST_CB_LIST_H_ */
