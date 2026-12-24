/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/spinlock.h>
#include <zephyr/sys/slist.h>

#include "cb_list.h"

/* Protects all of the lists, and the walks through them */
static struct k_spinlock lock;
static sys_slist_t iters = SYS_SLIST_STATIC_INIT(&iters);

bool bt_cb_list_add(sys_slist_t *list, sys_snode_t *node)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool is_new = !sys_slist_find(list, node, NULL);

	if (is_new) {
		sys_slist_append(list, node);
	}

	k_spin_unlock(&lock, key);

	return is_new;
}

bool bt_cb_list_remove(sys_slist_t *list, sys_snode_t *node)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	struct bt_cb_iter *iter;
	sys_snode_t *prev;
	sys_snode_t *next;

	if (!sys_slist_find(list, node, &prev)) {
		k_spin_unlock(&lock, key);
		return false;
	}

	next = sys_slist_peek_next(node);
	sys_slist_remove(list, prev, node);

	SYS_SLIST_FOR_EACH_CONTAINER(&iters, iter, node) {
		if (iter->list != list) {
			continue;
		}

		if (iter->is_cur_removed) {
			if (iter->next == node) {
				iter->next = next;
			}
		} else if (iter->cur == node) {
			iter->next = next;
			iter->is_cur_removed = true;
		} else {
			/* The walk finds what follows cur on the list */
		}
	}

	k_spin_unlock(&lock, key);

	return true;
}

void bt_cb_iter_begin(struct bt_cb_iter *iter, sys_slist_t *list, size_t offset)
{
	k_spinlock_key_t key;

	*iter = (struct bt_cb_iter){
		.list = list,
		.offset = offset,
		/* So that the first step takes what is in next */
		.is_cur_removed = true,
	};

	key = k_spin_lock(&lock);
	iter->next = sys_slist_peek_head(list);
	sys_slist_prepend(&iters, &iter->node);
	k_spin_unlock(&lock, key);
}

void *bt_cb_iter_next(struct bt_cb_iter *iter)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	iter->cur = iter->is_cur_removed ? iter->next : sys_slist_peek_next(iter->cur);
	iter->is_cur_removed = false;

	if (iter->cur == NULL) {
		(void)sys_slist_find_and_remove(&iters, &iter->node);
	}

	k_spin_unlock(&lock, key);

	return (iter->cur != NULL) ? (uint8_t *)iter->cur - iter->offset : NULL;
}

void bt_cb_iter_end(struct bt_cb_iter *iter)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	(void)sys_slist_find_and_remove(&iters, &iter->node);

	k_spin_unlock(&lock, key);
}
