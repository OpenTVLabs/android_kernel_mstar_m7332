// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/staging/android/ion/ion_mem_pool.c
 *
 * Copyright (C) 2011 Google, Inc.
 */

#include <linux/list.h>
#include <linux/slab.h>
#include <linux/swap.h>
#include <linux/sched/signal.h>

#include "ion.h"

static atomic_long_t nr_total_pages = ATOMIC_LONG_INIT(0);

#if CONFIG_MP_MMA_UMA_WITH_NARROW
static void *ion_page_pool_alloc_pages(struct ion_page_pool *pool,unsigned long flags)
{
	struct page *page;
	gfp_t gfp_mask = pool->gfp_mask;

	if(flags & ION_FLAG_DMAZONE){
		gfp_mask &= ~__GFP_HIGHMEM;
		#ifdef CONFIG_ZONE_DMA
		gfp_mask |= GFP_DMA;
		#else
		gfp_mask |= GFP_DMA32;
		#endif
	}
	if(!(flags & ION_FLAG_IOMMU_FLUSH))
		gfp_mask |= __GFP_ZERO;

	page = alloc_pages(gfp_mask,pool->order);

	if (!page)
		return NULL;
/*
	if (!pool->cached)
		ion_pages_sync_for_device(NULL, page, PAGE_SIZE << pool->order,
					  DMA_BIDIRECTIONAL);
*/
	return page;
}
#else
static inline struct page *ion_page_pool_alloc_pages(struct ion_page_pool *pool)
{
	if (fatal_signal_pending(current))
		return NULL;
	return alloc_pages(pool->gfp_mask, pool->order);
}
#endif

static void ion_page_pool_free_pages(struct ion_page_pool *pool,
				     struct page *page)
{
	__free_pages(page, pool->order);
}

#if CONFIG_MP_MMA_UMA_WITH_NARROW
static void ion_page_pool_add(struct ion_page_pool *pool, struct page *page)
{
	mutex_lock(&pool->mutex);
	if (ZONE_NORMAL == page_zonenum(page) || PageHighMem(page)) {
		list_add_tail(&page->lru, &pool->high_items);
		pool->high_count++;
	} else {
		list_add_tail(&page->lru, &pool->low_items);
		pool->low_count++;
	}
	atomic_long_add(1 << pool->order, &nr_total_pages);
	mod_node_page_state(page_pgdat(page), NR_KERNEL_MISC_RECLAIMABLE,
			    				1 <<  pool->order);
	mutex_unlock(&pool->mutex);
}
#else
static void ion_page_pool_add(struct ion_page_pool *pool, struct page *page)
{
	mutex_lock(&pool->mutex);
	if (PageHighMem(page)) {
		list_add_tail(&page->lru, &pool->high_items);
		pool->high_count++;
	} else {
		list_add_tail(&page->lru, &pool->low_items);
		pool->low_count++;
	}

	atomic_long_add(1 << pool->order, &nr_total_pages);
	mod_node_page_state(page_pgdat(page), NR_KERNEL_MISC_RECLAIMABLE,
							1 << pool->order);
	mutex_unlock(&pool->mutex);
}
#endif
static struct page *ion_page_pool_remove(struct ion_page_pool *pool, bool high)
{
	struct page *page;

	if (high) {
		BUG_ON(!pool->high_count);
		page = list_first_entry(&pool->high_items, struct page, lru);
		pool->high_count--;
	} else {
		BUG_ON(!pool->low_count);
		page = list_first_entry(&pool->low_items, struct page, lru);
		pool->low_count--;
	}

	list_del(&page->lru);
	atomic_long_sub(1 << pool->order, &nr_total_pages);
	mod_node_page_state(page_pgdat(page), NR_KERNEL_MISC_RECLAIMABLE,
							-(1 << pool->order));
	return page;
}

#if CONFIG_MP_MMA_UMA_WITH_NARROW
struct page *ion_page_pool_alloc(struct ion_page_pool *pool,unsigned long flags, bool new)
{
	struct page *page = NULL;

	BUG_ON(!pool);
	mutex_lock(&pool->mutex);
	if (pool->high_count && (!(flags & ION_FLAG_DMAZONE)))
		page = ion_page_pool_remove(pool, true);
	else if (pool->low_count)
		page = ion_page_pool_remove(pool, false);
	mutex_unlock(&pool->mutex);

	if (!page && new)
		page = ion_page_pool_alloc_pages(pool,flags);

	return page;
}
#else
struct page *ion_page_pool_alloc(struct ion_page_pool *pool)
{
	struct page *page = NULL;

	BUG_ON(!pool);

	mutex_lock(&pool->mutex);
	if (pool->high_count)
		page = ion_page_pool_remove(pool, true);
	else if (pool->low_count)
		page = ion_page_pool_remove(pool, false);
	mutex_unlock(&pool->mutex);

	if (!page)
		page = ion_page_pool_alloc_pages(pool);

	return page;
}
#endif

void ion_page_pool_free(struct ion_page_pool *pool, struct page *page)
{
	BUG_ON(pool->order != compound_order(page));

#ifdef CONFIG_MP_CMA_PATCH_ION_LOW_ORDER_ALLOC
#ifdef CONFIG_MP_MMA_ENABLE
	if (!ion_page_release_begin(page, pool->order)) {
		ion_page_pool_add(pool, page);
		return;
	}
#endif
	ion_page_pool_free_pages(pool, page);
#ifdef CONFIG_MP_MMA_ENABLE
	ion_page_release_end();
#endif
#else
	ion_page_pool_add(pool, page);
#endif
}

static int ion_page_pool_total(struct ion_page_pool *pool, bool high)
{
	int count = READ_ONCE(pool->low_count);

	if (high)
		count += READ_ONCE(pool->high_count);

	return count << pool->order;
}

long ion_page_pool_nr_pages(void)
{
	return atomic_long_read(&nr_total_pages);
}

int ion_page_pool_shrink(struct ion_page_pool *pool, gfp_t gfp_mask,
			 int nr_to_scan)
{
	int freed = 0;
	int low_left, high_left;
	bool high;

	if (current_is_kswapd())
		high = true;
	else
		high = !!(gfp_mask & __GFP_HIGHMEM);

	if (nr_to_scan == 0)
		return ion_page_pool_total(pool, high);

	/* Rotate reserved compounds without changing any counters. Bound each
	 * list separately so a busy low list cannot starve eligible highmem.
	 */
	low_left = READ_ONCE(pool->low_count);
	high_left = high ? READ_ONCE(pool->high_count) : 0;
	while (freed < nr_to_scan && (low_left || high_left)) {
		struct page *page;
		bool from_high;

		if (!mutex_trylock(&pool->mutex))
			break;
		if (low_left && pool->low_count) {
			from_high = false;
			low_left--;
		} else if (high_left && pool->high_count) {
			from_high = true;
			high_left--;
		} else {
			mutex_unlock(&pool->mutex);
			break;
		}
#ifdef CONFIG_MP_MMA_ENABLE
		{
			struct list_head *items = from_high ? &pool->high_items :
							      &pool->low_items;

			page = list_first_entry(items, struct page, lru);
			if (!ion_page_release_begin(page, pool->order)) {
				list_move_tail(&page->lru, items);
				mutex_unlock(&pool->mutex);
				continue;
			}
		}
#endif
		page = ion_page_pool_remove(pool, from_high);
		mutex_unlock(&pool->mutex);
		ion_page_pool_free_pages(pool, page);
#ifdef CONFIG_MP_MMA_ENABLE
		ion_page_release_end();
#endif
		freed += (1 << pool->order);
	}

	return freed;
}

struct ion_page_pool *ion_page_pool_create(gfp_t gfp_mask, unsigned int order)
{
	struct ion_page_pool *pool = kmalloc(sizeof(*pool), GFP_KERNEL);

	if (!pool)
		return NULL;
	pool->high_count = 0;
	pool->low_count = 0;
	INIT_LIST_HEAD(&pool->low_items);
	INIT_LIST_HEAD(&pool->high_items);
	pool->gfp_mask = gfp_mask | __GFP_COMP;
	pool->order = order;
	mutex_init(&pool->mutex);
	plist_node_init(&pool->list, order);

	return pool;
}

void ion_page_pool_destroy(struct ion_page_pool *pool)
{
	kfree(pool);
}
