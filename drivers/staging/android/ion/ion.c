// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/staging/android/ion/ion.c
 *
 * Copyright (C) 2011 Google, Inc.
 */

#include <linux/anon_inodes.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/file.h>
#include <linux/freezer.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/memblock.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mm_types.h>
#include <linux/module.h>
#include <linux/percpu.h>
#include <linux/rbtree.h>
#include <linux/rculist.h>
#include <linux/scatterlist.h>
#include <linux/sched/task.h>
#include <linux/workqueue.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#define CREATE_TRACE_POINTS
#include "ion_trace.h"
#include "ion.h"
#include "mdrv_types.h"
#include "mdrv_system.h"

#ifdef CONFIG_MP_ION_PATCH_MSTAR
#include "linux/ion.h"
#endif

static struct ion_device *internal_dev;
static int heap_id;
static atomic_long_t total_heap_bytes;

/* this function should only be called while dev->lock is held */
static void ion_buffer_add(struct ion_device *dev,
			   struct ion_buffer *buffer)
{
	struct rb_node **p = &dev->buffers.rb_node;
	struct rb_node *parent = NULL;
	struct ion_buffer *entry;

	while (*p) {
		parent = *p;
		entry = rb_entry(parent, struct ion_buffer, node);

		if (buffer < entry) {
			p = &(*p)->rb_left;
		} else if (buffer > entry) {
			p = &(*p)->rb_right;
		} else {
			pr_err("%s: buffer already found.", __func__);
			BUG();
		}
	}

	rb_link_node(&buffer->node, parent, p);
	rb_insert_color(&buffer->node, &dev->buffers);
}

#ifdef CONFIG_MP_MMA_ENABLE
void ion_set_buffer_cached(struct dma_buf* dmabuf, bool cached)
{
	unsigned long flags;
	struct ion_buffer *buffer = dmabuf->priv;
	if (cached)
		flags = ION_FLAG_CACHED | ION_FLAG_CACHED_NEEDS_SYNC;
	else
		flags = 0;
	buffer->flags = flags;
}
EXPORT_SYMBOL(ion_set_buffer_cached);
#endif

static void track_buffer_created(struct ion_buffer *buffer)
{
	long total = atomic_long_add_return(buffer->size, &total_heap_bytes);

	trace_ion_stat(buffer->sg_table, buffer->size, total);
}

static void track_buffer_destroyed(struct ion_buffer *buffer)
{
	long total = atomic_long_sub_return(buffer->size, &total_heap_bytes);

	trace_ion_stat(buffer->sg_table, -buffer->size, total);
}

/* this function should only be called while dev->lock is held */
static struct ion_buffer *ion_buffer_create(struct ion_heap *heap,
					    struct ion_device *dev,
					    unsigned long len,
#ifdef CONFIG_MSTAR_CHIP
					    unsigned long flags,
					    size_t start
#else
					    unsigned long flags
#endif
					    )
{
	struct ion_buffer *buffer;
	int ret;

	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer)
		return ERR_PTR(-ENOMEM);

	buffer->heap = heap;
	buffer->flags = flags;
	buffer->dev = dev;
	buffer->size = len;
#ifdef CONFIG_MSTAR_CHIP
	buffer->start = start;
#endif

	ret = heap->ops->allocate(heap, buffer, len, flags);

	if (ret) {
		if (!(heap->flags & ION_HEAP_FLAG_DEFER_FREE))
			goto err2;

		ion_heap_freelist_drain(heap, 0);
		ret = heap->ops->allocate(heap, buffer, len, flags);
		if (ret)
			goto err2;
	}

	if (!buffer->sg_table) {
		WARN_ONCE(1, "This heap needs to set the sgtable");
		ret = -EINVAL;
		goto err1;
	}

	INIT_LIST_HEAD(&buffer->attachments);
	mutex_init(&buffer->lock);
	mutex_lock(&dev->buffer_lock);
	ion_buffer_add(dev, buffer);
	mutex_unlock(&dev->buffer_lock);
	track_buffer_created(buffer);
	return buffer;

err1:
	heap->ops->free(buffer);
err2:
	kfree(buffer);
	return ERR_PTR(ret);
}

static void ion_buffer_release_pages(struct ion_buffer *buffer)
{
	if (buffer->kmap_cnt > 0) {
		pr_warn_once("%s: buffer still mapped in the kernel\n",
			     __func__);
		buffer->heap->ops->unmap_kernel(buffer->heap, buffer);
	}
	buffer->heap->ops->free(buffer);
}

#ifdef CONFIG_MP_MMA_ENABLE
/* A physical authorization can outlive the dma_buf that owns the pages, so
 * ION must not return them to Linux while an authorization covers them.
 * A release publishes itself before it looks at the authorizations, and an
 * authorization reserves its range before it looks at the releases, so both
 * orders are safe. Neither side waits for a lock the other holds, which keeps
 * release paths usable inside reclaim.
 */
extern bool mma_physical_buffer_in_use(u64 start, u64 size);

struct ion_release_range {
	u64 start;
	u64 size;
};

/* Only the first chunk is linked into the RCU list. */
struct ion_release {
	struct list_head node;
	struct rcu_head rcu;
	struct ion_release *next;
	unsigned int nr;
	struct ion_release_range *ranges;
};

struct ion_release_chunk {
	struct ion_release release;
	struct ion_release_range ranges[];
};

struct ion_release_fallback {
	struct ion_release release;
	struct ion_release_range span;
	atomic_t claimed;
};

static struct ion_release_fallback ion_fallbacks[NR_CPUS];
static DEFINE_SPINLOCK(ion_pending_lock);
static LIST_HEAD(ion_pending_buffers);
static LIST_HEAD(ion_waiting_for_snapshot);
static DEFINE_SPINLOCK(ion_releasing_lock);
static LIST_HEAD(ion_releases);
static atomic_t ion_notify_seq = ATOMIC_INIT(0);
static struct workqueue_struct *ion_retry_wq;
static void ion_snapshot_work_fn(struct work_struct *work);
static DECLARE_WORK(ion_snapshot_work, ion_snapshot_work_fn);

/* Pool shrink runs in process context. Pin the CPU through __free_pages()
 * so a single atomic snapshot per CPU suffices, even in direct reclaim.
 * Store order + 1 in the page offset, reserving zero for an idle CPU.
 */
static DEFINE_PER_CPU(atomic64_t, ion_pool_release);

void ion_page_release_end(void)
{
	smp_mb();
	atomic64_set(this_cpu_ptr(&ion_pool_release), 0);
	put_cpu_ptr(&ion_pool_release);
}

bool ion_page_release_begin(struct page *page, unsigned int order)
{
	u64 start = page_to_phys(page);
	atomic64_t *slot = get_cpu_ptr(&ion_pool_release);

	atomic64_set(slot, start | (order + 1));
	smp_mb();
	if (!mma_physical_buffer_in_use(start, (u64)PAGE_SIZE << order))
		return true;

	ion_page_release_end();
	return false;
}

static void ion_release_free(struct ion_release *release)
{
	while (release) {
		struct ion_release *next = release->next;

		kfree(release);
		release = next;
	}
}

static void ion_release_free_rcu(struct rcu_head *rcu)
{
	ion_release_free(container_of(rcu, struct ion_release, rcu));
}

static void ion_fallback_free_rcu(struct rcu_head *rcu)
{
	struct ion_release_fallback *slot;
	bool waiting;

	slot = container_of(rcu, struct ion_release_fallback, release.rcu);
	spin_lock_bh(&ion_pending_lock);
	atomic_set_release(&slot->claimed, 0);
	waiting = !list_empty(&ion_waiting_for_snapshot);
	spin_unlock_bh(&ion_pending_lock);

	/* Retiring a slot says nothing about reservations. Retrying those
	 * here would keep cycling a backlog of still-authorized buffers.
	 */
	if (waiting)
		queue_work(ion_retry_wq, &ion_snapshot_work);
}

static struct ion_release_fallback *ion_claim_fallback(void)
{
	struct ion_release_fallback *slot;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ion_fallbacks); i++) {
		slot = &ion_fallbacks[i];
		if (!atomic_cmpxchg_acquire(&slot->claimed, 0, 1))
			return slot;
	}
	return NULL;
}

static struct ion_release *ion_release_span(struct sg_table *table,
					    struct ion_release_fallback *slot)
{
	struct scatterlist *sg;
	u64 first = ~0ULL, end = 0;
	unsigned int i;

	/* Scatterlist order need not match physical address order. */
	for_each_sg(table->sgl, sg, table->nents, i) {
		u64 start = sg_phys(sg);

		first = min(first, start);
		end = max(end, start + sg->length);
	}
	slot->span.start = first;
	slot->span.size = end - first;
	slot->release.nr = 1;
	slot->release.ranges = &slot->span;
	return &slot->release;
}

static struct ion_release *ion_release_snapshot(struct sg_table *table)
{
	struct ion_release *release = NULL;
	const unsigned int capacity = (PAGE_SIZE - sizeof(struct ion_release_chunk)) /
				      sizeof(release->ranges[0]);
	struct scatterlist *sg;
	unsigned int i;

	for_each_sg(table->sgl, sg, table->nents, i) {
		if (!release || release->nr == capacity) {
			unsigned int nr = min(capacity, table->nents - i);
			struct ion_release_chunk *chunk;

			chunk = kmalloc(struct_size(chunk, ranges, nr),
					GFP_NOWAIT | __GFP_NOWARN);
			if (!chunk) {
				ion_release_free(release);
				return NULL;
			}
			chunk->release.next = release;
			chunk->release.nr = 0;
			chunk->release.ranges = chunk->ranges;
			release = &chunk->release;
		}
		release->ranges[release->nr].start = sg_phys(sg);
		release->ranges[release->nr].size = sg->length;
		release->nr++;
	}
	return release;
}

#define for_each_ion_release_range(release, chunk, range)		\
	for ((chunk) = (release); (chunk); (chunk) = (chunk)->next)	\
		for ((range) = (chunk)->ranges;				\
		     (range) < (chunk)->ranges + (chunk)->nr; (range)++)

static bool ion_release_overlaps(u64 addr, u64 size, u64 start, u64 len)
{
	return addr < start ? start - addr < size : addr - start < len;
}

bool ion_release_in_progress(u64 addr, u64 size)
{
	struct ion_release *release, *chunk;
	struct ion_release_range *range;
	bool busy = false;
	int cpu;

	if (!size)
		return false;

	rcu_read_lock();
	for_each_possible_cpu(cpu) {
		u64 entry = atomic64_read(per_cpu_ptr(&ion_pool_release, cpu));
		u64 start = round_down(entry, PAGE_SIZE);

		if (entry && ion_release_overlaps(addr, size, start,
				(u64)PAGE_SIZE << (entry - start - 1))) {
			busy = true;
			goto out;
		}
	}
	list_for_each_entry_rcu(release, &ion_releases, node) {
		for_each_ion_release_range(release, chunk, range) {
			if (ion_release_overlaps(addr, size, range->start,
						 range->size)) {
				busy = true;
				goto out;
			}
		}
	}
out:
	rcu_read_unlock();
	return busy;
}

static void ion_buffer_park(struct ion_buffer *buffer, int seq);

static size_t ion_destroy_with_snapshot(struct ion_buffer *buffer,
					struct ion_release *release,
					void (*retire)(struct rcu_head *))
{
	struct sg_table *table = buffer->sg_table;
	struct scatterlist *sg;
	size_t size = buffer->size;
	int seq = atomic_read(&ion_notify_seq);
	unsigned int i;
	bool busy = false;

	spin_lock(&ion_releasing_lock);
	list_add_rcu(&release->node, &ion_releases);
	spin_unlock(&ion_releasing_lock);
	smp_mb();

	/* A reservation in a hole of the fallback span owns none of our pages. */
	for_each_sg(table->sgl, sg, table->nents, i) {
		if (mma_physical_buffer_in_use(sg_phys(sg), sg->length)) {
			busy = true;
			goto unpublish;
		}
	}
	ion_buffer_release_pages(buffer);

unpublish:
	spin_lock(&ion_releasing_lock);
	list_del_rcu(&release->node);
	spin_unlock(&ion_releasing_lock);
	call_rcu(&release->rcu, retire);
	if (busy) {
		ion_buffer_park(buffer, seq);
		return 0;
	}
	kfree(buffer);
	return size;
}

static size_t ion_destroy_with_fallback(struct ion_buffer *buffer,
					struct ion_release_fallback *slot)
{
	return ion_destroy_with_snapshot(buffer,
					 ion_release_span(buffer->sg_table, slot),
					 ion_fallback_free_rcu);
}

static void ion_snapshot_work_fn(struct work_struct *work)
{
	struct ion_release_fallback *slot;
	struct ion_buffer *buffer;
	unsigned int i;

	/* Keep the FIFO visible to direct releases until each head has a
	 * slot. A pass grants at most one pool's worth of slots.
	 */
	for (i = 0; i < ARRAY_SIZE(ion_fallbacks); i++) {
		spin_lock_bh(&ion_pending_lock);
		if (list_empty(&ion_waiting_for_snapshot))
			goto done;
		slot = ion_claim_fallback();
		if (!slot)
			goto done;
		buffer = list_first_entry(&ion_waiting_for_snapshot,
					  struct ion_buffer, list);
		list_del(&buffer->list);
		spin_unlock_bh(&ion_pending_lock);

		ion_destroy_with_fallback(buffer, slot);
	}
	return;
done:
	spin_unlock_bh(&ion_pending_lock);
}

static void ion_pending_work_fn(struct work_struct *work)
{
	struct ion_buffer *buffer, *next;
	LIST_HEAD(retry);

	/* Re-parked buffers belong to a later pass. */
	spin_lock_bh(&ion_pending_lock);
	list_splice_init(&ion_pending_buffers, &retry);
	spin_unlock_bh(&ion_pending_lock);

	list_for_each_entry_safe(buffer, next, &retry, list) {
		list_del(&buffer->list);
		ion_buffer_destroy(buffer);
	}
}
static DECLARE_WORK(ion_pending_work, ion_pending_work_fn);

static void ion_pending_timeout_fn(struct work_struct *work)
{
	if (!list_empty(&ion_waiting_for_snapshot))
		queue_work(ion_retry_wq, &ion_snapshot_work);
	queue_work(ion_retry_wq, &ion_pending_work);
}
static DECLARE_DELAYED_WORK(ion_pending_timeout, ion_pending_timeout_fn);

void ion_mma_release_notify(void)
{
	/* Fully ordered: removal precedes the sequence change, which precedes
	 * the pending-list test paired with ion_buffer_park().
	 */
	atomic_inc_return(&ion_notify_seq);
	if (!list_empty(&ion_pending_buffers))
		queue_work(ion_retry_wq, &ion_pending_work);
}

static void ion_buffer_park(struct ion_buffer *buffer, int seq)
{
	spin_lock_bh(&ion_pending_lock);
	list_add_tail(&buffer->list, &ion_pending_buffers);
	spin_unlock_bh(&ion_pending_lock);

	/* Catch a notification between the MMA query and parking. */
	smp_mb();
	if (seq != atomic_read(&ion_notify_seq))
		queue_work(ion_retry_wq, &ion_pending_work);
	else
		queue_delayed_work(ion_retry_wq, &ion_pending_timeout, HZ);
}
#endif

size_t ion_buffer_destroy(struct ion_buffer *buffer)
{
#ifdef CONFIG_MP_MMA_ENABLE
	struct ion_release_fallback *slot = NULL;
	struct ion_release *release = ion_release_snapshot(buffer->sg_table);

	if (release)
		return ion_destroy_with_snapshot(buffer, release,
						 ion_release_free_rcu);

	spin_lock_bh(&ion_pending_lock);
	if (list_empty(&ion_waiting_for_snapshot))
		slot = ion_claim_fallback();
	if (!slot)
		list_add_tail(&buffer->list, &ion_waiting_for_snapshot);
	spin_unlock_bh(&ion_pending_lock);

	if (!slot) {
		queue_delayed_work(ion_retry_wq, &ion_pending_timeout, HZ);
		return 0;
	}
	return ion_destroy_with_fallback(buffer, slot);
#else
	size_t size = buffer->size;

	ion_buffer_release_pages(buffer);
	kfree(buffer);
	return size;
#endif
}

static void _ion_buffer_destroy(struct ion_buffer *buffer)
{
	struct ion_heap *heap = buffer->heap;
	struct ion_device *dev = buffer->dev;

	mutex_lock(&dev->buffer_lock);
	rb_erase(&buffer->node, &dev->buffers);
	mutex_unlock(&dev->buffer_lock);
	track_buffer_destroyed(buffer);

	if (heap->flags & ION_HEAP_FLAG_DEFER_FREE)
		ion_heap_freelist_add(heap, buffer);
	else
		ion_buffer_destroy(buffer);
}

#ifdef CONFIG_MSTAR_CHIP
static void busAddr_to_MiuOffset(phys_addr_t bus_addr, unsigned int *miu,
				size_t *offset)
{
	if (bus_addr >= ARM_MIU3_BUS_BASE) {
		*miu = 3;
		*offset = (size_t)(bus_addr - ARM_MIU3_BUS_BASE);
	} else if (bus_addr >= ARM_MIU2_BUS_BASE) {
		*miu = 2;
		*offset = (size_t)(bus_addr - ARM_MIU2_BUS_BASE);
	} else if (bus_addr >= ARM_MIU1_BUS_BASE) {
		*miu = 1;
		*offset = (size_t)(bus_addr - ARM_MIU1_BUS_BASE);
	} else if (bus_addr >= ARM_MIU0_BUS_BASE) {
		*miu = 0;
		*offset = (size_t)(bus_addr - ARM_MIU0_BUS_BASE);
	} else
		pr_err("mstar ion: invalid bus addr %pap\n", &bus_addr);
}
#endif

#ifdef CONFIG_MSTAR_CMAPOOL
#ifdef CONFIG_MP_CMA_PATCH_CMA_MSTAR_DRIVER_BUFFER
struct device * ion_get_heap_dev(struct ion_client *client, unsigned int heap_id_mask)
{
	struct ion_device *dev = internal_dev;
	struct device * cma_dev = NULL;
	struct ion_heap *heap;

	down_read(&dev->lock);
	plist_for_each_entry(heap, &dev->heaps, node) {
		/* if the caller didn't specify this heap id */
		if (!((1 << heap->mst_hid) & heap_id_mask))
			continue;
		if (heap->type == ION_HEAP_TYPE_MSTAR_CMA) {
			cma_dev = heap->ops->get_dev(heap);
			break;
		}
	}
	up_read(&dev->lock);

	return cma_dev;
}
EXPORT_SYMBOL(ion_get_heap_dev);
#endif
#endif

static void *ion_buffer_kmap_get(struct ion_buffer *buffer)
{
	void *vaddr;

	if (buffer->kmap_cnt) {
		buffer->kmap_cnt++;
		return buffer->vaddr;
	}
	vaddr = buffer->heap->ops->map_kernel(buffer->heap, buffer);
	if (WARN_ONCE(!vaddr,
		      "heap->ops->map_kernel should return ERR_PTR on error"))
		return ERR_PTR(-EINVAL);
	if (IS_ERR(vaddr))
		return vaddr;
	buffer->vaddr = vaddr;
	buffer->kmap_cnt++;
	return vaddr;
}

static void ion_buffer_kmap_put(struct ion_buffer *buffer)
{
	buffer->kmap_cnt--;
	if (!buffer->kmap_cnt) {
		buffer->heap->ops->unmap_kernel(buffer->heap, buffer);
		buffer->vaddr = NULL;
	}
}

static struct sg_table *dup_sg_table(struct sg_table *table)
{
	struct sg_table *new_table;
	int ret, i;
	struct scatterlist *sg, *new_sg;

	new_table = kzalloc(sizeof(*new_table), GFP_KERNEL);
	if (!new_table)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table(new_table, table->nents, GFP_KERNEL);
	if (ret) {
		kfree(new_table);
		return ERR_PTR(-ENOMEM);
	}

	new_sg = new_table->sgl;
	for_each_sg(table->sgl, sg, table->nents, i) {
		memcpy(new_sg, sg, sizeof(*sg));
		new_sg->dma_address = 0;
		new_sg = sg_next(new_sg);
	}

	return new_table;
}

static void free_duped_table(struct sg_table *table)
{
	sg_free_table(table);
	kfree(table);
}

struct ion_dma_buf_attachment {
	struct device *dev;
	struct sg_table *table;
	struct list_head list;
};

static int ion_dma_buf_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct ion_dma_buf_attachment *a;
	struct sg_table *table;
	struct ion_buffer *buffer = dmabuf->priv;

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

	table = dup_sg_table(buffer->sg_table);
	if (IS_ERR(table)) {
		kfree(a);
		return -ENOMEM;
	}

	a->table = table;
	a->dev = attachment->dev;
	INIT_LIST_HEAD(&a->list);

	attachment->priv = a;

	mutex_lock(&buffer->lock);
	list_add(&a->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);

	return 0;
}

static void ion_dma_buf_detatch(struct dma_buf *dmabuf,
				struct dma_buf_attachment *attachment)
{
	struct ion_dma_buf_attachment *a = attachment->priv;
	struct ion_buffer *buffer = dmabuf->priv;

	mutex_lock(&buffer->lock);
	list_del(&a->list);
	mutex_unlock(&buffer->lock);
	free_duped_table(a->table);

	kfree(a);
}

static struct sg_table *ion_map_dma_buf(struct dma_buf_attachment *attachment,
					enum dma_data_direction direction)
{
	struct ion_dma_buf_attachment *a = attachment->priv;
	struct sg_table *table;

	table = a->table;

#ifdef CONFIG_MP_ION_PATCH_PERF
	if (!dma_map_sg_attrs(attachment->dev, table->sgl, table->nents,
			      direction, attachment->dma_map_attrs))
#else
	if (!dma_map_sg(attachment->dev, table->sgl, table->nents,
			direction))
#endif
		return ERR_PTR(-ENOMEM);

	return table;
}

static void ion_unmap_dma_buf(struct dma_buf_attachment *attachment,
			      struct sg_table *table,
			      enum dma_data_direction direction)
{
#ifdef CONFIG_MP_ION_PATCH_PERF
	dma_unmap_sg_attrs(attachment->dev, table->sgl, table->nents, direction,
			   attachment->dma_map_attrs);
#else
	dma_unmap_sg(attachment->dev, table->sgl, table->nents, direction);
#endif
}

static int ion_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct ion_buffer *buffer = dmabuf->priv;
	int ret = 0;

	if (!buffer->heap->ops->map_user) {
		pr_err("%s: this heap does not define a method for mapping to userspace\n",
		       __func__);
		return -EINVAL;
	}

	if (!(buffer->flags & ION_FLAG_CACHED))
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	mutex_lock(&buffer->lock);
	/* now map it to userspace */
	ret = buffer->heap->ops->map_user(buffer->heap, buffer, vma);
	mutex_unlock(&buffer->lock);

	if (ret)
		pr_err("%s: failure mapping buffer to userspace\n",
		       __func__);

	return ret;
}

static void ion_dma_buf_release(struct dma_buf *dmabuf)
{
	struct ion_buffer *buffer = dmabuf->priv;
#ifdef CONFIG_MP_MMA_ENABLE
	if(buffer)
		_ion_buffer_destroy(buffer);
#else
	_ion_buffer_destroy(buffer);
#endif
}

static void *ion_dma_buf_kmap(struct dma_buf *dmabuf, unsigned long offset)
{
	struct ion_buffer *buffer = dmabuf->priv;
	void *vaddr;

	if (!buffer->heap->ops->map_kernel) {
		pr_err("%s: map kernel is not implemented by this heap.\n",
		       __func__);
		return NULL;
	}
	mutex_lock(&buffer->lock);
	vaddr = ion_buffer_kmap_get(buffer);
	mutex_unlock(&buffer->lock);

	if (IS_ERR(vaddr))
		return NULL;

	return vaddr + offset * PAGE_SIZE;
}

static void ion_dma_buf_kunmap(struct dma_buf *dmabuf, unsigned long offset,
			       void *ptr)
{
	struct ion_buffer *buffer = dmabuf->priv;

	if (buffer->heap->ops->map_kernel) {
		mutex_lock(&buffer->lock);
		ion_buffer_kmap_put(buffer);
		mutex_unlock(&buffer->lock);
	}

}

static int ion_dma_buf_begin_cpu_access(struct dma_buf *dmabuf,
					enum dma_data_direction direction)
{
	struct ion_buffer *buffer = dmabuf->priv;
	struct ion_dma_buf_attachment *a;

	mutex_lock(&buffer->lock);
	list_for_each_entry(a, &buffer->attachments, list) {
		dma_sync_sg_for_cpu(a->dev, a->table->sgl, a->table->nents,
				    direction);
	}
	mutex_unlock(&buffer->lock);

	return 0;
}

static int ion_dma_buf_end_cpu_access(struct dma_buf *dmabuf,
				      enum dma_data_direction direction)
{
	struct ion_buffer *buffer = dmabuf->priv;
	struct ion_dma_buf_attachment *a;

	mutex_lock(&buffer->lock);
	list_for_each_entry(a, &buffer->attachments, list) {
		dma_sync_sg_for_device(a->dev, a->table->sgl, a->table->nents,
				       direction);
	}
	mutex_unlock(&buffer->lock);

	return 0;
}

static const struct dma_buf_ops dma_buf_ops = {
	.map_dma_buf = ion_map_dma_buf,
	.unmap_dma_buf = ion_unmap_dma_buf,
	.mmap = ion_mmap,
	.release = ion_dma_buf_release,
	.attach = ion_dma_buf_attach,
	.detach = ion_dma_buf_detatch,
	.begin_cpu_access = ion_dma_buf_begin_cpu_access,
	.end_cpu_access = ion_dma_buf_end_cpu_access,
	.map = ion_dma_buf_kmap,
	.unmap = ion_dma_buf_kunmap,
};

#ifdef CONFIG_MP_ION_PATCH_FAKE_MEM
extern unsigned int fakemem_cma_pool_id;
#endif
int ion_alloc(size_t len, unsigned int heap_id_mask, unsigned int flags)
{
	struct ion_device *dev = internal_dev;
	struct ion_buffer *buffer = NULL;
	struct ion_heap *heap;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	int fd;
	struct dma_buf *dmabuf;

#ifdef CONFIG_MP_ION_PATCH_FAKE_MEM
	if(flags & ION_FLAG_FAKE_MEMORY)    // fake alloc, use fake_heap_id
		heap_id_mask = 1 << fakemem_cma_pool_id;
#endif

#ifdef CONFIG_MSTAR_CHIP
	pr_info("%s: len %zu heap_id_mask %u flags %x\n", __func__,
		 len, heap_id_mask, flags);
#else
	pr_debug("%s: len %zu heap_id_mask %u flags %x\n", __func__,
		 len, heap_id_mask, flags);
#endif
	/*
	 * traverse the list of heaps available in this system in priority
	 * order.  If the heap type is supported by the client, and matches the
	 * request of the caller allocate from it.  Repeat until allocate has
	 * succeeded or all heaps have been tried
	 */
	len = PAGE_ALIGN(len);

	if (!len)
		return -EINVAL;

	down_read(&dev->lock);
	plist_for_each_entry(heap, &dev->heaps, node) {
		/* if the caller didn't specify this heap id */
#ifdef CONFIG_MSTAR_CHIP
		if (!((1 << heap->mst_hid) & heap_id_mask))
			continue;
		buffer = ion_buffer_create(heap, dev, len, flags, 0);
#else
		if (!((1 << heap->id) & heap_id_mask))
			continue;
		buffer = ion_buffer_create(heap, dev, len, flags);
#endif
		if (!IS_ERR(buffer))
			break;
	}
	up_read(&dev->lock);

	if (!buffer)
		return -ENODEV;

	if (IS_ERR(buffer))
		return PTR_ERR(buffer);

	exp_info.ops = &dma_buf_ops;
	exp_info.size = buffer->size;
	exp_info.flags = O_RDWR;
	exp_info.priv = buffer;

	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		_ion_buffer_destroy(buffer);
		return PTR_ERR(dmabuf);
	}

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0)
		dma_buf_put(dmabuf);

	return fd;
}

#if (MP_ION_PATCH_MSTAR == 1)
unsigned long ion_get_cma_buffer_info(int share_fd)
{
	struct dma_buf *show_info_dma_buf;
	struct ion_buffer *buffer;
	struct ion_mstar_cma_buffer_info* buffer_info;
	unsigned long bus_addr = 0;

	show_info_dma_buf = dma_buf_get(share_fd);	// this will do fget, so file->f_count++
	buffer = show_info_dma_buf->priv;

	// only ion_mstar_cma_allocate() will keep buffer_info @ buffer->priv_virt
	buffer_info = (struct ion_mstar_cma_buffer_info *)(buffer->priv_virt);
	bus_addr = (unsigned long)buffer_info->handle;
	//printk(KERN_EMERG "\033[35mFunction = %s, Line = %d, dma_buf size is 0x%lX\033[m\n", __PRETTY_FUNCTION__, __LINE__, show_info_dma_buf->size);
	//printk(KERN_EMERG "\033[35mFunction = %s, Line = %d, dma_buf is @ 0x%lX\033[m\n", __PRETTY_FUNCTION__, __LINE__, buffer_info->handle);
	//printk(KERN_EMERG "\033[35mFunction = %s, Line = %d, dma_buf size @ 0x%lX\033[m\n", __PRETTY_FUNCTION__, __LINE__, buffer_info->size);

	dma_buf_put(show_info_dma_buf);				// release dma_buf, so file->f_count--

	return bus_addr;
}
EXPORT_SYMBOL(ion_get_cma_buffer_info);
#endif

int ion_query_heaps(struct ion_heap_query *query)
{
	struct ion_device *dev = internal_dev;
	struct ion_heap_data __user *buffer = u64_to_user_ptr(query->heaps);
	int ret = -EINVAL, cnt = 0, max_cnt;
	struct ion_heap *heap;
	struct ion_heap_data hdata;

	memset(&hdata, 0, sizeof(hdata));

	down_read(&dev->lock);
	if (!buffer) {
		query->cnt = dev->heap_cnt;
		ret = 0;
		goto out;
	}

	if (query->cnt <= 0)
		goto out;

	max_cnt = query->cnt;

	plist_for_each_entry(heap, &dev->heaps, node) {
		strncpy(hdata.name, heap->name, MAX_HEAP_NAME);
		hdata.name[sizeof(hdata.name) - 1] = '\0';
		hdata.type = heap->type;
#ifdef CONFIG_MSTAR_CHIP
		hdata.heap_id = heap->mst_hid;
#else
		hdata.heap_id = heap->id;
#endif

		if (copy_to_user(&buffer[cnt], &hdata, sizeof(hdata))) {
			ret = -EFAULT;
			goto out;
		}

		cnt++;
		if (cnt >= max_cnt)
			break;
	}

	query->cnt = cnt;
	ret = 0;
out:
	up_read(&dev->lock);
	return ret;
}

static const struct file_operations ion_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = ion_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= ion_ioctl,
#endif
};

static int debug_shrink_set(void *data, u64 val)
{
	struct ion_heap *heap = data;
	struct shrink_control sc;
	int objs;

	sc.gfp_mask = GFP_HIGHUSER;
	sc.nr_to_scan = val;

	if (!val) {
		objs = heap->shrinker.count_objects(&heap->shrinker, &sc);
		sc.nr_to_scan = objs;
	}

	heap->shrinker.scan_objects(&heap->shrinker, &sc);
	return 0;
}

static int debug_shrink_get(void *data, u64 *val)
{
	struct ion_heap *heap = data;
	struct shrink_control sc;
	int objs;

	sc.gfp_mask = GFP_HIGHUSER;
	sc.nr_to_scan = 0;

	objs = heap->shrinker.count_objects(&heap->shrinker, &sc);
	*val = objs;
	return 0;
}

DEFINE_SIMPLE_ATTRIBUTE(debug_shrink_fops, debug_shrink_get,
			debug_shrink_set, "%llu\n");

void ion_device_add_heap(struct ion_heap *heap)
{
	struct ion_device *dev = internal_dev;
	int ret;

	if (!heap->ops->allocate || !heap->ops->free)
		pr_err("%s: can not add heap with invalid ops struct.\n",
		       __func__);

	spin_lock_init(&heap->free_lock);
	heap->free_list_size = 0;

	if (heap->flags & ION_HEAP_FLAG_DEFER_FREE)
		ion_heap_init_deferred_free(heap);

	if ((heap->flags & ION_HEAP_FLAG_DEFER_FREE) || heap->ops->shrink) {
		ret = ion_heap_init_shrinker(heap);
		if (ret)
			pr_err("%s: Failed to register shrinker\n", __func__);
	}

	heap->dev = dev;
	down_write(&dev->lock);
	heap->id = heap_id++;
	/*
	 * use negative heap->id to reverse the priority -- when traversing
	 * the list later attempt higher id numbers first
	 */
	plist_node_init(&heap->node, -heap->id);
	plist_add(&heap->node, &dev->heaps);

	if (heap->shrinker.count_objects && heap->shrinker.scan_objects) {
		char debug_name[64];

		snprintf(debug_name, 64, "%s_shrink", heap->name);
		debugfs_create_file(debug_name, 0644, dev->debug_root,
				    heap, &debug_shrink_fops);
	}

	dev->heap_cnt++;
	up_write(&dev->lock);
}
EXPORT_SYMBOL(ion_device_add_heap);

static ssize_t
total_heaps_kb_show(struct kobject *kobj, struct kobj_attribute *attr,
		    char *buf)
{
	u64 size_in_bytes = atomic_long_read(&total_heap_bytes);

	return sprintf(buf, "%llu\n", div_u64(size_in_bytes, 1024));
}

static ssize_t
total_pools_kb_show(struct kobject *kobj, struct kobj_attribute *attr,
		    char *buf)
{
	u64 size_in_bytes = ion_page_pool_nr_pages() * PAGE_SIZE;

	return sprintf(buf, "%llu\n", div_u64(size_in_bytes, 1024));
}

static struct kobj_attribute total_heaps_kb_attr =
	__ATTR_RO(total_heaps_kb);

static struct kobj_attribute total_pools_kb_attr =
	__ATTR_RO(total_pools_kb);

static struct attribute *ion_device_attrs[] = {
	&total_heaps_kb_attr.attr,
	&total_pools_kb_attr.attr,
	NULL,
};

ATTRIBUTE_GROUPS(ion_device);

static int ion_init_sysfs(void)
{
	struct kobject *ion_kobj;
	int ret;

	ion_kobj = kobject_create_and_add("ion", kernel_kobj);
	if (!ion_kobj)
		return -ENOMEM;

	ret = sysfs_create_groups(ion_kobj, ion_device_groups);
	if (ret) {
		kobject_put(ion_kobj);
		return ret;
	}

	return 0;
}

static int ion_device_create(void)
{
	struct ion_device *idev;
	int ret;

	idev = kzalloc(sizeof(*idev), GFP_KERNEL);
	if (!idev)
		return -ENOMEM;

#ifdef CONFIG_MP_MMA_ENABLE
	ion_retry_wq = alloc_workqueue("ion_retry", WQ_MEM_RECLAIM, 0);
	if (!ion_retry_wq) {
		kfree(idev);
		return -ENOMEM;
	}
#endif
	idev->dev.minor = MISC_DYNAMIC_MINOR;
	idev->dev.name = "ion";
	idev->dev.fops = &ion_fops;
	idev->dev.parent = NULL;
	ret = misc_register(&idev->dev);
	if (ret) {
		pr_err("ion: failed to register misc device.\n");
		goto err_reg;
	}

	ret = ion_init_sysfs();
	if (ret) {
		pr_err("ion: failed to add sysfs attributes.\n");
		goto err_sysfs;
	}

	idev->debug_root = debugfs_create_dir("ion", NULL);
	idev->buffers = RB_ROOT;
	mutex_init(&idev->buffer_lock);
	init_rwsem(&idev->lock);
	plist_head_init(&idev->heaps);
	internal_dev = idev;
	return 0;

err_sysfs:
	misc_deregister(&idev->dev);
err_reg:
#ifdef CONFIG_MP_MMA_ENABLE
	destroy_workqueue(ion_retry_wq);
#endif
	kfree(idev);
	return ret;
}

#ifdef CONFIG_ION_MODULE
int ion_module_init(void)
{
	int ret;

	ret = ion_device_create();
#ifdef CONFIG_ION_SYSTEM_HEAP
	if (ret)
		return ret;

	ret = ion_system_heap_create();
	if (ret)
		return ret;

	ret = ion_system_contig_heap_create();
#endif
#ifdef CONFIG_ION_CMA_HEAP
	if (ret)
		return ret;

	ret = ion_add_cma_heaps();
#endif
	return ret;
}

module_init(ion_module_init);
#else
subsys_initcall(ion_device_create);
#endif

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Ion memory allocator");
