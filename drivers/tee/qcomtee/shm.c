// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/bitmap.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/slab.h>

#include "qcomtee.h"

/**
 * define MAX_OUTBOUND_BUFFER_SIZE - Maximum size of outbound buffers.
 *
 * The size of outbound buffer depends on QTEE callback requests.
 */
#define MAX_OUTBOUND_BUFFER_SIZE SZ_4K

/**
 * define MAX_INBOUND_BUFFER_SIZE - Maximum size of the inbound buffer.
 *
 * The size of the inbound buffer depends on the user's requests,
 * specifically the number of IB and OB arguments. If an invocation
 * requires a size larger than %MAX_INBOUND_BUFFER_SIZE, the user should
 * consider using another form of shared memory with QTEE.
 */
/* goodixfp64 is ~11 MiB; classic QSEECOM stages it, AppLoader needs IB room. */
#define MAX_INBOUND_BUFFER_SIZE SZ_16M

/**
 * qcomtee_msg_buffers_alloc() - Allocate inbound and outbound buffers.
 * @oic: context to use for the current invocation.
 * @u: array of arguments for the current invocation.
 *
 * It calculates the size of inbound and outbound buffers based on the
 * arguments in @u. It allocates the buffers from the teedev pool.
 *
 * Return: On success, returns 0. On error, returns < 0.
 */
int qcomtee_msg_buffers_alloc(struct qcomtee_object_invoke_ctx *oic,
			      struct qcomtee_arg *u)
{
	struct tee_context *ctx = oic->ctx;
	struct tee_shm *shm;
	size_t size;
	int i;

	/* Start offset in a message for buffer arguments. */
	size = qcomtee_msg_buffer_args(struct qcomtee_msg_object_invoke,
				       qcomtee_args_len(u));
	if (size > MAX_INBOUND_BUFFER_SIZE)
		return -EINVAL;

	/* Add size of IB arguments. */
	qcomtee_arg_for_each_input_buffer(i, u) {
		size = size_add(size, qcomtee_msg_offset_align(u[i].b.size));
		if (size > MAX_INBOUND_BUFFER_SIZE)
			return -EINVAL;
	}

	/* Add size of OB arguments. */
	qcomtee_arg_for_each_output_buffer(i, u) {
		size = size_add(size, qcomtee_msg_offset_align(u[i].b.size));
		if (size > MAX_INBOUND_BUFFER_SIZE)
			return -EINVAL;
	}

	shm = tee_shm_alloc_priv_buf(ctx, size);
	if (IS_ERR(shm))
		return PTR_ERR(shm);

	/* Allocate inbound buffer. */
	oic->in_shm = shm;
	shm = tee_shm_alloc_priv_buf(ctx, MAX_OUTBOUND_BUFFER_SIZE);
	if (IS_ERR(shm)) {
		tee_shm_free(oic->in_shm);

		return PTR_ERR(shm);
	}
	/* Allocate outbound buffer. */
	oic->out_shm = shm;

	oic->in_msg.addr = tee_shm_get_va(oic->in_shm, 0);
	oic->in_msg.size = tee_shm_get_size(oic->in_shm);
	oic->out_msg.addr = tee_shm_get_va(oic->out_shm, 0);
	oic->out_msg.size = tee_shm_get_size(oic->out_shm);
	/* QTEE assume unused buffers are zeroed. */
	memzero_explicit(oic->in_msg.addr, oic->in_msg.size);
	memzero_explicit(oic->out_msg.addr, oic->out_msg.size);

	return 0;
}

void qcomtee_msg_buffers_free(struct qcomtee_object_invoke_ctx *oic)
{
	tee_shm_free(oic->in_shm);
	tee_shm_free(oic->out_shm);
}

/* Dynamic shared memory pool based on tee_dyn_shm_alloc_helper(). */

static int qcomtee_shm_register(struct tee_context *ctx, struct tee_shm *shm,
				struct page **pages, size_t num_pages,
				unsigned long start)
{
	return qcom_tzmem_shm_bridge_create(shm->paddr, shm->size,
					    &shm->sec_world_id);
}

static int qcomtee_shm_unregister(struct tee_context *ctx, struct tee_shm *shm)
{
	qcom_tzmem_shm_bridge_delete(shm->sec_world_id);

	return 0;
}

/*
 * qseecom-region sub-allocator + DMA32 pool.
 *
 * Stock qseecomd allocates the RPMB listener buffer (0x6400, rounded to
 * 0x7000) from the qcom,qseecom carveout. The previous single-slot
 * qcomtee_big_alloc() could only serve one buffer at a time from the
 * region base, so a TA image load and an RPMB/compat buffer could never
 * coexist, and any second allocation failed with -EBUSY. It also aliased
 * the TA-staging mapping when both used rmem->base directly.
 *
 * This replaces it with a small page-granular sub-allocator over
 * qcomtee-region (resolved from DT at runtime, never a hard-coded
 * address). That carveout is distinct from qseecom-region, which
 * qseecom maps write-combine: the region is memremap()'d once (WB, matching the working
 * load path) and slices are handed out via a bitmap. Each slice gets its
 * own SHM-bridge handle so it can be freed independently, and TA staging
 * and listener buffers share the carveout without colliding.
 *
 * Small compat buffers (Goodix sendRequest memory objects, RPMB listener)
 * must also land below 4 GiB: the TA truncates the shared-buffer address
 * to 32 bits. Dynamic pages frequently land above 4 GiB on this platform,
 * which is why --mem-size 0x401000 (single qseecom-region slot) was needed
 * as a workaround. Prefer GFP_DMA32 contiguous allocations for those, so
 * more than one sub-4GiB buffer can exist at once and the workaround can
 * go away. When the carveout itself sits below 4 GiB, exact-0x7000 RPMB
 * requests are still carved from it to match stock; otherwise DMA32 is
 * used.
 */

static DEFINE_MUTEX(qcomtee_carve_lock);
static void *qcomtee_carve_va;
static phys_addr_t qcomtee_carve_phys;
static size_t qcomtee_carve_size;
static unsigned long *qcomtee_carve_map;
static unsigned int qcomtee_carve_npages;

/* Upper bound for automatic DMA32 service; larger requests go to carve. */
static unsigned long qcomtee_dma32_max = 0x80000;
module_param_named(dma32_max, qcomtee_dma32_max, ulong, 0644);
MODULE_PARM_DESC(dma32_max,
		 "Max shm size served from GFP_DMA32 (default 512 KiB)");

/* Carve exact-0x7000 RPMB-sized requests from qcomtee-region when low. */
static bool qcomtee_carve_for_7000 = true;
module_param_named(carve_for_7000, qcomtee_carve_for_7000, bool, 0644);
MODULE_PARM_DESC(carve_for_7000,
		 "Prefer qcomtee-region carveout for 0x7000 listener buffers");

static bool qcomtee_no_dma32;
module_param_named(no_dma32, qcomtee_no_dma32, bool, 0644);
MODULE_PARM_DESC(no_dma32, "Disable DMA32 path (experiment)");

static bool qcomtee_no_carve;
module_param_named(no_carve, qcomtee_no_carve, bool, 0644);
MODULE_PARM_DESC(no_carve, "Disable qcomtee-region carveout (experiment)");

static int qcomtee_carve_ensure_locked(void)
{
	struct reserved_mem *rmem;
	struct device_node *np;
	void *va;

	if (qcomtee_carve_va)
		return 0;

	np = of_find_node_by_path("/reserved-memory/qcomtee-region");
	if (!np)
		return -ENOMEM;
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem || !rmem->size)
		return -ENOMEM;

	va = memremap(rmem->base, rmem->size, MEMREMAP_WB);
	if (!va)
		return -ENOMEM;

	qcomtee_carve_map = kcalloc(BITS_TO_LONGS(rmem->size / PAGE_SIZE),
				    sizeof(unsigned long), GFP_KERNEL);
	if (!qcomtee_carve_map) {
		memunmap(va);
		return -ENOMEM;
	}

	qcomtee_carve_va = va;
	qcomtee_carve_phys = rmem->base;
	qcomtee_carve_size = rmem->size;
	qcomtee_carve_npages = rmem->size / PAGE_SIZE;
	pr_debug("carve ready phys=%pap size=%zx (%u pages)\n",
		 &qcomtee_carve_phys, qcomtee_carve_size,
		 qcomtee_carve_npages);
	return 0;
}

static void qcomtee_carve_cleanup(void)
{
	mutex_lock(&qcomtee_carve_lock);
	if (qcomtee_carve_va) {
		memunmap(qcomtee_carve_va);
		qcomtee_carve_va = NULL;
	}
	kfree(qcomtee_carve_map);
	qcomtee_carve_map = NULL;
	qcomtee_carve_phys = 0;
	qcomtee_carve_size = 0;
	qcomtee_carve_npages = 0;
	mutex_unlock(&qcomtee_carve_lock);
}

static int qcomtee_carve_alloc(struct tee_shm *shm, size_t size)
{
	unsigned int npages = PAGE_ALIGN(size) / PAGE_SIZE;
	unsigned long off;
	int ret;

	mutex_lock(&qcomtee_carve_lock);
	ret = qcomtee_carve_ensure_locked();
	if (ret) {
		mutex_unlock(&qcomtee_carve_lock);
		return ret;
	}
	if (qcomtee_no_carve) {
		mutex_unlock(&qcomtee_carve_lock);
		return -ENOMEM;
	}
	off = bitmap_find_next_zero_area(qcomtee_carve_map,
					 qcomtee_carve_npages, 0, npages, 0);
	if (off >= qcomtee_carve_npages) {
		mutex_unlock(&qcomtee_carve_lock);
		return -ENOMEM;
	}
	bitmap_set(qcomtee_carve_map, off, npages);
	mutex_unlock(&qcomtee_carve_lock);

	shm->kaddr = (u8 *)qcomtee_carve_va + off * PAGE_SIZE;
	shm->paddr = qcomtee_carve_phys + off * PAGE_SIZE;
	shm->size = npages * PAGE_SIZE;
	shm->pages = NULL;
	shm->num_pages = 0;
	memzero_explicit(shm->kaddr, shm->size);

	ret = qcom_tzmem_shm_bridge_create(shm->paddr, shm->size,
					   &shm->sec_world_id);
	if (ret) {
		mutex_lock(&qcomtee_carve_lock);
		bitmap_clear(qcomtee_carve_map, off, npages);
		mutex_unlock(&qcomtee_carve_lock);
		shm->kaddr = NULL;
		return ret;
	}

	pr_debug("shm carve size=%zx paddr=%pap (%s)\n", shm->size,
		 &shm->paddr,
		 (shm->paddr + shm->size <= 0x100000000ULL) ? "low" : "HIGH");
	return 0;
}

static bool qcomtee_carve_contains(struct tee_shm *shm)
{
	void *k = shm->kaddr;

	return k && qcomtee_carve_va &&
	       k >= qcomtee_carve_va &&
	       k < (void *)((u8 *)qcomtee_carve_va + qcomtee_carve_size);
}

static void qcomtee_carve_free(struct tee_shm *shm)
{
	unsigned long off = ((u8 *)shm->kaddr - (u8 *)qcomtee_carve_va) / PAGE_SIZE;
	unsigned int npages = shm->size / PAGE_SIZE;

	qcom_tzmem_shm_bridge_delete(shm->sec_world_id);
	memzero_explicit(shm->kaddr, shm->size);
	mutex_lock(&qcomtee_carve_lock);
	bitmap_clear(qcomtee_carve_map, off, npages);
	mutex_unlock(&qcomtee_carve_lock);
	shm->kaddr = NULL;
}

/* Contiguous sub-4GiB allocation, bridged like the dynamic path. */
static int qcomtee_dma32_alloc(struct tee_shm *shm, size_t size)
{
	size_t aligned = PAGE_ALIGN(size);
	size_t nr_pages = aligned / PAGE_SIZE;
	struct page **pages;
	unsigned int i;
	void *kaddr;
	int ret;

	if (!nr_pages || qcomtee_no_dma32)
		return -ENOMEM;

	kaddr = alloc_pages_exact(aligned, GFP_KERNEL | GFP_DMA32 | __GFP_ZERO);
	if (!kaddr)
		return -ENOMEM;

	shm->kaddr = kaddr;
	shm->paddr = virt_to_phys(kaddr);
	shm->size = aligned;

	if (shm->paddr + shm->size > 0x100000000ULL) {
		/* Paranoia: DMA32 must never hand out a high buffer. */
		pr_warn("shm dma32 HIGH paddr=%pap size=%zx, rejecting\n",
			&shm->paddr, shm->size);
		free_pages_exact(kaddr, aligned);
		shm->kaddr = NULL;
		return -ENOMEM;
	}

	pages = kcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages) {
		free_pages_exact(kaddr, aligned);
		shm->kaddr = NULL;
		return -ENOMEM;
	}
	for (i = 0; i < nr_pages; i++)
		pages[i] = virt_to_page((u8 *)kaddr + i * PAGE_SIZE);
	shm->pages = pages;
	shm->num_pages = nr_pages;

	ret = qcom_tzmem_shm_bridge_create(shm->paddr, shm->size,
					   &shm->sec_world_id);
	if (ret) {
		kfree(pages);
		shm->pages = NULL;
		free_pages_exact(kaddr, aligned);
		shm->kaddr = NULL;
		return ret;
	}

	pr_debug("shm dma32 size=%zx paddr=%pap\n", shm->size, &shm->paddr);
	return 0;
}

static int pool_op_alloc(struct tee_shm_pool *pool, struct tee_shm *shm,
			 size_t size, size_t align)
{
	size_t aligned = PAGE_ALIGN(size);
	int ret;

	if (!aligned)
		return -EINVAL;

	/* Large images (11 MiB TA) cannot come from the buddy allocator. */
	if (aligned > (PAGE_SIZE << MAX_PAGE_ORDER))
		return qcomtee_carve_alloc(shm, aligned);

	/* Stock-shaped RPMB listener: prefer the region carveout when low. */
	if (aligned == 0x7000 && qcomtee_carve_for_7000 && !qcomtee_no_carve) {
		mutex_lock(&qcomtee_carve_lock);
		ret = qcomtee_carve_ensure_locked();
		if (!ret && qcomtee_carve_phys + qcomtee_carve_size <= 0x100000000ULL) {
			mutex_unlock(&qcomtee_carve_lock);
			if (!qcomtee_carve_alloc(shm, aligned))
				return 0;
		} else {
			mutex_unlock(&qcomtee_carve_lock);
		}
		/* Fall through to DMA32 on high carveouts or exhaustion. */
	}

	/* Ordinary compat buffers: sub-4GiB first, no single-slot limit. */
	if (aligned <= qcomtee_dma32_max) {
		if (!qcomtee_dma32_alloc(shm, aligned))
			return 0;
		/* Fall through: DMA32 exhausted, try carve if low. */
		mutex_lock(&qcomtee_carve_lock);
		ret = qcomtee_carve_ensure_locked();
		if (!ret && qcomtee_carve_phys + qcomtee_carve_size <= 0x100000000ULL) {
			mutex_unlock(&qcomtee_carve_lock);
			if (!qcomtee_carve_alloc(shm, aligned))
				return 0;
		} else {
			mutex_unlock(&qcomtee_carve_lock);
		}
	} else {
		/* Bigger than dma32_max but buddy-capable: try carve first
		 * (still low on typical boots), then DMA32, then dynamic. */
		if (!qcomtee_carve_alloc(shm, aligned))
			return 0;
		if (!qcomtee_dma32_alloc(shm, aligned))
			return 0;
	}

	ret = tee_dyn_shm_alloc_helper(shm, aligned, align,
				       qcomtee_shm_register);
	if (!ret && shm->paddr + shm->size > 0x100000000ULL)
		pr_warn("shm dyn HIGH size=%zx paddr=%pap (TA will truncate)\n",
			shm->size, &shm->paddr);
	return ret;
}

static void pool_op_free(struct tee_shm_pool *pool, struct tee_shm *shm)
{
	if (qcomtee_carve_contains(shm)) {
		qcomtee_carve_free(shm);
		return;
	}

	tee_dyn_shm_free_helper(shm, qcomtee_shm_unregister);
}

static void pool_op_destroy_pool(struct tee_shm_pool *pool)
{
	qcomtee_carve_cleanup();
	kfree(pool);
}

static const struct tee_shm_pool_ops pool_ops = {
	.alloc = pool_op_alloc,
	.free = pool_op_free,
	.destroy_pool = pool_op_destroy_pool,
};

struct tee_shm_pool *qcomtee_shm_pool_alloc(void)
{
	struct tee_shm_pool *pool;

	pool = kzalloc_obj(*pool);
	if (!pool)
		return ERR_PTR(-ENOMEM);

	pool->ops = &pool_ops;

	return pool;
}
