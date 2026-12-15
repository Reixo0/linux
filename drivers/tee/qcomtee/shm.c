// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/cma.h>
#include <linux/dma-map-ops.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/mm.h>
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
#define MAX_INBOUND_BUFFER_SIZE SZ_4M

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
 * QTEE takes a memory object as one physical range, so a trusted app ELF
 * (the Goodix fingerprint TA is about 14 MiB) must be physically
 * contiguous. Buffers above the page allocator's largest order come from
 * the default CMA area instead of alloc_pages_exact().
 */
static bool qcomtee_shm_needs_cma(size_t size)
{
	return size > (PAGE_SIZE << MAX_PAGE_ORDER);
}

/*
 * CMA only lends its pages to movable allocations, but some of them stay
 * unmovable in practice (e.g. file pages a container maps shared by many
 * processes), and then a 14 MiB cma_alloc() fails with -EBUSY until they go
 * away. Take one block at boot, while the area is still clean, and reuse it
 * for every TA load; a second concurrent load or a larger buffer still goes
 * to cma_alloc().
 */
#define QCOMTEE_TA_RESERVE_PAGES (SZ_16M >> PAGE_SHIFT)
static struct page *qcomtee_ta_reserve;
static unsigned long qcomtee_ta_reserve_busy;

static void qcomtee_ta_reserve_init(void)
{
	struct cma *cma = dev_get_cma_area(NULL);

	if (cma && !qcomtee_ta_reserve)
		qcomtee_ta_reserve = cma_alloc(cma, QCOMTEE_TA_RESERVE_PAGES, 0,
					       true);
	if (!qcomtee_ta_reserve)
		pr_warn("no boot-time TA buffer; TA loads use CMA directly\n");
}

static bool qcomtee_is_ta_reserve(struct page *page)
{
	return qcomtee_ta_reserve && page == qcomtee_ta_reserve;
}

static int qcomtee_shm_alloc_cma(struct tee_shm *shm, size_t size)
{
	size_t nr_pages = DIV_ROUND_UP(size, PAGE_SIZE);
	struct cma *cma = dev_get_cma_area(NULL);
	struct page *page = NULL, **pages;
	size_t i;
	int rc;

	if (qcomtee_ta_reserve && nr_pages <= QCOMTEE_TA_RESERVE_PAGES &&
	    !test_and_set_bit(0, &qcomtee_ta_reserve_busy))
		page = qcomtee_ta_reserve;

	if (!page) {
		if (!cma)
			return -ENOMEM;
		page = cma_alloc(cma, nr_pages, 0, false);
		if (!page)
			return -ENOMEM;
	}

	pages = kcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages) {
		rc = -ENOMEM;
		goto err_release;
	}

	for (i = 0; i < nr_pages; i++)
		pages[i] = page + i;

	shm->kaddr = page_address(page);
	memset(shm->kaddr, 0, nr_pages * PAGE_SIZE);
	shm->paddr = page_to_phys(page);
	shm->size = nr_pages * PAGE_SIZE;
	shm->pages = pages;
	shm->num_pages = nr_pages;

	rc = qcomtee_shm_register(shm->ctx, shm, pages, nr_pages,
				  (unsigned long)shm->kaddr);
	if (rc)
		goto err_kfree;

	return 0;

err_kfree:
	kfree(pages);
	shm->pages = NULL;
	shm->kaddr = NULL;
err_release:
	if (qcomtee_is_ta_reserve(page))
		clear_bit(0, &qcomtee_ta_reserve_busy);
	else
		cma_release(cma, page, nr_pages);
	return rc;
}

static void qcomtee_shm_free_cma(struct tee_shm *shm)
{
	struct page *page = virt_to_page(shm->kaddr);

	qcomtee_shm_unregister(shm->ctx, shm);
	if (qcomtee_is_ta_reserve(page))
		clear_bit(0, &qcomtee_ta_reserve_busy);
	else
		cma_release(dev_get_cma_area(NULL), page, shm->num_pages);
	shm->kaddr = NULL;
	kfree(shm->pages);
	shm->pages = NULL;
}

static int pool_op_alloc(struct tee_shm_pool *pool, struct tee_shm *shm,
			 size_t size, size_t align)
{
	if (qcomtee_shm_needs_cma(size))
		return qcomtee_shm_alloc_cma(shm, size);

	return tee_dyn_shm_alloc_helper(shm, size, align, qcomtee_shm_register);
}

static void pool_op_free(struct tee_shm_pool *pool, struct tee_shm *shm)
{
	if (qcomtee_shm_needs_cma(shm->size)) {
		qcomtee_shm_free_cma(shm);
		return;
	}

	tee_dyn_shm_free_helper(shm, qcomtee_shm_unregister);
}

static void pool_op_destroy_pool(struct tee_shm_pool *pool)
{
	if (qcomtee_ta_reserve) {
		cma_release(dev_get_cma_area(NULL), qcomtee_ta_reserve,
			    QCOMTEE_TA_RESERVE_PAGES);
		qcomtee_ta_reserve = NULL;
	}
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
	qcomtee_ta_reserve_init();

	return pool;
}
