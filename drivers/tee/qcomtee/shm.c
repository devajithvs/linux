// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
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

/* Large TZ-memory objects are 4 MiB aligned and stay below 4 GiB for QTEE. */
#define QCOMTEE_TZMEM_ALIGN	SZ_4M

struct qcomtee_tzmem_alloc {
	struct list_head list;
	struct tee_shm *shm;
	struct qcom_tzmem_pool *pool;
	void *base;
};

struct qcomtee_shm_pool {
	struct tee_shm_pool pool;
	struct mutex lock;
	struct list_head tzmem_allocs;
};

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

static int qcomtee_tzmem_pool_alloc(struct qcomtee_shm_pool *qpool,
				    struct tee_shm *shm, size_t size)
{
	struct qcom_tzmem_pool_config config = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct qcomtee_tzmem_alloc *alloc;
	struct qcom_tzmem_pool *tzpool;
	phys_addr_t paddr, aligned_paddr;
	size_t region_len, pool_size, delta;
	void *base;
	int ret;

	if (!size || size > SIZE_MAX - QCOMTEE_TZMEM_ALIGN)
		return -EINVAL;
	region_len = ALIGN(size, QCOMTEE_TZMEM_ALIGN);
	if (region_len < size || region_len > SIZE_MAX - QCOMTEE_TZMEM_ALIGN)
		return -EINVAL;
	pool_size = region_len + QCOMTEE_TZMEM_ALIGN;

	config.initial_size = pool_size;
	config.max_size = pool_size;
	tzpool = qcom_tzmem_pool_new(&config);
	if (IS_ERR(tzpool))
		return PTR_ERR(tzpool);

	base = qcom_tzmem_alloc(tzpool, pool_size, GFP_KERNEL);
	if (!base) {
		ret = -ENOMEM;
		goto err_pool;
	}

	paddr = qcom_tzmem_to_phys(base);
	aligned_paddr = ALIGN(paddr, QCOMTEE_TZMEM_ALIGN);
	delta = aligned_paddr - paddr;
	if (delta + region_len > pool_size ||
	    aligned_paddr + region_len > (u64)SZ_4G) {
		ret = -ERANGE;
		goto err_free;
	}

	alloc = kzalloc_obj(*alloc);
	if (!alloc) {
		ret = -ENOMEM;
		goto err_free;
	}
	alloc->shm = shm;
	alloc->pool = tzpool;
	alloc->base = base;
	shm->kaddr = (u8 *)base + delta;
	shm->paddr = aligned_paddr;
	shm->size = region_len;

	mutex_lock(&qpool->lock);
	list_add_tail(&alloc->list, &qpool->tzmem_allocs);
	mutex_unlock(&qpool->lock);

	pr_info("shm %d: tzmem pool %zu B, region %#llx..%#llx (%zu B)\n",
		shm->id, pool_size, (u64)shm->paddr,
		(u64)(shm->paddr + region_len - 1), region_len);
	return 0;

err_free:
	qcom_tzmem_free(base);
err_pool:
	qcom_tzmem_pool_free(tzpool);
	return ret;
}

static int pool_op_alloc(struct tee_shm_pool *pool, struct tee_shm *shm,
			 size_t size, size_t align)
{
	struct qcomtee_shm_pool *qpool =
		container_of(pool, struct qcomtee_shm_pool, pool);

	if (shm->flags & TEE_SHM_TZMEM)
		return qcomtee_tzmem_pool_alloc(qpool, shm, size);

	return tee_dyn_shm_alloc_helper(shm, size, align, qcomtee_shm_register);
}

static void pool_op_free(struct tee_shm_pool *pool, struct tee_shm *shm)
{
	struct qcomtee_shm_pool *qpool =
		container_of(pool, struct qcomtee_shm_pool, pool);
	struct qcomtee_tzmem_alloc *alloc, *tmp;
	bool found = false;

	if (!(shm->flags & TEE_SHM_TZMEM)) {
		tee_dyn_shm_free_helper(shm, qcomtee_shm_unregister);
		return;
	}

	mutex_lock(&qpool->lock);
	list_for_each_entry_safe(alloc, tmp, &qpool->tzmem_allocs, list) {
		if (alloc->shm == shm) {
			list_del(&alloc->list);
			found = true;
			break;
		}
	}
	mutex_unlock(&qpool->lock);
	if (!found) {
		WARN_ON_ONCE(1);
		return;
	}

	qcom_tzmem_free(alloc->base);
	qcom_tzmem_pool_free(alloc->pool);
	kfree(alloc);
}

static void pool_op_destroy_pool(struct tee_shm_pool *pool)
{
	struct qcomtee_shm_pool *qpool =
		container_of(pool, struct qcomtee_shm_pool, pool);

	WARN_ON_ONCE(!list_empty(&qpool->tzmem_allocs));
	kfree(qpool);
}

static const struct tee_shm_pool_ops pool_ops = {
	.alloc = pool_op_alloc,
	.free = pool_op_free,
	.destroy_pool = pool_op_destroy_pool,
};

struct tee_shm_pool *qcomtee_shm_pool_alloc(void)
{
	struct qcomtee_shm_pool *qpool;

	qpool = kzalloc_obj(*qpool);
	if (!qpool)
		return ERR_PTR(-ENOMEM);

	mutex_init(&qpool->lock);
	INIT_LIST_HEAD(&qpool->tzmem_allocs);
	qpool->pool.ops = &pool_ops;

	return &qpool->pool;
}
