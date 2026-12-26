// SPDX-License-Identifier: GPL-2.0
/*
 * Imagination PowerVR D5500 (PVDEC) 40-bit two-level MMU.
 */
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/mm.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include "pvdec.h"

static struct gen_pool *pvdec_create_va_pool(u32 base, u32 size)
{
	struct gen_pool *pool;
	int ret;

	pool = gen_pool_create(PVDEC_MMU_PAGE_SHIFT, -1);
	if (!pool)
		return NULL;

	ret = gen_pool_add(pool, base, size, -1);
	if (ret) {
		gen_pool_destroy(pool);
		return NULL;
	}

	return pool;
}

struct pvdec_mmu_ctx *pvdec_mmu_create(struct pvdec_dev *pvdec, bool with_pools)
{
	struct pvdec_mmu_ctx *mmu;

	mmu = kzalloc_obj(*mmu);
	if (!mmu)
		return NULL;

	mmu->dev = pvdec;
	mutex_init(&mmu->lock);

	mmu->pd_vaddr = dma_alloc_coherent(pvdec->dev, PVDEC_MMU_PAGE_SIZE,
					   &mmu->pd_dma, GFP_KERNEL);
	if (!mmu->pd_vaddr)
		goto err_free;

	mmu->ptd = (u32)(mmu->pd_dma >> pvdec->props.mmu_shift);

	if (with_pools) {
		mmu->img_pool = pvdec_create_va_pool(PVDEC_VA_IMG_BASE,
						     PVDEC_VA_IMG_SIZE);
		mmu->bs_pool = pvdec_create_va_pool(PVDEC_VA_BS_BASE,
						    PVDEC_VA_BS_SIZE);
		mmu->stream_pool = pvdec_create_va_pool(PVDEC_VA_STREAM_BASE,
							PVDEC_VA_STREAM_SIZE);
		if (!mmu->img_pool || !mmu->bs_pool || !mmu->stream_pool)
			goto err_pools;
	}

	return mmu;

err_pools:
	if (mmu->stream_pool)
		gen_pool_destroy(mmu->stream_pool);
	if (mmu->bs_pool)
		gen_pool_destroy(mmu->bs_pool);
	if (mmu->img_pool)
		gen_pool_destroy(mmu->img_pool);
	dma_free_coherent(pvdec->dev, PVDEC_MMU_PAGE_SIZE,
			  mmu->pd_vaddr, mmu->pd_dma);
err_free:
	mutex_destroy(&mmu->lock);
	kfree(mmu);
	return NULL;
}

void pvdec_mmu_destroy(struct pvdec_mmu_ctx *mmu)
{
	int i;

	if (!mmu)
		return;

	for (i = 0; i < PVDEC_MMU_NUM_PDE; i++) {
		if (mmu->pt_vaddr[i]) {
			dma_free_coherent(mmu->dev->dev, PVDEC_MMU_PAGE_SIZE,
					  mmu->pt_vaddr[i], mmu->pt_dma[i]);
			mmu->pt_vaddr[i] = NULL;
		}
	}

	if (mmu->stream_pool)
		gen_pool_destroy(mmu->stream_pool);
	if (mmu->bs_pool)
		gen_pool_destroy(mmu->bs_pool);
	if (mmu->img_pool)
		gen_pool_destroy(mmu->img_pool);

	if (mmu->pd_vaddr)
		dma_free_coherent(mmu->dev->dev, PVDEC_MMU_PAGE_SIZE,
				  mmu->pd_vaddr, mmu->pd_dma);
	mutex_destroy(&mmu->lock);
	kfree(mmu);
}

static int pvdec_mmu_map_one_locked(struct pvdec_mmu_ctx *mmu, u32 dev_va,
				    dma_addr_t phys_addr, u32 flags)
{
	u32 dir_idx = FIELD_GET(PVDEC_MMU_DIR_IDX_MASK, dev_va);
	u32 pg_idx = FIELD_GET(PVDEC_MMU_PG_IDX_MASK, dev_va);
	u8 shift = mmu->dev->props.mmu_shift;

	if (!mmu->pt_vaddr[dir_idx]) {
		mmu->pt_vaddr[dir_idx] = dma_alloc_coherent(mmu->dev->dev,
							    PVDEC_MMU_PAGE_SIZE,
							    &mmu->pt_dma[dir_idx],
							    GFP_KERNEL);
		if (!mmu->pt_vaddr[dir_idx])
			return -ENOMEM;

		/* Ensure zeroed page table is visible before publishing PDE */
		dma_wmb();
		mmu->pd_vaddr[dir_idx] =
			(u32)(mmu->pt_dma[dir_idx] >> shift) | PVDEC_MMU_FLAG_VALID;
	}

	mmu->pt_vaddr[dir_idx][pg_idx] =
		(u32)(phys_addr >> shift) | flags | PVDEC_MMU_FLAG_VALID;

	return 0;
}

static void pvdec_mmu_unmap_one_locked(struct pvdec_mmu_ctx *mmu, u32 dev_va)
{
	u32 dir_idx = FIELD_GET(PVDEC_MMU_DIR_IDX_MASK, dev_va);
	u32 pg_idx = FIELD_GET(PVDEC_MMU_PG_IDX_MASK, dev_va);

	if (!mmu->pt_vaddr[dir_idx])
		return;

	mmu->pt_vaddr[dir_idx][pg_idx] = 0;
}

static int pvdec_mmu_map_contig(struct pvdec_mmu_ctx *mmu, u32 dev_va,
				dma_addr_t dma_addr, size_t size, u32 flags)
{
	size_t num_pages = DIV_ROUND_UP(size, PVDEC_MMU_PAGE_SIZE);
	size_t i;
	int ret = 0;

	guard(mutex)(&mmu->lock);
	for (i = 0; i < num_pages; i++) {
		ret = pvdec_mmu_map_one_locked(mmu,
					       dev_va + i * PVDEC_MMU_PAGE_SIZE,
					       dma_addr + i * PVDEC_MMU_PAGE_SIZE,
					       flags);
		if (ret) {
			while (i--)
				pvdec_mmu_unmap_one_locked(mmu,
							   dev_va + i * PVDEC_MMU_PAGE_SIZE);
			break;
		}
	}
	/* Ensure PTE/PDE updates are visible to hardware MMU table walker */
	dma_wmb();
	return ret;
}

int pvdec_mmu_map_sg(struct pvdec_mmu_ctx *mmu, u32 dev_va,
		     struct sg_table *sgt, size_t size, u32 flags)
{
	struct scatterlist *sg;
	size_t num_pages = DIV_ROUND_UP(size, PVDEC_MMU_PAGE_SIZE);
	size_t mapped = 0;
	unsigned int i;
	int ret = 0;

	guard(mutex)(&mmu->lock);
	for_each_sgtable_dma_sg(sgt, sg, i) {
		dma_addr_t addr = sg_dma_address(sg);
		size_t sg_len = sg_dma_len(sg);
		size_t aligned_len, off;

		if (!IS_ALIGNED(addr, PVDEC_MMU_PAGE_SIZE)) {
			ret = -EINVAL;
			goto err_unmap;
		}
		if (mapped + DIV_ROUND_UP(sg_len, PVDEC_MMU_PAGE_SIZE) < num_pages &&
		    !IS_ALIGNED(sg_len, PVDEC_MMU_PAGE_SIZE)) {
			ret = -EINVAL;
			goto err_unmap;
		}
		aligned_len = ALIGN(sg_len, PVDEC_MMU_PAGE_SIZE);

		for (off = 0; off < aligned_len && mapped < num_pages;
		     off += PVDEC_MMU_PAGE_SIZE) {
			ret = pvdec_mmu_map_one_locked(mmu,
						       dev_va + mapped * PVDEC_MMU_PAGE_SIZE,
						       addr + off, flags);
			if (ret)
				goto err_unmap;
			mapped++;
		}
		if (mapped >= num_pages)
			break;
	}
	if (mapped < num_pages) {
		ret = -EINVAL;
		goto err_unmap;
	}
	/* Ensure PTE/PDE updates are visible to hardware MMU table walker */
	dma_wmb();
	return 0;

err_unmap:
	while (mapped--)
		pvdec_mmu_unmap_one_locked(mmu,
					   dev_va + mapped * PVDEC_MMU_PAGE_SIZE);
	/* Ensure cleared PTEs are visible to hardware MMU table walker */
	dma_wmb();
	return ret;
}

void pvdec_mmu_unmap(struct pvdec_mmu_ctx *mmu, u32 dev_va, size_t size)
{
	size_t num_pages = DIV_ROUND_UP(size, PVDEC_MMU_PAGE_SIZE);
	size_t i;

	guard(mutex)(&mmu->lock);
	for (i = 0; i < num_pages; i++)
		pvdec_mmu_unmap_one_locked(mmu,
					   dev_va + i * PVDEC_MMU_PAGE_SIZE);
	/* Ensure cleared PTEs are visible to hardware MMU table walker */
	dma_wmb();
}

int pvdec_buf_alloc_coherent(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
			     size_t size, struct pvdec_dma_buf *buf)
{
	size_t aligned = PAGE_ALIGN(size);
	unsigned long va;
	int ret;

	memset(buf, 0, sizeof(*buf));
	buf->vaddr = dma_alloc_coherent(mmu->dev->dev, aligned,
					&buf->dma_addr, GFP_KERNEL);
	if (!buf->vaddr)
		return -ENOMEM;

	va = gen_pool_alloc(pool, aligned);
	if (!va) {
		ret = -ENOMEM;
		goto err_free_dma;
	}

	ret = pvdec_mmu_map_contig(mmu, (u32)va, buf->dma_addr, aligned, 0);
	if (ret)
		goto err_free_va;

	buf->dev_va = (u32)va;
	buf->size = aligned;
	return 0;

err_free_va:
	gen_pool_free(pool, va, aligned);
err_free_dma:
	dma_free_coherent(mmu->dev->dev, aligned, buf->vaddr, buf->dma_addr);
	memset(buf, 0, sizeof(*buf));
	return ret;
}

void pvdec_buf_free_coherent(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
			     struct pvdec_dma_buf *buf)
{
	if (!buf->vaddr)
		return;

	pvdec_mmu_unmap(mmu, buf->dev_va, buf->size);
	gen_pool_free(pool, buf->dev_va, buf->size);
	dma_free_coherent(mmu->dev->dev, buf->size, buf->vaddr, buf->dma_addr);
	memset(buf, 0, sizeof(*buf));
}

/*
 * Non-contiguous SG page buffer mapped into a PVDEC MMU pool (no CPU vmap).
 * Used for large hardware-only per-buffer allocations (mb_param, genc_frag).
 */
int pvdec_buf_alloc_sg(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
		       size_t size, struct pvdec_dma_buf *buf)
{
	struct pvdec_dev *pvdec = mmu->dev;
	unsigned long va;
	int ret;

	ret = pvdec_buf_alloc_pages(pvdec, size, buf, false);
	if (ret)
		return ret;

	va = gen_pool_alloc(pool, buf->size);
	if (!va) {
		ret = -ENOMEM;
		goto err_free_pages;
	}

	ret = pvdec_mmu_map_sg(mmu, (u32)va, buf->sgt, buf->size, 0);
	if (ret)
		goto err_free_va;

	buf->dev_va = (u32)va;
	return 0;

err_free_va:
	gen_pool_free(pool, va, buf->size);
err_free_pages:
	pvdec_buf_free_pages(pvdec, buf);
	return ret;
}

void pvdec_buf_free_sg(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
		       struct pvdec_dma_buf *buf)
{
	if (!buf->sgt)
		return;

	pvdec_mmu_unmap(mmu, buf->dev_va, buf->size);
	gen_pool_free(pool, buf->dev_va, buf->size);
	pvdec_buf_free_pages(mmu->dev, buf);
}

int pvdec_buf_ensure_sg(struct pvdec_ctx *ctx, struct gen_pool *pool,
			struct pvdec_dma_buf *buf, size_t size)
{
	int ret;

	if (buf->sgt && buf->size >= size)
		return 0;

	if (buf->sgt) {
		pvdec_buf_free_sg(ctx->mmu, pool, buf);
		atomic_set(&ctx->mmu_dirty, 1);
	}

	ret = pvdec_buf_alloc_sg(ctx->mmu, pool, size, buf);
	if (!ret)
		atomic_set(&ctx->mmu_dirty, 1);
	return ret;
}

/*
 * Non-contiguous SG page buffer for large buffers (firmware, rendec, VLC).
 */
int pvdec_buf_alloc_pages(struct pvdec_dev *pvdec, size_t size,
			  struct pvdec_dma_buf *buf, bool map_cpu)
{
	size_t aligned = PAGE_ALIGN(size);
	struct sg_table *sgt;

	memset(buf, 0, sizeof(*buf));
	sgt = dma_alloc_noncontiguous(pvdec->dev, aligned, DMA_BIDIRECTIONAL,
				      GFP_KERNEL | __GFP_ZERO, 0);
	if (!sgt)
		return -ENOMEM;

	if (map_cpu) {
		buf->vaddr = dma_vmap_noncontiguous(pvdec->dev, aligned, sgt);
		if (!buf->vaddr) {
			dma_free_noncontiguous(pvdec->dev, aligned, sgt,
					       DMA_BIDIRECTIONAL);
			return -ENOMEM;
		}
	}

	buf->sgt = sgt;
	buf->size = aligned;
	return 0;
}

void pvdec_buf_free_pages(struct pvdec_dev *pvdec, struct pvdec_dma_buf *buf)
{
	if (!buf->sgt)
		return;

	if (buf->vaddr)
		dma_vunmap_noncontiguous(pvdec->dev, buf->vaddr);

	dma_free_noncontiguous(pvdec->dev, buf->size, buf->sgt,
			       DMA_BIDIRECTIONAL);
	memset(buf, 0, sizeof(*buf));
}

int pvdec_mmu_map_shared(struct pvdec_mmu_ctx *mmu)
{
	struct pvdec_dev *pvdec = mmu->dev;
	const struct {
		u32 va;
		struct pvdec_dma_buf *buf;
		u32 flags;
	} maps[] = {
		{ PVDEC_VA_FW_BASE, &pvdec->fw_buf, PVDEC_MMU_FLAG_RO },
		{ PVDEC_VA_RENDEC_BASE, &pvdec->rendec_buf, 0 },
		{ PVDEC_VA_H264_VLC_BASE, &pvdec->h264_vlc_buf, PVDEC_MMU_FLAG_RO },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(maps); i++) {
		ret = pvdec_mmu_map_sg(mmu, maps[i].va, maps[i].buf->sgt,
				       maps[i].buf->size, maps[i].flags);
		if (ret)
			goto err_unmap;
	}

	return 0;

err_unmap:
	while (i--)
		pvdec_mmu_unmap(mmu, maps[i].va, maps[i].buf->size);
	return ret;
}
