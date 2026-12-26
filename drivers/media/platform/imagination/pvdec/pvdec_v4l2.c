// SPDX-License-Identifier: GPL-2.0
/*
 * Imagination PowerVR D5500 (PVDEC) V4L2 Video Decoder Driver
 */
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-sg.h>

#include "pvdec.h"

#define PVDEC_WATCHDOG_MS		2000
#define PVDEC_AUTOSUSPEND_MS		2000
#define PVDEC_DEFAULT_WIDTH		1280
#define PVDEC_DEFAULT_HEIGHT		720
#define PVDEC_DEFAULT_BS_SIZE		SZ_2M
#define PVDEC_MAX_BS_SIZE		SZ_32M

struct pvdec_fmt_desc {
	u32 fourcc;
	u8 num_planes;
	u8 chroma_idc;
	u8 bit_depth;
	bool is_jpeg_only;
};

static const u32 pvdec_coded_fmts[] = {
	V4L2_PIX_FMT_H264_SLICE,
	V4L2_PIX_FMT_HEVC_SLICE,
	V4L2_PIX_FMT_MJPEG,
};

static enum pvdec_node_type pvdec_fmt_node_type(u32 fourcc)
{
	return (fourcc == V4L2_PIX_FMT_MJPEG) ?
	       PVDEC_NODE_JPEG : PVDEC_NODE_STATELESS;
}

static const struct pvdec_fmt_desc pvdec_raw_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.num_planes = 1,
		.chroma_idc = 1,
		.bit_depth = 8,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21,
		.num_planes = 1,
		.chroma_idc = 1,
		.bit_depth = 8,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.num_planes = 1,
		.chroma_idc = 1,
		.bit_depth = 10,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.num_planes = 1,
		.chroma_idc = 2,
		.bit_depth = 8,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV61,
		.num_planes = 1,
		.chroma_idc = 2,
		.bit_depth = 8,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV420M,
		.num_planes = 3,
		.chroma_idc = 1,
		.bit_depth = 8,
		.is_jpeg_only = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV422M,
		.num_planes = 3,
		.chroma_idc = 2,
		.bit_depth = 8,
		.is_jpeg_only = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV444M,
		.num_planes = 3,
		.chroma_idc = 3,
		.bit_depth = 8,
		.is_jpeg_only = true,
	},
};

static const struct pvdec_fmt_desc *pvdec_find_raw_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pvdec_raw_fmts); i++) {
		if (pvdec_raw_fmts[i].fourcc == fourcc)
			return &pvdec_raw_fmts[i];
	}
	return NULL;
}

static const struct pvdec_codec_ops *pvdec_get_codec_ops(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264_SLICE:
		return &pvdec_h264_ops;
	case V4L2_PIX_FMT_HEVC_SLICE:
		return &pvdec_hevc_ops;
	case V4L2_PIX_FMT_MJPEG:
		return &pvdec_jpeg_ops;
	default:
		return NULL;
	}
}

static void pvdec_copy_colorspace(struct v4l2_pix_format_mplane *dst,
				  const struct v4l2_pix_format_mplane *src)
{
	dst->colorspace = src->colorspace;
	dst->ycbcr_enc = src->ycbcr_enc;
	dst->quantization = src->quantization;
	dst->xfer_func = src->xfer_func;
}

static void pvdec_fill_coded_fmt(struct pvdec_dev *pvdec,
				 struct v4l2_pix_format_mplane *f, u32 fourcc,
				 u32 w, u32 h)
{
	u32 max_w = (fourcc == V4L2_PIX_FMT_HEVC_SLICE) ?
		    pvdec->props.hevc_max_width : pvdec->props.max_width;
	u32 max_h = (fourcc == V4L2_PIX_FMT_HEVC_SLICE) ?
		    pvdec->props.hevc_max_height : pvdec->props.max_height;

	w = ALIGN(clamp_t(u32, w, PVDEC_MIN_WIDTH, max_w), 2);
	h = ALIGN(clamp_t(u32, h, PVDEC_MIN_HEIGHT, max_h), 2);

	f->pixelformat = fourcc;
	f->width = w;
	f->height = h;
	if (f->field != V4L2_FIELD_INTERLACED ||
	    fourcc != V4L2_PIX_FMT_H264_SLICE)
		f->field = V4L2_FIELD_NONE;
	f->num_planes = 1;
	f->plane_fmt[0].bytesperline = 0;
	if (f->plane_fmt[0].sizeimage < SZ_64K)
		f->plane_fmt[0].sizeimage = clamp_t(u32, w * h,
						    PVDEC_DEFAULT_BS_SIZE,
						    PVDEC_MAX_BS_SIZE);
	else if (f->plane_fmt[0].sizeimage > PVDEC_MAX_BS_SIZE)
		f->plane_fmt[0].sizeimage = PVDEC_MAX_BS_SIZE;
	if (fourcc == V4L2_PIX_FMT_MJPEG) {
		f->colorspace = V4L2_COLORSPACE_SRGB;
		f->ycbcr_enc = V4L2_YCBCR_ENC_601;
		f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		f->xfer_func = V4L2_XFER_FUNC_SRGB;
	} else if (!f->colorspace) {
		f->colorspace = V4L2_COLORSPACE_REC709;
	}
}

static void pvdec_fill_raw_fmt(struct pvdec_dev *pvdec,
			       struct v4l2_pix_format_mplane *f, u32 fourcc,
			       u32 w, u32 h)
{
	const struct pvdec_fmt_desc *desc = pvdec_find_raw_fmt(fourcc);
	u32 max_w, max_h, bpp, stride, y_size, c_size;

	if (!desc)
		desc = &pvdec_raw_fmts[0];

	max_w = desc->is_jpeg_only ? pvdec->props.max_width :
		pvdec->props.hevc_max_width;
	max_h = desc->is_jpeg_only ? pvdec->props.max_height :
		pvdec->props.hevc_max_height;
	bpp = (desc->bit_depth > 8) ? 2 : 1;

	w = ALIGN(clamp_t(u32, w, PVDEC_MIN_WIDTH, max_w), 16);
	h = ALIGN(clamp_t(u32, h, PVDEC_MIN_HEIGHT, max_h), 16);
	stride = ALIGN(w * bpp, PVDEC_HW_ALIGN);

	f->pixelformat = desc->fourcc;
	f->width = w;
	f->height = h;
	if (f->field != V4L2_FIELD_INTERLACED)
		f->field = V4L2_FIELD_NONE;
	f->num_planes = desc->num_planes;

	y_size = ALIGN(stride * h, PVDEC_HW_ALIGN);
	c_size = (desc->chroma_idc >= 2) ?
		 ALIGN(stride * h, PVDEC_HW_ALIGN) :
		 ALIGN(stride * (h / 2), PVDEC_HW_ALIGN);

	if (desc->num_planes == 1) {
		f->plane_fmt[0].bytesperline = stride;
		f->plane_fmt[0].sizeimage = y_size + c_size;
	} else {
		/*
		 * D5500 JPEG hardware writes U/V planes at the full luma row
		 * stride; smaller chroma strides cause MMU write page faults.
		 */
		f->plane_fmt[0].bytesperline = stride;
		f->plane_fmt[0].sizeimage = y_size;
		f->plane_fmt[1].bytesperline = stride;
		f->plane_fmt[1].sizeimage = c_size;
		f->plane_fmt[2].bytesperline = stride;
		f->plane_fmt[2].sizeimage = c_size;
	}
}

/* ==================== Helpers for Codec Backends ==================== */

int pvdec_read_ctrl(struct v4l2_ctrl *ctrl, void *dst, size_t size)
{
	if (!ctrl || ctrl->elem_size * ctrl->elems < size)
		return -EINVAL;

	v4l2_ctrl_lock(ctrl);
	memcpy(dst, ctrl->p_cur.p, size);
	v4l2_ctrl_unlock(ctrl);
	return 0;
}

void pvdec_get_dst_strides(struct pvdec_ctx *ctx, u32 *y_stride, u32 *uv_stride,
			   u8 *chroma_fmt_idc)
{
	const struct pvdec_fmt_desc *desc = pvdec_find_raw_fmt(ctx->dst_fmt.pixelformat);

	*y_stride = ctx->dst_fmt.plane_fmt[0].bytesperline;
	*uv_stride = (ctx->dst_fmt.num_planes > 1) ?
		     ctx->dst_fmt.plane_fmt[1].bytesperline : *y_stride;
	*chroma_fmt_idc = desc ? desc->chroma_idc : 1;
}

static void pvdec_release_hw_busy(struct pvdec_dev *pvdec)
{
	scoped_guard(spinlock_irqsave, &pvdec->irq_lock)
		WRITE_ONCE(pvdec->hw_busy, false);
	wake_up_all(&pvdec->hw_idle_wq);
}

const u8 *pvdec_src_cpu_begin(struct pvdec_ctx *ctx,
			      struct vb2_v4l2_buffer *src, int *err)
{
	struct dma_buf *dbuf = (src->vb2_buf.memory == VB2_MEMORY_DMABUF) ?
			       src->vb2_buf.planes[0].dbuf : NULL;
	const u8 *base = vb2_plane_vaddr(&src->vb2_buf, 0);

	if (err)
		*err = 0;
	if (!base)
		return NULL;
	if (dbuf) {
		int ret = dma_buf_begin_cpu_access(dbuf, DMA_FROM_DEVICE);

		if (ret) {
			if (err)
				*err = ret;
			return NULL;
		}
	} else {
		struct sg_table *sgt = vb2_dma_sg_plane_desc(&src->vb2_buf, 0);

		if (sgt)
			dma_sync_sgtable_for_cpu(ctx->dev->dev, sgt,
						 DMA_TO_DEVICE);
	}
	return base + src->vb2_buf.planes[0].data_offset;
}

void pvdec_src_cpu_end(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src)
{
	struct dma_buf *dbuf = (src->vb2_buf.memory == VB2_MEMORY_DMABUF) ?
			       src->vb2_buf.planes[0].dbuf : NULL;

	if (dbuf) {
		dma_buf_end_cpu_access(dbuf, DMA_FROM_DEVICE);
	} else {
		struct sg_table *sgt = vb2_dma_sg_plane_desc(&src->vb2_buf, 0);

		if (sgt)
			dma_sync_sgtable_for_device(ctx->dev->dev, sgt,
						    DMA_TO_DEVICE);
	}
}

static void pvdec_unmap_vb2_plane(struct pvdec_ctx *ctx, struct gen_pool *pool,
				  struct pvdec_vb2_buf *pbuf, int p)
{
	pvdec_mmu_unmap(ctx->mmu, pbuf->plane_va[p], pbuf->plane_size[p]);
	gen_pool_free(pool, pbuf->plane_va[p], pbuf->plane_size[p]);
	pbuf->plane_va[p] = 0;
	pbuf->plane_size[p] = 0;
	pbuf->plane_first_dma[p] = 0;
	pbuf->plane_sgt[p] = NULL;
}

static int pvdec_map_vb2_plane(struct pvdec_ctx *ctx, struct gen_pool *pool,
			       struct pvdec_vb2_buf *pbuf, int p,
			       struct sg_table *sgt, size_t sz, u32 flags,
			       bool can_cache)
{
	dma_addr_t first_dma = sg_dma_address(sgt->sgl);
	unsigned long va;
	int ret;

	if (can_cache &&
	    pbuf->plane_va[p] &&
	    pbuf->plane_size[p] == sz &&
	    pbuf->plane_first_dma[p] == first_dma &&
	    pbuf->plane_sgt[p] == sgt)
		return 0;

	if (pbuf->plane_va[p]) {
		pvdec_unmap_vb2_plane(ctx, pool, pbuf, p);
		atomic_set(&ctx->mmu_dirty, 1);
	}

	va = gen_pool_alloc(pool, sz);
	if (!va)
		return -ENOMEM;

	ret = pvdec_mmu_map_sg(ctx->mmu, (u32)va, sgt, sz, flags);
	if (ret) {
		gen_pool_free(pool, va, sz);
		return ret;
	}

	pbuf->plane_va[p] = (u32)va;
	pbuf->plane_size[p] = sz;
	pbuf->plane_first_dma[p] = first_dma;
	pbuf->plane_sgt[p] = sgt;
	atomic_set(&ctx->mmu_dirty, 1);
	return 0;
}

static void pvdec_unmap_capture_planes(struct pvdec_ctx *ctx,
				       struct pvdec_vb2_buf *pbuf)
{
	bool unmapped = false;
	int p;

	if (!ctx->mmu)
		return;

	for (p = 0; p < 3; p++) {
		if (pbuf->plane_va[p]) {
			pvdec_unmap_vb2_plane(ctx, ctx->mmu->img_pool, pbuf, p);
			unmapped = true;
		}
	}

	if (unmapped)
		atomic_set(&ctx->mmu_dirty, 1);
}

static void pvdec_unmap_capture_buf(struct pvdec_ctx *ctx,
				    struct pvdec_vb2_buf *pbuf)
{
	if (!ctx->mmu)
		return;

	pvdec_unmap_capture_planes(ctx, pbuf);
	if (pbuf->mb_param.sgt || pbuf->genc_frag.sgt || pbuf->recon_buf.sgt)
		atomic_set(&ctx->mmu_dirty, 1);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &pbuf->mb_param);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &pbuf->genc_frag);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->img_pool, &pbuf->recon_buf);
}

int pvdec_map_capture_buf(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *dst,
			  u32 plane_va[3])
{
	struct pvdec_vb2_buf *pbuf = to_pvdec_buf(dst);
	const struct pvdec_fmt_desc *desc = pvdec_find_raw_fmt(ctx->dst_fmt.pixelformat);
	bool can_cache = (dst->vb2_buf.memory == VB2_MEMORY_MMAP);
	int p, ret;

	if (!desc)
		return -EINVAL;

	for (p = 0; p < desc->num_planes; p++) {
		struct sg_table *sgt = vb2_dma_sg_plane_desc(&dst->vb2_buf, p);
		size_t sz = ALIGN(vb2_plane_size(&dst->vb2_buf, p), PVDEC_MMU_PAGE_SIZE);

		if (!sgt || !sgt->sgl) {
			ret = -EINVAL;
			goto err_unmap;
		}

		ret = pvdec_map_vb2_plane(ctx, ctx->mmu->img_pool, pbuf, p,
					  sgt, sz, 0, can_cache);
		if (ret)
			goto err_unmap;
	}

	if (desc->num_planes == 1) {
		u32 y_stride = ctx->dst_fmt.plane_fmt[0].bytesperline;
		u32 uv_off = ALIGN(y_stride * ctx->dst_fmt.height, PVDEC_HW_ALIGN);

		plane_va[0] = pbuf->plane_va[0];
		plane_va[1] = pbuf->plane_va[0] + uv_off;
		plane_va[2] = 0;
	} else {
		plane_va[0] = pbuf->plane_va[0];
		plane_va[1] = pbuf->plane_va[1];
		plane_va[2] = pbuf->plane_va[2];
	}

	return 0;

err_unmap:
	pvdec_unmap_capture_planes(ctx, pbuf);
	return ret;
}

int pvdec_map_ref_by_ts(struct pvdec_ctx *ctx, u64 ts, u32 plane_va[3],
			struct pvdec_vb2_buf **out_pbuf)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
						   V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	struct vb2_buffer *vb;
	struct vb2_v4l2_buffer *vbuf;

	if (!cap_vq)
		return -ENOENT;

	vb = vb2_find_buffer(cap_vq, ts);
	if (!vb)
		return -ENOENT;

	vbuf = to_vb2_v4l2_buffer(vb);
	if (out_pbuf)
		*out_pbuf = to_pvdec_buf(vbuf);
	return pvdec_map_capture_buf(ctx, vbuf, plane_va);
}

static void pvdec_unmap_bitstream_buf(struct pvdec_ctx *ctx,
				      struct pvdec_vb2_buf *pbuf)
{
	if (!ctx->mmu || !pbuf->plane_va[0])
		return;

	pvdec_unmap_vb2_plane(ctx, ctx->mmu->bs_pool, pbuf, 0);
	atomic_set(&ctx->mmu_dirty, 1);
}

int pvdec_map_bitstream_buf(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
			    u32 *out_va, u32 *out_len)
{
	struct pvdec_vb2_buf *pbuf = to_pvdec_buf(src);
	struct sg_table *sgt = vb2_dma_sg_plane_desc(&src->vb2_buf, 0);
	u32 bytesused = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 data_off = src->vb2_buf.planes[0].data_offset;
	size_t map_size;
	int ret;

	if (!sgt || !sgt->sgl || !bytesused || bytesused <= data_off)
		return -EINVAL;

	map_size = ALIGN(vb2_plane_size(&src->vb2_buf, 0), PVDEC_MMU_PAGE_SIZE);
	ret = pvdec_map_vb2_plane(ctx, ctx->mmu->bs_pool, pbuf, 0, sgt,
				  map_size, PVDEC_MMU_FLAG_RO,
				  src->vb2_buf.memory == VB2_MEMORY_MMAP);
	if (ret)
		return ret;

	*out_va = pbuf->plane_va[0] + data_off;
	*out_len = bytesused - data_off;
	return 0;
}

int pvdec_submit_parse_msg(struct pvdec_ctx *ctx, u32 trans_id, u32 ctrl_dwords,
			   u32 op_mode, u32 genc_id, u32 mb_load, u32 fw_flags)
{
	struct pvdec_dev *pvdec = ctx->dev;
	u32 msg[13] = { 0 };
	u16 msg_id;
	int ret;

	guard(mutex)(&pvdec->hw_lock);
	if (READ_ONCE(pvdec->removing) || READ_ONCE(pvdec->hw_faulted) || !pvdec->hw_on)
		return -EIO;

	if (atomic_xchg(&ctx->mmu_dirty, 0) || pvdec->last_ptd != ctx->mmu->ptd) {
		pvdec_hw_mmu_flush(pvdec);
		pvdec->last_ptd = ctx->mmu->ptd;
	}

	msg_id = FIELD_PREP(PVDEC_MSG_ID_SEQ_MASK,
			    ++pvdec->msg_seq & FIELD_MAX(PVDEC_MSG_ID_SEQ_MASK)) |
		 FIELD_PREP(PVDEC_MSG_ID_STREAM_MASK,
			    ctx->stream_id & FIELD_MAX(PVDEC_MSG_ID_STREAM_MASK));

	msg[0] = FIELD_PREP(PVDEC_MSG_TYPE_MASK, PVDEC_MSG_PARSE) |
		 FIELD_PREP(PVDEC_MSG_SIZE_MASK, ARRAY_SIZE(msg));
	msg[1] = ctx->mmu->ptd;
	msg[2] = trans_id;
	msg[3] = FIELD_PREP(PVDEC_MSG_PARSE_CTRL_DWORDS_MASK, ctrl_dwords) |
		 PVDEC_FW_DEVA_RENDER_HOST_INT |
		 FIELD_PREP(PVDEC_MSG_PARSE_FLAGS_MASK, fw_flags);
	msg[4] = ctx->ctrl_alloc_buf.dev_va;
	msg[6] = op_mode;
	msg[7] = FIELD_PREP(PVDEC_MSG_PARSE_STREAM_ID_MASK,
			    ctx->stream_id & FIELD_MAX(PVDEC_MSG_PARSE_STREAM_ID_MASK));
	msg[8] = ctx->ext_state_buf.dev_va;
	msg[9] = 0; /* untiled */
	msg[10] = genc_id;
	msg[12] = mb_load;

	ret = pvdec_hw_send_msg(pvdec, msg, ARRAY_SIZE(msg), msg_id);
	if (ret) {
		if ((ret == -EBUSY || ret == -EIO) && pvdec->hw_on)
			pvdec_hw_power_off(pvdec);
		return ret;
	}

	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		pvdec->active_job_seq = ++pvdec->job_seq;
		pvdec->active_trans_id = trans_id;
		pvdec->active_msg_id = msg_id;
		pvdec->active_deadline = jiffies + msecs_to_jiffies(PVDEC_WATCHDOG_MS);
		WRITE_ONCE(pvdec->active_ctx, ctx);
	}

	mod_delayed_work(system_percpu_wq, &pvdec->watchdog_work,
			 msecs_to_jiffies(PVDEC_WATCHDOG_MS));
	return 0;
}

/* ==================== Job Completion & Watchdog ==================== */

static inline struct v4l2_m2m_dev *pvdec_ctx_m2m_dev(struct pvdec_ctx *ctx)
{
	return (ctx->node_type == PVDEC_NODE_JPEG) ?
	       ctx->dev->m2m_dev_mjpeg : ctx->dev->m2m_dev;
}

static inline struct mutex *pvdec_ctx_lock(struct pvdec_ctx *ctx)
{
	return (ctx->node_type == PVDEC_NODE_JPEG) ?
	       &ctx->dev->vdev_mjpeg_lock : &ctx->dev->vdev_lock;
}

static inline bool pvdec_ctx_is_stateless(const struct pvdec_ctx *ctx)
{
	return ctx->node_type == PVDEC_NODE_STATELESS;
}

static void pvdec_get_sps_info(struct pvdec_ctx *ctx, u8 *chroma_idc,
			       u8 *bit_depth)
{
	*chroma_idc = 0;
	*bit_depth = 8;

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_SLICE &&
	    ctx->ctrl_h264_sps) {
		const struct v4l2_ctrl_h264_sps *sps;

		v4l2_ctrl_lock(ctx->ctrl_h264_sps);
		sps = ctx->ctrl_h264_sps->p_cur.p;
		*chroma_idc = sps->chroma_format_idc;
		if (sps->bit_depth_luma_minus8 ||
		    sps->bit_depth_chroma_minus8)
			*bit_depth = 10;
		v4l2_ctrl_unlock(ctx->ctrl_h264_sps);
	} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_HEVC_SLICE &&
		   ctx->ctrl_hevc_sps) {
		const struct v4l2_ctrl_hevc_sps *sps;

		v4l2_ctrl_lock(ctx->ctrl_hevc_sps);
		sps = ctx->ctrl_hevc_sps->p_cur.p;
		*chroma_idc = sps->chroma_format_idc;
		if (sps->bit_depth_luma_minus8 ||
		    sps->bit_depth_chroma_minus8)
			*bit_depth = 10;
		v4l2_ctrl_unlock(ctx->ctrl_hevc_sps);
	}
}

static void pvdec_finish_m2m_job(struct pvdec_ctx *ctx,
				 enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct media_request *req = ctx->active_req;

	ctx->active_req = NULL;
	if (req)
		v4l2_ctrl_request_complete(req, &ctx->ctrl_hdl);

	if (src) {
		if (src->vb2_buf.memory == VB2_MEMORY_DMABUF)
			pvdec_unmap_bitstream_buf(ctx, to_pvdec_buf(src));
		src->sequence = ctx->out_seq++;
	}
	if (dst) {
		dst->sequence = ctx->cap_seq++;
		dst->field = READ_ONCE(ctx->dst_field);
		if (!pvdec_ctx_is_stateless(ctx)) {
			unsigned int i;

			for (i = 0; i < ctx->dst_fmt.num_planes; i++)
				vb2_set_plane_payload(&dst->vb2_buf, i,
						      state == VB2_BUF_STATE_DONE ?
						      ctx->dst_fmt.plane_fmt[i].sizeimage : 0);
		}
	}

	if (!pvdec_ctx_is_stateless(ctx) && src && dst &&
	    v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		v4l2_event_queue_fh(&ctx->fh, &eos);
	}

	v4l2_m2m_buf_done_and_job_finish(pvdec_ctx_m2m_dev(ctx), ctx->fh.m2m_ctx,
					 state);
}

static bool pvdec_job_finish(struct pvdec_dev *pvdec, u64 expected_job_seq,
			     bool success, bool need_reset,
			     bool allow_idle_reset)
{
	struct pvdec_ctx *ctx = NULL;
	bool idle_reset = false;

	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		if (!pvdec->active_ctx ||
		    (expected_job_seq && pvdec->active_job_seq != expected_job_seq)) {
			idle_reset = allow_idle_reset && need_reset &&
				     !pvdec->active_ctx;
		} else {
			ctx = pvdec->active_ctx;
			WRITE_ONCE(pvdec->active_ctx, NULL);
		}
	}

	if (!ctx) {
		if (idle_reset && !READ_ONCE(pvdec->removing)) {
			guard(mutex)(&pvdec->hw_lock);
			/* hw_lock serializes submission; safe even if hw_busy is set */
			if (pvdec->hw_on &&
			    !READ_ONCE(pvdec->active_ctx) &&
			    !READ_ONCE(pvdec->removing))
				pvdec_hw_power_off(pvdec);
		}
		return false;
	}

	cancel_delayed_work(&pvdec->watchdog_work);

	if (need_reset) {
		scoped_guard(mutex, &pvdec->hw_lock) {
			if (!pvdec_hw_power_off(pvdec) && !pvdec->removing)
				pvdec_hw_power_on(pvdec);
		}
	}

	if (success) {
		ctx->first_pic = false;
		ctx->fw_ctx_idx ^= 1;
	} else {
		ctx->has_last_sps = false;
	}

	pvdec_release_hw_busy(pvdec);

	pvdec_finish_m2m_job(ctx, (success && !READ_ONCE(pvdec->hw_faulted)) ?
				  VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	return true;
}

void pvdec_hw_job_completed(struct pvdec_dev *pvdec, u64 job_seq,
			    bool success, bool need_reset)
{
	pvdec_job_finish(pvdec, job_seq, success, need_reset, true);
}

static void pvdec_watchdog_work(struct work_struct *work)
{
	struct pvdec_dev *pvdec = container_of(work, struct pvdec_dev,
					       watchdog_work.work);
	u64 job_seq;
	u32 trans_id, fw_status;

	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		if (!pvdec->active_ctx || time_before(jiffies, pvdec->active_deadline))
			return;
		job_seq = pvdec->active_job_seq;
		trans_id = pvdec->active_trans_id;
		fw_status = pvdec->hw_on ? pvdec_read(pvdec, PVDEC_VLR_FW_STATUS) : 0;
	}

	if (pvdec_job_finish(pvdec, job_seq, false, true, false))
		dev_err(pvdec->dev, "PVDEC decode timeout (trans=0x%08x fw_status=0x%08x)\n",
			trans_id, fw_status);
}

static void pvdec_run_job(struct pvdec_ctx *ctx)
{
	struct pvdec_dev *pvdec = ctx->dev;
	struct vb2_v4l2_buffer *src, *dst;
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src || !dst) {
		pvdec_release_hw_busy(pvdec);
		v4l2_m2m_job_finish(pvdec_ctx_m2m_dev(ctx), ctx->fh.m2m_ctx);
		return;
	}

	scoped_guard(mutex, &pvdec->hw_lock) {
		if (READ_ONCE(pvdec->removing) || READ_ONCE(pvdec->hw_faulted))
			ret = -EIO;
		else
			ret = pvdec_hw_power_on(pvdec);
	}
	if (ret)
		goto err_release_hw;

	ret = ctx->codec_ops->run(ctx, src, dst);
	if (ret) {
		dev_err(pvdec->dev, "codec run failed: %d\n", ret);
		goto err_release_hw;
	}
	return;

err_release_hw:
	ctx->has_last_sps = false;
	pvdec_release_hw_busy(pvdec);
	pvdec_finish_m2m_job(ctx, VB2_BUF_STATE_ERROR);
}

static void pvdec_run_work(struct work_struct *work)
{
	struct pvdec_ctx *ctx = container_of(work, struct pvdec_ctx, run_work);
	struct pvdec_dev *pvdec = ctx->dev;
	struct vb2_v4l2_buffer *src, *dst;
	struct media_request *src_req;
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src || !dst) {
		v4l2_m2m_job_finish(pvdec_ctx_m2m_dev(ctx), ctx->fh.m2m_ctx);
		return;
	}

	src_req = src->vb2_buf.req_obj.req;
	ctx->active_req = src_req;
	v4l2_m2m_buf_copy_metadata(src, dst);

	for (;;) {
		bool acquired = false;
		bool aborted = false;

		wait_event(pvdec->hw_idle_wq,
			   !READ_ONCE(pvdec->hw_busy) ||
			   READ_ONCE(pvdec->removing) ||
			   READ_ONCE(pvdec->hw_faulted));
		scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
			if (READ_ONCE(pvdec->removing) ||
			    READ_ONCE(pvdec->hw_faulted)) {
				aborted = true;
			} else if (!pvdec->hw_busy) {
				WRITE_ONCE(pvdec->hw_busy, true);
				acquired = true;
			}
		}
		if (aborted) {
			pvdec_finish_m2m_job(ctx, VB2_BUF_STATE_ERROR);
			return;
		}
		if (acquired) {
			if (src_req) {
				WRITE_ONCE(ctx->req_setup_task, current);
				ret = v4l2_ctrl_request_setup(src_req,
							      &ctx->ctrl_hdl);
				WRITE_ONCE(ctx->req_setup_task, NULL);
				if (ret) {
					pvdec_release_hw_busy(pvdec);
					pvdec_finish_m2m_job(ctx, VB2_BUF_STATE_ERROR);
					return;
				}
			}
			pvdec_run_job(ctx);
			return;
		}
	}
}

static void pvdec_device_run(void *priv)
{
	struct pvdec_ctx *ctx = priv;

	schedule_work(&ctx->run_work);
}

static const struct v4l2_m2m_ops pvdec_m2m_ops = {
	.device_run = pvdec_device_run,
};

/* ==================== VB2 Queue Ops ==================== */

static int pvdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			     unsigned int *nplanes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *f = V4L2_TYPE_IS_OUTPUT(vq->type) ?
					   &ctx->src_fmt : &ctx->dst_fmt;
	unsigned int i;

	if (*nplanes) {
		if (*nplanes != f->num_planes)
			return -EINVAL;
		for (i = 0; i < f->num_planes; i++) {
			if (sizes[i] < f->plane_fmt[i].sizeimage)
				return -EINVAL;
		}
		return 0;
	}

	*nplanes = f->num_planes;
	for (i = 0; i < f->num_planes; i++)
		sizes[i] = f->plane_fmt[i].sizeimage;

	return 0;
}

static int pvdec_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static int pvdec_buf_prepare(struct vb2_buffer *vb)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *f = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
					   &ctx->src_fmt : &ctx->dst_fmt;
	unsigned int i;

	for (i = 0; i < f->num_planes; i++) {
		if (vb2_plane_size(vb, i) < f->plane_fmt[i].sizeimage)
			return -EINVAL;
		if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
			vb2_set_plane_payload(vb, i,
					      pvdec_ctx_is_stateless(ctx) ?
					      f->plane_fmt[i].sizeimage : 0);
	}

	return 0;
}

static void pvdec_buf_finish(struct vb2_buffer *vb)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vb->memory != VB2_MEMORY_DMABUF)
		return;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		pvdec_unmap_bitstream_buf(ctx, to_pvdec_buf(vbuf));
	else
		pvdec_unmap_capture_planes(ctx, to_pvdec_buf(vbuf));
}

static void pvdec_buf_cleanup(struct vb2_buffer *vb)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		pvdec_unmap_bitstream_buf(ctx, to_pvdec_buf(vbuf));
	else
		pvdec_unmap_capture_buf(ctx, to_pvdec_buf(vbuf));
}

static void pvdec_buf_queue(struct vb2_buffer *vb)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (!pvdec_ctx_is_stateless(ctx) && !V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		static const struct v4l2_event eos_event = {
			.type = V4L2_EVENT_EOS,
		};
		unsigned int i;

		for (i = 0; i < vb->num_planes; i++)
			vb2_set_plane_payload(vb, i, 0);
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &eos_event);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void pvdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_hdl);
}

static int pvdec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->cap_seq = 0;
		v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);
		return 0;
	}

	ctx->first_pic = true;
	ctx->has_last_sps = false;
	atomic_set(&ctx->mmu_dirty, 1);
	ctx->fw_ctx_idx = 0;
	ctx->pic_seq = 0;
	ctx->out_seq = 0;

	ret = pm_runtime_resume_and_get(ctx->dev->dev);
	if (ret < 0)
		goto err_ret;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       PVDEC_EXT_STATE_SIZE,
				       &ctx->ext_state_buf);
	if (ret)
		goto err_pm;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       PVDEC_CTRL_ALLOC_SIZE,
				       &ctx->ctrl_alloc_buf);
	if (ret)
		goto err_ext;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_fw_buf_ctrl),
				       &ctx->buf_ctrl_buf);
	if (ret)
		goto err_ctrl;

	ret = ctx->codec_ops->start(ctx);
	if (ret)
		goto err_bufctrl;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);
	return 0;

err_bufctrl:
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->buf_ctrl_buf);
err_ctrl:
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->ctrl_alloc_buf);
err_ext:
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->ext_state_buf);
err_pm:
	pm_runtime_put_autosuspend(ctx->dev->dev);
err_ret:
	while (1) {
		struct vb2_v4l2_buffer *vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);

		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
	}
	return ret;
}

static void pvdec_stop_streaming(struct vb2_queue *vq)
{
	struct pvdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx))) {
			if (vbuf->vb2_buf.req_obj.req)
				v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
							   &ctx->ctrl_hdl);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		for (i = 0; i < vb2_get_num_buffers(vq); i++) {
			struct vb2_buffer *vb = vb2_get_buffer(vq, i);

			if (vb && vb->memory == VB2_MEMORY_DMABUF) {
				struct pvdec_vb2_buf *pbuf =
					to_pvdec_buf(to_vb2_v4l2_buffer(vb));

				pvdec_unmap_bitstream_buf(ctx, pbuf);
			}
		}
		if (ctx->codec_ops && ctx->codec_ops->stop)
			ctx->codec_ops->stop(ctx);
		pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->buf_ctrl_buf);
		pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->ctrl_alloc_buf);
		pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->ext_state_buf);
		pm_runtime_put_autosuspend(ctx->dev->dev);
	} else {
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		for (i = 0; i < vb2_get_num_buffers(vq); i++) {
			struct vb2_buffer *vb = vb2_get_buffer(vq, i);

			if (vb && vb->memory == VB2_MEMORY_DMABUF) {
				struct pvdec_vb2_buf *pbuf =
					to_pvdec_buf(to_vb2_v4l2_buffer(vb));

				pvdec_unmap_capture_buf(ctx, pbuf);
			}
		}
		ctx->first_pic = true;
		ctx->has_last_sps = false;
	}

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);
}

static const struct vb2_ops pvdec_vb2_ops = {
	.queue_setup = pvdec_queue_setup,
	.buf_out_validate = pvdec_buf_out_validate,
	.buf_prepare = pvdec_buf_prepare,
	.buf_finish = pvdec_buf_finish,
	.buf_cleanup = pvdec_buf_cleanup,
	.buf_queue = pvdec_buf_queue,
	.buf_request_complete = pvdec_buf_request_complete,
	.start_streaming = pvdec_start_streaming,
	.stop_streaming = pvdec_stop_streaming,
};

static int pvdec_queue_init(void *priv, struct vb2_queue *src_vq,
			    struct vb2_queue *dst_vq)
{
	struct pvdec_ctx *ctx = priv;
	struct pvdec_dev *pvdec = ctx->dev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &pvdec_vb2_ops;
	src_vq->mem_ops = &vb2_dma_sg_memops;
	src_vq->buf_struct_size = sizeof(struct pvdec_vb2_buf);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = pvdec_ctx_lock(ctx);
	src_vq->dev = pvdec->dev;
	src_vq->supports_requests = pvdec_ctx_is_stateless(ctx);
	src_vq->requires_requests = pvdec_ctx_is_stateless(ctx);

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	/* Stateless DPB reference frames require persistent MMAP MMU mappings */
	dst_vq->io_modes = (ctx->node_type == PVDEC_NODE_JPEG) ?
			   (VB2_MMAP | VB2_DMABUF) : VB2_MMAP;
	dst_vq->bidirectional = true;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &pvdec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_sg_memops;
	dst_vq->buf_struct_size = sizeof(struct pvdec_vb2_buf);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = pvdec_ctx_lock(ctx);
	dst_vq->dev = pvdec->dev;

	return vb2_queue_init(dst_vq);
}

/* ==================== V4L2 IOCTLs ==================== */

static int pvdec_querycap(struct file *file, void *priv,
			  struct v4l2_capability *cap)
{
	struct pvdec_dev *pvdec = video_drvdata(file);

	strscpy(cap->driver, PVDEC_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Imagination PVDEC Decoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(pvdec->dev));
	return 0;
}

static inline struct pvdec_ctx *pvdec_file_to_ctx(struct file *file)
{
	return container_of(file->private_data, struct pvdec_ctx, fh);
}

static bool pvdec_hw_supports_codec(struct pvdec_dev *pvdec, u32 fourcc)
{
	u32 bit;

	switch (fourcc) {
	case V4L2_PIX_FMT_H264_SLICE:
		bit = PVDEC_PIX_PIPE_CFG_H264;
		break;
	case V4L2_PIX_FMT_MJPEG:
		bit = PVDEC_PIX_PIPE_CFG_JPEG;
		break;
	case V4L2_PIX_FMT_HEVC_SLICE:
		bit = PVDEC_PIX_PIPE_CFG_HEVC;
		break;
	default:
		return false;
	}

	return !!(pvdec->props.pixel_pipe_cfg & bit);
}

static u32 pvdec_default_coded_fmt(struct pvdec_dev *pvdec,
				   enum pvdec_node_type node_type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pvdec_coded_fmts); i++) {
		if (pvdec_fmt_node_type(pvdec_coded_fmts[i]) != node_type)
			continue;
		if (pvdec_hw_supports_codec(pvdec, pvdec_coded_fmts[i]))
			return pvdec_coded_fmts[i];
	}
	return 0;
}

static int pvdec_enum_fmt_out(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	unsigned int i, matched = 0;

	for (i = 0; i < ARRAY_SIZE(pvdec_coded_fmts); i++) {
		if (pvdec_fmt_node_type(pvdec_coded_fmts[i]) != ctx->node_type)
			continue;
		if (!pvdec_hw_supports_codec(ctx->dev, pvdec_coded_fmts[i]))
			continue;
		if (matched == f->index) {
			f->pixelformat = pvdec_coded_fmts[i];
			return 0;
		}
		matched++;
	}
	return -EINVAL;
}

static int pvdec_enum_fmt_cap(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	u8 sps_idc = 0, sps_depth = 8;
	unsigned int i, matched = 0;

	if (pvdec_ctx_is_stateless(ctx))
		pvdec_get_sps_info(ctx, &sps_idc, &sps_depth);

	for (i = 0; i < ARRAY_SIZE(pvdec_raw_fmts); i++) {
		if (ctx->node_type == PVDEC_NODE_JPEG) {
			if (!pvdec_raw_fmts[i].is_jpeg_only)
				continue;
		} else {
			if (pvdec_raw_fmts[i].is_jpeg_only)
				continue;
			if (sps_idc &&
			    (pvdec_raw_fmts[i].chroma_idc != sps_idc ||
			     pvdec_raw_fmts[i].bit_depth != sps_depth))
				continue;
		}
		if (matched == f->index) {
			f->pixelformat = pvdec_raw_fmts[i].fourcc;
			return 0;
		}
		matched++;
	}
	return -EINVAL;
}

static int pvdec_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);

	f->fmt.pix_mp = ctx->src_fmt;
	return 0;
}

static int pvdec_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);

	f->fmt.pix_mp = ctx->dst_fmt;
	return 0;
}

static int pvdec_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	u32 fourcc = f->fmt.pix_mp.pixelformat;

	if (ctx->node_type == PVDEC_NODE_JPEG) {
		fourcc = V4L2_PIX_FMT_MJPEG;
	} else if (fourcc != V4L2_PIX_FMT_H264_SLICE &&
		   fourcc != V4L2_PIX_FMT_HEVC_SLICE) {
		fourcc = V4L2_PIX_FMT_H264_SLICE;
	}

	if (!pvdec_hw_supports_codec(ctx->dev, fourcc))
		fourcc = pvdec_default_coded_fmt(ctx->dev, ctx->node_type);

	pvdec_fill_coded_fmt(ctx->dev, &f->fmt.pix_mp, fourcc,
			     f->fmt.pix_mp.width, f->fmt.pix_mp.height);
	if (ctx->rotate)
		f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	return 0;
}

static u32 pvdec_select_stateless_raw_fmt(u8 chroma_idc, u8 bit_depth)
{
	if (bit_depth > 8 && chroma_idc == 1)
		return V4L2_PIX_FMT_P010;
	if (chroma_idc == 2)
		return V4L2_PIX_FMT_NV16;
	return V4L2_PIX_FMT_NV12;
}

static int pvdec_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	const struct pvdec_fmt_desc *raw = pvdec_find_raw_fmt(f->fmt.pix_mp.pixelformat);
	u8 sps_idc = 0, sps_depth = 8;

	if (pvdec_ctx_is_stateless(ctx))
		pvdec_get_sps_info(ctx, &sps_idc, &sps_depth);

	if (ctx->node_type == PVDEC_NODE_JPEG) {
		if (!raw || !raw->is_jpeg_only)
			raw = pvdec_find_raw_fmt(V4L2_PIX_FMT_YUV420M);
	} else if (!raw || raw->is_jpeg_only ||
		   (sps_idc && (raw->chroma_idc != sps_idc ||
				raw->bit_depth != sps_depth))) {
		raw = pvdec_find_raw_fmt(pvdec_select_stateless_raw_fmt(sps_idc,
									sps_depth));
	}

	if (ctx->node_type == PVDEC_NODE_JPEG) {
		f->fmt.pix_mp.field = V4L2_FIELD_NONE;
		pvdec_fill_raw_fmt(ctx->dev, &f->fmt.pix_mp, raw->fourcc,
				   max_t(u32, f->fmt.pix_mp.width, ctx->src_fmt.width),
				   max_t(u32, f->fmt.pix_mp.height, ctx->src_fmt.height));
	} else {
		u32 cap_max_w = ctx->dev->props.hevc_max_width;
		u32 cap_max_h = ctx->dev->props.hevc_max_height;
		u32 src_w = ctx->src_fmt.width;
		u32 src_h = ctx->src_fmt.height;

		if (ctx->rotate) {
			bool rot90 = (ctx->rotate == 90 || ctx->rotate == 270);
			u32 req_w = min_t(u32, rot90 ? src_h : src_w, cap_max_w);
			u32 req_h = min_t(u32, rot90 ? src_w : src_h, cap_max_h);
			u32 w = clamp_t(u32, f->fmt.pix_mp.width, req_w, cap_max_w);
			u32 h = clamp_t(u32, f->fmt.pix_mp.height, req_h, cap_max_h);

			f->fmt.pix_mp.field = V4L2_FIELD_NONE;
			pvdec_fill_raw_fmt(ctx->dev, &f->fmt.pix_mp, raw->fourcc,
					   w, h);
		} else {
			bool interlaced = (ctx->src_fmt.field == V4L2_FIELD_INTERLACED ||
					   READ_ONCE(ctx->dst_field) == V4L2_FIELD_INTERLACED);
			u32 min_w = max_t(u32, PVDEC_MIN_WIDTH,
					  DIV_ROUND_UP(src_w, 4));
			u32 min_h = max_t(u32, PVDEC_MIN_HEIGHT,
					  DIV_ROUND_UP(src_h, 4));
			u32 w = clamp_t(u32, f->fmt.pix_mp.width, min_w, cap_max_w);
			u32 h = clamp_t(u32, f->fmt.pix_mp.height, min_h, cap_max_h);

			f->fmt.pix_mp.field = interlaced ? V4L2_FIELD_INTERLACED :
							   V4L2_FIELD_NONE;

			if (w < src_w || h < src_h) {
				u32 max_w = max_t(u32, PVDEC_MIN_WIDTH,
						  ALIGN_DOWN(src_w, 16));
				u32 max_h = max_t(u32, PVDEC_MIN_HEIGHT,
						  ALIGN_DOWN(src_h, 16));

				w = min_t(u32, w, max_w);
				h = min_t(u32, h, max_h);
			} else if (interlaced) {
				h = ALIGN(h, 32);
			}
			pvdec_fill_raw_fmt(ctx->dev, &f->fmt.pix_mp, raw->fourcc,
					   w, h);
		}
	}
	pvdec_copy_colorspace(&f->fmt.pix_mp, &ctx->src_fmt);
	return 0;
}

static void pvdec_reset_dst_fmt(struct pvdec_ctx *ctx, u32 cap_fourcc)
{
	bool interlaced = (ctx->src_fmt.field == V4L2_FIELD_INTERLACED) &&
			  !ctx->rotate;
	bool rot90 = (ctx->rotate == 90 || ctx->rotate == 270);
	u32 aligned_h = ALIGN(ctx->src_fmt.height, interlaced ? 32 : 16);
	u32 dst_w = rot90 ? aligned_h : ctx->src_fmt.width;
	u32 dst_h = rot90 ? ctx->src_fmt.width : aligned_h;

	pvdec_fill_raw_fmt(ctx->dev, &ctx->dst_fmt, cap_fourcc, dst_w, dst_h);
	ctx->dst_fmt.field = ctx->src_fmt.field;
	pvdec_copy_colorspace(&ctx->dst_fmt, &ctx->src_fmt);

	ctx->compose.left = 0;
	ctx->compose.top = 0;
	ctx->compose.width = rot90 ? ctx->src_fmt.height : ctx->src_fmt.width;
	ctx->compose.height = rot90 ? ctx->src_fmt.width : ctx->src_fmt.height;
}

static int pvdec_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	struct vb2_queue *cap_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
						   V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	const struct pvdec_fmt_desc *raw;
	u32 cap_fourcc;

	if (vb2_is_busy(vq) || vb2_is_busy(cap_vq))
		return -EBUSY;

	pvdec_try_fmt_out(file, priv, f);
	ctx->src_fmt = f->fmt.pix_mp;
	WRITE_ONCE(ctx->src_fmt.pixelformat, f->fmt.pix_mp.pixelformat);
	ctx->codec_ops = pvdec_get_codec_ops(ctx->src_fmt.pixelformat);
	WRITE_ONCE(ctx->dst_field, ctx->src_fmt.field);

	raw = pvdec_find_raw_fmt(ctx->dst_fmt.pixelformat);
	if (ctx->node_type == PVDEC_NODE_JPEG)
		cap_fourcc = (raw && raw->is_jpeg_only) ?
			     raw->fourcc : V4L2_PIX_FMT_YUV420M;
	else
		cap_fourcc = (raw && !raw->is_jpeg_only) ?
			     raw->fourcc : V4L2_PIX_FMT_NV12;

	pvdec_reset_dst_fmt(ctx, cap_fourcc);
	return 0;
}

static int pvdec_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	bool rot90, dst_scaled;
	u32 base_w, base_h;

	if (vb2_is_busy(vq))
		return -EBUSY;

	pvdec_try_fmt_cap(file, priv, f);
	ctx->dst_fmt = f->fmt.pix_mp;
	rot90 = (ctx->rotate == 90 || ctx->rotate == 270);
	base_w = rot90 ? ctx->src_fmt.height : ctx->src_fmt.width;
	base_h = rot90 ? ctx->src_fmt.width : ctx->src_fmt.height;
	dst_scaled = !ctx->rotate &&
		     (ctx->dst_fmt.width < base_w ||
		      ctx->dst_fmt.height < base_h);
	ctx->compose.left = 0;
	ctx->compose.top = 0;
	ctx->compose.width = dst_scaled ? ctx->dst_fmt.width :
			     min(base_w, ctx->dst_fmt.width);
	ctx->compose.height = dst_scaled ? ctx->dst_fmt.height :
			      min(base_h, ctx->dst_fmt.height);
	return 0;
}

static int pvdec_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *fsize)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	const struct pvdec_fmt_desc *raw;
	bool valid;

	if (fsize->index != 0)
		return -EINVAL;

	raw = pvdec_find_raw_fmt(fsize->pixel_format);
	if (ctx->node_type == PVDEC_NODE_JPEG) {
		valid = (fsize->pixel_format == V4L2_PIX_FMT_MJPEG &&
			 pvdec_hw_supports_codec(ctx->dev, fsize->pixel_format)) ||
			(raw && raw->is_jpeg_only);
	} else {
		valid = (pvdec_fmt_node_type(fsize->pixel_format) == PVDEC_NODE_STATELESS &&
			 pvdec_hw_supports_codec(ctx->dev, fsize->pixel_format)) ||
			(raw && !raw->is_jpeg_only);
	}
	if (!valid)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = PVDEC_MIN_WIDTH;
	fsize->stepwise.max_width =
		(pvdec_ctx_is_stateless(ctx) &&
		 (fsize->pixel_format == V4L2_PIX_FMT_HEVC_SLICE ||
		  (raw && !raw->is_jpeg_only))) ?
		ctx->dev->props.hevc_max_width : ctx->dev->props.max_width;
	fsize->stepwise.step_width = raw ? 16 : 2;
	fsize->stepwise.min_height = PVDEC_MIN_HEIGHT;
	fsize->stepwise.max_height =
		(pvdec_ctx_is_stateless(ctx) &&
		 (fsize->pixel_format == V4L2_PIX_FMT_HEVC_SLICE ||
		  (raw && !raw->is_jpeg_only))) ?
		ctx->dev->props.hevc_max_height : ctx->dev->props.max_height;
	fsize->stepwise.step_height = raw ? 16 : 2;
	return 0;
}

static int pvdec_g_selection(struct file *file, void *priv,
			     struct v4l2_selection *s)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->dst_fmt.width;
		s->r.height = ctx->dst_fmt.height;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE:
		s->r = ctx->compose;
		s->r.width = min(s->r.width, ctx->dst_fmt.width);
		s->r.height = min(s->r.height, ctx->dst_fmt.height);
		return 0;
	default:
		return -EINVAL;
	}
}

static int pvdec_try_decoder_cmd(struct file *file, void *priv,
				 struct v4l2_decoder_cmd *cmd)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);

	if (!pvdec_ctx_is_stateless(ctx))
		return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);

	return v4l2_m2m_ioctl_stateless_try_decoder_cmd(file, priv, cmd);
}

static int pvdec_decoder_cmd(struct file *file, void *priv,
			     struct v4l2_decoder_cmd *cmd)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	int ret;

	ret = pvdec_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	if (!pvdec_ctx_is_stateless(ctx)) {
		bool was_stopped = v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);

		ret = v4l2_m2m_ioctl_decoder_cmd(file, priv, cmd);
		if (!ret && cmd->cmd == V4L2_DEC_CMD_START) {
			v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		} else if (!ret && cmd->cmd == V4L2_DEC_CMD_STOP &&
			   !was_stopped && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)) {
			static const struct v4l2_event eos_event = {
				.type = V4L2_EVENT_EOS,
			};

			v4l2_event_queue_fh(&ctx->fh, &eos_event);
		}
		return ret;
	}

	return v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, cmd);
}

static int pvdec_subscribe_event(struct v4l2_fh *fh,
				 const struct v4l2_event_subscription *sub)
{
	struct pvdec_ctx *ctx = container_of(fh, struct pvdec_ctx, fh);

	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return !pvdec_ctx_is_stateless(ctx) ?
			v4l2_event_subscribe(fh, sub, 0, NULL) : -EINVAL;
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops pvdec_ioctl_ops = {
	.vidioc_querycap = pvdec_querycap,
	.vidioc_enum_fmt_vid_out = pvdec_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = pvdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = pvdec_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane = pvdec_g_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = pvdec_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = pvdec_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = pvdec_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = pvdec_s_fmt_cap,
	.vidioc_enum_framesizes = pvdec_enum_framesizes,
	.vidioc_g_selection = pvdec_g_selection,
	.vidioc_try_decoder_cmd = pvdec_try_decoder_cmd,
	.vidioc_decoder_cmd = pvdec_decoder_cmd,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = pvdec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ==================== Stateless Controls ==================== */

static int pvdec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct pvdec_ctx *ctx = container_of(ctrl->handler, struct pvdec_ctx, ctrl_hdl);
	u8 chroma_idc = 0;
	u8 bit_depth = 8;

	if (ctrl->id == V4L2_CID_ROTATE) {
		struct vb2_queue *cap_vq;

		if (ctrl->val == ctx->rotate)
			return 0;

		if (ctrl->val && (ctx->src_fmt.field == V4L2_FIELD_INTERLACED ||
				  READ_ONCE(ctx->dst_field) == V4L2_FIELD_INTERLACED))
			return -EINVAL;

		cap_vq = ctx->fh.m2m_ctx ?
			v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) : NULL;
		if (cap_vq && vb2_is_busy(cap_vq))
			return -EBUSY;

		ctx->rotate = ctrl->val;
		pvdec_reset_dst_fmt(ctx, ctx->dst_fmt.pixelformat);
		return 0;
	}

	if (ctrl->id == V4L2_CID_STATELESS_H264_SPS &&
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_SLICE) {
		const struct v4l2_ctrl_h264_sps *sps = ctrl->p_new.p;

		chroma_idc = sps->chroma_format_idc;
		if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8)
			bit_depth = 10;
	} else if (ctrl->id == V4L2_CID_STATELESS_HEVC_SPS &&
		   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_HEVC_SLICE) {
		const struct v4l2_ctrl_hevc_sps *sps = ctrl->p_new.p;

		chroma_idc = sps->chroma_format_idc;
		if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8)
			bit_depth = 10;
	}

	if (READ_ONCE(ctx->req_setup_task) != current &&
	    (chroma_idc == 1 || chroma_idc == 2) && ctx->fh.m2m_ctx) {
		struct vb2_queue *cap_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
							   V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

		if (cap_vq && !vb2_is_busy(cap_vq)) {
			const struct pvdec_fmt_desc *cur =
				pvdec_find_raw_fmt(ctx->dst_fmt.pixelformat);
			u32 want;

			if (cur && !cur->is_jpeg_only &&
			    cur->chroma_idc == chroma_idc &&
			    cur->bit_depth == bit_depth)
				want = cur->fourcc;
			else
				want = pvdec_select_stateless_raw_fmt(chroma_idc,
								      bit_depth);

			if (ctx->dst_fmt.pixelformat != want)
				pvdec_reset_dst_fmt(ctx, want);
		}
	}

	return 0;
}

static const struct v4l2_ctrl_ops pvdec_ctrl_ops = {
	.s_ctrl = pvdec_s_ctrl,
};

static const struct v4l2_ctrl_config pvdec_ctrls[] = {
	/* H.264 stateless controls */
	{ .id = V4L2_CID_STATELESS_H264_SPS, .ops = &pvdec_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_H264_PPS, .ops = &pvdec_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_H264_SCALING_MATRIX, .ops = &pvdec_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_H264_DECODE_PARAMS, .ops = &pvdec_ctrl_ops },
	{
		.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_H264_START_CODE,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
		.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422,
		.menu_skip_mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
		.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.max = V4L2_MPEG_VIDEO_H264_LEVEL_5_2,
		.def = V4L2_MPEG_VIDEO_H264_LEVEL_4_1,
	},
	/* HEVC stateless controls */
	{ .id = V4L2_CID_STATELESS_HEVC_SPS, .ops = &pvdec_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_HEVC_PPS, .ops = &pvdec_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX, .ops = &pvdec_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS, .ops = &pvdec_ctrl_ops },
	{
		.id = V4L2_CID_STATELESS_HEVC_EXT_SPS_ST_RPS,
		.ops = &pvdec_ctrl_ops,
		.dims = { PVDEC_HEVC_MAX_ST_RPS },
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_EXT_SPS_LT_RPS,
		.ops = &pvdec_ctrl_ops,
		.dims = { PVDEC_HEVC_MAX_LT_REFS },
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_START_CODE,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
		.ops = &pvdec_ctrl_ops,
		.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
		.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2,
		.def = V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1,
	},
	{
		.id = V4L2_CID_ROTATE,
		.ops = &pvdec_ctrl_ops,
		.min = 0,
		.max = 270,
		.step = 90,
		.def = 0,
	},
};

static int pvdec_init_ctrls(struct pvdec_ctx *ctx)
{
	unsigned int i;
	int ret;

	ret = v4l2_ctrl_handler_init(&ctx->ctrl_hdl, ARRAY_SIZE(pvdec_ctrls));
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(pvdec_ctrls); i++) {
		struct v4l2_ctrl *ctrl;

		ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &pvdec_ctrls[i], NULL);
		if (ctx->ctrl_hdl.error) {
			dev_err(ctx->dev->dev, "failed to add ctrl[%u] id=0x%x: %d\n",
				i, pvdec_ctrls[i].id, ctx->ctrl_hdl.error);
			ret = ctx->ctrl_hdl.error;
			v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
			return ret;
		}
		switch (pvdec_ctrls[i].id) {
		case V4L2_CID_STATELESS_H264_SPS:
			ctx->ctrl_h264_sps = ctrl;
			break;
		case V4L2_CID_STATELESS_H264_PPS:
			ctx->ctrl_h264_pps = ctrl;
			break;
		case V4L2_CID_STATELESS_H264_SCALING_MATRIX:
			ctx->ctrl_h264_sm = ctrl;
			break;
		case V4L2_CID_STATELESS_H264_DECODE_PARAMS:
			ctx->ctrl_h264_dp = ctrl;
			break;
		case V4L2_CID_STATELESS_HEVC_SPS:
			ctx->ctrl_hevc_sps = ctrl;
			break;
		case V4L2_CID_STATELESS_HEVC_PPS:
			ctx->ctrl_hevc_pps = ctrl;
			break;
		case V4L2_CID_STATELESS_HEVC_SCALING_MATRIX:
			ctx->ctrl_hevc_sm = ctrl;
			break;
		case V4L2_CID_STATELESS_HEVC_DECODE_PARAMS:
			ctx->ctrl_hevc_dp = ctrl;
			break;
		case V4L2_CID_STATELESS_HEVC_EXT_SPS_ST_RPS:
			ctx->ctrl_hevc_st_rps = ctrl;
			break;
		case V4L2_CID_STATELESS_HEVC_EXT_SPS_LT_RPS:
			ctx->ctrl_hevc_lt_rps = ctrl;
			break;
		default:
			break;
		}
	}

	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;
	return 0;
}

/* ==================== File Ops & Media Request Ops ==================== */

static int pvdec_open(struct file *file)
{
	struct video_device *vfd = video_devdata(file);
	struct pvdec_dev *pvdec = video_drvdata(file);
	struct pvdec_ctx *ctx;
	u32 default_fourcc, raw_fourcc;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = pvdec;
	WRITE_ONCE(ctx->dst_field, V4L2_FIELD_NONE);
	ctx->node_type = (vfd == &pvdec->vdev_mjpeg) ?
			 PVDEC_NODE_JPEG : PVDEC_NODE_STATELESS;
	INIT_WORK(&ctx->run_work, pvdec_run_work);
	ret = ida_alloc_range(&pvdec->stream_ida, 1,
			      FIELD_MAX(PVDEC_MSG_ID_STREAM_MASK), GFP_KERNEL);
	if (ret < 0)
		goto err_free;
	ctx->stream_id = (u32)ret;

	ctx->mmu = pvdec_mmu_create(pvdec, true);
	if (!ctx->mmu) {
		ret = -ENOMEM;
		goto err_ida;
	}

	scoped_guard(mutex, &pvdec->hw_lock) {
		if (READ_ONCE(pvdec->removing))
			ret = -ENODEV;
		else if (!pvdec->fw_buf.sgt)
			ret = pvdec_hw_load_firmware(pvdec);
		else
			ret = 0;
	}
	if (ret)
		goto err_mmu;

	ret = pvdec_mmu_map_shared(ctx->mmu);
	if (ret)
		goto err_mmu;

	v4l2_fh_init(&ctx->fh, vfd);

	default_fourcc = pvdec_default_coded_fmt(pvdec, ctx->node_type);
	raw_fourcc = (ctx->node_type == PVDEC_NODE_JPEG) ?
		     V4L2_PIX_FMT_YUV420M : V4L2_PIX_FMT_NV12;
	if (!default_fourcc) {
		ret = -ENODEV;
		goto err_fh;
	}
	pvdec_fill_coded_fmt(pvdec, &ctx->src_fmt, default_fourcc,
			     PVDEC_DEFAULT_WIDTH, PVDEC_DEFAULT_HEIGHT);
	pvdec_fill_raw_fmt(pvdec, &ctx->dst_fmt, raw_fourcc,
			   PVDEC_DEFAULT_WIDTH, PVDEC_DEFAULT_HEIGHT);
	ctx->codec_ops = pvdec_get_codec_ops(default_fourcc);
	pvdec_copy_colorspace(&ctx->dst_fmt, &ctx->src_fmt);
	ctx->compose.width = PVDEC_DEFAULT_WIDTH;
	ctx->compose.height = PVDEC_DEFAULT_HEIGHT;

	if (ctx->node_type == PVDEC_NODE_STATELESS) {
		ret = pvdec_init_ctrls(ctx);
		if (ret)
			goto err_fh;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(pvdec_ctx_m2m_dev(ctx), ctx, pvdec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	if (ctx->fh.ctrl_handler)
		v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
err_mmu:
	pvdec_mmu_destroy(ctx->mmu);
err_ida:
	ida_free(&pvdec->stream_ida, ctx->stream_id);
err_free:
	kfree(ctx);
	return ret;
}

static int pvdec_release(struct file *file)
{
	struct pvdec_ctx *ctx = pvdec_file_to_ctx(file);
	struct pvdec_dev *pvdec = ctx->dev;

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	cancel_work_sync(&ctx->run_work);
	v4l2_fh_del(&ctx->fh, file);
	if (ctx->fh.ctrl_handler)
		v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);

	pvdec_mmu_destroy(ctx->mmu);
	ida_free(&pvdec->stream_ida, ctx->stream_id);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations pvdec_fops = {
	.owner = THIS_MODULE,
	.open = pvdec_open,
	.release = pvdec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int pvdec_request_validate(struct media_request *req)
{
	struct media_request_object *obj;
	struct pvdec_ctx *ctx = NULL;
	unsigned int count = vb2_request_buffer_cnt(req);

	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EINVAL;

	list_for_each_entry(obj, &req->objects, list) {
		if (vb2_request_object_is_buffer(obj)) {
			struct vb2_buffer *vb = container_of(obj, struct vb2_buffer, req_obj);

			ctx = vb2_get_drv_priv(vb->vb2_queue);
			break;
		}
	}

	if (ctx && pvdec_ctx_is_stateless(ctx)) {
		struct v4l2_ctrl_handler *hdl =
			v4l2_ctrl_request_hdl_find(req, &ctx->ctrl_hdl);
		u32 pixfmt = READ_ONCE(ctx->src_fmt.pixelformat);
		bool ok = false;

		if (!hdl)
			return -ENOENT;

		if (pixfmt == V4L2_PIX_FMT_H264_SLICE)
			ok = !!v4l2_ctrl_request_hdl_ctrl_find(hdl,
					V4L2_CID_STATELESS_H264_DECODE_PARAMS);
		else if (pixfmt == V4L2_PIX_FMT_HEVC_SLICE)
			ok = !!v4l2_ctrl_request_hdl_ctrl_find(hdl,
					V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);

		if (!ok) {
			v4l2_ctrl_request_hdl_put(hdl);
			return -ENOENT;
		}

		/*
		 * Reject per-request rotation changes synchronously after
		 * verifying required stateless controls so missing-control
		 * requests still return -ENOENT per V4L2 compliance.
		 */
		if (v4l2_ctrl_request_hdl_ctrl_find(hdl, V4L2_CID_ROTATE)) {
			v4l2_ctrl_request_hdl_put(hdl);
			return -EBUSY;
		}

		v4l2_ctrl_request_hdl_put(hdl);
	}

	return vb2_request_validate(req);
}

static const struct media_device_ops pvdec_media_ops = {
	.req_validate = pvdec_request_validate,
	.req_queue = v4l2_m2m_request_queue,
};

/* ==================== Platform Driver ==================== */

static void pvdec_mark_removing(struct pvdec_dev *pvdec)
{
	if (READ_ONCE(pvdec->removing))
		return;

	scoped_guard(mutex, &pvdec->hw_lock) {
		scoped_guard(spinlock_irqsave, &pvdec->irq_lock)
			WRITE_ONCE(pvdec->removing, true);
	}
	wake_up_all(&pvdec->hw_idle_wq);
}

static void pvdec_dev_release(struct v4l2_device *v4l2_dev)
{
	struct pvdec_dev *pvdec = container_of(v4l2_dev, struct pvdec_dev, v4l2_dev);
	struct device *dev = pvdec->dev;

	if (pvdec->mdev_init)
		media_device_cleanup(&pvdec->mdev);
	if (pvdec->m2m_dev_mjpeg)
		v4l2_m2m_release(pvdec->m2m_dev_mjpeg);
	if (pvdec->m2m_dev)
		v4l2_m2m_release(pvdec->m2m_dev);
	pvdec_hw_free_firmware(pvdec);
	ida_destroy(&pvdec->stream_ida);
	mutex_destroy(&pvdec->vdev_mjpeg_lock);
	mutex_destroy(&pvdec->vdev_lock);
	mutex_destroy(&pvdec->hw_lock);
	kfree(pvdec);
	put_device(dev);
}

static int pvdec_register_video_node(struct pvdec_dev *pvdec,
				     struct video_device *vfd,
				     struct v4l2_m2m_dev *m2m_dev,
				     struct mutex *lock, const char *name)
{
	int ret;

	strscpy(vfd->name, name, sizeof(vfd->name));
	vfd->fops = &pvdec_fops;
	vfd->ioctl_ops = &pvdec_ioctl_ops;
	vfd->minor = -1;
	vfd->release = video_device_release_empty;
	vfd->lock = lock;
	vfd->v4l2_dev = &pvdec->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vfd, pvdec);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	ret = v4l2_m2m_register_media_controller(m2m_dev, vfd,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret) {
		video_unregister_device(vfd);
		return ret;
	}

	return 0;
}

static int pvdec_probe(struct platform_device *pdev)
{
	struct pvdec_dev *pvdec;
	struct clk *clk;
	struct reset_control *rstc;
	int ret;

	clk = devm_clk_get_optional(&pdev->dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	rstc = devm_reset_control_get_optional_exclusive_deasserted(&pdev->dev, NULL);
	if (IS_ERR(rstc))
		return PTR_ERR(rstc);

	pvdec = kzalloc_obj(*pvdec);
	if (!pvdec)
		return -ENOMEM;

	pvdec->dev = &pdev->dev;
	pvdec->clk = clk;
	mutex_init(&pvdec->hw_lock);
	mutex_init(&pvdec->vdev_lock);
	mutex_init(&pvdec->vdev_mjpeg_lock);
	spin_lock_init(&pvdec->irq_lock);
	ida_init(&pvdec->stream_ida);
	init_waitqueue_head(&pvdec->hw_idle_wq);
	INIT_DELAYED_WORK(&pvdec->watchdog_work, pvdec_watchdog_work);
	platform_set_drvdata(pdev, pvdec);

	pvdec->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pvdec->regs)) {
		ret = PTR_ERR(pvdec->regs);
		goto err_free;
	}

	pvdec->irq = platform_get_irq(pdev, 0);
	if (pvdec->irq < 0) {
		ret = pvdec->irq;
		goto err_free;
	}

	pm_runtime_set_autosuspend_delay(&pdev->dev, PVDEC_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(&pdev->dev);
	pm_runtime_enable(&pdev->dev);
	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret < 0)
		goto err_pm;

	ret = pvdec_hw_probe_props(pvdec);
	if (ret)
		goto err_pm_put;

	ret = dma_set_mask_and_coherent(&pdev->dev,
					DMA_BIT_MASK(pvdec->props.addr_width));
	if (ret) {
		dev_err(&pdev->dev, "failed to set %u-bit DMA mask: %d\n",
			pvdec->props.addr_width, ret);
		goto err_pm_put;
	}

	ret = devm_request_threaded_irq(&pdev->dev, pvdec->irq,
					pvdec_hw_irq_handler,
					pvdec_hw_irq_thread,
					IRQF_SHARED, PVDEC_DRIVER_NAME, pvdec);
	if (ret)
		goto err_pm_put;

	pvdec->v4l2_dev.release = pvdec_dev_release;
	ret = v4l2_device_register(&pdev->dev, &pvdec->v4l2_dev);
	if (ret)
		goto err_irq;
	get_device(&pdev->dev);

	pvdec->m2m_dev = v4l2_m2m_init(&pvdec_m2m_ops);
	if (IS_ERR(pvdec->m2m_dev)) {
		ret = PTR_ERR(pvdec->m2m_dev);
		pvdec->m2m_dev = NULL;
		goto err_v4l2;
	}

	pvdec->m2m_dev_mjpeg = v4l2_m2m_init(&pvdec_m2m_ops);
	if (IS_ERR(pvdec->m2m_dev_mjpeg)) {
		ret = PTR_ERR(pvdec->m2m_dev_mjpeg);
		pvdec->m2m_dev_mjpeg = NULL;
		goto err_v4l2;
	}

	pvdec->mdev.dev = &pdev->dev;
	strscpy(pvdec->mdev.model, "Imagination PVDEC", sizeof(pvdec->mdev.model));
	pvdec->mdev.ops = &pvdec_media_ops;
	media_device_init(&pvdec->mdev);
	pvdec->mdev_init = true;
	pvdec->v4l2_dev.mdev = &pvdec->mdev;

	if (!pvdec_default_coded_fmt(pvdec, PVDEC_NODE_STATELESS) &&
	    !pvdec_default_coded_fmt(pvdec, PVDEC_NODE_JPEG)) {
		dev_err(&pdev->dev, "no supported codecs reported by hardware\n");
		ret = -ENODEV;
		goto err_v4l2;
	}

	if (pvdec_default_coded_fmt(pvdec, PVDEC_NODE_STATELESS)) {
		ret = pvdec_register_video_node(pvdec, &pvdec->vdev,
						pvdec->m2m_dev,
						&pvdec->vdev_lock,
						PVDEC_DRIVER_NAME);
		if (ret)
			goto err_v4l2;
	}

	if (pvdec_default_coded_fmt(pvdec, PVDEC_NODE_JPEG)) {
		ret = pvdec_register_video_node(pvdec, &pvdec->vdev_mjpeg,
						pvdec->m2m_dev_mjpeg,
						&pvdec->vdev_mjpeg_lock,
						PVDEC_DRIVER_NAME "-mjpeg");
		if (ret)
			goto err_unreg_vdev;
	}

	ret = media_device_register(&pvdec->mdev);
	if (ret)
		goto err_unreg_mjpeg;

	if (video_is_registered(&pvdec->vdev))
		dev_info(&pdev->dev, "registered /dev/video%d (stateless)\n",
			 pvdec->vdev.num);
	if (video_is_registered(&pvdec->vdev_mjpeg))
		dev_info(&pdev->dev, "registered /dev/video%d (mjpeg)\n",
			 pvdec->vdev_mjpeg.num);
	pm_runtime_put_autosuspend(&pdev->dev);
	return 0;

err_unreg_mjpeg:
	pvdec_mark_removing(pvdec);
	v4l2_m2m_suspend(pvdec->m2m_dev_mjpeg);
	if (video_is_registered(&pvdec->vdev_mjpeg)) {
		v4l2_m2m_unregister_media_controller(pvdec->m2m_dev_mjpeg);
		video_unregister_device(&pvdec->vdev_mjpeg);
	}
err_unreg_vdev:
	pvdec_mark_removing(pvdec);
	v4l2_m2m_suspend(pvdec->m2m_dev);
	if (video_is_registered(&pvdec->vdev)) {
		v4l2_m2m_unregister_media_controller(pvdec->m2m_dev);
		video_unregister_device(&pvdec->vdev);
	}
err_v4l2:
	cancel_delayed_work_sync(&pvdec->watchdog_work);
	scoped_guard(mutex, &pvdec->hw_lock)
		pvdec_hw_power_off(pvdec);
	devm_free_irq(&pdev->dev, pvdec->irq, pvdec);
	pm_runtime_put_sync_suspend(&pdev->dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	v4l2_device_unregister(&pvdec->v4l2_dev);
	v4l2_device_put(&pvdec->v4l2_dev);
	return ret;
err_irq:
	devm_free_irq(&pdev->dev, pvdec->irq, pvdec);
err_pm_put:
	pm_runtime_put_sync_suspend(&pdev->dev);
err_pm:
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
err_free:
	ida_destroy(&pvdec->stream_ida);
	mutex_destroy(&pvdec->vdev_mjpeg_lock);
	mutex_destroy(&pvdec->vdev_lock);
	mutex_destroy(&pvdec->hw_lock);
	kfree(pvdec);
	return ret;
}

static int pvdec_runtime_suspend(struct device *dev)
{
	struct pvdec_dev *pvdec = dev_get_drvdata(dev);
	bool was_on;

	scoped_guard(mutex, &pvdec->hw_lock) {
		was_on = pvdec->hw_on;
		pvdec_hw_power_off(pvdec);
	}
	if (was_on)
		synchronize_irq(pvdec->irq);
	clk_disable_unprepare(pvdec->clk);
	return 0;
}

static int pvdec_runtime_resume(struct device *dev)
{
	struct pvdec_dev *pvdec = dev_get_drvdata(dev);

	return clk_prepare_enable(pvdec->clk);
}

static int pvdec_suspend(struct device *dev)
{
	struct pvdec_dev *pvdec = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(pvdec->m2m_dev_mjpeg);
	v4l2_m2m_suspend(pvdec->m2m_dev);
	cancel_delayed_work_sync(&pvdec->watchdog_work);
	ret = pm_runtime_force_suspend(dev);
	if (ret) {
		v4l2_m2m_resume(pvdec->m2m_dev);
		v4l2_m2m_resume(pvdec->m2m_dev_mjpeg);
	}
	return ret;
}

static int pvdec_resume(struct device *dev)
{
	struct pvdec_dev *pvdec = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	v4l2_m2m_resume(pvdec->m2m_dev);
	v4l2_m2m_resume(pvdec->m2m_dev_mjpeg);
	return 0;
}

static void pvdec_remove(struct platform_device *pdev)
{
	struct pvdec_dev *pvdec = platform_get_drvdata(pdev);

	pvdec_mark_removing(pvdec);

	v4l2_m2m_suspend(pvdec->m2m_dev_mjpeg);
	v4l2_m2m_suspend(pvdec->m2m_dev);
	if (video_is_registered(&pvdec->vdev_mjpeg)) {
		v4l2_m2m_unregister_media_controller(pvdec->m2m_dev_mjpeg);
		video_unregister_device(&pvdec->vdev_mjpeg);
	}
	if (video_is_registered(&pvdec->vdev)) {
		v4l2_m2m_unregister_media_controller(pvdec->m2m_dev);
		video_unregister_device(&pvdec->vdev);
	}
	media_device_unregister(&pvdec->mdev);

	cancel_delayed_work_sync(&pvdec->watchdog_work);
	scoped_guard(mutex, &pvdec->hw_lock)
		pvdec_hw_power_off(pvdec);
	devm_free_irq(&pdev->dev, pvdec->irq, pvdec);
	pvdec_job_finish(pvdec, 0, false, false, false);

	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	if (!pm_runtime_status_suspended(&pdev->dev))
		pvdec_runtime_suspend(&pdev->dev);
	pm_runtime_set_suspended(&pdev->dev);
	v4l2_device_unregister(&pvdec->v4l2_dev);
	v4l2_device_put(&pvdec->v4l2_dev);
}

static const struct dev_pm_ops pvdec_pm_ops = {
	RUNTIME_PM_OPS(pvdec_runtime_suspend, pvdec_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pvdec_suspend, pvdec_resume)
};

static const struct of_device_id pvdec_of_match[] = {
	{ .compatible = "phytium,pe2204-vpu" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pvdec_of_match);

static struct platform_driver pvdec_driver = {
	.probe = pvdec_probe,
	.remove = pvdec_remove,
	.driver = {
		.name = PVDEC_DRIVER_NAME,
		.of_match_table = pvdec_of_match,
		.pm = pm_ptr(&pvdec_pm_ops),
	},
};
module_platform_driver(pvdec_driver);

MODULE_AUTHOR("Harry Bit <idleassetsd@gmail.com>");
MODULE_DESCRIPTION("Imagination PowerVR D5500 V4L2 Video Decoder");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_FIRMWARE(PVDEC_FW_NAME);
