// SPDX-License-Identifier: GPL-2.0
/*
 * Imagination PVDEC MJPEG / JPEG Codec backend.
 */
#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/string.h>
#include <media/v4l2-jpeg.h>

#include "pvdec.h"

/* MC cache config for HEVC-capable D5500 (cache_size=0x0C, ref_off=0x3C0) */
#define PVDEC_JPEG_MC_CACHE_CFG \
	(PVDEC_VDMC_MC_CACHE_HEVC_EN | \
	 FIELD_PREP(PVDEC_VDMC_MC_CACHE_REF_OFF_MASK, 0x3C0) | \
	 FIELD_PREP(PVDEC_VDMC_MC_CACHE_SIZE_MASK, 0x0C))

static void pvdec_jpeg_stop(struct pvdec_ctx *ctx)
{
	int i;

	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &ctx->aux_line_buf);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &ctx->intra_buf);
	for (i = 0; i < 2; i++)
		pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool,
					&ctx->fw_ctx_buf[i]);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->hdr_buf);
}

static int pvdec_jpeg_start(struct pvdec_ctx *ctx)
{
	int i, ret;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_jpeg_hdr),
				       &ctx->hdr_buf);
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
					       sizeof(struct pvdec_jpeg_ctx_data),
					       &ctx->fw_ctx_buf[i]);
		if (ret)
			goto err;
	}

	ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
				 PVDEC_INTRA_PIPE_SIZE, &ctx->intra_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
				 PVDEC_AUX_PIPE_SIZE, &ctx->aux_line_buf);
	if (ret)
		goto err;

	return 0;

err:
	pvdec_jpeg_stop(ctx);
	return ret;
}

static int pvdec_jpeg_parse_frame(struct pvdec_ctx *ctx,
				  struct vb2_v4l2_buffer *src, u32 len,
				  u8 dst_idc)
{
	struct v4l2_jpeg_scan_header scan = { 0 };
	struct v4l2_jpeg_header jhdr = { .scan = &scan };
	const u8 *src_data;
	u8 sof_chroma_idc = 0;
	u8 h0, v0, h1, v1, h2, v2;
	int ret;

	if (len < 4)
		return -EINVAL;

	src_data = pvdec_src_cpu_begin(ctx, src, &ret);
	if (!src_data)
		return ret ? ret : -EINVAL;

	ret = v4l2_jpeg_parse_header((void *)src_data, len, &jhdr);
	if (ret < 0) {
		ret = -EINVAL;
		goto out_cpu;
	}

	if (!jhdr.frame.width || !jhdr.frame.height ||
	    jhdr.frame.precision != 8 ||
	    jhdr.frame.num_components != 3 || !jhdr.sos.start ||
	    scan.num_components != 3) {
		ret = -EINVAL;
		goto out_cpu;
	}

	h0 = jhdr.frame.component[0].horizontal_sampling_factor;
	v0 = jhdr.frame.component[0].vertical_sampling_factor;
	h1 = jhdr.frame.component[1].horizontal_sampling_factor;
	v1 = jhdr.frame.component[1].vertical_sampling_factor;
	h2 = jhdr.frame.component[2].horizontal_sampling_factor;
	v2 = jhdr.frame.component[2].vertical_sampling_factor;

	if (!h1 || !v1 || h1 != h2 || v1 != v2 || (h0 % h1) || (v0 % v1)) {
		ret = -EINVAL;
		goto out_cpu;
	}

	if (h0 / h1 == 2 && v0 / v1 == 2) {
		sof_chroma_idc = 1; /* 4:2:0 */
	} else if (h0 / h1 == 2 && v0 / v1 == 1) {
		sof_chroma_idc = 2; /* 4:2:2 */
	} else if (h0 / h1 == 1 && v0 / v1 == 1) {
		sof_chroma_idc = 3; /* 4:4:4 */
	} else {
		ret = -EINVAL;
		goto out_cpu;
	}

	if (jhdr.frame.width > ctx->dst_fmt.width ||
	    jhdr.frame.height > ctx->dst_fmt.height ||
	    sof_chroma_idc != dst_idc) {
		ret = -EINVAL;
		goto out_cpu;
	}

	ret = 0;

out_cpu:
	pvdec_src_cpu_end(ctx, src);
	return ret;
}

static int pvdec_jpeg_run(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
			  struct vb2_v4l2_buffer *dst)
{
	struct pvdec_jpeg_hdr *hdr = ctx->hdr_buf.vaddr;
	struct pvdec_alt_cfg alt = { 0 };
	u32 plane_va[3] = { 0 };
	u32 bs_va, bs_len;
	u32 y_stride, uv_stride;
	u8 chroma_idc;
	u32 op_mode, trans_id;
	int cur_idx, prev_idx;
	u32 *p, *start;
	int ret;

	WRITE_ONCE(ctx->dst_field, V4L2_FIELD_NONE);
	pvdec_get_dst_strides(ctx, &y_stride, &uv_stride, &chroma_idc);

	ret = pvdec_map_capture_buf(ctx, dst, plane_va);
	if (ret)
		return ret;

	ret = pvdec_map_bitstream_buf(ctx, src, &bs_va, &bs_len);
	if (ret)
		return ret;

	ret = pvdec_jpeg_parse_frame(ctx, src, bs_len, chroma_idc);
	if (ret)
		return ret;

	memset(hdr, 0, sizeof(*hdr));
	hdr->primary.byte_offset[0] = plane_va[0];
	hdr->primary.byte_offset[1] = plane_va[1];
	hdr->primary.byte_offset[2] = plane_va[2];
	hdr->plane_offsets[0] = plane_va[0];
	hdr->plane_offsets[1] = plane_va[1];
	hdr->plane_offsets[2] = plane_va[2];
	hdr->hdr_sos_count = 1;

	op_mode = PVDEC_OP_MODE_USE_EXT_STRIDE |
		  FIELD_PREP(PVDEC_OP_MODE_CODEC_MASK, PVDEC_CODEC_JPEG) |
		  FIELD_PREP(PVDEC_OP_MODE_ASYNC_MASK, PVDEC_ASYNC_VDMC) |
		  PVDEC_OP_MODE_CHROMA_YUV;

	cur_idx = ctx->fw_ctx_idx;
	prev_idx = cur_idx ^ 1;
	memset(ctx->fw_ctx_buf[cur_idx].vaddr, 0, sizeof(struct pvdec_jpeg_ctx_data));

	trans_id = pvdec_make_trans_id(ctx);

	alt.recon_va[0] = plane_va[0];
	alt.recon_va[1] = plane_va[1];
	alt.recon_va[2] = plane_va[2];
	alt.chroma_strides_reg = FIELD_PREP(PVDEC_CHROMA_STRIDE_RECON_MASK,
					    uv_stride >> PVDEC_HW_ALIGN_SHIFT);
	alt.alt_rot_reg = PVDEC_ALT_ROT_EXT_STRIDE;

	start = ctx->ctrl_alloc_buf.vaddr;
	p = pvdec_begin_ctrl_alloc(ctx, trans_id, bs_va, bs_len,
				   sizeof(struct pvdec_jpeg_hdr),
				   cur_idx, prev_idx, !ctx->first_pic,
				   0, &alt, NULL);

	/* 4. Rendec blocks */
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_MC_CACHE_CFG,
				  PVDEC_JPEG_MC_CACHE_CFG);
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_EXT_ROW_STRIDE,
				  ALIGN_DOWN(y_stride, PVDEC_HW_ALIGN));
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_CHROMA_ROW_STRIDE,
				  alt.chroma_strides_reg);
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_ALT_OUTPUT_CTRL, 0);

	/* 5. Completion */
	*p++ = PVDEC_CMD_COMPLETION;

	/* Ensure control/header writes are visible before submitting MTX message */
	dma_wmb();

	return pvdec_submit_parse_msg(ctx, trans_id, (u32)(p - start),
				      op_mode, 0,
				      DIV_ROUND_UP(ctx->dst_fmt.width, 16) *
				      DIV_ROUND_UP(ctx->dst_fmt.height, 16), 0);
}

const struct pvdec_codec_ops pvdec_jpeg_ops = {
	.start = pvdec_jpeg_start,
	.stop = pvdec_jpeg_stop,
	.run = pvdec_jpeg_run,
};
