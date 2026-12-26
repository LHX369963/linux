// SPDX-License-Identifier: GPL-2.0
/*
 * Imagination PVDEC H.264 V4L2 Stateless Codec backend.
 */
#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/string.h>

#include "pvdec.h"
#include "pvdec_h264_vlc.h"

#define PVDEC_H264_SGM_SIZE		3600
#define PVDEC_H264_MB_PARAM_BYTES	0x80
#define PVDEC_H264_PROFILE_IDC_BASELINE	66
#define PVDEC_H264_PROFILE_IDC_MAIN	77
#define PVDEC_H264_PROFILE_IDC_EXTENDED	88
#define PVDEC_H264_FW_PROFILE_BASELINE	0
#define PVDEC_H264_FW_PROFILE_MAIN	1
#define PVDEC_H264_FW_PROFILE_HIGH	2
#define PVDEC_VLC_OP_MASK		GENMASK(15, 12)
#define PVDEC_VLC_WIDTH_MASK		GENMASK(11, 9)
#define PVDEC_VLC_VAL_MASK		GENMASK(8, 0)
#define PVDEC_VLC_ADDR_MASK		GENMASK(10, 0)
#define PVDEC_VLC_INIT_WIDTH_MASK	GENMASK(2, 0)
#define PVDEC_VLC_INIT_OP_MASK		GENMASK(1, 0)
#define PVDEC_VLC_ADDR0_MAX_ENTRIES	32

static const u16 h264_vlc_index_data[38][3] = {
	{ 2, 5, 0   }, { 0, 3, 76  }, { 0, 3, 160 }, { 0, 2, 231 },
	{ 2, 2, 244 }, { 2, 5, 261 }, { 2, 5, 301 }, { 0, 2, 326 },
	{ 0, 2, 345 }, { 0, 2, 363 }, { 0, 2, 379 }, { 0, 2, 394 },
	{ 0, 2, 406 }, { 0, 1, 418 }, { 0, 1, 429 }, { 0, 1, 438 },
	{ 2, 2, 446 }, { 2, 2, 452 }, { 2, 1, 456 }, { 0, 0, 459 },
	{ 0, 0, 461 }, { 2, 2, 463 }, { 2, 1, 467 }, { 0, 0, 470 },
	{ 0, 0, 472 }, { 2, 1, 474 }, { 0, 1, 477 }, { 0, 1, 481 },
	{ 1, 1, 487 }, { 0, 2, 494 }, { 0, 2, 502 }, { 2, 4, 520 },
	{ 2, 2, 526 }, { 0, 1, 530 }, { 1, 2, 534 }, { 0, 0, 538 },
	{ 0, 0, 540 }, { 0, 0, 542 },
};

int pvdec_h264_init_vlc(struct pvdec_dev *pvdec)
{
	u32 entries = ARRAY_SIZE(h264_vlc_table_data);
	size_t bytes = ALIGN((size_t)entries * sizeof(u16), 4);
	u16 *packed;
	u32 i;
	int ret;

	ret = pvdec_buf_alloc_pages(pvdec, bytes, &pvdec->h264_vlc_buf, true);
	if (ret)
		return ret;

	dma_sync_sgtable_for_cpu(pvdec->dev, pvdec->h264_vlc_buf.sgt,
				 DMA_BIDIRECTIONAL);
	packed = pvdec->h264_vlc_buf.vaddr;
	for (i = 0; i < entries; i++) {
		packed[i] = FIELD_PREP(PVDEC_VLC_OP_MASK,
				       h264_vlc_table_data[i][0]) |
			    FIELD_PREP(PVDEC_VLC_WIDTH_MASK,
				       h264_vlc_table_data[i][1]) |
			    FIELD_PREP(PVDEC_VLC_VAL_MASK,
				       h264_vlc_table_data[i][2]);
	}
	dma_sync_sgtable_for_device(pvdec->dev, pvdec->h264_vlc_buf.sgt,
				    DMA_BIDIRECTIONAL);
	pvdec->h264_vlc_bytes = bytes;
	return 0;
}

static u32 *pvdec_h264_append_vlc_cmds(u32 *p, u32 vlc_va, u32 vlc_bytes)
{
	int num_indices = ARRAY_SIZE(h264_vlc_index_data);
	u32 *hdr, reg_val;
	int i, wc;

	/* VLC table DMA */
	*p++ = PVDEC_CMD_DMA | FIELD_PREP(PVDEC_CMD_DMA_SIZE_MASK, vlc_bytes);
	*p++ = vlc_va;

	/* VLC_TABLE_ADDR0/16: 2 entries/word, shift 11 */
	hdr = p++;
	*hdr = PVDEC_CMD_REGISTER_BLOCK | PVDEC_CMD_REG_FLAG_VLC | MSVDX_VEC_VLC_ADDR0;
	wc = 0;
	reg_val = 0;
	for (i = 0; i < num_indices; i++) {
		reg_val |= (h264_vlc_index_data[i][2] & PVDEC_VLC_ADDR_MASK) <<
			   ((i % 2) * 11);
		if (i == PVDEC_VLC_ADDR0_MAX_ENTRIES) {
			*hdr |= FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, wc);
			hdr = p++;
			*hdr = PVDEC_CMD_REGISTER_BLOCK | PVDEC_CMD_REG_FLAG_VLC |
			       MSVDX_VEC_VLC_ADDR16;
			wc = 0;
		}
		if ((i % 2) == 1 || i == num_indices - 1) {
			*p++ = reg_val;
			wc++;
			reg_val = 0;
		}
	}
	*hdr |= FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, wc);

	/* INITIAL_WIDTH0: 10 entries/word, shift 3 */
	hdr = p++;
	*hdr = PVDEC_CMD_REGISTER_BLOCK | PVDEC_CMD_REG_FLAG_VLC | MSVDX_VEC_VLC_WIDTH0;
	wc = 0;
	reg_val = 0;
	for (i = 0; i < num_indices; i++) {
		reg_val |= (h264_vlc_index_data[i][1] & PVDEC_VLC_INIT_WIDTH_MASK) <<
			   ((i % 10) * 3);
		if ((i % 10) == 9 || i == num_indices - 1) {
			*p++ = reg_val;
			wc++;
			reg_val = 0;
		}
	}
	*hdr |= FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, wc);

	/* INITIAL_OPCODE0: 16 entries/word, shift 2 */
	hdr = p++;
	*hdr = PVDEC_CMD_REGISTER_BLOCK | PVDEC_CMD_REG_FLAG_VLC | MSVDX_VEC_VLC_OPCODE0;
	wc = 0;
	reg_val = 0;
	for (i = 0; i < num_indices; i++) {
		reg_val |= (h264_vlc_index_data[i][0] & PVDEC_VLC_INIT_OP_MASK) <<
			   ((i % 16) * 2);
		if ((i % 16) == 15 || i == num_indices - 1) {
			*p++ = reg_val;
			wc++;
			reg_val = 0;
		}
	}
	*hdr |= FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, wc);

	return p;
}

static void pvdec_h264_stop(struct pvdec_ctx *ctx)
{
	int i;

	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->h264_sgm_buf);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &ctx->aux_line_buf);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &ctx->intra_buf);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->pps_buf);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->seq_buf);
	for (i = 0; i < 2; i++)
		pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool,
					&ctx->fw_ctx_buf[i]);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->hdr_buf);
}

static int pvdec_h264_start(struct pvdec_ctx *ctx)
{
	int i, ret;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_h264_hdr),
				       &ctx->hdr_buf);
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
					       sizeof(struct pvdec_h264_ctx_data),
					       &ctx->fw_ctx_buf[i]);
		if (ret)
			goto err;
	}

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_h264_sps),
				       &ctx->seq_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_h264_pps),
				       &ctx->pps_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
				 PVDEC_INTRA_PIPE_SIZE, &ctx->intra_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
				 PVDEC_AUX_PIPE_SIZE, &ctx->aux_line_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       PVDEC_H264_SGM_SIZE, &ctx->h264_sgm_buf);
	if (ret)
		goto err;

	return 0;

err:
	pvdec_h264_stop(ctx);
	return ret;
}

static void pvdec_h264_fill_sps(struct pvdec_h264_sps *fw_sps,
				const struct v4l2_ctrl_h264_sps *sps)
{
	int i;

	memset(fw_sps, 0, sizeof(*fw_sps));
	fw_sps->profile_idc = sps->profile_idc;
	fw_sps->chroma_format_idc = sps->chroma_format_idc;
	fw_sps->separate_colour_plane_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE);
	fw_sps->bit_depth_luma_minus8 = sps->bit_depth_luma_minus8;
	fw_sps->bit_depth_chroma_minus8 = sps->bit_depth_chroma_minus8;
	fw_sps->delta_pic_order_always_zero_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO);
	fw_sps->log2_max_pic_order_cnt_lsb = sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
	fw_sps->max_num_ref_frames = sps->max_num_ref_frames;
	fw_sps->log2_max_frame_num = sps->log2_max_frame_num_minus4 + 4;
	fw_sps->pic_order_cnt_type = sps->pic_order_cnt_type;
	fw_sps->frame_mbs_only_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY);
	fw_sps->gaps_in_frame_num_value_allowed_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED);
	fw_sps->constraint_set_flags = sps->constraint_set_flags;
	fw_sps->level_idc = sps->level_idc;
	fw_sps->num_ref_frames_in_pic_order_cnt_cycle =
		sps->num_ref_frames_in_pic_order_cnt_cycle;
	fw_sps->mb_adaptive_frame_field_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
	fw_sps->offset_for_non_ref_pic = sps->offset_for_non_ref_pic;
	fw_sps->offset_for_top_to_bottom_field = sps->offset_for_top_to_bottom_field;
	fw_sps->pic_width_in_mbs_minus1 = sps->pic_width_in_mbs_minus1;
	fw_sps->pic_height_in_map_units_minus1 = sps->pic_height_in_map_units_minus1;
	fw_sps->direct_8x8_inference_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE);
	fw_sps->qpprime_y_zero_transform_bypass_flag =
		!!(sps->flags & V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS);

	for (i = 0; i < min_t(int, sps->num_ref_frames_in_pic_order_cnt_cycle, 255); i++)
		fw_sps->offset_for_ref_frame[i] = sps->offset_for_ref_frame[i];

	fw_sps->max_dec_frame_buffering = max_t(u8, sps->max_num_ref_frames, 16);
	fw_sps->num_reorder_frames = fw_sps->max_dec_frame_buffering;
}

static void pvdec_h264_fill_pps(struct pvdec_h264_pps *fw_pps,
				const struct v4l2_ctrl_h264_pps *pps,
				const struct v4l2_ctrl_h264_scaling_matrix *sm)
{
	memset(fw_pps, 0, sizeof(*fw_pps));
	fw_pps->deblocking_filter_control_present_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT);
	fw_pps->transform_8x8_mode_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE);
	fw_pps->entropy_coding_mode_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE);
	fw_pps->redundant_pic_cnt_present_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT);
	fw_pps->weighted_bipred_idc = pps->weighted_bipred_idc;
	fw_pps->weighted_pred_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED);
	fw_pps->pic_order_present_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT);
	fw_pps->pic_init_qp = pps->pic_init_qp_minus26 + 26;
	fw_pps->constrained_intra_pred_flag =
		!!(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED);
	fw_pps->num_ref_lx_active_minus1[0] = pps->num_ref_idx_l0_default_active_minus1;
	fw_pps->num_ref_lx_active_minus1[1] = pps->num_ref_idx_l1_default_active_minus1;
	fw_pps->chroma_qp_index_offset = pps->chroma_qp_index_offset;
	fw_pps->second_chroma_qp_index_offset = pps->second_chroma_qp_index_offset;

	if (sm && sm->scaling_list_4x4[0][0]) {
		memcpy(fw_pps->scalinglist4x4, sm->scaling_list_4x4,
		       sizeof(fw_pps->scalinglist4x4));
		memcpy(fw_pps->scalinglist8x8, sm->scaling_list_8x8,
		       sizeof(fw_pps->scalinglist8x8));
	} else {
		memset(fw_pps->scalinglist4x4, 16, sizeof(fw_pps->scalinglist4x4));
		memset(fw_pps->scalinglist8x8, 16, sizeof(fw_pps->scalinglist8x8));
	}
}

static void pvdec_h264_sync_dpb(struct pvdec_ctx *ctx,
				struct pvdec_h264_ctx_data *prev_ctx,
				const struct v4l2_ctrl_h264_decode_params *dp_val,
				bool use_alt)
{
	unsigned int i, j;

	/*
	 * Ensure userspace reference CAPTURE buffers are mapped in the
	 * MMU and synchronize matching firmware DPB primary plane VAs.
	 */
	for (i = 0; i < ARRAY_SIZE(dp_val->dpb); i++) {
		const struct v4l2_h264_dpb_entry *e = &dp_val->dpb[i];
		struct pvdec_vb2_buf *ref_pbuf = NULL;
		u32 ref_va[3] = { 0 };

		if (!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;
		if (pvdec_map_ref_by_ts(ctx, e->reference_ts,
					ref_va, &ref_pbuf))
			continue;
		if (use_alt && ref_pbuf && ref_pbuf->recon_buf.dev_va)
			continue;
		for (j = 0; j < PVDEC_H264_MAX_DPB; j++) {
			struct pvdec_h264_pic *dp = &prev_ctx->dpb[j];

			if (dp->ref_status_frame == PVDEC_H264_REF_UNUSED &&
			    dp->ref_status_top == PVDEC_H264_REF_UNUSED &&
			    dp->ref_status_bottom == PVDEC_H264_REF_UNUSED)
				continue;
			if (dp->top_field_order_count == e->top_field_order_cnt &&
			    dp->bottom_field_order_count == e->bottom_field_order_cnt) {
				dp->primary.byte_offset[0] = ref_va[0];
				dp->primary.byte_offset[1] = ref_va[1];
				break;
			}
		}
	}
}

static int pvdec_h264_run(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
			  struct vb2_v4l2_buffer *dst)
{
	struct pvdec_dev *pvdec = ctx->dev;
	struct pvdec_vb2_buf *dst_pbuf = to_pvdec_buf(dst);
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_scaling_matrix *sm;
	struct pvdec_h264_hdr *hdr = ctx->hdr_buf.vaddr;
	struct pvdec_vdec_ext_cmd *ext;
	struct pvdec_alt_cfg alt;
	u32 plane_va[3] = { 0 };
	u32 bs_va, bs_len;
	u32 y_stride, uv_stride;
	u8 chroma_idc;
	u32 w, h, coded_w, coded_h, mb_num, mb_param_size;
	u32 op_mode, ext_op_mode, disp_pic_size, codec_profile;
	u32 trans_id;
	bool send_seq;
	int cur_idx, prev_idx;
	u32 *p, *start;
	int ret;

	bool is_idr = false;
	struct v4l2_ctrl_h264_decode_params dp_val;
	bool has_dp = false;

	if (pvdec_read_ctrl(ctx->ctrl_h264_sps, &ctx->ctrl_scratch.h264.sps,
			    sizeof(ctx->ctrl_scratch.h264.sps)) ||
	    pvdec_read_ctrl(ctx->ctrl_h264_pps, &ctx->ctrl_scratch.h264.pps,
			    sizeof(ctx->ctrl_scratch.h264.pps)))
		return -EINVAL;
	sps = &ctx->ctrl_scratch.h264.sps;
	pps = &ctx->ctrl_scratch.h264.pps;
	sm = pvdec_read_ctrl(ctx->ctrl_h264_sm, &ctx->ctrl_scratch.h264.sm,
			     sizeof(ctx->ctrl_scratch.h264.sm)) ?
	     NULL : &ctx->ctrl_scratch.h264.sm;
	if (!pvdec_read_ctrl(ctx->ctrl_h264_dp, &dp_val, sizeof(dp_val))) {
		has_dp = true;
		is_idr = !!(dp_val.flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC);
	}

	pvdec_get_dst_strides(ctx, &y_stride, &uv_stride, &chroma_idc);

	w = ((u32)sps->pic_width_in_mbs_minus1 + 1) * 16;
	h = ((u32)sps->pic_height_in_map_units_minus1 + 1) * 16 *
	    ((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ? 1 : 2);

	if (w < PVDEC_MIN_WIDTH || h < PVDEC_MIN_HEIGHT ||
	    w > pvdec->props.max_width || h > pvdec->props.max_height ||
	    sps->bit_depth_luma_minus8 > 2 || sps->bit_depth_chroma_minus8 > 2 ||
	    sps->chroma_format_idc != chroma_idc ||
	    sps->pic_order_cnt_type > 2 ||
	    sps->max_num_ref_frames > 16 ||
	    sps->log2_max_frame_num_minus4 > 12 ||
	    sps->log2_max_pic_order_cnt_lsb_minus4 > 12 ||
	    !pvdec_check_bit_depth(ctx, sps->bit_depth_luma_minus8,
				   sps->bit_depth_chroma_minus8))
		return -EINVAL;

	WRITE_ONCE(ctx->dst_field,
		   (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ?
		   V4L2_FIELD_NONE : V4L2_FIELD_INTERLACED);

	ret = pvdec_map_capture_buf(ctx, dst, plane_va);
	if (ret)
		return ret;

	ret = pvdec_map_bitstream_buf(ctx, src, &bs_va, &bs_len);
	if (ret)
		return ret;

	ret = pvdec_prepare_alt_output(ctx, dst_pbuf, w, h,
				       sps->bit_depth_luma_minus8,
				       sps->bit_depth_chroma_minus8,
				       chroma_idc, plane_va,
				       y_stride, uv_stride, &alt);
	if (ret)
		return ret;

	mb_num = (w / 16) * (h / 16);
	mb_param_size = ALIGN(mb_num * PVDEC_H264_MB_PARAM_BYTES, PVDEC_HW_ALIGN);
	if (sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE)
		mb_param_size *= 3;

	ret = pvdec_buf_ensure_sg(ctx, ctx->mmu->stream_pool,
				  &dst_pbuf->mb_param, mb_param_size);
	if (ret)
		return ret;

	pvdec_h264_fill_sps(ctx->seq_buf.vaddr, sps);
	pvdec_h264_fill_pps(ctx->pps_buf.vaddr, pps, sm);

	memset(hdr, 0, sizeof(*hdr));
	hdr->primary.byte_offset[0] = alt.recon_va[0];
	hdr->primary.byte_offset[1] = alt.recon_va[1];
	hdr->primary.byte_offset[2] = alt.recon_va[2];
	hdr->alternate.byte_offset[0] = alt.alt_va[0];
	hdr->alternate.byte_offset[1] = alt.alt_va[1];
	hdr->alternate.byte_offset[2] = alt.alt_va[2];
	hdr->mbparams_base_address = dst_pbuf->mb_param.dev_va;
	hdr->mbparams_size_per_plane = ALIGN_DOWN(dst_pbuf->mb_param.size / 3,
						  PVDEC_HW_ALIGN);
	hdr->slicegroupmap_base_address = ctx->h264_sgm_buf.dev_va;
	hdr->disable_mvc = 1;

	coded_w = w - 1;
	coded_h = h - 1;
	disp_pic_size = FIELD_PREP(PVDEC_DISP_SIZE_H_MASK,
				   coded_h & FIELD_MAX(PVDEC_DISP_SIZE_H_MASK)) |
			FIELD_PREP(PVDEC_DISP_SIZE_W_MASK,
				   coded_w & FIELD_MAX(PVDEC_DISP_SIZE_W_MASK));

	if (sps->profile_idc == PVDEC_H264_PROFILE_IDC_BASELINE)
		codec_profile = PVDEC_H264_FW_PROFILE_BASELINE;
	else if (sps->profile_idc == PVDEC_H264_PROFILE_IDC_MAIN ||
		 sps->profile_idc == PVDEC_H264_PROFILE_IDC_EXTENDED)
		codec_profile = PVDEC_H264_FW_PROFILE_MAIN;
	else
		codec_profile = PVDEC_H264_FW_PROFILE_HIGH;

	op_mode = PVDEC_OP_MODE_USE_EXT_STRIDE |
		  (pvdec_is_vu_order(ctx) ? PVDEC_OP_MODE_VU_ORDER : 0) |
		  FIELD_PREP(PVDEC_OP_MODE_PROFILE_MASK, codec_profile) |
		  FIELD_PREP(PVDEC_OP_MODE_CODEC_MASK, PVDEC_CODEC_H264) |
		  ((sps->chroma_format_idc &&
		    !(sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE)) ?
		   PVDEC_OP_MODE_CHROMA_YUV : 0);

	ext_op_mode = FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_BD_MASK,
				 sps->bit_depth_chroma_minus8) |
		      FIELD_PREP(PVDEC_EXT_OPMODE_LUMA_BD_MASK,
				 sps->bit_depth_luma_minus8) |
		      FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_IDC_MASK, chroma_idc);

	send_seq = ctx->first_pic || !ctx->has_last_sps || is_idr ||
		   ctx->hw_reset_gen != pvdec->hw_reset_gen ||
		   memcmp(&ctx->last_sps.h264, sps, sizeof(*sps)) != 0;
	if (send_seq) {
		ctx->last_sps.h264 = *sps;
		ctx->has_last_sps = true;
		ctx->hw_reset_gen = pvdec->hw_reset_gen;
	}

	cur_idx = ctx->fw_ctx_idx;
	prev_idx = cur_idx ^ 1;
	if (send_seq)
		memset(ctx->fw_ctx_buf[cur_idx].vaddr, 0,
		       sizeof(struct pvdec_h264_ctx_data));
	else if (has_dp)
		pvdec_h264_sync_dpb(ctx, ctx->fw_ctx_buf[prev_idx].vaddr,
				    &dp_val, alt.use_alt);

	trans_id = pvdec_make_trans_id(ctx);

	/* Build ctrl_alloc command buffer */
	start = ctx->ctrl_alloc_buf.vaddr;
	p = pvdec_begin_ctrl_alloc(ctx, trans_id, bs_va, bs_len,
				   sizeof(struct pvdec_h264_hdr),
				   cur_idx, prev_idx, !send_seq,
				   ext_op_mode, &alt, &ext);
	ext->seq_addr = send_seq ? ctx->seq_buf.dev_va : 0;
	ext->pps_addr = ctx->pps_buf.dev_va;
	ext->display_picture_size = disp_pic_size;

	/* 4. VLC DMA & register blocks */
	p = pvdec_h264_append_vlc_cmds(p, PVDEC_VA_H264_VLC_BASE,
				       pvdec->h264_vlc_bytes);

	/* 5. Rendec blocks: row strides and alt output control */
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_EXT_ROW_STRIDE,
				  ALIGN_DOWN(alt.recon_y_stride, PVDEC_HW_ALIGN));
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_CHROMA_ROW_STRIDE,
				  alt.chroma_strides_reg);
	p = pvdec_emit_rendec_reg(p, PVDEC_VDMC_ALT_OUTPUT_CTRL,
				  alt.alt_ctrl_reg);
	p = pvdec_append_scaler_cmds(p, &alt);

	/* 6. Completion */
	*p++ = PVDEC_CMD_COMPLETION;

	/* Ensure control/header writes are visible before submitting MTX message */
	dma_wmb();

	return pvdec_submit_parse_msg(ctx, trans_id, (u32)(p - start),
				      op_mode, 0, mb_num,
				      alt.use_alt ? PVDEC_FW_DEVA_FORCE_ALT_OUTPUT : 0);
}

const struct pvdec_codec_ops pvdec_h264_ops = {
	.start = pvdec_h264_start,
	.stop = pvdec_h264_stop,
	.run = pvdec_h264_run,
};
