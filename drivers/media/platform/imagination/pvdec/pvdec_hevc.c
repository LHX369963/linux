// SPDX-License-Identifier: GPL-2.0
/*
 * Imagination PVDEC HEVC (H.265) V4L2 Stateless Codec backend.
 */
#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/string.h>

#include "pvdec.h"

#define PVDEC_HEVC_AUX_SIZE		SZ_512K
/* MEM2REG pipe-mask broadcast tag (0xF) resolved by firmware */
#define PVDEC_HEVC_PIPE_MASK		GENMASK(19, 16)

static void pvdec_hevc_buf_sizes(u32 w, u32 h,
				 size_t *intra_size, size_t *genc_size)
{
	u32 aw = ALIGN(w, 64);
	u32 ah = ALIGN(h, 64);
	size_t genc;

	*intra_size = max_t(size_t, 4 * aw * 2, PAGE_SIZE);
	/* Worst-case 4:2:2 8-bit: 512 bytes/MB */
	genc = ALIGN(2ULL * 512 * (aw / 16) * (ah / 16) / 4, PAGE_SIZE);
	*genc_size = max_t(size_t, genc, SZ_64K);
}

/* Zigzag inverse scan tables for HEVC scaling list packing */
static const u8 hevc_inv_zz_scan4[16] = {
	0, 4, 1, 8, 5, 2, 12, 9, 6, 3, 13, 10, 7, 14, 11, 15,
};

static const u8 hevc_inv_zz_scan8[64] = {
	 0,  8,  1, 16,  9,  2, 24, 17, 10,  3, 32, 25, 18, 11,  4, 40,
	33, 26, 19, 12,  5, 48, 41, 34, 27, 20, 13,  6, 56, 49, 42, 35,
	28, 21, 14,  7, 57, 50, 43, 36, 29, 22, 15, 58, 51, 44, 37, 30,
	23, 59, 52, 45, 38, 31, 60, 53, 46, 39, 61, 54, 47, 62, 55, 63,
};

static void pvdec_hevc_stop(struct pvdec_ctx *ctx)
{
	int i;

	for (i = 0; i < 4; i++)
		pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool,
				  &ctx->hevc_genc_buf[i]);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->hevc_info_buf);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &ctx->aux_line_buf);
	pvdec_buf_free_sg(ctx->mmu, ctx->mmu->stream_pool, &ctx->intra_buf);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->pps_buf);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->seq_buf);
	for (i = 0; i < 2; i++)
		pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool,
					&ctx->fw_ctx_buf[i]);
	pvdec_buf_free_coherent(ctx->mmu, ctx->mmu->stream_pool, &ctx->hdr_buf);
}

static int pvdec_hevc_start(struct pvdec_ctx *ctx)
{
	struct pvdec_dev *pvdec = ctx->dev;
	size_t intra_size, genc_size;
	int i, ret;

	pvdec_hevc_buf_sizes(ctx->dst_fmt.width, ctx->dst_fmt.height,
			     &intra_size, &genc_size);

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_hevc_hdr),
				       &ctx->hdr_buf);
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
					       sizeof(struct pvdec_hevc_ctx_data),
					       &ctx->fw_ctx_buf[i]);
		if (ret)
			goto err;
	}

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_hevc_sps),
				       &ctx->seq_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       sizeof(struct pvdec_hevc_pps),
				       &ctx->pps_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
				 intra_size, &ctx->intra_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
				 PVDEC_HEVC_AUX_SIZE, &ctx->aux_line_buf);
	if (ret)
		goto err;

	ret = pvdec_buf_alloc_coherent(ctx->mmu, ctx->mmu->stream_pool,
				       PVDEC_HEVC_INFO_SIZE, &ctx->hevc_info_buf);
	if (ret)
		goto err;

	for (i = 0; i < 4; i++) {
		ret = pvdec_buf_alloc_sg(ctx->mmu, ctx->mmu->stream_pool,
					 genc_size, &ctx->hevc_genc_buf[i]);
		if (ret)
			goto err;
	}

	ctx->hevc_genc_id = atomic_inc_return(&pvdec->genc_id_gen);
	return 0;

err:
	pvdec_hevc_stop(ctx);
	return ret;
}

static int pvdec_hevc_fill_st_rps(struct pvdec_hevc_sps *fw_sps,
				  const struct v4l2_ctrl_hevc_ext_sps_st_rps *st_rps,
				  unsigned int count)
{
	unsigned int idx;

	for (idx = 0; idx < count; idx++) {
		const struct v4l2_ctrl_hevc_ext_sps_st_rps *in = &st_rps[idx];
		struct pvdec_hevc_st_rps *out = &fw_sps->st_rps_list[idx];
		unsigned int i;

		if (in->flags & V4L2_HEVC_EXT_SPS_ST_RPS_FLAG_INTER_REF_PIC_SET_PRED) {
			const struct pvdec_hevc_st_rps *ref;
			unsigned int ref_idx;
			s32 delta_rps;
			int j;

			if ((unsigned int)in->delta_idx_minus1 + 1 > idx)
				return -EINVAL;

			ref_idx = idx - (in->delta_idx_minus1 + 1);
			ref = &fw_sps->st_rps_list[ref_idx];
			delta_rps = (1 - 2 * (s32)(in->delta_rps_sign & 1)) *
				    ((s32)in->abs_delta_rps_minus1 + 1);

			i = 0;
			for (j = (int)ref->num_positive_pics - 1; j >= 0; j--) {
				s32 dpoc = ref->delta_poc_s1[j] + delta_rps;
				unsigned int bit = ref->num_negative_pics + j;

				if (dpoc < 0 && (in->use_delta_flag & BIT(bit))) {
					if (i >= PVDEC_HEVC_MAX_REFS)
						return -EINVAL;
					out->delta_poc_s0[i] = (s16)dpoc;
					out->used_by_curr_s0[i++] =
						!!(in->used_by_curr_pic & BIT(bit));
				}
			}
			if (delta_rps < 0 &&
			    (in->use_delta_flag & BIT(ref->num_delta_pocs))) {
				if (i >= PVDEC_HEVC_MAX_REFS)
					return -EINVAL;
				out->delta_poc_s0[i] = (s16)delta_rps;
				out->used_by_curr_s0[i++] =
					!!(in->used_by_curr_pic & BIT(ref->num_delta_pocs));
			}
			for (j = 0; j < ref->num_negative_pics; j++) {
				s32 dpoc = ref->delta_poc_s0[j] + delta_rps;

				if (dpoc < 0 && (in->use_delta_flag & BIT(j))) {
					if (i >= PVDEC_HEVC_MAX_REFS)
						return -EINVAL;
					out->delta_poc_s0[i] = (s16)dpoc;
					out->used_by_curr_s0[i++] =
						!!(in->used_by_curr_pic & BIT(j));
				}
			}
			out->num_negative_pics = (u8)i;

			i = 0;
			for (j = (int)ref->num_negative_pics - 1; j >= 0; j--) {
				s32 dpoc = ref->delta_poc_s0[j] + delta_rps;

				if (dpoc > 0 && (in->use_delta_flag & BIT(j))) {
					if (i >= PVDEC_HEVC_MAX_REFS)
						return -EINVAL;
					out->delta_poc_s1[i] = (s16)dpoc;
					out->used_by_curr_s1[i++] =
						!!(in->used_by_curr_pic & BIT(j));
				}
			}
			if (delta_rps > 0 &&
			    (in->use_delta_flag & BIT(ref->num_delta_pocs))) {
				if (i >= PVDEC_HEVC_MAX_REFS)
					return -EINVAL;
				out->delta_poc_s1[i] = (s16)delta_rps;
				out->used_by_curr_s1[i++] =
					!!(in->used_by_curr_pic & BIT(ref->num_delta_pocs));
			}
			for (j = 0; j < ref->num_positive_pics; j++) {
				s32 dpoc = ref->delta_poc_s1[j] + delta_rps;
				unsigned int bit = ref->num_negative_pics + j;

				if (dpoc > 0 && (in->use_delta_flag & BIT(bit))) {
					if (i >= PVDEC_HEVC_MAX_REFS)
						return -EINVAL;
					out->delta_poc_s1[i] = (s16)dpoc;
					out->used_by_curr_s1[i++] =
						!!(in->used_by_curr_pic & BIT(bit));
				}
			}
			out->num_positive_pics = (u8)i;
		} else {
			if ((unsigned int)in->num_negative_pics +
			    in->num_positive_pics > PVDEC_HEVC_MAX_REFS)
				return -EINVAL;

			out->num_negative_pics = in->num_negative_pics;
			out->num_positive_pics = in->num_positive_pics;
			for (i = 0; i < in->num_negative_pics; i++) {
				s32 prev = i ? out->delta_poc_s0[i - 1] : 0;

				out->delta_poc_s0[i] =
					(s16)(prev - ((s32)in->delta_poc_s0_minus1[i] + 1));
				out->used_by_curr_s0[i] =
					!!(in->used_by_curr_pic & BIT(i));
			}
			for (i = 0; i < in->num_positive_pics; i++) {
				s32 prev = i ? out->delta_poc_s1[i - 1] : 0;

				out->delta_poc_s1[i] =
					(s16)(prev + ((s32)in->delta_poc_s1_minus1[i] + 1));
				out->used_by_curr_s1[i] =
					!!(in->used_by_curr_pic &
					   BIT(in->num_negative_pics + i));
			}
		}

		out->num_delta_pocs = out->num_negative_pics + out->num_positive_pics;
		if (out->num_delta_pocs > PVDEC_HEVC_MAX_REFS)
			return -EINVAL;
	}

	return 0;
}

static int pvdec_hevc_fill_sps(struct pvdec_hevc_sps *fw_sps,
			       const struct v4l2_ctrl_hevc_sps *sps,
			       const struct v4l2_ctrl_hevc_ext_sps_st_rps *st_rps,
			       unsigned int st_rps_elems,
			       const struct v4l2_ctrl_hevc_ext_sps_lt_rps *lt_rps,
			       unsigned int lt_rps_elems)
{
	u32 min_cb_log2, ctb_log2, ctb_size;
	unsigned int i;
	int ret;

	if (sps->log2_min_luma_coding_block_size_minus3 > 3 ||
	    sps->log2_diff_max_min_luma_coding_block_size > 3 ||
	    sps->log2_max_pic_order_cnt_lsb_minus4 > 12 ||
	    sps->bit_depth_luma_minus8 > 2 ||
	    sps->bit_depth_chroma_minus8 > 2 ||
	    sps->num_short_term_ref_pic_sets > PVDEC_HEVC_MAX_ST_RPS ||
	    sps->num_long_term_ref_pics_sps > PVDEC_HEVC_MAX_LT_REFS)
		return -EINVAL;

	min_cb_log2 = (u32)sps->log2_min_luma_coding_block_size_minus3 + 3;
	ctb_log2 = min_cb_log2 + sps->log2_diff_max_min_luma_coding_block_size;
	if (ctb_log2 < 4 || ctb_log2 > 6)
		return -EINVAL;
	ctb_size = 1U << ctb_log2;

	memset(fw_sps, 0, sizeof(*fw_sps));
	fw_sps->pic_width_in_luma_samples = sps->pic_width_in_luma_samples;
	fw_sps->pic_height_in_luma_samples = sps->pic_height_in_luma_samples;
	if (sps->num_short_term_ref_pic_sets &&
	    st_rps && st_rps_elems >= sps->num_short_term_ref_pic_sets) {
		ret = pvdec_hevc_fill_st_rps(fw_sps, st_rps,
					     sps->num_short_term_ref_pic_sets);
		if (ret)
			return ret;
		fw_sps->num_short_term_ref_pic_sets =
			sps->num_short_term_ref_pic_sets;
	}
	if (sps->num_long_term_ref_pics_sps &&
	    lt_rps && lt_rps_elems >= sps->num_long_term_ref_pics_sps) {
		for (i = 0; i < sps->num_long_term_ref_pics_sps; i++) {
			fw_sps->lt_ref_pic_poc_lsb_sps[i] =
				lt_rps[i].lt_ref_pic_poc_lsb_sps;
			fw_sps->used_by_curr_pic_lt_sps_flag[i] =
				!!(lt_rps[i].flags &
				   V4L2_HEVC_EXT_SPS_LT_RPS_FLAG_USED_LT);
		}
		fw_sps->num_long_term_ref_pics_sps =
			sps->num_long_term_ref_pics_sps;
	}
	fw_sps->sps_max_sub_layers_minus1 = 0;
	fw_sps->sps_max_dec_pic_buffering_minus1[0] =
		sps->sps_max_dec_pic_buffering_minus1;
	fw_sps->max_transform_hierarchy_depth_inter =
		sps->max_transform_hierarchy_depth_inter;
	fw_sps->max_transform_hierarchy_depth_intra =
		sps->max_transform_hierarchy_depth_intra;
	fw_sps->log2_diff_max_min_transform_block_size =
		sps->log2_diff_max_min_luma_transform_block_size;
	fw_sps->log2_min_transform_block_size_minus2 =
		sps->log2_min_luma_transform_block_size_minus2;
	fw_sps->log2_diff_max_min_luma_coding_block_size =
		sps->log2_diff_max_min_luma_coding_block_size;
	fw_sps->log2_min_luma_coding_block_size_minus3 =
		sps->log2_min_luma_coding_block_size_minus3;
	fw_sps->chroma_format_idc = sps->chroma_format_idc;
	fw_sps->separate_colour_plane_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE);
	fw_sps->log2_max_pic_order_cnt_lsb_minus4 =
		sps->log2_max_pic_order_cnt_lsb_minus4;
	fw_sps->long_term_ref_pics_present_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT);
	fw_sps->sample_adaptive_offset_enabled_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET);
	fw_sps->sps_temporal_mvp_enabled_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED);
	fw_sps->bit_depth_luma_minus8 = sps->bit_depth_luma_minus8;
	fw_sps->bit_depth_chroma_minus8 = sps->bit_depth_chroma_minus8;
	fw_sps->pcm_sample_bit_depth_luma_minus1 = sps->pcm_sample_bit_depth_luma_minus1;
	fw_sps->pcm_sample_bit_depth_chroma_minus1 = sps->pcm_sample_bit_depth_chroma_minus1;
	fw_sps->log2_min_pcm_luma_coding_block_size_minus3 =
		sps->log2_min_pcm_luma_coding_block_size_minus3;
	fw_sps->log2_diff_max_min_pcm_luma_coding_block_size =
		sps->log2_diff_max_min_pcm_luma_coding_block_size;
	fw_sps->pcm_loop_filter_disabled_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED);
	fw_sps->amp_enabled_flag = !!(sps->flags & V4L2_HEVC_SPS_FLAG_AMP_ENABLED);
	fw_sps->pcm_enabled_flag = !!(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_ENABLED);
	fw_sps->strong_intra_smoothing_enabled_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED);
	fw_sps->scaling_list_enabled_flag =
		!!(sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED);

	fw_sps->ctb_log2size_y = (u8)ctb_log2;
	fw_sps->ctb_size_y = (u8)ctb_size;
	fw_sps->pic_width_in_ctbs_y = DIV_ROUND_UP(sps->pic_width_in_luma_samples, ctb_size);
	fw_sps->pic_height_in_ctbs_y = DIV_ROUND_UP(sps->pic_height_in_luma_samples, ctb_size);
	fw_sps->pic_size_in_ctbs_y = (u32)fw_sps->pic_width_in_ctbs_y *
				     fw_sps->pic_height_in_ctbs_y;
	fw_sps->max_pic_order_cnt_lsb = 1U << (sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
	fw_sps->sub_width_c = (sps->chroma_format_idc == 1 || sps->chroma_format_idc == 2) ? 2 : 1;
	fw_sps->sub_height_c = (sps->chroma_format_idc == 1) ? 2 : 1;
	return 0;
}

static u32 *pvdec_hevc_pack_sl(u32 *ptr, const u8 *sl, const u8 *scan, int len)
{
	int i;

	for (i = 0; i < len; i += 4) {
		*ptr = ((u32)sl[scan[i + 3]] << 24) |
		       ((u32)sl[scan[i + 2]] << 16) |
		       ((u32)sl[scan[i + 1]] << 8) |
		       ((u32)sl[scan[i + 0]]);
		ptr += 2;
	}
	return ptr;
}

static void pvdec_hevc_pack_scaling_lists(struct pvdec_hevc_pps *fw_pps,
					  const struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	/* Firmware interleaves register address (even) and value (odd) pairs */
	u32 *ptr = &fw_pps->scaling_lists[1];
	int m;

	for (m = 0; m < 2; m++)
		ptr = pvdec_hevc_pack_sl(ptr, sm->scaling_list_32x32[m], hevc_inv_zz_scan8, 64);
	for (m = 0; m < 6; m++)
		ptr = pvdec_hevc_pack_sl(ptr, sm->scaling_list_16x16[m], hevc_inv_zz_scan8, 64);
	for (m = 0; m < 6; m++)
		ptr = pvdec_hevc_pack_sl(ptr, sm->scaling_list_8x8[m], hevc_inv_zz_scan8, 64);
	for (m = 0; m < 6; m++)
		ptr = pvdec_hevc_pack_sl(ptr, sm->scaling_list_4x4[m], hevc_inv_zz_scan4, 16);

	/* DC coeffs: 2 for 32x32, 6 for 16x16 */
	for (m = 0; m < 2; m++) {
		*ptr = sm->scaling_list_dc_coef_32x32[m];
		ptr += 2;
	}
	for (m = 0; m < 6; m++) {
		*ptr = sm->scaling_list_dc_coef_16x16[m];
		ptr += 2;
	}
}

static int pvdec_hevc_fill_tile_dims(u32 count, u32 total_ctbs, bool uniform,
				     const u8 *in_m1, u8 *out_m1, u16 *bd)
{
	u32 i;

	bd[0] = 0;
	for (i = 0; i < count; i++) {
		u32 dim;

		if (uniform) {
			dim = (i + 1) * total_ctbs / count - i * total_ctbs / count;
		} else if (i + 1 < count) {
			dim = in_m1[i] + 1;
		} else {
			if (bd[i] >= total_ctbs)
				return -EINVAL;
			dim = total_ctbs - bd[i];
		}
		if (!dim || dim > 256 || bd[i] + dim > total_ctbs)
			return -EINVAL;
		out_m1[i] = dim - 1;
		bd[i + 1] = bd[i] + dim;
	}
	return 0;
}

static int pvdec_hevc_fill_pps(struct pvdec_hevc_pps *fw_pps,
			       const struct pvdec_hevc_sps *fw_sps,
			       const struct v4l2_ctrl_hevc_pps *pps,
			       const struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	int ret;

	memset(fw_pps, 0, sizeof(*fw_pps));
	fw_pps->pps_pic_parameter_set_id = pps->pic_parameter_set_id;
	fw_pps->diff_cu_qp_delta_depth = pps->diff_cu_qp_delta_depth;
	fw_pps->init_qp_minus26 = (u8)pps->init_qp_minus26;
	fw_pps->pps_beta_offset_div2 = (u8)pps->pps_beta_offset_div2;
	fw_pps->pps_tc_offset_div2 = (u8)pps->pps_tc_offset_div2;
	fw_pps->pps_cb_qp_offset = (u8)pps->pps_cb_qp_offset;
	fw_pps->pps_cr_qp_offset = (u8)pps->pps_cr_qp_offset;
	fw_pps->log2_parallel_merge_level_minus2 = pps->log2_parallel_merge_level_minus2;
	fw_pps->num_extra_slice_header_bits = pps->num_extra_slice_header_bits;
	fw_pps->num_ref_idx_l0_default_active_minus1 =
		pps->num_ref_idx_l0_default_active_minus1;
	fw_pps->num_ref_idx_l1_default_active_minus1 =
		pps->num_ref_idx_l1_default_active_minus1;

	fw_pps->dependent_slice_segments_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED);
	fw_pps->output_flag_present_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT);
	fw_pps->lists_modification_present_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT);
	fw_pps->cabac_init_present_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT);
	fw_pps->weighted_pred_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED);
	fw_pps->weighted_bipred_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED);
	fw_pps->pps_slice_chroma_qp_offsets_present_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT);
	fw_pps->deblocking_filter_override_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED);
	fw_pps->tiles_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
	fw_pps->entropy_coding_sync_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED);
	fw_pps->slice_segment_header_extension_present_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT);
	fw_pps->transquant_bypass_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED);
	fw_pps->cu_qp_delta_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED);
	fw_pps->transform_skip_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED);
	fw_pps->sign_data_hiding_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED);
	fw_pps->constrained_intra_pred_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED);
	fw_pps->pps_deblocking_filter_disabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER);
	fw_pps->deblocking_filter_control_present_flag =
		!!(pps->flags & (V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT |
				 V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED |
				 V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER)) ||
		pps->pps_beta_offset_div2 || pps->pps_tc_offset_div2;
	fw_pps->pps_loop_filter_across_slices_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED);
	fw_pps->loop_filter_across_tiles_enabled_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED);
	fw_pps->uniform_spacing_flag =
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) &&
		!!(pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING);

	/* Compute tile boundaries */
	fw_pps->col_bd[0] = 0;
	if (!fw_pps->tiles_enabled_flag) {
		fw_pps->num_tile_columns_minus1 = 0;
		fw_pps->num_tile_rows_minus1 = 0;
		fw_pps->col_bd[1] = fw_sps->pic_width_in_ctbs_y;
		fw_pps->row_bd[0] = 0;
		fw_pps->row_bd[1] = fw_sps->pic_height_in_ctbs_y;
	} else {
		u32 cols = (u32)pps->num_tile_columns_minus1 + 1;
		u32 rows = (u32)pps->num_tile_rows_minus1 + 1;

		if (cols > PVDEC_HEVC_MAX_TILE_COLS ||
		    rows > PVDEC_HEVC_MAX_TILE_ROWS)
			return -EINVAL;

		fw_pps->num_tile_columns_minus1 = cols - 1;
		fw_pps->num_tile_rows_minus1 = rows - 1;

		ret = pvdec_hevc_fill_tile_dims(cols, fw_sps->pic_width_in_ctbs_y,
						fw_pps->uniform_spacing_flag,
						pps->column_width_minus1,
						fw_pps->column_width_minus1,
						fw_pps->col_bd);
		if (ret)
			return ret;

		ret = pvdec_hevc_fill_tile_dims(rows, fw_sps->pic_height_in_ctbs_y,
						fw_pps->uniform_spacing_flag,
						pps->row_height_minus1,
						fw_pps->row_height_minus1,
						fw_pps->row_bd);
		if (ret)
			return ret;
	}

	if (fw_sps->scaling_list_enabled_flag && sm) {
		fw_pps->scaling_list_enabled_flag = 1;
		pvdec_hevc_pack_scaling_lists(fw_pps, sm);
	}
	return 0;
}

static inline void pvdec_m2r_write(u32 **p, u32 reg, u32 val)
{
	*(*p)++ = PVDEC_HEVC_PIPE_MASK | reg;
	*(*p)++ = val;
}

static unsigned int pvdec_read_ctrl_array(struct v4l2_ctrl *ctrl, void *dst,
					  unsigned int max_elems,
					  size_t elem_size)
{
	unsigned int elems;

	if (!ctrl)
		return 0;

	v4l2_ctrl_lock(ctrl);
	elems = min_t(unsigned int, ctrl->elems, max_elems);
	if (elems)
		memcpy(dst, ctrl->p_cur.p, elems * elem_size);
	v4l2_ctrl_unlock(ctrl);
	return elems;
}

static u32 pvdec_hevc_build_m2r(struct pvdec_ctx *ctx,
				const struct pvdec_vb2_buf *dst_pbuf,
				const struct pvdec_alt_cfg *alt,
				u32 coded_size_reg)
{
	u32 *m2r_start = ctx->hevc_info_buf.vaddr;
	u32 *m2r = m2r_start;
	int i;

	/* Firmware patches OPERATING_MODE and MC_CACHE_CFG slots in-place */
	pvdec_m2r_write(&m2r, PVDEC_VDMC_OPERATING_MODE, 0);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_MC_CACHE_CFG, 0);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_CODED_SIZE_0, coded_size_reg);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_CODED_SIZE_1, coded_size_reg);
	if (alt->do_scale) {
		pvdec_m2r_write(&m2r, PVDEC_VDMC_SCALED_DISP_SIZE, alt->scaled_disp);
		pvdec_m2r_write(&m2r, PVDEC_VDMC_SCALE_HORZ_PITCH_0, alt->h_pitch);
		pvdec_m2r_write(&m2r, PVDEC_VDMC_SCALE_VERT_PITCH_0, alt->v_pitch);
		pvdec_m2r_write(&m2r, PVDEC_VDMC_SCALE_OUTPUT_SIZE, alt->scale_out);
		pvdec_m2r_write(&m2r, PVDEC_VDMC_SCALE_HORZ_PITCH_1, alt->h_pitch);
		pvdec_m2r_write(&m2r, PVDEC_VDMC_SCALE_VERT_PITCH_1, alt->v_pitch);
	}
	pvdec_m2r_write(&m2r, PVDEC_VDMC_EXT_ROW_STRIDE,
			ALIGN_DOWN(alt->recon_y_stride, PVDEC_HW_ALIGN));
	pvdec_m2r_write(&m2r, PVDEC_VDMC_ALT_OUTPUT_CTRL, alt->alt_ctrl_reg);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_ALT_OUTPUT_ROT, alt->alt_rot_reg);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_CHROMA_ROW_STRIDE, alt->chroma_strides_reg);
	for (i = 0; i < 4; i++) {
		pvdec_m2r_write(&m2r, PVDEC_HEVC_GENC_BUF_SIZE(i),
				(u32)ctx->hevc_genc_buf[i].size);
		pvdec_m2r_write(&m2r, PVDEC_HEVC_GENC_BUF_ADDR(i),
				ctx->hevc_genc_buf[i].dev_va);
	}
	pvdec_m2r_write(&m2r, PVDEC_HEVC_GENC_FRAG_ADDR, dst_pbuf->genc_frag.dev_va);
	pvdec_m2r_write(&m2r, PVDEC_HEVC_ABOVE_PARAMS_ADDR,
			ctx->hevc_info_buf.dev_va + PVDEC_MEM2REG_SIZE +
			PVDEC_SLICE_PARAMS_SIZE);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_LUMA_RECON_ADDR, alt->recon_va[0]);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_CHROMA_RECON_ADDR, alt->recon_va[1]);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_AUX_LINE_BUF_ADDR, ctx->aux_line_buf.dev_va);
	pvdec_m2r_write(&m2r, PVDEC_VDMC_INTRA_BUF_ADDR, ctx->intra_buf.dev_va);
	return (u32)(m2r - m2r_start);
}

static void pvdec_hevc_sync_dpb(struct pvdec_ctx *ctx,
				struct pvdec_hevc_ctx_data *prev_ctx,
				const struct v4l2_ctrl_hevc_decode_params *dp_val,
				bool use_alt)
{
	unsigned int n_dpb = min_t(unsigned int,
				   dp_val->num_active_dpb_entries,
				   ARRAY_SIZE(dp_val->dpb));
	unsigned int k, j;

	/*
	 * Ensure userspace reference CAPTURE buffers are mapped in the
	 * MMU and synchronize matching firmware DPB primary plane VAs.
	 */
	for (k = 0; k < n_dpb; k++) {
		const struct v4l2_hevc_dpb_entry *e = &dp_val->dpb[k];
		struct pvdec_vb2_buf *ref_pbuf = NULL;
		u32 ref_va[3] = { 0 };

		if (pvdec_map_ref_by_ts(ctx, e->timestamp,
					ref_va, &ref_pbuf))
			continue;
		if (use_alt && ref_pbuf && ref_pbuf->recon_buf.dev_va)
			continue;
		for (j = 0; j < PVDEC_HEVC_MAX_REFS; j++) {
			struct pvdec_hevc_dpb_entry *de =
				&prev_ctx->dpb.pictures[j];

			if (!de->valid)
				continue;
			if (de->picture.pic_order_cnt_val ==
			    e->pic_order_cnt_val) {
				de->picture.primary.byte_offset[0] = ref_va[0];
				de->picture.primary.byte_offset[1] = ref_va[1];
				break;
			}
		}
	}
}

static int pvdec_hevc_run(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
			  struct vb2_v4l2_buffer *dst)
{
	struct pvdec_dev *pvdec = ctx->dev;
	struct pvdec_vb2_buf *dst_pbuf = to_pvdec_buf(dst);
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_scaling_matrix *sm;
	const struct v4l2_ctrl_hevc_ext_sps_st_rps *st_rps = NULL;
	const struct v4l2_ctrl_hevc_ext_sps_lt_rps *lt_rps = NULL;
	unsigned int st_rps_elems, lt_rps_elems;
	struct pvdec_hevc_hdr *hdr = ctx->hdr_buf.vaddr;
	struct pvdec_vdec_ext_cmd *ext;
	struct pvdec_alt_cfg alt;
	u32 plane_va[3] = { 0 };
	u32 bs_va, bs_len;
	u32 y_stride, uv_stride;
	u8 chroma_idc;
	u32 w, h, pic_w, pic_h, dpb_w, mb_param_size, frag_size;
	u32 op_mode, ext_op_mode, coded_size_reg, trans_id;
	size_t need_intra, need_genc;
	bool send_seq;
	int cur_idx, prev_idx, i, ret;
	u32 m2r_dwords;
	u32 *p, *start;

	bool is_clean_irap = false;
	struct v4l2_ctrl_hevc_decode_params dp_val;
	bool has_dp = false;

	if (pvdec_read_ctrl(ctx->ctrl_hevc_sps, &ctx->ctrl_scratch.hevc.sps,
			    sizeof(ctx->ctrl_scratch.hevc.sps)) ||
	    pvdec_read_ctrl(ctx->ctrl_hevc_pps, &ctx->ctrl_scratch.hevc.pps,
			    sizeof(ctx->ctrl_scratch.hevc.pps)))
		return -EINVAL;
	sps = &ctx->ctrl_scratch.hevc.sps;
	pps = &ctx->ctrl_scratch.hevc.pps;
	sm = pvdec_read_ctrl(ctx->ctrl_hevc_sm, &ctx->ctrl_scratch.hevc.sm,
			     sizeof(ctx->ctrl_scratch.hevc.sm)) ?
	     NULL : &ctx->ctrl_scratch.hevc.sm;
	if (!pvdec_read_ctrl(ctx->ctrl_hevc_dp, &dp_val, sizeof(dp_val))) {
		has_dp = true;
		is_clean_irap = (dp_val.flags & V4L2_HEVC_DECODE_PARAM_FLAG_IRAP_PIC) &&
				dp_val.num_active_dpb_entries == 0;
	}

	pvdec_get_dst_strides(ctx, &y_stride, &uv_stride, &chroma_idc);

	w = sps->pic_width_in_luma_samples;
	h = sps->pic_height_in_luma_samples;

	if (w < PVDEC_MIN_WIDTH || h < PVDEC_MIN_HEIGHT ||
	    w > pvdec->props.hevc_max_width || h > pvdec->props.hevc_max_height ||
	    sps->chroma_format_idc != chroma_idc ||
	    !pvdec_check_bit_depth(ctx, sps->bit_depth_luma_minus8,
				   sps->bit_depth_chroma_minus8))
		return -EINVAL;

	WRITE_ONCE(ctx->dst_field, V4L2_FIELD_NONE);

	st_rps_elems = pvdec_read_ctrl_array(ctx->ctrl_hevc_st_rps,
					     ctx->ctrl_scratch.hevc.st_rps,
					     PVDEC_HEVC_MAX_ST_RPS,
					     sizeof(*st_rps));
	if (st_rps_elems)
		st_rps = ctx->ctrl_scratch.hevc.st_rps;

	lt_rps_elems = pvdec_read_ctrl_array(ctx->ctrl_hevc_lt_rps,
					     ctx->ctrl_scratch.hevc.lt_rps,
					     PVDEC_HEVC_MAX_LT_REFS,
					     sizeof(*lt_rps));
	if (lt_rps_elems)
		lt_rps = ctx->ctrl_scratch.hevc.lt_rps;

	ret = pvdec_hevc_fill_sps(ctx->seq_buf.vaddr, sps,
				  st_rps, st_rps_elems, lt_rps, lt_rps_elems);
	if (ret)
		return ret;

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

	/* Temporal MV (col_pic) buffer sized per 64x64 CTB + DPB row overhead */
	pic_w = DIV_ROUND_UP(w, 64);
	pic_h = DIV_ROUND_UP(h, 64);
	dpb_w = DIV_ROUND_UP(w + 64, 64) * 2;
	mb_param_size = ALIGN(128 * pic_w * pic_h + 64 * dpb_w * pic_h,
			      PVDEC_HW_ALIGN);

	ret = pvdec_buf_ensure_sg(ctx, ctx->mmu->stream_pool,
				  &dst_pbuf->mb_param, mb_param_size);
	if (ret)
		return ret;

	/* Entropy-to-pixel GENC fragment descriptor buffer */
	frag_size = ALIGN(16 * (DIV_ROUND_UP(h, 16) * 20 + 599) * 4, PAGE_SIZE);
	ret = pvdec_buf_ensure_sg(ctx, ctx->mmu->stream_pool,
				  &dst_pbuf->genc_frag, frag_size);
	if (ret)
		return ret;

	pvdec_hevc_buf_sizes(w, h, &need_intra, &need_genc);
	ret = pvdec_buf_ensure_sg(ctx, ctx->mmu->stream_pool,
				  &ctx->intra_buf, need_intra);
	if (ret)
		return ret;
	for (i = 0; i < 4; i++) {
		ret = pvdec_buf_ensure_sg(ctx, ctx->mmu->stream_pool,
					  &ctx->hevc_genc_buf[i], need_genc);
		if (ret)
			return ret;
	}

	ret = pvdec_hevc_fill_pps(ctx->pps_buf.vaddr, ctx->seq_buf.vaddr, pps, sm);
	if (ret)
		return ret;

	memset(hdr, 0, sizeof(*hdr));
	hdr->primary.byte_offset[0] = alt.recon_va[0];
	hdr->primary.byte_offset[1] = alt.recon_va[1];
	hdr->primary.byte_offset[2] = alt.recon_va[2];
	hdr->alternate.byte_offset[0] = alt.alt_va[0];
	hdr->alternate.byte_offset[1] = alt.alt_va[1];
	hdr->alternate.byte_offset[2] = alt.alt_va[2];
	hdr->temporal_outaddr = dst_pbuf->mb_param.dev_va;

	op_mode = PVDEC_OP_MODE_USE_EXT_STRIDE |
		  (pvdec_is_vu_order(ctx) ? PVDEC_OP_MODE_VU_ORDER : 0) |
		  FIELD_PREP(PVDEC_OP_MODE_CODEC_MASK, PVDEC_CODEC_HEVC) |
		  (sps->chroma_format_idc ? PVDEC_OP_MODE_CHROMA_YUV : 0);

	ext_op_mode = FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_BD_MASK,
				 sps->bit_depth_chroma_minus8) |
		      FIELD_PREP(PVDEC_EXT_OPMODE_LUMA_BD_MASK,
				 sps->bit_depth_luma_minus8) |
		      FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_IDC_MASK, chroma_idc);

	coded_size_reg = FIELD_PREP(PVDEC_DIM16_H_MASK, h - 1) |
			 FIELD_PREP(PVDEC_DIM16_W_MASK, w - 1);
	m2r_dwords = pvdec_hevc_build_m2r(ctx, dst_pbuf, &alt, coded_size_reg);

	send_seq = ctx->first_pic || !ctx->has_last_sps || is_clean_irap ||
		   ctx->hw_reset_gen != pvdec->hw_reset_gen ||
		   memcmp(&ctx->last_sps.hevc, sps, sizeof(*sps)) != 0;
	if (send_seq) {
		ctx->last_sps.hevc = *sps;
		ctx->has_last_sps = true;
		ctx->hw_reset_gen = pvdec->hw_reset_gen;
	}

	cur_idx = ctx->fw_ctx_idx;
	prev_idx = cur_idx ^ 1;
	if (send_seq)
		memset(ctx->fw_ctx_buf[cur_idx].vaddr, 0,
		       sizeof(struct pvdec_hevc_ctx_data));
	else if (has_dp)
		pvdec_hevc_sync_dpb(ctx, ctx->fw_ctx_buf[prev_idx].vaddr,
				    &dp_val, alt.use_alt);

	trans_id = pvdec_make_trans_id(ctx);

	/* Build ctrl_alloc command buffer */
	start = ctx->ctrl_alloc_buf.vaddr;
	p = pvdec_begin_ctrl_alloc(ctx, trans_id, bs_va, bs_len,
				   sizeof(struct pvdec_hevc_hdr),
				   cur_idx, prev_idx, !send_seq,
				   ext_op_mode, &alt, &ext);
	ext->seq_addr = send_seq ? ctx->seq_buf.dev_va : 0;
	ext->pps_addr = ctx->pps_buf.dev_va;
	ext->mem_to_reg_addr = ctx->hevc_info_buf.dev_va;
	ext->mem_to_reg_size =
		FIELD_PREP(PVDEC_VDEC_EXT_M2R_SIZE_MASK, PVDEC_MEM2REG_SIZE) |
		FIELD_PREP(PVDEC_VDEC_EXT_M2R_DWORDS_MASK, m2r_dwords);
	ext->slice_params_addr = ctx->hevc_info_buf.dev_va + PVDEC_MEM2REG_SIZE;
	ext->slice_params_size = PVDEC_SLICE_PARAMS_SIZE;
	ext->display_picture_size =
		FIELD_PREP(PVDEC_DISP_SIZE_H_MASK,
			   min_t(u32, ALIGN(h, 16) - 1,
				 FIELD_MAX(PVDEC_DISP_SIZE_H_MASK))) |
		FIELD_PREP(PVDEC_DISP_SIZE_W_MASK,
			   min_t(u32, ALIGN(w, 16) - 1,
				 FIELD_MAX(PVDEC_DISP_SIZE_W_MASK)));

	/* 4. Entropy pipe GENC register blocks */
	*p++ = PVDEC_CMD_REGISTER_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 4) |
	       PVDEC_ENTROPY_GENC_BUF_SIZE;
	for (i = 0; i < 4; i++)
		*p++ = (u32)ctx->hevc_genc_buf[i].size;

	*p++ = PVDEC_CMD_REGISTER_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 4) |
	       PVDEC_ENTROPY_GENC_BUF_ADDR;
	for (i = 0; i < 4; i++)
		*p++ = ctx->hevc_genc_buf[i].dev_va;

	*p++ = PVDEC_CMD_REGISTER_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 1) |
	       PVDEC_ENTROPY_GENC_FRAG_ADDR;
	*p++ = dst_pbuf->genc_frag.dev_va;

	/* 5. Completion */
	*p++ = PVDEC_CMD_COMPLETION;

	/* Ensure control/header writes are visible before submitting MTX message */
	dma_wmb();

	return pvdec_submit_parse_msg(ctx, trans_id, (u32)(p - start),
				      op_mode, ctx->hevc_genc_id,
				      DIV_ROUND_UP(w, 16) * DIV_ROUND_UP(h, 16),
				      alt.use_alt ? PVDEC_FW_DEVA_FORCE_ALT_OUTPUT : 0);
}

const struct pvdec_codec_ops pvdec_hevc_ops = {
	.start = pvdec_hevc_start,
	.stop = pvdec_hevc_stop,
	.run = pvdec_hevc_run,
};
