/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Imagination PVDEC firmware binary ABI structures.
 * Layout matches pvdec_full_bin.fw (MTX 32-bit, 4-byte aligned members).
 */
#ifndef _PVDEC_FW_H_
#define _PVDEC_FW_H_

#include <linux/bits.h>
#include <linux/types.h>

#define PVDEC_FW_MAX_PICTURES		32
#define PVDEC_FW_MAX_VIEWS		4
#define PVDEC_FW_PLANE_MAX		4
#define PVDEC_FW_CMD_MAX		57

/* Firmware message flags */
#define PVDEC_FW_DEVA_FORCE_ALT_OUTPUT	BIT(5)
#define PVDEC_FW_DEVA_RENDER_HOST_INT	BIT(14)

/* Parser mode */
#define PVDEC_PARSER_SCP_ONLY		0

/* Codec modes in OPERATING_MODE [19:16] */
#define PVDEC_CODEC_JPEG		0
#define PVDEC_CODEC_H264		1
#define PVDEC_CODEC_HEVC		12

/* Async mode in OPERATING_MODE [14:13] */
#define PVDEC_ASYNC_VDMC		1

/* Control allocation header (10 dwords) */
struct pvdec_ctrl_alloc_header {
	u32 cmd_additional_params;
	u32 slice_params;
	u32 h264_pipeintra_buffersize;
	u32 chroma_strides;
	u32 slice_first_mb_yx;
	u32 pic_last_mb_yx;
	u32 alt_output_addr[2];
	u32 alt_output_flags;
	u32 ext_opmode;
};

/* Extended VDEC command (39 dwords) */
struct pvdec_vdec_ext_cmd {
	u32 cmd;
	u32 trans_id;
	u32 hdr_addr;
	u32 hdr_size;
	u32 ctx_save_addr;
	u32 ctx_load_addr;
	u32 buf_ctrl_addr;
	u32 seq_addr;
	u32 pps_addr;
	u32 pps_2addr;
	u32 mem_to_reg_addr;
	u32 mem_to_reg_size;
	u32 slice_params_addr;
	u32 slice_params_size;
	u32 last_luma_recon;
	u32 last_chroma_recon;
	u32 luma_err_base;
	u32 chroma_err_base;
	u32 scaled_display_size;
	u32 horz_scale_control;
	u32 vert_scale_control;
	u32 scale_output_size;
	u32 vlc_idx_table_size;
	u32 vlc_idx_table_addr;
	u32 vlc_tables_size;
	u32 vlc_tables_addr;
	u32 display_picture_size;
	u32 parser_mode;
	u32 intra_buf_base_addr;
	u32 intra_buf_size_per_plane;
	u32 intra_buf_size_per_pipe;
	u32 chroma2reconstructed_addr;
	u32 luma_alt_addr;
	u32 chroma_alt_addr;
	u32 chroma2alt_addr;
	u32 aux_line_buf_size_per_pipe;
	u32 aux_line_buffer_base_addr;
	u32 alt_output_pict_rotation;
	u32 flags;
};

#define PVDEC_VDEC_EXT_FLAG_VU_ORDER	BIT(0)
#define PVDEC_VDEC_EXT_M2R_SIZE_MASK	GENMASK(31, 16)
#define PVDEC_VDEC_EXT_M2R_DWORDS_MASK	GENMASK(15, 0)

struct pvdec_fw_image_buf {
	u32 byte_offset[PVDEC_FW_PLANE_MAX] __aligned(4);
};

struct pvdec_fw_hevc_data {
	s32 pic_order_count __aligned(4);
};

struct pvdec_fw_buf_ctrl {
	u32 display_list[PVDEC_FW_MAX_PICTURES] __aligned(4);
	u32 release_list[PVDEC_FW_MAX_PICTURES + PVDEC_FW_MAX_VIEWS] __aligned(4);
	u16 display_view_ids[PVDEC_FW_MAX_PICTURES] __aligned(4);
	u8 display_flags[PVDEC_FW_MAX_PICTURES] __aligned(4);

	u32 display_list_length __aligned(4);
	u32 release_list_length __aligned(4);
	union {
		u32 reserved[5] __aligned(4); /* Firmware ABI union padding (20B) */
		struct pvdec_fw_hevc_data hevc_data;
	};
	u32 dec_pict_type __aligned(4);
	u8 second_field_of_pair __aligned(4);
	u8 top_field_first __aligned(4);
	u8 out_top_field_first __aligned(4);
	u8 picmgmt_flags __aligned(4);
	u32 ref_list[PVDEC_FW_MAX_PICTURES] __aligned(4);
};

/* ==================== H.264 Firmware Structs ==================== */

#define PVDEC_H264_MAX_VIEWS		4
#define PVDEC_H264_MAX_DPB		32
#define PVDEC_H264_MAX_MVC_REFS		16
#define PVDEC_H264_MAX_CYCLE_REFS	256

enum pvdec_h264_ref_status {
	PVDEC_H264_REF_UNUSED		= 0,
	PVDEC_H264_REF_SHORTTERM	= 1,
	PVDEC_H264_REF_LONGTERM		= 2,
	PVDEC_H264_REF_FORCE32		= 0x7FFFFFFFU,
};

enum pvdec_h264_pic_type {
	PVDEC_H264_TYPE_NONE		= 0,
	PVDEC_H264_TYPE_TOP		= 1,
	PVDEC_H264_TYPE_BOTTOM		= 2,
	PVDEC_H264_TYPE_FRAME		= 3,
	PVDEC_H264_TYPE_MBAFF		= 4,
	PVDEC_H264_TYPE_PAIR		= 5,
	PVDEC_H264_TYPE_FORCE32		= 0x7FFFFFFFU,
};

struct pvdec_h264_sps {
	u8 profile_idc __aligned(4);
	u8 chroma_format_idc __aligned(4);
	u8 separate_colour_plane_flag __aligned(4);
	u8 bit_depth_luma_minus8 __aligned(4);
	u8 bit_depth_chroma_minus8 __aligned(4);
	u8 delta_pic_order_always_zero_flag __aligned(4);
	u8 log2_max_pic_order_cnt_lsb __aligned(4);
	u8 max_num_ref_frames __aligned(4);
	u8 log2_max_frame_num __aligned(4);
	u8 pic_order_cnt_type __aligned(4);
	u8 frame_mbs_only_flag __aligned(4);
	u8 gaps_in_frame_num_value_allowed_flag __aligned(4);
	u8 constraint_set_flags __aligned(4);
	u8 level_idc __aligned(4);
	u8 num_ref_frames_in_pic_order_cnt_cycle __aligned(4);
	u8 mb_adaptive_frame_field_flag __aligned(4);
	s32 offset_for_non_ref_pic __aligned(4);
	s32 offset_for_top_to_bottom_field __aligned(4);
	u32 pic_width_in_mbs_minus1 __aligned(4);
	u32 pic_height_in_map_units_minus1 __aligned(4);
	u8 direct_8x8_inference_flag __aligned(4);
	u8 qpprime_y_zero_transform_bypass_flag __aligned(4);
	s32 offset_for_ref_frame[PVDEC_H264_MAX_CYCLE_REFS] __aligned(4);

	u8 num_reorder_frames __aligned(4);
	u8 max_dec_frame_buffering __aligned(4);
	u8 num_views __aligned(4);
	u16 view_ids[PVDEC_H264_MAX_VIEWS] __aligned(4);

	u8 disable_vdmc_filt __aligned(4);
	u8 transform4x4_mb_not_available __aligned(4);
	u16 anchor_inter_view_ref_id[2][PVDEC_H264_MAX_VIEWS][PVDEC_H264_MAX_MVC_REFS] __aligned(4);
	u16 non_anchor_inter_view_ref_id[2][PVDEC_H264_MAX_VIEWS][PVDEC_H264_MAX_MVC_REFS]
		__aligned(4);
	u16 num_anchor_refsx[2][PVDEC_H264_MAX_VIEWS] __aligned(4);
	u16 num_non_anchor_refsx[2][PVDEC_H264_MAX_VIEWS] __aligned(4);
};

struct pvdec_h264_pps {
	u8 deblocking_filter_control_present_flag __aligned(4);
	u8 transform_8x8_mode_flag __aligned(4);
	u8 entropy_coding_mode_flag __aligned(4);
	u8 redundant_pic_cnt_present_flag __aligned(4);
	u8 weighted_bipred_idc __aligned(4);
	u8 weighted_pred_flag __aligned(4);
	u8 pic_order_present_flag __aligned(4);
	u8 pic_init_qp __aligned(4);
	u8 constrained_intra_pred_flag __aligned(4);
	u8 num_ref_lx_active_minus1[2] __aligned(4);

	u8 slice_group_map_type __aligned(4);
	u8 num_slice_groups_minus1 __aligned(4);
	u16 slice_group_change_rate_minus1 __aligned(4);
	s32 chroma_qp_index_offset __aligned(4);
	s32 second_chroma_qp_index_offset __aligned(4);
	u8 scalinglist4x4[6][16] __aligned(4);
	u8 scalinglist8x8[6][64] __aligned(4);
};

struct pvdec_h264_hdr {
	struct pvdec_fw_image_buf primary;
	struct pvdec_fw_image_buf alternate;
	u32 pic_cmds[PVDEC_FW_CMD_MAX] __aligned(4);

	u32 mbparams_base_address __aligned(4);
	u32 mbparams_size_per_plane __aligned(4);
	u32 preload_buffer_base_address[3] __aligned(4);

	u32 slicegroupmap_base_address __aligned(4);
	u8 do_old __aligned(4);
	u8 two_pass_flag __aligned(4);
	u8 disable_mvc __aligned(4);
	u8 second_pps __aligned(4);
};

struct pvdec_h264_pic {
	struct pvdec_fw_image_buf primary;
	struct pvdec_fw_image_buf alternate;

	u32 mbparams_base_address __aligned(4);
	u32 transaction_id __aligned(4);
	enum pvdec_h264_pic_type picture_type __aligned(4);
	enum pvdec_h264_ref_status ref_status_bottom __aligned(4);
	enum pvdec_h264_ref_status ref_status_top __aligned(4);
	enum pvdec_h264_ref_status ref_status_frame __aligned(4);
	u32 frame_number __aligned(4);
	s32 frame_number_wrap __aligned(4);
	u32 longterm_frame_idx __aligned(4);
	s32 top_field_order_count __aligned(4);
	s32 bottom_field_order_count __aligned(4);
	u16 view_id __aligned(4);
	u8 view_dpb_offset __aligned(4);
	u8 display_flags __aligned(4);
	u8 needed_for_output __aligned(4);
};

struct pvdec_h264_poc_pic {
	u8 mmco_5_flag __aligned(4);
	u8 bottom_field_flag __aligned(4);
	u16 pic_order_cnt_lsb __aligned(4);
	s32 top_field_order_count __aligned(4);
	s32 pic_order_count_msb __aligned(4);
	s16 frame_num __aligned(4);
	s32 frame_num_offset __aligned(4);
	s32 bottom_field_order_count __aligned(4);
};

struct pvdec_h264_last_pic {
	u32 transaction_id __aligned(4);
	enum pvdec_h264_pic_type picture_type __aligned(4);
	enum pvdec_h264_ref_status ref_status_frame __aligned(4);
	u32 frame_number __aligned(4);
	u32 luma_recon __aligned(4);
	u32 chroma_recon __aligned(4);
	u32 chroma_2_recon __aligned(4);
	u32 luma_alter __aligned(4);
	u32 chroma_alter __aligned(4);
	u32 chroma_2_alter __aligned(4);
	struct pvdec_fw_image_buf primary;
	struct pvdec_fw_image_buf alternate;

	u32 mbparams_base_address __aligned(4);
	s32 top_field_order_count __aligned(4);
	s32 bottom_field_order_count __aligned(4);
};

struct pvdec_h264_ctx_data {
	struct pvdec_h264_pic dpb[PVDEC_H264_MAX_DPB];
	struct pvdec_h264_pic interview_ref[PVDEC_H264_MAX_VIEWS];
	struct pvdec_h264_poc_pic prev_poc_pic[PVDEC_H264_MAX_VIEWS];
	struct pvdec_h264_last_pic last_pic[PVDEC_H264_MAX_VIEWS];
	struct pvdec_h264_last_pic last_displayed_pic[PVDEC_H264_MAX_VIEWS];
	u16 prev_ref_frame_num[PVDEC_H264_MAX_VIEWS] __aligned(4);
	u16 dpb_bitmap[PVDEC_H264_MAX_VIEWS] __aligned(4);

	u32 dpb_size __aligned(4);
	u32 dpb_fullness __aligned(4);
	u8 prev_display_flags __aligned(4);
	s32 prev_display __aligned(4);
	s32 prev_release __aligned(4);
	struct pvdec_h264_sps sps;
	struct pvdec_h264_pps pps;
	struct pvdec_h264_pps second_pps;

	s32 mvc __aligned(4);
	s32 max_longterm_frame_idx[PVDEC_H264_MAX_VIEWS] __aligned(4);
};

/* ==================== HEVC Firmware Structs ==================== */

#define PVDEC_HEVC_MAX_PROFILE_IDC	32
#define PVDEC_HEVC_MAX_REFS		16
#define PVDEC_HEVC_MAX_ST_RPS		65
#define PVDEC_HEVC_MAX_LT_REFS		32
#define PVDEC_HEVC_MAX_SUBLAYERS	7
#define PVDEC_HEVC_SCALING_BUFSIZE	256
#define PVDEC_HEVC_MAX_TILE_COLS	20
#define PVDEC_HEVC_MAX_TILE_ROWS	22
#define PVDEC_HEVC_MAX_CHROMA_QP	6

struct pvdec_hevc_scaling_list {
	u8 dc_coeffs[2][6];
	u8 lists[4][6][64];
};

struct pvdec_hevc_ptl {
	u8 general_profile_space __aligned(4);
	u8 general_tier_flag __aligned(4);
	u8 general_profile_idc __aligned(4);
	u8 general_profile_compat[PVDEC_HEVC_MAX_PROFILE_IDC] __aligned(4);

	u8 general_progressive_source_flag __aligned(4);
	u8 general_interlaced_source_flag __aligned(4);
	u8 general_non_packed_constraint_flag __aligned(4);
	u8 general_frame_only_constraint_flag __aligned(4);
	u8 general_max_12bit_constraint_flag __aligned(4);
	u8 general_max_10bit_constraint_flag __aligned(4);
	u8 general_max_8bit_constraint_flag __aligned(4);
	u8 general_max_422chroma_constraint_flag __aligned(4);
	u8 general_max_420chroma_constraint_flag __aligned(4);
	u8 general_max_monochrome_constraint_flag __aligned(4);
	u8 general_intra_constraint_flag __aligned(4);
	u8 general_one_picture_only_constraint_flag __aligned(4);
	u8 general_lower_bit_rate_constraint_flag __aligned(4);
	u8 general_level_idc __aligned(4);
	u8 sub_layer_profile_present[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_level_present[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_profile_space[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_tier_flag[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_profile_idc[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_profile_compat[PVDEC_HEVC_MAX_SUBLAYERS - 1][PVDEC_HEVC_MAX_PROFILE_IDC]
		__aligned(4);
	u8 sub_layer_progressive[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_interlaced[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_non_packed[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_frame_only[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_max_12bit[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_max_10bit[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_max_8bit[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_max_422[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_max_420[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_max_mono[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_intra[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_one_pic[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_lower_br[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
	u8 sub_layer_level_idc[PVDEC_HEVC_MAX_SUBLAYERS - 1] __aligned(4);
};

struct pvdec_hevc_vui {
	u8 aspect_ratio_info_present_flag __aligned(4);
	u8 aspect_ratio_idc __aligned(4);
	u16 sar_width __aligned(4);
	u16 sar_height __aligned(4);
	u8 overscan_info_present_flag __aligned(4);
	u8 overscan_appropriate_flag __aligned(4);
	u8 video_signal_type_present_flag __aligned(4);
	u8 video_format __aligned(4);
	u8 video_full_range_flag __aligned(4);
	u8 colour_description_present_flag __aligned(4);
	u8 colour_primaries __aligned(4);
	u8 transfer_characteristics __aligned(4);
	u8 matrix_coeffs __aligned(4);
	u8 chroma_loc_info_present_flag __aligned(4);
	u8 chroma_sample_loc_top __aligned(4);
	u8 chroma_sample_loc_bottom __aligned(4);
	u8 neutral_chroma_indication_flag __aligned(4);
	u8 field_seq_flag __aligned(4);
	u8 frame_field_info_present_flag __aligned(4);
	u8 default_display_window_flag __aligned(4);
	u16 def_disp_win_left_offset __aligned(4);
	u16 def_disp_win_right_offset __aligned(4);
	u16 def_disp_win_top_offset __aligned(4);
	u16 def_disp_win_bottom_offset __aligned(4);
	u8 vui_timing_info_present_flag __aligned(4);
	u32 vui_num_units_in_tick __aligned(4);
	u32 vui_time_scale __aligned(4);
};

struct pvdec_hevc_st_rps {
	u8 num_negative_pics __aligned(4);
	u8 num_positive_pics __aligned(4);
	s16 delta_poc_s0[PVDEC_HEVC_MAX_REFS] __aligned(4);
	s16 delta_poc_s1[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 used_by_curr_s0[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 used_by_curr_s1[PVDEC_HEVC_MAX_REFS] __aligned(4);

	u8 num_delta_pocs __aligned(4);
};

struct pvdec_hevc_sps {
	u16 pic_width_in_luma_samples __aligned(4);
	u16 pic_height_in_luma_samples __aligned(4);
	u8 num_short_term_ref_pic_sets __aligned(4);
	u8 num_long_term_ref_pics_sps __aligned(4);
	u16 lt_ref_pic_poc_lsb_sps[PVDEC_HEVC_MAX_LT_REFS] __aligned(4);
	u8 used_by_curr_pic_lt_sps_flag[PVDEC_HEVC_MAX_LT_REFS] __aligned(4);
	struct pvdec_hevc_st_rps st_rps_list[PVDEC_HEVC_MAX_ST_RPS];

	u8 sps_max_sub_layers_minus1 __aligned(4);
	u8 sps_max_dec_pic_buffering_minus1[PVDEC_HEVC_MAX_SUBLAYERS] __aligned(4);
	u8 sps_max_num_reorder_pics[PVDEC_HEVC_MAX_SUBLAYERS] __aligned(4);
	u32 sps_max_latency_increase_plus1[PVDEC_HEVC_MAX_SUBLAYERS] __aligned(4);

	u8 max_transform_hierarchy_depth_inter __aligned(4);
	u8 max_transform_hierarchy_depth_intra __aligned(4);
	u8 log2_diff_max_min_transform_block_size __aligned(4);
	u8 log2_min_transform_block_size_minus2 __aligned(4);
	u8 log2_diff_max_min_luma_coding_block_size __aligned(4);
	u8 log2_min_luma_coding_block_size_minus3 __aligned(4);
	u8 chroma_format_idc __aligned(4);
	u8 separate_colour_plane_flag __aligned(4);
	u8 num_extra_slice_header_bits __aligned(4);
	u8 log2_max_pic_order_cnt_lsb_minus4 __aligned(4);
	u8 long_term_ref_pics_present_flag __aligned(4);
	u8 sample_adaptive_offset_enabled_flag __aligned(4);
	u8 sps_temporal_mvp_enabled_flag __aligned(4);
	u8 bit_depth_luma_minus8 __aligned(4);
	u8 bit_depth_chroma_minus8 __aligned(4);
	u8 pcm_sample_bit_depth_luma_minus1 __aligned(4);
	u8 pcm_sample_bit_depth_chroma_minus1 __aligned(4);
	u8 log2_min_pcm_luma_coding_block_size_minus3 __aligned(4);
	u8 log2_diff_max_min_pcm_luma_coding_block_size __aligned(4);
	u8 pcm_loop_filter_disabled_flag __aligned(4);
	u8 amp_enabled_flag __aligned(4);
	u8 pcm_enabled_flag __aligned(4);
	u8 strong_intra_smoothing_enabled_flag __aligned(4);
	u8 scaling_list_enabled_flag __aligned(4);
	u8 transform_skip_rotation_enabled_flag __aligned(4);
	u8 transform_skip_context_enabled_flag __aligned(4);
	u8 implicit_rdpcm_enabled_flag __aligned(4);
	u8 explicit_rdpcm_enabled_flag __aligned(4);
	u8 extended_precision_processing_flag __aligned(4);
	u8 intra_smoothing_disabled_flag __aligned(4);
	u8 high_precision_offsets_enabled_flag __aligned(4);
	u8 persistent_rice_adaptation_enabled_flag __aligned(4);
	u8 cabac_bypass_alignment_enabled_flag __aligned(4);
	u32 pic_size_in_ctbs_y __aligned(4);
	u16 pic_height_in_ctbs_y __aligned(4);
	u16 pic_width_in_ctbs_y __aligned(4);
	u8 ctb_size_y __aligned(4);
	u8 ctb_log2size_y __aligned(4);
	s32 max_pic_order_cnt_lsb __aligned(4);
	u32 sps_max_latency_pictures[PVDEC_HEVC_MAX_SUBLAYERS] __aligned(4);

	u8 pps_seq_parameter_set_id __aligned(4);
	u8 sps_video_parameter_set_id __aligned(4);
	u8 sps_temporal_id_nesting_flag __aligned(4);
	u8 sps_seq_parameter_set_id __aligned(4);
	u8 conformance_window_flag __aligned(4);
	u16 conf_win_left_offset __aligned(4);
	u16 conf_win_right_offset __aligned(4);
	u16 conf_win_top_offset __aligned(4);
	u16 conf_win_bottom_offset __aligned(4);
	u8 sps_sub_layer_ordering_info_present_flag __aligned(4);
	u8 sps_scaling_list_data_present_flag __aligned(4);
	u8 vui_parameters_present_flag __aligned(4);
	u8 sps_extension_present_flag __aligned(4);
	struct pvdec_hevc_vui vui_params;

	u8 sub_width_c __aligned(4);
	u8 sub_height_c __aligned(4);
	struct pvdec_hevc_ptl profile_tier_level;
	struct pvdec_hevc_scaling_list scaling_listdata;
};

struct pvdec_hevc_hdr {
	struct pvdec_fw_image_buf primary;
	struct pvdec_fw_image_buf alternate;

	u32 temporal_outaddr __aligned(4);
};

struct pvdec_hevc_pps {
	u8 pps_pic_parameter_set_id __aligned(4);
	u8 num_tile_columns_minus1 __aligned(4);
	u8 num_tile_rows_minus1 __aligned(4);
	u8 diff_cu_qp_delta_depth __aligned(4);
	u8 init_qp_minus26 __aligned(4);
	u8 pps_beta_offset_div2 __aligned(4);
	u8 pps_tc_offset_div2 __aligned(4);
	u8 pps_cb_qp_offset __aligned(4);
	u8 pps_cr_qp_offset __aligned(4);
	u8 log2_parallel_merge_level_minus2 __aligned(4);
	u8 dependent_slice_segments_enabled_flag __aligned(4);
	u8 output_flag_present_flag __aligned(4);
	u8 num_extra_slice_header_bits __aligned(4);
	u8 lists_modification_present_flag __aligned(4);
	u8 cabac_init_present_flag __aligned(4);
	u8 weighted_pred_flag __aligned(4);
	u8 weighted_bipred_flag __aligned(4);
	u8 pps_slice_chroma_qp_offsets_present_flag __aligned(4);
	u8 deblocking_filter_override_enabled_flag __aligned(4);
	u8 tiles_enabled_flag __aligned(4);
	u8 entropy_coding_sync_enabled_flag __aligned(4);
	u8 slice_segment_header_extension_present_flag __aligned(4);
	u8 transquant_bypass_enabled_flag __aligned(4);
	u8 cu_qp_delta_enabled_flag __aligned(4);
	u8 transform_skip_enabled_flag __aligned(4);
	u8 sign_data_hiding_enabled_flag __aligned(4);
	u8 num_ref_idx_l0_default_active_minus1 __aligned(4);
	u8 num_ref_idx_l1_default_active_minus1 __aligned(4);
	u8 constrained_intra_pred_flag __aligned(4);
	u8 pps_deblocking_filter_disabled_flag __aligned(4);
	u8 pps_loop_filter_across_slices_enabled_flag __aligned(4);
	u8 loop_filter_across_tiles_enabled_flag __aligned(4);
	u8 scaling_list_enabled_flag __aligned(4);
	u8 log2_max_transform_skip_block_size_minus2 __aligned(4);
	u8 cross_component_prediction_enabled_flag __aligned(4);
	u8 chroma_qp_offset_list_enabled_flag __aligned(4);
	u8 diff_cu_chroma_qp_offset_depth __aligned(4);
	u32 scaling_lists[PVDEC_HEVC_SCALING_BUFSIZE * 2] __aligned(4);
	u16 col_bd[PVDEC_HEVC_MAX_TILE_COLS + 1] __aligned(4);
	u16 row_bd[PVDEC_HEVC_MAX_TILE_ROWS + 1] __aligned(4);

	u8 chroma_qp_offset_list_len_minus1 __aligned(4);
	u8 cb_qp_offset_list[PVDEC_HEVC_MAX_CHROMA_QP] __aligned(4);
	u8 cr_qp_offset_list[PVDEC_HEVC_MAX_CHROMA_QP] __aligned(4);

	u8 uniform_spacing_flag __aligned(4);
	u8 column_width_minus1[PVDEC_HEVC_MAX_TILE_COLS] __aligned(4);
	u8 row_height_minus1[PVDEC_HEVC_MAX_TILE_ROWS] __aligned(4);

	u8 pps_seq_parameter_set_id __aligned(4);
	u8 deblocking_filter_control_present_flag __aligned(4);
	u8 pps_scaling_list_data_present_flag __aligned(4);
	u8 pps_extension_present_flag __aligned(4);
	struct pvdec_hevc_scaling_list scaling_list;
};

enum pvdec_hevc_ref_type {
	PVDEC_HEVC_REF_UNUSED		= 0,
	PVDEC_HEVC_REF_SHORTTERM	= 1,
	PVDEC_HEVC_REF_LONGTERM		= 2,
	PVDEC_HEVC_REF_FORCE32		= 0x7FFFFFFFU,
};

struct pvdec_hevc_pic {
	struct pvdec_fw_image_buf primary;
	struct pvdec_fw_image_buf alternate;

	u32 transaction_id __aligned(4);
	u8 nalunit_type __aligned(4);
	s32 pic_order_cnt_val __aligned(4);
	s32 slice_pic_ordercnt_lsb __aligned(4);
	u8 pic_output_flag __aligned(4);
	u16 dpb_longterm_flags __aligned(4);
	u32 dpb_pic_order_diff[4] __aligned(4);

	u32 temporal_outaddr __aligned(4);
	u32 dpb_diff __aligned(4);
};

struct pvdec_hevc_dpb_entry {
	enum pvdec_hevc_ref_type ref_type __aligned(4);
	u8 valid __aligned(4);
	u8 needed_for_output __aligned(4);
	u8 pic_latency_count __aligned(4);
	struct pvdec_hevc_pic picture;
};

struct pvdec_hevc_dpb {
	struct pvdec_hevc_dpb_entry pictures[PVDEC_HEVC_MAX_REFS];

	u32 fullness __aligned(4);
};

struct pvdec_hevc_rps {
	u8 num_pocst_curr_before __aligned(4);
	u8 num_pocst_curr_after __aligned(4);
	u8 num_pocst_foll __aligned(4);
	u8 num_poclt_curr __aligned(4);
	u8 num_poclt_foll __aligned(4);
	s32 pocst_curr_before[PVDEC_HEVC_MAX_REFS] __aligned(4);
	s32 pocst_curr_after[PVDEC_HEVC_MAX_REFS] __aligned(4);
	s32 pocst_foll[PVDEC_HEVC_MAX_REFS] __aligned(4);
	s32 poclt_curr[PVDEC_HEVC_MAX_REFS] __aligned(4);
	s32 poclt_foll[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 curr_delta_pocmsb_presentflag[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 foll_delta_pocmsb_presentflag[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 ref_picsetlt_curr[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 ref_picsetlt_foll[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 ref_picsetst_curr_before[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 ref_picsetst_curr_after[PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 ref_picsetst_foll[PVDEC_HEVC_MAX_REFS] __aligned(4);
};

struct pvdec_hevc_ctx_data {
	struct pvdec_hevc_sps sps;
	struct pvdec_hevc_pps pps;

	s32 prev_pic_order_cnt_lsb __aligned(4);
	s32 prev_pic_order_cnt_msb __aligned(4);
	u8 last_irapnorasl_output_flag __aligned(4);
	struct pvdec_hevc_dpb dpb;
	struct pvdec_hevc_rps rps;
	u8 ref_pic_list[2][PVDEC_HEVC_MAX_REFS] __aligned(4);
	u8 ref_pic_listhlp[2][PVDEC_HEVC_MAX_REFS] __aligned(4);

	u32 pic_count __aligned(4);
	u32 slice_segment_count __aligned(4);
	s32 eos_detected __aligned(4);
	s32 first_after_eos __aligned(4);
};

/* ==================== JPEG Firmware Structs ==================== */

struct pvdec_jpeg_hdr {
	struct pvdec_fw_image_buf primary;
	u32 plane_offsets[4] __aligned(4);

	u8 hdr_sos_count __aligned(4);
};

struct pvdec_jpeg_ctx_data {
	u32 dummy __aligned(4);
};

#endif /* _PVDEC_FW_H_ */
