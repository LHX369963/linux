/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Imagination PowerVR D5500 (PVDEC) V4L2 Video Decoder Driver
 */
#ifndef _PVDEC_H_
#define _PVDEC_H_

#include <linux/bitfield.h>
#include <linux/genalloc.h>
#include <linux/idr.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-sg.h>

#include "pvdec_regs.h"
#include "pvdec_fw.h"

#define PVDEC_DRIVER_NAME	"pvdec"
#define PVDEC_MMU_PAGE_SHIFT	12
#define PVDEC_MMU_PAGE_SIZE	BIT(PVDEC_MMU_PAGE_SHIFT)
#define PVDEC_MMU_NUM_PDE	1024

#define PVDEC_HW_ALIGN_SHIFT	6
#define PVDEC_HW_ALIGN		BIT(PVDEC_HW_ALIGN_SHIFT)
#define PVDEC_MIN_WIDTH		64
#define PVDEC_MIN_HEIGHT	64
#define PVDEC_MAX_WIDTH		4096
#define PVDEC_MAX_HEIGHT	4096
#define PVDEC_HEVC_MAX_WIDTH	8192
#define PVDEC_HEVC_MAX_HEIGHT	8192

#define PVDEC_CTRL_ALLOC_SIZE	SZ_32K
#define PVDEC_INTRA_PIPE_SIZE	(3 * SZ_32K)
#define PVDEC_AUX_PIPE_SIZE	(3 * SZ_512K)
#define PVDEC_EXT_STATE_SIZE	72
#define PVDEC_MEM2REG_SIZE	SZ_8K
#define PVDEC_SLICE_PARAMS_SIZE	0x25000
#define PVDEC_ABOVE_PARAMS_SIZE	0x6000
#define PVDEC_HEVC_INFO_SIZE \
	(PVDEC_MEM2REG_SIZE + PVDEC_SLICE_PARAMS_SIZE + PVDEC_ABOVE_PARAMS_SIZE)

struct pvdec_dev;
struct pvdec_ctx;

struct pvdec_fw_hdr {
	u32 core_size;
	u32 blob_size;
	u32 firmware_id;
};

struct pvdec_hw_props {
	u32 pixel_pipe_cfg;
	u32 max_width;
	u32 max_height;
	u32 hevc_max_width;
	u32 hevc_max_height;
	u8 addr_width;
	u8 mmu_shift;
};

struct pvdec_dma_buf {
	void *vaddr;
	dma_addr_t dma_addr;
	struct sg_table *sgt;
	u32 dev_va;
	size_t size;
};

struct pvdec_mmu_ctx {
	struct pvdec_dev *dev;
	u32 *pd_vaddr;
	dma_addr_t pd_dma;
	u32 *pt_vaddr[PVDEC_MMU_NUM_PDE];
	dma_addr_t pt_dma[PVDEC_MMU_NUM_PDE];
	u32 ptd;
	struct gen_pool *img_pool;
	struct gen_pool *bs_pool;
	struct gen_pool *stream_pool;
	struct mutex lock;	/* Protects page directory and page tables */
};

struct pvdec_ring_info {
	u32 off_dwords;
	u32 size_dwords;
};

struct pvdec_vb2_buf {
	struct v4l2_m2m_buffer m2m_buf;
	u32 plane_va[3];
	size_t plane_size[3];
	dma_addr_t plane_first_dma[3];
	struct sg_table *plane_sgt[3];
	struct pvdec_dma_buf mb_param;
	struct pvdec_dma_buf genc_frag;
	struct pvdec_dma_buf recon_buf;
};

static inline struct pvdec_vb2_buf *to_pvdec_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct pvdec_vb2_buf, m2m_buf.vb);
}

struct pvdec_codec_ops {
	int (*start)(struct pvdec_ctx *ctx);
	void (*stop)(struct pvdec_ctx *ctx);
	int (*run)(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		   struct vb2_v4l2_buffer *dst);
};

enum pvdec_node_type {
	PVDEC_NODE_STATELESS = 0,
	PVDEC_NODE_JPEG,
};

struct pvdec_ctx {
	struct v4l2_fh fh;
	struct pvdec_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	struct v4l2_pix_format_mplane src_fmt;
	struct v4l2_pix_format_mplane dst_fmt;
	struct v4l2_rect compose;
	u16 rotate;
	enum v4l2_field dst_field;
	enum pvdec_node_type node_type;

	const struct pvdec_codec_ops *codec_ops;
	struct pvdec_mmu_ctx *mmu;
	u32 stream_id;
	u32 pic_seq;
	u32 out_seq;
	u32 cap_seq;
	u32 hw_reset_gen;
	bool first_pic;
	bool has_last_sps;
	atomic_t mmu_dirty;
	union {
		struct v4l2_ctrl_h264_sps h264;
		struct v4l2_ctrl_hevc_sps hevc;
	} last_sps;

	/* Common per-stream firmware buffers */
	struct pvdec_dma_buf ext_state_buf;	/* 72B FW ext state */
	struct pvdec_dma_buf ctrl_alloc_buf;	/* 32KiB ctrl_alloc */
	struct pvdec_dma_buf hdr_buf;		/* codec header data */
	struct pvdec_dma_buf fw_ctx_buf[2];	/* ping-pong FW parser ctx */
	int fw_ctx_idx;
	struct pvdec_dma_buf buf_ctrl_buf;	/* vdecfw_buffer_control */
	struct pvdec_dma_buf seq_buf;		/* SPS */
	struct pvdec_dma_buf pps_buf;		/* PPS */
	struct pvdec_dma_buf intra_buf;
	struct pvdec_dma_buf aux_line_buf;

	/* Cached stateless control pointers */
	struct v4l2_ctrl *ctrl_h264_sps;
	struct v4l2_ctrl *ctrl_h264_pps;
	struct v4l2_ctrl *ctrl_h264_sm;
	struct v4l2_ctrl *ctrl_h264_dp;
	struct v4l2_ctrl *ctrl_hevc_sps;
	struct v4l2_ctrl *ctrl_hevc_pps;
	struct v4l2_ctrl *ctrl_hevc_sm;
	struct v4l2_ctrl *ctrl_hevc_dp;
	struct v4l2_ctrl *ctrl_hevc_st_rps;
	struct v4l2_ctrl *ctrl_hevc_lt_rps;

	/* H.264 specific per-stream buffers */
	struct pvdec_dma_buf h264_sgm_buf;

	/* HEVC specific per-stream buffers */
	struct pvdec_dma_buf hevc_info_buf;	/* mem2reg + slice_params + above */
	struct pvdec_dma_buf hevc_genc_buf[4];
	u32 hevc_genc_id;

	/* Scratch buffers for large stateless controls (serialized per-ctx) */
	union {
		struct {
			struct v4l2_ctrl_h264_sps sps;
			struct v4l2_ctrl_h264_pps pps;
			struct v4l2_ctrl_h264_scaling_matrix sm;
		} h264;
		struct {
			struct v4l2_ctrl_hevc_sps sps;
			struct v4l2_ctrl_hevc_pps pps;
			struct v4l2_ctrl_hevc_scaling_matrix sm;
			struct v4l2_ctrl_hevc_ext_sps_st_rps st_rps[PVDEC_HEVC_MAX_ST_RPS];
			struct v4l2_ctrl_hevc_ext_sps_lt_rps lt_rps[PVDEC_HEVC_MAX_LT_REFS];
		} hevc;
	} ctrl_scratch;

	struct media_request *active_req;
	struct task_struct *req_setup_task;
	struct work_struct run_work;
};

struct pvdec_dev {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	int irq;

	struct pvdec_hw_props props;

	/* Firmware & shared hardware buffers */
	struct pvdec_fw_hdr fw_hdr;
	struct pvdec_dma_buf fw_buf;
	struct pvdec_dma_buf rendec_buf;
	struct pvdec_dma_buf h264_vlc_buf;
	u32 h264_vlc_bytes;
	struct pvdec_mmu_ctx *boot_mmu;
	bool hw_on;
	bool hw_faulted;
	bool mmu_fault_pending;

	/* VLR comms rings */
	struct pvdec_ring_info to_mtx;
	struct pvdec_ring_info to_host;
	u16 msg_seq;
	spinlock_t irq_lock;	/* Protects active job and IRQ completion state */
	struct mutex hw_lock;	/* Serializes hardware power and firmware access */

	/* Active decode job tracking */
	struct pvdec_ctx *active_ctx;
	u64 job_seq;
	u64 active_job_seq;
	unsigned long active_deadline;
	u32 hw_reset_gen;
	u32 last_ptd;
	u32 active_trans_id;
	u16 active_msg_id;
	bool hw_busy;
	bool removing;
	wait_queue_head_t hw_idle_wq;
	struct delayed_work watchdog_work;

	/* V4L2 / Media framework */
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct v4l2_m2m_dev *m2m_dev_mjpeg;
	struct video_device vdev;
	struct video_device vdev_mjpeg;
	struct media_device mdev;
	bool mdev_init;
	struct mutex vdev_lock;		/* Serializes stateless video node ioctls */
	struct mutex vdev_mjpeg_lock;	/* Serializes MJPEG video node ioctls */
	struct ida stream_ida;
	atomic_t genc_id_gen;
};

static inline u32 pvdec_read(struct pvdec_dev *pvdec, u32 reg)
{
	return readl(pvdec->regs + reg);
}

static inline void pvdec_write(struct pvdec_dev *pvdec, u32 reg, u32 val)
{
	writel(val, pvdec->regs + reg);
}

static inline u32 pvdec_make_trans_id(struct pvdec_ctx *ctx)
{
	return FIELD_PREP(PVDEC_TRANS_ID_STREAM_MASK,
			  ctx->stream_id & FIELD_MAX(PVDEC_TRANS_ID_STREAM_MASK)) |
	       FIELD_PREP(PVDEC_TRANS_ID_PIC_MASK,
			  ++ctx->pic_seq & FIELD_MAX(PVDEC_TRANS_ID_PIC_MASK));
}

static inline u32 *pvdec_emit_rendec_reg(u32 *p, u32 reg, u32 val)
{
	*p++ = PVDEC_CMD_RENDEC_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 1) | reg;
	*p++ = val;
	return p;
}

static inline bool pvdec_check_bit_depth(const struct pvdec_ctx *ctx,
					 u8 luma_m8, u8 chroma_m8)
{
	bool is_10bit = ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010;

	return is_10bit ? (luma_m8 || chroma_m8) : (!luma_m8 && !chroma_m8);
}

/* pvdec_mmu.c */
struct pvdec_mmu_ctx *pvdec_mmu_create(struct pvdec_dev *pvdec, bool with_pools);
void pvdec_mmu_destroy(struct pvdec_mmu_ctx *mmu);
int pvdec_mmu_map_sg(struct pvdec_mmu_ctx *mmu, u32 dev_va,
		     struct sg_table *sgt, size_t size, u32 flags);
void pvdec_mmu_unmap(struct pvdec_mmu_ctx *mmu, u32 dev_va, size_t size);
int pvdec_buf_alloc_coherent(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
			     size_t size, struct pvdec_dma_buf *buf);
void pvdec_buf_free_coherent(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
			     struct pvdec_dma_buf *buf);
int pvdec_buf_alloc_sg(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
		       size_t size, struct pvdec_dma_buf *buf);
void pvdec_buf_free_sg(struct pvdec_mmu_ctx *mmu, struct gen_pool *pool,
		       struct pvdec_dma_buf *buf);
int pvdec_buf_ensure_sg(struct pvdec_ctx *ctx, struct gen_pool *pool,
			struct pvdec_dma_buf *buf, size_t size);
int pvdec_buf_alloc_pages(struct pvdec_dev *pvdec, size_t size,
			  struct pvdec_dma_buf *buf, bool map_cpu);
void pvdec_buf_free_pages(struct pvdec_dev *pvdec, struct pvdec_dma_buf *buf);
int pvdec_mmu_map_shared(struct pvdec_mmu_ctx *mmu);

/* pvdec_h264.c */
int pvdec_h264_init_vlc(struct pvdec_dev *pvdec);

/* pvdec_hw.c */
int pvdec_hw_probe_props(struct pvdec_dev *pvdec);
int pvdec_hw_load_firmware(struct pvdec_dev *pvdec);
void pvdec_hw_free_firmware(struct pvdec_dev *pvdec);
int pvdec_hw_power_on(struct pvdec_dev *pvdec);
int pvdec_hw_power_off(struct pvdec_dev *pvdec);
void pvdec_hw_mmu_flush(struct pvdec_dev *pvdec);
int pvdec_hw_send_msg(struct pvdec_dev *pvdec, u32 *msg, u32 dwords,
		      u16 msg_id);
irqreturn_t pvdec_hw_irq_handler(int irq, void *priv);
irqreturn_t pvdec_hw_irq_thread(int irq, void *priv);

/* pvdec_v4l2.c helpers used by codecs */
int pvdec_read_ctrl(struct v4l2_ctrl *ctrl, void *dst, size_t size);
int pvdec_map_capture_buf(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *dst,
			  u32 plane_va[3]);
int pvdec_map_ref_by_ts(struct pvdec_ctx *ctx, u64 ts, u32 plane_va[3],
			struct pvdec_vb2_buf **out_pbuf);
int pvdec_map_bitstream_buf(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
			    u32 *out_va, u32 *out_len);
const u8 *pvdec_src_cpu_begin(struct pvdec_ctx *ctx,
			      struct vb2_v4l2_buffer *src, int *err);
void pvdec_src_cpu_end(struct pvdec_ctx *ctx, struct vb2_v4l2_buffer *src);
void pvdec_get_dst_strides(struct pvdec_ctx *ctx, u32 *y_stride, u32 *uv_stride,
			   u8 *chroma_fmt_idc);
static inline bool pvdec_is_vu_order(const struct pvdec_ctx *ctx)
{
	return ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV21 ||
	       ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV61;
}

struct pvdec_alt_cfg {
	u32 recon_va[3];
	u32 alt_va[3];
	u32 recon_y_stride;
	u32 recon_uv_stride;
	u32 chroma_strides_reg;
	u32 alt_rot_reg;
	u32 alt_ctrl_reg;
	u32 scaled_disp;
	u32 scale_out;
	u32 h_pitch;
	u32 v_pitch;
	bool do_rotate;
	bool do_scale;
	bool use_alt;
};

/* pvdec_hw.c command/alt-output builders */
int pvdec_prepare_alt_output(struct pvdec_ctx *ctx,
			     struct pvdec_vb2_buf *dst_pbuf,
			     u32 w, u32 h, u8 bit_depth_y_m8,
			     u8 bit_depth_c_m8, u8 chroma_idc,
			     const u32 plane_va[3], u32 y_stride, u32 uv_stride,
			     struct pvdec_alt_cfg *alt);
u32 *pvdec_begin_ctrl_alloc(struct pvdec_ctx *ctx, u32 trans_id,
			    u32 bs_va, u32 bs_len, u32 hdr_size,
			    int cur_idx, int prev_idx, bool load_ctx,
			    u32 ext_op_mode, const struct pvdec_alt_cfg *alt,
			    struct pvdec_vdec_ext_cmd **out_ext);
u32 *pvdec_append_scaler_cmds(u32 *p, const struct pvdec_alt_cfg *alt);

int pvdec_submit_parse_msg(struct pvdec_ctx *ctx, u32 trans_id, u32 ctrl_dwords,
			   u32 op_mode, u32 genc_id, u32 mb_load, u32 fw_flags);
void pvdec_hw_job_completed(struct pvdec_dev *pvdec, u64 job_seq,
			    bool success, bool need_reset);

/* Codec ops */
extern const struct pvdec_codec_ops pvdec_h264_ops;
extern const struct pvdec_codec_ops pvdec_hevc_ops;
extern const struct pvdec_codec_ops pvdec_jpeg_ops;

#endif /* _PVDEC_H_ */
