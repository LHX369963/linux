// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 display CRTC, primary plane, and cursor plane implementation
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/iopoll.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "phytium_dc.h"

#define PE2204_DC_ADDR_HI_MASK			GENMASK(7, 0)
#define PE2204_DC_GAMMA_SIZE			256

/* Per-pipe DC registers (offset from DC_PIPE_BASE(pipe), manual 5.9.3/5.9.4) */
#define DC_FRAMEBUFFER_ADDRESS			0x1400
#define DC_FRAMEBUFFER_HI_ADDRESS		0x1404
#define DC_FRAMEBUFFER_STRIDE			0x1408

#define DC_PANEL_CONFIG				0x1418
#define DC_PANEL_DE_EN				BIT(0)
#define DC_PANEL_DATA_EN			BIT(4)
/* Manual 5.9.4.2: pixel_clock_out_enable */
#define DC_PANEL_CLK_EN				BIT(8)

#define DC_HDISPLAY				0x1430
#define DC_VDISPLAY				0x1440
#define DC_VSYNC				0x1448
#define DC_DISP_END_MASK			GENMASK(14, 0)
#define DC_DISP_TOTAL_MASK			GENMASK(30, 16)

#define DC_DISPLAY_CURRENT_LOCATION		0x1450
#define DC_CURRENT_Y_MASK			GENMASK(31, 16)

#define DC_GAMMA_INDEX				0x1458
#define DC_GAMMA_DATA				0x1460
#define DC_GAMMA_B_MASK				GENMASK(9, 0)
#define DC_GAMMA_G_MASK				GENMASK(19, 10)
#define DC_GAMMA_R_MASK				GENMASK(29, 20)

#define DC_CURSOR_CONFIG			0x1468
/* Manual 5.9.4.7 prints bit 0 only, but format values 0..2 span bits[1:0] */
#define DC_CURSOR_FORMAT_MASK			GENMASK(1, 0)
#define DC_CURSOR_FORMAT_DISABLED		0
#define DC_CURSOR_FORMAT_ARGB8888		2
#define DC_CURSOR_HOT_Y_MASK			GENMASK(12, 8)
#define DC_CURSOR_HOT_X_MASK			GENMASK(20, 16)
#define DC_CURSOR_ADDRESS			0x146c
#define DC_CURSOR_LOCATION			0x1470
#define DC_CURSOR_X_MASK			GENMASK(14, 0)
#define DC_CURSOR_Y_MASK			GENMASK(30, 16)
/* Upper 8 bits of 40-bit cursor DMA address (omitted from manual 5.9.3 table) */
#define DC_CURSOR_HI_ADDRESS			0x1490

#define DC_FRAMEBUFFER_CONFIG			0x1518
#define DC_FB_OUTPUT				BIT(0)
#define DC_FB_GAMMA				BIT(2)
#define DC_FB_VALID				BIT(3)
#define DC_FB_RESET				BIT(4)
#define DC_FB_CLEAR				BIT(8)
#define DC_FB_ROT_ANGLE_MASK			GENMASK(13, 11)
#define DC_FB_YUV_MASK				GENMASK(16, 14)
#define DC_FB_YUV_BT601				0
#define DC_FB_YUV_BT709				1
#define DC_FB_YUV_BT2020			3
/* Cleared on scanout update to avoid inheriting stale firmware tile/UV bits */
#define DC_FB_TILE_MASK				GENMASK(21, 17)
#define DC_FB_SCALE				BIT(22)
#define DC_FB_SWIZZLE_MASK			GENMASK(24, 23)
#define DC_FB_SWIZZLE_ARGB			0
#define DC_FB_SWIZZLE_RGBA			1
#define DC_FB_SWIZZLE_ABGR			2
#define DC_FB_SWIZZLE_BGRA			3
#define DC_FB_UV_SWIZZLE			BIT(25)
#define DC_FB_FORMAT_MASK			GENMASK(31, 26)
#define DC_FB_FMT_XRGB4444			0x00
#define DC_FB_FMT_ARGB4444			0x01
#define DC_FB_FMT_XRGB1555			0x02
#define DC_FB_FMT_ARGB1555			0x03
#define DC_FB_FMT_RGB565			0x04
#define DC_FB_FMT_XRGB8888			0x05
#define DC_FB_FMT_ARGB8888			0x06
#define DC_FB_FMT_YUYV				0x07
#define DC_FB_FMT_UYVY				0x08
#define DC_FB_FMT_NV12				0x11
#define DC_FB_FMT_NV16				0x12
#define DC_FB_FMT_ARGB2101010			0x16

#define DC_FRAMEBUFFER_U_PLANAR_ADDRESS		0x1530
#define DC_FRAMEBUFFER_U_PLANAR_HI_ADDRESS	0x1534
#define DC_FRAMEBUFFER_U_STRIDE			0x1800

#define DC_FRAMEBUFFER_SIZE			0x1810
#define DC_FB_SIZE_W_MASK			GENMASK(14, 0)
#define DC_FB_SIZE_H_MASK			GENMASK(29, 15)

#define DC_FRAMEBUFFER_CLEAR_VALUE		0x1a18

#define DC_DP_CONFIG				0x1cd0
/* Output enable bit omitted from manual 5.9.4.8 table (bits 31:4 -> 2:0) */
#define DC_DP_OUTPUT_EN				BIT(3)
#define DC_DP_DATA_FORMAT_MASK			GENMASK(2, 0)
#define DC_DP_RGB666				1
#define DC_DP_RGB888				2
#define DC_DP_RGB101010				3

struct phytium_fmt_desc {
	u32 fourcc;
	u8 hw_fmt;
	u8 swizzle;
};

static const struct phytium_fmt_desc phytium_formats[] = {
	{ DRM_FORMAT_XRGB8888,    DC_FB_FMT_XRGB8888,    DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_ARGB8888,    DC_FB_FMT_ARGB8888,    DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_XBGR8888,    DC_FB_FMT_XRGB8888,    DC_FB_SWIZZLE_ABGR },
	{ DRM_FORMAT_ABGR8888,    DC_FB_FMT_ARGB8888,    DC_FB_SWIZZLE_ABGR },
	{ DRM_FORMAT_RGBX8888,    DC_FB_FMT_XRGB8888,    DC_FB_SWIZZLE_RGBA },
	{ DRM_FORMAT_RGBA8888,    DC_FB_FMT_ARGB8888,    DC_FB_SWIZZLE_RGBA },
	{ DRM_FORMAT_BGRX8888,    DC_FB_FMT_XRGB8888,    DC_FB_SWIZZLE_BGRA },
	{ DRM_FORMAT_BGRA8888,    DC_FB_FMT_ARGB8888,    DC_FB_SWIZZLE_BGRA },
	{ DRM_FORMAT_RGB565,      DC_FB_FMT_RGB565,      DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_BGR565,      DC_FB_FMT_RGB565,      DC_FB_SWIZZLE_ABGR },
	{ DRM_FORMAT_XRGB1555,    DC_FB_FMT_XRGB1555,    DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_ARGB1555,    DC_FB_FMT_ARGB1555,    DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_XRGB4444,    DC_FB_FMT_XRGB4444,    DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_ARGB4444,    DC_FB_FMT_ARGB4444,    DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_ARGB2101010, DC_FB_FMT_ARGB2101010, DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_YUYV,        DC_FB_FMT_YUYV,        DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_UYVY,        DC_FB_FMT_UYVY,        DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_NV12,        DC_FB_FMT_NV12,        DC_FB_SWIZZLE_ARGB },
	{ DRM_FORMAT_NV16,        DC_FB_FMT_NV16,        DC_FB_SWIZZLE_ARGB },
};

static const u32 phytium_cursor_formats[] = { DRM_FORMAT_ARGB8888 };

static void dc_clear_fb(struct phytium_dc *dc, unsigned int pipe)
{
	dc_writel(dc, pipe, DC_FRAMEBUFFER_CLEAR_VALUE, 0);
	dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG,
		  dc_readl(dc, pipe, DC_FRAMEBUFFER_CONFIG) | DC_FB_CLEAR);
}

static const struct drm_plane_funcs phytium_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.atomic_create_state	= drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
};

static int phytium_primary_atomic_check(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_crtc *crtc = new_state->crtc;
	struct drm_crtc_state *crtc_state;
	unsigned int i;
	int ret;

	if (!fb || !crtc) {
		new_state->visible = false;
		return 0;
	}

	if ((new_state->src_x | new_state->src_y |
	     new_state->src_w | new_state->src_h) & GENMASK(15, 0))
		return -EINVAL;

	crtc_state = drm_atomic_get_crtc_state(new_state->state, crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, true);
	if (ret || !new_state->visible)
		return ret;

	if (new_state->crtc_x != 0 || new_state->crtc_y != 0 ||
	    new_state->crtc_w != crtc_state->mode.hdisplay ||
	    new_state->crtc_h != crtc_state->mode.vdisplay)
		return -EINVAL;

	if (((new_state->src_x >> 16) % fb->format->hsub) ||
	    ((new_state->src_y >> 16) % fb->format->vsub) ||
	    ((new_state->src_w >> 16) % fb->format->hsub) ||
	    ((new_state->src_h >> 16) % fb->format->vsub))
		return -EINVAL;

	for (i = 0; i < fb->format->num_planes; i++) {
		if (drm_fb_dma_get_gem_addr(fb, new_state, i) &
		    (PE2204_DC_ADDR_ALIGN - 1))
			return -EINVAL;
	}

	return 0;
}

static void phytium_primary_atomic_update(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct phytium_dc *dc = to_phytium_dc(plane->dev);
	unsigned int pipe = to_phytium_plane(plane)->pipe;
	struct drm_framebuffer *fb = new_state->fb;
	const struct phytium_fmt_desc *fmt = NULL;
	dma_addr_t iova[2] = { };
	unsigned int i;
	u32 cfg;
	int idx;

	if (!drm_dev_enter(plane->dev, &idx))
		return;

	if (!fb || !new_state->crtc || !new_state->visible) {
		dc_clear_fb(dc, pipe);
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(phytium_formats); i++) {
		if (phytium_formats[i].fourcc == fb->format->format) {
			fmt = &phytium_formats[i];
			break;
		}
	}
	if (!fmt)
		goto out;

	for (i = 0; i < fb->format->num_planes; i++)
		iova[i] = drm_fb_dma_get_gem_addr(fb, new_state, i);

	dc_writel(dc, pipe, DC_FRAMEBUFFER_HI_ADDRESS,
		  upper_32_bits(iova[0]) & PE2204_DC_ADDR_HI_MASK);
	dc_writel(dc, pipe, DC_FRAMEBUFFER_ADDRESS, lower_32_bits(iova[0]));
	dc_writel(dc, pipe, DC_FRAMEBUFFER_STRIDE, fb->pitches[0]);

	if (fb->format->num_planes > 1) {
		dc_writel(dc, pipe, DC_FRAMEBUFFER_U_PLANAR_HI_ADDRESS,
			  upper_32_bits(iova[1]) & PE2204_DC_ADDR_HI_MASK);
		dc_writel(dc, pipe, DC_FRAMEBUFFER_U_PLANAR_ADDRESS,
			  lower_32_bits(iova[1]));
		dc_writel(dc, pipe, DC_FRAMEBUFFER_U_STRIDE, fb->pitches[1]);
	}

	dc_writel(dc, pipe, DC_FRAMEBUFFER_SIZE,
		  FIELD_PREP(DC_FB_SIZE_W_MASK, new_state->src_w >> 16) |
		  FIELD_PREP(DC_FB_SIZE_H_MASK, new_state->src_h >> 16));

	cfg = dc_readl(dc, pipe, DC_FRAMEBUFFER_CONFIG);
	cfg &= ~(DC_FB_FORMAT_MASK | DC_FB_UV_SWIZZLE | DC_FB_SWIZZLE_MASK |
		 DC_FB_TILE_MASK | DC_FB_YUV_MASK | DC_FB_ROT_ANGLE_MASK |
		 DC_FB_SCALE | DC_FB_CLEAR);
	cfg |= FIELD_PREP(DC_FB_FORMAT_MASK, fmt->hw_fmt) |
	       FIELD_PREP(DC_FB_SWIZZLE_MASK, fmt->swizzle);
	if (fb->format->is_yuv) {
		u32 yuv_std = DC_FB_YUV_BT601;

		if (new_state->color_encoding == DRM_COLOR_YCBCR_BT709)
			yuv_std = DC_FB_YUV_BT709;
		else if (new_state->color_encoding == DRM_COLOR_YCBCR_BT2020)
			yuv_std = DC_FB_YUV_BT2020;
		cfg |= FIELD_PREP(DC_FB_YUV_MASK, yuv_std);
	}
	dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG, cfg);
out:
	drm_dev_exit(idx);
}

static const struct drm_plane_helper_funcs phytium_primary_helper_funcs = {
	.prepare_fb	= drm_gem_plane_helper_prepare_fb,
	.atomic_check	= phytium_primary_atomic_check,
	.atomic_update	= phytium_primary_atomic_update,
};

static int phytium_cursor_atomic_check(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_crtc *crtc = new_state->crtc;
	struct drm_crtc_state *crtc_state;
	int ret;

	if (!fb || !crtc) {
		new_state->visible = false;
		return 0;
	}

	if (fb->width != PE2204_DC_CURSOR_SIZE ||
	    fb->height != PE2204_DC_CURSOR_SIZE ||
	    fb->pitches[0] != PE2204_DC_CURSOR_SIZE * 4 ||
	    new_state->src_x || new_state->src_y ||
	    new_state->src_w != (PE2204_DC_CURSOR_SIZE << 16) ||
	    new_state->src_h != (PE2204_DC_CURSOR_SIZE << 16))
		return -EINVAL;

	crtc_state = drm_atomic_get_crtc_state(new_state->state, crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret || !new_state->visible)
		return ret;

	if (drm_fb_dma_get_gem_addr(fb, new_state, 0) &
	    (PE2204_DC_ADDR_ALIGN - 1))
		return -EINVAL;

	return 0;
}

static void phytium_cursor_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct phytium_dc *dc = to_phytium_dc(plane->dev);
	unsigned int pipe = to_phytium_plane(plane)->pipe;
	struct drm_framebuffer *fb = new_state->fb;
	unsigned int cur_x, cur_y, hot_x = 0, hot_y = 0;
	dma_addr_t iova;
	int idx;

	if (!drm_dev_enter(plane->dev, &idx))
		return;

	if (!fb || !new_state->crtc || !new_state->visible) {
		dc_writel(dc, pipe, DC_CURSOR_CONFIG, DC_CURSOR_FORMAT_DISABLED);
		goto out;
	}

	if (new_state->crtc_x < 0) {
		hot_x = min_t(unsigned int, -new_state->crtc_x,
			      PE2204_DC_CURSOR_SIZE - 1);
		cur_x = 0;
	} else {
		cur_x = new_state->crtc_x;
	}

	if (new_state->crtc_y < 0) {
		hot_y = min_t(unsigned int, -new_state->crtc_y,
			      PE2204_DC_CURSOR_SIZE - 1);
		cur_y = 0;
	} else {
		cur_y = new_state->crtc_y;
	}

	if (cur_x > FIELD_MAX(DC_CURSOR_X_MASK) ||
	    cur_y > FIELD_MAX(DC_CURSOR_Y_MASK)) {
		dc_writel(dc, pipe, DC_CURSOR_CONFIG, DC_CURSOR_FORMAT_DISABLED);
		goto out;
	}

	iova = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	dc_writel(dc, pipe, DC_CURSOR_HI_ADDRESS,
		  upper_32_bits(iova) & PE2204_DC_ADDR_HI_MASK);
	dc_writel(dc, pipe, DC_CURSOR_ADDRESS, lower_32_bits(iova));
	dc_writel(dc, pipe, DC_CURSOR_LOCATION,
		  FIELD_PREP(DC_CURSOR_X_MASK, cur_x) |
		  FIELD_PREP(DC_CURSOR_Y_MASK, cur_y));
	dc_writel(dc, pipe, DC_CURSOR_CONFIG,
		  FIELD_PREP(DC_CURSOR_FORMAT_MASK, DC_CURSOR_FORMAT_ARGB8888) |
		  FIELD_PREP(DC_CURSOR_HOT_X_MASK, hot_x) |
		  FIELD_PREP(DC_CURSOR_HOT_Y_MASK, hot_y));
out:
	drm_dev_exit(idx);
}

static const struct drm_plane_helper_funcs phytium_cursor_helper_funcs = {
	.prepare_fb	= drm_gem_plane_helper_prepare_fb,
	.atomic_check	= phytium_cursor_atomic_check,
	.atomic_update	= phytium_cursor_atomic_update,
};

static void phytium_crtc_program_gamma(struct drm_crtc *crtc,
				       const struct drm_crtc_state *state)
{
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	unsigned int pipe = to_phytium_crtc(crtc)->pipe;
	u32 vdisplay = state->adjusted_mode.crtc_vdisplay;
	const struct drm_color_lut *lut;
	unsigned int i;
	u32 cfg, val;

	cfg = dc_readl(dc, pipe, DC_FRAMEBUFFER_CONFIG);
	if (!state->gamma_lut) {
		dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG, cfg & ~DC_FB_GAMMA);
		return;
	}

	if (drm_color_lut_size(state->gamma_lut) != PE2204_DC_GAMMA_SIZE)
		return;

	if (vdisplay &&
	    read_poll_timeout(dc_readl, val,
			      FIELD_GET(DC_CURRENT_Y_MASK, val) < vdisplay - 1,
			      200, 30000, false, dc, pipe,
			      DC_DISPLAY_CURRENT_LOCATION)) {
		drm_warn(&dc->base, "pipe %u gamma active-line wait timeout\n",
			 pipe);
		return;
	}

	lut = state->gamma_lut->data;
	dc_writel(dc, pipe, DC_GAMMA_INDEX, 0);
	for (i = 0; i < PE2204_DC_GAMMA_SIZE; i++) {
		u32 entry = FIELD_PREP(DC_GAMMA_R_MASK,
				       drm_color_lut_extract(lut[i].red, 10)) |
			    FIELD_PREP(DC_GAMMA_G_MASK,
				       drm_color_lut_extract(lut[i].green, 10)) |
			    FIELD_PREP(DC_GAMMA_B_MASK,
				       drm_color_lut_extract(lut[i].blue, 10));

		dc_writel(dc, pipe, DC_GAMMA_DATA, entry);
	}

	dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG, cfg | DC_FB_GAMMA);
}

static int phytium_enable_vblank(struct drm_crtc *crtc)
{
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	int idx;

	if (!drm_dev_enter(crtc->dev, &idx))
		return -ENODEV;

	dc_writel(dc, to_phytium_crtc(crtc)->pipe, DC_INTR_ENABLE,
		  DC_INT_VBLANK);
	drm_dev_exit(idx);
	return 0;
}

static void phytium_disable_vblank(struct drm_crtc *crtc)
{
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	int idx;

	if (!drm_dev_enter(crtc->dev, &idx))
		return;

	dc_writel(dc, to_phytium_crtc(crtc)->pipe, DC_INTR_ENABLE, 0);
	drm_dev_exit(idx);
}

static const struct drm_crtc_funcs phytium_crtc_funcs = {
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.atomic_create_state	= drm_atomic_helper_crtc_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
	.enable_vblank		= phytium_enable_vblank,
	.disable_vblank		= phytium_disable_vblank,
};

static enum drm_mode_status
phytium_crtc_mode_valid(struct drm_crtc *crtc,
			const struct drm_display_mode *mode)
{
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		return MODE_NO_DBLESCAN;
	if (mode->clock > PE2204_DC_MAX_CLOCK_KHZ)
		return MODE_CLOCK_HIGH;
	if (mode->hdisplay > PE2204_DC_MAX_WIDTH)
		return MODE_BAD_HVALUE;
	if (mode->vdisplay > PE2204_DC_MAX_HEIGHT)
		return MODE_BAD_VVALUE;

	return MODE_OK;
}

static int phytium_crtc_atomic_check(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	if (crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) != PE2204_DC_GAMMA_SIZE)
		return -EINVAL;

	return drm_crtc_helper_atomic_check(crtc, state);
}

static void phytium_crtc_atomic_begin(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	unsigned int pipe = to_phytium_crtc(crtc)->pipe;
	u32 cfg;
	int idx;

	if (!drm_dev_enter(crtc->dev, &idx))
		return;

	cfg = dc_readl(dc, pipe, DC_FRAMEBUFFER_CONFIG);
	if (cfg & DC_FB_RESET)
		dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG, cfg | DC_FB_VALID);
	drm_dev_exit(idx);
}

static void phytium_crtc_atomic_flush(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	unsigned int pipe = to_phytium_crtc(crtc)->pipe;
	int idx;

	if (drm_dev_enter(crtc->dev, &idx)) {
		if ((new_state->color_mgmt_changed ||
		     drm_atomic_crtc_needs_modeset(new_state)) &&
		    new_state->active)
			phytium_crtc_program_gamma(crtc, new_state);

		dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG,
			  dc_readl(dc, pipe, DC_FRAMEBUFFER_CONFIG) &
			  ~DC_FB_VALID);
		drm_dev_exit(idx);
	}

	if (new_state->event) {
		guard(spinlock_irq)(&crtc->dev->event_lock);
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, new_state->event);
		else
			drm_crtc_send_vblank_event(crtc, new_state->event);
		new_state->event = NULL;
	}
}

static void phytium_crtc_atomic_enable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_display_mode *mode = &new_state->adjusted_mode;
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	unsigned int pipe = to_phytium_crtc(crtc)->pipe;
	struct drm_connector_state *conn_state;
	struct drm_connector *conn;
	u32 bpc = DC_DP_RGB888;
	u32 cfg;
	int i, idx;

	if (!drm_dev_enter(crtc->dev, &idx))
		return;

	for_each_new_connector_in_state(state, conn, conn_state, i) {
		if (conn_state->crtc != crtc)
			continue;
		if (conn->display_info.bpc == 10)
			bpc = DC_DP_RGB101010;
		else if (conn->display_info.bpc == 6)
			bpc = DC_DP_RGB666;
	}

	phytium_dc_set_pix_clock(dc, pipe, mode->crtc_clock);

	dc_writel(dc, pipe, DC_HDISPLAY,
		  FIELD_PREP(DC_DISP_END_MASK, mode->crtc_hdisplay) |
		  FIELD_PREP(DC_DISP_TOTAL_MASK, mode->crtc_htotal));

	cfg = FIELD_PREP(DC_SYNC_START_MASK, mode->crtc_hsync_start) |
	      FIELD_PREP(DC_SYNC_END_MASK, mode->crtc_hsync_end) |
	      DC_SYNC_PULSE_EN;
	if (!(mode->flags & DRM_MODE_FLAG_PHSYNC))
		cfg |= DC_SYNC_NEGATIVE;
	dc_writel(dc, pipe, DC_HSYNC, cfg);

	dc_writel(dc, pipe, DC_VDISPLAY,
		  FIELD_PREP(DC_DISP_END_MASK, mode->crtc_vdisplay) |
		  FIELD_PREP(DC_DISP_TOTAL_MASK, mode->crtc_vtotal));

	cfg = FIELD_PREP(DC_SYNC_START_MASK, mode->crtc_vsync_start) |
	      FIELD_PREP(DC_SYNC_END_MASK, mode->crtc_vsync_end) |
	      DC_SYNC_PULSE_EN;
	if (!(mode->flags & DRM_MODE_FLAG_PVSYNC))
		cfg |= DC_SYNC_NEGATIVE;
	dc_writel(dc, pipe, DC_VSYNC, cfg);

	dc_writel(dc, pipe, DC_PANEL_CONFIG,
		  DC_PANEL_DE_EN | DC_PANEL_DATA_EN | DC_PANEL_CLK_EN);
	dc_writel(dc, pipe, DC_DP_CONFIG,
		  FIELD_PREP(DC_DP_DATA_FORMAT_MASK, bpc) | DC_DP_OUTPUT_EN);

	dc_writel(dc, pipe, DC_FRAMEBUFFER_CLEAR_VALUE, 0);
	cfg = dc_readl(dc, pipe, DC_FRAMEBUFFER_CONFIG);
	cfg &= ~(DC_FB_SCALE | DC_FB_GAMMA);
	cfg |= DC_FB_OUTPUT | DC_FB_RESET | DC_FB_CLEAR;
	dc_writel(dc, pipe, DC_FRAMEBUFFER_CONFIG, cfg);

	drm_crtc_vblank_on(crtc);
	drm_dev_exit(idx);
}

static void phytium_crtc_atomic_disable(struct drm_crtc *crtc,
					struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct phytium_dc *dc = to_phytium_dc(crtc->dev);
	unsigned int pipe = to_phytium_crtc(crtc)->pipe;
	u32 core_rst = pipe ? DC1_CORE_SOFT_RESET : DC0_CORE_SOFT_RESET;
	int idx;

	if (drm_dev_enter(crtc->dev, &idx)) {
		dc_writel(dc, pipe, DC_CURSOR_CONFIG, DC_CURSOR_FORMAT_DISABLED);
		dc_clear_fb(dc, pipe);
		drm_crtc_wait_one_vblank(crtc);
		drm_crtc_vblank_off(crtc);

		phytium_dc_set_pix_clock(dc, pipe, 0);

		scoped_guard(spinlock_irqsave, &dc->reg_lock)
			writel(readl(dc->regs + DC_AQ_HI_CLOCK_CONTROL) |
			       core_rst,
			       dc->regs + DC_AQ_HI_CLOCK_CONTROL);
		usleep_range(20, 30);
		scoped_guard(spinlock_irqsave, &dc->reg_lock)
			writel(readl(dc->regs + DC_AQ_HI_CLOCK_CONTROL) &
			       ~core_rst,
			       dc->regs + DC_AQ_HI_CLOCK_CONTROL);
		usleep_range(20, 30);
		drm_dev_exit(idx);
	} else {
		drm_crtc_vblank_off(crtc);
	}

	if (new_state->event && !new_state->active) {
		guard(spinlock_irq)(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, new_state->event);
		new_state->event = NULL;
	}
}

static const struct drm_crtc_helper_funcs phytium_crtc_helper_funcs = {
	.mode_valid	= phytium_crtc_mode_valid,
	.atomic_check	= phytium_crtc_atomic_check,
	.atomic_begin	= phytium_crtc_atomic_begin,
	.atomic_flush	= phytium_crtc_atomic_flush,
	.atomic_enable	= phytium_crtc_atomic_enable,
	.atomic_disable	= phytium_crtc_atomic_disable,
};

int phytium_crtc_init(struct phytium_dc *dc, unsigned int pipe)
{
	static const u64 modifiers[] = {
		DRM_FORMAT_MOD_LINEAR,
		DRM_FORMAT_MOD_INVALID,
	};
	u32 formats[ARRAY_SIZE(phytium_formats)];
	struct phytium_plane *primary, *cursor;
	struct phytium_crtc *crtc;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(phytium_formats); i++)
		formats[i] = phytium_formats[i].fourcc;

	primary = drmm_universal_plane_alloc(&dc->base, struct phytium_plane,
					     base, 0, &phytium_plane_funcs,
					     formats, ARRAY_SIZE(formats),
					     modifiers, DRM_PLANE_TYPE_PRIMARY,
					     NULL);
	if (IS_ERR(primary))
		return PTR_ERR(primary);

	ret = drm_plane_create_blend_mode_property(&primary->base,
						   BIT(DRM_MODE_BLEND_PIXEL_NONE));
	if (ret)
		return ret;

	ret = drm_plane_create_color_properties(&primary->base,
						BIT(DRM_COLOR_YCBCR_BT601) |
						BIT(DRM_COLOR_YCBCR_BT709) |
						BIT(DRM_COLOR_YCBCR_BT2020),
						BIT(DRM_COLOR_YCBCR_LIMITED_RANGE),
						DRM_COLOR_YCBCR_BT601,
						DRM_COLOR_YCBCR_LIMITED_RANGE);
	if (ret)
		return ret;

	primary->pipe = pipe;
	drm_plane_helper_add(&primary->base, &phytium_primary_helper_funcs);

	cursor = drmm_universal_plane_alloc(&dc->base, struct phytium_plane,
					    base, 0, &phytium_plane_funcs,
					    phytium_cursor_formats,
					    ARRAY_SIZE(phytium_cursor_formats),
					    modifiers, DRM_PLANE_TYPE_CURSOR,
					    NULL);
	if (IS_ERR(cursor))
		return PTR_ERR(cursor);

	cursor->pipe = pipe;
	drm_plane_helper_add(&cursor->base, &phytium_cursor_helper_funcs);
	ret = drm_plane_create_blend_mode_property(&cursor->base,
						   BIT(DRM_MODE_BLEND_PREMULTI));
	if (ret)
		return ret;

	crtc = drmm_crtc_alloc_with_planes(&dc->base, struct phytium_crtc,
					   base, &primary->base, &cursor->base,
					   &phytium_crtc_funcs, "pipe-%u",
					   pipe);
	if (IS_ERR(crtc))
		return PTR_ERR(crtc);

	crtc->pipe = pipe;
	drm_crtc_helper_add(&crtc->base, &phytium_crtc_helper_funcs);

	ret = drm_mode_crtc_set_gamma_size(&crtc->base, PE2204_DC_GAMMA_SIZE);
	if (ret)
		return ret;

	drm_crtc_enable_color_mgmt(&crtc->base, 0, false, PE2204_DC_GAMMA_SIZE);
	return 0;
}
