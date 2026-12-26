/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Phytium PE2204 display controller and DisplayPort shared definitions
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#ifndef __PHYTIUM_DC_H__
#define __PHYTIUM_DC_H__

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_plane.h>

#define PE2204_NUM_PIPES		2
#define PE2204_DC_MAX_WIDTH		3840
#define PE2204_DC_MAX_HEIGHT		2160
#define PE2204_DC_MAX_CLOCK_KHZ		594000
#define PE2204_DC_ADDR_ALIGN		128
#define PE2204_DC_CURSOR_SIZE		32
#define PE2204_DC_STRIDE_MAX		GENMASK(15, 0)
#define PE2204_DC_U_STRIDE_MAX		GENMASK(16, 0)

/* Register block offset relative to DC MMIO base (0x32000000) */
#define DC_PIPE_BASE(pipe)		(0x1000 * (pipe))

/* Shared DC registers (manual 5.9.3 / 5.9.4) */
#define DC_AQ_HI_CLOCK_CONTROL		0x0000
#define DC1_CORE_SOFT_RESET		BIT(18)
#define DC0_CORE_SOFT_RESET		BIT(17)
#define DC_AXI_SOFT_RESET		BIT(16)
#define DC_AHB_SOFT_RESET		BIT(12)

#define DC_HSYNC			0x1438
#define DC_SYNC_START_MASK		GENMASK(14, 0)
#define DC_SYNC_END_MASK		GENMASK(29, 15)
#define DC_SYNC_PULSE_EN		BIT(30)
#define DC_SYNC_NEGATIVE		BIT(31)

#define DC_INTR				0x147c
#define DC_INTR_ENABLE			0x1480
#define DC_INT_VBLANK			BIT(0)

struct phytium_dp;

struct phytium_dc {
	struct drm_device base;
	void __iomem *regs;
	int irq;
	unsigned long pipe_mask;
	spinlock_t reg_lock;		/* protects DC_AQ_HI_CLOCK_CONTROL */
	struct mutex cmd_lock;		/* serializes pixel clock requests */
	spinlock_t hpd_lock;		/* protects HPD IRQ mask and state */
	struct work_struct hpd_work;
	struct phytium_dp *dp[PE2204_NUM_PIPES];
};

struct phytium_plane {
	struct drm_plane base;
	unsigned int pipe;
};

struct phytium_crtc {
	struct drm_crtc base;
	unsigned int pipe;
};

static inline struct phytium_dc *to_phytium_dc(struct drm_device *dev)
{
	return container_of(dev, struct phytium_dc, base);
}

static inline struct phytium_crtc *to_phytium_crtc(struct drm_crtc *crtc)
{
	return container_of(crtc, struct phytium_crtc, base);
}

static inline struct phytium_plane *to_phytium_plane(struct drm_plane *plane)
{
	return container_of(plane, struct phytium_plane, base);
}

static inline u32 dc_readl(struct phytium_dc *dc, unsigned int pipe, u32 reg)
{
	return readl(dc->regs + DC_PIPE_BASE(pipe) + reg);
}

static inline void dc_writel(struct phytium_dc *dc, unsigned int pipe, u32 reg,
			     u32 val)
{
	writel(val, dc->regs + DC_PIPE_BASE(pipe) + reg);
}

void phytium_dc_reset(struct phytium_dc *dc);
void phytium_dc_set_pix_clock(struct phytium_dc *dc, unsigned int pipe,
			      unsigned int clock_khz);

int phytium_crtc_init(struct phytium_dc *dc, unsigned int pipe);

int phytium_dp_init(struct phytium_dc *dc, unsigned int port);
int phytium_dp_resume(struct phytium_dc *dc);
void phytium_dp_audio_shutdown_all(struct phytium_dc *dc);
void phytium_dp_hpd_work_fn(struct work_struct *work);
irqreturn_t phytium_dp_hpd_irq_handler(struct phytium_dc *dc);

#endif /* __PHYTIUM_DC_H__ */
