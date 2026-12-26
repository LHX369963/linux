// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 display controller DRM/KMS driver
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/aperture.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "phytium_dc.h"

#define DRV_NAME			"phytium-dc-drm"

#define DC_PIXEL_CLK_CONFIG(pipe)	(0x00f0 + 0x4 * (pipe))
#define DC_PIXEL_CLK_ACK		BIT(31)
#define DC_PIXEL_CLK_REQ		BIT(30)
#define DC_PIXEL_CLK_FREQ_SEL_MASK	GENMASK(29, 0)

void phytium_dc_reset(struct phytium_dc *dc)
{
	u32 core = ((dc->pipe_mask & BIT(0)) ? DC0_CORE_SOFT_RESET : 0) |
		   ((dc->pipe_mask & BIT(1)) ? DC1_CORE_SOFT_RESET : 0);
	const u32 seq[] = {
		core,
		core | DC_AXI_SOFT_RESET,
		core | DC_AXI_SOFT_RESET | DC_AHB_SOFT_RESET,
		core | DC_AXI_SOFT_RESET,
		core,
		0,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		scoped_guard(spinlock_irqsave, &dc->reg_lock) {
			u32 cfg = readl(dc->regs + DC_AQ_HI_CLOCK_CONTROL);

			cfg &= ~(DC0_CORE_SOFT_RESET | DC1_CORE_SOFT_RESET |
				 DC_AXI_SOFT_RESET | DC_AHB_SOFT_RESET);
			writel(cfg | seq[i], dc->regs + DC_AQ_HI_CLOCK_CONTROL);
		}
		usleep_range(20, 30);
	}
}

void phytium_dc_set_pix_clock(struct phytium_dc *dc, unsigned int pipe,
			      unsigned int clock_khz)
{
	void __iomem *reg = dc->regs + DC_PIXEL_CLK_CONFIG(pipe);
	u32 val;
	int ret;

	guard(mutex)(&dc->cmd_lock);
	writel(DC_PIXEL_CLK_REQ |
	       FIELD_PREP(DC_PIXEL_CLK_FREQ_SEL_MASK, clock_khz),
	       reg);

	ret = readl_poll_timeout(reg, val, val & DC_PIXEL_CLK_ACK, 15, 1500000);
	writel(val & ~DC_PIXEL_CLK_REQ, reg);
	if (ret) {
		drm_err(&dc->base, "pipe %u pixel clock reply timeout\n", pipe);
		return;
	}

	ret = readl_poll_timeout(reg, val, !(val & DC_PIXEL_CLK_ACK), 15,
				 750000);
	if (ret) {
		drm_err(&dc->base, "pipe %u pixel clock clear timeout\n", pipe);
		return;
	}

	usleep_range(50, 75);
}

static void phytium_dc_irq_reset(struct phytium_dc *dc)
{
	unsigned int i;

	for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
		(void)dc_readl(dc, i, DC_INTR);
		dc_writel(dc, i, DC_INTR_ENABLE, 0);
	}
}

static irqreturn_t phytium_irq_handler(int irq, void *data)
{
	struct phytium_dc *dc = data;
	irqreturn_t ret = IRQ_NONE;
	unsigned int i, virt = 0;

	for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
		if (dc_readl(dc, i, DC_INTR) & DC_INT_VBLANK) {
			drm_handle_vblank(&dc->base, virt);
			ret = IRQ_HANDLED;
		}
		virt++;
	}

	if (phytium_dp_hpd_irq_handler(dc) == IRQ_HANDLED)
		ret = IRQ_HANDLED;

	return ret;
}

static int phytium_dumb_create(struct drm_file *file_priv,
			       struct drm_device *dev,
			       struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(dev, args, PE2204_DC_ADDR_ALIGN, 0);
	if (ret)
		return ret;

	return drm_gem_dma_dumb_create_internal(file_priv, dev, args);
}

static struct drm_framebuffer *
phytium_fb_create(struct drm_device *dev, struct drm_file *file_priv,
		  const struct drm_format_info *info,
		  const struct drm_mode_fb_cmd2 *mode_cmd)
{
	unsigned int i;

	if (info->num_planes > 2)
		return ERR_PTR(-EINVAL);

	for (i = 0; i < info->num_planes; i++) {
		u32 max_stride = i ? PE2204_DC_U_STRIDE_MAX :
				     PE2204_DC_STRIDE_MAX;

		if (mode_cmd->modifier[i] != DRM_FORMAT_MOD_LINEAR)
			return ERR_PTR(-EINVAL);
		if (mode_cmd->pitches[i] > max_stride)
			return ERR_PTR(-EINVAL);
		if ((mode_cmd->offsets[i] | mode_cmd->pitches[i]) &
		    (PE2204_DC_ADDR_ALIGN - 1))
			return ERR_PTR(-EINVAL);
	}

	return drm_gem_fb_create(dev, file_priv, info, mode_cmd);
}

static const struct drm_mode_config_funcs phytium_mode_funcs = {
	.fb_create	= phytium_fb_create,
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs phytium_mode_helper_funcs = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

DEFINE_DRM_GEM_DMA_FOPS(phytium_drm_fops);

static const struct drm_driver phytium_drm_driver = {
	.driver_features	= DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops			= &phytium_drm_fops,
	.name			= DRV_NAME,
	.desc			= "Phytium PE2204 Display Controller",
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(phytium_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static void phytium_teardown(struct phytium_dc *dc)
{
	drm_kms_helper_poll_fini(&dc->base);
	synchronize_irq(dc->irq);
	cancel_work_sync(&dc->hpd_work);
	phytium_dp_audio_shutdown_all(dc);
	drm_atomic_helper_shutdown(&dc->base);
}

static int phytium_platform_probe(struct platform_device *pdev)
{
	struct device *d = &pdev->dev;
	struct phytium_dc *dc;
	unsigned int i;
	int irq, ret;

	ret = dma_set_mask_and_coherent(d, DMA_BIT_MASK(40));
	if (ret)
		return ret;

	dc = devm_drm_dev_alloc(d, &phytium_drm_driver, struct phytium_dc, base);
	if (IS_ERR(dc))
		return PTR_ERR(dc);

	dc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dc->regs))
		return PTR_ERR(dc->regs);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	dc->irq = irq;

	spin_lock_init(&dc->reg_lock);
	spin_lock_init(&dc->hpd_lock);
	ret = drmm_mutex_init(&dc->base, &dc->cmd_lock);
	if (ret)
		return ret;
	INIT_WORK(&dc->hpd_work, phytium_dp_hpd_work_fn);

	for (i = 0; i < PE2204_NUM_PIPES; i++) {
		struct device_node *remote __free(device_node) =
			of_graph_get_remote_node(d->of_node, i, 0);

		if (remote)
			dc->pipe_mask |= BIT(i);
	}

	if (!dc->pipe_mask)
		return dev_err_probe(d, -ENODEV, "no active display endpoints\n");

	ret = drm_vblank_init(&dc->base, hweight_long(dc->pipe_mask));
	if (ret)
		return ret;

	ret = aperture_remove_all_conflicting_devices(DRV_NAME);
	if (ret)
		return ret;

	ret = drmm_mode_config_init(&dc->base);
	if (ret)
		return ret;

	dc->base.mode_config.max_width = PE2204_DC_MAX_WIDTH;
	dc->base.mode_config.max_height = PE2204_DC_MAX_HEIGHT;
	dc->base.mode_config.cursor_width = PE2204_DC_CURSOR_SIZE;
	dc->base.mode_config.cursor_height = PE2204_DC_CURSOR_SIZE;
	dc->base.mode_config.preferred_depth = 24;
	dc->base.mode_config.funcs = &phytium_mode_funcs;
	dc->base.mode_config.helper_private = &phytium_mode_helper_funcs;

	phytium_dc_reset(dc);
	for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
		ret = phytium_crtc_init(dc, i);
		if (ret)
			return ret;

		ret = phytium_dp_init(dc, i);
		if (ret)
			return ret;
	}
	drm_mode_config_reset(&dc->base);

	phytium_dc_irq_reset(dc);
	ret = devm_request_irq(d, irq, phytium_irq_handler, IRQF_SHARED,
			       DRV_NAME, dc);
	if (ret)
		return dev_err_probe(d, ret, "failed to request irq\n");

	platform_set_drvdata(pdev, dc);

	ret = drm_dev_register(&dc->base, 0);
	if (ret)
		return ret;

	drmm_kms_helper_poll_init(&dc->base);
	drm_client_setup(&dc->base, NULL);
	return 0;
}

static void phytium_platform_shutdown(struct platform_device *pdev)
{
	phytium_teardown(platform_get_drvdata(pdev));
}

static void phytium_platform_remove(struct platform_device *pdev)
{
	struct phytium_dc *dc = platform_get_drvdata(pdev);

	phytium_teardown(dc);
	drm_dev_unplug(&dc->base);
	phytium_dp_audio_shutdown_all(dc);
	phytium_dc_reset(dc);
	phytium_dc_irq_reset(dc);
	synchronize_irq(dc->irq);
}

static int phytium_drm_suspend(struct device *d)
{
	struct phytium_dc *dc = dev_get_drvdata(d);
	int ret;

	ret = drm_mode_config_helper_suspend(&dc->base);
	if (!ret) {
		synchronize_irq(dc->irq);
		cancel_work_sync(&dc->hpd_work);
	}

	return ret;
}

static int phytium_drm_resume(struct device *d)
{
	struct phytium_dc *dc = dev_get_drvdata(d);
	int dp_ret, ret;

	phytium_dc_reset(dc);
	phytium_dc_irq_reset(dc);
	dp_ret = phytium_dp_resume(dc);
	ret = drm_mode_config_helper_resume(&dc->base);
	drm_helper_hpd_irq_event(&dc->base);

	return ret ?: dp_ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(phytium_drm_pm_ops,
				phytium_drm_suspend, phytium_drm_resume);

static const struct of_device_id phytium_of_ids[] = {
	{ .compatible = "phytium,pe2204-dc" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_of_ids);

static struct platform_driver phytium_platform_driver = {
	.probe		= phytium_platform_probe,
	.remove		= phytium_platform_remove,
	.shutdown	= phytium_platform_shutdown,
	.driver		= {
		.name		= DRV_NAME,
		.of_match_table	= phytium_of_ids,
		.pm		= pm_sleep_ptr(&phytium_drm_pm_ops),
	},
};
module_platform_driver(phytium_platform_driver);

MODULE_AUTHOR("Yang Xun <yangxun@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium PE2204 Display Controller DRM Driver");
MODULE_LICENSE("GPL");
