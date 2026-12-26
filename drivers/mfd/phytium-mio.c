// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phytium PE2204 Multi-function I/O (MIO) Wrapper Driver
 *
 * Copyright (c) 2024, Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>
#include <linux/reset-controller.h>

#define PHYTIUM_MIO_FUNC_SEL		0x00
#define PHYTIUM_MIO_FUNC_MASK		GENMASK(1, 0)
#define PHYTIUM_MIO_MODE_I2C		0
#define PHYTIUM_MIO_MODE_UART		1
#define PHYTIUM_MIO_RESET_PULSE_US	2

struct phytium_mio {
	void __iomem *base;
	struct reset_control *rst;
	struct mutex lock; /* serializes reset pulse and mode restore */
	u32 mode;
	struct reset_controller_dev rcdev;
};

static struct phytium_mio *to_phytium_mio(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct phytium_mio, rcdev);
}

static void phytium_mio_apply_mode(struct phytium_mio *mio)
{
	u32 val;

	val = readl_relaxed(mio->base + PHYTIUM_MIO_FUNC_SEL);
	u32p_replace_bits(&val, mio->mode, PHYTIUM_MIO_FUNC_MASK);
	writel(val, mio->base + PHYTIUM_MIO_FUNC_SEL);
	/* Flush posted APB write before child protocol accesses */
	readl_relaxed(mio->base + PHYTIUM_MIO_FUNC_SEL);
}

static int phytium_mio_reset_reset(struct reset_controller_dev *rcdev,
				   unsigned long id)
{
	struct phytium_mio *mio = to_phytium_mio(rcdev);
	int ret;

	guard(mutex)(&mio->lock);
	if (mio->rst) {
		ret = reset_control_assert(mio->rst);
		if (ret)
			return ret;
		fsleep(PHYTIUM_MIO_RESET_PULSE_US);
		ret = reset_control_deassert(mio->rst);
		if (ret)
			return ret;
	}
	phytium_mio_apply_mode(mio);

	return 0;
}

static int phytium_mio_reset_assert(struct reset_controller_dev *rcdev,
				    unsigned long id)
{
	struct phytium_mio *mio = to_phytium_mio(rcdev);

	guard(mutex)(&mio->lock);
	return reset_control_assert(mio->rst);
}

static int phytium_mio_reset_deassert(struct reset_controller_dev *rcdev,
				      unsigned long id)
{
	struct phytium_mio *mio = to_phytium_mio(rcdev);
	int ret;

	guard(mutex)(&mio->lock);
	ret = reset_control_deassert(mio->rst);
	if (ret)
		return ret;
	phytium_mio_apply_mode(mio);

	return 0;
}

static int phytium_mio_reset_status(struct reset_controller_dev *rcdev,
				    unsigned long id)
{
	struct phytium_mio *mio = to_phytium_mio(rcdev);

	guard(mutex)(&mio->lock);
	return reset_control_status(mio->rst);
}

static int phytium_mio_reset_xlate(struct reset_controller_dev *rcdev,
				   const struct fwnode_reference_args *spec)
{
	return 0;
}

static const struct reset_control_ops phytium_mio_reset_ops = {
	.reset		= phytium_mio_reset_reset,
	.assert		= phytium_mio_reset_assert,
	.deassert	= phytium_mio_reset_deassert,
	.status		= phytium_mio_reset_status,
};

static int phytium_mio_detect_mode(struct device *dev, u32 *mode,
				   unsigned int *active_children)
{
	unsigned int count = 0;
	u32 detected = PHYTIUM_MIO_MODE_I2C;

	for_each_available_child_of_node_scoped(dev->of_node, child) {
		if (of_device_is_compatible(child, "phytium,pe2204-i2c") ||
		    of_device_is_compatible(child, "snps,designware-i2c"))
			detected = PHYTIUM_MIO_MODE_I2C;
		else if (of_device_is_compatible(child, "arm,pl011"))
			detected = PHYTIUM_MIO_MODE_UART;
		else
			return dev_err_probe(dev, -EINVAL,
					     "unsupported MIO child node %pOFn\n",
					     child);
		count++;
	}

	if (count > 1)
		return dev_err_probe(dev, -EINVAL,
				     "only one MIO protocol child may be enabled\n");

	*mode = detected;
	*active_children = count;
	return 0;
}

static int phytium_mio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned int active_children = 0;
	struct phytium_mio *mio;
	u32 mode;
	int ret;

	ret = phytium_mio_detect_mode(dev, &mode, &active_children);
	if (ret)
		return ret;
	if (!active_children)
		return 0;

	mio = devm_kzalloc_obj(dev, *mio);
	if (!mio)
		return -ENOMEM;

	mio->mode = mode;
	ret = devm_mutex_init(dev, &mio->lock);
	if (ret)
		return ret;

	mio->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mio->base))
		return PTR_ERR(mio->base);

	mio->rst = devm_reset_control_get_optional_exclusive_deasserted(dev,
									NULL);
	if (IS_ERR(mio->rst))
		return dev_err_probe(dev, PTR_ERR(mio->rst),
				     "failed to acquire MIO reset\n");

	phytium_mio_apply_mode(mio);

	mio->rcdev.owner = THIS_MODULE;
	mio->rcdev.nr_resets = 1;
	mio->rcdev.ops = &phytium_mio_reset_ops;
	mio->rcdev.dev = dev;
	mio->rcdev.fwnode_xlate = phytium_mio_reset_xlate;
	mio->rcdev.fwnode_reset_n_cells = 0;

	platform_set_drvdata(pdev, mio);

	ret = devm_reset_controller_register(dev, &mio->rcdev);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static int phytium_mio_resume(struct device *dev)
{
	struct phytium_mio *mio = dev_get_drvdata(dev);
	int ret;

	if (!mio)
		return 0;

	guard(mutex)(&mio->lock);
	ret = reset_control_deassert(mio->rst);
	if (ret)
		return ret;
	phytium_mio_apply_mode(mio);
	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(phytium_mio_pm_ops, NULL, phytium_mio_resume);

static const struct of_device_id phytium_mio_of_match[] = {
	{ .compatible = "phytium,pe2204-mio" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_mio_of_match);

static struct platform_driver phytium_mio_driver = {
	.probe	= phytium_mio_probe,
	.driver	= {
		.name		= "phytium-mio",
		.of_match_table	= phytium_mio_of_match,
		.pm		= pm_sleep_ptr(&phytium_mio_pm_ops),
	},
};
module_platform_driver(phytium_mio_driver);

MODULE_AUTHOR("Shaojun Yang <yangshaojun@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium PE2204 Multi-function I/O wrapper driver");
MODULE_LICENSE("GPL");
