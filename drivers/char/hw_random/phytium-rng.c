// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium SoC RNG Driver
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/hw_random.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#define TRNG_CR			0x00
#define  TRNG_CR_RNGEN		BIT(0)
#define  TRNG_CR_ROSEN_MASK	GENMASK(7, 4)
#define  TRNG_CR_DIEN		BIT(16)
#define  TRNG_CR_ERIEN		BIT(17)
#define  TRNG_CR_IRQEN		BIT(24)
#define  TRNG_CR_IRQ_MASK	(TRNG_CR_DIEN | TRNG_CR_ERIEN | TRNG_CR_IRQEN)
#define TRNG_MSEL		0x04
#define  TRNG_MSEL_TRNG		0
/* Status bits are write-1-to-clear (W1C) */
#define TRNG_SR			0x08
#define  TRNG_SR_HTF		BIT(0)
#define  TRNG_SR_DRDY		BIT(1)
#define  TRNG_SR_ERERR		BIT(3)
#define  TRNG_SR_ERR_MASK	(TRNG_SR_HTF | TRNG_SR_ERERR)
#define  TRNG_SR_CLR_ALL	(TRNG_SR_HTF | TRNG_SR_DRDY | TRNG_SR_ERERR)
#define TRNG_DR			0x0c

#define TRNG_POLL_DELAY_US	10
#define TRNG_POLL_TIMEOUT_US	10000

struct phytium_rng {
	struct hwrng rng;
	void __iomem *base;
	bool active;
};

static void phytium_rng_hw_enable(struct phytium_rng *priv)
{
	u32 reg;

	/* Select true random number generator (TRNG) mode */
	writel(TRNG_MSEL_TRNG, priv->base + TRNG_MSEL);
	writel(TRNG_SR_CLR_ALL, priv->base + TRNG_SR);

	reg = readl(priv->base + TRNG_CR);
	reg &= ~TRNG_CR_IRQ_MASK;
	reg |= TRNG_CR_ROSEN_MASK | TRNG_CR_RNGEN;
	writel(reg, priv->base + TRNG_CR);
}

static void phytium_rng_hw_disable(struct phytium_rng *priv)
{
	u32 reg;

	reg = readl(priv->base + TRNG_CR);
	reg &= ~(TRNG_CR_ROSEN_MASK | TRNG_CR_RNGEN);
	writel(reg, priv->base + TRNG_CR);
	writel(TRNG_SR_CLR_ALL, priv->base + TRNG_SR);
}

static int phytium_rng_init(struct hwrng *rng)
{
	struct phytium_rng *priv = container_of(rng, struct phytium_rng, rng);

	phytium_rng_hw_enable(priv);
	priv->active = true;

	return 0;
}

static void phytium_rng_cleanup(struct hwrng *rng)
{
	struct phytium_rng *priv = container_of(rng, struct phytium_rng, rng);

	priv->active = false;
	phytium_rng_hw_disable(priv);
}

static int phytium_rng_read(struct hwrng *rng, void *buf, size_t max, bool wait)
{
	struct phytium_rng *priv = container_of(rng, struct phytium_rng, rng);
	u32 *out = buf;
	int total = 0;

	while (max >= sizeof(u32)) {
		u32 reg;
		int err;

		reg = readl(priv->base + TRNG_SR);
		if (reg & TRNG_SR_ERR_MASK) {
			phytium_rng_hw_disable(priv);
			phytium_rng_hw_enable(priv);
			reg = 0;
		}

		if (!(reg & TRNG_SR_DRDY)) {
			if (!wait)
				break;
			err = readl_poll_timeout(priv->base + TRNG_SR, reg,
						 reg & (TRNG_SR_DRDY |
							TRNG_SR_ERR_MASK),
						 TRNG_POLL_DELAY_US,
						 TRNG_POLL_TIMEOUT_US);
			if (err || (reg & TRNG_SR_ERR_MASK)) {
				phytium_rng_hw_disable(priv);
				phytium_rng_hw_enable(priv);
				return total ? total : -EIO;
			}
		}

		*out++ = readl(priv->base + TRNG_DR);
		writel(TRNG_SR_DRDY, priv->base + TRNG_SR);

		max -= sizeof(u32);
		total += sizeof(u32);
	}

	return total;
}

static int phytium_rng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_rng *priv;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	platform_set_drvdata(pdev, priv);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->rng.name = pdev->name;
	priv->rng.init = phytium_rng_init;
	priv->rng.cleanup = phytium_rng_cleanup;
	priv->rng.read = phytium_rng_read;

	return devm_hwrng_register(dev, &priv->rng);
}

static int phytium_rng_suspend(struct device *dev)
{
	struct phytium_rng *priv = dev_get_drvdata(dev);

	if (priv->active)
		phytium_rng_hw_disable(priv);

	return 0;
}

static int phytium_rng_resume(struct device *dev)
{
	struct phytium_rng *priv = dev_get_drvdata(dev);

	if (priv->active)
		phytium_rng_hw_enable(priv);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(phytium_rng_pm_ops,
				phytium_rng_suspend, phytium_rng_resume);

static const struct of_device_id phytium_rng_dt_ids[] = {
	{ .compatible = "phytium,pe2204-rng" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_rng_dt_ids);

static struct platform_driver phytium_rng_driver = {
	.probe = phytium_rng_probe,
	.driver = {
		.name		= "phytium-rng",
		.of_match_table	= phytium_rng_dt_ids,
		.pm		= pm_sleep_ptr(&phytium_rng_pm_ops),
	},
};
module_platform_driver(phytium_rng_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Phytium random number generator driver");
MODULE_AUTHOR("Chen Baozi <chenbaozi@phytium.com.cn>");
