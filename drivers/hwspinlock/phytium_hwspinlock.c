// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 hardware spinlock driver
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 * Author: Chen Baozi <chenbaozi@phytium.com.cn>
 *
 * Derived from drivers/hwspinlock/omap_hwspinlock.c
 *   Copyright (C) 2010-2015 Texas Instruments Incorporated - http://www.ti.com
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "hwspinlock_internal.h"

#define PHYTIUM_SEMA_NUM_LOCKS		32
#define PHYTIUM_SEMA_RLOCK(n)		(0x10 + (n) * sizeof(u32))
#define PHYTIUM_SEMA_RLOCK_LOCKED	BIT(0)
#define PHYTIUM_SEMA_RLOCK_UNLOCK	0
/* Throttle APB polling during contention */
#define PHYTIUM_SEMA_RELAX_NS		50

static int phytium_hwspinlock_trylock(struct hwspinlock *lock)
{
	void __iomem *lock_addr = (__force void __iomem *)lock->priv;

	return !(readl_relaxed(lock_addr) & PHYTIUM_SEMA_RLOCK_LOCKED);
}

static void phytium_hwspinlock_unlock(struct hwspinlock *lock)
{
	void __iomem *lock_addr = (__force void __iomem *)lock->priv;

	writel_relaxed(PHYTIUM_SEMA_RLOCK_UNLOCK, lock_addr);
}

static void phytium_hwspinlock_relax(struct hwspinlock *lock)
{
	ndelay(PHYTIUM_SEMA_RELAX_NS);
}

static const struct hwspinlock_ops phytium_hwspinlock_ops = {
	.trylock	= phytium_hwspinlock_trylock,
	.unlock		= phytium_hwspinlock_unlock,
	.relax		= phytium_hwspinlock_relax,
};

static int phytium_hwspinlock_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hwspinlock_device *bank;
	void __iomem *io_base;
	struct resource *res;
	u32 i;

	io_base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(io_base))
		return PTR_ERR(io_base);

	if (resource_size(res) < PHYTIUM_SEMA_RLOCK(PHYTIUM_SEMA_NUM_LOCKS))
		return dev_err_probe(dev, -EINVAL,
				     "register resource too small\n");

	bank = devm_kzalloc_flex(dev, *bank, lock, PHYTIUM_SEMA_NUM_LOCKS);
	if (!bank)
		return -ENOMEM;

	for (i = 0; i < PHYTIUM_SEMA_NUM_LOCKS; i++)
		bank->lock[i].priv = (__force void *)(io_base +
						      PHYTIUM_SEMA_RLOCK(i));

	return devm_hwspin_lock_register(dev, bank, &phytium_hwspinlock_ops,
					 0, PHYTIUM_SEMA_NUM_LOCKS);
}

static const struct of_device_id phytium_hwspinlock_of_match[] = {
	{ .compatible = "phytium,pe2204-hwspinlock" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_hwspinlock_of_match);

static struct platform_driver phytium_hwspinlock_driver = {
	.probe	= phytium_hwspinlock_probe,
	.driver	= {
		.name		= "phytium_hwspinlock",
		.of_match_table	= phytium_hwspinlock_of_match,
	},
};

static int __init phytium_hwspinlock_init(void)
{
	return platform_driver_register(&phytium_hwspinlock_driver);
}
postcore_initcall(phytium_hwspinlock_init);

static void __exit phytium_hwspinlock_exit(void)
{
	platform_driver_unregister(&phytium_hwspinlock_driver);
}
module_exit(phytium_hwspinlock_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Hardware spinlock driver for Phytium PE2204 SoCs");
MODULE_AUTHOR("Chen Baozi <chenbaozi@phytium.com.cn>");
