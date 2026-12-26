// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 GPIO controller driver
 *
 * Copyright (c) 2019-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>

#define GPIO_SWPORTA_DR		0x00
#define GPIO_SWPORTA_DDR	0x04
#define GPIO_EXT_PORTA		0x08
#define GPIO_INTEN		0x18
#define GPIO_INTMASK		0x1c
#define GPIO_INTTYPE_LEVEL	0x20
#define GPIO_INT_POLARITY	0x24
#define GPIO_INTSTATUS		0x28
#define GPIO_LS_SYNC		0x30
#define GPIO_DEBOUNCE		0x34
#define  GPIO_DEBOUNCE_CLK_MASK	GENMASK(15, 8)
#define GPIO_PORTA_EOI		0x38

#define PE2204_GPIO_MAX_NGPIO	16
#define GPIO_DEBOUNCE_MAX_PINS	8
#define GPIO_PCLK_MHZ		50
#define GPIO_DEBOUNCE_MAX_US	((FIELD_MAX(GPIO_DEBOUNCE_CLK_MASK) + 1) / \
				 (GPIO_PCLK_MHZ / 2))
#define GPIO_TOGGLE_MAX_TRIES	8

struct phytium_gpio {
	struct gpio_generic_chip gen_gc;
	void __iomem		*regs;
	unsigned int		irq[PE2204_GPIO_MAX_NGPIO];
	u32			wake_mask;
	u32			saved_dr;
	u32			saved_ddr;
	u32			saved_inten;
	u32			saved_intmask;
	u32			saved_inttype;
	u32			saved_polarity;
	u32			saved_ls_sync;
	u32			saved_debounce;
};

static void phytium_gpio_toggle_trigger(struct phytium_gpio *gpio,
					unsigned int offset)
{
	int tries = GPIO_TOGGLE_MAX_TRIES;
	u32 pol, v;

	do {
		v = !!(readl(gpio->regs + GPIO_EXT_PORTA) & BIT(offset));
		pol = readl(gpio->regs + GPIO_INT_POLARITY);
		if (v)
			pol &= ~BIT(offset);
		else
			pol |= BIT(offset);
		writel(pol, gpio->regs + GPIO_INT_POLARITY);
	} while (v != !!(readl(gpio->regs + GPIO_EXT_PORTA) & BIT(offset)) &&
		 --tries);
}

static void phytium_gpio_irq_ack(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	writel(BIT(hwirq), gpio->regs + GPIO_PORTA_EOI);
	if ((irqd_get_trigger_type(d) & IRQ_TYPE_SENSE_MASK) ==
	    IRQ_TYPE_EDGE_BOTH)
		phytium_gpio_toggle_trigger(gpio, hwirq);
}

static void phytium_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	writel(readl(gpio->regs + GPIO_INTMASK) | BIT(hwirq),
	       gpio->regs + GPIO_INTMASK);
}

static void phytium_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	writel(readl(gpio->regs + GPIO_INTMASK) & ~BIT(hwirq),
	       gpio->regs + GPIO_INTMASK);
}

static int phytium_gpio_irq_set_type(struct irq_data *d, unsigned int flow_type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);
	u32 lvl, pol;

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);

	lvl = readl(gpio->regs + GPIO_INTTYPE_LEVEL);
	pol = readl(gpio->regs + GPIO_INT_POLARITY);

	switch (flow_type) {
	case IRQ_TYPE_EDGE_BOTH:
		lvl |= BIT(hwirq);
		irq_set_handler_locked(d, handle_edge_irq);
		break;
	case IRQ_TYPE_EDGE_RISING:
		lvl |= BIT(hwirq);
		pol |= BIT(hwirq);
		irq_set_handler_locked(d, handle_edge_irq);
		break;
	case IRQ_TYPE_EDGE_FALLING:
		lvl |= BIT(hwirq);
		pol &= ~BIT(hwirq);
		irq_set_handler_locked(d, handle_edge_irq);
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		lvl &= ~BIT(hwirq);
		pol |= BIT(hwirq);
		irq_set_handler_locked(d, handle_level_irq);
		break;
	case IRQ_TYPE_LEVEL_LOW:
		lvl &= ~BIT(hwirq);
		pol &= ~BIT(hwirq);
		irq_set_handler_locked(d, handle_level_irq);
		break;
	default:
		return -EINVAL;
	}

	writel(lvl, gpio->regs + GPIO_INTTYPE_LEVEL);
	if (flow_type == IRQ_TYPE_EDGE_BOTH)
		phytium_gpio_toggle_trigger(gpio, hwirq);
	else
		writel(pol, gpio->regs + GPIO_INT_POLARITY);

	return 0;
}

static void phytium_gpio_irq_enable(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	gpiochip_enable_irq(gc, hwirq);

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	writel(readl(gpio->regs + GPIO_INTMASK) & ~BIT(hwirq),
	       gpio->regs + GPIO_INTMASK);
	writel(readl(gpio->regs + GPIO_INTEN) | BIT(hwirq),
	       gpio->regs + GPIO_INTEN);
}

static void phytium_gpio_irq_disable(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	scoped_guard(gpio_generic_lock_irqsave, &gpio->gen_gc) {
		writel(readl(gpio->regs + GPIO_INTEN) & ~BIT(hwirq),
		       gpio->regs + GPIO_INTEN);
		writel(readl(gpio->regs + GPIO_INTMASK) | BIT(hwirq),
		       gpio->regs + GPIO_INTMASK);
	}

	gpiochip_disable_irq(gc, hwirq);
}

static int phytium_gpio_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	unsigned int hwirq = irqd_to_hwirq(d);
	unsigned int parent_irq =
		gc->irq.parents[gc->irq.num_parents > 1 ? hwirq : 0];
	int ret;

	ret = irq_set_irq_wake(parent_irq, on);
	if (ret)
		return ret;

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	if (on)
		gpio->wake_mask |= BIT(hwirq);
	else
		gpio->wake_mask &= ~BIT(hwirq);

	return 0;
}

static void phytium_gpio_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	struct irq_chip *irqchip = irq_desc_get_chip(desc);
	unsigned int parent_irq = irq_desc_get_irq(desc);
	unsigned long pending;
	int offset;

	chained_irq_enter(irqchip, desc);

	pending = readl(gpio->regs + GPIO_INTSTATUS);
	for_each_set_bit(offset, &pending, gc->ngpio) {
		if (gc->irq.num_parents > 1 &&
		    gc->irq.map[offset] != parent_irq)
			continue;

		generic_handle_domain_irq(gc->irq.domain, offset);
	}

	chained_irq_exit(irqchip, desc);
}

static const struct irq_chip phytium_gpio_irq_chip = {
	.name			= "phytium-gpio",
	.irq_ack		= phytium_gpio_irq_ack,
	.irq_mask		= phytium_gpio_irq_mask,
	.irq_unmask		= phytium_gpio_irq_unmask,
	.irq_set_type		= phytium_gpio_irq_set_type,
	.irq_enable		= phytium_gpio_irq_enable,
	.irq_disable		= phytium_gpio_irq_disable,
	.irq_set_wake		= pm_sleep_ptr(phytium_gpio_irq_set_wake),
	.flags			= IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static int phytium_gpio_set_config(struct gpio_chip *gc, unsigned int offset,
				   unsigned long config)
{
	struct phytium_gpio *gpio = gpiochip_get_data(gc);
	u32 debounce_us, val;

	if (pinconf_to_config_param(config) != PIN_CONFIG_INPUT_DEBOUNCE)
		return gpiochip_generic_config(gc, offset, config);

	if (offset >= GPIO_DEBOUNCE_MAX_PINS)
		return -ENOTSUPP;

	debounce_us = pinconf_to_config_argument(config);
	if (debounce_us > GPIO_DEBOUNCE_MAX_US)
		return -ENOTSUPP;

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	val = readl(gpio->regs + GPIO_DEBOUNCE);
	if (debounce_us) {
		u32 div = debounce_us * (GPIO_PCLK_MHZ / 2) - 1;

		val &= ~GPIO_DEBOUNCE_CLK_MASK;
		val |= FIELD_PREP(GPIO_DEBOUNCE_CLK_MASK, div) | BIT(offset);
	} else {
		val &= ~BIT(offset);
	}
	writel(val, gpio->regs + GPIO_DEBOUNCE);

	return 0;
}

static int phytium_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_generic_chip_config cfg;
	struct phytium_gpio *gpio;
	struct gpio_irq_chip *girq;
	u32 ngpio = PE2204_GPIO_MAX_NGPIO;
	u32 port_mask;
	int err, irq_count;

	gpio = devm_kzalloc_obj(dev, *gpio);
	if (!gpio)
		return -ENOMEM;

	gpio->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gpio->regs))
		return PTR_ERR(gpio->regs);

	device_property_read_u32(dev, "ngpios", &ngpio);
	if (!ngpio || ngpio > PE2204_GPIO_MAX_NGPIO)
		return dev_err_probe(dev, -EINVAL, "invalid ngpios %u\n",
				     ngpio);

	port_mask = GENMASK(ngpio - 1, 0);
	writel(0, gpio->regs + GPIO_INTEN);
	writel(port_mask, gpio->regs + GPIO_INTMASK);
	writel(port_mask, gpio->regs + GPIO_PORTA_EOI);

	cfg = (struct gpio_generic_chip_config) {
		.dev = dev,
		.sz = 4,
		.dat = gpio->regs + GPIO_EXT_PORTA,
		.set = gpio->regs + GPIO_SWPORTA_DR,
		.dirout = gpio->regs + GPIO_SWPORTA_DDR,
		.flags = GPIO_GENERIC_PINCTRL_BACKEND,
	};

	err = gpio_generic_chip_init(&gpio->gen_gc, &cfg);
	if (err)
		return err;

	gpio->gen_gc.gc.ngpio = ngpio;
	gpio->gen_gc.gc.set_config = phytium_gpio_set_config;

	girq = &gpio->gen_gc.gc.irq;
	girq->handler = handle_bad_irq;
	girq->default_type = IRQ_TYPE_NONE;

	err = platform_irq_count(pdev);
	if (err < 0)
		return err;
	if (err != 1 && err != ngpio)
		return dev_err_probe(dev, -EINVAL,
				     "expected 1 or %u IRQs, got %d\n",
				     ngpio, err);

	for (irq_count = 0; irq_count < err; irq_count++) {
		int irq = platform_get_irq(pdev, irq_count);

		if (irq < 0)
			return irq;
		gpio->irq[irq_count] = irq;
	}

	girq->num_parents = irq_count;
	girq->parents = gpio->irq;
	girq->parent_handler = phytium_gpio_irq_handler;
	if (irq_count > 1)
		girq->map = girq->parents;

	gpio_irq_chip_set_chip(girq, &phytium_gpio_irq_chip);
	platform_set_drvdata(pdev, gpio);

	return devm_gpiochip_add_data(dev, &gpio->gen_gc.gc, gpio);
}

static int phytium_gpio_suspend(struct device *dev)
{
	struct phytium_gpio *gpio = dev_get_drvdata(dev);

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	gpio->saved_dr = readl(gpio->regs + GPIO_SWPORTA_DR);
	gpio->saved_ddr = readl(gpio->regs + GPIO_SWPORTA_DDR);
	gpio->saved_inten = readl(gpio->regs + GPIO_INTEN);
	gpio->saved_intmask = readl(gpio->regs + GPIO_INTMASK);
	gpio->saved_inttype = readl(gpio->regs + GPIO_INTTYPE_LEVEL);
	gpio->saved_polarity = readl(gpio->regs + GPIO_INT_POLARITY);
	gpio->saved_ls_sync = readl(gpio->regs + GPIO_LS_SYNC);
	gpio->saved_debounce = readl(gpio->regs + GPIO_DEBOUNCE);
	return 0;
}

static int phytium_gpio_resume(struct device *dev)
{
	struct phytium_gpio *gpio = dev_get_drvdata(dev);
	u32 clear_mask = GENMASK(gpio->gen_gc.gc.ngpio - 1, 0) &
			 ~gpio->wake_mask;

	guard(gpio_generic_lock_irqsave)(&gpio->gen_gc);
	writel(gpio->saved_dr, gpio->regs + GPIO_SWPORTA_DR);
	writel(gpio->saved_ddr, gpio->regs + GPIO_SWPORTA_DDR);
	writel(gpio->saved_inttype, gpio->regs + GPIO_INTTYPE_LEVEL);
	writel(gpio->saved_polarity, gpio->regs + GPIO_INT_POLARITY);
	writel(gpio->saved_ls_sync, gpio->regs + GPIO_LS_SYNC);
	writel(gpio->saved_debounce, gpio->regs + GPIO_DEBOUNCE);
	writel(clear_mask, gpio->regs + GPIO_PORTA_EOI);
	writel(gpio->saved_intmask, gpio->regs + GPIO_INTMASK);
	writel(gpio->saved_inten, gpio->regs + GPIO_INTEN);
	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(phytium_gpio_pm_ops,
			       phytium_gpio_suspend, phytium_gpio_resume);

static const struct of_device_id phytium_gpio_of_match[] = {
	{ .compatible = "phytium,pe2204-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_gpio_of_match);

static struct platform_driver phytium_gpio_driver = {
	.driver = {
		.name		= "gpio-phytium",
		.of_match_table	= phytium_gpio_of_match,
		.pm		= pm_sleep_ptr(&phytium_gpio_pm_ops),
	},
	.probe = phytium_gpio_probe,
};
module_platform_driver(phytium_gpio_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Chen Baozi <chenbaozi@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium PE2204 GPIO driver");
