// SPDX-License-Identifier: GPL-2.0
/*
 * Hardware monitoring driver for Phytium PE2204 fan tachometer
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/string.h>

#define TIMER_CTRL_REG			0x00
#define  TIMER_CTRL_MODE_MASK		GENMASK(1, 0)
#define  TIMER_CTRL_MODE_TACHO		1U
#define  TIMER_CTRL_RESET		BIT(2)
#define  TIMER_CTRL_ANTI_JITTER_MASK	GENMASK(19, 18)
#define  TIMER_CTRL_TACHO_MODE_MASK	GENMASK(21, 20)
#define  TIMER_CTRL_CNT_EN		BIT(25)
#define  TIMER_CTRL_TACHO_EN		BIT(31)
#define TIMER_TACHO_RES_REG		0x04
#define  TIMER_TACHO_RES_VALID		BIT(31)
#define  TIMER_TACHO_RES_MASK		GENMASK(30, 0)
#define TIMER_CMP_VALUE_UP_REG		0x08
#define TIMER_CMP_VALUE_LOW_REG		0x1c
#define TIMER_INT_MASK_REG		0x28
#define TIMER_INT_STAT_REG		0x2c
#define  TIMER_INT_CLR_MASK		GENMASK(5, 0)

#define TACHO_RESET_POLL_US		1U
#define TACHO_RESET_TIMEOUT_US		1000U
#define TACHO_RES_POLL_US		2000U
#define TACHO_RES_TIMEOUT_US		500000U
#define TACHO_WINDOW_DIVISOR		5UL
#define TACHO_MIN_WINDOW_TICKS		1000UL
#define TACHO_MAX_WINDOW_TICKS		0x7fffffffUL
#define TACHO_DEFAULT_PPR		2U

/* Matches ctrl_reg[21:20] (tach_mode): 00=falling, 01=rising, 10=both */
enum phytium_edge_mode {
	PHYTIUM_EDGE_FALLING = 0,
	PHYTIUM_EDGE_RISING = 1,
	PHYTIUM_EDGE_BOTH = 2,
};

struct phytium_tacho {
	void __iomem *base;
	struct clk *clk;
	unsigned long freq;
	u32 window_ticks;
	u8 edge_mode;
	u32 debounce;
	u32 pulses_per_rev;
};

static int phytium_tacho_init(struct phytium_tacho *tacho)
{
	u32 val;
	int ret;

	writel_relaxed(0, tacho->base + TIMER_INT_MASK_REG);
	writel_relaxed(TIMER_CTRL_RESET, tacho->base + TIMER_CTRL_REG);
	ret = readl_relaxed_poll_timeout(tacho->base + TIMER_CTRL_REG, val,
					 !(val & TIMER_CTRL_RESET),
					 TACHO_RESET_POLL_US,
					 TACHO_RESET_TIMEOUT_US);
	if (ret)
		return ret;

	writel_relaxed(TIMER_INT_CLR_MASK, tacho->base + TIMER_INT_STAT_REG);
	writel_relaxed(0, tacho->base + TIMER_CMP_VALUE_UP_REG);
	writel_relaxed(tacho->window_ticks - 1,
		       tacho->base + TIMER_CMP_VALUE_LOW_REG);

	val = TIMER_CTRL_TACHO_EN | TIMER_CTRL_CNT_EN |
	      FIELD_PREP(TIMER_CTRL_MODE_MASK, TIMER_CTRL_MODE_TACHO) |
	      FIELD_PREP(TIMER_CTRL_TACHO_MODE_MASK, tacho->edge_mode) |
	      FIELD_PREP(TIMER_CTRL_ANTI_JITTER_MASK, tacho->debounce);
	writel(val, tacho->base + TIMER_CTRL_REG);
	return 0;
}

static void phytium_tacho_stop_action(void *data)
{
	struct phytium_tacho *tacho = data;

	writel(0, tacho->base + TIMER_INT_MASK_REG);
	writel(0, tacho->base + TIMER_CTRL_REG);
}

static int phytium_get_fan_tach_rpm(struct phytium_tacho *priv, long *val)
{
	u32 raw;
	u64 div, rpm;
	int ret;

	/*
	 * TIMER_TACHO_RES_REG reports the pulse count observed over the
	 * window_ticks input-clock sampling interval.
	 */
	ret = readl_relaxed_poll_timeout(priv->base + TIMER_TACHO_RES_REG, raw,
					 raw & TIMER_TACHO_RES_VALID,
					 TACHO_RES_POLL_US,
					 TACHO_RES_TIMEOUT_US);
	if (ret)
		return ret;

	raw &= TIMER_TACHO_RES_MASK;
	if (!raw) {
		*val = 0;
		return 0;
	}

	div = ((u64)priv->window_ticks * priv->pulses_per_rev) <<
	      (priv->edge_mode == PHYTIUM_EDGE_BOTH ? 1 : 0);
	rpm = mul_u64_u64_div_u64((u64)priv->freq * 60ULL, raw, div);
	*val = min_t(u64, rpm, LONG_MAX);
	return 0;
}

static umode_t phytium_tacho_is_visible(const void *data,
					enum hwmon_sensor_types type,
					u32 attr, int channel)
{
	if (type == hwmon_fan && attr == hwmon_fan_input)
		return 0444;

	return 0;
}

static int phytium_tacho_read(struct device *dev, enum hwmon_sensor_types type,
			      u32 attr, int channel, long *val)
{
	struct phytium_tacho *priv = dev_get_drvdata(dev);

	if (type != hwmon_fan || attr != hwmon_fan_input)
		return -EOPNOTSUPP;

	return phytium_get_fan_tach_rpm(priv, val);
}

static const struct hwmon_channel_info * const phytium_tacho_info[] = {
	HWMON_CHANNEL_INFO(fan, HWMON_F_INPUT),
	NULL
};

static const struct hwmon_ops phytium_tacho_hwmon_ops = {
	.is_visible = phytium_tacho_is_visible,
	.read = phytium_tacho_read,
};

static const struct hwmon_chip_info phytium_tacho_chip_info = {
	.ops = &phytium_tacho_hwmon_ops,
	.info = phytium_tacho_info,
};

static int phytium_tacho_parse_properties(struct device *dev,
					  struct phytium_tacho *tacho)
{
	struct device_node *np = dev->of_node;
	const char *mode;
	u32 debounce = 0, ppr = TACHO_DEFAULT_PPR;

	tacho->edge_mode = PHYTIUM_EDGE_RISING;
	if (!of_property_read_string(np, "phytium,edge-mode", &mode)) {
		if (!strcmp(mode, "rising"))
			tacho->edge_mode = PHYTIUM_EDGE_RISING;
		else if (!strcmp(mode, "falling"))
			tacho->edge_mode = PHYTIUM_EDGE_FALLING;
		else if (!strcmp(mode, "both"))
			tacho->edge_mode = PHYTIUM_EDGE_BOTH;
		else
			return dev_err_probe(dev, -EINVAL,
					     "invalid edge-mode '%s'\n", mode);
	}

	if (!of_property_read_u32(np, "phytium,debounce-level", &debounce)) {
		if (debounce > FIELD_MAX(TIMER_CTRL_ANTI_JITTER_MASK))
			return dev_err_probe(dev, -EINVAL,
					     "invalid debounce-level %u\n",
					     debounce);
		tacho->debounce = debounce;
	}

	if (!of_property_read_u32(np, "pulses-per-revolution", &ppr)) {
		if (!ppr)
			return dev_err_probe(dev, -EINVAL,
					     "pulses-per-revolution must be non-zero\n");
	}
	tacho->pulses_per_rev = ppr;

	return 0;
}

static int phytium_tacho_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_tacho *tacho;
	struct device *hwmon;
	int ret;

	tacho = devm_kzalloc_obj(dev, *tacho);
	if (!tacho)
		return -ENOMEM;

	platform_set_drvdata(pdev, tacho);

	tacho->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tacho->base))
		return dev_err_probe(dev, PTR_ERR(tacho->base),
				     "failed to map registers\n");

	tacho->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(tacho->clk))
		return dev_err_probe(dev, PTR_ERR(tacho->clk),
				     "failed to get clock\n");

	tacho->freq = clk_get_rate(tacho->clk);
	if (!tacho->freq)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	/* Use a 200 ms sampling window so reads complete within 500 ms */
	tacho->window_ticks = clamp_t(unsigned long,
				      tacho->freq / TACHO_WINDOW_DIVISOR,
				      TACHO_MIN_WINDOW_TICKS,
				      TACHO_MAX_WINDOW_TICKS);

	ret = phytium_tacho_parse_properties(dev, tacho);
	if (ret)
		return ret;

	ret = phytium_tacho_init(tacho);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset tachometer\n");

	ret = devm_add_action_or_reset(dev, phytium_tacho_stop_action, tacho);
	if (ret)
		return ret;

	hwmon = devm_hwmon_device_register_with_info(dev, "phytium_tacho",
						     tacho,
						     &phytium_tacho_chip_info,
						     NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static int phytium_tacho_suspend(struct device *dev)
{
	struct phytium_tacho *tacho = dev_get_drvdata(dev);

	phytium_tacho_stop_action(tacho);
	clk_disable_unprepare(tacho->clk);
	return 0;
}

static int phytium_tacho_resume(struct device *dev)
{
	struct phytium_tacho *tacho = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(tacho->clk);
	if (ret)
		return ret;

	return phytium_tacho_init(tacho);
}

static DEFINE_SIMPLE_DEV_PM_OPS(phytium_tacho_pm_ops,
				phytium_tacho_suspend, phytium_tacho_resume);

static const struct of_device_id phytium_tacho_of_match[] = {
	{ .compatible = "phytium,pe2204-tacho" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_tacho_of_match);

static struct platform_driver phytium_tacho_driver = {
	.probe	= phytium_tacho_probe,
	.driver	= {
		.name			= "phytium-tacho",
		.of_match_table		= phytium_tacho_of_match,
		.pm			= pm_sleep_ptr(&phytium_tacho_pm_ops),
	},
};
module_platform_driver(phytium_tacho_driver);

MODULE_DESCRIPTION("Phytium PE2204 fan tachometer driver");
MODULE_AUTHOR("Zhang Yiqun <zhangyiqun@phytium.com.cn>");
MODULE_LICENSE("GPL");
