// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 PWM controller driver
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/time.h>

/* LSD PWM synchronization offset inside phytium,pe2204-lsd-syscon */
#define LSD_PWM_SYNC_OFFSET	0x00
#define LSD_PWM_MAX_ID		7U

/* Controller-level dead-band generator registers */
#define REG_DB_CTRL		0x00
#define  DB_CTRL_RESET		BIT(0)
#define  DB_CTRL_POLSEL_MASK	GENMASK(3, 2)
#define  DB_CTRL_OUT_MODE_MASK	GENMASK(5, 4)
#define  DB_CTRL_OUT_FALL	BIT(0)
#define  DB_CTRL_OUT_RISE	BIT(1)
#define REG_DB_DLY		0x04
#define  DB_DLY_RISE_MASK	GENMASK(9, 0)
#define  DB_DLY_FALL_MASK	GENMASK(19, 10)
#define  DB_DLY_MAX		FIELD_MAX(DB_DLY_RISE_MASK)

/* Per-channel timer/PWM registers */
#define REG_TCTRL		0x04
#define  TCTRL_RESET		BIT(0)
#define  TCTRL_ENABLE		BIT(1)
#define  TCTRL_CNTMOD_UPDOWN	BIT(2)
#define  TCTRL_DIV_MASK		GENMASK(27, 16)
#define  TCTRL_DIV_MAX		FIELD_MAX(TCTRL_DIV_MASK)

#define REG_TPERIOD		0x0c
#define  PWM_PERIOD_MASK	GENMASK(15, 0)
#define  PWM_MAX_TPERIOD	FIELD_MAX(PWM_PERIOD_MASK)

#define REG_PWMCTRL		0x10
#define  PWMCTRL_ENABLE		BIT(2)
#define  PWMCTRL_POL_MASK	GENMASK(6, 4)
#define  PWMCTRL_POL_INVERSED	FIELD_PREP(PWMCTRL_POL_MASK, 3)
#define  PWMCTRL_POL_NORMAL	FIELD_PREP(PWMCTRL_POL_MASK, 4)
#define  PWMCTRL_ICOV		BIT(7)

#define REG_PWMCCR		0x14

#define PWM_NUM_CHANNELS	2
#define PWM_CHAN_BASE(ch)	(0x400 + 0x400 * (ch))
#define PWM_RESET_POLL_US	10U
#define PWM_RESET_TIMEOUT_US	1000U

struct phytium_pwm_wfhw {
	u32 tctrl;
	u32 pwmctrl;
	u16 tperiod;
	u16 pwmccr;
};

struct phytium_pwm_chip {
	void __iomem *base;
	struct clk *clk;
	struct regmap *lsd;
	u32 lsd_bit;
	unsigned long clk_rate;
	bool updown;
	struct phytium_pwm_wfhw saved_wf[PWM_NUM_CHANNELS];
};

static struct phytium_pwm_chip *to_phytium_pwm_chip(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static int pwm_phytium_round_waveform_tohw(struct pwm_chip *chip,
					   struct pwm_device *pwm,
					   const struct pwm_waveform *wf,
					   void *_wfhw)
{
	struct phytium_pwm_chip *priv = to_phytium_pwm_chip(chip);
	struct phytium_pwm_wfhw *wfhw = _wfhw;
	u64 total_ticks, div, mult, period_ticks, duty_ticks, offset_ticks;
	u32 pwmctrl = PWMCTRL_ENABLE | PWMCTRL_POL_NORMAL;
	u32 tctrl = TCTRL_ENABLE;
	int ret = 0;

	if (!wf->period_length_ns) {
		*wfhw = (struct phytium_pwm_wfhw){ };
		return 0;
	}

	mult = priv->updown ? 2 : 1;
	if (priv->updown)
		tctrl |= TCTRL_CNTMOD_UPDOWN;

	total_ticks = mul_u64_u64_div_u64(wf->period_length_ns, priv->clk_rate,
					  (u64)NSEC_PER_SEC * mult);
	if (total_ticks < 2) {
		period_ticks = 2;
		div = 0;
		ret = 1;
	} else {
		div = div_u64(total_ticks - 1, PWM_MAX_TPERIOD + 1);
		if (div > TCTRL_DIV_MAX && !priv->updown) {
			mult = 2;
			tctrl |= TCTRL_CNTMOD_UPDOWN;
			total_ticks = mul_u64_u64_div_u64(wf->period_length_ns,
							  priv->clk_rate,
							  (u64)NSEC_PER_SEC * 2);
			div = div_u64(total_ticks - 1, PWM_MAX_TPERIOD + 1);
		}
		div = min_t(u64, div, TCTRL_DIV_MAX);
		period_ticks = mul_u64_u64_div_u64(wf->period_length_ns,
						   priv->clk_rate,
						   (u64)NSEC_PER_SEC *
						   (div + 1) * mult);
		period_ticks = clamp_t(u64, period_ticks, 2,
				       PWM_MAX_TPERIOD + 1);
	}

	duty_ticks = mul_u64_u64_div_u64(wf->duty_length_ns, priv->clk_rate,
					 (u64)NSEC_PER_SEC * (div + 1) * mult);
	duty_ticks = min_t(u64, duty_ticks, period_ticks);

	offset_ticks = mul_u64_u64_div_u64(wf->duty_offset_ns, priv->clk_rate,
					   (u64)NSEC_PER_SEC * (div + 1) * mult);
	offset_ticks = min_t(u64, offset_ticks, period_ticks);

	if (duty_ticks >= 2 && offset_ticks &&
	    duty_ticks + offset_ticks >= period_ticks) {
		/*
		 * Inversed polarity produces active-high pulse at the end of
		 * the period; duty_ticks >= 2 ensures pwmccr < tperiod.
		 */
		pwmctrl = PWMCTRL_ENABLE | PWMCTRL_POL_INVERSED;
		wfhw->pwmccr = period_ticks - duty_ticks;
	} else {
		/*
		 * REG_PWMCCR compares against 0..tperiod (period_ticks - 1);
		 * writing >= tperiod overflows the comparator to 0% output.
		 */
		wfhw->pwmccr = min_t(u64, duty_ticks, period_ticks - 2);
	}

	wfhw->tctrl = tctrl | FIELD_PREP(TCTRL_DIV_MASK, (u32)div);
	wfhw->pwmctrl = pwmctrl;
	wfhw->tperiod = period_ticks - 1;

	return ret;
}

static int pwm_phytium_round_waveform_fromhw(struct pwm_chip *chip,
					     struct pwm_device *pwm,
					     const void *_wfhw,
					     struct pwm_waveform *wf)
{
	struct phytium_pwm_chip *priv = to_phytium_pwm_chip(chip);
	const struct phytium_pwm_wfhw *wfhw = _wfhw;
	u64 div, mult, period_ticks, ccr_ticks, ccr_ns;

	if (!(wfhw->tctrl & TCTRL_ENABLE) || !(wfhw->pwmctrl & PWMCTRL_ENABLE)) {
		*wf = (struct pwm_waveform){ };
		return 0;
	}

	div = FIELD_GET(TCTRL_DIV_MASK, wfhw->tctrl) + 1;
	mult = (wfhw->tctrl & TCTRL_CNTMOD_UPDOWN) ? 2 : 1;
	period_ticks = (u64)wfhw->tperiod + 1;
	ccr_ticks = min_t(u64, wfhw->pwmccr, period_ticks);

	wf->period_length_ns =
		mul_u64_u64_div_u64_roundup(period_ticks * div * mult,
					    NSEC_PER_SEC, priv->clk_rate);
	ccr_ns = mul_u64_u64_div_u64_roundup(ccr_ticks * div * mult,
					     NSEC_PER_SEC, priv->clk_rate);

	if ((wfhw->pwmctrl & PWMCTRL_POL_MASK) == PWMCTRL_POL_INVERSED) {
		wf->duty_length_ns =
			mul_u64_u64_div_u64_roundup((period_ticks - ccr_ticks) *
						    div * mult,
						    NSEC_PER_SEC,
						    priv->clk_rate);
		wf->duty_offset_ns = ccr_ns;
	} else {
		wf->duty_length_ns = ccr_ns;
		wf->duty_offset_ns = 0;
	}

	return 0;
}

static int pwm_phytium_read_waveform(struct pwm_chip *chip,
				     struct pwm_device *pwm,
				     void *_wfhw)
{
	struct phytium_pwm_chip *priv = to_phytium_pwm_chip(chip);
	struct phytium_pwm_wfhw *wfhw = _wfhw;
	void __iomem *ch_base = priv->base + PWM_CHAN_BASE(pwm->hwpwm);

	wfhw->tctrl = readl(ch_base + REG_TCTRL);
	wfhw->pwmctrl = readl(ch_base + REG_PWMCTRL);
	wfhw->tperiod = readl(ch_base + REG_TPERIOD) & PWM_PERIOD_MASK;
	wfhw->pwmccr = readl(ch_base + REG_PWMCCR) & PWM_PERIOD_MASK;

	return 0;
}

static bool pwm_phytium_wf_enabled(const struct phytium_pwm_wfhw *wfhw)
{
	return (wfhw->tctrl & TCTRL_ENABLE) && (wfhw->pwmctrl & PWMCTRL_ENABLE);
}

static void pwm_phytium_apply_hw(struct phytium_pwm_chip *priv,
				 unsigned int ch,
				 const struct phytium_pwm_wfhw *wfhw)
{
	void __iomem *ch_base = priv->base + PWM_CHAN_BASE(ch);
	u32 tctrl, pwmctrl;

	tctrl = readl(ch_base + REG_TCTRL);
	if (!pwm_phytium_wf_enabled(wfhw)) {
		writel(tctrl & ~TCTRL_ENABLE, ch_base + REG_TCTRL);
		pwmctrl = readl(ch_base + REG_PWMCTRL) &
			  ~(PWMCTRL_ENABLE | PWMCTRL_ICOV);
		writel(pwmctrl, ch_base + REG_PWMCTRL);
		return;
	}

	pwmctrl = readl(ch_base + REG_PWMCTRL);
	if ((tctrl & TCTRL_ENABLE) &&
	    (((pwmctrl & PWMCTRL_POL_MASK) != (wfhw->pwmctrl & PWMCTRL_POL_MASK)) ||
	     ((tctrl & TCTRL_CNTMOD_UPDOWN) != (wfhw->tctrl & TCTRL_CNTMOD_UPDOWN)))) {
		tctrl &= ~TCTRL_ENABLE;
		writel(tctrl, ch_base + REG_TCTRL);
	}

	if (!(tctrl & TCTRL_ENABLE))
		writel(wfhw->tctrl & ~TCTRL_ENABLE, ch_base + REG_TCTRL);

	/* Clear ICOV so disabled pin state stays inactive-low */
	writel(wfhw->pwmctrl, ch_base + REG_PWMCTRL);
	writel(wfhw->tperiod, ch_base + REG_TPERIOD);
	writel(wfhw->pwmccr, ch_base + REG_PWMCCR);
	writel(wfhw->tctrl, ch_base + REG_TCTRL);
}

static int pwm_phytium_write_waveform(struct pwm_chip *chip,
				      struct pwm_device *pwm,
				      const void *_wfhw)
{
	struct phytium_pwm_chip *priv = to_phytium_pwm_chip(chip);
	const struct phytium_pwm_wfhw *wfhw = _wfhw;

	priv->saved_wf[pwm->hwpwm] = *wfhw;
	pwm_phytium_apply_hw(priv, pwm->hwpwm, wfhw);
	return 0;
}

static void pwm_phytium_setup_deadband(struct device *dev,
				       struct phytium_pwm_chip *priv)
{
	u32 rise_ns = 0, fall_ns = 0, pol = 0, out_mode = 0, val;
	u64 rise_ticks, fall_ticks;

	of_property_read_u32(dev->of_node, "phytium,db-rising-delay-ns",
			     &rise_ns);
	of_property_read_u32(dev->of_node, "phytium,db-falling-delay-ns",
			     &fall_ns);
	of_property_read_u32(dev->of_node, "phytium,db-polarity", &pol);

	if (!rise_ns && !fall_ns) {
		writel(0, priv->base + REG_DB_CTRL);
		return;
	}

	if (rise_ns)
		out_mode |= DB_CTRL_OUT_RISE;
	if (fall_ns)
		out_mode |= DB_CTRL_OUT_FALL;

	rise_ticks = min_t(u64,
			   mul_u64_u64_div_u64(rise_ns, priv->clk_rate,
					       NSEC_PER_SEC),
			   DB_DLY_MAX);
	fall_ticks = min_t(u64,
			   mul_u64_u64_div_u64(fall_ns, priv->clk_rate,
					       NSEC_PER_SEC),
			   DB_DLY_MAX);

	writel(DB_CTRL_RESET, priv->base + REG_DB_CTRL);
	if (readl_poll_timeout(priv->base + REG_DB_CTRL, val,
			       !(val & DB_CTRL_RESET),
			       PWM_RESET_POLL_US, PWM_RESET_TIMEOUT_US))
		dev_warn(dev, "deadband reset timed out\n");
	writel(FIELD_PREP(DB_DLY_RISE_MASK, (u32)rise_ticks) |
	       FIELD_PREP(DB_DLY_FALL_MASK, (u32)fall_ticks),
	       priv->base + REG_DB_DLY);
	writel(FIELD_PREP(DB_CTRL_POLSEL_MASK,
			  min_t(u32, pol, FIELD_MAX(DB_CTRL_POLSEL_MASK))) |
	       FIELD_PREP(DB_CTRL_OUT_MODE_MASK, out_mode),
	       priv->base + REG_DB_CTRL);
}

static void pwm_phytium_lsd_disable(void *data)
{
	struct phytium_pwm_chip *priv = data;

	regmap_clear_bits(priv->lsd, LSD_PWM_SYNC_OFFSET, BIT(priv->lsd_bit));
}

static void pwm_phytium_hw_init(struct device *dev,
				struct phytium_pwm_chip *priv, bool reset_chans)
{
	unsigned int ch;

	if (reset_chans) {
		for (ch = 0; ch < PWM_NUM_CHANNELS; ch++) {
			void __iomem *ch_base = priv->base + PWM_CHAN_BASE(ch);
			u32 val;

			writel(TCTRL_RESET, ch_base + REG_TCTRL);
			if (readl_poll_timeout(ch_base + REG_TCTRL, val,
					       !(val & TCTRL_RESET),
					       PWM_RESET_POLL_US,
					       PWM_RESET_TIMEOUT_US))
				dev_warn(dev, "channel %u reset timed out\n",
					 ch);
		}
	}

	if (priv->lsd)
		regmap_set_bits(priv->lsd, LSD_PWM_SYNC_OFFSET,
				BIT(priv->lsd_bit));

	pwm_phytium_setup_deadband(dev, priv);
}

static const struct pwm_ops pwm_phytium_ops = {
	.sizeof_wfhw		= sizeof(struct phytium_pwm_wfhw),
	.round_waveform_tohw	= pwm_phytium_round_waveform_tohw,
	.round_waveform_fromhw	= pwm_phytium_round_waveform_fromhw,
	.read_waveform		= pwm_phytium_read_waveform,
	.write_waveform		= pwm_phytium_write_waveform,
};

static int pwm_phytium_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_pwm_chip *priv;
	struct pwm_chip *pchip;
	struct reset_control *rst;
	unsigned int ch;
	int ret;

	pchip = devm_pwmchip_alloc(dev, PWM_NUM_CHANNELS, sizeof(*priv));
	if (IS_ERR(pchip))
		return PTR_ERR(pchip);

	priv = to_phytium_pwm_chip(pchip);
	pchip->ops = &pwm_phytium_ops;
	pchip->atomic = true;
	platform_set_drvdata(pdev, pchip);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get PWM clock\n");

	priv->clk_rate = clk_get_rate(priv->clk);
	if (!priv->clk_rate || priv->clk_rate > NSEC_PER_SEC)
		return -EINVAL;

	rst = devm_reset_control_get_optional_shared_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return PTR_ERR(rst);

	priv->lsd = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							 "phytium,lsd-syscon",
							 1, &priv->lsd_bit);
	if (IS_ERR(priv->lsd)) {
		if (PTR_ERR(priv->lsd) != -ENOENT)
			return dev_err_probe(dev, PTR_ERR(priv->lsd),
					     "failed to get LSD syscon\n");
		priv->lsd = NULL;
	} else if (priv->lsd_bit > LSD_PWM_MAX_ID) {
		return dev_err_probe(dev, -EINVAL,
				     "invalid LSD PWM index %u\n",
				     priv->lsd_bit);
	}

	priv->updown = of_property_read_bool(dev->of_node,
					     "phytium,cntmod-updown");

	for (ch = 0; ch < PWM_NUM_CHANNELS; ch++)
		pwm_phytium_read_waveform(pchip, &pchip->pwms[ch],
					  &priv->saved_wf[ch]);

	pwm_phytium_hw_init(dev, priv,
			    !pwm_phytium_wf_enabled(&priv->saved_wf[0]) &&
			    !pwm_phytium_wf_enabled(&priv->saved_wf[1]));

	if (priv->lsd) {
		ret = devm_add_action_or_reset(dev, pwm_phytium_lsd_disable,
					       priv);
		if (ret)
			return ret;
	}

	return devm_pwmchip_add(dev, pchip);
}

static int pwm_phytium_suspend(struct device *dev)
{
	struct pwm_chip *pchip = dev_get_drvdata(dev);
	struct phytium_pwm_chip *priv = to_phytium_pwm_chip(pchip);
	struct phytium_pwm_wfhw off = { };
	unsigned int ch;

	for (ch = 0; ch < PWM_NUM_CHANNELS; ch++) {
		if (pwm_phytium_wf_enabled(&priv->saved_wf[ch]))
			pwm_phytium_apply_hw(priv, ch, &off);
	}

	if (priv->lsd)
		regmap_clear_bits(priv->lsd, LSD_PWM_SYNC_OFFSET,
				  BIT(priv->lsd_bit));

	clk_disable_unprepare(priv->clk);
	return 0;
}

static int pwm_phytium_resume(struct device *dev)
{
	struct pwm_chip *pchip = dev_get_drvdata(dev);
	struct phytium_pwm_chip *priv = to_phytium_pwm_chip(pchip);
	unsigned int ch;
	int ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	pwm_phytium_hw_init(dev, priv, true);
	for (ch = 0; ch < PWM_NUM_CHANNELS; ch++) {
		if (pwm_phytium_wf_enabled(&priv->saved_wf[ch]))
			pwm_phytium_apply_hw(priv, ch, &priv->saved_wf[ch]);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pwm_phytium_pm_ops,
				pwm_phytium_suspend, pwm_phytium_resume);

static const struct of_device_id phytium_pwm_dt_ids[] = {
	{ .compatible = "phytium,pe2204-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_pwm_dt_ids);

static struct platform_driver pwm_phytium_driver = {
	.driver = {
		.name		= "phytium-pwm",
		.of_match_table	= phytium_pwm_dt_ids,
		.pm		= pm_sleep_ptr(&pwm_phytium_pm_ops),
	},
	.probe = pwm_phytium_probe,
};
module_platform_driver(pwm_phytium_driver);

MODULE_AUTHOR("Yang Liu <yangliu2021@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium PE2204 PWM controller driver");
MODULE_LICENSE("GPL");
