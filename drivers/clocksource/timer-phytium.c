// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 Timer/Tacho general-purpose timer driver
 *
 * Copyright (c) 2024 Phytium Technology Co., Ltd.
 */

#define pr_fmt(fmt) "phytium-timer: " fmt

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/container_of.h>
#include <linux/cpumask.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irqdomain.h>
#include <linux/limits.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "timer-of.h"

#define PHYTIUM_TIMER_CTRL		0x00
#define  PHYTIUM_TIMER_CTRL_RESET	BIT_U32(2)
#define  PHYTIUM_TIMER_CTRL_FORCE_LOAD	BIT_U32(3)
#define  PHYTIUM_TIMER_CTRL_RESTART	BIT_U32(22)
#define  PHYTIUM_TIMER_CTRL_64BIT	BIT_U32(24)
#define  PHYTIUM_TIMER_CTRL_ENABLE	BIT_U32(25)
#define  PHYTIUM_TIMER_CTRL_CNT_CLR	BIT_U32(26)
#define  PHYTIUM_TIMER_CTRL_MODE_ONCE	BIT_U32(27)
#define PHYTIUM_TIMER_CMP_LO		0x1c
#define PHYTIUM_TIMER_CNT_HI		0x20
#define PHYTIUM_TIMER_CNT_LO		0x24
#define PHYTIUM_TIMER_INT_MASK		0x28
#define PHYTIUM_TIMER_INT_STAT		0x2c
#define  PHYTIUM_TIMER_INT_ONCECMP	BIT_U32(3)
#define  PHYTIUM_TIMER_INT_CYCCMP	BIT_U32(4)
#define  PHYTIUM_TIMER_INT_ALL		GENMASK_U32(5, 0)
#define PHYTIUM_TIMER_START_VAL		0x38

#define PHYTIUM_TIMER_RESET_TIMEOUT_US	1000
#define PHYTIUM_TIMER_RATING		250
#define PHYTIUM_TIMER_MIN_DELTA		0x10

struct phytium_timer {
	raw_spinlock_t lock;
	u32 period_ticks;
	struct timer_of to;
	struct clocksource cs;
};

static bool phytium_cs_registered __initdata;
static bool phytium_ce_registered __initdata;

static int __init phytium_timer_reset(void __iomem *base)
{
	u32 val;
	int ret;

	writel_relaxed(0, base + PHYTIUM_TIMER_INT_MASK);
	writel_relaxed(PHYTIUM_TIMER_CTRL_RESET, base + PHYTIUM_TIMER_CTRL);
	ret = readl_relaxed_poll_timeout_atomic(base + PHYTIUM_TIMER_CTRL, val,
						!(val & PHYTIUM_TIMER_CTRL_RESET),
						1, PHYTIUM_TIMER_RESET_TIMEOUT_US);
	if (ret)
		return ret;

	writel_relaxed(PHYTIUM_TIMER_INT_ALL, base + PHYTIUM_TIMER_INT_STAT);
	return 0;
}

static u64 phytium_timer_cs_read(struct clocksource *cs)
{
	struct phytium_timer *tmr = container_of(cs, struct phytium_timer, cs);
	void __iomem *base = timer_of_base(&tmr->to);
	u32 lo, hi, hi2;

	/*
	 * Reading CNT_LO latches CNT_HI in hardware. Since both live and
	 * latched CNT_HI are monotonic, hi == hi2 guarantees CNT_HI did not
	 * change across the CNT_LO sample even under concurrent CPUs or NMIs.
	 */
	do {
		hi = readl_relaxed(base + PHYTIUM_TIMER_CNT_HI);
		lo = readl_relaxed(base + PHYTIUM_TIMER_CNT_LO);
		hi2 = readl_relaxed(base + PHYTIUM_TIMER_CNT_HI);
	} while (hi != hi2);

	return ((u64)hi << 32) | lo;
}

static void phytium_timer_cs_suspend(struct clocksource *cs)
{
	struct phytium_timer *tmr = container_of(cs, struct phytium_timer, cs);

	/* Keep 64-bit mode selected while paused to preserve the frozen count. */
	writel_relaxed(PHYTIUM_TIMER_CTRL_64BIT,
		       timer_of_base(&tmr->to) + PHYTIUM_TIMER_CTRL);
}

static void phytium_timer_cs_resume(struct clocksource *cs)
{
	struct phytium_timer *tmr = container_of(cs, struct phytium_timer, cs);

	writel_relaxed(PHYTIUM_TIMER_CTRL_64BIT | PHYTIUM_TIMER_CTRL_ENABLE,
		       timer_of_base(&tmr->to) + PHYTIUM_TIMER_CTRL);
}

static void phytium_timer_stop(struct phytium_timer *tmr)
{
	void __iomem *base = timer_of_base(&tmr->to);

	writel_relaxed(0, base + PHYTIUM_TIMER_INT_MASK);
	writel_relaxed(0, base + PHYTIUM_TIMER_CTRL);
	writel_relaxed(PHYTIUM_TIMER_CTRL_CNT_CLR, base + PHYTIUM_TIMER_CTRL);
	writel_relaxed(PHYTIUM_TIMER_INT_ALL, base + PHYTIUM_TIMER_INT_STAT);
}

static int phytium_timer_shutdown(struct clock_event_device *evt)
{
	struct phytium_timer *tmr = container_of(evt, struct phytium_timer,
						 to.clkevt);

	guard(raw_spinlock_irqsave)(&tmr->lock);
	phytium_timer_stop(tmr);
	(void)readl_relaxed(timer_of_base(&tmr->to) + PHYTIUM_TIMER_CTRL);
	return 0;
}

static int phytium_timer_set_periodic(struct clock_event_device *evt)
{
	struct phytium_timer *tmr = container_of(evt, struct phytium_timer,
						 to.clkevt);
	void __iomem *base = timer_of_base(&tmr->to);

	guard(raw_spinlock_irqsave)(&tmr->lock);
	phytium_timer_stop(tmr);
	writel_relaxed(0, base + PHYTIUM_TIMER_START_VAL);
	writel_relaxed(tmr->period_ticks, base + PHYTIUM_TIMER_CMP_LO);
	writel_relaxed(PHYTIUM_TIMER_CTRL_RESTART |
		       PHYTIUM_TIMER_CTRL_FORCE_LOAD,
		       base + PHYTIUM_TIMER_CTRL);
	writel_relaxed(PHYTIUM_TIMER_INT_CYCCMP, base + PHYTIUM_TIMER_INT_MASK);
	writel_relaxed(PHYTIUM_TIMER_CTRL_RESTART | PHYTIUM_TIMER_CTRL_ENABLE,
		       base + PHYTIUM_TIMER_CTRL);
	(void)readl_relaxed(base + PHYTIUM_TIMER_CTRL);
	return 0;
}

static int phytium_timer_set_next_event(unsigned long delta,
					struct clock_event_device *evt)
{
	struct phytium_timer *tmr = container_of(evt, struct phytium_timer,
						 to.clkevt);
	void __iomem *base = timer_of_base(&tmr->to);

	guard(raw_spinlock_irqsave)(&tmr->lock);
	phytium_timer_stop(tmr);
	writel_relaxed(0, base + PHYTIUM_TIMER_START_VAL);
	writel_relaxed((u32)delta, base + PHYTIUM_TIMER_CMP_LO);
	writel_relaxed(PHYTIUM_TIMER_CTRL_MODE_ONCE |
		       PHYTIUM_TIMER_CTRL_FORCE_LOAD,
		       base + PHYTIUM_TIMER_CTRL);
	writel_relaxed(PHYTIUM_TIMER_INT_ONCECMP, base + PHYTIUM_TIMER_INT_MASK);
	writel_relaxed(PHYTIUM_TIMER_CTRL_MODE_ONCE | PHYTIUM_TIMER_CTRL_ENABLE,
		       base + PHYTIUM_TIMER_CTRL);
	(void)readl_relaxed(base + PHYTIUM_TIMER_CTRL);
	return 0;
}

static irqreturn_t phytium_timer_isr(int irq, void *dev_id)
{
	struct phytium_timer *tmr = dev_id;
	void __iomem *base = timer_of_base(&tmr->to);
	u32 status;

	scoped_guard(raw_spinlock, &tmr->lock) {
		status = readl_relaxed(base + PHYTIUM_TIMER_INT_STAT);
		if (!(status & (PHYTIUM_TIMER_INT_ONCECMP | PHYTIUM_TIMER_INT_CYCCMP)))
			return IRQ_NONE;

		writel_relaxed(status & PHYTIUM_TIMER_INT_ALL,
			       base + PHYTIUM_TIMER_INT_STAT);
		if (status & PHYTIUM_TIMER_INT_ONCECMP) {
			writel_relaxed(0, base + PHYTIUM_TIMER_INT_MASK);
			writel_relaxed(PHYTIUM_TIMER_CTRL_MODE_ONCE,
				       base + PHYTIUM_TIMER_CTRL);
		}
		/* Flush posted write before GIC EOI on level-triggered IRQ */
		(void)readl_relaxed(base + PHYTIUM_TIMER_INT_STAT);
	}

	if (tmr->to.clkevt.event_handler)
		tmr->to.clkevt.event_handler(&tmr->to.clkevt);

	return IRQ_HANDLED;
}

static int __init phytium_timer_register_cs(struct phytium_timer *tmr,
					    const char *name)
{
	void __iomem *base = timer_of_base(&tmr->to);
	int ret;

	/* Keep 64-bit counter running while registered so the clocksource watchdog can read it */
	writel_relaxed(0, base + PHYTIUM_TIMER_START_VAL);
	writel_relaxed(PHYTIUM_TIMER_CTRL_64BIT | PHYTIUM_TIMER_CTRL_FORCE_LOAD |
		       PHYTIUM_TIMER_CTRL_CNT_CLR,
		       base + PHYTIUM_TIMER_CTRL);
	writel_relaxed(PHYTIUM_TIMER_CTRL_64BIT | PHYTIUM_TIMER_CTRL_ENABLE,
		       base + PHYTIUM_TIMER_CTRL);

	tmr->cs.name = name;
	tmr->cs.rating = PHYTIUM_TIMER_RATING;
	tmr->cs.read = phytium_timer_cs_read;
	tmr->cs.mask = CLOCKSOURCE_MASK(64);
	tmr->cs.flags = CLOCK_SOURCE_IS_CONTINUOUS;
	tmr->cs.suspend = phytium_timer_cs_suspend;
	tmr->cs.resume = phytium_timer_cs_resume;

	ret = clocksource_register_hz(&tmr->cs, (u32)timer_of_rate(&tmr->to));
	if (ret) {
		phytium_timer_stop(tmr);
		return ret;
	}

	return 0;
}

static int __init phytium_timer_register_ce(struct phytium_timer *tmr,
					    const char *name, unsigned int irq)
{
	struct clock_event_device *ced = &tmr->to.clkevt;
	unsigned long period = timer_of_period(&tmr->to);
	int ret;

	tmr->period_ticks = period < PHYTIUM_TIMER_MIN_DELTA ?
			    PHYTIUM_TIMER_MIN_DELTA : (u32)period;

	ced->name = name;
	ced->features = CLOCK_EVT_FEAT_ONESHOT | CLOCK_EVT_FEAT_PERIODIC |
			CLOCK_EVT_FEAT_DYNIRQ;
	ced->rating = PHYTIUM_TIMER_RATING;
	ced->cpumask = cpu_possible_mask;
	ced->irq = (int)irq;
	ced->set_state_shutdown = phytium_timer_shutdown;
	ced->set_state_oneshot = phytium_timer_shutdown;
	ced->set_state_oneshot_stopped = phytium_timer_shutdown;
	ced->set_state_periodic = phytium_timer_set_periodic;
	ced->set_next_event = phytium_timer_set_next_event;

	ret = request_irq(irq, phytium_timer_isr, IRQF_TIMER, name, tmr);
	if (ret) {
		pr_err("%s: failed to request IRQ %u: %d\n", name, irq, ret);
		return ret;
	}

	clockevents_config_and_register(ced, (u32)timer_of_rate(&tmr->to),
					PHYTIUM_TIMER_MIN_DELTA, U32_MAX);
	return 0;
}

static int __init phytium_timer_of_init(struct device_node *np)
{
	const char *name = np->full_name;
	struct phytium_timer *tmr;
	int ret;

	if (phytium_ce_registered && phytium_cs_registered)
		return 0;

	tmr = kzalloc_obj(*tmr);
	if (!tmr)
		return -ENOMEM;

	raw_spin_lock_init(&tmr->lock);

	tmr->to.flags = TIMER_OF_BASE | TIMER_OF_CLOCK;
	ret = timer_of_init(np, &tmr->to);
	if (ret)
		goto err_free_tmr;

	if (timer_of_rate(&tmr->to) > U32_MAX) {
		pr_err("%s: invalid clock rate %lu\n", name,
		       timer_of_rate(&tmr->to));
		ret = -EINVAL;
		goto err_timer_of;
	}

	ret = phytium_timer_reset(timer_of_base(&tmr->to));
	if (ret) {
		pr_err("%s: timer reset timed out: %d\n", name, ret);
		goto err_timer_of;
	}

	/*
	 * Each enabled channel serves one role (clockevent first, clocksource
	 * second); providing both roles requires two enabled timer channels.
	 */
	if (!phytium_ce_registered) {
		unsigned int irq = irq_of_parse_and_map(np, 0);

		if (!irq) {
			pr_err("%s: failed to map interrupt\n", name);
			ret = -EINVAL;
			goto err_timer_of;
		}
		ret = phytium_timer_register_ce(tmr, name, irq);
		if (ret) {
			irq_dispose_mapping(irq);
			goto err_timer_of;
		}
		phytium_ce_registered = true;
		return 0;
	}

	ret = phytium_timer_register_cs(tmr, name);
	if (ret)
		goto err_timer_of;
	phytium_cs_registered = true;
	return 0;

err_timer_of:
	timer_of_cleanup(&tmr->to);
err_free_tmr:
	kfree(tmr);
	return ret;
}

TIMER_OF_DECLARE(phytium_pe2204, "phytium,pe2204-timer", phytium_timer_of_init);
