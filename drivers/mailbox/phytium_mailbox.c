// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phytium SoC mailbox driver
 *
 * Copyright (c) 2020-2024 Phytium Technology Co., Ltd.
 *
 * Derived from drivers/mailbox/arm_mhu.c
 *   Copyright (C) 2013-2015 Fujitsu Semiconductor Ltd.
 *   Copyright (C) 2015 Linaro Ltd.
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

/*
 * PE2204 mailbox register banks:
 *   0x000 (SE_OS_*): SE-to-AP receive interrupt bank
 *   0x100 (AP_OS_*): AP-to-SE transmit doorbell bank
 */
#define MBOX_INTR_STAT		0x00
#define MBOX_INTR_SET		0x08
#define MBOX_INTR_CLR		0x10
#define MBOX_TX_OFFSET		0x100

#define MBOX_TX_DOORBELL	BIT(0)
#define MBOX_TX_DONE_ACK	BIT(31)

struct phytium_mbox {
	void __iomem *base;
	int irq;
	struct mbox_chan chan;
	struct mbox_controller mbox;
};

static irqreturn_t phytium_mbox_rx_irq(int irq, void *ch)
{
	struct mbox_chan *chan = ch;
	struct phytium_mbox *mbox = container_of(chan, struct phytium_mbox, chan);
	u32 val;

	val = readl(mbox->base + MBOX_INTR_STAT);
	if (!val)
		return IRQ_NONE;

	mbox_chan_received_data(chan, &val);
	writel(val, mbox->base + MBOX_INTR_CLR);
	/* Flush level-triggered RX clear before GIC EOI */
	readl(mbox->base + MBOX_INTR_STAT);

	return IRQ_HANDLED;
}

static int phytium_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct phytium_mbox *mbox = container_of(chan, struct phytium_mbox, chan);
	void __iomem *tx_reg = mbox->base + MBOX_TX_OFFSET;

	/*
	 * Payload lives in SCMI shared memory; ring the 1-bit doorbell after
	 * clearing the latched TX completion flag from the previous transfer.
	 */
	writel_relaxed(MBOX_TX_DONE_ACK, tx_reg + MBOX_INTR_CLR);
	writel(MBOX_TX_DOORBELL, tx_reg + MBOX_INTR_SET);

	return 0;
}

static int phytium_mbox_startup(struct mbox_chan *chan)
{
	struct phytium_mbox *mbox = container_of(chan, struct phytium_mbox, chan);
	void __iomem *tx_reg = mbox->base + MBOX_TX_OFFSET;
	u32 val;
	int ret;

	val = readl(tx_reg + MBOX_INTR_STAT);
	writel(val, tx_reg + MBOX_INTR_CLR);
	val = readl(mbox->base + MBOX_INTR_STAT);
	writel(val, mbox->base + MBOX_INTR_CLR);
	/* Flush level-triggered RX clear before unmasking the GIC line */
	readl(mbox->base + MBOX_INTR_STAT);

	ret = request_irq(mbox->irq, phytium_mbox_rx_irq, 0,
			  dev_name(chan->mbox->dev), chan);
	if (ret)
		dev_err(chan->mbox->dev, "Unable to acquire IRQ %d: %d\n",
			mbox->irq, ret);

	return ret;
}

static void phytium_mbox_shutdown(struct mbox_chan *chan)
{
	struct phytium_mbox *mbox = container_of(chan, struct phytium_mbox, chan);

	free_irq(mbox->irq, chan);
}

static bool phytium_mbox_last_tx_done(struct mbox_chan *chan)
{
	struct phytium_mbox *mbox = container_of(chan, struct phytium_mbox, chan);

	/* RV32 SCP latches BIT(31) on completion until AP clears it */
	return readl(mbox->base + MBOX_TX_OFFSET + MBOX_INTR_STAT) ==
	       MBOX_TX_DONE_ACK;
}

static const struct mbox_chan_ops phytium_mbox_ops = {
	.send_data	= phytium_mbox_send_data,
	.startup	= phytium_mbox_startup,
	.shutdown	= phytium_mbox_shutdown,
	.last_tx_done	= phytium_mbox_last_tx_done,
};

static const struct of_device_id phytium_mbox_of_match[] = {
	{ .compatible = "phytium,pe2204-mbox" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_mbox_of_match);

static int phytium_mbox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_mbox *mbox;

	mbox = devm_kzalloc_obj(dev, *mbox);
	if (!mbox)
		return -ENOMEM;

	mbox->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mbox->base))
		return PTR_ERR(mbox->base);

	mbox->irq = platform_get_irq(pdev, 0);
	if (mbox->irq < 0)
		return mbox->irq;

	mbox->mbox.dev = dev;
	mbox->mbox.chans = &mbox->chan;
	mbox->mbox.num_chans = 1;
	mbox->mbox.ops = &phytium_mbox_ops;
	mbox->mbox.txdone_poll = true;
	mbox->mbox.txpoll_period = 1;

	return devm_mbox_controller_register(dev, &mbox->mbox);
}

static struct platform_driver phytium_mbox_driver = {
	.probe	= phytium_mbox_probe,
	.driver	= {
		.name		= "phytium-mbox",
		.of_match_table	= phytium_mbox_of_match,
	},
};
module_platform_driver(phytium_mbox_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Phytium SoC Mailbox Driver");
MODULE_AUTHOR("Chen Baozi <chenbaozi@phytium.com.cn>");
