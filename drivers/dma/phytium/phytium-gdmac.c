// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phytium PE2204 General DMA (GDMA) controller driver
 *
 * Copyright (c) 2023-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/dmapool.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/log2.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wordpart.h>

#include "../virt-dma.h"

#define GDMA_MAX_CHANNELS	16
#define GDMA_MAX_LEN		SZ_1G
#define GDMA_MAX_BDL_ENTRIES	64
#define GDMA_BDL_ALIGN		128
#define GDMA_MAX_BURST_LENGTH	8
#define GDMA_MAX_OUTSTANDING	16
#define GDMA_ABORT_POLL_US	1
#define GDMA_ABORT_TIMEOUT_US	1000

#define GDMA_CHAN_BASE_OFFSET	0x20
#define GDMA_CHAN_STRIDE	0x60

/* Global controller registers */
#define GDMA_CTL		0x00
#define  GDMA_CTL_EN		BIT(0)
#define  GDMA_CTL_SRST		BIT(1)
#define  GDMA_CTL_OUTSTANDING	GENMASK(11, 8)
#define GDMA_STATE		0x04
#define  GDMA_STATE_CH(id)	BIT(id)
#define GDMA_INTR_CTL		0x08
#define  GDMA_INTR_GLOBAL_EN	BIT(31)
#define  GDMA_INTR_CH_EN(id)	BIT(id)
/* Low-power clock gating: 1 disables channel clock, 0 enables it */
#define GDMA_LP_CTL		0x0c
#define  GDMA_LP_CLK_DISABLE(id) BIT(id)

/* Per-channel registers (relative to channel base) */
#define GDMA_CX_CTRL		0x00
#define  GDMA_CX_CTRL_EN	BIT(0)
/* PE2204 manual 5.11.4.6 places cx_srst at BIT(4) */
#define  GDMA_CX_CTRL_SRST	BIT(4)
#define GDMA_CX_MODE		0x04
#define  GDMA_CX_MODE_BDL	BIT(0)
#define GDMA_CX_INTR_CTL	0x08
#define  GDMA_CX_INTR_TRANS_END	BIT(3)
#define GDMA_CX_STATE		0x0c
#define  GDMA_CX_STATE_FIFO_FULL BIT(1)
#define  GDMA_CX_STATE_TRANS_END BIT(3)
#define  GDMA_CX_STATE_BUSY	BIT(4)
#define GDMA_CX_LVI		0x10
#define GDMA_CX_TS		0x14
#define GDMA_CX_UPSADDR		0x18
#define GDMA_CX_LWSADDR		0x1c
#define GDMA_CX_UPDADDR		0x20
#define GDMA_CX_LWDADDR		0x24
#define GDMA_CX_XFER_CFG	0x28
#define  GDMA_XFER_BURST_INCR	BIT(0)
#define  GDMA_XFER_SIZE_MASK	GENMASK(6, 4)
#define  GDMA_XFER_LEN_MASK	GENMASK(15, 8)
#define  GDMA_XFER_SRC_MASK	GENMASK(31, 16)
#define  GDMA_XFER_DST_MASK	GENMASK(15, 0)

struct phytium_gdma_bdl {
	__le32 src_addr_l;
	__le32 src_addr_h;
	__le32 dst_addr_l;
	__le32 dst_addr_h;
	__le32 src_xfer_cfg;
	__le32 dst_xfer_cfg;
	__le32 length;
	__le32 intr_ctl;
};

struct phytium_gdma_desc {
	struct phytium_gdma_chan *chan;
	struct virt_dma_desc vdesc;
	struct phytium_gdma_bdl *bdl_list;
	dma_addr_t paddr;
	size_t len;
	u32 bdl_size;
	bool bdl_mode;
	u32 burst_width;
	u32 burst_length;
	dma_addr_t dst;
	dma_addr_t src;
};

struct phytium_gdma_chan {
	struct virt_dma_chan vchan;
	struct phytium_gdma_desc *desc;
	bool clk_enabled;
	void __iomem *base;
	u32 id;
};

struct phytium_gdma_device {
	struct dma_device dma_dev;
	struct device *dev;
	void __iomem *base;
	struct dma_pool *bdl_pool;
	spinlock_t lock; /* protects global controller registers */
	u32 dma_channels;
	u32 max_outstanding;
	int irq;
	struct phytium_gdma_chan *chan;
};

static inline struct phytium_gdma_device *to_gdma_device(struct dma_chan *chan)
{
	return container_of(chan->device, struct phytium_gdma_device, dma_dev);
}

static inline struct phytium_gdma_chan *to_gdma_chan(struct dma_chan *chan)
{
	return container_of(chan, struct phytium_gdma_chan, vchan.chan);
}

static inline struct phytium_gdma_desc *to_gdma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct phytium_gdma_desc, vdesc);
}

static inline struct phytium_gdma_device *
chan_to_gdma(struct phytium_gdma_chan *chan)
{
	return to_gdma_device(&chan->vchan.chan);
}

static void phytium_gdma_rmw(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static void phytium_chan_irq_enable(struct phytium_gdma_chan *chan, u32 mask)
{
	struct phytium_gdma_device *gdma = chan_to_gdma(chan);

	writel(mask, chan->base + GDMA_CX_INTR_CTL);
	guard(spinlock_irqsave)(&gdma->lock);
	phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL, 0,
			 GDMA_INTR_CH_EN(chan->id));
}

static void phytium_chan_irq_disable(struct phytium_gdma_chan *chan)
{
	struct phytium_gdma_device *gdma = chan_to_gdma(chan);

	writel(0, chan->base + GDMA_CX_INTR_CTL);
	guard(spinlock_irqsave)(&gdma->lock);
	phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL,
			 GDMA_INTR_CH_EN(chan->id), 0);
}

static void phytium_chan_clk_set(struct phytium_gdma_chan *chan, bool enable)
{
	struct phytium_gdma_device *gdma = chan_to_gdma(chan);
	u32 bit = GDMA_LP_CLK_DISABLE(chan->id);

	guard(spinlock_irqsave)(&gdma->lock);
	phytium_gdma_rmw(gdma->base + GDMA_LP_CTL,
			 enable ? bit : 0, enable ? 0 : bit);
	WRITE_ONCE(chan->clk_enabled, enable);
}

static void phytium_chan_reset(struct phytium_gdma_chan *chan)
{
	phytium_gdma_rmw(chan->base + GDMA_CX_CTRL, 0, GDMA_CX_CTRL_SRST);
	readl(chan->base + GDMA_CX_CTRL);
	udelay(5);
	phytium_gdma_rmw(chan->base + GDMA_CX_CTRL, GDMA_CX_CTRL_SRST, 0);
}

static void phytium_chan_abort(struct phytium_gdma_chan *chan)
{
	u32 state;

	/* Manual 5.11.2.3: disable channel and wait for busy=0 before reset */
	phytium_gdma_rmw(chan->base + GDMA_CX_CTRL, GDMA_CX_CTRL_EN, 0);
	if (readl_poll_timeout_atomic(chan->base + GDMA_CX_STATE, state,
				      !(state & GDMA_CX_STATE_BUSY),
				      GDMA_ABORT_POLL_US,
				      GDMA_ABORT_TIMEOUT_US))
		dev_warn_ratelimited(chan_to_gdma(chan)->dev,
				     "gdma channel %u abort timed out (state=0x%x)\n",
				     chan->id, state);

	phytium_chan_irq_disable(chan);
	phytium_chan_reset(chan);
	writel(readl(chan->base + GDMA_CX_STATE), chan->base + GDMA_CX_STATE);
}

static u32 phytium_gdma_xfer_cfg(u32 burst_width, u32 burst_length)
{
	return GDMA_XFER_BURST_INCR |
	       FIELD_PREP(GDMA_XFER_SIZE_MASK, ilog2(burst_width)) |
	       FIELD_PREP(GDMA_XFER_LEN_MASK, burst_length - 1);
}

static void phytium_gdma_vdesc_free(struct virt_dma_desc *vd)
{
	struct phytium_gdma_desc *desc = to_gdma_desc(vd);

	if (desc->bdl_mode && desc->bdl_list)
		dma_pool_free(chan_to_gdma(desc->chan)->bdl_pool,
			      desc->bdl_list, desc->paddr);
	kfree(desc);
}

static void phytium_chan_start_desc(struct phytium_gdma_chan *chan)
{
	struct virt_dma_desc *vd = vchan_next_desc(&chan->vchan);
	struct phytium_gdma_desc *desc;

	if (!vd) {
		chan->desc = NULL;
		phytium_chan_clk_set(chan, false);
		return;
	}

	list_del(&vd->node);
	desc = to_gdma_desc(vd);
	chan->desc = desc;

	phytium_chan_clk_set(chan, true);

	if (desc->bdl_mode) {
		phytium_gdma_rmw(chan->base + GDMA_CX_MODE, 0,
				 GDMA_CX_MODE_BDL);
		writel_relaxed(upper_32_bits(desc->paddr),
			       chan->base + GDMA_CX_UPSADDR);
		writel_relaxed(lower_32_bits(desc->paddr),
			       chan->base + GDMA_CX_LWSADDR);
		writel_relaxed(0, chan->base + GDMA_CX_UPDADDR);
		writel_relaxed(0, chan->base + GDMA_CX_LWDADDR);
		writel_relaxed(0, chan->base + GDMA_CX_TS);
		writel_relaxed(desc->bdl_size - 1, chan->base + GDMA_CX_LVI);
		writel_relaxed(0, chan->base + GDMA_CX_XFER_CFG);
	} else {
		u32 xfer = phytium_gdma_xfer_cfg(desc->burst_width,
						 desc->burst_length);

		phytium_gdma_rmw(chan->base + GDMA_CX_MODE,
				 GDMA_CX_MODE_BDL, 0);
		writel_relaxed(FIELD_PREP(GDMA_XFER_SRC_MASK, xfer) |
			       FIELD_PREP(GDMA_XFER_DST_MASK, xfer),
			       chan->base + GDMA_CX_XFER_CFG);
		writel_relaxed(upper_32_bits(desc->src),
			       chan->base + GDMA_CX_UPSADDR);
		writel_relaxed(lower_32_bits(desc->src),
			       chan->base + GDMA_CX_LWSADDR);
		writel_relaxed(upper_32_bits(desc->dst),
			       chan->base + GDMA_CX_UPDADDR);
		writel_relaxed(lower_32_bits(desc->dst),
			       chan->base + GDMA_CX_LWDADDR);
		writel_relaxed(desc->len, chan->base + GDMA_CX_TS);
	}

	phytium_chan_irq_enable(chan, GDMA_CX_INTR_TRANS_END);
	/* Non-relaxed write orders descriptor setup before channel kickoff */
	phytium_gdma_rmw(chan->base + GDMA_CX_CTRL, 0, GDMA_CX_CTRL_EN);
}

static void phytium_gdma_hw_init(struct phytium_gdma_device *gdma)
{
	u32 i;

	scoped_guard(spinlock_irqsave, &gdma->lock) {
		phytium_gdma_rmw(gdma->base + GDMA_CTL, GDMA_CTL_EN, 0);
		phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL,
				 GDMA_INTR_GLOBAL_EN, 0);
		phytium_gdma_rmw(gdma->base + GDMA_CTL, 0, GDMA_CTL_SRST);
		readl(gdma->base + GDMA_CTL);
		udelay(5);
		writel(FIELD_PREP(GDMA_CTL_OUTSTANDING,
				  gdma->max_outstanding - 1) | GDMA_CTL_EN,
		       gdma->base + GDMA_CTL);
		phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL, 0,
				 GDMA_INTR_GLOBAL_EN);
	}

	for (i = 0; i < gdma->dma_channels; i++) {
		struct phytium_gdma_chan *chan = &gdma->chan[i];

		phytium_chan_clk_set(chan, true);
		phytium_chan_irq_disable(chan);
		phytium_gdma_rmw(chan->base + GDMA_CX_CTRL, GDMA_CX_CTRL_EN, 0);
		writel(readl(chan->base + GDMA_CX_STATE),
		       chan->base + GDMA_CX_STATE);
		phytium_chan_clk_set(chan, false);
	}
}

static int phytium_gdma_terminate_all(struct dma_chan *chan)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);
	LIST_HEAD(head);

	scoped_guard(spinlock_irqsave, &gdma_chan->vchan.lock) {
		if (gdma_chan->desc) {
			vchan_terminate_vdesc(&gdma_chan->desc->vdesc);
			gdma_chan->desc = NULL;
			phytium_chan_abort(gdma_chan);
			phytium_chan_clk_set(gdma_chan, false);
		}
		vchan_get_all_descriptors(&gdma_chan->vchan, &head);
	}

	vchan_dma_desc_free_list(&gdma_chan->vchan, &head);
	return 0;
}

static void phytium_gdma_synchronize(struct dma_chan *chan)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);
	struct phytium_gdma_device *gdma = to_gdma_device(chan);

	synchronize_irq(gdma->irq);
	vchan_synchronize(&gdma_chan->vchan);
}

static int phytium_gdma_alloc_chan_resources(struct dma_chan *chan)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);

	phytium_chan_clk_set(gdma_chan, true);
	phytium_chan_abort(gdma_chan);
	phytium_chan_clk_set(gdma_chan, false);

	return 0;
}

static void phytium_gdma_free_chan_resources(struct dma_chan *chan)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);

	phytium_gdma_terminate_all(chan);
	phytium_gdma_synchronize(chan);
	vchan_free_chan_resources(&gdma_chan->vchan);
}

static enum dma_status phytium_gdma_tx_status(struct dma_chan *chan,
					      dma_cookie_t cookie,
					      struct dma_tx_state *txstate)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);
	struct virt_dma_desc *vd;
	size_t residue = 0;
	enum dma_status ret;

	scoped_guard(spinlock_irqsave, &gdma_chan->vchan.lock) {
		ret = dma_cookie_status(chan, cookie, txstate);
		if (ret == DMA_COMPLETE || !txstate)
			return ret;

		if (gdma_chan->desc &&
		    gdma_chan->desc->vdesc.tx.cookie == cookie) {
			residue = gdma_chan->desc->len;
		} else {
			vd = vchan_find_desc(&gdma_chan->vchan, cookie);
			if (vd)
				residue = to_gdma_desc(vd)->len;
		}
	}

	dma_set_residue(txstate, min_t(size_t, residue, U32_MAX));
	return ret;
}

static u32 phytium_gdma_burst_width(dma_addr_t src, dma_addr_t dst, u32 len)
{
	return BIT(min_t(unsigned int, __ffs(len | src | dst), 4));
}

static int phytium_gdma_prep_bdl(struct phytium_gdma_desc *desc,
				 dma_addr_t dst, dma_addr_t src)
{
	struct phytium_gdma_chan *chan = desc->chan;
	size_t remain = desc->len;
	u32 i;

	desc->bdl_list = dma_pool_zalloc(chan_to_gdma(chan)->bdl_pool,
					 GFP_NOWAIT, &desc->paddr);
	if (!desc->bdl_list)
		return -ENOMEM;

	for (i = 0; i < desc->bdl_size; i++) {
		struct phytium_gdma_bdl *bdl = &desc->bdl_list[i];
		u32 chunk = min_t(size_t, remain, GDMA_MAX_LEN);
		u32 width = phytium_gdma_burst_width(src, dst, chunk);
		u32 blen = min_t(u32, GDMA_MAX_BURST_LENGTH, chunk / width);
		__le32 xfer = cpu_to_le32(phytium_gdma_xfer_cfg(width, blen));

		bdl->src_addr_l = cpu_to_le32(lower_32_bits(src));
		bdl->src_addr_h = cpu_to_le32(upper_32_bits(src));
		bdl->dst_addr_l = cpu_to_le32(lower_32_bits(dst));
		bdl->dst_addr_h = cpu_to_le32(upper_32_bits(dst));
		bdl->src_xfer_cfg = xfer;
		bdl->dst_xfer_cfg = xfer;
		bdl->length = cpu_to_le32(chunk);
		bdl->intr_ctl = 0;

		remain -= chunk;
		src += chunk;
		dst += chunk;
	}

	return 0;
}

static struct dma_async_tx_descriptor *
phytium_gdma_prep_dma_memcpy(struct dma_chan *chan, dma_addr_t dst,
			     dma_addr_t src, size_t len, unsigned long flags)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);
	struct phytium_gdma_desc *desc;
	u32 frames;
	int ret = 0;

	if (!len)
		return NULL;

	frames = DIV_ROUND_UP_ULL(len, GDMA_MAX_LEN);
	if (frames > GDMA_MAX_BDL_ENTRIES)
		return NULL;

	desc = kzalloc_obj(*desc, GFP_NOWAIT);
	if (!desc)
		return NULL;

	desc->len = len;
	desc->chan = gdma_chan;

	if (frames > 1) {
		desc->bdl_mode = true;
		desc->bdl_size = frames;
		ret = phytium_gdma_prep_bdl(desc, dst, src);
	} else {
		desc->burst_width = phytium_gdma_burst_width(src, dst, len);
		desc->burst_length = clamp_t(u32, len / desc->burst_width,
					     1, GDMA_MAX_BURST_LENGTH);
		desc->src = src;
		desc->dst = dst;
	}

	if (ret) {
		kfree(desc);
		return NULL;
	}

	return vchan_tx_prep(&gdma_chan->vchan, &desc->vdesc, flags);
}

static void phytium_gdma_issue_pending(struct dma_chan *chan)
{
	struct phytium_gdma_chan *gdma_chan = to_gdma_chan(chan);

	guard(spinlock_irqsave)(&gdma_chan->vchan.lock);
	if (vchan_issue_pending(&gdma_chan->vchan) && !gdma_chan->desc)
		phytium_chan_start_desc(gdma_chan);
}

static irqreturn_t phytium_gdma_interrupt(int irq, void *dev_id)
{
	struct phytium_gdma_device *gdma = dev_id;
	u32 state, i;

	state = readl(gdma->base + GDMA_STATE);
	if (!state)
		return IRQ_NONE;

	for (i = 0; i < gdma->dma_channels; i++) {
		struct phytium_gdma_chan *chan = &gdma->chan[i];
		u32 ch_state;

		if (!(state & GDMA_STATE_CH(i)))
			continue;

		guard(spinlock)(&chan->vchan.lock);
		if (!READ_ONCE(chan->clk_enabled)) {
			/* Mask level-triggered IRQ on a clock-gated channel */
			scoped_guard(spinlock, &gdma->lock)
				phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL,
						 GDMA_INTR_CH_EN(i), 0);
			dev_warn_ratelimited(gdma->dev,
					     "spurious irq on gated gdma channel %u\n",
					     i);
			continue;
		}

		ch_state = readl(chan->base + GDMA_CX_STATE);
		writel(ch_state, chan->base + GDMA_CX_STATE);

		if ((ch_state & GDMA_CX_STATE_TRANS_END) && chan->desc) {
			vchan_cookie_complete(&chan->desc->vdesc);
			phytium_chan_start_desc(chan);
		}
		if (ch_state & GDMA_CX_STATE_FIFO_FULL)
			dev_err_ratelimited(gdma->dev,
					    "gdma channel %u fifo full\n",
					    chan->id);
	}

	return IRQ_HANDLED;
}

static int phytium_gdma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_gdma_device *gdma;
	struct dma_device *dma_dev;
	u32 nr_channels = GDMA_MAX_CHANNELS;
	u32 max_outstanding = GDMA_MAX_OUTSTANDING;
	u32 i;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;

	gdma = devm_kzalloc_obj(dev, *gdma);
	if (!gdma)
		return -ENOMEM;

	dma_dev = &gdma->dma_dev;
	gdma->dev = dev;
	spin_lock_init(&gdma->lock);

	gdma->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gdma->base))
		return PTR_ERR(gdma->base);

	device_property_read_u32(dev, "dma-channels", &nr_channels);
	if (!nr_channels || nr_channels > GDMA_MAX_CHANNELS)
		return dev_err_probe(dev, -EINVAL, "invalid dma-channels\n");
	gdma->dma_channels = nr_channels;

	device_property_read_u32(dev, "phytium,max-outstanding",
				 &max_outstanding);
	gdma->max_outstanding = clamp_t(u32, max_outstanding, 1,
					GDMA_MAX_OUTSTANDING);

	gdma->irq = platform_get_irq(pdev, 0);
	if (gdma->irq < 0)
		return gdma->irq;

	/* Manual 5.11.2.2 requires 128-byte aligned BDL base addresses */
	gdma->bdl_pool = dmam_pool_create("phytium-gdma-bdl", dev,
					  GDMA_MAX_BDL_ENTRIES *
					  sizeof(struct phytium_gdma_bdl),
					  GDMA_BDL_ALIGN, 0);
	if (!gdma->bdl_pool)
		return -ENOMEM;

	dma_cap_set(DMA_MEMCPY, dma_dev->cap_mask);
	/* virt-dma frees descriptors on completion without DMA_CTRL_ACK/async_tx */
	dma_cap_set(DMA_PRIVATE, dma_dev->cap_mask);
	dma_dev->dev = dev;
	dma_dev->device_alloc_chan_resources = phytium_gdma_alloc_chan_resources;
	dma_dev->device_free_chan_resources = phytium_gdma_free_chan_resources;
	dma_dev->device_tx_status = phytium_gdma_tx_status;
	dma_dev->device_prep_dma_memcpy = phytium_gdma_prep_dma_memcpy;
	dma_dev->device_issue_pending = phytium_gdma_issue_pending;
	dma_dev->device_terminate_all = phytium_gdma_terminate_all;
	dma_dev->device_synchronize = phytium_gdma_synchronize;

	INIT_LIST_HEAD(&dma_dev->channels);
	gdma->chan = devm_kzalloc_objs(dev, *gdma->chan, gdma->dma_channels);
	if (!gdma->chan)
		return -ENOMEM;

	for (i = 0; i < gdma->dma_channels; i++) {
		gdma->chan[i].id = i;
		gdma->chan[i].base = gdma->base + GDMA_CHAN_BASE_OFFSET +
				     i * GDMA_CHAN_STRIDE;
		gdma->chan[i].vchan.desc_free = phytium_gdma_vdesc_free;
		vchan_init(&gdma->chan[i].vchan, dma_dev);
	}

	platform_set_drvdata(pdev, gdma);
	phytium_gdma_hw_init(gdma);

	ret = request_irq(gdma->irq, phytium_gdma_interrupt, IRQF_SHARED,
			  dev_name(dev), gdma);
	if (ret) {
		ret = dev_err_probe(dev, ret, "could not request irq %d\n",
				    gdma->irq);
		goto err_disable_hw;
	}

	ret = dma_async_device_register(dma_dev);
	if (ret)
		goto err_free_irq;

	return 0;

err_free_irq:
	phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL, GDMA_INTR_GLOBAL_EN, 0);
	free_irq(gdma->irq, gdma);
	for (i = 0; i < gdma->dma_channels; i++)
		vchan_synchronize(&gdma->chan[i].vchan);
err_disable_hw:
	phytium_gdma_rmw(gdma->base + GDMA_CTL, GDMA_CTL_EN, 0);
	return ret;
}

static void phytium_gdma_remove(struct platform_device *pdev)
{
	struct phytium_gdma_device *gdma = platform_get_drvdata(pdev);
	u32 i;

	dma_async_device_unregister(&gdma->dma_dev);

	scoped_guard(spinlock_irqsave, &gdma->lock)
		phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL,
				 GDMA_INTR_GLOBAL_EN, 0);

	free_irq(gdma->irq, gdma);

	for (i = 0; i < gdma->dma_channels; i++) {
		struct phytium_gdma_chan *chan = &gdma->chan[i];
		LIST_HEAD(head);

		scoped_guard(spinlock_irqsave, &chan->vchan.lock) {
			phytium_chan_clk_set(chan, true);
			phytium_chan_abort(chan);
			phytium_chan_clk_set(chan, false);
			if (chan->desc) {
				vchan_terminate_vdesc(&chan->desc->vdesc);
				chan->desc = NULL;
			}
			vchan_get_all_descriptors(&chan->vchan, &head);
		}
		vchan_dma_desc_free_list(&chan->vchan, &head);
		vchan_synchronize(&chan->vchan);
	}

	phytium_gdma_rmw(gdma->base + GDMA_CTL, GDMA_CTL_EN, 0);
}

static int phytium_gdma_suspend_late(struct device *dev)
{
	struct phytium_gdma_device *gdma = dev_get_drvdata(dev);
	u32 i;

	scoped_guard(spinlock_irqsave, &gdma->lock) {
		for (i = 0; i < gdma->dma_channels; i++) {
			if (gdma->chan[i].clk_enabled)
				return -EBUSY;
		}

		phytium_gdma_rmw(gdma->base + GDMA_INTR_CTL,
				 GDMA_INTR_GLOBAL_EN, 0);
		phytium_gdma_rmw(gdma->base + GDMA_CTL, GDMA_CTL_EN, 0);
	}

	synchronize_irq(gdma->irq);
	return 0;
}

static int phytium_gdma_resume_early(struct device *dev)
{
	struct phytium_gdma_device *gdma = dev_get_drvdata(dev);

	phytium_gdma_hw_init(gdma);
	return 0;
}

static const struct dev_pm_ops phytium_gdma_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(phytium_gdma_suspend_late,
				 phytium_gdma_resume_early)
};

static const struct of_device_id phytium_gdma_of_match[] = {
	{ .compatible = "phytium,pe2204-gdma" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_gdma_of_match);

static struct platform_driver phytium_gdma_driver = {
	.probe	= phytium_gdma_probe,
	.remove	= phytium_gdma_remove,
	.driver = {
		.name		= "phytium-gdma",
		.of_match_table	= phytium_gdma_of_match,
		.pm		= pm_sleep_ptr(&phytium_gdma_pm_ops),
	},
};
module_platform_driver(phytium_gdma_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Phytium PE2204 GDMA controller driver");
MODULE_AUTHOR("Huang Jie <huangjie1663@phytium.com.cn>");
