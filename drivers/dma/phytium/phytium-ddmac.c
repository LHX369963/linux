// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phytium PE2204 Device DMA (DDMA) controller driver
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
#include <linux/dma-direction.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/err.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wordpart.h>

#include "../virt-dma.h"

#define DDMA_MAX_NR_PCHANNELS	8
#define DDMA_MAX_NR_VCHANNELS	32
/*
 * PE2204 DDMA transfers 4 bytes per peripheral handshake; 1/2-byte slave
 * widths expand into a 4*PAGE_SIZE coherent bounce buffer (1 u32 per beat).
 * Manual 5.12.4.13 also hardwires DDR_LWADDR[6:0] to 0 (128-byte aligned).
 */
#define DDMA_BOUNCE_BUF_SIZE	(4 * PAGE_SIZE)
#define DDMA_DDR_ADDR_ALIGN	128
#define DDMA_DISABLE_POLL_US	1
#define DDMA_DISABLE_TIMEOUT_US	1000

#define DDMA_CHAN_BASE_OFFSET	0x40
#define DDMA_CHAN_STRIDE	0x40

/* Global controller registers */
#define DDMA_CTL		0x00
#define  DDMA_CTL_EN		BIT(0)
#define  DDMA_CTL_SRST		BIT(1)
#define DDMA_CHAL_CFG_L		0x04
#define DDMA_STAT		0x08
#define  DDMA_CHALX_DONE(id)	BIT((id) * 4)
#define  DDMA_CHALX_STAT_MASK(id) (GENMASK(3, 0) << ((id) * 4))
/* Interrupt mask register: 1 masks, 0 unmasks */
#define DDMA_MASK_INT		0x0c
#define  DDMA_MASK_INT_GLOBAL	BIT(31)
#define  DDMA_MASK_INT_CHAL(id)	BIT(id)
#define DDMA_CHAL_BIND		0x20
#define DDMA_CHAL_CFG_H		0x28
#define  DDMA_CHAL_SEL_REQ_MASK	GENMASK(6, 0)
#define  DDMA_CHAL_SEL_EN(slot)	BIT((slot) * 8 + 7)
#define  DDMA_CHAL_SEL_MASK(slot) (GENMASK(7, 0) << ((slot) * 8))
#define  DDMA_CHAL_SEL(slot, x)	(FIELD_PREP(DDMA_CHAL_SEL_REQ_MASK, (x)) << ((slot) * 8))

/* Per-channel registers (relative to channel base) */
#define DDMA_CHALX_DDR_UPADDR	0x00
#define DDMA_CHALX_DDR_LWADDR	0x04
#define DDMA_CHALX_DEV_ADDR	0x08
#define DDMA_CHALX_TS		0x0c
#define DDMA_CHALX_CTL		0x18
#define  DDMA_CHAL_EN		BIT(0)
#define  DDMA_CHAL_SRST		BIT(1)
#define  DDMA_CHAL_MODE		BIT(2)
#define   DDMA_TX_REQ		0
#define   DDMA_RX_REQ		1
#define DDMA_CHALX_TIMEOUT_CNT	0x20
#define  DDMA_CHAL_TIMEOUT_EN	BIT(31)
#define  DDMA_CHAL_TIMEOUT_MASK	GENMASK(27, 0)
/* PE2204 manual 5.12.4.20 hardware reset default (~500k cycles) */
#define  DDMA_CHAL_TIMEOUT_VAL	0x7ae14U
/* Undocumented transfer byte counter used by Phytium reference driver */
#define DDMA_CHALX_TRANS_CNT	0x24

struct phytium_ddma_sg_req {
	u32 len;
	dma_addr_t dma_addr;
	struct page *page;
	u32 page_off;
	bool direct_dma;
	u32 dev_addr;
	enum dma_transfer_direction direction;
	enum dma_slave_buswidth width;
};

struct phytium_ddma_desc {
	struct virt_dma_desc vdesc;
	u32 num_sgs;
	struct phytium_ddma_sg_req sg_req[];
};

struct phytium_ddma_vchan;

struct phytium_ddma_pchan {
	void __iomem *base;
	u32 id;
	bool needs_reset;
	struct phytium_ddma_vchan *vchan;
	dma_addr_t paddr;
	void *buf;
};

struct phytium_ddma_vchan {
	struct virt_dma_chan vc;
	struct list_head node;
	struct phytium_ddma_pchan *pchan;
	struct phytium_ddma_desc *desc;
	struct phytium_ddma_sg_req *current_sg;
	struct dma_slave_config dma_config;
	u32 request_line;
	u32 next_sg;
	dma_cookie_t err_cookie;
	size_t err_residue;
	bool is_paused;
};

struct phytium_ddma_device {
	struct dma_device dma_dev;
	struct device *dev;
	int irq;
	void __iomem *base;
	u32 dma_channels;
	u32 dma_requests;
	struct phytium_ddma_pchan *pchans;
	struct phytium_ddma_vchan *vchans;
	struct list_head pending;
	spinlock_t lock; /* protects physical channel assignment and global regs */
};

static inline struct phytium_ddma_device *to_ddma_device(struct dma_chan *chan)
{
	return container_of(chan->device, struct phytium_ddma_device, dma_dev);
}

static inline struct phytium_ddma_vchan *to_ddma_vchan(struct dma_chan *chan)
{
	return container_of(chan, struct phytium_ddma_vchan, vc.chan);
}

static inline struct phytium_ddma_desc *to_ddma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct phytium_ddma_desc, vdesc);
}

static inline struct phytium_ddma_device *
vchan_to_ddma(struct phytium_ddma_vchan *vchan)
{
	return to_ddma_device(&vchan->vc.chan);
}

static void phytium_ddma_rmw(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static void phytium_ddma_irq_set(struct phytium_ddma_device *ddma, bool enable)
{
	phytium_ddma_rmw(ddma->base + DDMA_MASK_INT,
			 enable ? DDMA_MASK_INT_GLOBAL : 0,
			 enable ? 0 : DDMA_MASK_INT_GLOBAL);
}

static void phytium_pchan_irq_set(struct phytium_ddma_device *ddma,
				  struct phytium_ddma_pchan *pchan, bool enable)
{
	u32 bit = DDMA_MASK_INT_CHAL(pchan->id);

	phytium_ddma_rmw(ddma->base + DDMA_MASK_INT,
			 enable ? bit : 0, enable ? 0 : bit);
}

static void phytium_pchan_irq_clear(struct phytium_ddma_device *ddma,
				    struct phytium_ddma_pchan *pchan)
{
	writel(DDMA_CHALX_STAT_MASK(pchan->id), ddma->base + DDMA_STAT);
}

static void phytium_pchan_enable_set(struct phytium_ddma_pchan *pchan,
				     bool enable)
{
	phytium_ddma_rmw(pchan->base + DDMA_CHALX_CTL,
			 enable ? 0 : DDMA_CHAL_EN,
			 enable ? DDMA_CHAL_EN : 0);
}

static void phytium_pchan_reset(struct phytium_ddma_device *ddma,
				struct phytium_ddma_pchan *pchan)
{
	u32 val;

	/* Manual 5.12.2.5: wait for chalx_en == 0 before asserting chalx_srst */
	phytium_pchan_enable_set(pchan, false);
	if (readl_poll_timeout_atomic(pchan->base + DDMA_CHALX_CTL, val,
				      !(val & DDMA_CHAL_EN),
				      DDMA_DISABLE_POLL_US,
				      DDMA_DISABLE_TIMEOUT_US))
		dev_warn_ratelimited(ddma->dev,
				     "ddma channel %u disable timed out (ctl=0x%x)\n",
				     pchan->id, val);

	phytium_ddma_rmw(pchan->base + DDMA_CHALX_CTL, 0, DDMA_CHAL_SRST);
	readl(pchan->base + DDMA_CHALX_CTL);
	udelay(5);
	phytium_ddma_rmw(pchan->base + DDMA_CHALX_CTL, DDMA_CHAL_SRST, 0);
}

static void phytium_ddma_vdesc_free(struct virt_dma_desc *vd)
{
	kfree(to_ddma_desc(vd));
}

static struct phytium_ddma_pchan *
phytium_ddma_claim_pchan_locked(struct phytium_ddma_device *ddma,
				struct phytium_ddma_vchan *vchan)
{
	u32 i;

	for (i = 0; i < ddma->dma_channels; i++) {
		struct phytium_ddma_pchan *pchan = &ddma->pchans[i];
		u32 reg, slot;

		if (pchan->vchan)
			continue;

		pchan->vchan = vchan;
		vchan->pchan = pchan;

		phytium_ddma_rmw(ddma->base + DDMA_CHAL_BIND, 0,
				 BIT(pchan->id));

		reg = pchan->id > 3 ? DDMA_CHAL_CFG_H : DDMA_CHAL_CFG_L;
		slot = pchan->id & 3;
		phytium_ddma_rmw(ddma->base + reg, DDMA_CHAL_SEL_MASK(slot),
				 DDMA_CHAL_SEL(slot, vchan->request_line) |
				 DDMA_CHAL_SEL_EN(slot));

		phytium_pchan_reset(ddma, pchan);
		phytium_pchan_irq_clear(ddma, pchan);
		writel_relaxed(DDMA_CHAL_TIMEOUT_EN |
			       FIELD_PREP(DDMA_CHAL_TIMEOUT_MASK,
					  DDMA_CHAL_TIMEOUT_VAL),
			       pchan->base + DDMA_CHALX_TIMEOUT_CNT);
		pchan->needs_reset = false;

		return pchan;
	}

	return NULL;
}

static void phytium_ddma_release_pchan_locked(struct phytium_ddma_device *ddma,
					      struct phytium_ddma_pchan *pchan)
{
	u32 reg = pchan->id > 3 ? DDMA_CHAL_CFG_H : DDMA_CHAL_CFG_L;
	u32 slot = pchan->id & 3;

	phytium_pchan_irq_set(ddma, pchan, false);
	phytium_pchan_enable_set(pchan, false);
	phytium_ddma_rmw(ddma->base + reg, DDMA_CHAL_SEL_MASK(slot), 0);
	phytium_ddma_rmw(ddma->base + DDMA_CHAL_BIND, BIT(pchan->id), 0);

	if (pchan->vchan)
		pchan->vchan->pchan = NULL;
	pchan->vchan = NULL;
}

static int phytium_chan_pause(struct dma_chan *chan)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);

	guard(spinlock_irqsave)(&vchan->vc.lock);
	if (vchan->pchan && !vchan->is_paused) {
		phytium_pchan_enable_set(vchan->pchan, false);
		vchan->is_paused = true;
	}
	return 0;
}

static int phytium_chan_resume(struct dma_chan *chan)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);

	guard(spinlock_irqsave)(&vchan->vc.lock);
	if (vchan->is_paused) {
		if (vchan->pchan)
			phytium_pchan_enable_set(vchan->pchan, true);
		vchan->is_paused = false;
	}
	return 0;
}

static bool phytium_vchan_start_xfer(struct phytium_ddma_vchan *vchan)
{
	struct phytium_ddma_device *ddma = vchan_to_ddma(vchan);
	struct phytium_ddma_pchan *pchan = vchan->pchan;
	struct phytium_ddma_sg_req *sg_req;
	struct virt_dma_desc *vdesc;
	u32 *buf32;
	u32 ts, cnt, i, req_mode;
	dma_addr_t ddr_addr;

	if (!pchan)
		return false;

	if (!vchan->desc) {
		vdesc = vchan_next_desc(&vchan->vc);
		if (!vdesc)
			return false;
		list_del(&vdesc->node);
		vchan->desc = to_ddma_desc(vdesc);
		if (vchan->err_cookie == vdesc->tx.cookie) {
			vchan->err_cookie = 0;
			vchan->err_residue = 0;
		}
		vchan->next_sg = 0;
		vchan->current_sg = NULL;
	}

	sg_req = &vchan->desc->sg_req[vchan->next_sg];
	if (pchan->needs_reset) {
		phytium_pchan_reset(ddma, pchan);
		writel_relaxed(DDMA_CHAL_TIMEOUT_EN |
			       FIELD_PREP(DDMA_CHAL_TIMEOUT_MASK,
					  DDMA_CHAL_TIMEOUT_VAL),
			       pchan->base + DDMA_CHALX_TIMEOUT_CNT);
		pchan->needs_reset = false;
	}

	vchan->current_sg = sg_req;
	cnt = sg_req->len / sg_req->width;
	ts = cnt * sizeof(u32);
	buf32 = pchan->buf;

	switch (sg_req->direction) {
	case DMA_MEM_TO_DEV:
		if (!sg_req->direct_dma) {
			const u8 *vaddr = kmap_local_page(sg_req->page) +
					  sg_req->page_off;

			if (sg_req->width == DMA_SLAVE_BUSWIDTH_4_BYTES) {
				memcpy(buf32, vaddr, ts);
			} else if (sg_req->width == DMA_SLAVE_BUSWIDTH_2_BYTES) {
				const u16 *src16 = (const u16 *)vaddr;

				for (i = 0; i < cnt; i++)
					buf32[i] = src16[i];
			} else {
				for (i = 0; i < cnt; i++)
					buf32[i] = vaddr[i];
			}
			kunmap_local(vaddr);
		}
		req_mode = DDMA_TX_REQ;
		break;
	case DMA_DEV_TO_MEM:
		req_mode = DDMA_RX_REQ;
		break;
	default:
		return false;
	}

	phytium_ddma_rmw(pchan->base + DDMA_CHALX_CTL, DDMA_CHAL_MODE,
			 FIELD_PREP(DDMA_CHAL_MODE, req_mode));

	ddr_addr = sg_req->direct_dma ? sg_req->dma_addr : pchan->paddr;
	writel_relaxed(lower_32_bits(ddr_addr),
		       pchan->base + DDMA_CHALX_DDR_LWADDR);
	writel_relaxed(upper_32_bits(ddr_addr),
		       pchan->base + DDMA_CHALX_DDR_UPADDR);
	writel_relaxed(sg_req->dev_addr, pchan->base + DDMA_CHALX_DEV_ADDR);
	writel_relaxed(ts, pchan->base + DDMA_CHALX_TS);

	scoped_guard(spinlock, &ddma->lock)
		phytium_pchan_irq_set(ddma, pchan, true);
	/* Non-relaxed write orders descriptor setup before channel kickoff */
	phytium_pchan_enable_set(pchan, true);

	vchan->next_sg++;
	return true;
}

static bool phytium_ddma_has_free_pchan_locked(struct phytium_ddma_device *ddma)
{
	u32 i;

	for (i = 0; i < ddma->dma_channels; i++) {
		if (!ddma->pchans[i].vchan)
			return true;
	}
	return false;
}

static void phytium_ddma_schedule_pending(struct phytium_ddma_device *ddma)
{
	for (;;) {
		struct phytium_ddma_vchan *vchan = NULL;

		scoped_guard(spinlock_irqsave, &ddma->lock) {
			if (!list_empty(&ddma->pending) &&
			    phytium_ddma_has_free_pchan_locked(ddma)) {
				vchan = list_first_entry(&ddma->pending,
							 struct phytium_ddma_vchan,
							 node);
				list_del_init(&vchan->node);
			}
		}

		if (!vchan)
			return;

		scoped_guard(spinlock_irqsave, &vchan->vc.lock) {
			if (vchan->desc || vchan->pchan)
				continue;

			scoped_guard(spinlock, &ddma->lock) {
				if (!phytium_ddma_claim_pchan_locked(ddma, vchan)) {
					if (list_empty(&vchan->node))
						list_add(&vchan->node, &ddma->pending);
					return;
				}
			}

			if (!phytium_vchan_start_xfer(vchan)) {
				scoped_guard(spinlock, &ddma->lock)
					phytium_ddma_release_pchan_locked(ddma,
									  vchan->pchan);
			}
		}
	}
}

static void phytium_vchan_xfer_done(struct phytium_ddma_vchan *vchan)
{
	struct phytium_ddma_device *ddma = vchan_to_ddma(vchan);
	struct phytium_ddma_pchan *pchan = vchan->pchan;
	struct phytium_ddma_sg_req *sg_req = vchan->current_sg;
	const u32 *buf32;
	u32 cnt, i;

	if (!pchan)
		return;

	if (!vchan->desc) {
		phytium_pchan_irq_clear(ddma, pchan);
		return;
	}

	buf32 = pchan->buf;
	if (sg_req && !sg_req->direct_dma &&
	    sg_req->direction == DMA_DEV_TO_MEM) {
		u8 *vaddr = kmap_local_page(sg_req->page) + sg_req->page_off;

		dma_rmb();
		cnt = sg_req->len / sg_req->width;
		if (sg_req->width == DMA_SLAVE_BUSWIDTH_4_BYTES) {
			memcpy(vaddr, buf32, sg_req->len);
		} else if (sg_req->width == DMA_SLAVE_BUSWIDTH_2_BYTES) {
			u16 *dst16 = (u16 *)vaddr;

			for (i = 0; i < cnt; i++)
				dst16[i] = (u16)buf32[i];
		} else {
			for (i = 0; i < cnt; i++)
				vaddr[i] = (u8)buf32[i];
		}
		kunmap_local(vaddr);
		/*
		 * Clean CPU-written bounce data to PoC so the client's
		 * subsequent dma_unmap_sg(..., DMA_FROM_DEVICE) invalidation
		 * reads back the copied bytes on non-coherent DDMA.
		 */
		dma_sync_single_for_device(ddma->dev, sg_req->dma_addr,
					   sg_req->len, DMA_FROM_DEVICE);
	}

	vchan->is_paused = false;
	phytium_pchan_enable_set(pchan, false);
	phytium_pchan_irq_clear(ddma, pchan);

	if (vchan->next_sg == vchan->desc->num_sgs) {
		vchan_cookie_complete(&vchan->desc->vdesc);
		vchan->desc = NULL;
		vchan->current_sg = NULL;
	}

	if (!phytium_vchan_start_xfer(vchan)) {
		scoped_guard(spinlock, &ddma->lock)
			phytium_ddma_release_pchan_locked(ddma, pchan);
	}
}

static void phytium_ddma_hw_init(struct phytium_ddma_device *ddma)
{
	u32 i;

	guard(spinlock_irqsave)(&ddma->lock);
	writel(0, ddma->base + DDMA_CTL);
	phytium_ddma_irq_set(ddma, false);

	writel(DDMA_CTL_SRST, ddma->base + DDMA_CTL);
	readl(ddma->base + DDMA_CTL);
	udelay(5);
	writel(0, ddma->base + DDMA_CTL);

	writel(0, ddma->base + DDMA_CHAL_BIND);
	writel(0, ddma->base + DDMA_CHAL_CFG_L);
	writel(0, ddma->base + DDMA_CHAL_CFG_H);

	for (i = 0; i < ddma->dma_channels; i++) {
		phytium_pchan_irq_set(ddma, &ddma->pchans[i], false);
		phytium_pchan_enable_set(&ddma->pchans[i], false);
	}
	phytium_ddma_irq_set(ddma, true);
	writel(DDMA_CTL_EN, ddma->base + DDMA_CTL);
}

static size_t phytium_ddma_desc_residue(struct phytium_ddma_vchan *vchan)
{
	size_t residue = 0;
	u32 i;

	if (vchan->current_sg && vchan->pchan) {
		u32 trans_cnt = readl_relaxed(vchan->pchan->base +
					      DDMA_CHALX_TRANS_CNT);
		u32 trans_bytes = (trans_cnt >> 2) * vchan->current_sg->width;

		if (trans_bytes < vchan->current_sg->len)
			residue = vchan->current_sg->len - trans_bytes;
	}

	for (i = vchan->next_sg; i < vchan->desc->num_sgs; i++)
		residue += vchan->desc->sg_req[i].len;

	return residue;
}

static enum dma_status phytium_ddma_tx_status(struct dma_chan *chan,
					      dma_cookie_t cookie,
					      struct dma_tx_state *txstate)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);
	struct virt_dma_desc *vd;
	size_t residue = 0;
	enum dma_status ret;

	guard(spinlock_irqsave)(&vchan->vc.lock);
	ret = dma_cookie_status(chan, cookie, txstate);
	if (cookie == vchan->err_cookie && cookie > 0) {
		if (txstate)
			dma_set_residue(txstate, vchan->err_residue);
		return DMA_ERROR;
	}
	if (ret == DMA_COMPLETE)
		return ret;

	if (txstate) {
		vd = vchan_find_desc(&vchan->vc, cookie);
		if (vchan->desc && cookie == vchan->desc->vdesc.tx.cookie) {
			residue = phytium_ddma_desc_residue(vchan);
		} else if (vd) {
			struct phytium_ddma_desc *desc = to_ddma_desc(vd);
			u32 i;

			for (i = 0; i < desc->num_sgs; i++)
				residue += desc->sg_req[i].len;
		}
		dma_set_residue(txstate, residue);
	}

	return (vchan->is_paused && ret == DMA_IN_PROGRESS) ? DMA_PAUSED : ret;
}

static void phytium_ddma_issue_pending(struct dma_chan *chan)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);
	struct phytium_ddma_device *ddma = vchan_to_ddma(vchan);

	guard(spinlock_irqsave)(&vchan->vc.lock);
	if (!vchan_issue_pending(&vchan->vc) || vchan->desc)
		return;

	if (!vchan->pchan) {
		guard(spinlock)(&ddma->lock);
		if (!phytium_ddma_claim_pchan_locked(ddma, vchan)) {
			if (list_empty(&vchan->node))
				list_add_tail(&vchan->node, &ddma->pending);
			return;
		}
	}

	if (!phytium_vchan_start_xfer(vchan)) {
		guard(spinlock)(&ddma->lock);
		phytium_ddma_release_pchan_locked(ddma, vchan->pchan);
	}
}

static int phytium_ddma_terminate_all(struct dma_chan *chan)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);
	struct phytium_ddma_device *ddma = vchan_to_ddma(vchan);
	bool released = false;
	LIST_HEAD(head);

	scoped_guard(spinlock_irqsave, &vchan->vc.lock) {
		scoped_guard(spinlock, &ddma->lock) {
			if (!list_empty(&vchan->node))
				list_del_init(&vchan->node);
		}

		if (vchan->desc) {
			vchan_terminate_vdesc(&vchan->desc->vdesc);
			vchan->desc = NULL;
			vchan->current_sg = NULL;
		}

		if (vchan->pchan) {
			struct phytium_ddma_pchan *pchan = vchan->pchan;

			phytium_pchan_reset(ddma, pchan);
			phytium_pchan_irq_clear(ddma, pchan);
			scoped_guard(spinlock, &ddma->lock)
				phytium_ddma_release_pchan_locked(ddma, pchan);
			released = true;
		}

		vchan->err_cookie = 0;
		vchan->err_residue = 0;
		vchan->is_paused = false;
		vchan_get_all_descriptors(&vchan->vc, &head);
	}

	vchan_dma_desc_free_list(&vchan->vc, &head);
	if (released)
		phytium_ddma_schedule_pending(ddma);
	return 0;
}

static void phytium_ddma_synchronize(struct dma_chan *chan)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);
	struct phytium_ddma_device *ddma = to_ddma_device(chan);

	synchronize_irq(ddma->irq);
	vchan_synchronize(&vchan->vc);
}

static void phytium_ddma_free_chan_resources(struct dma_chan *chan)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);

	phytium_ddma_terminate_all(chan);
	phytium_ddma_synchronize(chan);
	vchan_free_chan_resources(&vchan->vc);
}

static int phytium_ddma_slave_config(struct dma_chan *chan,
				     struct dma_slave_config *config)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);

	guard(spinlock_irqsave)(&vchan->vc.lock);
	vchan->dma_config = *config;
	return 0;
}

static u32 phytium_ddma_walk_bounce(struct scatterlist *sgl, u32 total_dma_len,
				    enum dma_transfer_direction direction,
				    enum dma_slave_buswidth width, u32 dev_addr,
				    u32 max_len, struct phytium_ddma_desc *desc)
{
	struct scatterlist *sg, *dma_sg = sgl;
	dma_addr_t dma_addr = sg_dma_address(dma_sg);
	u32 dma_rem = sg_dma_len(dma_sg);
	u32 rem = total_dma_len, idx = 0;

	for (sg = sgl; rem && sg; sg = sg_next(sg)) {
		u32 seg = min(rem, sg->length);
		u32 off = sg->offset;

		if (unlikely(!seg || (seg % width) || !IS_ALIGNED(off, width)))
			return 0;
		rem -= seg;
		while (seg) {
			u32 page_rem = PAGE_SIZE - offset_in_page(off);
			u32 chunk = min3(seg, max_len,
					 round_down(page_rem, width));

			while (!dma_rem) {
				dma_sg = sg_next(dma_sg);
				dma_addr = sg_dma_address(dma_sg);
				dma_rem = sg_dma_len(dma_sg);
			}
			chunk = min(chunk, round_down(dma_rem, width));
			if (desc) {
				struct phytium_ddma_sg_req *req =
					&desc->sg_req[idx];

				req->direction = direction;
				req->width = width;
				req->len = chunk;
				req->dma_addr = dma_addr;
				req->page = sg_page(sg) + (off >> PAGE_SHIFT);
				req->page_off = offset_in_page(off);
				req->dev_addr = dev_addr;
			}
			idx++;
			dma_addr += chunk;
			dma_rem -= chunk;
			off += chunk;
			seg -= chunk;
		}
	}

	return rem ? 0 : idx;
}

static struct dma_async_tx_descriptor *
phytium_ddma_prep_slave_sg(struct dma_chan *chan, struct scatterlist *sgl,
			   u32 sg_len, enum dma_transfer_direction direction,
			   unsigned long flags, void *context)
{
	struct phytium_ddma_vchan *vchan = to_ddma_vchan(chan);
	struct dma_slave_config sconfig;
	struct phytium_ddma_desc *desc;
	enum dma_slave_buswidth width;
	struct scatterlist *sg;
	u32 dev_addr, max_len, req_cnt = 0, idx = 0, total_dma_len = 0;
	bool can_direct = true;
	int i;

	if (unlikely(!is_slave_direction(direction) || !sg_len))
		return NULL;

	scoped_guard(spinlock_irqsave, &vchan->vc.lock)
		sconfig = vchan->dma_config;

	if (direction == DMA_MEM_TO_DEV) {
		width = sconfig.dst_addr_width ?: DMA_SLAVE_BUSWIDTH_1_BYTE;
		dev_addr = lower_32_bits(sconfig.dst_addr);
	} else {
		width = sconfig.src_addr_width ?: DMA_SLAVE_BUSWIDTH_1_BYTE;
		dev_addr = lower_32_bits(sconfig.src_addr);
	}

	if (width != DMA_SLAVE_BUSWIDTH_1_BYTE &&
	    width != DMA_SLAVE_BUSWIDTH_2_BYTES &&
	    width != DMA_SLAVE_BUSWIDTH_4_BYTES)
		return NULL;

	max_len = PAGE_SIZE * width;
	for_each_sg(sgl, sg, sg_len, i) {
		u32 dmalen = sg_dma_len(sg);
		dma_addr_t dmaaddr = sg_dma_address(sg);

		if (unlikely(!dmalen || (dmalen % width)))
			return NULL;
		total_dma_len += dmalen;
		if (width != DMA_SLAVE_BUSWIDTH_4_BYTES ||
		    !IS_ALIGNED(dmaaddr, DDMA_DDR_ADDR_ALIGN) || (dmalen % 4))
			can_direct = false;
		else
			req_cnt += DIV_ROUND_UP(dmalen, max_len);
	}

	if (!can_direct) {
		req_cnt = phytium_ddma_walk_bounce(sgl, total_dma_len,
						   direction, width, dev_addr,
						   max_len, NULL);
		if (!req_cnt)
			return NULL;
	}

	desc = kzalloc_flex(*desc, sg_req, req_cnt, GFP_NOWAIT);
	if (!desc)
		return NULL;

	if (can_direct) {
		for_each_sg(sgl, sg, sg_len, i) {
			u32 rem = sg_dma_len(sg);
			dma_addr_t addr = sg_dma_address(sg);

			while (rem) {
				u32 chunk = min(rem, max_len);
				struct phytium_ddma_sg_req *req =
					&desc->sg_req[idx++];

				req->direction = direction;
				req->width = width;
				req->len = chunk;
				req->dma_addr = addr;
				req->direct_dma = true;
				req->dev_addr = dev_addr;
				addr += chunk;
				rem -= chunk;
			}
		}
	} else {
		idx = phytium_ddma_walk_bounce(sgl, total_dma_len, direction,
					       width, dev_addr, max_len, desc);
	}

	desc->num_sgs = idx;
	return vchan_tx_prep(&vchan->vc, &desc->vdesc, flags);
}

static irqreturn_t phytium_ddma_interrupt(int irq, void *dev_id)
{
	struct phytium_ddma_device *ddma = dev_id;
	u32 irq_status, done_mask = 0, i;

	irq_status = readl(ddma->base + DDMA_STAT);
	if (!irq_status)
		return IRQ_NONE;

	scoped_guard(spinlock, &ddma->lock)
		phytium_ddma_irq_set(ddma, false);

	for (i = 0; i < ddma->dma_channels; i++) {
		struct phytium_ddma_pchan *pchan = &ddma->pchans[i];
		struct phytium_ddma_vchan *vchan;
		u32 chan_stat = irq_status & DDMA_CHALX_STAT_MASK(i);

		done_mask |= DDMA_CHALX_STAT_MASK(i);
		if (!chan_stat)
			continue;

		scoped_guard(spinlock, &ddma->lock) {
			vchan = pchan->vchan;
			if (!vchan)
				phytium_pchan_irq_clear(ddma, pchan);
		}

		if (!vchan)
			continue;

		scoped_guard(spinlock, &vchan->vc.lock) {
			if (vchan->pchan != pchan)
				continue;

			if (chan_stat & DDMA_CHALX_DONE(i)) {
				phytium_vchan_xfer_done(vchan);
			} else {
				dev_err_ratelimited(ddma->dev,
						    "channel %u error/timeout status 0x%x\n",
						    i, chan_stat);
				phytium_pchan_enable_set(pchan, false);
				phytium_pchan_irq_clear(ddma, pchan);
				pchan->needs_reset = true;
				vchan->is_paused = false;
				if (vchan->desc) {
					size_t residue =
						phytium_ddma_desc_residue(vchan);

					vchan->desc->vdesc.tx_result.result =
						DMA_TRANS_ABORTED;
					vchan->desc->vdesc.tx_result.residue =
						residue;
					vchan->err_cookie =
						vchan->desc->vdesc.tx.cookie;
					vchan->err_residue = residue;
					vchan_cookie_complete(&vchan->desc->vdesc);
					vchan->desc = NULL;
					vchan->current_sg = NULL;
				}
				if (!phytium_vchan_start_xfer(vchan)) {
					scoped_guard(spinlock, &ddma->lock)
						phytium_ddma_release_pchan_locked(ddma,
										  pchan);
				}
			}
		}
	}

	if (irq_status & ~done_mask)
		writel(irq_status & ~done_mask, ddma->base + DDMA_STAT);

	phytium_ddma_schedule_pending(ddma);

	scoped_guard(spinlock, &ddma->lock)
		phytium_ddma_irq_set(ddma, true);

	return IRQ_HANDLED;
}

static struct dma_chan *phytium_ddma_of_xlate(struct of_phandle_args *dma_spec,
					      struct of_dma *ofdma)
{
	struct phytium_ddma_device *ddma = ofdma->of_dma_data;
	struct phytium_ddma_vchan *vchan;
	struct dma_chan *c;
	u32 req_line;

	if (dma_spec->args_count != 1)
		return NULL;

	req_line = dma_spec->args[0];
	if (req_line >= ddma->dma_requests)
		return NULL;

	vchan = &ddma->vchans[req_line];
	c = dma_get_slave_channel(&vchan->vc.chan);
	if (!c)
		return NULL;

	vchan->request_line = req_line;
	return c;
}

static int phytium_ddma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_ddma_device *ddma;
	struct dma_device *dma_dev;
	u32 i, nr_channels = DDMA_MAX_NR_PCHANNELS;
	u32 nr_requests = DDMA_MAX_NR_VCHANNELS;
	int ret;

	ddma = devm_kzalloc_obj(dev, *ddma);
	if (!ddma)
		return -ENOMEM;

	dma_dev = &ddma->dma_dev;
	ddma->dev = dev;
	spin_lock_init(&ddma->lock);
	INIT_LIST_HEAD(&ddma->pending);

	ddma->irq = platform_get_irq(pdev, 0);
	if (ddma->irq < 0)
		return ddma->irq;

	ddma->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ddma->base))
		return PTR_ERR(ddma->base);

	device_property_read_u32(dev, "dma-channels", &nr_channels);
	if (!nr_channels)
		return dev_err_probe(dev, -EINVAL, "invalid dma-channels\n");
	ddma->dma_channels = min_t(u32, nr_channels, DDMA_MAX_NR_PCHANNELS);

	device_property_read_u32(dev, "dma-requests", &nr_requests);
	if (!nr_requests)
		return dev_err_probe(dev, -EINVAL, "invalid dma-requests\n");
	ddma->dma_requests = min_t(u32, nr_requests, DDMA_MAX_NR_VCHANNELS);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;

	dma_set_max_seg_size(dev, PAGE_SIZE);
	dma_cap_set(DMA_SLAVE, dma_dev->cap_mask);
	dma_dev->dev = dev;
	dma_dev->max_burst = 1;
	dma_dev->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_1_BYTE) |
				   BIT(DMA_SLAVE_BUSWIDTH_2_BYTES) |
				   BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dma_dev->dst_addr_widths = dma_dev->src_addr_widths;
	dma_dev->directions = BIT(DMA_DEV_TO_MEM) | BIT(DMA_MEM_TO_DEV);
	dma_dev->residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;

	dma_dev->device_tx_status = phytium_ddma_tx_status;
	dma_dev->device_issue_pending = phytium_ddma_issue_pending;
	dma_dev->device_terminate_all = phytium_ddma_terminate_all;
	dma_dev->device_synchronize = phytium_ddma_synchronize;
	dma_dev->device_free_chan_resources = phytium_ddma_free_chan_resources;
	dma_dev->device_config = phytium_ddma_slave_config;
	dma_dev->device_prep_slave_sg = phytium_ddma_prep_slave_sg;
	dma_dev->device_pause = phytium_chan_pause;
	dma_dev->device_resume = phytium_chan_resume;

	ddma->pchans = devm_kzalloc_objs(dev, *ddma->pchans,
					 ddma->dma_channels);
	if (!ddma->pchans)
		return -ENOMEM;

	for (i = 0; i < ddma->dma_channels; i++) {
		struct phytium_ddma_pchan *pchan = &ddma->pchans[i];

		pchan->id = i;
		pchan->base = ddma->base + DDMA_CHAN_BASE_OFFSET +
			      i * DDMA_CHAN_STRIDE;
		pchan->buf = dmam_alloc_coherent(dev, DDMA_BOUNCE_BUF_SIZE,
						 &pchan->paddr, GFP_KERNEL);
		if (!pchan->buf)
			return -ENOMEM;
	}

	INIT_LIST_HEAD(&dma_dev->channels);
	ddma->vchans = devm_kzalloc_objs(dev, *ddma->vchans,
					 ddma->dma_requests);
	if (!ddma->vchans)
		return -ENOMEM;

	for (i = 0; i < ddma->dma_requests; i++) {
		INIT_LIST_HEAD(&ddma->vchans[i].node);
		ddma->vchans[i].request_line = i;
		ddma->vchans[i].vc.desc_free = phytium_ddma_vdesc_free;
		vchan_init(&ddma->vchans[i].vc, dma_dev);
	}

	platform_set_drvdata(pdev, ddma);
	phytium_ddma_hw_init(ddma);

	ret = request_irq(ddma->irq, phytium_ddma_interrupt, IRQF_SHARED,
			  dev_name(dev), ddma);
	if (ret) {
		ret = dev_err_probe(dev, ret, "could not request irq %d\n",
				    ddma->irq);
		goto err_disable_hw;
	}

	ret = dma_async_device_register(dma_dev);
	if (ret)
		goto err_free_irq;

	ret = of_dma_controller_register(dev->of_node, phytium_ddma_of_xlate,
					 ddma);
	if (ret < 0) {
		dma_async_device_unregister(dma_dev);
		goto err_free_irq;
	}

	return 0;

err_free_irq:
	phytium_ddma_irq_set(ddma, false);
	free_irq(ddma->irq, ddma);
	for (i = 0; i < ddma->dma_requests; i++)
		vchan_synchronize(&ddma->vchans[i].vc);
err_disable_hw:
	writel(0, ddma->base + DDMA_CTL);
	return ret;
}

static void phytium_ddma_remove(struct platform_device *pdev)
{
	struct phytium_ddma_device *ddma = platform_get_drvdata(pdev);
	u32 i;

	of_dma_controller_free(pdev->dev.of_node);
	dma_async_device_unregister(&ddma->dma_dev);

	scoped_guard(spinlock_irqsave, &ddma->lock) {
		struct phytium_ddma_vchan *vchan, *tmp;

		list_for_each_entry_safe(vchan, tmp, &ddma->pending, node)
			list_del_init(&vchan->node);
		phytium_ddma_irq_set(ddma, false);
		for (i = 0; i < ddma->dma_channels; i++) {
			phytium_pchan_irq_set(ddma, &ddma->pchans[i], false);
			phytium_pchan_enable_set(&ddma->pchans[i], false);
		}
	}

	free_irq(ddma->irq, ddma);

	scoped_guard(spinlock_irqsave, &ddma->lock) {
		phytium_ddma_irq_set(ddma, false);
		for (i = 0; i < ddma->dma_channels; i++) {
			phytium_pchan_irq_set(ddma, &ddma->pchans[i], false);
			phytium_pchan_enable_set(&ddma->pchans[i], false);
		}
	}

	for (i = 0; i < ddma->dma_requests; i++) {
		struct phytium_ddma_vchan *vchan = &ddma->vchans[i];
		LIST_HEAD(head);

		scoped_guard(spinlock_irqsave, &vchan->vc.lock) {
			if (vchan->desc) {
				vchan_terminate_vdesc(&vchan->desc->vdesc);
				vchan->desc = NULL;
				vchan->current_sg = NULL;
			}
			vchan->pchan = NULL;
			vchan_get_all_descriptors(&vchan->vc, &head);
		}
		vchan_dma_desc_free_list(&vchan->vc, &head);
		vchan_synchronize(&vchan->vc);
	}

	writel(0, ddma->base + DDMA_CTL);
}

static int phytium_ddma_suspend_late(struct device *dev)
{
	struct phytium_ddma_device *ddma = dev_get_drvdata(dev);
	u32 i;

	scoped_guard(spinlock_irqsave, &ddma->lock) {
		if (!list_empty(&ddma->pending))
			return -EBUSY;
		for (i = 0; i < ddma->dma_channels; i++) {
			if (ddma->pchans[i].vchan)
				return -EBUSY;
		}
		phytium_ddma_irq_set(ddma, false);
		writel(0, ddma->base + DDMA_CTL);
	}

	synchronize_irq(ddma->irq);

	scoped_guard(spinlock_irqsave, &ddma->lock) {
		phytium_ddma_irq_set(ddma, false);
		writel(0, ddma->base + DDMA_CTL);
	}
	return 0;
}

static int phytium_ddma_resume_early(struct device *dev)
{
	struct phytium_ddma_device *ddma = dev_get_drvdata(dev);

	phytium_ddma_hw_init(ddma);
	phytium_ddma_schedule_pending(ddma);
	return 0;
}

static const struct dev_pm_ops phytium_ddma_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(phytium_ddma_suspend_late,
				 phytium_ddma_resume_early)
};

static const struct of_device_id phytium_ddma_of_match[] = {
	{ .compatible = "phytium,pe2204-ddma" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_ddma_of_match);

static struct platform_driver phytium_ddma_driver = {
	.probe	= phytium_ddma_probe,
	.remove	= phytium_ddma_remove,
	.driver = {
		.name		= "phytium-ddma",
		.of_match_table	= phytium_ddma_of_match,
		.pm		= pm_sleep_ptr(&phytium_ddma_pm_ops),
	},
};
module_platform_driver(phytium_ddma_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Phytium PE2204 DDMA controller driver");
MODULE_AUTHOR("Huang Jie <huangjie1663@phytium.com.cn>");
