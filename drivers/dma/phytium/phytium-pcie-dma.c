// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phytium PE2204 PCIe controller built-in DMA engine driver
 *
 * Copyright (c) 2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/container_of.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wordpart.h>

#include "../dmaengine.h"
#include "../virt-dma.h"

#define PHYTIUM_PCIE_DMA_MAX_CHANS	2
#define PHYTIUM_PCIE_DMA_CHAN_STRIDE	0x40
/* Chunk large transfers so per-chunk timeout detection stays bounded */
#define PHYTIUM_PCIE_DMA_MAX_CHUNK	SZ_8M

#define PHYTIUM_PCIE_DMA_SRC_PARAM	0x00
#define PHYTIUM_PCIE_DMA_DEST_PARAM	0x04
#define  PHYTIUM_PCIE_DMA_PARAM_ID_MASK	GENMASK(3, 0)
#define  PHYTIUM_PCIE_DMA_AXI_MASTER_0	FIELD_PREP(PHYTIUM_PCIE_DMA_PARAM_ID_MASK, 4)
#define PHYTIUM_PCIE_DMA_SRC_ADDR_LO	0x08
#define PHYTIUM_PCIE_DMA_SRC_ADDR_HI	0x0c
#define PHYTIUM_PCIE_DMA_DEST_ADDR_LO	0x10
#define PHYTIUM_PCIE_DMA_DEST_ADDR_HI	0x14
#define PHYTIUM_PCIE_DMA_LENGTH		0x18
/*
 * PE2204 PEU0 DMA requires STOP_LEN (BIT 5) to prevent overrunning past LENGTH;
 * writing 0 stops the channel (BIT 1 is PAUSE/RESUME).
 */
#define PHYTIUM_PCIE_DMA_CONTROL	0x1c
#define  PHYTIUM_PCIE_DMA_CTRL_START	BIT(0)
#define  PHYTIUM_PCIE_DMA_CTRL_STOP_LEN	BIT(5)
#define  PHYTIUM_PCIE_DMA_CTRL_ABORT_ERR BIT(7)
#define  PHYTIUM_PCIE_DMA_CTRL_RUN	(PHYTIUM_PCIE_DMA_CTRL_START | \
					 PHYTIUM_PCIE_DMA_CTRL_STOP_LEN | \
					 PHYTIUM_PCIE_DMA_CTRL_ABORT_ERR)
/*
 * Hardware sets reserved BIT(31) while CTRL_START is asserted; wait for
 * CTRL_START to clear before checking the non-reserved error fields below.
 */
#define PHYTIUM_PCIE_DMA_STATUS		0x20
#define  PHYTIUM_PCIE_DMA_STAT_ENDED	BIT(0)
#define  PHYTIUM_PCIE_DMA_STAT_ERR	BIT(3)
#define  PHYTIUM_PCIE_DMA_STAT_OVER_4G	BIT(4)
#define  PHYTIUM_PCIE_DMA_STAT_BAD_END	BIT(7)
#define  PHYTIUM_PCIE_DMA_STAT_SRC_ERR	GENMASK(11, 8)
#define  PHYTIUM_PCIE_DMA_STAT_DST_ERR	GENMASK(19, 16)
#define  PHYTIUM_PCIE_DMA_STAT_DESC_ERR	GENMASK(29, 24)
#define  PHYTIUM_PCIE_DMA_STAT_ERR_MASK	(PHYTIUM_PCIE_DMA_STAT_ERR | \
					 PHYTIUM_PCIE_DMA_STAT_OVER_4G | \
					 PHYTIUM_PCIE_DMA_STAT_BAD_END | \
					 PHYTIUM_PCIE_DMA_STAT_SRC_ERR | \
					 PHYTIUM_PCIE_DMA_STAT_DST_ERR | \
					 PHYTIUM_PCIE_DMA_STAT_DESC_ERR)
#define PHYTIUM_PCIE_DMA_PRC_LENGTH	0x24

#define PHYTIUM_PCIE_DMA_POLL_FIRST_NS	(20 * NSEC_PER_USEC)
#define PHYTIUM_PCIE_DMA_POLL_NEXT_NS	(50 * NSEC_PER_USEC)
#define PHYTIUM_PCIE_DMA_TIMEOUT_MS	5000
#define PHYTIUM_PCIE_DMA_STOP_POLL_US	1
#define PHYTIUM_PCIE_DMA_STOP_TIMEOUT_US 1000
#define PHYTIUM_PCIE_DMA_SYNC_POLL_US	1000
#define PHYTIUM_PCIE_DMA_SYNC_TIMEOUT_US 500000

struct phytium_pcie_dma_desc {
	struct virt_dma_desc vd;
	dma_cookie_t cookie;
	dma_addr_t src;
	dma_addr_t dst;
	size_t len;
};

struct phytium_pcie_dma_chan {
	struct virt_dma_chan vc;
	void __iomem *base;
	struct hrtimer poll_timer;
	struct phytium_pcie_dma_desc *active;
	dma_cookie_t err_cookie;
	dma_cookie_t err_abort_last;
	u32 err_residue;
	size_t offset;
	u32 chunk_len;
	ktime_t deadline;
	bool faulted;
	bool hw_stuck;
	bool suspended;
	bool removed;
};

struct phytium_pcie_dma_dev {
	struct dma_device ddev;
	void __iomem *base;
	resource_size_t res_start;
	resource_size_t res_size;
	u32 nr_chans;
	struct phytium_pcie_dma_chan chans[];
};

static inline struct phytium_pcie_dma_chan *
to_phytium_pcie_chan(struct dma_chan *dchan)
{
	return container_of(dchan, struct phytium_pcie_dma_chan, vc.chan);
}

static inline struct phytium_pcie_dma_desc *
to_phytium_pcie_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct phytium_pcie_dma_desc, vd);
}

static void phytium_pcie_dma_desc_free(struct virt_dma_desc *vd)
{
	kfree(to_phytium_pcie_desc(vd));
}

static int phytium_pcie_dma_hw_stop(struct phytium_pcie_dma_chan *chan)
{
	u32 val;
	int ret;

	writel(0, chan->base + PHYTIUM_PCIE_DMA_CONTROL);
	ret = readl_poll_timeout_atomic(chan->base + PHYTIUM_PCIE_DMA_CONTROL,
					val,
					!(val & PHYTIUM_PCIE_DMA_CTRL_START),
					PHYTIUM_PCIE_DMA_STOP_POLL_US,
					PHYTIUM_PCIE_DMA_STOP_TIMEOUT_US);
	if (ret) {
		dev_err(chan->vc.chan.device->dev,
			"timed out waiting for DMA channel stop (ctrl=0x%x)\n",
			val);
		return ret;
	}
	return 0;
}

static int phytium_pcie_dma_hw_stop_sync(struct phytium_pcie_dma_chan *chan,
					 u32 *ctrl_val)
{
	writel(0, chan->base + PHYTIUM_PCIE_DMA_CONTROL);
	return readl_poll_timeout(chan->base + PHYTIUM_PCIE_DMA_CONTROL,
				  *ctrl_val,
				  !(*ctrl_val & PHYTIUM_PCIE_DMA_CTRL_START),
				  PHYTIUM_PCIE_DMA_SYNC_POLL_US,
				  PHYTIUM_PCIE_DMA_SYNC_TIMEOUT_US);
}

static u32 phytium_pcie_dma_active_residue(struct phytium_pcie_dma_chan *chan)
{
	u32 prc = readl(chan->base + PHYTIUM_PCIE_DMA_PRC_LENGTH);
	size_t done = chan->offset + min_t(size_t, prc, chan->chunk_len);

	return (done < chan->active->len) ? (chan->active->len - done) : 0;
}

static void phytium_pcie_dma_start_chunk(struct phytium_pcie_dma_chan *chan)
{
	struct phytium_pcie_dma_desc *desc = chan->active;
	dma_addr_t src = desc->src + chan->offset;
	dma_addr_t dst = desc->dst + chan->offset;
	u32 len = min_t(size_t, desc->len - chan->offset,
			PHYTIUM_PCIE_DMA_MAX_CHUNK);

	chan->chunk_len = len;
	chan->deadline = ktime_add_ms(ktime_get(), PHYTIUM_PCIE_DMA_TIMEOUT_MS);

	writel_relaxed(PHYTIUM_PCIE_DMA_AXI_MASTER_0,
		       chan->base + PHYTIUM_PCIE_DMA_SRC_PARAM);
	writel_relaxed(PHYTIUM_PCIE_DMA_AXI_MASTER_0,
		       chan->base + PHYTIUM_PCIE_DMA_DEST_PARAM);
	writel_relaxed(lower_32_bits(src),
		       chan->base + PHYTIUM_PCIE_DMA_SRC_ADDR_LO);
	writel_relaxed(upper_32_bits(src),
		       chan->base + PHYTIUM_PCIE_DMA_SRC_ADDR_HI);
	writel_relaxed(lower_32_bits(dst),
		       chan->base + PHYTIUM_PCIE_DMA_DEST_ADDR_LO);
	writel_relaxed(upper_32_bits(dst),
		       chan->base + PHYTIUM_PCIE_DMA_DEST_ADDR_HI);
	writel_relaxed(len, chan->base + PHYTIUM_PCIE_DMA_LENGTH);
	/* Non-relaxed write orders descriptor setup before DMA kickoff */
	writel(PHYTIUM_PCIE_DMA_CTRL_RUN,
	       chan->base + PHYTIUM_PCIE_DMA_CONTROL);
}

static bool phytium_pcie_dma_start_next(struct phytium_pcie_dma_chan *chan)
{
	struct virt_dma_desc *vd;

	if (chan->faulted || chan->hw_stuck || chan->suspended || chan->removed) {
		chan->active = NULL;
		return false;
	}

	vd = vchan_next_desc(&chan->vc);
	if (!vd) {
		chan->active = NULL;
		return false;
	}

	list_del(&vd->node);
	chan->active = to_phytium_pcie_desc(vd);
	chan->offset = 0;
	phytium_pcie_dma_start_chunk(chan);
	return true;
}

static void phytium_pcie_dma_abort_issued(struct phytium_pcie_dma_chan *chan)
{
	struct virt_dma_desc *vd;

	while ((vd = vchan_next_desc(&chan->vc))) {
		struct phytium_pcie_dma_desc *desc = to_phytium_pcie_desc(vd);

		list_del(&vd->node);
		if (!chan->err_cookie) {
			chan->err_cookie = desc->cookie;
			chan->err_residue = desc->len;
		}
		chan->err_abort_last = desc->cookie;
		vd->tx_result.result = DMA_TRANS_ABORTED;
		vd->tx_result.residue = desc->len;
		vchan_cookie_complete(vd);
	}
}

static void phytium_pcie_dma_fail_active(struct phytium_pcie_dma_chan *chan,
					 struct phytium_pcie_dma_desc *desc,
					 enum dmaengine_tx_result result)
{
	u32 residue = phytium_pcie_dma_active_residue(chan);

	if (phytium_pcie_dma_hw_stop(chan)) {
		/*
		 * Hardware did not confirm idle; keep chan->active and
		 * do not complete the descriptor so callers do not free
		 * or unmap DMA buffers while the engine may still run.
		 */
		chan->hw_stuck = true;
		chan->faulted = true;
		return;
	}

	chan->active = NULL;
	chan->err_cookie = desc->cookie;
	chan->err_abort_last = 0;
	chan->err_residue = residue;
	/* Halt channel on bus error or timeout until client calls terminate_all() */
	chan->faulted = true;
	desc->vd.tx_result.residue = residue;
	desc->vd.tx_result.result = result;
	vchan_cookie_complete(&desc->vd);
	phytium_pcie_dma_abort_issued(chan);
}

static bool phytium_pcie_dma_cookie_in_err(struct phytium_pcie_dma_chan *chan,
					   dma_cookie_t cookie, u32 *residue)
{
	if (!chan->err_cookie || cookie <= 0)
		return false;

	if (cookie == chan->err_cookie) {
		*residue = chan->err_residue;
		return true;
	}

	if (chan->err_abort_last &&
	    dma_async_is_complete(cookie, chan->err_cookie,
				  chan->vc.chan.cookie) == DMA_IN_PROGRESS &&
	    dma_async_is_complete(cookie, chan->err_abort_last,
				  chan->vc.chan.cookie) == DMA_COMPLETE) {
		*residue = 0;
		return true;
	}

	return false;
}

static enum hrtimer_restart
phytium_pcie_dma_rearm_poll(struct hrtimer *timer, u64 delay_ns)
{
	/*
	 * A concurrent terminate_all() + issue_pending() may have already
	 * re-enqueued this timer before the in-flight callback acquired
	 * chan->vc.lock; avoid forwarding an already-queued hrtimer.
	 */
	if (hrtimer_is_queued(timer))
		return HRTIMER_NORESTART;

	hrtimer_forward_now(timer, ns_to_ktime(delay_ns));
	return HRTIMER_RESTART;
}

/*
 * In PE2204 PCIe RC mode, ISTATUS_LOCAL (0x31000184) does not report PEU0
 * built-in DMA interrupts and writing HPB 0x311000c4/0xc8 hangs the bus.
 * Poll channel STATUS via a lightweight per-channel hrtimer instead.
 */
static enum hrtimer_restart phytium_pcie_dma_poll(struct hrtimer *timer)
{
	struct phytium_pcie_dma_chan *chan =
		container_of(timer, struct phytium_pcie_dma_chan, poll_timer);
	struct phytium_pcie_dma_desc *desc;
	u32 ctrl, status;

	guard(spinlock_irqsave)(&chan->vc.lock);

	desc = chan->active;
	if (!desc || chan->faulted || chan->hw_stuck || chan->removed)
		return HRTIMER_NORESTART;

	ctrl = readl(chan->base + PHYTIUM_PCIE_DMA_CONTROL);
	if (ctrl & PHYTIUM_PCIE_DMA_CTRL_START)
		goto check_timeout;

	status = readl(chan->base + PHYTIUM_PCIE_DMA_STATUS);
	if (status & PHYTIUM_PCIE_DMA_STAT_ERR_MASK) {
		enum dmaengine_tx_result result;

		dev_err(chan->vc.chan.device->dev,
			"DMA error (ctrl=0x%x status=0x%x)\n", ctrl, status);

		if (status & PHYTIUM_PCIE_DMA_STAT_SRC_ERR)
			result = DMA_TRANS_READ_FAILED;
		else if (status & PHYTIUM_PCIE_DMA_STAT_DST_ERR)
			result = DMA_TRANS_WRITE_FAILED;
		else
			result = DMA_TRANS_ABORTED;

		phytium_pcie_dma_fail_active(chan, desc, result);
		return HRTIMER_NORESTART;
	}

	if (status & PHYTIUM_PCIE_DMA_STAT_ENDED) {
		chan->offset += chan->chunk_len;
		if (chan->offset < desc->len) {
			phytium_pcie_dma_start_chunk(chan);
			return phytium_pcie_dma_rearm_poll(timer,
							   PHYTIUM_PCIE_DMA_POLL_FIRST_NS);
		}

		desc->vd.tx_result.result = DMA_TRANS_NOERROR;
		desc->vd.tx_result.residue = 0;
		vchan_cookie_complete(&desc->vd);
		if (phytium_pcie_dma_start_next(chan))
			return phytium_pcie_dma_rearm_poll(timer,
							   PHYTIUM_PCIE_DMA_POLL_FIRST_NS);
		return HRTIMER_NORESTART;
	}

check_timeout:
	if (ktime_after(ktime_get(), chan->deadline)) {
		status = readl(chan->base + PHYTIUM_PCIE_DMA_STATUS);
		dev_err(chan->vc.chan.device->dev,
			"DMA transfer timed out (ctrl=0x%x status=0x%x)\n",
			ctrl, status);
		phytium_pcie_dma_fail_active(chan, desc, DMA_TRANS_ABORTED);
		return HRTIMER_NORESTART;
	}

	return phytium_pcie_dma_rearm_poll(timer, PHYTIUM_PCIE_DMA_POLL_NEXT_NS);
}

static dma_cookie_t
phytium_pcie_dma_tx_submit(struct dma_async_tx_descriptor *tx)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(tx->chan);
	struct virt_dma_desc *vd = container_of(tx, struct virt_dma_desc, tx);
	dma_cookie_t cookie;

	guard(spinlock_irqsave)(&chan->vc.lock);

	if (chan->removed)
		return -ENODEV;
	if (chan->faulted || chan->hw_stuck)
		return -EIO;

	cookie = dma_cookie_assign(tx);
	/* Save cookie before vchan_cookie_complete() zeroes tx.cookie */
	to_phytium_pcie_desc(vd)->cookie = cookie;
	list_move_tail(&vd->node, &chan->vc.desc_submitted);
	return cookie;
}

static struct dma_async_tx_descriptor *
phytium_pcie_dma_prep_memcpy(struct dma_chan *dchan, dma_addr_t dst,
			     dma_addr_t src, size_t len, unsigned long flags)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(dchan);
	struct phytium_pcie_dma_desc *desc;
	struct dma_async_tx_descriptor *tx;

	if (!len || overflows_type(len, u32))
		return NULL;

	scoped_guard(spinlock_irqsave, &chan->vc.lock) {
		if (chan->faulted || chan->hw_stuck || chan->removed)
			return NULL;
	}

	desc = kzalloc_obj(*desc, GFP_NOWAIT);
	if (!desc)
		return NULL;

	desc->src = src;
	desc->dst = dst;
	desc->len = len;

	tx = vchan_tx_prep(&chan->vc, &desc->vd, flags);
	if (tx)
		tx->tx_submit = phytium_pcie_dma_tx_submit;
	return tx;
}

static void phytium_pcie_dma_issue_pending(struct dma_chan *dchan)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(dchan);

	guard(spinlock_irqsave)(&chan->vc.lock);
	if (vchan_issue_pending(&chan->vc) && !chan->active) {
		if (chan->faulted || chan->hw_stuck) {
			phytium_pcie_dma_abort_issued(chan);
			return;
		}
		if (phytium_pcie_dma_start_next(chan))
			hrtimer_start(&chan->poll_timer,
				      ns_to_ktime(PHYTIUM_PCIE_DMA_POLL_FIRST_NS),
				      HRTIMER_MODE_REL_PINNED_SOFT);
	}
}

static enum dma_status
phytium_pcie_dma_tx_status(struct dma_chan *dchan, dma_cookie_t cookie,
			   struct dma_tx_state *txstate)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(dchan);
	enum dma_status status;
	struct virt_dma_desc *vd;
	u32 residue = 0;

	guard(spinlock_irqsave)(&chan->vc.lock);

	status = dma_cookie_status(dchan, cookie, txstate);
	if (phytium_pcie_dma_cookie_in_err(chan, cookie, &residue)) {
		if (txstate)
			dma_set_residue(txstate, residue);
		return DMA_ERROR;
	}
	if (status == DMA_COMPLETE)
		return status;
	if (!txstate)
		return chan->faulted ? DMA_ERROR : status;

	if (chan->active && chan->active->vd.tx.cookie == cookie) {
		residue = phytium_pcie_dma_active_residue(chan);
	} else {
		vd = vchan_find_desc(&chan->vc, cookie);
		if (!vd) {
			struct virt_dma_desc *iter;

			list_for_each_entry(iter, &chan->vc.desc_submitted, node) {
				if (iter->tx.cookie == cookie) {
					vd = iter;
					break;
				}
			}
		}
		if (vd)
			residue = to_phytium_pcie_desc(vd)->len;
	}

	dma_set_residue(txstate, residue);
	return chan->faulted ? DMA_ERROR : status;
}

static int phytium_pcie_dma_terminate_all(struct dma_chan *dchan)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(dchan);
	LIST_HEAD(head);

	scoped_guard(spinlock_irqsave, &chan->vc.lock) {
		chan->err_cookie = 0;
		chan->err_abort_last = 0;
		chan->err_residue = 0;
		if (chan->active || chan->hw_stuck) {
			int ret = phytium_pcie_dma_hw_stop(chan);

			if (ret) {
				/*
				 * CTRL_STOP aborts at the current AXI burst
				 * boundary (microseconds); failing after 1 ms
				 * indicates a wedged engine, so propagate
				 * -ETIMEDOUT rather than letting
				 * dmaengine_terminate_sync() return success
				 * while DMA may still be active.
				 */
				chan->hw_stuck = true;
				chan->faulted = true;
				hrtimer_try_to_cancel(&chan->poll_timer);
				return ret;
			}
			if (chan->active) {
				vchan_terminate_vdesc(&chan->active->vd);
				chan->active = NULL;
			}
			chan->hw_stuck = false;
		}
		chan->faulted = false;
		vchan_get_all_descriptors(&chan->vc, &head);
		hrtimer_try_to_cancel(&chan->poll_timer);
	}

	vchan_dma_desc_free_list(&chan->vc, &head);
	return 0;
}

static void phytium_pcie_dma_synchronize(struct dma_chan *dchan)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(dchan);
	u32 val;

	hrtimer_cancel(&chan->poll_timer);

	/*
	 * If an atomic stop timed out in terminate_all(), wait in sleepable
	 * context for START to clear. PE2204 PEU0 built-in DMA has no soft-reset
	 * register, and dma_chan_put() calls synchronize() under dma_list_mutex,
	 * so use a bounded wait and keep hw_stuck set if hardware stays wedged.
	 */
	if (READ_ONCE(chan->hw_stuck)) {
		if (!phytium_pcie_dma_hw_stop_sync(chan, &val)) {
			LIST_HEAD(head);

			scoped_guard(spinlock_irqsave, &chan->vc.lock) {
				if (chan->active) {
					vchan_terminate_vdesc(&chan->active->vd);
					chan->active = NULL;
				}
				chan->hw_stuck = false;
				chan->faulted = false;
				if (!chan->removed)
					vchan_get_all_descriptors(&chan->vc, &head);
			}
			vchan_dma_desc_free_list(&chan->vc, &head);
		} else {
			dev_err(chan->vc.chan.device->dev,
				"DMA channel failed to stop during synchronize (ctrl=0x%x)\n",
				val);
		}
	}

	vchan_synchronize(&chan->vc);
}

static void phytium_pcie_dma_free_chan_resources(struct dma_chan *dchan)
{
	struct phytium_pcie_dma_chan *chan = to_phytium_pcie_chan(dchan);

	phytium_pcie_dma_terminate_all(dchan);
	phytium_pcie_dma_synchronize(dchan);
	vchan_free_chan_resources(&chan->vc);
}

/*
 * Release driver state when dmaengine drops the final device reference,
 * following the dma_async_device_register() contract (cf. plx_dma, switchtec_dma).
 * suppress_bind_attrs prevents sysfs unbind on this built-in SoC block.
 */
static void phytium_pcie_dma_release(struct dma_device *ddev)
{
	struct phytium_pcie_dma_dev *pdma =
		container_of(ddev, struct phytium_pcie_dma_dev, ddev);
	u32 i;

	for (i = 0; i < pdma->nr_chans; i++)
		kfree(pdma->chans[i].active);
	iounmap(pdma->base);
	release_mem_region(pdma->res_start, pdma->res_size);
	put_device(ddev->dev);
	kfree(pdma);
}

static int phytium_pcie_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_pcie_dma_dev *pdma;
	struct resource *res;
	u32 nr_chans = PHYTIUM_PCIE_DMA_MAX_CHANS;
	u32 i;
	int ret;

	device_property_read_u32(dev, "dma-channels", &nr_chans);
	if (!nr_chans || nr_chans > PHYTIUM_PCIE_DMA_MAX_CHANS)
		return dev_err_probe(dev, -EINVAL,
				     "invalid dma-channels %u\n", nr_chans);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	if (resource_size(res) < nr_chans * PHYTIUM_PCIE_DMA_CHAN_STRIDE)
		return dev_err_probe(dev, -EINVAL,
				     "register window too small for %u channels\n",
				     nr_chans);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 64-bit DMA mask\n");

	pdma = kzalloc_flex(*pdma, chans, nr_chans, GFP_KERNEL);
	if (!pdma)
		return -ENOMEM;

	pdma->nr_chans = nr_chans;
	pdma->res_start = res->start;
	pdma->res_size = resource_size(res);

	if (!request_mem_region(pdma->res_start, pdma->res_size, dev_name(dev))) {
		ret = -EBUSY;
		goto err_free_pdma;
	}

	pdma->base = ioremap(pdma->res_start, pdma->res_size);
	if (!pdma->base) {
		ret = -ENOMEM;
		goto err_release_mem;
	}

	dma_cap_set(DMA_MEMCPY, pdma->ddev.cap_mask);
	/* virt-dma frees descriptors on completion without DMA_CTRL_ACK/async_tx */
	dma_cap_set(DMA_PRIVATE, pdma->ddev.cap_mask);
	pdma->ddev.dev = get_device(dev);
	pdma->ddev.device_release = phytium_pcie_dma_release;
	pdma->ddev.device_prep_dma_memcpy = phytium_pcie_dma_prep_memcpy;
	pdma->ddev.device_issue_pending = phytium_pcie_dma_issue_pending;
	pdma->ddev.device_tx_status = phytium_pcie_dma_tx_status;
	pdma->ddev.device_terminate_all = phytium_pcie_dma_terminate_all;
	pdma->ddev.device_synchronize = phytium_pcie_dma_synchronize;
	pdma->ddev.device_free_chan_resources =
		phytium_pcie_dma_free_chan_resources;
	INIT_LIST_HEAD(&pdma->ddev.channels);

	for (i = 0; i < nr_chans; i++) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];

		chan->base = pdma->base + i * PHYTIUM_PCIE_DMA_CHAN_STRIDE;
		chan->vc.desc_free = phytium_pcie_dma_desc_free;
		vchan_init(&chan->vc, &pdma->ddev);
		hrtimer_setup(&chan->poll_timer, phytium_pcie_dma_poll,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED_SOFT);
		ret = phytium_pcie_dma_hw_stop(chan);
		if (ret)
			goto err_put_dev;
	}

	platform_set_drvdata(pdev, pdma);

	ret = dma_async_device_register(&pdma->ddev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register DMA device\n");
		goto err_put_dev;
	}

	dev_info(dev, "Phytium PE2204 PCIe DMA registered (%u channels)\n",
		 nr_chans);
	return 0;

err_put_dev:
	put_device(dev);
	iounmap(pdma->base);
err_release_mem:
	release_mem_region(pdma->res_start, pdma->res_size);
err_free_pdma:
	kfree(pdma);
	return ret;
}

static void phytium_pcie_dma_remove(struct platform_device *pdev)
{
	struct phytium_pcie_dma_dev *pdma = platform_get_drvdata(pdev);
	u32 i;

	for (i = 0; i < pdma->nr_chans; i++) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];
		LIST_HEAD(head);

		scoped_guard(spinlock_irqsave, &chan->vc.lock) {
			chan->removed = true;
			if (chan->active) {
				if (phytium_pcie_dma_hw_stop(chan)) {
					chan->hw_stuck = true;
					chan->faulted = true;
				} else {
					vchan_terminate_vdesc(&chan->active->vd);
					chan->active = NULL;
				}
			}
			/*
			 * Preserve desc_allocated for clients still holding a
			 * channel reference; free_chan_resources() will clean
			 * them up once clients release the channel.
			 */
			list_splice_tail_init(&chan->vc.desc_submitted, &head);
			list_splice_tail_init(&chan->vc.desc_issued, &head);
			hrtimer_try_to_cancel(&chan->poll_timer);
		}
		vchan_dma_desc_free_list(&chan->vc, &head);
		phytium_pcie_dma_synchronize(&chan->vc.chan);
	}

	dma_async_device_unregister(&pdma->ddev);
}

static void phytium_pcie_dma_shutdown(struct platform_device *pdev)
{
	struct phytium_pcie_dma_dev *pdma = platform_get_drvdata(pdev);
	u32 i;

	for (i = 0; i < pdma->nr_chans; i++) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];

		scoped_guard(spinlock_irqsave, &chan->vc.lock)
			chan->removed = true;
	}

	for (i = 0; i < pdma->nr_chans; i++) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];
		u32 val;

		hrtimer_cancel(&chan->poll_timer);
		/* Bounded wait on shutdown so a wedged engine cannot block reboot */
		if (phytium_pcie_dma_hw_stop_sync(chan, &val))
			dev_err(&pdev->dev,
				"DMA channel %u failed to stop during shutdown (ctrl=0x%x)\n",
				i, val);
	}
}

static int phytium_pcie_dma_suspend_late(struct device *dev)
{
	struct phytium_pcie_dma_dev *pdma = dev_get_drvdata(dev);
	u32 i;

	for (i = 0; i < pdma->nr_chans; i++) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];

		scoped_guard(spinlock_irqsave, &chan->vc.lock) {
			if (chan->active)
				goto err_resume;
			chan->suspended = true;
		}
		hrtimer_cancel(&chan->poll_timer);
	}

	return 0;

err_resume:
	while (i--) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];

		guard(spinlock_irqsave)(&chan->vc.lock);
		chan->suspended = false;
		if (!chan->active && phytium_pcie_dma_start_next(chan))
			hrtimer_start(&chan->poll_timer,
				      ns_to_ktime(PHYTIUM_PCIE_DMA_POLL_FIRST_NS),
				      HRTIMER_MODE_REL_PINNED_SOFT);
	}

	return -EBUSY;
}

static int phytium_pcie_dma_resume_early(struct device *dev)
{
	struct phytium_pcie_dma_dev *pdma = dev_get_drvdata(dev);
	int ret = 0;
	u32 i;

	for (i = 0; i < pdma->nr_chans; i++) {
		struct phytium_pcie_dma_chan *chan = &pdma->chans[i];
		int err;

		guard(spinlock_irqsave)(&chan->vc.lock);
		err = phytium_pcie_dma_hw_stop(chan);
		if (err) {
			chan->hw_stuck = true;
			chan->faulted = true;
			if (!ret)
				ret = err;
		}
		chan->suspended = false;
		if (!chan->active && phytium_pcie_dma_start_next(chan))
			hrtimer_start(&chan->poll_timer,
				      ns_to_ktime(PHYTIUM_PCIE_DMA_POLL_FIRST_NS),
				      HRTIMER_MODE_REL_PINNED_SOFT);
	}

	return ret;
}

static const struct dev_pm_ops phytium_pcie_dma_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(phytium_pcie_dma_suspend_late,
				 phytium_pcie_dma_resume_early)
};

static const struct of_device_id phytium_pcie_dma_of_match[] = {
	{ .compatible = "phytium,pe2204-pcie-dma" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_pcie_dma_of_match);

static struct platform_driver phytium_pcie_dma_driver = {
	.probe = phytium_pcie_dma_probe,
	.remove = phytium_pcie_dma_remove,
	.shutdown = phytium_pcie_dma_shutdown,
	.driver = {
		.name = "phytium-pcie-dma",
		.pm = pm_sleep_ptr(&phytium_pcie_dma_pm_ops),
		.of_match_table = phytium_pcie_dma_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(phytium_pcie_dma_driver);

MODULE_DESCRIPTION("Phytium PE2204 PCIe controller built-in DMA engine driver");
MODULE_LICENSE("GPL");
