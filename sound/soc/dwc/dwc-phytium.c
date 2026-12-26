// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 DesignWare I2S clock and BDL PCM extension
 *
 * Copyright (c) 2020-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/lockdep.h>
#include <linux/math64.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/spinlock.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include "local.h"

/* Phytium PE2204 master clock divider registers (I2S Region 0) */
#define PHYTIUM_I2S_FRAC_DIV	0x0c00
#define  FRAC_DIV_INT_MASK	GENMASK(23, 16)
#define  FRAC_DIV_FRAC_MASK	GENMASK(15, 0)
#define  PHYTIUM_I2S_FRAC_SCALE	10000
#define PHYTIUM_I2S_EVEN_DIV	0x0c04
#define  PHYTIUM_I2S_EVEN_DIV_16 15

#define DW_I2S_CCR_24BIT	0x08
#define DW_I2S_CCR_32BIT	0x10

/* BDL DMA registers (Region 1: ch 0 = RX capture, ch 1 = TX playback) */
#define DMA_CTL			0x0000
#define  DMA_CTL_EN		BIT(0)
#define DMA_CHAL_CONFG0		0x0004
#define  DMA_CHAL1_SEL_EN	BIT(15)
#define  DMA_CHAL1_SEL_MASK	GENMASK(14, 8)
#define  DMA_CHAL0_SEL_EN	BIT(7)
#define  DMA_CHAL0_SEL_MASK	GENMASK(6, 0)
#define  DMA_CHAL_CONFG0_DEF	(DMA_CHAL1_SEL_EN | \
				 FIELD_PREP(DMA_CHAL1_SEL_MASK, 0) | \
				 DMA_CHAL0_SEL_EN | \
				 FIELD_PREP(DMA_CHAL0_SEL_MASK, 1))
#define DMA_STS			0x0008
#define DMA_MASK_INT		0x000c
#define  DMA_MASK_INT_GLOBAL	BIT(31)
#define DMA_BDLPU(x)		(0x40 * (x) + 0x0040)
#define DMA_BDLPL(x)		(0x40 * (x) + 0x0044)
#define DMA_CHALX_DEV_ADDR(x)	(0x40 * (x) + 0x0048)
#define DMA_CHALX_LVI(x)	(0x40 * (x) + 0x004c)
#define DMA_LPIB(x)		(0x40 * (x) + 0x0050)
#define DMA_CHALX_CBL(x)	(0x40 * (x) + 0x0054)
#define DMA_CHALX_CTL(x)	(0x40 * (x) + 0x0058)
#define  DMA_CHALX_CTL_EN	BIT(0)
#define  DMA_CHALX_CTL_RST	BIT(1)
#define  DMA_CHALX_CTL_CAPTURE	BIT(2)
#define DMA_CHALX_DSIZE(x)	(0x40 * (x) + 0x0064)
#define  DMA_CHALX_DSIZE_TX_MASK GENMASK(1, 0)
#define  DMA_CHALX_DSIZE_RX_MASK GENMASK(3, 2)
#define  DMA_CHALX_DSIZE_S32	0
#define  DMA_CHALX_DSIZE_S16	2
#define DMA_CHALX_DLENTH(x)	(0x40 * (x) + 0x0068)

#define DMA_CH_CAPTURE		0
#define DMA_CH_PLAYBACK		1
#define DMA_STS_CAPTURE		BIT(0)
#define DMA_STS_PLAYBACK	BIT(8)

#define BDL_SIZE		4096
#define BDL_ENTRY_SIZE		(4 * sizeof(__le32))
#define BDL_ENTRY_IOC		BIT(0)
#define BDL_BUF_ALIGN		128
#define MAX_BDL_ENTRIES		(BDL_SIZE / BDL_ENTRY_SIZE)

struct dw_phytium_stream {
	struct snd_pcm_substream *substream;
	__le32 *bdl_cpu;
	dma_addr_t bdl_dma;
	unsigned int bufsize;
	unsigned int period_bytes;
	unsigned int frags;
	unsigned int format_val;
	bool running;
};

struct dw_phytium_bdl {
	void __iomem *regs_db;
	int irq;
	bool i2s_dp;
	spinlock_t lock; /* protects BDL DMA registers and stream state */
	struct dw_phytium_stream streams[SNDRV_PCM_STREAM_LAST + 1];
};

static irqreturn_t dw_phytium_bdl_interrupt(int irq, void *dev_id)
{
	struct dw_phytium_bdl *bdl = dev_id;
	struct snd_pcm_substream *pb_sub = NULL, *cap_sub = NULL;
	u32 status;

	scoped_guard(spinlock, &bdl->lock) {
		status = readl(bdl->regs_db + DMA_STS) &
			 (DMA_STS_PLAYBACK | DMA_STS_CAPTURE);
		if (!status)
			return IRQ_NONE;

		writel(status, bdl->regs_db + DMA_STS);
		readl(bdl->regs_db + DMA_STS);

		if ((status & DMA_STS_PLAYBACK) &&
		    bdl->streams[SNDRV_PCM_STREAM_PLAYBACK].running)
			pb_sub = bdl->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;

		if ((status & DMA_STS_CAPTURE) &&
		    bdl->streams[SNDRV_PCM_STREAM_CAPTURE].running)
			cap_sub = bdl->streams[SNDRV_PCM_STREAM_CAPTURE].substream;
	}

	if (pb_sub)
		snd_pcm_period_elapsed(pb_sub);
	if (cap_sub)
		snd_pcm_period_elapsed(cap_sub);

	return IRQ_HANDLED;
}

int dw_phytium_i2s_clk_cfg(struct i2s_clk_config_data *config)
{
	struct dw_i2s_dev *dev = container_of(config, struct dw_i2s_dev, config);
	unsigned long clk_base = clk_get_rate(dev->clk);
	u32 slot_bits = (dev->ccr == DW_I2S_CCR_32BIT) ? 32 :
			(dev->ccr == DW_I2S_CCR_24BIT) ? 24 : 16;
	u32 mclk = config->sample_rate * slot_bits * 16;
	u64 denom, fix, rem, point;

	if (!clk_base || !mclk)
		return -EINVAL;

	denom = (u64)mclk * 2;
	fix = div64_u64_rem(clk_base, denom, &rem);
	point = DIV_ROUND_CLOSEST_ULL(rem * PHYTIUM_I2S_FRAC_SCALE, denom);
	if (point == PHYTIUM_I2S_FRAC_SCALE) {
		fix++;
		point = 0;
	}
	if (fix > FIELD_MAX(FRAC_DIV_INT_MASK))
		return -EINVAL;

	writel(FIELD_PREP(FRAC_DIV_INT_MASK, fix) |
	       FIELD_PREP(FRAC_DIV_FRAC_MASK, point),
	       dev->i2s_base + PHYTIUM_I2S_FRAC_DIV);
	writel(PHYTIUM_I2S_EVEN_DIV_16, dev->i2s_base + PHYTIUM_I2S_EVEN_DIV);

	return 0;
}

static const struct snd_pcm_hardware dw_phytium_pcm_hardware = {
	.info			= SNDRV_PCM_INFO_INTERLEAVED |
				  SNDRV_PCM_INFO_MMAP |
				  SNDRV_PCM_INFO_MMAP_VALID |
				  SNDRV_PCM_INFO_PAUSE |
				  SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.rates			= SNDRV_PCM_RATE_8000_192000,
	.rate_min		= 8000,
	.rate_max		= 192000,
	.formats		= SNDRV_PCM_FMTBIT_S16_LE |
				  SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
	.channels_min		= 2,
	.channels_max		= 8,
	.buffer_bytes_max	= 4096 * 16,
	.period_bytes_min	= 1024,
	.period_bytes_max	= 4096 * 4,
	.periods_min		= 2,
	.periods_max		= 16,
	.fifo_size		= 16,
};

static int dw_phytium_pcm_open(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	struct dw_phytium_bdl *bdl = dev->bdl_priv;
	struct dw_phytium_stream *st = &bdl->streams[substream->stream];
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &dw_phytium_pcm_hardware);
	ret = snd_pcm_hw_constraint_integer(runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					 BDL_BUF_ALIGN);
	if (ret < 0)
		return ret;

	scoped_guard(spinlock_irqsave, &bdl->lock) {
		st->running = false;
		st->substream = substream;
	}
	runtime->private_data = st;

	return 0;
}

static int dw_phytium_pcm_close(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	struct dw_phytium_bdl *bdl = dev->bdl_priv;
	struct dw_phytium_stream *st = substream->runtime->private_data;

	scoped_guard(spinlock_irqsave, &bdl->lock) {
		st->running = false;
		st->substream = NULL;
	}
	synchronize_irq(bdl->irq);

	return 0;
}

static int dw_phytium_pcm_new(struct snd_soc_component *component,
			      struct snd_soc_pcm_runtime *rtd)
{
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	size_t size = dw_phytium_pcm_hardware.buffer_bytes_max;

	return snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV_SG,
					      dev->dev, size, size);
}

static int dw_phytium_pcm_hw_params(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *hw_params)
{
	struct dw_phytium_stream *st = substream->runtime->private_data;

	st->bufsize = 0;
	st->period_bytes = 0;

	switch (params_format(hw_params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		st->format_val = DMA_CHALX_DSIZE_S16;
		return 0;
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S32_LE:
		st->format_val = DMA_CHALX_DSIZE_S32;
		return 0;
	default:
		return -EINVAL;
	}
}

static void dw_phytium_reset_channel(struct dw_i2s_dev *dev,
				     struct dw_phytium_bdl *bdl, bool is_pb)
{
	int ch = is_pb ? DMA_CH_PLAYBACK : DMA_CH_CAPTURE;
	u32 sts_bit = is_pb ? DMA_STS_PLAYBACK : DMA_STS_CAPTURE;
	u32 ctl = is_pb ? 0 : DMA_CHALX_CTL_CAPTURE;
	u32 val;
	int ret;

	lockdep_assert_held(&bdl->lock);

	writel(ctl, bdl->regs_db + DMA_CHALX_CTL(ch));
	ret = readl_poll_timeout_atomic(bdl->regs_db + DMA_CHALX_CTL(ch),
					val, !(val & DMA_CHALX_CTL_EN),
					1, 100);
	if (ret)
		dev_warn_ratelimited(dev->dev, "BDL ch%d disable timeout\n",
				     ch);
	writel(DMA_CHALX_CTL_RST, bdl->regs_db + DMA_CHALX_CTL(ch));
	writel(ctl, bdl->regs_db + DMA_CHALX_CTL(ch));
	writel(sts_bit, bdl->regs_db + DMA_STS);
}

static int dw_phytium_setup_periods(struct dw_phytium_stream *st,
				    unsigned int bufsize,
				    unsigned int period_bytes)
{
	struct snd_pcm_substream *substream = st->substream;
	struct snd_dma_buffer *dmab = snd_pcm_get_dma_buf(substream);
	unsigned int periods = bufsize / period_bytes;
	__le32 *bdl = st->bdl_cpu;
	int i, ofs = 0;

	st->frags = 0;

	for (i = 0; i < periods; i++) {
		int size = period_bytes;

		while (size > 0) {
			dma_addr_t addr;
			int chunk;

			if (st->frags >= MAX_BDL_ENTRIES)
				return -EINVAL;

			addr = snd_sgbuf_get_addr(dmab, ofs);
			chunk = snd_sgbuf_get_chunk_size(dmab, ofs, size);

			bdl[0] = cpu_to_le32(lower_32_bits(addr));
			bdl[1] = cpu_to_le32(upper_32_bits(addr));
			bdl[2] = cpu_to_le32(chunk);
			size -= chunk;
			bdl[3] = size ? 0 : cpu_to_le32(BDL_ENTRY_IOC);

			bdl += 4;
			st->frags++;
			ofs += chunk;
		}
	}

	return 0;
}

static int dw_phytium_pcm_prepare(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	struct dw_phytium_bdl *bdl = dev->bdl_priv;
	struct dw_phytium_stream *st = substream->runtime->private_data;
	unsigned int bufsize = snd_pcm_lib_buffer_bytes(substream);
	unsigned int period_bytes = snd_pcm_lib_period_bytes(substream);
	bool is_pb = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	int ch = is_pb ? DMA_CH_PLAYBACK : DMA_CH_CAPTURE;
	dma_addr_t dev_addr = is_pb ? dev->play_dma_data.dt.addr :
				      dev->capture_dma_data.dt.addr;
	u32 mask;
	int ret;

	if (bufsize != st->bufsize || period_bytes != st->period_bytes) {
		ret = dw_phytium_setup_periods(st, bufsize, period_bytes);
		if (ret)
			return ret;
		st->bufsize = bufsize;
		st->period_bytes = period_bytes;
	}

	guard(spinlock_irqsave)(&bdl->lock);
	dw_phytium_reset_channel(dev, bdl, is_pb);
	writel(DMA_CHAL_CONFG0_DEF, bdl->regs_db + DMA_CHAL_CONFG0);
	mask = readl(bdl->regs_db + DMA_MASK_INT) |
	       DMA_MASK_INT_GLOBAL | BIT(ch);
	writel(mask, bdl->regs_db + DMA_MASK_INT);
	writel(lower_32_bits(st->bdl_dma), bdl->regs_db + DMA_BDLPL(ch));
	writel(upper_32_bits(st->bdl_dma), bdl->regs_db + DMA_BDLPU(ch));
	writel(lower_32_bits(dev_addr), bdl->regs_db + DMA_CHALX_DEV_ADDR(ch));
	writel(st->bufsize, bdl->regs_db + DMA_CHALX_CBL(ch));
	writel(st->frags - 1, bdl->regs_db + DMA_CHALX_LVI(ch));
	writel(is_pb ? FIELD_PREP(DMA_CHALX_DSIZE_TX_MASK, st->format_val) :
		       FIELD_PREP(DMA_CHALX_DSIZE_RX_MASK, st->format_val),
	       bdl->regs_db + DMA_CHALX_DSIZE(ch));
	writel(0, bdl->regs_db + DMA_CHALX_DLENTH(ch));

	return 0;
}

static int dw_phytium_pcm_trigger(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream, int cmd)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	struct dw_phytium_bdl *bdl = dev->bdl_priv;
	struct dw_phytium_stream *st = substream->runtime->private_data;
	bool is_pb = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	int ch = is_pb ? DMA_CH_PLAYBACK : DMA_CH_CAPTURE;
	u32 ctl = is_pb ? 0 : DMA_CHALX_CTL_CAPTURE;
	bool start;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
	case SNDRV_PCM_TRIGGER_RESUME:
		start = true;
		break;
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_STOP:
		start = false;
		break;
	default:
		return -EINVAL;
	}

	guard(spinlock_irqsave)(&bdl->lock);
	writel(ctl | (start ? DMA_CHALX_CTL_EN : 0),
	       bdl->regs_db + DMA_CHALX_CTL(ch));
	st->running = start;
	if (bdl->streams[SNDRV_PCM_STREAM_PLAYBACK].running ||
	    bdl->streams[SNDRV_PCM_STREAM_CAPTURE].running)
		writel(DMA_CTL_EN, bdl->regs_db + DMA_CTL);
	else
		writel(0, bdl->regs_db + DMA_CTL);

	return 0;
}

static int dw_phytium_pcm_hw_free(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	struct dw_phytium_bdl *bdl = dev->bdl_priv;
	struct dw_phytium_stream *st = substream->runtime->private_data;
	bool is_pb = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	int ch = is_pb ? DMA_CH_PLAYBACK : DMA_CH_CAPTURE;

	scoped_guard(spinlock_irqsave, &bdl->lock) {
		u32 mask = readl(bdl->regs_db + DMA_MASK_INT) & ~BIT(ch);

		if (!(mask & (BIT(DMA_CH_CAPTURE) | BIT(DMA_CH_PLAYBACK))))
			mask = 0;
		writel(mask, bdl->regs_db + DMA_MASK_INT);
		dw_phytium_reset_channel(dev, bdl, is_pb);
		writel(0, bdl->regs_db + DMA_BDLPL(ch));
		writel(0, bdl->regs_db + DMA_BDLPU(ch));
	}

	st->bufsize = 0;
	st->period_bytes = 0;
	return 0;
}

static snd_pcm_uframes_t dw_phytium_pcm_pointer(struct snd_soc_component *component,
						struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct dw_i2s_dev *dev = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	struct dw_phytium_bdl *bdl = dev->bdl_priv;
	int ch = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) ?
		 DMA_CH_PLAYBACK : DMA_CH_CAPTURE;
	u32 pos = readl(bdl->regs_db + DMA_LPIB(ch));
	snd_pcm_uframes_t frames = bytes_to_frames(substream->runtime, pos);

	return frames >= substream->runtime->buffer_size ? 0 : frames;
}

static int dw_phytium_pcm_suspend(struct snd_soc_component *component)
{
	struct dw_i2s_dev *dev = snd_soc_component_get_drvdata(component);
	struct dw_phytium_bdl *bdl = dev->bdl_priv;

	guard(spinlock_irqsave)(&bdl->lock);
	writel(0, bdl->regs_db + DMA_MASK_INT);
	writel(0, bdl->regs_db + DMA_CTL);
	return 0;
}

static const struct snd_soc_component_driver dw_phytium_pcm_component = {
	.name		= "dw-phytium-pcm",
	.debugfs_prefix	= "pcm",
	.suspend	= dw_phytium_pcm_suspend,
	.pcm_new	= dw_phytium_pcm_new,
	.open		= dw_phytium_pcm_open,
	.close		= dw_phytium_pcm_close,
	.hw_params	= dw_phytium_pcm_hw_params,
	.hw_free	= dw_phytium_pcm_hw_free,
	.prepare	= dw_phytium_pcm_prepare,
	.trigger	= dw_phytium_pcm_trigger,
	.pointer	= dw_phytium_pcm_pointer,
};

static void dw_phytium_bdl_stop_action(void *data)
{
	struct dw_phytium_bdl *bdl = data;

	writel(0, bdl->regs_db + DMA_MASK_INT);
	writel(0, bdl->regs_db + DMA_CTL);
}

int dw_phytium_i2s_init(struct dw_i2s_dev *dev)
{
	struct platform_device *pdev = to_platform_device(dev->dev);
	struct dw_phytium_bdl *bdl;
	u32 status;
	int i, ret;

	bdl = devm_kzalloc_obj(dev->dev, *bdl);
	if (!bdl)
		return -ENOMEM;

	spin_lock_init(&bdl->lock);

	bdl->regs_db = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(bdl->regs_db))
		return PTR_ERR(bdl->regs_db);

	bdl->irq = platform_get_irq(pdev, 0);
	if (bdl->irq < 0)
		return bdl->irq;

	bdl->i2s_dp = device_property_read_bool(dev->dev, "phytium,dp");

	ret = dma_set_mask_and_coherent(dev->dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;

	for (i = 0; i <= SNDRV_PCM_STREAM_LAST; i++) {
		if (bdl->i2s_dp && i == SNDRV_PCM_STREAM_CAPTURE)
			continue;
		bdl->streams[i].bdl_cpu =
			dmam_alloc_coherent(dev->dev, BDL_SIZE,
					    &bdl->streams[i].bdl_dma,
					    GFP_KERNEL);
		if (!bdl->streams[i].bdl_cpu)
			return -ENOMEM;
	}

	writel(0, bdl->regs_db + DMA_MASK_INT);
	writel(0, bdl->regs_db + DMA_CTL);
	status = readl(bdl->regs_db + DMA_STS);
	if (status & (DMA_STS_CAPTURE | DMA_STS_PLAYBACK))
		writel(status & (DMA_STS_CAPTURE | DMA_STS_PLAYBACK),
		       bdl->regs_db + DMA_STS);

	ret = devm_request_irq(dev->dev, bdl->irq, dw_phytium_bdl_interrupt,
			       0, dev_name(dev->dev), bdl);
	if (ret)
		return dev_err_probe(dev->dev, ret, "failed to request irq\n");

	ret = devm_add_action_or_reset(dev->dev, dw_phytium_bdl_stop_action,
				       bdl);
	if (ret)
		return ret;

	dev->use_bdl = true;
	dev->bdl_priv = bdl;
	return 0;
}

void dw_phytium_configure_dai(struct dw_i2s_dev *dev,
			      struct snd_soc_dai_driver *dw_i2s_dai)
{
	struct dw_phytium_bdl *bdl = dev->bdl_priv;

	dw_i2s_dai->symmetric_rate = 1;
	dw_i2s_dai->symmetric_sample_bits = 1;
	if (bdl->i2s_dp) {
		dw_i2s_dai->playback.channels_max = 2;
		dw_i2s_dai->playback.formats &= ~SNDRV_PCM_FMTBIT_S32_LE;
		memset(&dw_i2s_dai->capture, 0, sizeof(dw_i2s_dai->capture));
	}
}

bool dw_phytium_hw_params(struct dw_i2s_dev *dev,
			  struct i2s_clk_config_data *config)
{
	if (dev->mclk_rate == config->sample_rate * 512)
		dev->ccr = DW_I2S_CCR_32BIT;
	else if (dev->mclk_rate == config->sample_rate * 384 &&
		 config->data_width <= 24)
		dev->ccr = DW_I2S_CCR_24BIT;

	return dev->active > 0;
}

int dw_phytium_pcm_register(struct platform_device *pdev)
{
	return devm_snd_soc_register_component(&pdev->dev,
					       &dw_phytium_pcm_component,
					       NULL, 0);
}
