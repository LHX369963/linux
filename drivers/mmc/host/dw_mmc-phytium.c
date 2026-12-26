// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 specific extensions for Synopsys DW-MSHC driver
 *
 * Copyright (c) 2021-2026 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/crc7.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/reboot.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "../core/bus.h"
#include "../core/core.h"
#include "../core/mmc_ops.h"
#include "dw_mmc.h"
#include "dw_mmc-pltfm.h"

#define PHYTIUM_SDMMC_CKSTS		0x058
#define  PHYTIUM_SDMMC_CKSTS_READY	BIT(0)

#define PHYTIUM_SDMMC_CTRL_DRV_SHIFT	BIT(3)
#define PHYTIUM_SDMMC_CTRL_START_BIT	BIT(9)
#define PHYTIUM_SDMMC_CTRL_CRC_SERIAL	BIT(10)
#define PHYTIUM_DDR_REG_HALF_START_BIT	BIT(0)

#define PHYTIUM_CLKDIV_DIV_MASK		GENMASK(7, 0)
#define PHYTIUM_CLKDIV_DRV_MASK		GENMASK(15, 8)
#define PHYTIUM_CLKDIV_SAMPLE_MASK	GENMASK(23, 16)

#define PHYTIUM_UHS_EXT_CLK_ENA		BIT(1)
#define PHYTIUM_UHS_EXT_DIV_MASK	GENMASK(14, 8)
#define PHYTIUM_UHS_EXT_DIV_HS		1
#define PHYTIUM_UHS_EXT_DIV_MID		3
#define PHYTIUM_UHS_EXT_DIV_INIT	5

#define PHYTIUM_MMCSD0_BASE		0x28000000
#define PHYTIUM_SDMMC_FULL_CLK_DIV	0x114
#define PHYTIUM_FULL_CLK_DIV_MASK	GENMASK(15, 0)
#define PHYTIUM_CARD_RD_THR_128		SDMMC_SET_THLD(128, SDMMC_CARD_RD_THR_EN)

#define PHYTIUM_STATUS_FIFO_EMPTY	BIT(2)
#define PHYTIUM_IDSTS_BUSY_MASK		GENMASK(21, 17)
#define PHYTIUM_IDMAC_INT_CLR		(SDMMC_IDMAC_INT_AI | \
					 SDMMC_IDMAC_INT_NI | \
					 SDMMC_IDMAC_INT_CES | \
					 SDMMC_IDMAC_INT_DU | \
					 SDMMC_IDMAC_INT_FBE | \
					 SDMMC_IDMAC_INT_RI | \
					 SDMMC_IDMAC_INT_TI)
#define PHYTIUM_POLL_TIMEOUT_US		20000
#define PHYTIUM_DMA_DRAIN_TIMEOUT_US	2000

struct dw_mci_phytium_ctx {
	u32 ctrl;
	u32 pwren;
	u32 clkdiv;
	u32 clkena;
	u32 full_clk_div;
	u32 tmout;
	u32 ctype;
	u32 blksiz;
	u32 bytcnt;
	u32 fifoth;
	u32 cdthrctl;
	u32 uhs_reg;
	u32 uhs_reg_ext;
	u32 ddr_reg;
	u32 enable_shift;
	u32 rst_n;
	u32 bmod;
	u32 intmask;
	u32 idinten;
};

struct phytium_sd0;

struct dw_mci_phytium_priv {
	unsigned long ciu_rate;
	u32 uhs_ext;
	bool v3_sd0;
	bool emmc_active;
	struct phytium_sd0 *sd0;
};

static void dw_mci_phytium_send_cmd_upd_clk(struct dw_mci *host)
{
	u32 val;

	mci_writel(host, CMDARG, 0);
	wmb(); /* Ensure CMDARG is visible before starting CIU clock update */
	mci_writel(host, CMD, SDMMC_CMD_START | SDMMC_CMD_UPD_CLK);
	if (readl_relaxed_poll_timeout_atomic(host->regs + SDMMC_CMD, val,
					      !(val & SDMMC_CMD_START),
					      1, PHYTIUM_POLL_TIMEOUT_US))
		dev_warn_ratelimited(host->dev,
				     "CIU clock update command timed out\n");
}

static int dw_mci_phytium_set_uhs_ext(struct dw_mci *host, u32 uhs_ext)
{
	struct dw_mci_phytium_priv *priv = host->priv;
	u32 val;
	int ret;

	if (priv->uhs_ext == uhs_ext)
		return 0;

	mci_writel(host, CLKENA, 0);
	if (mci_readl(host, UHS_REG_EXT) & PHYTIUM_UHS_EXT_CLK_ENA)
		dw_mci_phytium_send_cmd_upd_clk(host);

	priv->uhs_ext = 0;
	mci_writel(host, UHS_REG_EXT, 0);
	mci_writel(host, UHS_REG_EXT, uhs_ext);

	ret = readl_relaxed_poll_timeout_atomic(host->regs + PHYTIUM_SDMMC_CKSTS,
						val,
						val & PHYTIUM_SDMMC_CKSTS_READY,
						1, PHYTIUM_POLL_TIMEOUT_US);
	if (ret) {
		dev_err(host->dev, "CIU external clock divider timed out\n");
		return ret;
	}

	priv->uhs_ext = uhs_ext;
	host->bus_hz = priv->ciu_rate /
		       (FIELD_GET(PHYTIUM_UHS_EXT_DIV_MASK, uhs_ext) + 1);
	host->current_speed = 0;

	return 0;
}

static u32 dw_mci_phytium_prepare_clkdiv(struct dw_mci *host, u32 div)
{
	u32 sample = 0, drv = 0, ctrl;

	div = min_t(u32, div, PHYTIUM_CLKDIV_DIV_MASK);
	if (div > 2) {
		sample = div / 2 + 1;
		drv = sample - 1;
	} else if (div == 2) {
		sample = 1;
		drv = 0;
	}

	ctrl = mci_readl(host, CTRL);
	if (!drv &&
	    (host->timing == MMC_TIMING_MMC_DDR52 ||
	     host->timing == MMC_TIMING_MMC_HS400 ||
	     host->timing == MMC_TIMING_UHS_DDR50))
		ctrl |= PHYTIUM_SDMMC_CTRL_CRC_SERIAL |
			PHYTIUM_SDMMC_CTRL_DRV_SHIFT;
	else
		ctrl &= ~(PHYTIUM_SDMMC_CTRL_CRC_SERIAL |
			  PHYTIUM_SDMMC_CTRL_DRV_SHIFT);
	mci_writel(host, CTRL, ctrl);

	if (div >= 2)
		writel_relaxed((2 * div) & PHYTIUM_FULL_CLK_DIV_MASK,
			       host->regs + PHYTIUM_SDMMC_FULL_CLK_DIV);

	return FIELD_PREP(PHYTIUM_CLKDIV_SAMPLE_MASK, sample) |
	       FIELD_PREP(PHYTIUM_CLKDIV_DRV_MASK, drv) | div;
}

static void dw_mci_phytium_set_ios(struct dw_mci *host, struct mmc_ios *ios)
{
	u32 uhs_ext, ctrl;

	if (!ios->clock)
		return;

	if (ios->clock >= 25000000)
		uhs_ext = FIELD_PREP(PHYTIUM_UHS_EXT_DIV_MASK,
				     PHYTIUM_UHS_EXT_DIV_HS) |
			  PHYTIUM_UHS_EXT_CLK_ENA;
	else if (ios->clock <= 600000)
		uhs_ext = FIELD_PREP(PHYTIUM_UHS_EXT_DIV_MASK,
				     PHYTIUM_UHS_EXT_DIV_INIT) |
			  PHYTIUM_UHS_EXT_CLK_ENA;
	else
		uhs_ext = FIELD_PREP(PHYTIUM_UHS_EXT_DIV_MASK,
				     PHYTIUM_UHS_EXT_DIV_MID) |
			  PHYTIUM_UHS_EXT_CLK_ENA;

	if (dw_mci_phytium_set_uhs_ext(host, uhs_ext))
		return;

	if (ios->clock >= 50000000)
		set_bit(DW_MMC_CARD_NO_USE_HOLD, &host->flags);
	else
		clear_bit(DW_MMC_CARD_NO_USE_HOLD, &host->flags);

	ctrl = mci_readl(host, CTRL);
	if (ios->timing == MMC_TIMING_MMC_DDR52 ||
	    ios->timing == MMC_TIMING_MMC_HS400 ||
	    ios->timing == MMC_TIMING_UHS_DDR50) {
		ctrl |= PHYTIUM_SDMMC_CTRL_START_BIT;
		mci_writel(host, DDR_REG,
			   mci_readl(host, DDR_REG) &
			   ~PHYTIUM_DDR_REG_HALF_START_BIT);
	} else {
		ctrl &= ~PHYTIUM_SDMMC_CTRL_START_BIT;
	}
	mci_writel(host, CTRL, ctrl);
}

static bool dw_mci_phytium_rx_dma_idle(struct dw_mci *host)
{
	return (mci_readl(host, STATUS) & PHYTIUM_STATUS_FIFO_EMPTY) &&
	       !(mci_readl(host, IDSTS64) & PHYTIUM_IDSTS_BUSY_MASK);
}

static void dw_mci_phytium_save_ctx(struct dw_mci *host,
				    struct dw_mci_phytium_ctx *ctx)
{
	ctx->ctrl = mci_readl(host, CTRL);
	ctx->pwren = mci_readl(host, PWREN);
	ctx->clkdiv = mci_readl(host, CLKDIV);
	ctx->clkena = mci_readl(host, CLKENA);
	ctx->full_clk_div = readl_relaxed(host->regs +
					  PHYTIUM_SDMMC_FULL_CLK_DIV);
	ctx->tmout = mci_readl(host, TMOUT);
	ctx->ctype = mci_readl(host, CTYPE);
	ctx->blksiz = mci_readl(host, BLKSIZ);
	ctx->bytcnt = mci_readl(host, BYTCNT);
	ctx->fifoth = mci_readl(host, FIFOTH);
	ctx->cdthrctl = mci_readl(host, CDTHRCTL);
	ctx->uhs_reg = mci_readl(host, UHS_REG);
	ctx->uhs_reg_ext = mci_readl(host, UHS_REG_EXT);
	ctx->ddr_reg = mci_readl(host, DDR_REG);
	ctx->enable_shift = mci_readl(host, ENABLE_SHIFT);
	ctx->rst_n = mci_readl(host, RST_N);
	ctx->bmod = mci_readl(host, BMOD);
	scoped_guard(spinlock_irqsave, &host->irq_lock)
		ctx->intmask = mci_readl(host, INTMASK);
	ctx->idinten = mci_readl(host, IDINTEN64);
}

static void dw_mci_phytium_restore_ctx(struct dw_mci *host,
				       const struct dw_mci_phytium_ctx *ctx)
{
	u32 val;

	mci_writel(host, PWREN, ctx->pwren);
	mci_writel(host, UHS_REG_EXT, 0);
	mci_writel(host, UHS_REG_EXT, ctx->uhs_reg_ext);
	if ((ctx->uhs_reg_ext & PHYTIUM_UHS_EXT_CLK_ENA) &&
	    readl_relaxed_poll_timeout_atomic(host->regs + PHYTIUM_SDMMC_CKSTS,
					      val,
					      val & PHYTIUM_SDMMC_CKSTS_READY,
					      1, PHYTIUM_POLL_TIMEOUT_US))
		dev_warn_ratelimited(host->dev,
				     "CIU external clock divider timed out on recovery\n");

	mci_writel(host, CLKENA, ctx->clkena & ~SDMMC_CLKEN_ENABLE);
	dw_mci_phytium_send_cmd_upd_clk(host);
	mci_writel(host, CLKDIV, ctx->clkdiv);
	writel_relaxed(ctx->full_clk_div,
		       host->regs + PHYTIUM_SDMMC_FULL_CLK_DIV);
	mci_writel(host, CLKENA, ctx->clkena);
	dw_mci_phytium_send_cmd_upd_clk(host);

	mci_writel(host, TMOUT, ctx->tmout);
	mci_writel(host, CTYPE, ctx->ctype);
	mci_writel(host, BLKSIZ, ctx->blksiz);
	mci_writel(host, BYTCNT, ctx->bytcnt);
	mci_writel(host, FIFOTH, ctx->fifoth);
	mci_writel(host, CDTHRCTL, ctx->cdthrctl);
	mci_writel(host, UHS_REG, ctx->uhs_reg);
	mci_writel(host, DDR_REG, ctx->ddr_reg);
	mci_writel(host, ENABLE_SHIFT, ctx->enable_shift);
	mci_writel(host, RST_N, ctx->rst_n);
	mci_writel(host, BMOD,
		   ctx->bmod & ~(SDMMC_IDMAC_SWRESET | SDMMC_IDMAC_ENABLE));
	mci_writel(host, RINTSTS, 0xffffffff);
	mci_writel(host, IDSTS64, PHYTIUM_IDMAC_INT_CLR);
	mci_writel(host, IDINTEN64, ctx->idinten);
	scoped_guard(spinlock_irqsave, &host->irq_lock)
		mci_writel(host, INTMASK, ctx->intmask);
	mci_writel(host, CTRL,
		   ctx->ctrl & ~(SDMMC_CTRL_RESET | SDMMC_CTRL_FIFO_RESET |
				 SDMMC_CTRL_DMA_RESET | SDMMC_CTRL_DMA_ENABLE));
	wmb(); /* Ensure interrupt masks and enable are visible after reset */
}

static bool dw_mci_phytium_recover(struct dw_mci *host)
{
	struct dw_mci_phytium_ctx ctx;
	u32 val;

	if (!host->rstc)
		return false;

	dw_mci_phytium_save_ctx(host, &ctx);

	val = (mci_readl(host, CTRL) & ~SDMMC_CTRL_FIFO_RESET) |
	      SDMMC_CTRL_DMA_RESET;
	mci_writel(host, CTRL, val);

	if (readl_relaxed_poll_timeout_atomic(host->regs + SDMMC_IDSTS64, val,
					      !(val & PHYTIUM_IDSTS_BUSY_MASK),
					      1, PHYTIUM_POLL_TIMEOUT_US)) {
		dev_err_ratelimited(host->dev,
				    "IDMAC busy during recovery: 0x%08x\n",
				    val);
		return false;
	}

	if (reset_control_assert(host->rstc))
		return false;
	udelay(2);
	if (reset_control_deassert(host->rstc))
		return false;

	dw_mci_phytium_restore_ctx(host, &ctx);
	return true;
}

static void dw_mci_phytium_prepare_dma(struct dw_mci *host,
				       struct mmc_data *data,
				       unsigned int sg_len)
{
	const struct mmc_command *cmd;

	mci_writel(host, CDTHRCTL, PHYTIUM_CARD_RD_THR_128);
	if (!data || !data->mrq)
		return;

	cmd = data->mrq->cmd;
	if ((data->flags & MMC_DATA_WRITE) && cmd &&
	    (cmd->opcode == MMC_WRITE_BLOCK ||
	     cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK)) {
		u32 status = mci_readl(host, STATUS);

		if (!(status & PHYTIUM_STATUS_FIFO_EMPTY) ||
		    SDMMC_GET_FCNT(status)) {
			dev_warn_ratelimited(host->dev,
					     "SD0 write recover status=0x%08x\n",
					     status);
			dw_mci_phytium_recover(host);
		}
	}
}

static void dw_mci_phytium_complete_dma_read(struct dw_mci *host,
					     struct mmc_data *data)
{
	bool idle;
	int ret;

	if (!data || !(data->flags & MMC_DATA_READ) ||
	    (data->error && data->error != -EINPROGRESS))
		return;

	ret = read_poll_timeout_atomic(dw_mci_phytium_rx_dma_idle, idle, idle,
				       1, PHYTIUM_DMA_DRAIN_TIMEOUT_US, false,
				       host);
	if (ret) {
		dev_warn_ratelimited(host->dev,
				     "RX DMA drain timed out\n");
		data->error = -ETIMEDOUT;
		return;
	}
	dma_rmb(); /* Order DMA buffer visibility after completion polling */
}

static bool dw_mci_phytium_is_emmc(struct dw_mci *host)
{
	return !device_property_read_bool(host->dev, "no-mmc");
}

static void dw_mci_phytium_hw_reset(struct dw_mci *host)
{
	if (!dw_mci_phytium_is_emmc(host))
		return;

	mci_writel(host, RST_N, 0);
	usleep_range(10, 20);
	mci_writel(host, RST_N, SDMMC_RST_HWACTIVE);
	usleep_range(200, 300);
}

static int dw_mci_phytium_init(struct dw_mci *host)
{
	struct dw_mci_phytium_priv *priv;
	u32 init_uhs_ext;

	priv = devm_kzalloc_obj(host->dev, *priv);
	if (!priv)
		return -ENOMEM;

	if (IS_ERR(host->biu_clk))
		host->biu_clk = NULL;
	if (IS_ERR(host->ciu_clk))
		host->ciu_clk = NULL;

	priv->ciu_rate = clk_get_rate(host->ciu_clk);
	priv->v3_sd0 = host->phy_regs == PHYTIUM_MMCSD0_BASE &&
		       of_machine_is_compatible("phytium,pe2204-phytiumpi-v3");
	if (!priv->ciu_rate)
		priv->ciu_rate = host->bus_hz;

	host->priv = priv;
	host->data_addr_override = DATA_240A_OFFSET;
	host->use_dma = TRANS_MODE_IDMAC;
	host->dma_64bit_address = 1;
	host->minimum_speed = DIV_ROUND_UP(priv->ciu_rate,
					   (PHYTIUM_UHS_EXT_DIV_INIT + 1) * 2 *
					   PHYTIUM_CLKDIV_DIV_MASK);
	host->fifo_depth = 512;
	host->dma_threshold = 512;
	host->fifoth_val = SDMMC_SET_FIFOTH(0x2, 0x7, 0x100);

	mci_writel(host, PWREN, 1);
	mci_writel(host, FIFOTH, host->fifoth_val);
	mci_writel(host, CDTHRCTL, PHYTIUM_CARD_RD_THR_128);
	mci_writel(host, RST_N,
		   dw_mci_phytium_is_emmc(host) ? SDMMC_RST_HWACTIVE : 0);

	init_uhs_ext = FIELD_PREP(PHYTIUM_UHS_EXT_DIV_MASK,
				  PHYTIUM_UHS_EXT_DIV_INIT) |
		       PHYTIUM_UHS_EXT_CLK_ENA;
	return dw_mci_phytium_set_uhs_ext(host, init_uhs_ext);
}

static int dw_mci_phytium_runtime_resume(struct device *dev)
{
	struct dw_mci *host = dev_get_drvdata(dev);
	struct dw_mci_phytium_priv *priv = host->priv;
	u32 uhs_ext;
	int ret;

	ret = clk_prepare_enable(host->biu_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(host->ciu_clk);
	if (ret) {
		clk_disable_unprepare(host->biu_clk);
		return ret;
	}

	mci_writel(host, PWREN, 1);
	mci_writel(host, FIFOTH, host->fifoth_val);
	mci_writel(host, CDTHRCTL, PHYTIUM_CARD_RD_THR_128);
	mci_writel(host, RST_N,
		   (dw_mci_phytium_is_emmc(host) || priv->emmc_active) ?
		   SDMMC_RST_HWACTIVE : 0);

	uhs_ext = priv->uhs_ext ?:
		  (FIELD_PREP(PHYTIUM_UHS_EXT_DIV_MASK,
			      PHYTIUM_UHS_EXT_DIV_INIT) |
		   PHYTIUM_UHS_EXT_CLK_ENA);
	priv->uhs_ext = 0;
	ret = dw_mci_phytium_set_uhs_ext(host, uhs_ext);
	if (!ret)
		ret = dw_mci_runtime_resume(dev);

	clk_disable_unprepare(host->ciu_clk);
	clk_disable_unprepare(host->biu_clk);
	return ret;
}

static const struct dw_mci_drv_data phytium_drv_data = {
	.common_caps		= MMC_CAP_CMD23,
	.init			= dw_mci_phytium_init,
	.set_ios		= dw_mci_phytium_set_ios,
	.hw_reset		= dw_mci_phytium_hw_reset,
	.prepare_clkdiv		= dw_mci_phytium_prepare_clkdiv,
	.recover		= dw_mci_phytium_recover,
	.prepare_dma		= dw_mci_phytium_prepare_dma,
	.complete_dma_read	= dw_mci_phytium_complete_dma_read,
	.no_fifo_reset		= true,
	.fixed_fifoth		= true,
	.idmac_no_dma_enable	= true,
	.idmac_clear_own	= true,
	.data_width_32		= true,
};

static const struct of_device_id dw_mci_phytium_match[] = {
	{
		.compatible = "phytium,pe2204-dw-mshc",
		.data = &phytium_drv_data,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, dw_mci_phytium_match);

#if IS_ENABLED(CONFIG_BLOCK) && IS_BUILTIN(CONFIG_MMC_DW_PHYTIUM)
/*
 * On the V3, the SD socket and soldered eMMC share SD0. After the primary
 * SD card reaches high-speed 4-bit mode, identify the soldered eMMC and
 * expose it as a blk-mq disk. All card selection changes are serialized
 * with the primary SD queue via mmc_claim_host().
 */
struct phytium_sd0 {
	struct dw_mci *host;
	struct mmc_card *card;
	struct blk_mq_tag_set tag_set;
	struct gendisk *disk;
	struct scatterlist *sg;
	struct delayed_work probe_work;
	struct notifier_block reboot_nb;
	unsigned int retries;
	unsigned int clock;
	unsigned char bus_width;
	unsigned char timing;
	bool probe_done;
	bool quiesced;
};

static int phytium_sd0_req(struct mmc_card *card, u32 opcode, u32 arg,
			   struct scatterlist *sg, unsigned int sg_len,
			   unsigned int blocks, bool write)
{
	struct mmc_command sbc = {
		.opcode = MMC_SET_BLOCK_COUNT,
		.arg = blocks,
		.flags = MMC_RSP_R1 | MMC_CMD_AC,
	};
	struct mmc_command cmd = {
		.opcode = opcode,
		.arg = arg,
		.flags = MMC_RSP_R1 | MMC_CMD_ADTC,
	};
	struct mmc_data data = {
		.blksz = SECTOR_SIZE,
		.blocks = blocks,
		.flags = write ? MMC_DATA_WRITE : MMC_DATA_READ,
		.timeout_ns = 3 * NSEC_PER_SEC,
		.sg = sg,
		.sg_len = sg_len,
	};
	struct mmc_request mrq = {
		.sbc = blocks > 1 ? &sbc : NULL,
		.cmd = &cmd,
		.data = &data,
	};
	u32 status;
	int ret;

	mmc_wait_for_req(card->host, &mrq);
	if (blocks > 1 && (sbc.error || cmd.error || data.error)) {
		struct mmc_command abort = {
			.opcode = MMC_STOP_TRANSMISSION,
			.flags = (write ? MMC_RSP_R1B : MMC_RSP_R1) | MMC_CMD_AC,
		};

		mmc_wait_for_cmd(card->host, &abort, 0);
	}
	/* Even a failed write can leave DAT0 busy. Wait before reselecting SD. */
	if (write) {
		ret = mmc_poll_for_busy(card, 3000, false, MMC_BUSY_IO);
		if (ret) {
			dev_err_ratelimited(card->host->parent,
					    "SD0 op %u busy timeout: %d\n",
					    opcode, ret);
			return ret;
		}
		ret = mmc_send_status(card, &status);
		if (ret) {
			dev_err_ratelimited(card->host->parent,
					    "SD0 op %u send_status failed: %d\n",
					    opcode, ret);
			return ret;
		}
		if (!mmc_ready_for_data(status) || R1_STATUS(status)) {
			dev_err_ratelimited(card->host->parent,
					    "SD0 op %u bad status: 0x%08x\n",
					    opcode, status);
			return -EIO;
		}
	}
	if (sbc.error || cmd.error || data.error) {
		ret = sbc.error ?: (cmd.error ?: data.error);
		dev_err_ratelimited(card->host->parent,
				    "SD0 op %u arg=0x%08x (%u blks) err sbc=%d cmd=%d data=%d resp=0x%08x\n",
				    opcode, arg, blocks, sbc.error, cmd.error,
				    data.error, cmd.resp[0]);
		return ret;
	}
	if (R1_STATUS(cmd.resp[0]) || data.bytes_xfered != blocks * SECTOR_SIZE) {
		dev_err_ratelimited(card->host->parent,
				    "SD0 op %u (%u blks) resp=0x%08x xfer=%u\n",
				    opcode, blocks, cmd.resp[0],
				    data.bytes_xfered);
		return -EIO;
	}

	return 0;
}

static bool phytium_sd0_cmd_quirk(u32 opcode, u32 arg)
{
	u8 frame[5];

	if ((arg & 0x7f) != 0x50)
		return false;

	frame[0] = 0x40 | opcode;
	put_unaligned_be32(arg, &frame[1]);
	return (crc7_be(0, frame, sizeof(frame)) | 1) == 0xf7;
}

static int phytium_sd0_io(struct mmc_card *card, u32 arg,
			  struct scatterlist *sg, unsigned int sg_len,
			  unsigned int blocks, bool write)
{
	u32 single_op = write ? MMC_WRITE_BLOCK : MMC_READ_SINGLE_BLOCK;
	u32 multi_op = write ? MMC_WRITE_MULTIPLE_BLOCK :
			       MMC_READ_MULTIPLE_BLOCK;
	u32 opcode = blocks > 1 ? multi_op : single_op;
	struct scatterlist first_sg;
	int ret;

	/*
	 * On the shared SD0 bus, multi-block commands whose trailing 15 bits
	 * match 0x50f7 (arg[6:0] == 0x50, CRC7+stop == 0xf7) trigger a bus
	 * RCRC collision (resp 0x7e06). Split off the leading sector so
	 * neither the single-block command nor arg + 1 hits that pattern.
	 */
	if (blocks > 1 && phytium_sd0_cmd_quirk(opcode, arg)) {
		sg_init_table(&first_sg, 1);
		sg_set_page(&first_sg, sg_page(&sg[0]), SECTOR_SIZE,
			    sg[0].offset);
		ret = phytium_sd0_req(card, single_op, arg, &first_sg, 1, 1,
				      write);
		if (ret)
			return ret;

		if (sg[0].length == SECTOR_SIZE) {
			sg++;
			sg_len--;
		} else {
			sg[0].offset += SECTOR_SIZE;
			sg[0].length -= SECTOR_SIZE;
		}
		blocks--;
		arg++;
		opcode = blocks > 1 ? multi_op : single_op;
	}

	return phytium_sd0_req(card, opcode, arg, sg, sg_len, blocks, write);
}

static void phytium_sd0_set_bus(struct dw_mci *host, unsigned int clock,
				unsigned char bus_width, unsigned char timing)
{
	struct mmc_host *mmc = host->mmc;

	mmc->ios.clock = clock;
	mmc->ios.bus_width = bus_width;
	mmc->ios.timing = timing;
	mmc->ops->set_ios(mmc, &mmc->ios);
}

static int phytium_sd0_try_mode(struct phytium_sd0 *sd0, u8 *buf,
				unsigned int blocks, unsigned int clock,
				u8 ext_width, unsigned char bus_width,
				unsigned char timing)
{
	struct dw_mci *host = sd0->host;
	struct mmc_card *card = sd0->card;
	struct scatterlist sg;
	int ret;

	phytium_sd0_set_bus(host, host->mmc->f_init, MMC_BUS_WIDTH_1,
			    MMC_TIMING_LEGACY);
	ret = mmc_switch(card, EXT_CSD_CMD_SET_NORMAL, EXT_CSD_BUS_WIDTH,
			 ext_width, 500);
	if (ret)
		return ret;

	phytium_sd0_set_bus(host, clock, bus_width, timing);
	sg_init_one(&sg, buf, blocks * SECTOR_SIZE);
	if (phytium_sd0_req(card, MMC_READ_MULTIPLE_BLOCK,
			    0, &sg, 1, blocks, false))
		return -EIO;
	dev_info(host->dev, "SD0 eMMC %u-bit %u MHz verified\n",
		 bus_width == MMC_BUS_WIDTH_8 ? 8 : 4, clock / 1000000);
	return 0;
}

static int phytium_sd0_identify(struct phytium_sd0 *sd0,
				const struct mmc_ios *saved)
{
	/*
	 * Use 25 MHz on the shared SD0 stub for wide setup/hold margin;
	 * 8-bit @ 25 MHz matches 4-bit @ 50 MHz throughput with 2x eye width.
	 */
	static const struct {
		unsigned int clock;
		u8 ext_width;
		unsigned char bus_width;
		unsigned char timing;
	} modes[] = {
		{ 25000000, EXT_CSD_BUS_WIDTH_8, MMC_BUS_WIDTH_8, MMC_TIMING_MMC_HS },
		{ 25000000, EXT_CSD_BUS_WIDTH_4, MMC_BUS_WIDTH_4, MMC_TIMING_MMC_HS },
	};
	u8 *buf __free(kfree) = NULL;
	const unsigned int tune_blocks = 8;
	struct dw_mci *host = sd0->host;
	struct mmc_card *card = sd0->card;
	struct mmc_host *mmc = host->mmc;
	struct scatterlist sg;
	u32 ocr, sectors;
	int ret;

	/* CMD0 would reset the SD card as well. Release only the eMMC. */
	((struct dw_mci_phytium_priv *)host->priv)->emmc_active = true;
	mci_writel(host, RST_N, SDMMC_RST_HWACTIVE);
	usleep_range(2000, 3000);
	ret = mmc_send_op_cond(mmc, BIT(30) | (mmc->ocr_avail & 0xff8000), &ocr);
	if (ret)
		return ret;
	if (!(ocr & BIT(30)))
		return -EOPNOTSUPP;
	ret = mmc_send_cid(mmc, card->raw_cid);
	if (ret)
		return ret;
	card->rca = mmc->card->rca == 1 ? 2 : 1;
	ret = mmc_set_relative_addr(card);
	if (ret)
		return ret;
	ret = mmc_send_csd(card, card->raw_csd);
	if (ret)
		return ret;
	card->csd.mmca_vsn = FIELD_GET(GENMASK(29, 26), card->raw_csd[0]);
	if (!mmc_card_can_ext_csd(card))
		return -EOPNOTSUPP;

	ret = mmc_select_card(card);
	if (ret)
		return ret;
	buf = kmalloc(tune_blocks * SECTOR_SIZE, GFP_NOIO);
	if (!buf)
		return -ENOMEM;
	sg_init_one(&sg, buf, SECTOR_SIZE);
	ret = phytium_sd0_req(card, MMC_SEND_EXT_CSD, 0, &sg, 1, 1, false);
	if (ret)
		return ret;
	sectors = get_unaligned_le32(buf + EXT_CSD_SEC_CNT);
	if (!sectors || buf[EXT_CSD_DATA_SECTOR_SIZE] ||
	    !(buf[EXT_CSD_CARD_TYPE] & EXT_CSD_CARD_TYPE_HS_52) ||
	    (buf[EXT_CSD_PART_CONFIG] & EXT_CSD_PART_CONFIG_ACC_MASK))
		return -EOPNOTSUPP;
	card->ext_csd.cache_ctrl = buf[EXT_CSD_CACHE_CTRL];

	ret = mmc_switch(card, EXT_CSD_CMD_SET_NORMAL, EXT_CSD_HS_TIMING,
			 EXT_CSD_TIMING_HS, 500);
	if (ret)
		return ret;

	ret = -EIO;
	for (unsigned int i = 0; i < ARRAY_SIZE(modes); i++) {
		unsigned int clk = min(modes[i].clock, saved->clock);

		ret = phytium_sd0_try_mode(sd0, buf, tune_blocks, clk,
					   modes[i].ext_width,
					   modes[i].bus_width,
					   modes[i].timing);
		if (!ret) {
			sd0->clock = clk;
			sd0->bus_width = modes[i].bus_width;
			sd0->timing = modes[i].timing;
			break;
		}
	}
	if (ret)
		return ret;

	ret = mmc_deselect_cards(mmc);
	if (!ret)
		card->ext_csd.sectors = sectors;
	return ret;
}

static bool phytium_sd0_available(struct mmc_host *mmc)
{
	return mmc->card && mmc_card_sd(mmc->card) &&
	       mmc->ios.bus_width == MMC_BUS_WIDTH_4 &&
	       mmc->ios.timing == MMC_TIMING_SD_HS &&
	       mmc->ios.clock && mmc->ios.clock <= 50000000;
}

static blk_status_t phytium_sd0_exec(struct phytium_sd0 *sd0,
				     struct request *req)
{
	struct mmc_card *card = sd0->card;
	struct mmc_host *mmc = card->host;
	struct dw_mci *host = sd0->host;
	unsigned int saved_clock;
	bool switch_bus;
	enum req_op op = req_op(req);
	bool write = op == REQ_OP_WRITE;
	unsigned int blocks = 0;
	int sg_len = 0, ret = 0, restore;

	if (op == REQ_OP_FLUSH) {
		if (!(card->ext_csd.cache_ctrl & 1))
			return BLK_STS_OK;
	} else if (op == REQ_OP_READ || op == REQ_OP_WRITE) {
		blocks = blk_rq_sectors(req);
		if (!blocks)
			return BLK_STS_OK;
		sg_init_table(sd0->sg, mmc->max_segs);
		sg_len = blk_rq_map_sg(req, sd0->sg);
		if (sg_len <= 0)
			return BLK_STS_IOERR;
	} else {
		return BLK_STS_NOTSUPP;
	}

	mmc_claim_host(mmc);
	if (!((struct dw_mci_phytium_priv *)host->priv)->emmc_active ||
	    !phytium_sd0_available(mmc) || card->rca == mmc->card->rca) {
		mmc_release_host(mmc);
		return BLK_STS_IOERR;
	}
	saved_clock = mmc->ios.clock;
	switch_bus = sd0->clock != saved_clock ||
		     sd0->bus_width != MMC_BUS_WIDTH_4;
	/*
	 * Deselect the active card under its own timing before changing
	 * bus timing/width, so the outgoing card never misses CMD7.
	 */
	ret = mmc_deselect_cards(mmc);
	if (ret) {
		dev_err_ratelimited(host->dev, "SD0 deselect SD failed: %d\n",
				    ret);
		mmc_release_host(mmc);
		return BLK_STS_IOERR;
	}
	if (switch_bus)
		phytium_sd0_set_bus(host, sd0->clock, sd0->bus_width,
				    sd0->timing);
	ret = mmc_select_card(card);
	if (ret)
		dev_err_ratelimited(host->dev, "SD0 select eMMC failed: %d\n",
				    ret);
	if (!ret && op != REQ_OP_FLUSH)
		ret = phytium_sd0_io(card, blk_rq_pos(req),
				     sd0->sg, sg_len, blocks, write);
	if (!ret && (op == REQ_OP_FLUSH || (write && (req->cmd_flags & REQ_FUA))) &&
	    (card->ext_csd.cache_ctrl & 1)) {
		ret = mmc_switch(card, EXT_CSD_CMD_SET_NORMAL,
				 EXT_CSD_FLUSH_CACHE, 1, 30000);
		if (ret)
			dev_err_ratelimited(host->dev,
					    "SD0 flush cache failed: %d\n",
					    ret);
	}
	mmc_deselect_cards(mmc);
	if (switch_bus)
		phytium_sd0_set_bus(host, saved_clock, MMC_BUS_WIDTH_4,
				    MMC_TIMING_SD_HS);
	restore = mmc_select_card(mmc->card);
	if (restore) {
		dev_err_ratelimited(host->dev, "SD0 restore SD failed: %d\n",
				    restore);
		ret = restore;
	}
	mmc_release_host(mmc);

	return ret ? BLK_STS_IOERR : BLK_STS_OK;
}

static blk_status_t phytium_sd0_queue_rq(struct blk_mq_hw_ctx *hctx,
					 const struct blk_mq_queue_data *bd)
{
	struct phytium_sd0 *sd0 = hctx->queue->queuedata;
	struct request *req = bd->rq;
	blk_status_t status;

	blk_mq_start_request(req);
	status = phytium_sd0_exec(sd0, req);
	blk_mq_end_request(req, status);
	return BLK_STS_OK;
}

static const struct blk_mq_ops phytium_sd0_mq_ops = {
	.queue_rq = phytium_sd0_queue_rq,
};

static const struct block_device_operations phytium_sd0_bops = {
	.owner = THIS_MODULE,
};

static int phytium_sd0_reinit(struct phytium_sd0 *sd0)
{
	struct dw_mci *host = sd0->host;
	struct dw_mci_phytium_priv *priv = host->priv;
	struct mmc_host *mmc = host->mmc;
	struct mmc_ios saved = mmc->ios;
	int ret, restore;

	ret = mmc_deselect_cards(mmc);
	if (!ret) {
		phytium_sd0_set_bus(host, mmc->f_init, MMC_BUS_WIDTH_1,
				    MMC_TIMING_LEGACY);
		ret = phytium_sd0_identify(sd0, &saved);
	}
	if (ret) {
		mmc_deselect_cards(mmc);
		priv->emmc_active = false;
		mci_writel(host, RST_N, 0);
	}
	mmc->ios = saved;
	host->current_speed = 0;
	mmc->ops->set_ios(mmc, &mmc->ios);
	restore = mmc_select_card(mmc->card);
	if (ret || restore) {
		dev_err(host->dev,
			"SD0 eMMC init failed: %d (SD restore %d)\n",
			ret, restore);
		return ret ?: restore;
	}

	return 0;
}

static void phytium_sd0_probe_work(struct work_struct *work)
{
	struct phytium_sd0 *sd0 = container_of(work, struct phytium_sd0,
					       probe_work.work);
	struct dw_mci *host = sd0->host;
	struct mmc_host *mmc = host->mmc;
	struct mmc_card *card = sd0->card;
	struct queue_limits lim = {};
	struct gendisk *disk;
	int ret;

	mmc_claim_host(mmc);
	if (!phytium_sd0_available(mmc)) {
		mmc_release_host(mmc);
		if (++sd0->retries < 50)
			schedule_delayed_work(&sd0->probe_work,
					      msecs_to_jiffies(200));
		else
			sd0->probe_done = true;
		return;
	}

	ret = phytium_sd0_reinit(sd0);
	mmc_release_host(mmc);

	sd0->probe_done = true;
	if (ret)
		return;

	sd0->sg = kcalloc(mmc->max_segs, sizeof(*sd0->sg), GFP_KERNEL);
	if (!sd0->sg)
		goto err_reset;

	sd0->tag_set.ops = &phytium_sd0_mq_ops;
	sd0->tag_set.nr_hw_queues = 1;
	sd0->tag_set.queue_depth = 1;
	sd0->tag_set.numa_node = NUMA_NO_NODE;
	sd0->tag_set.flags = BLK_MQ_F_BLOCKING;
	sd0->tag_set.driver_data = sd0;
	ret = blk_mq_alloc_tag_set(&sd0->tag_set);
	if (ret)
		goto err_sg;

	lim.logical_block_size = SECTOR_SIZE;
	lim.physical_block_size = SECTOR_SIZE;
	lim.max_hw_sectors = min_t(unsigned int, mmc->max_blk_count,
				   mmc->max_req_size >> SECTOR_SHIFT);
	lim.max_segments = mmc->max_segs;
	lim.max_segment_size = round_down(mmc->max_seg_size, SECTOR_SIZE);
	if (card->ext_csd.cache_ctrl & 1)
		lim.features = BLK_FEAT_WRITE_CACHE | BLK_FEAT_FUA;

	disk = blk_mq_alloc_disk(&sd0->tag_set, &lim, sd0);
	if (IS_ERR(disk))
		goto err_tag_set;

	strscpy(disk->disk_name, "emmc0", DISK_NAME_LEN);
	disk->fops = &phytium_sd0_bops;
	disk->private_data = sd0;
	set_capacity(disk, card->ext_csd.sectors);

	ret = device_add_disk(host->dev, disk, NULL);
	if (ret) {
		put_disk(disk);
		goto err_tag_set;
	}

	sd0->disk = disk;
	dev_info(host->dev,
		 "SD0 eMMC %s: RCA %04x, %u sectors (%u-bit %u MHz)\n",
		 disk->disk_name, card->rca, card->ext_csd.sectors,
		 sd0->bus_width == MMC_BUS_WIDTH_8 ? 8 : 4,
		 sd0->clock / 1000000);
	return;

err_tag_set:
	blk_mq_free_tag_set(&sd0->tag_set);
err_sg:
	kfree(sd0->sg);
	sd0->sg = NULL;
err_reset:
	mmc_claim_host(mmc);
	((struct dw_mci_phytium_priv *)host->priv)->emmc_active = false;
	mci_writel(host, RST_N, 0);
	mmc_release_host(mmc);
}

static void phytium_sd0_flush_cache(struct phytium_sd0 *sd0)
{
	struct dw_mci *host = sd0->host;
	struct dw_mci_phytium_priv *priv = host->priv;
	struct mmc_host *mmc = host->mmc;
	unsigned int saved_clock;
	bool switch_bus;

	if (!priv->emmc_active || !(sd0->card->ext_csd.cache_ctrl & 1) ||
	    !phytium_sd0_available(mmc) || sd0->card->rca == mmc->card->rca)
		return;

	saved_clock = mmc->ios.clock;
	switch_bus = sd0->clock != saved_clock ||
		     sd0->bus_width != MMC_BUS_WIDTH_4;

	if (mmc_deselect_cards(mmc))
		return;
	if (switch_bus)
		phytium_sd0_set_bus(host, sd0->clock, sd0->bus_width,
				    sd0->timing);
	if (!mmc_select_card(sd0->card))
		mmc_switch(sd0->card, EXT_CSD_CMD_SET_NORMAL,
			   EXT_CSD_FLUSH_CACHE, 1, 30000);
	mmc_deselect_cards(mmc);
	if (switch_bus)
		phytium_sd0_set_bus(host, saved_clock, MMC_BUS_WIDTH_4,
				    MMC_TIMING_SD_HS);
	mmc_select_card(mmc->card);
}

static void phytium_sd0_quiesce(struct dw_mci *host)
{
	struct dw_mci_phytium_priv *priv = host->priv;
	struct phytium_sd0 *sd0 = priv->sd0;
	struct mmc_host *mmc = host->mmc;

	if (!sd0)
		return;

	cancel_delayed_work_sync(&sd0->probe_work);
	if (sd0->disk && !sd0->quiesced) {
		blk_mq_quiesce_queue(sd0->disk->queue);
		sd0->quiesced = true;
	}

	mmc_claim_host(mmc);
	phytium_sd0_flush_cache(sd0);
	priv->emmc_active = false;
	mci_writel(host, RST_N, 0);
	mmc_release_host(mmc);
}

static void phytium_sd0_resume(struct dw_mci *host)
{
	struct dw_mci_phytium_priv *priv = host->priv;
	struct phytium_sd0 *sd0 = priv->sd0;
	struct mmc_host *mmc = host->mmc;

	if (!sd0)
		return;

	if (!sd0->disk) {
		if (!sd0->probe_done)
			schedule_delayed_work(&sd0->probe_work,
					      msecs_to_jiffies(200));
		return;
	}

	mmc_claim_host(mmc);
	if (phytium_sd0_available(mmc))
		phytium_sd0_reinit(sd0);
	mmc_release_host(mmc);

	if (sd0->quiesced) {
		blk_mq_unquiesce_queue(sd0->disk->queue);
		sd0->quiesced = false;
	}
}

static int phytium_sd0_reboot_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct phytium_sd0 *sd0 = container_of(nb, struct phytium_sd0,
					       reboot_nb);

	phytium_sd0_quiesce(sd0->host);
	return NOTIFY_DONE;
}

static void phytium_sd0_unregister(struct dw_mci *host)
{
	struct dw_mci_phytium_priv *priv = host->priv;
	struct phytium_sd0 *sd0 = priv->sd0;
	struct mmc_host *mmc = host->mmc;

	if (!sd0)
		return;

	unregister_reboot_notifier(&sd0->reboot_nb);
	priv->sd0 = NULL;
	cancel_delayed_work_sync(&sd0->probe_work);
	if (sd0->disk) {
		if (sd0->quiesced) {
			blk_mq_unquiesce_queue(sd0->disk->queue);
			sd0->quiesced = false;
		}
		del_gendisk(sd0->disk);
		put_disk(sd0->disk);
	}
	if (sd0->tag_set.tags)
		blk_mq_free_tag_set(&sd0->tag_set);
	kfree(sd0->sg);

	mmc_claim_host(mmc);
	phytium_sd0_flush_cache(sd0);
	priv->emmc_active = false;
	mci_writel(host, RST_N, 0);
	mmc_release_host(mmc);

	put_device(&sd0->card->dev);
}

static void phytium_sd0_register(struct dw_mci *host)
{
	struct dw_mci_phytium_priv *priv = host->priv;
	struct mmc_host *mmc = host->mmc;
	struct phytium_sd0 *sd0;

	if (!priv->v3_sd0 || !(mmc->caps2 & MMC_CAP2_NO_MMC))
		return;

	sd0 = devm_kzalloc_obj(host->dev, *sd0);
	if (!sd0)
		return;

	sd0->card = mmc_alloc_card(mmc, NULL);
	if (IS_ERR(sd0->card))
		return;

	sd0->host = host;
	sd0->card->type = MMC_TYPE_MMC;
	INIT_DELAYED_WORK(&sd0->probe_work, phytium_sd0_probe_work);
	sd0->reboot_nb.notifier_call = phytium_sd0_reboot_notify;
	priv->sd0 = sd0;
	register_reboot_notifier(&sd0->reboot_nb);
	schedule_delayed_work(&sd0->probe_work, msecs_to_jiffies(200));
}
#else
static inline void phytium_sd0_quiesce(struct dw_mci *host) { }
static inline void phytium_sd0_resume(struct dw_mci *host) { }
static inline void phytium_sd0_unregister(struct dw_mci *host) { }
static inline void phytium_sd0_register(struct dw_mci *host) { }
#endif

static int dw_mci_phytium_pm_prepare(struct device *dev)
{
	phytium_sd0_quiesce(dev_get_drvdata(dev));
	return 0;
}

static void dw_mci_phytium_pm_complete(struct device *dev)
{
	phytium_sd0_resume(dev_get_drvdata(dev));
}

static const struct dev_pm_ops dw_mci_phytium_pmops = {
	.prepare = pm_sleep_ptr(dw_mci_phytium_pm_prepare),
	.complete = pm_sleep_ptr(dw_mci_phytium_pm_complete),
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(dw_mci_runtime_suspend, dw_mci_phytium_runtime_resume,
		       NULL)
};

static int dw_mci_phytium_probe(struct platform_device *pdev)
{
	int ret;

	ret = dw_mci_pltfm_register(pdev, &phytium_drv_data);
	if (!ret)
		phytium_sd0_register(platform_get_drvdata(pdev));
	return ret;
}

static void dw_mci_phytium_remove(struct platform_device *pdev)
{
	struct dw_mci *host = platform_get_drvdata(pdev);

	if (host)
		phytium_sd0_unregister(host);
	dw_mci_pltfm_remove(pdev);
}

static void dw_mci_phytium_shutdown(struct platform_device *pdev)
{
	struct dw_mci *host = platform_get_drvdata(pdev);

	if (host)
		phytium_sd0_quiesce(host);
}

static struct platform_driver dw_mci_phytium_driver = {
	.probe		= dw_mci_phytium_probe,
	.remove		= dw_mci_phytium_remove,
	.shutdown	= dw_mci_phytium_shutdown,
	.driver		= {
		.name		= "dwmmc_phytium",
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table	= dw_mci_phytium_match,
		.pm		= pm_ptr(&dw_mci_phytium_pmops),
	},
};
module_platform_driver(dw_mci_phytium_driver);

MODULE_DESCRIPTION("Phytium PE2204 Specific DW-MSHC Driver Extension");
MODULE_AUTHOR("Cheng Quan <chengquan@phytium.com.cn>");
MODULE_LICENSE("GPL");
