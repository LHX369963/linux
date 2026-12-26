// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 DisplayPort PHY, AUX, link training, audio, and DRM bridge
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bitrev.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gcd.h>
#include <linux/iopoll.h>
#include <linux/math64.h>

#include <drm/display/drm_dp.h>
#include <drm/display/drm_dp_helper.h>
#include <drm/display/drm_hdmi_audio_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include <sound/asoundef.h>
#include <sound/hdmi-codec.h>

#include "phytium_dc.h"

/* PE2204 exposes a single DisplayPort lane per port up to HBR2 (5.4 Gbps). */
#define PE2204_DP_LANE_COUNT			1
#define PE2204_DP_RATE_RBR			162000
#define PE2204_DP_RATE_HBR			270000
#define PE2204_DP_RATE_HBR2			540000
/* DC_HSYNC pulse width is fixed to 30 when DP_USER_DATA_CONTROL_0 is default */
#define PE2204_DP_HSYNC_FIXED_WIDTH		30

/* Register block offsets relative to DC MMIO base (0x32000000) */
#define DP_PORT_BASE(port)			(0x4000 + 0x1000 * (port))
#define PHY_ACCESS_BASE(port)			(0x6000 + 0x1000 * (port))
#define PHY_PORT_BASE(port)			(0x100000 * (port))

/* Indirect PHY access registers (offset from PHY_ACCESS_BASE(port)) */
#define PHY_ACCESS_ADDR				0x0000
#define PHY_WRITE_DATA				0x0004
#define PHY_READ_DATA				0x0008
#define PHY_ACCESS_CTRL				0x000c
#define PHY_ACCESS_WRITE			BIT(0)
#define PHY_ACCESS_READ				BIT(1)

/* Per-port DisplayPort controller registers (manual 5.9.5) */
#define DP_LINK_BW_SET_REG			0x0000
#define DP_LANE_COUNT_SET_REG			0x0004
#define DP_ENHANCED_FRAME_EN			0x0008
#define DP_TRAINING_PATTERN_SET_REG		0x000c
#define DP_SCRAMBLING_DISABLE			0x0014

#define DP_TRANSMITTER_OUTPUT_ENABLE		0x0080
#define DP_MAIN_STREAM_ENABLE			0x0084
#define DP_SECONDARY_STREAM_ENABLE		0x0088
#define DP_SECONDARY_DATA_WINDOW		0x008c
#define DP_SOFT_RESET				0x0090
#define DP_LINK_SOFT_RESET			BIT(0)
#define DP_INPUT_SOURCE_ENABLE			0x0094
#define DP_FORCE_SCRAMBLER_RESET		0x00c0
#define DP_USER_DATA_CONTROL_0			0x00c8
#define DP_USER_DATA_FIFO_DEFAULT		0x20042004U

#define DP_AUX_COMMAND				0x0100
#define DP_AUX_BYTE_COUNT_MASK			GENMASK(3, 0)
#define DP_AUX_CMD_MASK				GENMASK(11, 8)
#define DP_AUX_ADDR_ONLY			BIT(12)
#define DP_AUX_WRITE_FIFO			0x0104
#define DP_AUX_ADDRESS				0x0108
#define DP_AUX_CLOCK_DIVIDER			0x010c
#define DP_AUX_CLK_DIV_100MHZ			100

#define DP_SINK_HPD_STATE			0x0128
#define DP_HPD_CONNECTED			BIT(0)
#define DP_INTERRUPT_STATE			0x0130
#define DP_AUX_REPLY_TIMEOUT			BIT(3)
#define DP_AUX_REPLY_DATA			0x0134
#define DP_AUX_REPLY_CODE			0x0138
#define DP_INTERRUPT_STATUS			0x0140
#define DP_INT_HPD_EVENT			BIT(0)
#define DP_INT_HPD_IRQ				BIT(1)
#define DP_INTERRUPT_MASK			0x0144
#define DP_INT_MASK_NON_HPD			GENMASK(6, 2)
#define DP_INT_MASK_ALL				(DP_INT_HPD_EVENT | \
						 DP_INT_HPD_IRQ | \
						 DP_INT_MASK_NON_HPD)
#define DP_AUX_REPLY_DATA_COUNT			0x0148
#define DP_AUX_STATUS				0x014c
#define DP_AUX_REPLY_RECEIVED			BIT(0)
#define DP_AUX_REPLY_IN_PROGRESS		BIT(1)
#define DP_AUX_REQ_IN_PROGRESS			BIT(2)
#define DP_AUX_REPLY_ERROR			BIT(3)

#define DP_MAIN_STREAM_HTOTAL			0x0180
#define DP_MAIN_STREAM_VTOTAL			0x0184
#define DP_MAIN_STREAM_POLARITY			0x0188
#define DP_POL_HSYNC_LOW			BIT(0)
#define DP_POL_VSYNC_LOW			BIT(1)
#define DP_MAIN_STREAM_HSWIDTH			0x018c
#define DP_MAIN_STREAM_VSWIDTH			0x0190
#define DP_MAIN_STREAM_HRES			0x0194
#define DP_MAIN_STREAM_VRES			0x0198
#define DP_MAIN_STREAM_HSTART			0x019c
#define DP_MAIN_STREAM_VSTART			0x01a0
#define DP_MAIN_STREAM_MISC0			0x01a4
#define DP_MISC0_SYNC_CLK			BIT(0)
#define DP_MISC0_BPC_MASK			GENMASK(7, 5)
#define DP_MISC0_BPC_6				0
#define DP_MISC0_BPC_8				1
#define DP_MISC0_BPC_10				2
#define DP_MAIN_STREAM_MISC1			0x01a8
#define DP_MAIN_MVID				0x01ac
#define DP_TRANSFER_UNIT_CONFIG_SRC_0		0x01b0
#define DP_TU_SIZE_MASK				GENMASK(6, 0)
#define DP_TU_SYM_MASK				GENMASK(23, 16)
#define DP_TU_FRAC_MASK				GENMASK(27, 24)
#define DP_TU_SIZE_DEFAULT			64
#define DP_MAIN_NVID				0x01b4
#define DP_USER_DATA_COUNT			0x01bc
#define DP_USER_SYNC_POLARITY			0x01c4
#define DP_USER_POL_HSYNC_HIGH			BIT(0)
#define DP_USER_POL_VSYNC_HIGH			BIT(1)
#define DP_USER_POL_DE_HIGH			BIT(2)
#define DP_USER_POL_ODDEVEN_HIGH		BIT(3)
/* Undocumented PE2204 DP controller extension registers */
#define DP_EDP_CRC_ENABLE			0x01d0
#define DP_SUPPORT_EDP_1_4			BIT(1)

/* DP secondary-stream audio registers (manual 5.9.5) */
#define DP_SEC_AUDIO_ENABLE			0x0300
#define DP_SEC_AUDIO_EN				BIT(0)
#define DP_SEC_AUDIO_MUTE			BIT(1)
#define DP_SEC_INPUT_SELECT			0x0304
#define DP_SEC_INPUT_I2S			0
#define DP_SEC_CHANNEL_COUNT			0x0308
#define DP_SEC_CHANNEL_COUNT_MASK		GENMASK(2, 0)
#define DP_SEC_DIRECT_CLKDIV			0x030c
#define DP_SEC_APB_CLOCK_HZ			48000000
#define DP_SEC_MAUD				0x0318
#define DP_SEC_NAUD				0x031c
#define DP_SEC_AUDIO_CLOCK_MODE			0x0320
#define DP_SEC_CLOCK_MODE_SYNC			BIT(0)
#define DP_SEC_CS_SOURCE_FORMAT			0x0340
#define DP_SEC_CS_CATEGORY_CODE			0x0344
#define DP_SEC_CS_CAT_GENERAL			0xb5
#define DP_SEC_CS_LENGTH_ORIG_FREQ		0x0348
#define DP_SEC_CS_WORD_LEN_MASK			GENMASK(7, 4)
#define DP_SEC_CS_FREQ_CLOCK_ACCURACY		0x034c
#define DP_SEC_CS_SAMPLE_FREQ_MASK		GENMASK(7, 4)
#define DP_SEC_AUDIO_CHANNEL_MAP		0x035c
#define DP_SEC_AUDIO_CHANNEL_MAP_DEFAULT	0x87654321U

/* Undocumented PE2204 DP controller reset register (clears HPD edge latches) */
#define DP_CTRL_RESET				0x0850

/* PE2204 DP PHY core and wrapper registers */
#define PE2204_PHY_PLL0_VCOCAL_CTRL		0x00208
#define PE2204_PHY_PLL0_VCOCAL_START		0x00218
#define PE2204_PHY_PLL0_VCOCAL_PLLCNT_START	0x00220
#define PE2204_PHY_PLL0_INTDIV			0x00240
#define PE2204_PHY_PLL0_FRACDIVL		0x00244
#define PE2204_PHY_PLL0_FRACDIVH		0x00248
#define PE2204_PHY_PLL0_HIGH_THR		0x0024c
#define PE2204_PHY_PLL0_DSM_M0			0x00250
#define PE2204_PHY_PLL0_LOCK_PEFCNT		0x00270
#define PE2204_PHY_PLL0_LOCK_PLLCNT_START	0x00278
#define PE2204_PHY_PLL0_LOCK_PLLCNT_THR		0x0027c
#define PE2204_PHY_PLL0_PDIAG_CTRL		0x00680
#define PE2204_PHY_PLL0_CLK_SEL			0x00684
#define PE2204_PHY_PLL0_CP_PADJ			0x00690
#define PE2204_PHY_PLL0_CP_IADJ			0x00694
#define PE2204_PHY_PLL0_CP_FILT_PADJ		0x00698
#define PE2204_PHY_TX_TXCC_CTRL			0x18100
#define PE2204_PHY_TX_CPOST			0x18130
#define PE2204_PHY_TX_MGNFS			0x18140
#define PE2204_PHY_TX_DRV			0x18318
#define PE2204_PHY_PLLDRC0_CTRL			0x18394
#define PE2204_PHY_HSCLK0_SEL			0x18398
#define PE2204_PHY_HSCLK0_DIV			0x1839c
#define PE2204_PHY_XCVR_CTRL			0x183a8
#define PE2204_PHY_TX_PSC_A0			0x18400
#define PE2204_PHY_TX_PSC_A2			0x18408
#define PE2204_PHY_TX_PSC_A3			0x1840c
#define PE2204_PHY_TX_DIAG_ACYA			0x1879c
#define PE2204_PHY_RX_PSC_A0			0x28000
#define PE2204_PHY_RX_PSC_A2			0x28008
#define PE2204_PHY_RX_PSC_A3			0x2800c
#define PE2204_PHY_RX_PSC_CAL			0x28018
#define PE2204_PHY_RX_GCSM1_CTRL		0x28420
#define PE2204_PHY_RX_GCSM2_CTRL		0x28440
#define PE2204_PHY_RX_PERGCSM_CTRL		0x28460
#define PE2204_PHY_PLL_CFG			0x30038
#define PE2204_PHY_PMA_CTRL2			0x38004
#define PE2204_PHY_PLL0_LOCK_DONE		BIT(6)
#define PE2204_PHY_PMA_CTRL			0x3800c
#define PE2204_PHY_MODE				0x40034
#define PE2204_PHY_PLL_EN			0x40214
#define PE2204_PHY_PMA_WIDTH			0x4021c
#define PE2204_PHY_APB_RESET			0x40250
#define PE2204_PHY_PIPE_RESET			0x40254
#define PE2204_PHY_LINK_RESET			0x40258
#define PE2204_PHY_SGMII_DPSEL			0x40260
#define PE2204_PHY_PMA0_POWER			0x402bc

#define PE2204_PHY_MODE_DP_LANE0		3
#define PE2204_PHY_PMA_WIDTH_20BIT		5
#define PE2204_PHY_PMA_STATE_A0_ACTIVE		1
#define PE2204_PHY_PMA_STATE_A3_POWERDOWN	8
#define PE2204_PHY_TX_TXCC_CTRL_VAL		0x8a4
#define PE2204_PHY_TX_DRV_VAL			0x3

struct phytium_audio_cfg {
	int sample_rate;
	int channels;
	u8 iec_cat;
	u8 iec_s3;
	u8 iec_s4;
};

struct phytium_dp {
	struct drm_bridge bridge;
	struct drm_dp_aux aux;
	struct phytium_dc *dc;
	struct drm_connector *connector;
	struct mutex lock;		/* serializes DP link and AUX ops */
	struct mutex audio_lock;	/* serializes DP secondary audio */
	struct drm_display_mode mode;
	struct phytium_audio_cfg audio;
	unsigned int port;
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	u8 train_set;
	u32 link_rate;
	u32 max_link_rate;
	u32 pending_hpd;
	bool hpd_irq_en;
	bool video_enabled;
	bool stream_enabled;
	bool audio_muted;
};

static inline u32 dp_readl(struct phytium_dp *dp, u32 reg)
{
	return readl(dp->dc->regs + DP_PORT_BASE(dp->port) + reg);
}

static inline void dp_writel(struct phytium_dp *dp, u32 reg, u32 val)
{
	writel(val, dp->dc->regs + DP_PORT_BASE(dp->port) + reg);
}

struct phy_reg_val {
	u32 off;
	u32 val;
};

struct phy_rate_cfg {
	u32 rate_khz;
	u32 clk_sel;
	u32 hsclk_div;
	u32 intdiv;
	u32 fracdivl;
	u32 high_thr;
};

static const struct phy_rate_cfg phy_rate_table[] = {
	{ PE2204_DP_RATE_RBR,  0xf01, 2, 0x0061, 0x3333, 0x0042 },
	{ PE2204_DP_RATE_HBR,  0x701, 1, 0x006c, 0x0000, 0x0048 },
	{ PE2204_DP_RATE_HBR2, 0x301, 0, 0x006c, 0x0000, 0x0048 },
};

static const struct phy_reg_val phy_pll_common[] = {
	{ PE2204_PHY_HSCLK0_SEL,		0x0000 },
	{ PE2204_PHY_PLLDRC0_CTRL,		0x0001 },
	{ PE2204_PHY_PLL0_DSM_M0,		0x0004 },
	{ PE2204_PHY_PLL0_VCOCAL_START,		0x0c5e },
	{ PE2204_PHY_PLL0_VCOCAL_CTRL,		0x0003 },
	{ PE2204_PHY_PLL0_CP_PADJ,		0x0509 },
	{ PE2204_PHY_PLL0_CP_IADJ,		0x0f00 },
	{ PE2204_PHY_PLL0_CP_FILT_PADJ,		0x0f08 },
	{ PE2204_PHY_PLL0_FRACDIVH,		0x0000 },
	{ PE2204_PHY_PLL0_PDIAG_CTRL,		0x0002 },
	{ PE2204_PHY_PLL0_VCOCAL_PLLCNT_START,	0x0c5e },
	{ PE2204_PHY_PLL0_LOCK_PEFCNT,		0x00c7 },
	{ PE2204_PHY_PLL0_LOCK_PLLCNT_START,	0x00c7 },
	{ PE2204_PHY_PLL0_LOCK_PLLCNT_THR,	0x0005 },
	{ PE2204_PHY_TX_PSC_A0,			0x00fb },
	{ PE2204_PHY_TX_PSC_A2,			0x04aa },
	{ PE2204_PHY_TX_PSC_A3,			0x04aa },
	{ PE2204_PHY_RX_PSC_A0,			0x0000 },
	{ PE2204_PHY_RX_PSC_A2,			0x0000 },
	{ PE2204_PHY_RX_PSC_A3,			0x0000 },
	{ PE2204_PHY_RX_PSC_CAL,		0x0000 },
	{ PE2204_PHY_XCVR_CTRL,			0x000f },
	{ PE2204_PHY_RX_GCSM1_CTRL,		0x0000 },
	{ PE2204_PHY_RX_GCSM2_CTRL,		0x0000 },
	{ PE2204_PHY_RX_PERGCSM_CTRL,		0x0000 },
	{ PE2204_PHY_PMA_CTRL,			1 },
	{ PE2204_PHY_PLL_EN,			1 },
	{ PE2204_PHY_PMA0_POWER,		PE2204_PHY_PMA_STATE_A0_ACTIVE },
};

/* [0: RBR/HBR, 1: HBR2][swing][emphasis] */
static const u8 phy_mgnfs[2][4][4] = {
	{ { 0x26, 0x1f, 0x12, 0x00 }, { 0x13, 0x13, 0x00, 0x00 },
	  { 0x06, 0x00, 0x00, 0x00 }, { 0x00, 0x00, 0x00, 0x00 } },
	{ { 0x1f, 0x13, 0x05, 0x00 }, { 0x18, 0x06, 0x00, 0x00 },
	  { 0x0c, 0x00, 0x00, 0x00 }, { 0x00, 0x00, 0x00, 0x00 } },
};

static const u8 phy_cpost[2][4][4] = {
	{ { 0x00, 0x14, 0x20, 0x2a }, { 0x00, 0x10, 0x1f, 0x00 },
	  { 0x00, 0x13, 0x00, 0x00 }, { 0x00, 0x00, 0x00, 0x00 } },
	{ { 0x05, 0x14, 0x22, 0x2e }, { 0x00, 0x13, 0x20, 0x00 },
	  { 0x00, 0x13, 0x00, 0x00 }, { 0x00, 0x00, 0x00, 0x00 } },
};

static void phy_write(struct phytium_dp *dp, u32 off, u32 val)
{
	void __iomem *base = dp->dc->regs + PHY_ACCESS_BASE(dp->port);

	writel(PHY_PORT_BASE(dp->port) + off, base + PHY_ACCESS_ADDR);
	writel(val, base + PHY_WRITE_DATA);
	writel(PHY_ACCESS_WRITE, base + PHY_ACCESS_CTRL);
	usleep_range(10, 20);
}

static u32 phy_read(struct phytium_dp *dp, u32 off)
{
	void __iomem *base = dp->dc->regs + PHY_ACCESS_BASE(dp->port);

	writel(PHY_PORT_BASE(dp->port) + off, base + PHY_ACCESS_ADDR);
	writel(PHY_ACCESS_READ, base + PHY_ACCESS_CTRL);
	usleep_range(10, 20);
	return readl(base + PHY_READ_DATA);
}

static int phy_wait_pll_lock(struct phytium_dp *dp)
{
	u32 val;
	int ret;

	ret = read_poll_timeout(phy_read, val, val & PE2204_PHY_PLL0_LOCK_DONE,
				20, 500000, false, dp, PE2204_PHY_PMA_CTRL2);
	if (ret) {
		drm_err(&dp->dc->base, "dp%u phy pll lock timeout\n", dp->port);
		return ret;
	}

	udelay(1);
	return 0;
}

static void phy_write_seq(struct phytium_dp *dp,
			  const struct phy_reg_val *seq, size_t count)
{
	size_t i;

	for (i = 0; i < count; i++)
		phy_write(dp, seq[i].off, seq[i].val);
}

static int phy_init(struct phytium_dp *dp)
{
	static const struct phy_reg_val init_seq[] = {
		{ PE2204_PHY_APB_RESET,   1 },
		{ PE2204_PHY_PIPE_RESET,  0 },
		{ PE2204_PHY_MODE,        PE2204_PHY_MODE_DP_LANE0 },
		{ PE2204_PHY_PLL_EN,      1 },
		{ PE2204_PHY_PMA_WIDTH,   PE2204_PHY_PMA_WIDTH_20BIT },
		{ PE2204_PHY_PMA0_POWER,  PE2204_PHY_PMA_STATE_A0_ACTIVE },
		{ PE2204_PHY_LINK_RESET,  1 },
		{ PE2204_PHY_SGMII_DPSEL, 1 },
		{ PE2204_PHY_PLL_CFG,     0 },
		{ PE2204_PHY_PIPE_RESET,  1 },
	};

	phy_write_seq(dp, init_seq, ARRAY_SIZE(init_seq));
	return phy_wait_pll_lock(dp);
}

static int phy_set_rate(struct phytium_dp *dp, u32 rate_khz)
{
	const struct phy_rate_cfg *cfg = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(phy_rate_table); i++) {
		if (phy_rate_table[i].rate_khz == rate_khz) {
			cfg = &phy_rate_table[i];
			break;
		}
	}
	if (!cfg)
		return -EINVAL;

	phy_write(dp, PE2204_PHY_PMA0_POWER, PE2204_PHY_PMA_STATE_A3_POWERDOWN);
	phy_write(dp, PE2204_PHY_PLL_EN, 0);
	phy_write(dp, PE2204_PHY_PMA_CTRL, 0);
	usleep_range(2000, 2500);
	(void)phy_read(dp, PE2204_PHY_PMA_CTRL2);

	phy_write(dp, PE2204_PHY_PLL0_CLK_SEL, cfg->clk_sel);
	phy_write(dp, PE2204_PHY_HSCLK0_DIV, cfg->hsclk_div);
	phy_write(dp, PE2204_PHY_PLL0_INTDIV, cfg->intdiv);
	phy_write(dp, PE2204_PHY_PLL0_FRACDIVL, cfg->fracdivl);
	phy_write(dp, PE2204_PHY_PLL0_HIGH_THR, cfg->high_thr);
	phy_write_seq(dp, phy_pll_common, ARRAY_SIZE(phy_pll_common));

	return phy_wait_pll_lock(dp);
}

static void phy_set_swing(struct phytium_dp *dp, u32 rate_khz, u8 train_set)
{
	unsigned int sw = FIELD_GET(DP_TRAIN_VOLTAGE_SWING_MASK, train_set);
	unsigned int pe = FIELD_GET(DP_TRAIN_PRE_EMPHASIS_MASK, train_set);
	unsigned int tbl = (rate_khz >= PE2204_DP_RATE_HBR2) ? 1 : 0;

	phy_write(dp, PE2204_PHY_TX_DIAG_ACYA, 1);
	phy_write(dp, PE2204_PHY_TX_TXCC_CTRL, PE2204_PHY_TX_TXCC_CTRL_VAL);
	phy_write(dp, PE2204_PHY_TX_DRV, PE2204_PHY_TX_DRV_VAL);
	phy_write(dp, PE2204_PHY_TX_MGNFS, phy_mgnfs[tbl][sw][pe]);
	phy_write(dp, PE2204_PHY_TX_CPOST, phy_cpost[tbl][sw][pe]);
	phy_write(dp, PE2204_PHY_TX_DIAG_ACYA, 0);
}

static int dp_hw_init(struct phytium_dp *dp)
{
	dp_writel(dp, DP_CTRL_RESET, 1);
	usleep_range(500, 750);
	dp_writel(dp, DP_INTERRUPT_MASK, DP_INT_MASK_ALL);
	dp_writel(dp, DP_AUX_CLOCK_DIVIDER, DP_AUX_CLK_DIV_100MHZ);
	dp_writel(dp, DP_EDP_CRC_ENABLE, DP_SUPPORT_EDP_1_4);
	return phy_init(dp);
}

static void dp_clear_irq_status(struct phytium_dp *dp)
{
	struct phytium_dc *dc = dp->dc;
	u32 val;

	guard(spinlock_irqsave)(&dc->hpd_lock);
	val = dp_readl(dp, DP_INTERRUPT_STATUS);
	if (val & (DP_INT_HPD_EVENT | DP_INT_HPD_IRQ)) {
		dp->pending_hpd |= val & (DP_INT_HPD_EVENT | DP_INT_HPD_IRQ);
		if (dp->hpd_irq_en)
			schedule_work(&dc->hpd_work);
	}
}

static ssize_t phytium_dp_aux_transfer(struct drm_dp_aux *aux,
				       struct drm_dp_aux_msg *msg)
{
	struct phytium_dp *dp = container_of(aux, struct phytium_dp, aux);
	u8 req = msg->request & ~DP_AUX_I2C_MOT;
	bool is_read = (req == DP_AUX_NATIVE_READ || req == DP_AUX_I2C_READ);
	u32 cmd, status = 0, raw = 0, reply_mask;
	u8 *buf = msg->buffer;
	unsigned int i, count;
	ssize_t ret;
	int idx;

	if (msg->size > DP_AUX_MAX_PAYLOAD_BYTES)
		return -E2BIG;
	if (!is_read && req != DP_AUX_NATIVE_WRITE && req != DP_AUX_I2C_WRITE &&
	    req != DP_AUX_I2C_WRITE_STATUS_UPDATE)
		return -EINVAL;
	if (!drm_dev_enter(&dp->dc->base, &idx))
		return -ENODEV;

	/* Manual 5.9.6.4: wait for any previous AUX transaction to finish */
	ret = read_poll_timeout(dp_readl, status,
				!(status & (DP_AUX_REQ_IN_PROGRESS |
					    DP_AUX_REPLY_IN_PROGRESS)),
				20, 5000, false, dp, DP_AUX_STATUS);
	if (ret) {
		ret = -EBUSY;
		goto out;
	}

	dp_clear_irq_status(dp);
	dp_writel(dp, DP_AUX_ADDRESS, msg->address);

	if (!is_read) {
		for (i = 0; i < msg->size; i++)
			dp_writel(dp, DP_AUX_WRITE_FIFO, buf[i]);
	}

	cmd = FIELD_PREP(DP_AUX_CMD_MASK, msg->request);
	cmd |= msg->size ? FIELD_PREP(DP_AUX_BYTE_COUNT_MASK, msg->size - 1) :
			   DP_AUX_ADDR_ONLY;
	dp_writel(dp, DP_AUX_COMMAND, cmd);

	ret = read_poll_timeout(dp_readl, status,
				(status & (DP_AUX_REPLY_RECEIVED |
					   DP_AUX_REPLY_ERROR)) ||
				((raw = dp_readl(dp, DP_INTERRUPT_STATE)) &
				 DP_AUX_REPLY_TIMEOUT),
				50, 40000, false, dp, DP_AUX_STATUS);
	dp_clear_irq_status(dp);

	if ((raw & DP_AUX_REPLY_TIMEOUT) || ret) {
		ret = -ETIMEDOUT;
		goto out;
	}
	if (status & DP_AUX_REPLY_ERROR) {
		ret = -EIO;
		goto out;
	}

	reply_mask = (req == DP_AUX_NATIVE_READ || req == DP_AUX_NATIVE_WRITE) ?
		     DP_AUX_NATIVE_REPLY_MASK :
		     (DP_AUX_NATIVE_REPLY_MASK | DP_AUX_I2C_REPLY_MASK);
	msg->reply = dp_readl(dp, DP_AUX_REPLY_CODE) & reply_mask;
	if (msg->reply) {
		ret = 0;
		goto out;
	}

	if (!is_read) {
		ret = msg->size;
		goto out;
	}

	count = min_t(unsigned int, dp_readl(dp, DP_AUX_REPLY_DATA_COUNT),
		      msg->size);
	for (i = 0; i < count; i++)
		buf[i] = dp_readl(dp, DP_AUX_REPLY_DATA);
	ret = count;
out:
	drm_dev_exit(idx);
	return ret;
}

static int dp_audio_configure(struct phytium_dp *dp,
			      const struct phytium_audio_cfg *cfg)
{
	u32 link_rate = READ_ONCE(dp->link_rate);
	u64 num, den, g;
	u32 data_window;

	if (!cfg->sample_rate)
		return -EINVAL;

	dp->audio = *cfg;
	if (!dp->stream_enabled || !dp->mode.crtc_clock || !link_rate)
		return 0;

	num = 512ULL * cfg->sample_rate;
	den = 1000ULL * link_rate;
	g = gcd(num, den);

	dp_writel(dp, DP_SEC_INPUT_SELECT, DP_SEC_INPUT_I2S);
	dp_writel(dp, DP_SEC_DIRECT_CLKDIV,
		  DP_SEC_APB_CLOCK_HZ / cfg->sample_rate);
	dp_writel(dp, DP_SEC_CHANNEL_COUNT,
		  cfg->channels & DP_SEC_CHANNEL_COUNT_MASK);
	dp_writel(dp, DP_SEC_AUDIO_CHANNEL_MAP,
		  DP_SEC_AUDIO_CHANNEL_MAP_DEFAULT);

	data_window = div_u64(90ULL * link_rate *
			      (dp->mode.crtc_htotal - dp->mode.crtc_hdisplay),
			      400U * (u32)max(dp->mode.crtc_clock, 1));
	dp_writel(dp, DP_SECONDARY_DATA_WINDOW, data_window);
	dp_writel(dp, DP_SEC_CS_CATEGORY_CODE,
		  cfg->iec_cat ?: DP_SEC_CS_CAT_GENERAL);
	dp_writel(dp, DP_SEC_AUDIO_CLOCK_MODE, DP_SEC_CLOCK_MODE_SYNC);
	dp_writel(dp, DP_SEC_CS_SOURCE_FORMAT, 0);
	dp_writel(dp, DP_SEC_CS_LENGTH_ORIG_FREQ,
		  (bitrev8(cfg->iec_s4) & DP_SEC_CS_WORD_LEN_MASK) |
		  FIELD_GET(IEC958_AES4_CON_ORIGFS, cfg->iec_s4));
	dp_writel(dp, DP_SEC_CS_FREQ_CLOCK_ACCURACY,
		  bitrev8(cfg->iec_s3) & DP_SEC_CS_SAMPLE_FREQ_MASK);
	dp_writel(dp, DP_SEC_MAUD, div64_u64(num, g));
	dp_writel(dp, DP_SEC_NAUD, div64_u64(den, g));
	dp_writel(dp, DP_SEC_AUDIO_ENABLE,
		  dp->audio_muted ? DP_SEC_AUDIO_MUTE : DP_SEC_AUDIO_EN);
	dp_writel(dp, DP_SECONDARY_STREAM_ENABLE, 1);

	return 0;
}

static void dp_audio_shutdown(struct phytium_dp *dp)
{
	dp_writel(dp, DP_SECONDARY_STREAM_ENABLE, 0);
	dp_writel(dp, DP_SEC_AUDIO_ENABLE, 0);
	dp->audio_muted = false;
	memset(&dp->audio, 0, sizeof(dp->audio));
}

void phytium_dp_audio_shutdown_all(struct phytium_dc *dc)
{
	unsigned int i;

	for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
		struct phytium_dp *dp = dc->dp[i];

		if (!dp)
			continue;
		guard(mutex)(&dp->audio_lock);
		dp_audio_shutdown(dp);
	}
}

static int dp_set_train_pattern(struct phytium_dp *dp, u8 pattern)
{
	u8 dpcd_val = pattern;

	if (pattern == DP_TRAINING_PATTERN_DISABLE) {
		dp_writel(dp, DP_SCRAMBLING_DISABLE, 0);
		dp_writel(dp, DP_FORCE_SCRAMBLER_RESET, 1);
	} else {
		dp_writel(dp, DP_SCRAMBLING_DISABLE, 1);
		dpcd_val |= DP_LINK_SCRAMBLING_DISABLE;
	}

	dp_writel(dp, DP_TRAINING_PATTERN_SET_REG, pattern);

	return drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET,
				      dpcd_val);
}

static void dp_update_train_set(struct phytium_dp *dp,
				const u8 link_status[DP_LINK_STATUS_SIZE])
{
	u8 v = drm_dp_get_adjust_request_voltage(link_status, 0);
	u8 p = drm_dp_get_adjust_request_pre_emphasis(link_status, 0);
	u8 max_pe;

	if (v >= DP_TRAIN_VOLTAGE_SWING_LEVEL_3)
		v = DP_TRAIN_VOLTAGE_SWING_LEVEL_3 | DP_TRAIN_MAX_SWING_REACHED;

	/* PHY swing/emphasis tables only populate combinations with sw+pe <= 3 */
	max_pe = (3 - (v & DP_TRAIN_VOLTAGE_SWING_MASK)) <<
		 DP_TRAIN_PRE_EMPHASIS_SHIFT;
	if (p >= max_pe)
		p = max_pe | DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;

	dp->train_set = v | p;
}

static enum drm_connector_status dp_detect_dpcd(struct phytium_dp *dp)
{
	u32 sink_rate, rate = phy_rate_table[0].rate_khz;
	int i, ret;

	ret = drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd);
	if (ret < 0 || !dp->dpcd[DP_DPCD_REV])
		return connector_status_disconnected;

	sink_rate = drm_dp_max_link_rate(dp->dpcd);
	for (i = ARRAY_SIZE(phy_rate_table) - 1; i >= 0; i--) {
		if (phy_rate_table[i].rate_khz <= sink_rate) {
			rate = phy_rate_table[i].rate_khz;
			break;
		}
	}
	WRITE_ONCE(dp->max_link_rate, rate);

	return connector_status_connected;
}

static bool dp_train_clock_recovery(struct phytium_dp *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];
	u8 cfg[2];
	int tries = 0, total = 0, retry;

	dp_writel(dp, DP_LANE_COUNT_SET_REG, PE2204_DP_LANE_COUNT);
	dp_writel(dp, DP_LINK_BW_SET_REG,
		  drm_dp_link_rate_to_bw_code(dp->link_rate));
	dp_writel(dp, DP_ENHANCED_FRAME_EN,
		  drm_dp_enhanced_frame_cap(dp->dpcd) ? 1 : 0);

	for (retry = 0; retry < 4; retry++) {
		if (!phy_set_rate(dp, dp->link_rate))
			break;
	}
	if (retry == 4)
		return false;

	/* Manual 5.9.6.2: enable transmitter output after PHY PLL locks */
	dp_writel(dp, DP_TRANSMITTER_OUTPUT_ENABLE, 1);

	cfg[0] = drm_dp_link_rate_to_bw_code(dp->link_rate);
	cfg[1] = PE2204_DP_LANE_COUNT |
		 (drm_dp_enhanced_frame_cap(dp->dpcd) ?
		  DP_LANE_COUNT_ENHANCED_FRAME_EN : 0);
	if (drm_dp_dpcd_write_data(&dp->aux, DP_LINK_BW_SET, cfg, 2) < 0)
		return false;

	cfg[0] = 0;
	cfg[1] = DP_SET_ANSI_8B10B;
	if (drm_dp_dpcd_write_data(&dp->aux, DP_DOWNSPREAD_CTRL, cfg, 2) < 0)
		return false;

	dp->train_set = 0;
	if (dp_set_train_pattern(dp, DP_TRAINING_PATTERN_1) < 0)
		return false;

	while (tries < 5 && total++ < 20) {
		u8 prev = dp->train_set & DP_TRAIN_VOLTAGE_SWING_MASK;

		phy_set_swing(dp, dp->link_rate, dp->train_set);
		if (drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_LANE0_SET,
					   dp->train_set) < 0)
			return false;

		drm_dp_link_train_clock_recovery_delay(&dp->aux, dp->dpcd);
		if (drm_dp_dpcd_read_link_status(&dp->aux, status) < 0)
			return false;
		if (drm_dp_clock_recovery_ok(status, PE2204_DP_LANE_COUNT))
			return true;
		if (dp->train_set & DP_TRAIN_MAX_SWING_REACHED)
			return false;

		dp_update_train_set(dp, status);
		if ((dp->train_set & DP_TRAIN_VOLTAGE_SWING_MASK) == prev)
			tries++;
		else
			tries = 0;
	}

	return false;
}

static bool dp_train_channel_eq(struct phytium_dp *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];
	u8 pat = (dp->link_rate == PE2204_DP_RATE_HBR2 &&
		  drm_dp_tps3_supported(dp->dpcd)) ?
		 DP_TRAINING_PATTERN_3 : DP_TRAINING_PATTERN_2;
	int tries;

	if (dp_set_train_pattern(dp, pat) < 0)
		return false;

	for (tries = 0; tries < 5; tries++) {
		phy_set_swing(dp, dp->link_rate, dp->train_set);
		if (drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_LANE0_SET,
					   dp->train_set) < 0)
			return false;

		drm_dp_link_train_channel_eq_delay(&dp->aux, dp->dpcd);
		if (drm_dp_dpcd_read_link_status(&dp->aux, status) < 0)
			return false;
		if (!drm_dp_clock_recovery_ok(status, PE2204_DP_LANE_COUNT))
			return false;
		if (drm_dp_channel_eq_ok(status, PE2204_DP_LANE_COUNT))
			return true;

		dp_update_train_set(dp, status);
	}

	return false;
}

static int dp_start_link_train(struct phytium_dp *dp, u32 min_rate_khz)
{
	int i, start = 0;

	for (i = 0; i < ARRAY_SIZE(phy_rate_table); i++) {
		if (phy_rate_table[i].rate_khz == dp->link_rate) {
			start = i;
			break;
		}
	}

	for (i = start; i >= 0; i--) {
		bool ok;

		if (phy_rate_table[i].rate_khz < min_rate_khz)
			break;

		WRITE_ONCE(dp->link_rate, phy_rate_table[i].rate_khz);
		dp_writel(dp, DP_TRANSMITTER_OUTPUT_ENABLE, 0);
		dp_writel(dp, DP_SOFT_RESET, DP_LINK_SOFT_RESET);
		dp_writel(dp, DP_INPUT_SOURCE_ENABLE, 0);
		dp_writel(dp, DP_MAIN_STREAM_ENABLE, 0);
		dp_writel(dp, DP_INPUT_SOURCE_ENABLE, 1);
		dp_writel(dp, DP_SOFT_RESET, DP_LINK_SOFT_RESET);

		drm_dp_link_power_down(&dp->aux, dp->dpcd[DP_DPCD_REV]);
		drm_dp_link_power_up(&dp->aux, dp->dpcd[DP_DPCD_REV]);

		ok = dp_train_clock_recovery(dp) && dp_train_channel_eq(dp);
		if (dp_set_train_pattern(dp, DP_TRAINING_PATTERN_DISABLE) < 0)
			break;
		if (ok)
			return 0;
	}

	dp_writel(dp, DP_TRANSMITTER_OUTPUT_ENABLE, 0);
	WRITE_ONCE(dp->link_rate, 0);
	drm_warn(&dp->dc->base, "dp%u link training failed\n", dp->port);
	return -EIO;
}

static bool dp_needs_retrain(struct phytium_dp *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];

	if (!dp->link_rate || !dp_readl(dp, DP_TRANSMITTER_OUTPUT_ENABLE))
		return true;
	if (drm_dp_dpcd_read_link_status(&dp->aux, status) < 0)
		return true;

	return !drm_dp_clock_recovery_ok(status, PE2204_DP_LANE_COUNT) ||
	       !drm_dp_channel_eq_ok(status, PE2204_DP_LANE_COUNT);
}

static void dp_fix_dc_hsync(struct phytium_dp *dp, struct drm_crtc *crtc)
{
	struct drm_display_mode m = dp->mode;
	int back_porch, add;
	u32 cfg;

	if (!crtc ||
	    dp_readl(dp, DP_USER_DATA_CONTROL_0) != DP_USER_DATA_FIFO_DEFAULT)
		return;

	back_porch = m.crtc_htotal - m.crtc_hsync_end;
	add = PE2204_DP_HSYNC_FIXED_WIDTH -
	      (m.crtc_hsync_end - m.crtc_hsync_start);

	if (add > 0) {
		if (add < back_porch) {
			m.crtc_hsync_end += add;
		} else {
			int start = (int)m.crtc_hsync_start -
				    (add - back_porch + 1);

			m.crtc_hsync_end += back_porch - 1;
			m.crtc_hsync_start = max_t(int, start,
						   m.crtc_hdisplay + 1);
		}
	} else {
		m.crtc_hsync_end += add;
	}

	cfg = FIELD_PREP(DC_SYNC_START_MASK, m.crtc_hsync_start) |
	      FIELD_PREP(DC_SYNC_END_MASK, m.crtc_hsync_end) |
	      DC_SYNC_PULSE_EN;
	if (!(m.flags & DRM_MODE_FLAG_PHSYNC))
		cfg |= DC_SYNC_NEGATIVE;
	dc_writel(dp->dc, to_phytium_crtc(crtc)->pipe, DC_HSYNC, cfg);
}

static unsigned int dp_bpc(const struct drm_display_info *info)
{
	return (info && (info->bpc == 6 || info->bpc == 10)) ? info->bpc : 8;
}

static void dp_config_video(struct phytium_dp *dp,
			    const struct drm_display_info *info)
{
	unsigned int bpc = dp_bpc(info);
	unsigned long data_rate, data_per_tu;
	u32 sym, frac, misc0_bpc, val;

	if (!dp->link_rate)
		WRITE_ONCE(dp->link_rate,
			   dp->max_link_rate ?: PE2204_DP_RATE_HBR);

	dp_writel(dp, DP_MAIN_MVID, dp->mode.crtc_clock / 10);
	dp_writel(dp, DP_MAIN_NVID, dp->link_rate / 10);

	data_rate = (dp->mode.crtc_clock * bpc * 3) / 8;
	data_per_tu = (DP_TU_SIZE_DEFAULT * 10UL) * data_rate / dp->link_rate;
	sym = min_t(u32, data_per_tu / 10, DP_TU_SIZE_DEFAULT);
	frac = (sym >= DP_TU_SIZE_DEFAULT - 1) ? 0 :
	       ((data_per_tu % 10) * 16 / 10);
	dp_writel(dp, DP_TRANSFER_UNIT_CONFIG_SRC_0,
		  FIELD_PREP(DP_TU_FRAC_MASK, frac) |
		  FIELD_PREP(DP_TU_SYM_MASK, sym) |
		  FIELD_PREP(DP_TU_SIZE_MASK, DP_TU_SIZE_DEFAULT));

	dp_writel(dp, DP_USER_DATA_COUNT,
		  DIV_ROUND_UP(dp->mode.crtc_hdisplay * bpc * 3, 8));
	dp_writel(dp, DP_MAIN_STREAM_HTOTAL, dp->mode.crtc_htotal);
	dp_writel(dp, DP_MAIN_STREAM_HRES, dp->mode.crtc_hdisplay);
	dp_writel(dp, DP_MAIN_STREAM_HSWIDTH,
		  dp->mode.crtc_hsync_end - dp->mode.crtc_hsync_start);
	dp_writel(dp, DP_MAIN_STREAM_HSTART,
		  dp->mode.crtc_htotal - dp->mode.crtc_hsync_start);
	dp_writel(dp, DP_MAIN_STREAM_VTOTAL, dp->mode.crtc_vtotal);
	dp_writel(dp, DP_MAIN_STREAM_VRES, dp->mode.crtc_vdisplay);
	dp_writel(dp, DP_MAIN_STREAM_VSWIDTH,
		  dp->mode.crtc_vsync_end - dp->mode.crtc_vsync_start);
	dp_writel(dp, DP_MAIN_STREAM_VSTART,
		  dp->mode.crtc_vtotal - dp->mode.crtc_vsync_start);

	val = (!(dp->mode.flags & DRM_MODE_FLAG_PHSYNC) ? DP_POL_HSYNC_LOW : 0) |
	      (!(dp->mode.flags & DRM_MODE_FLAG_PVSYNC) ? DP_POL_VSYNC_LOW : 0);
	dp_writel(dp, DP_MAIN_STREAM_POLARITY, val);

	misc0_bpc = (bpc == 10) ? DP_MISC0_BPC_10 :
		    (bpc == 6) ? DP_MISC0_BPC_6 : DP_MISC0_BPC_8;
	dp_writel(dp, DP_MAIN_STREAM_MISC0,
		  DP_MISC0_SYNC_CLK | FIELD_PREP(DP_MISC0_BPC_MASK, misc0_bpc));
	dp_writel(dp, DP_MAIN_STREAM_MISC1, 0);

	val = DP_USER_POL_ODDEVEN_HIGH | DP_USER_POL_DE_HIGH |
	      ((dp->mode.flags & DRM_MODE_FLAG_PHSYNC) ?
	       DP_USER_POL_HSYNC_HIGH : 0) |
	      ((dp->mode.flags & DRM_MODE_FLAG_PVSYNC) ?
	       DP_USER_POL_VSYNC_HIGH : 0);
	dp_writel(dp, DP_USER_SYNC_POLARITY, val);
}

static void dp_enable_stream(struct phytium_dp *dp)
{
	dp_writel(dp, DP_MAIN_STREAM_ENABLE, 1);
	dp_writel(dp, DP_SOFT_RESET, DP_LINK_SOFT_RESET);

	guard(mutex)(&dp->audio_lock);
	dp->stream_enabled = true;
	if (dp->audio.sample_rate)
		dp_audio_configure(dp, &dp->audio);
}

void phytium_dp_hpd_work_fn(struct work_struct *work)
{
	struct phytium_dc *dc = container_of(work, struct phytium_dc, hpd_work);
	unsigned long notify_mask = 0;
	unsigned int i;

	scoped_guard(spinlock_irqsave, &dc->hpd_lock) {
		for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
			struct phytium_dp *dp = dc->dp[i];

			if (!dp || !dp->pending_hpd)
				continue;
			if (dp->connector && dp->connector->force)
				dp->pending_hpd = 0;
			else
				notify_mask |= BIT(i);
		}
	}

	for_each_set_bit(i, &notify_mask, PE2204_NUM_PIPES) {
		struct phytium_dp *dp = dc->dp[i];

		if (dp && dp->connector)
			drm_connector_helper_hpd_irq_event(dp->connector);
	}

	guard(spinlock_irqsave)(&dc->hpd_lock);
	for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
		struct phytium_dp *dp = dc->dp[i];

		if (dp && dp->hpd_irq_en)
			dp_writel(dp, DP_INTERRUPT_MASK, DP_INT_MASK_NON_HPD);
	}
}

irqreturn_t phytium_dp_hpd_irq_handler(struct phytium_dc *dc)
{
	bool handled = false;
	unsigned int i;

	scoped_guard(spinlock_irqsave, &dc->hpd_lock) {
		for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
			struct phytium_dp *dp = dc->dp[i];
			u32 val;

			if (!dp || !dp->hpd_irq_en)
				continue;
			/*
			 * Read only DP_INTERRUPT_STATUS; DP_INTERRUPT_STATE
			 * bit 1 indicates AUX request state rather than HPD.
			 */
			val = dp_readl(dp, DP_INTERRUPT_STATUS) &
			      (DP_INT_HPD_EVENT | DP_INT_HPD_IRQ);
			if (val) {
				dp->pending_hpd |= val;
				dp_writel(dp, DP_INTERRUPT_MASK,
					  DP_INT_MASK_ALL);
				handled = true;
			}
		}
	}

	if (!handled)
		return IRQ_NONE;

	schedule_work(&dc->hpd_work);
	return IRQ_HANDLED;
}

static void dp_retrain_stream(struct phytium_dp *dp, struct drm_connector *conn)
{
	u32 min_rate = (dp->video_enabled && dp->mode.crtc_clock) ?
		       DIV_ROUND_UP(dp->mode.crtc_clock *
				    dp_bpc(&conn->display_info) * 3, 8) : 0;

	scoped_guard(mutex, &dp->audio_lock) {
		dp->stream_enabled = false;
		dp_writel(dp, DP_SECONDARY_STREAM_ENABLE, 0);
	}

	if (!dp->link_rate || dp->link_rate < min_rate)
		WRITE_ONCE(dp->link_rate,
			   dp->max_link_rate ?: PE2204_DP_RATE_HBR);

	if (!dp_start_link_train(dp, min_rate) && dp->video_enabled) {
		usleep_range(2000, 2500);
		if (dp->mode.crtc_clock)
			dp_config_video(dp, &conn->display_info);
		dp_enable_stream(dp);
	}
}

static int phytium_dp_bridge_attach(struct drm_bridge *bridge,
				    struct drm_encoder *encoder,
				    enum drm_bridge_attach_flags flags)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	dp->aux.drm_dev = bridge->dev;
	return drm_dp_aux_register(&dp->aux);
}

static void phytium_dp_bridge_detach(struct drm_bridge *bridge)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);

	drm_dp_aux_unregister(&dp->aux);
}

static enum drm_mode_status
phytium_dp_bridge_mode_valid(struct drm_bridge *bridge,
			     const struct drm_display_info *info,
			     const struct drm_display_mode *mode)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	u32 max_rate = READ_ONCE(dp->max_link_rate);

	if ((dp->connector && dp->connector->force == DRM_FORCE_ON) || !max_rate)
		return MODE_OK;

	if (mul_u32_u32(mode->clock, dp_bpc(info) * 3) >
	    mul_u32_u32(max_rate, 8))
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static void phytium_dp_bridge_atomic_enable(struct drm_bridge *bridge,
					    struct drm_atomic_commit *state)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	struct drm_connector *conn;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	int idx, ret;

	conn = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (!conn)
		return;
	conn_state = drm_atomic_get_new_connector_state(state, conn);
	if (!conn_state || !conn_state->crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (!crtc_state || !drm_dev_enter(&dp->dc->base, &idx))
		return;

	scoped_guard(mutex, &dp->lock) {
		u32 min_rate;

		dp->video_enabled = true;
		scoped_guard(mutex, &dp->audio_lock) {
			dp->stream_enabled = false;
			dp_writel(dp, DP_SECONDARY_STREAM_ENABLE, 0);
			drm_mode_copy(&dp->mode, &crtc_state->adjusted_mode);
		}
		dp_writel(dp, DP_MAIN_STREAM_ENABLE, 0);

		if (!dp->max_link_rate &&
		    dp_detect_dpcd(dp) == connector_status_connected)
			WRITE_ONCE(dp->link_rate, dp->max_link_rate);

		min_rate = DIV_ROUND_UP(dp->mode.crtc_clock *
					dp_bpc(&conn->display_info) * 3, 8);

		if (!dp->link_rate || min_rate >= dp->link_rate)
			WRITE_ONCE(dp->link_rate,
				   dp->max_link_rate ?: PE2204_DP_RATE_HBR);

		ret = dp_start_link_train(dp, min_rate);
		if (!ret) {
			usleep_range(2000, 2500);
			dp_fix_dc_hsync(dp, conn_state->crtc);
			dp_config_video(dp, &conn->display_info);
			dp_enable_stream(dp);
		}
	}
	drm_dev_exit(idx);
}

static void phytium_dp_bridge_atomic_disable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return;

	scoped_guard(mutex, &dp->lock) {
		dp->video_enabled = false;
		scoped_guard(mutex, &dp->audio_lock) {
			dp->stream_enabled = false;
			dp_writel(dp, DP_SECONDARY_STREAM_ENABLE, 0);
			memset(&dp->mode, 0, sizeof(dp->mode));
		}
		dp_writel(dp, DP_MAIN_STREAM_ENABLE, 0);
		msleep(50);
	}
	drm_dev_exit(idx);
}

static enum drm_connector_status
phytium_dp_bridge_detect(struct drm_bridge *bridge, struct drm_connector *conn)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	enum drm_connector_status status = conn->status;
	u32 hpd;
	bool raw;
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return connector_status_disconnected;

	scoped_guard(mutex, &dp->lock) {
		scoped_guard(spinlock_irqsave, &dp->dc->hpd_lock) {
			hpd = dp_readl(dp, DP_INTERRUPT_STATUS) | dp->pending_hpd;
			dp->pending_hpd = 0;
			/*
			 * DP_CTRL_RESET clears edge-latched HPD_EVENT, so read
			 * static DP_SINK_HPD_STATE to detect already-attached
			 * sinks at boot or resume.
			 */
			raw = !!(dp_readl(dp, DP_SINK_HPD_STATE) &
				 DP_HPD_CONNECTED);
		}

		if (!raw) {
			WRITE_ONCE(dp->max_link_rate, 0);
			WRITE_ONCE(dp->link_rate, 0);
			memset(dp->dpcd, 0, sizeof(dp->dpcd));
			status = connector_status_disconnected;
		} else {
			bool event = !!(hpd & DP_INT_HPD_EVENT);

			if (event || status != connector_status_connected) {
				if (!dp_needs_retrain(dp)) {
					status = event ? dp_detect_dpcd(dp) :
						 connector_status_connected;
				} else if (dp_detect_dpcd(dp) ==
					   connector_status_connected) {
					WRITE_ONCE(dp->link_rate,
						   dp->max_link_rate);
					dp_retrain_stream(dp, conn);
					status = connector_status_connected;
				} else {
					status = connector_status_disconnected;
				}
			}

			if ((hpd & DP_INT_HPD_IRQ) &&
			    status == connector_status_connected) {
				u8 irq_vec = 0;

				if (drm_dp_dpcd_read_byte(&dp->aux,
							  DP_DEVICE_SERVICE_IRQ_VECTOR,
							  &irq_vec) == 0 &&
				    irq_vec) {
					drm_dp_dpcd_write_byte(&dp->aux,
							       DP_DEVICE_SERVICE_IRQ_VECTOR,
							       irq_vec);
					if (irq_vec & DP_AUTOMATED_TEST_REQUEST)
						drm_dp_dpcd_write_byte(&dp->aux,
								       DP_TEST_RESPONSE,
								       DP_TEST_NAK);
				}
				if (dp_needs_retrain(dp))
					dp_retrain_stream(dp, conn);
			}
		}
	}

	drm_dbg_kms(&dp->dc->base, "dp%u detect: raw=%d hpd=0x%x status=%d\n",
		    dp->port, raw, hpd, status);
	drm_dev_exit(idx);
	return status;
}

static const struct drm_edid *
phytium_dp_bridge_edid_read(struct drm_bridge *bridge,
			    struct drm_connector *conn)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	const struct drm_edid *edid;
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return NULL;

	scoped_guard(mutex, &dp->lock)
		edid = drm_edid_read_ddc(conn, &dp->aux.ddc);

	drm_dev_exit(idx);
	return edid;
}

static void phytium_dp_bridge_hpd_notify(struct drm_bridge *bridge,
					 struct drm_connector *conn,
					 enum drm_connector_status status)
{
	if (status == connector_status_connected) {
		const struct drm_edid *edid =
			phytium_dp_bridge_edid_read(bridge, conn);

		drm_edid_connector_update(conn, edid);
		drm_edid_free(edid);
		drm_connector_hdmi_audio_plugged_notify(conn,
							conn->display_info.has_audio);
	} else {
		drm_edid_connector_update(conn, NULL);
		drm_connector_hdmi_audio_plugged_notify(conn, false);
	}
}

static void phytium_dp_bridge_hpd_enable(struct drm_bridge *bridge)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return;

	scoped_guard(spinlock_irqsave, &dp->dc->hpd_lock) {
		dp->hpd_irq_en = true;
		dp_writel(dp, DP_INTERRUPT_MASK, DP_INT_MASK_NON_HPD);
	}
	drm_dev_exit(idx);
}

static void phytium_dp_bridge_hpd_disable(struct drm_bridge *bridge)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return;

	scoped_guard(spinlock_irqsave, &dp->dc->hpd_lock) {
		dp->hpd_irq_en = false;
		dp_writel(dp, DP_INTERRUPT_MASK, DP_INT_MASK_ALL);
	}
	drm_dev_exit(idx);
}

static int phytium_dp_bridge_audio_prepare(struct drm_bridge *bridge,
					   struct drm_connector *conn,
					   struct hdmi_codec_daifmt *daifmt,
					   struct hdmi_codec_params *params)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	struct phytium_audio_cfg cfg = {
		.sample_rate = params->sample_rate,
		.channels = params->channels,
		.iec_cat = params->iec.status[1],
		.iec_s3 = params->iec.status[3],
		.iec_s4 = params->iec.status[4],
	};
	int idx, ret;

	if (daifmt->fmt != HDMI_I2S)
		return -EINVAL;
	if (!drm_dev_enter(&dp->dc->base, &idx))
		return -ENODEV;

	scoped_guard(mutex, &dp->audio_lock)
		ret = dp_audio_configure(dp, &cfg);
	drm_dev_exit(idx);
	return ret;
}

static void phytium_dp_bridge_audio_shutdown(struct drm_bridge *bridge,
					     struct drm_connector *conn)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return;

	scoped_guard(mutex, &dp->audio_lock)
		dp_audio_shutdown(dp);
	drm_dev_exit(idx);
}

static int phytium_dp_bridge_audio_mute(struct drm_bridge *bridge,
					struct drm_connector *conn,
					bool enable, int direction)
{
	struct phytium_dp *dp = container_of(bridge, struct phytium_dp, bridge);
	int idx;

	if (!drm_dev_enter(&dp->dc->base, &idx))
		return -ENODEV;

	scoped_guard(mutex, &dp->audio_lock) {
		dp->audio_muted = enable;
		if (dp->stream_enabled && dp->audio.sample_rate)
			dp_writel(dp, DP_SEC_AUDIO_ENABLE,
				  enable ? DP_SEC_AUDIO_MUTE : DP_SEC_AUDIO_EN);
	}
	drm_dev_exit(idx);
	return 0;
}

static const struct drm_bridge_funcs phytium_dp_bridge_funcs = {
	.attach			= phytium_dp_bridge_attach,
	.detach			= phytium_dp_bridge_detach,
	.atomic_duplicate_state	= drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state	= drm_atomic_helper_bridge_create_state,
	.mode_valid		= phytium_dp_bridge_mode_valid,
	.atomic_enable		= phytium_dp_bridge_atomic_enable,
	.atomic_disable		= phytium_dp_bridge_atomic_disable,
	.detect			= phytium_dp_bridge_detect,
	.edid_read		= phytium_dp_bridge_edid_read,
	.hpd_notify		= phytium_dp_bridge_hpd_notify,
	.hpd_enable		= phytium_dp_bridge_hpd_enable,
	.hpd_disable		= phytium_dp_bridge_hpd_disable,
	.dp_audio_prepare	= phytium_dp_bridge_audio_prepare,
	.dp_audio_shutdown	= phytium_dp_bridge_audio_shutdown,
	.dp_audio_mute_stream	= phytium_dp_bridge_audio_mute,
};

int phytium_dp_resume(struct phytium_dc *dc)
{
	unsigned int i;
	int ret, first_ret = 0;

	for_each_set_bit(i, &dc->pipe_mask, PE2204_NUM_PIPES) {
		struct phytium_dp *dp = dc->dp[i];

		if (!dp)
			continue;
		scoped_guard(mutex, &dp->lock)
			ret = dp_hw_init(dp);
		/* Inject HPD_EVENT because DP_CTRL_RESET clears edge latches */
		scoped_guard(spinlock_irqsave, &dc->hpd_lock)
			dp->pending_hpd |= DP_INT_HPD_EVENT;
		if (ret && !first_ret)
			first_ret = ret;
	}

	return first_ret;
}

int phytium_dp_init(struct phytium_dc *dc, unsigned int port)
{
	struct drm_device *dev = &dc->base;
	struct device *d = dev->dev;
	struct phytium_dp *dp;
	struct drm_encoder *encoder;
	struct drm_connector *conn;
	int ret;

	dp = devm_drm_bridge_alloc(d, struct phytium_dp, bridge,
				   &phytium_dp_bridge_funcs);
	if (IS_ERR(dp))
		return PTR_ERR(dp);

	dp->dc = dc;
	dp->port = port;

	ret = drmm_mutex_init(dev, &dp->lock);
	if (ret)
		return ret;
	ret = drmm_mutex_init(dev, &dp->audio_lock);
	if (ret)
		return ret;

	dp->aux.dev = d;
	dp->aux.name = port ? "phytium-dp1-aux" : "phytium-dp0-aux";
	dp->aux.transfer = phytium_dp_aux_transfer;
	drm_dp_aux_init(&dp->aux);

	ret = dp_hw_init(dp);
	if (ret)
		return dev_err_probe(d, ret, "failed to init DP %u\n", port);

	encoder = drmm_plain_encoder_alloc(dev, NULL, DRM_MODE_ENCODER_TMDS,
					   "DP %u", port);
	if (IS_ERR(encoder))
		return PTR_ERR(encoder);
	encoder->possible_crtcs =
		BIT(hweight_long(dc->pipe_mask & (BIT(port) - 1)));

	dp->bridge.of_node = d->of_node;
	dp->bridge.type = DRM_MODE_CONNECTOR_DisplayPort;
	dp->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			 DRM_BRIDGE_OP_HPD | DRM_BRIDGE_OP_DP_AUDIO;
	dp->bridge.hdmi_audio_dev = d;
	dp->bridge.hdmi_audio_max_i2s_playback_channels = 2;
	dp->bridge.hdmi_audio_i2s_formats = SNDRV_PCM_FMTBIT_S16_LE |
					    SNDRV_PCM_FMTBIT_S20_3LE |
					    SNDRV_PCM_FMTBIT_S24_LE;
	dp->bridge.hdmi_audio_dai_port = 2 + port;

	ret = devm_drm_bridge_add(d, &dp->bridge);
	if (ret)
		return ret;

	ret = drm_bridge_attach(encoder, &dp->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	conn = drm_bridge_connector_init(dev, encoder);
	if (IS_ERR(conn))
		return PTR_ERR(conn);

	dp->connector = conn;
	dc->dp[port] = dp;
	return 0;
}
