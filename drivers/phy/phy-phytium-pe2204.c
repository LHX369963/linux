// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 Cadence Torrent SD0801 SerDes PHY Driver
 *
 * Supports the PCIe / USB 3.0 (PSU0/PSU1) and 1G SGMII Ethernet (GSD0/GSD1)
 * SerDes PHY blocks on Phytium PE2204 SoCs.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>

/* Cadence Torrent SD0801 SerDes PHY registers (byte offsets = word << 2) */
#define CMN_CDIAG_CDB_PWRI_OVRD		0x00104U
#define CMN_CDIAG_XCVRC_PWRI_OVRD	0x0011cU
#define CMN_PLL0_VCOCAL_TCTRL		0x00208U
#define CMN_PLL0_VCOCAL_REFTIM_START	0x00218U
#define CMN_PLL0_INTDIV_M0		0x00240U
#define CMN_PLL0_FRACDIVL_M0		0x00244U
#define CMN_PLL0_FRACDIVH_M0		0x00248U
#define CMN_PLL0_HIGH_THR_M0		0x0024cU
#define CMN_PLL0_DSM_DIAG_M0		0x00250U
#define CMN_PLL0_SS_CTRL1_M0		0x00260U
#define CMN_PLL0_SS_CTRL2_M0		0x00264U
#define CMN_PLL0_SS_CTRL3_M0		0x00268U
#define CMN_PLL0_SS_CTRL4_M0		0x0026cU
#define CMN_PLL0_LOCK_REFCNT_START	0x00270U
#define CMN_TXPUCAL_TUNE		0x0040cU
#define CMN_TXPDCAL_TUNE		0x0042cU
#define CMN_PDIAG_PLL0_CTRL_M0		0x00680U
#define CMN_PDIAG_PLL0_CLK_SEL_M0	0x00684U
#define CMN_PDIAG_PLL0_CP_PADJ_M0	0x00690U
#define CMN_PDIAG_PLL0_CP_IADJ_M0	0x00694U
#define CMN_PDIAG_PLL0_FILT_PADJ_M0	0x00698U
#define CMN_DIAG_BIAS_OVRD1		0x00784U

#define TX_TXCC_CTRL			0x10100U
#define TX_TXCC_CPOST_MULT_00		0x10130U
#define DRV_DIAG_TX_DRV			0x10318U
#define XCVR_DIAG_PLLDRC_CTRL		0x10394U
#define XCVR_DIAG_HSCLK_SEL		0x10398U
#define XCVR_DIAG_HSCLK_DIV		0x1039cU
#define XCVR_DIAG_PSC_OVRD		0x103acU
#define TX_PSC_A0			0x10400U
#define TX_PSC_A1			0x10404U
#define TX_PSC_A2			0x10408U
#define TX_PSC_A3			0x1040cU
#define TX_PSC_CAL			0x10418U
#define TX_PSC_RDY			0x1041cU

#define RX_PSC_A0			0x20000U
#define RX_PSC_A1			0x20004U
#define RX_PSC_A2			0x20008U
#define RX_PSC_A3			0x2000cU
#define RX_PSC_CAL			0x20018U
#define RX_PSC_RDY			0x2001cU
#define RX_CDRLF_CNFG			0x20200U
#define RX_CDRLF_CNFG3			0x20208U
#define RX_SIGDET_HL_FILT_TMR		0x20240U
#define RX_REE_GCSM1_CTRL		0x20420U
#define RX_REE_GCSM1_EQENM_PH1		0x20424U
#define RX_REE_GCSM1_EQENM_PH2		0x20428U
#define RX_REE_ATTEN_THR		0x20524U
#define RX_REE_TAP1_CLIP		0x205c4U
#define RX_REE_TAP2TON_CLIP		0x205c8U
#define RX_REE_SMGM_CTRL1		0x205dcU
#define RX_REE_SMGM_CTRL2		0x205e0U
#define RX_DIAG_DFE_CTRL		0x20780U
#define RX_DIAG_DFE_AMP_TUNE_2		0x20788U
#define RX_DIAG_DFE_AMP_TUNE_3		0x2078cU
#define RX_DIAG_NQST_CTRL		0x20794U
#define RX_DIAG_SIGDET_TUNE		0x207a0U
#define RX_DIAG_PI_RATE			0x207d0U
#define RX_DIAG_PI_CAP			0x207d4U
#define RX_DIAG_ACYA			0x207fcU

#define PHY_PLL_CFG			0x30038U
#define PHY_PLL_CFG_SINGLE_PLL0		0x0U
#define PHY_PIPE_CMN_CTRL2		0x3003cU
#define PHY_PIPE_USB3_GEN2_PRE_CFG0	0x30080U
#define PHY_PIPE_USB3_GEN2_POST_CFG0	0x30088U
#define PHY_PIPE_USB3_GEN2_POST_CFG1	0x3008cU

#define PHY_PMA_CMN_CTRL1		0x38000U
#define  PHY_PMA_CMN_READY		BIT(0)
#define PHY_CMN_READY_POLL_US		100U
#define PHY_CMN_READY_TIMEOUT_US	100000U

/* Wrapper / link-layer bridge registers (resets are active-low) */
#define WRAP_PSU_RST_0			0x40034U
#define WRAP_PSU_RST_1			0x4003cU
#define WRAP_PSU_CFG			0x4004cU
#define WRAP_PSU_CFG_PCIE		0x2100U
#define WRAP_PSU_CFG_USB3		0x2104U
#define WRAP_PSU1_MODE			0x40100U
#define WRAP_PSU_RST_2			0x40250U
#define WRAP_PSU_RST_3			0x40254U
#define WRAP_PSU_RST_4			0x40258U
#define WRAP_PSU0_MODE			0x402b0U
#define WRAP_PSU_MODE_USB3		0x1U
#define WRAP_PSU_MODE_PCIE		0x2U

#define WRAP_GSD0_CLK_SEL		0x40034U
#define WRAP_GSD0_LANE_EN		0x40214U
#define WRAP_GSD0_MODE			0x4021cU
#define WRAP_GSD0_MODE_SGMII		0x5U
#define WRAP_GSD0_RST_0			0x40250U
#define WRAP_GSD0_RST_1			0x40254U
#define WRAP_GSD0_RST_2			0x40258U
#define WRAP_GSD0_RST_3			0x4026cU
#define WRAP_GSD0_RST_4			0x40270U

#define WRAP_GSD1_CLK_SEL		0x40004U
#define WRAP_GSD1_MODE			0x40084U
#define WRAP_GSD1_MODE_SGMII		0xb04U
#define WRAP_GSD1_RST_0			0x4008cU
#define WRAP_GSD1_RST_1			0x40090U
#define WRAP_GSD1_RST_2			0x40094U
#define WRAP_GSD1_RST_3			0x40098U
#define WRAP_GSD1_LANE_EN		0x402b4U

#define WRAP_GSD_CLK_SEL_100M		0x3U
#define WRAP_RESET_PULSE_US		10U

struct pe2204_phy_reg {
	u32 off;
	u32 val;
};

struct pe2204_phy_cfg {
	const struct pe2204_phy_reg *reset;
	size_t reset_len;
	const struct pe2204_phy_reg *pre;
	size_t pre_len;
	const struct pe2204_phy_reg *core;
	size_t core_len;
	const struct pe2204_phy_reg *post;
	size_t post_len;
	u32 psu_mode_reg;
};

struct pe2204_serdes_phy {
	void __iomem *base;
	const struct pe2204_phy_cfg *cfg;
	bool initialized;
};

static const struct pe2204_phy_reg pe2204_usb3_core_regs[] = {
	{ PHY_PLL_CFG, PHY_PLL_CFG_SINGLE_PLL0 },
	{ CMN_PDIAG_PLL0_CLK_SEL_M0, 0x8600 },
	{ XCVR_DIAG_HSCLK_SEL, 0x0 },
	{ XCVR_DIAG_HSCLK_DIV, 0x1 },
	{ XCVR_DIAG_PLLDRC_CTRL, 0x41 },
	{ PHY_PIPE_USB3_GEN2_PRE_CFG0, 0xa0a },
	{ PHY_PIPE_USB3_GEN2_POST_CFG0, 0x1000 },
	{ PHY_PIPE_USB3_GEN2_POST_CFG1, 0x10 },
	{ CMN_PLL0_DSM_DIAG_M0, 0x4 },
	{ CMN_PLL0_VCOCAL_REFTIM_START, 0xc5e },
	{ CMN_PLL0_VCOCAL_TCTRL, 0x3 },
	{ CMN_PDIAG_PLL0_CP_PADJ_M0, 0x509 },
	{ CMN_PDIAG_PLL0_CP_IADJ_M0, 0xf00 },
	{ CMN_PDIAG_PLL0_FILT_PADJ_M0, 0xf08 },
	{ CMN_PLL0_INTDIV_M0, 0x64 },
	{ CMN_PLL0_FRACDIVL_M0, 0x0 },
	{ CMN_PLL0_FRACDIVH_M0, 0x2 },
	{ CMN_PLL0_HIGH_THR_M0, 0x44 },
	{ CMN_PLL0_SS_CTRL1_M0, 0x1 },
	{ CMN_PLL0_SS_CTRL2_M0, 0xe0 },
	{ CMN_PLL0_SS_CTRL3_M0, 0x7f },
	{ CMN_PLL0_SS_CTRL4_M0, 0xd },
	{ CMN_PDIAG_PLL0_CTRL_M0, 0x2 },
	{ CMN_PLL0_LOCK_REFCNT_START, 0xc7 },
	{ CMN_CDIAG_CDB_PWRI_OVRD, 0x8200 },
	{ CMN_CDIAG_XCVRC_PWRI_OVRD, 0x8200 },
	{ CMN_DIAG_BIAS_OVRD1, 0x3400 },
	{ TX_PSC_A0, 0x2ff },
	{ TX_PSC_A1, 0x6af },
	{ TX_PSC_A2, 0x6ae },
	{ TX_PSC_A3, 0x6ae },
	{ RX_PSC_A0, 0xd1d },
	{ RX_PSC_A1, 0xd1d },
	{ RX_PSC_A2, 0xd00 },
	{ RX_PSC_A3, 0x500 },
	{ TX_PSC_CAL, 0x0 },
	{ TX_PSC_RDY, 0x0 },
	{ RX_PSC_CAL, 0x10f },
	{ RX_PSC_RDY, 0x0 },
	{ TX_TXCC_CTRL, 0x2aa0 },
	{ RX_SIGDET_HL_FILT_TMR, 0x13 },
	{ RX_REE_GCSM1_CTRL, 0x0 },
	{ RX_REE_ATTEN_THR, 0xc02 },
	{ RX_REE_SMGM_CTRL1, 0x330 },
	{ RX_REE_SMGM_CTRL2, 0x300 },
	{ XCVR_DIAG_PSC_OVRD, 0x3 },
	{ RX_DIAG_SIGDET_TUNE, 0x5 },
	{ RX_DIAG_NQST_CTRL, 0xf9 },
	{ RX_DIAG_DFE_AMP_TUNE_2, 0xc01 },
	{ RX_DIAG_DFE_AMP_TUNE_3, 0x2 },
	{ RX_DIAG_PI_CAP, 0x0 },
	{ RX_DIAG_PI_RATE, 0x31 },
	{ RX_DIAG_ACYA, 0x1 },
	{ RX_REE_TAP1_CLIP, 0x19 },
	{ RX_REE_TAP2TON_CLIP, 0x19 },
	{ RX_CDRLF_CNFG, 0x18c },
	{ RX_CDRLF_CNFG3, 0x3 },
};

static const struct pe2204_phy_reg pe2204_psu_reset_regs[] = {
	{ WRAP_PSU_RST_3, 0x0 },
	{ WRAP_PSU_RST_4, 0x0 },
	{ WRAP_PSU_RST_2, 0x0 },
	{ WRAP_PSU_RST_0, 0x0 },
	{ WRAP_PSU_RST_1, 0x0 },
};

static const struct pe2204_phy_reg pe2204_psu_pre_regs[] = {
	{ WRAP_PSU_RST_2, 0x1 },
	{ WRAP_PSU_RST_0, 0x1 },
	{ WRAP_PSU_RST_1, 0x1 },
};

static const struct pe2204_phy_reg pe2204_psu_post_regs[] = {
	{ WRAP_PSU_RST_3, 0x1 },
	{ WRAP_PSU_RST_4, 0x1 },
};

/*
 * PCIe mode uses hardware default Torrent PLL/lane programming and leaves
 * WRAP_PSU_RST_0 asserted (USB3-only pipe/wrapper reset).
 */
static const struct pe2204_phy_reg pe2204_psu_pcie_post_regs[] = {
	{ WRAP_PSU_RST_2, 0x1 },
	{ WRAP_PSU_RST_1, 0x1 },
	{ WRAP_PSU_RST_3, 0x1 },
	{ WRAP_PSU_RST_4, 0x1 },
};

static const struct pe2204_phy_reg pe2204_sgmii_core_regs[] = {
	{ PHY_PLL_CFG, PHY_PLL_CFG_SINGLE_PLL0 },
	{ CMN_PDIAG_PLL0_CLK_SEL_M0, 0x601 },
	{ XCVR_DIAG_HSCLK_SEL, 0x0 },
	{ XCVR_DIAG_HSCLK_DIV, 0x3 },
	{ XCVR_DIAG_PLLDRC_CTRL, 0x13 },
	{ PHY_PIPE_CMN_CTRL2, 0x2 },
	{ CMN_DIAG_BIAS_OVRD1, 0x3700 },
	{ CMN_TXPUCAL_TUNE, 0x8 },
	{ CMN_TXPDCAL_TUNE, 0x8 },
	{ TX_PSC_A0, 0xf3 },
	{ TX_PSC_A1, 0x4a2 },
	{ TX_PSC_A2, 0x4a2 },
	{ RX_PSC_A0, 0x91d },
	{ RX_PSC_A1, 0x900 },
	{ RX_PSC_A2, 0x100 },
	{ TX_TXCC_CPOST_MULT_00, 0x0 },
	{ DRV_DIAG_TX_DRV, 0xb3 },
	{ RX_REE_GCSM1_EQENM_PH1, 0x3c7 },
	{ RX_REE_GCSM1_EQENM_PH2, 0x1c7 },
	{ RX_DIAG_DFE_CTRL, 0x0 },
	{ RX_REE_TAP1_CLIP, 0x19 },
	{ RX_REE_TAP2TON_CLIP, 0x19 },
	{ RX_DIAG_NQST_CTRL, 0x98 },
	{ RX_DIAG_PI_RATE, 0x10 },
	{ RX_DIAG_ACYA, 0x1 },
};

static const struct pe2204_phy_reg pe2204_gsd0_reset_regs[] = {
	{ WRAP_GSD0_RST_1, 0x0 },
	{ WRAP_GSD0_LANE_EN, 0x0 },
	{ WRAP_GSD0_RST_3, 0x0 },
	{ WRAP_GSD0_RST_0, 0x0 },
	{ WRAP_GSD0_RST_2, 0x0 },
	{ WRAP_GSD0_RST_4, 0x0 },
};

static const struct pe2204_phy_reg pe2204_gsd0_pre_regs[] = {
	{ WRAP_GSD0_CLK_SEL, WRAP_GSD_CLK_SEL_100M },
	{ WRAP_GSD0_MODE, WRAP_GSD0_MODE_SGMII },
	{ WRAP_GSD0_LANE_EN, 0x1 },
	{ WRAP_GSD0_RST_4, 0x1 },
	{ WRAP_GSD0_RST_2, 0x1 },
	{ WRAP_GSD0_RST_0, 0x1 },
	{ WRAP_GSD0_RST_3, 0x1 },
};

static const struct pe2204_phy_reg pe2204_gsd0_post_regs[] = {
	{ WRAP_GSD0_RST_1, 0x1 },
};

static const struct pe2204_phy_reg pe2204_gsd1_reset_regs[] = {
	{ WRAP_GSD1_RST_0, 0x0 },
	{ WRAP_GSD1_LANE_EN, 0x0 },
	{ WRAP_GSD1_RST_1, 0x0 },
	{ WRAP_GSD1_RST_3, 0x0 },
	{ WRAP_GSD1_RST_2, 0x0 },
};

static const struct pe2204_phy_reg pe2204_gsd1_pre_regs[] = {
	{ WRAP_GSD1_CLK_SEL, WRAP_GSD_CLK_SEL_100M },
	{ WRAP_GSD1_MODE, WRAP_GSD1_MODE_SGMII },
	{ WRAP_GSD1_RST_2, 0x1 },
	{ WRAP_GSD1_RST_3, 0x1 },
	{ WRAP_GSD1_RST_1, 0x1 },
	{ WRAP_GSD1_LANE_EN, 0x1 },
};

static const struct pe2204_phy_reg pe2204_gsd1_post_regs[] = {
	{ WRAP_GSD1_RST_0, 0x1 },
};

static const struct pe2204_phy_cfg pe2204_psu0_cfg = {
	.reset = pe2204_psu_reset_regs,
	.reset_len = ARRAY_SIZE(pe2204_psu_reset_regs),
	.pre = pe2204_psu_pre_regs,
	.pre_len = ARRAY_SIZE(pe2204_psu_pre_regs),
	.core = pe2204_usb3_core_regs,
	.core_len = ARRAY_SIZE(pe2204_usb3_core_regs),
	.post = pe2204_psu_post_regs,
	.post_len = ARRAY_SIZE(pe2204_psu_post_regs),
	.psu_mode_reg = WRAP_PSU0_MODE,
};

static const struct pe2204_phy_cfg pe2204_psu1_cfg = {
	.reset = pe2204_psu_reset_regs,
	.reset_len = ARRAY_SIZE(pe2204_psu_reset_regs),
	.pre = pe2204_psu_pre_regs,
	.pre_len = ARRAY_SIZE(pe2204_psu_pre_regs),
	.core = pe2204_usb3_core_regs,
	.core_len = ARRAY_SIZE(pe2204_usb3_core_regs),
	.post = pe2204_psu_post_regs,
	.post_len = ARRAY_SIZE(pe2204_psu_post_regs),
	.psu_mode_reg = WRAP_PSU1_MODE,
};

static const struct pe2204_phy_cfg pe2204_gsd0_cfg = {
	.reset = pe2204_gsd0_reset_regs,
	.reset_len = ARRAY_SIZE(pe2204_gsd0_reset_regs),
	.pre = pe2204_gsd0_pre_regs,
	.pre_len = ARRAY_SIZE(pe2204_gsd0_pre_regs),
	.core = pe2204_sgmii_core_regs,
	.core_len = ARRAY_SIZE(pe2204_sgmii_core_regs),
	.post = pe2204_gsd0_post_regs,
	.post_len = ARRAY_SIZE(pe2204_gsd0_post_regs),
};

static const struct pe2204_phy_cfg pe2204_gsd1_cfg = {
	.reset = pe2204_gsd1_reset_regs,
	.reset_len = ARRAY_SIZE(pe2204_gsd1_reset_regs),
	.pre = pe2204_gsd1_pre_regs,
	.pre_len = ARRAY_SIZE(pe2204_gsd1_pre_regs),
	.core = pe2204_sgmii_core_regs,
	.core_len = ARRAY_SIZE(pe2204_sgmii_core_regs),
	.post = pe2204_gsd1_post_regs,
	.post_len = ARRAY_SIZE(pe2204_gsd1_post_regs),
};

static void pe2204_phy_write_seq(void __iomem *base,
				 const struct pe2204_phy_reg *seq, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++)
		writel(seq[i].val, base + seq[i].off);
}

static int pe2204_serdes_phy_set_mode(struct phy *phy, enum phy_mode mode,
				      int submode)
{
	struct pe2204_serdes_phy *priv = phy_get_drvdata(phy);

	if (priv->cfg->psu_mode_reg) {
		switch (mode) {
		case PHY_MODE_PCIE:
		case PHY_MODE_USB_HOST_SS:
		case PHY_MODE_USB_HOST:
			if (submode)
				return -EOPNOTSUPP;
			break;
		default:
			return -EOPNOTSUPP;
		}
		bool is_pcie = mode == PHY_MODE_PCIE;
		bool cur_pcie = phy->attrs.mode == PHY_MODE_PCIE;

		if (phy->init_count && is_pcie != cur_pcie)
			return -EBUSY;
		return 0;
	}

	if (mode != PHY_MODE_ETHERNET ||
	    (submode != PHY_INTERFACE_MODE_SGMII &&
	     submode != PHY_INTERFACE_MODE_NA))
		return -EOPNOTSUPP;

	return 0;
}

static int pe2204_serdes_phy_init(struct phy *phy)
{
	struct pe2204_serdes_phy *priv = phy_get_drvdata(phy);
	const struct pe2204_phy_cfg *cfg = priv->cfg;
	u32 val;
	int ret;

	if (priv->initialized &&
	    (readl(priv->base + PHY_PMA_CMN_CTRL1) & PHY_PMA_CMN_READY))
		return 0;

	/*
	 * Assert all wrapper resets before programming the Torrent core so
	 * warm reboot and kexec start from the same clean state as cold boot.
	 */
	pe2204_phy_write_seq(priv->base, cfg->reset, cfg->reset_len);
	readl(priv->base + cfg->reset[cfg->reset_len - 1].off);
	usleep_range(WRAP_RESET_PULSE_US, WRAP_RESET_PULSE_US * 2);

	if (phy->attrs.mode == PHY_MODE_PCIE) {
		writel(WRAP_PSU_CFG_PCIE, priv->base + WRAP_PSU_CFG);
		writel(WRAP_PSU_MODE_PCIE, priv->base + cfg->psu_mode_reg);
		pe2204_phy_write_seq(priv->base, pe2204_psu_pcie_post_regs,
				     ARRAY_SIZE(pe2204_psu_pcie_post_regs));
	} else {
		if (cfg->psu_mode_reg) {
			writel(WRAP_PSU_CFG_USB3, priv->base + WRAP_PSU_CFG);
			writel(WRAP_PSU_MODE_USB3,
			       priv->base + cfg->psu_mode_reg);
		}

		pe2204_phy_write_seq(priv->base, cfg->pre, cfg->pre_len);
		pe2204_phy_write_seq(priv->base, cfg->core, cfg->core_len);
		pe2204_phy_write_seq(priv->base, cfg->post, cfg->post_len);
	}

	ret = readl_poll_timeout(priv->base + PHY_PMA_CMN_CTRL1, val,
				 val & PHY_PMA_CMN_READY,
				 PHY_CMN_READY_POLL_US,
				 PHY_CMN_READY_TIMEOUT_US);
	if (!ret)
		priv->initialized = true;

	return ret;
}

static int pe2204_serdes_phy_power_on(struct phy *phy)
{
	struct pe2204_serdes_phy *priv = phy_get_drvdata(phy);
	const struct pe2204_phy_cfg *cfg = priv->cfg;
	u32 val;

	if (cfg->psu_mode_reg || !cfg->post_len)
		return 0;

	/*
	 * Pulse the SGMII lane reset after the external PHY has exited
	 * reset so the Torrent RX datapath locks cleanly on cold boot.
	 */
	writel(0x0, priv->base + cfg->post[0].off);
	readl(priv->base + cfg->post[0].off);
	usleep_range(WRAP_RESET_PULSE_US, WRAP_RESET_PULSE_US * 2);
	pe2204_phy_write_seq(priv->base, cfg->post, cfg->post_len);

	return readl_poll_timeout(priv->base + PHY_PMA_CMN_CTRL1, val,
				  val & PHY_PMA_CMN_READY,
				  PHY_CMN_READY_POLL_US,
				  PHY_CMN_READY_TIMEOUT_US);
}

static const struct phy_ops pe2204_serdes_phy_ops = {
	.init = pe2204_serdes_phy_init,
	.power_on = pe2204_serdes_phy_power_on,
	.set_mode = pe2204_serdes_phy_set_mode,
	.owner = THIS_MODULE,
};

static int pe2204_serdes_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pe2204_serdes_phy *priv;
	struct phy_provider *provider;
	struct phy *phy;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->cfg = device_get_match_data(dev);
	if (!priv->cfg)
		return -EINVAL;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	phy = devm_phy_create(dev, NULL, &pe2204_serdes_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id pe2204_serdes_phy_of_match[] = {
	{ .compatible = "phytium,pe2204-psu0-phy", .data = &pe2204_psu0_cfg },
	{ .compatible = "phytium,pe2204-psu1-phy", .data = &pe2204_psu1_cfg },
	{ .compatible = "phytium,pe2204-gsd0-phy", .data = &pe2204_gsd0_cfg },
	{ .compatible = "phytium,pe2204-gsd1-phy", .data = &pe2204_gsd1_cfg },
	{ }
};
MODULE_DEVICE_TABLE(of, pe2204_serdes_phy_of_match);

static struct platform_driver pe2204_serdes_phy_driver = {
	.driver = {
		.name = "phytium-pe2204-serdes-phy",
		.of_match_table = pe2204_serdes_phy_of_match,
	},
	.probe = pe2204_serdes_phy_probe,
};
module_platform_driver(pe2204_serdes_phy_driver);

MODULE_DESCRIPTION("Phytium PE2204 Cadence Torrent SerDes PHY Driver");
MODULE_LICENSE("GPL");
