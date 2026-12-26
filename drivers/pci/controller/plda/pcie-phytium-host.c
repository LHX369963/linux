// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 PLDA XpressRICH3 PCIe Host Controller Driver
 *
 * Initializes the PE2204 Host PCIe Bridge (HPB), PLDA XpressRICH3 root ports,
 * SerDes PHY wrappers, ATR translation windows, and OCN/ITS MSI routing, then
 * delegates ECAM enumeration to the generic pci-host-common framework.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pci-ecam.h>
#include <linux/pci_regs.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#include "../pci-host-common.h"
#include "pcie-plda.h"

/* PE2204 port stride in the 0x31000000..0x310bffff PLDA register block */
#define PE2204_PORT_STRIDE			0x20000U
#define PE2204_FUNC_STRIDE			0x4000U

/* PE2204-specific PLDA XpressRICH3 bridge registers (GEN_SETTINGS at 0x080) */
#define PE2204_GEN_BUF_SCALE_MASK		GENMASK(3, 1)
#define PE2204_GEN_LANE_REV			BIT(7)
#define PE2204_GEN_WIDTH_MASK			GENMASK(11, 8)
#define PE2204_GEN_WIDTH_X1			0U
#define PE2204_GEN_WIDTH_X2			1U
#define PE2204_GEN_WIDTH_X4			3U
#define PE2204_GEN_SPEED_MASK			GENMASK(14, 12)
#define PE2204_GEN_SPEED_GEN1			0U
#define PE2204_GEN_SPEED_GEN2			1U
#define PE2204_GEN_SPEED_GEN3			3U
/* Bits [31:15] preserve PBF firmware defaults for PE2204 XpressRICH3 RP mode */
#define PE2204_GEN_RP_BASE_CFG			(0x60080000U | \
						 PE2204_GEN_LANE_REV | \
						 FIELD_PREP(PE2204_GEN_BUF_SCALE_MASK, 3) | \
						 RP_ENABLE)

#define PE2204_LTSSM_CTRL			0x084U
#define PE2204_LTSSM_HOLD			BIT(2)

#define PE2204_VC_CRED				0x090U
#define PE2204_VC_CRED_HI			0x094U
#define PE2204_VC_CRED_PH_MASK			GENMASK(7, 0)
#define PE2204_VC_CRED_PD_MASK			GENMASK(19, 8)
#define PE2204_VC_CRED_NPH_MASK			GENMASK(27, 20)
#define PE2204_VC_CRED_NPD_LO_MASK		GENMASK(31, 28)
#define PE2204_VC_CRED_LO(ph, pd, nph, npd_lo)	\
	(FIELD_PREP(PE2204_VC_CRED_PH_MASK, (ph)) | \
	 FIELD_PREP(PE2204_VC_CRED_PD_MASK, (pd)) | \
	 FIELD_PREP(PE2204_VC_CRED_NPH_MASK, (nph)) | \
	 FIELD_PREP(PE2204_VC_CRED_NPD_LO_MASK, (npd_lo)))

#define PE2204_PCI_IDS_DW0			0x098U
#define PE2204_PCI_PM_CTRL			0x0c8U
#define PE2204_PCI_PM_CTRL_VAL			BIT(20)
#define PE2204_PCI_LINK_CTRL			0x0ccU
#define PE2204_PCI_LINK_CTRL_VAL		0x62U
#define PE2204_PORT0_MISC_D4			0x0d4U
#define PE2204_PORT0_MISC_D4_VAL		0x80005000U
#define PE2204_PORT0_MISC_140			0x140U
#define PE2204_PHYMAC_CFG			0x33cU
#define PE2204_PHYMAC_EQ_PH23			BIT(0)

#define PE2204_BAR0_MASK_LO			(CONFIG_SPACE_ADDR_OFFSET + PCI_BASE_ADDRESS_0)
#define PE2204_BAR0_MASK_HI			(CONFIG_SPACE_ADDR_OFFSET + PCI_BASE_ADDRESS_1)
#define PE2204_BAR0_MASK_LO_VAL			0xfffff00cU
#define PE2204_PCIE_CAP_OFF			(CONFIG_SPACE_ADDR_OFFSET + 0x80U)
#define PE2204_PCIE_DEVCTL			(PE2204_PCIE_CAP_OFF + PCI_EXP_DEVCTL)
#define PE2204_PCIE_SLTCTL			(PE2204_PCIE_CAP_OFF + PCI_EXP_SLTCTL)
#define PE2204_PCIE_SLTCTL_VAL			0x1587U

/* ATR window mask registers (PE2204 XpressRICH3 extension) */
#define PE2204_ATR_SRC_ADDR_MASK		GENMASK(31, 12)
#define PE2204_ATR_TRSL_MASK_LOW		0x18U
#define PE2204_ATR_TRSL_MASK_HIGH		0x1cU
#define PE2204_ATR_TRSLID_PCIE_IO		0x20001U

/* HPB registers (PEU0 at +0x0000, PEU1 at +0x1000) */
#define PE2204_HPB_STRIDE			0x1000U
#define PE2204_HPB_INT_EN			0x004U
#define PE2204_HPB_INTX_EN_ALL			0x0fU
#define PE2204_HPB_MSI_EN			0x200U
#define PE2204_HPB_MSI_EN_PEU0			0x03U
#define PE2204_HPB_MSI_EN_PEU1			0x0fU
#define PE2204_HPB_MSI64_HI_ADDR		0x208U
#define PE2204_HPB_MSI64_LO_ADDR		0x20cU
#define PE2204_HPB_CLK_CTRL			0x550U
#define PE2204_HPB_CLK_CTRL_EN_ALL		0x0fU
#define PE2204_HPB_ARB_0			0x630U
#define PE2204_HPB_ARB_1			0x634U
#define PE2204_HPB_ARB_MASK			0xf0fff0ffU
#define PE2204_HPB_BIF_MODE			0x800U
#define PE2204_HPB_BIF_X4			0U
#define PE2204_HPB_BIF_X1X1X2			1U
#define PE2204_HPB_BIF_X1X1X1X1			2U
#define PE2204_HPB_PCIE_MODE_SEL		0x804U
#define PE2204_HPB_BIF_LANE_EN			0x808U
#define PE2204_HPB_BIF_LANE_X1X1X2		0x0cU
#define PE2204_HPB_BIF_LANE_X1X1X1X1		0x0eU
#define PE2204_HPB_PEU1_MISC			0x820U
#define PE2204_HPB_PEU1_MISC_EN			0xf0U
#define PE2204_HPB_PEU1_PHY_REL			0xa00U
#define PE2204_HPB_PEU1_PHY_REL_ALL		0x1fU
#define PE2204_HPB_CLK_STATUS			0xa08U
#define PE2204_HPB_CLK_PEU0_BASE		(BIT(0) | BIT(3))
#define PE2204_HPB_CLK_PEU1_X4			0x57U
#define PE2204_HPB_CLK_PEU1_X1X1X2		0xf7U
#define PE2204_HPB_CLK_PEU1_X1X1X1X1		0xffU
#define PE2204_HPB_PEU1_PWR_OFF			0xb10U
#define PE2204_PEU0_PORTS_MASK			0x03U
#define PE2204_PEU1_PORTS_MASK			0x0fU
#define PE2204_PEU1_PORTS_X1X1X2		(BIT(0) | BIT(2) | BIT(3))

/* PEU1 Cadence Torrent PHY (16-bit word-addressed: byte_off = reg << 1) */
#define PE2204_PEU1_PHY_PLL_CFG			(0x18000U + (0x000eU << 1))
#define PE2204_PEU1_PHY_PLL0_CLK_SEL_M0		(0x01a1U << 1)
#define PE2204_PEU1_PHY_TX_LANE(ln, reg)	(0x8000U + ((ln) * 0x400U) + ((reg) << 1))
#define PE2204_PEU1_XCVR_DIAG_PLLDRC_CTRL	0x00e5U
#define PE2204_PEU1_XCVR_DIAG_HSCLK_SEL		0x00e6U
#define PE2204_PEU1_XCVR_DIAG_HSCLK_DIV		0x00e7U

/* GICv3 ITS MSI doorbell (GITS_TRANSLATER page = ITS base + 0x10000) and OCN MSI block */
#define PE2204_GITS_TRANSLATER_PAGE_OFF		0x10000U
#define PE2204_GITS_TRANSLATER_PAGE_DFLT	0x30830000U
#define PE2204_OCN_MSI_CTRL			0x00U
#define PE2204_OCN_MSI_CTRL_EN			BIT(16)
#define PE2204_OCN_MSI_ADDR_LO			0x04U
#define PE2204_OCN_MSI_ADDR_HI			0x08U
#define PE2204_OCN_ROUTE_MASK			0x0cU

#define PE2204_CLK_POLL_TIMEOUT_US		10000U

struct pe2204_pcie {
	struct device *dev;
	void __iomem *hpb;
	void __iomem *ports;
	struct phy *psu0_phy;
	struct phy *psu1_phy;
	void __iomem *peu1_phy;
	void __iomem *ocn_msi;
	struct gpio_desc *perst_gpio;
	u64 gits_page;
	u32 peu0_ports;
	u32 peu1_ports;
	u32 max_link_speed;
};

struct pe2204_atr_win {
	u32 idx;
	u64 src;
	u64 trsl;
	u32 bits;
	u32 param;
};

static const struct pe2204_atr_win pe2204_outbound_wins[] = {
	/* Outbound 0: ECAM config space at 0x4000_0000 (256 MiB) */
	{ 0, 0x40000000ULL, 0x40000000ULL, 28, PCIE_CONFIG_INTERFACE },
	/* Outbound 3: PCIe I/O space at 0x5000_0000 (128 MiB) */
	{ 3, 0x50000000ULL, 0ULL, 27, PE2204_ATR_TRSLID_PCIE_IO },
	/* Outbound 4: PCIe 32-bit MEM at 0x5800_0000 (128 MiB) */
	{ 4, 0x58000000ULL, 0x58000000ULL, 27, PCIE_TX_RX_INTERFACE },
	/* Outbound 5: PCIe 32-bit MEM at 0x6000_0000 (512 MiB) */
	{ 5, 0x60000000ULL, 0x60000000ULL, 29, PCIE_TX_RX_INTERFACE },
	/* Outbound 6: PCIe 64-bit prefetchable MEM at 0x10_0000_0000 (64 GiB) */
	{ 6, 0x1000000000ULL, 0x1000000000ULL, 36, PCIE_TX_RX_INTERFACE },
};

static void __iomem *pe2204_port_base(struct pe2204_pcie *pcie, unsigned int idx)
{
	return pcie->ports + idx * PE2204_PORT_STRIDE;
}

static void __iomem *pe2204_hpb_base(struct pe2204_pcie *pcie, unsigned int unit)
{
	return pcie->hpb + unit * PE2204_HPB_STRIDE;
}

static u32 pe2204_atr_src_low(u32 base, u32 bits)
{
	return (base & PE2204_ATR_SRC_ADDR_MASK) |
	       FIELD_PREP(ATR_SIZE_MASK, bits - 1) |
	       ATR_IMPL_ENABLE;
}

static void pe2204_pcie_write_atr(void __iomem *base, u32 table_off,
				  const struct pe2204_atr_win *w)
{
	u32 off = w->idx * ATR_ENTRY_SIZE;
	void __iomem *win = base + table_off + off;
	u64 mask = -(1ULL << w->bits);

	writel(upper_32_bits(w->src),
	       win + (ATR0_AXI4_SLV0_SRC_ADDR - ATR0_AXI4_SLV0_SRCADDR_PARAM));
	writel(lower_32_bits(w->trsl),
	       win + (ATR0_AXI4_SLV0_TRSL_ADDR_LSB - ATR0_AXI4_SLV0_SRCADDR_PARAM));
	writel(upper_32_bits(w->trsl),
	       win + (ATR0_AXI4_SLV0_TRSL_ADDR_UDW - ATR0_AXI4_SLV0_SRCADDR_PARAM));
	writel(w->param,
	       win + (ATR0_AXI4_SLV0_TRSL_PARAM - ATR0_AXI4_SLV0_SRCADDR_PARAM));
	writel(lower_32_bits(mask), win + PE2204_ATR_TRSL_MASK_LOW);
	writel(upper_32_bits(mask), win + PE2204_ATR_TRSL_MASK_HIGH);
	/* Enable the ATR window only after all address/mask registers are set */
	writel(pe2204_atr_src_low(lower_32_bits(w->src), w->bits), win);
}

static void pe2204_pcie_setup_windows(void __iomem *base)
{
	static const struct pe2204_atr_win inbound = {
		.idx = 0,
		.src = 0ULL,
		.trsl = 0ULL,
		.bits = 44,
		.param = TRSL_ID_AXI4_MASTER_0,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe2204_outbound_wins); i++)
		pe2204_pcie_write_atr(base, ATR0_AXI4_SLV0_SRCADDR_PARAM,
				      &pe2204_outbound_wins[i]);

	/* Inbound 0: full 44-bit PCIe-to-AXI4 DMA window (16 TiB) */
	writel(PE2204_BAR0_MASK_LO_VAL, base + PE2204_BAR0_MASK_LO);
	writel(U32_MAX, base + PE2204_BAR0_MASK_HI);
	pe2204_pcie_write_atr(base, ATR0_PCIE_WIN0_SRCADDR_PARAM, &inbound);
}

static void pe2204_peu1_phy_init(void __iomem *phy)
{
	unsigned int lane;

	writew(0x22U, phy + PE2204_PEU1_PHY_PLL_CFG);
	writew(0x601U, phy + PE2204_PEU1_PHY_PLL0_CLK_SEL_M0);
	for (lane = 0; lane < 4; lane++) {
		writew(0x100U,
		       phy + PE2204_PEU1_PHY_TX_LANE(lane, PE2204_PEU1_XCVR_DIAG_HSCLK_SEL));
		writew(1U, phy + PE2204_PEU1_PHY_TX_LANE(lane, PE2204_PEU1_XCVR_DIAG_HSCLK_DIV));
		writew(0x812U,
		       phy + PE2204_PEU1_PHY_TX_LANE(lane, PE2204_PEU1_XCVR_DIAG_PLLDRC_CTRL));
	}
}

static void pe2204_set_vc_credits(void __iomem *port)
{
	u32 val;

	writel(PE2204_VC_CRED_LO(7, 39, 64, 4), port + PE2204_VC_CRED);
	writel(0U, port + PE2204_VC_CRED_HI);
	val = readl(port + PE2204_PCIE_DEVCTL);
	val &= ~PCI_EXP_DEVCTL_READRQ;
	writel(val, port + PE2204_PCIE_DEVCTL);
}

static u32 pe2204_speed_field(u32 gen)
{
	switch (gen) {
	case 1:
		return PE2204_GEN_SPEED_GEN1;
	case 2:
		return PE2204_GEN_SPEED_GEN2;
	default:
		return PE2204_GEN_SPEED_GEN3;
	}
}

static unsigned int pe2204_peu1_split_mode(u32 ports_mask)
{
	if (ports_mask & BIT(1))
		return PE2204_HPB_BIF_X1X1X1X1;
	if (ports_mask & (BIT(2) | BIT(3)))
		return PE2204_HPB_BIF_X1X1X2;
	return PE2204_HPB_BIF_X4;
}

static unsigned int pe2204_unit_present_ports(unsigned int unit, unsigned int split)
{
	if (!unit)
		return PE2204_PEU0_PORTS_MASK;
	if (split == PE2204_HPB_BIF_X4)
		return BIT(0);
	return split == PE2204_HPB_BIF_X1X1X1X1 ? PE2204_PEU1_PORTS_MASK :
						  PE2204_PEU1_PORTS_X1X1X2;
}

static void pe2204_phy_exit_action(void *data)
{
	phy_exit(data);
}

static int pe2204_init_psu_phy(struct device *dev, struct phy *phy)
{
	int ret;

	if (!phy)
		return 0;

	ret = phy_set_mode(phy, PHY_MODE_PCIE);
	if (ret)
		return ret;

	ret = phy_init(phy);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, pe2204_phy_exit_action, phy);
}

static int pe2204_start_unit(struct pe2204_pcie *pcie, unsigned int unit)
{
	void __iomem *hpb = pe2204_hpb_base(pcie, unit);
	u32 active_mask = unit ? pcie->peu1_ports : pcie->peu0_ports;
	unsigned int split = unit ? pe2204_peu1_split_mode(active_mask) : 0U;
	unsigned int present, link_width, i;
	u32 target, status, val;
	int ret;

	if (unit) {
		writel(!active_mask,
		       pe2204_hpb_base(pcie, 0) + PE2204_HPB_PEU1_PWR_OFF);
		if (!active_mask)
			return 0;
	}

	writel(PE2204_HPB_CLK_CTRL_EN_ALL, hpb + PE2204_HPB_CLK_CTRL);

	present = pe2204_unit_present_ports(unit, split);

	writel(present, hpb + PE2204_HPB_PCIE_MODE_SEL);
	if (unit) {
		writel(split, hpb + PE2204_HPB_BIF_MODE);
	} else {
		void __iomem *p0 = pe2204_port_base(pcie, 0);

		val = readl(p0 + PE2204_FUNC_STRIDE + PCI_MISC);
		writel(val | PHY_FUNCTION_DIS, p0 + PE2204_FUNC_STRIDE + PCI_MISC);
		val = readl(p0 + 2 * PE2204_FUNC_STRIDE + PCI_MISC);
		writel(val | PHY_FUNCTION_DIS, p0 + 2 * PE2204_FUNC_STRIDE + PCI_MISC);
	}

	if (unit && split == PE2204_HPB_BIF_X1X1X2)
		writel(PE2204_HPB_BIF_LANE_X1X1X2, hpb + PE2204_HPB_BIF_LANE_EN);
	if (unit && split == PE2204_HPB_BIF_X1X1X1X1) {
		writel(PE2204_HPB_BIF_LANE_X1X1X1X1, hpb + PE2204_HPB_BIF_LANE_EN);
		pe2204_set_vc_credits(pe2204_port_base(pcie, 3));
	}
	if (!unit || split != PE2204_HPB_BIF_X4) {
		unsigned int base_idx = unit ? 4U : 0U;

		pe2204_set_vc_credits(pe2204_port_base(pcie, base_idx));
		pe2204_set_vc_credits(pe2204_port_base(pcie, base_idx + 1U));
	}

	if (!unit || split == PE2204_HPB_BIF_X1X1X1X1)
		link_width = PE2204_GEN_WIDTH_X1;
	else if (split == PE2204_HPB_BIF_X1X1X2)
		link_width = PE2204_GEN_WIDTH_X2;
	else
		link_width = PE2204_GEN_WIDTH_X4;
	for (i = 0; i < 4U; i++) {
		void __iomem *port;

		if (!(present & BIT(i)))
			continue;
		port = pe2204_port_base(pcie, unit * 2U + i);

		val = readl(port + PE2204_PHYMAC_CFG);
		val &= ~PE2204_PHYMAC_EQ_PH23;
		writel(val, port + PE2204_PHYMAC_CFG);

		val = PE2204_GEN_RP_BASE_CFG;
		val |= FIELD_PREP(PE2204_GEN_SPEED_MASK,
				  pe2204_speed_field(pcie->max_link_speed));
		if (!i)
			val |= FIELD_PREP(PE2204_GEN_WIDTH_MASK, link_width);
		writel(val, port + GEN_SETTINGS);
		writel(PE2204_LTSSM_HOLD, port + PE2204_LTSSM_CTRL);
	}

	if (unit) {
		val = readl(hpb + PE2204_HPB_PEU1_MISC);
		writel(val | PE2204_HPB_PEU1_MISC_EN, hpb + PE2204_HPB_PEU1_MISC);
		writel(0U, hpb + PE2204_HPB_PEU1_PHY_REL);
		usleep_range(10, 20);
		if (split) {
			pe2204_peu1_phy_init(pcie->peu1_phy);
			/* Ensure posted PHY writes complete before releasing reset */
			readw(pcie->peu1_phy + PE2204_PEU1_PHY_PLL_CFG);
		}
		writel(PE2204_HPB_PEU1_PHY_REL_ALL, hpb + PE2204_HPB_PEU1_PHY_REL);
	} else {
		if (active_mask & BIT(0)) {
			ret = pe2204_init_psu_phy(pcie->dev, pcie->psu0_phy);
			if (ret)
				return ret;
		}
		if (active_mask & BIT(1)) {
			ret = pe2204_init_psu_phy(pcie->dev, pcie->psu1_phy);
			if (ret)
				return ret;
		}
	}

	if (!unit) {
		target = PE2204_HPB_CLK_PEU0_BASE;
		if (active_mask & BIT(0))
			target |= BIT(1);
		if (active_mask & BIT(1))
			target |= BIT(2);
	} else {
		target = split == PE2204_HPB_BIF_X4 ? PE2204_HPB_CLK_PEU1_X4 :
			 split == PE2204_HPB_BIF_X1X1X2 ? PE2204_HPB_CLK_PEU1_X1X1X2 :
							  PE2204_HPB_CLK_PEU1_X1X1X1X1;
	}
	ret = readl_poll_timeout(hpb + PE2204_HPB_CLK_STATUS, status,
				 (status & target) == target,
				 10, PE2204_CLK_POLL_TIMEOUT_US);
	if (ret)
		dev_warn(pcie->dev, "PEU%u clk_status 0x%x != target 0x%x\n",
			 unit, status, target);
	return 0;
}

static void pe2204_finish_unit(struct pe2204_pcie *pcie, unsigned int unit)
{
	void __iomem *hpb = pe2204_hpb_base(pcie, unit);
	u32 active_mask = unit ? pcie->peu1_ports : pcie->peu0_ports;
	unsigned int split = unit ? pe2204_peu1_split_mode(active_mask) : 0U;
	unsigned int present, i;

	writel(lower_32_bits(pcie->gits_page), hpb + PE2204_HPB_MSI64_LO_ADDR);
	writel(upper_32_bits(pcie->gits_page), hpb + PE2204_HPB_MSI64_HI_ADDR);
	writel(readl(hpb + PE2204_HPB_ARB_0) & PE2204_HPB_ARB_MASK,
	       hpb + PE2204_HPB_ARB_0);
	if (unit)
		writel(readl(hpb + PE2204_HPB_ARB_1) & PE2204_HPB_ARB_MASK,
		       hpb + PE2204_HPB_ARB_1);

	present = pe2204_unit_present_ports(unit, split);
	for (i = 0; i < 4U; i++) {
		void __iomem *port;

		if (!(present & BIT(i)))
			continue;
		port = pe2204_port_base(pcie, unit * 2U + i);

		writel(readl(port + PE2204_PCI_LINK_CTRL) | PE2204_PCI_LINK_CTRL_VAL,
		       port + PE2204_PCI_LINK_CTRL);
		writel(readl(port + PE2204_PCI_PM_CTRL) | PE2204_PCI_PM_CTRL_VAL,
		       port + PE2204_PCI_PM_CTRL);
		writel(readl(port + PE2204_PCIE_SLTCTL) | PE2204_PCIE_SLTCTL_VAL,
		       port + PE2204_PCIE_SLTCTL);

		pe2204_pcie_setup_windows(port);
		if (!unit && !i) {
			writel(PE2204_PORT0_MISC_D4_VAL,
			       port + PE2204_PORT0_MISC_D4);
			/* Clear W1C boot-time status bits on PEU0 Port 0 */
			writel(readl(port + PE2204_PORT0_MISC_140),
			       port + PE2204_PORT0_MISC_140);
		}

		if (active_mask & BIT(i))
			writel(0U, port + PE2204_LTSSM_CTRL);
		else
			writel(U32_MAX, port + PE2204_PCI_IDS_DW0);
	}

	writel(PE2204_HPB_INTX_EN_ALL, hpb + PE2204_HPB_INT_EN);
	if (readl(pcie->ocn_msi + PE2204_OCN_ROUTE_MASK) & BIT(0))
		writel(unit ? PE2204_HPB_MSI_EN_PEU1 : PE2204_HPB_MSI_EN_PEU0,
		       hpb + PE2204_HPB_MSI_EN);
}

static void pe2204_pcie_teardown(void *data)
{
	struct pe2204_pcie *pcie = data;
	unsigned int unit, i;

	for (unit = 0; unit < 2U; unit++) {
		u32 active_mask = unit ? pcie->peu1_ports : pcie->peu0_ports;
		void __iomem *hpb = pe2204_hpb_base(pcie, unit);

		if (!active_mask)
			continue;

		writel(0U, hpb + PE2204_HPB_INT_EN);
		writel(0U, hpb + PE2204_HPB_MSI_EN);
		for (i = 0; i < 4U; i++) {
			if (active_mask & BIT(i))
				writel(PE2204_LTSSM_HOLD,
				       pe2204_port_base(pcie, unit * 2U + i) +
				       PE2204_LTSSM_CTRL);
		}
		if (unit)
			writel(0U, hpb + PE2204_HPB_PEU1_PHY_REL);
	}

	if (pcie->perst_gpio)
		gpiod_set_value_cansleep(pcie->perst_gpio, 1);
}

static void pe2204_hide_peu0_ports(struct pe2204_pcie *pcie)
{
	void __iomem *p0 = pe2204_port_base(pcie, 0);
	unsigned int i;
	u32 val;

	val = readl(p0 + PE2204_FUNC_STRIDE + PCI_MISC);
	writel(val | PHY_FUNCTION_DIS, p0 + PE2204_FUNC_STRIDE + PCI_MISC);
	val = readl(p0 + 2 * PE2204_FUNC_STRIDE + PCI_MISC);
	writel(val | PHY_FUNCTION_DIS, p0 + 2 * PE2204_FUNC_STRIDE + PCI_MISC);

	for (i = 0; i < 2U; i++) {
		void __iomem *port = pe2204_port_base(pcie, i);

		writel(PE2204_LTSSM_HOLD, port + PE2204_LTSSM_CTRL);
		writel(U32_MAX, port + PE2204_PCI_IDS_DW0);
	}
}

static u64 pe2204_pcie_get_gits_page(struct device_node *np)
{
	struct of_phandle_args arg;
	struct resource res;
	u64 page = PE2204_GITS_TRANSLATER_PAGE_DFLT;

	if (!of_map_msi_id(np, 0, NULL, &arg) && arg.np) {
		if (!of_address_to_resource(arg.np, 0, &res))
			page = res.start + PE2204_GITS_TRANSLATER_PAGE_OFF;
		of_node_put(arg.np);
	}

	return page;
}

static int pe2204_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pci_host_bridge *bridge;
	struct pe2204_pcie *pcie;
	struct resource *res;
	int ret, speed;

	bridge = devm_pci_alloc_host_bridge(dev, sizeof(*pcie));
	if (!bridge)
		return -ENOMEM;

	pcie = pci_host_bridge_priv(bridge);
	pcie->dev = dev;
	pcie->gits_page = pe2204_pcie_get_gits_page(dev->of_node);

	pcie->hpb = devm_platform_ioremap_resource_byname(pdev, "hpb");
	if (IS_ERR(pcie->hpb))
		return PTR_ERR(pcie->hpb);

	/*
	 * Use devm_ioremap() without request_mem_region() because the embedded
	 * pcie_dma0 block (0x31000400) sits inside the 0x31000000 ports window.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ports");
	if (!res)
		return -EINVAL;
	pcie->ports = devm_ioremap(dev, res->start, resource_size(res));
	if (!pcie->ports)
		return -ENOMEM;

	pcie->ocn_msi = devm_platform_ioremap_resource_byname(pdev, "ocn-msi");
	if (IS_ERR(pcie->ocn_msi))
		return PTR_ERR(pcie->ocn_msi);

	device_property_read_u32(dev, "phytium,peu0-ports", &pcie->peu0_ports);
	device_property_read_u32(dev, "phytium,peu1-ports", &pcie->peu1_ports);
	pcie->peu0_ports &= PE2204_PEU0_PORTS_MASK;
	pcie->peu1_ports &= PE2204_PEU1_PORTS_MASK;

	if (!pcie->peu0_ports && !pcie->peu1_ports) {
		dev_err(dev, "no PCIe root ports enabled in DT\n");
		return -EINVAL;
	}

	if (pcie->peu0_ports & BIT(0)) {
		pcie->psu0_phy = devm_phy_optional_get(dev, "psu0");
		if (IS_ERR(pcie->psu0_phy))
			return dev_err_probe(dev, PTR_ERR(pcie->psu0_phy),
					     "failed to get PSU0 PHY\n");
	}

	if (pcie->peu0_ports & BIT(1)) {
		pcie->psu1_phy = devm_phy_optional_get(dev, "psu1");
		if (IS_ERR(pcie->psu1_phy))
			return dev_err_probe(dev, PTR_ERR(pcie->psu1_phy),
					     "failed to get PSU1 PHY\n");
	}

	if (pcie->peu1_ports) {
		pcie->peu1_phy = devm_platform_ioremap_resource_byname(pdev, "peu1-phy");
		if (IS_ERR(pcie->peu1_phy))
			return PTR_ERR(pcie->peu1_phy);
	}

	speed = of_pci_get_max_link_speed(dev->of_node);
	pcie->max_link_speed = speed > 0 ? speed : 3;

	pcie->perst_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pcie->perst_gpio))
		return dev_err_probe(dev, PTR_ERR(pcie->perst_gpio),
				     "failed to get PERST# GPIO\n");

	if (pcie->peu0_ports) {
		ret = pe2204_start_unit(pcie, 0);
		if (ret)
			return ret;
	} else {
		pe2204_hide_peu0_ports(pcie);
	}
	ret = pe2204_start_unit(pcie, 1);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, pe2204_pcie_teardown, pcie);
	if (ret)
		return ret;

	if (pcie->perst_gpio) {
		msleep(PCIE_T_PVPERL_MS);
		gpiod_set_value_cansleep(pcie->perst_gpio, 0);
	}

	if (!(readl(pcie->ocn_msi + PE2204_OCN_ROUTE_MASK) & BIT(0))) {
		u32 val = readl(pcie->ocn_msi + PE2204_OCN_MSI_CTRL);

		writel(lower_32_bits(pcie->gits_page >> 16),
		       pcie->ocn_msi + PE2204_OCN_MSI_ADDR_LO);
		writel(upper_32_bits(pcie->gits_page >> 16),
		       pcie->ocn_msi + PE2204_OCN_MSI_ADDR_HI);
		writel(val | PE2204_OCN_MSI_CTRL_EN,
		       pcie->ocn_msi + PE2204_OCN_MSI_CTRL);
	}

	if (pcie->peu0_ports)
		pe2204_finish_unit(pcie, 0);
	if (pcie->peu1_ports)
		pe2204_finish_unit(pcie, 1);

	msleep(PCIE_RESET_CONFIG_WAIT_MS);

	return pci_host_common_init(pdev, bridge, &pci_generic_ecam_ops);
}

static void pe2204_pcie_shutdown(struct platform_device *pdev)
{
	struct pci_host_bridge *bridge = platform_get_drvdata(pdev);
	struct pe2204_pcie *pcie;

	if (!bridge)
		return;

	pcie = pci_host_bridge_priv(bridge);
	pe2204_pcie_teardown(pcie);
	phy_exit(pcie->psu0_phy);
	phy_exit(pcie->psu1_phy);
}

static const struct of_device_id pe2204_pcie_of_match[] = {
	{ .compatible = "phytium,pe2204-pcie-host" },
	{ }
};
MODULE_DEVICE_TABLE(of, pe2204_pcie_of_match);

static struct platform_driver pe2204_pcie_driver = {
	.driver = {
		.name = "phytium-pe2204-pcie",
		.of_match_table = pe2204_pcie_of_match,
	},
	.probe = pe2204_pcie_probe,
	.remove = pci_host_common_remove,
	.shutdown = pe2204_pcie_shutdown,
};
module_platform_driver(pe2204_pcie_driver);

MODULE_DESCRIPTION("Phytium PE2204 PLDA PCIe Host Controller Driver");
MODULE_LICENSE("GPL");
