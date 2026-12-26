// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 SoC RAS and DDR EDAC driver
 *
 * Copyright (c) 2019-2023, Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/edac.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include "edac_module.h"

#define EDAC_MOD_STR			"phytium_edac"

#define ERR_RECORD_STRIDE		0x40
#define ERR_CTLR(n)			(0x08 + ((n) * ERR_RECORD_STRIDE))
#define ERR_STATUS(n)			(0x10 + ((n) * ERR_RECORD_STRIDE))
#define ERR_MISC0(n)			(0x20 + ((n) * ERR_RECORD_STRIDE))
#define ERR_GSR				0xe00
#define ERR_DEVID			0xfc8
#define ERR_DEVID_NUM_MASK		GENMASK(15, 0)
#define ERR_STATUS_CLEAR_MASK		GENMASK_ULL(31, 0)

#define CTLR_ED				BIT_ULL(0)
#define CTLR_UI				BIT_ULL(2)
#define CTLR_CFI			BIT_ULL(8)

#define MISC0_CEC_MASK			GENMASK_ULL(39, 32)
/* Preload 8-bit CEC to 0xff so the next corrected error overflows into CFI */
#define MISC0_CEC_CLEAR			0xff

#define CORRECTED_ERROR			0
#define UNCORRECTED_ERROR		1

#define PE2204_ECC_ERR_ID_MIN		23
#define PE2204_ECC_ERR_ID_MAX		24

/* PE2204 DDR4 Memory Controller indirect ECC registers */
#define DDRC_PADDR			0x080
#define DDRC_PDATA			0x084
#define ECC_U_ADDR_L			0x7b8
#define ECC_U_ADDR_H			0x7bc
#define ECC_C_ADDR_L			0x7c8
#define ECC_C_ADDR_H			0x7cc
#define INT_STATUS_ECC			0x944
#define INT_ACK_ECC			0x964

#define MEM_ADDR_MASK			GENMASK(9, 0)
#define ECC_C_ERR_MASK			GENMASK(1, 0)
#define ECC_U_ERR_MASK			GENMASK(3, 2)

struct ras_error_info {
	u8 error_type;
	const char *error_str;
};

struct phytium_edac_mc_ctx {
	void __iomem *reg_base;
};

static const struct ras_error_info pe2204_ras_soc_error[] = {
	{ UNCORRECTED_ERROR, "lsd_nfc_ras_error" },
	{ UNCORRECTED_ERROR, "lsd_lpc_ras_long_wait_to" },
	{ UNCORRECTED_ERROR, "lsd_lpc_ras_short_wait_to" },
	{ UNCORRECTED_ERROR, "lsd_lpc_ras_sync_err" },
	{ UNCORRECTED_ERROR, "lsd_lbc_ras_err" },
	{ UNCORRECTED_ERROR, "usb3_err_0" },
	{ UNCORRECTED_ERROR, "usb3_err_1" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac0_asf_nonfatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac0_asf_fatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac0_asf_trans_to_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac0_asf_protocol_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac1_asf_nonfatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac1_asf_fatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac1_asf_trans_to_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac1_asf_protocol_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac2_asf_nonfatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac2_asf_fatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac2_asf_trans_to_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac2_asf_protocol_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac3_asf_nonfatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac3_asf_fatal_int" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac3_asf_trans_to_err" },
	{ UNCORRECTED_ERROR, "gsd_gmu_mac3_asf_protocol_err" },
	{ CORRECTED_ERROR, "dmu_ras_ecc_corrected_error" },
	{ UNCORRECTED_ERROR, "dmu_ras_ecc_uncorrected_error" },
	{ UNCORRECTED_ERROR, "cci_ras_nERRIRQ" },
	{ UNCORRECTED_ERROR, "smmu_tcu_ras_irpt" },
	{ UNCORRECTED_ERROR, "smmu_tbu0_ras_irpt" },
	{ UNCORRECTED_ERROR, "smmu_tbu1_ras_irpt" },
	{ UNCORRECTED_ERROR, "smmu_tbu2_ras_irpt" },
	{ UNCORRECTED_ERROR, "ocm_sram_ue" },
	{ CORRECTED_ERROR, "ocm_sram_ce" },
	{ UNCORRECTED_ERROR, "int_axim_err" },
	{ UNCORRECTED_ERROR, "int_fatal_error" },
	{ UNCORRECTED_ERROR, "nEXTERRIRQ_clust0" },
	{ UNCORRECTED_ERROR, "nINTERRIRQ_clust0" },
	{ UNCORRECTED_ERROR, "nEXTERRIRQ_clust1" },
	{ UNCORRECTED_ERROR, "nINTERRIRQ_clust1" },
	{ UNCORRECTED_ERROR, "nEXTERRIRQ_clust2" },
	{ UNCORRECTED_ERROR, "nINTERRIRQ_clust2" },
	{ UNCORRECTED_ERROR, "ams_ame0_ras_err" },
	{ UNCORRECTED_ERROR, "ams_ame1_ras_err" },
	{ UNCORRECTED_ERROR, "ams_amer_ras_err" },
};

static const struct ras_error_info pe2204_ras_peu_error[] = {
	{ UNCORRECTED_ERROR, "pio_rd_addr_error" },
	{ UNCORRECTED_ERROR, "pio_wr_addr_error" },
	{ UNCORRECTED_ERROR, "pio_rd_timeout" },
	{ UNCORRECTED_ERROR, "pio_wr_timeout" },
	{ UNCORRECTED_ERROR, "axi_b_rsp_error" },
	{ UNCORRECTED_ERROR, "axi_r_rsp_error" },
};

static const struct ras_error_info * const pe2204_ras_error[] = {
	pe2204_ras_soc_error,
	pe2204_ras_peu_error,
	pe2204_ras_peu_error,
};

static const unsigned int pe2204_ras_error_max[] = {
	ARRAY_SIZE(pe2204_ras_soc_error),
	ARRAY_SIZE(pe2204_ras_peu_error),
	ARRAY_SIZE(pe2204_ras_peu_error),
};

struct phytium_edac {
	struct device *dev;
	void __iomem *ras_base[ARRAY_SIZE(pe2204_ras_error)];
	unsigned int err_count[ARRAY_SIZE(pe2204_ras_error)];
	struct edac_device_ctl_info *edac_dev;
	struct mem_ctl_info *mci;
	spinlock_t lock; /* serializes multi-SPI RAS error handling */
	int num_err_group;
};

static u64 phytium_edac_mc_read_addr(void __iomem *base, u32 reg_lo, u32 reg_hi)
{
	u32 lo, hi;

	writel(reg_lo, base + DDRC_PADDR);
	lo = readl(base + DDRC_PDATA);
	writel(reg_hi, base + DDRC_PADDR);
	hi = FIELD_GET(MEM_ADDR_MASK, readl(base + DDRC_PDATA));

	return lo | ((u64)hi << 32);
}

static void phytium_edac_mc_check(struct mem_ctl_info *mci)
{
	struct phytium_edac_mc_ctx *ctx = mci->pvt_info;
	u32 ecc_ack;
	u64 err_addr;

	writel(INT_STATUS_ECC, ctx->reg_base + DDRC_PADDR);
	ecc_ack = readl(ctx->reg_base + DDRC_PDATA) &
		  (ECC_U_ERR_MASK | ECC_C_ERR_MASK);
	if (!ecc_ack)
		return;

	if (ecc_ack & ECC_U_ERR_MASK) {
		err_addr = phytium_edac_mc_read_addr(ctx->reg_base,
						     ECC_U_ADDR_L,
						     ECC_U_ADDR_H);
		edac_mc_handle_error(HW_EVENT_ERR_UNCORRECTED, mci, 1,
				     err_addr >> PAGE_SHIFT,
				     offset_in_page(err_addr), 0,
				     0, -1, -1, mci->ctl_name, "");
	}

	if (ecc_ack & ECC_C_ERR_MASK) {
		err_addr = phytium_edac_mc_read_addr(ctx->reg_base,
						     ECC_C_ADDR_L,
						     ECC_C_ADDR_H);
		edac_mc_handle_error(HW_EVENT_ERR_CORRECTED, mci, 1,
				     err_addr >> PAGE_SHIFT,
				     offset_in_page(err_addr), 0,
				     0, -1, -1, mci->ctl_name, "");
	}

	writel(INT_ACK_ECC, ctx->reg_base + DDRC_PADDR);
	writel(ecc_ack, ctx->reg_base + DDRC_PDATA);
}

static void phytium_edac_mc_remove_action(void *data)
{
	struct mem_ctl_info *mci = data;

	edac_mc_del_mc(mci->pdev);
	edac_mc_free(mci);
}

static int phytium_edac_mc_add(struct phytium_edac *edac,
			       struct device_node *np)
{
	struct edac_mc_layer layer = {
		.type = EDAC_MC_LAYER_CHANNEL,
		.size = 1,
		.is_virt_csrow = false,
	};
	struct phytium_edac_mc_ctx *ctx;
	struct mem_ctl_info *mci;
	struct dimm_info *dimm;
	struct sysinfo inf;
	struct resource res;
	void __iomem *base;
	int ret;

	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		return ret;

	base = devm_ioremap_resource(edac->dev, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	mci = edac_mc_alloc(0, 1, &layer, sizeof(*ctx));
	if (!mci)
		return -ENOMEM;

	ctx = mci->pvt_info;
	ctx->reg_base = base;

	mci->pdev = edac->dev;
	mci->mtype_cap = MEM_FLAG_DDR4;
	mci->edac_ctl_cap = EDAC_FLAG_SECDED;
	mci->edac_cap = EDAC_FLAG_SECDED;
	mci->scrub_cap = SCRUB_FLAG_HW_SRC;
	mci->scrub_mode = SCRUB_HW_SRC;
	mci->mod_name = EDAC_MOD_STR;
	mci->ctl_name = "phytium_edac_mc";
	mci->dev_name = dev_name(edac->dev);

	si_meminfo(&inf);
	dimm = mci->dimms[0];
	dimm->nr_pages = min_t(unsigned long, inf.totalram, U32_MAX);
	dimm->grain = 1;
	dimm->mtype = MEM_DDR4;
	dimm->dtype = DEV_UNKNOWN;
	dimm->edac_mode = EDAC_SECDED;

	ret = edac_mc_add_mc(mci);
	if (ret) {
		edac_mc_free(mci);
		return ret;
	}

	edac->mci = mci;

	return devm_add_action_or_reset(edac->dev,
					phytium_edac_mc_remove_action, mci);
}

static void phytium_ras_setup(const struct phytium_edac *edac, bool enable)
{
	u64 val;
	int i;

	for (i = 0; i < edac->num_err_group; i++) {
		val = readq(edac->ras_base[i] + ERR_CTLR(0));
		if (enable)
			val |= CTLR_ED | CTLR_UI | CTLR_CFI;
		else
			val &= ~(CTLR_ED | CTLR_UI | CTLR_CFI);
		writeq(val, edac->ras_base[i] + ERR_CTLR(0));
	}
}

static void phytium_ras_disable_action(void *data)
{
	const struct phytium_edac *edac = data;

	phytium_ras_setup(edac, false);
}

static void phytium_edac_device_remove_action(void *data)
{
	struct phytium_edac *edac = data;
	struct edac_device_ctl_info *edac_dev = edac->edac_dev;

	edac_device_del_device(edac_dev->dev);
	edac_device_free_ctl_info(edac_dev);
}

static int phytium_edac_device_add(struct phytium_edac *edac)
{
	struct edac_device_ctl_info *edac_dev;

	edac_dev = edac_device_alloc_ctl_info(0, "ras", 1, "soc", 1, 0,
					      edac_device_alloc_index());
	if (!edac_dev)
		return -ENOMEM;

	edac_dev->dev = edac->dev;
	edac_dev->mod_name = EDAC_MOD_STR;
	edac_dev->ctl_name = "phytium ras";
	edac_dev->dev_name = "phytium_edac_soc";

	if (edac_device_add_device(edac_dev)) {
		edac_device_free_ctl_info(edac_dev);
		return -EINVAL;
	}

	edac->edac_dev = edac_dev;
	return devm_add_action_or_reset(edac->dev,
					phytium_edac_device_remove_action,
					edac);
}

static void phytium_edac_clear_error_status(struct phytium_edac *edac,
					    int error_id, int error_group)
{
	writeq(FIELD_PREP(MISC0_CEC_MASK, MISC0_CEC_CLEAR),
	       edac->ras_base[error_group] + ERR_MISC0(error_id));
	writeq(ERR_STATUS_CLEAR_MASK,
	       edac->ras_base[error_group] + ERR_STATUS(error_id));
}

static void phytium_edac_clear_all(struct phytium_edac *edac)
{
	int i;

	for (i = 0; i < edac->num_err_group; i++) {
		unsigned int j;

		for (j = 0; j < edac->err_count[i]; j++)
			phytium_edac_clear_error_status(edac, j, i);
	}
}

static irqreturn_t phytium_edac_isr(int irq, void *dev_id)
{
	struct phytium_edac *edac = dev_id;
	bool handled = false;
	int i;

	guard(spinlock_irqsave)(&edac->lock);

	for (i = 0; i < edac->num_err_group; i++) {
		const struct ras_error_info *err_info = pe2204_ras_error[i];
		unsigned long gsr = readq(edac->ras_base[i] + ERR_GSR);
		unsigned int err_id;

		if (!gsr)
			continue;

		for_each_set_bit(err_id, &gsr, edac->err_count[i]) {
			handled = true;

			if (err_info == pe2204_ras_soc_error &&
			    err_id >= PE2204_ECC_ERR_ID_MIN &&
			    err_id <= PE2204_ECC_ERR_ID_MAX && edac->mci)
				phytium_edac_mc_check(edac->mci);

			if (err_id < pe2204_ras_error_max[i]) {
				if (err_info[err_id].error_type ==
				    UNCORRECTED_ERROR)
					edac_device_handle_ue(edac->edac_dev,
							      0, 0,
						err_info[err_id].error_str);
				else
					edac_device_handle_ce(edac->edac_dev,
							      0, 0,
						err_info[err_id].error_str);
			} else {
				edac_device_handle_ue(edac->edac_dev, 0, 0,
						      "unknown_ras_error");
			}
			phytium_edac_clear_error_status(edac, err_id, i);
		}
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int phytium_edac_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_edac *edac;
	int irq_cnt, irq, ret, i;

	edac = devm_kzalloc_obj(dev, *edac);
	if (!edac)
		return -ENOMEM;

	edac->dev = dev;
	spin_lock_init(&edac->lock);
	platform_set_drvdata(pdev, edac);

	for (i = 0; i < ARRAY_SIZE(pe2204_ras_error); i++) {
		if (!platform_get_resource(pdev, IORESOURCE_MEM, i))
			break;
		edac->ras_base[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(edac->ras_base[i]))
			return PTR_ERR(edac->ras_base[i]);
		edac->err_count[i] = min_t(unsigned int,
					   FIELD_GET(ERR_DEVID_NUM_MASK,
						     readl(edac->ras_base[i] +
							   ERR_DEVID)),
					   ERR_GSR / ERR_RECORD_STRIDE);
	}
	edac->num_err_group = i;
	if (!edac->num_err_group)
		return -EINVAL;

	irq_cnt = platform_irq_count(pdev);
	if (irq_cnt <= 0)
		return irq_cnt ? irq_cnt : -EINVAL;

	for_each_available_child_of_node_scoped(dev->of_node, child) {
		if (!of_device_is_compatible(child, "phytium,pe2204-edac-mc"))
			continue;
		ret = phytium_edac_mc_add(edac, child);
		if (ret)
			return ret;
		break;
	}

	ret = phytium_edac_device_add(edac);
	if (ret)
		return ret;

	phytium_edac_clear_all(edac);

	for (i = 0; i < irq_cnt; i++) {
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;
		ret = devm_request_irq(dev, irq, phytium_edac_isr,
				       IRQF_SHARED, EDAC_MOD_STR, edac);
		if (ret)
			return ret;
	}

	phytium_ras_setup(edac, true);

	return devm_add_action_or_reset(dev, phytium_ras_disable_action, edac);
}

static int phytium_edac_suspend(struct device *dev)
{
	struct phytium_edac *edac = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&edac->lock);
	phytium_ras_setup(edac, false);
	return 0;
}

static int phytium_edac_resume(struct device *dev)
{
	struct phytium_edac *edac = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&edac->lock);
	phytium_edac_clear_all(edac);
	phytium_ras_setup(edac, true);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(phytium_edac_pm_ops,
				phytium_edac_suspend, phytium_edac_resume);

static const struct of_device_id phytium_edac_of_match[] = {
	{ .compatible = "phytium,pe2204-edac" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_edac_of_match);

static struct platform_driver phytium_edac_driver = {
	.probe = phytium_edac_probe,
	.driver = {
		.name		= "phytium-edac",
		.of_match_table	= phytium_edac_of_match,
		.pm		= pm_sleep_ptr(&phytium_edac_pm_ops),
	},
};
module_platform_driver(phytium_edac_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Huang Jie <huangjie1663@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium PE2204 SoC RAS and DDR EDAC driver");
