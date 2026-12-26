// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium Quad SPI controller driver
 *
 * Copyright (c) 2022-2023, Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/spi/spi.h>
#include <linux/spi/spi-mem.h>
#include <linux/unaligned.h>

#define QSPI_FLASH_CAP_REG		0x00
#define  QSPI_FLASH_CAP_NUM_MASK	GENMASK(4, 3)
#define  QSPI_FLASH_CAP_SIZE_MASK	GENMASK(2, 0)

#define QSPI_RD_CFG_REG			0x04
#define  QSPI_RD_CFG_RD_CMD_MASK	GENMASK(31, 24)
#define  QSPI_RD_CFG_RD_TRANSFER_MASK	GENMASK(22, 20)
#define  QSPI_RD_CFG_RD_ADDR_SEL_MASK	BIT(19)
#define  QSPI_RD_CFG_RD_LATENCY_MASK	BIT(18)
#define  QSPI_RD_CFG_DUMMY_MASK		GENMASK(8, 4)
#define  QSPI_RD_CFG_D_BUFFER_MASK	BIT(3)

#define QSPI_WR_CFG_REG			0x08
#define  QSPI_WR_CFG_WR_CMD_MASK	GENMASK(31, 24)
#define  QSPI_WR_CFG_WR_TRANSFER_MASK	GENMASK(7, 5)
#define  QSPI_WR_CFG_WR_ADDR_SEL_MASK	BIT(4)
#define  QSPI_WR_CFG_WR_MODE_MASK	BIT(3)

#define QSPI_FLUSH_REG			0x0c
#define  QSPI_FLUSH_EN			BIT(0)

#define QSPI_CMD_PORT_REG		0x10
#define  QSPI_CMD_PORT_CMD_MASK		GENMASK(31, 24)
#define  QSPI_CMD_PORT_CS_MASK		GENMASK(20, 19)
#define  QSPI_CMD_PORT_TRANSFER_MASK	GENMASK(18, 16)
#define  QSPI_CMD_PORT_CMD_ADDR_MASK	BIT(15)
#define  QSPI_CMD_PORT_LATENCY_MASK	BIT(14)
#define  QSPI_CMD_PORT_DATA_XFER_MASK	BIT(13)
#define  QSPI_CMD_PORT_ADDR_SEL_MASK	BIT(12)
#define  QSPI_CMD_PORT_DUMMY_MASK	GENMASK(11, 7)
#define  QSPI_CMD_PORT_RW_NUM_MASK	GENMASK(5, 3)

#define QSPI_ADDR_PORT_REG		0x14
#define QSPI_HD_PORT_REG		0x18
#define QSPI_LD_PORT_REG		0x1c

/* cycle_sel=1 overrides per-command sck_sel with exact /2../256 dividers */
#define QSPI_CYCLE_REG			0x30
#define  QSPI_CYCLE_SEL			BIT(8)
#define  QSPI_CYCLE_PLUS_MASK		GENMASK(7, 0)

#define PHYTIUM_QSPI_MAX_NORCHIP	4
#define PHYTIUM_QSPI_MAX_MMAP_SZ	(SZ_256M * PHYTIUM_QSPI_MAX_NORCHIP)
#define PHYTIUM_QSPI_MAX_XFER_SZ	8
#define PHYTIUM_QSPI_MAX_DUMMY_CYCLES	32
#define PHYTIUM_QSPI_MIN_CLK_DIV	2UL
#define PHYTIUM_QSPI_MAX_CLK_DIV	256UL
#define PHYTIUM_QSPI_DEFAULT_CLK_DIV	32UL

#define XFER_PROTO_1_1_1		0x0
#define XFER_PROTO_1_1_2		0x1
#define XFER_PROTO_1_1_4		0x2
#define XFER_PROTO_1_2_2		0x3
#define XFER_PROTO_1_4_4		0x4
#define XFER_PROTO_2_2_2		0x5
#define XFER_PROTO_4_4_4		0x6

struct phytium_qspi_flash {
	u32 cycle_reg;
	void __iomem *base;
	resource_size_t size;
	struct spi_device *spi;
};

struct phytium_qspi {
	struct spi_controller *ctrl;
	void __iomem *io_base;
	void __iomem *mm_base;
	resource_size_t mm_size;
	resource_size_t used_size;
	struct clk *clk;
	unsigned long clk_rate;
	struct mutex lock; /* serialize controller command/dirmap registers */
	struct phytium_qspi_flash flash[PHYTIUM_QSPI_MAX_NORCHIP];
	u32 flash_cap;
	u32 cur_cycle;
};

static bool phytium_qspi_check_buswidth(u8 width)
{
	return width == 1 || width == 2 || width == 4;
}

static void phytium_qspi_set_cycle(struct phytium_qspi *qspi, u32 cycle)
{
	if (qspi->cur_cycle == cycle)
		return;

	writel(cycle, qspi->io_base + QSPI_CYCLE_REG);
	qspi->cur_cycle = cycle;
}

static int phytium_spi_nor_protocol_encode(const struct spi_mem_op *op,
					   u32 *proto)
{
	u8 c = op->cmd.buswidth;
	u8 a = op->addr.nbytes ? op->addr.buswidth : c;
	u8 d = op->data.dir != SPI_MEM_NO_DATA ? op->data.buswidth : a;

	if (c == 1 && a == 1 && d == 1)
		*proto = XFER_PROTO_1_1_1;
	else if (c == 1 && a == 1 && d == 2)
		*proto = XFER_PROTO_1_1_2;
	else if (c == 1 && a == 1 && d == 4)
		*proto = XFER_PROTO_1_1_4;
	else if (c == 1 && a == 2 && d == 2)
		*proto = XFER_PROTO_1_2_2;
	else if (c == 1 && a == 4 && d == 4)
		*proto = XFER_PROTO_1_4_4;
	else if (c == 2 && a == 2 && d == 2)
		*proto = XFER_PROTO_2_2_2;
	else if (c == 4 && a == 4 && d == 4)
		*proto = XFER_PROTO_4_4_4;
	else
		return -EOPNOTSUPP;

	return 0;
}

static int phytium_qspi_flash_capacity_encode(resource_size_t size, u32 *cap)
{
	if (size < SZ_4M || size > SZ_256M || !is_power_of_2(size))
		return -EINVAL;

	*cap = ilog2(size / SZ_4M);
	return 0;
}

static void phytium_qspi_write_port(struct phytium_qspi *qspi,
				    const u8 *buf, size_t len)
{
	__le32 bouncebuf[2] = { 0 };

	memcpy(bouncebuf, buf, len);
	if (len > 4)
		writel_relaxed(le32_to_cpu(bouncebuf[1]),
			       qspi->io_base + QSPI_HD_PORT_REG);
	writel(le32_to_cpu(bouncebuf[0]), qspi->io_base + QSPI_LD_PORT_REG);
}

static void phytium_qspi_read_port(struct phytium_qspi *qspi,
				   u8 *buf, size_t len)
{
	__le32 bouncebuf[2] = { 0 };

	bouncebuf[0] = cpu_to_le32(readl(qspi->io_base + QSPI_LD_PORT_REG));
	if (len > 4)
		bouncebuf[1] = cpu_to_le32(readl_relaxed(qspi->io_base + QSPI_HD_PORT_REG));

	memcpy(buf, bouncebuf, len);
}

static int phytium_qspi_adjust_op_size(struct spi_mem *mem,
				       struct spi_mem_op *op)
{
	if (op->data.nbytes > PHYTIUM_QSPI_MAX_XFER_SZ)
		op->data.nbytes = PHYTIUM_QSPI_MAX_XFER_SZ;

	return 0;
}

static bool phytium_qspi_supports_op(struct spi_mem *mem,
				     const struct spi_mem_op *op)
{
	u32 proto;

	if (!phytium_qspi_check_buswidth(op->cmd.buswidth))
		return false;

	if (op->addr.nbytes && op->addr.nbytes != 3 && op->addr.nbytes != 4)
		return false;

	if (op->addr.nbytes && !phytium_qspi_check_buswidth(op->addr.buswidth))
		return false;

	if (op->dummy.nbytes &&
	    (op->data.dir == SPI_MEM_DATA_OUT ||
	     !phytium_qspi_check_buswidth(op->dummy.buswidth) ||
	     op->dummy.buswidth != (op->addr.nbytes ? op->addr.buswidth :
						      op->cmd.buswidth)))
		return false;

	if (op->data.dir != SPI_MEM_NO_DATA &&
	    !phytium_qspi_check_buswidth(op->data.buswidth))
		return false;

	if (op->dummy.nbytes &&
	    (op->dummy.nbytes * BITS_PER_BYTE / op->dummy.buswidth >
	     PHYTIUM_QSPI_MAX_DUMMY_CYCLES))
		return false;

	if (phytium_spi_nor_protocol_encode(op, &proto))
		return false;

	return spi_mem_default_supports_op(mem, op);
}

static int phytium_qspi_exec_op(struct spi_mem *mem,
				const struct spi_mem_op *op)
{
	struct phytium_qspi *qspi =
		spi_controller_get_devdata(mem->spi->controller);
	u8 cs = spi_get_chipselect(mem->spi, 0);
	struct phytium_qspi_flash *flash = &qspi->flash[cs];
	u32 cmd, transfer = 0;
	int ret;

	if (op->data.nbytes > PHYTIUM_QSPI_MAX_XFER_SZ)
		return -EOPNOTSUPP;

	ret = phytium_spi_nor_protocol_encode(op, &transfer);
	if (ret)
		return ret;

	guard(mutex)(&qspi->lock);
	phytium_qspi_set_cycle(qspi, flash->cycle_reg);

	cmd = FIELD_PREP(QSPI_CMD_PORT_CMD_MASK, op->cmd.opcode) |
	      FIELD_PREP(QSPI_CMD_PORT_CS_MASK, cs) |
	      FIELD_PREP(QSPI_CMD_PORT_TRANSFER_MASK, transfer);

	if (op->addr.nbytes) {
		cmd |= QSPI_CMD_PORT_CMD_ADDR_MASK;
		if (op->addr.nbytes == 4)
			cmd |= QSPI_CMD_PORT_ADDR_SEL_MASK;
		writel_relaxed(op->addr.val, qspi->io_base + QSPI_ADDR_PORT_REG);
	}

	if (op->dummy.nbytes) {
		u32 dummy = (op->dummy.nbytes * BITS_PER_BYTE) /
			    op->dummy.buswidth;

		cmd |= QSPI_CMD_PORT_LATENCY_MASK |
		       FIELD_PREP(QSPI_CMD_PORT_DUMMY_MASK, dummy - 1);
	}

	if (op->data.nbytes)
		cmd |= QSPI_CMD_PORT_DATA_XFER_MASK |
		       FIELD_PREP(QSPI_CMD_PORT_RW_NUM_MASK,
				  op->data.nbytes - 1);

	writel(cmd, qspi->io_base + QSPI_CMD_PORT_REG);

	if (op->data.nbytes && op->data.dir == SPI_MEM_DATA_IN) {
		phytium_qspi_read_port(qspi, op->data.buf.in, op->data.nbytes);
		return 0;
	}
	if (op->data.nbytes && op->data.dir == SPI_MEM_DATA_OUT) {
		phytium_qspi_write_port(qspi, op->data.buf.out,
					op->data.nbytes);
		return 0;
	}

	writel(0, qspi->io_base + QSPI_LD_PORT_REG);
	return 0;
}

static int phytium_qspi_dirmap_create(struct spi_mem_dirmap_desc *desc)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi =
		spi_controller_get_devdata(spi->controller);
	u8 cs = spi_get_chipselect(spi, 0);
	struct phytium_qspi_flash *flash = &qspi->flash[cs];
	const struct spi_mem_op *op = desc->info.op_tmpl;
	u32 cmd, transfer = 0, cap;
	int i, ret;

	if (!qspi->mm_base || !qspi->mm_size || desc->info.offset)
		return -EOPNOTSUPP;

	if (!phytium_qspi_supports_op(desc->mem, op))
		return -EOPNOTSUPP;

	if (op->addr.nbytes != 3 && op->addr.nbytes != 4)
		return -EOPNOTSUPP;

	ret = phytium_spi_nor_protocol_encode(op, &transfer);
	if (ret)
		return ret;

	guard(mutex)(&qspi->lock);

	if (!flash->base) {
		if (qspi->used_size + desc->info.length > qspi->mm_size)
			return -ENOSPC;

		ret = phytium_qspi_flash_capacity_encode(desc->info.length,
							 &cap);
		if (ret)
			return ret;

		for (i = 0; i < PHYTIUM_QSPI_MAX_NORCHIP; i++) {
			if (qspi->flash[i].size &&
			    qspi->flash[i].size != desc->info.length)
				return -EINVAL;
		}

		if (desc->info.length * (cs + 1) > qspi->mm_size)
			return -ENOSPC;

		flash->size = desc->info.length;
		flash->base = qspi->mm_base + cs * desc->info.length;
		qspi->used_size += desc->info.length;
		for (i = 0, cmd = cs; i < PHYTIUM_QSPI_MAX_NORCHIP; i++)
			if (qspi->flash[i].spi && i > cmd)
				cmd = i;
		qspi->flash_cap = FIELD_PREP(QSPI_FLASH_CAP_SIZE_MASK, cap) |
				  FIELD_PREP(QSPI_FLASH_CAP_NUM_MASK, cmd);
		writel(qspi->flash_cap, qspi->io_base + QSPI_FLASH_CAP_REG);
	} else if (desc->info.length > flash->size) {
		return -EINVAL;
	}

	if (op->data.dir == SPI_MEM_DATA_IN) {
		cmd = FIELD_PREP(QSPI_RD_CFG_RD_CMD_MASK, op->cmd.opcode) |
		      FIELD_PREP(QSPI_RD_CFG_RD_TRANSFER_MASK, transfer) |
		      QSPI_RD_CFG_D_BUFFER_MASK;
		if (op->addr.nbytes == 4)
			cmd |= QSPI_RD_CFG_RD_ADDR_SEL_MASK;
		if (op->dummy.nbytes) {
			u32 dummy_cycles = (op->dummy.nbytes * BITS_PER_BYTE) /
					   op->dummy.buswidth;

			cmd |= QSPI_RD_CFG_RD_LATENCY_MASK |
			       FIELD_PREP(QSPI_RD_CFG_DUMMY_MASK,
					  dummy_cycles - 1);
		}
		desc->priv = (void *)(uintptr_t)cmd;
		return 0;
	}

	if (op->data.dir == SPI_MEM_DATA_OUT) {
		cmd = FIELD_PREP(QSPI_WR_CFG_WR_CMD_MASK, op->cmd.opcode) |
		      FIELD_PREP(QSPI_WR_CFG_WR_TRANSFER_MASK, transfer) |
		      QSPI_WR_CFG_WR_MODE_MASK;
		if (op->addr.nbytes == 4)
			cmd |= QSPI_WR_CFG_WR_ADDR_SEL_MASK;
		desc->priv = (void *)(uintptr_t)cmd;
		return 0;
	}

	return -EINVAL;
}

static ssize_t phytium_qspi_dirmap_read(struct spi_mem_dirmap_desc *desc,
					u64 offs, size_t len, void *buf)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi =
		spi_controller_get_devdata(spi->controller);
	u8 cs = spi_get_chipselect(spi, 0);
	struct phytium_qspi_flash *flash = &qspi->flash[cs];
	u32 cfg = (uintptr_t)desc->priv;

	if (offs >= desc->info.length || len > desc->info.length - offs)
		return -EINVAL;

	guard(mutex)(&qspi->lock);
	phytium_qspi_set_cycle(qspi, flash->cycle_reg);
	writel(cfg, qspi->io_base + QSPI_RD_CFG_REG);
	readl(qspi->io_base + QSPI_RD_CFG_REG);
	memcpy_fromio(buf, flash->base + offs, len);

	return len;
}

static ssize_t phytium_qspi_dirmap_write(struct spi_mem_dirmap_desc *desc,
					 u64 offs, size_t len, const void *buf)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi =
		spi_controller_get_devdata(spi->controller);
	u8 cs = spi_get_chipselect(spi, 0);
	struct phytium_qspi_flash *flash = &qspi->flash[cs];
	u32 cfg = (uintptr_t)desc->priv;
	const u8 *src = buf;
	size_t rem;
	u64 cur = offs;

	if (offs >= desc->info.length || len > desc->info.length - offs)
		return -EINVAL;
	if (!len)
		return 0;

	/* Hardware write buffer holds at most one 256-byte page per flush */
	len = min_t(size_t, len, SZ_256 - (offs & (SZ_256 - 1)));
	rem = len;

	guard(mutex)(&qspi->lock);
	phytium_qspi_set_cycle(qspi, flash->cycle_reg);
	writel(cfg, qspi->io_base + QSPI_WR_CFG_REG);
	readl(qspi->io_base + QSPI_WR_CFG_REG);

	/*
	 * Direct-map writes require full 32-bit aligned bus strobes; sub-word
	 * accesses raise qspi_ras_pstrb_err. Pad unaligned edges with 0xff
	 * (NOR flash erase value) so neighboring bytes stay unchanged.
	 */
	if (cur & 0x3) {
		u8 lead[4] = { 0xff, 0xff, 0xff, 0xff };
		size_t pad = cur & 0x3;
		size_t chunk = min_t(size_t, 4 - pad, rem);

		memcpy(lead + pad, src, chunk);
		writel_relaxed(get_unaligned_le32(lead),
			       flash->base + (cur & ~0x3ULL));
		src += chunk;
		cur += chunk;
		rem -= chunk;
	}

	while (rem >= 4) {
		writel_relaxed(get_unaligned_le32(src), flash->base + cur);
		src += 4;
		cur += 4;
		rem -= 4;
	}

	if (rem) {
		u8 tail[4] = { 0xff, 0xff, 0xff, 0xff };

		memcpy(tail, src, rem);
		writel_relaxed(get_unaligned_le32(tail), flash->base + cur);
	}

	writel(QSPI_FLUSH_EN, qspi->io_base + QSPI_FLUSH_REG);
	writel(cfg & ~QSPI_WR_CFG_WR_MODE_MASK,
	       qspi->io_base + QSPI_WR_CFG_REG);

	return len;
}

static int phytium_qspi_setup(struct spi_device *spi)
{
	struct spi_controller *ctrl = spi->controller;
	struct phytium_qspi *qspi = spi_controller_get_devdata(ctrl);
	u8 cs = spi_get_chipselect(spi, 0);
	struct phytium_qspi_flash *flash;
	unsigned long div;

	if (cs >= PHYTIUM_QSPI_MAX_NORCHIP)
		return -EINVAL;

	if (spi->max_speed_hz) {
		div = DIV_ROUND_UP(qspi->clk_rate, spi->max_speed_hz);
		if (div > PHYTIUM_QSPI_MAX_CLK_DIV)
			return -EINVAL;
		div = max(div, PHYTIUM_QSPI_MIN_CLK_DIV);
	} else {
		div = PHYTIUM_QSPI_DEFAULT_CLK_DIV;
	}

	guard(mutex)(&qspi->lock);
	flash = &qspi->flash[cs];
	flash->cycle_reg = QSPI_CYCLE_SEL |
			   FIELD_PREP(QSPI_CYCLE_PLUS_MASK, div - 1);
	flash->spi = spi;

	return 0;
}

static void phytium_qspi_cleanup(struct spi_device *spi)
{
	struct phytium_qspi *qspi =
		spi_controller_get_devdata(spi->controller);
	u8 cs = spi_get_chipselect(spi, 0);

	guard(mutex)(&qspi->lock);
	if (cs < PHYTIUM_QSPI_MAX_NORCHIP && qspi->flash[cs].spi == spi) {
		qspi->used_size -= qspi->flash[cs].size;
		qspi->flash[cs].base = NULL;
		qspi->flash[cs].size = 0;
		qspi->flash[cs].spi = NULL;
	}
}

static const struct spi_controller_mem_ops phytium_qspi_mem_ops = {
	.adjust_op_size = phytium_qspi_adjust_op_size,
	.supports_op	= phytium_qspi_supports_op,
	.exec_op	= phytium_qspi_exec_op,
	.dirmap_create	= phytium_qspi_dirmap_create,
	.dirmap_read	= phytium_qspi_dirmap_read,
	.dirmap_write	= phytium_qspi_dirmap_write,
};

static const struct spi_controller_mem_ops phytium_qspi_mem_ops_nodirmap = {
	.adjust_op_size = phytium_qspi_adjust_op_size,
	.supports_op	= phytium_qspi_supports_op,
	.exec_op	= phytium_qspi_exec_op,
};

static int phytium_qspi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctrl;
	struct phytium_qspi *qspi;
	struct resource *res;
	bool nodirmap;
	int ret;

	ctrl = devm_spi_alloc_host(dev, sizeof(*qspi));
	if (!ctrl)
		return -ENOMEM;

	ctrl->mode_bits = SPI_RX_DUAL | SPI_RX_QUAD |
			  SPI_TX_DUAL | SPI_TX_QUAD;
	ctrl->setup = phytium_qspi_setup;
	ctrl->cleanup = phytium_qspi_cleanup;
	ctrl->num_chipselect = PHYTIUM_QSPI_MAX_NORCHIP;
	device_set_node(&ctrl->dev, dev_fwnode(dev));

	qspi = spi_controller_get_devdata(ctrl);
	qspi->ctrl = ctrl;
	ret = devm_mutex_init(dev, &qspi->lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, qspi);

	qspi->io_base = devm_platform_ioremap_resource_byname(pdev, "qspi");
	if (IS_ERR(qspi->io_base))
		return PTR_ERR(qspi->io_base);

	nodirmap = device_property_present(dev, "phytium,no-direct-mapping");
	if (!nodirmap) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   "qspi_mm");
		qspi->mm_base = devm_ioremap_resource(dev, res);
		if (IS_ERR(qspi->mm_base))
			return PTR_ERR(qspi->mm_base);

		qspi->mm_size = resource_size(res);
		if (qspi->mm_size > PHYTIUM_QSPI_MAX_MMAP_SZ)
			return -EINVAL;
	}

	qspi->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(qspi->clk))
		return PTR_ERR(qspi->clk);

	qspi->clk_rate = clk_get_rate(qspi->clk);
	if (!qspi->clk_rate)
		return -EINVAL;

	ctrl->min_speed_hz = DIV_ROUND_UP(qspi->clk_rate,
					  PHYTIUM_QSPI_MAX_CLK_DIV);
	ctrl->max_speed_hz = qspi->clk_rate / PHYTIUM_QSPI_MIN_CLK_DIV;
	ctrl->mem_ops = nodirmap ? &phytium_qspi_mem_ops_nodirmap :
				   &phytium_qspi_mem_ops;

	return devm_spi_register_controller(dev, ctrl);
}

static int phytium_qspi_suspend(struct device *dev)
{
	struct phytium_qspi *qspi = dev_get_drvdata(dev);
	int ret;

	ret = spi_controller_suspend(qspi->ctrl);
	if (ret)
		return ret;

	clk_disable_unprepare(qspi->clk);
	return 0;
}

static int phytium_qspi_resume(struct device *dev)
{
	struct phytium_qspi *qspi = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(qspi->clk);
	if (ret)
		return ret;

	scoped_guard(mutex, &qspi->lock) {
		qspi->cur_cycle = 0;
		if (qspi->used_size)
			writel(qspi->flash_cap,
			       qspi->io_base + QSPI_FLASH_CAP_REG);
	}

	return spi_controller_resume(qspi->ctrl);
}

static DEFINE_SIMPLE_DEV_PM_OPS(phytium_qspi_pm_ops,
				phytium_qspi_suspend, phytium_qspi_resume);

static const struct of_device_id phytium_qspi_of_match[] = {
	{ .compatible = "phytium,pe2204-qspi-nor" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_qspi_of_match);

static struct platform_driver phytium_qspi_driver = {
	.probe = phytium_qspi_probe,
	.driver = {
		.name		= "phytium-qspi",
		.of_match_table	= phytium_qspi_of_match,
		.pm		= pm_sleep_ptr(&phytium_qspi_pm_ops),
	},
};
module_platform_driver(phytium_qspi_driver);

MODULE_AUTHOR("Chen Baozi <chenbaozi@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium Quad SPI controller driver");
MODULE_LICENSE("GPL");
