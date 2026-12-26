// SPDX-License-Identifier: GPL-2.0
/*
 * Imagination PowerVR D5500 (PVDEC) hardware, firmware boot & MTX comms.
 */
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math64.h>

#include "pvdec.h"

#define PVDEC_POLL_UDELAY		100
#define PVDEC_TIMEOUT_COUNT		1000
#define PVDEC_TIMEOUT_US		(PVDEC_TIMEOUT_COUNT * PVDEC_POLL_UDELAY)
#define PVDEC_MMU_DRAIN_CHECKS		1000
#define PVDEC_MMU_DRAIN_ATTEMPTS	2000
#define PVDEC_MMU_PAUSE_CHECKS		100
#define PVDEC_MMU_PAUSE_ATTEMPTS	1000
#define PVDEC_FW_DMA_POLL_MIN_US	300
#define PVDEC_FW_DMA_POLL_MAX_US	310
#define PVDEC_FW_BOOT_TIMEOUT_US	5000000
#define PVDEC_FW_MAX_CORE_DWORDS	0xFFF0
#define PVDEC_INIT_FWWDT_MS		1000
#define PVDEC_DMAC_PER_HOLD_VAL		7
#define PVDEC_MTX_DEFAULT_TIMER_DIV	199

static u32 pvdec_write_and_read_clk(struct pvdec_dev *pvdec)
{
	pvdec_write(pvdec, PVDEC_MAN_CLK_ENA, PVDEC_CLK_BASE);
	return pvdec_read(pvdec, PVDEC_MAN_CLK_ENA);
}

static void pvdec_set_clocks(struct pvdec_dev *pvdec, u32 req_clocks)
{
	u32 reg;
	int ret;

	ret = read_poll_timeout(pvdec_write_and_read_clk, reg,
				reg == PVDEC_CLK_BASE,
				PVDEC_POLL_UDELAY, PVDEC_TIMEOUT_US,
				false, pvdec);
	if (ret)
		dev_warn(pvdec->dev, "clock enable poll timed out (reg=0x%08x)\n",
			 reg);

	pvdec_write(pvdec, PVDEC_MAN_CLK_ENA, req_clocks);
}

static void pvdec_disable_clocks(struct pvdec_dev *pvdec)
{
	pvdec_write(pvdec, PVDEC_MAN_CLK_ENA, 0);
}

static u32 pvdec_parse_max_dim(u32 shift, u32 min_val, u32 max_val)
{
	if (!shift || shift > 14)
		return max_val;

	return clamp_t(u32, 2U << shift, min_val, max_val);
}

int pvdec_hw_probe_props(struct pvdec_dev *pvdec)
{
	struct pvdec_hw_props *p = &pvdec->props;
	u32 core_rev, core_id_reg, mmu_cfg0, max_frame_cfg;
	u32 group_id, core_id, ent_pipes, pix_pipes, major, minor, maint;

	pvdec_set_clocks(pvdec, PVDEC_CLK_ENABLE_MIN);

	core_rev = pvdec_read(pvdec, PVDEC_CORE_REV);
	major = FIELD_GET(PVDEC_CORE_REV_MAJOR_MASK, core_rev);
	minor = FIELD_GET(PVDEC_CORE_REV_MINOR_MASK, core_rev);
	maint = FIELD_GET(PVDEC_CORE_REV_MAINT_MASK, core_rev);

	core_id_reg = pvdec_read(pvdec, PVDEC_CORE_ID);
	group_id = FIELD_GET(PVDEC_CORE_ID_GROUP_MASK, core_id_reg);
	core_id = FIELD_GET(PVDEC_CORE_ID_CORE_MASK, core_id_reg);

	if (group_id != PVDEC_CORE_ID_GROUP_PVDEC ||
	    core_id != PVDEC_CORE_ID_CORE_PVDEC) {
		dev_err(pvdec->dev, "unexpected PVDEC core_id=0x%08x rev=%u.%u.%u\n",
			core_id_reg, major, minor, maint);
		pvdec_disable_clocks(pvdec);
		return -ENODEV;
	}

	ent_pipes = FIELD_GET(PVDEC_CORE_ID_ENT_PIPES_MASK, core_id_reg);
	pix_pipes = FIELD_GET(PVDEC_CORE_ID_PIX_PIPES_MASK, core_id_reg);
	if (ent_pipes != 1 || pix_pipes != 1) {
		dev_err(pvdec->dev, "unsupported pipe count %u/%u (expected 1/1)\n",
			ent_pipes, pix_pipes);
		pvdec_disable_clocks(pvdec);
		return -ENODEV;
	}

	mmu_cfg0 = pvdec_read(pvdec, PVDEC_MMU_CONFIG0);
	p->addr_width = FIELD_GET(PVDEC_MMU_CONFIG0_EXT_ADDR_MASK, mmu_cfg0) + 32;
	if (p->addr_width > 40) {
		dev_err(pvdec->dev, "unsupported MMU address width %u\n",
			p->addr_width);
		pvdec_disable_clocks(pvdec);
		return -EINVAL;
	}
	p->mmu_shift = p->addr_width - 32;

	pvdec_write(pvdec, PVDEC_HOST_PIPE_SELECT, PVDEC_PIPE_SELECT_SINGLE);
	p->pixel_pipe_cfg = pvdec_read(pvdec, PVDEC_PIXEL_PIPE_CONFIG);
	max_frame_cfg = pvdec_read(pvdec, PVDEC_MAX_FRAME_CONFIG);
	p->max_width = pvdec_parse_max_dim(FIELD_GET(PVDEC_MAX_FRAME_MSVDX_H_MASK,
						     max_frame_cfg),
					   PVDEC_MIN_WIDTH, PVDEC_MAX_WIDTH);
	p->max_height = pvdec_parse_max_dim(FIELD_GET(PVDEC_MAX_FRAME_MSVDX_V_MASK,
						      max_frame_cfg),
					    PVDEC_MIN_HEIGHT, PVDEC_MAX_HEIGHT);
	p->hevc_max_width = pvdec_parse_max_dim(FIELD_GET(PVDEC_MAX_FRAME_HEVC_H_MASK,
							  max_frame_cfg),
						PVDEC_MIN_WIDTH,
						PVDEC_HEVC_MAX_WIDTH);
	p->hevc_max_height = pvdec_parse_max_dim(FIELD_GET(PVDEC_MAX_FRAME_HEVC_V_MASK,
							   max_frame_cfg),
						 PVDEC_MIN_HEIGHT,
						 PVDEC_HEVC_MAX_HEIGHT);

	pvdec_disable_clocks(pvdec);

	dev_info(pvdec->dev, "PVDEC rev %u.%u.%u, %u-bit MMU\n",
		 major, minor, maint, p->addr_width);
	return 0;
}

static void pvdec_check_mmu_requests(struct pvdec_dev *pvdec,
				     unsigned int target_checks,
				     unsigned int max_attempts)
{
	unsigned int checks = 0;
	unsigned int i;

	for (i = 0; i < max_attempts; i++) {
		u32 req = FIELD_GET(PVDEC_MMU_MEM_REQ_TAG_MASK,
				    pvdec_read(pvdec, PVDEC_MMU_MEM_REQ));
		u32 ext = FIELD_GET(PVDEC_MMU_MEM_EXT_RD_MASK,
				    pvdec_read(pvdec, PVDEC_MMU_MEM_EXT_OUTSTANDING));

		if (!req && !ext) {
			if (++checks == target_checks)
				return;
		} else {
			checks = 0;
			usleep_range(PVDEC_POLL_UDELAY,
				     PVDEC_POLL_UDELAY + 20);
		}
	}

	dev_warn(pvdec->dev, "MMU outstanding requests drain timed out\n");
}

static int pvdec_reset(struct pvdec_dev *pvdec, bool skip_pipe_clocks)
{
	u32 reg;
	int ret;

	pvdec_set_clocks(pvdec, PVDEC_CLK_ENABLE_MIN);

	pvdec_write(pvdec, PVDEC_HOST_INT_ENA, 0);
	pvdec_write(pvdec, PVDEC_INT_CLEAR, PVDEC_IRQ_CLEAR_ALL);

	pvdec_set_clocks(pvdec, PVDEC_CLK_ENABLE_ALL);

	if (!skip_pipe_clocks) {
		pvdec_write(pvdec, PVDEC_HOST_PIPE_SELECT,
			    PVDEC_PIPE_SELECT_SINGLE);
		pvdec_write(pvdec, PVDEC_PIXEL_MAN_CLK_ENA,
			    PVDEC_PIXEL_CLK_ENABLE_ALL);
		pvdec_write(pvdec, PVDEC_ENTROPY_MAN_CLK_ENA,
			    PVDEC_ENTROPY_CLK_ENABLE_ALL);
	}

	pvdec_check_mmu_requests(pvdec, PVDEC_MMU_DRAIN_CHECKS,
				 PVDEC_MMU_DRAIN_ATTEMPTS);

	ret = readl_poll_timeout(pvdec->regs + PVDEC_MMU_CONTROL1, reg,
				 !(reg & PVDEC_MMU_SOFT_RESET),
				 PVDEC_POLL_UDELAY, PVDEC_TIMEOUT_US);
	if (ret)
		dev_warn(pvdec->dev, "MMU soft reset(1) poll timeout\n");

	pvdec_write(pvdec, PVDEC_MMU_CONTROL1, PVDEC_MMU_PAUSE_SET);
	pvdec_check_mmu_requests(pvdec, PVDEC_MMU_PAUSE_CHECKS,
				 PVDEC_MMU_PAUSE_ATTEMPTS);

	pvdec_write(pvdec, PVDEC_SOFT_RST,
		    PVDEC_SOFT_RST_PIXEL | PVDEC_SOFT_RST_ENTROPY);
	(void)pvdec_read(pvdec, PVDEC_SOFT_RST);
	pvdec_write(pvdec, PVDEC_SOFT_RST, 0);

	pvdec_write(pvdec, PVDEC_MMU_CONTROL1, PVDEC_MMU_PAUSE_CLEAR);
	ret = readl_poll_timeout(pvdec->regs + PVDEC_MMU_CONTROL1, reg,
				 !(reg & PVDEC_MMU_PAUSE_SET),
				 PVDEC_POLL_UDELAY, PVDEC_TIMEOUT_US);
	if (ret) {
		dev_err(pvdec->dev, "MMU pause clear timed out\n");
		return -EIO;
	}

	pvdec_write(pvdec, PVDEC_MMU_CONTROL1, PVDEC_MMU_SOFT_RESET);
	ret = readl_poll_timeout(pvdec->regs + PVDEC_MMU_CONTROL1, reg,
				 !(reg & PVDEC_MMU_SOFT_RESET),
				 PVDEC_POLL_UDELAY, PVDEC_TIMEOUT_US);
	if (ret)
		dev_warn(pvdec->dev, "MMU soft reset(2) poll timeout\n");

	pvdec_write(pvdec, PVDEC_SOFT_RST, PVDEC_SOFT_RST_CORE);
	ret = readl_poll_timeout(pvdec->regs + PVDEC_SOFT_RST, reg,
				 !(reg & PVDEC_SOFT_RST_CORE),
				 PVDEC_POLL_UDELAY, PVDEC_TIMEOUT_US);
	if (ret) {
		dev_err(pvdec->dev, "PVDEC core soft reset timed out\n");
		return -EIO;
	}

	pvdec_write(pvdec, PVDEC_HOST_INT_ENA, 0);
	pvdec_write(pvdec, PVDEC_INT_CLEAR, PVDEC_IRQ_CLEAR_ALL);
	return 0;
}

static u32 pvdec_get_mtx_ram_size(struct pvdec_dev *pvdec)
{
	u32 dbg = pvdec_read(pvdec, PVDEC_PROC_DEBUG);
	u32 bank_cnt = FIELD_GET(PVDEC_PROC_DEBUG_BANK_CNT_MASK, dbg);
	u32 bank_size = 1U << (FIELD_GET(PVDEC_PROC_DEBUG_BANK_SZ_MASK, dbg) + 2);
	bool new_rep = !!(dbg & PVDEC_PROC_DEBUG_NEW_REP);
	u32 last_bank = FIELD_GET(PVDEC_PROC_DEBUG_LAST_BANK_MASK, dbg);
	u32 last_size;

	if (!bank_cnt)
		return 0;

	if (new_rep) {
		last_size = SZ_1K * last_bank;
	} else {
		if (last_bank >= 30)
			return 0;
		last_size = 1U << (last_bank + 2);
		/* Legacy D5500 4-bank encoding reserves the top 8 KiB of bank 3 */
		if (last_bank == 13 && bank_cnt == 4)
			last_size -= SZ_8K;
	}

	return (bank_cnt - 1) * bank_size + last_size;
}

int pvdec_hw_load_firmware(struct pvdec_dev *pvdec)
{
	const struct firmware *fw;
	const struct {
		__le32 core_size;
		__le32 blob_size;
		__le32 firmware_id;
		__le32 timestamp;
	} *raw_hdr;
	struct pvdec_fw_hdr hdr;
	size_t bin_size;
	int ret;

	ret = request_firmware(&fw, PVDEC_FW_NAME, pvdec->dev);
	if (ret) {
		dev_err(pvdec->dev, "failed to load firmware %s: %d\n",
			PVDEC_FW_NAME, ret);
		return ret;
	}

	if (fw->size <= sizeof(*raw_hdr)) {
		dev_err(pvdec->dev, "firmware too small (%zu bytes)\n", fw->size);
		ret = -EINVAL;
		goto err_rel;
	}

	raw_hdr = (const void *)fw->data;
	hdr.core_size = le32_to_cpu(raw_hdr->core_size);
	hdr.blob_size = le32_to_cpu(raw_hdr->blob_size);
	hdr.firmware_id = le32_to_cpu(raw_hdr->firmware_id);

	bin_size = fw->size - sizeof(*raw_hdr);
	if (!hdr.core_size || (hdr.core_size & 3) ||
	    hdr.core_size > bin_size || hdr.blob_size > bin_size ||
	    PAGE_ALIGN(bin_size) > PVDEC_VA_IMG_BASE - PVDEC_VA_FW_BASE ||
	    (hdr.core_size / 4) > PVDEC_FW_MAX_CORE_DWORDS) {
		dev_err(pvdec->dev, "invalid firmware header (core=%u blob=%u bin=%zu)\n",
			hdr.core_size, hdr.blob_size, bin_size);
		ret = -EINVAL;
		goto err_rel;
	}

	pvdec->fw_hdr = hdr;

	ret = pvdec_buf_alloc_pages(pvdec, bin_size, &pvdec->fw_buf, true);
	if (ret)
		goto err_rel;

	dma_sync_sgtable_for_cpu(pvdec->dev, pvdec->fw_buf.sgt, DMA_BIDIRECTIONAL);
	memcpy(pvdec->fw_buf.vaddr, fw->data + sizeof(*raw_hdr), bin_size);
	dma_sync_sgtable_for_device(pvdec->dev, pvdec->fw_buf.sgt, DMA_BIDIRECTIONAL);
	release_firmware(fw);

	ret = pvdec_buf_alloc_pages(pvdec, PVDEC_RENDEC_SIZE,
				    &pvdec->rendec_buf, false);
	if (ret)
		goto err_free_fw;

	ret = pvdec_h264_init_vlc(pvdec);
	if (ret)
		goto err_free_rendec;

	pvdec->boot_mmu = pvdec_mmu_create(pvdec, false);
	if (!pvdec->boot_mmu) {
		ret = -ENOMEM;
		goto err_free_vlc;
	}

	ret = pvdec_mmu_map_shared(pvdec->boot_mmu);
	if (ret)
		goto err_free_mmu;

	dev_info(pvdec->dev, "loaded %s (id=0x%08x core=%u blob=%u)\n",
		 PVDEC_FW_NAME, pvdec->fw_hdr.firmware_id,
		 pvdec->fw_hdr.core_size, pvdec->fw_hdr.blob_size);
	return 0;

err_free_mmu:
	pvdec_mmu_destroy(pvdec->boot_mmu);
	pvdec->boot_mmu = NULL;
err_free_vlc:
	pvdec_buf_free_pages(pvdec, &pvdec->h264_vlc_buf);
err_free_rendec:
	pvdec_buf_free_pages(pvdec, &pvdec->rendec_buf);
err_free_fw:
	pvdec_buf_free_pages(pvdec, &pvdec->fw_buf);
	return ret;
err_rel:
	release_firmware(fw);
	return ret;
}

void pvdec_hw_free_firmware(struct pvdec_dev *pvdec)
{
	if (pvdec->boot_mmu) {
		pvdec_mmu_destroy(pvdec->boot_mmu);
		pvdec->boot_mmu = NULL;
	}
	pvdec_buf_free_pages(pvdec, &pvdec->h264_vlc_buf);
	pvdec_buf_free_pages(pvdec, &pvdec->rendec_buf);
	pvdec_buf_free_pages(pvdec, &pvdec->fw_buf);
}

static int pvdec_send_init_msg(struct pvdec_dev *pvdec)
{
	u32 msg[9] = { 0 };
	u32 rendec_pages = pvdec->rendec_buf.size >> PVDEC_MMU_PAGE_SHIFT;

	msg[0] = FIELD_PREP(PVDEC_MSG_TYPE_MASK, PVDEC_MSG_INIT) |
		 FIELD_PREP(PVDEC_MSG_SIZE_MASK, ARRAY_SIZE(msg));
	msg[3] = PVDEC_VA_RENDEC_BASE;
	msg[4] = FIELD_PREP(PVDEC_MSG_INIT_RENDEC_PAGES_MASK, rendec_pages);
	msg[5] = PVDEC_MSG_INIT_MAX_H_PIPE_WAIT_MASK; /* MIN_H_FOR_DUAL_PIPE=0 */
	msg[8] = PVDEC_INIT_FWWDT_MS;

	return pvdec_hw_send_msg(pvdec, msg, ARRAY_SIZE(msg), 0);
}

static int pvdec_parse_vlr_ring(struct pvdec_dev *pvdec, u32 conf_reg,
				struct pvdec_ring_info *ring, const char *name)
{
	u32 reg = pvdec_read(pvdec, conf_reg);
	u32 off_bytes = FIELD_GET(PVDEC_VLR_RING_OFF_MASK, reg);

	ring->size_dwords = FIELD_GET(PVDEC_VLR_RING_SIZE_MASK, reg);
	ring->off_dwords = off_bytes / 4;
	if ((off_bytes & 3) || !ring->size_dwords ||
	    ring->off_dwords + ring->size_dwords > PVDEC_VLR_DWORDS) {
		dev_err(pvdec->dev, "invalid %s VLR ring config (0x%08x)\n",
			name, reg);
		return -EIO;
	}

	return 0;
}

static int pvdec_hw_dma_firmware(struct pvdec_dev *pvdec, u32 *out_freq_khz)
{
	u32 fw_dwords = pvdec->fw_hdr.core_size / 4;
	u32 reg, t_start, t_end, prev_cnt, stalled;
	ktime_t k_start;
	s64 elapsed_us;
	int i;

	*out_freq_khz = 0;

	/* Prepare firmware upload */
	pvdec_write(pvdec, MTX_SOFT_RESET, MTX_SOFT_RESET_BIT);

	for (i = 0; i < PVDEC_FW_COMMS_HDR_DWORDS; i++)
		pvdec_write(pvdec, PVDEC_VLR_OFFSET + i * 4, 0);

	pvdec_write(pvdec, PVDEC_VLR_FW_FLAGS, PVDEC_FWFLAGS_DEFAULT);
	pvdec_write(pvdec, PVDEC_VLR_SIGNATURE, PVDEC_VLR_SIGNATURE_INIT);

	pvdec_write(pvdec, PVDEC_MMU_ADDRESS_CONTROL, PVDEC_MMU_ENA_EXT_ADDR);
	pvdec_write(pvdec, PVDEC_DMAC_SETUP(0), PVDEC_VA_FW_BASE);
	pvdec_write(pvdec, PVDEC_MMU_DIR_BASE_ADDR, pvdec->boot_mmu->ptd);
	pvdec_write(pvdec, PVDEC_MMU_BANK_INDEX, 0);
	pvdec_write(pvdec, MTX_SYSC_TIMERDIV, MTX_TIMERDIV_EN);

	/* Start firmware DMA transfer on channel 0 with auto-boot */
	pvdec_write(pvdec, PVDEC_HOST_PIPE_SELECT, PVDEC_PIPE_SELECT_SINGLE);
	reg = pvdec_read(pvdec, PVDEC_PIXEL_MAN_CLK_ENA);
	pvdec_write(pvdec, PVDEC_PIXEL_MAN_CLK_ENA, reg | PVDEC_PIXEL_CLK_REG_DMAC);

	/* Pad MTX core DMA length by 8 dwords so the trailing burst flushes */
	pvdec_write(pvdec, MTX_SYSC_CDMAA, 0);
	pvdec_write(pvdec, MTX_SYSC_CDMAC,
		    MTX_CDMAC_ENABLE |
		    FIELD_PREP(MTX_CDMAC_LENGTH_MASK, ALIGN(fw_dwords, 8) + 8));

	pvdec_write(pvdec, PVDEC_PROC_DMAC_CONTROL, PVDEC_BOOT_ON_DMA_CH0);
	pvdec_write(pvdec, PVDEC_PIXEL_CONTROL_0, 0);

	/* DMAC channel soft-reset requires two consecutive SRST writes */
	pvdec_write(pvdec, PVDEC_DMAC_COUNT(0), PVDEC_DMAC_COUNT_SRST);
	pvdec_write(pvdec, PVDEC_DMAC_COUNT(0), PVDEC_DMAC_COUNT_SRST);
	pvdec_write(pvdec, PVDEC_DMAC_COUNT(0), 0);

	pvdec_write(pvdec, PVDEC_DMAC_PER_HOLD(0), PVDEC_DMAC_PER_HOLD_VAL);
	pvdec_write(pvdec, PVDEC_DMAC_IRQ_STAT(0), 0);
	pvdec_write(pvdec, PVDEC_DMAC_PERIPH_ADDR(0), MTX_SYSC_CDMAT_OFF);
	pvdec_write(pvdec, PVDEC_DMAC_PERIPH(0), PVDEC_DMAC_PERIPH_BURST_1);

	reg = PVDEC_DMAC_COUNT_TRANSFER_IEN | PVDEC_DMAC_COUNT_PI_1 |
	      FIELD_PREP(PVDEC_DMAC_COUNT_CNT_MASK, fw_dwords);
	pvdec_write(pvdec, PVDEC_DMAC_COUNT(0), reg);

	t_start = pvdec_read(pvdec, MTX_SYSC_TXTIMER);
	k_start = ktime_get();
	pvdec_write(pvdec, PVDEC_DMAC_COUNT(0), reg | PVDEC_DMAC_COUNT_EN);

	prev_cnt = fw_dwords;
	stalled = 0;
	while (1) {
		u32 cnt = FIELD_GET(PVDEC_DMAC_COUNT_CNT_MASK,
				    pvdec_read(pvdec, PVDEC_DMAC_COUNT(0)));

		if (cnt == 0)
			break;
		if (cnt == prev_cnt) {
			if (++stalled >= PVDEC_TIMEOUT_COUNT) {
				dev_err(pvdec->dev, "FW DMA stalled at %u dwords\n", cnt);
				return -ETIMEDOUT;
			}
		} else {
			prev_cnt = cnt;
			stalled = 0;
		}
		usleep_range(PVDEC_FW_DMA_POLL_MIN_US,
			     PVDEC_FW_DMA_POLL_MAX_US);
	}

	t_end = pvdec_read(pvdec, MTX_SYSC_TXTIMER);
	elapsed_us = ktime_us_delta(ktime_get(), k_start);
	if (elapsed_us > 0 && (t_end - t_start))
		*out_freq_khz = (u32)div64_s64((s64)(u32)(t_end - t_start) * 1000,
					       elapsed_us);
	return 0;
}

int pvdec_hw_power_on(struct pvdec_dev *pvdec)
{
	/* Default Bus4 MMU tiled aperture windows (all outside untiled VA pools) */
	static const u32 tile_min[4] = { 0x40000000, 0x50000000, 0x70000000, 0xA0000000 };
	static const u32 tile_max[4] = { 0x4FFFFFFF, 0x6FFFFFFF, 0x9FFFFFFF, 0xCFFFFFFF };
	u32 mtx_ram, reg, freq_khz, timer_div;
	int i, ret;

	if (READ_ONCE(pvdec->hw_faulted))
		return -EIO;
	if (pvdec->hw_on)
		return 0;

	ret = pvdec_reset(pvdec, false);
	if (ret) {
		pvdec_disable_clocks(pvdec);
		return ret;
	}

	mtx_ram = pvdec_get_mtx_ram_size(pvdec);
	if (mtx_ram < pvdec->fw_hdr.core_size) {
		dev_err(pvdec->dev, "MTX RAM (%u) smaller than FW core (%u)\n",
			mtx_ram, pvdec->fw_hdr.core_size);
		pvdec_disable_clocks(pvdec);
		return -EINVAL;
	}

	ret = pvdec_hw_dma_firmware(pvdec, &freq_khz);
	if (ret)
		goto err_hw;

	/* Post-boot MMU & MTX timer configuration */
	reg = pvdec_read(pvdec, PVDEC_MMU_CONTROL0);
	reg &= ~PVDEC_MMU_CTRL0_BYPASS;
	reg |= PVDEC_MMU_USE_TILE_STRIDE_CTX;
	pvdec_write(pvdec, PVDEC_MMU_CONTROL0, reg);

	for (i = 0; i < 4; i++) {
		pvdec_write(pvdec, PVDEC_MMU_TILE_MIN_ADDR(i), tile_min[i]);
		pvdec_write(pvdec, PVDEC_MMU_TILE_MAX_ADDR(i), tile_max[i]);
	}

	/* MTX timer ticks at clk / (2 * (div + 1)); target ~1 MHz tick rate */
	timer_div = (freq_khz >= 2000) ? ((freq_khz / 1000 - 1) / 2) :
		    PVDEC_MTX_DEFAULT_TIMER_DIV;
	timer_div = min_t(u32, timer_div, FIELD_MAX(MTX_TIMERDIV_MASK));
	pvdec_write(pvdec, MTX_SYSC_TIMERDIV, 0);
	pvdec_write(pvdec, MTX_SYSC_TIMERDIV,
		    MTX_TIMERDIV_EN | FIELD_PREP(MTX_TIMERDIV_MASK, timer_div));

	/* Poll firmware ready signature */
	ret = readl_poll_timeout(pvdec->regs + PVDEC_VLR_SIGNATURE, reg,
				 reg == PVDEC_FW_READY_SIG,
				 PVDEC_POLL_UDELAY, PVDEC_FW_BOOT_TIMEOUT_US);
	if (ret) {
		dev_err(pvdec->dev, "FW boot timed out (sig=0x%08x status=0x%08x pc=0x%08x)\n",
			reg, pvdec_read(pvdec, PVDEC_VLR_FW_STATUS),
			pvdec_read(pvdec, PVDEC_VLR_MTX_PC));
		goto err_hw;
	}

	ret = pvdec_parse_vlr_ring(pvdec, PVDEC_VLR_TO_MTX_CONF,
				   &pvdec->to_mtx, "to_mtx");
	if (ret)
		goto err_hw;

	ret = pvdec_parse_vlr_ring(pvdec, PVDEC_VLR_TO_HOST_CONF,
				   &pvdec->to_host, "to_host");
	if (ret)
		goto err_hw;

	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		pvdec_write(pvdec, PVDEC_INT_CLEAR, PVDEC_IRQ_CLEAR_ALL);
		pvdec->hw_on = true;
		pvdec_write(pvdec, PVDEC_HOST_INT_ENA,
			    PVDEC_IRQ_PROC | PVDEC_IRQ_MMU_FAULT);
	}
	pvdec->hw_reset_gen++;
	pvdec->last_ptd = 0;

	ret = pvdec_send_init_msg(pvdec);
	if (ret) {
		dev_err(pvdec->dev, "failed to send FW_DEVA_INIT: %d\n", ret);
		goto err_hw;
	}

	dev_info(pvdec->dev, "PVDEC firmware booted (to_mtx=%u, to_host=%u dwords)\n",
		 pvdec->to_mtx.size_dwords, pvdec->to_host.size_dwords);
	return 0;

err_hw:
	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		pvdec->hw_on = false;
		pvdec->mmu_fault_pending = false;
		pvdec_write(pvdec, PVDEC_HOST_INT_ENA, 0);
	}
	pvdec_write(pvdec, PVDEC_DMAC_COUNT(0), PVDEC_DMAC_COUNT_SRST);
	if (pvdec_reset(pvdec, true)) {
		dev_err(pvdec->dev, "PVDEC reset failed during power-on recovery, halting device\n");
		WRITE_ONCE(pvdec->hw_faulted, true);
	}
	pvdec_disable_clocks(pvdec);
	return ret;
}

int pvdec_hw_power_off(struct pvdec_dev *pvdec)
{
	int ret;

	if (!pvdec->hw_on)
		return 0;

	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		pvdec_write(pvdec, PVDEC_HOST_INT_ENA, 0);
		(void)pvdec_read(pvdec, PVDEC_HOST_INT_ENA);
		pvdec->hw_on = false;
		pvdec->mmu_fault_pending = false;
	}

	ret = pvdec_reset(pvdec, true);
	pvdec_disable_clocks(pvdec);
	if (ret) {
		dev_err(pvdec->dev, "PVDEC reset failed (%d), halting device\n", ret);
		WRITE_ONCE(pvdec->hw_faulted, true);
	}
	return ret;
}

void pvdec_hw_mmu_flush(struct pvdec_dev *pvdec)
{
	u32 reg;

	if (!pvdec->hw_on)
		return;

	reg = pvdec_read(pvdec, PVDEC_MMU_CONTROL1);
	if (reg == PVDEC_INVALID_HW_STATE)
		return;

	pvdec_write(pvdec, PVDEC_MMU_CONTROL1, reg | PVDEC_MMU_INVALDC);
}

int pvdec_hw_send_msg(struct pvdec_dev *pvdec, u32 *msg, u32 dwords, u16 msg_id)
{
	u32 size = pvdec->to_mtx.size_dwords;
	u32 off = pvdec->to_mtx.off_dwords;
	u32 rd_idx, wr_idx, i;

	if (!dwords || dwords > PVDEC_MSG_MAX_DWORDS)
		return -EINVAL;

	if (!pvdec->hw_on || !size || dwords >= size)
		return -EIO;

	rd_idx = pvdec_read(pvdec, PVDEC_VLR_TO_MTX_RD_IDX);
	wr_idx = pvdec_read(pvdec, PVDEC_VLR_TO_MTX_WR_IDX);
	if (rd_idx >= size || wr_idx >= size) {
		dev_err(pvdec->dev, "corrupt to_mtx ring indices (rd=%u wr=%u size=%u)\n",
			rd_idx, wr_idx, size);
		return -EIO;
	}

	if (wr_idx >= rd_idx) {
		if (wr_idx + dwords > size ||
		    (wr_idx + dwords == size && !rd_idx)) {
			if (dwords >= rd_idx)
				return -EBUSY;

			/* Pad remaining tail to wrap wr_idx to 0 */
			do {
				u32 pad = min_t(u32, size - wr_idx, PVDEC_MSG_MAX_DWORDS);
				u32 pad_hdr = FIELD_PREP(PVDEC_MSG_TYPE_MASK,
							 PVDEC_MSG_PADDING) |
					      FIELD_PREP(PVDEC_MSG_SIZE_MASK, pad);

				pvdec_write(pvdec, PVDEC_VLR_OFFSET + (off + wr_idx) * 4,
					    pad_hdr);
				wr_idx += pad;
				if (wr_idx == size)
					wr_idx = 0;
				pvdec_write(pvdec, PVDEC_VLR_TO_MTX_WR_IDX, wr_idx);
				pvdec_write(pvdec, MTX_KICKI, 1);
			} while (wr_idx);
		}
	} else {
		if (wr_idx + dwords >= rd_idx)
			return -EBUSY;
	}

	msg[0] &= ~(PVDEC_MSG_SIZE_MASK | PVDEC_MSG_ID_MASK);
	msg[0] |= FIELD_PREP(PVDEC_MSG_SIZE_MASK, dwords) |
		  FIELD_PREP(PVDEC_MSG_ID_MASK, msg_id);

	for (i = 0; i < dwords; i++)
		pvdec_write(pvdec, PVDEC_VLR_OFFSET + (off + wr_idx + i) * 4, msg[i]);

	wr_idx += dwords;
	if (wr_idx == size)
		wr_idx = 0;

	pvdec_write(pvdec, PVDEC_VLR_TO_MTX_WR_IDX, wr_idx);
	pvdec_write(pvdec, MTX_KICKI, 1);
	return 0;
}

static int pvdec_hw_recv_msg(struct pvdec_dev *pvdec, u32 *buf, u32 *out_dwords)
{
	u32 size = pvdec->to_host.size_dwords;
	u32 off = pvdec->to_host.off_dwords;
	u32 rd_idx, wr_idx, avail, hdr, dwords, idx, i;

	if (!size)
		return -EIO;

	wr_idx = pvdec_read(pvdec, PVDEC_VLR_TO_HOST_WR_IDX);
	rd_idx = pvdec_read(pvdec, PVDEC_VLR_TO_HOST_RD_IDX);
	if (wr_idx >= size || rd_idx >= size) {
		dev_err(pvdec->dev, "corrupt to_host ring indices (rd=%u wr=%u size=%u)\n",
			rd_idx, wr_idx, size);
		return -EIO;
	}
	if (wr_idx == rd_idx)
		return 0;

	avail = (wr_idx >= rd_idx) ? (wr_idx - rd_idx) : (size - rd_idx + wr_idx);
	hdr = pvdec_read(pvdec, PVDEC_VLR_OFFSET + (off + rd_idx) * 4);
	dwords = FIELD_GET(PVDEC_MSG_SIZE_MASK, hdr);
	if (!dwords || dwords > PVDEC_MSG_MAX_DWORDS || dwords > avail) {
		dev_err(pvdec->dev, "corrupt MTX->Host msg header 0x%08x (avail=%u)\n",
			hdr, avail);
		return -EIO;
	}

	buf[0] = hdr;
	idx = rd_idx + 1;
	if (idx == size)
		idx = 0;
	for (i = 1; i < dwords; i++) {
		buf[i] = pvdec_read(pvdec, PVDEC_VLR_OFFSET + (off + idx) * 4);
		if (++idx == size)
			idx = 0;
	}

	pvdec_write(pvdec, PVDEC_VLR_TO_HOST_RD_IDX, idx);
	*out_dwords = dwords;
	return 1;
}

irqreturn_t pvdec_hw_irq_handler(int irq, void *priv)
{
	struct pvdec_dev *pvdec = priv;
	u32 status, ena;

	scoped_guard(spinlock, &pvdec->irq_lock) {
		if (!pvdec->hw_on)
			return IRQ_NONE;

		ena = pvdec_read(pvdec, PVDEC_HOST_INT_ENA);
		status = pvdec_read(pvdec, PVDEC_INT_STAT) & ena;
		if (!status)
			return IRQ_NONE;

		if (status & PVDEC_IRQ_MMU_FAULT) {
			pvdec->mmu_fault_pending = true;
			pvdec_write(pvdec, PVDEC_HOST_INT_ENA,
				    ena & ~PVDEC_IRQ_MMU_FAULT);
		}

		pvdec_write(pvdec, PVDEC_INT_CLEAR, status);
	}

	return IRQ_WAKE_THREAD;
}

irqreturn_t pvdec_hw_irq_thread(int irq, void *priv)
{
	struct pvdec_dev *pvdec = priv;
	u32 msg[PVDEC_MSG_MAX_DWORDS];
	u32 dwords;
	bool mmu_fault;
	int rret = 0;

	mutex_lock(&pvdec->hw_lock);
	if (!pvdec->hw_on) {
		mutex_unlock(&pvdec->hw_lock);
		return IRQ_HANDLED;
	}

	scoped_guard(spinlock_irqsave, &pvdec->irq_lock) {
		mmu_fault = pvdec->mmu_fault_pending;
		pvdec->mmu_fault_pending = false;
	}

	if (mmu_fault) {
		u32 st0 = pvdec_read(pvdec, PVDEC_MMU_STATUS0);
		u32 st1 = pvdec_read(pvdec, PVDEC_MMU_STATUS1);
		u64 job_seq = pvdec->active_job_seq;

		mutex_unlock(&pvdec->hw_lock);

		dev_err(pvdec->dev,
			"PVDEC MMU fault: va=0x%08lx %s %s req_id=0x%lx\n",
			st0 & PVDEC_MMU_STATUS0_VA_MASK,
			(st0 & PVDEC_MMU_STATUS0_PF) ? "page_fault" : "prot_fault",
			(st1 & PVDEC_MMU_STATUS1_RNW) ? "read" : "write",
			FIELD_GET(PVDEC_MMU_STATUS1_REQ_ID_MASK, st1));
		pvdec_hw_job_completed(pvdec, job_seq, false, true);
		return IRQ_HANDLED;
	}

	while (pvdec->hw_on && (rret = pvdec_hw_recv_msg(pvdec, msg, &dwords)) > 0) {
		u8 type = FIELD_GET(PVDEC_MSG_TYPE_MASK, msg[0]);
		u16 msg_id = FIELD_GET(PVDEC_MSG_ID_MASK, msg[0]);
		bool not_last = !!(msg[0] & PVDEC_MSG_NOT_LAST);
		u64 job_seq = pvdec->active_job_seq;

		switch (type) {
		case PVDEC_MSG_COMPLETED: {
			u16 err_flags;

			if (dwords < 4) {
				mutex_unlock(&pvdec->hw_lock);
				dev_err(pvdec->dev, "short COMPLETED msg (%u dwords)\n", dwords);
				pvdec_hw_job_completed(pvdec, job_seq, false, true);
				return IRQ_HANDLED;
			}
			if (not_last)
				break;
			if (!READ_ONCE(pvdec->active_ctx) ||
			    msg_id != pvdec->active_msg_id ||
			    msg[2] != pvdec->active_trans_id) {
				dev_warn(pvdec->dev,
					 "ignoring stale COMPLETED (msg_id=0x%04x/0x%04x trans=0x%08x/0x%08x)\n",
					 msg_id, pvdec->active_msg_id,
					 msg[2], pvdec->active_trans_id);
				break;
			}
			err_flags = FIELD_GET(PVDEC_MSG_COMPL_ERR_FLAGS_MASK, msg[3]);
			if (err_flags)
				dev_warn(pvdec->dev,
					 "decode completed with err_flags=0x%04x trans=0x%08x\n",
					 err_flags, msg[2]);
			mutex_unlock(&pvdec->hw_lock);
			pvdec_hw_job_completed(pvdec, job_seq,
					       err_flags == 0, false);
			mutex_lock(&pvdec->hw_lock);
			break;
		}
		case PVDEC_MSG_PANIC:
			mutex_unlock(&pvdec->hw_lock);
			dev_err(pvdec->dev,
				"PVDEC FW PANIC: trans=0x%08x err=0x%08x msg_id=0x%04x\n",
				(dwords > 2) ? msg[2] : 0,
				(dwords > 3) ? msg[3] : 0, msg_id);
			pvdec_hw_job_completed(pvdec, job_seq, false, true);
			return IRQ_HANDLED;
		case PVDEC_MSG_ASSERT:
			mutex_unlock(&pvdec->hw_lock);
			dev_err(pvdec->dev,
				"PVDEC FW ASSERT: hash=0x%08x line=%u\n",
				(dwords > 1) ? msg[1] : 0,
				(dwords > 2) ?
				(u32)FIELD_GET(PVDEC_MSG_ASSERT_LINE_MASK, msg[2]) : 0);
			pvdec_hw_job_completed(pvdec, job_seq, false, true);
			return IRQ_HANDLED;
		case PVDEC_MSG_STACK_OVERFLOW:
			mutex_unlock(&pvdec->hw_lock);
			dev_err(pvdec->dev, "PVDEC FW STACK OVERFLOW: task=0x%08x\n",
				(dwords > 1) ? msg[1] : 0);
			pvdec_hw_job_completed(pvdec, job_seq, false, true);
			return IRQ_HANDLED;
		case PVDEC_MSG_DEC_REQ_RECV:
		case PVDEC_MSG_PERF:
		case PVDEC_MSG_EMPTY_COMPL:
		case PVDEC_MSG_PADDING:
			break;
		default:
			dev_dbg(pvdec->dev, "unhandled MTX msg type=0x%02x dwords=%u\n",
				type, dwords);
			break;
		}
	}

	if (pvdec->hw_on && rret < 0) {
		u64 job_seq = pvdec->active_job_seq;

		mutex_unlock(&pvdec->hw_lock);
		pvdec_hw_job_completed(pvdec, job_seq, false, true);
		return IRQ_HANDLED;
	}

	mutex_unlock(&pvdec->hw_lock);
	return IRQ_HANDLED;
}

/* ==================== Control Buffer & Alternate Output ==================== */

int pvdec_prepare_alt_output(struct pvdec_ctx *ctx,
			     struct pvdec_vb2_buf *dst_pbuf,
			     u32 w, u32 h, u8 bit_depth_y_m8,
			     u8 bit_depth_c_m8, u8 chroma_idc,
			     const u32 plane_va[3], u32 y_stride, u32 uv_stride,
			     struct pvdec_alt_cfg *alt)
{
	u32 dst_w = ctx->dst_fmt.width;
	u32 dst_h = ctx->dst_fmt.height;
	bool rot90 = (ctx->rotate == 90 || ctx->rotate == 270);
	int ret;

	memset(alt, 0, sizeof(*alt));
	alt->do_rotate = (ctx->rotate != 0);
	/* D5500 silicon does not support simultaneous rotation and downscaling */
	alt->do_scale = !alt->do_rotate && (dst_w < w || dst_h < h);
	alt->use_alt = alt->do_rotate || alt->do_scale;

	if (alt->do_rotate && READ_ONCE(ctx->dst_field) == V4L2_FIELD_INTERLACED)
		return -EINVAL;

	if (alt->do_scale) {
		if (dst_w > w || dst_h > h ||
		    dst_w * 4 < w || dst_h * 4 < h)
			return -EINVAL;
	} else {
		u32 h_align = (READ_ONCE(ctx->dst_field) == V4L2_FIELD_INTERLACED) ? 32 : 16;
		u32 req_w = rot90 ? ALIGN(h, h_align) : w;
		u32 req_h = rot90 ? w : ALIGN(h, h_align);

		if (dst_w < req_w || dst_h < req_h)
			return -EINVAL;
	}

	if (alt->use_alt) {
		u32 bpp = (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010) ? 2 : 1;
		u32 h_align = (READ_ONCE(ctx->dst_field) == V4L2_FIELD_INTERLACED) ? 32 : 16;
		u32 recon_h = ALIGN(h, h_align);
		u32 recon_y_size, recon_c_size;
		size_t recon_size;

		alt->recon_y_stride = ALIGN(w * bpp, PVDEC_HW_ALIGN);
		alt->recon_uv_stride = alt->recon_y_stride;
		recon_y_size = ALIGN(alt->recon_y_stride * recon_h, PVDEC_HW_ALIGN);
		recon_c_size = (chroma_idc == 1) ?
			       ALIGN(alt->recon_uv_stride * (recon_h / 2), PVDEC_HW_ALIGN) :
			       recon_y_size;
		recon_size = ALIGN(recon_y_size + recon_c_size, PVDEC_MMU_PAGE_SIZE);

		ret = pvdec_buf_ensure_sg(ctx, ctx->mmu->img_pool,
					  &dst_pbuf->recon_buf, recon_size);
		if (ret)
			return ret;
		alt->recon_va[0] = dst_pbuf->recon_buf.dev_va;
		alt->recon_va[1] = dst_pbuf->recon_buf.dev_va + recon_y_size;
		alt->recon_va[2] = 0;
		alt->alt_va[0] = plane_va[0];
		alt->alt_va[1] = plane_va[1];
		alt->alt_va[2] = plane_va[2];

		alt->alt_rot_reg = PVDEC_ALT_ROT_EXT_STRIDE |
				   PVDEC_ALT_ROT_ALT_OUT_EN |
				   FIELD_PREP(PVDEC_ALT_ROT_STRIDE_MASK,
					      y_stride >> PVDEC_HW_ALIGN_SHIFT);
		if (alt->do_rotate)
			alt->alt_rot_reg |= FIELD_PREP(PVDEC_ALT_ROT_ANGLE_MASK,
						       ctx->rotate / 90);
		if (alt->do_scale)
			alt->alt_rot_reg |= PVDEC_ALT_ROT_SCALE_EN |
					    PVDEC_ALT_ROT_SCALE_LUMA |
					    PVDEC_ALT_ROT_SCALE_CHROMA;
		alt->chroma_strides_reg =
			FIELD_PREP(PVDEC_CHROMA_STRIDE_ALT_MASK,
				   uv_stride >> PVDEC_HW_ALIGN_SHIFT) |
			FIELD_PREP(PVDEC_CHROMA_STRIDE_RECON_MASK,
				   alt->recon_uv_stride >> PVDEC_HW_ALIGN_SHIFT);
		alt->alt_ctrl_reg =
			FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_BD_MASK, bit_depth_c_m8) |
			FIELD_PREP(PVDEC_EXT_OPMODE_LUMA_BD_MASK, bit_depth_y_m8) |
			FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_IDC_MASK, chroma_idc);

		if (alt->do_scale) {
			/* Q3.13 fixed-point source-to-destination scaler pitch */
			u32 hp = min_t(u32, ((w << 14) / dst_w) >> 1,
				       FIELD_MAX(PVDEC_PITCH_LUMA_MASK));
			u32 vp = min_t(u32, (((h << 14) / dst_h) + 1) >> 1,
				       FIELD_MAX(PVDEC_PITCH_LUMA_MASK));

			alt->h_pitch = FIELD_PREP(PVDEC_PITCH_CHROMA_MASK, hp >> 1) |
				       FIELD_PREP(PVDEC_PITCH_LUMA_MASK, hp);
			alt->v_pitch = FIELD_PREP(PVDEC_PITCH_CHROMA_MASK, vp >> 1) |
				       FIELD_PREP(PVDEC_PITCH_LUMA_MASK, vp);
			if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_HEVC_SLICE)
				alt->scaled_disp =
					FIELD_PREP(PVDEC_DIM16_H_MASK, h - 1) |
					FIELD_PREP(PVDEC_DIM16_W_MASK, w - 1);
			else
				alt->scaled_disp =
					FIELD_PREP(PVDEC_DISP_SIZE_H_MASK,
						   min_t(u32, h - 1,
							 FIELD_MAX(PVDEC_DISP_SIZE_H_MASK))) |
					FIELD_PREP(PVDEC_DISP_SIZE_W_MASK,
						   min_t(u32, w - 1,
							 FIELD_MAX(PVDEC_DISP_SIZE_W_MASK)));
			alt->scale_out =
				FIELD_PREP(PVDEC_DIM16_H_MASK, dst_h - 1) |
				FIELD_PREP(PVDEC_DIM16_W_MASK, dst_w - 1);
		}
	} else {
		alt->recon_va[0] = plane_va[0];
		alt->recon_va[1] = plane_va[1];
		alt->recon_va[2] = plane_va[2];
		alt->recon_y_stride = y_stride;
		alt->recon_uv_stride = uv_stride;
		alt->alt_rot_reg = PVDEC_ALT_ROT_EXT_STRIDE;
		alt->chroma_strides_reg =
			FIELD_PREP(PVDEC_CHROMA_STRIDE_RECON_MASK,
				   alt->recon_uv_stride >> PVDEC_HW_ALIGN_SHIFT);
		alt->alt_ctrl_reg =
			FIELD_PREP(PVDEC_EXT_OPMODE_CHROMA_BD_MASK, bit_depth_c_m8) |
			FIELD_PREP(PVDEC_EXT_OPMODE_LUMA_BD_MASK, bit_depth_y_m8);
	}

	return 0;
}

u32 *pvdec_begin_ctrl_alloc(struct pvdec_ctx *ctx, u32 trans_id,
			    u32 bs_va, u32 bs_len, u32 hdr_size,
			    int cur_idx, int prev_idx, bool load_ctx,
			    u32 ext_op_mode, const struct pvdec_alt_cfg *alt,
			    struct pvdec_vdec_ext_cmd **out_ext)
{
	u32 *p = ctx->ctrl_alloc_buf.vaddr;
	struct pvdec_ctrl_alloc_header *ca_hdr;
	struct pvdec_vdec_ext_cmd *ext;

	/* 1. Bitstream segment */
	*p++ = PVDEC_CMD_BITSTREAM_SEGMENTS | PVDEC_CMD_BITSTREAM_EOP;
	*p++ = bs_len;
	*p++ = bs_len;
	*p++ = bs_va;

	/* 2. ctrl_alloc_header */
	ca_hdr = (struct pvdec_ctrl_alloc_header *)p;
	memset(ca_hdr, 0, sizeof(*ca_hdr));
	ca_hdr->cmd_additional_params = PVDEC_CMD_CTRL_ALLOC_HEADER;
	ca_hdr->chroma_strides = alt->chroma_strides_reg;
	ca_hdr->alt_output_addr[0] = alt->alt_va[0];
	ca_hdr->alt_output_addr[1] = alt->alt_va[1];
	ca_hdr->alt_output_flags = alt->alt_rot_reg;
	ca_hdr->ext_opmode = ext_op_mode;
	p += sizeof(*ca_hdr) / sizeof(u32);

	/* 3. vdec_ext_cmd */
	ext = (struct pvdec_vdec_ext_cmd *)p;
	memset(ext, 0, sizeof(*ext));
	ext->cmd = PVDEC_CMD_VDEC_EXT;
	ext->trans_id = trans_id;
	ext->hdr_addr = ctx->hdr_buf.dev_va;
	ext->hdr_size = hdr_size;
	ext->ctx_save_addr = ctx->fw_ctx_buf[cur_idx].dev_va;
	ext->ctx_load_addr = load_ctx ? ctx->fw_ctx_buf[prev_idx].dev_va : 0;
	ext->buf_ctrl_addr = ctx->buf_ctrl_buf.dev_va;
	ext->last_luma_recon = alt->recon_va[0];
	ext->last_chroma_recon = alt->recon_va[1];
	ext->luma_err_base = alt->recon_va[0];
	ext->chroma_err_base = alt->recon_va[1];
	ext->scaled_display_size = alt->scaled_disp;
	ext->horz_scale_control = alt->h_pitch;
	ext->vert_scale_control = alt->v_pitch;
	ext->scale_output_size = alt->scale_out;
	ext->parser_mode = PVDEC_PARSER_SCP_ONLY;
	ext->intra_buf_base_addr = ctx->intra_buf.dev_va;
	ext->intra_buf_size_per_pipe = ctx->intra_buf.size;
	ext->intra_buf_size_per_plane =
		ALIGN_DOWN(ctx->intra_buf.size / 3, PVDEC_HW_ALIGN);
	ext->chroma2reconstructed_addr = alt->recon_va[2];
	ext->luma_alt_addr = alt->alt_va[0];
	ext->chroma_alt_addr = alt->alt_va[1];
	ext->chroma2alt_addr = alt->alt_va[2];
	ext->aux_line_buf_size_per_pipe = ctx->aux_line_buf.size;
	ext->aux_line_buffer_base_addr = ctx->aux_line_buf.dev_va;
	ext->alt_output_pict_rotation = alt->alt_rot_reg;
	ext->flags = pvdec_is_vu_order(ctx) ? PVDEC_VDEC_EXT_FLAG_VU_ORDER : 0;
	p += sizeof(*ext) / sizeof(u32);

	if (out_ext)
		*out_ext = ext;
	return p;
}

u32 *pvdec_append_scaler_cmds(u32 *p, const struct pvdec_alt_cfg *alt)
{
	int i;

	if (!alt->do_scale)
		return p;

	*p++ = PVDEC_CMD_RENDEC_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 3) |
	       PVDEC_VDMC_SCALER_LUMA_BASE;
	*p++ = alt->scaled_disp;
	*p++ = alt->h_pitch;
	*p++ = alt->v_pitch;
	*p++ = PVDEC_CMD_RENDEC_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 16) |
	       PVDEC_VDMC_SCALER_COEFFS;
	for (i = 0; i < 16; i++)
		*p++ = PVDEC_SCALER_COEFF_IDENTITY;
	*p++ = PVDEC_CMD_RENDEC_BLOCK | FIELD_PREP(PVDEC_CMD_WORD_CNT_MASK, 3) |
	       PVDEC_VDMC_SCALE_OUTPUT_SIZE;
	*p++ = alt->scale_out;
	*p++ = alt->h_pitch;
	*p++ = alt->v_pitch;
	return p;
}
