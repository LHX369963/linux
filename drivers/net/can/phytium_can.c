// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 CAN/CAN-FD controller driver
 *
 * Copyright (c) 2021-2024 Phytium Technology Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/can/dev.h>
#include <linux/can/skb.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/ethtool.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/unaligned.h>

struct phytium_can_dev {
	struct can_priv can;
	struct napi_struct napi;
	struct clk *clk;
	spinlock_t lock; /* serialize controller register and echo-slot state */
	void __iomem *base;
	bool is_tx_done;
};

enum phytium_can_reg {
	CAN_CTRL		= 0x00,
	CAN_INTR		= 0x04,
	CAN_ARB_RATE_CTRL	= 0x08,
	CAN_DAT_RATE_CTRL	= 0x0c,
	CAN_ACC_ID0_MASK	= 0x20,
	CAN_ACC_ID1_MASK	= 0x24,
	CAN_ACC_ID2_MASK	= 0x28,
	CAN_ACC_ID3_MASK	= 0x2c,
	CAN_ERROR_CNT		= 0x34,
	CAN_FIFO_CNT		= 0x38,
	CAN_FRM_INFO		= 0x48,
	CAN_TX_FIFO		= 0x100,
	CAN_RX_FIFO		= 0x200,
};

#define CTRL_XFER		BIT(0)
#define CTRL_TXREQ		BIT(1)
#define CTRL_AIME		BIT(2)
#define CTRL_RST		BIT(7)
#define CTRL_IOF		BIT(10)
#define CTRL_FDCRC		BIT(11)

#define INTR_BOIS		BIT(0)
#define INTR_PWIS		BIT(1)
#define INTR_PEIS		BIT(2)
#define INTR_RFIS		BIT(3)
#define INTR_REIS		BIT(5)
#define INTR_TEIS		BIT(6)
#define INTR_EIS		BIT(7)
#define INTR_BOIE		BIT(8)
#define INTR_PWIE		BIT(9)
#define INTR_PEIE		BIT(10)
#define INTR_RFIE		BIT(11)
#define INTR_REIE		BIT(13)
#define INTR_TEIE		BIT(14)
#define INTR_EIE		BIT(15)
#define INTR_TEIC		BIT(22)
#define INTR_EN_SHIFT		8
#define INTR_CLEAR_SHIFT	16

#define INTR_ERR_MASK		(INTR_EIS | INTR_RFIS | INTR_BOIS | \
				 INTR_PWIS | INTR_PEIS)
#define INTR_STATUS_MASK	(INTR_ERR_MASK | INTR_REIS | INTR_TEIS)
#define INTR_EN_MASK		(INTR_BOIE | INTR_PWIE | INTR_PEIE | \
				 INTR_RFIE | INTR_REIE | INTR_TEIE)

#define ARB_RATE_CTRL_ARJW	GENMASK(1, 0)
#define ARB_RATE_CTRL_APRS	GENMASK(4, 2)
#define ARB_RATE_CTRL_APH1S	GENMASK(7, 5)
#define ARB_RATE_CTRL_APH2S	GENMASK(10, 8)
#define ARB_RATE_CTRL_APD	GENMASK(28, 16)

#define ACC_IDX_MASK_AID_MASK	GENMASK(28, 0)
#define ERR_CNT_REC		GENMASK(8, 0)
#define ERR_CNT_TEC		GENMASK(24, 16)
#define FIFO_CNT_RFN		GENMASK(6, 0)
#define FRM_INFO_RXFC		GENMASK(5, 0)

#define CAN_ID1_MASK		GENMASK(31, 21)
#define CAN_ID1_RTR_MASK	BIT(20)
#define CAN_ID2_SRR_MASK	BIT(20)
#define CAN_IDE_MASK		BIT(19)
#define CAN_ID2_MASK		GENMASK(18, 1)
#define CAN_ID2_RTR_MASK	BIT(0)
#define CAN_ID1_FDF_MASK	BIT(18)
#define CAN_ID1_DLC_MASK	GENMASK(17, 14)
#define CANFD_ID1_BRS_MASK	BIT(16)
#define CANFD_ID1_ESI_MASK	BIT(15)
#define CANFD_ID1_DLC_MASK	GENMASK(14, 11)

#define CAN_ID2_FDF_MASK	BIT(31)
#define CAN_ID2_DLC_MASK	GENMASK(29, 26)
#define CANFD_ID2_BRS_MASK	BIT(29)
#define CANFD_ID2_ESI_MASK	BIT(28)
#define CANFD_ID2_DLC_MASK	GENMASK(27, 24)

#define CANFD_IDR_PAD_MASK	GENMASK(10, 0)
#define CAN_IDR_PAD_MASK	GENMASK(13, 0)

static inline u32 phytium_can_read(const struct phytium_can_dev *cdev,
				   enum phytium_can_reg reg)
{
	return readl(cdev->base + reg);
}

static inline void phytium_can_write(const struct phytium_can_dev *cdev,
				     enum phytium_can_reg reg, u32 val)
{
	writel(val, cdev->base + reg);
}

static void phytium_can_set_reg_bits(const struct phytium_can_dev *cdev,
				     enum phytium_can_reg reg, u32 bs)
{
	phytium_can_write(cdev, reg, phytium_can_read(cdev, reg) | bs);
}

static int phytium_can_get_berr_counter(const struct net_device *dev,
					struct can_berr_counter *bec)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	u32 errcnt = phytium_can_read(cdev, CAN_ERROR_CNT);

	bec->rxerr = FIELD_GET(ERR_CNT_REC, errcnt);
	bec->txerr = FIELD_GET(ERR_CNT_TEC, errcnt);
	return 0;
}

static int phytium_can_read_fifo(struct net_device *dev)
{
	struct net_device_stats *stats = &dev->stats;
	struct phytium_can_dev *cdev = netdev_priv(dev);
	u32 id, dlc = 0, can_id, i;
	struct canfd_frame *cf;
	struct sk_buff *skb;
	bool is_rtr, is_fd;
	u8 flags = 0, len;

	id = swab32(phytium_can_read(cdev, CAN_RX_FIFO));
	if (id & CAN_IDE_MASK) {
		dlc = swab32(phytium_can_read(cdev, CAN_RX_FIFO));
		is_fd = !!(dlc & CAN_ID2_FDF_MASK);
		is_rtr = !is_fd && (id & CAN_ID2_RTR_MASK);
		len = is_fd ? can_fd_dlc2len(FIELD_GET(CANFD_ID2_DLC_MASK, dlc)) :
			      can_cc_dlc2len(FIELD_GET(CAN_ID2_DLC_MASK, dlc));
		can_id = (FIELD_GET(CAN_ID1_MASK, id) <<
			  (CAN_EFF_ID_BITS - CAN_SFF_ID_BITS)) |
			 FIELD_GET(CAN_ID2_MASK, id) | CAN_EFF_FLAG;
		flags = ((dlc & CANFD_ID2_BRS_MASK) ? CANFD_BRS : 0) |
			((dlc & CANFD_ID2_ESI_MASK) ? CANFD_ESI : 0);
	} else {
		is_fd = !!(id & CAN_ID1_FDF_MASK);
		is_rtr = !is_fd && (id & CAN_ID1_RTR_MASK);
		len = is_fd ? can_fd_dlc2len(FIELD_GET(CANFD_ID1_DLC_MASK, id)) :
			      can_cc_dlc2len(FIELD_GET(CAN_ID1_DLC_MASK, id));
		can_id = FIELD_GET(CAN_ID1_MASK, id);
		flags = ((id & CANFD_ID1_BRS_MASK) ? CANFD_BRS : 0) |
			((id & CANFD_ID1_ESI_MASK) ? CANFD_ESI : 0);
	}

	skb = is_fd ? alloc_canfd_skb(dev, &cf) :
		      alloc_can_skb(dev, (struct can_frame **)&cf);
	if (unlikely(!skb)) {
		if (!is_rtr) {
			for (i = 0; i < len; i += 4)
				phytium_can_read(cdev, CAN_RX_FIFO);
		}
		stats->rx_dropped++;
		return 1;
	}

	cf->len = len;
	cf->can_id = can_id | (is_rtr ? CAN_RTR_FLAG : 0);
	if (is_fd)
		cf->flags |= flags;

	if (!is_rtr) {
		for (i = 0; i < cf->len; i += 4) {
			__le32 word = cpu_to_le32(phytium_can_read(cdev,
								   CAN_RX_FIFO));

			memcpy(cf->data + i, &word, min_t(u8, 4, cf->len - i));
		}
		stats->rx_bytes += cf->len;
	}

	stats->rx_packets++;
	netif_receive_skb(skb);
	return 1;
}

static int phytium_can_do_rx_poll(struct net_device *dev, int quota)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	int pkts = 0;

	while (quota > 0) {
		if (!(phytium_can_read(cdev, CAN_FRM_INFO) & FRM_INFO_RXFC) &&
		    !(phytium_can_read(cdev, CAN_FIFO_CNT) & FIFO_CNT_RFN))
			break;
		pkts += phytium_can_read_fifo(dev);
		quota--;
	}

	return pkts;
}

static bool phytium_can_update_state(struct net_device *ndev,
				     struct can_frame *cf,
				     struct sk_buff **out_skb)
{
	struct phytium_can_dev *cdev = netdev_priv(ndev);
	enum can_state tx_state, rx_state;
	u32 txerr, rxerr, errcnt, en = 0;
	struct sk_buff *skb = NULL;

	if (cdev->can.state >= CAN_STATE_BUS_OFF)
		return false;

	errcnt = phytium_can_read(cdev, CAN_ERROR_CNT);
	rxerr = FIELD_GET(ERR_CNT_REC, errcnt);
	txerr = FIELD_GET(ERR_CNT_TEC, errcnt);

	tx_state = txerr >= CAN_ERROR_PASSIVE_THRESHOLD ? CAN_STATE_ERROR_PASSIVE :
		   txerr >= CAN_ERROR_WARNING_THRESHOLD ? CAN_STATE_ERROR_WARNING :
							  CAN_STATE_ERROR_ACTIVE;
	rx_state = rxerr >= CAN_ERROR_PASSIVE_THRESHOLD ? CAN_STATE_ERROR_PASSIVE :
		   rxerr >= CAN_ERROR_WARNING_THRESHOLD ? CAN_STATE_ERROR_WARNING :
							  CAN_STATE_ERROR_ACTIVE;

	if (max(txerr, rxerr) < CAN_ERROR_WARNING_THRESHOLD)
		en |= INTR_PWIE;
	if (max(txerr, rxerr) < CAN_ERROR_PASSIVE_THRESHOLD)
		en |= INTR_PEIE;
	errcnt = phytium_can_read(cdev, CAN_INTR);
	if ((errcnt & (INTR_PWIE | INTR_PEIE)) != en)
		phytium_can_write(cdev, CAN_INTR,
				  (errcnt & ~(INTR_PWIE | INTR_PEIE)) | en |
				  ((en & ~errcnt) <<
				   (INTR_CLEAR_SHIFT - INTR_EN_SHIFT)));

	if (max(tx_state, rx_state) == cdev->can.state)
		return false;

	if (!cf && out_skb)
		skb = alloc_can_err_skb(ndev, &cf);

	can_change_state(ndev, cf, tx_state, rx_state);
	if (cf) {
		cf->can_id |= CAN_ERR_CNT;
		cf->data[6] = min_t(u32, txerr, U8_MAX);
		cf->data[7] = min_t(u32, rxerr, U8_MAX);
	}
	if (skb) {
		ndev->stats.rx_packets++;
		*out_skb = skb;
	}

	return true;
}

static int phytium_can_poll(struct napi_struct *napi, int quota)
{
	struct net_device *dev = napi->dev;
	struct phytium_can_dev *cdev = netdev_priv(dev);
	struct sk_buff *err_skb = NULL;
	int work_done;

	work_done = phytium_can_do_rx_poll(dev, quota);

	if (unlikely(READ_ONCE(cdev->can.state) > CAN_STATE_ERROR_ACTIVE &&
		     READ_ONCE(cdev->can.state) < CAN_STATE_BUS_OFF)) {
		scoped_guard(spinlock_irqsave, &cdev->lock)
			phytium_can_update_state(dev, NULL, &err_skb);
		if (err_skb)
			netif_receive_skb(err_skb);
	}

	if (work_done < quota && napi_complete_done(napi, work_done)) {
		guard(spinlock_irqsave)(&cdev->lock);
		if (cdev->can.state < CAN_STATE_BUS_OFF)
			phytium_can_set_reg_bits(cdev, CAN_INTR,
						 INTR_REIE | INTR_RFIE);
	}

	return work_done;
}

static void phytium_can_write_frame(struct phytium_can_dev *cdev,
				    const struct canfd_frame *cf,
				    bool is_canfd)
{
	u32 data_len = is_canfd ? can_fd_len2dlc(cf->len) : cf->len;
	u32 i, id, dlc = 0;

	if (cf->can_id & CAN_EFF_FLAG) {
		u32 eff_id = cf->can_id & CAN_EFF_MASK;

		id = FIELD_PREP(CAN_ID2_MASK, eff_id) |
		     FIELD_PREP(CAN_ID1_MASK,
				eff_id >> (CAN_EFF_ID_BITS - CAN_SFF_ID_BITS)) |
		     CAN_IDE_MASK | CAN_ID2_SRR_MASK;
		if (!is_canfd && (cf->can_id & CAN_RTR_FLAG))
			id |= CAN_ID2_RTR_MASK;

		if (is_canfd) {
			dlc = FIELD_PREP(CANFD_ID2_DLC_MASK, data_len) |
			      CAN_ID2_FDF_MASK;
			if (cf->flags & CANFD_BRS)
				dlc |= CANFD_ID2_BRS_MASK;
			if (cf->flags & CANFD_ESI)
				dlc |= CANFD_ID2_ESI_MASK;
		} else {
			dlc = FIELD_PREP(CAN_ID2_DLC_MASK, data_len);
		}
		phytium_can_write(cdev, CAN_TX_FIFO, swab32(id));
		phytium_can_write(cdev, CAN_TX_FIFO, swab32(dlc));
	} else {
		id = FIELD_PREP(CAN_ID1_MASK, cf->can_id & CAN_SFF_MASK);
		if (!is_canfd && (cf->can_id & CAN_RTR_FLAG))
			id |= CAN_ID1_RTR_MASK;

		if (is_canfd) {
			id |= FIELD_PREP(CANFD_ID1_DLC_MASK, data_len) |
			      CANFD_IDR_PAD_MASK | CAN_ID1_FDF_MASK;
			if (cf->flags & CANFD_BRS)
				id |= CANFD_ID1_BRS_MASK;
			if (cf->flags & CANFD_ESI)
				id |= CANFD_ID1_ESI_MASK;
		} else {
			id |= FIELD_PREP(CAN_ID1_DLC_MASK, data_len) |
			      CAN_IDR_PAD_MASK;
		}
		phytium_can_write(cdev, CAN_TX_FIFO, swab32(id));
	}

	if (is_canfd || !(cf->can_id & CAN_RTR_FLAG)) {
		u32 tx_len = is_canfd ? can_fd_dlc2len(data_len) : cf->len;

		for (i = 0; i < tx_len; i += 4)
			phytium_can_write(cdev, CAN_TX_FIFO,
					  get_unaligned_le32(cf->data + i));
	}

	cdev->is_tx_done = false;
}

static netdev_tx_t phytium_can_start_xmit(struct sk_buff *skb,
					  struct net_device *dev)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	bool is_canfd;
	struct canfd_frame cf = {};

	if (can_dev_dropped_skb(dev, skb))
		return NETDEV_TX_OK;

	is_canfd = can_is_canfd_skb(skb);
	guard(spinlock_irqsave)(&cdev->lock);
	if (unlikely(cdev->can.state >= CAN_STATE_BUS_OFF)) {
		dev_kfree_skb_any(skb);
		dev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}
	if (unlikely(!cdev->is_tx_done)) {
		netif_stop_queue(dev);
		return NETDEV_TX_BUSY;
	}

	netif_stop_queue(dev);
	memcpy(&cf, skb->data, min_t(size_t, skb->len, sizeof(cf)));
	if (can_put_echo_skb(skb, dev, 0, 0)) {
		dev->stats.tx_dropped++;
		netif_wake_queue(dev);
		return NETDEV_TX_OK;
	}

	phytium_can_write_frame(cdev, &cf, is_canfd);
	return NETDEV_TX_OK;
}

static void phytium_can_tx_interrupt(struct net_device *ndev,
				     struct sk_buff_head *err_skbs)
{
	struct phytium_can_dev *cdev = netdev_priv(ndev);
	struct sk_buff *err_skb = NULL;

	if (cdev->is_tx_done)
		return;

	ndev->stats.tx_bytes += can_get_echo_skb(ndev, 0, NULL);
	ndev->stats.tx_packets++;
	cdev->is_tx_done = true;

	if (unlikely(cdev->can.state > CAN_STATE_ERROR_ACTIVE &&
		     cdev->can.state < CAN_STATE_BUS_OFF)) {
		phytium_can_update_state(ndev, NULL, &err_skb);
		if (err_skb)
			__skb_queue_tail(err_skbs, err_skb);
	}
	netif_wake_queue(ndev);
}

static void phytium_can_err_interrupt(struct net_device *ndev, u32 isr,
				      struct sk_buff_head *err_skbs)
{
	struct phytium_can_dev *cdev = netdev_priv(ndev);
	struct can_frame *cf = NULL;
	bool reported = false;
	struct sk_buff *skb;

	skb = alloc_can_err_skb(ndev, &cf);
	if (isr & INTR_BOIS) {
		phytium_can_write(cdev, CAN_INTR,
				  INTR_STATUS_MASK << INTR_CLEAR_SHIFT);
		if (cdev->can.state != CAN_STATE_BUS_OFF) {
			can_change_state(ndev, cf, CAN_STATE_BUS_OFF,
					 CAN_STATE_BUS_OFF);
			phytium_can_write(cdev, CAN_CTRL, CTRL_RST);
			can_bus_off(ndev);
			reported = true;
		}
	} else {
		reported = phytium_can_update_state(ndev, cf, NULL);
	}

	if (isr & INTR_EIS) {
		cdev->can.can_stats.bus_error++;
		if (skb) {
			cf->can_id |= CAN_ERR_BUSERROR;
			reported = true;
		}
	}

	if (isr & INTR_RFIS) {
		ndev->stats.rx_over_errors++;
		ndev->stats.rx_errors++;
		if (skb) {
			cf->can_id |= CAN_ERR_CRTL;
			cf->data[1] |= CAN_ERR_CRTL_RX_OVERFLOW;
			reported = true;
		}
	}

	if (!skb)
		return;
	if (!reported) {
		kfree_skb(skb);
		return;
	}

	ndev->stats.rx_packets++;
	__skb_queue_tail(err_skbs, skb);
}

static irqreturn_t phytium_can_isr(int irq, void *dev_id)
{
	struct net_device *dev = dev_id;
	struct phytium_can_dev *cdev = netdev_priv(dev);
	struct sk_buff_head err_skbs;
	struct sk_buff *skb;
	u32 intr, isr, en;

	__skb_queue_head_init(&err_skbs);
	scoped_guard(spinlock, &cdev->lock) {
		intr = phytium_can_read(cdev, CAN_INTR);
		isr = intr & INTR_STATUS_MASK;
		if (!isr)
			return IRQ_NONE;
		en = intr & (INTR_EN_MASK | INTR_EIE);

		if (isr & INTR_TEIS) {
			phytium_can_write(cdev, CAN_INTR, en | INTR_TEIC);
			if (!(isr & INTR_BOIS) &&
			    cdev->can.state != CAN_STATE_BUS_OFF) {
				phytium_can_tx_interrupt(dev, &err_skbs);
				en = phytium_can_read(cdev, CAN_INTR) &
				     (INTR_EN_MASK | INTR_EIE);
			}
		}

		if (isr & (INTR_RFIS | INTR_REIS)) {
			en &= ~(INTR_REIE | INTR_RFIE);
			phytium_can_write(cdev, CAN_INTR,
					  en | ((isr & (INTR_RFIS | INTR_REIS)) <<
						INTR_CLEAR_SHIFT));
			napi_schedule(&cdev->napi);
		}

		if (isr & INTR_ERR_MASK) {
			u32 clr = (isr & (INTR_ERR_MASK & ~INTR_RFIS)) <<
				  INTR_CLEAR_SHIFT;

			phytium_can_err_interrupt(dev, isr, &err_skbs);
			if (!(isr & INTR_BOIS) && clr)
				phytium_can_set_reg_bits(cdev, CAN_INTR, clr);
		}
	}

	while ((skb = __skb_dequeue(&err_skbs)))
		netif_rx(skb);

	return IRQ_HANDLED;
}

static u32 phytium_can_encode_bittiming(const struct can_bittiming *bt)
{
	u32 tseg1 = bt->prop_seg + bt->phase_seg1;
	u32 prop_seg = clamp_t(u32, bt->prop_seg,
			       max_t(u32, 1, tseg1 > 8 ? tseg1 - 8 : 1),
			       min_t(u32, 8, tseg1 - 1));
	u32 phase_seg1 = tseg1 - prop_seg;

	return FIELD_PREP(ARB_RATE_CTRL_APD, bt->brp - 1) |
	       FIELD_PREP(ARB_RATE_CTRL_APRS, prop_seg - 1) |
	       FIELD_PREP(ARB_RATE_CTRL_APH1S, phase_seg1 - 1) |
	       FIELD_PREP(ARB_RATE_CTRL_APH2S, bt->phase_seg2 - 1) |
	       FIELD_PREP(ARB_RATE_CTRL_ARJW, bt->sjw - 1);
}

static void phytium_can_set_bittiming(struct net_device *dev)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	u32 btr, dbtr;

	btr = phytium_can_encode_bittiming(&cdev->can.bittiming);
	phytium_can_write(cdev, CAN_ARB_RATE_CTRL, btr);

	dbtr = (cdev->can.ctrlmode & CAN_CTRLMODE_FD) ?
	       phytium_can_encode_bittiming(&cdev->can.fd.data_bittiming) : btr;
	phytium_can_write(cdev, CAN_DAT_RATE_CTRL, dbtr);
}

static void phytium_can_start(struct net_device *dev)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	u32 ctrl;

	ctrl = phytium_can_read(cdev, CAN_CTRL) & ~CTRL_XFER;
	phytium_can_write(cdev, CAN_CTRL, ctrl);
	phytium_can_write(cdev, CAN_CTRL, ctrl | CTRL_RST);

	phytium_can_set_bittiming(dev);

	phytium_can_write(cdev, CAN_ACC_ID0_MASK, ACC_IDX_MASK_AID_MASK);
	phytium_can_write(cdev, CAN_ACC_ID1_MASK, ACC_IDX_MASK_AID_MASK);
	phytium_can_write(cdev, CAN_ACC_ID2_MASK, ACC_IDX_MASK_AID_MASK);
	phytium_can_write(cdev, CAN_ACC_ID3_MASK, ACC_IDX_MASK_AID_MASK);

	ctrl = CTRL_AIME;
	if (cdev->can.ctrlmode & CAN_CTRLMODE_FD)
		ctrl |= CTRL_IOF | CTRL_FDCRC;
	phytium_can_write(cdev, CAN_CTRL, ctrl);

	cdev->can.state = CAN_STATE_ERROR_ACTIVE;
	phytium_can_write(cdev, CAN_INTR,
			  (INTR_STATUS_MASK << INTR_CLEAR_SHIFT) |
			  INTR_EN_MASK |
			  ((cdev->can.ctrlmode & CAN_CTRLMODE_BERR_REPORTING) ?
			   INTR_EIE : 0));

	ctrl |= CTRL_XFER |
		((cdev->can.ctrlmode & CAN_CTRLMODE_LISTENONLY) ? 0 : CTRL_TXREQ);
	phytium_can_write(cdev, CAN_CTRL, ctrl);
}

static void phytium_can_stop(struct net_device *dev, enum can_state state)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	u32 ctrl;

	guard(spinlock_irqsave)(&cdev->lock);
	netif_stop_queue(dev);
	cdev->can.state = state;
	phytium_can_write(cdev, CAN_INTR, 0);
	ctrl = phytium_can_read(cdev, CAN_CTRL) & ~(CTRL_XFER | CTRL_TXREQ);
	phytium_can_write(cdev, CAN_CTRL, ctrl);
}

static int phytium_can_set_mode(struct net_device *dev, enum can_mode mode)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);

	if (mode != CAN_MODE_START)
		return -EOPNOTSUPP;

	guard(spinlock_irqsave)(&cdev->lock);
	if (cdev->can.state != CAN_STATE_BUS_OFF)
		return -EBUSY;
	if (!cdev->is_tx_done) {
		dev->stats.tx_errors++;
		cdev->is_tx_done = true;
	}
	phytium_can_start(dev);
	netif_wake_queue(dev);
	return 0;
}

static int phytium_can_open(struct net_device *dev)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);
	int ret;

	ret = open_candev(dev);
	if (ret)
		return ret;

	scoped_guard(spinlock_irqsave, &cdev->lock) {
		phytium_can_write(cdev, CAN_INTR, 0);
		phytium_can_write(cdev, CAN_CTRL, CTRL_RST);
		cdev->is_tx_done = true;
	}

	napi_enable(&cdev->napi);
	ret = request_irq(dev->irq, phytium_can_isr, 0, dev->name, dev);
	if (ret < 0) {
		napi_disable(&cdev->napi);
		close_candev(dev);
		return ret;
	}

	scoped_guard(spinlock_irqsave, &cdev->lock)
		phytium_can_start(dev);

	netif_start_queue(dev);
	return 0;
}

static int phytium_can_close(struct net_device *dev)
{
	struct phytium_can_dev *cdev = netdev_priv(dev);

	netif_stop_queue(dev);
	phytium_can_stop(dev, CAN_STATE_STOPPED);
	free_irq(dev->irq, dev);
	napi_disable(&cdev->napi);
	phytium_can_write(cdev, CAN_CTRL, CTRL_RST);
	close_candev(dev);
	cdev->is_tx_done = true;
	return 0;
}

static const struct net_device_ops phytium_can_netdev_ops = {
	.ndo_open	= phytium_can_open,
	.ndo_stop	= phytium_can_close,
	.ndo_start_xmit	= phytium_can_start_xmit,
};

static const struct ethtool_ops phytium_can_ethtool_ops = {
	.get_ts_info	= ethtool_op_get_ts_info,
};

static const struct can_bittiming_const phytium_bittiming_const = {
	.name		= "phytium_can",
	.tseg1_min	= 2,
	.tseg1_max	= 16,
	.tseg2_min	= 1,
	.tseg2_max	= 8,
	.sjw_max	= 4,
	/* PE2204 silicon requires even BRP values for stable bit sampling */
	.brp_min	= 2,
	.brp_max	= 8192,
	.brp_inc	= 2,
};

static int phytium_can_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phytium_can_dev *cdev;
	struct net_device *ndev;
	void __iomem *base;
	int irq, ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ndev = alloc_candev(sizeof(*cdev), 1);
	if (!ndev)
		return -ENOMEM;

	cdev = netdev_priv(ndev);
	cdev->base = base;
	cdev->is_tx_done = true;
	spin_lock_init(&cdev->lock);
	SET_NETDEV_DEV(ndev, dev);

	cdev->clk = devm_clk_get_enabled(dev, "can_clk");
	if (IS_ERR(cdev->clk)) {
		ret = dev_err_probe(dev, PTR_ERR(cdev->clk),
				    "failed to get can_clk\n");
		goto err_free;
	}

	cdev->can.clock.freq = clk_get_rate(cdev->clk);
	if (!cdev->can.clock.freq) {
		ret = dev_err_probe(dev, -EINVAL, "invalid can_clk rate\n");
		goto err_free;
	}
	cdev->can.bittiming_const = &phytium_bittiming_const;
	cdev->can.fd.data_bittiming_const = &phytium_bittiming_const;
	cdev->can.do_set_mode = phytium_can_set_mode;
	cdev->can.do_get_berr_counter = phytium_can_get_berr_counter;
	cdev->can.ctrlmode_supported = CAN_CTRLMODE_LISTENONLY |
				       CAN_CTRLMODE_FD |
				       CAN_CTRLMODE_BERR_REPORTING;

	ndev->irq = irq;
	ndev->flags |= IFF_ECHO;
	ndev->netdev_ops = &phytium_can_netdev_ops;
	ndev->ethtool_ops = &phytium_can_ethtool_ops;
	netif_napi_add(ndev, &cdev->napi, phytium_can_poll);
	platform_set_drvdata(pdev, ndev);

	of_can_transceiver(ndev);

	ret = register_candev(ndev);
	if (ret) {
		netif_napi_del(&cdev->napi);
		goto err_free;
	}

	return 0;

err_free:
	free_candev(ndev);
	return ret;
}

static void phytium_can_remove(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct phytium_can_dev *cdev = netdev_priv(ndev);

	unregister_candev(ndev);
	netif_napi_del(&cdev->napi);
	free_candev(ndev);
}

static int phytium_can_suspend(struct device *dev)
{
	struct net_device *ndev = dev_get_drvdata(dev);
	struct phytium_can_dev *cdev = netdev_priv(ndev);

	if (netif_running(ndev)) {
		netif_stop_queue(ndev);
		netif_device_detach(ndev);
		phytium_can_stop(ndev, CAN_STATE_SLEEPING);
		synchronize_irq(ndev->irq);
		cancel_delayed_work_sync(&cdev->can.restart_work);
		napi_disable(&cdev->napi);
		phytium_can_write(cdev, CAN_CTRL, CTRL_RST);
		can_free_echo_skb(ndev, 0, NULL);
		cdev->is_tx_done = true;
	}

	clk_disable_unprepare(cdev->clk);
	return 0;
}

static int phytium_can_resume(struct device *dev)
{
	struct net_device *ndev = dev_get_drvdata(dev);
	struct phytium_can_dev *cdev = netdev_priv(ndev);
	int ret;

	ret = clk_prepare_enable(cdev->clk);
	if (ret)
		return ret;

	if (netif_running(ndev)) {
		napi_enable(&cdev->napi);
		scoped_guard(spinlock_irqsave, &cdev->lock)
			phytium_can_start(ndev);
		if (!netif_carrier_ok(ndev))
			netif_carrier_on(ndev);
		netif_device_attach(ndev);
		netif_start_queue(ndev);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(phytium_can_pm_ops,
				phytium_can_suspend, phytium_can_resume);

static const struct of_device_id phytium_can_of_ids[] = {
	{ .compatible = "phytium,pe2204-canfd" },
	{ }
};
MODULE_DEVICE_TABLE(of, phytium_can_of_ids);

static struct platform_driver phytium_can_driver = {
	.driver = {
		.name		= KBUILD_MODNAME,
		.of_match_table	= phytium_can_of_ids,
		.pm		= pm_sleep_ptr(&phytium_can_pm_ops),
	},
	.probe	= phytium_can_probe,
	.remove	= phytium_can_remove,
};
module_platform_driver(phytium_can_driver);

MODULE_AUTHOR("Cheng Quan <chengquan@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium PE2204 CAN/CAN-FD controller driver");
MODULE_LICENSE("GPL");
