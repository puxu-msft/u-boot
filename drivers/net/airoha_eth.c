// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Based on Linux airoha_eth.c majorly rewritten
 * and simplified for U-Boot usage for single TX/RX ring.
 *
 * Copyright (c) 2024 AIROHA Inc
 * EN751221 support based on econet_eth by Caleb James DeLisle.
 * Author: Lorenzo Bianconi <lorenzo@kernel.org>
 *         Christian Marangi <ansuelsmth@gmail.org>
 */

#include <command.h>
#include <console.h>
#include <dm.h>
#include <dm/device-internal.h>
#include <dm/devres.h>
#include <dm/lists.h>
#include <env.h>
#include <mapmem.h>
#include <malloc.h>
#include <miiphy.h>
#include <net.h>
#include <regmap.h>
#include <reset.h>
#include <syscon.h>
#include <time.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/ethtool.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mii.h>
#include <linux/time.h>
#if IS_ENABLED(CONFIG_ARCH_AIROHA)
#include <asm/arch/scu-regmap.h>
#endif

#include "airoha/pcs-airoha.h"

#define AIROHA_MAX_NUM_GDM_PORTS	4
#define AIROHA_MAX_NUM_QDMA		1
#define AIROHA_MAX_NUM_RSTS		4
#define AIROHA_MAX_NUM_XSI_RSTS		4

#define AIROHA_MAX_NUM_SWITCH_PORT	4
#define AIROHA_MAX_PBUS_TRY		10
#define AIROHA_PBUS_SLEEP		100
#define AIROHA_PBUS_C22_MASK		0x800000

#define AIROHA_MAX_PACKET_SIZE		2048
#define AIROHA_NUM_TX_RING		1
#define AIROHA_NUM_RX_RING		1
#define AIROHA_NUM_TX_IRQ		1
#define HW_DSCP_NUM			32
#define IRQ_QUEUE_LEN			1
#define TX_DSCP_NUM			16
#define RX_DSCP_NUM			PKTBUFSRX

#define AIROHA_GDM_PORT_STRING_LEN	sizeof("airoha-gdmX")

/* SCU */
#define SCU_SHARE_FEMEM_SEL		0x958

/* SWITCH */
#define SWITCH_MFC			0x10
#define SWITCH_PCR(_n)			(0x2004 + ((_n) * 0x100))
#define   SWITCH_PCR_MATRIX		GENMASK(23, 16)
#define SWITCH_SYS_CTRL			0x7000
#define   SWITCH_SW_SYS_RST		BIT(1)
#define   SWITCH_SW_REG_RST		BIT(0)
#define SWITCH_HWTRAP			0x7800
#define   SWITCH_BC_FFP			GENMASK(31, 24)
#define   SWITCH_UNM_FFP		GENMASK(23, 16)
#define   SWITCH_UNU_FFP		GENMASK(15, 8)
#define   SWITCH_CPU_EN			BIT(7)
#define   SWITCH_CPU_PORT		GENMASK(6, 4)
#define SWITCH_PMCR(_n)			0x3000 + ((_n) * 0x100)
#define   SWITCH_IPG_CFG		GENMASK(19, 18)
#define     SWITCH_IPG_CFG_NORMAL	FIELD_PREP(SWITCH_IPG_CFG, 0x0)
#define     SWITCH_IPG_CFG_SHORT	FIELD_PREP(SWITCH_IPG_CFG, 0x1)
#define     SWITCH_IPG_CFG_SHRINK	FIELD_PREP(SWITCH_IPG_CFG, 0x2)
#define   SWITCH_MAC_MODE		BIT(16)
#define   SWITCH_FORCE_MODE		BIT(15)
#define   SWITCH_MAC_TX_EN		BIT(14)
#define   SWITCH_MAC_RX_EN		BIT(13)
#define   SWITCH_BKOFF_EN		BIT(9)
#define   SWITCH_BKPR_EN		BIT(8)
#define   SWITCH_FORCE_RX_FC		BIT(5)
#define   SWITCH_FORCE_TX_FC		BIT(4)
#define   SWITCH_FORCE_SPD		GENMASK(3, 2)
#define     SWITCH_FORCE_SPD_10		FIELD_PREP(SWITCH_FORCE_SPD, 0x0)
#define     SWITCH_FORCE_SPD_100	FIELD_PREP(SWITCH_FORCE_SPD, 0x1)
#define     SWITCH_FORCE_SPD_1000	FIELD_PREP(SWITCH_FORCE_SPD, 0x2)
#define   SWITCH_FORCE_DPX		BIT(1)
#define   SWITCH_FORCE_LNK		BIT(0)
#define SWITCH_PMSR(_n)			(0x3008 + ((_n) * 0x100))
#define   SWITCH_PMSR_LINK		BIT(0)
#define SWITCH_SMACCR0			0x30e4
#define   SMACCR0_MAC2			GENMASK(31, 24)
#define   SMACCR0_MAC3			GENMASK(23, 16)
#define   SMACCR0_MAC4			GENMASK(15, 8)
#define   SMACCR0_MAC5			GENMASK(7, 0)
#define SWITCH_SMACCR1			0x30e8
#define   SMACCR1_MAC0			GENMASK(15, 8)
#define   SMACCR1_MAC1			GENMASK(7, 0)
#define SWITCH_PHY_POLL			0x7018
#define   SWITCH_PHY_AP_EN		GENMASK(30, 24)
#define   SWITCH_EEE_POLL_EN		GENMASK(22, 16)
#define   SWITCH_PHY_PRE_EN		BIT(15)
#define   SWITCH_PHY_END_ADDR		GENMASK(12, 8)
#define   SWITCH_PHY_ST_ADDR		GENMASK(4, 0)
#define SWITCH_GEPHY_CONN_CFG		0x7c14
#define   SWITCH_DPHY_CKIN_SEL		BIT(31)
#define   SWITCH_PHY_CORE_REG_CLK_SEL	BIT(30)
#define   SWITCH_ETHER_AFE_PWD		GENMASK(28, 24)
#define SWITCH_PBUS_PHY_IAC		0x7c20
#define   SWITCH_PBUS_PHY_START		BIT(31)
#define   SWITCH_PBUS_PHY_CMD		BIT(30)
#define   SWITCH_PBUS_PHY_CMD_READ	FIELD_PREP(SWITCH_PBUS_PHY_CMD, 0x0)
#define   SWITCH_PBUS_PHY_CMD_WRITE	FIELD_PREP(SWITCH_PBUS_PHY_CMD, 0x1)
#define   SWITCH_PBUS_PHY_PORTADDR	GENMASK(28, 24)
#define   SWITCH_PBUS_PHY_REGADDR	GENMASK(23, 0)
#define SWITCH_PBUS_PHY_IAWD		0x7c24
#define SWITCH_PBUS_PHY_IARD		0x7c28

/* FE */
#define PSE_BASE			0x0100
#define CSR_IFC_BASE			0x0200
#define CDM1_BASE			0x0400
#define GDM1_BASE			0x0500
#define PPE1_BASE			0x0c00

#define CDM2_BASE			0x1400
#define GDM2_BASE			0x1500

#define GDM3_BASE			0x1100
#define GDM4_BASE			0x2500

#define GDM_BASE(_n)			\
	((_n) == 4 ? GDM4_BASE :	\
	 (_n) == 3 ? GDM3_BASE :	\
	 (_n) == 2 ? GDM2_BASE : GDM1_BASE)

#define REG_GDM_FWD_CFG(_n)		GDM_BASE(_n)
#define REG_GDM_MAC_LSB(_n)		(GDM_BASE(_n) + 0x08)
#define REG_GDM_MAC_MSB(_n)		(GDM_BASE(_n) + 0x0c)
#define REG_GDM_RX_LEN_THR(_n)		(GDM_BASE(_n) + 0x14)
#define GDM_PAD_EN			BIT(28)
#define GDM_DROP_CRC_ERR		BIT(23)
#define GDM_IP4_CKSUM			BIT(22)
#define GDM_TCP_CKSUM			BIT(21)
#define GDM_UDP_CKSUM			BIT(20)
#define GDM_UCFQ_MASK			GENMASK(15, 12)
#define GDM_BCFQ_MASK			GENMASK(11, 8)
#define GDM_MCFQ_MASK			GENMASK(7, 4)
#define GDM_OCFQ_MASK			GENMASK(3, 0)

/* EN7512/EN7521 GDM forwarding configuration */
#define EN751221_GDM_DROP_OVERSIZE	BIT(25)	/* matches en7528 gdm_regs.h */
#define EN751221_GDM_MYMAC_FPORT	GENMASK(15, 12)
#define EN751221_GDM_BCAST_FPORT	GENMASK(11, 8)
#define EN751221_GDM_MCAST_FPORT	GENMASK(7, 4)
#define EN751221_GDM_DEFAULT_FPORT	GENMASK(3, 0)
#define EN751221_GDM_OVERSIZE_LEN	GENMASK(31, 16)
#define EN751221_GDM_RUNT_LEN		GENMASK(15, 0)

/* EN7512/EN7521 QDMA register layout */
#define EN751221_REG_TX_RING_BASE	0x0008
#define EN751221_REG_RX_RING_BASE	0x000c
#define EN751221_REG_TX_CPU_IDX		0x0010
#define EN751221_REG_TX_DMA_IDX		0x0014
#define EN751221_REG_RX_CPU_IDX		0x0018
#define EN751221_REG_RX_DMA_IDX		0x001c
#define EN751221_REG_FWD_DSCP_BASE	0x0020
#define EN751221_REG_FWD_BUF_BASE	0x0024
#define EN751221_REG_FWD_DSCP_CFG	0x0028
#define EN751221_REG_LMGR_INIT_CFG	0x0030
#define EN751221_REG_INT_STATUS		0x0050
#define EN751221_REG_INT_ENABLE		0x0054
#define EN751221_REG_RX_DELAY_INT	0x005c
#define EN751221_REG_IRQ_BASE		0x0060
#define EN751221_REG_IRQ_CFG		0x0064
#define EN751221_REG_IRQ_CLEAR_LEN	0x0068
#define EN751221_REG_IRQ_STATUS		0x006c
#define EN751221_REG_RX_RING_SIZE	0x0100
#define EN751221_REG_RX_RING_THR		0x0104

#define EN751221_RING_IDX_MASK		GENMASK(11, 0)
#define EN751221_IRQ_DEPTH_MASK		GENMASK(11, 0)
#define EN751221_IRQ_THRESHOLD_MASK	GENMASK(27, 16)
#define EN751221_IRQ_HEAD_IDX_MASK	GENMASK(11, 0)
#define EN751221_IRQ_ENTRY_LEN_MASK	GENMASK(27, 16)
#define EN751221_IRQ_CLEAR_LEN_MASK	GENMASK(7, 0)
#define EN751221_HWFWD_LOW_THR_MASK	GENMASK(12, 0)
#define EN751221_HWFWD_DESC_NUM_MASK	GENMASK(15, 0)
#define EN751221_HWFWD_OVERHEAD_MASK	GENMASK(23, 16)
#define EN751221_HWFWD_OVERHEAD_EN	BIT(24)		/* en7528: stock sets this */
#define EN751221_GLOBAL_CFG_MSG_WORD_SWAP BIT(28)

#define EN751221_TXMSG_CHANNEL_MASK	GENMASK(10, 3)
#define EN751221_TXMSG_QUEUE_MASK	GENMASK(2, 0)
#define EN751221_TXMSG_FPORT_MASK	GENMASK(21, 19)
#define EN751221_FPORT_GDM1		1
#define EN751221_HW_DSCP_NUM		256	/* en7528 stock LMGR pool (was 4) */
#define EN751221_IRQ_QUEUE_LEN		32
#define EN751221_IRQ_THRESHOLD		4
/*
 * SCU reset banks (base 0x1fb00000): kernel clk-en7523.c en751221_rst_ofs[] =
 * { bank0 = REG_RST_CTRL2 = 0x830, bank1 = REG_RST_CTRL1 = 0x834 }, and
 * en751221_rst_map[] places the frame-engine domains as (RST_NR_PER_BANK=32):
 *   FE_QDMA1 "qdma0" = 32+1 -> bank1 bit1     FE_QDMA2 "qdma1" = 32+2 -> bank1 bit2
 *   FE_RST   "fe"    = 32+21-> bank1 bit21     XPON_MAC = 32+31 -> bank1 bit31
 *   XPON_PHY "xpon-phy" = 0 -> bank0 bit0
 * The stock econet-eth eth node resets ALL FIVE as one array pulse.
 */
#define EN751221_RESET_CONTROL_B1	0xbfb00834	/* SCU reset bank1 (REG_RST_CTRL1) */
#define EN751221_RESET_CONTROL_B0	0xbfb00830	/* SCU reset bank0 (REG_RST_CTRL2) */
#define EN751221_RESET_CONTROL2		EN751221_RESET_CONTROL_B1  /* back-compat alias */
#define EN751221_FE_SRAM_SEL		0xbfb00958
#define EN751221_RST_QDMA0		BIT(1)		/* bank1: FE_QDMA1 "qdma0" */
#define EN751221_RST_QDMA1		BIT(2)		/* bank1: FE_QDMA2 "qdma1" (was missing) */
#define EN751221_RST_FE			BIT(21)		/* bank1: FE_RST */
#define EN751221_RST_GSW		BIT(23)		/* bank1: 内置交换芯片（含 GPHY），Linux DTS 的 EN7523_GSW_RST */
#define EN751221_RST_XPON_MAC		BIT(31)		/* bank1: XPON_MAC (was missing) */
#define EN751221_RST_XPON_PHY		BIT(0)		/* bank0: XPON_PHY (was missing) */

/* QDMA */
#define REG_QDMA_GLOBAL_CFG			0x0004
#define GLOBAL_CFG_RX_2B_OFFSET_MASK		BIT(31)
#define GLOBAL_CFG_DMA_PREFERENCE_MASK		GENMASK(30, 29)
#define GLOBAL_CFG_CPU_TXR_RR_MASK		BIT(28)
#define GLOBAL_CFG_DSCP_BYTE_SWAP_MASK		BIT(27)
#define GLOBAL_CFG_PAYLOAD_BYTE_SWAP_MASK	BIT(26)
#define GLOBAL_CFG_MULTICAST_MODIFY_FP_MASK	BIT(25)
#define GLOBAL_CFG_OAM_MODIFY_MASK		BIT(24)
#define GLOBAL_CFG_RESET_MASK			BIT(23)
#define GLOBAL_CFG_RESET_DONE_MASK		BIT(22)
#define GLOBAL_CFG_MULTICAST_EN_MASK		BIT(21)
#define GLOBAL_CFG_IRQ1_EN_MASK			BIT(20)
#define GLOBAL_CFG_IRQ0_EN_MASK			BIT(19)
#define GLOBAL_CFG_LOOPCNT_EN_MASK		BIT(18)
#define GLOBAL_CFG_RD_BYPASS_WR_MASK		BIT(17)
#define GLOBAL_CFG_QDMA_LOOPBACK_MASK		BIT(16)
#define GLOBAL_CFG_LPBK_RXQ_SEL_MASK		GENMASK(13, 8)
#define GLOBAL_CFG_CHECK_DONE_MASK		BIT(7)
#define GLOBAL_CFG_TX_WB_DONE_MASK		BIT(6)
#define GLOBAL_CFG_MAX_ISSUE_NUM_MASK		GENMASK(5, 4)
#define GLOBAL_CFG_RX_DMA_BUSY_MASK		BIT(3)
#define GLOBAL_CFG_RX_DMA_EN_MASK		BIT(2)
#define GLOBAL_CFG_TX_DMA_BUSY_MASK		BIT(1)
#define GLOBAL_CFG_TX_DMA_EN_MASK		BIT(0)

#define REG_FWD_DSCP_BASE			0x0010
#define REG_FWD_BUF_BASE			0x0014

#define REG_HW_FWD_DSCP_CFG			0x0018
#define HW_FWD_DSCP_PAYLOAD_SIZE_MASK		GENMASK(29, 28)
#define HW_FWD_DSCP_SCATTER_LEN_MASK		GENMASK(17, 16)
#define HW_FWD_DSCP_MIN_SCATTER_LEN_MASK	GENMASK(15, 0)

#define REG_INT_STATUS(_n)		\
	(((_n) == 4) ? 0x0730 :		\
	 ((_n) == 3) ? 0x0724 :		\
	 ((_n) == 2) ? 0x0720 :		\
	 ((_n) == 1) ? 0x0024 : 0x0020)

#define REG_TX_IRQ_BASE(_n)		((_n) ? 0x0048 : 0x0050)

#define REG_TX_IRQ_CFG(_n)		((_n) ? 0x004c : 0x0054)
#define TX_IRQ_THR_MASK			GENMASK(27, 16)
#define TX_IRQ_DEPTH_MASK		GENMASK(11, 0)

#define REG_IRQ_CLEAR_LEN(_n)		((_n) ? 0x0064 : 0x0058)
#define IRQ_CLEAR_LEN_MASK		GENMASK(7, 0)

#define REG_TX_RING_BASE(_n)	\
	(((_n) < 8) ? 0x0100 + ((_n) << 5) : 0x0b00 + (((_n) - 8) << 5))

#define REG_TX_CPU_IDX(_n)	\
	(((_n) < 8) ? 0x0108 + ((_n) << 5) : 0x0b08 + (((_n) - 8) << 5))

#define TX_RING_CPU_IDX_MASK		GENMASK(15, 0)

#define REG_TX_DMA_IDX(_n)	\
	(((_n) < 8) ? 0x010c + ((_n) << 5) : 0x0b0c + (((_n) - 8) << 5))

#define TX_RING_DMA_IDX_MASK		GENMASK(15, 0)

#define IRQ_RING_IDX_MASK		GENMASK(20, 16)
#define IRQ_DESC_IDX_MASK		GENMASK(15, 0)

#define REG_RX_RING_BASE(_n)	\
	(((_n) < 16) ? 0x0200 + ((_n) << 5) : 0x0e00 + (((_n) - 16) << 5))

#define REG_RX_RING_SIZE(_n)	\
	(((_n) < 16) ? 0x0204 + ((_n) << 5) : 0x0e04 + (((_n) - 16) << 5))

#define RX_RING_THR_MASK		GENMASK(31, 16)
#define RX_RING_SIZE_MASK		GENMASK(15, 0)

#define REG_RX_CPU_IDX(_n)	\
	(((_n) < 16) ? 0x0208 + ((_n) << 5) : 0x0e08 + (((_n) - 16) << 5))

#define RX_RING_CPU_IDX_MASK		GENMASK(15, 0)

#define REG_RX_DMA_IDX(_n)	\
	(((_n) < 16) ? 0x020c + ((_n) << 5) : 0x0e0c + (((_n) - 16) << 5))

#define REG_RX_DELAY_INT_IDX(_n)	\
	(((_n) < 16) ? 0x0210 + ((_n) << 5) : 0x0e10 + (((_n) - 16) << 5))

#define RX_DELAY_INT_MASK		GENMASK(15, 0)

#define RX_RING_DMA_IDX_MASK		GENMASK(15, 0)

#define REG_LMGR_INIT_CFG		0x1000
#define LMGR_INIT_START			BIT(31)
#define LMGR_SRAM_MODE_MASK		BIT(30)
#define HW_FWD_PKTSIZE_OVERHEAD_MASK	GENMASK(27, 20)
#define HW_FWD_DESC_NUM_MASK		GENMASK(16, 0)

/* CTRL */
#define QDMA_DESC_DONE_MASK		BIT(31)
#define QDMA_DESC_DROP_MASK		BIT(30) /* tx: drop - rx: overflow */
#define QDMA_DESC_MORE_MASK		BIT(29) /* more SG elements */
#define QDMA_DESC_DEI_MASK		BIT(25)
#define QDMA_DESC_NO_DROP_MASK		BIT(24)
#define QDMA_DESC_LEN_MASK		GENMASK(15, 0)
/* DATA */
#define QDMA_DESC_NEXT_ID_MASK		GENMASK(15, 0)
/* TX MSG0 */
#define QDMA_ETH_TXMSG_MIC_IDX_MASK	BIT(30)
#define QDMA_ETH_TXMSG_SP_TAG_MASK	GENMASK(29, 14)
#define QDMA_ETH_TXMSG_ICO_MASK		BIT(13)
#define QDMA_ETH_TXMSG_UCO_MASK		BIT(12)
#define QDMA_ETH_TXMSG_TCO_MASK		BIT(11)
#define QDMA_ETH_TXMSG_TSO_MASK		BIT(10)
#define QDMA_ETH_TXMSG_FAST_MASK	BIT(9)
#define QDMA_ETH_TXMSG_OAM_MASK		BIT(8)
#define QDMA_ETH_TXMSG_CHAN_MASK	GENMASK(7, 3)
#define QDMA_ETH_TXMSG_QUEUE_MASK	GENMASK(2, 0)
/* TX MSG1 */
#define QDMA_ETH_TXMSG_NO_DROP		BIT(31)
#define QDMA_ETH_TXMSG_METER_MASK	GENMASK(30, 24)	/* 0x7f no meters */
#define QDMA_ETH_TXMSG_FPORT_MASK	GENMASK(23, 20)
#define QDMA_ETH_TXMSG_NBOQ_MASK	GENMASK(19, 15)
#define QDMA_ETH_TXMSG_HWF_MASK		BIT(14)
#define QDMA_ETH_TXMSG_HOP_MASK		BIT(13)
#define QDMA_ETH_TXMSG_PTP_MASK		BIT(12)
#define QDMA_ETH_TXMSG_ACNT_G1_MASK	GENMASK(10, 6)	/* 0x1f do not count */
#define QDMA_ETH_TXMSG_ACNT_G0_MASK	GENMASK(5, 0)	/* 0x3f do not count */

/* RX MSG1 */
#define QDMA_ETH_RXMSG_DEI_MASK		BIT(31)
#define QDMA_ETH_RXMSG_IP6_MASK		BIT(30)
#define QDMA_ETH_RXMSG_IP4_MASK		BIT(29)
#define QDMA_ETH_RXMSG_IP4F_MASK	BIT(28)
#define QDMA_ETH_RXMSG_L4_VALID_MASK	BIT(27)
#define QDMA_ETH_RXMSG_L4F_MASK		BIT(26)
#define QDMA_ETH_RXMSG_SPORT_MASK	GENMASK(25, 21)
#define QDMA_ETH_RXMSG_CRSN_MASK	GENMASK(20, 16)
#define QDMA_ETH_RXMSG_PPE_ENTRY_MASK	GENMASK(15, 0)

enum {
	FE_PSE_PORT_CDM1,
	FE_PSE_PORT_GDM1,
	FE_PSE_PORT_GDM2,
	FE_PSE_PORT_GDM3,
	FE_PSE_PORT_PPE1,
	FE_PSE_PORT_CDM2,
	FE_PSE_PORT_CDM3,
	FE_PSE_PORT_CDM4,
	FE_PSE_PORT_PPE2,
	FE_PSE_PORT_GDM4,
	FE_PSE_PORT_CDM5,
	FE_PSE_PORT_DROP = 0xf,
};

struct airoha_qdma_desc {
	__le32 rsv;
	__le32 ctrl;
	__le32 addr;
	__le32 data;
	__le32 msg0;
	__le32 msg1;
	__le32 msg2;
	__le32 msg3;
};

struct airoha_qdma_fwd_desc {
	__le32 addr;
	__le32 ctrl0;
	__le32 ctrl1;
	__le32 ctrl2;
	__le32 msg0;
	__le32 msg1;
	__le32 rsv0;
	__le32 rsv1;
};

struct en751221_qdma_fwd_desc {
	u32 addr;
	u32 info;
	u32 msg0;
	u32 msg1;
};

struct airoha_queue {
	struct airoha_qdma_desc *desc;
	u16 head;

	int ndesc;
};

struct airoha_tx_irq_queue {
	struct airoha_qdma *qdma;

	int size;
	u32 *q;
};

struct airoha_qdma {
	struct airoha_eth *eth;
	void __iomem *regs;

	struct airoha_tx_irq_queue q_tx_irq[AIROHA_NUM_TX_IRQ];

	struct airoha_queue q_tx[AIROHA_NUM_TX_RING];
	struct airoha_queue q_rx[AIROHA_NUM_RX_RING];

	/* descriptor and packet buffers for qdma hw forward */
	struct {
		void *desc;
		void *q;
	} hfwd;
};

struct airoha_gdm_port {
	struct airoha_qdma *qdma;
	int id;

	struct udevice *pcs_dev;
	phy_interface_t mode;
	bool neg_mode;

	struct phy_device *phydev;
};

struct airoha_eth {
	void __iomem *fe_regs;
	void __iomem *switch_regs;
	struct udevice *switch_mdio_dev;
	/* EN751221：等链路超时的用户口，之后的 start 不再等它们，直到它们的链路起来 */
	u32 link_wait_timedout;
	/* EN751221：“必须有链路”模式（ethlinkrequired）上一次等到上限也没有任何用户口有链路；看到任一口链路起来之前，之后的 start 不再等、直接报 -ENOLINK */
	bool link_required_timedout;
	/* EN751221：U-Boot 经哪些交换芯片用户口收发（位 = 端口号），见 airoha_switch_user_ports() */
	u32 user_ports;

	struct reset_ctl_bulk rsts;
	struct reset_ctl_bulk xsi_rsts;

	struct airoha_eth_soc_data *soc;

	struct airoha_qdma qdma[AIROHA_MAX_NUM_QDMA];
	char gdm_port_str[AIROHA_MAX_NUM_GDM_PORTS + 1][AIROHA_GDM_PORT_STRING_LEN];
};

struct airoha_eth_soc_data {
	u32 version;
	bool econet;
	int num_xsi_rsts;
	const char * const *xsi_rsts_names;
	const char *switch_compatible;
};

static const char * const en7523_xsi_rsts_names[] = {
	"hsi0-mac",
	"hsi1-mac",
	"hsi-mac",
};

static const char * const en7581_xsi_rsts_names[] = {
	"hsi0-mac",
	"hsi1-mac",
	"hsi-mac",
	"xfp-mac",
};

static const char * const an7583_xsi_rsts_names[] = {
	"hsi0-mac",
	"hsi1-mac",
	"xfp-mac",
};

static u32 airoha_rr(void __iomem *base, u32 offset)
{
	return readl(base + offset);
}

static void airoha_wr(void __iomem *base, u32 offset, u32 val)
{
	writel(val, base + offset);
}

static u32 airoha_rmw(void __iomem *base, u32 offset, u32 mask, u32 val)
{
	val |= (airoha_rr(base, offset) & ~mask);
	airoha_wr(base, offset, val);

	return val;
}

#define airoha_fe_rr(eth, offset)				\
	airoha_rr((eth)->fe_regs, (offset))
#define airoha_fe_wr(eth, offset, val)				\
	airoha_wr((eth)->fe_regs, (offset), (val))
#define airoha_fe_rmw(eth, offset, mask, val)			\
	airoha_rmw((eth)->fe_regs, (offset), (mask), (val))
#define airoha_fe_set(eth, offset, val)				\
	airoha_rmw((eth)->fe_regs, (offset), 0, (val))
#define airoha_fe_clear(eth, offset, val)			\
	airoha_rmw((eth)->fe_regs, (offset), (val), 0)

#define airoha_qdma_rr(qdma, offset)				\
	airoha_rr((qdma)->regs, (offset))
#define airoha_qdma_wr(qdma, offset, val)			\
	airoha_wr((qdma)->regs, (offset), (val))
#define airoha_qdma_rmw(qdma, offset, mask, val)		\
	airoha_rmw((qdma)->regs, (offset), (mask), (val))
#define airoha_qdma_set(qdma, offset, val)			\
	airoha_rmw((qdma)->regs, (offset), 0, (val))
#define airoha_qdma_clear(qdma, offset, val)			\
	airoha_rmw((qdma)->regs, (offset), (val), 0)

#define airoha_switch_rr(eth, offset)				\
	airoha_rr((eth)->switch_regs, (offset))
#define airoha_switch_wr(eth, offset, val)			\
	airoha_wr((eth)->switch_regs, (offset), (val))
#define airoha_switch_rmw(eth, offset, mask, val)		\
	airoha_rmw((eth)->switch_regs, (offset), (mask), (val))

static inline dma_addr_t dma_map_unaligned(void *vaddr, size_t len,
					   enum dma_data_direction dir)
{
	uintptr_t start, end;

	start = ALIGN_DOWN((uintptr_t)vaddr, ARCH_DMA_MINALIGN);
	end = ALIGN((uintptr_t)(vaddr + len), ARCH_DMA_MINALIGN);

	return dma_map_single((void *)start, end - start, dir);
}

static inline void dma_unmap_unaligned(dma_addr_t addr, size_t len,
				       enum dma_data_direction dir)
{
	uintptr_t start, end;

	start = ALIGN_DOWN((uintptr_t)addr, ARCH_DMA_MINALIGN);
	end = ALIGN((uintptr_t)(addr + len), ARCH_DMA_MINALIGN);
	dma_unmap_single(start, end - start, dir);
}

static bool airoha_is_en751221(struct airoha_eth *eth)
{
	return eth->soc->econet;
}

static int airoha_get_fe_port(struct airoha_gdm_port *port)
{
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_eth *eth = qdma->eth;

	switch (eth->soc->version) {
	case 0x7512:
		return EN751221_FPORT_GDM1;
	case 0x7523:
		/* FIXME: GDM1 is the only supported port */
		return FE_PSE_PORT_GDM1;
	case 0x7581:
	default:
		return port->id == 4 ? FE_PSE_PORT_GDM4 : port->id;
	}
}

static void airoha_fe_maccr_init(struct airoha_gdm_port *port)
{
	if (airoha_is_en751221(port->qdma->eth)) {
		u32 fwd_cfg, len_thr;

		/*
		 * QDMA0 CPU is fport zero: received frames go to the CPU. The
		 * stock en7528 econet-eth driver sets exactly this (all fport
		 * classes = CPU) plus drop_oversize. (BIT25 DROP_OVERSIZE is the
		 * correct en7528 bit per gdm_regs.h — the earlier bits[31:30]
		 * "forward-enable" guess was wrong: those are VIP/L2LU bits.)
		 */
		fwd_cfg = EN751221_GDM_DROP_OVERSIZE |
			  FIELD_PREP(EN751221_GDM_MYMAC_FPORT, 0) |
			  FIELD_PREP(EN751221_GDM_BCAST_FPORT, 0) |
			  FIELD_PREP(EN751221_GDM_MCAST_FPORT, 0) |
			  FIELD_PREP(EN751221_GDM_DEFAULT_FPORT, 0);
		airoha_fe_wr(port->qdma->eth, REG_GDM_FWD_CFG(port->id),
			     fwd_cfg);

		len_thr = FIELD_PREP(EN751221_GDM_OVERSIZE_LEN,
				     PKTSIZE_ALIGN) |
			  FIELD_PREP(EN751221_GDM_RUNT_LEN, 60);
		airoha_fe_wr(port->qdma->eth, REG_GDM_RX_LEN_THR(port->id),
			     len_thr);
		return;
	}

	/*
	 * Disable any kind of CRC drop or offload.
	 * Enable padding of short TX packets to 60 bytes.
	 */
	airoha_fe_wr(port->qdma->eth, REG_GDM_FWD_CFG(port->id), GDM_PAD_EN);
}

static int airoha_fe_init(struct airoha_gdm_port *port)
{
	airoha_fe_maccr_init(port);

	return 0;
}

/*
 * 一致内存经不缓存别名写往 DRAM，QDMA 的寄存器写去往另一个总线目标；寄存器写让 QDMA 去读这些内存之前，先保证它们已经落地。Linux 的 MIPS writel 写寄存器前先做 iobarrier_rw()（sync），U-Boot 的 writel 不带屏障，wmb() 在本配置（无 CONFIG_CPU_HAS_WB）下也只是 nop，所以 MIPS 上显式 sync。
 */
static void en751221_dma_wmb(void)
{
#ifdef CONFIG_MIPS
	sync();
#else
	wmb();
#endif
}

/* 写 CPU 索引把描述符交给 QDMA */
static void en751221_qdma_kick(struct airoha_qdma *qdma, u32 reg, u32 index)
{
	en751221_dma_wmb();
	airoha_qdma_wr(qdma, reg, index);
}

static void en751221_qdma_reset_rx_desc(struct airoha_queue *q, int index)
{
	struct airoha_qdma_desc *desc = &q->desc[index];
	uchar *rx_packet = net_rx_packets[index];
	u32 next;

	dma_map_single(rx_packet, PKTSIZE_ALIGN, DMA_FROM_DEVICE);
	next = (index + 1) % q->ndesc;

	WRITE_ONCE(desc->rsv, 0);
	WRITE_ONCE(desc->ctrl,
		   FIELD_PREP(QDMA_DESC_LEN_MASK, PKTSIZE_ALIGN));
	WRITE_ONCE(desc->addr, virt_to_phys(rx_packet));
	WRITE_ONCE(desc->data, next);
	WRITE_ONCE(desc->msg0, 0);
	WRITE_ONCE(desc->msg1, 0);
	WRITE_ONCE(desc->msg2, 0);
	WRITE_ONCE(desc->msg3, 0);
}

static void en751221_qdma_init_rx_desc(struct airoha_qdma *qdma)
{
	struct airoha_queue *q = &qdma->q_rx[0];
	int i;

	for (i = 0; i < q->ndesc; i++)
		en751221_qdma_reset_rx_desc(q, i);

	/* On EN751221, equal CPU/HW indices mean that the RX ring is full. */
	q->head = 0;
	en751221_qdma_kick(qdma, EN751221_REG_RX_CPU_IDX, 0);
	airoha_qdma_wr(qdma, EN751221_REG_RX_DMA_IDX, 1);
}

static int en751221_qdma_init_rx(struct airoha_qdma *qdma)
{
	struct airoha_queue *q = &qdma->q_rx[0];
	unsigned long dma_addr;

	q->ndesc = RX_DSCP_NUM;
	q->desc = dma_alloc_coherent(q->ndesc * sizeof(*q->desc), &dma_addr);
	if (!q->desc)
		return -ENOMEM;

	memset(q->desc, 0, q->ndesc * sizeof(*q->desc));
	airoha_qdma_wr(qdma, EN751221_REG_RX_RING_BASE, dma_addr);
	airoha_qdma_wr(qdma, EN751221_REG_RX_RING_SIZE, q->ndesc);
	airoha_qdma_wr(qdma, EN751221_REG_RX_RING_THR, 0);

	/* 收包缓冲在 eth start 时才挂（en751221_qdma_init_rx_desc）：probe 时 net_rx_packets[] 还没由 net_init 赋值 */
	return 0;
}

static int en751221_qdma_init_tx(struct airoha_qdma *qdma)
{
	struct airoha_queue *q = &qdma->q_tx[0];
	unsigned long dma_addr;

	q->ndesc = TX_DSCP_NUM;
	q->head = 0;
	q->desc = dma_alloc_coherent(q->ndesc * sizeof(*q->desc), &dma_addr);
	if (!q->desc)
		return -ENOMEM;

	memset(q->desc, 0, q->ndesc * sizeof(*q->desc));
	airoha_qdma_wr(qdma, EN751221_REG_TX_RING_BASE, dma_addr);
	airoha_qdma_wr(qdma, EN751221_REG_TX_CPU_IDX, 0);
	airoha_qdma_wr(qdma, EN751221_REG_TX_DMA_IDX, 0);

	return 0;
}

static int en751221_qdma_init_tx_irq(struct airoha_qdma *qdma)
{
	struct airoha_tx_irq_queue *irq_q = &qdma->q_tx_irq[0];
	unsigned long dma_addr;
	u32 cfg;

	irq_q->size = EN751221_IRQ_QUEUE_LEN;
	irq_q->q = dma_alloc_coherent(irq_q->size * sizeof(u32), &dma_addr);
	if (!irq_q->q)
		return -ENOMEM;

	irq_q->qdma = qdma;
	memset(irq_q->q, 0xff, irq_q->size * sizeof(u32));

	airoha_qdma_wr(qdma, EN751221_REG_IRQ_BASE, dma_addr);
	cfg = FIELD_PREP(EN751221_IRQ_THRESHOLD_MASK,
			 EN751221_IRQ_THRESHOLD) |
	      FIELD_PREP(EN751221_IRQ_DEPTH_MASK, irq_q->size);
	airoha_qdma_wr(qdma, EN751221_REG_IRQ_CFG, cfg);

	return 0;
}

static void en751221_qdma_reset_tx(struct airoha_qdma *qdma)
{
	struct airoha_queue *q = &qdma->q_tx[0];

	memset(q->desc, 0, q->ndesc * sizeof(*q->desc));
	q->head = 0;
	airoha_qdma_wr(qdma, EN751221_REG_TX_CPU_IDX, 0);
	airoha_qdma_wr(qdma, EN751221_REG_TX_DMA_IDX, 0);
}

static int en751221_qdma_init_hfwd(struct airoha_qdma *qdma)
{
	unsigned long dma_addr;
	u32 status, val;
	int size;

	size = EN751221_HW_DSCP_NUM * sizeof(struct en751221_qdma_fwd_desc);
	qdma->hfwd.desc = dma_alloc_coherent(size, &dma_addr);
	if (!qdma->hfwd.desc)
		return -ENOMEM;
	memset(qdma->hfwd.desc, 0, size);
	airoha_qdma_wr(qdma, EN751221_REG_FWD_DSCP_BASE, dma_addr);

	size = AIROHA_MAX_PACKET_SIZE * EN751221_HW_DSCP_NUM;
	qdma->hfwd.q = dma_alloc_coherent(size, &dma_addr);
	if (!qdma->hfwd.q)
		return -ENOMEM;
	memset(qdma->hfwd.q, 0, size);
	airoha_qdma_wr(qdma, EN751221_REG_FWD_BUF_BASE, dma_addr);

	/* en7528 stock: low_thr = 32 (hwf_cfg = 0x20), not 1. */
	val = FIELD_PREP(HW_FWD_DSCP_PAYLOAD_SIZE_MASK, 0) |
	      FIELD_PREP(EN751221_HWFWD_LOW_THR_MASK, 32);
	airoha_qdma_wr(qdma, EN751221_REG_FWD_DSCP_CFG, val);

	/*
	 * en7528 stock LMGR init = 0x01140100 (OVERHEAD_EN + overhead 0x14 +
	 * 256 descriptors). The borrowed value omitted OVERHEAD_EN and used
	 * only 4 descriptors, starving the PSE store-and-forward pool so
	 * CPU-injected frames were dropped after QDMA writeback DONE.
	 */
	val = LMGR_INIT_START |
	      EN751221_HWFWD_OVERHEAD_EN |
	      FIELD_PREP(EN751221_HWFWD_OVERHEAD_MASK, 0x14) |
	      FIELD_PREP(EN751221_HWFWD_DESC_NUM_MASK,
			 EN751221_HW_DSCP_NUM);
	/* 上面经不缓存别名清零的转发描述符与缓冲先落地，再让 LMGR 开始初始化 */
	en751221_dma_wmb();
	airoha_qdma_wr(qdma, EN751221_REG_LMGR_INIT_CFG, val);

	return read_poll_timeout(airoha_qdma_rr, status,
				 !(status & LMGR_INIT_START), USEC_PER_MSEC,
				 30 * USEC_PER_MSEC, qdma,
				 EN751221_REG_LMGR_INIT_CFG);
}

static int en751221_qdma_init(struct airoha_qdma *qdma)
{
	u32 cfg;
	int ret;

	/* Stop the engine before replacing all descriptor rings. */
	airoha_qdma_wr(qdma, REG_QDMA_GLOBAL_CFG, 0);
	airoha_qdma_wr(qdma, EN751221_REG_INT_ENABLE, 0);
	airoha_qdma_wr(qdma, EN751221_REG_INT_STATUS, 0xffffffff);

	ret = en751221_qdma_init_rx(qdma);
	if (ret)
		return ret;

	ret = en751221_qdma_init_tx(qdma);
	if (ret)
		return ret;

	ret = en751221_qdma_init_tx_irq(qdma);
	if (ret)
		return ret;

	ret = en751221_qdma_init_hfwd(qdma);
	if (ret)
		return ret;

	/*
	 * EN7528: do NOT set GLOBAL_CFG_DSCP_BYTE_SWAP. The stock en7528
	 * econet-eth driver programs qdma_cfg = 0x140800f5 (msg_word_swap +
	 * payload_byte_swap, dscp_byte_swap = soc->dscp_byte_swap = false).
	 * The mainline-airoha value this port borrowed set dscp_byte_swap,
	 * byte-swapping the TX descriptor the QDMA reads (addr/msg/FPORT) so
	 * the frame was routed nowhere while still reporting DONE. Matching
	 * the stock value restores CPU->GDM1->switch egress.
	 */
	cfg = EN751221_GLOBAL_CFG_MSG_WORD_SWAP |
	      GLOBAL_CFG_PAYLOAD_BYTE_SWAP_MASK |
	      GLOBAL_CFG_IRQ0_EN_MASK |
	      GLOBAL_CFG_CHECK_DONE_MASK |
	      GLOBAL_CFG_TX_WB_DONE_MASK |
	      FIELD_PREP(GLOBAL_CFG_MAX_ISSUE_NUM_MASK, 3);
	airoha_qdma_wr(qdma, REG_QDMA_GLOBAL_CFG, cfg);
	airoha_qdma_wr(qdma, EN751221_REG_RX_DELAY_INT, 0);

	return 0;
}

static void airoha_qdma_reset_rx_desc(struct airoha_queue *q, int index)
{
	struct airoha_qdma_desc *desc;
	uchar *rx_packet;
	u32 val;

	desc = &q->desc[index];
	rx_packet = net_rx_packets[index];
	index = (index + 1) % q->ndesc;

	dma_map_single(rx_packet, PKTSIZE_ALIGN, DMA_TO_DEVICE);

	WRITE_ONCE(desc->msg0, cpu_to_le32(0));
	WRITE_ONCE(desc->msg1, cpu_to_le32(0));
	WRITE_ONCE(desc->msg2, cpu_to_le32(0));
	WRITE_ONCE(desc->msg3, cpu_to_le32(0));
	WRITE_ONCE(desc->addr, cpu_to_le32(virt_to_phys(rx_packet)));
	WRITE_ONCE(desc->data, cpu_to_le32(index));
	val = FIELD_PREP(QDMA_DESC_LEN_MASK, PKTSIZE_ALIGN);
	WRITE_ONCE(desc->ctrl, cpu_to_le32(val));

	dma_map_unaligned(desc, sizeof(*desc), DMA_TO_DEVICE);
}

static void airoha_qdma_init_rx_desc(struct airoha_queue *q)
{
	int i;

	for (i = 0; i < q->ndesc; i++)
		airoha_qdma_reset_rx_desc(q, i);
}

static int airoha_qdma_init_rx_queue(struct airoha_queue *q,
				     struct airoha_qdma *qdma, int ndesc)
{
	int qid = q - &qdma->q_rx[0];
	unsigned long dma_addr;

	q->ndesc = ndesc;
	q->head = 0;

	q->desc = dma_alloc_coherent(q->ndesc * sizeof(*q->desc), &dma_addr);
	if (!q->desc)
		return -ENOMEM;

	memset(q->desc, 0, q->ndesc * sizeof(*q->desc));
	dma_map_single(q->desc, q->ndesc * sizeof(*q->desc), DMA_TO_DEVICE);

	airoha_qdma_wr(qdma, REG_RX_RING_BASE(qid), dma_addr);
	airoha_qdma_rmw(qdma, REG_RX_RING_SIZE(qid),
			RX_RING_SIZE_MASK,
			FIELD_PREP(RX_RING_SIZE_MASK, ndesc));

	airoha_qdma_rmw(qdma, REG_RX_RING_SIZE(qid), RX_RING_THR_MASK,
			FIELD_PREP(RX_RING_THR_MASK, 0));
	airoha_qdma_rmw(qdma, REG_RX_CPU_IDX(qid), RX_RING_CPU_IDX_MASK,
			FIELD_PREP(RX_RING_CPU_IDX_MASK, q->ndesc - 1));
	airoha_qdma_rmw(qdma, REG_RX_DMA_IDX(qid), RX_RING_DMA_IDX_MASK,
			FIELD_PREP(RX_RING_DMA_IDX_MASK, q->head));

	return 0;
}

static int airoha_qdma_init_rx(struct airoha_qdma *qdma)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(qdma->q_rx); i++) {
		int err;

		err = airoha_qdma_init_rx_queue(&qdma->q_rx[i], qdma,
						RX_DSCP_NUM);
		if (err)
			return err;
	}

	return 0;
}

static int airoha_qdma_init_tx_queue(struct airoha_queue *q,
				     struct airoha_qdma *qdma, int size)
{
	int qid = q - &qdma->q_tx[0];
	unsigned long dma_addr;

	q->ndesc = size;
	q->head = 0;

	q->desc = dma_alloc_coherent(q->ndesc * sizeof(*q->desc), &dma_addr);
	if (!q->desc)
		return -ENOMEM;

	memset(q->desc, 0, q->ndesc * sizeof(*q->desc));
	dma_map_single(q->desc, q->ndesc * sizeof(*q->desc), DMA_TO_DEVICE);

	airoha_qdma_wr(qdma, REG_TX_RING_BASE(qid), dma_addr);
	airoha_qdma_rmw(qdma, REG_TX_CPU_IDX(qid), TX_RING_CPU_IDX_MASK,
			FIELD_PREP(TX_RING_CPU_IDX_MASK, q->head));
	airoha_qdma_rmw(qdma, REG_TX_DMA_IDX(qid), TX_RING_DMA_IDX_MASK,
			FIELD_PREP(TX_RING_DMA_IDX_MASK, q->head));

	return 0;
}

static int airoha_qdma_tx_irq_init(struct airoha_tx_irq_queue *irq_q,
				   struct airoha_qdma *qdma, int size)
{
	int id = irq_q - &qdma->q_tx_irq[0];
	unsigned long dma_addr;

	irq_q->q = dma_alloc_coherent(size * sizeof(u32), &dma_addr);
	if (!irq_q->q)
		return -ENOMEM;

	memset(irq_q->q, 0xffffffff, size * sizeof(u32));
	irq_q->size = size;
	irq_q->qdma = qdma;

	dma_map_single(irq_q->q, size * sizeof(u32), DMA_TO_DEVICE);

	airoha_qdma_wr(qdma, REG_TX_IRQ_BASE(id), dma_addr);
	airoha_qdma_rmw(qdma, REG_TX_IRQ_CFG(id), TX_IRQ_DEPTH_MASK,
			FIELD_PREP(TX_IRQ_DEPTH_MASK, size));

	return 0;
}

static int airoha_qdma_init_tx(struct airoha_qdma *qdma)
{
	int i, err;

	for (i = 0; i < ARRAY_SIZE(qdma->q_tx_irq); i++) {
		err = airoha_qdma_tx_irq_init(&qdma->q_tx_irq[i], qdma,
					      IRQ_QUEUE_LEN);
		if (err)
			return err;
	}

	for (i = 0; i < ARRAY_SIZE(qdma->q_tx); i++) {
		err = airoha_qdma_init_tx_queue(&qdma->q_tx[i], qdma,
						TX_DSCP_NUM);
		if (err)
			return err;
	}

	return 0;
}

static int airoha_qdma_init_hfwd_queues(struct airoha_qdma *qdma)
{
	unsigned long dma_addr;
	u32 status;
	int size;

	size = HW_DSCP_NUM * sizeof(struct airoha_qdma_fwd_desc);
	qdma->hfwd.desc = dma_alloc_coherent(size, &dma_addr);
	if (!qdma->hfwd.desc)
		return -ENOMEM;

	memset(qdma->hfwd.desc, 0, size);
	dma_map_single(qdma->hfwd.desc, size, DMA_TO_DEVICE);

	airoha_qdma_wr(qdma, REG_FWD_DSCP_BASE, dma_addr);

	size = AIROHA_MAX_PACKET_SIZE * HW_DSCP_NUM;
	qdma->hfwd.q = dma_alloc_coherent(size, &dma_addr);
	if (!qdma->hfwd.q)
		return -ENOMEM;

	memset(qdma->hfwd.q, 0, size);
	dma_map_single(qdma->hfwd.q, size, DMA_TO_DEVICE);

	airoha_qdma_wr(qdma, REG_FWD_BUF_BASE, dma_addr);

	airoha_qdma_rmw(qdma, REG_HW_FWD_DSCP_CFG,
			HW_FWD_DSCP_PAYLOAD_SIZE_MASK |
			HW_FWD_DSCP_MIN_SCATTER_LEN_MASK,
			FIELD_PREP(HW_FWD_DSCP_PAYLOAD_SIZE_MASK, 0) |
			FIELD_PREP(HW_FWD_DSCP_MIN_SCATTER_LEN_MASK, 1));
	airoha_qdma_rmw(qdma, REG_LMGR_INIT_CFG,
			LMGR_INIT_START | LMGR_SRAM_MODE_MASK |
			HW_FWD_DESC_NUM_MASK,
			FIELD_PREP(HW_FWD_DESC_NUM_MASK, HW_DSCP_NUM) |
			LMGR_INIT_START);

	udelay(1000);
	return read_poll_timeout(airoha_qdma_rr, status,
				 !(status & LMGR_INIT_START), USEC_PER_MSEC,
				 30 * USEC_PER_MSEC, qdma,
				 REG_LMGR_INIT_CFG);
}

static int airoha_qdma_hw_init(struct airoha_qdma *qdma)
{
	int i;

	/* clear pending irqs */
	for (i = 0; i < 2; i++)
		airoha_qdma_wr(qdma, REG_INT_STATUS(i), 0xffffffff);

	airoha_qdma_wr(qdma, REG_QDMA_GLOBAL_CFG,
		       GLOBAL_CFG_CPU_TXR_RR_MASK |
		       GLOBAL_CFG_PAYLOAD_BYTE_SWAP_MASK |
		       GLOBAL_CFG_IRQ0_EN_MASK |
		       GLOBAL_CFG_TX_WB_DONE_MASK |
		       FIELD_PREP(GLOBAL_CFG_MAX_ISSUE_NUM_MASK, 3));

	/* disable qdma rx delay interrupt */
	for (i = 0; i < ARRAY_SIZE(qdma->q_rx); i++) {
		if (!qdma->q_rx[i].ndesc)
			continue;

		airoha_qdma_clear(qdma, REG_RX_DELAY_INT_IDX(i),
				  RX_DELAY_INT_MASK);
	}

	return 0;
}

static int airoha_qdma_init(struct udevice *dev,
			    struct airoha_eth *eth,
			    struct airoha_qdma *qdma)
{
	int err;

	qdma->eth = eth;
	qdma->regs = dev_remap_addr_name(dev, "qdma0");
	if (IS_ERR(qdma->regs))
		return PTR_ERR(qdma->regs);
	if (airoha_is_en751221(eth))
		return en751221_qdma_init(qdma);

	err = airoha_qdma_init_rx(qdma);
	if (err)
		return err;

	err = airoha_qdma_init_tx(qdma);
	if (err)
		return err;

	err = airoha_qdma_init_hfwd_queues(qdma);
	if (err)
		return err;

	return airoha_qdma_hw_init(qdma);
}

#if defined(CONFIG_PCS_AIROHA)
static int airoha_pcs_init(struct udevice *dev)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct udevice *pcs_dev;
	const char *managed;
	int ret;

	ret = uclass_get_device_by_phandle(UCLASS_MISC, dev, "pcs",
					   &pcs_dev);
	if (ret || !pcs_dev)
		return ret;

	port->pcs_dev = pcs_dev;
	port->mode = dev_read_phy_mode(dev);
	managed = dev_read_string(dev, "managed");
	port->neg_mode = !strncmp(managed, "in-band-status",
				  sizeof("in-band-status"));

	airoha_pcs_pre_config(pcs_dev, port->mode);

	ret = airoha_pcs_post_config(pcs_dev, port->mode);
	if (ret)
		return ret;

	return airoha_pcs_config(pcs_dev, port->neg_mode,
				 port->mode, NULL, true);
}
#endif

static int en751221_hw_init(struct udevice *dev, struct airoha_eth *eth)
{
	u32 val, val2;
	int ret;

	/* Expose the frame-engine register window instead of the FE SRAM. */
	__raw_writel(0, (void __iomem *)EN751221_FE_SRAM_SEL);

	/*
	 * Reset the SAME FIVE frame-engine domains the stock econet-eth DT eth
	 * node resets as one array pulse: {fe, qdma0=FE_QDMA1, qdma1=FE_QDMA2,
	 * xpon-mac, xpon-phy}. The earlier port reset only qdma0(bit1)+fe(bit21)
	 * and left FE_QDMA2 (bank1 bit2) — the second FE-DMA domain that gates
	 * the QDMA<->PSE store-and-forward datapath shared by both QDMAs — in its
	 * bootbase state. That back-pressures qdma0's drain: the first CPU-TX
	 * latches TX_DMA_BUSY (qdma_cfg .f2) but the frame never reaches
	 * GDM1/egress and tx_hwi never advances. Assert all five, hold, deassert.
	 */
	val = __raw_readl((void __iomem *)EN751221_RESET_CONTROL_B1);
	val2 = __raw_readl((void __iomem *)EN751221_RESET_CONTROL_B0);
	__raw_writel(val | EN751221_RST_QDMA0 | EN751221_RST_QDMA1 |
		     EN751221_RST_FE | EN751221_RST_XPON_MAC,
		     (void __iomem *)EN751221_RESET_CONTROL_B1);
	__raw_writel(val2 | EN751221_RST_XPON_PHY,
		     (void __iomem *)EN751221_RESET_CONTROL_B0);
	mdelay(20);
	__raw_writel(val, (void __iomem *)EN751221_RESET_CONTROL_B1);
	__raw_writel(val2, (void __iomem *)EN751221_RESET_CONTROL_B0);
	mdelay(20);

	ret = airoha_qdma_init(dev, eth, &eth->qdma[0]);
	if (ret)
		return ret;

	return 0;
}

static int airoha_hw_init(struct udevice *dev,
			  struct airoha_eth *eth)
{
	int ret, i;

	if (airoha_is_en751221(eth))
		return en751221_hw_init(dev, eth);

	/* disable xsi */
	ret = reset_assert_bulk(&eth->xsi_rsts);
	if (ret)
		return ret;

	ret = reset_assert_bulk(&eth->rsts);
	if (ret)
		return ret;

	mdelay(20);

	ret = reset_deassert_bulk(&eth->rsts);
	if (ret)
		return ret;

	ret = reset_deassert_bulk(&eth->xsi_rsts);
	if (ret)
		return ret;

	mdelay(20);

	for (i = 0; i < ARRAY_SIZE(eth->qdma); i++) {
		ret = airoha_qdma_init(dev, eth, &eth->qdma[i]);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * U-Boot 经哪些用户口收发：全部用户口（0–5）去掉板级 DT 在交换芯片节点的 ethernet-ports（或 ports）子节点里
 * 标成 label = "wan" 或 disabled 的 port@N（写法同 Linux DSA 的端口绑定）。WAN 口不进转发矩阵，它和 CPU 口之间
 * 不转发任何帧：U-Boot 的 ARP/TFTP 不从 WAN 出去，WAN 那边网里的主机也接管不了设备的网络启动。没有这个子节点时
 * 所有用户口都通 CPU 口。
 */
static u32 airoha_switch_user_ports(ofnode switch_node)
{
	u32 mask = GENMASK(5, 0), reg;
	ofnode ports, port;
	const char *label;

	ports = ofnode_find_subnode(switch_node, "ethernet-ports");
	if (!ofnode_valid(ports))
		ports = ofnode_find_subnode(switch_node, "ports");
	if (!ofnode_valid(ports))
		return mask;

	ofnode_for_each_subnode(port, ports) {
		if (ofnode_read_u32(port, "reg", &reg) || reg > 5)
			continue;
		label = ofnode_read_string(port, "label");
		if (!ofnode_is_enabled(port) || (label && !strcmp(label, "wan")))
			mask &= ~BIT(reg);
	}

	return mask;
}

static int airoha_switch_init(struct udevice *dev, struct airoha_eth *eth)
{
	struct airoha_eth_soc_data *data = (void *)dev_get_driver_data(dev);
	ofnode switch_node;
	fdt_addr_t addr;

	switch_node = ofnode_by_compatible(ofnode_null(),
					   data->switch_compatible);
	if (!ofnode_valid(switch_node))
		return -EINVAL;

	addr = ofnode_get_addr(switch_node);
	if (addr == FDT_ADDR_T_NONE)
		return -ENOMEM;

	/* Switch doesn't have a DEV, gets address and setup Flood and CPU port */
	eth->switch_regs = map_sysmem(addr, 0);
	if (data->econet) {
		u32 pmcr;

		/*
		 * Soft-reset the integrated MT7530 switch core to a known state
		 * before (re)configuring it, mirroring mt7531_setup(): the stock
		 * bootbase leaves it in its own config. SYS_CTRL @0x7000, bits
		 * SW_SYS_RST|SW_REG_RST self-clear when the reset completes.
		 */
		airoha_switch_wr(eth, SWITCH_SYS_CTRL, SWITCH_SW_SYS_RST | SWITCH_SW_REG_RST);
		/*
		 * 软复位把各口的转发矩阵（PCR 23:16）恢复成缺省的全通，下面写好矩阵之前 WAN 与 LAN 口互相转发（2026-11-26 抓包在 LAN 口上看到 WAN 侧家庭网的组播，复位后人为多等 5 s 的对照件三次都抓到，先清矩阵再多等 5 s 的一次没有）。
		 * 做法同 Linux mt7530_setup/mt7531_setup_common 的“Disable forwarding by default on all ports”：等复位完成后第一件事把各口的矩阵清零，之后的配置与最终矩阵不变。
		 * 复位完成的判据（SYS_CTRL 两位自清、HWTRAP 读回非 0）借自外接 MT7530 硬复位后等 MT753X_TRAP 的做法，未与原厂核对：原厂与 Linux 的 EN7528 路径都不对内置交换芯片做这次软复位；两项各至多等 100 ms，等不到只打印一行、照常往下走。
		 * 复位期间写进去的会被复位冲掉，所以读回核对，不为 0 时隔 1 ms 重写，至多 3 轮；口 0、5 在这颗芯片上不存在（读回 0xdeadbeef），不参与核对。
		 */
		{
			u32 val, left = 0;
			int p, tries;

			if (read_poll_timeout(airoha_switch_rr, val,
					      !(val & (SWITCH_SW_SYS_RST | SWITCH_SW_REG_RST)),
					      10, 100 * USEC_PER_MSEC, eth, SWITCH_SYS_CTRL))
				printf("%s: switch reset bits still set after 100 ms\n", dev->name);
			if (read_poll_timeout(airoha_switch_rr, val, val != 0, 10,
					      100 * USEC_PER_MSEC, eth, SWITCH_HWTRAP))
				printf("%s: switch HWTRAP still 0 after 100 ms\n", dev->name);
			for (tries = 0; tries < 3; tries++) {
				if (tries)
					mdelay(1);
				for (p = 0; p < 7; p++)
					airoha_switch_wr(eth, SWITCH_PCR(p), 0);
				left = 0;
				for (p = 1; p <= 6; p++)
					if (p != 5)
						left |= airoha_switch_rr(eth, SWITCH_PCR(p)) &
							SWITCH_PCR_MATRIX;
				if (!left)
					break;
			}
			if (left)
				printf("%s: switch port matrix not cleared after reset (0x%x)\n",
				       dev->name, left);
		}
		mdelay(100);

		/* Integrated MT7530: flood unknown traffic to all ports and use P6. */
		airoha_switch_wr(eth, SWITCH_MFC,
				 SWITCH_BC_FFP | SWITCH_UNM_FFP | SWITCH_UNU_FFP |
				 SWITCH_CPU_EN | FIELD_PREP(SWITCH_CPU_PORT, 6));

		pmcr = SWITCH_MAC_MODE | SWITCH_FORCE_MODE | SWITCH_MAC_TX_EN |
		       SWITCH_MAC_RX_EN | SWITCH_BKOFF_EN | SWITCH_BKPR_EN |
		       SWITCH_FORCE_SPD_1000 | SWITCH_FORCE_DPX |
		       SWITCH_FORCE_LNK;

		/*
		 * P5 is the TRGMII cascade to the external MCM switch while P6
		 * is the CPU port.  The EN751221 OEM setup uses shrink IPG only
		 * on the cascade and short IPG on the CPU link.
		 */
		airoha_switch_wr(eth, SWITCH_PMCR(5),
				 pmcr | SWITCH_IPG_CFG_SHRINK);
		airoha_switch_wr(eth, SWITCH_PMCR(6),
				 pmcr | SWITCH_IPG_CFG_SHORT);
		airoha_switch_wr(eth, SWITCH_PHY_POLL, 0x7f7f8c08);

		/*
		 * EN7528 LAN ports 1-4 (internal GPHYs at MDIO 9-12): enable the
		 * MAC but DO NOT force the link. Leaving FORCE_MODE clear lets the
		 * switch PHY-poll (SWITCH_PHY_POLL, set just above) drive each port
		 * MAC to the speed/duplex the GPHY actually negotiates with its
		 * peer. Force-linking these at 1G silently breaks egress to a
		 * 100M/10M peer: the MAC<->GPHY line rate mismatches, so a CPU-TX
		 * frame leaves GDM1 (GDM1 TX MIB increments) but never reaches the
		 * RJ45. Proven on HW with a 100M host — forced 1G => 0 egress, auto
		 * => ping/traffic works and PMSR reports the real 100M FDX link.
		 * (Ports 5/6 keep the forced-1G `pmcr` above: those are the fixed
		 * internal CPU/cascade links, not GPHY line ports.)
		 */
		{
			u32 lan_pmcr = SWITCH_MAC_MODE | SWITCH_MAC_TX_EN |
				       SWITCH_MAC_RX_EN | SWITCH_BKOFF_EN |
				       SWITCH_BKPR_EN | SWITCH_IPG_CFG_NORMAL;
			int p;

			for (p = 1; p <= 4; p++)
				airoha_switch_wr(eth, SWITCH_PMCR(p), lan_pmcr);
		}

		/*
		 * EN7528: the integrated MT7530 needs its per-port forwarding
		 * matrix programmed, or no frames pass between ports (the LAN
		 * GPHYs at MDIO 9-12 are already powered and link fine; the
		 * en7512 econet stub only set MFC/PMCR and never the matrix).
		 * Give each user port U-Boot uses a matrix pointing at the CPU
		 * port (6) and the CPU port a matrix of those user ports, and
		 * mark every port a VLAN user port. Mirrors mt753x_port_isolation()
		 * / mt7988_setup(): PCR = 0x2004 + p*0x100 (matrix at bit 16),
		 * PVC = 0x2010 + p*0x100 (STAG 0x8100, VLAN_ATTR_USER).
		 * 不用的用户口（airoha_switch_user_ports()）矩阵为 0：既不送 CPU，CPU 也不往它转发。
		 */
		eth->user_ports = airoha_switch_user_ports(switch_node);
		if (!(eth->user_ports & GENMASK(4, 1)))
			printf("%s: no switch LAN port left after excluding WAN/disabled ports; U-Boot networking is cut off\n",
			       dev->name);
		{
			int p;

			for (p = 0; p < 7; p++) {
				u32 matrix = p == 6 ? eth->user_ports :
					     (eth->user_ports & BIT(p) ? BIT(6) : 0);

				airoha_switch_wr(eth, SWITCH_PCR(p),
						 FIELD_PREP(SWITCH_PCR_MATRIX, matrix));
				airoha_switch_wr(eth, 0x2010 + p * 0x100,
						 0x81000000);
			}
		}

		return 0;
	}

	/* Set FLOOD, no CPU switch register */
	airoha_switch_wr(eth, SWITCH_MFC, SWITCH_BC_FFP | SWITCH_UNM_FFP |
			 SWITCH_UNU_FFP);

	/* Set CPU 6 PMCR */
	airoha_switch_wr(eth, SWITCH_PMCR(6),
			 SWITCH_IPG_CFG_SHORT | SWITCH_MAC_MODE |
			 SWITCH_FORCE_MODE | SWITCH_MAC_TX_EN |
			 SWITCH_MAC_RX_EN | SWITCH_BKOFF_EN | SWITCH_BKPR_EN |
			 SWITCH_FORCE_RX_FC | SWITCH_FORCE_TX_FC |
			 SWITCH_FORCE_SPD_1000 | SWITCH_FORCE_DPX |
			 SWITCH_FORCE_LNK);

	/* Sideband signal error for Port 3, which need the auto polling */
	airoha_switch_wr(eth, SWITCH_PHY_POLL,
			 FIELD_PREP(SWITCH_PHY_AP_EN, 0x7f) |
			 FIELD_PREP(SWITCH_EEE_POLL_EN, 0x7f) |
			 SWITCH_PHY_PRE_EN |
			 FIELD_PREP(SWITCH_PHY_END_ADDR, 0xc) |
			 FIELD_PREP(SWITCH_PHY_ST_ADDR, 0x8));

	/* AN7583 require tweak to GEPHY_CONN_CFG and clear PHY BMCR_PDOWN */
	if (!strcmp(data->switch_compatible, "airoha,an7583-switch")) {
		int i;

		airoha_switch_rmw(eth, SWITCH_GEPHY_CONN_CFG,
				  SWITCH_DPHY_CKIN_SEL |
				  SWITCH_PHY_CORE_REG_CLK_SEL |
				  SWITCH_ETHER_AFE_PWD,
				  SWITCH_DPHY_CKIN_SEL |
				  SWITCH_PHY_CORE_REG_CLK_SEL |
				  FIELD_PREP(SWITCH_ETHER_AFE_PWD, 0));

		/* Disable BMCR_PDOWN for every PHY */
		for (i = 0; i < AIROHA_MAX_NUM_SWITCH_PORT; i++) {
			int try;
			u32 val;

			airoha_switch_wr(eth, SWITCH_PBUS_PHY_IAC,
					 SWITCH_PBUS_PHY_START |
					 SWITCH_PBUS_PHY_CMD_READ |
					 FIELD_PREP(SWITCH_PBUS_PHY_PORTADDR, i) |
					 FIELD_PREP(SWITCH_PBUS_PHY_REGADDR,
						    AIROHA_PBUS_C22_MASK | MII_BMCR));

			for (try = 0; try < AIROHA_MAX_PBUS_TRY; try++) {
				val = airoha_switch_rr(eth, SWITCH_PBUS_PHY_IAC);
				if (!(val & SWITCH_PBUS_PHY_START))
					break;

				udelay(AIROHA_PBUS_SLEEP);
			}

			val = airoha_switch_rr(eth, SWITCH_PBUS_PHY_IARD);
			val &= ~BMCR_PDOWN;

			airoha_switch_wr(eth, SWITCH_PBUS_PHY_IAWD, val);
			airoha_switch_wr(eth, SWITCH_PBUS_PHY_IAC,
					 SWITCH_PBUS_PHY_START |
					 SWITCH_PBUS_PHY_CMD_WRITE |
					 FIELD_PREP(SWITCH_PBUS_PHY_PORTADDR, i) |
					 FIELD_PREP(SWITCH_PBUS_PHY_REGADDR,
						    AIROHA_PBUS_C22_MASK | MII_BMCR));

			for (try = 0; try < AIROHA_MAX_PBUS_TRY; try++) {
				val = airoha_switch_rr(eth, SWITCH_PBUS_PHY_IAC);
				if (!(val & SWITCH_PBUS_PHY_START))
					break;

				udelay(AIROHA_PBUS_SLEEP);
			}
		}
	}

	return 0;
}

static int airoha_alloc_gdm_port(struct udevice *dev, ofnode node)
{
	struct airoha_eth *eth = dev_get_priv(dev);
	struct udevice *gdm_dev;
	struct driver *gdm_drv;
	char *str;
	int ret;
	u32 id;

	gdm_drv = lists_driver_lookup_name("airoha-eth-port");
	if (!gdm_drv)
		return -ENOENT;

	ret = ofnode_read_u32(node, "reg", &id);
	if (ret)
		return ret;
	if (eth->soc->econet)
		id++;

	if (id > AIROHA_MAX_NUM_GDM_PORTS)
		return -EINVAL;

#if !defined(CONFIG_PCS_AIROHA)
	if (id != 1)
		return -ENOTSUPP;
#endif

	str = eth->gdm_port_str[id];
	snprintf(str, AIROHA_GDM_PORT_STRING_LEN,
		 "airoha-gdm%d", id);

	return device_bind_with_driver_data(dev, gdm_drv, str,
					    (ulong)eth, node, &gdm_dev);
}

static struct udevice *airoha_switch_mdio_init(struct udevice *dev)
{
	struct airoha_eth_soc_data *data = (void *)dev_get_driver_data(dev);
	ofnode switch_node, mdio_node;
	struct udevice *mdio_dev;
	int ret;

	if (!CONFIG_IS_ENABLED(MDIO_MT7531_MMIO))
		return NULL;

	switch_node = ofnode_by_compatible(ofnode_null(),
					   data->switch_compatible);
	if (!ofnode_valid(switch_node)) {
		debug("Warning: missing airoha switch node\n");
		return ERR_PTR(-EINVAL);
	}

	mdio_node = ofnode_find_subnode(switch_node, "mdio");
	if (!ofnode_valid(mdio_node)) {
		debug("Warning: missing airoha switch mdio subnode\n");
		return ERR_PTR(-EINVAL);
	}

	ret = device_bind_driver_to_node(dev, "mt7531-mdio-mmio", "mt7531-mdio",
					 mdio_node, &mdio_dev);
	if (ret) {
		debug("Warning: failed to bind airoha switch mdio\n");
		return ERR_PTR(ret);
	}

	return mdio_dev;
}

static int airoha_eth_probe(struct udevice *dev)
{
	struct airoha_eth_soc_data *data = (void *)dev_get_driver_data(dev);
	struct airoha_eth *eth = dev_get_priv(dev);
	struct udevice *mdio_dev;
	ofnode node;
	int i, ret;

	eth->soc = data;
	if (!data->econet) {
#if IS_ENABLED(CONFIG_ARCH_AIROHA)
		struct regmap *scu_regmap;

		scu_regmap = airoha_get_scu_regmap();
		if (IS_ERR(scu_regmap))
			return PTR_ERR(scu_regmap);

		/* FEMEM_SEL=1 hides QDMA/FE behind the shared SRAM window. */
		regmap_write(scu_regmap, SCU_SHARE_FEMEM_SEL, 0x0);
#else
		return -EOPNOTSUPP;
#endif
	}

	eth->fe_regs = dev_remap_addr_name(dev, "fe");
	if (!eth->fe_regs)
		return -ENOMEM;

	if (!data->econet) {
		eth->rsts.resets = devm_kcalloc(dev, AIROHA_MAX_NUM_RSTS,
						sizeof(struct reset_ctl), GFP_KERNEL);
		if (!eth->rsts.resets)
			return -ENOMEM;
		eth->rsts.count = AIROHA_MAX_NUM_RSTS;

		eth->xsi_rsts.resets = devm_kcalloc(dev, data->num_xsi_rsts,
						    sizeof(struct reset_ctl), GFP_KERNEL);
		if (!eth->xsi_rsts.resets)
			return -ENOMEM;
		eth->xsi_rsts.count = data->num_xsi_rsts;

		ret = reset_get_by_name(dev, "fe", &eth->rsts.resets[0]);
		if (ret)
			return ret;

		ret = reset_get_by_name(dev, "pdma", &eth->rsts.resets[1]);
		if (ret)
			return ret;

		ret = reset_get_by_name(dev, "qdma", &eth->rsts.resets[2]);
		if (ret)
			return ret;

		ret = reset_get_by_name(dev, "switch", &eth->rsts.resets[3]);
		if (ret)
			return ret;

		for (i = 0; i < data->num_xsi_rsts; i++) {
			ret = reset_get_by_name(dev, data->xsi_rsts_names[i],
						&eth->xsi_rsts.resets[i]);
			if (ret)
				return ret;
		}
	}

	ret = airoha_hw_init(dev, eth);
	if (ret)
		return ret;

	ret = airoha_switch_init(dev, eth);
	if (ret)
		return ret;

	/* Airoha switch mdio PHYs maybe used by several GDM devices */
	mdio_dev = airoha_switch_mdio_init(dev);
	if (!IS_ERR_OR_NULL(mdio_dev))
		eth->switch_mdio_dev = mdio_dev;

	ofnode_for_each_subnode(node, dev_ofnode(dev)) {
		if (!ofnode_device_is_compatible(node, "airoha,eth-mac") &&
		    !ofnode_device_is_compatible(node, "econet,eth-mac"))
			continue;

		if (!ofnode_is_enabled(node))
			continue;

		ret = airoha_alloc_gdm_port(dev, node);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static int airoha_eth_port_of_to_plat(struct udevice *dev)
{
	struct airoha_eth *eth = (void *)dev_get_driver_data(dev);
	struct airoha_gdm_port *port = dev_get_priv(dev);
	u32 id;
	int ret;

	ret = dev_read_u32(dev, "reg", &id);
	if (ret)
		return ret;

	port->id = id + (eth->soc->econet ? 1 : 0);

	return 0;
}

/*
 * EN7528 内置 GPHY（交换芯片 MDIO 地址 9–12，PHY ID 0x03a29491）在 U-Boot 入口的设置。tcboot 自动启动跳进 U-Boot 之前打一次 GSW 复位脉冲，之后不再设 GPHY，GPHY 回到复位缺省（通告千兆、没有 Rext；GS2107 docs/35 N45 的 E2 实测）。原厂的规律是每次复位之后由接手的那一级重新设 GPHY：tcboot 自己的以太网初始化只做 Rext、只通告百兆（tcboot-stage2 的 0x87fc0fa8、0x87fc12d0），不做配置表与其余校准；原厂内核的 eth_ephy.ko（tcPhyInit 0x12380）做全套——逐个 PHY 的 BMCR 软复位、配置表、Rext/R45/TX offset/TX amp/RX offset 片上校准，再通告千兆。脉冲之后接手的是我们的 U-Boot，这里补上原厂内核那一步，U-Boot 段因此也能用千兆。
 * 缺省（CONFIG_EN7528_GPHY_ENTRY_CAL=y）照原厂内核做全套（en7528_gphy_cal_all；Linux 侧的同一移植是 OpenWrt 内核补丁 917，规格与上机比对见 docs/35 N3）。依据 docs/35 N45 的 E5：脉冲之后只补 Rext、通告千兆，10 轮里 4 s 内接通只有 4 轮，失败轮两端接收器都没就绪（1000BASE-T 状态 0x48ff）；做全套之后通告千兆，两种复位方式各 10 轮都以千兆接通，链路等待 2.26–2.43 s、状态 0x7800（captures/gphy-e5cal-20261128-2143），全套本身 750–771 ms。CONFIG_EN7528_GPHY_ENTRY_CAL=n 时照 tcboot 只做 Rext、只通告百兆（N45 的修法 ①，E3、E5 与上面那次对照里链路等待 2.27–2.88 s），省下这约 0.76 s，U-Boot 段只用百兆。Linux 复位交换芯片之后自己再做一遍全套，不受这里影响。
 * 只在 GPHY 还在复位缺省态时动手，判据是公共 PHY 9 的 Rext 寄存器：1e.0x0e0 = 0x2020 且 1f.0x115 = 0x0004（E2 实测的复位值），两项都是才动手，两种做法共用；读不到时按缺省态处理。已经设过的不动（只做 Rext 后是 0x1818/0x0003；全套之后 0x0e0 的低 6 位是最后一次 R45 扫描的 DAC 码，如 0x1819），如 chainload 版由现行 U-Boot 起来时，不重启自协商、不打断链路。只做 Rext 的做法里 Rext 饱和时按复位值写回，看上去仍是缺省态，下一次入口会再做一遍；全套之后 R45 扫描改写了 0x0e0 的低位，不会再做。
 * 全套的边界：chip SCU 0x174[19:18] 为 1 或 3（40 MHz 共时钟）时原厂先写一段 PLL 序列再校准，这一支没有移植，全套跳过（cal=skip-xtal）；入口在缺省做法下遇到它时在控制台打一行原因与可选做法，并回落到 tcboot 式做法（Rext、只通告百兆），免得这类板子又回到缺省态的慢建链；运行期显式的 gphy setup cal 只报、不回落。入口结果不是 cal=ok 时（MDIO 出错、有码饱和或比较器出错、跳过）在控制台打一行 gphysetup 的内容，不拦启动。
 * tcboot 的遗留代码把 PHY 9–11 的页寄存器（reg31）留在 0x8000；0–15 号寄存器分不分页未核实，访问前先回页 0 是保险做法，设完都留在页 0。
 * MMD 间接访问是 reg13/14 上的多次事务，期间暂停交换芯片的 PHY 自动轮询与 EEE 轮询（0x7018 的 [30:24] 与 [22:16]，即 SWITCH_PHY_AP_EN 与 SWITCH_EEE_POLL_EN，bit23 不动），免得硬件轮询的 MDIO 访问插进来；tcboot 在 Rext 之后才开轮询，原厂与我们的 Linux 都不开。
 */
#define EN7528_GPHY_FIRST		9
#define EN7528_GPHY_LAST		12
#define EN7528_GPHY_CAL			9	/* 整块 GPHY 的模拟校准引擎与 Rext 结果都在 PHY 9 上 */
#define EN7528_GPHY_ID1			0x03a2
#define EN7528_GPHY_ID2			0x9491
#define EN7528_GPHY_PAGE		0x1f
#define EN7528_MMD_VEND1		0x1e
#define EN7528_MMD_VEND2		0x1f
#define EN7528_REXT_RESET_E0		0x2020	/* PHY 9 的 1e.0x0e0 与 1f.0x115 的复位值（docs/35 N45 E2 实测）：入口据此判断 GPHY 是否还在缺省态 */
#define EN7528_REXT_RESET_115		0x0004
#define EN7528_GPHY_SETUP_REXT		BIT(0)
#define EN7528_GPHY_SETUP_ADV100	BIT(1)
#define EN7528_GPHY_SETUP_CAL		BIT(2)	/* 原厂 tcPhyInit 全套：BMCR 软复位、配置表、自协商、片上校准（含 Rext），见 en7528_gphy_cal_all */
#define EN7528_GPHY_SETUP_CAL_FALLBACK	BIT(3)	/* 只给入口用：全套因 40 MHz 共时钟跳过时打印原因并改做 REXT|ADV100；运行期显式的 cal 不带它 */
#define EN7528_SWITCH_READY		0x000c	/* bit17：GSW 复位释放后就绪（原厂 eth.ko macReset 轮询它） */
#define EN7528_SWITCH_READY_BIT		BIT(17)

static u32 en7528_poll_pause(struct airoha_eth *eth)
{
	u32 poll = airoha_switch_rr(eth, SWITCH_PHY_POLL);

	airoha_switch_wr(eth, SWITCH_PHY_POLL, poll & ~(SWITCH_PHY_AP_EN | SWITCH_EEE_POLL_EN));
	udelay(1000);	/* 让已经开始的一轮轮询做完 */
	return poll;
}

static void en7528_poll_resume(struct airoha_eth *eth, u32 poll)
{
	airoha_switch_wr(eth, SWITCH_PHY_POLL, poll);
}

static int en7528_gphy_rd(struct udevice *mdio, int addr, int reg)
{
	return dm_mdio_read(mdio, addr, MDIO_DEVAD_NONE, reg);
}

static int en7528_gphy_wr(struct udevice *mdio, int addr, int reg, u16 val)
{
	return dm_mdio_write(mdio, addr, MDIO_DEVAD_NONE, reg, val);
}

/* MMD 经 C22 寄存器 13/14 间接访问（与原厂 tcMiiExtStationWrite_CL22、tcboot 0x87fbfeec 相同），先回页 0 */
static void en7528_mmd_sel(struct udevice *mdio, int addr, int dev, int reg)
{
	en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
	en7528_gphy_wr(mdio, addr, MII_MMD_CTRL, dev);
	en7528_gphy_wr(mdio, addr, MII_MMD_DATA, reg);
	en7528_gphy_wr(mdio, addr, MII_MMD_CTRL, MII_MMD_CTRL_NOINCR | dev);
}

static int en7528_mmd_rd(struct udevice *mdio, int addr, int dev, int reg)
{
	en7528_mmd_sel(mdio, addr, dev, reg);
	return en7528_gphy_rd(mdio, addr, MII_MMD_DATA);
}

/* 地址上是不是 EN7528 内置 GPHY：先按当前页读 ID，页寄存器不为 0 时回页 0 再读一次，仍不是就把页寄存器还原 */
static bool en7528_gphy_is(struct udevice *mdio, int addr)
{
	int page;

	if (en7528_gphy_rd(mdio, addr, MII_PHYSID1) == EN7528_GPHY_ID1 &&
	    en7528_gphy_rd(mdio, addr, MII_PHYSID2) == EN7528_GPHY_ID2)
		return true;
	page = en7528_gphy_rd(mdio, addr, EN7528_GPHY_PAGE);
	if (page <= 0 || page == 0xffff)
		return false;
	en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
	if (en7528_gphy_rd(mdio, addr, MII_PHYSID1) == EN7528_GPHY_ID1 &&
	    en7528_gphy_rd(mdio, addr, MII_PHYSID2) == EN7528_GPHY_ID2)
		return true;
	en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, page);
	return false;
}

static u32 en7528_gphy_ports(struct udevice *mdio)
{
	u32 ports = 0;
	int addr;

	for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++)
		if (en7528_gphy_is(mdio, addr))
			ports |= BIT(addr);
	return ports;
}

/*
 * 原厂内核的全套设置：照 OpenWrt 内核补丁 917（组补丁 0077，mtk-ge-soc.c 的 en7528_gphy_init_all 一族）把原厂 eth_ephy.ko 的 tcPhyInit（0x12380）搬进 U-Boot：对 PHY 9..12 逐个做 BMCR 软复位 → 配置表写给全部 GPHY（LED 项除外）→ 开自协商 → 校准（第一个 PHY 先做一次 Rext，之后 R45、TX offset、TX amp、RX offset）。比较器、握手寄存器（1e.0x17a/0x17b/0x17c）与 R45 扫描用的 DAC 码（1e.0x0e0）都在公共 PHY（第一个 GPHY）上，所以四个 PHY 串行做。规格与上机比对见 docs/35 N3。
 * 函数名、步骤、常数与 917 逐段对应，便于并排核对；917 的 en7528_mmd_sel、en7528_gphy_init_all 在这里是 en7528_cal_mmd_sel、en7528_gphy_cal_all（前者与上面只读寄存器用的 en7528_mmd_sel 区分）。与 917 的差异：U-Boot 单线程，没有 MDIO 总线锁，交换芯片的 PHY 自动轮询由调用方 en7528_gphy_apply 暂停；GPHY 按 en7528_gphy_ports 认出的地址做（GS2107 上就是 9–12），公共 PHY 不在其中时不做；chip SCU 是固定地址，没有“找不到 chip SCU”这一支；Rext 另供只做 Rext 的 tcboot 式做法用（en7528_gphy_rext_alone，不写 chip SCU）；结果记进 env 而不是内核日志。
 */
#define EN7528_PAGE_EXT1		0x0001	/* 917 的 MTK_PHY_PAGE_EXTENDED_1 */
#define EN7528_PAGE_TR			0x52b5	/* 917 的 MTK_PHY_PAGE_EXTENDED_52B5：Token Ring */
/* chip SCU：物理 0x1fa20000（arch/mips/mach-en75xx/include/mach/en75xx.h 的 EN75XX_CHIP_SCU_BASE；OpenWrt target/linux/econet/dts/en7528.dtsi 的 chip_scu: syscon@1fa20000，917 经 econet,en7528-chip-scu 找它），本驱动的写法是直接用 KSEG1 地址 */
#define EN7528_SCU_REXT			0xbfa2016c	/* 原厂把 Rext 码 [5:3] 写进 [15:13]，按 16 位写回（GS2107 上写后读回仍为 0，含义未知） */
#define EN7528_SCU_XTAL			0xbfa20174	/* [19:18]：原厂在 1、3（40 MHz 共时钟）时先经第一个 GPHY 写一段 PLL 序列再校准 */

#define EN7528_CAL_ERROR		0xfd
#define EN7528_CAL_SATURATION		0xfe
#define EN7528_CAL_FINISH		0xff

/* en7528_gphy_cal_all 的结果 */
enum en7528_cal_outcome {
	EN7528_CAL_OUT_OK,		/* 做完，各码都正常翻转（cal=ok） */
	EN7528_CAL_OUT_FLAWED,		/* 做完，有码饱和或比较器出错（cal=sat、cal=err） */
	EN7528_CAL_OUT_MDIO,		/* MDIO 出错，中途停下（cal=mdio…） */
	EN7528_CAL_OUT_SKIP_XTAL,	/* 40 MHz 共时钟，没动 PHY（cal=skip-xtal） */
	EN7528_CAL_OUT_SKIP_NOPHY,	/* 公共 PHY 不在 ports 里，没动 PHY（cal=skip-nophy9） */
};

static u32 en7528_scu_xtal(void)
{
	return readl((void __iomem *)(uintptr_t)EN7528_SCU_XTAL);
}

/* [19:18] 为 1 或 3：40 MHz 共时钟，原厂在校准前先写一段 PLL 序列，这一支没有移植也没有验证过 */
static bool en7528_xtal_coclock(u32 xtal)
{
	return ((xtal >> 18) & 0x3) == 1 || ((xtal >> 18) & 0x3) == 3;
}

/* 每个 PHY 的结果：r45[4]、txoff[4]、txamp[4]，状态是 EN7528_CAL_*，0 表示没做 */
struct en7528_cal_res {
	u8 code[12];
	u8 st[12];
};

struct en7528_gphy_ctx {
	struct udevice *mdio;
	int common;		/* 公共 PHY 地址（第一个 GPHY） */
	int err;		/* 第一次 MDIO 错误 */
};

/* 出过一次错就不再发事务：mt7531-mdio 的每次 PHY_IAC 访问要等 100 ms 才超时，总线不通时照发，一次 cal 的上万次事务会卡二十多分钟 */
static u16 en7528_rd(struct en7528_gphy_ctx *c, int addr, int reg)
{
	int v;

	if (c->err)
		return 0;
	v = en7528_gphy_rd(c->mdio, addr, reg);
	if (v < 0) {
		c->err = v;
		return 0;
	}
	return v;
}

static void en7528_wr(struct en7528_gphy_ctx *c, int addr, int reg, u16 val)
{
	int r;

	if (c->err)
		return;
	r = en7528_gphy_wr(c->mdio, addr, reg, val);
	if (r < 0)
		c->err = r;
}

/* MMD 经 C22 寄存器 13/14 间接访问，先回到页 0（与原厂 tcMiiExtStationWrite_CL22 相同） */
static void en7528_cal_mmd_sel(struct en7528_gphy_ctx *c, int addr, int dev, int reg)
{
	en7528_wr(c, addr, EN7528_GPHY_PAGE, 0);
	en7528_wr(c, addr, MII_MMD_CTRL, dev);
	en7528_wr(c, addr, MII_MMD_DATA, reg);
	en7528_wr(c, addr, MII_MMD_CTRL, MII_MMD_CTRL_NOINCR | dev);
}

static u16 en7528_mrd(struct en7528_gphy_ctx *c, int addr, int dev, int reg)
{
	en7528_cal_mmd_sel(c, addr, dev, reg);
	return en7528_rd(c, addr, MII_MMD_DATA);
}

static void en7528_mwr(struct en7528_gphy_ctx *c, int addr, int dev, int reg, u16 val)
{
	en7528_cal_mmd_sel(c, addr, dev, reg);
	en7528_wr(c, addr, MII_MMD_DATA, val);
}

/* Token Ring 写：页 0x52b5，数据低 16 位进 reg17、高位进 reg18，再往 reg16 写命令（bit15 起动、bit13 为 0 即写、[12:11] 通道、[10:7] 节点、[6:1] 数据地址；与 mtk-phy-lib 的 __mtk_tr_write 同一格式），写完回到页 0 */
static void en7528_tr_wr(struct en7528_gphy_ctx *c, int addr, u8 data_addr, u32 val)
{
	en7528_wr(c, addr, EN7528_GPHY_PAGE, EN7528_PAGE_TR);
	en7528_wr(c, addr, 0x11, val & 0xffff);
	en7528_wr(c, addr, 0x12, val >> 16);
	/* PMA 节点：ch 1、node 0xf */
	en7528_wr(c, addr, 0x10, BIT(15) | (0x1 << 11) | (0xf << 7) | ((data_addr & 0x3f) << 1));
	en7528_wr(c, addr, EN7528_GPHY_PAGE, 0);
}

/* 原厂 mt75xxGe_cfg_cl45（eth_ephy.ko .data+0x64）。原厂表里的 LED 寄存器（MMD 0x1f 0x21、0x24–0x27）不在这里，同 917（Linux 的 LED 归 LED 框架管；U-Boot 段不写 LED 项，保持复位后的值）。MMD 0x1f 是整组 GPHY 共用的寄存器，写给任一地址都对全部生效。 */
static const struct {
	u8 dev;
	u16 reg;
	u16 val;
} en7528_gphy_cfg[] = {
	{ 0x1f, 0x273, 0x1000 }, { 0x1f, 0x272, 0x7cff }, { 0x1f, 0x268, 0x0728 }, { 0x1f, 0x269, 0x444f },
	{ 0x1f, 0x271, 0x7e14 }, { 0x1f, 0x272, 0x7cff }, { 0x1f, 0x044, 0x0030 }, { 0x1f, 0x27c, 0x0808 },
	{ 0x1f, 0x27b, 0x0177 }, { 0x1f, 0x417, 0x7775 },
	{ 0x1e, 0x000, 0x0187 }, { 0x1e, 0x001, 0x01c0 }, { 0x1e, 0x002, 0x01c2 }, { 0x1e, 0x003, 0x0109 },
	{ 0x1e, 0x004, 0x0200 }, { 0x1e, 0x005, 0x0202 }, { 0x1e, 0x006, 0x0387 }, { 0x1e, 0x007, 0x03c0 },
	{ 0x1e, 0x008, 0x03c2 }, { 0x1e, 0x009, 0x0309 }, { 0x1e, 0x00a, 0x0000 }, { 0x1e, 0x00b, 0x0002 },
	{ 0x1e, 0x013, 0x0000 }, { 0x1e, 0x014, 0x0000 }, { 0x1e, 0x03e, 0x0000 }, { 0x1e, 0x044, 0x0060 },
	{ 0x1e, 0x176, 0x5500 }, { 0x1e, 0x177, 0x0000 }, { 0x1e, 0x041, 0x3333 }, { 0x1e, 0x040, 0x0000 },
	{ 0x1e, 0x201, 0x4000 }, { 0x1e, 0x190, 0x0110 }, { 0x1e, 0x0a6, 0x0350 }, { 0x1e, 0x0b6, 0x7777 },
	{ 0x07, 0x03c, 0x0000 },
};

/* 原厂 mt75xxGe_cfg_tr，PMA 节点 */
static const struct {
	u8 addr;
	u32 val;
} en7528_gphy_cfg_tr[] = {
	{ 0x00, 0x00002b }, { 0x17, 0x060671 }, { 0x18, 0x0e2e00 }, { 0x12, 0x3c4d2a }, { 0x03, 0x082422 },
};

/* 原厂 ZCAL_TO_R45ohm_TBL（eth_ephy.ko .rodata+0xdc） */
static const u8 en7528_zcal_to_r45[64] = {
	0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7e, 0x7b, 0x78, 0x75, 0x72, 0x70, 0x6e, 0x6b, 0x69, 0x67,
	0x65, 0x63, 0x61, 0x4f, 0x4d, 0x4b, 0x4a, 0x48, 0x46, 0x45, 0x43, 0x42, 0x41, 0x2f, 0x2e, 0x2d,
	0x2b, 0x2a, 0x29, 0x28, 0x27, 0x26, 0x25, 0x24, 0x22, 0x22, 0x21, 0x20, 0x0f, 0x0e, 0x0d, 0x0c,
	0x0b, 0x0a, 0x0a, 0x09, 0x08, 0x07, 0x07, 0x06, 0x05, 0x04, 0x04, 0x03, 0x02, 0x02, 0x01, 0x01,
};

static void en7528_gphy_cfg_load(struct en7528_gphy_ctx *c, int addr)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(en7528_gphy_cfg); i++)
		en7528_mwr(c, addr, en7528_gphy_cfg[i].dev, en7528_gphy_cfg[i].reg, en7528_gphy_cfg[i].val);
	en7528_wr(c, addr, MII_CTRL1000, 0x0600);
	en7528_wr(c, addr, EN7528_GPHY_PAGE, EN7528_PAGE_EXT1);
	en7528_wr(c, addr, 0x14, 0x3a14);
	en7528_wr(c, addr, EN7528_GPHY_PAGE, 0);
	for (i = 0; i < ARRAY_SIZE(en7528_gphy_cfg_tr); i++)
		en7528_tr_wr(c, addr, en7528_gphy_cfg_tr[i].addr, en7528_gphy_cfg_tr[i].val);
}

/* 一次比较：公共 PHY 的 0x17c 置 1，固定等 delay µs，0x17b[0] 为完成位（原厂不轮询） */
static bool en7528_cal_wait(struct en7528_gphy_ctx *c, unsigned int delay)
{
	bool done;

	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x17c, 0x0001);
	udelay(delay);
	done = en7528_mrd(c, c->common, EN7528_MMD_VEND1, 0x17b) & 0x1;
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x17c, 0x0000);
	return done;
}

static u8 en7528_cal_comp(struct en7528_gphy_ctx *c)
{
	return (en7528_mrd(c, c->common, EN7528_MMD_VEND1, 0x17a) >> 8) & 0x1;
}

/* 逐码步进直到比较器翻转：返回 FINISH/SATURATION/ERROR，*code 是翻转（或饱和、出错）时的码。write() 把码写进被扫描的字段。 */
static u8 en7528_cal_sweep(struct en7528_gphy_ctx *c, int *code, int lo, int hi, unsigned int delay,
			   void (*write)(struct en7528_gphy_ctx *c, void *arg, int code), void *arg)
{
	u8 c0;
	int step;

	write(c, arg, *code);
	if (!en7528_cal_wait(c, delay) || c->err)
		return EN7528_CAL_ERROR;
	c0 = en7528_cal_comp(c);
	step = c0 ? -1 : 1;
	for (;;) {
		*code += step;
		write(c, arg, *code);
		if (!en7528_cal_wait(c, delay) || c->err)
			return EN7528_CAL_ERROR;
		if (en7528_cal_comp(c) != c0)
			return EN7528_CAL_FINISH;
		if (*code == lo || *code == hi)
			return EN7528_CAL_SATURATION;
	}
}

static void en7528_write_e0(struct en7528_gphy_ctx *c, void *arg, int code)
{
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e0, *(u16 *)arg | code);
}

/*
 * Rext 修调，917 的 en7528_gphy_rext（原厂内核 GECal_Rext；比较与写回同 tcboot 0x87fc0fa8）：从 0x20 起逐码写公共 PHY 的 1e.0x0e0，直到比较器翻转；成功写回 0x0e0 的 [13:8] 与 [5:0]、1f.0x115（BG_RASEL = 码的 [5:3]），饱和时按 0x20 写回（即复位值），出错时 0x0e0 写回原值 | 0x20。只做扫描与写回，校准准备与还原由调用方做（en7528_gphy_cal、en7528_gphy_rext_alone）。
 * scu 为真时照原厂内核再把码的 [5:3] 写进 chip SCU 0x16c 的 [15:13]；tcboot 不写它。
 */
static u8 en7528_gphy_rext(struct en7528_gphy_ctx *c, int *rext, bool scu)
{
	void __iomem *scu_rext = (void __iomem *)(uintptr_t)EN7528_SCU_REXT;
	u16 e0_saved, zero = 0;
	int code = 0x20;
	u8 st;

	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0db, 0x1110);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0dc, 0x0000);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e1, 0x0000);
	e0_saved = en7528_mrd(c, c->common, EN7528_MMD_VEND1, 0x0e0);
	st = en7528_cal_sweep(c, &code, 0x00, 0x3f, 100, en7528_write_e0, &zero);
	if (st == EN7528_CAL_SATURATION)
		code = 0x20;
	if (st == EN7528_CAL_ERROR) {
		en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e0, e0_saved | 0x20);
		code = 0x20;
	} else {
		u32 r;

		en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e0, code | e0_saved);
		en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e0, (code << 8) | code);
		/* BG_RASEL 是整组共用的寄存器 */
		en7528_mwr(c, c->common, EN7528_MMD_VEND2, 0x115, (code >> 3) & 0x7);
		if (scu) {
			r = readl(scu_rext);
			writel(((((code >> 3) & 0x7) << 13) | (r & 0x1fff)) & 0xffff, scu_rext);
		}
	}
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0db, 0x0000);
	*rext = code;
	return st;
}

/*
 * 只做 Rext（tcboot 式做法与 gphy setup rext）。前后照原厂内核的校准进入与还原（917 的 en7528_gphy_cal）：公共 PHY 强制 1000 全双工、1f.0x100 = 0xc000、1e.0x145 = 0x1010、1e.0x185 = 0、1e.0x0fb = 0x0100，做完还原 BMCR、1f.0x100 与这三项。Linux 侧在 GS2107 上实测：不做这几步、每次比较等 100 µs 时 Rext 走满 31 步饱和，做了得 0x18、8 步，与原厂日志相同（captures/layout-audit-20261125/gphycal-stage-ab.log）。原厂内核把 0x185、0x0fb 留在校准值，那是接着做 R45 等几项的前提；这里只做 Rext，一并还原。
 */
static u8 en7528_gphy_rext_alone(struct en7528_gphy_ctx *c, int *code)
{
	const int pa = c->common;
	u16 bmcr, r145, r185, r0fb;
	u8 st;

	en7528_wr(c, pa, EN7528_GPHY_PAGE, 0);
	bmcr = en7528_rd(c, pa, MII_BMCR);
	en7528_wr(c, pa, MII_BMCR, BMCR_SPEED1000 | BMCR_FULLDPLX);
	en7528_mwr(c, pa, EN7528_MMD_VEND2, 0x100, 0xc000);
	r145 = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x145);
	r185 = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x185);
	r0fb = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x0fb);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x145, 0x1010);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x185, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0fb, 0x0100);

	st = en7528_gphy_rext(c, code, false);

	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0fb, r0fb);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x185, r185);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x145, r145);
	en7528_mwr(c, pa, EN7528_MMD_VEND2, 0x100, 0x0000);
	en7528_wr(c, pa, EN7528_GPHY_PAGE, 0);
	en7528_wr(c, pa, MII_BMCR, bmcr);
	return st;
}

struct en7528_field {
	int addr;
	u16 reg;
	u16 base;	/* 字段之外的位 */
	u8 shift;
};

static void en7528_write_field(struct en7528_gphy_ctx *c, void *arg, int code)
{
	struct en7528_field *f = arg;

	en7528_mwr(c, f->addr, EN7528_MMD_VEND1, f->reg, f->base | (code << f->shift));
}

static void en7528_write_offset(struct en7528_gphy_ctx *c, void *arg, int v)
{
	/* 符号-幅值编码，bit5 为负号 */
	en7528_write_field(c, arg, v >= 0 ? v : (0x20 | -v));
}

/* 一个 PHY 的校准，照原厂 doGePhyALLAnalogCal_R45（0x10fc4）。res 收结果供记录：r45[4]、txoff[4]、txamp[4]。 */
static void en7528_gphy_cal(struct en7528_gphy_ctx *c, int pa, bool rext, struct en7528_cal_res *res,
			    int *rext_code, u8 *rext_st)
{
	static const u16 dc_zcal[4] = { 0x0000, 0x1000, 0x0100, 0x0010 };
	static const u16 dd_sel[4] = { 0x1000, 0x0100, 0x0010, 0x0001 };
	static const u16 off_reg[4] = { 0x172, 0x172, 0x173, 0x173 };
	static const u8 off_shift[4] = { 8, 0, 8, 0 };
	static const u16 amp_reg[4] = { 0x012, 0x017, 0x019, 0x021 };
	static const u16 amp_reg100[4] = { 0x016, 0x018, 0x020, 0x022 };
	static const u8 amp_shift[4] = { 10, 8, 8, 8 };
	struct en7528_field f;
	u16 bmcr, r145, rt, hi;
	int p, code;
	u8 st;

	en7528_wr(c, pa, EN7528_GPHY_PAGE, 0);
	bmcr = en7528_rd(c, pa, MII_BMCR);
	en7528_wr(c, pa, MII_BMCR, BMCR_SPEED1000 | BMCR_FULLDPLX);
	en7528_mwr(c, pa, EN7528_MMD_VEND2, 0x100, 0xc000);
	r145 = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x145);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x145, 0x1010);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x185, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0fb, 0x0100);

	if (rext)
		*rext_st = en7528_gphy_rext(c, rext_code, true);

	/* R45：DAC 码扫在公共 PHY 的 0xe0[5:0]，结果按表换算后写进本 PHY 的 0x174/0x175 */
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, 0x1100);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dc, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0e1, 0x0000);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0db, 0x1100);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0dc, 0x0000);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e1, 0x0000);
	for (p = 0; p < 4; p++) {
		hi = en7528_mrd(c, c->common, EN7528_MMD_VEND1, 0x0e0) & 0xffc0;
		en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e0, hi | 0x20);	/* 原厂先写初值、再选对 */
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, p == 0 ? 0x1101 : 0x1100);
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dc, dc_zcal[p]);
		code = 0x20;
		st = en7528_cal_sweep(c, &code, 0x00, 0x3f, 20, en7528_write_e0, &hi);
		if (st == EN7528_CAL_SATURATION)
			code = 0x20;
		code = st == EN7528_CAL_ERROR ? 0x20 : en7528_zcal_to_r45[code & 0x3f];
		res->code[p] = code;
		res->st[p] = st;
		rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, p < 2 ? 0x174 : 0x175);
		if (p % 2 == 0)
			rt = (rt & 0x80ff) | (code << 8) | 0x8000;
		else
			rt = (rt & 0xff80) | code | 0x0080;
		en7528_mwr(c, pa, EN7528_MMD_VEND1, p < 2 ? 0x174 : 0x175, rt);
	}
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, 0x0000);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0db, 0x0000);

	/* TX offset */
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, 0x0100);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dc, 0x0001);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0db, 0x0100);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0dc, 0x0001);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x096, 0x8000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x03e, 0xf808);
	for (p = 0; p < 4; p++) {
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dd, dd_sel[p]);
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x17d + p, 0x8000);
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x181 + p, 0x8000);
		f.addr = pa;
		f.reg = off_reg[p];
		f.shift = off_shift[p];
		f.base = en7528_mrd(c, pa, EN7528_MMD_VEND1, f.reg) & ~(0x3f << f.shift);
		code = 0;
		st = en7528_cal_sweep(c, &code, -31, 31, 20, en7528_write_offset, &f);
		if (st == EN7528_CAL_ERROR) {
			en7528_mwr(c, pa, EN7528_MMD_VEND1, f.reg, f.base);
			code = 0;
		}
		res->code[4 + p] = code >= 0 ? code : (0x20 | -code);
		res->st[4 + p] = st;
	}
	for (p = 0; p < 8; p++)
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x17d + p, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dc, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x03e, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dd, 0x0000);

	/* TX amp：翻转码 amp 之后，GBE = amp + 14、TST = amp + 14、HBT = amp + 3（第一、二个 GPHY 的 A/B 对）或 + 2、TBT = amp + 3（第四个 GPHY 的 A 对为 − 5） */
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x05c, 0x6666);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, 0x1100);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dc, 0x0001);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0e1, 0x0000);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0db, 0x1100);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0dc, 0x0001);
	en7528_mwr(c, c->common, EN7528_MMD_VEND1, 0x0e1, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x03e, 0xf808);
	for (p = 0; p < 4; p++) {
		int idx = pa - c->common;
		u8 sh = amp_shift[p];
		int v;

		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dd, dd_sel[p]);
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x17d + p, 0x80f0);
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x181 + p, 0x80f0);
		f.addr = pa;
		f.reg = amp_reg[p];
		f.shift = sh;
		f.base = en7528_mrd(c, pa, EN7528_MMD_VEND1, f.reg) & ~(0x3f << sh);
		code = 0x20;
		st = en7528_cal_sweep(c, &code, 0x00, 0x3f, 100, en7528_write_field, &f);
		if (st == EN7528_CAL_ERROR) {
			en7528_mwr(c, pa, EN7528_MMD_VEND1, f.reg, f.base | (0x20 << sh));
			res->code[8 + p] = 0x20;
			res->st[8 + p] = st;
			break;		/* 原厂出错后不再做后面的线对 */
		}
		if (st == EN7528_CAL_FINISH) {
			rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, f.reg) & 0x00ff;
			en7528_mwr(c, pa, EN7528_MMD_VEND1, f.reg, rt | ((code + 14) << sh));
		} else {
			code = 0x20;	/* 饱和：主寄存器高字段留在上下限 */
		}
		res->code[8 + p] = code;
		res->st[8 + p] = st;
		rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, amp_reg100[p]) & 0xffc0;
		v = code + 14;
		en7528_mwr(c, pa, EN7528_MMD_VEND1, amp_reg100[p],
			   rt | ((st == EN7528_CAL_SATURATION || !v) ? 0x10 : v));
		rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, amp_reg100[p]) & 0x00ff;
		v = code + ((p < 2 && idx < 2) ? 3 : 2);
		en7528_mwr(c, pa, EN7528_MMD_VEND1, amp_reg100[p],
			   rt | (((st == EN7528_CAL_SATURATION || !v) ? 0x4 : v) << sh));
		rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, f.reg) & 0xffc0;
		v = (idx == 3 && p == 0) ? code - 5 : code + 3;
		en7528_mwr(c, pa, EN7528_MMD_VEND1, f.reg,
			   rt | ((st == EN7528_CAL_SATURATION || !v) ? 0x10 : v));
	}
	for (p = 0; p < 8; p++)
		en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x17d + p, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0db, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dc, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x03e, 0xc000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x0dd, 0x0000);

	/* RX offset：硬件校准，0x39 bit13 打一个脉冲 */
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x096, 0x8000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x037, 0x0033);
	rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x039);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x039, rt & 0xb7ff);
	rt = en7528_mrd(c, pa, EN7528_MMD_VEND2, 0x107);
	en7528_mwr(c, pa, EN7528_MMD_VEND2, 0x107, rt & 0xefff);
	rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x171);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x171, rt | 0x0180);
	rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x039);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x039, rt | 0x2000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x039, rt & 0xdfff);
	mdelay(10);
	rt = en7528_mrd(c, pa, EN7528_MMD_VEND1, 0x171);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x171, rt & 0xfe7f);

	/* 原厂只恢复 BMCR、1f.0x100 与 0x145；0x185、0x0fb、0x05c、0x096、0x037、0x039、全局 1f.0x107 以及公共 PHY 的 0x0db = 0x1100、0x0dc = 0x0001 都照原厂留着（GS2107 docs/41-GPHY-CALIBRATION.md §4.6（#cal-cleanup），公共 PHY 上这两位的影响未知） */
	en7528_wr(c, pa, MII_BMCR, bmcr);
	en7528_mwr(c, pa, EN7528_MMD_VEND2, 0x100, 0x0000);
	en7528_mwr(c, pa, EN7528_MMD_VEND1, 0x145, r145);
	en7528_wr(c, pa, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
}

/* 每个结果后面的标记：正常翻转不标，S 饱和，E 出错，- 没做 */
static const char *en7528_cal_flag(u8 st)
{
	switch (st) {
	case EN7528_CAL_FINISH:
		return "";
	case EN7528_CAL_SATURATION:
		return "S";
	case EN7528_CAL_ERROR:
		return "E";
	default:
		return "-";
	}
}

/*
 * 对 ports 里的 GPHY 做全套（917 的 en7528_gphy_init_all），调用方已暂停交换芯片的 PHY 自动轮询。
 * 精简结果追加进 buf（gphysetup 的一段）：“ cal=ok|sat|err rext=0x<码> ms=<耗时>”，sat/err 是有码饱和或比较器出错（逐码见 gphycal）；MDIO 出错时是 “ cal=mdio<错误码> ms=<耗时>”，从出错那一口起都没做完；没做时是 “ cal=skip-xtal” 或 “ cal=skip-nophy9”。
 * 逐口结果写进 env gphycal，每口一段与 917 的内核日志行（“GPHY <PHY> calibrated: r45 … txoff … txamp …”）逐项对应，便于与原厂开机日志、Linux 侧 917 的结果比对：
 *   xtal=0x<SCU 0x174> rext=<码><标记> | <PHY> r45 <4 码> txoff <4 码> txamp <4 码> | … | ms=<耗时>
 * 码后的标记见 en7528_cal_flag；MDIO 出错时在 ms 之前多一段 “mdio=<错误码>@<PHY>”。
 * 返回值见 enum en7528_cal_outcome；两种 SKIP 什么都没动（同时给了 rext 时照做），其余动过 PHY（不再单独做 rext）。
 */
static enum en7528_cal_outcome en7528_gphy_cal_all(struct udevice *mdio, u32 ports, char *buf, size_t len)
{
	struct en7528_gphy_ctx c = {
		.mdio = mdio,
		.common = EN7528_GPHY_CAL,
	};
	struct en7528_cal_res res;
	u32 xtal = en7528_scu_xtal();
	ulong t0 = get_timer(0), ms;
	int pa, a, k, n, rext = 0;
	u8 rext_st = 0, worst = EN7528_CAL_FINISH;
	char env[400];

	n = scnprintf(env, sizeof(env), "xtal=0x%08x", xtal);
	if (en7528_xtal_coclock(xtal)) {
		scnprintf(buf, len, " cal=skip-xtal");
		env_set("gphycal", env);
		return EN7528_CAL_OUT_SKIP_XTAL;
	}
	if (!(ports & BIT(c.common))) {
		scnprintf(buf, len, " cal=skip-nophy%d", c.common);
		env_set("gphycal", env);
		return EN7528_CAL_OUT_SKIP_NOPHY;
	}

	for (pa = c.common; pa <= EN7528_GPHY_LAST && !c.err; pa++) {
		u16 v;

		if (!(ports & BIT(pa)))
			continue;
		memset(&res, 0, sizeof(res));
		en7528_wr(&c, pa, EN7528_GPHY_PAGE, 0);
		en7528_wr(&c, pa, MII_BMCR, BMCR_RESET);
		udelay(100);
		/* 原厂每次都把表写给全部 GPHY；表与校准重叠的只有 0x03e，所以重放之后各口 0x03e 的终值也与原厂相同（原厂开机后段若执行了 tce setPowerSaving off，0x03e、0x05c 会再被改写，未证实） */
		for (a = EN7528_GPHY_FIRST; a <= EN7528_GPHY_LAST; a++)
			if (ports & BIT(a))
				en7528_gphy_cfg_load(&c, a);
		v = en7528_rd(&c, pa, MII_BMCR);
		en7528_wr(&c, pa, MII_BMCR, v | BMCR_ANENABLE | BMCR_ANRESTART);
		en7528_gphy_cal(&c, pa, pa == c.common, &res, &rext, &rext_st);

		if (c.err) {
			n += scnprintf(env + n, sizeof(env) - n, " | mdio=%d@%d", c.err, pa);
			break;
		}
		if (pa == c.common) {
			n += scnprintf(env + n, sizeof(env) - n, " rext=%02x%s", rext, en7528_cal_flag(rext_st));
			worst = min(worst, rext_st);
		}
		n += scnprintf(env + n, sizeof(env) - n, " | %d", pa);
		for (k = 0; k < 12; k++) {
			n += scnprintf(env + n, sizeof(env) - n, "%s %02x%s",
				       k == 0 ? " r45" : k == 4 ? " txoff" : k == 8 ? " txamp" : "",
				       res.code[k], en7528_cal_flag(res.st[k]));
			worst = min(worst, res.st[k]);
		}
	}
	ms = get_timer(t0);
	n += scnprintf(env + n, sizeof(env) - n, " | ms=%lu", ms);
	env_set("gphycal", env);

	if (c.err) {
		scnprintf(buf, len, " cal=mdio%d ms=%lu", c.err, ms);
		return EN7528_CAL_OUT_MDIO;
	}
	scnprintf(buf, len, " cal=%s rext=0x%02x ms=%lu", worst == EN7528_CAL_FINISH ? "ok" :
		  worst == EN7528_CAL_SATURATION ? "sat" : "err", rext, ms);
	return worst == EN7528_CAL_FINISH ? EN7528_CAL_OUT_OK : EN7528_CAL_OUT_FLAWED;
}

/*
 * 对 ports 里的 GPHY 做 flags 里的几步，顺序是 CAL、REXT、ADV100（EN7528_GPHY_SETUP_*：CAL 是原厂全套，已含 Rext，动过 PHY 时不再单独做 REXT；REXT 只在 PHY 9 上做；ADV100 是 CTRL1000 = 0 再重启自协商），把做了什么写进 buf（cal 的写法见 en7528_gphy_cal_all；rext=0x.. 是翻转结束的码，sat 是饱和、按复位值写回，errN 是 MDIO 或比较器出错）。
 * 带 CAL_FALLBACK 时，全套因 40 MHz 共时钟跳过就在控制台打一行原因与可选做法，改做 REXT|ADV100，buf 成为 “… cal=skip-xtal rext=0x.. adv100”。
 * 返回真表示要做的几步都正常做完（全套 cal=ok、Rext 正常翻转）；ADV100 的写入不查错，同原来。
 */
static bool en7528_gphy_apply(struct airoha_eth *eth, struct udevice *mdio, u32 ports, int flags, char *buf, size_t len)
{
	bool ok = true, touched = false;
	int addr, code, st, n;
	u32 poll;

	poll = en7528_poll_pause(eth);
	n = scnprintf(buf, len, "ports=0x%x", ports);
	if (flags & EN7528_GPHY_SETUP_CAL) {
		enum en7528_cal_outcome out = en7528_gphy_cal_all(mdio, ports, buf + n, len - n);

		n = strlen(buf);
		ok = out == EN7528_CAL_OUT_OK;
		touched = out != EN7528_CAL_OUT_SKIP_XTAL && out != EN7528_CAL_OUT_SKIP_NOPHY;
		if (out == EN7528_CAL_OUT_SKIP_XTAL && (flags & EN7528_GPHY_SETUP_CAL_FALLBACK)) {
			u32 xtal = en7528_scu_xtal();

			printf("gphy: chip SCU 0x174 = 0x%08x selects the 40 MHz co-clock (bits 19:18 = %u); its vendor PLL sequence is not ported, so the vendor GPHY init and calibration is skipped and U-Boot falls back to Rext + 10/100 only. To choose this explicitly: CONFIG_EN7528_GPHY_ENTRY_CAL=n, or at run time: gphy setup rext adv100\n",
			       xtal, (xtal >> 18) & 0x3);
			flags |= EN7528_GPHY_SETUP_REXT | EN7528_GPHY_SETUP_ADV100;
		}
	}
	if ((flags & EN7528_GPHY_SETUP_REXT) && !touched && (ports & BIT(EN7528_GPHY_CAL))) {
		struct en7528_gphy_ctx c = {
			.mdio = mdio,
			.common = EN7528_GPHY_CAL,
		};

		st = en7528_gphy_rext_alone(&c, &code);
		/* 比较器没给完成位记成 -ETIMEDOUT，与 MDIO 超时同一写法 */
		if (c.err || st == EN7528_CAL_ERROR)
			n += scnprintf(buf + n, len - n, " rext=err%d", c.err ?: -ETIMEDOUT);
		else if (st == EN7528_CAL_SATURATION)
			n += scnprintf(buf + n, len - n, " rext=sat");
		else
			n += scnprintf(buf + n, len - n, " rext=0x%02x", code);
		if (c.err || st != EN7528_CAL_FINISH)
			ok = false;
	}
	if (flags & EN7528_GPHY_SETUP_ADV100) {
		for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++) {
			if (!(ports & BIT(addr)))
				continue;
			en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
			en7528_gphy_wr(mdio, addr, MII_CTRL1000, 0);
			en7528_gphy_wr(mdio, addr, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
		}
		scnprintf(buf + n, len - n, " adv100");
	}
	for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++)
		if (ports & BIT(addr))
			en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
	en7528_poll_resume(eth, poll);
	return ok;
}

/* U-Boot 入口：GPHY 还在复位缺省态时设好，缺省照原厂内核做全套，CONFIG_EN7528_GPHY_ENTRY_CAL=n 时照 tcboot 只做 Rext、只通告百兆（取舍与判据见本段开头的说明）。做了什么记进运行期变量 gphysetup（只在内存里），网络启动脚本经 netconsole 打出来，没有正常做完时另在控制台打一行；不动时记 “kept rext=<0x0e0>/<0x115>”，没认出公共 PHY 时记 “ports=… nophy9” */
static void en7528_gphy_init(struct airoha_eth *eth)
{
	const int flags = IS_ENABLED(CONFIG_EN7528_GPHY_ENTRY_CAL) ?
			  EN7528_GPHY_SETUP_CAL | EN7528_GPHY_SETUP_CAL_FALLBACK :
			  EN7528_GPHY_SETUP_REXT | EN7528_GPHY_SETUP_ADV100;
	struct udevice *mdio = eth->switch_mdio_dev;
	int e0, r115;
	u32 ports, poll;
	char buf[96];

	if (!mdio)
		return;
	ports = en7528_gphy_ports(mdio);
	if (!ports)
		return;
	if (!(ports & BIT(EN7528_GPHY_CAL))) {
		snprintf(buf, sizeof(buf), "ports=0x%x nophy%d", ports, EN7528_GPHY_CAL);
		env_set("gphysetup", buf);
		return;
	}
	poll = en7528_poll_pause(eth);
	e0 = en7528_mmd_rd(mdio, EN7528_GPHY_CAL, EN7528_MMD_VEND1, 0x0e0);
	r115 = en7528_mmd_rd(mdio, EN7528_GPHY_CAL, EN7528_MMD_VEND2, 0x115);
	en7528_poll_resume(eth, poll);
	if (e0 >= 0 && r115 >= 0 && (e0 != EN7528_REXT_RESET_E0 || r115 != EN7528_REXT_RESET_115)) {
		snprintf(buf, sizeof(buf), "kept rext=%04x/%04x", e0, r115);
		env_set("gphysetup", buf);
		return;
	}
	/* 没有正常做完时在控制台打一行，不拦启动：网络一级照常试，回显里也有同一行 */
	if (!en7528_gphy_apply(eth, mdio, ports, flags, buf, sizeof(buf)))
		printf("gphy: GPHY setup at U-Boot entry did not complete cleanly: %s\n", buf);
	env_set("gphysetup", buf);
}

static int airoha_eth_port_probe(struct udevice *dev)
{
	struct airoha_eth *eth = (void *)dev_get_driver_data(dev);
	struct airoha_gdm_port *port = dev_get_priv(dev);
	int ret;

	port->qdma = &eth->qdma[0];

	ret = airoha_fe_init(port);
	if (ret)
		return ret;

	if (port->id > 1) {
#if defined(CONFIG_PCS_AIROHA)
		ret = airoha_pcs_init(dev);
		if (ret)
			return ret;

		port->phydev = dm_eth_phy_connect(dev);
#else
		return -EINVAL;
#endif
	} else {
		/*
		 * GDM1 device connected to airoha switch. Probe airoha switch
		 * mdio to be able set/query states of corresponding LAN ports.
		 */
		ret = device_probe(eth->switch_mdio_dev);
		if (ret) {
			debug("Warning: failed to probe airoha switch mdio\n");
			eth->switch_mdio_dev = NULL;
		} else if (airoha_is_en751221(eth)) {
			en7528_gphy_init(eth);
		}
	}

	return 0;
}

/* EN751221 用户口 1–4 的 GPHY 在交换芯片 MDIO 上的地址 9–12（同 Linux en7528.dtsi 的 gsw_phy1–4） */
#define EN751221_GPHY_ADDR(_port)	(8 + (_port))

/*
 * 开始收发前，等正在与对端自协商的用户口把链路建起来：SoC 复位或对端重启之后 GPHY 要重新协商，这期间发出的帧都丢了，网络层要过一个 ARP 重发间隔（CONFIG_ARP_TIMEOUT，或运行期的 env arptimeout）才重发 ARP。
 * 只等有对端的口：MAC 链路（PMSR，交换芯片轮询 PHY 得来）已经起来的口不等；MII_EXPANSION 的 EXPANSION_NWAY 为 0 的口没有正在协商的对端（没插线、对端关机），也不等，所以不插线不增加启动时间。GS2107 实测 GPHY 断电再上电后约 1.6 s 收到对端的协商码字、EXPANSION_NWAY 置位，约 3.1 s 链路起来；对端重新开始协商较慢时码字到得更晚（同一主机网卡另几次断电后 10 s 以上才重新连上，2–3 s 时码字还没到）。码字到达之前看不出有没有对端，那段时间里发出的 ARP 靠网络层重发（每个重发间隔一次，到 CONFIG_NET_RETRY_COUNT 或环境变量 arpretrycount 放弃）。
 * 上限与 phylib 等自协商相同（phy_aneg_timeout 环境变量，缺省 CONFIG_PHY_ANEG_TIMEOUT）；超时的口记下来，之后的 start 不再等它，直到它的链路起来，免得协商不成的口让每次 start（含 netconsole 每次发送）都等满上限。Ctrl-C 只取消当前等待，不记作超时。结果只打印到串口：eth start 期间 netconsole 发不出去。
 * 环境变量 ethlinkrequired 为真（y、1、t）时是“必须有链路”模式，给网络启动探测用：除了上面的等待，还要等到至少一个用户口的 MAC 链路起来（对端还没开始发协商码字、EXPANSION_NWAY 为 0 时也等），上限同样是 phy_aneg_timeout；到上限仍没有一个口有链路就返回 -ENOLINK，start 失败、tftpboot 随即失败（eth_init 把 start 的错误码交回 net_loop），探测据此跳过网络一级，不再为没插线、对端不在耗满 ARP 超时。这次超时之后、看到任一口链路起来之前，后续 start 只等正在协商的口、不再为“必须有链路”等满上限。不设这个变量时行为同上一段。
 * 每次等待的毫秒数写进运行期变量 ethlinkwaitms（只在内存里），供网络取到的启动脚本经 netconsole 打出来、实测链路等待。
 */
static int en751221_wait_link(struct udevice *dev, struct airoha_eth *eth)
{
	struct udevice *mdio = eth->switch_mdio_dev;
	ulong timeout, start, elapsed;
	u32 waiting, waited = 0, up;
	bool interrupted = false, required;
	int port, exp;

	if (!mdio)
		return 0;

	required = env_get_yesno("ethlinkrequired") == 1;
	timeout = env_get_ulong("phy_aneg_timeout", 10, CONFIG_PHY_ANEG_TIMEOUT);
	start = get_timer(0);
	for (;;) {
		waiting = 0;
		up = 0;
		for (port = 1; port <= 4; port++) {
			/* U-Boot 不用的口（如 WAN）不等 */
			if (!(eth->user_ports & BIT(port)))
				continue;
			if (airoha_switch_rr(eth, SWITCH_PMSR(port)) & SWITCH_PMSR_LINK) {
				eth->link_wait_timedout &= ~BIT(port);
				up |= BIT(port);
				continue;
			}
			if (eth->link_wait_timedout & BIT(port))
				continue;
			exp = dm_mdio_read(mdio, EN751221_GPHY_ADDR(port),
					   MDIO_DEVAD_NONE, MII_EXPANSION);
			/* 读失败或读回 0xffff（地址上没有 PHY）都不算有对端 */
			if (exp > 0 && exp != 0xffff && (exp & EXPANSION_NWAY))
				waiting |= BIT(port);
		}
		if (up)
			eth->link_required_timedout = false;
		waited |= waiting;
		if (!waiting && (up || !required || eth->link_required_timedout))
			break;
		if (get_timer(start) > timeout)
			break;
		if (ctrlc()) {
			interrupted = true;
			break;
		}
		mdelay(10);
	}
	elapsed = get_timer(start);
	env_set_ulong("ethlinkwaitms", elapsed);

	if (interrupted) {
		printf("%s: link wait interrupted after %lu ms\n", dev->name, elapsed);
		return -ENOLINK;
	}

	if (waiting) {
		eth->link_wait_timedout |= waiting;
		printf("%s: ports 0x%x still negotiating after %lu ms\n",
		       dev->name, waiting, elapsed);
	} else if (waited) {
		printf("%s: link up on ports 0x%x after %lu ms\n",
		       dev->name, waited, elapsed);
	}

	if (required && !up) {
		if (!eth->link_required_timedout)
			printf("%s: no link on any port after %lu ms\n",
			       dev->name, elapsed);
		eth->link_required_timedout = true;
		return -ENOLINK;
	}
	return 0;
}

static int airoha_eth_init(struct udevice *dev)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_queue *q;
	int qid;

	qid = 0;
	q = &qdma->q_rx[qid];

	if (airoha_is_en751221(qdma->eth))
		en751221_qdma_init_rx_desc(qdma);
	else
		airoha_qdma_init_rx_desc(q);
	if (airoha_is_en751221(qdma->eth))
		en751221_qdma_reset_tx(qdma);
	if (airoha_is_en751221(qdma->eth)) {
		int ret = en751221_wait_link(dev, qdma->eth);

		if (ret)
			return ret;
	}

	airoha_qdma_set(qdma, REG_QDMA_GLOBAL_CFG,
			GLOBAL_CFG_TX_DMA_EN_MASK |
			GLOBAL_CFG_RX_DMA_EN_MASK);

#if defined(CONFIG_PCS_AIROHA)
	if (port->id > 1) {
		struct phy_device *phydev = port->phydev;
		int speed, duplex;
		int ret;

		if (phydev) {
			ret = phy_config(phydev);
			if (ret)
				return ret;

			ret = phy_startup(phydev);
			if (ret)
				return ret;

			speed = phydev->speed;
			duplex = phydev->duplex;
		} else {
			duplex = DUPLEX_FULL;

			/* Hardcode speed for linkup */
			switch (port->mode) {
			case PHY_INTERFACE_MODE_USXGMII:
			case PHY_INTERFACE_MODE_10GBASER:
				speed = SPEED_10000;
				break;
			case PHY_INTERFACE_MODE_2500BASEX:
				speed = SPEED_2500;
				break;
			case PHY_INTERFACE_MODE_SGMII:
			case PHY_INTERFACE_MODE_1000BASEX:
				speed = SPEED_1000;
				break;
			default:
				return -EINVAL;
			}
		}

		airoha_pcs_link_up(port->pcs_dev, port->neg_mode, port->mode,
				   speed, duplex);
	}
#endif

	return 0;
}

static void airoha_eth_stop(struct udevice *dev)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;

#if defined(CONFIG_PCS_AIROHA)
	if (port->id > 1) {
		if (port->phydev)
			phy_shutdown(port->phydev);

		airoha_pcs_link_down(port->pcs_dev);
	}
#endif

	airoha_qdma_clear(qdma, REG_QDMA_GLOBAL_CFG,
			  GLOBAL_CFG_TX_DMA_EN_MASK |
			  GLOBAL_CFG_RX_DMA_EN_MASK);
}

static int en751221_eth_send(struct udevice *dev, void *packet, int length)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_queue *q = &qdma->q_tx[0];
	struct airoha_qdma_desc *desc;
	u32 index, next, ctrl = 0, irq_status = 0;
	dma_addr_t dma_addr;
	int i;

	index = q->head;
	next = (index + 1) % q->ndesc;
	desc = &q->desc[index];

	/* QDMA 直接从 packet 取帧（对起始地址没有对齐要求，Linux econet_eth 同样直接映射 skb->data）；描述符在一致内存里，不用映射 */
	dma_addr = dma_map_single(packet, length, DMA_TO_DEVICE);

	WRITE_ONCE(desc->rsv, 0);
	WRITE_ONCE(desc->ctrl, FIELD_PREP(QDMA_DESC_LEN_MASK, length));
	WRITE_ONCE(desc->addr, virt_to_phys(packet));
	WRITE_ONCE(desc->data, next);
	WRITE_ONCE(desc->msg0,
		   FIELD_PREP(EN751221_TXMSG_CHANNEL_MASK, 0) |
		   FIELD_PREP(EN751221_TXMSG_QUEUE_MASK, 0));
	WRITE_ONCE(desc->msg1,
		   FIELD_PREP(EN751221_TXMSG_FPORT_MASK,
			      EN751221_FPORT_GDM1));
	WRITE_ONCE(desc->msg2, 0);
	WRITE_ONCE(desc->msg3, 0);

	en751221_qdma_kick(qdma, EN751221_REG_TX_CPU_IDX, next);

	for (i = 0; i < 10000; i++) {
		ctrl = READ_ONCE(desc->ctrl);
		if (ctrl & QDMA_DESC_DONE_MASK)
			break;
		udelay(1);
	}
	dma_unmap_single(dma_addr, length, DMA_TO_DEVICE);

	if (!(ctrl & QDMA_DESC_DONE_MASK))
		return -ETIMEDOUT;

	for (i = 0; i < 10000; i++) {
		irq_status = airoha_qdma_rr(qdma, EN751221_REG_IRQ_STATUS);
		if (FIELD_GET(EN751221_IRQ_ENTRY_LEN_MASK, irq_status))
			break;
		udelay(1);
	}
	if (!FIELD_GET(EN751221_IRQ_ENTRY_LEN_MASK, irq_status))
		return -ETIMEDOUT;

	/*
	 * QDMA consumes one hardware-forward descriptor for each CPU TX
	 * context.  Advancing the completion queue returns that descriptor
	 * to LMGR; without this, the four-entry first-light pool is exhausted
	 * after four packets even though TX writeback reports DONE.
	 */
	airoha_qdma_rmw(qdma, EN751221_REG_IRQ_CLEAR_LEN,
			EN751221_IRQ_CLEAR_LEN_MASK, 1);

	q->head = next;
	return 0;
}

static int en751221_eth_recv(struct udevice *dev, uchar **packetp)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_queue *q = &qdma->q_rx[0];
	struct airoha_qdma_desc *desc;
	uchar *rx_packet;
	u32 index, hw_index, length;

	index = (q->head + 1) % q->ndesc;
	hw_index = airoha_qdma_rr(qdma, EN751221_REG_RX_DMA_IDX) &
		   EN751221_RING_IDX_MASK;
	if (index == hw_index)
		return -EAGAIN;

	desc = &q->desc[index];
	length = FIELD_GET(QDMA_DESC_LEN_MASK, READ_ONCE(desc->ctrl));
	if (!length || length > PKTSIZE_ALIGN) {
		en751221_qdma_reset_rx_desc(q, index);
		en751221_qdma_kick(qdma, EN751221_REG_RX_CPU_IDX, index);
		q->head = index;
		return -EIO;
	}

	/* 描述符 index 挂的是 net_rx_packets[index]（en751221_qdma_reset_rx_desc）；作废 DMA 期间可能进到缓存的行，再把它的缓存地址交给协议栈 */
	rx_packet = net_rx_packets[index];
	dma_unmap_single((dma_addr_t)rx_packet, PKTSIZE_ALIGN, DMA_FROM_DEVICE);
	*packetp = rx_packet;

	return length;
}

static int en751221_eth_free_pkt(struct udevice *dev, uchar *packet)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_queue *q = &qdma->q_rx[0];
	u32 index;

	if (!packet)
		return 0;

	index = (q->head + 1) % q->ndesc;
	en751221_qdma_reset_rx_desc(q, index);
	en751221_qdma_kick(qdma, EN751221_REG_RX_CPU_IDX, index);
	q->head = index;

	return 0;
}

static int airoha_eth_send(struct udevice *dev, void *packet, int length)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_qdma_desc *desc;
	struct airoha_queue *q;
	dma_addr_t dma_addr;
	u32 msg0, msg1;
	int qid, index;
	u8 fport;
	u32 val;
	int i;

	if (airoha_is_en751221(qdma->eth))
		return en751221_eth_send(dev, packet, length);

	/*
	 * There is no need to pad short TX packets to 60 bytes since the
	 * GDM_PAD_EN bit set in the corresponding REG_GDM_FWD_CFG(n) register.
	 */

	dma_addr = dma_map_single(packet, length, DMA_TO_DEVICE);

	qid = 0;
	q = &qdma->q_tx[qid];
	desc = &q->desc[q->head];
	index = (q->head + 1) % q->ndesc;

	fport = airoha_get_fe_port(port);

	msg0 = 0;
	msg1 = FIELD_PREP(QDMA_ETH_TXMSG_FPORT_MASK, fport) |
	       FIELD_PREP(QDMA_ETH_TXMSG_METER_MASK, 0x7f);

	val = FIELD_PREP(QDMA_DESC_LEN_MASK, length);
	WRITE_ONCE(desc->ctrl, cpu_to_le32(val));
	WRITE_ONCE(desc->addr, cpu_to_le32(dma_addr));
	val = FIELD_PREP(QDMA_DESC_NEXT_ID_MASK, index);
	WRITE_ONCE(desc->data, cpu_to_le32(val));
	WRITE_ONCE(desc->msg0, cpu_to_le32(msg0));
	WRITE_ONCE(desc->msg1, cpu_to_le32(msg1));
	WRITE_ONCE(desc->msg2, cpu_to_le32(0xffff));

	dma_map_unaligned(desc, sizeof(*desc), DMA_TO_DEVICE);

	airoha_qdma_rmw(qdma, REG_TX_CPU_IDX(qid), TX_RING_CPU_IDX_MASK,
			FIELD_PREP(TX_RING_CPU_IDX_MASK, index));

	for (i = 0; i < 100; i++) {
		dma_unmap_unaligned(virt_to_phys(desc), sizeof(*desc),
				    DMA_FROM_DEVICE);
		if (desc->ctrl & QDMA_DESC_DONE_MASK)
			break;

		udelay(1);
	}

	/* Return error if for some reason the descriptor never ACK */
	if (!(desc->ctrl & QDMA_DESC_DONE_MASK))
		return -EAGAIN;

	q->head = index;
	airoha_qdma_rmw(qdma, REG_IRQ_CLEAR_LEN(0),
			IRQ_CLEAR_LEN_MASK, 1);

	return 0;
}

static int airoha_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_qdma_desc *desc;
	struct airoha_queue *q;
	u16 length;
	int qid;

	if (airoha_is_en751221(qdma->eth))
		return en751221_eth_recv(dev, packetp);

	qid = 0;
	q = &qdma->q_rx[qid];
	desc = &q->desc[q->head];

	dma_unmap_unaligned(virt_to_phys(desc), sizeof(*desc),
			    DMA_FROM_DEVICE);

	if (!(desc->ctrl & QDMA_DESC_DONE_MASK))
		return -EAGAIN;

	length = FIELD_GET(QDMA_DESC_LEN_MASK, desc->ctrl);
	dma_unmap_single(desc->addr, length,
			 DMA_FROM_DEVICE);

	*packetp = phys_to_virt(desc->addr);

	return length;
}

static int arht_eth_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct airoha_qdma *qdma = port->qdma;
	struct airoha_queue *q;
	int qid;

	if (airoha_is_en751221(qdma->eth))
		return en751221_eth_free_pkt(dev, packet);

	if (!packet)
		return 0;

	qid = 0;
	q = &qdma->q_rx[qid];

	/*
	 * Due to cpu cache issue the airoha_qdma_reset_rx_desc() function
	 * will always touch 2 descriptors placed on the same cacheline:
	 *   - if current descriptor is even, then current and next
	 *     descriptors will be touched
	 *   - if current descriptor is odd, then current and previous
	 *     descriptors will be touched
	 *
	 * Thus, to prevent possible destroying of rx queue, we should:
	 *   - do nothing in the even descriptor case,
	 *   - utilize 2 descriptors (current and previous one) in the
	 *     odd descriptor case.
	 *
	 * WARNING: Observations shows that PKTBUFSRX must be even and
	 *          larger than 7 for reliable driver operations.
	 */
	if (q->head & 0x01) {
		airoha_qdma_reset_rx_desc(q, q->head - 1);
		airoha_qdma_reset_rx_desc(q, q->head);

		airoha_qdma_rmw(qdma, REG_RX_CPU_IDX(qid), RX_RING_CPU_IDX_MASK,
				FIELD_PREP(RX_RING_CPU_IDX_MASK, q->head));
	}

	q->head = (q->head + 1) % q->ndesc;

	return 0;
}

static int arht_eth_write_hwaddr(struct udevice *dev)
{
	struct airoha_gdm_port *port = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct airoha_qdma *qdma = port->qdma;
	unsigned char *mac = pdata->enetaddr;
	u32 macaddr_lsb, macaddr_msb;

	macaddr_lsb = FIELD_PREP(SMACCR0_MAC2, mac[2]) |
		      FIELD_PREP(SMACCR0_MAC3, mac[3]) |
		      FIELD_PREP(SMACCR0_MAC4, mac[4]) |
		      FIELD_PREP(SMACCR0_MAC5, mac[5]);
	macaddr_msb = FIELD_PREP(SMACCR1_MAC1, mac[1]) |
		      FIELD_PREP(SMACCR1_MAC0, mac[0]);

	if (airoha_is_en751221(qdma->eth)) {
		airoha_fe_wr(qdma->eth, REG_GDM_MAC_LSB(port->id), macaddr_lsb);
		airoha_fe_wr(qdma->eth, REG_GDM_MAC_MSB(port->id), macaddr_msb);
	}

	/* Set MAC for Switch */
	airoha_switch_wr(qdma->eth, SWITCH_SMACCR0, macaddr_lsb);
	airoha_switch_wr(qdma->eth, SWITCH_SMACCR1, macaddr_msb);

	return 0;
}

static int airoha_eth_bind(struct udevice *dev)
{
	const struct airoha_eth_soc_data *data;

	data = (const void *)dev_get_driver_data(dev);

	/*
	 * Force probe on Airoha ARM SoCs since the parent is a misc device
	 * responsible for registering the child GDM Ethernet devices.  Do not
	 * probe EN751221 here: DM_FLAG_PROBE_AFTER_BIND is handled by
	 * initr_dm_devices() before serial_initialize(), which makes an early
	 * QDMA/switch failure look like a silent hang.  The EN751221 board
	 * probes this parent from board_late_init(), immediately before net init.
	 */
	if (!data || !data->econet)
		dev_or_flags(dev, DM_FLAG_PROBE_AFTER_BIND);

	return 0;
}

static const struct airoha_eth_soc_data en7523_data = {
	.version = 0x7523,
	.xsi_rsts_names = en7523_xsi_rsts_names,
	.num_xsi_rsts = ARRAY_SIZE(en7523_xsi_rsts_names),
	.switch_compatible = "airoha,en7523-switch",
};

static const struct airoha_eth_soc_data en751221_data = {
	.version = 0x7512,
	.econet = true,
	.switch_compatible = "mediatek,mt7530",
};

static const struct airoha_eth_soc_data en7581_data = {
	.version = 0x7581,
	.xsi_rsts_names = en7581_xsi_rsts_names,
	.num_xsi_rsts = ARRAY_SIZE(en7581_xsi_rsts_names),
	.switch_compatible = "airoha,en7581-switch",
};

static const struct airoha_eth_soc_data an7583_data = {
	.xsi_rsts_names = an7583_xsi_rsts_names,
	.num_xsi_rsts = ARRAY_SIZE(an7583_xsi_rsts_names),
	.switch_compatible = "airoha,an7583-switch",
};

static const struct udevice_id airoha_eth_ids[] = {
	{ .compatible = "econet,en751221-eth",
	  .data = (ulong)&en751221_data,
	},
	{ .compatible = "airoha,en7523-eth",
	  .data = (ulong)&en7523_data,
	},
	{ .compatible = "airoha,en7581-eth",
	  .data = (ulong)&en7581_data,
	},
	{ .compatible = "airoha,an7583-eth",
	  .data = (ulong)&an7583_data,
	},
	{ }
};

static const struct eth_ops airoha_eth_ops = {
	.start = airoha_eth_init,
	.stop = airoha_eth_stop,
	.send = airoha_eth_send,
	.recv = airoha_eth_recv,
	.free_pkt = arht_eth_free_pkt,
	.write_hwaddr = arht_eth_write_hwaddr,
};

U_BOOT_DRIVER(airoha_eth_port) = {
	.name = "airoha-eth-port",
	.id = UCLASS_ETH,
	.of_to_plat = airoha_eth_port_of_to_plat,
	.probe = airoha_eth_port_probe,
	.ops = &airoha_eth_ops,
	.priv_auto = sizeof(struct airoha_gdm_port),
	.plat_auto = sizeof(struct eth_pdata),
};

U_BOOT_DRIVER(airoha_eth) = {
	.name = "airoha-eth",
	.id = UCLASS_MISC,
	.of_match = airoha_eth_ids,
	.probe = airoha_eth_probe,
	.bind = airoha_eth_bind,
	.priv_auto = sizeof(struct airoha_eth),
};

#if IS_ENABLED(CONFIG_CMDLINE)
/*
 * gphy：EN7528 内置 GPHY 的试验钩子（GS2107 docs/35 N45 的区分实验：复现 tcboot 跳转前的复位、比较各种设法的建链用时）。命令之间 U-Boot 不收发；用 netconsole 时先把 stdout 换成 serial，免得命令自己的输出在链路断着时去启动网口。
 */
/* PHY 9–12 对应交换芯片口 1–4；口的 PMSR 给出协商结果（bit0 链路、bit1 全双工、[3:2] 速率 0/1/2 = 10/100/1000） */
static void en7528_gphy_dump(struct airoha_eth *eth, struct udevice *mdio)
{
	char buf[480];
	int addr, page, n = 0;
	u32 poll = en7528_poll_pause(eth);

	for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++) {
		page = en7528_gphy_rd(mdio, addr, EN7528_GPHY_PAGE);
		en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
		en7528_gphy_rd(mdio, addr, MII_BMSR);	/* 链路位是锁存低：第二次读才是当前状态 */
		n += snprintf(buf + n, sizeof(buf) - n,
			      "%s%d:id=%04x%04x,pg=%04x,bmcr=%04x,bmsr=%04x,c1000=%04x,s1000=%04x,pmsr=%02x",
			      n ? " " : "", addr,
			      en7528_gphy_rd(mdio, addr, MII_PHYSID1) & 0xffff,
			      en7528_gphy_rd(mdio, addr, MII_PHYSID2) & 0xffff,
			      page & 0xffff,
			      en7528_gphy_rd(mdio, addr, MII_BMCR) & 0xffff,
			      en7528_gphy_rd(mdio, addr, MII_BMSR) & 0xffff,
			      en7528_gphy_rd(mdio, addr, MII_CTRL1000) & 0xffff,
			      en7528_gphy_rd(mdio, addr, MII_STAT1000) & 0xffff,
			      airoha_switch_rr(eth, SWITCH_PMSR(addr - 8)) & 0xff);
		if (addr == EN7528_GPHY_CAL)
			n += snprintf(buf + n, sizeof(buf) - n, ",rext=%04x/%04x",
				      en7528_mmd_rd(mdio, addr, EN7528_MMD_VEND1, 0x0e0) & 0xffff,
				      en7528_mmd_rd(mdio, addr, EN7528_MMD_VEND2, 0x115) & 0xffff);
		if (page >= 0)
			en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, page);
	}
	en7528_poll_resume(eth, poll);
	printf("%s\n", buf);
	env_set("gphyregs", buf);
}

/*
 * GSW 复位脉冲（SCU 0x1fb00834 bit23）。quick 照 tcboot 跳转前那次（0x87fdfaf4：置位即清，之后约 1 ms 定时器等待、不查就绪位）；hold 照原厂内核 macReset（保持 1 ms，释放后等 1 ms 再轮询 0x1fb5800c bit17）。tcboot 同时脉冲的 FE（bit21）与 QDMA1（bit1）这里不碰：它们复位 U-Boot 正在用的收发通道，与 GPHY 无关。
 */
static void en7528_gsw_pulse(struct airoha_eth *eth, bool hold)
{
	void __iomem *rst = (void __iomem *)EN751221_RESET_CONTROL_B1;
	u32 val;

	__raw_writel(__raw_readl(rst) | EN751221_RST_GSW, rst);
	if (hold)
		udelay(1000);
	__raw_writel(__raw_readl(rst) & ~EN751221_RST_GSW, rst);
	if (!hold) {
		mdelay(1);
		return;
	}
	udelay(1000);	/* 原厂释放后先等 1 ms 再读就绪位（eth.ko 0x1c5c–0x1c74） */
	if (read_poll_timeout(airoha_switch_rr, val, val & EN7528_SWITCH_READY_BIT,
			      100, 5 * USEC_PER_MSEC, eth, EN7528_SWITCH_READY))
		printf("gphy: switch not ready 5 ms after the reset\n");
}

static int do_gphy(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	struct airoha_eth *eth;
	struct udevice *dev, *mdio;
	char buf[96];
	int flags = 0, i;

	if (argc < 2)
		return CMD_RET_USAGE;
	if (uclass_get_device_by_driver(UCLASS_MISC, DM_DRIVER_GET(airoha_eth), &dev))
		return CMD_RET_FAILURE;
	eth = dev_get_priv(dev);
	mdio = eth->switch_mdio_dev;
	if (!airoha_is_en751221(eth) || !mdio || !device_active(mdio)) {
		printf("gphy: no econet switch MDIO (probe the network device first)\n");
		return CMD_RET_FAILURE;
	}
	if (!strcmp(argv[1], "dump") && argc == 2) {
		en7528_gphy_dump(eth, mdio);
		return CMD_RET_SUCCESS;
	}
	if (!strcmp(argv[1], "reset") && argc == 3 &&
	    (!strcmp(argv[2], "quick") || !strcmp(argv[2], "hold"))) {
		/*
		 * 先停网口，并把“上一个网络协议”记成非 netconsole：netconsole 输出过之后网口留在只改状态的半停，下一次 net_loop 不调驱动的 start（net/net.c 的 eth_is_on_demand_init），复位后会直接在断着的链路上收发；
		 * 这样之后第一次用网（网络命令，或 stdout 含 nc 时的下一行输出）照开机第一次那样重新启动网口、经过链路等待。
		 */
		eth_halt();
#if !IS_ENABLED(CONFIG_NET_LWIP)
		/* 上一个协议只有传统网络栈有；lwIP 栈每次都按需启动网口（net-lwip.h 的 eth_is_on_demand_init 恒为真） */
		eth_set_last_protocol(BOOTP);
#endif
		en7528_gsw_pulse(eth, !strcmp(argv[2], "hold"));
		/* 复位是故意让链路失效：上一次等链路超时的记号作废，之后的 start 照常等（否则一轮超时会让后面每一轮都立刻 -ENOLINK） */
		eth->link_wait_timedout = 0;
		eth->link_required_timedout = false;
		/* 复位清掉了交换芯片的设置（MFC、PMCR、转发矩阵、PHY 轮询），重做一遍 */
		return airoha_switch_init(dev, eth) ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}
	if (!strcmp(argv[1], "setup") && argc >= 3) {
		for (i = 2; i < argc; i++) {
			if (!strcmp(argv[i], "cal"))
				flags |= EN7528_GPHY_SETUP_CAL;
			else if (!strcmp(argv[i], "rext"))
				flags |= EN7528_GPHY_SETUP_REXT;
			else if (!strcmp(argv[i], "adv100"))
				flags |= EN7528_GPHY_SETUP_ADV100;
			else
				return CMD_RET_USAGE;
		}
		en7528_gphy_apply(eth, mdio, en7528_gphy_ports(mdio), flags, buf, sizeof(buf));
		printf("gphy setup: %s\n", buf);
		env_set("gphysetup", buf);
		if (flags & EN7528_GPHY_SETUP_CAL)
			printf("gphy cal: %s\n", env_get("gphycal") ?: "");
		return CMD_RET_SUCCESS;
	}
	return CMD_RET_USAGE;
}

U_BOOT_CMD(gphy, 5, 0, do_gphy, "EN7528 internal GPHY test hooks",
	   "dump - print PHY 9-12 id/page/BMCR/BMSR/CTRL1000/STAT1000, switch port PMSR and the PHY 9 Rext trim (also into env gphyregs)\n"
	   "gphy reset quick|hold - stop the network device, pulse the switch (GSW) reset, quick like tcboot before it jumps to U-Boot, hold like the vendor kernel, then redo the switch setup; the next use of the network (a network command, or the next line of output when stdout includes nc) restarts the device and waits for the link\n"
	   "gphy setup [cal] [rext] [adv100] - in this order: cal = vendor tcPhyInit on PHY 9-12 (BMCR reset, config table, autoneg on, Rext/R45/TX offset/TX amp/RX offset calibration; per-PHY codes into env gphycal, includes rext), Rext trim on PHY 9, advertise only 10/100 and restart autoneg (env gphysetup)");
#endif
