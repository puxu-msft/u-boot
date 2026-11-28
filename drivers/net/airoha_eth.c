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
 * EN7528 内置 GPHY（交换芯片 MDIO 地址 9–12，PHY ID 0x03a29491）在 U-Boot 入口的设置，照原厂 tcboot 每次复位交换芯片之后做的那几步（tcboot-stage2 的 0x87fc0fa8 Rext、0x87fc12d0 CTRL1000 = 0；GS2107 docs/35 N45）：PHY 9 上做一次 Rext 修调，四口只通告 10/100，再重启自协商。
 * tcboot 自动启动跳进 U-Boot 之前还会打一次 GSW 复位脉冲，之后不再设 GPHY；GPHY 以复位缺省（通告千兆、没有 Rext）协商时每轮约一半机会接通、约 3.7 s 一轮，常超过网络一级等链路的上限。U-Boot 段只取启动件，百兆足够；Linux 复位交换芯片之后自己做全套配置表与校准，不受这里影响。
 * 只在 GPHY 还在缺省态（有口的 CTRL1000 通告千兆）时动手：已经设好的（如 chainload 版由现行 U-Boot 起来时）不重启自协商、不打断链路。
 * tcboot 的遗留代码把 PHY 9–11 的页寄存器（reg31）留在 0x8000；0–15 号寄存器分不分页未核实，访问前先回页 0 是保险做法，设完都留在页 0。
 * MMD 间接访问是 reg13/14 上的多次事务，期间暂停交换芯片的 PHY 自动轮询与 EEE 轮询（0x7018 的 [30:16]），免得硬件轮询的 MDIO 访问插进来；tcboot 在 Rext 之后才开轮询，原厂与我们的 Linux 都不开。
 */
#define EN7528_GPHY_FIRST		9
#define EN7528_GPHY_LAST		12
#define EN7528_GPHY_CAL			9	/* 整块 GPHY 的模拟校准引擎与 Rext 结果都在 PHY 9 上 */
#define EN7528_GPHY_ID1			0x03a2
#define EN7528_GPHY_ID2			0x9491
#define EN7528_GPHY_PAGE		0x1f
#define EN7528_MMD_VEND1		0x1e
#define EN7528_MMD_VEND2		0x1f
#define EN7528_REXT_START		0x20
#define EN7528_REXT_MAX			0x3f
#define EN7528_GPHY_SETUP_REXT		BIT(0)
#define EN7528_GPHY_SETUP_ADV100	BIT(1)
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

static int en7528_mmd_wr(struct udevice *mdio, int addr, int dev, int reg, u16 val)
{
	en7528_mmd_sel(mdio, addr, dev, reg);
	return en7528_gphy_wr(mdio, addr, MII_MMD_DATA, val);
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

/* Rext 的一次比较：PHY 9 的 0x17c 置 1，等 100 µs（原厂内核的等待；tcboot 等一个约 10 ms 的节拍），0x17b[0] 是完成位，比较结果在 0x17a[8] */
static int en7528_rext_compare(struct udevice *mdio, int *comp)
{
	int done, val;

	en7528_mmd_wr(mdio, EN7528_GPHY_CAL, EN7528_MMD_VEND1, 0x17c, 0x0001);
	udelay(100);
	done = en7528_mmd_rd(mdio, EN7528_GPHY_CAL, EN7528_MMD_VEND1, 0x17b);
	en7528_mmd_wr(mdio, EN7528_GPHY_CAL, EN7528_MMD_VEND1, 0x17c, 0x0000);
	if (done < 0)
		return done;
	if (!(done & 0x1))
		return -ETIMEDOUT;
	val = en7528_mmd_rd(mdio, EN7528_GPHY_CAL, EN7528_MMD_VEND1, 0x17a);
	if (val < 0)
		return val;
	*comp = (val >> 8) & 0x1;
	return 0;
}

/*
 * Rext 修调，比较与写回同 tcboot 0x87fc0fa8 与原厂内核 GECal_Rext（Linux 侧见 OpenWrt 内核补丁 917 的 en7528_gphy_rext）：从 0x20 起逐码写 1e.0x0e0，直到比较器翻转；成功写回 1e.0x0e0 的 [13:8] 与 [5:0]、1f.0x115（BG_RASEL = 码的 [5:3]），饱和时按 0x20 写回（即复位值），出错时 1e.0x0e0 写回原值 | 0x20。tcboot 不写 SCU 0x16c，这里也不写。
 * 前后照原厂内核的校准进入与还原（917 的 en7528_gphy_cal）：PHY 9 强制 1000 全双工、1f.0x100 = 0xc000、1e.0x145 = 0x1010、1e.0x185 = 0、1e.0x0fb = 0x0100，做完还原 BMCR、1f.0x100 与这三项。Linux 侧在 GS2107 上实测：不做这几步、每次比较等 100 µs 时 Rext 走满 31 步饱和，做了得 0x18、8 步，与原厂日志相同（captures/layout-audit-20261125/gphycal-stage-ab.log）。原厂内核把 0x185、0x0fb 留在校准值，那是接着做 R45 等几项的前提；这里只做 Rext，一并还原。
 * 返回 0（翻转结束）、1（饱和）或负的错误码，*code 是写回的码。
 */
static int en7528_gphy_rext(struct udevice *mdio, int *code)
{
	const int pa = EN7528_GPHY_CAL;
	int bmcr, r145, r185, r0fb, saved, c0, c, step, ret, st = 0;

	*code = EN7528_REXT_START;
	en7528_gphy_wr(mdio, pa, EN7528_GPHY_PAGE, 0);
	bmcr = en7528_gphy_rd(mdio, pa, MII_BMCR);
	en7528_gphy_wr(mdio, pa, MII_BMCR, BMCR_SPEED1000 | BMCR_FULLDPLX);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND2, 0x100, 0xc000);
	r145 = en7528_mmd_rd(mdio, pa, EN7528_MMD_VEND1, 0x145);
	r185 = en7528_mmd_rd(mdio, pa, EN7528_MMD_VEND1, 0x185);
	r0fb = en7528_mmd_rd(mdio, pa, EN7528_MMD_VEND1, 0x0fb);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x145, 0x1010);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x185, 0x0000);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0fb, 0x0100);

	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0db, 0x1110);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0dc, 0x0000);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0e1, 0x0000);
	saved = en7528_mmd_rd(mdio, pa, EN7528_MMD_VEND1, 0x0e0);
	ret = saved < 0 ? saved : 0;
	if (!ret) {
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0e0, *code);
		ret = en7528_rext_compare(mdio, &c0);
	}
	if (!ret) {
		step = c0 ? -1 : 1;
		for (;;) {
			*code += step;
			en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0e0, *code);
			ret = en7528_rext_compare(mdio, &c);
			if (ret || c != c0)
				break;
			if (*code == 0 || *code == EN7528_REXT_MAX) {
				*code = EN7528_REXT_START;
				st = 1;
				break;
			}
		}
	}
	if (ret) {
		*code = EN7528_REXT_START;
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0e0, (saved < 0 ? 0 : saved) | EN7528_REXT_START);
	} else {
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0e0, *code | saved);
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0e0, (*code << 8) | *code);
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND2, 0x115, (*code >> 3) & 0x7);
	}
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0db, 0x0000);

	if (r0fb >= 0)
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x0fb, r0fb);
	if (r185 >= 0)
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x185, r185);
	if (r145 >= 0)
		en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND1, 0x145, r145);
	en7528_mmd_wr(mdio, pa, EN7528_MMD_VEND2, 0x100, 0x0000);
	en7528_gphy_wr(mdio, pa, EN7528_GPHY_PAGE, 0);
	if (bmcr >= 0)
		en7528_gphy_wr(mdio, pa, MII_BMCR, bmcr);
	return ret ? ret : st;
}

/* 对 ports 里的 GPHY 做 flags 里的几步（EN7528_GPHY_SETUP_*：Rext 只在 PHY 9 上做；ADV100 是 CTRL1000 = 0 再重启自协商），把做了什么写进 buf（rext=0x.. 是翻转结束的码，sat 是饱和、按复位值写回，errN 是出错） */
static void en7528_gphy_apply(struct airoha_eth *eth, struct udevice *mdio, u32 ports, int flags, char *buf, size_t len)
{
	int addr, code, st, n;
	u32 poll;

	poll = en7528_poll_pause(eth);
	n = snprintf(buf, len, "ports=0x%x", ports);
	if ((flags & EN7528_GPHY_SETUP_REXT) && (ports & BIT(EN7528_GPHY_CAL))) {
		st = en7528_gphy_rext(mdio, &code);
		if (st < 0)
			n += snprintf(buf + n, len - n, " rext=err%d", st);
		else if (st)
			n += snprintf(buf + n, len - n, " rext=sat");
		else
			n += snprintf(buf + n, len - n, " rext=0x%02x", code);
	}
	if (flags & EN7528_GPHY_SETUP_ADV100) {
		for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++) {
			if (!(ports & BIT(addr)))
				continue;
			en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
			en7528_gphy_wr(mdio, addr, MII_CTRL1000, 0);
			en7528_gphy_wr(mdio, addr, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
		}
		snprintf(buf + n, len - n, " adv100");
	}
	for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++)
		if (ports & BIT(addr))
			en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
	en7528_poll_resume(eth, poll);
}

/* U-Boot 入口：GPHY 还在复位缺省态时照 tcboot 设好。做了什么记进运行期变量 gphysetup（只在内存里），网络启动脚本经 netconsole 打出来 */
static void en7528_gphy_init(struct airoha_eth *eth)
{
	struct udevice *mdio = eth->switch_mdio_dev;
	u32 ports;
	int addr, c1000;
	bool dflt = false;
	char buf[64];

	if (!mdio)
		return;
	ports = en7528_gphy_ports(mdio);
	if (!ports)
		return;
	for (addr = EN7528_GPHY_FIRST; addr <= EN7528_GPHY_LAST; addr++) {
		if (!(ports & BIT(addr)))
			continue;
		en7528_gphy_wr(mdio, addr, EN7528_GPHY_PAGE, 0);
		c1000 = en7528_gphy_rd(mdio, addr, MII_CTRL1000);
		if (c1000 < 0 || (c1000 & (ADVERTISE_1000FULL | ADVERTISE_1000HALF)))
			dflt = true;
	}
	if (!dflt) {
		env_set("gphysetup", "kept");
		return;
	}
	en7528_gphy_apply(eth, mdio, ports, EN7528_GPHY_SETUP_REXT | EN7528_GPHY_SETUP_ADV100, buf, sizeof(buf));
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
 * 上限与 phylib 等自协商相同（phy_aneg_timeout 环境变量，缺省 CONFIG_PHY_ANEG_TIMEOUT），Ctrl-C 可中断；超时（或被中断）的口记下来，之后的 start 不再等它，直到它的链路起来，免得协商不成的口让每次 start（含 netconsole 每次发送）都等满上限。结果只打印到串口：eth start 期间 netconsole 发不出去。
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

	if (waiting) {
		eth->link_wait_timedout |= waiting;
		printf("%s: ports 0x%x still negotiating after %lu ms%s\n",
		       dev->name, waiting, elapsed,
		       interrupted ? " (interrupted)" : "");
	} else if (waited) {
		printf("%s: link up on ports 0x%x after %lu ms\n",
		       dev->name, waited, elapsed);
	}

	if (required && !up) {
		if (!eth->link_required_timedout)
			printf("%s: no link on any port after %lu ms%s\n",
			       dev->name, elapsed,
			       interrupted ? " (interrupted)" : "");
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
	char buf[64];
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
			if (!strcmp(argv[i], "rext"))
				flags |= EN7528_GPHY_SETUP_REXT;
			else if (!strcmp(argv[i], "adv100"))
				flags |= EN7528_GPHY_SETUP_ADV100;
			else
				return CMD_RET_USAGE;
		}
		en7528_gphy_apply(eth, mdio, en7528_gphy_ports(mdio), flags, buf, sizeof(buf));
		printf("gphy setup: %s\n", buf);
		env_set("gphysetup", buf);
		return CMD_RET_SUCCESS;
	}
	return CMD_RET_USAGE;
}

U_BOOT_CMD(gphy, 4, 0, do_gphy, "EN7528 internal GPHY test hooks",
	   "dump - print PHY 9-12 id/page/BMCR/BMSR/CTRL1000/STAT1000, switch port PMSR and the PHY 9 Rext trim (also into env gphyregs)\n"
	   "gphy reset quick|hold - stop the network device, pulse the switch (GSW) reset, quick like tcboot before it jumps to U-Boot, hold like the vendor kernel, then redo the switch setup; the next use of the network (a network command, or the next line of output when stdout includes nc) restarts the device and waits for the link\n"
	   "gphy setup [rext] [adv100] - Rext trim on PHY 9 and/or advertise only 10/100 and restart autoneg (env gphysetup)");
#endif
