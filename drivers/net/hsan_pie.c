// SPDX-License-Identifier: GPL-2.0+
/*
 * 海思 HSAN Tiangong0 PIE v300 + LSW + GEMAC + MDIO0 以太网驱动（U-Boot DM UCLASS_ETH）。
 *
 * 寄存器地址、位域与初始化序列逐项对照天邑 TEWA-7500V 原厂 U-Boot 2022.07（nand/uboota，
 * 运行基址 0x80102000）：
 * - 时钟与复位（0x80136ed8/0x80136f18、0x8013d210/0x8013d250、uboota DTB）：低有效复位，0=置位复位、1=撤除复位
 * - LSW DP / FAM / EQM（0x8013d690、0x8013d9e0、0x8013dad8）与保留队列内存 0x90000000
 * - LSW PFE IFC / OPP（0x8013d2fc、0x8013d444）
 * - MDIO0 C22（0x8013c314–0x8013c644，仅读 IEEE 标准寄存器、不软复位 Genius PHY 补丁）
 * - GEMAC0–2（0x8013ba38、0x8013bb0c，对应 LAN2–4 端口 8/9/10，PHY 地址 1/2/3）
 * - PIE v300 16 字节描述符 8 槽收发环（0x8013c9dc–0x8013d0b8）
 *
 * 差异与改进（均有依据）：
 * - 描述符与收发缓冲均从 noncached_alloc() 分配，消除 16 B 描述符共享 64 B 缓存行引发的脏行覆盖风险；
 * - probe 先脉冲复位 PIE 与 LSW，保证从原厂 U-Boot 内存试载与冷启动两条路径硬件初始态一致；
 * - free_pkt 才归还 RX 描述符 OWN 位与推进 PIE_RX_WRITE，避免上层读帧期间硬件回写覆盖；
 * - remove 挂 DM_FLAG_OS_PREPARE，在交接内核前停收发、等 TX 排空、关 GEMAC 并置位 PIE/LSW 复位。
 */

#include <console.h>
#include <cpu_func.h>
#include <dm.h>
#include <env.h>
#include <malloc.h>
#include <net.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/iopoll.h>
#include <linux/mii.h>
#include <linux/string.h>

#define HSAN_NUM_PORTS		3
#define HSAN_CPU_PORT		4
#define HSAN_FIRST_LAN_PORT	8
#define HSAN_PORT_BITMAP	(BIT(HSAN_CPU_PORT) | BIT(8) | BIT(9) | BIT(10))

/* CRG / 时钟 / 复位偏移（均核对自 TEWA-7500V uboota DTB） */
#define CRG_PIE_CLK		0x254
#define CRG_PIE_RST		0x454
#define COMM_LSW_DP_CLK1	0x810
#define ITF_PHY_CLK_SRC		0x178
#define ITF_RST_REG		0x101c
#define ITF_CLK_REG		0x1020
#define LSW_CRG_CLK		0x24
#define LSW_CRG_RST		0x28

/* MDIO0 C22 寄存器（0x14600000，原厂 0x8013c314–0x8013c480） */
#define MDIO_MODE		0x00
#define MDIO_DONE		0x20
#define MDIO_STATUS		0x2c
#define MDIO_CMD		0x30
#define MDIO_DATA		0x38
#define MDIO_BUSY_MASK		0x00070000
#define MDIO_DONE_MASK		0x00000003
#define MDIO_CMD_READ		BIT(31)
#define MDIO_CMD_WRITE		(BIT(31) | BIT(30))

/* GEMAC 寄存器（0x14300000/14380000/14400000，原厂 0x8013ba38/0x8013bb0c） */
#define MAC_MODE		0x14
#define MAC_MODE_CHANGE		0x18
#define MAC_ENABLE		0x1c
#define MAC_FULL_DUPLEX		BIT(2)

/* LSW DP / FAM / EQM / PFE 寄存器（原厂 0x8013d2fc–0x8013dd98） */
#define DP_CTRL			0x1c
#define DP_QUEUE_BASE		0x28
#define FAM_CFG_504		0x504
#define FAM_CFG_508		0x508
#define FAM_CFG_50C		0x50c
#define FAM_CFG_510		0x510
#define EQM_CMD			0x48
#define EQM_THRESH		0xa4
#define EQM_TABLE_WRITE		(BIT(31) | BIT(30))
#define EQM_TABLE_BUSY		BIT(31)
#define EQM_TABLE_ERR		BIT(29)
#define IFC_CMD			0x120
#define IFC_SRAM_BASE		0x50000
#define OPP_QUEUE_MAP		0x42800

/* PIE v300 寄存器（0x12080000，原厂 0x8013cfa0–0x8013d0b8） */
#define PIE_TX_RING		0x2000
#define PIE_TX_DEPTH		0x2004
#define PIE_TX_WRITE		0x2008
#define PIE_TX_READ		0x200c
#define PIE_RX_RING		0x3000
#define PIE_RX_DEPTH		0x3004
#define PIE_RX_WRITE		0x3008
#define PIE_RX_READ		0x300c
#define PIE_RX_CONTROL		0x3200
#define PIE_RX_TIMESTAMP	0x3204
#define PIE_RX_ACTIVE		BIT(0)
#define PIE_RX_SINGLE		BIT(1)

#define PIE_RING_ORDER		3
#define PIE_RING_COUNT		BIT(PIE_RING_ORDER)	/* 8 */
#define PIE_RING_MASK		(PIE_RING_COUNT - 1)
#define PIE_BUF_SIZE		2048
#define PIE_DESC_OWN		BIT(26)
#define PIE_TX_FLAGS		(BIT(30) | BIT(29) | BIT(26))	/* SOF | EOF | OWN = 0x64000000 */

struct hsan_pie_desc {
	u32 w0;
	u32 w1;
	u32 w2;
	u32 w3;
};

struct hsan_pie_priv {
	void __iomem *pie;
	void __iomem *dp;
	void __iomem *fam;
	void __iomem *eqm;
	void __iomem *ifc;
	void __iomem *opp;
	void __iomem *mdio0;
	void __iomem *crg;
	void __iomem *comm;
	void __iomem *itf;
	void __iomem *lsw_crg;
	void __iomem *gemac[HSAN_NUM_PORTS];
	u32 phy_addr[HSAN_NUM_PORTS];
	u32 queue_base;

	struct hsan_pie_desc *rx_desc;
	struct hsan_pie_desc *tx_desc;
	u8 *rx_buf;
	u8 *tx_buf;
	u32 rx_idx;
	u32 rx_free;
	u32 tx_idx;
	int port_up[HSAN_NUM_PORTS];
	int port_speed[HSAN_NUM_PORTS];
	int port_full[HSAN_NUM_PORTS];
	ulong last_link_check;
	bool hw_ready;
	bool need_reset;
	bool running;
};

static int hsan_mdio_read(struct hsan_pie_priv *priv, u32 phy, u32 reg)
{
	u32 val;
	int ret;

	if (phy > 31 || reg > 31)
		return -EINVAL;

	ret = readl_poll_timeout(priv->mdio0 + MDIO_STATUS, val,
				 !(val & MDIO_BUSY_MASK), 20000);
	if (ret)
		return ret;

	val = readl(priv->mdio0 + MDIO_DONE);
	if (val & MDIO_DONE_MASK)
		writel(val & MDIO_DONE_MASK, priv->mdio0 + MDIO_DONE);

	writel(MDIO_CMD_READ | ((reg & 0x1f) << 24) | ((phy & 0x1f) << 16),
	       priv->mdio0 + MDIO_CMD);

	ret = readl_poll_timeout(priv->mdio0 + MDIO_DONE, val,
				 val & MDIO_DONE_MASK, 20000);
	if (ret)
		return ret;
	writel(val & MDIO_DONE_MASK, priv->mdio0 + MDIO_DONE);

	ret = readl_poll_timeout(priv->mdio0 + MDIO_STATUS, val,
				 !(val & MDIO_BUSY_MASK), 20000);
	if (ret)
		return ret;

	return readl(priv->mdio0 + MDIO_DATA) & 0xffff;
}

static int hsan_eqm_write(struct hsan_pie_priv *priv, u32 table, u32 index,
			  const u32 words[6])
{
	static const u16 offs[6] = { 0x5c, 0x60, 0x64, 0x68, 0x70, 0x100 };
	u32 val;
	int i, ret;

	for (i = 0; i < 6; i++)
		writel(words[i], priv->eqm + offs[i]);

	writel(EQM_TABLE_WRITE | ((table & 0x7f) << 20) | (index & 0xffff),
	       priv->eqm + EQM_CMD);

	ret = readl_poll_timeout(priv->eqm + EQM_CMD, val,
				 !(val & EQM_TABLE_BUSY), 10000);
	if (ret)
		return ret;
	return (val & EQM_TABLE_ERR) ? -EIO : 0;
}

static int hsan_ifc_write(struct hsan_pie_priv *priv, u32 entry, u32 port_mask,
			  u32 lookup_word0)
{
	void __iomem *sram = priv->ifc + IFC_SRAM_BASE + entry * 0x20;
	u32 val;
	int ret;

	writel(0, priv->ifc + 0x138);
	writel(0, priv->ifc + 0x13c);
	writel(0, priv->ifc + 0x140);
	writel(port_mask << 16, priv->ifc + 0x144);
	writel(0x30800 | (entry & 0x1ff), priv->ifc + 0x148);
	writel(0, priv->ifc + 0x14c);
	writel(0, priv->ifc + 0x154);

	val = readl(priv->ifc + IFC_CMD);
	writel((val & 0x3ffffe00) | EQM_TABLE_WRITE | (entry & 0x1ff),
	       priv->ifc + IFC_CMD);

	ret = readl_poll_timeout(priv->ifc + IFC_CMD, val,
				 !(val & EQM_TABLE_BUSY), 10000);
	if (ret)
		return ret;
	if (val & EQM_TABLE_ERR)
		return -EIO;

	/* v300 查表项为两个 128-bit 半段，高字先写（原厂 0x8013d2c8/0x8013d41c） */
	writel(0, sram + 0x0c);
	writel(0, sram + 0x08);
	writel(0, sram + 0x04);
	writel(lookup_word0, sram + 0x00);
	writel(0, sram + 0x1c);
	writel(0, sram + 0x18);
	writel(0, sram + 0x14);
	writel(0, sram + 0x10);
	return 0;
}

static int hsan_init_switch_and_clks(struct hsan_pie_priv *priv)
{
	static const u32 limits[6] = { 0xffff, 0xffff, 0xffff, 0xfffff, 0xfffff, 0xfffff };
	static const u32 pools[6] = { BIT(31), 0x020003e8, 200, 0x7fffff, 0x3fff, 0x7fffff };
	static const u32 qos[6] = { 0x80808080, 0x80808080, 0x80808080, 0x80808080, 0, 0 };
	static const u32 ports[] = { HSAN_CPU_PORT, 8, 9, 10 };
	u32 row[6];
	u32 val;
	int i, j, ret;

	/* 1. 打开 PIE / GEMAC0–2 / MDIO0 / LSW 时钟 */
	setbits_le32(priv->crg + CRG_PIE_CLK, BIT(0));
	setbits_le32(priv->itf + ITF_CLK_REG, BIT(5) | BIT(6) | BIT(7) | BIT(13));
	setbits_le32(priv->lsw_crg + LSW_CRG_CLK, BIT(0) | BIT(1) | BIT(2));
	setbits_le32(priv->comm + COMM_LSW_DP_CLK1, BIT(5));

	/* 2. 脉冲复位 PIE 与 LSW（低有效：0=置位复位、1=撤除复位，核对自 0x8013d210/0x8013d250） */
	clrbits_le32(priv->crg + CRG_PIE_RST, BIT(0));
	clrbits_le32(priv->lsw_crg + LSW_CRG_RST, BIT(2) | BIT(3) | BIT(4) | BIT(5));
	udelay(20);
	setbits_le32(priv->crg + CRG_PIE_RST, BIT(0));
	setbits_le32(priv->itf + ITF_RST_REG,
		     BIT(2) | BIT(3) | BIT(4) | BIT(5) | BIT(6) | BIT(7) | BIT(14));
	setbits_le32(priv->lsw_crg + LSW_CRG_RST, BIT(2) | BIT(3) | BIT(4) | BIT(5));
	udelay(20);

	/* 3. MDIO0 时钟源（uboota DTB phy_clk_src = <0x14000178 0x10f 0x0f>）与模式 */
	clrsetbits_le32(priv->itf + ITF_PHY_CLK_SRC, 0x10f, 0x0f);
	writel(0, priv->mdio0 + MDIO_MODE);

	/* 4. LSW DP + FAM + EQM 队列基址与门限（原厂 0x8013d690） */
	setbits_le32(priv->dp + DP_CTRL, BIT(16));
	writel(priv->queue_base & 0x7fffffff, priv->dp + DP_QUEUE_BASE);
	writel(0x2000, priv->fam + FAM_CFG_504);
	writel(0, priv->fam + FAM_CFG_50C);
	val = readl(priv->fam + FAM_CFG_508) + 8128;
	writel(val, priv->eqm + EQM_THRESH);
	writel(1, priv->fam + FAM_CFG_510);

	/* 照原厂 0x8013d9e0 脉冲一次 dp_logic 复位（0=置位、1=撤除） */
	clrbits_le32(priv->lsw_crg + LSW_CRG_RST, BIT(3));
	udelay(10);
	setbits_le32(priv->lsw_crg + LSW_CRG_RST, BIT(3));
	udelay(10);

	/* 5. EQM 队列配置表（原厂 0x8013dad8） */
	ret = hsan_eqm_write(priv, 19, 0, limits);
	if (ret)
		return ret;
	ret = hsan_eqm_write(priv, 17, 0, pools);
	if (ret)
		return ret;
	for (i = 0; i < 8; i++) {
		ret = hsan_eqm_write(priv, 16, i, qos);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		u32 p = ports[i];

		memset(row, 0, sizeof(row));
		row[0] = 8 * p;
		ret = hsan_eqm_write(priv, 32, p, row);
		if (ret)
			return ret;
		for (j = 0; j < 8; j++) {
			u32 idx = 8 * p + j + 1;

			memset(row, 0, sizeof(row));
			row[0] = (0x42000 | (j << 14) | p) & 0x7e07f;
			ret = hsan_eqm_write(priv, 34, idx, row);
			if (ret)
				return ret;
			row[0] = 63U << 16;
			ret = hsan_eqm_write(priv, 35, idx, row);
			if (ret)
				return ret;
		}
	}

	/* 6. LSW PFE IFC（非 CPU 口→CPU 口 4；CPU 口 4→活跃 LAN 口）与 OPP 映射 */
	ret = hsan_ifc_write(priv, 0, 0xffff & ~BIT(HSAN_CPU_PORT), 0x00100800);
	if (ret)
		return ret;
	ret = hsan_ifc_write(priv, 1, BIT(HSAN_CPU_PORT),
			     (HSAN_PORT_BITMAP << 16) | 0x1000);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		u32 p = ports[i];

		for (j = 0; j < 8; j++)
			writel(0x100 | (8 * p + j + 1),
			       priv->opp + OPP_QUEUE_MAP + 32 * p + 4 * j);
	}
	return 0;
}

static void hsan_pie_init_rings(struct hsan_pie_priv *priv)
{
	int i;

	clrbits_le32(priv->pie + PIE_RX_CONTROL, PIE_RX_ACTIVE);
	setbits_le32(priv->pie + PIE_RX_CONTROL, PIE_RX_SINGLE);
	writel(0, priv->pie + PIE_RX_TIMESTAMP);

	memset(priv->rx_desc, 0, PIE_RING_COUNT * sizeof(*priv->rx_desc));
	memset(priv->tx_desc, 0, PIE_RING_COUNT * sizeof(*priv->tx_desc));

	for (i = 0; i < PIE_RING_COUNT; i++) {
		priv->rx_desc[i].w1 = (u32)(uintptr_t)(priv->rx_buf + i * PIE_BUF_SIZE);
		priv->rx_desc[i].w0 = PIE_DESC_OWN;
	}
	dsb();

	priv->rx_idx = 0;
	priv->rx_free = PIE_RING_COUNT - 1;
	priv->tx_idx = 0;

	writel((u32)(uintptr_t)priv->rx_desc, priv->pie + PIE_RX_RING);
	writel(PIE_RING_ORDER, priv->pie + PIE_RX_DEPTH);
	writel(priv->rx_free, priv->pie + PIE_RX_WRITE);

	writel((u32)(uintptr_t)priv->tx_desc, priv->pie + PIE_TX_RING);
	writel(PIE_RING_ORDER, priv->pie + PIE_TX_DEPTH);
	writel(0, priv->pie + PIE_TX_WRITE);
	dsb();
}

static void hsan_pie_rearm_rx(struct hsan_pie_priv *priv, u32 slot)
{
	struct hsan_pie_desc *desc = &priv->rx_desc[slot];

	desc->w1 = (u32)(uintptr_t)(priv->rx_buf + slot * PIE_BUF_SIZE);
	desc->w2 = 0;
	desc->w3 = 0;
	dsb();
	writel(PIE_DESC_OWN, &desc->w0);
	dsb();

	priv->rx_free = slot;
	priv->rx_idx = (slot + 1) & PIE_RING_MASK;
	writel((priv->rx_idx << 16) | priv->rx_free, priv->pie + PIE_RX_WRITE);
}

static int hsan_configure_linked_ports(struct hsan_pie_priv *priv, bool force)
{
	int i, up_count = 0;

	for (i = 0; i < HSAN_NUM_PORTS; i++) {
		int bmsr, bmcr, adv, lpa, c1000, s1000;
		u32 mode = 0;
		int speed = 10, full = 0, up = 0;

		/* 连读两次 BMSR 清除锁存掉链位 */
		bmsr = hsan_mdio_read(priv, priv->phy_addr[i], MII_BMSR);
		if (bmsr >= 0)
			bmsr = hsan_mdio_read(priv, priv->phy_addr[i], MII_BMSR);
		if (bmsr < 0 || !(bmsr & BMSR_LSTATUS)) {
			if (force || priv->port_up[i] != 0) {
				writel(0, priv->gemac[i] + MAC_ENABLE);
				priv->port_up[i] = 0;
				priv->port_speed[i] = 0;
				priv->port_full[i] = 0;
			}
			continue;
		}
		up = 1;

		bmcr = hsan_mdio_read(priv, priv->phy_addr[i], MII_BMCR);
		adv = hsan_mdio_read(priv, priv->phy_addr[i], MII_ADVERTISE);
		lpa = hsan_mdio_read(priv, priv->phy_addr[i], MII_LPA);
		c1000 = hsan_mdio_read(priv, priv->phy_addr[i], MII_CTRL1000);
		s1000 = hsan_mdio_read(priv, priv->phy_addr[i], MII_STAT1000);

		if (bmcr >= 0 && !(bmcr & BMCR_ANENABLE)) {
			if (bmcr & BMCR_SPEED1000)
				speed = 1000;
			else if (bmcr & BMCR_SPEED100)
				speed = 100;
			full = !!(bmcr & BMCR_FULLDPLX);
		} else if (c1000 >= 0 && s1000 >= 0 &&
			   (((c1000 & ADVERTISE_1000FULL) && (s1000 & LPA_1000FULL)) ||
			    ((c1000 & ADVERTISE_1000HALF) && (s1000 & LPA_1000HALF)))) {
			speed = 1000;
			full = !!((c1000 & ADVERTISE_1000FULL) && (s1000 & LPA_1000FULL));
		} else if (adv >= 0 && lpa >= 0) {
			u32 common = adv & lpa;

			if (common & LPA_100FULL) {
				speed = 100;
				full = 1;
			} else if (common & LPA_100HALF) {
				speed = 100;
				full = 0;
			} else if (common & LPA_10FULL) {
				speed = 10;
				full = 1;
			}
		}

		if (force || !priv->port_up[i] ||
		    priv->port_speed[i] != speed || priv->port_full[i] != full) {
			if (speed == 1000)
				mode = 2;
			else if (speed == 100)
				mode = 1;
			else
				mode = 0;
			if (full)
				mode |= MAC_FULL_DUPLEX;

			writel(1, priv->gemac[i] + MAC_MODE_CHANGE);
			writel(mode, priv->gemac[i] + MAC_MODE);
			writel(0, priv->gemac[i] + MAC_MODE_CHANGE);
			writel(1, priv->gemac[i] + MAC_ENABLE);
			priv->port_up[i] = up;
			priv->port_speed[i] = speed;
			priv->port_full[i] = full;
		}
		up_count++;
	}
	priv->last_link_check = get_timer(0);
	return up_count;
}

static int hsan_pie_start(struct udevice *dev)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);
	ulong wait_ms, deadline;
	int i, up;

	if (!priv->hw_ready || priv->need_reset) {
		int ret = hsan_init_switch_and_clks(priv);

		if (ret) {
			dev_err(dev, "LSW/PIE init failed: %d\n", ret);
			return ret;
		}
		hsan_pie_init_rings(priv);
		for (i = 0; i < HSAN_NUM_PORTS; i++) {
			priv->port_up[i] = -1;
			priv->port_speed[i] = 0;
			priv->port_full[i] = 0;
		}
		priv->hw_ready = true;
		priv->need_reset = false;
	}

	wait_ms = env_get_ulong("ethlinkwaitms", 10, 2500);
	if (wait_ms > 5000)
		wait_ms = 5000;
	deadline = get_timer(0) + wait_ms;

	for (;;) {
		up = hsan_configure_linked_ports(priv, true);
		if (up > 0)
			break;
		if (ctrlc())
			return -EINTR;
		if (get_timer(0) >= deadline) {
			dev_err(dev, "no Ethernet link on LAN2-4 within %lu ms\n", wait_ms);
			return -ENOLINK;
		}
		mdelay(20);
	}

	setbits_le32(priv->pie + PIE_RX_CONTROL, PIE_RX_ACTIVE);
	priv->running = true;
	return 0;
}

static int hsan_pie_send(struct udevice *dev, void *packet, int length)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);
	struct hsan_pie_desc *desc;
	u8 *buf;
	u32 slot, next, tx_len, val;
	int ret;

	if (!priv->running || priv->need_reset)
		return -ENETDOWN;
	if (length <= 0 || length > PIE_BUF_SIZE)
		return -EINVAL;

	slot = priv->tx_idx;
	desc = &priv->tx_desc[slot];
	ret = readl_poll_timeout(&desc->w0, val, !(val & PIE_DESC_OWN), 50000);
	if (ret) {
		priv->need_reset = true;
		priv->running = false;
		return -ETIMEDOUT;
	}

	buf = priv->tx_buf + slot * PIE_BUF_SIZE;
	tx_len = length < 60 ? 60 : (u32)length;
	memcpy(buf, packet, length);
	if (tx_len > (u32)length)
		memset(buf + length, 0, tx_len - length);

	desc->w1 = (u32)(uintptr_t)buf;
	desc->w2 = 0;
	desc->w3 = 0;
	dsb();
	desc->w0 = PIE_TX_FLAGS | (tx_len & 0xffff);
	dsb();

	next = (slot + 1) & PIE_RING_MASK;
	priv->tx_idx = next;
	writel(next, priv->pie + PIE_TX_WRITE);

	ret = readl_poll_timeout(priv->pie + PIE_TX_READ, val,
				 (val & PIE_RING_MASK) == next, 50000);
	if (ret) {
		/* 超时后标记需重置环，避免后续提交回绕误判硬件已消费 */
		priv->need_reset = true;
		priv->running = false;
		return -ETIMEDOUT;
	}
	return 0;
}

static int hsan_pie_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);
	struct hsan_pie_desc *desc;
	u32 w0, len;

	if (!priv->running || priv->need_reset)
		return -ENETDOWN;

	/* 运行态（含 netconsole）每秒限频刷新一次端口链路，支持热插拔换口 */
	if (get_timer(priv->last_link_check) >= 1000)
		hsan_configure_linked_ports(priv, false);

	desc = &priv->rx_desc[priv->rx_idx];
	w0 = readl(&desc->w0);
	if (w0 & PIE_DESC_OWN)
		return -EAGAIN;

	dsb();
	len = w0 & 0xffff;
	if (!len || len > PIE_BUF_SIZE) {
		/* 无效帧立即归还槽位并推进指针，防止接收环卡死 */
		hsan_pie_rearm_rx(priv, priv->rx_idx);
		return -EAGAIN;
	}

	*packetp = priv->rx_buf + priv->rx_idx * PIE_BUF_SIZE;
	return (int)len;
}

static int hsan_pie_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);

	hsan_pie_rearm_rx(priv, priv->rx_idx);
	return 0;
}

static void hsan_pie_stop(struct udevice *dev)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);
	u32 val;
	int i, ret;

	if (!priv->hw_ready)
		return;

	clrbits_le32(priv->pie + PIE_RX_CONTROL, PIE_RX_ACTIVE);
	ret = readl_poll_timeout(priv->pie + PIE_TX_READ, val,
				 (val & PIE_RING_MASK) == priv->tx_idx, 20000);
	if (ret)
		priv->need_reset = true;
	for (i = 0; i < HSAN_NUM_PORTS; i++) {
		writel(0, priv->gemac[i] + MAC_ENABLE);
		priv->port_up[i] = 0;
	}
	priv->running = false;
}

static int hsan_pie_write_hwaddr(struct udevice *dev)
{
	return 0;
}

static void __iomem *hsan_remap_named(struct udevice *dev, const char *name)
{
	fdt_addr_t addr = dev_read_addr_name(dev, name);

	if (addr == FDT_ADDR_T_NONE) {
		dev_err(dev, "missing reg-name '%s'\n", name);
		return NULL;
	}
	return (void __iomem *)(uintptr_t)addr;
}

static int hsan_pie_probe(struct udevice *dev)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	static const char *const mac_names[HSAN_NUM_PORTS] = { "gemac0", "gemac1", "gemac2" };
	int i;

	priv->pie = hsan_remap_named(dev, "pie");
	priv->dp = hsan_remap_named(dev, "dp");
	priv->fam = hsan_remap_named(dev, "fam");
	priv->eqm = hsan_remap_named(dev, "eqm");
	priv->ifc = hsan_remap_named(dev, "ifc");
	priv->opp = hsan_remap_named(dev, "opp");
	priv->mdio0 = hsan_remap_named(dev, "mdio0");
	priv->crg = hsan_remap_named(dev, "crg");
	priv->comm = hsan_remap_named(dev, "comm");
	priv->itf = hsan_remap_named(dev, "itf");
	priv->lsw_crg = hsan_remap_named(dev, "lsw_crg");
	if (!priv->pie || !priv->dp || !priv->fam || !priv->eqm ||
	    !priv->ifc || !priv->opp || !priv->mdio0 || !priv->crg ||
	    !priv->comm || !priv->itf || !priv->lsw_crg)
		return -EINVAL;

	for (i = 0; i < HSAN_NUM_PORTS; i++) {
		priv->gemac[i] = hsan_remap_named(dev, mac_names[i]);
		if (!priv->gemac[i])
			return -EINVAL;
		priv->phy_addr[i] = i + 1;
	}

	priv->queue_base = dev_read_u32_default(dev, "hsan,queue-base", 0x90000000);
	pdata->iobase = (phys_addr_t)(uintptr_t)priv->pie;

	priv->rx_desc = (struct hsan_pie_desc *)(uintptr_t)noncached_alloc(
		PIE_RING_COUNT * sizeof(*priv->rx_desc), 64);
	priv->tx_desc = (struct hsan_pie_desc *)(uintptr_t)noncached_alloc(
		PIE_RING_COUNT * sizeof(*priv->tx_desc), 64);
	priv->rx_buf = (u8 *)(uintptr_t)noncached_alloc(PIE_RING_COUNT * PIE_BUF_SIZE, 64);
	priv->tx_buf = (u8 *)(uintptr_t)noncached_alloc(PIE_RING_COUNT * PIE_BUF_SIZE, 64);
	if (!priv->rx_desc || !priv->tx_desc || !priv->rx_buf || !priv->tx_buf)
		return -ENOMEM;

	return 0;
}

static int hsan_pie_remove(struct udevice *dev)
{
	struct hsan_pie_priv *priv = dev_get_priv(dev);

	hsan_pie_stop(dev);
	if (priv->hw_ready) {
		/* 交接给内核前照原厂 lsw_dp/lsw_pfe remove 置位 PIE 与 LSW 复位（低有效，清零置位） */
		clrbits_le32(priv->crg + CRG_PIE_RST, BIT(0));
		clrbits_le32(priv->lsw_crg + LSW_CRG_RST,
			     BIT(2) | BIT(3) | BIT(4) | BIT(5));
		priv->hw_ready = false;
	}
	return 0;
}

static const struct eth_ops hsan_pie_ops = {
	.start		= hsan_pie_start,
	.send		= hsan_pie_send,
	.recv		= hsan_pie_recv,
	.free_pkt	= hsan_pie_free_pkt,
	.stop		= hsan_pie_stop,
	.write_hwaddr	= hsan_pie_write_hwaddr,
};

static const struct udevice_id hsan_pie_ids[] = {
	{ .compatible = "hsan,tiangong0-pie" },
	{ }
};

U_BOOT_DRIVER(hsan_pie_eth) = {
	.name		= "hsan_pie_eth",
	.id		= UCLASS_ETH,
	.of_match	= hsan_pie_ids,
	.probe		= hsan_pie_probe,
	.remove		= hsan_pie_remove,
	.ops		= &hsan_pie_ops,
	.priv_auto	= sizeof(struct hsan_pie_priv),
	.plat_auto	= sizeof(struct eth_pdata),
	.flags		= DM_FLAG_OS_PREPARE,
};
