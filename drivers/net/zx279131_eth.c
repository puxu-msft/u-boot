// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 的以太网：包处理器（PP）、交换（SW）的四个 LAN 口（SMAC0–3）与各口的 GEPHY（MDIO 地址 0x0a–0x0d），绑控制 DT 的 zte,zx279131-netfabric 节点。
 *
 * 照原厂 U-Boot 逐写移植（build/vendor-kernel/u-boot.bin，运行地址 = 0x87fff800 + 文件偏移；结构与证据见 devices/openwrt/zte-f7610m 的 docs/09-UBOOT-NET.md §1–§2）。每一处寄存器写入旁注原厂的运行地址（括号里是文件偏移，或写入指令的地址），寄存器语义多数没有原厂文档，只按原厂的值与先后照写：
 *   原厂开机即做的 GEPHY 侧初始化 0x88026920（0x27120）→ 第一次 eth_init 的 pon_init 0x88009f78（0xa778）→ 每次 eth_init 的逐口处理 0x8800c258（0xca58）；
 *   收包 0x8800b818（0xc018）、发包 0x8800bc40（0xc440）、halt 0x8800b728（0xbf28）。
 *
 * 与原厂不同的地方（各自在代码旁注明）：
 *   - 原厂里没有上限的轮询（SW + 0x28294 + 4n 的就绪位）加上限，原厂本来就有上限的（RED 就绪 20 次、SQMG 就绪 5 次、BMU 4 次、描述符释放 30 次）照原厂的次数；超时一律报出是哪一处并让 start/send 失败，原厂不看 RED、SQMG 超时的返回值（docs/09 §6 的 U12、U13）。
 *   - GEPHY 侧的三笔 SoC 寄存器写入（TOPCRM+0x4c 置 bit15–23、LSP1CRPM+0x04、PON_REG0+0xc0 即 0x10e000c0，三个块的基址取控制 DT 的 zte,topcrm、zte,lsp1crpm、zte,pon-reg0）读出与目标值不同才写并打印，原厂无条件写；IDO 配置的 bin 取控制 DT 各 PHY 节点的 zte,gephy-ido-bin，不碰 eFuse 控制器（原厂每个 PHY 写一次 eFuse 0x14f0d000 = 1 再读 0x14f0d21c 的 bit25:24）。
 *   - start 在逐口处理之前清 GEPHY 的 BMCR.PDOWN（原厂自动启动在 bootcmd 之前把四个 PHY 掉电，0x88026890，docs/09 §1.5），只在置着时写。
 *   - 发包先向 BMU 要缓冲、要到了才占用 TX 描述符：原厂先占描述符再要缓冲（0x8800bcd8 起），要不到时写指针已前进、门铃没敲，软件与硬件的环位置从此错开；寄存器写入的先后两者相同。
 *   - 链路等待（“必须有链路”模式与超时记忆）按内容取自 GS2107 的 airoha_eth（en751221_wait_link），原厂不等链路；见 zx279131_eth_wait_link()。
 *   - 收到的帧交还之前写回并失效它所在的缓存行：U-Boot 回 ping 时在收包缓冲里原地改帧，脏行若在硬件复用这块缓冲之后才被逐出，会盖掉新写进来的数据；原厂不做这一步。
 *   - PP 被复位过（netfabric quiesce 命令，复位计数变了）之后的下一次 start 从 pon_init 重新配置，软件侧的 TX 写指针随之归零；原厂只在第一次 eth_init 配置一次。
 *   - 原厂 halt 由 net_loop 在每次 eth_init 之前调（0x880394e0），v2026.10 的 eth_halt 只停已在运行的设备：start 在 pon_init 之前自己调一次 halt，写入序列与原厂提示符下第一次 ping 相同（PP 与交换的时钟位先置上，才碰 RST_SW）。
 * 交给 OS 前的停机只在 board_quiesce_devices()（arch/arm/mach-zx279/zx279131/netfabric.c）做：驱动不设 DM_FLAG_ACTIVE_DMA/DM_FLAG_OS_PREPARE、没有 remove；停机之后 start/send/recv 不再碰硬件（zx279131_netfabric_handed_over()）。不用 PHYLIB：链路、速率与双工读 GEPHY 的厂商寄存器 0x1a，四个 PHY 经 MDIO uclass 直接读写，不让通用 PHY 驱动去 phy_connect 它们（genphy 的 config 会软复位 BMCR，冲掉 IDO 配置）。
 *
 * DMA 区照原厂布局写死在低端 DRAM [0x80000000, 0x80a80000)（docs/09 §2.1），控制 DT 的 memory-region 必须正好是这一段（LMB 据此不让 tftp 往里写），否则 probe 失败。
 */

#include <console.h>
#include <cpu_func.h>
#include <dm.h>
#include <env.h>
#include <miiphy.h>
#include <net.h>
#include <stdio.h>
#include <time.h>
#include <vsprintf.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/mii.h>
#include <linux/string.h>
#include <mach/zx279131-netfabric.h>

#define ZX_PORTS		4
#define ZX_RXQS			8

/* TOPCRM（控制 DT 的 zte,topcrm） */
#define ZX_TOPCRM_CLK		0x4c
#define ZX_TOPCRM_GEPHY_BITS	0x00ff8000	/* bit15–23，0x88026948 */
#define ZX_TOPCRM_PP_BITS	0x00007e00	/* bit9–14，0x88009fa8、0x8800b740 */

/* GEPHY 侧初始化里各写一个字的两个块（控制 DT 的 zte,lsp1crpm、zte,pon-reg0），原厂 0x8802697c、0x880269a4。0x10e00000 在原厂 DT 里是 pon@10e00000 的 reg 第一段，块名原厂件里没有，按段叫 pon_reg0 */
#define ZX_LSP1CRPM_GEPHY	0x04
#define ZX_LSP1CRPM_GEPHY_VAL	0x0000981b
#define ZX_PON_REG0_GEPHY	0xc0
#define ZX_PON_REG0_GEPHY_VAL	0x32d40200

/* GEPHY 寄存器 */
#define ZX_GEPHY_IDO_ADDR	0x10
#define ZX_GEPHY_IDO_DATA	0x11
#define ZX_GEPHY_STATUS		0x1a		/* bit6 链路，bit9:8 速率，bit7 全双工 */
#define ZX_GEPHY_STATUS_LINK	BIT(6)
#define ZX_GEPHY_STATUS_MODE	0x380
#define ZX_GEPHY_PAGE		0x1e

/* PP（控制 DT reg-names "pp"） */
#define ZX_PP_MAC_HI(n)		(0x04 + 8 * (n))
#define ZX_PP_MAC_LO(n)		(0x08 + 8 * (n))
#define ZX_PP_CLA		0x4000
#define ZX_PP_RED		0xc000
#define ZX_PP_RED_READY		(ZX_PP_RED + 0x18)
#define ZX_PP_RED_SEL		(ZX_PP_RED + 0x14)
#define ZX_PP_RED_RELEASE	(ZX_PP_RED + 0x64)
#define ZX_PP_RED_RELEASE_ARG	(ZX_PP_RED + 0x68)
#define ZX_PP_BMU		0x10000
#define ZX_PP_DMA		0x18000
#define ZX_PP_DMA_DOORBELL	(ZX_PP_DMA + 0x64)
#define ZX_PP_DMA_RX_COUNT(q)	(ZX_PP_DMA + 0x100 + 4 * (q))
#define ZX_PP_FREELIST		0xe8
#define ZX_PP_JFREELIST		0xec
#define ZX_PP_RXQ_TABLE		0xf0
#define ZX_PP_POOL		0xf4
#define ZX_PP_JPOOL		0xf8
#define ZX_PP_POOL_STRIDE	0xfc

/* SW（控制 DT reg-names "sw"） */
#define ZX_SW_SMAC(n)		(0x40000 * ((n) + 1))	/* (n + 0x681) << 18，0x8800c0f8 */
#define ZX_SW_RST		0x2c0004
#define ZX_SW_SIPC		0xc000
#define ZX_SW_SPA		0x14000
#define ZX_SW_SPA_PVID(p)	(ZX_SW_SPA + 0xd0 + 4 * (p))
#define ZX_SW_BRG		0x1c000
#define ZX_SW_SQMG		0x20000
#define ZX_SW_HALF_DUPLEX	0x283f0
#define ZX_SW_PORT_READY(n)	(0x28294 + 4 * (n))
#define ZX_SW_PORT_GO(n)	(0x282a8 + 4 * (n))

/* PON（控制 DT 的 zte,pon） */
#define ZX_PON_WORK_MODE	0x18

/* DMA 区（原厂布局，docs/09 §2.1） */
#define ZX_DMA_AREA		0x80000000UL
#define ZX_DMA_AREA_SIZE	0x00a80000UL
#define ZX_POOL			0x80000000U
#define ZX_JPOOL		0x80400000U
#define ZX_FREELIST		0x80800000U
#define ZX_JFREELIST		0x80808000U
#define ZX_FREELIST_END		0x80810000U
#define ZX_RXQ_BASE		0x80a00000U
#define ZX_RXQ_STRIDE		0x10000U
#define ZX_TX_UP_RING		0x80a10000U
#define ZX_TX_RING		0x80a18000U
#define ZX_BUFS			2048
#define ZX_JBUFS		512
#define ZX_BUF_SHIFT		11
#define ZX_BUF_HEAD		0x10
#define ZX_BUF_DATA_MAX		((1 << ZX_BUF_SHIFT) - ZX_BUF_HEAD)
#define ZX_RX_DESCS		4096
#define ZX_RX_DESC_SIZE		16
#define ZX_TX_DESCS		512
#define ZX_TX_DESC_SIZE		32

/* 轮询上限：原厂有上限的照原厂次数，原厂无上限的另定 */
#define ZX_RED_POLLS		20	/* 0x8800b3e4 */
#define ZX_SQMG_POLLS		5	/* 0x8800bfe8 */
#define ZX_BMU_POLLS		4	/* 0x8800b248、0x8800b2a8 */
#define ZX_RELEASE_POLLS	30	/* 0x8800b320 */
#define ZX_PORT_READY_POLLS	1000	/* 每次 1 ms；原厂 0x8800c208 无上限 */
#define ZX_SQMG_QUEUES		80
#define ZX_LINK_POLL_MS		10

struct zx279131_eth_priv {
	void __iomem *pp, *sw, *rst, *pon, *topcrm, *lsp1crpm, *pon_reg0;
	ofnode mdio_node;
	struct udevice *mdio;
	u8 phy[ZX_PORTS];
	u8 ido_bin[ZX_PORTS];
	u16 port_mode[ZX_PORTS];	/* 原厂 0x88064540：已配口的 0x1a & 0x380，0xffff 表示没配过 */
	u16 rx_rd[ZX_RXQS];		/* 原厂 0x88064488 + 16q 的读指针 */
	u16 tx_wr;			/* 原厂 0x88064524 */
	u32 bmu_credit;			/* 原厂 0x88064460 */
	int rx_q, rx_bp;		/* 已交给网络层、待 free_pkt 释放的帧：描述符里的队列号与缓冲号；rx_bp < 0 表示没有 */
	unsigned int resets;		/* 配置完成时的 netfabric 复位计数 */
	bool gephy_ready, hw_ready;
	bool link_required_timedout;	/* “必须有链路”模式上次等满上限也没有链路；看到任一口有链路前，start 不再等 */
	bool refused_reported;
};

/* GEPHY 的 IDO 配置（0x88026920，逐 PHY 的 MDIO 写入，前 12 笔在原厂读 eFuse 之前，0x880269ac–0x88026a90；中间一笔按 bin，0x88026ab4/0x88026bb8；后 14 笔 0x88026ac8–0x88026b98） */
static const u16 zx_gephy_ido_head[][2] = {
	{ ZX_GEPHY_IDO_ADDR, 0x8001 }, { ZX_GEPHY_IDO_DATA, 0x0000 },
	{ ZX_GEPHY_IDO_ADDR, 0xb407 }, { ZX_GEPHY_IDO_DATA, 0x001f },
	{ ZX_GEPHY_IDO_ADDR, 0xb409 }, { ZX_GEPHY_IDO_DATA, 0x0006 },
	{ ZX_GEPHY_IDO_ADDR, 0xb406 }, { ZX_GEPHY_IDO_DATA, 0x001f },
	{ ZX_GEPHY_IDO_ADDR, 0xb404 }, { ZX_GEPHY_IDO_DATA, 0x0018 },
	{ ZX_GEPHY_IDO_ADDR, 0xb640 },
	{ ZX_GEPHY_IDO_ADDR, 0xb640 },	/* 原厂读完 eFuse 后又写一遍同一个地址（0x88026a90） */
};

static const u16 zx_gephy_ido_tail[][2] = {
	{ ZX_GEPHY_IDO_ADDR, 0xb651 }, { ZX_GEPHY_IDO_DATA, 0x0004 },
	{ ZX_GEPHY_IDO_ADDR, 0xb410 }, { ZX_GEPHY_IDO_DATA, 0x0007 },
	{ ZX_GEPHY_IDO_ADDR, 0xb644 }, { ZX_GEPHY_IDO_DATA, 0x0002 },
	{ ZX_GEPHY_IDO_ADDR, 0xbc01 }, { ZX_GEPHY_IDO_DATA, 0x0001 },
	{ ZX_GEPHY_IDO_ADDR, 0xbc02 }, { ZX_GEPHY_IDO_DATA, 0x0001 },
	{ ZX_GEPHY_IDO_ADDR, 0xbc03 }, { ZX_GEPHY_IDO_DATA, 0x0001 },
	{ ZX_GEPHY_IDO_ADDR, 0xbc04 }, { ZX_GEPHY_IDO_DATA, 0x0001 },
};

/* BRG 的 16 笔写入（0x8800be80，SW + 0x1c000 起，按原厂先后） */
static const u32 zx_brg_writes[][2] = {
	{ 0x004, 0x002003ff }, { 0x340, 0x555557ff }, { 0x344, 0x0000001e }, { 0x380, 0x0000031f },
	{ 0x63c, 0xaaaaaaaa }, { 0x1c0, 0x000003ff }, { 0x1c4, 0x00055555 }, { 0x188, 0x000bf874 },
	{ 0x2c0, 0xffffffff }, { 0x300, 0x00ffffff }, { 0x304, 0x0000001e }, { 0x3e0, 0x0000001e },
	{ 0x3e4, 0x0000001e }, { 0x014, 0x01000000 }, { 0x01c, 0x00078001 }, { 0x008, 0x00260000 },
};

/* SPA 写 PVID 的端口表（原厂 0x88040448，文件 0x40c48）。原厂循环的第一轮用的是寄存器初值 0、不读表头，于是写的是 0,1,2,3,4,5,6,0,0：端口 0 写了三次，这里照写。真机上端口 4、5 的 PVID 写 1 读回 0，原因未定；原厂同样写 1（反汇编 0x8800bf7c–0x8800bfc8，docs/09 §8.4.1 C 组），这里照写 */
static const s8 zx_spa_ports[] = { 0, 1, 2, 3, 4, -1, 5, 6, 0, 0 };

static bool zx_down(struct zx279131_eth_priv *priv)
{
	return zx279131_netfabric_handed_over() || !priv->hw_ready || priv->resets != zx279131_netfabric_resets();
}

static void zx_write_if_differs(struct udevice *dev, unsigned long addr, u32 clr, u32 set)
{
	u32 old = readl((void __iomem *)addr);
	u32 val = (old & ~clr) | set;

	if (val == old)
		return;
	writel(val, (void __iomem *)addr);
	dev_info(dev, "%08lx: %08x -> %08x\n", addr, old, val);
}

static int zx_mdio_read(struct zx279131_eth_priv *priv, int phy, int reg)
{
	return dm_mdio_read(priv->mdio, phy, MDIO_DEVAD_NONE, reg);
}

static int zx_mdio_write(struct zx279131_eth_priv *priv, int phy, int reg, u16 val)
{
	return dm_mdio_write(priv->mdio, phy, MDIO_DEVAD_NONE, reg, val);
}

/* 原厂开机即做的 GEPHY 侧初始化 0x88026920（0x27120） */
static int zx_gephy_init(struct udevice *dev, struct zx279131_eth_priv *priv)
{
	int n, i, ret;

	zx_write_if_differs(dev, (unsigned long)priv->topcrm + ZX_TOPCRM_CLK, 0, ZX_TOPCRM_GEPHY_BITS);	/* 0x88026950 */
	mdelay(2);											/* 0x88026968 */
	zx_write_if_differs(dev, (unsigned long)priv->lsp1crpm + ZX_LSP1CRPM_GEPHY, ~0U, ZX_LSP1CRPM_GEPHY_VAL);	/* 0x8802697c */
	mdelay(2);											/* 0x88026980 */
	zx_write_if_differs(dev, (unsigned long)priv->pon_reg0 + ZX_PON_REG0_GEPHY, ~0U, ZX_PON_REG0_GEPHY_VAL);	/* 0x880269a4 */
	mdelay(2);											/* 0x880269a8 */
	for (n = 0; n < ZX_PORTS; n++) {
		for (i = 0; i < ARRAY_SIZE(zx_gephy_ido_head); i++) {
			ret = zx_mdio_write(priv, priv->phy[n], zx_gephy_ido_head[i][0], zx_gephy_ido_head[i][1]);
			if (ret)
				return ret;
		}
		/* 0x88026a98：bin 为 1 或 2 写 0x1c，否则 0x18 */
		ret = zx_mdio_write(priv, priv->phy[n], ZX_GEPHY_IDO_DATA,
				    priv->ido_bin[n] == 1 || priv->ido_bin[n] == 2 ? 0x1c : 0x18);
		if (ret)
			return ret;
		for (i = 0; i < ARRAY_SIZE(zx_gephy_ido_tail); i++) {
			ret = zx_mdio_write(priv, priv->phy[n], zx_gephy_ido_tail[i][0], zx_gephy_ido_tail[i][1]);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* 等就绪位 bit0 为 1，最多 polls 次（原厂 RED 与 SQMG 的写法：先读，没好就计数再读，读满即超时，读之间不延时） */
static int zx_wait_ready(void __iomem *reg, int polls)
{
	while (polls--)
		if (readl(reg) & BIT(0))
			return 0;
	return -ETIMEDOUT;
}

/* RED 0x8800b3a0：队列 0–7 各一组，再一组 0x01800008 */
static int zx_red_init(struct udevice *dev, struct zx279131_eth_priv *priv)
{
	void __iomem *red = priv->pp + ZX_PP_RED;
	u32 q;

	for (q = 0; q <= ZX_RXQS; q++) {
		if (zx_wait_ready(priv->pp + ZX_PP_RED_READY, ZX_RED_POLLS)) {	/* 0x8800b3e8、0x8800b41c */
			dev_err(dev, "RED ram %u: ready bit (pp+0xc018 bit0) not set after %d reads\n", q, ZX_RED_POLLS);
			return -ETIMEDOUT;
		}
		writel(q < ZX_RXQS ? q : 0x01800008, priv->pp + ZX_PP_RED_SEL);	/* 0x8800b3f0、0x8800b448 */
		writel(0, red + 0x28);						/* 0x8800b3f8、0x8800b454 */
		writel(0, red + 0x24);						/* 0x8800b400、0x8800b460 */
		writel(0, red + 0x20);						/* 0x8800b404、0x8800b468 */
		writel(0x00800400, red + 0x1c);					/* 0x8800b408、0x8800b470 */
	}
	return 0;
}

/* DMA 0x8800b510 */
static void zx_dma_init(struct zx279131_eth_priv *priv)
{
	void __iomem *dma = priv->pp + ZX_PP_DMA;

	writel(0x003f6564, dma);		/* 0x8800b52c，原厂读回打印 */
	readl(dma);
	writel(ZX_TX_UP_RING, dma + 0x50);	/* 0x8800b560 */
	writel(ZX_TX_RING, dma + 0x60);		/* 0x8800b56c */
	writel(0x00200020, dma + 0x3c);		/* 0x8800b574 */
}

/* CLA 0x8800b600 */
static void zx_cla_init(struct zx279131_eth_priv *priv)
{
	void __iomem *cla = priv->pp + ZX_PP_CLA;

	writel(0x00033092, cla + 0x48);		/* 0x8800b628 */
	writel(2, cla + 0x4c);			/* 0x8800b630 */
	writel(0, cla + 0x50);			/* 0x8800b638 */
	writel(1, cla + 0x8c);			/* 0x8800b640 */
}

/* BMU 0x8800b0a8：空闲表填 16 位大端的缓冲号，写回 DRAM 后再把各基址交给 PP */
static void zx_bmu_init(struct zx279131_eth_priv *priv)
{
	void __iomem *bmu = priv->pp + ZX_PP_BMU;
	__be16 *list;
	int i;

	writel(0, bmu);				/* 0x8800b0d4 */
	writel(0x0104c040, bmu + 0x04);		/* 0x8800b0dc */
	writel(0x0104c040, bmu + 0x08);		/* 0x8800b0e8 */
	writel(0x3f, bmu + 0x58);		/* 0x8800b0f0 */
	writel(0xf, bmu + 0x5c);		/* 0x8800b120 */
	list = (__be16 *)(uintptr_t)ZX_FREELIST;	/* 0x8800b13c */
	for (i = 0; i < ZX_BUFS; i++)
		list[i] = cpu_to_be16(i);
	list = (__be16 *)(uintptr_t)ZX_JFREELIST;	/* 0x8800b15c */
	for (i = 0; i < ZX_JBUFS; i++)
		list[i] = cpu_to_be16(i);
	flush_dcache_range(ZX_FREELIST, ZX_FREELIST_END);	/* 0x8800b178 */
	priv->bmu_credit = 0;				/* 0x8800b194 */
	writel(ZX_POOL, priv->pp + ZX_PP_POOL);			/* 0x8800b19c */
	writel(ZX_JPOOL, priv->pp + ZX_PP_JPOOL);		/* 0x8800b1a4 */
	writel(ZX_FREELIST, priv->pp + ZX_PP_FREELIST);		/* 0x8800b1c4 */
	writel(ZX_JFREELIST, priv->pp + ZX_PP_JFREELIST);	/* 0x8800b1dc */
	writel(0x08000800, priv->pp + ZX_PP_POOL_STRIDE);	/* 0x8800b1e4 */
	writel(0x08000000, bmu + 0x48);			/* 0x8800b1ec */
	writel(0x02000000, bmu + 0x4c);			/* 0x8800b1f4 */
	writel(0, bmu + 0x14);				/* 0x8800b200 */
}

/* PP MAC 槽 n（0x88009e38）：+0x04+8n = mac[2..5]，+0x08+8n = mac[0..1] */
static void zx_mac_slot(struct zx279131_eth_priv *priv, int n, const u8 *mac)
{
	writel(mac[2] << 24 | mac[3] << 16 | mac[4] << 8 | mac[5], priv->pp + ZX_PP_MAC_HI(n));	/* 0x88009e8c */
	writel(mac[0] << 8 | mac[1], priv->pp + ZX_PP_MAC_LO(n));				/* 0x88009ea0 */
}

/* PP 初始化 0x8800b590：RED → DMA → CLA → BMU → BMU 使能 → RX 队列表 → MAC 槽 0 与软件侧的环状态（0x8800bd50） */
static int zx_pp_init(struct udevice *dev, struct zx279131_eth_priv *priv, const u8 *mac)
{
	int ret, q;

	ret = zx_red_init(dev, priv);
	if (ret)
		return ret;
	zx_dma_init(priv);
	zx_cla_init(priv);
	zx_bmu_init(priv);
	writel(1, priv->pp + ZX_PP_BMU);			/* 0x8800b228 */
	writel(ZX_RXQ_BASE, priv->pp + ZX_PP_RXQ_TABLE);	/* 0x8800b5c0 */
	zx_mac_slot(priv, 0, mac);				/* 0x8800bd64 */
	for (q = 0; q < ZX_RXQS; q++)				/* 0x8800bd7c */
		priv->rx_rd[q] = 0;
	priv->tx_wr = 0;
	priv->rx_bp = -1;
	return 0;
}

/* SQMG 0x8800c068：队列 0–79 各一组，最后两笔 0x400 */
static int zx_sqmg_init(struct udevice *dev, struct zx279131_eth_priv *priv)
{
	void __iomem *sqmg = priv->sw + ZX_SW_SQMG;
	u32 q;

	for (q = 0; q < ZX_SQMG_QUEUES; q++) {
		if (zx_wait_ready(sqmg + 0x18, ZX_SQMG_POLLS)) {	/* 0x8800bff0 */
			dev_err(dev, "SQMG queue %u: ready bit (sw+0x20018 bit0) not set after %d reads\n", q, ZX_SQMG_POLLS);
			return -ETIMEDOUT;
		}
		writel(q | 0x800000, sqmg + 0x14);	/* 0x8800c018 */
		writel(0, sqmg + 0x24);			/* 0x8800c028 */
		writel(0, sqmg + 0x20);			/* 0x8800c030 */
		writel(0x80, sqmg + 0x1c);		/* 0x8800c038 */
	}
	writel(0x400, sqmg + 0x44);			/* 0x8800c0e0 */
	writel(0x400, sqmg + 0x40);			/* 0x8800c0e4 */
	return 0;
}

/* 交换初始化 0x8800c5b8：SPA → BRG → SQMG → SIPC → 全局 → SW+0x230、+0x48 */
static int zx_switch_init(struct udevice *dev, struct zx279131_eth_priv *priv)
{
	int i, ret;

	writel(~0U, priv->sw + ZX_SW_SPA);		/* 0x8800bf80 */
	writel(~0U, priv->sw + ZX_SW_SPA + 0x4);	/* 0x8800bf88 */
	writel(~0U, priv->sw + ZX_SW_SPA + 0x8);	/* 0x8800bf90 */
	for (i = 0; i < ARRAY_SIZE(zx_spa_ports); i++)	/* 0x8800bfc0 */
		if (zx_spa_ports[i] >= 0)
			writel(1, priv->sw + ZX_SW_SPA_PVID(zx_spa_ports[i]));
	for (i = 0; i < ARRAY_SIZE(zx_brg_writes); i++)	/* 0x8800bea8–0x8800bf58 */
		writel(zx_brg_writes[i][1], priv->sw + ZX_SW_BRG + zx_brg_writes[i][0]);
	ret = zx_sqmg_init(dev, priv);
	if (ret)
		return ret;
	writel(0x20000031, priv->sw + ZX_SW_SIPC);	/* 0x8800c5b0 */
	for (i = 0; i < 4; i++)				/* 0x8800c58c：bit25:23 置 001 */
		writel((readl(priv->sw + 0x60 + 4 * i) & 0xfc7fffff) | 0x800000, priv->sw + 0x60 + 4 * i);
	for (i = 0; i < ZX_PORTS; i++)			/* 0x8800c580 */
		priv->port_mode[i] = 0xffff;
	writel(0x800, priv->sw + 0x230);		/* 0x8800c5ec */
	writel(0, priv->sw + 0x48);			/* 0x8800c5f0 */
	return 0;
}

/* halt 0x8800b728（0xbf28）：TOPCRM+0x4c 置 bit9–14、udelay(100)、四个 SMAC 清收包位（0x8800c540）；BMU、DMA 与 RX 环照旧开着 */
static void zx_halt(struct zx279131_eth_priv *priv)
{
	int n;

	setbits_le32(priv->topcrm + ZX_TOPCRM_CLK, ZX_TOPCRM_PP_BITS);	/* 0x8800b744 */
	udelay(100);							/* 0x8800b748 */
	for (n = 0; n < ZX_PORTS; n++)
		clrbits_le32(priv->sw + ZX_SW_SMAC(n), BIT(0));		/* 0x8800c554 */
}

/* 第一次 eth_init 的 pon_init 0x88009f78（0xa778）；原厂只做一次，这里在 PP 被复位过之后再做一次 */
static int zx_pon_init(struct udevice *dev, struct zx279131_eth_priv *priv, const u8 *mac)
{
	int ret;

	zx279131_netfabric_reset((uintptr_t)priv->sw, (uintptr_t)priv->rst);	/* pon_reset(-1)，0x88009f94 */
	setbits_le32(priv->topcrm + ZX_TOPCRM_CLK, ZX_TOPCRM_PP_BITS);		/* 0x88009fac */
	mdelay(2);								/* 0x88009fb0 */
	writel(~0U, priv->sw + 0x08);						/* 0x88009fc8 */
	writel(~0U, priv->sw + 0x0c);						/* 0x88009fcc */
	ret = zx_pp_init(dev, priv, mac);					/* 0x88009eb8 */
	if (ret)
		return ret;
	ret = zx_switch_init(dev, priv);					/* 0x88009ebc */
	if (ret)
		return ret;
	writel(0, priv->pon + ZX_PON_WORK_MODE);				/* 0x88009fe8，原厂读回打印 */
	readl(priv->pon + ZX_PON_WORK_MODE);
	udelay(1000);								/* 0x88009ff8 */
	return 0;
}

/* 速率与双工 0x8800c0f0（0xc8f0）：speed 0/1/2 = 10/100/1000M */
static int zx_port_speed(struct udevice *dev, struct zx279131_eth_priv *priv, int n, int speed, bool duplex)
{
	void __iomem *smac = priv->sw + ZX_SW_SMAC(n);
	u32 v = readl(smac);
	int i;

	if (speed == 2)
		v &= ~BIT(15);
	else if (speed == 1)
		v |= BIT(15) | BIT(14);
	else
		v = (v & ~BIT(14)) | BIT(15);
	if (duplex)
		v |= BIT(13);
	else
		v &= ~BIT(13);
	writel(v, smac);						/* 0x8800c140 */
	if (duplex)
		clrbits_le32(priv->sw + ZX_SW_HALF_DUPLEX, BIT(n));	/* 0x8800c238 */
	else
		setbits_le32(priv->sw + ZX_SW_HALF_DUPLEX, BIT(n));	/* 0x8800c160 */
	/* 0x8800c180：原厂每 1 ms 读一次、没有上限 */
	for (i = 0; !(readl(priv->sw + ZX_SW_PORT_READY(n)) & BIT(0)); i++) {
		if (i >= ZX_PORT_READY_POLLS) {
			dev_err(dev, "mac %d: sw+0x%x bit0 not set after %d ms\n", n, ZX_SW_PORT_READY(n), ZX_PORT_READY_POLLS);
			return -ETIMEDOUT;
		}
		udelay(1000);
	}
	udelay(1000);							/* 0x8800c190 */
	writel(1, priv->sw + ZX_SW_PORT_GO(n));				/* 0x8800c19c */
	return 0;
}

/*
 * 逐口处理 0x8800c258（0xca58）：读 GEPHY 0x1a 判链路，有链路的口按速率与双工配 SMAC 并打开收发（之前配过、模式没变的只打开）。
 * 返回 1 这个口开着，0 没有链路（口不动），负值是 MDIO 或就绪位超时。
 */
static int zx_port_update(struct udevice *dev, struct zx279131_eth_priv *priv, int n)
{
	static const char * const speeds[] = { "10M", "100M", "1000M" };
	void __iomem *smac = priv->sw + ZX_SW_SMAC(n);
	int phy = priv->phy[n];
	int page, st, ret, speed;
	u32 rst, code;
	bool duplex;

	/* 0x8800c388–0x8800c3c8：0x1e 存起来、写 0，读两遍 0x1a（用第二遍），0x1e 写回 */
	page = zx_mdio_read(priv, phy, ZX_GEPHY_PAGE);
	if (page < 0)
		return page;
	ret = zx_mdio_write(priv, phy, ZX_GEPHY_PAGE, 0);
	if (ret)
		return ret;
	st = zx_mdio_read(priv, phy, ZX_GEPHY_STATUS);
	if (st >= 0)
		st = zx_mdio_read(priv, phy, ZX_GEPHY_STATUS);
	ret = zx_mdio_write(priv, phy, ZX_GEPHY_PAGE, page);
	if (st < 0)
		return st;
	if (ret)
		return ret;
	if (!(st & ZX_GEPHY_STATUS_LINK))		/* 0x8800c3d0 */
		return 0;
	st &= ZX_GEPHY_STATUS_MODE;
	if (priv->port_mode[n] == st) {			/* 0x8800c3ec → 0x8800c528 */
		setbits_le32(smac, 3);
		return 1;
	}
	/* 0x8800c3f0–0x8800c4f8：bit9:7 为 2–3 是 100M、4–5 是 1000M，其余（含 6、7）按 10M；全双工只认 1、3、5 */
	code = st >> 7;
	speed = code == 2 || code == 3 ? 1 : code == 4 || code == 5 ? 2 : 0;
	duplex = code == 1 || code == 3 || code == 5;
	printf("%s: mac %d phy status changed: %s %s-duplex\n", dev->name, n, speeds[speed], duplex ? "full" : "half");
	/* 0x8800c2c0–0x8800c2dc：这个口的 RST_SW 位清 0、400 µs、置回 */
	rst = readl(priv->sw + ZX_SW_RST);
	writel(rst & ~BIT(n), priv->sw + ZX_SW_RST);
	udelay(400);
	writel(rst | BIT(n), priv->sw + ZX_SW_RST);
	writel(0x0070e203, smac);			/* 0x8800c300 */
	writel(0x80000001, smac + 0x08);		/* 0x8800c308 */
	ret = zx_port_speed(dev, priv, n, speed, duplex);
	if (ret)
		return ret;
	setbits_le32(smac, 3);				/* 0x8800c31c：bit0 收、bit1 发 */
	priv->port_mode[n] = st;			/* 0x8800c330 */
	return 1;
}

/* 四个口各做一遍逐口处理（原厂 eth_init 0x8800b700–0x8800b718），*up 返回开着的口的位图 */
static int zx_ports_update(struct udevice *dev, struct zx279131_eth_priv *priv, u32 *up)
{
	int n, ret;

	*up = 0;
	for (n = 0; n < ZX_PORTS; n++) {
		ret = zx_port_update(dev, priv, n);
		if (ret < 0)
			return ret;
		if (ret)
			*up |= BIT(n);
	}
	return 0;
}

/*
 * 把链路等待的毫秒数写进 ethlinkwaitms，与现值逐字相同时不写：env_set() 每次都让环境序号加一，netconsole 见序号变了就重读设置、清掉缓存的对端 MAC，每次 start 都写的话，每条非 NETCONS 的网络命令（按需 start 网卡）之后 nc 的下一个输出都要先 ARP；这里去掉的只是本驱动多余的写，成功的 tftp、dhcp 自己也写环境（cmd/net.c 的 netboot_update_env() 等），之后照旧要 ARP。写法同 net/arp.c 的 arp_publish_timeout()。
 * 没有轮询过（第一遍就有链路、或不要求链路）时调用方给 0，不给这一遍逐口处理的用时：这一遍的用时随 start 的种类变，给它的话相邻两次 start 的值多半不同，“相同时不写”挡不住——有链路的口要按速率与双工配置时（PP 初始化后的第一次 start、口的模式变了）含单口复位脉冲 400 µs、就绪位按 1 ms 的轮询与放行前的 1 ms，真机读到 5–6 ms（captures/20261205-uboot-onsite 下 0051 首版及之前各轮的 net.ping；docs/09 §6 U12），口已配过、模式没变的 start 只有四口的 MDIO 读写，不到 1 ms（docs/09 §4.7）。等满过、还没见到链路的后续 start 不调它（见 zx279131_eth_wait_link()）。
 */
static void zx_publish_link_wait(ulong ms)
{
	const char *val = simple_itoa(ms);
	const char *cur = env_get("ethlinkwaitms");

	if (!cur || strcmp(cur, val))
		env_set("ethlinkwaitms", val);
}

/*
 * 链路等待，按内容取自 GS2107 的 airoha_eth（en751221_wait_link，devices/openwrt/cmcc-gs2107 的 local/0047 一族），只保留“必须有链路”模式；原厂不等链路，开机后马上 ping 时第一次 eth_init 链路还没起来、不开口，第一次 ping 因此落空；pon_reset 与 GEPHY 的 IDO 重写都不打断已建立的链路（真机实测，docs/09 §8.4.1 B 组与 §6 U3）。
 * 先照原厂对四个口各做一遍逐口处理。环境变量 ethlinkrequired 为真（y、1、t）时，没有一个口有链路就每 ZX_LINK_POLL_MS 毫秒再做一遍，直到某个口起来，上限 phy_aneg_timeout（缺省 CONFIG_PHY_ANEG_TIMEOUT），Ctrl-C 可中断（返回 -EINTR，同 net_loop 自己被打断时）；到上限仍没有链路就返回 -ENOLINK，start 失败、tftpboot 立即失败（eth_init 把 start 的错误码交回 net_loop），网络启动探测据此跳过网络一级。等满上限超时过一次之后、看到任一口有链路之前，后续 start 只做一遍、不再等满（stdout 或 stdin 含 nc 时，start 返回 -ENOLINK 之后网卡不在 active，每个输出经 nc_send_packet()、每次输入轮询经 nc_stdio_tstc() 的 net_loop(NETCONS)，都由 eth_init() 再进一次 start；提示符下每轮查键、命令里每次 ctrlc() 都是一次输入轮询，没有这个记忆的话每次都要等满上限。start 期间的打印不会这样重入：eth_init() 在 in_init_halt 置着时返回 -EBUSY，上游 ef9d4da6c92）；Ctrl-C 打断的那次不记；PP 重新初始化时这个记忆清掉。不设 ethlinkrequired 时与原厂相同，只做一遍、不等。
 * 判过链路的 start 把为等链路花的毫秒数（从进 start 的链路处理起算，轮询过才算，第一遍就有链路、不必等时是 0）写进运行期变量 ethlinkwaitms（只在内存里），供网络取到的启动脚本打出来；与现值相同时不写，见 zx_publish_link_wait()。等满过、还没见到链路时后续 start 只做一遍就返回，不改它，读到的仍是那次等满的用时。
 */
static int zx279131_eth_wait_link(struct udevice *dev, struct zx279131_eth_priv *priv)
{
	bool required = env_get_yesno("ethlinkrequired") == 1;
	ulong timeout = env_get_ulong("phy_aneg_timeout", 10, CONFIG_PHY_ANEG_TIMEOUT);
	ulong start = get_timer(0), elapsed;
	bool interrupted = false, polled = false;
	u32 up;
	int ret;

	for (;;) {
		ret = zx_ports_update(dev, priv, &up);
		if (ret)
			return ret;
		if (up)
			priv->link_required_timedout = false;
		if (up || !required || priv->link_required_timedout)
			break;
		if (get_timer(start) > timeout)
			break;
		if (ctrlc()) {
			interrupted = true;
			break;
		}
		mdelay(ZX_LINK_POLL_MS);
		polled = true;
	}
	elapsed = get_timer(start);
	if (!up && required && priv->link_required_timedout)
		return -ENOLINK;	/* 等满过、还没见到链路：上次已报过，这次只做了一遍、没有判出新的等待，ethlinkwaitms 不改 */
	zx_publish_link_wait(polled ? elapsed : 0);
	if (up || !required)
		return 0;
	if (interrupted) {
		/* Ctrl-C 打断的不算等满：不记超时，下次 start 照样等到上限；返回 -EINTR，同 net_loop 自己被打断时 */
		printf("%s: no link on any port after %lu ms (interrupted)\n", dev->name, elapsed);
		return -EINTR;
	}
	printf("%s: no link on any port after %lu ms\n", dev->name, elapsed);
	priv->link_required_timedout = true;
	return -ENOLINK;
}

/* 清 GEPHY 的 BMCR.PDOWN（原厂 bootcmd 之前置上，0x88026890），只在置着时写 */
static int zx_gephy_power_up(struct udevice *dev, struct zx279131_eth_priv *priv)
{
	int n, bmcr, ret;

	for (n = 0; n < ZX_PORTS; n++) {
		bmcr = zx_mdio_read(priv, priv->phy[n], MII_BMCR);
		if (bmcr < 0)
			return bmcr;
		if (!(bmcr & BMCR_PDOWN))
			continue;
		ret = zx_mdio_write(priv, priv->phy[n], MII_BMCR, bmcr & ~BMCR_PDOWN);
		if (ret)
			return ret;
		printf("%s: phy 0x%x was powered down, powering up\n", dev->name, priv->phy[n]);
	}
	return 0;
}

static int zx279131_eth_start(struct udevice *dev)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	int ret;

	if (zx279131_netfabric_handed_over()) {
		if (!priv->refused_reported)
			printf("%s: netfabric stopped for the OS handover, not starting\n", dev->name);
		priv->refused_reported = true;
		return -ENETDOWN;
	}
	if (!priv->mdio) {
		ret = uclass_get_device_by_ofnode(UCLASS_MDIO, priv->mdio_node, &priv->mdio);
		if (ret) {
			dev_err(dev, "MDIO bus %s: %d\n", ofnode_get_name(priv->mdio_node), ret);
			return ret;
		}
	}
	if (!priv->gephy_ready) {
		ret = zx_gephy_init(dev, priv);
		if (ret)
			return ret;
		priv->gephy_ready = true;
	}
	if (!priv->hw_ready || priv->resets != zx279131_netfabric_resets()) {
		priv->hw_ready = false;
		priv->link_required_timedout = false;
		/*
		 * 原厂 net_loop 在每次 eth_init 之前先 eth_halt（0x880394e0 → dev->halt），第一次 pon_init 碰 RST_SW 时 PP 与交换的 bit9–14 已由 halt 置上、等过 100 µs。
		 * 这几位没置时（原厂提示符下 TOPCRM+0x4c=0x01ff81ff）读 RST_SW 0x1a2c0004 会让 CPU 卡在总线上（docs/09 §1.3）；v2026.10 的 eth_halt 只停已在运行的设备，第一次 start 之前不调 stop，所以这里自己先做一遍。
		 */
		zx_halt(priv);
		ret = zx_pon_init(dev, priv, pdata->enetaddr);
		if (ret)
			return ret;
		priv->resets = zx279131_netfabric_resets();
		priv->hw_ready = true;
	}
	ret = zx_gephy_power_up(dev, priv);
	if (ret)
		return ret;
	return zx279131_eth_wait_link(dev, priv);
}

/* 向 BMU 要一个缓冲 0x8800b230：返回缓冲号或 -EAGAIN */
static int zx_bmu_alloc(struct zx279131_eth_priv *priv)
{
	void __iomem *bmu = priv->pp + ZX_PP_BMU;
	u32 v;
	int i;

	if (readl(bmu + 0x14))			/* 0x8800b238：上一笔还没完 */
		return -EAGAIN;
	writel(1, bmu + 0x14);			/* 0x8800b24c */
	for (i = 0; i < ZX_BMU_POLLS; i++)	/* 0x8800b250 */
		if (!readl(bmu + 0x14))
			break;
	if (i == ZX_BMU_POLLS)
		return -EAGAIN;
	v = readl(bmu + 0x0c);			/* 0x8800b280 */
	if (!(v & BIT(31)))
		return -EAGAIN;
	writel(0, bmu + 0x14);			/* 0x8800b28c */
	return v & 0xffff;
}

/* 把缓冲还给 BMU 0x8800b298：本地信用用完时读 BMU+0xdc 的 bit8:3 补，最多读 4 次 */
static int zx_bmu_free(struct zx279131_eth_priv *priv, u32 bp)
{
	void __iomem *bmu = priv->pp + ZX_PP_BMU;
	int i;

	for (i = 0; !priv->bmu_credit; i++) {
		if (i == ZX_BMU_POLLS)
			return -EAGAIN;
		priv->bmu_credit = (readl(bmu + 0xdc) >> 3) & 0x3f;	/* 0x8800b2bc */
	}
	priv->bmu_credit--;
	writel(bp & 0xffff, bmu + 0x10);	/* 0x8800b2fc */
	return 0;
}

/* 释放 RX 描述符 0x8800b308：等 RED+0x64 bit0 为 0（最多 30 次），写参数再写 1；收包时 a = 0、b = 1 */
static int zx_rx_release(struct zx279131_eth_priv *priv, u32 q)
{
	int i;

	for (i = 0; readl(priv->pp + ZX_PP_RED_RELEASE) & BIT(0); i++)	/* 0x8800b328 */
		if (i + 1 == ZX_RELEASE_POLLS)
			return -EBUSY;
	writel(1 << 4 | q, priv->pp + ZX_PP_RED_RELEASE_ARG);		/* 0x8800b34c */
	writel(1, priv->pp + ZX_PP_RED_RELEASE);			/* 0x8800b350 */
	return 0;
}

/* 发包 0x8800bc40 + 0x8800bb00：整条重写 TX 描述符，帧拷进 BMU 缓冲 +0x10 处，写回帧与描述符后敲门铃；不等完成，发完的缓冲由硬件还给 BMU（docs/09 §2.3） */
static int zx279131_eth_send(struct udevice *dev, void *packet, int length)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);
	u32 *desc;
	void *frame;
	int bp;

	if (zx_down(priv))
		return -ENETDOWN;
	if (length > ZX_BUF_DATA_MAX)
		return -EMSGSIZE;
	bp = zx_bmu_alloc(priv);
	if (bp < 0)
		return bp;
	if (bp >= ZX_BUFS) {				/* 0x8800bb28 */
		dev_err(dev, "send: BMU gave buffer %d, outside the %d-buffer pool\n", bp, ZX_BUFS);
		return -EIO;
	}
	desc = (u32 *)(uintptr_t)(ZX_TX_RING + priv->tx_wr * ZX_TX_DESC_SIZE);
	priv->tx_wr = (priv->tx_wr + 1) % ZX_TX_DESCS;	/* 0x8800bcd0 */
	frame = (void *)(uintptr_t)(ZX_POOL + (bp << ZX_BUF_SHIFT) + ZX_BUF_HEAD);
	memcpy(frame, packet, length);			/* 0x8800bb54 */
	/* 0x8800bcfc–0x8800bd14 的常量，再由 0x8800bb58–0x8800bb84 填缓冲号（word2 高半）、长度（word3 bit28:15）与数据偏移 0x10（word3 bit14:9） */
	desc[0] = 0x8000;
	desc[1] = 0x80000000;
	desc[2] = bp << 16;
	desc[3] = 0x20000001 | length << 15 | ZX_BUF_HEAD << 9;
	desc[4] = 1;
	desc[5] = 0;
	desc[6] = 4;
	desc[7] = 0;
	flush_dcache_range((ulong)frame, (ulong)frame + length);		/* 0x8800bb94 */
	flush_dcache_range((ulong)desc, (ulong)desc + ZX_TX_DESC_SIZE);		/* 0x8800b4ec */
	writel(1, priv->pp + ZX_PP_DMA_DOORBELL);				/* 0x8800b500 */
	return 0;
}

/* 收包 0x8800b818：从队列 7 到 0 看待收数，取一个描述符交给网络层；描述符与缓冲在 free_pkt 里释放（原厂在交给网络层之后的同一处做） */
static int zx279131_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);
	int q, count;
	u32 *desc, w2, bp, len;
	void *frame;

	if (zx_down(priv))
		return -ENETDOWN;
	for (q = ZX_RXQS - 1; q >= 0; q--) {
		for (count = readl(priv->pp + ZX_PP_DMA_RX_COUNT(q)) & 0xffff; count > 0; count--) {	/* 0x8800b868 */
			desc = (u32 *)(uintptr_t)(ZX_RXQ_BASE + q * ZX_RXQ_STRIDE + priv->rx_rd[q] * ZX_RX_DESC_SIZE);
			priv->rx_rd[q] = (priv->rx_rd[q] + 1) % ZX_RX_DESCS;			/* 0x8800b8ec */
			invalidate_dcache_range((ulong)desc, (ulong)desc + ZX_RX_DESC_SIZE);	/* 0x8800b8fc */
			w2 = desc[2];
			bp = (w2 >> 2) & 0xffff;
			len = w2 >> 18;
			if (bp >= ZX_BUFS || len > ZX_BUF_DATA_MAX) {
				/* 0x8800ba40：原厂只查缓冲号（报 invalid bp），用循环的队列号释放描述符、不还缓冲 */
				dev_err(dev, "recv: queue %d descriptor has buffer %u length %u, dropped\n", q, bp, len);
				if (bp >= ZX_BUFS) {
					zx_rx_release(priv, q);
					continue;
				}
				zx_rx_release(priv, desc[0] >> 29);
				zx_bmu_free(priv, bp);
				continue;
			}
			frame = (void *)(uintptr_t)(ZX_POOL + (bp << ZX_BUF_SHIFT) + ZX_BUF_HEAD);
			invalidate_dcache_range((ulong)frame, (ulong)frame + len);	/* 0x8800b938 */
			priv->rx_q = desc[0] >> 29;					/* 0x8800b8b0 */
			priv->rx_bp = bp;
			*packetp = frame;
			return len;
		}
	}
	return -EAGAIN;
}

static int zx279131_eth_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);
	int bp = priv->rx_bp, ret;

	if (bp < 0)
		return 0;
	priv->rx_bp = -1;
	if (zx_down(priv))
		return 0;
	flush_dcache_range((ulong)packet, (ulong)packet + length);
	ret = zx_rx_release(priv, priv->rx_q);		/* 0x8800b9ac */
	if (ret)
		dev_err(dev, "recv: descriptor release (pp+0xc064 bit0) busy after %d reads\n", ZX_RELEASE_POLLS);
	if (zx_bmu_free(priv, bp)) {			/* 0x8800b9c0 */
		dev_err(dev, "recv: BMU took no buffer back (no credit after %d reads)\n", ZX_BMU_POLLS);
		return -EAGAIN;
	}
	return ret;
}

/* 原厂 halt，见 zx_halt()；下次 start 只重开口 */
static void zx279131_eth_stop(struct udevice *dev)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);

	if (!zx_down(priv))
		zx_halt(priv);
}

/* 初始化之后才写 MAC 槽 0；初始化之前 eth_initialize 也会调它，那时只记在 pdata 里，start 配置 PP 时写 */
static int zx279131_eth_write_hwaddr(struct udevice *dev)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);

	if (!zx_down(priv))
		zx_mac_slot(priv, 0, pdata->enetaddr);
	return 0;
}

static void __iomem *zx_phandle_base(struct udevice *dev, const char *prop)
{
	ofnode node = ofnode_parse_phandle(dev_ofnode(dev), prop, 0);
	fdt_addr_t addr;

	addr = ofnode_valid(node) ? ofnode_get_addr(node) : FDT_ADDR_T_NONE;
	if (addr == FDT_ADDR_T_NONE) {
		dev_err(dev, "%s: no node with a reg\n", prop);
		return NULL;
	}
	return (void __iomem *)(uintptr_t)addr;
}

/* 只解析控制 DT，不碰硬件：MDIO 总线在第一次 start 时才 probe */
static int zx279131_eth_probe(struct udevice *dev)
{
	struct zx279131_eth_priv *priv = dev_get_priv(dev);
	ofnode ports, port, phy, region;
	fdt_size_t size;
	fdt_addr_t base;
	u32 n, addr, bin;

	priv->pp = dev_read_addr_name_ptr(dev, "pp");
	priv->sw = dev_read_addr_name_ptr(dev, "sw");
	priv->rst = dev_read_addr_name_ptr(dev, "rst");
	if (!priv->pp || !priv->sw || !priv->rst) {
		dev_err(dev, "reg-names must give pp, sw and rst\n");
		return -EINVAL;
	}
	priv->topcrm = zx_phandle_base(dev, "zte,topcrm");
	priv->pon = zx_phandle_base(dev, "zte,pon");
	priv->lsp1crpm = zx_phandle_base(dev, "zte,lsp1crpm");
	priv->pon_reg0 = zx_phandle_base(dev, "zte,pon-reg0");
	if (!priv->topcrm || !priv->pon || !priv->lsp1crpm || !priv->pon_reg0)
		return -EINVAL;

	ports = dev_read_subnode(dev, "ports");
	priv->mdio_node = ofnode_null();
	for (n = 0; n < ZX_PORTS; n++)
		priv->phy[n] = 0xff;
	ofnode_for_each_subnode(port, ports) {
		if (ofnode_read_u32(port, "reg", &n) || n >= ZX_PORTS) {
			dev_err(dev, "%s: reg must be 0..%d\n", ofnode_get_name(port), ZX_PORTS - 1);
			return -EINVAL;
		}
		phy = ofnode_parse_phandle(port, "phy-handle", 0);
		if (!ofnode_valid(phy) || ofnode_read_u32(phy, "reg", &addr) || addr > 0x1f ||
		    ofnode_read_u32(phy, "zte,gephy-ido-bin", &bin) || bin > 3) {
			dev_err(dev, "port %u: phy-handle must point at a PHY node with reg and zte,gephy-ido-bin (0..3)\n", n);
			return -EINVAL;
		}
		if (!ofnode_valid(priv->mdio_node))
			priv->mdio_node = ofnode_get_parent(phy);
		else if (!ofnode_equal(priv->mdio_node, ofnode_get_parent(phy))) {
			dev_err(dev, "port %u: all PHYs must sit on one MDIO bus\n", n);
			return -EINVAL;
		}
		priv->phy[n] = addr;
		priv->ido_bin[n] = bin;
	}
	for (n = 0; n < ZX_PORTS; n++) {
		if (priv->phy[n] == 0xff) {
			dev_err(dev, "ports: port@%u missing\n", n);
			return -EINVAL;
		}
	}

	region = ofnode_parse_phandle(dev_ofnode(dev), "memory-region", 0);
	base = ofnode_valid(region) ? ofnode_get_addr_size_index(region, 0, &size) : FDT_ADDR_T_NONE;
	if (base != ZX_DMA_AREA || size != ZX_DMA_AREA_SIZE) {
		dev_err(dev, "memory-region must reserve the PP DMA area [0x%lx, 0x%lx)\n", ZX_DMA_AREA, ZX_DMA_AREA + ZX_DMA_AREA_SIZE);
		return -EINVAL;
	}
	priv->rx_bp = -1;
	return 0;
}

static const struct eth_ops zx279131_eth_ops = {
	.start		= zx279131_eth_start,
	.send		= zx279131_eth_send,
	.recv		= zx279131_eth_recv,
	.free_pkt	= zx279131_eth_free_pkt,
	.stop		= zx279131_eth_stop,
	.write_hwaddr	= zx279131_eth_write_hwaddr,
};

static const struct udevice_id zx279131_eth_ids[] = {
	{ .compatible = "zte,zx279131-netfabric" },
	{ }
};

U_BOOT_DRIVER(zx279131_eth) = {
	.name		= "zx279131_eth",
	.id		= UCLASS_ETH,
	.of_match	= zx279131_eth_ids,
	.probe		= zx279131_eth_probe,
	.ops		= &zx279131_eth_ops,
	.priv_auto	= sizeof(struct zx279131_eth_priv),
	.plat_auto	= sizeof(struct eth_pdata),
};
