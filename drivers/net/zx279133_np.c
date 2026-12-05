// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279133 的网络处理器在 U-Boot 里的硬件层：照原厂 U-Boot 的引导期网口逐写移植（devices/openwrt/zte-f7615mv3 的 docs/11-UBOOT-NET.md §2；U+偏移是原厂 U-Boot 明文里的文件偏移，运行地址 = 0x9f6a6000 + 偏移）。
 *
 * 数据通路：SMAC0–3（内部 GE PHY）→ SPA → PPU 跑原厂 U-Boot 自带的 23 条引导程序（不是原厂 Linux 那份微码）→ TM → IDM 收包环 → CPU；发包写 IDM 发包环 0 的一个 32 B 描述符后敲门铃。不用中断，收包轮询 24 个收包环的待收计数。
 * 初始化（zx279133_np_init()）的先后照原厂 np_init U+0x293ac：TOPCRM 时钟位 → SIPC 收包关 → TM（BMU、QMG、RED、SSCH）→ PPU 下载 → SMAC0–3 → SDET → SPA → IDM → SIPC 收包开。
 *
 * 与原厂不同的地方（各自在代码旁注明）：
 *   - 开时钟之后、其余各步之前先静默并全局软复位 NP（zx279133_np_reset()，照本仓 Linux 驱动 zx279133-tm.c 的 zx279133_np_quiesce() 与 zx279133_np_reset_prepare()）：经原厂取件进来时原厂的 NP 还在跑（IDM 环在原厂的区里、SIPC 开着），原厂序列只对复位态成立（docs/11 §4.2）。
 *   - 原厂没有上限的轮询（SOPC 就绪）加上限；原厂有上限的照原厂次数。超时一律报出是哪一处并让 init 失败。
 *   - 原厂 SMAC 初始化之后找外置 2.5G PHY（U+0x38868）、固定睡 2.4 s，eth_init 里 np_init 之后再睡 4 s：都不做。外置 PHY 本机原厂 U-Boot 也找不到（docs/11 §2.5），2.5G 口不支持；等链路改由 DM 胶水按链路位等（AGENTS.md#network-boot-probe）。
 *   - 发包缓冲按描述符分开（512 块轮用），原厂所有描述符指同一块（U+0x328000）。
 *   - 收包一次交一帧给网络层，交还时逐帧写回空闲环、释放描述符、交还缓冲；原厂一次收完所有待收帧，按环批量释放、最后批量交还。写进硬件的累计效果相同。
 *   - IDM 区不在原厂的 gd+0x118 处，由 DT 给（docs/11 §4.3）；没有 ZX279133_NP_COHERENT 时环在不可缓存的映射里（由调用方映射），缓冲做写回与失效。
 *   - halt 只停 SMAC0–3；原厂另停 XMAC（mac 4、5）与 RGMII（mac 6），这里不碰。
 */

#include <cpu_func.h>
#include <stdio.h>
#include <asm/cache.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include "zx279133_np.h"

/* 门禁按这些偏移填状态（zx279133_np.h 的说明） */
static_assert(offsetof(struct zx279133_np, nppt) == 0x00);
static_assert(offsetof(struct zx279133_np, pps) == 0x08);
static_assert(offsetof(struct zx279133_np, topcrm) == 0x10);
static_assert(offsetof(struct zx279133_np, dma) == 0x18);
static_assert(offsetof(struct zx279133_np, flags) == 0x20);
static_assert(offsetof(struct zx279133_np, tx_port) == 0x24);

#define ZX_CHIP_ID		0x10e00280	/* 芯片 ID（原厂 U+0x2932c 等多处读它分支） */
#define ZX_CHIP_425C		0x4425c
#define ZX_CHIP_425D		0x4425d		/* F7615MV3 */

/* TOPCRM */
#define ZX_TOPCRM_NP_CLK	0x0c

/* NPPT */
#define ZX_NPPT_SMAC_SEL(n)	(0x14 + 4 * (n))	/* 原厂 U+0x268dc：(mac + 5) * 4，bit25:23 */
#define ZX_NPPT_GLOBAL_INIT	0x80			/* 全局初始化完成位（本仓 Linux 驱动 ZX279133_GLOBAL_INIT_DONE） */
#define ZX_NPPT_GLOBAL_INIT_OK	0x1fd
#define ZX_NPPT_SDET		0x2040
#define ZX_NPPT_SIPC		0x4000
#define ZX_NPPT_SPA_CMD		0x8054
#define ZX_NPPT_SPA_READY	0x8058
#define ZX_NPPT_SPA_DATA	0x805c
#define ZX_NPPT_SPA_TPID	0x8284
#define ZX_NPPT_MAC_LO		0x8300
#define ZX_NPPT_MAC_HI		0x8304
#define ZX_NPPT_C008		0xc008
#define ZX_NPPT_RED		0x20000
#define ZX_NPPT_QMG		0x24000
#define ZX_NPPT_SSCH		0x2c000
#define ZX_NPPT_SOPC_READY(n)	(0x34294 + 4 * (n))
#define ZX_NPPT_SOPC_SEND(n)	(0x342b0 + 4 * (n))
#define ZX_NPPT_343C4		0x343c4
#define ZX_NPPT_HALF_DUPLEX	0x343f0
#define ZX_NPPT_BMU		0x3c000
#define ZX_NPPT_SMAC(n)		(0x40000 * ((n) + 1))
#define ZX_NPPT_IDM		0x280000
#define ZX_NPPT_SOFT_RESET	0x2c0004	/* 低有效：bit n 单口 SMAC，bit4 SDET，bit31 PON（全局） */
#define ZX_NPPT_IDM_RESET	0x2c0010	/* bit30:25，低有效（本仓 Linux 驱动 ZX279133_CRM_IDM_RST） */
#define ZX_SOFT_RESET_SDET	BIT(4)
#define ZX_SOFT_RESET_PON	BIT(31)
#define ZX_IDM_RESET_BITS	GENMASK(30, 25)

/* IDM（NPPT + 0x280000） */
#define ZX_IDM_CTRL		0x000
#define ZX_IDM_TX_BASE		0x004
#define ZX_IDM_RX_BASE		0x008
#define ZX_IDM_DEPTH		0x00c
#define ZX_IDM_TX_DOORBELL	0x080
#define ZX_IDM_TX_DONE		0x084	/* 低 16 位：环 0 的累计发送完成数（推断：真机 TFTP 之后它与 SMAC1 发包计数同为 0x384d，docs/11 §7.3；本仓 Linux 驱动 zx279133_idm_tx_done_reg() 同此地址） */
#define ZX_IDM_RX_RELEASE	0x088
#define ZX_IDM_RX_COUNT(i)	(0x0c4 + 4 * (i))	/* 高 16 位收包环 2i+1、低 16 位收包环 2i 的待收数 */
#define ZX_IDM_BP_REFILL	0x100
#define ZX_IDM_NORM_RING	0x104
#define ZX_IDM_JUMBO_RING	0x108
#define ZX_IDM_AXI_RD		0x198
#define ZX_IDM_AXI_WR		0x19c

/* PPS */
#define ZX_PPS_CFG_READY	0x800d0
#define ZX_PPS_CFG_ADDR		0x800d4
#define ZX_PPS_CFG_DATA		0x800d8
#define ZX_PPS_INST_GROUP	0x90d00
#define ZX_PPS_INST_READY	0x90d04
#define ZX_PPS_INST_LO(k)	(0x90d0c + 8 * (k))
#define ZX_PPS_INST_HI(k)	(0x90d10 + 8 * (k))

/* SMAC */
#define ZX_SMAC_CTRL		0x00
#define ZX_SMAC_CTRL_RESET	0x00ba2203	/* 原厂 U+0x26960 */
#define ZX_SMAC_CTRL_DUPLEX	BIT(13)

#define ZX_RX_DESC_SIZE		32
#define ZX_RX_RING_DEPTH	1024
#define ZX_RX_RING_SIZE		(ZX_RX_DESC_SIZE * ZX_RX_RING_DEPTH)
#define ZX_TX_DEPTH		1024
#define ZX_TX_BUFS		512
#define ZX_TX_FRAME_OFFSET	0x80		/* 描述符 +6 的偏移，帧在缓冲里的位置（原厂 U+0x24838） */
#define ZX_RX_FRAME_OFFSET	0x40		/* IDM+0x124 写的值，原厂 recv 按缓冲 +0x40 取帧（U+0x24e90） */
#define ZX_FREE_RING_DEPTH	0x1000
#define ZX_NORM_BUFS		1024
#define ZX_JUMBO_BUFS		256

/* 轮询上限：原厂有上限的照原厂次数（每次之间不延时），原厂无上限的另定 */
#define ZX_RED_POLLS		20	/* U+0x28fa4 */
#define ZX_QMG_POLLS		400	/* U+0x291bc，每次 udelay(10) */
#define ZX_SPA_POLLS		20	/* U+0x254ac、U+0x254e4 */
#define ZX_PPU_POLLS		20	/* U+0x28d9c、U+0x28e00、U+0x28d2c */
#define ZX_RELEASE_POLL_US	1000	/* 释放寄存器忙时每 1 µs 读一次的上限；原厂 U+0x24940 只读 19 次、仍忙就不写（这里不丢：攒着下次一并释放） */
#define ZX_TX_DONE_WAIT_US	100000	/* 复用发包缓冲前等发送完成的上限 */
#define ZX_SOPC_POLLS		1000	/* 每次 1 ms；原厂 U+0x25fcc 无上限 */
#define ZX_GLOBAL_INIT_US	40000	/* Linux zx279133_np_reset_prepare() 的 40 ms */
#define ZX_AXI_IDLE_POLLS	10	/* 每次 10 ms，同 Linux zx279133_idm_wait_axi_idle() 的口径 */

/* 原厂 U-Boot 自带的 PPU 引导程序：23 条 64 位指令（U+0x947e8，每条两个字依次存；写硬件时第二个字进 INST_LO、第一个字进 INST_HI，U+0x28e7c–U+0x28e94 与 U+0x28de0–U+0x28df0），与 SR1010 原厂 U-Boot 文件偏移 0x9b540 起逐字节相同（docs/11 §1） */
static const u32 zx_ppu_prog[23][2] = {
	{ 0x00080000, 0x0408061f }, { 0x00084000, 0x0000041f }, { 0x04000004, 0x00000319 }, { 0x00180000, 0x00000007 },
	{ 0x01080002, 0x8001bfe0 }, { 0x04000000, 0x00000fd9 }, { 0x00180000, 0x00000001 }, { 0x04000008, 0x000002f8 },
	{ 0x00180000, 0x00000000 }, { 0x07000000, 0x18280523 }, { 0x07004000, 0x18300521 }, { 0x00000000, 0x00000000 },
	{ 0x05000408, 0x00000525 }, { 0x00000000, 0x00000000 }, { 0x04000000, 0x0000029b }, { 0x00180000, 0x00000000 },
	{ 0x07000000, 0x18280523 }, { 0x07004000, 0x18100523 }, { 0x01000400, 0x1e000525 }, { 0x01004e03, 0x26000528 },
	{ 0x04000000, 0x0000029b }, { 0x04000008, 0x0000011b }, { 0x00180000, 0x00000000 },
};

/* 口属性表（U+0x948a0）：bit31:21 SPA 口号、bit20 表有效、bit19:16 流号、bit15:0 入口 PC；口 1–7 进 PC 16、口 15（CPU 口）进 PC 0 */
static const u32 zx_ppu_ports[8] = {
	0x00310010, 0x00520010, 0x00730010, 0x00940010, 0x00b50010, 0x00d60010, 0x00f70010, 0x01f80000,
};

static inline void __iomem *zx_idm(struct zx279133_np *np)
{
	return np->nppt + ZX_NPPT_IDM;
}

/* 读到 bit0 为 1 为止，最多 polls 次、之间不延时（原厂 RED、SPA、PPU 的写法）；成功返回 0 */
static int zx_poll_set(void __iomem *reg, int polls)
{
	while (polls--)
		if (readl(reg) & BIT(0))
			return 0;
	return -ETIMEDOUT;
}

/* 原厂 U+0x2932c：按芯片 ID 开 NP 的时钟位 */
static void zx_np_clocks(struct zx279133_np *np)
{
	void __iomem *reg = np->topcrm + ZX_TOPCRM_NP_CLK;

	if (np->chip == ZX_CHIP_425C)
		writel(readl(reg) | 0x33, reg);					/* U+0x29360 */
	else
		writel((readl(reg) & 0xf88fff88) | 0x06700077, reg);		/* U+0x293a0 */
}

/*
 * 静默并全局软复位 NP：原厂 np_init 没有这一步（它从复位态起步），照本仓 Linux 驱动 zx279133-tm.c 的 zx279133_np_quiesce() 与 zx279133_np_reset_prepare()，只取复位本身，SIPC 的配置由后面的原厂序列写（docs/11 §4.2）。
 * 1. SIPC 收包使能清掉，等 10 ms 让已进 NP 的帧走完；2. IDM 的 CRM 复位位拉低 10 ms 再放开；3. SDET 复位拉低，PON 复位（全局）脉冲 400 µs，等全局初始化完成位，放开 SDET。
 */
int zx279133_np_reset(struct zx279133_np *np)
{
	void __iomem *rst = np->nppt + ZX_NPPT_SOFT_RESET;
	u32 v, done = 0;
	int us;

	writel(readl(np->nppt + ZX_NPPT_SIPC) & ~BIT(0), np->nppt + ZX_NPPT_SIPC);
	mdelay(10);
	v = readl(np->nppt + ZX_NPPT_IDM_RESET);
	writel(v & ~ZX_IDM_RESET_BITS, np->nppt + ZX_NPPT_IDM_RESET);
	mdelay(10);
	writel(v | ZX_IDM_RESET_BITS, np->nppt + ZX_NPPT_IDM_RESET);

	v = readl(rst) & ~ZX_SOFT_RESET_SDET;
	writel(v, rst);
	udelay(400);
	v &= ~ZX_SOFT_RESET_PON;
	writel(v, rst);
	udelay(400);
	v |= ZX_SOFT_RESET_PON;
	writel(v, rst);
	for (us = 0; us <= ZX_GLOBAL_INIT_US; us += 100) {
		done = readl(np->nppt + ZX_NPPT_GLOBAL_INIT);
		if ((done & ZX_NPPT_GLOBAL_INIT_OK) == ZX_NPPT_GLOBAL_INIT_OK)
			break;
		udelay(100);
	}
	udelay(200);
	writel(readl(rst) | ZX_SOFT_RESET_SDET, rst);
	if ((done & ZX_NPPT_GLOBAL_INIT_OK) != ZX_NPPT_GLOBAL_INIT_OK) {
		printf("zx279133-np: global init after reset not done: nppt+0x80 = %#x\n", done);
		return -ETIMEDOUT;
	}
	return 0;
}

/* RED 队列表一项（原厂 U+0x28f9c）：等 +0x18 bit0，写选择字与四个数据字 */
static int zx_red_queue(struct zx279133_np *np, u32 q, const u32 *data, u32 type)
{
	void __iomem *red = np->nppt + ZX_NPPT_RED;

	if (zx_poll_set(red + 0x18, ZX_RED_POLLS)) {
		printf("zx279133-np: red queue %u (type %u) not ready\n", q, type);
		return -ETIMEDOUT;
	}
	writel((q & 0xffff) | type << 22, red + 0x14);
	writel(data[3], red + 0x28);
	writel(data[2], red + 0x24);
	writel(data[1], red + 0x20);
	writel(data[0], red + 0x1c);
	return 0;
}

/* RED（原厂 U+0x29014） */
static int zx_red_init(struct zx279133_np *np)
{
	static const u32 zero[4];
	static const u32 cfg[4] = { 0x020000b0 };	/* U+0x290bc */
	void __iomem *red = np->nppt + ZX_NPPT_RED;
	u32 q;
	int ret;

	writel(np->chip == ZX_CHIP_425D ? 0x84 : 4, red + 0x04);	/* U+0x29050 */
	writel(0x4eff4eff, red + 0x84);
	writel(0x4eff, red + 0x88);
	for (q = 0; q < 0x191; q++) {
		ret = zx_red_queue(np, q, zero, 0);
		if (ret)
			return ret;
	}
	for (q = 0; q < 0x191; q++) {
		ret = zx_red_queue(np, q, zero, 2);
		if (ret)
			return ret;
	}
	for (q = 0x140; q < 0x178; q++) {
		ret = zx_red_queue(np, q, cfg, 2);
		if (ret)
			return ret;
	}
	ret = zx_red_queue(np, np->chip == ZX_CHIP_425D ? 0x180 : 0x178, cfg, 2);	/* U+0x29124 */
	if (ret)
		return ret;
	writel(0x1fff, red + 0x50);
	writel(0x1fff, red + 0x64);
	writel(0x1fff, red + 0x68);
	return 0;
}

/* QMG（原厂 U+0x29184） */
static int zx_qmg_init(struct zx279133_np *np)
{
	void __iomem *qmg = np->nppt + ZX_NPPT_QMG;
	u32 want = np->chip == ZX_CHIP_425C ? 0xf : 0x1f;
	int i;

	writel(0x4bb84fa0, qmg + 0x14);
	writel(0, qmg + 0x18);
	writel(np->chip == ZX_CHIP_425C ? 0x5000 : 0x50005000, qmg + 0x60);
	writel(want, qmg);
	for (i = 0; i < ZX_QMG_POLLS; i++) {
		if ((readl(qmg + 0x04) & want) == want)
			return 0;
		udelay(10);
	}
	printf("zx279133-np: qmg init not done: +0x24004 = %#x\n", readl(qmg + 0x04));
	return -ETIMEDOUT;
}

/* TM（原厂 U+0x292c4）：BMU、QMG、RED、SSCH，再清 +0x343c4；原厂 QMG 失败照样往下做 RED 与 SSCH，最后才报错，这里同样 */
static int zx_tm_init(struct zx279133_np *np)
{
	int ret;

	writel(0, np->nppt + ZX_NPPT_BMU);				/* U+0x28f90 */
	ret = zx_qmg_init(np);
	ret |= zx_red_init(np);
	writel(readl(np->nppt + ZX_NPPT_SSCH) | 0x3000, np->nppt + ZX_NPPT_SSCH);	/* U+0x292b8 */
	writel(0, np->nppt + ZX_NPPT_343C4);				/* U+0x29300 */
	return ret ? -EIO : 0;
}

/* SPA 口属性表的间接读写（原厂 U+0x25494、U+0x254e0） */
static int zx_spa_attr_read(struct zx279133_np *np, u32 port, u32 attr, u32 *val)
{
	writel(attr | 0x08000000 | port << 20, np->nppt + ZX_NPPT_SPA_CMD);
	if (zx_poll_set(np->nppt + ZX_NPPT_SPA_READY, ZX_SPA_POLLS))
		return -ETIMEDOUT;
	*val = readl(np->nppt + ZX_NPPT_SPA_DATA);
	return 0;
}

static int zx_spa_attr_write(struct zx279133_np *np, u32 port, u32 attr, u32 val)
{
	if (zx_poll_set(np->nppt + ZX_NPPT_SPA_READY, ZX_SPA_POLLS))
		return -ETIMEDOUT;
	writel(attr | port << 20, np->nppt + ZX_NPPT_SPA_CMD);
	writel(val, np->nppt + ZX_NPPT_SPA_DATA);
	return 0;
}

/* PPU 指令一组（原厂 U+0x28d80）：至多 4 条，不足 4 条的槽填 0xffffffff/0x07ffffff，写组号后等它完成 */
static int zx_ppu_inst_group(struct zx279133_np *np, u32 first, u32 count)
{
	u32 k;

	if (zx_poll_set(np->pps + ZX_PPS_INST_READY, ZX_PPU_POLLS))
		return -ETIMEDOUT;
	for (k = 0; k < count; k++) {
		writel(zx_ppu_prog[first + k][1], np->pps + ZX_PPS_INST_LO(k));
		writel(zx_ppu_prog[first + k][0], np->pps + ZX_PPS_INST_HI(k));
	}
	for (; k < 4; k++) {
		writel(0xffffffff, np->pps + ZX_PPS_INST_LO(k));
		writel(0x07ffffff, np->pps + ZX_PPS_INST_HI(k));
	}
	writel(first / 4, np->pps + ZX_PPS_INST_GROUP);
	return zx_poll_set(np->pps + ZX_PPS_INST_GROUP, ZX_PPU_POLLS);
}

/* PPU 下载（原厂 U+0x28e44）：23 条指令、8 项口属性（写口属性字 0：(原值 & 0xff000000) | 表有效 | PC << 1 | 流号 << 15，U+0x25584），再写一个配置字（U+0x28d28 的参数 0, 1, 1, 9, 1） */
static int zx_ppu_init(struct zx279133_np *np)
{
	u32 i, n, e, v;
	int ret;

	for (i = 0; i < ARRAY_SIZE(zx_ppu_prog); i += n) {
		n = min_t(u32, 4, ARRAY_SIZE(zx_ppu_prog) - i);
		ret = zx_ppu_inst_group(np, i, n);
		if (ret) {
			printf("zx279133-np: PPU instruction group %u not taken\n", i / 4);
			return ret;
		}
	}
	for (i = 0; i < ARRAY_SIZE(zx_ppu_ports); i++) {
		e = zx_ppu_ports[i];
		ret = zx_spa_attr_read(np, e >> 21, 0, &v);
		if (!ret)
			ret = zx_spa_attr_write(np, e >> 21, 0,
						(v & 0xff000000) | ((e >> 20) & 1) | (e & 0xffff) << 1 | ((e >> 16) & 0xf) << 15);
		if (ret) {
			printf("zx279133-np: PPU port attribute of SPA port %u not written\n", e >> 21);
			return ret;
		}
	}
	if (zx_poll_set(np->pps + ZX_PPS_CFG_READY, ZX_PPU_POLLS)) {
		printf("zx279133-np: PPU configuration word not ready\n");
		return -ETIMEDOUT;
	}
	writel(1 << 22 | 1 << 23 | 9 << 6 | 1, np->pps + ZX_PPS_CFG_DATA);	/* 0x00c00241 */
	writel(0, np->pps + ZX_PPS_CFG_ADDR);
	return 0;
}

/* 单口复位脉冲（原厂 U+0x26348）：NPPT+0x2c0004 的这一位清 0、400 µs、置回 */
static void zx_smac_pulse(struct zx279133_np *np, int n)
{
	void __iomem *rst = np->nppt + ZX_NPPT_SOFT_RESET;
	u32 v = readl(rst);

	writel(v & ~BIT(n), rst);
	udelay(400);
	writel(v | BIT(n), rst);
}

/* 按 SMAC 控制字的全双工位改 NPPT+0x343f0 的口位：全双工清、半双工置 */
static void zx_half_duplex(struct zx279133_np *np, int n, u32 ctrl)
{
	void __iomem *reg = np->nppt + ZX_NPPT_HALF_DUPLEX;

	if (ctrl & ZX_SMAC_CTRL_DUPLEX)
		writel(readl(reg) & ~BIT(n), reg);
	else
		writel(readl(reg) | BIT(n), reg);
}

/* SOPC 的就绪与发送使能（原厂 U+0x25f90）：等 +0x34294+4n bit0（原厂每 1 ms 读一次、无上限），再等 1 ms，写 +0x342b0+4n = 1 */
static int zx_sopc_enable(struct zx279133_np *np, int n)
{
	int i;

	for (i = 0; !(readl(np->nppt + ZX_NPPT_SOPC_READY(n)) & BIT(0)); i++) {
		if (i >= ZX_SOPC_POLLS) {
			printf("zx279133-np: mac %d: SOPC not ready after %d ms\n", n, ZX_SOPC_POLLS);
			return -ETIMEDOUT;
		}
		udelay(1000);
	}
	udelay(1000);
	writel(1, np->nppt + ZX_NPPT_SOPC_SEND(n));
	return 0;
}

/* SMAC0–3（原厂 U+0x268fc 的循环；之后找外置 PHY 与 2.4 s 睡眠不做，见文件头） */
static int zx_smac_init(struct zx279133_np *np)
{
	void __iomem *smac;
	int n, ret;

	for (n = 0; n < ZX279133_NP_PORTS; n++) {
		smac = np->nppt + ZX_NPPT_SMAC(n);
		writel(readl(np->nppt + ZX_NPPT_SMAC_SEL(n)) & 0xfc7fffff, np->nppt + ZX_NPPT_SMAC_SEL(n));	/* U+0x268f4 */
		writel(ZX_SMAC_CTRL_RESET, smac);			/* U+0x269c8 */
		zx_smac_pulse(np, n);
		writel(ZX_SMAC_CTRL_RESET, smac);			/* U+0x269d4 */
		writel(0x3fff, smac + 0x04);
		writel(0x80000001, smac + 0x08);
		writel(0x11200, smac + 0xe0);
		zx_half_duplex(np, n, readl(smac));
		ret = zx_sopc_enable(np, n);
		if (ret)
			return ret;
		writel(readl(smac) | BIT(1), smac);			/* U+0x26a20 */
		np->port_status[n] = -2;				/* U+0x2693c */
	}
	return 0;
}

/* SPA：TPID 与各口属性字 10（原厂 U+0x25ee4、U+0x25528） */
static int zx_spa_init(struct zx279133_np *np)
{
	static const u8 ports[] = { 0, 1, 2, 3, 4, 5, 6, 7, 15 };
	u32 i, v;
	int ret;

	for (i = 0; i < 4; i++)
		writel(0x81008100, np->nppt + ZX_NPPT_SPA_TPID + 4 * i);
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		ret = zx_spa_attr_read(np, ports[i], 0xa, &v);
		if (!ret)
			ret = zx_spa_attr_write(np, ports[i], 0xa, (v & 0xf0000000) | 0x0fffc00c);
		if (ret) {
			printf("zx279133-np: SPA attribute 10 of port %u not written\n", ports[i]);
			return ret;
		}
	}
	return 0;
}

void zx279133_np_write_mac(struct zx279133_np *np, const u8 *mac)
{
	writel(mac[2] << 24 | mac[3] << 16 | mac[4] << 8 | mac[5], np->nppt + ZX_NPPT_MAC_LO);	/* U+0x25620 */
	writel(mac[0] << 8 | mac[1], np->nppt + ZX_NPPT_MAC_HI);				/* U+0x25638 */
}

static inline u32 *zx_norm_ring(struct zx279133_np *np)
{
	return (u32 *)(np->dma + ZX279133_NP_NORM_RING);
}

static inline u32 *zx_jumbo_ring(struct zx279133_np *np)
{
	return (u32 *)(np->dma + ZX279133_NP_JUMBO_RING);
}

/* 把一块收包缓冲写回空闲环（原厂 U+0x24a68：大端，环满 0x1000 项回绕） */
static void zx_free_ring_put(struct zx279133_np *np, bool jumbo, u32 buf)
{
	u32 *ring = jumbo ? zx_jumbo_ring(np) : zx_norm_ring(np);
	u32 *wr = jumbo ? &np->jumbo_wr : &np->norm_wr;

	if (*wr >= ZX_FREE_RING_DEPTH)
		*wr -= ZX_FREE_RING_DEPTH;
	writel(cpu_to_be32(buf), &ring[*wr]);	/* 环在不可缓存或一致的映射里，按 32 位整字写 */
	(*wr)++;
}

/* IDM（原厂 U+0x250a8） */
static void zx_idm_init(struct zx279133_np *np, const u8 *mac)
{
	void __iomem *idm = zx_idm(np);
	u32 i;

	writel(readl(idm + ZX_IDM_CTRL) | 0xf0000, idm + ZX_IDM_CTRL);
	writel((readl(idm + ZX_IDM_CTRL) & 0xf00fffff) | 0x1f00000, idm + ZX_IDM_CTRL);
	writel(0x06060606, idm + 0x54);
	writel(0x00060606, idm + 0x58);
	writel(0x07070707, idm + 0x5c);
	writel(0x07070707, idm + 0x60);
	writel(0xf49, idm + 0x3fc);
	writel(0, idm + 0xbc);
	writel((readl(idm + 0x2c8) & 0xc0ffffff) | 0x12000000, idm + 0x2c8);
	writel(ZX_RX_FRAME_OFFSET, idm + 0x124);
	writel(0x100, idm + 0x10c);
	writel(0x100, idm + 0x110);
	writel(np->dma + ZX279133_NP_NORM_RING, idm + ZX_IDM_NORM_RING);
	writel(np->dma + ZX279133_NP_JUMBO_RING, idm + ZX_IDM_JUMBO_RING);
	np->norm_wr = 0;
	for (i = 0; i < ZX_NORM_BUFS; i++)
		zx_free_ring_put(np, false, np->dma + ZX279133_NP_NORM_BUFS + i * ZX279133_NP_BUF_STRIDE);
	np->jumbo_wr = 0;
	for (i = 0; i < ZX_JUMBO_BUFS; i++)
		zx_free_ring_put(np, true, np->dma + ZX279133_NP_JUMBO_BUFS + i * ZX279133_NP_JUMBO_STRIDE);
	writel(ZX_NORM_BUFS, idm + ZX_IDM_BP_REFILL);			/* U+0x25234 */
	writel(ZX_JUMBO_BUFS << 16, idm + ZX_IDM_BP_REFILL);		/* U+0x2523c */
	writel(0, idm + 0xc0);
	writel(readl(idm + ZX_IDM_CTRL) & 0x8fffffff, idm + ZX_IDM_CTRL);
	writel(0x04000000, idm + ZX_IDM_DEPTH);
	writel(np->dma + ZX279133_NP_TX_RINGS, idm + ZX_IDM_TX_BASE);
	writel(np->dma + ZX279133_NP_RX_RING_BASE, idm + ZX_IDM_RX_BASE);
	np->tx_wr = 0;
	/* 起点取硬件现值：复位清零它（2026-12-05 22:28 真机：原厂先发过 2 帧，复位之后 IDM+0x84 比 SMAC1 的发包数恒少 2，docs/11 §7.3） */
	np->tx_sent = readl(idm + ZX_IDM_TX_DONE) & 0xffff;
	np->tx_stalled = false;
	memset(np->rx_rd, 0, sizeof(np->rx_rd));
	memset(np->rx_unreleased, 0, sizeof(np->rx_unreleased));
	np->pend_ring = -1;
	zx279133_np_write_mac(np, mac);				/* U+0x252f0 */
}

/*
 * 第一次 start 的整套初始化（原厂 np_init U+0x293ac，前面插静默与复位，见文件头）。
 * 调用前：前 0x24 字节已填；没有 ZX279133_NP_COHERENT 时 [dma, dma + RINGS_END) 已映射成不可缓存。
 */
int zx279133_np_init(struct zx279133_np *np, const u8 *mac)
{
	int ret;

	np->chip = readl((void __iomem *)ZX_CHIP_ID);
	if (np->chip != ZX_CHIP_425C && np->chip != ZX_CHIP_425D) {
		printf("zx279133-np: chip id %#x is not a ZX279133 the vendor sequence knows\n", np->chip);
		return -ENODEV;
	}
	zx_np_clocks(np);
	ret = zx279133_np_reset(np);
	if (ret)
		return ret;
	writel(2, np->nppt + ZX_NPPT_SIPC);				/* U+0x25f88 */
	ret = zx_tm_init(np);
	if (ret) {
		printf("zx279133-np: tm init failed\n");
		return ret;
	}
	ret = zx_ppu_init(np);
	if (ret)
		return ret;
	ret = zx_smac_init(np);
	if (ret)
		return ret;
	writel(0x0fa0000c, np->nppt + ZX_NPPT_SDET);			/* U+0x2547c */
	writel(0x3e80000c, np->nppt + ZX_NPPT_SDET + 4);
	ret = zx_spa_init(np);
	if (ret)
		return ret;
	writel(0, np->nppt + ZX_NPPT_C008);				/* U+0x289ec */
	memset((void *)(np->dma + ZX279133_NP_TX_RINGS), 0, ZX279133_NP_RINGS_END - ZX279133_NP_TX_RINGS);	/* 原厂不清，这里清掉上次留下的描述符 */
	zx_idm_init(np, mac);
	writel(3, np->nppt + ZX_NPPT_SIPC);				/* U+0x25f74 */
	return 0;
}

/* 按速率与双工改 SMAC 控制字（原厂 U+0x263bc）：千兆清 bit15、bit14 不动；百兆置 bit15、bit14；十兆置 bit15、清 bit14；bit13 全双工。双工变了另做一次单口复位与重配 */
static int zx_smac_speed(struct zx279133_np *np, int n, int speed, bool duplex)
{
	void __iomem *smac = np->nppt + ZX_NPPT_SMAC(n);
	u32 old = readl(smac), v = old;

	if (speed == 2) {
		v &= ~BIT(15);
		v = duplex ? v | ZX_SMAC_CTRL_DUPLEX : v & ~ZX_SMAC_CTRL_DUPLEX;
	} else {
		v |= BIT(15);
		v = duplex ? v | ZX_SMAC_CTRL_DUPLEX : v & ~ZX_SMAC_CTRL_DUPLEX;
		v = speed == 1 ? v | BIT(14) : v & ~BIT(14);
	}
	writel(v, smac);						/* U+0x2646c */
	zx_half_duplex(np, n, v);
	if ((v & ZX_SMAC_CTRL_DUPLEX) == (old & ZX_SMAC_CTRL_DUPLEX))
		return 0;
	printf("zx279133-np: mac %d duplex mode changed\n", n);	/* U+0x264c4 起 */
	zx_smac_pulse(np, n);
	writel(v, smac);
	zx_half_duplex(np, n, v);
	writel(0x80000001, smac + 0x08);
	writel(0x11200, smac + 0xe0);
	writel(readl(smac + 0xd00) | BIT(1), smac + 0xd00);
	writel(readl(smac + 0xd30) | BIT(5), smac + 0xd30);
	return zx_sopc_enable(np, n);
}

/* 开、关一个口的收发（原厂 U+0x262a0、U+0x26220） */
static void zx_smac_enable(struct zx279133_np *np, int n, bool on)
{
	void __iomem *smac = np->nppt + ZX_NPPT_SMAC(n);
	u32 v = readl(smac);

	writel(on ? v | 3 : v & ~3, smac);
	zx_half_duplex(np, n, v);
}

/*
 * 逐口处理（原厂 U+0x2663c，mac 0–3）：status 是 PHY 状态（ZX279133_NP_STATUS 或 ZX279133_NP_LINK_DOWN，由调用方经 MDIO 读 GE PHY 0x1a 得出，原厂 U+0x24734）。
 * 与缓存的状态相同：有链路就开收发。不同：没链路就关这个口；有链路就按速率双工配好再开。返回 1 这个口开着、0 没有链路、负值出错。
 */
int zx279133_np_port_update(struct zx279133_np *np, int n, int status)
{
	static const char * const speeds[] = { "10M", "100M", "1000M", "?", "?", "?" };
	int speed = status & 0xff, ret;
	bool duplex = status & BIT(10);

	if (status == np->port_status[n]) {
		if (status == ZX279133_NP_LINK_DOWN)
			return 0;
		zx_smac_enable(np, n, true);
		return 1;
	}
	if (status == ZX279133_NP_LINK_DOWN) {
		printf("zx279133-np: mac %d link down\n", n);
		zx_smac_enable(np, n, false);
		np->port_status[n] = status;
		return 0;
	}
	if (speed <= 5)
		printf("zx279133-np: mac %d phy status changed: %s %s\n", n, speeds[speed], duplex ? "full-duplex" : "half-duplex");
	ret = zx_smac_speed(np, n, speed, duplex);
	if (ret)
		return ret;
	zx_smac_enable(np, n, true);
	np->port_status[n] = status;
	return 1;
}

/* 原厂 halt（U+0x24a2c）：100 µs 后逐口关收发；原厂另停 XMAC 与 RGMII，这里不碰（见文件头） */
void zx279133_np_halt(struct zx279133_np *np)
{
	int n;

	udelay(100);
	for (n = 0; n < ZX279133_NP_PORTS; n++)
		zx_smac_enable(np, n, false);
}

/* 发包（原厂 U+0x247e8）：环 0 下一项，帧拷进本项的缓冲 +0x80，没有 ZX279133_NP_COHERENT 时写回帧，再写描述符、dsb、敲门铃；不等完成 */
int zx279133_np_send(struct zx279133_np *np, const void *packet, int length)
{
	u32 *desc = (u32 *)(np->dma + ZX279133_NP_TX_RINGS) + np->tx_wr * 8;
	ulong buf = np->dma + ZX279133_NP_TX_BUFS + (np->tx_wr % ZX_TX_BUFS) * ZX279133_NP_BUF_STRIDE;
	u32 done, pending;
	int i, us;

	if (length <= 0 || length > ZX279133_NP_BUF_STRIDE - ZX_TX_FRAME_OFFSET)
		return -EMSGSIZE;
	/*
	 * 这块缓冲上一次（512 帧之前）放进的帧要已发完才能改写：原厂不等（它所有描述符都指同一块缓冲）；积压只在没有链路、口关着还在发时才会到 512。
	 * 积压超过 512（含完成数跑到发出数前面）不可能由本驱动造成，是计数与软件对不上：报一次并按硬件现值重新对齐，不当成积压永远拒发。
	 */
	for (us = 0;; us += 10) {
		done = readl(zx_idm(np) + ZX_IDM_TX_DONE) & 0xffff;
		pending = (u16)(np->tx_sent - done);
		if (pending > ZX_TX_BUFS) {
			printf("zx279133-np: tx count mismatch (sent %u, done %u), resynced\n", np->tx_sent, done);
			np->tx_sent = done;
			pending = 0;
		}
		if (pending < ZX_TX_BUFS) {
			np->tx_stalled = false;
			break;
		}
		if (np->tx_stalled)
			return -EAGAIN;		/* 上次已等满并报过，积压没减：不再等 */
		if (us >= ZX_TX_DONE_WAIT_US) {
			printf("zx279133-np: %u frames still not sent, send refused\n", pending);
			np->tx_stalled = true;
			return -EAGAIN;
		}
		udelay(10);
	}
	np->tx_wr = (np->tx_wr + 1) % ZX_TX_DEPTH;
	memcpy((void *)(buf + ZX_TX_FRAME_OFFSET), packet, length);
	if (!(np->flags & ZX279133_NP_COHERENT))
		flush_dcache_range(buf + ZX_TX_FRAME_OFFSET, ALIGN(buf + ZX_TX_FRAME_OFFSET + length, ARCH_DMA_MINALIGN));
	/* 原厂 U+0x24830–U+0x248b0 写出的 32 字节：缓冲地址；长度 << 1（bit14:1）、偏移 0x80、入口 15；出口有效位与出口号 */
	writel(buf, &desc[0]);
	writel(((length << 1) & 0x7ffe) | ZX_TX_FRAME_OFFSET << 16 | 0x0f << 24, &desc[1]);
	writel((0x40 | (np->tx_port & 0x3f)) << 16, &desc[2]);
	for (i = 3; i < 8; i++)
		writel(0, &desc[i]);
	dsb();								/* U+0x248ec */
	writel(1 << 17, zx_idm(np) + ZX_IDM_TX_DOORBELL);		/* U+0x24918 */
	np->tx_sent++;
	return 0;
}

/* 收包（原厂 U+0x24db4 的取帧部分）：按原厂的次序（计数寄存器 11 到 0，每个先高半的环 2i+1、再低半的环 2i）找第一个有待收帧的环，取一帧；帧在缓冲 +0x40 */
int zx279133_np_recv(struct zx279133_np *np, uchar **packetp)
{
	int i, half, ring;
	u32 count, *desc, buf, len;
	bool jumbo;
	ulong lo, hi;

	if (np->pend_ring >= 0)
		zx279133_np_recv_free(np);	/* 上一帧网络层没交还（不应发生），先交还再取 */
	for (i = ZX279133_NP_RX_RINGS / 2 - 1; i >= 0; i--) {
		count = readl(zx_idm(np) + ZX_IDM_RX_COUNT(i));
		for (half = 1; half >= 0; half--) {
			ring = 2 * i + half;
			/* 待收数含已取走、因释放寄存器忙还没释放的那几项，扣掉它们才是硬件新写的 */
			if ((half ? count >> 16 : count & 0xffff) <= np->rx_unreleased[ring])
				continue;
			desc = (u32 *)(np->dma + ZX279133_NP_RX_RING_BASE + ring * ZX_RX_RING_SIZE) + np->rx_rd[ring] * 8;
			np->rx_rd[ring] = (np->rx_rd[ring] + 1) % ZX_RX_RING_DEPTH;
			buf = readl(&desc[0]);
			len = readl(&desc[1]) & 0x3fff;
			jumbo = readl(&desc[1]) & BIT(14);	/* +5 的 bit6 */
			lo = np->dma + (jumbo ? ZX279133_NP_JUMBO_BUFS : ZX279133_NP_NORM_BUFS);
			hi = jumbo ? np->dma + ZX279133_NP_AREA_SIZE : np->dma + ZX279133_NP_TX_BUFS;
			np->pend_ring = ring;
			np->pend_buf = buf;
			np->pend_jumbo = jumbo;
			if (buf < lo || buf >= hi || (buf - lo) % (jumbo ? ZX279133_NP_JUMBO_STRIDE : ZX279133_NP_BUF_STRIDE) ||
			    len > (jumbo ? ZX279133_NP_JUMBO_STRIDE : ZX279133_NP_BUF_STRIDE) - ZX_RX_FRAME_OFFSET) {
				printf("zx279133-np: ring %d descriptor: buffer %#x length %u, dropped\n", ring, buf, len);
				if (buf < lo || buf >= hi || (buf - lo) % (jumbo ? ZX279133_NP_JUMBO_STRIDE : ZX279133_NP_BUF_STRIDE))
					np->pend_buf = 0;	/* 不是我们的某一块缓冲（区外或没对齐到块）：只释放描述符，不写回空闲环、不交还额度 */
				zx279133_np_recv_free(np);
				return -EAGAIN;
			}
			if (!(np->flags & ZX279133_NP_COHERENT))
				invalidate_dcache_range(buf, buf + (jumbo ? ZX279133_NP_JUMBO_STRIDE : ZX279133_NP_BUF_STRIDE));
			*packetp = (uchar *)(ulong)(buf + ZX_RX_FRAME_OFFSET);
			return len;
		}
	}
	return -EAGAIN;
}

/* 交还上一帧（原厂 recv 里交给网络层之后的几步，U+0x24ef8、U+0x24f10、U+0x25034 起）：写回并失效缓冲（网络层可能原地改过帧），写回空闲环，释放描述符，交还缓冲 */
void zx279133_np_recv_free(struct zx279133_np *np)
{
	void __iomem *idm = zx_idm(np);
	int ring = np->pend_ring, i;

	if (ring < 0)
		return;
	np->pend_ring = -1;
	if (np->pend_buf) {
		if (!(np->flags & ZX279133_NP_COHERENT))
			flush_dcache_range(np->pend_buf, np->pend_buf + (np->pend_jumbo ? ZX279133_NP_JUMBO_STRIDE : ZX279133_NP_BUF_STRIDE));
		zx_free_ring_put(np, np->pend_jumbo, np->pend_buf);
	}
	/*
	 * 释放描述符（原厂 U+0x2493c）：等 +0x88 的 bit31 清再写（环号 << 12）| 个数。原厂读 19 次仍忙就不写，这一项从此不再释放，软件与硬件的环位置就错开了；这里把没释放的数按环攒着，
	 * 同一环下一次释放时连同它一并释放，取帧时也把它从待收数里扣掉（zx279133_np_recv()），忙的等待按时间设上限。
	 */
	np->rx_unreleased[ring]++;
	for (i = 0; readl(idm + ZX_IDM_RX_RELEASE) & BIT(31); i++) {
		if (i >= ZX_RELEASE_POLL_US) {
			printf("zx279133-np: idm hw still recycling busy (ring %d, %u descriptors held for the next release)\n", ring, np->rx_unreleased[ring]);
			goto refill;
		}
		udelay(1);
	}
	writel(ring << 12 | np->rx_unreleased[ring], idm + ZX_IDM_RX_RELEASE);
	np->rx_unreleased[ring] = 0;
refill:
	if (np->pend_buf)
		writel(np->pend_jumbo ? 1 << 16 : 1, idm + ZX_IDM_BP_REFILL);
}

/* 交给操作系统前：关 SIPC 收包与四个口的收发，有上限地等 IDM 的 AXI 读写请求都有应答（本仓 Linux 驱动 zx279133_idm_axi_idle() 的判据） */
int zx279133_np_quiesce(struct zx279133_np *np)
{
	void __iomem *idm = zx_idm(np);
	u32 rd = 0, wr = 0;
	int n, i;

	writel(readl(np->nppt + ZX_NPPT_SIPC) & ~BIT(0), np->nppt + ZX_NPPT_SIPC);
	for (n = 0; n < ZX279133_NP_PORTS; n++)
		zx_smac_enable(np, n, false);
	for (i = 0; i < ZX_AXI_IDLE_POLLS; i++) {
		mdelay(10);
		rd = readl(idm + ZX_IDM_AXI_RD);
		wr = readl(idm + ZX_IDM_AXI_WR);
		if (rd >> 16 == (rd & 0xffff) && wr >> 16 == (wr & 0xffff))
			return 0;
	}
	printf("zx279133-np: IDM AXI requests still outstanding (rd %#x wr %#x)\n", rd, wr);
	return -EBUSY;
}
