/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX279133 的网络处理器（NPPT 与 PPS）在 U-Boot 里的硬件层：照原厂 U-Boot 的引导期网口逐写移植的初始化、收发与逐口处理。
 * DM 胶水（DT 解析、MDIO、链路等待、eth_ops）在 zx279133_eth.c；这一层只碰寄存器与 IDM 区，不调 DM，供 F7615MV3 设备目录的 tools/uboot-net-gate.py 在指令级模拟里与原厂 U-Boot 的同名函数逐笔对照。
 * 原厂出处的记号同 devices/openwrt/zte-f7615mv3 的 docs/11-UBOOT-NET.md：U+偏移是原厂 U-Boot 明文（原厂归档节点 ddr-u-boot）里的文件偏移，运行地址 = 0x9f6a6000 + 偏移。
 */
#ifndef __ZX279133_NP_H
#define __ZX279133_NP_H

#include <linux/types.h>

#define ZX279133_NP_PORTS	4	/* SMAC0–3，内部 GE PHY */
#define ZX279133_NP_RX_RINGS	24

/* IDM 区（相对区基址 dma；原厂 U+0x250a8 的布局，docs/11 §2.3） */
#define ZX279133_NP_NORM_RING		0x0		/* 普通缓冲空闲环，4096 项大端 32 位地址 */
#define ZX279133_NP_JUMBO_RING		0x4000		/* jumbo 缓冲空闲环 */
#define ZX279133_NP_TX_RINGS		0x8000		/* 4 × 1024 × 32 B，只用环 0 */
#define ZX279133_NP_RX_RING_BASE	0x28000		/* 24 × 1024 × 32 B */
#define ZX279133_NP_RINGS_END		0xe8000
#define ZX279133_NP_NORM_BUFS		0xe8000		/* 1024 × 0x900 */
#define ZX279133_NP_TX_BUFS		0x328000	/* 512 × 0x900（原厂只用第一块） */
#define ZX279133_NP_JUMBO_BUFS		0x448000	/* 256 × 0x3f00 */
#define ZX279133_NP_AREA_SIZE		0x838000
#define ZX279133_NP_BUF_STRIDE		0x900
#define ZX279133_NP_JUMBO_STRIDE	0x3f00

/* flags */
#define ZX279133_NP_COHERENT	BIT(0)	/* IDM 区整块可缓存、不做 cache 维护（原厂 U-Boot 的做法）；不置时调用方先把 [dma, dma + RINGS_END) 映射成不可缓存，缓冲做写回与失效 */

/*
 * 硬件层的状态。前 0x24 字节由调用方（DM 胶水或门禁）填好再调 zx279133_np_init()，其余由 init 自己置；门禁按下面的偏移写，改布局要同步改门禁（offsetof 的核对在 zx279133_np.c）。
 */
struct zx279133_np {
	void __iomem *nppt;		/* 0x00 NPPT 0x19000000 */
	void __iomem *pps;		/* 0x08 PPS 0x18000000 */
	void __iomem *topcrm;		/* 0x10 TOPCRM 0x10e10000 */
	ulong dma;			/* 0x18 IDM 区基址，1 MiB 对齐，至少 ZX279133_NP_AREA_SIZE */
	u32 flags;			/* 0x20 */
	u8 tx_port;			/* 0x24 发包描述符的出口号（原厂全局 U+0x94326，缺省 4） */
	u32 chip;			/* 芯片 ID（0x10e00280） */
	u32 tx_wr;			/* 发包环 0 的写指针（原厂 U+0xc4a90） */
	u16 tx_sent;			/* 敲进门铃的帧数（低 16 位），与 IDM+0x84 的发送完成数比，复用发包缓冲前判还有几帧没发完 */
	bool tx_stalled;		/* 上一次发包因积压满 512 帧被拒：积压不减就直接拒，不再等、不再打印 */
	u32 norm_wr, jumbo_wr;		/* 两个空闲环的写指针（原厂 U+0xc4ad0、U+0xc4a78） */
	u16 rx_rd[ZX279133_NP_RX_RINGS];
	u16 rx_unreleased[ZX279133_NP_RX_RINGS];	/* 已取走、还没写进 IDM+0x88 释放的描述符数（释放寄存器忙时攒着，下一次一并释放） */
	int pend_ring;			/* 已交给网络层、等 zx279133_np_recv_free() 的帧：所在收包环，-1 表示没有 */
	u32 pend_buf;
	bool pend_jumbo;
	int port_status[ZX279133_NP_PORTS];	/* 逐口处理缓存的 PHY 状态（原厂 U+0xc4ae0，初值 -2） */
};

/* 逐口处理用的 PHY 状态（原厂 U+0x24734 的返回值）：-1 没有链路；否则低 8 位速率（0 十兆、1 百兆、2 千兆、6 其他），bit10 全双工 */
#define ZX279133_NP_LINK_DOWN	(-1)
#define ZX279133_NP_STATUS(speed, duplex)	((speed) | ((duplex) ? BIT(10) : 0))

int zx279133_np_init(struct zx279133_np *np, const u8 *mac);
int zx279133_np_reset(struct zx279133_np *np);
void zx279133_np_write_mac(struct zx279133_np *np, const u8 *mac);
int zx279133_np_port_update(struct zx279133_np *np, int n, int status);
void zx279133_np_halt(struct zx279133_np *np);
int zx279133_np_send(struct zx279133_np *np, const void *packet, int length);
int zx279133_np_recv(struct zx279133_np *np, uchar **packetp);
void zx279133_np_recv_free(struct zx279133_np *np);
int zx279133_np_quiesce(struct zx279133_np *np);

#endif
