/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * 中兴微 ZX279 系列的 UART：PL011 的功能子集，用的是中兴微 ZX 系列的寄存器布局（主线 Linux 5.4 的 vendor_zte、ZX_UART011_*），与 ARM 原版不同（DR、FR 等整体偏移）。
 * 纯寄存器定义与波特率除数计算，驱动（serial_zx279_pl011.c）、调试串口与主机侧自测共用。
 *
 * 布局出处（三方核对，ZX279131）：
 *   (1) 原厂 DT：fdt-131G.dts 的 serial@10d0d000（compatible "zte,pl011-uart"），chosen 里 earlyprintk=pl011,0x10d0d000；
 *   (2) 原厂 4.1.25 内核（build/vendor-kernel/vmlinux.elf）：pl011_printch（0xffffffc0000926e0）直接轮询 base+0x14 的 bit5 再写 base+0x04；驱动里的 pl011_putc（0xffffffc0003267d0）轮询寄存器偏移表的 6 号项的 bit5，那张表（vmlinux.elf 文件偏移 0x9034e8，u16 数组 0x04,0x04,0x08,0,0,0,0x14,0x1c,0x20,0x24,0x28,0x30,0x34,0x38,0x40,0x3c,0x48,0x4c,0x50）的 6 号项正是 0x14，表里另有 0x24、0x28、0x30、0x34、0x40、0x4c，取值与相对顺序和主线 ZX 常量一致；
 *   (3) 主线 Linux 的 ZX_UART011_* 常量（include/linux/amba/serial.h，zx296702 一族）与同族 ZX279133 的 DT 用法。
 *   (4) 原厂 U-Boot 的初始化序列（原厂 u-boot 分区文件偏移 0x27c48–0x27c80）：+0x08=0、CR=0、IBRD=0xd、FBRD=0x24、LCRH=0x70、IMSC=0、CR=0x301；真机只读快照（devices/openwrt/zte-f7610m 的 captures/20261203-serial/uboot-openwrt-20261203-103400.json）读到的现值与这组写入一致，输入时钟 25 MHz（lsp0crpm +0x34 bit9 = 0），主机按 115200 收发正常。
 * 三者在 DR/FR 偏移与 TXFF（bit5）上一致，标“已核对”；IBRD/FBRD/LCRH/CR/IMSC/ICR 的取值都在原厂偏移表里，但原厂 4.1.25 主线版没有这张表、表项序号对应哪个寄存器名没有逐项证明（名称按主线的顺序对应），标“取值已核对、名称对应未证”；FR 的 BUSY：原厂 pl011_tx_empty（0xffffffc0003268b0）用 (fr_busy | TXFF) 判发送空，fr_busy 取自原厂的 UART 变体数据（0xffffffc0009831e4，在 0xffffffc000326624 存进 uap+408），值是 0x300（bit8、bit9），已核对；TXFE 在这个布局里的位置没有核对，本驱动不读它。
 */
#ifndef __SERIAL_ZX279_PL011_H
#define __SERIAL_ZX279_PL011_H

#include <linux/types.h>

#define ZX_UART_DR		0x04	/* 已核对 */
#define ZX_UART_REG_08		0x08	/* 原厂 U-Boot 初始化第一笔写 0（原厂 u-boot 分区文件偏移 0x27c50），原厂内核偏移表里有它，名称未知 */
#define ZX_UART_FR		0x14	/* 已核对 */
#define ZX_UART_IBRD		0x24	/* 取值已核对、名称对应未证 */
#define ZX_UART_FBRD		0x28	/* 取值已核对、名称对应未证 */
#define ZX_UART_LCRH		0x30	/* 取值已核对、名称对应未证 */
#define ZX_UART_CR		0x34	/* 取值已核对、名称对应未证 */
#define ZX_UART_IMSC		0x40	/* 取值已核对、名称对应未证 */
#define ZX_UART_ICR		0x4c	/* 取值已核对、名称对应未证 */

/* FR：TXFF（bit5）与忙掩码 0x300（pl011_tx_empty 用 busy|TXFF）已核对；RXFE（bit4）已核对：原厂 U-Boot 的 getc 在文件偏移 0x27c90–0x27c94 读 FR 后 tbnz #4 自旋等它清零再读 DR（+0x04），tstc 在 0x27cb0–0x27cb8 取 bit4 取反 */
#define ZX_UART_FR_RXFF		(1U << 6)
#define ZX_UART_FR_TXFF		(1U << 5)
#define ZX_UART_FR_RXFE		(1U << 4)
#define ZX_UART_FR_BUSY_MASK	0x300U

/*
 * DR 的 [11:8] 是接收错误标志，位序与 ARM 原版同：原厂 4.1.25 内核 pl011_int（build/vendor-kernel/vmlinux.elf）先 tst #0xf00 再逐位判 BE（bit10，0xffffffc000327570）、PE（bit9，0xffffffc0003275d8）、FE（bit8，0xffffffc0003275dc）、OE（bit11，0xffffffc0003275bc）。
 * OE 标的是“这个字节进 FIFO 之前接收 FIFO 满过、丢过字节”，这个字节本身是好的：原厂内核对 OE 只计数，字节照常交给 uart_insert_char（0xffffffc000327540 起把 0x800 当溢出标记传进去）。FE/PE/BE 的字节本身是坏的。
 */
#define ZX_UART_DR_OE		(1U << 11)
#define ZX_UART_DR_BE		(1U << 10)
#define ZX_UART_DR_PE		(1U << 9)
#define ZX_UART_DR_FE		(1U << 8)
#define ZX_UART_DR_BAD		(ZX_UART_DR_BE | ZX_UART_DR_PE | ZX_UART_DR_FE)
#define ZX_UART_DR_ERROR	(ZX_UART_DR_OE | ZX_UART_DR_BAD)

#define ZX_UART_LCRH_WLEN_8	(3U << 5)
#define ZX_UART_LCRH_FEN	(1U << 4)

#define ZX_UART_CR_RXE		(1U << 9)
#define ZX_UART_CR_TXE		(1U << 8)
#define ZX_UART_CR_UARTEN	(1U << 0)

/*
 * 波特率除数（与 ARM 原版 PL011 同式）：IBRD = clk / (16 * baud)，FBRD = RND(64 * MOD(clk, 16 * baud) / (16 * baud))。
 * 时钟或波特率为 0 时不算，返回 false。
 */
static inline bool zx_uart_divisors(u32 clock, u32 baud, u32 *ibrd, u32 *fbrd)
{
	u32 temp, remainder;

	if (!clock || !baud)
		return false;
	temp = 16 * baud;
	*ibrd = clock / temp;
	remainder = clock % temp;
	temp = (8 * remainder) / baud;
	*fbrd = (temp >> 1) + (temp & 1);
	return true;
}

/*
 * 从一次 DR 读数取收到的字节：帧错、校验错、break 的字节返回 -1（丢掉）；只带 OE 的字节照常返回（同原厂内核），溢出丢掉的是它之前的字节，再丢它只会多丢一个——Ctrl-C 恰好是溢出后的第一个字节时就收不到。
 */
static inline int zx_uart_rx_byte(u32 dr)
{
	if (dr & ZX_UART_DR_BAD)
		return -1;
	return dr & 0xff;
}

#endif /* __SERIAL_ZX279_PL011_H */
