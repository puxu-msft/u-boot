// SPDX-License-Identifier: GPL-2.0+
/*
 * 中兴微 ZX279 系列的 UART 驱动（PL011 子集，中兴微 ZX 系列的寄存器布局）。布局与核对状态见 serial_zx279_pl011.h。
 *
 * 设备树属性：
 *   compatible       "zte,zx279131-uart"（与本仓 OpenWrt 的设备树同名；原厂 DT 写作 "zte,pl011-uart"）
 *   reg              寄存器基址（原厂 DT：0x10d0d000）
 *   clock-frequency  UART 输入时钟，用来算波特率除数；skip-init 时不用（ZX279131 是 25 MHz：原厂 bootrom 与原厂 U-Boot 写死的除数 IBRD=13、FBRD=36 按它算，真机快照与 115200 实收为证）
 *   clocks           可选，给了就用 clk 框架取频率（优先于 clock-frequency）
 *   skip-init        可选：不动串口配置（波特率、使能位都保持上一级设好的），给输入时钟未知的板子用
 */

#include <asm/global_data.h>
#include <dm.h>
#include <clk.h>
#include <errno.h>
#include <serial.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/err.h>
#include "serial_zx279_pl011.h"

DECLARE_GLOBAL_DATA_PTR;

struct zx279_pl011_plat {
	void __iomem *base;
	u32 clock;
	bool skip_init;
};

static inline u32 zx_uart_rd(void __iomem *base, unsigned int reg)
{
	return readl(base + reg);
}

static inline void zx_uart_wr(void __iomem *base, unsigned int reg, u32 val)
{
	writel(val, base + reg);
}

/*
 * 关掉串口改配置之前等上一级留在发送 FIFO 里的字节发完：上一级（原厂 U-Boot 的 putc、clean-entry 存根、调试串口）只等 TXFF 就返回，最后几十个字节可能还在 FIFO 里，这时清 CR 会把它们截掉。判据同 pending(output)：忙（0x300）或 TXFF。
 * 上限按次数：这时可能还没有可用的计时（调试串口在最早期就初始化），读 FR 一次至少几十纳秒，ZX_UART_DRAIN_POLLS 次远长于 115200 下发完 32 字节 FIFO 的约 3 ms；到上限还忙就照常往下改，不卡住启动。
 */
#define ZX_UART_DRAIN_POLLS	2000000

static void zx_uart_drain(void __iomem *base)
{
	u32 n;

	for (n = 0; n < ZX_UART_DRAIN_POLLS; n++)
		if (!(zx_uart_rd(base, ZX_UART_FR) & (ZX_UART_FR_BUSY_MASK | ZX_UART_FR_TXFF)))
			return;
}

/* 写入次序与取值照原厂 U-Boot（serial_zx279_pl011.h 的出处 (4)）：+0x08=0、CR=0、IBRD、FBRD、LCRH（写 LCRH 才把除数锁进去）、IMSC=0、CR=UARTEN|TXE|RXE */
static void zx_uart_hw_setup(void __iomem *base, u32 clock, u32 baud)
{
	u32 ibrd, fbrd;

	zx_uart_drain(base);
	zx_uart_wr(base, ZX_UART_REG_08, 0);
	zx_uart_wr(base, ZX_UART_CR, 0);
	if (zx_uart_divisors(clock, baud, &ibrd, &fbrd)) {
		zx_uart_wr(base, ZX_UART_IBRD, ibrd);
		zx_uart_wr(base, ZX_UART_FBRD, fbrd);
	}
	zx_uart_wr(base, ZX_UART_LCRH, ZX_UART_LCRH_WLEN_8 | ZX_UART_LCRH_FEN);
	zx_uart_wr(base, ZX_UART_IMSC, 0);
	zx_uart_wr(base, ZX_UART_CR, ZX_UART_CR_UARTEN | ZX_UART_CR_TXE | ZX_UART_CR_RXE);
}

static int zx279_pl011_putc(struct udevice *dev, const char ch)
{
	struct zx279_pl011_plat *plat = dev_get_plat(dev);

	if (zx_uart_rd(plat->base, ZX_UART_FR) & ZX_UART_FR_TXFF)
		return -EAGAIN;
	zx_uart_wr(plat->base, ZX_UART_DR, ch);
	return 0;
}

static int zx279_pl011_getc(struct udevice *dev)
{
	struct zx279_pl011_plat *plat = dev_get_plat(dev);
	u32 data;

	if (zx_uart_rd(plat->base, ZX_UART_FR) & ZX_UART_FR_RXFE)
		return -EAGAIN;
	data = zx_uart_rd(plat->base, ZX_UART_DR);
	/* 帧错、校验错、break 的字节丢掉，只带 OE 的照常收（zx_uart_rx_byte）；不清错误状态寄存器（本布局的 ECR 偏移没有核对，DR 里的标志逐字节随数据给出，用不着它） */
	return zx_uart_rx_byte(data);
}

static int zx279_pl011_pending(struct udevice *dev, bool input)
{
	struct zx279_pl011_plat *plat = dev_get_plat(dev);
	u32 fr = zx_uart_rd(plat->base, ZX_UART_FR);

	if (input)
		return !(fr & ZX_UART_FR_RXFE);
	/* 与原厂 pl011_tx_empty 同：忙（0x300）或发送 FIFO 满都算还有字节没发完 */
	return !!(fr & (ZX_UART_FR_BUSY_MASK | ZX_UART_FR_TXFF));
}

static int zx279_pl011_setbrg(struct udevice *dev, int baudrate)
{
	struct zx279_pl011_plat *plat = dev_get_plat(dev);

	if (plat->skip_init)
		return 0;
	if (!plat->clock)
		return -EINVAL;
	zx_uart_hw_setup(plat->base, plat->clock, baudrate);
	return 0;
}

static int zx279_pl011_of_to_plat(struct udevice *dev)
{
	struct zx279_pl011_plat *plat = dev_get_plat(dev);
	fdt_addr_t addr = dev_read_addr(dev);
	struct clk clk;
	ulong rate;

	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;
	plat->base = (void __iomem *)addr;
	plat->skip_init = dev_read_bool(dev, "skip-init");
	plat->clock = dev_read_u32_default(dev, "clock-frequency", 0);
	if (!clk_get_by_index(dev, 0, &clk)) {
		rate = clk_get_rate(&clk);
		if (!IS_ERR_VALUE(rate) && rate)
			plat->clock = rate;
	}
	return 0;
}

static int zx279_pl011_probe(struct udevice *dev)
{
	struct zx279_pl011_plat *plat = dev_get_plat(dev);

	if (plat->skip_init)
		return 0;
	if (!plat->clock) {
		dev_err(dev, "no UART input clock (clock-frequency or clocks) and skip-init not set\n");
		return -EINVAL;
	}
	zx_uart_hw_setup(plat->base, plat->clock, gd->baudrate);
	return 0;
}

static const struct dm_serial_ops zx279_pl011_ops = {
	.putc = zx279_pl011_putc,
	.pending = zx279_pl011_pending,
	.getc = zx279_pl011_getc,
	.setbrg = zx279_pl011_setbrg,
};

static const struct udevice_id zx279_pl011_ids[] = {
	{ .compatible = "zte,zx279131-uart" },
	{ }
};

U_BOOT_DRIVER(serial_zx279_pl011) = {
	.name = "serial_zx279_pl011",
	.id = UCLASS_SERIAL,
	.of_match = zx279_pl011_ids,
	.of_to_plat = zx279_pl011_of_to_plat,
	.plat_auto = sizeof(struct zx279_pl011_plat),
	.probe = zx279_pl011_probe,
	.ops = &zx279_pl011_ops,
	.flags = DM_FLAG_PRE_RELOC,
};

#ifdef CONFIG_DEBUG_UART_ZX279_PL011

#include <debug_uart.h>

static void _debug_uart_init(void)
{
#ifndef CONFIG_DEBUG_UART_SKIP_INIT
	zx_uart_hw_setup((void __iomem *)CONFIG_VAL(DEBUG_UART_BASE), CONFIG_DEBUG_UART_CLOCK, CONFIG_BAUDRATE);
#endif
}

static inline void _debug_uart_putc(int ch)
{
	void __iomem *base = (void __iomem *)CONFIG_VAL(DEBUG_UART_BASE);

	while (zx_uart_rd(base, ZX_UART_FR) & ZX_UART_FR_TXFF)
		;
	zx_uart_wr(base, ZX_UART_DR, ch);
}

DEBUG_UART_FUNCS

#endif
