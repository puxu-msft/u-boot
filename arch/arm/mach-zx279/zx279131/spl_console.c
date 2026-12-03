// SPDX-License-Identifier: GPL-2.0
/* SPL 共用的 ZX279131 UART0 直读直写；DDR 报错、SFC 装载与 ymodem 使用同一份寄存器语义。 */

#include <asm/io.h>
#include <errno.h>
#include "../../../../drivers/serial/serial_zx279_pl011.h"

#include "spl_console.h"

#define ZX279131_SPL_UART0	0x10d0d000U

static inline u32 spl_console_read(u32 reg)
{
	return readl((void *)(uintptr_t)(ZX279131_SPL_UART0 + reg));
}

static inline void spl_console_write(u32 reg, u32 value)
{
	writel(value, (void *)(uintptr_t)(ZX279131_SPL_UART0 + reg));
}

void spl_console_init(void)
{
	/* 照原厂 U-Boot 的序列；先排空接收 FIFO，避免 ROM 监控留下的字节被 ymodem 当成首帧。 */
	while (spl_console_read(ZX_UART_FR) & ZX_UART_FR_RXFF)
		(void)spl_console_read(ZX_UART_DR);
	spl_console_write(ZX_UART_REG_08, 0);
	spl_console_write(ZX_UART_CR, 0);
	spl_console_write(ZX_UART_IBRD, 0x0d);
	spl_console_write(ZX_UART_FBRD, 0x24);
	spl_console_write(ZX_UART_LCRH, ZX_UART_LCRH_WLEN_8 | ZX_UART_LCRH_FEN);
	spl_console_write(ZX_UART_IMSC, 0);
	spl_console_write(ZX_UART_CR, ZX_UART_CR_UARTEN | ZX_UART_CR_TXE | ZX_UART_CR_RXE);
}

void spl_console_putc(char c)
{
	while (spl_console_read(ZX_UART_FR) & ZX_UART_FR_TXFF)
		;
	spl_console_write(ZX_UART_DR, (u8)c);
}

void spl_console_puts(const char *s)
{
	while (*s)
		spl_console_putc(*s++);
}

void spl_console_puthex(u32 value)
{
	static const char digits[] = "0123456789abcdef";
	int i;

	spl_console_puts("0x");
	for (i = 28; i >= 0; i -= 4)
		spl_console_putc(digits[(value >> i) & 0xf]);
}

void spl_console_putdec(u32 value)
{
	char digits[10];
	int i = 0;

	if (!value) {
		spl_console_putc('0');
		return;
	}
	while (value) {
		digits[i++] = '0' + value % 10;
		value /= 10;
	}
	while (i--)
		spl_console_putc(digits[i]);
}

int spl_console_getc(void)
{
	u32 data;

	if (spl_console_read(ZX_UART_FR) & ZX_UART_FR_RXFE)
		return -1;
	data = spl_console_read(ZX_UART_DR);
	if (data & ZX_UART_DR_ERROR)
		return -EIO;
	return data & 0xff;
}

int spl_console_tstc(void)
{
	return !!(spl_console_read(ZX_UART_FR) & ZX_UART_FR_RXFF);
}
