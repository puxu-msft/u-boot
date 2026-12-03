// SPDX-License-Identifier: GPL-2.0
/* SPL 的 SFC 硬件胶水：原厂三笔 pinmux、控制器初始化、芯片识别与易失特性配置，读页原语在 spl_sfc.h。 */

#include <asm/io.h>
#include <linux/delay.h>

#include "spl_console.h"
#include "spl_sfc.h"
#include "spl_watchdog.h"

#define ZX279131_SPL_SFC		0x10d0f000U
#define ZX279131_SPL_PINMUX	0x10e20000U

struct spl_sfc_priv {
	void __iomem *base;
	struct zx_sfc_io io;
	struct zx279131_spl_nand nand;
};

static struct spl_sfc_priv spl_sfc;

static u32 spl_sfc_rd(void *ctx, unsigned int reg)
{
	struct spl_sfc_priv *priv = ctx;

	return readl(priv->base + reg);
}

static void spl_sfc_wr(void *ctx, unsigned int reg, u32 value)
{
	struct spl_sfc_priv *priv = ctx;

	writel(value, priv->base + reg);
}

static void spl_sfc_delay(void *ctx, unsigned int us)
{
	(void)ctx;
	udelay(us);
}

static void spl_sfc_feed(void *ctx)
{
	(void)ctx;
	spl_watchdog_feed();
}

static int spl_sfc_feature(u8 address, u8 value, bool write)
{
	struct zx_sfc_op op = {
		.opcode = write ? 0x1f : 0x0f,
		.cmd_buswidth = 1,
		.addr_nbytes = 1, .addr_buswidth = 1, .addr_val = address,
		.data_dir = write ? ZX_SFC_DATA_OUT : ZX_SFC_DATA_IN,
		.data_buswidth = 1, .data_nbytes = 1,
	};

	return zx_sfc_exec(&spl_sfc.io, &(struct zx_sfc_redline){ 0 }, &op, write ? &value : NULL,
			   write ? NULL : &value, NULL);
}

int spl_sfc_init(void)
{
	u8 id[5] = { 0 };
	struct zx_sfc_op read_id = {
		.opcode = 0x9f, .cmd_buswidth = 1,
		.addr_nbytes = 1, .addr_buswidth = 1, .addr_val = 0,
		.data_dir = ZX_SFC_DATA_IN, .data_buswidth = 1, .data_nbytes = sizeof(id),
	};
	int ret;

	spl_sfc.base = (void __iomem *)(uintptr_t)ZX279131_SPL_SFC;
	spl_sfc.io.ctx = &spl_sfc;
	spl_sfc.io.rd = spl_sfc_rd;
	spl_sfc.io.wr = spl_sfc_wr;
	spl_sfc.io.delay_us = spl_sfc_delay;
	spl_sfc.nand.io = &spl_sfc.io;
	spl_sfc.nand.feed = spl_sfc_feed;
	spl_sfc.nand.feed_ctx = &spl_sfc;

	/* 原厂 U-Boot 文件偏移 0x26a54–0x26a78；bootrom 不写这三笔，复位路由已够用，这里照原厂 U-Boot 补齐。 */
	writel(readl((void __iomem *)(uintptr_t)(ZX279131_SPL_PINMUX + 0x14)) | 0x0aaa0000U,
	       (void __iomem *)(uintptr_t)(ZX279131_SPL_PINMUX + 0x14));
	writel(0x0086184aU, (void __iomem *)(uintptr_t)(ZX279131_SPL_PINMUX + 0x98));
	writel(0x0000a2a1U, (void __iomem *)(uintptr_t)(ZX279131_SPL_PINMUX + 0x9c));

	ret = zx_sfc_init(&spl_sfc.io);
	if (ret)
		return ret;
	ret = zx_sfc_exec(&spl_sfc.io, &(struct zx_sfc_redline){ 0 }, &read_id, NULL, id, NULL);
	if (ret)
		return ret;
	if (id[0] != 0xc9 || id[1] != 0x52) {
		spl_console_puts("sfc: unexpected NAND id ");
		spl_console_puthex(id[0]);
		spl_console_putc(' ');
		spl_console_puthex(id[1]);
		spl_console_puts("\r\n");
		return -ENODEV;
	}
	/* 原厂内核的易失配置：A0 解锁，B0 = ECC_EN | bit3；不写 NAND 阵列。 */
	ret = spl_sfc_feature(0xa0, 0x00, true);
	if (ret)
		return ret;
	ret = spl_sfc_feature(0xb0, 0x18, true);
	if (ret)
		return ret;
	spl_console_puts("sfc init ok\r\n");
	return 0;
}

int spl_sfc_read(u32 offset, void *buffer, u32 len)
{
	int ret = zx279131_spl_nand_read(&spl_sfc.nand, offset, buffer, len);

	if (ret) {
		spl_console_puts("sfc read failed: ");
		spl_console_putdec(ret);
		spl_console_puts("\r\n");
	}
	return ret;
}
