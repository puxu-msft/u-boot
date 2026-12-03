// SPDX-License-Identifier: GPL-2.0
/* SPL 的 LSP1 看门狗日常喂狗；序列与 drivers/watchdog/zx279_lsp1_wdt.c 的日常路径一致。 */

#include <asm/io.h>

#include "spl_watchdog.h"

#define ZX279131_SPL_WDT		0x14f09000U
#define ZX_WDT_FEED		0x18
#define ZX_WDT_KEY		0x12340000U
#define ZX_WDT_FEED_MASK	0x0cU

void spl_watchdog_feed(void)
{
	u32 value = readl((void *)(uintptr_t)(ZX279131_SPL_WDT + ZX_WDT_FEED));

	writel(ZX_WDT_KEY | (value ^ ZX_WDT_FEED_MASK), (void *)(uintptr_t)(ZX279131_SPL_WDT + ZX_WDT_FEED));
}
