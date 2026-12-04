// SPDX-License-Identifier: GPL-2.0
/* 热态 DDR 测试 harness 两种变体唯一不同的数据：被测例程与本变体的 returned 标记（harness 说明见 spl_ddr_iram_test.c 文件头）。单独成一个编译单元，harness 代码读不到它的初值、不会按变体折叠常量，两件的代码因此逐字节相同。 */

#include <config.h>
#include <linux/kconfig.h>

#include "ddr.h"
#include "spl_ddr_iram_test.h"

/* 原厂 TPL 的 DDR 包装（docs/08-DDR-INIT.md §1.3）：热态下仍在 iRAM [0x208000,0x20d800) 里（阶段 1a 读回核对过尾段），测试件只落 [0x200000,0x208000)，不覆盖它 */
#define ZX279131_VENDOR_DDR_WRAPPER	0x20b228UL

const struct ddr_iram_test_variant ddr_iram_test_variant = {
#if IS_ENABLED(CONFIG_SPL_ZX279131_DDR_IRAM_TEST_VENDOR)
	.returned = "ddr-iram-test: vendor returned",
	.name = "vendor",
	.routine = ZX279131_VENDOR_DDR_WRAPPER,
	.has_status = 0,
#else
	.returned = "ddr-iram-test: self returned",
	.name = "self",
	.routine = (ulong)zx279131_ddr_init,
	.has_status = 1,
#endif
	.self_routine = (ulong)zx279131_ddr_init,
};
