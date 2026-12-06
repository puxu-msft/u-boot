// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson8 / Meson8b（32 位 ARMv7）基础板级支持
 */

#include <cpu_func.h>
#include <env.h>
#include <init.h>
#include <asm/arch/meson8b.h>
#include <asm/cache.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <linux/bitops.h>

DECLARE_GLOBAL_DATA_PTR;

__weak int board_init(void)
{
	return 0;
}

__weak int meson8_board_late_init(void)
{
	return 0;
}

int board_late_init(void)
{
	return meson8_board_late_init();
}

int dram_init(void)
{
	return fdtdec_setup_mem_size_base();
}

int dram_init_banksize(void)
{
	return fdtdec_setup_memory_banksize();
}

#if IS_ENABLED(CONFIG_DISPLAY_CPUINFO)
int print_cpuinfo(void)
{
	printf("CPU:   Amlogic Meson8b (S805) ARMv7\n");
	return 0;
}
#endif

void reset_cpu(void)
{
	/* Meson8b CBUS 看门狗（0xc1109900）：写清计数并立即触发整片复位 */
	writel(0, MESON8B_WDT_RESET);
	writel(MESON8B_WDT_EN | MESON8B_WDT_CPU_RESET_CNTL | 10, MESON8B_WDT_TC);
	while (1)
		;
}

#if !CONFIG_IS_ENABLED(SYS_DCACHE_OFF)
void enable_caches(void)
{
	icache_enable();
	dcache_enable();
}
#endif
