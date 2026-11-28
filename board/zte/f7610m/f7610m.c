// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴 ZXHN F7610M（中兴微 ZX279131）板级：U-Boot 作为 payload 时的板级入口。
 * 内存加载通道的约定与验收见 devices/openwrt/zte-f7610m/tools/u-boot/README.md。
 */

#include <asm/global_data.h>
#include <init.h>

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	/* 启动参数区：DRAM 起点之上 0x100，Linux booti 不用它，留给需要的老接口 */
	gd->bd->bi_boot_params = gd->ram_base + 0x100;

	return 0;
}

int checkboard(void)
{
	printf("Board: ZTE ZXHN F7610M (payload: entered from a running vendor system, DDR not trained here)\n");

	return 0;
}
