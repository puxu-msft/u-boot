// SPDX-License-Identifier: GPL-2.0+
/*
 * 天邑 TEWA-7500V（海思 HSAN Tiangong0）板级初始化。
 */

#include <asm/global_data.h>
#include <init.h>

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	gd->bd->bi_boot_params = gd->ram_base + 0x100;
	return 0;
}

int checkboard(void)
{
	printf("Board: Tianyi TEWA-7500V (HiSilicon HSAN Tiangong0, RAM payload)\n");
	return 0;
}
