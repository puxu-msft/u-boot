// SPDX-License-Identifier: GPL-2.0+
/*
 * 迅雷玩客云 OneCloud WS1608（Meson8b / S805，32 位 ARMv7）板级初始化
 */

#include <asm/arch/meson8b.h>
#include <asm/io.h>
#include <init.h>

#define MESON8B_AO_RTI_STATUS_REG0	0xc8100000

int meson8_board_late_init(void)
{
	/* TPL 已完成 DRAM / DM / 串口 / 存储 / 网卡初始化：此时再解除 SPL 武装的看门狗并清除 B72 跳过标记 */
	writel(0, MESON8B_WDT_TC);
	writel(0, MESON8B_AO_RTI_STATUS_REG0);
	return 0;
}
