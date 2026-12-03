// SPDX-License-Identifier: GPL-2.0
/* 中兴微 ZX279131 的上游 SPL 框架板级入口：M1 只接 DDR 初始化，成功后停住，避免在尺寸实验里凭空引入尚未实现的下一级装载路径。 */

#include <hang.h>
#include <init.h>
#include <spl.h>

#include "ddr.h"

u32 spl_boot_device(void)
{
	return BOOT_DEVICE_NONE;
}

void board_init_f(ulong dummy)
{
	int ret = zx279131_ddr_init();

	if (ret)
		hang();
	while (1)
		;
}
