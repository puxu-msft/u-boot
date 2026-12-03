/* SPDX-License-Identifier: GPL-2.0 */
/* 中兴微 ZX279133 的 SoC 级配置：物理 DRAM 窗口，实际可用范围由控制 DT 的 memory 节点给出。 */
#ifndef __ZX279133_H
#define __ZX279133_H

#include <linux/sizes.h>

#define CFG_SYS_UBOOT_BASE		CONFIG_TEXT_BASE
#define CFG_SYS_SDRAM_BASE		0x80000000
#define CFG_MAX_MEM_MAPPED		SZ_512M

#endif
