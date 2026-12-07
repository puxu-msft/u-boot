/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __HSAN_TIANGONG0_H
#define __HSAN_TIANGONG0_H

#include <linux/sizes.h>

#define CFG_SYS_UBOOT_BASE		CONFIG_TEXT_BASE
#define CFG_SYS_SDRAM_BASE		0x80000000
#define CFG_MAX_MEM_MAPPED		SZ_512M
#define CFG_DW_WDT_CLOCK_KHZ		40000

#endif
