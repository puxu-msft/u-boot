/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX279131 的 SoC 级配置（SYS_CONFIG_NAME，用这颗 SoC 的板子共用；第一块是中兴 ZXHN F7610M）：DRAM 窗口与初始 RAM。U-Boot proper 的初始栈与 gd 不用固定地址：INIT_SP_RELATIVE 把它们放在映像自己的 BSS 之后（映像头的 image_size 已把这块算进去），所以 U-Boot 能载到 4 KiB 对齐、且不压住自己重定位去处与原厂在用内存的地址上运行，见 devices/openwrt/zte-f7610m/tools/u-boot/README.md 的内存加载通道。SPL 使用 CONFIG_SPL_HAVE_INIT_STACK 与 CONFIG_SPL_STACK=0x20f700 固定初始栈，见 configs/zx279131_f7610m_spl_tail_defconfig 与 configs/zx279131_f7610m_spl_entryc_defconfig。
 */

#ifndef __ZX279131_H
#define __ZX279131_H

#include <linux/sizes.h>

#define CFG_SYS_UBOOT_BASE		CONFIG_TEXT_BASE

/* DRAM：起点 0x80000000，512 MiB（物理窗口 [0x80000000, 0xa0000000)），可用部分由 DT 的 memory 节点给出 */
#define CFG_SYS_SDRAM_BASE		0x80000000
#define CFG_MAX_MEM_MAPPED		SZ_512M

#endif
