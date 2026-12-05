/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX279131 板子的启动控制块（arch/arm/mach-zx279/zx279131/boot_control.c，协议与判定规则见那里的文件头）：控制 DT 的 memory 节点没有 u-boot,boot-control 时什么都不做。
 */
#ifndef __MACH_ZX279131_BOOT_CONTROL_H
#define __MACH_ZX279131_BOOT_CONTROL_H

/* 板级 board_late_init 调：认出这一次是否经选择存根进入，是就清进入标记、置回原厂标记、设 zx_boot_entry=selector 与 zx_boot_attempt，并把 bootcmd 换成 zxboot autoboot */
void zx279131_boot_control_late_init(void);

#ifndef CONFIG_XPL_BUILD
/* board_quiesce_devices() 调（bootm_final 打出 “Starting kernel ...” 之后）：撤掉本 U-Boot 经存根进入时自动置的回原厂标记，计数留着；之后到跳进内核的那一小段见 boot_control.c 文件头第 4 步 */
void zx279131_boot_control_os_handoff(void);
#else
/* boot_control.c 不进 SPL（SPL 不经选择存根进入）；netfabric.c 的 board_quiesce_devices 两边共用 */
static inline void zx279131_boot_control_os_handoff(void) {}
#endif

#endif /* __MACH_ZX279131_BOOT_CONTROL_H */
