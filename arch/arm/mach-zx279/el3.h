/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ZX279 系列在 EL3 上逐核设置、不继承上一级的系统寄存器。启动核在 U-Boot 入口（cpu.c 的 arch_cpu_init）调它，次级核在 PSCI CPU_ON 放行之后的入口（zx279131/psci.c）调它，两边用同一份。必须内联：次级核入口在安全段里执行，那时 U-Boot 主体已被 Linux 覆盖。ZX279131 两处提示符下的读数与原厂各级不写这几项的依据见 devices/openwrt/zte-f7610m 的 docs/06-SECURE-BOOT-UNLOCK.md §4.5。
 *   MDCR_EL3 = 0：Armv8 规定它的多数字段复位后是 UNKNOWN，EL3 固件要自己写；取原厂留下的值（实测 0）：安全态的自托管调试开着，低异常级访问性能计数器与调试寄存器不陷入 EL3。
 *   ACTLR_EL3 = 0：取原厂留下的值（实测 0）。Cortex-A53 上低异常级对 CPUACTLR、CPUECTLR、L2CTLR、L2ECTLR、L2ACTLR 的写访问由它的 bit0、bit1、bit4–6 控制（非安全 EL1 还要 ACTLR_EL2 的同一位放行），全 0 即都不放行。
 *   Cortex-A53 勘误 855873（r0p3 起有勘误位，ZX279131 是 r0p4）：CPUACTLR_EL1 bit44 置 1，DC CVAC/CVAU 按 clean+invalidate 执行，与 TF-A 的 ERRATA_A53_855873 同法；原厂各级都不置它（实测 CPUACTLR_EL1=0x090ca000，即复位值）。上游 start.S 的 ARM_ERRATA_855873 不看异常级，EL1、EL2 入口时写 CPUACTLR_EL1 要上一级在 ACTLR_EL3/ACTLR_EL2 的 bit0 放行，原厂两者都是 0，所以按 EL3 在这里做。
 * 启动核的 CNTFRQ_EL0（CONFIG_COUNTER_FREQUENCY）、SCR_EL3、CPTR_EL3 与 CPUECTLR_EL1.SMPEN（CONFIG_ARMV8_SET_SMPEN）由 arch/arm/cpu/armv8/start.S 在 EL3 写；次级核不经过 start.S，这几项由 PSCI 的次级核入口自己写（psci.c 的 zx279131_psci_cpu_init）。
 */
#ifndef __MACH_ZX279_EL3_H
#define __MACH_ZX279_EL3_H

#include <linux/bitops.h>

#define ZX279_MIDR_PART_MASK			0xff0ffff0UL
#define ZX279_MIDR_CORTEX_A53			0x410fd030UL
#define ZX279_A53_CPUACTLR_ERRATUM_855873	BIT_ULL(44)

static __always_inline void zx279_el3_init(void)
{
	unsigned long midr, actlr;

	asm volatile("msr mdcr_el3, xzr");
	asm volatile("msr actlr_el3, xzr");
	asm volatile("mrs %0, midr_el1" : "=r" (midr));
	if ((midr & ZX279_MIDR_PART_MASK) == ZX279_MIDR_CORTEX_A53 && !(midr & (0xfUL << 20)) && (midr & 0xf) >= 3) {
		asm volatile("mrs %0, s3_1_c15_c2_0" : "=r" (actlr));
		asm volatile("msr s3_1_c15_c2_0, %0" : : "r" (actlr | ZX279_A53_CPUACTLR_ERRATUM_855873));
	}
	asm volatile("isb" : : : "memory");
}

#endif
