/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ZX279 系列在 EL3 上逐核设置、不继承上一级的系统寄存器。启动核在 U-Boot 入口（cpu.c 的 arch_cpu_init）调它，次级核在 PSCI 放行之后的入口（zx279133/psci.c 的 zx279133_psci_secondary_main）调它，两边用同一份。必须内联：次级核入口在安全段里执行，那时 U-Boot 主体已被 Linux 覆盖。
 *   MDCR_EL3 = 0：Armv8 规定它的多数字段复位后是 UNKNOWN，EL3 固件要自己写（TF-A v2.15.0 include/arch/aarch64/el3_common_macros.S 第 91–92 行同此说明）；0 即安全态的自托管调试开着，低异常级访问性能计数器与调试寄存器不陷入 EL3。
 *   ACTLR_EL3 = 0：Cortex-A53 上低异常级对 CPUACTLR、CPUECTLR、L2CTLR、L2ECTLR、L2ACTLR 的写访问由它的 bit0、bit1、bit4–6 控制（非安全 EL1 还要 ACTLR_EL2 的同一位放行），全 0 即都不放行。
 *   Cortex-A53 勘误 855873（r0p3 起有勘误位）：CPUACTLR_EL1 bit44 置 1，DC CVAC/CVAU 按 clean+invalidate 执行，与 TF-A 的 ERRATA_A53_855873 同法。上游 start.S 的 ARM_ERRATA_855873 不看异常级，EL1、EL2 入口时写 CPUACTLR_EL1 要上一级在 ACTLR_EL3/ACTLR_EL2 的 bit0 放行，所以按 EL3 在这里做。
 * 原厂启动链对这三项：ZX279131 两处提示符下读到 MDCR_EL3 = ACTLR_EL3 = 0、CPUACTLR_EL1 = 0x090ca000（复位值；devices/openwrt/zte-f7610m 的 docs/06-SECURE-BOOT-UNLOCK.md §4.5）；ZX279133 原厂 U-Boot 明文全 1 MiB 与掩膜 ROM 32 KiB 里没有写它们的指令（devices/openwrt/zte-f7615mv3 的 docs/09-SECONDARY-CPU-PSCI.md §2.2），首级加密引导没分析过，启动核进入 U-Boot 时读到的值与 ZX279131 相同（print_cpuinfo 用 zx279_el3_read 打出，devices/openwrt/zte-f7615mv3 的 docs/08 §10.5）。
 * 启动核的 CNTFRQ_EL0（CONFIG_COUNTER_FREQUENCY）、SCR_EL3、CPTR_EL3 与 CPUECTLR_EL1.SMPEN（CONFIG_ARMV8_SET_SMPEN）由 arch/arm/cpu/armv8/start.S 在 EL3 写；次级核不经过 start.S，这几项由各芯片 PSCI 的次级核入口自己写。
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

/* zx279_el3_init 管的三项的现值；CPUACTLR_EL1 是 Cortex-A53 的实现定义寄存器，别的核上不读、记 0（a53 为 0） */
struct zx279_el3_regs {
	unsigned long mdcr_el3;
	unsigned long actlr_el3;
	unsigned long cpuactlr;
	unsigned long a53;
};

static __always_inline void zx279_el3_read(struct zx279_el3_regs *r)
{
	unsigned long midr;

	asm volatile("mrs %0, mdcr_el3" : "=r" (r->mdcr_el3));
	asm volatile("mrs %0, actlr_el3" : "=r" (r->actlr_el3));
	asm volatile("mrs %0, midr_el1" : "=r" (midr));
	r->a53 = (midr & ZX279_MIDR_PART_MASK) == ZX279_MIDR_CORTEX_A53;
	r->cpuactlr = 0;
	if (r->a53)
		asm volatile("mrs %0, s3_1_c15_c2_0" : "=r" (r->cpuactlr));
}

/* 启动核进入 U-Boot、做 zx279_el3_init 之前的现值（cpu.c 的 arch_cpu_init 在重定位之前写；放 .data，随映像一起搬到重定位后的位置）；valid 为 0 表示没在 EL3 进入、没读 */
struct zx279_el3_inherited {
	struct zx279_el3_regs regs;
	unsigned long valid;
};
extern struct zx279_el3_inherited zx279_el3_inherited;

#endif
