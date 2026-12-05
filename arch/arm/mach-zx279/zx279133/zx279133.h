// SPDX-License-Identifier: GPL-2.0
/*
 * ZX279133 的 GICv3 安全侧初始化。
 * 基址与遍历规则取自本机运行期 DT；初始化序列来自 ZX279131 原厂 PSCI 的亲验反汇编，2026-12-05 在 F7615MV3 真机上验证（两颗重分发器都被内核找到，设备 docs/08-EL3-CHAINLOAD-ANALYSIS.md §10.3）。
 * 整机复位序列取自同 SoC 的 SR1010 U-Boot 2021.01（package/firmware/zte/flies/sr1010-uboot.bin，文件偏移 0x73b5c–0x73ba8）：芯片版本 0x425c/0x425d 分支先读改写 TOPCRM+0x208 置 bit0，再写 TOPCRM+0x204 = 1。F7615MV3 的原厂 DT 同样声明 reboot@10e10204、bit=0，SK-D840N 同族 DT 也一致；0x425b 分支的 +0x04/+0x48 不用于本板。reset_cpu 已真机验证（设备 docs/08-EL3-CHAINLOAD-ANALYSIS.md §9），PSCI SYSTEM_RESET 2026-12-05 真机验证（docs/08 §10）。
 */
#ifndef __MACH_ZX279133_LOCAL_H
#define __MACH_ZX279133_LOCAL_H

#include <asm/gic.h>
#include <asm/io.h>
#include <linux/errno.h>
#include <linux/stringify.h>
#include <linux/types.h>

#define ZX279133_TOPCRM_RESET_GATE	0x208
#define ZX279133_TOPCRM_RESET_TRIGGER	0x204
/* USB 时钟门控（原厂运行期 DT 的 top_clk_gate3 @ TOPCRM+0x3c：bit4 usb_pclk、bit5 usb_cci_aclk、bit6 usb_aclk；置 1 为开，同 OpenWrt 的 100-clk-zx279133.patch） */
#define ZX279133_TOPCRM_USB_GATE	0x3c
#define ZX279133_TOPCRM_USB_GATES	(BIT(4) | BIT(5) | BIT(6))

static __always_inline void zx279133_topcrm_reset(uintptr_t topcrm)
{
	u32 value = readl((void *)(topcrm + ZX279133_TOPCRM_RESET_GATE));

	writel(value | 1, (void *)(topcrm + ZX279133_TOPCRM_RESET_GATE));
	dsb();
	writel(1, (void *)(topcrm + ZX279133_TOPCRM_RESET_TRIGGER));
	dsb();
}

uintptr_t zx279133_topcrm_base(void);
extern uintptr_t zx279133_psci_topcrm;

#ifdef CONFIG_ARMV8_PSCI
/* MPIDR_EL1 的亲和域：Aff3（bit32–39）与 Aff2..Aff0（bit0–23）；每核表里的 mpidr 只存这几位 */
#define ZX279133_MPIDR_AFF_MASK		0xff00ffffffULL

/*
 * PSCI 服务端的每核表（psci.c，在安全段里）。引导 OS 前由 psci_update_dt()（init.c 的 zx279133_psci_fill_cpus）按控制 DT 的 /cpus 填好：每核一项，reg 是 MPIDR 的亲和域（只支持一个簇、Aff0 小于 CONFIG_ARMV8_PSCI_NR_CPUS，与 psci.S 按 Aff0 分安全栈一致）；次级核的放行地址取自它的 cpu-release-addr（enable-method = "spin-table"）。
 * state 取 PSCI AFFINITY_INFO 的值（PSCI_AFFINITY_LEVEL_ON/OFF/ON_PENDING），启动核填 ON、其余填 OFF。parked 为 1 表示这颗核已经在本服务端的 EL3 等待循环里（psci_entry.S 的次级核入口 → psci.c 的 zx279133_psci_secondary_main），CPU_ON 只改 state 再 sev；启动核本来就由我们管，也填 1。次级核由 psci_arch_init() 在交给 OS 之前经放行地址一次性接进来（init.c 的 zx279133_psci_park_secondaries）；没接进来的核 parked 留 0，CPU_ON 回 INTERNAL_FAILURE。
 * 这些字段在 Linux 运行期间由两颗核在 EL3、MMU 关着时读写（数据访问按 Device-nGnRnE），不经缓存；先后由 dsb/dmb 保证（psci.c）。
 * Linux 以 /memreserve/ 保留安全段、按可缓存映射它，EL3 按不缓存访问，这依赖 Cortex-A53 的不缓存访问不查缓存（Cortex-A53 TRM 6.2）；换到会查缓存的核时要把安全段改成 reserved-memory 加 no-map。
 */
struct zx279133_psci_cpu {
	u64 mpidr;
	u64 release;
	u64 entry;
	u64 context;
	u32 state;
	u32 parked;
};

/*
 * 启动核交给 OS 前在 EL3 上的逐核控制寄存器（psci.c，在安全段里），由 psci_arch_init() 读启动核的现值存进来，次级核进非安全世界之前照写（zx279133_psci_percpu_restore），两颗核交给 Linux 时一致。CNTFRQ_EL0 在启动核上由 start.S 按 CONFIG_COUNTER_FREQUENCY 写（真机 25 MHz；QEMU 变体不设，沿用 QEMU 给的值），照抄它，QEMU 里也对；CPUECTLR_EL1 照抄启动核并强制置 SMPEN。MDCR_EL3、ACTLR_EL3 与 CPUACTLR_EL1 的勘误位不照抄，两颗核各自经 el3.h 的 zx279_el3_init 写定值。
 * CPUECTLR_EL1 是 Cortex-A53 的实现定义寄存器，只在启动核是 A53 时读写（a53 非 0）。
 */
struct zx279133_psci_percpu {
	u64 cntfrq;
	u64 cpuectlr;
	u64 a53;
};

extern struct zx279133_psci_cpu zx279133_psci_cpus[CONFIG_ARMV8_PSCI_NR_CPUS];
extern u32 zx279133_psci_ncpus;
extern struct zx279133_psci_percpu zx279133_psci_percpu_boot;

/* psci_entry.S：次级核的 EL3 入口，放行地址里写的就是它 */
void __noreturn zx279133_psci_secondary_entry(void);
#endif

#define ZX279133_GICD_CTLR_ENABLES	0x7
#define ZX279133_GICD_CTLR_ARE_S	BIT(4)
#define ZX279133_GICD_CTLR_ARE	(BIT(4) | BIT(5))
#define ZX279133_GICD_CTLR_SECURE	0x37
#define ZX279133_GICD_CTLR_RWP	BIT(31)
#define ZX279133_GICR_WAKER_SLEEP	BIT(1)
#define ZX279133_GICR_WAKER_ASLEEP	BIT(2)
#define ZX279133_GICR_TYPER_VLPIS	BIT(1)
#define ZX279133_GICR_TYPER_LAST	BIT(4)
#define ZX279133_GICR_SGI_FRAME	0x10000
#define ZX279133_ICC_SRE_EL3_BITS	0xf	/* SRE、DFB、DIB、Enable：同原厂（U+0x1b64、S:0x211928）、SR1010 与主线 gic_64.S；DFB、DIB 关掉 IRQ/FIQ 旁路 */
#define ZX279133_GIC_POLL_LIMIT	10000000

static __always_inline bool zx279133_gic_wait_clear(uintptr_t reg, u32 mask)
{
	u32 n;

	for (n = 0; n < ZX279133_GIC_POLL_LIMIT; n++)
		if (!(readl((void *)reg) & mask))
			return true;
	return false;
}

static __always_inline int zx279133_gic_secure_init(uintptr_t gicd, uintptr_t gicr, size_t gicr_size)
{
	uintptr_t gicr_end = gicr + gicr_size;
	u32 itlines = readl((void *)(gicd + GICD_TYPER)) & 0x1f;
	u32 ctlr = readl((void *)(gicd + GICD_CTLR));
	u32 typer, i;

	if (!(ctlr & ZX279133_GICD_CTLR_ARE_S)) {
		ctlr &= ~(ZX279133_GICD_CTLR_ENABLES | ZX279133_GICD_CTLR_RWP);
		writel(ctlr, (void *)(gicd + GICD_CTLR));
		if (!zx279133_gic_wait_clear(gicd + GICD_CTLR, ZX279133_GICD_CTLR_RWP))
			return -ETIMEDOUT;
		writel(ctlr | ZX279133_GICD_CTLR_ARE, (void *)(gicd + GICD_CTLR));
		if (!zx279133_gic_wait_clear(gicd + GICD_CTLR, ZX279133_GICD_CTLR_RWP))
			return -ETIMEDOUT;
	}
	do {
		if (gicr >= gicr_end || gicr_end - gicr < 0x20000)
			return -EINVAL;
		writel(readl((void *)(gicr + GICR_WAKER)) & ~ZX279133_GICR_WAKER_SLEEP, (void *)(gicr + GICR_WAKER));
		dsb();
		isb();
		if (!zx279133_gic_wait_clear(gicr + GICR_WAKER, ZX279133_GICR_WAKER_ASLEEP))
			return -ETIMEDOUT;
		typer = readl((void *)(gicr + GICR_TYPER));
		writel(~0U, (void *)(gicr + ZX279133_GICR_SGI_FRAME + GICR_IGROUPRn));
		writel(0, (void *)(gicr + ZX279133_GICR_SGI_FRAME + GICR_IGROUPMODRn));
		gicr += (typer & ZX279133_GICR_TYPER_VLPIS) ? 0x40000 : 0x20000;
	} while (!(typer & ZX279133_GICR_TYPER_LAST));
	for (i = 1; i <= itlines; i++) {
		writel(~0U, (void *)(gicd + GICD_IGROUPRn + 4 * i));
		writel(0, (void *)(gicd + GICD_IGROUPMODRn + 4 * i));
	}
	writel(ZX279133_GICD_CTLR_SECURE, (void *)(gicd + GICD_CTLR));
	if (!zx279133_gic_wait_clear(gicd + GICD_CTLR, ZX279133_GICD_CTLR_RWP))
		return -ETIMEDOUT;
	return 0;
}

static __always_inline void zx279133_gic_secure_percpu(void)
{
	u64 v;

	asm volatile("mrs %0, " __stringify(ICC_SRE_EL3) : "=r" (v));
	asm volatile("msr " __stringify(ICC_SRE_EL3) ", %0" : : "r" (v | ZX279133_ICC_SRE_EL3_BITS));
	isb();
	asm volatile("msr " __stringify(ICC_CTLR_EL3) ", xzr");
	isb();
}

#define ZX279133_MIDR_PART_MASK		0xff0ffff0UL
#define ZX279133_MIDR_CORTEX_A53	0x410fd030UL
#define ZX279133_A53_CPUECTLR_SMPEN	BIT(6)

#ifdef CONFIG_ARMV8_PSCI
/* 启动核在 EL3 上读出 struct zx279133_psci_percpu 的各项（psci_arch_init 调） */
static __always_inline void zx279133_psci_percpu_save(struct zx279133_psci_percpu *p)
{
	u64 midr;

	asm volatile("mrs %0, cntfrq_el0" : "=r" (p->cntfrq));
	asm volatile("mrs %0, midr_el1" : "=r" (midr));
	p->a53 = (midr & ZX279133_MIDR_PART_MASK) == ZX279133_MIDR_CORTEX_A53;
	if (p->a53)
		asm volatile("mrs %0, s3_1_c15_c2_1" : "=r" (p->cpuectlr));	/* CPUECTLR_EL1 */
}

/*
 * 次级核在 EL3 上照写启动核的那几项（必须内联：次级核在 Linux 运行期间也走这里，那时只有安全段可用）。SMPEN 不论启动核读到什么都置上：掩膜 ROM 每次复位都给每颗核置它（ROM 偏移 0x14–0x1c），A53 在开缓存之前必须置位才参与一致性。
 */
static __always_inline void zx279133_psci_percpu_restore(const struct zx279133_psci_percpu *p)
{
	asm volatile("msr cntfrq_el0, %0" : : "r" (p->cntfrq));
	if (p->a53)
		asm volatile("msr s3_1_c15_c2_1, %0" : : "r" (p->cpuectlr | ZX279133_A53_CPUECTLR_SMPEN));
	isb();
}
#endif

#endif
