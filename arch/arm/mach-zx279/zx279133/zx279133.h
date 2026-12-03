// SPDX-License-Identifier: GPL-2.0
/*
 * ZX279133 的 GICv3 安全侧初始化。
 * 基址与遍历规则取自本机运行期 DT；初始化序列来自 ZX279131 原厂 PSCI 的亲验反汇编，尚未在 ZX279133 真机验证。
 * 整机复位序列取自同 SoC 的 SR1010 U-Boot 2021.01（package/firmware/zte/flies/sr1010-uboot.bin，文件偏移 0x73b5c–0x73ba8）：芯片版本 0x425c/0x425d 分支先读改写 TOPCRM+0x208 置 bit0，再写 TOPCRM+0x204 = 1。F7615MV3 的原厂 DT 同样声明 reboot@10e10204、bit=0，SK-D840N 同族 DT 也一致；0x425b 分支的 +0x04/+0x48 不用于本板。序列尚未在 F7615MV3 真机验证。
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
#define ZX279133_ICC_SRE_SRE_ENABLE	0x9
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
	asm volatile("msr " __stringify(ICC_SRE_EL3) ", %0" : : "r" (v | ZX279133_ICC_SRE_SRE_ENABLE));
	isb();
	asm volatile("msr " __stringify(ICC_CTLR_EL3) ", xzr");
	isb();
}

#endif
