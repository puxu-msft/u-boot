/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX279131 的 SoC 序列：整机复位（U-Boot 自己的 reset_cpu() 与 EL3 上的 PSCI SYSTEM_RESET 共用，外加两者之间传递 TOPCRM 基址的安全段变量）与 GICv3 的安全侧初始化（交给 OS 前在 EL3 执行）。
 *
 * 整机复位序列照搬原厂，两处一致：原厂 U-Boot 的 reset_cpu()（原厂 u-boot 分区文件偏移 0x3538，由 do_reset 在 0x49a0 调用；原厂 U-Boot 运行在 EL3）与原厂 PSCI 的 SYSTEM_RESET（文件偏移 0x3bc7c–0x3bcac）都是先往 TOPCRM+0x04 写 0x103、再往 TOPCRM+0x48 写 1。两个寄存器各位的含义没有原厂文档，只按序列照写。
 */
#ifndef __MACH_ZX279131_LOCAL_H
#define __MACH_ZX279131_LOCAL_H

#include <asm/gic.h>
#include <asm/io.h>
#include <linux/errno.h>
#include <linux/stringify.h>
#include <linux/types.h>

#define ZX279131_TOPCRM_RESET_CFG	0x04
#define ZX279131_TOPCRM_RESET_CFG_VAL	0x103
#define ZX279131_TOPCRM_RESET_TRIGGER	0x48

/* 必须内联：PSCI 服务端在 Linux 运行期间执行，那时 U-Boot 主体已被 Linux 覆盖，只能用 ._secure.text 里的代码 */
static __always_inline void zx279131_topcrm_reset(uintptr_t topcrm)
{
	writel(ZX279131_TOPCRM_RESET_CFG_VAL, (void *)(topcrm + ZX279131_TOPCRM_RESET_CFG));
	writel(1, (void *)(topcrm + ZX279131_TOPCRM_RESET_TRIGGER));
	dsb();
}

/* 控制 DT 里 compatible = "zte,zx279131-topcrm" 节点的物理基址；没有这个节点时返回 0（QEMU 变体把它指到一块 RAM，供核对写入序列） */
uintptr_t zx279131_topcrm_base(void);

/* 停住包处理器（PP）的 DMA：关收包、照原厂 pon_reset 复位 PP 与交换（netfabric.c）。返回 1 停过，0 时钟位没全置上（PP 闲着、什么都没写），-ENODEV 控制 DT 缺 netfabric 或 TOPCRM 节点 */
int zx279131_netfabric_quiesce(void);

/* PSCI 服务端用的 TOPCRM 物理基址（psci.c，在安全段里）：引导 OS 前由 psci_update_dt()（init.c）从控制 DT 抄进来，随安全段一起保留；服务端以 PC 相对寻址访问它。是 0 时 SYSTEM_RESET 只停在 wfi */
extern uintptr_t zx279131_psci_topcrm;

/*
 * PSCI 服务端的每核表与 SYSTEM_OFF 要停的看门狗（psci.c，在安全段里）。同 zx279131_psci_topcrm，引导 OS 前由 psci_update_dt()（init.c 的 zx279131_psci_fill_cpus、zx279131_psci_fill_wdts）从控制 DT 填好：每核一项取自 /cpus 下的 cpu 节点（reg 是 MPIDR 的亲和域；只支持一个簇、Aff0 小于 CONFIG_ARMV8_PSCI_NR_CPUS，与 psci.S 的 psci_get_cpu_id 按 Aff0 分安全栈一致），次级核的放行邮箱取自它的 cpu-release-addr（enable-method = "spin-table"）；看门狗取自没被禁用的 compatible = "zte,zx279131-watchdog" 节点。
 * state 取 PSCI AFFINITY_INFO 的值（PSCI_AFFINITY_LEVEL_ON/OFF/ON_PENDING），启动核填 ON、其余填 OFF。parked 为 0 表示这颗核还停在片上掩膜 ROM 的等待循环里，第一次 CPU_ON 经 release 邮箱放行；为 1 表示已经离开掩膜 ROM（启动核本来就不在 ROM 里），停在本服务端的 EL3 等待循环里（CPU_OFF 之后），再放行只改 state 再 sev。
 * 这些字段在 Linux 运行期间由两颗核在 EL3、MMU 关着时读写（数据访问按 Device-nGnRnE），不经缓存；先后由 dsb/dmb 保证（psci.c）。
 */
#ifdef CONFIG_ARMV8_PSCI
#define ZX279131_PSCI_MAX_WDTS		2

/* MPIDR_EL1 的亲和域：Aff3（bit32–39）与 Aff2..Aff0（bit0–23）；每核表里的 mpidr 只存这几位 */
#define ZX279131_MPIDR_AFF_MASK		0xff00ffffffULL

struct zx279131_psci_cpu {
	u64 mpidr;
	u64 release;
	u64 entry;
	u64 context;
	u32 state;
	u32 parked;
};

extern struct zx279131_psci_cpu zx279131_psci_cpus[CONFIG_ARMV8_PSCI_NR_CPUS];
extern u32 zx279131_psci_ncpus;
extern uintptr_t zx279131_psci_wdt[ZX279131_PSCI_MAX_WDTS];
#endif

/*
 * GICv3 的安全侧初始化，照原厂 PSCI（原厂 u-boot 分区文件偏移 0x3beb8 与 0x3bf80；原厂在引导 OS 的路径上、交给内核之前执行）。
 * 只在 GIC 是双安全态（GICD_CTLR.DS=0）时做分发器与重分发器这两部分：那时中断复位后在安全的组 0，非安全的 OS 改不了分组，只能由 EL3 分好。DS=1（单安全态：GIC 没有安全扩展，或安全扩展被关掉）时这两部分一笔都不写：分组、重分发器唤醒与组使能非安全的 OS 自己能做、Linux 也自己做（drivers/irqchip/irq-gic-v3.c 的 gic_dist_init、gic_cpu_init、gic_enable_redist），GICD_CTLR 的 bit2、bit5 这时又是 RES0。F7610M 真机实测 DS=1（原厂提示符下 GICD_CTLR=0x53，devices/openwrt/zte-f7610m 的 docs/06-SECURE-BOOT-UNLOCK.md §4.5“实测”），来自硬件：软件侧的写入方（原厂各级与片上掩膜 ROM）都核过、没有写它的；GIC 集成时只有单安全态还是 DS 复位值为 1，GICD_TYPER.SecurityExtn 在 DS=1 时读 0，区分不了。别的板子或别的 GIC 配置可能是 DS=0，所以这里运行时读 DS 决定，不按芯片写死。DS=0 时写的内容与原厂相同，次序与等待按 GICv3 规范（IHI0069G §12.9.4）补齐（“ARE 先于组使能”这一段与 TF-A 的 gicv3_distif_init 同序）：
 *   分发器：GICD_CTLR.ARE_S 没置位时（GIC-500 编进了 GICv2 兼容时复位后可写），读改写先清掉三个组使能、等 RWP，再置上 ARE_S|ARE_NS、等 RWP，其余位保留——ARE 从 0 变 1 时组使能必须都是 0，否则 UNPREDICTABLE，ARE 从 1 变 0 同样 UNPREDICTABLE，所以不整值写；只看 ARE_S：它是 1 时 ARE_NS 读恒为 1，单安全态（DS=1）视图里这一位就是 ARE。ARE_S 生效前 GICR_IGROUPR0 是 RES0，写了不算数。原厂一次写 0x37、不等 RWP。
 *   SPI 全部设成非安全组 1（GICD_IGROUPRn 全 1、GICD_IGRPMODRn 全 0）。原厂的循环写 IGROUPR1..IGROUPR(ITLinesNumber-1)、ITLinesNumber 为 1 时一个不写，按 GICv3 规范少了最后 32 个 SPI；这里照规范写到 IGROUPR(ITLinesNumber)，多设成非安全组 1 的只是原厂也没让安全世界用的中断。
 *   重分发器（每个核一个，原厂按 GICR_TYPER 逐个走到 Last）：清 GICR_WAKER.ProcessorSleep 并等 ChildrenAsleep 清零，SGI/PPI 设成非安全组 1（GICR_IGROUPR0 全 1、GICR_IGRPMODR0 全 0）；帧距 128 KiB，带 VLPI 帧（GICR_TYPER.VLPIS）时 256 KiB。遍历不越过控制 DT 给的重分发器区。
 *   最后 GICD_CTLR = 0x37（ARE_S、ARE_NS、EnableGrp0、EnableGrp1NS、EnableGrp1S），等 RWP。
 *   本核的 CPU 接口（zx279131_gic_secure_percpu）：ICC_SRE_EL3 |= SRE | DFB | DIB | Enable（SRE 用系统寄存器接口，DFB、DIB 关掉旧式 FIQ/IRQ 旁路，Enable 让 EL2 能用 ICC_SRE_EL2），ICC_CTLR_EL3 = 0。四位同 TF-A 的 gicv3_cpuif_enable；启动核在原厂提示符下已读到 0xf（原厂 TPL 置的），原厂 PSCI 对次级核只或上 SRE | Enable，这里两颗核都或上四位，交给内核时一致。
 * DS=0 时不做的话中断分组停在复位值（规范 §12.9.13、§12.11.12：GICD_IGROUPR<n>（n>0，即 SPI）热复位为 0 即安全组 0，GICD_IGROUPR0 与 GICR_IGROUPR0 热复位为 UNKNOWN），非安全的 Linux 改不了分组，收不到定时器与外设中断。本核 CPU 接口那部分两种安全态都做：ICC_SRE_EL3.Enable 决定 EL2 能不能用 ICC_SRE_EL2，只有 EL3 写得了。必须在 EL3 执行（ICC_*_EL3 与安全视图的 GICD_CTLR），且只在 CPU 有 GIC 系统寄存器接口时执行（ID_AA64PFR0_EL1.GIC 非 0，原厂同样先判这一位）。
 * 每次等待最多读 ZX279131_GIC_POLL_LIMIT 次（此时 MMU 已关、没有可用的计时），超了返回 -ETIMEDOUT；重分发器区走完还没见到 Last 返回 -EINVAL。
 */
#define ZX279131_GICD_CTLR_ENABLES	0x7			/* EnableGrp0、EnableGrp1NS、EnableGrp1S */
#define ZX279131_GICD_CTLR_ARE_S	BIT(4)
#define ZX279131_GICD_CTLR_ARE		(BIT(4) | BIT(5))	/* ARE_S、ARE_NS */
#define ZX279131_GICD_CTLR_DS		BIT(6)
#define ZX279131_GICD_CTLR_SECURE	0x37
#define ZX279131_GICD_CTLR_RWP		BIT(31)
#define ZX279131_GICR_WAKER_SLEEP	BIT(1)
#define ZX279131_GICR_WAKER_ASLEEP	BIT(2)
#define ZX279131_GICR_TYPER_VLPIS	BIT(1)
#define ZX279131_GICR_TYPER_LAST	BIT(4)
#define ZX279131_GICR_SGI_FRAME		0x10000
#define ZX279131_ICC_SRE_EL3_BITS	0xf			/* SRE、DFB、DIB、Enable */
#define ZX279131_GIC_POLL_LIMIT		10000000

static __always_inline bool zx279131_gic_wait_clear(uintptr_t reg, u32 mask)
{
	u32 n;

	for (n = 0; n < ZX279131_GIC_POLL_LIMIT; n++)
		if (!(readl((void *)reg) & mask))
			return true;
	return false;
}

static __always_inline int zx279131_gic_secure_init(uintptr_t gicd, uintptr_t gicr, size_t gicr_size)
{
	uintptr_t gicr_end = gicr + gicr_size;
	u32 itlines = readl((void *)(gicd + GICD_TYPER)) & 0x1f;
	u32 ctlr = readl((void *)(gicd + GICD_CTLR));
	u32 typer, i;

	if (ctlr & ZX279131_GICD_CTLR_DS)
		return 0;
	if (!(ctlr & ZX279131_GICD_CTLR_ARE_S)) {
		ctlr &= ~(ZX279131_GICD_CTLR_ENABLES | ZX279131_GICD_CTLR_RWP);
		writel(ctlr, (void *)(gicd + GICD_CTLR));
		if (!zx279131_gic_wait_clear(gicd + GICD_CTLR, ZX279131_GICD_CTLR_RWP))
			return -ETIMEDOUT;
		writel(ctlr | ZX279131_GICD_CTLR_ARE, (void *)(gicd + GICD_CTLR));
		if (!zx279131_gic_wait_clear(gicd + GICD_CTLR, ZX279131_GICD_CTLR_RWP))
			return -ETIMEDOUT;
	}
	do {
		if (gicr >= gicr_end || gicr_end - gicr < 0x20000)
			return -EINVAL;
		writel(readl((void *)(gicr + GICR_WAKER)) & ~ZX279131_GICR_WAKER_SLEEP, (void *)(gicr + GICR_WAKER));
		dsb();
		isb();
		if (!zx279131_gic_wait_clear(gicr + GICR_WAKER, ZX279131_GICR_WAKER_ASLEEP))
			return -ETIMEDOUT;
		typer = readl((void *)(gicr + GICR_TYPER));
		writel(~0U, (void *)(gicr + ZX279131_GICR_SGI_FRAME + GICR_IGROUPRn));
		writel(0, (void *)(gicr + ZX279131_GICR_SGI_FRAME + GICR_IGROUPMODRn));
		gicr += (typer & ZX279131_GICR_TYPER_VLPIS) ? 0x40000 : 0x20000;
	} while (!(typer & ZX279131_GICR_TYPER_LAST));
	for (i = 1; i <= itlines; i++) {
		writel(~0U, (void *)(gicd + GICD_IGROUPRn + 4 * i));
		writel(0, (void *)(gicd + GICD_IGROUPMODRn + 4 * i));
	}
	writel(ZX279131_GICD_CTLR_SECURE, (void *)(gicd + GICD_CTLR));
	if (!zx279131_gic_wait_clear(gicd + GICD_CTLR, ZX279131_GICD_CTLR_RWP))
		return -ETIMEDOUT;
	return 0;
}

static __always_inline void zx279131_gic_secure_percpu(void)
{
	u64 v;

	asm volatile("mrs %0, " __stringify(ICC_SRE_EL3) : "=r" (v));
	asm volatile("msr " __stringify(ICC_SRE_EL3) ", %0" : : "r" (v | ZX279131_ICC_SRE_EL3_BITS));
	isb();
	asm volatile("msr " __stringify(ICC_CTLR_EL3) ", xzr");
	isb();
}

#endif
