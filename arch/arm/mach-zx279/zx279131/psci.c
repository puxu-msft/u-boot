// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 在 EL3 上的 PSCI 服务端（CONFIG_ARMV8_PSCI 框架：分发表与 EL3 向量在 arch/arm/cpu/armv8/psci.S）。
 *
 * 为什么由 U-Boot 自己提供：自研 U-Boot 从原厂 U-Boot 提示符直接以 EL3 进入时（pure EL3 路径），VBAR_EL3 是自研 U-Boot 自己的向量；原厂 PSCI 是一块独立的固件，向量在 iRAM 0x202000，只在原厂引导 OS 的路径上才装入（原厂 u-boot 分区文件偏移 0x1a40 把 PSCI 块拷到 iRAM 0x200000 再调用它——这处落在文件 [0x800,0x2800) 的 TPL 密文里，指令要看解密件，即 devices/openwrt/zte-f7610m 的 build/secure-boot/adversarial/uboot-tpl-decrypted.bin 偏移 0x1240，地址口径见 docs/06-SECURE-BOOT-UNLOCK.md §4.5；块里设 VBAR_EL3 的 msr 在明文区的 0x3e2b8），原厂提示符下实测 VBAR_EL3 = 0x9fd86800（原厂 U-Boot 重定位后的普通异常向量）。所以 EL3 路径引导 Linux 时，内核的 SMC 只能由这里接。
 * 生效范围：bootm 在 EL3 时由 armv8_setup_psci() 把 VBAR_EL3 换成 psci.S 的向量，psci_update_dt()（init.c）同样只在 EL3 时改写目标 DT 的 psci 节点、保留安全段，并把 TOPCRM 基址、每核表与看门狗基址抄进安全段；EL1、EL2 入口时两者都不动，目标 DT 的 psci 节点原样交给原厂（或不存在）的 EL3 固件。
 * 安全段不搬家（没有 ARMV8_SECURE_BASE）：它随 U-Boot 重定位到 u-boot,relocation-limit 之下，落在 Linux 的内存里，由 psci_update_dt() 写进 /memreserve/（含每核的安全栈）。已知边界：日后打开 ARMV8_SECURE_BASE（安全段搬到独立地址）时，init.c 里 psci_update_dt() 对安全段变量的 PC 相对写入、以及 armv8_setup_psci() 经 secure_ram_addr() 调用不在安全段里的 psci_arch_init()，都要改成按搬家后的地址访问。本文件只放安全段里的服务端，只能用安全段里的代码与数据：不调 U-Boot 主体的函数、不用字符串与 switch 跳转表（后两者在 .rodata，不在安全段）、不做结构体整体赋值（可能生成 memcpy 调用）。不包含 asm/system.h：那里是 PSCI 客户端（fwcall.c）的声明，psci_features 等的签名与服务端不同，上游的 armv8 服务端（mach-renesas/psci-rcar64.c 等）同样不包含它。
 *
 * 已实现（PSCI 1.0 要求的全部函数）：PSCI_VERSION（1.0）、PSCI_FEATURES、MIGRATE_INFO_TYPE（没有 Trusted OS）、CPU_ON、CPU_OFF、AFFINITY_INFO、CPU_SUSPEND（只有 standby 一种状态）、SYSTEM_OFF、SYSTEM_RESET（原厂 TOPCRM 序列，见 zx279131.h）。
 *
 * 次级核的放行照原厂（devices/openwrt/zte-f7610m 的 docs/06-SECURE-BOOT-UNLOCK.md §4.5“次级核释放”与“片上掩膜 ROM”，掩膜 ROM 与原厂 PSCI 块的字节亲验）：次级核冷启动后停在片上掩膜 ROM 里（ROM 偏移 0xc8–0xd8：wfe，按 64 位读 iRAM 邮箱 0x20fff0，0 就回去 wfe，非 0 就 br 过去；每颗核复位后先把邮箱清零，ROM 偏移 0xb0–0xb8），不设 SP，VBAR_EL3 指着 ROM 自己的向量（ROM 偏移 0x64–0x68）；原厂 PSCI 写邮箱再 sev，不碰时钟与复位寄存器。这就是 spin-table 协议，控制 DT 用标准绑定描述它（cpu 节点的 enable-method = "spin-table"、cpu-release-addr）。第一次 CPU_ON 把 psci_entry.S 的次级核入口写进邮箱再 sev；次级核离开掩膜 ROM 之后就回不去了（只有复位能让它回到 ROM），所以 CPU_OFF 让它停在本服务端的 EL3 等待循环里（同原厂：原厂 CPU_OFF 也只是让核回到 EL3 的 wfe 循环，不断电），之后的 CPU_ON 只改表项再 sev。
 * 次级核进非安全 EL2 之前做的逐核设置，与启动核在 U-Boot 入口和交给内核前做的相同（zx279131_psci_cpu_init）；进入 EL2 的那一步用与启动核同一个宏（armv8_switch_to_el2_m，psci_entry.S），SCR_EL3、SCTLR_EL2、CPTR、CNTVOFF 两颗核一致，满足 Linux 的 arm64 启动协议对次级核的要求（Documentation/arch/arm64/booting.rst：各核同一异常级、MMU 与 D-cache 关、DAIF 屏蔽、CNTFRQ 与 CNTVOFF 一致、SMPEN 置位、GICv3 系统寄存器接口在 EL3 放开）。
 * 不断电：芯片没有已知的核电源开关，CPU_OFF 与 CPU_SUSPEND 都只让核在 EL3 上 wfe/wfi；SYSTEM_OFF 没有已知的整机断电硬件，只停掉两颗看门狗再让调用核停住，整机仍带电，要拔电再上电才能重新开机（看门狗不停的话 16 秒后整机复位，就成了重启而不是关机）。
 */

#include <config.h>
#include <asm/psci.h>
#include <asm/secure.h>
#include <linux/compiler.h>
#include "../el3.h"
#include "zx279131.h"

/* 来自 PSCI 规范 DEN0022 的 MIGRATE_INFO_TYPE：Trusted OS 不存在，或不需要迁移 */
#define ZX279131_PSCI_TOS_NOT_PRESENT_MP	2

/* CPU_SUSPEND 唯一支持的 power_state：原格式（PSCI_FEATURES 对 CPU_SUSPEND 回 0）下 StateType=0（standby）、PowerLevel=0、StateID=0，即 0 本身 */
#define ZX279131_PSCI_STANDBY			0

/* SCR_EL3 的 IRQ、FIQ 位：置上时物理 IRQ、FIQ 路由到 EL3（CPU_SUSPEND 的 standby 用） */
#define ZX279131_SCR_EL3_IRQ			BIT(1)
#define ZX279131_SCR_EL3_FIQ			BIT(2)

/* 看门狗关闭：原厂内核 watchdog_disable（原厂 vmlinux 0xffffffc000412068，亲验字节）对每颗看门狗 dsb st 后往 LOCK（+0x1c）写 0x12340000（键值、bit0 清 0），只写这一笔；本仓 U-Boot 与 OpenWrt 的看门狗驱动（drivers/watchdog/zx279_lsp1_wdt.c，OpenWrt 的 140-watchdog-zx279133.patch）把这个寄存器叫 LOCK，启用序列最后写 KEY|1，OpenWrt 驱动的 stop 也是这一笔。写了之后硬件是否停止计时没有上机验证过 */
#define ZX279131_WDT_LOCK			0x1c
#define ZX279131_WDT_KEY			0x12340000

uintptr_t __secure_data zx279131_psci_topcrm;
struct zx279131_psci_cpu __secure_data zx279131_psci_cpus[CONFIG_ARMV8_PSCI_NR_CPUS];
u32 __secure_data zx279131_psci_ncpus;
uintptr_t __secure_data zx279131_psci_wdt[ZX279131_PSCI_MAX_WDTS];

/* psci_entry.S */
void __noreturn zx279131_psci_secondary_entry(void);
void __noreturn zx279131_psci_enter_ns(u64 entry, u64 context);
void zx279131_psci_flush_l1(void);

static __always_inline u64 zx279131_psci_self(void)
{
	u64 mpidr;

	asm volatile("mrs %0, mpidr_el1" : "=r" (mpidr));
	return mpidr & ZX279131_MPIDR_AFF_MASK;
}

static struct zx279131_psci_cpu __secure *zx279131_psci_cpu_find(u64 mpidr)
{
	u32 i, n = READ_ONCE(zx279131_psci_ncpus);

	for (i = 0; i < n && i < CONFIG_ARMV8_PSCI_NR_CPUS; i++)
		if (zx279131_psci_cpus[i].mpidr == (mpidr & ZX279131_MPIDR_AFF_MASK))
			return &zx279131_psci_cpus[i];
	return NULL;
}

u32 __secure psci_version(void)
{
	return ARM_PSCI_VER_1_0;
}

int __secure psci_features(u32 function_id, u32 psci_fid)
{
	/* CPU_SUSPEND 回的 0 同时是特性位：bit1=0 原 power_state 格式，bit0=0 不支持 OS 发起模式 */
	if (psci_fid == ARM_PSCI_0_2_FN_PSCI_VERSION ||
	    psci_fid == ARM_PSCI_1_0_FN_PSCI_FEATURES ||
	    psci_fid == ARM_PSCI_0_2_FN_MIGRATE_INFO_TYPE ||
	    psci_fid == ARM_PSCI_0_2_FN_CPU_SUSPEND ||
	    psci_fid == ARM_PSCI_0_2_FN64_CPU_SUSPEND ||
	    psci_fid == ARM_PSCI_0_2_FN_CPU_OFF ||
	    psci_fid == ARM_PSCI_0_2_FN_CPU_ON ||
	    psci_fid == ARM_PSCI_0_2_FN64_CPU_ON ||
	    psci_fid == ARM_PSCI_0_2_FN_AFFINITY_INFO ||
	    psci_fid == ARM_PSCI_0_2_FN64_AFFINITY_INFO ||
	    psci_fid == ARM_PSCI_0_2_FN_SYSTEM_OFF ||
	    psci_fid == ARM_PSCI_0_2_FN_SYSTEM_RESET)
		return ARM_PSCI_RET_SUCCESS;
	return ARM_PSCI_RET_NI;
}

u32 __secure psci_migrate_info_type(void)
{
	return ZX279131_PSCI_TOS_NOT_PRESENT_MP;
}

/*
 * 次级核进非安全 EL2 之前在 EL3 上的逐核设置。启动核的同几项由 U-Boot 入口（cpu.c 的 zx279_el3_init，start.S 的 CNTFRQ 与 SMPEN）和交给内核前（psci_arch_init 的 zx279131_gic_secure_percpu）做；次级核什么都继承不到，这里各做一遍：离开掩膜 ROM 时，ROM 设过的只有 SCTLR_EL3.EE 清 0、CPUECTLR_EL1.SMPEN 置 1、DBGPRCR_EL1 清 0（每颗核，ROM 偏移 0x04–0x28），以及 VBAR_EL3/EL2/EL1 指向 ROM 自己的向量、SCTLR_EL2/EL1 清 0、SCR_EL3 低四位（NS、IRQ、FIQ、EA）置 1、CPTR_EL3 清 0（次级核，0x64–0x98），都不是交给内核要的状态。SCR_EL3、CPTR_EL3/EL2、CNTVOFF_EL2、SCTLR_EL2 由进 EL2 的宏写（psci_entry.S）。
 * GIC：只做本核的 CPU 接口（ICC_SRE_EL3、ICC_CTLR_EL3，只有 EL3 写得了）。分发器与本核的重分发器：DS=0 时启动核交给内核前已全部做完（psci_arch_init 按 GICR_TYPER 走遍所有核的重分发器）；DS=1（F7610M 真机）时由 Linux 在各核上自己做（gic_cpu_init → gic_enable_redist）。
 */
static void __secure zx279131_psci_cpu_init(void)
{
	u64 v;

	zx279_el3_init();
	if (CONFIG_COUNTER_FREQUENCY)
		asm volatile("msr cntfrq_el0, %0" : : "r" ((u64)CONFIG_COUNTER_FREQUENCY));
	asm volatile("mrs %0, s3_1_c15_c2_1" : "=r" (v));	/* CPUECTLR_EL1 */
	asm volatile("msr s3_1_c15_c2_1, %0" : : "r" (v | BIT(6)));	/* SMPEN，同 start.S 的 CONFIG_ARMV8_SET_SMPEN */
	asm volatile("isb" : : : "memory");
	asm volatile("mrs %0, id_aa64pfr0_el1" : "=r" (v));
	if ((v >> 24) & 0xf)
		zx279131_gic_secure_percpu();
}

/*
 * 次级核在 EL3 上的主体：psci_entry.S 的 zx279131_psci_secondary_entry 设好 SCTLR_EL3、VBAR_EL3 与本核的安全栈后调到这里。从掩膜 ROM 第一次放行、和 CPU_OFF 之后再放行，走的都是这一条：做逐核设置，等本核的表项变成 ON_PENDING（第一次放行时 CPU_ON 已经先改好表项再写邮箱，不用等），取出入口与 context，作废本核 I-cache（这颗核以前跑过的内核正文可能已被换掉，例如 kexec），表项改成 ON，进非安全 EL2。
 * 不认识自己（MPIDR 不在表里）时原地 wfi：只有控制 DT 与实际的核对不上才会这样，CPU_ON 只放行表里的核，走不到这里。
 */
void __secure __noreturn zx279131_psci_secondary_main(void)
{
	struct zx279131_psci_cpu *c;
	u64 entry, context;

	zx279131_psci_cpu_init();
	c = zx279131_psci_cpu_find(zx279131_psci_self());
	if (!c)
		for (;;)
			asm volatile("wfi" : : : "memory");
	while (READ_ONCE(c->state) != PSCI_AFFINITY_LEVEL_ON_PENDING)
		asm volatile("wfe" : : : "memory");
	asm volatile("dmb sy" : : : "memory");	/* 先看到 ON_PENDING，再读 CPU_ON 在它之前写好的入口与 context */
	entry = READ_ONCE(c->entry);
	context = READ_ONCE(c->context);
	asm volatile("ic iallu\n\tdsb nsh\n\tisb" : : : "memory");
	WRITE_ONCE(c->state, PSCI_AFFINITY_LEVEL_ON);
	asm volatile("dsb sy" : : : "memory");
	zx279131_psci_enter_ns(entry, context);
}

s32 __secure psci_cpu_on_64(u32 function_id, u64 target_cpu, u64 entry_point, u64 context_id)
{
	struct zx279131_psci_cpu *c = zx279131_psci_cpu_find(target_cpu);
	u32 state, i, n = READ_ONCE(zx279131_psci_ncpus);

	if (!c)
		return ARM_PSCI_RET_INVAL;
	state = READ_ONCE(c->state);
	if (state == PSCI_AFFINITY_LEVEL_ON)
		return ARM_PSCI_RET_ALREADY_ON;
	if (state == PSCI_AFFINITY_LEVEL_ON_PENDING)
		return ARM_PSCI_RET_ON_PENDING;
	/* 还在掩膜 ROM 里：没有邮箱就放行不了；邮箱已非 0 说明在我们之前有人放行过它（复位后 ROM 会清零），它现在在哪、在做什么都不知道，不再动它 */
	if (!c->parked && (!c->release || readq((void *)(uintptr_t)c->release)))
		return ARM_PSCI_RET_INTERNAL_FAILURE;
	WRITE_ONCE(c->entry, entry_point);
	WRITE_ONCE(c->context, context_id);
	asm volatile("dsb sy" : : : "memory");
	WRITE_ONCE(c->state, PSCI_AFFINITY_LEVEL_ON_PENDING);
	asm volatile("dsb sy" : : : "memory");
	if (!c->parked) {
		/* 掩膜 ROM 的等待循环不认是哪颗核，共用同一个邮箱的核会一起离开 ROM：都标成已离开，它们在次级核入口里各等各的 ON_PENDING */
		for (i = 0; i < n && i < CONFIG_ARMV8_PSCI_NR_CPUS; i++)
			if (zx279131_psci_cpus[i].release == c->release)
				zx279131_psci_cpus[i].parked = 1;
		writeq((u64)(uintptr_t)zx279131_psci_secondary_entry, (void *)(uintptr_t)c->release);
		asm volatile("dsb sy" : : : "memory");
	}
	asm volatile("sev" : : : "memory");
	return ARM_PSCI_RET_SUCCESS;
}

s32 __secure psci_cpu_on(u32 function_id, u32 target_cpu, u32 entry_point, u32 context_id)
{
	return psci_cpu_on_64(function_id, target_cpu, entry_point, context_id);
}

/*
 * 调用核自己停：先把本核 L1 数据缓存里的脏行写回并作废（核没断电、SMPEN 仍置着，脏行本来也一致；但下次进内核时 MMU 与 D-cache 关着，非缓存访问不查本核 L1，残留的脏行之后被逐出会盖掉别人写进内存的新内容），表项改成 OFF，再回到次级核入口：重设 VBAR_EL3 与栈，在 EL3 的 wfe 循环里等下一次 CPU_ON。不返回。
 */
s32 __secure psci_cpu_off(void)
{
	struct zx279131_psci_cpu *c = zx279131_psci_cpu_find(zx279131_psci_self());

	if (!c)
		return ARM_PSCI_RET_DENIED;
	zx279131_psci_flush_l1();
	WRITE_ONCE(c->state, PSCI_AFFINITY_LEVEL_OFF);
	asm volatile("dsb sy" : : : "memory");
	zx279131_psci_secondary_entry();
}

s32 __secure psci_affinity_info_64(u32 function_id, u64 target_affinity, u64 lowest_affinity_level)
{
	struct zx279131_psci_cpu *c;

	/* 只有核这一级（两颗核同一个簇，没有可单独报告的簇级状态） */
	if (lowest_affinity_level)
		return ARM_PSCI_RET_INVAL;
	c = zx279131_psci_cpu_find(target_affinity);
	if (!c)
		return ARM_PSCI_RET_INVAL;
	return READ_ONCE(c->state);
}

s32 __secure psci_affinity_info(u32 function_id, u32 target_affinity, u32 lowest_affinity_level)
{
	return psci_affinity_info_64(function_id, target_affinity, lowest_affinity_level);
}

/*
 * standby：在 EL3 上 wfi，醒来返回 SUCCESS，叫醒它的中断回到非安全世界照常处理。只有这一种状态，其余 power_state 回 INVALID_PARAMETERS。
 * 交给内核后 SCR_EL3.IRQ、FIQ 是 0，非安全世界的中断路由到 EL2/EL1，比当前的 EL3 低；这样的中断能不能把 EL3 上的 wfi 叫醒，架构不作保证。所以照 TF-A 的平台 standby（plat/arm/board/fvp/fvp_pm.c 的 fvp_cpu_standby）在 wfi 前临时置上这两位，把中断改成路由到 EL3：两位都置，GICv3 亲和路由下非安全组 1 在 EL3 上以 FIQ 送达（GICD_CTLR.DS=0 时），单安全态或 GICv2 下是 IRQ。DAIF 在 EL3 上屏蔽着（psci.S 的 psci_enter），中断只当唤醒事件、不在 EL3 上被接收，醒来后还原 SCR_EL3，中断仍挂着，回到非安全世界后照常进内核。
 */
s32 __secure psci_cpu_suspend_64(u32 function_id, u64 power_state, u64 entry_point, u64 context_id)
{
	u64 scr;

	if (power_state != ZX279131_PSCI_STANDBY)
		return ARM_PSCI_RET_INVAL;
	asm volatile("mrs %0, scr_el3" : "=r" (scr));
	asm volatile("msr scr_el3, %0\n\tisb" : : "r" (scr | ZX279131_SCR_EL3_IRQ | ZX279131_SCR_EL3_FIQ) : "memory");
	asm volatile("dsb sy\n\twfi" : : : "memory");
	asm volatile("msr scr_el3, %0\n\tisb" : : "r" (scr) : "memory");
	return ARM_PSCI_RET_SUCCESS;
}

s32 __secure psci_cpu_suspend(u32 function_id, u32 power_state, u32 entry_point, u32 context_id)
{
	return psci_cpu_suspend_64(function_id, power_state, entry_point, context_id);
}

/* 没有整机断电硬件：停掉控制 DT 里的看门狗（序列见 ZX279131_WDT_KEY），调用核在 EL3 屏蔽着中断停住。别的核由调用方先停（Linux 关机时 smp_send_stop 已让它们在内核里停住），这里不管 */
void __secure psci_system_off(void)
{
	u32 i;

	for (i = 0; i < ZX279131_PSCI_MAX_WDTS; i++) {
		if (!zx279131_psci_wdt[i])
			continue;
		asm volatile("dsb st" : : : "memory");
		writel(ZX279131_WDT_KEY, (void *)(zx279131_psci_wdt[i] + ZX279131_WDT_LOCK));
	}
	asm volatile("dsb sy" : : : "memory");
	for (;;)
		asm volatile("wfi" : : : "memory");
}

void __secure psci_system_reset(void)
{
	if (zx279131_psci_topcrm)
		zx279131_topcrm_reset(zx279131_psci_topcrm);
	/* 基址没抄进来（控制 DT 缺 TOPCRM 节点，check_image.py 的门禁要求它在）或写入没起作用时停在这里。U-Boot 交给内核时看门狗在跑（WATCHDOG_AUTOSTART，引导路径上只有 reset_cpu() 停喂），之后归 Linux 管：OpenWrt 的看门狗驱动在重启通知里停狗（watchdog_stop_on_reboot），目标 DT 给了 zte,restart-watchdog 时它的重启处理（优先级 192）先于 PSCI（129）、自己把超时改成 1 秒再等复位，所以从 Linux 走到这里且停住时，有没有看门狗兜底看 Linux 侧最后一次怎样设的狗 */
	for (;;)
		asm volatile("wfi" : : : "memory");
}
