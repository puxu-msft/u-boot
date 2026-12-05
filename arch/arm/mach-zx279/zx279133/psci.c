// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279133 在 EL3 上的 PSCI 服务端（CONFIG_ARMV8_PSCI 框架：分发表与 EL3 向量在 arch/arm/cpu/armv8/psci.S）。
 *
 * 自研 U-Boot 从原厂 U-Boot 提示符以 EL3 进入时，VBAR_EL3 是 U-Boot 自己的向量；引导 Linux 前由 armv8_setup_psci() 接入本服务端，psci_update_dt() 改写目标 DT 的 psci 节点、保留安全段，并把 TOPCRM 基址与每核表填进安全段。
 * 已实现：PSCI_VERSION（1.0）、PSCI_FEATURES、MIGRATE_INFO_TYPE（没有 Trusted OS）、CPU_ON、CPU_OFF、AFFINITY_INFO、SYSTEM_RESET（TOPCRM+0x208/+0x204，序列依据见 zx279133.h）。CPU_SUSPEND、SYSTEM_OFF 不宣告支持。
 * 安全段不搬家（没有 ARMV8_SECURE_BASE），随 U-Boot 重定位到 u-boot,relocation-limit 之下，由目标 DT 的 /memreserve/ 保护（含每核的安全栈）。服务端只能使用安全段里的代码与数据：不调用 U-Boot 主体函数、不用字符串与 switch 跳转表（在 .rodata）、不做结构体整体赋值（可能生成 memcpy 调用）。
 *
 * 次级核：本机经“原厂 U-Boot 提示符 → standalone bootm → 自研 U-Boot”进入时，cpu1 停在原厂 U-Boot 2021.01 的 _start 里 MULTIENTRY 等待环上（EL3：wfe，按 64 位读 iRAM 0x204000，非 0 就 br 过去），原厂 standalone bootm 不碰它；放行协议就是 spin-table，控制 DT 的 cpu@1 用标准绑定描述（enable-method = "spin-table"、cpu-release-addr）。字节证据见设备 docs/09-SECONDARY-CPU-PSCI.md §2.2–§2.3。
 * 放行时机：交给 OS 之前，psci_arch_init() 在 GIC 安全侧初始化之后把次级核入口（psci_entry.S）写进放行地址再 sev（init.c 的 zx279133_psci_park_secondaries），次级核从此停在本服务端的 EL3 等待循环里（zx279133_psci_secondary_main），Linux 运行期间不再依赖原厂 DDR 里的代码。之后 CPU_ON 只改表项再 sev；CPU_OFF 让调用核回到同一个等待循环（不断电：PCU 断电序列见设备 docs/08 §10 的升级路径）。
 * 次级核进非安全 EL2 之前，MDCR_EL3、ACTLR_EL3 与 A53 勘误 855873 照启动核在 U-Boot 入口那样写定值（../el3.h 的 zx279_el3_init），CNTFRQ_EL0 与 CPUECTLR_EL1 照抄启动核（zx279133.h 的 zx279133_psci_percpu_restore），本核 GIC CPU 接口照启动核在 psci_arch_init 里那样做；进 EL2 用与启动核同一个宏（psci_entry.S 的 armv8_switch_to_el2_m），SCR_EL3、SCTLR_EL2、CPTR、CNTVOFF 两颗核一致。
 */
#include <config.h>
#include <asm/psci.h>
#include <asm/secure.h>
#include <linux/compiler.h>
#include "../el3.h"
#include "zx279133.h"

#define ZX279133_PSCI_TOS_NOT_PRESENT_MP	2

uintptr_t __secure_data zx279133_psci_topcrm;
struct zx279133_psci_cpu __secure_data zx279133_psci_cpus[CONFIG_ARMV8_PSCI_NR_CPUS];
u32 __secure_data zx279133_psci_ncpus;
struct zx279133_psci_percpu __secure_data zx279133_psci_percpu_boot;

/* psci_entry.S */
void __noreturn zx279133_psci_enter_ns(u64 entry, u64 context);
void zx279133_psci_flush_l1(void);

static __always_inline u64 zx279133_psci_self(void)
{
	u64 mpidr;

	asm volatile("mrs %0, mpidr_el1" : "=r" (mpidr));
	return mpidr & ZX279133_MPIDR_AFF_MASK;
}

static struct zx279133_psci_cpu __secure *zx279133_psci_cpu_find(u64 mpidr)
{
	u32 i, n = READ_ONCE(zx279133_psci_ncpus);

	for (i = 0; i < n && i < CONFIG_ARMV8_PSCI_NR_CPUS; i++)
		if (zx279133_psci_cpus[i].mpidr == (mpidr & ZX279133_MPIDR_AFF_MASK))
			return &zx279133_psci_cpus[i];
	return NULL;
}

u32 __secure psci_version(void)
{
	return ARM_PSCI_VER_1_0;
}

int __secure psci_features(u32 function_id, u32 psci_fid)
{
	if (psci_fid == ARM_PSCI_0_2_FN_PSCI_VERSION ||
	    psci_fid == ARM_PSCI_1_0_FN_PSCI_FEATURES ||
	    psci_fid == ARM_PSCI_0_2_FN_MIGRATE_INFO_TYPE ||
	    psci_fid == ARM_PSCI_0_2_FN_CPU_OFF ||
	    psci_fid == ARM_PSCI_0_2_FN_CPU_ON ||
	    psci_fid == ARM_PSCI_0_2_FN64_CPU_ON ||
	    psci_fid == ARM_PSCI_0_2_FN_AFFINITY_INFO ||
	    psci_fid == ARM_PSCI_0_2_FN64_AFFINITY_INFO ||
	    psci_fid == ARM_PSCI_0_2_FN_SYSTEM_RESET)
		return ARM_PSCI_RET_SUCCESS;
	return ARM_PSCI_RET_NI;
}

u32 __secure psci_migrate_info_type(void)
{
	return ZX279133_PSCI_TOS_NOT_PRESENT_MP;
}

/*
 * 次级核在 EL3 上的主体：psci_entry.S 的 zx279133_psci_secondary_entry 设好 DAIF、VBAR_EL3、SCTLR_EL3 与本核的安全栈后调到这里。psci_arch_init 第一次接进来、CPU_OFF 之后回来，走的都是这一条：逐核设置（zx279_el3_init、照抄启动核的 CNTFRQ 与 CPUECTLR、本核 GIC CPU 接口），在 wfe 里等本核表项变成 ON_PENDING，取出入口与 context，作废本核 I-cache（这颗核以前跑过的内核正文可能已被换掉，例如 kexec），表项改成 ON，进非安全 EL2。
 * 不认识自己（MPIDR 不在表里）时原地 wfi：只有控制 DT 与实际的核对不上才会这样，park 只放行表里的核，走不到这里。
 */
void __secure __noreturn zx279133_psci_secondary_main(void)
{
	struct zx279133_psci_cpu *c;
	u64 entry, context, pfr0;

	zx279_el3_init();
	zx279133_psci_percpu_restore(&zx279133_psci_percpu_boot);
	asm volatile("mrs %0, id_aa64pfr0_el1" : "=r" (pfr0));
	if ((pfr0 >> 24) & 0xf)
		zx279133_gic_secure_percpu();
	c = zx279133_psci_cpu_find(zx279133_psci_self());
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
	zx279133_psci_enter_ns(entry, context);
}

/* 只有已经接进本服务端等待循环的核（parked）能被拉起；没接进来的（控制 DT 没给放行地址，或 psci_arch_init 时放行地址已非 0、拒绝动它）回 INTERNAL_FAILURE */
s32 __secure psci_cpu_on_64(u32 function_id, u64 target_cpu, u64 entry_point, u64 context_id)
{
	struct zx279133_psci_cpu *c = zx279133_psci_cpu_find(target_cpu);
	u32 state;

	if (!c)
		return ARM_PSCI_RET_INVAL;
	state = READ_ONCE(c->state);
	if (state == PSCI_AFFINITY_LEVEL_ON)
		return ARM_PSCI_RET_ALREADY_ON;
	if (state == PSCI_AFFINITY_LEVEL_ON_PENDING)
		return ARM_PSCI_RET_ON_PENDING;
	if (!READ_ONCE(c->parked))
		return ARM_PSCI_RET_INTERNAL_FAILURE;
	WRITE_ONCE(c->entry, entry_point);
	WRITE_ONCE(c->context, context_id);
	asm volatile("dsb sy" : : : "memory");
	WRITE_ONCE(c->state, PSCI_AFFINITY_LEVEL_ON_PENDING);
	asm volatile("dsb sy\n\tsev" : : : "memory");
	return ARM_PSCI_RET_SUCCESS;
}

s32 __secure psci_cpu_on(u32 function_id, u32 target_cpu, u32 entry_point, u32 context_id)
{
	return psci_cpu_on_64(function_id, target_cpu, entry_point, context_id);
}

/*
 * 调用核自己停：先把本核 L1 数据缓存里的脏行写回并作废（下次进内核时 MMU 与 D-cache 关着，非缓存访问不查本核 L1，残留的脏行之后被逐出会盖掉别人写进内存的新内容），表项改成 OFF，再回到次级核入口：重设 VBAR_EL3 与栈，在 EL3 的 wfe 循环里等下一次 CPU_ON。不返回，也不断电。
 */
s32 __secure psci_cpu_off(void)
{
	struct zx279133_psci_cpu *c = zx279133_psci_cpu_find(zx279133_psci_self());

	if (!c)
		return ARM_PSCI_RET_DENIED;
	zx279133_psci_flush_l1();
	WRITE_ONCE(c->state, PSCI_AFFINITY_LEVEL_OFF);
	asm volatile("dsb sy" : : : "memory");
	zx279133_psci_secondary_entry();
}

/* 按每核表的真实状态回答；只有核这一级（两颗核同一个簇，没有可单独报告的簇级状态） */
s32 __secure psci_affinity_info_64(u32 function_id, u64 target_affinity, u64 lowest_affinity_level)
{
	struct zx279133_psci_cpu *c;

	if (lowest_affinity_level)
		return ARM_PSCI_RET_INVAL;
	c = zx279133_psci_cpu_find(target_affinity);
	if (!c)
		return ARM_PSCI_RET_INVAL;
	return READ_ONCE(c->state);
}

s32 __secure psci_affinity_info(u32 function_id, u32 target_affinity, u32 lowest_affinity_level)
{
	return psci_affinity_info_64(function_id, target_affinity, lowest_affinity_level);
}

void __secure psci_system_reset(void)
{
	if (zx279133_psci_topcrm)
		zx279133_topcrm_reset(zx279133_psci_topcrm);
	for (;;)
		asm volatile("wfi" : : : "memory");
}
