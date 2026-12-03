// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279133 在 EL3 上的最小 PSCI 服务端。
 *
 * 自研 U-Boot 从原厂 U-Boot 提示符以 EL3 进入时，VBAR_EL3 是 U-Boot 自己的向量；引导 Linux 前由 armv8_setup_psci() 接入本服务端，psci_update_dt() 改写目标 DT 的 psci 节点并保留安全段。
 * 已实现：PSCI_VERSION（1.0）、PSCI_FEATURES、MIGRATE_INFO_TYPE（没有 Trusted OS）。SYSTEM_RESET、CPU_ON、CPU_OFF、SYSTEM_OFF 均不宣告支持；本版没有亲验 ZX279133 的整机复位与次级核释放序列。
 * 安全段不搬家（没有 ARMV8_SECURE_BASE），随 U-Boot 重定位到 u-boot,relocation-limit 之下，由目标 DT 的 /memreserve/ 保护。服务端只能使用安全段里的代码与数据，不调用 U-Boot 主体函数、不使用主体 rodata。
 */
#include <asm/psci.h>
#include <asm/secure.h>

#define ZX279133_PSCI_TOS_NOT_PRESENT_MP	2

u32 __secure psci_version(void)
{
	return ARM_PSCI_VER_1_0;
}

int __secure psci_features(u32 function_id, u32 psci_fid)
{
	if (psci_fid == ARM_PSCI_0_2_FN_PSCI_VERSION ||
	    psci_fid == ARM_PSCI_1_0_FN_PSCI_FEATURES ||
	    psci_fid == ARM_PSCI_0_2_FN_MIGRATE_INFO_TYPE)
		return ARM_PSCI_RET_SUCCESS;
	return ARM_PSCI_RET_NI;
}

u32 __secure psci_migrate_info_type(void)
{
	return ZX279133_PSCI_TOS_NOT_PRESENT_MP;
}

void __secure psci_system_reset(void)
{
	/* SYSTEM_RESET 未宣告支持；即便客户端强行调用，也不写未核实的 ZX279133 复位寄存器。 */
	for (;;)
		asm volatile("wfi" : : : "memory");
}
