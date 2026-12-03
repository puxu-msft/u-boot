// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279133 在 EL3 上的最小 PSCI 服务端。
 *
 * 自研 U-Boot 从原厂 U-Boot 提示符以 EL3 进入时，VBAR_EL3 是 U-Boot 自己的向量；引导 Linux 前由 armv8_setup_psci() 接入本服务端，psci_update_dt() 改写目标 DT 的 psci 节点并保留安全段。
 * 已实现：PSCI_VERSION（1.0）、PSCI_FEATURES、MIGRATE_INFO_TYPE（没有 Trusted OS）、SYSTEM_RESET（TOPCRM+0x208/+0x204，序列依据见 zx279133.h）。CPU_ON、CPU_OFF、SYSTEM_OFF 不宣告支持；次级核释放与断电硬件尚未取证。
 * 安全段不搬家（没有 ARMV8_SECURE_BASE），随 U-Boot 重定位到 u-boot,relocation-limit 之下，由目标 DT 的 /memreserve/ 保护。服务端只能使用安全段里的代码与数据，不调用 U-Boot 主体函数、不使用主体 rodata。
 */
#include <asm/psci.h>
#include <asm/secure.h>
#include "zx279133.h"

#define ZX279133_PSCI_TOS_NOT_PRESENT_MP	2

uintptr_t __secure_data zx279133_psci_topcrm;

u32 __secure psci_version(void)
{
	return ARM_PSCI_VER_1_0;
}

int __secure psci_features(u32 function_id, u32 psci_fid)
{
	if (psci_fid == ARM_PSCI_0_2_FN_PSCI_VERSION ||
	    psci_fid == ARM_PSCI_1_0_FN_PSCI_FEATURES ||
	    psci_fid == ARM_PSCI_0_2_FN_MIGRATE_INFO_TYPE ||
	    psci_fid == ARM_PSCI_0_2_FN_SYSTEM_RESET)
		return ARM_PSCI_RET_SUCCESS;
	return ARM_PSCI_RET_NI;
}

u32 __secure psci_migrate_info_type(void)
{
	return ZX279133_PSCI_TOS_NOT_PRESENT_MP;
}

void __secure psci_system_reset(void)
{
	if (zx279133_psci_topcrm)
		zx279133_topcrm_reset(zx279133_psci_topcrm);
	for (;;)
		asm volatile("wfi" : : : "memory");
}
