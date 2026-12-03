// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 在 EL3 上的最小 PSCI 服务端（CONFIG_ARMV8_PSCI 框架：分发表与 EL3 向量在 arch/arm/cpu/armv8/psci.S）。
 *
 * 为什么由 U-Boot 自己提供：自研 U-Boot 从原厂 U-Boot 提示符直接以 EL3 进入时（pure EL3 路径），VBAR_EL3 是自研 U-Boot 自己的向量；原厂 PSCI 是一块独立的固件，向量在 iRAM 0x202000，只在原厂引导 OS 的路径上才装入（原厂 u-boot 分区文件偏移 0x1a40 把 PSCI 块拷到 iRAM 0x200000 再调用它——这处落在文件 [0x800,0x2800) 的 TPL 密文里，指令要看解密件，即 devices/openwrt/zte-f7610m 的 build/secure-boot/adversarial/uboot-tpl-decrypted.bin 偏移 0x1240，地址口径见 docs/06-SECURE-BOOT-UNLOCK.md §4.5；块里设 VBAR_EL3 的 msr 在明文区的 0x3e2b8），原厂提示符下实测 VBAR_EL3 = 0x9fd86800（原厂 U-Boot 重定位后的普通异常向量）。所以 EL3 路径引导 Linux 时，内核的 SMC 只能由这里接。
 * 生效范围：bootm 在 EL3 时由 armv8_setup_psci() 把 VBAR_EL3 换成 psci.S 的向量，psci_update_dt()（init.c）同样只在 EL3 时改写目标 DT 的 psci 节点、保留安全段并把 TOPCRM 基址抄进安全段；EL1、EL2 入口时两者都不动，目标 DT 的 psci 节点原样交给原厂（或不存在）的 EL3 固件。
 * 安全段不搬家（没有 ARMV8_SECURE_BASE）：它随 U-Boot 重定位到 u-boot,relocation-limit 之下，落在 Linux 的内存里，由 psci_update_dt() 写进 /memreserve/。已知边界：日后打开 ARMV8_SECURE_BASE（安全段搬到独立地址）时，init.c 里 psci_update_dt() 对 zx279131_psci_topcrm 的 PC 相对写入、以及 armv8_setup_psci() 经 secure_ram_addr() 调用不在安全段里的 psci_arch_init()，都要改成按搬家后的地址访问。本文件只放安全段里的服务端，只能用安全段里的代码与数据：不调 U-Boot 主体的函数、不用字符串与 switch 跳转表（后两者在 .rodata，不在安全段）。不包含 asm/system.h：那里是 PSCI 客户端（fwcall.c）的声明，psci_features 的签名与服务端不同，上游的 armv8 服务端（mach-renesas/psci-rcar64.c 等）同样不包含它。
 *
 * 已实现：PSCI_VERSION（1.0）、PSCI_FEATURES、MIGRATE_INFO_TYPE（没有 Trusted OS）、SYSTEM_RESET（原厂 TOPCRM 序列，见 zx279131.h）。
 * 未实现（返回 NOT_SUPPORTED）：CPU_ON 等次级核管理——还没移植，Linux 只起主核；原厂的放行机制已逆向：次级核停在片上掩膜 ROM 里，主核把入口写进 iRAM 邮箱 0x20fff0 再 sev，次级核入口自己建立 EL3 状态（devices/openwrt/zte-f7610m 的 docs/06-SECURE-BOOT-UNLOCK.md §4.5）。SYSTEM_OFF——没有已知的断电硬件。
 */

#include <asm/psci.h>
#include <asm/secure.h>
#include "zx279131.h"

/* 来自 PSCI 规范 DEN0022 的 MIGRATE_INFO_TYPE：Trusted OS 不存在，或不需要迁移 */
#define ZX279131_PSCI_TOS_NOT_PRESENT_MP	2

uintptr_t __secure_data zx279131_psci_topcrm;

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
	return ZX279131_PSCI_TOS_NOT_PRESENT_MP;
}

void __secure psci_system_reset(void)
{
	if (zx279131_psci_topcrm)
		zx279131_topcrm_reset(zx279131_psci_topcrm);
	/* 基址没抄进来（控制 DT 缺 TOPCRM 节点，check_image.py 的门禁要求它在）或写入没起作用时停在这里。U-Boot 交给内核时看门狗在跑（WATCHDOG_AUTOSTART，引导路径上只有 reset_cpu() 停喂），之后归 Linux 管：OpenWrt 的看门狗驱动在重启通知里停狗（watchdog_stop_on_reboot），目标 DT 给了 zte,restart-watchdog 时它的重启处理（优先级 192）先于 PSCI（129）、自己把超时改成 1 秒再等复位，所以从 Linux 走到这里且停住时，有没有看门狗兜底看 Linux 侧最后一次怎样设的狗 */
	for (;;)
		asm volatile("wfi" : : : "memory");
}
