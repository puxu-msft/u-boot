// SPDX-License-Identifier: GPL-2.0

#include <cpu_func.h>
#include <init.h>
#include <asm/system.h>
#include "el3.h"

struct zx279_el3_inherited zx279_el3_inherited __section(".data");

int arch_cpu_init(void)
{
	/* EL3 上逐核设置的系统寄存器（el3.h，次级核的 PSCI 入口用同一份）；在开任何缓存之前做：勘误位影响缓存维护指令。先记下上一级留下的值，供 print_cpuinfo 打出 */
	if (current_el() == 3) {
		zx279_el3_read(&zx279_el3_inherited.regs);
		zx279_el3_inherited.valid = 1;
		zx279_el3_init();
	}
	icache_enable();

	return 0;
}

void enable_caches(void)
{
	/* D-cache 在内存映射（mem_map）就位后开；I-cache 上面已经开了 */
	dcache_enable();
}
