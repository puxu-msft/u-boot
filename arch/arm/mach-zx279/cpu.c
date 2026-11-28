// SPDX-License-Identifier: GPL-2.0

#include <cpu_func.h>
#include <init.h>

int arch_cpu_init(void)
{
	icache_enable();

	return 0;
}

void enable_caches(void)
{
	/* D-cache 在内存映射（mem_map）就位后开；I-cache 上面已经开了 */
	dcache_enable();
}
