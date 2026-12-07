// SPDX-License-Identifier: GPL-2.0+
/*
 * 海思 HSAN Tiangong0（双核 Cortex-A55）SoC 底层：内存映射、DRAM 初始化、CPU 信息与看门狗整机复位。
 */

#include <cpu_func.h>
#include <fdtdec.h>
#include <init.h>
#include <dm/ofnode.h>
#include <linux/sizes.h>
#include <asm/armv8/mmu.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/system.h>

DECLARE_GLOBAL_DATA_PTR;

#define TIANGONG0_DRAM_BASE	0x80000000UL
#define TIANGONG0_WDT_BASE	0x10128000UL
#define DW_WDT_CR		0x00
#define DW_WDT_TORR		0x04
#define DW_WDT_CRR		0x0c
#define DW_WDT_CRR_RESTART	0x76

static struct mm_region tiangong0_mem_map[] = {
	{
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
		.size = TIANGONG0_DRAM_BASE,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
			 PTE_BLOCK_NON_SHARE |
			 PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	}, {
		.virt = TIANGONG0_DRAM_BASE,
		.phys = TIANGONG0_DRAM_BASE,
		.size = 0,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_INNER_SHARE,
	}, {
		/* BL31（TF-A）保留区 0x8e400000..0x8e500000（按 2 MiB 段映射供 bootfip 装填） */
		.virt = 0x8e400000UL,
		.phys = 0x8e400000UL,
		.size = 0x00200000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_INNER_SHARE,
	}, {
		/* 结束标记 */
	},
};

struct mm_region *mem_map = tiangong0_mem_map;

int arch_cpu_init(void)
{
	icache_enable();
	return 0;
}

void enable_caches(void)
{
	dcache_enable();
}

int print_cpuinfo(void)
{
	unsigned long midr, cntfrq;

	asm volatile("mrs %0, midr_el1" : "=r" (midr));
	asm volatile("mrs %0, cntfrq_el0" : "=r" (cntfrq));
	printf("CPU:   HiSilicon HSAN Tiangong0 Cortex-A55 (MIDR 0x%08lx, EL%u, CNTFRQ %lu Hz)\n",
	       midr, current_el(), cntfrq);
	return 0;
}

int dram_init(void)
{
	int ret = fdtdec_setup_mem_size_base();

	if (ret)
		return ret;

	tiangong0_mem_map[1].virt = gd->ram_base;
	tiangong0_mem_map[1].phys = gd->ram_base;
	tiangong0_mem_map[1].size = gd->ram_size;
	return 0;
}

phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	u64 limit = ofnode_read_u64_default(ofnode_path("/memory"), "u-boot,relocation-limit", 0);

	if (limit > gd->ram_base && limit < gd->ram_top)
		return limit;
	return gd->ram_top;
}

int dram_init_banksize(void)
{
	gd->dram[0].start = gd->ram_base;
	gd->dram[0].size = get_effective_memsize();
	return 0;
}

void reset_cpu(void)
{
	/* 经 Synopsys DesignWare 看门狗（0x10128000）最短超时立即触发硬复位 */
	writel(0x00, TIANGONG0_WDT_BASE + DW_WDT_TORR);
	writel(DW_WDT_CRR_RESTART, TIANGONG0_WDT_BASE + DW_WDT_CRR);
	writel(0x01, TIANGONG0_WDT_BASE + DW_WDT_CR);
	dsb();
	while (1)
		asm volatile("wfi");
}
