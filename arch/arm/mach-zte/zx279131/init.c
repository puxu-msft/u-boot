// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131：CPU 信息、内存报告、复位与内存映射。
 *
 * 当前只支持“U-Boot 作为 payload”：入口在映像头（MMU 关，DDR 已由原厂启动链和原厂 Linux 初始化好，不训练 DDR、
 * 不做整机复位）。内存容量只从 DT 的 memory 节点取，不读任何控制器寄存器；上限给原厂保留区留出来
 * （原厂内核运行期把 [0x9d000000, 0xa0000000) 留给 NP/PON/加密引擎的缓冲与原厂 U-Boot 的常驻段，见 README）。
 */

#include <fdtdec.h>
#include <init.h>
#include <linux/sizes.h>
#include <asm/armv8/mmu.h>
#include <asm/global_data.h>
#include <asm/system.h>

DECLARE_GLOBAL_DATA_PTR;

/* 外设与 PCIe 窗口都在 DRAM 起点之下（UART 0x10d0d000、SFC 0x10d0f000、PCIe 0x20000000/0x40000000、USB 0x16000000 等） */
#define ZX279131_DRAM_BASE	0x80000000UL

#define ZX279131_MIDR_PART_MASK	0xff0ffff0UL
#define ZX279131_MIDR_CORTEX_A53	0x410fd030UL

int print_cpuinfo(void)
{
	unsigned long midr;

	asm volatile("mrs %0, midr_el1" : "=r" (midr));
	printf("CPU:   ZTE ZX279131, %s (MIDR 0x%08lx)\n",
	       (midr & ZX279131_MIDR_PART_MASK) == ZX279131_MIDR_CORTEX_A53 ? "Cortex-A53" : "unexpected core, expected Cortex-A53",
	       midr);
	return 0;
}

static struct mm_region zx279131_mem_map[] = {
	{
		/* 外设、PCIe 窗口：设备内存，不可执行 */
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
		.size = ZX279131_DRAM_BASE,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
			 PTE_BLOCK_NON_SHARE |
			 PTE_BLOCK_PXN | PTE_BLOCK_UXN
	}, {
		/* DRAM：起点与大小在 dram_init() 里按 DT 的 memory 节点改写 */
		.virt = ZX279131_DRAM_BASE,
		.phys = ZX279131_DRAM_BASE,
		.size = 0,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_INNER_SHARE
	}, {
		/* 结束标记 */
	}
};
struct mm_region *mem_map = zx279131_mem_map;

int dram_init(void)
{
	int ret = fdtdec_setup_mem_size_base();

	if (ret)
		return ret;

	/* 只映射 DT 声明的那一段：保留区不映射，误访问立刻报同步异常，不会悄悄命中缓存 */
	zx279131_mem_map[1].virt = gd->ram_base;
	zx279131_mem_map[1].phys = gd->ram_base;
	zx279131_mem_map[1].size = gd->ram_size;

	return 0;
}

int dram_init_banksize(void)
{
	gd->dram[0].start = gd->ram_base;
	gd->dram[0].size = get_effective_memsize();

	return 0;
}

void reset_cpu(void)
{
	/* 原厂的 PSCI（DT 的 psci 节点，method = "smc"，SYSTEM_RESET 0x84000009）整机复位，回到一级引导与原厂 U-Boot */
	psci_system_reset();
}
