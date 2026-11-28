// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131：CPU 信息、内存报告、复位与内存映射。
 *
 * 当前只支持“U-Boot 作为 payload”：入口在映像头（MMU 关，DDR 已由原厂启动链和原厂 Linux 初始化好，不训练 DDR、不做整机复位）。内存容量只从 DT 的 memory 节点取，不读任何控制器寄存器；上限给原厂保留区留出来（原厂内核运行期把 [0x9d000000, 0xa0000000) 留给 NP/PON/加密引擎的缓冲与原厂 U-Boot 的常驻段，见 README）。
 */

#include <fdtdec.h>
#include <init.h>
#include <wdt.h>
#include <dm/ofnode.h>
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

/*
 * U-Boot 重定位的顶。缺省是可用 DRAM 的上沿，那里正是原厂 Linux 先分配大缓冲的地方（swiotlb 0x9cec9000–0x9cf09000，USB/PCIe 的 DMA 缓冲也从高地址往下分配），交接只停了网口、USB 与 PCIe 的总线主控还可能 DMA，U-Boot 的 malloc 区压在上面会被设备随机踩坏；所以重定位顶取 DT memory 节点的 zte,relocation-limit（暂定 0x90000000，上机读 /proc/iomem 后定稿，说明见 zx279131-f7610m-memory.dtsi），没有这个属性或不在 DRAM 范围内就退回缺省。
 * 重定位去处（malloc、栈、gd、页表与 U-Boot 自身）约 21 MiB，在 [limit - 约 21 MiB, limit) 里；载入区必须避开 [limit - 32 MiB, memory 上沿)，见 README 的内存加载通道。
 */
phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	u64 limit = ofnode_read_u64_default(ofnode_path("/memory@80000000"), "zte,relocation-limit", 0);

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
	/*
	 * 先让 U-Boot 不再喂狗，再走原厂的 PSCI（DT 的 psci 节点，method = "smc"，SYSTEM_RESET 0x84000009）整机复位，回到一级引导与原厂 U-Boot。
	 * psci_system_reset() 是 __noreturn：SMC 返回后原地空转，没有人调 schedule()、也就没有人喂狗，看门狗到期（16 秒）整机复位回原厂；
	 * 先停喂是防御：此后这条路径上不会再有周期任务把狗喂下去，PSCI 没生效时看门狗一定到期；平时命令行空等输入、倒计时、读写 NAND 都会调 schedule() 喂狗，所以回原厂的主路径是 bootcmd 的定时 reset。
	 */
	if (IS_ENABLED(CONFIG_WDT))
		wdt_stop_all();
	psci_system_reset();
}
