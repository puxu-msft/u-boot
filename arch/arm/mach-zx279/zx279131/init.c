// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131：CPU 信息、内存报告、复位与内存映射。
 *
 * 当前只支持“U-Boot 作为 payload”：入口在映像头（MMU 关，DDR 已由原厂启动链和原厂 Linux 初始化好，不训练 DDR、不做整机复位）。内存容量只从 DT 的 memory 节点取，不读任何控制器寄存器；上限给原厂保留区留出来（原厂内核运行期把 [0x9d000000, 0xa0000000) 留给 NP/PON/加密引擎的缓冲与原厂 U-Boot 的常驻段，见 README）。
 */

#include <cpu_func.h>
#include <fdtdec.h>
#include <init.h>
#include <wdt.h>
#include <dm/ofnode.h>
#include <linux/sizes.h>
#include <asm/armv8/mmu.h>
#include <asm/global_data.h>
#include <asm/io.h>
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
	printf("CPU:   Sanechips ZX279131, %s (MIDR 0x%08lx)\n",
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
 * U-Boot 重定位的顶。缺省是可用 DRAM 的上沿，那里正是原厂 Linux 先分配大缓冲的地方（swiotlb 0x9cec9000–0x9cf09000，USB/PCIe 的 DMA 缓冲也从高地址往下分配），交接只停了网口、USB 与 PCIe 的总线主控还可能 DMA，U-Boot 的 malloc 区压在上面会被设备随机踩坏；所以重定位顶取 DT memory 节点的 u-boot,relocation-limit（暂定 0x90000000，上机读 /proc/iomem 后定稿，说明见 zx279131-f7610m-memory.dtsi），没有这个属性或不在 DRAM 范围内就退回缺省。
 * 重定位去处（malloc、栈、gd、页表与 U-Boot 自身）约 21 MiB，在 [limit - 约 21 MiB, limit) 里；载入区必须避开 [limit - 32 MiB, memory 上沿)，见 README 的内存加载通道。
 */
phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	u64 limit = ofnode_read_u64_default(ofnode_path("/memory@80000000"), "u-boot,relocation-limit", 0);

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

/*
 * 回原厂前的“U-Boot 起来了”标记：往 DT 的交接记录区（u-boot,handoff-record：起点与长度）第一个字写魔数 u-boot,handoff-marker-magic，并把缓存写回 DRAM——PSCI 整机复位不保证写回脏的缓存行，不写回的话标记会丢。没接串口时，回原厂后读这个区（record-read.sh）有魔数就证明 U-Boot 跑起来过并走到了 reset（所有 reset 都经过 reset_cpu()，含异常后的复位）。属性缺、记录区不在 DT 内存范围内就不写。PSCI 复位之后 DDR 内容是否保留（原厂启动链会不会重新训练、清零）没有验证。
 */
static void zx279131_mark_handoff_record(void)
{
	ofnode mem = ofnode_path("/memory@80000000");
	u32 magic = ofnode_read_u32_default(mem, "u-boot,handoff-marker-magic", 0);
	u32 rec[2];

	if (!magic || ofnode_read_u32_array(mem, "u-boot,handoff-record", rec, 2))
		return;
	if (rec[1] < sizeof(magic) || rec[0] < gd->ram_base || rec[0] + rec[1] > gd->ram_base + gd->ram_size)
		return;
	writel(magic, (void *)(uintptr_t)rec[0]);
	flush_dcache_range(rec[0], rec[0] + sizeof(magic));
}

void reset_cpu(void)
{
	/*
	 * 先让 U-Boot 不再喂狗。EL1/EL2 走原厂 PSCI（DT 的 psci 节点，method = "smc"，SYSTEM_RESET 0x84000009）整机复位；
	 * pure EL3 不能 SMC 到同级 PSCI，真机已验证会进入同步异常循环，因此 EL3 直接停喂并原地等待看门狗到期（16 秒）回原厂。
	 * 两条路径都不再调用 schedule()，不会重新喂狗；平时命令行空等输入、倒计时、读写 NAND 都会调 schedule()，所以回原厂的主路径是 bootcmd 的定时 reset。
	 */
	zx279131_mark_handoff_record();
	if (IS_ENABLED(CONFIG_WDT))
		wdt_stop_all();
	if (current_el() == 3) {
		printf("EL3 reset: waiting for watchdog\n");
		for (;;)
			;
	}
	psci_system_reset();
}
