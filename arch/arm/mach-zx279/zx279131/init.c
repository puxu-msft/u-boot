// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131：CPU 信息、内存报告、复位与内存映射。
 *
 * 当前只支持“U-Boot 作为 payload”：入口在映像头（MMU 关，DDR 已由原厂启动链和原厂 Linux 初始化好，不训练 DDR、不做整机复位）。内存容量只从 DT 的 memory 节点取，不读任何控制器寄存器；上限给原厂保留区留出来（原厂内核运行期把 [0x9d000000, 0xa0000000) 留给 NP/PON/加密引擎的缓冲与原厂 U-Boot 的常驻段，见 README）。
 */

#include <cpu_func.h>
#include <fdt_support.h>
#include <fdtdec.h>
#include <init.h>
#include <wdt.h>
#include <dm/ofnode.h>
#include <linux/errno.h>
#include <linux/sizes.h>
#include <vsprintf.h>
#include <asm/armv8/mmu.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/psci.h>
#include <asm/system.h>
#include "zx279131.h"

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
 * 已知边界：这里与 zx279131_mark_handoff_record() 用 ofnode_path("/memory") 找 memory@80000000，靠的是扁平 DT 查路径时不比单元地址；打开 OF_LIVE 后要求名字完全相同，两处会静默取不到属性（重定位顶退回缺省、交接标记不写），届时改按 device_type 找节点。
 */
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

/*
 * 回原厂前的“U-Boot 起来了”标记：往 DT 的交接记录区（u-boot,handoff-record：起点与长度）第一个字写魔数 u-boot,handoff-marker-magic，并把缓存写回 DRAM——整机复位不保证写回脏的缓存行，不写回的话标记会丢。没接串口时，回原厂后读这个区（record-read.sh）有魔数就证明 U-Boot 跑起来过并走到了 reset（所有 reset 都经过 reset_cpu()，含异常后的复位）。属性缺、记录区不在 DT 内存范围内就不写。整机复位之后 DDR 内容保留已在真机验证：魔数经 TOPCRM 整机复位与原厂 bootrom、TPL 的 DDR 初始化留到了原厂 U-Boot 提示符（devices/openwrt/zte-f7610m 的 tools/uboot-openwrt/run.py --check-uboot-reset）。
 */
static void zx279131_mark_handoff_record(void)
{
	ofnode mem = ofnode_path("/memory");
	u32 magic = ofnode_read_u32_default(mem, "u-boot,handoff-marker-magic", 0);
	u32 rec[2];

	if (!magic || ofnode_read_u32_array(mem, "u-boot,handoff-record", rec, 2))
		return;
	if (rec[1] < sizeof(magic) || rec[0] < gd->ram_base || rec[0] + rec[1] > gd->ram_base + gd->ram_size)
		return;
	writel(magic, (void *)(uintptr_t)rec[0]);
	flush_dcache_range(rec[0], rec[0] + sizeof(magic));
}

uintptr_t zx279131_topcrm_base(void)
{
	ofnode node = ofnode_by_compatible(ofnode_null(), "zte,zx279131-topcrm");
	fdt_addr_t addr = ofnode_valid(node) ? ofnode_get_addr(node) : FDT_ADDR_T_NONE;

	return addr == FDT_ADDR_T_NONE ? 0 : (uintptr_t)addr;
}

/*
 * Linux 的 arm64 启动协议（Documentation/arch/arm64/booting.rst）要求进内核时 PSTATE.DAIF 全部屏蔽。start.S 在入口放开了 SError（daifclr #4）；EL1、EL2 入口时 U-Boot 原地跳进内核、不经 SPSR 重设，这里补上。cleanup_before_linux() 一开头调它。
 */
void board_cleanup_before_linux(void)
{
	asm volatile("msr daifset, #0xf" : : : "memory");
}

#ifdef CONFIG_ARMV8_PSCI
/* GICv3 的分发器基址、重分发器区的基址与长度（控制 DT 里 arm,gic-v3 节点的第 0、1 段 reg），由 psci_update_dt() 在 MMU 还开着、DT 还能读时取好，留给 psci_arch_init()；没经过 psci_update_dt() 时是 0 */
static uintptr_t zx279131_gicd, zx279131_gicr;
static fdt_size_t zx279131_gicr_size;

/*
 * 引导 OS 前改写目标 DT（boot_jump_linux 之前，经 arch/arm/lib/bootm-fdt.c）。只在 EL3 起作用，与 armv8_setup_psci() 同一判据：EL3 时 PSCI 由 U-Boot 自己的服务端（psci.c）提供，要把目标 DT 的 psci 节点改成它（fdt_psci：method smc、各 cpu 的 enable-method），把安全段写进 /memreserve/ 交给 EL3 独占，并把服务端 SYSTEM_RESET 用的 TOPCRM 基址抄进安全段；EL1、EL2 入口时目标 DT 原样交给原厂（或不存在）的 EL3 固件。顺带取好 psci_arch_init() 要用的 GIC 基址：控制 DT 没有可用的 arm,gic-v3 节点时报错中止引导（返回错误由 image_setup_libfdt 报出），否则内核起来后收不到任何中断、卡死且没有线索。
 */
int psci_update_dt(void *fdt)
{
	ofnode gic;
	int ret;

	if (current_el() != 3)
		return 0;

	zx279131_psci_topcrm = zx279131_topcrm_base();
	gic = ofnode_by_compatible(ofnode_null(), "arm,gic-v3");
	zx279131_gicd = ofnode_valid(gic) ? ofnode_get_addr_index(gic, 0) : FDT_ADDR_T_NONE;
	zx279131_gicr = ofnode_valid(gic) ? ofnode_get_addr_size_index(gic, 1, &zx279131_gicr_size) : FDT_ADDR_T_NONE;
	if (zx279131_gicd == FDT_ADDR_T_NONE || zx279131_gicr == FDT_ADDR_T_NONE || !zx279131_gicr_size) {
		printf("PSCI: control DT has no usable arm,gic-v3 node (GICD, GICR): cannot hand interrupts to the non-secure OS, not booting\n");
		return -ENODEV;
	}
	ret = fdt_psci(fdt);
	if (ret)
		return ret;
	return fdt_add_mem_rsv(fdt, (unsigned long)__secure_start, __secure_end - __secure_start);
}

/*
 * armv8_setup_psci() 在交给 OS 前、只在 EL3 调它（cleanup_before_linux() 之后，MMU 与 D-cache 已关）：做 GICv3 的安全侧初始化（zx279131.h；分发器与重分发器只在 GICD_CTLR.DS=0 时做，F7610M 真机实测 DS=1，只做本核 CPU 接口），时机与原厂 PSCI 的 “init psci ok” 相同。CPU 没有 GIC 系统寄存器接口（ID_AA64PFR0_EL1.GIC 为 0）时照原厂不做。CPU_ON 实现之后，次级核的入口还要做 zx279131_gic_secure_percpu()。
 * 基址由 psci_update_dt() 取好；没经过它的引导路径（bootvx 与 VxWorks 的 bootm 也调 armv8_setup_psci()，但不走 arch_fixup_fdt）基址是 0，这里拒绝继续，不往物理地址 0 写。初始化失败（等待超时、重分发器区里没见到 Last）同样拒绝：交出去的内核收不到中断，只会在后面卡死、没有线索。拒绝走 panic()，按配置整机复位回原厂或停住等看门狗。
 */
void psci_arch_init(void)
{
	u64 pfr0;
	int ret;

	asm volatile("mrs %0, id_aa64pfr0_el1" : "=r" (pfr0));
	if (!((pfr0 >> 24) & 0xf))
		return;
	if (!zx279131_gicd || !zx279131_gicr)
		panic("PSCI: GICv3 base not set (this boot path skipped psci_update_dt), not handing over\n");
	ret = zx279131_gic_secure_init(zx279131_gicd, zx279131_gicr, zx279131_gicr_size);
	if (ret)
		panic("PSCI: GICv3 secure init failed (%d) at GICD %#lx, GICR %#lx+%#llx, not handing over\n", ret, (ulong)zx279131_gicd, (ulong)zx279131_gicr, (unsigned long long)zx279131_gicr_size);
	zx279131_gic_secure_percpu();
}
#endif

void reset_cpu(void)
{
	uintptr_t topcrm = zx279131_topcrm_base();

	/*
	 * 整机复位直接写原厂的 TOPCRM 序列（zx279131.h），三种入口异常级都一样，不经 SMC：EL3 入口时 VBAR_EL3 是 U-Boot 自己的向量，SMC 会进 U-Boot 的同步异常（真机实测 esr 0x5e000000 循环）；EL2 drop 入口时原厂 PSCI 没有装入（原厂提示符下 VBAR_EL3 是原厂 U-Boot 的普通向量）；EL1（kexec 交接）入口时原厂 PSCI 在，它的 SYSTEM_RESET 做的也就是这两次写。非安全世界可写 TOPCRM 的依据：原厂内核模块在非安全 EL1 写 TOPCRM+0x40（docs/02）。
	 * 先写交接标记、停喂：复位没有生效（DT 缺 TOPCRM 节点，或写入不起作用）时，停喂的看门狗 16 秒内整机复位回原厂。之后不再调 schedule()，不会重新喂狗；平时命令行空等输入、倒计时、读写 NAND 都会喂狗，所以回原厂的主路径是 bootcmd 的定时 reset。
	 */
	zx279131_mark_handoff_record();
	if (IS_ENABLED(CONFIG_WDT))
		wdt_stop_all();
	if (topcrm)
		zx279131_topcrm_reset(topcrm);
	for (;;)
		wfi();
}
