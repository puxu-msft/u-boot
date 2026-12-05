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
#include <linux/string.h>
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
 * U-Boot 重定位的顶。缺省是可用 DRAM 的上沿，那里在两条进入通道上都可能有别人的内存：原厂 U-Boot 自己的常驻段与栈（从原厂提示符进入时），原厂 Linux 的 swiotlb 与从高地址往下分配的 DMA 缓冲（kexec 式交接时，交接只停了网口）；所以重定位顶取 DT memory 节点的 u-boot,relocation-limit（0x90000000，两条通道各自的依据见 zx279131-f7610m-memory.dtsi），没有这个属性或不在 DRAM 范围内就退回缺省。
 * 重定位去处（malloc、栈、gd、页表与 U-Boot 自身）约 21 MiB，在 [limit - 约 21 MiB, limit) 里；载入区必须避开 [limit - 32 MiB, memory 上沿)，见 README 的内存加载通道。
 * 已知边界：这里、zx279131_mark_handoff_record() 与 boot_control.c 的 zx_bc_locate() 三处用 ofnode_path("/memory") 找 memory@80000000，靠的是扁平 DT 查路径时不比单元地址；打开 OF_LIVE 后要求名字完全相同，三处会静默取不到属性（重定位顶退回缺省、交接标记不写、认不出经选择存根进入），届时改按 device_type 找节点。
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
 * PSCI 服务端的每核表（zx279131.h 的 struct zx279131_psci_cpu）取自控制 DT 的 /cpus：device_type = "cpu" 且没被禁用的节点各一项，reg 是 MPIDR 的亲和域（/cpus 的 #address-cells 为 1 或 2）。只收一个簇（Aff1–Aff3 为 0）、Aff0 小于 CONFIG_ARMV8_PSCI_NR_CPUS 的核：psci.S 按 Aff0 给每核分一块安全栈，超出就落到栈区之外。启动核（当前 MPIDR）必须在表里，填 ON；它不在掩膜 ROM 里，parked 填 1。其余核填 OFF，enable-method = "spin-table" 时放行邮箱取 cpu-release-addr，没有的话那颗核的 CPU_ON 回 INTERNAL_FAILURE（这里打印一行）。控制 DT 没有 /cpus 时只登记启动核。控制 DT 与实际的核对不上（reg 越界、重复、启动核不在表里）时报错，由 psci_update_dt() 中止引导。
 */
static int zx279131_psci_fill_cpus(void)
{
	struct zx279131_psci_cpu *cpus = zx279131_psci_cpus;
	ofnode parent = ofnode_path("/cpus"), node;
	u64 self, mpidr;
	u32 cells, reg, n = 0, i;
	bool have_self = false;

	asm volatile("mrs %0, mpidr_el1" : "=r" (self));
	self &= ZX279131_MPIDR_AFF_MASK;
	memset(cpus, 0, sizeof(zx279131_psci_cpus));
	if (!ofnode_valid(parent)) {
		cpus[0].mpidr = self;
		cpus[0].state = PSCI_AFFINITY_LEVEL_ON;
		cpus[0].parked = 1;
		zx279131_psci_ncpus = 1;
		printf("PSCI: control DT has no /cpus, only the boot CPU is known; CPU_ON for any other CPU returns INVALID_PARAMETERS\n");
		return 0;
	}
	/* 缺省值取 DT 规范的 2（Devicetree Specification v0.4 §2.3.5） */
	cells = ofnode_read_u32_default(parent, "#address-cells", 2);
	if (cells != 1 && cells != 2) {
		printf("PSCI: /cpus has #address-cells = %u in the control DT, expected 1 or 2\n", cells);
		return -EINVAL;
	}
	ofnode_for_each_subnode(node, parent) {
		const char *type = ofnode_read_string(node, "device_type");
		const char *method;

		if (!type || strcmp(type, "cpu") || !ofnode_is_enabled(node))
			continue;
		if (cells == 1 ? ofnode_read_u32(node, "reg", &reg) : ofnode_read_u64(node, "reg", &mpidr)) {
			printf("PSCI: %s in the control DT has no usable reg\n", ofnode_get_name(node));
			return -EINVAL;
		}
		if (cells == 1)
			mpidr = reg;
		if ((mpidr & ~0xffULL) || mpidr >= CONFIG_ARMV8_PSCI_NR_CPUS) {
			printf("PSCI: %s has MPIDR affinity %#llx; only one cluster with Aff0 < %d is supported (one secure stack per Aff0)\n", ofnode_get_name(node), (unsigned long long)mpidr, CONFIG_ARMV8_PSCI_NR_CPUS);
			return -EINVAL;
		}
		for (i = 0; i < n; i++) {
			if (cpus[i].mpidr == mpidr) {
				printf("PSCI: MPIDR affinity %#llx appears twice under /cpus in the control DT\n", (unsigned long long)mpidr);
				return -EINVAL;
			}
		}
		cpus[n].mpidr = mpidr;
		if (mpidr == self) {
			cpus[n].state = PSCI_AFFINITY_LEVEL_ON;
			cpus[n].parked = 1;
			have_self = true;
		} else {
			cpus[n].state = PSCI_AFFINITY_LEVEL_OFF;
			method = ofnode_read_string(node, "enable-method");
			if (!method || strcmp(method, "spin-table") || ofnode_read_u64(node, "cpu-release-addr", &cpus[n].release) || !cpus[n].release) {
				cpus[n].release = 0;
				printf("PSCI: %s has no spin-table cpu-release-addr in the control DT, CPU_ON for it will fail\n", ofnode_get_name(node));
			} else if (cpus[n].release & 7) {
				/* 掩膜 ROM 按 64 位读邮箱，CPU_ON 按 64 位写（writeq）；MMU 关着时非对齐访问会触发对齐异常 */
				printf("PSCI: %s has cpu-release-addr %#llx that is not 8-byte aligned in the control DT\n", ofnode_get_name(node), (unsigned long long)cpus[n].release);
				return -EINVAL;
			}
		}
		n++;
	}
	if (!have_self) {
		printf("PSCI: boot CPU (MPIDR affinity %#llx) is not under /cpus in the control DT\n", (unsigned long long)self);
		return -EINVAL;
	}
	zx279131_psci_ncpus = n;
	return 0;
}

/* SYSTEM_OFF 要停的看门狗：控制 DT 里没被禁用的 zte,zx279131-watchdog 节点，最多 ZX279131_PSCI_MAX_WDTS 颗，多了报错（漏停的那颗到期会把关机变成重启） */
static int zx279131_psci_fill_wdts(void)
{
	ofnode node = ofnode_null();
	fdt_addr_t addr;
	u32 n = 0;

	memset(zx279131_psci_wdt, 0, sizeof(zx279131_psci_wdt));
	while (node = ofnode_by_compatible(node, "zte,zx279131-watchdog"), ofnode_valid(node)) {
		if (!ofnode_is_enabled(node))
			continue;
		addr = ofnode_get_addr(node);
		if (addr == FDT_ADDR_T_NONE || n == ZX279131_PSCI_MAX_WDTS) {
			printf("PSCI: watchdog %s in the control DT %s\n", ofnode_get_name(node), addr == FDT_ADDR_T_NONE ? "has no usable reg" : "is beyond the " __stringify(ZX279131_PSCI_MAX_WDTS) " that SYSTEM_OFF can stop");
			return -EINVAL;
		}
		zx279131_psci_wdt[n++] = addr;
	}
	return 0;
}

/*
 * 引导 OS 前改写目标 DT（boot_jump_linux 之前，经 arch/arm/lib/bootm-fdt.c）。只在 EL3 起作用，与 armv8_setup_psci() 同一判据：EL3 时 PSCI 由 U-Boot 自己的服务端（psci.c）提供，要把目标 DT 的 psci 节点改成它（fdt_psci：method smc、各 cpu 的 enable-method），把安全段写进 /memreserve/ 交给 EL3 独占，并把服务端要用的 TOPCRM 基址、每核表与看门狗基址填进安全段（控制 DT 与实际的核对不上时报错中止引导）；EL1、EL2 入口时目标 DT 原样交给原厂（或不存在）的 EL3 固件。顺带取好 psci_arch_init() 要用的 GIC 基址：控制 DT 没有可用的 arm,gic-v3 节点时报错中止引导（返回错误由 image_setup_libfdt 报出），否则内核起来后收不到任何中断、卡死且没有线索。
 */
int psci_update_dt(void *fdt)
{
	ofnode gic;
	int ret;

	if (current_el() != 3)
		return 0;

	zx279131_psci_topcrm = zx279131_topcrm_base();
	ret = zx279131_psci_fill_cpus();
	if (!ret)
		ret = zx279131_psci_fill_wdts();
	if (ret)
		return ret;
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
 * armv8_setup_psci() 在交给 OS 前、只在 EL3 调它（cleanup_before_linux() 之后，MMU 与 D-cache 已关）：做 GICv3 的安全侧初始化（zx279131.h；分发器与重分发器只在 GICD_CTLR.DS=0 时做，F7610M 真机实测 DS=1，只做本核 CPU 接口），时机与原厂 PSCI 的 “init psci ok” 相同。CPU 没有 GIC 系统寄存器接口（ID_AA64PFR0_EL1.GIC 为 0）时照原厂不做。次级核的本核 CPU 接口由 PSCI 的次级核入口做（psci.c 的 zx279131_psci_cpu_init）；DS=0 时它的重分发器已在这里随启动核一起做完。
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
