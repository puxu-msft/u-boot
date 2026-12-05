// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279133：CPU 信息、内存报告、复位与内存映射。
 *
 * 当前只支持“U-Boot 作为 payload”：入口在映像头（MMU 关，DDR 已由原厂启动链初始化好，不训练 DDR）；整机复位由 reset_cpu/PSCI 的 TOPCRM+0x208/+0x204 序列负责。内存容量只从 DT 的 memory 节点取，不读任何控制器寄存器；首版只暴露到 0x9d000000，避开本机已知的高地址 reserved 与原厂 U-Boot 常驻区。
 */

#include <cpu_func.h>
#include <fdt_support.h>
#include <fdtdec.h>
#include <init.h>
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
#include "../el3.h"
#include "zx279133.h"

DECLARE_GLOBAL_DATA_PTR;

/* 外设与 PCIe 窗口都在 DRAM 起点之下（UART 0x10d0d000、SFC 0x10d0f000、PCIe 0x20000000/0x40000000、USB 0x16000000 等） */
#define ZX279133_DRAM_BASE	0x80000000UL

/*
 * 横幅里的 CPU 行；EL3 进入时另打一行启动核的 EL3 逐核寄存器：MDCR_EL3、ACTLR_EL3、CPUACTLR_EL1 各给“上一级留下的值 -> 现值”（../el3.h 的 zx279_el3_init 在 arch_cpu_init 里写，之前的值由 zx279_el3_read 记下），CNTFRQ_EL0 是 start.S 按 CONFIG_COUNTER_FREQUENCY 写过之后的值，ICC_SRE_EL3 是上一级留下的值（psci_arch_init 交给内核前再或上 ZX279133_ICC_SRE_EL3_BITS）。次级核的这几项在 PSCI 入口里写，提示符下读不到。
 */
int print_cpuinfo(void)
{
	const struct zx279_el3_regs *was = &zx279_el3_inherited.regs;
	struct zx279_el3_regs now;
	unsigned long midr, cntfrq, pfr0, sre = 0;

	asm volatile("mrs %0, midr_el1" : "=r" (midr));
	printf("CPU:   Sanechips ZX279133, %s (MIDR 0x%08lx)\n",
	       (midr & ZX279133_MIDR_PART_MASK) == ZX279133_MIDR_CORTEX_A53 ? "Cortex-A53" : "unexpected core, expected Cortex-A53",
	       midr);
	if (current_el() != 3 || !zx279_el3_inherited.valid)
		return 0;
	zx279_el3_read(&now);
	asm volatile("mrs %0, cntfrq_el0" : "=r" (cntfrq));
	asm volatile("mrs %0, id_aa64pfr0_el1" : "=r" (pfr0));
	if ((pfr0 >> 24) & 0xf)	/* 没有 GIC 系统寄存器接口时 ICC_SRE_EL3 不存在，记 0 */
		asm volatile("mrs %0, " __stringify(ICC_SRE_EL3) : "=r" (sre));
	printf("EL3:   MDCR_EL3 0x%lx -> 0x%lx, ACTLR_EL3 0x%lx -> 0x%lx, CPUACTLR_EL1 0x%lx -> 0x%lx, CNTFRQ_EL0 %lu, ICC_SRE_EL3 0x%lx\n",
	       was->mdcr_el3, now.mdcr_el3, was->actlr_el3, now.actlr_el3, was->cpuactlr, now.cpuactlr, cntfrq, sre);
	return 0;
}

static struct mm_region zx279133_mem_map[] = {
	{
		/* 外设、PCIe 窗口：设备内存，不可执行 */
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
		.size = ZX279133_DRAM_BASE,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
			 PTE_BLOCK_NON_SHARE |
			 PTE_BLOCK_PXN | PTE_BLOCK_UXN
	}, {
		/* DRAM：起点与大小在 dram_init() 里按 DT 的 memory 节点改写 */
		.virt = ZX279133_DRAM_BASE,
		.phys = ZX279133_DRAM_BASE,
		.size = 0,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_INNER_SHARE
	}, {
		/* 结束标记 */
	}
};
struct mm_region *mem_map = zx279133_mem_map;

int dram_init(void)
{
	int ret = fdtdec_setup_mem_size_base();

	if (ret)
		return ret;

	/* 只映射 DT 声明的那一段：保留区不映射，误访问立刻报同步异常，不会悄悄命中缓存 */
	zx279133_mem_map[1].virt = gd->ram_base;
	zx279133_mem_map[1].phys = gd->ram_base;
	zx279133_mem_map[1].size = gd->ram_size;

	return 0;
}

/*
 * U-Boot 重定位的顶。本机运行期 memblock 的 reserved 从 0x97a00000 起，原厂 U-Boot 重定位区与 DTB/栈在 0x9ee5ae70 以上；当前路线是原厂 U-Boot 的 EL3 standalone 接力，没有执行 F7610M 那段网口/USB/PCIe 清理，也没有实测交接后还有哪些总线主控在 DMA。因此首版保守取 DT memory 节点的 u-boot,relocation-limit（暂定 0x90000000），避开已知高地址保留区；该值仍待真机核对，缺属性或不在 DRAM 范围内时退回缺省。
 * 重定位去处（malloc、栈、gd、页表与 U-Boot 自身）约 21 MiB，在 [limit - 约 21 MiB, limit) 里；载入区必须避开 [limit - 32 MiB, memory 上沿)，见 README 的内存加载通道。
 * 已知边界：这里与 zx279133_mark_handoff_record() 用 ofnode_path("/memory") 找 memory@80000000，靠的是扁平 DT 查路径时不比单元地址；打开 OF_LIVE 后要求名字完全相同，两处会静默取不到属性（重定位顶退回缺省、交接标记不写），届时改按 device_type 找节点。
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
 * 回原厂前的“U-Boot 起来了”标记：往 DT 的交接记录区（u-boot,handoff-record：起点与长度）第一个字写魔数 u-boot,handoff-marker-magic，并把缓存写回 DRAM——整机复位不保证写回脏的缓存行，不写回的话标记会丢。没接串口时，回原厂后读这个区（record-read.sh）有魔数就证明 U-Boot 跑起来过并走到了 U-Boot 本地 reset（含异常后的复位）；Linux 经 PSCI SYSTEM_RESET 时不写这个标记。属性缺、记录区不在 DT 内存范围内就不写。原厂启动链在整机复位后不清这段 DDR：F7615MV3 上 TOPCRM 整机复位（reset_cpu）之后魔数还在，看门狗到期复位之后记录区里原有的内容也还在（设备 docs/08-EL3-CHAINLOAD-ANALYSIS.md §9 末）。
 */
static void zx279133_mark_handoff_record(void)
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

uintptr_t zx279133_topcrm_base(void)
{
	ofnode node = ofnode_by_compatible(ofnode_null(), "zte,zx279133-topcrm");
	fdt_addr_t addr = ofnode_valid(node) ? ofnode_get_addr(node) : FDT_ADDR_T_NONE;

	return addr == FDT_ADDR_T_NONE ? 0 : (uintptr_t)addr;
}

/*
 * 重定位之后、`usb start` 之前打开 xHCI 的三个时钟门控（TOPCRM+0x3c 读改写，只置 ZX279133_TOPCRM_USB_GATES 这三位）：U-Boot 的 xhci-generic 不取时钟。原厂提示符接力进来时三位已经开着（2026-12-05 自研 U-Boot 提示符下读到 0x73），这里照样写一次，不依赖上一级。控制 DT 里没有启用（status 为 okay 或没写）的 xHCI 时不碰。
 */
static bool zx279133_xhci_enabled(void)
{
	ofnode node;

	for (node = ofnode_by_compatible(ofnode_null(), "zte,zx279133-xhci"); ofnode_valid(node);
	     node = ofnode_by_compatible(node, "zte,zx279133-xhci"))
		if (ofnode_is_enabled(node))
			return true;
	return false;
}

int arch_misc_init(void)
{
	uintptr_t topcrm = zx279133_topcrm_base();

	if (topcrm && zx279133_xhci_enabled())
		setbits_le32((void *)(topcrm + ZX279133_TOPCRM_USB_GATE), ZX279133_TOPCRM_USB_GATES);
	return 0;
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
static uintptr_t zx279133_gicd, zx279133_gicr;
static fdt_size_t zx279133_gicr_size;

/*
 * PSCI 服务端的每核表（zx279133.h 的 struct zx279133_psci_cpu）取自控制 DT 的 /cpus：device_type = "cpu" 且没被禁用的节点各一项，reg 是 MPIDR 的亲和域（/cpus 的 #address-cells 为 1 或 2，缺省按 DT 规范取 2）。只收一个簇（Aff1–Aff3 为 0）、Aff0 小于 CONFIG_ARMV8_PSCI_NR_CPUS 的核：psci.S 按 Aff0 给每核分一块安全栈，超出就落到栈区之外。启动核（当前 MPIDR）必须在表里，填 ON、parked 填 1。其余核填 OFF，enable-method = "spin-table" 时放行地址取 cpu-release-addr（必须 8 字节对齐：原厂等待环按 64 位读，这里按 64 位写），没有的话那颗核不放行、CPU_ON 回 INTERNAL_FAILURE（这里打印一行）。控制 DT 没有 /cpus 时只登记启动核。控制 DT 与实际的核对不上（reg 越界、重复、启动核不在表里）时报错，由 psci_update_dt() 中止引导。
 */
static int zx279133_psci_fill_cpus(void)
{
	struct zx279133_psci_cpu *cpus = zx279133_psci_cpus;
	ofnode parent = ofnode_path("/cpus"), node;
	u64 self, mpidr;
	u32 cells, reg, n = 0, i;
	bool have_self = false;

	asm volatile("mrs %0, mpidr_el1" : "=r" (self));
	self &= ZX279133_MPIDR_AFF_MASK;
	memset(cpus, 0, sizeof(zx279133_psci_cpus));
	if (!ofnode_valid(parent)) {
		cpus[0].mpidr = self;
		cpus[0].state = PSCI_AFFINITY_LEVEL_ON;
		cpus[0].parked = 1;
		zx279133_psci_ncpus = 1;
		printf("PSCI: control DT has no /cpus, only the boot CPU is known; CPU_ON for any other CPU returns INVALID_PARAMETERS\n");
		return 0;
	}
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
	zx279133_psci_ncpus = n;
	return 0;
}

/*
 * 引导 OS 前改写目标 DT（boot_jump_linux 之前，经 arch/arm/lib/bootm-fdt.c）。只在 EL3 起作用：PSCI 由 U-Boot 自己的服务端（psci.c）提供，把目标 DT 的 psci 节点改成它（fdt_psci：method smc、各 cpu 的 enable-method），把安全段写进 /memreserve/ 交给 EL3 独占，并把服务端用的 TOPCRM 基址与每核表填进安全段（控制 DT 与实际的核对不上时报错中止引导）；EL1、EL2 入口时目标 DT 原样交给原厂（或不存在）的 EL3 固件。顺带取好 psci_arch_init() 要用的 GIC 基址：控制 DT 没有可用的 arm,gic-v3 节点时报错中止引导（返回错误由 image_setup_libfdt 报出），否则内核起来后收不到任何中断、卡死且没有线索。
 */
int psci_update_dt(void *fdt)
{
	ofnode gic;
	int ret;

	if (current_el() != 3)
		return 0;

	zx279133_psci_topcrm = zx279133_topcrm_base();
	ret = zx279133_psci_fill_cpus();
	if (ret)
		return ret;
	gic = ofnode_by_compatible(ofnode_null(), "arm,gic-v3");
	zx279133_gicd = ofnode_valid(gic) ? ofnode_get_addr_index(gic, 0) : FDT_ADDR_T_NONE;
	zx279133_gicr = ofnode_valid(gic) ? ofnode_get_addr_size_index(gic, 1, &zx279133_gicr_size) : FDT_ADDR_T_NONE;
	if (zx279133_gicd == FDT_ADDR_T_NONE || zx279133_gicr == FDT_ADDR_T_NONE || !zx279133_gicr_size) {
		printf("PSCI: control DT has no usable arm,gic-v3 node (GICD, GICR): cannot hand interrupts to the non-secure OS, not booting\n");
		return -ENODEV;
	}
	ret = fdt_psci(fdt);
	if (ret)
		return ret;
	return fdt_add_mem_rsv(fdt, (unsigned long)__secure_start, __secure_end - __secure_start);
}

/*
 * 把次级核接进 PSCI 服务端（psci_arch_init 调；EL3，MMU 与 D-cache 已关，访存按 Device-nGnRnE）。对每个还没 parked、有放行地址的核：先按 64 位读放行地址，非 0 说明在我们之前已有人放行过它（原厂 late init 在 U+0x18370 把它清零之后，只有放行方会写它），它现在在哪、在做什么都不知道，不再动它，CPU_ON 对它回 INTERNAL_FAILURE；是 0 就把共用这个放行地址的核都标成 parked（原厂等待环不认是哪颗核，它们会一起离开，在 zx279133_psci_secondary_main 里各等各的 ON_PENDING），dsb sy 让每核表与启动核寄存器的存档先落到内存，再按 64 位写入次级核入口，dsb sy 后 sev。
 * 设备 docs/09-SECONDARY-CPU-PSCI.md §2.3：放行协议与时机都照原厂（原厂 PSCI 的 psci_arch_init 在 bootm 时同样往 0x204000 写入口后 dsb sy; sev），放行地址取自控制 DT。
 */
static void zx279133_psci_park_secondaries(void)
{
	struct zx279133_psci_cpu *cpus = zx279133_psci_cpus;
	u32 i, j, n = zx279133_psci_ncpus;
	u64 release, held;

	if (n > CONFIG_ARMV8_PSCI_NR_CPUS)
		n = CONFIG_ARMV8_PSCI_NR_CPUS;
	for (i = 0; i < n; i++) {
		release = cpus[i].release;
		if (cpus[i].parked || !release)
			continue;
		held = readq((void *)(uintptr_t)release);
		if (held) {
			printf("PSCI: CPU %#llx not released: cpu-release-addr %#llx already holds %#llx (released by someone else), CPU_ON for it will fail\n", (unsigned long long)cpus[i].mpidr, (unsigned long long)release, (unsigned long long)held);
			continue;
		}
		for (j = 0; j < n; j++)
			if (cpus[j].release == release)
				cpus[j].parked = 1;
		asm volatile("dsb sy" : : : "memory");
		writeq((u64)(uintptr_t)zx279133_psci_secondary_entry, (void *)(uintptr_t)release);
		asm volatile("dsb sy\n\tsev" : : : "memory");
		printf("PSCI: CPU %#llx released from cpu-release-addr %#llx to the secure wait loop (entry %p)\n", (unsigned long long)cpus[i].mpidr, (unsigned long long)release, zx279133_psci_secondary_entry);
	}
}

/*
 * armv8_setup_psci() 在交给 OS 前、只在 EL3 调它（cleanup_before_linux() 之后，MMU 与 D-cache 已关），依次：
 *   存下启动核的逐核控制寄存器，次级核照写（zx279133.h 的 zx279133_psci_percpu_save/restore）；
 *   CPU 有 GIC 系统寄存器接口（ID_AA64PFR0_EL1.GIC 非 0）时做 GICv3 安全侧初始化（zx279133.h，GICD/GICR 基址与长度取自控制 DT，按 GICR_TYPER.Last 与 VLPIS 走遍各核的重分发器）与本核 CPU 接口；
 *   把次级核接进服务端（zx279133_psci_park_secondaries），时机与原厂 PSCI 相同：GIC 之后、交给内核之前。
 * GIC 基址由 psci_update_dt() 取好；没经过它的引导路径（bootvx 与 VxWorks 的 bootm 也调 armv8_setup_psci()，但不走 arch_fixup_fdt）基址是 0，这里拒绝继续，不往物理地址 0 写；那条路径上每核表也是空的，不放行任何核。初始化失败同样拒绝：交出去的内核收不到中断，只会在后面卡死、没有线索。
 */
void psci_arch_init(void)
{
	u64 pfr0;
	int ret;

	zx279133_psci_percpu_save(&zx279133_psci_percpu_boot);
	asm volatile("mrs %0, id_aa64pfr0_el1" : "=r" (pfr0));
	if ((pfr0 >> 24) & 0xf) {
		if (!zx279133_gicd || !zx279133_gicr)
			panic("PSCI: GICv3 base not set (this boot path skipped psci_update_dt), not handing over\n");
		ret = zx279133_gic_secure_init(zx279133_gicd, zx279133_gicr, zx279133_gicr_size);
		if (ret)
			panic("PSCI: GICv3 secure init failed (%d) at GICD %#lx, GICR %#lx+%#llx, not handing over\n", ret, (ulong)zx279133_gicd, (ulong)zx279133_gicr, (unsigned long long)zx279133_gicr_size);
		zx279133_gic_secure_percpu();
	}
	zx279133_psci_park_secondaries();
}
#endif

void reset_cpu(void)
{
	uintptr_t topcrm = zx279133_topcrm_base();

	/* 写本机 DT 与同 SoC U-Boot 共同指向的 +0x208/+0x204 序列；失败时保持看门狗运行，wfi 停调度后由已使能 rst-mask 的硬件到期兜底。 */
	zx279133_mark_handoff_record();
	if (topcrm)
		zx279133_topcrm_reset(topcrm);
	for (;;)
		wfi();
}
