// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴 ZXHN F7610M（中兴微 ZX279131）板级：U-Boot 作为 payload 时的板级入口。
 * 内存加载通道的约定与验收见 devices/openwrt/zte-f7610m/tools/u-boot/README.md。
 */

#include <asm/global_data.h>
#include <asm/io.h>
#include <dm/ofnode.h>
#include <env.h>
#include <fdt_support.h>
#include <init.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <mach/zx279131-boot-control.h>

DECLARE_GLOBAL_DATA_PTR;

/*
 * SPI NAND 的引脚复用，照原厂 U-Boot 的 SPI NAND 初始化（原厂 u-boot 分区文件偏移 0x26a34–0x26a78，在使能 SFC 之前）：+0x14 读改写或上 0x0aaa0000，+0x98 = 0x0086184a，+0x9c = 0x0000a2a1。各位含义没有原厂文档，只按序列照写。经原厂 U-Boot 接力进来时它已写过（真机快照读到的正是这组值，devices/openwrt/zte-f7610m 的 tools/u-boot/README.md 硬件事实核对表），再写一遍结果不变。控制 DT 没有 zte,zx279131-pinmux 节点（QEMU 变体）时不写。
 */
#define F7610M_PINMUX_SPI_NAND_14_SET	0x0aaa0000
#define F7610M_PINMUX_SPI_NAND_98	0x0086184a
#define F7610M_PINMUX_SPI_NAND_9C	0x0000a2a1

static void f7610m_spi_nand_pinmux(void)
{
	ofnode node = ofnode_by_compatible(ofnode_null(), "zte,zx279131-pinmux");
	fdt_addr_t base = ofnode_valid(node) ? ofnode_get_addr(node) : FDT_ADDR_T_NONE;

	if (base == FDT_ADDR_T_NONE)
		return;
	setbits_le32((void *)(uintptr_t)(base + 0x14), F7610M_PINMUX_SPI_NAND_14_SET);
	writel(F7610M_PINMUX_SPI_NAND_98, (void *)(uintptr_t)(base + 0x98));
	writel(F7610M_PINMUX_SPI_NAND_9C, (void *)(uintptr_t)(base + 0x9c));
}

int board_init(void)
{
	/* 启动参数区：DRAM 起点之上 0x100，Linux booti 不用它，留给需要的老接口 */
	gd->bd->bi_boot_params = gd->ram_base + 0x100;
	f7610m_spi_nand_pinmux();

	return 0;
}

/* 环境就绪之后：认出这一次是否经 osgi1 启动包的选择存根进入，是就换上经存根进入用的 bootcmd 与 bootdelay（arch/arm/mach-zx279/zx279131/boot_control.c） */
int board_late_init(void)
{
	zx279131_boot_control_late_init();

	return 0;
}

int checkboard(void)
{
	printf("Board: ZTE ZXHN F7610M (payload: entered from a running vendor system, DDR not trained here)\n");

	return 0;
}

#define F7610M_TARGET_MEMORY_BANKS	4	/* fdt_fixup_memory_banks() 一次最多写这么多段（MEMORY_BANKS_MAX） */

/*
 * 目标 DTB 的 memory 只裁剪、不扩大：外部目标 DTB 可能主动限制 Linux 可用内存（OpenWrt 第一版只给 320 MiB，避开原厂 DMA/保留区，也可能用多段 reg 挖掉一块），arch_fixup_fdt 缺省会把 memory 换成 U-Boot 探测到的整段 DRAM（464 MiB）。这里把目标 DTB 第一个 memory 节点的每段 reg 与 U-Boot 的 DRAM 取交集，非空的段按原顺序写回（经 fdt_fixup_memory_banks，顺带补上 device_type = "memory"，缺了它 Linux 会跳过这个节点）。只看第一个 memory 节点（fdt_fixup_memory_banks 写的也是它），其余 memory 节点原样留着。
 * 目标 DTB 没有 memory 节点或节点里没有 reg 时，没有可裁剪的上限，照缺省填 U-Boot 的 DRAM。reg 写得不合规（cells 不在 1–2、长度不是整段）、交集为空、或交集超过 fdt_fixup_memory_banks 一次能写的段数时，任何回退都会把目标 DTB 没给的内存交出去，所以报错拒绝引导（arch_fixup_fdt 返回错误，bootm 报 “FDT creation failed”）。
 */
int board_fixup_memory_banks(void *blob, u64 start[], u64 size[], int banks)
{
	u64 keep_start[F7610M_TARGET_MEMORY_BANKS], keep_size[F7610M_TARGET_MEMORY_BANKS];
	int node, len, addr_cells, size_cells, cells, i, j, n = 0;
	bool clipped = false;
	const fdt32_t *reg;

	node = fdt_subnode_offset(blob, 0, "memory");
	addr_cells = fdt_address_cells(blob, 0);
	size_cells = fdt_size_cells(blob, 0);
	cells = addr_cells + size_cells;
	reg = node < 0 ? NULL : fdt_getprop(blob, node, "reg", &len);
	if (!reg)
		return fdt_fixup_memory_banks(blob, start, size, banks);
	if (addr_cells < 1 || addr_cells > 2 || size_cells < 1 || size_cells > 2 || len <= 0 || len % (cells * (int)sizeof(fdt32_t))) {
		printf("FDT: target memory reg is malformed (#address-cells %d, #size-cells %d, %d bytes), not booting\n", addr_cells, size_cells, len);
		return -EINVAL;
	}
	for (i = 0; i < len / (cells * (int)sizeof(fdt32_t)); i++) {
		u64 b = fdt_read_number(reg + i * cells, addr_cells);
		u64 e = b + fdt_read_number(reg + i * cells + addr_cells, size_cells);
		u64 kept = 0;

		for (j = 0; j < banks; j++) {
			u64 lo = max(b, start[j]), hi = min(e, start[j] + size[j]);

			if (lo >= hi)
				continue;
			if (n == F7610M_TARGET_MEMORY_BANKS) {
				printf("FDT: target memory has more than %d ranges inside U-Boot's DRAM, cannot write them back, not booting\n", n);
				return -E2BIG;
			}
			kept += hi - lo;
			keep_start[n] = lo;
			keep_size[n++] = hi - lo;
		}
		clipped |= e <= b || kept != e - b;
	}
	if (!n) {
		printf("FDT: target memory has no range inside U-Boot's DRAM, not booting\n");
		return -EINVAL;
	}
	for (i = 0; i < n; i++)
		printf("FDT: %s target memory [%#llx,%#llx) (%llu MiB)\n", clipped ? "clipped" : "preserving",
		       (unsigned long long)keep_start[i], (unsigned long long)(keep_start[i] + keep_size[i]),
		       (unsigned long long)(keep_size[i] >> 20));
	return fdt_fixup_memory_banks(blob, keep_start, keep_size, n);
}

/*
 * 启动来源写进交给内核的设备树：环境变量 zx_boot_source 有值时，写成 /chosen 的 homeiot,boot-source（OpenWrt 里读 /proc/device-tree/chosen/homeiot,boot-source，撤了串口之后靠它核对这次从哪一级起来）。
 * flash 一级（f7610m.env 的 zx_fit_boot）在 booti 之前设 zx_boot_source=flash osgi1、booti 返回后撤掉；U 盘与网络两级的 boot.scr 在 booti 之前自己用 fdt set 写这个属性、不设这个变量，这里不动它们写的值。
 * 在 image_setup_libfdt() 里调用：fdt_chosen() 已建好 /chosen，设备树已按 CONFIG_SYS_FDT_PAD 留了余量，不用在 booti 之前改设备树的长度（那会把头里声明的长度改成实际长度，掩盖 booti 原地扩容时的 lmb 冲突）。
 * 写不进去只打一行、照常启动：这个属性只用来核对来源，返回错误会让 booti 失败。
 */
int ft_board_setup(void *blob, struct bd_info *bd)
{
	const char *src = env_get("zx_boot_source");
	int node, ret;

	if (!src || !*src)
		return 0;
	node = fdt_find_or_add_subnode(blob, 0, "chosen");
	ret = node < 0 ? node : fdt_setprop_string(blob, node, "homeiot,boot-source", src);
	if (ret < 0)
		printf("FDT: could not write homeiot,boot-source into /chosen (%s), booting without it\n", fdt_strerror(ret));
	else
		printf("FDT: /chosen homeiot,boot-source = \"%s\"\n", src);
	return 0;
}
