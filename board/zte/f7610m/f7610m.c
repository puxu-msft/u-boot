// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴 ZXHN F7610M（中兴微 ZX279131）板级：U-Boot 作为 payload 时的板级入口。
 * 内存加载通道的约定与验收见 devices/openwrt/zte-f7610m/tools/u-boot/README.md。
 */

#include <asm/global_data.h>
#include <fdt_support.h>
#include <init.h>

DECLARE_GLOBAL_DATA_PTR;

int board_init(void)
{
	/* 启动参数区：DRAM 起点之上 0x100，Linux booti 不用它，留给需要的老接口 */
	gd->bd->bi_boot_params = gd->ram_base + 0x100;

	return 0;
}

int checkboard(void)
{
	printf("Board: ZTE ZXHN F7610M (payload: entered from a running vendor system, DDR not trained here)\n");

	return 0;
}

int board_fixup_memory_banks(void *blob, u64 start[], u64 size[], int banks)
{
	int node, len, addr_cells, size_cells;
	const fdt32_t *reg;
	u64 base, length;

	/* 外部目标 DTB 可能主动限制 Linux 可用内存（OpenWrt 第一版只给 320 MiB，避开原厂 DMA/保留区）；arch_fixup_fdt 缺省会把 memory 扩成 U-Boot 探测到的 464 MiB。这里保留目标 DTB 已声明且落在 U-Boot DRAM 内的单段 memory，其余情况走缺省 fixup。 */
	node = fdt_subnode_offset(blob, 0, "memory");
	if (node < 0 || banks != 1)
		return fdt_fixup_memory_banks(blob, start, size, banks);
	addr_cells = fdt_address_cells(blob, 0);
	size_cells = fdt_size_cells(blob, 0);
	if (addr_cells < 1 || addr_cells > 2 || size_cells < 1 || size_cells > 2)
		return fdt_fixup_memory_banks(blob, start, size, banks);
	reg = fdt_getprop(blob, node, "reg", &len);
	if (!reg || len != (addr_cells + size_cells) * (int)sizeof(fdt32_t))
		return fdt_fixup_memory_banks(blob, start, size, banks);
	base = fdt_read_number(reg, addr_cells);
	length = fdt_read_number(reg + addr_cells, size_cells);
	if (base != start[0] || !length || length > size[0])
		return fdt_fixup_memory_banks(blob, start, size, banks);
	printf("FDT: preserving target memory [%#llx,%#llx) (%llu MiB)\n",
	       (unsigned long long)base, (unsigned long long)(base + length),
	       (unsigned long long)(length >> 20));
	return 0;
}
