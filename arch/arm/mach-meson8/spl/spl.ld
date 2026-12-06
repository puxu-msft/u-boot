/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Amlogic Meson8b 32 KiB SPL 链接脚本：
 * 代码与只读数据严格落在 0xd9000000..0xd9007bff（预留尾部 1 KiB 避开 ROM sinfo），
 * BSS 位于片上高段 SRAM 0xd9018000..0xd901efff，栈顶 0xd901f800（低于 0xd901ff00 ROM_BOOT_INFO）。
 */

OUTPUT_FORMAT("elf32-littlearm")
OUTPUT_ARCH(arm)
ENTRY(_start)

MEMORY
{
	SPL_CODE (rwx) : ORIGIN = 0xd9000000, LENGTH = 0x7c00
	/* 避开 B72 Mask ROM 的 0xd9018000..0xd90188ff 工作区、0xd9010000 参数区与 0xd901f800 栈区 */
	SPL_BSS  (rw)  : ORIGIN = 0xd9019000, LENGTH = 0x6000
}

SECTIONS
{
	.text : {
		KEEP(*(.vectors))
		*(.text*)
	} > SPL_CODE

	.rodata : ALIGN(4) {
		*(.rodata*)
	} > SPL_CODE

	.data : ALIGN(4) {
		*(.data*)
	} > SPL_CODE

	.bss (NOLOAD) : ALIGN(4) {
		__bss_start = .;
		*(.bss*)
		*(COMMON)
		. = ALIGN(4);
		__bss_end = .;
	} > SPL_BSS

	/DISCARD/ : {
		*(.ARM.exidx*)
		*(.ARM.extab*)
		*(.comment)
		*(.note*)
	}
}
