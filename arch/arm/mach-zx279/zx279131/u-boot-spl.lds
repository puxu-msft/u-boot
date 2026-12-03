/* SPDX-License-Identifier: GPL-2.0+ */
/* ZX279131 SPL：主区 [0x200000,0x20b000)，BSS/栈/GD 在上窗口 [0x20d800,0x20f700)。 */

MEMORY {
	.sram : ORIGIN = IMAGE_TEXT_BASE, LENGTH = IMAGE_MAX_SIZE
	.sdram : ORIGIN = CONFIG_SPL_BSS_START_ADDR, LENGTH = CONFIG_SPL_BSS_MAX_SIZE
}

OUTPUT_FORMAT("elf64-littleaarch64", "elf64-littleaarch64", "elf64-littleaarch64")
OUTPUT_ARCH(aarch64)
ENTRY(_start)
SECTIONS
{
	__image_copy_start = ADDR(.text);
	.text : {
		. = ALIGN(8);
		CPUDIR/start.o (.text*)
		*(.text*)
	} >.sram

	.rodata : {
		. = ALIGN(8);
		*(SORT_BY_ALIGNMENT(SORT_BY_NAME(.rodata*)))
	} >.sram

	.data : {
		. = ALIGN(8);
		*(.__data_start)
		*(.data*)
	} >.sram

	.binman_sym_table : {
		. = ALIGN(8);
		__binman_sym_start = .;
		KEEP(*(SORT(.binman_sym*)));
		__binman_sym_end = .;
		. = ALIGN(8);
	} > .sram

	__u_boot_list : {
		. = ALIGN(8);
		KEEP(*(SORT(__u_boot_list*)));
		. = ALIGN(8);
	} >.sram

	__image_copy_end = .;
	_end = .;
	_image_binary_end = .;

	.bss : {
		__bss_start = .;
		*(.bss*)
		. = ALIGN(8);
		__bss_end = .;
	} >.sdram
	__bss_size = __bss_end - __bss_start;

	__spl_stack_top = CONFIG_SPL_STACK;
	__spl_gd_bottom = (__spl_stack_top - 0x148) & ~0xf;
	__spl_stack_bottom = __spl_gd_bottom - CONFIG_SPL_ZX279131_STACK_SIZE;

	/DISCARD/ : { *(.rela*) }
	/DISCARD/ : { *(.dynsym) }
	/DISCARD/ : { *(.dynstr) }
	/DISCARD/ : { *(.dynamic) }
	/DISCARD/ : { *(.plt*) }
	/DISCARD/ : { *(.interp*) }
	/DISCARD/ : { *(.gnu*) }

#ifdef CONFIG_LINUX_KERNEL_IMAGE_HEADER
	#include "../../../cpu/armv8/linux-kernel-image-header-vars.h"
#endif
}

ASSERT(_image_binary_end % 8 == 0, "_image_binary_end must be 8-byte aligned for device tree")
ASSERT(ADDR(.bss) % 8 == 0, ".bss must be 8-byte aligned")
ASSERT(_image_binary_end <= IMAGE_TEXT_BASE + IMAGE_MAX_SIZE, "SPL image exceeds main iRAM window")
ASSERT(__bss_start >= 0x20d800 && __bss_end <= 0x20f700, "SPL BSS outside upper iRAM window")
ASSERT(__spl_stack_bottom >= 0x20d800 && __spl_stack_top <= 0x20f700, "SPL stack outside upper iRAM window")
ASSERT(__spl_stack_bottom >= __bss_end, "SPL stack overlaps BSS")
ASSERT(__spl_stack_top <= 0x20fff0, "SPL stack reaches secondary-core mailbox")
