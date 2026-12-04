/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 热态 DDR 测试 harness 的汇编部分（说明见 spl_ddr_iram_test.c 文件头）：
 *   ddr_iram_test_vectors：iRAM 内的 EL3 安全陷阱向量表，16 个槽都带上槽偏移跳到 ddr_iram_test_trap。
 *   ddr_iram_test_trap：只靠寄存器起步，先把 SP 重设到 0x20f800（异常可能正因栈坏而来），第一次进来时取 ESR/ELR/FAR 交给 ddr_iram_test_trapped() 打一行 trap 再复位；打印途中再出异常（重入）就不再打印、直接复位。
 *   ddr_iram_test_call：spl_jump_to() 清完缓存后跳到这里；SP 切到原厂 TPL 调 0x20b228 时的 0x20f800（docs/08 §1.2 第 6 步），喂两颗 LSP1 看门狗，读一次 CNTPCT 存进 ddr_iram_test_cntpct_before，按描述符调用被测例程；返回后再读一次 CNTPCT 放进 x1，例程的返回值留在 x0，一起交给 ddr_iram_test_after()，不回框架。两次读 CNTPCT 之前都有 isb，读数不会越过例程的调用与返回提前或推后。
 */

#include <linux/linkage.h>

#include "spl_ddr_iram_test.h"

#define DDR_IRAM_TEST_STACK_TOP_HI	0x20
#define DDR_IRAM_TEST_STACK_TOP_LO	0xf800

.macro ddr_iram_test_vector slot
	.org	ddr_iram_test_vectors + \slot
	mov	x0, #\slot
	b	ddr_iram_test_trap
.endm

	.section .text.ddr_iram_test_vectors, "ax"
	.balign	0x800
	.global	ddr_iram_test_vectors
	.type	ddr_iram_test_vectors, %object
ddr_iram_test_vectors:
	.irp	slot, 0x000, 0x080, 0x100, 0x180, 0x200, 0x280, 0x300, 0x380, 0x400, 0x480, 0x500, 0x580, 0x600, 0x680, 0x700, 0x780
	ddr_iram_test_vector \slot
	.endr
	.org	ddr_iram_test_vectors + 0x800
	.size	ddr_iram_test_vectors, . - ddr_iram_test_vectors

	.section .text.ddr_iram_test_trap, "ax"
ENTRY(ddr_iram_test_trap)
	movz	x1, #DDR_IRAM_TEST_STACK_TOP_LO
	movk	x1, #DDR_IRAM_TEST_STACK_TOP_HI, lsl #16
	mov	sp, x1
	adrp	x1, ddr_iram_test_trap_count
	add	x1, x1, :lo12:ddr_iram_test_trap_count
	ldr	w2, [x1]
	add	w3, w2, #1
	str	w3, [x1]
	cbnz	w2, 1f
	mrs	x1, esr_el3
	mrs	x2, elr_el3
	mrs	x3, far_el3
	bl	ddr_iram_test_trapped
1:	bl	ddr_iram_test_reset_now
ENDPROC(ddr_iram_test_trap)

	.section .text.ddr_iram_test_call, "ax"
ENTRY(ddr_iram_test_call)
	movz	x1, #DDR_IRAM_TEST_STACK_TOP_LO
	movk	x1, #DDR_IRAM_TEST_STACK_TOP_HI, lsl #16
	mov	sp, x1
	bl	ddr_iram_test_feed_watchdogs
	isb
	mrs	x2, cntpct_el0
	adrp	x1, ddr_iram_test_cntpct_before
	add	x1, x1, :lo12:ddr_iram_test_cntpct_before
	str	x2, [x1]
	adrp	x1, ddr_iram_test_variant
	add	x1, x1, :lo12:ddr_iram_test_variant
	ldr	x1, [x1, #DDR_IRAM_TEST_VARIANT_ROUTINE]
	blr	x1
	isb
	mrs	x1, cntpct_el0
	b	ddr_iram_test_after
ENDPROC(ddr_iram_test_call)

	/* 陷阱重入计数与调用前的 CNTPCT 放 BSS（上窗口，crt0 在 board_init_r 之前清零，重入计数另由 ddr_iram_test_prepare() 在装陷阱前清 0）：运行期不写本件所在的 [0x200000,0x208000) */
	.section .bss.ddr_iram_test_trap_count, "aw", %nobits
	.balign	4
	.global	ddr_iram_test_trap_count
	.type	ddr_iram_test_trap_count, %object
ddr_iram_test_trap_count:
	.space	4
	.size	ddr_iram_test_trap_count, 4

	.section .bss.ddr_iram_test_cntpct_before, "aw", %nobits
	.balign	8
	.global	ddr_iram_test_cntpct_before
	.type	ddr_iram_test_cntpct_before, %object
ddr_iram_test_cntpct_before:
	.space	8
	.size	ddr_iram_test_cntpct_before, 8
