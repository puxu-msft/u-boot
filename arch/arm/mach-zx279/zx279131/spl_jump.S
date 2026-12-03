/* SPDX-License-Identifier: GPL-2.0 */
/* 从 SPL 跳下一级前保持 EL3，清 M/C/I、D-cache 与 I-cache；不依赖 DRAM 里的辅助数据。 */

.section .text
.global spl_jump_to
.type spl_jump_to, %function
spl_jump_to:
	mov x10, x0
	mrs x0, SCTLR_EL3
	mov x1, #0x1000
	orr x1, x1, #4
	orr x1, x1, #1
	bic x0, x0, x1
	msr SCTLR_EL3, x0
	dsb sy
	isb

	mrs x2, CLIDR_EL1
	ubfx x3, x2, #24, #3
	mov x4, #0
1:
	cmp x4, x3
	b.ge 5f
	add x5, x4, x4, lsl #1
	lsr x5, x2, x5
	and x5, x5, #7
	cmp x5, #2
	b.lt 4f
	lsl x12, x4, #1
	msr CSSELR_EL1, x12
	isb
	mrs x6, CCSIDR_EL1
	and x7, x6, #7
	add x7, x7, #4
	ubfx x8, x6, #3, #10
	ubfx x9, x6, #13, #15
	clz w11, w8
2:
	mov x13, x8
3:
	lsl x14, x13, x11
	orr x14, x14, x12
	lsl x15, x9, x7
	orr x14, x14, x15
	dc cisw, x14
	subs x13, x13, #1
	b.ge 3b
	subs x9, x9, #1
	b.ge 2b
4:
	add x4, x4, #1
	b 1b
5:
	mov x12, #0
	msr CSSELR_EL1, x12
	dsb sy
	isb

	mrs x0, SCTLR_EL2
	bic x0, x0, x1
	msr SCTLR_EL2, x0
	mrs x0, SCTLR_EL1
	bic x0, x0, x1
	msr SCTLR_EL1, x0
	dsb sy
	.inst 0xd508751f
	dsb sy
	isb
	br x10
.size spl_jump_to, . - spl_jump_to
