/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Amlogic Meson8b（S805）32 KiB Mask ROM SPL 汇编入口。
 *
 * 布局满足 Meson8b Mask ROM（SVN:B72）硬性契约：
 *   +0x000 : 冷启动入口（从 eMMC boot0 加载至 SRAM 0xd9000000）
 *   +0x030 : Mask ROM USB 线刷 ddr_init 入口（keep_power=True 返回 BootROM）
 *   +0x034 : 纯内存 SRAM 自测入口（从运行中 U-Boot dcache off; go 0xd9000034 调用）
 *   +0x1b0 : 魔数 "M3HHREV0"、+0x1b8 16 位 XOR 校验和（覆盖 [0..0x1b0) 与 [0x200..0x2000)）
 *   +0x1fe : 引导扇区尾标 0x55 0xaa
 *   +0x200 : 主线 TPL（未压缩 u-boot.bin）载荷描述头（ALM8 魔数、偏移、长度、CRC32、载入地址）
 */

	.syntax unified
	.arch armv7-a
	.arm

	.section .vectors, "ax"
	.global _start
_start:
	b	spl_cold_entry		/* +0x00: Reset / eMMC boot0 冷启动 */
	b	spl_exc_hang		/* +0x04: Undef */
	b	spl_exc_hang		/* +0x08: SVC */
	b	spl_exc_hang		/* +0x0c: Prefetch Abort */
	b	spl_exc_hang		/* +0x10: Data Abort */
	b	spl_exc_hang		/* +0x14: Reserved */
	b	spl_exc_hang		/* +0x18: IRQ */
	b	spl_exc_hang		/* +0x1c: FIQ */

	.org 0x30
	b	spl_usb_entry		/* +0x30: Mask ROM USB ddr_init 入口 */
	b	spl_ramtest_entry	/* +0x34: 纯内存 SRAM 自测入口 */

	.org 0x1b0
	.global __m8b_rom_hdr
__m8b_rom_hdr:
	.ascii	"M3HHREV0"		/* +0x1b0: Meson8b ROM 魔数 */
	.short	0x0000			/* +0x1b8: XOR16 校验和，由 m8b-pack-boot0.py 回填 */
	.short	0x0000			/* +0x1ba: 保留 */
	.word	0x00000000		/* +0x1bc */
	.word	0xfe0b0101		/* +0x1c0: 沿用原厂头字段 */
	.word	0x3ec1e07f		/* +0x1c4 */
	.word	0xa9e00000		/* +0x1c8 */
	.word	0x00000075		/* +0x1cc */

	.org 0x1fe
	.short	0xaa55			/* +0x1fe: 55 aa 尾标 */

	.org 0x200
	.global __alm8_tpl_hdr
__alm8_tpl_hdr:
	.word	0x384d4c41		/* +0x200: magic "ALM8" */
	.word	0x00008000		/* +0x204: tpl_off（eMMC boot0 偏移 32 KiB） */
	.word	0x00000000		/* +0x208: tpl_size（由 m8b-pack-boot0.py 回填） */
	.word	0x00000000		/* +0x20c: tpl_crc32（由 m8b-pack-boot0.py 回填） */
	.word	0x10000000		/* +0x210: tpl_load_addr（主线 U-Boot TEXT_BASE） */
	.word	0x00000000		/* +0x214: flags / 保留 */

	.text

spl_cold_entry:
	cpsid	if
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #(1 << 13)	/* 清 SCTLR.V，用 VBAR 向量 */
	bic	r0, r0, #(1 << 2)	/* 关 D-Cache */
	bic	r0, r0, #(1 << 0)	/* 关 MMU */
	mcr	p15, 0, r0, c1, c0, 0
	isb

	ldr	r0, =0xd9000000
	mcr	p15, 0, r0, c12, c0, 0
	isb

	ldr	sp, =0xd901f800
	bl	spl_clear_bss
	bl	meson8b_spl_cold_main
	b	spl_exc_hang

spl_usb_entry:
	push	{r4-r12, lr}
	bl	spl_clear_bss
	bl	meson8b_spl_usb_main
	pop	{r4-r12, pc}

spl_ramtest_entry:
	cpsid	if
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #(1 << 13)
	bic	r0, r0, #(1 << 2)
	bic	r0, r0, #(1 << 0)
	mcr	p15, 0, r0, c1, c0, 0
	isb

	ldr	r0, =0xd9000000
	mcr	p15, 0, r0, c12, c0, 0
	isb

	ldr	sp, =0xd901f800
	bl	spl_clear_bss
	bl	meson8b_spl_ramtest_main
	b	spl_exc_hang

spl_clear_bss:
	ldr	r0, =__bss_start
	ldr	r1, =__bss_end
	mov	r2, #0
1:
	cmp	r0, r1
	strlo	r2, [r0], #4
	blo	1b
	bx	lr

/* 异常或致命错误兜底：触发看门狗立即整片复位，交由 Mask ROM 走下一引导源 */
spl_exc_hang:
	ldr	r0, =0xc1109904
	mov	r1, #0
	str	r1, [r0]
	ldr	r0, =0xc1109900
	ldr	r1, =0x0f080010
	str	r1, [r0]
2:
	wfi
	b	2b
