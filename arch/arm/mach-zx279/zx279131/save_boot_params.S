/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 板级 save_boot_params：把进入 U-Boot 时的 x0–x3 存进 zx279131_entry_regs，留给 boot_control.c 判定这一次是不是经 osgi1 启动包的选择存根进入（存根交接时 x0 = 启动控制块地址、w1 = "SELE"、w2 = 它的按位取反、x3 = 启动包基址）。
 * start.S 在 reset: 的第一条就跳到这里：位置无关的自修正还没做、没有栈、MMU 与缓存关着，所以只用 x9、PC 相对寻址。adrp/add 的 lo12 是绝对低 12 位，载入地址不是 4 KiB 对齐时算出的地址会偏离数组最多 4 KiB（仍在本映像里），紧接着的对齐检查会让这种载入停在 wfi 里，不往下跑。
 * 数组放 .data 而不是 BSS：这时 BSS 还没清零，重定位时 .data 随映像整段搬走，值跟着走。
 * 上游的弱定义只在 CONFIG_BLOBLIST 时把 x0–x3 存进 saved_args；本板不开 BLOBLIST，开了的话这里要一并存 saved_args。
 */
#include <linux/linkage.h>

ENTRY(save_boot_params)
	adrp	x9, zx279131_entry_regs
	add	x9, x9, :lo12:zx279131_entry_regs
	stp	x0, x1, [x9]
	stp	x2, x3, [x9, #16]
	b	save_boot_params_ret
ENDPROC(save_boot_params)

	.section .data.zx279131_entry_regs, "aw"
	.balign	8
	.global	zx279131_entry_regs
zx279131_entry_regs:
	.quad	0, 0, 0, 0
	.size	zx279131_entry_regs, . - zx279131_entry_regs
