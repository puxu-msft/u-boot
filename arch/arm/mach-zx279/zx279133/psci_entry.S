/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ZX279133 PSCI 服务端（psci.c）里只能用汇编写的三段，都在安全段（._secure.text）里，Linux 运行期间仍可执行。
 *   zx279133_psci_secondary_entry：次级核的 EL3 入口。psci_arch_init 把它写进放行地址，原厂 U-Boot 的 MULTIENTRY 等待环读到后在 EL3 上 br 过来；CPU_OFF 之后调用核也回到这里，在 EL3 上等下一次 CPU_ON。
 *   zx279133_psci_enter_ns：按 CPU_ON 给的入口与 context 进非安全 EL2，用与启动核同一个宏（asm/macro.h 的 armv8_switch_to_el2_m）。
 *   zx279133_psci_flush_l1：本核 L1 数据缓存按 set/way 写回并作废（CPU_OFF 用）。
 *
 * 入口不依赖进入时的状态。从原厂等待环过来时（设备 docs/08-EL3-CHAINLOAD-ANALYSIS.md §10 的停靠点）：EL3，SCTLR_EL3 的 M、C、I 为 0，DAIF 是复位时的全屏蔽，SP 没设过，VBAR_EL3 指着原厂 U-Boot 的向量（DDR 0x9f6a6800），SMPEN 已由掩膜 ROM 置上，x0 是入口地址本身。这里先屏蔽 DAIF；第一次用到栈之前只有 bl（只写 x30），psci_setup_vectors 只用 x0；VBAR_EL3 先换成 psci.S 的向量，再整值写 SCTLR_EL3，一个 isb 同时生效；SP 取本核的安全栈顶。SMPEN 与其余逐核寄存器在 zx279133_psci_secondary_main 里重写。
 */

#include <config.h>
#include <linux/linkage.h>
#include <asm/macro.h>
#include <asm/psci.h>
#include <asm/system.h>

/* SCTLR_EL3 只留 RES1 位（bit4、5、11、16、18、22、23、28、29）：MMU、对齐检查、D-cache、I-cache 都关，小端。启动核在 cleanup_before_linux 之后同样关着 MMU 与 D-cache，两颗核对安全段每核表的访存因此都不经缓存 */
#define ZX279133_PSCI_SCTLR_EL3		0x30c50830

.pushsection ._secure.text, "ax"

/* SP 与 psci.S 的 handle_sync 同一算法（__secure_stack_end − Aff0 × ARM_PSCI_STACK_SIZE），所以 Aff0 必须小于 CONFIG_ARMV8_PSCI_NR_CPUS（init.c 填表时核对）。zx279133_psci_secondary_main 不返回 */
ENTRY(zx279133_psci_secondary_entry)
	msr	daifset, #0xf
	bl	psci_setup_vectors
	ldr	x0, =ZX279133_PSCI_SCTLR_EL3
	msr	sctlr_el3, x0
	isb
	bl	psci_get_cpu_id
	adr	x9, __secure_stack_end
	lsl	x0, x0, #ARM_PSCI_STACK_SHIFT
	sub	x0, x9, x0
	msr	spsel, #1
	mov	sp, x0
	bl	zx279133_psci_secondary_main
1:	wfi
	b	1b
ENDPROC(zx279133_psci_secondary_entry)

/* x0 = 入口，x1 = context。按 PSCI 规范进入时 x0 = context，x1–x3 清零 */
ENTRY(zx279133_psci_enter_ns)
	mov	x19, x0
	mov	x0, x1
	mov	x1, xzr
	mov	x2, xzr
	mov	x3, xzr
	mov	x20, #ES_TO_AARCH64
	armv8_switch_to_el2_m x19, x20, x21
ENDPROC(zx279133_psci_enter_ns)

/*
 * 只做 L1（CSSELR = 0）：本核私有的那一级。L2 是两颗核共享的，核没断电、SMPEN 仍置着，L2 照常参与一致性，不动它。按 CCSIDR 算 set/way 的位置，同 TF-A 的 dcsw_op_level1：先 dsb sy，让之前的写在按 set/way 维护之前完成。只用 x0–x7，不碰栈。
 */
ENTRY(zx279133_psci_flush_l1)
	dsb	sy
	msr	csselr_el1, xzr
	isb
	mrs	x0, ccsidr_el1
	and	x1, x0, #7
	add	x1, x1, #4		/* x1 = log2(行字节数) */
	ubfx	x2, x0, #3, #10		/* x2 = way 数 − 1 */
	ubfx	x3, x0, #13, #15	/* x3 = set 数 − 1 */
	clz	w4, w2			/* x4 = way 号在 set/way 字里的左移量 */
1:	mov	x5, x2			/* way 从大到小 */
2:	lsl	x6, x5, x4
	lsl	x7, x3, x1
	orr	x6, x6, x7		/* level 字段（bit1–3）为 0，即 L1 */
	dc	cisw, x6
	subs	x5, x5, #1
	b.ge	2b
	subs	x3, x3, #1
	b.ge	1b
	dsb	sy
	isb
	ret
ENDPROC(zx279133_psci_flush_l1)

.ltorg
.popsection
