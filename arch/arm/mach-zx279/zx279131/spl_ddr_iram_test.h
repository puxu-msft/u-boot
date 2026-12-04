/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ZX279131_SPL_DDR_IRAM_TEST_H
#define __ZX279131_SPL_DDR_IRAM_TEST_H

/* 描述符里 routine 字段的偏移，调用桩（spl_ddr_iram_test_entry.S）按它取被测例程；spl_ddr_iram_test.c 用静态断言核对 */
#define DDR_IRAM_TEST_VARIANT_ROUTINE	48

#ifndef __ASSEMBLY__
#include <linux/compiler.h>
#include <linux/types.h>

/* 两种变体唯一不同的数据（spl_ddr_iram_test_variant.c）。字段定长，两件的链接布局因此逐字节一致，门禁按此核对“只差描述符” */
struct ddr_iram_test_variant {
	char returned[40];	/* 本变体的 returned 标记整行（不含行尾） */
	char name[8];		/* "vendor" 或 "self" */
	ulong routine;		/* 被测 DDR 例程入口：原厂 TPL 包装 0x20b228 或 zx279131_ddr_init */
	ulong self_routine;	/* 两件都引用自研例程，DDR 本体在两件里链进同一位置；vendor 件不调用它 */
	u32 has_status;		/* 1：例程返回 int 状态（自研）；0：原厂包装没有返回值，x0 无意义 */
};

extern const struct ddr_iram_test_variant ddr_iram_test_variant;

/* board_init_f：确认 EL3、陷阱重入计数清 0、装 iRAM 陷阱向量，不调 DDR 例程 */
void ddr_iram_test_prepare(void);
/* spl_board_init：harness 主体，不返回 */
void __noreturn ddr_iram_test_run(void);

/* 以下由汇编（spl_ddr_iram_test_entry.S）定义或调用；两个变量在 BSS（上窗口），运行期不写本件所在的 [0x200000,0x208000) */
extern const u32 ddr_iram_test_vectors[];
extern u32 ddr_iram_test_trap_count;		/* 陷阱重入计数 */
extern u64 ddr_iram_test_cntpct_before;		/* 调用桩在调被测例程之前读的 CNTPCT */
void ddr_iram_test_call(void);
void ddr_iram_test_feed_watchdogs(void);
void __noreturn ddr_iram_test_after(u64 status, u64 cntpct_after);
void __noreturn ddr_iram_test_trapped(u64 vector, u64 esr, u64 elr, u64 far);
void __noreturn ddr_iram_test_reset_now(void);
#endif

#endif
