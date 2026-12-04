// SPDX-License-Identifier: GPL-2.0
/*
 * ZX279131 热态 DDR 重配测试 harness（阶段 1b 阳性对照与 1c，devices/openwrt/zte-f7610m 的 docs/08-DDR-INIT.md §4 阶段 1）：同一份代码调用被测 DDR 例程——原厂 TPL 的 DDR 包装 0x20b228（1b）或自研 zx279131_ddr_init()（1c）——两种变体只差 ddr_iram_test_variant 描述符（spl_ddr_iram_test_variant.c）。
 *
 * 前提：测试件由自研 U-Boot 的 loady 放进 iRAM [0x200000,0x208000)，经 clean-entry 存根在 EL3、MMU 与缓存关闭时从 0x200000 进入；DRAM 已由原厂初始化、正在用（热态），原厂 TPL 仍在 [0x208000,0x20d800)；自研 U-Boot 已经喂起两颗 16 s 的 LSP1 看门狗（0x14f09000、0x14f0a000），离开 U-Boot 后只有本件喂。board_init_f() 只调 ddr_iram_test_prepare()（确认 EL3、陷阱重入计数清 0、装陷阱），不调正式 DDR 例程；spl_board_init() 调 ddr_iram_test_run()：
 *  1. 确认 CurrentEL=EL3、SCTLR_EL3/EL2/EL1 的 M/C/I 都已清，VBAR_EL3 指向本件的陷阱向量并读回核对，屏蔽 IRQ/FIQ；任何一项不符就打 abort 行后复位，不调被测例程。SError（DAIF 的 A 位）保持框架 start.S 放开的状态，原厂 TPL 调 0x20b228 时是 DAIF 全屏蔽（docs/08 §1.2 第 2 步），两者在这一位上不同。
 *  2. 打 variant、state、enter 与调用前的 PGSR0，经 spl_jump_to() 按 set/way 清并失效 D-cache、ic iallu（与原厂前缀在 0x20b228 之前做的缓存维护对应），进调用桩 ddr_iram_test_call：SP 切到原厂 TPL 调 0x20b228 时的 0x20f800，喂两颗看门狗，读一次 CNTPCT，调用被测例程，返回后再读一次 CNTPCT。
 *  3. 例程返回到 ddr_iram_test_after()：打 returned、自研例程的返回值、例程前后 CNTPCT 的差（训练确实跑过的旁证）与调用后的 PGSR0，做 DRAM 自检（地址走位、四个 64 KiB 块的七种数据模式、写完等 500 ms 的延时重读），打恰好一条结论行，然后喂狗、写 TOPCRM 整机复位（ddr_iram_test_reset_now）。
 * 所有打印经本件内的 spl_console_putc（只读 FR 0x10d0d014 的 TXFF、只写 DR 0x10d0d004），不调原厂 0x21d9a0 或任何 DDR 里的代码；串口标记的格式与执行工具 tools/ddr-iram-test/run.py 的约定见 tools/u-boot/README.md。
 * PGSR0（0x08b81034）调用前后各读一次：热态下它的 done 位已经置上（阶段 1a 读到 0x80000f5f），原厂与自研的轮询都可能在本次训练完成前就通过，“例程返回”不足以证明训练跑完，通过与否以 DRAM 自检为准。
 * 切到 0x20f800 后，DDR 例程的栈（原厂包装在 MMIO 模型里用到 [0x20f6a0,0x20f800)）覆盖框架的 GD [0x20f5b0,0x20f700)：此后的代码不用 gd、不回框架。
 */

#include <config.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/compiler.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/stddef.h>
#include <linux/types.h>
#include "../../../../drivers/serial/serial_zx279_pl011.h"

#include "spl_console.h"
#include "spl_ddr_iram_test.h"
#include "spl_jump.h"
#include "spl_watchdog.h"
#include "zx279131.h"

#define DDR_IRAM_TEST_EL3		0xcUL
#define DDR_IRAM_TEST_SCTLR_MCI		(BIT(12) | BIT(2) | BIT(0))
#define DDR_IRAM_TEST_PGSR0		0x08b81034U
#define DDR_IRAM_TEST_TOPCRM		0x10e10000UL
#define DDR_IRAM_TEST_UART_FR		0x10d0d014U
/* 第二颗 LSP1 看门狗的 FEED；第一颗（0x14f09000）由 spl_watchdog_feed() 喂，两颗的日常喂狗序列相同（spl_watchdog.c、drivers/watchdog/zx279_lsp1_wdt.c） */
#define DDR_IRAM_TEST_WDT1_FEED		0x14f0a018U
#define DDR_IRAM_TEST_WDT_KEY		0x12340000U
#define DDR_IRAM_TEST_WDT_FEED_MASK	0x0cU
/* 复位前等串口发送排空（原厂 pl011_tx_empty 的判据 busy|TXFF）的上限：115200 波特下 FIFO 排空约 1.5 ms，按每轮 10–100 cycles 估算这个上限远大于它；到上限照样复位 */
#define DDR_IRAM_TEST_DRAIN_LIMIT	1000000U
/* 数据模式：每个基址一块 64 KiB */
#define DDR_IRAM_TEST_WORDS		(SZ_64K / 8)
#define DDR_IRAM_TEST_PATTERNS		7U
/* 地址走位：512 MiB 的地址位 3–28 各翻一位。基址取 0x8a800000，翻任一位得到的地址都落在 [0x82800000,0x9a800000] 内：避开 PP DMA 区（原厂 U-Boot 核过的 [0x80000000,0x80a80000)，jumbo 池推断上沿也在 0x82400000 之下）、交接记录区 [0x84500000,0x84504000) 与 DT memory 之外的 [0x9d000000,0xa0000000) */
#define DDR_IRAM_TEST_WALK_BASE		0x8a800000UL
#define DDR_IRAM_TEST_WALK_LOW		3U
#define DDR_IRAM_TEST_WALK_HIGH		28U
/* 延时重读：写完等 500 ms（远大于 64 ms 的刷新窗口）再读；等待期间每 100 ms 喂一次两颗看门狗。计数器频率取配置的 25 MHz（原厂 TPL 写的 CNTFRQ_EL0 0x017d7840 同值） */
#define DDR_IRAM_TEST_TICKS_PER_MS	(CONFIG_COUNTER_FREQUENCY / 1000)
#define DDR_IRAM_TEST_RETAIN_TICKS	(500ULL * DDR_IRAM_TEST_TICKS_PER_MS)
#define DDR_IRAM_TEST_FEED_TICKS	(100ULL * DDR_IRAM_TEST_TICKS_PER_MS)
/* 等待的轮数上限，只在计数器中途停走时起作用，到上限按“等不够”判失败；每轮耗时取决于缓存关闭时取指的快慢，没有实测，所以另按轮数每 2^20 轮喂一次狗，计数器停走时也喂到上限、打出 timer 失败行 */
#define DDR_IRAM_TEST_WAIT_LIMIT	(1U << 26)
#define DDR_IRAM_TEST_WAIT_FEED_MASK	((1U << 20) - 1)

_Static_assert(offsetof(struct ddr_iram_test_variant, routine) == DDR_IRAM_TEST_VARIANT_ROUTINE,
	       "调用桩按 DDR_IRAM_TEST_VARIANT_ROUTINE 取被测例程");

/*
 * 数据模式的四个 DRAM 基址，每处 64 KiB：PP DMA 保守上沿 0x82400000、自研 U-Boot 载入基址 0x88000000、0x90000000 之下靠后的 0x8f000000，以及上半区靠近 DT memory 上沿 0x9d000000 的 0x9c000000。
 * 都避开 PP DMA 区、交接记录区与 DT memory 之外；离开 U-Boot 后 DRAM 里没有还要用的东西（测试件只在 iRAM 里跑，结束即整机复位）。
 */
static const ulong ddr_iram_test_bases[] = { 0x82400000UL, 0x88000000UL, 0x8f000000UL, 0x9c000000UL };

static void ddr_iram_test_hex(u64 value, unsigned int digits)
{
	static const char hex[] = "0123456789abcdef";

	spl_console_puts("0x");
	while (digits--)
		spl_console_putc(hex[(value >> (digits * 4)) & 0xf]);
}

static void ddr_iram_test_field(const char *name, u64 value, unsigned int digits)
{
	spl_console_puts(name);
	ddr_iram_test_hex(value, digits);
}

static void ddr_iram_test_line(const char *text)
{
	spl_console_puts(text);
	spl_console_puts("\r\n");
}

/* 两颗看门狗各喂一次：第一颗经 spl_watchdog_feed()（与生产尾段同一份代码），第二颗照同一序列 */
void ddr_iram_test_feed_watchdogs(void)
{
	u32 value;

	spl_watchdog_feed();
	value = readl((void *)(uintptr_t)DDR_IRAM_TEST_WDT1_FEED);
	writel(DDR_IRAM_TEST_WDT_KEY | (value ^ DDR_IRAM_TEST_WDT_FEED_MASK), (void *)(uintptr_t)DDR_IRAM_TEST_WDT1_FEED);
}

static void __noreturn ddr_iram_test_reset(void)
{
	unsigned int i;

	ddr_iram_test_line("ddr-iram-test: reset");
	for (i = 0; i < DDR_IRAM_TEST_DRAIN_LIMIT; i++) {
		if (!(readl((void *)(uintptr_t)DDR_IRAM_TEST_UART_FR) & (ZX_UART_FR_BUSY_MASK | ZX_UART_FR_TXFF)))
			break;
	}
	ddr_iram_test_reset_now();
}

/* 先喂两颗看门狗再写 TOPCRM（原厂 reset_cpu 与 PSCI SYSTEM_RESET 的序列，zx279131.h）：复位万一没生效，两颗看门狗都从这次喂狗起计满 16 s 兜底 */
void __noreturn ddr_iram_test_reset_now(void)
{
	ddr_iram_test_feed_watchdogs();
	zx279131_topcrm_reset(DDR_IRAM_TEST_TOPCRM);
	for (;;)
		asm volatile("wfi");
}

static void __noreturn ddr_iram_test_abort(const char *what, u64 value)
{
	spl_console_puts("ddr-iram-test: abort ");
	spl_console_puts(what);
	ddr_iram_test_field(" ", value, 16);
	spl_console_puts("\r\n");
	ddr_iram_test_reset();
}

static u64 ddr_iram_test_current_el(void)
{
	u64 value;

	asm volatile("mrs %0, CurrentEL" : "=r"(value));
	return value;
}

static void ddr_iram_test_require_el3(void)
{
	u64 el = ddr_iram_test_current_el();

	if (el != DDR_IRAM_TEST_EL3)
		ddr_iram_test_abort("CurrentEL", el);
}

static u64 ddr_iram_test_install_trap(void)
{
	u64 vbar;

	asm volatile("msr vbar_el3, %0\n\tisb" :: "r"(ddr_iram_test_vectors) : "memory");
	asm volatile("mrs %0, vbar_el3" : "=r"(vbar));
	return vbar;
}

/* 陷阱重入计数在 BSS 里，crt0 要到 board_init_r 之前才清；这里在装陷阱之前先清 0，否则 iRAM 里的旧值会让第一次陷阱被当成重入、不打印就复位 */
void ddr_iram_test_prepare(void)
{
	ddr_iram_test_require_el3();
	WRITE_ONCE(ddr_iram_test_trap_count, 0);
	ddr_iram_test_install_trap();
}

void __noreturn ddr_iram_test_run(void)
{
	const struct ddr_iram_test_variant *variant = &ddr_iram_test_variant;
	u64 sctlr3, sctlr2, sctlr1, vbar, daif;

	ddr_iram_test_require_el3();
	asm volatile("mrs %0, sctlr_el3" : "=r"(sctlr3));
	asm volatile("mrs %0, sctlr_el2" : "=r"(sctlr2));
	asm volatile("mrs %0, sctlr_el1" : "=r"(sctlr1));
	if (sctlr3 & DDR_IRAM_TEST_SCTLR_MCI)
		ddr_iram_test_abort("sctlr_el3", sctlr3);
	if (sctlr2 & DDR_IRAM_TEST_SCTLR_MCI)
		ddr_iram_test_abort("sctlr_el2", sctlr2);
	if (sctlr1 & DDR_IRAM_TEST_SCTLR_MCI)
		ddr_iram_test_abort("sctlr_el1", sctlr1);
	vbar = ddr_iram_test_install_trap();
	if (vbar != (ulong)ddr_iram_test_vectors)
		ddr_iram_test_abort("vbar_el3", vbar);
	asm volatile("msr daifset, #3" ::: "memory");
	asm volatile("mrs %0, daif" : "=r"(daif));

	spl_console_puts("ddr-iram-test: variant ");
	spl_console_puts(variant->name);
	ddr_iram_test_field(" target ", variant->routine, 8);
	spl_console_puts("\r\n");
	ddr_iram_test_field("ddr-iram-test: state el ", ddr_iram_test_current_el(), 8);
	ddr_iram_test_field(" sctlr_el3 ", sctlr3, 8);
	ddr_iram_test_field(" sctlr_el2 ", sctlr2, 8);
	ddr_iram_test_field(" sctlr_el1 ", sctlr1, 8);
	ddr_iram_test_field(" vbar_el3 ", vbar, 8);
	ddr_iram_test_field(" daif ", daif, 8);
	spl_console_puts("\r\n");
	ddr_iram_test_line("ddr-iram-test: enter");
	ddr_iram_test_field("ddr-iram-test: pgsr0 before ", readl((void *)(uintptr_t)DDR_IRAM_TEST_PGSR0), 8);
	spl_console_puts("\r\n");
	spl_jump_to((u32)(uintptr_t)ddr_iram_test_call);
	ddr_iram_test_abort("jump returned", 0);
}

static u64 ddr_iram_test_cntpct(void)
{
	u64 value;

	asm volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(value) :: "memory");
	return value;
}

/*
 * 结论行之一：check 是检查名（data-<n> 数据模式 n、walk 地址走位、retain 延时重读、timer 计数器没走够等待时间），index 只对数据模式给出（其余传 -1）。
 * 格式：ddr-iram-test: dram selftest fail check <名> base 0x<8 位> addr 0x<8 位> expect 0x<16 位> read 0x<16 位>；timer 的 base、addr 为 0，expect 是要等的计数、read 是实际等到的计数。
 */
static noinline void ddr_iram_test_fail(const char *check, int index, ulong base, ulong addr, u64 expect, u64 value)
{
	spl_console_puts("ddr-iram-test: dram selftest fail check ");
	spl_console_puts(check);
	if (index >= 0) {
		spl_console_putc('-');
		spl_console_putc('0' + index);
	}
	ddr_iram_test_field(" base ", base, 8);
	ddr_iram_test_field(" addr ", addr, 8);
	ddr_iram_test_field(" expect ", expect, 16);
	ddr_iram_test_field(" read ", value, 16);
	spl_console_puts("\r\n");
}

/* 三种检查共用的唯一一处 64 位读回比较 */
static noinline bool ddr_iram_test_verify(const char *check, int index, ulong base, ulong addr, u64 expect)
{
	u64 value = readq((void *)addr);

	if (value == expect)
		return true;
	ddr_iram_test_fail(check, index, base, addr, expect, value);
	return false;
}

/*
 * 地址走位：先写基址与它翻转地址位 3–28 各一位得到的 26 个地址（每处写自己的地址），全部写完再逐个读回。某根地址线固定或与另一根短接时，两处写落到同一个单元，先写的那处读到后写的值。
 */
static noinline bool ddr_iram_test_walk(void)
{
	unsigned int bit;

	writeq(DDR_IRAM_TEST_WALK_BASE, (void *)DDR_IRAM_TEST_WALK_BASE);
	for (bit = DDR_IRAM_TEST_WALK_LOW; bit <= DDR_IRAM_TEST_WALK_HIGH; bit++) {
		ulong addr = DDR_IRAM_TEST_WALK_BASE ^ BIT(bit);

		writeq(addr, (void *)addr);
	}
	if (!ddr_iram_test_verify("walk", -1, DDR_IRAM_TEST_WALK_BASE, DDR_IRAM_TEST_WALK_BASE, DDR_IRAM_TEST_WALK_BASE))
		return false;
	for (bit = DDR_IRAM_TEST_WALK_LOW; bit <= DDR_IRAM_TEST_WALK_HIGH; bit++) {
		ulong addr = DDR_IRAM_TEST_WALK_BASE ^ BIT(bit);

		if (!ddr_iram_test_verify("walk", -1, DDR_IRAM_TEST_WALK_BASE, addr, addr))
			return false;
	}
	return true;
}

/* 数据模式：全 0、全 1、两种棋盘、地址、地址取反、走 1；每种模式在四个基址都写完再读，基址之间若有地址混叠，地址两种会读到别处的地址 */
static u64 ddr_iram_test_pattern(unsigned int pattern, ulong addr, unsigned int index)
{
	switch (pattern) {
	case 0:
		return 0;
	case 1:
		return ~0ULL;
	case 2:
		return 0x5555555555555555ULL;
	case 3:
		return 0xaaaaaaaaaaaaaaaaULL;
	case 4:
		return addr;
	case 5:
		return ~(u64)addr;
	default:
		return 1ULL << (index & 63);
	}
}

static noinline bool ddr_iram_test_data(void)
{
	unsigned int pattern, base, i;

	for (pattern = 0; pattern < DDR_IRAM_TEST_PATTERNS; pattern++) {
		ddr_iram_test_feed_watchdogs();
		for (base = 0; base < ARRAY_SIZE(ddr_iram_test_bases); base++) {
			for (i = 0; i < DDR_IRAM_TEST_WORDS; i++) {
				ulong addr = ddr_iram_test_bases[base] + i * 8;

				writeq(ddr_iram_test_pattern(pattern, addr, i), (void *)addr);
			}
		}
		for (base = 0; base < ARRAY_SIZE(ddr_iram_test_bases); base++) {
			for (i = 0; i < DDR_IRAM_TEST_WORDS; i++) {
				ulong addr = ddr_iram_test_bases[base] + i * 8;

				if (!ddr_iram_test_verify("data", pattern, ddr_iram_test_bases[base], addr, ddr_iram_test_pattern(pattern, addr, i)))
					return false;
			}
		}
	}
	return true;
}

/* 延时重读的值：高 32 位是地址取反、低 32 位是地址，每个字不同且两半的 0、1 各约一半 */
static u64 ddr_iram_test_retain_value(ulong addr)
{
	return ((u64)(u32)~addr << 32) | (u32)addr;
}

/* 等 RETAIN_TICKS 个计数周期，每 FEED_TICKS（或每 2^20 轮）喂一次两颗看门狗；返回实际等到的周期数（计数器停走时到 WAIT_LIMIT 轮返回，不足 RETAIN_TICKS） */
static noinline u64 ddr_iram_test_wait(void)
{
	u64 start = ddr_iram_test_cntpct();
	u64 fed = start, now = start;
	unsigned int i;

	for (i = 0; i < DDR_IRAM_TEST_WAIT_LIMIT; i++) {
		now = ddr_iram_test_cntpct();
		if (now - start >= DDR_IRAM_TEST_RETAIN_TICKS)
			break;
		if (now - fed >= DDR_IRAM_TEST_FEED_TICKS || (i & DDR_IRAM_TEST_WAIT_FEED_MASK) == DDR_IRAM_TEST_WAIT_FEED_MASK) {
			ddr_iram_test_feed_watchdogs();
			fed = now;
		}
	}
	return now - start;
}

/*
 * 延时重读：四块写入后等 500 ms 再读回，检出保持与刷新问题。started 是自检开始时的 CNTPCT：写完时计数器若没走过（停走），不等就判 timer 失败，免得没有延时的读回被当成通过。
 */
static noinline bool ddr_iram_test_retain(u64 started)
{
	unsigned int base, i;
	u64 waited;

	ddr_iram_test_feed_watchdogs();
	for (base = 0; base < ARRAY_SIZE(ddr_iram_test_bases); base++) {
		for (i = 0; i < DDR_IRAM_TEST_WORDS; i++) {
			ulong addr = ddr_iram_test_bases[base] + i * 8;

			writeq(ddr_iram_test_retain_value(addr), (void *)addr);
		}
	}
	waited = ddr_iram_test_cntpct() - started;
	if (waited)
		waited = ddr_iram_test_wait();
	if (waited < DDR_IRAM_TEST_RETAIN_TICKS) {
		ddr_iram_test_fail("timer", -1, 0, 0, DDR_IRAM_TEST_RETAIN_TICKS, waited);
		return false;
	}
	for (base = 0; base < ARRAY_SIZE(ddr_iram_test_bases); base++) {
		for (i = 0; i < DDR_IRAM_TEST_WORDS; i++) {
			ulong addr = ddr_iram_test_bases[base] + i * 8;

			if (!ddr_iram_test_verify("retain", -1, ddr_iram_test_bases[base], addr, ddr_iram_test_retain_value(addr)))
				return false;
		}
	}
	return true;
}

/* DRAM 自检：地址走位 → 数据模式 → 延时重读，第一处失败打 fail 行就停，全过打 pass；无论结果，结论行恰好一条 */
static noinline void ddr_iram_test_dram(void)
{
	u64 started = ddr_iram_test_cntpct();

	if (ddr_iram_test_walk() && ddr_iram_test_data() && ddr_iram_test_retain(started))
		ddr_iram_test_line("ddr-iram-test: dram selftest pass");
}

/* 调用桩在被测例程返回后跳到这里（SP 仍在 0x20f800 下方），status 是例程返回时的 x0，cntpct_after 是返回后读的 CNTPCT（调用前的那次在 ddr_iram_test_cntpct_before） */
void __noreturn ddr_iram_test_after(u64 status, u64 cntpct_after)
{
	const struct ddr_iram_test_variant *variant = &ddr_iram_test_variant;

	ddr_iram_test_line(variant->returned);
	if (variant->has_status) {
		ddr_iram_test_field("ddr-iram-test: status ", (u32)status, 8);
		spl_console_puts("\r\n");
	}
	ddr_iram_test_field("ddr-iram-test: cntpct ddr ", cntpct_after - ddr_iram_test_cntpct_before, 16);
	spl_console_puts("\r\n");
	ddr_iram_test_field("ddr-iram-test: pgsr0 after ", readl((void *)(uintptr_t)DDR_IRAM_TEST_PGSR0), 8);
	spl_console_puts("\r\n");
	ddr_iram_test_dram();
	ddr_iram_test_reset();
}

/* 陷阱：向量表把槽偏移、ESR/ELR/FAR 交过来（SP 已重设到 0x20f800）；行首先补 CRLF，异常可能打断了半行 */
void __noreturn ddr_iram_test_trapped(u64 vector, u64 esr, u64 elr, u64 far)
{
	ddr_iram_test_field("\r\nddr-iram-test: trap vector ", vector, 8);
	ddr_iram_test_field(" esr ", esr, 8);
	ddr_iram_test_field(" elr ", elr, 16);
	ddr_iram_test_field(" far ", far, 16);
	spl_console_puts("\r\n");
	ddr_iram_test_reset();
}
