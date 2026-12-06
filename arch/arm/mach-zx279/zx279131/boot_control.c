// SPDX-License-Identifier: GPL-2.0
/*
 * 启动控制块：F7610M 持久启动链里 osgi1 启动包的选择存根与本 U-Boot 之间的约定（原厂一侧把启动包读进内存、跳进包头的存根，存根决定返回原厂还是跳进本 U-Boot；由谁在开机时触发存根待定）。协议的单一真源是 devices/openwrt/zte-f7610m 的 tools/uboot-persist/boot_control.h 与同目录 README.md 的“启动控制块”“U-Boot 侧规格”两节；下面的协议常量照抄它，那边的 pack.py --check 给了本源码树（--uboot-src）时逐个核对，改一边要两边一起改。控制块的地址只从控制 DT 的 memory 节点取（u-boot,boot-control = <地址 长度>，pack.py 读 u-boot.bin 追加的 DT 核对它与 boot_control.h 一致）。控制 DT 没有这个属性时本文件什么都不做。
 *
 * 一次经存根进入的过程：
 *   1. 认出（zx279131_boot_control_late_init，板级 board_late_init 调，此时环境已就绪）：进入时的 x0–x3（save_boot_params.S 存下）是存根交接的那一组（x0 = 控制块地址、x1 = BC_ENTERED、x2 = 它的按位取反、x3 = 启动包基址，32 位的两项高位为 0），并且控制块的标签、版本对上、进入标记置着且取反对得上，两样都成立才算。只看寄存器不够：别的进入方的寄存器碰巧是这组值时，存根这一次并没有交接、也没有加计数；只看控制块也不够：经串口走 clean-entry（tools/uboot-openwrt/run.py）进来时，寄存器是原厂 go 的 argc-1/argv，控制块里却可能还留着上一次经存根进入时的进入标记。只对上一样时打一行说明，不写控制块、不动环境。
 *   2. 认出之后马上清进入标记、置上“下次回原厂一次”（下称回原厂标记）并写回 DRAM。从这里到第 4 步撤掉之前，U-Boot 里的任何失败（启动列表全部失败、booti 返回、panic 之后的复位如 “FDT creation failed!”、挂死被看门狗复位）下一次进存根都直接回原厂，不依赖失败路径上还有代码可跑。随后设 zx_boot_entry=selector、zx_boot_attempt=<计数>，把 bootcmd 换成 zxboot autoboot、bootdelay 换成 -2（U-Boot 自己的倒计时不再看按键，停不停由 zxboot autoboot 判）。
 *   3. zxboot autoboot：先开 zx_selector_bootdelay 秒的窗口，串口上收到完整的停止串（zx_selector_stopkey）才留在 U-Boot，并撤掉回原厂标记（有人在场，由人决定）。没接串口时 RX 悬空，噪声随时可能送来字节，缺省的“任意一个字节就停”会让设备停在提示符上；做法同上游 AUTOBOOT_KEYED，但它是编译期开关，会连非经存根的进入一起改掉，所以只对这一条路做。窗口过后核看门狗：控制 DT 里每颗看门狗都已由 U-Boot 起好（WDT 类的 wdt_start 成功，就绪位等不到时它失败）才做无人值守的启动，不然挂死就再也回不来，直接复位回原厂。都在跑时再置一次回原厂标记（停在提示符后手动 run bootcmd 的路径同样受保护），关掉 Ctrl-C 检查并清掉已经记下的 Ctrl-C（噪声里的 0x03 会打断 hush 的 for 循环；AUTOBOOT_KEYED 同样关），执行 zx_selector_boot；它返回就是没交给操作系统，复位回原厂。配置出错（zx_selector_boot 没设、停止串超长）同样复位，不落到提示符。
 *   4. 交给操作系统（zx279131_boot_control_os_handoff，bootm_final 在打出 “Starting kernel ...” 之后调 board_quiesce_devices()，见 netfabric.c）：撤掉本 U-Boot 自动置的回原厂标记，计数留着。撤掉之后 U-Boot 还有一小段要走：bootm_final 里的 dm_remove_devices_active()（boot/bootm.c），boot_jump_linux 里的 cleanup_before_linux()、PSCI 初始化、放行次级核、切换异常级（arch/arm/lib/bootm.c）；在这一段里挂死时标记已撤，由计数兜。只有 booti 与 bootm 引导 Linux 经过 bootm_final（arm 上只有 boot_jump_linux 调它）、撤标记；其余交出方式都不经过它、不撤，下一次照样回原厂一次，本构建里有的是 go、bootelf、bootvx，以及 bootm 引导 Linux 之外的类型（ELF、RTEMS、VxWorks，和 autostart=yes 时由 do_bootm_standalone 直接调入口的 os = u-boot 独立程序映像）。开了 CONFIG_TRACE 时每次 booti、bootm 都先走一遍 fake go，同样经 bootm_final 撤标记，本构建没开。
 * 计数的语义是“经存根进了 U-Boot、还没被操作系统确认起好的连续次数”：存根进 U-Boot 前加一，加到 BC_ATTEMPT_LIMIT 就回原厂并清零；OpenWrt 起来、通过健康检查后清零（写控制块，tools/uboot-persist/README.md）。回原厂标记管的是第 2 步置上到第 4 步撤掉之间（存根回原厂时整块清，计数一并清零）；这段之外的失败由计数兜：第 4 步之后（上面那一小段与操作系统阶段：内核与用户态起不来、被看门狗复位），以及第 1 步之前（从入口到 board_late_init 之间的初始化，即 board_init_f 与 common/board_r.c 的 init_sequence_r 里 board_late_init 之前的部分，挂死或复位；它之后的 initr_net、initr_post、initr_mem 与 run_main_loop 已在标记的保护里），还有认不出经存根进入的时候（如控制 DT 缺 u-boot,boot-control），以及停止串或 zxboot stay 撤掉标记之后（提示符上 reset、嵌套提示符到点复位、挂死被看门狗复位），都没有置着的标记，每一次消耗一次计数，连续两次后第三次进存根回原厂。
 * zxboot 的其余子命令：看控制块与看门狗、手动置回原厂标记（交给操作系统时不撤）、整块清，以及给启动脚本用的 zxboot stay（见 zx_stay）。本文件的输出都以 “zxboot:” 开头：用户敲的命令就叫这个名字，搜日志一个前缀就够。
 * 控制块落在交接记录区里，U-Boot 按普通可缓存内存映射它。读之前不必失效：存根交接之前已按地址把控制块写回 DRAM，U-Boot 开 D-cache 之前整体失效过。每次写完都按地址写回 DRAM：TOPCRM 整机复位与看门狗复位都不写回脏的缓存行，下一次进存根时只看得到 DRAM 里的内容。
 */

#include <cli.h>
#include <command.h>
#include <console.h>
#include <cpu_func.h>
#include <cyclic.h>
#include <dm.h>
#include <env.h>
#include <stdio.h>
#include <time.h>
#include <vsprintf.h>
#include <wdt.h>
#include <asm/global_data.h>
#include <dm/ofnode.h>
#include <linux/compiler_attributes.h>
#include <linux/delay.h>
#include <linux/stddef.h>
#include <linux/stringify.h>
#include <linux/string.h>
#include <linux/types.h>
#include <mach/zx279131-boot-control.h>

DECLARE_GLOBAL_DATA_PTR;

/* 协议常量，照抄 tools/uboot-persist/boot_control.h（一行一个整数字面量，pack.py --check --uboot-src 按行读它们）：控制块的大小与三个字段的偏移、标签、版本、两个标记的魔数与计数上限，存根交接时 x3 里的启动包基址 */
#define BC_SIZE			0x40
#define BC_OFF_VENDOR		0x08
#define BC_OFF_ATTEMPTS		0x10
#define BC_OFF_ENTERED		0x18
#define BC_TAG			0x48424331	/* "HBC1" */
#define BC_VERSION		1
#define BC_VENDOR_ONCE		0x564e4452	/* "VNDR"：下次回原厂一次 */
#define BC_ENTERED		0x53454c45	/* "SELE"：这一次是经存根进的 U-Boot */
#define BC_ATTEMPT_LIMIT	3
#define PKG_LOAD_BASE		0x90000000

/* zxboot autoboot 的停止串最长多少字节（与上游 autoboot 的 DELAY_STOP_STR_MAX_LENGTH 同量级） */
#define ZX_STOPKEY_MAX		64

/* 一个字段：值与它的按位取反，取反对不上就当这个字段无效 */
struct zx_bc_field {
	u32 val;
	u32 inv;
};

/* 布局同 boot_control.h 的 BC_OFF_*；0x20 起保留、写 0 */
struct zx_boot_control {
	u32 tag;
	u32 version;
	struct zx_bc_field vendor;
	struct zx_bc_field attempts;
	struct zx_bc_field entered;
	u32 reserved[8];
};

_Static_assert(sizeof(struct zx_boot_control) == BC_SIZE, "boot control block size");
_Static_assert(offsetof(struct zx_boot_control, vendor) == BC_OFF_VENDOR && offsetof(struct zx_boot_control, attempts) == BC_OFF_ATTEMPTS &&
	       offsetof(struct zx_boot_control, entered) == BC_OFF_ENTERED, "boot control block layout");

/* save_boot_params.S 存下的进入时 x0–x3 */
extern u64 zx279131_entry_regs[4];

/* 本 U-Boot 自己置了回原厂标记的那个控制块，交给操作系统时撤；没置、已撤或是 zxboot vendor-once 手动置的为 NULL */
static struct zx_boot_control *zx_bc_armed;

static void zx_bc_set(struct zx_bc_field *f, u32 val)
{
	f->val = val;
	f->inv = ~val;
}

static bool zx_bc_is(const struct zx_bc_field *f, u32 val)
{
	return f->val == val && f->inv == ~val;
}

/* 控制 DT 的 memory 节点里的 u-boot,boot-control；没有这个属性返回 NULL，有而不是 DRAM 里一块至少 BC_SIZE 字节、8 字节对齐的区域时打一行并返回 NULL */
static struct zx_boot_control *zx_bc_locate(void)
{
	u32 prop[2];

	if (ofnode_read_u32_array(ofnode_path("/memory"), "u-boot,boot-control", prop, 2))
		return NULL;
	if (prop[1] < BC_SIZE || prop[0] % 8 || prop[0] < gd->ram_base || (u64)prop[0] + BC_SIZE > gd->ram_base + gd->ram_size) {
		printf("zxboot: u-boot,boot-control = <%#x %#x> in the control DT is not an 8-byte aligned block of at least %#x bytes inside DRAM, ignored\n",
		       prop[0], prop[1], BC_SIZE);
		return NULL;
	}
	return (struct zx_boot_control *)(uintptr_t)prop[0];
}

static bool zx_bc_valid(const struct zx_boot_control *bc)
{
	return bc->tag == BC_TAG && bc->version == BC_VERSION;
}

/* 同存根：取反对不上或大于上限按 0 */
static u32 zx_bc_attempts(const struct zx_boot_control *bc)
{
	return bc->attempts.inv == ~bc->attempts.val && bc->attempts.val <= BC_ATTEMPT_LIMIT ? bc->attempts.val : 0;
}

static void zx_bc_flush(struct zx_boot_control *bc)
{
	flush_dcache_range((ulong)bc, (ulong)bc + BC_SIZE);
}

/* 整块重写成“有效、三个字段都清”，与存根回原厂时写的相同（不写回，由调用方写回） */
static void zx_bc_reset(struct zx_boot_control *bc)
{
	memset(bc, 0, sizeof(*bc));
	bc->tag = BC_TAG;
	bc->version = BC_VERSION;
	zx_bc_set(&bc->vendor, 0);
	zx_bc_set(&bc->attempts, 0);
	zx_bc_set(&bc->entered, 0);
}

/*
 * 置回原厂标记并写回 DRAM；标签、版本无效时先整块初始化（计数 0、进入标记清）。automatic 为真表示本 U-Boot 自己置的（交给操作系统、收到停止串时撤），为假表示 zxboot vendor-once 手动置的（不撤）；手动置着的标记再被自动置一次时仍算手动的，“zxboot vendor-once; run bootcmd”交给操作系统之后标记照样留着。
 * noinline：tools/uboot-persist/e2e 的变异件对照（run_e2e.py --mutants）按 System.map 定位，要求它是一个单独的函数：在 zx279131_boot_control_late_init、do_zxboot 与 zx_bc_give_up 里找调它的 bl，在它自己的范围里找算 by_hand 的那条 cset。
 */
static noinline void zx_bc_arm(struct zx_boot_control *bc, bool automatic)
{
	bool by_hand = zx_bc_valid(bc) && zx_bc_is(&bc->vendor, BC_VENDOR_ONCE) && zx_bc_armed != bc;

	if (!zx_bc_valid(bc))
		zx_bc_reset(bc);
	zx_bc_set(&bc->vendor, BC_VENDOR_ONCE);
	zx_bc_flush(bc);
	zx_bc_armed = automatic && !by_hand ? bc : NULL;
}

/*
 * 撤掉本 U-Boot 自动置的回原厂标记并写回 DRAM，计数与进入标记不动；没有自动置的标记（没置过、已撤、手动置的）时什么都不写。
 * noinline：e2e 的变异件对照在 zx_stay 里找调它的 bl。
 */
static noinline void zx_bc_disarm(const char *why)
{
	struct zx_boot_control *bc = zx_bc_armed;

	zx_bc_armed = NULL;
	if (!bc || !zx_bc_valid(bc) || !zx_bc_is(&bc->vendor, BC_VENDOR_ONCE))
		return;
	zx_bc_set(&bc->vendor, 0);
	zx_bc_flush(bc);
	printf("zxboot: vendor-once withdrawn (%s)\n", why);
}

void zx279131_boot_control_late_init(void)
{
	struct zx_boot_control *bc = zx_bc_locate();
	const u64 *r = zx279131_entry_regs;
	bool regs, entered;
	u32 n;

	if (!bc)
		return;
	regs = r[0] == (uintptr_t)bc && r[1] == BC_ENTERED && r[2] == (u32)~BC_ENTERED && r[3] == PKG_LOAD_BASE;
	entered = zx_bc_valid(bc) && zx_bc_is(&bc->entered, BC_ENTERED);
	if (!regs) {
		if (entered)
			printf("zxboot: the block at %#lx carries an entered mark, but the entry registers are not the selector's: not a selector boot, block left as is\n",
			       (ulong)bc);
		return;
	}
	if (!entered) {
		printf("zxboot: the entry registers are the selector's, but the block at %#lx has %s: not a selector boot, block left as is\n",
		       (ulong)bc, zx_bc_valid(bc) ? "no entered mark" : "no valid tag and version");
		return;
	}

	n = zx_bc_attempts(bc);
	zx_bc_set(&bc->entered, 0);
	zx_bc_arm(bc, true);
	env_set("zx_boot_entry", "selector");
	env_set_ulong("zx_boot_attempt", n);
	if (!IS_ENABLED(CONFIG_CMD_ZXBOOT)) {
		printf("zxboot: entered via selector, attempt %u/%u, vendor-once armed until an OS takes over; this U-Boot has no zxboot command (CMD_ZXBOOT): bootcmd left as is\n",
		       n, BC_ATTEMPT_LIMIT);
		return;
	}
	env_set("bootcmd", "zxboot autoboot");
	env_set("bootdelay", "-2");
	printf("zxboot: entered via selector, attempt %u/%u, vendor-once armed until an OS takes over; bootcmd \"zxboot autoboot\"\n",
	       n, BC_ATTEMPT_LIMIT);
}

void zx279131_boot_control_os_handoff(void)
{
	zx_bc_disarm("handing over to the OS; the attempt counter stays for its health check");
}

#ifdef CONFIG_CMD_ZXBOOT
/*
 * 无人值守的启动要求控制 DT 里的每颗看门狗都已由 U-Boot 起好（wdt_is_running）：一颗也没有（没编看门狗驱动、DT 没登记）或有一颗没起来，都不算。verbose 时逐颗打出来。
 */
static bool zx_watchdogs_running(bool verbose)
{
#if CONFIG_IS_ENABLED(WDT)
	struct udevice *dev;
	struct uclass *uc;
	int total = 0, down = 0;

	if (!uclass_get(UCLASS_WDT, &uc)) {
		uclass_foreach_dev(dev, uc) {
			bool up = wdt_is_running(dev);

			total++;
			down += !up;
			if (verbose)
				printf("  watchdog %s: %s\n", dev->name, up ? "running" : "not running");
		}
	}
	if (!total && verbose)
		printf("  no watchdog device in the control DT\n");
	return total && !down;
#else
	if (verbose)
		printf("  this U-Boot is built without watchdog support (CONFIG_WDT)\n");
	return false;
#endif
}

/*
 * 等 delay 秒，期间串口上依次收到 key 的全部字节（可以夹在别的字节之后）就返回 true。连续不断的噪声会让 tstc() 一直为真，内层循环同样按截止时间退出，并且每个字节都 schedule() 一次（看门狗照常喂）。
 */
static bool zx_wait_stopkey(int delay, const char *key)
{
	size_t len = strlen(key), have = 0;
	ulong start = get_timer(0), window = (ulong)delay * 1000;
	char seen[ZX_STOPKEY_MAX];

	while (get_timer(start) < window) {
		while (tstc() && get_timer(start) < window) {
			char c = getchar();

			if (have < len) {
				seen[have++] = c;
			} else {
				memmove(seen, seen + 1, len - 1);
				seen[len - 1] = c;
			}
			if (have == len && !memcmp(seen, key, len))
				return true;
			schedule();
		}
		udelay(10000);
	}
	return false;
}

/*
 * 无人值守的启动走不下去（配置出错、看门狗没全起好、zx_selector_boot 返回）：回原厂标记置着，复位；下一次进存根直接回原厂。这里的置标记在停止串撤掉标记之后手动 run bootcmd 时起决定作用。
 * noinline：e2e 的变异件对照按本函数里调 zx_bc_arm 的 bl 定位。
 */
static noinline int zx_bc_give_up(struct zx_boot_control *bc, const char *why)
{
	printf("zxboot: %s: returning to the vendor system once\n", why);
	zx_bc_arm(bc, true);
	return do_reset(NULL, 0, 0, NULL);
}

static int zx_autoboot(struct zx_boot_control *bc)
{
	const char *key = env_get("zx_selector_stopkey");
	const char *boot = env_get("zx_selector_boot");
	const char *s = env_get("zx_selector_bootdelay");
	int delay = s ? (int)simple_strtol(s, NULL, 10) : 0;
	int prev;

	if (!boot)
		return zx_bc_give_up(bc, "zx_selector_boot is not set");
	if (key && strlen(key) > ZX_STOPKEY_MAX)
		return zx_bc_give_up(bc, "zx_selector_stopkey is longer than " __stringify(ZX_STOPKEY_MAX) " bytes");
	if (key && *key && delay > 0) {
		printf("zxboot: booting in %d s, type \"%s\" to stay in U-Boot\n", delay, key);
		if (zx_wait_stopkey(delay, key)) {
			zx_bc_disarm("stop key received");
			printf("zxboot: staying in U-Boot (\"run bootcmd\" boots again)\n");
			return CMD_RET_SUCCESS;
		}
	} else {
		printf("zxboot: no stop window (zx_selector_bootdelay \"%s\", zx_selector_stopkey \"%s\")\n", s ? s : "", key ? key : "");
	}
	if (!zx_watchdogs_running(true))
		return zx_bc_give_up(bc, "not every watchdog is running, an unattended boot could hang for good");
	zx_bc_arm(bc, true);
	prev = disable_ctrlc(1);
	clear_ctrlc();
	run_command_list(boot, -1, 0);
	disable_ctrlc(prev);
	return zx_bc_give_up(bc, "zx_selector_boot returned without handing over to an OS");
}

/*
 * zxboot stay <秒>|forever：在这里进一个嵌套的命令行提示符，不返回。给启动顺序里取到的启动脚本用（如主机经网络一级发布的交互脚本）：经存根进入时脚本跑在 zxboot autoboot 的启动列表里，脚本返回后启动列表的 for 循环会接着试下一级，整张列表返回后 zx_autoboot 复位回原厂，脚本自己跳不出这两层、回不到主循环的提示符；在这里直接进 cli_loop 就不经过它们。
 * 超时由本命令设 bootretry（CONFIG_BOOT_RETRY 加 RESET_TO_RETRY）：每个提示符出现后 <秒> 内没收到完整的一行就复位（common/cli_hush.c 的 get_user_input 每读一行前重新计时，读到一半不顺延）；forever 设成 -1、不超时。参数必给：主机发布的脚本无人接时要能回到启动链，不给参数时由调用方事先设 bootretry 的写法，忘设或展开成空就永不超时，设成 0 或非数字就每个提示符立即复位。
 * 进提示符前照停止串的做法撤掉本 U-Boot 自动置的回原厂标记（手动置的留着），交互方不接时由到点复位与计数把设备带回启动链（见文件头的计数）；恢复 Ctrl-C 检查并清掉已记下的 Ctrl-C（zx_autoboot 执行启动列表时关了它）。stdin、stdout 接哪些设备由调用方事先设好（经网络时 stdin 只接 nc，悬空的串口 RX 上的噪声进不了命令行）。
 * 嵌套提示符里 reset、run bootcmd 照常（bootretry 留着，之后的提示符照样计时）；旧 hush 在交互输入上不接受 exit（common/cli_hush.c 的 parse_stream_outer），读串口或 nc 也不会读到文件尾，cli_loop 不返回。不用控制块，控制 DT 缺 u-boot,boot-control 时照样可用。
 * noinline：e2e 的变异件对照在本函数的范围里找调 zx_bc_disarm 与 disable_ctrlc 的 bl。
 */
static noinline int zx_stay(const char *arg)
{
	ulong secs = 0;
	char *end;

	if (strcmp(arg, "forever")) {
		secs = dectoul(arg, &end);
		if (!*arg || *end || strlen(arg) > 9 || !secs)
			return CMD_RET_USAGE;
		if (!IS_ENABLED(CONFIG_RESET_TO_RETRY)) {
			printf("zxboot: stay %lu needs CONFIG_RESET_TO_RETRY, this U-Boot cannot reset at an unanswered prompt\n", secs);
			return CMD_RET_FAILURE;
		}
	}
	env_set("bootretry", secs ? simple_itoa(secs) : "-1");
	zx_bc_disarm("a boot script asked to stay in U-Boot");
	disable_ctrlc(0);
	clear_ctrlc();
	if (secs)
		printf("zxboot: staying in U-Boot at a nested prompt as the boot script asked (stdin %s; the board resets when a prompt gets no command line within %lu s; \"reset\" or \"run bootcmd\" boots again)\n",
		       env_get("stdin") ?: "?", secs);
	else
		printf("zxboot: staying in U-Boot at a nested prompt as the boot script asked (stdin %s; no timeout; \"reset\" or \"run bootcmd\" boots again)\n",
		       env_get("stdin") ?: "?");
	cli_loop();
	return CMD_RET_FAILURE;
}

static void zx_bc_show(const struct zx_boot_control *bc)
{
	const char *entry = env_get("zx_boot_entry");
	bool wdt_ok;

	printf("zxboot: block at %#lx: tag %08x version %u: %s\n", (ulong)bc, bc->tag, bc->version,
	       zx_bc_valid(bc) ? "valid" : "not valid (the selector treats it as cold-boot garbage: no vendor-once, attempt counter 0)");
	if (zx_bc_valid(bc)) {
		printf("  vendor-once  %08x/%08x  %s\n", bc->vendor.val, bc->vendor.inv,
		       !zx_bc_is(&bc->vendor, BC_VENDOR_ONCE) ? "not set" :
		       zx_bc_armed == bc ? "armed by this U-Boot, withdrawn when an OS takes over" : "set: the next selector run returns to the vendor system once");
		printf("  attempts     %08x/%08x  %u (the selector returns to the vendor system when its increment reaches %u; the OS clears it once healthy)\n",
		       bc->attempts.val, bc->attempts.inv, zx_bc_attempts(bc), BC_ATTEMPT_LIMIT);
		printf("  entered      %08x/%08x  %s\n", bc->entered.val, bc->entered.inv, zx_bc_is(&bc->entered, BC_ENTERED) ? "set" : "not set");
	}
	printf("  this boot: %s\n", entry && !strcmp(entry, "selector") ? "entered via selector (zx_boot_entry=selector)" : "not entered via selector");
	printf("  watchdogs:\n");
	wdt_ok = zx_watchdogs_running(true);
	printf("  unattended boot (zxboot autoboot): %s\n", wdt_ok ? "allowed, every watchdog is running" : "refused, not every watchdog is running");
}

static int do_zxboot(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	struct zx_boot_control *bc;

	if (argc >= 2 && !strcmp(argv[1], "stay"))
		return argc == 3 ? zx_stay(argv[2]) : CMD_RET_USAGE;
	if (argc != 2)
		return CMD_RET_USAGE;
	bc = zx_bc_locate();
	if (!bc) {
		printf("zxboot: the control DT has no usable u-boot,boot-control\n");
		return CMD_RET_FAILURE;
	}
	if (!strcmp(argv[1], "status")) {
		zx_bc_show(bc);
	} else if (!strcmp(argv[1], "autoboot")) {
		return zx_autoboot(bc);
	} else if (!strcmp(argv[1], "vendor-once")) {
		zx_bc_arm(bc, false);
		printf("zxboot: vendor-once set by hand, the next selector run returns to the vendor system once (kept when an OS is booted)\n");
	} else if (!strcmp(argv[1], "clear")) {
		zx_bc_reset(bc);
		zx_bc_flush(bc);
		zx_bc_armed = NULL;
		printf("zxboot: block cleared (vendor-once, attempt counter and entered mark)\n");
	} else {
		return CMD_RET_USAGE;
	}
	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(zxboot, 3, 0, do_zxboot,
	   "boot control block shared with the osgi1 selector stub",
	   "status      - show the block, the watchdogs and whether this boot came through the selector\n"
	   "zxboot autoboot    - the selector path's autoboot: stop window (zx_selector_bootdelay, zx_selector_stopkey), watchdog check, then zx_selector_boot; returns to the vendor system once if no OS is booted\n"
	   "zxboot vendor-once - make the next selector run return to the vendor system once (kept when an OS is booted)\n"
	   "zxboot clear       - clear the whole block (vendor-once, attempt counter, entered mark)\n"
	   "zxboot stay <s>|forever - for a boot script: withdraw the vendor-once this U-Boot armed and enter a nested prompt that does not return; a prompt that gets no command line within <s> seconds resets the board (sets bootretry; set stdin first)");
#endif
