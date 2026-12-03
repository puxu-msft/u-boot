// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 的 DDR 初始化：原厂三档参数、板级 ID 与频率覆盖映射均保留，MMIO 逐笔序列照原厂 TPL；新增有界轮询与 PGSR0 错误位检查，失败时直接经 UART0 报出步骤。
 * 依据：devices/openwrt/zte-f7610m/docs/08-DDR-INIT.md §1.3、§2 与附录 A（亲验字节；模拟得到的写值只用于参数表，不代表真机终值）。
 */

#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/types.h>

#include "ddr.h"

#define ZX279131_DDR_CTRL		0x08b80000U
#define ZX279131_DDR_PHY		0x08b81000U
#define ZX279131_TOPCRM		0x10e10000U
#define ZX279131_PINMUX		0x10e20000U
#define ZX279131_GPIO		0x10d10000U
#define ZX279131_UART0		0x10d0d000U

#define ZX279131_DDR_PLL0		(ZX279131_TOPCRM + 0x30)
#define ZX279131_DDR_PLL1		(ZX279131_TOPCRM + 0x34)
#define ZX279131_DDR_RESET		(ZX279131_TOPCRM + 0x4c)
#define ZX279131_DDR_FREQ_OVERRIDE	0x20fffcU

#define ZX279131_DDR_PIR		(ZX279131_DDR_PHY + 0x04)
#define ZX279131_DDR_PGSR0		(ZX279131_DDR_PHY + 0x34)
#define ZX279131_DDR_STAT		(ZX279131_DDR_CTRL + 0x04)
#define ZX279131_DDR_DFIMISC		(ZX279131_DDR_CTRL + 0x1b0)
#define ZX279131_DDR_SWCTL		(ZX279131_DDR_CTRL + 0x320)
#define ZX279131_DDR_PWRCTL		(ZX279131_DDR_CTRL + 0x30)

/* 软件轮询上界，不是实测超时：按每轮 10–100 cycles、CPU 25–900 MHz 估算，1e6 轮约 11 ms–4 s，低于 16 s 看门狗窗口；真实 DDR 训练耗时仍须在阶段 1a/1f 核对 */
#define ZX279131_DDR_POLL_LIMIT	1000000U
#define ZX279131_DDR_PGSR0_DONE0	GENMASK(3, 0)
#define ZX279131_DDR_PGSR0_IDONE	BIT(0)
#define ZX279131_DDR_PGSR0_QSGDONE	BIT(6)
#define ZX279131_DDR_PGSR0_TRAIN_DONE	GENMASK(11, 8)
/* PUB PGSR0 的 ZC/WL/QSG/WLA/RD/WD/RE/WE 错误位；位义取自上游公开 multiPHY 布局，未与 ZX279131 原厂文档核对。本序列不请求 VREF/CA 训练，排除 VERR(bit19) 与警告 CAWRN(bit29) */
#define ZX279131_DDR_PGSR0_ERRORS	GENMASK(27, 20)

struct zx279131_ddr_pll {
	u16 refdiv;
	u16 fbdiv;
	u8 postdiv1;
	u8 postdiv2;
};

struct zx279131_ddr_write {
	u32 addr;
	u32 value[3];
};

/* 档 0 = 533 MHz（"2133"），档 1 = 400 MHz（"1600" 或其它板级 ID），档 2 = 333 MHz（"1333" 或 ID 0x82/0x1a/0xbb） */
static const struct zx279131_ddr_pll zx279131_ddr_plls[] = {
	{ 25, 2133, 2, 2 },
	{ 1, 48, 3, 1 },
	{ 1, 40, 3, 1 },
};

/* 原厂主例程的 80 笔静态写，次序跨三档相同；值由 build/ddr-init/mmio-trace-*.tsv 生成 */
static const struct zx279131_ddr_write zx279131_ddr_writes[] = {
	{ 0x08b81014, { 0x020046a0, 0x020046a0, 0x020046a0 } }, /* PUB.PGCR1 */
	{ 0x08b8101c, { 0xc0aae040, 0xc0aae040, 0xc0aae040 } }, /* PUB.PGCR3 */
	{ 0x08b81080, { 0x00038000, 0x000b8000, 0x000b8000 } }, /* PUB.PLLCR? */
	{ 0x08b81090, { 0x0064401b, 0x0020401b, 0x0020401b } }, /* PUB.DSGCR */
	{ 0x08b81088, { 0x20801884, 0x20801885, 0x20801885 } }, /* PUB.DXCCR */
	{ 0x08b81040, { 0x0d20684f, 0x0d20684f, 0x0d20684f } }, /* PUB.PTR0 */
	{ 0x08b81044, { 0x0a2903a9, 0x0a2903a9, 0x0a2903a9 } }, /* PUB.PTR1 */
	{ 0x08b81100, { 0x0000040b, 0x0000040b, 0x0000040b } }, /* PUB.DCR */
	{ 0x08b81180, { 0x00000124, 0x00000d70, 0x00000b50 } }, /* PUB.MR0 */
	{ 0x08b81184, { 0x00000044, 0x0000004c, 0x0000004c } }, /* PUB.MR1 */
	{ 0x08b81188, { 0x00000028, 0x00000018, 0x00000010 } }, /* PUB.MR2 */
	{ 0x08b80000, { 0x01040401, 0x01040401, 0x01040401 } }, /* MSTR */
	{ 0x08b80010, { 0x00000010, 0x00000010, 0x00000010 } }, /* MRCTRL0 */
	{ 0x08b80014, { 0x00000000, 0x00000000, 0x00000000 } }, /* MRCTRL1 */
	{ 0x08b80030, { 0x00000000, 0x00000000, 0x00000000 } }, /* PWRCTL */
	{ 0x08b80034, { 0x00402010, 0x00402010, 0x00402010 } }, /* PWRTMG */
	{ 0x08b80038, { 0x00040003, 0x00040003, 0x00040003 } }, /* HWLPCTL */
	{ 0x08b80050, { 0x00210000, 0x00210000, 0x00210000 } }, /* RFSHCTL0 */
	{ 0x08b80060, { 0x00000000, 0x00000000, 0x00000000 } }, /* RFSHCTL3 */
	{ 0x08b80064, { 0x008100a0, 0x00610078, 0x00510064 } }, /* RFSHTMG */
	{ 0x08b800d0, { 0x00010205, 0x000100c4, 0x000100a3 } }, /* INIT0 */
	{ 0x08b800d4, { 0x00690000, 0x004f0000, 0x00420000 } }, /* INIT1 */
	{ 0x08b800dc, { 0x01240040, 0x0d70004c, 0x0b50004c } }, /* INIT3 */
	{ 0x08b800e0, { 0x00280000, 0x00180000, 0x00100000 } }, /* INIT4 */
	{ 0x08b800e4, { 0x000c0000, 0x00090000, 0x00090000 } }, /* INIT5 */
	{ 0x08b80100, { 0x10132412, 0x11101b0e, 0x0f0c160c } }, /* DRAMTMG0 */
	{ 0x08b80104, { 0x000d0519, 0x000a0812, 0x00080711 } }, /* DRAMTMG1 */
	{ 0x08b80108, { 0x0305050b, 0x03050509, 0x03050509 } }, /* DRAMTMG2 */
	{ 0x08b8010c, { 0x00502008, 0x00502006, 0x00502006 } }, /* DRAMTMG3 */
	{ 0x08b80110, { 0x07020408, 0x01020306, 0x01020306 } }, /* DRAMTMG4 */
	{ 0x08b80114, { 0x06060504, 0x04040302, 0x04040302 } }, /* DRAMTMG5 */
	{ 0x08b80120, { 0x03030907, 0x03030905, 0x03030904 } }, /* DRAMTMG8 */
	{ 0x08b80180, { 0x00ab002b, 0x00800020, 0x00800020 } }, /* ZQCTL0 */
	{ 0x08b80184, { 0x02000100, 0x02000100, 0x02000100 } }, /* ZQCTL1 */
	{ 0x08b80190, { 0x038a8208, 0x03918210, 0x038d820d } }, /* DFITMG0 */
	{ 0x08b80194, { 0x00030404, 0x00030404, 0x00030404 } }, /* DFITMG1 */
	{ 0x08b80198, { 0x07000000, 0x07000101, 0x07000101 } }, /* DFILPCFG0 */
	{ 0x08b801a0, { 0x80400003, 0x80400003, 0x80400003 } }, /* DFIUPD0 */
	{ 0x08b801a4, { 0x00000000, 0x00000000, 0x00000000 } }, /* DFIUPD1 */
	{ 0x08b801a8, { 0x80100010, 0x80100010, 0x80100010 } }, /* DFIUPD2 */
	{ 0x08b801b0, { 0x00000000, 0x00000000, 0x00000000 } }, /* DFIMISC */
	{ 0x08b80204, { 0x00080808, 0x00080808, 0x00080808 } }, /* ADDRMAP1 */
	{ 0x08b80208, { 0x00000000, 0x00000000, 0x00000000 } }, /* ADDRMAP2 */
	{ 0x08b8020c, { 0x00000000, 0x00000000, 0x00000000 } }, /* ADDRMAP3 */
	{ 0x08b80210, { 0x00000f0f, 0x00000f0f, 0x00000f0f } }, /* ADDRMAP4 */
	{ 0x08b80214, { 0x07070707, 0x07070707, 0x07070707 } }, /* ADDRMAP5 */
	{ 0x08b80218, { 0x07070707, 0x0f070707, 0x0f070707 } }, /* ADDRMAP6 */
	{ 0x08b80240, { 0x06000610, 0x0600060c, 0x06000608 } }, /* ODTCFG */
	{ 0x08b80244, { 0x00000001, 0x00000001, 0x00000101 } }, /* ODTMAP */
	{ 0x08b80250, { 0x00001f05, 0x00001a05, 0x00001a05 } }, /* SCHED */
	{ 0x08b80254, { 0x00000080, 0x00000000, 0x00000000 } }, /* SCHED1 */
	{ 0x08b8025c, { 0x0f000001, 0x0f000001, 0x0f000001 } }, /* PERFHPR1 */
	{ 0x08b80264, { 0x0f00007f, 0x0f00007f, 0x0f00007f } }, /* PERFLPR1 */
	{ 0x08b8026c, { 0x0f00007f, 0x0f00007f, 0x0f00007f } }, /* PERFWR1 */
	{ 0x08b80300, { 0x00000000, 0x00000000, 0x00000000 } }, /* DBG0 */
	{ 0x08b80304, { 0x00000000, 0x00000000, 0x00000000 } }, /* DBG1 */
	{ 0x08b8030c, { 0x00000000, 0x00000000, 0x00000000 } }, /* DBGCMD */
	{ 0x08b80320, { 0x00000000, 0x00000000, 0x00000000 } }, /* SWCTL */
	{ 0x08b80400, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCCFG */
	{ 0x08b80404, { 0x00001020, 0x00001020, 0x00001020 } }, /* PCFGR_0 */
	{ 0x08b804b4, { 0x00001020, 0x00001020, 0x00001020 } }, /* PCFGR_1 */
	{ 0x08b80564, { 0x00001020, 0x00001020, 0x00001020 } }, /* PCFGR_2 */
	{ 0x08b80408, { 0x00001020, 0x00001020, 0x00001020 } }, /* PCFGW_0 */
	{ 0x08b804b8, { 0x00001020, 0x00001020, 0x00001020 } }, /* PCFGW_1 */
	{ 0x08b80568, { 0x00001020, 0x00001020, 0x00001020 } }, /* PCFGW_2 */
	{ 0x08b80490, { 0x00000001, 0x00000001, 0x00000001 } }, /* PCTRL_0 */
	{ 0x08b80540, { 0x00000001, 0x00000001, 0x00000001 } }, /* PCTRL_1 */
	{ 0x08b805f0, { 0x00000001, 0x00000001, 0x00000001 } }, /* PCTRL_2 */
	{ 0x08b80494, { 0x02000e00, 0x02000e00, 0x02000e00 } }, /* PCFGQOS0_0 */
	{ 0x08b80544, { 0x02000e00, 0x02000e00, 0x02000e00 } }, /* PCFGQOS0_1 */
	{ 0x08b805f4, { 0x02000e00, 0x02000e00, 0x02000e00 } }, /* PCFGQOS0_2 */
	{ 0x08b80498, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGQOS1_0 */
	{ 0x08b80548, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGQOS1_1 */
	{ 0x08b805f8, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGQOS1_2 */
	{ 0x08b8049c, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGWQOS0_0 */
	{ 0x08b8054c, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGWQOS0_1 */
	{ 0x08b805fc, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGWQOS0_2 */
	{ 0x08b804a0, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGWQOS1_0 */
	{ 0x08b80550, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGWQOS1_1 */
	{ 0x08b80600, { 0x00000000, 0x00000000, 0x00000000 } }, /* PCFGWQOS1_2 */
};

static inline u32 zx279131_ddr_read(u32 addr)
{
	return readl((void *)(uintptr_t)addr);
}

static inline void zx279131_ddr_write(u32 addr, u32 value)
{
	writel(value, (void *)(uintptr_t)addr);
}

static inline void zx279131_ddr_rmw(u32 addr, u32 set, u32 clear)
{
	zx279131_ddr_write(addr, (zx279131_ddr_read(addr) & ~clear) | set);
}

static void zx279131_ddr_delay(unsigned int count)
{
	while (count--)
		asm volatile("" ::: "memory");
}

static void zx279131_ddr_putc(char c)
{
	while (zx279131_ddr_read(ZX279131_UART0 + 0x14) & BIT(5))
		;
	zx279131_ddr_write(ZX279131_UART0 + 0x04, c);
}

static void zx279131_ddr_puts(const char *s)
{
	while (*s)
		zx279131_ddr_putc(*s++);
}

static void zx279131_ddr_puthex(u32 value)
{
	static const char digits[] = "0123456789abcdef";
	int i;

	zx279131_ddr_puts("0x");
	for (i = 28; i >= 0; i -= 4)
		zx279131_ddr_putc(digits[(value >> i) & 0xf]);
}

static void zx279131_ddr_putdec(u32 value)
{
	char digits[10];
	int i = 0;

	if (!value) {
		zx279131_ddr_putc('0');
		return;
	}
	while (value) {
		digits[i++] = '0' + value % 10;
		value /= 10;
	}
	while (i--)
		zx279131_ddr_putc(digits[i]);
}

static void zx279131_ddr_fail(const char *step, const char *reason, u32 reg, u32 value, u32 polls)
{
	zx279131_ddr_puts("ddr init failed: ");
	zx279131_ddr_puts(step);
	zx279131_ddr_puts(": ");
	zx279131_ddr_puts(reason);
	zx279131_ddr_puts(" reg=0x");
	zx279131_ddr_puthex(reg);
	zx279131_ddr_puts(" value=0x");
	zx279131_ddr_puthex(value);
	zx279131_ddr_puts(" polls=");
	zx279131_ddr_putdec(polls);
	zx279131_ddr_puts("\r\n");
}

static u8 zx279131_ddr_board_id(void)
{
	u32 gpio54, gpio94, id;

	zx279131_ddr_rmw(ZX279131_PINMUX + 0x08, 0x47f, 0);
	gpio54 = zx279131_ddr_read(ZX279131_GPIO + 0x54);
	gpio94 = zx279131_ddr_read(ZX279131_GPIO + 0x94);
	id = ((gpio94 >> 3) & 1) | ((gpio94 >> 7) & 1) << 1 |
	     ((gpio94 >> 1) & 1) << 2 | ((gpio94 >> 2) & 1) << 3 |
	     ((gpio94 >> 0) & 1) << 4 | ((gpio54 >> 15) & 1) << 5 |
	     ((gpio54 >> 14) & 1) << 6 | ((gpio54 >> 13) & 1) << 7;
	return id;
}

static unsigned int zx279131_ddr_profile(void)
{
	u32 magic;
	u8 id = zx279131_ddr_board_id();

	magic = zx279131_ddr_read(ZX279131_DDR_FREQ_OVERRIDE);
	if (magic == 0x32313333)
		return 0;
	if (magic == 0x31363030)
		return 1;
	if (magic == 0x31333333)
		return 2;
	return id == 0x82 || id == 0x1a || id == 0xbb ? 2 : 1;
}

static int zx279131_ddr_pll_init(unsigned int profile)
{
	const struct zx279131_ddr_pll *pll = &zx279131_ddr_plls[profile];
	u32 value = 0;
	unsigned int i;

	zx279131_ddr_rmw(ZX279131_DDR_PLL0, BIT(31), 0);
	zx279131_ddr_rmw(ZX279131_DDR_PLL0, BIT(27), 0);
	zx279131_ddr_rmw(ZX279131_DDR_PLL0, pll->refdiv << 18, GENMASK(23, 18));
	zx279131_ddr_rmw(ZX279131_DDR_PLL0, pll->fbdiv << 6, GENMASK(17, 6));
	if (pll->postdiv1)
		zx279131_ddr_rmw(ZX279131_DDR_PLL0, pll->postdiv1 << 3, GENMASK(5, 3));
	if (pll->postdiv2)
		zx279131_ddr_rmw(ZX279131_DDR_PLL0, pll->postdiv2, GENMASK(2, 0));
	zx279131_ddr_rmw(ZX279131_DDR_PLL1, 0, BIT(27));
	zx279131_ddr_rmw(ZX279131_DDR_PLL1, BIT(26), 0);
	zx279131_ddr_rmw(ZX279131_DDR_PLL1, 0, BIT(25));
	zx279131_ddr_rmw(ZX279131_DDR_PLL1, 0, BIT(24));
	zx279131_ddr_rmw(ZX279131_DDR_PLL1, 0, GENMASK(23, 0));
	zx279131_ddr_rmw(ZX279131_DDR_PLL0, 0, BIT(31));
	for (i = 0; i < ZX279131_DDR_POLL_LIMIT; i++) {
		value = zx279131_ddr_read(ZX279131_DDR_PLL1);
		if (value & BIT(28))
			return 0;
	}
	zx279131_ddr_fail("PLL lock", "timeout", ZX279131_DDR_PLL1, value, i);
	return -ETIMEDOUT;
}

static void zx279131_ddr_reset(void)
{
	zx279131_ddr_rmw(ZX279131_DDR_RESET, 0, BIT(6));
	zx279131_ddr_delay(500);
	zx279131_ddr_rmw(ZX279131_DDR_RESET, BIT(6), GENMASK(5, 0));
	zx279131_ddr_rmw(ZX279131_DDR_RESET, BIT(6), GENMASK(5, 0));
	zx279131_ddr_delay(500);
	zx279131_ddr_rmw(ZX279131_DDR_RESET, GENMASK(1, 0), 0);
}

static int zx279131_ddr_wait_pgsr(u32 mask, const char *step)
{
	u32 value;
	unsigned int i;

	for (i = 0; i < ZX279131_DDR_POLL_LIMIT; i++) {
		value = zx279131_ddr_read(ZX279131_DDR_PGSR0);
		if (value & ZX279131_DDR_PGSR0_ERRORS) {
			zx279131_ddr_fail(step, "error", ZX279131_DDR_PGSR0, value, i + 1);
			return -EIO;
		}
		if ((value & mask) == mask)
			return 0;
	}
	zx279131_ddr_fail(step, "timeout", ZX279131_DDR_PGSR0, value, i);
	return -ETIMEDOUT;
}

static int zx279131_ddr_train(void)
{
	u32 value;
	unsigned int i;
	int ret;

	zx279131_ddr_write(ZX279131_DDR_SWCTL, 0);
	zx279131_ddr_write(ZX279131_DDR_PIR, 0x00040033);
	ret = zx279131_ddr_wait_pgsr(ZX279131_DDR_PGSR0_DONE0, "PHY init");
	if (ret)
		return ret;
	zx279131_ddr_write(ZX279131_DDR_PIR, 0x00040001);
	zx279131_ddr_delay(1000);
	ret = zx279131_ddr_wait_pgsr(ZX279131_DDR_PGSR0_IDONE, "DRAM init");
	if (ret)
		return ret;
	zx279131_ddr_write(ZX279131_DDR_DFIMISC, 1);
	for (i = 0; i < ZX279131_DDR_POLL_LIMIT; i++) {
		value = zx279131_ddr_read(ZX279131_DDR_STAT);
		if ((value & GENMASK(2, 0)) == 1)
			break;
	}
	if (i == ZX279131_DDR_POLL_LIMIT) {
		zx279131_ddr_fail("DFI normal", "timeout", ZX279131_DDR_STAT, value, i);
		return -ETIMEDOUT;
	}
	zx279131_ddr_write(ZX279131_DDR_PIR, 0x0004f401);
	ret = zx279131_ddr_wait_pgsr(ZX279131_DDR_PGSR0_IDONE, "training IDONE");
	if (ret)
		return ret;
	ret = zx279131_ddr_wait_pgsr(ZX279131_DDR_PGSR0_QSGDONE, "training QSGDONE");
	if (ret)
		return ret;
	ret = zx279131_ddr_wait_pgsr(ZX279131_DDR_PGSR0_TRAIN_DONE, "training deskew/eye");
	if (ret)
		return ret;
	zx279131_ddr_delay(1000);
	value = zx279131_ddr_read(ZX279131_DDR_PGSR0);
	if (value & ZX279131_DDR_PGSR0_ERRORS) {
		zx279131_ddr_fail("training status", "error", ZX279131_DDR_PGSR0, value, 1);
		return -EIO;
	}
	zx279131_ddr_delay(1000);
	zx279131_ddr_write(ZX279131_DDR_PWRCTL, 0);
	return 0;
}

int zx279131_ddr_init(void)
{
	unsigned int profile, i;
	int ret;

	zx279131_ddr_puts("ddr init\r\n");
	profile = zx279131_ddr_profile();
	ret = zx279131_ddr_pll_init(profile);
	if (ret)
		return ret;
	zx279131_ddr_reset();
	for (i = 0; i < ARRAY_SIZE(zx279131_ddr_writes); i++) {
		const struct zx279131_ddr_write *write = &zx279131_ddr_writes[i];

		if (write->addr == ZX279131_DDR_CTRL)
			zx279131_ddr_delay(1000);
		zx279131_ddr_write(write->addr, write->value[profile]);
	}
	zx279131_ddr_delay(2000);
	zx279131_ddr_rmw(ZX279131_DDR_RESET, GENMASK(5, 2), 0);
	ret = zx279131_ddr_train();
	if (ret)
		return ret;
	zx279131_ddr_puts("ok\r\n");
	return 0;
}
