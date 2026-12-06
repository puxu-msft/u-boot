// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson8b（S805 / OneCloud WS1608）开源 32 KiB 主线 SPL。
 *
 * 寄存器序列与时序参数逐字核对自本机原厂归档 onecloud-ws1608-stock.zst#boot0：
 * - VDDEE 供电：PWM_D（GPIODV_28，PERIPHS_PIN_MUX_3[26]）= 1130 mV（原厂 boot0 0xd9003074）
 * - 系统时钟：SYS_PLL 792 MHz、MPLL 2.55 GHz、CLK81 159.375 MHz、VID_PLL、UART_AO 115200
 * - 内存初始化：DDR3 636 MHz 2T，1 GiB 32-bit，t_pub_zq0pr = 0x19（本机原厂实值），PL310 0x0..0x3fffffff
 * - SMP 跳板：物理 0x00000000 写入 24 B 次级核跳转桩至 Mask ROM 0xd904011c
 * - TPL 加载：经 SDIO Port C（显式切 boot0 分区 0x09、4-bit 读取、读毕切回 user 0x08）加载未压缩主线 u-boot.bin
 *             至 0x10000000，逐字节 IEEE CRC32 校验通过后跳转执行。
 */

#include <stdint.h>

#define BIT(n)				(1u << (n))

#define CBUS_REG(off)			(0xc1100000u + ((off) << 2))

#define P_AO_RTI_STATUS_REG0		0xc8100000u
#define P_AO_RTI_PIN_MUX_REG		0xc8100014u
#define P_UART_AO_WFIFO			0xc81004c0u
#define P_UART_AO_CONTROL		0xc81004c8u
#define P_UART_AO_STATUS		0xc81004ccu
#define P_UART_AO_REG5			0xc81004d4u

#define P_WATCHDOG_TC			0xc1109900u
#define P_WATCHDOG_RESET		0xc1109904u
#define P_ISA_TIMER_MUX			0xc1109940u
#define P_ISA_TIMERE			0xc1109954u

#define P_EFUSE_CNTL1			0xda000004u
#define P_JTAG_CTRL			0xda004004u

/* PIN_MUX 与 PWM_D（VDDEE = 1130 mV） */
#define P_PERIPHS_PIN_MUX_2		CBUS_REG(0x202e)
#define P_PERIPHS_PIN_MUX_3		CBUS_REG(0x202f)
#define P_PERIPHS_PIN_MUX_4		CBUS_REG(0x2030)
#define P_PERIPHS_PIN_MUX_6		CBUS_REG(0x2032)
#define P_PERIPHS_PIN_MUX_7		CBUS_REG(0x2033)
#define P_PERIPHS_PIN_MUX_8		CBUS_REG(0x2034)
#define P_PWM_PWM_D			CBUS_REG(0x2195)
#define P_PWM_MISC_REG_CD		CBUS_REG(0x2196)
#define P_AM_ANALOG_TOP_REG1		CBUS_REG(0x206f)

/* HHI PLL 与时钟寄存器 */
#define P_HHI_MPEG_CLK_CNTL		CBUS_REG(0x105d)
#define P_HHI_A9_CLK_CNTL		CBUS_REG(0x1067)
#define P_HHI_MPLL_CNTL			CBUS_REG(0x10a0)
#define P_HHI_MPLL_CNTL2		CBUS_REG(0x10a1)
#define P_HHI_MPLL_CNTL3		CBUS_REG(0x10a2)
#define P_HHI_MPLL_CNTL4		CBUS_REG(0x10a3)
#define P_HHI_MPLL_CNTL5		CBUS_REG(0x10a4)
#define P_HHI_MPLL_CNTL6		CBUS_REG(0x10a5)
#define P_HHI_MPLL_CNTL7		CBUS_REG(0x10a6)
#define P_HHI_MPLL_CNTL8		CBUS_REG(0x10a7)
#define P_HHI_MPLL_CNTL9		CBUS_REG(0x10a8)
#define P_HHI_SYS_PLL_CNTL		CBUS_REG(0x10c0)
#define P_HHI_SYS_PLL_CNTL2		CBUS_REG(0x10c1)
#define P_HHI_SYS_PLL_CNTL3		CBUS_REG(0x10c2)
#define P_HHI_SYS_PLL_CNTL4		CBUS_REG(0x10c3)
#define P_HHI_SYS_PLL_CNTL5		CBUS_REG(0x10c4)
#define P_HHI_DPLL_TOP_0		CBUS_REG(0x10c6)
#define P_HHI_VID_PLL_CNTL		CBUS_REG(0x10c8)
#define P_HHI_VID_PLL_CNTL2		CBUS_REG(0x10c9)
#define P_HHI_VID_PLL_CNTL3		CBUS_REG(0x10ca)
#define P_HHI_VID_PLL_CNTL4		CBUS_REG(0x10cb)
#define P_HHI_VID_PLL_CNTL5		CBUS_REG(0x10cc)

/* DDR PLL、PCTL、PUB、DMC 与安全范围寄存器 */
#define P_DDR_PLL_CNTL			0xc8000400u
#define P_DDR_PLL_CNTL1			0xc8000404u
#define P_DDR_PLL_CNTL2			0xc8000408u
#define P_DDR_PLL_CNTL3			0xc800040cu
#define P_DDR_PLL_CNTL4			0xc8000410u
#define P_DDR_CLK_CNTL			0xc8000418u
#define P_DDR0_CLK_CTRL			0xc8000800u
#define P_DDR0_SOFT_RESET		0xc8000804u
#define P_DDR0_APD_CTRL			0xc8000808u

#define P_DDR0_PCTL_SCFG		0xc8000000u
#define P_DDR0_PCTL_SCTL		0xc8000004u
#define P_DDR0_PCTL_STAT		0xc8000008u
#define P_DDR0_PCTL_POWCTL		0xc8000044u
#define P_DDR0_PCTL_POWSTAT		0xc8000048u
#define P_DDR0_PCTL_CMDTSTAT		0xc800004cu
#define P_DDR0_PCTL_CMDTSTATEN		0xc8000050u
#define P_DDR0_PCTL_MCFG1		0xc800007cu
#define P_DDR0_PCTL_MCFG		0xc8000080u
#define P_DDR0_PCTL_PPCFG		0xc8000084u
#define P_DDR0_PCTL_TOGCNT1U		0xc80000c0u
#define P_DDR0_PCTL_TINIT		0xc80000c4u
#define P_DDR0_PCTL_TRSTH		0xc80000c8u
#define P_DDR0_PCTL_TOGCNT100N		0xc80000ccu
#define P_DDR0_PCTL_TREFI		0xc80000d0u
#define P_DDR0_PCTL_TMRD		0xc80000d4u
#define P_DDR0_PCTL_TRFC		0xc80000d8u
#define P_DDR0_PCTL_TRP			0xc80000dcu
#define P_DDR0_PCTL_TRTW		0xc80000e0u
#define P_DDR0_PCTL_TAL			0xc80000e4u
#define P_DDR0_PCTL_TCL			0xc80000e8u
#define P_DDR0_PCTL_TCWL		0xc80000ecu
#define P_DDR0_PCTL_TRAS		0xc80000f0u
#define P_DDR0_PCTL_TRC			0xc80000f4u
#define P_DDR0_PCTL_TRCD		0xc80000f8u
#define P_DDR0_PCTL_TRRD		0xc80000fcu
#define P_DDR0_PCTL_TRTP		0xc8000100u
#define P_DDR0_PCTL_TWR			0xc8000104u
#define P_DDR0_PCTL_TWTR		0xc8000108u
#define P_DDR0_PCTL_TEXSR		0xc800010cu
#define P_DDR0_PCTL_TXP			0xc8000110u
#define P_DDR0_PCTL_TXPDLL		0xc8000114u
#define P_DDR0_PCTL_TZQCS		0xc8000118u
#define P_DDR0_PCTL_TZQCSI		0xc800011cu
#define P_DDR0_PCTL_TDQS		0xc8000120u
#define P_DDR0_PCTL_TCKSRE		0xc8000124u
#define P_DDR0_PCTL_TCKSRX		0xc8000128u
#define P_DDR0_PCTL_TCKE		0xc800012cu
#define P_DDR0_PCTL_TMOD		0xc8000130u
#define P_DDR0_PCTL_TRSTL		0xc8000134u
#define P_DDR0_PCTL_TZQCL		0xc8000138u
#define P_DDR0_PCTL_TREFI_MEM_DDR3	0xc8000148u
#define P_DDR0_PCTL_DFITCTRLDELAY	0xc8000240u
#define P_DDR0_PCTL_DFIODTCFG		0xc8000244u
#define P_DDR0_PCTL_DFIODTCFG1		0xc8000248u
#define P_DDR0_PCTL_DFITPHYWRDATA	0xc8000250u
#define P_DDR0_PCTL_DFITPHYWRLAT	0xc8000254u
#define P_DDR0_PCTL_DFITRDDATAEN	0xc8000260u
#define P_DDR0_PCTL_DFITPHYRDLAT	0xc8000264u
#define P_DDR0_PCTL_DFITPHYUPDTYPE1	0xc8000274u
#define P_DDR0_PCTL_DFITCTRLUPDMIN	0xc8000280u
#define P_DDR0_PCTL_DFISTSTAT0		0xc80002c0u
#define P_DDR0_PCTL_DFISTCFG0		0xc80002c4u
#define P_DDR0_PCTL_DFISTCFG1		0xc80002c8u
#define P_DDR0_PCTL_DFITDRAMCLKEN	0xc80002d0u
#define P_DDR0_PCTL_DFITDRAMCLKDIS	0xc80002d4u
#define P_DDR0_PCTL_DFILPCFG0		0xc80002f0u

#define PUB_REG(idx)			(0xc8001000u + ((idx) << 2))
#define P_DDR0_PUB_PIR			PUB_REG(0x01)
#define P_DDR0_PUB_PGCR2		PUB_REG(0x04)
#define P_DDR0_PUB_PGCR3		PUB_REG(0x05)
#define P_DDR0_PUB_PGSR0		PUB_REG(0x06)
#define P_DDR0_PUB_ACBDLR0		PUB_REG(0x10)
#define P_DDR0_PUB_ACIOCR0		PUB_REG(0x1a)
#define P_DDR0_PUB_DXCCR		PUB_REG(0x20)
#define P_DDR0_PUB_DSGCR		PUB_REG(0x21)
#define P_DDR0_PUB_DCR			PUB_REG(0x22)
#define P_DDR0_PUB_DTPR0		PUB_REG(0x23)
#define P_DDR0_PUB_DTPR1		PUB_REG(0x24)
#define P_DDR0_PUB_DTPR2		PUB_REG(0x25)
#define P_DDR0_PUB_MR0			PUB_REG(0x27)
#define P_DDR0_PUB_MR1			PUB_REG(0x28)
#define P_DDR0_PUB_MR2			PUB_REG(0x29)
#define P_DDR0_PUB_MR3			PUB_REG(0x2a)
#define P_DDR0_PUB_DTCR			PUB_REG(0x2c)
#define P_DDR0_PUB_DTAR0		PUB_REG(0x2d)
#define P_DDR0_PUB_DTAR1		PUB_REG(0x2e)
#define P_DDR0_PUB_DTAR2		PUB_REG(0x2f)
#define P_DDR0_PUB_DTAR3		PUB_REG(0x30)
#define P_DDR0_PUB_IOVCR0		PUB_REG(0x8e)
#define P_DDR0_PUB_IOVCR1		PUB_REG(0x8f)
#define P_DDR0_PUB_ZQCR			PUB_REG(0x90)
#define P_DDR0_PUB_ZQ0PR		PUB_REG(0x91)
#define P_DDR0_PUB_DX0GCR3		PUB_REG(0xa3)
#define P_DDR0_PUB_DX1GCR3		PUB_REG(0xc3)
#define P_DDR0_PUB_DX2GCR3		PUB_REG(0xe3)
#define P_DDR0_PUB_DX3GCR3		PUB_REG(0x103)

#define P_DMC_REQ_CTRL			0xc8006000u
#define P_DMC_SOFT_RST			0xc8006004u
#define P_DMC_SOFT_RST1			0xc8006008u
#define P_DMC_DDR_CTRL			0xc8006040u
#define P_DMC_REFR_CTRL1		0xc800608cu
#define P_DMC_REFR_CTRL2		0xc8006090u

#define P_DMC_SEC_RANGE0_CTRL		0xda002000u
#define P_DMC_SEC_RANGE1_CTRL		0xda002004u
#define P_DMC_SEC_RANGE2_CTRL		0xda002008u
#define P_DMC_SEC_RANGE3_CTRL		0xda00200cu
#define P_DMC_SEC_AXI_PORT_CTRL		0xda002010u
#define P_DMC_SEC_AM_PORT_CTRL		0xda002014u
#define P_DMC_SEC_CTRL			0xda002018u
#define P_DMC_DEV_RANGE_CTRL		0xda002024u
#define P_DMC_DEV_RANGE_CTRL1		0xda002028u

#define P_PL310_TAG_LATENCY		0xc4200108u
#define P_PL310_DATA_LATENCY		0xc420010cu
#define P_PL310_ADDR_FILT_START		0xc4200c00u
#define P_PL310_ADDR_FILT_END		0xc4200c04u

/* SDIO Port C（eMMC，0xc1108c20） */
#define P_CMD_ARGUMENT			CBUS_REG(0x2308)
#define P_CMD_SEND			CBUS_REG(0x2309)
#define P_SDIO_CONFIG			CBUS_REG(0x230a)
#define P_SDIO_STATUS_IRQ		CBUS_REG(0x230b)
#define P_SDIO_IRQ_CONFIG		CBUS_REG(0x230c)
#define P_SDIO_MULT_CONFIG		CBUS_REG(0x230d)
#define P_SDIO_M_ADDR			CBUS_REG(0x230e)
#define P_SDIO_EXTENSION		CBUS_REG(0x230f)
#define P_SDIO_AHB_CBUS_CTRL		CBUS_REG(0x2318)

#define BIN_PARA_ADDR			0xd9010000u
#define BIN_RUN_INFO_MAGIC_RESULT	0x7856efabu

#define ALM8_MAGIC			0x384d4c41u
#define TPL_MAX_SIZE			(3u * 1024u * 1024u)

struct alm8_tpl_hdr {
	uint32_t magic;
	uint32_t tpl_off;
	uint32_t tpl_size;
	uint32_t tpl_crc32;
	uint32_t tpl_load_addr;
	uint32_t flags;
};

extern const struct alm8_tpl_hdr __alm8_tpl_hdr;

static inline uint32_t rd32(uint32_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void wr32(uint32_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

static inline void clrset32(uint32_t addr, uint32_t clr, uint32_t set)
{
	wr32(addr, (rd32(addr) & ~clr) | set);
}

static void udelay_spl(uint32_t us)
{
	uint32_t start = rd32(P_ISA_TIMERE);

	while ((uint32_t)(rd32(P_ISA_TIMERE) - start) < us)
		;
}

static void spl_uart_init(uint32_t ctrl)
{
	wr32(P_UART_AO_CONTROL, ctrl | BIT(22) | BIT(23) | BIT(24) | BIT(12) | BIT(13));
	wr32(P_UART_AO_REG5, BIT(24) | BIT(23) | ((8000000u / 115200u) - 1u));
	clrset32(P_AO_RTI_PIN_MUX_REG, 0, BIT(11) | BIT(12));
	clrset32(P_UART_AO_CONTROL, BIT(22) | BIT(23) | BIT(24), 0);
}

static void spl_putc(char c)
{
	if (c == '\n') {
		while (rd32(P_UART_AO_STATUS) & BIT(21))
			;
		wr32(P_UART_AO_WFIFO, '\r');
	}
	while (rd32(P_UART_AO_STATUS) & BIT(21))
		;
	wr32(P_UART_AO_WFIFO, (uint32_t)(unsigned char)c);
}

static void spl_puts(const char *s)
{
	while (*s)
		spl_putc(*s++);
}

static void spl_put_hex32(uint32_t v)
{
	static const char hex[] = "0123456789abcdef";
	int i;

	for (i = 28; i >= 0; i -= 4)
		spl_putc(hex[(v >> i) & 0xf]);
}

static void spl_uart_flush(void)
{
	while (!(rd32(P_UART_AO_STATUS) & BIT(22)))
		;
}

static void spl_wdt_arm(uint32_t ticks_128us)
{
	wr32(P_WATCHDOG_RESET, 0);
	wr32(P_WATCHDOG_TC, (0xfu << 24) | BIT(19) | (ticks_128us & 0xffffu));
}

static void spl_wdt_disable(void)
{
	wr32(P_WATCHDOG_TC, 0);
}

/* ---- 1. VDDEE 核心电压设置（核对自 WS1608 V1 原厂 boot0 0xd9003074(1130)） ---- */
static void spl_vddee_init_1130mv(void)
{
	clrset32(P_PERIPHS_PIN_MUX_3, 0, BIT(26));
	clrset32(P_PWM_MISC_REG_CD, (0x7fu << 16) | (0x3u << 6), BIT(23) | BIT(1));
	wr32(P_PWM_PWM_D, (1u << 16) | 27u);
	udelay_spl(100000);
}

/* ---- 2. 系统 PLL（SYS_PLL 792 MHz / MPLL 2.55 GHz / CLK81 159.375 MHz / VID_PLL） ---- */
static int spl_pll_init(void)
{
	int tries;

	clrset32(P_AM_ANALOG_TOP_REG1, 0, 1u);
	clrset32(P_HHI_MPLL_CNTL6, 0, BIT(26));
	clrset32(P_HHI_VID_PLL_CNTL5, 0, BIT(16));
	clrset32(P_DDR_PLL_CNTL4, 0, BIT(12));

	clrset32(P_HHI_A9_CLK_CNTL, BIT(7), 0);
	udelay_spl(10);
	wr32(P_HHI_A9_CLK_CNTL, 0);
	udelay_spl(10);
	clrset32(P_HHI_MPEG_CLK_CNTL, BIT(8), 0);
	udelay_spl(100);
	spl_uart_flush();
	spl_uart_init(52u);

	for (tries = 0; tries < 8; tries++) {
		clrset32(P_HHI_MPLL_CNTL6, BIT(26), 0);
		udelay_spl(10);
		clrset32(P_HHI_MPLL_CNTL6, 0, BIT(26));
		udelay_spl(1000);

		wr32(P_HHI_SYS_PLL_CNTL, BIT(29));
		wr32(P_HHI_SYS_PLL_CNTL2, 0x5ac82000u);
		wr32(P_HHI_SYS_PLL_CNTL3, 0x8e452015u);
		wr32(P_HHI_SYS_PLL_CNTL4, 0x0001d40cu);
		wr32(P_HHI_SYS_PLL_CNTL5, 0x00000870u);
		wr32(P_HHI_SYS_PLL_CNTL, 0x61210242u | BIT(29) | BIT(30));
		udelay_spl(1000);
		clrset32(P_HHI_SYS_PLL_CNTL, BIT(29), 0);
		udelay_spl(500);
		if (rd32(P_HHI_SYS_PLL_CNTL) & BIT(31))
			break;
	}
	if (!(rd32(P_HHI_SYS_PLL_CNTL) & BIT(31)))
		return -1;

	wr32(P_HHI_A9_CLK_CNTL, 0x000000b1u & ~BIT(7));
	udelay_spl(1);
	wr32(P_HHI_A9_CLK_CNTL, 0x000000b1u | BIT(7));

	wr32(P_HHI_MPLL_CNTL, BIT(29));
	wr32(P_HHI_DPLL_TOP_0, 0x00000100u);
	wr32(P_HHI_MPLL_CNTL2, 0x59c80000u);
	wr32(P_HHI_MPLL_CNTL3, 0xca45b822u);
	wr32(P_HHI_MPLL_CNTL4, 0x00014007u);
	wr32(P_HHI_MPLL_CNTL5, 0xb5500e1au);
	wr32(P_HHI_MPLL_CNTL6, 0xf4454545u);
	wr32(P_HHI_MPLL_CNTL7, 0);
	wr32(P_HHI_MPLL_CNTL8, 0);
	wr32(P_HHI_MPLL_CNTL9, 0);
	wr32(P_HHI_MPLL_CNTL, 0x600009a9u | BIT(29) | BIT(30));
	udelay_spl(1000);
	clrset32(P_HHI_MPLL_CNTL, BIT(29), 0);
	for (tries = 0; tries < 8; tries++) {
		udelay_spl(500);
		if (rd32(P_HHI_MPLL_CNTL) & BIT(31))
			break;
		clrset32(P_HHI_MPLL_CNTL, 0, BIT(29));
		udelay_spl(1000);
		clrset32(P_HHI_MPLL_CNTL, BIT(29), 0);
		udelay_spl(1000);
	}
	if (!(rd32(P_HHI_MPLL_CNTL) & BIT(31)))
		return -2;

	wr32(P_HHI_MPEG_CLK_CNTL, 0x0000d183u);
	spl_uart_flush();
	spl_uart_init(0x01c03158u);

	for (tries = 0; tries < 8; tries++) {
		clrset32(P_HHI_VID_PLL_CNTL5, BIT(16), 0);
		udelay_spl(10);
		clrset32(P_HHI_VID_PLL_CNTL5, 0, BIT(16));
		udelay_spl(1000);

		wr32(P_HHI_VID_PLL_CNTL, BIT(29));
		wr32(P_HHI_VID_PLL_CNTL2, 0x59c8c000u);
		wr32(P_HHI_VID_PLL_CNTL3, 0xca49b022u);
		wr32(P_HHI_VID_PLL_CNTL4, 0x0023b100u);
		wr32(P_HHI_VID_PLL_CNTL5, 0x00012385u);
		wr32(P_HHI_VID_PLL_CNTL, 0x6001043du | BIT(29) | BIT(30));
		udelay_spl(1000);
		clrset32(P_HHI_VID_PLL_CNTL, BIT(29), 0);
		udelay_spl(500);
		if (rd32(P_HHI_VID_PLL_CNTL) & BIT(31))
			break;
	}
	if (!(rd32(P_HHI_VID_PLL_CNTL) & BIT(31)))
		spl_puts("SPL: warn VID_PLL unlock\n");
	udelay_spl(100);
	return 0;
}

/* ---- 3. DDR3 636 MHz 2T 1 GiB 初始化（全量参数逐字对齐 WS1608 V1 原厂 boot0） ---- */
static int spl_ddr_pll_init(void)
{
	int tries;

	for (tries = 0; tries < 8; tries++) {
		clrset32(P_DDR_PLL_CNTL4, BIT(12), 0);
		clrset32(P_DDR_PLL_CNTL4, 0, BIT(12));

		wr32(P_DDR_PLL_CNTL, BIT(29));
		wr32(P_DDR_PLL_CNTL1, 0x59c88000u);
		wr32(P_DDR_PLL_CNTL2, 0xca463823u);
		wr32(P_DDR_PLL_CNTL3, 0x0286a027u);
		wr32(P_DDR_PLL_CNTL4, 0x00003800u);
		wr32(P_DDR_PLL_CNTL, 0x00020235u | BIT(29));
		clrset32(P_DDR_PLL_CNTL, BIT(29), 0);
		udelay_spl(500);
		if (rd32(P_DDR_PLL_CNTL) & BIT(31))
			break;
	}
	if (!(rd32(P_DDR_PLL_CNTL) & BIT(31)))
		return -1;

	wr32(P_DDR0_SOFT_RESET, 0);
	wr32(P_DDR_CLK_CNTL, 0x80004040u);
	wr32(P_DDR_CLK_CNTL, 0x90004040u);
	wr32(P_DDR_CLK_CNTL, 0xb0004040u);
	wr32(P_DDR_CLK_CNTL, 0x90004040u);
	wr32(P_DMC_SOFT_RST, 0xffffffffu);
	wr32(P_DMC_SOFT_RST1, 0xffffffffu);
	return 0;
}

static int wait_cond(uint32_t reg, uint32_t mask, uint32_t expect, uint32_t max_us)
{
	uint32_t start = rd32(P_ISA_TIMERE);

	while ((rd32(reg) & mask) != expect) {
		if ((uint32_t)(rd32(P_ISA_TIMERE) - start) > max_us)
			return -1;
	}
	return 0;
}

static int wait_pgsr0(uint32_t ok1, uint32_t ok2, uint32_t err_mask, uint32_t max_us)
{
	uint32_t start = rd32(P_ISA_TIMERE);

	for (;;) {
		uint32_t v = rd32(P_DDR0_PUB_PGSR0);

		if (v == ok1 || v == ok2)
			return 0;
		if (v & err_mask)
			return -2;
		if ((uint32_t)(rd32(P_ISA_TIMERE) - start) > max_us)
			return -1;
		udelay_spl(5);
	}
}

static int spl_ddr_init_pctl(void)
{
	int mmc_try, pub_try;

	for (mmc_try = 0; mmc_try < 8; mmc_try++) {
		wr32(P_DMC_SOFT_RST, 0);
		wr32(P_DMC_SOFT_RST1, 0);
		udelay_spl(10);
		wr32(P_DMC_SOFT_RST, 0xffffffffu);
		wr32(P_DMC_SOFT_RST1, 0xffffffffu);

		for (pub_try = 0; pub_try < 10; pub_try++) {
			uint32_t pgsr;

			wr32(P_DDR0_SOFT_RESET, 0);
			udelay_spl(10);
			wr32(P_DDR0_SOFT_RESET, 0xfu);

			wr32(P_DDR0_APD_CTRL, 0x00000620u);
			wr32(P_DDR0_CLK_CTRL, 0x0000012bu);
			wr32(P_DDR0_PUB_IOVCR0, 0x49494949u);
			wr32(P_DDR0_PUB_IOVCR1, 0x49494949u);

			wr32(P_DDR0_PCTL_TOGCNT1U, 318u);
			wr32(P_DDR0_PCTL_TOGCNT100N, 31u);
			wr32(P_DDR0_PCTL_TINIT, 512u);
			wr32(P_DDR0_PCTL_TRSTH, 500u);
			wr32(P_DDR0_PCTL_TRSTL, 100u);
			wr32(P_DDR0_PCTL_MCFG, 0x000a2f29u);
			wr32(P_DDR0_PCTL_MCFG1, 0x80000000u);

			wr32(P_DDR0_PUB_DCR, 0x0000008bu);
			wr32(P_DDR0_PUB_MR0, 0x1c50u);
			wr32(P_DDR0_PUB_MR1, 0x0084u);
			wr32(P_DDR0_PUB_MR2, 0x0218u);
			wr32(P_DDR0_PUB_MR3, 0x0000u);

			wr32(P_DDR0_PUB_DTPR0, 0x85589966u);
			wr32(P_DDR0_PUB_DTPR1, 0x1a8573c4u);
			wr32(P_DDR0_PUB_DTPR2, 0x50021600u);

			clrset32(P_DDR0_PUB_PGCR2, 0x0003ffffu, 0x00000c00u);
			wr32(P_DDR0_PUB_DTCR,
			     (rd32(P_DDR0_PUB_DTCR) & 0x00ffffbfu) |
			     BIT(28) | BIT(24) | BIT(23) | BIT(6));

			wr32(P_DDR0_PUB_DX0GCR3, 0x8u);
			wr32(P_DDR0_PUB_DX1GCR3, 0x8u);
			wr32(P_DDR0_PUB_DX2GCR3, 0x8u);
			wr32(P_DDR0_PUB_DX3GCR3, 0x8u);
			clrset32(P_DDR0_PUB_DSGCR, 0, BIT(6));

			/* ZQ0PR = 0x19（WS1608 V1 原厂 boot0 实测值） */
			wr32(P_DDR0_PUB_ZQCR, rd32(P_DDR0_PUB_ZQCR) & 0xff01fffcu);
			clrset32(P_DDR0_PUB_ZQ0PR, 0xffu, 0x19u);
			clrset32(P_DDR0_PUB_ZQCR, BIT(0), BIT(1));
			wr32(P_DDR0_PUB_DXCCR, 0x00181ee4u);
			clrset32(P_DDR0_PUB_ACBDLR0, 0, 0x14u);
			clrset32(P_DDR0_PUB_ACIOCR0, BIT(29), 0);
			clrset32(P_DDR0_PUB_DSGCR, BIT(4), 0);

			if (wait_cond(P_DDR0_PCTL_DFISTSTAT0, 1u, 1u, 100000))
				continue;
			wr32(P_DDR0_PCTL_POWCTL, 1u);
			if (wait_cond(P_DDR0_PCTL_POWSTAT, 1u, 1u, 100000))
				continue;

			wr32(P_DDR0_PCTL_TREFI, 78u);
			wr32(P_DDR0_PCTL_TREFI_MEM_DDR3, 4u);
			wr32(P_DDR0_PCTL_TREFI, 78u | BIT(31));
			wr32(P_DDR0_PCTL_TMRD, 4u);
			wr32(P_DDR0_PCTL_TRFC, 174u);
			wr32(P_DDR0_PCTL_TRP, 9u);
			wr32(P_DDR0_PCTL_TAL, 0u);
			wr32(P_DDR0_PCTL_TCWL, 8u);
			wr32(P_DDR0_PCTL_TCL, 9u);
			wr32(P_DDR0_PCTL_TRAS, 24u);
			wr32(P_DDR0_PCTL_TRC, 33u);
			wr32(P_DDR0_PCTL_TRCD, 9u);
			wr32(P_DDR0_PCTL_TRRD, 5u);
			wr32(P_DDR0_PCTL_TRTP, 6u);
			wr32(P_DDR0_PCTL_TWR, 12u);
			wr32(P_DDR0_PCTL_TWTR, 6u);
			wr32(P_DDR0_PCTL_TEXSR, 512u);
			wr32(P_DDR0_PCTL_TXP, 5u);
			wr32(P_DDR0_PCTL_TDQS, 4u);
			wr32(P_DDR0_PCTL_TRTW, 4u);
			wr32(P_DDR0_PCTL_TCKSRE, 8u);
			wr32(P_DDR0_PCTL_TCKSRX, 8u);
			wr32(P_DDR0_PCTL_TMOD, 12u);
			wr32(P_DDR0_PCTL_TCKE, 4u);
			wr32(P_DDR0_PCTL_TZQCS, 64u);
			wr32(P_DDR0_PCTL_TZQCL, 136u);
			wr32(P_DDR0_PCTL_TXPDLL, 20u);
			wr32(P_DDR0_PCTL_TZQCSI, 1000u);
			wr32(P_DDR0_PCTL_SCFG, 0x0f01u);

			wr32(P_DDR0_PCTL_SCTL, 1u);
			if (wait_cond(P_DDR0_PCTL_STAT, 1u, 1u, 100000))
				continue;

			wr32(P_DDR0_PCTL_PPCFG, 0xf0u << 1);

			wr32(P_DDR0_PCTL_DFISTCFG0, 4u);
			wr32(P_DDR0_PCTL_DFISTCFG1, 1u);
			wr32(P_DDR0_PCTL_DFITCTRLDELAY, 2u);
			wr32(P_DDR0_PCTL_DFITPHYWRDATA, 1u);
			wr32(P_DDR0_PCTL_DFITPHYWRLAT, 2u);
			wr32(P_DDR0_PCTL_DFITRDDATAEN, 3u);
			wr32(P_DDR0_PCTL_DFITPHYRDLAT, 13u);
			wr32(P_DDR0_PCTL_DFITDRAMCLKDIS, 1u);
			wr32(P_DDR0_PCTL_DFITDRAMCLKEN, 1u);
			wr32(P_DDR0_PCTL_DFITCTRLUPDMIN, 0x4000u);
			wr32(P_DDR0_PCTL_DFILPCFG0, 0x31073131u);
			wr32(P_DDR0_PCTL_DFITPHYUPDTYPE1, 0x200u);
			wr32(P_DDR0_PCTL_DFIODTCFG, 8u);
			wr32(P_DDR0_PCTL_DFIODTCFG1, 0x00060000u);

			wr32(P_DDR0_PUB_DTAR0, 0x01800000u);
			wr32(P_DDR0_PUB_DTAR1, 0x01800008u);
			wr32(P_DDR0_PUB_DTAR2, 0x01800010u);
			wr32(P_DDR0_PUB_DTAR3, 0x01800018u);

			wr32(P_DDR0_PCTL_CMDTSTATEN, 1u);
			if (wait_cond(P_DDR0_PCTL_CMDTSTAT, 1u, 1u, 100000))
				continue;

			wr32(P_DDR0_PUB_PIR, 0x72u);
			udelay_spl(1);
			wr32(P_DDR0_PUB_PIR, 0x73u);
			if (wait_pgsr0(0x8000000fu, 0xc000000fu, BIT(20), 200000))
				continue;

			wr32(P_DDR0_PUB_PIR, 0x180u);
			wr32(P_DDR0_PUB_PIR, 0x181u);
			if (wait_pgsr0(0x8000001fu, 0xc000001fu, 0u, 200000))
				continue;

			wr32(P_DDR0_PUB_PIR, 0x200u);
			wr32(P_DDR0_PUB_PIR, 0x201u);
			if (wait_pgsr0(0x8000003fu, 0xc000003fu, BIT(21), 200000))
				continue;

			wr32(P_DDR0_PUB_PIR, 0x400u);
			wr32(P_DDR0_PUB_PIR, 0x401u);
			if (wait_pgsr0(0x8000007fu, 0xc000007fu, BIT(22), 200000))
				continue;

			wr32(P_DDR0_PUB_PIR, 0x800u);
			wr32(P_DDR0_PUB_PIR, 0x801u);
			if (wait_pgsr0(0x800000ffu, 0xc00000ffu, BIT(23), 200000))
				continue;

			wr32(P_DDR0_PUB_PIR, 0xf000u);
			wr32(P_DDR0_PUB_PIR, 0xf001u);
			if (wait_pgsr0(0x80000fffu, 0xc0000fffu, 0x0f000000u, 200000))
				continue;

			wr32(P_DDR0_PCTL_SCTL, 2u);
			if (wait_cond(P_DDR0_PCTL_STAT, 7u, 3u, 100000))
				continue;

			pgsr = (rd32(P_DDR0_PUB_PGSR0) >> 20) & 0xfffu;
			if (pgsr != 0xc00u && pgsr != 0x800u)
				break;

			clrset32(P_DDR0_PUB_PGCR3, 0, 0x7fu << 9);
			clrset32(P_DDR0_PUB_ZQCR, 0, 0x4u);
			udelay_spl(1);
			clrset32(P_DDR0_CLK_CTRL, 1u, 0);
			udelay_spl(1);
			return 0;
		}
	}
	return -1;
}

static int spl_ddr_init(void)
{
	static const uint32_t probe_addrs[] = {
		0x00400000u, 0x10000000u, 0x20000000u, 0x3f000000u
	};
	int i;

	if (spl_ddr_pll_init())
		return -1;
	if (spl_ddr_init_pctl())
		return -2;

	wr32(P_DMC_SOFT_RST, 0xffffffffu);
	wr32(P_DMC_SOFT_RST1, 0xffffffffu);
	wr32(P_DMC_REFR_CTRL2, 0x20109a27u);
	wr32(P_DMC_REFR_CTRL1, 0x0080389du);
	wr32(P_DMC_DDR_CTRL, 0x00010e0eu);

	wr32(P_DMC_SEC_RANGE0_CTRL, 0xffff0000u);
	wr32(P_DMC_SEC_RANGE1_CTRL, 0xffffffffu);
	wr32(P_DMC_SEC_RANGE2_CTRL, 0xffffffffu);
	wr32(P_DMC_SEC_RANGE3_CTRL, 0xffffffffu);
	wr32(P_DMC_SEC_AXI_PORT_CTRL, 0xffffffffu);
	wr32(P_DMC_SEC_AM_PORT_CTRL, 0xffffffffu);
	wr32(P_DMC_DEV_RANGE_CTRL, 0xffffffffu);
	wr32(P_DMC_DEV_RANGE_CTRL1, 0xffffffffu);
	wr32(P_DMC_SEC_CTRL, 0x80000000u);
	wr32(P_DMC_REQ_CTRL, 0x0000ffffu);

	wr32(P_PL310_ADDR_FILT_END, 0xc0000000u);
	wr32(P_PL310_ADDR_FILT_START, 0x00000001u);
	wr32(P_PL310_TAG_LATENCY, 0x00000222u);
	wr32(P_PL310_DATA_LATENCY, 0x00000222u);
	__asm__ volatile ("dsb sy\nisb" ::: "memory");

	for (i = 0; i < 4; i++) {
		uint32_t pat = 0x5aa50000u ^ (probe_addrs[i] >> 12);
		wr32(probe_addrs[i], pat);
		wr32(probe_addrs[i] + 4u, ~pat);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (i = 0; i < 4; i++) {
		uint32_t pat = 0x5aa50000u ^ (probe_addrs[i] >> 12);
		if (rd32(probe_addrs[i]) != pat || rd32(probe_addrs[i] + 4u) != ~pat)
			return -3;
	}
	return 0;
}

/* ---- 4. 物理 0x00000000 写入 24 B SMP 次级核跳转桩（跳入 Mask ROM 0xd904011c） ---- */
static void spl_install_smp_trampoline(void)
{
	static const uint32_t smp_code[6] = {
		0xee100fb0u,	/* mrc p15, 0, r0, c0, c0, 5  (MPIDR) */
		0xe2000003u,	/* and r0, r0, #3 */
		0xe28f2004u,	/* add r2, pc, #4 */
		0xe5922000u,	/* ldr r2, [r2] */
		0xe1a0f002u,	/* mov pc, r2 */
		0xd904011cu,	/* Mask ROM 次级核自旋入口（轮询 0xd901ff80） */
	};
	int i;

	for (i = 0; i < 6; i++) {
		uint32_t addr = (uint32_t)(i * 4);
		uint32_t val = smp_code[i];
		/* 物理地址 0x00000000 为 Meson8b 次级核复位入口，用内联汇编避免编译器按空指针优化 */
		__asm__ volatile ("str %0, [%1]" :: "r"(val), "r"(addr) : "memory");
	}
	__asm__ volatile ("dsb sy\nisb" ::: "memory");
}

/* ---- 5. SDIO Port C（eMMC boot0 4-bit 只读加载，对齐已验证的 meson_mx_sdio.c） ---- */
static void spl_sdio_soft_reset(void)
{
	wr32(P_SDIO_IRQ_CONFIG, BIT(15));
	udelay_spl(2);
	wr32(P_SDIO_STATUS_IRQ, BIT(8) | BIT(9));
}

static int spl_sdio_cmd(uint32_t send, uint32_t arg, uint32_t ext, uint32_t timeout_us, uint32_t *irqs_out)
{
	uint32_t start = rd32(P_ISA_TIMERE);

	wr32(P_SDIO_MULT_CONFIG, 2u | BIT(31));
	wr32(P_SDIO_STATUS_IRQ, BIT(9) | (0x1fffu << 19));
	wr32(P_CMD_ARGUMENT, arg);
	wr32(P_SDIO_EXTENSION, ext);
	wr32(P_CMD_SEND, send);

	while ((uint32_t)(rd32(P_ISA_TIMERE) - start) < timeout_us) {
		uint32_t r = rd32(P_SDIO_STATUS_IRQ);
		if ((r & BIT(9)) && !(r & BIT(4))) {
			wr32(P_SDIO_STATUS_IRQ, BIT(9));
			if (irqs_out)
				*irqs_out = r;
			/* 核对命令响应 CRC7（BIT5） */
			if (!(r & BIT(5)))
				return -2;
			return 0;
		}
	}
	spl_sdio_soft_reset();
	return -1;
}

static int spl_sdio_wait_card_ready(void)
{
	uint32_t start = rd32(P_ISA_TIMERE);

	/* 统一 500 ms 总截止（实机 eMMC CMD6 < 2 ms），确保失败路径在 7.68 s 看门狗前完成回退与恢复 */
	while ((uint32_t)(rd32(P_ISA_TIMERE) - start) < 500000u) {
		uint32_t resp;
		if (!spl_sdio_cmd((45u << 8) | (0x40u + 13u), 1u << 16, 0u, 50000, 0)) {
			wr32(P_SDIO_MULT_CONFIG, 2u | BIT(8));
			resp = rd32(P_CMD_ARGUMENT);
			/* 拒绝 SWITCH_ERROR（BIT7）或其它卡错误位，且要求 READY_FOR_DATA + TRAN(4) */
			if (resp & (BIT(7) | 0xfdf90000u))
				return -2;
			if ((resp & BIT(8)) && (((resp >> 9) & 0xfu) == 4u))
				return 0;
		}
		udelay_spl(1000);
	}
	return -1;
}

static int spl_sdio_switch_extcsd(uint32_t arg)
{
	if (spl_sdio_cmd(BIT(19) | (45u << 8) | (0x40u + 6u), arg, 0u, 300000, 0))
		return -1;
	udelay_spl(500);
	return spl_sdio_wait_card_ready();
}

static int spl_sdio_read_boot0(uint32_t dst_addr, uint32_t byte_off, uint32_t byte_len)
{
	uint32_t read_done = 0;
	uint32_t lba = byte_off >> 9;
	uint32_t total = (byte_len + 511u) & ~511u;
	uint32_t bus_width_4 = 0;
	int rc = 0, restore_rc;

	/* 确保 SDIO Port C 独占 BOOT_0..3/8/10 引脚（清掉 NAND / SDHC / SD_B 冲突复用） */
	clrset32(P_PERIPHS_PIN_MUX_2, 0x06c2fc00u, 0);
	clrset32(P_PERIPHS_PIN_MUX_4, 0x7c000000u, 0);
	clrset32(P_PERIPHS_PIN_MUX_7, 0x000c0000u, 0);
	clrset32(P_PERIPHS_PIN_MUX_8, 0x0000003fu, 0);
	clrset32(P_PERIPHS_PIN_MUX_6, 0, 0xfc000000u);

	clrset32(P_SDIO_AHB_CBUS_CTRL, 1u, 0);
	spl_sdio_soft_reset();
	wr32(P_SDIO_CONFIG,
	     (2u << 29) | (2u << 23) | (3u << 21) | (39u << 12) | (4u << 0));
	wr32(P_SDIO_MULT_CONFIG, 2u);
	udelay_spl(200);

	/* 显式切 PARTITION_CONFIG=0x09（保留 boot0 启动使能 + 访问 boot0）；即使响应异常也尝试恢复 user 分区 */
	if (spl_sdio_switch_extcsd(0x03b30900u)) {
		spl_sdio_switch_extcsd(0x03b30800u);
		return -10;
	}

	/* 切 4-bit 总线宽度（EXT_CSD[183]=1）；若失败则显式确认卡端切回 1-bit 后再读 */
	if (!spl_sdio_switch_extcsd(0x03b70100u)) {
		spl_sdio_soft_reset();
		wr32(P_SDIO_CONFIG,
		     (2u << 29) | (2u << 23) | (3u << 21) | BIT(20) |
		     (39u << 12) | (3u << 0));
		wr32(P_SDIO_MULT_CONFIG, 2u);
		bus_width_4 = 1u;
		udelay_spl(200);
	} else if (spl_sdio_switch_extcsd(0x03b70000u)) {
		spl_sdio_switch_extcsd(0x03b30800u);
		return -15;
	}

	while (read_done < total) {
		uint32_t chunk = total - read_done;
		uint32_t blks, ext, irqs = 0;

		if (chunk > 65536u)
			chunk = 65536u;
		blks = chunk >> 9;

		wr32(P_SDIO_M_ADDR, dst_addr + read_done);
		ext = bus_width_4 ? (((1u << 12) + 15u * 4u) << 16)
				  : (((1u << 12) + 15u) << 16);

		/* CMD18 READ_MULTIPLE_BLOCK；超时或 CRC 错均补发 CMD12 结束卡端多块传输 */
		if (spl_sdio_cmd(((blks - 1u) << 24) | BIT(17) |
				 (45u << 8) | (0x40u + 18u),
				 lba + (read_done >> 9), ext, 500000, &irqs)) {
			spl_sdio_cmd(BIT(19) | (45u << 8) | (0x40u + 12u), 0u, 0u, 300000, 0);
			rc = -11;
			break;
		}
		if (!(irqs & BIT(6))) {
			spl_sdio_cmd(BIT(19) | (45u << 8) | (0x40u + 12u), 0u, 0u, 300000, 0);
			rc = -13;
			break;
		}

		/* CMD12 STOP_TRANSMISSION */
		if (spl_sdio_cmd(BIT(19) | (45u << 8) | (0x40u + 12u),
				 0u, 0u, 300000, 0)) {
			rc = -12;
			break;
		}

		read_done += chunk;
	}

	/* 读毕切回 PARTITION_CONFIG=0x08（保持 boot0 启动使能，访问区切回 user）；若失败不放行跳转 */
	restore_rc = spl_sdio_switch_extcsd(0x03b30800u);
	if (!rc && restore_rc)
		rc = -14;
	__asm__ volatile ("dsb sy\nisb" ::: "memory");
	return rc;
}

/* ---- IEEE 802.3 CRC32（紧凑无查表实现） ---- */
static uint32_t spl_crc32(const uint8_t *buf, uint32_t len)
{
	uint32_t crc = 0xffffffffu;
	uint32_t i;

	for (i = 0; i < len; i++) {
		int b;
		crc ^= buf[i];
		for (b = 0; b < 8; b++)
			crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
	}
	return ~crc;
}

static int meson8b_early_hw_init(void)
{
	int rc;

	/* 确保 ISA_TIMERE（0xc1109954）工作在 1 us 步进，不依赖 Mask ROM 残留配置 */
	clrset32(P_ISA_TIMER_MUX, 0x7u << 8, 0x1u << 8);
	clrset32(P_EFUSE_CNTL1, 0, BIT(27));
	wr32(P_JTAG_CTRL, 0x102u);

	spl_uart_init(52u);
	spl_puts("\n[homeiot] Meson8b mainline SPL\n");

	spl_vddee_init_1130mv();
	spl_puts("SPL: VDDEE=1130mV\n");

	rc = spl_pll_init();
	if (rc) {
		spl_puts("SPL: PLL fail\n");
		return rc;
	}
	spl_puts("SPL: CPU=792MHz CLK81=159MHz\n");

	rc = spl_ddr_init();
	if (rc) {
		spl_puts("SPL: DDR3 fail\n");
		return rc;
	}
	spl_puts("SPL: DDR3=636MHz 1GiB ZQ=0x19 OK\n");

	spl_install_smp_trampoline();
	return 0;
}

void meson8b_spl_cold_main(void)
{
	uint32_t off, size, want_crc, got_crc, load_addr;
	void (*uboot_entry)(void);
	int rc;

	spl_wdt_arm(0xea60u);

	if (meson8b_early_hw_init())
		return;

	if (__alm8_tpl_hdr.magic != ALM8_MAGIC ||
	    __alm8_tpl_hdr.tpl_size == 0 ||
	    __alm8_tpl_hdr.tpl_size > TPL_MAX_SIZE ||
	    __alm8_tpl_hdr.tpl_off < 0x8000u ||
	    (__alm8_tpl_hdr.tpl_off & 0x1ffu) != 0) {
		spl_puts("SPL: bad ALM8 hdr\n");
		return;
	}

	off = __alm8_tpl_hdr.tpl_off;
	size = __alm8_tpl_hdr.tpl_size;
	want_crc = __alm8_tpl_hdr.tpl_crc32;
	load_addr = __alm8_tpl_hdr.tpl_load_addr;

	spl_puts("SPL: load boot0+0x");
	spl_put_hex32(off);
	spl_puts(" size=0x");
	spl_put_hex32(size);
	spl_puts("\n");

	rc = spl_sdio_read_boot0(load_addr, off, size);
	if (rc) {
		spl_puts("SPL: sdio err ");
		spl_put_hex32((uint32_t)rc);
		spl_puts("\n");
		return;
	}

	got_crc = spl_crc32((const uint8_t *)load_addr, size);
	if (got_crc != want_crc) {
		spl_puts("SPL: CRC mismatch got=");
		spl_put_hex32(got_crc);
		spl_puts(" want=");
		spl_put_hex32(want_crc);
		spl_puts("\n");
		return;
	}

	spl_puts("SPL: CRC OK ");
	spl_put_hex32(got_crc);
	spl_puts(" -> jump 0x");
	spl_put_hex32(load_addr);
	spl_puts("\n");
	spl_uart_flush();

	/* 保持 7.6 s 看门狗与 AO_RTI_STATUS_REG0 直到 TPL 的 meson8_board_late_init() 解除；跳转前刷空 I-Cache */
	__asm__ volatile (
		"mov r0, #0\n"
		"mcr p15, 0, r0, c7, c5, 0\n"
		"dsb sy\n"
		"isb\n"
		::: "r0", "memory");

	uboot_entry = (void (*)(void))load_addr;
	uboot_entry();
}

void meson8b_spl_usb_main(void)
{
	int rc;

	spl_wdt_disable();
	rc = meson8b_early_hw_init();
	wr32(BIN_PARA_ADDR + 0u, BIN_RUN_INFO_MAGIC_RESULT);
	wr32(BIN_PARA_ADDR + 4u, 0x0100u);
	wr32(BIN_PARA_ADDR + 8u, 0u);
	wr32(BIN_PARA_ADDR + 12u, (uint32_t)rc);
	spl_uart_flush();
}

void meson8b_spl_ramtest_main(void)
{
	uint32_t crc;
	int rc;

	spl_wdt_disable();
	spl_puts("\n[SPL-RAMTEST] start\n");
	rc = meson8b_early_hw_init();
	if (rc) {
		spl_puts("[SPL-RAMTEST] FAIL hw_init\n");
		spl_uart_flush();
		return;
	}

	rc = spl_sdio_read_boot0(0x12000000u, 0u, 0x10000u);
	if (rc) {
		spl_puts("[SPL-RAMTEST] FAIL sdio ");
		spl_put_hex32((uint32_t)rc);
		spl_puts("\n");
		spl_uart_flush();
		return;
	}
	crc = spl_crc32((const uint8_t *)0x12000000u, 0x10000u);
	spl_puts("[SPL-RAMTEST] boot0[0..64K] crc32=");
	spl_put_hex32(crc);
	spl_puts("\n[SPL-RAMTEST] PASS -> WDT reset\n");
	spl_uart_flush();
}
