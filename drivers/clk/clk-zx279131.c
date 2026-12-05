// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 的三个时钟提供者：TOPCRM（0x10e10000）、LSP0 CRPM（0x10d00000）、LSP1 CRPM（0x14f00000），U-Boot 侧只实现门控的开与关。
 *
 * 描述表与 Linux 侧（本仓 OpenWrt 组主分支 target/linux/zx279/patches-6.18/500-clk-zx279131.patch 的 drivers/clk/clk-zx279131.c）是同一份生成结果：devices/openwrt/zte-f7610m 的 tools/vendor-clk-tree.py extract 从原厂 4.1.25 内核（build/vendor-kernel/vmlinux.elf，带符号）的 zx279131_top_clocks_init、zx279131_lsp0_clocks_init、zx279131_lsp1_clocks_init 还原全部 clk_register_* 调用，gen-tables 机械生成下面的表与 include/dt-bindings/clock/zte,zx279131-clk.h，不手抄；两边的宏与结构体同名同义，生成的片段原样放进来。序号是原厂存放的 onecell 槽位，与原厂设备树的 clocks 引用一致（如 dwc3 胶水的 <topcrm 0x3f>…<topcrm 0x43>）。
 *
 * U-Boot 侧只做门控：enable 置位、disable 清位（读改写，只动本门控的一位），与 Linux 的门控同义；固定频率、倍分频、分频器与选择器在表里登记，enable/disable 对它们什么也不做，不读不写寄存器。不实现频率（get_rate 等）：现有使用者（dwc2 的 clk_enable_bulk）只开门控。已知边界：开一个门控不顺带开它的父门控——TOPCRM 里 dwc2 的两个门控（usb0_ahb_hclk、usb0_apb_pclk）的父时钟是分频器，不受影响；LSP0/LSP1 门控的父时钟多是 TOPCRM 的门控（如 lsp0_apb_pclk），以后有使用者时再按名字补父门控。
 * 原厂驱动不开 USB 的门控（生成的门控都带 CLK_IGNORE_UNUSED，见补丁 500 的说明），原厂运行期这些位来自复位缺省或更早一级；自研 U-Boot 不继承，由使用者经本驱动显式打开（devices/openwrt/zte-f7610m 的 docs/10-UBOOT-USB.md §2.4、§4.2）。
 */

#include <clk-uclass.h>
#include <dm.h>
#include <asm/io.h>
#include <dt-bindings/clock/zte,zx279131-clk.h>
#include <linux/bitops.h>
#include <linux/kernel.h>

enum zx279131_clk_type {
	ZX_CLK_FIXED,
	ZX_CLK_FACTOR,
	ZX_CLK_MUX,
	ZX_CLK_DIV,
	ZX_CLK_GATE,
};

struct zx279131_clk_desc {
	u8 type;
	u8 id;
	u8 shift;	/* 选择器、分频的起始位；门控的位 */
	u8 width;
	u16 reg;
	u8 num_parents;
	const char *name;
	const char *parent;
	const char * const *parents;
	unsigned long rate;	/* 固定频率 */
	unsigned int mult;
	unsigned int div;
};

#define ZX_FIXED(_id, _name, _parent, _rate) \
	{ .type = ZX_CLK_FIXED, .id = _id, .name = _name, .parent = _parent, .rate = _rate }
#define ZX_FACTOR(_id, _name, _parent, _mult, _div) \
	{ .type = ZX_CLK_FACTOR, .id = _id, .name = _name, .parent = _parent, .mult = _mult, .div = _div }
#define ZX_MUX(_id, _name, _parents, _reg, _shift, _width) \
	{ .type = ZX_CLK_MUX, .id = _id, .name = _name, .parents = _parents, \
	  .num_parents = ARRAY_SIZE(_parents), .reg = _reg, .shift = _shift, .width = _width }
#define ZX_DIV(_id, _name, _parent, _reg, _shift, _width) \
	{ .type = ZX_CLK_DIV, .id = _id, .name = _name, .parent = _parent, .reg = _reg, \
	  .shift = _shift, .width = _width }
#define ZX_GATE(_id, _name, _parent, _reg, _bit) \
	{ .type = ZX_CLK_GATE, .id = _id, .name = _name, .parent = _parent, .reg = _reg, .shift = _bit }

/* 以下描述表由原厂注册表机械生成（tools/vendor-clk-tree.py gen-tables），次序即原厂的注册次序；与生成结果逐字一致，由 devices/openwrt/zte-f7610m 的 tools/uboot-usb-gate.py 核对 */
/* BEGIN vendor-clk-tree.py gen-tables */
static const char * const wdt1_wclk_sel_parents[] = { "clk_32k768", "wdt1_wclk_div" };
static const char * const wdt0_wclk_sel_parents[] = { "clk_32k768", "wdt0_wclk_div" };
static const char * const ssp1_wclk_sel_parents[] = { "lsp1_25m_wclk", "lsp1_100m_wclk" };
static const char * const ssp0_wclk_sel_parents[] = { "lsp1_25m_wclk", "lsp1_100m_wclk" };
static const char * const i2c1_wclk_sel_parents[] = { "lsp1_25m_wclk", "lsp1_100m_wclk" };
static const char * const i2c0_wclk_sel_parents[] = { "lsp1_25m_wclk", "lsp1_100m_wclk" };
static const char * const uart1_wclk_sel_parents[] = { "lsp0_25m_wclk", "lsp0_100m_wclk" };
static const char * const uart0_wclk_sel_parents[] = { "lsp0_25m_wclk", "lsp0_100m_wclk" };
static const char * const timer11_wclk_sel_parents[] = { "clk_32k768", "timer11_wclk_div" };
static const char * const timer10_wclk_sel_parents[] = { "clk_32k768", "timer10_wclk_div" };
static const char * const timer9_wclk_sel_parents[] = { "clk_32k768", "timer9_wclk_div" };
static const char * const timer8_wclk_sel_parents[] = { "clk_32k768", "timer8_wclk_div" };
static const char * const timer7_wclk_sel_parents[] = { "clk_32k768", "timer7_wclk_div" };
static const char * const timer6_wclk_sel_parents[] = { "clk_32k768", "timer6_wclk_div" };
static const char * const timer5_wclk_sel_parents[] = { "clk_32k768", "timer5_wclk_div" };
static const char * const timer4_wclk_sel_parents[] = { "clk_32k768", "timer4_wclk_div" };
static const char * const timer3_wclk_sel_parents[] = { "clk_32k768", "timer3_wclk_div" };
static const char * const timer2_wclk_sel_parents[] = { "clk_32k768", "timer2_wclk_div" };
static const char * const timer1_wclk_sel_parents[] = { "clk_32k768", "timer1_wclk_div" };
static const char * const timer0_wclk_sel_parents[] = { "clk_32k768", "timer0_wclk_div" };
static const char * const temp_sensor_clk_sel_parents[] = { "clk_32k768", "clk_1m", "clk_2m", "clk_4m" };
static const char * const nand_wclk_parents[] = { "main_clk", "clk_100m" };
static const char * const matrix_aclk_sel_parents[] = { "main_clk", "clk_167m", "clk_250m", "clk_333m" };
static const char * const a53_cci_clk_sel_parents[] = { "main_clk", "clk_250m", "clk_333m", "clk_500m" };
static const char * const a53_cpu_clk_sel_parents[] = { "main_clk", "clk_225m", "clk_450m", "clk_900m" };
static const struct zx279131_clk_desc zx279131_top_clks[] = {
	ZX_FIXED(ZX279131_TOP_MAIN_CLK, "main_clk", NULL, 25000000),
	ZX_FIXED(ZX279131_TOP_CLK_32K768, "clk_32k768", "main_clk", 32768),
	ZX_FIXED(ZX279131_TOP_CLK_1M, "clk_1m", "main_clk", 1000000),
	ZX_FIXED(ZX279131_TOP_CLK_2M, "clk_2m", "main_clk", 2000000),
	ZX_FIXED(ZX279131_TOP_CLK_4M, "clk_4m", "main_clk", 4000000),
	ZX_FIXED(ZX279131_TOP_CLK_12M5, "clk_12m5", "main_clk", 12500000),
	ZX_FIXED(ZX279131_TOP_CLK_20M, "clk_20m", "main_clk", 20000000),
	ZX_FIXED(ZX279131_TOP_CLK_49M152, "clk_49m152", "main_clk", 49152000),
	ZX_FIXED(ZX279131_TOP_CLK_83M5, "clk_83m5", "main_clk", 83500000),
	ZX_FIXED(ZX279131_TOP_CLK_100M, "clk_100m", "main_clk", 100000000),
	ZX_FIXED(ZX279131_TOP_CLK_125M, "clk_125m", "main_clk", 125000000),
	ZX_FIXED(ZX279131_TOP_CLK_155M, "clk_155m", "main_clk", 155000000),
	ZX_FIXED(ZX279131_TOP_CLK_156M25, "clk_156m25", "main_clk", 156250000),
	ZX_FIXED(ZX279131_TOP_CLK_167M, "clk_167m", "main_clk", 167000000),
	ZX_FIXED(ZX279131_TOP_CLK_200M, "clk_200m", "main_clk", 200000000),
	ZX_FIXED(ZX279131_TOP_CLK_225M, "clk_225m", "main_clk", 225000000),
	ZX_FIXED(ZX279131_TOP_CLK_250M, "clk_250m", "main_clk", 250000000),
	ZX_FIXED(ZX279131_TOP_CLK_312M, "clk_312m", "main_clk", 312000000),
	ZX_FIXED(ZX279131_TOP_CLK_333M, "clk_333m", "main_clk", 333000000),
	ZX_FIXED(ZX279131_TOP_CLK_450M, "clk_450m", "main_clk", 450000000),
	ZX_FIXED(ZX279131_TOP_CLK_500M, "clk_500m", "main_clk", 500000000),
	ZX_FIXED(ZX279131_TOP_DDR_CLK_533M, "ddr_clk_533m", "main_clk", 533000000),
	ZX_FIXED(ZX279131_TOP_CLK_625M, "clk_625m", "main_clk", 625000000),
	ZX_FIXED(ZX279131_TOP_DDR_CLK_667M, "ddr_clk_667m", "main_clk", 667000000),
	ZX_FIXED(ZX279131_TOP_CLK_700M, "clk_700m", "main_clk", 700000000),
	ZX_FIXED(ZX279131_TOP_DDR_CLK_800M, "ddr_clk_800m", "main_clk", 800000000),
	ZX_FIXED(ZX279131_TOP_CLK_900M, "clk_900m", "main_clk", 900000000),
	ZX_FIXED(ZX279131_TOP_DDR_CLK_1066M, "ddr_clk_1066m", "main_clk", 1066000000),
	ZX_FIXED(ZX279131_TOP_CLK_1200M, "clk_1200m", "main_clk", 1200000000),
	ZX_MUX(ZX279131_TOP_A53_CPU_CLK_SEL, "a53_cpu_clk_sel", a53_cpu_clk_sel_parents, 0xc, 9, 2),
	ZX_MUX(ZX279131_TOP_A53_CCI_CLK_SEL, "a53_cci_clk_sel", a53_cci_clk_sel_parents, 0xc, 14, 2),
	ZX_MUX(ZX279131_TOP_MATRIX_ACLK_SEL, "matrix_aclk_sel", matrix_aclk_sel_parents, 0xc, 11, 2),
	ZX_FACTOR(ZX279131_TOP_MATRIX_ACLK, "matrix_aclk", "matrix_aclk_sel", 1, 1),
	ZX_DIV(ZX279131_TOP_MATRIX_HCLK, "matrix_hclk", "matrix_aclk", 0x10, 2, 2),
	ZX_DIV(ZX279131_TOP_MATRIX_PCLK, "matrix_pclk", "matrix_aclk", 0x10, 4, 2),
	ZX_MUX(ZX279131_TOP_NAND_WCLK, "nand_wclk", nand_wclk_parents, 0xc, 8, 1),
	ZX_GATE(ZX279131_TOP_NAND_AHB_HCLK, "nand_ahb_hclk", "matrix_hclk", 0x60, 15),
	ZX_DIV(ZX279131_TOP_SDMMC_WCLK_DIV, "sdmmc_wclk_div", "clk_100m", 0x10, 8, 4),
	ZX_GATE(ZX279131_TOP_SDMMC_WCLK, "sdmmc_wclk", "sdmmc_wclk_div", 0x60, 19),
	ZX_GATE(ZX279131_TOP_SDMMC_AHB_HCLK, "sdmmc_ahb_hclk", "matrix_hclk", 0x60, 18),
	ZX_GATE(ZX279131_TOP_SDMMC_CDETT_CLK, "sdmmc_cdett_clk", "clk_32k768", 0x60, 17),
	ZX_GATE(ZX279131_TOP_LSP0_100M_WCLK, "lsp0_100m_wclk", "clk_100m", 0x60, 13),
	ZX_GATE(ZX279131_TOP_LSP0_APB_PCLK, "lsp0_apb_pclk", "matrix_pclk", 0x60, 12),
	ZX_GATE(ZX279131_TOP_LSP0_25M_WCLK, "lsp0_25m_wclk", "main_clk", 0x60, 11),
	ZX_GATE(ZX279131_TOP_LSP0_32K_WCLK, "lsp0_32k_wclk", "main_clk", 0x60, 10),
	ZX_GATE(ZX279131_TOP_LSP1_100M_WCLK, "lsp1_100m_wclk", "clk_100m", 0x60, 7),
	ZX_GATE(ZX279131_TOP_LSP1_49M152_WCLK, "lsp1_49m152_wclk", "clk_49m152", 0x60, 6),
	ZX_GATE(ZX279131_TOP_LSP1_APB_PCLK, "lsp1_apb_pclk", "matrix_pclk", 0x60, 5),
	ZX_GATE(ZX279131_TOP_LSP1_AXI_ACLK, "lsp1_axi_aclk", "matrix_aclk", 0x60, 8),
	ZX_GATE(ZX279131_TOP_LSP1_25M_WCLK, "lsp1_25m_wclk", "main_clk", 0x60, 4),
	ZX_GATE(ZX279131_TOP_LSP1_32K_WCLK, "lsp1_32k_wclk", "main_clk", 0x60, 3),
	ZX_GATE(ZX279131_TOP_PCIE0_ACLK, "pcie0_aclk", "matrix_aclk", 0x64, 10),
	ZX_GATE(ZX279131_TOP_PCIE0_AUX_CLK, "pcie0_aux_clk", "main_clk", 0x64, 9),
	ZX_GATE(ZX279131_TOP_PCIE0_APB_PCLK, "pcie0_apb_pclk", "matrix_pclk", 0x64, 8),
	ZX_FACTOR(ZX279131_TOP_PCIE0_REFCLK, "pcie0_refclk", "clk_100m", 1, 1),
	ZX_GATE(ZX279131_TOP_PCIE1_ACLK, "pcie1_aclk", "matrix_aclk", 0x64, 7),
	ZX_GATE(ZX279131_TOP_PCIE1_AUX_CLK, "pcie1_aux_clk", "main_clk", 0x64, 6),
	ZX_GATE(ZX279131_TOP_PCIE1_APB_PCLK, "pcie1_apb_pclk", "matrix_pclk", 0x64, 5),
	ZX_FACTOR(ZX279131_TOP_PCIE1_REFCLK, "pcie1_refclk", "clk_100m", 1, 1),
	ZX_GATE(ZX279131_TOP_USB0_AHB_HCLK, "usb0_ahb_hclk", "matrix_hclk", 0x64, 0),
	ZX_GATE(ZX279131_TOP_USB0_APB_PCLK, "usb0_apb_pclk", "matrix_pclk", 0x64, 21),
	ZX_FACTOR(ZX279131_TOP_USB0_CLKCORE, "usb0_clkcore", "clk_20m", 1, 1),
	ZX_GATE(ZX279131_TOP_USB1_BUS_CLK_EARLY, "usb1_bus_clk_early", "matrix_aclk", 0x64, 4),
	ZX_GATE(ZX279131_TOP_USB1_SUSPEND_CLK, "usb1_suspend_clk", "clk_32k768", 0x64, 2),
	ZX_GATE(ZX279131_TOP_USB1_REF_CLK, "usb1_ref_clk", "main_clk", 0x64, 3),
	ZX_GATE(ZX279131_TOP_USB1_REF_ALT_CLK, "usb1_ref_alt_clk", "main_clk", 0x64, 20),
	ZX_GATE(ZX279131_TOP_USB1_APB_PCLK, "usb1_apb_pclk", "matrix_pclk", 0x64, 1),
	ZX_MUX(ZX279131_TOP_TEMP_SENSOR_CLK_SEL, "temp_sensor_clk_sel", temp_sensor_clk_sel_parents, 0xc, 6, 2),
};

static const struct zx279131_clk_desc zx279131_lsp0_clks[] = {
	ZX_DIV(ZX279131_LSP0_TIMER0_WCLK_DIV, "timer0_wclk_div", "lsp0_25m_wclk", 0x4, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER0_WCLK_SEL, "timer0_wclk_sel", timer0_wclk_sel_parents, 0x4, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER0_WCLK, "timer0_wclk", "timer0_wclk_sel", 0x4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER0_PCLK, "timer0_pclk", "lsp0_apb_pclk", 0x4, 0),
	ZX_DIV(ZX279131_LSP0_TIMER1_WCLK_DIV, "timer1_wclk_div", "lsp0_25m_wclk", 0x8, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER1_WCLK_SEL, "timer1_wclk_sel", timer1_wclk_sel_parents, 0x8, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER1_WCLK, "timer1_wclk", "timer1_wclk_sel", 0x8, 1),
	ZX_GATE(ZX279131_LSP0_TIMER1_PCLK, "timer1_pclk", "lsp0_apb_pclk", 0x8, 0),
	ZX_DIV(ZX279131_LSP0_TIMER2_WCLK_DIV, "timer2_wclk_div", "lsp0_25m_wclk", 0xc, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER2_WCLK_SEL, "timer2_wclk_sel", timer2_wclk_sel_parents, 0xc, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER2_WCLK, "timer2_wclk", "timer2_wclk_sel", 0xc, 1),
	ZX_GATE(ZX279131_LSP0_TIMER2_PCLK, "timer2_pclk", "lsp0_apb_pclk", 0xc, 0),
	ZX_DIV(ZX279131_LSP0_TIMER3_WCLK_DIV, "timer3_wclk_div", "lsp0_25m_wclk", 0x10, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER3_WCLK_SEL, "timer3_wclk_sel", timer3_wclk_sel_parents, 0x10, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER3_WCLK, "timer3_wclk", "timer3_wclk_sel", 0x10, 1),
	ZX_GATE(ZX279131_LSP0_TIMER3_PCLK, "timer3_pclk", "lsp0_apb_pclk", 0x10, 0),
	ZX_DIV(ZX279131_LSP0_TIMER4_WCLK_DIV, "timer4_wclk_div", "lsp0_25m_wclk", 0x14, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER4_WCLK_SEL, "timer4_wclk_sel", timer4_wclk_sel_parents, 0x14, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER4_WCLK, "timer4_wclk", "timer4_wclk_sel", 0x14, 1),
	ZX_GATE(ZX279131_LSP0_TIMER4_PCLK, "timer4_pclk", "lsp0_apb_pclk", 0x14, 0),
	ZX_DIV(ZX279131_LSP0_TIMER5_WCLK_DIV, "timer5_wclk_div", "lsp0_25m_wclk", 0x18, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER5_WCLK_SEL, "timer5_wclk_sel", timer5_wclk_sel_parents, 0x18, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER5_WCLK, "timer5_wclk", "timer5_wclk_sel", 0x18, 1),
	ZX_GATE(ZX279131_LSP0_TIMER5_PCLK, "timer5_pclk", "lsp0_apb_pclk", 0x18, 0),
	ZX_DIV(ZX279131_LSP0_TIMER6_WCLK_DIV, "timer6_wclk_div", "lsp0_25m_wclk", 0x1c, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER6_WCLK_SEL, "timer6_wclk_sel", timer6_wclk_sel_parents, 0x1c, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER6_WCLK, "timer6_wclk", "timer6_wclk_sel", 0x1c, 1),
	ZX_GATE(ZX279131_LSP0_TIMER6_PCLK, "timer6_pclk", "lsp0_apb_pclk", 0x1c, 0),
	ZX_DIV(ZX279131_LSP0_TIMER7_WCLK_DIV, "timer7_wclk_div", "lsp0_25m_wclk", 0x20, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER7_WCLK_SEL, "timer7_wclk_sel", timer7_wclk_sel_parents, 0x20, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER7_WCLK, "timer7_wclk", "timer7_wclk_sel", 0x20, 1),
	ZX_GATE(ZX279131_LSP0_TIMER7_PCLK, "timer7_pclk", "lsp0_apb_pclk", 0x20, 0),
	ZX_DIV(ZX279131_LSP0_TIMER8_WCLK_DIV, "timer8_wclk_div", "lsp0_25m_wclk", 0x24, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER8_WCLK_SEL, "timer8_wclk_sel", timer8_wclk_sel_parents, 0x24, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER8_WCLK, "timer8_wclk", "timer8_wclk_sel", 0x24, 1),
	ZX_GATE(ZX279131_LSP0_TIMER8_PCLK, "timer8_pclk", "lsp0_apb_pclk", 0x24, 0),
	ZX_DIV(ZX279131_LSP0_TIMER9_WCLK_DIV, "timer9_wclk_div", "lsp0_25m_wclk", 0x28, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER9_WCLK_SEL, "timer9_wclk_sel", timer9_wclk_sel_parents, 0x28, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER9_WCLK, "timer9_wclk", "timer9_wclk_sel", 0x28, 1),
	ZX_GATE(ZX279131_LSP0_TIMER9_PCLK, "timer9_pclk", "lsp0_apb_pclk", 0x28, 0),
	ZX_DIV(ZX279131_LSP0_TIMER10_WCLK_DIV, "timer10_wclk_div", "lsp0_25m_wclk", 0x2c, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER10_WCLK_SEL, "timer10_wclk_sel", timer10_wclk_sel_parents, 0x2c, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER10_WCLK, "timer10_wclk", "timer10_wclk_sel", 0x2c, 1),
	ZX_GATE(ZX279131_LSP0_TIMER10_PCLK, "timer10_pclk", "lsp0_apb_pclk", 0x2c, 0),
	ZX_DIV(ZX279131_LSP0_TIMER11_WCLK_DIV, "timer11_wclk_div", "lsp0_25m_wclk", 0x30, 11, 4),
	ZX_MUX(ZX279131_LSP0_TIMER11_WCLK_SEL, "timer11_wclk_sel", timer11_wclk_sel_parents, 0x30, 4, 1),
	ZX_GATE(ZX279131_LSP0_TIMER11_WCLK, "timer11_wclk", "timer11_wclk_sel", 0x30, 1),
	ZX_GATE(ZX279131_LSP0_TIMER11_PCLK, "timer11_pclk", "lsp0_apb_pclk", 0x30, 0),
	ZX_MUX(ZX279131_LSP0_UART0_WCLK_SEL, "uart0_wclk_sel", uart0_wclk_sel_parents, 0x34, 9, 1),
	ZX_GATE(ZX279131_LSP0_UART0_WCLK, "uart0_wclk", "uart0_wclk_sel", 0x34, 1),
	ZX_GATE(ZX279131_LSP0_UART0_PCLK, "uart0_pclk", "lsp0_apb_pclk", 0x34, 0),
	ZX_MUX(ZX279131_LSP0_UART1_WCLK_SEL, "uart1_wclk_sel", uart1_wclk_sel_parents, 0x38, 9, 1),
	ZX_GATE(ZX279131_LSP0_UART1_WCLK, "uart1_wclk", "uart1_wclk_sel", 0x38, 1),
	ZX_GATE(ZX279131_LSP0_UART1_PCLK, "uart1_pclk", "lsp0_apb_pclk", 0x38, 0),
	ZX_DIV(ZX279131_LSP0_SPI_WCLK_DIV, "spi_wclk_div", "lsp0_100m_wclk", 0x3c, 11, 6),
	ZX_GATE(ZX279131_LSP0_SPI_WCLK, "spi_wclk", "spi_wclk_div", 0x3c, 7),
	ZX_GATE(ZX279131_LSP0_SPI_PCLK, "spi_pclk", "lsp0_apb_pclk", 0x3c, 6),
	ZX_GATE(ZX279131_LSP0_GPIO_PCLK, "gpio_pclk", "lsp2_apb_pclk", 0x40, 0),
};

static const struct zx279131_clk_desc zx279131_lsp1_clks[] = {
	ZX_DIV(ZX279131_LSP1_MDIO0_WCLK_DIV, "mdio0_wclk_div", "lsp1_100m_wclk", 0x4, 11, 7),
	ZX_GATE(ZX279131_LSP1_MDIO0_WCLK, "mdio0_wclk", "mdio0_wclk_div", 0x4, 1),
	ZX_GATE(ZX279131_LSP1_MDIO0_PCLK, "mdio0_pclk", "lsp1_apb_pclk", 0x4, 0),
	ZX_DIV(ZX279131_LSP1_MDIO1_WCLK_DIV, "mdio1_wclk_div", "lsp1_100m_wclk", 0x8, 11, 7),
	ZX_GATE(ZX279131_LSP1_MDIO1_WCLK, "mdio1_wclk", "mdio1_wclk_div", 0x8, 1),
	ZX_GATE(ZX279131_LSP1_MDIO1_PCLK, "mdio1_pclk", "lsp1_apb_pclk", 0x8, 0),
	ZX_MUX(ZX279131_LSP1_I2C0_WCLK_SEL, "i2c0_wclk_sel", i2c0_wclk_sel_parents, 0xc, 9, 1),
	ZX_GATE(ZX279131_LSP1_I2C0_WCLK, "i2c0_wclk", "i2c0_wclk_sel", 0xc, 1),
	ZX_GATE(ZX279131_LSP1_I2C0_PCLK, "i2c0_pclk", "lsp1_apb_pclk", 0xc, 0),
	ZX_MUX(ZX279131_LSP1_I2C1_WCLK_SEL, "i2c1_wclk_sel", i2c1_wclk_sel_parents, 0x10, 9, 1),
	ZX_GATE(ZX279131_LSP1_I2C1_WCLK, "i2c1_wclk", "i2c1_wclk_sel", 0x10, 1),
	ZX_GATE(ZX279131_LSP1_I2C1_PCLK, "i2c1_pclk", "lsp1_apb_pclk", 0x10, 0),
	ZX_DIV(ZX279131_LSP1_USIM_WCLK_DIV, "usim_wclk_div", "lsp1_25m_wclk", 0x14, 11, 4),
	ZX_GATE(ZX279131_LSP1_USIM_WCLK, "usim_wclk", "usim_wclk_div", 0x14, 1),
	ZX_GATE(ZX279131_LSP1_USIM_PCLK, "usim_pclk", "lsp1_apb_pclk", 0x14, 0),
	ZX_MUX(ZX279131_LSP1_SSP0_WCLK_SEL, "ssp0_wclk_sel", ssp0_wclk_sel_parents, 0x18, 4, 1),
	ZX_DIV(ZX279131_LSP1_SSP0_WCLK_DIV, "ssp0_wclk_div", "ssp0_wclk_sel", 0x18, 11, 4),
	ZX_GATE(ZX279131_LSP1_SSP0_WCLK, "ssp0_wclk", "ssp0_wclk_div", 0x18, 1),
	ZX_GATE(ZX279131_LSP1_SSP0_PCLK, "ssp0_pclk", "lsp1_apb_pclk", 0x18, 0),
	ZX_MUX(ZX279131_LSP1_SSP1_WCLK_SEL, "ssp1_wclk_sel", ssp1_wclk_sel_parents, 0x1c, 4, 1),
	ZX_DIV(ZX279131_LSP1_SSP1_WCLK_DIV, "ssp1_wclk_div", "ssp1_wclk_sel", 0x1c, 11, 4),
	ZX_GATE(ZX279131_LSP1_SSP1_WCLK, "ssp1_wclk", "ssp1_wclk_div", 0x1c, 1),
	ZX_GATE(ZX279131_LSP1_SSP1_PCLK, "ssp1_pclk", "lsp1_apb_pclk", 0x1c, 0),
	ZX_DIV(ZX279131_LSP1_TDM_WCLK_DIV, "tdm_wclk_div", "lsp1_49m152_wclk", 0x28, 11, 6),
	ZX_GATE(ZX279131_LSP1_TDM_ACLK, "tdm_aclk", "lsp1_axi_aclk", 0x28, 2),
	ZX_GATE(ZX279131_LSP1_TDM_WCLK, "tdm_wclk", "tdm_wclk_div", 0x28, 1),
	ZX_GATE(ZX279131_LSP1_TDM_PCLK, "tdm_pclk", "lsp1_apb_pclk", 0x28, 0),
	ZX_GATE(ZX279131_LSP1_ZSI_PCM_WCLK, "zsi_pcm_wclk", "tdm_wclk", 0x20, 1),
	ZX_GATE(ZX279131_LSP1_ZSI_FASTCLK, "zsi_fastclk", "lsp1_49m152_wclk", 0x20, 0),
	ZX_DIV(ZX279131_LSP1_ISI_PSWCLK_DIV, "isi_pswclk_div", "lsp1_49m152_wclk", 0x24, 11, 4),
	ZX_GATE(ZX279131_LSP1_ISI_PCM_WCLK, "isi_pcm_wclk", "tdm_wclk", 0x24, 1),
	ZX_GATE(ZX279131_LSP1_ISI_PSWCLK, "isi_pswclk", "isi_pswclk_div", 0x24, 0),
	ZX_DIV(ZX279131_LSP1_WDT0_WCLK_DIV, "wdt0_wclk_div", "lsp1_25m_wclk", 0x2c, 11, 10),
	ZX_MUX(ZX279131_LSP1_WDT0_WCLK_SEL, "wdt0_wclk_sel", wdt0_wclk_sel_parents, 0x2c, 9, 1),
	ZX_GATE(ZX279131_LSP1_WDT0_WCLK, "wdt0_wclk", "wdt0_wclk_sel", 0x2c, 1),
	ZX_GATE(ZX279131_LSP1_WDT0_PCLK, "wdt0_pclk", "lsp1_apb_pclk", 0x2c, 0),
	ZX_DIV(ZX279131_LSP1_WDT1_WCLK_DIV, "wdt1_wclk_div", "lsp1_25m_wclk", 0x30, 11, 10),
	ZX_MUX(ZX279131_LSP1_WDT1_WCLK_SEL, "wdt1_wclk_sel", wdt1_wclk_sel_parents, 0x30, 9, 1),
	ZX_GATE(ZX279131_LSP1_WDT1_WCLK, "wdt1_wclk", "wdt1_wclk_sel", 0x30, 1),
	ZX_GATE(ZX279131_LSP1_WDT1_PCLK, "wdt1_pclk", "lsp1_apb_pclk", 0x30, 0),
};
/* END vendor-clk-tree.py gen-tables */

struct zx279131_clk_data {
	const struct zx279131_clk_desc *clks;
	unsigned int num;
};

struct zx279131_clk_priv {
	void __iomem *base;
	const struct zx279131_clk_data *data;
};

static const struct zx279131_clk_desc *zx279131_clk_find(struct clk *clk)
{
	struct zx279131_clk_priv *priv = dev_get_priv(clk->dev);
	unsigned int i;

	for (i = 0; i < priv->data->num; i++)
		if (priv->data->clks[i].id == clk->id)
			return &priv->data->clks[i];
	return NULL;
}

/* 序号要在表里：原厂空着的槽位（如 LSP1 的 0 号）与超出上界的序号拒绝 */
static int zx279131_clk_request(struct clk *clk)
{
	return zx279131_clk_find(clk) ? 0 : -EINVAL;
}

static int zx279131_clk_gate_set(struct clk *clk, bool on)
{
	struct zx279131_clk_priv *priv = dev_get_priv(clk->dev);
	const struct zx279131_clk_desc *d = zx279131_clk_find(clk);

	if (!d)
		return -EINVAL;
	if (d->type != ZX_CLK_GATE)
		return 0;
	if (on)
		setbits_le32(priv->base + d->reg, BIT(d->shift));
	else
		clrbits_le32(priv->base + d->reg, BIT(d->shift));
	return 0;
}

static int zx279131_clk_enable(struct clk *clk)
{
	return zx279131_clk_gate_set(clk, true);
}

static int zx279131_clk_disable(struct clk *clk)
{
	return zx279131_clk_gate_set(clk, false);
}

static const struct clk_ops zx279131_clk_ops = {
	.request = zx279131_clk_request,
	.enable = zx279131_clk_enable,
	.disable = zx279131_clk_disable,
};

static int zx279131_clk_probe(struct udevice *dev)
{
	struct zx279131_clk_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	priv->data = (const struct zx279131_clk_data *)dev_get_driver_data(dev);
	return 0;
}

static const struct zx279131_clk_data zx279131_top_data = {
	.clks = zx279131_top_clks, .num = ARRAY_SIZE(zx279131_top_clks),
};

static const struct zx279131_clk_data zx279131_lsp0_data = {
	.clks = zx279131_lsp0_clks, .num = ARRAY_SIZE(zx279131_lsp0_clks),
};

static const struct zx279131_clk_data zx279131_lsp1_data = {
	.clks = zx279131_lsp1_clks, .num = ARRAY_SIZE(zx279131_lsp1_clks),
};

/* compatible 用原厂设备树的写法，同本仓 OpenWrt 的 zx279131.dtsi */
static const struct udevice_id zx279131_clk_ids[] = {
	{ .compatible = "zte,zx279131-topcrm", .data = (ulong)&zx279131_top_data },
	{ .compatible = "zte,zx279131-lsp0crpm", .data = (ulong)&zx279131_lsp0_data },
	{ .compatible = "zte,zx279131-lsp1crpm", .data = (ulong)&zx279131_lsp1_data },
	{ }
};

U_BOOT_DRIVER(zx279131_clk) = {
	.name = "zx279131_clk",
	.id = UCLASS_CLK,
	.of_match = zx279131_clk_ids,
	.probe = zx279131_clk_probe,
	.priv_auto = sizeof(struct zx279131_clk_priv),
	.ops = &zx279131_clk_ops,
};
