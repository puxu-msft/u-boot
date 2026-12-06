// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson8b（S805）HHI 时钟控制器 DM 驱动
 * 寄存器偏移与门控位核对自 Linux drivers/clk/meson/meson8b.c。
 */

#include <clk-uclass.h>
#include <dm.h>
#include <log.h>
#include <regmap.h>
#include <syscon.h>
#include <asm/arch/clock-meson8b.h>
#include <dt-bindings/clock/meson8b-clkc.h>
#include <linux/bitops.h>
#include "clk_meson.h"

#define XTAL_RATE		24000000UL

struct meson8b_clk {
	struct regmap *map;
};

static struct meson_gate meson8b_gates[] = {
	/* HHI_GCLK_MPEG0 */
	MESON_GATE(CLKID_DDR, HHI_GCLK_MPEG0, 0),
	MESON_GATE(CLKID_DOS, HHI_GCLK_MPEG0, 1),
	MESON_GATE(CLKID_ISA, HHI_GCLK_MPEG0, 5),
	MESON_GATE(CLKID_PL301, HHI_GCLK_MPEG0, 6),
	MESON_GATE(CLKID_PERIPHS, HHI_GCLK_MPEG0, 7),
	MESON_GATE(CLKID_SPICC, HHI_GCLK_MPEG0, 8),
	MESON_GATE(CLKID_I2C, HHI_GCLK_MPEG0, 9),
	MESON_GATE(CLKID_SAR_ADC, HHI_GCLK_MPEG0, 10),
	MESON_GATE(CLKID_RNG0, HHI_GCLK_MPEG0, 12),
	MESON_GATE(CLKID_UART0, HHI_GCLK_MPEG0, 13),
	MESON_GATE(CLKID_SDHC, HHI_GCLK_MPEG0, 14),
	MESON_GATE(CLKID_SDIO, HHI_GCLK_MPEG0, 17),
	MESON_GATE(CLKID_HIU_IFACE, HHI_GCLK_MPEG0, 19),
	MESON_GATE(CLKID_ASSIST_MISC, HHI_GCLK_MPEG0, 23),
	MESON_GATE(CLKID_SPI, HHI_GCLK_MPEG0, 30),

	/* HHI_GCLK_MPEG1 */
	MESON_GATE(CLKID_ETH, HHI_GCLK_MPEG1, 3),
	MESON_GATE(CLKID_UART1, HHI_GCLK_MPEG1, 16),
	MESON_GATE(CLKID_USB0, HHI_GCLK_MPEG1, 21),
	MESON_GATE(CLKID_USB1, HHI_GCLK_MPEG1, 22),
	MESON_GATE(CLKID_RESET, HHI_GCLK_MPEG1, 23),
	MESON_GATE(CLKID_NAND, HHI_GCLK_MPEG1, 24),
	MESON_GATE(CLKID_USB, HHI_GCLK_MPEG1, 26),
	MESON_GATE(CLKID_AHB_ARB0, HHI_GCLK_MPEG1, 29),
	MESON_GATE(CLKID_EFUSE, HHI_GCLK_MPEG1, 30),
	MESON_GATE(CLKID_BOOT_ROM, HHI_GCLK_MPEG1, 31),

	/* HHI_GCLK_MPEG2 */
	MESON_GATE(CLKID_AHB_DATA_BUS, HHI_GCLK_MPEG2, 1),
	MESON_GATE(CLKID_AHB_CTRL_BUS, HHI_GCLK_MPEG2, 2),
	MESON_GATE(CLKID_USB1_DDR_BRIDGE, HHI_GCLK_MPEG2, 8),
	MESON_GATE(CLKID_USB0_DDR_BRIDGE, HHI_GCLK_MPEG2, 9),
	MESON_GATE(CLKID_MMC_PCLK, HHI_GCLK_MPEG2, 11),
	MESON_GATE(CLKID_UART2, HHI_GCLK_MPEG2, 15),
	MESON_GATE(CLKID_CLK81_A9, HHI_GCLK_MPEG2, 29),
};

static ulong meson8b_fixed_pll_rate(struct meson8b_clk *priv)
{
	uint reg, m, n, od;

	regmap_read(priv->map, HHI_MPLL_CNTL, &reg);
	m = reg & 0x1ff;
	n = (reg >> 9) & 0x1f;
	od = (reg >> 16) & 0x3;
	if (!n)
		return 2550000000UL;
	return ((u64)XTAL_RATE * m) / (n << od);
}

static ulong meson8b_mpll2_rate(struct meson8b_clk *priv)
{
	uint reg, sdm, n2;
	u64 parent = meson8b_fixed_pll_rate(priv);
	u64 denom;

	regmap_read(priv->map, HHI_MPLL_CNTL9, &reg);
	sdm = reg & 0x3fff;
	n2 = (reg >> 16) & 0x1ff;
	if (!n2)
		return 0;
	denom = ((u64)n2 * 16384ULL) + sdm;
	return (parent * 16384ULL) / denom;
}

static ulong meson8b_clk81_rate(struct meson8b_clk *priv)
{
	uint reg, sel, div;
	ulong parent;
	ulong fpll = meson8b_fixed_pll_rate(priv);

	regmap_read(priv->map, HHI_MPEG_CLK_CNTL, &reg);
	sel = (reg >> 12) & 0x7;
	div = (reg & 0x7f) + 1;

	switch (sel) {
	case 0:
		parent = XTAL_RATE;
		break;
	case 2:
		parent = fpll / 7;
		break;
	case 4:
		parent = meson8b_mpll2_rate(priv);
		break;
	case 5:
		parent = fpll / 4;
		break;
	case 6:
		parent = fpll / 3;
		break;
	case 7:
		parent = fpll / 5;
		break;
	default:
		parent = fpll / 4;
		break;
	}
	return parent / div;
}

static int meson8b_set_gate(struct clk *clk, bool on)
{
	struct meson8b_clk *priv = dev_get_priv(clk->dev);
	struct meson_gate *gate;

	if (clk->id >= ARRAY_SIZE(meson8b_gates))
		return 0;

	gate = &meson8b_gates[clk->id];
	if (gate->reg == 0)
		return 0;

	regmap_update_bits(priv->map, gate->reg, BIT(gate->bit),
			   on ? BIT(gate->bit) : 0);
	return 0;
}

static int meson8b_enable_mpll2(struct meson8b_clk *priv)
{
	/* 配置 500 MHz MPLL2（2550 / (5 + 1638 / 16384) = 500.0 MHz，核对自 WS1608 eth.c） */
	regmap_update_bits(priv->map, HHI_MPLL_CNTL6, BIT(27), BIT(27));
	regmap_write(priv->map, HHI_MPLL_CNTL9,
		     (1638 << 0) | BIT(14) | BIT(15) | (5 << 16));
	return 0;
}

static int meson8b_clk_enable(struct clk *clk)
{
	struct meson8b_clk *priv = dev_get_priv(clk->dev);

	if (clk->id == CLKID_MPLL2 || clk->id == CLKID_MPLL2_DIV)
		return meson8b_enable_mpll2(priv);
	if (clk->id == CLKID_ETH)
		/* 解除以太网片上 SRAM 掉电（HHI_MEM_PD_REG0[3:2] = 0） */
		regmap_update_bits(priv->map, HHI_MEM_PD_REG0, GENMASK(3, 2), 0);
	return meson8b_set_gate(clk, true);
}

static int meson8b_clk_disable(struct clk *clk)
{
	return meson8b_set_gate(clk, false);
}

static ulong meson8b_clk_get_rate(struct clk *clk)
{
	struct meson8b_clk *priv = dev_get_priv(clk->dev);
	ulong fpll = meson8b_fixed_pll_rate(priv);

	switch (clk->id) {
	case CLKID_PLL_FIXED:
	case CLKID_PLL_FIXED_DCO:
		return fpll;
	case CLKID_FCLK_DIV2:
	case CLKID_FCLK_DIV2_DIV:
		return fpll / 2;
	case CLKID_FCLK_DIV3:
	case CLKID_FCLK_DIV3_DIV:
		return fpll / 3;
	case CLKID_FCLK_DIV4:
	case CLKID_FCLK_DIV4_DIV:
		return fpll / 4;
	case CLKID_FCLK_DIV5:
	case CLKID_FCLK_DIV5_DIV:
		return fpll / 5;
	case CLKID_FCLK_DIV7:
	case CLKID_FCLK_DIV7_DIV:
		return fpll / 7;
	case CLKID_MPLL2:
	case CLKID_MPLL2_DIV:
		return meson8b_mpll2_rate(priv);
	case CLKID_CLK81:
	case CLKID_CLK81_A9:
	case CLKID_SDIO:
	case CLKID_SDHC:
	case CLKID_ETH:
	case CLKID_UART0:
	case CLKID_UART1:
	case CLKID_UART2:
	case CLKID_USB0:
	case CLKID_USB1:
	case CLKID_USB:
	case CLKID_EFUSE:
	case CLKID_RNG0:
		return meson8b_clk81_rate(priv);
	default:
		return XTAL_RATE;
	}
}

static ulong meson8b_clk_set_rate(struct clk *clk, ulong rate)
{
	struct meson8b_clk *priv = dev_get_priv(clk->dev);

	if (clk->id == CLKID_MPLL2 || clk->id == CLKID_MPLL2_DIV)
		meson8b_enable_mpll2(priv);
	return meson8b_clk_get_rate(clk);
}

static int meson8b_clk_probe(struct udevice *dev)
{
	struct meson8b_clk *priv = dev_get_priv(dev);

	priv->map = syscon_node_to_regmap(dev_ofnode(dev_get_parent(dev)));
	if (IS_ERR(priv->map))
		return PTR_ERR(priv->map);

	return 0;
}

static const struct clk_ops meson8b_clk_ops = {
	.enable = meson8b_clk_enable,
	.disable = meson8b_clk_disable,
	.get_rate = meson8b_clk_get_rate,
	.set_rate = meson8b_clk_set_rate,
};

static const struct udevice_id meson8b_clk_ids[] = {
	{ .compatible = "amlogic,meson8b-clkc" },
	{ }
};

U_BOOT_DRIVER(meson8b_clk) = {
	.name = "meson8b_clk",
	.id = UCLASS_CLK,
	.of_match = meson8b_clk_ids,
	.priv_auto = sizeof(struct meson8b_clk),
	.ops = &meson8b_clk_ops,
	.probe = meson8b_clk_probe,
	.flags = DM_FLAG_PRE_RELOC,
};
