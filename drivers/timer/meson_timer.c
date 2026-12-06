// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson6 / Meson8 / Meson8b ISA TimerE（1 us 单调递增计数器）DM 驱动
 */

#include <dm.h>
#include <timer.h>
#include <asm/io.h>
#include <linux/bitops.h>

#define MESON_ISA_TIMER_MUX		0x00
#define MESON_ISA_TIMERE		0x14
#define MESON_TIMERE_CLK_MASK		GENMASK(10, 8)
#define MESON_TIMERE_CLK_1US		(1 << 8)

struct meson_timer_priv {
	void __iomem *base;
};

static u64 meson_timer_get_count(struct udevice *dev)
{
	struct meson_timer_priv *priv = dev_get_priv(dev);

	/* 32 位 1 MHz 计数器每约 71.5 分钟回绕，经 timer_conv_64 单调扩展至 64 位 */
	return timer_conv_64(readl(priv->base + MESON_ISA_TIMERE));
}

static int meson_timer_probe(struct udevice *dev)
{
	struct timer_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	struct meson_timer_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	/* 将 TIMERE 输入时钟设为 1 us 步进，使计数频率固定为 1 MHz */
	clrsetbits_le32(priv->base + MESON_ISA_TIMER_MUX,
			MESON_TIMERE_CLK_MASK, MESON_TIMERE_CLK_1US);

	uc_priv->clock_rate = 1000000;
	return 0;
}

static const struct timer_ops meson_timer_ops = {
	.get_count = meson_timer_get_count,
};

static const struct udevice_id meson_timer_ids[] = {
	{ .compatible = "amlogic,meson6-timer" },
	{ }
};

U_BOOT_DRIVER(meson_timer) = {
	.name = "meson_timer",
	.id = UCLASS_TIMER,
	.of_match = meson_timer_ids,
	.priv_auto = sizeof(struct meson_timer_priv),
	.probe = meson_timer_probe,
	.ops = &meson_timer_ops,
	.flags = DM_FLAG_PRE_RELOC,
};
