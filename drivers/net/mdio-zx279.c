// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 的 MDIO 控制器（0x14f01000，接 4 个 LAN 口的 GEPHY，MDIO 地址 0x0a–0x0d）。
 *
 * 寄存器序列逐笔照原厂 U-Boot（build/vendor-kernel/u-boot.bin，运行地址 = 0x87fff800 + 文件偏移，devices/openwrt/zte-f7610m 的 docs/09-UBOOT-NET.md §1.2）：
 *   控制器初始化 0x88026628（0x26e28）：CTRL 清 bit14、清 bit15；读 STATUS 后写 0；CTRL 置 bit12、清 bit13；+0x0c 写 0。
 *   读 0x880266b0（0x26eb0）：CTRL 清 bit14（START）→ 读后清 STATUS → CTRL 清操作码 bit11:10、置 0x800（读）→ 清 bit4:0、或上寄存器号 → 清 bit9:5、或上 PHY 地址 → 置 bit14 → 轮询 STATUS bit0 → 读后清 STATUS → CTRL 清 bit14 → 读 +0x08 取数据。
 *   写 0x88026798（0x26f98）：前三步同读，操作码置 0x400（写），随即把数据写进 +0x04，然后先 PHY 地址、后寄存器号（与读相反），置 bit14、轮询、读后清 STATUS、清 bit14。
 * 每次改 CTRL 都是一次独立的读改写，与原厂相同（每步之间不合并）。原厂轮询 STATUS bit0 没有上限（0x88026750、0x8802683c），这里最多等 ZX279_MDIO_POLL_US 微秒，超时清掉 START 并返回 -ETIMEDOUT；第一次读就完成时不插延时，与原厂的读写序列逐笔相同。
 * 与原厂 Linux 的 zx_mdio 布局相同；原厂 U-Boot 只看 STATUS bit0，这里同样只看它（devices/openwrt/zte-f7610m 的 docs/01-OPENWRT-PORT-ANALYSIS.md §1.6）。
 *
 * 中兴微 ZX279133（compatible "zte,zx279133-mdio"，同在 0x14f01000）是同一个控制器，原厂 U-Boot 的序列有两处不同（F7615MV3 原厂 U-Boot 明文 = 原厂归档节点 ddr-u-boot，运行地址 = 0x9f6a6000 + 文件偏移，devices/openwrt/zte-f7615mv3 的 docs/11-UBOOT-NET.md §2.4）：
 *   - 清 STATUS 不先读，直接写 0（初始化 0x9f6dca04、读 0x9f6dc76c 与 0x9f6dc820、写 0x9f6dc894 与 0x9f6dc950）；
 *   - 读写在清 STATUS 之后、改操作码之前，各多一次 CTRL 清 bit13（读 0x9f6dc778、写 0x9f6dc8a0）。
 * 其余字段的先后与 ZX279131 相同；两种序列按 compatible 的 match data 选。
 */

#include <dm.h>
#include <miiphy.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>

#define ZX279_MDIO_WDATA	0x04
#define ZX279_MDIO_RDATA	0x08
#define ZX279_MDIO_0C		0x0c
#define ZX279_MDIO_STATUS	0x10
#define ZX279_MDIO_CTRL		0x14

#define ZX279_MDIO_DONE		BIT(0)
#define ZX279_MDIO_REG		GENMASK(4, 0)
#define ZX279_MDIO_PHY		GENMASK(9, 5)
#define ZX279_MDIO_OP		GENMASK(11, 10)
#define ZX279_MDIO_OP_WRITE	0x400
#define ZX279_MDIO_OP_READ	0x800
#define ZX279_MDIO_CTRL_BIT12	BIT(12)
#define ZX279_MDIO_CTRL_BIT13	BIT(13)
#define ZX279_MDIO_START	BIT(14)
#define ZX279_MDIO_CTRL_BIT15	BIT(15)

/* 一次读写的完成等待上限（微秒）：MDIO 2.5 MHz 下一帧 64 位约 26 µs，10 ms 是两个数量级的余量 */
#define ZX279_MDIO_POLL_US	10000

/* match data：ZX279133 的序列（见文件头） */
#define ZX279_MDIO_SEQ_133	BIT(0)

struct zx279_mdio_priv {
	void __iomem *base;
	ulong seq;
};

static void zx279_mdio_clrsetbits(void __iomem *base, u32 clr, u32 set)
{
	writel((readl(base + ZX279_MDIO_CTRL) & ~clr) | set, base + ZX279_MDIO_CTRL);
}

/* 清 STATUS：ZX279131 原厂每次都先读一遍再写 0（0x880266dc/0x880266e0），读值不用；ZX279133 原厂直接写 0 */
static void zx279_mdio_ack(void __iomem *base, ulong seq)
{
	if (!(seq & ZX279_MDIO_SEQ_133))
		readl(base + ZX279_MDIO_STATUS);
	writel(0, base + ZX279_MDIO_STATUS);
}

/* 清 STATUS 之后开始一次读写：ZX279133 原厂先清 CTRL bit13，再改操作码 */
static void zx279_mdio_begin(void __iomem *base, ulong seq)
{
	zx279_mdio_clrsetbits(base, ZX279_MDIO_START, 0);
	zx279_mdio_ack(base, seq);
	if (seq & ZX279_MDIO_SEQ_133)
		zx279_mdio_clrsetbits(base, ZX279_MDIO_CTRL_BIT13, 0);
}

static int zx279_mdio_wait(void __iomem *base, ulong seq)
{
	int n;

	for (n = 0; !(readl(base + ZX279_MDIO_STATUS) & ZX279_MDIO_DONE); n++) {
		if (n >= ZX279_MDIO_POLL_US) {
			zx279_mdio_clrsetbits(base, ZX279_MDIO_START, 0);
			return -ETIMEDOUT;
		}
		udelay(1);
	}
	zx279_mdio_ack(base, seq);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_START, 0);
	return 0;
}

static int zx279_mdio_read(struct udevice *dev, int addr, int devad, int reg)
{
	struct zx279_mdio_priv *priv = dev_get_priv(dev);
	void __iomem *base = priv->base;
	int ret;

	if (devad != MDIO_DEVAD_NONE || addr & ~0x1f || reg & ~0x1f)
		return -EINVAL;
	zx279_mdio_begin(base, priv->seq);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_OP, 0);
	zx279_mdio_clrsetbits(base, 0, ZX279_MDIO_OP_READ);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_REG, 0);
	zx279_mdio_clrsetbits(base, 0, reg);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_PHY, 0);
	zx279_mdio_clrsetbits(base, 0, addr << 5);
	zx279_mdio_clrsetbits(base, 0, ZX279_MDIO_START);
	ret = zx279_mdio_wait(base, priv->seq);
	if (ret) {
		dev_err(dev, "read phy 0x%x reg 0x%x: no completion in %d us\n", addr, reg, ZX279_MDIO_POLL_US);
		return ret;
	}
	return readl(base + ZX279_MDIO_RDATA) & 0xffff;
}

static int zx279_mdio_write(struct udevice *dev, int addr, int devad, int reg, u16 val)
{
	struct zx279_mdio_priv *priv = dev_get_priv(dev);
	void __iomem *base = priv->base;
	int ret;

	if (devad != MDIO_DEVAD_NONE || addr & ~0x1f || reg & ~0x1f)
		return -EINVAL;
	zx279_mdio_begin(base, priv->seq);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_OP, 0);
	zx279_mdio_clrsetbits(base, 0, ZX279_MDIO_OP_WRITE);
	writel(val, base + ZX279_MDIO_WDATA);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_PHY, 0);
	zx279_mdio_clrsetbits(base, 0, addr << 5);
	zx279_mdio_clrsetbits(base, ZX279_MDIO_REG, 0);
	zx279_mdio_clrsetbits(base, 0, reg);
	zx279_mdio_clrsetbits(base, 0, ZX279_MDIO_START);
	ret = zx279_mdio_wait(base, priv->seq);
	if (ret)
		dev_err(dev, "write phy 0x%x reg 0x%x: no completion in %d us\n", addr, reg, ZX279_MDIO_POLL_US);
	return ret;
}

static const struct mdio_ops zx279_mdio_ops = {
	.read = zx279_mdio_read,
	.write = zx279_mdio_write,
};

/* 控制器初始化照原厂 0x88026628（ZX279133：0x9f6dc9cc）；原厂 U-Boot 每次开机都做（经它进来时已做过），重做一遍是同一组写入 */
static int zx279_mdio_probe(struct udevice *dev)
{
	struct zx279_mdio_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	priv->seq = dev_get_driver_data(dev);
	zx279_mdio_clrsetbits(priv->base, ZX279_MDIO_START, 0);
	zx279_mdio_clrsetbits(priv->base, ZX279_MDIO_CTRL_BIT15, 0);
	zx279_mdio_ack(priv->base, priv->seq);
	zx279_mdio_clrsetbits(priv->base, 0, ZX279_MDIO_CTRL_BIT12);
	zx279_mdio_clrsetbits(priv->base, ZX279_MDIO_CTRL_BIT13, 0);
	writel(0, priv->base + ZX279_MDIO_0C);
	return 0;
}

static const struct udevice_id zx279_mdio_ids[] = {
	{ .compatible = "zte,zx279131-mdio" },
	{ .compatible = "zte,zx279133-mdio", .data = ZX279_MDIO_SEQ_133 },
	{ }
};

U_BOOT_DRIVER(zx279_mdio) = {
	.name		= "zx279_mdio",
	.id		= UCLASS_MDIO,
	.of_match	= zx279_mdio_ids,
	.probe		= zx279_mdio_probe,
	.ops		= &zx279_mdio_ops,
	.priv_auto	= sizeof(struct zx279_mdio_priv),
};
