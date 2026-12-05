// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 的 USB PHY。0 号是 dwc2（0x16100000）用的 USB2 PHY，PHY 块在 0x15100000；1 号留给 dwc3/xHCI 的 USB3（第二步，本版不实现，取用时拒绝）。
 *
 * 原厂没有单独的 PHY 驱动：这段初始化写在原厂 4.1.25 内核 dwc2_driver_probe（0xffffffc0003d3ca0）开头、上游 dwc2 probe 主体之前（反汇编，devices/openwrt/zte-f7610m 的 docs/10-UBOOT-USB.md §2.3）。挪进 PHY 驱动的 init 是我们的组织方式：上游 dwc2（drivers/usb/host/dwc2.c）先开时钟、再取 PHY 并 init，再做控制器初始化，先后与原厂“PHY 序列 → dwc2 控制器”一致。寄存器动作逐笔照原厂，包括原厂的读写形状：TOPCRM+0x50 读一次、按同一个读值连写两到三次（原厂不重读），PHY 块各处单独读改写；每笔后面的延时照原厂 __const_udelay 的参数折算（0x346de = 50 µs、0x20c4ac = 500 µs、0x147aeb8 = 5000 µs），原厂连调两次的地方照样调两次。下面每笔注释的地址是原厂 vmlinux 的运行地址（0xffffffc000 省略）。
 *
 * 三块寄存器：PHY 块（本节点 reg）；TOPCRM（0x10e10000，zte,topcrm 指向的节点的 reg）的 +0xfc 与 +0x50；0x10e00000（原厂 DT pon@10e00000 的第一段，zte,pon-reg0 指向的节点的 reg，属性名同网口 netfabric 指这一段用的那个）的 +0x98。TOPCRM 节点归时钟驱动，按 phandle 直接取它的 reg、不经 syscon（加 "syscon" 要改 TOPCRM 的 compatible，整机复位与几道门禁都按唯一的 "zte,zx279131-topcrm" 认它）。TOPCRM+0xfc、0x10e00098 两个整字写与 PHY 块各位的含义原厂件里都没有，只能照写；TOPCRM+0x50 的 bit22、23、1、0、2、3 按读改写只置不清、只在这段序列里出现，推断为 USB2 一侧“置 1 放开”的复位位（未与原厂文档核对）。它们与 PHY 的上电时序交错（中间夹着 0x10e00098 的写与几毫秒延时，bit22、23 还在同一笔里放开），所以由本驱动按原厂的先后直接写，不经复位框架逐位放开（复位框架一次只放一位，会把原厂的一笔拆成两笔）。
 *
 * 写序列的门禁：devices/openwrt/zte-f7610m 的 tools/uboot-usb-gate.py 用 unicorn 分别执行原厂 vmlinux 的这一段与本文件编出的 zx279131_usb2_phy_seq（按 u-boot ELF 的符号），逐笔比对读写的地址、值与其间的延时，另有改错一笔必须被拒的负对照。
 *
 * PHY+0x00 的 bit[2:0]：原厂按板级 ID 选值（zte_get_vid()，GPIO 拼成），0x82、0x9c、0x9d、0xbb、0x1a、0x61、0x98 置 5，其余清 0；本驱动不读板级 ID，值取 DT 的 zte,usb2-tune（缺省 0，即原厂对表外板子的做法），F7610M（板级 ID 0x82）在板级 DT 里写 5。
 * 原厂只在开机后跑一次这段（前一级是原厂 U-Boot，它不碰这些位，只放 USB3 的 bit4–6）；序列只置不清，再跑一次写的是同样的值。冷态与热态下的表现、要不要先置 0 再按序放开，待真机（docs/10 §6）。
 */

#include <dm.h>
#include <generic-phy.h>
#include <mapmem.h>
#include <dm/device_compat.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>

#define ZX279131_USB_PHY_USB2		0

/* TOPCRM 内偏移 */
#define TOPCRM_USB_FC			0xfc		/* 原厂整字写 0x58，含义未知（原厂 Linux 运行期读到 0x59） */
#define TOPCRM_RST			0x50		/* 复位放开位，置 1 放开（推断） */
#define TOPCRM_RST_USB2_PHY		(BIT(23) | BIT(22))
#define TOPCRM_RST_USB2_B1		BIT(1)
#define TOPCRM_RST_USB2_B0		BIT(0)
#define TOPCRM_RST_USB2_B2		BIT(2)
#define TOPCRM_RST_USB2_B3		BIT(3)
/* 0x10e00000 块内偏移 */
#define PON_USB_98			0x98		/* 原厂整字写 0x160，含义未知 */
/* PHY 块内偏移；位名原厂件里没有，按原厂的读改写记 */
#define PHY_TUNE			0x00		/* bit[2:0] 按板选值 */
#define PHY_TUNE_MASK			GENMASK(2, 0)
#define PHY_14				0x14
#define PHY_18				0x18
#define PHY_28				0x28
#define PHY_50				0x50
#define PHY_60				0x60

struct zx279131_usb2_phy_regs {
	void __iomem *topcrm;
	void __iomem *pon;
	void __iomem *phy;
	u32 tune;
};

struct zx279131_usb_phy_priv {
	struct zx279131_usb2_phy_regs usb2;
};

/*
 * 原厂 dwc2_driver_probe 0x3d3d08–0x3d3ed0 的 USB2 PHY 序列（docs/10 §2.3 步 1–21），逐笔照做。
 * noinline：写序列门禁按符号执行这个函数本身，入参只有寄存器基址与调校值。
 */
static noinline void zx279131_usb2_phy_seq(const struct zx279131_usb2_phy_regs *r)
{
	void __iomem *rst = r->topcrm + TOPCRM_RST;
	u32 v;

	/* 步 1–2：TOPCRM+0xfc = 0x58（3d3d08–3d3d10），50 µs（3d3d20） */
	writel(0x58, r->topcrm + TOPCRM_USB_FC);
	udelay(50);

	/* 步 3–6：读 TOPCRM+0x50 一次（3d3d24），写 v | bit22 | bit23（3d3d2c），500 µs（3d3d38），再写同一个 v 加 bit1（3d3d48），500 µs（3d3d58） */
	v = readl(rst);
	writel(v | TOPCRM_RST_USB2_PHY, rst);
	udelay(500);
	writel(v | TOPCRM_RST_USB2_PHY | TOPCRM_RST_USB2_B1, rst);
	udelay(500);

	/* 步 7–8：0x10e00098 = 0x160（3d3d5c–3d3d60），500 µs（3d3d6c）再 5000 µs（3d3d78） */
	writel(0x160, r->pon + PON_USB_98);
	udelay(500);
	udelay(5000);

	/* 步 9–12：重读 TOPCRM+0x50（3d3d7c），按这个读值依次写 | bit0（3d3d84）、50 µs、| bit0 | bit2（3d3d9c）、500 µs、| bit0 | bit2 | bit3（3d3db4），再 50 µs 与 5000 µs（3d3dc0、3d3dcc） */
	v = readl(rst);
	writel(v | TOPCRM_RST_USB2_B0, rst);
	udelay(50);
	writel(v | TOPCRM_RST_USB2_B0 | TOPCRM_RST_USB2_B2, rst);
	udelay(500);
	writel(v | TOPCRM_RST_USB2_B0 | TOPCRM_RST_USB2_B2 | TOPCRM_RST_USB2_B3, rst);
	udelay(50);
	udelay(5000);

	/* 步 13：PHY+0x00 的 bit[2:0] 清掉再置调校值（3d3dd0 读、3d3e00 写；原厂表外的板子清 0 后照样写回，3d3fa0–3d3fb0），50 µs（3d3e0c） */
	clrsetbits_le32(r->phy + PHY_TUNE, PHY_TUNE_MASK, r->tune);
	udelay(50);

	/* 步 14–20：PHY 块的六处读改写，每笔后 50 µs（3d3e10–3d3ed0；最后这 50 µs 是原厂转入上游 dwc2 probe 主体之前的那一段） */
	setbits_le32(r->phy + PHY_60, BIT(0));		/* 3d3e14–3d3e1c */
	udelay(50);
	setbits_le32(r->phy + PHY_18, GENMASK(1, 0));	/* 3d3e30–3d3e38 */
	udelay(50);
	setbits_le32(r->phy + PHY_14, BIT(7));		/* 3d3e4c–3d3e54 */
	udelay(50);
	setbits_le32(r->phy + PHY_28, BIT(6));		/* 3d3e68–3d3e70 */
	udelay(50);
	clrbits_le32(r->phy + PHY_28, BIT(7) | BIT(5));	/* 3d3e80–3d3e8c */
	udelay(50);
	clrbits_le32(r->phy + PHY_50, BIT(6) | BIT(5));	/* 3d3ea0–3d3ea8 */
	udelay(50);
	setbits_le32(r->phy + PHY_50, BIT(7));		/* 3d3eb8–3d3ec0 */
	udelay(50);
}

static int zx279131_usb_phy_xlate(struct phy *phy, struct ofnode_phandle_args *args)
{
	if (args->args_count != 1)
		return -EINVAL;
	/* 1 号（dwc3/xHCI 的 USB3）是第二步，本版没有它的序列：拒绝，免得 dwc3 以为 PHY 已就绪 */
	if (args->args[0] != ZX279131_USB_PHY_USB2) {
		dev_err(phy->dev, "PHY %u not supported (only 0, the USB2 PHY of dwc2)\n", args->args[0]);
		return -EINVAL;
	}
	phy->id = args->args[0];
	return 0;
}

static int zx279131_usb_phy_init(struct phy *phy)
{
	struct zx279131_usb_phy_priv *priv = dev_get_priv(phy->dev);

	zx279131_usb2_phy_seq(&priv->usb2);
	return 0;
}

static const struct phy_ops zx279131_usb_phy_ops = {
	.of_xlate = zx279131_usb_phy_xlate,
	.init = zx279131_usb_phy_init,
};

/* 取节点的第一段 reg，并确认 [0, need) 在段内；what 是报错时的名字 */
static void __iomem *zx279131_usb_phy_map(struct udevice *dev, ofnode node, const char *what, fdt_size_t need)
{
	fdt_size_t size;
	fdt_addr_t addr = ofnode_get_addr_size_index(node, 0, &size);

	if (addr == FDT_ADDR_T_NONE || size < need) {
		dev_err(dev, "%s: reg missing or smaller than 0x%llx\n", what, (unsigned long long)need);
		return NULL;
	}
	return map_sysmem(addr, size);
}

/* 取 phandle 指向的节点的第一段 reg，并确认 [0, need) 在段内 */
static void __iomem *zx279131_usb_phy_ref(struct udevice *dev, const char *prop, fdt_size_t need)
{
	ofnode node = ofnode_parse_phandle(dev_ofnode(dev), prop, 0);

	if (!ofnode_valid(node)) {
		dev_err(dev, "%s: no such node\n", prop);
		return NULL;
	}
	return zx279131_usb_phy_map(dev, node, prop, need);
}

static int zx279131_usb_phy_probe(struct udevice *dev)
{
	struct zx279131_usb2_phy_regs *r = &((struct zx279131_usb_phy_priv *)dev_get_priv(dev))->usb2;

	r->phy = zx279131_usb_phy_map(dev, dev_ofnode(dev), "reg", PHY_60 + 4);
	if (!r->phy)
		return -EINVAL;
	r->topcrm = zx279131_usb_phy_ref(dev, "zte,topcrm", TOPCRM_USB_FC + 4);
	r->pon = zx279131_usb_phy_ref(dev, "zte,pon-reg0", PON_USB_98 + 4);
	if (!r->topcrm || !r->pon)
		return -ENODEV;
	r->tune = dev_read_u32_default(dev, "zte,usb2-tune", 0);
	if (r->tune & ~PHY_TUNE_MASK) {
		dev_err(dev, "zte,usb2-tune = %u out of range (bits [2:0] of PHY+0x00)\n", r->tune);
		return -EINVAL;
	}
	return 0;
}

static const struct udevice_id zx279131_usb_phy_ids[] = {
	{ .compatible = "zte,zx279131-usb-phy" },
	{ }
};

U_BOOT_DRIVER(zx279131_usb_phy) = {
	.name = "zx279131_usb_phy",
	.id = UCLASS_PHY,
	.of_match = zx279131_usb_phy_ids,
	.probe = zx279131_usb_phy_probe,
	.ops = &zx279131_usb_phy_ops,
	.priv_auto = sizeof(struct zx279131_usb_phy_priv),
};
