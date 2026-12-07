// SPDX-License-Identifier: GPL-2.0+
/*
 * 海思 HSAN Tiangong0 USB3 / USB2 DWC3 xHCI Host 驱动。
 *
 * 物理层与控制器时钟/复位/配置序列逐项核对自 TEWA-7500V 原厂内核模块：
 * - hi_kupsphy.ko（upsphy@0：fastctrl 0x11914000+0x500、ups_pcs_s 0x11940000、fastio 0x1191b240/0x448）
 * - hi_kusb2phy.ko（usb2phy@11912000 / 0x1193a000：先撤 u2phy_apb+por，配 +0x04/+0x100/+0x14，再撤 sysrst_com+portreset）
 * - hi_usb.ko（usb3_ctrl 0x11910c00 / usb2_ctrl 0x11938c00：开时钟、等 200 us、撤 ctrl+ctrl_apb、写 [+0x08]=0x3f2f1f99）
 * 随后复用 U-Boot 标准 dwc3_core_init / dwc3_set_mode(HOST) / xhci_register，并在 remove 挂
 * DM_FLAG_OS_PREPARE 确保交接内核前停用 xHCI 并置位控制器复位。
 */

#include <dm.h>
#include <log.h>
#include <usb.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/usb/dwc3.h>
#include <linux/usb/otg.h>
#include <usb/xhci.h>

#define FASTIO_CLK_USB3		0x208
#define FASTIO_CLK_UPS0		0x240
#define FASTIO_CLK_USB2		0x248
#define FASTIO_RST_USB3		0x408
#define FASTIO_RST_USB2		0x444
#define FASTIO_RST_UPS0		0x448

#define USB_CTRL_MISC_VAL	0x3f2f1f99U

/* 海思 eFuse 易失性 APB 读门控（核对自 hi_efuse.ko 与 docs/knowledge/device-ops/evidence.md） */
#define EFUSE_BASE_ADDR		0x11930000UL
#define EFUSE_RD_GATE_0		0x100
#define EFUSE_RD_GATE_1		0x104
#define EFUSE_USB2_TRIM_WORD	0x81c

struct xhci_hsan_priv {
	struct xhci_ctrl ctrl;
	void __iomem *xhci_base;
	void __iomem *ctrl_base;
	void __iomem *u2phy_base;
	void __iomem *fastio;
	void __iomem *fastctrl;
	void __iomem *ups_pcs;
	bool is_usb3;
};

static u32 hsan_read_usb2_rodt_trim(void)
{
	void __iomem *ef = (void __iomem *)EFUSE_BASE_ADDR;
	u32 word, trim;

	/* 只触碰易失读门控并立即写 0xffff 关窗，绝不触碰烧写通路 */
	writel(0x14, ef + EFUSE_RD_GATE_1);
	writel(0x5a5a, ef + EFUSE_RD_GATE_0);
	dsb();
	word = readl(ef + EFUSE_USB2_TRIM_WORD);
	writel(0xffff, ef + EFUSE_RD_GATE_0);
	dsb();

	/* uboota DTB: extend_die_id_info/usb2_rodt_trim reg=<0x1e 0x01> bits=<0x02 0x05> */
	trim = ((word >> 16) >> 2) & 0x1fU;
	return trim;
}

static void hsan_usb2phy_init(void __iomem *fastio, void __iomem *phy_base,
			      u32 clk_off, u32 rst_off)
{
	u32 trim;

	/* 1. 开 u2phy_apb (bit0), usb2phy_ref (bit1), u2phy_utmi (bit3) */
	setbits_le32(fastio + clk_off, BIT(0) | BIT(1) | BIT(3));

	/* 2. 先撤除 u2phy_apb (bit0) 与 usb2phy_por (bit2)（低有效：1=撤除） */
	setbits_le32(fastio + rst_off, BIT(0) | BIT(2));
	udelay(20);

	/* 3. 原厂 hi_usb2phy_clk_cfg + 非零 eFuse usb2_rodt_trim 写入 [+0x08] */
	setbits_le32(phy_base + 0x04, BIT(30));
	clrsetbits_le32(phy_base + 0x100, 0x300, 0x100);
	setbits_le32(phy_base + 0x14, 0x3);
	trim = hsan_read_usb2_rodt_trim();
	if (trim)
		clrsetbits_le32(phy_base + 0x08, 0x1f1fU, trim | (trim << 8));

	/* 4. 再撤除 usb2phy_sysrst_com (bit1) 与 usb2phy_portreset (bit3) */
	setbits_le32(fastio + rst_off, BIT(1) | BIT(3));
	udelay(20);
}

static void hsan_upsphy0_init(void __iomem *fastio, void __iomem *fastctrl,
			      void __iomem *ups_pcs)
{
	/* 原厂 hi_upsphy_set_mode(mode=1 USB_HOST) + hi_upsphy_init */
	setbits_le32(fastio + FASTIO_CLK_UPS0, BIT(0) | BIT(1));
	clrbits_le32(fastio + FASTIO_RST_UPS0, BIT(1) | BIT(2));
	udelay(10);
	setbits_le32(fastio + FASTIO_RST_UPS0, BIT(1) | BIT(2));
	udelay(10);

	clrsetbits_le32(fastctrl + 0x504, 0x28, 0x11);
	writel(1, fastctrl + 0x500);
	clrsetbits_le32(ups_pcs + 0x44, 0x3, 0x2);
	clrsetbits_le32(ups_pcs + 0x58, 0xf, 0x1);
	setbits_le32(fastctrl + 0x508, BIT(0));

	/* 脉冲 upsphy 主复位（bit0，原厂延时 200 us） */
	clrbits_le32(fastio + FASTIO_RST_UPS0, BIT(0));
	udelay(200);
	setbits_le32(fastio + FASTIO_RST_UPS0, BIT(0));
	udelay(50);
}

static void hsan_usb_power_on(struct xhci_hsan_priv *priv)
{
	if (priv->is_usb3) {
		if (priv->fastctrl && priv->ups_pcs)
			hsan_upsphy0_init(priv->fastio, priv->fastctrl, priv->ups_pcs);
		hsan_usb2phy_init(priv->fastio, priv->u2phy_base,
				  FASTIO_CLK_USB3, FASTIO_RST_USB3);
		setbits_le32(priv->fastio + FASTIO_CLK_USB3,
			     BIT(5) | BIT(7) | BIT(8) | BIT(9) | BIT(10) | BIT(11));
		udelay(200);
		setbits_le32(priv->fastio + FASTIO_RST_USB3, BIT(7) | BIT(9));
		udelay(20);
		writel(USB_CTRL_MISC_VAL, priv->ctrl_base + 0x08);
	} else {
		hsan_usb2phy_init(priv->fastio, priv->u2phy_base,
				  FASTIO_CLK_USB2, FASTIO_RST_USB2);
		setbits_le32(priv->fastio + FASTIO_CLK_USB2, BIT(4) | BIT(5) | BIT(6));
		udelay(200);
		setbits_le32(priv->fastio + FASTIO_RST_USB2, BIT(4) | BIT(6));
		udelay(20);
		writel(USB_CTRL_MISC_VAL, priv->ctrl_base + 0x08);
	}
}

static void hsan_usb_power_off(struct xhci_hsan_priv *priv)
{
	if (priv->is_usb3) {
		clrbits_le32(priv->fastio + FASTIO_RST_USB3, BIT(7) | BIT(9));
		(void)readl(priv->fastio + FASTIO_RST_USB3);
	} else {
		clrbits_le32(priv->fastio + FASTIO_RST_USB2, BIT(4) | BIT(6));
		(void)readl(priv->fastio + FASTIO_RST_USB2);
	}
	dsb();
	udelay(20);
}

static void __iomem *hsan_usb_map_name(struct udevice *dev, const char *name)
{
	fdt_addr_t addr = dev_read_addr_name(dev, name);

	return (addr == FDT_ADDR_T_NONE) ? NULL : (void __iomem *)(uintptr_t)addr;
}

static int xhci_hsan_probe(struct udevice *dev)
{
	struct xhci_hsan_priv *priv = dev_get_priv(dev);
	struct xhci_hccr *hccr;
	struct xhci_hcor *hcor;
	struct dwc3 *dwc3_reg;
	u32 reg;
	int ret;

	priv->xhci_base = hsan_usb_map_name(dev, "xhci");
	priv->ctrl_base = hsan_usb_map_name(dev, "ctrl");
	priv->u2phy_base = hsan_usb_map_name(dev, "u2phy");
	priv->fastio = hsan_usb_map_name(dev, "fastio");
	priv->fastctrl = hsan_usb_map_name(dev, "fastctrl");
	priv->ups_pcs = hsan_usb_map_name(dev, "ups_pcs");
	priv->is_usb3 = dev_read_bool(dev, "hsan,usb3");

	if (!priv->xhci_base || !priv->ctrl_base || !priv->u2phy_base || !priv->fastio)
		return -EINVAL;

	hsan_usb_power_on(priv);

	hccr = (struct xhci_hccr *)priv->xhci_base;
	hcor = (struct xhci_hcor *)((uintptr_t)hccr +
				    HC_LENGTH(xhci_readl(&hccr->cr_capbase)));
	dwc3_reg = (struct dwc3 *)((u8 *)priv->xhci_base + DWC3_REG_OFFSET);

	ret = dwc3_core_init(dwc3_reg);
	if (ret) {
		dev_err(dev, "dwc3_core_init failed: %d\n", ret);
		hsan_usb_power_off(priv);
		return ret;
	}

	/* 对照原厂 DTB：snps,dis-u2-freeclk-exists-quirk */
	reg = readl(&dwc3_reg->g_usb2phycfg[0]);
	reg &= ~DWC3_GUSB2PHYCFG_U2_FREECLK_EXISTS;
	writel(reg, &dwc3_reg->g_usb2phycfg[0]);

	dwc3_set_mode(dwc3_reg, DWC3_GCTL_PRTCAP_HOST);

	ret = xhci_register(dev, hccr, hcor);
	if (ret) {
		hsan_usb_power_off(priv);
		return ret;
	}
	return 0;
}

static int xhci_hsan_remove(struct udevice *dev)
{
	struct xhci_hsan_priv *priv = dev_get_priv(dev);
	struct xhci_hccr *hccr = (struct xhci_hccr *)priv->xhci_base;
	struct xhci_hcor *hcor = (struct xhci_hcor *)((uintptr_t)hccr +
				    HC_LENGTH(xhci_readl(&hccr->cr_capbase)));
	u32 sts = 0;
	int i, ret = 0;

	/* 先显式停运 xHCI 并等待 HCH 置位（最多 50 ms）；未停则先硬件复位阻断 DMA 再仅释放环内存，避免对已复位控制器再跑 xhci_reset */
	xhci_writel(&hcor->or_usbcmd, xhci_readl(&hcor->or_usbcmd) & ~CMD_RUN);
	for (i = 0; i < 500; i++) {
		sts = xhci_readl(&hcor->or_usbsts);
		if (sts & STS_HALT)
			break;
		udelay(100);
	}
	if (sts & STS_HALT) {
		ret = xhci_deregister(dev);
		hsan_usb_power_off(priv);
	} else {
		/* 在置位 APB 复位前缓存 cr_hcsparams2，避免 xhci_cleanup 释放 scratchpad 时再读已复位控制器 */
		struct xhci_hccr cached_hccr;

		memset(&cached_hccr, 0, sizeof(cached_hccr));
		cached_hccr.cr_hcsparams2 = xhci_readl(&hccr->cr_hcsparams2);
		hsan_usb_power_off(priv);
		priv->ctrl.hccr = &cached_hccr;
		xhci_cleanup(&priv->ctrl);
		priv->ctrl.hccr = NULL;
	}
	return ret;
}

static const struct udevice_id xhci_hsan_ids[] = {
	{ .compatible = "hsan,tiangong0-xhci" },
	{ }
};

U_BOOT_DRIVER(xhci_hsan) = {
	.name		= "xhci-hsan",
	.id		= UCLASS_USB,
	.of_match	= xhci_hsan_ids,
	.probe		= xhci_hsan_probe,
	.remove		= xhci_hsan_remove,
	.ops		= &xhci_usb_ops,
	.priv_auto	= sizeof(struct xhci_hsan_priv),
	.flags		= DM_FLAG_ALLOC_PRIV_DMA | DM_FLAG_OS_PREPARE,
};
