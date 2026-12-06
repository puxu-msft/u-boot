// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson6 / Meson8 / Meson8b SDIO/MMC 控制器 DM 驱动
 * 寄存器位域与命令序列核对自 Linux drivers/mmc/host/meson-mx-sdio.c。
 */

#include <bouncebuf.h>
#include <clk.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <dm/lists.h>
#include <errno.h>
#include <malloc.h>
#include <mmc.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/iopoll.h>

#define MESON_MX_SDIO_ARGU				0x00
#define MESON_MX_SDIO_SEND				0x04
#define   SEND_CMD_INDEX_MASK				GENMASK(7, 0)
#define   SEND_CMD_RESP_BITS_MASK			GENMASK(15, 8)
#define   SEND_RESP_WITHOUT_CRC7			BIT(16)
#define   SEND_RESP_HAS_DATA				BIT(17)
#define   SEND_RESP_CRC7_FROM_8				BIT(18)
#define   SEND_CHECK_DAT0_BUSY				BIT(19)
#define   SEND_DATA					BIT(20)
#define   SEND_REPEAT_PKG_MASK				GENMASK(31, 24)

#define MESON_MX_SDIO_CONF				0x08
#define   CONF_CMD_CLK_DIV_MASK				GENMASK(9, 0)
#define   CONF_CMD_ARG_BITS_MASK			GENMASK(17, 12)
#define   CONF_BUS_WIDTH				BIT(20)
#define   CONF_M_ENDIAN_MASK				GENMASK(22, 21)
#define   CONF_WRITE_NWR_MASK				GENMASK(28, 23)
#define   CONF_WRITE_CRC_OK_MASK			GENMASK(31, 29)

#define MESON_MX_SDIO_IRQS				0x0c
#define   IRQS_CMD_BUSY					BIT(4)
#define   IRQS_RESP_CRC7_OK				BIT(5)
#define   IRQS_DATA_READ_CRC16_OK			BIT(6)
#define   IRQS_DATA_WRITE_CRC16_OK			BIT(7)
#define   IRQS_CMD_INT					BIT(9)

#define MESON_MX_SDIO_IRQC				0x10
#define   IRQC_SOFT_RESET				BIT(15)

#define MESON_MX_SDIO_MULT				0x14
#define   MULT_PORT_SEL_MASK				GENMASK(1, 0)
#define   MULT_WR_RD_OUT_INDEX				BIT(8)
#define   MULT_RESP_READ_IDX_MASK			GENMASK(15, 12)

#define MESON_MX_SDIO_ADDR				0x18
#define MESON_MX_SDIO_EXT				0x1c
#define   EXT_DATA_RW_NUM_MASK				GENMASK(29, 16)

#define MESON_MX_SDIO_RESP_CRC16_BITS			15
#define MESON_MX_SDIO_CMD_TIMEOUT_US			1000000

struct meson_mx_sdio_plat {
	struct mmc_config cfg;
	struct mmc mmc;
	void __iomem *base;
	ulong src_clk_rate;
	u32 slot_id;
};

static void meson_mx_sdio_soft_reset(void __iomem *base)
{
	writel(IRQC_SOFT_RESET, base + MESON_MX_SDIO_IRQC);
	udelay(2);
}

static int meson_mx_sdio_set_ios(struct udevice *dev)
{
	struct meson_mx_sdio_plat *plat = dev_get_plat(dev);
	struct mmc *mmc = &plat->mmc;
	u32 conf, div;
	ulong target = mmc->clock ? mmc->clock : 400000;

	conf = readl(plat->base + MESON_MX_SDIO_CONF);
	if (mmc->bus_width == 4)
		conf |= CONF_BUS_WIDTH;
	else
		conf &= ~CONF_BUS_WIDTH;

	/* 硬件公式：sdio_clk = src_clk / (2 * (div + 1)) */
	div = DIV_ROUND_UP(plat->src_clk_rate, target * 2);
	if (div > 0)
		div -= 1;
	if (div > CONF_CMD_CLK_DIV_MASK)
		div = CONF_CMD_CLK_DIV_MASK;

	conf = (conf & ~CONF_CMD_CLK_DIV_MASK) | FIELD_PREP(CONF_CMD_CLK_DIV_MASK, div);
	writel(conf, plat->base + MESON_MX_SDIO_CONF);
	return 0;
}

static int meson_mx_sdio_send_stop(struct meson_mx_sdio_plat *plat)
{
	u32 send = FIELD_PREP(SEND_CMD_INDEX_MASK, 0x40 | MMC_CMD_STOP_TRANSMISSION) |
		   FIELD_PREP(SEND_CMD_RESP_BITS_MASK, 45) |
		   SEND_CHECK_DAT0_BUSY;
	u32 mult, irqs;

	mult = readl(plat->base + MESON_MX_SDIO_MULT);
	mult = (mult & ~MULT_PORT_SEL_MASK) | FIELD_PREP(MULT_PORT_SEL_MASK, plat->slot_id) | BIT(31);
	writel(mult, plat->base + MESON_MX_SDIO_MULT);

	writel(IRQS_CMD_INT, plat->base + MESON_MX_SDIO_IRQS);
	writel(0, plat->base + MESON_MX_SDIO_ARGU);
	writel(0, plat->base + MESON_MX_SDIO_EXT);
	writel(send, plat->base + MESON_MX_SDIO_SEND);

	int ret;

	ret = readl_poll_timeout(plat->base + MESON_MX_SDIO_IRQS, irqs,
				 (irqs & IRQS_CMD_INT) && !(irqs & IRQS_CMD_BUSY),
				 MESON_MX_SDIO_CMD_TIMEOUT_US);
	writel(IRQS_CMD_INT, plat->base + MESON_MX_SDIO_IRQS);
	if (ret) {
		setbits_le32(plat->base + MESON_MX_SDIO_IRQC, IRQC_SOFT_RESET);
		udelay(2);
		writel(IRQS_CMD_INT | BIT(8), plat->base + MESON_MX_SDIO_IRQS);
	}
	return ret;
}

static int meson_mx_sdio_send_cmd(struct udevice *dev, struct mmc_cmd *cmd,
				  struct mmc_data *data)
{
	struct meson_mx_sdio_plat *plat = dev_get_plat(dev);
	struct mmc *mmc = &plat->mmc;
	struct bounce_buffer bb;
	u32 send = 0, ext = 0, mult, irqs;
	int ret = 0;

	if (cmd->resp_type & MMC_RSP_136) {
		send |= FIELD_PREP(SEND_CMD_RESP_BITS_MASK, 133);
		send |= SEND_RESP_CRC7_FROM_8;
	} else if (cmd->resp_type & MMC_RSP_PRESENT) {
		send |= FIELD_PREP(SEND_CMD_RESP_BITS_MASK, 45);
	}

	if (!(cmd->resp_type & MMC_RSP_CRC))
		send |= SEND_RESP_WITHOUT_CRC7;

	if (cmd->resp_type & MMC_RSP_BUSY)
		send |= SEND_CHECK_DAT0_BUSY;

	if (data) {
		size_t bytes = (size_t)data->blocks * data->blocksize;
		u32 pack_size = data->blocksize * 8;
		int bb_flags = (data->flags == MMC_DATA_READ) ? GEN_BB_WRITE : GEN_BB_READ;
		void *buf = (data->flags == MMC_DATA_READ) ? (void *)data->dest : (void *)data->src;

		ret = bounce_buffer_start(&bb, buf, bytes, bb_flags);
		if (ret)
			return ret;

		send |= FIELD_PREP(SEND_REPEAT_PKG_MASK, data->blocks - 1);
		pack_size += (mmc->bus_width == 4) ?
			     (MESON_MX_SDIO_RESP_CRC16_BITS * 4) :
			     MESON_MX_SDIO_RESP_CRC16_BITS;
		ext |= FIELD_PREP(EXT_DATA_RW_NUM_MASK, pack_size);

		if (data->flags == MMC_DATA_WRITE)
			send |= SEND_DATA;
		else
			send |= SEND_RESP_HAS_DATA;

		writel((u32)(uintptr_t)bb.bounce_buffer, plat->base + MESON_MX_SDIO_ADDR);
	}

	send |= FIELD_PREP(SEND_CMD_INDEX_MASK, 0x40 | cmd->cmdidx);

	mult = readl(plat->base + MESON_MX_SDIO_MULT);
	mult = (mult & ~MULT_PORT_SEL_MASK) | FIELD_PREP(MULT_PORT_SEL_MASK, plat->slot_id) | BIT(31);
	writel(mult, plat->base + MESON_MX_SDIO_MULT);

	/* 清除残留中断标志后下发命令，并同时等待本次 CMD_INT 置位且 CMD_BUSY 清零 */
	writel(IRQS_CMD_INT, plat->base + MESON_MX_SDIO_IRQS);
	writel(cmd->cmdarg, plat->base + MESON_MX_SDIO_ARGU);
	writel(ext, plat->base + MESON_MX_SDIO_EXT);
	writel(send, plat->base + MESON_MX_SDIO_SEND);

	ret = readl_poll_timeout(plat->base + MESON_MX_SDIO_IRQS, irqs,
				 (irqs & IRQS_CMD_INT) && !(irqs & IRQS_CMD_BUSY),
				 MESON_MX_SDIO_CMD_TIMEOUT_US);
	writel(IRQS_CMD_INT, plat->base + MESON_MX_SDIO_IRQS);

	if (ret) {
		meson_mx_sdio_soft_reset(plat->base);
		ret = -ETIMEDOUT;
		goto out;
	}

	/* 读取命令应答 */
	mult = readl(plat->base + MESON_MX_SDIO_MULT);
	mult &= ~MULT_RESP_READ_IDX_MASK;
	mult |= MULT_WR_RD_OUT_INDEX;
	writel(mult, plat->base + MESON_MX_SDIO_MULT);

	if (cmd->resp_type & MMC_RSP_136) {
		u32 r[4];
		int i;

		for (i = 0; i < 4; i++)
			r[3 - i] = readl(plat->base + MESON_MX_SDIO_ARGU);
		cmd->response[0] = (r[0] << 8) | ((r[1] >> 24) & 0xff);
		cmd->response[1] = (r[1] << 8) | ((r[2] >> 24) & 0xff);
		cmd->response[2] = (r[2] << 8) | ((r[3] >> 24) & 0xff);
		cmd->response[3] = (r[3] << 8);
	} else if (cmd->resp_type & MMC_RSP_PRESENT) {
		cmd->response[0] = readl(plat->base + MESON_MX_SDIO_ARGU);
	}

	/* 响应要求 CRC7 时（无论是否带数据）均核验 RESP_CRC7_OK */
	if ((cmd->resp_type & MMC_RSP_CRC) && !(irqs & IRQS_RESP_CRC7_OK))
		ret = -EILSEQ;

	/* 按读写方向分别校验数据 CRC16 */
	if (!ret && data) {
		u32 want_crc = (data->flags == MMC_DATA_WRITE) ?
			       IRQS_DATA_WRITE_CRC16_OK :
			       IRQS_DATA_READ_CRC16_OK;
		if (!(irqs & want_crc)) {
			meson_mx_sdio_soft_reset(plat->base);
			ret = -EILSEQ;
		}
	}

out:
	/* 多块传输中途失败时主动补发 CMD12 结束卡端传输，保留原始错误码 */
	if (ret && data && data->blocks > 1)
		meson_mx_sdio_send_stop(plat);
	if (data)
		bounce_buffer_stop(&bb);
	return ret;
}

static int meson_mx_sdio_probe(struct udevice *dev)
{
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	struct meson_mx_sdio_plat *plat = dev_get_plat(dev);
	struct mmc_config *cfg = &plat->cfg;
	struct udevice *ctrl = dev_get_parent(dev);
	struct clk core_clk, clkin;
	u32 conf;
	int ret;

	plat->base = dev_read_addr_ptr(ctrl);
	if (!plat->base)
		return -EINVAL;

	ret = dev_read_u32(dev, "reg", &plat->slot_id);
	if (ret || plat->slot_id > 2)
		return -EINVAL;

	if (!clk_get_by_name(ctrl, "core", &core_clk))
		clk_enable(&core_clk);

	if (!clk_get_by_name(ctrl, "clkin", &clkin))
		plat->src_clk_rate = clk_get_rate(&clkin);
	if (!plat->src_clk_rate)
		plat->src_clk_rate = 166666666UL;

	conf = FIELD_PREP(CONF_CMD_ARG_BITS_MASK, 39) |
	       FIELD_PREP(CONF_M_ENDIAN_MASK, 0x3) |
	       FIELD_PREP(CONF_WRITE_NWR_MASK, 0x2) |
	       FIELD_PREP(CONF_WRITE_CRC_OK_MASK, 0x2);
	writel(conf, plat->base + MESON_MX_SDIO_CONF);
	meson_mx_sdio_soft_reset(plat->base);

	cfg->name = dev->name;
	cfg->voltages = MMC_VDD_32_33 | MMC_VDD_33_34 | MMC_VDD_165_195;
	cfg->host_caps = MMC_MODE_4BIT | MMC_MODE_HS | MMC_MODE_HS_52MHz;
	cfg->f_min = 400000;
	cfg->f_max = 50000000;
	cfg->b_max = 255;

	ret = mmc_of_parse(dev, cfg);
	if (ret)
		return ret;

	plat->mmc.priv = plat;
	upriv->mmc = &plat->mmc;
	return 0;
}

static int meson_mx_sdio_slot_bind(struct udevice *dev)
{
	struct meson_mx_sdio_plat *plat = dev_get_plat(dev);

	return mmc_bind(dev, &plat->mmc, &plat->cfg);
}

static const struct dm_mmc_ops meson_mx_sdio_ops = {
	.send_cmd = meson_mx_sdio_send_cmd,
	.set_ios = meson_mx_sdio_set_ios,
};

U_BOOT_DRIVER(meson_mx_sdio_slot) = {
	.name = "meson_mx_sdio_slot",
	.id = UCLASS_MMC,
	.bind = meson_mx_sdio_slot_bind,
	.probe = meson_mx_sdio_probe,
	.ops = &meson_mx_sdio_ops,
	.plat_auto = sizeof(struct meson_mx_sdio_plat),
};

static int meson_mx_sdio_ctrl_bind(struct udevice *dev)
{
	ofnode node;
	int ret;

	dev_for_each_subnode(node, dev) {
		if (!ofnode_is_enabled(node))
			continue;
		if (!ofnode_device_is_compatible(node, "mmc-slot"))
			continue;
		ret = device_bind_driver_to_node(dev, "meson_mx_sdio_slot",
						 ofnode_get_name(node), node, NULL);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct udevice_id meson_mx_sdio_ids[] = {
	{ .compatible = "amlogic,meson8b-sdio" },
	{ .compatible = "amlogic,meson8-sdio" },
	{ .compatible = "amlogic,meson-mx-sdio" },
	{ }
};

U_BOOT_DRIVER(meson_mx_sdio) = {
	.name = "meson_mx_sdio",
	.id = UCLASS_MISC,
	.of_match = meson_mx_sdio_ids,
	.bind = meson_mx_sdio_ctrl_bind,
};
