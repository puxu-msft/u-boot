// SPDX-License-Identifier: GPL-2.0+
/*
 * 海思 HSAN Tiangong0 FMC（0x102a0000）SPI-NAND 只读 MTD 驱动。
 *
 * 寄存器与 DMA 页读/OOB 读序列逐项对照 TEWA-7500V 原厂 U-Boot 2022.07（uboota.bin
 * 0x80137a20–0x80138e00、GD5F2GM7UEYIGR 表项 0x80157360）及实机 0x102a0000 寄存器快照：
 * - FMC_CFG (+0x00) = 0x00001843（SPI-NAND 模式、8-bit 硬件 ECC、2048 B 页）
 * - FMC_OP_CFG (+0x30) = (cs << 11) | (if_type << 7) | (dummy << 4) | mem_if（GD5F2GM7UEYIGR Quad 0x6B: 0x0991）
 * - FMC_DMA_CTRL (+0x68) = (0x6b << 16) | 0x01（整页+OOB 硬件 ECC 读）或 | 0x11（仅 OOB 读判坏块）
 * - 不可纠正 ECC 中断位：+0x18 & 0x38，清除写 +0x20 = 0x38
 * - 写入/擦除全部返回 -EROFS（U-Boot 侧硬只读红线保护，写闪存一律留在受控主机/Linux 工具）
 */

#include <dm.h>
#include <log.h>
#include <malloc.h>
#include <mtd.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/iopoll.h>
#include <linux/mtd/mtd.h>
#include <linux/string.h>

#define FMC_CFG			0x00
#define FMC_GLOBAL_CFG		0x04
#define FMC_TIMING_CFG		0x0c
#define FMC_INT			0x18
#define FMC_INT_EN		0x1c
#define FMC_INT_CLR		0x20
#define FMC_CMD			0x24
#define FMC_ADDRH		0x28
#define FMC_ADDRL		0x2c
#define FMC_OP_CFG		0x30
#define FMC_DATA_NUM		0x38
#define FMC_OP			0x3c
#define FMC_DMA_SADDR_D0	0x4c
#define FMC_DMA_SADDR_OOB	0x5c
#define FMC_DMA_CTRL		0x68

#define FMC_ECC_ERR_MASK	0x38U
#define FMC_CFG_ECC_MASK	(0x7U << 5)
#define FMC_CFG_ECC_8BIT	(0x2U << 5)
#define FMC_CFG_PAGESZ_2K	(0x3U << 11)
#define FMC_CFG_SPI_NAND	BIT(0)

#define FMC_PAGE_SIZE		2048U
#define FMC_OOB_SIZE		128U
#define FMC_ERASE_SIZE		0x20000U	/* 128 KiB */
#define FMC_CHIP_SIZE		0x10000000ULL	/* 256 MiB */

/* GD5F2GM7UEYIGR Quad Out Read 0x6B（原厂 0x80157360） */
#define FMC_SPINAND_READ_CMD	0x6bU
#define FMC_SPINAND_IF_QUAD	3U
#define FMC_SPINAND_DUMMY	1U
#define FMC_SPINAND_MEM_IF	1U

struct hsan_fmc_priv {
	void __iomem *regs;
	void __iomem *sram;
	u8 *page_buf;
	u8 *oob_buf;
	u32 cs;
	u32 read_op_cfg;
	u8 id[2];
};

static int hsan_fmc_wait_done(struct hsan_fmc_priv *priv, u32 reg)
{
	u32 val;

	return readl_poll_timeout(priv->regs + reg, val, !(val & BIT(0)), 200000);
}

static int hsan_fmc_read_id(struct hsan_fmc_priv *priv, u8 id[2])
{
	u32 saved_cfg = readl(priv->regs + FMC_CFG);
	int ret;

	/* 读 ID 前临时清零硬件 ECC 位（原厂 0x801381f0） */
	writel(saved_cfg & ~FMC_CFG_ECC_MASK, priv->regs + FMC_CFG);
	writel(0x9f, priv->regs + FMC_CMD);
	writel(2, priv->regs + FMC_DATA_NUM);
	writel((priv->cs << 11) | 0x10, priv->regs + FMC_OP_CFG);
	writel(0, priv->regs + FMC_ADDRL);
	writel(0xc5, priv->regs + FMC_OP);
	ret = hsan_fmc_wait_done(priv, FMC_OP);
	if (!ret) {
		u32 w = readl(priv->sram);

		id[0] = w & 0xff;
		id[1] = (w >> 8) & 0xff;
	}
	writel(saved_cfg, priv->regs + FMC_CFG);
	return ret;
}

static int hsan_fmc_feature_op(struct hsan_fmc_priv *priv, u8 addr, bool write, u8 *val)
{
	u32 saved_cfg = readl(priv->regs + FMC_CFG);
	u32 saved_glb = readl(priv->regs + FMC_GLOBAL_CFG);
	int ret;

	/* 对照原厂 0x80138fb4/0x80139090：OP_CFG=(cs<<11)|0x10（1 字节地址），写 0xe1、读 0xc5 */
	writel(saved_cfg & ~FMC_CFG_ECC_MASK, priv->regs + FMC_CFG);
	if (write)
		writel(saved_glb & ~BIT(6), priv->regs + FMC_GLOBAL_CFG);
	writel(write ? 0x1f : 0x0f, priv->regs + FMC_CMD);
	writel(addr, priv->regs + FMC_ADDRL);
	writel(1, priv->regs + FMC_DATA_NUM);
	writel((priv->cs << 11) | 0x10, priv->regs + FMC_OP_CFG);
	if (write) {
		writeb(*val, priv->sram);
		dsb();
		writel(0xe1, priv->regs + FMC_OP);
	} else {
		writel(0xc5, priv->regs + FMC_OP);
	}
	ret = hsan_fmc_wait_done(priv, FMC_OP);
	if (!ret && !write)
		*val = readb(priv->sram);
	if (write)
		writel(saved_glb, priv->regs + FMC_GLOBAL_CFG);
	writel(saved_cfg, priv->regs + FMC_CFG);
	return ret;
}

static int hsan_fmc_dma_read(struct hsan_fmc_priv *priv, u32 page, bool oob_only)
{
	u32 ctrl, irq;
	int ret;

	writel(FMC_ECC_ERR_MASK, priv->regs + FMC_INT_CLR);
	setbits_le32(priv->regs + FMC_INT_EN, FMC_ECC_ERR_MASK);

	writel(page >> 16, priv->regs + FMC_ADDRH);
	writel(page << 16, priv->regs + FMC_ADDRL);
	writel((u32)(uintptr_t)priv->page_buf, priv->regs + FMC_DMA_SADDR_D0);
	writel((u32)(uintptr_t)priv->oob_buf, priv->regs + FMC_DMA_SADDR_OOB);
	writel(priv->read_op_cfg, priv->regs + FMC_OP_CFG);
	dsb();

	ctrl = (FMC_SPINAND_READ_CMD << 16) | (oob_only ? 0x11U : 0x01U);
	writel(ctrl, priv->regs + FMC_DMA_CTRL);
	ret = hsan_fmc_wait_done(priv, FMC_DMA_CTRL);

	irq = readl(priv->regs + FMC_INT) & FMC_ECC_ERR_MASK;
	clrbits_le32(priv->regs + FMC_INT_EN, FMC_ECC_ERR_MASK);
	writel(FMC_ECC_ERR_MASK, priv->regs + FMC_INT_CLR);

	if (ret)
		return -ETIMEDOUT;
	if (!oob_only && irq)
		return -EBADMSG;
	dsb();
	return 0;
}

static int hsan_fmc_block_isbad(struct mtd_info *mtd, loff_t ofs)
{
	struct hsan_fmc_priv *priv = dev_get_priv(mtd->dev);
	u32 page;
	int ret;

	if (ofs < 0 || (u64)ofs >= mtd->size)
		return -EINVAL;
	page = (u32)(((u64)ofs & ~((u64)FMC_ERASE_SIZE - 1)) / FMC_PAGE_SIZE);
	ret = hsan_fmc_dma_read(priv, page, true);
	if (ret)
		return ret;
	return priv->oob_buf[0] != 0xff;
}

static int hsan_fmc_read(struct mtd_info *mtd, loff_t from, size_t len,
			 size_t *retlen, u_char *buf)
{
	struct hsan_fmc_priv *priv = dev_get_priv(mtd->dev);
	size_t done = 0;

	*retlen = 0;
	if (from < 0 || (u64)from + len > mtd->size)
		return -EINVAL;

	while (done < len) {
		u64 pos = (u64)from + done;
		u32 page = (u32)(pos / FMC_PAGE_SIZE);
		u32 col = (u32)(pos % FMC_PAGE_SIZE);
		size_t chunk = min_t(size_t, len - done, FMC_PAGE_SIZE - col);
		int ret;

		ret = hsan_fmc_dma_read(priv, page, false);
		if (ret) {
			*retlen = done;
			return ret;
		}
		memcpy(buf + done, priv->page_buf + col, chunk);
		done += chunk;
	}
	*retlen = done;
	return 0;
}

static int hsan_fmc_read_oob(struct mtd_info *mtd, loff_t from,
			     struct mtd_oob_ops *ops)
{
	struct hsan_fmc_priv *priv = dev_get_priv(mtd->dev);
	int ret;

	ops->retlen = 0;
	ops->oobretlen = 0;
	/* 本驱动当前仅支持硬件 8-bit ECC 模式与单页 OOB 读，明确拒绝 RAW 或多页/偏置 OOB 以防误判 */
	if (ops->mode == MTD_OPS_RAW || ops->ooboffs != 0 || ops->ooblen > FMC_OOB_SIZE)
		return -EOPNOTSUPP;
	if (ops->datbuf && ops->len) {
		ret = hsan_fmc_read(mtd, from, ops->len, &ops->retlen, ops->datbuf);
		if (ret)
			return ret;
	}
	if (ops->oobbuf && ops->ooblen) {
		u32 page = (u32)((u64)from / FMC_PAGE_SIZE);

		ret = hsan_fmc_dma_read(priv, page, !ops->datbuf);
		if (ret)
			return ret;
		memcpy(ops->oobbuf, priv->oob_buf, ops->ooblen);
		ops->oobretlen = ops->ooblen;
	}
	return 0;
}

static int hsan_fmc_ro_write(struct mtd_info *mtd, loff_t to, size_t len,
			     size_t *retlen, const u_char *buf)
{
	*retlen = 0;
	dev_err(mtd->dev, "hsan-fmc: U-Boot MTD 为只读红线保护，拒绝写入 0x%llx\n", to);
	return -EROFS;
}

static int hsan_fmc_ro_write_oob(struct mtd_info *mtd, loff_t to,
				 struct mtd_oob_ops *ops)
{
	ops->retlen = 0;
	ops->oobretlen = 0;
	dev_err(mtd->dev, "hsan-fmc: U-Boot MTD 为只读红线保护，拒绝 OOB 写入 0x%llx\n", to);
	return -EROFS;
}

static int hsan_fmc_ro_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	dev_err(mtd->dev, "hsan-fmc: U-Boot MTD 为只读红线保护，拒绝擦除 0x%llx\n", instr->addr);
	return -EROFS;
}

static int hsan_fmc_probe(struct udevice *dev)
{
	struct hsan_fmc_priv *priv = dev_get_priv(dev);
	struct mtd_info *mtd = dev_get_uclass_priv(dev);
	fdt_addr_t reg_addr, sram_addr;
	u32 cfg;
	int ret;

	reg_addr = dev_read_addr_index(dev, 0);
	sram_addr = dev_read_addr_index(dev, 1);
	if (reg_addr == FDT_ADDR_T_NONE || sram_addr == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->regs = (void __iomem *)(uintptr_t)reg_addr;
	priv->sram = (void __iomem *)(uintptr_t)sram_addr;
	priv->cs = dev_read_u32_default(dev, "spi_cs", 1) & 0x3;
	priv->read_op_cfg = (priv->cs << 11) | (FMC_SPINAND_IF_QUAD << 7) |
			    (FMC_SPINAND_DUMMY << 4) | FMC_SPINAND_MEM_IF;

	priv->page_buf = (u8 *)(uintptr_t)noncached_alloc(FMC_PAGE_SIZE, 64);
	priv->oob_buf = (u8 *)(uintptr_t)noncached_alloc(FMC_OOB_SIZE, 64);
	if (!priv->page_buf || !priv->oob_buf)
		return -ENOMEM;

	/* 确保处于 SPI-NAND + 2K 页 + 8-bit 硬件 ECC 模式 */
	cfg = readl(priv->regs + FMC_CFG);
	cfg = (cfg & ~FMC_CFG_ECC_MASK) | FMC_CFG_ECC_8BIT | FMC_CFG_PAGESZ_2K | FMC_CFG_SPI_NAND;
	writel(cfg, priv->regs + FMC_CFG);

	ret = hsan_fmc_read_id(priv, priv->id);
	if (ret) {
		dev_err(dev, "FMC read ID failed: %d\n", ret);
		return ret;
	}
	if (priv->id[0] != 0xc8 || priv->id[1] != 0x92) {
		dev_err(dev, "unexpected SPI-NAND ID: 0x%02x 0x%02x (expect 0xc8 0x92)\n",
			priv->id[0], priv->id[1]);
		return -ENODEV;
	}

	/* 冷启动建立并读回 GD5F2GM7UEYIGR 易失配置寄存器 0xB0（QE=1, 片上 ECC=0） */
	{
		u8 feat = 0, want = 0;

		ret = hsan_fmc_feature_op(priv, 0xb0, false, &feat);
		if (ret) {
			dev_err(dev, "GET_FEATURE(0xB0) failed: %d\n", ret);
			return ret;
		}
		want = (feat & ~0x10U) | 0x01U;
		if (feat != want) {
			ret = hsan_fmc_feature_op(priv, 0xb0, true, &want);
			if (ret)
				return ret;
			ret = hsan_fmc_feature_op(priv, 0xb0, false, &feat);
			if (ret || feat != want) {
				dev_err(dev, "feature 0xB0 verify failed: got 0x%02x want 0x%02x\n",
					feat, want);
				return -EIO;
			}
		}
	}

	mtd->dev = dev;
	mtd->name = "spi-nand0";
	mtd->type = MTD_NANDFLASH;
	mtd->flags = MTD_CAP_ROM;
	mtd->size = FMC_CHIP_SIZE;
	mtd->erasesize = FMC_ERASE_SIZE;
	mtd->writesize = FMC_PAGE_SIZE;
	mtd->writebufsize = FMC_PAGE_SIZE;
	mtd->oobsize = FMC_OOB_SIZE;
	mtd->oobavail = 32;
	mtd->ecc_strength = 8;
	mtd->ecc_step_size = 1024;
	mtd->bitflip_threshold = 6;
	mtd->_read = hsan_fmc_read;
	mtd->_read_oob = hsan_fmc_read_oob;
	mtd->_write = hsan_fmc_ro_write;
	mtd->_write_oob = hsan_fmc_ro_write_oob;
	mtd->_erase = hsan_fmc_ro_erase;
	mtd->_block_isbad = hsan_fmc_block_isbad;

	ret = add_mtd_device(mtd);
	if (ret)
		return ret;

	dev_info(dev, "GD5F2GM7UEYIGR (ID 0x%02x/0x%02x, 256 MiB, CS%u, 8-bit HW ECC, RO)\n",
		 priv->id[0], priv->id[1], priv->cs);
	return 0;
}

static const struct udevice_id hsan_fmc_ids[] = {
	{ .compatible = "hsan,tiangong0-fmc" },
	{ }
};

U_BOOT_DRIVER(hsan_fmc) = {
	.name		= "hsan-fmc",
	.id		= UCLASS_MTD,
	.of_match	= hsan_fmc_ids,
	.probe		= hsan_fmc_probe,
	.priv_auto	= sizeof(struct hsan_fmc_priv),
};
