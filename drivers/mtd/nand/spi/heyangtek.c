// SPDX-License-Identifier: GPL-2.0
/*
 * HeYangTek（合阳半导体，南京扬贺扬）SPI NAND，厂商 ID 0xc9。
 *
 * HYF1GQ4UDACAE 取自主线 Linux 的 drivers/mtd/nand/spi/heyangtek.c（v7.3.6，作者 Andrey Zolotarev / Aleksei Sviridkin，基于 Keenetic kernel-49），照 U-Boot 的写法（.rfree、__UBOOT__ 头文件）移植，内容不改。
 *
 * HYF2GQ4UAACAE（MID 0xc9、DID 0x52，中兴 F7610M 的板载 NAND，256 MiB）是本仓依据数据手册新加的表项，手册：HY SPI 2G Version 2.7（devices/openwrt/zte-f7610m/reference/hyf2gq4-datasheet/，LCSC C7426875）。取值依据：
 *   - 页 2048 B + 备用 128 B、64 页/块、2048 块（手册 p.5 Array Organization；p.6 列地址 0~2175）；
 *   - 坏块最多 40 个（Valid Block Number 最少 2008、最多 2048，手册 p.34）；
 *   - 片上 ECC 14 bit/512 B（手册 p.2 Features、p.33 ECC Protection 表：页 2048 B、备用 128 B、ECC 能力 14 bit，每 512 B 一个扇区，共 4 扇区，每扇区 meta 数据 8 B、ECC 数据 24 B，meta 的第 1~4 字节不受 ECC 保护）；
 *   - 读 ID：9Fh 加一个地址字节 00h，返回 MID、DID（手册 p.12）→ SPINAND_READID_METHOD_OPCODE_ADDR；
 *   - 读缓存 03h/0Bh（x1）、3Bh（x2）、6Bh（x4）、BBh（双线 IO）、EBh（四线 IO），写缓存 02h/32h，四线需要特性寄存器 B0h 的 QE 位（手册 p.9、p.11）→ SPINAND_HAS_QE_BIT；
 *   - 坏块标记：每块第一页备用区第一个“字”，为 0 即坏块（手册 p.34）。
 *
 * 与别处资料的出入（取舍与依据，未决项在 README 的“缺口与路线图”）：
 *   - 原厂 Linux 4.1.25 的 NAND 层报 OOB 64 B、ecc strength 14（captures/20261127-bootrom-probe/dmesg.txt 第 195–202 行）；同一段打印里的 “ECC capbility is 8 bits” 不是芯片配置：它是 spifcnand_nand_int 里 printk 的立即数（0xffffffc00037523c 的 mov w5,#0x8，格式串紧挨 “Spectra: Failed to register MTD”），Denali 驱动沿用下来的打印，不作依据。MediaTek 的 U-Boot 表（package/boot/uboot-mediatek）把 0xc9/0x52 记成 2K+128；Airoha ECNT 的 TF-A 表取 2K+128、ECC 8 bit/512 B。本表取数据手册：备用区 128 B、ECC 14 bit/512 B（与原厂内核打印的 strength 14 一致）。
 *   - 原厂内核只暴露 64 B OOB、没有 ECC 校验字节，与手册的 128 B 布局不能直接对上：这里的备用区布局按手册表 p.33（每 32 B 一个扇区段：meta 8 B + ECC 24 B），没有在真机上读回核对，是首要验证项（先用 ECC_EN=0 读一页的完整 128 B 与带 ECC 的读取比对）。
 *   - 读取数据区靠片上 ECC（上电后 ECC_EN 缺省为 1），备用区布局只影响 OOB 的使用方（JFFS2 cleanmarker、nand read.oob），不影响 UBI 与按页读写主数据区。
 *   - 待查：原厂 Linux 的初始化（_flash_init_cfg 0xffffffc000373980，对 MID 0xc9 走 0xffffffc000373a10 的分支）把特性寄存器 B0h 写成 0x18，即 ECC_EN（bit4）加 bit3；bit3 在数据手册里是 Reserved，用途未知。本表没有写它（U-Boot 的核心只动 ECC_EN 与 QE 位），上机后读 B0h 核对原厂留下的值。
 *   - 写页命令：HYF2GQ4UAACAE 的“更新缓存”用 02h/32h（带复位），不用 84h/34h，依据见 hyf2gq4_update_cache_variants 的注释；真机上的 mtd write 没有验过，在验过之前不要用。
 */

#ifndef __UBOOT__
#include <linux/device.h>
#include <linux/kernel.h>
#endif
#include <linux/mtd/spinand.h>

#define SPINAND_MFR_HEYANGTEK			0xc9

/* ECCS1:ECCS0 = 11b：已纠正，位翻转数达到 ECC 上限（手册 p.31）；01b 为已纠正且低于刷新阈值 */
#define HYF_STATUS_ECC_LIMIT_BITFLIPS		(3 << 4)

static SPINAND_OP_VARIANTS(read_cache_variants,
		SPINAND_PAGE_READ_FROM_CACHE_1S_4S_4S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_1S_1S_4S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_1S_2S_2S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_1S_1S_2S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_FAST_1S_1S_1S_OP(0, 1, NULL, 0, 0),
		SPINAND_PAGE_READ_FROM_CACHE_1S_1S_1S_OP(0, 1, NULL, 0, 0));

static SPINAND_OP_VARIANTS(write_cache_variants,
		SPINAND_PROG_LOAD_1S_1S_4S_OP(true, 0, NULL, 0),
		SPINAND_PROG_LOAD_1S_1S_1S_OP(true, 0, NULL, 0));

static SPINAND_OP_VARIANTS(update_cache_variants,
		SPINAND_PROG_LOAD_1S_1S_4S_OP(false, 0, NULL, 0),
		SPINAND_PROG_LOAD_1S_1S_1S_OP(false, 0, NULL, 0));

/* HYF2GQ4UAACAE 写页的装载命令用 02h/32h（reset=true），不用 84h/34h：spi-nand 核心写页走“更新缓存”这一组（core.c 的 spinand_create_dirmap 用 update_cache 建写映射），而数据手册命令表（p.8 注 1）限定 84h/C4h/34h/72h 只用于内部数据搬移；原厂 Linux 的 nand_page_load（0xffffffc0003755e0）用命令表序号 0x19 = 0x02，84h 在序号 0x0f，只给搬移用。核心每次写页都整页（数据区加备用区）从列 0 写满，02h 先把缓存复位成 0xff 再装载，语义与 84h 等价；84h 在非搬移场合可能被忽略，随后的编程执行会把缓存里的陈旧数据编进页（静默写坏）。HYF1GQ4UDACAE 是 GD 兼容的另一颗 die，主线 Linux 用 84h 能工作，不外推到这一颗。 */
static SPINAND_OP_VARIANTS(hyf2gq4_update_cache_variants,
		SPINAND_PROG_LOAD_1S_1S_4S_OP(true, 0, NULL, 0),
		SPINAND_PROG_LOAD_1S_1S_1S_OP(true, 0, NULL, 0));

/* HYF1GQ4UDACAE 与 GD5F1GQ4 兼容：备用区每 16 B 一段，片上 ECC 校验占每段的第 8..15 字节，坏块标记在第 0 字节，其余当空闲（布局取自 gd5fxgq4xa） */
static int hyf1gq4_ooblayout_ecc(struct mtd_info *mtd, int section,
				 struct mtd_oob_region *region)
{
	if (section > 3)
		return -ERANGE;

	region->offset = (16 * section) + 8;
	region->length = 8;

	return 0;
}

static int hyf1gq4_ooblayout_free(struct mtd_info *mtd, int section,
				  struct mtd_oob_region *region)
{
	if (section > 3)
		return -ERANGE;

	if (section) {
		region->offset = 16 * section;
		region->length = 8;
	} else {
		/* 第 0 段留一个字节给坏块标记 */
		region->offset = 1;
		region->length = 7;
	}

	return 0;
}

static const struct mtd_ooblayout_ops hyf1gq4_ooblayout = {
	.ecc = hyf1gq4_ooblayout_ecc,
	.rfree = hyf1gq4_ooblayout_free,
};

/* HYF2GQ4UAACAE：备用区 128 B 分 4 段，每段 32 B = meta 8 B + ECC 24 B（手册 p.33），meta 的第 1~4 字节不受 ECC 保护，坏块标记占第 0 段 meta 的开头；U-Boot 读坏块标记是前两个字节，空闲区从第 2 字节起 */
#define HYF2GQ4_OOB_SECTIONS		4
#define HYF2GQ4_OOB_SECTION_SIZE	32
#define HYF2GQ4_OOB_META_SIZE		8
#define HYF2GQ4_OOB_BBM_SIZE		2

static int hyf2gq4_ooblayout_ecc(struct mtd_info *mtd, int section,
				 struct mtd_oob_region *region)
{
	if (section >= HYF2GQ4_OOB_SECTIONS)
		return -ERANGE;

	region->offset = section * HYF2GQ4_OOB_SECTION_SIZE + HYF2GQ4_OOB_META_SIZE;
	region->length = HYF2GQ4_OOB_SECTION_SIZE - HYF2GQ4_OOB_META_SIZE;

	return 0;
}

static int hyf2gq4_ooblayout_free(struct mtd_info *mtd, int section,
				  struct mtd_oob_region *region)
{
	if (section >= HYF2GQ4_OOB_SECTIONS)
		return -ERANGE;

	if (section) {
		region->offset = section * HYF2GQ4_OOB_SECTION_SIZE;
		region->length = HYF2GQ4_OOB_META_SIZE;
	} else {
		region->offset = HYF2GQ4_OOB_BBM_SIZE;
		region->length = HYF2GQ4_OOB_META_SIZE - HYF2GQ4_OOB_BBM_SIZE;
	}

	return 0;
}

static const struct mtd_ooblayout_ops hyf2gq4_ooblayout = {
	.ecc = hyf2gq4_ooblayout_ecc,
	.rfree = hyf2gq4_ooblayout_free,
};

static int hyf_ecc_get_status(struct spinand_device *spinand, u8 status)
{
	struct nand_device *nand = spinand_to_nand(spinand);

	switch (status & STATUS_ECC_MASK) {
	case STATUS_ECC_NO_BITFLIPS:
		return 0;

	case STATUS_ECC_UNCOR_ERROR:
		return -EBADMSG;

	case STATUS_ECC_HAS_BITFLIPS:
		/* 片上 ECC 只给 2 位的粗状态、没有位翻转计数寄存器；这个码的意思是“已纠正、低于刷新阈值”，报 ECC 强度的一半作代表值 */
		return nanddev_get_ecc_conf(nand)->strength / 2;

	case HYF_STATUS_ECC_LIMIT_BITFLIPS:
		/* “已纠正、建议刷新”：报满 ECC 强度，让上层把数据搬走 */
		return nanddev_get_ecc_conf(nand)->strength;

	default:
		break;
	}

	return -EINVAL;
}

static const struct spinand_info heyangtek_spinand_table[] = {
	SPINAND_INFO("HYF1GQ4UDACAE",
		     SPINAND_ID(SPINAND_READID_METHOD_OPCODE_ADDR, 0x21),
		     NAND_MEMORG(1, 2048, 64, 64, 1024, 20, 1, 1, 1),
		     NAND_ECCREQ(4, 512),
		     SPINAND_INFO_OP_VARIANTS(&read_cache_variants,
					      &write_cache_variants,
					      &update_cache_variants),
		     SPINAND_HAS_QE_BIT,
		     SPINAND_ECCINFO(&hyf1gq4_ooblayout,
				     hyf_ecc_get_status)),
	SPINAND_INFO("HYF2GQ4UAACAE",
		     SPINAND_ID(SPINAND_READID_METHOD_OPCODE_ADDR, 0x52),
		     NAND_MEMORG(1, 2048, 128, 64, 2048, 40, 1, 1, 1),
		     NAND_ECCREQ(14, 512),
		     SPINAND_INFO_OP_VARIANTS(&read_cache_variants,
					      &write_cache_variants,
					      &hyf2gq4_update_cache_variants),
		     SPINAND_HAS_QE_BIT,
		     SPINAND_ECCINFO(&hyf2gq4_ooblayout,
				     hyf_ecc_get_status)),
};

static const struct spinand_manufacturer_ops heyangtek_spinand_manuf_ops = {
};

const struct spinand_manufacturer heyangtek_spinand_manufacturer = {
	.id = SPINAND_MFR_HEYANGTEK,
	.name = "HeYangTek",
	.chips = heyangtek_spinand_table,
	.nchips = ARRAY_SIZE(heyangtek_spinand_table),
	.ops = &heyangtek_spinand_manuf_ops,
};
