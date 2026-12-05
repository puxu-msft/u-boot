/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 SFC 寄存器组加一颗 HYF2GQ4UAACAE 型 SPI NAND 的软件模型：只用于测试，绝不能进真机的配置。
 *
 * 用途有两处，共用这一份：主机侧自测（devices/openwrt/zte-f7610m/tools/u-boot/selftest/）把 zx279_sfc.h 里的执行器接在它上面，跑读写擦序列和红线门；QEMU 变体（ZX279_SFC_MODEL）让 zx279_sfc.c 的 SPI-MEM 主控改走它，于是 spi-nand 核心、HYF 表项、mtd 命令与红线门在 QEMU 里整条链路真跑。
 *
 * 模型按“驱动写进来的寄存器值”执行，不看驱动的意图：寄存器序列与原厂 ZX279131 内核的 NAND 路径（nand_get_feature / nand_page_load，见 zx279_sfc.h）一致才算过。它同时是一台契约检查器，驱动给出下面任何一种就记一次违例（stats.violations 与 last_violation）：
 *   - TRIGGER bit0（使能）没置位就置 START（原厂初始化与每次操作开头都先保证使能）；
 *   - 写 CTRL 时丢了别的位（原厂是读改写，初值里有别的位）；
 *   - 写 +0x24 时动了 [17:16] 以外的位（原厂是读改写，只动 [17:16]）；
 *   - 命令的地址字节数、dummy、数据方向与线数与数据手册的命令表对不上；
 *   - 写命令前没有 WREN（06h）；
 *   - TX FIFO 溢出、RX FIFO 读空。
 * TRIGGER 的 bit1 不看写入值：bit0 置位后跟着置起、清掉后跟着落下（真机在原厂启动链之后读到 0x3），故障开关（zx_sfc_model_set_trigger_bit1_stuck）打开时一直是 0，供超时路径的测试用。+0x24 按普通可读写寄存器存取（读回 = 上次写入）：真机读数里原厂置过的 bit16 不在，是自清位、读写不同义还是那次没走到初始化，未定（见 zx279_sfc.h 的 ZX_SFC_REG_24），模型不替它假设。
 * 芯片行为按数据手册（HY SPI 2G Version 2.7）的保守解读：编程只能把位从 1 写成 0；84h/34h（Program Load Random Data）只在内部数据搬移（页读 13h 之后、编程执行 10h 之前）里有效，其它场合被忽略（手册第 8 页命令表注 1）；02h/32h 会先把缓存复位成 0xff。
 */
#ifndef __ZX279_SFC_MODEL_H
#define __ZX279_SFC_MODEL_H

#include <linux/types.h>

#define ZX_SFC_MODEL_PAGE_SIZE		2048
#define ZX_SFC_MODEL_OOB_SIZE		128
#define ZX_SFC_MODEL_PAGE_TOTAL		(ZX_SFC_MODEL_PAGE_SIZE + ZX_SFC_MODEL_OOB_SIZE)
#define ZX_SFC_MODEL_PAGES_PER_BLOCK	64
#define ZX_SFC_MODEL_BLOCKS		2048
#define ZX_SFC_MODEL_FIFO_WORDS		16

/* 前 8 块（对应 bootrom + u-boot 的 1 MiB）的数据区初值，备用区与其余块是 0xff；擦除后变 0xff */
#define ZX_SFC_MODEL_BOOT_BLOCKS	8
#define ZX_SFC_MODEL_BOOT_FILL		0x5a

/* CTRL 的初值里有别的位（bit4、bit5）：驱动写 START 时必须读改写把它们带回去 */
#define ZX_SFC_MODEL_CTRL_RESET		0x00000030U

/* +0x24 的初值取真机在原厂启动链之后的只读快照 0x889（复位值未知）：里面有 [17:16] 以外的位，驱动必须读改写把它们带回去。TRIGGER 的初值是 0，驱动得自己走一遍使能 */
#define ZX_SFC_MODEL_REG24_INITIAL	0x00000889U

struct zx_sfc_model_stats {
	unsigned int violations;
	char last_violation[120];
	unsigned int page_reads;
	unsigned int programs;
	unsigned int erases;
	unsigned int dropped_random_loads;	/* 非内部数据搬移场合被忽略的 84h/34h */
	unsigned int boot_block_writes;		/* 擦除或编程触及前 8 块的次数 */
	unsigned int ecc_off_writes;		/* 写配置寄存器（Set Feature B0h）时 ECC_EN（bit4）是 0 的次数 */
};

struct zx_sfc_model;

struct zx_sfc_model *zx_sfc_model_new(void);
void zx_sfc_model_free(struct zx_sfc_model *m);

/* 寄存器访问口：与 struct zx_sfc_io 的 rd/wr 同型，ctx 就是模型 */
u32 zx_sfc_model_rd(void *ctx, unsigned int reg);
void zx_sfc_model_wr(void *ctx, unsigned int reg, u32 value);

/* FIFO_STATUS 的计数字段：0 = 真实字数（1..16），1 = 恒为 1（只表示“非零”）。执行器只该依赖“非零”，两种都要过 */
void zx_sfc_model_set_fifo_count_mode(struct zx_sfc_model *m, int mode);

/* 故障注入：stuck 为真时 TRIGGER bit1 一直不置起（不论 bit0），为假时恢复“跟着 bit0” */
void zx_sfc_model_set_trigger_bit1_stuck(struct zx_sfc_model *m, bool stuck);

const struct zx_sfc_model_stats *zx_sfc_model_get_stats(const struct zx_sfc_model *m);
u32 zx_sfc_model_get_ctrl(const struct zx_sfc_model *m);

/* 观测：芯片的特性寄存器现值，addr 取 0xa0（块保护）或 0xb0（配置），别的返回 0 */
u8 zx_sfc_model_get_feature(const struct zx_sfc_model *m, u8 addr);

/* 测试夹具导入：按 NAND 数据区几何整块写入（每页 2048 B，不含 OOB），备用区填 0xff；绕过控制器与红线门，只供主机桩/QEMU 变体造初始状态。 */
int zx_sfc_model_import(struct zx_sfc_model *m, const u8 *data, u32 offset, u32 len);

/* 测试夹具写 OOB：row 是页号，offset/len 相对该页备用区起点；用于构造坏块标记。 */
int zx_sfc_model_set_oob(struct zx_sfc_model *m, u32 row, u32 offset, u32 len, const u8 *data);

/* 观测：读某块某页（数据区 + 备用区共 2176 字节）里 offset 起的 len 字节；块没动过按初值给 */
void zx_sfc_model_peek(struct zx_sfc_model *m, u32 block, u32 page, u32 offset, u32 len, u8 *out);

#endif /* __ZX279_SFC_MODEL_H */
