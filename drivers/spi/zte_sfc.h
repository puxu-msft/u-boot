/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX2791xx 的 SPI Flash 控制器（SFC，原厂 DT 写作 spifc）：寄存器图与“SPI 存储操作 → 寄存器值”的编码。
 *
 * 编码是纯函数，只依赖 <linux/types.h>：驱动（zte_sfc.c）与主机侧自测（devices/openwrt/zte-f7610m/tools/u-boot/selftest/）共用同一份，
 * 不在自测里另抄一遍。
 *
 * 寄存器偏移与位域的出处（三方核对，ZX279131）：
 *   (1) 原厂 DT：fdt-131G.dts 的 spifc@0x10d0f000，reg = 0x10d0f000 + 0x40000，compatible "zte,ZX279131-spifc"；
 *   (2) 原厂 4.1.25 内核的 spifc_* 反汇编（build/vendor-kernel/vmlinux.elf，函数地址见各宏的注释）；
 *   (3) 同族 ZX279133 的 SFC 驱动（coolsnowwolf-lede target/linux/zte/patches-7.3/180-spi-zx279133-sfc.patch，
 *       其作者自述“从原厂 ELF 还原”）。
 * 三者一致的在宏注释里写“已核对”；只有 133 驱动给出而 131 原厂内核没有覆盖到的，写“未核对”。
 */
#ifndef __ZTE_SFC_H
#define __ZTE_SFC_H

#include <linux/types.h>

/* ---- 寄存器偏移 ---- */
#define ZX_SFC_CTRL		0x04	/* bit0 START（置位已核对：vendor spifc_start 0xffffffc000373310；“置位后自行落下、可当空闲判据”取自 133 驱动，原厂内核走过的路径没读它，未核对） */
#define ZX_SFC_TRIGGER		0x08	/* bit0 使能；bit1 含义未定（已核对的只是动作：vendor spifc_enable 0xffffffc0003732f0 在 bit1 没置位时置 bit0，且不清它） */
#define ZX_SFC_CFG		0x0c	/* 0x1c440 清 FIFO 位组、bit16 时钟暂停（已核对：vendor spifc_clear_fifo 0xffffffc000373328 以 RMW 或上 0x1c440，spifc_clkpause_en 动 bit16） */
#define ZX_SFC_MODE		0x10	/* 见 ZX_SFC_MODE_*（已核对：vendor spifc_config_cmd 0xffffffc000373640 末段按字段组装） */
#define ZX_SFC_FORMAT		0x14	/* 见 ZX_SFC_FORMAT_*（已核对：同上，spifc_config_mode 0xffffffc000373cc0 动 FORMAT 的低 3 位） */
#define ZX_SFC_LENGTH		0x18	/* 数据字节数 - 1（已核对：vendor spifc_config_cmd 写 len-1，len 为 0 时写 0） */
#define ZX_SFC_ADDRESS		0x1c	/* 地址值（已核对：vendor spifc_config_cmd） */
#define ZX_SFC_COMMAND		0x20	/* 操作码（已核对：vendor spifc_config_cmd） */
#define ZX_SFC_IRQ_ENABLE	0x28	/* 未核对：vendor 内核走过的路径没有直接写它（133 驱动写 0x37）；本驱动轮询，写 0 */
#define ZX_SFC_STATUS		0x2c	/* bit0 命令完成、bit1/2/4/5 出错（已核对 bit0/bit1：vendor spifc_cmd_end 等 bit0，spifc_clear_int 查 bit1；bit2/4/5 取 133 的 0x36，未核对） */
#define ZX_SFC_IRQ_STATUS	0x30	/* 写 1 清（已核对：vendor spifc_clear_int 写 0x3f；133 写 0xff，取 vendor 的 0x3f） */
#define ZX_SFC_FIFO_STATUS	0x34	/* RX 字数 [12:8]、TX 空位字数 [20:16]（已核对：vendor spifc_read_fifo 的 0x1f00、spifc_write_fifo 的 0x1f0000） */
#define ZX_SFC_FIFO		0x38	/* 数据 FIFO，32 位字（已核对：vendor spifc_read_fifo/write_fifo） */

#define ZX_SFC_CTRL_START		(1U << 0)
#define ZX_SFC_TRIGGER_ENABLE		(1U << 0)
#define ZX_SFC_TRIGGER_BIT1		(1U << 1)
#define ZX_SFC_CFG_CLEAR_FIFO		0x0001c440U
#define ZX_SFC_STATUS_DONE		(1U << 0)
#define ZX_SFC_STATUS_ERROR		0x36U
#define ZX_SFC_IRQ_CLEAR_ALL		0x3fU
#define ZX_SFC_FIFO_RX_SHIFT		8
#define ZX_SFC_FIFO_RX_MASK		(0x1fU << ZX_SFC_FIFO_RX_SHIFT)
#define ZX_SFC_FIFO_TX_SHIFT		16
#define ZX_SFC_FIFO_TX_MASK		(0x1fU << ZX_SFC_FIFO_TX_SHIFT)

/* MODE 位域：bit0 写数据、bit1 读数据、bit2 有 dummy、bit4 有地址（与 133 驱动一致，已核对 vendor 的字段组装 w4<<2 | w3<<4 | w5 | w0<<1） */
#define ZX_SFC_MODE_DATA_OUT		(1U << 0)
#define ZX_SFC_MODE_DATA_IN		(1U << 1)
#define ZX_SFC_MODE_DUMMY		(1U << 2)
#define ZX_SFC_MODE_ADDRESS		(1U << 4)

/*
 * FORMAT 位域：
 *   [2:0]   数据线数：0 = x1、4 = x2、5 = x4（已核对：vendor spifc_config_mode 先清 0x5，再按模式 1/2 置 0x4/0x5；133 驱动同值）
 *   [4]     地址走多线（BBh/EBh 这类 IO 命令；133 驱动给出，vendor 内核走过的路径没有覆盖，未核对）
 *   [7:5]   地址字节数 - 1（已核对：vendor spifc_config_cmd 的 w8<<5；133 驱动同）
 *   [10:8]  dummy 的零头时钟数（已核对：vendor 先清 0x700；取值方式取 133 驱动，未核对）
 *   [15:12] dummy 的整字节数（已核对：vendor 的 w9<<12）
 */
#define ZX_SFC_FORMAT_DATA_X2		0x4U
#define ZX_SFC_FORMAT_DATA_X4		0x5U
#define ZX_SFC_FORMAT_ADDR_MULTI	(1U << 4)
#define ZX_SFC_FORMAT_ADDR_LEN_SHIFT	5
#define ZX_SFC_FORMAT_DUMMY_CLK_SHIFT	8
#define ZX_SFC_FORMAT_DUMMY_BYTE_SHIFT	12

enum zx_sfc_dir {
	ZX_SFC_DATA_NONE,
	ZX_SFC_DATA_IN,
	ZX_SFC_DATA_OUT,
};

/* 与 struct spi_mem_op 一一对应的最小子集：编码不依赖 spi-mem 头，主机侧自测才好直接编译 */
struct zx_sfc_op {
	u8 opcode;
	u8 cmd_buswidth;
	u8 addr_nbytes;
	u8 addr_buswidth;
	u64 addr_val;
	u8 dummy_nbytes;
	u8 dummy_buswidth;
	enum zx_sfc_dir data_dir;
	u8 data_buswidth;
	u32 data_nbytes;
	bool cmd_dtr, addr_dtr, dummy_dtr, data_dtr;
};

struct zx_sfc_regs {
	u32 command;
	u32 mode;
	u32 format;
	u32 address;
	u32 length;
};

/*
 * 控制器能不能执行这个操作（纯判定）。限制来自两处：控制器本身（命令相位恒为 1 线、地址最多 4 字节、不支持 DTR），
 * 与上面 FORMAT 的字段宽度（dummy 整字节 4 位、零头时钟 3 位，数据线数只有一个编码位）。
 */
static inline bool zx_sfc_op_supported(const struct zx_sfc_op *op)
{
	/* 命令相位恒为 1 线、1 字节 */
	if (op->cmd_buswidth != 1 || op->cmd_dtr)
		return false;
	if (op->addr_dtr || op->dummy_dtr || op->data_dtr)
		return false;
	/* FORMAT 的地址长度字段是 3 位（字节数 - 1），本控制器最多 4 字节 */
	if (op->addr_nbytes > 4)
		return false;
	if (op->addr_nbytes && op->addr_buswidth != 1 && op->addr_buswidth != 2 && op->addr_buswidth != 4)
		return false;
	if (op->dummy_nbytes && op->dummy_buswidth != 1 && op->dummy_buswidth != 2 && op->dummy_buswidth != 4)
		return false;
	if (op->data_dir != ZX_SFC_DATA_NONE && op->data_buswidth != 1 && op->data_buswidth != 2 && op->data_buswidth != 4)
		return false;
	/*
	 * FORMAT 只有一个“地址走多线”位和数据线数的编码：地址、dummy、数据一旦有多线就必须同线数（SPI NAND 的
	 * 1S-2S-2S、1S-4S-4S 本来就是这样），不同线数的组合编不出来，如实拒绝而不是静默编错。
	 */
	if (op->addr_nbytes && op->addr_buswidth > 1) {
		if (op->data_dir != ZX_SFC_DATA_NONE && op->data_buswidth != op->addr_buswidth)
			return false;
		if (op->dummy_nbytes && op->dummy_buswidth != op->addr_buswidth)
			return false;
	}
	/* dummy：1 线走整字节（最多 15 字节）；多线只编得出零头时钟（最多 7 个时钟），字节数须小于线数 */
	if (op->dummy_nbytes) {
		if (op->dummy_buswidth == 1) {
			if (op->dummy_nbytes > 15)
				return false;
		} else if (op->dummy_nbytes >= op->dummy_buswidth) {
			return false;
		}
	}
	return true;
}

/*
 * 把一次 SPI 存储操作编成寄存器值：命令、模式、FORMAT、地址、长度。
 * 调用前须先过 zx_sfc_op_supported()。数据线数只按数据相位的线数编码（与 133 驱动一致），没有数据相位就不编。
 */
static inline void zx_sfc_encode(const struct zx_sfc_op *op, struct zx_sfc_regs *regs)
{
	u32 format = 0;
	u32 mode = 0;
	u8 data_width = op->data_dir != ZX_SFC_DATA_NONE ? op->data_buswidth : 0;

	if (op->addr_nbytes) {
		format |= (u32)(op->addr_nbytes - 1) << ZX_SFC_FORMAT_ADDR_LEN_SHIFT;
		mode |= ZX_SFC_MODE_ADDRESS;
		if (op->addr_buswidth >= 2)
			format |= ZX_SFC_FORMAT_ADDR_MULTI;
	}

	if (op->dummy_nbytes) {
		mode |= ZX_SFC_MODE_DUMMY;
		if (op->dummy_buswidth == 1)
			format |= (u32)op->dummy_nbytes << ZX_SFC_FORMAT_DUMMY_BYTE_SHIFT;
		else
			format |= ((u32)op->dummy_nbytes * 8 / op->dummy_buswidth) << ZX_SFC_FORMAT_DUMMY_CLK_SHIFT;
	}

	if (data_width == 2)
		format |= ZX_SFC_FORMAT_DATA_X2;
	else if (data_width == 4)
		format |= ZX_SFC_FORMAT_DATA_X4;

	if (op->data_dir == ZX_SFC_DATA_IN)
		mode |= ZX_SFC_MODE_DATA_IN;
	else if (op->data_dir == ZX_SFC_DATA_OUT)
		mode |= ZX_SFC_MODE_DATA_OUT;

	regs->command = op->opcode;
	regs->mode = mode;
	regs->format = format;
	regs->address = (u32)op->addr_val;
	regs->length = op->data_nbytes ? op->data_nbytes - 1 : 0;
}

#endif /* __ZTE_SFC_H */
