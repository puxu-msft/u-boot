/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX279 系列的 SPI Flash 控制器（SFC，原厂 DT 写作 spifc）：寄存器图、“SPI 存储操作 → 寄存器值”的编码、刷写红线门，以及按原厂序列写成的操作执行器。
 *
 * 全部是纯 C（只依赖 <linux/types.h>、<errno.h>、<string.h>）：驱动（zx279_sfc.c）、QEMU 变体里的软件模型（zx279_sfc_model.c）与主机侧自测（devices/openwrt/zte-f7610m/tools/u-boot/selftest/）共用同一份，不在自测里另抄一遍。寄存器读写、延时与“红线放行开关”经 struct zx_sfc_io 注入。
 *
 * 寄存器偏移、位域与操作序列的出处与核对状态（ZX279131）：
 *   (1) 原厂 DT：fdt-131G.dts 的 spifc@0x10d0f000，reg = 0x10d0f000 + 0x40000，compatible "zte,ZX279131-spifc"（本仓的设备树写作 "zte,zx279131-sfc"）；
 *   (2) 原厂 4.1.25 内核的 spifc_* / nand_* 反汇编（build/vendor-kernel/vmlinux.elf，函数地址见各处注释）；
 *   (3) 原厂 U-Boot 的 SPI NAND 初始化与操作（build/secure-boot/u-boot.asm，注释里写文件偏移，运行地址 = 0x87fff800 + 文件偏移）与 bootrom（build/vendor-kernel/bootrom.bin，运行地址 = 0x200000 + 文件偏移，注释里写运行地址）；
 *   (4) 同族 ZX279133 的 SFC 驱动（coolsnowwolf-lede 的 OpenWrt target zte（中兴微 ZX279133）里的 target/linux/zte/patches-7.3/180-spi-zx279133-sfc.patch，其作者自述“从原厂 ELF 还原”）。
 * 标“已核对”的，是 ZX279131 原厂（内核、U-Boot 或 bootrom）的反汇编里亲眼看到的读写（写出地址）；只有 ZX279133 驱动给出而 ZX279131 原厂没有覆盖到的，标“未核对（取自 ZX279133）”；本驱动没有用到的字段，标“未用”。
 */
#ifndef __ZX279_SFC_H
#define __ZX279_SFC_H

#include <errno.h>
#include <string.h>
#include <linux/types.h>

/* ---- 寄存器偏移 ---- */
#define ZX_SFC_CTRL		0x04	/* bit0 START，读改写置位（已核对：spifc_start 0xffffffc000373310 是 ldr/orr #1/str，其它位保持）；“START 置位后自行落下”取自 ZX279133，原厂内核没有读它的路径，未核对，本驱动不依赖 */
#define ZX_SFC_TRIGGER		0x08	/* bit0 使能；bit1 在置 bit0 之后由硬件置起，含义未定（真机在原厂启动链之后读到 0x3）。动作已核对：初始化是读改写置 bit0 再自旋等 bit1（bootrom 0x202bf8–0x202c10、原厂 U-Boot 文件偏移 0x26a7c–0x26a8c，都不设超时）；每次操作开头“bit1 没置位就置 bit0”（spifc_enable 0xffffffc0003732f0、nand_get_feature/nand_page_load 开头，原厂 U-Boot 0x2621c–0x26220 跳 0x25900）；原厂从不清它（原厂 U-Boot 文件偏移 0x24890–0x27130 是 SPI NAND 驱动，别处只在 0x1bf00/0x1bf98 把 0x10d0f000 存进结构体；这一段里对 +0x08 的 32 位写只有 0x25910、0x26a84 两处，都是读改写或上 bit0） */
#define ZX_SFC_CFG		0x0c	/* 0x1c440 清 FIFO 位组（已核对：nand_get_feature 0xffffffc0003738f8、nand_page_load 0xffffffc000375658 都是读改写或上 0xc440 | 1<<16） */
#define ZX_SFC_MODE		0x10	/* 见 ZX_SFC_MODE_*（已核对：spifc_config_cmd 0xffffffc000373640 末段按字段组装） */
#define ZX_SFC_FORMAT		0x14	/* 见 ZX_SFC_FORMAT_*（已核对：同上，spifc_config_mode 0xffffffc000373cc0 动 FORMAT 的低 3 位） */
#define ZX_SFC_LENGTH		0x18	/* 数据字节数 - 1（已核对：spifc_config_cmd 写 len-1，len 为 0 时写 0） */
#define ZX_SFC_ADDRESS		0x1c	/* 地址值（已核对：spifc_config_cmd） */
#define ZX_SFC_COMMAND		0x20	/* 操作码（已核对：spifc_config_cmd） */
#define ZX_SFC_REG_24		0x24	/* 含义未知，按偏移命名。初始化时两步读改写：先清 [17:16] 写回，再读、或上 bit16 写回（已核对：原厂 U-Boot 文件偏移 0x26a90–0x26aa4 与 bootrom 0x202c24–0x202c38 相同）。未定点：真机在原厂启动链之后读到 0x889，[17:16] 是 00，而原厂置过 bit16——是自清位、读写不同义，还是那次启动没走到这段，未定；本驱动照原厂写、不读回核对 */
#define ZX_SFC_IRQ_ENABLE	0x28	/* 未用：原厂内核走过的路径没有写它，本驱动轮询、不碰（ZX279133 驱动写 0x37 / 0） */
#define ZX_SFC_STATUS		0x2c	/* bit0 命令完成（已核对：原厂各处 tbz #0 自旋，如 nand_page_load 0xffffffc0003756f8）、bit1 出错（已核对：nand_get_feature 0xffffffc000373918 / nand_page_load 0xffffffc000375678 的 tbnz #1 走出错信息）；bit2/4/5 也算出错，出错掩码 0x36（已核对：bootrom 0x202b60–0x202b74 等到 bit0 后 tst 0x36 判失败；ZX279133 驱动同值） */
#define ZX_SFC_IRQ_STATUS	0x30	/* 写 0x3f 清（已核对：nand_get_feature 0xffffffc000373920、nand_page_load 0xffffffc000375688；ZX279133 写 0xff，取原厂的 0x3f） */
#define ZX_SFC_FIFO_STATUS	0x34	/* RX 有数据 = [12:8] 非零、TX 有空位 = [20:16] 非零（已核对：spifc_read_fifo 0xffffffc0003733f0 的 tst #0x1f00、spifc_write_fifo 0xffffffc000373590 的 tst #0x1f0000，原厂只用“非零”这一个判据）；两个字段按“字数”解读取自 ZX279133，未核对，本驱动不依赖 */
#define ZX_SFC_FIFO		0x38	/* 数据 FIFO，32 位字（已核对：原厂每判一次 FIFO_STATUS 搬一个字，读 spifc_read_fifo、写 spifc_write_fifo） */

#define ZX_SFC_CTRL_START		(1U << 0)
#define ZX_SFC_TRIGGER_ENABLE		(1U << 0)
#define ZX_SFC_TRIGGER_BIT1		(1U << 1)
#define ZX_SFC_REG_24_BITS_17_16	(0x3U << 16)
#define ZX_SFC_REG_24_BIT16		(1U << 16)
#define ZX_SFC_CFG_CLEAR_FIFO		0x0001c440U
#define ZX_SFC_STATUS_DONE		(1U << 0)
#define ZX_SFC_STATUS_ERROR		0x36U
#define ZX_SFC_IRQ_CLEAR_ALL		0x3fU
#define ZX_SFC_FIFO_RX_MASK		(0x1fU << 8)
#define ZX_SFC_FIFO_TX_MASK		(0x1fU << 16)

/* MODE 位域：bit0 写数据、bit1 读数据、bit2 有 dummy、bit4 有地址（已核对：spifc_config_cmd 的字段组装 w4<<2 | w3<<4 | w5 | w0<<1） */
#define ZX_SFC_MODE_DATA_OUT		(1U << 0)
#define ZX_SFC_MODE_DATA_IN		(1U << 1)
#define ZX_SFC_MODE_DUMMY		(1U << 2)
#define ZX_SFC_MODE_ADDRESS		(1U << 4)

/*
 * FORMAT 位域：
 *   [2:0]   数据线数：0 = x1、4 = x2、5 = x4（已核对：spifc_config_mode 先清 0x5，再按模式 1/2 置 0x4/0x5；ZX279133 驱动同值）
 *   [4]     地址走多线（BBh/EBh 这类 IO 命令；ZX279133 驱动给出，原厂内核走过的路径没有覆盖，未核对（取自 ZX279133））
 *   [7:5]   地址字节数 - 1（已核对：spifc_config_cmd 的 w8<<5；ZX279133 驱动同）
 *   [10:8]  dummy 的零头时钟数（已核对：原厂先清 0x700；取值方式取 ZX279133 驱动，未核对（取自 ZX279133））
 *   [15:12] dummy 的整字节数（已核对：原厂的 w9<<12）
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
 * 控制器能不能执行这个操作（纯判定）。限制来自两处：控制器本身（命令相位恒为 1 线、地址最多 4 字节、不支持 DTR），与上面 FORMAT 的字段宽度（dummy 整字节 4 位、零头时钟 3 位，数据线数只有一个编码位）。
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
	 * FORMAT 只有一个“地址走多线”位和数据线数的编码：地址、dummy、数据一旦有多线就必须同线数（SPI NAND 的 1S-2S-2S、1S-4S-4S 本来就是这样），不同线数的组合编不出来，如实拒绝而不是静默编错。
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
 * 调用前须先过 zx_sfc_op_supported()。数据线数只按数据相位的线数编码（与 ZX279133 驱动一致），没有数据相位就不编。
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

/*
 * ---- 刷写红线门 ----
 *
 * 本机的唯一启动入口在 SPI NAND 的前 1 MiB（一级引导 bootrom 与它验签的原厂 U-Boot），写坏只能靠编程器救回，属刷写红线（AGENTS.md 的“刷写红线”）。分区上的 ro 只挡经分区对象走的写，经主设备（mtd 命令的 spi-nand0）整片擦写一样到得了，所以门放在控制器层：SPI NAND 里真正改变存储阵列的只有两种操作，块擦除 D8h 与编程执行 10h，二者的地址都是行地址（= 页号，不含列地址）；行地址落进被保护的字节区间就缺省拒绝（寄存器一个都不碰），并把将触及的块、字节范围与分区名交调用方打印；环境变量 redline_ack=yes 才放行（ENV_IS_NOWHERE，只在本次运行有效，重启即失效）。
 * 区间、页大小与每块页数来自设备树（u-boot,redline-*），缺一个驱动就不 probe：宁可看不到 NAND 也不开着没有门的控制器。覆盖面：主设备、分区、以后的 UBI 一律经过这里。已知边界：绕过 SPI-MEM 直接写本控制器寄存器（mw/mm 命令）或刻意构造非常规操作的不在防护范围，那需要有意为之。
 */
#define ZX_SFC_NAND_OP_BLOCK_ERASE	0xd8
#define ZX_SFC_NAND_OP_PROGRAM_EXEC	0x10
#define ZX_SFC_REDLINE_MAX_RANGES	4

struct zx_sfc_redline_range {
	u32 start;		/* 字节偏移 */
	u32 size;		/* 字节数 */
	const char *name;	/* 打印用的分区名 */
};

struct zx_sfc_redline {
	u32 page_size;		/* 页字节数：行地址按页编号，字节偏移 = 行地址 * 页字节数 */
	u32 pages_per_block;
	unsigned int nranges;
	struct zx_sfc_redline_range ranges[ZX_SFC_REDLINE_MAX_RANGES];
	u32 last_prog_block;	/* 运行期：上一次放行并已提示过的编程所在块，同一块只提示一次 */
};

enum zx_sfc_gate_verdict {
	ZX_SFC_GATE_PASS,		/* 不是红线区内的擦写 */
	ZX_SFC_GATE_ACKED,		/* 红线区，但 redline_ack=yes，放行 */
	ZX_SFC_GATE_REFUSED,		/* 红线区，拒绝，什么都没有碰 */
};

struct zx_sfc_gate_result {
	enum zx_sfc_gate_verdict verdict;
	u8 opcode;
	bool unknown_form;	/* 地址形式认不出来（不是 3 字节行地址）：无法证明不在红线区，按命中处理 */
	bool announce;		/* 放行时要不要打一行提示：擦除每次都提示，编程每进入一个新块提示一次 */
	u32 row;
	u32 block;
	u32 page;		/* 块内页号，只对编程有意义 */
	u64 start;		/* 将触及的字节范围（含端点）：擦除是整块，编程是这一页 */
	u64 end;
	const char *name;	/* 命中的受保护区间名 */
};

/* 寄存器读写、延时与红线放行开关的注入口：驱动用 readl/writel/udelay/env_get，自测与 QEMU 变体用软件模型 */
struct zx_sfc_io {
	void *ctx;
	u32 (*rd)(void *ctx, unsigned int reg);
	void (*wr)(void *ctx, unsigned int reg, u32 value);
	void (*delay_us)(void *ctx, unsigned int us);
	bool (*redline_acked)(void *ctx);	/* 只在命中红线区时才调用 */
};

/*
 * 红线判定（纯函数，不碰寄存器）：返回 0 放行（含不在红线区）、-EPERM 拒绝；结果写进 res。
 * 行地址取低 24 位（SPI NAND 的行地址是 3 字节）；擦除按整块判，编程按这一页判，与任一受保护区间有交集即命中。
 */
static inline int zx_sfc_redline_check(struct zx_sfc_redline *rl, const struct zx_sfc_op *op, const struct zx_sfc_io *io,
				       struct zx_sfc_gate_result *res)
{
	u64 block_bytes = (u64)rl->page_size * rl->pages_per_block;
	unsigned int i;

	memset(res, 0, sizeof(*res));
	res->verdict = ZX_SFC_GATE_PASS;
	if (op->opcode != ZX_SFC_NAND_OP_BLOCK_ERASE && op->opcode != ZX_SFC_NAND_OP_PROGRAM_EXEC)
		return 0;

	res->opcode = op->opcode;
	if (!rl->nranges || !rl->page_size || !rl->pages_per_block) {
		/* 门没配好：宁可拒绝（驱动 probe 本来就不放这种配置过去，这里是第二道） */
		res->unknown_form = true;
		res->name = "(red line not configured)";
		res->verdict = ZX_SFC_GATE_REFUSED;
		return -EPERM;
	}
	if (op->addr_nbytes != 3) {
		res->unknown_form = true;
		res->start = 0;
		res->end = ~0ULL;
		res->name = "(unrecognised address form)";
	} else {
		bool hit = false;

		res->row = (u32)op->addr_val & 0x00ffffffU;
		res->block = res->row / rl->pages_per_block;
		res->page = res->row % rl->pages_per_block;
		if (op->opcode == ZX_SFC_NAND_OP_BLOCK_ERASE) {
			res->start = (u64)res->block * block_bytes;
			res->end = res->start + block_bytes - 1;
		} else {
			res->start = (u64)res->row * rl->page_size;
			res->end = res->start + rl->page_size - 1;
		}
		for (i = 0; i < rl->nranges; i++) {
			u64 r_start = rl->ranges[i].start;
			u64 r_end = r_start + rl->ranges[i].size - 1;

			if (res->start <= r_end && res->end >= r_start) {
				res->name = rl->ranges[i].name;
				hit = true;
				break;
			}
		}
		if (!hit)
			return 0;
	}

	if (io->redline_acked && io->redline_acked(io->ctx)) {
		res->verdict = ZX_SFC_GATE_ACKED;
		if (op->opcode == ZX_SFC_NAND_OP_BLOCK_ERASE) {
			res->announce = true;
		} else if (res->unknown_form || res->block != rl->last_prog_block) {
			res->announce = true;
			rl->last_prog_block = res->block;
		}
		return 0;
	}
	res->verdict = ZX_SFC_GATE_REFUSED;
	return -EPERM;
}

/*
 * ---- 操作执行器 ----
 *
 * 控制器初始化（zx_sfc_init，驱动 probe 时做一次）依原厂 U-Boot 的 SPI NAND 初始化（文件偏移 0x26a7c–0x26aac；bootrom 0x202bf8–0x202c38 是同一段的前四步）：
 *   TRIGGER 读改写置 bit0 → 等 TRIGGER bit1 → +0x24 读改写清 [17:16] 写回 → 再读改写或上 bit16 写回 → 再读 TRIGGER，bit1 不在就再置一次 bit0。
 * 原厂在这之前还有三笔 pinmux（文件偏移 0x26a54–0x26a78），属板级代码，不在本控制器的寄存器里。最后一步原厂是 0x26aac 的 tbz 跳 0x26d50：调 0x25900（TRIGGER 读改写置 bit0）后回到 0x26ab0 接着发第一条命令，与每次操作开头的使能是同一件事，这里就用同一个 zx_sfc_enable。
 *
 * 每次操作的序列依 ZX279131 原厂内核的 NAND 路径（nand_get_feature 0xffffffc0003738a0、nand_page_load 0xffffffc0003755e0）：
 *   使能（TRIGGER bit1 没置位就置 bit0，再等 bit1）→ 写 COMMAND/MODE/FORMAT/ADDRESS/LENGTH → CFG 读改写或上 0x1c440 → 清 IRQ_STATUS（写 0x3f）
 *   → 写方向先把 TX FIFO 预填（每判一次 FIFO_STATUS 的 TX 字段非零就写一个字，没空位就停）→ CTRL 读改写置 START
 *   → 写方向继续往 FIFO 填 / 读方向每判一次 RX 字段非零就读一个字 → 自旋等 STATUS bit0。
 * 与原厂的差别：
 *   - 原厂等 TRIGGER bit1 不设上限（bootrom 0x202c0c、原厂 U-Boot 文件偏移 0x26a88 的自旋），等完成位靠 jiffies 超时打印信息；这里一律按轮询次数设上限（每次间隔 1 us）。
 *   - 原厂操作开头置 bit0 后不等 bit1 就往下走；这里照初始化的做法等 bit1 置起再发命令（bit1 原本就在时不等）。
 * 出错或超时直接返回，不碰任何寄存器，与原厂一致：原厂各处出错都不清 TRIGGER（见 ZX_SFC_TRIGGER 的注释）。IRQ_STATUS 也不在出错时清：下一次操作开头本来就清（原厂同一位置），出错位留着，事后还能读 STATUS 看现场。
 * 没有读 CTRL 等空闲、没有写 IRQ_ENABLE：原厂内核走过的路径都没有这两样，ZX279133 驱动的这两处写法不照搬。
 * 要等的地方都有轮询上限：等 TRIGGER bit1 约 100 ms，FIFO 等一个字约 100 ms，等完成位约 1 s，到点就报 -ETIMEDOUT。
 * 已知边界：超时之后不做任何恢复动作（原厂同样没有）。下一次操作照常从头发起；TRIGGER bit1 还在时不会重新使能，控制器若真卡在一次操作中途，这里没有让它复位的手段。
 */
#define ZX_SFC_ENABLE_POLLS	100000
#define ZX_SFC_FIFO_POLLS	100000
#define ZX_SFC_DONE_POLLS	1000000

/* 等 TRIGGER bit1 置起，带上限 */
static inline int zx_sfc_wait_trigger_bit1(const struct zx_sfc_io *io)
{
	unsigned int polls;

	for (polls = 0; !(io->rd(io->ctx, ZX_SFC_TRIGGER) & ZX_SFC_TRIGGER_BIT1); polls++) {
		if (polls >= ZX_SFC_ENABLE_POLLS)
			return -ETIMEDOUT;
		io->delay_us(io->ctx, 1);
	}
	return 0;
}

/* 每次操作开头的使能：TRIGGER bit1 没置位就读改写置 bit0（不清别的位），再等 bit1 置起 */
static inline int zx_sfc_enable(const struct zx_sfc_io *io)
{
	u32 value = io->rd(io->ctx, ZX_SFC_TRIGGER);

	if (value & ZX_SFC_TRIGGER_BIT1)
		return 0;
	io->wr(io->ctx, ZX_SFC_TRIGGER, value | ZX_SFC_TRIGGER_ENABLE);
	return zx_sfc_wait_trigger_bit1(io);
}

/* 控制器初始化（序列与出处见上）：等不到 TRIGGER bit1 返回 -ETIMEDOUT */
static inline int zx_sfc_init(const struct zx_sfc_io *io)
{
	u32 value;
	int ret;

	value = io->rd(io->ctx, ZX_SFC_TRIGGER);
	io->wr(io->ctx, ZX_SFC_TRIGGER, value | ZX_SFC_TRIGGER_ENABLE);
	ret = zx_sfc_wait_trigger_bit1(io);
	if (ret)
		return ret;

	value = io->rd(io->ctx, ZX_SFC_REG_24);
	io->wr(io->ctx, ZX_SFC_REG_24, value & ~ZX_SFC_REG_24_BITS_17_16);
	value = io->rd(io->ctx, ZX_SFC_REG_24);
	io->wr(io->ctx, ZX_SFC_REG_24, value | ZX_SFC_REG_24_BIT16);

	return zx_sfc_enable(io);
}

/* 往 TX FIFO 填一个字（每判一次 TX 字段非零就写一个）：wait 为假时没空位就返回（预填），否则等到有空位、出错或超时 */
static inline int zx_sfc_tx_words(const struct zx_sfc_io *io, const u8 *buf, u32 len, u32 *offset, bool wait)
{
	unsigned int polls = 0;
	u32 off = *offset;
	int ret = 0;

	while (off < len) {
		if (io->rd(io->ctx, ZX_SFC_FIFO_STATUS) & ZX_SFC_FIFO_TX_MASK) {
			u32 value = 0;
			u32 count = len - off < sizeof(value) ? len - off : (u32)sizeof(value);

			memcpy(&value, buf + off, count);
			io->wr(io->ctx, ZX_SFC_FIFO, value);
			off += count;
			polls = 0;
			continue;
		}
		if (!wait)
			break;
		if (io->rd(io->ctx, ZX_SFC_STATUS) & ZX_SFC_STATUS_ERROR) {
			ret = -EIO;
			break;
		}
		if (++polls > ZX_SFC_FIFO_POLLS) {
			ret = -ETIMEDOUT;
			break;
		}
		io->delay_us(io->ctx, 1);
	}
	*offset = off;
	return ret;
}

/* 从 RX FIFO 读一个字（每判一次 RX 字段非零就读一个），不够就等到有数据、出错或超时 */
static inline int zx_sfc_rx_words(const struct zx_sfc_io *io, u8 *buf, u32 len)
{
	unsigned int polls = 0;
	u32 off = 0;

	while (off < len) {
		if (io->rd(io->ctx, ZX_SFC_FIFO_STATUS) & ZX_SFC_FIFO_RX_MASK) {
			u32 value = io->rd(io->ctx, ZX_SFC_FIFO);
			u32 count = len - off < sizeof(value) ? len - off : (u32)sizeof(value);

			memcpy(buf + off, &value, count);
			off += count;
			polls = 0;
			continue;
		}
		if (io->rd(io->ctx, ZX_SFC_STATUS) & ZX_SFC_STATUS_ERROR)
			return -EIO;
		if (++polls > ZX_SFC_FIFO_POLLS)
			return -ETIMEDOUT;
		io->delay_us(io->ctx, 1);
	}
	return 0;
}

/*
 * 执行一次操作：先过红线门（拒绝时返回 -EPERM，一个寄存器都没碰），再按上面的序列走一遍。
 * tx 是写方向的数据，rx 是读方向的缓冲；gate 返回红线判定结果，调用方据此打印（可以为 NULL，只用返回值）。
 */
static inline int zx_sfc_exec(const struct zx_sfc_io *io, struct zx_sfc_redline *rl, const struct zx_sfc_op *op,
			      const u8 *tx, u8 *rx, struct zx_sfc_gate_result *gate)
{
	struct zx_sfc_gate_result local_gate;
	struct zx_sfc_regs regs;
	unsigned int polls;
	u32 value, offset = 0;
	int ret;

	if (!zx_sfc_op_supported(op))
		return -EOPNOTSUPP;
	ret = zx_sfc_redline_check(rl, op, io, gate ? gate : &local_gate);
	if (ret)
		return ret;
	zx_sfc_encode(op, &regs);

	ret = zx_sfc_enable(io);
	if (ret)
		return ret;

	io->wr(io->ctx, ZX_SFC_COMMAND, regs.command);
	io->wr(io->ctx, ZX_SFC_MODE, regs.mode);
	io->wr(io->ctx, ZX_SFC_FORMAT, regs.format);
	io->wr(io->ctx, ZX_SFC_ADDRESS, regs.address);
	io->wr(io->ctx, ZX_SFC_LENGTH, regs.length);
	value = io->rd(io->ctx, ZX_SFC_CFG);
	io->wr(io->ctx, ZX_SFC_CFG, value | ZX_SFC_CFG_CLEAR_FIFO);
	io->wr(io->ctx, ZX_SFC_IRQ_STATUS, ZX_SFC_IRQ_CLEAR_ALL);

	/* 预填只在 FIFO 有空位时写，不等待，不会出错 */
	if (op->data_dir == ZX_SFC_DATA_OUT)
		zx_sfc_tx_words(io, tx, op->data_nbytes, &offset, false);

	value = io->rd(io->ctx, ZX_SFC_CTRL);
	io->wr(io->ctx, ZX_SFC_CTRL, value | ZX_SFC_CTRL_START);

	if (op->data_dir == ZX_SFC_DATA_OUT)
		ret = zx_sfc_tx_words(io, tx, op->data_nbytes, &offset, true);
	else if (op->data_dir == ZX_SFC_DATA_IN)
		ret = zx_sfc_rx_words(io, rx, op->data_nbytes);
	if (ret)
		return ret;

	for (polls = 0;; polls++) {
		value = io->rd(io->ctx, ZX_SFC_STATUS);
		if (value & (ZX_SFC_STATUS_DONE | ZX_SFC_STATUS_ERROR))
			break;
		if (polls >= ZX_SFC_DONE_POLLS)
			return -ETIMEDOUT;
		io->delay_us(io->ctx, 1);
	}
	if (value & ZX_SFC_STATUS_ERROR)
		return -EIO;
	return 0;
}

#endif /* __ZX279_SFC_H */
