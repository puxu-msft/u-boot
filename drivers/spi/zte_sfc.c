// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX2791xx 的 SPI Flash 控制器（SFC，原厂 DT 的 spifc）：SPI-MEM 主控，PIO + 64 字节 FIFO，单片选。
 *
 * 寄存器图、位域与“操作 → 寄存器值”的编码在 zte_sfc.h（含出处与核对状态）；本文件只做轮询执行：
 *   使能 → 等空闲 → 写命令/模式/格式/地址/长度 → 清 FIFO、清状态 → 置 START → 边收发 FIFO → 等完成位 → 查错。
 * 序列依 ZX279131 原厂 4.1.25 内核（spifc_enable/config_cmd/clear_fifo/clear_int/cmd_end）与同族 133 驱动
 * （流式收发、不限单次长度）。
 *
 * 本版不动时钟、复位与片选路由：这些在原厂启动链（bootROM、原厂 U-Boot）里已经配好，内存加载验收（U-Boot 作为
 * payload 由原厂 Linux 交接进来）时原样继承。133 驱动经 syscon 写 LSP 寄存器 0x2c 的 bit29 选片选，131 的片选路由
 * 没有核对（原厂 4.1.25 内核的 zte_spifc_dt_probe/spifcnand_nand_int 里没有这类写），独立启动前必须核对——
 * 见 devices/openwrt/zte-f7610m/tools/u-boot/README.md 的“缺口与路线图”。
 */

#include <dm.h>
#include <errno.h>
#include <spi.h>
#include <spi-mem.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/iopoll.h>
#include <linux/sizes.h>
#include "zte_sfc.h"

/* 单个 FIFO 事务的等待上限：流式收发一页（2 KiB）远小于它；到点就判控制器卡死 */
#define ZX_SFC_TIMEOUT_US	100000
#define ZX_SFC_DONE_TIMEOUT_US	1000000

struct zte_sfc_priv {
	void __iomem *base;
};

static inline u32 zte_sfc_read(struct zte_sfc_priv *priv, unsigned int reg)
{
	return readl(priv->base + reg);
}

static inline void zte_sfc_write(struct zte_sfc_priv *priv, unsigned int reg, u32 value)
{
	writel(value, priv->base + reg);
}

/* 与原厂 spifc_enable 同：TRIGGER 的 bit1 没置位时置使能位 bit0，不清它 */
static void zte_sfc_enable(struct zte_sfc_priv *priv)
{
	u32 trigger = zte_sfc_read(priv, ZX_SFC_TRIGGER);

	if (!(trigger & ZX_SFC_TRIGGER_BIT1))
		zte_sfc_write(priv, ZX_SFC_TRIGGER, trigger | ZX_SFC_TRIGGER_ENABLE);
}

static int zte_sfc_wait_idle(struct zte_sfc_priv *priv)
{
	u32 ctrl;

	return readl_poll_timeout(priv->base + ZX_SFC_CTRL, ctrl, !(ctrl & ZX_SFC_CTRL_START), ZX_SFC_TIMEOUT_US);
}

/* 等 FIFO 里有数据可读（rx）或有空位可写（!rx）；状态位出错就提前退出，由调用方查错 */
static int zte_sfc_wait_fifo(struct zte_sfc_priv *priv, bool rx, u32 *words)
{
	u32 mask = rx ? ZX_SFC_FIFO_RX_MASK : ZX_SFC_FIFO_TX_MASK;
	u32 status, fifo;
	int ret;

	ret = readl_poll_timeout(priv->base + ZX_SFC_FIFO_STATUS, fifo,
				 (fifo & mask) || (zte_sfc_read(priv, ZX_SFC_STATUS) & ZX_SFC_STATUS_ERROR),
				 ZX_SFC_TIMEOUT_US);
	if (ret)
		return ret;
	status = zte_sfc_read(priv, ZX_SFC_STATUS);
	if (status & ZX_SFC_STATUS_ERROR)
		return -EIO;
	*words = rx ? (fifo & ZX_SFC_FIFO_RX_MASK) >> ZX_SFC_FIFO_RX_SHIFT
		    : (fifo & ZX_SFC_FIFO_TX_MASK) >> ZX_SFC_FIFO_TX_SHIFT;
	return 0;
}

static int zte_sfc_rx_pio(struct zte_sfc_priv *priv, u8 *buf, unsigned int len)
{
	while (len) {
		u32 words;
		int ret = zte_sfc_wait_fifo(priv, true, &words);

		if (ret)
			return ret;
		while (words-- && len) {
			u32 value = zte_sfc_read(priv, ZX_SFC_FIFO);
			unsigned int count = min_t(unsigned int, len, sizeof(value));

			memcpy(buf, &value, count);
			buf += count;
			len -= count;
		}
	}
	return 0;
}

static int zte_sfc_tx_pio(struct zte_sfc_priv *priv, const u8 *buf, unsigned int len)
{
	while (len) {
		u32 words;
		int ret = zte_sfc_wait_fifo(priv, false, &words);

		if (ret)
			return ret;
		while (words-- && len) {
			u32 value = 0;
			unsigned int count = min_t(unsigned int, len, sizeof(value));

			memcpy(&value, buf, count);
			zte_sfc_write(priv, ZX_SFC_FIFO, value);
			buf += count;
			len -= count;
		}
	}
	return 0;
}

/* 出错或超时之后把控制器拉回空闲：与 133 驱动的 stop 同，TRIGGER 清零再等 START 位落下 */
static void zte_sfc_abort(struct zte_sfc_priv *priv)
{
	zte_sfc_write(priv, ZX_SFC_TRIGGER, 0);
	zte_sfc_write(priv, ZX_SFC_IRQ_STATUS, ZX_SFC_IRQ_CLEAR_ALL);
	zte_sfc_wait_idle(priv);
}

static void zte_sfc_fill_op(const struct spi_mem_op *op, struct zx_sfc_op *out)
{
	out->opcode = op->cmd.opcode;
	out->cmd_buswidth = op->cmd.buswidth;
	out->cmd_dtr = op->cmd.dtr;
	out->addr_nbytes = op->addr.nbytes;
	out->addr_buswidth = op->addr.buswidth;
	out->addr_val = op->addr.val;
	out->addr_dtr = op->addr.dtr;
	out->dummy_nbytes = op->dummy.nbytes;
	out->dummy_buswidth = op->dummy.buswidth;
	out->dummy_dtr = op->dummy.dtr;
	out->data_dir = op->data.nbytes ? (op->data.dir == SPI_MEM_DATA_IN ? ZX_SFC_DATA_IN : ZX_SFC_DATA_OUT)
					 : ZX_SFC_DATA_NONE;
	out->data_buswidth = op->data.buswidth;
	out->data_nbytes = op->data.nbytes;
	out->data_dtr = op->data.dtr;
}

static bool zte_sfc_supports_op(struct spi_slave *slave, const struct spi_mem_op *op)
{
	struct zx_sfc_op zop;

	/* 先过通用判定：它按从设备在 DT 里声明的线数（spi-rx-bus-width/spi-tx-bus-width）筛，不写就只剩单线 */
	if (!spi_mem_default_supports_op(slave, op))
		return false;
	zte_sfc_fill_op(op, &zop);
	return zx_sfc_op_supported(&zop);
}

static int zte_sfc_exec_op(struct spi_slave *slave, const struct spi_mem_op *op)
{
	struct zte_sfc_priv *priv = dev_get_priv(slave->dev->parent);
	struct zx_sfc_op zop;
	struct zx_sfc_regs regs;
	u32 status;
	int ret;

	zte_sfc_fill_op(op, &zop);
	if (op->cmd.nbytes != 1 || !zx_sfc_op_supported(&zop))
		return -EOPNOTSUPP;
	zx_sfc_encode(&zop, &regs);

	zte_sfc_enable(priv);
	ret = zte_sfc_wait_idle(priv);
	if (ret)
		goto abort;

	zte_sfc_write(priv, ZX_SFC_COMMAND, regs.command);
	zte_sfc_write(priv, ZX_SFC_MODE, regs.mode);
	zte_sfc_write(priv, ZX_SFC_FORMAT, regs.format);
	zte_sfc_write(priv, ZX_SFC_ADDRESS, regs.address);
	zte_sfc_write(priv, ZX_SFC_LENGTH, regs.length);
	zte_sfc_write(priv, ZX_SFC_CFG, zte_sfc_read(priv, ZX_SFC_CFG) | ZX_SFC_CFG_CLEAR_FIFO);
	zte_sfc_write(priv, ZX_SFC_IRQ_ENABLE, 0);
	zte_sfc_write(priv, ZX_SFC_IRQ_STATUS, ZX_SFC_IRQ_CLEAR_ALL);
	zte_sfc_write(priv, ZX_SFC_CTRL, ZX_SFC_CTRL_START);

	if (zop.data_dir == ZX_SFC_DATA_OUT)
		ret = zte_sfc_tx_pio(priv, op->data.buf.out, op->data.nbytes);
	else if (zop.data_dir == ZX_SFC_DATA_IN)
		ret = zte_sfc_rx_pio(priv, op->data.buf.in, op->data.nbytes);
	if (ret)
		goto abort;

	ret = readl_poll_timeout(priv->base + ZX_SFC_STATUS, status, status & (ZX_SFC_STATUS_DONE | ZX_SFC_STATUS_ERROR),
				 ZX_SFC_DONE_TIMEOUT_US);
	if (ret)
		goto abort;
	if (status & ZX_SFC_STATUS_ERROR) {
		ret = -EIO;
		goto abort;
	}
	zte_sfc_write(priv, ZX_SFC_IRQ_STATUS, ZX_SFC_IRQ_CLEAR_ALL);
	return 0;

abort:
	dev_dbg(slave->dev->parent, "op 0x%02x failed: %d (STATUS 0x%08x)\n", op->cmd.opcode, ret,
		zte_sfc_read(priv, ZX_SFC_STATUS));
	zte_sfc_abort(priv);
	return ret;
}

/* 流式 PIO 不限单次长度（FIFO 边收边发），不用缩小操作 */
static int zte_sfc_adjust_op_size(struct spi_slave *slave, struct spi_mem_op *op)
{
	return 0;
}

static const struct spi_controller_mem_ops zte_sfc_mem_ops = {
	.adjust_op_size = zte_sfc_adjust_op_size,
	.supports_op = zte_sfc_supports_op,
	.exec_op = zte_sfc_exec_op,
};

/* 时钟由原厂启动链配好，本版不动：只接受请求，不改变速率 */
static int zte_sfc_set_speed(struct udevice *bus, uint speed)
{
	return 0;
}

static int zte_sfc_set_mode(struct udevice *bus, uint mode)
{
	return 0;
}

static int zte_sfc_probe(struct udevice *dev)
{
	struct zte_sfc_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	return 0;
}

static const struct dm_spi_ops zte_sfc_ops = {
	.mem_ops = &zte_sfc_mem_ops,
	.set_speed = zte_sfc_set_speed,
	.set_mode = zte_sfc_set_mode,
};

static const struct udevice_id zte_sfc_ids[] = {
	{ .compatible = "zte,ZX279131-spifc" },
	{ .compatible = "zte,zx279131-sfc" },
	{ }
};

U_BOOT_DRIVER(zte_sfc) = {
	.name = "zte_sfc",
	.id = UCLASS_SPI,
	.of_match = zte_sfc_ids,
	.ops = &zte_sfc_ops,
	.priv_auto = sizeof(struct zte_sfc_priv),
	.probe = zte_sfc_probe,
};
