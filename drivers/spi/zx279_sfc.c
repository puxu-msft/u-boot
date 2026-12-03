// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279 系列的 SPI Flash 控制器（SFC，原厂 DT 的 spifc）：SPI-MEM 主控，PIO + 64 字节 FIFO，单片选。
 *
 * 寄存器图、位域、“操作 → 寄存器值”的编码、刷写红线门与按原厂序列写成的执行器都在 zx279_sfc.h（含出处与逐项核对状态，主机侧自测与 QEMU 变体里的软件模型共用同一份）；本文件只是 SPI-MEM / 驱动模型的外壳：把 spi_mem_op 转成执行器的输入、接上 readl/writel/udelay、从设备树取红线配置、从环境变量 redline_ack 取放行开关，并在红线门拒绝或放行时打印清单。
 *
 * 本版不动时钟、复位与片选路由：这些在原厂启动链（bootROM、原厂 U-Boot）里已经配好，内存加载验收（U-Boot 作为 payload 由原厂 Linux 交接进来）时原样继承。ZX279133 的 Linux 驱动经 syscon 写 LSP 寄存器 0x2c 的 bit29 选片选，ZX279131 的片选路由没有核对（原厂 4.1.25 内核的 zte_spifc_dt_probe/spifcnand_nand_int 里没有这类写），独立启动前必须核对——见 devices/openwrt/zte-f7610m/tools/u-boot/README.md 的“缺口与路线图”。
 *
 * 设备树属性：
 *   compatible               "zte,zx279131-sfc"（与本仓 OpenWrt 的设备树同名；原厂 DT 写作 "zte,ZX279131-spifc"）
 * 红线门的三个属性是本仓自定义的（原厂 DT 里没有，用 U-Boot 给自定属性的 u-boot, 前缀），缺一个就不 probe：
 *   u-boot,redline-geometry  <页字节数 每块页数>，把行地址换成字节偏移与块号
 *   u-boot,redline-ranges    <起点 长度> 的字节对，一对一个受保护区间，最多 4 对
 *   u-boot,redline-names     与上面逐对对应的区间名（打印用）
 */

#include <dm.h>
#include <env.h>
#include <errno.h>
#include <spi.h>
#include <spi-mem.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/sizes.h>
#include <u-boot/schedule.h>
#include "zx279_sfc.h"
#include "zx279_sfc_chipselect.h"
#ifdef CONFIG_ZX279_SFC_MODEL
#include "zx279_sfc_model.h"
#endif

struct zx279_sfc_priv {
	void __iomem *base;
	struct zx_sfc_io io;
	struct zx_sfc_redline redline;
#ifdef CONFIG_ZX279_SFC_MODEL
	struct zx_sfc_model *model;
	unsigned int model_violations_seen;
#endif
};

#ifdef CONFIG_ZX279_SFC_MODEL
static void zx279_sfc_model_delay_us(void *ctx, unsigned int us)
{
}
#else
static u32 zx279_sfc_rd(void *ctx, unsigned int reg)
{
	struct zx279_sfc_priv *priv = ctx;

	return readl(priv->base + reg);
}

static void zx279_sfc_wr(void *ctx, unsigned int reg, u32 value)
{
	struct zx279_sfc_priv *priv = ctx;

	writel(value, priv->base + reg);
}

static void zx279_sfc_delay_us(void *ctx, unsigned int us)
{
	udelay(us);
}
#endif

/* 红线放行开关：环境变量 redline_ack 等于 yes。env 是 ENV_IS_NOWHERE，只在本次运行有效，重启即失效 */
static bool zx279_sfc_redline_acked(void *ctx)
{
	const char *value = env_get("redline_ack");

	return value && !strcmp(value, "yes");
}

static void zx279_sfc_print_target(const struct zx_sfc_gate_result *g)
{
	if (g->unknown_form) {
		printf("an operation whose address form is not recognised (cannot prove it is outside the protected areas)");
		return;
	}
	if (g->opcode == ZX_SFC_NAND_OP_BLOCK_ERASE)
		printf("BLOCK ERASE of block %u", g->block);
	else
		printf("PROGRAM of block %u page %u", g->block, g->page);
	printf(" (bytes 0x%08llx-0x%08llx, \"%s\")", (unsigned long long)g->start, (unsigned long long)g->end, g->name);
}

/* 红线门拒绝时列出被保护的区间，放行时每块提示一行：用户据此看清是什么、再决定要不要设 redline_ack=yes */
static void zx279_sfc_gate_report(const struct zx_sfc_redline *rl, const struct zx_sfc_gate_result *g)
{
	u64 block_bytes = (u64)rl->page_size * rl->pages_per_block;
	unsigned int i;

	if (g->verdict == ZX_SFC_GATE_ACKED) {
		printf("zx279_sfc: RED LINE ACKED (redline_ack=yes): ");
		zx279_sfc_print_target(g);
		printf("\n");
		return;
	}
	printf("zx279_sfc: FLASH RED LINE: refusing ");
	zx279_sfc_print_target(g);
	printf("\n");
	printf("zx279_sfc: protected areas (the only boot entry: the BootROM-verified vendor U-Boot; a bad write needs a programmer to recover):\n");
	for (i = 0; i < rl->nranges; i++) {
		u64 start = rl->ranges[i].start;
		u64 end = start + rl->ranges[i].size - 1;
		u64 first = block_bytes ? start / block_bytes : 0;
		u64 last = block_bytes ? end / block_bytes : 0;

		printf("zx279_sfc:   \"%s\" bytes 0x%08llx-0x%08llx (block%s %llu", rl->ranges[i].name, (unsigned long long)start,
		       (unsigned long long)end, first == last ? "" : "s", (unsigned long long)first);
		if (first != last)
			printf("-%llu", (unsigned long long)last);
		printf(")\n");
	}
	printf("zx279_sfc: nothing was written; to allow it for this session only: setenv redline_ack yes (the environment is not saved, a reset clears it)\n");
}

static void zx279_sfc_fill_op(const struct spi_mem_op *op, struct zx_sfc_op *out)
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

static bool zx279_sfc_supports_op(struct spi_slave *slave, const struct spi_mem_op *op)
{
	struct zx_sfc_op zop;

	/* 先过通用判定：它按从设备在 DT 里声明的线数（spi-rx-bus-width/spi-tx-bus-width）筛，不写就只剩单线 */
	if (!spi_mem_default_supports_op(slave, op))
		return false;
	zx279_sfc_fill_op(op, &zop);
	return zx_sfc_op_supported(&zop);
}

static int zx279_sfc_exec_op(struct spi_slave *slave, const struct spi_mem_op *op)
{
	struct zx279_sfc_priv *priv = dev_get_priv(slave->dev->parent);
	struct zx_sfc_gate_result gate;
	struct zx_sfc_op zop;
	int ret;

	zx279_sfc_fill_op(op, &zop);
	if (op->cmd.nbytes != 1)
		return -EOPNOTSUPP;

	/* 每个操作前让周期任务（喂狗）有机会跑：整片读写不会因为没人调 schedule() 而饿死看门狗 */
	schedule();

	ret = zx_sfc_exec(&priv->io, &priv->redline, &zop, op->data.buf.out, op->data.buf.in, &gate);
	if (gate.verdict == ZX_SFC_GATE_REFUSED || (gate.verdict == ZX_SFC_GATE_ACKED && gate.announce))
		zx279_sfc_gate_report(&priv->redline, &gate);
	if (ret && ret != -EPERM)
		dev_dbg(slave->dev->parent, "op 0x%02x failed: %d\n", op->cmd.opcode, ret);
#ifdef CONFIG_ZX279_SFC_MODEL
	{
		const struct zx_sfc_model_stats *st = zx_sfc_model_get_stats(priv->model);

		if (st->violations != priv->model_violations_seen) {
			priv->model_violations_seen = st->violations;
			printf("zx279_sfc model: CONTRACT VIOLATION: %s\n", st->last_violation);
		}
	}
#endif
	return ret;
}

/* 流式 PIO 不限单次长度（FIFO 边收边发），不用缩小操作 */
static int zx279_sfc_adjust_op_size(struct spi_slave *slave, struct spi_mem_op *op)
{
	return 0;
}

static const struct spi_controller_mem_ops zx279_sfc_mem_ops = {
	.adjust_op_size = zx279_sfc_adjust_op_size,
	.supports_op = zx279_sfc_supports_op,
	.exec_op = zx279_sfc_exec_op,
};

/* 时钟由原厂启动链配好，本版不动：只接受请求，不改变速率 */
static int zx279_sfc_set_speed(struct udevice *bus, uint speed)
{
	return 0;
}

static int zx279_sfc_set_mode(struct udevice *bus, uint mode)
{
	return 0;
}

static int zx279_sfc_parse_redline(struct udevice *dev, struct zx_sfc_redline *rl)
{
	u32 geometry[2], ranges[2 * ZX_SFC_REDLINE_MAX_RANGES];
	int bytes, i;

	memset(rl, 0, sizeof(*rl));
	rl->last_prog_block = ~0U;

	if (dev_read_u32_array(dev, "u-boot,redline-geometry", geometry, 2) || !geometry[0] || !geometry[1]) {
		dev_err(dev, "missing u-boot,redline-geometry = <page-size pages-per-block>: refusing to drive a flash controller without its red line gate\n");
		return -EINVAL;
	}
	rl->page_size = geometry[0];
	rl->pages_per_block = geometry[1];

	bytes = dev_read_size(dev, "u-boot,redline-ranges");
	if (bytes < 8 || bytes % 8 || bytes / 8 > ZX_SFC_REDLINE_MAX_RANGES ||
	    dev_read_u32_array(dev, "u-boot,redline-ranges", ranges, bytes / 4)) {
		dev_err(dev, "missing or invalid u-boot,redline-ranges = <start size>, ... (1 to %d pairs): refusing to drive a flash controller without its red line gate\n",
			ZX_SFC_REDLINE_MAX_RANGES);
		return -EINVAL;
	}
	rl->nranges = bytes / 8;
	for (i = 0; i < rl->nranges; i++) {
		const char *name = NULL;

		rl->ranges[i].start = ranges[2 * i];
		rl->ranges[i].size = ranges[2 * i + 1];
		if (!rl->ranges[i].size) {
			dev_err(dev, "u-boot,redline-ranges has an empty range\n");
			return -EINVAL;
		}
		if (dev_read_string_index(dev, "u-boot,redline-names", i, &name) < 0 || !name)
			name = "?";
		rl->ranges[i].name = name;
	}
	return 0;
}

/*
 * 本机 F7615MV3 的 DT 明确给出 spi-chipselect = <&lsp_crm 0x2c 0x20000000>。
 * ZX279133 Linux 驱动在同一 phandle 上读改写该单 bit 选 CS0；这里只支持本控制器声明的 CS0，不猜其它片选值。
 * 时钟与复位仍继承原厂，不在此处重置控制器。
 */
static int zx279_sfc_select_chip(struct udevice *dev)
{
	struct ofnode_phandle_args args;
	const char *compatible = NULL;
	u32 mask, value;
	fdt_addr_t base;
	fdt_size_t size;
	void __iomem *reg;
	int ret;

	ret = dev_read_phandle_with_args(dev, "spi-chipselect", NULL, 2, 0, &args);
	if (ret == -ENOENT) {
		/* ZX279131 保留继承原厂路由的基线行为；ZX279133 的参考驱动把该属性视为必需。 */
		compatible = dev_read_string(dev, "compatible");
		if (compatible && !strcmp(compatible, "zte,zx279133-sfc")) {
			dev_err(dev, "missing spi-chipselect for ZX279133: refusing to guess the NAND chip-select route\n");
			return -EINVAL;
		}
		return 0;
	}
	if (ret)
		return ret;
	if (args.args_count != 2 || !zx_sfc_chipselect_valid(args.args[0], args.args[1])) {
		dev_err(dev, "invalid spi-chipselect = <phandle offset single-bit-mask>\n");
		return -EINVAL;
	}
	base = ofnode_get_addr_index(args.node, 0);
	size = ofnode_get_size(args.node);
	if (base == FDT_ADDR_T_NONE || !zx_sfc_chipselect_in_range(args.args[0], size))
		return -EINVAL;
	mask = args.args[1];
	reg = (void __iomem *)(uintptr_t)(base + args.args[0]);
	value = zx_sfc_chipselect_select(readl(reg), mask);
	writel(value, reg);
	printf("zx279_sfc: selected CS0 via %#llx bit %u\n", (unsigned long long)(base + args.args[0]), (unsigned int)__ffs(mask));
	return 0;
}

static int zx279_sfc_probe(struct udevice *dev)
{
	struct zx279_sfc_priv *priv = dev_get_priv(dev);
	int ret = zx279_sfc_parse_redline(dev, &priv->redline);

	if (ret)
		return ret;
#ifndef CONFIG_ZX279_SFC_MODEL
	ret = zx279_sfc_select_chip(dev);
	if (ret)
		return ret;
#endif

	priv->io.redline_acked = zx279_sfc_redline_acked;
#ifdef CONFIG_ZX279_SFC_MODEL
	/* 测试用：寄存器组与 SPI NAND 都是内存里的软件模型，不碰任何地址 */
	priv->model = zx_sfc_model_new();
	if (!priv->model)
		return -ENOMEM;
	priv->io.ctx = priv->model;
	priv->io.rd = zx_sfc_model_rd;
	priv->io.wr = zx_sfc_model_wr;
	priv->io.delay_us = zx279_sfc_model_delay_us;
	printf("zx279_sfc: WARNING: software model of the controller and a SPI NAND (test build, not real hardware)\n");
#else
	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	priv->io.ctx = priv;
	priv->io.rd = zx279_sfc_rd;
	priv->io.wr = zx279_sfc_wr;
	priv->io.delay_us = zx279_sfc_delay_us;
#endif
	return 0;
}

static const struct dm_spi_ops zx279_sfc_ops = {
	.mem_ops = &zx279_sfc_mem_ops,
	.set_speed = zx279_sfc_set_speed,
	.set_mode = zx279_sfc_set_mode,
};

static const struct udevice_id zx279_sfc_ids[] = {
	{ .compatible = "zte,zx279131-sfc" },
	{ .compatible = "zte,zx279133-sfc" },
	{ }
};

U_BOOT_DRIVER(zx279_sfc) = {
	.name = "zx279_sfc",
	.id = UCLASS_SPI,
	.of_match = zx279_sfc_ids,
	.ops = &zx279_sfc_ops,
	.priv_auto = sizeof(struct zx279_sfc_priv),
	.probe = zx279_sfc_probe,
};
