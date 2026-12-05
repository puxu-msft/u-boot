// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 SFC 寄存器组加 HYF2GQ4UAACAE 型 SPI NAND 的软件模型：只用于测试（说明与契约见 zx279_sfc_model.h），绝不能进真机的配置。
 */

#include <errno.h>
#include <string.h>
#include <linux/types.h>
#include <stdio.h>
#ifdef __UBOOT__
#include <malloc.h>
#else
#include <stdlib.h>
#endif
#include "zx279_sfc_model.h"

/*
 * 模型自己的寄存器偏移与位域：直接取自原厂 ZX279131 内核、U-Boot 与 bootrom 的反汇编（地址见 zx279_sfc.h 各处的注释：spifc_start、spifc_config_cmd、nand_get_feature、nand_page_load、spifc_read_fifo、spifc_write_fifo、原厂 U-Boot 的 SPI NAND 初始化），不引用 zx279_sfc.h 的宏——驱动与模型共用同一个宏的话，两边一起写错就互相抵消、测试看不出来；用各写各的字面值，执行器的常量写错了模型这头就对不上。
 */
#define V_CTRL			0x04
#define V_TRIGGER		0x08
#define V_TRIGGER_ENABLE	0x00000001U	/* 初始化与每次操作开头读改写或上 1 */
#define V_TRIGGER_BIT1		0x00000002U	/* 初始化自旋等它（原厂 U-Boot 文件偏移 0x26a88–0x26a8c 的 tbz #1） */
#define V_REG_24		0x24
#define V_REG_24_FIELD		0x00030000U	/* 原厂 U-Boot 文件偏移 0x26a94 的 and 0xfffcffff 与 0x26aa0 的 orr 0x10000 只动 [17:16] */
#define V_CFG			0x0c
#define V_MODE			0x10
#define V_FORMAT		0x14
#define V_LENGTH		0x18
#define V_ADDRESS		0x1c
#define V_COMMAND		0x20
#define V_IRQ_ENABLE		0x28
#define V_STATUS		0x2c
#define V_IRQ_STATUS		0x30
#define V_FIFO_STATUS		0x34
#define V_FIFO			0x38
#define V_CTRL_START		0x00000001U	/* spifc_start：读改写或上 1 */
#define V_STATUS_DONE		0x00000001U	/* 各处 tbz #0 自旋 */
#define V_STATUS_ERROR_BIT1	0x00000002U	/* nand_get_feature/nand_page_load 的 tbnz #1 */
#define V_STATUS_ERRORS		0x00000036U	/* bootrom 0x202b68 等到完成位后用 0x36 判失败 */
#define V_CFG_CLEAR_FIFO	0x0001c440U	/* 读改写或上 0xc440 | 1<<16 */
#define V_MODE_DATA_OUT		0x01U		/* spifc_config_cmd：w0<<1 是读、w5 是写，位 0 写数据 */
#define V_MODE_DATA_IN		0x02U
#define V_MODE_DUMMY		0x04U
#define V_MODE_ADDRESS		0x10U
#define V_FORMAT_ADDR_LEN_SHIFT	5		/* 地址字节数 - 1 */
#define V_FORMAT_DUMMY_SHIFT	12		/* dummy 整字节数 */
#define V_FORMAT_ADDR_MULTI	0x10U		/* 地址走多线（取自 ZX279133，原厂路径没有覆盖） */

#define TOTAL		ZX_SFC_MODEL_PAGE_TOTAL
#define PPB		ZX_SFC_MODEL_PAGES_PER_BLOCK
#define BLOCK_BYTES	(PPB * TOTAL)

/* READ ID 的三种读法（9Fh 单独、9Fh 加一个地址字节 00h、9Fh 加一个 dummy 字节）是 spi-nand 核心逐个试出来的，只有“加一个地址字节 00h”这种（数据手册 p.12）会答出 ID，别的两种这颗芯片答什么手册没写，模型一律答全 0 */
#define ANY_ADDR	0xff

/* 数据手册的命令表：操作码、地址字节数、dummy 整字节数（-1 不查）、方向（0 无、1 读出、2 写入）、数据线数（地址走多线的 BBh/EBh 另查 FORMAT 的多线位） */
struct nand_cmd {
	u8 opcode;
	u8 addr_bytes;
	s8 dummy_bytes;
	u8 dir;
	u8 lanes;
	bool addr_multi;
	const char *name;
};

static const struct nand_cmd nand_cmds[] = {
	{ 0xff, 0, 0, 0, 1, false, "RESET" },
	{ 0x06, 0, 0, 0, 1, false, "WRITE ENABLE" },
	{ 0x04, 0, 0, 0, 1, false, "WRITE DISABLE" },
	{ 0x9f, ANY_ADDR, -1, 1, 1, false, "READ ID" },
	{ 0x0f, 1, 0, 1, 1, false, "GET FEATURE" },
	{ 0x1f, 1, 0, 2, 1, false, "SET FEATURE" },
	{ 0x13, 3, 0, 0, 1, false, "PAGE READ" },
	{ 0x03, 2, 1, 1, 1, false, "READ FROM CACHE x1" },
	{ 0x0b, 2, 1, 1, 1, false, "READ FROM CACHE FAST" },
	{ 0x3b, 2, 1, 1, 2, false, "READ FROM CACHE x2" },
	{ 0x6b, 2, 1, 1, 4, false, "READ FROM CACHE x4" },
	{ 0xbb, 2, -1, 1, 2, true, "READ FROM CACHE DUAL IO" },
	{ 0xeb, 2, -1, 1, 4, true, "READ FROM CACHE QUAD IO" },
	{ 0x02, 2, 0, 2, 1, false, "PROGRAM LOAD x1" },
	{ 0x32, 2, 0, 2, 4, false, "PROGRAM LOAD x4" },
	{ 0x84, 2, 0, 2, 1, false, "PROGRAM LOAD RANDOM DATA x1" },
	{ 0x34, 2, 0, 2, 4, false, "PROGRAM LOAD RANDOM DATA x4" },
	{ 0x10, 3, 0, 0, 1, false, "PROGRAM EXECUTE" },
	{ 0xd8, 3, 0, 0, 1, false, "BLOCK ERASE" },
};

struct zx_sfc_model {
	/* 寄存器组 */
	u32 ctrl, trigger, cfg, mode, format, length, address, command, reg24, irq_enable, status;
	bool trigger_bit1_stuck;
	/* FIFO：prefill 是 START 之前塞进来的字，START 时并入 txbuf */
	u32 prefill[ZX_SFC_MODEL_FIFO_WORDS];
	unsigned int prefill_words;
	u8 txbuf[TOTAL + 8];
	u32 txlen, txneed;
	bool started, waiting_tx;
	u8 rxbuf[TOTAL + 8];
	u32 rxlen, rxpos;
	int count_mode;
	/* 芯片 */
	u8 *blocks[ZX_SFC_MODEL_BLOCKS];
	u8 cache[TOTAL];
	u8 feat_a0, feat_b0;
	bool wel, datamove, p_fail, e_fail;
	/* 当前命令的译码结果，等写入数据收齐再执行 */
	const struct nand_cmd *cur;
	u32 cur_addr;
	u32 cur_addr_bytes;
	bool cur_dummy;
	struct zx_sfc_model_stats st;
};

static void violation(struct zx_sfc_model *m, const char *what, unsigned int arg)
{
	m->st.violations++;
	snprintf(m->st.last_violation, sizeof(m->st.last_violation), "%s (%u / 0x%x)", what, arg, arg);
}

static void fill_initial(u32 block, u8 *page_area)
{
	u32 page;

	for (page = 0; page < PPB; page++) {
		memset(page_area + page * TOTAL, block < ZX_SFC_MODEL_BOOT_BLOCKS ? ZX_SFC_MODEL_BOOT_FILL : 0xff,
		       ZX_SFC_MODEL_PAGE_SIZE);
		memset(page_area + page * TOTAL + ZX_SFC_MODEL_PAGE_SIZE, 0xff, ZX_SFC_MODEL_OOB_SIZE);
	}
}

static u8 *block_get(struct zx_sfc_model *m, u32 block, bool create)
{
	if (block >= ZX_SFC_MODEL_BLOCKS)
		return NULL;
	if (!m->blocks[block] && create) {
		m->blocks[block] = malloc(BLOCK_BYTES);
		if (m->blocks[block])
			fill_initial(block, m->blocks[block]);
		else
			violation(m, "model out of memory for block", block);
	}
	return m->blocks[block];
}

void zx_sfc_model_peek(struct zx_sfc_model *m, u32 block, u32 page, u32 offset, u32 len, u8 *out)
{
	u8 *b = block < ZX_SFC_MODEL_BLOCKS ? m->blocks[block] : NULL;
	u32 i;

	for (i = 0; i < len; i++) {
		u32 pos = offset + i;

		if (b)
			out[i] = b[page * TOTAL + pos];
		else if (pos < ZX_SFC_MODEL_PAGE_SIZE)
			out[i] = block < ZX_SFC_MODEL_BOOT_BLOCKS ? ZX_SFC_MODEL_BOOT_FILL : 0xff;
		else
			out[i] = 0xff;
	}
}

int zx_sfc_model_import(struct zx_sfc_model *m, const u8 *data, u32 offset, u32 len)
{
	const u32 data_block_bytes = ZX_SFC_MODEL_PAGE_SIZE * PPB;
	u32 first, blocks, i;

	if (!m || (!data && len) || offset % data_block_bytes || len % data_block_bytes)
		return -EINVAL;
	first = offset / data_block_bytes;
	blocks = len / data_block_bytes;
	if (first + blocks > ZX_SFC_MODEL_BLOCKS)
		return -EINVAL;
	for (i = 0; i < blocks; i++) {
		u8 *block = block_get(m, first + i, true);
		u32 page;

		if (!block)
			return -ENOMEM;
		for (page = 0; page < PPB; page++) {
			memcpy(block + page * TOTAL,
			       data + (u64)i * data_block_bytes + (u64)page * ZX_SFC_MODEL_PAGE_SIZE,
			       ZX_SFC_MODEL_PAGE_SIZE);
			memset(block + page * TOTAL + ZX_SFC_MODEL_PAGE_SIZE, 0xff, ZX_SFC_MODEL_OOB_SIZE);
		}
	}
	return 0;
}

int zx_sfc_model_set_oob(struct zx_sfc_model *m, u32 row, u32 offset, u32 len, const u8 *data)
{
	u32 block = row / PPB, page = row % PPB;
	u8 *raw;

	if (!m || !data || offset > ZX_SFC_MODEL_OOB_SIZE || len > ZX_SFC_MODEL_OOB_SIZE - offset)
		return -EINVAL;
	raw = block_get(m, block, true);
	if (!raw)
		return -ENOMEM;
	memcpy(raw + page * TOTAL + ZX_SFC_MODEL_PAGE_SIZE + offset, data, len);
	return 0;
}

static const struct nand_cmd *find_cmd(u8 opcode)
{
	unsigned int i;

	for (i = 0; i < sizeof(nand_cmds) / sizeof(nand_cmds[0]); i++)
		if (nand_cmds[i].opcode == opcode)
			return &nand_cmds[i];
	return NULL;
}

/* 执行已收齐数据的命令 */
static void nand_exec(struct zx_sfc_model *m, const u8 *tx, u32 txlen)
{
	const struct nand_cmd *c = m->cur;
	u32 addr = m->cur_addr;
	u32 row = addr & 0x00ffffffU;
	u32 block = row / PPB, page = row % PPB;
	u32 col = addr & 0x0fffU;

	switch (c->opcode) {
	case 0xff:
		m->wel = m->datamove = false;
		break;
	case 0x06:
		m->wel = true;
		break;
	case 0x04:
		m->wel = false;
		break;
	case 0x9f:
		memset(m->rxbuf, 0, sizeof(m->rxbuf));
		if (m->cur_addr_bytes == 1 && !m->cur_dummy && (addr & 0xff) == 0) {
			m->rxbuf[0] = 0xc9;
			m->rxbuf[1] = 0x52;
		}
		break;
	case 0x0f:
		memset(m->rxbuf, 0, 4);
		switch (addr & 0xff) {
		case 0xa0:
			m->rxbuf[0] = m->feat_a0;
			break;
		case 0xb0:
			m->rxbuf[0] = m->feat_b0;
			break;
		case 0xc0:
			m->rxbuf[0] = (m->wel ? 0x02 : 0) | (m->e_fail ? 0x04 : 0) | (m->p_fail ? 0x08 : 0);
			break;
		}
		break;
	case 0x1f:
		if ((addr & 0xff) == 0xa0)
			m->feat_a0 = tx[0];
		else if ((addr & 0xff) == 0xb0) {
			m->feat_b0 = tx[0];
			if (!(tx[0] & 0x10))
				m->st.ecc_off_writes++;
		}
		break;
	case 0x13: {
		u8 *b;

		if (block >= ZX_SFC_MODEL_BLOCKS) {
			violation(m, "PAGE READ row out of range", row);
			break;
		}
		b = m->blocks[block];
		if (b) {
			memcpy(m->cache, b + page * TOTAL, TOTAL);
		} else {
			memset(m->cache, block < ZX_SFC_MODEL_BOOT_BLOCKS ? ZX_SFC_MODEL_BOOT_FILL : 0xff, ZX_SFC_MODEL_PAGE_SIZE);
			memset(m->cache + ZX_SFC_MODEL_PAGE_SIZE, 0xff, ZX_SFC_MODEL_OOB_SIZE);
		}
		m->datamove = true;
		m->st.page_reads++;
		break;
	}
	case 0x03: case 0x0b: case 0x3b: case 0x6b: case 0xbb: case 0xeb: {
		u32 len = m->rxlen;

		if (col + len > TOTAL) {
			violation(m, "READ FROM CACHE past the end of the page", col + len);
			break;
		}
		memcpy(m->rxbuf, m->cache + col, len);
		break;
	}
	case 0x02: case 0x32:
		if (col + txlen > TOTAL) {
			violation(m, "PROGRAM LOAD past the end of the page", col + txlen);
			break;
		}
		memset(m->cache, 0xff, TOTAL);
		memcpy(m->cache + col, tx, txlen);
		m->datamove = false;
		break;
	case 0x84: case 0x34:
		/* 数据手册命令表注 1：只在内部数据搬移里有效；别处按“可能被忽略”处理 */
		if (!m->datamove) {
			m->st.dropped_random_loads++;
			break;
		}
		if (col + txlen > TOTAL) {
			violation(m, "PROGRAM LOAD RANDOM DATA past the end of the page", col + txlen);
			break;
		}
		memcpy(m->cache + col, tx, txlen);
		break;
	case 0x10: {
		u8 *b;
		u32 i;

		if (!m->wel) {
			violation(m, "PROGRAM EXECUTE without WRITE ENABLE", row);
			break;
		}
		b = block_get(m, block, true);
		if (!b) {
			violation(m, "PROGRAM EXECUTE row out of range", row);
			break;
		}
		for (i = 0; i < TOTAL; i++)
			b[page * TOTAL + i] &= m->cache[i];
		m->wel = m->datamove = false;
		m->st.programs++;
		if (block < ZX_SFC_MODEL_BOOT_BLOCKS)
			m->st.boot_block_writes++;
		break;
	}
	case 0xd8: {
		u8 *b;

		if (!m->wel) {
			violation(m, "BLOCK ERASE without WRITE ENABLE", row);
			break;
		}
		b = block_get(m, block, true);
		if (!b) {
			violation(m, "BLOCK ERASE row out of range", row);
			break;
		}
		memset(b, 0xff, BLOCK_BYTES);
		m->wel = false;
		m->st.erases++;
		if (block < ZX_SFC_MODEL_BOOT_BLOCKS)
			m->st.boot_block_writes++;
		break;
	}
	}
}

/* START：把寄存器里的命令译出来，对照数据手册的命令表查契约，再执行或等写入数据 */
static void model_start(struct zx_sfc_model *m)
{
	u8 opcode = m->command & 0xff;
	bool has_addr = m->mode & V_MODE_ADDRESS;
	bool has_dummy = m->mode & V_MODE_DUMMY;
	u8 dir = (m->mode & V_MODE_DATA_IN) ? 1 : (m->mode & V_MODE_DATA_OUT) ? 2 : 0;
	u32 addr_bytes = has_addr ? ((m->format >> V_FORMAT_ADDR_LEN_SHIFT) & 7) + 1 : 0;
	u32 dummy_bytes = has_dummy ? (m->format >> V_FORMAT_DUMMY_SHIFT) & 0xf : 0;
	u32 lane_code = m->format & 7;
	u8 lanes = lane_code == 0 ? 1 : lane_code == 4 ? 2 : lane_code == 5 ? 4 : 0;
	bool addr_multi = m->format & V_FORMAT_ADDR_MULTI;
	const struct nand_cmd *c = find_cmd(opcode);
	u32 len = dir ? (m->length & 0xffff) + 1 : 0;

	if (!(m->trigger & V_TRIGGER_ENABLE))
		violation(m, "START with TRIGGER bit0 (enable) clear", m->trigger);
	m->started = true;
	m->status &= ~(V_STATUS_DONE | V_STATUS_ERRORS);
	m->rxlen = m->rxpos = 0;
	m->waiting_tx = false;

	if (!c) {
		violation(m, "unknown SPI NAND opcode", opcode);
		goto fail;
	}
	if (c->addr_bytes != ANY_ADDR && addr_bytes != c->addr_bytes) {
		violation(m, c->name, addr_bytes);
		strncat(m->st.last_violation, ": wrong address byte count", sizeof(m->st.last_violation) - strlen(m->st.last_violation) - 1);
		goto fail;
	}
	if (dir != c->dir || (c->dir && lanes != c->lanes) || (c->dir == 0 && lane_code != 0)) {
		violation(m, c->name, (dir << 8) | lanes);
		strncat(m->st.last_violation, ": wrong data direction or lanes", sizeof(m->st.last_violation) - strlen(m->st.last_violation) - 1);
		goto fail;
	}
	if (c->dummy_bytes >= 0 && dummy_bytes != (u32)c->dummy_bytes) {
		violation(m, c->name, dummy_bytes);
		strncat(m->st.last_violation, ": wrong dummy byte count", sizeof(m->st.last_violation) - strlen(m->st.last_violation) - 1);
		goto fail;
	}
	if (c->addr_multi != addr_multi) {
		violation(m, c->name, addr_multi);
		strncat(m->st.last_violation, ": wrong address lanes", sizeof(m->st.last_violation) - strlen(m->st.last_violation) - 1);
		goto fail;
	}
	if (len > TOTAL) {
		violation(m, "data length over one page", len);
		goto fail;
	}

	m->cur = c;
	m->cur_addr = m->address;
	m->cur_addr_bytes = addr_bytes;
	m->cur_dummy = has_dummy;
	if (dir == 2) {
		unsigned int i;

		m->txlen = 0;
		m->txneed = len;
		for (i = 0; i < m->prefill_words; i++) {
			u32 take = len - m->txlen < 4 ? len - m->txlen : 4;

			memcpy(m->txbuf + m->txlen, &m->prefill[i], take);
			m->txlen += take;
		}
		m->prefill_words = 0;
		if (m->txlen >= m->txneed) {
			nand_exec(m, m->txbuf, m->txlen);
			m->status |= V_STATUS_DONE;
		} else {
			m->waiting_tx = true;
		}
		return;
	}
	if (m->prefill_words) {
		violation(m, "TX FIFO words left over for a command without write data", m->prefill_words);
		m->prefill_words = 0;
	}
	if (dir == 1) {
		m->rxlen = len;
		m->rxpos = 0;
		memset(m->rxbuf, 0, sizeof(m->rxbuf));
	}
	nand_exec(m, NULL, 0);
	m->status |= V_STATUS_DONE;
	return;

fail:
	m->prefill_words = 0;
	m->status |= V_STATUS_ERROR_BIT1;
}

static u32 fifo_status(struct zx_sfc_model *m)
{
	u32 value = 0;
	u32 rx_words = (m->rxlen - m->rxpos + 3) / 4;
	u32 tx_free;

	if (m->rxpos < m->rxlen)
		value |= (m->count_mode ? 1U : (rx_words > ZX_SFC_MODEL_FIFO_WORDS ? ZX_SFC_MODEL_FIFO_WORDS : rx_words)) << 8;
	/* TX：START 之前最多放得下 16 个字；START 之后命令立刻消费，一直有空位 */
	tx_free = m->started ? ZX_SFC_MODEL_FIFO_WORDS : ZX_SFC_MODEL_FIFO_WORDS - m->prefill_words;
	if (tx_free)
		value |= (m->count_mode ? 1U : tx_free) << 16;
	return value;
}

u32 zx_sfc_model_rd(void *ctx, unsigned int reg)
{
	struct zx_sfc_model *m = ctx;

	switch (reg) {
	case V_CTRL:
		return m->ctrl;
	case V_TRIGGER:
		return m->trigger;
	case V_CFG:
		return m->cfg;
	case V_MODE:
		return m->mode;
	case V_FORMAT:
		return m->format;
	case V_LENGTH:
		return m->length;
	case V_ADDRESS:
		return m->address;
	case V_COMMAND:
		return m->command;
	case V_REG_24:
		return m->reg24;
	case V_IRQ_ENABLE:
		return m->irq_enable;
	case V_STATUS:
		return m->status;
	case V_IRQ_STATUS:
		return 0;
	case V_FIFO_STATUS:
		return fifo_status(m);
	case V_FIFO: {
		u32 value = 0;
		u32 take;

		if (m->rxpos >= m->rxlen) {
			violation(m, "RX FIFO read while empty", reg);
			return 0;
		}
		take = m->rxlen - m->rxpos < 4 ? m->rxlen - m->rxpos : 4;
		memcpy(&value, m->rxbuf + m->rxpos, take);
		m->rxpos += take;
		return value;
	}
	}
	return 0;
}

void zx_sfc_model_wr(void *ctx, unsigned int reg, u32 value)
{
	struct zx_sfc_model *m = ctx;

	switch (reg) {
	case V_CTRL:
		if (value & V_CTRL_START) {
			/* 原厂 spifc_start 是读改写：别的位（初值里的 bit4、bit5）必须带回来 */
			if ((value & ~V_CTRL_START) != (ZX_SFC_MODEL_CTRL_RESET & ~V_CTRL_START))
				violation(m, "CTRL written without keeping the other bits (not read-modify-write)", value);
			m->ctrl = value;
			model_start(m);
		} else {
			m->ctrl = value;
		}
		break;
	case V_TRIGGER:
		/* bit1 不看写入值：跟着 bit0（真机读数 0x3），故障开关打开时一直是 0 */
		m->trigger = value & ~V_TRIGGER_BIT1;
		if ((value & V_TRIGGER_ENABLE) && !m->trigger_bit1_stuck)
			m->trigger |= V_TRIGGER_BIT1;
		break;
	case V_CFG:
		m->cfg = value;
		if ((value & V_CFG_CLEAR_FIFO) == V_CFG_CLEAR_FIFO) {
			m->prefill_words = 0;
			m->rxlen = m->rxpos = 0;
			m->started = false;
			m->waiting_tx = false;
		}
		break;
	case V_MODE:
		m->mode = value;
		break;
	case V_FORMAT:
		m->format = value;
		break;
	case V_LENGTH:
		m->length = value;
		break;
	case V_ADDRESS:
		m->address = value;
		break;
	case V_COMMAND:
		m->command = value;
		break;
	case V_REG_24:
		/* 原厂两步读改写都只动 [17:16]：别的位变了就是没读改写 */
		if ((value ^ m->reg24) & ~V_REG_24_FIELD)
			violation(m, "+0x24 written with bits outside [17:16] changed (not read-modify-write)", value);
		m->reg24 = value;
		break;
	case V_IRQ_ENABLE:
		m->irq_enable = value;
		break;
	case V_IRQ_STATUS:
		m->status &= ~value;
		break;
	case V_FIFO:
		if (m->waiting_tx) {
			u32 take = m->txneed - m->txlen < 4 ? m->txneed - m->txlen : 4;

			memcpy(m->txbuf + m->txlen, &value, take);
			m->txlen += take;
			if (m->txlen >= m->txneed) {
				m->waiting_tx = false;
				nand_exec(m, m->txbuf, m->txlen);
				m->status |= V_STATUS_DONE;
			}
		} else if (!m->started) {
			if (m->prefill_words >= ZX_SFC_MODEL_FIFO_WORDS)
				violation(m, "TX FIFO overflow", m->prefill_words);
			else
				m->prefill[m->prefill_words++] = value;
		} else {
			violation(m, "TX FIFO written with no command waiting for data", value);
		}
		break;
	}
}

struct zx_sfc_model *zx_sfc_model_new(void)
{
	struct zx_sfc_model *m = calloc(1, sizeof(*m));

	if (!m)
		return NULL;
	m->ctrl = ZX_SFC_MODEL_CTRL_RESET;
	m->reg24 = ZX_SFC_MODEL_REG24_INITIAL;
	m->feat_a0 = 0x7c;	/* 上电缺省：块保护全开，spi-nand 核心初始化时会写 0 解锁 */
	m->feat_b0 = 0x10;	/* ECC_EN */
	memset(m->cache, 0xff, sizeof(m->cache));
	return m;
}

void zx_sfc_model_free(struct zx_sfc_model *m)
{
	unsigned int i;

	if (!m)
		return;
	for (i = 0; i < ZX_SFC_MODEL_BLOCKS; i++)
		free(m->blocks[i]);
	free(m);
}

void zx_sfc_model_set_fifo_count_mode(struct zx_sfc_model *m, int mode)
{
	m->count_mode = mode;
}

void zx_sfc_model_set_trigger_bit1_stuck(struct zx_sfc_model *m, bool stuck)
{
	m->trigger_bit1_stuck = stuck;
	if (!stuck && (m->trigger & V_TRIGGER_ENABLE))
		m->trigger |= V_TRIGGER_BIT1;
	else
		m->trigger &= ~V_TRIGGER_BIT1;
}

const struct zx_sfc_model_stats *zx_sfc_model_get_stats(const struct zx_sfc_model *m)
{
	return &m->st;
}

u32 zx_sfc_model_get_ctrl(const struct zx_sfc_model *m)
{
	return m->ctrl;
}

u8 zx_sfc_model_get_feature(const struct zx_sfc_model *m, u8 addr)
{
	return addr == 0xa0 ? m->feat_a0 : addr == 0xb0 ? m->feat_b0 : 0;
}
