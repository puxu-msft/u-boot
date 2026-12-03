/* SPDX-License-Identifier: GPL-2.0 */
/* ZX279131 SPL 的只读 SPI NAND 装载原语：与驱动、QEMU 模型和主机桩共用 zx279_sfc.h 的执行器。 */

#ifndef __ZX279131_SPL_SFC_H
#define __ZX279131_SPL_SFC_H

#include <errno.h>
#include <linux/types.h>
#include "../../../../drivers/spi/zx279_sfc.h"

#define ZX279131_SPL_NAND_PAGE_SIZE		2048
#define ZX279131_SPL_NAND_OOB_SIZE		128
#define ZX279131_SPL_NAND_PAGES_PER_BLOCK	64
#define ZX279131_SPL_NAND_BLOCK_SIZE		(ZX279131_SPL_NAND_PAGE_SIZE * ZX279131_SPL_NAND_PAGES_PER_BLOCK)
#define ZX279131_SPL_NAND_READY_POLLS		1000000U

struct zx279131_spl_nand {
	struct zx_sfc_io *io;
	void (*feed)(void *ctx);
	void *feed_ctx;
};

static inline void zx279131_spl_nand_feed(struct zx279131_spl_nand *nand)
{
	if (nand->feed)
		nand->feed(nand->feed_ctx);
}

static inline int zx279131_spl_nand_exec(struct zx279131_spl_nand *nand, struct zx_sfc_op *op, u8 *rx)
{
	return zx_sfc_exec(nand->io, &(struct zx_sfc_redline){ 0 }, op, NULL, rx, NULL);
}

static inline int zx279131_spl_nand_wait_ready(struct zx279131_spl_nand *nand)
{
	unsigned int polls;

	for (polls = 0; polls < ZX279131_SPL_NAND_READY_POLLS; polls++) {
		struct zx_sfc_op op = {
			.opcode = 0x0f, .cmd_buswidth = 1,
			.addr_nbytes = 1, .addr_buswidth = 1, .addr_val = 0xc0,
			.data_dir = ZX_SFC_DATA_IN, .data_buswidth = 1, .data_nbytes = 1,
		};
		u8 status = 0;
		int ret = zx279131_spl_nand_exec(nand, &op, &status);

		if (ret)
			return ret;
		if (!(status & 1))
			return 0;
		if ((polls & 0x3ff) == 0)
			zx279131_spl_nand_feed(nand);
	}
	return -ETIMEDOUT;
}

static inline int zx279131_spl_nand_read_cache(struct zx279131_spl_nand *nand, u32 column, u8 *buf, u32 len)
{
	struct zx_sfc_op op = {
		.opcode = 0x03, .cmd_buswidth = 1,
		.addr_nbytes = 2, .addr_buswidth = 1, .addr_val = column,
		.dummy_nbytes = 1, .dummy_buswidth = 1,
		.data_dir = ZX_SFC_DATA_IN, .data_buswidth = 1, .data_nbytes = len,
	};

	return zx279131_spl_nand_exec(nand, &op, buf);
}

static inline int zx279131_spl_nand_read_page(struct zx279131_spl_nand *nand, u32 row, u32 column, u8 *buf, u32 len)
{
	struct zx_sfc_op op = {
		.opcode = 0x13, .cmd_buswidth = 1,
		.addr_nbytes = 3, .addr_buswidth = 1, .addr_val = row,
	};
	int ret = zx279131_spl_nand_exec(nand, &op, NULL);

	if (ret)
		return ret;
	ret = zx279131_spl_nand_wait_ready(nand);
	if (ret)
		return ret;
	return zx279131_spl_nand_read_cache(nand, column, buf, len);
}

static inline int zx279131_spl_nand_block_bad(struct zx279131_spl_nand *nand, u32 block)
{
	u8 marker[2];
	unsigned int page;
	int ret;

	for (page = 0; page < 2; page++) {
		ret = zx279131_spl_nand_read_page(nand, block * ZX279131_SPL_NAND_PAGES_PER_BLOCK + page,
						  ZX279131_SPL_NAND_PAGE_SIZE, &marker[page], 1);
		if (ret)
			return ret;
	}
	return marker[0] == 0xff && marker[1] == 0xff ? 0 : 1;
}

/* 从块对齐的 NAND 偏移读 len 字节；坏块整块跳过，输出是只含好块的逻辑字节流。 */
static inline int zx279131_spl_nand_read(struct zx279131_spl_nand *nand, u32 offset, void *buffer, u32 len)
{
	u8 *out = buffer;
	u32 block;
	u32 remaining = len;

	if (!buffer || !len || offset % ZX279131_SPL_NAND_BLOCK_SIZE)
		return -EINVAL;
	block = offset / ZX279131_SPL_NAND_BLOCK_SIZE;
	while (remaining) {
		unsigned int page;
		int bad = zx279131_spl_nand_block_bad(nand, block);

		if (bad < 0)
			return bad;
		if (bad) {
			block++;
			continue;
		}
		for (page = 0; page < ZX279131_SPL_NAND_PAGES_PER_BLOCK && remaining; page++) {
			u32 take = remaining < ZX279131_SPL_NAND_PAGE_SIZE ? remaining : ZX279131_SPL_NAND_PAGE_SIZE;
			int ret = zx279131_spl_nand_read_page(nand, block * ZX279131_SPL_NAND_PAGES_PER_BLOCK + page,
							     0, out, take);

			if (ret)
				return ret;
			out += take;
			remaining -= take;
			zx279131_spl_nand_feed(nand);
		}
		block++;
	}
	return 0;
}

int spl_sfc_init(void);
int spl_sfc_read(u32 offset, void *buffer, u32 len);

#endif /* __ZX279131_SPL_SFC_H */
