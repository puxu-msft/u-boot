/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ZX279131_SPL_YMODEM_H
#define __ZX279131_SPL_YMODEM_H

#include <stddef.h>
#include <linux/types.h>

struct spl_ymodem_io {
	void *ctx;
	int (*getc)(void *ctx);
	void (*putc)(void *ctx, unsigned char byte);
	void (*feed)(void *ctx);
};

int spl_ymodem_receive(const struct spl_ymodem_io *io, void *buffer, size_t capacity, size_t *received);
int spl_ymodem_load(void *buffer, size_t capacity, size_t *received);

#endif
