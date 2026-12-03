// SPDX-License-Identifier: GPL-2.0
/* YMODEM 的 ZX279131 串口/看门狗胶水；协议本体在 spl_ymodem.c，可由主机桩直接测试。 */

#include <errno.h>

#include "spl_console.h"
#include "spl_time.h"
#include "spl_watchdog.h"
#include "spl_ymodem.h"

struct spl_ymodem_hw {
	unsigned int feed_count;
};

static struct spl_ymodem_hw spl_ymodem;

static int spl_ymodem_hw_getc(void *ctx)
{
	struct spl_ymodem_hw *hw = ctx;
	u32 start = spl_time_ms();

	for (;;) {
		int value = spl_console_getc();

		if (value >= 0)
			return value;
		if (value < -1)
			return value;
		if (spl_time_ms() - start >= 2000)
			return -1;
		if ((++hw->feed_count & 0x3ff) == 0)
			spl_watchdog_feed();
	}
}

static void spl_ymodem_hw_putc(void *ctx, unsigned char byte)
{
	(void)ctx;
	spl_console_putc(byte);
}

static void spl_ymodem_hw_feed(void *ctx)
{
	(void)ctx;
	spl_watchdog_feed();
}

int spl_ymodem_load(void *buffer, size_t capacity, size_t *received)
{
	const struct spl_ymodem_io io = {
		.ctx = &spl_ymodem,
		.getc = spl_ymodem_hw_getc,
		.putc = spl_ymodem_hw_putc,
		.feed = spl_ymodem_hw_feed,
	};
	int ret;

	spl_console_init();
	spl_console_puts("ymodem: send legacy U-Boot image\r\n");
	ret = spl_ymodem_receive(&io, buffer, capacity, received);
	if (ret) {
		spl_console_puts("ymodem failed: ");
		spl_console_putdec(ret);
		spl_console_puts("\r\n");
	}
	return ret;
}
