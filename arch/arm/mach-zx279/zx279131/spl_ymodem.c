// SPDX-License-Identifier: GPL-2.0
/* 最小 YMODEM/1K 接收器：CRC16、序号重传、块 0 头、EOT 二次确认；串口等待由调用方喂看门狗。 */

#include <errno.h>
#include <stddef.h>
#include <string.h>

#include "spl_ymodem.h"

#define YMODEM_SOH		0x01
#define YMODEM_STX		0x02
#define YMODEM_EOT		0x04
#define YMODEM_ACK		0x06
#define YMODEM_NAK		0x15
#define YMODEM_CAN		0x18
#define YMODEM_MAX_RETRIES	10
#define YMODEM_MAX_BLOCK		1024

static u16 spl_ymodem_crc16(u16 crc, const u8 *data, size_t len)
{
	while (len--) {
		unsigned int bit;

		crc ^= (u16)*data++ << 8;
		for (bit = 0; bit < 8; bit++)
			crc = (u16)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
	}
	return crc;
}

static void spl_ymodem_put(const struct spl_ymodem_io *io, unsigned char byte)
{
	io->putc(io->ctx, byte);
	if (io->feed)
		io->feed(io->ctx);
}

static int spl_ymodem_get(const struct spl_ymodem_io *io)
{
	int value = io->getc(io->ctx);

	if (io->feed)
		io->feed(io->ctx);
	return value;
}

static int spl_ymodem_read_exact(const struct spl_ymodem_io *io, u8 *buffer, size_t len)
{
	while (len--) {
		int value = spl_ymodem_get(io);

		if (value < 0)
			return value == -1 ? -ETIMEDOUT : value;
		*buffer++ = (u8)value;
	}
	return 0;
}

int spl_ymodem_receive(const struct spl_ymodem_io *io, void *buffer, size_t capacity, size_t *received)
{
	u8 *output = buffer;
	size_t total = 0;
	unsigned int expected = 1;
	unsigned int retries = 0;
	bool header_seen = false;
	size_t expected_size = 0;
	int cancel_count = 0;

	if (!io || !io->getc || !io->putc || !buffer || !received)
		return -EINVAL;
	*received = 0;
	spl_ymodem_put(io, 'C');
	for (;;) {
		u8 frame[YMODEM_MAX_BLOCK + 5];
		u8 sequence, inverse;
		size_t payload_size;
		u16 wire_crc, crc;
		int value = spl_ymodem_get(io);

		if (value < 0) {
			if (value != -1)
				return value;
			if (++retries > YMODEM_MAX_RETRIES)
				return -ETIMEDOUT;
			spl_ymodem_put(io, header_seen ? YMODEM_NAK : 'C');
			continue;
		}
		if (value == YMODEM_CAN) {
			if (++cancel_count >= 2)
				return -ECANCELED;
			continue;
		}
		cancel_count = 0;
		if (value == YMODEM_EOT) {
			value = spl_ymodem_get(io);
			if (value == YMODEM_EOT && header_seen && total >= expected_size) {
				spl_ymodem_put(io, YMODEM_ACK);
				*received = total;
				return 0;
			}
			spl_ymodem_put(io, YMODEM_NAK);
			if (++retries > YMODEM_MAX_RETRIES)
				return -ETIMEDOUT;
			continue;
		}
		if (value == YMODEM_SOH)
			payload_size = 128;
		else if (value == YMODEM_STX)
			payload_size = 1024;
		else {
			spl_ymodem_put(io, YMODEM_NAK);
			if (++retries > YMODEM_MAX_RETRIES)
				return -EPROTO;
			continue;
		}
		{
			int ret = spl_ymodem_read_exact(io, frame, payload_size + 4);

			if (ret)
				return ret;
		}
		sequence = frame[0];
		inverse = frame[1];
		wire_crc = ((u16)frame[payload_size + 2] << 8) | frame[payload_size + 3];
		crc = spl_ymodem_crc16(0, frame + 2, payload_size);
		if ((sequence ^ inverse) != 0xff || crc != wire_crc) {
			spl_ymodem_put(io, YMODEM_NAK);
			if (++retries > YMODEM_MAX_RETRIES)
				return -EBADMSG;
			continue;
		}
		if (!header_seen && sequence == 0) {
			size_t index = 0;

			while (index < payload_size && frame[2 + index])
				index++;
			while (index < payload_size && !frame[2 + index])
				index++;
			expected_size = 0;
			while (index < payload_size && frame[2 + index] >= '0' && frame[2 + index] <= '9') {
				expected_size = expected_size * 10 + (frame[2 + index] - '0');
				index++;
			}
			header_seen = true;
			expected = 1;
			retries = 0;
			spl_ymodem_put(io, YMODEM_ACK);
			continue;
		}
		if (header_seen && sequence == (u8)(expected - 1)) {
			/* 上一次 ACK 丢失：重发块只确认，不重复写。 */
			spl_ymodem_put(io, YMODEM_ACK);
			continue;
		}
		if (!header_seen || sequence != (u8)expected) {
			spl_ymodem_put(io, YMODEM_NAK);
			if (++retries > YMODEM_MAX_RETRIES)
				return -EBADMSG;
			continue;
		}
		if (payload_size > capacity - total) {
			spl_ymodem_put(io, YMODEM_CAN);
			spl_ymodem_put(io, YMODEM_CAN);
			return -E2BIG;
		}
		memcpy(output + total, frame + 2, payload_size);
		total += payload_size;
		expected++;
		retries = 0;
		spl_ymodem_put(io, YMODEM_ACK);
	}
}
