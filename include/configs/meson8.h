/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Amlogic Meson8 / Meson8b（32 位 ARMv7）通用板级配置头
 */

#ifndef __MESON8_CONFIG_H
#define __MESON8_CONFIG_H

/* 1 GiB DDR 位于 0x00000000..0x3fffffff（已在 WS1608 实机核对） */
#define CFG_SYS_SDRAM_BASE		0x00000000
#define CFG_SYS_INIT_RAM_ADDR		0x0f000000
#define CFG_SYS_INIT_RAM_SIZE		0x00100000

/* 串口波特率表 */
#define CFG_SYS_BAUDRATE_TABLE \
	{9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 1500000}

#endif /* __MESON8_CONFIG_H */
