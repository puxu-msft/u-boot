/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Amlogic Meson8b（S805）寄存器基址与常量定义
 */

#ifndef __MESON8B_H__
#define __MESON8B_H__

#define MESON8B_CBUS_BASE		0xc1100000
#define MESON8B_AOBUS_BASE		0xc8100000
#define MESON8B_HHI_BASE		0xc1104000
#define MESON8B_PERIPHS_BASE		0xc1108000

/* AO UART0（串口控制台） */
#define MESON8B_UART_AO_BASE		(MESON8B_AOBUS_BASE + 0x4c0)

/* CBUS 看门狗（ISA_WDT，核对自原厂 arch-m8b/plat-cpu.h） */
#define MESON8B_WDT_TC			(MESON8B_CBUS_BASE + 0x9900)
#define MESON8B_WDT_RESET		(MESON8B_CBUS_BASE + 0x9904)
#define MESON8B_WDT_EN			BIT(19)
#define MESON8B_WDT_CPU_RESET_CNTL	(0xf << 24)

/* CBUS ISA_TIMER（1 us 递增计数器 TIMERE 位于 +0x14） */
#define MESON8B_ISA_TIMER_BASE		(MESON8B_CBUS_BASE + 0x9940)

/* 以太网模式与时钟寄存器（PREG_ETHERNET_ADDR0） */
#define MESON8B_PREG_ETH0		(MESON8B_CBUS_BASE + 0x8140)

#endif /* __MESON8B_H__ */
