/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Amlogic Meson8b（S805）HHI 时钟控制器寄存器偏移（相对 0xc1104000，与 Linux drivers/clk/meson/meson8b.c 一致）
 */

#ifndef __ARCH_MESON8_CLOCK_MESON8B_H__
#define __ARCH_MESON8_CLOCK_MESON8B_H__

#define HHI_MEM_PD_REG0			0x100
#define HHI_GCLK_MPEG0			0x140
#define HHI_GCLK_MPEG1			0x144
#define HHI_GCLK_MPEG2			0x148
#define HHI_GCLK_OTHER			0x150
#define HHI_GCLK_AO			0x154
#define HHI_MPEG_CLK_CNTL		0x174
#define HHI_MPLL_CNTL			0x280
#define HHI_MPLL_CNTL2			0x284
#define HHI_MPLL_CNTL6			0x294
#define HHI_MPLL_CNTL7			0x298
#define HHI_MPLL_CNTL8			0x29c
#define HHI_MPLL_CNTL9			0x2a0
#define HHI_SYS_PLL_CNTL		0x300

#endif /* __ARCH_MESON8_CLOCK_MESON8B_H__ */
