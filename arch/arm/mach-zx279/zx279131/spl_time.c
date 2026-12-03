// SPDX-License-Identifier: GPL-2.0
/* SPL 的毫秒时基：ARM 通用计数器，频率缺省取目标配置的 25 MHz。 */

#include <config.h>

#include "spl_time.h"

u32 spl_time_ms(void)
{
	u64 cycles, frequency;

	asm volatile("mrs %0, cntvct_el0" : "=r"(cycles));
	asm volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
	if (!frequency)
		frequency = CONFIG_COUNTER_FREQUENCY;
	if (frequency < 1000)
		return (u32)cycles;
	return (u32)(cycles / (frequency / 1000));
}
