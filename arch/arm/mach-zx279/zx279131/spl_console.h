/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ZX279131_SPL_CONSOLE_H
#define __ZX279131_SPL_CONSOLE_H

#include <linux/types.h>

void spl_console_init(void);
void spl_console_putc(char c);
void spl_console_puts(const char *s);
void spl_console_puthex(u32 value);
void spl_console_putdec(u32 value);
int spl_console_getc(void);
int spl_console_tstc(void);

#endif
