// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright 2000-2009
 * Wolfgang Denk, DENX Software Engineering, wd@denx.de.
 */

#include <command.h>
#include <limits.h>

static int do_exit(struct cmd_tbl *cmdtp, int flag, int argc,
		   char *const argv[])
{
	int r = 0;

	/*
	 * 旧/新 hush 均以 <= -2（编码 -r - 2）区分 exit 与普通命令返回值；
	 * 保留原 simple_strtoul(..., 10) 对 0x/0X 十六进制前缀的兼容，同时对十进制与
	 * 十六进制均做 [0, INT_MAX - 2] 饱和解析，防止 64 位回绕或 -r - 2 溢出为
	 * 非负/INT_MIN，并保持无参/非数字/负号前缀返回 0（与 test/cmd/exit.c 契约一致）。
	 */
	if (argc > 1) {
		const char *p = argv[1];
		const int limit = INT_MAX - 2;
		int base = 10;

		if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
			base = 16;
			p += 2;
		}
		while (*p) {
			int d;

			if (*p >= '0' && *p <= '9')
				d = *p - '0';
			else if (base == 16 && *p >= 'a' && *p <= 'f')
				d = *p - 'a' + 10;
			else if (base == 16 && *p >= 'A' && *p <= 'F')
				d = *p - 'A' + 10;
			else
				break;
			p++;
			if (r > (limit - d) / base) {
				r = limit;
				break;
			}
			r = r * base + d;
		}
	}

	return -r - 2;
}

U_BOOT_CMD(
	exit,	2,	1,	do_exit,
	"exit script",
	""
);
