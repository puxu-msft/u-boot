// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (c) 2012, Google Inc. All rights reserved.
 */

#include <bootstage.h>
#include <command.h>
#include <vsprintf.h>
#include <linux/string.h>

static int do_bootstage_report(struct cmd_tbl *cmdtp, int flag, int argc,
			       char *const argv[])
{
	bootstage_report();

	return 0;
}

/*
 * bootstage mark <名字>：以新分配的 id 记下此刻的时间，让脚本给自己的各步打点（与 C 代码里的 bootstage_mark_name 同一张表，report 与交给操作系统的设备树里都有）。
 * 名字要复制一份：argv 指向命令行缓冲区，bootstage 却一直留着这个指针，到打印报告或引导时写进设备树才用。
 * 提示符下敲空行重复上一条命令时不再打点（顶层的 bootstage 命令可重复，子表里的标志管不到这里）：一个点只记它真被执行的那一次。
 */
static int do_bootstage_mark(struct cmd_tbl *cmdtp, int flag, int argc,
			     char *const argv[])
{
	char *name;

	if (flag & CMD_FLAG_REPEAT)
		return 0;
	if (argc != 2 || !*argv[1])
		return CMD_RET_USAGE;
	name = strdup(argv[1]);
	if (!name)
		return CMD_RET_FAILURE;
	bootstage_mark_name(BOOTSTAGE_ID_ALLOC, name);

	return 0;
}

#if IS_ENABLED(CONFIG_BOOTSTAGE_STASH)
static int get_base_size(int argc, char *const argv[], ulong *basep,
			 ulong *sizep)
{
	char *endp;

	*basep = CONFIG_BOOTSTAGE_STASH_ADDR;
	*sizep = CONFIG_BOOTSTAGE_STASH_SIZE;
	if (argc < 2)
		return 0;
	*basep = hextoul(argv[1], &endp);
	if (*argv[1] == 0 || *endp != 0)
		return -1;
	if (argc == 2)
		return 0;
	*sizep = hextoul(argv[2], &endp);
	if (*argv[2] == 0 || *endp != 0)
		return -1;

	return 0;
}

static int do_bootstage_stash(struct cmd_tbl *cmdtp, int flag, int argc,
			      char *const argv[])
{
	ulong base, size;
	int ret;

	if (get_base_size(argc, argv, &base, &size))
		return CMD_RET_USAGE;
	if (base == -1UL) {
		printf("No bootstage stash area defined\n");
		return 1;
	}

	if (0 == strcmp(argv[0], "stash"))
		ret = bootstage_stash((void *)base, size);
	else
		ret = bootstage_unstash((void *)base, size);
	if (ret)
		return 1;

	return 0;
}
#endif

static struct cmd_tbl cmd_bootstage_sub[] = {
	U_BOOT_CMD_MKENT(report, 2, 1, do_bootstage_report, "", ""),
	U_BOOT_CMD_MKENT(mark, 2, 0, do_bootstage_mark, "", ""),
#if IS_ENABLED(CONFIG_BOOTSTAGE_STASH)
	U_BOOT_CMD_MKENT(stash, 4, 0, do_bootstage_stash, "", ""),
	U_BOOT_CMD_MKENT(unstash, 4, 0, do_bootstage_stash, "", ""),
#endif
};

/*
 * Process a bootstage sub-command
 */
static int do_boostage(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	struct cmd_tbl *c;

	/* Strip off leading 'bootstage' command argument */
	argc--;
	argv++;

	c = find_cmd_tbl(argv[0], cmd_bootstage_sub,
			 ARRAY_SIZE(cmd_bootstage_sub));

	if (c)
		return c->cmd(cmdtp, flag, argc, argv);
	else
		return CMD_RET_USAGE;
}

U_BOOT_CMD(bootstage, 4, 1, do_boostage,
	"Boot stage command",
	" - check boot progress and timing\n"
	"report                      - Print a report\n"
	"mark <name>                 - Record the current time as <name>\n"
#if IS_ENABLED(CONFIG_BOOTSTAGE_STASH)
	"stash [<start> [<size>]]    - Stash data into memory\n"
	"unstash [<start> [<size>]]  - Unstash data from memory\n"
#endif
);
