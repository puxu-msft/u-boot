// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279131 的网络 fabric（包处理器 PP 与交换 SW）：交给 OS 之前停住 PP 的 DMA，另有一个 netfabric 命令读状态、手动停机。
 *
 * 为什么要停：经原厂 U-Boot 的网络命令（TFTP 取件）进来时，原厂 U-Boot 已把 PP 配好（缓冲池、空闲表、RX/TX 描述符环都写死在低端 DRAM [0x80000000, 0x80a80000)），它的以太网 halt（原厂 u-boot 分区文件偏移 0xbf28）只把 4 个 SMAC 控制寄存器清 bit0，PP 的 BMU、DMA 与 RX 环都没停；PP 是 DMA 主控，那段 DRAM 却在 Linux 的内存里。Linux arm64 的引导协议（Documentation/arch/arm64/booting.rst）要求进内核前所有能 DMA 的设备都已静默，所以 U-Boot 在交出之前停住它：board_quiesce_devices() 在 bootm 的最后一步（bootm_final）调本文件的 zx279131_netfabric_quiesce()。
 *
 * 停机序列只用原厂 U-Boot 自己做过的写入（原厂 u-boot 分区文件偏移，devices/openwrt/zte-f7610m 的 docs/TASKS.md“交给内核前停住原厂 U-Boot 留下的 PP DMA”一条）：
 *   1. 先看 TOPCRM+0x4c 的 bit 9–14：原厂在配置 PP 与交换之前置上这几位（0xa7a8，halt 里再置一次，0xbf40），没全置上说明这次启动没人用过网口，PP 闲着，什么都不做（也不去读写可能没上时钟的寄存器）。
 *   2. 关收包：4 个 SMAC 控制寄存器（SW + 0x40000·(n+1)）清 bit0，同原厂 halt（0xcd40）；BMU 控制寄存器（PP + 0x10000）写 0，地址与值同原厂 BMU 初始化的第一步（0xb8d4），但原厂只在 pon_reset 之后、BMU 闲着时写它，在运行中的 BMU 上写 0 是这里的做法（真机上没有挂住总线，结果见第 3 步）。再等 1 ms，让已在路上的帧写完（千兆口上一个 1500 字节的帧只要十几微秒）。
 *      两个复位寄存器读出来不是全 1 时跳过这一步：有子块正按住复位（产品路径上不会出现：原厂 U-Boot 第一次 pon_reset 之前读到的就是全 1，pon_reset 与逐口初始化最后都放开；只可能是 kexec 通道上原厂 Linux 留下的），对按住复位的块读写可能挂住总线，直接走第 3 步的整体复位。
 *   3. 复位：照原厂 pon_reset(-1)（0xa6d0，原厂 U-Boot 在网口初始化的第一步调它，0xa794；打印串把两处寄存器叫作 CRM_SW_CFG_RST_SW 与 CRM_SW_CFG_RST）：RST_SW（SW + 0x2c0004）写 0、等 400 µs，RST（0x17240004）写 0、等 800 µs，再把两处都写回 0xffffffff（低有效：0 是按住复位，全 1 是放开）。原厂在按住复位期间还打了三行日志（115200 波特下每行约 1–4 ms），实际脉宽比这里长；按住多久才够没有原厂文档，原厂内核（转录）也只等 400 µs。真机读回（devices/openwrt/zte-f7610m 的 captures/20261203-serial/uboot-openwrt-20261203-142826，原厂 U-Boot 经 TFTP 用过网口之后）：PP 的基址寄存器 +0xe8–0xf8 回到 0x50000000、0x50008000、0x50009000、0x52009000、0x54009000，+0xfc 回到 0x28000800，都不在 DRAM 里；BMU 控制、4 个 SMAC 控制（连原厂给在用口配的其余位一起）与各计数都读回 0，之后来帧既不计数、DMA 区也不变。相当于原厂 pon_reset 之后、时钟已开的状态（TOPCRM+0x4c 的时钟位仍置着），Linux 侧的驱动照原厂从头配置即可。
 * 已知边界：RST_SW 与 RST 各位管哪个子块没有原厂文档，只按原厂序列整体复位（原厂掩码就是全 1）；第 2 步的 1 ms 是按线速估的上限，没有按计数器判空闲（计数器的语义是转录，见 status 的说明）；只覆盖经 bootm_final 交给 OS 的路径（booti、bootm 引导 Linux）；其余交出方式都不经过它，本构建里有 go、bootelf、bootvx，以及 bootm 引导 Linux 之外的类型（ELF、VxWorks、RTEMS，和 autostart=yes 时直接调入口的独立程序映像），走那些路径前要先手动 netfabric quiesce。
 *
 * 与以太网驱动的衔接（drivers/net/zx279131_eth.c，接口在 mach/zx279131-netfabric.h）：第 3 步的复位抽成 zx279131_netfabric_reset()，驱动初始化的第一步（原厂 pon_init 里调 pon_reset）用同一个函数，每调一次复位计数加 1，驱动看到计数变了就从头配置；board_quiesce_devices() 停机之前先置“已交出”，之后驱动的 start/send/recv 不再碰硬件。停机只在这里做：驱动不设 DM_FLAG_ACTIVE_DMA 与 DM_FLAG_OS_PREPARE（bootm_final 随后的 dm_remove_devices_active() 只移除带这两个标志的设备），remove 也不碰硬件：驱动没 probe 时（原厂 U-Boot 用过网口、自研 U-Boot 没用）这里同样要停。
 *
 * 寄存器块来自控制 DT 里 compatible = "zte,zx279131-netfabric" 的节点（reg-names "pp"、"sw"、"rst"，同本仓 OpenWrt 的 netfabric 节点，那边的驱动不碰复位，只列 pp 与 sw）与 zte,zx279131-topcrm 节点；缺任何一个就不做（QEMU 变体把它们指到 DRAM 之外的 RAM，供核对写入）。
 */

#include <bootm.h>
#include <command.h>
#include <stdio.h>
#include <vsprintf.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <asm/io.h>
#include <mach/zx279131-boot-control.h>
#include <mach/zx279131-netfabric.h>
#include "zx279131.h"

#define NF_TOPCRM_CLK		0x4c
#define NF_TOPCRM_CLK_BITS	GENMASK(14, 9)

#define NF_SMACS		4
#define NF_SW_SMAC(n)		(0x40000 * ((n) + 1))
#define NF_SMAC_RX_EN		BIT(0)
#define NF_SMAC_RX_FRAMES	0x780
#define NF_SW_RST		0x2c0004
#define NF_RST			0x4

#define NF_PP_BMU_CTRL		0x10000
#define NF_PP_DMA_RX_COUNT(q)	(0x18100 + 4 * (q))
#define NF_PP_DMA_RX_QUEUES	8

#define NF_DRAIN_US		1000
#define NF_RST_SW_US		400
#define NF_RST_US		800

struct zx279131_netfabric {
	uintptr_t topcrm, pp, sw, rst;
};

static unsigned int nf_resets;
static bool nf_handed_over;

static int zx279131_netfabric_get(struct zx279131_netfabric *nf)
{
	ofnode node = ofnode_by_compatible(ofnode_null(), "zte,zx279131-netfabric");
	static const char * const names[] = { "pp", "sw", "rst" };
	uintptr_t *bases[] = { &nf->pp, &nf->sw, &nf->rst };
	int i;

	nf->topcrm = zx279131_topcrm_base();
	if (!ofnode_valid(node) || !nf->topcrm)
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		int index = ofnode_stringlist_search(node, "reg-names", names[i]);
		fdt_addr_t addr = index < 0 ? FDT_ADDR_T_NONE : ofnode_get_addr_index(node, index);

		if (addr == FDT_ADDR_T_NONE)
			return -ENODEV;
		*bases[i] = (uintptr_t)addr;
	}
	return 0;
}

static bool zx279131_netfabric_clocked(const struct zx279131_netfabric *nf)
{
	return (readl((void *)(nf->topcrm + NF_TOPCRM_CLK)) & NF_TOPCRM_CLK_BITS) == NF_TOPCRM_CLK_BITS;
}

/* 原厂 pon_reset(-1)：RST_SW = 0（0x88009f10）、udelay(400)（0x88009f30）、RST = 0（0x88009f34）、两次 udelay(400)、RST_SW = RST = 0xffffffff（0x88009f60、0x88009f64）；原厂在写之前读两处打印，这里不读 */
void zx279131_netfabric_reset(uintptr_t sw, uintptr_t rst)
{
	writel(0, (void *)(sw + NF_SW_RST));
	udelay(NF_RST_SW_US);
	writel(0, (void *)(rst + NF_RST));
	udelay(NF_RST_US);
	writel(~0U, (void *)(sw + NF_SW_RST));
	writel(~0U, (void *)(rst + NF_RST));
	nf_resets++;
}

unsigned int zx279131_netfabric_resets(void)
{
	return nf_resets;
}

bool zx279131_netfabric_handed_over(void)
{
	return nf_handed_over;
}

int zx279131_netfabric_quiesce(void)
{
	struct zx279131_netfabric nf;
	bool held;
	int n;

	if (zx279131_netfabric_get(&nf))
		return -ENODEV;
	if (!zx279131_netfabric_clocked(&nf))
		return 0;
	held = readl((void *)(nf.sw + NF_SW_RST)) != ~0U || readl((void *)(nf.rst + NF_RST)) != ~0U;
	if (!held) {
		for (n = 0; n < NF_SMACS; n++)
			clrbits_le32((void *)(nf.sw + NF_SW_SMAC(n)), NF_SMAC_RX_EN);
		writel(0, (void *)(nf.pp + NF_PP_BMU_CTRL));
		udelay(NF_DRAIN_US);
	}
	zx279131_netfabric_reset(nf.sw, nf.rst);
	return held ? 2 : 1;
}

static const char *zx279131_netfabric_outcome(int ret)
{
	switch (ret) {
	case 1:
		return "PP DMA stopped (receive closed, PP/SW reset)";
	case 2:
		return "PP DMA stopped (blocks were held in reset, PP/SW reset only)";
	case 0:
		return "clock bits 9-14 not all set, PP/SW idle, nothing to stop";
	default:
		return "control DT has no usable zte,zx279131-netfabric (pp, sw, rst) or zte,zx279131-topcrm node, PP not stopped";
	}
}

/* bootm_final 打出 “Starting kernel ...” 之后调（其后还有 dm_remove_devices_active 与 boot_jump_linux 的清理和跳转）：先置“已交出”再停 PP DMA，再撤掉经选择存根进入时自动置的回原厂标记（boot_control.c，没经存根进入时什么都不做）。“已交出”要在两处打印之前置上：停机结果与撤标记各打一行，netconsole 开着时打印会经 eth_init() 调网卡驱动的 start，驱动看到这个标志就不再碰硬件 */
void board_quiesce_devices(void)
{
	int ret;

	nf_handed_over = true;
	ret = zx279131_netfabric_quiesce();

	if (ret)
		printf("netfabric: %s\n", zx279131_netfabric_outcome(ret));
	zx279131_boot_control_os_handoff();
}

#ifdef CONFIG_CMD_ZX279131_NETFABRIC
static void nf_show(const char *name, uintptr_t addr)
{
	printf("  %-22s %08lx = %08x\n", name, (ulong)addr, readl((void *)addr));
}

/*
 * 状态：时钟位总是读（TOPCRM 不在 PP/SW 的时钟域里）；时钟位全置上时再读两个复位寄存器（RST_SW 在 SW 的地址窗口里）与 SMAC、BMU、PP、DMA 的寄存器。基址寄存器（PP + 0xe8–0xfc，空闲表、两个池、描述符环与步长）的位置是对着原厂 U-Boot 亲验的；SMAC 的收帧计数（+0x780）、BMU 的状态字（+0x80–0x98、+0xdc）与 DMA 各队列的待收计数（只有队列 7 的 +0x1811c 原厂 U-Boot 读过，0xc048）的语义转录自原厂内核模块的反汇编，只作观测用；真机上置回在用口的收包位后来 200 个广播帧，那个口的收帧计数与队列 0 的计数各加 200（captures 同上），其余的没在真机上核过；已知读了有副作用的（BMU +0x0c–0x14、DMA +0x18/0x1c、+0xc014–0xc028、+0xc064/0xc068）不读。
 */
static void zx279131_netfabric_status(const struct zx279131_netfabric *nf)
{
	static const u16 bmu_status[] = { 0x80, 0x88, 0x90, 0x98, 0xdc };
	static const u8 pp_bases[] = { 0xe8, 0xec, 0xf0, 0xf4, 0xf8, 0xfc };
	char name[24];
	int i;

	nf_show("topcrm clk", nf->topcrm + NF_TOPCRM_CLK);
	if (!zx279131_netfabric_clocked(nf)) {
		printf("netfabric: clock bits 9-14 not all set, PP/SW idle, not reading further\n");
		return;
	}
	nf_show("rst_sw", nf->sw + NF_SW_RST);
	nf_show("rst", nf->rst + NF_RST);
	for (i = 0; i < NF_SMACS; i++) {
		snprintf(name, sizeof(name), "smac%d ctrl", i);
		nf_show(name, nf->sw + NF_SW_SMAC(i));
		snprintf(name, sizeof(name), "smac%d rx frames", i);
		nf_show(name, nf->sw + NF_SW_SMAC(i) + NF_SMAC_RX_FRAMES);
	}
	nf_show("bmu ctrl", nf->pp + NF_PP_BMU_CTRL);
	for (i = 0; i < ARRAY_SIZE(bmu_status); i++) {
		snprintf(name, sizeof(name), "bmu +%#x", bmu_status[i]);
		nf_show(name, nf->pp + NF_PP_BMU_CTRL + bmu_status[i]);
	}
	for (i = 0; i < ARRAY_SIZE(pp_bases); i++) {
		snprintf(name, sizeof(name), "pp +%#x", pp_bases[i]);
		nf_show(name, nf->pp + pp_bases[i]);
	}
	for (i = 0; i < NF_PP_DMA_RX_QUEUES; i++) {
		snprintf(name, sizeof(name), "dma rx count q%d", i);
		nf_show(name, nf->pp + NF_PP_DMA_RX_COUNT(i));
	}
}

static int do_netfabric(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	struct zx279131_netfabric nf;
	int ret;

	if (argc > 2)
		return CMD_RET_USAGE;
	if (zx279131_netfabric_get(&nf)) {
		printf("netfabric: control DT has no usable zte,zx279131-netfabric (pp, sw, rst) or zte,zx279131-topcrm node\n");
		return CMD_RET_FAILURE;
	}
	if (argc == 1 || !strcmp(argv[1], "status")) {
		zx279131_netfabric_status(&nf);
		return CMD_RET_SUCCESS;
	}
	if (strcmp(argv[1], "quiesce"))
		return CMD_RET_USAGE;
	ret = zx279131_netfabric_quiesce();
	printf("netfabric: %s\n", zx279131_netfabric_outcome(ret));
	return ret < 0 ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(netfabric, 2, 0, do_netfabric,
	   "ZX279131 packet processor and switch: status, stop DMA",
	   "[status] - clock and reset bits, SMAC/BMU/DMA counters, PP base registers\n"
	   "netfabric quiesce - close receive and reset PP/SW (what U-Boot does before booting an OS)");
#endif
