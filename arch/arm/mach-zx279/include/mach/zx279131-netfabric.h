/* SPDX-License-Identifier: GPL-2.0 */
/*
 * 中兴微 ZX279131 网络 fabric（包处理器 PP 与交换 SW）的复位与交出前停机（arch/arm/mach-zx279/zx279131/netfabric.c），由以太网驱动 drivers/net/zx279131_eth.c 共用：驱动初始化的第一步与交给 OS 前的停机是同一个复位函数。
 */
#ifndef __MACH_ZX279131_NETFABRIC_H
#define __MACH_ZX279131_NETFABRIC_H

#include <linux/types.h>

/*
 * 照原厂 pon_reset(-1) 整体复位 PP 与交换（原厂运行地址 0x88009ed0，文件偏移 0xa6d0）：RST_SW（sw 段 +0x2c0004）写 0、等 400 µs，RST（rst 段 +0x4）写 0、等 800 µs，再把两处都写回 0xffffffff。sw、rst 是控制 DT netfabric 节点 "sw"、"rst" 两段的基址。每调一次复位计数加 1。
 */
void zx279131_netfabric_reset(uintptr_t sw, uintptr_t rst);

/* 复位计数：zx279131_netfabric_reset() 每调一次加 1。驱动记下初始化完成时的值，变了就说明 PP 与交换已被复位（netfabric quiesce 命令），收发前要从头配置 */
unsigned int zx279131_netfabric_resets(void);

/* 停住 PP 的 DMA：关收包再整体复位。返回 1 关了收包再复位；2 有子块正按住复位，只做了整体复位；0 时钟位没全置上（PP 闲着，什么都没写）；-ENODEV 控制 DT 缺 netfabric 或 TOPCRM 节点 */
int zx279131_netfabric_quiesce(void);

/* 交给 OS 的停机已经做过（board_quiesce_devices() 置位，之后不再清）。网卡驱动据此拒绝再起与收发：交出前最后几行 netconsole 输出会经 eth_init() 调驱动的 start，不拦就会在停机之后把 PP 的 DMA 重新打开 */
bool zx279131_netfabric_handed_over(void);

#endif
