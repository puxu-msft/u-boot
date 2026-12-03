/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MACH_ZX279131_DDR_H
#define __MACH_ZX279131_DDR_H

/*
 * 中兴微 ZX279131 的 DDR 初始化，供自研 SPL 与返回式主机测试共用。
 * 序列与三档参数来自原厂 TPL 的 DDR 包装（devices/openwrt/zte-f7610m/docs/08-DDR-INIT.md §2，亲验字节）；只新增轮询超时与 PGSR0 错误位检查，不改变原厂 MMIO 的地址、读写类型与读改写语义。
 */
int zx279131_ddr_init(void);

#endif
