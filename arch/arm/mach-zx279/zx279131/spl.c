// SPDX-License-Identifier: GPL-2.0
/* ZX279131 SPL 板级入口：DDR 初始化后，生产尾段走原厂 U-Boot proper 的只读 NAND 机制代理，入口 C 走 legacy YMODEM 主路径；热态 DDR 测试件不在这里做 DDR 初始化，由 spl_ddr_iram_test.c 的 harness 调被测例程。 */

#include <config.h>
#include <hang.h>
#include <image.h>
#include <init.h>
#include <linux/errno.h>
#include <linux/sizes.h>
#include <spl.h>

#include "ddr.h"
#include "spl_console.h"
#include "spl_ddr_iram_test.h"
#include "spl_jump.h"
#include "spl_sfc.h"
#include "spl_watchdog.h"
#include "spl_ymodem.h"

#define SPL_VENDOR_NAND_OFFSET	0x20000U
#define SPL_VENDOR_NAND_LENGTH	0x65000U
#define SPL_VENDOR_NAND_DDR	0x87fff800U
#define SPL_VENDOR_PREFIX_IRAM	0x208800U
#define SPL_VENDOR_PREFIX_DDR	0x88000000U
#define SPL_VENDOR_PREFIX_SIZE	0x2000U
#define SPL_VENDOR_ENTRY		0x88003bd0U
#define SPL_YMODEM_CAPACITY	(SZ_4M - SZ_512K)

#if IS_ENABLED(CONFIG_SPL_ZX279131_BOOT_NAND)
static void spl_boot_vendor_nand(void)
{
	int ret;

	ret = spl_sfc_init();
	if (ret)
		goto fail;
	ret = spl_sfc_read(SPL_VENDOR_NAND_OFFSET, (void *)(uintptr_t)SPL_VENDOR_NAND_DDR, SPL_VENDOR_NAND_LENGTH);
	if (ret)
		goto fail;
	memcpy((void *)(uintptr_t)SPL_VENDOR_PREFIX_DDR, (const void *)(uintptr_t)SPL_VENDOR_PREFIX_IRAM, SPL_VENDOR_PREFIX_SIZE);
	spl_console_puts("jump vendor U-Boot\r\n");
	spl_jump_to(SPL_VENDOR_ENTRY);
fail:
	spl_console_puts("vendor NAND boot failed\r\n");
	hang();
}
#endif

#if IS_ENABLED(CONFIG_SPL_ZX279131_BOOT_YMODEM)
static void spl_boot_ymodem(void)
{
	struct legacy_img_hdr *header = (void *)(uintptr_t)CONFIG_SYS_LOAD_ADDR;
	size_t received = 0;
	int ret = spl_ymodem_load(header, SPL_YMODEM_CAPACITY, &received);

	if (ret)
		goto fail;
	if (!image_check_magic(header) || image_get_comp(header) != IH_COMP_NONE ||
	    image_get_size(header) > SPL_YMODEM_CAPACITY - sizeof(*header) ||
	    image_get_size(header) + sizeof(*header) > received || image_get_load(header) != CONFIG_SYS_LOAD_ADDR ||
	    image_get_ep(header) != CONFIG_SYS_LOAD_ADDR) {
		spl_console_puts("ymodem: invalid legacy image\r\n");
		goto fail;
	}
	spl_console_puts("ymodem: jump ");
	spl_console_puthex(image_get_ep(header));
	spl_console_puts("\r\n");
	spl_jump_to(image_get_ep(header));
fail:
	hang();
}
#endif

u32 spl_boot_device(void)
{
	return BOOT_DEVICE_NONE;
}

void board_init_f(ulong dummy)
{
	int ret;

	(void)dummy;
	spl_watchdog_feed();
	/* 热态 DDR 测试件：DRAM 已由上一级初始化并在用，这里只确认 EL3、装 iRAM 陷阱，被测例程由 spl_board_init() 里的 harness 调用 */
	if (IS_ENABLED(CONFIG_SPL_ZX279131_DDR_IRAM_TEST)) {
		ddr_iram_test_prepare();
		return;
	}
	/* 生产尾段沿用前缀的 0x209000 向量；入口 C 沿用 ROM 的 0x20d000 安全陷阱。 */
#if IS_ENABLED(CONFIG_SPL_ZX279131_BOOT_YMODEM)
	asm volatile("ldr x0, =0x20d000" ::: "x0");
#else
	asm volatile("ldr x0, =0x209000" ::: "x0");
#endif
	asm volatile("msr vbar_el3, x0\n\tisb" ::: "memory");
	ret = zx279131_ddr_init();
	if (ret)
		hang();
}

void spl_board_init(void)
{
	spl_watchdog_feed();
#if IS_ENABLED(CONFIG_SPL_ZX279131_BOOT_NAND)
	spl_boot_vendor_nand();
#elif IS_ENABLED(CONFIG_SPL_ZX279131_BOOT_YMODEM)
	spl_boot_ymodem();
#elif IS_ENABLED(CONFIG_SPL_ZX279131_DDR_IRAM_TEST)
	ddr_iram_test_run();
#else
#error "SPL 变体必须选择 NAND 机制代理、YMODEM 主路径或热态 DDR 测试 harness"
#endif
	hang();
}
