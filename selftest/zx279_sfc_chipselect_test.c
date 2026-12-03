// SPDX-License-Identifier: GPL-2.0
/* 片选元组纯逻辑自测；不包含 U-Boot 驱动，不访问硬件。 */
#include "drivers/spi/zx279_sfc_chipselect.h"

#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)

int main(void)
{
	CHECK(zx_sfc_chipselect_valid(0x2c, 0x20000000));
	CHECK(!zx_sfc_chipselect_valid(0x2d, 0x20000000));
	CHECK(!zx_sfc_chipselect_valid(0x2c, 0));
	CHECK(!zx_sfc_chipselect_valid(0x2c, 0x20000001));
	CHECK(!zx_sfc_chipselect_valid(0x2c, 0x30000000));
	CHECK(zx_sfc_chipselect_in_range(0x2c, 0x100));
	CHECK(zx_sfc_chipselect_in_range(0xfc, 0x100));
	CHECK(!zx_sfc_chipselect_in_range(0x100, 0x100));
	CHECK(!zx_sfc_chipselect_in_range(0x104, 0x100));
	CHECK(!zx_sfc_chipselect_in_range(0x2c, 0));
	CHECK(zx_sfc_chipselect_select(0xffffffff, 0x20000000) == 0xdfffffff);
	CHECK(zx_sfc_chipselect_select(0, 0x20000000) == 0);
	CHECK(zx_sfc_chipselect_select(0x12345678, 1) == 0x12345678);
	return 0;
}
