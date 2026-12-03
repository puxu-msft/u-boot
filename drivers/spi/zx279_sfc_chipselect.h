/* SPDX-License-Identifier: GPL-2.0 */
/* ZX279 SFC 的 DT 片选元组校验；不包含外部头，供 U-Boot 驱动与主机纯逻辑自测共用。 */
#ifndef __ZX279_SFC_CHIPSELECT_H
#define __ZX279_SFC_CHIPSELECT_H

static inline int zx_sfc_chipselect_valid(unsigned int offset, unsigned int mask)
{
	return mask && !(mask & (mask - 1)) && !(offset & 3);
}

static inline int zx_sfc_chipselect_in_range(unsigned int offset, unsigned int size)
{
	return offset <= size && size - offset >= 4;
}

static inline unsigned int zx_sfc_chipselect_select(unsigned int value, unsigned int mask)
{
	return value & ~mask;
}

#endif
