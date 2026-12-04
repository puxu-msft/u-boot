/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ZX279131_SPL_JUMP_H
#define __ZX279131_SPL_JUMP_H

#include <linux/types.h>

/* spl_jump.S：保持 EL3，清 SCTLR_EL3/EL2/EL1 的 M/C/I，按 set/way 清并失效 D-cache 到 LoC、ic iallu 后 br 到 entry，不返回 */
void spl_jump_to(u32 entry);

#endif
