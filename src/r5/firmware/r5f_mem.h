/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5f_mem.h: R5: the fixed DDR regions, shared with the board's device tree.
 */
#ifndef R5F_MEM_H
#define R5F_MEM_H

#define R5F_TBS_PA_BOARD 0x3EC80000u
#define R5F_TBS_LEN 0x00080000u
#define R5F_FW_PA_BOARD 0x3ED00000u
#define R5F_FW_LEN 0x00040000u
#define R5F_SHM_PA_BOARD 0x3EF00000u
#define R5F_SHM_LEN 0x00100000u
#define R5F_SHM_LOG2 20u
#define R5F_STG_OFF 0x00040000u
#define R5F_STG_LEN 0x000C0000u
#define R5F_RES_LO_BOARD R5F_TBS_PA_BOARD                    /* [LO, HI): the R5 never maps a ring R / ring S buffer in here */
#define R5F_RES_HI_BOARD (R5F_SHM_PA_BOARD + R5F_SHM_LEN)

#define R5F_SHM_PA R5F_SHM_PA_BOARD
#define R5F_RES_LO R5F_RES_LO_BOARD
#define R5F_RES_HI R5F_RES_HI_BOARD

#define R5F_POW2(x) ((x) != 0u && ((x) & ((x) - 1u)) == 0u)
_Static_assert(R5F_POW2(R5F_TBS_LEN) && (R5F_TBS_PA_BOARD & (R5F_TBS_LEN - 1u)) == 0u, "r5tbs: MPU size / alignment");
_Static_assert(R5F_POW2(R5F_FW_LEN) && (R5F_FW_PA_BOARD & (R5F_FW_LEN - 1u)) == 0u, "r5fw: MPU size / alignment");
_Static_assert(R5F_POW2(R5F_SHM_LEN) && (R5F_SHM_PA_BOARD & (R5F_SHM_LEN - 1u)) == 0u, "r5shm: MPU size / alignment");
_Static_assert((1u << R5F_SHM_LOG2) == R5F_SHM_LEN, "r5shm: log2");
_Static_assert((R5F_SHM_PA & (R5F_SHM_LEN - 1u)) == 0u, "r5shm (this build): MPU alignment");
_Static_assert(R5F_TBS_PA_BOARD + R5F_TBS_LEN <= R5F_FW_PA_BOARD && R5F_FW_PA_BOARD + R5F_FW_LEN <= R5F_SHM_PA_BOARD, "regions overlap");
_Static_assert(R5F_RES_HI_BOARD <= 0x40000000u && R5F_RES_LO_BOARD >= 0x34000000u, "outside the checked low-DDR window");
_Static_assert(R5F_STG_OFF + R5F_STG_LEN == R5F_SHM_LEN && R5F_STG_OFF >= 0x40000u, "staging inside r5shm, after the s5 page");
#endif
