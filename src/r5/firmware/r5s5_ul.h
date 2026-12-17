/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s5_ul.h: R5: PUSCH job of an uplink grant, interface.
 */
#ifndef R5S5_UL_H
#define R5S5_UL_H
#include <stdint.h>
#include "ue_r5mb.h"
#include "r5c_dci.h"
#include "r5s5_page.h"

typedef struct {
  uint64_t (*now)(void);   /* the system counter (100 MHz) */
  uint32_t (*cyc)(void);   /* the R5 cycle counter */
} r5s5_plat_t;

void r5s5_init(const r5s5_plat_t *p, r5s5_page_t *pg, r5mb_tx_t *shd2);
int r5s5_ctl2(uint32_t type, const void *pl, int n);
/* one decoded DCI group (sfn / sl = its PDCCH slot, abs = the R5's absolute slot; T = T(abs) when have_T); mode = the core's mode
   (records are posted in SHADOW only) */
void r5s5_group(uint32_t abs, int sfn, int sl, const r5c_dci_in_t *din, int nd, uint32_t mode, uint64_t T, int have_T);
#endif
