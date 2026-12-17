/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s3_tm.h: R5: PDCCH templates, interface.
 */
#ifndef R5S3_TM_H
#define R5S3_TM_H
#include <stdint.h>
#include "r5s1_ext.h"
#include "r5t_tmpl.h"

#include "r5s3_page.h"

typedef struct {
  r5s1_t *x;
  volatile r5s3_page_t *pg;
  uint32_t (*cyc)(void);
  uint32_t tm_gen, tm_have, n_chunk_bad;
  uint32_t last_pc_abs, have_last;
} r5s3_t;

void r5s3_init(r5s3_t *t, r5s1_t *x, uint8_t *shm, uint32_t (*cyc)(void));
/* CTL2 messages the r5s1 extension does not know (its ctl2_other hook): 1 = a TMCFG message (handled), 0 = not ours */
int r5s3_ctl2(r5s3_t *t, uint32_t type, const void *pl, int n);
/* the r5s2 pc_job hook: the R5 decided slot abs's PDCCH job (the issue frontier for the late-generation accounting) */
static inline void r5s3_pc_issued(r5s3_t *t, uint32_t abs) { t->last_pc_abs = abs, t->have_last = 1; }
#endif
