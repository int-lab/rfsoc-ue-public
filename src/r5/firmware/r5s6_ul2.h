/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_ul2.h: R5: uplink data path, interface.
 */
/* the R5's UL-2 SHADOW. Layout + protocol: r5s6_shm.h. Called from the UL-1 shadow (r5s5_ul.c -DR5S_UL2: every UL-1
 * record of a C-RNTI DCI 0_1 grant + the end of each DCI group) and from the firmware's main loop when ring R had
 * nothing to do (r5s6_idle: ONE bounded step per call - import chunk / pack / one segment copy / check-word chunk /
 * record post / background check word). Placed in the OCM with the UL-1 code (r5_tcm4_s6.ld). The R5 NEVER writes a
 * ring-S frame here: this module has no ring-S / PL pointer at all (build: PL scan + undefined-symbol list);
 * k[R5S6_K_UL_FRAMES_WRITTEN] is the runtime counter that must stay 0 (only r5s6_rs_ul_publish could raise it, and
 * the shadow never calls it). */
#ifndef R5S6_UL2_H
#define R5S6_UL2_H
#include <stdint.h>
#include "ue_r5mb.h"
#include "r5u_ctl.h"
#include "r5s6_page.h"
#include "r5s6_shm.h"

typedef struct {
  uint64_t (*now)(void); /* the system counter (100 MHz) */
  uint32_t (*cyc)(void); /* the R5 cycle counter */
  void (*work)(int kind, uint32_t bytes);
} r5s6_plat_t;

/* shm = the carve-out (the first 256 KiB + the UL-2 area), len = its length; returns R5S6_ST_* (OFF = the UL-2 part is not running)
  store = the HARQ TB store R5U2_NPID x R5U2_TB_MAX, R5-private; the board image: r5tbs 0x3EC80000 Normal-WB, MPU
  region 4 */
int r5s6_init(const r5s6_plat_t *p, uint8_t *shm, uint32_t len, uint8_t *store, r5mb_tx_t *shd2);
/* one UL-1 record (r5u_on_dci's output, rc OK = a C-RNTI DCI 0_1 grant) of the DCI group at PDCCH slot (sfn, sl); T = T(sfn, sl) */
void r5s6_grant(const r5u_pusch_shd_t *s, int sfn, int sl, uint64_t T, int have_T);
/* the end of a DCI group (every C-RNTI UL DCI of slot (sfn, sl) went through r5s6_grant): dci_upto; T = T(sfn, sl) when known */
void r5s6_group_done(int sfn, int sl, uint64_t T, int have_T);
/* results in the r5s6 page k[R5S6_K_S7_MB_*], ns per KiB at mhz MHz CPU cycles; also logged by the caller */
void r5s6_mbench(uint32_t mhz);
void r5s6_desk_unguarded(int on);
void r5s6_desk_hold(int n);
void r5s6_desk_seed(uint32_t phit, uint32_t pmiss);
/* UL grant first - the core: m = r5s9_group_begin(t_seen) at a DCI group's start; m != 0 -> UL-1 (r5s5_core_group)
  before the PDSCH chain, then r5s9_serve(T, have_T, m) (the grants' pack + copy at once, bounded) */
int r5s9_group_begin(uint64_t t_seen);
void r5s9_serve(uint64_t T, int have_T, int mode);
void r5s9_desk_ulf(int m);
/* one main-loop step (1 = did something) */
int r5s6_idle(void);
/* the only ring-S UL publish entry point: refuses and counts (never called by the shadow; the counter must stay 0) */
int r5s6_rs_ul_publish(void);
#endif
