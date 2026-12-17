/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s1_ext.h: R5: PDCCH and HARQ-ACK jobs, interface.
 */
/* Same source on the R5 (ue_r5_s1.elf) and x86. Hooked into the r5s core through r5s_hooks_t.
 * 
 *
 *   CTL2 (A53 -> R5): PCCFG chunks + ACTIVE, ULCFG chunks + ACTIVE (r5c_ulcfg_t), UCIPART (r5c_ucipart_t, the A53's
 *                     SR / CSI part of a PUCCH occasion) strobe of slot n -> PDCCH job of slot n + 1 (r5c_pc_job, tag
 *                     0) -> SHD2 R5C_T_PDCCH_SHADOW (r5s1_pc_shd_t: hash with the tag word zeroed, nw / refusal,
 *                     verdict, generation, lead before T(n + 1)) each decided DCI -> served (OK, or refused for a
 *                     CSI-RS slot: k1_live's rule) -> r5c_k1_dl (OAI's set_harq_status)
 *   watermark P       -> every occasion s <= P + kmin is complete (all DCIs that can point at it are in): r5c_k1_occasion with the
 *                        A53's UCIPART of s if it is there, else the HARQ-only part (part_used 0) -> SHD2 R5C_T_K1_SHADOW
 *                        (only occasions with a pending HARQ entry or an SR / CSI part; the rest are counted as k1_skip)
 * Test hooks (ref_*): the x86 co-simulation runs OAI's REAL code on exactly the same calls (lockstep reference). */
#ifndef R5S1_EXT_H
#define R5S1_EXT_H
#include <stdint.h>
#include "r5s_core.h"
#include "r5s1_page.h"
#include "r5c_pdcch.h"
#include "r5c_k1.h"

#ifndef R5S_HOOKS
#error "the S1 extension needs the S0 core built with -DR5S_HOOKS"
#endif

typedef struct {
  uint8_t *buf, *pend;
  uint32_t size, magic_ok;
  uint32_t asm_gen, asm_have, pend_slot, pend_on, cur_gen;
  uint32_t n_chunk, n_restart, n_reject, n_applied, n_apply_fail;
} r5s1_asm_t;

typedef struct {
  uint32_t (*cyc)(void);                       /* R5 cycle counter (x86: 0) */
  void *ref_ctx;
  void (*ref_dl)(void *ctx, int frame, int slot, int pid, int cw, const r5c_k1_dci_t *d, uint32_t tag, int rc_r5);
  void (*ref_occ)(void *ctx, const r5c_ucipart_t *a, const r5c_k1_out_t *o_r5);
  void (*ref_ulcfg)(void *ctx, const r5c_ulcfg_t *c, int rc_r5);
  void (*on_pc)(void *ctx, const r5s1_pc_shd_t *p, const uint32_t *w);
#ifdef R5S_S2
  /* the PDCCH job's tag, the decided job (nw <= 0: refused / empty), CTL2 messages the r5s1 extension does not know
    (R5S2_T_RINGS) */
  void *s2_ctx;
  uint32_t (*pc_tag)(void *ctx, uint32_t a20);
  void (*pc_job)(void *ctx, uint32_t a20, uint32_t abs, int nw, int verdict, const uint32_t *w, uint64_t T);
  void (*ctl2_other)(void *ctx, uint32_t type, const void *pl, int n);
#endif
} r5s1_plat_t;

#define R5S1_NPART 64
#define R5S1_NPEND 64
typedef struct {
  r5s_t *s;
  const r5s1_plat_t *p;
  r5s_hooks_t hk;
  uint8_t *shm;
  r5s1_ext_t *eh;
  r5mb_rx_t ctl2;
  r5mb_tx_t shd2;
  r5s1_asm_t pc_as, ul_as;
  r5c_pc_t *pc;
  int pc_ok, ul_ok;
  uint32_t tagseq;
  /* K1 occasion bookkeeping */
  int have_w, have_occ;
  uint32_t wm;                                 /* watermark: every DCI group of a slot <= wm is processed */
  uint32_t occ_next;                           /* the next occasion slot to consider */
  struct { uint32_t abs, n; } pend[R5S1_NPEND]; /* served DCIs pointing at slot abs (= the HARQ entries the occasion will find) */
  struct { r5c_ucipart_t a; uint32_t a20, valid; } part[R5S1_NPART];
  /* timing */
  uint32_t cyc_grp0, busy_cyc, have_slot;
  uint32_t pc_hash, k1_hash;
  r5s1_stats_t st;
  uint64_t cyc_sum[R5S1_NLAT];
  uint32_t cyc_n[R5S1_NLAT], cyc_min[R5S1_NLAT];
} r5s1_t;

/* after r5s_init: format the extension (header, CTL2, SHD2, stats; magic last) and hook into the core */
void r5s1_init(r5s1_t *x, r5s_t *s, const r5s1_plat_t *p);
/* the extension's main-loop step (CTL2 drain); call next to r5s_poll */
void r5s1_poll(r5s1_t *x);
void r5s1_export(r5s1_t *x);
extern const char *const r5s1_k_names[R5S1_K_N];
#endif
