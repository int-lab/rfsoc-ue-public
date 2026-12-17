/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_derive.h: Derivation of the uplink-grant tables: interface.
 */
/* F-PUSCH: the board's tables for OAI's live configuration. Compiled in OAI's context (the host tree's
 * MAC headers) and linked into nr-uesoftmodem with the glue.
 *  - fph_derive: on a SHADOW of the live MAC (fph_probe), fp_gen.c's own derive_cfg: field maps, TDA / DMRS / MCS /
 *    antenna-port / precoding tables, pcmax, slot types; plus the LC table from OAI's lc_ordered_list, the arm-check
 *    inputs only the derivation knows (PUSCH-last / PUCCH-first symbol, CBG / PT-RS / SRI) and gen = a hash of
 *    everything the board's tables hold (c2's dynamic inputs excluded: pathloss moves every slot).
 *  - fph_selftest: the arm-time self-test: random UL payloads per context through OAI's extraction on a shadow vs the
 *    board's field maps (fp_get's formula). Both run OAI's DCI path on the shadow with fph_probing = 1 in this
 *    thread: every OAI-side hook of the glue reached from that path must take its probe answer (H1 k2ok -> 1: the
 *    probe sees the grant as the board would serve it; H2 -> 0, no record; the K1/K2 split / SI stashes -> nothing). The caller
 *    holds the live MAC's if_mutex (config not replaced while the shadow shares it). */
#ifndef FPH_DERIVE_H
#define FPH_DERIVE_H
#include "LAYER2/NR_MAC_UE/mac_defs.h"
#include "ue_fpusch.h"

extern __thread int fph_probing; /* 1 while this thread runs OAI's DCI path on a probe shadow */

typedef struct {
  fp_cfg_t cfg;         /* the tables (c2 fields: OAI's values at derivation time, not part of gen) */
  uint32_t bad;         /* derive_cfg's probe failures (must be 0 to arm) */
  uint32_t gen;         /* hash of the table content (never 0) */
  int pusch_last_sym;   /* max S + L - 1 over every valid TDA of every valid context (-1: none) */
  int pucch_first_sym;  /* min startingSymbolIndex over the dedicated PUCCH resources (0 = no dedicated PUCCH config: refuse) */
  int cbg, ptrs, sri;   /* the DCI 0_1 field map has CBGTI / PTRS-DMRS / SRI bits, or the PUSCH config has a PT-RS */
  int state_changed;    /* the shadow's MAC / RA state moved during the probe (a probe started an RA: tables not trusted) */
  int n_lc;
  double ms;            /* time of the derivation */
} fph_derived_t;

/* 0 ok (out filled), -1 no shadow (no memory / no cell) */
int fph_derive(const NR_UE_MAC_INST_t *live, int n_rb_ul, fph_derived_t *out);
/* the hash of the table content (cfg with the c2 inputs zeroed) */
uint32_t fph_tables_gen(const fp_cfg_t *cfg);
/* n random payloads per valid context through OAI's extraction on a shadow vs cfg's field maps; returns the number that differ
   (0 = pass), -1 no shadow. *n_out = payloads tried, *ms = time */
long fph_selftest(const NR_UE_MAC_INST_t *live, const fp_cfg_t *cfg, uint64_t seed, int n_per_ctx, long *n_out, double *ms);
/* the arm inputs OAI's UL BWP config decides. srs_active: an SRS resource set / resource that is periodic or
  semi-persistent (the UE sends SRS without a DCI). OAI's gNB ALWAYS sends an SRS-Config: with do_SRS "none" (the tested
  cell) it is one APERIODIC set that only a DCI SRS request != 0 triggers - the board refuses such UL grants per
  grant and OAI's gNB never sets it in DCI 1_1 (prepare_dci_X1). The first live shadow run never armed on the old
  rule srs_Config != NULL. */
typedef struct {
  int srs_present;      /* an SRS-Config exists (informative) */
  int srs_active;       /* -> fph_armcfg_t.srs_configured */
  int uci_on_pusch, delta_mcs, tp_enabled, pwr_other;
} fph_oaicfg_t;
void fph_oai_cfg(const NR_UE_UL_BWP_t *bwp, fph_oaicfg_t *o);
/* c2 = OAI's PUSCH power inputs for a C-RNTI grant, BOTH branches of get_pusch_tx_power_ue (nr_ue_power_procedures.c
  :424): with p0-AlphaSets AND p0-NominalWithGrant: P_O = p0-NominalWithGrant + set[0].p0, alpha = set[0].alpha (1
  if absent); else OAI's fallback: P_O = OAI's ra_preamble_rx_target_power (its last RA, ramping included) +
  msg3-DeltaPreamble (+ set[0].p0 when sets exist), alpha = msg3-Alpha (1 if absent). f = mac->f_b_f_c (OAI's
  delta_pusch is 0, sched :808; tpc-Accumulation refuses, pwr_other).
  a_pl = floor(alpha * PL), a_nonint = alpha < 1. Returns 0, or -1 when the result is outside c2 (no UL BWP,
  p0-AlphaSets present but empty, P_O outside c2's int8). */
int fph_c2_pwr(NR_UE_MAC_INST_t *mac, int *p_o_pusch, int *a_pl, int *a_nonint, int *f_pc);
#endif
