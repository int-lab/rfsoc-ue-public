/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_pdcch.h: PDCCH job of a slot, built from the published configuration: interface.
 */
/*   A53 (glue, UE_thread, knob):  r5c_pccfg_fill (ASN.1 part, under if_mutex)  ->  every slot: r5c_pc_learn(OAI's own
 *        DCI-config PDUs of the slot) = learn / re-check the per-search-space templates + predict the whole slot   ->
 *        publish (gen + slot) R5 (strobe of slot n-1 or n):  r5c_pc_apply(published cfg)  ->  r5c_pc_job(frame, slot,
 *        tag) = which search spaces (ue_dci_configuration's connected branch) + candidates (OAI's
 *        fill_dci_search_candidates / get_Y) + the glue's job compiler + the glue's verdict rules (first rejected SS,
 *        the symbol rule UE_FAB_V_SYMBOL)  ->  the 32-bit job words
 *
 * The same TU runs on the R5, the A53 (inside the glue: the predictor check) and x86 (tests). No OAI types in this API. */
#ifndef R5C_PDCCH_H
#define R5C_PDCCH_H
#include <stdint.h>
#include "r5c_pccfg.h"

#define R5C_PC_MAXW 512 /* = UE_PDCCH_JOB_MAXW = UE_FAB_W_PDCCH */

/* verdicts (= the glue's: ue_fab_jobs.h UE_FAB_V_*, reject codes 1..5, ue_pdcch_auth.h UE_FAB_V_SYMBOL) */
enum { R5C_PCV_OK = 0, R5C_PCV_OVERFLOW = 100, R5C_PCV_BAD_INPUT = 101, R5C_PCV_NO_CELL = 102 };

/* r5c_pc_job / r5c_pc_slot refusals (< 0: the R5 issues nothing for this slot, the A53's path) */
enum { R5C_PCR_SCOPE = -1, R5C_PCR_NOCFG = -2, R5C_PCR_TMPL = -3, R5C_PCR_ASSERT = -4, R5C_PCR_MAX = -5 };

typedef struct {
  uint32_t n_apply, n_apply_bad, n_jobs, n_empty, n_ref_scope, n_ref_tmpl, n_ref_assert, n_ref_nocfg;
  uint32_t n_log_e, n_assert_line;
  /* learner (A53) */
  uint32_t l_slots, l_exact, l_learn, l_tchange, l_count_miss, l_cand_miss, l_scope, l_nocfg;
} r5c_pc_cnt_t;

/* the state: the applied configuration + OAI objects rebuilt from it (R5: static storage; ~13 KB) */
typedef struct r5c_pc r5c_pc_t;
r5c_pc_t *r5c_pc_state(void);          /* the TU's one instance (no malloc on the R5) */
size_t r5c_pc_state_size(void);

/* apply a published configuration (checks magic / ver / csum; rebuilds the search-space objects). 0 = ok, else -1 bad
   header / csum, -2 inconsistent indices. The previous configuration stays on failure. */
int r5c_pc_apply(r5c_pc_t *st, const r5c_pccfg_t *c);
const r5c_pccfg_t *r5c_pc_cfg(const r5c_pc_t *st);

/* the slot's DCI-config PDUs as OAI's connected-mode ue_dci_configuration makes them (static template + candidates).
   ss_idx (optional) gets the ss[] index of each. Returns n >= 0 or R5C_PCR_*. */
int r5c_pc_slot(r5c_pc_t *st, int frame, int slot, r5c_pcrel_t *out, int8_t *ss_idx, int max);

/* the whole chain: slot -> job words (w[R5C_PC_MAXW]). Returns the number of words (0 = no search space in this slot: no job,
   as the glue sends none) or R5C_PCR_*; *verdict = the glue's verdict (0 = send). */
int r5c_pc_job(r5c_pc_t *st, int frame, int slot, uint32_t tag, uint32_t *w, int *verdict);

/* the glue's PDCCH job from a given list (the compiler + verdict + symbol rule): used by the A53 side and the tests */
int r5c_pc_job_from(const r5c_pcrel_t *rel, int n, int frame, int slot, int sym, uint32_t tag, uint32_t *w, int *verdict);

/* A53 learner: OAI's own list of slot (frame, slot) -> learn missing templates, replace changed ones (*changed = 1: publish a
   new generation), and check the prediction (dispatch count + candidates). The configuration lives in st (r5c_pc_cfg).
   Returns 1 = the R5 would have produced exactly OAI's list with the templates it had (before this slot), 0 = not (learned /
   changed / miss), < 0 = R5C_PCR_*. */
int r5c_pc_learn(r5c_pc_t *st, int frame, int slot, const r5c_pcrel_t *oai, int n, int *changed);
/* the A53 replaces the ASN.1 part (new snapshot) keeping learned templates of search spaces whose ASN.1 part is unchanged when
   crnti, spf and mac_applies (no MAC configuration apply since) are unchanged; else every template is re-learned. Returns 1 if
   anything changed (= a new generation to publish), 0 if not, -2 on bad indices. */
int r5c_pc_resnap(r5c_pc_t *st, const r5c_pccfg_t *snap);

const r5c_pc_cnt_t *r5c_pc_counters(const r5c_pc_t *st);
/* the field-by-field comparison the learner and the tests use (static part; candidates compared separately) */
int r5c_pcstat_eq(const r5c_pcstat_t *a, const r5c_pcstat_t *b);

/* Hand-over: what the R5 tells the A53 per issued slot. Shadow: posted on the SHADOW ring, the A53
  compares hash / nw / verdict with its own job of that slot. Authority: the same record tells the A53 the TAG
  the fabric will echo in the slot's DCI group (the comparator / P12 match groups by job id, ue_pdcch_cmp.c
  pc_board), so the A53 registers the R5's tag instead of drawing its own. */
typedef struct {
  uint32_t abs_slot;          /* (hfn * 1024 + frame) * spf + slot */
  uint32_t tag;               /* header word H2 of the issued job (ue_pdcch_job.h) */
  uint32_t hash;              /* word FNV-1a over the job words (r5c_pc_words_hash) */
  uint32_t gen;               /* the configuration generation used */
  int16_t nw, verdict;        /* nw < 0: refused (R5C_PCR_*) */
  uint32_t t_issue;           /* R5 system counter (low 32 bits) when the words were complete */
} r5c_pc_issued_t;            /* 24 B */
_Static_assert(sizeof(r5c_pc_issued_t) == 24, "r5c_pc_issued_t layout");
static inline uint32_t r5c_pc_words_hash(const uint32_t *w, int n)
{
  uint32_t h = 2166136261u;
  for (int i = 0; i < n; i++)
    h = (h ^ w[i]) * 16777619u;
  return h;
}
#endif
