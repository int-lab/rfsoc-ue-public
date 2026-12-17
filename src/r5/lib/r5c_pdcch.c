/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_pdcch.c: PDCCH job of a slot, built from OAI's own search-space code.
 */
/* This TU = the shim around verbatim text plus
 *   - a reduced ASN.1 NR_SearchSpace_t with OAI's member names
 *   - the connected-mode dispatch of ue_dci_configuration (nr_ue_dci_configuration.c:594-628, re-stated: it reads the whole
 *     MAC) and config_dci_pdu's "no candidates -> no PDU" rule; the host test runs OAI's REAL ue_dci_configuration against it,
 *   - ue_fab_pdcch's verdict rules (ue_fab_jobs.c:129-149) + the glue's symbol rule call (ue_fab.c gs_pre_body),
 *   - the A53 learner (r5c_pc_learn) and the snapshot merge (r5c_pc_resnap). */
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "r5c_pdcch.h"

#define get_Y r5p_get_Y
#define find_aggregation_candidates r5p_find_aggregation_candidates
#define get_monitoring_period_offset r5p_get_monitoring_period_offset
#define is_ss_monitor_occasion r5p_is_ss_monitor_occasion
#define ue_pdcch_job_compile r5p_ue_pdcch_job_compile
#define pa_symbol_rule_words r5p_pa_symbol_rule_words

/* ---- LOG / AssertFatal */
static jmp_buf g_jb;
static int g_in_oai;
static uint32_t g_log_e;
static int g_assert_line;
static void r5p_assert(int line)
{
  g_assert_line = line;
  if (g_in_oai)
    longjmp(g_jb, 1);
  for (;;) {
  }
}
#define LOG_E(c, ...) (g_log_e++)
uint32_t r5c_pc_log_e(void) { return g_log_e; }
#define LOG_T(c, ...) do { } while (0)
#define AssertFatal(cond, ...) do { if (!(cond)) r5p_assert(__LINE__); } while (0)

/* ---- reduced ASN.1 (OAI's NR_SearchSpace.h member names; values checked by the host test: r5c_pc_consts) */
typedef long NR_SearchSpaceId_t;
typedef long NR_ControlResourceSetId_t;
typedef int NULL_t;
typedef uint16_t rnti_t;
typedef enum {
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_NOTHING, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl2, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl4,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl5, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl8,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl10, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl16,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl20, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl40,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl80, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl160,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl320, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl640,
  NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1280, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl2560
} NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR;
enum { NR_SearchSpace__nrofCandidates__aggregationLevel1_n0 = 0, NR_SearchSpace__nrofCandidates__aggregationLevel2_n0 = 0,
       NR_SearchSpace__nrofCandidates__aggregationLevel4_n0 = 0, NR_SearchSpace__nrofCandidates__aggregationLevel8_n0 = 0,
       NR_SearchSpace__nrofCandidates__aggregationLevel16_n0 = 0 };
typedef enum { NR_SearchSpace__searchSpaceType_PR_NOTHING, NR_SearchSpace__searchSpaceType_PR_common,
               NR_SearchSpace__searchSpaceType_PR_ue_Specific } NR_SearchSpace__searchSpaceType_PR;
typedef struct NR_SearchSpace {
  NR_SearchSpaceId_t searchSpaceId;
  NR_ControlResourceSetId_t *controlResourceSetId;
  struct NR_SearchSpace__monitoringSlotPeriodicityAndOffset {
    NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR present;
    union { NULL_t sl1; long sl2, sl4, sl5, sl8, sl10, sl16, sl20, sl40, sl80, sl160, sl320, sl640, sl1280, sl2560; } choice;
  } *monitoringSlotPeriodicityAndOffset;
  long *duration;
  struct NR_SearchSpace__nrofCandidates {
    long aggregationLevel1, aggregationLevel2, aggregationLevel4, aggregationLevel8, aggregationLevel16;
  } *nrofCandidates;
  struct NR_SearchSpace__searchSpaceType {
    NR_SearchSpace__searchSpaceType_PR present;
    union { void *common, *ue_Specific; } choice;
  } *searchSpaceType;
} NR_SearchSpace_t;

#include "../oai/oai_pc_types.inc"
#include "../oai/oai_pc_code.inc"

/* ---- state */
struct r5c_pc {
  int have;
  r5c_pccfg_t cfg;
  NR_SearchSpace_t ss[R5C_PC_MAXSS];
  NR_ControlResourceSetId_t cset[R5C_PC_MAXSS];
  long dur[R5C_PC_MAXSS];
  struct NR_SearchSpace__monitoringSlotPeriodicityAndOffset po[R5C_PC_MAXSS];
  struct NR_SearchSpace__nrofCandidates nc[R5C_PC_MAXSS];
  struct NR_SearchSpace__searchSpaceType ty[R5C_PC_MAXSS];
  fapi_nr_dl_config_dci_dl_pdu_rel15_t tf[R5C_PC_MAXSS]; /* templates, FAPI form */
  fapi_nr_dl_config_dci_dl_pdu_rel15_t rel[R5C_PC_MAXSS]; /* the slot's list */
  ue_pdcch_job_t job;
  r5c_pc_cnt_t k;
};
static r5c_pc_t g_st;
/* the re-declared constants, compared with OAI's headers by the host test */
long r5c_pc_const(int i)
{
  static const long v[7] = {NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1, NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl2560,
                            NR_SearchSpace__searchSpaceType_PR_common, NR_SearchSpace__searchSpaceType_PR_ue_Specific,
                            NR_SearchSpace__nrofCandidates__aggregationLevel1_n0, NR_SearchSpace__nrofCandidates__aggregationLevel16_n0,
                            NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl40};
  return i >= 0 && i < 7 ? v[i] : -1;
}
r5c_pc_t *r5c_pc_state(void) { return &g_st; }
size_t r5c_pc_state_size(void) { return sizeof(g_st); }
const r5c_pccfg_t *r5c_pc_cfg(const r5c_pc_t *st) { return &st->cfg; }
const r5c_pc_cnt_t *r5c_pc_counters(const r5c_pc_t *st) { return &st->k; }

static void stat_to_fapi(const r5c_pcstat_t *s, fapi_nr_dl_config_dci_dl_pdu_rel15_t *r)
{
  memset(r, 0, sizeof(*r));
  r->rnti = s->rnti;
  r->BWPSize = s->BWPSize;
  r->BWPStart = s->BWPStart;
  r->SubcarrierSpacing = s->SubcarrierSpacing;
  memcpy(r->coreset.frequency_domain_resource, s->fdr, 6);
  r->coreset.rb_offset = s->rb_offset;
  r->coreset.StartSymbolBitmap = s->StartSymbolBitmap;
  r->coreset.duration = s->duration;
  r->coreset.CceRegMappingType = s->CceRegMappingType;
  r->coreset.RegBundleSize = s->RegBundleSize;
  r->coreset.InterleaverSize = s->InterleaverSize;
  r->coreset.ShiftIndex = s->ShiftIndex;
  r->coreset.CoreSetType = s->CoreSetType;
  r->coreset.precoder_granularity = s->precoder_granularity;
  r->coreset.pdcch_dmrs_scrambling_id = s->pdcch_dmrs_scrambling_id;
  r->coreset.scrambling_rnti = s->scrambling_rnti;
  r->num_dci_options = s->num_dci_options;
  for (int i = 0; i < 2; i++) {
    r->dci_length_options[i] = s->dci_length[i];
    r->dci_format_options[i] = (nfapi_nr_dci_formats_e)s->dci_format[i];
    r->ss_type_options[i] = s->ss_type[i];
  }
}
static void fapi_to_rel(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *r, r5c_pcrel_t *o)
{
  memset(o, 0, sizeof(*o));
  r5c_pcstat_t *s = &o->s;
  s->rnti = r->rnti, s->BWPSize = r->BWPSize, s->BWPStart = r->BWPStart, s->SubcarrierSpacing = r->SubcarrierSpacing;
  memcpy(s->fdr, r->coreset.frequency_domain_resource, 6);
  s->rb_offset = r->coreset.rb_offset, s->StartSymbolBitmap = r->coreset.StartSymbolBitmap, s->duration = r->coreset.duration;
  s->CceRegMappingType = r->coreset.CceRegMappingType, s->RegBundleSize = r->coreset.RegBundleSize;
  s->InterleaverSize = r->coreset.InterleaverSize, s->ShiftIndex = r->coreset.ShiftIndex, s->CoreSetType = r->coreset.CoreSetType;
  s->precoder_granularity = r->coreset.precoder_granularity, s->pdcch_dmrs_scrambling_id = r->coreset.pdcch_dmrs_scrambling_id;
  s->scrambling_rnti = r->coreset.scrambling_rnti, s->num_dci_options = r->num_dci_options;
  for (int i = 0; i < 2; i++)
    s->dci_length[i] = r->dci_length_options[i], s->dci_format[i] = (uint32_t)r->dci_format_options[i], s->ss_type[i] = r->ss_type_options[i];
  o->ncand = r->number_of_candidates;
  for (int j = 0; j < r->number_of_candidates && j < R5C_PC_MAXCAND; j++)
    o->L[j] = r->L[j], o->CCE[j] = r->CCE[j];
}

int r5c_pcstat_eq(const r5c_pcstat_t *a, const r5c_pcstat_t *b)
{
  /* every member (the struct has one explicit pad byte, kept 0 by both writers) */
  return memcmp(a, b, sizeof(*a)) == 0;
}

/* rebuild the OAI objects from st->cfg (no header checks) */
static int build(r5c_pc_t *st)
{
  const r5c_pccfg_t *c = &st->cfg;
  if (c->n_ss > R5C_PC_MAXSS || c->n_uss > c->n_ss)
    return -2;
  const int8_t ix[4] = {c->css_ra, c->css_osi, c->css_pag, c->ss0};
  for (int i = 0; i < 4; i++)
    if (ix[i] < -1 || ix[i] >= c->n_ss)
      return -2;
  for (int i = 0; i < c->n_ss; i++) {
    const r5c_pcss_t *s = &c->ss[i];
    NR_SearchSpace_t *o = &st->ss[i];
    memset(o, 0, sizeof(*o));
    o->searchSpaceId = s->id;
    st->cset[i] = s->cset_id;
    o->controlResourceSetId = &st->cset[i];
    st->po[i].present = (NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR)s->po_present;
    st->po[i].choice.sl2 = s->po_value; /* the union's long members share one slot; sl1 (NULL_t) is never read */
    if (s->po_present == NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1)
      st->po[i].choice.sl1 = 0;
    o->monitoringSlotPeriodicityAndOffset = &st->po[i];
    st->dur[i] = s->duration;
    o->duration = s->has_dur ? &st->dur[i] : NULL;
    st->nc[i].aggregationLevel1 = s->ncand[0], st->nc[i].aggregationLevel2 = s->ncand[1], st->nc[i].aggregationLevel4 = s->ncand[2];
    st->nc[i].aggregationLevel8 = s->ncand[3], st->nc[i].aggregationLevel16 = s->ncand[4];
    o->nrofCandidates = &st->nc[i];
    st->ty[i].present = (NR_SearchSpace__searchSpaceType_PR)s->type;
    o->searchSpaceType = &st->ty[i];
    if (s->tmpl_ok)
      stat_to_fapi(&s->tmpl, &st->tf[i]);
  }
  st->have = 1;
  return 0;
}

int r5c_pc_apply(r5c_pc_t *st, const r5c_pccfg_t *c)
{
  if (c->magic != R5C_PC_MAGIC || c->ver != R5C_PC_VER || c->csum != r5c_pccfg_csum(c)) {
    st->k.n_apply_bad++;
    return -1;
  }
  const r5c_pccfg_t keep = st->cfg;
  const int had = st->have;
  st->cfg = *c;
  if (build(st)) {
    st->cfg = keep;
    st->have = had;
    if (had)
      build(st);
    st->k.n_apply_bad++;
    return -2;
  }
  st->k.n_apply++;
  return 0;
}

/* ue_dci_configuration, "mac->state == UE_CONNECTED" branch (nr_ue_dci_configuration.c:594-628): the ss[] indices config_dci_pdu
   is called with, in OAI's order. Returns the count, or < 0 (OAI's AssertFatal "Atleast one CSS"). */
static int dispatch(r5c_pc_t *st, int frame, int slot, int8_t *idx)
{
  const r5c_pccfg_t *c = &st->cfg;
  const int spf = c->spf;
  int n = 0;
  bool configured_fallback_dci = false;
  for (int i = 0; i < c->n_uss; i++) {
    if (is_ss_monitor_occasion(frame, slot, spf, &st->ss[i])) {
      idx[n++] = (int8_t)i;
      configured_fallback_dci |= (st->ss[i].searchSpaceType->present == NR_SearchSpace__searchSpaceType_PR_common);
    }
  }
  if (!configured_fallback_dci) {
#define CSS_OCC(k) ((k) >= 0 && is_ss_monitor_occasion(frame, slot, spf, &st->ss[(k)]))
    int css;
    if (CSS_OCC(c->css_ra))
      css = c->css_ra;
    else if (CSS_OCC(c->css_osi))
      css = c->css_osi;
    else if (CSS_OCC(c->css_pag))
      css = c->css_pag;
    else
      css = c->ss0;
#undef CSS_OCC
    if (css < 0)
      return R5C_PCR_SCOPE;
    idx[n++] = (int8_t)css;
  }
  return n;
}

/* config_dci_pdu's per-slot part for search space i (template + candidates); 1 = a PDU, 0 = none (OAI skips) */
static int one_pdu(r5c_pc_t *st, int i, int slot, fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15)
{
  const NR_SearchSpace_t *ss = &st->ss[i];
  *rel15 = st->tf[i];
  uint32_t Y = 0;
  if (ss->searchSpaceType->present == NR_SearchSpace__searchSpaceType_PR_ue_Specific)
    Y = get_Y(ss, slot, rel15->rnti);
  fill_dci_search_candidates(ss, rel15, Y);
  return rel15->number_of_candidates != 0; /* "No candidates in this DCI, not scheduling it" */
}

static int slot_list(r5c_pc_t *st, int frame, int slot, int8_t *ss_idx, int *n_out)
{
  if (!st->have)
    return R5C_PCR_NOCFG;
  if (st->cfg.scope)
    return R5C_PCR_SCOPE;
  int8_t idx[R5C_PC_MAXSS + 1];
  volatile int n = 0;
  g_in_oai = 1;
  if (setjmp(g_jb)) {
    g_in_oai = 0;
    st->k.n_assert_line = (uint32_t)g_assert_line;
    return R5C_PCR_ASSERT;
  }
  const int m = dispatch(st, frame, slot, idx);
  if (m < 0) {
    g_in_oai = 0;
    return m;
  }
  for (int k = 0; k < m; k++) {
    const int i = idx[k];
    if (!st->cfg.ss[i].msym_ok)
      continue; /* "Invalid monitoringSymbolsWithinSlot ... skip DCI config" */
    if (!st->cfg.ss[i].tmpl_ok) {
      const uint8_t *nc = st->cfg.ss[i].ncand;
      if (!(nc[0] | nc[1] | nc[2] | nc[3] | nc[4]))
        continue; /* no candidate at any level: OAI's fill gives 0 -> "not scheduling it", whatever the CORESET */
      g_in_oai = 0;
      return R5C_PCR_TMPL;
    }
    if (n >= R5C_PC_MAXSS) {
      g_in_oai = 0;
      return R5C_PCR_MAX;
    }
    if (one_pdu(st, i, slot, &st->rel[n])) {
      if (ss_idx)
        ss_idx[n] = (int8_t)i;
      n++;
    }
  }
  g_in_oai = 0;
  *n_out = n;
  return 0;
}

int r5c_pc_slot(r5c_pc_t *st, int frame, int slot, r5c_pcrel_t *out, int8_t *ss_idx, int max)
{
  int n = 0;
  const int r = slot_list(st, frame, slot, ss_idx, &n);
  if (r < 0)
    return r;
  for (int k = 0; k < n && k < max; k++)
    fapi_to_rel(&st->rel[k], &out[k]);
  return n;
}

/* ue_fab_pdcch (ue_fab_jobs.c:129-149) + the symbol rule of gs_pre_body (ue_fab.c: "if (!j.verdict) j.verdict =
   pa_symbol_rule(g_pa, &j)") on the FAPI list */
static int job_words(ue_pdcch_job_t *j, const fapi_nr_dl_config_dci_dl_pdu_rel15_t *ss, int nss, int frame, int slot, int sym,
                     uint32_t tag, uint32_t *w, int *verdict)
{
  if (sym <= 0)
    return *verdict = R5C_PCV_NO_CELL, 0;
  if (nss < 0 || nss > FAPI_NR_MAX_SS)
    return *verdict = R5C_PCV_BAD_INPUT, 0;
  const int nw = ue_pdcch_job_compile(ss, nss, frame, slot, sym, tag, j);
  if (nw < 0)
    return *verdict = R5C_PCV_OVERFLOW, 0;
  memcpy(w, j->w, (size_t)nw * 4);
  int first = 0;
  for (int s = 0; s < j->nss; s++)
    if (j->ss[s].reject && !first)
      first = j->ss[s].reject;
  *verdict = first ? first : pa_symbol_rule_words(w, nw);
  return nw;
}

int r5c_pc_job(r5c_pc_t *st, int frame, int slot, uint32_t tag, uint32_t *w, int *verdict)
{
  int n = 0;
  const int r = slot_list(st, frame, slot, NULL, &n);
  if (r < 0) {
    if (r == R5C_PCR_SCOPE) st->k.n_ref_scope++;
    else if (r == R5C_PCR_TMPL) st->k.n_ref_tmpl++;
    else if (r == R5C_PCR_ASSERT) st->k.n_ref_assert++;
    else st->k.n_ref_nocfg++;
    return r;
  }
  if (n == 0) { /* the glue sends no PDCCH job for a slot without search spaces */
    st->k.n_empty++;
    *verdict = 0;
    return 0;
  }
  st->k.n_jobs++;
  return job_words(&st->job, st->rel, n, frame, slot, st->cfg.sym, tag, w, verdict);
}

int r5c_pc_job_from(const r5c_pcrel_t *rel, int n, int frame, int slot, int sym, uint32_t tag, uint32_t *w, int *verdict)
{
  static fapi_nr_dl_config_dci_dl_pdu_rel15_t f[FAPI_NR_MAX_SS];
  static ue_pdcch_job_t j;
  if (n < 0 || n > FAPI_NR_MAX_SS)
    return *verdict = R5C_PCV_BAD_INPUT, 0;
  for (int k = 0; k < n; k++) {
    stat_to_fapi(&rel[k].s, &f[k]);
    f[k].number_of_candidates = rel[k].ncand;
    for (int c = 0; c < rel[k].ncand && c < R5C_PC_MAXCAND; c++)
      f[k].L[c] = rel[k].L[c], f[k].CCE[c] = rel[k].CCE[c];
  }
  return job_words(&j, f, n, frame, slot, sym, tag, w, verdict);
}

static int cand_eq(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *a, const r5c_pcrel_t *b)
{
  if (a->number_of_candidates != b->ncand)
    return 0;
  for (int j = 0; j < b->ncand; j++)
    if (a->L[j] != b->L[j] || a->CCE[j] != b->CCE[j])
      return 0;
  return 1;
}

static void clear_all(r5c_pc_t *st)
{
  st->k.l_tchange++;
  for (int i = 0; i < st->cfg.n_ss; i++)
    if (st->cfg.ss[i].tmpl_ok) {
      st->cfg.ss[i].tmpl_ok = 0;
      memset(&st->cfg.ss[i].tmpl, 0, sizeof(st->cfg.ss[i].tmpl));
    }
}
/* the search spaces config_dci_pdu emits a PDU for in this slot, as far as the learner can tell: msym_ok, and not skipped for
   "no candidates" (certain for a known template: computed; and for all-zero nrofCandidates) */
static int learn_set(r5c_pc_t *st, const int8_t *idx, int d, int slot, int *cand)
{
  int nc = 0;
  for (int k = 0; k < d; k++) {
    const r5c_pcss_t *s = &st->cfg.ss[idx[k]];
    if (!s->msym_ok)
      continue;
    if (s->tmpl_ok) {
      if (!one_pdu(st, idx[k], slot, &st->rel[R5C_PC_MAXSS - 1]))
        continue;
    } else if (!(s->ncand[0] | s->ncand[1] | s->ncand[2] | s->ncand[3] | s->ncand[4]))
      continue;
    cand[nc++] = idx[k];
  }
  return nc;
}

int r5c_pc_learn(r5c_pc_t *st, int frame, int slot, const r5c_pcrel_t *oai, int n, int *changed)
{
  *changed = 0;
  st->k.l_slots++;
  if (!st->have) {
    st->k.l_nocfg++;
    return R5C_PCR_NOCFG;
  }
  if (st->cfg.scope) {
    st->k.l_scope++;
    return R5C_PCR_SCOPE;
  }
  /* 1. The prediction with the templates as they are */
  int m = 0;
  int8_t six[R5C_PC_MAXSS];
  const int r = slot_list(st, frame, slot, six, &m);
  if (r == 0 && m == n) {
    int ok = 1;
    for (int k = 0; k < n && ok; k++) {
      r5c_pcrel_t mine;
      fapi_to_rel(&st->rel[k], &mine);
      ok = r5c_pcstat_eq(&mine.s, &oai[k].s) && cand_eq(&st->rel[k], &oai[k]);
    }
    if (ok) {
      st->k.l_exact++;
      return 1;
    }
  }
  if (r < 0 && r != R5C_PCR_TMPL)
    return r;
  /* 2. learn / re-learn: the search spaces config_dci_pdu is called with (msym_ok ones), assuming none was skipped for "no
        candidates" (a slot where the count differs teaches nothing) */
  int8_t idx[R5C_PC_MAXSS + 1];
  g_in_oai = 1;
  if (setjmp(g_jb)) {
    g_in_oai = 0;
    st->k.n_assert_line = (uint32_t)g_assert_line;
    return R5C_PCR_ASSERT;
  }
  const int d = dispatch(st, frame, slot, idx);
  g_in_oai = 0;
  if (d < 0)
    return d;
  int cand[R5C_PC_MAXSS + 1];
  int nc = learn_set(st, idx, d, slot, cand);
  if (nc != n) {
    st->k.l_count_miss++;
    /* with known templates the R5 would have issued another list: OAI's configuration changed under the snapshot (e.g. a
       CORESET's duration: candidates appear / vanish) -> every template re-learned; try this slot with none known */
    int known = 0;
    for (int k = 0; k < d; k++)
      known |= st->cfg.ss[idx[k]].tmpl_ok;
    if (!known)
      return 0;
    clear_all(st);
    *changed = 1;
    nc = learn_set(st, idx, d, slot, cand);
    if (nc != n)
      return 0;
  }
  int tchange = 0;
  for (int k = 0; k < n; k++) {
    const r5c_pcss_t *s = &st->cfg.ss[cand[k]];
    tchange |= s->tmpl_ok && !r5c_pcstat_eq(&s->tmpl, &oai[k].s);
  }
  if (tchange) /* OAI's configuration changed under the snapshot: every other template may be stale too -> all re-learned */
    clear_all(st);
  for (int k = 0; k < n; k++) {
    r5c_pcss_t *s = &st->cfg.ss[cand[k]];
    if (!s->tmpl_ok || !r5c_pcstat_eq(&s->tmpl, &oai[k].s)) {
      st->k.l_learn++;
      s->tmpl = oai[k].s;
      s->tmpl_ok = 1;
      stat_to_fapi(&s->tmpl, &st->tf[cand[k]]);
      *changed = 1;
    }
  }
  /* 3. The candidates with the (new) templates must be OAI's */
  m = 0;
  if (slot_list(st, frame, slot, six, &m) == 0 && m == n) {
    for (int k = 0; k < n; k++)
      if (!cand_eq(&st->rel[k], &oai[k])) {
        st->k.l_cand_miss++;
        clear_all(st); /* the ASN.1 part (nrofCandidates, period) changed under the snapshot: nothing is trusted */
        *changed = 1;
        return 0;
      }
  } else
    st->k.l_cand_miss++;
  return 0;
}

static int asn_eq(const r5c_pcss_t *a, const r5c_pcss_t *b)
{
  return a->id == b->id && a->cset_id == b->cset_id && a->type == b->type && a->po_present == b->po_present && a->po_value == b->po_value
         && a->has_dur == b->has_dur && a->duration == b->duration && a->ncand_present == b->ncand_present && a->msym_ok == b->msym_ok
         && memcmp(a->ncand, b->ncand, 5) == 0;
}

int r5c_pc_resnap(r5c_pc_t *st, const r5c_pccfg_t *snap)
{
  r5c_pccfg_t n = *snap;
  const r5c_pccfg_t *o = &st->cfg;
  /* templates survive a periodic snapshot only: a MAC configuration apply (mac_applies moved), a new C-RNTI or numerology -> all
     re-learned from OAI's own output (a CORESET change under unchanged search spaces must not leave a stale template) */
  const int same_ue = st->have && o->crnti == n.crnti && o->spf == n.spf && o->mac_applies == snap->mac_applies;
  for (int i = 0; i < n.n_ss; i++) {
    n.ss[i].tmpl_ok = 0;
    memset(&n.ss[i].tmpl, 0, sizeof(n.ss[i].tmpl));
    if (same_ue && i < o->n_ss && o->ss[i].tmpl_ok && asn_eq(&o->ss[i], &n.ss[i])) {
      n.ss[i].tmpl = o->ss[i].tmpl;
      n.ss[i].tmpl_ok = 1;
    }
  }
  n.magic = o->magic, n.ver = o->ver, n.gen = o->gen, n.csum = 0;
  r5c_pccfg_t cur = *o;
  cur.csum = 0;
  n.mac_applies = cur.mac_applies; /* not a reason for a new generation by itself */
  const int changed = !st->have || memcmp(&cur, &n, sizeof(n)) != 0;
  n.mac_applies = snap->mac_applies;
  st->cfg = n;
  if (build(st)) {
    st->have = 0;
    return -2;
  }
  return changed;
}
