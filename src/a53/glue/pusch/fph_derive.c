/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_derive.c: Derives the fabric's uplink-grant tables from OAI's live configuration, and the self-test before
 *   arming.
 */
/* F-PUSCH: the live table derivation and the arm-time self-test; see fph_derive.h */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "common/utils/nr/nr_common.h"
#include "LAYER2/NR_MAC_UE/mac_defs.h"
#include "LAYER2/NR_MAC_UE/mac_proto.h"
#include "NR_MAC_COMMON/nr_mac_common.h"
#include "fph_probe.h"
#include "fph_derive.h"

__thread int fph_probing;

/* the OAI wrappers fp_gen.c's derivation calls (the generator links them from its OAI TUs; here: the MAC's own helper for the
   static nr_extract_dci_info, the rest restated on the shadow's own arrays) */
int nr_ue_fp_extract(void *mac, int nfapi_fmt, int size, uint16_t rnti, int ss_type, const uint8_t *payload, int slot);
static int fpx_extract(NR_UE_MAC_INST_t *mac, int nfapi_fmt, int size, uint16_t rnti, int ss_type, const uint8_t *payload, int slot)
{
  return nr_ue_fp_extract(mac, nfapi_fmt, size, rnti, ss_type, payload, slot);
}
static void fpx_clear_ul(NR_UE_MAC_INST_t *mac) /* OAI's clear_ul_config_request (static in nr_ue_scheduler.c) */
{
  for (int i = 0; i < mac->frame_structure.numb_slots_frame; i++) {
    fapi_nr_ul_config_request_t *u = mac->ul_config_request + i;
    pthread_mutex_lock(&u->mutex_ul_config);
    u->number_pdus = 0;
    pthread_mutex_unlock(&u->mutex_ul_config);
  }
}
static int fpx_take_pusch(NR_UE_MAC_INST_t *mac, int *frame, int *slot, nfapi_nr_ue_pusch_pdu_t *out)
{ /* = fpusch/ref/oai_sched_tu.c */
  for (int s = 0; s < mac->frame_structure.numb_slots_frame; s++) {
    fapi_nr_ul_config_request_t *u = mac->ul_config_request + s;
    for (int i = 0; i < u->number_pdus; i++)
      if (u->ul_config_list[i].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH) {
        *out = u->ul_config_list[i].pusch_config_pdu;
        *frame = u->frame;
        *slot = u->slot;
        return 1;
      }
  }
  return 0;
}
static void fpx_reset_ul_harq(NR_UE_MAC_INST_t *mac)
{ /* = fpusch/ref/oai_sched_tu.c (as flush_harq_buffers) */
  for (int k = 0; k < NR_MAX_HARQ_PROCESSES; k++) {
    memset(&mac->ul_harq_info[k], 0, sizeof(mac->ul_harq_info[k]));
    mac->ul_harq_info[k].last_ndi = -1;
  }
}
#include "fph_derive_gen.inc"

static double ms_since(const struct timespec *t0)
{
  struct timespec t1;
  clock_gettime(CLOCK_MONOTONIC, &t1);
  return (t1.tv_sec - t0->tv_sec) * 1e3 + (t1.tv_nsec - t0->tv_nsec) / 1e6;
}

uint32_t fph_tables_gen(const fp_cfg_t *cfg)
{
  fp_cfg_t c;
  memcpy(&c, cfg, sizeof c); /* bytes, padding included */
  c.p_o_pusch = 0, c.a_pl = 0, c.a_nonint = 0, c.f_pc = 0; /* c2: OAI's dynamic power inputs, sent per slot, not a table */
  const uint8_t *p = (const uint8_t *)&c;
  uint32_t h = 2166136261u; /* FNV-1a over the whole struct (memset first by derive_cfg: no uninitialised padding) */
  for (size_t i = 0; i < sizeof c; i++)
    h = (h ^ p[i]) * 16777619u;
  return h ? h : 1;
}

static int pucch_first(const NR_UE_MAC_INST_t *mac)
{
  const NR_UE_UL_BWP_t *bwp = mac->current_UL_BWP;
  const NR_PUCCH_Config_t *pc = bwp ? bwp->pucch_Config : NULL;
  if (!pc || !pc->resourceToAddModList || pc->resourceToAddModList->list.count == 0)
    return 0; /* OAI would use the common PUCCH (Table 9.2.1-1 rows start anywhere): refuse */
  int m = 14;
  for (int i = 0; i < pc->resourceToAddModList->list.count; i++) {
    const NR_PUCCH_Resource_t *r = pc->resourceToAddModList->list.array[i];
    long s = 0;
    switch (r->format.present) {
      case NR_PUCCH_Resource__format_PR_format0: s = r->format.choice.format0->startingSymbolIndex; break;
      case NR_PUCCH_Resource__format_PR_format1: s = r->format.choice.format1->startingSymbolIndex; break;
      case NR_PUCCH_Resource__format_PR_format2: s = r->format.choice.format2->startingSymbolIndex; break;
      case NR_PUCCH_Resource__format_PR_format3: s = r->format.choice.format3->startingSymbolIndex; break;
      case NR_PUCCH_Resource__format_PR_format4: s = r->format.choice.format4->startingSymbolIndex; break;
      default: s = 0; break;
    }
    if (s < m)
      m = (int)s;
  }
  return m;
}

static int pusch_ptrs(const NR_UE_MAC_INST_t *mac)
{
  const NR_UE_UL_BWP_t *bwp = mac->current_UL_BWP;
  const NR_PUSCH_Config_t *pc = bwp ? bwp->pusch_Config : NULL;
  if (!pc)
    return 0;
  const struct NR_SetupRelease_DMRS_UplinkConfig *a = pc->dmrs_UplinkForPUSCH_MappingTypeA, *b = pc->dmrs_UplinkForPUSCH_MappingTypeB;
  return (a && a->present == NR_SetupRelease_DMRS_UplinkConfig_PR_setup && a->choice.setup->phaseTrackingRS)
         || (b && b->present == NR_SetupRelease_DMRS_UplinkConfig_PR_setup && b->choice.setup->phaseTrackingRS);
}

/* the LC table: OAI's priority order (lc_ordered_list), lcid, the LCG of its scheduling info; unused rows 0 */
static int lc_rows(NR_UE_MAC_INST_t *mac, fp_cfg_t *cfg)
{
  memset(cfg->lc, 0, sizeof cfg->lc);
  int n = 0;
  for (int i = 0; i < mac->lc_ordered_list.count; i++) {
    const nr_lcordered_info_t *l = mac->lc_ordered_list.array[i];
    if (!l || l->lcid < 1 || l->lcid > 32)
      continue;
    if (n >= FP_MAX_LC)
      return -1; /* more LCs than the board's table: refuse (the caller sees n_lc < 0) */
    const NR_LC_SCHEDULING_INFO *s = get_scheduling_info_from_lcid(mac, l->lcid);
    if (s->LCGID < 0 || s->LCGID > 7)
      return -1;
    cfg->lc[n++] = (fp_lc_t){1, (uint8_t)l->lcid, (uint8_t)s->LCGID};
  }
  return n;
}

int fph_derive(const NR_UE_MAC_INST_t *live, int n_rb_ul, fph_derived_t *o)
{
  struct timespec t0;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  memset(o, 0, sizeof *o);
  fph_probe_t P;
  if (fph_probe_open(&P, live))
    return -1;
  const NR_UE_L2_STATE_t st0 = P.m->state;
  const nrRA_UE_state_t ra0 = P.m->ra.ra_state;
  fph_probing = 1;
  derive_cfg(P.m, n_rb_ul, &o->cfg, &o->bad);
  fph_probing = 0;
  o->state_changed = P.m->state != st0 || P.m->ra.ra_state != ra0;
  o->n_lc = lc_rows(P.m, &o->cfg);
  fph_probe_close(&P);
  o->pusch_last_sym = -1;
  for (int x = 0; x < FP_N_CTX; x++)
    for (int i = 0; i < o->cfg.ctx[x].n_tda && i < 16; i++)
      if (o->cfg.ctx[x].valid && o->cfg.ctx[x].tda[i].valid && o->cfg.ctx[x].tda[i].S + o->cfg.ctx[x].tda[i].L - 1 > o->pusch_last_sym)
        o->pusch_last_sym = o->cfg.ctx[x].tda[i].S + o->cfg.ctx[x].tda[i].L - 1;
  o->pucch_first_sym = pucch_first(live);
  const fp_ctx_t *c1 = &o->cfg.ctx[FP_CTX_01];
  o->cbg = c1->valid && c1->f[FF_CBGTI].w > 0;
  o->ptrs = (c1->valid && c1->f[FF_PTRS].w > 0) || pusch_ptrs(live);
  o->sri = c1->valid && c1->f[FF_SRI].w > 0;
  o->gen = fph_tables_gen(&o->cfg);
  o->ms = ms_since(&t0);
  return 0;
}

long fph_selftest(const NR_UE_MAC_INST_t *live, const fp_cfg_t *cfg, uint64_t seed, int n_per_ctx, long *n_out, double *ms)
{
  struct timespec t0;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  fph_probe_t P;
  if (fph_probe_open(&P, live))
    return -1;
  long n = 0, nbad = 0;
  uint64_t r = seed | 1;
  fph_probing = 1;
  for (int x = 0; x < FP_N_CTX; x++) {
    const fp_ctx_t *c = &cfg->ctx[x];
    if (!c->valid || c->psize <= 1)
      continue;
    if (ctx_size(P.m, 1, x) != c->psize) { /* OAI's DCI size for this context changed: the maps are stale */
      nbad += n_per_ctx, n += n_per_ctx;
      continue;
    }
    for (int i = 0; i < n_per_ctx; i++) {
      r ^= r << 13, r ^= r >> 7, r ^= r << 17;
      const uint64_t pl = r & ((1ull << (c->psize - 1)) - 1); /* identifier 0 = an UL format */
      uint32_t v[FF_N];
      const int f = oai_extract(P.m, x, 1 + (i % 8), pl, v);
      int bad1 = f != ctx_fmt(x);
      for (int k = 0; k < FF_N && !bad1; k++) {
        if (k == FF_IDENT)
          continue;
        const uint32_t b = c->f[k].w ? (uint32_t)((pl >> c->f[k].off) & ((1ull << c->f[k].w) - 1)) : 0;
        bad1 |= b != v[k];
      }
      n++, nbad += bad1;
    }
  }
  fph_probing = 0;
  fph_probe_close(&P);
  if (n_out)
    *n_out = n;
  if (ms)
    *ms = ms_since(&t0);
  return nbad;
}

/* (fph_derive.h): the arm inputs from OAI's UL BWP config */
static int srs_active(const NR_SRS_Config_t *s)
{
  if (!s)
    return 0;
  if (s->srs_ResourceSetToAddModList)
    for (int i = 0; i < s->srs_ResourceSetToAddModList->list.count; i++) {
      const NR_SRS_ResourceSet_t *r = s->srs_ResourceSetToAddModList->list.array[i];
      if (r && r->resourceType.present != NR_SRS_ResourceSet__resourceType_PR_aperiodic)
        return 1; /* periodic / semi-persistent (or unset: refused to be safe) */
    }
  if (s->srs_ResourceToAddModList)
    for (int i = 0; i < s->srs_ResourceToAddModList->list.count; i++) {
      const NR_SRS_Resource_t *r = s->srs_ResourceToAddModList->list.array[i];
      if (r && r->resourceType.present != NR_SRS_Resource__resourceType_PR_aperiodic)
        return 1;
    }
  return 0;
}
void fph_oai_cfg(const NR_UE_UL_BWP_t *bwp, fph_oaicfg_t *o)
{
  memset(o, 0, sizeof *o);
  if (!bwp) {
    o->pwr_other = 1;
    return;
  }
  const NR_PUSCH_Config_t *pc = bwp->pusch_Config;
  o->srs_present = bwp->srs_Config != NULL;
  o->srs_active = srs_active(bwp->srs_Config);
  o->uci_on_pusch = bwp->uci_onPusch != NULL;
  o->delta_mcs = pc && pc->pusch_PowerControl && pc->pusch_PowerControl->deltaMCS != NULL;
  /* OAI's own rule per DCI format (nr_mac_common.c get_transformPrecoding: 0_1 -> pusch-Config, else msg3's) */
  o->tp_enabled = get_transformPrecoding(bwp, NR_UL_DCI_FORMAT_0_1, 0) == NR_PUSCH_Config__transformPrecoder_enabled
                  || get_transformPrecoding(bwp, NR_UL_DCI_FORMAT_0_0, 0) == NR_PUSCH_Config__transformPrecoder_enabled;
  /* c2 carries both branches of OAI's C-RNTI power. Still outside c2: tpc-Accumulation present (OAI's f = delta_pusch =
    0, not f_b_f_c) and a p0-AlphaSets list without entries (OAI reads array[0]); fph_c2_pwr's int8 range check is
    the glue's second input. */
  const struct NR_PUSCH_PowerControl *pp = pc ? pc->pusch_PowerControl : NULL;
  o->pwr_other = pp && (pp->tpc_Accumulation != NULL || (pp->p0_AlphaSets && pp->p0_AlphaSets->list.count < 1));
}

int fph_c2_pwr(NR_UE_MAC_INST_t *mac, int *p_o_pusch, int *a_pl, int *a_nonint, int *f_pc)
{
  static const float at[8] = {0.0f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f};
  const NR_UE_UL_BWP_t *bwp = mac ? mac->current_UL_BWP : NULL;
  if (!bwp)
    return -1;
  const NR_PUSCH_Config_t *pc = bwp->pusch_Config;
  const struct NR_PUSCH_PowerControl *pp = pc ? pc->pusch_PowerControl : NULL;
  const int sets = pp && pp->p0_AlphaSets; /* OAI's is_provided_alpha_sets */
  if (sets && pp->p0_AlphaSets->list.count < 1)
    return -1;
  const NR_P0_PUSCH_AlphaSet_t *s0 = sets ? pp->p0_AlphaSets->list.array[0] : NULL;
  float alpha = 1.0f;
  int p0;
  if (!sets || !bwp->p0_NominalWithGrant) { /* OAI :466-475 */
    p0 = mac->ra.prach_resources.ra_preamble_rx_target_power + (bwp->msg3_DeltaPreamble ? (int)*bwp->msg3_DeltaPreamble : 0);
    if (pp && pp->msg3_Alpha)
      alpha = at[*pp->msg3_Alpha & 7];
  } else { /* OAI :476-483 */
    p0 = (int)*bwp->p0_NominalWithGrant;
    if (s0->alpha)
      alpha = at[*s0->alpha & 7];
  }
  if (s0 && s0->p0) /* OAI :486-495: P_O_UE from set[0] whenever sets exist (C-RNTI) */
    p0 += (int)*s0->p0;
  if (p0 < -128 || p0 > 127)
    return -1; /* c2 [7:0] is int8 */
  const int pl = compute_nr_SSB_PL(mac);
  *p_o_pusch = p0;
  *a_pl = (int)floorf(alpha * (float)pl);
  *a_nonint = alpha < 1.0f;
  *f_pc = mac->f_b_f_c;
  return 0;
}
