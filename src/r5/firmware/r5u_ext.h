/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5u_ext.h: R5: one uplink DCI -> one compared PUSCH record.
 */
#ifndef R5U_EXT_H
#define R5U_EXT_H
#include "r5u_ctl.h"

typedef struct {
  r5u_cfg_rx_t rx;
  uint16_t crnti;           /* the C-RNTI in force (from the configuration) */
  uint32_t n_dci, n_mine, n_ok, n_job_ok, n_refuse[8], n_drop, n_assert, n_nocfg, n_notmine;
  uint32_t n_ok00;          /* of n_ok, the C-RNTI DCI 0_0 grants */
} r5u_ext_t;
#define R5U_SHD_F00 1       /* r5u_pusch_shd_t.pad2[0] of a DCI 0_0 grant */

/* one DCI the ring-R reader parsed (frame / slot = its PDCCH slot); returns 1 and fills *s when the DCI was a UL grant for the R5 */
static inline int r5u_on_dci(r5u_ext_t *x, const r5c_dci_in_t *d, int frame, int slot, r5u_pusch_shd_t *s)
{
  x->n_dci++;
  r5c_pusch_t p;
  r5c_ul_res_t res;
  const int rc = r5c_ul_dci(d, frame, slot, &p, &res);
  if (rc == R5C_UL_NOT_MINE) {
    x->n_notmine++;
    return 0;
  }
  x->n_mine++;
  memset(s, 0, sizeof *s);
  s->frame_dci = (uint16_t)frame, s->slot_dci = (uint16_t)slot, s->rc = (int16_t)rc, s->refuse = (int16_t)res.refuse;
  s->rnti = d->rnti, s->cfg_gen = x->rx.n_applied ? x->rx.pend.gen : 0, s->ta_gen = x->rx.ta_have ? x->rx.ta.gen : 0;
  if (rc == R5C_UL_NO_CFG) x->n_nocfg++;
  if (rc == R5C_UL_OAI_DROP) x->n_drop++;
  if (rc == R5C_UL_ASSERT) x->n_assert++;
  if (rc == R5C_UL_REFUSE) { /* by the lowest reason bit: 1 CFG 2 NBITS 3 CSI 4 SRS 5 PID 6 MIMO 7 ANT */
    const int b = res.refuse ? __builtin_ctz((unsigned)res.refuse) + 1 : 0;
    x->n_refuse[b > 7 ? 7 : b]++;
  }
  if (rc != R5C_UL_OK)
    return 1;
  x->n_ok++;
  if (res.nr_format == R5C_UL_NRF_00)
    x->n_ok00++, s->pad2[0] = R5U_SHD_F00;
  s->frame_tx = (uint16_t)p.frame_tx, s->slot_tx = (uint16_t)p.slot_tx, s->pid = (uint16_t)p.harq_process_id;
  s->tb_size_lo = (uint16_t)p.tb_size, s->tb_size_hi = (uint16_t)(p.tb_size >> 16);
  s->ndi = (uint8_t)p.new_data_indicator, s->rv = (uint8_t)p.rv_index, s->mcs = (uint8_t)p.mcs_index;
  const uint32_t *pf = &p.pdu_bit_map;
  for (int i = 0; i < 26; i++)
    s->pdu[i] = pf[i];
  int tb_at = 0, tb_nw = 0;
  const int nw = r5c_ul_job(&p, x->rx.ta_have ? x->rx.ta.n_ta_offset : 0, x->rx.ta_have ? x->rx.ta.ta : 0, s->w, s->last, R5C_UL_JOB_NW,
                            &tb_at, &tb_nw);
  s->verdict = (int16_t)(nw < 0 ? -nw : 0), s->nw = (int16_t)(nw < 0 ? 0 : nw), s->tb_at = (uint8_t)tb_at;
  if (nw > 0)
    x->n_job_ok++;
  return 1;
}

enum { R5U_C_EQUAL, R5U_C_TA_LAG, R5U_C_MIXED, R5U_C_STALE, R5U_C_R5_REFUSED, R5U_C_OTHER, R5U_C_N };
static const char *const r5u_cls_name[R5U_C_N] = {"equal", "ta_lag", "mixed", "stale", "r5_refused", "OTHER"};

#ifdef UE_FAB_ULLOG_REC_H
/* the agent: the R5's record of a grant vs the A53's live job of its TX slot; ta_a53_gen / ta_r5_gen: which TA each one used
   (the agent numbers the TA values it forwarded; the A53's = the generation of the record's own nta / ta) */
static inline int r5u_cmp(const r5u_pusch_shd_t *s, const rl_uljob_t *u, uint32_t ta_a53_gen)
{
  if (u->n_pdus != 1 || u->types != 2)
    return R5U_C_MIXED;
  if (u->pdu.vrb_to_prb_mapping || u->pdu.frequency_hopping)
    return R5U_C_STALE;
  if (s->rc != R5C_UL_OK)
    return R5U_C_R5_REFUSED;
  const uint32_t tb = (uint32_t)s->tb_size_lo | (uint32_t)s->tb_size_hi << 16;
  if (s->verdict || u->rej_pusch)
    return s->verdict == u->rej_pusch ? R5U_C_EQUAL : R5U_C_OTHER; /* both refuse the slot for the same reason */
  if (s->nw != u->nw || u->tb_nw != (tb + 7) / 8 || (u->tb_nw && s->tb_at != u->tb_at))
    return R5U_C_OTHER;
  int hdr_only = 0;
  for (int i = 0; i < s->nw; i++) {
    if (s->last[i] != u->last[i])
      return R5U_C_OTHER;
    if (s->w[i] == u->w[i])
      continue;
    /* the header (words 0..2: H, p0, p1): N_TA_offset = p0[47:32], TA = p1[31:0] */
    if (i == 1 && ((s->w[1] ^ u->w[1]) & ~(0xFFFFull << 32)) == 0) { hdr_only = 1; continue; }
    if (i == 2 && ((s->w[2] ^ u->w[2]) & ~0xFFFFFFFFull) == 0) { hdr_only = 1; continue; }
    return R5U_C_OTHER;
  }
  if (hdr_only)
    return s->ta_gen != ta_a53_gen ? R5U_C_TA_LAG : R5U_C_OTHER;
  return R5U_C_EQUAL;
}
#endif
#endif
