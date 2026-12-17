/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_rect.c: PDSCH rate-matching rectangles on the R5.
 */
/* The rectangle code itself is gen/u5r_code.inc; What is written here: the SSB view from the published config (the
 * RESULT of u5r_ssb_init on the A53), the glue's STATS hooks as counters, and the packing ue_fab_pdsch does around
 * u5r_rects / ue_fab_pdsch_rects. */
#include <string.h>
#include "u5_rect.h"
#include "r5c_rect.h"
#include "r5c_jobb.h"

#define u5r_rects r5o_u5r_rects
#define u5r_ssb_sym_in_slot r5o_u5r_ssb_sym_in_slot
#define u5r_csi_rect_why r5o_u5r_csi_rect_why
uint32_t r5c_rect_why_n[6];
static int u5r_why_last; /* the glue's thread-local (one R5 thread) */
static void why_count(int why, const fapi_nr_dl_config_csirs_pdu_rel15_t *c, int frame, int slot, int n)
{
  (void)c, (void)frame, (void)slot, (void)n;
  r5c_rect_why_n[why < 6 ? why : 0]++;
}
static void first_ok(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const char *what,
                     int frame, int slot)
{
  (void)c, (void)p, (void)what, (void)frame, (void)slot; /* the glue's one-time log line: nothing on the R5 */
}
int u5r_rects(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, int rnti_type, int si_ind, const u5r_ssb_t *ssb, int frame, int slot,
              int prune, u5r_out_t *o);
#include "../oai/u5r_code.inc"

static u5r_ssb_t g_ssb;  /* the cell's SSB view (r5c_dlcfg_t ver 2) */
static int g_cell_ok, g_fft;

int r5c_rect_cell(const r5c_dlcfg_t *c)
{
  memset(&g_ssb, 0, sizeof g_ssb);
  g_cell_ok = 0;
  if (!c->has_cell)
    return -1;
  g_ssb.valid = c->ssb_valid;
  g_ssb.mu = c->ssb_mu;
  g_ssb.slots_per_frame = c->ssb_spf;
  g_ssb.lmax = c->ssb_lmax;
  g_ssb.start_sc = c->ssb_start_sc;
  g_ssb.period = c->ssb_period;
  g_ssb.mask[0] = c->ssb_mask[0], g_ssb.mask[1] = c->ssb_mask[1];
  for (int i = 0; i < U5R_MAX_SSB && i < R5C_SSB_MAX; i++)
    g_ssb.sym_abs[i] = c->ssb_sym[i];
  g_fft = c->fft;
  g_cell_ok = 1;
  return 0;
}

/* the library's flat PDU -> OAI's PDU struct (the members u5r_rects and u5_jobc read) */
static void to_oai(const r5c_pdu_t *po, fapi_nr_dl_config_dlsch_pdu_rel15_t *p)
{
  memset(p, 0, sizeof *p);
#define F(f) p->f = po->f;
  R5C_PDU_FIELDS(F)
#undef F
  for (int c = 0; c < 2; c++) {
#define FC(f) p->cw_info[c].f = po->cw[c].f;
    R5C_CW_FIELDS(FC)
#undef FC
  }
  memcpy(p->rb_bitmap, po->rb_bitmap, sizeof p->rb_bitmap);
  for (int i = 0; i < (int)po->numCsiRsForRateMatching && i < R5C_CSI_MAX; i++) {
#define FS(f) p->csiRsForRateMatching[i].f = po->csi[i].f;
    R5C_CSI_FIELDS(FS)
#undef FS
  }
}

int r5c_rects(const r5c_pdu_t *po, int rnti_type, int frame, int slot, r5c_rects_t *o)
{
  static fapi_nr_dl_config_dlsch_pdu_rel15_t p; /* ~230 B, off the R5's stack */
  static u5r_out_t r;
  to_oai(po, &p);
  memset(o, 0, sizeof *o);
  /* the glue: u5r_rects(p, rnti_type, t_si_ind, c->ssb.valid ? &c->ssb : NULL, frame, slot, c->prune = 1, &r); si_ind is only
     read for SI-RNTI (never the R5's) */
  o->rc = u5r_rects(&p, rnti_type, -1, g_cell_ok && g_ssb.valid ? &g_ssb : NULL, frame, slot, 1, &r);
  o->n = r.n, o->n_csi = r.n_csi, o->n_ssb = r.n_ssb, o->n_pruned = r.n_pruned, o->n_dup = r.n_dup, o->ssb_in_slot = r.ssb_in_slot;
  for (int i = 0; i < r.n && i < 16; i++) {
    o->r[i].sym = r.r[i].sym, o->r[i].rb0 = r.r[i].rb0, o->r[i].rb1 = r.r[i].rb1, o->r[i].pat = r.r[i].pat, o->r[i].par = r.r[i].par;
    o->kind[i] = r.kind[i];
  }
  return o->rc;
}

int r5c_pdsch_chain(const r5c_pdu_t *po, int rnti_type, int ctx, int ndi, uint16_t rnti, uint32_t handle, int frame, int slot,
                    uint32_t abs_slot, r5c_job_out_t *out, r5c_rects_t *rects)
{
  static r5c_rects_t rl;
  r5c_rects_t *rr = rects ? rects : &rl;
  static r5c_pdsch_req_t rq;
  memset(&rq, 0, sizeof rq);
  /* ue_fab_pdsch: no cell -> NO_CELL (empty words); rectangles; U5R_BAD_INPUT -> BAD_INPUT (empty words) */
  if (!g_cell_ok) {
    memset(out, 0, sizeof *out);
    out->abs_slot = abs_slot, out->handle = handle;
    return out->verdict = R5C_V_NO_CELL;
  }
  const int v5 = r5c_rects(po, rnti_type, frame, slot, rr);
  if (v5 == U5R_BAD_INPUT) {
    memset(out, 0, sizeof *out);
    out->abs_slot = abs_slot, out->handle = handle;
    return out->verdict = R5C_V_BAD_INPUT;
  }
  /* the request exactly as r5c_req_from_oai packs it (r5c_a53.h) from (PDU, u5_jobc_in_t) */
  rq.abs_slot = abs_slot;
  rq.frame = (uint16_t)frame, rq.slot = (uint8_t)slot, rq.fft2048 = g_fft == 2048;
  rq.ctx = (uint8_t)ctx, rq.ndi = (uint8_t)ndi, rq.rnti = rnti, rq.handle = handle;
  rq.BWPSize = (uint16_t)po->BWPSize, rq.BWPStart = (uint16_t)po->BWPStart;
  rq.number_rbs = (uint16_t)po->number_rbs, rq.start_rb = (uint16_t)po->start_rb;
  rq.start_symbol = (uint8_t)po->start_symbol, rq.number_symbols = (uint8_t)po->number_symbols;
  rq.resource_alloc = (uint8_t)po->resource_alloc, rq.refPoint = (uint8_t)po->refPoint;
  rq.dlDmrsSymbPos = (uint16_t)po->dlDmrsSymbPos, rq.dmrs_ports = (uint16_t)po->dmrs_ports;
  rq.n_dmrs_cdm_groups = (uint8_t)po->n_dmrs_cdm_groups, rq.nscid = (uint8_t)po->nscid;
  rq.vrb_to_prb_mapping = (uint8_t)po->vrb_to_prb_mapping, rq.zp_csi_rs_trigger = (uint8_t)po->zp_csi_rs_trigger;
  rq.rate_matching_ind = (uint8_t)po->rate_matching_ind, rq.harq_process_nbr = (uint8_t)po->harq_process_nbr;
  rq.n_rect = (uint8_t)(rr->n > 255 ? 255 : rr->n); /* u5r_rects counts a 17th rectangle (n 17, rej 5): the builder's n_rect > 16
                                                         check then gives BAD_INPUT with empty words, as ue_fab_pdsch_rects */
  rq.cell_valid = 1;
  rq.dlDmrsScramblingId = (uint16_t)po->dlDmrsScramblingId, rq.dlDataScramblingId = (uint16_t)po->dlDataScramblingId;
  rq.pduBitmap = (uint16_t)po->pduBitmap;
  rq.qamModOrder = (uint8_t)po->cw[0].qamModOrder, rq.Nl = (uint8_t)po->cw[0].Nl;
  rq.rv = (uint8_t)po->cw[0].rv, rq.ldpcBaseGraph = (uint8_t)po->cw[0].ldpcBaseGraph;
  rq.TBS = po->cw[0].TBS;
  rq.tbslbrm = po->tbslbrm;
  memcpy(rq.rb_bitmap, po->rb_bitmap, sizeof rq.rb_bitmap);
  for (int i = 0; i < rq.n_rect && i < 16; i++)
    rq.rect[i] = rr->r[i];
  const int v = r5c_pdsch_build(&rq, out);
  if (v == 0 && rr->rc) /* ue_fab_pdsch: if (v == 0 && r.rej) return out->verdict = r.rej */
    return out->verdict = rr->rc;
  return v;
}
