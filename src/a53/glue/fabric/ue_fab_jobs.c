/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_jobs.c: Adapters from OAI's structures to the four job compilers.
 */
/* the four job adapters of ue_fab_jobs.h (OAI structs -> lane words + verdict). Glue only: the compilers are u5_jobc,
 * u5_rect / u7_jobc, ue_pdcch_job and u8_pack.c. */
#include <string.h>
#include "ue_fab_jobs.h"
#include "u5_jobc.h"
#include "ue_pdcch_job.h"
#include <stdlib.h>
#include <stdatomic.h>
#include "u5_jobc_g20.h" /* the per-RB G count (UE_FAB_JOBC_FAST) */

/* UE_FAB_JOBC_FAST = 0 (unset): u5_jobc (per-RE G loop, ~0.3 ms per full-band TB on the A53); 1: u5_jobc_g20 (same
  output, per-RB count); 2: as 1 + every 64th job also through u5_jobc, compared (a difference is counted and the
  reference output is used). Read once, on the first PDSCH job. */
static int g_jobc_fast = -1;
static atomic_ullong g_jobc_n[4]; /* fast, reference, checked, differences */
static int jobc_mode(void)
{
  if (g_jobc_fast < 0) {
    const char *e = getenv("UE_FAB_JOBC_FAST");
    const int v = e ? atoi(e) : 0;
    g_jobc_fast = v == 1 || v == 2 ? v : 0;
  }
  return g_jobc_fast;
}
int ue_fab_jobc_mode(void) { return jobc_mode(); }
void ue_fab_jobc_stats(uint64_t v[4])
{
  for (int i = 0; i < 4; i++) v[i] = atomic_load_explicit(&g_jobc_n[i], memory_order_relaxed);
}
static void jobc_run(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, u5_jobc_out_t *o)
{
  const int m = jobc_mode();
  if (!m) {
    u5_jobc(p, in, o);
    atomic_fetch_add_explicit(&g_jobc_n[1], 1, memory_order_relaxed);
    return;
  }
  u5_jobc_g20(p, in, o);
  const unsigned long long n = atomic_fetch_add_explicit(&g_jobc_n[0], 1, memory_order_relaxed);
  if (m == 2 && n % 64 == 0) {
    u5_jobc_out_t r;
    u5_jobc(p, in, &r);
    atomic_fetch_add_explicit(&g_jobc_n[2], 1, memory_order_relaxed);
    if (memcmp(&r, o, sizeof r)) {
      atomic_fetch_add_explicit(&g_jobc_n[3], 1, memory_order_relaxed);
      *o = r;
    }
  }
}

static void job_init(ue_fab_job_t *o, int stage, int frame, int slot, uint32_t tag, int lane_bits)
{
  u9w_t *v = o->w.v;
  const int cap = o->w.cap;
  memset(o, 0, sizeof(*o));
  u9w_init(&o->w, v, cap);
  o->stage = stage;
  o->frame = frame;
  o->slot = slot;
  o->tag = tag;
  o->lane_bits = lane_bits;
}

int ue_fab_pdsch_rects(const ue_fab_cell_t *c, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_rect_t *rect,
                       int n_rect, int rnti, int harq_ctx, int ndi, int frame, int slot, uint32_t tag, ue_fab_job_t *out)
{
  job_init(out, UE_FAB_PDSCH, frame, slot, tag, 64);
  if (!c || !c->valid) return out->verdict = UE_FAB_V_NO_CELL;
  if (n_rect < 0 || n_rect > 16) return out->verdict = UE_FAB_V_BAD_INPUT;
  u5_jobc_in_t in;
  memset(&in, 0, sizeof(in));
  in.frame = frame;
  in.slot = slot;
  in.fft = c->fft;
  in.ctx = harq_ctx;
  in.ndi = ndi;
  in.rnti = rnti;
  in.handle = tag;
  in.n_rect = n_rect;
  if (n_rect) memcpy(in.rect, rect, sizeof(u5_rect_t) * n_rect);
  u5_jobc_out_t o;
  jobc_run(p, &in, &o); /* u5_jobc or u5_jobc_g20 (UE_FAB_JOBC_FAST) */
  for (int k = 0; k < 10; k++) {
    uint64_t w = 0;
    for (int b = 0; b < 8; b++) w |= (uint64_t)o.desc[8 * k + b] << (8 * b);
    u9w_push(&out->w, w, 0);
  }
  for (int k = 0; k < 4; k++) u9w_push(&out->w, o.w[k], k == 3);
  out->tbs = o.TBS;
  if (out->w.overflow) return out->verdict = UE_FAB_V_OVERFLOW;
  /* a front reject (codes 2..7): the descriptor is still complete (would answer it with a NACK record); the verdict
    tells the hook to keep the PDSCH in OAI */
  return out->verdict = o.rej;
}

int ue_fab_cell_dl(ue_fab_cell_t *c, const fapi_nr_config_request_t *cfg, int fft, int n_rb_dl, int symbols_per_slot,
                   int slots_per_frame, int nrx, int mu, int ssb_type, int lmax, int fr)
{
  c->fft = fft;
  c->n_rb_dl = n_rb_dl;
  c->symbols_per_slot = symbols_per_slot;
  c->slots_per_frame = slots_per_frame;
  c->nrx = nrx;
  c->prune = 1;
  return u5r_ssb_init(&c->ssb, mu, ssb_type, lmax, slots_per_frame, cfg->ssb_config.scs_common,
                      cfg->ssb_table.ssb_offset_point_a, cfg->ssb_table.ssb_subcarrier_offset, fr, cfg->ssb_table.ssb_period,
                      cfg->ssb_table.ssb_mask_list[0].ssb_mask, cfg->ssb_table.ssb_mask_list[1].ssb_mask);
}

int ue_fab_pdsch(const ue_fab_cell_t *c, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, int rnti, int rnti_type, int si_ind,
                 int harq_ctx, int ndi, int frame, int slot, uint32_t tag, ue_fab_job_t *out)
{
  if (!c || !c->valid) {
    job_init(out, UE_FAB_PDSCH, frame, slot, tag, 64);
    return out->verdict = UE_FAB_V_NO_CELL;
  }
  u5r_out_t r;
  const int rr = u5r_rects(p, rnti_type, si_ind, c->ssb.valid ? &c->ssb : NULL, frame, slot, c->prune, &r);
  if (rr == U5R_BAD_INPUT) {
    job_init(out, UE_FAB_PDSCH, frame, slot, tag, 64);
    return out->verdict = UE_FAB_V_BAD_INPUT;
  }
  /* more than 8 rectangles: u5_jobc's own reject rule (code 5) sees n_rect > U5_JOBC_NMASK */
  const int v = ue_fab_pdsch_rects(c, p, r.r, r.n, rnti, harq_ctx, ndi, frame, slot, tag, out);
  if (v == 0 && r.rej) return out->verdict = r.rej;
  return v;
}

int ue_fab_pdcch(const ue_fab_cell_t *c, const fapi_nr_dl_config_dci_dl_pdu_rel15_t *ss, int nss, int frame, int slot,
                 uint32_t tag, ue_fab_job_t *out)
{
  job_init(out, UE_FAB_PDCCH, frame, slot, tag, 32);
  if (!c || !c->valid) return out->verdict = UE_FAB_V_NO_CELL;
  if (nss < 0 || nss > FAPI_NR_MAX_SS) return out->verdict = UE_FAB_V_BAD_INPUT;
  static __thread ue_pdcch_job_t j; /* 2 kB + per-SS scratch: not on the radio thread's stack */
  const int nw = ue_pdcch_job_compile(ss, nss, frame, slot, c->symbols_per_slot, tag, &j);
  if (nw < 0) return out->verdict = UE_FAB_V_OVERFLOW;
  for (int k = 0; k < nw; k++) u9w_push(&out->w, j.w[k], k == nw - 1);
  if (out->w.overflow) return out->verdict = UE_FAB_V_OVERFLOW;
  int first = 0;
  for (int s = 0; s < j.nss; s++)
    if (j.ss[s].reject) {
      out->n_rej_ss++;
      if (!first) first = j.ss[s].reject;
    }
  /* a rejected search space is skipped by the fabric: the slot's DCIs of that SS would be lost in authority, so the
     verdict is the first reject reason (the hook keeps the slot's PDCCH in OAI, or runs it in shadow only) */
  return out->verdict = first;
}

int ue_fab_ul(ue_fab_cell_t *c, const u7c_slot_t *s, const fapi_nr_ul_config_request_pdu_t *pdus, int n, const u7c_opt_t *opt,
              const uint8_t *tb, uint32_t tag, ue_fab_job_t *out, int *rej)
{
  job_init(out, UE_FAB_UL, s->frame, s->slot, tag, 64);
  if (!c || !c->valid) return out->verdict = UE_FAB_V_NO_CELL;
  const int nd = u7c_slot(&c->ul, s, pdus, n, opt, tb, &out->w, rej);
  if (nd < 0 || out->w.overflow) return out->verdict = UE_FAB_V_OVERFLOW;
  /* per-PDU refusals are in rej[] (those PDUs are left out of the job and stay in OAI); the job itself is valid */
  return out->verdict = 0;
}

int ue_fab_meas(const ue_fab_cell_t *c, const fapi_nr_dl_config_csirs_pdu_rel15_t *csi,
                const fapi_nr_dl_config_csiim_pdu_rel15_t *im, int res, int frame, int slot, uint32_t tag, ue_fab_job_t *out)
{
  job_init(out, UE_FAB_MEAS, frame, slot, tag, 64);
  if (!c || !c->valid) return out->verdict = UE_FAB_V_NO_CELL;
  if ((csi != NULL) == (im != NULL)) return out->verdict = UE_FAB_V_BAD_INPUT;
  u8p_job_t j;
  const int r = csi ? u8p_nzp(csi, frame, slot, res, &j) : u8p_im(im, frame, slot, c->n_rb_dl, &j);
  if (r) return out->verdict = r;
  uint64_t w[2];
  if (u8p_pack(&j, w)) return out->verdict = U8P_REJ_FIELD;
  out->ports = j.ports;
  u9w_push(&out->w, w[0], 0);
  u9w_push(&out->w, w[1], 1);
  return out->verdict = out->w.overflow ? UE_FAB_V_OVERFLOW : 0;
}
