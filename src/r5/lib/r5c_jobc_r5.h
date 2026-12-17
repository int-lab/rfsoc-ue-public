/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_jobc_r5.h: A job compiler that is cheap enough for the R5, same output as the A53's.
 */
/* In plain words: on the R5 the glue's compiler costs ~21 000 instructions per job on average and ~208 000 at worst:
 * (1) for every symbol that has a rate-matching rectangle it still walks all 273 RBs x the rectangles, and (2) it
 * writes the 640-bit descriptor one bit at a time. Here (1) the RB range is cut into segments at the rectangles'
 * edges (inside a segment the covering rectangles do not change; even and odd RBs are counted apart for the parity
 * rule), so a symbol costs O(segments x rectangles) instead of O(273 x rectangles), and
 * (2) fields are written 32 bits at a time. Rejects, OAI's nr_get_G / nr_segmentation / nr_get_E (same calls, same
 * order), k0, and the back words are u5_jobc_g20's text unchanged. */
#ifndef R5C_JOBC_R5_H
#define R5C_JOBC_R5_H
#include "u5_jobc_g20.h"

static inline void r5j_put(uint32_t *w, int hi, int lo, uint64_t v)
{
  int n = hi - lo + 1;
  if (n < 64) v &= (1ull << n) - 1u;
  while (n > 0) {
    const int wi = lo >> 5, bo = lo & 31;
    int take = 32 - bo;
    if (take > n) take = n;
    const uint32_t mask = (take == 32 ? 0xFFFFFFFFu : ((1u << take) - 1u)) << bo;
    w[wi] = (w[wi] & ~mask) | (((uint32_t)v << bo) & mask);
    v >>= take;
    lo += take;
    n -= take;
  }
}

/* unav / direct exactly as u5g_count */
static inline void r5j_count(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, int cdm, int crb0, uint32_t *unav_o,
                             uint32_t *direct_o)
{
  uint32_t unav = 0, direct = 0;
  const int nrb = p->number_rbs, end = crb0 + nrb;           /* PDSCH CRBs [crb0, end) */
  const int lim = end < 275 ? end : 275;                      /* masked only where rb <= 274 */
  for (int l = p->start_symbol; l < p->start_symbol + p->number_symbols; l++) {
    const int dm = (p->dlDmrsSymbPos >> l) & 1;
    const unsigned dmask = dm ? (cdm == 2 ? 0xFFFu : 0x555u) : 0u;
    const unsigned dat = 0xFFFu & ~dmask;
    const int ndat = __builtin_popcount(dat);
    const u5_rect_t *act[16];
    int na = 0;
    for (int i = 0; i < in->n_rect && i < 16; i++)
      if (((in->rect[i].sym >> l) & 1) && in->rect[i].rb0 <= in->rect[i].rb1)
        act[na++] = &in->rect[i];
    direct += (uint32_t)ndat * (uint32_t)nrb;
    if (!na || lim <= crb0) continue;
    /* segment edges inside [crb0, lim) */
    int e[2 * 16 + 2], ne = 0;
    e[ne++] = crb0;
    e[ne++] = lim;
    for (int k = 0; k < na; k++) {
      const int a = act[k]->rb0, b = act[k]->rb1 + 1;
      if (a > crb0 && a < lim) e[ne++] = a;
      if (b > crb0 && b < lim) e[ne++] = b;
    }
    for (int i = 1; i < ne; i++) { /* insertion sort, <= 34 entries */
      const int x = e[i];
      int j = i - 1;
      while (j >= 0 && e[j] > x) { e[j + 1] = e[j]; j--; }
      e[j + 1] = x;
    }
    for (int s = 0; s + 1 < ne; s++) {
      const int a = e[s], b = e[s + 1];
      if (a >= b) continue;
      unsigned me = 0, mo = 0;
      for (int k = 0; k < na; k++) {
        const u5_rect_t *r = act[k];
        if (a < r->rb0 || b - 1 > r->rb1) continue;            /* edges are cut at every rectangle: all or nothing */
        if (r->par != 2) me |= r->pat;                         /* par 1: even RBs only; par 2: odd only; else all */
        if (r->par != 1) mo |= r->pat;
      }
      const int n_even = ((b + 1) >> 1) - ((a + 1) >> 1), n_odd = (b - a) - n_even;
      unav += (uint32_t)n_even * (uint32_t)__builtin_popcount(me & dat) + (uint32_t)n_odd * (uint32_t)__builtin_popcount(mo & dat);
    }
  }
  *unav_o = unav;
  *direct_o = direct - unav;
}

static inline int r5c_jobc_r5(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, u5_jobc_out_t *o)
{
  memset(o, 0, sizeof *o);
  const fapi_nr_dl_cw_info_t *cw = &p->cw_info[0];
  const int Nl = cw->Nl ? cw->Nl : 1, cdm = p->n_dmrs_cdm_groups, crb0 = p->BWPStart + p->start_rb;
  if (p->pduBitmap & 1) o->rej = 2;
  else if (p->resource_alloc == 0 && u5g_rb_blocks(p->rb_bitmap, p->BWPSize) > 1) o->rej = 3;
  else if (p->vrb_to_prb_mapping) o->rej = 4;
  else if (in->n_rect > U5_JOBC_NMASK) o->rej = 5;
  else if (Nl != 1 || (p->dmrs_ports & ~0xFu) || __builtin_popcount(p->dmrs_ports) != 1) o->rej = 6;
  else if (p->zp_csi_rs_trigger || p->rate_matching_ind) o->rej = 7;
  o->qm = cw->qamModOrder; o->rv = cw->rv; o->TBS = cw->TBS; o->tbslbrm = p->tbslbrm;
  uint32_t unav = 0, direct = 0;
  r5j_count(p, in, cdm, crb0, &unav, &direct);
  o->G = nr_get_G(p->number_rbs, p->number_symbols, 6 * cdm, __builtin_popcount(p->dlDmrsSymbPos), unav, cw->qamModOrder, Nl);
  o->G_direct = direct * cw->qamModOrder * Nl;
  o->BG = cw->ldpcBaseGraph;
  const unsigned B = cw->TBS + (cw->TBS > 3824 ? 24 : 16);
  unsigned C, K, Z, F;
  nr_segmentation(NULL, NULL, B, &C, &K, &Z, &F, (uint8_t)o->BG);
  o->C = C; o->K = K; o->Z = Z; o->F = F;
  o->Kp = K - F;
  o->E1 = nr_get_E(o->G, C, cw->qamModOrder, Nl, 0);
  o->first_rE2 = C;
  for (unsigned r = 0; r < C; r++) if ((uint32_t)nr_get_E(o->G, C, cw->qamModOrder, Nl, r) != o->E1) { o->first_rE2 = r; break; }
  o->E2 = o->first_rE2 < C ? (uint32_t)nr_get_E(o->G, C, cw->qamModOrder, Nl, o->first_rE2) : o->E1;
  o->N = (o->BG == 1 ? 66 : 50) * Z;
  o->Ncb = o->N;
  if (p->tbslbrm) { const uint32_t nref = (3 * p->tbslbrm) / (2 * C); if (nref < o->Ncb) o->Ncb = nref; }
  static const int num[2][4] = {{0, 17, 33, 56}, {0, 13, 25, 43}};
  o->k0 = cw->rv ? (uint32_t)((num[o->BG - 1][cw->rv] * o->Ncb / o->N) * Z) : 0;
  uint32_t d[20];
  memset(d, 0, sizeof d);
  r5j_put(d, 9, 0, in->frame); r5j_put(d, 14, 10, in->slot); r5j_put(d, 30, 15, in->rnti); r5j_put(d, 36, 31, in->ctx);
  r5j_put(d, 68, 37, in->handle); r5j_put(d, 84, 69, p->dlDataScramblingId); r5j_put(d, 108, 85, o->G); r5j_put(d, 109, 109, in->fft == 2048);
  r5j_put(d, 118, 110, p->BWPStart); r5j_put(d, 127, 119, p->start_rb); r5j_put(d, 136, 128, p->number_rbs);
  r5j_put(d, 140, 137, p->start_symbol); r5j_put(d, 144, 141, p->number_symbols); r5j_put(d, 158, 145, p->dlDmrsSymbPos);
  r5j_put(d, 160, 159, cdm); r5j_put(d, 162, 161, __builtin_ctz(p->dmrs_ports | 0x10) & 3); r5j_put(d, 163, 163, p->nscid);
  r5j_put(d, 179, 164, p->dlDmrsScramblingId); r5j_put(d, 180, 180, p->refPoint); r5j_put(d, 184, 181, cw->qamModOrder);
  r5j_put(d, 188, 185, o->rej);
  for (int m = 0; m < in->n_rect && m < U5_JOBC_NMASK; m++) {
    const int b = 192 + 48 * m; const u5_rect_t *r = &in->rect[m];
    r5j_put(d, b, b, 1); r5j_put(d, b + 14, b + 1, r->sym); r5j_put(d, b + 23, b + 15, r->rb0); r5j_put(d, b + 32, b + 24, r->rb1);
    r5j_put(d, b + 44, b + 33, r->pat); r5j_put(d, b + 46, b + 45, r->par);
  }
  for (int k = 0; k < 20; k++) { /* little-endian bytes = u5_jobc's desc[] */
    o->desc[4 * k] = (uint8_t)d[k], o->desc[4 * k + 1] = (uint8_t)(d[k] >> 8);
    o->desc[4 * k + 2] = (uint8_t)(d[k] >> 16), o->desc[4 * k + 3] = (uint8_t)(d[k] >> 24);
  }
  uint64_t w0 = 0, w1 = 0, w2 = 0, w3 = 0;
  w0 = u5g_f64(w0, 7, 0, 10); w0 = u5g_f64(w0, 20, 16, in->slot); w0 = u5g_f64(w0, 30, 21, in->frame); w0 = u5g_f64(w0, 45, 40, in->ctx);
  w1 = u5g_f64(w1, 19, 0, cw->TBS / 8); w1 = u5g_f64(w1, 20, 20, o->BG == 2); w1 = u5g_f64(w1, 22, 21, cw->rv); w1 = u5g_f64(w1, 26, 23, cw->qamModOrder);
  w1 = u5g_f64(w1, 29, 29, in->ndi); w1 = u5g_f64(w1, 34, 30, p->harq_process_nbr); w1 = u5g_f64(w1, 50, 35, in->rnti);
  w2 = u5g_f64(w2, 31, 0, in->handle); w2 = u5g_f64(w2, 47, 32, p->dlDataScramblingId);
  w3 = u5g_f64(w3, 23, 0, o->G); w3 = u5g_f64(w3, 47, 24, p->tbslbrm); w3 = u5g_f64(w3, 56, 48, p->number_rbs);
  o->w[0] = w0; o->w[1] = w1; o->w[2] = w2; o->w[3] = w3;
  return o->rej;
}
#endif
