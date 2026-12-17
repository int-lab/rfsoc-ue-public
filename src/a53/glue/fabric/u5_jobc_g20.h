/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u5_jobc_g20.h: Fast count of the PDSCH's available resource elements for the job compiler.
 */
/* u5_jobc with an O(symbols x RBs x active rectangles) count of G's unavailable / direct REs instead of per-RE loop.
 *
 * In plain words: job compiler counts the PDSCH's rate-matching REs by asking "is this RE masked?" for EVERY RE of
 * the allocation: 12 symbols x 273 RBs x 12 REs = ~39 000 calls of masked(), each a loop over the rectangles. On the
 * A53 (UE_thread, P7) that is ~300 us per full-band TB - the glue's CPU growth under DL traffic. This version gives
 * the same numbers from the per-RB OR of the rectangles that cover the symbol: a symbol without any rectangle (most
 * of them) is one multiplication; a symbol with k rectangles is one 12-bit OR + popcount per RB. Everything else
 * (rejects, OAI's nr_get_G / nr_segmentation / nr_get_E, k0, the descriptor and the back words) is u5_jobc's code,
 * unchanged. */
#ifndef U5_JOBC_G20_H
#define U5_JOBC_G20_H
#include <string.h>
#include "u5_jobc.h"
#include "PHY/CODING/coding_defs.h"
#include "PHY/NR_TRANSPORT/nr_transport_common_proto.h"

uint32_t nr_get_G(uint16_t nb_rb, uint16_t nb_symb_sch, uint8_t nb_re_dmrs, uint16_t length_dmrs, uint32_t unav_res, uint8_t Qm, uint8_t Nl);
int nr_get_E(uint32_t G, uint8_t C, uint8_t Qm, uint8_t Nl, uint8_t r);

static inline void u5g_put(uint8_t *d, int hi, int lo, uint64_t v)
{
  for (int b = lo; b <= hi; b++) {
    const int x = (v >> (b - lo)) & 1;
    d[b >> 3] = (uint8_t)((d[b >> 3] & ~(1u << (b & 7))) | (x << (b & 7)));
  }
}
static inline uint64_t u5g_f64(uint64_t w, int hi, int lo, uint64_t v)
{
  return w | ((v & ((hi - lo == 63) ? ~0ull : ((1ull << (hi - lo + 1)) - 1))) << lo);
}
static inline int u5g_rb_blocks(const uint8_t *bm, int n)
{
  int bl = 0, prev = 0;
  for (int i = 0; i < n; i++) {
    const int b = (bm[i >> 3] >> (i & 7)) & 1;
    bl += b && !prev;
    prev = b;
  }
  return bl;
}
/* u5_jobc's G loop, counted per RB: unav = masked non-DMRS REs, direct = the other non-DMRS REs. masked(in, l, rb, re) is
   "some rectangle i with bit l of sym, rb0 <= rb <= rb1, rb <= 274, its parity rule (par 1: even RBs, par 2: odd RBs, else
   all) and bit re of pat" -> per RB the OR of the qualifying rectangles' pat (bits 0..11; re < 12 only) */
static inline void u5g_count(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, int cdm, int crb0,
                             uint32_t *unav_o, uint32_t *direct_o)
{
  uint32_t unav = 0, direct = 0;
  for (int l = p->start_symbol; l < p->start_symbol + p->number_symbols; l++) {
    const int dm = (p->dlDmrsSymbPos >> l) & 1;
    const unsigned dmask = dm ? (cdm == 2 ? 0xFFFu : 0x555u) : 0u; /* is_dmrs: dm && (cdm == 2 || re % 2 == 0) */
    const unsigned dat = 0xFFFu & ~dmask;
    const int ndat = __builtin_popcount(dat);
    const u5_rect_t *act[16];
    int na = 0;
    for (int i = 0; i < in->n_rect && i < 16; i++)
      if ((in->rect[i].sym >> l) & 1)
        act[na++] = &in->rect[i];
    if (!na) {
      direct += (uint32_t)ndat * (uint32_t)p->number_rbs;
      continue;
    }
    for (int rb = crb0; rb < crb0 + p->number_rbs; rb++) {
      unsigned m = 0;
      if (rb <= 274)
        for (int k = 0; k < na; k++) {
          const u5_rect_t *r = act[k];
          if (rb < r->rb0 || rb > r->rb1)
            continue;
          if ((r->par == 1 && (rb & 1)) || (r->par == 2 && !(rb & 1)))
            continue;
          m |= r->pat;
        }
      const int u = __builtin_popcount(m & dat);
      unav += (uint32_t)u;
      direct += (uint32_t)(ndat - u);
    }
  }
  *unav_o = unav;
  *direct_o = direct;
}

static inline int u5_jobc_g20(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, u5_jobc_out_t *o)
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
  u5g_count(p, in, cdm, crb0, &unav, &direct);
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
  uint8_t *d = o->desc;
  u5g_put(d, 9, 0, in->frame); u5g_put(d, 14, 10, in->slot); u5g_put(d, 30, 15, in->rnti); u5g_put(d, 36, 31, in->ctx);
  u5g_put(d, 68, 37, in->handle); u5g_put(d, 84, 69, p->dlDataScramblingId); u5g_put(d, 108, 85, o->G); u5g_put(d, 109, 109, in->fft == 2048);
  u5g_put(d, 118, 110, p->BWPStart); u5g_put(d, 127, 119, p->start_rb); u5g_put(d, 136, 128, p->number_rbs);
  u5g_put(d, 140, 137, p->start_symbol); u5g_put(d, 144, 141, p->number_symbols); u5g_put(d, 158, 145, p->dlDmrsSymbPos);
  u5g_put(d, 160, 159, cdm); u5g_put(d, 162, 161, __builtin_ctz(p->dmrs_ports | 0x10) & 3); u5g_put(d, 163, 163, p->nscid);
  u5g_put(d, 179, 164, p->dlDmrsScramblingId); u5g_put(d, 180, 180, p->refPoint); u5g_put(d, 184, 181, cw->qamModOrder);
  u5g_put(d, 188, 185, o->rej);
  for (int m = 0; m < in->n_rect && m < U5_JOBC_NMASK; m++) {
    const int b = 192 + 48 * m; const u5_rect_t *r = &in->rect[m];
    u5g_put(d, b, b, 1); u5g_put(d, b + 14, b + 1, r->sym); u5g_put(d, b + 23, b + 15, r->rb0); u5g_put(d, b + 32, b + 24, r->rb1);
    u5g_put(d, b + 44, b + 33, r->pat); u5g_put(d, b + 46, b + 45, r->par);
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
