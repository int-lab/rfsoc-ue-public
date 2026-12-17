/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u5_jobc.c: PDSCH job compiler: OAI's downlink PDU -> the fabric's PDSCH job words (interface in u5_jobc.h).
 */
/* job compiler, C library (interface and rules in u5_jobc.h). */
#include <string.h>
#include "u5_jobc.h"
#include "PHY/CODING/coding_defs.h"
#include "PHY/NR_TRANSPORT/nr_transport_common_proto.h"

uint32_t nr_get_G(uint16_t nb_rb, uint16_t nb_symb_sch, uint8_t nb_re_dmrs, uint16_t length_dmrs, uint32_t unav_res, uint8_t Qm, uint8_t Nl);
int nr_get_E(uint32_t G, uint8_t C, uint8_t Qm, uint8_t Nl, uint8_t r);

static void put(uint8_t *d, int hi, int lo, uint64_t v) {   /* bits [hi:lo] of a little-endian byte array */
  for (int b = lo; b <= hi; b++) {
    const int x = (v >> (b - lo)) & 1;
    d[b >> 3] = (uint8_t)((d[b >> 3] & ~(1u << (b & 7))) | (x << (b & 7)));
  }
}
static uint64_t f64(uint64_t w, int hi, int lo, uint64_t v) { return w | ((v & ((hi - lo == 63) ? ~0ull : ((1ull << (hi - lo + 1)) - 1))) << lo); }
static int popc(uint32_t x) { return __builtin_popcount(x); }

/* is RE re of common RB rb in symbol l masked by a rectangle (scripts/u5_job.py full_mask) */
static int masked(const u5_jobc_in_t *in, int l, int rb, int re) {
  for (int i = 0; i < in->n_rect; i++) {
    const u5_rect_t *r = &in->rect[i];
    if (!((r->sym >> l) & 1) || rb < r->rb0 || rb > r->rb1 || rb > 274) continue;
    if ((r->par == 1 && (rb & 1)) || (r->par == 2 && !(rb & 1))) continue;
    if ((r->pat >> re) & 1) return 1;
  }
  return 0;
}

static int rb_blocks(const uint8_t *bm, int n) {   /* contiguous blocks of set RBs in OAI's UE rb_bitmap (bit per RB) */
  int bl = 0, prev = 0;
  for (int i = 0; i < n; i++) { const int b = (bm[i >> 3] >> (i & 7)) & 1; bl += b && !prev; prev = b; }
  return bl;
}

int u5_jobc(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, u5_jobc_out_t *o) {
  memset(o, 0, sizeof *o);
  const fapi_nr_dl_cw_info_t *cw = &p->cw_info[0];
  const int Nl = cw->Nl ? cw->Nl : 1, cdm = p->n_dmrs_cdm_groups, crb0 = p->BWPStart + p->start_rb;
  /* reject rule (scripts/u5_job.py reject_code) */
  if (p->pduBitmap & 1) o->rej = 2;
  else if (p->resource_alloc == 0 && rb_blocks(p->rb_bitmap, p->BWPSize) > 1) o->rej = 3;
  else if (p->vrb_to_prb_mapping) o->rej = 4;
  else if (in->n_rect > U5_JOBC_NMASK) o->rej = 5;
  else if (Nl != 1 || (p->dmrs_ports & ~0xFu) || popc(p->dmrs_ports) != 1) o->rej = 6;
  else if (p->zp_csi_rs_trigger || p->rate_matching_ind) o->rej = 7;
  o->qm = cw->qamModOrder; o->rv = cw->rv; o->TBS = cw->TBS; o->tbslbrm = p->tbslbrm;
  /* G: OAI's nr_get_G with the masked REs outside DMRS REs as unav_res; and directly (u5_job.py data_re) */
  uint32_t unav = 0, direct = 0;
  for (int l = p->start_symbol; l < p->start_symbol + p->number_symbols; l++) {
    const int dm = (p->dlDmrsSymbPos >> l) & 1;
    for (int rb = crb0; rb < crb0 + p->number_rbs; rb++)
      for (int re = 0; re < 12; re++) {
        const int is_dmrs = dm && (cdm == 2 || re % 2 == 0);
        if (is_dmrs) continue;
        if (masked(in, l, rb, re)) unav++; else direct++;
      }
  }
  o->G = nr_get_G(p->number_rbs, p->number_symbols, 6 * cdm, popc(p->dlDmrsSymbPos), unav, cw->qamModOrder, Nl);
  o->G_direct = direct * cw->qamModOrder * Nl;
  /* segmentation (OAI's), base graph from the PDU as OAI's UE takes it */
  o->BG = cw->ldpcBaseGraph;
  const unsigned B = cw->TBS + (cw->TBS > 3824 ? 24 : 16);
  unsigned C, K, Z, F;
  nr_segmentation(NULL, NULL, B, &C, &K, &Z, &F, (uint8_t)o->BG);
  o->C = C; o->K = K; o->Z = Z; o->F = F;
  o->Kp = K - F;
  /* E per CB (OAI's nr_get_E), Ncb with LBRM and k0 (TS 38.212 5.4.2.1) */
  o->E1 = nr_get_E(o->G, C, cw->qamModOrder, Nl, 0);
  o->first_rE2 = C;
  for (unsigned r = 0; r < C; r++) if ((uint32_t)nr_get_E(o->G, C, cw->qamModOrder, Nl, r) != o->E1) { o->first_rE2 = r; break; }
  o->E2 = o->first_rE2 < C ? (uint32_t)nr_get_E(o->G, C, cw->qamModOrder, Nl, o->first_rE2) : o->E1;   /* all equal: E2 = E1 (as u5_job.py) */
  o->N = (o->BG == 1 ? 66 : 50) * Z;
  o->Ncb = o->N;
  if (p->tbslbrm) { const uint32_t nref = (3 * p->tbslbrm) / (2 * C); if (nref < o->Ncb) o->Ncb = nref; }
  static const int num[2][4] = {{0, 17, 33, 56}, {0, 13, 25, 43}};
  o->k0 = cw->rv ? (uint32_t)((num[o->BG - 1][cw->rv] * o->Ncb / o->N) * Z) : 0;
  /* front descriptor (ue_u5.h ue_job_pack) */
  uint8_t *d = o->desc;
  put(d, 9, 0, in->frame); put(d, 14, 10, in->slot); put(d, 30, 15, in->rnti); put(d, 36, 31, in->ctx);
  put(d, 68, 37, in->handle); put(d, 84, 69, p->dlDataScramblingId); put(d, 108, 85, o->G); put(d, 109, 109, in->fft == 2048);
  put(d, 118, 110, p->BWPStart); put(d, 127, 119, p->start_rb); put(d, 136, 128, p->number_rbs);
  put(d, 140, 137, p->start_symbol); put(d, 144, 141, p->number_symbols); put(d, 158, 145, p->dlDmrsSymbPos);
  put(d, 160, 159, cdm); put(d, 162, 161, __builtin_ctz(p->dmrs_ports | 0x10) & 3); put(d, 163, 163, p->nscid);
  put(d, 179, 164, p->dlDmrsScramblingId); put(d, 180, 180, p->refPoint); put(d, 184, 181, cw->qamModOrder);
  put(d, 188, 185, o->rej);
  for (int m = 0; m < in->n_rect && m < U5_JOBC_NMASK; m++) {
    const int b = 192 + 48 * m; const u5_rect_t *r = &in->rect[m];
    put(d, b, b, 1); put(d, b + 14, b + 1, r->sym); put(d, b + 23, b + 15, r->rb0); put(d, b + 32, b + 24, r->rb1);
    put(d, b + 44, b + 33, r->pat); put(d, b + 46, b + 45, r->par);
  }
  /* back job words (PUSCH_DEC words of hls/common/d9.h + the UE context in w0 [45:40]) */
  uint64_t w0 = 0, w1 = 0, w2 = 0, w3 = 0;
  w0 = f64(w0, 7, 0, 10); w0 = f64(w0, 20, 16, in->slot); w0 = f64(w0, 30, 21, in->frame); w0 = f64(w0, 45, 40, in->ctx);
  w1 = f64(w1, 19, 0, cw->TBS / 8); w1 = f64(w1, 20, 20, o->BG == 2); w1 = f64(w1, 22, 21, cw->rv); w1 = f64(w1, 26, 23, cw->qamModOrder);
  w1 = f64(w1, 29, 29, in->ndi); w1 = f64(w1, 34, 30, p->harq_process_nbr); w1 = f64(w1, 50, 35, in->rnti);
  w2 = f64(w2, 31, 0, in->handle); w2 = f64(w2, 47, 32, p->dlDataScramblingId);
  w3 = f64(w3, 23, 0, o->G); w3 = f64(w3, 47, 24, p->tbslbrm); w3 = f64(w3, 56, 48, p->number_rbs);
  o->w[0] = w0; o->w[1] = w1; o->w[2] = w2; o->w[3] = w3;
  return o->rej;
}
