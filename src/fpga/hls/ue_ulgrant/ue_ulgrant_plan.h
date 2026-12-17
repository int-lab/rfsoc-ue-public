// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant_plan.h: The MAC PDU packing plan of ue_ulgrant: interface.
/* F-PUSCH: ue_ulgrant's packing plan as a synthesizable kernel. The plan decides, from the staging directory window
 * alone (no DDR read), which staged entries go into the TB, in which order and with which subheader width, and the
 * BSR / PHR the TB carries - exactly fp_pack's rules (ue_ulgrant.cpp). The C bench rebuilds the TB with it and
 * compares it byte for byte with fp_pack. v0.5: + the packing policy lc_pol[r] = prio [3:0], excluded [4], round-0
 * cap [31:8]; pol = FPO_* (ue_ulgrant.h). Only the match-mask schedule is kept. Two schedules of the same rule
 *   FPP_NAIVE  the model's loop nest: 8 LC rows x 2 queues x 32 window entries, one entry per clock (512 clocks)
 *   (default)  per LC row a 32-bit match mask per queue (all lcid compares in parallel), then only the matching entries
 *              are visited, by find-first-set (each entry belongs to one LC: <= 64 visits + 16 row / queue steps)
 * Window entry (32 bit): [31] live (inside base..next, staged and not yet packed), [29:24] lcid, [22:20] lcg, [15:0] length.
 * LC row (16 bit): [15] used, [13:8] lcid, [2:0] lcg - the layout ue_ulstage's lc_lo / lc_hi use. */
#ifndef UE_ULGRANT_PLAN_H
#define UE_ULGRANT_PLAN_H
#include <ap_int.h>
#include <stdint.h>

#define FPP_WIN 32
#define FPP_ROWS 8
#define FPP_STEPS 64

typedef ap_uint<32> fpp_went_t;
typedef ap_uint<8> fpp_step_t; /* [7] valid, [6] 3-byte subheader, [5] queue, [4:0] window index */

void ue_ulgrant_plan(const fpp_went_t win0[FPP_WIN], const fpp_went_t win1[FPP_WIN], const ap_uint<16> lc_tab[FPP_ROWS],
                     const ap_int<33> lc_base[FPP_ROWS], const ap_uint<32> lc_pol[FPP_ROWS], ap_uint<8> pol, ap_uint<18> T,
                     ap_uint<1> bsr_per, ap_uint<1> phr_on,
                     fpp_step_t step[FPP_STEPS], ap_uint<7> &n_step, ap_uint<32> &map0, ap_uint<32> &map1, ap_uint<18> &cur_o,
                     ap_uint<18> &sdu_bytes, ap_uint<3> &bsr_type, ap_uint<3> &bsr_lcg, ap_uint<5> &bsr_idx,
                     ap_uint<64> &lcg_idx, ap_uint<1> &phr, ap_uint<1> &noroom);

/* the emit stage's C reference: the TB from the plan, the entries' bytes and the PHR bytes */
typedef struct {
  uint32_t T, n_step, cur, bsr_type, bsr_lcg, bsr_idx, phr;
  uint8_t step[FPP_STEPS], lcg_idx[8], ph, pcmax_b;
  uint8_t pad_byte; /* v0.5 policy register (OAI: 0) */
} fpp_plan_t;
static inline uint32_t fpp_emit(const fpp_plan_t *p, const uint32_t len[2][FPP_WIN], const uint8_t lcid[2][FPP_WIN],
                                const uint8_t *const bytes[2][FPP_WIN], uint8_t *tb)
{
  uint32_t c = 0;
  for (uint32_t s = 0; s < p->n_step; s++) {
    const int q = (p->step[s] >> 5) & 1, i = p->step[s] & 31, h3 = (p->step[s] >> 6) & 1;
    const uint32_t L = len[q][i];
    if (h3) {
      tb[c] = 0x40 | (lcid[q][i] & 0x3f), tb[c + 1] = (uint8_t)(L >> 8), tb[c + 2] = (uint8_t)L;
      c += 3;
    } else {
      tb[c] = lcid[q][i] & 0x3f, tb[c + 1] = (uint8_t)L;
      c += 2;
    }
    for (uint32_t k = 0; k < L; k++)
      tb[c + k] = bytes[q][i][k];
    c += L;
  }
  if (p->phr) {
    tb[c] = 0x39, tb[c + 1] = p->ph & 0x3f, tb[c + 2] = p->pcmax_b & 0x3f;
    c += 3;
  }
  if (p->bsr_type == 2 || p->bsr_type == 4) { /* short / short truncated */
    tb[c] = p->bsr_type == 2 ? 0x3D : 0x3B;
    tb[c + 1] = (uint8_t)((p->bsr_idx & 31) | (p->bsr_lcg << 5));
    c += 2;
  } else if (p->bsr_type == 1 || p->bsr_type == 3) { /* long / long truncated */
    const uint32_t sh = c, mark = c + 2;
    uint8_t bm = 0;
    c += 3;
    for (int g = 0; g < 8; g++)
      if (p->lcg_idx[g] && c < p->T)
        bm |= (uint8_t)(1u << g), tb[c++] = p->lcg_idx[g];
    tb[mark] = bm;
    tb[sh] = p->bsr_type == 1 ? 0x3E : 0x3C;
    tb[sh + 1] = (uint8_t)(c - mark);
  }
  const uint32_t pad = p->T - c;
  if (p->T > c) {
    tb[c++] = 0x3F;
    while (c < p->T)
      tb[c++] = p->pad_byte;
  }
  return pad;
}
#endif
