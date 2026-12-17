// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant_plan_core.h: The MAC PDU packing plan of ue_ulgrant: implementation.
/* F-PUSCH: the packing plan as an inline function.
 * Rules = fp_pack's (ue_ulgrant.cpp); interface and window / LC row layouts: ue_ulgrant_plan.h. v0.5: the packing
 * policy (lc_pol / pol = fp_pcfg_t; zero = OAI). The mask of the row / queue being served is computed when the plan
 * moves to it (32 comparators), remsum compares each entry with the 8 rows, and the LCG sums are one adder tree in a
 * loop. Same rule, same order (tb_plan / tb_ulgrant). */
#ifndef UE_ULGRANT_PLAN_CORE_H
#define UE_ULGRANT_PLAN_CORE_H
#include "ue_ulgrant_plan.h"
#include "oai_tables.h"

static ap_uint<8> bsr_index(ap_uint<32> v, bool is_long)
{
#pragma HLS INLINE off
  if (v == 0)
    return 0;
  ap_uint<9> jl = 0, ju = is_long ? 255 : 31;
bis:
  for (int it = 0; it < 8; it++) {
#pragma HLS PIPELINE off
    if (ju - jl > 1) {
      const ap_uint<9> jm = (ju + jl) >> 1;
      const ap_uint<32> t = is_long ? ap_uint<32>(OAI_LONG_BSR[jm(7, 0)]) : ap_uint<32>(OAI_SHORT_BSR[jm(4, 0)]);
      if (v >= t)
        jl = jm;
      else
        ju = jm;
    }
  }
  const ap_uint<32> tl = is_long ? ap_uint<32>(OAI_LONG_BSR[jl(7, 0)]) : ap_uint<32>(OAI_SHORT_BSR[jl(4, 0)]);
  return v == tl ? ap_uint<8>(jl) : ap_uint<8>(jl + 1);
}

static ap_uint<5> ctz32(ap_uint<32> m)
{
#pragma HLS INLINE
  // isolate the lowest set bit, then encode the one-hot word with 5 OR trees (log depth; the 32-step priority chain was
  // 5.9 ns of the mask loop's 8.42-ns path). Same result for every m (m = 0 -> 0, as before).
  const ap_uint<32> lo = m & ap_uint<32>(~m + 1);
  ap_uint<5> r = 0;
  for (int b = 0; b < 5; b++) {
#pragma HLS UNROLL
    ap_uint<32> sel = 0;
    for (int k = 0; k < 32; k++) {
#pragma HLS UNROLL
      sel[k] = (k >> b) & 1;
    }
    r[b] = (lo & sel).or_reduce();
  }
  return r;
}

// entry i of the queue's window belongs to LC row (used, lid) (computed per row / queue step, not as a matrix)
static ap_uint<32> fpp_match(const fpp_went_t win0[FPP_WIN], const fpp_went_t win1[FPP_WIN], ap_uint<1> q, bool used,
                             ap_uint<6> lid)
{
#pragma HLS INLINE
  ap_uint<32> m = 0;
  for (int i = 0; i < FPP_WIN; i++) {
#pragma HLS UNROLL
    const fpp_went_t e = q ? win1[i] : win0[i];
    m[i] = used && e[31] && e(29, 24) == lid;
  }
  return m;
}

static void fpp_plan(const fpp_went_t win0[FPP_WIN], const fpp_went_t win1[FPP_WIN], const ap_uint<16> lc_tab[FPP_ROWS],
                     const ap_int<33> lc_base[FPP_ROWS], const ap_uint<32> lc_pol[FPP_ROWS], ap_uint<8> pol, ap_uint<18> T,
                     ap_uint<1> bsr_per, ap_uint<1> phr_on,
                     fpp_step_t step[FPP_STEPS], ap_uint<7> &n_step, ap_uint<32> &map0, ap_uint<32> &map1, ap_uint<18> &cur_o,
                     ap_uint<18> &sdu_bytes, ap_uint<3> &bsr_type, ap_uint<3> &bsr_lcg, ap_uint<5> &bsr_idx,
                     ap_uint<64> &lcg_idx, ap_uint<1> &phr, ap_uint<1> &noroom)
{
#pragma HLS INLINE
#pragma HLS ARRAY_PARTITION variable=win0 type=complete
#pragma HLS ARRAY_PARTITION variable=win1 type=complete
#pragma HLS ARRAY_PARTITION variable=lc_tab type=complete
#pragma HLS ARRAY_PARTITION variable=lc_base type=complete
#pragma HLS ARRAY_PARTITION variable=lc_pol type=complete
  bool used[FPP_ROWS];
  ap_uint<6> lid[FPP_ROWS];
  ap_uint<3> lg[FPP_ROWS];
  bool any_lc = false;
  for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
    used[r] = lc_tab[r][15];
    lid[r] = lc_tab[r](13, 8);
    lg[r] = lc_tab[r](2, 0);
    any_lc = any_lc || used[r];
  }
  // ---- v0.5 policy: row r = prio [3:0], excluded [4], round-0 cap [31:8] (bytes)
  //      pol = FPO_* switches. Service order: rows by ascending prio, equal prio in row order.
  ap_uint<4> pr[FPP_ROWS];
  bool ex[FPP_ROWS];
  ap_uint<24> cap[FPP_ROWS];
#pragma HLS ARRAY_PARTITION variable=pr type=complete
#pragma HLS ARRAY_PARTITION variable=ex type=complete
#pragma HLS ARRAY_PARTITION variable=cap type=complete
  bool any_cap = false;
  for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
    pr[r] = lc_pol[r](3, 0);
    ex[r] = lc_pol[r][4];
    cap[r] = lc_pol[r](31, 8);
    any_cap = any_cap || (used[r] && !ex[r] && cap[r] != 0);
  }
  ap_uint<3> ord[FPP_ROWS];
#pragma HLS ARRAY_PARTITION variable=ord type=complete
  for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
    ord[r] = r;
  }
  for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
    ap_uint<3> rank = 0;
    for (int k = 0; k < FPP_ROWS; k++) {
#pragma HLS UNROLL
      if (pr[k] < pr[r] || (pr[k] == pr[r] && k < r))
        rank++;
    }
    ord[rank] = r;
  }
  const bool p_noreg = pol[0], p_noper = pol[1], p_nopad = pol[2], p_nophr = pol[3], p_skip = pol[4];
  // ---- LC remainders (OAI's LCID_buffer_remain: RLC + staged, unsent) and LCG bytes
  ap_uint<32> rem[FPP_ROWS];
#pragma HLS ARRAY_PARTITION variable=rem type=complete
  for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
    rem[r] = used[r] ? ap_uint<32>(lc_base[r](31, 0)) : ap_uint<32>(0);
  }
remsum:
  for (int k = 0; k < 2 * FPP_WIN; k++) {
#pragma HLS PIPELINE II = 1
    const int q = k >> 5, i = k & 31;
    const fpp_went_t e = q ? win1[i] : win0[i];
    for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
      if (used[r] && e[31] && e(29, 24) == lid[r])
        rem[r] += e(15, 0);
    }
  }
  ap_uint<32> lcgb[8];
#pragma HLS ARRAY_PARTITION variable=lcgb type=complete
lgs: // one adder tree, one LCG per clock
  for (int g = 0; g < 8; g++) {
#pragma HLS PIPELINE II = 1
    ap_uint<32> sum = 0;
    for (int r = 0; r < FPP_ROWS; r++) {
#pragma HLS UNROLL
      sum += (used[r] && lg[r] == g) ? rem[r] : ap_uint<32>(0);
    }
    lcgb[g] = sum;
  }
  ap_uint<4> nlcg = 0;
  for (int g = 0; g < 8; g++) {
#pragma HLS UNROLL
    nlcg += lcgb[g] != 0;
  }
  // ---- room for the BSR and the PHR (nr_ue_get_sdu_mac_ce_pre)
  ap_uint<18> bsr_len = 0;
  const bool reg = any_lc && !p_noreg, per = bsr_per && !p_noper;
  if (reg || per) {
    const ap_uint<18> lsz = nlcg + 3;
    if (nlcg > 1 && T >= lsz)
      bsr_len = lsz;
    else if ((nlcg > 0 && T >= 2) || per)
      bsr_len = 2;
  }
  ap_uint<18> phr_len = 0;
  noroom = 0;
  if (phr_on && !p_nophr) {
    if (T >= bsr_len + 3)
      phr_len = 3;
    else
      noroom = 1;
  }
  const ap_uint<18> end = T - bsr_len - phr_len;
  // ---- the LCP plan (fp_pack v0.5): LC by LC in the policy order, per LC its Q_hi then its Q_lo entries in window
  //      order; the first entry that does not fit ends the LC for the TB (dead; FPO_SKIP: tried further); nothing more
  //      once < 3 bytes are left; round 0 caps an LC at r0 bytes (alive when the cap ends it); round 1 (only with a cap
  //      and > 3 bytes left) serves the capped, alive LCs uncapped. One entry visit or one row / queue step per
  //      iteration.
  ap_uint<18> cur = 0, sb = 0;
  ap_uint<7> n = 0;
  ap_uint<32> mp[2] = {0, 0};
  bool full = false, done = false, ended = false;
  ap_uint<4> j = 0;
  ap_uint<1> q = 0, rnd = 0;
  ap_uint<8> dead = 0;
  ap_uint<24> tot = 0;
  ap_uint<3> row = ord[0];
  bool act = used[row] && !ex[row];
  ap_uint<32> m = 0;
  bool first = true; // the first iteration loads row ord[0]'s queue-0 mask (one fpp_match instance)
mask:
  for (int k = 0; k < 2 * (2 * FPP_WIN + 2 * FPP_ROWS) + 3; k++) {
#pragma HLS PIPELINE II = 2 // the recurrence find-first -> room -> req -> cur does not close in one rf_clk (9.05 ns at II 1)
    if (done || full)
      continue;
    // start-of-iteration copies for the row / queue step: an iteration either visits an entry (changes mp, dead) or steps
    // (reads them), never both, so the copies are the same values - and the step's mask does not chain behind the visit's
    // find-first -> mp write (8.42 ns estimated without them)
    const ap_uint<32> mpa = mp[0], mpb = mp[1];
    const ap_uint<8> dd0 = dead;
    bool reload = false;
    if (first) {
      first = false;
      reload = true;
    } else if (j == FPP_ROWS) { // the end of a round
      if (rnd == 0 && any_cap && end - cur > 3) {
        rnd = 1;
        j = 0;
        q = 0;
        ended = false;
        tot = 0;
        row = ord[0];
        act = used[row] && !ex[row] && !dd0[row] && cap[row] != 0;
        reload = true;
      } else
        done = true;
    } else if (m == 0 || ended) { // the next queue of this LC, or the next LC
      if (q == 0 && !ended) {
        q = 1;
      } else {
        j++;
        q = 0;
        ended = false;
        tot = 0;
        row = ord[j(2, 0)];
        act = j < FPP_ROWS && used[row] && !ex[row] && !dd0[row] && (rnd == 0 || cap[row] != 0);
      }
      reload = true;
    } else {
      const ap_uint<5> i = ctz32(m);
      m &= m - 1;
      const fpp_went_t e = q ? win1[i] : win0[i];
      const ap_uint<18> room = end - cur;
      if (room < 3) {
        full = true;
      } else {
        const ap_uint<18> hs = room < 256 ? 2 : 3;
        const ap_uint<32> rr = rem[row];
        ap_uint<32> req = ap_uint<32>(room - hs) < rr ? ap_uint<32>(room - hs) : rr;
        const ap_uint<24> cp = cap[row];
        if (rnd == 0 && cp != 0 && ap_uint<32>(cp - tot) < req)
          req = cp - tot;
        const ap_uint<16> len = e(15, 0);
        if (ap_uint<32>(len) > req) {
          if (!p_skip) {
            ended = true;
            dead[row] = 1;
          }
        } else {
          const bool h3 = req >= 256;
          step[n(5, 0)] = fpp_step_t((1 << 7) | (h3 ? 1 << 6 : 0) | (int(q) << 5) | int(i));
          n++;
          cur += (h3 ? 3 : 2) + len;
          rem[row] = rr - len;
          lcgb[e(22, 20)] -= len;
          mp[q][i] = 1;
          sb += len;
          tot += len;
          if (rnd == 0 && cp != 0 && tot >= cp)
            ended = true;
        }
      }
    }
    if (reload)
      m = act ? ap_uint<32>(fpp_match(win0, win1, q, used[row], lid[row]) & ~(q ? mpb : mpa)) : ap_uint<32>(0);
  }
  // ---- the BSR on what is left (nr_ue_get_sdu_mac_ce_post)
  ap_uint<3> lmax = 0;
  bool found = false;
  for (int k = 0; k < FPP_ROWS; k++) { // the highest-priority LC (policy order) with data
#pragma HLS UNROLL
    const ap_uint<3> rw = ord[k];
    if (!found && used[rw] && rem[rw] != 0) {
      lmax = lg[rw];
      found = true;
    }
  }
  const ap_uint<18> pad = T - cur - phr_len;
  ap_uint<4> n2 = 0;
  for (int g = 0; g < 8; g++) {
#pragma HLS UNROLL
    n2 += lcgb[g] != 0;
  }
  ap_uint<3> bt = 0;
  if (p_nopad && bsr_len == 0)
    bt = 0; // v0.5: no padding BSR
  else if (n2 < 2 && pad >= 2)
    bt = 2;
  else if (pad >= ap_uint<18>(n2 + 3))
    bt = 1;
  else if (pad == 2)
    bt = 4;
  else if (pad >= 3)
    bt = 3;
  bsr_type = bt;
  bsr_lcg = lmax;
  bsr_idx = bsr_index(lcgb[lmax], false)(4, 0);
  ap_uint<64> li = 0;
bidx:
  for (int g = 0; g < 8; g++)
    li(8 * g + 7, 8 * g) = bsr_index(lcgb[g], true);
  lcg_idx = li;
  phr = phr_len != 0;
  n_step = n;
  map0 = mp[0];
  map1 = mp[1];
  cur_o = cur;
  sdu_bytes = sb;
}
#endif
