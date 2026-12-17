// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_ulgrant_plan.cpp: Test of the packing plan of ue_ulgrant against the reference model, random cases.
// F-PUSCH: C bench of ue_ulgrant's packing-plan kernel against the C model's fp_pack. Random scenarios: LC tables of
// 1-8 rows (gaps, distinct LCIDs, random LCGs), windows of 0-40 entries per queue with holes (entries already packed
// by an earlier out-of-order plan), entries of LCIDs outside the table, LCG bases, TBS 3..27 141 (header-width edges
// 255 / 256 / 257 included), BSR periodic / PHR triggers. Per scenario: the map per queue, SDU count and bytes, BSR
// type / LCG / short index / long indices, PHR, and the TB rebuilt by fpp_emit (the emit stage's reference) from the
// plan = the model's TB byte for byte.
// Usage: tb_plan [n]. Prints TB_PLAN PASS / FAIL.
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "ue_ulgrant_plan.h"
#include "ue_ulgrant.h"

static int fails = 0;
static long checks = 0;
#define CK(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 30) { printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)
static uint64_t xr = 0xABCDEF987654321ull;
static uint32_t rnd(uint32_t n) { xr ^= xr << 13; xr ^= xr >> 7; xr ^= xr << 17; return n ? (uint32_t)(xr % n) : 0; }

static uint8_t ring0[1 << 19], ring1[1 << 19], store[16]; // big enough that no window wraps the ring
static fp_mem_t MEM = {{ring0, ring1}, store};
static fp_state_t S;
static fp_cfg_t CFG;

int main(int argc, char **argv)
{
  const int N = argc > 1 ? atoi(argv[1]) : 200000;
  long n_pol = 0;
  long n_sdu = 0, n_h3 = 0, n_bsr[5] = {0}, n_phr = 0, n_full = 0, n_holes = 0, n_foreign = 0, max_steps = 0;
  static uint8_t tbm[32768], tbk[32768];
  for (int s = 0; s < N; s++) {
    memset(&CFG, 0, sizeof CFG);
    memset(&S, 0, sizeof S);
    fp_reset(&S);
    S.q[0].size = sizeof ring0, S.q[1].size = sizeof ring1;
    ap_uint<16> lct[8];
    ap_int<33> lcb[8];
    uint8_t lids[8];
    int nrows = 1 + rnd(8), nl = 0;
    for (int r = 0; r < 8; r++) {
      lct[r] = 0, lcb[r] = 0;
      if (r >= nrows || rnd(8) == 0) continue;
      uint8_t id;
      bool dup;
      do { id = 1 + rnd(32); dup = false; for (int k = 0; k < nl; k++) dup |= lids[k] == id; } while (dup);
      lids[nl++] = id;
      const uint8_t g = rnd(8);
      CFG.lc[r] = fp_lc_t{1, id, g};
      lct[r] = (1u << 15) | (id << 8) | g;
      const int32_t b = rnd(3) ? 0 : rnd(10) ? (int32_t)rnd(200000) : -(int32_t)rnd(1000);
      S.lc_base[r] = b, lcb[r] = b;
    }
    // v0.5: a random packing policy in 2 of 3 scenarios (prio with ties, round-0 caps, exclusions, switches, pad byte);
    // the plan must equal fp_pack under every policy
    fp_pcfg_t pc;
    memset(&pc, 0, sizeof pc);
    ap_uint<32> lpol[8];
    if (rnd(3)) {
      for (int r = 0; r < 8; r++) {
        pc.prio[r] = rnd(3) ? rnd(16) : rnd(2);
        pc.r0[r] = rnd(3) == 0 ? 1 + rnd(rnd(2) ? 3000 : 20000) : 0;
        if (rnd(10) == 0) pc.excl |= 1u << r;
      }
      pc.pol = rnd(3) == 0 ? rnd(32) : 0;
      pc.pad_byte = rnd(4) == 0 ? rnd(256) : 0;
      n_pol++;
    }
    S.pc = pc;
    for (int r = 0; r < 8; r++) lpol[r] = (pc.prio[r] & 15u) | ((pc.excl >> r) & 1u) << 4 | (pc.r0[r] & 0xFFFFFFu) << 8;
    CFG.phr_cfg = 1;
    S.phr_pend = rnd(3) == 0;
    S.bsr_per = rnd(8) == 0;
    fpp_went_t w0[FPP_WIN], w1[FPP_WIN];
    uint32_t len[2][FPP_WIN];
    uint8_t lcid[2][FPP_WIN];
    const uint8_t *bytes[2][FPP_WIN];
    for (int q = 0; q < 2; q++) {
      fp_queue_t *Q = &S.q[q];
      Q->base = (uint16_t)rnd(65536);
      const int nw = nl ? rnd(41) : 0;
      Q->next = (uint16_t)(Q->base + nw);
      uint32_t off = rnd(1000) * 8;
      for (int i = 0; i < FPP_WIN; i++) { (q ? w1 : w0)[i] = 0; len[q][i] = 0; lcid[q][i] = 0; bytes[q][i] = nullptr; }
      for (int i = 0; i < nw; i++) {
        fp_dent_t *d = &Q->d[(uint16_t)(Q->base + i) & (FP_DIR - 1)];
        const bool foreign = rnd(25) == 0;
        d->seq = (uint16_t)(Q->base + i);
        d->lcid = foreign ? 33 + rnd(20) : lids[rnd(nl)];
        int row = -1;
        for (int r = 0; r < 8; r++) if (CFG.lc[r].used && CFG.lc[r].lcid == d->lcid) row = r;
        d->lcg = row >= 0 ? CFG.lc[row].lcg : rnd(8);
        const uint32_t c = rnd(100);
        d->len = c < 40 ? 1 + rnd(40) : c < 60 ? 230 + rnd(40) : c < 90 ? 41 + rnd(1500) : 1 + rnd(7936);
        d->used = 1;
        d->sent = rnd(8) == 0;
        d->off = off;
        uint8_t *rg = q ? ring1 : ring0;
        for (uint32_t k = 0; k < d->len; k++) rg[(off + k) % Q->size] = (uint8_t)rnd(256);
        off = (off + ((d->len + 7) & ~7u)) % Q->size;
        n_holes += d->sent, n_foreign += foreign;
        if (i < FPP_WIN) {
          const bool live = !d->sent;
          (q ? w1 : w0)[i] = (fpp_went_t(live) << 31) | (fpp_went_t(d->lcid & 63) << 24) | (fpp_went_t(d->lcg) << 20) | d->len;
          len[q][i] = d->len, lcid[q][i] = d->lcid, bytes[q][i] = rg + d->off; // (<= 40 x 7 936 B from offset <= 8 000: no wrap)
        }
      }
    }
    const uint32_t c = rnd(100);
    const uint32_t T = c < 10 ? 3 + rnd(10) : c < 20 ? 250 + rnd(14) : c < 70 ? 3 + rnd(3000) : 3 + rnd(27139);
    fp_dec_t d;
    memset(&d, 0, sizeof d);
    d.tbs = T, d.ph = rnd(64), d.pcmax_b = rnd(64);
    fp_pack_t p;
    fp_pack(&CFG, &S, &MEM, &d, tbm, &p);
    // the kernel
    fpp_step_t st[FPP_STEPS];
    ap_uint<7> ns;
    ap_uint<32> m0, m1;
    ap_uint<18> cur, sb;
    ap_uint<3> bt, bl;
    ap_uint<5> bi;
    ap_uint<64> li;
    ap_uint<1> phr, nr;
    ue_ulgrant_plan(w0, w1, lct, lcb, lpol, ap_uint<8>(pc.pol), T, S.bsr_per, CFG.phr_cfg && S.phr_pend, st, ns, m0, m1, cur, sb, bt, bl, bi, li, phr, nr);
    CK(m0 == p.map[0] && m1 == p.map[1], "scen %d: maps %08x/%08x vs %08x/%08x", s, (unsigned)m0, (unsigned)m1, p.map[0], p.map[1]);
    CK(ns == p.n_sdu && sb == p.sdu_bytes, "scen %d: SDUs %u / %u B vs %u / %u", s, (unsigned)ns, (unsigned)sb, p.n_sdu, p.sdu_bytes);
    CK(bt == p.bsr_type && bl == p.bsr_lcg && bi == p.bsr_idx && phr == p.phr, "scen %d: BSR %u/%u/%u PHR %u vs %u/%u/%u/%u", s,
       (unsigned)bt, (unsigned)bl, (unsigned)bi, (unsigned)phr, p.bsr_type, p.bsr_lcg, p.bsr_idx, p.phr);
    bool lok = true;
    for (int g = 0; g < 8; g++) lok &= (uint8_t)li(8 * g + 7, 8 * g) == p.lcg_idx[g];
    CK(lok, "scen %d: long BSR indices", s);
    fpp_plan_t pl;
    memset(&pl, 0, sizeof pl);
    pl.pad_byte = pc.pad_byte;
    pl.T = T, pl.n_step = ns, pl.cur = cur, pl.bsr_type = bt, pl.bsr_lcg = bl, pl.bsr_idx = bi, pl.phr = phr, pl.ph = d.ph, pl.pcmax_b = d.pcmax_b;
    for (int k = 0; k < (int)ns; k++) pl.step[k] = (uint8_t)st[k];
    for (int g = 0; g < 8; g++) pl.lcg_idx[g] = (uint8_t)li(8 * g + 7, 8 * g);
    const uint32_t pad = fpp_emit(&pl, len, lcid, bytes, tbk);
    int at = -1;
    for (uint32_t k = 0; k < T && at < 0; k++) if (tbk[k] != tbm[k]) at = k;
    CK(at < 0 && pad == p.pad, "scen %d: TB from the plan != fp_pack's TB (first diff at %d of %u, pad %u vs %u)", s, at, T, pad, p.pad);
    n_sdu += ns, n_bsr[bt % 5]++, n_phr += phr, n_full += T - cur - (phr ? 3 : 0) < 3;
    for (int k = 0; k < (int)ns; k++) n_h3 += (st[k] >> 6) & 1;
    if ((long)ns > max_steps) max_steps = ns;
  }
  const char *v = "match masks + find-first";
  printf("TB_PLAN %ld of %d scenarios with a random packing policy (v0.5)\n", n_pol, N);
  printf("TB_PLAN %s: %d scenarios, %ld SDUs (%ld with 3-byte subheaders), max %ld per TB; windows with %ld holes, %ld foreign-LCID entries\n",
         v, N, n_sdu, n_h3, max_steps, n_holes, n_foreign);
  printf("TB_PLAN BSR none/long/short/long-trunc/short-trunc %ld/%ld/%ld/%ld/%ld, PHR %ld, TBs ending < 3 B free %ld\n", n_bsr[0], n_bsr[1],
         n_bsr[2], n_bsr[3], n_bsr[4], n_phr, n_full);
  printf("TB_PLAN %s: %ld checks, %d failed\n", fails ? "FAIL" : "PASS", checks, fails);
  return fails ? 1 : 0;
}
