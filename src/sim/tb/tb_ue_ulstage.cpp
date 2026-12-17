// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_ulstage.cpp: Test of ue_ulstage against the reference model.
// The bench plays ue_ulgrant (releases the oldest entries of a queue now and then, acknowledges FLUSH) and the host
// (fph_stage messages, then the faults below). Per message
//   rc       the HLS core's verdict (state [3:0]) = fp_stage_rx's return; every counter = the model's
//   dir      the commit words = the model's state change: BASE per present row (value = s->lc_base), CTL per present
//            control word (the raw word), ENT per entry (queue, seq, length, LCID, LCG, ring word offset = d->off / 8)
//   ddr      every committed entry's bytes in the HLS core's DDR = the model's ring bytes
//   nothing  a refused message writes no dir word and moves no pointer
// Faults: magic, n_ent > 64, wrong epoch, truncated / one word too long, LCID not configured, LCG mismatch, length 0 /
// > 7 936, reserved bits, payload words != header, arm slot too early / slot >= 20, seq gap, ring full (no releases for a
// while), directory full (64 one-byte entries at a time), epoch change (FLUSH, both queues restart at 0).
// Writes the stimulus + expected words for the RTL bench (rtl/tb_ulstage_rtl.sv) with US_STIM=<file> (first 3 000 msgs).
// Usage: tb_ulstage [n_msgs]. Prints TB_ULSTAGE PASS / FAIL.
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <vector>
#include "ue_ulstage.h"
#include "ue_ulgrant.h"
#include "fp_host.h"

static int fails = 0;
static long checks = 0;
#define CK(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 40) { printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)
static uint64_t xr = 0xC0FFEE1234567ull;
static uint32_t rnd(uint32_t n) { xr ^= xr << 13; xr ^= xr >> 7; xr ^= xr << 17; return n ? (uint32_t)(xr % n) : 0; }

static const uint32_t SZW[2] = {1u << 13, 1u << 15};   // ring words: Q_hi 64 kB, Q_lo 256 kB
static const uint32_t BASEW[2] = {0x1000, 0x40000};
static ap_uint<64> DDR[0x40000 + (1u << 15) + 64];
static uint8_t r0[1 << 16], r1[1 << 18], st[16];
static fp_mem_t MEM = {{r0, r1}, st};
static fp_state_t S;
static fp_cfg_t CFG;
// ue_ulgrant's wires
static ap_uint<32> NOW = 0;
static ap_uint<16> GB0 = 0, GB1 = 0;
static ap_uint<18> GR0 = 0, GR1 = 0;
static ap_uint<9> ACK = 0;

static void model_reset_queues(void)
{
  for (int q = 0; q < 2; q++) {
    memset(&S.q[q], 0, sizeof S.q[q]);
    S.q[q].size = SZW[q] * 8;
  }
  GB0 = GB1 = 0, GR0 = GR1 = 0;
}
// the bench as ue_ulgrant: release the oldest k entries of queue q (model + wires)
static long n_rel;
static void release(int q, int k)
{
  fp_queue_t *Q = &S.q[q];
  for (int i = 0; i < k && Q->base != Q->next; i++) {
    fp_dent_t *e = &Q->d[Q->base & (FP_DIR - 1)];
    Q->rd = (Q->rd + ((e->len + 7) & ~7u)) % Q->size;
    Q->used_bytes -= (e->len + 7) & ~7u;
    e->used = 0;
    Q->base++;
    n_rel++;
  }
  if (q == 0) GB0 = Q->base, GR0 = Q->rd / 8;
  else GB1 = Q->base, GR1 = Q->rd / 8;
}

int main(int argc, char **argv)
{
  const int NMSG = argc > 1 ? atoi(argv[1]) : 20000;
  FILE *stim = getenv("US_STIM") ? fopen(getenv("US_STIM"), "w") : nullptr;
  memset(&CFG, 0, sizeof CFG);
  const uint8_t lcids[5] = {1, 2, 4, 5, 10}, lcgs[5] = {0, 0, 1, 2, 5};
  ap_uint<64> lc_lo = 0, lc_hi = 0;
  for (int r = 0; r < 5; r++) {
    CFG.lc[r] = fp_lc_t{1, lcids[r], lcgs[r]};
    const ap_uint<64> row = (ap_uint<64>(1) << 15) | (ap_uint<64>(lcids[r]) << 8) | lcgs[r];
    if (r < 4) lc_lo |= row << (16 * r); else lc_hi |= row << (16 * (r - 4));
  }
  memset(&S, 0, sizeof S);
  fp_reset(&S);
  uint8_t epoch = 7;
  S.epoch = epoch;
  model_reset_queues();
  hls::stream<stg_t> sin("stg");
  hls::stream<dirw_t> dout("dir");
  ap_uint<32> c[10];
  long cnt_rc[6] = {0}, cnt_kind[16] = {0}, n_ent = 0, n_bytes = 0, n_flush = 0, dir_words = 0;
  for (int m = 0; m < NMSG; m++) {
    // ---- the bench's ue_ulgrant: releases, now; sometimes an epoch change
    if (rnd(3) == 0) release(rnd(2), 1 + rnd(12));
    if (m > 0 && rnd(2500) == 0) {
      epoch = (uint8_t)(epoch + 1 + rnd(3));
      fp_flush(&S, epoch);
      GB0 = GB1 = 0, GR0 = GR1 = 0;
      n_flush++;
    }
    ACK = ap_uint<9>(256 | epoch); // C simulation: acknowledged in advance (the RTL bench answers after the FLUSH)
    const uint16_t now_abs = (uint16_t)(rnd(20480));
    NOW = (ap_uint<32>(now_abs / 20) << 21) | (ap_uint<32>(now_abs % 20) << 16);
    // ---- the host's message
    const int kind = rnd(100) < 62 ? 0 : rnd(100) < 40 ? 1 : 2 + rnd(13);
    const int q = rnd(2);
    static uint64_t w[16384];
    static uint8_t bytes[64][8000];
    fph_ent_t e[64];
    int ne = 0, nw = 0;
    if (kind != 1) { // entries (some faults below edit them)
      const bool tiny = rnd(15) == 0;
      ne = tiny ? 64 : 1 + rnd(8);
      int tot = 0;
      for (int k = 0; k < ne; k++) {
        const int r = rnd(5);
        uint16_t len = tiny ? 1 : (rnd(4) ? 1 + rnd(300) : 1 + rnd(7936));
        if (tot + len > 8000 && !tiny) len = 1 + rnd(64);
        tot += len;
        for (int i = 0; i < len; i++) bytes[k][i] = (uint8_t)rnd(256);
        e[k] = fph_ent_t{len, lcids[r], lcgs[r], bytes[k]};
      }
    }
    fph_ctl_t ctl;
    memset(&ctl, 0, sizeof ctl);
    uint8_t rows = 0;
    int32_t base[8] = {0};
    if (kind == 1 || rnd(10) == 0) {
      rows = (uint8_t)rnd(32);
      for (int r = 0; r < 8; r++) base[r] = (int32_t)rnd(1u << 31);
      ctl.ctl = rnd(16);
      if (ctl.ctl & 1) {
        const int ahead = rnd(10) == 0 ? rnd(20) : 20 + rnd(200);
        const uint16_t sa = (uint16_t)((now_abs + ahead) % 20480);
        ctl.arm = rnd(2), ctl.frame = sa / 20, ctl.slot = sa % 20, ctl.crnti = (uint16_t)rnd(65536);
      }
      if (ctl.ctl & 2) ctl.bsr_per = rnd(2), ctl.phr_pend = rnd(2), ctl.ta_cur = (int16_t)rnd(65536), ctl.ta_slot = rnd(1024), ctl.tat_valid = rnd(2);
      if (ctl.ctl & 4) ctl.p_o_pusch = (int8_t)rnd(256), ctl.a_pl = (int16_t)rnd(65536), ctl.f_pc = (int8_t)rnd(256);
      if (ctl.ctl & 8) ctl.tat_end = rnd(20480), ctl.tat_inf = rnd(4) == 0;
    }
    const uint16_t seq = S.q[q].next;
    nw = fph_stage(w, 16384, q, epoch, seq, ne ? e : NULL, ne, rows, base, ctl.ctl ? &ctl : NULL);
    if (nw < 0) { CK(0, "host packer refused msg %d", m); continue; }
    // ---- faults
    const int ent0 = 2 + (__builtin_popcount(rows) + 1) / 2 + __builtin_popcount(ctl.ctl);
    switch (kind) {
    case 2: w[0] ^= 0x01; break;                                   // magic
    case 3: w[0] = (w[0] & ~(0x7Full << 9)) | (70ull << 9); break; // n_ent > 64
    case 4: w[0] ^= 1ull << 16; break;                             // epoch
    case 5: if (nw > 2) nw--; break;                               // truncated
    case 6: w[nw++] = 0x1234; break;                               // one word too long
    case 7: if (ne) w[ent0] = (w[ent0] & ~(0x3Full << 16)) | (3ull << 16); break; // LCID 3 not configured
    case 8: if (ne) w[ent0] ^= 1ull << 22; break;                  // LCG mismatch
    case 9: if (ne) w[ent0] |= 1ull << 40; break;                  // reserved bits
    case 10: if (ne) { w[0] += 1ull << 40; w[nw++] = 0; } break;   // payload words != entries
    case 11: if (ne) w[0] += 1ull << 24; break;                    // seq gap
    case 12: if (ne) w[ent0] &= ~0xFFFFull; break;                 // length 0
    case 13: if (ne) w[ent0] = (w[ent0] & ~0xFFFFull) | 7937; break; // length > 7 936
    default: break;
    }
    // ---- the model
    const fp_queue_t Q0 = S.q[q];
    const int rc_m = fp_stage_rx(&CFG, &S, &MEM, w, nw, now_abs);
    // ---- the HLS core
    for (int i = 0; i < nw; i++) { stg_t x; x.data = w[i]; x.keep = -1; x.strb = -1; x.last = i == nw - 1; sin.write(x); }
    if (nw == 0) { stg_t x; x.data = 0; x.last = 1; sin.write(x); }
    ue_ulstage(sin, dout, DDR, &NOW, ap_uint<8>(epoch), BASEW[0], BASEW[1], SZW[0], SZW[1], lc_lo, lc_hi, &GB0, &GB1, &GR0, &GR1,
               &ACK, c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9]);
    CK(sin.empty(), "msg %d: the core left words of the message in the stream", m);
    while (!sin.empty()) sin.read();
    const int rc_h = (int)(c[9] & 15);
    CK(rc_h == rc_m, "msg %d kind %d: rc HLS %d model %d", m, kind, rc_h, rc_m);
    cnt_rc[rc_m % 6]++;
    cnt_kind[kind]++;
    CK(c[0] == S.c.stg_msgs && c[1] == S.c.stg_gap && c[2] == S.c.stg_full && c[3] == S.c.stg_epoch && c[4] == S.c.stg_fmt &&
           c[5] == S.c.stg_dfull, "msg %d: counters", m);
    CK((uint16_t)c[8] == S.q[0].next && (uint16_t)(c[8] >> 16) == S.q[1].next, "msg %d: next seq", m);
    // ---- dir words: expected from the model's change
    std::vector<dirw_t> exp, got;
    while (!dout.empty()) {
      const dirw_t d = dout.read();
      if ((unsigned)d(71, 68) == DK_FLUSH) { CK((unsigned)d(7, 0) == epoch, "flush epoch"); continue; }
      got.push_back(d);
    }
    if (rc_m == 0) {
      unsigned k = 0;
      for (int r = 0; r < 8; r++)
        if (rows >> r & 1) { exp.push_back((dirw_t(DK_BASE) << 68) | (dirw_t(r) << 32) | dirw_t((uint32_t)S.lc_base[r])); k++; }
      int ci = 2 + (__builtin_popcount(rows) + 1) / 2;
      for (int b = 0; b < 4; b++)
        if (ctl.ctl >> b & 1) exp.push_back((dirw_t(DK_CTL) << 68) | (dirw_t(b) << 64) | dirw_t(w[ci++]));
      for (uint16_t sq = Q0.next; sq != S.q[q].next; sq++) {
        const fp_dent_t *d = &S.q[q].d[sq & (FP_DIR - 1)];
        dirw_t x = dirw_t(DK_ENT) << 68;
        x[59] = q; x(58, 43) = d->seq; x(42, 27) = d->len; x(26, 21) = d->lcid; x(20, 18) = d->lcg; x(17, 0) = d->off / 8;
        exp.push_back(x);
        // ddr bytes = the model's ring bytes
        bool same = true;
        for (uint32_t i = 0; i < d->len; i++) {
          const uint32_t wo = (d->off / 8 + i / 8) % SZW[q];
          const uint8_t hb = (uint8_t)(DDR[BASEW[q] + wo] >> (8 * (i % 8)));
          if (hb != MEM.ring[q][(d->off + i) % S.q[q].size]) same = false;
        }
        CK(same, "msg %d: DDR bytes of seq %u != the model's ring", m, sq);
        n_ent++, n_bytes += d->len;
      }
    }
    CK(exp.size() == got.size(), "msg %d kind %d rc %d: %zu dir words, expected %zu", m, kind, rc_m, got.size(), exp.size());
    for (size_t i = 0; i < exp.size() && i < got.size(); i++) CK(exp[i] == got[i], "msg %d: dir word %zu differs", m, i);
    dir_words += got.size();
    // ---- the RTL stimulus (first 3 000 messages): wires before, words, verdict, expected dir words
    if (stim && m < 3000) {
      fprintf(stim, "M %d %u %u %u %u %u %u %d %zu\n", nw ? nw : 1, epoch, (unsigned)NOW, (unsigned)GB0, (unsigned)GB1,
              (unsigned)GR0, (unsigned)GR1, rc_m, got.size());
      for (int i = 0; i < (nw ? nw : 1); i++) fprintf(stim, "W %d %016llx\n", i == (nw ? nw : 1) - 1, nw ? (unsigned long long)w[i] : 0ull);
      for (auto &d : got) fprintf(stim, "D %02x%016llx\n", (unsigned)d(71, 64), (unsigned long long)d(63, 0));
    }
  }
  if (stim) { fprintf(stim, "E\n"); fclose(stim); }
  printf("TB_ULSTAGE messages %d: taken %ld, gap %ld, epoch %ld, fmt %ld, full %ld, dfull %ld; epoch changes %ld (FLUSH %u)\n", NMSG,
         cnt_rc[0], cnt_rc[1], cnt_rc[2], cnt_rc[3], cnt_rc[4], cnt_rc[5], n_flush, (unsigned)c[6]);
  printf("TB_ULSTAGE kinds:");
  for (int k = 0; k < 14; k++) printf(" %d:%ld", k, cnt_kind[k]);
  printf("; entries committed %ld (%ld B), dir words %ld, releases %ld\n", n_ent, n_bytes, dir_words, n_rel);
  printf("TB_ULSTAGE %s: %ld checks, %d failed\n", fails ? "FAIL" : "PASS", checks, fails);
  return fails ? 1 : 0;
}
