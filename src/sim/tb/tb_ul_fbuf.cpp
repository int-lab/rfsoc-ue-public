// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ul_fbuf.cpp: Test of ul_fbuf: late, missing and normal code words.
//  C  SL 0 request with req [47] = 1: miss at tick 0 of the slot before in both (the U-slot rule unchanged).
//  F  fsym_cap = 20 000: SL 10 misses at tick 20 000.
//  G  SL 10 request issued in the target slot itself (d = 0): immediate miss in both.
//  H the codeword that missed in A expires one slot after its slot
#include <cstdio>
#include <cstdint>
#include <deque>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#include <ap_int.h>
typedef ap_axiu<64, 0, 0, 0> b64_t;
typedef ap_uint<64> fw_t;
void ul_fbuf(hls::stream<fw_t> &desc, hls::stream<b64_t> &f, hls::stream<fw_t> &req, hls::stream<fw_t> &resp,
             ap_uint<1> resp_afull, ap_uint<32> now, ap_uint<32> &cws_in, ap_uint<32> &busy, ap_uint<32> &overflow,
             ap_uint<32> &reqs, ap_uint<32> &miss, ap_uint<32> &freed, ap_uint<32> &expired, ap_uint<32> &state
             , ap_uint<16> fsym_cap
             );
static const bool V12 = true;
static hls::stream<fw_t> D("desc"), Q("req"), R("resp"); static hls::stream<b64_t> F("f");
static ap_uint<32> C[8], ST; static uint32_t nowv = 0; static unsigned cap = 65535; static long T = 0;
static std::deque<fw_t> rx;
static uint64_t word(unsigned tag, unsigned i) { return (uint64_t)tag * 0x9E3779B97F4A7C15ull ^ (uint64_t)i * 0xC2B2AE3D27D4EB4Full; }
static void tick(int n = 1) {
    for (int k = 0; k < n; k++) {
        ul_fbuf(D, F, Q, R, 0, nowv, C[0], C[1], C[2], C[3], C[4], C[5], C[6], ST
                , ap_uint<16>(cap)
        );
        T++; while (!R.empty()) rx.push_back(R.read());
    }
}
static void setnow(unsigned slotabs, unsigned tk = 0) { nowv = ((slotabs / 20) << 21) | ((slotabs % 20) << 16) | tk; }
static void cw(unsigned tag, unsigned nw) {
    fw_t d = 0; d(15, 0) = nw; d(46, 32) = tag; d[47] = 1; d[48] = 1; D.write(d); tick(2);
    for (unsigned i = 0; i < nw; i++) { b64_t x; x.data = word(tag, i); x.keep = -1; x.strb = -1; x.last = i == nw - 1; F.write(x); tick(2); }
    tick(4);
}
static void request(unsigned tag, unsigned nw, int sl, bool fld) {
    fw_t q = 0; q(31, 16) = nw; q(46, 32) = tag; q[47] = fld; q(51, 48) = sl; q(63, 52) = 7; Q.write(q); tick(2);
}
static int bad = 0;
static int answer(unsigned tag, unsigned nw, long max) {   // 1 hit (+ words checked), 0 miss, -1 none yet
    long t0 = T;
    while (rx.empty() && T - t0 < max) tick();
    if (rx.empty()) return -1;
    fw_t s = rx.front(); rx.pop_front();
    if (!(s & 1)) return 0;
    while ((long)rx.size() < (long)nw && T - t0 < max + 4 * (long)nw) tick();
    int e = 0;
    for (unsigned i = 0; i < nw; i++) { if (rx.empty()) { e++; break; } if ((uint64_t)rx.front() != word(tag, i)) e++; rx.pop_front(); }
    if (e) { printf("  tag %u: %d words wrong\n", tag, e); bad++; }
    return 1;
}
static void expect(const char *what, bool c) { if (!c) { printf("  FAIL %s\n", what); bad++; } else printf("  ok   %s\n", what); }
static uint32_t c0[8];
static void snap() { for (int i = 0; i < 7; i++) c0[i] = C[i]; }
static uint32_t dc(int i) { return (uint32_t)C[i] - c0[i]; }
// walk the frame clock through the slot before 'tag' in steps; return the tick at which the held request was answered
// (-1 = still held at the end of that slot)
static long walk_until_answer(unsigned tag, unsigned nw, int &res) {
    for (unsigned tk = 0; tk < 61440; tk += 64) {
        setnow(tag - 1, tk); tick(3);
        if (!rx.empty()) { res = answer(tag, nw, 10); return tk; }
    }
    res = -1; return -1;
}
int main() {
    tick(10);
    const unsigned B = 2003;   // tag = frame 100 slot 3 (an S slot)
    // A
    setnow(B - 4); snap(); request(B, 40, 10, true); tick(200); expect("A0 held at d = 4", rx.empty());
    setnow(B - 1, 30000); tick(20);
    int a = answer(B, 40, 50);
    if (V12) expect("A1 (1.2) still held at tick 30 000 of the slot before", a == -1);
    else expect("A1 (1.1 V11) already missed at tick 30 000 (without the symbol rule)", a == 0);
    cw(B, 40);
    if (V12) expect("A2 (1.2) HIT after the late codeword (rescued)", answer(B, 40, 2000) == 1 && dc(4) == 0);
    else expect("A2 (1.1 V11) the late codeword sits unread", answer(B, 40, 200) == -1 && dc(4) == 1);
    // H: expiry one slot after its slot
    setnow(B + 1); tick(20);
    if (V12) expect("H (1.2) freed after read, nothing expired", dc(5) == 1 && dc(6) == 0 && (ST & 0xFF) == 0);
    else expect("H (1.1 V11) expired one slot later (ul_fbuf.expired = ue_ulsrc.refused = gap)", dc(6) == 1 && (ST & 0xFF) == 0);
    // B: never written, SL 10
    { const unsigned t = B + 20; setnow(t - 3); snap(); request(t, 40, 10, true); tick(100); int r; long tk = walk_until_answer(t, 40, r);
      if (V12) expect("B (1.2) miss exactly at tick >= 43 904 of the slot before", r == 0 && tk >= 43904 && tk < 43904 + 64);
      else expect("B (1.1 V11) miss at tick 0 of the slot before", r == 0 && tk == 0); }
    // C: SL 0 with the field valid
    { const unsigned t = B + 41; setnow(t - 3); request(t, 40, 0, true); tick(100); int r; long tk = walk_until_answer(t, 40, r);
      expect("C SL 0: miss at tick 0 of the slot before (U-slot rule unchanged)", r == 0 && tk == 0); }
    // D: SL 10 without the field (old mapper)
    { const unsigned t = B + 60; setnow(t - 3); request(t, 40, 10, false); tick(100); int r; long tk = walk_until_answer(t, 40, r);
      expect("D req[47] = 0: 1.1 rule (miss at tick 0)", r == 0 && tk == 0); }
    // E: cap 0 = off switch
    { cap = 0; const unsigned t = B + 80; setnow(t - 3); request(t, 40, 10, true); tick(100); int r; long tk = walk_until_answer(t, 40, r);
      expect("E fsym_cap 0: 1.1 rule (miss at tick 0)", r == 0 && tk == 0); cap = 65535; }
    // F: cap 20 000
    { cap = 20000; const unsigned t = B + 100; setnow(t - 3); request(t, 40, 10, true); tick(100); int r; long tk = walk_until_answer(t, 40, r);
      if (V12) expect("F fsym_cap 20 000: miss at tick 20 000", r == 0 && tk >= 20000 && tk < 20000 + 64);
      else expect("F (1.1 V11) miss at tick 0", r == 0 && tk == 0);
      cap = 65535; }
    // G: request in the target slot itself
    { const unsigned t = B + 120; setnow(t, 100); request(t, 40, 10, true); expect("G d = 0: immediate miss", answer(t, 40, 200) == 0); }
    printf("counters: in %u reqs %u miss %u freed %u expired %u\n", (unsigned)C[0], (unsigned)C[3], (unsigned)C[4], (unsigned)C[5], (unsigned)C[6]);
    printf("NODATA_FBUF %s (%s): %d failures\n", bad ? "FAIL" : "PASS", V12 ? "1.2" : "1.1", bad);
    return bad ? 1 : 0;
}
