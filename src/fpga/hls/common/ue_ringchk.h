// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ringchk.h: The clock and the deadline rule of the resource-element ring.
// The RE ring's clock and the deadline rule of a ring read job. Shared by ue_rarb and the benches. Header only, no
// state.
//
// In plain words. The RE ring keeps the last three slots. A read job names its slot (frame, slot) and the symbols it
// reads. Whether it may start is decided from the ring itself, never from a wall clock
//   - "now" is the ring writer's position: the slot of the bank it writes (wr_bank's tag) and how many symbols of it
//     are complete. Live, that is the radio's time; in replay mode the replayed RE packets move it, so every verdict
//     is the same whatever the host's timing (the replay clock is the ring, no separate counter).
//   - the job's slot is in a bank, all symbols it needs complete       -> GO (with the bank)
//       ... but the bank is the next one the writer takes (1 slot left) and the writer is already at symbol
//           14 - guard or later: the read would not finish before the bank is overwritten  -> LATE  (reject code 1)
//   - the job's slot is in a bank, the writer has moved on, a needed symbol never completed (a lost half packet)
//                                                                        -> LOST  (reject code 8)
//   - the job's slot is in the bank being written, a needed symbol not yet complete              -> WAIT
//   - the job's slot is in no bank: ahead of the writer (job before its REs, < 10 240 slots)   -> WAIT
//                                    otherwise (overwritten, or never streamed)                 -> LATE  (code 1)
// guard = the symbol times (35.7 us each) the job's read needs, rounded up, + margin; a register per client.
// Slot numbering: linear index frame * 20 + slot (mu = 1: 20 slots per frame at 40 and 100 MHz), modulo 20 480.
//
// a LIVE rule next to the replay rule. In plain words: live, a WAIT is only right for a job whose REs are really
// coming, i.e. a job a little ahead of the writer of THIS session's grid.
//   - no grid (grid_v 0)                                  -> LATE at once
//   a job of this grid is posted after its slot's REs, so it cannot be "before" them
//   - in no bank and ahead of the writer: WAIT only if at most RB_AMAX slots ahead, else LATE (a job far ahead of the
//     writer belongs to another timeline: a stale grid after an OAI resync, before the re-ALIGN)
//   the 7-argument rb_check below is that.
#ifndef UE_RINGCHK_H
#define UE_RINGCHK_H
#include <ap_int.h>

#define RB_NBANK 3                 // banks of the ring
#define RB_BANKW 45864             // words per bank (14 x 3276)
#define RB_NLIN 20480              // 1024 frames x 20 slots
#define RB_HALF 10240
#define RB_AMAX 8
enum { RV_WAIT = 0, RV_GO = 1, RV_LATE = 2, RV_LOST = 3 };

// linear slot index of {frame [14:5], slot [4:0]} (the tag's and the job's layout)
static inline ap_uint<15> rb_lin(ap_uint<15> fs) {
#pragma HLS INLINE
    return ap_uint<15>(fs(14, 5)) * 20 + fs(4, 0);
}
// highest complete symbol + 1 (0 if none): the writer's position inside its slot
static inline ap_uint<4> rb_pos(ap_uint<14> m) {
#pragma HLS INLINE
    ap_uint<4> p = 0;
    for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
        if (m[l]) p = l + 1;
    }
    return p;
}

// The rule in two steps, so that a pipelined arbiter can register between them (timing: the whole rule in one 4.07 ns
// clock was estimated at 14.9 ns). rb_check = rb_b then rb_c, the same code in both. Step B (per job): bit i of hit =
// bank i holds the job's slot; bit i of allc = every needed symbol of bank i is complete; ahead = the job's slot is
// after the writer's (< 10 240 slots); gl = the writer is already at symbol 14 - guard or later. curc = the complete
// bits of the bank being written, lc = rb_lin of its slot.
static inline void rb_b(const ap_uint<32> tg[RB_NBANK], ap_uint<14> curc, ap_uint<15> lc, ap_uint<15> fs,
                        ap_uint<14> need, ap_uint<15> lj, ap_uint<4> guard, ap_uint<3> &hit, ap_uint<3> &allc,
                        bool &ahead, bool &gl, bool &near) {
#pragma HLS INLINE
    for (int i = 0; i < RB_NBANK; i++) {
#pragma HLS UNROLL
        hit[i] = tg[i][31] & (tg[i](14, 0) == fs);
        allc[i] = (tg[i](29, 16) & need) == need;
    }
    // d = (lj - lc) mod 20 480; ahead = d != 0 && d < 10 240, written as four compares of lj against lc + constants (no
    // subtract before the compare)
    const ap_int<17> j = lj, c = lc;
    ahead = lj >= lc ? ((j > c) & (j < c + RB_HALF)) : ((j > c - RB_NLIN) & (j < c - RB_HALF));
    near = ((j > c) & (j <= c + RB_AMAX)) | ((j < c) & (j <= c + RB_AMAX - RB_NLIN));
    // pos + guard > 14 (pos = highest complete symbol + 1), without the priority chain: guard > 14, or a complete symbol
    // l with l + 1 + guard > 14
    ap_uint<14> hi = 0;
    for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
        hi[l] = curc[l] & (ap_uint<5>(guard) + l + 1 > 14);
    }
    gl = (guard > 14) | (hi != 0);
}
// Step C: the verdict from step B. curv = the bank being written has a valid tag, wb = that bank. Ignored in replay,
// near from rb_b.
static inline void rb_c(ap_uint<3> hit, ap_uint<3> allc, bool ahead, bool gl, bool curv, ap_uint<2> wb, bool live,
                        bool gv, bool near, ap_uint<2> &verd, ap_uint<2> &bank) {
#pragma HLS INLINE
    ap_uint<2> b = 0;
    for (int i = 0; i < RB_NBANK; i++) {
#pragma HLS UNROLL
        if (hit[i]) b = i;
    }
    bank = b;
    // slots until the writer takes bank b: banks are taken in the order wb + 1, wb + 2, ... (1: the next one)
    const ap_uint<2> nxt = wb == RB_NBANK - 1 ? ap_uint<2>(0) : ap_uint<2>(wb + 1);
    const bool a = allc[b];
    if (live & !gv) verd = RV_LATE;
    else if (!curv) verd = live ? RV_LATE : RV_WAIT;      // nothing written yet
    else if (hit != 0) {
        if (b == wb) verd = a ? RV_GO : RV_WAIT;          // the bank being written
        else if (!a) verd = RV_LOST;                      // the writer moved on, a needed symbol never complete
        else verd = ((b == nxt) & gl) ? RV_LATE : RV_GO;   // the guard: the next bank to be taken, too little time
    } else verd = (ahead & (!live | near)) ? RV_WAIT : RV_LATE;   // not in the ring: ahead (wait; live: <= RB_AMAX slots) or behind (gone)
}

// the verdict. tg = the three tags {valid [31], complete [29:16], frame [14:5], slot [4:0]}, wb = wr_bank,
// fs = the job's {frame, slot}, need = symbols the job reads (bit l = symbol l), guard = symbols (0..15).
// Outputs: verdict (RV_*), bank (valid for GO / LOST; the highest bank holding the slot, 0 if none).
static inline void rb_check(const ap_uint<32> tg[RB_NBANK], ap_uint<2> wb, ap_uint<15> fs, ap_uint<14> need,
                            ap_uint<4> guard, bool live, bool gv, ap_uint<2> &verd, ap_uint<2> &bank) {
#pragma HLS INLINE
    const ap_uint<32> cur = tg[wb];
    ap_uint<3> hit, allc;
    bool ahead, gl, near;
    rb_b(tg, cur(29, 16), rb_lin(cur(14, 0)), fs, need, rb_lin(fs), guard, hit, allc, ahead, gl, near);
    rb_c(hit, allc, ahead, gl, cur[31], wb, live, gv, near, verd, bank);
}
static inline void rb_check(const ap_uint<32> tg[RB_NBANK], ap_uint<2> wb, ap_uint<15> fs, ap_uint<14> need,
                            ap_uint<4> guard, ap_uint<2> &verd, ap_uint<2> &bank) {
#pragma HLS INLINE
    rb_check(tg, wb, fs, need, guard, false, false, verd, bank);
}
#endif
