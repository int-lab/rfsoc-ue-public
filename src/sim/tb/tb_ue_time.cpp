// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// tb_ue_time.cpp: Test of ue_time: the time base against a simple counter model.
// ue_time C simulation: START / STOP, tick from 0, rate latched at START, trx_ctrl frame clock wraps (61440 ticks per
// slot, 20 slots per frame), PPS latch = sample counter at the synchronised edge (2 ticks of synchroniser + 1 of edge
// detection), pps_delta = the sample rate. Prints TIME_CSIM PASS / FAIL.
#include <cstdio>
#include "ue3_common.h"
void ue_time(ap_uint<1> run, ap_uint<1> rate61, ap_uint<1> loop, ap_uint<1> tx_en, ap_uint<1> test_mode, ap_uint<1> pps,
             ap_uint<64> &tick, ap_uint<1> &run_o, ap_uint<1> &rate_o, ap_uint<1> &loop_o, ap_uint<1> &txen_o,
             ap_uint<1> &test_o, ap_uint<32> &now32, ap_uint<16> &pps_ev,
             ap_uint<64> &pps_latch, ap_uint<32> &pps_n, ap_uint<32> &pps_delta, ap_uint<64> &cnt_now, ap_uint<32> &cycles);
static long bad = 0;
static void chk(bool c, const char *what, long t) { if (!c) { if (bad < 10) printf("FAIL %s at %ld\n", what, t); bad++; } }

int main() {
    ap_uint<64> tick, pl, cn; ap_uint<1> ro, rto, lo, te, to; ap_uint<32> n32, pn, pd, cy; ap_uint<16> pe;
    // phase 1: stopped 100 ticks, START at 61.44, run 2.5 s worth? (3 PPS at 1 228 800-tick spacing = 10 ms "seconds")
    const long PPS_T = 1228800;   // shortened "second" for the C-sim (the latch arithmetic does not care)
    long t = 0;
    for (; t < 100; t++) { ue_time(0, 1, 0, 0, 0, 0, tick, ro, rto, lo, te, to, n32, pe, pl, pn, pd, cn, cy); chk(tick == 0 && ro == 0, "stopped", t); }
    long k = 0, npps = 0; unsigned long long exp_latch = 0;
    for (; k < 4 * PPS_T; k++, t++) {
        bool p = (k % PPS_T) >= 1000 && (k % PPS_T) < 2000;    // PPS high 1000 ticks, rising at k = 1000 + m PPS_T
        ue_time(1, k < 5 ? 1 : 0, 0, 1, 0, p, tick, ro, rto, lo, te, to, n32, pe, pl, pn, pd, cn, cy);   // rate changes after START: ignored
        chk(tick == (unsigned long long)k, "tick", t);
        chk(rto == 1, "rate latched", t);
        chk(cn == (unsigned long long)(k >> 1), "cnt", t);
        unsigned idx = k % 61440, slot = (k / 61440) % 20, fr = (k / 1228800) % 1024;
        chk(n32 == ((fr << 21) | (slot << 16) | idx), "now32", t);
        // edge at input tick k0 = 1000 + m PPS_T: seen by the edge detector 2 ticks later -> latch value = cnt at k0 + 2
        if ((k % PPS_T) == 1002) { npps++; exp_latch = (k >> 1); }
        if ((k % PPS_T) == 1003) {
            chk(pn == (unsigned)npps, "pps_n", t);
            chk(pl == exp_latch, "pps_latch", t);
            if (npps > 1) chk(pd == (unsigned)(PPS_T / 2), "pps_delta", t);
        }
    }
    // STOP then START at 122.88
    for (int i = 0; i < 10; i++, t++) { ue_time(0, 0, 0, 0, 0, 0, tick, ro, rto, lo, te, to, n32, pe, pl, pn, pd, cn, cy); chk(tick == 0 && ro == 0, "stop", t); }
    for (k = 0; k < 200000; k++, t++) {
        ue_time(1, 0, 1, 1, 1, 0, tick, ro, rto, lo, te, to, n32, pe, pl, pn, pd, cn, cy);
        chk(tick == (unsigned long long)k && cn == (unsigned long long)k && rto == 0 && lo == 1 && to == 1, "restart 122.88", t);
    }
    printf("TIME_CSIM %s: %ld ticks, %ld PPS edges, %ld failures\n", bad == 0 ? "PASS" : "FAIL", t, npps, bad);
    return bad ? 1 : 0;
}
