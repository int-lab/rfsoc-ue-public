// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_txs.cpp: Plays transmit bursts of time samples at their time stamps.
// W = early_win, or 131 072 when early_win is 0. The buffer-depth check (tx_overflow) is unchanged and separate, so a
// window larger than the buffer only admits packets while they fit. W is taken through a register (one tick late
// after a write). ue_txs: TX timestamp scheduler. One call = one rf_clk tick (122.88 MHz). Time: tick tn from
// ue_time; sample counter cnow / strobe ce from tick and rate (ue3_common.h). Sample s plays at tick s << sh (sh = 1
// at 61.44 MS/s, 0 at 122.88 MS/s).
//
// Write side (from ue_rxp, one beat per tick, never back-pressured): BEGIN (ts, n, flags): checked in the emulator's
//   order: TX disabled (run = 0 or tx_en = 0)          -> tx_disabled_drops ts < end of the previously queued packet
//   -> tx_order_err ts + n - cnow > 131072 samples              -> tx_too_early buffer words + words(n) > 32768, or
//   256 descriptors queued -> tx_overflow else the DATA beats (4 samples per 128-bit word) go into the 16-URAM ring
//   at the write pointer, and END(good) commits a descriptor (ts, n, flags, address); END(bad) rolls the write
//   pointer back (the parser counts rx_bad_len).
//   Buffer: 32768 x 128 bit = 131072 samples (16 URAM288). A packet starts on a word boundary (n not a multiple of 4
//   wastes < 4 samples; 1920-sample packets waste nothing). Play side
//   late           dt < 0                                    -> drop whole, tx_late_pkts, tx_late_samples
//   late for gate  gate closed (OFF) and dt < lead (and not NO_GATE in test mode) -> drop whole, + tx_late_gate
//   gate rise      gate closed and dt == lead (NO_GATE: as soon as the packet is at the head) -> WAIT
//   play           dt == 0 (a sample tick): its samples play, one per sample tick
//   merge          gate in its tail and dt - lead <= ticks left in the tail -> the gate stays on (WAIT) Gate: follows
// played samples. A run = contiguous played samples (next ts = end of the last packet, and that packet already at the
// head when the last sample plays). On from `lead` ticks before the run's first sample to `lag` ticks after its last
// sample ends. Run end without BURST_END: tx_underflow_events +1 and gate_closed_no_end +1; tx_underflow_samples
// counts the sample ticks of that tail. Long burst: from played sample number long_burst of a run (0 = default 2
// slots), the gate is off for the rest of the run, samples still play, tx_long_burst +1 per run. lead / lag are in
// rf_clk ticks and already contain the converter / pin difference (daemon: lead - (L - P), lag + (L - P)); ue_hb
// delays the gate with the samples, so no other offset applies. Gate forced 0: TX disabled or stopped (queue flushed,
// counted tx_disabled_drops). Test mode only
//   NO_GATE = play without gate and without the lead test; FORCE_GATE = gate on while the packet plays. Evidence:
// tick of the last 16 gate rises, falls and run first samples (s_axilite arrays) + counts. Margins: a committed
// descriptor becomes visible to the play side 4 ticks after its commit, and freed buffer space becomes visible to the
// write side 4 ticks after its release (read / write ordering of the URAM).
#include "../common/ue3_common.h"   // u9fbuild: common (the staged link pointed at an identical copy)

#define BUFW 32768
#define BUFS 131072
#define DQN 256
#define VIS 4
#define F_START 0
#define F_END 1
#define F_NOGATE 2
#define F_FORCE 3
#define GS_OFF 0
#define GS_WAIT 1
#define GS_PLAY 2
#define GS_TAIL 3

// descriptor: ts [63:0], n [74:64], flags [78:75], start pointer [94:79] (16 bit, wraps at 65536)
typedef ap_uint<96> desc_t;

void ue_txs(ap_uint<130> pw, ap_uint<64> tick, ap_uint<1> run, ap_uint<1> rate61, ap_uint<1> tx_en, ap_uint<1> test_mode,
            ap_uint<16> lead, ap_uint<16> lag, ap_uint<32> long_burst,
            ap_uint<34> &txo, ap_uint<96> &st,
            ap_uint<32> &tx_pkts, ap_uint<32> &tx_samples, ap_uint<32> &tx_late_pkts, ap_uint<32> &tx_late_samples,
            ap_uint<32> &tx_late_gate, ap_uint<32> &tx_underflow_events, ap_uint<32> &tx_underflow_samples,
            ap_uint<32> &tx_order_err, ap_uint<32> &tx_overflow, ap_uint<32> &tx_too_early, ap_uint<32> &tx_disabled_drops,
            ap_uint<32> &tx_long_burst, ap_uint<32> &gate_closed_no_end, ap_uint<32> &gate_rises, ap_uint<32> &fill,
            ap_uint<32> &cycles, ap_uint<32> rise_hist[16], ap_uint<32> fall_hist[16], ap_uint<32> first_hist[16],
            ap_uint<32> early_win)
{
#ifdef UE_COSIM
// RTL cosim build only: the same code under ap_ctrl_hs, default ports
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
#else
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=pw
#pragma HLS INTERFACE mode=ap_none port=tick
#pragma HLS INTERFACE mode=ap_none port=run
#pragma HLS INTERFACE mode=ap_none port=rate61
#pragma HLS INTERFACE mode=ap_none port=tx_en
#pragma HLS INTERFACE mode=ap_none port=test_mode
#pragma HLS INTERFACE mode=ap_none port=txo
#pragma HLS INTERFACE mode=ap_none port=st
#pragma HLS INTERFACE mode=s_axilite port=lead bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lag bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=long_burst bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_samples bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_late_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_late_samples bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_late_gate bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_underflow_events bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_underflow_samples bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_order_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_overflow bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_too_early bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_disabled_drops bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_long_burst bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=gate_closed_no_end bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=gate_rises bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fill bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rise_hist bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fall_hist bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=first_hist bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=early_win bundle=ctrl
#endif
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<128> buf[BUFW];
#pragma HLS BIND_STORAGE variable=buf type=ram_s2p impl=uram
#pragma HLS DEPENDENCE variable=buf inter false
    static desc_t dq[DQN];
#pragma HLS BIND_STORAGE variable=dq type=ram_s2p impl=bram
#pragma HLS DEPENDENCE variable=dq inter false
    // write side
    static ap_uint<2> ws = 0;                       // 0 idle, 1 accepting, 2 skipping
    static ap_uint<16> wp = 0, wq = 0;              // committed / tentative write pointer (words)
    static ap_uint<64> p_ts = 0, last_end = 0;
    static ap_uint<11> p_n = 0; static ap_uint<4> p_fl = 0; static ap_uint<10> p_w = 0;
    static ap_uint<9> dwp = 0, drp = 0;
    static ap_uint<9> dwp_d[VIS] = {0, 0, 0, 0};
    static ap_uint<16> fp = 0;
    static ap_uint<16> fp_d[VIS] = {0, 0, 0, 0};
#pragma HLS ARRAY_PARTITION variable=dwp_d complete
#pragma HLS ARRAY_PARTITION variable=fp_d complete
    // head prefetch (2 entries, 1-tick read latency modelled explicitly)
    static ap_uint<8> ra = 0; static bool rf = false;
    static desc_t h0 = 0, h1 = 0; static bool v0 = false, v1 = false;
    // per prefetched entry, computed when it is loaded: dt for the current tick, end ts
    static ap_int<24> h0dt = 0, h1dt = 0; static ap_uint<64> h0e = 0, h1e = 0;
    static ap_uint<11> c_rem = 0;
    // current packet
    static bool cv = false; static ap_uint<64> c_end = 0; static ap_uint<11> c_n = 0, c_pos = 0;
    static ap_uint<16> c_addr = 0; static ap_uint<4> c_fl = 0;
    // gate
    static ap_uint<2> gs = GS_OFF; static ap_uint<18> tail_left = 0;
    static bool ngm = false, long_cut = false, in_unf = false, g_prev = false;
    static ap_uint<32> run_len = 0;
    // counters
    static ap_uint<32> r_pkts = 0, r_samp = 0, r_late = 0, r_late_s = 0, r_late_g = 0, r_unf = 0, r_unf_s = 0, r_ord = 0,
                       r_ovf = 0, r_early = 0, r_dis = 0, r_long = 0, r_gcne = 0, r_rises = 0, r_falls = 0, r_firsts = 0,
                       r_cyc = 0;
    static ap_uint<32> win_r = BUFS;                // the too-early window in samples (register of early_win)

    const bool r61 = rate61;
    const ap_uint<64> tn = tick;
    const bool ce = ce_of(tick, r61);
    const ap_uint<64> cnow = cnt_of(tick, r61);
    const bool en = run && tx_en;
    const bool tm = test_mode;
    const ap_uint<32> lb = long_burst != 0 ? long_burst : ap_uint<32>(r61 ? 2 * SLOT61 : 4 * SLOT61);

    // ---------------- write side ----------------
    ap_uint<2> kind = pw(129, 128);
    ap_uint<128> d = pw(127, 0);
    ap_uint<16> fpv = fp_d[VIS - 1];
    ap_uint<16> qwords = wp - fpv;                         // words in use (0..32768)
    ap_uint<9> dq_used = dwp - drp;
    if (kind == PW_BEGIN) {
        ap_uint<64> ts = d(63, 0); ap_uint<11> n = d(74, 64); ap_uint<4> fl = d(83, 80);
        if (!tm) fl = fl & 3;
        ap_uint<10> w = (n + 3) >> 2;
        ap_uint<65> tend = ap_uint<65>(ts) + n;
        if (!en) { r_dis++; ws = 2; }
        else if (ts < last_end) { r_ord++; ws = 2; }
#ifdef TXS_V10
        else if (tend > ap_uint<65>(cnow) + BUFS) { r_early++; ws = 2; }
#else
        else if (tend > ap_uint<65>(cnow) + win_r) { r_early++; ws = 2; }
#endif
        else if (ap_uint<17>(qwords) + w > BUFW || dq_used >= DQN - 1) { r_ovf++; ws = 2; }
        else { ws = 1; wq = wp; p_ts = ts; p_n = n; p_fl = fl; p_w = w; }
    } else if (kind == PW_DATA) {
        if (ws == 1 && ap_uint<16>(wq - wp) < p_w) { buf[wq(14, 0)] = d; wq++; }
    } else if (kind == PW_END) {
        if (ws == 1) {
            if (d[0] && ap_uint<16>(wq - wp) == p_w) {
                desc_t e = (wp, p_fl, p_n, p_ts);
                dq[dwp(7, 0)] = e; dwp++; wp = wq; last_end = p_ts + p_n; r_pkts++;
            } else wq = wp;
        }
        ws = 0;
    }
    if (!run) last_end = 0;                               // the counter restarts at START

    // ---------------- play side ----------------
    desc_t rdat = dq[ra];                                 // read issued last tick
    bool rdat_v = rf;
    ap_uint<64> h_ts = h0(63, 0); ap_uint<11> h_n = h0(74, 64); ap_uint<4> h_fl = h0(78, 75); ap_uint<16> h_addr = h0(94, 79);
    const ap_int<24> dt = h0dt;                           // = ts_tick - tn, clipped to +-2^22 (only the sign matters there)
    bool h_ng = tm && h_fl[F_NOGATE];
    bool pop = false, drop_late = false, drop_gate = false, start = false;
    ap_uint<2> gs_n = gs;
    bool play = false; ap_uint<16> paddr = 0; ap_uint<2> psel = 0; bool pfg = false;
    bool first_ev = false, unf_ev = false, long_ev = false;
    ap_uint<18> tail_n = tail_left;

    if (!en) {
        // flush: every queued / committed packet is dropped and counted, gate off
        ap_uint<9> vis = dwp_d[VIS - 1];
        r_dis += ap_uint<9>(vis - drp) + (v0 ? 1 : 0) + (v1 ? 1 : 0) + (rf ? 1 : 0) + (cv ? 1 : 0);
        drp = vis; v0 = false; v1 = false; rf = false; cv = false;
        fp = wp; gs_n = GS_OFF; ngm = false; long_cut = false; in_unf = false; run_len = 0;
    } else {
        // --- the head ---
        if (v0 && !(cv)) {
            if (dt < 0) { drop_late = true; pop = true; }
            else if (gs == GS_OFF && !h_ng && dt < ap_int<24>(lead)) { drop_gate = true; pop = true; }
            else if (dt == 0 && ce) { start = true; pop = true; }
        }   // (while a packet plays, the head cannot be late: the order rule keeps ts >= the end of the previous one)
        // --- gate state before playing ---
        if (gs == GS_OFF) {
            if (v0 && !cv && !drop_late && !drop_gate && (h_ng || dt <= ap_int<24>(lead))) { gs_n = GS_WAIT; ngm = h_ng; }
        } else if (gs == GS_TAIL) {
            if (v0 && !drop_late && ap_int<25>(dt) - ap_int<25>(lead) <= ap_int<25>(tail_left)) { gs_n = GS_WAIT; in_unf = false; ngm = ngm || h_ng; }
            else if (tail_left == 0) { gs_n = GS_OFF; ngm = false; long_cut = false; in_unf = false; }
            else tail_n = tail_left - 1;
        }
        // a new run's window starts at dt == lead: a merged run clears the previous run's long-burst cut / NO_GATE mask
        if (gs_n == GS_WAIT && v0 && !h_ng && dt <= ap_int<24>(lead)) { long_cut = false; ngm = false; }
        if (start) {
            cv = true; c_end = h0e; c_n = h_n; c_pos = 0; c_addr = h_addr; c_fl = h_fl;
            if (gs != GS_PLAY) { run_len = 0; long_cut = false; first_ev = true; }  // a new run
            gs_n = GS_PLAY; in_unf = false;
        }
        // --- play one sample ---
        if (cv && ce) {
            ap_uint<11> pos = start ? ap_uint<11>(0) : c_pos;
            play = true; paddr = (start ? h_addr : c_addr) + (pos >> 2); psel = pos(1, 0);
            ap_uint<4> fl = start ? h_fl : c_fl;
            pfg = tm && fl[F_FORCE];
            if (run_len >= lb && !long_cut) { long_cut = true; long_ev = true; }
            run_len++;
            ap_uint<11> n = start ? h_n : c_n;
            bool is_last = start ? (h_n == 1) : (c_rem == 1);
            c_rem = start ? ap_uint<11>(h_n - 1) : ap_uint<11>(c_rem - 1);
            if (is_last) {
                // last sample of the packet: the run continues only if the next contiguous packet is already at the head
                cv = false;
                ap_uint<16> a = start ? h_addr : c_addr;
                fp = a + ((n + 3) >> 2);
                bool nxt = start ? (v1 && ap_uint<64>(h1(63, 0)) == h0e) : (v0 && h_ts == c_end);
                if (!nxt) {
                    gs_n = GS_TAIL; tail_n = (r61 ? 1 : 0) + lag;
                    if (!fl[F_END]) { unf_ev = true; in_unf = true; }
                }
            } else c_pos = pos + 1;
        }
        if (drop_late || drop_gate) fp = h_addr + ((h_n + 3) >> 2);
    }
    if (gs_n == GS_TAIL && in_unf && ce && !play) r_unf_s++;
    gs = gs_n; tail_left = tail_n;

    // --- counters ---
    if (play) r_samp++;
    if (drop_late || drop_gate) { r_late++; r_late_s += h_n; }
    if (drop_gate) r_late_g++;
    if (unf_ev) { r_unf++; r_gcne++; }
    if (long_ev) r_long++;

    // --- head prefetch: pop h0, append the landed read, issue the next read ---
    if (en) {
        bool a0 = v0, a1 = v1; desc_t b0 = h0, b1 = h1;
        ap_int<24> d0 = h0dt > -(1 << 22) ? ap_int<24>(h0dt - 1) : h0dt, d1 = h1dt > -(1 << 22) ? ap_int<24>(h1dt - 1) : h1dt;
        ap_uint<64> e0 = h0e, e1 = h1e;
        // the landed entry: dt for the next tick and end ts, from the memory word (off the state recurrence)
        ap_uint<64> r_ts = rdat(63, 0); ap_uint<11> r_n = rdat(74, 64);
        ap_uint<64> r_tst = r61 ? ap_uint<64>(r_ts << 1) : r_ts;
        ap_int<66> rd66 = ap_int<66>(r_tst) - ap_int<66>(tn) - 1;
        ap_int<24> rdt = rd66 < -(1 << 22) ? ap_int<24>(-(1 << 22)) : rd66 > (1 << 22) ? ap_int<24>(1 << 22) : ap_int<24>(rd66);
        ap_uint<64> re = r_ts + r_n;
        if (pop) { b0 = b1; a0 = a1; a1 = false; d0 = d1; e0 = e1; }
        if (rdat_v) { if (!a0) { b0 = rdat; a0 = true; d0 = rdt; e0 = re; } else { b1 = rdat; a1 = true; d1 = rdt; e1 = re; } }
        h0 = b0; h1 = b1; v0 = a0; v1 = a1; h0dt = d0; h1dt = d1; h0e = e0; h1e = e1;
        ap_uint<9> vis = dwp_d[VIS - 1];
        // at most one read in flight; it lands next tick: issue only if a slot will be free then
        bool issue = (vis != drp) && (ap_uint<2>(a0) + ap_uint<2>(a1) < 2);
        if (issue) { ra = drp(7, 0); drp++; }
        rf = issue;
    }

    // --- outputs ---
    ap_uint<128> word = buf[paddr(14, 0)];
    ap_uint<32> smp = 0;
    if (play) smp = (psel == 0) ? ap_uint<32>(word(31, 0)) : (psel == 1) ? ap_uint<32>(word(63, 32))
                  : (psel == 2) ? ap_uint<32>(word(95, 64)) : ap_uint<32>(word(127, 96));
    bool g = en && (((gs != GS_OFF) && !ngm && !long_cut) || (play && pfg));
    if (g && !g_prev) { rise_hist[r_rises(3, 0)] = tn(31, 0); r_rises++; }
    if (!g && g_prev) { fall_hist[r_falls(3, 0)] = tn(31, 0); r_falls++; }
    if (first_ev) { first_hist[r_firsts(3, 0)] = tn(31, 0); r_firsts++; }
    g_prev = g;
    txo = (ap_uint<1>(g), ap_uint<1>(run && ce), smp);

    // freed space and committed descriptors become visible after VIS ticks
    for (int k = VIS - 1; k > 0; k--) {
#pragma HLS UNROLL
        fp_d[k] = fp_d[k - 1]; dwp_d[k] = dwp_d[k - 1];
    }
    fp_d[0] = fp; dwp_d[0] = dwp;
    r_cyc++;
    win_r = early_win == 0 ? ap_uint<32>(BUFS) : early_win;

    ap_uint<16> qw2 = wp - fpv;
    ap_uint<32> fill_s = ap_uint<32>(qw2) << 2;
    ap_uint<32> drops = r_ord + r_ovf + r_early;
    st = (r_gcne(15, 0), drops(15, 0), fill_s, r_unf(15, 0), r_late(15, 0));
    tx_pkts = r_pkts; tx_samples = r_samp; tx_late_pkts = r_late; tx_late_samples = r_late_s; tx_late_gate = r_late_g;
    tx_underflow_events = r_unf; tx_underflow_samples = r_unf_s; tx_order_err = r_ord; tx_overflow = r_ovf;
    tx_too_early = r_early; tx_disabled_drops = r_dis; tx_long_burst = r_long; gate_closed_no_end = r_gcne;
    gate_rises = r_rises; fill = fill_s; cycles = r_cyc;
}
