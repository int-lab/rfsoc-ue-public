// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ultime2.cpp: Time stamps of the uplink slots (timing advance, clock slips).
// In plain words. For every uplink slot this block computes when each symbol must leave the antenna connector, in samples of
// the fabric's counter, and sends one record per symbol to ue_ulsrc.
// Inputs, one set per slot
//   tm    from ue_ul_job, 2 words: w0 {frame [9:0], slot [14:10], burst start [29], burst end [30], PRACH [31], Ncp [47:32],
//         copies [51:48], PRACH start / 16 [63:52]}, w1 {TA [31:0], N_TA_offset [47:32], TA target [48]}
//   um    from the composer: used symbols [13:0], PRACH slot [14], no PUSCH data [15]
//   grid  from ue_refork, 128 bits read in one clock: {pending clock slip [127:96], current frame / slot [95:64], counter of
//         that slot's first sample [63:0]}
// Rule (the same as OAI's): stamp of the slot = start of the target slot - N_TA_offset - TA - tx_adv, with the timing advance
// of the PREVIOUS uplink job. The first job after a bitstream load or a reset of the uplink stage uses its own values
// (`primed`). When a job changes the timing advance, the slot before it is shortened.
// Clock slip: the receive grid is corrected by whole samples at a frame start F. Every job at or after slot F.0 gets the slip,
// also if it is read before F.0 (`slips` counts them).
// A slot without its PUSCH data (um [15]) gets no symbol record, only an end record with [56] = 1 (`nodata_n`).
// Records (sym): one per sent symbol, then an end record (symbol 15); after a PRACH record one more word for ue_prtx:
// {Ncp [15:0], copies [19:16], symbol [51:48] = 14, PRACH [55] = 1}.
// Control: ap_ctrl_hs, one call per slot, ap_start is tied high (the core waits on tm).
#include <ap_int.h>
#include <hls_stream.h>
typedef ap_uint<72> ut_t;

static bool ut_primed = false;     // a job has set ta / nta since the last FAB_RST UL / load
static ap_uint<32> ut_n_pr = 0;
static ap_uint<32> ut_n_slip = 0;
static ap_uint<32> ut_n_nd = 0;

void ue_ultime2(hls::stream<ap_uint<64> > &tm, hls::stream<ap_uint<16> > &um, hls::stream<ut_t> &sym, ap_uint<128> grid,
                ap_uint<8> rx2tx, ap_uint<13> fft, ap_uint<10> cp0, ap_uint<10> cp, ap_uint<16> first_sym_samp,
                ap_int<16> tx_adv, ap_uint<1> reset, ap_uint<32> &slots, ap_uint<32> &clamps, ap_uint<32> &shortened,
                ap_uint<32> &lengthened, ap_int<32> &ta_now, ap_int<32> &wbs_out, ap_uint<32> &errs
                , ap_uint<32> &primes, ap_uint<32> &slips, ap_uint<32> &nodata_n
                ) {
#pragma HLS INTERFACE mode = axis port = tm register_mode = both
#pragma HLS INTERFACE mode = axis port = um register_mode = both
#pragma HLS INTERFACE mode = axis port = sym register_mode = both
#pragma HLS INTERFACE mode = ap_none port = grid
#pragma HLS INTERFACE mode = s_axilite port = rx2tx
#pragma HLS INTERFACE mode = s_axilite port = fft
#pragma HLS INTERFACE mode = s_axilite port = cp0
#pragma HLS INTERFACE mode = s_axilite port = cp
#pragma HLS INTERFACE mode = s_axilite port = first_sym_samp
#pragma HLS INTERFACE mode = s_axilite port = tx_adv
#pragma HLS INTERFACE mode = s_axilite port = reset
#pragma HLS INTERFACE mode = s_axilite port = slots
#pragma HLS INTERFACE mode = s_axilite port = clamps
#pragma HLS INTERFACE mode = s_axilite port = shortened
#pragma HLS INTERFACE mode = s_axilite port = lengthened
#pragma HLS INTERFACE mode = s_axilite port = ta_now
#pragma HLS INTERFACE mode = s_axilite port = wbs_out
#pragma HLS INTERFACE mode = s_axilite port = errs
#pragma HLS INTERFACE mode = s_axilite port = primes
#pragma HLS INTERFACE mode = s_axilite port = slips
#pragma HLS INTERFACE mode = s_axilite port = nodata_n
#pragma HLS INTERFACE mode = ap_ctrl_hs port = return
    static ap_int<32> ta = 0;          // OAI: the loop's timing_advance
    static ap_uint<16> nta = 0;        // OAI: UE->N_TA_offset
    static ap_uint<32> n_sl = 0, n_cl = 0, n_sh = 0, n_le = 0, n_err = 0;
#pragma HLS RESET variable = ut_primed
    if (reset) { ta = 0; nta = 0; n_sl = n_cl = n_sh = n_le = n_err = 0; }
    ap_uint<64> w0 = tm.read();
    const ap_uint<64> w1 = tm.read();
    const ap_uint<128> g = grid;                   // one read of the slot clock: label and slot start together
    const ap_uint<32> now = g(95, 64);
    const ap_uint<64> sref = g(63, 0);
    const ap_uint<16> u = um.read();
    const bool prach = w0[31];
    if (bool(u[14]) != prach) n_err++;
    const bool nodata = u[15] && !prach;
    if (nodata) ut_n_nd++;
    w0(28, 15) = prach ? ap_uint<14>(0) : ap_uint<14>(u(13, 0));
    const ap_int<20> lslot = ap_int<20>(14) * fft + ap_int<20>(13) * cp + cp0;   // samples per slot (mu 1: all slots equal)
    // slot distance now -> job (mod 1024 frames x 20 slots), signed
    const ap_uint<15> js = ap_uint<15>(w0(9, 0)) * 20 + w0(14, 10);
    const ap_uint<15> ns = ap_uint<15>(now(30, 21)) * 20 + now(20, 16);
    ap_int<17> d = ap_int<17>(js) - ap_int<17>(ns);
    if (d >= 10240) d -= 20480; else if (d < -10240) d += 20480;
    ap_int<64> rx_ts = ap_int<64>(sref) + ap_int<64>(d - ap_int<17>(rx2tx)) * lslot;
    {   // a slip that moves frame F's start, F after now and the job at or after F.0: the job's slot starts slip_d later
        const ap_uint<32> sx = g(127, 96);
        if (sx[31]) {
            const ap_uint<15> kf = ap_uint<15>(sx(25, 16)) * 20;
            ap_int<17> df = ap_int<17>(kf) - ap_int<17>(ns);
            if (df >= 10240) df -= 20480; else if (df < -10240) df += 20480;
            ap_int<17> dj = ap_int<17>(js) - ap_int<17>(kf);
            if (dj >= 10240) dj -= 20480; else if (dj < -10240) dj += 20480;
            if (df > 0 && dj >= 0) { rx_ts += ap_int<10>(sx(9, 0)); ut_n_slip++; }
        }
    }
    const ap_int<32> new_ta = w1(31, 0);
    const ap_uint<16> new_nta = w1(47, 32);
    if (!ut_primed) { ta = new_ta; nta = new_nta; ut_primed = true; ut_n_pr++; }   // the first job after a reset
    const ap_uint<14> used = w0(28, 15);
    const bool bs = w0[29], be = w0[30];
    const ap_int<64> wts = rx_ts + ap_int<64>(rx2tx) * lslot - first_sym_samp - nta - ta;
    ap_int<32> wbs = lslot;
    if (new_ta != ta) { wbs -= new_ta - ta; ta = new_ta; }
    if (new_nta != nta) { wbs -= ap_int<32>(new_nta) - ap_int<32>(nta); nta = new_nta; }
    if (wbs < 0) { ta += wbs; wbs = 0; n_cl++; }
    if (wbs < lslot) n_sh++;
    if (wbs > lslot) n_le++;
    const ap_int<32> excess = wbs > lslot ? ap_int<32>(wbs - lslot) : ap_int<32>(0);
    const ap_int<32> cut = wbs < lslot ? wbs : ap_int<32>(lslot);
    if (prach) {
        const ap_uint<16> ncp = w0(47, 32);
        const ap_uint<4> copies = w0(51, 48);
        const ap_uint<16> pst = ap_uint<16>(w0(63, 52)) * 16;
        const ap_int<32> plen = ap_int<32>(ncp) + ap_int<32>(copies) * fft;
        ap_int<32> pn = cut - pst;
        ut_t r = 0;
        r(47, 0) = ap_uint<48>(wts + excess + pst + tx_adv);
        r[55] = 1;
        r(71, 56) = (pn <= 0) ? ap_uint<16>(0xFFFF) : (pn < plen) ? ap_uint<16>(pn) : ap_uint<16>(0);
        r[53] = bs;
        r[54] = be;
        sym.write(r);
        ut_t x = 0;                       // extension record for ue_prtx
        x(15, 0) = ncp; x(19, 16) = copies; x(51, 48) = 14; x[55] = 1;
        sym.write(x);
    } else if (!nodata) {
        ap_int<5> fu = -1, lu = -1;
        for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
            if (used[l]) { if (fu < 0) fu = l; lu = l; }
        }
        ap_int<32> off = 0;
        bool first_sent = true;
        ut_t pend = 0;
        bool have = false;
    SYM:
        for (int l = 0; l < 14; l++) {
#pragma HLS PIPELINE II = 1
            const ap_int<32> len = fft + (l == 0 ? cp0 : cp);
            const bool before = bs && (fu < 0 || l < fu), after = be && (lu < 0 || l > lu);
            const bool past = off >= cut;
            if (!before && !after && !past) {
                ut_t r = 0;
                r(47, 0) = ap_uint<48>(wts + excess + off + tx_adv);
                r(51, 48) = l;
                r[52] = !used[l];
                r[53] = bs && first_sent;
                r(71, 56) = (cut - off < len) ? ap_uint<16>(cut - off) : ap_uint<16>(0);
                if (have) sym.write(pend);
                pend = r;
                have = true;
                first_sent = false;
            }
            off += len;
        }
        if (have) { pend[54] = be; sym.write(pend); }
    }
    {
        ut_t e = 0;
        e(51, 48) = 15;
        e[56] = nodata;
        sym.write(e);
    }
    n_sl++;
    primes = ut_n_pr; slips = ut_n_slip; nodata_n = ut_n_nd;
    slots = n_sl; clamps = n_cl; shortened = n_sh; lengthened = n_le; errs = n_err;
    ta_now = ta;
    wbs_out = wbs;
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)
void ue_ultime2(hls::stream<ap_uint<64> > &tm, hls::stream<ap_uint<16> > &um, hls::stream<ut_t> &sym, ap_uint<96> grid,
                ap_uint<8> rx2tx, ap_uint<13> fft, ap_uint<10> cp0, ap_uint<10> cp, ap_uint<16> first_sym_samp,
                ap_int<16> tx_adv, ap_uint<1> reset, ap_uint<32> &slots, ap_uint<32> &clamps, ap_uint<32> &shortened,
                ap_uint<32> &lengthened, ap_int<32> &ta_now, ap_int<32> &wbs_out, ap_uint<32> &errs, ap_uint<32> &primes) {
    ap_uint<32> sl, nd;
    ue_ultime2(tm, um, sym, ap_uint<128>(grid), rx2tx, fft, cp0, cp, first_sym_samp, tx_adv, reset, slots, clamps, shortened,
               lengthened, ta_now, wbs_out, errs, primes, sl, nd);
}
void ue_ultime2(hls::stream<ap_uint<64> > &tm, hls::stream<ap_uint<16> > &um, hls::stream<ut_t> &sym, ap_uint<96> grid,
                ap_uint<8> rx2tx, ap_uint<13> fft, ap_uint<10> cp0, ap_uint<10> cp, ap_uint<16> first_sym_samp,
                ap_int<16> tx_adv, ap_uint<1> reset, ap_uint<32> &slots, ap_uint<32> &clamps, ap_uint<32> &shortened,
                ap_uint<32> &lengthened, ap_int<32> &ta_now, ap_int<32> &wbs_out, ap_uint<32> &errs) {
    ap_uint<32> pr, sl, nd;
    ue_ultime2(tm, um, sym, ap_uint<128>(grid), rx2tx, fft, cp0, cp, first_sym_samp, tx_adv, reset, slots, clamps, shortened,
               lengthened, ta_now, wbs_out, errs, pr, sl, nd);
}
#endif
