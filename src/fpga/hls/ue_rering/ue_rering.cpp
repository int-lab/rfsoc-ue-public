// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_rering.cpp: Writes the resource elements into the ring of the last slots.
// Free-running tick function, ap_ctrl_none, II = 1.
#include "ue_rering.h"

void ue_rering(hls::stream<rr_pkt_t> &pk_in, ap_uint<32> ring[RR_DEPTH], ap_uint<3> rd_busy, ap_uint<1> clr,
               ap_uint<32> clr_seq, ap_uint<32> &tag0, ap_uint<32> &tag1, ap_uint<32> &tag2, ap_uint<2> &wr_bank,
               ap_uint<32> &n_slots, ap_uint<32> &n_sym, ap_uint<32> &n_re, ap_uint<32> &ovw_busy, ap_uint<32> &seq_err,
               ap_uint<32> &n_pkt, ap_uint<32> &n_gap, ap_uint<32> &n_ovf, ap_uint<32> &n_bad, ap_uint<32> &n_clr) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=pk_in
#pragma HLS INTERFACE mode=ap_memory port=ring storage_type=ram_1p latency=1
#pragma HLS INTERFACE mode=ap_none port=rd_busy
#pragma HLS INTERFACE mode=ap_none port=clr
#pragma HLS INTERFACE mode=ap_none port=tag0
#pragma HLS INTERFACE mode=ap_none port=tag1
#pragma HLS INTERFACE mode=ap_none port=tag2
#pragma HLS INTERFACE mode=ap_none port=wr_bank
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_slots bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_sym bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_re bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ovw_busy bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=seq_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_pkt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_gap bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_ovf bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_bad bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_clr bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<32> tg[RR_NBANK];
    static ap_uint<14> up_m[RR_NBANK], lo_m[RR_NBANK];   // halves received whole, per bank and symbol
#pragma HLS ARRAY_PARTITION variable=tg complete
#pragma HLS ARRAY_PARTITION variable=up_m complete
#pragma HLS ARRAY_PARTITION variable=lo_m complete
    static ap_uint<2> bank = RR_NBANK - 1;           // the bank being written (the first slot takes bank 0)
    static ap_uint<1> have = 0;                      // a slot is open
    static ap_uint<15> cur = 0x7FFF;                 // {frame, slot} of the open slot
    // packet parser: hb = header beat index (RR_HB = payload), skip = refused packet (to its TLAST)
    static ap_uint<4> hb = 0;
    static bool skip = false, ph = false, hl = false;   // ph: the beat's second RE is pending (held in hi, hl = its TLAST)
    static ap_uint<16> h_mag = 0, h_fl = 0, h_ns = 0, h_first = 0, h_nre = 0;
    static ap_uint<8> h_typ = 0;
    static ap_uint<32> h_aux0 = 0;
    static ap_uint<2> pb = 0;                        // the packet's bank
    static ap_uint<4> psym = 0;
    static bool pup = false, plo = false;
    static ap_uint<18> ad = 0;                       // next ring address
    static ap_uint<12> pcnt = 0, pnb = 0;            // payload beats taken, expected (nsamps / 2)
    static ap_uint<32> hi = 0;
    static ap_uint<32> clr_prev = 0, c_slots = 0, c_sym = 0, c_re = 0, c_ovw = 0, c_err = 0, c_pkt = 0, c_gap = 0,
                       c_ovf = 0, c_bad = 0, c_clr = 0;
    static ap_uint<1> clr_r = 0, clr_in = 0;           // clr_in: clr of the clock before (n_clr counts rising edges)
    static const ap_uint<18> BASE[RR_NBANK] = {0, RR_BANK, 2 * RR_BANK};

    if (clr_r) { c_slots = 0; c_sym = 0; c_re = 0; c_ovw = 0; c_err = 0; c_pkt = 0; c_gap = 0; c_ovf = 0; c_bad = 0; c_clr = 0; }
    clr_r = clr_seq != clr_prev; clr_prev = clr_seq;

    // the end of a packet's payload (TLAST seen on its last beat): mark the half, maybe complete the symbol
    bool pend = false, pend_ok = false;
    if (ph) {   // second RE of the held beat
        ring[ad] = hi; ad++; c_re++;
        ph = false;
        if (hl) { pend = true; pend_ok = pcnt == pnb; }
    } else {
        rr_pkt_t b;
        if (pk_in.read_nb(b)) {
            const ap_uint<64> d = b.data;
            if (skip) {
                if (b.last) { skip = false; hb = 0; }
            } else if (hb < RR_HB) {
                if (hb == 5) { h_mag = d(31, 16); h_typ = d(47, 40); h_fl = d(63, 48); }
                if (hb == 6) { h_ns = d(15, 0); h_aux0(15, 0) = d(63, 48); }
                if (hb == 7) { h_aux0(31, 16) = d(15, 0); }
                if (hb == 8) { h_first = d(31, 16); h_nre = d(47, 32); }
                if (b.last) { c_err++; hb = 0; }   // a TLAST inside the header
                else if (hb == RR_HB - 1) {
                    // header complete: refuse what is not a UQ1 RE_DL packet that fits the ring
                    const ap_uint<4> sy = h_aux0(18, 15);
                    const ap_uint<15> fs = (ap_uint<15>(h_aux0(9, 0)) << 5) | ap_uint<15>(h_aux0(14, 10));
                    const ap_uint<16> f0 = h_first;
                    const bool ok = h_mag == 0x5155 && h_typ == 0x10 && sy < 14 && !h_ns[0] && h_ns != 0 &&
                                    h_nre <= RR_NRE && ap_uint<17>(f0) + h_ns <= h_nre && h_aux0(14, 10) < 20;
                    if (!ok) { c_bad++; skip = true; }
                    else {
                        ap_uint<2> bk = bank;
                        if (!have || fs != cur) {   // a new slot: the next bank, its tag at once
                            bk = bank == RR_NBANK - 1 ? ap_uint<2>(0) : ap_uint<2>(bank + 1);
                            if (rd_busy[bk]) c_ovw++;
                            ap_uint<32> t = 0;
                            t[31] = 1; t(14, 0) = fs;
                            tg[bk] = t; up_m[bk] = 0; lo_m[bk] = 0;
                            bank = bk; cur = fs; have = 1;
                            c_slots++;
                        }
                        pb = bk; psym = sy; pup = h_fl[2]; plo = h_fl[3];
                        ad = BASE[bk] + ap_uint<18>(sy) * RR_NRE + f0;
                        pnb = h_ns(12, 1); pcnt = 0;
                        c_pkt++;
                        if (h_fl[0]) c_gap++;
                        if (h_fl[6]) c_ovf++;
                        hb = RR_HB;
                    }
                } else hb++;
            } else {   // payload: write the lower RE now, the upper one next clock
                if (pcnt == pnb) {   // more beats than nsamps / 2: an error, nothing written
                    c_err++;
                    if (b.last) hb = 0; else skip = true;
                } else {
                    ring[ad] = d(31, 0); hi = d(63, 32);
                    ad++; c_re++; pcnt++;
                    ph = true; hl = b.last;
                    if (b.last) hb = 0;
                }
            }
        }
    }
    if (pend) {
        if (!pend_ok) c_err++;   // TLAST before nsamps / 2 beats: the half is not marked
        else {
            ap_uint<14> u = up_m[pb], l = lo_m[pb];
            if (pup) u[psym] = 1;
            if (plo) l[psym] = 1;
            up_m[pb] = u; lo_m[pb] = l;
            const bool done = u[psym] && l[psym] && !tg[pb][16 + psym];
            if (done) { tg[pb][16 + psym] = 1; c_sym++; }
        }
    }
    // the ring clear (after this tick's packet work, so a tag opened in this clock is cleared too and every tag reads
    // invalid for as long as clr is 1); the next packet then opens a fresh bank (have 0), whose tag is written whole
    // (complete bits 0), so only the valid bits need clearing (a cleared tag's old complete bits are never read: ue_rarb
    // / rb_check use a tag only with valid 1)
    if (clr) {
        for (int k = 0; k < RR_NBANK; k++) {
#pragma HLS UNROLL
            tg[k][31] = 0;
        }
        have = 0;
        if (!clr_in) c_clr++;
    }
    clr_in = clr;
    tag0 = tg[0]; tag1 = tg[1]; tag2 = tg[2]; wr_bank = bank;
    n_slots = c_slots; n_sym = c_sym; n_re = c_re; ovw_busy = c_ovw; seq_err = c_err; n_pkt = c_pkt; n_gap = c_gap;
    n_ovf = c_ovf; n_bad = c_bad; n_clr = c_clr;
}
