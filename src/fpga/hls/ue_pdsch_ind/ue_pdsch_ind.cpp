// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdsch_ind.cpp: PDSCH decoder: the records that go to the software.
// Free-running tick function (ap_ctrl_none, II 1), d8_clk.
//
// In plain words. Two inputs, one output stream of 256-bit beats to the host (to ue_recmux)
//  * rec_in (ue_pdsch_dec_ctl): slot-open words {kind 0} and one record {kind 1} per PDSCH job (ue_u5.h "UE ctl record").
//    Each record leaves as the 64-byte TB RECORD (2 beats): beat 0 = the control core's record unchanged, beat 1 =
//    {[31:0] t_out (frame clock when the record left), [63:32] magic 0x55E5_0100, [255:64] 0}. After a slot's last
//    record its end-of-slot marker {kind 2 [1:0], sfn [11:2], slot [16:12], n_records [21:17]} (1 beat, TLAST).
//  * meas_in (ue_chest): per job, one type-1 beat per estimated DMRS symbol and the type-2 job beat (TLAST, with the
//    job's id). Each job leaves as the 64-byte MEASUREMENT RECORD (2 beats), kind 3: beat 0: [1:0] 3, [11:2] frame,
//    [16:12] slot, [48:17] handle, [51:49] DMRS symbols estimated, [52] a symbol of rank >= 4 was skipped, [84:53]
//    nvar (OAI's accumulated *nvar), [116:85] nvar of the last symbol, [148:117] t_out, [255:149] 0 beat 1: 4 entries
//    of 64 bit (DMRS symbol rank 0 .. 3), entry: [3:0] symbol, [5:4] rank, [6] delay valid, [7] entry valid, [20:8]
//    est_delay (int13), [33:21] delay_max_pos (int13), [63:34] delay_max_val [29:0] log2_maxh and the channel level
//    are in the TB record (ue_pdsch_eq's trailer, through the control core). The output arbiter takes a whole record
//    at a time (2 beats, never interleaved); TB records first, then markers, then measurement records. A TB record
//    does not wait for its measurement record (they are paired by handle). The check runs only while no record is
//    being applied (ps 0) and no marker is pending, so the entry has one writer per clock.
#include "../common/d9.h"
#include "../common/ue_u5.h"

#define NS 4
#define UE_REC_MAGIC 0x55E50100u

void ue_pdsch_ind(hls::stream<rec_t> &rec_in, hls::stream<u5_rec_t> &meas_in, hls::stream<w256_t> &rec_out,
                  ap_uint<1> out_afull, ap_uint<32> now_clk, ap_uint<32> clr_seq, ap_uint<32> &n_rec,
                  ap_uint<32> &n_eos, ap_uint<32> &n_meas, ap_uint<32> &err, ap_uint<32> &n_exp)   // n_exp (last: old offsets kept)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=rec_in
#pragma HLS INTERFACE mode=axis port=meas_in
#pragma HLS INTERFACE mode=axis port=rec_out
#pragma HLS INTERFACE mode=ap_none port=out_afull
#pragma HLS INTERFACE mode=ap_none port=now_clk
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_rec bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_eos bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_meas bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_exp bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
    static bool sv[NS] = {false, false, false, false}, sk[NS] = {false, false, false, false};   // valid, count known
    static ap_uint<15> stg[NS];
    static ap_uint<5> sn[NS], sc[NS];
#pragma HLS ARRAY_PARTITION variable = sv complete
#pragma HLS ARRAY_PARTITION variable = sk complete
#pragma HLS ARRAY_PARTITION variable = stg complete
#pragma HLS ARRAY_PARTITION variable = sn complete
#pragma HLS ARRAY_PARTITION variable = sc complete
#ifndef UE_IND_SH
#define UE_IND_SH 26   // stamp unit 2^26 clocks (0.273 s at 245.76 MHz); an entry expires after 16 units without a write
#endif
    static ap_uint<5> ste[NS];        // the stamp of the entry's last write
#pragma HLS ARRAY_PARTITION variable = ste complete
    static ap_uint<UE_IND_SH + 5> tk = 0;   // free-running clock count
    static ap_uint<2> xi = 0;         // the entry checked this clock
    static ap_uint<32> c_exp = 0;     // entries expired
    const ap_uint<5> tkh = tk.range(UE_IND_SH + 4, UE_IND_SH);
    tk++;
    static ap_uint<32> c_rec = 0, c_eos = 0, c_meas = 0, c_err_r = 0, c_err_m = 0, last_clr = 0;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_rec = 0; c_eos = 0; c_meas = 0; c_err_r = 0; c_err_m = 0; c_exp = 0; }

    // ---- output: one pending item of each kind; a 2-beat record goes out beat by beat (ob = beat index)
    static bool mk_v = false, tb_v = false, ms_v = false;
    static ap_uint<256> mk = 0, tb0 = 0, ms0 = 0, ms1 = 0;
    static ap_uint<2> osel = 0;   // 0 none, 1 TB record beat 1 next, 2 measurement record beat 1 next
    const bool tb_v0 = tb_v, mk_v0 = mk_v, ms_v0 = ms_v;
    {
        w256_t o; o.keep = -1; o.strb = -1; o.last = 0; o.data = 0;
        bool w = false;
        if (!out_afull) {
            if (osel == 1) {
                ap_uint<256> b1 = 0; b1.range(31, 0) = now_clk; b1.range(63, 32) = UE_REC_MAGIC;
                o.data = b1; w = true; osel = 0; tb_v = false;
            } else if (osel == 2) {
                o.data = ms1; w = true; osel = 0; ms_v = false;
            } else if (tb_v) {   // (a record before the marker it completes)
                o.data = tb0; w = true; osel = 1; c_rec++;
            } else if (mk_v) {
                o.data = mk; o.last = 1; w = true; mk_v = false; c_eos++;
            } else if (ms_v) {
                ap_uint<256> b0 = ms0; b0.range(148, 117) = now_clk;
                o.data = b0; w = true; osel = 2; c_meas++;
            }
        }
        if (w) rec_out.write(o);
    }

    // ---- control-core records: latch, find the slot entry, apply (three ticks); a record waits while the
    // previous TB record or a marker is still pending
    static rec_t r = 0;
    static ap_uint<2> ps = 0;
    static ap_uint<3> e = 4, hit = 4;
    static ap_uint<15> tag = 0;
    static ap_uint<5> n_r = 0, cnt_r = 0;
    static bool known_r = false;
    if (ps == 0) {
        {   // expiry of one entry per clock (exclusive with ps 3, the other writer of the entry and of mk)
            const ap_uint<5> age = tkh - ste[xi];
            if (!mk_v0 && sv[xi] && age[4]) {
                ap_uint<256> m = 0;
                m.range(1, 0) = 2;
                m.range(11, 2) = stg[xi].range(14, 5);
                m.range(16, 12) = stg[xi].range(4, 0);
                m.range(21, 17) = sc[xi];   // the records that did go out
                mk = m; mk_v = true;
                sv[xi] = false;
                c_exp++;
            }
            xi++;
        }
        if (!tb_v0 && !mk_v0 && rec_in.read_nb(r)) {
            tag = (ap_uint<15>(r.range(11, 2)) << 5) | ap_uint<15>(r.range(16, 12));
            ps = 1;
#ifdef UE_IND_DBG
            printf("IND in kind %d sfn %d slot %d n %d\n", (int)r.range(1, 0), (int)r.range(11, 2), (int)r.range(16, 12), (int)r.range(21, 17));
#endif
        }
    } else if (ps == 1) {
        ap_uint<3> h = 4, fr = 4;
        for (int i = NS - 1; i >= 0; i--) {
#pragma HLS UNROLL
            if (sv[i] && stg[i] == tag) h = i;
            if (!sv[i]) fr = i;
        }
        hit = h;
        e = h != 4 ? h : fr;
        ps = 2;
    } else if (ps == 2) {
        if (!tb_v0 && !mk_v0) {
            if (e == 4) c_err_r++;   // table full: record passed through, no marker
            if (r.range(1, 0) == 1) { tb0 = r; tb_v = true; }
            ap_uint<5> n = sn[e(1, 0)], cnt = sc[e(1, 0)];
            bool known = sk[e(1, 0)];
            if (hit == 4) { cnt = 0; known = false; n = 0; }
            if (r.range(1, 0) == 0) { n = r.range(21, 17); known = true; }
            else cnt++;
            n_r = n; cnt_r = cnt; known_r = known;
            ps = e != 4 ? 3 : 0;
        }
    } else {
        {
            const ap_uint<5> n = n_r, cnt = cnt_r;
            const bool known = known_r;
            if (known && cnt == n) {
                ap_uint<256> m = 0;
                m.range(1, 0) = 2;
                m.range(16, 2) = r.range(16, 2);
                m.range(21, 17) = n;
                mk = m; mk_v = true;
                sv[e] = false;
            } else {
                sv[e] = true; stg[e] = tag; sn[e] = n; sc[e] = cnt; sk[e] = known; ste[e] = tkh;   // stamp
            }
        }
        ps = 0;
    }

    // ---- measurement records from ue_chest's beats (one beat per tick while the previous record has left)
    static ap_uint<3> mn = 0;          // DMRS symbol entries collected
    static ap_uint<256> mb1 = 0;
    if (!ms_v0) {
        u5_rec_t m;
        if (meas_in.read_nb(m)) {
            const ap_uint<128> d = m.data;
            if (d.range(3, 0) == 1) {
                if (mn < 4) {
                    ap_uint<64> en = 0;
                    en.range(3, 0) = d.range(7, 4); en.range(5, 4) = d.range(9, 8); en[6] = d[10]; en[7] = 1;
                    en.range(20, 8) = d.range(23, 11); en.range(33, 21) = d.range(36, 24); en.range(63, 34) = d.range(66, 37);
                    const ap_uint<2> k = mn.range(1, 0);
                    for (int q = 0; q < 4; q++) {
#pragma HLS UNROLL
                        if (k == q) mb1.range(64 * q + 63, 64 * q) = en;
                    }
                    mn++;
                } else c_err_m++;
            } else {
                ap_uint<256> b0 = 0;
                b0.range(1, 0) = 3;
                b0.range(11, 2) = d.range(113, 104);
                b0.range(16, 12) = d.range(118, 114);
                b0.range(48, 17) = d.range(103, 72);
                b0.range(51, 49) = d.range(6, 4);
                b0[52] = d[7];
                b0.range(84, 53) = d.range(39, 8);
                b0.range(116, 85) = d.range(71, 40);
                ms0 = b0; ms1 = mb1; ms_v = true;
                mn = 0; mb1 = 0;
                if (!m.last) c_err_m++;
            }
        }
    }
    n_rec = c_rec; n_eos = c_eos; n_meas = c_meas; err = c_err_r + c_err_m; n_exp = c_exp;
}
