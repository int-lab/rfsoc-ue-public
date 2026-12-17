// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdisp.cpp: Starts PDSCH jobs on the front end in order, within their deadline.
// Only the collecting states are re-armed (S_COL / S_SKIP -> S_COL, cnt 0): a reset in S_BACK must still finish the
// job's 4 back words into bjob_fifo, which is on the system reset, and S_HAVE / S_REQ hold a whole job whose request
// u9_fstart / ue_rarb (not reset) still answer. Mechanism: one flag with a RESET pragma (ap_rst_n sets it to its
// initial value false); the first tick after a reset sees it false. No effect in C simulation (it is false only in
// the first tick, where st = S_COL and cnt = 0 anyway)
#include "ue_pdisp.h"

static inline ap_uint<32> pd_inc(ap_uint<32> v) {
#pragma HLS INLINE
    return v == 0xFFFFFFFF ? v : ap_uint<32>(v + 1);
}

void pd_tick(const pd_in &i, hls::stream<pd_beat_t> &job_in, bool j_avail, hls::stream<pd_beat_t> &b_out,
             pd_out &o) {
#pragma HLS INLINE
    enum { S_COL = 0, S_HAVE = 1, S_REQ = 2, S_BACK = 3, S_SKIP = 4 };
    static ap_uint<3> st = S_COL;
    static ap_uint<64> w[PD_NFW + PD_NBW];
#pragma HLS ARRAY_PARTITION variable = w complete
    static ap_uint<4> cnt = 0;                  // beats collected / back words sent
    static ap_uint<8> rq = 0, fs = 0;           // request and front job numbers
    static ap_uint<29> rq_w = 0;
    static ap_uint<640> fj = 0;
    static ap_uint<2> fb = 0;
    static ap_uint<32> c_jobs = 0, c_go = 0, c_late = 0, c_lost = 0, c_hrej = 0, c_drop = 0, c_err = 0, clr_prev = 0;
    static ap_uint<1> clr_r = 0;
    static bool armed = false;                  // false after a reset (power-on or stage reset)
#pragma HLS RESET variable=armed
    const bool rearm = !armed;                  // the first tick after a reset: S_COL starts at beat 0, S_SKIP ends
    armed = true;

    if (clr_r) { c_jobs = 0; c_go = 0; c_late = 0; c_lost = 0; c_hrej = 0; c_drop = 0; c_err = 0; }
    clr_r = i.clr_seq != clr_prev;
    clr_prev = i.clr_seq;

    ap_uint<640> fw = 0;
    for (int k = 0; k < PD_NFW; k++) {
#pragma HLS UNROLL
        fw(64 * k + 63, 64 * k) = w[k];
    }
    const bool front_idle = i.f_done_seq == fs;

    switch (st) {
    case S_COL: {   // collect the 14 beats of a job
        const ap_uint<4> c0 = rearm ? ap_uint<4>(0) : cnt;
        pd_beat_t b;
        if (j_avail && job_in.read_nb(b)) {
            w[c0] = b.data;
            if (b.last) {
                if (c0 == PD_NFW + PD_NBW - 1) { st = S_HAVE; c_jobs = pd_inc(c_jobs); }
                else c_err = pd_inc(c_err);
                cnt = 0;
            } else if (c0 == PD_NFW + PD_NBW - 1) { c_err = pd_inc(c_err); cnt = 0; st = S_SKIP; }
            else cnt = c0 + 1;
        } else cnt = c0;
        break;
    }
    case S_SKIP: {  // a job longer than 14 beats: drop the rest up to its TLAST
        pd_beat_t b;
        if (rearm) st = S_COL;
        else if (j_avail && job_in.read_nb(b) && b.last) st = S_COL;
        break;
    }
    case S_HAVE:    // decide: dropped (en 0), host reject (straight on), or ask the ring
        if (!i.en) { c_drop = pd_inc(c_drop); st = S_COL; }
        else if (fw(188, 185) != 0) {
            if (front_idle) { fj = fw; fb = 0; fs++; c_hrej = pd_inc(c_hrej); st = S_BACK; }
        }
        else if (front_idle) {
            rq_w = (pd_need(fw), ap_uint<15>((fw(9, 0), fw(14, 10))));
            rq++;
            st = S_REQ;
        }
        break;
    case S_REQ:     // the arbiter's answer; the front is idle (checked before the request)
        if (i.p_gnt_seq == rq && front_idle) {
            const ap_uint<2> v = i.p_gnt(1, 0);
            ap_uint<640> j = fw;
            if (v == RV_GO) { fb = i.p_gnt(3, 2); c_go = pd_inc(c_go); }
            else {
                j(188, 185) = v == RV_LATE ? PD_REJ_LATE : PD_REJ_LOST;
                fb = 0;
                if (v == RV_LATE) c_late = pd_inc(c_late); else c_lost = pd_inc(c_lost);
            }
            fj = j; fs++; st = S_BACK;
        }
        break;
    default: {      // S_BACK: the 4 back words, one per clock (held while b_out is full)
        pd_beat_t b;
        b.data = w[PD_NFW + cnt(1, 0)]; b.keep = -1; b.strb = -1; b.last = cnt == PD_NBW - 1;
        if (b_out.write_nb(b)) {
            if (cnt == PD_NBW - 1) { cnt = 0; st = S_COL; } else cnt++;
        }
        break;
    }
    }

    o.p_req_seq = rq; o.p_req = rq_w; o.f_jobw = fj; o.f_bank = fb; o.f_seq = fs;
    o.n_jobs = c_jobs; o.n_go = c_go; o.n_late = c_late; o.n_lost = c_lost; o.n_hostrej = c_hrej; o.n_drop = c_drop;
    o.n_err = c_err;
}

void ue_pdisp(hls::stream<pd_beat_t> &job_in, ap_uint<8> p_gnt_seq, ap_uint<4> p_gnt, ap_uint<8> &p_req_seq,
              ap_uint<29> &p_req, ap_uint<640> &f_jobw, ap_uint<2> &f_bank, ap_uint<8> &f_seq, ap_uint<8> f_done_seq,
              hls::stream<pd_beat_t> &b_out, ap_uint<1> en, ap_uint<32> clr_seq, ap_uint<32> &n_jobs,
              ap_uint<32> &n_go, ap_uint<32> &n_late, ap_uint<32> &n_lost, ap_uint<32> &n_hostrej,
              ap_uint<32> &n_drop, ap_uint<32> &n_err) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=job_in register_mode=off   // no register slice: a job is taken in the clock the C model takes it
#pragma HLS INTERFACE mode=axis port=b_out
#pragma HLS INTERFACE mode=ap_none port=p_gnt_seq
#pragma HLS INTERFACE mode=ap_none port=p_gnt
#pragma HLS INTERFACE mode=ap_none port=p_req_seq
#pragma HLS INTERFACE mode=ap_none port=p_req
#pragma HLS INTERFACE mode=ap_none port=f_jobw
#pragma HLS INTERFACE mode=ap_none port=f_bank
#pragma HLS INTERFACE mode=ap_none port=f_seq
#pragma HLS INTERFACE mode=ap_none port=f_done_seq
#pragma HLS INTERFACE mode=s_axilite port=en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_jobs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_go bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_late bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_lost bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_hostrej bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_err bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    pd_in i;
    i.p_gnt_seq = p_gnt_seq; i.p_gnt = p_gnt; i.f_done_seq = f_done_seq; i.en = en; i.clr_seq = clr_seq;
    pd_out o;
    pd_tick(i, job_in, true, b_out, o);
    p_req_seq = o.p_req_seq; p_req = o.p_req; f_jobw = o.f_jobw; f_bank = o.f_bank; f_seq = o.f_seq;
    n_jobs = o.n_jobs; n_go = o.n_go; n_late = o.n_late; n_lost = o.n_lost; n_hostrej = o.n_hostrej;
    n_drop = o.n_drop; n_err = o.n_err;
}

void ue_pdisp_tr(hls::stream<pd_tin_t> &t_in, hls::stream<pd_beat_t> &job_in, hls::stream<pd_beat_t> &b_out,
                 hls::stream<pd_tout_t> &t_out, ap_uint<32> n_tick, ap_uint<32> &n_out) {
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
#pragma HLS INTERFACE mode=axis port=t_in
#pragma HLS INTERFACE mode=axis port=job_in
#pragma HLS INTERFACE mode=axis port=b_out
#pragma HLS INTERFACE mode=axis port=t_out
#pragma HLS INTERFACE mode=ap_none port=n_tick
#pragma HLS INTERFACE mode=ap_vld port=n_out
    ap_uint<32> rem = 0, no = 0;
    pd_in i;
    bool j_av = false;
    pd_tout_t prev = 0;
    pd_out o;
TICK:
    for (ap_uint<32> t = 0; t < n_tick; t++) {
#pragma HLS PIPELINE II=1
        if (rem == 0) {
            const pd_tin_t x = t_in.read();
            ap_uint<32> rep;
            pd_unpack_in(x, i, j_av, rep);
            rem = rep;
        }
        rem--;
        pd_tick(i, job_in, j_av, b_out, o);
        pd_tout_t y = pd_pack_out(o);
        if (t == 0 || y != prev) {
            pd_tout_t z = y;
            z(767, 736) = t;
            t_out.write(z);
            no++;
        }
        prev = y;
    }
    t_out.write(pd_pack_cnt(o));
    n_out = no + 1;
}
