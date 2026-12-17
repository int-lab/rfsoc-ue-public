// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_descr.cpp: PDSCH decoder: LLR input buffer and descrambling.
// du_descr (from the author's O-DU): LLR intake, input FIFO and descrambling. Free-running tick function (ap_ctrl_none, II 1), d8_clk.
//  * The equaliser sends a slot's PUSCH bodies one after another (job-major), so the RING-beat input buffer is a plain
//    FIFO and the descrambler needs one state. Headers and trailers go to du_pusch_dec_ctl (ev_out); the header of an
//    accepted job (rej 0, G > 0) also queues {ceil(G/16) beats, c_init, TID} for the writer's order check and the
//    reader. A body beat whose TID is not the TID of the job whose body is due counts in n_ilv (must stay 0: the
//    beats are stored in arrival order, so an interleaved slot would decode wrongly and fail CRC).
//  * Write side: one llr_in beat per tick through a 1-beat hold register (never blocks on the input); a beat enters
//    the FIFO while it has room (else held: back-pressure through the external FIFO's prog_full to the equaliser). A trailer that
//    comes before its job's last body beat (count_err) makes the writer pad the job with zero beats.
//  * Read side: one beat per tick, a beat becomes readable 3 ticks after its write (commit delay line: keeps the BRAM
//    read-after-write hazard out of the RTL); Gold descrambling, 16 sequence bits per tick, c_init = (rnti << 15) +
//    N_ID, the state at n = 1600 from the X2J rows (tables in d9_tables.h); LLR * (1 - 2c) with OAI's int16 wrap; TLAST on the
//    job's last beat.
#include "../common/d9.h"
#include "../common/d9_tables.h"

#define QN 16
static inline ap_uint<31> gold_x2_1600(ap_uint<31> ci) {
#pragma HLS INLINE
    ap_uint<31> s = 0;
    for (int k = 0; k < 31; k++) {
#pragma HLS UNROLL
        s[k] = (ci & ap_uint<31>(D9_X2J[k])).xor_reduce();
    }
    return s;
}

void du_descr(hls::stream<llr_t> &llr_in, hls::stream<ev_t> &ev_out, hls::stream<w256_t> &body_out,
              ap_uint<1> body_afull, ap_uint<1> ev_afull, ap_uint<1> &llr_hold, ap_uint<32> clr_seq,
              ap_uint<32> &n_hdr, ap_uint<32> &n_beats, ap_uint<32> &ring_hw, ap_uint<32> &fmt_err,
              ap_uint<32> &cnt_err, ap_uint<32> &n_ilv)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=llr_in
#pragma HLS INTERFACE mode=axis port=ev_out
#pragma HLS INTERFACE mode=axis port=body_out
#pragma HLS INTERFACE mode=ap_none port=body_afull
#pragma HLS INTERFACE mode=ap_none port=ev_afull
#pragma HLS INTERFACE mode=ap_none port=llr_hold
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_hdr bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_beats bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ring_hw bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fmt_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cnt_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_ilv bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
    static ap_uint<256> ring[RING];
#pragma HLS BIND_STORAGE variable = ring type = ram_s2p impl = bram latency = 2   // the BRAM's output register (was 1: 4 cascaded RAMB36 -> lane logic -> body_out)
#pragma HLS DEPENDENCE variable = ring inter false
    // job queues (header order): the writer's (TID, beats) and the reader's (beats, c_init)
    static ap_uint<3> wq_tid[QN];
    static ap_uint<15> wq_nb[QN], rq_nb[QN];
    static ap_uint<31> rq_ci[QN];
    static ap_uint<4> wq_h = 0, wq_t = 0, rq_h = 0, rq_t = 0;
    static ap_uint<5> wq_n = 0, rq_n = 0;
    // FIFO pointers and counters
    static ap_uint<14> wp = 0, rp = 0;
    static ap_uint<15> used = 0;       // beats written, not yet read
    static ap_uint<15> avail = 0;      // beats committed (written >= 3 ticks ago), not yet read
    static bool cd[3] = {false, false, false};
#pragma HLS ARRAY_PARTITION variable = cd complete
    // writer state
    static ap_uint<15> wrem = 0;       // beats still due for the job being written
    static ap_uint<3> wtid = 0;
    static bool wact = false, wpad = false;
    // hold register
    static llr_t hold;
    static bool hv = false;
    // reader
    static ap_uint<15> rc = 0, rnb = 0;
    static bool ract = false, rinit = false;
    static ap_uint<31> s1 = 0, s2 = 0;
    // counters
    static ap_uint<32> c_hdr = 0, c_beats = 0, c_hw = 0, c_fmt = 0, c_cnt = 0, c_ilv = 0, last_clr = 0;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_hdr = 0; c_beats = 0; c_hw = 0; c_fmt = 0; c_cnt = 0; c_ilv = 0; }

    // ---------------------------------------------------------------- commit delay line
    const bool commit = cd[2];
    cd[2] = cd[1]; cd[1] = cd[0]; cd[0] = false;

    // ---------------------------------------------------------------- read side
    bool rd = false;
    bool rq_pop = false;
    if (!ract) {
        if (rq_n != 0) {
            rnb = rq_nb[rq_h];
            s1 = D9_X1_1600;
            s2 = gold_x2_1600(rq_ci[rq_h]);
            rc = 0;
            ract = true;
            rq_pop = true;
        }
    } else if (avail != 0 && !body_afull) {
        ap_uint<256> w = ring[rp];
        w256_t o;
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            ap_int<16> x = w.range(16 * t + 15, 16 * t);
            ap_int<16> y = (s1[t] ^ s2[t]) ? ap_int<16>(-x) : x;   // int16 wrap: -(-32768) = -32768
            o.data.range(16 * t + 15, 16 * t) = y;
        }
        ap_uint<16> n1, n2;
        for (int k = 0; k < 16; k++) {
#pragma HLS UNROLL
            n1[k] = s1[k + 3] ^ s1[k];
            n2[k] = s2[k + 3] ^ s2[k + 2] ^ s2[k + 1] ^ s2[k];
        }
        s1 = (s1 >> 16) | (ap_uint<31>(n1) << 15);
        s2 = (s2 >> 16) | (ap_uint<31>(n2) << 15);
        o.keep = -1; o.strb = -1;
        const bool lastb = rc == rnb - 1;
        o.last = lastb;
        body_out.write(o);
        c_beats++;
        rp = rp == RING - 1 ? ap_uint<14>(0) : ap_uint<14>(rp + 1);
        rd = true;
        if (lastb) ract = false; else rc++;
    }

    // ---------------------------------------------------------------- write side
    if (!hv && !wpad) hv = llr_in.read_nb(hold);
    bool wr = false, wq_pop = false, wq_push = false, rq_push = false;
    ap_uint<256> wdat = 0;
    if (wpad) {                                                 // zero beats for a short body
        if (used < RING) { wr = true; wdat = 0; if (wrem == 1) { wpad = false; wact = false; } wrem--; }
    } else if (hv) {
        const ap_uint<256> d = hold.data;
        if (hold.user == 1) {                                   // header
            const ap_uint<4> rej = d.range(123, 120);
            const ap_uint<24> G = d.range(115, 92);
            const bool body = rej == 0 && G != 0;
            if (d.range(15, 0) != H_TAG) { c_fmt++; hv = false; }
            else if (!ev_afull && (!body || (wq_n < QN && rq_n < QN))) {
                ev_t e; e.data = d; e.user = 1; e.keep = -1; e.strb = -1; e.last = 0;
                ev_out.write(e);
                c_hdr++;
                if (body) {
                    const ap_uint<15> nb = (G + 15) >> 4;
                    wq_tid[wq_t] = hold.id; wq_nb[wq_t] = nb; wq_push = true;
                    rq_nb[rq_t] = nb;
                    rq_ci[rq_t] = (ap_uint<31>(ap_uint<16>(d.range(79, 64))) << 15) + ap_uint<31>(ap_uint<16>(d.range(143, 128)));
                    rq_push = true;
                }
                hv = false;
            }
        } else if (hold.user == 0) {                            // body beat
            if (!wact && wq_n == 0) { c_fmt++; hv = false; }   // no job due
            else if (!wact) {                                   // the next job's body starts
                wrem = wq_nb[wq_h]; wtid = wq_tid[wq_h]; wact = true; wq_pop = true;
            } else if (used < RING) {
                if (hold.id != wtid) c_ilv++;                   // the rule "one body after another" is violated: bodies interleave
                wr = true; wdat = d;
                if (wrem == 1) wact = false;
                wrem--;
                hv = false;
            }
        } else if (hold.user == 2) {                            // trailer
            if (d.range(15, 0) != T_TAG) { c_fmt++; hv = false; }
            else if (wact && ap_uint<3>(hold.id) == wtid) { c_cnt++; wpad = true; }   // short body: pad, then pass it
            else if (!wact && wq_n != 0 && wq_tid[wq_h] == ap_uint<3>(hold.id)) {        // no body beat at all
                c_cnt++; wrem = wq_nb[wq_h]; wtid = hold.id; wact = true; wq_pop = true; wpad = true;
            }
            else if (!ev_afull) {
                ev_t ev; ev.data = d; ev.user = 2; ev.keep = -1; ev.strb = -1; ev.last = 1;
                ev_out.write(ev);
                hv = false;
            }
        } else { c_fmt++; hv = false; }
    }
    if (wr) {
        ring[wp] = wdat;
        wp = wp == RING - 1 ? ap_uint<14>(0) : ap_uint<14>(wp + 1);
        cd[0] = true;
    }
    // queue / counter bookkeeping (one push and one pop per queue per tick)
    if (wq_push) wq_t++;
    if (wq_pop) wq_h++;
    wq_n = wq_n + (wq_push ? 1 : 0) - (wq_pop ? 1 : 0);
    if (rq_push) rq_t++;
    if (rq_pop) rq_h++;
    rq_n = rq_n + (rq_push ? 1 : 0) - (rq_pop ? 1 : 0);
    used = used + (wr ? 1 : 0) - (rd ? 1 : 0);
    avail = avail + (commit ? 1 : 0) - (rd ? 1 : 0);
    if (used > c_hw) c_hw = used;
    llr_hold = hv;
    n_hdr = c_hdr; n_beats = c_beats; ring_hw = c_hw; fmt_err = c_fmt; cnt_err = c_cnt; n_ilv = c_ilv;
}
