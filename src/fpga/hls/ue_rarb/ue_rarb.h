// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_rarb.h: Read-port arbiter: interface and rules.
// In plain words. The RE ring is UltraRAM with two ports: ue_rering writes on one, so ONE read port is left. Three
// readers may want it: ue_pdsch_rd, ue_meas (client M, the MEAS jobs come straight from the job demultiplexer) and,
// optionally, a CORESET reader of (client C). Two of them (ue_pdsch_rd, ue_meas) read the memory through an
// `ap_memory` port with a fixed latency of 2 and no way to pause: a read they issue must be answered two clocks
// later. So the port cannot be shared clock by clock; it is lent to one reader for one whole job. This block
//   - takes the requests (P, C: a request word + sequence number; M: one 128-bit MEAS job word from a FIFO),
//   - decides each with the ring rule (WAIT / GO / LATE / LOST, ue_ringchk.h),
//   - answers LATE and LOST at once (P / C: answer word; M: a 64-bit MEAS_LOST record word for the host),
//   - lends the port to one GO job at a time, priority C > M > P (mode 1: P > M > C, for tests),
//   - sets the read-address mux of the block design (`sel`, `base` = bank x 45 864) and `rd_busy` (ue_rering counts a
//     bank taken while it is lent: ovw_busy, must stay 0) for the whole job,
//   - takes the port back when the owner's done counter moves (P: ue_pdsch_rd's ap_done count; M: ue_meas's; C: the
//     CORESET reader's), and only then lends it again.
// The data path (18-bit address mux + bank base, ce, the read data to all readers) is wiring in the block design,
// driven by `sel` / `base`, which change only between jobs (no read in flight).
//
// the rule runs in a 3-stage pipeline (inputs registered -> per-bank compares -> verdicts); the grant uses the
// registered verdicts, and only while the inputs they came from (tags, wr_bank, both request words, the held MEAS
// job, the guards) have not changed for those clocks (a snapshot compare). It comes 3 clocks after a request or a tag
// change instead of 0 (tags change once per completed symbol, about every 8 800 clocks). The time-out fires after tmo
// + 1 clocks instead of tmo.
//
// Two new wire inputs (d8_clk, ap_none): grid_v (u9_slotx: the ALIGNed grid exists) and replay_mode (ue_jobdmx: the
// ring takes RE_REPLAY packets). Both inputs are part of the snapshot (a verdict is used only when they were
// unchanged for its 3 clocks, like the tags).
//
// p_req = {need [28:15], frame [14:5], slot [4:0]}; answer p_gnt = {bank [3:2], verdict [1:0]} valid when p_gnt_seq =
//   p_req_seq
//   p_done_seq            ue_pdsch_rd's done count (8 bit, wraps)
//   c_req_seq, c_req, c_gnt_seq, c_gnt, c_done_seq   client C, the same
//   m_job                 MEAS jobs m_go, m_bank, m_go_seq   the MEAS job to start (ue_meas jobw) and its bank; a new
//   job when m_go_seq changes
//   m_done_seq            ue_meas's done count
//   m_lost, m_lost_seq    MEAS_LOST record word for the host when a MEAS job is LATE / LOST:
//                         [7:0] 0xC3, [9:8] kind, [19:10] frame, [24:20] slot, [26:25] verdict (2 late, 3 lost),
//                         [27] time-out, [63:32] 0
//   sel                   0 none, 1 P, 2 M, 3 C (the address mux select);  base  bank x 45 864;  rd_busy one-hot bank
//   AXI-Lite: g_p, g_m, g_c (guard symbols per client), tmo (clocks a request may WAIT, 0 = no limit), mode, clr_seq,
//             counters n_go[3], n_late[3], n_lost[3], n_tmo, wmax[3] (longest clocks a GO job waited for the port)
#ifndef UE_RARB_H
#define UE_RARB_H
#include <ap_int.h>
#include <hls_stream.h>
#include "../common/ue_ringchk.h"

typedef ap_uint<128> ra_mjob_t;
#define RA_SNAP_W 170              // the rule's external inputs: 3 tags, wr_bank, p_req, c_req, 3 guards, grid_v, replay_mode
#define UE_RARB_V12 1
#define RA_LOST_TAG 0xC3

struct ra_in {
    ap_uint<32> tag[RB_NBANK];
    ap_uint<2> wb;
    ap_uint<8> p_req_seq, p_done_seq, c_req_seq, c_done_seq, m_done_seq;
    ap_uint<29> p_req, c_req;
    ap_uint<4> g_p, g_m, g_c;
    ap_uint<32> tmo;
    ap_uint<2> mode;
    ap_uint<32> clr_seq;
    ap_uint<1> grid_v, rmode;      // grid valid (u9_slotx), replay_mode (ue_jobdmx)
};
struct ra_out {
    ap_uint<8> p_gnt_seq, c_gnt_seq, m_go_seq, m_lost_seq;
    ap_uint<4> p_gnt, c_gnt;
    ra_mjob_t m_go;
    ap_uint<2> m_bank;
    ap_uint<64> m_lost;
    ap_uint<2> sel;
    ap_uint<18> base;
    ap_uint<3> rd_busy;
    ap_uint<32> n_go[3], n_late[3], n_lost[3], n_tmo, wmax[3];   // index 0 P, 1 M, 2 C
};

// the symbols a MEAS job reads (a superset): NZP CSI-RS l0 .. l0 + max(l_bar - l0) + l'; CSI-IM its 4 symbols. In two
// steps (ue_rarb registers between them, timing): _a = kind, the CSI-IM mask, the NZP range l0 .. l1
// _b = the mask.
static inline void ra_meas_need_a(ra_mjob_t w, bool &im, ap_uint<14> &imask, ap_uint<4> &l0, ap_uint<5> &l1) {
#pragma HLS INLINE
    im = w(1, 0) == 2;
    // CSI-IM: bit p set if one of the 4 symbols is p (parallel compares, not 4 chained bit writes)
    const ap_uint<4> q0 = w(64, 61), q1 = w(68, 65), q2 = w(72, 69), q3 = w(76, 73);
    for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
        imask[l] = (q0 == l) | (q1 == l) | (q2 == l) | (q3 == l);
    }
    l0 = w(113, 110);
    const ap_uint<2> o0 = w(81, 80), o1 = w(83, 82), o2 = w(85, 84), o3 = w(87, 86);
    const ap_uint<2> m01 = o0 > o1 ? o0 : o1, m23 = o2 > o3 ? o2 : o3;
    const ap_uint<2> mo = m01 > m23 ? m01 : m23;             // max of the four l_bar - l0 offsets (a tree)
    l1 = ap_uint<5>(l0) + mo + ap_uint<5>(w(63, 62));
}
static inline ap_uint<14> ra_meas_need_b(bool im, ap_uint<14> imask, ap_uint<4> l0, ap_uint<5> l1) {
#pragma HLS INLINE
    ap_uint<14> n = 0;
    for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
        n[l] = (l >= l0) & (l <= l1);              // unconditional bit writes (a conditional one chains 14 selects)
    }
    return im ? imask : n;
}
static inline ap_uint<14> ra_meas_need(ra_mjob_t w) {
#pragma HLS INLINE
    bool im;
    ap_uint<14> imask;
    ap_uint<4> l0;
    ap_uint<5> l1;
    ra_meas_need_a(w, im, imask, l0, l1);
    return ra_meas_need_b(im, imask, l0, l1);
}

void ra_tick(const ra_in &i, hls::stream<ra_mjob_t> &m_job, bool m_avail, ra_out &o);

// free-running core (the block-design form)
void ue_rarb(ap_uint<32> tag0, ap_uint<32> tag1, ap_uint<32> tag2, ap_uint<2> wr_bank, ap_uint<1> grid_v,
             ap_uint<1> replay_mode, ap_uint<8> p_req_seq, ap_uint<29> p_req, ap_uint<8> p_done_seq, ap_uint<8> &p_gnt_seq, ap_uint<4> &p_gnt,
             ap_uint<8> c_req_seq, ap_uint<29> c_req, ap_uint<8> c_done_seq, ap_uint<8> &c_gnt_seq, ap_uint<4> &c_gnt,
             hls::stream<ra_mjob_t> &m_job, ap_uint<8> m_done_seq, ra_mjob_t &m_go, ap_uint<2> &m_bank,
             ap_uint<8> &m_go_seq, ap_uint<64> &m_lost, ap_uint<8> &m_lost_seq,
             ap_uint<2> &sel, ap_uint<18> &base, ap_uint<3> &rd_busy,
             ap_uint<4> g_p, ap_uint<4> g_m, ap_uint<4> g_c, ap_uint<32> tmo, ap_uint<2> mode, ap_uint<32> clr_seq,
             ap_uint<32> &n_go_p, ap_uint<32> &n_go_m, ap_uint<32> &n_go_c, ap_uint<32> &n_late_p,
             ap_uint<32> &n_late_m, ap_uint<32> &n_late_c, ap_uint<32> &n_lost_p, ap_uint<32> &n_lost_m,
             ap_uint<32> &n_lost_c, ap_uint<32> &n_tmo, ap_uint<32> &wmax_p, ap_uint<32> &wmax_m, ap_uint<32> &wmax_c);

// trace form for C/RTL co-simulation: the same tick body, run for n_tick clocks; per entry of t_in: {inputs
// [RA_TIN_W-1:32], repeat count [31:0]}; every clock whose outputs differ from the clock before writes {tick [31:0],
// outputs} to t_out.
#define RA_TIN_W 384
#define RA_TOUT_W 512
typedef ap_uint<RA_TIN_W> ra_tin_t;
typedef ap_uint<RA_TOUT_W> ra_tout_t;
void ue_rarb_tr(hls::stream<ra_tin_t> &t_in, hls::stream<ra_mjob_t> &m_job, hls::stream<ra_tout_t> &t_out,
                ap_uint<32> n_tick, ap_uint<32> &n_out);
// packing shared by the trace top and the benches
static inline ra_tin_t ra_pack_in(const ra_in &i, bool m_avail, ap_uint<32> rep) {
    ra_tin_t x = 0;
    x(31, 0) = rep;
    x(63, 32) = i.tag[0]; x(95, 64) = i.tag[1]; x(127, 96) = i.tag[2]; x(129, 128) = i.wb;
    x(137, 130) = i.p_req_seq; x(145, 138) = i.p_done_seq; x(153, 146) = i.c_req_seq; x(161, 154) = i.c_done_seq;
    x(169, 162) = i.m_done_seq; x(198, 170) = i.p_req; x(227, 199) = i.c_req;
    x(231, 228) = i.g_p; x(235, 232) = i.g_m; x(239, 236) = i.g_c; x(271, 240) = i.tmo; x(273, 272) = i.mode;
    x(305, 274) = i.clr_seq; x[306] = m_avail; x[307] = i.grid_v; x[308] = i.rmode;
    return x;
}
static inline void ra_unpack_in(const ra_tin_t &x, ra_in &i, bool &m_avail, ap_uint<32> &rep) {
#pragma HLS INLINE
    rep = x(31, 0);
    i.tag[0] = x(63, 32); i.tag[1] = x(95, 64); i.tag[2] = x(127, 96); i.wb = x(129, 128);
    i.p_req_seq = x(137, 130); i.p_done_seq = x(145, 138); i.c_req_seq = x(153, 146); i.c_done_seq = x(161, 154);
    i.m_done_seq = x(169, 162); i.p_req = x(198, 170); i.c_req = x(227, 199);
    i.g_p = x(231, 228); i.g_m = x(235, 232); i.g_c = x(239, 236); i.tmo = x(271, 240); i.mode = x(273, 272);
    i.clr_seq = x(305, 274); m_avail = x[306]; i.grid_v = x[307]; i.rmode = x[308];
}
// outputs without the counters and wmax (they go in a second word only at the end: see ue_rarb_tr)
static inline ra_tout_t ra_pack_out(const ra_out &o) {
#pragma HLS INLINE
    ra_tout_t x = 0;
    x(7, 0) = o.p_gnt_seq; x(15, 8) = o.c_gnt_seq; x(23, 16) = o.m_go_seq; x(31, 24) = o.m_lost_seq;
    x(35, 32) = o.p_gnt; x(39, 36) = o.c_gnt; x(167, 40) = o.m_go; x(169, 168) = o.m_bank; x(233, 170) = o.m_lost;
    x(235, 234) = o.sel; x(253, 236) = o.base; x(256, 254) = o.rd_busy;
    return x;
}
static inline ra_tout_t ra_pack_cnt(const ra_out &o) {
#pragma HLS INLINE
    ra_tout_t x = 0;
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        x(32 * k + 31, 32 * k) = o.n_go[k];
        x(32 * k + 127, 32 * k + 96) = o.n_late[k];
        x(32 * k + 223, 32 * k + 192) = o.n_lost[k];
        x(32 * k + 351, 32 * k + 320) = o.wmax[k];
    }
    x(319, 288) = o.n_tmo;
    return x;
}
#endif
