// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdisp.h: PDSCH job dispatcher: interface and rules.
// The read port: ue_rarb.
//
// In plain words. The host sends one PDSCH job per scheduled PDSCH. OAI only does K0 = 0, so the job may arrive while
// its slot's REs are still coming in, or after they already left the ring. This block takes the jobs one by one, in
// arrival order
//   1. a job the host's compiler already rejected (descriptor rej [188:185] != 0) goes straight on (no ring read);
//   2. otherwise it asks the ring arbiter (ue_rarb, client P) for the job's slot and symbols, but only when front
//      (ue_pdsch_rd -> ue_chest -> ue_pdsch_eq) is idle, so a granted read starts at once (the guard counts on it)
//   3. The answer GO gives the ring bank: the job goes to the front with that bank; A rejected job still goes to the
//      front: the cores do no work and the back end writes the NACK record (reason 1, the code), as part 2 built and
//      tested it, so the host gets one record per job in every case
//   4. The 4 back-end words go to ue_pdsch_dec_ctl's job stream in the same order. "Now" is the ring's position
// (ue_ringchk.h), so in replay mode (REs from RE_REPLAY packets) every verdict follows the replayed time: the replay
// clock of needs no counter of its own.
//
// Ports of the free-running core (ap_ctrl_none, II = 1, one call = one d8_clk clock):
//   job_in        axis 64 bit, 14 beats per job (front descriptor words 0..9, then back words 0..3), TLAST on beat 13
//   p_req_seq, p_req (out) / p_gnt_seq, p_gnt (in)   the request to ue_rarb (formats in ue_rarb.h) f_jobw, f_bank,
//   f_seq (out)   the job for front cores (jobw = the descriptor with rej patched, bank of the ring for the
//   read-address base); a new job when f_seq changes
//   f_done_seq (in)   count of jobs the front finished (all three cores)
//   b_out         axis 64 bit: the 4 back words of each job, TLAST on the 4th
//   AXI-Lite: en (0: jobs are dropped and counted), clr_seq; counters n_jobs, n_go, n_late (= late_cfg), n_lost
//             (= ring_lost), n_hostrej, n_drop, n_err (a job of the wrong length)
#ifndef UE_PDISP_H
#define UE_PDISP_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#include "../common/ue_ringchk.h"

typedef ap_axiu<64, 0, 0, 0> pd_beat_t;
#define PD_NFW 10                    // front descriptor words
#define PD_NBW 4                     // back job words
#define PD_REJ_LATE 1                // part 2 code 1: late_cfg
#define PD_REJ_LOST 8                // ring_lost (a needed symbol of the slot never complete)

struct pd_in {
    ap_uint<8> p_gnt_seq, f_done_seq;
    ap_uint<4> p_gnt;
    ap_uint<1> en;
    ap_uint<32> clr_seq;
};
struct pd_out {
    ap_uint<8> p_req_seq, f_seq;
    ap_uint<29> p_req;
    ap_uint<640> f_jobw;
    ap_uint<2> f_bank;
    ap_uint<32> n_jobs, n_go, n_late, n_lost, n_hostrej, n_drop, n_err;
};

// the symbols a PDSCH job reads: start_sym .. start_sym + n_sym - 1 (descriptor [140:137], [144:141])
static inline ap_uint<14> pd_need(const ap_uint<640> &w) {
#pragma HLS INLINE
    const ap_uint<4> s0 = w(140, 137), ns = w(144, 141);
    const ap_uint<5> s1 = ap_uint<5>(s0) + ns;
    ap_uint<14> n = 0;
    for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
        if (l >= s0 && l < s1) n[l] = 1;
    }
    return n;
}

void pd_tick(const pd_in &i, hls::stream<pd_beat_t> &job_in, bool j_avail, hls::stream<pd_beat_t> &b_out,
             pd_out &o);

void ue_pdisp(hls::stream<pd_beat_t> &job_in, ap_uint<8> p_gnt_seq, ap_uint<4> p_gnt, ap_uint<8> &p_req_seq,
              ap_uint<29> &p_req, ap_uint<640> &f_jobw, ap_uint<2> &f_bank, ap_uint<8> &f_seq, ap_uint<8> f_done_seq,
              hls::stream<pd_beat_t> &b_out, ap_uint<1> en, ap_uint<32> clr_seq, ap_uint<32> &n_jobs,
              ap_uint<32> &n_go, ap_uint<32> &n_late, ap_uint<32> &n_lost, ap_uint<32> &n_hostrej,
              ap_uint<32> &n_drop, ap_uint<32> &n_err);

// trace form for C/RTL co-simulation (as ue_rarb_tr): t_in entries {inputs, repeat [31:0]}; job beats come from job_in
// only in clocks whose entry has j_avail; t_out gets {tick [31:0] at the top, outputs} at every change, then counters.
#define PD_TIN_W 128
#define PD_TOUT_W 768
typedef ap_uint<PD_TIN_W> pd_tin_t;
typedef ap_uint<PD_TOUT_W> pd_tout_t;
void ue_pdisp_tr(hls::stream<pd_tin_t> &t_in, hls::stream<pd_beat_t> &job_in, hls::stream<pd_beat_t> &b_out,
                 hls::stream<pd_tout_t> &t_out, ap_uint<32> n_tick, ap_uint<32> &n_out);
static inline pd_tin_t pd_pack_in(const pd_in &i, bool j_avail, ap_uint<32> rep) {
    pd_tin_t x = 0;
    x(31, 0) = rep; x(39, 32) = i.p_gnt_seq; x(47, 40) = i.f_done_seq; x(51, 48) = i.p_gnt; x[52] = i.en;
    x(84, 53) = i.clr_seq; x[85] = j_avail;
    return x;
}
static inline void pd_unpack_in(const pd_tin_t &x, pd_in &i, bool &j_avail, ap_uint<32> &rep) {
#pragma HLS INLINE
    rep = x(31, 0); i.p_gnt_seq = x(39, 32); i.f_done_seq = x(47, 40); i.p_gnt = x(51, 48); i.en = x[52];
    i.clr_seq = x(84, 53); j_avail = x[85];
}
static inline pd_tout_t pd_pack_out(const pd_out &o) {
#pragma HLS INLINE
    pd_tout_t x = 0;
    x(7, 0) = o.p_req_seq; x(15, 8) = o.f_seq; x(44, 16) = o.p_req; x(46, 45) = o.f_bank; x(686, 47) = o.f_jobw;
    return x;
}
static inline pd_tout_t pd_pack_cnt(const pd_out &o) {
#pragma HLS INLINE
    pd_tout_t x = 0;
    x(31, 0) = o.n_jobs; x(63, 32) = o.n_go; x(95, 64) = o.n_late; x(127, 96) = o.n_lost; x(159, 128) = o.n_hostrej;
    x(191, 160) = o.n_drop; x(223, 192) = o.n_err;
    return x;
}
#endif
