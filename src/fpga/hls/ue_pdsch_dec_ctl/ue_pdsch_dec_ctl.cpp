// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pdsch_dec_ctl.cpp: PDSCH decoder: control of one TB (HARQ contexts, code blocks, SD-FEC words, records).
// In plain words. This is the control of the PDSCH decoder. It takes the decoder job of a TB, waits for the LLR header of the same
// job from the equaliser, computes the LDPC parameters, sends the commands to the data path, and after the last code block it
// updates the HARQ context and writes the TB's record. It was derived from the author's gNB (O-DU) PUSCH decoder control.
// Rules of the UE
//   * HARQ context = index in the job (w0 [45:40]: HARQ process 0..31, broadcast 32). A job with index >= nctx is dropped.
//   * New data, or the broadcast context, arms "clear": the soft bits start from zero. Otherwise the round counts up.
//   * A TB whose context was armed again by a later job before it starts is not decoded: NACK with reason RJ_STALE.
//   * The DTX bits of the equaliser's trailer are ignored: the UE always decodes.
//   * A TB that passes the CRC but is all zero is a NACK, as in OAI.
//   * A header with a reject code gives a NACK with reason RJ_FRONT; a job whose header never came gets code 15.
//   * 1 layer: at most 38 code blocks; more layers are refused (RJ_SEG).
// Four state machines in one clock (program order = priority on shared state)
//   F  result of a TB + the job's trailer -> HARQ commit (bank flip, round) and the record
//   J  job intake: 4 words per job into a 32-entry ring
//   A  activation of the jobs of a slot when the frame clock reaches it, then a slot-open word to ue_pdsch_ind
//   H  headers and trailers in arrival order, matched by the job index; then the TB's parameters (segmentation, rate matching, the
//      used part of the soft buffer) with a serial divider and one command per code block (cbd). A header whose context still
//      has a TB in flight waits.
// Streams: dcmd, cbd and ocmd are written only in H; records go through one registered arbiter at the end of the clock.
// maxc_id: read-only register at 0xF0 = 0xD9C0_003F. Free-running (ap_ctrl_none), II 1, 245.76 MHz.
#include "../common/d9.h"
#include "../common/d9_tables.h"
#define RJ_FRONT 1
#define RJ_STALE 9

#define JQN 32
#define INF 16
#define TQN 16

static inline bool reached(ap_uint<16> now, ap_uint<16> tag) {
#pragma HLS INLINE
    // Both differences side by side and the borrow of the first selects (was compare -> select -> subtract
    // in a row, behind the forwarded ring counters); the same function for every (now, tag): tb/reached_check.cpp
    const ap_uint<17> d1 = ap_uint<17>(now) - ap_uint<17>(tag);              // bit 16 = borrow = now < tag
    const ap_uint<16> d2 = ap_uint<16>(ap_uint<16>(now + 20480) - tag);
    const ap_uint<16> d = d1[16] ? d2 : ap_uint<16>(d1.range(15, 0));
    return d < 10240;
}

// a small multiply as logic in the same tick (no pipelined DSP). Every value written to the divider's
// registers (dn, dd) is ready in the stage that reads them, so H_DIV's step and the states that test dq / dr read
// plain registers (before: dn was written two stages late and the step's result was forwarded into hs)
// H_MB writes dnm_m in its tick 1 and reads it in tick MB_GAP - 1. A write lands at most depth - 1 clocks after its
// tick starts and a read at the earliest when its tick starts, so MB_GAP - 2 >= depth makes the read see the write
// whatever stages HLS picks. Check the depth after every csynth.
#ifndef W8_MB_GAP
#define W8_MB_GAP 10   // (overridable only for the RTL negative control: with a gap below the depth the simulation fails)
#endif
static const int MB_GAP = W8_MB_GAP;
static inline ap_uint<28> mul0(ap_uint<16> a, ap_uint<10> b) {
#pragma HLS INLINE
    ap_uint<28> p = a * b;
#pragma HLS BIND_OP variable = p op = mul impl = fabric latency = 0
    return p;
}

// the lifting size and its SD-FEC field for index zi, as logic (AND-OR over the 51 constants)
static inline ap_uint<9> zc_lut(ap_uint<6> zi) {
#pragma HLS INLINE
    ap_uint<9> p = 0;
    for (int i = 0; i < 51; i++) {
#pragma HLS UNROLL
        p = p | ((zi == i) ? ap_uint<9>(D9_ZC[i]) : ap_uint<9>(0));
    }
    return p;
}
static inline ap_uint<6> zf_lut(ap_uint<6> zi) {
#pragma HLS INLINE
    ap_uint<6> p = 0;
    for (int i = 0; i < 51; i++) {
#pragma HLS UNROLL
        p = p | ((zi == i) ? ap_uint<6>(D9_ZF[i]) : ap_uint<6>(0));
    }
    return p;
}
// Kb * Zc for get_Kb's five values and the 51 lifting sizes, as logic (AND-OR over constants, no ROM, no multiplier)
static inline ap_uint<14> kbz_lut(ap_uint<3> k, ap_uint<6> zi) {
#pragma HLS INLINE
    static const unsigned char KBV[5] = {22, 10, 9, 8, 6};
    ap_uint<14> p = 0;
    for (int a = 0; a < 5; a++) {
#pragma HLS UNROLL
        for (int i = 0; i < 51; i++) {
#pragma HLS UNROLL
            const bool hit = (k == a) & (zi == i);
            p = p | (hit ? ap_uint<14>(KBV[a] * D9_ZC[i]) : ap_uint<14>(0));
        }
    }
    return p;
}

void ue_pdsch_dec_ctl(hls::stream<job_t> &job_in, hls::stream<ev_t> &ev_in, hls::stream<tbres_t> &tbres_in,
                      hls::stream<dcmd_t> &dcmd, hls::stream<cbd_t> &cbd, hls::stream<ocmd_t> &ocmd,
                      hls::stream<rec_t> &rec, ap_uint<1> dcmd_afull, ap_uint<1> cbd_afull, ap_uint<1> ocmd_afull,
                      ap_uint<1> rec_afull, ap_uint<16> now_slot, ap_uint<6> nctx, ap_uint<1> lbrm_bytes,
                      ap_uint<32> now_clk, ap_uint<32> clr_seq, ap_uint<32> &n_jobs,
                      ap_uint<32> &n_tb, ap_uint<32> &n_rej, ap_uint<32> &n_drop, ap_uint<32> &n_stale,
                      ap_uint<32> &n_wait, ap_uint<32> &n_rel, ap_uint<32> &st_dbg, ap_uint<32> &maxc_id,
                      ap_uint<32> &n_short)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=job_in
#pragma HLS INTERFACE mode=axis port=ev_in
#pragma HLS INTERFACE mode=axis port=tbres_in
#pragma HLS INTERFACE mode=axis port=dcmd
#pragma HLS INTERFACE mode=axis port=cbd
#pragma HLS INTERFACE mode=axis port=ocmd
#pragma HLS INTERFACE mode=axis port=rec
#pragma HLS INTERFACE mode=ap_none port=dcmd_afull
#pragma HLS INTERFACE mode=ap_none port=cbd_afull
#pragma HLS INTERFACE mode=ap_none port=ocmd_afull
#pragma HLS INTERFACE mode=ap_none port=rec_afull
#pragma HLS INTERFACE mode=ap_none port=now_slot
#pragma HLS INTERFACE mode=ap_none port=now_clk
#pragma HLS INTERFACE mode=s_axilite port=nctx bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lbrm_bytes bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_jobs bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_tb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_rej bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_stale bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_wait bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_rel bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=st_dbg bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=maxc_id bundle=ctrl offset=0xF0   // read-only constant
#pragma HLS INTERFACE mode=s_axilite port=n_short bundle=ctrl offset=0xA8   // old offsets kept
#pragma HLS PIPELINE II = 1 style = flp

    // ---------------- context table (OAI's gNB->ulsch[]): one packed word per context, in LUTRAM; only FSM A reads or
    // writes it (one read and one write per tick); 'active' is kept but nothing reads it
    static ap_uint<64> cxw[64];   // NCTX_MAX (48) used; 64 deep so the registered address needs no range check
#pragma HLS BIND_STORAGE variable = cxw type = ram_2p impl = lutram
// The table is written only when a word changed, from the register b1 (the word computed in the tick before),
// and a read takes the newest of b1, b2, b3 (the last three ticks' writes) before the memory's word. So the memory's
// own word is needed first by the read three ticks after the tick that writes it: safe while write stage - read stage
// <= 2 (csynth: read address iter 1, write iter 2; hls/dep_check.sh fails the synth otherwise, and rtlsim/ runs the
// RTL). Without the pragma II 1 is impossible (a memory read takes a stage), and a "dependent=true distance=3" is not
// needed for the proof: the check is on the generated stages.
#pragma HLS DEPENDENCE variable = cxw inter false
    // per (context, bank): geometry at the last clear {valid [0], BG2 [1], Zc [10:2], C [16:11]} and extents
    static ap_uint<17> geo[NCTX_MAX * 2];
#pragma HLS DEPENDENCE variable = geo inter false   // read bank in, write bank out (as ext)
    static ap_uint<15> ext[NCTX_MAX * 2 * MAXC];
    static ap_uint<15> x_old[MAXC], x_new[MAXC];   // this TB's extents (pass 1 -> pass 2: ext keeps one read + one write)
#pragma HLS BIND_STORAGE variable = ext type = ram_t2p impl = bram
#pragma HLS DEPENDENCE variable = ext inter false   // pass 1 reads the read bank and writes the write bank; a TB reads a bank only after the previous TB of the context committed
    // ---------------- job ring ------------------------------------------------------------------------------------
    static ap_uint<64> jw0[JQN], jw1[JQN], jw2[JQN], jw3[JQN];
    static ap_uint<6> jctx[JQN];     // context (63: dropped)
    static ap_uint<8> jgen[JQN];
    static ap_uint<16> jtg[JQN];     // slot tag frame * 20 + slot, computed when the job enters
// the arrays with more read sites than a memory has ports are registers. Without this the tool partitioned
// them by itself ("due to pipeline pragma", throughput-driven); The same partition is stated here (jw0, jw1, jtg;
// fw0-2, fxg, fpc); their BIND_STORAGE / DEPENDENCE lines below have no effect on registers.
#pragma HLS ARRAY_PARTITION variable = jw0 complete
#pragma HLS ARRAY_PARTITION variable = jw1 complete
#pragma HLS ARRAY_PARTITION variable = jtg complete
#pragma HLS BIND_STORAGE variable = jw0 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = jw1 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = jw2 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = jw3 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = jctx type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = jgen type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = jtg type = ram_1wnr impl = lutram
#pragma HLS DEPENDENCE variable = jw0 intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = jw0 inter false
#pragma HLS DEPENDENCE variable = jw1 intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = jw1 inter false
// (no intra false on jw2: its H_LD3 read moved one stage after J's write when the divider's inputs became
// same-tick logic; without the pragma the tool keeps the read in front of the write, as the C model has it)
#pragma HLS DEPENDENCE variable = jw2 inter false
// (no intra false on jw3: its H_LD3 read moved one stage after J's write when the divider's inputs became
// same-tick logic; without the pragma the tool keeps the read in front of the write, as the C model has it)
#pragma HLS DEPENDENCE variable = jw3 inter false
#pragma HLS DEPENDENCE variable = jtg intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = jtg inter false
// jctx / jgen: write (A_UPD) and read (H_LD3) are in the same stage (iter 2), so a read one tick after a
// write sees it. In the same tick the RTL reads the old word while the C model (A before H) reads the new one: H
// uses hcx / hgen only when h_dact says the entry was activated before H_LD3's tick (matched and older-job branch)
#pragma HLS DEPENDENCE variable = jctx intra false   // H reads entries A activated in earlier ticks (latched in H_LD)
#pragma HLS DEPENDENCE variable = jctx inter false
#pragma HLS DEPENDENCE variable = jgen intra false
#pragma HLS DEPENDENCE variable = jgen inter false
    static ap_uint<5> j_t = 0, j_a = 0, j_h = 0;   // tail, next to activate, next to match
    static ap_uint<6> j_n = 0, j_na = 0;           // entries, activated entries (not yet matched)
    static ap_uint<2> jwc = 0;
    static ap_uint<64> jb0 = 0, jb1 = 0, jb2 = 0;
    // ---------------- in-flight TBs and the trailer queue ---------------------------------------------------------
    // job words + {ctx, gen, rank} (written at TB start), {pl, C} (at the TB's commands), trailer fields, results:
    // one writer each, LUTRAM; the per-entry flags are bit vectors
    static ap_uint<64> fw0[INF], fw1[INF], fw2[INF];
    static ap_uint<18> fxg[INF];      // {rank [17:14], gen [13:6], ctx [5:0]}
    static ap_uint<27> fpc[INF];      // {C [26:21], pl [20:0]}
    static ap_uint<57> ftr[INF];      // {below [56], meas [55:0]: rssi [55:40], ta [39:24], ul_cqi [23:16]}
    static ap_uint<128> f_tbres[INF];
    static ap_uint<8> f_rsn[INF];
#pragma HLS ARRAY_PARTITION variable = fw0 complete   // (registers: see the note at jw0)
#pragma HLS ARRAY_PARTITION variable = fw1 complete
#pragma HLS ARRAY_PARTITION variable = fw2 complete
#pragma HLS ARRAY_PARTITION variable = fxg complete
#pragma HLS ARRAY_PARTITION variable = fpc complete
#pragma HLS BIND_STORAGE variable = fw0 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = fw1 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = fw2 type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = fxg type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = fpc type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = ftr type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = f_tbres type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = f_rsn type = ram_1wnr impl = lutram
#pragma HLS DEPENDENCE variable = fw0 intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = fw0 inter false
#pragma HLS DEPENDENCE variable = fw1 intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = fw1 inter false
#pragma HLS DEPENDENCE variable = fw2 intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = fw2 inter false
#pragma HLS DEPENDENCE variable = fxg intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = fxg inter false
#pragma HLS DEPENDENCE variable = fpc intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = fpc inter false
#pragma HLS DEPENDENCE variable = ftr intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = ftr inter false
#pragma HLS DEPENDENCE variable = f_tbres intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = f_tbres inter false
#pragma HLS DEPENDENCE variable = f_rsn intra false   // read only for entries counted in earlier ticks
#pragma HLS DEPENDENCE variable = f_rsn inter false
    static ap_uint<INF> f_trl = 0, f_res = 0, f_skip = 0, f_rej = 0;
    static ap_uint<8> seq = 0;          // next TB sequence number
    static ap_uint<5> f_n = 0;          // in flight
    static ap_uint<8> tq_seq[TQN];      // trailer table by job index (TID): the in-flight entry (seq) or none
    static ap_uint<1> tq_none[TQN];
    static ap_uint<TQN> tq_v = 0;       // entry written by a header, not yet taken by its trailer
    static ap_uint<5> tq_n = 0;         // headers whose trailer has not come
#pragma HLS BIND_STORAGE variable = tq_seq type = ram_1wnr impl = lutram
#pragma HLS BIND_STORAGE variable = tq_none type = ram_1wnr impl = lutram
    // ---------------- record arbiter ------------------------------------------------------------------------------
    static rec_t rq_h, rq_f;
    static ap_uint<22> rq_a = 0;   // slot open: only [21:0] (kind 0, sfn, slot, n_records) is non-zero
    static bool rv_a = false, rv_h = false, rv_f = false;
    // ---------------- A ---------------------------------------------------------------------------------------------
    enum { A_IDLE, A_REL, A_LOOK, A_UPD, A_OPEN, A_CMT, A_TBS, A_FRM };
    // requests to A: F's commit, H's TB-start check
    static bool cmt_v = false, tbs_v = false, tbs_done = false, frm_v = false;
    static ap_uint<6> cmt_cx = 0, tbs_cx = 0, frm_cx = 0;
    static ap_uint<8> cmt_gen = 0;
    static bool cmt_skip = false, cmt_ack = false;
    static ap_uint<10> frm_frame = 0;
    static bool tbs_busy = false, tbs_bank = false, tbs_clr = false;
    static bool tbs_stale = false;
    static ap_uint<8> tbs_gen = 0;
    static ap_uint<3> as = A_IDLE;
    static ap_uint<6> ai = 0, a_match = 63, a_free = 63;
    static bool a_rch = false;
    // the job's (rnti, pid), latched in A_LOOK's first tick, so that the scan's compare reads registers and
    // not the job ring through j_h + j_na (that mux was in the loop context word -> hit -> next read address)
    static ap_uint<16> a_rnti = 0;
    static ap_uint<5> a_pid = 0;
    static bool a_ld = false;
    static ap_uint<10> last_frame = 1023;
    static ap_uint<16> a_tag = 0;
    static ap_uint<10> a_sfn = 0;
    static ap_uint<5> a_slot = 0;
#ifndef UE_AMORE_SH
#define UE_AMORE_SH 28
#endif
    static bool a_more = false;
    static bool am_have = false, am_same = false;
    static ap_uint<UE_AMORE_SH + 1> a_wt = 0;
    static ap_uint<32> c_short = 0;
    static ap_uint<5> a_nrec = 0, a_njob = 0;
    // ---------------- H ---------------------------------------------------------------------------------------------
    enum { H_IDLE, H_HDR, H_TRL, H_P0, H_P1, H_P2, H_P3, H_PZ, H_P4, H_P5, H_P6, H_P7, H_P8, H_P9, H_P10, H_P11,
           H_X1, H_X2, H_MB, H_C1, H_C2, H_DISC, H_FAIL, H_DIV, H_PZ2, H_P7B, H_LD, H_P11W, H_P0B, H_LD2, H_LD3,
           H_LD4 };
    static_assert(H_LD4 < 32, "H state width");
    static ap_uint<5> hs = H_IDLE, hret = H_IDLE;
    static bool e2used = false, eq0 = false;
    static ev_t ev;
    static bool evv = false;
    static ap_uint<5> hj = 0;                         // job ring entry being processed
    static ap_uint<4> h_rsn = 0;
    static ap_uint<4> h_fc = 0;
    static ap_uint<15> h_nb = 0;
    // TB parameters
    static ap_uint<21> A = 0, B = 0;
    static bool bg2 = false;
    static ap_uint<4> Qm = 2;
    static ap_uint<2> rv = 0, nl1 = 0;
    static ap_uint<24> G = 0;
    static ap_uint<27> tbl = 0;
    static ap_uint<9> rb = 0;
    static ap_uint<6> C = 1, r = 0, fr2 = 0;
    static bool c_wide = false;   // the segmentation quotient does not fit C's 6 bits (C >= 64)
    static ap_uint<5> Lcb = 0;
    static ap_uint<14> Kp = 0, K = 0, F = 0;
    static ap_uint<3> kbi = 0;            // get_Kb as an index: 22, 10, 9, 8, 6
    static ap_uint<14> KbZ = 0;
    static ap_uint<11> z3m1 = 0;          // 3 Zc - 1
    // As a register, dnm was written at iter4 and read at iter3, dn written at iter3 and read by H_DIV at iter2: HLS
    // forwarded both, and en_r -> fold -> emax -> dnm -> dn -> divider step -> dq ran in one clock. A memory with inter
    // false is not forwarded; the read sees the write because MB_GAP >= the pipeline depth (a write lands at most depth -
    // 1 clocks after its tick starts).
    static ap_uint<16> dnm_m[2];
#pragma HLS BIND_STORAGE variable = dnm_m type = ram_1wnr impl = lutram
#pragma HLS DEPENDENCE variable = dnm_m inter false
    static ap_uint<4> mbc = 0;            // H_MB tick counter
    static ap_uint<16> dnl = 0;           // dnm_m's word, read in the tick before dn is written
    static ap_uint<8> nq_r = 2;
    static ap_uint<15> ks = 0, kgap = 0;
    static bool ks_lt = false;
    static ap_uint<17> xend1 = 0, xend2 = 0, xs1 = 0, xs2 = 0;
    static ap_uint<6> zi = 0, zfld = 0, mb = 4;
    static ap_uint<9> Zc = 2;
    static ap_uint<15> N = 0, Ncb = 0, k0 = 0, Foff = 0, emax = 0;
    static ap_uint<16> E1 = 0, E2 = 0;
    static ap_uint<20> Gp = 0;
    static ap_uint<6> hctx = 0;
    static ap_uint<1> hclr = 0, hstale = 0;
    static ap_uint<7> rbk = 0, wbk = 0;              // (context, bank) index of the read / write bank
    static ap_uint<21> pl_ptr = 0;
    static ap_uint<13> xe_r = 0, xe_w = 0;   // extent table rows of the read / write bank (13 bit)
    static ap_uint<25> da_r = 0, da_w = 0, dstr = 0, doff = 0;   // DDR bank bases, CB stride, running CB offset
    static ap_uint<8> hseq = 0;
    // serial divider (restoring, one quotient bit per tick)
    static ap_uint<28> dn = 0, dq = 0;
    static ap_uint<18> dd = 1;
    static ap_uint<19> dr = 0;
    static ap_uint<5> di = 0;
    // ---------------- counters --------------------------------------------------------------------------------------
    static ap_uint<32> c_jobs = 0, c_tb = 0, c_rej = 0, c_drop = 0, c_stale = 0, c_wait = 0, c_rel = 0, last_clr = 0;
    // the record arbiter decides on start-of-tick flags and requests (a request is only posted while its flag is
    // clear, so a posted request is never the one being written)
    const bool rvf0 = rv_f, rvh0 = rv_h, rva0 = rv_a;
    const rec_t rqf0 = rq_f, rqh0 = rq_h;
    const ap_uint<22> rqa0 = rq_a;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_jobs = 0; c_tb = 0; c_rej = 0; c_drop = 0; c_stale = 0; c_wait = 0; c_rel = 0; c_short = 0; }
    // counters shared by the FSMs: every FSM reads the start-of-tick value, the changes are applied once at the end
    bool jn_inc = false, jn_dec = false, jna_inc = false, jna_dec = false, fn_inc = false, fn_dec = false;
    // flag-vector updates, applied at the end of the tick
    bool res_set = false, clr_flags = false, new_e_v = false, trl_set = false, skip_set = false, rej_set = false;
    // the request / response flags between F, A and H as at the start of the tick (no cross-FSM chains)
    const bool cmt_v0 = cmt_v, tbs_v0 = tbs_v, tbs_done0 = tbs_done, frm_v0 = frm_v;
    const bool tbs_busy0 = tbs_busy, tbs_bank0 = tbs_bank, tbs_clr0 = tbs_clr, tbs_stale0 = tbs_stale;
    ap_uint<4> res_e = 0, clr_e = 0, new_e = 0, trl_e = 0, skip_e = 0, rej_e = 0;

    // ================================================================ F: TB results, finalize (two ticks: latch, apply)
    {
        static bool fl_v = false;
        static ap_uint<128> fl_res = 0;
        static ap_uint<64> fl_w0 = 0, fl_w1 = 0, fl_w2 = 0;
        static ap_uint<6> fl_cx = 0, fl_C = 0;
        static ap_uint<8> fl_gen = 0;
        static bool fl_rej = false, fl_skip = false, fl_below = false;
        static ap_uint<56> fl_meas = 0;
        static ap_uint<21> fl_pl = 0;
        static ap_uint<8> fl_rsn = 0;
        static ap_uint<4> fl_rank = 0;
        // apply (the entry latched last tick)
        if (fl_v && !rvf0 && !cmt_v0) {
            const ap_uint<6> cx = fl_cx;
            const bool rej = fl_rej;
            const bool crc_ok = !rej && fl_res[8];
            const bool azr = crc_ok && fl_res[84];
            if (!rej) {   // the commit, done by A (busy 0; decoded: bank flip, clear flag, ACK -> inactive)
                cmt_v = true; cmt_cx = cx; cmt_gen = fl_gen; cmt_skip = fl_skip;
                cmt_ack = crc_ok && !azr;   // all-zero rule
            }
            if (!fl_skip) {
                rec_t o = 0;
                const ap_uint<64> w0 = fl_w0, w1 = fl_w1, w2 = fl_w2;
                const ap_uint<128> res = fl_res;
                const bool ack = crc_ok && !azr;
                o.range(1, 0) = 1;
                o.range(11, 2) = w0.range(30, 21);
                o.range(16, 12) = w0.range(20, 16);
                o.range(48, 17) = w2.range(31, 0);
                o.range(64, 49) = w1.range(50, 35);
                o.range(69, 65) = w1.range(34, 30);
                o[70] = !ack;
                o.range(78, 71) = w2.range(55, 48);
                o.range(118, 79) = fl_meas.range(55, 16);
                o.range(138, 119) = w1.range(19, 0);
                o.range(159, 139) = rej ? ap_uint<21>(0) : fl_pl;
                o[160] = rej && ap_uint<4>(fl_rsn.range(3, 0)) == RJ_STALE;
                o[161] = azr;
                o.range(165, 162) = rej ? ap_uint<4>(fl_rsn.range(3, 0)) : ap_uint<4>(0);   // f_rsn is written only on a reject
                o[166] = !rej && res.range(20, 15) != 63;
                o.range(172, 167) = rej ? ap_uint<6>(0) : fl_C;
                o.range(178, 173) = rej ? ap_uint<6>(0) : ap_uint<6>(res.range(14, 9));
                o.range(184, 179) = rej ? ap_uint<6>(0) : ap_uint<6>(res.range(38, 33));
                o.range(196, 185) = rej ? ap_uint<12>(0) : ap_uint<12>(res.range(32, 21));
                o[197] = 1;
                o.range(201, 198) = fl_rank;
                o.range(233, 202) = rej ? now_clk : ap_uint<32>(res.range(83, 52));
                o.range(239, 234) = fl_cx;
                o.range(243, 240) = rej ? ap_uint<4>(fl_rsn.range(7, 4)) : ap_uint<4>(0);
                o.range(249, 244) = rej ? ap_uint<6>(0) : ap_uint<6>(res.range(44, 39));
                o.range(255, 250) = rej ? ap_uint<6>(0) : ap_uint<6>(res.range(50, 45));
                rq_f = o;
                rv_f = true;
            }
            fl_v = false;
        }
        tbres_t tr;
        if (tbres_in.read_nb(tr)) {
            const ap_uint<4> e = tr.range(3, 0);
            f_tbres[e] = tr;
            res_set = true; res_e = e;
        }
        // latch the oldest in-flight entry that has both (entries finish in sequence order)
        const ap_uint<8> old = seq - f_n;
        const ap_uint<4> e = old.range(3, 0);
        if (!fl_v && f_n != 0 && f_trl[e] && f_res[e]) {
            const ap_uint<18> xg = fxg[e];
            const ap_uint<27> pc = fpc[e];
            const ap_uint<57> tr2 = ftr[e];
            fl_res = f_tbres[e]; fl_cx = xg.range(5, 0); fl_gen = xg.range(13, 6); fl_rank = xg.range(17, 14);
            fl_rej = f_rej[e]; fl_skip = f_skip[e];
            fl_below = false; fl_meas = tr2.range(55, 0); fl_w0 = fw0[e]; fl_w1 = fw1[e]; fl_w2 = fw2[e];
            fl_pl = pc.range(20, 0); fl_C = pc.range(26, 21);
            fl_rsn = f_rsn[e];
            fl_v = true;
            clr_e = e; clr_flags = true;
            fn_dec = true;
        }
    }

    // ================================================================ A: context table, release timer, activation
    {
        const ap_uint<10> nf = now_slot / 20;
        // the context read (one site): the address follows the state
        // the context read address is a register, set at the end of the previous tick from the next state
        static ap_uint<6> cra_r = 0;
        const ap_uint<6> a_cx = a_match != 63 ? a_match : a_free;
        const ap_uint<6> cra = cra_r;
        // the last three ticks' context writes (b1 newest); a read of the same context takes them first
        static bool b1_v = false, b2_v = false, b3_v = false;
        static ap_uint<6> b1_a = 0, b2_a = 0, b3_a = 0;
        static ap_uint<51> b1_d = 0, b2_d = 0, b3_d = 0;
        const ap_uint<51> cm = cxw[cra];
        const bool h1 = b1_v && b1_a == cra, h2 = b2_v && b2_a == cra, h3 = b3_v && b3_a == cra;
        const ap_uint<64> cr = h1 ? b1_d : h2 ? b2_d : h3 ? b3_d : cm;
        const bool a_upd0 = as == A_UPD;
        bool cwe = false;
        ap_uint<64> cwd = cr;
        if (as == A_IDLE) {
            if (cmt_v0) { as = A_CMT; cra_r = cmt_cx; }
            else if (tbs_v0) { as = A_TBS; cra_r = tbs_cx; }
            else if (frm_v0) { as = A_FRM; cra_r = frm_cx; }
            else if (nf != last_frame) { last_frame = nf; }
            else if (a_more) {
                // am_have / am_same are registered at the end of every tick (timing: the ring mux and the tag compare stay out
                // of this branch, csynth 4.31 ns when inline). In the first tick after A_UPD they are from A_UPD's own tick,
                // before its job was counted (j_na), so that tick only counts (a_wt 0 -> 1).
                if (a_wt == 0) a_wt++;
                else if (am_have && am_same) { a_more = false; ai = 0; a_match = 63; a_free = 63; as = A_LOOK; cra_r = 0; a_ld = false; }
                else if (am_have || a_wt[UE_AMORE_SH]) { a_more = false; c_short++; as = A_OPEN; }   // another slot's job, or none: close
                else a_wt++;
            }
            else if (a_rch) {   // the oldest pending job is in the ring
                const ap_uint<5> e = j_h + j_na;
                const ap_uint<16> tag = jtg[e];
                {
                    a_tag = tag; a_nrec = 0; a_njob = 0;
                    const ap_uint<64> w0 = jw0[e];
                    a_sfn = w0.range(30, 21); a_slot = w0.range(20, 16);
                    ai = 0; a_match = 63; a_free = 63; as = A_LOOK; cra_r = 0; a_ld = false;
                }
            }
        } else if (as == A_CMT) {
            cwd[3] = 0;   // not busy
            if (!cmt_skip) {   // decoded (incl. phy-test below threshold)
                cwd[2] = cr[2] ? 0 : 1;   // (not ~cr[2]: ~ on a bit reference does not invert a set bit)
                const bool same_gen = ap_uint<8>(cr.range(50, 43)) == cmt_gen;
                if (cmt_ack && same_gen) { cwd[0] = 0; cwd.range(42, 35) = 0; }
            }
            cwe = true; cmt_v = false; as = A_IDLE;
        } else if (as == A_TBS) {
            tbs_busy = cr[3]; tbs_bank = cr[2]; tbs_clr = cr[1];
            const bool stl = ap_uint<8>(cr.range(50, 43)) != tbs_gen;
            tbs_stale = stl;
            if (!cr[3] && !stl) { cwd[3] = 1; cwd[1] = 0; cwe = true; }
            tbs_done = true; tbs_v = false; as = A_IDLE;
        } else if (as == A_FRM) {
            cwd.range(34, 25) = frm_frame; cwe = true; frm_v = false; as = A_IDLE;
        } else if (as == A_LOOK) {   // read in A_UPD
            if (j_n > j_na) {
                const ap_uint<5> e = j_h + j_na;
                const ap_uint<6> cx = jw0[e].range(45, 40);
                a_match = cx < nctx ? cx : ap_uint<6>(63); a_free = 63;
                cra_r = cx; as = A_UPD;
            }
        } else if (as == A_UPD) {
            const ap_uint<5> e = j_h + j_na;
            const ap_uint<64> w0 = jw0[e], w1 = jw1[e];
            const ap_uint<6> cx = a_cx;
            jctx[e] = cx;
            if (cx != 63) {
                cwd[0] = 1;
                cwd.range(19, 4) = w1.range(50, 35);
                cwd.range(24, 20) = w1.range(34, 30);
                cwd.range(34, 25) = w0.range(30, 21);
                if (w1[29] || cx == 32) { cwd[1] = 1; cwd.range(42, 35) = 0; }
                else cwd.range(42, 35) = ap_uint<8>(cr.range(42, 35)) + 1;
                const ap_uint<8> g = ap_uint<8>(cr.range(50, 43)) + 1;
                cwd.range(50, 43) = g;
                jgen[e] = g;
                cwe = true;
                a_nrec++;
            } else c_drop++;
            a_njob++;   // (jna_inc: set flat below, from the start-of-tick state)
            // next job of the same slot: the job word's index [35:32] < jobs in the slot - 1 [39:36]
            const bool more = ap_uint<4>(w0.range(35, 32)) < ap_uint<4>(w0.range(39, 36));
            if (more) { a_more = true; a_wt = 0; as = A_IDLE; }
            else as = A_OPEN;
        } else if (as == A_OPEN) {
            if (!rva0) {
                ap_uint<22> o = 0;
                o.range(11, 2) = a_sfn;
                o.range(16, 12) = a_slot;
                o.range(21, 17) = a_nrec;
                rq_a = o; rv_a = true;
                as = A_IDLE;
            }
        }
        jna_inc = a_upd0;
        // the context write (one site): last tick's changed word, from registers; then the chain moves on
        if (b1_v) cxw[b1_a] = b1_d;
        b3_v = b2_v; b3_a = b2_a; b3_d = b2_d;
        b2_v = b1_v; b2_a = b1_a; b2_d = b1_d;
        b1_v = cwe; b1_a = cra; b1_d = cwd;
        // next tick's activation test, from this tick's registers (j_h + j_na is unchanged by H's matches)
        a_rch = j_n > j_na;
        am_have = j_n > j_na;
        am_same = jtg[ap_uint<5>(j_h + j_na)] == a_tag;
        // (cra_r, the next tick's read address, is set in each branch above from registers only)
    }

    // H: headers, trailers, TB start. The run ends clamped to Ncb, through a second register. xend1 / xend2 are
    // stored in H_P11W one stage after pass 1 (H_X1) reads them, so the tool fed H_X1 from H_P11W's logic in the same
    // clock (kgap -> compare -> add -> clamp -> max -> the ext BRAM's data input, 15 levels). xc1 / xc2 are stored every
    // tick from the registers; H_X1 reads their start-of-tick values. They are right from the second tick after H_P11W's
    // first tick, and H_X1 starts at least three ticks after it (A's TB-start check: A_IDLE, A_TBS, then tbs_done as a
    // start-of-tick flag); the bench stops if that ever changes.
    static ap_uint<15> xc1 = 0, xc2 = 0;
    const ap_uint<15> xc1_0 = xc1, xc2_0 = xc2;
    xc1 = xend1 > Ncb ? Ncb : ap_uint<15>(xend1);
    xc2 = xend2 > Ncb ? Ncb : ap_uint<15>(xend2);
    static ap_uint<15> en_r = 0;
    static bool en_v = false;
    if (en_v && en_r > emax) emax = en_r;
    en_v = false;
    // the event read happens after the H FSM, decided on start-of-tick state (H acts on it next tick)
    // the read enable is a register of last tick's start-of-tick state, not a decode of this tick's hs
    // (in the RTL "this tick's hs" is last tick's whole next-state logic). idle_p = last tick H was idle, held no
    // event and read none; then H is idle now and holds none (H_IDLE leaves only with an event). The first tick
    // back in H_IDLE reads one tick later than before; the events themselves and their order do not change.
    static bool idle_p = false;
    const bool ev_rd = idle_p;
    const bool ev_idle0 = !evv && hs == H_IDLE;
    static ap_uint<64> hw0 = 0, hw1 = 0, hw2 = 0, hw3 = 0;   // the oldest activated job's words (latched in H_LD)
    static ap_uint<16> hjt = 0, hht = 0;                       // its slot tag, the header's slot tag
    static ap_uint<6> hcx = 0;                                 // its context and generation
    static ap_uint<8> hgen = 0;
    static bool h_rch = false, h_neq = false, h_hmis = false;   // (H_LD2 / H_LD4)
    static bool h_gne = false, h_qbad = false, h_az = false;    // the job-word checks, compared in H_LD4
    static bool h_gw = false;   // G > 524 272, compared in H_LD4
    static ap_uint<16> jm = 0;            // matched jobs, bit i = ring entry j_h + i (the oldest slot's out-of-order
                                          // matches); the head leaves the ring once matched (H_LD)
    static ap_uint<4> h_idx = 0, hq0 = 0, hqn = 0;   // header's job index; the head job's index and the slot's last index
    static ap_uint<4> h_d = 0;            // the header's job: ring entry j_h + h_d
    static bool h_drng = false, h_dact = false, h_dm = false;   // index in the slot's range; activated; already matched
    // start-of-tick state of H (the chain below and the H_HDR block after it are exclusive by hs0)
    const ap_uint<5> hs0 = hs;
    // the trailer table entry of the event's job index (the event register is a start-of-tick value; one read site)
    const ap_uint<4> ev_ti = ev.data.range(127, 124);
    const bool tqh_none = tq_none[ev_ti];
    const ap_uint<8> tqh_seq = tq_seq[ev_ti];
    const bool tqh_v = tq_v[ev_ti];
    const ap_uint<TQN> tq_v0 = tq_v;
    const ap_uint<16> jm0 = jm;
    bool tq_push = false;
    ap_uint<1> tq_pn = 0;
    const ap_uint<64> hw0s = hw0, hw1s = hw1, hw2s = hw2, hw3s = hw3;
    const ap_uint<16> hht0 = hht, hjt0 = hjt;
    const ap_uint<6> hcx0 = hcx;
    const ap_uint<8> hgen0 = hgen;
    const ap_uint<5> tq_n0 = tq_n;
    const bool rv_h0 = rv_h;
    const ap_uint<32> c_rej0 = c_rej, c_wait0 = c_wait;
    const ap_uint<8> seq0 = seq;
    const bool h_rch0 = h_rch, h_neq0 = h_neq, h_hmis0 = h_hmis;   // (H_LD2 writes them inside the chain)
    const ap_uint<4> h_d0 = h_d, h_idx0 = h_idx;
    const bool h_drng0 = h_drng, h_dact0 = h_dact, h_dm0 = h_dm;
    if (hs0 == H_IDLE) {
        if (evv) {
            if (ev.user == 1) hs = H_LD;
            else hs = H_TRL;
        }
    } else if (hs0 == H_LD) {   // a matched head leaves the ring first (flat, below); then the head's tag and index
        if (!jm0[0]) {
            const ap_uint<64> w0 = jw0[j_h];
            hjt = jtg[j_h];
            hq0 = w0.range(35, 32); hqn = w0.range(39, 36);
            hht = ap_uint<16>(ev.data.range(25, 16)) * 20 + ev.data.range(30, 26);
            h_idx = ev.data.range(127, 124);
            hs = H_LD2;
        }
    } else if (hs0 == H_LD2) {   // the header / head tag compares; the header's job relative to the head
        h_rch = reached(hht, hjt);
        h_neq = hjt != hht;
        const ap_uint<5> d = ap_uint<5>(h_idx) - ap_uint<5>(hq0);
        h_drng = h_idx >= hq0 && h_idx <= hqn;
        h_d = (hjt != hht) ? ap_uint<4>(0) : ap_uint<4>(d.range(3, 0));   // a job of an older slot: the head itself
        hs = H_LD3;
    } else if (hs0 == H_LD3) {   // the job's words at j_h + h_d
        const ap_uint<5> e = j_h + h_d;
        hw0 = jw0[e]; hw1 = jw1[e]; hw2 = jw2[e]; hw3 = jw3[e];
        hcx = jctx[e]; hgen = jgen[e];
        h_dact = ap_uint<6>(h_d) < j_na;
        h_dm = jm0[h_d];
        hs = H_LD4;
    } else if (hs0 == H_LD4) {   // the handle compare, registered for H_HDR
        h_hmis = ap_uint<32>(hw2.range(31, 0)) != ap_uint<32>(ev.data.range(63, 32));
        // G, Qm and A checks here too (were in H_HDR: job word mux -> 24-bit compare -> reason -> next state)
        h_gne = ap_uint<24>(ev.data.range(115, 92)) != ap_uint<24>(hw3.range(23, 0));
        {
            const ap_uint<4> Qn = hw1.range(26, 23);
            h_qbad = !(Qn == 2 || Qn == 4 || Qn == 6 || Qn == 8);
            h_az = ap_uint<20>(hw1.range(19, 0)) == 0;
        }
        // the beat count (G + 15) >> 4 exceeds 32 767 exactly when G > 524 272; a compare on the header's G only (no add),
        // registered like the checks above
        h_gw = ap_uint<24>(ev.data.range(115, 92)) > ap_uint<24>(G_W15);
        hs = H_HDR;
    } else if (hs0 == H_HDR) {   // (in the chain: exclusive with the other states; reads start-of-tick snapshots)
        const ap_uint<256> d = ev.data;
        const ap_uint<16> htag = hht0;
        const ap_uint<32> hhandle = d.range(63, 32);
        const ap_uint<24> hG = d.range(115, 92);
        const ap_uint<4> hrej = d.range(123, 120);
        const bool hbody = hrej == 0 && hG != 0;
        h_nb = (hG + 15) >> 4;
        hs = H_LD;   // default: not consumed this tick -> re-latch the (maybe new) oldest job; the branches override
        if (tq_n0 < TQN - 1 && f_n < INF - 1) {
            bool act_wait = false;                   // a job of this (or an older) slot is still being activated
            if (j_na == 0 && j_n != 0) {
                act_wait = h_rch;   // reached(htag, the oldest job's tag)
            }
            if (act_wait) c_wait = c_wait0 + 1;
            else if (j_na == 0) {                    // no activated job: header without job
                h_rsn = RJ_NOJOB; c_rej = c_rej0 + 1;
                tq_push = true; tq_pn = 1;
                hs = hbody ? ap_uint<5>(H_DISC) : ap_uint<5>(H_IDLE);

            } else {
                hj = j_h;
                const ap_uint<64> w0 = hw0s, w1 = hw1s, w2 = hw2s, w3 = hw3s;
                const ap_uint<16> jtag = hjt0;
                if (h_neq && h_rch && !h_dact) {
                    // the head job was activated in H_LD3's own tick or later, so hcx / hgen were read in
                    // the tick A wrote jctx / jgen (RTL: same clock, the old word; "intra false"): latch again
                    c_wait = c_wait0 + 1;
                } else if (h_neq && h_rch) {   // the job is older than the header: job without header
                    // its fail record (no trailer will come: measurement fields 0)
                    if (!rv_h0) {
                        const ap_uint<6> cx = hcx0;
                        if (cx != 63) {
                            rec_t o = 0;
                            o.range(1, 0) = 1;
                            o.range(11, 2) = w0.range(30, 21); o.range(16, 12) = w0.range(20, 16);
                            o.range(48, 17) = w2.range(31, 0); o.range(64, 49) = w1.range(50, 35);
                            o.range(69, 65) = w1.range(34, 30); o[70] = 1; o.range(78, 71) = w2.range(55, 48);
                            o.range(165, 162) = RJ_D8; o[197] = 1; o.range(201, 198) = w0.range(35, 32);
                            o.range(233, 202) = now_clk;
                            o.range(138, 119) = w1.range(19, 0);
                            o.range(239, 234) = cx; o.range(243, 240) = 15;   // front code 15 = no header
                            rq_h = o; rv_h = true;
                        }
                        c_rej = c_rej0 + 1;
                        // (j_h, jna_dec, jn_dec: flat, below)
                    }
                } else if (!h_neq && h_drng && !h_dact) {   // the job is in this slot but not activated yet: wait
                    c_wait = c_wait0 + 1;
                } else if (h_neq || !h_drng || h_dm || h_hmis) {   // header without job (or a second header for it)
                    h_rsn = RJ_NOJOB; c_rej = c_rej0 + 1;
                    tq_push = true; tq_pn = 1;
                    hs = hbody ? ap_uint<5>(H_DISC) : ap_uint<5>(H_IDLE);

                } else {
                    // matched: in-flight entry for the record
                    const ap_uint<6> cx = hcx0;
                    // (j_h, jna_dec, jn_dec: flat, below)
                    if (cx == 63) {                      // dropped at job time: no record at all
                        tq_push = true; tq_pn = 1;
                        hs = hbody ? ap_uint<5>(H_DISC) : ap_uint<5>(H_IDLE);

                    } else {
                        const ap_uint<4> e = seq.range(3, 0);
                        hseq = seq;
                        fw0[e] = w0; fw1[e] = w1; fw2[e] = w2;
                        ap_uint<18> xg;
                        xg.range(5, 0) = cx; xg.range(13, 6) = hgen0; xg.range(17, 14) = w0.range(35, 32);
                        fxg[e] = xg;
                        new_e_v = true; new_e = e;   // trl, res, skip, rej flags cleared
                        tq_push = true; tq_pn = 0;
                        // (seq, fn_inc: flat, below)
                        hctx = cx;
                        // TB fields
                        A = ap_uint<21>(w1.range(19, 0)) << 3;
                        bg2 = w1[20]; rv = w1.range(22, 21); Qm = w1.range(26, 23); nl1 = w1.range(28, 27);
                        G = w3.range(23, 0); rb = w3.range(56, 48);
                        tbl = lbrm_bytes ? ap_uint<27>(ap_uint<27>(w3.range(47, 24)) << 3) : ap_uint<27>(w3.range(47, 24));
                        // the checks on the job words: compared in H_LD4 (the job words and the event do not
                        // change between H_LD4 and H_HDR)
                        const bool gne = h_gne, qbad = h_qbad, Az = h_az;
                        const bool gw = h_gw;    // last in the chain
                        h_fc = hrej;
                        h_rsn = hrej != 0 ? ap_uint<4>(RJ_D8) : gne ? ap_uint<4>(RJ_G) : qbad ? ap_uint<4>(RJ_QM)
                              : Az ? ap_uint<4>(RJ_A) : gw ? ap_uint<4>(RJ_GW) : ap_uint<4>(RJ_NONE);
                        hs = (hrej != 0 || gne || qbad || Az || gw) ? ap_uint<5>(H_FAIL) : ap_uint<5>(H_P0);
                    }
                }
            }
        }
    } else if (hs0 == H_FAIL) {                       // reject of a matched job: fail record at its trailer
        const ap_uint<4> e = hseq.range(3, 0);
        f_rsn[e] = (ap_uint<8>(h_rsn == RJ_D8 ? h_fc : ap_uint<4>(0)) << 4) | h_rsn;
        rej_set = true; rej_e = e; res_set = true; res_e = e;
        c_rej++;
        const ap_uint<4> hrej = ev.data.range(123, 120);
        const bool hbody = hrej == 0 && ap_uint<24>(ev.data.range(115, 92)) != 0;
        hs = hbody ? ap_uint<5>(H_DISC) : ap_uint<5>(H_IDLE);

    } else if (hs0 == H_DISC) {                       // discard the body of a header that is not decoded
        // For RJ_GW h_nb is the 15-bit nbw mod 32 768 = du_descr's forwarded beats
        if (!dcmd_afull) {
            dcmd_t c = 0;
            c[0] = 1;
            c.range(63, 49) = h_nb;
            dcmd.write(c);
            hs = H_IDLE;
        }
    } else if (hs0 == H_TRL) {
        if (tqh_v && !rvh0) {
            const ap_uint<256> d = ev.data;
            const bool none = tqh_none;
            const ap_uint<8> s = tqh_seq;
            tq_n--;   // (the table's valid bit: flat, below)
            if (!none) {
                const ap_uint<4> e = s.range(3, 0);
                ap_uint<56> m = 0;
                m.range(21, 16) = d.range(117, 112);
                m.range(55, 24) = d.range(159, 128);
                ap_uint<57> t2 = m;
                t2[56] = 0;
                ftr[e] = t2;
                trl_set = true; trl_e = e;
                const ap_uint<18> xg = fxg[e];
                if (false && d[16] && !f_rej[e]) {
                    skip_set = true; skip_e = e;
                    const ap_uint<64> w0 = fw0[e], w1 = fw1[e], w2 = fw2[e];
                    rec_t o = 0;
                    o.range(1, 0) = 1;
                    o.range(11, 2) = w0.range(30, 21); o.range(16, 12) = w0.range(20, 16);
                    o.range(48, 17) = w2.range(31, 0); o.range(64, 49) = w1.range(50, 35);
                    o.range(69, 65) = w1.range(34, 30); o[70] = 1; o.range(78, 71) = w2.range(55, 48);
                    o.range(118, 79) = m.range(55, 16);
                    o[160] = 1; o[161] = d[17]; o[197] = 0; o.range(201, 198) = xg.range(17, 14);
                    o.range(172, 167) = ap_uint<27>(fpc[e]).range(26, 21);
                    o.range(233, 202) = now_clk;
                    rq_h = o; rv_h = true;
                }
            }
            hs = H_IDLE;
        } else if (!tqh_v) { hs = H_IDLE; }   // trailer without header
    }
    // ---- TB parameters (one division per DIV visit)
    else if (hs0 == H_DIV) {
        ap_uint<19> t = (dr << 1) | ap_uint<19>(dn[di]);
        if (t >= dd) { dr = t - dd; dq[di] = 1; } else { dr = t; dq[di] = 0; }
        if (di == 0) hs = hret; else di--;
    } else if (hs0 == H_P0) {
        const ap_uint<5> L = A > 3824 ? 24 : 16;
        B = A + L;
        hs = H_P0B;   // (the compare on B: next tick)
    } else if (hs0 == H_P0B) {
        const ap_uint<14> kcb = bg2 ? 3840 : 8448;
        if (B <= kcb) { C = 1; Lcb = 0; c_wide = false; hs = H_P2; }
        else { Lcb = 24; dn = B + kcb - 25; dd = kcb - 24; dq = 0; dr = 0; di = 27; hret = H_P1; hs = H_DIV; }
    } else if (hs0 == H_P1) {
        C = dq; hs = H_P2;
        c_wide = dq.range(27, 6) != 0;   // C is 6 bit; a quotient of 64 or more must not wrap into the bound below
    } else if (hs0 == H_P2) {
        // OAI's bounds (nr_ulsch_decoding.c:202-214): C > 34 Nl, or above 34 Nl rb / 273 + 1 when rb != 273
        const ap_uint<3> nl = ap_uint<3>(nl1) + 1;
        const ap_uint<8> c34 = (ap_uint<8>(nl) << 5) + (ap_uint<8>(nl) << 1);   // 34 Nl
        // the arrays, the DDR bank and the C fields hold MAXC code blocks whatever Nl, so the first bound is min(34
        // Nl, MAXC); OAI's own bound 34 Nl stays in the scaled test below (H_P3)
        const ap_uint<8> cmax = 38;
        if (c_wide || C > cmax || nl != 1) { h_rsn = RJ_SEG; hs = H_FAIL; }
        else hs = H_P3;
    } else if (hs0 == H_P3) {
        // C > dq + 1 with C <= 63: only when dq < 62 (narrow compare, not a 29-bit add)
        const bool cbig = ap_uint<22>(dq.range(27, 6)) == 0 && ap_uint<7>(ap_uint<7>(dq.range(5, 0)) + 1) < ap_uint<7>(C);
        if (false && cbig) { h_rsn = RJ_SEG; hs = H_FAIL; }
        else { dn = B + mul0(C, Lcb); dd = C; dq = 0; dr = 0; di = 27; hret = H_P4; hs = H_DIV; }
    } else if (hs0 == H_P4) {
        Kp = dq;
        kbi = !bg2 ? 0 : B > 640 ? 1 : B > 560 ? 2 : B > 192 ? 3 : 4;   // Kb = 22, 10, 9, 8, 6
        zi = 0;
        hs = H_PZ;
    } else if (hs0 == H_PZ) {                     // ROM read (registered), then the compare in H_PZ2
        Zc = zc_lut(zi); zfld = zf_lut(zi);   // as logic of zi (a ROM's output arrives a stage late and was forwarded into H_P5)
        // Kb * Zc as a constant table of (kbi, zi), plain logic of two registers. The multiply of the ROM
        // output was written one stage after H_PZ2's compare reads KbZ, so HLS forwarded the DSP output into the
        // compare and from there into hs (build 1: Kb_reg -> DSP -> icmp_ln691 -> hs, 15 levels)
        KbZ = kbz_lut(kbi, zi);
        hs = H_PZ2;
    } else if (hs0 == H_PZ2) {
        if (KbZ >= Kp) hs = H_P5;
        else if (zi == 50) { h_rsn = RJ_SEG; hs = H_FAIL; }
        else { zi++; hs = H_PZ; }
    } else if (hs0 == H_P5) {
        K = (bg2 ? 10 : 22) * Zc;
        F = K - Kp;
        N = (bg2 ? 50 : 66) * Zc;
        Foff = ap_uint<15>(Kp) - 2 * Zc;      // = K - F - 2 Zc with F = K - K' (one subtraction; K >= K' here, H_PZ2)
        nq_r = (ap_uint<8>(nl1) + 1) * Qm;   // (registered for H_P7)
        z3m1 = 3 * Zc - 1;                   // (registered for H_MB)
        dn = G; dd = mul0(ap_uint<3>(ap_uint<3>(nl1) + 1), Qm); dq = 0; dr = 0; di = 27; hret = H_P6; hs = H_DIV;
    } else if (hs0 == H_P6) {
        if (dr != 0) { h_rsn = RJ_QM; hs = H_FAIL; }
        else { Gp = dq; dn = dq; dd = C; dq = 0; dr = 0; di = 27; hret = H_P7; hs = H_DIV; }
    } else if (hs0 == H_P7) {
        const ap_uint<8> nq = nq_r;
        E1 = ap_uint<16>(nq) * ap_uint<16>(dq);
        E2 = ap_uint<16>(nq) * ap_uint<16>(dq) + nq;
        fr2 = C - ap_uint<6>(dr);               // first CB with E2 (nr_get_E: r <= C - gamma - 1 -> E1)
        e2used = dr != 0; eq0 = dq == 0;
        hs = H_P7B;
    } else if (hs0 == H_P7B) {
        if ((e2used ? E2 : E1) > E_MAX || eq0) { h_rsn = RJ_E; hs = H_FAIL; }
        else if (tbl != 0) { dn = (ap_uint<28>(tbl) << 1) + tbl; dd = ap_uint<18>(C) << 1; dq = 0; dr = 0; di = 27; hret = H_P8; hs = H_DIV; }
        else { Ncb = N; hs = H_P9; }
    } else if (hs0 == H_P8) {
        Ncb = dq < N ? ap_uint<15>(dq) : N;
        hs = H_P9;
    } else if (hs0 == H_P9) {
        static const ap_uint<6> I1[4] = {0, 17, 33, 56}, I2[4] = {0, 13, 25, 43};
        dn = mul0(Ncb, bg2 ? I2[rv] : I1[rv]); dd = N;
        dq = 0; dr = 0; di = 27; hret = H_P10; hs = H_DIV;
    } else if (hs0 == H_P10) {
        k0 = ap_uint<15>(dq) * Zc;
        hs = H_P11;
    } else if (hs0 == H_P11) {
        // the first CB position, moved past the filler (for the extents pass; constant over the TB)
        ap_uint<15> s = k0;
        if (s >= Foff && s < Foff + F) s = Foff + F;
        ks = s; ks_lt = s < Foff; kgap = Foff - s;
        xs1 = ap_uint<17>(s) + E1; xs2 = ap_uint<17>(s) + E2;   // the run ends in two ticks (H_P11W adds the filler)
        // context check by A: wait while it still has a TB in flight (its commit decides the bank)
        if (!tbs_v0 && !tbs_done0) { tbs_v = true; tbs_cx = hctx; tbs_gen = hgen; }
        hs = H_P11W;
    } else if (hs0 == H_P11W) {
        // the extents pass's run ends for E1 / E2 (constant over the TB): s + E, or s + E + F past the filler
        {
            const bool w1 = ks_lt && E1 > kgap, w2 = ks_lt && E2 > kgap;
            xend1 = xs1 + (w1 ? F : ap_uint<14>(0));
            xend2 = xs2 + (w2 ? F : ap_uint<14>(0));
        }
        if (tbs_done0 && tbs_busy0 && !tbs_stale0) { tbs_done = false; c_wait++; hs = H_P11; }
        else if (tbs_done0 && tbs_stale0) { tbs_done = false; c_stale++; h_rsn = RJ_STALE; hs = H_FAIL; }
        else if (tbs_done0) {
            tbs_done = false;
            const ap_uint<1> bk = tbs_bank0;
            rbk = (ap_uint<7>(hctx) << 1) | bk;
            wbk = (ap_uint<7>(hctx) << 1) | ap_uint<1>(~bk);
            const ap_uint<17> g = geo[rbk];
            const ap_uint<17> gnew = (ap_uint<17>(C) << 11) | (ap_uint<17>(Zc) << 2) | (ap_uint<17>(bg2 ? 1 : 0) << 1) | 1;
            hclr = tbs_clr0 || !g[0];
            hstale = !hclr && g != gnew;
            if (hstale) c_rel++;
            geo[wbk] = hclr ? gnew : g;
            r = 0; emax = 0;
            // per-TB bases (no multiplies per CB): the extent rows, the DDR banks, the CB stride in words
            xe_r = ap_uint<13>(rbk) * MAXC; xe_w = ap_uint<13>(wbk) * MAXC;   // 96 x 64 rows need 13 bits
            da_r = ap_uint<25>(rbk) * BANK_W; da_w = ap_uint<25>(wbk) * BANK_W;   // MAXC * 1 632 words per bank
            dstr = (bg2 ? 52 : 68) * ap_uint<25>(Zc) >> 4;
            hs = H_X1;
        }
    } else if (hs0 == H_X1) {   // pass 1: extents (all MAXC entries, 0 beyond C after a clear); H_MB reads emax a
                               // tick after the last H_X1, when the fold above has run
        ap_uint<15> eo = hclr ? ap_uint<15>(0) : ext[xe_r + r];
        ap_uint<15> en = eo;
        if (r < C) {
            const ap_uint<15> w = r < fr2 ? xc1_0 : xc2_0;   // min(run end, Ncb), precomputed (H_P11W, then xc)
#ifndef __SYNTHESIS__
            {
                const ap_uint<17> end = r < fr2 ? xend1 : xend2;
                const ap_uint<15> wchk = end > Ncb ? Ncb : ap_uint<15>(end);
                if (wchk != w) { fprintf(stderr, "du_pusch_dec_ctl: xc not settled at H_X1\n"); abort(); }
            }
#endif
            if (w > en) en = w;
            en_r = en; en_v = true;   // folded into emax next tick (keeps the extent chain out of emax's loop)
        }
        ext[xe_w + r] = en;
        x_old[r] = eo; x_new[r] = en;
        if (r == MAXC - 1) hs = H_MB; else r++;
    } else if (hs0 == H_MB) {
        // MB_GAP + 1 ticks (two). Tick 0: the fold of pass 1's last extent runs (above). Tick 1: the sum from the
        // folded emax into dnm_m. Tick MB_GAP: dn from dnm_m (a plain read, see dnm_m), on to the divider. The memory's
        // output goes through dnl (read one tick before dn is written): dn's store stays in the stage of its other stores,
        // which H_DIV reads as a plain register (dn read from the memory directly was stored one stage late and forwarded
        // into the divider step).
        if (mbc == MB_GAP) { dn = dnl; dd = Zc; dq = 0; dr = 0; di = 27; hret = H_X2; hs = H_DIV; mbc = 0; }
        else {
            if (mbc == 1) dnm_m[0] = emax + z3m1;
            if (mbc == MB_GAP - 1) dnl = dnm_m[0];
            mbc++;
        }
    } else if (hs0 == H_X2) {
        const ap_uint<6> mbmax = bg2 ? 42 : 46;
        const ap_uint<8> mc = dq;
        const ap_uint<5> kbc = bg2 ? 10 : 22;      // the SD-FEC code's Kb (BG2 always 10, filler columns), not get_Kb
        const ap_uint<8> m = mc > kbc ? ap_uint<8>(mc - kbc) : ap_uint<8>(0);
        mb = m < 4 ? ap_uint<6>(4) : m > mbmax ? mbmax : ap_uint<6>(m);
        hs = H_C1;
    } else if (hs0 == H_C1) {                     // deint and out commands
        if (!dcmd_afull && !ocmd_afull) {
            dcmd_t c = 0;
            c.range(4, 1) = Qm; c.range(10, 5) = C; c.range(26, 11) = E1; c.range(42, 27) = E2;
            c.range(48, 43) = fr2; c.range(63, 49) = h_nb;
            dcmd.write(c);
            const ap_uint<11> seg = C > 1 ? ap_uint<11>((Kp >> 3) - 3) : ap_uint<11>(A >> 3);
            ocmd_t o = 0;
            o.range(7, 0) = hseq; o.range(13, 8) = C; o.range(31, 14) = A; o.range(52, 32) = pl_ptr;
            o.range(63, 53) = seg;
            ocmd.write(o);
            const ap_uint<4> e = hseq.range(3, 0);
            ap_uint<27> pc;
            pc.range(20, 0) = pl_ptr; pc.range(26, 21) = C;
            fpc[e] = pc;
            // payload ring (1 MB, 16-byte aligned TBs)
            ap_uint<21> sz = ((A >> 3) + 15) & ~ap_uint<21>(15);
            // the next TB starts at most 1 MB - 59 456 B: room for the largest 2-layer TB (A <= 475 584 bits, written
            // round16(A / 8 + 3) <= 59 456 B; slack 0, holds because the mapper refuses Qm 8 / ports / G, m9)
            pl_ptr = (ap_uint<22>(pl_ptr) + sz + 59456 > 0x100000) ? ap_uint<21>(0) : ap_uint<21>(pl_ptr + sz);
            c_tb++;
            r = 0;
            hs = H_C2;
        }
    } else if (hs0 == H_C2) {                     // pass 2: one descriptor per CB
        if (!cbd_afull) {
            const ap_uint<16> E = r < fr2 ? E1 : E2;
            cbd_t c = 0;
            CB_SEQ(c) = hseq; CB_R(c) = r; CB_C(c) = C; CB_BG2(c) = bg2; CB_Z(c) = Zc; CB_K0(c) = k0; CB_NCB(c) = Ncb;
            CB_F(c) = F; CB_FOFF(c) = Foff; CB_E(c) = E;
            CB_EXO(c) = x_old[r];
            CB_EXN(c) = x_new[r];
            CB_CLR(c) = hclr;
            const ap_uint<25> off = r == 0 ? ap_uint<25>(0) : doff;
            CB_RDA(c) = da_r + off;
            CB_WRA(c) = da_w + off;
            doff = off + dstr;
            CB_KP(c) = Kp; CB_MB(c) = mb; CB_LAST(c) = r == C - 1;
            CB_CRCT(c) = C > 1 ? 0 : A > 3824 ? 1 : 2;
            CB_STALE(c) = hstale;
            ap_uint<6> zf = zfld;
            c.range(255, 250) = zf;   // z_set / z_j for the CTRL word
            cbd.write(c);
            if (r == C - 1) { hs = H_IDLE; }
            else r++;
        }
    }
    // H_HDR's job-ring and in-flight hand-over, as flat expressions of start-of-tick registers (the same conditions
    // as its branches: job without header, or matched; the in-flight entry when matched and not dropped)
    {
        const bool hdr_go = hs0 == H_HDR && tq_n0 < TQN - 1 && f_n < INF - 1 && j_na != 0;
        const bool h_old = h_neq0 && h_rch0 && h_dact0;   // (activated before H_LD3 read its context)
        const bool h_match = !h_neq0 && h_drng0 && h_dact0 && !h_dm0 && !h_hmis0;
        // the ring's head leaves when matched (H_LD), or when it is a job of an older slot whose fail record goes out
        const bool jdec = (hs0 == H_LD && jm0[0]) || (hdr_go && h_old && !rv_h0);
        const bool finc = hdr_go && !h_old && h_match && hcx0 != 63;
        ap_uint<16> jmn = jm0;
        if (hdr_go && !h_old && h_match) jmn[h_d0] = 1;
        if (jdec) { j_h++; jna_dec = true; jn_dec = true; jmn = jmn >> 1; }
        jm = jmn;
        if (finc) { seq++; fn_inc = true; }
    }
    // the push: counters now, the entry one tick later from registers (H_TRL reads an entry at the earliest three
    // ticks after its push: event read, H_IDLE, H_TRL)
    {
        static bool tqw_v = false;
        static ap_uint<4> tqw_a = 0;
        static ap_uint<1> tqw_n = 0;
        static ap_uint<8> tqw_s = 0;
        const bool tq_take = hs0 == H_TRL && tqh_v && !rvh0;   // = H_TRL's consume condition, from start-of-tick values
        ap_uint<TQN> v = tq_v0;
        if (tq_take) v[ev_ti] = 0;
        if (tqw_v) { tq_none[tqw_a] = tqw_n; tq_seq[tqw_a] = tqw_s; v[tqw_a] = 1; }
        tq_v = v;
        tqw_v = tq_push; tqw_a = h_idx0; tqw_n = tq_pn; tqw_s = seq0;   // (seq0: before the push's seq++)
        if (tq_push) { tq_n = tq_n0 + 1; }
    }
    // evv: an event was read last tick. Every state that consumes an event returns to H_IDLE, and H_IDLE leaves at
    // once with a held event, so "held" in H_IDLE is exactly "read last tick" (no clear sites, no merge)
    {
        bool got = false;
        if (ev_rd) got = ev_in.read_nb(ev);
        evv = got;
        idle_p = ev_idle0 && !got;
    }

    // ================================================================ J: job words (after A and H: their ring reads come
    // first in program order, so the ring writes never sit in front of them; the entries written are not valid yet)
    if (j_n < JQN) {
        job_t w;
        if (job_in.read_nb(w)) {
            if (jwc == 0) { jb0 = w; if (w.range(7, 0) == JOB_TYPE) jwc = 1; }
            else if (jwc == 1) { jb1 = w; jwc = 2; }
            else if (jwc == 2) { jb2 = w; jwc = 3; }
            else {
                jw0[j_t] = jb0; jw1[j_t] = jb1; jw2[j_t] = jb2; jw3[j_t] = w;
                jtg[j_t] = ap_uint<16>(jb0.range(30, 21)) * 20 + jb0.range(20, 16);
                j_t++; jn_inc = true; jwc = 0; c_jobs++;
            }
        }
    }

    {
        ap_uint<INF> trl = f_trl, res = f_res, skp = f_skip, rj = f_rej;
        if (clr_flags) { trl[clr_e] = 0; res[clr_e] = 0; }
        if (new_e_v) { trl[new_e] = 0; res[new_e] = 0; skp[new_e] = 0; rj[new_e] = 0; }
        if (res_set) res[res_e] = 1;
        if (trl_set) trl[trl_e] = 1;
        if (skip_set) skp[skip_e] = 1;
        if (rej_set) rj[rej_e] = 1;
        f_trl = trl; f_res = res; f_skip = skp; f_rej = rj;
    }
    j_n = j_n + (jn_inc ? 1 : 0) - (jn_dec ? 1 : 0);
    j_na = j_na + (jna_inc ? 1 : 0) - (jna_dec ? 1 : 0);
    f_n = f_n + (fn_inc ? 1 : 0) - (fn_dec ? 1 : 0);
    // ================================================================ record arbiter (one write site)
    if (!rec_afull) {
        if (rvf0) { rec.write(rqf0); rv_f = false; }
        else if (rvh0) { rec.write(rqh0); rv_h = false; }
        else if (rva0) { rec.write(rec_t(rqa0)); rv_a = false; }
    }
    maxc_id = MAXC_ID;    // 0xD9C0_003F
    n_jobs = c_jobs; n_tb = c_tb; n_rej = c_rej; n_drop = c_drop; n_stale = c_stale; n_wait = c_wait; n_rel = c_rel;
    st_dbg = (ap_uint<32>(hs) << 0) | (ap_uint<32>(as) << 8) | (ap_uint<32>(f_n) << 12) | (ap_uint<32>(j_n) << 20) | (ap_uint<32>(a_more) << 28);
    n_short = c_short;
}
