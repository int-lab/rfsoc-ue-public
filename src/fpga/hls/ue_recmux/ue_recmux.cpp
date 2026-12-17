// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_recmux.cpp: Merges all record streams into packets for the software, and the statistics.
#include "../common/ue_u9msg.h"
#ifndef RM_CYC0
#define RM_CYC0 0      // bench only: the d8 clock count at the bitstream load; 0 on the chip
#endif

#define RM_IDLE 0
#define RM_COL 1
#define RM_HDR 2
#define RM_BUF 3
#define RM_TICK 4
#define RM_STATS 5
#define RM_PCMD 6
#define RM_PDAT 7
#define RM_PREP 8     // a collected group's header fields (one clock after the collection ends)
#define RM_END 9      // the 80-byte header from the registered fields
#define RM_PCMD2 10   // the payload segment: room to the ring's end, <= U9_PLSEG
#define RM_PCMD3 11   // the segment and its DataMover command
// owners
#define O_U5 0
#define O_U6 1
#define O_U7 2
#define O_U8 3
#define O_TK 4
#define O_ST 5
#define O_PL 6
#define RM_BUFW 1024
#define RM_SEGW (U9_RSEG / 8)   // 800 words of 64 bit per packet
#define RM_PQ 32
#define RM_ST_WORDS 84
#define U9_T_ULG_REC 0x1F // b->h  F-PUSCH ULG_REC (ue_ulgrant, 9 x 64-bit words)
#define RM_ST_BEATS (RM_ST_WORDS / 2)

void ue_recmux(hls::stream<u9_r256_t> &u5, hls::stream<ap_uint<32> > &u6, hls::stream<ap_uint<64> > &u7,
               hls::stream<u9_b64_t> &u8, hls::stream<u9_t128_t> &tick, hls::stream<ap_uint<72> > &dm_cmd,
               hls::stream<u9_t128_t> &dm_dat, hls::stream<u9_b64_t> &out, ap_uint<1> out_afull,
               ap_uint<48> board_mac, ap_uint<48> host_mac, ap_uint<32> board_ip, ap_uint<32> host_ip,
               ap_uint<16> rec_port, ap_uint<32> pl_base, ap_uint<22> pl_ring, ap_uint<4> ul_rec_words,
               ap_uint<32> ms_div, ap_uint<960> jd_cnt, ap_uint<32> stats_ctl, ap_uint<1> rst_rec,
               ap_uint<32> rxp_jdrop, ap_uint<32> xc0, ap_uint<32> xc1, ap_uint<32> xc2, ap_uint<32> xc3,
               ap_uint<512> &rm_cnt, ap_uint<32> &state,
               // status inputs (ap_none) and their AXI-Lite read-back (appended: old offsets unchanged)
               ap_uint<32> rd_np1, ap_uint<1> rd_np1_vld, ap_uint<32> rd_np2, ap_uint<1> rd_np2_vld,
               ap_uint<32> eq_lvl, ap_uint<1> eq_lvl_vld, ap_uint<32> eq_nre, ap_uint<1> eq_nre_vld,
               ap_uint<32> eq_nbeats, ap_uint<1> eq_nbeats_vld, ap_uint<1> eq_gerr, ap_uint<1> eq_gerr_vld,
               ap_uint<1> rd_done, ap_uint<1> ch_done, ap_uint<1> eq_done, ap_uint<1> rd_idle, ap_uint<1> ch_idle,
               ap_uint<1> eq_idle, ap_uint<32> cbtap_nsym, ap_uint<32> cbrd_nrd, ap_uint<4> rarb_cgnt, ap_uint<8> rarb_cgseq,
               ap_uint<2> rarb_mbank, ap_uint<2> pdisp_fbank, ap_uint<1> dm_sts_vld, ap_uint<8> dm_sts, ap_uint<1> dm_err,
               ap_uint<32> &x_rd_np1, ap_uint<32> &x_rd_np2, ap_uint<32> &x_eq_lvl, ap_uint<32> &x_eq_nre,
               ap_uint<32> &x_eq_nbeats, ap_uint<32> &x_eq_gerr, ap_uint<32> &x_rd_n, ap_uint<32> &x_ch_n,
               ap_uint<32> &x_eq_n, ap_uint<32> &x_nsym, ap_uint<32> &x_nrd, ap_uint<32> &x_live, ap_uint<32> &x_dm_n,
               ap_uint<32> &x_dm_bad,
               // appended last
               ap_uint<192> jd_ucnt, ap_uint<32> fk_ev, ap_uint<32> fk_drop,
               // appended last
               hls::stream<u9_b64_t> &fp, ap_uint<384> fp_st)
{
#pragma HLS INTERFACE mode=axis port=fp
#pragma HLS INTERFACE mode=ap_none port=fp_st
#pragma HLS INTERFACE mode=ap_none port=jd_ucnt
#pragma HLS INTERFACE mode=ap_none port=fk_ev
#pragma HLS INTERFACE mode=ap_none port=fk_drop
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=u5
#pragma HLS INTERFACE mode=axis port=u6
#pragma HLS INTERFACE mode=axis port=u7
#pragma HLS INTERFACE mode=axis port=u8
#pragma HLS INTERFACE mode=axis port=tick
#pragma HLS INTERFACE mode=axis port=dm_cmd
#pragma HLS INTERFACE mode=axis port=dm_dat
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=ap_none port=out_afull
#pragma HLS INTERFACE mode=s_axilite port=board_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rec_port bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pl_base bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pl_ring bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ul_rec_words bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ms_div bundle=ctrl
#pragma HLS INTERFACE mode=ap_none port=jd_cnt
#pragma HLS INTERFACE mode=ap_none port=stats_ctl
#pragma HLS INTERFACE mode=ap_none port=rst_rec
#pragma HLS INTERFACE mode=ap_none port=rxp_jdrop
#pragma HLS INTERFACE mode=ap_none port=xc0
#pragma HLS INTERFACE mode=ap_none port=xc1
#pragma HLS INTERFACE mode=ap_none port=xc2
#pragma HLS INTERFACE mode=ap_none port=xc3
#pragma HLS INTERFACE mode=ap_none port=rm_cnt
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS INTERFACE mode=ap_none port=rd_np1
#pragma HLS INTERFACE mode=ap_none port=rd_np1_vld
#pragma HLS INTERFACE mode=ap_none port=rd_np2
#pragma HLS INTERFACE mode=ap_none port=rd_np2_vld
#pragma HLS INTERFACE mode=ap_none port=eq_lvl
#pragma HLS INTERFACE mode=ap_none port=eq_lvl_vld
#pragma HLS INTERFACE mode=ap_none port=eq_nre
#pragma HLS INTERFACE mode=ap_none port=eq_nre_vld
#pragma HLS INTERFACE mode=ap_none port=eq_nbeats
#pragma HLS INTERFACE mode=ap_none port=eq_nbeats_vld
#pragma HLS INTERFACE mode=ap_none port=eq_gerr
#pragma HLS INTERFACE mode=ap_none port=eq_gerr_vld
#pragma HLS INTERFACE mode=ap_none port=rd_done
#pragma HLS INTERFACE mode=ap_none port=ch_done
#pragma HLS INTERFACE mode=ap_none port=eq_done
#pragma HLS INTERFACE mode=ap_none port=rd_idle
#pragma HLS INTERFACE mode=ap_none port=ch_idle
#pragma HLS INTERFACE mode=ap_none port=eq_idle
#pragma HLS INTERFACE mode=ap_none port=cbtap_nsym
#pragma HLS INTERFACE mode=ap_none port=cbrd_nrd
#pragma HLS INTERFACE mode=ap_none port=rarb_cgnt
#pragma HLS INTERFACE mode=ap_none port=rarb_cgseq
#pragma HLS INTERFACE mode=ap_none port=rarb_mbank
#pragma HLS INTERFACE mode=ap_none port=pdisp_fbank
#pragma HLS INTERFACE mode=ap_none port=dm_sts_vld
#pragma HLS INTERFACE mode=ap_none port=dm_sts
#pragma HLS INTERFACE mode=ap_none port=dm_err
#pragma HLS INTERFACE mode=s_axilite port=x_rd_np1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_rd_np2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_eq_lvl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_eq_nre bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_eq_nbeats bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_eq_gerr bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_rd_n bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_ch_n bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_eq_n bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_nsym bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_nrd bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_live bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_dm_n bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=x_dm_bad bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<64> buf[RM_BUFW];
#pragma HLS BIND_STORAGE variable=buf type=ram_s2p impl=bram
#pragma HLS DEPENDENCE variable=buf type=inter false
    static ap_uint<4> ph = RM_IDLE; static ap_uint<3> own = 0;
    static ap_uint<11> n64 = 0, rd = 0;       // words collected / read out
    static bool hi = false; static ap_uint<32> stg = 0;
    static ap_uint<2> q5 = 0; static ap_uint<256> b5 = 0; static bool l5 = false; static bool r5_b1 = false;
    static ap_uint<5> r6_left = 0; static bool r6_slot = false; static bool r6_l1 = false;   // r6_left == 1
    static ap_uint<4> n7 = 0;
    static ap_uint<640> h = 0; static ap_uint<4> hb = 0;
    static ap_uint<16> g_ns = 0; static ap_uint<32> g_off = 0; static bool g_first = true, g_last = false;
    static ap_uint<32> g_aux1 = 0; static bool g_have_aux1 = false;
    // tick
    static ap_uint<384> tk = 0; static ap_uint<2> tkb = 0; static bool tk_seen = false;
    static ap_uint<64> tk_cE = 0; static ap_uint<32> cyc_tk = 0; static ap_uint<10> tk_hfn = 0;
    static ap_uint<384> tk_last = 0;
    // stats
    static ap_uint<32> ms_cnt = 0; static ap_uint<16> ms = 0; static bool st_pend = false; static ap_uint<8> once_prev = 0;
    static bool once_init = false;
    // payload queue
    static ap_uint<21> pq_a[RM_PQ]; static ap_uint<20> pq_l[RM_PQ]; static ap_uint<32> pq_h[RM_PQ];
    static ap_uint<5> pq_w = 0, pq_r = 0; static ap_uint<6> pq_n = 0;
    static ap_uint<21> p_a = 0; static ap_uint<20> p_len = 0, p_off = 0, p_seg = 0; static ap_uint<32> p_hd = 0;
    static ap_uint<128> pd = 0; static bool pd_v = false, pd_hi = false; static ap_uint<11> p_ob = 0;
    static ap_uint<64> st_wv = 0; static bool st_v = false;   // STATS: the next beat, registered (one beat per two clocks)
    // counters
    static ap_uint<32> c_pk[4] = {0, 0, 0, 0}, c_rc[4] = {0, 0, 0, 0}, c_dr[4] = {0, 0, 0, 0}, c_w[4] = {0, 0, 0, 0};
#pragma HLS ARRAY_PARTITION variable=c_pk complete
#pragma HLS ARRAY_PARTITION variable=c_rc complete
#pragma HLS ARRAY_PARTITION variable=c_dr complete
#pragma HLS ARRAY_PARTITION variable=c_w complete
    static bool loss[4] = {false, false, false, false};
#pragma HLS ARRAY_PARTITION variable=loss complete
    static ap_uint<32> c_ppk = 0, c_pw = 0, c_tk = 0, c_st = 0, c_pdrop = 0, cyc = RM_CYC0;
    static ap_uint<32> seq[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // + [7] ULG_REC
    static ap_uint<32> c_fdr = 0; static bool loss_f = false;   // ULG_REC groups dropped by FAB_RST RECORDS
    static bool fpsel = false;   // the owner serves the ULG_REC lane (no new IDLE branch: d8 timing) // TB rec, DCI, UL, MEAS, TICK, STATS, TB payload
#pragma HLS ARRAY_PARTITION variable=seq complete
    static bool rst_prev = false, rst_pend = false;
    // timing (d8_clk 4.07 ns): header fields are registered first (mk_*), the header is built from them one clock later
    // (RM_END); sums used in headers are registered every clock (one clock old)
    static ap_uint<8> mk_type = 0; static ap_uint<3> mk_sq = 0; static ap_uint<16> mk_flags = 0, mk_ns = 0, mk_ld = 0;
    static ap_uint<32> mk_aux0 = 0, mk_aux1 = 0; static ap_uint<64> mk_ts = 0;
    static ap_uint<64> ts_est_r = 0; static ap_uint<32> dr_all_r = 0, jdd_r = 0;
    static bool e_done = false;
    static ap_uint<22> pc_a = 0, pc_rem = 0, pc_te = 0, pc_s1 = 0;
    // the captured status (C statics on the system reset like every other counter here: they count from the bitstream
    // load; a stage reset of the observed cores does not clear them, so the last values before a hang stay)
    static ap_uint<32> k_np1 = 0, k_np2 = 0, k_lvl = 0, k_nre = 0, k_nbeats = 0, k_gerr = 0, k_rd = 0, k_ch = 0, k_eq = 0;
    static ap_uint<32> k_nsym = 0, k_nrd = 0, k_live = 0, k_dmn = 0, k_dmbad = 0;
    static bool k_dmerr = false; static ap_uint<8> k_dmlast = 0;

    const ap_uint<4> urw = ul_rec_words == 0 ? ap_uint<4>(2) : ul_rec_words;
    const ap_uint<32> jd_bad = jd_cnt(63, 32);
    const ap_uint<32> jd_rst = jd_cnt(191, 160);
    const ap_uint<32> dr_all = c_dr[0] + c_dr[1] + c_dr[2] + c_dr[3] + c_pdrop;

    // ---- STATS timer ----
    if (!once_init) { once_prev = stats_ctl(23, 16); once_init = true; }
    if (stats_ctl(23, 16) != once_prev) { once_prev = stats_ctl(23, 16); st_pend = true; }
    if (ms_cnt + 1 >= ms_div) {
        ms_cnt = 0;
        if (stats_ctl(15, 0) != 0 && ms + 1 >= stats_ctl(15, 0)) { ms = 0; st_pend = true; } else ms++;
    } else ms_cnt++;

    // ---- FAB_RST RECORDS (rising edge; applied when no packet is on the wire) ----
    if (rst_rec && !rst_prev) rst_pend = true;
    rst_prev = rst_rec;

    // the next packet's header fields (registered; RM_END builds the header from them)
    auto mk = [&](ap_uint<8> type, ap_uint<3> sq, ap_uint<16> flags, ap_uint<16> ns, ap_uint<32> aux0, ap_uint<64> ts,
                  ap_uint<32> aux1, ap_uint<16> ldrop) {
#pragma HLS INLINE
        mk_type = type; mk_sq = sq; mk_flags = flags; mk_ns = ns; mk_aux0 = aux0; mk_ts = ts; mk_aux1 = aux1; mk_ld = ldrop;
    };
    const ap_uint<64> ts_est = ts_est_r;
    bool ov = false; u9_b64_t ob; ob.data = 0; ob.keep = -1; ob.strb = -1; ob.last = 0;   // the one write to `out`
    bool bw = false; ap_uint<11> bw_a = 0; ap_uint<64> bw_d = 0;                        // the one write to `buf`
    const ap_uint<16> f_ts = tk_seen ? ap_uint<16>(U9_F_TSEST) : ap_uint<16>(0);

    if (ph == RM_IDLE) {
        if (rst_pend) {                                           // drop the queued TB payloads too
            c_pdrop += pq_n; pq_n = 0; pq_r = pq_w; rst_pend = false;
        } else {
            bool go = true;
            if (!tick.empty()) { own = O_TK; tkb = 0; }
            else if (!u6.empty()) own = O_U6;
            else if (!u8.empty() || !fp.empty()) { own = O_U8; fpsel = u8.empty(); }
            else if (!u7.empty()) own = O_U7;
            else if (!u5.empty()) own = O_U5;
            else if (pq_n != 0) own = O_PL;
            else if (st_pend) own = O_ST;
            else go = false;
            if (go) {
                n64 = 0; hi = false; q5 = 0; r5_b1 = false; r6_left = 0; r6_slot = false; r6_l1 = false; n7 = 0; g_off = 0; g_first = true;
                g_have_aux1 = false; g_aux1 = 0;
                if (own == O_PL) {
                    p_a = pq_a[pq_r]; p_len = pq_l[pq_r]; p_hd = pq_h[pq_r]; pq_r++; pq_n--; p_off = 0; ph = RM_PCMD;
                } else if (own == O_ST) {
                    st_pend = false;
                    mk(U9_T_STATS, 5, U9_F_FIRST | U9_F_LAST | f_ts, RM_ST_WORDS, 0, ts_est, 0, dr_all_r(15, 0));   // 72 words
                    ph = RM_END;
                } else ph = RM_COL;
            }
        }
    } else if (ph == RM_COL) {
        bool done = false, seg_full = false, drop = false;
        const bool nf1 = n64 >= RM_SEGW - 1;                      // full after one more word (from the register)
        if (rst_pend) { drop = true; }
        else if (own == O_TK) {
            u9_t128_t t;
            if (tick.read_nb(t)) {
                tk(128 * tkb + 127, 128 * tkb) = t.data; tkb++;
                if (t.last || tkb == 3) {
                    const ap_uint<384> x = tk;
                    tk_last = x; tk_seen = true; tk_cE = x(127, 64); cyc_tk = cyc; tk_hfn = x(153, 144);
                    ap_uint<32> a1 = 0; a1(9, 0) = x(137, 128); a1(14, 10) = x(142, 138);
                    mk(U9_T_SLOT_TICK, 4, U9_F_FIRST | U9_F_LAST, U9_TK_WORDS, 0, x(127, 64), a1, dr_all_r(15, 0));
                    ph = RM_END;
                }
            }
        } else if (own == O_U5) {
            if (q5 == 0) {
                u9_r256_t b;
                if (u5.read_nb(b)) {
                    b5 = b.data; l5 = b.last; bw = true; bw_a = n64; bw_d = b.data(63, 0); n64++; q5 = 1;
                    if (!r5_b1) {                                  // a record's first beat
                        ap_uint<2> kind = b.data(1, 0);
                        c_rc[0]++;
                        if (!g_have_aux1) { g_aux1 = 0; g_aux1(9, 0) = b.data(11, 2); g_aux1(14, 10) = b.data(16, 12); g_have_aux1 = true; }
                        if (kind == 1) {
                            ap_uint<20> pl = b.data(138, 119);
                            bool ack = !b.data[70];
                            if (ack && pl != 0) {
                                if (pq_n < RM_PQ) { pq_a[pq_w] = b.data(159, 139); pq_l[pq_w] = pl; pq_h[pq_w] = b.data(48, 17); pq_w++; pq_n++; }
                                else c_pdrop++;
                            }
                        }
                        r5_b1 = kind == 1 || kind == 3;
                    } else r5_b1 = false;
                }
            } else {
                bw = true; bw_a = n64; bw_d = b5(64 * q5 + 63, 64 * q5); n64++; q5++;
                // a group ends with each RECORD (2 beats; a 1-beat marker / unknown kind), not only at TLAST. ue_pdsch_ind sets TLAST
                // only on a slot's end-of-slot marker, which follows the slot's last TB decode: collecting up to it held this lane,
                // and with it every other lane, for the whole decode of the slot. The host reads as a beat stream (ue_fab.c carry;
                // u9_replay.py joins the lane's groups up to each marker), so smaller groups change nothing above the packet.
                if (q5 == 0) { if (l5 || !r5_b1) done = true; else if (nf1) seg_full = true; }
            }
        } else if (own == O_U6) {
            ap_uint<32> w;
            // d6: this word ends a slot record (registers only; r6_l1 implies r6_left == 1)
            const bool d6 = r6_l1 && r6_slot;
            const bool hi0 = hi;
            if (u6.read_nb(w)) {
                const bool isd0 = w(31, 24) == 0xD0, is51 = w(31, 24) == 0x51;
                const bool keep = r6_left != 0 || isd0 || is51;
                if (r6_left == 0) {
                    if (isd0) { r6_left = 15; r6_slot = false; c_rc[1]++; }
                    else if (is51) { r6_left = 7; r6_slot = true; c_rc[1]++; }
                    else { c_dr[1]++; loss[1] = true; }
                    r6_l1 = false;
                } else {
                    r6_l1 = r6_left == 2;
                    r6_left--;
                }
                done = d6;
                if (keep) {
                    // a pair of words, or the slot record's last word alone (odd count: upper half 0)
                    if (hi0 || d6) {
                        ap_uint<64> v = 0;
                        if (hi0) { v(31, 0) = stg; v(63, 32) = w; } else { v(31, 0) = w; }
                        hi = !hi0;
                        bw = true; bw_a = n64; bw_d = v; n64++;
                    } else { stg = w; hi = true; }
                }
                seg_full = keep && !d6 && hi0 && nf1;
            }
        } else if (own == O_U7) {
            ap_uint<64> w;
            if (u7.read_nb(w)) { bw = true; bw_a = n64; bw_d = w; n64++; n7++; if (n7 == urw) { done = true; c_rc[2]++; } }
        } else if (own == O_U8) {
            u9_b64_t w;
            if (fpsel ? fp.read_nb(w) : u8.read_nb(w)) {
                bw = true; bw_a = n64; bw_d = w.data; n64++;
                if (w.last) { done = true; if (!fpsel) c_rc[3]++; } else if (nf1) seg_full = true;
            }
        }
        if (drop) {                                                // FAB_RST RECORDS: the group is dropped
            if (own == O_U8 && fpsel) {
                c_fdr++;
                loss_f = true;
            } else if (own < 4) { c_dr[own(1, 0)]++; loss[own(1, 0)] = true; }
            c_pdrop += pq_n; pq_n = 0; pq_r = pq_w; rst_pend = false; ph = RM_IDLE;
        } else if (done || seg_full) { e_done = done; ph = RM_PREP; }
    } else if (ph == RM_PREP) {                                    // the collected group's header fields
        const bool done = e_done;
        const ap_uint<16> ns = own == O_U6 ? ap_uint<16>(2 * n64 - (hi ? 1 : 0)) : ap_uint<16>(2 * n64);
        const bool isf = own == O_U8 && fpsel;                     // the ULG_REC lane
        const bool lo = isf ? loss_f : loss[own(1, 0)];
        ap_uint<16> fl = (g_first ? U9_F_FIRST : 0) | (done ? U9_F_LAST : 0) | f_ts | (lo ? U9_F_LOSS : 0);
        if (isf) loss_f = false; else loss[own(1, 0)] = false;
        ap_uint<8> ty = isf ? U9_T_ULG_REC : own == O_U5 ? U9_T_TB_REC : own == O_U6 ? U9_T_DCI_REC : own == O_U7 ? U9_T_UL_STAT : U9_T_MEAS_REC;
        ap_uint<3> sq = isf ? 7 : own == O_U5 ? 0 : own == O_U6 ? 1 : own == O_U7 ? 2 : 3;
        mk(ty, sq, fl, ns, g_off, ts_est, g_aux1, isf ? ap_uint<16>(c_fdr(15, 0)) : ap_uint<16>(c_dr[own(1, 0)](15, 0)));
        g_ns = ns; g_last = done; rd = 0; ph = RM_END;
        if (!isf) { c_pk[own(1, 0)]++; c_w[own(1, 0)] += ns; }
    } else if (ph == RM_END) {                                     // the header from the registered fields
        ap_uint<32> aux3 = 0; aux3(15, 0) = mk_ld; aux3(31, 16) = jdd_r(15, 0);
        ap_uint<3> sq = mk_sq;
        h = u9_build_hdr(board_mac, host_mac, board_ip, host_ip, rec_port, U9_REC_PORT, mk_type, mk_flags, mk_ns, seq[sq],
                         mk_aux0, mk_ts, mk_aux1, cyc, aux3, ap_uint<16>(tk_hfn));
        seq[sq]++; hb = 0; rd = 0; ph = RM_HDR;
    } else if (ph == RM_HDR) {
        if (!out_afull) {
            ov = true; ob.data = h(64 * hb + 63, 64 * hb); hb++;
            if (hb == 10) ph = own == O_TK ? RM_TICK : own == O_ST ? RM_STATS : own == O_PL ? RM_PDAT : RM_BUF;
            rd = 0; p_ob = 0; pd_v = false; st_v = false;
        }
    } else if (ph == RM_BUF) {
        if (!out_afull) {
            const ap_uint<11> nb = (g_ns + 1) >> 1;
            const bool lw = rd + 1 == nb;
            ov = true; ob.data = buf[rd]; ob.keep = lw && g_ns[0] ? 0x0F : 0xFF; ob.strb = ob.keep; ob.last = lw; rd++;
            if (lw) {
                if (g_last) ph = RM_IDLE;
                else { g_off += ap_uint<32>(g_ns) << 2; g_first = false; n64 = 0; ph = RM_COL; }   // the group goes on
            }
        }
    } else if (ph == RM_TICK) {
        if (!out_afull) {
            const ap_uint<384> x = tk_last;
            ap_uint<32> wa = 0, wb = 0;
            switch ((int)rd) {
            case 0: wa = x(31, 0); wb = x(63, 32); break;
            case 1: wa = x(95, 64); wb = x(127, 96); break;
            case 2: wa(9, 0) = x(137, 128); wa(14, 10) = x(142, 138); wa(25, 16) = x(153, 144);
                    wb[0] = x[154]; wb[1] = x[155]; wb[2] = x[156]; break;
            case 3: wa = x(383, 352); wb = x(191, 160); break;
            case 4: wa = x(223, 192); wb = x(255, 224); break;
            case 5: wa = x(287, 256); wb = jdd_r; break;
            case 6: wa = jd_rst; wb = dr_all_r; break;
            default: wa = xc0; wb = xc1; break;
            }
            ov = true; ob.data = (wb, wa); ob.last = rd == 7; rd++;
            if (rd == 8) { ph = RM_IDLE; c_tk++; }
        }
    } else if (ph == RM_STATS) {
        if (st_v) {
            if (!out_afull) {
                ov = true; ob.data = st_wv; ob.last = rd == RM_ST_BEATS - 1; rd++; st_v = false;
                if (rd == RM_ST_BEATS) { ph = RM_IDLE; c_st++; }
            }
        } else {
            ap_uint<32> wv[2];
            for (int k = 0; k < 2; k++) {
                const int i = 2 * (int)rd + k;
                ap_uint<32> v = 0;
                const ap_uint<384> x = tk_last;
                if (i == 0) v = 1 | (RM_ST_WORDS << 16);
                else if (i == 1) v = cyc;
                else if (i == 2) v = x(383, 352);
                else if (i == 3) { v(9, 0) = x(137, 128); v(14, 10) = x(142, 138); v(25, 16) = x(153, 144); }
                else if (i == 4) v = x(319, 288);
                else if (i == 5) v = x(191, 160);
                else if (i == 6) v = x(223, 192);
                else if (i == 7) v = x(351, 320);
                else if (i == 8) v = x(255, 224);
                else if (i == 9) v = x(287, 256);
                else if (i < 40) v = jd_cnt(32 * (i - 10) + 31, 32 * (i - 10));
                else if (i < 56) { const int l = (i - 40) >> 2, k2 = (i - 40) & 3;
                    v = k2 == 0 ? c_pk[l] : k2 == 1 ? c_rc[l] : k2 == 2 ? c_dr[l] : c_w[l]; }
                else if (i == 56) v = c_ppk;
                else if (i == 57) v = c_pw;
                else if (i == 58) v = c_tk;
                else if (i == 59) v = c_st + 1;          // this packet included
                else if (i == 60) v = xc0;
                else if (i == 61) v = xc1;
                else if (i == 62) v = xc2;
                else if (i == 63) v = xc3;
                else if (i < 70) v = jd_ucnt(32 * (i - 64) + 31, 32 * (i - 64));   // UCI lane fwd/off/dead/fmt/seg/wd
                else if (i == 70) v = fk_ev;                                        // TB events to ue_fack
                else if (i == 71) v = fk_drop;                                      // TB events dropped (FIFO full)
                else v = fp_st(32 * (i - 72) + 31, 32 * (i - 72));                // F-PUSCH path counters
                wv[k] = v;
            }
            st_wv = (wv[1], wv[0]); st_v = true;
        }
    } else if (ph == RM_PCMD) {
        // one DataMover command per packet: <= U9_PLSEG bytes, not across the ring's end (two clocks: address, then size)
        const ap_uint<22> ring = pl_ring == 0 ? ap_uint<22>(0x200000) : pl_ring;
        pc_a = (ap_uint<22>(p_a) + p_off) & (ring - 1);
        pc_rem = p_len - p_off;
        ph = RM_PCMD2;
    } else if (ph == RM_PCMD2) {
        const ap_uint<22> ring = pl_ring == 0 ? ap_uint<22>(0x200000) : pl_ring;
        pc_te = ring - pc_a;
        pc_s1 = pc_rem > U9_PLSEG ? ap_uint<22>(U9_PLSEG) : pc_rem;
        ph = RM_PCMD3;
    } else if (ph == RM_PCMD3) {
        const ap_uint<22> seg = pc_s1 > pc_te ? pc_te : pc_s1;
        const ap_uint<16> ns = (seg + 3) >> 2;
        // at most one command outstanding (the next one only after this segment's data is out): a plain write
        dm_cmd.write(u9_dm_cmd(pl_base + pc_a, ap_uint<23>(ns) << 2, 0));
        const bool lastp = seg == pc_rem;
        mk(U9_T_TB_REC, 6, U9_F_PAYLOAD | (p_off == 0 ? U9_F_FIRST : 0) | (lastp ? U9_F_LAST : 0) | f_ts, ns, p_off, ts_est, p_hd,
           c_dr[0](15, 0));
        p_seg = seg; g_ns = ns; ph = RM_END; c_ppk++; c_pw += ns;
    } else if (ph == RM_PDAT) {
        const ap_uint<11> nb = (g_ns + 1) >> 1;
        if (!pd_v) { u9_t128_t d; if (dm_dat.read_nb(d)) { pd = d.data; pd_v = true; pd_hi = false; } }
        else if (!out_afull) {
            const bool lw = p_ob + 1 == nb;
            ov = true; ob.data = pd_hi ? ap_uint<64>(pd(127, 64)) : ap_uint<64>(pd(63, 0));
            ob.keep = lw && g_ns[0] ? 0x0F : 0xFF;
            ob.strb = ob.keep; ob.last = lw; p_ob++;
            if (pd_hi || lw) pd_v = false;          // the beat's high half is dropped after the last word
            pd_hi = !pd_hi;
            if (lw) {
                p_off += p_seg;
                ph = p_off == p_len ? ap_uint<4>(RM_IDLE) : ap_uint<4>(RM_PCMD);
            }
        }
    }
    ts_est_r = tk_cE + ap_uint<64>(ap_uint<32>(cyc - cyc_tk) >> 1); dr_all_r = dr_all; jdd_r = jd_bad + rxp_jdrop;
    if (bw) buf[bw_a] = bw_d;
    if (ov) out.write(ob);
    cyc++;

    ap_uint<512> k = 0;
    for (int l = 0; l < 4; l++) {
        k(128 * l + 31, 128 * l) = c_pk[l]; k(128 * l + 63, 128 * l + 32) = c_rc[l];
        k(128 * l + 95, 128 * l + 64) = c_dr[l]; k(128 * l + 127, 128 * l + 96) = c_w[l];
    }
    rm_cnt = k;
    ap_uint<32> s = 0; s(2, 0) = ph(2, 0); s[14] = ph[3]; s(5, 3) = own; s(11, 6) = pq_n; s[12] = st_pend; s[13] = tk_seen;
    s(31, 16) = c_pdrop(15, 0);
    state = s;

    // the last value of an ap_vld output is kept
    if (rd_np1_vld) k_np1 = rd_np1;
    if (rd_np2_vld) k_np2 = rd_np2;
    if (eq_lvl_vld) k_lvl = eq_lvl;
    if (eq_nre_vld) k_nre = eq_nre;
    if (eq_nbeats_vld) k_nbeats = eq_nbeats;
    if (eq_gerr_vld && eq_gerr) k_gerr++;
    if (rd_done) k_rd++;
    if (ch_done) k_ch++;
    if (eq_done) k_eq++;
    k_nsym = cbtap_nsym; k_nrd = cbrd_nrd;
    if (dm_sts_vld) { k_dmn++; k_dmlast = dm_sts; if (!dm_sts[7] || dm_sts(6, 4) != 0) k_dmbad++; }
    if (dm_err) k_dmerr = true;
    ap_uint<32> lv = 0;
    lv[0] = rd_idle; lv[1] = ch_idle; lv[2] = eq_idle; lv[3] = k_dmerr; lv(7, 4) = rarb_cgnt; lv(15, 8) = rarb_cgseq;
    lv(17, 16) = rarb_mbank; lv(19, 18) = pdisp_fbank; lv(31, 24) = k_dmlast;
    k_live = lv;
    x_rd_np1 = k_np1; x_rd_np2 = k_np2; x_eq_lvl = k_lvl; x_eq_nre = k_nre; x_eq_nbeats = k_nbeats; x_eq_gerr = k_gerr;
    x_rd_n = k_rd; x_ch_n = k_ch; x_eq_n = k_eq; x_nsym = k_nsym; x_nrd = k_nrd; x_live = k_live; x_dm_n = k_dmn;
    x_dm_bad = k_dmbad;
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)   // (UE_NO_COMPAT: Vitis co-simulation of the top)
void ue_recmux(hls::stream<u9_r256_t> &u5, hls::stream<ap_uint<32> > &u6, hls::stream<ap_uint<64> > &u7,
               hls::stream<u9_b64_t> &u8, hls::stream<u9_t128_t> &tick, hls::stream<ap_uint<72> > &dm_cmd,
               hls::stream<u9_t128_t> &dm_dat, hls::stream<u9_b64_t> &out, ap_uint<1> out_afull,
               ap_uint<48> board_mac, ap_uint<48> host_mac, ap_uint<32> board_ip, ap_uint<32> host_ip,
               ap_uint<16> rec_port, ap_uint<32> pl_base, ap_uint<22> pl_ring, ap_uint<4> ul_rec_words,
               ap_uint<32> ms_div, ap_uint<960> jd_cnt, ap_uint<32> stats_ctl, ap_uint<1> rst_rec,
               ap_uint<32> rxp_jdrop, ap_uint<32> xc0, ap_uint<32> xc1, ap_uint<32> xc2, ap_uint<32> xc3,
               ap_uint<512> &rm_cnt, ap_uint<32> &state)
{
    ap_uint<32> o[14];
    static hls::stream<u9_b64_t> fp_none;   // no ULG_REC lane in the old call form
    ue_recmux(u5, u6, u7, u8, tick, dm_cmd, dm_dat, out, out_afull, board_mac, host_mac, board_ip, host_ip, rec_port, pl_base,
              pl_ring, ul_rec_words, ms_div, jd_cnt, stats_ctl, rst_rec, rxp_jdrop, xc0, xc1, xc2, xc3, rm_cnt, state,
              0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
              o[0], o[1], o[2], o[3], o[4], o[5], o[6], o[7], o[8], o[9], o[10], o[11], o[12], o[13], 0, 0, 0, fp_none, 0);
}
#endif
