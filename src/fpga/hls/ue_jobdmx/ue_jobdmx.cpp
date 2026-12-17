// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_jobdmx.cpp: Demultiplexes the software's job messages to the stages of the fabric.
#include "../common/ue_u9msg.h"
#define U9_T_UCI_JOB 0x1D    // h->b  F-ACK UCI_JOB (one message per frame, see above)
#define U9_UCI_H0 0x46
#define U9_T_UL_STAGE 0x1E  // h->b F-PUSCH UL_STAGE
#define U9_STG_H0 0x47

// threshold: >= 16 words free, more than this core's output overshoot. A word is written only while its lane's afull
// is 0, with a plain write that therefore never waits: a failing write_nb on an AXIS port can freeze a free-running
// HLS pipeline in RTL, which would let one stuck stage stall every lane.
#define JD_FULL(l) (lane_afull[l] == 1)
#define JB 512                 // frame buffer: 512 x 128 bit (frame bytes 32 ..)
#define P_RX 0
#define P_DEC 1
#define P_FWD 2
#define P_CLOSE 3
#define P_END 4               // one clock after a frame's last word: counters, UL job end / closure

void ue_jobdmx(hls::stream<u9_j128_t> &in, ap_uint<1> grid_v, ap_uint<8> slot_g,
               hls::stream<u9_b64_t> &l_pd, hls::stream<u9_b32_t> &l_pc, hls::stream<u9_b64_t> &l_ul,
               hls::stream<u9_b64_t> &l_ms, hls::stream<u9_b64_t> &l_rp, hls::stream<u9_b64_t> &l_uci,
               hls::stream<u9_b64_t> &l_stg,
               ap_uint<5> &fab_en, ap_uint<6> &rst_o, ap_uint<1> &replay_mode, ap_uint<64> &ul_ts,
               ap_uint<32> &stats_ctl, ap_uint<960> &jd_cnt, ap_uint<32> wd_lim, ap_uint<32> srst_seq,
               ap_uint<32> &state, ap_uint<7> lane_afull, ap_uint<192> &jd_ucnt, ap_uint<192> &jd_scnt)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=in
#pragma HLS INTERFACE mode=ap_none port=grid_v
#pragma HLS INTERFACE mode=ap_none port=slot_g
#pragma HLS INTERFACE mode=ap_none port=lane_afull
#pragma HLS INTERFACE mode=axis port=l_pd
#pragma HLS INTERFACE mode=axis port=l_pc
#pragma HLS INTERFACE mode=axis port=l_ul
#pragma HLS INTERFACE mode=axis port=l_ms
#pragma HLS INTERFACE mode=axis port=l_rp
#pragma HLS INTERFACE mode=axis port=l_uci
#pragma HLS INTERFACE mode=axis port=l_stg
#pragma HLS INTERFACE mode=ap_none port=fab_en
#pragma HLS INTERFACE mode=ap_none port=rst_o
#pragma HLS INTERFACE mode=ap_none port=replay_mode
#pragma HLS INTERFACE mode=ap_none port=ul_ts
#pragma HLS INTERFACE mode=ap_none port=stats_ctl
#pragma HLS INTERFACE mode=ap_none port=jd_cnt
#pragma HLS INTERFACE mode=ap_none port=jd_ucnt
#pragma HLS INTERFACE mode=ap_none port=jd_scnt
#pragma HLS INTERFACE mode=s_axilite port=wd_lim bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=srst_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<128> buf[JB];
#pragma HLS BIND_STORAGE variable=buf type=ram_s2p impl=bram
#pragma HLS DEPENDENCE variable=buf inter false
    static ap_uint<3> ph = P_RX;
    static ap_uint<10> wa = 0, nbeat = 0, rd = 0;
    static bool bad = false;
    // header fields of the stored frame
    static ap_uint<8> f_type = 0; static ap_uint<16> f_flags = 0, f_ns = 0, f_magic = 0;
    static ap_uint<8> f_ver = 0; static ap_uint<24> f_ofs = 0, f_tot = 0; static ap_uint<64> f_ts = 0;
    static ap_uint<8> r_id = 0; static ap_uint<64> r_a0 = 0; static ap_uint<32> r_a1 = 0;
    static ap_uint<64> p_w0 = 0, p_w1 = 0, p_w2 = 0;              // first payload words (checks)
    // forwarding
    static ap_uint<3> lane = 0;                                   // 0 PD, 1 PC, 2 UL, 3 MS, 4 RP, 5 UCI
    // fetch side: buffer beats -> words into a 2-word queue (decided on the registered fill level only)
    static ap_uint<128> fcur = 0; static bool fcur_v = false; static ap_uint<2> f_sub = 0;
    static ap_uint<13> f_left = 0;                                // words of the frame still to fetch
    static ap_uint<3> zpre = 0;                                   // leading zero words (replay header bytes 0-31)
    static ap_uint<64> q_w[2]; static bool q_l[2]; static ap_uint<2> q_n = 0; static ap_uint<1> q_h = 0, q_t = 0;
#pragma HLS ARRAY_PARTITION variable=q_w complete
#pragma HLS ARRAY_PARTITION variable=q_l complete
    static bool q_z0[2], q_z1[2], q_z2[2];                        // the word's len field [23:8] == 0 / 1 / 2 (UL framing)
#pragma HLS ARRAY_PARTITION variable=q_z0 complete
#pragma HLS ARRAY_PARTITION variable=q_z1 complete
#pragma HLS ARRAY_PARTITION variable=q_z2 complete
    static bool wd_due = false;
    static bool l_pc32 = false, l_isrp = false; static ap_uint<2> f_wsub = 1;   // lane class (registered at P_DEC)
    static bool l_issg = false;                                   // the stage lane (registered at P_DEC)
    static bool l_isuc = false;                                   // the UCI lane (registered at P_DEC)
    static bool f_atw = false;                                    // f_sub == f_wsub (registered: the beat's last word)
    // decision flags, computed while the frame is received (keeps P_DEC short)
    static bool k_hdr = false, k_p112 = false, k_p16 = false, k_pcsz = false, k_p8 = false, k_p24 = false;
    static bool k_single = false, k_totmax = false, k_le = false, k_eq = false, k_ofs0 = false, k_cont = false;
    static bool k_u6 = false, k_uh = false, k_nd = false; static ap_uint<24> k_newofs = 0;
    static bool k_ps = false, k_sg = false;                       // stage length class (beat 1), h0 magic (beat 3)
    static bool k_pu = false, k_uc = false;                       // UCI length class (beat 1), UCI h0 + length (beat 3)
    static bool u_last = false;
    static ap_uint<32> stall = 0;
    // UL lane framing
    static bool u_open = false, redec = false; static ap_uint<24> u_ofs = 0, u_tot = 0;
    static ap_uint<17> d_left = 0; static bool d_in = false, d_hdr = false; static ap_uint<4> nd_rem = 0;
    static bool dl1 = false, dl2 = false, nd0 = true;            // d_left == 1, d_left == 2, nd_rem == 0 (registered)
    static ap_uint<4> c_left = 0; static bool c_early = false;
    // switches
    static ap_uint<5> en = 0, en_p = 0; static bool en_pv = false;
    static bool rpm = false, rpm_p = false, rpm_pv = false;
    static ap_uint<8> sg_prev = 0;
    static ap_uint<6> rst_m = 0; static ap_uint<6> rst_cnt = 0;
    static bool dead[4] = {false, false, false, false};
#pragma HLS ARRAY_PARTITION variable=dead complete
    static bool dead_s = false;                                   // stage lane dead (watchdog)
    static bool dead_u = false;                                   // UCI lane dead (watchdog)
    static ap_uint<16> st_per = 1000; static ap_uint<8> st_once = 0;
    static ap_uint<64> ults = 0;
    static ap_uint<32> srst_prev = 0;
    // counters
    static ap_uint<32> c_in = 0, c_bad = 0, c_reg = 0, c_rp = 0, c_unk = 0, c_rst = 0;
    static ap_uint<32> c_fwd[4], c_off[4], c_dead[4], c_fmt[4], c_seg[4], c_wd[4];
#pragma HLS ARRAY_PARTITION variable=c_fwd complete
#pragma HLS ARRAY_PARTITION variable=c_off complete
#pragma HLS ARRAY_PARTITION variable=c_dead complete
#pragma HLS ARRAY_PARTITION variable=c_fmt complete
#pragma HLS ARRAY_PARTITION variable=c_seg complete
#pragma HLS ARRAY_PARTITION variable=c_wd complete
    static ap_uint<32> cs_fwd = 0, cs_off = 0, cs_dead = 0, cs_fmt = 0, cs_seg = 0, cs_wd = 0;   // stage lane
    static ap_uint<32> cu_fwd = 0, cu_off = 0, cu_dead = 0, cu_fmt = 0, cu_seg = 0, cu_wd = 0;   // UCI lane

    // ---- soft reset (AXI-Lite sequence) ----
    if (srst_seq != srst_prev) {
        ph = P_RX; wa = 0; u_open = false; redec = false; stall = 0; q_n = 0; q_h = 0; q_t = 0; f_left = 0; fcur_v = false;
        for (int i = 0; i < 4; i++) dead[i] = false;
        dead_u = false;
        dead_s = false;
    }
    srst_prev = srst_seq;

    // ---- slot boundary: pending switches ----
    const bool u_rsth = rst_m[U9_L_UL];                           // the UL reset pulse is high: no l_uci word
    const bool sb = slot_g != sg_prev || !grid_v;
    sg_prev = slot_g;
    ap_uint<6> rst_new = 0;
    if (sb && en_pv) {
        ap_uint<5> off = en & ~en_p;
        rst_new(3, 0) = off(3, 0);                                // a lane switched off: flush its stage
        en = en_p;
        en_pv = false;
    }
    if (sb && rpm_pv) { rpm = rpm_p; rpm_pv = false; }

    // ---- one action per clock: receive a beat, decide, forward (fetch + emit), end a frame, close a UL job ----
    // Timing (d8_clk 4.07 ns): the decision's compares are registered flags taken while the frame comes in; the
    // forward path is split into a fetch stage (buffer -> 2-word queue) and an emit stage (queue -> lane, UL framing
    // from registered flags); a frame's end is handled one clock after its last word (P_END).
    if (ph == P_RX) {
        u9_j128_t b;
        if (in.read_nb(b)) {
            ap_uint<128> d = b.data;
            if (wa < JB) buf[wa] = d;
            if (wa == 0) { k_hdr = d(95, 80) == 0x5155 && d(103, 96) == 1; f_type = d(111, 104); f_flags = d(127, 112); }
            if (wa == 1) {
                const ap_uint<16> ns = d(15, 0);
                f_ns = ns; f_ts(47, 0) = d(127, 80);
                k_p112 = ns == U9_PDSCH_JOB_B / 4; k_p16 = ns == U9_MEAS_JOB_B / 4;
                k_pcsz = ns >= 4 && ns <= U9_PDCCH_JOB_MAXB / 4; k_p8 = ns[0] == 0 && ns != 0; k_p24 = ns >= 6;
                k_pu = ns >= 10 && ns <= 26 && ns[0] == 0;               // 5..13 words of 64 bit
                k_ps = ns >= 4 && ns[0] == 0;                            // >= 2 whole words of 64 bit
            }
            if (wa == 2) {
                const ap_uint<24> ofs = d(39, 16), tot = d(71, 48), P = ap_uint<24>(f_ns) << 2;
                const ap_uint<25> e = ap_uint<25>(ofs) + P;
                f_ts(63, 48) = d(15, 0); f_ofs = ofs; f_tot = tot;
                k_single = f_flags[0] && f_flags[1] && ofs == 0 && P == tot;
                k_totmax = tot <= U9_UL_JOB_MAXB; k_le = e <= tot; k_eq = e == tot; k_ofs0 = ofs == 0;
                k_cont = ofs == u_ofs && tot == u_tot; k_newofs = e(23, 0);
            }
            if (wa == 3) {
                r_id = d(71, 64); r_a0(31, 0) = d(127, 96);
                k_u6 = d(31, 0) == U9_U6_MAGIC && d(111, 96) == f_ns;            // job word 0 magic, H3 = words
                k_uh = d(7, 0) == 0x40 && d(23, 8) == 2; k_nd = d(82, 79) <= 8;   // UL header 0x40 len 2, n_desc <= 8
                {
                    const ap_uint<4> nb = d(19, 16);
                    k_uc = d(7, 0) == U9_UCI_H0 && nb <= 8 && d(15, 8) == ap_uint<8>(nb + 4) && f_ns(4, 1) == ap_uint<4>(nb + 5);
                }
                k_sg = d(7, 0) == U9_STG_H0;                                         // UL_STAGE h0
            }
            if (wa == 4) { r_a0(63, 32) = d(31, 0); r_a1 = d(63, 32); }
            if (b.last) { bad = b.user[0] == 1 || wa >= JB || wa < 2; nbeat = wa + 1; wa = 0; ph = P_DEC; c_in++; }
            else if (wa < JB) wa++;
            else wa = JB;
        }
    } else if (ph == P_DEC) {
        const bool first = f_flags[0], lastf = f_flags[1];
        ap_uint<3> ln = 0; ap_uint<13> nw = 0; bool go = false;
        ph = P_RX; rd = 3; zpre = 0; stall = 0; wd_due = false;
        if (!k_hdr || bad) { c_bad++; }
        else if (f_type == U9_T_REG) {
            c_reg++;
            if (r_id == U9_REG_STREAM2) { rpm_p = r_a0[U9_S2_REPLAY]; rpm_pv = true; }
            else if (r_id == U9_REG_FAB_EN) { en_p = r_a0(4, 0); en_pv = true; }
            else if (r_id == U9_REG_FAB_RST) {
                rst_new = rst_new | r_a0(5, 0); c_rst++;
                for (int i = 0; i < 4; i++) if (r_a0[i]) dead[i] = false;
                if (r_a0[U9_L_UL]) { u_open = false; dead_u = false; dead_s = false; }
            } else if (r_id == U9_REG_STATS) { st_per = r_a0(15, 0); if (r_a1[0]) st_once++; }
        } else if (f_type == U9_T_PDSCH_JOB) {
            if (!k_single || !k_p112) c_fmt[0]++;
            else if (!en[0]) c_off[0]++;
            else if (dead[0]) c_dead[0]++;
            else { go = true; ln = 0; nw = U9_PDSCH_JOB_B / 8; }
        } else if (f_type == U9_T_PDCCH_JOB) {
            if (!k_single || !k_pcsz || !k_u6) c_fmt[1]++;
            else if (!en[1]) c_off[1]++;
            else if (dead[1]) c_dead[1]++;
            else { go = true; ln = 1; nw = f_ns;
            }
        } else if (f_type == U9_T_MEAS_JOB) {
            if (!k_single || !k_p16) c_fmt[2]++;
            else if (!en[2]) c_off[2]++;
            else if (dead[2]) c_dead[2]++;
            else { go = true; ln = 3; nw = 2; }
        } else if (f_type == U9_T_UL_JOB) {
            const bool fr_ok = k_p8 && k_totmax && k_le && (lastf || !k_eq) && (!lastf || k_eq);
            const bool hdr_desc_ok = k_uh && k_nd && k_p24;
            if (!fr_ok) { c_fmt[3]++; if (u_open) { u_open = false; ph = P_CLOSE; c_seg[3]++; } }
            else if (!en[3]) { c_off[3]++; u_open = false; }
            else if (dead[3]) { c_dead[3]++; u_open = false; }
            else if (first) {
                if (u_open) { c_seg[3]++; u_open = false; ph = P_CLOSE; redec = true; }   // the open job was cut: close it, then this frame again
                else if (!hdr_desc_ok || !k_ofs0) { c_fmt[3]++; }
                else {
                    u_open = true; u_ofs = k_newofs; u_tot = f_tot; u_last = k_eq;
                    d_in = false; d_left = 0; d_hdr = true; nd_rem = 0; nd0 = true; dl1 = false; dl2 = false;
                    ults = f_ts; go = true; ln = 2; nw = f_ns >> 1;
                }
            } else {
                bool ofs_ok = u_open && k_cont;
                if (!ofs_ok) { c_seg[3]++; if (u_open) { u_open = false; ph = P_CLOSE; } }
                else { u_ofs = k_newofs; u_last = k_eq; go = true; ln = 2; nw = f_ns >> 1; }
            }
        } else if (f_type == U9_T_UCI_JOB) {                         // one UCI_JOB message per frame
            if (!k_single || !k_pu || !k_uc) cu_fmt++;
            else if (!en[U9_L_UL]) cu_off++;                          // shares FAB_EN UL
            else if (dead_u) cu_dead++;
            else { go = true; ln = 5; nw = f_ns >> 1;
            }
        } else if (f_type == U9_T_UL_STAGE) {                       // one UL_STAGE message per frame
            if (!k_single || !k_ps || !k_sg) cs_fmt++;
            else if (!en[U9_L_UL]) cs_off++;                          // shares FAB_EN UL
            else if (dead_s) cs_dead++;
            else { go = true; ln = 6; nw = f_ns >> 1;
            }
        } else if (f_type == U9_T_RE_REPLAY) {
            c_rp++;
            if (rpm && f_ns[0] == 0 && f_ns != 0) { go = true; ln = 4; nw = 10 + (f_ns >> 1); rd = 0; zpre = 4; }
        } else c_unk++;
        if (go) { lane = ln; f_left = nw; fcur_v = false; f_sub = 0; q_n = 0; q_h = 0; q_t = 0; ph = P_FWD;
                  l_pc32 = ln == 1; l_isrp = ln == 4; l_isuc = ln == 5; l_issg = ln == 6; f_wsub = ln == 1 ? 3 : 1; f_atw = false; }
        if (ph == P_CLOSE) { c_left = nd_rem + (d_in && d_hdr ? 1 : 0); }
    } else if (ph == P_FWD) {
        // fetch: one word into the queue when it has room (registered fill level: no path from the emit side)
        bool push = false; ap_uint<64> pw = 0; bool p_last = false;
        if (f_left != 0 && q_n != 2) {
            if (zpre != 0) { zpre--; }
            else {
                ap_uint<128> c = fcur; ap_uint<10> rdn = rd;
                if (!fcur_v) { c = buf[rd]; fcur = c; rdn = rd + 1; rd = rdn; }
                if (l_pc32) pw = f_sub == 0 ? ap_uint<64>(c(31, 0)) : f_sub == 1 ? ap_uint<64>(c(63, 32)) :
                                    f_sub == 2 ? ap_uint<64>(c(95, 64)) : ap_uint<64>(c(127, 96));
                else pw = f_sub[0] ? ap_uint<64>(c(127, 64)) : ap_uint<64>(c(63, 0));
                if (l_isrp && rdn == 1 && f_sub == 1) pw(47, 40) = U9_T_RE_DL;                  // replay: type byte 45
                const bool wrap = f_atw;
                f_atw = !wrap && ap_uint<2>(f_sub + 1) == f_wsub;
                f_sub = wrap ? ap_uint<2>(0) : ap_uint<2>(f_sub + 1);
                fcur_v = !wrap;
            }
            push = true; p_last = f_left == 1; f_left--;
        }
        // emit: the queue's head word to the lane while its FIFO has room
        bool pop = false;
        if (q_n != 0) {
            const ap_uint<64> w = q_w[q_h]; const bool fl = q_l[q_h];
            bool ok = false;
            if (lane == 2) {                                          // UL framing from registered flags
                const bool isH = !d_in;
                const ap_uint<16> len = w(23, 8);
                bool tl = isH ? q_z0[q_h] : dl1;
                const bool extra = !d_hdr && !d_in && nd0;            // words after the last descriptor: dropped
                ok = extra || !JD_FULL(2);
                if (ok && !extra) { u9_b64_t o; o.data = w; o.keep = -1; o.strb = -1; o.last = tl; l_ul.write(o); }
                if (ok) {
                    if (extra) { if (fl) c_fmt[3]++; }
                    else {
                        const bool dl2o = dl2, nd0o = nd0, dh = d_hdr; const ap_uint<4> ndo = nd_rem;
                        if (isH) { d_in = !tl; d_left = len; dl1 = q_z1[q_h]; dl2 = q_z2[q_h]; }
                        else { dl1 = dl2o; dl2 = d_left == 3; d_left = d_left - 1; if (tl) d_in = false; }
                        if (dh && !isH && dl2o) { nd_rem = w(18, 15); nd0 = w(18, 15) == 0; }   // header p0: n_desc
                        if (tl) {
                            if (dh && !isH) d_hdr = false;                // the header's last word
                            else if (!dh && !nd0o) { nd0 = ndo == 1; nd_rem = ndo - 1; }
                        }
                    }
                }
            } else if (lane == 1) {
                ok = !JD_FULL(1);
                if (ok) { u9_b32_t o; o.data = w(31, 0); o.keep = -1; o.strb = -1; o.last = fl; l_pc.write(o); }
            } else {
                ok = !JD_FULL(lane);
                if (l_isuc && u_rsth) ok = false;                     // nothing into l_uci during the UL reset pulse
                if (l_issg && u_rsth) ok = false;                     // nothing into l_stg during the UL reset pulse
                if (ok) {
                    u9_b64_t o; o.data = w; o.keep = -1; o.strb = -1; o.last = fl;
                    if (lane == 0) l_pd.write(o); else if (lane == 3) l_ms.write(o); else if (l_isuc) l_uci.write(o); else if (l_issg) l_stg.write(o); else l_rp.write(o);
                }
            }
            if (ok) { pop = true; stall = 0; wd_due = false; if (fl) ph = P_END; }
            else if (wd_due) {                                        // watchdog: the lane's consumer is stuck
                const ap_uint<2> li = lane == 0 ? 0 : lane == 1 ? 1 : lane == 2 ? 3 : 2;
                if (l_isuc) {                                         // only the UCI lane dies
                    dead_u = true;
                    cu_wd++;
                } else if (l_issg) {                                  // only the stage lane dies
                    dead_s = true;
                    cs_wd++;
                } else if (lane != 4) { dead[li] = true; c_wd[li]++; }
                if (lane == 2) u_open = false;
                ph = P_RX; stall = 0; wd_due = false; f_left = 0;
            } else { wd_due = stall >= wd_lim; stall++; }
        }
        if (ph != P_FWD) { q_n = 0; q_h = 0; q_t = 0; }
        else {
            if (push) { q_w[q_t] = pw; q_l[q_t] = p_last; const ap_uint<16> pl = pw(23, 8);
                        q_z0[q_t] = pl == 0; q_z1[q_t] = pl == 1; q_z2[q_t] = pl == 2; q_t = q_t + 1; }
            if (pop) q_h = q_h + 1;
            q_n = q_n + (push ? 1 : 0) - (pop ? 1 : 0);
        }
    } else if (ph == P_END) {
        ph = P_RX;
        if (lane == 0) c_fwd[0]++; else if (lane == 1) c_fwd[1]++; else if (lane == 3) c_fwd[2]++;
        else if (l_isuc) cu_fwd++;
        else if (l_issg) cs_fwd++;
        if (lane == 2 && u_last) {                                    // the UL job's last segment is out
            u_open = false;
            if (d_in || d_hdr || !nd0) { c_fmt[3]++; c_left = nd_rem + (d_in && d_hdr ? 1 : 0); ph = P_CLOSE; }
            else c_fwd[3]++;
        }
    } else if (ph == P_CLOSE) {
        // close a cut UL job: one zero word with TLAST per missing descriptor, the first ends the cut descriptor (ue_ul_job
        // consumes one descriptor per TLAST); a cut header (H, p0 sent) takes one zero word more as its p1
        bool done = c_left == 0;
        if (!done) {
            if (!JD_FULL(2)) { u9_b64_t o; o.data = 0; o.keep = -1; o.strb = -1; o.last = 1; l_ul.write(o); stall = 0; wd_due = false;
                               done = c_left == 1; c_left--; }
            else if (wd_due) { dead[3] = true; c_wd[3]++; done = true; redec = false; }
            else { wd_due = stall >= wd_lim; stall++; }
        }
        if (done) { ph = redec ? P_DEC : P_RX; redec = false; d_in = false; d_hdr = false; nd_rem = 0; nd0 = true; stall = 0; wd_due = false; }
    }

    // ---- reset pulses ----
    if (rst_new[U9_L_UL] && !u_rsth && ph == P_FWD && l_isuc) cu_seg++;
    if (rst_new[U9_L_UL] && !u_rsth && ph == P_FWD && l_issg) cs_seg++;
    if (rst_new != 0) { rst_m = rst_m | rst_new; rst_cnt = 32; }
    else if (rst_cnt != 0) { rst_cnt--; if (rst_cnt == 0) rst_m = 0; }

    fab_en = en; rst_o = rst_m; replay_mode = rpm ? 1 : 0; ul_ts = ults;
    stats_ctl = (st_once, st_per);
    ap_uint<960> k = 0;
    k(31, 0) = c_in; k(63, 32) = c_bad; k(95, 64) = c_reg; k(127, 96) = c_rp; k(159, 128) = c_unk; k(191, 160) = c_rst;
    for (int i = 0; i < 4; i++) {
        const int b = 192 + 192 * i;
        k(b + 31, b) = c_fwd[i]; k(b + 63, b + 32) = c_off[i]; k(b + 95, b + 64) = c_dead[i];
        k(b + 127, b + 96) = c_fmt[i]; k(b + 159, b + 128) = c_seg[i]; k(b + 191, b + 160) = c_wd[i];
    }
    jd_cnt = k;
    jd_ucnt = (cu_wd, cu_seg, cu_fmt, cu_dead, cu_off, cu_fwd);
    jd_scnt = (cs_wd, cs_seg, cs_fmt, cs_dead, cs_off, cs_fwd);
    ap_uint<32> s = 0; s(2, 0) = ph; s(7, 3) = en; s[8] = rpm; s[9] = u_open; s(13, 10) = nd_rem;
    s[16] = dead[0]; s[17] = dead[1]; s[18] = dead[2]; s[19] = dead[3]; s[20] = dead_u; s[21] = dead_s;
    state = s;
}
