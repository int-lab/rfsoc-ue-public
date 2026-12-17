// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_rarb.cpp: Arbiter of the resource-element ring's read port.
#include "ue_rarb.h"

static inline ap_uint<32> sat_inc(ap_uint<32> v) {
#pragma HLS INLINE
    return v == 0xFFFFFFFF ? v : ap_uint<32>(v + 1);
}

#ifndef __SYNTHESIS__
long ra_dbg_mism = 0, ra_dbg_valid = 0;
long ra_dbg_lo = -1, ra_dbg_hi = -1, ra_dbg_clk = 0;   // C sim only: state print window (debug)   // C sim only: registered verdicts that differ from rb_check on the inputs
#endif

// Every clock
//   - the inputs are registered (r_*: the decisions of clock T use the inputs of clock T - 1, like any registered
//     interface: one clock more on every answer and on the release);
//   - the rule runs in three stages on the raw inputs: A registers them with the linear slot numbers and the MEAS
//     need mask, B does the per-bank compares (rb_b), C the verdicts (rb_c);
//   - a verdict is used only if every input it depends on (tags, wr_bank, both request words, the guards) was the
//     same in the 3 clocks from stage A to the decision (snapshot compare, registered: vok), and for M only if the
//     held job word is at least 5 clocks old (m_age; its need mask has two register stages of its own): so
//     each decision is exactly rb_check on the registered inputs
//     of its own clock (checked in C sim: ra_dbg_mism);
//   - the counters add increments registered in the clock before (inc_*), not in the decision clock.
void ra_tick(const ra_in &i, hls::stream<ra_mjob_t> &m_job, bool m_avail, ra_out &o) {
#pragma HLS INLINE
    // ---- state
    static ap_uint<2> owner = 0, obank = 0;                 // port lent to: 0 none, 1 P, 2 M, 3 C
    static ap_uint<8> d0 = 0;                               // the owner's done count at the grant
    static ap_uint<8> p_ans = 0, c_ans = 0;                 // last answered request numbers
    static ap_uint<4> p_g = 0, c_g = 0;
    static bool m_have = false;
    static ap_uint<3> m_age = 0;                            // clocks since the held MEAS job came in (saturates at 5)
    static ap_uint<14> m_need = 0, m_imask = 0;            // ra_meas_need(m_jw) in two registered steps
    static ap_uint<15> m_fs = 0, m_fs0 = 0;
    static bool m_im = false;
    static ap_uint<4> m_l0 = 0;
    static ap_uint<5> m_l1 = 0;
    static ra_mjob_t m_jw = 0, m_go_r = 0;
    static ap_uint<2> m_bank_r = 0;
    static ap_uint<8> m_go_s = 0, m_lost_s = 0;
    static ap_uint<64> m_lost_r = 0;
    static ap_uint<32> wt[3] = {0, 0, 0}, gw[3] = {0, 0, 0};   // clocks pending; clocks GO-able but not lent
#pragma HLS ARRAY_PARTITION variable = wt complete
#pragma HLS ARRAY_PARTITION variable = gw complete
    // the decision's inputs, prepared in the clock before: ve_r = the verdict to act on (LATE when a WAIT timed
    // out: tmo_r), u_r = the verdict is usable (v_r = the raw verdict, vb_r its bank),
    // vbase_r / vbusy_r = the read-address base and the busy bit of that bank
    static ap_uint<2> ve_r[3] = {0, 0, 0};
    static bool tmo_r[3] = {false, false, false}, u_r[3] = {false, false, false};
    static ap_uint<18> vbase_r[3] = {0, 0, 0};
    static bool ans_prev[3] = {false, false, false};       // answered in the clock before
    static bool p_pend_r = false, c_pend_r = false;         // a P / C request pending (prepared in the clock before)
    static bool go_r[3] = {false, false, false}, ll_r[3] = {false, false, false};
#pragma HLS ARRAY_PARTITION variable = go_r complete
#pragma HLS ARRAY_PARTITION variable = ll_r complete
#pragma HLS ARRAY_PARTITION variable = ans_prev complete
    static ap_uint<3> vbusy_r[3] = {0, 0, 0};
#pragma HLS ARRAY_PARTITION variable = ve_r complete
#pragma HLS ARRAY_PARTITION variable = tmo_r complete
#pragma HLS ARRAY_PARTITION variable = u_r complete
#pragma HLS ARRAY_PARTITION variable = vbase_r complete
#pragma HLS ARRAY_PARTITION variable = vbusy_r complete
    static ap_uint<32> c_go[3] = {0, 0, 0}, c_late[3] = {0, 0, 0}, c_lost[3] = {0, 0, 0}, c_wmax[3] = {0, 0, 0};
#pragma HLS ARRAY_PARTITION variable = c_go complete
#pragma HLS ARRAY_PARTITION variable = c_late complete
#pragma HLS ARRAY_PARTITION variable = c_lost complete
#pragma HLS ARRAY_PARTITION variable = c_wmax complete
    static bool inc_go[3] = {false, false, false}, inc_late[3] = {false, false, false},
                inc_lost[3] = {false, false, false};
#pragma HLS ARRAY_PARTITION variable = inc_go complete
#pragma HLS ARRAY_PARTITION variable = inc_late complete
#pragma HLS ARRAY_PARTITION variable = inc_lost complete
    static ap_uint<2> inc_tmo = 0;
    static ap_uint<32> c_tmo = 0, clr_prev = 0;
    static ap_uint<1> clr_r = 0;
    static ap_uint<2> sel_r = 0;
    static ap_uint<18> base_r = 0;
    static ap_uint<3> busy_r = 0;
    // ---- registered inputs
    static ap_uint<8> r_p_seq = 0, r_c_seq = 0, r_p_done = 0, r_c_done = 0, r_m_done = 0;
    static ap_uint<29> r_p_req = 0, r_c_req = 0;
    static ap_uint<4> r_g[3] = {0, 0, 0};
#pragma HLS ARRAY_PARTITION variable = r_g complete
    static ap_uint<32> r_tmo = 0;
    static ap_uint<2> r_mode = 0;
    // ---- the rule pipeline
    static ap_uint<32> a_tg[RB_NBANK] = {0, 0, 0};
#pragma HLS ARRAY_PARTITION variable = a_tg complete
    static ap_uint<2> a_wb = 0, b_wb = 0;
    static ap_uint<14> a_curc = 0;
    static ap_uint<15> a_lc = 0;
    static bool a_curv = false, b_curv = false;
    static bool a_live = false, b_live = false, a_gv = false, b_gv = false;   // replay_mode 0, grid_v (stages A, B)
    static ap_uint<15> a_fs[3] = {0, 0, 0}, a_lj[3] = {0, 0, 0};
    static ap_uint<14> a_need[3] = {0, 0, 0};
    static ap_uint<4> a_g[3] = {0, 0, 0};
    static ap_uint<3> b_hit[3] = {0, 0, 0}, b_allc[3] = {0, 0, 0};
    static bool b_ahead[3] = {false, false, false}, b_gl[3] = {false, false, false}, b_near[3] = {false, false, false};
    static ap_uint<2> v_r[3] = {0, 0, 0}, vb_r[3] = {0, 0, 0};
#pragma HLS ARRAY_PARTITION variable = a_fs complete
#pragma HLS ARRAY_PARTITION variable = a_lj complete
#pragma HLS ARRAY_PARTITION variable = a_need complete
#pragma HLS ARRAY_PARTITION variable = a_g complete
#pragma HLS ARRAY_PARTITION variable = b_hit complete
#pragma HLS ARRAY_PARTITION variable = b_allc complete
#pragma HLS ARRAY_PARTITION variable = b_ahead complete
#pragma HLS ARRAY_PARTITION variable = b_gl complete
#pragma HLS ARRAY_PARTITION variable = b_near complete
#pragma HLS ARRAY_PARTITION variable = v_r complete
#pragma HLS ARRAY_PARTITION variable = vb_r complete
    static ap_uint<RA_SNAP_W> snap = 0;                     // the rule's inputs, last clock
    static ap_uint<1> stab = 0;                             // they were unchanged the clock before, too

    // ---- counters: the increments decided in the clock before
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        if (clr_r) { c_go[k] = 0; c_late[k] = 0; c_lost[k] = 0; c_wmax[k] = 0; }
        else {
            if (inc_go[k]) c_go[k] = sat_inc(c_go[k]);
            if (inc_late[k]) c_late[k] = sat_inc(c_late[k]);
            if (inc_lost[k]) c_lost[k] = sat_inc(c_lost[k]);
            if (gw[k] > c_wmax[k]) c_wmax[k] = gw[k];       // every value gw holds is compared once
        }
        inc_go[k] = false; inc_late[k] = false; inc_lost[k] = false;
    }
    if (clr_r) c_tmo = 0;
    else c_tmo = (c_tmo == 0xFFFFFFFF | (inc_tmo > 1 & c_tmo >= 0xFFFFFFFE) | (inc_tmo > 2 & c_tmo >= 0xFFFFFFFD))
                     ? ap_uint<32>(0xFFFFFFFF) : ap_uint<32>(c_tmo + inc_tmo);
    clr_r = i.clr_seq != clr_prev;
    clr_prev = i.clr_seq;

    // ---- decisions on the start-of-tick state, the registered inputs and the registered verdicts
    const ap_uint<2> own0 = owner;
    const bool m_have0 = m_have;
    const ap_uint<8> p_ans0 = p_ans, c_ans0 = c_ans;
    const bool p_pend = p_pend_r, c_pend = c_pend_r;      // = r_p_seq != p_ans, r_c_seq != c_ans (registered)
#ifndef __SYNTHESIS__
    if (p_pend != (r_p_seq != p_ans) || c_pend != (r_c_seq != c_ans)) ra_dbg_mism++;
#endif
#ifndef __SYNTHESIS__
    // self-check: a usable verdict is rb_check on the registered inputs (a_*: last clock's inputs, = r_*)
    {
        ap_uint<2> v, bb;
        if (u_r[0]) {
            rb_check(a_tg, a_wb, r_p_req(14, 0), r_p_req(28, 15), r_g[0], a_live, a_gv, v, bb);
            if (v != v_r[0] || bb != vb_r[0]) ra_dbg_mism++;
            ra_dbg_valid++;
        }
        if (u_r[1]) {
            rb_check(a_tg, a_wb, ap_uint<15>((m_jw(11, 2), m_jw(16, 12))), ra_meas_need(m_jw), r_g[1], a_live, a_gv, v, bb);
            if (v != v_r[1] || bb != vb_r[1]) ra_dbg_mism++;
        }
        if (u_r[2]) {
            rb_check(a_tg, a_wb, r_c_req(14, 0), r_c_req(28, 15), r_g[2], a_live, a_gv, v, bb);
            if (v != v_r[2] || bb != vb_r[2]) ra_dbg_mism++;
        }
        for (int k = 0; k < 3; k++)
            if (ve_r[k] != (tmo_r[k] ? ap_uint<2>(RV_LATE) : v_r[k])) ra_dbg_mism++;
    }
#endif
    // a time-out prepared for a request answered in the clock before is not for the request pending now
    // and a verdict not usable (u_r) is no decision
    // (go_r / ll_r: ve_r is GO / is LATE or LOST, as flags so that the grant is a few gates)
    const ap_uint<2> vp = ve_r[0], vm = ve_r[1], vc = ve_r[2];
    bool ll[3];
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        ll[k] = u_r[k] & ll_r[k] & !(tmo_r[k] & ans_prev[k]);
    }
    const ap_uint<2> bp = vb_r[0], bm = vb_r[1], bc = vb_r[2];
    const bool to_p = u_r[0] & tmo_r[0], to_m = u_r[1] & tmo_r[1], to_c = u_r[2] & tmo_r[2];
#ifndef __SYNTHESIS__
    if (ra_dbg_clk >= ra_dbg_lo && ra_dbg_clk <= ra_dbg_hi)
        printf("DBG %ld mh %d age %d wt1 %u tmo %u u %d%d%d tmo_r %d%d%d ll_r %d%d%d ansp %d%d%d ve %d%d%d go %d%d%d own %d pp %d cp %d\n",
               ra_dbg_clk, (int)m_have0, (int)m_age, (unsigned)wt[1], (unsigned)r_tmo, (int)u_r[0], (int)u_r[1], (int)u_r[2],
               (int)tmo_r[0], (int)tmo_r[1], (int)tmo_r[2], (int)ll_r[0], (int)ll_r[1], (int)ll_r[2], (int)ans_prev[0],
               (int)ans_prev[1], (int)ans_prev[2], (int)ve_r[0], (int)ve_r[1], (int)ve_r[2], (int)go_r[0], (int)go_r[1],
               (int)go_r[2], (int)own0, (int)p_pend, (int)c_pend);
#endif

    // ---- the port back from its owner
    bool rel = false;
    const ap_uint<8> dn = own0 == 1 ? r_p_done : own0 == 2 ? r_m_done : r_c_done;
    if (own0 != 0 & dn != d0) rel = true;

    // ---- the grant: one GO request when the port is free (it is free in the clock after a release)
    const bool gp = p_pend & u_r[0] & go_r[0], gm = m_have0 & u_r[1] & go_r[1], gc = c_pend & u_r[2] & go_r[2];
    const bool fr = own0 == 0;
    const bool wp = fr & gp & (r_mode[0] | (!gc & !gm)), wm = fr & gm & (r_mode[0] ? !gp : !gc),
               wc = fr & gc & (r_mode[0] ? (!gp & !gm) : true);   // one-hot winner
    const ap_uint<2> win = wp ? 1 : wm ? 2 : wc ? 3 : 0;
    const ap_uint<2> wbank = win == 1 ? bp : win == 2 ? bm : bc;

    // ---- client P
    bool p_done_now = false, c_done_now = false;
    if (p_pend) {
        if (ll[0]) {
            p_ans = r_p_seq; p_g = vp; p_done_now = true;
            if (vp == RV_LATE) inc_late[0] = true; else inc_lost[0] = true;
        } else if (wp) {
            p_ans = r_p_seq; p_g = (bp, ap_uint<2>(RV_GO)); p_done_now = true;
            inc_go[0] = true;
        }
    }
    // ---- client C
    if (c_pend) {
        if (ll[2]) {
            c_ans = r_c_seq; c_g = vc; c_done_now = true;
            if (vc == RV_LATE) inc_late[2] = true; else inc_lost[2] = true;
        } else if (wc) {
            c_ans = r_c_seq; c_g = (bc, ap_uint<2>(RV_GO)); c_done_now = true;
            inc_go[2] = true;
        }
    }
    // ---- client M (the job word is held here until it is answered)
    bool m_done_now = false;
    const bool m_take = !m_have0 & m_avail;              // intake only into an empty holder (not on the decision)
    if (m_have0) {
        if (ll[1]) {
            ap_uint<64> r = 0;
            r(7, 0) = RA_LOST_TAG; r(9, 8) = m_jw(1, 0); r(19, 10) = m_jw(11, 2); r(24, 20) = m_jw(16, 12);
            r(26, 25) = vm; r[27] = to_m ? 1 : 0;
            m_lost_r = r; m_lost_s++;
            m_have = false; m_done_now = true;
            if (vm == RV_LATE) inc_late[1] = true; else inc_lost[1] = true;
        } else if (wm) {
            m_go_r = m_jw; m_bank_r = bm; m_go_s++;
            m_have = false; m_done_now = true;
            inc_go[1] = true;
        }
    }
    // time-outs answered in this clock (LATE answers do not depend on the grant: counted outside its branches)
    inc_tmo = ap_uint<2>(ll[0] & to_p & vp == RV_LATE) + ap_uint<2>(ll[1] & to_m & vm == RV_LATE) +
              ap_uint<2>(ll[2] & to_c & vc == RV_LATE);

    // ---- waiting clocks: pending (for the time-out) and GO-able but not lent (arbitration wait)
    ap_uint<32> wt_s[3];
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        wt_s[k] = wt[k];
    }
    const bool pend3[3] = {bool(p_pend & !p_done_now), bool(m_have0 & !m_done_now), bool(c_pend & !c_done_now)};
    const bool go3[3] = {bool(gp & !wp), bool(gm & !wm), bool(gc & !wc)};
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        const ap_uint<32> wi = sat_inc(wt[k]), gi = sat_inc(gw[k]);
        wt[k] = pend3[k] ? wi : ap_uint<32>(0);
        gw[k] = go3[k] ? gi : ap_uint<32>(0);
    }

    // ---- the rule pipeline, stage C (at the end, after the snapshot), then B, then A
    ap_uint<3> c_hit[3], c_allc[3];
    bool c_ahead[3], c_gl[3], c_near[3];
    const ap_uint<2> c_wb = b_wb;
    const bool c_curv = b_curv, c_live = b_live, c_gv = b_gv;
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        c_hit[k] = b_hit[k]; c_allc[k] = b_allc[k]; c_ahead[k] = b_ahead[k]; c_gl[k] = b_gl[k]; c_near[k] = b_near[k];
    }
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        ap_uint<3> h, ac;
        bool ah, g, nr;
        rb_b(a_tg, a_curc, a_lc, a_fs[k], a_need[k], a_lj[k], a_g[k], h, ac, ah, g, nr);
        b_hit[k] = h; b_allc[k] = ac; b_ahead[k] = ah; b_gl[k] = g; b_near[k] = nr;
    }
    b_wb = a_wb; b_curv = a_curv; b_live = a_live; b_gv = a_gv;
    {
        const ap_uint<32> cur = i.tag[i.wb];
        for (int k = 0; k < RB_NBANK; k++) {
#pragma HLS UNROLL
            a_tg[k] = i.tag[k];
        }
        a_wb = i.wb; a_curc = cur(29, 16); a_curv = cur[31]; a_lc = rb_lin(cur(14, 0));
        a_live = i.rmode == 0; a_gv = i.grid_v == 1;
        a_fs[0] = i.p_req(14, 0); a_need[0] = i.p_req(28, 15); a_g[0] = i.g_p;
        a_fs[1] = m_fs; a_need[1] = m_need; a_g[1] = i.g_m;
        a_fs[2] = i.c_req(14, 0); a_need[2] = i.c_req(28, 15); a_g[2] = i.g_c;
        for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
            a_lj[k] = rb_lin(a_fs[k]);
        }
    }
    bool vok_n;
    // the snapshot: v_r of the next clock is for these inputs if they equal the last two clocks' (registered compare)
    {
        ap_uint<RA_SNAP_W> sn = 0;
        sn(95, 0) = (i.tag[2], i.tag[1], i.tag[0]); sn(97, 96) = i.wb; sn(126, 98) = i.p_req; sn(155, 127) = i.c_req;
        sn(167, 156) = (i.g_c, i.g_m, i.g_p); sn[168] = i.grid_v; sn[169] = i.rmode;
        const bool same = sn == snap;
        vok_n = same & stab;
        stab = same;
        snap = sn;
    }
    // pending in the next clock: the new request number against the answered one (two compares, the decision
    // only selects)
    p_pend_r = p_done_now ? i.p_req_seq != r_p_seq : i.p_req_seq != p_ans0;
    c_pend_r = c_done_now ? i.c_req_seq != r_c_seq : i.c_req_seq != c_ans0;
    // registered inputs
    r_p_seq = i.p_req_seq; r_c_seq = i.c_req_seq; r_p_done = i.p_done_seq; r_c_done = i.c_done_seq;
    r_m_done = i.m_done_seq; r_p_req = i.p_req; r_c_req = i.c_req; r_g[0] = i.g_p; r_g[1] = i.g_m; r_g[2] = i.g_c;
    r_tmo = i.tmo; r_mode = i.mode;

    // the two extra stages of M: the held job's slot and need mask (from the start-of-tick word, two clocks)
    m_fs = m_fs0; m_need = ra_meas_need_b(m_im, m_imask, m_l0, m_l1);
    m_fs0 = (m_jw(11, 2), m_jw(16, 12)); ra_meas_need_a(m_jw, m_im, m_imask, m_l0, m_l1);
    // MEAS intake (only when the holder was empty at the start of the tick); the age of the held word
    if (m_take) {
        ra_mjob_t x;
        if (m_job.read_nb(x)) { m_jw = x; m_have = true; m_age = 0; }
        else if (m_age != 5) m_age++;
    } else if (m_age != 5) m_age++;

    // stage C: the verdicts of the next clock, usable or not, the time-out applied, the bank's base and busy bit.
    // Usable: the inputs did not change from stage A to now (vok_n), and for M the held word is 5 clocks old.
    // Time-out: the request was pending for tmo clocks (wt at the start of this clock); if it is answered in this
    // clock, ans_prev drops the time-out in the next.
    const bool pend_s[3] = {p_pend, m_have0, c_pend};   // pending at the start of this clock (see ans_prev)
    ans_prev[0] = p_done_now; ans_prev[1] = m_done_now; ans_prev[2] = c_done_now;
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        ap_uint<2> v, bb;
        rb_c(c_hit[k], c_allc[k], c_ahead[k], c_gl[k], c_curv, c_wb, c_live, c_gv, c_near[k], v, bb);
        const bool u = vok_n & (k != 1 | m_age == 5);
        const bool to = v == RV_WAIT & r_tmo != 0 & wt_s[k] >= r_tmo & pend_s[k];
        v_r[k] = v; vb_r[k] = bb; u_r[k] = u; tmo_r[k] = to;
        ve_r[k] = to ? ap_uint<2>(RV_LATE) : v;            // usable or not: u_r, applied at the decision
        go_r[k] = v == RV_GO; ll_r[k] = to | v == RV_LATE | v == RV_LOST;
        const ap_uint<2> bq = bb;
        vbase_r[k] = bq == 0 ? ap_uint<18>(0) : bq == 1 ? ap_uint<18>(RB_BANKW) : ap_uint<18>(2 * RB_BANKW);
        vbusy_r[k] = bb == 0 ? ap_uint<3>(1) : bb == 1 ? ap_uint<3>(2) : ap_uint<3>(4);
    }

    // ---- the port
    if (wp | wm | wc) {
        owner = win; obank = wbank;
        d0 = wp ? r_p_done : wm ? r_m_done : r_c_done;
        sel_r = win;
        base_r = (wp ? vbase_r[0] : ap_uint<18>(0)) | (wm ? vbase_r[1] : ap_uint<18>(0)) | (wc ? vbase_r[2] : ap_uint<18>(0));
        busy_r = (wp ? vbusy_r[0] : ap_uint<3>(0)) | (wm ? vbusy_r[1] : ap_uint<3>(0)) | (wc ? vbusy_r[2] : ap_uint<3>(0));
    } else if (rel) {
        owner = 0; sel_r = 0; busy_r = 0;
    }

    // ---- outputs
    o.p_gnt_seq = p_ans; o.p_gnt = p_g; o.c_gnt_seq = c_ans; o.c_gnt = c_g;
    o.m_go = m_go_r; o.m_bank = m_bank_r; o.m_go_seq = m_go_s; o.m_lost = m_lost_r; o.m_lost_seq = m_lost_s;
    o.sel = sel_r; o.base = base_r; o.rd_busy = busy_r;
    for (int k = 0; k < 3; k++) {
#pragma HLS UNROLL
        o.n_go[k] = c_go[k]; o.n_late[k] = c_late[k]; o.n_lost[k] = c_lost[k]; o.wmax[k] = c_wmax[k];
    }
    o.n_tmo = c_tmo;
}

void ue_rarb(ap_uint<32> tag0, ap_uint<32> tag1, ap_uint<32> tag2, ap_uint<2> wr_bank, ap_uint<1> grid_v,
             ap_uint<1> replay_mode, ap_uint<8> p_req_seq, ap_uint<29> p_req, ap_uint<8> p_done_seq, ap_uint<8> &p_gnt_seq, ap_uint<4> &p_gnt,
             ap_uint<8> c_req_seq, ap_uint<29> c_req, ap_uint<8> c_done_seq, ap_uint<8> &c_gnt_seq, ap_uint<4> &c_gnt,
             hls::stream<ra_mjob_t> &m_job, ap_uint<8> m_done_seq, ra_mjob_t &m_go, ap_uint<2> &m_bank,
             ap_uint<8> &m_go_seq, ap_uint<64> &m_lost, ap_uint<8> &m_lost_seq,
             ap_uint<2> &sel, ap_uint<18> &base, ap_uint<3> &rd_busy,
             ap_uint<4> g_p, ap_uint<4> g_m, ap_uint<4> g_c, ap_uint<32> tmo, ap_uint<2> mode, ap_uint<32> clr_seq,
             ap_uint<32> &n_go_p, ap_uint<32> &n_go_m, ap_uint<32> &n_go_c, ap_uint<32> &n_late_p,
             ap_uint<32> &n_late_m, ap_uint<32> &n_late_c, ap_uint<32> &n_lost_p, ap_uint<32> &n_lost_m,
             ap_uint<32> &n_lost_c, ap_uint<32> &n_tmo, ap_uint<32> &wmax_p, ap_uint<32> &wmax_m, ap_uint<32> &wmax_c) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=tag0
#pragma HLS INTERFACE mode=ap_none port=tag1
#pragma HLS INTERFACE mode=ap_none port=tag2
#pragma HLS INTERFACE mode=ap_none port=wr_bank
#pragma HLS INTERFACE mode=ap_none port=grid_v
#pragma HLS INTERFACE mode=ap_none port=replay_mode
#pragma HLS INTERFACE mode=ap_none port=p_req_seq
#pragma HLS INTERFACE mode=ap_none port=p_req
#pragma HLS INTERFACE mode=ap_none port=p_done_seq
#pragma HLS INTERFACE mode=ap_none port=p_gnt_seq
#pragma HLS INTERFACE mode=ap_none port=p_gnt
#pragma HLS INTERFACE mode=ap_none port=c_req_seq
#pragma HLS INTERFACE mode=ap_none port=c_req
#pragma HLS INTERFACE mode=ap_none port=c_done_seq
#pragma HLS INTERFACE mode=ap_none port=c_gnt_seq
#pragma HLS INTERFACE mode=ap_none port=c_gnt
#pragma HLS INTERFACE mode=axis port=m_job register_mode=off   // no register slice: the word is taken in the clock the C model takes it
#pragma HLS INTERFACE mode=ap_none port=m_done_seq
#pragma HLS INTERFACE mode=ap_none port=m_go
#pragma HLS INTERFACE mode=ap_none port=m_bank
#pragma HLS INTERFACE mode=ap_none port=m_go_seq
#pragma HLS INTERFACE mode=ap_none port=m_lost
#pragma HLS INTERFACE mode=ap_none port=m_lost_seq
#pragma HLS INTERFACE mode=ap_none port=sel
#pragma HLS INTERFACE mode=ap_none port=base
#pragma HLS INTERFACE mode=ap_none port=rd_busy
#pragma HLS INTERFACE mode=s_axilite port=g_p bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=g_m bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=g_c bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tmo bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=mode bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_go_p bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_go_m bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_go_c bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_late_p bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_late_m bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_late_c bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_lost_p bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_lost_m bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_lost_c bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_tmo bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=wmax_p bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=wmax_m bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=wmax_c bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    ra_in i;
    i.tag[0] = tag0; i.tag[1] = tag1; i.tag[2] = tag2; i.wb = wr_bank; i.grid_v = grid_v; i.rmode = replay_mode;
    i.p_req_seq = p_req_seq; i.p_req = p_req; i.p_done_seq = p_done_seq;
    i.c_req_seq = c_req_seq; i.c_req = c_req; i.c_done_seq = c_done_seq; i.m_done_seq = m_done_seq;
    i.g_p = g_p; i.g_m = g_m; i.g_c = g_c; i.tmo = tmo; i.mode = mode; i.clr_seq = clr_seq;
    ra_out o;
    ra_tick(i, m_job, true, o);
    p_gnt_seq = o.p_gnt_seq; p_gnt = o.p_gnt; c_gnt_seq = o.c_gnt_seq; c_gnt = o.c_gnt;
    m_go = o.m_go; m_bank = o.m_bank; m_go_seq = o.m_go_seq; m_lost = o.m_lost; m_lost_seq = o.m_lost_seq;
    sel = o.sel; base = o.base; rd_busy = o.rd_busy;
    n_go_p = o.n_go[0]; n_go_m = o.n_go[1]; n_go_c = o.n_go[2]; n_late_p = o.n_late[0]; n_late_m = o.n_late[1];
    n_late_c = o.n_late[2]; n_lost_p = o.n_lost[0]; n_lost_m = o.n_lost[1]; n_lost_c = o.n_lost[2]; n_tmo = o.n_tmo;
    wmax_p = o.wmax[0]; wmax_m = o.wmax[1]; wmax_c = o.wmax[2];
}

void ue_rarb_tr(hls::stream<ra_tin_t> &t_in, hls::stream<ra_mjob_t> &m_job, hls::stream<ra_tout_t> &t_out,
                ap_uint<32> n_tick, ap_uint<32> &n_out) {
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
#pragma HLS INTERFACE mode=axis port=t_in
#pragma HLS INTERFACE mode=axis port=m_job
#pragma HLS INTERFACE mode=axis port=t_out
#pragma HLS INTERFACE mode=ap_none port=n_tick
#pragma HLS INTERFACE mode=ap_vld port=n_out
    ap_uint<32> rem = 0, no = 0;
    ra_in i;
    bool m_av = false;
    ra_tout_t prev = 0;
    ra_out o;
TICK:
    for (ap_uint<32> t = 0; t < n_tick; t++) {
#pragma HLS PIPELINE II=1
        if (rem == 0) {
            const ra_tin_t x = t_in.read();
            ap_uint<32> rep;
            ra_unpack_in(x, i, m_av, rep);
            rem = rep;
        }
        rem--;
        ra_tick(i, m_job, m_av, o);
        ra_tout_t y = ra_pack_out(o);
        if (t == 0 || y != prev) {
            ra_tout_t z = y;
            z(511, 480) = t;
            t_out.write(z);
            no++;
        }
        prev = y;
    }
    t_out.write(ra_pack_cnt(o));
    n_out = no + 1;
}
