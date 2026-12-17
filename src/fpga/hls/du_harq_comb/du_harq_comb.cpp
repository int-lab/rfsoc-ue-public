// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_harq_comb.cpp: PDSCH decoder: HARQ soft combining and the circular buffers.
// du_harq_comb (from the author's O-DU): the d-buffers, prefetch, combining and drain. Free-running tick function (ap_ctrl_none, II
// 1), d8_clk.
//  * Two d-buffers of DB_W 256-bit words (16 int16, URAM), each always clean (all 0) when free. CB i uses buffer
//    i mod 2: assign (cbd) -> prefetch [0, extent) from the context's read bank in DDR (no read after a clear; lanes
//    >= extent of the last word forced to 0) -> combine -> drain -> free.
//  * Combine (nr_rate_matching_ldpc_rx): the circular walk from k0 over [0, Foffset) and [Foffset + F, Ncb), wrapping
//    at Ncb, E LLRs in k order, as runs of consecutive positions; one d word per tick: the run's lanes from a 2-word e
//    window rotated to the d word's alignment (lanes outside the run carry 0, the identity of both adds), read-modify-
//    write with BG1 saturating / BG2 wrapping int16 adds. Writes reach the array WDLY ticks after their compute;
//    forwarding from the last FWD computed words (newest first) covers the pending writes and the RTL's write-stage
//    skew, so repeated positions (E > Ncb - F, F < 16 at Foffset) combine in OAI's order.
//  * Drain: n = max(ceil(extent'/16), ceil(((Kb + mb) Zc - 2 Zc)/16)) words in codeword order to du_ldpc_feed (cbd
//    first on cbd_out), writing 0 two words behind the read. One read and one write per buffer per tick: the roles
//    (prefetch / combine / drain) are muxed onto each buffer's two ports, and a buffer has one role at a time (a CB
//    waits FWD ticks after its last combine word before its drain).
#include "../common/d9.h"
#include "../common/d9_rot.h"

#ifndef __SYNTHESIS__
long d9_probe_fwd = 0;
#endif

static inline ap_int<16> addsat(ap_int<16> a, ap_int<16> b) {
#pragma HLS INLINE
    ap_int<17> s = ap_int<17>(a) + ap_int<17>(b);
    // overflow iff the 17-bit sum's two top bits differ (no magnitude compares)
    return s[16] != s[15] ? (s[16] ? ap_int<16>(-32768) : ap_int<16>(32767)) : ap_int<16>(s);
}

void du_harq_comb(hls::stream<cbd_t> &cbd_in, hls::stream<w256_t> &e_in, hls::stream<dcm_t> &rd_cmd,
                  hls::stream<w256_t> &rd_data, hls::stream<w256_t> &drain_out, hls::stream<cbd_t> &cbd_out,
                  ap_uint<1> drain_afull, ap_uint<1> rdcmd_afull, ap_uint<32> clr_seq, ap_uint<32> &n_cb,
                  ap_uint<32> &n_fwd, ap_uint<32> &n_pref_w, ap_uint<32> &err)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=cbd_in
#pragma HLS INTERFACE mode=axis port=e_in
#pragma HLS INTERFACE mode=axis port=rd_cmd
#pragma HLS INTERFACE mode=axis port=rd_data
#pragma HLS INTERFACE mode=axis port=drain_out
#pragma HLS INTERFACE mode=axis port=cbd_out
#pragma HLS INTERFACE mode=ap_none port=drain_afull
#pragma HLS INTERFACE mode=ap_none port=rdcmd_afull
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_cb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_fwd bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_pref_w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=err bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp
    static ap_uint<256> db0[DB_W], db1[DB_W];
#pragma HLS BIND_STORAGE variable = db0 type = ram_s2p impl = uram
#pragma HLS BIND_STORAGE variable = db1 type = ram_s2p impl = uram
#pragma HLS DEPENDENCE variable = db0 inter false
#pragma HLS DEPENDENCE variable = db1 inter false
#pragma HLS DEPENDENCE variable = db0 intra false
#pragma HLS DEPENDENCE variable = db1 intra false
    enum { B_FREE, B_PREF, B_READY, B_COMB, B_WAIT, B_DRAIN };
    static ap_uint<3> bs[2] = {B_FREE, B_FREE};
    static cbd_t bc[2];
    static ap_uint<1> nxt = 0;          // buffer of the next CB to assign
    static ap_uint<1> cbuf = 0;         // buffer of the next CB to combine (CB order)
    static ap_uint<1> dbuf = 0;         // buffer of the next CB to drain
    // prefetch queue (command order = data order): up to 2 outstanding
    static ap_uint<1> pq_b[2];
    static ap_uint<11> pq_n[2];
#pragma HLS ARRAY_PARTITION variable = pq_b complete
#pragma HLS ARRAY_PARTITION variable = pq_n complete
#pragma HLS DEPENDENCE variable = pq_b intra false   // assign writes the tail entry, prefetch reads the head entry
#pragma HLS DEPENDENCE variable = pq_n intra false
    static ap_uint<2> pq_cnt = 0;
    static ap_uint<1> pq_h = 0, pq_t = 0;
    static ap_uint<11> pf_i = 0;
    // combine state
    static ap_uint<15> p = 0, run_len = 0, run_end = 0;
    static ap_uint<16> kdone = 0;       // e values consumed by finished runs (= kbase of the current run)
    static ap_uint<11> w = 0, w_last = 0;
    static ap_uint<12> u = 0;           // e word index of the window's lower half
    static ap_uint<2> nl = 0;           // e words loaded in the window
    static ap_uint<12> e_rd = 0, e_nw = 0;   // e words read from the stream (into the skid buffer), e words of the CB
    static ap_uint<12> e_tk = 0;             // e words taken into the window
    // skid buffer: e words read ahead (up to 2), so the window's take depends on registers, not on the stream
    static ap_uint<256> sk0 = 0, sk1 = 0;
    static ap_uint<2> skn = 0;
    static ap_int<16> win[32];
#pragma HLS ARRAY_PARTITION variable = win complete
    static bool cinit = false;
    static ap_uint<3> wcnt[2] = {0, 0};   // per buffer: ticks since its last combine word (the writes land)
#pragma HLS ARRAY_PARTITION variable = wcnt complete
    // write history (newest at 0)
    static ap_uint<11> h_a[FWD];
    static ap_uint<256> h_d[FWD];
    static bool h_v[FWD] = {false, false, false, false, false, false};
    static ap_uint<1> h_b[FWD];
#pragma HLS ARRAY_PARTITION variable = h_a complete
#pragma HLS ARRAY_PARTITION variable = h_d complete
#pragma HLS ARRAY_PARTITION variable = h_v complete
#pragma HLS ARRAY_PARTITION variable = h_b complete
    // drain state
    static ap_uint<11> dr_i = 0, dr_n = 0, dz_i = 0;
    static bool dr_started = false;
    static ap_uint<32> c_cb = 0, c_fwd = 0, c_pw = 0, c_err = 0, last_clr = 0;
    if (clr_seq != last_clr) { last_clr = clr_seq; c_cb = 0; c_fwd = 0; c_pw = 0; c_err = 0; }

    // buffer states as at the start of the tick: every section decides on these (its own updates take effect next
    // tick), so no section's decision waits for another section's state change
    const ap_uint<3> bs0[2] = {bs[0], bs[1]};
    const ap_uint<3> wc0[2] = {wcnt[0], wcnt[1]};
    const ap_uint<2> pq0 = pq_cnt;   // outstanding prefetches at the start of the tick
    bool pq_push = false;
    const cbd_t bc0[2] = {bc[0], bc[1]};   // the descriptors as at the start of the tick (assign writes bc)
    // requests of the sections (each decided from start-of-tick state), merged once per buffer at the end
    const ap_uint<1> nxt0 = nxt;
    bool a_v = false; ap_uint<3> a_st = B_READY;            // assign: buffer nxt0 -> PREF / READY
    bool p_we = false, p_rdy = false; ap_uint<1> p_b = 0;    // prefetch: a word into buffer p_b (READY at the end)
    ap_uint<11> p_wa = 0; ap_uint<256> p_wd = 0;
    bool c_start = false, c_end = false;                     // combine: buffer cb_ -> COMB / WAIT
    bool d_todrain = false, d_free = false, d_re = false, d_we = false, d_winc = false;   // drain on buffer db_
    ap_uint<11> d_ra = 0, d_wa = 0;

    // ================================================================ assign + prefetch command
    // the prefetch queue's head entry, read before the assign writes the tail entry (no store -> load order)
    const ap_uint<1> pqh_b = pq_b[pq_h];
    const ap_uint<11> pqh_n = pq_n[pq_h];
    const bool a_try = bs0[nxt0] == B_FREE && pq0 < 2 && !rdcmd_afull;   // registers and an input flag only
    {
        cbd_t c;
        bool a_got = false;
        if (a_try) a_got = cbd_in.read_nb(c);
        if (a_got) {
            bc[nxt0] = c;
            const ap_uint<15> exo = CB_EXO(c);
            if (!CB_CLR(c) && exo != 0) {
                dcm_t m = 0;
                const ap_uint<11> nw = (exo + 15) >> 4;
                m.range(24, 0) = CB_RDA(c);
                m.range(40, 25) = nw;
                rd_cmd.write(m);
                pq_b[pq_t] = nxt0; pq_n[pq_t] = nw; pq_t++; pq_push = true;
                a_st = B_PREF;
            } else a_st = B_READY;
            a_v = true;
            nxt = ~nxt0;
        }
    }
    // ================================================================ prefetch data
    bool pq_pop = false;
    if (pq0 != 0) {
        w256_t x;
        const ap_uint<1> b = pqh_b;
        if (rd_data.read_nb(x)) {
            const ap_uint<15> exo = CB_EXO(bc0[b]);
            ap_uint<256> v;
            for (int t = 0; t < 16; t++) {   // lanes >= extent forced to 0 (each lane its own select)
#pragma HLS UNROLL
                const ap_uint<16> pos = ap_uint<16>(pf_i) * 16 + t;
                bool z = pos >= exo;
                v.range(16 * t + 15, 16 * t) = z ? ap_uint<16>(0) : ap_uint<16>(x.data.range(16 * t + 15, 16 * t));
            }
            p_we = true; p_b = b; p_wa = pf_i; p_wd = v;
            c_pw++;
            if (pf_i == pqh_n - 1) { pf_i = 0; pq_h++; pq_pop = true; p_rdy = true; }
            else pf_i++;
        }
    }
    pq_cnt = pq0 + (pq_push ? 1 : 0) - (pq_pop ? 1 : 0);

    // ================================================================ combine
    const ap_uint<1> cb_ = cbuf;
    const ap_uint<11> w0r = w;   // the current word at the start of the tick
    const cbd_t cc = bc0[cb_];
    const bool bg2 = CB_BG2(cc);
    const ap_uint<15> Ncb = CB_NCB(cc), F = CB_F(cc), Foff = CB_FOFF(cc);
    const ap_uint<16> E = CB_E(cc);
    bool comp = false;
    ap_uint<11> cw_a = 0;
    ap_uint<256> cw_v = 0;
    // per-word registers of the current word w (set one tick ahead): k range [wk_min, wk_max] of its run lanes, lane
    // bounds [w_lo, w_hi], and wdl = kdone - p + 16 w (lane t <-> k = wdl + t)
    // all relative to the window base 16 u: rmin / rmax = the word's k range, rdl = its lane-0 k, rkof = kdone - p
    static ap_int<18> rkof = 0, rmin = 0, rmax = 0, rdl = 0, rph = 0;
    static ap_uint<11> wl1 = 0;   // w_last - 1
    static ap_uint<4> w_lo = 0, w_hi = 15;
    static ap_uint<16> phi_r = 0;          // p + run_len - 1 of the current run
    // run setup (two ticks per run: few runs per CB): rs 1 -> run end and length, rs 2 -> the first word's bounds
    static ap_uint<2> rs = 0;
    static ap_uint<15> rp0 = 0;
    static bool run_fin = false;
    // the section's modes, from start-of-tick registers only; one if / else-if chain (exclusive), flat inside
    const bool mR = bs0[cb_] == B_READY && !cinit, mC = bs0[cb_] == B_COMB;
    const bool m1 = mC && rs == 1, m2 = mC && rs == 2, m0 = mC && rs == 0;
    if (mR) {
        // first run: k0, moved past the filler
        ap_uint<15> s = CB_K0(cc);
        if (s >= Foff && s < Foff + F) s = Foff + F;
        rp0 = s; kdone = 0; rs = 1;
        u = 0; nl = 0; e_rd = 0; e_tk = 0; e_nw = (E + 15) >> 4;
        cinit = true;
        c_start = true;
    } else if (m1) {
        p = rp0;
        const ap_uint<15> re = rp0 < Foff ? Foff : Ncb;
        run_end = re;
        const ap_uint<16> rl = re - rp0, rem = E - kdone;
        run_len = rl < rem ? ap_uint<15>(rl) : ap_uint<15>(rem);
        rs = 2;
    } else if (m2) {
        w = p >> 4;
        const ap_uint<16> ph = ap_uint<16>(p) + run_len - 1;
        phi_r = ph;
        w_last = ph >> 4;
        const ap_int<18> u16 = ap_int<18>(ap_uint<17>(u) << 4);
        const ap_int<18> kof = ap_int<18>(kdone) - ap_int<18>(p);
        const ap_uint<16> wlo = ap_uint<16>(p >> 4) << 4, whi = wlo + 15, pe = whi < ph ? whi : ph;
        rkof = kof - u16;
        rmin = ap_int<18>(kdone) - u16; rmax = kof + ap_int<18>(pe) - u16; w_lo = p & 15; w_hi = pe - wlo;
        rdl = kof + ap_int<18>(wlo) - u16;
        rph = kof + ap_int<18>(ph) - u16;   // the run's last k position, relative (rmax of the run's last word)
        wl1 = (ph >> 4) - 1;
        run_fin = kdone + run_len == E;   // the CB ends with this run (registered for the run's last word)
        rs = 0;
    } else {   // m0: one word per tick. (a) window shift, (b) e word take, (c) the word
        // every condition is computed from start-of-tick registers without m0; m0 only gates the state writes, so the
        // loop m0 -> ... -> rs / cbuf stays short
        const bool lt0 = rmax < 0, lt16 = rmax < 16, lt32 = rmax < 32, lt48 = rmax < 48, ge0 = rmin >= 0, ge16 = rmin >= 16;
        const bool shift = !lt32 && nl == 2;
        const ap_uint<2> nl1 = shift ? ap_uint<2>(1) : nl;   // e words in the window after the shift
        const bool take = (shift || nl != 2) && e_tk < e_nw && skn != 0;   // nl1 < 2 and a word is in the skid buffer
        const bool ready = shift ? (take && lt48 && ge16)
                                 : (ge0 && (nl == 2 ? lt32 : nl == 1 ? (take ? lt32 : lt16) : (take ? lt16 : lt0)));
        // window: the shift and the take (data only)
        ap_int<16> wn[32], skl[16];
#pragma HLS ARRAY_PARTITION variable = wn complete
#pragma HLS ARRAY_PARTITION variable = skl complete
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            const ap_int<16> v = sk0.range(16 * t + 15, 16 * t);
            skl[t] = v;
            const ap_int<16> lo = shift ? win[t + 16] : win[t];
            wn[t] = (take && nl1 == 0) ? v : lo;
            wn[t + 16] = (take && nl1 != 0) ? v : win[t + 16];
        }
        // (c) the word: lane t takes window position i = rdl + t (mod 32) as it is after the shift and the take.
        // Rotations by the register rdl only (in parallel with the take logic): R1 = old window at i, R2 = old window
        // at i + 16 (the shifted low half), R3 = the skid head at i mod 16; then one per-lane select
        ap_int<16> R1[16], R2[16], R3[16], v[16], rw[16];
        const ap_uint<5> d0 = rdl(4, 0);
        d9_rotl<32, 5, 16, ap_int<16> >(win, R1, d0);
        d9_rotl<32, 5, 16, ap_int<16> >(win, R2, ap_uint<5>(d0 ^ 16));
        d9_rotl<16, 4, 16, ap_int<16> >(skl, R3, ap_uint<4>(d0(3, 0)));
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            const ap_uint<5> it = d0 + t;
            const bool hi = it[4];
            const bool selS = shift ? (!hi && take) : (take && (hi ? nl != 0 : nl == 0));
            const bool selR2 = shift && !hi && !take;
            rw[t] = selS ? R3[t] : selR2 ? R2[t] : R1[t];
        }
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            bool ok = ap_uint<4>(t) >= w_lo && ap_uint<4>(t) <= w_hi;
            v[t] = ok ? rw[t] : ap_int<16>(0);
        }
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            cw_v.range(16 * t + 15, 16 * t) = v[t];
        }
        comp = m0 && ready; cw_a = w0r;
        // advance: the next word of the run, the next run's setup, or the CB's end. The bounds are relative to the
        // window base: rdl = rkof + 16 w, so the next word's lane-0 k is rdl + 16 (- 16 on a shift), and its top is
        // rdl + 31 (inside the run) or the run's last k rph (the run's last word)
        const bool islast = w0r == w_last, nlast2 = w0r != wl1;
        const bool adv = m0 && ready && !islast, fin = m0 && ready && islast;
        const bool endcb = fin && run_fin, nrun = fin && !run_fin;
        // state updates as flat selects (no branches: the merge muxes take register-derived selects)
        for (int t = 0; t < 32; t++) {
#pragma HLS UNROLL
            win[t] = m0 ? wn[t] : win[t];
        }
        const bool tk = m0 && take, shf = m0 && shift;
        nl = m0 ? ap_uint<2>(nl1 + (take ? 1 : 0)) : nl;
        u = shf ? ap_uint<12>(u + 1) : u;
        const ap_uint<12> etk = tk ? ap_uint<12>(e_tk + 1) : e_tk;
        e_tk = etk;
        const ap_int<18> shm = shf ? ap_int<18>(16) : ap_int<18>(0);
        const ap_int<18> rdl16 = rdl + (shift ? 0 : 16);
        rmin = adv ? rdl16 : ap_int<18>(rmin - shm);
        rmax = adv ? (nlast2 ? ap_int<18>(rdl + (shift ? 15 : 31)) : ap_int<18>(rph - shm)) : ap_int<18>(rmax - shm);
        rdl = adv ? rdl16 : ap_int<18>(rdl - shm);
        rkof = rkof - shm; rph = rph - shm;
        w = adv ? ap_uint<11>(w0r + 1) : w;
        w_lo = adv ? ap_uint<4>(0) : w_lo;
        w_hi = adv ? (nlast2 ? ap_uint<4>(15) : ap_uint<4>(phi_r(3, 0))) : w_hi;
        kdone = fin ? ap_uint<16>(kdone + run_len) : kdone;
        c_end = endcb;
        cinit = endcb ? false : cinit;
        cbuf = endcb ? ap_uint<1>(~cb_) : cbuf;
        c_err = (endcb && etk != e_nw) ? ap_uint<32>(c_err + 1) : c_err;
        rp0 = nrun ? (run_end == Foff ? ap_uint<15>(Foff + F) : ap_uint<15>(0)) : rp0;
        rs = nrun ? ap_uint<2>(1) : rs;
        // skid buffer: read ahead while fewer than 2 words wait and the CB has unread words (start-of-tick state);
        // the take pops the head
        const ap_uint<2> skn0 = skn;
        const bool popd = m0 && take;
        bool got = false;
        w256_t x;
        if (skn0 != 2 && e_rd < e_nw) got = e_in.read_nb(x);
        if (got) e_rd++;
        // the head after the pop: sk1 if two were in; the new word goes behind what stays
        const ap_uint<2> stay = skn0 - (popd ? 1 : 0);
        const ap_uint<256> h1 = sk1;
        if (popd) sk0 = h1;
        if (got && stay == 0) sk0 = x.data;
        if (got && stay == 1) sk1 = x.data;
        skn = stay + (got ? 1 : 0);
    }

    // ================================================================ drain
    const ap_uint<1> db_ = dbuf;
    const cbd_t dc = bc0[db_];
    // every condition below is a flat expression of start-of-tick registers and input flags (no nested branches)
    const bool dW = bs0[db_] == B_WAIT, dD = bs0[db_] == B_DRAIN;
    const ap_uint<11> dri = dr_i, drn = dr_n, dzi = dz_i;   // start-of-tick values
    {   // the drain length, computed while the last combine writes land
        const ap_uint<9> Zc = CB_Z(dc);
        const ap_uint<5> Kb = CB_BG2(dc) ? 10 : 22;
        const ap_uint<16> nz = (ap_uint<16>(Kb) + CB_MB(dc) - 2) * Zc;
        // the product goes through its own register (nz_r, one tick old) and the two word counts through a second
        // one, so that dr_n is written from registers and the drain's compares read dr_n as a register. dr_n is right from
        // the third B_WAIT tick; a buffer waits FWD + 1 = 7 ticks with dc stable before its drain reads dr_n.
        static ap_uint<16> nz_r = 0;
        static ap_uint<11> n1_r = 0, n2_r = 0;
        const ap_uint<11> n1q = n1_r, n2q = n2_r;
        const ap_uint<16> nzq = nz_r;
        if (dW) dr_n = n1q > n2q ? n1q : n2q;
        n1_r = (CB_EXN(dc) + 15) >> 4; n2_r = (nzq + 15) >> 4;
        nz_r = nz;
    }
    const bool dfwd = wc0[db_] == FWD;
    d_todrain = dW && dfwd;
    d_winc = dW && !dfwd;
    const bool dst = dr_started, dafl = drain_afull;
    const bool d_hdr = dD && !dst && !dafl;                 // the descriptor goes first
    const bool rd_all = dri == drn;
    const bool dread = dD && dst && dri < drn && !dafl;      // one word out
    d_re = dread; d_ra = dri;
    const bool zc = dzi < drn && (ap_uint<12>(dzi) + 2 <= dri || rd_all);   // clear two words behind the read
    d_we = dD && dst && zc; d_wa = dzi;
    d_free = dD && dst && rd_all && dzi == drn;
    dr_i = d_todrain ? ap_uint<11>(0) : dread ? ap_uint<11>(dri + 1) : dri;
    dz_i = d_todrain ? ap_uint<11>(0) : d_we ? ap_uint<11>(dzi + 1) : dzi;
    if (d_todrain) dr_started = false;
    if (d_hdr) { cbd_out.write(dc); dr_started = true; }
    if (d_free) { dbuf = ~dbuf; c_cb++; }

    // ================================================================ combine read + delayed write (ports)
    static bool rq_a = false, rq_prdy = false, rq_cstart = false, rq_cend = false, rq_todrain = false, rq_dfree = false;
    static ap_uint<1> rq_ab = 0, rq_pb = 0, rq_cb = 0, rq_db = 0;
    static ap_uint<3> rq_ast = B_READY;
    // merge per buffer: a buffer has one role at a time, so the requests below never collide on a buffer
    const bool c_re = bs0[cb_] == B_COMB;   // the combine reads at the word register (not the decision)
    const bool h_we = h_v[WDLY - 1];        // the write of the word computed WDLY ticks ago
    bool re[2], we[2];
    ap_uint<11> ra[2], wa[2];
    ap_uint<256> wd[2];
#pragma HLS ARRAY_PARTITION variable = re complete
#pragma HLS ARRAY_PARTITION variable = we complete
#pragma HLS ARRAY_PARTITION variable = ra complete
#pragma HLS ARRAY_PARTITION variable = wa complete
#pragma HLS ARRAY_PARTITION variable = wd complete
    for (int i = 0; i < 2; i++) {
#pragma HLS UNROLL
        const bool ci = cb_ == i, di = db_ == i;
        re[i] = (c_re && ci) || (d_re && di);
        ra[i] = (d_re && di) ? d_ra : w0r;
        const bool pw = p_we && p_b == i, dw = d_we && di, hw = h_we && h_b[WDLY - 1] == i;
        we[i] = pw || dw || hw;
        wa[i] = pw ? p_wa : dw ? d_wa : h_a[WDLY - 1];
        wd[i] = pw ? p_wd : dw ? ap_uint<256>(0) : h_d[WDLY - 1];
        // the write-landing counter: the drain counts (start-of-tick value), the combine's end (applied one tick
        // late with the state) resets
        const bool wrst = rq_cend && rq_cb == i;
        wcnt[i] = wrst ? ap_uint<3>(0) : (d_winc && di) ? ap_uint<3>(wc0[i] + 1) : wc0[i];
        // buffer state: the requests registered last tick (one-hot: each needs a different start state), AND-OR merged;
        // a section sees its own change two ticks later and never re-fires on it (its own registers move on)
        const bool ma = rq_a && rq_ab == i, mp = rq_prdy && rq_pb == i, mcs = rq_cstart && rq_cb == i, mce = wrst,
                   mdd = rq_todrain && rq_db == i, mdf = rq_dfree && rq_db == i;
        const bool keep = !(ma || mp || mcs || mce || mdd || mdf);
        bs[i] = (keep ? bs0[i] : ap_uint<3>(0)) | (ma ? rq_ast : ap_uint<3>(0)) | (mp ? ap_uint<3>(B_READY) : ap_uint<3>(0)) |
                (mcs ? ap_uint<3>(B_COMB) : ap_uint<3>(0)) | (mce ? ap_uint<3>(B_WAIT) : ap_uint<3>(0)) |
                (mdd ? ap_uint<3>(B_DRAIN) : ap_uint<3>(0)) | (mdf ? ap_uint<3>(B_FREE) : ap_uint<3>(0));
    }
    rq_a = a_v; rq_ab = nxt0; rq_ast = a_st; rq_prdy = p_rdy; rq_pb = p_b;
    rq_cstart = c_start; rq_cend = c_end; rq_cb = cb_; rq_todrain = d_todrain; rq_dfree = d_free; rq_db = db_;

    // ================================================================ the two buffers' ports
    ap_uint<256> rd0 = 0, rd1 = 0;
    if (re[0]) rd0 = db0[ra[0]];
    if (re[1]) rd1 = db1[ra[1]];
    if (we[0]) db0[wa[0]] = wd[0];
    if (we[1]) db1[wa[1]] = wd[1];

    // drain output
    if (dread) {
        w256_t o;
        o.data = db_ ? rd1 : rd0;
        o.keep = -1; o.strb = -1;
        o.last = dri == drn - 1;
        drain_out.write(o);
    }
    // combine compute, one tick after the decision (registered: the word, its lane values, the URAM data); the
    // forwarding choice (newest matching history entry) comes from registers only, in parallel with the data path
    static bool c2 = false;
    static ap_uint<11> c2a = 0;
    static ap_uint<1> c2b = 0;
    static bool c2bg2 = false;
    static ap_uint<256> c2v = 0, c2rd = 0;
    static ap_uint<FWD> fsel = 0;   // one-hot: the newest history entry holding the word (selected a tick ahead)
    ap_uint<256> nv = 0;
    if (c2) {
        ap_uint<256> fv = 0;
        const bool hit = fsel != 0;
        for (int k = 0; k < FWD; k++) {   // AND-OR over the one-hot select
#pragma HLS UNROLL
            fv |= fsel[k] ? h_d[k] : ap_uint<256>(0);
        }
        if (hit) {
            c_fwd++;
#ifndef __SYNTHESIS__
            d9_probe_fwd++;
#endif
        }
        const ap_uint<256> cur = hit ? fv : c2rd;
        for (int t = 0; t < 16; t++) {
#pragma HLS UNROLL
            ap_int<16> a = cur.range(16 * t + 15, 16 * t), b = c2v.range(16 * t + 15, 16 * t);
            ap_int<16> s = c2bg2 ? ap_int<16>(a + b) : addsat(a, b);
            nv.range(16 * t + 15, 16 * t) = s;
        }
    }
    for (int k = FWD - 1; k > 0; k--) {
#pragma HLS UNROLL
        h_v[k] = h_v[k - 1]; h_a[k] = h_a[k - 1]; h_d[k] = h_d[k - 1]; h_b[k] = h_b[k - 1];
    }
    h_v[0] = c2; h_a[0] = c2a; h_d[0] = nv; h_b[0] = c2b;
    // next tick's forwarding select: the history as it will be then (just shifted) against the word decided now
    // (the word register w0r and buffer cb_: registers only, no data)
    {
        ap_uint<FWD> fs = 0;
        bool newer = false;
        for (int k = 0; k < FWD; k++) {
#pragma HLS UNROLL
            const bool m = h_v[k] && h_b[k] == cb_ && h_a[k] == w0r;
            fs[k] = m && !newer;
            newer = newer || m;
        }
        fsel = fs;
    }
    // this tick's decided word -> next tick's compute (its URAM data was read this tick)
    c2 = comp; c2a = cw_a; c2b = cb_; c2bg2 = bg2; c2v = cw_v; c2rd = cb_ ? rd1 : rd0;
    // FWD > WDLY: entries past WDLY - 1 are written already and kept only for forwarding
    n_cb = c_cb; n_fwd = c_fwd; n_pref_w = c_pw; err = c_err;
}
