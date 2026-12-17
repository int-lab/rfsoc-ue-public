// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_refork.cpp: Forks the FFT's resource elements: to the stages in the fabric and, filtered, to the software.
// In plain words. This block sits between ue_fft's packet output and the two consumers
//   * it passes the in-band register writes (rg from ue_rxp) on to ue_fft, with one change: STREAM's RE_EN is OR-ed
//     with RING_EN (and a STREAM2 write is turned into a STREAM write), so the FFT runs when the host OR the ring wants
//     REs;
//   * it keeps a SHADOW slot grid with ue_fft's exact rules (START, ALIGN incl. its rejection, SLIP, FRAME_SET), and at
//     every slot start it decides for that slot: host gets REs (STREAM RE_EN, STREAM2 RE_HOST_EN, and with SSB_ONLY
//     the 40-slot host mask) and ring gets REs (RING_EN). The decisions sit in a 40-entry table indexed by
//     20 (sfn & 1) + slot, and each RE_DL packet is looked up by its own label, so a switch acts on whole slots, at the
//     same slot start as ue_fft's own STREAM switch;
//   * each packet is copied whole to the host FIFO and / or the ring FIFO. A full FIFO (afull at the packet's
//     decision) drops that copy only and sets GAP_BEFORE on the next copy of the same branch; host copies also get
//     the host drop count added in aux3 [31:16].
//   * SLOT_TICK: at T(n) - TICK_LEAD the shadow grid emits a tick event (3 x 128 bit, to ue_recmux through a CDC FIFO)
//     with T(n) (a slip that is pending but not yet decided is included and flagged), the labels and its counters;
//   * slot_g: a Gray-coded slot counter (+1 at every shadow slot start) and grid_v for the d8_clk side (xpm_cdc_gray);
//   * self-check: every symbol-0 upper packet's ts must equal T(label) + CP0 - backoff of the shadow grid, else
//     grid_mis++ (the shadow grid and ue_fft disagree). The packet decision needs aux0 (frame byte 54 = beat 6), so
//     packets wait in a 16-entry queue for <= 7 clocks.
//   * now_g = {frame [30:21], slot [20:16], index [15:0]} of the ALIGNed grid (OAI's SFN / slot), the index counted
//     in rf_clk ticks since the slot's first sample (0..61439 at both rates, the units of ue_time's now32, which the
//     cores were set up for: spslot / d_ul 61440, PS_SLOT); 0 while no grid is valid.
//   * gts = {now_g [95:64], T [63:0]}: T = the board counter (sample timestamps, OAI's) of the current grid slot's first
//     sample = OAI's rx timestamp of that slot - firstSymSamp (the ALIGN counter for slot 0 of the ALIGN frame). One
//     port, so ue_ultime2 reads the slot label and its start in the same clock (two ports could straddle a slot
//     start). Both are registers written in the same clock as the slot label (slot start: index 0, T = that sample's
//     counter). A SLIP is applied by this grid (as by ue_fft) at sample L - 1024 of slot 19, so slot 0 of the next
//     frame moves; a SLIP written after that point in slot 19 waits for the next slot 19 (F = the frame after next).
//     The field is valid from the SLIP write until F's slot 0 starts (then gts[63:0] = T(F.0) already contains it).
//     Why: ue_ultime2 stamps a UL job from {now, T(now)} + slot distance; a job for slot F.4 that arrived before F.0
//     missed the slip, one that arrived after got it - the race behind every UL stamp diff of the uplink comparison (118k,
//     later; this difference is intended.
//   Nothing else changes.
// srst: soft reset (FAB_RST RING), taken at the next packet boundary: queue state re-armed, GAP set on both branches.
#include "../common/ue_u9msg.h"
#include "../common/ue3_common.h"

#define QD 16

void ue_refork(ap_uint<33> rxo, ap_uint<1> run, ap_uint<1> rate61, ap_uint<137> rg_in, ap_uint<137> &rg_out,
               hls::stream<pkt_t> &fin, hls::stream<pkt_t> &host, hls::stream<pkt_t> &ring,
               hls::stream<u9_t128_t> &tick, ap_uint<1> host_afull, ap_uint<1> ring_afull, ap_uint<1> tick_afull,
               ap_uint<1> srst, ap_uint<8> &slot_g, ap_uint<1> &grid_v, ap_uint<9> backoff,
               ap_uint<32> &host_pkts, ap_uint<32> &host_full, ap_uint<32> &host_mask, ap_uint<32> &ring_pkts,
               ap_uint<32> &ring_drop, ap_uint<32> &ticks, ap_uint<32> &grid_mis, ap_uint<32> &tick_drop,
               ap_uint<32> &state, ap_uint<64> &hmask_o, ap_uint<32> &now_g, ap_uint<128> &gts)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=rxo
#pragma HLS INTERFACE mode=ap_none port=run
#pragma HLS INTERFACE mode=ap_none port=rate61
#pragma HLS INTERFACE mode=ap_none port=rg_in
#pragma HLS INTERFACE mode=ap_none port=rg_out
#pragma HLS INTERFACE mode=axis port=fin
#pragma HLS INTERFACE mode=axis port=host
#pragma HLS INTERFACE mode=axis port=ring
#pragma HLS INTERFACE mode=axis port=tick
#pragma HLS INTERFACE mode=ap_none port=host_afull
#pragma HLS INTERFACE mode=ap_none port=ring_afull
#pragma HLS INTERFACE mode=ap_none port=tick_afull
#pragma HLS INTERFACE mode=ap_none port=srst
#pragma HLS INTERFACE mode=ap_none port=slot_g
#pragma HLS INTERFACE mode=ap_none port=grid_v
#pragma HLS INTERFACE mode=s_axilite port=backoff bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_full bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_mask bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ring_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ring_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ticks bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=grid_mis bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tick_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hmask_o bundle=ctrl
#pragma HLS INTERFACE mode=ap_none port=now_g
#pragma HLS INTERFACE mode=ap_none port=gts
#pragma HLS PIPELINE II=1 style=flp
    // ---- shadow grid (ue_fft's rules, copied) ----
    static bool run_prev = false, r61 = false;
    static ap_uint<64> c = 0;
    static bool g_valid = false;
    static ap_uint<17> p = 0, slot_len = 61440;
    static ap_uint<5> slot = 0; static ap_uint<10> sfn = 0, hfn = 0;
    static bool nx_al = false, nx_end = false;
    static bool align_pend = false; static ap_uint<64> a_c = 0; static ap_uint<10> a_sfn = 0, a_hfn = 0;
    static bool fs_pend = false; static ap_uint<10> fs_sfn = 0, fs_hfn = 0;
    static bool slip_pend = false; static ap_int<10> slip_d = 0; static ap_uint<10> slip_T = 0;
    static ap_uint<17> pt = 0;   // rf_clk ticks since the current grid slot's first sample (now_g's index)
    static ap_uint<64> t_cur = 0, t_prev = 0; static ap_uint<15> l_cur = 0x7FFF, l_prev = 0x7FFF;   // {sfn, slot} of the last two slot starts
    static ap_uint<8> sg = 0;
    // ---- switches (requested; applied at the shadow slot start) ----
    static bool iq_last = true, re_last = false;          // the host's last STREAM word
    static bool s_host = true, s_ring = false, s_ssb = false;
    static ap_uint<40> hm = 0xFFFFFFFFFFull;
    static ap_uint<17> lead = 0;
    static bool tab_h[40], tab_r[40];
#pragma HLS ARRAY_PARTITION variable=tab_h complete
#pragma HLS ARRAY_PARTITION variable=tab_r complete
    // ---- fork queue ----
    static ap_uint<73> q[QD];
#pragma HLS ARRAY_PARTITION variable=q complete
    static ap_uint<4> qw = 0, qr = 0;
    static ap_uint<4> ib = 0, ob = 0;                    // beat index in the packet (saturating at 15), in / out side
    static ap_uint<1> ip = 0, op = 0;                    // packet parity, in / out side
    static bool dv[2] = {false, false}, th[2] = {false, false}, tr[2] = {false, false}, gh[2] = {false, false}, grr[2] = {false, false};
#pragma HLS ARRAY_PARTITION variable=dv complete
#pragma HLS ARRAY_PARTITION variable=th complete
#pragma HLS ARRAY_PARTITION variable=tr complete
#pragma HLS ARRAY_PARTITION variable=gh complete
#pragma HLS ARRAY_PARTITION variable=grr complete
    static ap_uint<16> ph_drop[2] = {0, 0};
    static bool gap_h = false, gap_r = false;
    static bool sym0up = false; static ap_uint<15> lab = 0; static ap_uint<64> pts = 0;
    static bool rst_pend = false;
    // ---- tick ----
    static ap_uint<2> tk_left = 0; static ap_uint<384> tk = 0;
    static ap_uint<32> r_hp = 0, r_hf = 0, r_hm = 0, r_rp = 0, r_rd = 0, r_tk = 0, r_mis = 0, r_tkd = 0;
    static bool mis_since = false;

    const bool rn = run;
    if (rn && !run_prev) {
        c = 0; r61 = rate61; g_valid = false; align_pend = false; slip_pend = false; fs_pend = false;
        nx_al = false; nx_end = false; iq_last = true; re_last = false; s_host = true; s_ring = false; s_ssb = false;
        hm = 0xFFFFFFFFFFull; lead = 0; l_cur = 0x7FFF; l_prev = 0x7FFF;
    }
    run_prev = rn;
    const ap_uint<9> CP0 = r61 ? 176 : 352;
    const ap_uint<17> L = r61 ? 30720 : 61440;

    // ---- registers: watch, and pass on to ue_fft (STREAM's RE_EN OR-ed with RING_EN) ----
    ap_uint<137> ro = rg_in;
    if (rg_in[136]) {
        ap_uint<8> id = rg_in(135, 128); ap_uint<64> a0 = rg_in(63, 0); ap_uint<32> a1 = rg_in(95, 64);
        if (id == REG_ALIGN) {
            if (rn && a0 > c) { align_pend = true; a_c = a0; a_sfn = a1(9, 0); a_hfn = a1(25, 16); }
        } else if (id == REG_FRAME_SET) { fs_pend = true; fs_sfn = a0(9, 0); fs_hfn = a0(25, 16); }
        else if (id == REG_SLIP) {
            ap_int<16> d = a0(15, 0);
            ap_int<10> dc = d > 255 ? ap_int<10>(255) : d < -255 ? ap_int<10>(-255) : ap_int<10>(d);
            slip_d = dc; slip_T = a0(25, 16); slip_pend = dc != 0;
        } else if (id == REG_STREAM) {
            iq_last = a0[0]; re_last = a0[1];
            ro[1] = a0[1] || s_ring;
        } else if (id == U9_REG_STREAM2) {
            s_host = a0[U9_S2_HOST]; s_ring = a0[U9_S2_RING]; s_ssb = a0[U9_S2_SSB];
            ap_uint<137> g = rg_in; g(135, 128) = REG_STREAM; g(63, 0) = 0; g[0] = iq_last;
            g[1] = re_last || a0[U9_S2_RING];
            ro = g;
        } else if (id == U9_REG_HOSTMASK) { hm = a0(39, 0); }
        else if (id == U9_REG_TICKLEAD) { lead = a0(16, 0) >= L ? ap_uint<17>(L - 1) : ap_uint<17>(a0(16, 0)); }
    }
    rg_out = ro;

    // ---- shadow grid ----
    const bool v = rxo[32] && rn;
    bool g_ss = false;   // a grid slot started in this clock
    bool tk_fire = false, tk_first = false, tk_slip = false; ap_uint<64> tk_T = 0, tk_E = c; ap_uint<10> tk_sfn = 0, tk_hfn = 0; ap_uint<5> tk_slot = 0;
    if (v) {
        bool slot_start = false;
        if (nx_al) {
            g_valid = true; p = 0; slot = 0; sfn = a_sfn; hfn = a_hfn; align_pend = false; slip_pend = false; slot_start = true;
        } else if (g_valid) {
            if (nx_end) {
                p = 0; slot_start = true;
                if (slot == 19) {
                    slot = 0;
                    if (fs_pend) { sfn = fs_sfn; hfn = fs_hfn; fs_pend = false; }
                    else { if (sfn == 1023) hfn++; sfn++; }
                } else slot++;
            } else p++;
        }
        g_ss = slot_start;
        if (slot_start) {
            slot_len = L;
            ap_uint<6> ix = sfn[0] ? ap_uint<6>(slot + 20) : ap_uint<6>(slot);
            bool hon = re_last && s_host && (!s_ssb || hm[ix]);
            tab_h[ix] = hon; tab_r[ix] = s_ring;
            t_prev = t_cur; l_prev = l_cur; t_cur = c; l_cur = (sfn, slot);
            sg = sg + 1;
            if (lead == 0) { tk_fire = true; tk_T = c; tk_sfn = sfn; tk_hfn = hfn; tk_slot = slot; tk_first = nx_al; }
        }
        if (g_valid && slot == 19 && p == L - 1024 && slip_pend) {
            slot_len = ap_uint<17>(ap_int<18>(L) + slip_d); slip_pend = false;
        }
        // tick for the next slot, TICK_LEAD samples ahead
        if (lead != 0 && g_valid && !slot_start && p == ap_uint<17>(slot_len - lead)) {
            tk_fire = true; tk_T = c + lead;
            tk_slot = slot == 19 ? ap_uint<5>(0) : ap_uint<5>(slot + 1);
            tk_sfn = slot == 19 ? (fs_pend ? fs_sfn : ap_uint<10>(sfn + 1)) : sfn;
            tk_hfn = slot == 19 ? (fs_pend ? fs_hfn : (sfn == 1023 ? ap_uint<10>(hfn + 1) : hfn)) : hfn;
            if (slot == 19 && slip_pend) { tk_T = ap_uint<64>(ap_int<65>(tk_T) + slip_d); tk_slip = true; }
        }
        if (lead != 0 && align_pend && a_c == c + lead) {
            tk_fire = true; tk_T = a_c; tk_sfn = a_sfn; tk_hfn = a_hfn; tk_slot = 0; tk_first = true;
        }
        c++;
    }
    nx_al = align_pend && a_c == c;
    nx_end = g_valid && p == slot_len - 1;

    // ---- fork: input side (one beat per clock at most; the queue never fills: QD > 7 + 1) ----
    pkt_t b;
    if (fin.read_nb(b)) {
        q[qw] = (ap_uint<1>(b.last), b.keep, b.data); qw++;
        if (ib == 6) {
            ap_uint<16> a0lo = b.data(63, 48);         // bytes 54-55 = aux0 [15:0]
            ap_uint<10> ps = a0lo(9, 0); ap_uint<5> psl = a0lo(14, 10);
            ap_uint<6> ix = ps[0] ? ap_uint<6>(psl + 20) : ap_uint<6>(psl);
            bool wh = tab_h[ix], wr = tab_r[ix];
            bool takeh = wh && !host_afull, taker = wr && !ring_afull;
            if (wh && host_afull) { r_hf++; }
            if (!wh) r_hm++;
            if (wr && ring_afull) { r_rd++; }
            dv[ip] = true; th[ip] = takeh; tr[ip] = taker;
            gh[ip] = gap_h; grr[ip] = gap_r;
            if (takeh) gap_h = false; else if (wh) gap_h = true;
            if (taker) gap_r = false; else if (wr) gap_r = true;
            ph_drop[ip] = r_hf(15, 0) + ((wh && host_afull) ? 1 : 0);
            lab = (ps, psl);
        }
        if (ib == 5) sym0up = b.data[48 + RF_UPPER] == 1;            // flags (byte 46) b2: upper half
        if (ib == 6) sym0up = sym0up && b.data[63] == 0;               // aux0 [15] = symbol bit 0
        if (ib == 7) { sym0up = sym0up && b.data(2, 0) == 0; pts(47, 0) = b.data(63, 16); }   // symbol bits 3:1; ts [47:0]
        if (ib == 8) {
            pts(63, 48) = b.data(15, 0);
            if (sym0up) {
                ap_uint<64> e = 0; bool ok = false;
                if (lab == l_cur) { e = t_cur + CP0 - backoff; ok = pts == e; }
                else if (lab == l_prev) { e = t_prev + CP0 - backoff; ok = pts == e; }
                if (!ok) { r_mis++; mis_since = true; }
            }
        }
        if (b.last && ib < 6) { dv[ip] = true; th[ip] = false; tr[ip] = false; }   // a runt (never from ue_fft): dropped
        if (b.last) { ib = 0; ip = ip + 1; } else if (ib != 15) ib++;
    }

    // ---- fork: output side ----
    if (qr != qw && dv[op]) {
        ap_uint<73> e = q[qr];
        pkt_t o; o.data = e(63, 0); o.keep = e(71, 64); o.strb = e(71, 64); o.last = e[72];
        pkt_t oh = o, orr = o;
        if (ob == 5) { oh.data[48] = oh.data[48] | gh[op]; orr.data[48] = orr.data[48] | grr[op]; }
        if (ob == 9) { ap_uint<16> d = oh.data(47, 32); oh.data(47, 32) = d + ph_drop[op]; }
        // plain writes that never wait: afull (prog_full) means "less than one RE packet + 16 beats free" (rule + the
        // 16-entry queue), checked at the packet's decision; a failing write_nb could freeze this free-running pipeline in
        // RTL
        if (th[op]) host.write(oh);
        if (tr[op]) ring.write(orr);
        qr++;
        if (o.last) {
            if (th[op]) r_hp++;
            if (tr[op]) r_rp++;
            dv[op] = false; ob = 0; op = op + 1;
            if (rst_pend) { gap_h = true; gap_r = true; rst_pend = false; }
        } else if (ob != 15) ob++;
    }
    if (srst) rst_pend = true;

    // ---- tick events (3 beats) ----
    if (tk_left != 0) {
        u9_t128_t t; t.keep = -1; t.strb = -1;
        ap_uint<2> k = 3 - tk_left;
        t.data = tk(128 * k + 127, 128 * k); t.last = tk_left == 1;
        tick.write(t); tk_left--;
    } else if (tk_fire) {
        if (tick_afull) r_tkd++;
        else {
            ap_uint<384> x = 0;
            x(63, 0) = tk_T; x(127, 64) = tk_E;
            x(137, 128) = tk_sfn; x(142, 138) = tk_slot; x(153, 144) = tk_hfn;
            x[154] = tk_slip; x[155] = tk_first; x[156] = mis_since;
            x(191, 160) = r_hf; x(223, 192) = r_hm; x(255, 224) = r_rd;
            x(287, 256) = r_mis; x(319, 288) = r_hp; x(351, 320) = r_rp; x(383, 352) = r_tk + 1;
            tk = x; tk_left = 3; mis_since = false;
            u9_t128_t t; t.keep = -1; t.strb = -1; t.data = x(127, 0); t.last = 0;
            tick.write(t); tk_left = 2;
        }
        r_tk++;
    }

    slot_g = sg ^ (sg >> 1);
    grid_v = g_valid ? 1 : 0;
    // the UL slot clock (see the header); the index counts every clock (at 61.44 MS/s two per sample)
    if (g_ss) pt = 0; else if (g_valid && pt != 0x1FFFF) pt++;
    {
        ap_uint<32> ng = 0;
        if (g_valid) { ng(30, 21) = sfn; ng(20, 16) = slot; ng(15, 0) = pt[16] ? ap_uint<16>(0xFFFF) : ap_uint<16>(pt(15, 0)); }
        now_g = ng;
        ap_uint<128> gt = 0;
        gt(95, 64) = ng;
        if (g_valid) gt(63, 0) = t_cur;
        {   // the slip that will move a coming frame start (see the header)
            const ap_uint<10> nf1 = fs_pend ? fs_sfn : ap_uint<10>(sfn + 1);     // the next frame's number (as the tick's)
            const bool decided = slot == 19 && slot_len != L;                     // applied to this slot 19: moves nf1.0
            const bool late_wr = slot == 19 && p > ap_uint<17>(L - 1024);         // pending, but past this slot's decision point
            if (g_valid && (decided || slip_pend)) {
                gt[127] = 1;
                gt(121, 112) = (slip_pend && late_wr) ? ap_uint<10>(nf1 + 1) : nf1;
                gt(105, 96) = ap_uint<10>(slip_d);
            }
        }
        gts = gt;
    }
    host_pkts = r_hp; host_full = r_hf; host_mask = r_hm; ring_pkts = r_rp; ring_drop = r_rd; ticks = r_tk;
    grid_mis = r_mis; tick_drop = r_tkd;
    ap_uint<32> st = 0; st(9, 0) = sfn; st(14, 10) = slot; st[16] = g_valid; st[17] = iq_last; st[18] = re_last;
    st[19] = s_host; st[20] = s_ring; st[21] = s_ssb; st(30, 24) = lead(16, 10);
    state = st; hmask_o = hm;
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)   // (UE_NO_COMPAT: co-simulation of the top)
void ue_refork(ap_uint<33> rxo, ap_uint<1> run, ap_uint<1> rate61, ap_uint<137> rg_in, ap_uint<137> &rg_out,
               hls::stream<pkt_t> &fin, hls::stream<pkt_t> &host, hls::stream<pkt_t> &ring,
               hls::stream<u9_t128_t> &tick, ap_uint<1> host_afull, ap_uint<1> ring_afull, ap_uint<1> tick_afull,
               ap_uint<1> srst, ap_uint<8> &slot_g, ap_uint<1> &grid_v, ap_uint<9> backoff,
               ap_uint<32> &host_pkts, ap_uint<32> &host_full, ap_uint<32> &host_mask, ap_uint<32> &ring_pkts,
               ap_uint<32> &ring_drop, ap_uint<32> &ticks, ap_uint<32> &grid_mis, ap_uint<32> &tick_drop,
               ap_uint<32> &state, ap_uint<64> &hmask_o, ap_uint<32> &now_g, ap_uint<96> &gts)
{
    ap_uint<128> g;
    ue_refork(rxo, run, rate61, rg_in, rg_out, fin, host, ring, tick, host_afull, ring_afull, tick_afull, srst, slot_g, grid_v, backoff,
              host_pkts, host_full, host_mask, ring_pkts, ring_drop, ticks, grid_mis, tick_drop, state, hmask_o, now_g, g);
    gts = g(95, 0);
}
#endif
