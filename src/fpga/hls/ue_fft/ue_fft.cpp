// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_fft.cpp: Receive front end: cyclic-prefix removal, frequency-offset correction, FFT input, resource-element
//   output.
// ue_fft: the RX front end of ue_u4.bit. One call = one rf_clk tick; never stalls. registers -> slot grid (ALIGN,
// FRAME_SET, SLIP) and the stream switches RX samples (ue_hb.rxo, one per sample strobe; phase continuous from START)
// -> FFT window of each symbol: start = slot start + CP0 + l (N + CP1) - backoff, N samples -> xfft (AXIS, TLAST)
// xfft output -> trim (2048 only: rounding 1/sqrt(2)) -> OAI rotation (conj of rot_tbl[symbol + 14 (slot mod 2)]) ->
// OAI timeshift (ts_tbl[RE]) -> the occupied bins as two RE_DL packets per symbol: upper half (bins 0..half-1 = REs
// half..2 half-1) first, then the lower half (bins N-half..N-1 = REs 0..half-1).
// N = 4096 / 2048, CP0 = 352 / 176, CP1 = 288 / 144, slot = 61440 / 30720 samples for rate61 = 0 / 1 (latched at
// START). The xfft config word is a constant per rate on a wire: [7:0] NFFT (12 / 11), [8] FWD_INV = 1, [20:9]
// SCALE_SCH; cfg_ovr[31] = 1 replaces the whole word (bring-up). Slot grid: p = position of the current sample in the
// slot. ALIGN: the sample with counter c_align is p = 0 of slot 0 of frame sfn (xfft reset, pending slips cleared).
// SLIP: decided 1024 samples before the end of slot 19: that slot gets slot + delta samples (delta clamped to +-255);
// SLIP_LATE when the next frame is not the target frame. NCO_RX and STREAM are applied at the next slot start (at
// once while there is no grid). RE_DL packets go into a packet-mode FIFO; when it cannot take one more whole packet
// at a packet start (re_afull) the packet is dropped whole and the next one sent has GAP_BEFORE. A packet is also
// dropped if the previous one has not left the core's small queue (cannot happen at one bin per tick). Software
// tables (rot_tbl 28 entries as OAI's symbol_rotation[dl], ts_tbl N_RE entries) are read through shadow copies
// refreshed one entry per tick: write them only while RE is off.
#include "../common/ue3_common.h"
#include "../common/nco_tbl.h"

#define HB 10
#define QN 64
#define VIS 16
#define MQ 8

static inline void put8(ap_uint<640> &h, int j, ap_uint<8> v) {
#pragma HLS INLINE
    h(8 * j + 7, 8 * j) = v;
}
static inline void put16be(ap_uint<640> &h, int j, ap_uint<16> v) {
#pragma HLS INLINE
    put8(h, j, v(15, 8)); put8(h, j + 1, v(7, 0));
}
static inline void put16le(ap_uint<640> &h, int j, ap_uint<16> v) {
#pragma HLS INLINE
    put8(h, j, v(7, 0)); put8(h, j + 1, v(15, 8));
}
static inline void put32le(ap_uint<640> &h, int j, ap_uint<32> v) {
#pragma HLS INLINE
    put16le(h, j, v(15, 0)); put16le(h, j + 2, v(31, 16));
}
static ap_uint<640> build_hdr(ap_uint<48> bmac, ap_uint<48> hmac, ap_uint<32> bip, ap_uint<32> hip, ap_uint<16> bport,
                              ap_uint<16> hport, ap_uint<8> type, ap_uint<16> flags, ap_uint<16> ns, ap_uint<32> seq,
                              ap_uint<32> aux0, ap_uint<64> ts, ap_uint<32> aux1, ap_uint<32> aux2, ap_uint<32> aux3,
                              ap_uint<16> aux4)
{
#pragma HLS INLINE
    ap_uint<640> h = 0;
    for (int k = 0; k < 6; k++) { put8(h, k, hmac(47 - 8 * k, 40 - 8 * k)); put8(h, 6 + k, bmac(47 - 8 * k, 40 - 8 * k)); }
    put16be(h, 12, 0x0800);
    ap_uint<16> iplen = 66 + 4 * ns, udplen = 46 + 4 * ns;
    put8(h, 14, 0x45); put8(h, 15, 0);
    put16be(h, 16, iplen); put16be(h, 18, 0); put16be(h, 20, 0x4000); put8(h, 22, 64); put8(h, 23, 17);
    ap_uint<20> sum = ap_uint<20>(0x4500) + iplen + 0x4000 + 0x4011 + bip(31, 16) + bip(15, 0) + hip(31, 16) + hip(15, 0);
    ap_uint<17> s1 = ap_uint<17>(sum(15, 0)) + sum(19, 16);
    ap_uint<16> s2 = s1(15, 0) + s1[16];
    put16be(h, 24, ~s2);
    for (int k = 0; k < 4; k++) { put8(h, 26 + k, bip(31 - 8 * k, 24 - 8 * k)); put8(h, 30 + k, hip(31 - 8 * k, 24 - 8 * k)); }
    put16be(h, 34, bport); put16be(h, 36, hport); put16be(h, 38, udplen); put16be(h, 40, 0);
    put16le(h, 42, 0x5155); put8(h, 44, 1); put8(h, 45, type); put16le(h, 46, flags);
    put16le(h, 48, ns); put32le(h, 50, seq); put32le(h, 54, aux0);
    put32le(h, 58, ts(31, 0)); put32le(h, 62, ts(63, 32));
    put32le(h, 66, aux1); put32le(h, 70, aux2); put32le(h, 74, aux3); put16le(h, 78, aux4);
    return h;
}

void ue_fft(ap_uint<33> rxo, ap_uint<1> run, ap_uint<1> rate61, ap_uint<137> rg, ap_uint<1> re_afull,
            hls::stream<fft_t> &fin, hls::stream<fto_t> &fout, ap_uint<1> &fft_rstn, ap_uint<24> &fft_cfg,
            hls::stream<pkt_t> &out, ap_uint<1> &iq_en,
            ap_uint<48> board_mac, ap_uint<48> host_mac, ap_uint<32> board_ip, ap_uint<32> host_ip,
            ap_uint<16> board_port, ap_uint<16> host_port, ap_uint<11> re_half, ap_uint<9> backoff, ap_uint<1> rot_en,
            ap_uint<8> dsa, ap_uint<32> cfg_ovr, ap_uint<32> rot_tbl[32], ap_uint<32> ts_tbl[4096],
            ap_uint<32> &re_pkts, ap_uint<32> &re_drops, ap_uint<32> &fft_ovf, ap_uint<32> &win_syms,
            ap_uint<32> &win_skips, ap_uint<32> &fin_drops, ap_uint<32> &no_meta, ap_uint<32> &align_rej,
            ap_uint<32> &slip_late, ap_uint<32> &slips, ap_uint<32> &reg_writes, ap_uint<32> &grid, ap_uint<32> &lat_up,
            ap_uint<32> &lat_lo, ap_uint<32> &last_wseq, ap_uint<32> &nco_w, ap_uint<32> &cycles)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=rxo
#pragma HLS INTERFACE mode=ap_none port=run
#pragma HLS INTERFACE mode=ap_none port=rate61
#pragma HLS INTERFACE mode=ap_none port=rg
#pragma HLS INTERFACE mode=ap_none port=re_afull
#pragma HLS INTERFACE mode=axis port=fin
#pragma HLS INTERFACE mode=axis port=fout
#pragma HLS INTERFACE mode=ap_none port=fft_rstn
#pragma HLS INTERFACE mode=ap_none port=fft_cfg
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=ap_none port=iq_en
#pragma HLS INTERFACE mode=s_axilite port=board_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_port bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_port bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_half bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=backoff bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rot_en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=dsa bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cfg_ovr bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rot_tbl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ts_tbl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_drops bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fft_ovf bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=win_syms bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=win_skips bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fin_drops bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=no_meta bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=align_rej bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=slip_late bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=slips bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=reg_writes bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=grid bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lat_up bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lat_lo bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=last_wseq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nco_w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    // ---- state ----
    static bool run_prev = false, r61 = false;
    static ap_uint<64> c = 0;
    static bool g_valid = false, iq = true, re_on = false, re_slot = false;
    static ap_uint<17> p = 0, slot_len = 61440, wnext = 0;
    static ap_uint<5> slot = 0; static ap_uint<10> sfn = 0, hfn = 0;
    static ap_uint<4> wsym = 0;
    static bool nx_al = false, nx_end = false;       // "the next sample is the ALIGN sample / the first of a new slot" (registered: timing)
    static bool win_on = false; static ap_uint<13> wcnt = 0;
    static bool align_pend = false; static ap_uint<64> a_c = 0; static ap_uint<10> a_sfn = 0, a_hfn = 0;
    static bool fs_pend = false; static ap_uint<10> fs_sfn = 0, fs_hfn = 0;
    static bool slip_pend = false, slip_next = false, late_next = false, f_slip = false, f_late = false, f_nco = false;
    static ap_int<10> slip_d = 0; static ap_uint<10> slip_T = 0;
    static ap_uint<32> w_rx = 0, w_pend = 0, ph = 0; static bool w_pend_v = false;
    static bool st_pend_v = false; static ap_uint<2> st_pend = 0;
    static ap_uint<5> rst_cnt = 0;
    static ap_uint<32> wseq = 0;
    // symbol meta FIFO: window start -> first output bin
    static ap_uint<112> mq[MQ];
#pragma HLS ARRAY_PARTITION variable=mq complete
    static ap_uint<4> mw = 0, mr = 0;
    static ap_uint<112> cur = 0; static bool cur_v = false;
    static ap_int<16> rr = 0, ri = 0;
    static bool ovf_rep = false, ovf_acc = false, pk_drop = false, pair = false, gap = false;
    static iq_t lo_reg = 0;
    // shadow tables
    static ap_uint<32> rot_sh[32], ts_sh[4096];
#pragma HLS DEPENDENCE variable=rot_sh inter false
#pragma HLS DEPENDENCE variable=ts_sh inter false
#pragma HLS BIND_STORAGE variable=ts_sh type=ram_s2p impl=bram latency=2
    static ap_uint<12> cp_k = 0;
    // output queue
    static ap_uint<65> q[QN];
#pragma HLS DEPENDENCE variable=q inter false
    static ap_uint<7> qw = 0, qr = 0;
    static ap_uint<7> qw_d[VIS];
#pragma HLS ARRAY_PARTITION variable=qw_d complete
    static ap_uint<4> hdr_left = 0; static ap_uint<640> hdr = 0;
    static ap_uint<32> seq = 0;
    static ap_uint<32> r_pk = 0, r_drop = 0, r_ovf = 0, r_wins = 0, r_wskip = 0, r_fdrop = 0, r_nometa = 0, r_arej = 0,
                       r_slate = 0, r_slips = 0, r_regs = 0, r_latu = 0, r_latl = 0, r_cyc = 0;

    const bool rn = run;
    if (rn && !run_prev) {
        c = 0; r61 = rate61; g_valid = false; iq = true; re_on = false; re_slot = false; w_rx = 0; w_pend_v = false;
        st_pend_v = false; ph = 0; align_pend = false; slip_pend = false; slip_next = false; fs_pend = false;
        rst_cnt = 16; win_on = false; mw = 0; mr = 0; cur_v = false; nx_al = false; nx_end = false;
    }
    run_prev = rn;
    const ap_uint<13> N = r61 ? 2048 : 4096;
    const ap_uint<9> CP0 = r61 ? 176 : 352, CP1 = r61 ? 144 : 288;
    const ap_uint<17> L = r61 ? 30720 : 61440;
    const ap_uint<12> half = re_half;
    const ap_uint<13> nmh = N - half;

    // shadow refresh
    rot_sh[cp_k(4, 0)] = rot_tbl[cp_k(4, 0)];
    ts_sh[cp_k] = ts_tbl[cp_k];
    cp_k++;

    // ---- registers ----
    if (rg[136]) {
        ap_uint<8> id = rg(135, 128); ap_uint<64> a0 = rg(63, 0); ap_uint<32> a1 = rg(95, 64);
        r_regs++; wseq = rg(127, 96);
        if (id == REG_ALIGN) {
            if (rn && a0 > c) { align_pend = true; a_c = a0; a_sfn = a1(9, 0); a_hfn = a1(25, 16); } else r_arej++;
        } else if (id == REG_FRAME_SET) { fs_pend = true; fs_sfn = a0(9, 0); fs_hfn = a0(25, 16); }
        else if (id == REG_SLIP) {
            ap_int<16> d = a0(15, 0);
            ap_int<10> dc = d > 255 ? ap_int<10>(255) : d < -255 ? ap_int<10>(-255) : ap_int<10>(d);
            slip_d = dc; slip_T = a0(25, 16); slip_pend = dc != 0;
        } else if (id == REG_NCO_RX) {
            if (!g_valid) w_rx = a0(31, 0); else { w_pend = a0(31, 0); w_pend_v = true; }
        } else if (id == REG_STREAM) {
            if (!g_valid) { iq = a0[0]; re_on = a0[1]; } else { st_pend = a0(1, 0); st_pend_v = true; }
        }
    }

    bool in_reset = rst_cnt != 0;
    fft_rstn = in_reset ? 0 : 1;
    if (in_reset) rst_cnt--;

    // ---- sample domain: grid, NCO, windows ----
    const bool v = rxo[32] && rn;
    const iq_t x = rxo(31, 0);
    bool do_wr = false, wr_last = false;
    ap_uint<12> nidx = ph(31, 20);
    bool bypass = true;
    if (v) {
        bool slot_start = false;
        if (nx_al) {
            g_valid = true; p = 0; slot = 0; sfn = a_sfn; hfn = a_hfn; align_pend = false; rst_cnt = 16; win_on = false;
            mw = 0; mr = 0; cur_v = false; slip_pend = false; slip_next = false; slot_start = true;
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
        if (slot_start) {
            if (w_pend_v) { w_rx = w_pend; w_pend_v = false; f_nco = true; } else f_nco = false;
            if (st_pend_v) { iq = st_pend[0]; re_on = st_pend[1]; st_pend_v = false; }
            wsym = 0; wnext = CP0 - backoff; slot_len = L;
            f_slip = slip_next; f_late = late_next; slip_next = false; late_next = false;
            re_slot = re_on;
        }
        if (g_valid && slot == 19 && p == L - 1024 && slip_pend) {
            slot_len = ap_uint<17>(ap_int<18>(L) + slip_d);
            slip_next = true; late_next = slip_T != ap_uint<10>(sfn + 1); slip_pend = false; r_slips++;
            if (slip_T != ap_uint<10>(sfn + 1)) r_slate++;
        }
        bypass = w_rx == 0;
        if (g_valid && re_slot && !in_reset && wsym < 14 && p == wnext) {
            if (win_on) r_wskip++;
            else {
                win_on = true; wcnt = 0;
                ap_uint<112> m = 0;
                m(9, 0) = sfn; m(19, 10) = hfn; m(24, 20) = slot; m(28, 25) = wsym; m(92, 29) = c;
                m[93] = f_slip && wsym == 0; m[94] = f_late && wsym == 0; m[95] = f_nco && wsym == 0; m(111, 96) = r_cyc(15, 0);
                mq[mw(2, 0)] = m; mw++;
            }
            wsym++; wnext = wnext + N + CP1;
        }
        if (win_on) {
            do_wr = true; wr_last = wcnt == N - 1;
            if (wr_last) { win_on = false; r_wins++; }
            wcnt++;
        }
        ph += w_rx;
        c++;
    }
    nx_al = align_pend && a_c == c;
    nx_end = g_valid && p == slot_len - 1;
    {
        ap_uint<32> te = NCO_TBL[nidx];
        iq_t y = bypass ? x : nco_mul(x, ap_int<16>(te(15, 0)), ap_int<16>(te(31, 16)));
        if (do_wr) {
            fft_t a; a.data = y; a.last = wr_last; a.keep = -1; a.strb = -1;
            if (!fin.write_nb(a)) r_fdrop++;
        }
    }

    // ---- xfft output -> RE_DL packets ----
    bool start_hdr = false; ap_uint<16> h_flags = 0; ap_uint<12> h_first = 0; ap_uint<112> h_m = 0;
    fto_t o;
    if (fout.read_nb(o) && !in_reset) {
        ap_uint<12> k = o.user(11, 0);
        if (k == 0) {
            if (mr != mw) {
                cur = mq[mr(2, 0)]; mr++; cur_v = true;
                ap_uint<4> sy = cur(28, 25); ap_uint<1> par = cur[20];
                ap_uint<32> r = rot_sh[par ? ap_uint<5>(sy + 14) : ap_uint<5>(sy)];
                rr = r(15, 0); ri = -ap_int<16>(r(31, 16));
            } else { cur_v = false; r_nometa++; }
        }
        if (k == 0) ovf_rep = false;
        if (o.user[XK_OVF_BIT] && !ovf_rep) ovf_acc = true;      // reported once per frame, on the lower packet
        bool up = k < half, low = k >= nmh;
        ap_uint<12> kre = up ? ap_uint<12>(k + half) : ap_uint<12>(k - nmh);
        bool seg_start = k == 0 || k == nmh;
        bool seg_end = k == half - 1 || k == N - 1;
        iq_t y = o.data;
        if (r61) y = trim_iq(y);
        if (rot_en) {
            y = cmul_rot(y, rr, ri);
            ap_uint<32> t = ts_sh[kre];
            y = cmul_ts(y, ap_int<16>(t(15, 0)), ap_int<16>(t(31, 16)));
        }
        if (seg_start && cur_v) {
            pair = false;
            if (re_afull || hdr_left != 0 || qw != qr) { pk_drop = true; r_drop++; gap = true; }
            else {
                pk_drop = false; start_hdr = true; h_m = cur;
                h_flags[0] = gap; h_flags[1] = r61; h_flags[2] = up; h_flags[3] = low; h_flags[4] = cur[93];
                h_flags[5] = cur[95]; h_flags[6] = low && ovf_acc; h_flags[7] = 1; h_flags[10] = cur[94];
                h_first = up ? half : ap_uint<12>(0);
                gap = false;
                if (low) { if (ovf_acc) { r_ovf++; ovf_rep = true; } ovf_acc = false; }
                ap_uint<16> lat = r_cyc(15, 0) - cur(111, 96);
                if (up) r_latu = lat; else r_latl = lat;
            }
        }
        if ((up || low) && cur_v && !pk_drop) {
            if (!pair) { lo_reg = y; pair = true; }
            else { q[qw(5, 0)] = (ap_uint<1>(seg_end), y, lo_reg); qw++; pair = false; }
        }
        if (k == N - 1) cur_v = false;
    }
    if (start_hdr) {
        ap_uint<32> aux0 = 0; aux0(9, 0) = h_m(9, 0); aux0(14, 10) = h_m(24, 20); aux0(18, 15) = h_m(28, 25);
        ap_uint<32> aux1 = (ap_uint<16>(ap_uint<13>(half) << 1), ap_uint<16>(h_first));
        ap_uint<32> aux3 = (r_drop(15, 0), ap_uint<8>(0), dsa);
        hdr = build_hdr(board_mac, host_mac, board_ip, host_ip, board_port, host_port, T_RE_DL, h_flags, half, seq, aux0,
                        h_m(92, 29), aux1, wseq, aux3, ap_uint<16>(h_m(19, 10)));
        hdr_left = HB; seq++; r_pk++;
    }
    // one beat out per tick: the header, then the queued payload beats (visible VIS ticks after their allocation)
    pkt_t ob; ob.keep = 0xFF; ob.strb = 0xFF; ob.last = 0; ob.data = 0;
    bool w = false;
    ap_uint<7> qvis = qw_d[VIS - 1];
    if (hdr_left != 0 && !start_hdr) {
        ap_uint<4> kk = HB - hdr_left;
        ob.data = hdr(64 * kk + 63, 64 * kk); hdr_left--; w = true;
    } else if (hdr_left == 0 && qr != qvis) { ap_uint<65> e = q[qr(5, 0)]; ob.data = e(63, 0); ob.last = e[64]; qr++; w = true; }
    for (int i = VIS - 1; i > 0; i--) qw_d[i] = qw_d[i - 1];
    qw_d[0] = qw;
    if (w) out.write(ob);

    r_cyc++;
    ap_uint<24> cw = 0;
    cw(7, 0) = r61 ? 11 : 12; cw[8] = 1; cw(20, 9) = r61 ? 0x650 : 0xA50;
    fft_cfg = cfg_ovr[31] ? ap_uint<24>(cfg_ovr(23, 0)) : cw;
    iq_en = iq ? 1 : 0;
    ap_uint<32> gd = 0; gd(9, 0) = sfn; gd(14, 10) = slot; gd[16] = g_valid; gd[17] = re_on; gd[18] = iq; gd[19] = align_pend; gd[20] = slip_pend;
    re_pkts = r_pk; re_drops = r_drop; fft_ovf = r_ovf; win_syms = r_wins; win_skips = r_wskip; fin_drops = r_fdrop;
    no_meta = r_nometa; align_rej = r_arej; slip_late = r_slate; slips = r_slips; reg_writes = r_regs; grid = gd;
    lat_up = r_latu; lat_lo = r_latl; last_wseq = wseq; nco_w = w_rx; cycles = r_cyc;
}
