// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ifft.cpp: Transmit front end: symbol store, IFFT input, cyclic prefix.
// ue_ifft: the TX front end of ue_u4.bit. One call = one rf_clk tick; never stalls. RE_UL packets -> symbol store (4
// symbols; upper then lower packet, or one ZERO packet) -> feeder: OAI rotation (rot_tbl[symbol + 14 parity], not
// conjugated) -> trim (2048 only) -> bin order (upper half -> bins 0.., zeros, lower half -> bins N-half..) -> xfft
// (inverse, no CP insertion, constant config) -> taker: the N output samples of a symbol are stored (two banks), then
// sent to ue_txs as "virtual TX packets" on pw_out: the CP (the symbol's last CP samples) first, then the symbol, cut
// into packets of <= 1920 samples with contiguous timestamps from the RE_UL ts; BURST_START on the first and
// BURST_END on the last packet if the symbol carried them; play_n (rounded up to a multiple of 4) cuts the tail.
// Deviation: the CP is inserted here, not by the xfft. The result is the same samples. TX_IQ packets (wire pw_in from
// ue_rxp, PRACH in RE mode, everything in IQ mode) pass through a 4096-word FIFO and are merged at packet boundaries
// in arrival order: while RE_UL symbols are inside this core, TX_IQ waits behind them. A TX_IQ packet whose END is
// bad is removed here (ue_txs never sees it). FIFO full: whole packet dropped.
//   Rules: a symbol arriving while 4 are stored is dropped whole (re_drop); a lower packet without its upper, or an
//   upper / ZERO packet while an upper waits for its lower, counts re_order_err and the incomplete symbol is dropped.
//   CP length: symbol 0 -> CP0 (352 / 176), else CP1 (288 / 144).
//   TX NCO (after ue_txs, before ue_hb): txo_out = txo_in with the sample multiplied by exp(-j phi); phi advances by
//   w per sample tick from START; a new NCO_TX word (REG_WRITE 0x14) is taken when no sample is playing; w = 0 is an
//   exact bypass. Gate, valid and sample leave together (one output register).
//   xfft config word (constant per rate, TVALID = 1 in the block design): [7:0] NFFT, [8] FWD_INV = 0, [20:9]
//   SCALE_SCH; cfg_ovr[31] = 1 replaces it.
#include "../common/ue3_common.h"
#include "../common/nco_tbl.h"

#define VIS 16
#define TQN 4096
#define LQ 16

void ue_ifft(ap_uint<130> rw, ap_uint<130> pw_in, ap_uint<137> rg, ap_uint<34> txo_in, ap_uint<64> tick,
             ap_uint<1> run, ap_uint<1> rate61,
             hls::stream<fft_t> &fin, hls::stream<fto_t> &fout, ap_uint<1> &fft_rstn, ap_uint<24> &fft_cfg,
             ap_uint<130> &pw_out, ap_uint<34> &txo_out,
             ap_uint<11> re_half, ap_uint<1> rot_en, ap_uint<32> cfg_ovr, ap_uint<32> rot_tbl[32],
             ap_uint<32> &re_syms, ap_uint<32> &re_drop, ap_uint<32> &re_order_err, ap_uint<32> &re_bad,
             ap_uint<32> &ifft_ovf, ap_uint<32> &fin_drops, ap_uint<32> &iq_pkts, ap_uint<32> &iq_drop,
             ap_uint<32> &iq_bad, ap_uint<32> &stalls, ap_uint<32> &nco_w, ap_uint<32> &lat, ap_uint<32> &cycles)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=rw
#pragma HLS INTERFACE mode=ap_none port=pw_in
#pragma HLS INTERFACE mode=ap_none port=rg
#pragma HLS INTERFACE mode=ap_none port=txo_in
#pragma HLS INTERFACE mode=ap_none port=tick
#pragma HLS INTERFACE mode=ap_none port=run
#pragma HLS INTERFACE mode=ap_none port=rate61
#pragma HLS INTERFACE mode=axis port=fin
#pragma HLS INTERFACE mode=axis port=fout
#pragma HLS INTERFACE mode=ap_none port=fft_rstn
#pragma HLS INTERFACE mode=ap_none port=fft_cfg
#pragma HLS INTERFACE mode=ap_none port=pw_out
#pragma HLS INTERFACE mode=ap_none port=txo_out
#pragma HLS INTERFACE mode=s_axilite port=re_half bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rot_en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cfg_ovr bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rot_tbl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_syms bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_order_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=re_bad bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ifft_ovf bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fin_drops bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=iq_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=iq_drop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=iq_bad bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=stalls bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nco_w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lat bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    // ---- symbol store ----
    static ap_uint<128> mem[4096];                  // {slot [11:10], segment [9], word [8:0]}
#pragma HLS BIND_STORAGE variable=mem type=ram_s2p impl=bram latency=2
#pragma HLS DEPENDENCE variable=mem inter false
    static ap_uint<96> dq[4];                       // ts [63:0], start [64], end [65], zero [66], sym [70:67], parity [71], play_n [84:72]
#pragma HLS ARRAY_PARTITION variable=dq complete
    static ap_uint<3> ss = 0;                       // 0 idle, 1 upper, 2 lower, 3 zero, 4 skip
    static ap_uint<9> wa = 0;
    static bool have_upper = false, skip_lower = false;
    static ap_uint<96> bd = 0;
    static ap_uint<8> wptr = 0, fptr = 0;
    static ap_uint<8> wptr_d[VIS];
#pragma HLS ARRAY_PARTITION variable=wptr_d complete
    // ---- feeder ----
    static bool feeding = false; static ap_uint<13> fk = 0; static ap_uint<96> fd = 0;
    static ap_int<16> frr = 0, fri = 0;
    static ap_uint<32> rot_sh[32];
#pragma HLS DEPENDENCE variable=rot_sh inter false
    static ap_uint<5> cp_k = 0;
    // ---- taker ----
    static ap_uint<128> obuf[2048];                 // {bank [10], word [9:0]}
#pragma HLS BIND_STORAGE variable=obuf type=ram_s2p impl=bram latency=2
#pragma HLS DEPENDENCE variable=obuf inter false
    static ap_uint<96> sreg = 0; static ap_uint<1> bank = 0;
    static ap_uint<112> tmq[4];                     // ts [63:0], start [64], end [65], play_n [78:66], sym0 [79], t0 [95:80]
#pragma HLS ARRAY_PARTITION variable=tmq complete
    static ap_uint<3> tmw = 0, tmr = 0;
    static bool t_ovf = false;
    static bool job_v = false; static ap_uint<112> job = 0; static ap_uint<1> job_bank = 0; static ap_uint<5> job_wait = 0;
    // ---- TX_IQ FIFO ----
    static ap_uint<130> tq[TQN];
#pragma HLS BIND_STORAGE variable=tq type=ram_s2p impl=bram latency=2
#pragma HLS DEPENDENCE variable=tq inter false
    static ap_uint<13> tw = 0, twt = 0, tr = 0;     // committed / tentative write pointer, read pointer
    static bool iq_acc = false;
    static ap_uint<10> lq[LQ];
#pragma HLS ARRAY_PARTITION variable=lq complete
    static ap_uint<5> lw = 0, lr = 0;
    static ap_uint<5> lw_d[VIS];
#pragma HLS ARRAY_PARTITION variable=lw_d complete
    // ---- emitter ----
    static ap_uint<2> os = 0;                       // 0 idle, 1 TX_IQ packet, 2 symbol
    static ap_uint<10> iq_left = 0;
    static ap_uint<11> e_wtot = 0, e_wdone = 0, e_cleft = 0; static ap_uint<2> e_ph = 0;   // chunk phase: 0 BEGIN, 1 DATA, 2 END
    static ap_uint<4> inflight = 0;
    static ap_uint<18> idle_cnt = 0;
    // ---- NCO ----
    static ap_uint<32> w_tx = 0, w_pend = 0, ph = 0; static bool w_pend_v = false;
    static bool run_prev = false, r61 = false;
    static ap_uint<5> rst_cnt = 0;
    static ap_uint<32> r_syms = 0, r_drop = 0, r_ord = 0, r_bad = 0, r_ovf = 0, r_fdrop = 0, r_iq = 0, r_iqdrop = 0,
                       r_iqbad = 0, r_stall = 0, r_lat = 0, r_cyc = 0;

    const bool rn = run;
    bool flush = false;
    if (rn && !run_prev) { r61 = rate61; flush = true; w_tx = 0; w_pend_v = false; ph = 0; }
    run_prev = rn;
    static bool wd_flush = false;                   // watchdog verdict of the previous tick (registered: no same-tick loop)
    if (wd_flush) { flush = true; r_stall++; wd_flush = false; }
    if (flush) {
        rst_cnt = 16; ss = 0; have_upper = false; skip_lower = false; wptr = 0; fptr = 0; feeding = false; tmw = 0; tmr = 0;
        job_v = false; os = 0; inflight = 0; tw = 0; twt = 0; tr = 0; lw = 0; lr = 0; iq_acc = false; idle_cnt = 0; bank = 0;
        for (int i = 0; i < VIS; i++) { wptr_d[i] = 0; lw_d[i] = 0; }
    }
    const bool in_reset = rst_cnt != 0;
    fft_rstn = in_reset ? 0 : 1;
    if (in_reset) rst_cnt--;
    const ap_uint<13> N = r61 ? 2048 : 4096;
    const ap_uint<12> half = re_half;
    const ap_uint<13> nmh = N - half;
    rot_sh[cp_k] = rot_tbl[cp_k]; cp_k++;

    if (rg[136] && rg(135, 128) == REG_NCO_TX) { w_pend = rg(31, 0); w_pend_v = true; }

    // ---- symbol store (write side) ----
    {
        ap_uint<2> kind = rw(129, 128);
        ap_uint<128> d = rw(127, 0);
        bool commit = false, czero = false;
        if (!flush && !in_reset) {
            if (kind == PW_BEGIN) {
                ap_uint<16> fl = d(95, 80);
                bool full = ap_uint<8>(wptr - fptr) >= 4;
                ap_uint<96> b = 0;
                b(63, 0) = d(63, 0); b[64] = fl[RF_START]; b[65] = fl[RF_END]; b[66] = fl[RF_ZERO]; b(70, 67) = d(99, 96);
                b[71] = d[100]; b(84, 72) = d(124, 112);
                bd = b; wa = 0;
                if (fl[RF_ZERO]) {
                    if (have_upper) { r_ord++; have_upper = false; }
                    if (full) { r_drop++; ss = 4; } else ss = 3;
                } else if (fl[RF_UPPER]) {
                    if (have_upper) { r_ord++; have_upper = false; }
                    if (full) { r_drop++; ss = 4; skip_lower = true; } else { ss = 1; skip_lower = false; }
                } else {
                    if (have_upper) ss = 2;
                    else { ss = 4; if (!skip_lower) r_ord++; skip_lower = false; }
                }
            } else if (kind == PW_DATA) {
                if (ss == 1 || ss == 2) { mem[(ap_uint<2>(wptr(1, 0)), ap_uint<1>(ss == 2), wa)] = d; wa++; }
            } else if (kind == PW_END) {
                bool ok = d[0];
                if (ss == 1) { have_upper = ok; if (!ok) r_bad++; }
                else if (ss == 2) { if (ok) commit = true; else r_bad++; have_upper = false; }
                else if (ss == 3) { if (ok) { commit = true; czero = true; } else r_bad++; }
                ss = 0;
            }
        }
        if (commit) { dq[wptr(1, 0)] = bd; wptr++; inflight++; idle_cnt = 0; }
    }

    // ---- taker ----
    {
        fto_t o;
        if (fout.read_nb(o) && !in_reset && !flush) {
            ap_uint<12> k = o.user(11, 0);
            if (o.user[XK_OVF_BIT]) t_ovf = true;
            ap_uint<2> s = k(1, 0);
            if (s == 3) obuf[(bank, ap_uint<10>(k >> 2))] = (ap_uint<32>(o.data), sreg);
            else sreg(32 * s + 31, 32 * s) = o.data;
            if (k == N - 1) {
                if (tmr != tmw) {
                    job = tmq[tmr(1, 0)]; tmr++; job_v = true; job_bank = bank; job_wait = VIS;
                    if (t_ovf) r_ovf++;
                }
                t_ovf = false; bank = ~bank;
            }
        }
    }

    // ---- TX_IQ FIFO (write side) ----
    {
        ap_uint<2> kind = pw_in(129, 128);
        if (!flush) {
            if (kind == PW_BEGIN) {
                ap_uint<13> used = twt - tr;
                if (used <= TQN - 490 && ap_uint<5>(lw - lr) < LQ - 1) { iq_acc = true; twt = tw; tq[twt(11, 0)] = pw_in; twt = tw + 1; }
                else { iq_acc = false; r_iqdrop++; }
            } else if (kind == PW_DATA && iq_acc) { tq[twt(11, 0)] = pw_in; twt++; }
            else if (kind == PW_END && iq_acc) {
                if (pw_in[0]) { tq[twt(11, 0)] = pw_in; twt++; lq[lw(3, 0)] = ap_uint<10>(twt - tw); lw++; tw = twt; r_iq++; }
                else { twt = tw; r_iqbad++; }
                iq_acc = false;
            }
        }
    }

    // ---- emitter / merger: one word per tick on pw_out ----
    ap_uint<130> o_pw = 0;
    {
        const ap_uint<9> CP = job[79] ? (r61 ? ap_uint<9>(176) : ap_uint<9>(352)) : (r61 ? ap_uint<9>(144) : ap_uint<9>(288));
        const ap_uint<11> cpw = CP >> 2, nw = N >> 2;
        ap_uint<5> lvis = lw_d[VIS - 1];
        if (job_wait != 0) job_wait--;
        if (os == 0 && !flush) {
            if (job_v && job_wait == 0) {
                ap_uint<13> pn = job(78, 66);
                ap_uint<11> full = nw + cpw;
                ap_uint<11> want = (pn + 3) >> 2;
                e_wtot = (pn == 0 || want > full) ? full : want; e_wdone = 0; e_ph = 0; os = 2;
            } else if (inflight == 0 && lr != lvis) { iq_left = lq[lr(3, 0)]; lr++; os = 1; }
        } else if (os == 1) {
            o_pw = tq[tr(11, 0)]; tr++;
            if (iq_left == 1) os = 0;
            iq_left--;
        } else if (os == 2) {
            ap_uint<11> left = e_wtot - e_wdone;
            if (e_ph == 0) {
                ap_uint<11> cw = left > 480 ? ap_uint<11>(480) : left;
                bool first = e_wdone == 0, lastc = cw == left;
                ap_uint<128> b = 0;
                b(63, 0) = ap_uint<64>(job(63, 0)) + (ap_uint<64>(e_wdone) << 2);
                b(79, 64) = ap_uint<16>(cw) << 2; b[80] = job[64] && first; b[81] = job[65] && lastc;
                o_pw = (ap_uint<2>(PW_BEGIN), b);
                e_cleft = cw; e_ph = 1;
            } else if (e_ph == 1) {
                ap_uint<11> j = e_wdone;
                ap_uint<10> adr = j < cpw ? ap_uint<10>(nw - cpw + j) : ap_uint<10>(j - cpw);
                o_pw = (ap_uint<2>(PW_DATA), obuf[(job_bank, adr)]);
                e_wdone++;
                if (e_cleft == 1) e_ph = 2;
                e_cleft--;
            } else {
                o_pw = (ap_uint<2>(PW_END), ap_uint<128>(1));
                if (e_wdone == e_wtot) {
                    os = 0; job_v = false; inflight--; r_syms++; idle_cnt = 0;
                    r_lat = ap_uint<16>(r_cyc(15, 0) - job(95, 80));
                } else e_ph = 0;
            }
        }
        for (int i = VIS - 1; i > 0; i--) { wptr_d[i] = wptr_d[i - 1]; lw_d[i] = lw_d[i - 1]; }
        wptr_d[0] = wptr; lw_d[0] = lw;
    }

    // watchdog: symbols inside the core and no progress for 2^17 ticks (1 ms) -> flush everything next tick
    if (inflight != 0) { if (idle_cnt[17]) wd_flush = true; else idle_cnt++; } else idle_cnt = 0;

    // ---- TX NCO ----
    ap_uint<34> o_tx;
    {
        const bool v = txo_in[32];
        const bool ce = ce_of(tick, r61);
        if (!v && w_pend_v) { w_tx = w_pend; w_pend_v = false; }
        ap_uint<32> te = NCO_TBL[ph(31, 20)];
        iq_t x = txo_in(31, 0);
        iq_t y = (w_tx == 0 || !v) ? x : nco_mul(x, ap_int<16>(te(15, 0)), ap_int<16>(te(31, 16)));
        if (rn && ce) ph += w_tx;
        o_tx = (txo_in(33, 32), y);
    }

    // (the feeder comes last in the function: its memory read and multiplies end in the stream write several pipeline
    //  stages later, and Vitis HLS schedules everything written after an I/O operation behind it; any state logic
    //  placed after it gave II = 3)
    // ---- feeder ----
    {
        // state first (nothing below the memory read writes a static, see the note above)
        const ap_uint<8> wvis = wptr_d[VIS - 1];
        const bool rd = feeding;                     // this tick feeds bin k of the symbol in slot fp
        const ap_uint<13> k = fk;
        const ap_uint<2> fp = fptr(1, 0);
        const bool fzero = fd[66];
        const ap_int<16> rr = frr, ri = fri;
        const bool last = k == N - 1;
        if (!feeding && !in_reset && !flush && fptr != wvis && ap_uint<3>(tmw - tmr) < 4) {
            ap_uint<96> dsc = dq[fptr(1, 0)];
            fd = dsc; feeding = true; fk = 0;
            ap_uint<4> sy = dsc(70, 67);
            ap_uint<32> r = rot_sh[dsc[71] ? ap_uint<5>(sy + 14) : ap_uint<5>(sy)];
            frr = r(15, 0); fri = r(31, 16);
            ap_uint<112> tm = 0;
            tm(63, 0) = dsc(63, 0); tm[64] = dsc[64]; tm[65] = dsc[65]; tm(78, 66) = dsc(84, 72); tm[79] = sy == 0; tm(95, 80) = r_cyc(15, 0);
            tmq[tmw(1, 0)] = tm; tmw++;
        } else if (feeding) {
            if (last) { feeding = false; fptr++; }
            fk = k + 1;
        }
        // data path
        const bool up = k < half, low = k >= nmh;
        const ap_uint<13> j = k - nmh;
        const ap_uint<9> wadr = up ? ap_uint<9>(k >> 2) : ap_uint<9>(j >> 2);
        const ap_uint<2> sel = up ? ap_uint<2>(k(1, 0)) : ap_uint<2>(j(1, 0));
        const ap_uint<128> word = mem[(fp, ap_uint<1>(low), wadr)];
        iq_t x = word(32 * sel + 31, 32 * sel);
        if (fzero || !(up || low)) x = 0;
        if (rot_en) x = cmul_rot(x, rr, ri);
        if (r61) x = trim_iq(x);
        if (rd) {
            fft_t a; a.data = x; a.last = last; a.keep = -1; a.strb = -1;
            if (!fin.write_nb(a)) r_fdrop++;
        }
    }

    r_cyc++;
    ap_uint<24> cw = 0;
    cw(7, 0) = r61 ? 11 : 12; cw[8] = 0; cw(20, 9) = r61 ? 0x650 : 0xA50;
    fft_cfg = cfg_ovr[31] ? ap_uint<24>(cfg_ovr(23, 0)) : cw;
    pw_out = o_pw; txo_out = o_tx;
    re_syms = r_syms; re_drop = r_drop; re_order_err = r_ord; re_bad = r_bad; ifft_ovf = r_ovf; fin_drops = r_fdrop;
    iq_pkts = r_iq; iq_drop = r_iqdrop; iq_bad = r_iqbad; stalls = r_stall; nco_w = w_tx; lat = r_lat; cycles = r_cyc;
}
