// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_prtx.cpp: PRACH transmitter: inverse DFT, cyclic prefix and slot timing.
// In plain words. A PRACH preamble is a long symbol: its bins (from ue_prach) go through the same inverse FFT (xfft_tx) as
// the normal symbols, and then the block plays it with its cyclic prefix and repetitions at the given sample time.
// It sits on the streams of xfft_tx and on ue_ifft's sample input:
//   ue_ifft -> ifin -> arbiter -> xin -> xfft_tx -> xout -> demultiplexer -> ifout -> ue_ifft   (normal symbols)
//   ue_prach bins ------^                              demultiplexer -> PRACH buffer -> player -> pw (time samples)
// mode  0 host: the software's time samples (pw_host) pass, no PRACH from here
//       1 fabric: the player owns pw
//       2 shadow: the bins are read and only their CRC-32 is reported; pw_host passes
//       3 merge: as 1, and a software packet passes while the player is not inside a packet (host_pass); one that arrives
//         during a packet is dropped whole (host_drop)
// Length: the DFT length of the preamble equals the OFDM FFT size N (short formats at the uplink subcarrier spacing), so the
// xfft configuration of the normal symbols is used. A frame of another length is refused (`bad`).
// Arbiter: ue_ifft's feeder cannot wait, so PRACH bins are fed only when every symbol that ue_ulsrc sent has entered the
// xfft and ue_ulsrc holds new ones (from the PRACH record until pr_done moves). A watchdog grants after WD idle ticks if
// the counts never meet (`wd`). A small FIFO remembers who owns each frame inside the xfft.
// Buffer: N samples in N / 4 words of 128 bits, natural order. play_n (cut at the end of the slot) is rounded up to
// 4 samples; Ncp must be a multiple of 4 and <= N. If the bins never come, the record is dropped after NOBINS ticks
// (`nobins`). Every finished or dropped PRACH steps pr_done.
// CRC record (modes 2 and 3, mode 1 with crc_en), one 128-bit beat on `crc`: [15:0] bins, [25:16] 0x3FF, [30:26] 0x1F,
// [33:31] 7, [37:34] 14, [39] 1 = PRACH, [40] transmitted, [95:64] CRC-32 over the bins (4 bytes each, little-endian),
// [127:96] time stamp. Written only while crc_afull = 0, else counted in crc_drop: the core never waits.
// Reset of the uplink stage (ul_rstn): a PRACH in progress is abandoned (rst_ab), the xfft frame is padded with zeros, a
// packet on the wire ends normally, and the input FIFOs are read empty for UL_FLUSH ticks (rst_fl).
// Free-running (ap_ctrl_none), II 1, one call per 122.88 MHz clock.
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
typedef ap_axiu<32, 0, 0, 0> fft_t;
typedef ap_axiu<32, 24, 0, 0> fto_t;
typedef ap_axiu<32, 0, 0, 0> smp_t;
typedef ap_uint<72> ut_t;
#define PT_WD 20000
#define PT_NOBINS 65535
#define PRTX_C4 1
#define UL_FLUSH 31
typedef ap_uint<2> prtx_mode_t;
// CRC-32/IEEE (reflected 0xEDB88320) of one 32-bit word, 4 bytes LE, as an XOR matrix. crc32_w(c, d) = 32 shift steps
// of (c ^ d): bit j of the result = parity of (c ^ d) & M[j].
static ap_uint<32> crc32_w(ap_uint<32> c, ap_uint<32> d) {
#pragma HLS INLINE
    const ap_uint<32> x = c ^ d;
    ap_uint<32> r;
    r[0] = (x & ap_uint<32>(0x04D101DFu)).xor_reduce();
    r[1] = (x & ap_uint<32>(0x09A203BEu)).xor_reduce();
    r[2] = (x & ap_uint<32>(0x1344077Du)).xor_reduce();
    r[3] = (x & ap_uint<32>(0x26880EFAu)).xor_reduce();
    r[4] = (x & ap_uint<32>(0x4D101DF4u)).xor_reduce();
    r[5] = (x & ap_uint<32>(0x9A203BE9u)).xor_reduce();
    r[6] = (x & ap_uint<32>(0x3091760Du)).xor_reduce();
    r[7] = (x & ap_uint<32>(0x6122EC1Au)).xor_reduce();
    r[8] = (x & ap_uint<32>(0xC245D835u)).xor_reduce();
    r[9] = (x & ap_uint<32>(0x805AB1B5u)).xor_reduce();
    r[10] = (x & ap_uint<32>(0x046462B5u)).xor_reduce();
    r[11] = (x & ap_uint<32>(0x08C8C56Au)).xor_reduce();
    r[12] = (x & ap_uint<32>(0x11918AD4u)).xor_reduce();
    r[13] = (x & ap_uint<32>(0x232315A9u)).xor_reduce();
    r[14] = (x & ap_uint<32>(0x46462B53u)).xor_reduce();
    r[15] = (x & ap_uint<32>(0x8C8C56A6u)).xor_reduce();
    r[16] = (x & ap_uint<32>(0x1DC9AC92u)).xor_reduce();
    r[17] = (x & ap_uint<32>(0x3B935924u)).xor_reduce();
    r[18] = (x & ap_uint<32>(0x7726B249u)).xor_reduce();
    r[19] = (x & ap_uint<32>(0xEE4D6493u)).xor_reduce();
    r[20] = (x & ap_uint<32>(0xD84BC8F9u)).xor_reduce();
    r[21] = (x & ap_uint<32>(0xB446902Du)).xor_reduce();
    r[22] = (x & ap_uint<32>(0x6C5C2184u)).xor_reduce();
    r[23] = (x & ap_uint<32>(0xD8B84309u)).xor_reduce();
    r[24] = (x & ap_uint<32>(0xB5A187CCu)).xor_reduce();
    r[25] = (x & ap_uint<32>(0x6F920E46u)).xor_reduce();
    r[26] = (x & ap_uint<32>(0xDF241C8Cu)).xor_reduce();
    r[27] = (x & ap_uint<32>(0xBA9938C7u)).xor_reduce();
    r[28] = (x & ap_uint<32>(0x71E37051u)).xor_reduce();
    r[29] = (x & ap_uint<32>(0xE3C6E0A3u)).xor_reduce();
    r[30] = (x & ap_uint<32>(0xC35CC098u)).xor_reduce();
    r[31] = (x & ap_uint<32>(0x826880EFu)).xor_reduce();
    return r;
}

void ue_prtx(hls::stream<fft_t> &ifin, hls::stream<smp_t> &prbins, hls::stream<fft_t> &xin, hls::stream<fto_t> &xout,
             hls::stream<fto_t> &ifout, hls::stream<ut_t> &prec, ap_uint<130> pw_host, ap_uint<130> &pw,
             ap_uint<1> fft_rstn, ap_uint<16> sym_cnt, ap_uint<16> &pr_done, prtx_mode_t mode, ap_uint<13> n_fft,
             ap_uint<10> pk_gap, ap_uint<32> &played, ap_uint<32> &ovf, ap_uint<32> &wd, ap_uint<32> &nobins,
             ap_uint<32> &bad, ap_uint<32> &host_ign, ap_uint<32> &collide, ap_uint<32> &state, ap_uint<32> &m0drop
#ifdef PRTX_C4
             , ap_uint<1> ul_rstn, hls::stream<ap_uint<128> > &crc, ap_uint<1> crc_afull, ap_uint<1> crc_en,
             ap_uint<32> &crc_n, ap_uint<32> &crc_drop, ap_uint<32> &host_pass, ap_uint<32> &host_drop, ap_uint<32> &rst_fl,
             ap_uint<32> &rst_ab
#endif
             ) {
#pragma HLS INTERFACE mode = ap_ctrl_none port = return
#pragma HLS INTERFACE mode = axis port = ifin
#pragma HLS INTERFACE mode = axis port = prbins
#pragma HLS INTERFACE mode = axis port = xin
#pragma HLS INTERFACE mode = axis port = xout
#pragma HLS INTERFACE mode = axis port = ifout
#pragma HLS INTERFACE mode = axis port = prec
#pragma HLS INTERFACE mode = ap_none port = pw_host
#pragma HLS INTERFACE mode = ap_none port = pw
#pragma HLS INTERFACE mode = ap_none port = fft_rstn
#pragma HLS INTERFACE mode = ap_none port = sym_cnt
#pragma HLS INTERFACE mode = ap_none port = pr_done
#ifdef PRTX_C4
#pragma HLS INTERFACE mode = ap_none port = ul_rstn
#pragma HLS INTERFACE mode = axis port = crc
#pragma HLS INTERFACE mode = ap_none port = crc_afull
#endif
#pragma HLS INTERFACE mode = s_axilite port = mode bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = n_fft bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = pk_gap bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = played bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = ovf bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = wd bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = nobins bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = bad bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = host_ign bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = collide bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = state bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = m0drop bundle = ctrl
#ifdef PRTX_C4
#pragma HLS INTERFACE mode = s_axilite port = crc_en bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = crc_n bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = crc_drop bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = host_pass bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = host_drop bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = rst_fl bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = rst_ab bundle = ctrl
#endif
#pragma HLS PIPELINE II = 1 style = flp
    enum { P_IDLE, P_EXT, P_BINS, P_FEED, P_OUT, P_PLAY, P_DRAIN };
    enum { Q_BEGIN, Q_DATA, Q_END, Q_GAP };
    static ap_uint<3> ps = P_IDLE;                 // PRACH request state
    static ap_uint<2> qs = Q_BEGIN;                // player packet phase
    static ap_uint<128> pbuf[1024];
#pragma HLS BIND_STORAGE variable = pbuf type = ram_s2p impl = bram latency = 2
#pragma HLS DEPENDENCE variable = pbuf inter false
    static bool tagq[8];
#pragma HLS ARRAY_PARTITION variable = tagq complete
    static ap_uint<4> tw = 0, tr = 0;
    static ap_uint<13> if_pos = 0, b_pos = 0;
    static ap_uint<16> if_frames = 0, base = 0, done_c = 0;
    static bool a_pr = false;                      // the arbiter feeds the PRACH frame
    static bool bv = false; static smp_t hold;     // one bins beat held
    static ap_uint<17> timer = 0;
    static ap_uint<17> otimer = 0;
    static ap_uint<96> acc = 0; static bool p_ovf = false;
    static ap_uint<48> r_ts = 0; static ap_uint<16> r_pn = 0; static bool r_bs = false, r_be = false;
    static ap_uint<16> r_ncp = 0; static ap_uint<4> r_cop = 0;
    static ap_uint<18> r_nw = 0; static ap_uint<10> r_st = 0; static bool r_badcp = false;   // play setup, from the extension record
    // copies as of the previous tick (timing: HLS forwards a static written and read in one call; the readers below
    // only need values written at least one tick earlier)
    static ap_uint<18> r_nw_q = 0, w_tot_q = 0; static ap_uint<10> r_st_q = 0; static bool r_badcp_q = false;
    static ap_uint<18> w_tot = 0, w_done = 0; static ap_uint<10> addr = 0, cleft = 0, gcnt = 0; static bool lastc = false;
#ifdef PRTX_C4
    static ap_uint<2> m_eff = 0;
    static bool hp_in = false;
    static bool ulr = false; static ap_uint<5> fl = 0;
    static bool ab = false, zpad = false;
    static ap_uint<32> cw_r = 0; static bool cv_r = false; static ap_uint<32> crc_r = 0xFFFFFFFF;
    static bool pend = false, mk1 = false; static ap_uint<128> pm = 0; static ap_uint<13> nb = 0;   // record pending; bins taken
    static ap_uint<32> c_crc = 0, c_cdrop = 0, c_hpass = 0, c_hdrop = 0, c_fl = 0, c_ab = 0;
    bool cv = false, mark = false, crc_rst = false; ap_uint<32> cw = 0;
    const bool flush = ulr || fl != 0;
    const bool crc_on = m_eff >= 2 || crc_en;
#else
    static ap_uint<1> m_eff = 0;
    const bool flush = false;
#endif
    static bool host_in = false, ply_in = false;
    static ap_uint<32> c_play = 0, c_ovf = 0, c_wd = 0, c_nob = 0, c_bad = 0, c_hign = 0, c_col = 0, c_m0 = 0;

    const ap_uint<13> N = n_fft;
    const ap_uint<3> ps0 = ps;                     // the player acts on the state at the start of the tick (timing)
    const ap_uint<11> NW = N(12, 2);
    const bool rst = !fft_rstn;

    // ---------------------------------------------------------------- mode (between packets only)
    const ap_uint<2> hk = pw_host(129, 128);
    const bool host_idle_now = !host_in && hk != 1;
    if (hk == 1) host_in = true; else if (hk == 3) host_in = false;
    if (m_eff == 1 && hk == 1) c_hign++;
#ifdef PRTX_C4
    const bool host_free = !hp_in && hk != 1;
    bool hp_now = hp_in;
    if (m_eff == 3 && hk == 1) {
        if (ply_in) { c_hdrop++; }
        else { hp_in = true; hp_now = true; c_hpass++; }
    }
    if (hk == 3) hp_in = false;
    if (flush) {
        smp_t fb; ut_t fr;
        if (prbins.read_nb(fb)) c_fl++;
        if (prec.read_nb(fr)) c_fl++;
    }
    if (ulr) {
        if (ps == P_EXT || ps == P_BINS || ps == P_DRAIN) { if (ps != P_DRAIN || !ab) c_ab++; ps = P_IDLE; bv = false; }
        else if (ps == P_FEED) { if (!ab) c_ab++; ab = true; zpad = true; bv = false; }
        else if (ps == P_OUT || ps == P_PLAY) { if (!ab) c_ab++; ab = true; }
    }
#endif

    // ---------------------------------------------------------------- input arbiter -> xin
    bool xv = false, push = false, ptag = false; fft_t xb;
    xb.keep = -1; xb.strb = -1;
    {
        fft_t x;
        if (ifin.read_nb(x)) {
            if (a_pr || rst) c_col += a_pr ? 1 : 0;        // a ue_ifft beat while the PRACH frame is fed: dropped
            else {
                xb = x; xv = true;
                if (if_pos == 0) { push = true; ptag = false; }
                if (x.last) { if_pos = 0; if_frames++; } else if_pos++;
            }
            timer = 0;
        }
    }
    if (rst) { tw = 0; tr = 0; if_pos = 0; a_pr = false; xv = false; push = false; }
    // PRACH request: record, extension record, bins, grant, feed
    const bool tfull = ap_uint<4>(tw - tr) >= 7;
    if (ps == P_IDLE) {
        ut_t r;
        if (!flush && prec.read_nb(r)) {
            if (r[55] && r(51, 48) != 14) { r_ts = r(47, 0); r_pn = r(71, 56); r_bs = r[53]; r_be = r[54]; ps = P_EXT; }
            else c_bad++;                                // an extension record without its PRACH record
        }
    } else if (ps == P_EXT) {
        ut_t r;
        if (!flush && prec.read_nb(r)) {
            r_ncp = r(15, 0); r_cop = r(19, 16); timer = 0;
            {   // play setup here, not at the frame's last output beat (critical path, csynth 8.9 ns)
                const ap_uint<16> ncp = r(15, 0);
                const ap_uint<20> tot = ap_uint<20>(ncp) + ap_uint<20>(ap_uint<4>(r(19, 16))) * N;
                const ap_uint<20> want = r_pn == 0xFFFF ? ap_uint<20>(0) : r_pn == 0 ? tot : ap_uint<20>((ap_uint<20>(r_pn) + 3) & 0xFFFFC);
                const ap_uint<20> np = want > tot ? tot : want;
                const ap_uint<16> st0 = ap_uint<16>(N) - ncp;
                r_nw = np(19, 2); r_st = st0(11, 2); r_badcp = ncp(1, 0) != 0 || ncp > N;
            }
            ps = (r[55] && r(51, 48) == 14) ? ap_uint<3>(P_BINS) : ap_uint<3>(P_IDLE);
#ifdef PRTX_C4
            nb = 0; crc_rst = true; ab = false;
#endif
            if (!(r[55] && r(51, 48) == 14)) c_bad++;
        }
#ifdef PRTX_C4
    } else if (ps == P_BINS && m_eff == 2) {
        smp_t b; bool got = false;
        if (bv) { b = hold; bv = false; got = true; } else if (!flush && prbins.read_nb(b)) got = true;
        if (timer != 0x1FFFF) timer++;
        if (got) {
            cv = true; cw = b.data; timer = 0;
            const ap_uint<13> n1 = nb + 1; nb = n1;
            if (b.last != (n1 == N)) c_bad++;
            if (b.last || n1 == N) { mark = true; done_c++; ps = P_IDLE; }   // as P_FEED: the frame ends at N
        } else if (nb == 0 && timer >= PT_NOBINS) { c_nob++; done_c++; ps = P_IDLE; }
#endif
    } else if (ps == P_BINS) {
        if (!bv) { if (!flush && prbins.read_nb(hold)) { bv = true; b_pos = 0; } }
        const bool idle_ifft = if_pos == 0 && ap_uint<16>(if_frames - base - sym_cnt) == 0;
        if (timer != 0x1FFFF) timer++;
        const bool wdog = if_pos == 0 && timer >= PT_WD;
        if (bv && !xv && !tfull && !rst && (idle_ifft || wdog)) {
            if (!idle_ifft) { c_wd++; base = if_frames - sym_cnt; }   // resync: later requests need no watchdog
            a_pr = true; ps = P_FEED;
        } else if (!bv && timer >= PT_NOBINS) { c_nob++; done_c++; ps = P_IDLE; }
#ifdef PRTX_C4
    } else if (ps == P_FEED && zpad) {
        if (rst) { c_bad++; ps = P_IDLE; zpad = false; ab = false; }
        else {
            xb.data = 0; xb.last = b_pos == N - 1; xv = true;
            if (b_pos == 0) { push = true; ptag = true; }
            b_pos++;
            if (b_pos == N) { a_pr = false; p_ovf = false; ps = P_OUT; otimer = 0; zpad = false; }
        }
#endif
    } else if (ps == P_FEED) {
        if (rst) { c_bad++; ps = bv && hold.last ? ap_uint<3>(P_IDLE) : ap_uint<3>(P_DRAIN); if (bv && hold.last) done_c++; bv = false; }
        else {
            if (bv) {
                xb.data = hold.data; xb.last = b_pos == N - 1; xv = true;
                if (b_pos == 0) { push = true; ptag = true; }
#ifdef PRTX_C4
                cv = true; cw = hold.data;               // CRC of the bins fed (modes 1 / 3)
#endif
                const bool lb = hold.last;
                if (lb != (b_pos == N - 1)) c_bad++;     // a bins frame of another length than N (never with ue_prach at dftlen N)
                b_pos++; bv = false;
#ifdef PRTX_C4
                if (lb || b_pos == N) { a_pr = false; p_ovf = false; ps = P_OUT; otimer = 0; nb = b_pos; mark = true; }
#else
                if (lb || b_pos == N) { a_pr = false; p_ovf = false; ps = P_OUT; otimer = 0; }
#endif
            }
            if (!bv && ps == P_FEED) { if (!flush && prbins.read_nb(hold)) bv = true; }
        }
    } else if (ps == P_OUT) {
        // Now the PRACH is dropped and counted (`bad`), and so is a frame whose last output beat does not come within
        // PT_NOBINS ticks.
#ifdef PRTX_C4
        if (rst || otimer >= PT_NOBINS) { c_bad++; if (!ab && !flush) done_c++; ps = P_IDLE; otimer = 0; ab = false; }
#else
        if (rst || otimer >= PT_NOBINS) { c_bad++; done_c++; ps = P_IDLE; otimer = 0; }
#endif
        else otimer++;
    } else if (ps == P_DRAIN) {
        smp_t b;
#ifdef PRTX_C4
        if (!flush && prbins.read_nb(b) && b.last) { if (!ab) done_c++; ps = P_IDLE; ab = false; }
#else
        if (prbins.read_nb(b) && b.last) { done_c++; ps = P_IDLE; }
#endif
    }
    if (push) { tagq[tw(2, 0)] = ptag; tw++; }
    if (xv && !xin.write_nb(xb)) c_bad++;          // xfft_tx never holds TREADY low

    // ---------------------------------------------------------------- output demux
    {
        fto_t o;
        if (xout.read_nb(o)) {
          if (rst || tr == tw) c_bad++;                  // an output frame without an owner (none in a correct run)
          else {
            const bool t = tagq[tr(2, 0)];
            const ap_uint<12> k = o.user(11, 0);
            const bool lastk = k == N - 1;
            if (!t) { if (!ifout.write_nb(o)) c_bad++; }      // relies on it
            else {
                if (o.user[16]) p_ovf = true;
                const ap_uint<2> j = k(1, 0);
                if (j == 3) pbuf[k(11, 2)] = (ap_uint<32>(o.data), acc);
                else acc(32 * j + 31, 32 * j) = o.data;
#ifdef PRTX_C4
                if (lastk && ps == P_OUT && ab) { ps = P_IDLE; ab = false; }
                else
#endif
                if (lastk && ps == P_OUT) {
                    if (p_ovf) c_ovf++;
                    w_tot = r_badcp_q ? ap_uint<18>(0) : r_nw_q; w_done = 0; addr = r_st_q; qs = Q_BEGIN; gcnt = 0;
                    if (r_badcp_q) c_bad++;
                    ps = P_PLAY;
                }
            }
            if (lastk) tr++;
          }
        }
    }

    // ---------------------------------------------------------------- player -> pw (mode 1)
    ap_uint<130> o = 0;
    if (ps0 == P_PLAY) {
#ifdef PRTX_C4
        // inside a packet -> it ends, then stop
        if (ab && qs != Q_DATA && qs != Q_END) { ps = P_IDLE; qs = Q_BEGIN; ply_in = false; ab = false; }
        else
#endif
        if (w_done == w_tot_q) { if (qs != Q_END) { c_play++; done_c++; ps = P_IDLE; ply_in = false; } }
#ifdef PRTX_C4
        if (ps == P_PLAY && (m_eff == 1 || m_eff == 3)) {
            if (qs == Q_BEGIN && m_eff == 3 && !host_free) { }
            else if (qs == Q_BEGIN) {
#else
        if (ps == P_PLAY && m_eff == 1) {
            if (qs == Q_BEGIN) {
#endif
                const ap_uint<18> left = w_tot_q - w_done;
                const ap_uint<10> cw = left > 480 ? ap_uint<10>(480) : ap_uint<10>(left);
                lastc = cw == left;
                ap_uint<128> b = 0;
                b(63, 0) = ap_uint<64>(r_ts) + (ap_uint<64>(w_done) << 2);
                b(79, 64) = ap_uint<16>(cw) << 2; b[80] = r_bs && w_done == 0; b[81] = r_be && lastc;
                o = (ap_uint<2>(1), b);
                cleft = cw; qs = Q_DATA; ply_in = true;
            } else if (qs == Q_DATA) {
                o = (ap_uint<2>(2), pbuf[addr]);
                addr = addr + 1 == NW ? ap_uint<10>(0) : ap_uint<10>(addr + 1);
                w_done++;
                if (cleft == 1) qs = Q_END;
                cleft--;
            } else if (qs == Q_END) {
                o = (ap_uint<2>(3), ap_uint<128>(1));
                ply_in = false;
#ifdef PRTX_C4
                if (ab) { ps = P_IDLE; qs = Q_BEGIN; ab = false; }
                else
#endif
                if (lastc) { c_play++; done_c++; ps = P_IDLE; qs = Q_BEGIN; }
                else { qs = Q_GAP; gcnt = 0; }
            } else {
                if (gcnt >= pk_gap) qs = Q_BEGIN; else gcnt++;
            }
        }
        // probe: a PRACH that is due while PRACH_SRC = 0 (m_eff 0) would wait in P_PLAY for ever and with it ue_ulsrc's PRACH
        // hold (pr_done never moves). It is dropped between packets and counted; pr_done + 1.
        else if (ps == P_PLAY && m_eff != 1 && m_eff != 3 && (qs == Q_BEGIN || qs == Q_GAP)) { c_m0++; done_c++; ps = P_IDLE; qs = Q_BEGIN; ply_in = false; }
    }
#ifdef PRTX_C4
    // a mode change involving shadow waits for P_IDLE (a bins frame is never split between the two paths)
    if (mode != m_eff && host_idle_now && !ply_in && (ps0 == P_IDLE || (m_eff != 2 && mode != 2))) {   // ps0 (timing): P_IDLE at the start of the tick = no bins taken yet
        if (m_eff == 0 || m_eff == 2) base = if_frames - sym_cnt;
        if (mode != 3) hp_in = false;
        m_eff = mode;
    }
    pw = m_eff == 1 ? o : m_eff == 3 ? (hp_now ? pw_host : o) : pw_host;
    // the CRC record: mark (the tick of the last bin) -> mk1 -> pend; at pend crc_r holds the last bin
    if (pend) {
        ap_uint<128> r = pm; r(95, 64) = ~crc_r;
        if (crc_afull) c_cdrop++;
        else { crc.write(r); c_crc++; }            // OK: plain write gated by the FIFO's prog_full, never waits
    }
    pend = false;
    if (mk1 && crc_on) {
        ap_uint<128> r = 0;
        r(15, 0) = nb; r(25, 16) = 0x3FF; r(30, 26) = 0x1F; r(33, 31) = 7; r(37, 34) = 14; r[39] = 1; r[40] = m_eff != 2;
        r(127, 96) = r_ts(31, 0);
        pm = r; pend = true;
    }
    mk1 = mark;
    crc_r = crc_rst ? ap_uint<32>(0xFFFFFFFF) : cv_r ? crc32_w(crc_r, cw_r) : crc_r;
    cw_r = cw; cv_r = cv;
    if (ulr) fl = UL_FLUSH; else if (fl != 0) fl--;
    ulr = !ul_rstn;
    crc_n = c_crc; crc_drop = c_cdrop; host_pass = c_hpass; host_drop = c_hdrop; rst_fl = c_fl; rst_ab = c_ab;
#else
    if (mode != m_eff && host_idle_now && !ply_in) {   // between packets of both sources
        if (m_eff == 0) base = if_frames - sym_cnt;
        m_eff = mode;
    }
    pw = m_eff == 1 ? o : pw_host;
#endif
    r_nw_q = r_nw; r_st_q = r_st; r_badcp_q = r_badcp; w_tot_q = w_tot;
    pr_done = done_c;
    played = c_play; ovf = c_ovf; wd = c_wd; nobins = c_nob; bad = c_bad; host_ign = c_hign; collide = c_col; m0drop = c_m0;
    state = (ap_uint<16>(if_frames), ap_uint<4>(tw - tr), ap_uint<1>(a_pr), ap_uint<1>(m_eff), ap_uint<2>(qs), ap_uint<5>(0), ap_uint<3>(ps));
}
