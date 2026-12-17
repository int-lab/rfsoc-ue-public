// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulsrc.cpp: Uplink source: sends the composed symbols to the IFFT at their time.
// In plain words. The composer (ue_ulcomp2p) has the resource elements of a slot, ue_ultime2 has the time stamp of every
// symbol. This block joins the two and sends each symbol to the IFFT (ue_ifft) as the software would have sent it: two
// packets per used symbol (upper half, then lower half of the carrier), one short packet with the ZERO flag for an empty one.
// mode  0 host: the software's packets (rw_host) pass
//       1 fabric: the fabric's symbols are sent, the software's are ignored (host_ign)
//       2 shadow: the fabric's symbols are read and only their CRC-32 is reported; the software's packets pass
//       3 merge: both. The fabric sends its slots; a software symbol passes while the fabric is not inside a symbol
//         (host_pass), else it is dropped whole (host_drop). If both start in the same clock, the software wins.
// The mode changes only between packets.
// Records: ue_ultime2 sends one record per sent symbol and an end record (symbol 15). The composer sends 14 symbol headers
// per slot (none in a PRACH slot). Symbols without a record (outside the burst, or past the cut of a shortened slot) are
// read and dropped. A slot whose end record says "no PUSCH data" is read and dropped as a whole.
// PRACH: a PRACH record is passed on to ue_prtx; new symbols wait until ue_prtx has played it (pr_done).
// Pacing: ue_ifft stores 4 symbols and never waits, so two symbol starts are at least sym_gap clocks apart. With h_lead > 0 a
// symbol is also held until its time stamp is at most h_lead samples ahead (h_pr for a PRACH record). A stamp further ahead
// than h_max, or one already passed, is released at once, so this wait can never block the lane.
// CRC record (modes 2 and 3, mode 1 with crc_en), one 128-bit beat on `crc`: [15:0] resource elements, [25:16] 0x3FF,
// [30:26] slot, [33:31] 7, [37:34] symbol, [38] zero symbol, [39] 0 = grid, [40] transmitted, [41] held, [95:64] CRC-32 over
// the elements in sending order (4 bytes each, little-endian), [127:96] time stamp. Written only while crc_afull = 0, else
// counted in crc_drop: the core never waits.
// sym_cnt (to ue_prtx): symbols delivered to ue_ifft from any source.
// Reset of the uplink stage (ul_rstn): a packet in flight is closed as bad, the input streams are read empty (rst_fl), and
// the core waits for the next record. Free-running (ap_ctrl_none), II 1, one word per clock.
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
typedef ap_uint<72> ut_t;
typedef ap_axiu<32, 0, 0, 0> c16w_t;
#define K_BEGIN 1
#define K_DATA 2
#define K_END 3
#define ULSRC_C4 1
#define HOPEN_TO 16383            // ticks a passed host symbol may stay half sent (upper without LAST) in mode 3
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

#ifdef ULSRC_C4
typedef ap_uint<2> ulsrc_mode_t;  // 0 host, 1 fabric, 2 shadow, 3 merge
#else
typedef ap_uint<1> ulsrc_mode_t;
#endif
#define UL_FLUSH 31   // flush ticks after FAB_RST UL ends (>= the 2 words of a register slice; << the 192-tick scrub)

void ue_ulsrc(hls::stream<ut_t> &ut, hls::stream<ap_uint<32> > &symh, hls::stream<c16w_t> &res, ap_uint<130> rw_host,
              ap_uint<130> &rw, hls::stream<ut_t> &prec, ap_uint<16> pr_done, ap_uint<16> &sym_cnt, ulsrc_mode_t mode,
              ap_uint<14> sym_gap, ap_uint<32> &syms, ap_uint<32> &zeros, ap_uint<32> &dropped, ap_uint<32> &prach,
              ap_uint<32> &slots, ap_uint<32> &errs, ap_uint<32> &host_ign, ap_uint<32> &state, ap_uint<32> &aborts,
              ap_uint<64> tick, ap_uint<1> rate61, ap_uint<1> ul_rstn,
              ap_uint<32> h_lead, ap_uint<32> h_max, ap_uint<32> h_pr, ap_uint<32> &hold_n, ap_uint<32> &far_n,
              ap_uint<32> &late_n, ap_uint<32> &lead_min, ap_uint<32> &lead_max, ap_uint<32> &rst_n
              , ap_uint<32> &rst_fl
#ifdef ULSRC_C4
              , hls::stream<ap_uint<128> > &crc, ap_uint<1> crc_afull, ap_uint<1> crc_en, ap_uint<32> &crc_n,
              ap_uint<32> &crc_drop, ap_uint<32> &host_pass, ap_uint<32> &host_drop, ap_uint<32> &refused
#endif
              ) {
#pragma HLS INTERFACE mode = ap_ctrl_none port = return
#pragma HLS INTERFACE mode = axis port = ut
#pragma HLS INTERFACE mode = axis port = symh
#pragma HLS INTERFACE mode = axis port = res
#pragma HLS INTERFACE mode = ap_none port = rw_host
#pragma HLS INTERFACE mode = ap_none port = rw
#pragma HLS INTERFACE mode = axis port = prec
#pragma HLS INTERFACE mode = ap_none port = pr_done
#pragma HLS INTERFACE mode = ap_none port = sym_cnt
#pragma HLS INTERFACE mode = ap_none port = tick
#pragma HLS INTERFACE mode = ap_none port = rate61
#pragma HLS INTERFACE mode = ap_none port = ul_rstn
#ifdef ULSRC_C4
#pragma HLS INTERFACE mode = axis port = crc
#pragma HLS INTERFACE mode = ap_none port = crc_afull
#endif
#pragma HLS INTERFACE mode = s_axilite port = mode bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = sym_gap bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = syms bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = zeros bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = dropped bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = prach bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = slots bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = errs bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = host_ign bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = state bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = aborts bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = h_lead bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = h_max bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = h_pr bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = hold_n bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = far_n bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = late_n bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = lead_min bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = lead_max bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = rst_n bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = rst_fl bundle = ctrl
#ifdef ULSRC_C4
#pragma HLS INTERFACE mode = s_axilite port = crc_en bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = crc_n bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = crc_drop bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = host_pass bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = host_drop bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = refused bundle = ctrl
#endif
#pragma HLS PIPELINE II = 1 style = flp
    enum { R_REC, R_HDR, R_TAIL, R_DRAIN, R_WAIT, R_ZB, R_ZE, R_SB, R_D, R_E, R_PW, R_PH };
    static ap_uint<4> S = R_REC, ret = R_HDR;
#ifdef ULSRC_C4
    static ap_uint<2> m_eff = 0;
#else
    static ap_uint<1> m_eff = 0;
#endif
    static bool host_in = false;
    static ut_t rec = 0;
    static bool prach_slot = false;
    static ap_uint<5> hcnt = 0;                 // composer headers consumed in this slot
    static ap_uint<32> cur = 0;                 // the composer header being sent
    static ap_uint<12> dn = 0;                  // words left to drain
    static ap_uint<1> seg = 0;                  // 0 upper, 1 lower
    static ap_uint<11> cnt = 0;                 // REs of this segment taken
    static ap_uint<96> acc = 0;                 // REs 0..2 of the beat being built
    static ap_uint<14> gap = 0;
    static bool gap_ge = false;                 // gap >= sym_gap for this tick, computed at the end of the last
    static ap_uint<16> pr_sent = 0;            // PRACHs forwarded to ue_prtx
    static ap_uint<32> c_sym = 0, c_zero = 0, c_drop = 0, c_prach = 0, c_slot = 0, c_err = 0, c_hign = 0, c_abort = 0;
    static ap_uint<64> tk_r = 0; static bool r61_r = false;
    static ap_int<48> d_r = 0;                  // rec stamp - now (samples), from the previous ticks
    static bool f_hs = false, f_hp = false, f_far = false, f_late = false;   // registered compares on d_r
    static bool en_s = false, en_p = false;     // registered: h_lead < h_max, h_pr < h_max
    static ap_uint<3> age = 0;                  // ticks since rec was taken (the flags describe rec from age 4)
    static bool waited = false, ulr = false;
    static ap_int<32> l_min = 0x7FFFFFFF, l_max = -0x7FFFFFFF - 1;
    static ap_uint<32> c_hold = 0, c_far = 0, c_late = 0, c_rst = 0;
    static ap_uint<5> fl = 0;                   // flush ticks left after FAB_RST UL
    static ap_uint<32> c_fl = 0;                // words thrown away by the flush
#ifdef ULSRC_C4
    // merge (mode 3) host tracking, the wire symbol count, the CRC pipeline and the pending record
    static bool hp_in = false, hd_in = false;   // a host packet on the wire (passed) / being dropped
    static bool h_open = false, h_dsym = false; // a passed host symbol half sent / a host symbol whose upper was dropped
    static ap_uint<14> ho_t = 0;                // ticks h_open without a host packet
    static bool h_lz = false;                   // the host packet in flight is a LAST or ZERO packet (any mode)
    static ap_uint<16> c_stx = 0, c_hsym = 0;   // fabric symbols transmitted / host symbols delivered (sym_cnt)
    static ap_uint<32> cw_r = 0; static bool cv_r = false;
    static ap_uint<32> crc_r = 0xFFFFFFFF;
    static bool pend = false; static ap_uint<128> pm = 0;
    static bool held_r = false;                 // this symbol waited for its play time
    static ap_uint<32> c_crc = 0, c_cdrop = 0, c_hpass = 0, c_hdrop = 0;
    static bool ref_cap = false;                // a refused slot: its first drained header gives frame / slot
    static ap_uint<32> c_ref = 0;
    bool rmark = false; ap_uint<10> rfr = 0; ap_uint<5> rsl = 0;
    bool mark = false, crc_rst = false, cv = false; ap_uint<32> cw = 0;
#endif
    const ut_t rec0 = rec;                      // the record as of the start of this tick (the d pipeline's input)
    const bool fresh = age >= 4;
    const bool on_s = en_s, on_p = en_p;
    const bool hold_s = on_s && (!fresh || (f_hs && !f_far));
    const bool hold_p = on_p && (!fresh || (f_hp && !f_far));
    const bool ul_rst = ulr;                    // FAB_RST UL, registered one tick
    const bool flush = ul_rst || fl != 0;       // the reset and UL_FLUSH ticks after it
    const ap_int<48> d_rel = d_r;
    const bool far_rel = f_far, late_rel = f_late;
    bool rel = false;                           // a hold-capable item is released this tick (accounting below)
    bool took = false;                          // a record was taken this tick (age restarts)

    ap_uint<130> o = 0;
    // host side: packet tracking (the mode changes only between packets)
    const ap_uint<2> hk = rw_host(129, 128);
    const bool host_idle_now = !host_in && hk != K_BEGIN;
    if (hk == K_BEGIN) host_in = true;
    else if (hk == K_END) host_in = false;
    if (m_eff == 1 && hk == K_BEGIN) c_hign++;
#ifdef ULSRC_C4
    // host packets in merge (decided on the start-of-tick state S / seg: the fabric's symbol in progress)
    const bool fab_mid = S == R_ZE || S == R_D || S == R_E || (S == R_SB && seg == 1) || S == R_PH;
    const bool host_free = !hp_in && !h_open && hk != K_BEGIN;   // the fabric may start a symbol / forward a PRACH
    bool hp_now = hp_in;                                          // a passed host word is on the wire this tick
    if (hk == K_BEGIN) {
        const bool lz = rw_host[83] || rw_host[84];
        h_lz = lz;
        if (m_eff == 3) {
            const bool cont = h_dsym && !rw_host[82] && !rw_host[84];   // the lower half of a dropped host symbol
            const bool drop = fab_mid || cont;
            if (drop) { hd_in = true; hp_in = false; hp_now = false; c_hdrop++; h_dsym = !lz; }
            else { hp_in = true; hd_in = false; hp_now = true; c_hpass++; h_open = !lz; h_dsym = false; }
            ho_t = 0;
        }
    }
    if (hk == K_END) {
        const bool on_wire = m_eff == 0 || m_eff == 2 || (m_eff == 3 && hp_in);
        if (on_wire && rw_host[0] && h_lz) c_hsym++;
        hp_in = false; hd_in = false;
    }
    if (m_eff == 3 && h_open && !hp_now && hk != K_BEGIN) {
        if (ho_t == HOPEN_TO) { h_open = false; c_hdrop++; ho_t = 0; } else ho_t++;
    }
#endif
    if (gap != 0x3FFF) gap++;
    const bool gap_ok = gap_ge;                 // = (gap >= sym_gap) with the gap value just incremented above

    const ap_uint<12> nre = cur(31, 20);
    const ap_uint<11> half = nre(11, 1);
    const ap_uint<4> S0 = S;
#ifdef ULSRC_C4
    const ap_uint<2> mw = m_eff;               // the mode of this tick (the change below takes effect next tick)
#endif
    if (flush) {                                // empty this core's input register slices (any UL_SRC mode)
        ut_t fx; ap_uint<32> fy; c16w_t fz;
        if (ut.read_nb(fx)) c_fl++;
        if (symh.read_nb(fy)) c_fl++;
        if (res.read_nb(fz)) c_fl++;
    }
#ifdef ULSRC_C4
    if (m_eff != 0 && !flush) {                 // the fabric runs in modes 1, 2 and 3
#else
    if (m_eff == 1 && !flush) {
#endif
        switch (S) {
        case R_REC: {
            ut_t r;
#ifdef ULSRC_C4
            if (mode != 0 && ut.read_nb(r)) {   // no new record once UL_SRC 0 is requested (the switch is next tick)
#else
            if (mode == 1 && ut.read_nb(r)) {   // no new record once UL_SRC 0 is requested (the switch is next tick)
#endif
                took = true;
                if (r(51, 48) == 15) {   // end of slot: drain the composer's remaining headers (none in a PRACH slot)
                    c_slot++;
#if defined(ULSRC_C4)
                    // refused (no data): reported at the slot's first drained header. Only when the drain really starts
                    if (r[56] && !prach_slot && hcnt != 14) { c_ref++; ref_cap = true; }
#endif
                    if (prach_slot || hcnt == 14) { prach_slot = false; hcnt = 0; }
                    else S = R_TAIL;
                } else if (r[55]) {      // PRACH record, then its extension record (symbol 14): to ue_prtx
                    if (r(51, 48) != 14) c_prach++;
                    prach_slot = true; rec = r; S = R_PW;
                }
                else { rec = r; S = R_HDR; }
            }
            break;
        }
        case R_HDR:
        case R_TAIL: {
            if (S == R_HDR && hcnt == 14) { c_err++; S = R_REC; break; }   // a record without a composer symbol
            ap_uint<32> h;
            if (symh.read_nb(h)) {
                const ap_uint<5> hc = hcnt + 1;
                hcnt = hc;
#ifdef ULSRC_C4
                if (S == R_TAIL && ref_cap) { rmark = true; rfr = h(19, 10); rsl = h(9, 5); ref_cap = false; }
#endif
                const ap_uint<4> hl = h(3, 0);
                if (S == R_HDR && hl == rec(51, 48)) {
                    cur = h;
                    if (bool(h[4]) != bool(rec[52])) c_err++;   // ue_ultime's ZERO comes from the composer's own mask
                    S = R_WAIT;
                } else {
                    if (S == R_HDR && hl > rec(51, 48)) c_err++;   // the record's symbol was skipped
                    c_drop++;
                    if (!h[4]) { dn = h(31, 20); ret = S; S = R_DRAIN; }
                    else if (S == R_TAIL && hc == 14) { hcnt = 0; S = R_REC; }
                }
            }
            break;
        }
        case R_DRAIN: {
            c16w_t w;
            if (res.read_nb(w)) {
                const ap_uint<12> d = dn;
                dn = d - 1;
                if (d == 1) {
                    if (ret == R_TAIL && hcnt == 14) { hcnt = 0; S = R_REC; }
                    else S = ret;
                }
            }
            break;
        }
        case R_PW: {
            const bool ext = rec(51, 48) == 14;
            if (!ext && hold_p) { waited = true; break; }        // the PRACH record waits for its play time
#ifdef ULSRC_C4
            const bool pw_ok = m_eff != 3 || host_free;
#else
            const bool pw_ok = true;
#endif
            if (pw_ok && prec.write_nb(rec)) { if (ext) { pr_sent++; S = R_PH; } else { S = R_REC; rel = on_p; } }
            break;
        }
        case R_PH:                       // hold until ue_prtx has played (or dropped) the PRACH
            if (pr_done == pr_sent) S = R_REC;
            break;
        case R_WAIT:
#ifdef ULSRC_C4
            if (gap_ok && !hold_s) { gap = 0; seg = 0; S = cur[4] ? R_ZB : R_SB; rel = on_s; held_r = waited; }
#else
            if (gap_ok && !hold_s) { gap = 0; seg = 0; S = cur[4] ? R_ZB : R_SB; rel = on_s; }
#endif
            else if (hold_s) waited = true;                      // the symbol waits for its play time
            break;
        case R_ZB:
        case R_SB: {
#ifdef ULSRC_C4
            if (m_eff == 3 && (S == R_ZB || seg == 0) && !host_free) break;
            if (S == R_SB && seg == 0) crc_rst = true;                         // a new symbol's CRC
#endif
            ap_uint<128> b = 0;
            ap_uint<16> fl = 0;
            fl[0] = rec[53]; fl[1] = rec[54];
            if (S == R_ZB) fl[4] = 1; else if (seg == 0) fl[2] = 1; else fl[3] = 1;
            b(63, 0) = rec(47, 0);
            b(79, 64) = S == R_ZB ? ap_uint<16>(0) : ap_uint<16>(half);
            b(95, 80) = fl;
            b(99, 96) = cur(3, 0);
            b[100] = cur[5];                      // slot parity (slot [9:5], bit 0)
            b(127, 112) = rec(71, 56);
            o = (ap_uint<2>(K_BEGIN), b);
            cnt = 0;
            S = S == R_ZB ? R_ZE : R_D;
            break;
        }
        case R_ZE:
            o = (ap_uint<2>(K_END), ap_uint<128>(1));
            c_sym++; c_zero++;
#ifdef ULSRC_C4
            mark = true;
            if (m_eff != 2) c_stx++;
#endif
            S = R_REC;
            break;
        case R_D: {
            c16w_t w;
            if (res.read_nb(w)) {
#ifdef ULSRC_C4
                cv = true; cw = w.data;                 // into the CRC pipeline
#endif
                const ap_uint<11> c = cnt;
                const bool lastre = c + 1 == half;
                if (bool(w.last) != lastre) c_err++;
                const ap_uint<2> j = c(1, 0);
                if (j == 3 || lastre) {
                    ap_uint<128> d = 0;
                    d(95, 0) = acc;                 // REs after j of a short last beat are 0 (acc is cleared per beat)
                    if (j == 0) d(31, 0) = w.data; else if (j == 1) d(63, 32) = w.data; else if (j == 2) d(95, 64) = w.data; else d(127, 96) = w.data;
                    o = (ap_uint<2>(K_DATA), d);
                    acc = 0;
                } else {
                    if (j == 0) acc(31, 0) = w.data; else if (j == 1) acc(63, 32) = w.data; else acc(95, 64) = w.data;
                }
                cnt = c + 1;
                if (lastre) S = R_E;
            }
            break;
        }
        case R_E:
            o = (ap_uint<2>(K_END), ap_uint<128>(1));
            if (seg == 0) { seg = 1; S = R_SB; }
#ifdef ULSRC_C4
            else { c_sym++; S = R_REC; mark = true; if (m_eff != 2) c_stx++; }
#else
            else { c_sym++; S = R_REC; }
#endif
            break;
        }
    }
    // release accounting (only while that hold is on)
    if (rel) {
        if (waited) c_hold++;
        if (far_rel) c_far++;
        else {
            if (late_rel) c_late++;
            const ap_int<32> dc = d_rel > ap_int<48>(0x7FFFFFFF) ? ap_int<32>(0x7FFFFFFF)
                                : d_rel < ap_int<48>(-0x7FFFFFFF) ? ap_int<32>(-0x7FFFFFFF) : ap_int<32>(d_rel);
            if (dc < l_min) l_min = dc;
            if (dc > l_max) l_max = dc;
        }
    }
    if (rel || took) waited = false;
    // FAB_RST UL abandons any wait / partial packet (the FIFOs feeding this core were flushed by it)
    if (ul_rst) {                               // (the state machine above did not run this tick)
#ifdef ULSRC_C4
        ref_cap = false;                        // a refused slot cut by the reset is not reported
#endif
#ifdef ULSRC_C4
        if (m_eff != 0 && (S0 == R_D || S0 == R_E || S0 == R_ZE)) o = (ap_uint<2>(K_END), ap_uint<128>(0));   // END bad
#else
        if (m_eff == 1 && (S0 == R_D || S0 == R_E || S0 == R_ZE)) o = (ap_uint<2>(K_END), ap_uint<128>(0));   // END bad
#endif
        if (S0 != R_REC || prach_slot || hcnt != 0) c_rst++;
        S = R_REC; hcnt = 0; prach_slot = false; pr_sent = pr_done; waited = false;
    }
    // mode change only between packets on both sides probe: UL_SRC 1 -> 0 leaves any wait (the PRACH hold R_PH included)
    // at an output packet boundary, so the host's RE_UL path is never blocked by a fabric state; pr_sent is re-based to
    // pr_done. What is left in the composer FIFOs is dropped by the next FAB_RST UL. Counted (aborts). A state that emits
    // a packet word this tick counts as inside the packet (R_ZB / R_SB emit the BEGIN). A mode change needs R_REC at the
    // start and no record taken this tick. never inside a packet.
    const bool mid0 = S0 == R_ZB || S0 == R_SB || S0 == R_ZE || S0 == R_D || S0 == R_E;
#ifdef ULSRC_C4
    if (m_eff != 0 && mode == 0 && !mid0 && S0 != R_REC) { S = R_REC; hcnt = 0; prach_slot = false; pr_sent = pr_done; c_abort++; waited = false;
                                                           ref_cap = false; }   // an abandoned drain reports nothing
    const bool to_mode = S0 == R_REC && !took && host_idle_now && !h_open;   // not inside a passed host symbol
#else
    if (m_eff == 1 && mode == 0 && !mid0 && S0 != R_REC) { S = R_REC; hcnt = 0; prach_slot = false; pr_sent = pr_done; c_abort++; waited = false; }
    const bool to_mode = S0 == R_REC && !took && host_idle_now;
#endif
    if (to_mode) {
#ifdef ULSRC_C4
        if (m_eff == 0 && mode != 0) { l_min = 0x7FFFFFFF; l_max = -0x7FFFFFFF - 1; }   // a new UL_SRC session
        if (mode != 3) { hp_in = false; hd_in = false; h_open = false; h_dsym = false; }
#else
        if (m_eff == 0 && mode == 1) { l_min = 0x7FFFFFFF; l_max = -0x7FFFFFFF - 1; }   // a new UL_SRC session
#endif
        m_eff = mode;
    }
#ifdef ULSRC_C4
    // the wire (m_eff as used by the state machine this tick; a mode change takes effect next tick, between packets)
    rw = m_eff == 1 ? o : m_eff == 3 ? (hp_now ? rw_host : o) : rw_host;
    sym_cnt = c_stx + c_hsym;
    // the CRC record (pend: marked last tick, the CRC register holds the symbol's last word since this tick)
    if (pend) {
        ap_uint<128> r = pm;
        if (!pm[38]) r(95, 64) = ~crc_r;
        if (crc_afull) c_cdrop++;
        else { crc.write(r); c_crc++; }        // OK: plain write gated by the FIFO's prog_full, never waits
    }
    pend = false;
    if (mark && (mw != 1 || crc_en)) {
        ap_uint<128> r = 0;
        r(15, 0) = cur[4] ? ap_uint<16>(0) : ap_uint<16>(ap_uint<12>(half) << 1);
        r(25, 16) = 0x3FF; r(30, 26) = cur(9, 5); r(33, 31) = 7; r(37, 34) = cur(3, 0); r[38] = cur[4]; r[39] = 0;
        r[40] = mw != 2; r[41] = held_r;
        r(127, 96) = rec(31, 0);
        pm = r; pend = true;
    }
    if (rmark && mw != 0) {                     // the refused slot's record (never in the same tick as a symbol's mark)
        ap_uint<128> r = 0;
        r(25, 16) = rfr; r(30, 26) = rsl; r(33, 31) = 5; r(37, 34) = 15; r[38] = 1; r[40] = 0; r[42] = 1;
        pm = r; pend = true;
    }
    crc_r = crc_rst ? ap_uint<32>(0xFFFFFFFF) : cv_r ? crc32_w(crc_r, cw_r) : crc_r;
    cw_r = cw; cv_r = cv;
    crc_n = c_crc; crc_drop = c_cdrop; host_pass = c_hpass; host_drop = c_hdrop; refused = c_ref;
#else
    rw = m_eff == 1 ? o : rw_host;
    sym_cnt = c_sym(15, 0);
#endif
    syms = c_sym; zeros = c_zero; dropped = c_drop; prach = c_prach; slots = c_slot; errs = c_err; host_ign = c_hign;
    state = (ap_uint<28>(0), S);
    aborts = c_abort;
    // the d pipeline (inputs as of the start of this tick: tk_r, rec0, d_r)
    {
        const ap_uint<64> cn = r61_r ? ap_uint<64>(tk_r >> 1) : tk_r;
        const ap_uint<48> dm = ap_uint<48>(rec0(47, 0)) - ap_uint<48>(cn(47, 0));   // modulo 2^48
        f_hs = ap_int<49>(d_r) > ap_int<49>(h_lead);
        f_hp = ap_int<49>(d_r) > ap_int<49>(h_pr);
        f_far = ap_int<49>(d_r) > ap_int<49>(h_max);
        f_late = d_r < 0;
        d_r = ap_int<48>(dm);
        tk_r = tick; r61_r = rate61;
        en_s = h_lead < h_max; en_p = h_pr < h_max;
        if (took) age = 0; else if (age != 7) age++;
        ulr = !ul_rstn;
        if (ul_rst) fl = UL_FLUSH; else if (fl != 0) fl--;
        const ap_uint<14> gn = gap != 0x3FFF ? ap_uint<14>(gap + 1) : gap;   // next tick's gap after its increment
        gap_ge = gn >= sym_gap;
    }
    hold_n = c_hold; far_n = c_far; late_n = c_late; rst_n = c_rst;
    rst_fl = c_fl;
    lead_min = ap_uint<32>(l_min); lead_max = ap_uint<32>(l_max);
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT) && defined(ULSRC_C4)   // (UE_NO_COMPAT: co-simulation of the top)
void ue_ulsrc(hls::stream<ut_t> &ut, hls::stream<ap_uint<32> > &symh, hls::stream<c16w_t> &res, ap_uint<130> rw_host,
              ap_uint<130> &rw, hls::stream<ut_t> &prec, ap_uint<16> pr_done, ap_uint<16> &sym_cnt, ulsrc_mode_t mode,
              ap_uint<14> sym_gap, ap_uint<32> &syms, ap_uint<32> &zeros, ap_uint<32> &dropped, ap_uint<32> &prach,
              ap_uint<32> &slots, ap_uint<32> &errs, ap_uint<32> &host_ign, ap_uint<32> &state, ap_uint<32> &aborts,
              ap_uint<64> tick, ap_uint<1> rate61, ap_uint<1> ul_rstn,
              ap_uint<32> h_lead, ap_uint<32> h_max, ap_uint<32> h_pr, ap_uint<32> &hold_n, ap_uint<32> &far_n,
              ap_uint<32> &late_n, ap_uint<32> &lead_min, ap_uint<32> &lead_max, ap_uint<32> &rst_n, ap_uint<32> &rst_fl,
              hls::stream<ap_uint<128> > &crc, ap_uint<1> crc_afull, ap_uint<1> crc_en, ap_uint<32> &crc_n,
              ap_uint<32> &crc_drop, ap_uint<32> &host_pass, ap_uint<32> &host_drop) {
    ap_uint<32> rf;
    ue_ulsrc(ut, symh, res, rw_host, rw, prec, pr_done, sym_cnt, mode, sym_gap, syms, zeros, dropped, prach, slots, errs, host_ign,
             state, aborts, tick, rate61, ul_rstn, h_lead, h_max, h_pr, hold_n, far_n, late_n, lead_min, lead_max, rst_n, rst_fl,
             crc, crc_afull, crc_en, crc_n, crc_drop, host_pass, host_drop, rf);
}
#endif
