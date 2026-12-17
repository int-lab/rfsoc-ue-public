// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulcomp2p.cpp: Composes the uplink symbols of a slot from PUSCH, PUCCH, SRS; late merge of the fabric's
//   HARQ-ACK.
// In plain words. One slot of the uplink grid, 14 symbols of up to 3276 resource elements. `compose` writes the generators'
// outputs (PUSCH, SRS, PUCCH) into one bank of the grid memory, `readout` sends the previous slot's bank to ue_ulsrc, symbol by
// symbol with a header word each. The two banks change roles every slot (DATAFLOW with a PIPO).
// Memory: 6 UltraRAMs per bank, two elements per word: {tag [71:64], element k+1 [63:32], element k [31:0]}, k even, symbol l in
// word l * 1638 + k / 2. The tag is the slot's composition number: a word with another tag reads as 0, so the bank needs no
// clearing. The tag has only 8 bits, so every composition also clears 256 words of its bank; all words are rewritten long
// before the tag repeats, also if a reset swaps the roles of the banks.
//   - PUSCH words carry 2 elements: a full write. SRS and PUCCH elements come one by one: read-modify-write, with the last
//     3 written words forwarded.
// F-ACK (a PUCCH whose HARQ-ACK is known only later, from ue_fack):
//   - cc [16] = 1 says "a bound PUCCH may come": the symbols res_sym..13 are marked as used.
//   - When readout reaches such a symbol it asks ue_fack (breq). The answer (ba) gives the number of PUCCH PDUs; their elements
//     (bre) go into a small side buffer (2 symbols x 2 windows of 256 elements, the window bases are in the answer) and replace
//     the bank's elements while the symbol is read out. Elements outside the windows are dropped and counted (fk_oob); an
//     answer for another slot or symbol is read and dropped (fk_bad).
//   - With F-ACK off, breq stays silent and ba / bre are not read.
#include "../common/ue_u7.h"
#define UC_NRE_MAX 3276
#define UC_HALF (UC_NRE_MAX / 2)
#define UC_BANK (14 * UC_HALF)   // 22 932 words: 6 URAM (4 096 x 72 each)
#if defined(UC_SCR192)
#define UC_SCR 192
#else
#define UC_SCR 256   // each FAB_RST UL can repeat one window (+2): >= 37 resets
                     // inside one round still keep every word younger than 256 compositions (192: 240 + 2 per reset, 7 resets)
#endif
typedef ap_axiu<64, 0, 0, 0> gj_t;
typedef ap_axiu<32, 0, 0, 0> c16w_t;
typedef ap_uint<72> pw_t;

// part 3: one instance per input stream (template ID). With one shared function, Vitis HLS 2025.2 wired the shared
// instance's TVALID to the PUCCH stream for both call sites (TDATA / TREADY were muxed per call): the SRS read waited
// for PUCCH data; with no PUCCH in the slot it stalled forever.
template <int ID>
static void rmw_loop(hls::stream<re_t> &in, pw_t bk[UC_BANK], ap_uint<16> &used, ap_uint<32> &oob, ap_uint<12> nre,
                     ap_uint<8> tag, bool prach) {
#pragma HLS INLINE off
    ap_uint<15> fa0 = 0, fa1 = 0, fa2 = 0; pw_t fw0 = 0, fw1 = 0, fw2 = 0; bool fv0 = false, fv1 = false, fv2 = false;
    bool last = false;
RMW:
    while (!last) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 12 max = 6528
#pragma HLS DEPENDENCE variable = bk type = inter false   // same-word hazards within 3 ticks are forwarded below
        const re_t w = in.read();
        last = w[48];
        const ap_uint<4> l = w(47, 44);
        const ap_uint<12> k = w(43, 32);
        if (prach) continue;
        if (l < 14 && k < nre) {
            const ap_uint<15> a = l * UC_HALF + k(11, 1);
            pw_t m = bk[a];
            if (fv0 && fa0 == a) m = fw0; else if (fv1 && fa1 == a) m = fw1; else if (fv2 && fa2 == a) m = fw2;
            if (m(71, 64) != tag) m = pw_t(tag) << 64;
            if (k[0]) m(63, 32) = w(31, 0); else m(31, 0) = w(31, 0);
            bk[a] = m;
            fa2 = fa1; fw2 = fw1; fv2 = fv1; fa1 = fa0; fw1 = fw0; fv1 = fv0; fa0 = a; fw0 = m; fv0 = true;
            used[l] = 1;
        } else
            oob++;
    }
}

static ap_uint<1> uc_par = 0;

#define FK_W 256   // side buffer width per plane (REs)
static void compose(hls::stream<u7w_t> &cc, hls::stream<gj_t> &grid, hls::stream<re_t> &srs, hls::stream<re_t> &pucch,
                    pw_t bk[UC_BANK], hls::stream<ap_uint<64> > &info, ap_uint<4> res_sym) {
    static ap_uint<40> epoch = 0;
    static ap_uint<15> scr = 0;
    static ap_uint<32> n_oob = 0, n_nd = 0;
#pragma HLS RESET variable = uc_par
    const ap_uint<64> c = cc.read().data;
    const bool pusch = c[15];
    const ap_uint<2> nsrs = c(21, 20);
    const ap_uint<4> npucch = c(25, 22);
    const bool prach = c[26];
    const ap_uint<9> nrb = c(35, 27);
    const ap_uint<16> pgain = c(51, 36);
    const ap_uint<12> nre = nrb * 12;
    const bool fk = c[16] && !prach;  // F-ACK: a bound PUCCH may come at the read-out of res_sym..13
    epoch = epoch + 1;
    const ap_uint<8> tag = epoch(7, 0);
    // scrub: one window of the bank, every composition (the window moves on by UC_SCR; banks alternate, so each bank's
    // windows are the even or the odd ones: the pointer advances per bank by stepping 2 windows every other slot)
    ap_uint<15> p = scr;
SCRUB:
    for (int i = 0; i < UC_SCR; i++) {
#pragma HLS PIPELINE II = 1
        bk[p] = pw_t(tag) << 64;
        p = p + 1 == UC_BANK ? ap_uint<15>(0) : ap_uint<15>(p + 1);
    }
    if (uc_par == 1) scr = p;
    uc_par = ~uc_par;
    ap_uint<16> used = 0;
    ap_uint<32> oob = 0;
    bool more = pusch;
    bool nd = false;                  // this slot's PUSCH had no codeword (h[57])
GRIDJ:
    while (more) {
#pragma HLS LOOP_TRIPCOUNT min = 1 max = 15
        const ap_uint<64> h = grid.read().data;
        if (h[56]) { more = false; if (h[57]) { n_nd++; nd = true; } continue; }
        const ap_uint<4> l = h(15, 12);
        const ap_uint<12> k0 = h(43, 32), n = h(55, 44);
    GRIDW:
        for (ap_uint<12> m = 0; m < n / 2; m++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 6 max = 1638
            const ap_uint<64> w = grid.read().data;
            ap_uint<32> o[2];
            for (int r = 0; r < 2; r++) {
                const ap_uint<32> v = w(32 * r + 31, 32 * r);
                o[r](15, 0) = ap_uint<16>(gain_q610(ap_int<16>(v(15, 0)), pgain));
                o[r](31, 16) = ap_uint<16>(gain_q610(ap_int<16>(v(31, 16)), pgain));
            }
            const ap_uint<12> k = k0 + 2 * m;
            if (!prach && l < 14 && k + 1 < nre && !k0[0]) {
                bk[l * UC_HALF + k(11, 1)] = (tag, o[1], o[0]);
                used[l] = 1;
            } else if (!prach)
                oob += 2;
        }
    }
SRSP:
    for (ap_uint<2> q = 0; q < nsrs; q++) rmw_loop<0>(srs, bk, used, oob, nre, tag, prach);
PUCP:
    for (ap_uint<4> q = 0; q < npucch; q++) rmw_loop<1>(pucch, bk, used, oob, nre, tag, prach);
    n_oob += oob;
    if (fk && res_sym <= 13) used(13, 0) = used(13, 0) | ap_uint<14>(ap_uint<14>(0x3FFF) << res_sym);   // reserved symbols
    ap_uint<64> i = 0;
    i(13, 0) = used(13, 0); i[14] = prach; i(19, 15) = c(4, 0); i(29, 20) = c(14, 5); i(41, 30) = nre;
    i[42] = nd && !prach;
    i[43] = fk;
    info.write(i);
    info.write(ap_uint<64>(tag));
    info.write((n_nd, n_oob));
}

static void readout(pw_t bk[UC_BANK], hls::stream<ap_uint<64> > &info, hls::stream<ap_uint<32> > &symh,
                    hls::stream<c16w_t> &res, hls::stream<ap_uint<16> > &um, hls::stream<ap_uint<32> > &breq,
                    hls::stream<ap_uint<64> > &ba, hls::stream<re_t> &bre, ap_uint<4> res_sym, ap_uint<32> &slots,
                    ap_uint<32> &drop_prach, ap_uint<32> &oob_res, ap_uint<32> &nodata, ap_uint<16> &used_mask,
                    ap_uint<32> &fk_pdu, ap_uint<32> &fk_bad, ap_uint<32> &fk_oob) {
    static ap_uint<32> n_slot = 0, n_drop = 0, n_fkp = 0, n_fkbad = 0, n_fkoob = 0;
    // side buffer (2 planes = symbol parity); valid bits and bases are per-slot locals
    static ap_uint<32> sb0[FK_W], sb1[FK_W];
#pragma HLS BIND_STORAGE variable = sb0 type = ram_s2p impl = lutram
#pragma HLS BIND_STORAGE variable = sb1 type = ram_s2p impl = lutram
    ap_uint<FK_W> sv0 = 0, sv1 = 0;
    ap_uint<12> kb0 = 0, kb1 = 0;
    bool kbs0 = false, kbs1 = false;
    const ap_uint<64> i = info.read();
    const ap_uint<8> tag = info.read()(7, 0);
    const ap_uint<64> cnt = info.read();
    const ap_uint<14> used = i(13, 0);
    const bool prach = i[14];
    const ap_uint<12> nre = i(41, 30);
    const bool fk = i[43];
    n_slot++;
    um.write((ap_uint<1>(i[42]), ap_uint<1>(prach), ap_uint<1>(prach) ? ap_uint<14>(0) : ap_uint<14>(used)));
    if (prach) {
        n_drop++;
    } else {
    SYM:
        for (ap_uint<4> l = 0; l < 14; l++) {
            ap_uint<32> sh = 0;
            sh(3, 0) = l; sh[4] = !used[l]; sh(9, 5) = i(19, 15); sh(19, 10) = i(29, 20); sh(31, 20) = nre;
            symh.write(sh);
            if (fk && l >= res_sym) {   // F-ACK: ask ue_fack for the PDUs that start at l, take them into the side buffer
                breq.write(ap_uint<32>(i(29, 20)) | (ap_uint<32>(i(19, 15)) << 10) | (ap_uint<32>(l) << 15));
                const ap_uint<64> a = ba.read();
                const bool idok = a(9, 0) == i(29, 20) && a(14, 10) == i(19, 15) && a(18, 15) == l;
                const ap_uint<2> np = a(20, 19);
                const bool kbok = np == 0 || a[56];   // a bound answer carries its window bases
                const bool aok = idok && kbok;
                if (!aok) n_fkbad++;
                if (aok && np != 0) {   // plane of symbol l: base [43:32]; plane of l + 1: [55:44]
                    const ap_uint<12> b_l = a(43, 32), b_l1 = a(55, 44);
                    if (l[0]) { kb1 = b_l; kb0 = b_l1; } else { kb0 = b_l; kb1 = b_l1; }
                    kbs0 = true; kbs1 = true;
                }
                n_fkp += np;
            BPDU:
                for (ap_uint<2> q = 0; q < np; q++) {   // exactly np TLAST-terminated PDUs
                    bool last = false;
                BRE:
                    while (!last) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 12 max = 384
                        const re_t w = bre.read();
                        last = w[48];
                        const ap_uint<4> lr = w(47, 44);
                        const ap_uint<12> k = w(43, 32);
                        const bool pl = lr[0];
                        const ap_uint<12> kb = pl ? kb1 : kb0;   // the plane's base from the answer
                        const ap_uint<12> x = k - kb;
                        if (aok && (lr == l || lr == l + 1) && lr < 14 && k < nre && k >= kb && x < FK_W) {
                            if (pl) { sb1[x(7, 0)] = w(31, 0); sv1[x(7, 0)] = 1; }
                            else { sb0[x(7, 0)] = w(31, 0); sv0[x(7, 0)] = 1; }
                        } else n_fkoob++;   // every dropped RE (also those of a refused answer, as the spike)
                    }
                }
            }
            if (used[l]) {
                const ap_uint<12> half = nre / 2;
                const bool pl = l[0];
                const ap_uint<12> kb = pl ? kb1 : kb0;
                const bool kbs = pl ? kbs1 : kbs0;
            RD:
                for (ap_uint<12> n = 0; n < nre; n++) {
#pragma HLS PIPELINE II = 1
#pragma HLS LOOP_TRIPCOUNT min = 1272 max = 3276
                    const ap_uint<12> k = n < half ? ap_uint<12>(n + half) : ap_uint<12>(n - half);
                    const pw_t w = bk[l * UC_HALF + k(11, 1)];
                    const ap_uint<12> x = k - kb;
                    const ap_uint<8> xi = x(7, 0);
                    const bool sh_v = kbs && x < FK_W && (pl ? sv1[xi] : sv0[xi]);   // a bound PUCCH RE replaces the bank RE
                    const ap_uint<32> sh_d = pl ? sb1[xi] : sb0[xi];
                    c16w_t o;
                    o.data = sh_v ? sh_d : w(71, 64) != tag ? ap_uint<32>(0) : k[0] ? ap_uint<32>(w(63, 32)) : ap_uint<32>(w(31, 0));
                    o.keep = -1; o.strb = -1;
                    o.last = (n == half - 1) || (n == nre - 1);
                    res.write(o);
                }
            }
        }
    }
    slots = n_slot; drop_prach = n_drop; oob_res = cnt(31, 0); nodata = cnt(63, 32); used_mask = used;
    fk_pdu = n_fkp; fk_bad = n_fkbad; fk_oob = n_fkoob;
}

void ue_ulcomp2p(hls::stream<u7w_t> &cc, hls::stream<gj_t> &grid, hls::stream<re_t> &srs, hls::stream<re_t> &pucch,
                 hls::stream<ap_uint<32> > &symh, hls::stream<c16w_t> &res, hls::stream<ap_uint<16> > &um, ap_uint<32> &slots, ap_uint<32> &drop_prach,
                 ap_uint<32> &oob_res, ap_uint<32> &nodata, ap_uint<16> &used_mask,
                 hls::stream<ap_uint<32> > &breq, hls::stream<ap_uint<64> > &ba, hls::stream<re_t> &bre, ap_uint<4> res_sym,
                 ap_uint<32> &fk_pdu, ap_uint<32> &fk_bad, ap_uint<32> &fk_oob) {
#pragma HLS INTERFACE mode = axis port = cc register_mode = both
#pragma HLS INTERFACE mode = axis port = grid register_mode = both
#pragma HLS INTERFACE mode = axis port = srs register_mode = both
#pragma HLS INTERFACE mode = axis port = pucch register_mode = both
#pragma HLS INTERFACE mode = axis port = symh register_mode = both
#pragma HLS INTERFACE mode = axis port = res register_mode = both
#pragma HLS INTERFACE mode = axis port = um register_mode = both
#pragma HLS INTERFACE mode = axis port = breq register_mode = both
#pragma HLS INTERFACE mode = axis port = ba register_mode = both
#pragma HLS INTERFACE mode = axis port = bre register_mode = both
#pragma HLS INTERFACE mode = s_axilite port = slots
#pragma HLS INTERFACE mode = s_axilite port = drop_prach
#pragma HLS INTERFACE mode = s_axilite port = oob_res
#pragma HLS INTERFACE mode = s_axilite port = nodata
#pragma HLS INTERFACE mode = s_axilite port = used_mask
#pragma HLS INTERFACE mode = s_axilite port = res_sym
#pragma HLS INTERFACE mode = s_axilite port = fk_pdu
#pragma HLS INTERFACE mode = s_axilite port = fk_bad
#pragma HLS INTERFACE mode = s_axilite port = fk_oob
#pragma HLS INTERFACE mode = ap_ctrl_chain port = return
#pragma HLS DATAFLOW
#ifdef __SYNTHESIS__
    pw_t bk[UC_BANK];                // ping-pong channel: 2 banks of 6 URAM
#else
    static pw_t bk[UC_BANK];         // C simulation: one bank that keeps its content
#endif
#pragma HLS BIND_STORAGE variable = bk type = ram_s2p impl = uram
    hls::stream<ap_uint<64> > info;
#pragma HLS STREAM variable = info depth = 6
    compose(cc, grid, srs, pucch, bk, info, res_sym);
    readout(bk, info, symh, res, um, breq, ba, bre, res_sym, slots, drop_prach, oob_res, nodata, used_mask, fk_pdu, fk_bad, fk_oob);
}
