// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ul_job.cpp: Parses the uplink job of a slot and starts the uplink generators.
// In plain words. One job describes everything the UE sends in one uplink slot. This block reads the job, checks it and passes
// each part to its generator: PUSCH (dlsch_front and ue_pusch_map), PUCCH, PRACH, SRS, and the composer's slot word.
// Sources: `job` = the software, `g` = ue_ulgrant (F-PUSCH). The fabric's input is taken first when both wait; a job is always
// read to its end, so two jobs are never mixed. Status word 0 [56] says which source it was.
// Job = header 0x40 + n_desc descriptors (formats: ../common/ue_u7_ul.h). The header is compared with the slot clock `now`,
// d = (slot - present slot) mod 20480
//      d >= 10240                                            -> late (code 1)
//      d > early_max                                         -> early (code 2: the banks behind hold few slots)
//      d * spslot - idx - N_TA_offset - TA < d_ul            -> late (code 1). For a fabric job the offset of its first
//                                                               symbol is added and d_ul_f is used instead of d_ul.
// A late or early slot is not sent at all, never shortened. A second job for the last accepted slot is refused (verdict 4,
// reject code 13).
//   * Every descriptor is checked with the rules of the core it goes to, plus the UE's limits (1 PUSCH, 2 PUCCH, 1 PRACH, 1 SRS).
//     Refused descriptors are read, recorded in the status word and not sent.
//   * The generator descriptors wait in a 16-word queue until the slot's verdict is known.
//   * In a PRACH slot the grid descriptors are dropped (code 12): OAI sends no grid in such a slot.
//   * With fk = 1 (F-ACK on) a PUCCH descriptor in a software job is refused (code 14), because every PUCCH then comes from
//     ue_fack, and the composer's word has cc [16] = 1: it reserves the last symbols for a PUCCH that may still come.
//   * Power: the requested power per symbol, summed over the slot's parts, is compared with p_max (clip mask and counter only).
//   * A descriptor ends at its TLAST. A wrong length counts `fmt`, and the slot is closed as a format error (verdict 3).
//   * Reset of the uplink stage: the state machine restarts in IDLE; left-over words are skipped up to their TLAST.
// Free-running (ap_ctrl_none), one call per 122.88 MHz clock, II 1.
#include "../common/ue_u7_ul.h"
#define RJ_FACK 14   // PUCCH descriptor in a main UL job while F-ACK is on

typedef ap_axiu<64, 0, 0, 0> w64_t;

static inline w64_t mkw(ap_uint<64> d, bool last) {
#pragma HLS INLINE
    w64_t w; w.data = d; w.keep = -1; w.strb = -1; w.last = last; return w;
}

void ue_ul_job(hls::stream<w64_t> &job, hls::stream<w64_t> &fe, hls::stream<w64_t> &mp, hls::stream<u7w_t> &pc,
               hls::stream<u7w_t> &pr, hls::stream<u7w_t> &sr, hls::stream<u7w_t> &cc, hls::stream<ap_uint<64> > &tm,
               hls::stream<ap_uint<64> > &st, ap_uint<32> now, ap_uint<17> spslot, ap_uint<20> d_ul, ap_uint<5> early_max,
               ap_uint<13> fft, ap_uint<32> lvl, ap_uint<64> p_max, ap_uint<32> &slots, ap_uint<32> &sent,
               ap_uint<32> &late, ap_uint<32> &early, ap_uint<32> &fmt, ap_uint<32> &rejected, ap_uint<32> &clips,
               ap_uint<32> &orphan, ap_uint<32> &state, ap_uint<32> &dup, ap_uint<1> fk, hls::stream<w64_t> &g,
               ap_uint<20> d_ul_f, ap_uint<32> &f_slots, ap_uint<32> &f_late)
{
#pragma HLS INTERFACE mode=axis port=g
#pragma HLS INTERFACE mode=ap_none port=fk
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=job
#pragma HLS INTERFACE mode=axis port=fe
#pragma HLS INTERFACE mode=axis port=mp
#pragma HLS INTERFACE mode=axis port=pc
#pragma HLS INTERFACE mode=axis port=pr
#pragma HLS INTERFACE mode=axis port=sr
#pragma HLS INTERFACE mode=axis port=cc
#pragma HLS INTERFACE mode=axis port=tm
#pragma HLS INTERFACE mode=axis port=st
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=s_axilite port=spslot bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=d_ul bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=early_max bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fft bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=lvl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=p_max bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=slots bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=sent bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=late bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=early bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fmt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rejected bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=clips bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=orphan bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=dup bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=d_ul_f bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=f_slots bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=f_late bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp

    enum { IDLE, HP0, HP1, CHK, DESC, SKIP, BUF, CHKD, EMIT, TB, NEXT, OUT, CHK2 };
    static ap_uint<4> S = IDLE;
#pragma HLS RESET variable=S
    // slot context
    static ap_uint<10> s_frame = 0; static ap_uint<5> s_slot = 0; static ap_uint<4> s_nd = 0; static ap_uint<9> s_nrb = 0;
    static bool s_bs = false, s_be = false, s_tt = false, s_prach = false;
    static ap_uint<16> s_nta = 0, s_seq = 0; static ap_int<32> s_ta = 0;
    static ap_uint<3> s_verd = 0;            // 0 ok, 1 late, 2 early, 3 format
    static ap_uint<4> s_di = 0;              // descriptors consumed
    static ap_uint<8> s_acc = 0;             // accepted mask
    static ap_uint<4> s_rc = 0; static ap_uint<3> s_ri = 0;
    static bool s_cw = false, s_map = false; static ap_uint<24> s_g = 0; static ap_uint<4> s_qm = 0;
    static ap_uint<2> s_npuc = 0; static bool s_pra = false, s_srs = false;
    static ap_uint<16> s_ncp = 0, s_pst = 0; static ap_uint<4> s_cop = 0; static ap_uint<16> s_pg = 0x400;
    static ap_uint<48> pw[14];
#pragma HLS ARRAY_PARTITION variable=pw complete
    // descriptor context
    static ap_uint<8> d_type = 0; static ap_uint<16> d_len = 0, d_cnt = 0; static bool d_bad = false;
    static ap_uint<64> pb[4];
    static ap_uint<4> q_ndm = 0; static bool q_adj = false; static ap_uint<9> q_resym = 0; static ap_uint<4> q_qm2 = 0;
    static ap_uint<24> q_gexp = 0; static bool q_past = false, q_erl = false; static ap_int<40> q_l1 = 0;
    // A job whose slot equals the last ACCEPTED job's slot is not sent (verdict 4, reject code 13 RJ_DUP_SLOT, counted in
    // `dup`); the state is cleared by the stage reset (FAB_RST UL)
    static bool last_v = false; static ap_uint<15> last_tag = 0; static bool q_dup = false; static ap_uint<32> c_dup = 0;
#pragma HLS RESET variable=last_v
#pragma HLS ARRAY_PARTITION variable=pb complete
    static ap_uint<3> e_i = 0;               // emit index
    // power pipeline of the accepted PDU (3 stages in EMIT)
    static ap_uint<32> p_gg = 0; static ap_uint<12> p_nre = 0; static ap_uint<8> p_lvl = 0; static ap_uint<14> p_mask = 0;
    static ap_uint<36> p_a = 0; static bool p_v0 = false, p_v1 = false;
    static ap_uint<3> o_i = 0;               // OUT index
    static bool pend_hdr = false;            // a UL header was read in place of a descriptor: OUT -> HP0
#pragma HLS RESET variable=pend_hdr
    // a slot that ends as a format error sends nothing to the generators
    static ap_uint<64> dq_w[16]; static ap_uint<2> dq_s[16]; static bool dq_l[16];
#pragma HLS ARRAY_PARTITION variable=dq_w complete
#pragma HLS ARRAY_PARTITION variable=dq_s complete
#pragma HLS ARRAY_PARTITION variable=dq_l complete
    static ap_uint<5> dq_n = 0, dq_r = 0;
    // the source of the job in progress (1 = fabric input g), its first-symbol offset, the deadline it is held to
    static bool src = false;
#pragma HLS RESET variable=src
    static ap_uint<16> s_stk = 0; static ap_uint<20> q_dul = 0; static ap_uint<32> c_fsl = 0, c_flate = 0;
#define RD(v) (src ? g.read_nb(v) : job.read_nb(v))
    static ap_uint<32> c_slots = 0, c_sent = 0, c_late = 0, c_early = 0, c_fmt = 0, c_rej = 0, c_clip = 0, c_orph = 0;

    // ---- power pipeline (runs beside every state; fed in CHKD; stages A, B, C on the next three ticks) ----
    static ap_uint<44> p_add = 0; static bool p_v2 = false; static ap_uint<14> p_mask2 = 0;
    if (p_v2) {
        for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
            if (p_mask2[l]) pw[l] += p_add;
        }
    }
    p_v2 = p_v1;
    if (p_v1) {
        p_add = ap_uint<44>(p_a) * p_lvl;
        p_mask2 = p_mask;
    }
    p_v1 = p_v0;
    if (p_v0) p_a = ap_uint<36>(p_gg >> 10) * p_nre;
    p_v0 = false;

#define REJECT(code) do { if (s_rc == 0) { s_rc = (code); s_ri = s_di(2, 0); } c_rej++; } while (0)

    w64_t x;
    switch (S) {
    case IDLE: {
        bool gw = g.read_nb(x);                   // the fabric's job first (the tighter deadline)
        if (gw) src = true;
        else { gw = job.read_nb(x); if (gw) src = false; }
        if (gw) {
            const ap_uint<8> t = x.data(7, 0);
            d_len = x.data(23, 8);
            if (t == UJ_HDR && d_len == 2 && !x.last) S = HP0;
            else { c_orph++; d_cnt = 0; s_di = 14; S = x.last ? ap_uint<4>(IDLE) : ap_uint<4>(SKIP); }   // 14: orphan
        }
        break;
    }
    case HP0:
        if (RD(x)) {
            const ap_uint<64> p = x.data;
            s_frame = p(9, 0); s_slot = p(14, 10); s_nd = p(18, 15); s_nrb = p(27, 19);
            s_bs = p[28]; s_be = p[29]; s_tt = p[30]; s_prach = p[31]; s_nta = p(47, 32); s_seq = p(63, 48);
            S = x.last ? ap_uint<4>(IDLE) : ap_uint<4>(HP1);
            if (x.last) c_orph++;
        }
        break;
    case HP1:
        if (RD(x)) {
            s_ta = ap_int<32>(x.data(31, 0));
            s_stk = src ? ap_uint<16>(x.data(63, 48)) : ap_uint<16>(0);   // the fabric job's first-symbol offset
            s_verd = x.last ? 0 : 3;
            if (!x.last) { c_fmt++; d_cnt = 0; d_bad = true; if (s_nd > 8) s_nd = 0; }
            S = x.last ? ap_uint<4>(CHK) : ap_uint<4>(SKIP);
            s_di = x.last ? 0 : 15;   // 15: drain the header's tail, then the descriptors
            s_acc = 0; s_rc = 0; s_ri = 0; s_cw = false; s_map = false; s_npuc = 0; s_pra = false; s_srs = false;
            s_ncp = 0; s_cop = 0; s_pst = 0; s_pg = 0x400;
            dq_n = 0; dq_r = 0;
            for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
                pw[l] = 0;
            }
        }
        break;
    case CHK: {   // two cycles (timing at 8.138 ns): slot distance + the product here, the lead compare in CHK2
        const ap_uint<15> ns = ap_uint<15>(now(30, 21)) * 20 + now(20, 16);
        const ap_uint<15> js = ap_uint<15>(s_frame) * 20 + s_slot;
        const ap_uint<15> d = js >= ns ? ap_uint<15>(js - ns) : ap_uint<15>(js + 20480 - ns);
        q_past = d >= 10240;
        q_erl = !(d >= 10240) && d > early_max;
        q_l1 = ap_int<40>(ap_uint<22>(ap_uint<5>(d(4, 0)) * spslot)) - ap_int<40>(now(15, 0)) + ap_int<40>(s_stk);
        q_dul = src ? d_ul_f : d_ul;              // a fabric job is held to d_ul_f
        q_dup = last_v && js == last_tag;
        S = CHK2;
        break;
    }
    case CHK2: {
        const bool past = q_past, erl = q_erl;
        const ap_int<40> lead = q_l1 - ap_int<40>(s_nta) -
                                ap_int<40>(s_ta);
        const bool lt = past || (!erl && lead < ap_int<40>(q_dul));
        s_verd = lt ? 1 : erl ? 2 : q_dup ? 4 : 0;
        if (!lt && !erl && q_dup) { c_dup++; s_rc = 13; }
        if (lt) { c_late++; s_rc = RJ_LATE; if (src) c_flate++; }
        else if (erl) { c_early++; s_rc = RJ_EARLY; }
        if (s_nd > 8) { s_verd = 3; s_nd = 0; c_fmt++; if (s_rc == 0) s_rc = RJ_FMT; }   // the descriptors arrive as orphans and are drained
        S = (s_nd == 0 || s_nd > 8) ? ap_uint<4>(OUT) : ap_uint<4>(DESC);
        o_i = 0;
        break;
    }
    case DESC:
        if (RD(x)) {
            d_type = x.data(7, 0); d_len = x.data(23, 8); d_cnt = 0; d_bad = false; e_i = 0;
            const ap_uint<8> t = x.data(7, 0);
            const ap_uint<16> n = x.data(23, 8);
            const bool grid = t == UJ_CW || t == UJ_MAP || t == UJ_PUCCH || t == UJ_SRS;
            const bool lok = (t == UJ_CW && n >= 2) || (t == UJ_MAP && n == 4) || (t == UJ_PUCCH && n == 3) ||
                             (t == UJ_PRACH && n == 3) || (t == UJ_SRS && n == 2);
            const bool known = grid || t == UJ_PRACH;
            if (t == UJ_HDR && n == 2 && !x.last
            ) {
                // a UL header where a descriptor was due: this slot is short (format error); it is closed now and the
                // header starts the next slot (a framing error costs one slot, not two)
                c_fmt++; REJECT(RJ_FMT); if (s_verd == 0) s_verd = 3; s_nd = s_di; pend_hdr = true; S = OUT; o_i = 0;
            }
            else if (x.last) { c_fmt++; REJECT(RJ_FMT); s_verd = s_verd == 0 ? ap_uint<3>(3) : s_verd; S = NEXT; }
            else if (s_verd != 0) S = SKIP;                       // late / early / format slot: drain
            else if (!known) { REJECT(RJ_TYPE); S = SKIP; }
            else if (!lok) { REJECT(RJ_FMT); S = SKIP; }
            else if (grid && s_prach) { REJECT(RJ_PRACH_SLOT); S = SKIP; }
            else S = BUF;
        }
        break;
    case SKIP:   // drain to TLAST
        if (RD(x)) {
            d_cnt++;
            if (x.last) {
                if (s_di < 14 && !d_bad && d_cnt != d_len) { c_fmt++; if (s_verd == 0) s_verd = 3; }
                S = NEXT;
            }
        }
        break;
    case BUF: {  // buffer the payload words the checks need (CW: p0, p1; others: all)
        const ap_uint<16> need = d_type == UJ_CW ? ap_uint<16>(2) : d_len;
        if (RD(x)) {
            const ap_uint<16> c = d_cnt;
            pb[c(1, 0)] = x.data;
            d_cnt = c + 1;
            // MAP: the G formula is computed over the buffer cycles (timing at 8.138 ns), CHKD only compares
            if (c == 1) {
                const ap_uint<14> pos = x.data(57, 44); ap_uint<4> n = 0; bool a = false;
                for (int k = 0; k < 14; k++) {
#pragma HLS UNROLL
                    n += pos[k];
                    if (k < 13 && pos[k] && pos[k + 1]) a = true;
                }
                q_ndm = n; q_adj = a;
            } else if (c == 2) {
                const ap_uint<4> L = pb[1](43, 40); const ap_uint<2> cdm = pb[1](59, 58);
                q_resym = ap_uint<9>(L) * 12 - ap_uint<9>(ap_uint<3>(cdm) * q_ndm) * 6;
                q_qm2 = ap_uint<4>(x.data(44, 42) * 2);
            } else if (c == 3) {
                q_gexp = ap_uint<24>(ap_uint<18>(q_resym * ap_uint<9>(pb[1](35, 27))) * q_qm2);
            }
            const bool end = c + 1 == need;
            if (x.last != (c + 1 == d_len)) {
                // TLAST in the wrong place: format error
                c_fmt++; REJECT(RJ_FMT); s_verd = 3; d_bad = true;
                S = x.last ? ap_uint<4>(NEXT) : ap_uint<4>(SKIP);
            } else if (end) S = CHKD;
        }
        break;
    }
    case CHKD: {
        bool ok = false; ap_uint<4> code = 0;
        ap_uint<16> g = 0x400; ap_uint<12> nre = 0; ap_uint<2> ch = 0; ap_uint<14> msk = 0; bool pwr = false;
        if (d_type == UJ_CW) {
            const ap_uint<20> tbs = pb[0](19, 0);
            const ap_uint<4> qm = pb[0](26, 23);
            const ap_uint<2> nl1 = pb[0](28, 27);
            const ap_uint<24> G = pb[1](23, 0);
            const ap_uint<17> tbw = (ap_uint<21>(tbs) + 7) >> 3;
            ok = !s_cw && nl1 == 0 && (qm == 2 || qm == 4 || qm == 6 || qm == 8) && G != 0 && tbs != 0 &&
                 ap_uint<17>(d_len - 2) == tbw;
            code = RJ_CW;
            if (ok) { s_cw = true; s_g = G; s_qm = qm; }
        } else if (d_type == UJ_MAP) {
            const ap_uint<64> w1 = pb[0], w2 = pb[1], w3 = pb[2];
            const ap_uint<9> bwp0 = w2(8, 0), bwpn = w2(17, 9), rb0 = w2(26, 18), nrb = w2(35, 27);
            const ap_uint<4> S0 = w2(39, 36), L = w2(43, 40);
            const ap_uint<14> pos = w2(57, 44);
            const ap_uint<2> cdm = w2(59, 58);
            const ap_uint<4> ports = w2(63, 60);
            const ap_uint<24> G = w3(23, 0);
            const ap_uint<16> foff = w3(39, 24);
            const ap_uint<3> qmc = w3(44, 42);
            const ap_uint<2> nl1 = w3(46, 45), nlog = w3(48, 47);
            const ap_uint<4> pm = w3(52, 49);
            const ap_uint<5> flags = w3(57, 53);
            const bool adj = q_adj; const ap_uint<24> gexp = q_gexp;
            const ap_uint<5> SL = ap_uint<5>(S0) + L;
            const ap_uint<15> amask = ((ap_uint<15>(1) << L) - 1) << S0;
            const ap_uint<16> nw = (G + 63) >> 6;
            ok = s_cw && !s_map && flags == 0 && qmc >= 1 && qmc <= 4 && nl1 == 0 && nlog == 1 && pm == 0 &&
                 (ports == 0 || ports == 1) && L != 0 && SL <= 14 && (ap_uint<15>(pos) & ~amask) == 0 && !adj &&
                 (cdm == 1 || cdm == 2) && nrb != 0 && bwpn != 0 && ap_uint<10>(bwp0) + bwpn <= 273 &&
                 ap_uint<10>(rb0) + nrb <= bwpn && G != 0 && foff == 0 && nw <= 4096 &&
                 gexp == G &&
                 G == s_g &&

                 ap_uint<4>(qmc * 2) == s_qm;
            code = s_cw ? ap_uint<4>(RJ_MAP) : ap_uint<4>(RJ_NOCW);
            g = pb[3](15, 0); nre = ap_uint<12>(nrb) * 12; ch = 0; msk = amask(13, 0); pwr = true;
            if (ok) { s_map = true; s_pg = g; }
        } else if (d_type == UJ_PUCCH) {
            const ap_uint<64> w0 = pb[0];
            const ap_uint<2> f = w0(1, 0);
            const ap_uint<4> S0 = w0(10, 7), L = w0(14, 11);
            const ap_uint<5> nbit = w0(33, 29), nprb = w0(56, 52);
            bool k = L >= 1 && ap_uint<5>(S0) + L <= 14 && f <= 2;
            if (f == 2) k = k && nbit >= 3 &&
                nbit <= 11
                && nprb >= 1 && nprb <= 16 && L <= 2;
            if (f == 0) k = k && L <= 2;
            if (f == 1) k = k && L >= 4 && nbit <= 2;
            ok = k && s_npuc < 2;
            code = k ? ap_uint<4>(RJ_PUCCH_N) : ap_uint<4>(RJ_PUCCH);
            g = pb[2](47, 32); nre = f == 2 ? ap_uint<12>(ap_uint<12>(nprb) * 12) : ap_uint<12>(12); ch = 1;
            msk = (((ap_uint<15>(1) << L) - 1) << S0)(13, 0); pwr = true;
            if (fk) { ok = false; code = RJ_FACK; }   // F-ACK mode, the PUCCH comes from ue_fack
            if (ok) s_npuc++;
        } else if (d_type == UJ_PRACH) {
            const ap_uint<8> shift = pb[0](15, 8);
            const ap_uint<12> k0 = pb[0](27, 16);
            const ap_uint<2> dc = pb[0](29, 28);
            const ap_uint<13> dl = dc == 0 ? 4096 : dc == 1 ? 2048 : 1024;
            ok = !s_pra && dc != 3 && shift < 139 && k0 < dl && s_di == 0;   // PRACH first: its slot drops the grid
            code = RJ_PRACH;
            if (ok) { s_pra = true; s_prach = true; s_ncp = pb[1](15, 0); s_cop = pb[1](19, 16); s_pst = pb[1](35, 20); }
        } else {   // SRS
            const ap_uint<12> first = pb[0](11, 0);
            const ap_uint<4> ktc = pb[0](15, 12);
            const ap_uint<11> msc = pb[0](26, 16);
            const ap_uint<4> l0 = pb[0](30, 27);
            const ap_uint<3> nsym = pb[0](33, 31);
            const ap_uint<16> lastk = first + ap_uint<16>(ktc) * (msc - 1);
            ok = !s_srs && (ktc == 2 || ktc == 4 || ktc == 8) && msc != 0 && msc <= 1632 &&
                 (nsym == 1 || nsym == 2 || nsym == 4) && ap_uint<5>(l0) + nsym <= 14 && lastk < fft;
            code = RJ_SRS;
            g = pb[1](15, 0); nre = msc; ch = 2; msk = (((ap_uint<15>(1) << nsym) - 1) << l0)(13, 0); pwr = true;
            if (ok) s_srs = true;
        }
        // power stage inputs are written on every CHKD (off the ok path, timing); only the valid flag depends on ok
        p_gg = ap_uint<32>(g) * g; p_nre = nre; p_lvl = lvl(8 * ch + 7, 8 * ch); p_mask = msk; p_v0 = ok && pwr;
        if (ok) {
            s_acc[s_di(2, 0)] = 1;
            S = EMIT;
        } else {
            REJECT(code);
            S = d_type == UJ_CW && d_len > 2 ? ap_uint<4>(SKIP) : ap_uint<4>(NEXT);   // a CW still has its TB words
            d_cnt = 2;
        }
        break;
    }
    case EMIT: {   // core header word (CW / MAP) and the buffered payload
        const bool core_hdr = d_type == UJ_CW || d_type == UJ_MAP;
        const ap_uint<3> nw = d_type == UJ_CW ? 3 : d_type == UJ_MAP ? 4 : d_type == UJ_SRS ? 2 : 3;
        ap_uint<64> v;
        if (core_hdr && e_i == 0) { v = 0; v(7, 0) = d_type == UJ_CW ? 5 : 6; v(20, 16) = s_slot; v(30, 21) = s_frame; }
        else v = pb[core_hdr ? ap_uint<2>(e_i - 1) : ap_uint<2>(e_i)];
        const bool lastw = e_i + 1 == nw;
        bool done = false;
        if (d_type == UJ_CW) { if (fe.write_nb(mkw(v, lastw && d_len == 2))) done = true; }
        else {
            const ap_uint<4> k = dq_n(3, 0);
            dq_w[k] = v; dq_l[k] = lastw;
            dq_s[k] = d_type == UJ_MAP ? 0 : d_type == UJ_PUCCH ? 1 : d_type == UJ_PRACH ? 2 : 3;
            dq_n = dq_n + 1; done = true;
        }
        if (done) {
            e_i++;
            if (lastw) S = d_type == UJ_CW && d_len > 2 ? ap_uint<4>(TB) : ap_uint<4>(NEXT);
        }
        break;
    }
    case TB:   // the TB words straight through to dlsch_front
        if (!fe.full() && RD(x)) {
            d_cnt++;
            fe.write(mkw(x.data, x.last));
            if (x.last) {
                if (d_cnt != d_len) { c_fmt++; s_verd = 3; }
                S = NEXT;
            }
        }
        break;
    case NEXT: {
        o_i = 0;
        if (s_di == 14) S = IDLE;                                                                  // orphan drained
        else if (s_di == 15) { s_di = 0; S = s_nd == 0 ? ap_uint<4>(OUT) : ap_uint<4>(DESC); }    // header tail drained
        else {
            const ap_uint<4> nd = s_di + 1;
            s_di = nd;
            S = nd == s_nd ? ap_uint<4>(OUT) : ap_uint<4>(DESC);
        }
        break;
    }
    case OUT: {    // composer control, ue_ultime words, status record (the power pipeline has settled: CHKD + 3 < OUT)
        const bool ok = s_verd == 0;
        static ap_uint<14> cm = 0; static ap_uint<48> pk = 0;
        static ap_uint<48> m7[7];
#pragma HLS ARRAY_PARTITION variable=m7 complete
        bool done = false;
        if (o_i == 0) {           // clip mask and pairwise maxima (registered)
            for (int l = 0; l < 14; l++) {
#pragma HLS UNROLL
                cm[l] = pw[l] > p_max(47, 0);
            }
            for (int k = 0; k < 7; k++) {
#pragma HLS UNROLL
                m7[k] = pw[2 * k] > pw[2 * k + 1] ? pw[2 * k] : pw[2 * k + 1];
            }
            done = true;
        } else if (o_i == 1) {    // peak over the 7
            const ap_uint<48> a0 = m7[0] > m7[1] ? m7[0] : m7[1], a1 = m7[2] > m7[3] ? m7[2] : m7[3];
            const ap_uint<48> a2 = m7[4] > m7[5] ? m7[4] : m7[5];
            const ap_uint<48> b0 = a0 > a1 ? a0 : a1, b1 = a2 > m7[6] ? a2 : m7[6];
            pk = b0 > b1 ? b0 : b1;
            done = true;
        }
        else if (o_i == 2) {
            if (!ok) done = true;
            else if (dq_r != dq_n) {        // the slot's generator words first (one per tick), then the composer word
                const ap_uint<4> k = dq_r(3, 0);
                const w64_t w = mkw(dq_w[k], dq_l[k]); const ap_uint<2> sid = dq_s[k];
                bool wr = false;
                if (sid == 0) wr = mp.write_nb(w);
                else if (sid == 1) { u7w_t y; y.data = w.data; y.keep = -1; y.strb = -1; y.last = w.last; wr = pc.write_nb(y); }
                else if (sid == 2) { u7w_t y; y.data = w.data; y.keep = -1; y.strb = -1; y.last = w.last; wr = pr.write_nb(y); }
                else { u7w_t y; y.data = w.data; y.keep = -1; y.strb = -1; y.last = w.last; wr = sr.write_nb(y); }
                if (wr) dq_r = dq_r + 1;
            }
            else {
                ap_uint<64> c = 0;
                c(4, 0) = s_slot; c(14, 5) = s_frame; c[15] = s_map; c(21, 20) = s_srs ? 1 : 0; c(25, 22) = s_npuc;
                c[26] = s_prach; c(35, 27) = s_nrb; c(51, 36) = s_pg; c(63, 52) = s_seq(11, 0);
                c[16] = fk;   // a bound PUCCH may come
                u7w_t w; w.data = c; w.keep = -1; w.strb = -1; w.last = 1;
                done = cc.write_nb(w);
            }
        } else if (o_i == 3) {
            if (!ok) done = true;
            else {
                ap_uint<64> t = 0;
                t(9, 0) = s_frame; t(14, 10) = s_slot; t[29] = s_bs; t[30] = s_be; t[31] = s_prach;
                t(47, 32) = s_ncp; t(51, 48) = s_cop; t(63, 52) = s_pst(15, 4);
                done = tm.write_nb(t);
            }
        } else if (o_i == 4) {
            if (!ok) done = true;
            else { ap_uint<64> t = 0; t(31, 0) = ap_uint<32>(s_ta); t(47, 32) = s_nta; t[48] = s_tt; done = tm.write_nb(t); }
        } else if (o_i == 5) {
            ap_uint<64> r = 0;
            r(15, 0) = s_seq; r(25, 16) = s_frame; r(30, 26) = s_slot; r(33, 31) = s_verd; r(37, 34) = s_nd;
            r(45, 38) = s_acc; r(49, 46) = s_rc; r(52, 50) = s_ri; r[53] = s_map; r[54] = s_prach; r[55] = cm != 0;
            r[56] = src;                          // the job's source (1 = fabric)
            done = st.write_nb(r);
        } else {
            ap_uint<64> r = 0;
            r(13, 0) = ok ? cm : ap_uint<14>(0); r(61, 14) = ok ? pk : ap_uint<48>(0);
            done = st.write_nb(r);
            if (done) {
                c_slots++;
                if (src) c_fsl++;
                if (ok) { c_sent++; if (cm != 0) c_clip++; }
                if (ok) { last_v = true; last_tag = ap_uint<15>(s_frame) * 20 + s_slot; }
                S = pend_hdr ? ap_uint<4>(HP0) : ap_uint<4>(IDLE);
                pend_hdr = false;
            }
        }
        if (done && o_i < 6) o_i++;
        break;
    }
    default: S = IDLE; break;
    }
    slots = c_slots; sent = c_sent; late = c_late; early = c_early; fmt = c_fmt; rejected = c_rej; clips = c_clip;
    orphan = c_orph;
    dup = c_dup;
    f_slots = c_fsl; f_late = c_flate;
    ap_uint<32> s = 0; s(3, 0) = S; s(7, 4) = s_di; s(15, 8) = s_acc; s(18, 16) = s_verd; s[24] = src;
    state = s;
}
