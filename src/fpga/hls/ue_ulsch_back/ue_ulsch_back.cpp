// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulsch_back.cpp: PUSCH encoder back: rate matching and interleaving of the encoded code blocks.
// In plain words. The LDPC encoder (SD-FEC) returns one code block after the other; this block selects the bits to send and
// interleaves them (rate matching, TS 38.212). Two halves work at the same time on a two-bank memory:
//   W  write: one encoded block (128-bit beats, bit n of the codeword in beat n / 128, bit n % 128) becomes the compacted circular
//      buffer w = codeword bits [2Zc, K-F) ++ [K, 2Zc+Ncb), i.e. without the filler bits, in 128-bit words
//   R  read: Qm cursors j start at k0' + j * (E / Qm) (mod Lw = Ncb - F) and read w around the circle into bit FIFOs (one
//      memory read per clock, the emptiest cursor first). Every clock 8 modulation symbols leave: f[i * Qm + j] = e[j * E / Qm + i],
//      packed LSB-first into the 64-bit words of f. The bits of all blocks of a codeword follow each other; TLAST on the last word.
// Parameters, one 128-bit beat per code block from dlsch_front: Lw [15:0], k0' [31:16], 2Zc [47:32], K-F [63:48], K [79:64],
// 2Zc+Ncb [95:80], E/Qm [114:96], Qm [118:115], last block [119], id [127:120]. k0' >= Lw wraps to k0' - Lw.
// The SD-FEC's STATUS words are read without waiting and their id sequence is checked.
// Free-running (ap_ctrl_none), II 1, 122.88 MHz.
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

typedef ap_axiu<128, 0, 0, 0> b128_t;
typedef ap_axiu<64, 0, 0, 0> b64_t;
static const int WDEPTH = 256;            // >= ceil(25344 / 128) = 198 words per bank

void ue_ulsch_back(hls::stream<b128_t> &par, hls::stream<b128_t> &dout, hls::stream<ap_uint<40> > &status, hls::stream<b64_t> &f,
                ap_uint<32> now,
                ap_uint<32> &cbs_w, ap_uint<32> &cbs_r, ap_uint<32> &cws, ap_uint<32> &words_out, ap_uint<32> &short_cb,
                ap_uint<32> &bad_par, ap_uint<32> &stall_out, ap_uint<32> &statuses, ap_uint<32> &id_mismatch,
                ap_uint<32> &t_end, ap_uint<32> &state)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=par
#pragma HLS INTERFACE mode=axis port=dout
#pragma HLS INTERFACE mode=axis port=status
#pragma HLS INTERFACE mode=axis port=f
#pragma HLS INTERFACE mode=ap_none port=now
#pragma HLS INTERFACE mode=s_axilite port=cbs_w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cbs_r bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cws bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=words_out bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=short_cb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=bad_par bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=stall_out bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=statuses bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=id_mismatch bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=t_end bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS PIPELINE II = 1 style = flp

    static ap_uint<128> wmem[2 * WDEPTH];
#pragma HLS BIND_STORAGE variable = wmem type = ram_s2p impl = bram latency = 2
#pragma HLS DEPENDENCE variable = wmem inter false
    static bool full[2] = {false, false};
    static ap_uint<128> parq[2];
    static ap_uint<32> c_w = 0, c_r = 0, c_cw = 0, c_words = 0, c_short = 0, c_bad = 0, c_stall = 0;
    // SD-FEC STATUS (one 40-bit word per block, id [31:24]): drained every tick, never waited on; the ids must follow the
    // control words' id sequence (dlsch_front: code-block counter mod 256)
    static ap_uint<32> c_st = 0, c_idm = 0, tick = 0, c_t1 = 0;   // tick: free-running, same clock/reset as dlsch_front's
    static ap_uint<8> exp_id = 0;
    {
        ap_uint<40> sw;
        if (status.read_nb(sw)) { if (sw(31, 24) != exp_id) c_idm++; exp_id = sw(31, 24) + 1; c_st++; }
    }

    // ------------------------------------------------------------------ W: DOUT -> compacted w
    // Registered stages: S1 reads a beat and computes the kept intervals [skip, K-F) and [K, 2Zc+Ncb) inside it;
    // S2 extracts both pieces; S3 joins them; S4 appends to the accumulator and writes full 128-bit words.
    static ap_uint<2> ws = 0;            // 0 idle, 1 run, 2 flush (after the pipeline drained), 3 drain a bad block
    static ap_uint<1> wb = 0;
    static ap_uint<128> pw;              // parameters of the block being written
    static ap_uint<16> base = 0;         // codeword bit index of the next beat
    static ap_uint<256> acc = 0;
    static ap_uint<9> accn = 0;
    static ap_uint<8> waddr = 0;
    static bool s1v = false, s1l = false, s2v = false, s2l = false, s3v = false, s3l = false;
    static ap_uint<128> s1x, s2a, s2b, s3d;
    static ap_uint<7> s1a1 = 0, s1a2 = 0;
    static ap_uint<8> s1n1 = 0, s1n2 = 0, s2n1 = 0, s2n2 = 0, s3n = 0;

    bool wr_en = false;
    ap_uint<9> wr_addr = 0;
    ap_uint<128> wr_data = 0;
    if (s3v) {
        ap_uint<256> a = acc | (ap_uint<256>(s3d) << accn);
        ap_uint<9> an = accn + s3n;
        if (an >= 128) {
            wr_en = true; wr_addr = (ap_uint<9>(wb) << 8) | waddr; wr_data = a(127, 0);
            waddr++; a >>= 128; an -= 128;
        }
        acc = a; accn = an;
        if (s3l) ws = 2;
    }
    s3v = s2v; s3l = s2l;
    if (s2v) { s3d = s2n1 ? ap_uint<128>(s2a | (s2b << s2n1)) : s2b; s3n = s2n1 + s2n2; }
    s2v = s1v; s2l = s1l;
    if (s1v) {
        ap_uint<128> m1 = ~(ap_uint<128>(-1) << s1n1), m2 = ~(ap_uint<128>(-1) << s1n2);
        if (s1n1 == 128) m1 = -1;
        if (s1n2 == 128) m2 = -1;
        s2a = (s1x >> s1a1) & m1; s2b = (s1x >> s1a2) & m2; s2n1 = s1n1; s2n2 = s1n2;
    }
    s1v = false; s1l = false;
    if (ws == 0) {
        b128_t p;
        if (!full[wb] && par.read_nb(p)) {
            ap_uint<16> skip = p.data(47, 32), fst = p.data(63, 48), fen = p.data(79, 64), wen = p.data(95, 80);
            bool ok = skip <= fst && fst <= fen && fen <= wen && wen - skip - (fen - fst) == p.data(15, 0) &&
                      p.data(15, 0) <= WDEPTH * 128 && p.data(15, 0) > 0;
            if (!ok) c_bad++;
            pw = p.data; base = 0; acc = 0; accn = 0; waddr = 0; ws = ok ? 1 : 3;
        }
    } else if (ws == 1 || ws == 3) {
        b128_t x;
        if (dout.read_nb(x)) {
            if (ws == 1) {
                ap_uint<16> skip = pw(47, 32), fst = pw(63, 48), fen = pw(79, 64), wen = pw(95, 80);
                ap_uint<17> lo = base, hi = ap_uint<17>(base) + 128;
                ap_uint<17> l1 = lo > skip ? lo : ap_uint<17>(skip), h1 = hi < fst ? hi : ap_uint<17>(fst);
                ap_uint<17> l2 = lo > fen ? lo : ap_uint<17>(fen), h2 = hi < wen ? hi : ap_uint<17>(wen);
                s1n1 = h1 > l1 ? ap_uint<8>(h1 - l1) : ap_uint<8>(0);
                s1n2 = h2 > l2 ? ap_uint<8>(h2 - l2) : ap_uint<8>(0);
                s1a1 = l1 - lo; s1a2 = l2 - lo; s1x = x.data; s1v = true; s1l = x.last;
                base += 128;
                if (x.last) { if (hi < wen) c_short++; ws = 2; }     // S4 confirms; ws 2 waits for the drain
            } else if (x.last) {
                ws = 0;
            }
        }
    } else if (ws == 2 && !s1v && !s2v && !s3v && !wr_en) {   // drained, and S4 did not write this tick: flush, hand the bank to R
        if (accn > 0) { wr_en = true; wr_addr = (ap_uint<9>(wb) << 8) | waddr; wr_data = acc(127, 0); }
        parq[wb] = pw; full[wb] = true; wb = !wb; c_w++; ws = 0;
    }
    if (wr_en) wmem[wr_addr] = wr_data;

    // ------------------------------------------------------------------ R: interleaved reads of w -> f
    // Fetch pipeline: tick t selects a cursor round-robin (fetch if its reserved count <= 128), issues the read
    // and reserves its bits (res); tick t+1 merges the word's bits into that cursor's FIFO at its arrived count (avl).
    // Consumption takes the low 8 bits of every FIFO (fixed shift), after the merge.
    static ap_uint<3> rs = 0;            // 0 idle, 1 mod, 2 init, 3 run, 4 flush
    static ap_uint<1> rb = 0;
    static ap_uint<16> Lw = 0, step = 0, cur = 0;
    static ap_uint<19> rem = 0;          // symbols left in this block
    static ap_uint<4> Qm = 0, ji = 0;
    static bool lastcb = false;
    static ap_uint<20> dq;               // E/Qm being reduced mod Lw (restoring division, one bit per tick)
    static ap_uint<5> dbit = 0;
    static ap_uint<16> q[8];
    static ap_uint<256> fifo[8];
    static ap_uint<9> res[8], avl[8];
#pragma HLS ARRAY_PARTITION variable = q complete
#pragma HLS ARRAY_PARTITION variable = fifo complete
#pragma HLS ARRAY_PARTITION variable = res complete
#pragma HLS ARRAY_PARTITION variable = avl complete
    static bool p_v = false;             // a fetch in flight (issued last tick)
    static ap_uint<3> p_j = 0, rr = 0;
    static ap_uint<7> p_off = 0;
    static ap_uint<8> p_n = 0;
    static ap_uint<9> p_addr = 0;
    static ap_uint<128> oacc = 0;
    static ap_uint<8> ocnt = 0;
    static ap_uint<64> pend = 0;
    static bool pend_v = false;
    static ap_uint<128> word_q = 0;
    static bool q_v = false;
    static ap_uint<3> q_j = 0;
    static ap_uint<7> q_off = 0;
    static ap_uint<8> q_n = 0;

    bool can_emit = !f.full();
    if (rs == 0) {
        if (full[rb]) {
            ap_uint<128> p = parq[rb];
            Lw = p(15, 0); cur = p(31, 16) >= p(15, 0) ? ap_uint<16>(p(31, 16) - p(15, 0)) : ap_uint<16>(p(31, 16)); dq = p(114, 96); Qm = p(118, 115); lastcb = p[119]; rem = p(114, 96);
            step = 0; dbit = 19; rs = 1;
        }
    } else if (rs == 1) {                // step = (E/Qm) mod Lw: restoring division, bit dbit
        ap_uint<36> t = ap_uint<36>(Lw) << dbit;
        if (dq >= t) dq -= t;
        if (dbit == 0) { step = dq; ji = 0; rs = 2; } else dbit--;
    } else if (rs == 2) {                // cursor j = k0' + j*step mod Lw
        q[ji] = cur; res[ji] = 0; avl[ji] = 0; fifo[ji] = 0;
        ap_uint<17> nx = ap_uint<17>(cur) + step;
        cur = nx >= Lw ? ap_uint<16>(nx - Lw) : ap_uint<16>(nx);
        p_v = false; q_v = false; rr = 0;
        if (ji == Qm - 1) rs = 3; else ji++;
    } else if (rs == 3) {
        // stage 3: merge the word that was read last tick into word_q (registered BRAM output)
        ap_uint<128> mk = ~(ap_uint<128>(-1) << q_n);
        if (q_n == 128) mk = -1;
        ap_uint<128> chunk = (word_q >> q_off) & mk;
        const bool m_v = q_v; const ap_uint<3> m_j = q_j; const ap_uint<8> m_n = q_n;
        // stage 2: read the word of the fetch issued last tick into the register
        word_q = wmem[p_addr]; q_v = p_v; q_j = p_j; q_off = p_off; q_n = p_n;
        // consumption decision on the arrived counts before this tick's merge
        ap_uint<4> ns = rem < 8 ? ap_uint<4>(rem) : ap_uint<4>(8);
        bool have = true;
        for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
            if (j < Qm && avl[j] < ns) have = false;
        }
        bool cons = have && ocnt < 64 && rem > 0;
        // f bits of 8 symbols: bit t*Qm + j = fifo_j[t]; one fixed pattern per Qm
        ap_uint<64> g2 = 0, g4 = 0, g6 = 0, g8 = 0;
        for (int t = 0; t < 8; t++) {
#pragma HLS UNROLL
            for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
                if (j < 2) g2[t * 2 + j] = fifo[j][t];
                if (j < 4) g4[t * 4 + j] = fifo[j][t];
                if (j < 6) g6[t * 6 + j] = fifo[j][t];
                g8[t * 8 + j] = fifo[j][t];
            }
        }
        ap_uint<64> g = Qm == 2 ? g2 : Qm == 4 ? g4 : Qm == 6 ? g6 : g8;
        ap_uint<7> gn = ns * Qm;
        ap_uint<64> gm = ~(ap_uint<64>(-1) << gn);
        if (gn == 64) gm = -1;
        g &= gm;
        // stage 1: round-robin cursor; it fetches if its FIFO has room for up to 128 more bits
        ap_uint<3> js = rr;
        rr = (rr + 1 == Qm) ? ap_uint<3>(0) : ap_uint<3>(rr + 1);
        bool fetch = res[js] <= 128 && rem > 0;
        ap_uint<16> qq = q[js];
        ap_uint<17> nb = (ap_uint<17>(qq) | 127) + 1;               // next 128-bit boundary
        ap_uint<8> avail = nb < Lw ? ap_uint<8>(nb - qq) : ap_uint<8>(Lw - qq);
        for (int j = 0; j < 8; j++) {
#pragma HLS UNROLL
            ap_uint<256> fj = fifo[j];
            ap_uint<9> aj = avl[j], rj = res[j];
            if (m_v && m_j == j) { fj |= ap_uint<256>(chunk) << aj; aj += m_n; }
            if (cons) { fj >>= 8; aj -= ns; rj -= ns; }
            if (fetch && js == j) rj += avail;
            fifo[j] = fj; avl[j] = aj; res[j] = rj;
        }
        if (fetch) q[js] = nb < Lw ? ap_uint<16>(nb) : ap_uint<16>(0);
        p_v = fetch; p_j = js; p_off = qq(6, 0); p_n = avail; p_addr = (ap_uint<9>(rb) << 8) | qq(14, 7);
        ap_uint<128> oa = oacc; ap_uint<8> oc = ocnt;
        if (cons) { oa |= ap_uint<128>(g) << oc; oc += gn; rem -= ns; }
        if (oc >= 64 && (!pend_v || can_emit)) {
            if (pend_v) { b64_t w; w.data = pend; w.keep = -1; w.strb = -1; w.last = 0; f.write(w); c_words++; }
            pend = oa(63, 0); pend_v = true; oa >>= 64; oc -= 64;
        } else if (oc >= 64) c_stall++;
        oacc = oa; ocnt = oc;
        if (cons && rem == 0) {          // block done
            full[rb] = false; rb = !rb; c_r++;
            rs = lastcb ? 4 : 0;
        }
    } else if (rs == 4) {                // end of the codeword: drain pend and oacc, TLAST on the last word
        if (can_emit) {
            if (pend_v) {
                b64_t w; w.data = pend; w.keep = -1; w.strb = -1; w.last = (ocnt == 0); f.write(w); c_words++;
                if (ocnt == 0) c_t1 = now;   // the frame clock at the codeword's last f word
                pend_v = false;
                if (ocnt > 0) { pend = oacc(63, 0); pend_v = true; oacc >>= 64; ocnt = ocnt > 64 ? ap_uint<8>(ocnt - 64) : ap_uint<8>(0); }
                else { c_cw++; rs = 0; }
            } else if (ocnt > 0) {
                pend = oacc(63, 0); pend_v = true; oacc >>= 64; ocnt = ocnt > 64 ? ap_uint<8>(ocnt - 64) : ap_uint<8>(0);
            } else { c_cw++; rs = 0; }
        } else c_stall++;
    }

    cbs_w = c_w; cbs_r = c_r; cws = c_cw; words_out = c_words; short_cb = c_short; bad_par = c_bad; stall_out = c_stall; statuses = c_st; id_mismatch = c_idm; tick++; t_end = c_t1;
    state = (ap_uint<32>(rs) << 4) | (ap_uint<32>(ws) << 0) | (ap_uint<32>(full[0]) << 8) | (ap_uint<32>(full[1]) << 9);
}
