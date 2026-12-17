// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_polar_ctl.cpp: PDCCH: polar code parameters, information bits, CRC.
// ue_polar_ctl: polar parameters per (A, AL), information extraction, CRC24C with 24 leading ones.
// OAI reference: nr_polar_params (nrPolar_tools/nr_polar_init.c), nr_polar_info_extraction_from_u and the CRC
// part of polar_decoder_int16 (nr_polar_decoder.c:609-821). The INFO loop, the input interleaver and the CRC
// polynomial are those of our DCI encoder for the gNB side, which is bit-exact to OAI's encoder.
//
// In plain words. For every decode the candidate loop sends (A = DCI size, AL). This block
//   1. looks the pair up in a 16-entry cache; if it is new, it computes the polar parameters once (the cost is paid
//      at the first use only; the cache survives across slots):
//        N = 128 / 256 / 512, the rate-matching mode, the information set, the list of these positions in rising
//        order, and where each of them goes after the input de-interleaver
//   2. sends N and the information set to the decoder (ue_polar_sc) and waits for the decided bits u^;
//   3. picks the K information bits out of u^, undoes the interleaver, computes CRC24C over 24 ones + the A payload
//      bits and returns the payload and crc ^ (received CRC). The candidate loop compares this word with the RNTI: a
//      DCI is found if and only if they are equal (the upper 8 bits must be zero), as OAI does (dci_nr.c:497).
//      Sequential block (ap_ctrl_hs), one decode per start.
#include "../common/ue_u6.h"
#include "../common/u6_tables.h"

#ifndef __SYNTHESIS__
long upc_cycles = 0;       // bench: clock estimate of the last call
ap_uint<512> upc_info;     // bench: information set of the last call
int upc_n, upc_K;
void (*upc_sc_hook)() = 0;
#endif

#define UPC_NC 16          // cache entries
#define UPC_KMAX 88

void ue_polar_ctl(hls::stream<u6_w32> &req_in, hls::stream<u6_w32> &cfg_out, hls::stream<u6_w32> &u_in,
                  hls::stream<u6_res_t> &res_out) {
#pragma HLS INTERFACE axis port = req_in
#pragma HLS INTERFACE axis port = cfg_out
#pragma HLS INTERFACE axis port = u_in
#pragma HLS INTERFACE axis port = res_out
    // volatile, so that the invalidate below stays a store of its own
    static volatile unsigned short ckey[UPC_NC];   // valid [10] | alc [9:7] | A [6:0]
#pragma HLS ARRAY_PARTITION variable = ckey complete
    static ap_uint<4> cn[UPC_NC];
#pragma HLS ARRAY_PARTITION variable = cn complete
    static ap_uint<32> cinfo[UPC_NC * 16];
    static ap_uint<9> cpos[UPC_NC * 128];   // per information position k: the position
    static ap_uint<7> ctg[UPC_NC * 128];    // per information position k: its bit in OAI's B (K - 1 - PI(k))
    static ap_uint<4> cnext = 0;

    const u6_w32 rq = req_in.read();
    const ap_uint<7> A = rq(6, 0);
    const ap_uint<3> alc = rq(10, 8);
    const ap_uint<8> K = ap_uint<8>(A) + 24;
    const ap_uint<11> key = (ap_uint<1>(1), alc, A);
#ifndef __SYNTHESIS__
    upc_cycles = 3;
#endif
    bool hit = false;
    ap_uint<4> e = 0;
    for (int i = 0; i < UPC_NC; i++) {
#pragma HLS UNROLL
        if (ckey[i] == (unsigned short)key.to_uint()) { hit = true; e = i; }
    }

    if (!hit) {
        e = cnext;
        cnext++;
        ckey[e] = 0;   // invalid while its tables are rewritten (a stage reset mid-fill must not leave the old key valid)
        // ---- mother code size and rate-matching mode, as in the O-DU's PDCCH encoder
        const ap_uint<11> E = ap_uint<11>(108) << alc;
        const ap_uint<4> ce = 7 + alc;                              // ceil(log2 E): 108 -> 7 ... 1728 -> 11
        const ap_uint<4> n1 = (8 * E <= 9 * (ap_uint<14>(1) << (ce - 1)) && 16 * K < 9 * E) ? ap_uint<4>(ce - 1) : ce;
        const ap_uint<4> n2 = K <= 16 ? 7 : K <= 32 ? 8 : K <= 64 ? 9 : 10;   // ceil(log2 (8 K)), R_min = 1/8
        ap_uint<4> n = n1 < n2 ? n1 : n2;
        if (n > 9) n = 9;
        if (n < 5) n = 5;
        const ap_uint<10> N = ap_uint<10>(1) << n;
        const ap_uint<5> B = N >> 5;
        const bool rep = E >= N, punct = !rep && 16 * K <= 7 * E;
        ap_uint<10> T = 0;
        if (punct) T = (4 * E >= 3 * N) ? ap_uint<10>((3 * N - 2 * E + 3) / 4) : ap_uint<10>((9 * N - 4 * E + 15) / 16);
        ap_uint<32> infw[16];                                       // the information set, 32 positions per word
#pragma HLS ARRAY_PARTITION variable = infw complete
        for (int b = 0; b < 16; b++) {
#pragma HLS UNROLL
            infw[b] = 0;
        }
        ap_uint<8> got = 0;
    INFO:
        for (int i = 1023; i >= 0; i--) {                           // from the most reliable position down
#pragma HLS PIPELINE II = 1
#ifndef __SYNTHESIS__
            upc_cycles++;
#endif
            const ap_uint<10> q = Q1024[i];
            const ap_uint<10> blk = q >> (n - 5), off = q & (B - 1);
            const ap_uint<10> nn = (ap_uint<10>(PSUBINV[blk(4, 0)]) << (n - 5)) | off;   // position after sub-block interleaving
            bool ex = q >= N;
            if (!rep) {
                if (punct) ex = ex || nn < N - E || q < T;
                else ex = ex || nn >= E;
            }
            if (!ex && got < K) {
                infw[q(8, 5)] = infw[q(8, 5)] | (ap_uint<32>(1) << q(4, 0));
                got++;
            }
        }
        // ---- information positions in rising order
        ap_uint<8> k = 0;
        ap_uint<32> sh = 0;
    POS:
        for (int q = 0; q < 512; q++) {
#pragma HLS PIPELINE II = 1
            if (q >= N) break;
#ifndef __SYNTHESIS__
            upc_cycles++;
#endif
            if ((q & 31) == 0) { sh = infw[q >> 5]; cinfo[(ap_uint<8>(e) << 4) | (q >> 5)] = infw[q >> 5]; }
            if (sh[0]) { cpos[(ap_uint<11>(e) << 7) | k(6, 0)] = q; k++; }
            sh >>= 1;
        }
        // ---- input interleaver: the k-th information bit is c'_k = c_PI(k); OAI stores c_j at bit K - 1 - j
        k = 0;
    IL:
        for (int m = 0; m < 164; m++) {
#pragma HLS PIPELINE II = 1
#ifndef __SYNTHESIS__
            upc_cycles++;
#endif
            const ap_uint<8> p = PIMAX[m];
            if (p >= 164 - K) {
                const ap_uint<8> j = p - (164 - K);
                ctg[(ap_uint<11>(e) << 7) | k(6, 0)] = ap_uint<7>(K - 1 - j);
                k++;
            }
        }
        ckey[e] = (unsigned short)key.to_uint();
        cn[e] = n;
    }
    const ap_uint<4> n = cn[e];
    const ap_uint<5> nblk = ap_uint<5>(1) << (n - 5);

    // ---- to the decoder: n, then the information set
    cfg_out.write(u6_w32(n));
CFGO:
    for (int b = 0; b < 16; b++) {
#pragma HLS PIPELINE II = 1
        if (b >= nblk) break;
        cfg_out.write(cinfo[(ap_uint<8>(e) << 4) | b]);
#ifndef __SYNTHESIS__
        upc_cycles++;
        upc_info(32 * b + 31, 32 * b) = cinfo[(ap_uint<8>(e) << 4) | b];
#endif
    }
#ifndef __SYNTHESIS__
    upc_n = n; upc_K = K;
#endif
#ifndef __SYNTHESIS__
    if (upc_sc_hook) upc_sc_hook();        // C simulation: run the decoder here (the RTL blocks run side by side)
#endif
    // ---- decided bits back
    ap_uint<32> uw[16];
#pragma HLS ARRAY_PARTITION variable = uw complete
UIN:
    for (int b = 0; b < 16; b++) {
#pragma HLS PIPELINE II = 1
        if (b >= nblk) break;
        uw[b] = u_in.read();
#ifndef __SYNTHESIS__
        upc_cycles++;
#endif
    }
    // ---- information extraction (nr_polar_info_extraction_from_u): bit K - 1 - PI(k) of B = u^[position k]
    ap_uint<UPC_KMAX> Bb = 0;
EXT:
    for (int k = 0; k < UPC_KMAX; k++) {
#pragma HLS PIPELINE II = 1
        if (k >= K) break;
        const ap_uint<9> pos = cpos[(ap_uint<11>(e) << 7) | k];
        const ap_uint<7> tg = ctg[(ap_uint<11>(e) << 7) | k];
        Bb[tg] = uw[pos(8, 5)][pos(4, 0)];
#ifndef __SYNTHESIS__
        upc_cycles++;
#endif
    }
    // ---- CRC24C over 24 ones + a_0 .. a_(A-1); a_j = bit K - 1 - j of B
    ap_uint<24> reg = U6_CRC24C_ONES;
    ap_uint<UPC_KMAX> bs = Bb << (UPC_KMAX - K);                    // a_0 at the top
CRC:
    for (int j = 0; j < 64; j++) {
#pragma HLS PIPELINE II = 1
        if (j >= A) break;
        const ap_uint<1> fb = reg[23] ^ bs[UPC_KMAX - 1];
        bs <<= 1;
        reg = (reg << 1) ^ (fb ? ap_uint<24>(0xB2B117) : ap_uint<24>(0));
#ifndef __SYNTHESIS__
        upc_cycles++;
#endif
    }
    const ap_uint<24> syn = reg ^ ap_uint<24>(Bb(23, 0));
    u6_res_t r = 0;
    r(63, 0) = ap_uint<64>(Bb >> 24);
    r(87, 64) = syn;
    r[88] = !hit;
    res_out.write(r);
#ifndef __SYNTHESIS__
    upc_cycles += 6 + 2 * 5;   // result write, loop entries
#endif
}
