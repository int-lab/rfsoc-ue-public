// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u7.h: Formats shared by the uplink cores.
// Formats of the uplink cores. The PUSCH cores keep the O-DU formats (dlsch_front's PDSCH_CW job,
// ue_pusch_map's PDSCH_MAP job and GRID jobs; the UL job parser translates PUSCH_CW 0x41 / PUSCH_MAP 0x42 into them).
//
// RE word (ue_pucch, ue_srs -> ue_ulcomp): {last [48], symbol l [47:44], subcarrier k [43:32] (natural layout, 0 = the
//   carrier's lowest subcarrier), Q [31:16], I [15:0]}; TLAST (= bit 48) on the PDU's last RE.
// PUCCH descriptor (type 0x43, 3 words after the header word; ue_pucch input, TLAST on word 2):
//   w0: format [1:0], slot [6:2], start symbol [10:7], symbols [14:11], freq hop [15], group hop [16], sequence hop [17],
//       initial CS m0 [21:18], m_cs [25:22] (F0), OCC index [28:26] (F1), n_bit [33:29], PRB (BWP start + start PRB)
//       [42:34], second-hop PRB (+ BWP start) [51:43], n_PRB (F2) [56:52]
//   w1: payload [31:0], hopping id [41:32], RNTI [57:42]
//   ue_ulcomp for the PUSCH grid, from the UL slot word: gain_q610 below, 0x400 = identity. PRACH descriptor (type
// 0x44, ue_prach input, 3 words): w0: root slot in the X_u table [5:0], preamble shift [15:8] (cyclic shift in
// samples, N_CS * (preamble mod (N_ZC / N_CS))), start bin k (after the wrap, x K + k_bar) [27:16], dftlen code
// [29:28] (0 = 4096, 1 = 2048, 2 = 1024), N_ZC is 139 (short formats only); w1: Ncp [15:0], copies [19:16],
// prach_start [35:20] (sample offset in the slot)
#ifndef UE_U7_H
#define UE_U7_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
typedef ap_axiu<64, 0, 0, 0> u7w_t;
typedef ap_uint<64> re_t;
static inline re_t mk_re(ap_uint<4> l, ap_uint<12> k, ap_int<16> i, ap_int<16> q, bool last) {
#pragma HLS INLINE
    re_t w = 0;
    w(15, 0) = ap_uint<16>(i); w(31, 16) = ap_uint<16>(q); w(43, 32) = k; w(47, 44) = l; w[48] = last;
    return w;
}
// g = 0x400 gives y = x exactly
static inline ap_int<16> gain_q610(ap_int<16> x, ap_uint<16> g) {
#pragma HLS INLINE
    ap_int<34> y = (ap_int<34>(x) * ap_int<18>(g) + 512) >> 10;
    return y > 32767 ? ap_int<16>(32767) : y < -32768 ? ap_int<16>(-32768) : ap_int<16>(y);
}
#endif
