// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u6.h: Types shared by the PDCCH cores.
// (PDCCH blind decoding in the fabric): shared types of the HLS cores. Chain (all streams are narrow, <= 128 bits;
// every core is a sequential ap_ctrl_hs block that handles one unit per start and waits on its first stream read, so
// ap_start can be tied high)
//
//   RE symbol --> ue_pdcch_est --LLR--> ue_pdcch_cand --d~--> ue_polar_sc --u^--> ue_polar_ctl --result--> ue_pdcch_ctl
//                      ^                     ^                     ^   (info set)      |    ^                    |
//                      +------ commands -----+---------------------+-------------------+----+---- job in, DCI records out
#ifndef UE_U6_H
#define UE_U6_H
#include <ap_int.h>
#include <hls_stream.h>

typedef ap_int<16> u6_s16;
typedef ap_uint<32> u6_w32;
// d~ (polar decoder input): 8 values per beat, value p of the code block in bits [16 (p % 8) + 15 : 16 (p % 8)]
typedef ap_uint<128> u6_d8_t;
// LLRs of one RE: I in bits [5:0], Q in bits [11:6] (two's complement, clipped to [-32, 31]); 4 REs per beat
typedef ap_uint<48> u6_llr4_t;
// one RE of the frequency grid: I in [15:0], Q in [31:16]
typedef ap_uint<32> u6_re_t;

// ---- ue_polar_ctl request (one per decode): A = payload bits (12..64 used), alc = log2(aggregation level)
static inline u6_w32 u6_polar_req(int A, int alc) { return u6_w32((alc << 8) | A); }
// ---- ue_polar_ctl result: payload (OAI's out[0]) [63:0], crc ^ rxcrc [87:64], flags [95:88] (bit 0: the (A, AL)
//      parameter set was computed for this decode = cache miss)
typedef ap_uint<96> u6_res_t;

// ---- ue_pdcch_est command (one per CORESET symbol), 3 words of 32 bits
//   w0: n_rb [8:0] (CORESET size in RB, <= 270, multiple of 6) | pil_rb [24:16] (first pilot RB of the sequence =
//       dmrs_ref + rb_offset of OAI)
//   w1: c_init of the DMRS Gold sequence (31 bits)
//   w2: reserved 0
// ---- ue_pdcch_cand command words (type in [31:28] of the first word)
enum { U6_CAND_LOAD = 1, U6_CAND_DEC = 2 };
//   LOAD (1 word): n_re [13:0] = REs (n_rb * 9) of the symbol that follows on llr_in | sym [17:16] = symbol of the
//        occasion (0..2): the LLR buffer row
//   DEC  (4 words):
//     w0: type | alc [2:0] | cce [15:8] | A [22:16]
//     w1: n_rb [8:0] | dur [11:10] (1..3) | Lb [14:12] (REG bundle size; 0 = not interleaved) | R [18:16] | nshift [28:19]
//     w2: c_init of the descrambling sequence (31 bits)
//     w3: reserved 0
#endif
