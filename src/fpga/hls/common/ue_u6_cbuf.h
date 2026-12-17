// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u6_cbuf.h: The CORESET buffer between ue_cbtap (writer) and ue_pdcch_cbrd (reader).
// CORESET buffer: shared definitions of the writer (ue_pdcch_cbuf; on the board ue_cbtap) and the reader
// (ue_pdcch_cbrd). The pair follows RE ring (ue_rering writes, ue_pdsch_rd reads; the memory sits between them in the
// block design): here the memory is block RAM, 2 slots x 3 symbols x 3276 REs x 32 bit = 17.5 BRAM36, one write port
// (the writer) and one read port (the reader).: the tag also carries the frame, as ring tags do, and the reader's
// command carries the job's frame (5 low bits), so the reader can tell "slot 12 of this frame" from "slot 12 of an
// older one".
#ifndef UE_U6_CBUF_H
#define UE_U6_CBUF_H
#include "ue_u6.h"
#include <ap_axi_sdata.h>
typedef ap_axiu<32, 19, 0, 0> u6_tap_t;
#define CB_NRE 3276
#define CB_BANK (3 * CB_NRE)              // one slot: symbols 0..2
#define CB_DEPTH (2 * CB_BANK)            // bank = slot & 1
// tag of a bank: valid [31] | complete symbols [18:16] (bit l = symbol l) | frame [14:5] | slot [4:0]
// read command : symbol [3:0] | first RB [12:4] | n_rb [21:13] | slot [26:22] | frame [4:0] of the job [31:27]
void ue_pdcch_cbuf(hls::stream<u6_tap_t> &tap_in, ap_uint<32> mem[CB_DEPTH], ap_uint<32> &tag0, ap_uint<32> &tag1, ap_uint<32> &n_sym);
// status word: 0xC5 [31:24] | command index (frame [4:0] x 20 + slot, mod 640) [21:12] | symbol [11:8] | marked [4]
// (the slot already timed out) | symbol > 2 [3] | time-out [2] | late = bank holds a newer slot [1] | zero-filled [0]
// (= any of bits 1-4)
#define CB_LEAD_MAX 8
#define CB_ST_MAGIC 0xC5
enum { CB_ST_ZERO = 1, CB_ST_LATE = 2, CB_ST_TMO = 4, CB_ST_SKIP = 8, CB_ST_MARK = 16 };
// see ue_pdcch_cbrd.cpp
void ue_pdcch_cbrd(hls::stream<u6_w32> &rd_cmd, hls::stream<u6_re_t> &re_out, ap_uint<32> mem[CB_DEPTH], ap_uint<32> tag0,
                   ap_uint<32> tag1, ap_uint<20> tmo, ap_uint<1> re_afull, ap_uint<32> &n_miss, ap_uint<32> &n_rd,
                   ap_uint<32> &n_late, hls::stream<u6_w32> &rd_sts, ap_uint<1> rs_afull, ap_uint<32> &n_tmo);
#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)   // (UE_NO_COMPAT: Vitis co-simulation of the top)
// the status words are dropped, rs_afull is 0 (ue_pdcch_cbrd.cpp, end of file)
void ue_pdcch_cbrd(hls::stream<u6_w32> &rd_cmd, hls::stream<u6_re_t> &re_out, ap_uint<32> mem[CB_DEPTH], ap_uint<32> tag0,
                   ap_uint<32> tag1, ap_uint<20> tmo, ap_uint<1> re_afull, ap_uint<32> &n_miss, ap_uint<32> &n_rd,
                   ap_uint<32> &n_late);
#endif
#endif
