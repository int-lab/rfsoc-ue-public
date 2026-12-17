// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_rering.h: Resource-element ring: layout and rules.
// In plain words. OAI supports only K0 = 0: the PDSCH job of a slot arrives after the slot's REs started to arrive.
// So every DL slot's REs are kept for a while: 3 slot banks in URAM (3 x 14 symbols x 3276 REs x 32 bit = 18 URAM).
// Front end sends each OFDM symbol as two packets (80-byte header + payload, 64-bit beats, TLAST at the end of each
// packet): first the upper half of the REs (RE half .. 2 half - 1), then the lower half (RE 0 .. half - 1). This
// block reads the header (frame, slot, symbol, first RE, RE count), writes the payload REs into the bank of the slot
// (a new slot takes the next bank, round robin, and its tag at once), and marks a symbol complete only when BOTH
// halves arrived whole. A packet dropped (its FIFO was full; the next packet has GAP_BEFORE) therefore leaves its
// symbol incomplete: the reader sees the missing symbol in the tag instead of reading stale REs. Free-running tick
// function (ap_ctrl_none, II = 1): one call = one clock; one ring write per clock, so a payload beat (2 REs) takes 2
// clocks, a header beat 1 clock.
//
//   pk_in: pkt_t (ap_axiu<64>): byte 0 of the packet in bits 7:0, TLAST on a packet's last beat. Header (10 beats,
//           little-endian UQ1 fields): magic 0x5155 @42, version @44, type 0x10 (RE_DL) @45, flags @46 (b0
//           GAP_BEFORE, b2 upper half, b3 lower half (= last of symbol), b6 FFT overflow), nsamps (REs in the packet)
//           @48, seq @50, aux0 @54 = {symbol [18:15], slot [14:10], sfn [9:0]}, aux1 @66 = {N_RE [31:16], first RE
//           [15:0]}.
//           Payload: 2 REs per beat, RE {Q [31:16], I [15:0]} (OAI c16), the lower RE index in bits 31:0.
//   ring  : write port (ap_memory, URAM outside): address bank * 45864 + symbol * 3276 + RE.
//   tag0..2: {valid [31], symbols complete [29:16] (bit l = both halves of symbol l written), frame [14:5], slot [4:0]}.
//   rd_busy [2:0]: bank(s) a reader is using. A new slot that takes such a bank is counted in ovw_busy.
//   The block design drives it from the glue u9_ringclr (d8, registered): (grid_v 0 and replay_mode 0) or FAB_RST
//           RING (ue_jobdmx rst_o[4], 32 clocks). The symbol it completes lands on a cleared tag (harmless). counters
//           (clear on a clr_seq change): n_slots, n_sym (symbols completed), n_re (REs written), ovw_busy, seq_err (a
//           packet whose TLAST does not come after exactly nsamps / 2 payload beats, or a TLAST inside the header),
//           n_pkt (RE_DL packets taken), n_gap (packets with GAP_BEFORE), n_ovf (FFT overflow flags), n_bad (packets
//           refused: not UQ1 RE_DL, or symbol / RE range outside the ring; skipped to their TLAST), n_clr.
#ifndef UE_RERING_H
#define UE_RERING_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#define RR_NRE 3276
#define RR_BANK (14 * RR_NRE)       // 45 864 words
#define RR_NBANK 3
#define RR_DEPTH (RR_NBANK * RR_BANK)
#define RR_HB 10                    // header beats (80 bytes)
#define UE_RERING_V12 1
typedef ap_axiu<64, 0, 0, 0> rr_pkt_t;   // pkt_t
void ue_rering(hls::stream<rr_pkt_t> &pk_in, ap_uint<32> ring[RR_DEPTH], ap_uint<3> rd_busy, ap_uint<1> clr,
               ap_uint<32> clr_seq, ap_uint<32> &tag0, ap_uint<32> &tag1, ap_uint<32> &tag2, ap_uint<2> &wr_bank,
               ap_uint<32> &n_slots, ap_uint<32> &n_sym, ap_uint<32> &n_re, ap_uint<32> &ovw_busy, ap_uint<32> &seq_err,
               ap_uint<32> &n_pkt, ap_uint<32> &n_gap, ap_uint<32> &n_ovf, ap_uint<32> &n_bad, ap_uint<32> &n_clr);
#ifndef __SYNTHESIS__
static inline void ue_rering(hls::stream<rr_pkt_t> &pk_in, ap_uint<32> ring[RR_DEPTH], ap_uint<3> rd_busy,
                             ap_uint<32> clr_seq, ap_uint<32> &tag0, ap_uint<32> &tag1, ap_uint<32> &tag2,
                             ap_uint<2> &wr_bank, ap_uint<32> &n_slots, ap_uint<32> &n_sym, ap_uint<32> &n_re,
                             ap_uint<32> &ovw_busy, ap_uint<32> &seq_err, ap_uint<32> &n_pkt, ap_uint<32> &n_gap,
                             ap_uint<32> &n_ovf, ap_uint<32> &n_bad) {
    ap_uint<32> nc;
    ue_rering(pk_in, ring, rd_busy, 0, clr_seq, tag0, tag1, tag2, wr_bank, n_slots, n_sym, n_re, ovw_busy, seq_err,
              n_pkt, n_gap, n_ovf, n_bad, nc);
}
#endif
#endif
