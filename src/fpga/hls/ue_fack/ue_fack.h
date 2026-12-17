// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_fack.h: F-ACK: formats and limits.
// tbev (a copy of ue_pdsch_dec_ctl's TB record, kind 1 only), 64 bit:
//   [31:0] handle (= the PDSCH job tag), [41:32] frame, [46:42] slot, [51:47] pid field, [52] nack, [53] stale,
//   [57:54] reject reason, [58] abort, [59] all-zero, [60] kind == 1, [63:61] 0
// uci (UQ1 0x1D through ue_jobdmx lane l_uci), 64 bit + TLAST on the last word:
//   h0 [7:0] 0x46, [15:8] n_words after h0 (= 4 + nb), [19:16] nb (0..8), [29:20] frame, [34:30] slot, [38:35] S_b,
//      [54:39] host sequence number
//   h1 [31:0] off (signed rf ticks: air of S_b relative to the slot's grid start, in [-spslot, spslot), else FMT),
//      [47:32] F0 LUT (4 x 4 bit)
//   w0, w1, w2 = the 0x43 PUCCH descriptor (ue_u7.h) with every bound bit 0
//   b_i [31:0] tag, [41:32] PDSCH frame, [46:42] PDSCH slot, [51:47] pid, [55:52] pos (payload bit), [57:56] src
//      (0 const NACK, 1 const ACK, 2 bound, 3 invalid)
// breq (composer -> ue_fack) 32 bit: [9:0] frame, [14:10] slot, [18:15] symbol l being read out (res_sym..13)
// ba (ue_fack -> composer) 64 bit: [9:0] frame, [14:10] slot, [18:15] l, [20:19] n_pdu (0 / 1), [23:21] reason (0 bound,
//   1 no entry by t_h, 2 entry starts at a later symbol, 3 off, 4 request more than w_max before t_b or a held request
//   whose t_h is > 16 slots ahead), [31:24] 0; a bound answer (n_pdu 1) also carries the composer's side-buffer window
//   bases from the descriptor: [43:32] k-base of symbol S_b (12 PRB), [55:44] k-base of S_b + 1
//   (F0 with hopping: 12 second-hop PRB, else = [43:32]), [56] 1 = bases valid; [63:57] 0. n_pdu 0: [63:24] 0.
// A UCI entry whose PUCCH is longer than 2 symbols is refused (FMT) in every format.
// A request that finds NO entry for its (frame, slot) is held until the nominal bind time of its symbol, t_h = grid start
//   of (frame, slot) + sym_start(l) - t_adv - bind_lead (sym_start in 122.88 MHz ticks: 0, then 4448 + 4384 (l - 1)); an
//   entry for (frame, slot) that becomes valid meanwhile is handled as at intake (S_b = l: bind as usual, counted
//   n_wait_bind; S_b != l: answered at once); at t_h it is answered n_pdu 0, reason 1; a hold whose t_h lies more than
//   FK_HOLD_SLOTS (16) slots ahead is answered at once, reason 4 (req_early). Register t_adv (rf ticks, the largest
//   expected N_TA_offset + TA; 0 = hold until nominal air - bind_lead), counter n_wait_bind, state [21] = a request is held.
// pc (ue_fack -> ue_pucch) = the 3 descriptor words, TLAST on w2
// st (ue_fack -> ue_ulst_mux -> host) 2 x 64 bit per UCI entry. The host tells the records of this path apart by w0 [33:31]
//   (ue_ul_job: verdict 0..4, ue_ulsrc: 5 = no data, 7 = CRC record):
//   w0 [3:0] 0xA, [13:4] frame, [18:14] slot, [30:19] host seq [11:0], [33:31] 6 = F-ACK record, [36:34] verdict
//      (0 sent, 1 late, 2 early, 3 dup, 4 fmt, 5 full, 6 expired, 7 off), [47:37] sent payload [10:0], [51:48] sent m_CS
//      (F0), [55:52] nb, [56] 1 = w1 follows (always 1), [63:57] 0
//   w1 [23:0] per bind entry i: source code [3i+2:3i] (0 const NACK, 1 const ACK, 2 ACK decoded, 3 NACK decoded,
//      4 NACK default (no result by the bind tick), 5 NACK identity mismatch), [47:24] min decode margin over the decoded
//      bits (bind tick - record tick, saturated; 0xFFFFFF = none), [63:48] bind lateness (bind tick - t_b tick, / 16,
//      saturated)
#ifndef UE_FACK_H
#define UE_FACK_H
#include "../common/ue_u7.h"
#define FK_NE 4         // pending UCI entries (2 UL-capable slots per DDDSU period: 4 = 10 slots)
#define FK_NB 8         // bind words per entry
#define FK_NT 256       // ACK table entries (index = tag [7:0])
#define FK_HOLD_SLOTS 16   // a request without an entry whose t_h is further ahead is answered at once (reason 4)
enum { FKV_SENT = 0, FKV_LATE = 1, FKV_EARLY = 2, FKV_DUP = 3, FKV_FMT = 4, FKV_FULL = 5, FKV_EXPIRED = 6, FKV_OFF = 7 };
enum { FKS_CNACK = 0, FKS_CACK = 1, FKS_ACK = 2, FKS_NACK = 3, FKS_DFLT = 4, FKS_IDMM = 5 };
enum { FKR_BOUND = 0, FKR_NONE = 1, FKR_LATER = 2, FKR_OFF = 3, FKR_EARLYREQ = 4 };
typedef ap_uint<64> fk64_t;
typedef ap_uint<32> fk32_t;
#define FK_ST_KIND 6
#define FK_ST_W0(fr, sl, seq, v, pay, mcs, nb) (ap_uint<64>(0xA) | (ap_uint<64>(fr) << 4) | (ap_uint<64>(sl) << 14) \
    | (ap_uint<64>(ap_uint<12>(seq)) << 19) | (ap_uint<64>(FK_ST_KIND) << 31) | (ap_uint<64>(v) << 34) \
    | (ap_uint<64>(ap_uint<11>(pay)) << 37) | (ap_uint<64>(ap_uint<4>(mcs)) << 48) | (ap_uint<64>(ap_uint<4>(nb)) << 52) \
    | (ap_uint<64>(1) << 56))

void ue_fack(hls::stream<fk64_t> &tbev, hls::stream<u7w_t> &uci, hls::stream<fk32_t> &breq, hls::stream<u7w_t> &pc,
             hls::stream<fk64_t> &ba, hls::stream<fk64_t> &st, ap_uint<32> now, ap_uint<3> afull, ap_uint<1> en,
             ap_uint<17> spslot, ap_uint<20> bind_lead, ap_uint<20> d_uci, ap_uint<5> early_max, ap_uint<4> res_sym,
             ap_uint<32> &n_tbev, ap_uint<32> &n_uci, ap_uint<32> &n_late, ap_uint<32> &n_early, ap_uint<32> &n_dup,
             ap_uint<32> &n_fmt, ap_uint<32> &n_full, ap_uint<32> &n_off, ap_uint<32> &n_bind, ap_uint<32> &n_ack,
             ap_uint<32> &n_nack, ap_uint<32> &n_dflt, ap_uint<32> &n_idmm, ap_uint<32> &n_const, ap_uint<32> &n_req,
             ap_uint<32> &n_req_none, ap_uint<32> &n_expired, ap_uint<32> &n_hold, ap_uint<32> &n_st_drop,
             ap_uint<32> &state, ap_uint<8> epoch, ap_uint<20> w_max, ap_uint<32> &n_req_early, ap_uint<32> &n_ev_drop, ap_uint<1> &en_o,
             ap_uint<16> t_adv, ap_uint<32> &n_wait_bind);
#ifndef __SYNTHESIS__
extern bool fk_bench_rst;   // C bench: model FAB_RST UL (the RESET-pragma'd statics go back to their reset values)
#endif
#endif
