// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u5.h: Types shared by the PDSCH receive front-end cores.
// Types of the PDSCH receive front. //
//
// In plain words. One PDSCH job per slot. The job compiler turns OAI's PDSCH PDU into the job descriptor below. Three
// cores use it
//   ue_pdsch_rd  reads the slot's REs from the RE ring bank and sends (1) the pilot REs of every DMRS symbol to
//                ue_chest and (2) the data REs (DMRS, CSI-RS and SSB REs removed by the mask rectangles) to ue_pdsch_eq;
//   ue_chest     OAI's UE channel estimate (NFAPI_NR_DMRS_TYPE1_linear_interp) -> the estimate memory ue_chbuf;
//   ue_pdsch_eq  channel level, matched filter, LLRs -> the decoder's LLR stream (llr_t in d9.h, du_descr's input format).
// The cores are sequential blocks (ap_ctrl_hs, one start per job, pipelined loops at II = 1) joined by AXI streams.
#ifndef UE_U5_H
#define UE_U5_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

#define U5_NRE 3276          // REs per symbol at 273 PRB (the RE ring's symbol stride)
#define U5_NSYM 14
#define U5_GRID (U5_NSYM * U5_NRE)
#define U5_RANKS 4           // DMRS symbols per slot kept in ue_chbuf
#define U5_CHB (U5_RANKS * U5_NRE)
#define U5_NPAIR 819         // LS pairs per DMRS symbol (3 per PRB)
#define U5_NMASK 8           // rate-matching rectangles per job

// ---- one rate-matching rectangle A data RE (symbol l, common RB crb, subcarrier re of the RB) is removed when, for
// any valid rectangle: sym[l] = 1, rb0 <= crb <= rb1, the RB parity matches (0 all, 1 even RBs, 2 odd RBs) and
// pat[re] = 1.
struct ue_mask_t {
    ap_uint<1> valid;
    ap_uint<14> sym;
    ap_uint<9> rb0, rb1;      // common RB numbers (BWPStart + RB in the BWP), inclusive
    ap_uint<12> pat;
    ap_uint<2> par;
};

// ---- the PDSCH job descriptor (front part; the coding part travels in the decoder job words)
struct ue_job_t {
    // id (copied into the LLR stream header for the back end)
    ap_uint<10> frame;
    ap_uint<5> slot;
    ap_uint<16> rnti;
    ap_uint<6> ctx;           // HARQ context: pid 0..31, broadcast 32
    ap_uint<32> handle;
    ap_uint<16> data_scr_id;
    ap_uint<24> G;            // coded bits = data REs x Qm (the job compiler's value; checked by ue_pdsch_eq)
    // cell
    ap_uint<1> fft2048;       // 1: 106 PRB (OAI's ofdm_symbol_size 2048), 0: 273 PRB (4096)
    // allocation
    ap_uint<9> bwp_start;
    ap_uint<9> rb_start;      // first RB of the allocation inside the BWP
    ap_uint<9> rb_size;
    ap_uint<4> start_sym;
    ap_uint<4> n_sym;
    // DMRS (type 1)
    ap_uint<14> dmrs_mask;    // dlDmrsSymbPos
    ap_uint<2> cdm;           // CDM groups without data: 1 or 2
    ap_uint<2> port;          // DMRS port 1000 + port (0..3): delta = port >> 1, frequency OCC = port & 1
    ap_uint<1> nscid;
    ap_uint<16> dmrs_scr_id;
    ap_uint<1> refpoint;      // 0: pilots counted from point A (rb_offset = rb_start + bwp_start), 1: from the BWP
    ap_uint<4> qm;            // 2, 4, 6, 8
    ap_uint<4> rej;           // part 2: front reject code (scripts/u5_job.py REJ; 0 = decode). Not 0: the front cores
                              // do no work; ue_chest sends its job record (0 DMRS symbols), ue_pdsch_eq a header and a
                              // trailer with the code in [123:120] and no body -> NACK record, reason 1, this code
    ue_mask_t mask[U5_NMASK];
};

// ---- wire format of the descriptor: 640 bit = 10 words of 64 bit, little-endian (word w = bits 64 w + 63 .. 64 w).
//   [9:0] frame, [14:10] slot, [30:15] rnti, [36:31] ctx, [68:37] handle, [84:69] data_scr_id, [108:85] G,
//   [109] fft2048, [118:110] bwp_start, [127:119] rb_start, [136:128] rb_size, [140:137] start_sym, [144:141] n_sym,
//   [158:145] dmrs_mask, [160:159] cdm, [162:161] port, [163] nscid, [179:164] dmrs_scr_id, [180] refpoint,
//   [184:181] qm, [188:185] rej (part 2), [191:189] 0; rectangle m (0..7) at 192 + 48 m: [0] valid, [14:1] sym, [23:15] rb0, [32:24] rb1,
//   [44:33] pat, [46:45] par, [47] 0; [639:576] 0.
typedef ap_uint<640> ue_jobw_t;
static inline ue_job_t ue_job_unpack(const ue_jobw_t &w) {
#pragma HLS INLINE
    ue_job_t j;
    j.frame = w(9, 0); j.slot = w(14, 10); j.rnti = w(30, 15); j.ctx = w(36, 31); j.handle = w(68, 37);
    j.data_scr_id = w(84, 69); j.G = w(108, 85); j.fft2048 = w[109]; j.bwp_start = w(118, 110);
    j.rb_start = w(127, 119); j.rb_size = w(136, 128); j.start_sym = w(140, 137); j.n_sym = w(144, 141);
    j.dmrs_mask = w(158, 145); j.cdm = w(160, 159); j.port = w(162, 161); j.nscid = w[163];
    j.dmrs_scr_id = w(179, 164); j.refpoint = w[180]; j.qm = w(184, 181); j.rej = w(188, 185);
    for (int m = 0; m < U5_NMASK; m++) {
        const int b = 192 + 48 * m;
        j.mask[m].valid = w[b]; j.mask[m].sym = w(b + 14, b + 1); j.mask[m].rb0 = w(b + 23, b + 15);
        j.mask[m].rb1 = w(b + 32, b + 24); j.mask[m].pat = w(b + 44, b + 33); j.mask[m].par = w(b + 46, b + 45);
    }
    return j;
}
static inline ue_jobw_t ue_job_pack(const ue_job_t &j) {
    ue_jobw_t w = 0;
    w(9, 0) = j.frame; w(14, 10) = j.slot; w(30, 15) = j.rnti; w(36, 31) = j.ctx; w(68, 37) = j.handle;
    w(84, 69) = j.data_scr_id; w(108, 85) = j.G; w[109] = j.fft2048; w(118, 110) = j.bwp_start;
    w(127, 119) = j.rb_start; w(136, 128) = j.rb_size; w(140, 137) = j.start_sym; w(144, 141) = j.n_sym;
    w(158, 145) = j.dmrs_mask; w(160, 159) = j.cdm; w(162, 161) = j.port; w[163] = j.nscid;
    w(179, 164) = j.dmrs_scr_id; w[180] = j.refpoint; w(184, 181) = j.qm; w(188, 185) = j.rej;
    for (int m = 0; m < U5_NMASK; m++) {
        const int b = 192 + 48 * m;
        w[b] = j.mask[m].valid; w(b + 14, b + 1) = j.mask[m].sym; w(b + 23, b + 15) = j.mask[m].rb0;
        w(b + 32, b + 24) = j.mask[m].rb1; w(b + 44, b + 33) = j.mask[m].pat; w(b + 46, b + 45) = j.mask[m].par;
    }
    return w;
}

// ---- streams
// p1 (ue_pdsch_rd -> ue_chest): the pilot REs of each DMRS symbol, ascending symbols, 6 rb_size REs per symbol.
//   data = RE {Q [31:16], I [15:0]}; user [3:0] symbol; last on the symbol's last pilot.
typedef ap_axiu<32, 4, 0, 0> u5_p1_t;
// p2 (ue_pdsch_rd -> ue_pdsch_eq): the data REs in OAI's extraction order (symbol, then RE).
//   data = RE; user [11:0] k = index of the RE inside the allocation (0 .. 12 rb_size - 1 = the estimate's index),
//   [15:12] symbol, [16] tail (one of the symbol's last nb_re mod 4 REs: OAI's scalar LLR tail), [17] 0.
//   After the data REs of every PDSCH symbol that can carry data (also when it has none): one marker beat,
//   user [17] = 1, [15:12] symbol, data = nb_re (the symbol's data RE count); TLAST on the job's last marker.
typedef ap_axiu<32, 18, 0, 0> u5_p2_t;
typedef ap_axiu<32, 0, 0, 0> u5_iq_t;     // = du_idft4096.h iq_t
// chest records (ue_chest -> measurement record), 128 bit, one per DMRS symbol (type 1), then one job record (type 2,
// TLAST):
//   type 1: [3:0] 1, [7:4] symbol, [9:8] rank, [10] delay valid, [23:11] est_delay (int13), [36:24] delay_max_pos
//           (int13), [67:37] delay_max_val, [98:68] mean_val (OAI's sum / N), [127:99] 0
//   type 2: [3:0] 2, [6:4] DMRS symbols estimated, [7] a DMRS symbol of rank >= 4 was skipped, [39:8] nvar (OAI's
//           accumulated *nvar: the sum over the DMRS symbols of noise / (12 rb_size)), [71:40] nvar of the last symbol
//           [103:72] handle, [113:104] frame, [118:114] slot (the job's id for the measurement record)
typedef ap_axiu<128, 0, 0, 0> u5_rec_t;
// LLR stream = llr_t of d9.h: TUSER 1 header / 0 body / 2 trailer, TID job index, TLAST on trailer
typedef ap_axiu<256, 2, 3, 0> u5_llr_t;
#define U5_H_TAG 0xD08A
#define U5_T_TAG 0xD08B
// LLR trailer (ue_pdsch_eq -> ue_pdsch_dec_ctl): the trailer of llr_t + [117:112] log2_maxh, [159:128] channel level.

// ---- part 2: the back end's UE rules and the host records (ue_pdsch_dec_ctl.cpp, ue_ldpc_out.cpp,
// ue_pdsch_ind.cpp). Job words: the decoder's PUSCH_DEC words (d9.h) + w0
// [45:40] = HARQ context (0..31 = the DCI's HARQ process, 32 = broadcast SI / P / RA / Msg4-before-C-RNTI). w1 [29] =
// NDI toggled (the MAC's new_data_indicator decision), w1 [34:30] = the DCI's pid field (carried into the record
// only; it does not select the context). HARQ rules: a new TB (w1 [29]) or any broadcast job arms "clear" at
// activation; the clear is consumed when the TB starts (first_rx = 0 just before the decode), not at the commit; a
// job whose context was re-armed by a later job before its TB started is STALE (reject reason 9: no HARQ write, NACK
// record, stale flag); no release timer, no DTX; CRC OK with an all-zero payload is a NACK (ue_ldpc_out tbres [84],
// the all-zero flag). UE ctl record = TB RECORD beat 0 (256 bit, kind 1): [1:0] 1, [11:2] frame, [16:12] slot,
// [48:17] handle, [64:49] rnti, [69:65] pid field, [70] NACK, [78:71] 0, [84:79] log2_maxh, [86:85] 0, [118:87]
// channel level, [138:119] pdu_length = TBS / 8 (also for a NACK, as OAI's RX_IND), [159:139] payload byte address
// (ring), [160] stale, [161] all-zero rule fired, [165:162] reject reason (0 none, 1 front, 2 no job, 3 G, 4
// segmentation, 5 E, 6 Qm, 7 A, 9 stale), [166] abort, [172:167] C, [178:173] CB fails, [184:179] max iterations,
// [196:185] sum of iterations, [197] 1, [201:198] job index in the slot, [233:202] t_done, [239:234] context,
// [243:240] front reject code (header [123:120]; 15 = the job's LLR header never came), [249:244] CBs passed in pass
// 1 with a CRC fail, [255:250] CBs with CRC OK in pass 0. Beat 1: [31:0] t_out (frame clock when the record left),
// [63:32] magic 0x55E50100, [255:64] 0. MEASUREMENT RECORD (2 beats, kind 3): beat 0 [1:0] 3, [11:2] frame, [16:12]
// slot, [48:17] handle, [51:49] DMRS symbols estimated, [52] rank >= 4 skipped, [84:53] nvar, [116:85] nvar of the
// last symbol, [148:117] t_out; beat 1: 4 x 64-bit entries {[3:0] symbol, [5:4] rank, [6] delay valid, [7] entry
// valid, [20:8] est_delay, [33:21] delay_max_pos, [63:34] delay_max_val [29:0]}. END-OF-SLOT MARKER (1 beat, TLAST):
// [1:0] 2, [11:2] frame, [16:12] slot, [21:17] records of the slot.

void ue_pdsch_rd(ue_jobw_t jobw, const ap_uint<32> grid[U5_GRID], hls::stream<u5_p1_t> &p1,
                 hls::stream<u5_p2_t> &p2, ap_uint<32> &n_p1, ap_uint<32> &n_p2);
void ue_chest(ue_jobw_t jobw, hls::stream<u5_p1_t> &p1, hls::stream<u5_iq_t> &idft_in,
              hls::stream<u5_iq_t> &idft_out, ap_uint<32> chbuf[U5_CHB], hls::stream<u5_rec_t> &rec,
              ap_uint<1> &fft2048_o);
void ue_pdsch_eq(ue_jobw_t jobw, hls::stream<u5_p2_t> &p2, const ap_uint<32> chbuf[U5_CHB],
                 hls::stream<u5_llr_t> &llr, ap_uint<32> &lvl, ap_uint<32> &n_re, ap_uint<32> &n_beats,
                 ap_uint<1> &g_err);

#ifndef __SYNTHESIS__
// C simulation only: called by ue_chest between the IDFT feed and the scan of its output, so that a test bench can
// run the IDFT core on the two streams. In hardware the IDFT core sits between the two ports.
extern void (*ue_chest_idft_hook)(hls::stream<u5_iq_t> &idft_in, hls::stream<u5_iq_t> &idft_out, bool n2048);
// C simulation probes of ue_pdsch_eq: comp / ch_mag of every data RE and the level
#include <vector>
struct u5_probe_re { int sym, i; short cr, ci, ma, mb, mc, hr, hi; };
extern std::vector<u5_probe_re> u5_probes_re;
#endif
#endif
