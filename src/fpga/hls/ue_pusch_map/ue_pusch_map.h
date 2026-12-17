// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pusch_map.h: PUSCH mapper: interface.
// ue_pusch_map = the PDSCH mapper du_pdsch of the author's O-DU + a UE mode (cfg_amp[15], dmrs_amp register; see
// ue_pusch_map.cpp). In-line job transformer. Every job that is not a PDSCH_MAP job passes through unchanged
// (II 1). A PDSCH_MAP job (one FAPI PDSCH PDU of DL_TTI.request) is turned into GRID jobs: the PDU's f bits (from
// the slot f buffer, interface below) -> PDSCH scrambling -> OAI's QAM levels -> layers (symbol i on layer i mod Nl)
// -> per layer the DMRS (type 1, single symbol) and data REs at OAI's amplitudes with OAI's rounding split ->
// precoding (PMI 0 = identity, 2x2 fast-path rule for 2 layers, OAI's generic kernel for rank 1 on 2 ports) -> one
// GRID job per (symbol ascending, antenna 0..nlog-1).
// Control: ap_ctrl_hs with auto-restart (the driver writes 0x81): one job per call. Golden model d5/ref/odu_pdsch.py.
//
// ---- PDSCH_MAP job (type 6): exactly 4 words, TLAST on word 3 ----------------------------------------------------
// word 0  header: type 6 [7:0], slot [20:16] (OAI's slot: DMRS c_init, GRID headers), frame [30:21]; other bits ignored
// word 1  RNTI [15:0], dataScramblingId [31:16] (16 bits, unmasked as OAI), dlDmrsScramblingId [47:32],
//         pdu index [63:48] (pairs with dlsch_front's PDSCH_CW job; forwarded in the f request)
// word 2  BWPStart [8:0], BWPSize [17:9], rbStart [26:18], rbSize [35:27], StartSymbolIndex [39:36],
//         NrOfSymbols [43:40], dlDmrsSymbPos [57:44] (bit l = symbol l), numDmrsCdmGrpsNoData [59:58],
//         dmrsPorts [63:60] (bit p = port 1000 + p; 0 = port 0 as OAI)
// word 3  G [23:0] (bits), f word offset in the slot's bank [39:24], SCID [40], refPoint [41],
//         Qm code [44:42] (Qm / 2: 1 QPSK, 2 16QAM, 3 64QAM, 4 256QAM), Nl - 1 [46:45], logical ports nlog [48:47]
//         (numSpatialStreamIndices; antenna = logical port index), pm_idx [52:49] (prgs_list[0], one PRG),
//         reject flags [57:53]: [53] PTRS (pduBitmap bit 0), [54] dmrsConfigType 2, [55] resourceAlloc type 0,
//         [56] VRB-to-PRB interleaved, [57] NrOfCodewords != 1; [63:58] ignored.
// Registers: cfg_amp = TX_AMP (the L1 configuration); pm_w / pm_info = the precoding table of CONFIG.request
//   (NFAPI_NR_CONFIG_PRECODING_TABLE_V6_TAG): entry p = pm_idx p + 1, p < PS_PM_N:
//   pm_w[4p + 2l + a] = w[layer l][antenna port a] as {imag [31:16], real [15:0]};
//   pm_info [4p+1:4p] = numLayers (0 = entry absent), [4p+3:4p+2] = num_ant_ports.
//   run / lead / now: the late check (below), the same lead as du_dl's.
//
// ---- Rejected and counted (`rejected`), nothing emitted, no f request ---------------------------------------------
// (in this order) a type-6 job that is not exactly 4 words (the rest up to TLAST is drained); any reject flag;
// Qm code not 1..4; Nl - 1 > 1; nlog = 0, nlog > 2 or nlog < Nl; NrOfSymbols = 0 or Start + Nr > 14; a dlDmrsSymbPos
// bit outside [Start, Start + Nr); two adjacent dlDmrsSymbPos bits (OAI: double-symbol DMRS); cdm not 1 or 2;
// rbSize = 0, BWPSize = 0, BWPStart + BWPSize > 273, rbStart + rbSize > BWPSize; popcount(dmrsPorts) != Nl
// (dmrsPorts 0 counts as 1 port); pm_idx != 0 with: pm_idx > PS_PM_N, nlog != 2, entry numLayers != Nl, entry
// num_ant_ports != 2, or (Nl = 2) a weight with not exactly one zero component (OAI's 2x2 DevAssert);
// G = 0 or G != (12 Nr - 6 cdm popcount(dlDmrsSymbPos)) rbSize Nl Qm (OAI recomputes G); offset + ceil(G / 64) > PS_BANK_WORDS.
//
// ---- Late (`late`), nothing emitted, no f request -------------------------------------------------- t' = now +
// lead as du_dl (now = {frame [30:21], slot [20:16], sample idx [15:0]}, ap_none, sampled at the job); n' = slot of
// t', i' = idx of t'; the job's slot n = frame * 20 + slot; d = (n - n') mod 20480.
// run = 1: late unless (2 <= d < 10240) (early: du_dl holds it) or (d = 1 and i' + cost <= 61440 - 2048),
// cost = Nr * nlog * (1 + 6 rbSize) + PS_OVH ticks. run = 0: never late.
//
// ---- f interface ------------------------------------------------------- freq (out, 64 bit): one request per mapped
// PDSCH: offset [15:0], words nw = ceil(G / 64) [31:16], slot tag [46:32] = frame * 20 + slot, pdu index [63:48]. fin
// (in, 64 bit): the answer: one status word (bit 0 = 1: the bank of that slot is ready and tagged with it), then,
// only if bit 0 = 1, the nw words of f: bit n of the codeword at word n >> 6, bit n & 63 (OAI's LSB-first packing).
// Status 0: counted `fbuf_miss`, nothing emitted.
//
// ---- Emitted GRID jobs ---------------------------------------------------------------------------------------- per
// symbol l = Start .. Start + Nr - 1, per antenna a = 0 .. nlog - 1: header {type 1, antenna [8] = a, symbol [15:12]
// = l, slot/frame [30:16] copied, first RE [43:32] = 12 (BWPStart + rbStart), n [55:44] = 12 rbSize}, then 6 rbSize
// words {RE 2m+1 [63:32], RE 2m [31:0]}, RE = {Q [31:16], I [15:0]}, TLAST on the last word. Antenna a >= Nl at
// pm_idx 0 carries zeros over the allocation.
//
// ---- Datapath ------------------------------------------------ Per (symbol, antenna 0) job: 2 RE positions per
// tick, both layers formed and precoded in place (up to 4 QAM symbols, 4 Qm f bits per tick), antenna 0's word
// emitted, antenna 1's word kept in a 1638-word buffer and emitted as the (symbol, antenna 1) job right after: one
// GRID word per tick throughout (ticks = words: 42.6 k at the peak). Scrambling Gold 64 bits per f word, DMRS Gold 2
// bits per word, both from GF(2) row matrices (pdsch_tables.h); the DMRS start (1600 + 12 R steps, R = rbStart (+
// BWPStart at refPoint 0)) by 9 jump matrices. Rounding split: in a DMRS symbol, words m >= (6 rbSize & ~3) are
// floored (OAI's scalar tail), the rest rounded (mulhrs); non-DMRS symbols fully rounded.
#ifndef UE_PUSCH_MAP_H
#define UE_PUSCH_MAP_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
typedef ap_axiu<64, 0, 0, 0> job_t;
typedef ap_uint<64> fw_t;
enum { PS_JOB_GRID = 1, PS_JOB_PDSCH = 6 };
#define PS_PM_N 8               // precoding-table entries (pm_idx 1..8; OAI's 2-port table has exactly 8)
#define PS_BANK_WORDS 12288     // f words per slot bank
#define PS_NRB 273
#define PS_WMAX 1638            // words per (symbol, antenna) job at 273 RB
#define PS_OVH 128              // setup ticks budgeted per PDSCH in the late check (≥ the schedule's setup latency)
#define PS_SLOT 61440
#define PS_G 2048
#define PS_FRAME_SLOTS 20480

void ue_pusch_map(hls::stream<job_t> &in, hls::stream<job_t> &out, hls::stream<fw_t> &freq, hls::stream<fw_t> &fin,
              ap_uint<32> now, ap_uint<1> run, ap_uint<17> lead, ap_uint<16> cfg_amp, ap_uint<32> dmrs_amp, const ap_uint<32> pm_w[4 * PS_PM_N],
              ap_uint<32> pm_info, ap_uint<32> &pdschs, ap_uint<32> &grids, ap_uint<32> &passed, ap_uint<32> &rejected,
              ap_uint<32> &late, ap_uint<32> &fbuf_miss);
#endif
