// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_idft4096.h: Inverse DFT of the channel estimator: interface and method.
// In plain words. OAI computes the IDFT as a split-radix tree: 4096 -> E 2048 + O1 1024 + O3 1024 -> ... down to 21
// dft128 and 22 dft64 leaves, with fixed scaling (1/sqrt2 per combine, 1/64 in the dft64, a special-rounded DC term) and
// a fixed mix of saturating and wrapping 16-bit adds. Every node is a deterministic integer function of its inputs, so
// the nodes may be evaluated in any order: this core stores the input in the tree's leaf order and then sweeps the tree
// bottom-up over memory, one operation per clock, each with exactly OAI's integer arithmetic:
//   P  dft128 radix-2 pre-stage, 4 pairs per clock (in place, input buffer)                 21 x 16 = 336 clocks
//   A  dft64 stage 1: one 8-point column + its twiddles per clock (input buffer -> work)  64 x 8  = 512 clocks
//   B  dft64 stage 2: one 8-point row per clock, DC term replaced (in place, work)             64 x 8  = 512 clocks
//   C  split-radix combines, 2 butterflies per clock, level by level 256 .. 2048 (in place, work)       1312 clocks
//   R  the 4096 combine, 2 butterflies per clock (work -> output buffer)                                  512 clocks
// + a drain gap (IDFT_GAP clocks) between dependent sweeps: 3184 + 7 x IDFT_GAP clocks per transform. Memories are 8
// banks; the bank of address a is (a2^a5^a8^a11, a1^a4^a7^a10, a0^a3^a6^a9), which makes every sweep's 8 accesses per
// clock hit 8 different banks (each sweep's 8 addresses differ in 3 consecutive address bits). Multipliers are shared:
// 7 complex twiddle multipliers (28 DSP products) serve A (7 twiddles), P (4) and C/R (4); 8 x 23170 for P/C/R; 4 x
// 23170 inside the shared dft8.
// Throughput: one transform per 4096 clocks (input-bound: the input buffer is double-buffered and released after A;
// the output buffer is read out once while the next transform runs, its R sweep waits for the read-out to finish).
//
// Interface (free-running, ap_ctrl_none, one call = one d8_clk):
//   in   : 4096 samples per transform, natural order, data = {Q [31:16], I [15:0]}, TLAST on sample 4095 (a TLAST
//          elsewhere is counted in in_err; transform boundaries are by count)
//   out  : 4096 samples per transform, natural order, same format, TLAST on sample 4095. Written only while
//          out_afull = 0; a refused write is counted in out_lost (0 when the slack covers the pipeline). counters
//          (clear on a clr_seq change): n_in / n_out (transforms), in_err, out_lost; state = debug word. n2048: 1 =
//          OAI's idft2048 (106 PRB): 2048 samples in (TLAST on 2047), 2048 out (TLAST on 2047), bit-exact to libdfts
//          idft2048. Taken with each transform's first input sample and carried with that transform (input buffer,
//          engine, read-out), so a change between two transforms is exact. state [3] engine mode, [28] read-out mode,
//          [29] input mode.
#ifndef DU_IDFT4096_HLS_H
#define DU_IDFT4096_HLS_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

typedef ap_axiu<32, 0, 0, 0> iq_t;
#ifndef IDFT_GAP
#define IDFT_GAP 48      // clocks between dependent sweeps (> pipeline depth write - read; checked in the schedule)
#endif
#ifndef IDFT_MARGIN
#define IDFT_MARGIN 48   // read-out starts this many clocks after R starts (> pipeline depth)
#endif

void du_idft4096(hls::stream<iq_t> &in, hls::stream<iq_t> &out, ap_uint<1> out_afull, ap_uint<1> n2048, ap_uint<32> clr_seq,
                 ap_uint<32> &n_in, ap_uint<32> &n_out, ap_uint<32> &in_err, ap_uint<32> &out_lost,
                 ap_uint<32> &state);

#include "du_idft4096_impl.h"
#endif
