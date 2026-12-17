// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ring.h: Types of the shared-memory ring cores.
#ifndef UE_RING_H
#define UE_RING_H
#include <ap_int.h>
#include <ap_axi_sdata.h>
#include <hls_stream.h>
#include "ring_defs.h"

typedef ap_axiu<64, 0, 0, 0> rpkt64_t;    // pkt_t (ue_txmux.out): byte 0 in bits 7:0, TKEEP on the last beat, TLAST
typedef ap_axiu<128, 0, 0, 0> rpkt128_t;  // pkt128_t (ue_rxp.in): byte 0 in bits 7:0, TKEEP on the last beat, TLAST

void ue_ringw(hls::stream<rpkt64_t> &in, ap_uint<128> *ddr, ap_uint<64> tnow, ap_uint<1> rst, ap_uint<16> fifo_cnt,
              ap_uint<64> base_a, ap_uint<64> base_r, ap_uint<64> desc_a, ap_uint<64> desc_r, ap_uint<8> n_log2_a,
              ap_uint<8> n_log2_r, ap_uint<32> cons_a, ap_uint<32> cons_r, ap_uint<32> cls_r, ap_uint<32> cls_urgent,
              ap_uint<16> holdoff, ap_uint<16> n_max, ap_uint<8> tick_us, ap_uint<16> wd_ms, ap_uint<8> ctl,
              ap_uint<32> &prod_a, ap_uint<32> &prod_r, ap_uint<1> &irq_a, ap_uint<1> &irq_r,
              ap_uint<32> &frames_a, ap_uint<32> &frames_r, ap_uint<32> &drop_full_a, ap_uint<32> &drop_full_r,
              ap_uint<32> &drop_len, ap_uint<32> &drop_off, ap_uint<32> &irqs_a, ap_uint<32> &irqs_r,
              ap_uint<32> &wd_cnt, ap_uint<32> &fifo_hwm, ap_uint<32> &state);

void ue_ringr(ap_uint<128> *ddr, hls::stream<rpkt128_t> &out, ap_uint<1> out_afull, ap_uint<1> rst,
              ap_uint<64> base_a, ap_uint<64> base_r, ap_uint<64> desc_a, ap_uint<64> desc_r, ap_uint<8> n_log2_a,
              ap_uint<8> n_log2_r, ap_uint<32> prod_a, ap_uint<32> prod_r, ap_uint<8> ctl,
              ap_uint<32> &cons_a, ap_uint<32> &cons_r, ap_uint<16> &drop16,
              ap_uint<32> &frames_a, ap_uint<32> &frames_r, ap_uint<32> &bad_len_a, ap_uint<32> &bad_len_r,
              ap_uint<32> &seq_gap_a, ap_uint<32> &seq_gap_r, ap_uint<32> &state);

#ifndef __SYNTHESIS__
extern bool ringw_csim_reset;   // C-sim only: what ap_rst_n does to the cores' static state (benches)
extern bool ringr_csim_reset;
#endif
#endif
