// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// du_idft4096.cpp: Bit-exact implementation of OAI's fixed-point inverse DFT (4096 / 2048 points) for the
//   channel estimator: top.
#include "du_idft4096.h"

void du_idft4096(hls::stream<iq_t> &in, hls::stream<iq_t> &out, ap_uint<1> out_afull, ap_uint<1> n2048, ap_uint<32> clr_seq,
                 ap_uint<32> &n_in, ap_uint<32> &n_out, ap_uint<32> &in_err, ap_uint<32> &out_lost,
                 ap_uint<32> &state) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=in
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=ap_none port=out_afull
#pragma HLS INTERFACE mode=ap_none port=n2048
#pragma HLS INTERFACE mode=s_axilite port=clr_seq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_in bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=n_out bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=in_err bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=out_lost bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=state bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    du_idft4096_t<0>(in, out, out_afull, n2048, clr_seq, n_in, n_out, in_err, out_lost, state);
}
