// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_pucmux.cpp: F-ACK: shares the PUCCH generator between the slot job and ue_fack.
// F-ACK: the ue_pucch mux / demux. Two free-running cores (ap_ctrl_none, II 1, rf_clk), kept separate so that a full
// output on one side can never stop the other side (a single core would couple ue_pucch's input and output: ue_pucch
// blocked on its REs while the mux waits on ue_pucch's descriptor input = deadlock)
//   ue_pucmux_d: descriptors -> ue_pucch.jin: from ue_ul_job (pc_a, compose-time PUCCH) when F-ACK is off, from ue_fack
//                (pc_b, bound PUCCH) when it is on.
//   ue_pucmux_r: ue_pucch's REs -> the composer's compose-time input (pucch) when off, its bound-RE input (bre) when on.
// Each core takes a new fk only between PDUs descriptor: after TLAST
// REs: after the RE word with TLAST = bit 48, so a PDU is never split between the two paths. The other input is not
// read while unselected. Plain blocking writes: a forwarder has no time duty
#include "../common/ue_u7.h"

void ue_pucmux_d(hls::stream<u7w_t> &pc_a, hls::stream<u7w_t> &pc_b, hls::stream<u7w_t> &jin, ap_uint<1> fk) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=pc_a
#pragma HLS INTERFACE mode=axis port=pc_b
#pragma HLS INTERFACE mode=axis port=jin
#pragma HLS INTERFACE mode=ap_none port=fk
#pragma HLS PIPELINE II = 1 style = flp
    static bool in_pdu = false;
    static ap_uint<1> m = 0;
#pragma HLS RESET variable = in_pdu
#pragma HLS RESET variable = m
    const ap_uint<1> sel = in_pdu ? m : fk;
    u7w_t w;
    const bool got = sel ? pc_b.read_nb(w) : pc_a.read_nb(w);
    if (got) { jin.write(w); in_pdu = !w.last; m = sel; }
}

void ue_pucmux_r(hls::stream<re_t> &re_in, hls::stream<re_t> &pucch, hls::stream<re_t> &bre, ap_uint<1> fk) {
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=re_in
#pragma HLS INTERFACE mode=axis port=pucch
#pragma HLS INTERFACE mode=axis port=bre
#pragma HLS INTERFACE mode=ap_none port=fk
#pragma HLS PIPELINE II = 1 style = flp
    static bool in_pdu = false;
    static ap_uint<1> m = 0;
#pragma HLS RESET variable = in_pdu
#pragma HLS RESET variable = m
    const ap_uint<1> sel = in_pdu ? m : fk;
    re_t r;
    if (re_in.read_nb(r)) {
        if (sel) bre.write(r); else pucch.write(r);
        in_pdu = !r[48]; m = sel;
    }
}
