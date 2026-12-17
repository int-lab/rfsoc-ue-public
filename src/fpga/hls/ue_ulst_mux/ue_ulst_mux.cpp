// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulst_mux.cpp: Merges the uplink status streams.
// In plain words. Four streams with two 64-bit words per record become one stream of records for ue_recmux.
//   st   ue_ul_job's status records          fk   ue_fack's status records
//   ca   CRC records of ue_ulsrc             cb   CRC records of ue_prtx (one 128-bit beat each)
// Priority st > fk > ca > cb, decided only between records; a record is never interrupted. A record starts only while out_afull = 0
// (room for both words), so the writes never wait. Reset of the uplink stage: the record state is cleared, so half a record cannot
// shift the next ones. Counters n_st, n_ca, n_cb, n_fk. Free-running (ap_ctrl_none), II 1.
#include <ap_int.h>
#include <hls_stream.h>

void ue_ulst_mux(hls::stream<ap_uint<64> > &st, hls::stream<ap_uint<128> > &ca, hls::stream<ap_uint<128> > &cb,
                 hls::stream<ap_uint<64> > &out, ap_uint<1> out_afull, ap_uint<32> &n_st, ap_uint<32> &n_ca, ap_uint<32> &n_cb,
                 hls::stream<ap_uint<64> > &fk, ap_uint<32> &n_fk) {
#pragma HLS INTERFACE mode = ap_ctrl_none port = return
#pragma HLS INTERFACE mode = axis port = st
#pragma HLS INTERFACE mode = axis port = ca
#pragma HLS INTERFACE mode = axis port = cb
#pragma HLS INTERFACE mode = axis port = fk
#pragma HLS INTERFACE mode = axis port = out
#pragma HLS INTERFACE mode = ap_none port = out_afull
#pragma HLS INTERFACE mode = s_axilite port = n_st bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = n_ca bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = n_cb bundle = ctrl
#pragma HLS INTERFACE mode = s_axilite port = n_fk bundle = ctrl
#pragma HLS PIPELINE II = 1 style = flp
    enum { M_IDLE, M_ST1, M_W1, M_FK1 };
    static ap_uint<2> S = M_IDLE;
#pragma HLS RESET variable = S
    static ap_uint<64> w1 = 0;
    static ap_uint<32> c_st = 0, c_ca = 0, c_cb = 0, c_fk = 0;
    static bool af = true;                      // out_afull registered (1 at reset: wait one tick)
#pragma HLS RESET variable = af
    const bool room = !af;
    switch (S) {
    case M_IDLE: {
        ap_uint<64> a; ap_uint<128> b;
        if (room) {
            if (st.read_nb(a)) { out.write(a); S = M_ST1; }                        // OK: gated by out_afull
            else if (fk.read_nb(a)) { out.write(a); S = M_FK1; }                   // ue_fack status record
            else if (ca.read_nb(b)) { out.write(b(63, 0)); w1 = b(127, 64); S = M_W1; c_ca++; }
            else if (cb.read_nb(b)) { out.write(b(63, 0)); w1 = b(127, 64); S = M_W1; c_cb++; }
        }
        break;
    }
    case M_ST1: {                               // the second word of a UL_STAT record (from st only)
        ap_uint<64> a;
        if (st.read_nb(a)) { out.write(a); S = M_IDLE; c_st++; }
        break;
    }
    case M_FK1: {                               // the second word of a ue_fack status record (from fk only)
        ap_uint<64> a;
        if (fk.read_nb(a)) { out.write(a); S = M_IDLE; c_fk++; }
        break;
    }
    case M_W1:
        out.write(w1); S = M_IDLE;
        break;
    default: S = M_IDLE; break;
    }
    af = out_afull;
    n_st = c_st; n_ca = c_ca; n_cb = c_cb; n_fk = c_fk;
}
