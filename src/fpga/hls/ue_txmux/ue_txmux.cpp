// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_txmux.cpp: Multiplexes the packets to the software.
// a packet is visible only when whole.
// Priority: records > RE_DL > RX_IQ/STATUS > ARP > CAP. Counter tx_rec_frames. ue_txmux: the board's transmit-side
// frame mux in front of the MAC. One call = one rf_clk tick, at most one 64-bit beat out per tick. Sources, chosen
// only at frame boundaries, highest first
//   1. rxf : RX_IQ and STATUS frames from ue_rxpk through the RX frame FIFO (packet mode: a frame is visible only when
//            it is whole, so a started frame never runs dry);
//   2. ARP : the reply to the request ue_rxp reported (one-tick event {SPA, SHA}); one reply pending, a newer request
//            replaces an unserved one (counted arp_replaced). 60-byte reply: Ethernet to SHA from board_mac, ARP
//            oper 2, sender = board_mac / board_ip, target = SHA / SPA, zero padding; 8 beats, last TKEEP 0x0F;
//   3. cap : CAP_IQ frames from the capture read-out (packet-mode FIFO as well).
// Output back-pressure (the MAC's transmit FIFO) is absorbed by a one-beat holding register written with write_nb, so
// the core never stalls and never misses an ARP event; while the MAC holds TREADY low the sources simply wait.
#include "../common/ue3_common.h"

#define S_IDLE 0
#define S_RX 1
#define S_ARP 2
#define S_CAP 3
#define S_RE 4
#define S_REC 5

void ue_txmux(hls::stream<pkt_t> &rec, hls::stream<pkt_t> &ref, hls::stream<pkt_t> &rxf, hls::stream<pkt_t> &cap, ap_uint<81> arp, ap_uint<48> board_mac,
              ap_uint<32> board_ip, hls::stream<pkt_t> &out, ap_uint<32> &tx_re_frames, ap_uint<32> &tx_rx_frames, ap_uint<32> &tx_arp_frames,
              ap_uint<32> &tx_cap_frames, ap_uint<32> &arp_replaced, ap_uint<32> &cycles, ap_uint<32> &tx_rec_frames)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=rec
#pragma HLS INTERFACE mode=s_axilite port=tx_rec_frames bundle=ctrl
#pragma HLS INTERFACE mode=axis port=rxf
#pragma HLS INTERFACE mode=axis port=ref
#pragma HLS INTERFACE mode=s_axilite port=tx_re_frames bundle=ctrl
#pragma HLS INTERFACE mode=axis port=cap
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=ap_none port=arp
#pragma HLS INTERFACE mode=s_axilite port=board_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_rx_frames bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_arp_frames bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=tx_cap_frames bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=arp_replaced bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<3> stt = S_IDLE;
    static ap_uint<3> ab = 0;
    static pkt_t hold;
    static bool hv = false, ap = false;
    static ap_uint<32> aspa = 0;
    static ap_uint<48> asha = 0;
    static ap_uint<512> rep = 0;
    static ap_uint<32> r_rx = 0, r_arp = 0, r_cap = 0, r_repl = 0, r_cyc = 0, r_re = 0, r_rec = 0;

    if (arp[80]) { if (ap) r_repl++; ap = true; aspa = arp(79, 48); asha = arp(47, 0); }

    if (hv && out.write_nb(hold)) hv = false;
    if (!hv) {
        if (stt == S_IDLE) {
            if (!rec.empty()) stt = S_REC;
            else if (!ref.empty()) stt = S_RE;
            else if (!rxf.empty()) stt = S_RX;
            else if (ap) {
                ap_uint<512> r = 0;
                for (int k = 0; k < 6; k++) {
                    r(8 * k + 7, 8 * k) = asha(47 - 8 * k, 40 - 8 * k);                 // Ethernet destination
                    r(8 * (6 + k) + 7, 8 * (6 + k)) = board_mac(47 - 8 * k, 40 - 8 * k);  // source
                    r(8 * (22 + k) + 7, 8 * (22 + k)) = board_mac(47 - 8 * k, 40 - 8 * k);  // ARP SHA
                    r(8 * (32 + k) + 7, 8 * (32 + k)) = asha(47 - 8 * k, 40 - 8 * k);     // ARP THA
                }
                r(103, 96) = 0x08; r(111, 104) = 0x06;                                   // ethertype ARP
                r(119, 112) = 0x00; r(127, 120) = 0x01;                                  // htype 1
                r(135, 128) = 0x08; r(143, 136) = 0x00;                                  // ptype IPv4
                r(151, 144) = 6; r(159, 152) = 4;                                        // hlen, plen
                r(167, 160) = 0x00; r(175, 168) = 0x02;                                  // oper reply
                for (int k = 0; k < 4; k++) {
                    r(8 * (28 + k) + 7, 8 * (28 + k)) = board_ip(31 - 8 * k, 24 - 8 * k);  // SPA
                    r(8 * (38 + k) + 7, 8 * (38 + k)) = aspa(31 - 8 * k, 24 - 8 * k);      // TPA
                }
                rep = r; ab = 0; ap = false; stt = S_ARP;
            } else if (!cap.empty()) stt = S_CAP;
        }
        pkt_t b; bool got = false;
        b.keep = 0xFF; b.strb = 0xFF; b.last = 0; b.data = 0;
        if (stt == S_REC) got = rec.read_nb(b);
        else if (stt == S_RE) got = ref.read_nb(b);
        else if (stt == S_RX) got = rxf.read_nb(b);
        else if (stt == S_CAP) got = cap.read_nb(b);
        else if (stt == S_ARP) {
            b.data = rep(64 * ab + 63, 64 * ab);
            b.last = ab == 7; b.keep = ab == 7 ? 0x0F : 0xFF; b.strb = b.keep;
            ab++; got = true;
        }
        if (got) {
            hold = b; hv = true;
            if (b.last) {
                if (stt == S_REC) r_rec++;
                else if (stt == S_RE) r_re++; else if (stt == S_RX) r_rx++; else if (stt == S_ARP) r_arp++; else r_cap++;
                stt = S_IDLE;
            }
        }
    }
    r_cyc++;
    tx_re_frames = r_re; tx_rx_frames = r_rx; tx_arp_frames = r_arp; tx_cap_frames = r_cap; arp_replaced = r_repl; cycles = r_cyc;
    tx_rec_frames = r_rec;
}
