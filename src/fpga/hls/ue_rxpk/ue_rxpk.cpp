// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_rxpk.cpp: Packs received samples for the software (used for the cell search).
// iq_en = 0 while running: no new RX_IQ packet is opened (the packet in progress is completed; the sample counter and
// the 1920-sample packet grid keep running, nothing is counted as a drop) and STATUS packets are sent every 1 ms (122
// 880 ticks) with ts = the sample counter. ue_rxpk: RX_IQ packetiser (board -> host) and STATUS source. One call =
// one rf_clk tick. Input: the decimated / bypassed RX samples from ue_hb (valid bit, one sample per sample strobe
// while running). Output: 64-bit frame beats (byte 0 in bits 7:0, no FCS: mac_tx adds it) into the RX frame FIFO
// (packet mode, >= 2 frames); ue_txmux forwards whole frames to the MAC.
//
// Stream: from START the samples are numbered c = 0, 1, 2, ... (the board sample counter); packet k carries samples
// [1920 k, 1920 k + 1920) with ts = 1920 k. Frame = Ethernet II (host MAC <- board MAC) / IPv4 (DF, TTL 64, header
// checksum computed, ID 0) / UDP (board_port -> host_port, checksum 0) / 38-byte UQ1 header / 1920 samples = 7760 B
// (970 beats; 7764 B with the FCS). The header beats go out while the first samples of the packet are collected (a
// 16-beat queue): the output is twice as fast as the samples, so the queue drains within the packet. RX never waits:
// when a packet starts while rx_afull (the frame FIFO cannot take one more whole frame) the whole packet is dropped,
// counted (aux2 [15:0]) and the next sent packet has GAP_BEFORE. seq counts sent packets. Header fields: flags
// GAP_BEFORE, RATE_61, TX_ENABLED, PPS_SEEN, LOOP; aux0 = {TX underflow events, TX late packets}
// aux1 = TX buffer fill (samples), aux2 = {TX order + overflow + too early drops, RX drops}, aux3 = {rx_bad_len,
// mac_rx overflows}, aux4 = gate_closed_no_end; all 16-bit fields are the counters' low halves, taken when the packet
// starts. PPS_SEEN: the header leaves before the packet's samples, so the bit says that a PPS edge fell in the
// PREVIOUS packet. STOP in the middle of a packet: the packet is completed with zero samples (at one per tick) so the
// FIFO gets its TLAST. STATUS (type 4, no samples, 80 B): every 10 ms (1 228 800 ticks) while stopped and stat_en =
// 1.
// pattern = 1: the samples are replaced by the counter (I = c[15:0], Q = c[31:16]; the emulator's pattern).
#include "../common/ue3_common.h"

#define HB 10                 // header beats
#define QD 16                 // queue depth (beats)
#define STAT_PERIOD 1228800

static inline void put8(ap_uint<640> &h, int j, ap_uint<8> v) {
#pragma HLS INLINE
    h(8 * j + 7, 8 * j) = v;
}
static inline void put16be(ap_uint<640> &h, int j, ap_uint<16> v) {
#pragma HLS INLINE
    put8(h, j, v(15, 8)); put8(h, j + 1, v(7, 0));
}
static inline void put16le(ap_uint<640> &h, int j, ap_uint<16> v) {
#pragma HLS INLINE
    put8(h, j, v(7, 0)); put8(h, j + 1, v(15, 8));
}
static inline void put32le(ap_uint<640> &h, int j, ap_uint<32> v) {
#pragma HLS INLINE
    put16le(h, j, v(15, 0)); put16le(h, j + 2, v(31, 16));
}

static ap_uint<640> build_hdr(ap_uint<48> bmac, ap_uint<48> hmac, ap_uint<32> bip, ap_uint<32> hip, ap_uint<16> bport,
                              ap_uint<16> hport, ap_uint<8> type, ap_uint<16> flags, ap_uint<16> ns, ap_uint<32> seq,
                              ap_uint<32> aux0, ap_uint<64> ts, ap_uint<32> aux1, ap_uint<32> aux2, ap_uint<32> aux3,
                              ap_uint<16> aux4)
{
#pragma HLS INLINE
    ap_uint<640> h = 0;
    for (int k = 0; k < 6; k++) { put8(h, k, hmac(47 - 8 * k, 40 - 8 * k)); put8(h, 6 + k, bmac(47 - 8 * k, 40 - 8 * k)); }
    put16be(h, 12, 0x0800);
    ap_uint<16> iplen = 66 + 4 * ns, udplen = 46 + 4 * ns;
    put8(h, 14, 0x45); put8(h, 15, 0);
    put16be(h, 16, iplen); put16be(h, 18, 0); put16be(h, 20, 0x4000); put8(h, 22, 64); put8(h, 23, 17);
    ap_uint<20> sum = ap_uint<20>(0x4500) + iplen + 0x4000 + 0x4011 + bip(31, 16) + bip(15, 0) + hip(31, 16) + hip(15, 0);
    ap_uint<17> s1 = ap_uint<17>(sum(15, 0)) + sum(19, 16);
    ap_uint<16> s2 = s1(15, 0) + s1[16];
    put16be(h, 24, ~s2);
    for (int k = 0; k < 4; k++) { put8(h, 26 + k, bip(31 - 8 * k, 24 - 8 * k)); put8(h, 30 + k, hip(31 - 8 * k, 24 - 8 * k)); }
    put16be(h, 34, bport); put16be(h, 36, hport); put16be(h, 38, udplen); put16be(h, 40, 0);
    put16le(h, 42, 0x5155); put8(h, 44, 1); put8(h, 45, type); put16le(h, 46, flags);
    put16le(h, 48, ns); put32le(h, 50, seq); put32le(h, 54, aux0);
    put32le(h, 58, ts(31, 0)); put32le(h, 62, ts(63, 32));
    put32le(h, 66, aux1); put32le(h, 70, aux2); put32le(h, 74, aux3); put16le(h, 78, aux4);
    return h;
}

void ue_rxpk(ap_uint<33> rxo, ap_uint<1> run, ap_uint<1> rate61, ap_uint<1> tx_en, ap_uint<1> loop, ap_uint<16> pps_ev,
             ap_uint<96> st, ap_uint<16> bad16, ap_uint<16> macovf16, ap_uint<1> rx_afull, ap_uint<1> iq_en,
             ap_uint<48> board_mac, ap_uint<48> host_mac, ap_uint<32> board_ip, ap_uint<32> host_ip,
             ap_uint<16> board_port, ap_uint<16> host_port, ap_uint<1> stat_en, ap_uint<1> pattern,
             hls::stream<pkt_t> &out, ap_uint<32> &rx_pkts, ap_uint<32> &rx_drops, ap_uint<32> &stat_pkts,
             ap_uint<64> &rx_count, ap_uint<32> &cycles)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=ap_none port=rxo
#pragma HLS INTERFACE mode=ap_none port=run
#pragma HLS INTERFACE mode=ap_none port=rate61
#pragma HLS INTERFACE mode=ap_none port=tx_en
#pragma HLS INTERFACE mode=ap_none port=loop
#pragma HLS INTERFACE mode=ap_none port=pps_ev
#pragma HLS INTERFACE mode=ap_none port=st
#pragma HLS INTERFACE mode=ap_none port=bad16
#pragma HLS INTERFACE mode=ap_none port=macovf16
#pragma HLS INTERFACE mode=ap_none port=rx_afull
#pragma HLS INTERFACE mode=ap_none port=iq_en
#pragma HLS INTERFACE mode=s_axilite port=board_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_port bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=host_port bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=stat_en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pattern bundle=ctrl
#pragma HLS INTERFACE mode=axis port=out
#pragma HLS INTERFACE mode=s_axilite port=rx_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_drops bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=stat_pkts bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_count bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<64> c = 0;
    static ap_uint<11> pos = 0;
    static bool open = false, drop = false, filling = false, run_prev = false, half = false, gap = false, hdr_stat = false;
    static ap_uint<32> lo = 0;
    static ap_uint<4> hdr_left = 0;
    static ap_uint<640> hdr = 0;
    static ap_uint<65> q[QD];
#pragma HLS ARRAY_PARTITION variable=q complete
    static ap_uint<5> qw = 0, qr = 0, qprev = 0;
    static ap_uint<32> seq_rx = 0, seq_st = 0, r_pkts = 0, r_drops = 0, r_stat = 0, r_cyc = 0;
    static ap_uint<16> pps_last = 0;
    static ap_uint<21> timer = 0;

    const bool rn = run;
    if (rn && !run_prev) { c = 0; pos = 0; gap = false; half = false; }                 // START
    if (!rn && run_prev && open && pos != 0) filling = true;                           // STOP inside a packet
    run_prev = rn;

    bool v = (rxo[32] && rn) || filling;
    ap_uint<32> smp = filling ? ap_uint<32>(0) : pattern ? ap_uint<32>(c(31, 0)) : ap_uint<32>(rxo(31, 0));
    bool start_hdr = false, start_stat = false;
    ap_uint<16> flags = 0;
    if (v) {
        if (pos == 0 && !filling) {
            if (!iq_en) { drop = true; open = false; }
            else if (rx_afull) { drop = true; open = false; r_drops++; gap = true; }
            else {
                drop = false; open = true; start_hdr = true;
                flags[0] = gap; flags[1] = rate61; flags[2] = tx_en; flags[3] = pps_ev != pps_last; flags[4] = loop;
                pps_last = pps_ev; gap = false;
            }
        }
        if (open && !drop) {
            if (!half) { lo = smp; half = true; }
            else { q[qw(3, 0)] = (ap_uint<1>(pos == MAX_NS - 1), smp, lo); qw++; half = false; }
        }
        if (!filling) c++;                                           // fill samples are not stream samples
        if (pos == MAX_NS - 1) { pos = 0; if (filling) { filling = false; open = false; } } else pos++;
    }
    // STATUS while stopped
    ap_uint<5> qn = qw - qr;
    const bool st_run = rn && !iq_en && !open;
    if (((!rn && !filling) || st_run) && stat_en) {
        if (timer == 0) {
            if (hdr_left == 0 && qn == 0 && !rx_afull) { start_stat = true; timer = st_run ? (STAT_PERIOD / 10 - 1) : (STAT_PERIOD - 1); }
        } else timer--;
    } else timer = 0;
    if (start_hdr || start_stat) {
        ap_uint<16> late16 = st(15, 0), unf16 = st(31, 16), drops16 = st(79, 64), gcne16 = st(95, 80);
        ap_uint<32> fill = st(63, 32);
        ap_uint<16> rxd16 = r_drops(15, 0);
        ap_uint<16> fl = start_hdr ? flags : ap_uint<16>((rate61 ? 2 : 0) | (tx_en ? 4 : 0) | (loop ? 16 : 0));
        hdr = build_hdr(board_mac, host_mac, board_ip, host_ip, board_port, host_port, start_hdr ? 1 : 4, fl,
                        start_hdr ? MAX_NS : 0, start_hdr ? seq_rx : seq_st, (unf16, late16),
                        start_hdr ? ap_uint<64>(c - 1) : c, fill, (drops16, rxd16), (bad16, macovf16), gcne16);
        hdr_left = HB; hdr_stat = start_stat; qprev = qn;   // beats still queued belong to the previous packet
        if (start_hdr) { seq_rx++; r_pkts++; } else { seq_st++; r_stat++; }
    }
    // ---- one beat out per tick: the previous packet's beats, then the header, then this packet's beats ----
    pkt_t o; o.keep = 0xFF; o.strb = 0xFF; o.last = 0; o.data = 0;
    bool w = false;
    if (qprev != 0 && qr != qw) { ap_uint<65> e = q[qr(3, 0)]; o.data = e(63, 0); o.last = e[64]; qr++; qprev--; w = true; }
    else if (hdr_left != 0) {
        ap_uint<4> k = HB - hdr_left;
        o.data = hdr(64 * k + 63, 64 * k) ;
        o.last = (hdr_left == 1 && hdr_stat) ? 1 : 0;
        hdr_left--; w = true;
    } else if (qr != qw) { ap_uint<65> e = q[qr(3, 0)]; o.data = e(63, 0); o.last = e[64]; qr++; w = true; }
    if (w) out.write(o);
    r_cyc++;
    rx_pkts = r_pkts; rx_drops = r_drops; stat_pkts = r_stat; rx_count = c; cycles = r_cyc;
}
