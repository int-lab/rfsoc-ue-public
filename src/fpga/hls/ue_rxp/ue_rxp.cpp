// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_rxp.cpp: Parses the packets from the software (registers, jobs, samples, resource elements).
// In plain words. Every packet from the software arrives here: Ethernet / IPv4 / UDP and a 38-byte header, or an ARP request.
// The block checks a packet while it passes, sends its content to the right place and never makes the sender wait. One call
// is one clock and takes at most one 128-bit word. The first byte of a frame is in bits 7:0, without preamble and FCS.
// Packet types (header byte `type`, the formats are in ../common/ue_u9msg.h):
//   0x02 TX_IQ      time samples            -> pw (to ue_txs): BEGIN, DATA words of 4 samples, END
//   0x11 RE_UL      resource elements       -> rw (to ue_ifft): the same form
//   0x05 REG_WRITE  an in-band register write, 112 bytes -> rg
//   jobs            packets to the job port are copied unchanged to the job stream (to ue_jobdmx). If its FIFO has no room
//                   for a whole packet, the packet is dropped and counted (rx_job_drop).
//   ARP request for board_ip -> one event to ue_txmux, which answers
// Checks: magic 0x5155, version 1, known type, nsamps <= 1920, IPv4 without options and fragments, IPv4 length = 66 + 4 nsamps,
// UDP length = IPv4 length - 20, and at the end frame length = 80 + 4 nsamps. DATA words leave before the last check is
// possible, so END says good or bad, and the receiver takes a bad packet back. Packets for this board that fail a check count
// in rx_bad_len, everything else in rx_other. nsamps = 0 is a keep-alive. Two gate test flags pass only in test mode.
#include "../common/ue3_common.h"
#include "../common/ue_u9msg.h"

static inline ap_uint<8> byte_of(ap_uint<128> b, int j) {
#pragma HLS INLINE
    return b(8 * j + 7, 8 * j);
}
static inline ap_uint<16> be16(ap_uint<128> b, int j) {     // big-endian field at beat byte j
#pragma HLS INLINE
    return (ap_uint<16>(byte_of(b, j)) << 8) | ap_uint<16>(byte_of(b, j + 1));
}
static inline ap_uint<48> mac_at(ap_uint<128> b, int j) {
#pragma HLS INLINE
    ap_uint<48> m = 0;
    for (int k = 0; k < 6; k++) m |= ap_uint<48>(byte_of(b, j + k)) << (40 - 8 * k);
    return m;
}
static inline ap_uint<5> popc16(ap_uint<16> k) {
#pragma HLS INLINE
    ap_uint<5> c = 0;
    for (int i = 0; i < 16; i++) c += k[i];
    return c;
}

#define C_NONE 0
#define C_TX 1        // accepted TX_IQ: BEGIN sent, DATA beats flowing
#define C_KEEP 2      // keepalive candidate
#define C_SKIP 3      // not for us, or already counted bad: wait for TLAST
#define C_HDR 4       // still in the header (beats 0-4)
#define C_RE 5        // accepted RE_UL with data
#define C_REZ 6       // RE_UL empty symbol (ZERO, no payload)
#define C_REG 7       // REG_WRITE
#define C_JOB 8

void ue_rxp(hls::stream<pkt128_t> &in, ap_uint<48> board_mac, ap_uint<32> board_ip, ap_uint<16> board_port,
            ap_uint<11> re_half, ap_uint<1> test_mode, ap_uint<130> &pw, ap_uint<130> &rw, ap_uint<137> &rg,
            ap_uint<81> &arp, ap_uint<16> &bad16, ap_uint<32> &rx_re_ul, ap_uint<32> &rx_reg,
            ap_uint<32> &rx_frames, ap_uint<32> &rx_tx_iq, ap_uint<32> &rx_bad_len, ap_uint<32> &rx_keepalive,
            ap_uint<32> &rx_arp, ap_uint<32> &rx_other, ap_uint<32> &cycles,
            hls::stream<u9_j128_t> &job, ap_uint<1> job_afull, ap_uint<32> &rx_job, ap_uint<32> &rx_job_drop,
            ap_uint<32> &jdrop)
{
#pragma HLS INTERFACE mode=ap_none port=jdrop
#pragma HLS INTERFACE mode=axis port=job
#pragma HLS INTERFACE mode=ap_none port=job_afull
#pragma HLS INTERFACE mode=s_axilite port=rx_job bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_job_drop bundle=ctrl
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=in
#pragma HLS INTERFACE mode=s_axilite port=board_mac bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_ip bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=board_port bundle=ctrl
#pragma HLS INTERFACE mode=ap_none port=test_mode
#pragma HLS INTERFACE mode=ap_none port=pw
#pragma HLS INTERFACE mode=ap_none port=rw
#pragma HLS INTERFACE mode=ap_none port=rg
#pragma HLS INTERFACE mode=s_axilite port=re_half bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_re_ul bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_reg bundle=ctrl
#pragma HLS INTERFACE mode=ap_none port=arp
#pragma HLS INTERFACE mode=ap_none port=bad16
#pragma HLS INTERFACE mode=s_axilite port=rx_frames bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_tx_iq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_bad_len bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_keepalive bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_arp bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=rx_other bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cycles bundle=ctrl
#pragma HLS PIPELINE II=1 style=flp
    static ap_uint<3> bi = 0;                 // beat index in the frame (saturates at 5 = data)
    static ap_uint<4> cls = C_HDR;
    static ap_uint<14> bytes = 0;             // frame bytes so far
    static ap_uint<10> wsent = 0, wexp = 0;   // DATA beats sent / expected
    static ap_uint<11> n = 0;
    // header fields
    static bool mac_ok = false, bcast = false, ip4 = false, arp_et = false, ip_ok = false, arp_hdr = false, arp_req = false;
    static ap_uint<16> ip_len = 0, udp_len = 0, dport = 0, flags = 0, ipd_hi = 0;
    static ap_uint<8> proto = 0, uver = 0, utype = 0;
    static ap_uint<16> frag = 0, magic = 0;
    static ap_uint<48> sha = 0; static ap_uint<32> spa = 0, tpa = 0;
    static ap_uint<64> ts = 0; static ap_uint<32> bid = 0;
    static bool pend_end = false, pend_ok = false, pend_re = false, isre = false, isreg = false, isz = false;
    static ap_uint<32> wseq = 0, a0lo = 0; static ap_uint<16> nreg = 0; static ap_uint<8> rid = 0;
    static ap_uint<137> rgq = 0;
    static ap_uint<32> r_re = 0, r_reg = 0;
    static bool jf = false, jpend = false, isjob = false;     // copying this frame / a held last beat is pending
    static u9_j128_t jhold;
    static ap_uint<32> r_job = 0, r_jdrop = 0;
    static ap_uint<32> r_fr = 0, r_tx = 0, r_bad = 0, r_keep = 0, r_arp = 0, r_oth = 0, r_cyc = 0;

    ap_uint<130> o_pw = 0;
    ap_uint<81> o_arp = 0;
    ap_uint<130> o_rw = 0;
    ap_uint<137> o_rg = rgq; rgq = 0;
    if (pend_end) {
        ap_uint<130> e = (ap_uint<2>(PW_END), ap_uint<128>(pend_ok ? 1 : 0));
        if (pend_re) o_rw = e; else o_pw = e;
        pend_end = false;
    }

    // ONE write site for the job port (two exclusive sites made HLS fall back to II = 2): the held last beat of the
    // previous frame (jpend) or the held beat of this frame (bi >= 3) - never both in one tick (jpend fires on the next
    // frame's beat 0)
    bool jw = false; u9_j128_t jwd = jhold;
    if (jpend) { jw = true; jpend = false; }
    pkt128_t b;
    if (in.read_nb(b)) {
        ap_uint<128> d = b.data;
        ap_uint<14> nb = bytes + popc16(b.keep);
        bool last = b.last;
        if (bi == 0) {
            ap_uint<48> dst = mac_at(d, 0);
            mac_ok = dst == board_mac; bcast = dst == ap_uint<48>(0xFFFFFFFFFFFFull);
            ap_uint<16> et = be16(d, 12);
            ip4 = et == 0x0800 && byte_of(d, 14) == 0x45;
            arp_et = et == 0x0806;
            arp_hdr = be16(d, 14) == 0x0001;
            cls = C_HDR; jf = false;
        } else if (bi == 1) {
            ip_len = be16(d, 0); frag = be16(d, 4); proto = byte_of(d, 7); ipd_hi = be16(d, 14);
            arp_hdr = arp_hdr && be16(d, 0) == 0x0800 && byte_of(d, 2) == 6 && byte_of(d, 3) == 4;
            arp_req = be16(d, 4) == 0x0001;
            sha = mac_at(d, 6);
            spa = (ap_uint<32>(be16(d, 12)) << 16) | ap_uint<32>(be16(d, 14));
        } else if (bi == 2) {
            ip_ok = mac_ok && ip4 && proto == 17 && (frag & 0x3FFF) == 0 &&
                    ((ap_uint<32>(ipd_hi) << 16) | ap_uint<32>(be16(d, 0))) == board_ip && be16(d, 4) == board_port;
            udp_len = be16(d, 6);
            magic = d(95, 80); uver = byte_of(d, 12); utype = byte_of(d, 13); flags = d(127, 112);
            tpa = (ap_uint<32>(be16(d, 6)) << 16) | ap_uint<32>(be16(d, 8));
        } else if (bi == 3) {
            n = d(10, 0);
            ap_uint<16> n16 = d(15, 0);
            bid = d(79, 48);
            ts(47, 0) = d(127, 80);
            // the UQ1 checks that need nsamps (the 16-bit field: values above 1920 fail)
            bool base = magic == 0x5155 && uver == 1 && udp_len == ap_uint<16>(ip_len - 20);
            bool uq = base && utype == T_TX_IQ && n16 <= MAX_NS && ip_len == ap_uint<16>(66 + 4 * n16);
            bool zf = flags[RF_ZERO];
            bool ure = base && utype == T_RE_UL && ((!zf && n16 == re_half && n16 != 0 && ip_len == ap_uint<16>(66 + 4 * n16)) ||
                                                    (zf && n16 == 0 && ip_len == 66));
            bool ureg = base && utype == T_REG && n16 == 0 && ip_len == 98;
            bool ujob = base && u9_is_job_type(utype) && n16 <= U9_MAXP / 4 && ip_len == ap_uint<16>(66 + 4 * n16);
            isre = ure; isreg = ureg; isz = zf; isjob = ujob;
            if (ip_ok && (ujob || ureg)) { if (job_afull) { jf = false; r_jdrop++; } else jf = true; } else jf = false;
            if (!ip_ok) cls = C_SKIP;
            else if (ujob) cls = C_JOB;
            else if (ureg) cls = C_HDR;
            else if (ure) cls = C_HDR;
            else if (!uq) { cls = C_SKIP; r_bad++; }
            else if (n16 == 0) cls = C_KEEP;
            else cls = C_HDR;
        } else if (bi == 4) {
            ts(63, 48) = d(15, 0);
            if (cls == C_HDR && nb >= 80 && isreg) { cls = C_REG; wsent = 0; }
            else if (cls == C_HDR && nb >= 80 && isre) {
                ap_uint<128> bw = 0; bw(63, 0) = ts; bw(79, 64) = n; bw(95, 80) = flags; bw(100, 96) = bid(4, 0);
                bw(127, 112) = d(63, 48);                    // aux2 low half = play_n
                o_rw = (ap_uint<2>(PW_BEGIN), bw);
                cls = isz ? C_REZ : C_RE; wsent = 0; wexp = (n + 3) >> 2;
            } else if (cls == C_HDR && nb >= 80) {                  // the whole UQ1 header is here
                ap_uint<16> fl = flags & (test_mode ? 0x000F : 0x0003);
                ap_uint<128> bw = 0; bw(63, 0) = ts; bw(79, 64) = n; bw(95, 80) = fl; bw(127, 96) = bid;
                o_pw = (ap_uint<2>(PW_BEGIN), bw);
                cls = C_TX; wsent = 0; wexp = (n + 3) >> 2;
            }
        } else {
            if (cls == C_TX && wsent < wexp) { o_pw = (ap_uint<2>(PW_DATA), d); wsent++; }
            else if (cls == C_RE && wsent < wexp) { o_rw = (ap_uint<2>(PW_DATA), d); wsent++; }
            else if (cls == C_REG) {
                if (wsent == 0) { wseq = d(31, 0); nreg = d(47, 32); rid = d(71, 64); a0lo = d(127, 96); }
                else if (wsent == 1) {
                    ap_uint<137> g = 0; g[136] = 1; g(135, 128) = rid; g(127, 96) = wseq; g(95, 64) = d(63, 32);
                    g(63, 32) = d(31, 0); g(31, 0) = a0lo;
                    if (last && nb == 112 && nreg == 1) { rgq = g; }
                }
                if (wsent < 3) wsent++;
            }
        }
        if (bi >= 2) {
            u9_j128_t jb; jb.data = d; jb.keep = b.keep; jb.strb = b.keep; jb.last = last; jb.user = 0;
            if (bi >= 3 && jf) jw = true;
            jhold = jb;
            if (last && jf) {
                bool okj = isreg ? (nb == 112 && nreg == 1) : nb == ap_uint<14>(80 + 4 * n);
                jhold.user = okj ? 0 : 1; jpend = true;
                if (cls == C_JOB) { if (okj) r_job++; else r_bad++; }
                else r_job++;
            }
        }
        if (last) {
            r_fr++;
            bool arp_ok = bi == 3 && arp_et && (bcast || mac_ok) && arp_hdr && arp_req && tpa == board_ip && nb == 60;
            if (arp_ok) { o_arp = (ap_uint<1>(1), spa, sha); r_arp++; }
            else if (cls == C_TX) {
                bool ok = nb == ap_uint<14>(80 + 4 * n) && wsent == wexp;
                pend_end = true; pend_ok = ok; pend_re = false;
                if (ok) r_tx++; else r_bad++;
            } else if (cls == C_RE) {
                bool ok = nb == ap_uint<14>(80 + 4 * n) && wsent == wexp;
                pend_end = true; pend_ok = ok; pend_re = true;
                if (ok) r_re++; else r_bad++;
            } else if (cls == C_REZ) {
                bool ok = nb == 80;
                pend_end = true; pend_ok = ok; pend_re = true;
                if (ok) r_re++; else r_bad++;
            } else if (cls == C_REG) {
                if (nb == 112 && nreg == 1 && wsent == 2) r_reg++; else r_bad++;
            } else if (cls == C_JOB) {
                if (!jf) { if (nb != ap_uint<14>(80 + 4 * n)) r_bad++; }
            } else if (cls == C_KEEP) {
                if (nb == 80) r_keep++; else r_bad++;
            } else if (cls == C_HDR && bi >= 2 && ip_ok) r_bad++;     // a runt to our port: too short for a UQ1 header
            else if (cls != C_SKIP || !ip_ok) r_oth++;
            bi = 0; bytes = 0;
        } else {
            if (bi < 5) bi++;
            bytes = nb;
        }
    }
    if (jw) job.write(jwd);
    r_cyc++;
    pw = o_pw; rw = o_rw; rg = o_rg; rx_re_ul = r_re; rx_reg = r_reg; arp = o_arp; bad16 = r_bad(15, 0);
    rx_frames = r_fr; rx_tx_iq = r_tx; rx_bad_len = r_bad; rx_keepalive = r_keep; rx_arp = r_arp; rx_other = r_oth;
    cycles = r_cyc; rx_job = r_job; rx_job_drop = r_jdrop;
    jdrop = r_jdrop;
}

#if !defined(__SYNTHESIS__) && !defined(UE_NO_COMPAT)   // (UE_NO_COMPAT: Vitis co-simulation of the top)
void ue_rxp(hls::stream<pkt128_t> &in, ap_uint<48> board_mac, ap_uint<32> board_ip, ap_uint<16> board_port,
            ap_uint<11> re_half, ap_uint<1> test_mode, ap_uint<130> &pw, ap_uint<130> &rw, ap_uint<137> &rg,
            ap_uint<81> &arp, ap_uint<16> &bad16, ap_uint<32> &rx_re_ul, ap_uint<32> &rx_reg,
            ap_uint<32> &rx_frames, ap_uint<32> &rx_tx_iq, ap_uint<32> &rx_bad_len, ap_uint<32> &rx_keepalive,
            ap_uint<32> &rx_arp, ap_uint<32> &rx_other, ap_uint<32> &cycles,
            hls::stream<u9_j128_t> &job, ap_uint<1> job_afull, ap_uint<32> &rx_job, ap_uint<32> &rx_job_drop)
{
    ap_uint<32> jd;
    ue_rxp(in, board_mac, board_ip, board_port, re_half, test_mode, pw, rw, rg, arp, bad16, rx_re_ul, rx_reg, rx_frames,
           rx_tx_iq, rx_bad_len, rx_keepalive, rx_arp, rx_other, cycles, job, job_afull, rx_job, rx_job_drop, jd);
}
#endif
