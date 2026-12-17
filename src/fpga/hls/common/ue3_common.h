// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue3_common.h: Definitions shared by the radio front-end cores.
// Shared definitions of the radio cores. No AXI-Stream handshakes, so no core can stall another. AXI-Stream only
// at the edges: RFDC (ADC in, DAC out), the MAC receive FIFO (128-bit), the RX frame FIFO and the MAC transmit
// FIFO (64-bit).
#ifndef UE3_COMMON_H
#define UE3_COMMON_H
#include <ap_int.h>
#include <ap_axi_sdata.h>
#include <hls_stream.h>

typedef ap_uint<32> iq_t;                 // {Q[31:16], I[15:0]}: OAI c16_t in a little-endian 32-bit word
typedef ap_uint<16> adc_t;                // RFDC ADC I or Q stream
typedef ap_axiu<64, 0, 0, 0> pkt_t;       // frame beat to the transmit side: byte 0 of the wire in bits 7:0, TKEEP, TLAST
typedef ap_axiu<128, 0, 0, 0> pkt128_t;   // frame beat from the 128-bit receive FIFO: byte 0 in bits 7:0

// ---- time base (ue_time) ----
// tick: rf_clk ticks since START (0 while stopped). Sample counter at the stream rate and the sample strobe:
//   122.88 MS/s: cnt = tick,      ce = 1
//    61.44 MS/s: cnt = tick >> 1, ce = (tick even)
static inline ap_uint<64> cnt_of(ap_uint<64> tick, bool r61) {
#pragma HLS INLINE
    return r61 ? ap_uint<64>(tick >> 1) : tick;
}
static inline bool ce_of(ap_uint<64> tick, bool r61) {
#pragma HLS INLINE
    return r61 ? (tick[0] == 0) : true;
}

// ---- wire formats between cores ----
// scheduler -> half-band: txo = {gate[33], valid[32], Q[31:16], I[15:0]}
// half-band -> packetizer: rxo = {valid[32], Q[31:16], I[15:0]}
// parser -> scheduler: pw = {kind[129:128], data[127:0]} (kind 0 none, 1 begin, 2 data, 3 end), pw_ok = end verdict
#define PW_NONE 0
#define PW_BEGIN 1   // data: ts [63:0], nsamps [79:64], flags [95:80], burst id [127:96]
#define PW_DATA 2    // data: four samples, sample 0 in [31:0]
#define PW_END 3     // data[0]: 1 = good (commit), 0 = bad (roll back)

#define MAX_NS 1920              // samples per packet (RX, CAP); TX 1..1920
#define SLOT61 30720             // samples per slot at 61.44 MS/s (mu = 1)

static inline ap_uint<16> bswap16(ap_uint<16> w) {
#pragma HLS INLINE
    return (w(7, 0), w(15, 8));
}

// ---- additions ---- parser -> IFFT core: rw = same kinds as pw. BEGIN data: ts [63:0], nsamps [79:64], flags
// [95:80], symbol [99:96], slot parity [100], play_n [127:112]. DATA: four REs, RE 0 in [31:0]. END: data[0] = good.
// parser -> register users: rg = {valid [136], id [135:128], wseq [127:96], arg1 low 32 [95:64], arg0 [63:0]}
#define T_TX_IQ 0x02
#define T_REG 0x05
#define T_RE_DL 0x10
#define T_RE_UL 0x11
#define REG_ALIGN 0x10
#define REG_FRAME_SET 0x11
#define REG_SLIP 0x12
#define REG_NCO_RX 0x13
#define REG_NCO_TX 0x14
#define REG_STREAM 0x15
#define RF_START 0      // RE_UL flags
#define RF_END 1
#define RF_UPPER 2
#define RF_LAST 3
#define RF_ZERO 4
typedef ap_axiu<32, 0, 0, 0> fft_t;     // xfft data in (TLAST per frame)
typedef ap_axiu<32, 24, 0, 0> fto_t;    // xfft data out: TUSER [11:0] XK_INDEX, [16] OVFLO
#define XK_OVF_BIT 16
static inline ap_int<16> sat16w(ap_int<34> v) {
#pragma HLS INLINE
    return v > 32767 ? ap_int<16>(32767) : v < -32768 ? ap_int<16>(-32768) : ap_int<16>(v);
}
// OAI rotate_cpx_vector: re = (xr ar - xi ai) >> 15, im = (xr ai + xi ar) >> 15, saturating
static inline iq_t cmul_rot(iq_t x, ap_int<16> ar, ap_int<16> ai) {
#pragma HLS INLINE
    ap_int<16> xr = x(15, 0), xi = x(31, 16);
    ap_int<33> re = ap_int<33>(xr * ar) - ap_int<33>(xi * ai);
    ap_int<33> im = ap_int<33>(xr * ai) + ap_int<33>(xi * ar);
    return iq_t((ap_uint<16>(sat16w(im >> 15)), ap_uint<16>(sat16w(re >> 15))));
}
// OAI mult_cpx_vector (oai_mm_cpx_mult): re = (xr tr + neg(xi) ti) >> 15, im = (xi tr + xr ti) >> 15
static inline iq_t cmul_ts(iq_t x, ap_int<16> tr, ap_int<16> ti) {
#pragma HLS INLINE
    ap_int<16> xr = x(15, 0), xi = x(31, 16);
    ap_int<16> nxi = (xi == -32768) ? ap_int<16>(-32768) : ap_int<16>(-xi);
    ap_int<33> re = ap_int<33>(xr * tr) + ap_int<33>(nxi * ti);
    ap_int<33> im = ap_int<33>(xi * tr) + ap_int<33>(xr * ti);
    return iq_t((ap_uint<16>(sat16w(im >> 15)), ap_uint<16>(sat16w(re >> 15))));
}
// rounding 1/sqrt(2) trim: (x 23170 + 2^14) >> 15, saturating
static inline ap_int<16> trim16(ap_int<16> x) {
#pragma HLS INLINE
    ap_int<33> p = ap_int<33>(x * ap_int<16>(23170)) + 16384;
    return sat16w(p >> 15);
}
static inline iq_t trim_iq(iq_t x) {
#pragma HLS INLINE
    return iq_t((ap_uint<16>(trim16(ap_int<16>(x(31, 16)))), ap_uint<16>(trim16(ap_int<16>(x(15, 0))))));
}
static inline iq_t nco_mul(iq_t x, ap_int<16> c, ap_int<16> s) {
#pragma HLS INLINE
    ap_int<16> xr = x(15, 0), xi = x(31, 16);
    ap_int<33> re = ap_int<33>(xr * c) + ap_int<33>(xi * s);
    ap_int<33> im = ap_int<33>(xi * c) - ap_int<33>(xr * s);
    return iq_t((ap_uint<16>(sat16w(im >> 15)), ap_uint<16>(sat16w(re >> 15))));
}
#endif
