// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_hb.cpp: Half-band filters for 40 MHz (decimation by 2 and interpolation by 2).
// ue_hb: half-band x2 decimator (RX) and x2 interpolator (TX) for 40 MHz (61.44 MS/s from the converters' 122.88
// MS/s), bypassed at 100 MHz. One call = one rf_clk tick.
//
// Filter: 23-tap half-band, coefficients c[k] (k = 0..22) in units of 2^-17, symmetric, every second tap zero, centre
// 65536, sum exactly 2^17 (DC gain 1). Designed by ue_hb/hb_ref.py (Parks-McClellan, half-band trick): pass band
// 0-19.08 MHz ripple 0.0024 dB, stop band from 42.36 MHz 72.9 dB with the quantised coefficients (spec: <= 0.05 dB,
// >= 60 dB; hb_ref.py prints HB_SPEC).
//
// RX (rate61 = 1): x(t) = ADC sample of this tick (I and Q each); y(t) = sat16((sum c[k] x(t-k) + 2^16) >> 17), valid
//   at the sample strobes (tick even). Bypass (rate61 = 0): y(t) = x(t), valid every tick. TX (rate61 = 1): v(t) =
//   scheduler sample if its valid bit is set, else 0 (zero stuffing); z(t) = sat16((sum c[k] v(t-k) + 2^15) >> 16)
//   (gain 2: the centre phase is an exact copy). Bypass: z(t) = v(t). The PA gate travels with the TX samples and is
//   delayed by the interpolator's group delay (11 ticks at 61.44, 0 in bypass), so gate and DAC samples leave this
//   core aligned; the converter / pin difference L - P is folded into the scheduler's lead / lag registers by the
//   daemon. Loop (loop = 1, digital loop for check B'2): the RX input is z(t) instead of the ADC; the DAC gets zeros
//   and the gate is forced off. Valid only while run = 1 (rx valid bit 0 when stopped).
#include "../common/ue3_common.h"

#define NT 23
#define HC 11                          // centre tap
static const int C_ODD[6] = {-124, 605, -1885, 4751, -11412, 40833};   // c[0], c[2], ..., c[10] (= c[22], ..., c[12])

static inline ap_int<16> sat16(ap_int<40> v) {
#pragma HLS INLINE
    return v > 32767 ? ap_int<16>(32767) : v < -32768 ? ap_int<16>(-32768) : ap_int<16>(v);
}
// symmetric 23-tap sum (pre-add pairs), centre separately; d[0] = newest
static inline ap_int<40> hb_sum(const ap_int<16> d[NT]) {
#pragma HLS INLINE
    ap_int<40> acc = ap_int<40>(d[HC]) * 65536;
    for (int j = 0; j < 6; j++) {
#pragma HLS UNROLL
        ap_int<17> pre = ap_int<17>(d[2 * j]) + ap_int<17>(d[NT - 1 - 2 * j]);
        acc += ap_int<40>(pre * ap_int<18>(C_ODD[j]));
    }
    return acc;
}

void ue_hb(hls::stream<adc_t> &adc_i, hls::stream<adc_t> &adc_q, ap_uint<34> txi, ap_uint<1> run, ap_uint<64> tick,
           ap_uint<1> rate61, ap_uint<1> loop, hls::stream<iq_t> &dac, ap_uint<33> &rxo, ap_uint<1> &gate)
{
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
#pragma HLS INTERFACE mode=axis port=adc_i register_mode=off
#pragma HLS INTERFACE mode=axis port=adc_q register_mode=off
#pragma HLS INTERFACE mode=axis port=dac register_mode=off
#pragma HLS INTERFACE mode=ap_none port=txi
#pragma HLS INTERFACE mode=ap_none port=run
#pragma HLS INTERFACE mode=ap_none port=tick
#pragma HLS INTERFACE mode=ap_none port=rate61
#pragma HLS INTERFACE mode=ap_none port=loop
#pragma HLS INTERFACE mode=ap_none port=rxo
#pragma HLS INTERFACE mode=ap_none port=gate
#pragma HLS PIPELINE II=1 style=flp
    static ap_int<16> xi[NT], xq[NT], vi[NT], vq[NT];
#pragma HLS ARRAY_PARTITION variable=xi complete
#pragma HLS ARRAY_PARTITION variable=xq complete
#pragma HLS ARRAY_PARTITION variable=vi complete
#pragma HLS ARRAY_PARTITION variable=vq complete
    static ap_uint<16> gd = 0;           // gate history, bit 0 = this tick

    bool r61 = rate61, lp = loop;
    // ---- TX: zero-stuffed interpolation ----
    bool tv = txi[32];
    ap_int<16> ti = tv ? ap_int<16>(txi(15, 0)) : ap_int<16>(0);
    ap_int<16> tq = tv ? ap_int<16>(txi(31, 16)) : ap_int<16>(0);
    for (int k = NT - 1; k > 0; k--) {
#pragma HLS UNROLL
        vi[k] = vi[k - 1]; vq[k] = vq[k - 1];
    }
    vi[0] = ti; vq[0] = tq;
    ap_int<16> zi, zq;
    if (r61) { zi = sat16((hb_sum(vi) + 32768) >> 16); zq = sat16((hb_sum(vq) + 32768) >> 16); }
    else { zi = ti; zq = tq; }
    gd = (gd(14, 0), ap_uint<1>(txi[33]));
    bool g = r61 ? bool(gd[HC]) : bool(gd[0]);
    iq_t z = (ap_uint<16>(zq), ap_uint<16>(zi));
    dac.write(lp ? iq_t(0) : z);        // the RFDC always accepts (as ofdm_tx's DAC write)
    gate = (lp || !run) ? 0 : (int)g;

    // ---- RX: decimation ----
    adc_t ai = 0, aq = 0;
    if (!adc_i.empty() && !adc_q.empty()) { adc_i.read(ai); adc_q.read(aq); }
    ap_int<16> xin_i = lp ? zi : ap_int<16>(ai), xin_q = lp ? zq : ap_int<16>(aq);
    for (int k = NT - 1; k > 0; k--) {
#pragma HLS UNROLL
        xi[k] = xi[k - 1]; xq[k] = xq[k - 1];
    }
    xi[0] = xin_i; xq[0] = xin_q;
    ap_int<16> yi, yq;
    if (r61) { yi = sat16((hb_sum(xi) + 65536) >> 17); yq = sat16((hb_sum(xq) + 65536) >> 17); }
    else { yi = xin_i; yq = xin_q; }
    bool rv = run && ce_of(tick, r61);
    rxo = (ap_uint<1>(rv), ap_uint<16>(yq), ap_uint<16>(yi));
}
