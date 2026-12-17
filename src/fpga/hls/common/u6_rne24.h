// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// u6_rne24.h: Round-to-nearest-even to 24 significant bits, as used by the PDCCH cores.
// Round-to-nearest-even of an integer to 24 significant bits: the float32 rounding of an exact integer (|n| < 2^43).
// The IEEE float add of two integer-valued floats a + b equals rne24(a + b) computed on the integers (proof: the
// exact sum is an integer, IEEE returns RN(exact sum), and RN to float32 of an integer keeps 24 significant bits with
// ties to even; no subnormals or overflow at these magnitudes). Checked natively in tb/rne24_check.cpp (O-DU). one
// change: the leading-one search is countLeadingZeros() instead of a 44-step select chain (same value; shorter logic
// path).
#ifndef RNE24_H
#define RNE24_H
#include <ap_int.h>
static inline ap_int<44> rne24(ap_int<44> n) {
#pragma HLS INLINE
    const bool neg = n < 0;
    const ap_uint<44> m = neg ? ap_uint<44>(-n) : ap_uint<44>(n);
    const ap_uint<6> p = m == 0 ? ap_uint<6>(0) : ap_uint<6>(43 - m.countLeadingZeros());   // index of the most significant 1
    if (p <= 23) return n;
    const ap_uint<5> sh = ap_uint<5>(p - 23);         // 1 .. 20 bits dropped
    ap_uint<44> q = m >> sh;
    const ap_uint<44> rem = m & ((ap_uint<44>(1) << sh) - 1), half = ap_uint<44>(1) << (sh - 1);
    if (rem > half || (rem == half && q[0])) q++;
    const ap_uint<44> r = q << sh;
    return neg ? ap_int<44>(-ap_int<45>(r)) : ap_int<44>(r);
}
#endif
