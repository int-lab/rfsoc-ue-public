// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// d9_rot.h: Lane rotation as a logarithmic shifter.
// Lane rotation (from the author's O-DU) by a variable amount as an explicit log shifter (stages of 2:1 selects with constant
// indices: about half the LUTs of an N:1 mux per output lane). out[t] = in[(t + sh) mod N], t < M.
#ifndef D9_ROT_H
#define D9_ROT_H
#include <ap_int.h>
template <int N, int LG, int M, typename T>
static inline void d9_rotl(const T in[N], T out[M], ap_uint<LG> sh) {
#pragma HLS INLINE
    T x[LG + 1][N];
#pragma HLS ARRAY_PARTITION variable = x complete dim = 0
    for (int t = 0; t < N; t++) {
#pragma HLS UNROLL
        x[0][t] = in[t];
    }
    for (int k = 0; k < LG; k++) {
#pragma HLS UNROLL
        for (int t = 0; t < N; t++) {
#pragma HLS UNROLL
            x[k + 1][t] = sh[k] ? x[k][(t + (1 << k)) % N] : x[k][t];
        }
    }
    for (int t = 0; t < M; t++) {
#pragma HLS UNROLL
        out[t] = x[LG][t];
    }
}
#endif
