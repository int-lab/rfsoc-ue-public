// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u8.h: Types of the CSI-RS / CSI-IM measurement core.
// CSI-RS / CSI-IM measurement sums in the fabric.
//
// In plain words. One core, `ue_meas`, takes one MEAS job per start (ap_ctrl_hs, as front cores) and reads the slot's
// REs from the RE ring (layout: symbol l, subcarrier k from point A at l * 3276 + k; at through low-priority
// arbiter). It sends back one record: NZP CSI-RS job -> CSI_MEAS: the exact |y|^2 sum and OAI's visit count, the
// gap-noise sums (OAI's "REs between the CSI-RS REs"), the per-RB / per-port LS channel exactly as OAI's int16
// arithmetic makes it, and wrap / full-scale counters
//   CSI-IM job     -> CSIIM_MEAS: exact sums r, i, r^2, i^2 and the RE count over OAI's CSI-IM pattern.
// The deciding (dB, noise formula, interpolation, RI, PMI, CQI) is the host finisher's (oracle/u8_meas_fin.c).
//
// Blocks inside the core
//   meas_gen  [ue_csirs_gen]  the CSI-RS Gold sequence of each used symbol into a small RAM meas_walk [ue_meas_rd +
//                             ue_meas_acc]  OAI's loop order (RB, CDM group, k', l'), one ring read per tick: first
//                             the gap REs k_prev + 1 .. k - 1 of the visit's symbol, then the CSI-RS RE itself; per
//                             RE the CDM group's gs ports in parallel (OAI's s loop reads the same RE gs times: same
//                             sums)
//   meas_im   [ue_meas_acc, CSI-IM path]  4 subcarriers per RB per unique symbol, DC skipped
//   meas_ind  [ue_meas_ind]   the record words
//   (ue_meas_job: the job compiler runs on the host, glue/fabric/u8_pack.h; the job FIFO in front belongs to the block design)
#ifndef UE_U8_H
#define UE_U8_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>

#define U8_NRE 3276          // ring symbol stride (U5_NRE)
#define U8_NSYM 14
#define U8_GRID (U8_NSYM * U8_NRE)
#define U8_NRB 273
#define U8_MAXP 8            // ports
#define U8_SEQW 128          // sequence RAM words (16 bits) per symbol: 2048 bits, m' <= 1023
#define U8_LSW (U8_NRB * U8_MAXP)

typedef ap_uint<128> u8_jobw_t;
typedef ap_axiu<64, 0, 0, 0> u8_rec_t;

// ---- MEAS job word
// common  [1:0] kind (1 NZP CSI-RS, 2 CSI-IM), [11:2] frame, [16:12] slot
// NZP [18:17] res, [20:19] csi_type, [30:21] scramb_id, [39:31] start_rb, [48:40] nr_of_rbs, [50:49] density, [54:51]
//         ports, [57:55] size (CDM groups), [60:58] gs (CDM group size), [61] k', [63:62] l' (max), [79:64] k_bar[4]
//         (4 bits each), [87:80] l_bar - l0 [4] (2 bits each), [99:88] j[4] (3 bits each), [103:100] alpha_x2,
//         [106:104] rho_x2, [108:107] pcoss, [109] ls_en, [113:110] l0
// CSI-IM  [25:17] start_rb, [35:26] nr_of_rbs, [44:36] bwp_size, [60:45] k[4], [76:61] l[4], [88:77] DC subcarrier
struct u8_job_t {
    ap_uint<2> kind;
    ap_uint<10> frame;
    ap_uint<5> slot;
    ap_uint<2> res, ctype;
    ap_uint<10> scramb;
    ap_uint<9> start, nrb;
    ap_uint<2> dens;
    ap_uint<4> ports;
    ap_uint<3> size, gs;
    ap_uint<1> kprime;
    ap_uint<2> lprime;
    ap_uint<4> kbar[4];
    ap_uint<2> loff[4];
    ap_uint<3> jj[4];
    ap_uint<4> alpha_x2;
    ap_uint<3> rho_x2;
    ap_uint<2> pcoss;
    ap_uint<1> ls_en;
    ap_uint<4> l0;
    // CSI-IM
    ap_uint<9> im_start, im_bwp;
    ap_uint<10> im_nrb;
    ap_uint<4> im_k[4], im_l[4];
    ap_uint<12> dc;
};

static inline u8_job_t u8_job_unpack(u8_jobw_t w) {
#pragma HLS INLINE
    u8_job_t j;
    j.kind = w(1, 0); j.frame = w(11, 2); j.slot = w(16, 12);
    j.res = w(18, 17); j.ctype = w(20, 19); j.scramb = w(30, 21); j.start = w(39, 31); j.nrb = w(48, 40);
    j.dens = w(50, 49); j.ports = w(54, 51); j.size = w(57, 55); j.gs = w(60, 58); j.kprime = w[61]; j.lprime = w(63, 62);
    for (int i = 0; i < 4; i++) {
#pragma HLS UNROLL
        j.kbar[i] = w(67 + 4 * i, 64 + 4 * i);
        j.loff[i] = w(81 + 2 * i, 80 + 2 * i);
        j.jj[i] = w(90 + 3 * i, 88 + 3 * i);
        j.im_k[i] = w(48 + 4 * i, 45 + 4 * i);
        j.im_l[i] = w(64 + 4 * i, 61 + 4 * i);
    }
    j.alpha_x2 = w(103, 100); j.rho_x2 = w(106, 104); j.pcoss = w(108, 107); j.ls_en = w[109]; j.l0 = w(113, 110);
    j.im_start = w(25, 17); j.im_nrb = w(35, 26); j.im_bwp = w(44, 36); j.dc = w(88, 77);
    return j;
}

// ---- records (64-bit words, last on the final word) ----------------------------------------------------------------
// CSI_MEAS   w0 [7:0] 0xC1, [9:8] kind 1, [19:10] frame, [24:20] slot, [26:25] res, [28:27] csi_type, [32:29] ports,
//               [41:33] n_ls (RBs in the LS block), [42] ls_en, [43] reject
//            w1 exact sum |y|^2 over OAI's visits (48 b used; OAI's uint32 sum = this mod 2^32)
//            w2 OAI's meas_count (visits incl. The s repeats) [31:0], gap RE count n [63:32]
//            w3 gap sum r, w4 gap sum i (signed), w5 gap sum r^2, w6 gap sum i^2
//            w7 [15:0] per-RE LS int16 wraps, [31:16] per-RB int16 sum wraps, [47:32] full-scale REs (-32768, -32768),
//               [63:48] ring reads of the walk
//            then the LS block: per RB of the window that the density keeps, ports values {Q [31:16], I [15:0]},
//            two per word (port 2q low, 2q + 1 high; an odd last port leaves the high half 0)
// CSIIM_MEAS w0 [7:0] 0xC2, [9:8] kind 2, [19:10] frame, [24:20] slot
//            w1 sum r, w2 sum i (signed), w3 sum r^2, w4 sum i^2, w5 count
#define U8_TAG_CSI 0xC1
#define U8_TAG_IM 0xC2

void ue_meas(u8_jobw_t jobw, const ap_uint<32> grid[U8_GRID], hls::stream<u8_rec_t> &rec);

#ifndef __SYNTHESIS__
// C-simulation tap: the generated CSI-RS value of every (RE, port) visit in walk order (test point CSI-a)
extern void (*u8_tap_tx)(int port, int l, int k, short re, short im);
#endif
#endif
