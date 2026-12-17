// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant_top.h: F-PUSCH grant core: interface and order of events.
/*   1. a `dir` word from ue_ulstage (FLUSH / BASE / CTL / ENT, ue_ulstage.h) - always first, so a FLUSH never waits;
 *   2. drop marker (1 x 32, 0xDF) -> every TB-store entry invalid (stored-TB rule)
 *   3. else the framer's time-out walk.
 * Streams: fork 32 bit (dcifork FIFO); dir 72 bit (ue_ulstage); job 64 + TLAST; rec 64 + TLAST (ULG_REC, 9 words; ->
 * a whole-record drop FIFO -> ue_recmux, so it never holds the core). Wires to ue_ulstage: g_base / g_rd (release),
 * g_ack (FLUSH acknowledgement).
 * Registers: the table `tab` (ue_ulgrant_tab.h; s_axilite array, ap_memory with -DUG_RTLSIM); counters `cnt` (FPC_*). */
#ifndef UE_ULGRANT_TOP_H
#define UE_ULGRANT_TOP_H
#include <ap_int.h>
#include <hls_stream.h>
#include <ap_axi_sdata.h>
#include "ue_ulstage.h"
#include "ue_ulgrant_tab.h"

typedef ap_axiu<64, 0, 0, 0> ugw_t;
typedef ap_uint<32> ugf_t;
enum {
  FPC_DCI_SEEN = 0, FPC_DCI_OURS, FPC_OFF, FPC_SRV_NEW, FPC_SRV_RETX, FPC_SRV_NODATA, FPC_RETX_NO_TB, FPC_FRM_HDR, FPC_FRM_TMO,
  FPC_FRM_MISS, FPC_INV_ALL, FPC_INV_FORK, FPC_DFORK_DROP, FPC_BYTES_SDU, FPC_BYTES_PAD, FPC_BSR_SENT, FPC_PHR_SENT,
  FPC_PHR_NOROOM, FPC_FLUSH, FPC_BADW, FPC_GATHER_MAX, FPC_JOBS, FPC_RECS,
  FPC_REF0 = 32, /* + FR_* reason */
  FPC_N = 64
};
#define FPT_STORE_W 4096 /* TB-store words per pid (32 kB) */

void ue_ulgrant(hls::stream<ugf_t> &fork, hls::stream<dirw_t> &dir, hls::stream<ugw_t> &job, hls::stream<ugw_t> &rec,
                ap_uint<64> *ddr, const ap_uint<32> tab[FPT_WORDS], hls::stream<ap_uint<32> > &now, volatile ap_uint<16> *g_base0,
                volatile ap_uint<16> *g_base1, volatile ap_uint<18> *g_rd0, volatile ap_uint<18> *g_rd1, volatile ap_uint<9> *g_ack,
                ap_uint<32> cnt[FPC_N], ap_uint<32> &state);
#ifndef __SYNTHESIS__
extern uint32_t ug_csim_gather;
extern bool ug_csim_reset;      /* C-sim: the next pass is the reset pass (as after rstn_ul) */
#endif
#endif
