// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant_plan.cpp: The packing plan as a stand-alone core (for its test).
// F-PUSCH: ue_ulgrant's packing plan kernel (header ue_ulgrant_plan.h). Rules = fp_pack's (ue_ulgrant.cpp),
// arithmetic modular in 32 bits where the model's is (uint32 LCG bytes, int32 LC remainders compared as unsigned).
// Block-level ap_ctrl_hs top: csynth gives the plan's latency for both schedules. The
// body is in ue_ulgrant_plan_core.h (fpp_plan), which ue_ulgrant's production top uses too.
#include "ue_ulgrant_plan_core.h"

void ue_ulgrant_plan(const fpp_went_t win0[FPP_WIN], const fpp_went_t win1[FPP_WIN], const ap_uint<16> lc_tab[FPP_ROWS],
                     const ap_int<33> lc_base[FPP_ROWS], const ap_uint<32> lc_pol[FPP_ROWS], ap_uint<8> pol, ap_uint<18> T,
                     ap_uint<1> bsr_per, ap_uint<1> phr_on,
                     fpp_step_t step[FPP_STEPS], ap_uint<7> &n_step, ap_uint<32> &map0, ap_uint<32> &map1, ap_uint<18> &cur_o,
                     ap_uint<18> &sdu_bytes, ap_uint<3> &bsr_type, ap_uint<3> &bsr_lcg, ap_uint<5> &bsr_idx,
                     ap_uint<64> &lcg_idx, ap_uint<1> &phr, ap_uint<1> &noroom)
{
#pragma HLS INTERFACE mode=ap_ctrl_hs port=return
  fpp_plan(win0, win1, lc_tab, lc_base, lc_pol, pol, T, bsr_per, phr_on, step, n_step, map0, map1, cur_o, sdu_bytes, bsr_type, bsr_lcg,
           bsr_idx, lcg_idx, phr, noroom);
}
