/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_ul2s_oai.h: Copies OAI's uplink SDUs into the R5's shared memory: OAI adapter.
 */
/* Needs OAI's MAC headers (NR_UE_MAC_INST_t, get_scheduling_info_from_lcid).
 *   ul2s_oai_pre   at the START of nr_ue_get_sdu (before nr_update_bsr): the LC table (lc_ordered_list order) + PHR configured ->
 *                  ul2s_cfg; LCID_buffer_remain per row, phr_reporting, BSR_reporting_active & PERIODIC -> ul2s_pre
 *                  + per row OAI's round-0 PBR target and the Bj <= 0 / suspended exclusion (the packer's pc.r0 / pc.excl)
 *                  (= the inputs the F-PUSCH reference generator gave OAI's nr_ue_get_sdu for the packer's bit-exact proof) */
#ifndef R5S6_UL2S_OAI_H
#define R5S6_UL2S_OAI_H
#include "r5s6_ul2s_core.h"

static inline void ul2s_oai_pre(ul2s_t *u, NR_UE_MAC_INST_t *mac)
{
  uint8_t lc[FP_MAX_LC][3];
  int32_t remain[FP_MAX_LC];
  uint32_t r0[FP_MAX_LC];
  uint8_t excl = 0;
  memset(r0, 0, sizeof r0);
  memset(lc, 0, sizeof lc);
  memset(remain, 0, sizeof remain);
  int n = 0;
  for (int i = 0; i < mac->lc_ordered_list.count && n < FP_MAX_LC; i++) {
    const nr_lcordered_info_t *l = mac->lc_ordered_list.array[i];
    const NR_LC_SCHEDULING_INFO *si = get_scheduling_info_from_lcid(mac, l->lcid);
    const int ok = si->LCGID != NR_INVALID_LCGID && l->lcid >= 1 && l->lcid <= 32;
    lc[n][0] = (uint8_t)ok, lc[n][1] = (uint8_t)l->lcid, lc[n][2] = (uint8_t)(ok ? si->LCGID : 0);
    remain[n] = ok ? si->LCID_buffer_remain : 0;
    r0[n] = l->pbr < (1u << 24) ? l->pbr : 0u; /* OAI's round-0 target (get_num_bytes_to_reqlc: pbr; UINT_MAX = infinite) */
#ifdef UL2S_CTL_NOR0
    r0[n] = 0;
#endif
    if (l->rb_suspended || si->Bj <= 0)
      excl |= (uint8_t)(1u << n); /* select_logical_channels: only Bj > 0, not suspended */
    n++;
  }
  ul2s_cfg(u, (const uint8_t(*)[3])lc, n, mac->scheduling_info.phr_info.is_configured);
  ul2s_pre(u, remain, mac->scheduling_info.phr_info.is_configured && mac->scheduling_info.phr_info.phr_reporting,
           (mac->scheduling_info.BSR_reporting_active & NR_BSR_TRIGGER_PERIODIC) != 0, r0, excl);
}
#endif
