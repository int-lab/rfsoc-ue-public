/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_ulpath.h: Skips the software uplink path for slots that the fabric makes.
 */
/* The UL slot path on the A53.
 *
 * OAI's software uplink queues on the two UL actors; under UL traffic (full-band PUSCH) it stalls OAI's TX barrier
 * chain by ms, P10 leads fall under the guard, the TX chain falls a frame behind ("Error in ul config consistency"),
 * the BSR PUSCH never airs, "SR not served" -> RA.
 *
 * UE_FAB_ULPATH. Only with UE_FAB_UL_COVER=0
 *   1 = (a) the pacer's TX lead = the board's ulsrc hold H before merge (FABSRC 3), as with UE_FAB_UL_COVER 1; (b) a slot
 *       the late guard keeps in OAI (verdict 104) that carries a PUSCH is NOT made by OAI either (P10 returns 1, P11
 *       suppresses the write = DTX on air; the gNB's HARQ retransmits): its software ULSCH costs ms on the A53 and
 *       could never meet the pacer's send point (lead at P10 < the guard); PUCCH / SRS / PRACH-only kept slots stay
 *       in OAI (cheap; they may still make it); (c) a PRACH slot stays in OAI as with UE_FAB_UL_COVER 1 while
 *       UE_FAB_UL_PRACH_HOST is 1.
 *   2 = as 1, and EVERY guard-kept slot is not made by OAI (DTX).
 * With UE_FAB_UL_COVER 1 the knob is ignored (logged). */
#ifndef UE_FAB_ULPATH_H
#define UE_FAB_ULPATH_H

#define ULPATH_V_GUARD 104 /* ue_fab_p10's verdict for a slot the late guard kept in OAI */
#define ULPATH_T_PRACH 1   /* ue_fab_p10's `types` bits: PRACH 1, PUSCH 2, SRS 4, PUCCH 8 */
#define ULPATH_T_PUSCH 2

/* values other than 1 / 2 = off */
static inline int ulpath_mode(int knob, int ul_cover)
{
  if (ul_cover)
    return 0;
  return (knob == 1 || knob == 2) ? knob : 0;
}

/* 1 = the guard-kept slot is not made by OAI (DTX) */
static inline int ulpath_kept_skip(int mode, int verdict, int types)
{
  if (verdict != ULPATH_V_GUARD)
    return 0;
  if (mode == 2)
    return 1;
  if (mode == 1)
    return (types & ULPATH_T_PUSCH) != 0;
  return 0;
}

/* 0 = OAI makes it */
static inline int ulpath_p10_take(int mode, int auth, int sent, int verdict, int types)
{
  if (auth && sent)
    return 1;
  return mode && ulpath_kept_skip(mode, verdict, types);
}

/* 1 = a PRACH slot stays in OAI in authority verdict 105 */
static inline int ulpath_prach_host(int ul_cover, int mode, int prach_host)
{
  return prach_host && (ul_cover || mode > 0);
}

/* 1 = rfsoc_fabctl sets the pacer's lead to the board's hold H (and checks it) before it writes merge (FABSRC 3) */
static inline int ulpath_lead_h(int ul_cover, int mode)
{
  return ul_cover || mode > 0;
}

#endif
