/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_c6_cls.h: Classes of the A53's resource-element reads, shared by the plugin and the glue.
 */
/* ue_c6_cls.h -- the RE-read classes, shared by the plugin (rfsoc_ue_c6_abi.h) and the OAI glue / controller
 * (ue_c6.h): one definition of the numbers */
#ifndef UE_C6_CLS_H
#define UE_C6_CLS_H
/* the per-thread class of an RE read: set by the glue's hooks, default OTHER */
enum { C6C_OTHER = 0, C6C_SSB,   /* UE_thread pbch_processing: PBCH, timing, CFO, SSB RSRP, PRS (same scope) */
       C6C_PDCCH_FB,            /* OAI's PDCCH decode as the per-slot fallback (or PDCCH not in authority) */
       C6C_PDCCH_AUD,
       C6C_PDSCH_SW,            /* OAI's PDSCH decode (software owner, shadow) */
       C6C_CSI_FB,              /* OAI's CSI-RS / CSI-IM measurement (fallback, shadow) */
       C6C_CSI_AUD,
       C6C_TRS,                 /* CSI-RS for tracking (csi_type 0): always OAI's */
       C6C_N };
#endif
