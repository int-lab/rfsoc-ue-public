// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_u7_ul.h: Uplink job format and the formats between ue_ul_job and the uplink chain.
// Host UL job format and the formats between ue_ul_job and the chain. One UL slot = one UL header descriptor
// + n_desc descriptors.
//
// Descriptor = header word H {type [7:0], len [23:8] = payload words after H} + len payload words; TLAST on the last
// payload word (framing of the GRID and PDSCH_CW jobs). Payload per type: 0x40 UL header, len 2: p0 frame [9:0], slot [14:10], n_desc
// [18:15] (descriptors that follow, <= 8), N_RB_UL [27:19], burst start [28], burst end [29], TA-target flag [30],
// PRACH slot [31], N_TA_offset (samples) [47:32], host sequence number [63:48]; p1 TA (samples, signed) [31:0] 0x41
// PUSCH_CW, len 2 + ceil(TBSize / 8): p0 = dlsch_front word 1 {TBSize B [19:0], BG [20], rv [22:21], Qm [26:23], Nl-1
// [28:27], pdu index [47:32], f offset [63:48]}, p1 = word 2 {G [23:0], Tbslbrm [47:24], last [48]}, TB words 0x42
// PUSCH_MAP, len 4: p0..p2 = ue_pusch_map words 1..3 (ue_pusch_map.h); At most 1 PUSCH, 2 PUCCH, 1 PRACH, 1 SRS per
// slot.
//
// ue_ul_job outputs per accepted slot:
//  fe: dlsch_front job {type 5, slot [20:16], frame [30:21]}, p0, p1, TB words (TLAST on the last)
//  mp: ue_pusch_map job {type 6, slot, frame}, p0, p1, p2 (TLAST on p2)
//  pc / pr / sr: the generator words (TLAST on the last)
//  cc: composer control (1 word): slot [4:0], frame [14:5], PUSCH [15] (its GRID jobs end with an END marker), SRS
//      PDUs [21:20], PUCCH PDUs [25:22], PRACH slot [26], N_RB_UL [35:27], PUSCH gain [51:36], seq [63:52] (low 12 bits)
//  tm: ue_ultime's w0 {frame [9:0], slot [14:10], used mask [28:15] = 0 (the composer's mask is OR-ed in after
//      composing), burst start [29], burst end [30], PRACH [31], Ncp [47:32], copies [51:48], prach_start / 16
//      [63:52]} and w1 {TA [31:0], N_TA_offset [47:32], TA-target flag [48]}
//  st: status record, 2 words per slot (also for late / early / format-error slots): w0 seq [15:0], frame [25:16],
//      slot [30:26], verdict [33:31] (0 sent, 1 late, 2 early, 3 format error), n_desc [37:34], accepted mask [45:38]
//      (bit i = descriptor i forwarded), first reject code [49:46], first rejected descriptor [52:50], PUSCH [53],
//      PRACH [54], clip [55] w1 per-symbol clip mask [13:0], peak per-symbol requested power [61:14] (units of the
//      power model below) Reject codes (4 bits): 1 late slot, 2 early slot, 3 format (len / TLAST / n_desc /
//      descriptor outside a slot), 4 unknown type, 5 PUSCH_CW fields (Nl != 1, len != TB words, Qm, G 0, second CW),
//      6 PUSCH_MAP fields (ue_pusch_map's rules for 1 layer / port 0 / no precoding; G or Qm != the CW's), 7
//      PUSCH_MAP without an accepted CW, 8 PUCCH fields (ue_pucch's rules), 9 more than 2 PUCCH, 10 PRACH fields /
//      second PRACH, 11 SRS fields / second SRS, 12 grid PDU in a PRACH slot (OAI sends no grid in a PRACH slot:
//      dropped here, not an error) Power model: per grid PDU
//  n_RE = REs per symbol: PUSCH 12 n_RB, PUCCH 12 (F2: 12 n_PRB), SRS M_sc; lvl = register byte per channel 0 PUSCH,
//  1 PUCCH, 2 SRS = the channel's mean RE power at AMP relative to PUSCH data, x 64: PUSCH 64, PUCCH / SRS 128 = +3
//  dB, added on every symbol the PDU occupies; clip when a symbol's sum > p_max (register; the job compiler's ceiling
//  for the configured DAC full scale).
#ifndef UE_U7_UL_H
#define UE_U7_UL_H
#include "ue_u7.h"
enum { UJ_HDR = 0x40, UJ_CW = 0x41, UJ_MAP = 0x42, UJ_PUCCH = 0x43, UJ_PRACH = 0x44, UJ_SRS = 0x45 };
enum { RJ_LATE = 1, RJ_EARLY = 2, RJ_FMT = 3, RJ_TYPE = 4, RJ_CW = 5, RJ_MAP = 6, RJ_NOCW = 7, RJ_PUCCH = 8, RJ_PUCCH_N = 9,
       RJ_PRACH = 10, RJ_SRS = 11, RJ_PRACH_SLOT = 12 };
// END marker of a PUSCH_MAP's GRID jobs: header word {type 1, END [56], no data [57] (rejected / late / f miss), n
// [55:44] = 0}, TLAST 1
#define GJ_END_BIT 56
#define GJ_NODATA_BIT 57
#endif
