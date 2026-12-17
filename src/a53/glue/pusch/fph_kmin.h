/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_kmin.h: The smallest K2 that the gNB can grant in this cell.
 */
/* the smallest K2 the gNB can grant in this cell (its min_rxtxtime m). In plain words: OAI's gNB puts an S-slot entry
 * with K2 = 5 into the uplink time-domain table (TDA) whatever m is, but its scheduler only looks at UL slots >= now
 * + m, so with m 7 / 6 that entry is never granted (live: 0 of 94 000 grants). The F-PUSCH arming rules looked at
 * every entry and refused m 7 / 6 / 5 because of it. The UE cannot read m from RRC: the operator's stage gives it
 * (UE_FAB_FP_KMIN = m).
 *   - entries with K2 < kmin are left out of the frame offsets, the order rule and the mode-3 (shadow) rule; they STAY in the table the
 *     board gets, so a grant that uses one anyway is decoded, refused as a duplicate (its slot was already decided) and reported;
 *   - an UL slot that no remaining entry reaches still needs its one header-only job (it may carry a PUCCH): its deciding DL slot is the
 *     latest PDCCH slot (K >= kmin) that lies strictly before every slot that can grant a later UL slot (fph_frm_off; m 7: the S slot at 7,
 *     m 6: at 6, m 5: the U slot at 6). */
#ifndef FPH_KMIN_H
#define FPH_KMIN_H
void fph_set_kmin(int kmin); /* 0..15; before the first derivation / arm check (the UE's fab_init), never while armed */
int fph_get_kmin(void);
/* The comparison is a diagnosis (the board built and sent the TB already; the mirror follows the report's maps either
 * way), it costs ~20 000 A53 instructions per TB. The first FPH_CHK_FIRST new TBs of every epoch are always compared.
 * In shadow every TB is compared: the A53 sends it. */
#ifndef FPH_CHK_FIRST
#define FPH_CHK_FIRST 200 /* (a test builds with 2) */
#endif
void fph_set_chk_n(int n);          /* 1..64, before the session */
uint32_t fph_chk_skipped(void);     /* new TBs not compared because of n > 1 (not counted in tb_checked / tb_unchecked) */
/* The fabric reads the TB of a HARQ process again from its store and reports the CRC-32 of what it read (RF_CRC); the
 * host kept the CRC of that process's new TB (the A53's own re-made copy has the same one: shadow_check) and
 * compares. Counting only, never a decision. */
typedef struct {
  uint32_t eq, diff, nochk;         /* equal / different (a wrong or overwritten TB went on the air) / not checkable (no report of the new TB in this epoch) */
  uint32_t eq_own;                  /* of eq: the new TB itself had not been compared with the A53's copy (CHK_N, staging lag): equal to the fabric's first report only */
  uint16_t ul_new, ul_re;           /* the last difference: UL slots (0..20479) of the new TB and of the repeat, HARQ process, sizes, CRCs */
  uint8_t pid;
  uint32_t tbs_new, tbs_re, crc_new, crc_re;
  uint32_t slot[2][8];
} fph_rtx_t;
const fph_rtx_t *fph_rtx_n(void);
/* Counting only, never a decision; fp_nohook itself counts as before. The glue says how the DCI list of a DL slot
 * reached OAI (FPH_FB_*: P12's outcome). "missing" = the list came too late for OAI (a stall of the A53): the grant
 * was real, the fabric decoded and served it, OAI never saw it. If the gNB then asks for that TB again, OAI takes the
 * repeat for new data (it did not see the NDI change) = one fp_cons harq with the same cause (harq below). The
 * fabric's data, its retransmission and its NDI are right in both cases. */
typedef struct {
  uint32_t miss;                    /* of fp_nohook: OAI did not get the slot's DCI list */
  uint32_t ovr;                     /* served grants whose report was overwritten before OAI's slot thread came to it (> 64 slots behind): NOT in fp_nohook */
  uint32_t harq;                    /* of fp_cons harq: the repeat of a TB of 'miss' */
  uint32_t n;                       /* events; the fields below: the last one */
  uint16_t dl, ul; uint8_t pid, ndi, retx, fb;
} fph_nh_t;
const fph_nh_t *fph_nh(void);
void fph_nh_p12(int (*f)(uint16_t dl)); /* before the session; dl = 0..20479 -> FPH_FB_*, 0 = not known (any more) */
#endif
