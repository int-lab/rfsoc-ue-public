/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s10f_blk.h: Status block of the optional uplink-job hand-over.
 */
#ifndef R5S10F_BLK_H
#define R5S10F_BLK_H
#include <stdint.h>
#define R5S10F_OFF 0x92400u
#define R5S10F_MAGIC 0x46303153u /* "S10F" (the same block, 21 fields appended; 17 more; 4 more) */
enum {
  R5S10F_K_PUSCH_EXP = 0, R5S10F_K_PUSCH_SENT, R5S10F_K_PUSCH_DTX, R5S10F_K_DTX_NOGRANT, R5S10F_K_DTX_NOTPACKED, R5S10F_K_DTX_NOJOB,
  R5S10F_K_TAIL_LATE, R5S10F_K_KEEP, R5S10F_K_PRACH, R5S10F_K_REC_SLOTS, R5S10F_K_REC_SENT, R5S10F_K_REC_MISS, R5S10F_K_REC_NOTHING,
  R5S10F_K_OLD, R5S10F_K_SEG_STEPS, R5S10F_K_SEG_MAX_US, R5S10F_K_SEG_MAX_BYTES, R5S10F_K_HASH_STEPS, R5S10F_K_HASH_MAX_US,
  R5S10F_K_HASH_INLINE, R5S10F_K_HASH_DEFER, R5S10F_K_HASH_LAG_MAX_US, R5S10F_K_URG_LATER, R5S10F_K_B1_NOHOLD,
  R5S10F_K_MB_SEG_OLD_NS, R5S10F_K_MB_SEG_NEW_NS, R5S10F_K_MB_HASH_NS, R5S10F_K_MB_DONE, R5S10F_K_FIN_SLOTS,
  R5S10F_K_LATE_EQ, R5S10F_K_LATE_DIFF, R5S10F_K_LATE_ABANDON, R5S10F_K_LATE_OPEN,
  R5S10G_K_MB_HASH_SLOW_NS, R5S10G_K_MB_HASH_COLD_NS, R5S10G_K_MB_CPY_COLD_NS, R5S10G_K_LEAD, R5S10G_K_TPK_SEED,
  R5S10G_K_ST_N1, R5S10G_K_ST_N2, R5S10G_K_ST_N3, R5S10G_K_ST_N4, R5S10G_K_ST_N5, R5S10G_K_ST_N6, R5S10G_K_ST_N7, R5S10G_K_ST_N8,
  R5S10G_K_ST_US1, R5S10G_K_ST_US2, R5S10G_K_ST_US3, R5S10G_K_ST_US4, R5S10G_K_ST_US5, R5S10G_K_ST_US6, R5S10G_K_ST_US7, R5S10G_K_ST_US8,
  /* appended: the split step kinds 9..15 (job check-word chunk, background verdict, job close, kept-snapshot import,
    poll, touch, r5u2 check word in a segment gap; count + total us), the gap-bg / touch step counts, the boot COLD
    check-word rate */
  R5S10H_K_ST_N9, R5S10H_K_ST_N10, R5S10H_K_ST_N11, R5S10H_K_ST_N12, R5S10H_K_ST_N13, R5S10H_K_ST_N14, R5S10H_K_ST_N15,
  R5S10H_K_ST_US9, R5S10H_K_ST_US10, R5S10H_K_ST_US11, R5S10H_K_ST_US12, R5S10H_K_ST_US13, R5S10H_K_ST_US14, R5S10H_K_ST_US15,
  R5S10H_K_GAPBG, R5S10H_K_TOUCH, R5S10H_K_TPK_COLD,
  /* appended: the URGENT grant rule (r5s10_urg): steps let through past the slot budget / DCI window (import, r5u2
    check word, pack), background-verdict chunks held while a grant is urgent */
  R5S10I_K_URG_IMP, R5S10I_K_URG_BG, R5S10I_K_URG_PACK, R5S10I_K_URG_HOLD,
  R5S10F_K_N };
#define R5S10F_K_NAMES "pusch_exp", "pusch_sent_slots", "pusch_dtx_slots", "dtx_nogrant", "dtx_notpacked", "dtx_nojob", "tail_late_slots", \
  "keep_slots", "prach_slots", "rec_slots", "rec_sent", "rec_miss", "rec_nothing", "old_slots", "seg_steps", "seg_max_us", "seg_max_bytes", \
  "hash_steps", "hash_max_us", "hash_inline", "hash_defer", "hash_lag_max_us", "urgent_later", "b1_nohold", "mb_seg_old_ns", "mb_seg_new_ns", \
  "mb_hash_ns", "mb_done", "fin_slots", "late_eq", "late_diff", "late_abandon", "late_abandon_open", \
  "mb_hash_slow_ns", "mb_hash_cold_ns", "mb_cpy_cold_ns", "lead_chunks", "tpk_seed", \
  "st_n_import", "st_n_pack", "st_n_copy", "st_n_fnv", "st_n_bg", "st_n_post", "st_n_pullscan", "st_n_pull", \
  "st_us_import", "st_us_pack", "st_us_copy", "st_us_fnv", "st_us_bg", "st_us_post", "st_us_pullscan", "st_us_pull", \
  "st_n_hash", "st_n_bgv", "st_n_close", "st_n_impk", "st_n_poll", "st_n_touch", "st_n_gapbg", \
  "st_us_hash", "st_us_bgv", "st_us_close", "st_us_impk", "st_us_poll", "st_us_touch", "st_us_gapbg", "gapbg_steps", "touch_steps", "tpk_cold", \
  "urg_imp", "urg_bg", "urg_pack", "urg_hold"
#define R5S10E_RSV_NAMES "fnv_by_job", "grant_wait", "grant_wait_hit", "urgent", "rsv4", "orphan_pulls"
typedef struct {
  volatile uint32_t magic, ver;
  volatile uint32_t k[R5S10F_K_N];
} r5s10f_blk_t;
_Static_assert(R5S10F_OFF >= R5S10_RST_OFF + sizeof(r5s10_rst_t) && R5S10F_OFF + sizeof(r5s10f_blk_t) <= R5S10_AREA_OFF + R5S10_AREA_BYTES, "s10f");
#endif
