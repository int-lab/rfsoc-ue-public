/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_page.h: Counters page of the R5's uplink data path.
 */
#ifndef R5S6_PAGE_H
#define R5S6_PAGE_H
#include <stdint.h>

#define R5S6_OFF 0x1F400u
#define R5S6_BYTES 0x800u
#define R5S6_MAGIC 0x36533552u /* "R5S6" */
#define R5S6_VERSION 1u

enum { R5S6_ST_OFF = 0, R5S6_ST_ON = 1, R5S6_ST_NOROOM = 2, R5S6_ST_OCMBAD = 3 };
enum {
  R5S6_K_STATE = 0, R5S6_K_SHM_LEN, R5S6_K_GRANTS, R5S6_K_DCI, R5S6_K_DCI_DONE, R5S6_K_NOREF, R5S6_K_NOCFG, R5S6_K_CFG_GEN,
  R5S6_K_CFG_INIT, R5S6_K_PULLS, R5S6_K_PULL_BAD, R5S6_K_PULL_NOGRANT, R5S6_K_PULL_LATE, R5S6_K_PULL_PUTFAIL, R5S6_K_LEFTOVER,
  R5S6_K_PACKED, R5S6_K_PK_NEW, R5S6_K_PK_RETX, R5S6_K_PK_NODATA_RETX, R5S6_K_PK_NODATA_UNTR, R5S6_K_REFUSED, R5S6_K_NOPULL,
  R5S6_K_EXPIRED, R5S6_K_HIST, R5S6_K_PEND_FULL, R5S6_K_POSTED, R5S6_K_SHD2_FULL, R5S6_K_DEFER, R5S6_K_IMPORTS, R5S6_K_IMP_ENT,
  R5S6_K_BLOCK_MAX_TICKS, R5S6_K_BLOCK_MAX_KIND, R5S6_K_PACK_MAX_TICKS, R5S6_K_PACK_MAX_TBS, R5S6_K_COPY_MAX_TICKS,
  R5S6_K_IMP_MAX_TICKS, R5S6_K_FNV_MAX_TICKS, R5S6_K_BG_MAX_TICKS, R5S6_K_UL_FRAMES_WRITTEN, R5S6_K_IDLE_CALLS,
  R5S6_K_C_NDI_MISSED, R5S6_K_C_HORIZON, R5S6_K_C_BG_SYNC, R5S6_K_C_STG_DROP, R5S6_K_C_GAP, R5S6_K_C_CHK_RETRY, R5S6_K_C_TORN,
  R5S6_K_C_FENCED, R5S6_K_C_SHD_SKIP, R5S6_K_C_UNTRUSTED, R5S6_K_C_NODATA, R5S6_K_C_WIN, R5S6_K_C_GEN, R5S6_K_GEN_ACK,
  R5S6_K_HZ_LAG_MAX,
  /* the step scheduler (DL first; bounded steps; the learned costs, system-counter ticks per KiB) */
  R5S6_K_S7_DEFER_ROOM, R5S6_K_S7_DEFER_SLOT, R5S6_K_S7_STEP_OVER, R5S6_K_S7_TPK_IMP, R5S6_K_S7_TPK_COPY, R5S6_K_S7_TPK_FNV,
  R5S6_K_S7_TPK_BG, R5S6_K_S7_EST_PACK_MAX,
  /* the BOOT-TIME MICRO-BENCHMARK (r5s6_mbench, once, before arming): ns per KiB (cycles: the R5 PMU counter, ns at
    R5S7_MB_MHZ) */
  R5S6_K_S7_MB_DONE, R5S6_K_S7_MB_NC_RD_W, R5S6_K_S7_MB_NC_RD_B, R5S6_K_S7_MB_INV_LINE_PS, R5S6_K_S7_MB_WB_COLD_W, R5S6_K_S7_MB_WB_WARM_W,
  R5S6_K_S7_MB_WB_COLD_B, R5S6_K_S7_MB_ST_WR, R5S6_K_S7_MB_ST_RD, R5S6_K_S7_MB_CP_ST_NC, R5S6_K_S7_MB_FNV_ST, R5S6_K_S7_MB_CHK_ST,
  R5S6_K_S7_MB_NC_WR,
  /* the staging mirror + the pack rates (ticks per KiB) + the prompt release */
  R5S6_K_S8_MIR_IMP_ENT, R5S6_K_S8_MIR_PULL_ENT, R5S6_K_S8_MIR_PULL_BAD, R5S6_K_S8_MIR_RESET, R5S6_K_S8_HIT_KB, R5S6_K_S8_MISS_KB,
  R5S6_K_S8_PACK_HIT, R5S6_K_S8_PACK_MISS, R5S6_K_S8_TPK_PHIT, R5S6_K_S8_TPK_PMISS, R5S6_K_S8_EST_HIT20, R5S6_K_S8_SKIP_REL,
  R5S6_K_S8_TPK_PULL,
  /* the extended boot micro-benchmark (ns per KiB at R5S7_MB_MHZ): the new copy paths, so the next shadow measures them */
  R5S6_K_S8_MB_DONE, R5S6_K_S8_MB_OCM_COLD_W, R5S6_K_S8_MB_OCM_WARM_W, R5S6_K_S8_MB_IMP_MIR, R5S6_K_S8_MB_PULL, R5S6_K_S8_MB_PACKCP,
  R5S6_K_S8_MB_PACKCP_OLD, R5S6_K_S8_MB_CPY8_ST_NC, R5S6_K_S8_MB_MEMCPY_ST_NC, R5S6_K_S8_MB_FNV8_ST, R5S6_K_S8_MB_FNV_ST_W,
  R5S6_K_S8_MB_ST_WA,
  /* the recalibrated guard (pa = the learned fixed part, ticks; the DCI window's learned end, us), UL first, the
    PDCCH-job sender */
  R5S6_K_S9_PA, R5S6_K_S9_DCI_HI_US, R5S6_K_S9_DCIWIN, R5S6_K_S9_EST_OVER, R5S6_K_S9_LEARN_A, R5S6_K_S9_SERVED, R5S6_K_S9_SERVE_CUT,
  R5S6_K_S9_SERVE_LATE, R5S6_K_S9_ULF_MODE, R5S6_K_S9_ULF_GROUPS, R5S6_K_S9_PC_R5, R5S6_K_S9_PC_OTHER,
  /* the DCI window only in slots that carry a DCI group (steps it let through in group-less slots; the slot-index
    mask); the learned time of one import step (ticks) */
#define R5S6_K_S9B_WIN_NOGRP_DEFINED 1
  R5S6_K_S9B_WIN_NOGRP, R5S6_K_S9B_GRP_SLOTS, R5S6_K_S9B_IMP_STEP, R5S6_K_N
};
#define R5S6_K_NAMES                                                                                                               \
  "state", "shm_len", "grants", "dci", "dci_done", "noref", "nocfg", "cfg_gen", "cfg_init", "pulls", "pull_bad", "pull_nogrant",   \
  "pull_late", "pull_putfail", "leftover", "packed", "pk_new", "pk_retx", "pk_nodata_retx", "pk_nodata_untr", "refused", "nopull",  \
  "expired", "hist", "pend_full", "posted", "shd2_full", "defer", "imports", "imp_ent", "block_max_ticks", "block_max_kind",       \
  "pack_max_ticks", "pack_max_tbs", "copy_max_ticks", "imp_max_ticks", "fnv_max_ticks", "bg_max_ticks", "ul_frames_written",      \
  "idle_calls", "c_ndi_missed", "c_horizon", "c_bg_sync", "c_stg_drop", "c_gap", "c_chk_retry", "c_torn", "c_fenced",              \
  "c_shd_skip", "c_untrusted", "c_nodata", "c_win", "c_gen", "gen_ack", "hz_lag_max", "s7_defer_room", "s7_defer_slot", "s7_step_over",  \
  "s7_tpk_imp", "s7_tpk_copy", "s7_tpk_fnv", "s7_tpk_bg", "s7_est_pack_max", "s7_mb_done", "s7_mb_nc_rd_w_ns_kib",                      \
  "s7_mb_nc_rd_b_ns_kib", "s7_mb_inv_line_ps", "s7_mb_wb_cold_w_ns_kib", "s7_mb_wb_warm_w_ns_kib", "s7_mb_wb_cold_b_ns_kib",         \
  "s7_mb_store_wr_ns_kib", "s7_mb_store_rd_ns_kib", "s7_mb_copy_store_nc_ns_kib", "s7_mb_fnv_store_ns_kib", "s7_mb_chk_store_ns_kib", \
  "s7_mb_nc_wr_ns_kib", "s8_mir_imp_ent", "s8_mir_pull_ent", "s8_mir_pull_bad", "s8_mir_reset", "s8_hit_kib", "s8_miss_kib",   \
  "s8_pack_hit", "s8_pack_miss", "s8_tpk_phit", "s8_tpk_pmiss", "s8_est_pack_hit20", "s8_skip_rel", "s8_tpk_pull", "s8_mb_done",        \
  "s8_mb_ocm_cold_w_ns_kib", "s8_mb_ocm_warm_w_ns_kib", "s8_mb_imp_mir_ns_kib", "s8_mb_pull_ns_kib", "s8_mb_packcp_ns_kib",          \
  "s8_mb_packcp_old_ns_kib", "s8_mb_cpy8_st_nc_ns_kib", "s8_mb_memcpy_st_nc_ns_kib", "s8_mb_fnv8_st_ns_kib", "s8_mb_fnv_st_warm_ns_kib", \
  "s8_mb_st_wa_ns_kib", "s9_pa", "s9_dci_hi_us", "s9_dciwin", "s9_est_over", "s9_learn_a", "s9_served", "s9_serve_cut",            \
  "s9_serve_late", "s9_ulf_mode", "s9_ulf_groups", "s9_pc_r5", "s9_pc_other", "s9b_win_nogrp", "s9b_grp_slots", "s9b_imp_step_ticks_chunk20"
enum { R5S6_B_NONE = 0, R5S6_B_IMPORT, R5S6_B_PACK, R5S6_B_COPY, R5S6_B_FNV, R5S6_B_BG, R5S6_B_POST, R5S6_B_PULLSCAN, R5S6_B_PULL  };

/* pack-time histogram per TBS class (system-counter ticks of 10 ns -> 5-us bins, 64 bins = 0..320 us, last = overflow) */
#define R5S6_NCLS 6 /* TBS classes: <= 256 B, <= 1 kB, <= 4 kB, <= 10 kB, <= 20 kB, > 20 kB */
#define R5S6_NBIN 64
#define R5S6_BIN_US 5
static inline int r5s6_tbs_cls(uint32_t tbs)
{
  return tbs <= 256 ? 0 : tbs <= 1024 ? 1 : tbs <= 4096 ? 2 : tbs <= 10240 ? 3 : tbs <= 20480 ? 4 : 5;
}
typedef struct {
  volatile uint32_t magic, version, bytes, n_k;
  volatile uint32_t k[R5S6_K_N];
  volatile uint32_t hist_pack[R5S6_NCLS][R5S6_NBIN]; /* pack + copy (the deadline work) per TBS class */
} r5s6_page_t;
_Static_assert(sizeof(r5s6_page_t) <= R5S6_BYTES, "r5s6 page");
#endif
