/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s1_page.h: Shared page: PDCCH / PUCCH job statistics.
 */
#ifndef R5S1_PAGE_H
#define R5S1_PAGE_H
#include <stdint.h>
#include <stddef.h>
#include "r5s_page.h"
#include "r5c_k1.h"
#include "r5c_pdcch.h"

#define R5S1_SHM_BYTES 0x40000u   /* carve-out of ue_r5_s1 (256 KiB) */
#define R5S1_EXT_OFF 0x20000u
#define R5S1_MAGIC 0x31533552u    /* "R5S1" */
#define R5S1_VERSION 1u
#define R5S1_FW_ID 0x5301u        /* r5c_ctl_t.r5_fw_id of ue_r5_s1 */
#define R5S1_CTL2_OFF (R5S1_EXT_OFF + 0x0200u)
#define R5S1_CTL2_GEOM 7, 6       /* 64 x 128 B */
#define R5S1_SHD2_OFF (R5S1_EXT_OFF + 0x2400u)
#define R5S1_SHD2_GEOM 9, 7       /* 128 x 512 B */
#define R5S1_STAT_OFF (R5S1_EXT_OFF + 0x12800u)
#define R5S1_STAT_BYTES 0x8000u
_Static_assert(R5S1_CTL2_OFF + R5MB_HDR + (1u << (7 + 6)) <= R5S1_SHD2_OFF, "s1 layout");
_Static_assert(R5S1_SHD2_OFF + R5MB_HDR + (1u << (9 + 7)) <= R5S1_STAT_OFF, "s1 layout");
_Static_assert(R5S1_STAT_OFF + R5S1_STAT_BYTES <= R5S1_SHM_BYTES, "s1 layout");

/* ------------------------------------------------------------------ the extension header (offset R5S1_EXT_OFF) */
typedef struct {
  /* line 0: R5, once at boot (magic last) */
  volatile uint32_t magic, version, ext_bytes, caps;  /* caps: 1 PDSCH, 2 PDCCH, 4 K1 */
  volatile uint32_t ctl2_off, shd2_off, stat_off, stat_bytes;
  volatile uint32_t sz_pccfg, sz_ulcfg, sz_ucipart, pad0[5];
  /* line 1: R5 only */
  volatile uint32_t pc_gen, ul_gen;        /* the applied PDCCH / UL configuration generations */
  volatile uint32_t n_pc_posts, n_k1_posts, n_shd2_full;
  volatile uint32_t pad1[11];
  /* line 2: A53 only */
  volatile uint32_t parts_on;              /* the agent's choice: 1 PDSCH (always, r5s core), 2 PDCCH, 4 K1 */
  volatile uint32_t k1_kmin;               /* the smallest K1 the gNB can send (0 = 1): occasion s is complete once the DCI groups of every slot <= s - k1_kmin are in */
  volatile uint32_t pad2[14];
} r5s1_ext_t;
_Static_assert(sizeof(r5s1_ext_t) == 192, "three 64-byte lines");
_Static_assert(offsetof(r5s1_ext_t, pc_gen) == 64 && offsetof(r5s1_ext_t, parts_on) == 128, "one writer per line");
enum { R5S1_P_PDSCH = 1, R5S1_P_PDCCH = 2, R5S1_P_K1 = 4 };

/* ------------------------------------------------------------------ CTL2 messages (A53 -> R5) */
#define R5S1_CHUNK 96u
typedef struct {
  uint32_t gen;
  uint16_t off, len;
  uint8_t data[R5S1_CHUNK];
} r5s1_chunk_t;                            /* 104 B = the 128-B box payload */
_Static_assert(sizeof(r5s1_chunk_t) == 104, "r5s1_chunk_t");
/* CFG_ACTIVE payload = r5c_cfg_active_t (gen, abs_slot, csum, size) from r5c_cfgx.h */

/* ------------------------------------------------------------------ SHD2 messages (R5 -> A53) */
typedef struct {
  r5c_pc_issued_t is;                      /* abs_slot, tag (0: the R5 has no A53 tag; masked), hash (tag word zeroed), gen, nw
                                              (< 0: R5C_PCR_* refusal), verdict, t_issue */
  uint32_t a20;                            /* sfn * 20 + slot of the slot the job is FOR (= issuing strobe + 1) */
  uint32_t t_T_lo, t_T_hi;                 /* T(n) of the issuing strobe (slot n); the job is for n + 1 */
  uint32_t t_built_lo, t_built_hi;
  int32_t lead_us;                         /* T(n + 1) - t_built: > 0 = ready before its slot starts */
  uint32_t cyc;                            /* R5 cycles of the build (QEMU -icount 0: instructions) */
  uint32_t w0, w1;                         /* the job's first two words (header: magic, nss | slot | sfn) for a quick look */
  uint32_t rsv;
} r5s1_pc_shd_t;                           /* 64 B */
_Static_assert(sizeof(r5s1_pc_shd_t) == 64, "r5s1_pc_shd_t");

typedef struct {
  uint32_t abs;                            /* the occasion's absolute slot (R5 unwrap) */
  uint16_t frame, slot;
  int8_t rc, part_used, n_pdu, n_harq;     /* rc R5C_K1_*; part_used: 1 = the A53's UCIPART of this slot was there */
  int8_t n_pend, nw, assert_hit, pad;
  uint32_t refuse, cyc;                    /* refusal bits; R5 cycles of the evaluation */
  uint32_t t_lo, t_hi;                     /* when evaluated (system counter) */
  int32_t lead_us;                         /* T(occasion slot) - t_eval */
  uint32_t rsv;
  r5c_pucch_t pdu0;                        /* OAI's PUCCH PDU (all fields but pucch_tx_power) */
  uint64_t w[13];                          /* the UCI_JOB words (nw used) */
} r5s1_k1_shd_t;
_Static_assert(sizeof(r5c_pucch_t) == 112, "r5c_pucch_t");
_Static_assert(sizeof(r5s1_k1_shd_t) == 40 + 112 + 104, "r5s1_k1_shd_t");
_Static_assert(sizeof(r5s1_k1_shd_t) + R5MB_MSG_HDR <= 512, "fits a SHD2 box");

/* ------------------------------------------------------------------ r5s1 statistics (r5mb_export at R5S1_STAT_OFF) */
enum {
  R5S1_L_PC_BUILD = 0,  /* strobe (n) -> PDCCH job words of slot n + 1 complete (system counter) */
  R5S1_L_PC_LEAD,       /* PDCCH job built -> T(n + 1) (how early before its slot; n_neg = after the slot started) */
  R5S1_L_K1_DL,         /* one set_harq_status (per served DCI) */
  R5S1_L_K1_OCC,        /* one PUCCH occasion evaluation (OAI's PUCCH scheduler + the UCI_JOB packer) */
  R5S1_L_K1_LEAD,       /* occasion evaluated -> T(occasion slot) (n_neg: evaluated after its slot started: the hold rule) */
  R5S1_L_PDSCH,         /* one DCI group: decide + PDSCH chain + SHADOW post (the r5s core part, timed from outside) */
  R5S1_L_SLOT_BUSY,     /* per slot (strobe to strobe): the R5's summed build time of all three parts */
  R5S1_L_CTL2,          /* CTL2 post -> R5 take */
  R5S1_NLAT
};
enum {
  R5S1_K_PC_JOBS = 0, R5S1_K_PC_EMPTY, R5S1_K_PC_REF_NOCFG, R5S1_K_PC_REF_SCOPE, R5S1_K_PC_REF_TMPL, R5S1_K_PC_REF_OTHER,
  R5S1_K_PC_V_SEND, R5S1_K_PC_V_OTHER, R5S1_K_PC_CFG_APPLIED, R5S1_K_PC_CFG_REJECT, R5S1_K_PC_LATE,
  R5S1_K_K1_DL, R5S1_K_K1_DL_ERR, R5S1_K_K1_OCC, R5S1_K_K1_UCI, R5S1_K_K1_NONE, R5S1_K_K1_REFUSE, R5S1_K_K1_ASSERT,
  R5S1_K_K1_NOCFG, R5S1_K_K1_PART_USED, R5S1_K_K1_PART_LATE, R5S1_K_K1_SKIP, R5S1_K_K1_CFG_APPLIED, R5S1_K_K1_CFG_REJECT,
  R5S1_K_K1_GAP_SKIP, R5S1_K_SHD2_POST, R5S1_K_SHD2_FULL, R5S1_K_CTL2_BAD, R5S1_K_CTL2_OTHER, R5S1_K_CHUNK_RESTART,
  R5S1_K_CYC_PC_MAX, R5S1_K_CYC_K1DL_MAX, R5S1_K_CYC_K1OCC_MAX, R5S1_K_CYC_PDSCH_MAX, R5S1_K_CYC_SLOT_MAX,
  R5S1_K_PC_HASH, R5S1_K_K1_HASH, R5S1_K_N
};
#define R5S1_K_NAMES                                                                                                          \
  "pc_jobs", "pc_empty", "pc_ref_nocfg", "pc_ref_scope", "pc_ref_tmpl", "pc_ref_other", "pc_v_send", "pc_v_other",          \
  "pc_cfg_applied", "pc_cfg_reject", "pc_late", "k1_dl", "k1_dl_err", "k1_occ", "k1_uci", "k1_none", "k1_refuse",              \
  "k1_assert", "k1_nocfg", "k1_part_used", "k1_part_late", "k1_skip", "k1_cfg_applied", "k1_cfg_reject", "k1_gap_skip",       \
  "shd2_post", "shd2_full", "ctl2_bad", "ctl2_other", "chunk_restart", "cyc_pc_max", "cyc_k1dl_max", "cyc_k1occ_max",        \
  "cyc_pdsch_max", "cyc_slot_max", "pc_hash", "k1_hash"
typedef struct {
  uint32_t version, pc_gen, ul_gen, abs_now;
  uint32_t k[R5S1_K_N];
  r5mb_lat_t lat[R5S1_NLAT];
} r5s1_stats_t;
_Static_assert(sizeof(r5s1_stats_t) + 8 <= R5S1_STAT_BYTES, "S1 stats fit");
/* the PDCCH job's hash for the compare: word FNV-1a with word 2 (the job's tag, header) as 0 - the R5 builds with tag
  0 */
static inline uint32_t r5s1_pc_hash(const uint32_t *w, int n)
{
  uint32_t h = 2166136261u;
  for (int i = 0; i < n; i++)
    h = (h ^ (i == 2 ? 0u : w[i])) * 16777619u;
  return h;
}
#define R5S1_LAT_NAMES "pc_build", "pc_lead", "k1_dl", "k1_occ", "k1_lead", "pdsch_group", "slot_busy", "ctl2"
#endif
