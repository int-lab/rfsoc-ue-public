/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s_page.h: Shared page: base addresses, heartbeat, downlink statistics.
 */
/* The second 64 KiB of the carve-out is this page: a few words each side writes (one writer per 64-byte line), and the R5's
 * statistics export (counters + one latency histogram per hand-over). The R5 learns where ring R is from one CTL
 * message (R5S_T_RINGR) the A53 agent posts after it has read prod_r; from then on the R5 polls ring R's descriptors
 * in PS DDR (Normal-NC, read-only MPU regions) and never touches a PL register. It publishes how far it has read
 * (r5_cons); the agent copies that into ue_ringw.cons_r (the only PL register write of this part, done by the A53 unless the R5 does it itself: r5s10c_a4.h).
 * Plain fixed-width types: the same bytes on the R5 (ILP32), the A53 (LP64) and x86. */
#ifndef R5S_PAGE_H
#define R5S_PAGE_H
#include <stdint.h>
#include <stddef.h>
#include "r5c_msg.h"

#define R5S_SHM_BYTES 0x20000u     /* carve-out: r5c layout (64 KiB) + this page (64 KiB) */
#define R5S_PAGE_OFF 0x10000u
#define R5S_MAGIC 0x30533552u      /* "R5S0" */
#define R5S_VERSION 1u
#define R5S_FW_ID 0x5300u          /* r5c_ctl_t.r5_fw_id of ue_r5_s0 */
#define R5S_STOP 0x53544F50u       /* "STOP" (A53 -> R5 stop_req): quiesce = mode OFF + GIC ID 123 off, then ack */

/* ------------------------------------------------------------------ CTL message: where ring R is (A53 agent -> R5) */
#define R5S_T_RINGR 8u             /* a CTL type r5c_msg.h does not use */
typedef struct {
    uint32_t slots_pa, desc_pa;    /* physical (< 2 GiB, 4 KiB aligned) */
    uint32_t n_log2;               /* 2^n slots of 8 KiB */
    uint32_t c0;                   /* first frame index the R5 reads (= prod_r when the agent attached; cons_r set to it) */
    uint32_t seq_prev;             /* seq of frame c0 - 1 (descriptor), valid when have_seq */
    uint32_t have_seq;
    uint32_t json_gen;             /* the daemon's ring generation (/dev/shm/ue_ring.json gen) */
    uint32_t cls_r;                /* what the daemon wrote into ue_ringw.cls_r (information) */
} r5s_ringr_cfg_t;                 /* 32 B <= the 40-B CTL payload */
_Static_assert(sizeof(r5s_ringr_cfg_t) == 32, "r5s_ringr_cfg_t");

/* ------------------------------------------------------------------ the page (offset R5S_PAGE_OFF) */
enum { R5S_RS_NONE = 0, R5S_RS_OK = 1, R5S_RS_BADCFG = 2 };   /* ring_state */
enum { R5S_ACK_NONE = 0, R5S_ACK_STOPPED = 1 };
typedef struct {
    /* line 0: written once by the R5 at boot (magic last) */
    volatile uint32_t magic, version, page_bytes, stat_off;
    volatile uint32_t stat_bytes, fw_caps, sc_freq, sim;
    uint32_t pad0[8];
    /* line 1: written by the R5 only (the hot words) */
    volatile uint32_t r5_cons;     /* ring R frames the R5 is done with (the agent writes it into ue_ringw.cons_r) */
    volatile uint32_t r5_seq;      /* seq of the last frame read */
    volatile uint32_t ring_state;  /* R5S_RS_* */
    volatile uint32_t hb;          /* +1 per main-loop slice (~every 100 us of polling) */
    volatile uint32_t vis_seq_echo;/* the A53 stamp's seq as the R5 saw it (visibility measure, both ways) */
    volatile uint32_t vis_r2a_seq, vis_r2a_t_lo, vis_r2a_t_hi; /* the R5's own stamp (t written first, seq last) */
    volatile uint32_t ack;         /* R5S_ACK_* */
    volatile uint32_t frames, n_jobs, n_shadow;  /* quick counters for a status line (exact ones: the export) */
    volatile uint32_t fault[4];
    /* line 2: written by the A53 agent only */
    volatile uint32_t vis_a2r_t_lo, vis_a2r_t_hi, vis_a2r_seq;  /* stamp: t first, WMB, seq last */
    volatile uint32_t stop_req;    /* R5S_STOP */
    volatile uint32_t agent_pid, agent_hb;
    uint32_t pad2[10];
} r5s_page_t;
_Static_assert(sizeof(r5s_page_t) == 192, "r5s page header = three 64-byte lines");
_Static_assert(offsetof(r5s_page_t, r5_cons) == 64 && offsetof(r5s_page_t, vis_a2r_t_lo) == 128, "one writer per line");
#define R5S_STAT_OFF 0x0200u       /* in the page: r5mb_export header + r5s_stats_t */
#define R5S_STAT_BYTES 0x8000u

/* ------------------------------------------------------------------ latency histograms of the R5 (r5mb_lat_t, ticks of the
   100-MHz system counter; "post" -> "take" as named) */
enum {
    R5S_L_TICK_LEAD = 0,   /* SLOT_TICK(n) seen by the R5 -> the slot strobe T(n) (the tick is sent ~250 us early) */
    R5S_L_DCI = 1,         /* T(n) -> the slot's DCI group complete and seen by the R5 (record lag vs the strobe) */
    R5S_L_BUILD = 2,       /* group seen -> job words built (parse + DCI -> PDU + rectangles + builder) */
    R5S_L_READY = 3,       /* T(n) -> job built (the time the R5's job would be ready to send) */
    R5S_L_SLACK = 4,       /* job built -> the fabric deadline T(n) + D_job (n_neg = jobs that would have been LATE) */
    R5S_L_STROBE = 5,      /* |strobe period - 500 us| (jitter of the strobe as the R5 sees it) */
    R5S_L_FAB = 6,         /* PL clock: SLOT_TICK(n) descriptor t_pl -> DCI group descriptor t_pl (the fabric's own path) */
    R5S_L_VIS_A2R = 7,     /* A53 stamp -> the R5 sees it (cross-master visibility bound incl. The R5's poll period) */
    R5S_L_CTL = 8,         /* CTL message post -> R5 take */
    R5S_NLAT = 9
};
#define R5S_D_JOB_TICKS 130000u    /* D_job = T(n) + 1.3 ms */

/* counters (r5s_stats_t.k[]) */
enum {
    R5S_K_FRAMES = 0, R5S_K_TICKS, R5S_K_DCI_PKTS, R5S_K_GROUPS, R5S_K_DCIS, R5S_K_OTHER_TYPE, R5S_K_BAD_FRAME,
    R5S_K_DESC_RETRY, R5S_K_GAPS, R5S_K_LOST, R5S_K_DROP_BEFORE, R5S_K_NOT_IN_A, R5S_K_GROUP_BAD, R5S_K_GROUP_OVF,
    R5S_K_HARQ_FLUSH, R5S_K_STROBES, R5S_K_STROBE_DUP, R5S_K_STROBE_STORM, R5S_K_STROBE_NOTICK, R5S_K_STROBE_UNMAPPED,
    R5S_K_TICK_JUMP, R5S_K_DCI_NO_T, R5S_K_JOBS, R5S_K_LATE, R5S_K_SHADOW_POST, R5S_K_SHADOW_FULL, R5S_K_CTL_BAD,
    R5S_K_RINGR_CFG, R5S_K_RINGR_BAD, R5S_K_MODE_CHANGES, R5S_K_BURST_MAX, R5S_K_A53_STALE, R5S_K_VIS_N,
    R5S_K_RC_OK, R5S_K_RC_NOT_MINE, R5S_K_RC_DROP, R5S_K_RC_ASSERT, R5S_K_RC_REFUSE, R5S_K_RC_NO_CFG,
    R5S_K_V_SEND, R5S_K_V_U5, R5S_K_V_BAD, R5S_K_V_NOCELL, R5S_K_V_OTHER, R5S_K_NO_OK, R5S_K_CFG_APPLIED, R5S_K_CFG_REJECT,
    R5S_K_START_LOST, R5S_K_HASH, R5S_K_HASH_N, R5S_K_N
};
#define R5S_K_NAMES                                                                                                         \
    "frames", "ticks", "dci_pkts", "groups", "dcis", "other_type", "bad_frame", "desc_retry", "gaps", "lost",           \
    "drop_before", "not_in_a", "group_bad", "group_ovf", "harq_flush", "strobes", "strobe_dup", "strobe_storm",          \
    "strobe_notick", "strobe_unmapped", "tick_jump", "dci_no_T", "jobs", "late", "shadow_post", "shadow_full", "ctl_bad",  \
    "ringr_cfg", "ringr_bad", "mode_changes", "burst_max", "a53_stale", "vis_n", "rc_ok", "rc_not_mine", "rc_drop",       \
    "rc_assert", "rc_refuse", "rc_no_cfg", "v_send", "v_u5", "v_bad", "v_nocell", "v_other", "no_ok", "cfg_applied",     \
    "cfg_reject", "start_lost", "hash", "hash_n"
typedef struct {
    uint32_t version, cur_mode, cfg_gen, abs_now;
    uint32_t k[R5S_K_N];
    r5mb_lat_t lat[R5S_NLAT];
} r5s_stats_t;
_Static_assert(sizeof(r5s_stats_t) + 8 <= R5S_STAT_BYTES, "R5 stats fit the export area");

/* ------------------------------------------------------------------ SHADOW message (R5 -> A53, R5C_T_PDSCH_SHADOW): one per
   DCI group the R5 processed in SHADOW mode (with or without a job) */
typedef struct {
    uint32_t abs;                  /* the R5's unwrapped absolute slot (sfn * 20 + slot + 20480 * wraps) */
    uint16_t sfn, slot;
    uint16_t rnti;
    uint8_t pid, ndi;              /* HARQ pid, the R5's new-data bit (its HARQ mirror; = the job's) */
    int32_t verdict;               /* the chain's verdict; -1 = no OK DCI in the group */
    uint32_t tbs;
    uint32_t cfg_gen;              /* the configuration generation the R5 decided with */
    uint32_t t_T_lo, t_T_hi;       /* strobe T(n) (system counter; 0 = unknown) */
    uint32_t t_seen_lo, t_seen_hi; /* group complete and seen */
    uint32_t t_built_lo, t_built_hi;
    int32_t slack_us;              /* T(n) + D_job - t_built (only with have_T) */
    uint8_t dci_rc, nw, have_T, ndci;  /* dci_rc: the last DCI's R5C_DCI_* when no OK; nw: 14 with job words, else 0 */
    uint32_t w[2 * R5C_PDSCH_W];   /* the 14 job words (lo, hi), handle = 0 */
} r5s_shd_t;
_Static_assert(sizeof(r5s_shd_t) == 168, "r5s_shd_t layout");
_Static_assert(sizeof(r5s_shd_t) + R5MB_MSG_HDR <= 256, "fits a SHADOW box");

static inline uint64_t r5s_u64(uint32_t lo, uint32_t hi) { return ((uint64_t)hi << 32) | lo; }
#endif
