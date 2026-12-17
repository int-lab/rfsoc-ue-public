/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_msg.h: Fixed-layout messages between the A53 and the R5.
 */
/* Every struct has a fixed layout (uint8/16/32 only, natural alignment, _Static_assert'ed) so the A53 (LP64) and the
 * R5 (ILP32) agree byte for byte. */
#ifndef R5C_MSG_H
#define R5C_MSG_H
#include <stdint.h>
#include <stddef.h>
#include "ue_r5mb.h"

#define R5C_MAGIC 0x31433552u   /* "R5C1" */
#define R5C_VERSION 1u
#define R5C_SHM_BYTES 0x10000u  /* the base carve-out (r5shm, resource table, 64 KiB, 64-KiB aligned for one MPU region) */

/* ------------------------------------------------------------------ modes (runtime switch; A53 requests, R5 acks) */
enum {
    R5C_MODE_OFF = 0,     /* R5 idle (heartbeat only) */
    R5C_MODE_OBSERVE = 1, /* R5 reads ring R (SLOT_TICK, DCI_REC): counters + latency only, builds nothing */
    R5C_MODE_SHADOW = 2,  /* R5 builds the DL jobs and posts them to the A53 (SHADOW ring) for a bit-exact compare; sends nothing */
    R5C_MODE_AUTH = 3,    /* R5 sends the DL jobs into ring R (software -> board) for slots in [s_on, s_off); the A53 does not */
};
/* R5 quiet / fault reasons (r5_flags) */
#define R5C_RF_A53_DEAD 0x01u   /* A53 heartbeat stale > a53_dead_slots: the R5 sends nothing */
#define R5C_RF_FAULT 0x02u      /* data abort / assert: heartbeat stops too */
#define R5C_RF_CFG_STALE 0x04u  /* the cell config generation is not the one the A53 marked active */
#define R5C_RF_RING_GAP 0x08u   /* ring R gap seen (DROP_BEFORE / seq jump): every HARQ id "new on next DCI" ( rule 4 (b)) */

/* ------------------------------------------------------------------ control block (offset 0 of the carve-out) */
typedef struct {
    /* line 0: layout, written once by the R5 at boot (magic last) */
    volatile uint32_t magic, version, shm_bytes, layout_gen;
    volatile uint32_t off_ctl_a2r, off_evt_r2a, off_job_a2r, off_shd_r2a; /* ring offsets in the carve-out */
    volatile uint32_t off_stat_r5, off_stat_a53, stat_bytes, r5_fw_id;
    uint32_t pad0[4];
    /* line 1: written by the A53 only */
    volatile uint32_t a53_hb;        /* +1 per A53 slot iteration */
    volatile uint32_t a53_abs;       /* the absolute slot the A53 is processing */
    volatile uint32_t want_mode;     /* R5C_MODE_* */
    volatile uint32_t mode_gen;      /* +1 per request (want_mode / s_on / s_off change) */
    volatile uint32_t s_on, s_off;   /* R5 authority window [s_on, s_off) in absolute slots (wrap-safe compare) */
    volatile uint32_t cfg_gen;       /* the cell-config generation the A53 marked active */
    volatile uint32_t a53_dead_slots;/* R5 rule: A53 heartbeat older than this many slots -> quiet (default 20 = 10 ms) */
    volatile uint32_t a53_t_lo, a53_t_hi; /* r5mb_now() of the last a53_hb */
    uint32_t pad1[6];
    /* line 2: written by the R5 only */
    volatile uint32_t r5_hb;         /* +1 per slot strobe (and per idle loop pass while no strobe) */
    volatile uint32_t r5_abs;        /* the R5's absolute slot (strobe count mapped through SLOT_TICK's SFN) */
    volatile uint32_t cur_mode;      /* the mode the R5 runs */
    volatile uint32_t mode_gen_ack;  /* = mode_gen once the R5 has taken the request over */
    volatile uint32_t last_job_abs;  /* the last slot the R5 issued (or, SHADOW, built) a DL job for */
    volatile uint32_t r5_flags;      /* R5C_RF_* */
    volatile uint32_t fault_code, cfg_gen_ack;
    volatile uint32_t r5_t_lo, r5_t_hi;
    uint32_t pad2[6];
} r5c_ctl_t;
_Static_assert(sizeof(r5c_ctl_t) == 192, "control block = three 64-byte lines");
_Static_assert(offsetof(r5c_ctl_t, a53_hb) == 64 && offsetof(r5c_ctl_t, r5_hb) == 128, "one writer per line");

/* ring geometry (msg_log2, n_log2) and the fixed layout */
#define R5C_CTL_A2R_GEOM 6, 6   /* 64 x 64 B: epochs (ue_r5s payload), config chunks, mode requests, heartbeats */
#define R5C_EVT_R2A_GEOM 6, 7   /* 128 x 64 B: job-issued records, faults, late counters */
#define R5C_JOB_A2R_GEOM 9, 5   /* 32 x 512 B: PDSCH job requests */
#define R5C_SHD_R2A_GEOM 8, 6   /* 64 x 256 B: shadow job words for the A53's compare */
#define R5C_OFF_CTL_A2R 0x0200u
#define R5C_OFF_EVT_R2A 0x1400u
#define R5C_OFF_JOB_A2R 0x3600u
#define R5C_OFF_SHD_R2A 0x7800u
#define R5C_OFF_STAT_R5 0xC000u
#define R5C_OFF_STAT_A53 0xE000u
#define R5C_STAT_BYTES 0x2000u
_Static_assert(R5C_OFF_CTL_A2R + R5MB_HDR + (1u << (6 + 6)) <= R5C_OFF_EVT_R2A, "layout");
_Static_assert(R5C_OFF_EVT_R2A + R5MB_HDR + (1u << (6 + 7)) <= R5C_OFF_JOB_A2R, "layout");
_Static_assert(R5C_OFF_JOB_A2R + R5MB_HDR + (1u << (9 + 5)) <= R5C_OFF_SHD_R2A, "layout");
_Static_assert(R5C_OFF_SHD_R2A + R5MB_HDR + (1u << (8 + 6)) <= R5C_OFF_STAT_R5, "layout");
_Static_assert(R5C_OFF_STAT_A53 + R5C_STAT_BYTES <= R5C_SHM_BYTES, "layout");

/* ------------------------------------------------------------------ message types */
enum {
    /* A53 -> R5 (CTL ring) */
    R5C_T_EPOCH = 1,      /* payload = r5s_msg_t's ep part (epoch/ue_r5s.h): HARQ reset, slot-stamped */
    R5C_T_CELLCFG = 2,    /* cell config chunk (generation-numbered; SSB view, TDA lists, search spaces ...) */
    R5C_T_CFG_ACTIVE = 3, /* config generation g valid from absolute slot s */
    /* A53 -> R5 (JOB ring) */
    R5C_T_PDSCH_REQ = 16, /* r5c_pdsch_req_t */
    /* R5 -> A53 (EVT ring) */
    R5C_T_JOB_ISSUED = 32,/* r5c_job_evt_t: the R5 issued (AUTH) / built (SHADOW) a job */
    R5C_T_FAULT = 33,
    /* R5 -> A53 (SHADOW ring) */
    R5C_T_PDSCH_SHADOW = 48, /* r5c_job_out_t */
    /* Types 4..15 are A53 -> R5, carried on the r5s1 control ring CTL2 128-B boxes in the carve-out's r5s1 extension; 49..63
      are R5 -> A53 on the r5s1 shadow ring SHD2 (512-B boxes). */
    R5C_T_PCCFG_CHUNK = 4,   /* r5c_pccfg_t chunk: r5s1_chunk_t (gen, off, len, 96 data bytes) */
    R5C_T_PCCFG_ACTIVE = 5,  /* r5c_cfg_active_t: PDCCH generation g valid from absolute slot s */
    R5C_T_ULCFG_CHUNK = 6,   /* r5c_ulcfg_t chunk */
    R5C_T_ULCFG_ACTIVE = 7,  /* r5c_cfg_active_t: UL configuration g valid from absolute slot s */
    /* 8 = R5S_T_RINGR */
    R5C_T_UCIPART = 9,       /* r5c_ucipart_t (64 B): the A53's SR / CSI part of one PUCCH occasion (frame, slot) */
    R5C_T_PDCCH_SHADOW = 49, /* r5s1_pc_shd_t = r5c_pc_issued_t + slot / refusal / time: the PDCCH job the R5 built for a slot */
    R5C_T_K1_SHADOW = 50,    /* r5s1_k1_shd_t: one PUCCH occasion the R5 evaluated (PDU, codebook, UCI_JOB words) */
    /* A53 -> R5 on CTL2 (128-B boxes); R5 -> A53 on SHD2 (512-B boxes) / the EVT ring. */
    R5C_T_UL1CFG_CHUNK = 12, /* r5c_ul1cfg_t (r5c_ul1cfg.h, 340 B) chunk: r5s1_chunk_t (gen, off, len, 96 data bytes) */
    R5C_T_UL1CFG_ACTIVE = 13,
    R5C_T_ULTA = 14,         /* r5u_ta_t (r5u_ctl.h): N_TA_offset + TA (the UL job header's timing inputs) from absolute slot s */
    R5C_T_ULTB = 17,         /* r5u_tb_desc_t: the A53's MAC PDU for (frame, slot, pid) is in the TB pool at (off, len) */
    R5C_T_PUSCH_ISSUED = 34, /* EVT: the R5 issued (AUTH) the UL job of a slot (tag, pid, ndi, TBS, margin) */
    R5C_T_PUSCH_SHADOW = 51, /* r5u_pusch_shd_t (r5u_ctl.h): the UL job words (TB excluded) the R5 built for a UL grant */
    /* A53 -> R5 on CTL2; ids chosen unused. Plan only: no firmware uses them yet. */
    R5C_T_TMCFG_CHUNK = 11,  /* r5t_cfg_t (tmpl/r5t_cfg.h, 508 B) chunk: r5s1_chunk_t (gen, off, len, 96 data bytes) */
    R5C_T_TMCFG_ACTIVE = 15, /* r5c_cfg_active_t: generation g (r5t_cfg_t + the PCCFG chunks of the same gen, no templates) valid
                                from absolute slot s; the R5 runs r5t_compute when both are complete, r5c_pc_apply at s */
    /* Ids chosen unused. PLAN ONLY: no firmware or glue uses them yet. */
    R5C_T_UL2_SETUP = 18,    /* A53 -> R5 (CTL2): the staging block (physical address, size, queue sizes), LC table + its generation,
                                packing policy, epoch; valid from absolute slot s (the R5 imports nothing before) */
    R5C_T_UL2_EPOCH = 19,    /* A53 -> R5 (CTL2): staging resync (epoch + 1): every staged entry dropped, every HARQ TB invalid */
    R5C_T_UL2_TBREP = 35,    /* R5 -> A53 (EVT): one packed TB (frame, slot, pid, new / retx, map + base per queue, n_sdu, BSR type /
                                LCG / index, PHR + PH / PCMAX, pad, check word): the A53's after-the-fact BSR / PHR bookkeeping */
    R5C_T_UL2_SHADOW = 52,   /* R5 -> A53 (SHD2): shadow stage: the TB the R5 WOULD send (plan + check word) for the A53's compare */
};

/* the PDSCH job request: every input u5_jobc_g20 reads, as fixed-width fields. The A53 packer (r5c_a53.h) refuses
  (never truncates) a value that does not fit. 296 bytes. */
typedef struct {
    uint16_t sym, rb0, rb1, pat;
    uint8_t par, pad[3];
} r5c_rect_t;
_Static_assert(sizeof(r5c_rect_t) == 12, "rect");
#define R5C_NRECT 16
typedef struct {
    uint32_t abs_slot;            /* target slot, absolute */
    uint16_t frame;               /* u5_jobc_in_t */
    uint8_t slot, fft2048;
    uint8_t ctx, ndi;
    uint16_t rnti;
    uint32_t handle;
    uint16_t BWPSize, BWPStart;   /* fapi_nr_dl_config_dlsch_pdu_rel15_t (OAI) */
    uint16_t number_rbs, start_rb;
    uint8_t start_symbol, number_symbols, resource_alloc, refPoint;
    uint16_t dlDmrsSymbPos, dmrs_ports;
    uint8_t n_dmrs_cdm_groups, nscid, vrb_to_prb_mapping, zp_csi_rs_trigger;
    uint8_t rate_matching_ind, harq_process_nbr, n_rect, cell_valid;
    uint16_t dlDmrsScramblingId, dlDataScramblingId;
    uint16_t pduBitmap;
    uint8_t qamModOrder, Nl;      /* cw_info[0] */
    uint8_t rv, ldpcBaseGraph, rsv0[2];
    uint32_t TBS;
    uint32_t tbslbrm;
    uint32_t rsv1;
    uint8_t rb_bitmap[36];
    uint32_t rsv2;
    r5c_rect_t rect[R5C_NRECT];
} r5c_pdsch_req_t;
_Static_assert(sizeof(r5c_pdsch_req_t) == 296, "r5c_pdsch_req_t layout");
_Static_assert(offsetof(r5c_pdsch_req_t, rb_bitmap) == 64 && offsetof(r5c_pdsch_req_t, rect) == 104, "r5c_pdsch_req_t offsets");

/* a built job = what the glue's ue_fab_pdsch_rects pushes: 10 descriptor words + 4 back words (TLAST on word 13) */
#define R5C_PDSCH_W 14
typedef struct {
    uint32_t abs_slot, handle;
    int32_t verdict;              /* 0 = send; reject code 2..7; R5C_V_* */
    uint32_t tbs;                 /* bits */
    uint32_t build_cyc;           /* R5 cycles (PMCCNTR) / host ns of the build */
    uint32_t t_req_lo, t_req_hi;  /* the request's t_post (end-to-end latency: request -> job) */
    uint32_t rsv;
    uint32_t w[2 * R5C_PDSCH_W];  /* 64-bit words as lo, hi */
} r5c_job_out_t;
_Static_assert(sizeof(r5c_job_out_t) == 32 + 8 * R5C_PDSCH_W, "r5c_job_out_t layout");
enum { R5C_V_OVERFLOW = 100, R5C_V_BAD_INPUT = 101, R5C_V_NO_CELL = 102 }; /* = UE_FAB_V_* (ue_fab_jobs.h) */

typedef struct {
    uint32_t abs_slot, handle;
    uint8_t stage, harq_pid, ndi, verdict; /* stage: UE_FAB_PDSCH 1 / PDCCH 8 */
    uint32_t tbs;
    uint32_t t_job_lo, t_job_hi;  /* when the job left (prod_r written) */
    int32_t margin_us;            /* D_job - (t_job - T(n)); < 0 = late */
    uint32_t rsv[1];
} r5c_job_evt_t;
_Static_assert(sizeof(r5c_job_evt_t) == 32, "r5c_job_evt_t layout");

/* the carve-out's layout: the R5 formats it at boot (rings empty, control block zero, magic LAST); the A53 attaches
   after it sees R5C_MAGIC and r5_hb moving. A remoteproc restart gives a new (zeroed) carve-out: the A53 re-attaches. */
static inline void r5c_shm_format(void *shm, uint32_t fw_id)
{
    uint8_t *b = (uint8_t *)shm;
    memset(b, 0, R5C_SHM_BYTES);
    r5mb_ring_format(b + R5C_OFF_CTL_A2R, R5C_CTL_A2R_GEOM);
    r5mb_ring_format(b + R5C_OFF_EVT_R2A, R5C_EVT_R2A_GEOM);
    r5mb_ring_format(b + R5C_OFF_JOB_A2R, R5C_JOB_A2R_GEOM);
    r5mb_ring_format(b + R5C_OFF_SHD_R2A, R5C_SHD_R2A_GEOM);
    r5c_ctl_t *c = (r5c_ctl_t *)shm;
    c->version = R5C_VERSION, c->shm_bytes = R5C_SHM_BYTES, c->layout_gen = 1;
    c->off_ctl_a2r = R5C_OFF_CTL_A2R, c->off_evt_r2a = R5C_OFF_EVT_R2A, c->off_job_a2r = R5C_OFF_JOB_A2R, c->off_shd_r2a = R5C_OFF_SHD_R2A;
    c->off_stat_r5 = R5C_OFF_STAT_R5, c->off_stat_a53 = R5C_OFF_STAT_A53, c->stat_bytes = R5C_STAT_BYTES, c->r5_fw_id = fw_id;
    c->a53_dead_slots = 20;
    R5MB_WMB();
    c->magic = R5C_MAGIC;
    R5MB_WMB();
}
/* the R5's exported statistics (R5C_OFF_STAT_R5, r5mb_export): one latency histogram per hand-over the R5 consumes or
   times, + counters. The A53 exports its own (R5C_OFF_STAT_A53) the same way. */
enum { R5C_LAT_CTL_A2R = 0,   /* A53 -> R5 control messages (post -> R5 take) */
       R5C_LAT_JOB_A2R = 1,   /* A53 -> R5 job requests (forward stage) */
       R5C_LAT_DCI = 2,       /* fabric -> R5: DCI_REC in ring R, slot strobe T(n) -> R5 take (system counter) */
       R5C_LAT_BUILD = 3,     /* R5: DCI / request take -> job built */
       R5C_LAT_JOB_OUT = 4,   /* R5: slot strobe T(n) -> ring-R prod_r write of the slot's PDSCH job (vs D_job) */
       R5C_LAT_STROBE = 5,    /* R5: strobe period  */
       R5C_NLAT_R5 = 6 };
enum { R5C_LAT_EVT_R2A = 0,   /* R5 -> A53 events (post -> A53 take) */
       R5C_LAT_SHD_R2A = 1,   /* R5 -> A53 shadow jobs (post -> A53 take) */
       R5C_LAT_SHD_E2E = 2,   /* A53 request post -> A53 has the R5's job back (round trip, forward stage) */
       R5C_NLAT_A53 = 3 };
_Static_assert(8 + R5C_NLAT_R5 * sizeof(r5mb_lat_t) + 256 <= R5C_STAT_BYTES, "R5 statistics fit");
/* the ownership rule (who sends a slot's DL jobs) and the A53 controller: r5c_own.h */
#endif
