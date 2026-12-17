/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab.h: The host side of the fabric: records, deadlines, watchdogs. OAI-independent core, interface.
 */
/* the record side of the host. OAI-agnostic core: everything OAI does is reached through ue_fab_ops_t (the OAI glue
 * executables/ue_fab.c fills it with OAI's own calls; the tests with fakes), every time is an argument (now_us), so
 * the timing tests run with a deterministic scheduler.
 *
 * In plain words:
 *  - Each PDSCH the board decodes is REGISTERED when its job is sent (P7, in UE_thread, while slot n's phy_data is
 *    still alive): everything the completion needs is copied then. The owner rule (below) decides first whether the board
 *    or OAI's software owns the TB (all rounds follow round 0's owner).
 *  - The board's records arrive as UQ1 packets (ue_fab_rx, any thread). They are parsed into the OAI-facing results:
 *    TB record (+ payload) -> RX_IND (pdu_type, harq_pid, ack_nack, pdu_length = TBS / 8, payload); DCI records ->
 *    fapi_nr_dci_indication_t; status -> per-slot verdict counters; records -> finisher -> fapi_nr_l1_measurements_t.
 *  - ONE completion thread calls ue_fab_poll: entries are finished in registration (= slot) order; an entry finishes
 *    when its record (and payload) is complete or its deadline passed (-> NACK, counter fab_tb_nack_late). Before
 *    anything is written, OAI's own stale-HARQ guards run. Each PDSCH's TX barrier is joined exactly once (also for a
 *    deadline NACK). A record after its deadline is dropped and counted (fab_tb_rec_late; never delivered after a
 *    NACK). A duplicate is dropped (fab_rec_dup).
 *  - Resync (nr-ue.c:975-980 resets every TX barrier): ue_fab_resync bumps the epoch; pending entries of the old
 *    epoch are dropped WITHOUT a barrier join (OAI reset the barriers), records carrying an old-epoch tag are dropped
 *  - Watchdog: K = 4 missing or late records of one stage within 1 s -> the stage drops from authority to shadow at
 *    the next slot boundary (ue_fab_slot_boundary), counter fab_auto_off[stage] with the cause. */
#ifndef UE_FAB_H
#define UE_FAB_H
#include <stdint.h>
#include <pthread.h>
#include <stdio.h>
#include "fapi_nr_ue_interface.h"
#include "u8_meas_fin.h"
#include "ue_ulcrc.h" /* uplink comparison CRC records + comparator */

#define UE_FAB_MAX_PEND 32        /* pending PDSCH entries (4 DL actors x <= 8 slots in flight) */
#define UE_FAB_MAX_MEAS 16
#define UE_FAB_TB_MAXB 36928      /* 36.5 kB max TB (1 layer, 273 PRB, 256QAM) + padding to 16 */
#define UE_FAB_DCI_SLOTS 4        /* DCI record groups kept (slot ring) */
#define UE_FAB_WD_K 4             /* watchdog: K events ... */
#define UE_FAB_WD_WIN_US 1000000  /* ... within 1 s */
#define UE_FAB_TAG_EPOCH_SHIFT 24 /* job tag = epoch [31:24] | sequence [23:0] */
/* run-time knob UE_FAB_TB_HL_US. With it set, a PDSCH job that left the host later than its record deadline -
  UE_FAB_TB_HL_US is HOST-LATE: its late / missing record is counted (tb_late_hostjob) and NACKed as before, but is
  not a PDSCH watchdog event (the stage is not at fault). Value for EARLY (D_tb = T(n) + 2000): 700 -> host-late =
  sent after T + 1.3 ms = D_job, the board's PDSCH job deadline at 3 banks. (Four such events
  within 1 s would switch the PDSCH stage off and, with it, the host mask.) Without EARLY the deadline is P7 + 1500 us, so no job is host-late
  by this rule. */

/* ue_fab_stage_off (the PDCCH lane logic) is counted (wd_hold_req) and refused. Every event keeps its own per-slot
  consequence as before (a late / missing TB record is NACKed, a late MEAS result falls back, a missing DCI is lost
  = DTX). Operator SIGUSR1 / UE_FAB_CTL still sets masks. */
enum { UE_FAB_ST_PDSCH = 0, UE_FAB_ST_MEAS = 1, UE_FAB_ST_UL = 2, UE_FAB_ST_PDCCH = 3, UE_FAB_NST = 4 };
enum { UE_FAB_OWN_NONE = 0, UE_FAB_OWN_SW = 1, UE_FAB_OWN_BOARD = 2 };
/* what the P8 hook does with a PDSCH (ue_fab_pdsch_decide) */
enum { UE_FAB_P8_OAI = 0,          /* OAI decodes it (software owner, or the stage is off / shadow) */
       UE_FAB_P8_BOARD = 1,        /* the board decodes it: send the job, register, skip OAI's PDSCH */
       UE_FAB_P8_NACK = 2 };       /* board-owned TB but no job can go (bit switched off mid-TB, job rejected):
                                      report NACK at once (registered as an immediate NACK), skip OAI's PDSCH */
/* why the watchdog fired */
enum { UE_FAB_WD_MISSING = 1, UE_FAB_WD_LATE = 2 };

/* the RX_IND content the host gives OAI's MAC (= what nr_fill_rx_indication + dl_indication carry) */
typedef struct {
  int frame, slot, hfn;
  int pdu_type;          /* FAPI_NR_RX_PDU_TYPE_DLSCH / RAR / SIB / PCCH (from the RNTI type, as OAI) */
  int harq_pid, cw;
  int ack;               /* rx->pdsch_pdu.ack_nack */
  uint32_t pdu_length;   /* TBS / 8, also for a NACK (OAI's rule) */
  const uint8_t *pdu;    /* payload (valid during the callback); NULL for a NACK */
  int rnti;
  /* (appended): an F-ACK TB and its PUCCH occasion (frame, slot): the MAC writes this TB's HARQ status only into an
    entry of the same occasion */
  int fack, occ_frame, occ_slot;
} ue_fab_tb_ind_t;

/* OAI side (the glue): every write into OAI's state goes through these */
typedef struct {
  void *ctx;
  /* OAI's own guards of nr_ue_dlsch_procedures: 0 = deliver; 1 = process not ACTIVE; 2 = re-armed by a newer slot */
  int (*harq_check)(void *ctx, int cw, int pid, int frame, int slot);
  /* what nr_dlsch_decoding leaves behind: first_rx = 0, decodeResult = ack, status IDLE on ACK (if still the owner) */
  void (*harq_commit)(void *ctx, int cw, int pid, int frame, int slot, int ack);
  void (*deliver_tb)(void *ctx, const ue_fab_tb_ind_t *ind);
  void (*barrier_join)(void *ctx, int ack_slot_and_frame);
  void (*deliver_meas)(void *ctx, int frame, int slot, int hfn, const fapi_nr_l1_measurements_t *m);
  void (*stage_reset)(void *ctx, int fab_rst_bits); /* REG_WRITE 0x1A FAB_RST through the transport */
} ue_fab_ops_t;

/* registration of one PDSCH */
typedef struct {
  uint32_t tag;          /* the job's tag = the descriptor's handle (0 for an immediate NACK) */
  int frame, slot, hfn;
  int cw, pid, rnti, rnti_type;
  uint32_t tbs;          /* bits */
  int k1;                /* k1_feedback; 0 = no HARQ feedback */
  int slots_per_frame;
  int64_t deadline_us;   /* D_rec: after this the TB is NACKed */
  int immediate_nack;    /* UE_FAB_P8_NACK: finish with NACK at the next poll, no record expected */
  int shadow;            /* shadow: OAI decodes and delivers; the record is only compared (ue_fab_shadow_oai) */
  int64_t t_job_us;      /* when the job was sent (0 = unknown); shadow timing */
  int c6_nore;           /* the slot's REs do not reach the host (C6 armed, not a mask slot): a job that is then not sent becomes a
       NACK (never a software decode) */
  /* fack = the board decides this TB's HARQ-ACK bit: OAI's TX slot does not wait for it (no tx_wait_for_dlsch
    increment) and finish_tb does not join the TX barrier; deadline_us is then the "missing" backstop, a late
    record is not a watchdog event; a successful TB goes to the MAC once per new data (new_data = the job's
    new-data bit) */
  int fack;
  int new_data;
} ue_fab_tb_reg_t;

/* registration of one measurement (P9) */
typedef struct {
  uint32_t tag;
  int frame, slot, hfn;
  int kind;              /* 1 CSI-RS, 2 CSI-IM */
  int res;               /* CSI-RS resource index in the slot (the record's [26:25]) */
  u8_fin_cfg_t cfg;      /* finisher config (CSI-RS) */
  int64_t deadline_us;   /* authority: the record deadline; shadow: how long the entry waits for both results */
  int shadow;
  int64_t t_job_us;      /* when the job was sent (0 = unknown); shadow timing */
  /*  take authority entry whose result is TAKEN by P9 in OAI's DL actor (ue_fab_meas_take) instead of being delivered
   *         by the completion thread (deliver_meas, the path the FABR / FABT tests keep exercising)
   *  OAI's value is then compared with the board's (the shadow classes shm_*), OAI's own report is suppressed
   *         Registration comes BEFORE the job is sent; a job that then cannot be sent -> ue_fab_meas_unsent. */
  int take, audit;
} ue_fab_meas_reg_t;

/* what P9 gets for one authority occasion (ue_fab_meas_take). status */
enum { UE_FAB_MT_OK = 0,      /* the board's result (record -> finisher): OAI's own measurement is skipped */
       UE_FAB_MT_NOJOB,       /* the job was registered but not sent (refused before the board's grid, send error) */
       UE_FAB_MT_MISSING,     /* no record by the deadline (D_meas = job + UE_FAB_MEAS_US) */
       UE_FAB_MT_LATE,        /* the record came after the deadline */
       UE_FAB_MT_BAD,         /* the record could not be parsed for the job / OAI would divide by zero / no finisher */
       UE_FAB_MT_IMSTALE,     /* CSI-RS with PMI (bitmap bit 3): the finisher's CSI-IM state missed a CSI-IM record */
       UE_FAB_MT_WAIT,        /* P9 waited past its cap (deadline + grace) and gave up: OAI measures */
       UE_FAB_MT_EPOCH,       /* OAI resynchronised in between */
       UE_FAB_MT_N };
typedef struct {
  int status, kind, res, bitmap, audit;
  int gain_term;         /* the RX gain term the finisher used (the job's) */
  u8_fin_out_t o;        /* CSI-RS (kind 1) */
  uint32_t im_power;     /* CSI-IM (kind 2): the finisher's state after this record = OAI's interference_plus_noise_power */
  int64_t t_job, t_rec, t_res, deadline_us;
} ue_fab_meas_res_t;

/* OAI's own measurement of one CSI occasion, for the shadow comparison. kind 1 = CSI-RS resource res: the locals
 * of nr_ue_csi_rs_procedures right before its report (csi_rx.c, hook); kind 2 = CSI-IM: interference_plus_noise_power
 * right after nr_ue_csi_im_procedures (res -1). gain_term = the RX gain term OAI's RSRP dBm used (openair0_cfg
 * rx_gain[0] - rx_gain_offset[0], csi_rx.c:240). Values the bitmap does not ask for are 0, as OAI and the finisher
 * both leave them. */
typedef struct {
  int frame, slot, kind, res, bitmap;
  uint32_t rsrp, noise, noise_used, im_power;
  int rsrp_dBm, gain_term;
  int16_t log2_maxh;
  uint8_t ri, i11, i12, i13, i2, cqi;
  int32_t sinr;
} ue_fab_meas_oai_t;
/* compared fields (per-field difference counters shm_f[]); the first five are the report fields CSI ("RI / PMI / CQI
 * / RSRP"; RSRP = the linear value and its dBm), the rest are the finisher's internal values that bit-exact
 * definition CSI-f also covers */
enum { UE_FAB_MF_RSRP = 0, UE_FAB_MF_DBM, UE_FAB_MF_RI, UE_FAB_MF_PMI, UE_FAB_MF_CQI, UE_FAB_MF_NREPORT = 5,
       UE_FAB_MF_NOISE = 5, UE_FAB_MF_NUSED, UE_FAB_MF_L2MH, UE_FAB_MF_SINR, UE_FAB_MF_IM, UE_FAB_MF_N };

/* parsed records (also the test's view) */
typedef struct {
  int frame, slot, rnti, pid, ack, log2_maxh, stale, all_zero, reason, ctx, front_code, C, cb_fails, it_max, it_sum;
  uint32_t handle, level, pdu_length, pl_addr, t_done, t_out, magic;
  int pne_p1c0, pne_p0c1; /* [249:244] CBs the engine passed with a CRC fail, [255:250] failed with a CRC ok */
} ue_fab_u5tb_t;
typedef struct {
  int frame, slot, n_dmrs, skipped;
  uint32_t handle, nvar, nvar_last, t_out;
  /* beat 1 = 4 DMRS-symbol entries (ue_pdsch_ind 1.1 / ue_chest: [3:0] symbol, [5:4] rank, [6] delay valid (peak / mean
    > 15), [7] entry valid, [20:8] est_delay int13 (= valid ? pos: 0), [33:21] delay_max_pos int13 (the IDFT peak
    position, > N/2 negative), [63:34] delay_max_val [29:0] (the peak |x|^2 >> 1)) */
  uint8_t e_sym[4], e_rank[4], e_dvalid[4], e_valid[4];
  int16_t e_est[4], e_pos[4];
  uint32_t e_max[4];
} ue_fab_u5meas_t;
typedef struct {
  int ndci, flags, decodes, skipped_found, skipped_after_hit, rej_ss, sfn, slot, nss;
  uint32_t job_id, log2_maxh4, rej_reason, cut;
  uint32_t rd_miss; /* flags bit 3 reader miss, bit 4 rejected late (F-b), bit 5 status out of step */
  fapi_nr_dci_indication_t ind;
} ue_fab_dci_slot_t;
typedef struct {
  int seq, frame, slot, verdict, n_desc, acc_mask, rej_code, rej_desc, pusch, prach, clip;
  uint32_t clip_mask;
  uint64_t peak_power;
} ue_fab_ulstat_t;

typedef struct {
  uint32_t tb_reg, tb_done, tb_ack, tb_nack, tb_nack_late, tb_nack_imm, tb_rec_late, tb_stale_guard, tb_pl_short,
      tb_fallback, tb_board, tb_sw, tb_epoch_drop, rec_dup, rec_unknown, rec_old_epoch, rec_bad, rec_u5meas, rec_eos,
      barrier_joins, meas_reg, meas_done, meas_late, meas_rec_late, meas_im_crash, dci_slots, dci_recs, dci_late,
      dci_missing, ul_stat, ul_sent, ul_late, ul_early, ul_fmt, ul_rej, ul_clip, ul_missing, resync, auto_off[UE_FAB_NST],
      auto_off_cause[UE_FAB_NST], wd_events[UE_FAB_NST], sh_tb_cmp, sh_tb_diff, pend_full;
  uint32_t tb_unsent, tb_unsent_late; /* registered TBs whose job could not be sent (voided / immediate NACK); those whose deadline NACK came first */
  uint32_t dci_fc_miss, dci_fc_late, dci_fc_step, dci_fc_zf;
  uint32_t ul_dup, ul_crc_rec, ul_crc_bad; /* UL_STAT verdict 4 (duplicate slot, ue_ul_job 1.1); CRC records (verdict 7) */
  /* shadow TB classes
   *   eq        both ACK, payload identical               (a) pass
   *   diff      both ACK, payload different               (a) FAIL - must stay 0
   *   oai_only  OAI ACK, board NACK                        (b) counted, judged by the paired sign test
   *   board_only board ACK, OAI NACK                       (c) allowed (better decoder)
   *   both_nack both NACK
   *   pl_short  board ACK but its payload incomplete when compared (transport loss, not a decoder result)
   *   rec_bad   the record does not describe this TB (pdu_length != TBS / 8 or pid)
   *   no_rec    OAI reported, no board record before the shadow wait ended
   *   no_oai    board record, OAI never reported (OAI's own guards skipped the decode)
   *   none      neither */
  uint32_t sh_eq, sh_diff, sh_oai_only, sh_board_only, sh_both_nack, sh_pl_short, sh_rec_bad, sh_no_rec, sh_no_oai, sh_none;
  /* shadow MEAS classes. Pairing is by identity (kind, frame, slot, CSI-RS resource), never by arrival order
   *   eq       board record (through the finisher) and OAI's result, every compared field equal
   *   DIFF     a report field differs (RSRP linear or dBm, RI, PMI, CQI)            must stay 0
   *   diffx    report fields equal, an internal field differs (gap noise, noise used for the PMI / SINR, log2_maxh,
   *            SINR; CSI-IM power)                                                   must stay 0 too
   *   no_rec   OAI measured, no board record within the shadow wait (a record after it: also meas_rec_late)
   *   no_oai   board record, OAI never reported the occasion
   *   rec_bad  the record cannot be parsed for this occasion's configuration (or no finisher linked)
   *   none     neither
   * outside the classes: oai_nojob = OAI measured an occasion that has no registered job (job refused / not sent);
   * oai_dup = OAI reported an identity twice; gain_chg = the RX gain term changed between the job (P9) and OAI's
   * measurement (the finisher then uses OAI's term, so this is not a difference) */
  uint32_t shm_eq, shm_diff, shm_diffx, shm_no_rec, shm_no_oai, shm_rec_bad, shm_none, shm_oai_nojob, shm_oai_dup, shm_gain_chg;
  uint32_t shm_f[UE_FAB_MF_N]; /* per compared field: occasions in which it differed */
  /* (MEAS authority, take entries): mt_ok = board results P9 used; mt_fb[status] = per-occasion fallbacks to OAI's own
   * measurement by cause (index UE_FAB_MT_*; [0] unused); mt_none = P9 asked for an occasion that has no take entry
   * (not counted as a fallback here: the glue counts it when MEAS is in authority); meas_unsent = jobs registered and
   * then not sent; mt_untaken = resolved results P9 never asked for (expired); mt_late_res = an entry resolved after P9
   * gave up (its result discarded) */
  uint32_t mt_ok, mt_fb[UE_FAB_MT_N], mt_none, meas_unsent, mt_untaken, mt_late_res, mt_audit;
  /* dci_flagged = P12 got a group whose slot record is flagged (bits 0-2, F-c bit 3) -> OAI decoded the slot
   * (watchdog event); dci_to_cmp = groups the PDCCH comparator took (shadow slots: never in P12's ring) */
  uint32_t dci_flagged, dci_to_cmp;
  /* (F-ACK; appended; printed by ue_fab_summary only once F-ACK was switched on)
   *   fack_reg        TBs registered with the board deciding their bit      fack_join_skip  barrier joins skipped (= increments skipped)
   *   fack_dedup      successful board TBs NOT delivered again (38.321 5.3.2.2: same TB, no new data since its first delivery)
   *   fack_missing    no record by the backstop (NACK to the MAC)            fack_rec_after  a record after the backstop (not a watchdog event)
   *   fack_pl_lost    board ACK, payload incomplete at the backstop (the gNB has the ACK; RLC recovers; Msg4: new RA)
   *   fack_lk_pend / fack_lk_done / fack_lk_none   codebook lookups: pending bind / already decided (constant) / no F-ACK TB
   *   fack_uci_sent / fack_uci_fmt   UCI_JOBs sent / refused by the host's own format check
   *   fack_st[8]      status records by verdict (0 sent .. 7 off)            fack_st_bad     unparsable / unknown seq
   *   fack_b_ack / fack_b_nack / fack_b_dflt / fack_b_idmm / fack_b_const    bound bits as the board decided them
   *   fack_cons_bad   board ACK but the host's record says NACK (must be 0)  fack_cons_strict board NACK-decoded, host ACK
   *   fack_cons_unk ACK / NACK decided with no host record of the tag (yet) fack_cons_recbad board ACK, CRC-ok record
   *   that the host refused
   *   fack_guard_dlv  an ACKed F-ACK TB whose HARQ process OAI already re-armed (stale guard): SDU delivered, no HARQ write
   *   fack_jd_reset STATS counter decreases */
  uint32_t fack_reg, fack_join_skip, fack_dedup, fack_missing, fack_rec_after, fack_pl_lost, fack_lk_pend, fack_lk_done,
      fack_lk_none, fack_uci_sent, fack_uci_fmt, fack_st[8], fack_st_bad, fack_b_ack, fack_b_nack, fack_b_dflt, fack_b_idmm,
      fack_b_const, fack_cons_bad, fack_cons_strict, fack_cons_unk, fack_jd_reset, fack_cons_recbad, fack_guard_dlv;
  /* (appended): barrier joins skipped for a board TB with K1 < the build-ahead (its increment was skipped too) */
  uint32_t b6d_join_skip;
  /* (appended): deadline NACKs of host-late PDSCH jobs (UE_FAB_TB_HL_US): no watchdog event */
  uint32_t tb_late_hostjob;
  /* (appended; 0 = decoded) */
  uint32_t tb_rec_ack_hl, tb_rec_ack_ok, tb_rec_nack_hl, tb_rec_nack_ok, tb_rec_nack_s0, tb_rec_nack_fc[16];
  /* (appended; counted and printed only with UE_FAB_WD_HOLD set): watchdog episodes HELD (K events within the window,
    or an external stage-off request such as the PDCCH lane logic) per stage: the stage stayed in authority */
  uint32_t wd_hold_ep[UE_FAB_NST], wd_hold_req[UE_FAB_NST];
} ue_fab_cnt_t;

/* shadow timing histograms (completion thread only; 10 us bins, -20 ms .. +20 ms, exact min / max)
 *   UE_FAB_H_DELTA board TB complete (record + payload arrival) - OAI decode done
 *   UE_FAB_H_BOARD  board TB complete - job sent (P7)
 *   UE_FAB_H_OAI    OAI decode done   - job sent (P7) */
/* (MEAS shadow): UE_FAB_H_MDELTA board MEAS record arrival - OAI's measurement of the same occasion done
 *   UE_FAB_H_MBOARD board MEAS record arrival - job sent (P9) */
/* (MEAS authority)
 *   UE_FAB_H_MRES   take entry resolved (record -> finisher done, or deadline) - job sent
 *   UE_FAB_H_MTAKE  P9 got its answer - job sent (how far behind OAI's DL actor the board's result was ready) */
enum { UE_FAB_H_DELTA = 0, UE_FAB_H_BOARD = 1, UE_FAB_H_OAI = 2, UE_FAB_H_MDELTA = 3, UE_FAB_H_MBOARD = 4, UE_FAB_H_MRES = 5,
       UE_FAB_H_MTAKE = 6, UE_FAB_NH = 7 };
#define UE_FAB_HB_US 10
#define UE_FAB_HLO_US (-20000)
#define UE_FAB_HN 4000

typedef struct ue_fab ue_fab_t;

/* life cycle. mask = UE_FAB authority bits, shadow = UE_FAB_SHADOW bits (ue_fab_jobs.h UE_FAB_*) */
ue_fab_t *ue_fab_new(const ue_fab_ops_t *ops, int mask, int shadow);
void ue_fab_free(ue_fab_t *f);
int ue_fab_mask(const ue_fab_t *f);   /* current authority bits (after watchdog drops) */
int ue_fab_shadow(const ue_fab_t *f);
void ue_fab_set_masks(ue_fab_t *f, int mask, int shadow); /* SIGUSR1 re-read; applied at the next slot boundary */
uint32_t ue_fab_next_tag(ue_fab_t *f); /* epoch [31:24] | sequence [23:0] (never 0) */
extern int ue_fab_tag_split; /* 1 = the sequence keeps bit 23 = 0 (the R5's tags own bit 23) */
int ue_fab_epoch(const ue_fab_t *f);
const ue_fab_cnt_t *ue_fab_counters(const ue_fab_t *f);

/* owner rule; called at P7 for every active PDSCH. job_ok = the compiled job's verdict was 0 and it was sent.
 * pid = the HARQ pid (0..31) for a C-RNTI TB, 32 for a broadcast TB (SI / P / RA RNTI: broadcast context 32, so a
 * broadcast TB never changes the owner of a live C-RNTI process with the same DCI pid; sequence bc_after_pid) */
int ue_fab_pdsch_decide(ue_fab_t *f, int cw, int pid, int ndi, int job_ok);
/* the owner rule when C6 is armed. nore = the slot's REs do not reach the host (not a mask slot, or MAYBE). Then no
 * round may go to OAI: a TB whose round 0 did not reach the board stays board-owned and its next round's job goes out
 * as the board's FIRST reception (*ndi_job = 1: new-data bit w1[29] clears the soft buffer, for any rv); a round that
 * cannot go to the board is a NACK. A software-owned process (round 0 decoded by OAI on a mask slot, or before the
 * arm) converts at its first round on a no-RE slot. With REs (nore 0) the rule of ue_fab_pdsch_decide applies, except
 * that a pending reset still makes the next board job a first reception. *ndi_job = the NDI the job must carry (the
 * caller re-compiles the job when it differs from ndi). */
/* the masks that will be in force after the NEXT ue_fab_slot_boundary (a pending SIGUSR1 / UE_FAB_CTL request, then
 * pending watchdog auto-offs), without applying them: the C6 controller disarms BEFORE a stage leaves */
void ue_fab_peek_masks(ue_fab_t *f, int *mask, int *shadow);
int ue_fab_pdsch_decide_c6(ue_fab_t *f, int cw, int pid, int ndi, int job_ok, int nore, int *ndi_job);
/* the job with the forced first reception went out: the reset is done */
void ue_fab_c6_reset_sent(ue_fab_t *f, int cw, int pid);
int ue_fab_c6_reset_pending(const ue_fab_t *f, int cw, int pid);
/* at the arm: every software-owned process becomes board-owned with its next round a first reception; returns how many */
int ue_fab_c6_arm_convert(ue_fab_t *f);
int ue_fab_tb_owner(const ue_fab_t *f, int cw, int pid);
/* decide() chose the board (job_ok = verdict 0), but the job was then NOT sent (the plugin refuses jobs before the
 * board's grid; a send error). Round 0 (ndi 1): the TB goes back to software (owner SW, counted as a fallback instead
 * of a board TB) -> UE_FAB_P8_OAI, so its retransmissions stay with OAI, which holds the soft bits. A later round of
 * a board-owned TB: UE_FAB_P8_NACK (the board owns the soft bits; unchanged rule). */
int ue_fab_pdsch_unsent(ue_fab_t *f, int cw, int pid, int ndi);
/* register (P7). Returns 0, or -1 when the table is full (the caller then keeps the TB in OAI: counted pend_full) */
int ue_fab_tb_register(ue_fab_t *f, const ue_fab_tb_reg_t *r);
/* register FIRST, then send. act = ue_fab_pdsch_decide's answer (or UE_FAB_P8_OAI in shadow), want = the job goes out
 * (act BOARD, or a shadow job with verdict 0). r is registered when act != OAI or want; then send(sctx) is called
 * when want. A failed send: ue_fab_pdsch_unsent decides (round 0: software, the entry is voided; a later round: NACK,
 * the entry becomes an immediate NACK); a shadow entry is voided. Table full: nothing is sent, OAI. Returns the final
 * P8 act; *sent = 1 if the job went out. Never holds the mutex while send() runs. */
int ue_fab_pdsch_issue(ue_fab_t *f, const ue_fab_tb_reg_t *r, int act, int want, int cw, int pid, int ndi,
                       int (*send)(void *sctx), void *sctx, int *sent);
/* the TB registered with this tag was not sent. board = it was a board job (act BOARD): the owner rule of
 * ue_fab_pdsch_unsent applies (round 0: software, entry voided -> OAI; later round: entry -> immediate NACK -> NACK);
 * a shadow entry is voided (OAI). If the entry already met its deadline (being finished / finished as a NACK) the
 * core's NACK stands: NACK for a board job (OAI must not decode it too), OAI for shadow; dropped by a resync: OAI. */
int ue_fab_tb_unsent(ue_fab_t *f, uint32_t tag, int cw, int pid, int ndi, int board);
int ue_fab_meas_register(ue_fab_t *f, const ue_fab_meas_reg_t *r);
/* the job of a registered MEAS entry (tag) was NOT sent: the entry resolves in order without a record (take: fallback
 * NOJOB; shadow: dropped, no class); a CSI-IM entry marks the finisher's CSI-IM state stale */
void ue_fab_meas_unsent(ue_fab_t *f, uint32_t tag);
/* P9 (OAI's DL actor) asks for the board's result of one occasion (kind 1 CSI-RS resource res, kind 2 CSI-IM res -1).
 * Returns 1 = board result in *out (status OK); 0 = not resolved yet (out->deadline_us = the entry's deadline): wait
 * and ask again, with give_up = 1 once the caller's own cap has passed; -1 = fallback, OAI measures (out->status =
 * cause, counted mt_fb[]); -2 = no take entry for this occasion (nothing counted). */
int ue_fab_meas_take(ue_fab_t *f, int frame, int slot, int kind, int res, int give_up, int64_t now_us, ue_fab_meas_res_t *out);
/* (UE_FAB_P9_FIN, default off): P9 runs the finisher of its own occasion as soon as the record is in, instead of
 * waiting for the completion thread (which delivers TBs first and shares its CPU with the UE thread). on: the
 * completion thread leaves a take entry alone until D_meas. ue_fab_meas_fin: 1 = one entry of this slot finished (its
 * result is ready for ue_fab_meas_take), 0 = nothing to do. */
void ue_fab_set_p9fin(ue_fab_t *f, int on);
int ue_fab_meas_fin(ue_fab_t *f, int frame, int slot, int64_t now_us);
/* shadow: OAI's own result of a TB (hook after nr_ue_dlsch_procedures) for the comparison */
void ue_fab_shadow_oai(ue_fab_t *f, int frame, int slot, int pid, int ack, const uint8_t *pdu, uint32_t len);
/* the same with the time OAI's decode finished */
void ue_fab_shadow_oai_t(ue_fab_t *f, int frame, int slot, int pid, int ack, const uint8_t *pdu, uint32_t len, int64_t now_us);
/* one line per finished shadow TB (class, acks, iterations, times) to fp (NULL = off); completion thread writes */
void ue_fab_set_shlog(ue_fab_t *f, FILE *fp);
/* OAI's own result of one CSI occasion (shadow), paired with the registered shadow entry of the same identity
 * (kind, frame, slot, res for CSI-RS); any thread */
void ue_fab_shadow_meas_oai(ue_fab_t *f, const ue_fab_meas_oai_t *o, int64_t now_us);
/* the same, returning 1 when the value belonged to an AUDIT occasion (MEAS authority: the board's result went to the
 * MAC, so the caller suppresses OAI's own report of it), else 0 */
int ue_fab_meas_oai(ue_fab_t *f, const ue_fab_meas_oai_t *o, int64_t now_us);
/* one "SHM ..." line per finished shadow MEAS occasion (class, differing fields, both sides' values, times) to fp
 * (NULL = off); completion thread writes */
void ue_fab_set_mlog(ue_fab_t *f, FILE *fp);
/* the field names of UE_FAB_MF_* ("rsrp", "dBm", ...) */
const char *ue_fab_mf_name(int field);
/* histogram access: samples, exact min / max (us), and the q-quantile (upper edge of its 10 us bin, us) */
uint64_t ue_fab_hist_n(const ue_fab_t *f, int which);
int64_t ue_fab_hist_min(const ue_fab_t *f, int which);
int64_t ue_fab_hist_max(const ue_fab_t *f, int which);
int64_t ue_fab_hist_q(const ue_fab_t *f, int which, double q);
/* every counter and the three histograms as one "key=value ..." line; returns its length */
int ue_fab_summary(const ue_fab_t *f, char *out, int n);
/* 1 when f->mu really is a priority-inheritance mutex (read back from the mutex, glibc), else 0 */
int ue_fab_mu_pi(ue_fab_t *f);
/* the glue's mode (1 = on; the summary prints the fack_* counters once it was on) */
void ue_fab_fack_set(ue_fab_t *f, int on);
int ue_fab_fack_on(const ue_fab_t *f);
/* build = the UL build-ahead B (rx2tx) when the K1/K2 split is on, 0 = off. A TB with 0 < K1 < B never joins the TX barrier */
void ue_fab_b6d_set(ue_fab_t *f, int build);
/* the codebook's question for one HARQ entry of PUCCH occasion ul_frame.ul_slot: is its TB board-decided (F-ACK)?
   0 = no F-ACK TB for this entry (OAI's own rule); 1 = pending: bind it (*tag, *pdsch_frame, *pdsch_slot); 2 = already
   decided by the host's record (*ack: the constant bit) */
int ue_fab_fack_lookup(ue_fab_t *f, int cw, int pid, int ul_frame, int ul_slot, uint32_t *tag, int *pdsch_frame,
                       int *pdsch_slot, int *ack);
/* a UCI_JOB went out (its host seq and binds, for the status record's consistency check) */
void ue_fab_fack_uci_sent(ue_fab_t *f, int seq, int frame, int slot, int nb, const uint32_t *tags, const int *src);
void ue_fab_fack_uci_fmt(ue_fab_t *f);
/* P7: OAI decided "new data" for (cw, HARQ id) (any owner): a new TB generation for deliver-once */
void ue_fab_fack_newdata(ue_fab_t *f, int cw, int pid);
/* STATS words 64..69 (ue_jobdmx 1.1 jd_ucnt) of a 70- / 72-word STATS record, + 70..71 (TB-event fork) of a 72-word
  one: deltas with the decrease-as-reset rule */
void ue_fab_fack_stats(ue_fab_t *f, const uint32_t *w70, int nw);
/* uplink comparison: the host's CRC of one RE_UL symbol it sends (kind 0; stamp = the packet's board counter, low
  32 bits) or of a PRACH's bins (kind 1); paired with the board's CRC record while UL is in shadow (ue_ulcrc.h) */
void ue_fab_ul_host_crc(ue_fab_t *f, int kind, int frame, int slot, int sym, uint32_t stamp, int n_re, uint32_t crc, int zero, int64_t now_us);
ue_ulcrc_cmp_t *ue_fab_ulcrc(ue_fab_t *f);
/* per-slot UL facts for the uplink comparison classes. note BEFORE the job is sent (clears the slot's board status)
  lead_us = air - board_now at the send (INT32_MIN unknown); types 1 PRACH 2 PUSCH 4 SRS 8 PUCCH; hverdict = the glue's verdict
  (0 compiled); cover = the late guard keeps (authority) / would keep (shadow) the slot in OAI */
void ue_fab_ul_job_note(ue_fab_t *f, int frame, int slot, int64_t t_send_us, int lead_us, int npdu, int types, int hverdict, int cover);
void ue_fab_ul_job_sent(ue_fab_t *f, int frame, int slot, int sent);
/* the slot's PUSCH TB as P10 handed it to the board (tb NULL / tbs 0 = no PUSCH): TB size, HARQ id, rv, an XOR fold
  of its 8-byte words and its first 64 bytes. Logged as one ULTB line with the slot's first DIFF (comparator in
  shadow or in authority-merge), so a differing board slot can be tied to its TB (e.g. a PDCP header byte). */
void ue_fab_ul_job_tb(ue_fab_t *f, int frame, int slot, const uint8_t *tb, int tbs, int pid, int rv);
/* the clock slip OAI applied at the start of a frame (the plugin's table; samples): stamp differences are classed by it */
void ue_fab_set_slip_fn(ue_fab_t *f, int (*fn)(int frame));
/* the plugin's TX pacer drops its own packets of a slot the FABRIC owns and sends every other slot (merge FABSRC 3
  passes them).
  ue_fab_ul_job_auth: after ue_fab_ul_job_note, BEFORE the send: auth = P10 handed the job to the fabric as the slot's owner
  (UL authority, compiled, FABSRC acknowledged, lead >= the guard); ts0 / len = the slot's samples on the plugin's device
  clock (OAI's TX timestamp + first_ts; len = samples of the slot), for the PRACH (TX_IQ) lookup by time.
  ue_fab_ul_owned (the pacer, per symbol at its send point; lock-free): -1 = the board is not in merge (the pacer does nothing),
  1 = the fabric owns the slot (drop the host's packets), 0 = the host sends. A slot is the fabric's only if, at
  its FIRST query, the job was sent with auth AND its UL_STAT verdict 0 is in; otherwise it is the host's for good
  (sticky). A fabric slot whose verdict later becomes 5 is handed back: its remaining symbols go out from the host
  (ul_nodata_part). now_us = CLOCK_MONOTONIC us (the clock of t_send): a note older than 20 ms is stale.
  ue_fab_ul_owned_ts: the same for a device timestamp (a TX_IQ burst: OAI's PRACH slot), via the last 64 auth notes. */
void ue_fab_ul_job_auth(ue_fab_t *f, int frame, int slot, int auth, int64_t ts0, int len);
int ue_fab_ul_owned(ue_fab_t *f, int frame, int slot, int64_t now_us);
int ue_fab_ul_owned_ts(ue_fab_t *f, int64_t ts_dev, int64_t now_us);
/* the glue sets it at the acknowledgement and clears it BEFORE leaving merge (after the last slot handed to the
  fabric has aired). Off
  ue_fab_ul_owned = -1, whatever the mask (a mask demotion alone does not put both copies of in-flight slots on air) */
void ue_fab_set_ul_merge(ue_fab_t *f, int on);
/* t_us = CLOCK_MONOTONIC us when the plugin's UL sender put the slot's job's LAST frame on the wire (plugin
  ue_fab_tp_set_ultail). The pacer's rule for "no verdict at the decision point" stays "the host sends"; the tail
  splits those slots: undec_tail (the tail left later than air - D_ul, or not yet: the board cannot compose the
  slot, it refuses it -> one copy) and undec_intime (the tail left in time: a record-path / board stall, the only
  class that can put two copies into the merge). dul_us = the board's D_ul (us; <= 0: 1100). */
void ue_fab_ul_job_tail(ue_fab_t *f, int frame, int slot, int64_t t_us);
void ue_fab_set_ul_dul_us(ue_fab_t *f, int dul_us);
/* the host's TX lead must EQUAL the board's ulsrc hold H. hold_us from ue_ulsrc.h_lead (samples of the rate; -1 =
  unknown); lead_ok: |H - tx_lead| <= 1 us (and both known), else no authority */
int ue_fab_ul_hold_us(long h_lead_samples, double fs_hz);
int ue_fab_ul_lead_ok(int hold_us, int tx_lead_us);
/* write the queued uplink comparison lines to the MEAS log (call from a non-RT thread; returns the lines written) */
int ue_fab_log_drain(ue_fab_t *f);
/* 1 when the bitstream's ul_src_max < 3, shadow -> 2 (0 when ul_src_max < 2: no UL shadow on that bitstream), else 0 */
int ue_fab_ul_src_want(int ul_auth, int ul_shadow, int src_max);

/* one received UQ1 packet of a record type (0x13 / 0x15 / 0x17 / 0x19), any thread. flags / aux0 / aux1 as
 * ue_u9msg.h. Returns 0, or < 0 for a malformed packet (counted rec_bad). */
int ue_fab_rx(ue_fab_t *f, int type, int flags, uint32_t aux0, uint32_t aux1, const uint8_t *p, int len, int64_t now_us);

/* the completion thread's step: finish what is ready or expired, in order; returns the number of entries finished */
int ue_fab_poll(ue_fab_t *f, int64_t now_us);
/* the completion waiter's two inputs.
 *  ue_fab_set_notify: the core calls fn(ctx, due) AFTER releasing its mutex whenever ue_fab_poll may have work that
 *    the waiter cannot know of: due == 0 = a queue head became finishable by an event (a TB / MEAS record or the
 *    payload's last byte, OAI's shadow result, a not-sent job, a resync); due > 0 = a new queue head (registration
 *    into an empty queue) whose deadline + 1 (us, CLOCK_MONOTONIC) may be earlier than the waiter's wake-up. Any
 *    thread.
 *  ue_fab_next_due: when ue_fab_poll can next act without an event (0: now; INT64_MAX: nothing timed pending). */
typedef void (*ue_fab_notify_t)(void *ctx, int64_t due_us);
void ue_fab_set_notify(ue_fab_t *f, ue_fab_notify_t fn, void *ctx);
int64_t ue_fab_next_due(ue_fab_t *f);
/* P12: the DCI records of (frame, slot) if they arrived; 1 = *out filled, 0 = not (yet). Consumes the group. */
int ue_fab_dci_take(ue_fab_t *f, int frame, int slot, ue_fab_dci_slot_t *out);
/* glue executables/ue_fab_dmir.h: P12 at its deadline with the R5's copy of the slot's raw DCI group (w[nw], the
 * fabric's UQ1 0x15 words). Under the core mutex, FIRST WINS
 *  - the ring-A copy is in P12's ring by now -> compared with w (dm EQ / DIFF, RING_WON); inject: *out = the ring copy, return 2;
 *  - else w is parsed (the same parser; sfn / slot must match, epoch as rx_u6) and the slot remembered: inject -> *out, return 1
 *    (FED; dci_slots / dci_recs counted as a ring group); the later ring-A copy is compared byte-wise (EQ / DIFF) and dropped as
 *    dci_late (LATE_DROP); shadow (inject 0) -> return 0, the later copy is compared and then goes to P12's ring as before.
 *  Returns -1 for unusable words (PARSE / EPOCH counted). */
enum { UE_FAB_DMK_FED = 0, UE_FAB_DMK_EQ, UE_FAB_DMK_DIFF, UE_FAB_DMK_LATE_DROP, UE_FAB_DMK_RING_WON, UE_FAB_DMK_NOLATE,
       UE_FAB_DMK_PARSE, UE_FAB_DMK_EPOCH, UE_FAB_DMK_N };
int ue_fab_dci_mirror(ue_fab_t *f, int frame, int slot, const uint32_t *w, int nw, int inject, ue_fab_dci_slot_t *out, int64_t now_us);
/* the raw words of the ring-A group of (frame, slot) last put in P12's ring (kept after the take; 0 = not kept) */
int ue_fab_dci_raw(ue_fab_t *f, int frame, int slot, uint32_t *w, int cap);
void ue_fab_dmir_counts(ue_fab_t *f, uint32_t *k); /* k[UE_FAB_DMK_N] */
/* P12 gave up waiting for (frame, slot): counts a missing record for the watchdog */
void ue_fab_dci_missing(ue_fab_t *f, int64_t now_us);
/* (UE_FAB_R5S2): the R5 SENT this slot's PDSCH job (its tag), the A53 takes no TB of the slot (reason 0: no DCI at
  P7, e.g. its DCI copy missed P12's deadline; 1: OAI decodes the slot itself): the stash is released, later
  packets dropped, counted (STATS r5e_void=nodci/oai) instead of a 20-ms TTL drop */
void ue_fab_r5e_void(ue_fab_t *f, uint32_t tag, int reason, int64_t now_us);
/* the UL status of a slot that never came (the host's own deadline): watchdog */
void ue_fab_ul_missing(ue_fab_t *f, int64_t now_us);
/* slot boundary (UE_thread, once per slot): applies watchdog drops and SIGUSR1 masks */
void ue_fab_slot_boundary(ue_fab_t *f, int frame, int slot, int64_t now_us);
/* OAI resynchronised (nr-ue.c:975-980) */
void ue_fab_resync(ue_fab_t *f);

/* record parsers (pure; exposed for the tests). beats are 32 bytes little-endian. */
int ue_fab_parse_u5tb(const uint8_t b0[32], const uint8_t b1[32], ue_fab_u5tb_t *r);
int ue_fab_parse_u5meas(const uint8_t b0[32], const uint8_t b1[32], ue_fab_u5meas_t *r);
int ue_fab_parse_dci(const uint32_t *w, int n, ue_fab_dci_slot_t *o);
int ue_fab_parse_ulstat(uint64_t w0, uint64_t w1, ue_fab_ulstat_t *o);
/* records: CSI_MEAS (n words) -> finisher input (ls = caller buffer [nrx][nrb][ports]); CSIIM_MEAS -> input */
int ue_fab_parse_u8csi(const uint64_t *w, int n, const u8_fin_cfg_t *cfg, u8_csi_rec_in_t *r, u8_c16_t *ls);
int ue_fab_parse_u8im(const uint64_t *w, int n, u8_im_rec_in_t *r);
/* the result struct OAI's nr_ue_csi_rs_procedures sends (csi_rx.c:1323), from the finisher's output */
void ue_fab_meas_fill(const u8_fin_out_t *o, int gNB_index, int Nid_cell, fapi_nr_l1_measurements_t *m);
int ue_fab_pdu_type(int rnti_type); /* nr_ue_dlsch_procedures' switch */

/* the finisher is a function pointer pair (u8_meas_fin.c #includes OAI's csi_rx.c). Linked into nr-uesoftmodem
 * through src/u8_fin_link.c (csi_rx.c's four global functions renamed u8fin_*, so OAI's own csi_rx.o and the
 * finisher's copy live in one binary). Not set: shadow MEAS entries are classed rec_bad, authority delivers nothing. */
typedef struct {
  int (*fin_im)(u8_fin_state_t *st, const u8_im_rec_in_t *r, u8_fin_mode_t mode);
  void (*fin_csi)(const u8_fin_state_t *st, const u8_fin_cfg_t *c, const u8_csi_rec_in_t *r, u8_fin_mode_t mode,
                  u8_fin_out_t *o);
  int gNB_index, Nid_cell;
} ue_fab_fin_t;
void ue_fab_set_fin(ue_fab_t *f, const ue_fab_fin_t *fin);

/*  - DCI sink: every parsed DCI group of the current epoch is first offered to fn (the PDCCH comparator, any thread,
 *    called under the core's mutex: fn must not call back into the core); fn returns 1 = taken (a shadow slot it
 *  - ue_fab_dci_flagged: P12 refused a flagged group (counter dci_flagged, PDCCH watchdog event).
 *  - ue_fab_stage_off: drop stage st from authority to shadow at the next slot boundary (counted auto_off[st], cause),
 *    as the watchdog does; used by the glue's PDCCH re-arm logic (STATS lane dead). */
typedef int (*ue_fab_dci_sink_t)(void *ctx, const ue_fab_dci_slot_t *d, int64_t now_us);
enum { UE_FAB_WD_FLAGGED = 3, UE_FAB_WD_DEAD = 4 };
void ue_fab_set_dci_sink(ue_fab_t *f, ue_fab_dci_sink_t fn, void *ctx);
void ue_fab_dci_flagged(ue_fab_t *f, int64_t now_us);
void ue_fab_stage_off(ue_fab_t *f, int st, int cause);
/* UE_FAB_WD_HOLD as read by ue_fab_new (0 = off) */
int ue_fab_wd_hold(const ue_fab_t *f);
/* the per-TB DL result hook. Set (non-NULL) by the glue only with UE_FAB_TBLOG; unset (the default) = never called
  and nothing extra is computed: the core as before. fn is called once per finished registration by the thread that
  finished it (the completion thread in ue_fab_poll; the resync caller for the entries a resync drops), AFTER the
  core's mutex is released; it must not block. Every field is a copy (the entry may be reused as soon as fn is
  called). */
typedef struct {
  uint32_t tag;
  int frame, slot, hfn, cw, pid, rnti_type, k1;
  uint32_t tbs;          /* bits */
  int act;               /* 1 record, 2 NACK at the deadline, 3 immediate NACK, 4 shadow done, 5 voided (never sent),
                            6 dropped by a resync (ue_fab_resync) */
  int ack;               /* the host's final ACK = what OAI's MAC got (act 1-3; 0 otherwise; with guard 1 nothing was
                            delivered: OAI had re-armed the process) */
  int have_rec;          /* 1 a record, 0 none, -1 a record after the deadline */
  int rec_ack, front_code, reason, C, cb_fails, it_max, it_sum, stale; /* the TB record (have_rec 1; else -1) */
  int rec_bad;           /* act 1: the record did not describe the registration (pdu_length / pid): NACKed */
  int pl_short;          /* act 2 with a record in: an ACK record whose payload was incomplete at the deadline */
  int hl;                /* the job was host-late (UE_FAB_TB_HL_US; always 0 with that knob off) */
  int guard;             /* OAI's stale-HARQ guard refused the delivery / HARQ write (finish_tb's g) */
  int epoch_drop;        /* act 1-3: OAI resynchronised while the entry was being finished: nothing delivered */
  int shadow, fack, new_data, c6_nore;
  int64_t t_job_us, deadline_us, t_rec_us, t_pl_us, t_fin_us; /* CLOCK_MONOTONIC us (0 = none) */
  /* the TB record's channel level, log2_maxh and pass != CRC counts (have_rec 1; else -1 / level 0), and the
    MEASUREMENT record of the same handle (meas 1; only with ue_fab_set_tbres_meas on, else 0) */
  int log2_maxh, pne_p1c0, pne_p0c1;
  uint32_t level;
  int meas;
  ue_fab_u5meas_t m;
} ue_fab_tbres_t;
typedef void (*ue_fab_tbres_fn)(void *ctx, const ue_fab_tbres_t *r);
void ue_fab_set_tbres(ue_fab_t *f, ue_fab_tbres_fn fn, void *ctx);
/* on = the core keeps the measurement records (kind 3; until now only counted) in a small cache by handle and hands
  each TB result the one of its handle (ue_fab_tbres_t.meas / .m). Off (the default): as before. */
void ue_fab_set_tbres_meas(ue_fab_t *f, int on);
#endif
