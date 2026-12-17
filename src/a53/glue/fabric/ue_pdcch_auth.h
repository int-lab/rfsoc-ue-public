/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_pdcch_auth.h: Rules for using the fabric's DCI records instead of OAI's PDCCH decoding: interface.
 */
/* OAI-agnostic: the glue (executables/ue_fab.c) calls these at its hook points;
 * every time is an argument (host CLOCK_MONOTONIC us), so the tests run with a deterministic clock.
 *
 * In plain words.
 *  - Host-late rule: no PDCCH job is sent after T(n) + L_pc (700 us): its CORESET bank may already be gone,
 *    and such jobs can block the job lane. OAI decodes that slot (no watchdog event).
 *  - P12 deadline: D = T(n) + D_dci (650 us), on the host clock; for a slot whose job went out late in the
 *    slot (the slot loop sends at ~T + 0.55 ms) at least job send + D_s2 (450 us = design maximum of 64
 *    decodes 243 us + the measured max delta_rx 201.6 us, rounded up); T(n) unknown -> P12 entry + 400 us. Wall backstop: never
 *      later than P12 entry + W_max (900 us) + 200 us. Early
 *    (tick-driven) slots keep the hard T + 650; a slot whose job can only be sent after T(n) gets max(T + 650, send +
 *    450): d_s2_us = 450 is the default. d_s2_us <= 0 switches it off (pure T + 650): at run time UE_FAB_D_S2_US=0,
 *    or as the default the one line ".d_s2_us = 450" in pa_cfg_default (ue_pdcch_auth.c). This second term never applies
 *    to an early slot.
 *  - Per-slot fallback: job not sent -> OAI at once (no event); no group by D -> OAI, `dci_missing` (event); group
 *    flagged (slot-record flags bits 0-2, F-c bit 3) -> whole slot to OAI, `dci_flagged` (event).
 *  - PDCCH watchdog + re-arm: in authority, K = 4 events (missing / flagged) within 1 s, or the board's STATS showing
 *    lane 1 dead / watchdog-aborted -> PDCCH to shadow at the next slot boundary AND one FAB_RST PDCCH (FAB_RST bit 1
 *    is the only thing that clears ue_jobdmx's dead[1]); back to authority only by the operator. In shadow: 4
 *    comparator no_rec within 1 s, or the STATS lane-dead sign -> FAB_RST PDCCH, at most once per second. The re-arm
 *     cannot loop and never acts on old signs
 *      - after a FAB_RST every latch is cleared; no_rec of slots registered before the RST (+ fence_pad 1 ms) never count
 *        (pa_rst_fence / pa_norec); STATS reads within st_hold (250 ms) of the RST and the first one after it only set a
 *        new baseline (a STATS packet sampled before the reset cannot show a "rise");
 *      - while rate-limited (< 1 s after the last RST) a trigger is DROPPED, not kept: fresh K events are needed after;
 *      - any mode change (shadow <-> authority <-> off) clears every latch: a lane-dead sign seen in shadow cannot fire
 *        OFF + RST at the operator's return to authority;
 *      - at most rst_cap_n (3) FAB_RSTs within rst_cap_win (60 s), authority and shadow together; the next trigger gives
 *        up for the rest of the run (fab_rst_giveup, PA_ACT_GIVEUP once: the glue logs it loudly); OFF still works.
 *    STATS poll: pa_stats_poll reads the plugin's STATS words only while PDCCH is in a mask, every period, and
 *    uses them only when the export says it copied them (returns 1); PDCCH off -> the next read is a new baseline.
 *  - Histograms: P12 wait, MAC if_mutex wait inside P12's delivery, group taken - T(n), P12 done - T(n).
 * */

#ifndef UE_PDCCH_AUTH_H
#define UE_PDCCH_AUTH_H
#include <stdint.h>
#include "ue_fab.h"
#include "ue_fab_jobs.h"

#define UE_FAB_V_SYMBOL 103 /* PDCCH job verdict: an occasion's last CORESET symbol is > 2 (cbrd would answer zeros) */

typedef struct {
  int d_dci_us;      /* 650: D_dci = T(n) + this */
  int d_s2_us;       /* 450: a late-sent job's group is waited for at least until send + this */
  int l_pc_us;       /* 700: no PDCCH job after T(n) + this */
  int legacy_us;     /* 400: T(n) unknown -> P12 entry + this */
  int w_max_us;      /* 900: the longest legitimate P12 wait from its entry */
  int wall_pad_us;   /* 200 */
  int wd_k, wd_win_us;   /* 4 events / 1 s */
  int rst_min_us;    /* 1 s: shadow re-arm rate limit */
  int fence_pad_us;  /* 1000: no_rec of slots registered before FAB_RST + this never count */
  int st_hold_us;    /* 250000: STATS reads within this time after a FAB_RST only set a new baseline (2.5 STATS periods) */
  int rst_cap_n, rst_cap_win_us; /* 3 / 60 s: more FAB_RSTs than that -> give up for the run (fab_rst_giveup) */
} pa_cfg_t;
void pa_cfg_default(pa_cfg_t *c);

/* P12 outcome per slot (authority) */
enum { PA_DELIVER = 0,    /* the board's DCIs went to the MAC */
       PA_FB_UNSENT,      /* no job went out: OAI, no event */
       PA_FB_MISSING,     /* no group by the deadline: OAI, event */
       PA_FB_FLAGGED,     /* the group is flagged: OAI, event */
       PA_NOUT };
/* watchdog events */
enum { PA_EV_MISSING = 0, PA_EV_FLAGGED, PA_EV_NOREC, PA_EV_LANEDEAD, PA_NEV };
/* actions pa_boundary asks the glue for */
enum { PA_ACT_OFF = 1,    /* PDCCH authority -> shadow at this boundary (core: ue_fab_stage_off) */
       PA_ACT_RST = 2,    /* one FAB_RST PDCCH (bit 1) */
       PA_ACT_GIVEUP = 4 }; /* the FAB_RST cap was reached now: no more re-arms in this run (log it loudly) */
enum { PA_H_WAIT = 0, PA_H_IFM, PA_H_GRP_T, PA_H_P12_T, PA_NH };

typedef struct {
  uint32_t out[PA_NOUT], unsent[4], ev[PA_NEV], auto_off, fab_rst, rst_cause[PA_NEV], wall_tmo, lane_dead_reads, audit_runs,
      audit_skipped, symbol_rej, host_late;
  /* re-arm bounds and the STATS poll */
  uint32_t rst_giveup, rate_drop, norec_fenced, stats_reads, stats_none, stats_hold;
  /* P12 entries whose job went out after T(n) (slots read in the RE-only state: before tick lock, SSB, catch-up), and
    of those the groups taken after T(n) + D_dci (only the d_s2_us term let them in) */
  uint32_t s2_slots, s2_late;
  /* (appended; printed only with hold on): authority episodes held (no OFF), of them FAB_RSTs for a lane-dead sign */
  uint32_t hold_ep, hold_rst;
} pa_cnt_t;

typedef struct pa pa_t;
pa_t *pa_new(const pa_cfg_t *c);
void pa_free(pa_t *p);
const pa_cfg_t *pa_cfg(const pa_t *p);

/* host-late rule before the send: 1 = send, 0 = too late (T(n) + L_pc passed); T_us 0 = unknown -> 1 */
int pa_may_send(pa_t *p, int64_t T_us, int64_t now_us);
/* symbol rule on a compiled PDCCH job (job words, sw/ue_pdcch_job.h): 0 = fine, UE_FAB_V_SYMBOL = an occasion of a
  non-rejected search space ends after symbol 2 */
int pa_symbol_rule(pa_t *p, const ue_fab_job_t *j);
int pa_symbol_rule_words(const uint32_t *w, int n);
/* the P12 deadline (host monotonic us) incl. The wall backstop; early = slot started on its tick  */
int64_t pa_deadline(const pa_t *p, int64_t T_us, int64_t t_send_us, int early, int64_t entry_us);
/* is a taken group usable? PA_DELIVER or PA_FB_FLAGGED */
int pa_group_check(const ue_fab_dci_slot_t *d);
/* record a P12 outcome: counters, histograms, watchdog events. unsent_cause = PC_US_* for PA_FB_UNSENT.
   T_us / t_grp_us 0 = unknown; wait_us = P12 wait; wall_tmo = the wait ended by the backstop */
void pa_p12(pa_t *p, int outcome, int unsent_cause, int64_t T_us, int64_t t_grp_us, int64_t wait_us, int wall_tmo, int64_t now_us);
/* counts pc_s2_slots and, when the group was taken after T(n) + D_dci (t_grp_us 0 = none), pc_s2_late. How often the
  relaxed deadline is used, in the STATS / END line. */
void pa_s2(pa_t *p, int s2, int64_t T_us, int64_t t_grp_us);
/* the MAC's if_mutex wait inside P12's delivery */
void pa_ifm(pa_t *p, int64_t wait_ns);
/* a watchdog event from outside (PA_EV_NOREC from the comparator in shadow) */
void pa_event(pa_t *p, int ev, int64_t now_us);
void pa_norec(pa_t *p, int n_new, int n_old, int64_t now_us);
int64_t pa_rst_fence(pa_t *p);
/* the PA_EV_* that caused the last PA_ACT_OFF (MISSING / FLAGGED / LANEDEAD), for the core's auto_off cause */
int pa_off_cause(pa_t *p);
/* the board's STATS words (U9_ST_WORDS = 64): lane 1 (PDCCH) words 22-27 (fwd, off, dead drops, fmt, seg, wd aborts);
   a rise of the dead-drop or watchdog-abort counter = lane dead (event PA_EV_LANEDEAD). Returns 1 on a lane-dead sign. */
int pa_stats(pa_t *p, const uint32_t w[64], int64_t now_us);
/* words = the plugin's ue_fab_tp_stats_words (1 = copied the latest STATS, 0 = none yet); called only while pdcch_on
  (PDCCH in authority or shadow), at most every period_ms (UE_FAB_STATS_MS; <= 0 = STATS off: never read). Returns
  1 on a lane-dead sign. */
int pa_stats_poll(pa_t *p, int (*words)(uint32_t w[64]), int pdcch_on, int period_ms, int64_t now_us);
/* slot boundary: pdcch_auth / pdcch_shadow = the PDCCH bit's current mode; returns PA_ACT_* bits */
int pa_boundary(pa_t *p, int pdcch_auth, int pdcch_shadow, int64_t now_us);
/* hold on = an authority episode (K events, or a lane-dead sign) never returns PA_ACT_OFF: it is counted (hold_ep),
  the trigger restarts (fresh K events for the next one), and only a lane-dead sign from the board's STATS
  (fabric-side evidence) gets a FAB_RST (rst_min_us apart, the 3 / 60 s cap as before). Missing / flagged records
  alone (host or transport timing) never reset the lane. */
void pa_set_hold(pa_t *p, int on);
void pa_audit(pa_t *p, int ran);
void pa_get_counters(pa_t *p, pa_cnt_t *o);
int64_t pa_hist_q(pa_t *p, int which, double q);
int pa_summary(pa_t *p, char *out, int n);
#endif
