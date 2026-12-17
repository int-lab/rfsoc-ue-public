/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab.c: The glue between OAI's UE and the fabric: reads the switches (environment), builds and sends the
 *   jobs, delivers the results to OAI's MAC.
 */
/* ue_fab.c -- the glue between OAI's UE and the fabric stages. Owns: the UE_FAB gate, the cell context
 * of the job compilers, the record core (ue_fab.h) with OAI's own calls as its ops, the completion thread, and the
 * transport looked up in the radio plugin (plugin 2.0: ue_fab_tp_open).
 * Gate: environment UE_FAB / UE_FAB_SHADOW. Unset or 0: nothing is looked up, no thread is started and every hook
 * returns 0 at once (ue_fab_mode() == 0). SIGUSR1 re-reads both at the next slot boundary. Run-time knobs
 *   UE_FAB_CPU          completion thread CPU (default: no pinning); it asks for SCHED_FIFO 40
 *   UE_FAB_SPIN         1 = the completion thread busy-polls (no usleep between polls; one core at 100 %)
 *   UE_FAB_TB_US        PDSCH record deadline after P7 in authority (default 1500)
 *   UE_FAB_SH_WAIT_US   shadow: how long a TB waits for the second result (board / OAI) before it is classed (5000)
 *   UE_FAB_SH_LOG       file: one line per shadow TB (class, acks, iterations, times); unset = no file
 *   UE_FAB_SH_MLOG      file: one "SHM" line per shadow CSI occasion (CSI-RS resource or CSI-IM): class, differing
 *                       fields, the board's values (record -> finisher) and OAI's; unset = no file
 *   UE_FAB_STATS_S      period of the "[ue_fab] STATS" line (default 10 s; 0 = off); "[ue_fab] END" at exit
 *   UE_FAB_CTL          file with two numbers "<UE_FAB> <UE_FAB_SHADOW>": on SIGUSR1 the masks are read from it (the
 *                       process's own environment cannot change after start); unset = SIGUSR1 re-reads the environment.
 *                       The gate must be open at start (UE_FAB or UE_FAB_SHADOW != 0) for SIGUSR1 to do anything.
 *   UE_FAB_WD_HOLD       1 = every watchdog is COUNT-ONLY: the stage watchdogs (core: held episodes, the stage stays
 *                       in authority), the PDCCH lane logic (no OFF; FAB_RST only on the board's lane-dead sign), the
 *                       EARLY watchdog (EARLY stays on) and C6's K_c6 rule (stays armed). Per-slot consequences
 *                       unchanged (NACK / fallback / DTX). One log line per held episode (at most 1 / s), STATS "
 *                       wd_hold=1 early_hold=" (+ core / pa / c6 hold fields). SIGUSR1 / UE_FAB_CTL masks still
 *                       apply.
 *   UE_FAB_MEAS_US       MEAS authority: the record deadline D_meas after the job is sent (default 400). A CSI occasion without a usable board result by
 *                       then is measured by OAI (per-occasion fallback, counted by cause) UE_FAB_MEAS_GRACE_US  P9 in
 *                       OAI's DL actor waits for the board's result until D_meas + this (default 150: the completion
 *                       thread's poll period + the finisher), then gives up (fallback "wait")
 *   0 = none: the board's result still goes to the MAC, OAI measures too and the two are compared (shm_*); OAI's own
 *                       report of the occasion is suppressed
 *   UE_FAB_REGS         1 (default) = the glue writes the board switches: STREAM2 (RE_HOST_EN 1, RING_EN when a board
 *                       stage is on) and FAB_EN (PDSCH / PDCCH / MEAS when on in shadow or authority, UL_SRC + PRACH_SRC
 *                       only in UL authority), again whenever the masks change; at exit FAB_EN 0 and RING_EN 0.
 *                       0 = never write them (somebody else sets the board)
 *   UE_FAB_FABSRC        1 (default) = the glue also writes UL_SRC / PRACH_SRC (ue_ulsrc / ue_prtx modes, AXI-Lite)
 *                       through ue_radiod's FABSRC on the plugin's 1G control link: 1 / 1 when UL is in authority, 0
 *                       / 0 otherwise. FAB_EN's UL lane and P10's UL authority follow only after the daemon
 *                       acknowledged FABSRC 1 / 1; until then OAI keeps the UL (counted ul_noauth). 0 = never
 *                       (somebody else, e.g. board_session.py --ul-src)
 *   UE_FAB_XU_WORDS      size of ue_prach_xu_ctl's window in 32-bit words. The PRACH / SRS tables are built with
 *                       OAI's own code once the cell is known and loaded by the "rfsoc_fabctl" thread (MEMW, then a
 *                       full MEMR read-back; the thread starts only once UL is in UE_FAB or UE_FAB_SHADOW); a PRACH
 *                       whose X_u row is not loaded, or an SRS whose table is not loaded yet, keeps its slot in OAI
 *                       (counted ul_tab / ul_srs_tab) (uplink comparison) FABSRC is 2 / 2 while UL is in SHADOW (the fabric
 *                       composes every UL slot and reports a CRC per symbol, the host's samples are sent; the UL lane
 *                       is open) and 3 / 3 in AUTHORITY (merge: a slot the fabric does not make - P10's per-slot
 *                       fallback - passes from the host). A bitstream whose U9STATE says ul_src_max=1 gets 1 / 1 in
 *                       authority and no UL shadow. In shadow the plugin hands every RE_UL symbol it sends to
 *                       ue_fab's comparator (CRC per symbol) and P10 adds the PRACH bins' CRC; the classes are in the
 *                       STATS line (ulcrc_*) and ULDIFF lines in the MEAS log */
/* run-time knobs
 *   UE_FAB_SH_PLOG      file: one "SHP" line per compared PDCCH slot that is not eq (with the SHPB / SHPO lists of both
 *                       sides); unset = no file. UE_FAB_SH_PLOG_ALL=1: eq slots too. In
 *   the STATS line, pca_oai_only = DCIs that only OAI found while the board's list was used
 *   UE_FAB_D_DCI_US     P12 deadline D_dci after T(n) (650); UE_FAB_D_S2_US a late-sent job's group is waited for until
 *                       at least send + this (450); UE_FAB_L_PC_US no PDCCH job after T(n) + this (700). T(n) = the
 *                       plugin's slot start through its clock model (ue_fab_tp_slot_T); unknown -> P12 entry + 400 us
 *   UE_FAB_STATS_MS     board STATS period while PDCCH is on (100 ms; 0 = STATS never switched on / read): lane 1 dead /
 *                       watchdog-aborted -> re-arm. STATS goes on when PDCCH first enters a mask (also by SIGUSR1)
 * Rules (src/ue_pdcch_cmp.h, src/ue_pdcch_auth.h): symbol rule (occasion symbol > 2 -> verdict 103), host-late rule,
 * per-slot fallback (unsent / missing / flagged), PDCCH watchdog (4 events in 1 s -> shadow + ONE FAB_RST PDCCH;
 * shadow: 4 comparator no_rec in 1 s or the lane-dead sign -> FAB_RST PDCCH at most once per second; no latch kept
 * while rate-limited, slots in flight across a FAB_RST never count, at most 3 FAB_RSTs in 60 s then GIVE-UP for the
 * run. */
/* EARLY = UE_FAB bit 16; in
 * UE_FAB_SHADOW it is ignored with a warning. Needs the plugin's early module (ue_fab_tp_e_*,
 * radio_plugin/rfsoc_ue_early.h); without it EARLY is refused at start. Run-time knobs
 *   UE_FAB_TL_US        TICKLEAD while EARLY is on (250 us; the plugin writes it in samples at the running rate)
 *   UE_FAB_D_TB_US      EARLY on: the PDSCH record deadline D_tb = T(n) + this (2000) instead of P7 + UE_FAB_TB_US
 *   UE_FAB_MEAS_T_US EARLY on: D_meas = max(job + UE_FAB_MEAS_US, T(n) + this) Per slot (UE_thread, ue_fab_slot
 * before the read): a slot is early only with EARLY on, no SSB (OAI's get_ssb_index_in_symbol), no PRS occasion, no
 * neighbour-cell task, and the plugin's own conditions (RE-only state, hint, clock valid, tick lock, no late SLIP). EARLY
 * watchdog: 4 events (tick lost / mismatch / clock stall) in 1 s -> EARLY off at the boundary (TICKLEAD 0) until SIGUSR1. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "PHY/defs_nr_UE.h"
#include "PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "SCHED_NR_UE/defs.h"
#include "executables/nr-uesoftmodem.h"
#include "common/utils/LOG/log.h"
#include "executables/ue_fab_hooks.h"
#include "executables/ue_fab_stack.h"
#include "radio/COMMON/common_lib.h" /* openair0_cfg_g: the RX gain term of the RSRP dBm (csi_rx.c:240) */
#include "ue_fab_jobs.h"
#include "ue_fab.h"
#include "ue_fack_host.h" /* F-ACK host helpers (defined in ue_fab.c's unit) */
#include "ue_b6d.h"       /* the rx2tx split's records + UCI pass rules (defined in ue_fab.c's unit) */
#include "ue_pdcch_cmp.h"  /* the PDCCH shadow comparator */
#include "ue_pdcch_auth.h" /* rules for using the DCI records */
#include "ue_c6.h"         /* the C6 controller */
#include "executables/ue_re.h" /* ue_re_set_frame */
#include "LAYER2/NR_MAC_UE/mac_proto.h" /* get_mac_inst */
#include "LAYER2/NR_MAC_COMMON/nr_mac_common.h" /* csi_period_offset */
#include "fph_core.h"      /* the F-PUSCH host core */
#include <limits.h>
#include <math.h>
#include "LAYER2/nr_rlc/nr_rlc_oai_api.h" /* nr_mac_rlc_status_ind (the staging plan's lc_base) */
#include "fph_derive.h"    /* the board tables from OAI's live config (shadow MAC) + the arm-time self-test */
#include "fph_tab.h"       /* the host rows of ue_ulgrant's table + the FPTAB lines (P10 host half) */
#include "fph_drv.h"       /* the F-PUSCH switch-on path (epoch, arm / disarm, c1-c3, resends, staging) */
#include <sys/prctl.h>     /* PR_SET_TIMERSLACK */
#include "ue_fab_cw.h"     /* the event-driven completion waiter (UE_FAB_COMPLETION=event) */
#include "ue_fab_g20h.h"   /* lock-free us histograms (slot CPU timer, waiter lateness) */
#include "executables/ue_fab_pbcha.h" /* PBCH off the slot thread (UE_FAB_PBCH_ASYNC=1) */
#include "executables/ue_fab_ulpath.h" /* UE_FAB_ULPATH */
#include "executables/ue_fab_tblog.h" /* UE_FAB_TBLOG (the per-TB DL result ring log) */
#define RL_WITH_OAI_TYPES 1
#include "ue_fab_reclog.h"  /* UE_FAB_DL_RECLOG (DCI record + OAI's PDSCH PDU per DL DCI slot) */
#include "r5c_dlcfg.h"      /* the R5's DL configuration */
#include "executables/r5c_dlcfg_a53.h"  /* its filler from OAI's MAC */

/* (b) UE_FAB_COMPLETION=event: the completion thread sleeps on a futex until the core says a queue head is finishable
 *     (ue_fab_set_notify: record / last payload byte / OAI shadow result / not-sent job / resync), a new head's
 *     deadline, the glue's periodic work (STATS line) or UE_FAB_COMP_CAP_US (default 2000) passes. UE_FAB_SPIN=1
 *     keeps its meaning (busy poll) and wins over event. Counters + the timeout lateness in STATS (event only).
 * (a) UE_FAB_SLOT_CPU=1: UE_thread's per-slot CPU timer (ue_fab_hooks.h). */
static int g_comp_ev;               /* 1 = UE_FAB_COMPLETION=event */
static int g_comp_cap_us = 2000;    /* the waiter's longest sleep */
static ue_fab_cw_t g_cw;
static g20h_t g_cw_late;            /* a timeout wake-up's lateness (wake - due, us): the deadline NACK's extra delay */
static g20h_t g_cw_busy;            /* on-CPU us of one completion pass (the thread's CLOCK_THREAD_CPUTIME_ID), event mode */
static g20h_snap_t g_cw_late_prev, g_cw_busy_prev;
int ue_fab_ct_on;                   /* UE_FAB_SLOT_CPU=1 */
/* UE_FAB_SLOT_CLS=1 state (the rest below the EC_* enum) */
enum { SC_SSB = 0, SC_SSBCSI, SC_CSI, SC_K1, SC_K2, SC_K3, SC_K4, SC_DL, SC_UL, SC_N };
static const char *const g_sc_name[SC_N] = {"ssb", "ssbcsi", "csi", "k1", "k2", "k3", "k4", "dl", "ul"};
static int g_sc_on;
static struct {
  _Atomic uint64_t n, rd_hl, pc_n, pc_hl, p7_n, p7_late, cpu_n;
  _Atomic int64_t pc_sum, pc_max, p7_sum, p7_max, cpu_sum, cpu_max;
} g_sc[SC_N];
static __thread int t_sc_cls = SC_UL;
static inline void sc_max(_Atomic int64_t *m, int64_t v) { if (v > atomic_load_explicit(m, memory_order_relaxed)) atomic_store_explicit(m, v, memory_order_relaxed); }
static inline void sc_add(_Atomic uint64_t *c) { atomic_fetch_add_explicit(c, 1, memory_order_relaxed); }
static g20h_t g_ct_h[UE_FAB_CT_N + 2]; /* segments, then total CPU, then wall */
static g20h_snap_t g_ct_prev[UE_FAB_CT_N + 2];
static const char *const g_ct_name[UE_FAB_CT_N + 2] = {"other", "mac", "glue", "pbch", "pdcch", "read", "cpu", "wall"};
static __thread int t_ct_act, t_ct_seg;
static __thread int64_t t_ct_last, t_ct_t0, t_ct_w0, t_ct_acc[UE_FAB_CT_N];
static int64_t g_ct_print_us; /* the gate-closed line's next time (UE_thread only) */
/* UE_FAB_SLOT_CPU=2 splits the glue segment by hook: the glue-segment CPU spent inside ue_fab_slot / ue_fab_pre / P12
  (without the MAC's DCI delivery) / P7 / ue_fab_p12a / ue_fab_p13c, and the rest (ue_re_slot, the K1/K2 split, the timer's own marks). Each
  hook flushes the segment clock at entry and exit (2 extra CLOCK_THREAD_CPUTIME_ID reads per hook, only with 2); "
  | gsub" in STATS / END (per slot, us, the same histogram fields as slotcpu). */
enum { GS_SLOT = 0, GS_PRE, GS_P12, GS_P7, GS_P12A, GS_P13C, GS_REST, GS_N };
static const char *const g_gs_name[GS_N] = {"slot", "pre", "p12", "p7", "p12a", "p13c", "rest"};
static g20h_t g_gs_h[GS_N];
static g20h_snap_t g_gs_prev[GS_N];
static __thread int64_t t_gs_acc[GS_N];
static inline int64_t thr_cpu_ns(void)
{
  struct timespec t;
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
  return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}
static inline int64_t mono_ns(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}
void ue_fab_ct_begin(void)
{
  t_ct_act = 1;
  t_ct_seg = UE_FAB_CT_OTHER;
  memset(t_ct_acc, 0, sizeof t_ct_acc);
  memset(t_gs_acc, 0, sizeof t_gs_acc);
  t_ct_w0 = mono_ns();
  t_ct_t0 = t_ct_last = thr_cpu_ns();
}
int ue_fab_ct_sw(int seg)
{
  if (!t_ct_act) /* not UE_thread's slot body (or the timer is off): no clock read */
    return UE_FAB_CT_OTHER;
  const int64_t t = thr_cpu_ns();
  t_ct_acc[t_ct_seg] += t - t_ct_last;
  t_ct_last = t;
  const int p = t_ct_seg;
  t_ct_seg = seg >= 0 && seg < UE_FAB_CT_N ? seg : UE_FAB_CT_OTHER;
  return p;
}
/* a hook's glue-segment CPU (UE_FAB_SLOT_CPU=2, UE_thread's slot body only). gs_in returns the glue accumulator after
  a flush (-1: off); gs_out adds what the glue segment gained since then to sub-segment i */
static __thread int t_gs_prev; /* the segment a hook was called in (hooks do not nest) */
static inline int64_t gs_in(void)
{
  if (ue_fab_ct_on != 2 || !t_ct_act)
    return -1;
  t_gs_prev = ue_fab_ct_sw(UE_FAB_CT_GLUE);
  return t_ct_acc[UE_FAB_CT_GLUE];
}
static inline void gs_out(int i, int64_t a0)
{
  if (a0 < 0 || !t_ct_act)
    return;
  ue_fab_ct_sw(t_gs_prev); /* flushes the hook's last glue stretch, back to the caller's segment */
  t_gs_acc[i] += t_ct_acc[UE_FAB_CT_GLUE] - a0;
}
static int ct_fmt(char *b, int n, int cum); /* below (STATS / END) */
void ue_fab_ct_end(void)
{
  if (!t_ct_act)
    return;
  const int64_t t = thr_cpu_ns();
  t_ct_acc[t_ct_seg] += t - t_ct_last;
  const int64_t w = mono_ns() - t_ct_w0;
  t_ct_act = 0;
  for (int i = 0; i < UE_FAB_CT_N; i++)
    g20h_add(&g_ct_h[i], (t_ct_acc[i] + 500) / 1000);
  if (ue_fab_ct_on == 2) { /* the glue segment by hook; rest = glue - the hooks */
    int64_t sum = 0;
    for (int i = 0; i < GS_REST; i++) {
      g20h_add(&g_gs_h[i], (t_gs_acc[i] + 500) / 1000);
      sum += t_gs_acc[i];
    }
    g20h_add(&g_gs_h[GS_REST], (t_ct_acc[UE_FAB_CT_GLUE] - sum + 500) / 1000);
  }
  g20h_add(&g_ct_h[UE_FAB_CT_N], (t - t_ct_t0 + 500) / 1000);
  if (g_sc_on) { /* the slot's CPU by its class */
    const int c = t_sc_cls >= 0 && t_sc_cls < SC_N ? t_sc_cls : SC_UL;
    const int64_t us = (t - t_ct_t0 + 500) / 1000;
    sc_add(&g_sc[c].cpu_n);
    atomic_fetch_add_explicit(&g_sc[c].cpu_sum, us, memory_order_relaxed);
    sc_max(&g_sc[c].cpu_max, us);
  }
  g20h_add(&g_ct_h[UE_FAB_CT_N + 1], (w + 500) / 1000);
  /* the UE_FAB gate closed (no completion thread, no STATS line): UE_thread prints the window itself, after the slot */
  if (!ue_fab_m()) {
    const int64_t now = mono_ns() / 1000; /* wall time (the thread's CPU clock runs slower than the 10-s period) */
    if (!g_ct_print_us)
      g_ct_print_us = now + 10000000;
    else if (now >= g_ct_print_us) {
      char b[1024];
      ct_fmt(b, sizeof b, 0);
      printf("[ue_fab] SLOTCPU%s\n", b);
      fflush(stdout);
      g_ct_print_us = now + 10000000;
    }
  }
}
/* " | slotcpu win|cum <seg>=n/mean/p50/p99/p999/max/ovf ..." (window: since the last call with cum 0) */
static int ct_fmt(char *b, int n, int cum)
{
  int k = snprintf(b, n, " | slotcpu %s", cum ? "cum" : "win");
  for (int i = UE_FAB_CT_N; i < UE_FAB_CT_N + 2; i++) {
    g20h_snap_t s, d;
    g20h_snap(&g_ct_h[i], &s);
    if (cum)
      k += g20h_fmt(b + k, n - k, g_ct_name[i], &s, atomic_load(&g_ct_h[i].max_us));
    else {
      g20h_diff(&s, &g_ct_prev[i], &d);
      k += g20h_fmt(b + k, n - k, g_ct_name[i], &d, atomic_exchange(&g_ct_h[i].wmax_us, 0));
      g_ct_prev[i] = s;
    }
  }
  for (int i = 0; i < UE_FAB_CT_N && k < n; i++) {
    g20h_snap_t s, d;
    g20h_snap(&g_ct_h[i], &s);
    if (cum)
      k += g20h_fmt(b + k, n - k, g_ct_name[i], &s, atomic_load(&g_ct_h[i].max_us));
    else {
      g20h_diff(&s, &g_ct_prev[i], &d);
      k += g20h_fmt(b + k, n - k, g_ct_name[i], &d, atomic_exchange(&g_ct_h[i].wmax_us, 0));
      g_ct_prev[i] = s;
    }
  }
  if (ue_fab_ct_on == 2 && k < n - 400) {
    k += snprintf(b + k, n - k, " | gsub %s", cum ? "cum" : "win");
    for (int i = 0; i < GS_N && k < n; i++) {
      g20h_snap_t s, d;
      g20h_snap(&g_gs_h[i], &s);
      if (cum)
        k += g20h_fmt(b + k, n - k, g_gs_name[i], &s, atomic_load(&g_gs_h[i].max_us));
      else {
        g20h_diff(&s, &g_gs_prev[i], &d);
        k += g20h_fmt(b + k, n - k, g_gs_name[i], &d, atomic_exchange(&g_gs_h[i].wmax_us, 0));
        g_gs_prev[i] = s;
      }
    }
  }
  return k;
}
/* the event waiter's counters for the STATS / END line */
static int cw_fmt(char *b, int n, int cum)
{
  int k = snprintf(b, n, " | comp event cap_us=%d kicks=%llu kick_sys=%llu due_skip=%llu waits=%llu w_ev=%llu w_to=%llu w_again=%llu w_intr=%llu guard=%llu",
                   g_comp_cap_us, (unsigned long long)atomic_load(&g_cw.kicks), (unsigned long long)atomic_load(&g_cw.kick_sys),
                   (unsigned long long)atomic_load(&g_cw.due_skip), (unsigned long long)atomic_load(&g_cw.waits),
                   (unsigned long long)atomic_load(&g_cw.w_event), (unsigned long long)atomic_load(&g_cw.w_timeout),
                   (unsigned long long)atomic_load(&g_cw.w_eagain), (unsigned long long)atomic_load(&g_cw.w_intr),
                   (unsigned long long)atomic_load(&g_cw.guard));
  g20h_t *h[2] = {&g_cw_late, &g_cw_busy};
  g20h_snap_t *pv[2] = {&g_cw_late_prev, &g_cw_busy_prev};
  const char *nm[2] = {"late_us", "pass_cpu_us"};
  for (int i = 0; i < 2; i++) {
    g20h_snap_t s, d;
    g20h_snap(h[i], &s);
    if (cum)
      k += g20h_fmt(b + k, n - k, nm[i], &s, atomic_load(&h[i]->max_us));
    else {
      g20h_diff(&s, pv[i], &d);
      k += g20h_fmt(b + k, n - k, nm[i], &d, atomic_exchange(&h[i]->wmax_us, 0));
      *pv[i] = s;
    }
  }
  return k;
}

/* ---------------------------------------------------------------- state */
static atomic_int g_mode = -1;           /* -1 = not read yet; else authority | shadow */
static int g_auth, g_shadow;
static volatile sig_atomic_t g_sigusr1;
static ue_fab_t *g_fab;
static ue_fab_cell_t g_cell;
static ue_fab_tp_t g_tp;
static PHY_VARS_NR_UE *g_ue;
static pthread_t g_thr;
/* the deep threads' stacks, mapped in fab_init (before the UE thread's first read), used at their start */
static fab_stack_t g_stk_comp, g_stk_ctl;
static atomic_int g_run;
static __thread int t_si_ind = -1;
static int g_ul_auth[2 * 1024 * 20 / 20]; /* P11: UL authority per (frame & 1, slot) */
/* the slot's PDCCH job went out (P12 waits for DCI records only then); written by ue_fab_pre, read by P12, both in
  UE_thread */
static int g_pc_sent[2 * 20];
static atomic_uint g_pdcch_unsent; /* P12 found no PDCCH job sent for the slot (e.g. refused before the board's grid) */
/* the comparator, the authority rules, per-slot PDCCH job facts (UE_thread writes in ue_fab_pre, reads in P12),
  the P12 wake-up (the record thread signals after every packet; CLOCK_MONOTONIC condvar, m12) */
static pc_t *g_pc;
static pa_t *g_pa;
static FILE *g_plog;
static int g_plog_all, g_pc_audit, g_stats_ms = 100;
static int g_st_cfg;                    /* STATS switched on (once PDCCH entered a mask) */
static int g_thr_gone = 1;              /* the completion thread is not running (never started / joined) */
static int g_pc_cause[2 * 20];          /* -1 sent, else PC_US_* */
static int64_t g_pc_tsend[2 * 20], g_pc_T[2 * 20];
static atomic_uint g_pc_us[4];          /* pdcch_unsent by cause: verdict incl. */
static pthread_mutex_t g_p12_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_p12_cv;
static int (*g_tp_slot_T)(int frame, int slot, int64_t *t_us);
static int (*g_tp_stats_words)(uint32_t w[64]);
static int (*g_tp_stats_cfg)(int period_ms, int once);
static __thread int t_audit;            /* ue_fab_p12a runs OAI's own decode for the comparator */
static __thread int t_p12;              /* inside P12's MAC delivery: the if_mutex wait goes to the histogram */
static __thread uint64_t t_zero0;       /* RE hook zero-fill count of this thread at P12 entry */
static __thread int t_pc_saved;
static __thread NR_UE_PDCCH_CONFIG t_pc_save;
/* the plugin's early module (dlsym; absent = no EARLY), knobs, per-slot facts, counters */
static int g_tl_us = 250, g_dtb_us = 2000, g_meas_t_us = 1000;
static int g_early_on, g_early_wdoff, g_early_req;                 /* UE_thread only */
static atomic_uint g_early_auto_off, g_txdl_miss, g_early_tl_fail;
/* UE_FAB_WD_HOLD and the EARLY watchdog episodes it held */
static atomic_uint g_early_hold;
static int wd_hold(void)
{
  static int v = -1;
  if (v < 0) {
    const char *x = getenv("UE_FAB_WD_HOLD");
    v = x && atoi(x) > 0;
  }
  return v;
}
static atomic_uint g_ncell_skip; /* neighbour measurement tasks not started in an early / caught-up slot */
static int64_t g_slot_Tus[2 * 20], g_p7_t[2 * 20];                 /* per slot: T(n) host us (0 unknown), P7 done */
static int g_prev_pci = -1;
static int (*g_e_decide)(int, int, int, int, int, int, int *);
static int (*g_e_slot)(int, int, int64_t *, int64_t *);
static int (*g_e_wait_cs)(int, int, int);
static int (*g_e_wait_slot)(int, int);
static int (*g_e_boundary)(int);
static void (*g_e_reset_wd)(void);
static int (*g_e_set_tl_us)(int);
static void (*g_e_resync)(void);
static void (*g_e_hist)(int, int64_t);
static int (*g_e_summary)(char *, int);
static int64_t (*g_e_b2host_us)(int64_t);
static __thread int64_t t_swp0;  /* OAI's own PDCCH decode started (ue_fab_p13e; ended in ue_fab_p12s: the sw_pdcch histogram) */
/* state shared with the hooks below (the C6 section is further down) */
static c6c_t *g_c6;
static atomic_int g_c6_on;                     /* the plugin module judges (any thread reads) */
static int g_c6_ssb, g_c6_state = -1, g_c6_obs, g_c6_obs_need = 400, g_c6_drill_ok, g_c6_cnt_slots;
static uint64_t g_c6_mask_an, g_c6_dirty_last;  /* the analytic SSB / PRS mask; dirty-event sum seen last */
static int g_c6_superset;
static atomic_ullong g_c6_trs;                 /* TRS slots seen in the PHY configuration (bit 20 (frame & 1) + slot) */
static atomic_int g_c6_resync, g_c6_rearm, g_c6_cfg = 1, g_c6_cfgc, g_c6_drill_n, g_c6_rb_req;
static int g_c6_mask_done;   /* a full 128-frame mask computation is published */
static long g_c6_race;
static uint64_t g_c6_vmask;  /* the virtual mask the shadow mode counts against (last given to the plugin) */
static pthread_t g_c6_thr;
static atomic_int g_c6_thr_run;
static pthread_mutex_t g_c6_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_c6_cv = PTHREAD_COND_INITIALIZER;
static void (*g_c6p_on)(int, int, uint64_t);
static int (*g_c6p_hostmask)(uint64_t), (*g_c6p_readback)(uint64_t, uint64_t, int64_t, int64_t), (*g_c6p_expect)(int, int);
static int (*g_c6p_newest)(uint64_t *), (*g_c6p_class)(int), (*g_c6p_take_cause)(void), (*g_c6p_summary)(char *, int);
static int (*g_c6p_s2)(void), (*g_c6p_re_have)(int, int, int), (*g_e_locked)(void), (*g_e_clk_valid)(void);
static uint64_t (*g_c6p_events)(void);
static int g_c6e;
static int g_c6_h2_off;
static void (*g_c6p_early)(int), (*g_c6p_gridmask)(uint64_t);
static int (*g_c6p_re_state)(void);
static uint64_t g_c6e_mssb, g_c6e_gm_last, g_c6e_csi; /* M_ssb (computed at once, 16 frames); the published grid-start mask; CSI hold */
static int g_c6e_mssb_done, g_c6e_mac_last = -1, g_c6e_csihold = 1, g_c6e_csihold_ms = 200, g_c6e_rcr_last = -1;
static long g_c6e_mssb_n;
static int64_t g_c6e_csi_t0;
static atomic_int g_c6e_recalc, g_c6e_ncfg, g_c6e_csi_ok, g_c6e_csi_new_f;
static _Atomic uint64_t g_c6e_csi_new;
static long g_c6e_csi_holds, g_c6e_csi_rel_ok, g_c6e_csi_rel_cap;
/* PBCH / CFO / SSB RSRP per STATS window */
static pthread_mutex_t g_pb_mu = PTHREAD_MUTEX_INITIALIZER;
static struct {
  uint64_t occ, ok, fail, occ_w, ok_w, fail_w;
  double fo_last, fo_min, fo_max;
  int nr, rsrp[512];
} g_pb;
/* the UE_thread iteration, time-stamped max per STATS window */
static int64_t g_it_prev, g_it_max, g_it_wall_ms;
static int g_it_frame, g_it_slot;
static inline void c6cls(int c)
{
  if (g_c6p_class && g_c6)
    g_c6p_class(c);
}
static inline int c6cls0(int c) /* c6cls, then "OAI runs" (0) */
{
  c6cls(c);
  return 0;
}
/* REs of (frame, slot) reach the host? 1 yes (also: C6 not armed), 0 no, 2 maybe */
static inline int c6x(int frame, int slot) { return atomic_load(&g_c6_on) && g_c6p_expect ? g_c6p_expect(frame, slot) : 1; }
/* a MAYBE slot is used only if every needed symbol is complete NOW */
static inline int c6_have(int frame, int slot, int l_last) { return g_c6p_re_have && g_c6p_re_have(frame, slot, l_last); }
static void c6_init(void);
static int c6_stats(char *b, int n);
static void p13b_flags(PHY_VARS_NR_UE *ue, int frame, int slot, int *ssb, int *prs, int *ncell);
/* plugin2/rfsoc_ue_early_abi.h EW_CLS_* / EW_H_* */
enum { EC_NONE = -1, EC_S2 = 0, EC_EARLY = 1, EC_CATCHUP = 2 };
/* (1) UE_FAB_SLOT_CLS=1: per slot class, UE_thread's lateness against the board deadlines - the class of a DL slot: SSB (OAI's
 *     own SSB rule, p13b_flags), SSB + CSI (CSI-RS / CSI-IM PDUs in the slot), CSI, the 1st..4th DL slot after the last SSB slot
 *     (k1..k4), other DL; UL = a slot without UE_dl_preprocessing's DL branch. Per class: slots, catch-up reads (EC_CATCHUP:
 *     the host reached the read after the tick), PDCCH jobs sent / host-late (unsent), send - T(n) mean / max, PDSCH jobs (P7)
 *     sent, send - T(n) mean / max, sent after T + 1300 us (the board's D_job), and (with UE_FAB_SLOT_CPU=1) the slot's CPU.
 *     Cumulative, one " | slotcls" field group in STATS / END. Off: nothing is computed.
 * (2) UE_FAB_PBCH_ASYNC=1: the SSB slot's PBCH on a helper thread while C6 is armed (ue_fab_pbcha.h); UE_FAB_PBCH_PRIO (SCHED_FIFO,
 *     default 30 = below the completion thread's 40), UE_FAB_PBCH_CPU (affinity, default: inherited), UE_FAB_PBCH_WAIT_SLOT (10),
 *     UE_FAB_PBCH_WAIT_US (3000). " | pbcha" field group in STATS / END. Off: ue_fab_pbch() = pbch_processing(). */
static int g_sc_last_ssb = -1000000; /* UE_thread: the last SSB slot's absolute index (frame * 20 + slot, unwrapped) */
static int g_sc_abs_prev = -1, g_sc_wrap;
static int sc_classify(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, const nr_phy_data_t *pd, int rd)
{
  const int spf = ue->frame_parms.slots_per_frame;
  int a = (proc->frame_rx & 1023) * spf + proc->nr_slot_rx;
  if (g_sc_abs_prev >= 0 && a < g_sc_abs_prev) g_sc_wrap += 1024 * spf; /* SFN wrap */
  g_sc_abs_prev = a;
  a += g_sc_wrap;
  int ssb = 0, prs = 0, nc = 0;
  p13b_flags(ue, proc->frame_rx, proc->nr_slot_rx, &ssb, &prs, &nc);
  int csi = pd->csiim_vars.active == 1;
  for (int res = 0; res < MAX_CSI_RES_SLOT; res++)
    csi |= pd->csirs_vars[res].active == 1;
  int c;
  if (ssb) {
    c = csi ? SC_SSBCSI : SC_SSB;
    g_sc_last_ssb = a;
  } else if (csi)
    c = SC_CSI;
  else {
    const int k = a - g_sc_last_ssb;
    c = k >= 1 && k <= 4 ? SC_K1 + k - 1 : SC_DL;
  }
  sc_add(&g_sc[c].n);
  if (rd == EC_CATCHUP) sc_add(&g_sc[c].rd_hl);
  return c;
}
static int sc_fmt(char *b, int n)
{
  int k = snprintf(b, n, " | slotcls");
  for (int c = 0; c < SC_N && k < n; c++) {
    const uint64_t pn = atomic_load(&g_sc[c].pc_n), qn = atomic_load(&g_sc[c].p7_n), cn = atomic_load(&g_sc[c].cpu_n);
    k += snprintf(b + k, n - k, " %s=n:%llu,rdhl:%llu,pc:%llu/hl%llu,pcT:%lld/%lld,p7:%llu,p7T:%lld/%lld,p7late:%llu,cpu:%lld/%lld", g_sc_name[c],
                  (unsigned long long)atomic_load(&g_sc[c].n), (unsigned long long)atomic_load(&g_sc[c].rd_hl), (unsigned long long)pn,
                  (unsigned long long)atomic_load(&g_sc[c].pc_hl), pn ? (long long)(atomic_load(&g_sc[c].pc_sum) / (int64_t)pn) : 0LL,
                  pn ? (long long)atomic_load(&g_sc[c].pc_max) : 0LL, (unsigned long long)qn,
                  qn ? (long long)(atomic_load(&g_sc[c].p7_sum) / (int64_t)qn) : 0LL, qn ? (long long)atomic_load(&g_sc[c].p7_max) : 0LL,
                  (unsigned long long)atomic_load(&g_sc[c].p7_late), cn ? (long long)(atomic_load(&g_sc[c].cpu_sum) / (int64_t)cn) : 0LL,
                  cn ? (long long)atomic_load(&g_sc[c].cpu_max) : 0LL);
  }
  return k < n ? k : n - 1;
}
/* (2) PBCH helper */
int ue_split_mode(void); /* executables/ue_split.c */
static int g_pbcha_on, g_pbcha_prio = 30, g_pbcha_cpu = -1, g_pbcha_started;
static pbcha_t g_pbcha;
static PHY_VARS_NR_UE *g_pbcha_ue;
static nr_phy_data_t *g_pbcha_pd; /* the helper's scratch phy_data: pbch_processing's nr_ue_dlsch_init lands here, not in the slot's */
static int pbcha_run(void *ctx, const void *job)
{
  (void)ctx;
  UE_nr_rxtx_proc_t proc;
  memcpy(&proc, job, sizeof proc);
  if (ue_re_set_frame)
    ue_re_set_frame(proc.frame_rx); /* the RE reads of this thread: the SSB slot's frame */
  c6cls(C6C_SSB);                   /* the plugin's per-thread read class: pbch_processing's reads (PBCH, PRS) */
  return pbch_processing(g_pbcha_ue, &proc, g_pbcha_pd);
}
static void *pbcha_thread(void *arg)
{
  (void)arg;
  prctl(PR_SET_NAME, "ue_fab_pbch", 0, 0, 0);
  pbcha_worker(&g_pbcha, pbcha_run, NULL);
  return NULL;
}
static int pbcha_start(PHY_VARS_NR_UE *ue) /* UE_thread, first use; 0 = running */
{
  if (g_pbcha_started)
    return g_pbcha_started > 0 ? 0 : -1;
  g_pbcha_started = -1;
  _Static_assert(sizeof(UE_nr_rxtx_proc_t) <= PBCHA_JOB_MAX, "UE_nr_rxtx_proc_t > PBCHA_JOB_MAX");
  g_pbcha_ue = ue;
  if (!(g_pbcha_pd = calloc(1, sizeof *g_pbcha_pd))) {
    LOG_E(PHY, "[ue_fab] UE_FAB_PBCH_ASYNC: no memory: PBCH stays on UE_thread\n");
    return -1;
  }
  pthread_t th;
  pthread_attr_t at;
  pthread_attr_init(&at);
  pthread_attr_setstacksize(&at, 8u << 20); /* pbch_processing keeps ~0.5 MB of slot arrays on its stack at 100 MHz */
  int rt = 0;
  if (g_pbcha_prio > 0) {
    struct sched_param sp = {.sched_priority = g_pbcha_prio};
    pthread_attr_setinheritsched(&at, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&at, SCHED_FIFO);
    pthread_attr_setschedparam(&at, &sp);
    rt = 1;
  }
  int rc = pthread_create(&th, &at, pbcha_thread, NULL);
  if (rc && rt) { /* no RT rights: the default policy */
    pthread_attr_setinheritsched(&at, PTHREAD_INHERIT_SCHED);
    rc = pthread_create(&th, &at, pbcha_thread, NULL);
    rt = 0;
  }
  pthread_attr_destroy(&at);
  if (rc) {
    LOG_E(PHY, "[ue_fab] UE_FAB_PBCH_ASYNC: pthread_create %d: PBCH stays on UE_thread\n", rc);
    return -1;
  }
  pthread_detach(th);
  if (g_pbcha_cpu >= 0) {
    cpu_set_t cs;
    CPU_ZERO(&cs);
    CPU_SET(g_pbcha_cpu, &cs);
    if (pthread_setaffinity_np(th, sizeof cs, &cs))
      LOG_W(PHY, "[ue_fab] UE_FAB_PBCH_CPU=%d refused: affinity inherited\n", g_pbcha_cpu);
  }
  g_pbcha_started = 1;
  LOG_I(PHY, "[ue_fab] PBCH helper thread up (%s %d, cpu %d): SSB-slot PBCH off UE_thread while C6 is armed, result taken by DL "
             "slot %d (wait <= %d us)\n", rt ? "SCHED_FIFO" : "inherited", rt ? g_pbcha_prio : 0, g_pbcha_cpu, g_pbcha.wait_slot,
        g_pbcha.wait_tmo_us);
  return 0;
}
int ue_fab_pbch(void *uev, const void *procv, void *pdv)
{
  PHY_VARS_NR_UE *ue = uev;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_t *pd = pdv;
  if (!g_pbcha_on)
    return pbch_processing(ue, proc, pd);
  const int taken = g_pbcha_started > 0 ? pbcha_collect(&g_pbcha, proc->frame_rx, proc->nr_slot_rx) : INT_MAX;
  int ssb = 0, prs = 0, nc = 0, r;
  if (atomic_load(&g_c6_on))
    p13b_flags(ue, proc->frame_rx, proc->nr_slot_rx, &ssb, &prs, &nc);
  if ((ssb || prs) && ue_split_mode() == 0 && pbcha_start(ue) == 0 /* split UE: the MIB crosses the process link from UE_thread only */
      && pbcha_offer(&g_pbcha, proc->frame_rx, proc->nr_slot_rx, proc, sizeof *proc) == PBCHA_RUN_QUEUED) {
    nr_ue_dlsch_init(pd->dlsch, NR_MAX_NB_LAYERS > 4 ? 2 : 1, ue->max_ldpc_iterations); /* pbch_processing's first step, for THIS slot */
    r = INT_MAX;
  } else
    r = pbch_processing(ue, proc, pd);
  return r != INT_MAX ? r : taken;
}
static int pbcha_fmt(char *b, int n)
{
  pbcha_t *a = &g_pbcha;
  const uint64_t na = atomic_load(&a->n_async);
  return snprintf(b, n, " | pbcha on=%d started=%d async=%llu sync_busy=%llu sync_late=%llu take=%llu take_wait=%llu wait_tmo=%llu stale=%llu "
                  "shift=%llu wait_max_us=%lld lat_max_us=%lld run_mean_us=%lld run_max_us=%lld", g_pbcha_on, g_pbcha_started,
                  (unsigned long long)na, (unsigned long long)atomic_load(&a->n_sync_busy), (unsigned long long)atomic_load(&a->n_sync_late),
                  (unsigned long long)atomic_load(&a->n_take), (unsigned long long)atomic_load(&a->n_take_wait),
                  (unsigned long long)atomic_load(&a->n_wait_tmo), (unsigned long long)atomic_load(&a->n_stale),
                  (unsigned long long)atomic_load(&a->n_shift), (long long)atomic_load(&a->wait_max_us), (long long)atomic_load(&a->lat_max_us),
                  na ? (long long)(atomic_load(&a->run_sum_us) / (int64_t)na) : 0LL, (long long)atomic_load(&a->run_max_us));
}
enum { EH_ITER_END = 5, EH_JOB_SEND = 6, EH_SWPDCCH = 9, EH_DLQ = 10, EH_RAR_HOLD = 11, EH_TA_LAG = 12, EH_TA_LAG_E = 13 };
int get_ssb_index_in_symbol(const PHY_VARS_NR_UE *ue, const int symbIdxInFrame, const int slot, const int frame); /* phy_procedures_nr_ue.c */
uint64_t ue_re_zero_count(void) __attribute__((weak)); /* executables/ue_re.c: this thread's zero fills */
static int pc_sink(void *ctx, const ue_fab_dci_slot_t *d, int64_t now)
{
  (void)ctx;
  return g_pc ? pc_board(g_pc, 0, d, now) : 0;
}
/* knobs, board switches, stats */
static int g_spin, g_tb_us = 1500, g_sh_wait_us = 5000, g_stats_s = 10, g_regs = 1;
static int g_meas_us = 400, g_meas_grace_us = 150, g_meas_audit = 8;
static int g_p9_fin; /* UE_FAB_P9_FIN: 1 = P9 finishes its CSI occasion itself when the record is in (default 0) */
static atomic_llong g_p9f_ns, g_p9f_max_ns; /* wall time of P9's own finisher runs (sum, longest) */
static atomic_uint g_p9[8], g_ord[4];
static atomic_llong g_p9_wait_max;
static unsigned g_audit_ctr;     /* UE_thread only */
/* the CSI reports handed to the MAC, by source (0 = the board's, P9; 1 = OAI's own: fallback / shadow / no job), per
  (CQI, RI, i11, i2) (i11 / i2 clamped to 0..3): the distribution the gNB should see, printed as rep= / repo */
static atomic_uint g_rep[2][16][4][4][4];
static void rep_add(int src, int cqi, int ri, int i11, int i2)
{
  atomic_fetch_add(&g_rep[src][cqi & 15][ri & 3][i11 > 3 ? 3 : i11 < 0 ? 0 : i11][i2 > 3 ? 3 : i2 < 0 ? 0 : i2], 1);
}
static int rep_print(char *b, int n, int src)
{
  int k = snprintf(b, n, "%s=", src ? "repo" : "rep");
  for (int c = 0; c < 16; c++)
    for (int r = 0; r < 4; r++)
      for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
          const unsigned v = atomic_load(&g_rep[src][c][r][i][j]);
          if (v && k < n - 24)
            k += snprintf(b + k, n - k, "%d.%d.%d.%d:%u,", c, r + 1, i, j, v);
        }
  if (k < n - 2)
    k += snprintf(b + k, n - k, " ");
  return k;
}
static int64_t g_txs[1024 * 80]; /* SLOT_TX(s) start time (us) per frame mod 1024 x slot (ue_fab_txs) */
static int g_fab_en = -1, g_stream2 = -1;      /* last values written (-1 = never) */
static FILE *g_shlog;
static FILE *g_mlog;               /* UE_FAB_SH_MLOG */
static tbl_t *g_tbl;               /* UE_FAB_TBLOG (NULL = off: no state, no record, the STATS line unchanged) */
static tbl_t *g_tblx;              /* UE_FAB_TBLOGX */
static _Atomic uint64_t g_tblx_n[6]; /* TBX made, with a TB record, measurement joined, with a record but no measurement, a delay clamp hit (valid, |pos|
     >= 20), an est_delay / pos inconsistency */
static atomic_int g_tbl_rxf = -1;  /* (hfn & 63) << 10 | sfn of UE_thread's latest RX slot (the MAC's CSI hook has no hfn) */
/* P9 MEAS jobs: 0 sent, 1 verdict 0 but not sent (refused before the board's grid, send error), 2..7 job-compiler
  rejects 1..6 (zp, bitmap, ports, density, symbols, field), 8 other verdicts (100 / 101 / 102) */
static atomic_uint g_meas_v[9];
static atomic_uint g_pdsch_v[8]; /* SI-RNTI without SI indicator, 102 no cell */
static atomic_uint g_pdsch_sent, g_pdcch_sent, g_meas_sent, g_ul_sent;
static int (*g_tp_counters)(char *out, int n);
/* board control on the plugin's 1G control link: the tables and FABSRC. One thread (rfsoc_fabctl) does every command:
  each waits for the daemon's reply (ms), which OAI's slot threads must never do. */
typedef int (*ue_fab_tp_ctl_t)(const char *cmd, char *rep, int rsz);
static ue_fab_tp_ctl_t g_ctl;
static pthread_t g_ctl_thr;
static atomic_int g_ctl_run;
static int g_fabsrc = 1, g_xu_words = 4096;
static int g_src_max = 1;
static uint32_t *g_xu_keep, g_ru_keep[U7C_NZC]; /* the X_u rows / phasors loaded on the board (PRACH bins CRC) */
static int g_xu_keep_rows;
static int64_t (*g_tp_first_ts)(void);
/* UL authority at the same level. Absent (older plugin) = 0x400. */
static int (*g_tp_ul_gain)(void);
static inline uint16_t ul_gain(void)
{
  const int g = g_tp_ul_gain ? g_tp_ul_gain() : 0x400;
  return (uint16_t)(g < 0 ? 0 : g > 0xFFFF ? 0xFFFF : g);
}
static void ulcrc_cb(int frame, int slot, int sym, int64_t stamp, const int16_t *row, int n_re);
static int ul_own_cb(int frame, int slot, int64_t ts_dev);
static void ul_tail_cb(int frame, int slot, int64_t t_us); /* below */
static atomic_int g_xu_rows;     /* X_u rows loaded and read back equal (0: none / not yet / failed) */
static atomic_int g_ru_ok;       /* the phasor table loaded and read back */
static atomic_int g_src_want;    /* UL_SRC / PRACH_SRC wanted (regs_apply), 0 / 1 */
static atomic_int g_src_on;      /* ... acknowledged by the daemon (-1 = never written) */
static atomic_uint g_ul_tab, g_ul_srs_tab, g_ul_noauth, g_ctl_err;
/* SRS table slots (ue_srs_seq_ctl, 4 x 1632 words): key = the whole PDU (as u7c_srs's own cache); state 0 free,
   1 requested by P10, 2 loaded and read back, 3 failed */
static struct {
  fapi_nr_ul_config_srs_pdu key;
  atomic_int st;
} g_srs[U7C_SRS_SLOTS];
static pthread_mutex_t g_srs_mtx = PTHREAD_MUTEX_INITIALIZER;
static int64_t (*g_tp_rx_ns)(void);
/* the board's sample counter now (plugin clock model) and OAI's slip per frame (plugin table) */
static int64_t (*g_tp_board_now)(void);
static int (*g_tp_slip)(int frame);
static int (*g_tp_tx_adv)(void); /* the plugin's TX sample advance (PRACH host stamp) */
/* the late guard - a UL job whose lead (air - board now) at its send is below g_ul_guard_us is not given to the
  board in AUTHORITY (OAI sends the slot, as without the board: ue_ul_job would refuse it at D_ul = 500 us and the
  slot would be empty on air); in SHADOW the job is still sent and the slot only marked (cover), so the run shows
  late verdicts vs the guard */
static atomic_int g_ul_guard_us = 1300; /* the board's D_ul + a transit margin */
static int g_ul_guard_env;              /* UE_FAB_UL_GUARD_US given: fixed, D_ul not read */
static int g_ul_guard_margin_us = 200;  /* UE_FAB_UL_GUARD_MARGIN_US */
/* the late guard follows the board's ACTUAL timing. The floor is now H + 500 with the board's H read back; H unknown
  (<= 0) -> 1100 as before. F-ACK (H 150, D_ul 650): floor 650 -> guard 850. Returns the guard (us) and the
  effective D_ul in *eff_dul. */
static int ul_guard_pick(int dul_us, int hold_us, int margin_us, int *eff_dul)
{
  const int floor_us = hold_us > 0 ? hold_us + 500 : 1100;
  const int e = dul_us > floor_us ? dul_us : floor_us;
  if (eff_dul) *eff_dul = e;
  return e + margin_us;
}
static atomic_uint g_ul_kept;   /* authority: slots kept in OAI by the guard */
/* Who sends an uplink slot. UE_FAB_UL_COVER 1 (default): in UL authority P10 never takes the slot from OAI (OAI makes every UL
  slot as in shadow, P11 never suppresses its write); a job handed to the fabric is only noted as the slot's owner,
  and the plugin's TX pacer drops the host's packets of a slot the fabric owns (ue_fab_ul_owned: sent with auth AND
  verdict 0 in before the first symbol's send point), and sends every other slot (merge FABSRC 3 passes them).
  UE_FAB_UL_PRACH_HOST 1 (default): in authority a slot with a PRACH stays in OAI; 0 = fabric PRACH (the pacer
  drops OAI's PRACH burst by time lookup). */
static int g_ul_cover = 1, g_ul_prach_host = 1, g_ulown_ok;
static atomic_uint g_ul_nopacer, g_ul_prach_kept;
/* (ue_fab_ulpath.h): UE_FAB_ULPATH in force (0 = off; only with UE_FAB_UL_COVER 0); kept-slot skips: [0] all, [1]
  with a PUSCH, [2] with a PRACH (its bookkeeping done here) */
static int g_ulpath;
static atomic_uint g_ul_kept_skip[3];
/* if H is unknown or the plugin's lead does not read back equal, authority is refused (FABSRC 3 never written) */
static int (*g_tp_set_lead)(int us);
static atomic_int g_hold_us = -1, g_lead_ok;
static atomic_int g_hold_rd_us = -1; /* the ulsrc hold H as READ from the board (any mode); g_hold_us stays the pacer's */
/* the stats field ul_hold_us = the board's H as read back; the pacer's own copy (cover mode only) when nothing was
  read */
static int stats_hold_us(int hold_rd, int hold_pacer)
{
  return hold_rd > 0 ? hold_rd : hold_pacer;
}
static atomic_llong g_auth_air_us; /* CLOCK_MONOTONIC us of the last slot handed to the fabric (P10 now + lead): merge stays on until it aired */
/* OAI's random access waits (MAC, nr_ue_scheduler.c) until the UL shadow / authority is on (FAB_EN UL lane open after
  the daemon acknowledged FABSRC), at most g_ra_hold_ms: the attach PRACH and Msg3 are then compared / made by the
  board */
static int g_ra_hold_ms = 3000;
static atomic_int g_ra_hold_st;  /* 0 not asked yet, 1 holding, 2 released */
static atomic_llong g_ra_hold_t0;

/* transport (plugin 2.0): opens the record port, calls rx for every record packet, tp->send for jobs */
typedef void (*ue_fab_rx_cb_t)(void *ctx, int type, int flags, uint32_t aux0, uint32_t aux1, const uint8_t *p, int len);
typedef int (*ue_fab_tp_open_t)(ue_fab_tp_t *tp, ue_fab_rx_cb_t rx, void *ctx);
typedef int (*ue_fab_tp_reg_t)(int id, uint64_t arg0, uint64_t arg1); /* REG_WRITE */
static ue_fab_tp_reg_t g_reg;

static int64_t now_us(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}
static int env_mask(const char *n)
{
  const char *e = getenv(n);
  return e ? (int)strtol(e, NULL, 0) & 63 : 0;
}
static void on_sigusr1(int s)
{
  (void)s;
  g_sigusr1 = 1;
}

/* ---------------------------------------------------------------- ops: OAI's own state and calls */
static int op_harq_check(void *ctx, int cw, int pid, int frame, int slot)
{
  PHY_VARS_NR_UE *ue = ctx;
  NR_DL_UE_HARQ_t *h = &ue->dl_harq_processes[cw][pid];
  if (h->status != NR_ACTIVE) /* phy_procedures_nr_ue.c nr_ue_dlsch_procedures, guard 1 */
    return 1;
  if (h->activated_frame != frame || h->activated_slot != slot) /* guard 2: re-armed by a newer slot */
    return 2;
  return 0;
}
static void op_harq_commit(void *ctx, int cw, int pid, int frame, int slot, int ack)
{
  PHY_VARS_NR_UE *ue = ctx;
  NR_DL_UE_HARQ_t *h = &ue->dl_harq_processes[cw][pid];
  /* first_rx is NOT cleared here any more. The board decoded this TB, OAI's soft buffer does not hold it and OAI's
    segmentation (C / K / Z) was never computed for it. Clearing first_rx made a later OAI decode on this process
    (a retransmission handed to OAI: table full, unknown owner, a stale-commit race) skip the segmentation and run
    with C = 0 on a process OAI never decoded: a division by zero in nr_get_E; with an older OAI
    decode on the process, a stale C / K / Z of another TB (silent wrong decode). Left as the DCI set it, OAI
    re-segments and clears its buffer (a first reception for OAI), the rule fapi_nr_ue_l1.c already keeps for
    retransmissions whose decode never ran. */
  h->decodeResult = ack;
  if (ack && h->activated_frame == frame && h->activated_slot == slot)
    h->status = NR_SCH_IDLE;  /* retire only if this TB still owns the PID */
}
/* the F-ACK TB this thread is delivering right now (its PUCCH occasion); OAI's update_harq_status asks
  ue_fab_fack_dlv_ok before it writes the HARQ status of the entry (under if_mutex) */
static __thread struct { int on, frame, slot; } t_fk_dlv;
static void op_deliver_tb(void *ctx, const ue_fab_tb_ind_t *ind)
{
  PHY_VARS_NR_UE *ue = ctx;
  if (!ue->if_inst || !ue->if_inst->dl_indication)
    return;
  static uint8_t zero[UE_FAB_TB_MAXB];
  /* nr_fill_rx_indication reads decodeResult from the HARQ process (op_harq_commit wrote it) and TBS from dlsch */
  NR_UE_DLSCH_t dlsch = {.rnti = ind->rnti};
  dlsch.cw_info.TBS = ind->pdu_length * 8;
  UE_nr_rxtx_proc_t proc = {.frame_rx = ind->frame, .nr_slot_rx = ind->slot, .hfn_rx = ind->hfn};
  fapi_nr_rx_indication_t rx_ind;
  rx_ind.number_pdus = 0;
  nr_fill_rx_indication(&rx_ind, ind->pdu_type, ue, ind->cw, ind->harq_pid, &dlsch, &proc,
                        (void *)(ind->pdu ? ind->pdu : zero));
  nr_downlink_indication_t dl = {.gNB_index = 0, .module_id = ue->Mod_id, .cc_id = ue->CC_id, .hfn = ind->hfn,
                                 .frame = ind->frame, .slot = ind->slot, .rx_ind = &rx_ind};
  t_fk_dlv.on = ind->fack, t_fk_dlv.frame = ind->occ_frame, t_fk_dlv.slot = ind->occ_slot;
  ue->if_inst->dl_indication(&dl);
  t_fk_dlv.on = 0;
  if (ind->pdu_type == FAPI_NR_RX_PDU_TYPE_RAR && g_e_hist) {
    const int64_t T = g_slot_Tus[(ind->frame & 1) * 20 + ind->slot % 20];
    if (T)
      g_e_hist(EH_RAR_HOLD, now_us() - T);
  }
}
static void op_barrier_join(void *ctx, int idx)
{
  PHY_VARS_NR_UE *ue = ctx;
  dynamic_barrier_join(&ue->process_slot_tx_barriers[idx % NUM_PROCESS_SLOT_TX_BARRIERS]);
}
static void op_deliver_meas(void *ctx, int frame, int slot, int hfn, const fapi_nr_l1_measurements_t *m)
{
  PHY_VARS_NR_UE *ue = ctx;
  if (!ue->if_inst || !ue->if_inst->dl_indication)
    return;
  UE_nr_rxtx_proc_t proc = {.frame_rx = frame, .nr_slot_rx = slot, .hfn_rx = hfn};
  fapi_nr_rx_indication_t rx_ind;
  rx_ind.number_pdus = 0;
  nr_fill_rx_indication(&rx_ind, FAPI_NR_MEAS_IND, ue, 0, 0, NULL, &proc, (void *)m);
  nr_downlink_indication_t dl = {.gNB_index = 0, .module_id = ue->Mod_id, .cc_id = ue->CC_id, .hfn = hfn, .frame = frame,
                                 .slot = slot, .rx_ind = &rx_ind};
  ue->if_inst->dl_indication(&dl);
}
static void op_stage_reset(void *ctx, int bits)
{
  (void)ctx;
  if (g_reg)
    g_reg(0x1A /* FAB_RST */, (uint64_t)bits, 0);
}

/* (UE_FAB_DL_RECLOG=<file>, default off): the R5 DCI -> PDSCH-PDU library's live input (ue_fab_reclog.h). The record
  thread keeps every DCI group as received (rl_raw_rx); P12 notes the board list it handed to the MAC; P7 writes
  one DL record per such slot (C6 armed; UE_FAB_DL_RECLOG_ALL=1: any slot with a board list or an active PDSCH) + a
  CFG record (r5c_dlcfg_t under mac->if_mutex, trylock) at the first record, after a MAC config apply and every 2 s
  when it changed. UE_thread never writes the file (rfsoc_fablog does); UE_FAB_DL_RECLOG_MB (default 64) bounds the
  ring file. */
static rl_t *g_rl;
#include "executables/ue_fab_dlcfg_canon.h"
static int g_rl_canon_on = 1;         /* 0 = the old rule: every raw checksum change */
static r5c_dlcfg_canon_t g_rl_canon;  /* UE_thread (rl_cfg) only */
static uint32_t g_rl_raw_csum;        /* the last snapshot's raw checksum (before the canonical rows) */
static atomic_uint g_rl_ck[4];        /* 0 CFG records published, 1 republishes avoided (raw changed, canonical not), 2 snapshots, 3 CFG writes the RECLOG
     ring dropped (full): retried at the next rl_cfg call */
static atomic_int g_rl_cfg_dirty = 1;
static atomic_uint g_rl_maccfg; /* OAI MAC configuration applies (r5c_dlcfg_t.mac_applies) */
static int64_t g_rl_cfg_t;
static __thread int t_rl_abs = -1;            /* P12 -> P7 (UE_thread): the slot whose board list went to the MAC */
static __thread fapi_nr_dci_indication_t t_rl_ind;
static __thread rl_job_t t_rl_job[2];         /* P7's jobs of this slot (RL_T_JOB) */
static __thread unsigned t_rl_jmask;
static int rl_parse(const uint32_t *w, int n, int *sfn, int *slot)
{
  ue_fab_dci_slot_t d;
  if (ue_fab_parse_dci(w, n, &d))
    return -1;
  *sfn = d.sfn, *slot = d.slot;
  return 0;
}
static inline int rl_abs(int frame, int slot) { return (frame & 1023) * 20 + slot % 20; }
static void rl_init(void)
{
  const char *e = getenv("UE_FAB_DL_RECLOG");
  if (!e || !*e)
    return;
  const char *m = getenv("UE_FAB_DL_RECLOG_MB");
  const long mb = m ? atol(m) : 64;
  static rl_field_t fl[96];
  const int nf = rl_fields_oai(fl, 96);
  typedef fapi_nr_dl_config_dlsch_pdu_rel15_t P;
  typedef fapi_nr_dci_indication_pdu_t I;
  g_rl = rl_open(e, (uint32_t)((mb < 1 ? 1 : mb > 1024 ? 1024 : mb) << 20), 4u << 20, fl, nf, sizeof(P), sizeof(I),
                 sizeof(fapi_nr_dl_config_csirs_pdu_rel15_t), offsetof(P, csiRsForRateMatching), sizeof(r5c_dlcfg_t), now_us());
  if (!g_rl) {
    LOG_W(PHY, "[ue_fab] cannot open UE_FAB_DL_RECLOG %s: no record log\n", e);
    return;
  }
  const char *a = getenv("UE_FAB_DL_RECLOG_ALL");
  g_rl->all = a && atoi(a);
  if ((a = getenv("UE_FAB_DL_RECLOG_CANON")))
    g_rl_canon_on = atoi(a) != 0;
  LOG_I(PHY, "[ue_fab] UE_FAB_DL_RECLOG_CANON=%d (CFG record = R5 re-apply only on a real change: canonical 1_1 width rows)\n",
        g_rl_canon_on);
  LOG_I(PHY, "[ue_fab] UE_FAB_DL_RECLOG=%s (ring file %ld MB, %s, pdu %zu B ind %zu B cfg %zu B, %d fields)\n", e, mb,
        g_rl->all ? "all DL DCI slots" : "C6-armed slots", sizeof(P), sizeof(I), sizeof(r5c_dlcfg_t), nf);
}
/* UE_thread (P7): the CFG record when due (first / after a MAC config apply / every 2 s) and the config changed */
static void rl_cfg(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, int64_t t)
{
  if (!atomic_load(&g_rl_cfg_dirty) && t - g_rl_cfg_t < 2000000)
    return;
  NR_UE_MAC_INST_t *mac = get_mac_inst(ue->Mod_id);
  if (!mac)
    return;
  if (pthread_mutex_trylock(&mac->if_mutex)) {
    atomic_fetch_add(&g_rl->n_cfg_busy, 1);
    return; /* the MAC holds it (a config apply): next slot */
  }
  atomic_store(&g_rl_cfg_dirty, 0);
  g_rl_cfg_t = t;
  r5c_dlcfg_t c;
  const int scs = mac->current_DL_BWP ? mac->current_DL_BWP->scs : 1;
  const long k1f = GET_DURATION_RX_TO_TX(mac, scs) - ue_fab_b6d_k1_relief();
  const int ntn = GET_NTN_UE_K_OFFSET(&mac->phy_config.config_req.ntn_config, scs);
  r5c_dlcfg_fill(&c, mac, 0, (int)k1f, ntn, (uint16_t)atomic_load(&g_rl_maccfg));
  pthread_mutex_unlock(&mac->if_mutex);
  if (g_cell.valid) /* the cell the R5's rectangles need (u5r_ssb_init's result) */
    r5c_dlcfg_set_cell(&c, g_cell.fft, g_cell.ssb.valid, g_cell.ssb.mu, g_cell.ssb.slots_per_frame, g_cell.ssb.lmax,
                       g_cell.ssb.start_sc, g_cell.ssb.period, g_cell.ssb.mask, g_cell.ssb.sym_abs);
  const uint32_t raw = c.csum;
  const int raw_same = raw == g_rl_raw_csum;
  g_rl_raw_csum = raw;
  atomic_fetch_add(&g_rl_ck[2], 1);
  if (g_rl_canon_on)
    r5c_dlcfg_canon(&g_rl_canon, &c);
  if (c.csum == g_rl->cfg_csum) {
    if (!raw_same)
      atomic_fetch_add(&g_rl_ck[1], 1);
    return;
  }
  const uint32_t csum0 = g_rl->cfg_csum, gen0 = g_rl->cfg_gen; /* the last CFG record actually written */
  g_rl->cfg_csum = c.csum;
  c.gen = ++g_rl->cfg_gen;
  c.csum = r5c_dlcfg_csum(&c);
  const void *pp[1] = {&c};
  const uint32_t pn[1] = {sizeof(c)};
  if (!rl_put(g_rl, RL_T_CFG, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 1)) {
    atomic_fetch_add(&g_rl->n_cfg, 1);
    atomic_fetch_add(&g_rl_ck[0], 1);
  } else { /*              pattern: checksum back + dirty); gen back too, so the DL records keep naming the last CFG the agent / R5 really got */
    g_rl->cfg_csum = csum0, g_rl->cfg_gen = gen0;
    atomic_store(&g_rl_cfg_dirty, 1);
    atomic_fetch_add(&g_rl_ck[3], 1);
  }
}
/* UE_thread (P7, after the codeword loop): one DL record; act / ver = P7's decision / the job's verdict per codeword */
static void rl_p7(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, const nr_phy_data_t *pd, const int8_t *act, const int8_t *ver)
{
  const int c6 = atomic_load(&g_c6_on), board = t_rl_abs == rl_abs(proc->frame_rx, proc->nr_slot_rx);
  t_rl_abs = -1;
  int any = 0;
  for (int c = 0; c < pd->n_dlsch_codewords && c < 2; c++)
    any |= pd->dlsch[c].active;
  if ((!c6 && !g_rl->all) || (!board && !any))
    return;
  if (!any && t_rl_ind.number_of_dcis == 0)
    return; /* a board list without any DCI and no PDSCH: nothing to replay  */
  const int64_t t = now_us();
  rl_cfg(ue, proc, t);
  static __thread uint32_t w[RL_RAW_MAXW];
  rl_dl_t h = {.flags = (c6 ? RL_F_C6 : 0) | (board ? RL_F_BOARD : 0) | (any ? 0 : RL_F_NO_DL), .cfg_gen = g_rl->cfg_gen};
  int trunc = 0;
  const int nw = rl_raw_get(g_rl, proc->frame_rx, proc->nr_slot_rx, w, &h.t_raw_us, &trunc);
  if (nw) {
    h.flags |= RL_F_RAW | (trunc ? RL_F_RAW_TRUNC : 0);
    h.nw = (uint16_t)nw;
  } else {
    atomic_fetch_add(&g_rl->n_raw_miss, 1);
  }
  if (board) {
    const int ni = t_rl_ind.number_of_dcis;
    h.n_ind = (uint8_t)(ni < 0 ? 0 : ni > 10 ? 10 : ni);
    if (ni > 10)
      h.flags |= RL_F_IND_TRUNC;
  }
  rl_cw_t cw[2];
  memset(cw, 0, sizeof(cw));
  h.n_cw = (uint8_t)(pd->n_dlsch_codewords < 0 ? 0 : pd->n_dlsch_codewords > 2 ? 2 : pd->n_dlsch_codewords);
  for (int c = 0; c < h.n_cw; c++) {
    const NR_UE_DLSCH_t *d = &pd->dlsch[c];
    cw[c] = (rl_cw_t){.rnti_type = (int16_t)d->rnti_type, .rnti = (uint16_t)d->rnti, .active = (uint8_t)d->active,
                      .ndi = d->cw_info.new_data_indicator, .act = act[c], .verdict = ver[c], .tbs = d->cw_info.TBS,
                      .harq_pid = pd->dlsch_config.harq_process_nbr, .nl = d->cw_info.Nl, .qm = d->cw_info.qamModOrder,
                      .mcs = d->cw_info.mcs};
  }
  const fapi_nr_dl_config_dlsch_pdu_rel15_t *p = &pd->dlsch_config;
  int ncsi = p->numCsiRsForRateMatching;
  if (ncsi > NFAPI_MAX_NUM_CSI_RATEMATCH)
    ncsi = NFAPI_MAX_NUM_CSI_RATEMATCH, h.flags |= RL_F_PDU_TRUNC;
  h.sz_pdu = any ? (uint16_t)(offsetof(fapi_nr_dl_config_dlsch_pdu_rel15_t, csiRsForRateMatching)
                              + (size_t)ncsi * sizeof(fapi_nr_dl_config_csirs_pdu_rel15_t))
                 : 0;
  const void *pp[5] = {&h, w, t_rl_ind.dci_list, cw, p};
  const uint32_t pn[5] = {sizeof(h), (uint32_t)h.nw * 4, (uint32_t)h.n_ind * sizeof(fapi_nr_dci_indication_pdu_t),
                          (uint32_t)h.n_cw * sizeof(rl_cw_t), h.sz_pdu};
  rl_put(g_rl, RL_T_DL, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 5);
  for (int c = 0; c < 2; c++) /* the A53's job words of this slot (the R5 chain's reference) */
    if (t_rl_jmask >> c & 1) {
      const void *jp[1] = {&t_rl_job[c]};
      const uint32_t jn[1] = {sizeof(rl_job_t)};
      rl_put(g_rl, RL_T_JOB, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, jp, jn, 1);
    }
  t_rl_jmask = 0;
}
#include "executables/ue_fab_pclog.h" /* UE_FAB_R5PC (the R5 PDCCH job: predictor + template publisher) + UE_FAB_DL_RECLOG_PC */
#include "executables/ue_fab_k1log.h" /* UE_FAB_DL_RECLOG_K1 (RL_T_ULCFG + RL_T_PUCCH: the R5 K1 shadow's A53 side) */
#include "executables/ue_fab_ullog.h" /* UE_FAB_DL_RECLOG_UL (RL_T_UL1CFG + RL_T_ULJOB: the R5 UL-1 shadow's A53 side) */
#include "executables/ue_fab_r5s2.h" /* UE_FAB_R5S2 (the R5 sends the PDSCH / PDCCH jobs of its slots) */
#include "executables/ue_fab_ul2s.h" /* UE_FAB_UL2S (the R5 UL-2 shadow's A53 side) */
/* UE_FAB_UL2A (the UL-2 AUTHORITY's A53 side, executables/ue_fab_ul2a.h, included before ue_fab_p10); default off. */
static void ul2a_glue_init(void);
static void ul2a_poll_map(void);
static int ul2a_glue_stats(char *b, int cap);
static void ul2a_glue_slot(const UE_nr_rxtx_proc_t *proc);
static void ul2a_glue_flush(void);
static void ul2a_glue_grant(void);
static void ul2a_pre_detach(void);
#include "executables/ue_fab_dmir.h"
static uint32_t r5s2d_ulmask(PHY_VARS_NR_UE *ue); /* below gs_p7_body */

static void fp_rec_in(const uint8_t *p, int len); /* F-PUSCH ULG_REC (0x1F) */
static void fp_rec_drain(NR_UE_MAC_INST_t *mac); /* the queued ULG_RECs through the core (H5) */
static void tp_rx(void *ctx, int type, int flags, uint32_t aux0, uint32_t aux1, const uint8_t *p, int len)
{
  (void)ctx;
  if (!g_fab)
    return;
  /* the packet's kernel receive time (plugin 2.0, CLOCK_MONOTONIC like now_us) is the record's arrival time */
  const int64_t k = g_tp_rx_ns ? g_tp_rx_ns() / 1000 : 0;
  if (type == 0x1F) { /* ULG_REC (F-PUSCH) is the F-PUSCH host core's, never the record core's */
    fp_rec_in(p, len);
    return;
  }
  ue_fab_rx(g_fab, type, flags, aux0, aux1, p, len, k > 0 ? k : now_us());
  if (g_rl && type == 0x15) /* the group as received, for UE_FAB_DL_RECLOG */
    rl_raw_rx(g_rl, flags, p, len, k > 0 ? k : now_us(), rl_parse);
  if (type == 0x15) { /* a group may be complete now: wake P12 (no lost wake-up: P12 takes under g_p12_mu) */
    pthread_mutex_lock(&g_p12_mu);
    pthread_cond_broadcast(&g_p12_cv);
    pthread_mutex_unlock(&g_p12_mu);
  }
}

/* the board switches: STREAM2 0x16 and FAB_EN 0x19, written only when they change */
/* (F-ACK): the globals stats_line reads; the rest of the F-ACK glue is next to fab_init */
static int g_fack_req;                            /* UE_FAB & 64 */
/* UE_FAB bit 128 asks for F-PUSCH. g_fp_on is the ONLY gate of every F-PUSCH hook (UL_STAGE 0x1E send, ULG_REC 0x1F receive,
  the field-map probe). */
static int g_fp_req;
/* g_fp_on (the hooks live) is set ONLY in ue_fab_fp_stage, behind g_fp_req (UE_FAB bit 128), when the driver
  (fph_drv) is enabled: switch (fph_switch: bits 128 + 64, F-ACK in force, mode 2) + the board's capability
  (U9STATE fpusch_en=1 fpusch_mode=2) + the plugin's transport (ue_fab_tp_fp_ok); it drops to 0 after a stop the
  board confirmed. Live hooks with the arm state OFF give OAI's answers (fph_served 0, nothing staged); arming
  further needs the board's tables for OAI's config (tab_gen == cfg_gen: the field-map probe makes them, the daemon
  writes them) */
static atomic_int g_fp_on;
static fph_t g_fph;
static fph_drv_t g_fpd;
static atomic_int g_fp_cap = -1;
static atomic_int g_fp_mode;
static atomic_int g_fp_sh;           /* the live session is mode 3 (shadow): the host sends every PUSCH, the board none */
static atomic_long g_fp_shw_max, g_fp_shw_n; /* H10's longest wait for a board record (us), waits that ran out */
static int g_fp_sh_bsr = -1;         /* the TX slot whose aired board TB carried a BSR (H4 in mode 3; MAC thread only) */
static atomic_int g_fp_ep_want = -1; /* the epoch ue_ulstage must hold (the driver's), written by rfsoc_fabctl with REGW (1G) */
static atomic_int g_fp_ep_on = -1;   /* ... acknowledged by the daemon */
static atomic_uint g_fp_tab_gen;     /* the OAI config generation the daemon acknowledged the board's tables for (0: none) */
/* OAI's config generation = fph_tables_gen of the tables derived from the live MAC (fph_derive on a
  shadow, H5 under if_mutex + g_fp_mu): re-derived when the UL BWP / PUSCH config objects move, after an H9 apply
  and once per arm cycle while the board is off (OAI's get_ul_tda_info logs "TDA index exceeds" for the probe's
  end-of-list index: a few LOG_E lines per derivation, so no periodic re-derivation; the self-test at every arm
  catches what the triggers miss). g_fp_tabreq = the derived tables the daemon must write (P10: its table keys;
  until then nobody acknowledges them and the driver never arms). The arm-time self-test (fph_selftest) runs once
  per arm request on the acknowledged tables: in.ac.selftest_ok */
#define FP_ST_N 1000        /* self-test payloads per context at the arm */
#define C1_ST_N g_c1_st_n    /* UE_FAB_FP_ST_N */
static int g_fp_tab_cap;
static atomic_uint g_fp_cfg_seq;
static fph_chk_t g_fp_chk;           /* the arm-time table check (fph_drv.h): derive-and-compare + self-test right before the arm */
static fph_derived_t g_fp_der;       /* the latest derivation (valid: g_fp_der_v) */
static int g_fp_der_v;
static fp_cfg_t g_fp_tabreq;         /* the tables for the daemon (generation g_fp_tabreq_gen; the core holds the same) */
static atomic_uint g_fp_tabreq_gen;
static long g_fp_st_runs, g_fp_st_fail, g_fp_der_runs, g_fp_der_bad;
static double g_fp_st_ms_max, g_fp_der_ms_max;
static atomic_int g_fp_stop;         /* fab_exit: disarm, then the hooks die */
static int (*g_tp_fp_ok)(void);      /* plugin: ue_fab_tp_fp_ok (0x1E / 0x1F transport) */
static atomic_int g_fp_ep_board = -1;
/* the MAC thread (H5, under OAI's if_mutex) runs them through the core and applies OAI's BSR / PHR "sent" actions
  itself. g_fp_mu is then taken only by the MAC thread (H1 / H2 / H4 / H5, all under if_mutex) and the stats line;
  P10 (PHY TX thread) reads the arm state from a seqlock snapshot, never waits */
#define FP_RQ 256
static uint64_t g_fp_rq[FP_RQ][FP_REC_WORDS];
static int g_fp_rq_ns[FP_RQ];
static atomic_uint g_fp_rq_h, g_fp_rq_t;
static atomic_int g_fp_rq_over;      /* the ring overflowed: records lost -> a new epoch */
typedef struct {
  fph_arm_t arm;
  uint16_t srv_slot[FPH_PAIR];
  uint8_t srv_v[FPH_PAIR], srv_S[FPH_PAIR], srv_L[FPH_PAIR];
} fp_pub_t;
static fp_pub_t g_fp_pub;
static atomic_uint g_fp_pub_seq;
static void fp_publish(void) /* under g_fp_mu, after every change of the arm state / the served-slot table */
{
  atomic_fetch_add_explicit(&g_fp_pub_seq, 1, memory_order_acq_rel);
  atomic_thread_fence(memory_order_release);
  g_fp_pub.arm = g_fph.arm;
  memcpy(g_fp_pub.srv_slot, g_fph.srv_slot, sizeof g_fp_pub.srv_slot);
  memcpy(g_fp_pub.srv_v, g_fph.srv_v, sizeof g_fp_pub.srv_v);
  memcpy(g_fp_pub.srv_S, g_fph.srv_S, sizeof g_fp_pub.srv_S);
  memcpy(g_fp_pub.srv_L, g_fph.srv_L, sizeof g_fp_pub.srv_L);
  atomic_thread_fence(memory_order_release);
  atomic_fetch_add_explicit(&g_fp_pub_seq, 1, memory_order_acq_rel);
}
/* P10: is TX slot t the board's, and the served PUSCH's symbols; 0 = consistent snapshot read */
static int fp_pub_served(uint16_t t, int *srv, int *S, int *L)
{
  for (int k = 0; k < 64; k++) {
    const unsigned s1 = atomic_load_explicit(&g_fp_pub_seq, memory_order_acquire);
    if (s1 & 1)
      continue;
    const int r = fph_served(&g_fp_pub.arm, t), i = t & (FPH_PAIR - 1);
    const int v = g_fp_pub.srv_v[i] && g_fp_pub.srv_slot[i] == t;
    const int s = g_fp_pub.srv_S[i], l = g_fp_pub.srv_L[i];
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&g_fp_pub_seq, memory_order_acquire) == s1) {
      *srv = r;
      if (v)
        *S = s, *L = l;
      return 0;
    }
  }
  return -1;
}
/* the driver's cfg_pending. */
static atomic_int g_fp_cfg_hold;
static atomic_uint g_fp_h9_armed; /* config applies that started while the board was armed / disarming (was: H9 waits) */
static unsigned g_fp_bsr_ev;
static atomic_uint g_fp_cnt[4]; /* 0 P10 slots left to the board's framer, 1 P10 slot with host PDUs while served (anomaly),
                                   2 ULG_REC packets (0x1F) received, 3 ULG_REC resync requests */
static pthread_mutex_t g_fp_mu = PTHREAD_MUTEX_INITIALIZER; /* g_fph: the MAC thread's hooks vs the record thread */
/* (under g_fp_mu): the c2 pathloss terms sent to the board (the last two, the TX slot of the last send) and the PHR
  difference classes: board PH = OAI's with the last sent PL / the one before / unexplained / tx clamped (see
  fp_ph_with) */
static int16_t g_fp_pl_sent = INT16_MIN, g_fp_pl_prev = INT16_MIN;
static uint16_t g_fp_pl_slot;
static unsigned g_fp_phx_seen, g_fp_phx_cls[4];
/* the chain events of the core logged so far / not logged (fp_ev_log), and P12's outcome per DCI slot (FPH_FB_*: how
  the slot's DCIs reached OAI's MAC; set before OAI's DCI path runs, read by H2) */
static uint32_t g_fp_ev_seen, g_fp_ev_logged, g_fp_ev_drop;
#include "executables/ue_fab_c1.h" /* F-PUSCH on the stand-alone UE (knobs + measurements) */
static int fp_ctl_cb(void *ctx, const char *line, char *rep, int rep_n);
#include "executables/ue_fab_k32.h" /* the tables before the random access (UE_FAB_FP_PRELOAD) */
#include "executables/ue_fab_s7.h" /* the bearer rows from the first arm; no disarm at an apply that changes no table */
int nr_pdcp_s9_stats(char *b, int n) __attribute__((weak));
int openair0_txq_stats(char *b, int n) __attribute__((weak));
static uint8_t g_pc_fb[2 * 20];
#include "executables/ue_fab_aue.h" /* aue: the frame of the staging messages; the A53 sends until the fabric is armed */
#include "executables/ue_fab_h5.h" /* the cost of the staging pass (switches off by default, timers) */
static uint16_t g_pc_fb_abs[2 * 20];
static void fp_ev_log(void); /* (defined next to fp_rec_drain) */
/* the rx2tx split (src/ue_b6d.c); off unless UE_FAB_B6D_K1MIN is set and the start rules hold */
static b6d_t g_b6d;
static int g_b6d_req;          /* UE_FAB_B6D_K1MIN was set */
static int g_b6d_stop = 1;     /* UE_FAB_B6D_ON_LOSS: 1 "stop" (default), 0 "stay" */
static __thread int t_b6d_pass; /* 1 while UE_thread runs the UCI pass (OAI's PUCCH scheduler for TX slot n + k1_min) */
static int (*g_tp_stats70)(uint32_t *w, int cap); /* plugin: the whole STATS record */
static atomic_uint g_fk_cnt[13]; /* 0 UCI sent, 1 send failed, 2 slot with pending bits but no PUCCH (UCI on PUSCH / dropped: OAI's 0 = NACK), 3 2nd
     PUCCH (kept in the main job), 4 PUCCH refused by u7c, 5 UCI format refused, 6
     header-only main jobs, 7 not in force (asked, but a mode is missing), 8 F0 m_CS
     check failed, 9 Msg4 ra_pucch skipped (occasion already served), 10 HARQ
     status write refused, 11 UCI not sent (main job not UL authority), 12 F0 with a
     stale n_bit > 2 cleared */
static int fack_on(void);
/* OAI's dedicated-F0 branch (nr_ue_configure_pucch) never writes pucch_pdu->n_bit, and lockGet_ul_config
  reuses the slot's PDU memory without clearing it, so an F0 keeps the n_bit of the last F2 sent in that slot index
  (the CSI slots 8 / 9 in the tested cell: n_bit 3..11). F0 does not use n_bit (m_CS comes from mcs; ue_fack checks no
  n_bit for F0), but fkh_uci_check refuses an F0 with n_bit > 2 -> every such PUCCH stayed in the main job, which
  ue_ul_job refuses in F-ACK mode (= DTX). An F0 n_bit > 2 can only be stale: the UCI_JOB gets 0 there = the value
  of a never-written dedicated F0; 1 (OAI's common F0) and 2 are left as they are. */
static void fack_f0_nbit_fix(fkh_uci_t *u)
{
  if (((u->w[0] >> 29) & 0x1F) > 2) {
    u->w[0] &= ~(0x1Full << 29);
    atomic_fetch_add(&g_fk_cnt[12], 1);
  }
}
static atomic_int g_fk_cap; /* the board has ue_fack: a STATS record of >= 70 words was seen */
/* the UL_SRC the glue asks for: with F-ACK asked for, UL authority is FABRIC-ONLY (1), never merge */
static int src_want(int ul_auth, int ul_shadow) { return g_fack_req && ul_auth ? 1 : ue_fab_ul_src_want(ul_auth, ul_shadow, g_src_max); }
static void regs_apply(int off)
{
  if (!g_regs || !g_reg || !g_fab)
    return;
  const int a = off ? 0 : ue_fab_mask(g_fab), on = off ? 0 : (a | ue_fab_shadow(g_fab));
  const int sh = off ? 0 : ue_fab_shadow(g_fab);
  /* FAB_EN: b0 PDSCH b1 PDCCH b2 MEAS b3 UL_SRC b4 PRACH_SRC */
  /* UL_SRC / PRACH_SRC (AXI-Lite) are written by rfsoc_fabctl through FABSRC; the UL lane opens only after the daemon
    acknowledged 1 / 1 (a lane feeding ue_ulsrc in mode 0 has no consumer: the UL chain would stall) */
  /* shadow -> 2 (only where the core has it); else 0 */
  const int want = src_want(!!(a & UE_FAB_UL), !!(sh & UE_FAB_UL)); /* 1 with F-ACK asked for */
  atomic_store(&g_src_want, want);
  const int ul_ok = !g_fabsrc || atomic_load(&g_src_on) == want;
  const int en = (on & UE_FAB_PDSCH ? 1 : 0) | (on & UE_FAB_PDCCH ? 2 : 0) | (on & UE_FAB_MEAS ? 4 : 0) |
                 (want && ul_ok ? 8 | 16 : 0);
  /* STREAM2: b0 RE_HOST_EN 1 b1 RING_EN b2 REPLAY b3 SSB_ONLY. regs_apply is the ONE run-time STREAM2 writer; SSB_ONLY
    comes from the C6 controller (set while bit 32 is on, the mask all-ones until armed) */
  const int st = 1 | ((en & 7) ? 2 : 0) | (!off && g_c6_ssb ? 8 : 0);
  if (en == g_fab_en && st == g_stream2)
    return;
  /* order: the ring before the stages when switching on, the stages before the ring when switching off */
  if (st != g_stream2 && (st & 2))
    g_reg(0x16, (uint64_t)st, 0);
  if (en != g_fab_en)
    g_reg(0x19, (uint64_t)en, 0);
  if (st != g_stream2 && !(st & 2))
    g_reg(0x16, (uint64_t)st, 0);
  LOG_I(PHY, "[ue_fab] board switches: FAB_EN 0x%02x STREAM2 0x%x\n", en, st);
  g_fab_en = en;
  g_stream2 = st;
}

static void stats_line(const char *what)
{
  if (!g_fab)
    return;
  static char b[16384]; /* p9 / ord / rep / mt_* fields */
  int k = snprintf(b, sizeof b, "[ue_fab] %s jobs pdsch=%u pdcch=%u meas=%u ul=%u pdcch_unsent=%u pdsch_v=%u/%u/%u/%u/%u/%u/%u/%u ", what,
                   atomic_load(&g_pdsch_sent), atomic_load(&g_pdcch_sent), atomic_load(&g_meas_sent), atomic_load(&g_ul_sent),
                   atomic_load(&g_pdcch_unsent),
                   atomic_load(&g_pdsch_v[0]), atomic_load(&g_pdsch_v[1]), atomic_load(&g_pdsch_v[2]), atomic_load(&g_pdsch_v[3]),
                   atomic_load(&g_pdsch_v[4]), atomic_load(&g_pdsch_v[5]), atomic_load(&g_pdsch_v[6]), atomic_load(&g_pdsch_v[7]));
  k += snprintf(b + k, sizeof b - k, "meas_v=%u/%u/%u/%u/%u/%u/%u/%u/%u ", atomic_load(&g_meas_v[0]), atomic_load(&g_meas_v[1]),
                atomic_load(&g_meas_v[2]), atomic_load(&g_meas_v[3]), atomic_load(&g_meas_v[4]), atomic_load(&g_meas_v[5]),
                atomic_load(&g_meas_v[6]), atomic_load(&g_meas_v[7]), atomic_load(&g_meas_v[8]));
  k += snprintf(b + k, sizeof b - k, "p9=%u/%u/%u/%u/%u/%u/%u/%u p9_wait_max=%lld ord=%u/%u/%u/%u ", atomic_load(&g_p9[0]),
                atomic_load(&g_p9[1]), atomic_load(&g_p9[2]), atomic_load(&g_p9[3]), atomic_load(&g_p9[4]), atomic_load(&g_p9[5]),
                atomic_load(&g_p9[6]), atomic_load(&g_p9[7]), (long long)atomic_load(&g_p9_wait_max), atomic_load(&g_ord[0]),
                atomic_load(&g_ord[1]), atomic_load(&g_ord[2]), atomic_load(&g_ord[3]));
  k += rep_print(b + k, (int)sizeof b - k, 0);
  k += rep_print(b + k, (int)sizeof b - k, 1);
  k += snprintf(b + k, sizeof b - k, "ul_guard_us=%d ul_hold_us=%d ul_lead_ok=%d ul_prach_kept=%u ul_nopacer=%u ", atomic_load(&g_ul_guard_us),
                stats_hold_us(atomic_load(&g_hold_rd_us), atomic_load(&g_hold_us)), atomic_load(&g_lead_ok), atomic_load(&g_ul_prach_kept),
                atomic_load(&g_ul_nopacer)); /* ul_hold_us = the read-back H */
  k += snprintf(b + k, sizeof b - k, "ul_tab=%u ul_srs_tab=%u ul_noauth=%u xu_rows=%d ru=%d src=%d ctl_err=%u ul_kept=%u ra_hold=%d ", atomic_load(&g_ul_tab),
                atomic_load(&g_ul_srs_tab), atomic_load(&g_ul_noauth), atomic_load(&g_xu_rows), atomic_load(&g_ru_ok),
                atomic_load(&g_src_on), atomic_load(&g_ctl_err), atomic_load(&g_ul_kept), atomic_load(&g_ra_hold_st));
  if (g_ulpath) /* (knob off: line unchanged) */
    k += snprintf(b + k, sizeof b - k, "ulpath=%d ul_kept_skip=%u/%u/%u ", g_ulpath, atomic_load(&g_ul_kept_skip[0]),
                  atomic_load(&g_ul_kept_skip[1]), atomic_load(&g_ul_kept_skip[2]));
  if (g_fack_req && g_tp_stats70) { /* STATS words 64..71 (UCI lane, TB-event fork), deltas, decrease = reset */
    uint32_t w70[FKH_ST_WORDS_MAX];
    const int nw = g_tp_stats70(w70, FKH_ST_WORDS_MAX);
    if (nw > 0)
      ue_fab_fack_stats(g_fab, w70, nw);
  }
  k += ue_fab_summary(g_fab, b + k, (int)sizeof b - k);
  if (g_p9_fin && k < (int)sizeof b - 200)
    k += snprintf(b + k, sizeof b - k, " p9fin_us=%lld/%lld", atomic_load(&g_p9f_ns) / 1000, atomic_load(&g_p9f_max_ns) / 1000);
  if (g_fack_req && k < (int)sizeof b - 200)
    k += snprintf(b + k, sizeof b - k, " fack_on=%d fack_cap=%d fack_glue=%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u", fack_on(), atomic_load(&g_fk_cap), atomic_load(&g_fk_cnt[0]),
                  atomic_load(&g_fk_cnt[1]), atomic_load(&g_fk_cnt[2]), atomic_load(&g_fk_cnt[3]), atomic_load(&g_fk_cnt[4]),
                  atomic_load(&g_fk_cnt[5]), atomic_load(&g_fk_cnt[6]), atomic_load(&g_fk_cnt[7]), atomic_load(&g_fk_cnt[8]),
                  atomic_load(&g_fk_cnt[9]), atomic_load(&g_fk_cnt[10]), atomic_load(&g_fk_cnt[11]));
  if (g_fp_req && k < (int)sizeof b - 400) { /* F-PUSCH host counters (only when asked for) */
    k += snprintf(b + k, sizeof b - k, " fp_glue=%u/%u fp_shwait=%ld/%ld ", atomic_load(&g_fp_cnt[0]), atomic_load(&g_fp_cnt[1]),
                  atomic_load(&g_fp_shw_max), atomic_load(&g_fp_shw_n));
    k += fph_summary(&g_fph, b + k, (int)sizeof b - k);
    if (k < (int)sizeof b - 400) { /* the driver (live, epoch board / host, arm state, events, why not armed) */
      pthread_mutex_lock(&g_fp_mu);
      char aw[96]; /* why the board is not armed NOW, one token (the summary's why='...' was missed in SH) */
      fph_drv_armwhy(&g_fpd, aw, (int)sizeof aw);
      k += snprintf(b + k, sizeof b - k, " fp_armwhy=%s ", aw);
      k += fph_drv_summary(&g_fpd, b + k, (int)sizeof b - k);
      pthread_mutex_unlock(&g_fp_mu);
    }
    if (k < (int)sizeof b - 600)
      k += c1_stats(b + k, (int)sizeof b - k);
    if (k < (int)sizeof b - 200)
      k += aue_stats(b + k, (int)sizeof b - k);
    if (k < (int)sizeof b - 80)
      k += k32_stats(b + k, (int)sizeof b - k);
    if (k < (int)sizeof b - 120)
      k += s7_stats(b + k, (int)sizeof b - k);
    if (nr_pdcp_s9_stats && k < (int)sizeof b - 200)
      k += nr_pdcp_s9_stats(b + k, (int)sizeof b - k);
    if (openair0_txq_stats && k < (int)sizeof b - 60)
      k += openair0_txq_stats(b + k, (int)sizeof b - k);
  }
  if (g_fack_req && k < (int)sizeof b - 40) /* F0 stale n_bit cleared (own key: fack_glue keeps its 12 fields) */
    k += snprintf(b + k, sizeof b - k, " fack_f0stale=%u", atomic_load(&g_fk_cnt[12]));
  if (g_b6d_req && k < (int)sizeof b - 1700) /* the split's counters and histograms (only with UE_FAB_B6D_K1MIN set) */
    k += b6d_text(&g_b6d, b + k, (int)sizeof b - k);
  if (g_fp_req && k < (int)sizeof b - 700)
    k += h5_stats(b + k, (int)sizeof b - k);
  k += u5r_rej_text(b + k, (int)sizeof b - k); /* the verdict-5 reasons of the rectangle builder */
  /* PDCCH comparator classes + authority rules */
  if (k < (int)sizeof b - 64)
    k += snprintf(b + k, sizeof b - k, " dci_flagged=%u dci_to_cmp=%u pdcch_unsent_c=%u/%u/%u/%u ", ue_fab_counters(g_fab)->dci_flagged,
                  ue_fab_counters(g_fab)->dci_to_cmp, atomic_load(&g_pc_us[0]), atomic_load(&g_pc_us[1]), atomic_load(&g_pc_us[2]),
                  atomic_load(&g_pc_us[3]));
  if (g_pc && k < (int)sizeof b - 64)
    k += pc_summary(g_pc, b + k, (int)sizeof b - k);
  if (g_pa && k < (int)sizeof b - 64) {
    k += snprintf(b + k, sizeof b - k, " ");
    k += pa_summary(g_pa, b + k, (int)sizeof b - k);
  }
  if (g_pc && k < (int)sizeof b - 64) {
    pc_cnt_t pcc;
    char why[160];
    pc_get_counters(g_pc, &pcc);
    const int m = g_pc_audit ? PC_MODE_AUDIT : PC_MODE_SHADOW;
    uint64_t ncls = 0;
    for (int i = 0; i < PC_NCLS; i++)
      ncls += pcc.cls[m][i];
    const int live = !!(ue_fab_shadow(g_fab) & UE_FAB_PDCCH) || (g_pc_audit && (ue_fab_mask(g_fab) & UE_FAB_PDCCH));
    if (live || ncls) {
      const int ok = pc_judge(&pcc, m, 1, 0.001, why, sizeof why); /* per line: classes only */
      k += snprintf(b + k, sizeof b - k, " pc_rule=%s(%s)", ok ? "ok" : "FAIL", why);
    }
  }
  if (k < (int)sizeof b - 160)
    k += snprintf(b + k, sizeof b - k, " early_on=%d early_auto_off=%u early_tl_fail=%u tx_deadline_missed=%u tl_us=%d d_tb_us=%d meas_t_us=%d ncell_skip=%u",
                  g_early_on, atomic_load(&g_early_auto_off), atomic_load(&g_early_tl_fail), atomic_load(&g_txdl_miss), g_tl_us,
                  g_dtb_us, g_meas_t_us, atomic_load(&g_ncell_skip));
  if (g_rl && k < (int)sizeof b - 200) /* only with UE_FAB_DL_RECLOG (the line is unchanged without it) */
    k += rl_stats(g_rl, b + k, (int)sizeof b - k);
  if (g_rl && k < (int)sizeof b - 120)
    k += snprintf(b + k, sizeof b - k, " dlcfg=%u/%u/%u/%u canon=%d/%llu/%llu", atomic_load(&g_rl_ck[0]), atomic_load(&g_rl_ck[1]),
                  atomic_load(&g_rl_ck[2]), atomic_load(&g_rl_ck[3]), g_rl_canon_on, (unsigned long long)g_rl_canon.n_reset, (unsigned long long)g_rl_canon.n_filled);
  if (k < (int)sizeof b - 200) /* only with UE_FAB_R5PC / UE_FAB_DL_RECLOG_PC */
    k += r5pc_stats(b + k, (int)sizeof b - k);
  if (k < (int)sizeof b - 200) /* only with UE_FAB_DL_RECLOG_K1 */
    k += k1log_stats(b + k, (int)sizeof b - k);
  if (k < (int)sizeof b - 200) /* only with UE_FAB_DL_RECLOG_UL */
    k += ullog_stats(b + k, (int)sizeof b - k);
  if (k < (int)sizeof b - 200) /* only with UE_FAB_UL2S */
    k += ul2s_glue_stats(b + k, (int)sizeof b - k);
  if (k < (int)sizeof b - 300) /* only with UE_FAB_UL2A */
    k += ul2a_glue_stats(b + k, (int)sizeof b - k);
  if (wd_hold() && k < (int)sizeof b - 48) /* only with UE_FAB_WD_HOLD (the line is unchanged without it) */
    k += snprintf(b + k, sizeof b - k, " wd_hold=1 early_hold=%u", atomic_load(&g_early_hold));
  if (g_e_summary && k < (int)sizeof b - 64) {
    k += snprintf(b + k, sizeof b - k, " | early ");
    k += g_e_summary(b + k, (int)sizeof b - k);
  }
  k += c6_stats(b + k, (int)sizeof b - k);
  if (g_tp_counters && k < (int)sizeof b - 8) {
    k += snprintf(b + k, sizeof b - k, " | tp ");
    k += (int)strlen(b + k); /* g_tp_counters' return value is not its length in every plugin */
  }
  if (g_comp_ev && k < (int)sizeof b - 400)
    k += cw_fmt(b + k, (int)sizeof b - k, !strcmp(what, "END"));
  if (ue_fab_ct_on && k < (int)sizeof b - 800)
    k += ct_fmt(b + k, (int)sizeof b - k, !strcmp(what, "END"));
  { /* the PDSCH job compiler in use (UE_FAB_JOBC_FAST) and its counters */
    uint64_t v[4];
    ue_fab_jobc_stats(v);
    if (k < (int)sizeof b - 160)
      k += snprintf(b + k, sizeof b - k, " | jobc fast=%d g20=%llu u5=%llu chk=%llu diff=%llu", ue_fab_jobc_mode(),
                    (unsigned long long)v[0], (unsigned long long)v[1], (unsigned long long)v[2], (unsigned long long)v[3]);
  }
  if (g_sc_on && k < (int)sizeof b - 1600)
    k += sc_fmt(b + k, (int)sizeof b - k);
  if (g_pbcha_on && k < (int)sizeof b - 400)
    k += pbcha_fmt(b + k, (int)sizeof b - k);
  if (g_tbl && k < (int)sizeof b - 400)
    k += tbl_stats(g_tbl, b + k, (int)sizeof b - k);
  if (g_tblx && k < (int)sizeof b - 300) {
    const int q = snprintf(b + k, sizeof b - k, " | tblogx rec %llu drop %llu wrap %llu werr %llu; with record %llu meas joined %llu"
                           " record-no-meas %llu clamp %llu incons %llu",
                           (unsigned long long)atomic_load(&g_tblx_n[0]), (unsigned long long)atomic_load(&g_tblx->n_drop),
                           (unsigned long long)atomic_load(&g_tblx->n_wrap), (unsigned long long)atomic_load(&g_tblx->n_werr),
                           (unsigned long long)atomic_load(&g_tblx_n[1]), (unsigned long long)atomic_load(&g_tblx_n[2]),
                           (unsigned long long)atomic_load(&g_tblx_n[3]), (unsigned long long)atomic_load(&g_tblx_n[4]),
                           (unsigned long long)atomic_load(&g_tblx_n[5]));
    k += q < 0 ? 0 : q < (int)sizeof b - k ? q : (int)sizeof b - k - 1;
  }
  if (g_r5s2_on && k < (int)sizeof b - 400)
    k += ue_r5s2_stats(b + k, (int)sizeof b - k);
  if (g_r5s2_on && k < (int)sizeof b - 200) /* the knob's value is in the token */
    k += ue_dmir_stats(b + k, (int)sizeof b - k);
  /* stdout directly (as the plugin's own lines): one grep-able line, also from the exit path */
  printf("%s\n", b);
  fflush(stdout);
  if (g_shlog)
    fflush(g_shlog);
  if (g_mlog)
    fflush(g_mlog);
}

/* the completion thread (P8 / P9): SCHED_FIFO when allowed; CPU from UE_FAB_CPU (default: no pinning) */
/* the writer of the uplink comparison log - ue_fab's line ring to the MEAS log, never on an RT / TX path (SCHED_OTHER, on the completion
  thread's core: that FIFO thread sleeps 20 us per loop) */
/* UE_FAB_TBLOG=<file> (relative = the run directory), UE_FAB_TBLOG_MB (ring file bound, default 64, 1..2048),
  UE_FAB_TBLOG_CELLS (queue cells, default 65536). Records: executables/ue_fab_tblog.h; Producers never do file
  I/O; rfsoc_fablog writes the file every 20 ms. */
_Static_assert(PC_US_HOSTLATE == TBL_PC_HOSTLATE, "tblog: PC_US_HOSTLATE");
static int64_t tbl_real_us(void)
{
  struct timespec t;
  clock_gettime(CLOCK_REALTIME, &t);
  return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}
static void tbl_res_cb(void *ctx, const ue_fab_tbres_t *x) /* the core's result (completion thread / resync caller) */
{
  (void)ctx;
  tbl_t *l = g_tbl;
  if (!l)
    return;
  tbl_rec_t r;
  tbl_tb_result(l, x, &r);
  const int64_t t = now_us();
  const int dropped = tbl_push(l, &r, t);
  tbl_t *lx = g_tblx;
  if (lx) { /* the v2 sidecar record of the same TB (joined by the TB record's seq) */
    tbl_rec_t rx;
    int ne, cl, inc;
    tbl_tbx_result(x, &r, dropped ? 0 : r.h.seq, &rx, &ne, &cl, &inc);
    tbl_push(lx, &rx, t);
    atomic_fetch_add_explicit(&g_tblx_n[0], 1, memory_order_relaxed);
    if (x->have_rec == 1) {
      atomic_fetch_add_explicit(&g_tblx_n[1], 1, memory_order_relaxed);
      if (!x->meas)
        atomic_fetch_add_explicit(&g_tblx_n[3], 1, memory_order_relaxed);
    }
    if (x->meas)
      atomic_fetch_add_explicit(&g_tblx_n[2], 1, memory_order_relaxed);
    if (cl)
      atomic_fetch_add_explicit(&g_tblx_n[4], 1, memory_order_relaxed);
    if (inc)
      atomic_fetch_add_explicit(&g_tblx_n[5], 1, memory_order_relaxed);
  }
}
static void tbl_init(void)
{
  const char *e = getenv("UE_FAB_TBLOG");
  if (g_tbl || !e || !*e)
    return;
  const char *m = getenv("UE_FAB_TBLOG_MB"), *c = getenv("UE_FAB_TBLOG_CELLS");
  long mb = m ? atol(m) : 64;
  if (mb < 1 || mb > 2048) {
    LOG_E(PHY, "[ue_fab] UE_FAB_TBLOG_MB=%s outside 1..2048: 64\n", m);
    mb = 64;
  }
  const long cells = c && atol(c) >= 1024 && atol(c) <= (1 << 20) ? atol(c) : 65536;
  tbl_t *l = tbl_open(e, (uint64_t)mb << 20, (uint32_t)cells, now_us(), tbl_real_us(), 0);
  if (!l) {
    LOG_E(PHY, "[ue_fab] cannot open UE_FAB_TBLOG %s: off\n", e);
    return;
  }
  g_tbl = l;
  LOG_I(PHY, "[ue_fab] UE_FAB_TBLOG=%s ring file %u bytes (%u records of %u B), queue %u cells; per-TB DL results + PDCCH jobs "
             "not sent + CSI PUCCH occasions\n", e, l->max_bytes, (l->max_bytes - l->hdr_bytes) / TBL_REC, TBL_REC, l->n);
  /* UE_FAB_TBLOGX=<file> (needs UE_FAB_TBLOG), UE_FAB_TBLOGX_MB (default 64, 1..2048); queue = the main file's */
  const char *ex = getenv("UE_FAB_TBLOGX");
  if (!ex || !*ex)
    return;
  const char *mx = getenv("UE_FAB_TBLOGX_MB");
  long mbx = mx ? atol(mx) : 64;
  if (mbx < 1 || mbx > 2048) {
    LOG_E(PHY, "[ue_fab] UE_FAB_TBLOGX_MB=%s outside 1..2048: 64\n", mx);
    mbx = 64;
  }
  tbl_t *lx = tbl_open_v(ex, (uint64_t)mbx << 20, (uint32_t)cells, l->t0, tbl_real_us(), 0, TBL_FMAGIC_X, TBL_VER_X);
  if (!lx) {
    LOG_E(PHY, "[ue_fab] cannot open UE_FAB_TBLOGX %s: off\n", ex);
    return;
  }
  g_tblx = lx;
  LOG_I(PHY, "[ue_fab] UE_FAB_TBLOGX=%s (second log, type 4 TBX v2: level / log2_maxh / it_sum / nvar / delay peak per DMRS "
             "symbol, joined by the TB record's seq) ring file %u bytes, queue %u cells\n", ex, lx->max_bytes, lx->n);
}
/* UE_thread, P7: the DCI side of one codeword (before the registration); act OAI and no job: a P7-only TB record */
static void tbl_p7_note(const UE_nr_rxtx_proc_t *proc, const nr_phy_data_t *pd, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p,
                        const NR_UE_DLSCH_t *d, int c, int pid, int ndi, int ndi_job, int act, int verdict, int want, int64_t t_job)
{
  tbl_t *l = g_tbl;
  const int pci = (proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20;
  const int64_t T = g_slot_Tus[pci];
  tbl_p7_t v;
  memset(&v, 0, sizeof v);
  const PHY_VARS_NR_UE *ue = g_ue;
  const int rnd = ue && pid >= 0 && pid < NR_MAX_HARQ_PROCESSES ? ue->dl_harq_processes[c & 1][pid].DLround : 0;
  v.mcs = d->cw_info.mcs, v.qm = d->cw_info.qamModOrder;
  v.mtab_nl = (uint8_t)((p->mcs_table & 3) | (d->cw_info.Nl & 7) << 2 | (c & 1) << 5);
  v.rv_nd = (uint8_t)((d->cw_info.rv & 3) | (ndi ? 4 : 0) | (ndi_job ? 8 : 0) | (rnd > 7 ? 7 : rnd < 0 ? 0 : rnd) << 4);
  v.rnti_type = (uint8_t)d->rnti_type, v.k1 = (uint8_t)p->k1_feedback, v.nprb = p->number_rbs;
  v.sym = (uint8_t)((p->start_symbol & 15) | (p->number_symbols & 15) << 4);
  v.p8 = (uint8_t)act, v.verdict = tbl_u8(verdict);
  int csi = pd->csiim_vars.active == 1;
  for (int res = 0; res < MAX_CSI_RES_SLOT; res++)
    csi |= pd->csirs_vars[res].active == 1;
  v.cls = (uint8_t)((g_sc_on ? (t_sc_cls & 15) : 15) | (csi ? 16 : 0));
  v.pc_sent = g_pc_sent[pci] ? 1 : 0, v.pc_cause = (uint8_t)(g_pc_cause[pci] < 0 ? 0xFF : g_pc_cause[pci]);
  const int pc_job = g_pc_sent[pci] || g_pc_cause[pci] >= 0; /* this slot built a PDCCH job (g_pc_tsend is not reset) */
  v.t_pc = T && pc_job ? tbl_s16(g_pc_tsend[pci] - T) : TBL_NONE16;
  v.t_job = T ? tbl_s16(t_job - T) : TBL_NONE16;
  v.T_us = T;
  atomic_store_explicit(&g_tbl_rxf, (proc->hfn_rx & 63) << 10 | (proc->frame_rx & 1023), memory_order_relaxed);
  tbl_p7_put(l, proc->frame_rx, proc->nr_slot_rx, c, pid, &v);
  if (act == UE_FAB_P8_OAI && !want) {
    tbl_rec_t r;
    memset(&r, 0, sizeof r);
    r.h.type = TBL_T_TB;
    r.h.frame = (uint16_t)((proc->frame_rx & 1023) | (proc->hfn_rx & 63) << 10);
    r.h.slot = (uint8_t)proc->nr_slot_rx;
    r.u.tb.pid = (uint8_t)pid, r.u.tb.act = 0, r.u.tb.tbs = d->cw_info.TBS;
    r.u.tb.fc = r.u.tb.reason = r.u.tb.C = r.u.tb.cbf = r.u.tb.it_max = 0xFF;
    r.u.tb.t_rec = r.u.tb.t_fin = TBL_NONE16;
    tbl_tb_p7(&r, &v);
    r.u.tb.mtab_nl = v.mtab_nl;
    tbl_push(l, &r, now_us());
  }
}
/* UE_thread, ue_fab_pre: a PDCCH job of the slot that was not sent */
static void tbl_pc_note(const UE_nr_rxtx_proc_t *proc, int cause, int verdict, int nss, uint32_t tag, int64_t T_us, int64_t t)
{
  tbl_rec_t r;
  memset(&r, 0, sizeof r);
  r.h.type = TBL_T_PC;
  r.h.frame = (uint16_t)((proc->frame_rx & 1023) | (proc->hfn_rx & 63) << 10);
  r.h.slot = (uint8_t)proc->nr_slot_rx;
  r.h.cls = (uint8_t)(g_sc_on ? (t_sc_cls & 15) : 15);
  r.u.pc.cause = (uint8_t)cause, r.u.pc.verdict = tbl_u8(verdict), r.u.pc.nss = (uint8_t)nss, r.u.pc.tag = tag;
  r.u.pc.t_send = T_us ? tbl_s16(t - T_us) : TBL_NONE16;
  atomic_store_explicit(&g_tbl_rxf, (proc->hfn_rx & 63) << 10 | (proc->frame_rx & 1023), memory_order_relaxed);
  tbl_push(g_tbl, &r, t);
}
/* OAI's MAC (nr_ue_configure_pucch, under if_mutex): a PUCCH occasion carrying CSI (ue_fab_hooks.h) */
void ue_fab_tblog_uci(int frame, int slot, int fmt, int n_harq, uint32_t ack, int n_sr, int sr, int p1_bits, uint64_t p1, int ri,
                      int i2, int i2_meas, int cqi)
{
  tbl_t *l = g_tbl;
  if (!l)
    return;
  static int last_frame = -1, last_slot = -1, nrep;
  nrep = frame == last_frame && slot == last_slot ? nrep + 1 : 1;
  last_frame = frame, last_slot = slot;
  tbl_rec_t r;
  memset(&r, 0, sizeof r);
  r.h.type = TBL_T_UCI;
  int hfn = 0; /* the TX frame's hfn from UE_thread's latest RX frame (TX runs ahead: a TX frame far below it is the next hfn) */
  const int rxf = atomic_load_explicit(&g_tbl_rxf, memory_order_relaxed);
  if (rxf >= 0) {
    hfn = rxf >> 10;
    if ((frame & 1023) < (rxf & 1023) - 512)
      hfn++;
    else if ((frame & 1023) > (rxf & 1023) + 512)
      hfn--;
  }
  r.h.frame = (uint16_t)((frame & 1023) | (hfn & 63) << 10);
  r.h.slot = (uint8_t)slot;
  r.h.cls = 15;
  r.u.uci.fmt = (uint8_t)fmt, r.u.uci.n_harq = tbl_u8(n_harq), r.u.uci.n_sr = tbl_u8(n_sr), r.u.uci.sr = (uint8_t)sr;
  r.u.uci.p1_bits = tbl_u8(p1_bits), r.u.uci.ri = tbl_u8(ri), r.u.uci.i2 = tbl_u8(i2), r.u.uci.i2_meas = tbl_u8(i2_meas);
  r.u.uci.cqi = tbl_u8(cqi), r.u.uci.nrep = tbl_u8(nrep), r.u.uci.ack = ack, r.u.uci.p1 = p1;
  tbl_push(l, &r, now_us());
}

static pthread_t g_log_thr;
static atomic_int g_log_run;
static void *fablog(void *arg)
{
  (void)arg;
  pthread_setname_np(pthread_self(), "rfsoc_fablog");
  const char *c = getenv("UE_FAB_CPU");
  if (c) {
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(atoi(c), &s);
    pthread_setaffinity_np(pthread_self(), sizeof(s), &s);
  }
  while (atomic_load(&g_log_run)) {
    if (g_mlog) /* the thread also runs for UE_FAB_DL_RECLOG alone */
      ue_fab_log_drain(g_fab);
    if (g_rl)
      rl_drain(g_rl);
    if (g_tbl) /* the queued records to the ring file (the only file I/O of UE_FAB_TBLOG) */
      tbl_drain(g_tbl);
    if (g_tblx) /* the v2 sidecar */
      tbl_drain(g_tblx);
    ue_r5s2_poll_file(); /* the stage's attach / detach file (never on UE_thread) */
    ul2a_pre_detach();
    ul2s_poll_map(); /* the UL-2 area (never on UE_thread) */
    ul2a_poll_map(); /* the authority area (UE_FAB_UL2A only) */
    usleep(20000);
  }
  return NULL;
}
static void *completion(void *arg)
{
  (void)arg;
  struct sched_param sp = {.sched_priority = 40};
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
    LOG_W(PHY, "[ue_fab] completion thread: no SCHED_FIFO\n");
  const char *c = getenv("UE_FAB_CPU");
  if (c) {
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(atoi(c), &s);
    pthread_setaffinity_np(pthread_self(), sizeof(s), &s);
  }
  int64_t t_stats = now_us() + (int64_t)g_stats_s * 1000000;
  if (g_comp_ev && !g_spin) { /* event-driven (same work per pass, in the same order, as the poll loop below) */
    int64_t due_prev = 0;     /* the wake-up time of the last sleep (lateness of a timeout wake-up) */
    /* the deadline wake-ups are timers: no slack (a SCHED_FIFO thread has none; this also covers a run without RT rights,
       where the default 50 us would delay every deadline NACK; measured on x86 in test_g20_cw C) */
    prctl(PR_SET_TIMERSLACK, 1UL, 0, 0, 0);
    while (atomic_load(&g_run)) {
      const uint32_t s = cw_begin(&g_cw);
      const int64_t c0 = thr_cpu_ns();
      const int64_t t = now_us();
      const int nf = ue_fab_poll(g_fab, t);
      if (g_pc)
        pc_drain(g_pc, g_plog, g_plog_all);
      if (g_pa)
        pa_stats_poll(g_pa, g_tp_stats_words, !!((ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) & UE_FAB_PDCCH), g_stats_ms, t);
      if (g_stats_s > 0 && t >= t_stats) {
        stats_line("STATS");
        t_stats = t + (int64_t)g_stats_s * 1000000;
      }
      /* the next wake-up: the core's earliest due time, the STATS line, the cap (pa_stats_poll's 100 ms and the comparator
         drain are within the cap's jitter) */
      const int64_t t1 = now_us();
      int64_t w = ue_fab_next_due(g_fab), cap = t1 + g_comp_cap_us;
      if (g_stats_s > 0 && t_stats < w)
        w = t_stats;
      if (cap < w)
        w = cap;
      if (w <= t && !nf) { /* was due at the poll's own time and nothing finished: never spin (the poll loop's 20 us) */
        atomic_fetch_add_explicit(&g_cw.guard, 1, memory_order_relaxed);
        w = t1 + 20;
      }
      g20h_add(&g_cw_busy, (thr_cpu_ns() - c0 + 500) / 1000);
      if (w <= t1)
        continue; /* more is due now: poll again (cw_begin re-reads seq) */
      due_prev = w;
      if (cw_sleep(&g_cw, s, w) == 1)
        g20h_add(&g_cw_late, now_us() - due_prev);
    }
    return NULL;
  }
  while (atomic_load(&g_run)) {
    const int64_t t = now_us();
    ue_fab_poll(g_fab, t);
    /* the comparator's finished slots -> UE_FAB_SH_PLOG; the board's STATS -> the PDCCH lane-dead sign */
    if (g_pc)
      pc_drain(g_pc, g_plog, g_plog_all);
    if (g_pa)
      pa_stats_poll(g_pa, g_tp_stats_words, !!((ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) & UE_FAB_PDCCH), g_stats_ms, t);
    if (g_stats_s > 0 && t >= t_stats) {
      stats_line("STATS");
      t_stats = t + (int64_t)g_stats_s * 1000000;
    }
    if (!g_spin)
      usleep(20);
  }
  return NULL;
}

/* ---------------------------------------------------------------- P6: the gate */
/* ---------------------------------------------------------------- F-ACK. UE_FAB bit 64 asks for F-ACK: the board
  (ue_fack) decides the HARQ-ACK bit of every PDSCH it decodes. In force only while PDSCH and UL are both in
  authority and the UL is fabric-only (UE_FAB_UL_COVER=0): fack_on(). Off the
  default: bit 64 not set) nothing below runs: no thread, no message, no register write, every hook returns "not F-ACK". */
/* ue_fack's epoch has NO fabric REG_WRITE id. rfsoc_fabctl writes it with the daemon's REGW on the 1G control link
  and waits for the reply; F-ACK is in force only while that acknowledged epoch is the core's and the daemon
  configured ue_fack on (U9STATE fack_en=1). */
static atomic_int g_fk_ep_want = -1;   /* the epoch the board must hold (-1: none asked yet) */
static atomic_int g_fk_ep_on = -1;     /* ... acknowledged by the daemon */
static atomic_int g_fk_en_board;
static int g_fack_miss_us = 3000;         /* UE_FAB_FACK_MISS_US: the "missing" backstop of an F-ACK TB */
static fkh_cb_t g_fkcb;                   /* the codebook's pending positions per PUCCH occasion */
static atomic_int g_fk_nowait[2 * 20];    /* per RX slot: 1 + frame * 20 + slot when dlsch[0] is an F-ACK TB (no TX wait) */
static atomic_uint g_fk_seq;              /* UCI_JOB host sequence */
static __thread struct { int valid, cw, pid, frame, slot; uint32_t tag; } t_fk_claim; /* MAC thread: the last pending claim */
static atomic_llong g_fk_cap_t;   /* last capability poll (us) */
static int fack_cap(void)
{
  if (atomic_load(&g_fk_cap)) return 1;
  const int64_t t = now_us();
  if (!g_tp_stats70 || t - atomic_load(&g_fk_cap_t) < 100000) return 0;
  atomic_store(&g_fk_cap_t, t);
  uint32_t w[FKH_ST_WORDS_MAX];
  if (g_tp_stats70(w, FKH_ST_WORDS_MAX) >= FKH_ST_WORDS_V11) {
    atomic_store(&g_fk_cap, 1);
    LOG_I(PHY, "[fack] the board has ue_fack (STATS record of >= %d words): F-ACK can be in force\n", FKH_ST_WORDS_V11);
  }
  return atomic_load(&g_fk_cap);
}
/* F-ACK in force: asked for, PDSCH and UL in authority, fabric-only UL, the board has ue_fack, mu 1 */
static int fack_on(void)
{
  return g_fack_req && g_fab && (ue_fab_mask(g_fab) & UE_FAB_PDSCH) && (ue_fab_mask(g_fab) & UE_FAB_UL) && !g_ul_cover
         && (!g_fabsrc || atomic_load(&g_src_on) == 1) && g_ue && g_ue->frame_parms.slots_per_frame == 20 && fack_cap()
         && atomic_load(&g_fk_en_board) == 1 && atomic_load(&g_fk_ep_on) == (ue_fab_epoch(g_fab) & 0xFF);
}
static void fack_epoch_write(void) /* the board's epoch = the host's tag epoch (before the first UCI_JOB of the epoch) */
{
  if (g_fack_req && g_fab)
    atomic_store(&g_fk_ep_want, ue_fab_epoch(g_fab) & 0xFF); /* rfsoc_fabctl writes it (REGW, 1G) and acknowledges */
}
/* nr-ue.c (UE_dl_preprocessing): 1 = this RX slot's dlsch[0] is decided by the board: no tx_wait_for_dlsch increment */
int ue_fab_fack_nowait(int frame, int slot)
{
  if (!g_fack_req) return 0;
  return atomic_load(&g_fk_nowait[(frame & 1) * 20 + slot % 20]) == 1 + (frame & 1023) * 20 + slot;
}
/* OAI's update_harq_status (under if_mutex): 0 = do NOT write the HARQ status of this entry. The SDU still goes up. */
int ue_fab_fack_dlv_ok(int ul_frame, int ul_slot)
{
  if (!t_fk_dlv.on || ((ul_frame & 1023) == t_fk_dlv.frame && ul_slot == t_fk_dlv.slot)) return 1;
  atomic_fetch_add(&g_fk_cnt[10], 1);
  return 0;
}
/* MAC get_downlink_ack: begin / claim / pos / drop / end of one occasion */
void ue_fab_fack_cb_begin(int frame, int slot)
{
  t_fk_claim.valid = 0;
  if (fack_on()) fkh_cb_begin(&g_fkcb, frame, slot);
}
/* an entry without a decode result: 1 = its TB is board-decided and still open (bind it, its bit stays 0 in OAI's payload),
   2 = board-decided and already decided by the host's record (*ack = the constant), 0 = not F-ACK (OAI's NACK, as before) */
int ue_fab_fack_cb_claim(int frame, int slot, int cw, int pid, int *ack)
{
  t_fk_claim.valid = 0;
  if (!fack_on()) return 0;
  uint32_t tag;
  int pf, ps, a;
  const int r = ue_fab_fack_lookup(g_fab, cw, pid, frame, slot, &tag, &pf, &ps, &a);
  if (t_b6d_pass && r == 0)
    b6d_sw_claim(&g_b6d, cw, pid); /* not board-decided, undecoded at its UCI pass: OAI's NACK ( (d)), by its K1 */
  if (r == 1) {
    t_fk_claim.valid = 1, t_fk_claim.cw = cw, t_fk_claim.pid = pid, t_fk_claim.frame = pf, t_fk_claim.slot = ps, t_fk_claim.tag = tag;
  } else if (r == 2)
    *ack = a > 0;
  return r;
}
/* the last claim took codebook index idx (a clean, unique position) */
void ue_fab_fack_cb_pos(int frame, int slot, int idx)
{
  if (!t_fk_claim.valid) return;
  t_fk_claim.valid = 0;
  fkh_cb_pend(&g_fkcb, frame, slot, idx, t_fk_claim.tag, t_fk_claim.frame, t_fk_claim.slot, t_fk_claim.pid);
}
void ue_fab_fack_cb_drop(int frame, int slot, int idx)
{
  t_fk_claim.valid = 0;
  if (g_fack_req) fkh_cb_drop(&g_fkcb, frame, slot, idx);
}
void ue_fab_fack_cb_end(int frame, int slot, int n_harq, int two_tb)
{
  t_fk_claim.valid = 0;
  if (fack_on()) fkh_cb_end(&g_fkcb, frame, slot, n_harq, two_tb);
}
/* nr_ue_configure_pucch, F0 (dedicated or common): OAI's m_CS inputs, for the board's LUT */
static struct { int frame, slot, n_harq, n_sr, ack, sr; } g_fk_f0[2 * 20];
void ue_fab_fack_f0(int frame, int slot, int n_harq, int n_sr, int ack_payload, int sr_payload)
{
  if (!g_fack_req) return;
  g_fk_f0[(frame & 1) * 20 + slot % 20] = (typeof(g_fk_f0[0])){frame & 1023, slot, n_harq, n_sr, ack_payload, sr_payload};
}
/* update_harq_status, Msg4: the occasion of this Msg4 was already served by get_downlink_ack (fb_done) with F-ACK in
   force: its position is on air through the UCI_JOB, so OAI's late ra_pucch (a second PUCCH) is not built */
int ue_fab_fack_msg4_skip(void)
{
  const int s = fack_on();
  if (s) atomic_fetch_add(&g_fk_cnt[9], 1);
  return s;
}
/* P10: the slot's PUCCH leaves the main job (ue_ul_job 1.3 refuses a 0x43 in F-ACK mode) and becomes a UCI_JOB with
  its pending bits bound. Returns 1 when a UCI_JOB is ready in *u (sent with the main job), else 0. */
static int fack_p10(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, fapi_nr_ul_config_request_pdu_t *pdus, u7c_opt_t *opt,
                    int *n, fkh_uci_t *u)
{
  const int frame = proc->frame_tx, slot = proc->nr_slot_tx;
  fkh_pend_t pend[FKH_NPEND];
  int n_harq = 0;
  const int np = fkh_cb_take(&g_fkcb, frame, slot, pend, FKH_NPEND, &n_harq);
  int k = -1, k2 = 0;
  for (int i = 0; i < *n; i++)
    if (pdus[i].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUCCH) {
      if (k < 0)
        k = i;
      else
        k2++;
    }
  if (k < 0) {
    if (np) atomic_fetch_add(&g_fk_cnt[2], 1);
    return 0;
  }
  if (k2) { /* a second PUCCH: never with OAI (OAI multiplexes one per slot); OAI's pending bits are 0 = NACK */
    atomic_fetch_add(&g_fk_cnt[3], 1);
    return 0;
  }
  const fapi_nr_ul_config_pucch_pdu pc = pdus[k].pucch_config_pdu;
  memset(u, 0, sizeof(*u));
  int fr = 0;
  if (u7c_pucch(&g_cell.ul, &pc, &opt[k], slot, u->w, &fr) || fr) {
    atomic_fetch_add(&g_fk_cnt[4], 1);
    return 0;
  }
  u->frame = frame & 1023, u->slot = slot, u->s_b = pc.start_symbol_index;
  u->seq = (int)(atomic_fetch_add(&g_fk_seq, 1) & 0xFFFF);
  u->off = fkh_off(u->s_b, ue->N_TA_offset, ue->timing_advance, ue->frame_parms.samples_per_subframe * 1000.0);
  if (pc.format_type == 0) { /* F0: the payload the board writes into = OAI's ack payload; the LUT from OAI's m_CS inputs */
    const typeof(g_fk_f0[0]) q = g_fk_f0[(frame & 1) * 20 + slot % 20];
    if (q.frame != (frame & 1023) || q.slot != slot || fkh_f0_mcs(q.n_harq, q.n_sr, q.ack, q.sr) != pc.mcs) {
      atomic_fetch_add(&g_fk_cnt[8], 1); /* no / other m_CS inputs: never guess an F0 sequence */
      return 0;
    }
    u->lut = fkh_f0_lut(q.n_harq, q.n_sr, q.sr);
    u->w[1] = (u->w[1] & ~0xFFFFFFFFull) | (uint32_t)q.ack;
    fack_f0_nbit_fix(u);
  }
  for (int i = 0; i < np && u->nb < FKH_NB; i++)
    u->b[u->nb++] = (fkh_bind_t){.tag = pend[i].tag, .frame = pend[i].frame, .slot = pend[i].slot, .pid = pend[i].pid & 31,
                                 .pos = fkh_pos(n_harq, pend[i].idx), .src = FKH_SRC_BOUND};
  const int r = fkh_uci_check(u, 61440);
  if (r) {
    atomic_fetch_add(&g_fk_cnt[5], 1);
    ue_fab_fack_uci_fmt(g_fab);
    LOG_W(PHY, "[fack] %d.%d UCI_JOB refused by the host check (%s): the PUCCH stays in the main job\n", frame, slot, fkh_fmt_name(r));
    return 0;
  }
  /* built: the PUCCH leaves the main job (ue_ul_job 1.3 refuses a 0x43 in F-ACK mode) */
  for (int i = k + 1; i < *n; i++) pdus[i - 1] = pdus[i], opt[i - 1] = opt[i];
  (*n)--;
  return 1;
}
static int fack_send_uci(const fkh_uci_t *u)
{
  uint64_t w[FKH_UCI_MAXW];
  const int nw = fkh_uci_pack(u, w, FKH_UCI_MAXW, 61440);
  if (nw <= 0 || !g_tp.send) return 0;
  u9w_t st[FKH_UCI_MAXW];
  ue_fab_job_t j;
  memset(&j, 0, sizeof j);
  u9w_init(&j.w, st, FKH_UCI_MAXW);
  j.stage = 64 /* P2_FAB_UCI */, j.frame = u->frame, j.slot = u->slot, j.tag = (uint32_t)u->seq, j.lane_bits = 64;
  for (int i = 0; i < nw; i++) u9w_push(&j.w, w[i], i == nw - 1);
  if (g_tp.send(&g_tp, &j) != 0) {
    atomic_fetch_add(&g_fk_cnt[1], 1);
    return 0;
  }
  uint32_t tags[FKH_NB];
  int src[FKH_NB];
  for (int i = 0; i < u->nb; i++) tags[i] = u->b[i].tag, src[i] = u->b[i].src;
  ue_fab_fack_uci_sent(g_fab, u->seq, u->frame, u->slot, u->nb, tags, src);
  atomic_fetch_add(&g_fk_cnt[0], 1);
  return 1;
}

/* ---------------------------------------------------------------- the K1/K2 split. OAI's rx2tx split in two: the build-ahead B =
  rx2tx (4) for TX slot creation and everything the main build makes (PUSCH, PRACH, SRS, Msg3, k2 floor, TA); the
  K1 floor k1_min (UE_FAB_B6D_K1MIN, 2). A TX slot with UL symbols created while F-ACK is in force is OWNED: its
  main build (RX iteration s - B) leaves OAI's PUCCH scheduler out and sends a header-only main job if nothing else
  is in the slot; the UCI pass in RX iteration s - k1_min (after that iteration's DCIs and P7) calls OAI's PUCCH
  scheduler for s and sends the UCI_JOB. The pass's rules live in src/ue_b6d.c (b6d_pass_run, unit- and
  MAC-tested); this section only adapts them to OAI and the transport. A PDSCH with K1 < B never holds the TX
  barrier (increment and join skipped by one rule on its own K1). Off (the default): every hook gives OAI's
  answer = the F-ACK host exactly. */
int ue_split_mode(void); /* executables/ue_split.c: 0 = the unsplit UE (the K1/K2 split needs the MAC in this process) */
long ue_fab_b6d_k1_relief(void) { return b6d_k1_relief(&g_b6d); }
int ue_fab_b6d_noinc(int k1) { return b6d_short_count(&g_b6d, k1, B6D_C_NOINC); }
int ue_fab_b6d_nojoin(int k1, int site) { return b6d_short_count(&g_b6d, k1, site == 2 ? B6D_C_PHYJOIN : B6D_C_PHYJOIN_ERR); }
int ue_fab_b6d_in_pass(void) { return t_b6d_pass; }
static void stats_line(const char *what);
/* the "F-ACK out of force" policy: with the K1/K2 split every HARQ-ACK with K1 < B needs F-ACK; the gNB keeps sending K1 2 / 3,
  so the K1/K2 split cannot fall back by itself (a K1 < rx2tx DCI would assert in OAI). After UE_FAB_B6D_LOSS_MS without F-ACK
  in force (counted from cell_init, so "never came into force" is included): "stop" = SIGINT to the UE, "stay" =
  run degraded (every K1 < B ACK DTX, counted short_unowned / uci_lost) */
static void b6d_loss_act(void)
{
  LOG_E(PHY, "[b6d] F-ACK NOT in force for %d ms with B6d on: every HARQ-ACK with K1 < %d (Msg4 included) is lost. B6d cannot fall "
             "back by itself (the gNB keeps sending K1 %d): the DU must run its fallback conf (min_rxtxtime 4) and the UE run without "
             "UE_FAB_B6D_K1MIN. %s\n", g_b6d.loss_ms, g_b6d.build, g_b6d.k1_min,
        g_b6d_stop ? "STOPPING the UE (SIGINT: OAI's normal exit; UE_FAB_B6D_ON_LOSS=stay keeps it running degraded)"
                   : "UE_FAB_B6D_ON_LOSS=stay: running degraded");
  stats_line("B6D_LOSS");
  if (g_b6d_stop)
    kill(getpid(), SIGINT);
}
void ue_fab_b6d_tx_created(int frame, int slot, int tx_slot_type, int64_t ts)
{
  if (!g_b6d.on)
    return;
  const int fo = fack_on();
  int ul = tx_slot_type == NR_UPLINK_SLOT || tx_slot_type == NR_MIXED_SLOT; /* processSlotTX's own test */
  if (ul && g_ue)
    ul = is_ul_slot(slot, &get_mac_inst(g_ue->Mod_id)->frame_structure);
  b6d_tx_created(&g_b6d, frame, slot, ul, ul && fo, ts);
  if (g_fab && b6d_force(&g_b6d, fo, now_us())) /* the loss clock runs from cell_init (no DCI, no F-ACK before it) */
    b6d_loss_act();
}
int ue_fab_b6d_main_pucch(int frame, int slot) { return b6d_main_pucch(&g_b6d, frame, slot); }
void ue_fab_b6d_pass_decided(int frame, int slot) { b6d_pass_decided(&g_b6d, frame, slot); }
int ue_fab_b6d_msg4_late(int ul_frame, int ul_slot) { return b6d_msg4_late(&g_b6d, ul_frame, ul_slot); }
void ue_fab_b6d_dci(int cw, int pid, int k1, int ul_frame, int ul_slot) /* set_harq_status, under if_mutex */
{
  if (fph_probing)
    return; /* OAI's DCI path on the F-PUSCH probe shadow */
  if (!b6d_dci(&g_b6d, cw, pid, k1, ul_frame, ul_slot))
    return;
  static atomic_llong t_last; /* LOG_E the first 10, then 1 per second */
  const int64_t t = now_us();
  const uint32_t n = __atomic_load_n(&g_b6d.c[B6D_C_SHORT_UNOWNED], __ATOMIC_RELAXED);
  if (n <= 10 || t - atomic_load(&t_last) >= 1000000) {
    atomic_store(&t_last, t);
    LOG_E(PHY, "[b6d] DCI with K1 %d for %d.%d: the slot is not owned (F-ACK was not in force when it was created): this HARQ-ACK "
               "cannot go out (DTX; %u so far)\n", k1, ul_frame, ul_slot, n);
  }
}
/* the UCI_JOB of an owned slot = fack_p10's rules for one PUCCH (0x43 words from u7c_pucch, F0 payload = OAI's ack payload after
   the m_CS cross-check, binds at pos = n_harq - 1 - index), off from the TA / N_TA_offset the slot's main job used. 0 = ready */
static int b6d_uci_build(PHY_VARS_NR_UE *ue, int frame, int slot, const fapi_nr_ul_config_pucch_pdu *pc, int nta, int ta,
                         fkh_uci_t *u)
{
  fkh_pend_t pend[FKH_NPEND];
  int n_harq = 0;
  const int np = fkh_cb_take(&g_fkcb, frame, slot, pend, FKH_NPEND, &n_harq);
  memset(u, 0, sizeof(*u));
  const u7c_opt_t o = {.gain = ul_gain()};
  int fr = 0;
  if (u7c_pucch(&g_cell.ul, pc, &o, slot, u->w, &fr) || fr) {
    atomic_fetch_add(&g_fk_cnt[4], 1);
    return 1;
  }
  u->frame = frame & 1023, u->slot = slot, u->s_b = pc->start_symbol_index;
  u->seq = (int)(atomic_fetch_add(&g_fk_seq, 1) & 0xFFFF);
  u->off = fkh_off(u->s_b, nta, ta, ue->frame_parms.samples_per_subframe * 1000.0);
  if (pc->format_type == 0) {
    const typeof(g_fk_f0[0]) q = g_fk_f0[(frame & 1) * 20 + slot % 20];
    if (q.frame != (frame & 1023) || q.slot != slot || fkh_f0_mcs(q.n_harq, q.n_sr, q.ack, q.sr) != pc->mcs) {
      atomic_fetch_add(&g_fk_cnt[8], 1); /* no / other m_CS inputs: never guess an F0 sequence */
      return 2;
    }
    u->lut = fkh_f0_lut(q.n_harq, q.n_sr, q.sr);
    u->w[1] = (u->w[1] & ~0xFFFFFFFFull) | (uint32_t)q.ack;
    fack_f0_nbit_fix(u);
  }
  for (int i = 0; i < np && u->nb < FKH_NB; i++)
    u->b[u->nb++] = (fkh_bind_t){.tag = pend[i].tag, .frame = pend[i].frame, .slot = pend[i].slot, .pid = pend[i].pid & 31,
                                 .pos = fkh_pos(n_harq, pend[i].idx), .src = FKH_SRC_BOUND};
  const int r = fkh_uci_check(u, 61440);
  if (r) {
    atomic_fetch_add(&g_fk_cnt[5], 1);
    ue_fab_fack_uci_fmt(g_fab);
    LOG_W(PHY, "[b6d] %d.%d UCI_JOB refused by the host check (%s): the PUCCH is lost (DTX)\n", frame, slot, fkh_fmt_name(r));
    return 3;
  }
  return 0;
}
/* the adapters b6d_pass_run calls (UE_thread only) */
typedef struct {
  PHY_VARS_NR_UE *ue;
  fapi_nr_ul_config_pucch_pdu pc[2];
  fkh_uci_t u;
} b6d_ctx_t;
static void b6d_io_pass(void *c, int frame, int slot, b6d_pass_res_t *r)
{
  b6d_ctx_t *x = c;
  ue_fab_b6d_pass_info_t in = {.ifm_ns = -1};
  t_b6d_pass = 1;
  r->np = nr_ue_b6d_pucch_pass(x->ue->Mod_id, frame, slot, x->pc, 2, &in);
  t_b6d_pass = 0;
  r->s_b = r->np ? x->pc[0].start_symbol_index : 0, r->l_b = r->np ? x->pc[0].nr_of_symbols : 0;
  r->other = in.other, r->pusch_s = in.pusch_s, r->pusch_l = in.pusch_l, r->ifm_ns = in.ifm_ns;
}
static int b6d_io_fack_on(void *c) { (void)c; return fack_on(); }
static void b6d_io_ta(void *c, int *nta, int *ta)
{
  const b6d_ctx_t *x = c;
  *nta = x->ue->N_TA_offset, *ta = x->ue->timing_advance;
}
static int b6d_io_lead(void *c, int64_t ts, int *lead) /* as P10's lead_us: the stamp on the board counter - the board's now */
{
  const b6d_ctx_t *x = c;
  if (!g_tp_board_now || !g_tp_first_ts)
    return 0;
  const int64_t bn = g_tp_board_now(), ft = g_tp_first_ts();
  const double fsr = x->ue->frame_parms.samples_per_subframe * 1000.0;
  if (bn < 0 || ft < 0 || fsr <= 0)
    return 0;
  *lead = (int)((double)(ts + ft - bn) * 1e6 / fsr);
  return 1;
}
static int b6d_io_build(void *c, int frame, int slot, int nta, int ta)
{
  b6d_ctx_t *x = c;
  return b6d_uci_build(x->ue, frame, slot, &x->pc[0], nta, ta, &x->u);
}
static int b6d_io_send(void *c) { return fack_send_uci(&((b6d_ctx_t *)c)->u); }
static void b6d_io_release(void *c, int frame, int slot)
{
  (void)c;
  fkh_pend_t sink[FKH_NPEND];
  int nh;
  (void)fkh_cb_take(&g_fkcb, frame, slot, sink, FKH_NPEND, &nh);
}
static int64_t b6d_io_now(void *c) { (void)c; return now_us() * 1000; }
static b6d_ctx_t g_b6d_ctx;
static const b6d_io_t g_b6d_io = {.ctx = &g_b6d_ctx, .pucch_pass = b6d_io_pass, .fack_on = b6d_io_fack_on, .ta_now = b6d_io_ta,
                                  .lead_us = b6d_io_lead, .uci_build = b6d_io_build, .uci_send = b6d_io_send,
                                  .release = b6d_io_release, .now_ns = b6d_io_now};
/* UE_thread, RX iteration n, after UE_dl_preprocessing (DCIs, P7) and the RX slot's hand-over: the UCI pass of TX slot
  n + k1_min. It stays on UE_thread; the STATS histograms b6d_h_start / ifm / send / margin decide whether a
  dedicated thread is needed */
void ue_fab_b6d_uci_pass(void *uev, const void *procv)
{
  if (!g_b6d.on || !g_fab)
    return;
  const UE_nr_rxtx_proc_t *proc = procv;
  g_b6d_ctx.ue = uev;
  b6d_set_timing(&g_b6d, -1, -1, atomic_load(&g_ul_guard_us)); /* P10's late guard now (rfsoc_fabctl may have re-read D_ul) */
  int fs = 0, ss = 0;
  const int o = b6d_pass_run(&g_b6d, &g_b6d_io, proc->frame_rx, proc->nr_slot_rx, &fs, &ss);
  if (o == B6D_P_NOTHING || o == B6D_P_NONE || o == B6D_P_SENT)
    return;
  static uint32_t n_w; /* UE_thread only */
  if (n_w++ < 10 || n_w % 1000 == 0) {
    static const char *why[] = {[B6D_P_MULTI] = "more than one PUCCH", [B6D_P_LOST] = "F-ACK no longer in force",
                                [B6D_P_NOMAIN] = "the slot's main job was not sent",
                                [B6D_P_PREMAIN_LATE] = "before P10 and already below its late guard (the main job will be refused)",
                                [B6D_P_LATE_HOST] = "already later than t_b - d_uci", [B6D_P_FMT] = "refused by the host check",
                                [B6D_P_SENDFAIL] = "send failed"};
    LOG_W(PHY, "[b6d] %d.%d UCI pass: %s - no UCI_JOB, the PUCCH is DTX (%u so far)\n", fs, ss, why[o], n_w);
  }
}

static int fab_init(void)
{
  g_auth = env_mask("UE_FAB");
  g_shadow = env_mask("UE_FAB_SHADOW") & ~g_auth;
  if (!(g_auth | g_shadow))
    return 0; /* off: nothing looked up, no thread */
  { /* F-ACK asked for (UE_FAB bit 64); env_mask keeps bits 0-5 only, so bit 64 changes nothing else */
    const char *e = getenv("UE_FAB");
    const long v = e ? strtol(e, NULL, 0) : 0;
    g_fack_req = v > 0 && (v & 64) ? 1 : 0;
    g_fp_req = v > 0 && (v & 128) ? 1 : 0;  /* F-PUSCH asked for */
    if (g_fp_req) {
      const char *why = NULL;
      (void)fph_switch((unsigned)v, 0, 0, &why);
      fp_cfg_t z; /* the board's tables for OAI's config come later (field-map probe + daemon writes) */
      memset(&z, 0, sizeof z);
      fph_init(&g_fph, &z, NULL, 64 * 1024, 256 * 1024, 0, get_nrUE_params()->ue_capability_rx2tx); /* was 4 */
      fph_drv_init(&g_fpd, &g_fph, 27141);
      fph_chk_init(&g_fp_chk);
      c1_init();
      aue_init();
      k32_init();
      s7_init();
      g_tp_fp_ok = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_fp_ok");
      LOG_W(PHY, "[fpusch] F-PUSCH asked for (UE_FAB bit 128)%s%s: the hooks go live when F-ACK is in force, the board reports "
                 "fpusch_en=1 fpusch_mode=2 (authority) or 3 (shadow) and the plugin has the 0x1E / 0x1F transport (%s); arming "
                 "needs the daemon's tables for OAI's config: OAI's PUSCH path until then\n", g_fack_req ? "" : "; ",
            g_fack_req ? "" : why, g_tp_fp_ok ? "present" : "ABSENT: stays off");
      h5_init();
    }
    if (g_fack_req) {
      if ((e = getenv("UE_FAB_FACK_MISS_US")) && atoi(e) >= 3000)
        g_fack_miss_us = atoi(e);
      fkh_cb_init(&g_fkcb);
      g_tp_stats70 = (int (*)(uint32_t *, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_stats_wordsn");
      LOG_I(PHY, "[fack] F-ACK asked for (UE_FAB bit 64): in force while PDSCH and UL are in authority and the UL is fabric-only"
                 " (UE_FAB_UL_COVER=0); backstop %d us; epoch by REGW ue_fack.epoch (1G, rfsoc_fabctl)\n", g_fack_miss_us);
    }
  }
  ue_fab_tp_open_t open = (ue_fab_tp_open_t)dlsym(RTLD_DEFAULT, "ue_fab_tp_open");
  g_reg = (ue_fab_tp_reg_t)dlsym(RTLD_DEFAULT, "ue_fab_tp_reg");
  if (!open || open(&g_tp, tp_rx, NULL)) {
    LOG_E(PHY, "[ue_fab] UE_FAB=%d UE_FAB_SHADOW=%d but the radio plugin has no job transport (plugin 2.0): all stages off\n",
          g_auth, g_shadow);
    return 0;
  }
  signal(SIGUSR1, on_sigusr1);
  g_tp_counters = (int (*)(char *, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_counters");
  g_tp_rx_ns = (int64_t(*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_rx_ns");
  g_ctl = (ue_fab_tp_ctl_t)dlsym(RTLD_DEFAULT, "ue_fab_tp_ctl"); /* plugin 2.0 with the control pass-through */
  {
    void (*setcb)(void (*)(int, int, int, int64_t, const int16_t *, int)) = dlsym(RTLD_DEFAULT, "ue_fab_tp_set_ulcrc");
    g_tp_first_ts = (int64_t(*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_first_ts");
    g_tp_ul_gain = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_ul_gain_q10");
    g_tp_board_now = (int64_t(*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_board_now");
    g_tp_slip = (int (*)(int))dlsym(RTLD_DEFAULT, "ue_fab_tp_slip");
    g_tp_tx_adv = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_tx_adv");
    if (g_tp_ul_gain)
      LOG_I(PHY, "[ue_fab] UL PDU gain 0x%04x (Q6.10) = the plugin's RE uplink gain\n", ul_gain());
    else
      LOG_W(PHY, "[ue_fab] the plugin has no ue_fab_tp_ul_gain_q10: UL PDUs at gain 0x400 (unity), the plugin's tx_dgain is not "
                 "in the fabric's symbols\n");
    if (setcb)
      setcb(ulcrc_cb);
    else
      LOG_W(PHY, "[ue_fab] the plugin has no ue_fab_tp_set_ulcrc: no UL shadow comparison\n");
  }
  { /* UE_FAB_UL_COVER 1 - the pacer's ownership callback */
    const char *x;
    if ((x = getenv("UE_FAB_UL_COVER")))
      g_ul_cover = atoi(x);
    if ((x = getenv("UE_FAB_UL_PRACH_HOST")))
      g_ul_prach_host = atoi(x);
    {
      const char *u = getenv("UE_FAB_ULPATH");
      const int k = u && *u ? atoi(u) : 0;
      g_ulpath = ulpath_mode(k, g_ul_cover);
      if (k && !g_ulpath)
        LOG_W(PHY, "[ue_fab] UE_FAB_ULPATH=%s ignored (%s): the normal UL path\n", u,
              g_ul_cover ? "needs UE_FAB_UL_COVER=0" : "not 1 or 2");
      else if (g_ulpath)
        LOG_I(PHY, "[ue_fab] UE_FAB_ULPATH=%d: path (UE_FAB_UL_COVER 0) + the pacer's lead = the board's hold H "
                   "before merge; a slot the late guard keeps in OAI is NOT made by OAI (DTX) when it %s; PRACH slots in "
                   "authority: %s\n",
              g_ulpath, g_ulpath == 2 ? "is any slot" : "carries a PUSCH (PUCCH / SRS / PRACH-only kept slots stay in OAI)",
              ulpath_prach_host(g_ul_cover, g_ulpath, g_ul_prach_host) ? "kept in OAI (UE_FAB_UL_PRACH_HOST 1)" : "fabric (UE_FAB_UL_PRACH_HOST 0)");
    }
    void (*setown)(int (*)(int, int, int64_t)) = dlsym(RTLD_DEFAULT, "ue_fab_tp_set_ulown");
    g_tp_set_lead = (int (*)(int))dlsym(RTLD_DEFAULT, "ue_fab_tp_set_tx_lead_us");
    if (g_ul_cover && setown && g_tp_set_lead) {
      setown(ul_own_cb);
      g_ulown_ok = 1;
    }
    { /* the UL jobs' tail times (the pacer's "no verdict" split; absent = every such slot counts as undec_tail) */
      void (*settail)(void (*)(int, int, int64_t)) = dlsym(RTLD_DEFAULT, "ue_fab_tp_set_ultail");
      if (settail)
        settail(ul_tail_cb);
      LOG_I(PHY, "[ue_fab] UL job tail report %s\n", settail ? "on" : "NOT in this plugin");
    }
    LOG_I(PHY, "[ue_fab] UL authority = %s; PRACH slots in authority: %s\n",
          !g_ul_cover ? "path (UE_FAB_UL_COVER 0: P10 takes the slot from OAI)"
          : g_ulown_ok ? "option (a): OAI makes every UL slot, the plugin's pacer drops the fabric's slots (FABSRC 3 merge)"
                       : "NONE: the plugin has no ue_fab_tp_set_ulown / ue_fab_tp_set_tx_lead_us, every UL slot stays in OAI (verdict 106)",
          g_ul_cover && g_ul_prach_host ? "kept in OAI (UE_FAB_UL_PRACH_HOST 1)"
          : g_ul_cover ? "fabric" : "fabric (UE_FAB_UL_COVER 0: UE_FAB_UL_PRACH_HOST is not used)"); /* was "kept in OAI" under COVER 0 */
  }
  atomic_store(&g_src_on, -1);
  {
    const char *x;
    if ((x = getenv("UE_FAB_FABSRC")))
      g_fabsrc = atoi(x);
    if ((x = getenv("UE_FAB_XU_WORDS")))
      g_xu_words = atoi(x);
    if (!g_ctl)
      LOG_W(PHY, "[ue_fab] the plugin has no ue_fab_tp_ctl: no uplink tables, no FABSRC (UL authority stays off)\n");
  }
  const char *e;
  if ((e = getenv("UE_FAB_SPIN")))
    g_spin = atoi(e);
  if ((e = getenv("UE_FAB_COMPLETION"))) { /* event | poll */
    if (!strcmp(e, "event"))
      g_comp_ev = 1;
    else if (strcmp(e, "poll"))
      LOG_W(PHY, "[ue_fab] UE_FAB_COMPLETION=%s unknown (event | poll): poll\n", e);
  }
  if ((e = getenv("UE_FAB_COMP_CAP_US"))) {
    const int v = atoi(e);
    g_comp_cap_us = v < 100 ? 100 : v > 100000 ? 100000 : v;
  }
  if (g_comp_ev) {
    cw_init(&g_cw);
    LOG_I(PHY, "[ue_fab] completion EVENT-driven (UE_FAB_COMPLETION=event): futex wake by the core's notify, deadline "
               "timer, cap %d us%s\n", g_comp_cap_us, g_spin ? "; UE_FAB_SPIN=1 wins: busy poll" : "");
  }
  if ((e = getenv("UE_FAB_TB_US")))
    g_tb_us = atoi(e);
  if ((e = getenv("UE_FAB_SH_WAIT_US")))
    g_sh_wait_us = atoi(e);
  if ((e = getenv("UE_FAB_STATS_S")))
    g_stats_s = atoi(e);
  if ((e = getenv("UE_FAB_REGS")))
    g_regs = atoi(e);
  if ((e = getenv("UE_FAB_MEAS_US")))
    g_meas_us = atoi(e);
  if ((e = getenv("UE_FAB_MEAS_GRACE_US")))
    g_meas_grace_us = atoi(e);
  if ((e = getenv("UE_FAB_MEAS_AUDIT")))
    g_meas_audit = atoi(e);
  if ((e = getenv("UE_FAB_P9_FIN")))
    g_p9_fin = atoi(e) > 0;
  if ((e = getenv("UE_FAB_UL_GUARD_MARGIN_US")))
    g_ul_guard_margin_us = atoi(e);
  atomic_store(&g_ul_guard_us, 1100 + g_ul_guard_margin_us); /* until rfsoc_fabctl has read the board's D_ul */
  if ((e = getenv("UE_FAB_UL_GUARD_US"))) { /* fixed, the board's D_ul is then not used */
    atomic_store(&g_ul_guard_us, atoi(e));
    g_ul_guard_env = 1;
  }
  if ((e = getenv("UE_FAB_RA_HOLD_MS")))
    g_ra_hold_ms = atoi(e);
  LOG_I(PHY, "[ue_fab] UL late guard %d us (authority: below it the slot stays in OAI; shadow: marked only), board_now %s, "
        "slip table %s, RA hold until the UL lane is on: %d ms max\n", atomic_load(&g_ul_guard_us), g_tp_board_now ? "yes" : "NO", g_tp_slip ? "yes" : "NO",
        g_ra_hold_ms);
  if ((e = getenv("UE_FAB_SH_LOG")) && *e && !(g_shlog = fopen(e, "w")))
    LOG_W(PHY, "[ue_fab] cannot open UE_FAB_SH_LOG %s\n", e);
  if ((e = getenv("UE_FAB_SH_MLOG")) && *e && !(g_mlog = fopen(e, "w")))
    LOG_W(PHY, "[ue_fab] cannot open UE_FAB_SH_MLOG %s\n", e);
  tbl_init(); /* UE_FAB_TBLOG (file + queue here, at start-up: no allocation / file I/O on UE_thread later) */
  rl_init(); /* UE_FAB_DL_RECLOG */
  r5pc_init(); /* UE_FAB_R5PC / UE_FAB_DL_RECLOG_PC (after rl_init) */
  ue_r5s2_init(); /* UE_FAB_R5S2 (default off) */
  ue_dmir_init(); /* UE_FAB_DMIR (default off) */
  k1log_init(); /* UE_FAB_DL_RECLOG_K1 (after rl_init) */
  ullog_init(); /* UE_FAB_DL_RECLOG_UL (after rl_init) */
  ul2s_glue_init(); /* UE_FAB_UL2S (after ue_r5s2_init) */
  ul2a_glue_init(); /* UE_FAB_UL2A (after ul2s_glue_init) */
  if ((e = getenv("UE_FAB_SH_PLOG")) && *e && !(g_plog = fopen(e, "w")))
    LOG_W(PHY, "[ue_fab] cannot open UE_FAB_SH_PLOG %s\n", e);
  if ((e = getenv("UE_FAB_SH_PLOG_ALL")))
    g_plog_all = atoi(e);
  if ((e = getenv("UE_FAB_PDCCH_AUDIT")))
    g_pc_audit = atoi(e);
  if ((e = getenv("UE_FAB_STATS_MS")))
    g_stats_ms = atoi(e);
  {
    pa_cfg_t pc;
    pa_cfg_default(&pc);
    if ((e = getenv("UE_FAB_D_DCI_US")))
      pc.d_dci_us = atoi(e);
    if ((e = getenv("UE_FAB_D_S2_US")))
      pc.d_s2_us = atoi(e);
    if ((e = getenv("UE_FAB_L_PC_US")))
      pc.l_pc_us = atoi(e);
    if (g_stats_ms > 0)
      pc.st_hold_us = 2500 * g_stats_ms; /* STATS reads within 2.5 periods after a FAB_RST only re-baseline */
    g_pa = pa_new(&pc);
    if (g_pa && wd_hold())
      pa_set_hold(g_pa, 1); /* no OFF in authority; FAB_RST only on a lane-dead sign */
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&g_p12_cv, &ca);
    g_tp_slot_T = (int (*)(int, int, int64_t *))dlsym(RTLD_DEFAULT, "ue_fab_tp_slot_T");
    g_tp_stats_words = (int (*)(uint32_t *))dlsym(RTLD_DEFAULT, "ue_fab_tp_stats_words");
    g_tp_stats_cfg = (int (*)(int, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_stats_cfg");
    /* the plugin's early module */
    g_e_decide = (int (*)(int, int, int, int, int, int, int *))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_decide");
    g_e_slot = (int (*)(int, int, int64_t *, int64_t *))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_slot");
    g_e_wait_cs = (int (*)(int, int, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_wait_cs");
    g_e_wait_slot = (int (*)(int, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_wait_slot");
    g_e_boundary = (int (*)(int))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_boundary");
    g_e_reset_wd = (void (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_reset_wd");
    g_e_set_tl_us = (int (*)(int))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_set_tl_us");
    g_e_resync = (void (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_resync");
    g_e_hist = (void (*)(int, int64_t))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_hist");
    g_e_summary = (int (*)(char *, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_summary");
    g_e_b2host_us = (int64_t(*)(int64_t))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_b2host_us");
    if (!(g_e_decide && g_e_slot && g_e_wait_cs && g_e_wait_slot && g_e_boundary && g_e_reset_wd && g_e_set_tl_us && g_e_resync &&
          g_e_hist && g_e_summary && g_e_b2host_us))
      g_e_decide = NULL; /* all or nothing */
    if ((e = getenv("UE_FAB_TL_US")))
      g_tl_us = atoi(e);
    if ((e = getenv("UE_FAB_D_TB_US")))
      g_dtb_us = atoi(e);
    if ((e = getenv("UE_FAB_MEAS_T_US")))
      g_meas_t_us = atoi(e);
    if (g_shadow & UE_FAB_EARLY) {
      LOG_W(PHY, "[ue_fab] EARLY (16) has no shadow mode: ignored in UE_FAB_SHADOW\n");
      g_shadow &= ~UE_FAB_EARLY;
    }
    if ((g_auth & UE_FAB_EARLY) && !g_e_decide) {
      LOG_E(PHY, "[ue_fab] EARLY (16) REFUSED: the radio plugin has no early module (ue_fab_tp_e_*): every slot uses the S2 read\n");
      g_auth &= ~UE_FAB_EARLY;
    }
    LOG_I(PHY, "[ue_fab] C5-E: EARLY %s, TL %d us, D_tb T + %d us and D_meas >= T + %d us while EARLY is on, early module %s\n",
          g_auth & UE_FAB_EARLY ? "ON" : "off", g_tl_us, g_dtb_us, g_meas_t_us, g_e_decide ? "yes" : "no");
    LOG_I(PHY, "[ue_fab] C5: PDCCH audit %d, D_dci %d us, D_s2 %d us%s, L_pc %d us, T(n) export %s, sh_plog %s, STATS %d ms (export %s),"
          " re-arm cap %d / %d s\n",
          g_pc_audit, pc.d_dci_us, pc.d_s2_us, pc.d_s2_us > 0 ? "" : " (off: D = T + D_dci)", pc.l_pc_us,
          g_tp_slot_T ? "yes" : "no (deadline = P12 entry + 400 us)", g_plog ? getenv("UE_FAB_SH_PLOG") : "-", g_stats_ms,
          g_tp_stats_words ? "yes" : "no", pc.rst_cap_n, pc.rst_cap_win_us / 1000000);
  }
  LOG_I(PHY, "[ue_fab] UE_FAB=%d UE_FAB_SHADOW=%d: tb_us %d sh_wait_us %d spin %d stats_s %d regs %d sh_log %s sh_mlog %s"
        " meas_us %d meas_grace_us %d meas_audit %d\n", g_auth,
        g_shadow, g_tb_us, g_sh_wait_us, g_spin, g_stats_s, g_regs, g_shlog ? getenv("UE_FAB_SH_LOG") : "-",
        g_mlog ? getenv("UE_FAB_SH_MLOG") : "-", g_meas_us, g_meas_grace_us, g_meas_audit);
  /* map the deep threads' stacks now. fab_init runs at the start of the UE thread (nr-ue.c, before the RF warm-up),
    while cell_init / ctl_start, which start them, run on the UE thread right after the resync, where an 8 MB stack
    pre-faulted under OAI's mlockall costs 2.5 ms each and nobody drains the RX ring. rfsoc_fabctl's only when UL
    is in a mask now (ctl_start's condition; a later SIGUSR1 that adds UL gets a default stack). */
  const int sc = fab_stack_map(&g_stk_comp);
  const int sx = g_ctl && ((g_auth | g_shadow) & UE_FAB_UL) ? fab_stack_map(&g_stk_ctl) : 1;
  LOG_I(PHY, "[ue_fab] deep thread stacks mapped at init: completion %s (%zu kB), rfsoc_fabctl %s (%zu kB)\n",
        sc ? "NO, default at start" : "yes", g_stk_comp.sz >> 10, sx ? "no (default at start)" : "yes", g_stk_ctl.sz >> 10);
  c6_init(); /* C6 (bit 32) */
  { /* UE_FAB_B6D_K1MIN = the smallest K1 the UE accepts; the build-ahead stays rx2tx (--ue-capability-rx2tx 4). At the
       END of fab_init: the transport is open, so the K1/K2 split is on only where F-ACK can come into force, and its STATS line
       runs. Refused (logged; a DCI with K1 < rx2tx then asserts as in OAI): no F-ACK asked for, the split UE, PDSCH
       or UL not in the authority mask at start, UE_FAB_UL_COVER != 0, no control pass-through (rfsoc_fabctl:
       UL_SRC, the ue_fack epoch), not 2 <= k1_min < rx2tx <= UE_FAB_B6D_K2MIN. The real mu is checked at cell_init. */
    const char *e = getenv("UE_FAB_B6D_K1MIN");
    if (e && *e) {
      g_b6d_req = 1;
      const int k1 = atoi(e), b = get_nrUE_params()->ue_capability_rx2tx;
      const char *k2s = getenv("UE_FAB_B6D_K2MIN");
      const int k2 = k2s && *k2s ? atoi(k2s) : 4;
      const char *why = !g_fack_req ? "needs F-ACK (UE_FAB bit 64)"
                        : ue_split_mode() != 0 ? "not with the split UE (its MAC runs in another process)"
                        : (g_auth & (UE_FAB_PDSCH | UE_FAB_UL)) != (UE_FAB_PDSCH | UE_FAB_UL)
                            ? "needs PDSCH and UL in the authority mask UE_FAB at start (F-ACK could never be in force)"
                        : g_ul_cover ? "needs UE_FAB_UL_COVER=0 (fabric-only UL, as F-ACK)"
                        : !g_ctl ? "the plugin has no control pass-through (rfsoc_fabctl: UL_SRC 1, the ue_fack epoch)"
                                 : NULL;
      const int r = why ? -1 : b6d_init(&g_b6d, b, k1, 20, k2);
      if (r == B6D_E_K1)
        why = "needs 2 <= k1_min < rx2tx (--ue-capability-rx2tx) <= 8";
      else if (r == B6D_E_K2)
        why = "rx2tx (--ue-capability-rx2tx) is larger than the DU's smallest K2 (UE_FAB_B6D_K2MIN): every grant would be skipped";
      if (why) {
        b6d_off(&g_b6d);
        LOG_E(PHY, "[b6d] UE_FAB_B6D_K1MIN=%s with rx2tx %d, K2 min %d: %s: B6d OFF (a DCI with K1 < %d asserts as in OAI)\n", e, b, k2,
              why, b);
      } else {
        const char *x;
        if ((x = getenv("UE_FAB_B6D_LOSS_MS")))
          g_b6d.loss_ms = atoi(x);
        if ((x = getenv("UE_FAB_B6D_ON_LOSS")))
          g_b6d_stop = strcmp(x, "stay") != 0;
        LOG_I(PHY, "[b6d] B6d ON: K1 >= %d accepted, UL slots built %d slots ahead (rx2tx), the DU's K2 >= %d; the PUCCH of every UL "
                   "slot created with F-ACK in force is decided in RX iteration s - %d (UCI pass); RA waits for F-ACK (at most %d ms); "
                   "F-ACK out of force for %d ms -> %s\n", k1, b, k2, k1, g_ra_hold_ms, g_b6d.loss_ms,
              g_b6d.loss_ms <= 0 ? "nothing (UE_FAB_B6D_LOSS_MS 0)" : g_b6d_stop ? "stop (SIGINT)" : "stay degraded");
      }
    }
  }
  return g_auth | g_shadow;
}

/* a deep glue thread on its premapped stack; a refused start there falls back to a default stack */
static int fab_start_deep(pthread_t *t, fab_stack_t *s, void *(*fn)(void *), void *arg, const char *name)
{
  const int pre = s->base != NULL;
  int rc = fab_stack_start(t, s, fn, arg), fb = 0;
  if (rc && pre) {
    fb = rc;
    rc = pthread_create(t, NULL, fn, arg);
  }
  LOG_I(PHY, "[ue_fab] %s started on %s stack%s (rc %d, premapped refused %d)\n", name,
        pre && !fb ? "the premapped" : "a default", rc ? ": FAILED" : "", rc, fb);
  return rc;
}

/* the lazy-init gate under pthread_once (fab_init never re-enters it) */
static pthread_once_t g_mode_once = PTHREAD_ONCE_INIT;
static void mode_once(void) { atomic_store(&g_mode, fab_init()); }
/* OAI's MAC init ("[UE0] Initializing MAC": reset_mac_inst -> flush_harq_buffers -> F-PUSCH H6; the cfg hooks) runs
  BEFORE the UE thread loads the radio plugin. The lazy init there found no ue_fab_tp_open and latched "no
  transport: all stages off" for the whole run. Until ue_fab_start, with stages asked for, every hook call answers 0 (off)
  and initializes nothing (the F-PUSCH / F-ACK hooks that can run that early are no-ops until armed anyway). Off
  (UE_FAB / UE_FAB_SHADOW 0) is decided at once, as before. */
static atomic_int g_fab_started;  /* 1 after ue_fab_start() */
static atomic_int g_fab_want = -1; /* -1 not read yet; 1 = UE_FAB / UE_FAB_SHADOW ask for stages */
int ue_fab_mode(void)
{
  int m = atomic_load(&g_mode);
  if (m < 0) {
    int w = atomic_load(&g_fab_want);
    if (w < 0) {
      w = (env_mask("UE_FAB") | env_mask("UE_FAB_SHADOW")) ? 1 : 0;
      atomic_store(&g_fab_want, w);
    }
    if (w && !atomic_load(&g_fab_started))
      return 0;
    pthread_once(&g_mode_once, mode_once);
    m = atomic_load(&g_mode);
  }
  return m;
}
void ue_fab_start(void)
{
  const char *ct = getenv("UE_FAB_SLOT_CPU"); /* also with the gate closed (rfsim profile) */
  if (ct && (atoi(ct) == 1 || atoi(ct) == 2) && !ue_fab_ct_on) { /* 2 = + the glue split by hook (" | gsub") */
    ue_fab_ct_on = atoi(ct);
    LOG_I(PHY, "[ue_fab] UE_FAB_SLOT_CPU=%d: UE_thread's per-slot CPU timer on (CLOCK_THREAD_CPUTIME_ID; segments "
               "other/mac/glue/pbch/pdcch/read%s; STATS / END%s)\n", ue_fab_ct_on,
          ue_fab_ct_on == 2 ? "; glue by hook slot/pre/p12/p7/p12a/p13c/rest" : "",
          (env_mask("UE_FAB") | env_mask("UE_FAB_SHADOW")) ? "" : ", SLOTCPU lines every 10 s");
  }
  LOG_I(PHY, "[ue_fab] UE_FAB_JOBC_FAST=%d (PDSCH job compiler: %s)\n", ue_fab_jobc_mode(),
        ue_fab_jobc_mode() == 0 ? "u5_jobc, per-RE G loop" : ue_fab_jobc_mode() == 1 ? "u5_jobc_g20, per-RB G count"
                                                                                          : "u5_jobc_g20 + every 64th job checked against u5_jobc");
  {
    const char *x;
    g_sc_on = (x = getenv("UE_FAB_SLOT_CLS")) && atoi(x) == 1;
    g_pbcha_on = (x = getenv("UE_FAB_PBCH_ASYNC")) && atoi(x) == 1;
    if ((x = getenv("UE_FAB_PBCH_PRIO"))) g_pbcha_prio = atoi(x) < 0 ? 0 : atoi(x) > 98 ? 98 : atoi(x);
    if ((x = getenv("UE_FAB_PBCH_CPU"))) g_pbcha_cpu = atoi(x);
    const char *ws = getenv("UE_FAB_PBCH_WAIT_SLOT"), *wu = getenv("UE_FAB_PBCH_WAIT_US");
    pbcha_init(&g_pbcha, ws ? atoi(ws) : 10, wu ? atoi(wu) : 3000);
    if (g_sc_on)
      LOG_I(PHY, "[ue_fab] UE_FAB_SLOT_CLS=1: per slot class lateness (ssb/ssbcsi/csi/k1-k4/dl/ul) in STATS / END%s\n",
            ue_fab_ct_on ? "" : " (cpu: needs UE_FAB_SLOT_CPU=1)");
    if (g_pbcha_on)
      LOG_I(PHY, "[ue_fab] UE_FAB_PBCH_ASYNC=1: SSB-slot PBCH on a helper thread while C6 is armed (prio %d, cpu %d, take by DL slot %d)\n",
            g_pbcha_prio, g_pbcha_cpu, g_pbcha.wait_slot);
  }
  atomic_store(&g_fab_started, 1);
  (void)ue_fab_mode();
}

/* exit path: stop the completion thread, switch the board stages off, the END line */
static void fab_exit(void)
{
  if (!g_fab)
    return;
  if (g_fp_req && atomic_load(&g_fp_on)) { /* disarm through the MAC thread's driver, the board confirms (<= 100 ms) */
    atomic_store(&g_fp_stop, 1);
    for (int i = 0; i < 100 && atomic_load(&g_fp_on); i++)
      usleep(1000);
    if (atomic_load(&g_fp_on))
      LOG_W(PHY, "[fpusch] exit: the board did not confirm the disarm in 100 ms (the MAC thread may have stopped first)\n");
  }
  if (g_fp_req && g_fpd.live) { /* the session guard - a judge never takes a session that compared nothing as a pass */
    const char *why = NULL;
    pthread_mutex_lock(&g_fp_mu);
    const int ok = fph_guard(&g_fph, &why);
    LOG_I(PHY, "[fpusch] GUARD %s mode=%u paired=%u sh_air=%u cons_air=%u cons_tb=%u unseen=%u nohook=%u: %s\n", ok ? "ok" : "NOPAIR",
          g_fph.mode, g_fph.c.paired, g_fph.c.sh_air, g_fph.c.cons_air, g_fph.c.cons_tb, g_fph.c.unseen, g_fph.c.nohook, why);
    if (g_fph.phx_n) /* the PHR differences by class (see the "PHR differs" lines) */
      LOG_I(PHY, "[fpusch] PHR differences %u: board = OAI with the last pathloss sent %u, with the one before %u, unexplained %u, "
                 "tx clamped %u\n", g_fph.phx_n, g_fp_phx_cls[0], g_fp_phx_cls[1], g_fp_phx_cls[2], g_fp_phx_cls[3]);
    fp_ev_log();
    LOG_I(PHY, "[fpusch] chain events: unseen %u norec %u cons_ndi %u sh_lost %u counted, dropped %u (not logged)\n", g_fph.c.unseen,
          g_fph.c.sh_norec + g_fph.c.sh_norec_w, g_fph.c.cons_ndi, g_fph.c.sh_lost, g_fp_ev_drop + (g_fph.ev_n - g_fp_ev_seen));
    pthread_mutex_unlock(&g_fp_mu);
  }
  if (atomic_exchange(&g_run, 0)) {
    if (g_comp_ev)
      cw_kick(&g_cw); /* out of its sleep at once */
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_nsec += 200000000;
    if (t.tv_nsec >= 1000000000) {
      t.tv_sec++;
      t.tv_nsec -= 1000000000;
    }
    g_thr_gone = pthread_timedjoin_np(g_thr, NULL, &t) == 0; /* never block the exit path on a completion stuck in the MAC */
  }
  if (g_c6 && g_c6p_hostmask)
    g_c6p_hostmask((1ull << 40) - 1);
  if (atomic_exchange(&g_c6_thr_run, 0)) {
    pthread_mutex_lock(&g_c6_mu);
    pthread_cond_signal(&g_c6_cv);
    pthread_mutex_unlock(&g_c6_mu);
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_sec += 1;
    pthread_timedjoin_np(g_c6_thr, NULL, &t);
  }
  regs_apply(1);
  if (atomic_exchange(&g_ctl_run, 0)) {
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_sec += 1;
    pthread_timedjoin_np(g_ctl_thr, NULL, &t);
    char rep[256];
    if (g_fab)
      ue_fab_set_ul_merge(g_fab, 0);
    if (g_ctl && g_fabsrc && atomic_load(&g_src_on) > 0) /* also 2 (shadow) / 3 (merge); was == 1 */
      g_ctl("FABSRC ul=0 prach=0", rep, sizeof rep);
  }
  /* the comparator's last finished slots into UE_FAB_SH_PLOG (open entries: pc_open in END) */
  if (g_pc)
    pc_drain(g_pc, g_plog, g_plog_all);
  stats_line("END");
  if (atomic_exchange(&g_log_run, 0)) /* the last log lines, then the file closes */
    pthread_join(g_log_thr, NULL);
  if (g_rl) /* the last records (the log thread has stopped) */
    rl_close(g_rl);
  ue_fab_log_drain(g_fab);
  if (g_tbl) /* the last records (the log thread has stopped); later pushes stay in memory */
    tbl_close(g_tbl);
  if (g_tblx)
    tbl_close(g_tblx);
  if (g_plog) {
    fflush(g_plog);
    if (g_thr_gone) { /* never close it under a completion thread that is still draining into it */
      fclose(g_plog);
      g_plog = NULL;
    }
  }
  if (g_shlog)
    fclose(g_shlog);
  g_shlog = NULL;
  if (g_mlog)
    fclose(g_mlog);
  g_mlog = NULL;
}

/* uplink comparison: the plugin's per-symbol callback -> the comparator (a CRC of the REs the plugin sends) */
static void ulcrc_cb(int frame, int slot, int sym, int64_t stamp, const int16_t *row, int n_re)
{
  if (!g_fab)
    return;
  ue_fab_ul_host_crc(g_fab, 0, frame, slot, sym, (uint32_t)stamp, n_re, row ? ue_ulcrc_symbol(row, n_re) : 0, row == NULL, now_us());
}
/* the PRACH: the bins ue_prach makes from the job's descriptor (0x44: root slot / shift / start bin / dftlen; gain) and the
   tables loaded on the board (= OAI's prachF, nr_prach.c:303-320; amp 512 = ue_radiod's ue_prach.amp); stamp = OAI's TX
   timestamp of the slot + prach_start on the board counter */
static void prach_host_crc(const ue_fab_job_t *j, const UE_nr_rxtx_proc_t *proc)
{
  const uint32_t *xu = __atomic_load_n(&g_xu_keep, __ATOMIC_ACQUIRE);
  if (!xu || !g_tp_first_ts || !g_fab)
    return;
  const int64_t ft = g_tp_first_ts();
  if (ft < 0)
    return;
  for (int i = 3; i + 3 < j->w.n;) {
    const uint64_t d = j->w.v[i].w;
    const int t = (int)(d & 0xFF), n = (int)((d >> 8) & 0xFFFF);
    if (t == 0x44 && n >= 3) {
      const uint64_t w0 = j->w.v[i + 1].w, w1 = j->w.v[i + 2].w, w2 = j->w.v[i + 3].w;
      const int root = (int)(w0 & 63), shift = (int)((w0 >> 8) & 0xFF), k0 = (int)((w0 >> 16) & 0xFFF), dc = (int)((w0 >> 28) & 3);
      const int dl = dc == 0 ? 4096 : dc == 1 ? 2048 : 1024, pst = (int)((w1 >> 20) & 0xFFFF);
      static __thread uint32_t bins[4096];
      /* the stamp with the plugin's TX advance, as every RE_UL symbol's (the board: ue_ultime2.tx_adv = -advance); before,
        the PRACH host stamp was `advance` samples late */
      const int adv = g_tp_tx_adv ? g_tp_tx_adv() : 0;
      if (root < g_xu_keep_rows && dc != 3 && !ue_ulcrc_prach_bins(xu + root * U7C_NZC, g_ru_keep, 512, shift, k0, dl, (int)(w2 & 0xFFFF), bins)) {
        const uint32_t crc = ue_ulcrc_words(bins, dl);
        ue_fab_ul_host_crc(g_fab, 1, proc->frame_tx, proc->nr_slot_tx, 14, (uint32_t)(proc->timestamp_tx + ft + pst - adv), dl, crc, 0,
                           now_us());
        /* the descriptor and the host's bins, for an offline look at a PRACH DIFF (one PRACH per attach) */
        if (g_mlog) {
          uint32_t rs = 0;
          for (int n = 0; n < U7C_NZC; n++) rs = rs * 31u + xu[root * U7C_NZC + n];
          fprintf(g_mlog, "PRACHJOB frame %d slot %d w0 %016llx w1 %016llx w2 %016llx root %d shift %d k0 %d dl %d gain 0x%x pst %d adv %d "
                          "xu_rows %d xu_row_hash %08x stamp %u host_crc %08x\n", proc->frame_tx, proc->nr_slot_tx, (unsigned long long)w0,
                  (unsigned long long)w1, (unsigned long long)w2, root, shift, k0, dl, (unsigned)(w2 & 0xFFFF), pst, adv, g_xu_keep_rows, rs,
                  (uint32_t)(proc->timestamp_tx + ft + pst - adv), crc);
          char fn[64];
          snprintf(fn, sizeof fn, "prach_host_%d_%d.bin", proc->frame_tx, proc->nr_slot_tx);
          FILE *bf = fopen(fn, "wb");
          if (bf) {
            fwrite(bins, 4, (size_t)dl, bf);
            fwrite(xu, 4, (size_t)g_xu_keep_rows * U7C_NZC, bf); /* the X_u rows loaded on the board, then the phasors */
            fwrite(g_ru_keep, 4, U7C_NZC, bf);
            fclose(bf);
          }
        }
      }
      return;
    }
    i += n + 1;
  }
}

/* rfsoc_fabctl - the tables, then FABSRC and SRS table requests until exit */
static int ctl_fn(void *ctx, const char *cmd, char *rep, int rsz)
{
  (void)ctx;
  return g_ctl(cmd, rep, rsz);
}
static int ctl_load(const char *seg, int first, const uint32_t *w, int n, int seg_words, const char *what)
{
  u7c_load_st_t st;
  const int r = u7c_mem_load(ctl_fn, NULL, seg, first, w, n, seg_words, 256, &st);
  if (r) {
    atomic_fetch_add(&g_ctl_err, 1);
    LOG_E(PHY, "[ue_fab] uplink table %s: %s (%d MEMW, %d MEMR, word %d got %08x want %08x, reply '%s')\n", what, u7c_ld_name(r),
          st.memw_lines, st.memr_lines, st.bad_word, st.got, st.want, st.reply);
  } else
    LOG_I(PHY, "[ue_fab] uplink table %s: %d words loaded and read back equal (%d MEMW + %d MEMR lines)\n", what, n, st.memw_lines,
          st.memr_lines);
  return r;
}
static int fp_mode_moved(char *rep, int rep_n)
{
  fph_board_t bd;
  int md = -1;
  if (!g_ctl("U9STATE", rep, rep_n) && strstr(rep, " ul_src=")) {
    (void)fph_board_parse(rep, &bd);
    md = bd.en == 1 ? bd.mode : 0;
  }
  atomic_store(&g_fp_mode, md);
  return md != (int)g_fph.mode;
}
static int fp_ctl_cb(void *ctx, const char *line, char *rep, int rep_n) /* fph_tab_load's control line */
{
  (void)ctx;
  return g_ctl(line, rep, rep_n);
}
static void *fabctl(void *arg)
{
  PHY_VARS_NR_UE *ue = arg;
  pthread_setname_np(pthread_self(), "rfsoc_fabctl");
  static char rep[4200];
  /* a daemon only: anything it refuses switches TX off for the session (ue_radiod safety rule) */
  if (g_ctl("U9STATE", rep, sizeof rep) || !strstr(rep, " ul_src=")) {
    LOG_E(PHY, "[ue_fab] rfsoc_fabctl: no daemon answer to U9STATE ('%.80s'): no uplink tables, no FABSRC\n", rep);
    atomic_fetch_add(&g_ctl_err, 1);
    return NULL;
  }
  { /* the UL_SRC range of this bitstream (from the daemon; absent = 1) */
    const char *q = strstr(rep, " ul_src_max=");
    g_src_max = q ? atoi(q + 12) : 1;
    LOG_I(PHY, "[ue_fab] UL_SRC 0..%d on this bitstream: UL shadow %s, authority FABSRC %d\n", g_src_max,
          g_src_max >= 2 ? "possible (FABSRC 2)" : "NOT possible", g_src_max >= 3 ? 3 : 1);
  }
  { /* the daemon's F-ACK set-up (apply_fack_daemon.py adds U9STATE fack_en / fack_epoch; absent = 0) */
    const char *q = strstr(rep, " fack_en=");
    atomic_store(&g_fk_en_board, q ? atoi(q + 9) : 0);
    if (g_fack_req && atomic_load(&g_fk_en_board) != 1)
      LOG_W(PHY, "[fack] F-ACK asked for, but the daemon reports fack_en=%s: F-ACK stays OFF (OAI's path; ue_radiod.json u9.fack_en 1 "
                 "with ul_hold_us 150 / d_ul_ticks 79872 turns it on)\n", q ? q + 9 : "absent");
    else if (g_fack_req)
      LOG_I(PHY, "[fack] the daemon configured ue_fack on (U9STATE fack_en=1)\n");
  }
  if (g_fp_req) { /* the daemon's F-PUSCH set-up (P10 adds U9STATE fpusch_en / fpusch_mode; absent = 0 = off) */
    /* fph_board_parse - fpusch_en / fpusch_mode, fpusch_tab (FPTAB taken; absent = the daemon would REFUSE the lines, a
      refused line switches TX off: never sent then), fpusch_tab_reg, the ring sizes ue_ulstage was given
      (fpusch_stg_hi / lo: the mirror must use the same; missing / invalid = F-PUSCH stays OFF) */
    fph_board_t bd;
    const int bok = fph_board_parse(rep, &bd);
    const int en = bd.en, md = bd.mode;
    atomic_store(&g_fp_mode, md);
    g_fp_tab_cap = bd.tab;
    int rings = 0;
    if (en == 1 && (md == FPH_MODE_AUTH || md == FPH_MODE_SHADOW)) { /* mode 3 */
      pthread_mutex_lock(&g_fp_mu); /* the driver is not live yet (g_fp_cap still -1): nothing else changes the mirror */
      rings = bd.rings_ok && fph_set_rings(&g_fph, bd.stg_hi, bd.stg_lo) == 0;
      g_fpd.tab_reg = (uint8_t)bd.tab_reg;
      pthread_mutex_unlock(&g_fp_mu);
      if (!rings)
        LOG_E(PHY, "[fpusch] U9STATE ring sizes fpusch_stg_hi %u / fpusch_stg_lo %u %s: F-PUSCH stays OFF\n", bd.stg_hi, bd.stg_lo,
              bd.rings_ok ? "refused by the mirror" : "missing or invalid (16 KiB .. 256 KiB, multiple of 8)");
      else
        LOG_I(PHY, "[fpusch] staging rings %u / %u bytes (the daemon's); table generation in c0: %s\n", bd.stg_hi, bd.stg_lo,
              bd.tab_reg ? "yes (fpusch_tab_reg=1)" : "no (0)");
    }
    atomic_store(&g_fp_cap, bok && rings);
    if (bok && rings) {
      aue_start_read(); /* before g_fp_ep_board: the hooks cannot go live earlier */
      const char *qe = !g_ctl("REGR core=ue_ulstage reg=epoch", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
      const long ev = qe ? strtol(qe + 5, NULL, 0) : -1;
      if (ev >= 0 && ev <= 255)
        atomic_store(&g_fp_ep_board, (int)ev), atomic_store(&g_fp_ep_on, (int)ev);
      else
        LOG_E(PHY, "[fpusch] REGR ue_ulstage.epoch: '%.80s' - F-PUSCH stays OFF\n", rep);
    }
    LOG_I(PHY, "[fpusch] the daemon reports fpusch_en=%d fpusch_mode=%d: F-PUSCH %s\n", en, md,
          bok && rings ? (md == FPH_MODE_SHADOW ? "possible (SHADOW: the board decides + packs and sends no job; the host airs)" : "possible (authority)")
          : en == 1 && (md == FPH_MODE_AUTH || md == FPH_MODE_SHADOW) ? "stays OFF (staging ring sizes)"
                                                                     : "stays OFF (needs fpusch_en 1, fpusch_mode 2 or 3)");
  }
  if (g_fp_req)
    k32_preload(rep, sizeof rep);
  if (g_b6d.on && atomic_load(&g_fk_en_board) == 1) { /* the board's t_b rule for the UCI pass (ue_fack is on this bitstream: fack_en 1; rf ticks, 122.88 per us at both
       rates) */
    const char *q = !g_ctl("REGR core=ue_fack reg=bind_lead", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
    const long bl = q ? strtol(q + 5, NULL, 0) : -1;
    q = !g_ctl("REGR core=ue_fack reg=d_uci", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
    const long du = q ? strtol(q + 5, NULL, 0) : -1;
    b6d_set_timing(&g_b6d, bl > 0 ? (int)(bl / 122.88) : -1, du >= 0 ? (int)(du / 122.88) : -1, -1);
    LOG_I(PHY, "[b6d] the board's ue_fack bind_lead %ld / d_uci %ld ticks: the UCI pass sends while now < t_b - d_uci "
               "(bind_lead %d us, d_uci %d us%s)\n", bl, du, g_b6d.bind_lead_us, g_b6d.d_uci_us,
          bl > 0 && du >= 0 ? "" : "; NOT read: the defaults");
  }
  /* the board's ulsrc hold H, read ONCE here (before the guard needs it) whenever the bitstream has merge (the old
    read's safety condition: ue_ulsrc >= 1.3 has h_lead; a refused REGR would switch TX off), also with
    UE_FAB_UL_COVER 0 (F-ACK). g_hold_us (the pacer's lead rule) is still set only with cover, as before. */
  int hold_rd = -1;
  const char *hold_raw = NULL;
  char hold_rep[64] = "?";
  if (g_src_max >= 3) {
    const char *q = !g_ctl("REGR core=ue_ulsrc reg=h_lead", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
    const double fs = ue->frame_parms.samples_per_subframe * 1000.0;
    hold_rd = ue_fab_ul_hold_us(q ? strtol(q + 5, NULL, 0) : 0, fs);
    atomic_store(&g_hold_rd_us, hold_rd); /* for the stats line */
    if (q) {
      snprintf(hold_rep, sizeof hold_rep, "%s", q + 5);
      hold_rep[strcspn(hold_rep, " \r\n")] = 0;
      hold_raw = hold_rep;
    }
  }
  if (!g_ul_guard_env) { /* ue_ul_job.d_ul is in rf_clk ticks (122.88 per us at both rates, ue_radiod ul_cfg_regs); every UL bitstream has it */
    const char *q = !g_ctl("REGR core=ue_ul_job reg=d_ul", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
    const long t = q ? strtol(q + 5, NULL, 0) : 0;
    if (t > 0 && t < (1 << 20)) {
      /* never below the floor H + 500: on a board with D_ul 500 a job between D_ul and that is accepted but composed as
        zeros */
      const int dul = (int)(t / 122.88 + 0.5);
      int eff = 0;
      atomic_store(&g_ul_guard_us, ul_guard_pick(dul, hold_rd, g_ul_guard_margin_us, &eff));
      ue_fab_set_ul_dul_us(g_fab, eff); /* the tail a job needs before air (core: undec split) */
      LOG_I(PHY, "[ue_fab] the board's D_ul = %ld rf ticks = %d us, ulsrc hold H = %d us: UL late guard %d us "
                 "(max(D_ul, %s) + %d us transit margin)\n", t, dul, hold_rd, atomic_load(&g_ul_guard_us),
            hold_rd > 0 ? "H + 500" : "1100 (H not read)", g_ul_guard_margin_us);
    } else
      LOG_W(PHY, "[ue_fab] the board's D_ul not read ('%.80s'): UL late guard stays %d us (1100 + %d)\n", rep,
            atomic_load(&g_ul_guard_us), g_ul_guard_margin_us);
  } else
    LOG_I(PHY, "[ue_fab] UL late guard %d us = UE_FAB_UL_GUARD_US (explicit override; the board's D_ul not used, H = %d us)\n",
          atomic_load(&g_ul_guard_us), hold_rd);
  if (ulpath_lead_h(g_ul_cover, g_ulpath) && g_src_max >= 3) { /* the ulsrc hold H (read above) = the pacer's TX lead before UL authority */
    const double fs = ue->frame_parms.samples_per_subframe * 1000.0;
    atomic_store(&g_hold_us, hold_rd);
    LOG_I(PHY, "[ue_fab] the board's ulsrc hold H = %d us (h_lead %s at %.2f MS/s): the pacer's TX lead is set to it before UL authority\n",
          atomic_load(&g_hold_us), hold_raw ? hold_raw : "?", fs / 1e6);
  }
  /* PRACH: OAI's X_u for the cell's root sequence (fd occasion 0: the fabric's cell has one, u7c_prach refuses others) */
  const fapi_nr_config_request_t *cfg = &ue->nrUE_config;
  uint32_t *w = calloc(U7C_XU_ROWS * U7C_NZC, sizeof *w), ru[U7C_NZC];
  if (w && cfg->prach_config.num_prach_fd_occasions_list) {
    const int nroot = cfg->prach_config.num_prach_fd_occasions_list[0].num_root_sequences;
    const int root = cfg->prach_config.num_prach_fd_occasions_list[0].prach_root_sequence_index;
    const int rows = u7c_prach_xu_table(cfg->prach_config.prach_sequence_length, nroot, root, w, g_xu_words);
    u7c_prach_ru_table(ru);
    memcpy(g_ru_keep, ru, sizeof ru);
    if (rows > 0 && !ctl_load("ue_prach_ru_ctl", 0, ru, U7C_NZC, 1024, "PRACH phasor"))
      atomic_store(&g_ru_ok, 1);
    char what[96];
    snprintf(what, sizeof what, "PRACH X_u rows 0..%d of %d (root index %d)", rows - 1, nroot, root);
    if (rows > 0 && !ctl_load("ue_prach_xu_ctl", 0, w, rows * U7C_NZC, g_xu_words, what)) {
      atomic_store(&g_xu_rows, rows);
      uint32_t *k = malloc(sizeof(uint32_t) * rows * U7C_NZC); /* kept for the PRACH bins CRC */
      if (k) {
        memcpy(k, w, sizeof(uint32_t) * rows * U7C_NZC);
        g_xu_keep_rows = rows;
        __atomic_store_n(&g_xu_keep, k, __ATOMIC_RELEASE);
      }
    }
    if (rows > 0 && rows < nroot)
      LOG_W(PHY, "[ue_fab] ue_prach_xu_ctl holds %d of the cell's %d X_u rows (%d words): a PRACH with a higher row stays in OAI\n",
            rows, nroot, g_xu_words);
  }
  free(w);
  u7c_ctx_t sc; /* the SRS tables: a context of this thread (u7c_srs's cache in g_cell.ul belongs to P10) */
  const int sc_ok = !u7c_init(&sc, &g_cell.ul.cell, 0);
  while (atomic_load(&g_ctl_run)) {
    const int want = atomic_load(&g_src_want);
    static int lead_err_logged;
    if (g_fabsrc && want == 3 && want != atomic_load(&g_src_on) && ulpath_lead_h(g_ul_cover, g_ulpath) && !atomic_load(&g_lead_ok)) {
      /* no merge (authority) unless the pacer's lead equals the board's hold H */
      const int h = atomic_load(&g_hold_us), got = h > 0 && g_tp_set_lead ? g_tp_set_lead(h) : -1;
      atomic_store(&g_lead_ok, ue_fab_ul_lead_ok(h, got));
      if (atomic_load(&g_lead_ok))
        LOG_I(PHY, "[ue_fab] TX lead %d us = the board's ulsrc hold H %d us: UL authority (merge) may start\n", got, h);
      else if (!lead_err_logged++)
        LOG_E(PHY, "[ue_fab] UL authority REFUSED: the pacer's TX lead %d us != the board's ulsrc hold H %d us (or unknown): "
                   "FABSRC 3 is not written, every UL slot stays in OAI\n", got, h);
      if (!atomic_load(&g_lead_ok)) {
        usleep(100000);
        continue;
      }
    }
    if (g_fabsrc && want != 3 && atomic_load(&g_src_on) == 3) {
      if (now_us() < atomic_load(&g_auth_air_us) + 1000) {
        usleep(1000);
        continue;
      }
      if (g_fab)
        ue_fab_set_ul_merge(g_fab, 0); /* from here the host sends every slot: the board has none in flight */
    }
    if (g_fabsrc && want != atomic_load(&g_src_on)) {
      char cmd[64];
      snprintf(cmd, sizeof cmd, "FABSRC ul=%d prach=%d", want, want);
      char ack[40];
      snprintf(ack, sizeof ack, "ul=%d prach=%d", want, want);
      if (g_ctl(cmd, rep, sizeof rep) || !strstr(rep, ack)) {
        atomic_fetch_add(&g_ctl_err, 1);
        LOG_E(PHY, "[ue_fab] %s: '%.80s'\n", cmd, rep);
        usleep(100000);
      } else {
        atomic_store(&g_src_on, want);
        if (g_fab && want == 3 && g_ul_cover && g_ulown_ok)
          ue_fab_set_ul_merge(g_fab, 1); /* the pacer decides per slot from now on */
        LOG_I(PHY, "[ue_fab] %s acknowledged\n", cmd);
      }
    }
    if (g_fack_req && atomic_load(&g_fk_en_board) == 1) { /* the board's epoch (never without ue_fack: a refused REGW = TX off) */
      const int ew = atomic_load(&g_fk_ep_want);
      if (ew >= 0 && ew != atomic_load(&g_fk_ep_on)) {
        char cmd[64];
        snprintf(cmd, sizeof cmd, "REGW core=ue_fack reg=epoch val=%d", ew);
        const char *q = !g_ctl(cmd, rep, sizeof rep) ? strstr(rep, " val=") : NULL;
        if (!q || strtol(q + 5, NULL, 0) != ew) {
          atomic_fetch_add(&g_ctl_err, 1);
          LOG_E(PHY, "[fack] %s: '%.80s'\n", cmd, rep);
          usleep(100000);
        } else {
          atomic_store(&g_fk_ep_on, ew); /* a resync meanwhile changed g_fk_ep_want: the next pass writes again */
          LOG_I(PHY, "[fack] the board's ue_fack epoch = %d (acknowledged)\n", ew);
        }
      }
    }
    if (g_fp_req && atomic_load(&g_fp_cap) == 1) { /* ue_ulstage's epoch */
      const int ew = atomic_load(&g_fp_ep_want);
      if (ew > 0 && ew != atomic_load(&g_fp_ep_on)) {
        char cmd[64];
        snprintf(cmd, sizeof cmd, "REGW core=ue_ulstage reg=epoch val=%d", ew);
        const char *q = !g_ctl(cmd, rep, sizeof rep) ? strstr(rep, " val=") : NULL;
        if (!q || strtol(q + 5, NULL, 0) != ew) {
          atomic_fetch_add(&g_ctl_err, 1);
          LOG_E(PHY, "[fpusch] %s: '%.80s'\n", cmd, rep);
          usleep(k32_ep_retry_us());
        } else {
          atomic_store(&g_fp_ep_on, ew);
          LOG_I(PHY, "[fpusch] the board's ue_ulstage epoch = %d (acknowledged)\n", ew);
        }
      }
      aue_poll();
      /* the board's tables for OAI's config (fph_tab: the host rows of ue_ulgrant's table; P10 host half): only to a daemon
        that announced FPTAB, only while the board is off; the acknowledged generation is invalidated first and set
        only on the commit's OK (a half-written table can never be "acknowledged") */
      static uint32_t tab_tried;
      static int64_t tab_retry_us;
      const uint32_t tw = atomic_load(&g_fp_tabreq_gen);
      if (g_fp_tab_cap && tw && tw != atomic_load(&g_fp_tab_gen) && tw != tab_tried && now_us() >= tab_retry_us) {
        static fp_cfg_t tc;
        pthread_mutex_lock(&g_fp_mu);
        const int wr = atomic_load(&g_fp_on) && !g_fpd.stopping && !g_fpd.gave_up && fph_drv_tables_writable(&g_fpd)
                       && atomic_load(&g_fp_tabreq_gen) == tw;
        if (wr)
          tc = g_fp_tabreq, atomic_store(&g_fp_tab_gen, 0);
        pthread_mutex_unlock(&g_fp_mu);
        if (wr) {
          int nl = 0;
          const int lr = fph_tab_load(fp_ctl_cb, NULL, tw, &tc, g_fpd.tab_reg, &nl, rep, sizeof rep);
          const int err = lr != 0, xp = lr == 2;
          const char *line = fph_tab_last_line();
          static fph_tabwait_t tabw;
          static uint32_t n_tab_armed, n_tab_armed_off;
          if (lr == 3) { /* "ue_ulgrant is armed" - its state [8] clears 64 slots after s_dis: retry every 20 ms, <= 1 s */
            const int64_t nx = fph_tab_armed_next(&tabw, tw, now_us());
            n_tab_armed++;
            if (nx >= 0) {
              tab_retry_us = nx;
              LOG_D(PHY, "[fpusch] FPTAB gen %08x: the board is still armed: retry in 20 ms (%u)\n", tw, tabw.n);
            } else {
              tab_tried = tw, n_tab_armed_off++;
              atomic_fetch_add(&g_ctl_err, 1);
              LOG_E(PHY, "[fpusch] FPTAB gen %08x: the board still armed after %u tries in 1 s (armed refusals %u, give-ups %u): no arm "
                         "for this configuration (F-PUSCH stays OFF until OAI's config changes)\n", tw, tabw.n, n_tab_armed,
                    n_tab_armed_off);
            }
          } else if (err && xp) {
            tab_retry_us = now_us() + 1000000;
            atomic_fetch_add(&g_ctl_err, 1);
            LOG_W(PHY, "[fpusch] FPTAB gen %08x: line %d no answer (rc %d): retry in 1 s\n", tw, nl, xp);
          } else if (err) {
            tab_tried = tw; /* refused / wrong answer: not again for this generation (the daemon said no) */
            atomic_fetch_add(&g_ctl_err, 1);
            LOG_E(PHY, "[fpusch] FPTAB gen %08x: line %d '%.60s' -> '%.80s': tables not acknowledged - no arm for this configuration "
                       "(F-PUSCH stays OFF until OAI's config changes)\n", tw, nl, line, rep);
          } else if (fp_mode_moved(rep, sizeof rep)) {
            tab_tried = tw;
            atomic_fetch_add(&g_ctl_err, 1);
            LOG_E(PHY, "[fpusch] FPTAB gen %08x committed, but U9STATE now says fpusch_mode=%d (this session runs mode %u): tables NOT "
                       "acknowledged, no arm (restart the UE with the daemon's mode)\n", tw, atomic_load(&g_fp_mode), g_fph.mode);
          } else {
            pthread_mutex_lock(&g_fp_mu); /* still the wanted tables and the board still off: acknowledged */
            if (atomic_load(&g_fp_tabreq_gen) == tw)
              atomic_store(&g_fp_tab_gen, tw);
            pthread_mutex_unlock(&g_fp_mu);
            uint32_t dsk = 0, dfr = 0;
            fph_tab_delta_stats(&dsk, &dfr); /* the delta load (only the lines that changed since the last acknowledged load) */
            LOG_I(PHY, "[fpusch] FPTAB gen %08x: %d lines written and committed: the board's tables follow OAI's config (delta: %u lines "
                       "skipped so far, %u full retries)\n", tw, nl, dsk, dfr);
            tabw.n = 0;
            k32_acked(&tc);
          }
        }
      }
    }
    for (int k = 0; k < U7C_SRS_SLOTS && sc_ok; k++)
      if (atomic_load(&g_srs[k].st) == 1) {
        uint32_t tab[U7C_SRS_MAXSC];
        const int m = u7c_srs_table(&sc, &g_srs[k].key, 512, tab, U7C_SRS_MAXSC); /* AMP: gain 0x400 = OAI's level */
        char what[48];
        snprintf(what, sizeof what, "SRS slot %d (%d words)", k, m);
        atomic_store(&g_srs[k].st, m > 0 && !ctl_load("ue_srs_seq_ctl", k * U7C_SRS_MAXSC, tab, m, 8192, what) ? 2 : 3);
      }
    usleep(2000);
  }
  if (sc_ok)
    u7c_free(&sc);
  return NULL;
}
/* the SRS table slot of a PDU: >= 0 loaded; -1 not (yet): requested once, the slot stays in OAI */
static int srs_slot(const fapi_nr_ul_config_srs_pdu *p)
{
  int r = -1;
  pthread_mutex_lock(&g_srs_mtx);
  int fr = -1;
  for (int k = 0; k < U7C_SRS_SLOTS; k++) {
    const int st = atomic_load(&g_srs[k].st);
    if (st && !memcmp(&g_srs[k].key, p, sizeof *p)) {
      r = st == 2 ? k : -1;
      fr = -2;
      break;
    }
    if (!st && fr == -1)
      fr = k;
  }
  if (fr >= 0 && g_ctl) { /* a new SRS configuration: the first free slot (4 configurations per session) */
    g_srs[fr].key = *p;
    atomic_store(&g_srs[fr].st, 1);
  }
  pthread_mutex_unlock(&g_srs_mtx);
  return r;
}

/* the cell context, once the UE has its CONFIG (first slot with received_config_request) */
static int cell_init(PHY_VARS_NR_UE *ue)
{
  if (g_cell.valid)
    return 1;
  if (!ue->received_config_request)
    return 0;
  const NR_DL_FRAME_PARMS *fp = &ue->frame_parms;
  const fapi_nr_config_request_t *cfg = &ue->nrUE_config;
  memset(&g_cell, 0, sizeof(g_cell));
  /* the DL cell + SSB view: one mapping shared with the full-path test (ue_fab_jobs.c ue_fab_cell_dl) */
  if (ue_fab_cell_dl(&g_cell, cfg, fp->ofdm_symbol_size, fp->N_RB_DL, fp->symbols_per_slot, fp->slots_per_frame,
                     fp->nb_antennas_rx, fp->numerology_index, fp->ssb_type, fp->Lmax, fp->freq_range))
    LOG_W(PHY, "[ue_fab] no SSB view (ssb_table): C-RNTI PDSCH jobs are refused (verdict 101)\n");
  g_cell.rx_gain_term = 0; /* MEAS: read per job in ue_fab_pre (the AGC may move the gain during the run) */
  u7c_cell_t ul = {.fft = fp->ofdm_symbol_size, .n_rb_ul = fp->N_RB_UL, .mu = fp->numerology_index,
                   .samples_per_subframe = fp->samples_per_subframe, .slots_per_subframe = fp->slots_per_subframe,
                   .nb_prefix_samples = fp->nb_prefix_samples, .nb_prefix_samples0 = fp->nb_prefix_samples0,
                   .prach_sequence_length = cfg->prach_config.prach_sequence_length,
                   .prach_mu = cfg->prach_config.prach_sub_c_spacing, .n_fd = cfg->prach_config.num_prach_fd_occasions};
  for (int i = 0; i < ul.n_fd && i < U7C_MAX_FD && cfg->prach_config.num_prach_fd_occasions_list; i++)
    ul.k1[i] = cfg->prach_config.num_prach_fd_occasions_list[i].k1;
  if (u7c_init(&g_cell.ul, &ul, 0))
    return 0;
  ue_fab_ops_t ops = {.ctx = ue, .harq_check = op_harq_check, .harq_commit = op_harq_commit, .deliver_tb = op_deliver_tb,
                      .barrier_join = op_barrier_join, .deliver_meas = op_deliver_meas, .stage_reset = op_stage_reset};
  /* finisher is linked (src/u8_fin_link.c) and runs on every board MEAS record. MEAS AUTHORITY is built: P9 (OAI's DL
    actor) takes the board's result of each CSI occasion (ue_fab_p9), hands the CSI-RS report to the MAC and skips
    OAI's own CSI-IM / CSI-RS work; per-occasion fallback to OAI's own measurement when the board's result is
    missing / late / bad by D_meas; TRS (csi_type 0: CFO tracking, trs_freq_correction; the finisher has no TRS
    part) always stays with OAI (its board job, if sent, is only compared, as in shadow). */
  if (g_auth & UE_FAB_MEAS)
    LOG_I(PHY, "[ue_fab] MEAS authority: D_meas = job + %d us, P9 grace %d us, audit every %d-th MEAS slot\n", g_meas_us,
          g_meas_grace_us, g_meas_audit);
  g_fab = ue_fab_new(&ops, g_auth, g_shadow);
  if (g_fab && g_p9_fin) {
    ue_fab_set_p9fin(g_fab, 1);
    LOG_I(PHY, "[ue_fab] UE_FAB_P9_FIN=1: P9 finishes its CSI occasion itself when the board's record is in\n");
  }
  if (g_fab && wd_hold())
    LOG_I(PHY, "[ue_fab] UE_FAB_WD_HOLD=1: every watchdog is count-only (stage episodes, PDCCH lane: FAB_RST only on lane-dead, EARLY, "
               "C6 K_c6): no auto-off, no C6 disarm from them; per-slot NACK / fallback / DTX as before (core %d)\n", ue_fab_wd_hold(g_fab));
  if (g_fab && g_comp_ev && !g_spin) /* the core tells the waiter (before any registration or record) */
    ue_fab_set_notify(g_fab, cw_notify, &g_cw);
  if (g_fab && g_tbl) { /* UE_FAB_TBLOG (opened in fab_init): the result hook, before the completion thread and any registration; the cell's
       slots per frame for the file header (written by rfsoc_fablog) */
    tbl_set_spf(g_tbl, fp->slots_per_frame);
    if (g_tblx) { /* the core keeps the measurement records for the result hook (before the hook is set) */
      tbl_set_spf(g_tblx, fp->slots_per_frame);
      ue_fab_set_tbres_meas(g_fab, 1);
    }
    ue_fab_set_tbres(g_fab, tbl_res_cb, NULL);
  }
  g_ue = ue;
  g_cell.valid = g_fab != NULL;
  if (g_cell.valid) {
    if (g_fack_req) { /* the core prints the fack_* counters; the board's epoch = the host's */
      ue_fab_fack_set(g_fab, 1);
      fack_epoch_write();
    }
    if (g_b6d.on && fp->slots_per_frame != 20) {
      LOG_E(PHY, "[b6d] %d slots per frame (mu %d): B6d needs mu 1: B6d OFF (a DCI with K1 < %d asserts as in OAI)\n",
            fp->slots_per_frame, fp->numerology_index, g_b6d.build);
      b6d_off(&g_b6d);
    }
    if (g_b6d.on)
      ue_fab_b6d_set(g_fab, g_b6d.build); /* the core skips the join of a K1 < B board TB */
    const ue_fab_fin_t fin = {.fin_im = u8_fin_im, .fin_csi = u8_fin_csi, .gNB_index = 0, .Nid_cell = fp->Nid_cell};
    ue_fab_set_fin(g_fab, &fin);
    if (g_shlog)
      ue_fab_set_shlog(g_fab, g_shlog);
    if (g_mlog)
      ue_fab_set_mlog(g_fab, g_mlog);
    /* the PDCCH comparator takes the groups of the slots it registered */
    g_pc = pc_new(fp->slots_per_frame);
    if (g_pc)
      ue_fab_set_dci_sink(g_fab, pc_sink, NULL);
    if (g_tp_slip)
      ue_fab_set_slip_fn(g_fab, g_tp_slip);
    regs_apply(0);
    atexit(fab_exit);
    atomic_store(&g_run, 1);
    fab_start_deep(&g_thr, &g_stk_comp, completion, NULL, "completion"); /* the stack mapped in fab_init */
    if (g_mlog || g_rl || g_tbl || g_r5s2_on) { /* or UE_FAB_DL_RECLOG; or UE_FAB_TBLOG; or UE_FAB_R5S2 */
      atomic_store(&g_log_run, 1);
      pthread_attr_t la; /* 512 kB (ue_fab_log_drain 80 B + stdio), and SCHED_OTHER as its comment says it */
      pthread_attr_init(&la); /* inherited the UE thread's RR 97 and did file I/O there */
      pthread_attr_setstacksize(&la, 512 << 10);
      pthread_attr_setinheritsched(&la, PTHREAD_EXPLICIT_SCHED);
      pthread_attr_setschedpolicy(&la, SCHED_OTHER);
      struct sched_param lp = {.sched_priority = 0};
      pthread_attr_setschedparam(&la, &lp);
      pthread_create(&g_log_thr, &la, fablog, NULL);
      pthread_attr_destroy(&la);
    }
    /* tables + FABSRC - rfsoc_fabctl is started by ctl_start (only once UL is in a mask) */
  }
  return g_cell.valid;
}

/* start rfsoc_fabctl only when UL is in the authority or shadow mask - at the first slot after cell_init, or at the
  slot boundary where SIGUSR1 / UE_FAB_CTL first adds UL. With UL never on, no thread is started and no control
  command (U9STATE / MEMW / MEMR / FABSRC) is sent: the program then behaves as without the fabric uplink. Once started it
  runs until exit (a later UL off writes FABSRC 0 / 0 through it). Called only from UE_thread (ue_fab_slot). */
static int g_ctl_started;
static void ctl_start(void)
{
  if (g_ctl_started || !g_ctl || !g_fab || !((ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) & UE_FAB_UL))
    return;
  g_ctl_started = 1;
  atomic_store(&g_ctl_run, 1);
  fab_start_deep(&g_ctl_thr, &g_stk_ctl, fabctl, g_ue, "rfsoc_fabctl"); /* the stack mapped in fab_init */
}

/* hold OAI's random access (MAC: before init_RA) while UL is in the shadow / authority mask and the board's UL lane
  is not open yet (tables loaded, FABSRC acknowledged, FAB_EN UL written), at most g_ra_hold_ms from the first ask:
  then the attach PRACH, Msg3 and everything after are made (authority) or compared (shadow) by the board. Released
  for good once the lane is open or the time is up; a later random access (re-attach) is never held. Called from
  the MAC's TX threads. */
static int fp_go_live(int frame, int slot); /* (next to H5) */
int ue_fab_ra_hold(int frame, int slot)
{
  if (g_fp_req) { /* the session goes live HERE when it can (fp_go_live), so its start-up flush runs inside the hold, before init_RA -
       never across the RA's first PRACH occasion (live: hooks live at 525.18 right after this hold
       released, RO 525.19 lost) */
    pthread_mutex_lock(&g_fp_mu);
    if (!g_fpd.live)
      (void)fp_go_live(frame, slot);
    const int busy = atomic_load(&g_fp_on) && (g_fph.arm.st != FPA_OFF || g_fph.arm.dis_v);
    pthread_mutex_unlock(&g_fp_mu);
    if (busy)
      return 1;
  }
  if (g_b6d.on && g_ra_hold_ms > 0) {
    static atomic_llong b6d_t0, b6d_logged; /* 0 = no wait open */
    const int64_t t = now_us();
    if (fack_on())
      atomic_store(&b6d_t0, 0);
    else {
      long long z = 0;
      if (atomic_compare_exchange_strong(&b6d_t0, &z, t))
        LOG_I(PHY, "[b6d] RA held at %d.%d until F-ACK is in force (at most %d ms)\n", frame, slot, g_ra_hold_ms);
      const int64_t a = atomic_load(&b6d_t0);
      if (t - a <= (int64_t)g_ra_hold_ms * 1000)
        return 1;
      if (atomic_exchange(&b6d_logged, a) != a)
        LOG_E(PHY, "[b6d] RA hold for F-ACK TIMED OUT after %d ms: random access goes ahead with F-ACK NOT in force - a Msg4 at "
                   "K1 < %d cannot be ACKed (the attach fails unless F-ACK comes into force first)\n", g_ra_hold_ms, g_b6d.build);
    }
  }
  if (g_ra_hold_ms <= 0 || atomic_load(&g_ra_hold_st) == 2)
    return 0;
  /* before cell_init (g_fab not made yet) the start-up masks decide: the MAC may start RA in the slot after SIB1 */
  const int on = g_fab ? (ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) : (g_auth | g_shadow);
  if (!(on & UE_FAB_UL) || !g_fabsrc || !g_ctl) { /* UL off: a no-op for good (the attach is not changed) */
    atomic_store(&g_ra_hold_st, 2);
    return 0;
  }
  const int64_t t = now_us();
  int z = 0;
  if (atomic_compare_exchange_strong(&g_ra_hold_st, &z, 1)) {
    atomic_store(&g_ra_hold_t0, t);
    LOG_I(PHY, "[ue_fab] RA held at %d.%d until the UL lane is on (FABSRC acknowledged, FAB_EN UL; at most %d ms)\n", frame, slot,
          g_ra_hold_ms);
  }
  const int en = __atomic_load_n(&g_fab_en, __ATOMIC_RELAXED);
  if (en >= 0 && (en & 8) && atomic_load(&g_src_on) == atomic_load(&g_src_want)) {
    int one = 1;
    if (atomic_compare_exchange_strong(&g_ra_hold_st, &one, 2))
      LOG_I(PHY, "[ue_fab] RA released at %d.%d after %lld ms: UL lane on (FABSRC %d, FAB_EN 0x%02x, X_u rows %d)\n", frame, slot,
            (long long)((t - atomic_load(&g_ra_hold_t0)) / 1000), atomic_load(&g_src_on), en, atomic_load(&g_xu_rows));
    return 0;
  }
  if (t - atomic_load(&g_ra_hold_t0) > (int64_t)g_ra_hold_ms * 1000) {
    int one = 1;
    if (atomic_compare_exchange_strong(&g_ra_hold_st, &one, 2))
      LOG_W(PHY, "[ue_fab] RA hold TIMED OUT after %d ms (FABSRC on %d want %d, FAB_EN 0x%02x): random access goes ahead, the attach "
            "is NOT in the UL shadow window\n", g_ra_hold_ms, atomic_load(&g_src_on), atomic_load(&g_src_want), en);
    return 0;
  }
  return 1;
}

/* UE_FAB bit 32 (UE_FAB_SSBONLY): REs to the host only in the slots OAI's own software still reads (SSB / TRS / PRS).
 * The controller is the OAI-free src/ue_c6.[ch] (the same code the chain sim and the unit tests run); the plugin
 * keeps the HOSTMASK timeline and answers "REs for slot n?" (ue_fab_tp_c6_expect: 1 yes, 0 no, 2 maybe). In shadow mode (bit
 * 32 in UE_FAB_SHADOW) the plugin only counts reads the virtual mask would miss. Run-time knobs: UE_FAB_C6_T_ARM_MS
 * (2000) UE_FAB_C6_K (4) UE_FAB_C6_WIN_MS (1000) UE_FAB_C6_RATE_K (4) UE_FAB_C6_LOCK_MS (100) UE_FAB_C6_CLK_MS (20)
 * UE_FAB_C6_STALL_MS (5) UE_FAB_C6_RB_MS (100) UE_FAB_C6_RESEND_MS (1000) UE_FAB_C6_PROBE (40 slots) UE_FAB_C6_OBS
 * (400 slots: TRS observed before the mask counts as computed) UE_FAB_C6_REARM_AUTO (0: operator)
 * UE_FAB_C6_DRILL (0; 1 = the UE_FAB_CTL file's third number N drops the next N DCI groups on the host: test only)
 * UE_FAB_C6_CPU (the read-back thread's CPU; default UE_FAB_CPU) The plugin's own bounds are plugin options c6_*
 * (rfsoc_ue_c6.h). */
static int c6_env(const char *n, int d)
{
  const char *e = getenv(n);
  return e && *e ? atoi(e) : d;
}
static void *c6ctl(void *arg)
{
  (void)arg;
  pthread_setname_np(pthread_self(), "rfsoc_c6ctl");
  const char *c = getenv("UE_FAB_C6_CPU") ? getenv("UE_FAB_C6_CPU") : getenv("UE_FAB_CPU");
  if (c) {
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(atoi(c), &s);
    pthread_setaffinity_np(pthread_self(), sizeof(s), &s);
  }
  static char rep[512];
  while (atomic_load(&g_c6_thr_run)) {
    pthread_mutex_lock(&g_c6_mu);
    if (!atomic_load(&g_c6_rb_req)) {
      struct timespec ts;
      clock_gettime(CLOCK_REALTIME, &ts);
      ts.tv_nsec += 100000000;
      if (ts.tv_nsec >= 1000000000) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000;
      }
      pthread_cond_timedwait(&g_c6_cv, &g_c6_mu, &ts);
    }
    pthread_mutex_unlock(&g_c6_mu);
    if (!atomic_exchange(&g_c6_rb_req, 0))
      continue;
    /* hmask_o twice (64 bit = two AXI-Lite words: equal reads only), then ue_refork state bit 21 = SSB_ONLY in force */
    uint64_t v[2] = {0, 0};
    int ok = 1, ssb = -1;
    struct timespec st0;
    clock_gettime(CLOCK_MONOTONIC, &st0);
    for (int i = 0; i < 2 && ok; i++) {
      const char *q = !g_ctl("REGR core=ue_refork reg=hmask_o", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
      if (q) v[i] = strtoull(q + 5, NULL, 0);
      else ok = 0;
    }
    const char *q = !g_ctl("REGR core=ue_refork reg=state", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
    if (q) ssb = (int)(strtoull(q + 5, NULL, 0) >> 21 & 1);
    struct timespec mt;
    clock_gettime(CLOCK_MONOTONIC, &mt);
    const int rc = ok ? g_c6p_readback(v[0], v[1], (int64_t)mt.tv_sec * 1000000000 + mt.tv_nsec, (int64_t)st0.tv_sec * 1000000000 + st0.tv_nsec) : -2;
    if (!ok)
      atomic_fetch_add(&g_ctl_err, 1);
    c6c_rb_result(g_c6, rc, ssb);
  }
  return NULL;
}
/* set up at the gate's opening (fab_init): only when bit 32 is in a mask and the plugin has the C6 module */
static void c6_init(void)
{
  if (!((g_auth | g_shadow) & UE_FAB_SSBONLY))
    return;
  g_c6p_on = (void (*)(int, int, uint64_t))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_on");
  g_c6p_hostmask = (int (*)(uint64_t))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_hostmask");
  g_c6p_readback = (int (*)(uint64_t, uint64_t, int64_t, int64_t))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_readback2");
  g_c6p_expect = (int (*)(int, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_expect");
  g_c6p_newest = (int (*)(uint64_t *))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_newest");
  g_c6p_class = (int (*)(int))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_class");
  g_c6p_take_cause = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_take_cause");
  g_c6p_summary = (int (*)(char *, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_summary");
  g_c6p_events = (uint64_t(*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_events");
  g_c6p_s2 = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_s2");
  g_c6p_re_have = (int (*)(int, int, int))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_re_have");
  g_e_locked = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_locked");
  g_e_clk_valid = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_e_clk_valid");
  if (!(g_c6p_on && g_c6p_hostmask && g_c6p_readback && g_c6p_expect && g_c6p_newest && g_c6p_class && g_c6p_take_cause &&
        g_c6p_summary && g_c6p_events && g_c6p_s2 && g_c6p_re_have && g_e_locked && g_e_clk_valid && g_e_decide && g_ctl)) {
    LOG_E(PHY, "[ue_fab] C6 (32) REFUSED: the radio plugin has no C6 module (ue_fab_tp_c6_*) / early module / control link\n");
    g_auth &= ~UE_FAB_SSBONLY;
    g_shadow &= ~UE_FAB_SSBONLY;
    return;
  }
  c6_cfg_t c;
  c6_cfg_default(&c);
  c.t_arm_ms = c6_env("UE_FAB_C6_T_ARM_MS", c.t_arm_ms);
  c.k_c6 = c6_env("UE_FAB_C6_K", c.k_c6);
  c.win_ms = c6_env("UE_FAB_C6_WIN_MS", c.win_ms);
  c.rate_k = c6_env("UE_FAB_C6_RATE_K", c.rate_k);
  c.lock_lost_ms = c6_env("UE_FAB_C6_LOCK_MS", c.lock_lost_ms);
  c.clk_inv_ms = c6_env("UE_FAB_C6_CLK_MS", c.clk_inv_ms);
  c.stall_gap_ms = c6_env("UE_FAB_C6_STALL_MS", c.stall_gap_ms);
  c.rb_period_ms = c6_env("UE_FAB_C6_RB_MS", c.rb_period_ms);
  c.resend_ms = c6_env("UE_FAB_C6_RESEND_MS", c.resend_ms);
  c.probe_slots = c6_env("UE_FAB_C6_PROBE", c.probe_slots);
  c.rearm_auto = c6_env("UE_FAB_C6_REARM_AUTO", c.rearm_auto);
  g_c6_obs_need = c6_env("UE_FAB_C6_OBS", g_c6_obs_need);
  g_c6_drill_ok = c6_env("UE_FAB_C6_DRILL", 0);
  if (c6_env("UE_FAB_C6_EARLY", 0) == 1) { /* the early mask */
    g_c6p_early = (void (*)(int))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_early");
    g_c6p_gridmask = (void (*)(uint64_t))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_gridmask");
    g_c6p_re_state = (int (*)(void))dlsym(RTLD_DEFAULT, "ue_fab_tp_c6_re_state");
    if (!(g_auth & UE_FAB_SSBONLY))
      LOG_E(PHY, "[ue_fab] C6-early (UE_FAB_C6_EARLY=1) REFUSED: bit 32 is not in authority (C6-S keeps its rule)\n");
    else if (!(g_c6p_early && g_c6p_gridmask && g_c6p_re_state))
      LOG_E(PHY, "[ue_fab] C6-early (UE_FAB_C6_EARLY=1) REFUSED: the radio plugin has no ue_fab_tp_c6_early / _gridmask / _re_state: C6 without the early start\n");
    else {
      g_c6e = 1;
      c.early = 1;
      c.e_lock_ms = c6_env("UE_FAB_C6E_LOCK_MS", c.e_lock_ms);
      c.e_rb_ms = c6_env("UE_FAB_C6E_RB_MS", c.e_rb_ms);
      g_c6e_csihold = c6_env("UE_FAB_C6E_CSIHOLD", g_c6e_csihold);
      g_c6e_csihold_ms = c6_env("UE_FAB_C6E_CSIHOLD_MS", g_c6e_csihold_ms);
      g_c6p_early(1);
      g_c6p_gridmask(0);
      atomic_store(&g_c6e_recalc, 1);
      g_c6_h2_off = c6_env("UE_FAB_C6_H2", 1) == 0; /* 20 slots of OAI's SSB / PRS test per UE_thread slot, unused here */
      if (g_c6_h2_off)
        LOG_I(PHY, "[ue_fab] UE_FAB_C6_H2=0: the 128-frame H2 mask analysis off (C6-early uses M_ssb; the 'C6 mask' line stays away)\n");
    }
  }
  c.hold = wd_hold(); /* K_c6 count-only while armed */
  g_c6 = c6c_new(&c);
  atomic_store(&g_c6_thr_run, 1);
  pthread_attr_t at;
  pthread_attr_init(&at);
  pthread_attr_setstacksize(&at, 256 << 10);
  if (pthread_create(&g_c6_thr, &at, c6ctl, NULL)) {
    atomic_store(&g_c6_thr_run, 0);
    LOG_E(PHY, "[ue_fab] C6: no read-back thread: C6 never arms\n");
  }
  pthread_attr_destroy(&at);
  LOG_I(PHY, "[ue_fab] C6: %s, T_arm %d ms, K_c6 %d / %d ms, rate %d, lock %d ms, clock %d ms (stall grace %d ms), read-back %d ms,"
             " re-send %d ms, probe %d slots, TRS observation %d slots, re-arm %s, drill %s\n",
        g_auth & UE_FAB_SSBONLY ? "AUTHORITY (the real mask)" : "SHADOW (virtual mask, counting only)", c.t_arm_ms, c.k_c6, c.win_ms,
        c.rate_k, c.lock_lost_ms, c.clk_inv_ms, c.stall_gap_ms, c.rb_period_ms, c.resend_ms, c.probe_slots, g_c6_obs_need,
        c.rearm_auto ? "automatic" : "operator", g_c6_drill_ok ? "ACCEPTED (C6-F only)" : "off");
  if (g_c6e)
    LOG_I(PHY, "[ue_fab] C6-EARLY ON (UE_FAB_C6_EARLY=1): the mask from the grid's ALIGN (M_ssb | slots 19 / 39 until S2), no T_arm"
               " for a grid's first arm, MAC state RA / connected, tick-lock grace %d ms from grid-on, configuration changes stay armed"
               " (probe %d slots), CSI hold %s (cap %d ms)\n",
          c.e_lock_ms, c.probe_slots, g_c6e_csihold ? "on" : "off", g_c6e_csihold_ms);
}
/* OAI's own per-slot decisions: an SSB (get_ssb_index_in_symbol, as pbch_process and the early decision), a PRS occasion
  (pbch_processing's own rule); TRS (csi_type 0) comes from the MAC's per-slot CSI-RS PDUs (observed, g_c6_trs).
  Neighbour cells use time-domain samples, never the RE path: not a mask input. */
static int c6_consumer(void *ctx, int frame, int slot)
{
  PHY_VARS_NR_UE *ue = ctx;
  int ssb = 0, prs = 0, nc = 0;
  p13b_flags(ue, frame, slot, &ssb, &prs, &nc);
  return ssb || prs;
}
/* ---- helpers of the early mask */
static int c6e_tb_vclass(int v) { return (v >= 2 && v <= 5) || v == 7 || v == UE_FAB_V_BAD_INPUT; }
/* (named: the one MEAS fallback per attach is the FIRST CSI-RS occasion after RRCSetup, mt_fb_wait, 94 / 94 runs):
  the slots of the configuration's periodic NZP-CSI-RS and CSI-IM resources over 128 frames, OAI's own rule
  nr_schedule_csirs_reception
  nr_schedule_csi_for_im: (frame * slots_per_frame + slot - offset) % period == 0, bit 20 (frame & 1) + slot.
  Called by ue_fab_c6_maccfg under mac->if_mutex. */
static uint64_t c6e_csi_slots(void)
{
  NR_UE_MAC_INST_t *mac = get_mac_inst(0);
  if (!mac || !mac->sc_info.csi_MeasConfig)
    return 0;
  const NR_CSI_MeasConfig_t *cm = mac->sc_info.csi_MeasConfig;
  const int spf = mac->frame_structure.numb_slots_frame;
  if (spf != 20)
    return 0; /* the 40-bit mask is 2 frames x 20 slots (30 kHz) */
  uint64_t m = 0;
  for (int k = 0; k < 2; k++) {
    const int n = k == 0 ? (cm->nzp_CSI_RS_ResourceToAddModList ? cm->nzp_CSI_RS_ResourceToAddModList->list.count : 0)
                         : (cm->csi_IM_ResourceToAddModList ? cm->csi_IM_ResourceToAddModList->list.count : 0);
    for (int i = 0; i < n; i++) {
      int period = 0, offset = 0;
      if (k == 0) {
        const NR_NZP_CSI_RS_Resource_t *r = cm->nzp_CSI_RS_ResourceToAddModList->list.array[i];
        if (!r || !r->periodicityAndOffset) continue;
        csi_period_offset(NULL, r->periodicityAndOffset, &period, &offset);
      } else {
        const NR_CSI_IM_Resource_t *r = cm->csi_IM_ResourceToAddModList->list.array[i];
        if (!r || !r->periodicityAndOffset) continue;
        csi_period_offset(NULL, r->periodicityAndOffset, &period, &offset);
      }
      if (period <= 0) continue;
      for (int f = 0; f < 128; f++) /* 128 frames: periods up to 640 slots (a superset for the 2-frame mask) */
        for (int s = 0; s < 20; s++)
          if ((f * spf + s - offset) % period == 0) m |= 1ull << ((f & 1) * 20 + s);
    }
  }
  return m & ((1ull << 40) - 1);
}
/* the early mask's inputs of this boundary (UE_thread): RE state, M_ssb (synchronous, 16 frames: SSB periods up to 160
  ms), the grid bits 19 / 39 until the RE-only state, the CSI hold, mask_ok (the TRS observation only after a
  CellGroupConfig) */
static void c6e_inputs(PHY_VARS_NR_UE *ue, c6_in_t *in)
{
  const int rs = g_c6p_re_state();
  in->re_align = rs >= 1;
  in->grid_on = rs >= 2;
  const int rcr = ue->received_config_request ? 1 : 0;
  if (rcr != g_c6e_rcr_last) {
    g_c6e_rcr_last = rcr;
    atomic_store(&g_c6e_recalc, 1);
  }
  if (!rcr) {
    if (g_c6e_mssb_done) LOG_I(PHY, "[ue_fab] C6-early: OAI's CONFIG request gone (received_config_request 0): mask unknown\n");
    g_c6e_mssb_done = 0;
  } else if (atomic_exchange(&g_c6e_recalc, 0)) {
    uint64_t m = 0;
    for (int f = 0; f < 16; f++)
      for (int s = 0; s < 20; s++)
        if (c6_consumer(ue, f, s)) m |= 1ull << ((f & 1) * 20 + s);
    if (m != g_c6e_mssb || !g_c6e_mssb_done)
      LOG_I(PHY, "[ue_fab] C6-early M_ssb (16 frames, OAI's CONFIG) %#012llx (was %#012llx), MAC state %d\n", (unsigned long long)m,
            (unsigned long long)g_c6e_mssb, g_c6e_mac_last);
    g_c6e_mssb = m;
    g_c6e_mssb_done = m != 0; /* an empty SSB mask is not a known mask */
    g_c6e_mssb_n++;
  }
  const int64_t now = in->now_us;
  if (atomic_exchange(&g_c6e_csi_new_f, 0)) {
    const uint64_t c = atomic_load(&g_c6e_csi_new);
    if (c) {
      g_c6e_csi = c;
      g_c6e_csi_t0 = now;
      g_c6e_csi_holds++;
      atomic_store(&g_c6e_csi_ok, 0);
      LOG_I(PHY, "[ue_fab] C6-early CSI hold: slots %#012llx stay in the mask until the first board CSI-RS result (cap %d ms)\n",
            (unsigned long long)c, g_c6e_csihold_ms);
    }
  }
  if (g_c6e_csi && atomic_load(&g_c6e_csi_ok)) { g_c6e_csi = 0; g_c6e_csi_rel_ok++; }
  if (g_c6e_csi && now - g_c6e_csi_t0 > (int64_t)g_c6e_csihold_ms * 1000) { g_c6e_csi = 0; g_c6e_csi_rel_cap++; }
  const uint64_t grid = rs < 3 ? (1ull << 19 | 1ull << 39) : 0;
  in->mask = (g_c6e_mssb | atomic_load(&g_c6_trs) | g_c6e_csi | grid) & ((1ull << 40) - 1);
  in->mask_ok = g_c6e_mssb_done && (atomic_load(&g_c6e_ncfg) == 0 || g_c6_obs >= g_c6_obs_need);
}
static void c6_ue_slot(PHY_VARS_NR_UE *ue, int frame, int slot, int early_next, int pm, int ps)
{
  if (!g_c6)
    return;
  if (ue_re_set_frame) /* on EVERY slot once C6 is set up */
    ue_re_set_frame(frame);
  { /* the mask computation, spread over the slots: one frame of OAI's per-slot decisions per slot boundary, the 128-frame result published
       every 128 slots; a MAC-config hook restarts it */
    static uint64_t acc;
    static int f_i, hit[40], seen[40];
    if (g_c6_h2_off) /* the early mask never reads g_c6_mask_an (c6e_inputs sets in.mask / in.mask_ok) */
      goto h2_done;
    if (atomic_exchange(&g_c6_cfg, 0)) {
      f_i = 0;
      acc = 0;
      memset(hit, 0, sizeof hit);
      memset(seen, 0, sizeof seen);
    }
    for (int s = 0; s < 20; s++) {
      const int ix = (f_i & 1) * 20 + s;
      seen[ix]++;
      if (c6_consumer(ue, f_i, s)) { hit[ix]++; acc |= 1ull << ix; }
    }
    if (++f_i == 128) {
      int sup = 0;
      for (int ix = 0; ix < 40; ix++)
        if (hit[ix] && hit[ix] < seen[ix]) sup += seen[ix] - hit[ix];
      if (acc != g_c6_mask_an)
        LOG_I(PHY, "[ue_fab] C6 mask (SSB / PRS, 128 frames) %#012llx (was %#012llx), superset slots %d, TRS seen %#012llx\n",
              (unsigned long long)acc, (unsigned long long)g_c6_mask_an, sup, (unsigned long long)atomic_load(&g_c6_trs));
      g_c6_mask_an = acc;
      g_c6_superset = sup;
      g_c6_mask_done = 1;
      f_i = 0;
      acc = 0;
      memset(hit, 0, sizeof hit);
      memset(seen, 0, sizeof seen);
    }
  }
h2_done:
  g_c6_cnt_slots++;
  const int cur = ue_fab_mask(g_fab), all3 = UE_FAB_PDSCH | UE_FAB_MEAS | UE_FAB_PDCCH;
  c6_in_t in = {.now_us = now_us(), .bit32 = !!(pm & UE_FAB_SSBONLY), .shadow32 = !(pm & UE_FAB_SSBONLY) && (ps & UE_FAB_SSBONLY)};
  in.auth_ok = (cur & all3) == all3;
  in.leaving = ((cur & UE_FAB_PDSCH) && !(pm & UE_FAB_PDSCH) ? 1 << C6D_PDSCH : 0) | ((cur & UE_FAB_MEAS) && !(pm & UE_FAB_MEAS) ? 1 << C6D_MEAS : 0) |
               ((cur & UE_FAB_PDCCH) && !(pm & UE_FAB_PDCCH) ? 1 << C6D_PDCCH : 0) | (g_early_on && !early_next ? 1 << C6D_EARLY : 0);
  in.early_on = g_early_on && early_next;
  in.locked = g_e_locked();
  in.clk_valid = g_e_clk_valid();
  in.s2 = g_c6p_s2();
  {
    NR_UE_MAC_INST_t *mac = get_mac_inst(ue->Mod_id);
    in.rrc_connected = mac && mac->state == UE_CONNECTED;
    if (g_c6e) {
      const int ms = mac ? (int)mac->state : -1;
      in.mac_ok = ms == UE_RECEIVING_SIB || ms == UE_PERFORMING_RA || ms == UE_CONNECTED;
      in.sib_ok = ms == UE_PERFORMING_RA || ms == UE_CONNECTED;
      if (ms != g_c6e_mac_last) { /* SIB1 applied, RA, Msg4...: M_ssb again (OAI's SSB decisions may follow SIB1) */
        g_c6e_mac_last = ms;
        atomic_store(&g_c6e_recalc, 1);
      }
    }
  }
  in.plugin_cause = g_c6p_take_cause();
  in.events = g_c6p_events();
  {
    const ue_fab_cnt_t *k = ue_fab_counters(g_fab);
    uint64_t d = atomic_load(&g_pc_us[PC_US_PREGRID]);
    for (int i = 0; i < UE_FAB_NST; i++) d += k->wd_events[i];
    in.dirty = d != g_c6_dirty_last;
    g_c6_dirty_last = d;
  }
  in.resync = atomic_exchange(&g_c6_resync, 0);
  in.rearm = atomic_exchange(&g_c6_rearm, 0);
  in.cfg_changed = atomic_exchange(&g_c6_cfgc, 0);
  in.mask = (g_c6_mask_an | atomic_load(&g_c6_trs)) & ((1ull << 40) - 1);
  if (g_c6_obs < g_c6_obs_need) g_c6_obs++;
  in.mask_ok = g_c6_obs >= g_c6_obs_need && g_c6_mask_done;
  if (g_c6e)
    c6e_inputs(ue, &in);
  {
    uint64_t nm = 0;
    in.full_conf = g_c6p_newest(&nm) && nm == (1ull << 40) - 1;
  }
  c6_act_t a;
  const int st0 = c6c_state(g_c6);
  c6c_step(g_c6, &in, &a);
  if (a.write) /* immediate path, stamped at sendto: BEFORE the core applies the stage change of this boundary */
    g_c6p_hostmask(a.mask);
  if (g_c6e && a.gridmask != g_c6e_gm_last) {
    g_c6p_gridmask(a.gridmask);
    g_c6e_gm_last = a.gridmask;
  }
  if (a.rb) {
    pthread_mutex_lock(&g_c6_mu);
    atomic_store(&g_c6_rb_req, 1);
    pthread_cond_signal(&g_c6_cv);
    pthread_mutex_unlock(&g_c6_mu);
  }
  if (a.on != atomic_load(&g_c6_on) || a.shadow != (g_c6_state == C6S_SHADOW) || (a.shadow && in.mask != g_c6_vmask)) {
    g_c6p_on(a.on, a.shadow, in.mask);
    g_c6_vmask = in.mask;
  }
  atomic_store(&g_c6_on, a.on);
  if (a.stream2_rewrite)
    g_stream2 = -1; /* regs_apply writes STREAM2 again (a START reset the board's SSB_ONLY) */
  g_c6_ssb = a.ssb_only;
  const int st = c6c_state(g_c6);
  if (st != st0) {
    if (st == C6S_ARMING) {
      const int n = ue_fab_c6_arm_convert(g_fab); /* software-owned processes -> board, next round a first reception */
      for (int i = 0; i < n; i++) c6c_own_reset(g_c6);
    }
    LOG_I(PHY, "[ue_fab] C6 %s -> %s at %d.%d (cause %s, mask %#012llx)\n", c6c_state_name(st0), c6c_state_name(st), frame, slot,
          c6c_cause_name(c6c_last_cause(g_c6)), (unsigned long long)in.mask);
  }
  g_c6_state = st;
}
/* PBCH hook: read-only counters */
void ue_fab_c6_pbch(int ok, double freq_offset, int rsrp_dBm)
{
  if (!g_c6 && !ue_fab_m())
    return;
  pthread_mutex_lock(&g_pb_mu);
  g_pb.occ++;
  g_pb.occ_w++;
  if (ok) g_pb.ok++, g_pb.ok_w++;
  else g_pb.fail++, g_pb.fail_w++;
  if (g_pb.occ_w == 1 || freq_offset < g_pb.fo_min) g_pb.fo_min = freq_offset;
  if (g_pb.occ_w == 1 || freq_offset > g_pb.fo_max) g_pb.fo_max = freq_offset;
  g_pb.fo_last = freq_offset;
  if (g_pb.nr < 512) g_pb.rsrp[g_pb.nr++] = rsrp_dBm;
  pthread_mutex_unlock(&g_pb_mu);
}
/* the MAC applied a new cell-group configuration (config_ue.c): recompute the mask, probe window */
void ue_fab_c6_maccfg(void)
{
  r5pc_maccfg(); /* a new PDCCH snapshot at the next slot (a flag only) */
  k1log_maccfg(); /* a new UL configuration snapshot at the next slot (a flag only) */
  ullog_maccfg();
  if (g_rl) { /* a new CFG record at the next DL record; counted (the R5 keeps width rows within one MAC config) */
    atomic_fetch_add(&g_rl_maccfg, 1);
    atomic_store(&g_rl_cfg_dirty, 1);
  }
  atomic_store(&g_c6_cfg, 1);
  atomic_store(&g_c6_cfgc, 1);
  if (g_c6e) { /* runs in the thread that applied the CellGroupConfig, under mac->if_mutex (config_ue.c) */
    atomic_fetch_add(&g_c6e_ncfg, 1);
    atomic_store(&g_c6e_recalc, 1);
    if (g_c6e_csihold) {
      atomic_store(&g_c6e_csi_new, c6e_csi_slots());
      atomic_store(&g_c6e_csi_new_f, 1);
    }
  }
}
static int c6_icmp(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }
static int c6_stats(char *b, int n)
{
  if (!g_c6 || n < 64)
    return 0;
  int k = snprintf(b, n, " | c6 ");
  k += c6c_summary(g_c6, b + k, n - k);
  if (k < n - 64) {
    k += snprintf(b + k, n - k, " ");
    k += g_c6p_summary(b + k, n - k);
  }
  pthread_mutex_lock(&g_pb_mu);
  int p50 = 0, mn = 0;
  if (g_pb.nr) {
    qsort(g_pb.rsrp, g_pb.nr, sizeof(int), c6_icmp);
    p50 = g_pb.rsrp[g_pb.nr / 2];
    mn = g_pb.rsrp[0];
  }
  if (k < n - 200)
    k += snprintf(b + k, n - k, " pbch_occ=%lu pbch_ok=%lu pbch_fail=%lu pbch_w=%lu/%lu/%lu fo_last=%.1f fo_min_w=%.1f fo_max_w=%.1f"
                                " ssb_rsrp_p50_w=%d ssb_rsrp_min_w=%d ssb_rsrp_n_w=%d iter_max_w_us=%ld@%d.%d@%ld c6_mask_an=%#012llx"
                                " c6_trs=%#012llx c6_superset=%d c6_peek_race=%ld",
                  (unsigned long)g_pb.occ, (unsigned long)g_pb.ok, (unsigned long)g_pb.fail, (unsigned long)g_pb.occ_w,
                  (unsigned long)g_pb.ok_w, (unsigned long)g_pb.fail_w, g_pb.fo_last, g_pb.fo_min, g_pb.fo_max, p50, mn, g_pb.nr,
                  (long)g_it_max, g_it_frame, g_it_slot, (long)g_it_wall_ms, (unsigned long long)g_c6_mask_an,
                  (unsigned long long)atomic_load(&g_c6_trs), g_c6_superset, g_c6_race);
  if (g_c6e && k < n - 160) /* only with the early mask on */
    k += snprintf(b + k, n - k, " c6e_mssb=%#012llx/%d/%ld c6e_ncfg=%d c6e_csi_hold=%#012llx c6e_csi_holds=%ld c6e_csi_rel=%ld/%ld",
                  (unsigned long long)g_c6e_mssb, g_c6e_mssb_done, g_c6e_mssb_n, atomic_load(&g_c6e_ncfg), (unsigned long long)g_c6e_csi, g_c6e_csi_holds,
                  g_c6e_csi_rel_ok, g_c6e_csi_rel_cap);
  g_pb.occ_w = g_pb.ok_w = g_pb.fail_w = 0;
  g_pb.nr = 0;
  pthread_mutex_unlock(&g_pb_mu);
  g_it_max = 0;
  return k < n ? k : n - 1;
}
/* P12 with no usable board list on a slot whose REs may be missing: OAI decodes only with REs; else the MAC
  gets an empty DCI list, as OAI's own decode without a DCI (dci_nr.c: dl_indication with number_of_dcis 0, then
  nb_search_space 0) and the loss is counted. Returns P12's answer. */
static int c6_pdcch_fb(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, nr_phy_data_t *pd, int x, int cause)
{
  if (x == 1 || (x == 2 && c6_have(proc->frame_rx, proc->nr_slot_rx, 2))) {
    c6cls(C6C_PDCCH_FB);
    return 0;
  }
  fapi_nr_dci_indication_t ind;
  memset(&ind, 0, sizeof ind);
  ind.SFN = proc->frame_rx;
  ind.slot = proc->nr_slot_rx;
  ind.number_of_dcis = 0;
  nr_downlink_indication_t dl = {.gNB_index = proc->gNB_id, .module_id = ue->Mod_id, .cc_id = ue->CC_id, .hfn = proc->hfn_rx,
                                 .frame = proc->frame_rx, .slot = proc->nr_slot_rx, .phy_data = pd, .dci_ind = &ind};
  t_p12 = 1;
  ue->if_inst->dl_indication(&dl);
  t_p12 = 0;
  pd->phy_pdcch_config.nb_search_space = 0;
  c6c_loss(g_c6, C6L_PDCCH, x == 2 ? C6LC_MAYBE : cause, -1, now_us());
  c6cls(C6C_OTHER);
  return 1;
}
/* P9 with no board result (or no take entry) on a slot whose REs may be missing: 1 = skip OAI's measurement (the previous
   CSI stays, TS 38.214 5.2.2.5), counted; 0 = OAI measures (REs there) */
static int c6_meas_fb(int frame, int slot, int x, int cause, int res)
{
  if (x == 1 || (x == 2 && c6_have(frame, slot, 13))) {
    c6cls(C6C_CSI_FB);
    return 0;
  }
  c6c_loss(g_c6, C6L_MEAS, x == 2 ? C6LC_MAYBE : cause, res, now_us());
  return 1;
}

/* ---------------------------------------------------------------- per-slot hooks */
/* OAI's own reasons why slot (frame, slot) reads REs in UE_thread (pbch_processing): an SSB
  (get_ssb_index_in_symbol over the slot's symbols, the function pbch_process uses), a PRS occasion
  (pbch_processing's own test) or a neighbour-cell task (a superset of check_neighboring_cells_task, which is
  static: any active neighbour cell, or the blind search slot frame % 256 == 0 with the search on) */
static void p13b_flags(PHY_VARS_NR_UE *ue, int frame, int slot, int *ssb, int *prs, int *ncell)
{
  const NR_DL_FRAME_PARMS *fp = &ue->frame_parms;
  *ssb = *prs = *ncell = 0;
  for (int s = 0; s < fp->symbols_per_slot && !*ssb; s++)
    *ssb = get_ssb_index_in_symbol(ue, s + NR_SYMBOLS_PER_SLOT * slot, slot, frame) >= 0;
  for (int g = 0; g < ue->prs_active_gNBs && !*prs; g++)
    for (int rsc = 0; rsc < ue->prs_vars[g]->NumPRSResources && !*prs; rsc++) {
      const prs_config_t *pc = &ue->prs_vars[g]->prs_resource[rsc].prs_cfg;
      for (int i = 0; i < pc->PRSResourceRepetition && !*prs; i++)
        *prs = (((frame * fp->slots_per_frame + slot) - (pc->PRSResourceSetPeriod[1] + pc->PRSResourceOffset) + pc->PRSResourceSetPeriod[0])
                % pc->PRSResourceSetPeriod[0]) == i * pc->PRSResourceTimeGap;
    }
  /* only the blind search slot (frame % 256 == 0, search on) still forces the RE-only read. Known-neighbour measurement
    tasks now start only in slots whose samples were read (slots read in the RE-only way: every SSB slot among them), through
    ue_fab_p13n in pbch_processing. */
  *ncell = !ue->disable_blind_search && frame % 256 == 0;
}
/* EARLY on / off at a slot boundary (operator mask, watchdog latch); TICKLEAD follows (plugin: samples at the running
  rate, table cleared, relock after 20 ticks) */
static int early_want(int frame, int slot, int pm) /* the decision, before the boundary (C6 disarms first) */
{
  if (!g_e_decide)
    return 0;
  const int req = !!(pm & UE_FAB_EARLY);
  if (req != g_early_req) {
    g_early_req = req;
    g_early_wdoff = 0;
  }
  int on = req && !g_early_wdoff;
  const int trip = g_e_boundary(on);
  if (trip && wd_hold()) { /* count-only, EARLY stays on (each slot's own tick loss falls back to the RE-only read) */
    atomic_fetch_add(&g_early_hold, 1);
  } else if (trip) {
    g_early_wdoff = 1;
    on = 0;
    atomic_fetch_add(&g_early_auto_off, 1);
    LOG_W(PHY, "[ue_fab] EARLY watchdog: 4 events (tick lost / mismatch / clock stall) within 1 s -> EARLY off at %d.%d (back on only by "
               "the operator: SIGUSR1)\n", frame, slot);
  }
  return on;
}
static void early_boundary(int frame, int slot, int on)
{
  if (!g_e_decide)
    return;
  if (on != g_early_on) {
    const int s = g_e_set_tl_us(on ? g_tl_us : 0);
    if (on && s < 0) {
      atomic_fetch_add(&g_early_tl_fail, 1);
      g_early_wdoff = 1;
      on = 0;
      LOG_E(PHY, "[ue_fab] EARLY: TICKLEAD write refused: EARLY stays off\n");
    } else {
      if (on)
        g_e_reset_wd();
      LOG_I(PHY, "[ue_fab] EARLY %s at %d.%d (TICKLEAD %d samples)\n", on ? "ON" : "off", frame, slot, s);
      if (!on && g_early_on && atomic_load(&g_fp_on)) /* named for the live judge */
        LOG_W(PHY, "[fpusch] EARLY off while F-PUSCH is live: the board's DCIs now come ~T+0.65 ms; K2 = 2 grants cannot be served "
                   "(U slot: refused at d_ul_f; S slot: the codeword misses ul_fbuf's slot-before give-up -> nodata / DTX): at gNB "
                   "min_rxtxtime 2 the UL fails until EARLY is back (SIGUSR1)\n");
    }
    g_early_on = on;
  }
}
/* (UE_FAB_WD_HOLD): one line per held watchdog episode, checked every 100 ms, logged at most once a second (the
  counts are cumulative: core stage episodes / refused stage-off requests, PDCCH lane episodes / lane-dead
  FAB_RSTs, EARLY, C6 K_c6). UE_thread only. */
static void hold_log(int frame, int slot)
{
  static uint32_t last[12];
  static int64_t t_chk, t_log;
  if (!wd_hold() || !g_fab)
    return;
  const int64_t t = now_us();
  if (t - t_chk < 100000)
    return;
  t_chk = t;
  uint32_t v[12] = {0};
  const ue_fab_cnt_t *c = ue_fab_counters(g_fab);
  for (int i = 0; i < 4; i++) {
    v[i] = c->wd_hold_ep[i];
    v[4 + i] = c->wd_hold_req[i];
  }
  if (g_pa) {
    pa_cnt_t pk;
    pa_get_counters(g_pa, &pk);
    v[8] = pk.hold_ep;
    v[9] = pk.hold_rst;
  }
  v[10] = atomic_load(&g_early_hold);
  if (g_c6) {
    c6_cnt_t ck;
    c6c_counters(g_c6, &ck);
    v[11] = (uint32_t)ck.hold_kc6;
  }
  if (!memcmp(v, last, sizeof v) || t - t_log < 1000000)
    return;
  t_log = t;
  memcpy(last, v, sizeof v);
  LOG_W(PHY, "[ue_fab] HOLD at %d.%d (watchdogs count-only, nothing left authority, C6 stays armed): stage episodes "
             "pdsch/meas/ul/pdcch %u/%u/%u/%u, stage-off requests %u/%u/%u/%u, PDCCH lane %u (lane-dead FAB_RST %u), EARLY %u, K_c6 %u\n",
        frame, slot, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11]);
}
static void gs_slot_body(void *uev, int frame, int slot);
void ue_fab_slot(void *uev, int frame, int slot) /* UE_FAB_SLOT_CPU=2 sub-segment GS_SLOT */
{
  const int64_t a = gs_in();
  gs_slot_body(uev, frame, slot);
  gs_out(GS_SLOT, a);
}
static void gs_slot_body(void *uev, int frame, int slot)
{
  if (!ue_fab_m() || !cell_init(uev))
    return;
  if (g_prev_pci >= 0 && g_slot_Tus[g_prev_pci] && g_e_hist) /* the previous iteration ended now */
    g_e_hist(EH_ITER_END, now_us() - g_slot_Tus[g_prev_pci]);
  g_prev_pci = (frame & 1) * 20 + slot % 20;
  t_sc_cls = SC_UL; /* until ue_fab_pre classifies a DL slot */
  { /* UE_thread's iteration, time-stamped max per STATS window */
    const int64_t t = now_us();
    if (g_it_prev && t - g_it_prev > g_it_max) {
      struct timespec w;
      clock_gettime(CLOCK_REALTIME, &w);
      g_it_max = t - g_it_prev;
      g_it_frame = frame;
      g_it_slot = slot;
      g_it_wall_ms = (int64_t)w.tv_sec * 1000 + w.tv_nsec / 1000000;
    }
    g_it_prev = t;
  }
  if (g_sigusr1) {
    g_sigusr1 = 0;
    int a = env_mask("UE_FAB"), s = env_mask("UE_FAB_SHADOW");
    const char *ctl = getenv("UE_FAB_CTL");
    if (ctl && *ctl) {
      FILE *f = fopen(ctl, "r");
      int fa, fs, fd = 0;
      if (f && fscanf(f, "%i %i %i", &fa, &fs, &fd) >= 2) {
        a = fa & 63;
        s = fs & 63;
        if (fd > 0 && g_c6) { /* the drill switch, accepted only with UE_FAB_C6_DRILL=1 */
          if (g_c6_drill_ok) {
            atomic_store(&g_c6_drill_n, fd);
            LOG_W(PHY, "[ue_fab] C6 DRILL: the next %d DCI groups are dropped on the host\n", fd);
          } else
            LOG_E(PHY, "[ue_fab] C6 DRILL refused (UE_FAB_C6_DRILL is not 1)\n");
        }
      } else
        LOG_W(PHY, "[ue_fab] SIGUSR1: cannot read \"<UE_FAB> <UE_FAB_SHADOW>\" from UE_FAB_CTL %s: masks unchanged\n", ctl);
      if (f)
        fclose(f);
    }
    c1_sigusr1(ctl);
    s &= ~a;
    if (s & UE_FAB_EARLY) { /* EARLY has no shadow mode */
      LOG_W(PHY, "[ue_fab] SIGUSR1: EARLY (16) has no shadow mode: ignored in UE_FAB_SHADOW\n");
      s &= ~UE_FAB_EARLY;
    }
    if ((a & UE_FAB_EARLY) && !g_e_decide) {
      LOG_E(PHY, "[ue_fab] SIGUSR1: EARLY (16) REFUSED: no early module in the radio plugin\n");
      a &= ~UE_FAB_EARLY;
    }
    g_early_wdoff = 0; /* the operator's word re-arms EARLY after a watchdog auto-off */
    if ((a & UE_FAB_SSBONLY) && !g_c6) {
      LOG_E(PHY, "[ue_fab] SIGUSR1: C6 (32) REFUSED: not set up at start (bit 32 was in no mask, or no C6 module)\n");
      a &= ~UE_FAB_SSBONLY;
      s &= ~UE_FAB_SSBONLY;
    }
    if (g_c6 && (a & UE_FAB_SSBONLY))
      atomic_store(&g_c6_rearm, 1);
    LOG_I(PHY, "[ue_fab] SIGUSR1: UE_FAB=%d UE_FAB_SHADOW=%d from the next slot boundary\n", a, s);
    ue_fab_set_masks(g_fab, a, s);
  }
  /* comparator aging (no_rec / no_oai; shadow no_rec = re-arm events), then the PDCCH watchdog: OFF (authority ->
    shadow, applied by the core's boundary below) and / or ONE FAB_RST PDCCH (bit 1) */
  if (g_pc) {
    int n_old = 0;
    const int nr = pc_boundary_ex(g_pc, frame, slot, now_us(), g_pa ? pa_rst_fence(g_pa) : INT64_MIN, &n_old);
    if (g_pa)
      pa_norec(g_pa, nr, n_old, now_us());
  }
  if (g_pa) {
    const int act = pa_boundary(g_pa, !!(ue_fab_mask(g_fab) & UE_FAB_PDCCH), !!(ue_fab_shadow(g_fab) & UE_FAB_PDCCH), now_us());
    if (act & PA_ACT_OFF) {
      const int oc = pa_off_cause(g_pa);
      ue_fab_stage_off(g_fab, UE_FAB_ST_PDCCH, oc == PA_EV_LANEDEAD ? UE_FAB_WD_DEAD : oc == PA_EV_FLAGGED ? UE_FAB_WD_FLAGGED : UE_FAB_WD_MISSING);
    }
    if (act & PA_ACT_RST) {
      op_stage_reset(NULL, 2); /* FAB_RST bit 1: clears ue_jobdmx dead[1] and the PDCCH cores' state */
      LOG_W(PHY, "[ue_fab] PDCCH re-arm: FAB_RST PDCCH at %d.%d (%s)\n", frame, slot, act & PA_ACT_OFF ? "authority -> shadow" : "shadow");
    }
    if (act & PA_ACT_GIVEUP)
      LOG_E(PHY, "[ue_fab] PDCCH re-arm GIVE-UP at %d.%d: %d FAB_RST PDCCH within %d s did not keep the lane alive; no more re-arms in this"
                 " run (pa_rst_giveup counts the refused ones; authority still drops to shadow)\n",
            frame, slot, pa_cfg(g_pa)->rst_cap_n, pa_cfg(g_pa)->rst_cap_win_us / 1000000);
  }
  /* the effective state changes of THIS boundary are known before they apply (pending SIGUSR1 / watchdog masks, EARLY's
    decision): the C6 controller writes all-ones first, then the core applies them */
  int pm = 0, ps = 0;
  ue_fab_peek_masks(g_fab, &pm, &ps);
  const int eon = early_want(frame, slot, pm);
  c6_ue_slot(uev, frame, slot, eon, pm, ps);
  ue_fab_slot_boundary(g_fab, frame, slot, now_us());
  if (g_c6 && (ue_fab_mask(g_fab) & (UE_FAB_PDSCH | UE_FAB_MEAS | UE_FAB_PDCCH)) != (pm & (UE_FAB_PDSCH | UE_FAB_MEAS | UE_FAB_PDCCH)))
    g_c6_race++; /* the consumers are gated by "REs?" meanwhile */
  regs_apply(0);
  hold_log(frame, slot);
  /* EARLY on / off + its watchdog, then the decision: is THIS slot early? (the plugin's read follows) */
  early_boundary(frame, slot, eon);
  g_slot_Tus[(frame & 1) * 20 + slot % 20] = 0;
  if (g_e_decide) {
    int ssb = 0, prs = 0, ncell = 0, why = -1;
    if (g_early_on)
      p13b_flags(uev, frame, slot, &ssb, &prs, &ncell);
    g_e_decide(frame, slot, g_early_on, ssb, prs, ncell, &why);
  }
  if (!g_st_cfg && g_tp_stats_cfg && g_stats_ms > 0 && ((ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) & UE_FAB_PDCCH)) {
    g_st_cfg = 1;
    g_tp_stats_cfg(g_stats_ms, 0);
  } /* masks changed (SIGUSR1, watchdog): the board switches follow; nothing is written otherwise */
  ctl_start();   /* rfsoc_fabctl once UL is in a mask (no-op otherwise) */
}

static int send_job(ue_fab_job_t *j)
{
  const int ok = j->verdict == 0 && g_tp.send && g_tp.send(&g_tp, j) == 0;
  if (ok)
    atomic_fetch_add(j->stage == UE_FAB_PDSCH ? &g_pdsch_sent : j->stage == UE_FAB_PDCCH ? &g_pdcch_sent
                     : j->stage == UE_FAB_MEAS ? &g_meas_sent : &g_ul_sent, 1);
  return ok;
}
static int send_job_cb(void *j) { return send_job(j); } /* ue_fab_pdsch_issue's send callback */
static int r5s2_sent_cb(void *j) { (void)j; return 1; } /* the R5 sent this slot's job (counted in the R5's statistics) */

/* EARLY on: the job goes out ~0.8 ms earlier (T - TL) while the CSI-RS symbols still come at their time, so the
  deadline is anchored to T(n): max(job + UE_FAB_MEAS_US, T + UE_FAB_MEAS_T_US); EARLY off: unchanged */
static int64_t meas_dl(int64_t t, int64_t T_us)
{
  const int64_t d = t + g_meas_us;
  if (!g_early_on || !T_us)
    return d;
  return T_us + g_meas_t_us > d ? T_us + g_meas_t_us : d;
}
static void gs_pre_body(void *uev, const void *procv, void *pdv);
void ue_fab_pre(void *uev, const void *procv, void *pdv) /* UE_FAB_SLOT_CPU=2 sub-segment GS_PRE */
{
  const int64_t a = gs_in();
  gs_pre_body(uev, procv, pdv);
  gs_out(GS_PRE, a);
}
static void gs_pre_body(void *uev, const void *procv, void *pdv)
{
  t_si_ind = -1;
  c6cls(C6C_SSB);
  if (!ue_fab_m() || !g_cell.valid)
    return;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_t *pd = pdv;
  const int on = ue_fab_mask(g_fab) | ue_fab_shadow(g_fab);
  if (g_r5pc)
    r5pc_snap(uev, proc, now_us());
  if (g_rl_k1)
    k1log_slot(uev, proc, now_us());
  if (g_rl_ul)
    ullog_slot(uev, proc, now_us());
  if (g_r5s2_on && !g_r5s2.armed) /* the UL-only slot mask the next window publishes (the R5 sends no PDCCH job there) */
    g_r5s2.ulmask = r5s2d_ulmask((PHY_VARS_NR_UE *)uev);
  if (g_r5s2_on) /* attach / heartbeat / window (once per slot, UE_thread) */
    ue_r5s2_slot(proc->frame_rx, proc->nr_slot_rx);
  ul2s_glue_slot(proc);
  ul2a_glue_slot(proc); /* the 0x16 writer's state (arm, token, stall / death, take-back, re-arm; UE_FAB_UL2A only) */
  /* P12 job: the slot's search spaces */
  const int pci = (proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20;
  int64_t T_us = 0;
  int sc_rd = EC_NONE; /* the read's class (catch-up = the host was late at the read) */
  if (g_e_slot) { /* the slot's read (early or RE-only) knows its T(n); the clock model gives its host time */
    int64_t Tb = 0;
    if ((sc_rd = g_e_slot(proc->frame_rx, proc->nr_slot_rx, &Tb, &T_us)) == EC_NONE)
      T_us = 0;
  }
  if (!T_us && (!g_tp_slot_T || g_tp_slot_T(proc->frame_rx, proc->nr_slot_rx, &T_us)))
    T_us = 0; /* T(n) unknown (no clock model / another slot): P12 falls back to entry + 400 us */
  g_pc_T[pci] = T_us;
  g_slot_Tus[pci] = T_us; /* D_tb / D_meas / iteration end / rar_hold */
  if (g_sc_on) /* UE_FAB_SLOT_CLS */
    t_sc_cls = sc_classify((PHY_VARS_NR_UE *)uev, proc, pd, sc_rd);
  g_pc_cause[pci] = -1;
  if ((on & UE_FAB_PDCCH) && pd->phy_pdcch_config.nb_search_space > 0) {
    static __thread u9w_t w[UE_FAB_W_PDCCH];
    ue_fab_job_t j;
    u9w_init(&j.w, w, UE_FAB_W_PDCCH);
    ue_fab_pdcch(&g_cell, pd->phy_pdcch_config.pdcch_config, pd->phy_pdcch_config.nb_search_space, proc->frame_rx,
                 proc->nr_slot_rx, ue_fab_next_tag(g_fab), &j);
    /* symbol rule */
    if (!j.verdict)
      j.verdict = pa_symbol_rule(g_pa, &j);
    const int auth = !!(ue_fab_mask(g_fab) & UE_FAB_PDCCH);
    /* a shadow comparator registers the R5's tag */
    uint32_t r5tag = 0;
    const int r5own = g_r5s2_on && ue_r5s2_owns(R5S2_C_PC, proc->frame_rx, proc->nr_slot_rx, &r5tag);
    if (r5own && j.verdict)
      atomic_fetch_add(&g_r5s2_k[5], 1); /* the A53 would not have sent it (verdict / symbol rule): counted, the R5's job stands */
    int cmode = auth ? (g_pc_audit && c6x(proc->frame_rx, proc->nr_slot_rx) == 1 ? PC_MODE_AUDIT : -1) : PC_MODE_SHADOW;
    if (r5own && cmode == PC_MODE_AUDIT) {
      cmode = -1;
      atomic_fetch_add(&g_r5s2_k[13], 1);
    }
    const int64_t t = now_us();
    if (g_pc && cmode >= 0) /* registered BEFORE the send: the group can be back before a later registration */
      pc_job(g_pc, cmode, proc->frame_rx, proc->nr_slot_rx, r5own ? r5tag : j.tag, T_us, t);
    int cause = -1;
    if (r5own) {
      /* sent by the R5 (~1 slot earlier): an early job for P12's deadline rule */
    } else if (j.verdict) {
      cause = PC_US_VERDICT;
      if (g_c6)
        c6c_verdict(g_c6, C6L_PDCCH, j.verdict);
    }
    else if (!pa_may_send(g_pa, T_us, t))
      cause = PC_US_HOSTLATE; /* its CORESET bank may be gone */
    else {
      const int rc = g_tp.send ? g_tp.send(&g_tp, &j) : -1;
      if (rc == 0) {
        atomic_fetch_add(&g_pdcch_sent, 1);
        if (T_us && g_e_hist) /* PDCCH job send - T(n) (early slots: before T, the TL sweep's number) */
          g_e_hist(EH_JOB_SEND, t - T_us);
      } else
        cause = rc == -2 ? PC_US_PREGRID : PC_US_SEND;
    }
    g_pc_sent[pci] = cause < 0;
    g_pc_cause[pci] = cause;
    g_pc_tsend[pci] = r5own && T_us ? T_us - 1 : t; /* the R5's job went out before T(n) (an "early" slot for P12) */
    if (g_sc_on && T_us) { /* the PDCCH job against T(n) by slot class */
      if (cause < 0) {
        sc_add(&g_sc[t_sc_cls].pc_n);
        atomic_fetch_add_explicit(&g_sc[t_sc_cls].pc_sum, t - T_us, memory_order_relaxed);
        sc_max(&g_sc[t_sc_cls].pc_max, t - T_us);
      } else if (cause == PC_US_HOSTLATE)
        sc_add(&g_sc[t_sc_cls].pc_hl);
    }
    if (cause >= 0 && g_tbl) /* one record per PDCCH job not sent */
      tbl_pc_note(proc, cause, j.verdict, pd->phy_pdcch_config.nb_search_space, j.tag, T_us, t);
    if (cause >= 0) {
      atomic_fetch_add(&g_pc_us[cause], 1);
      if (g_pc && cmode >= 0)
        pc_unsent(g_pc, j.tag, cause);
    }
    if (g_r5pc) /* the R5's job for this slot vs this one, the learner, the RL_T_PDCCH record */
      r5pc_slot(proc, pd, &j, cause, T_us, t, (auth ? 1 : 2) | (g_r5pc_on ? 4 : 0));
  } else {
    g_pc_sent[pci] = 0;
    if (g_r5pc && (on & UE_FAB_PDCCH)) /* no search space -> the R5 must issue no job either */
      r5pc_slot(proc, pd, NULL, -1, T_us, 0, 0);
  }
  /* P9 jobs: CSI-IM, then the CSI-RS resources (OAI's order in pdsch_processing). shadow entries wait UE_FAB_SH_WAIT_US
    for both results (record + OAI's own measurement); the RX gain term is read per job (the AGC moves it; in
    shadow the finisher uses the term OAI's own dBm used, see ue_fab_p9_oai). (1) every entry is REGISTERED BEFORE
    its job is sent: a CSI-IM record can be back in ~10 us, before a registration made after the send; a job that
    is then not sent is marked (ue_fab_meas_unsent). (2) MEAS authority: take entries (P9 takes the result),
    deadline D_meas = job + UE_FAB_MEAS_US; TRS (csi_type 0) stays a shadow entry (OAI keeps it) */
  if (on & UE_FAB_MEAS) {
    static __thread u9w_t w[UE_FAB_W_MEAS];
    ue_fab_job_t j;
    const int auth = !!(ue_fab_mask(g_fab) & UE_FAB_MEAS);
    PHY_VARS_NR_UE *ue = uev;
    const int gain_term = (int)openair0_cfg_g[ue->rf_map.card].rx_gain[0] - (int)openair0_cfg_g[ue->rf_map.card].rx_gain_offset[0];
    int any = pd->csiim_vars.active == 1;
    for (int res = 0; res < MAX_CSI_RES_SLOT; res++)
      any |= pd->csirs_vars[res].active == 1;
    const int audit = auth && any && g_meas_audit > 0 && (g_audit_ctr++ % (unsigned)g_meas_audit) == 0 &&
                      c6x(proc->frame_rx, proc->nr_slot_rx) == 1;
    if (pd->csiim_vars.active == 1) {
      u9w_init(&j.w, w, UE_FAB_W_MEAS);
      const uint32_t tag = ue_fab_next_tag(g_fab);
      ue_fab_meas(&g_cell, NULL, &pd->csiim_vars.csiim_config_pdu, 0, proc->frame_rx, proc->nr_slot_rx, tag, &j);
      int reg = 0;
      if (j.verdict == 0) {
        const int64_t t = now_us();
        ue_fab_meas_reg_t r = {.tag = tag, .frame = proc->frame_rx, .slot = proc->nr_slot_rx, .hfn = proc->hfn_rx, .kind = 2,
                               .deadline_us = auth ? meas_dl(t, T_us) : t + g_sh_wait_us, .shadow = !auth, .t_job_us = t,
                               .take = auth, .audit = audit};
        reg = ue_fab_meas_register(g_fab, &r) == 0;
      }
      const int sent = send_job(&j);
      if (reg && !sent)
        ue_fab_meas_unsent(g_fab, tag);
      if (g_c6 && j.verdict)
        c6c_verdict(g_c6, C6L_MEAS, j.verdict);
      atomic_fetch_add(&g_meas_v[sent ? 0 : j.verdict == 0 ? 1 : (j.verdict >= 1 && j.verdict <= 6) ? j.verdict + 1 : 8], 1);
    }
    for (int res = 0; res < MAX_CSI_RES_SLOT; res++)
      if (pd->csirs_vars[res].active == 1) {
        u9w_init(&j.w, w, UE_FAB_W_MEAS);
        const uint32_t tag = ue_fab_next_tag(g_fab);
        const fapi_nr_dl_config_csirs_pdu_rel15_t *c = &pd->csirs_vars[res].csirs_config_pdu;
        ue_fab_meas(&g_cell, c, NULL, res, proc->frame_rx, proc->nr_slot_rx, tag, &j);
        const int take = auth && c->csi_type != 0; /* TRS stays with OAI (compared only) */
        if (c->csi_type == 0 && g_c6)
          atomic_fetch_or(&g_c6_trs, 1ull << ((proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20));
        int reg = 0;
        if (j.verdict == 0) {
          const int64_t t = now_us();
          ue_fab_meas_reg_t r = {.tag = tag, .frame = proc->frame_rx, .slot = proc->nr_slot_rx, .hfn = proc->hfn_rx,
                                 .kind = 1, .res = res, .deadline_us = take ? meas_dl(t, T_us) : t + g_sh_wait_us, .shadow = !take,
                                 .t_job_us = t, .take = take, .audit = take && audit,
                                 .cfg = {.n_fft = g_cell.fft, .nrx = g_cell.nrx, .ports = j.ports, .start_rb = c->start_rb,
                                         .nr_of_rbs = c->nr_of_rbs, .freq_density = c->freq_density,
                                         .bitmap = c->measurement_bitmap, .rx_gain_term = gain_term}};
          reg = ue_fab_meas_register(g_fab, &r) == 0;
        }
        const int sent = send_job(&j);
        if (reg && !sent)
          ue_fab_meas_unsent(g_fab, tag);
        if (g_c6 && j.verdict)
          c6c_verdict(g_c6, C6L_MEAS, j.verdict);
        atomic_fetch_add(&g_meas_v[sent ? 0 : j.verdict == 0 ? 1 : (j.verdict >= 1 && j.verdict <= 6) ? j.verdict + 1 : 8], 1);
      }
  }
  c6cls(C6C_SSB); /* pbch_processing's reads follow (PBCH, PRS) */
}

void ue_fab_si_stash(int si)
{
  if (fph_probing)
    return; /* OAI's DCI path on the F-PUSCH probe shadow */
  t_si_ind = si;
}

/* P7: compile, decide the owner, register, send */
/* P8 decision per (frame parity, slot, codeword): written by P7 in UE_thread, read by P8 in slot n's DL actor (the
   entry is reused 2 frames later; the actors finish within a few slots) */
static atomic_int g_p8[2 * 20][2];
static inline atomic_int *p8_at(int frame, int slot, int cw) { return &g_p8[(frame & 1) * 20 + slot % 20][cw & 1]; }
static void gs_p7_body(void *uev, const void *procv, void *pdv);
/* the slots (index % 20, mu 1) OAI's RX processing skips (nr_ue_slot_select = NR_UPLINK_SLOT: all 14 symbols UL;
  nr-ue.c runs the DL part only for DOWNLINK / MIXED), so the A53 never builds their PDCCH job: R5S2_V | mask, 0 =
  unknown / FDD / not mu 1 */
static uint32_t r5s2d_ulmask(PHY_VARS_NR_UE *ue)
{
  const fapi_nr_config_request_t *cfg = &ue->nrUE_config;
  if (cfg->cell_config.frame_duplex_type == FDD || ue->frame_parms.slots_per_frame != 20)
    return 0;
  const fapi_nr_tdd_table_t *t = &cfg->tdd_table;
  const int per = t->tdd_period_in_slots;
  if (!t->max_tdd_periodicity_list || per <= 0 || 20 % per)
    return 0;
  uint32_t m = 0;
  for (int s = 0; s < 20; s++) {
    const fapi_nr_max_tdd_periodicity_t *c = &t->max_tdd_periodicity_list[s % per];
    if (c->num_dl_ul_symbols_list.num_dl != NR_SYMBOLS_PER_SLOT && c->num_dl_ul_symbols_list.num_ul == NR_SYMBOLS_PER_SLOT)
      m |= 1u << s;
  }
  return m && m != 0xFFFFFu ? R5S2_V | m : 0;
}
void ue_fab_p7(void *uev, const void *procv, void *pdv) /* UE_FAB_SLOT_CPU=2 sub-segment GS_P7 */
{
  const int64_t a = gs_in();
  gs_p7_body(uev, procv, pdv);
  gs_out(GS_P7, a);
}
static void gs_p7_body(void *uev, const void *procv, void *pdv)
{
  if (g_fack_req && procv) {
    const UE_nr_rxtx_proc_t *pp = procv;
    atomic_store(&g_fk_nowait[(pp->frame_rx & 1) * 20 + pp->nr_slot_rx % 20], 0);
  }
  if (!ue_fab_m() || !g_cell.valid)
    return;
  PHY_VARS_NR_UE *ue = uev;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_t *pd = pdv;
  const int on = ue_fab_mask(g_fab) | ue_fab_shadow(g_fab);
  int8_t rl_act[2] = {-1, -1}, rl_ver[2] = {-1, -1};
  t_rl_jmask = 0; /* RL_T_JOB of this slot */
  int r5took = 0, r5oai = 0; /* the A53 took the R5's TB of this slot / OAI decodes the slot */
  for (int c = 0; c < pd->n_dlsch_codewords && c < 2; c++) {
    NR_UE_DLSCH_t *d = &pd->dlsch[c];
    atomic_store(p8_at(proc->frame_rx, proc->nr_slot_rx, c), UE_FAB_P8_OAI);
    if (!d->active || !(on & UE_FAB_PDSCH))
      continue;
    const fapi_nr_dl_config_dlsch_pdu_rel15_t *p = &pd->dlsch_config;
    const int pid = p->harq_process_nbr, ndi = d->cw_info.new_data_indicator;
    const int bc = d->rnti_type != TYPE_C_RNTI_; /* broadcast context 32 (HARQ rules) */
    if (g_fack_req && ndi && !bc)
      ue_fab_fack_newdata(g_fab, c, pid);
    static __thread u9w_t w[UE_FAB_W_PDSCH];
    ue_fab_job_t j;
    u9w_init(&j.w, w, UE_FAB_W_PDSCH);
    const uint32_t tag = ue_fab_next_tag(g_fab);
    ue_fab_pdsch(&g_cell, p, d->rnti, d->rnti_type, t_si_ind, bc ? 32 : pid, ndi, proc->frame_rx, proc->nr_slot_rx, tag, &j);
    /* on a slot whose REs do not (surely) reach the host no round goes to OAI, whatever the stage's mode: a shadow TB
      there is a counted NACK, an authority TB follows the C6 owner rule */
    const int nore = atomic_load(&g_c6_on) && c6x(proc->frame_rx, proc->nr_slot_rx) != 1;
    const int shadow = !(ue_fab_mask(g_fab) & UE_FAB_PDSCH) && !nore;
    const int sh_nore = !(ue_fab_mask(g_fab) & UE_FAB_PDSCH) && nore;
    int ndi_job = ndi;
    int act = sh_nore ? UE_FAB_P8_NACK
              : shadow ? UE_FAB_P8_OAI
              : atomic_load(&g_c6_on) ? ue_fab_pdsch_decide_c6(g_fab, c, bc ? 32 : pid, ndi, j.verdict == 0, nore, &ndi_job)
                                      : ue_fab_pdsch_decide(g_fab, c, bc ? 32 : pid, ndi, j.verdict == 0);
    if (g_c6 && j.verdict && j.verdict != 6 && (!g_c6e || c6e_tb_vclass(j.verdict)))
      c6c_verdict(g_c6, C6L_TB, j.verdict);
    if (ndi_job != ndi) { /* the board's first reception of this TB: new-data bit w1[29] clears its soft buffer */
      u9w_init(&j.w, w, UE_FAB_W_PDSCH);
      ue_fab_pdsch(&g_cell, p, d->rnti, d->rnti_type, t_si_ind, bc ? 32 : pid, ndi_job, proc->frame_rx, proc->nr_slot_rx, tag, &j);
    }
    int sent = 0;
    /* the A53's own job (j) is only compared (new-data bit) */
    uint32_t r5tag = 0;
    int r5own = 0;
    if (g_r5s2_on && c == 0 && (act == UE_FAB_P8_BOARD || (shadow && j.verdict == 0)))
      r5own = ue_r5s2_owns_t(R5S2_C_PD, proc->frame_rx, proc->nr_slot_rx,
                             g_slot_Tus[(proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20], &r5tag);
    else if (g_r5s2_on && c == 0 && act == UE_FAB_P8_OAI && g_r5s2.attached) {
      r5oai = 1;
      const int rn = ue_r5s2_ndi(r5s2_a20(proc->frame_rx, proc->nr_slot_rx));
      if (rn >= 0) atomic_fetch_add(&g_r5s2_k[12], 1); /* the R5 sent a job OAI decodes itself: its record is rec_unknown */
    }
    if (r5own) {
      r5took = 1;
      const int rn = ue_r5s2_ndi(r5s2_a20(proc->frame_rx, proc->nr_slot_rx));
      if (rn >= 0 && rn != ndi_job) atomic_fetch_add(&g_r5s2_k[4], 1);
    }
    /* REGISTER FIRST, then send - the board's record of a small TB can come back before a registration made after the
      send. Not sent (refused before the board's grid, send error): round 0 -> software, also as the TB's owner,
      the entry is voided; later round -> NACK (the entry becomes the immediate NACK); a shadow job not sent:
      voided (nothing to compare). Table full: nothing is sent, OAI decodes. */
    const int want = act == UE_FAB_P8_BOARD || (shadow && j.verdict == 0);
    const int64_t t_job = now_us();
    /* the board decides this TB's HARQ-ACK bit (a board job with HARQ feedback, C-RNTI or TC-RNTI, F-ACK in force) */
    const int fk = g_fack_req && act == UE_FAB_P8_BOARD && want && p->k1_feedback
                   && (d->rnti_type == TYPE_C_RNTI_ || d->rnti_type == TYPE_TC_RNTI_) && fack_on();
    if (g_fack_req && c == 0 && act == UE_FAB_P8_BOARD && want && !fk)
      atomic_fetch_add(&g_fk_cnt[7], 1);
    if (g_tbl) /* the DCI side BEFORE the registration (the core's result joins it); act OAI, not sent: a P7-only record */
      tbl_p7_note(proc, pd, p, d, c, pid, ndi, ndi_job, act, j.verdict, want, t_job);
    if (act != UE_FAB_P8_OAI || want) {
      ue_fab_tb_reg_t r = {.tag = act == UE_FAB_P8_NACK ? 0 : r5own ? r5tag : tag, .frame = proc->frame_rx, .slot = proc->nr_slot_rx,
                           .hfn = proc->hfn_rx, .cw = c, .pid = pid, .rnti = d->rnti, .rnti_type = d->rnti_type,
                           .tbs = d->cw_info.TBS, .k1 = p->k1_feedback, .slots_per_frame = ue->frame_parms.slots_per_frame,
                           .deadline_us = shadow ? t_job + g_sh_wait_us
                                                 : g_early_on && g_slot_Tus[(proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20]
                                                       ? g_slot_Tus[(proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20] + g_dtb_us
                                                       : t_job + g_tb_us,
                           .immediate_nack = act == UE_FAB_P8_NACK,
                           .shadow = shadow, .t_job_us = t_job, .c6_nore = nore, .fack = fk, .new_data = ndi_job};
      if (fk)
        r.deadline_us = t_job + g_fack_miss_us; /* the "missing" backstop (no TX-time deadline: the bit is the board's) */
      act = ue_fab_pdsch_issue(g_fab, &r, act, want, c, bc ? 32 : pid, ndi, r5own ? r5s2_sent_cb : send_job_cb, &j, &sent);
      if (g_sc_on && sent && c == 0) { /* the PDSCH job against T(n) (D_job = T + 1300 us) by slot class */
        const int64_t T = g_slot_Tus[(proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20];
        if (T) {
          sc_add(&g_sc[t_sc_cls].p7_n);
          atomic_fetch_add_explicit(&g_sc[t_sc_cls].p7_sum, t_job - T, memory_order_relaxed);
          sc_max(&g_sc[t_sc_cls].p7_max, t_job - T);
          if (t_job - T > 1300) sc_add(&g_sc[t_sc_cls].p7_late);
        }
      }
      if (fk && c == 0 && sent && act == UE_FAB_P8_BOARD) /* the same flag as the entry's (an unsent job clears both) */
        atomic_store(&g_fk_nowait[(proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20], 1 + (proc->frame_rx & 1023) * 20 + proc->nr_slot_rx);
    }
    if (g_c6) { /* the reset went out; losses counted */
      if (sent && ndi_job != ndi)
        ue_fab_c6_reset_sent(g_fab, c, bc ? 32 : pid);
      if (nore && act == UE_FAB_P8_NACK)
        c6c_loss(g_c6, C6L_TB, sh_nore ? C6LC_TRANS : j.verdict ? C6LC_VERDICT : sent ? C6LC_OTHER : C6LC_UNSENT, j.verdict, now_us());
      else if (nore && act == UE_FAB_P8_OAI)
        c6c_loss(g_c6, C6L_TB, C6LC_FULL, 0, now_us()); /* table full: OAI decodes what is there (zf counted) */
      else if (act == UE_FAB_P8_BOARD)
        c6c_ok(g_c6, C6L_TB);
    }
    atomic_fetch_add(&g_pdsch_v[sent ? 0 : j.verdict == 0 ? 1 : (j.verdict >= 2 && j.verdict <= 6) ? j.verdict : 7], 1);
    atomic_store(p8_at(proc->frame_rx, proc->nr_slot_rx, c), act);
    rl_act[c] = (int8_t)act, rl_ver[c] = (int8_t)j.verdict;
    if (g_rl) { /* the job exactly as built (after a new-data rebuild), for RL_T_JOB */
      rl_job_t *J = &t_rl_job[c];
      memset(J, 0, sizeof(*J));
      J->cw = (uint8_t)c, J->nw = (uint8_t)(j.w.n > 14 ? 14 : j.w.n < 0 ? 0 : j.w.n), J->verdict = (int8_t)j.verdict, J->act = (int8_t)act;
      J->ctx = (uint8_t)(bc ? 32 : pid), J->ndi = (uint8_t)ndi, J->ndi_job = (uint8_t)ndi_job, J->rnti_type = (int8_t)d->rnti_type;
      J->rnti = (uint16_t)d->rnti, J->sent = (uint16_t)sent, J->tag = tag, J->tbs = (uint32_t)j.tbs;
      for (int k = 0; k < J->nw; k++)
        J->w[k] = j.w.v[k].w;
      t_rl_jmask |= 1u << c;
    }
  }
  if (g_r5s2_on && !r5took) { /* the R5 SENT this slot's PDSCH, the A53 takes no TB of it (no DCI here, e.g. its DCI copy missed P12's deadline, or
       OAI decodes the slot): the core drops the R5's record / payload at once, counted
       (r5e_void), instead of a stash that waits 20 ms for a registration that never
       comes */
    uint32_t vt = 0;
    if (ue_r5s2_sent_tag(r5s2_a20(proc->frame_rx, proc->nr_slot_rx), &vt))
      ue_fab_r5e_void(g_fab, vt, r5oai, now_us());
  }
  if (g_rl)
    rl_p7(ue, proc, pd, rl_act, rl_ver);
  g_p7_t[(proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20] = now_us(); /* the slot goes to its DL actor next */
  c6cls(C6C_OTHER); /* UE_thread's PBCH / PDCCH reads of this slot are over */
}

/* the DL actor of an early (or caught-up) slot with a software RE consumer waits for the slot's REs: a
  codeword OAI decodes (software owner or shadow), a CSI-IM or CSI-RS occasion (TRS always; the board-measured ones
  too: a wait on REs that are already in costs nothing). Bounded by T + slot + re_timeout and the wall backstop
  (plugin) */
void ue_fab_p13d(void *uev, const void *procv, void *pdv)
{
  (void)uev;
  if (!ue_fab_m() || !g_cell.valid || !g_e_decide)
    return;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_t *pd = pdv;
  const int pci = (proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20;
  c6cls(C6C_OTHER); /* the DL actor's reads are classed by P8 / P9 below */
  if (g_p7_t[pci])
    g_e_hist(EH_DLQ, now_us() - g_p7_t[pci]); /* dlact_queue_delay */
  if (c6x(proc->frame_rx, proc->nr_slot_rx) != 1)
    return; /* MAYBE slots use what is complete */
  if (g_e_slot(proc->frame_rx, proc->nr_slot_rx, NULL, NULL) < EC_EARLY)
    return; /* the RE-only read already waited for every RE of the slot */
  int cons = pd->csiim_vars.active == 1;
  for (int res = 0; res < MAX_CSI_RES_SLOT && !cons; res++)
    cons = pd->csirs_vars[res].active == 1;
  for (int c = 0; c < pd->n_dlsch_codewords && c < 2 && !cons; c++)
    cons = pd->dlsch[c].active && atomic_load(p8_at(proc->frame_rx, proc->nr_slot_rx, c)) == UE_FAB_P8_OAI;
  if (cons)
    g_e_wait_slot(proc->frame_rx, proc->nr_slot_rx);
}

int ue_fab_p8(void *uev, const void *procv, void *pdv, int cw)
{
  (void)uev;
  (void)pdv;
  if (!ue_fab_m() || !g_cell.valid)
    return 0;
  const UE_nr_rxtx_proc_t *proc = procv;
  const int a = atomic_load(p8_at(proc->frame_rx, proc->nr_slot_rx, cw));
  if (a == UE_FAB_P8_OAI)
    c6cls(C6C_PDSCH_SW); /* OAI's PDSCH reads */
  return a == UE_FAB_P8_BOARD || a == UE_FAB_P8_NACK;
}

void ue_fab_p8_oai(int frame, int slot, int pid, int ack, const uint8_t *pdu, uint32_t len)
{
  if (ue_fab_m() && g_fab)
    ue_fab_shadow_oai_t(g_fab, frame, slot, pid, ack, pdu, len, now_us());
}

/* per DL-actor thread, what P9 decided for the occasions of the slot it is processing (CSI-IM = [0], CSI-RS resource
  r = [1 + r]); read by ue_fab_p9_oai (same thread, same slot, right after) */
enum { P9D_OAI = 0, P9D_BOARD, P9D_AUDIT, P9D_FB };
static __thread struct {
  int frame, slot, d, frame_tx, slot_tx;
} t_p9[1 + MAX_CSI_RES_SLOT];

/* SLOT_TX(s) start (processSlotTX, before the MAC's ul_indication prepares slot s's PUCCH / CSI report) */
void ue_fab_txs(int frame, int slot)
{
  if (!ue_fab_m() || !g_ue)
    return;
  const int spf = g_ue->frame_parms.slots_per_frame;
  if (spf <= 0 || spf > 80)
    return;
  __atomic_store_n(&g_txs[((frame & 1023) * spf + slot) % (1024 * spf)], now_us(), __ATOMIC_RELAXED);
}
/* the order rule: RX_IND(MEAS, n) before SLOT_TX(n + rx2tx + 1). (frame_tx, slot_tx) = slot n's
  TX slot n + rx2tx (OAI's proc); returns 1 when SLOT_TX(n + rx2tx + 1) has already started (within the last 5 ms:
  an entry from 1024 frames ago is 10.24 s old) */
static int ord_late(int frame_tx, int slot_tx)
{
  if (!g_ue)
    return 0;
  const int spf = g_ue->frame_parms.slots_per_frame;
  if (spf <= 0 || spf > 80)
    return 0;
  const int L = ((frame_tx & 1023) * spf + slot_tx + 1) % (1024 * spf);
  const int64_t t = __atomic_load_n(&g_txs[L], __ATOMIC_RELAXED);
  return t && now_us() - t < 5000;
}

/* P9 (OAI's DL actor, pdsch_processing, before OAI's CSI-IM / each CSI-RS resource): 1 = the board's result was used,
   skip OAI's own work. MEAS authority only; TRS always stays with OAI. Bounded wait: until the core resolved the entry
   (record + finisher, or D_meas) or D_meas + UE_FAB_MEAS_GRACE_US. */
int ue_fab_p9(void *uev, const void *procv, void *pdv, int res)
{
  if (!ue_fab_m() || !g_cell.valid || !g_fab)
    return 0;
  PHY_VARS_NR_UE *ue = uev;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_t *pd = pdv;
  const int ix = res < 0 ? 0 : 1 + res;
  if (ix > MAX_CSI_RES_SLOT)
    return 0;
  t_p9[ix].frame = proc->frame_rx;
  t_p9[ix].slot = proc->nr_slot_rx;
  t_p9[ix].frame_tx = proc->frame_tx;
  t_p9[ix].slot_tx = proc->nr_slot_tx;
  t_p9[ix].d = P9D_OAI;
  const int auth = !!(ue_fab_mask(g_fab) & UE_FAB_MEAS);
  const int x = c6x(proc->frame_rx, proc->nr_slot_rx);
  if (res >= 0 && pd->csirs_vars[res].csirs_config_pdu.csi_type == 0) {
    if (auth)
      atomic_fetch_add(&g_p9[4], 1); /* TRS: OAI's CFO tracking needs OAI's own estimate */
    if (x != 1 && !(x == 2 && c6_have(proc->frame_rx, proc->nr_slot_rx, 13))) {
      /* counted, and the slot is in the next mask (g_c6_trs, set in ue_fab_pre) -> the controller re-arms */
      c6c_loss(g_c6, C6L_MEAS, C6LC_OTHER, -2, now_us());
      return 1;
    }
    c6cls(C6C_TRS); /* a TRS slot is a mask slot */
    return 0;
  }
  if (!((ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) & UE_FAB_MEAS))
    return x == 1 ? c6cls0(C6C_CSI_FB) : c6_meas_fb(proc->frame_rx, proc->nr_slot_rx, x, C6LC_TRANS, res);
  if (!auth && x != 1)
    return c6_meas_fb(proc->frame_rx, proc->nr_slot_rx, x, C6LC_TRANS, res);
  const int kind = res < 0 ? 2 : 1;
  ue_fab_meas_res_t r;
  const int64_t t0 = now_us();
  int rc, give_up = 0, waited = 0;
  for (;;) {
    if (g_p9_fin) {
      const int64_t a = mono_ns();
      if (ue_fab_meas_fin(g_fab, proc->frame_rx, proc->nr_slot_rx, a / 1000)) {
        const long long d = mono_ns() - a;
        long long m = atomic_load(&g_p9f_max_ns);
        atomic_fetch_add(&g_p9f_ns, d);
        while (d > m && !atomic_compare_exchange_weak(&g_p9f_max_ns, &m, d))
          ;
      }
    }
    const int64_t t = now_us();
    rc = ue_fab_meas_take(g_fab, proc->frame_rx, proc->nr_slot_rx, kind, res < 0 ? -1 : res, give_up, t, &r);
    if (rc != 0)
      break;
    waited = 1;
    if (t > r.deadline_us + g_meas_grace_us)
      give_up = 1;
    else
      usleep(5);
  }
  if (waited) {
    atomic_fetch_add(&g_p9[6], 1);
    const long long w = now_us() - t0;
    long long m = atomic_load(&g_p9_wait_max);
    while (w > m && !atomic_compare_exchange_weak(&g_p9_wait_max, &m, w))
      ;
  }
  if (rc == -2) { /* no take entry: shadow occasion (compared by the shadow path), or no job went out */
    if (auth)
      atomic_fetch_add(&g_p9[3], 1);
    return auth ? c6_meas_fb(proc->frame_rx, proc->nr_slot_rx, x, C6LC_UNSENT, res) : c6cls0(C6C_CSI_FB);
  }
  if (rc < 0) { /* per-occasion fallback: OAI measures and reports (cause counted in the core: mt_fb_*) */
    atomic_fetch_add(&g_p9[2], 1);
    t_p9[ix].d = P9D_FB;
    return c6_meas_fb(proc->frame_rx, proc->nr_slot_rx, x, C6LC_MISSING, res); /* without REs a counted loss */
  }
  if (g_c6) c6c_ok(g_c6, C6L_MEAS);
  if (g_c6e && kind == 1)
    atomic_store(&g_c6e_csi_ok, 1);
  /* the board's result */
  if (kind == 2) {
    /* what nr_ue_csi_im_procedures leaves behind (csi_rx.c:1152-1153); the finisher's value is OAI's, bit for bit, so a
      later fallback CSI-RS sees OAI's own state */
    ue->nr_csi_info->interference_plus_noise_power = r.im_power;
    ue->nr_csi_info->csi_im_meas_computed = true;
  } else if (r.bitmap != 0) {
    /* RSRP dBm with the RX gain term OAI would use now (csi_rx.c:240 reads it at measurement time; the job carried the
       term at P9-job time): dBm is linear in it */
    const int g = (int)openair0_cfg_g[ue->rf_map.card].rx_gain[0] - (int)openair0_cfg_g[ue->rf_map.card].rx_gain_offset[0];
    if (g != r.gain_term) {
      r.o.rsrp_dBm += r.gain_term - g;
      atomic_fetch_add(&g_p9[5], 1);
    }
    atomic_fetch_add(&g_ord[0], 1);
    if (ord_late(proc->frame_tx, proc->nr_slot_tx))
      atomic_fetch_add(&g_ord[1], 1);
    rep_add(0, r.o.cqi, r.o.ri, r.o.i11, r.o.i2);
    /* csi_rx.c:1325-1360: OAI's own report, with the board's values */
    if (ue->if_inst && ue->if_inst->dl_indication) {
      fapi_nr_l1_measurements_t l1;
      ue_fab_meas_fill(&r.o, proc->gNB_id, ue->frame_parms.Nid_cell, &l1);
      fapi_nr_rx_indication_t rx_ind;
      rx_ind.number_pdus = 0;
      nr_fill_rx_indication(&rx_ind, FAPI_NR_MEAS_IND, ue, 0, 0, NULL, proc, (void *)&l1);
      nr_downlink_indication_t dl = {.gNB_index = proc->gNB_id, .module_id = ue->Mod_id, .cc_id = ue->CC_id, .hfn = proc->hfn_rx,
                                     .frame = proc->frame_rx, .slot = proc->nr_slot_rx, .rx_ind = &rx_ind};
      ue->if_inst->dl_indication(&dl);
    }
  }
  if (r.audit && x == 1) { /* OAI measures as well (its report is suppressed in ue_fab_p9_oai); the core compares */
    atomic_fetch_add(&g_p9[1], 1);
    t_p9[ix].d = P9D_AUDIT;
    c6cls(C6C_CSI_AUD);
    return 0;
  }
  atomic_fetch_add(&g_p9[0], 1);
  t_p9[ix].d = P9D_BOARD;
  return 1;
}

/* P9, OAI side: OAI's own result of one CSI occasion. Shadow: paired by identity with the registered shadow entry
  and compared with the board's record. Returns 1 = suppress OAI's own report. A fallback occasion's value is not
  handed to the core (nothing to compare: the board had no usable result); OAI's own CSI-RS deliveries are
  order-checked. */
int ue_fab_p9_oai(int frame, int slot, int kind, int res, const ue_fab_p9_oai_t *v)
{
  if (!ue_fab_m() || !g_fab || !((ue_fab_mask(g_fab) | ue_fab_shadow(g_fab)) & UE_FAB_MEAS))
    return 0;
  const int ix = kind == 2 ? 0 : 1 + res;
  int d = P9D_OAI, ftx = -1, stx = -1;
  if (ix >= 0 && ix <= MAX_CSI_RES_SLOT && t_p9[ix].frame == frame && t_p9[ix].slot == slot) {
    d = t_p9[ix].d;
    ftx = t_p9[ix].frame_tx;
    stx = t_p9[ix].slot_tx;
  }
  int quiet = 0;
  if (d != P9D_FB) {
    const ue_fab_meas_oai_t o = {.frame = frame, .slot = slot, .kind = kind, .res = res, .bitmap = v->bitmap, .rsrp = v->rsrp,
                                 .noise = v->noise, .noise_used = v->noise_used, .im_power = v->im_power, .rsrp_dBm = v->rsrp_dBm,
                                 .gain_term = v->gain_term, .log2_maxh = (int16_t)v->log2_maxh, .ri = (uint8_t)v->ri,
                                 .i11 = (uint8_t)v->i11, .i12 = (uint8_t)v->i12, .i13 = (uint8_t)v->i13, .i2 = (uint8_t)v->i2,
                                 .cqi = (uint8_t)v->cqi, .sinr = v->sinr};
    ue_fab_meas_oai(g_fab, &o, now_us());
    quiet = d == P9D_AUDIT && kind == 1; /* the board's report of this occasion went to the MAC in P9 */
  }
  if (quiet)
    atomic_fetch_add(&g_p9[7], 1);
  else if (kind == 1 && v->bitmap != 0 && ftx >= 0) { /* OAI reports this one itself */
    atomic_fetch_add(&g_ord[2], 1);
    if (ord_late(ftx, stx))
      atomic_fetch_add(&g_ord[3], 1);
    rep_add(1, v->cqi, v->ri, v->i11, v->i2);
  }
  return quiet;
}

/* the plugin's TX pacer asks who sends a UL slot (rfsoc_ue_re_tx.h re_own_filter; TX queue lock held: lock-free) */
static int ul_own_cb(int frame, int slot, int64_t ts_dev)
{
  ue_fab_t *f = g_fab;
  if (!f || !(ue_fab_mask(f) & UE_FAB_UL))
    return -1;
  return frame >= 0 ? ue_fab_ul_owned(f, frame, slot, now_us()) : ue_fab_ul_owned_ts(f, ts_dev, now_us());
}
static void ul_tail_cb(int frame, int slot, int64_t t_us) /* lock-free store in the core */
{
  ue_fab_ul_job_tail(g_fab, frame, slot, t_us);
}
/* a full DL slot of the TDD pattern (as OAI's static nr_ue_slot_select, nr-ue.c, == NR_DOWNLINK_SLOT) */
static int ul_slot_is_dl(const fapi_nr_config_request_t *cfg, int slot)
{
  const fapi_nr_tdd_table_t *t = &cfg->tdd_table;
  if (!t->max_tdd_periodicity_list || t->tdd_period_in_slots <= 0)
    return 1; /* before the TDD configuration (OAI: DL) */
  return t->max_tdd_periodicity_list[slot % t->tdd_period_in_slots].num_dl_ul_symbols_list.num_dl == NR_SYMBOLS_PER_SLOT;
}

/* FABSRC_PRACH_DONE_BEGIN: OAI clears prach_vars->active ONLY in nr_ue_prach_procedures
  (phy_procedures_nr_ue.c:1379-1435), the last call of phy_procedures_nrUE_TX. When P10 takes the slot (returns 1)
  phy_procedures_nrUE_TX returns before it, so a PRACH slot made by the board left the flag set and every later
  slot's job carried the stale PRACH (u7c_slot then drops the slot's PUSCH / PUCCH: no Msg3). Here: the
  same bookkeeping, statement for statement, without generate_nr_prach (the board made the preamble). */
static void p10_prach_done(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc)
{
  NR_UE_PRACH *prach_var = ue->prach_vars[proc->gNB_id];
  if (prach_var->active) {
    fapi_nr_ul_config_prach_pdu *prach_pdu = &prach_var->prach_pdu;
    const int nr_slot_tx = proc->nr_slot_tx;
    if (prach_pdu->prach_slot == nr_slot_tx) {
      ue->tx_power_dBm[nr_slot_tx] = prach_pdu->prach_tx_power;
      const int prach_format = prach_pdu->prach_format;
      const int prach_slots = (prach_format < 4) ? get_long_prach_dur(prach_format, ue->frame_parms.numerology_index) : 1;
      prach_var->num_prach_slots = prach_slots;
    }
    prach_var->active = !(nr_slot_tx == (prach_pdu->prach_slot + prach_var->num_prach_slots - 1));
  }
}
/* FABSRC_PRACH_DONE_END */

/* P10: the UL job from the UL_CONFIG image in phy_data_tx */
/* the c2 pathloss terms the host SENT the board (the last two, and the TX slot of the last send; H5 under g_fp_mu) -
  H2 copies them into the hook, a PHR difference is logged with them */
static int fp_c2_of(NR_UE_MAC_INST_t *mac, fph_ctl_t *c); /* (the g_fp_pl_* / g_fp_phx_* statics: next to g_fp_mu) */
/* OAI's PH / PCMAX bytes for hook k had its tx_power used pathloss term a_pl_b instead of k->a_pl (alpha * PL enters the unclamped
   sum linearly; a clamped tx_power (= P_CMAX) hides the sum: -1) */
static int fp_ph_with(const fph_hook_t *k, int a_pl_b, uint8_t *ph, uint8_t *pc)
{
  if (!k->pl_v || a_pl_b == INT16_MIN || k->tx_power >= k->pcmax)
    return -1;
  int t = k->tx_power + (a_pl_b - k->a_pl);
  if (t > k->pcmax)
    t = k->pcmax;
  fp_phr_bytes(k->pcmax, t, ph, pc);
  return 0;
}
/* ---- F-PUSCH MAC hooks. Every one is inert unless g_fp_on (never in this build). */
int ue_fab_fp_k2ok(int frame, int slot, long k2)
{
  if (fph_probing) /* the probe shadow sees every grant as the board would serve it (and never locks g_fp_mu: H5 holds it) */
    return 1;
  if (!g_fp_on || k2 < 0 || k2 > 32 || atomic_load(&g_fp_sh))
    c1_h1(k2, 0);
  if (!g_fp_on || k2 < 0 || k2 > 32)
    return 0;
  if (atomic_load(&g_fp_sh))
    return 0; /* the host builds every PUSCH itself - OAI's k2 < rx2tx rule stays (mode 3 arms only with every k2 >= rx2tx) */
  pthread_mutex_lock(&g_fp_mu);
  const int r = fph_served(&g_fph.arm, (uint16_t)((fph_abs(frame, slot) + (uint32_t)k2) % FPH_NSLOT));
  pthread_mutex_unlock(&g_fp_mu);
  c1_h1(k2, r);
  return r;
}
int ue_fab_fp_pusch(const ue_fab_fp_pdu_t *p)
{
  ul2s_glue_grant(p); /* nothing else changes */
  ul2a_glue_grant(); /* OAI configured a C-RNTI PUSCH again (the re-arm condition after a revoke; UE_FAB_UL2A only) */
  if (fph_probing) /* a probe grant stays in the shadow's ul_config (the derivation reads it), no pairing record */
    return 0;
  if (!g_fp_on && c1_stopped_dtx(p->pid, p->newdata))
    return 1;
  if (!g_fp_on)
    return 0;
  const uint16_t ul = fph_abs(p->ul_frame, p->ul_slot);
  fph_hook_t k = {.ul = ul, .dl = fph_abs(p->dl_frame, p->dl_slot), .pid = (uint8_t)p->pid, .ndi = (uint8_t)(p->ndi & 1),
                  .newdata = (uint8_t)p->newdata, .rv = (uint8_t)p->rv, .mcs = (uint8_t)p->mcs, .qm = (uint8_t)p->qm,
                  .S = (uint8_t)p->start_symbol, .L = (uint8_t)p->nr_symbols, .rb_start = (uint16_t)p->rb_start,
                  .n_prb = (uint16_t)p->rb_size, .tbs = p->tbs, .tx_power = (int16_t)p->tx_power, .pcmax = (int16_t)p->pcmax};
  { /* (diagnostics only): the pathloss term this grant's tx_power used (OAI's MAC now, as nr_config_pusch_pdu just
       computed it) - the PHR log line of fp_rec_drain compares it with what the board had (fp_pl_*) */
    fph_ctl_t c2;
    memset(&c2, 0, sizeof c2);
    fp_c2_of(get_mac_inst(0), &c2);
    k.a_pl = c2.a_pl, k.pl_v = 1;
  }
  { /* (diagnostics only): how this DCI reached OAI's MAC (P12's outcome of its slot) - a chain event names it */
    const int fi = (p->dl_frame & 1) * 20 + p->dl_slot % 20;
    k.fb = g_pc_fb_abs[fi] == k.dl ? g_pc_fb[fi] : FPH_FB_UNKNOWN;
  }
  pthread_mutex_lock(&g_fp_mu);
  k.a_pl_sent = g_fp_pl_sent, k.a_pl_prev = g_fp_pl_prev, k.c2_slot = g_fp_pl_slot;
  const int srv = fph_served(&g_fph.arm, ul), own = fph_owned(&g_fph.arm, ul);
  /* in mode 3 OAI's PDU stays in ul_config whatever the board does (the host sends it; H10 fills it with the board's
    TB); the pairing record is kept for the slots the board owns */
  const int sh = g_fph.mode == FPH_MODE_SHADOW;
  const int dtx = (sh || !srv) && fph_host_retx_dtx(&g_fph, p->pid, p->newdata);
  if (srv && own) {
    fph_hook(&g_fph, &k);
    fph_drv_tbs(&g_fpd, ul, p->tbs);
    fp_publish();
  }
  pthread_mutex_unlock(&g_fp_mu);
  /* !own while srv: the board MAY own the slot (withdraw / flush pending): keep out, no pairing record */
  return dtx || (srv && !sh);
}
/* H10: > 0 = buf holds the board's TB for this slot (re-made from the mirror, compared with the board's CRC on these
  very bytes), < 0 = DTX (no PUSCH: the board took staged data the host cannot re-make, or no record came), 0 =
  OAI's own nr_ue_get_sdu. fp_shwait in the stats line gives the longest wait and the give-ups (measure live) */
int ue_fab_fp_tb(void *macv, int frame, int slot, int pid, uint32_t tbs, uint8_t *buf)
{
  if (fph_probing)
    return 0;
  if (!g_fp_on)
    return 0;
  if (!atomic_load(&g_fp_sh))
    return 0;
  static int wmax = -1;
  if (wmax < 0) {
    const char *e = getenv("UE_FAB_FP_SH_WAIT_US");
    const int v = e ? atoi(e) : 150;
    wmax = v < 0 ? 0 : v > 400 ? 400 : v;
  }
  C1_TIMER(c1_h10_end);
  const uint16_t ul = fph_abs(frame, slot);
  struct timespec t0, t1;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  long us = 0;
  int r;
  for (;;) {
    pthread_mutex_lock(&g_fp_mu);
    fp_rec_drain(macv); /* the records the record thread queued (as H5 does, same context) */
    r = fph_shadow_build(&g_fph, ul, pid, tbs, buf, (uint32_t)tbs);
    if (r == FPH_SB_TB) { /* OAI's "BSR / PHR sent" actions for the TB that goes on air (H7; under if_mutex), and H4 for this slot */
      uint8_t bt = 0, ph = 0;
      fph_shadow_ce(&g_fph, &bt, &ph);
      if (bt || ph)
        nr_ue_fp_ce_sent(0, bt, ph);
      g_fp_sh_bsr = bt ? (int)ul : -1;
    }
    if (r == FPH_SB_WAIT && us >= wmax) {
      r = fph_shadow_giveup(&g_fph, ul, pid);
      atomic_fetch_add(&g_fp_shw_n, 1);
      fp_ev_log();
    }
    pthread_mutex_unlock(&g_fp_mu);
    if (r != FPH_SB_WAIT)
      break;
    const struct timespec d = {0, 20000};
    nanosleep(&d, NULL);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    us = (t1.tv_sec - t0.tv_sec) * 1000000L + (t1.tv_nsec - t0.tv_nsec) / 1000;
  }
  if (us > atomic_load(&g_fp_shw_max))
    atomic_store(&g_fp_shw_max, us);
  return r == FPH_SB_TB ? 1 : r == FPH_SB_DTX ? -1 : 0;
}
uint32_t ue_fab_fp_staged(int lcid)
{
  if (fph_probing)
    return 0;
  if (!g_fp_on)
    return 0;
  pthread_mutex_lock(&g_fp_mu);
  const uint32_t b = fph_staged_lcid(&g_fph, lcid);
  pthread_mutex_unlock(&g_fp_mu);
  return b;
}
int ue_fab_fp_bsrsent(int frame, int slot)
{
  if (fph_probing)
    return 0;
  if (!g_fp_on)
    return 0;
  if (get_mac_inst(0)->scheduling_info.BSR_reporting_active & NR_BSR_TRIGGER_PERIODIC)
    g_fp_bsr_ev++;
  if (atomic_load(&g_fp_sh))
    return g_fp_sh_bsr == (int)fph_abs(frame, slot);
  pthread_mutex_lock(&g_fp_mu);
  const int r = fph_bsrsent(&g_fph, fph_abs(frame, slot));
  pthread_mutex_unlock(&g_fp_mu);
  return r;
}
/* the driver's callbacks (MAC thread, under g_fp_mu) */
static int fp_io_pull(void *ctx, int lcid, uint8_t *buf, int max)
{
  if (!s7_has(lcid))
    return 0; /* a row of UE_FAB_FP_LCPRE that OAI does not have yet */
  const uint64_t h5_t = h5_now();
  const int h5_r = nr_ue_fp_pull(ctx, lcid, buf, max);
  h5_add(H5_PULL, h5_now() - h5_t);
  return h5_r;
}
static uint32_t fp_io_rlc_bytes(void *ctx, int lcid)
{
  if (!s7_has(lcid))
    return 0;
  NR_UE_MAC_INST_t *mac = ctx;
  const logical_chan_id_t ch = (logical_chan_id_t)lcid;
  mac_rlc_status_resp_t r;
  memset(&r, 0, sizeof r);
  const uint64_t h5_t = h5_now();
  nr_mac_rlc_status_ind(mac->ue_id, 0, 1, &ch, &r);
  h5_add(H5_STAT, h5_now() - h5_t);
  return r.bytes_in_buffer;
}
static int fp_io_send(void *ctx, const uint64_t *w, int n)
{
  (void)ctx;
  static u9w_t st[1100]; /* MAC thread only (g_fp_mu) */
  ue_fab_job_t j;
  if (!g_tp.send || n <= 0 || n > 1100)
    return -1;
  const uint64_t h5_t = h5_now();
  if (h5_defer(w, n)) {
    h5_add(H5_SEND, h5_now() - h5_t);
    return 0;
  }
  memset(&j, 0, sizeof j);
  u9w_init(&j.w, st, 1100);
  j.stage = 128 /* P2_FAB_STG: UQ1 0x1E */, j.lane_bits = 64;
  aue_job(&j);
  for (int i = 0; i < n; i++)
    u9w_push(&j.w, w[i], i == n - 1);
  const int h5_r = g_tp.send(&g_tp, &j) != 0 ? -1 : 0;
  h5_add(H5_SEND, h5_now() - h5_t);
  return h5_r;
}
/* OAI's PUSCH power inputs of c2 (nr_ue_power_procedures.c get_pusch_tx_power_ue, C-RNTI grant; deltaMCS refuses arming, so
  Delta_TF = 0). Both of OAI's branches, in fph_c2_pwr: with p0-AlphaSets + p0-NominalWithGrant, or OAI's Msg3-style
  fallback (P0 = its last RA's preamble target power + msg3-DeltaPreamble, alpha = msg3-Alpha / 1) - the config
  after an RRCReestablishment. Returns -1 (c2 zero but for a_pl = PL) when c2 cannot carry OAI's value: the arm
  check refuses then (ue_fab_fp_stage). */
static int fp_c2_of(NR_UE_MAC_INST_t *mac, fph_ctl_t *c)
{
  int p0 = 0, a_pl = 0, a_nonint = 0, f = 0;
  const int r = mac && mac->current_UL_BWP ? fph_c2_pwr(mac, &p0, &a_pl, &a_nonint, &f) : -1;
  if (r) {
    p0 = 0, a_nonint = 0, f = 0;
    a_pl = mac && mac->current_UL_BWP ? compute_nr_SSB_PL(mac) : 0;
  }
  c->p_o_pusch = (int8_t)p0;
  c->a_pl = (int16_t)a_pl;
  c->a_nonint = a_nonint;
  c->f_pc = (int8_t)f;
  return r;
}
/* PRFIX_GOLIVE_BEGIN: the switch-on of the session, called under g_fp_mu while the driver is not live, from H5 and
  from the RA hold (ue_fab_ra_hold). Going live starts the epoch's start-up flush: the host keeps out of EVERY slot
  from then until the board's FR_OFF - a PRACH / Msg3 slot in there is lost. So it runs only where no random access
  is in flight: in the RA hold (OAI's MAC before init_RA; the hold then waits for the flush) or while OAI is not
  performing an RA. Returns 1 = live. (The body = H5's former switch-on block, unchanged.) */
static int fp_go_live(int frame, int slot)
{
  if (g_fpd.live)
    return 1;
  static const char *last_why;
  const char *why = NULL;
  const char *e = getenv("UE_FAB");
  const int md = atomic_load(&g_fp_mode);
  int sw = fph_switch(e ? (unsigned)strtol(e, NULL, 0) : 0u, fack_on(), md, &why);
  const int cap = atomic_load(&g_fp_cap) == 1, xp = g_tp.send && g_tp_fp_ok && g_tp_fp_ok() == 128;
  if (sw && cap && fph_set_mode(&g_fph, md)) /* the core's mode = the board's (fixed once live) */
    sw = 0, why = "the board's fpusch_mode differs from the one this process went live with";
  if (atomic_load(&g_fp_stop) || !fph_drv_enable(&g_fpd, sw, cap, xp, atomic_load(&g_fp_ep_board))) {
    const char *w = !sw ? why : !cap ? "board" : !xp ? "transport" : atomic_load(&g_fp_ep_board) < 0 ? "board epoch not read" : "stop";
    if (w != last_why)
      LOG_I(PHY, "[fpusch] hooks not live (%s; switch %d capability %d transport %d)\n", w ? w : "?", sw, cap, xp);
    last_why = w;
    return 0;
  }
  (void)aue_live();
  atomic_store(&g_fp_sh, g_fph.mode == FPH_MODE_SHADOW);
  atomic_store(&g_fp_on, 1);
  LOG_I(PHY, "[fpusch] hooks live at %d.%d (%s): epoch %u asked from the daemon; arming waits for the board's tables\n", frame,
        slot, g_fph.mode == FPH_MODE_SHADOW ? "SHADOW, mode 3: OAI's PUSCH PDUs carry the board's TBs" : "authority, mode 2",
        g_fpd.ep_want);
  return 1;
}
/* PRFIX_GOLIVE_END */
/* H5, every MAC TX slot (every state): the switch, then the driver (fph_drv_slot) with OAI's inputs of the slot */
void ue_fab_fp_stage(void *macv, int frame, int slot)
{
  if (!g_fp_req)
    return;
  if (h5_later(macv, frame, slot))
    return; /* the pass runs after P10 of this slot */
  C1_TIMER(c1_h5_end);
  NR_UE_MAC_INST_t *mac = macv;
  const uint16_t now = fph_abs(frame, slot);
  h5_flush(); /* a slot whose P10 did not run: its messages first */
  const uint64_t h5_t = h5_now();
  pthread_mutex_lock(&g_fp_mu);
  aue_pass(frame, slot);
  h5_begin(h5_t);
  if (!g_fpd.live) {
    /* not while a random access is in flight (init_RA done: PRACH / RAR / Msg3 / Msg4 slots ahead) - the start-up flush
      would take those slots; the RA hold or the first H5 after the RA goes live instead */
    if (mac->state == UE_PERFORMING_RA && mac->ra.ra_state != nrRA_UE_IDLE) {
      static int ra_logged;
      if (!ra_logged)
        LOG_I(PHY, "[fpusch] going live deferred at %d.%d: a random access is in flight (the start-up flush would take its slots)\n",
              frame, slot);
      ra_logged = 1;
      pthread_mutex_unlock(&g_fp_mu);
      return;
    }
    if (!fp_go_live(frame, slot)) {
      pthread_mutex_unlock(&g_fp_mu);
      return;
    }
  }
  if (atomic_load(&g_fp_ep_on) == g_fpd.ep_want && (!g_fpd.ep_ack_v || g_fpd.ep_ack != g_fpd.ep_want))
    fph_drv_ep_ack(&g_fpd, g_fpd.ep_want);
  fp_rec_drain(mac);
  h5_mark(H5_REC);
  /* OAI's config generation = the hash of the board tables derived from the live config (fph_derive on a shadow MAC;
    OAI's DCI path runs there with fph_probing set: the hooks it reaches take their probe answers and never lock
    g_fp_mu). Re-derived when the UL BWP / PUSCH config objects move and after every MAC config apply; not while H9
    holds (the apply is about to happen); not after a stop / give-up. At most ONE probe per slot */
  static uintptr_t fpr;
  static uint32_t der_seq = UINT32_MAX;
  const NR_UE_UL_BWP_t *bwp = mac->current_UL_BWP;
  const uintptr_t f = (uintptr_t)bwp ^ (bwp ? (uintptr_t)bwp->pusch_Config ^ ((uintptr_t)bwp->BWPStart << 20) ^ ((uintptr_t)bwp->BWPSize << 40) : 0);
  const int hold = atomic_load(&g_fp_cfg_hold);
  const uint32_t seq = atomic_load(&g_fp_cfg_seq);
  const int quiet = !g_fpd.stopping && !g_fpd.gave_up;
  const int n_rb = g_ue ? g_ue->frame_parms.N_RB_UL : bwp ? bwp->BWPSize : 0;
  int probed = 0;
  if (quiet && (!hold || s7_now()) && mac->state == UE_CONNECTED && bwp && (!g_fp_der_v || f != fpr || seq != der_seq)) {
    fph_derived_t d;
    probed = 1;
    if (s7_derive(mac, n_rb, &d) == 0) {
      g_fp_der_runs++;
      if (d.ms > g_fp_der_ms_max)
        g_fp_der_ms_max = d.ms;
      if (d.bad || d.state_changed || d.n_lc < 0)
        g_fp_der_bad++;
      if (!g_fp_der_v || d.gen != g_fp_der.gen)
        LOG_I(PHY, "[fpusch] tables derived from OAI's config at %d.%d: gen %08x (probe failures %u, state moved %d, LC rows %d, "
                   "PUSCH last symbol %d, PUCCH first symbol %d, cbg %d ptrs %d sri %d; %.3f ms)\n", frame, slot, d.gen, d.bad,
              d.state_changed, d.n_lc, d.pusch_last_sym, d.pucch_first_sym, d.cbg, d.ptrs, d.sri, d.ms);
      g_fp_der = d, g_fp_der_v = 1;
    } else
      g_fp_der_v = 0;
    fpr = f, der_seq = seq;
  } else if (mac->state != UE_CONNECTED)
    g_fp_der_v = 0; /* re-derived after the RA (the C-RNTI is part of the tables) */
  const int der_ok = g_fp_der_v && !g_fp_der.bad && !g_fp_der.state_changed && g_fp_der.n_lc >= 0;
  const uint32_t gen = der_ok ? g_fp_der.gen : 0;
  /* the core and the daemon follow a new derivation only while the board is off (the driver disarms on cfg_gen != tab_gen) */
  if (quiet && der_ok && gen != atomic_load(&g_fp_tabreq_gen) && fph_drv_tables_writable(&g_fpd)
      && aue_tables_ok()
      && fph_set_cfg(&g_fph, &g_fp_der.cfg) == 0) {
    g_fp_tabreq = g_fp_der.cfg;
    atomic_store(&g_fp_tabreq_gen, gen); /* P10: the daemon writes g_fp_tabreq and acknowledges gen in g_fp_tab_gen */
  }
  /* the arm-time check: FPH_CHK_AT slots before the arm can happen, (1) a fresh derivation compared byte for byte with
    the tables the daemon acknowledged (every table, c2 excluded), (2) in another slot the random self-test of
    OAI's extraction vs the field maps; an OAI config apply (seq) or a failure invalidates; selftest_ok =
    fph_chk_ok */
  const uint32_t s7_tg = atomic_load(&g_fp_tab_gen);
  s7_verdict((uint64_t)s7_tg << 32 | seq, der_seq == seq, der_ok, s7_tg);
  int what = fph_chk_due(&g_fp_chk, &g_fpd, (uint64_t)s7_tg << 32 | seq);
  if (what == FPH_CHK_SELFTEST && s7_now() && slot % 5 != 4)
    what = FPH_CHK_NONE;
  if (what && !probed && quiet && !hold) {
    int pass = 0;
    const uint32_t tg = atomic_load(&g_fp_tab_gen);
    if (what == FPH_CHK_DERIVE) {
      fph_derived_t d;
      if (mac->state == UE_CONNECTED && s7_derive(mac, n_rb, &d) == 0) {
        fp_cfg_t x = d.cfg, y = g_fp_tabreq;
        x.p_o_pusch = y.p_o_pusch = 0, x.a_pl = y.a_pl = 0, x.a_nonint = y.a_nonint = 0, x.f_pc = y.f_pc = 0;
        pass = !d.bad && !d.state_changed && d.n_lc >= 0 && tg && tg == d.gen && atomic_load(&g_fp_tabreq_gen) == tg
               && !memcmp(&x, &y, sizeof x);
        if (!pass && !d.bad && !d.state_changed && d.n_lc >= 0 && (!g_fp_der_v || d.gen != g_fp_der.gen))
          g_fp_der = d, g_fp_der_v = 1; /* the config moved under the triggers: the new tables go to the daemon */
      }
    } else {
      long n = 0;
      double ms = 0;
      const long bad = fph_selftest(mac, &g_fp_tabreq, (uint64_t)now * 0x9E3779B97F4A7C15ull ^ g_fp_st_runs, C1_ST_N, &n, &ms);
      g_fp_st_runs++;
      if (ms > g_fp_st_ms_max)
        g_fp_st_ms_max = ms;
      pass = bad == 0 && n >= C1_ST_N && tg && atomic_load(&g_fp_tabreq_gen) == tg;
    }
    fph_chk_done(&g_fp_chk, &g_fpd, what, pass);
    if (!pass) {
      g_fp_st_fail++;
      LOG_E(PHY, "[fpusch] arm-time %s FAILED at %d.%d (tables gen %08x acknowledged %08x): no arm this time\n",
            what == FPH_CHK_DERIVE ? "table compare" : "self-test", frame, slot, gen, tg);
    }
  }
  const int st_ok = fph_chk_ok(&g_fp_chk, &g_fpd);
  NR_UE_SCHEDULING_INFO *si = &mac->scheduling_info;
  static uint8_t bsr_seq, phr_seq, phr_was;
  static unsigned bsr_ev_seen;
  const uint8_t bsr_now = g_fp_bsr_ev != bsr_ev_seen, phr_now = si->phr_info.is_configured && si->phr_info.phr_reporting;
  bsr_seq += (uint8_t)(g_fp_bsr_ev - bsr_ev_seen), phr_seq += phr_now && !phr_was;
  bsr_ev_seen = g_fp_bsr_ev, phr_was = phr_now;
  fph_slot_in_t in;
  memset(&in, 0, sizeof in);
  in.now = now, in.crnti = mac->crnti;
  in.connected = mac->state == UE_CONNECTED, in.ra = mac->state == UE_PERFORMING_RA, in.stop = (uint8_t)atomic_load(&g_fp_stop);
  in.cfg_gen = gen, in.tab_gen = atomic_load(&g_fp_tab_gen), in.cfg_pending = (uint8_t)atomic_load(&g_fp_cfg_hold);
  in.cfg_pending |= (uint8_t)c1_hold(); /* the first arm waits for the R5's DL window (UE_FAB_FP_GATE) */
  /* the arm preconditions OAI's config decides; the PUSCH-last / PUCCH-first symbols come with the table derivation: until then
      the refusing values (no arming) */
  /* the inputs OAI's UL BWP config decides come from fph_oai_cfg. SRS: only a periodic / semi-persistent SRS refuses -
    OAI's gNB always sends an aperiodic-only SRS-Config (do_SRS none), and the old rule srs_Config != NULL never
    let the first live shadow run arm. TP: OAI's get_transformPrecoding - the old input bwp->transform_precoding is
    never written on the UE (0 = "enabled": every arm refused, behind SRS) */
  fph_oaicfg_t oc;
  fph_oai_cfg(bwp, &oc);
  oc.pwr_other |= mac->sc_info.xOverhead_PUSCH || mac->sc_info.rateMatching_PUSCH;
  const int c2_bad = fp_c2_of(mac, &in.c2) != 0; /* c2 before the arm inputs (its range check refuses arming) */
  in.ac = (fph_armcfg_t){.connected = in.connected, .tables_acked = gen && in.tab_gen == in.cfg_gen, .fack_in_force = fack_on(),
                         /* the board's mode must still be the one the session went live with */
                         .mode = atomic_load(&g_fp_mode) == g_fph.mode ? g_fph.mode : 0, .srs_configured = oc.srs_active,
                         .uci_on_pusch = oc.uci_on_pusch, .delta_mcs = oc.delta_mcs, .tp_enabled = oc.tp_enabled,
                         .pusch_last_sym = der_ok ? g_fp_der.pusch_last_sym : 13, .pucch_first_sym = der_ok ? g_fp_der.pucch_first_sym : 0,
                         .cbg = g_fp_der.cbg, .ptrs = g_fp_der.ptrs, .sri = g_fp_der.sri, .selftest_ok = st_ok,
                         .rx2tx = g_fph.arm.rx2tx, .pwr_other = oc.pwr_other || c2_bad};
  in.c1.bsr_per = bsr_now, in.c1.bsr_seq = bsr_seq, in.c1.phr_pend = phr_now, in.c1.phr_seq = phr_seq;
  in.c1.tat_valid = nr_timer_is_active(&mac->time_alignment_timer);
  /* the board applies it to every job after this c1; [57:48] is reserved (the encoder writes 0) */
  in.c1.ta_cur = g_ue ? (int16_t)g_ue->timing_advance : 0, in.c1.ta_slot = 0;
  const NR_timer_t *tt = &mac->time_alignment_timer;
  const uint32_t rem = tt->target > tt->counter ? tt->target - tt->counter : 0;
  in.tat_running = nr_timer_is_active(tt), in.tat_inf = tt->target == UINT_MAX || rem >= FPH_TAT_REACH;
  in.tat_end = (uint16_t)((now + (in.tat_inf ? 0 : rem)) % FPH_NSLOT);
  fph_io_t io;
  memset(&io, 0, sizeof io);
  io.pull = fp_io_pull, io.rlc_bytes = fp_io_rlc_bytes, io.send = fp_io_send, io.ctx = mac;
  for (int r = 0; r < FP_MAX_LC; r++)
    io.lc_queue[r] = g_fph.cfg.lc[r].lcid > 3, io.lc_am[r] = 1; /* SRBs -> Q_hi; AM assumed for every LC (UM: not handled) */
  h5_mark(H5_IN), g_h5_inpass = 1;
  fph_drv_slot(&g_fpd, &in, &io);
  h5_mark(H5_DRV), g_h5_inpass = 0;
  aue_slot();
  if (g_fpd.c2_v && g_fpd.c2_last.a_pl != g_fp_pl_sent) { /* a c2 with a new pathloss term went to the board */
    g_fp_pl_prev = g_fp_pl_sent, g_fp_pl_sent = g_fpd.c2_last.a_pl, g_fp_pl_slot = now;
  }
  atomic_store(&g_fp_ep_want, g_fpd.ep_want);
  { /* the arm state / the first failing precondition into ue.log when it changes (settling counts folded; at most 64
       lines per session, the STATS field fp_armwhy= carries it after that) */
    static char aw_last[96];
    static unsigned aw_n;
    char aw[96];
    fph_drv_armwhy(&g_fpd, aw, (int)sizeof aw);
    if (!strncmp(aw, "settling_", 9))
      aw[8] = 0;
    if (strcmp(aw, aw_last) && aw_n < 64) {
      aw_n++;
      LOG_I(PHY, "[fpusch] arm state at %d.%d: %s (was %s)%s\n", frame, slot, aw, aw_last[0] ? aw_last : "-",
            aw_n == 64 ? " - last such line, see fp_armwhy= in STATS" : "");
      snprintf(aw_last, sizeof aw_last, "%s", aw);
    }
  }
  if (fph_drv_recommit(&g_fpd)) { /* the control thread loads + commits the tables again (only while the board is off) */
    atomic_store(&g_fp_tab_gen, 0);
    LOG_W(PHY, "[fpusch] the board refused the arm with FR_GEN (its table generation is not ours): OFF, tables re-committed "
               "(%u refusals, %s)\n", g_fpd.n_gen_ref, g_fpd.gen_off ? g_fpd.why : "arming goes on");
  }
  if (fph_drv_rst_req(&g_fpd)) {
    op_stage_reset(NULL, 8);
    LOG_E(PHY, "[fpusch] the board never confirmed an epoch flush (%d tries): FAB_RST UL sent, F-PUSCH OFF for this session\n",
          FPH_DRV_GIVEUP);
  }
  c1_slot();
  fp_ev_log(); /* the tick's chain events (unseen / sh_lost) */
  fp_publish();
  if (atomic_load(&g_fp_on) && fph_drv_done(&g_fpd)) {
    atomic_store(&g_c1_was_on, 1);
    atomic_store(&g_fp_on, 0); /* stop confirmed by the board */
    LOG_I(PHY, "[fpusch] stop: the board confirmed the disarm, hooks dead\n");
  }
  h5_end();
  pthread_mutex_unlock(&g_fp_mu);
}
/* H9 before OAI's MAC lock; OAI is about to apply a configuration. OAI v3 runs the apply on the UE's SLOT thread
  (nr-ue.c process_msg_rcc_to_mac), not on the RRC task: the old wait here (<= 50 ms until the board served
  nothing) blocked that thread, and with it the MAC TX path whose driver sends the very disarm it waited for - it
  always ran the full 50 ms. Now: no wait, nothing else changed - the hold still covers the apply, and the driver
  disarms after the apply on the new tables' generation as it always did in practice (the wait never let it see the
  hold). The board serves <= ~2 slots on the old tables after the apply (the old wait left it ~100 + 24). Test:
  fpusch/h9nowait/run.sh */
void ue_fab_fp_cfg_pre(void)
{
  if (!g_fp_on)
    return;
  atomic_store(&g_fp_cfg_hold, 1);
  const unsigned s1 = atomic_load_explicit(&g_fp_pub_seq, memory_order_acquire); /* one seqlock try: a hint for the log only */
  const int b = g_fp_pub.arm.st != FPA_OFF || g_fp_pub.arm.dis_v;
  atomic_thread_fence(memory_order_acquire);
  const int armed = !(s1 & 1) && atomic_load_explicit(&g_fp_pub_seq, memory_order_acquire) == s1 && b;
  if (armed) { /* the line's head is the live judge's boundary marker: keep it */
    atomic_fetch_add(&g_fp_h9_armed, 1u);
    LOG_W(PHY, "[fpusch] H9: the board still armed at a configuration apply - no wait: OAI applies the new config now, the "
               "driver disarms on the new tables' generation (stale tables for <= ~2 slots)\n");
  }
}
/* cg = a CellGroupConfig: H9's hold ends */
void ue_fab_fp_cfg_post(int kind, long key)
{
  if (!g_fp_on)
    return;
  static long mib_key = -1; /* OAI applies the MIB at every decoded PBCH (rrc_UE.c: every BCCH-BCH): only a change counts */
  if (kind == 2 && key == mib_key)
    return;
  if (kind == 2)
    mib_key = key;
  atomic_fetch_add(&g_fp_cfg_seq, 1);
  if (kind == 1)
    atomic_store(&g_fp_cfg_hold, 0);
}
void ue_fab_fp_harq_flush(void)
{
  if (fph_probing)
    return;
  ul2a_glue_flush(); /* OAI's flush_harq_buffers -> the revoke (fence first, then the HARQ epoch; UE_FAB_UL2A only) */
  if (!g_fp_on)
    return;
  pthread_mutex_lock(&g_fp_mu);
  fph_harq_flush(&g_fph);
  pthread_mutex_unlock(&g_fp_mu);
}
/* H11: OAI's MAC stored a new own-SSB RSRP (nr_ue_process_l1_measurements, the UE thread's DL indication, under
  if_mutex): the board's c2 pathloss term follows OAI's at once (fph_drv_c2: a control-only message when c2 changed
  and the board may serve), not at the next UL TX slot's H5 - that lag let the board decide PHs with the old
  pathloss. fp_io_send's buffer is g_fp_mu's, as for H5 */
void ue_fab_fp_pl(void *macv, int frame, int slot)
{
  if (!g_fp_on)
    return;
  NR_UE_MAC_INST_t *mac = macv;
  pthread_mutex_lock(&g_fp_mu);
  if (g_fpd.live) {
    fph_ctl_t c2;
    memset(&c2, 0, sizeof c2);
    fp_c2_of(mac, &c2);
    fph_io_t io;
    memset(&io, 0, sizeof io);
    io.pull = fp_io_pull, io.rlc_bytes = fp_io_rlc_bytes, io.send = fp_io_send, io.ctx = mac;
    const uint16_t now = fph_abs(frame, slot);
    if (fph_drv_c2(&g_fpd, &c2, &io, now) && c2.a_pl != g_fp_pl_sent)
      g_fp_pl_prev = g_fp_pl_sent, g_fp_pl_sent = c2.a_pl, g_fp_pl_slot = now;
  }
  pthread_mutex_unlock(&g_fp_mu);
}
/* the record thread: one ULG_REC packet (len bytes = 4 x the UQ1 samples; 72 = whole, fewer = a fragment after FAB_RST RECORDS);
   the served record's BSR / PHR "sent" actions and the dataInactivityTimer restart go to OAI's MAC under its if_mutex (H7) */
static void fp_rec_in(const uint8_t *p, int len)
{
  atomic_fetch_add(&g_fp_cnt[2], 1);
  if (!g_fp_on || len < 8)
    return;
  const unsigned t = atomic_load_explicit(&g_fp_rq_t, memory_order_relaxed);
  if (t - atomic_load_explicit(&g_fp_rq_h, memory_order_acquire) >= FP_RQ) {
    atomic_store(&g_fp_rq_over, 1);
    return;
  }
  const int n = len / 8 < FP_REC_WORDS ? len / 8 : FP_REC_WORDS;
  memset(g_fp_rq[t % FP_RQ], 0, sizeof g_fp_rq[0]);
  memcpy(g_fp_rq[t % FP_RQ], p, 8 * (size_t)n);
  g_fp_rq_ns[t % FP_RQ] = len / 4;
  atomic_store_explicit(&g_fp_rq_t, t + 1, memory_order_release);
}
/* the core's chain events (unseen / H10 give-up / cons_ndi / sh_lost) into ue.log - one line each, diagnostics only;
  Under g_fp_mu (H5 / H10 / the record drain / exit) */
#define FP_EV_LOG 400
static int nh_p12(uint16_t dl);
static void fp_ev_log(void)
{
  static const char *const fbn[FPH_FB_N] = {"?", "board list", "verdict", "pregrid", "host-late", "send error", "missing", "flagged"};
  static unsigned nk[FPH_EV_N];
  for (; g_fp_ev_seen != g_fph.ev_n; g_fp_ev_seen++) {
    if (g_fph.ev_n - g_fp_ev_seen > FPH_EV || g_fp_ev_logged >= FP_EV_LOG) {
      g_fp_ev_drop++;
      continue;
    }
    const fph_ev_t *e = &g_fph.ev[g_fp_ev_seen % FPH_EV];
    if (e->kind == 0 || e->kind >= FPH_EV_N) {
      g_fp_ev_drop++;
      continue;
    }
    g_fp_ev_logged++;
    const unsigned n = ++nk[e->kind];
    const char *fb = fbn[e->fb < FPH_FB_N ? e->fb : 0];
    char dci[24] = "", prv[40] = "-";
    if (e->dl_v)
      snprintf(dci, sizeof dci, "DCI %u ", e->dl);
    if (e->p_v)
      snprintf(prv, sizeof prv, "DCI %u UL %u", e->p_dl, e->p_ul);
    if (e->kind == FPH_EV_UNSEEN)
      LOG_W(PHY, "[fpusch] chain unseen #%u: %sUL %u pid %u ndi %u newdata %u: OAI's grant, the board never reported it; P12: %s\n", n,
            dci, e->ul, e->pid, e->ndi, e->newdata, fb);
    else if (e->kind == FPH_EV_NOREC)
      LOG_W(PHY, "[fpusch] chain norec #%u: %sUL %u pid %u: H10 gave the slot up (no board record)%s%s%s\n", n, dci, e->ul, e->pid,
            e->dl_v ? "; P12: " : "", e->dl_v ? fb : "", e->w ? " (withdraw window)" : "");
    else if (e->kind == FPH_EV_NDI)
      LOG_W(PHY, "[fpusch] chain cons_ndi #%u: %sUL %u pid %u ndi %u: the board built NEW data, OAI %s; the pid's previous grant %s\n",
            n, dci, e->ul, e->pid, e->ndi, e->newdata ? "new data (the board's retx_no_tb missing)" : "retransmits", prv);
    else
      LOG_W(PHY, "[fpusch] chain sh_lost #%u: UL %u pid %u: a board NEW TB never aired\n", n, e->ul, e->pid);
  }
  static uint32_t nhs, nhl;
  fph_nh_p12(nh_p12); /* the end of every H5 pass: known from the second one on */
  const fph_nh_t *const q = fph_nh();
  if (q->n != nhs) {
    nhs = q->n;
    if (nhl++ < 64)
      LOG_W(PHY, "[c1] nohook #%u (named %u): the fabric served a grant OAI does not know: DCI %u UL %u pid %u ndi %u %s; OAI's DCI list of that slot: %s\n", q->n, q->miss,
            q->dl, q->ul, q->pid, q->ndi, q->retx ? "repeat" : "new data", fbn[q->fb < FPH_FB_N ? q->fb : 0]);
  }
}
/* H5 (MAC thread, under OAI's if_mutex and g_fp_mu): the queued records through the core; OAI's BSR / PHR "sent"
  actions and the dataInactivityTimer restart applied here (H7) - no lock taken on the record thread any more */
/* Default 0 = off. MAC thread, under if_mutex + g_fp_mu */
/* bsr_v = the parsed 64-bit RF_BSR_V (fph_rec_t.bsr; r.v[RF_BSR_V] is never filled - it printed 0 always): short /
  short truncated [2:0] LCG [7:3] index, long / long truncated byte g = LCG g's index */
static void fp_reclog(NR_UE_MAC_INST_t *mac, const uint64_t *w, int ns, const fph_act_t *a, int ph)
{
  static int budget = -1;
  static fph_rec_t r;
  static int rv;
  if (budget < 0) {
    const char *e = getenv("UE_FAB_FP_RECLOG");
    budget = e ? atoi(e) : 0;
    if (budget < 0)
      budget = 0;
  }
  if (!budget)
    return;
  if (ph == 0) {
    rv = ns == 18 && !fph_rec_parse(w, FP_REC_WORDS, &r) && r.v[RF_KIND] <= 2;
    if (!rv)
      return;
  } else if (!rv)
    return;
  const NR_UE_SCHEDULING_INFO *si = &mac->scheduling_info;
  const nr_sr_info_t *sr = &si->sr_info[0];
  uint32_t rem[4] = {0, 0, 0, 0};
  for (int l = 1; l <= 4; l++) {
    const NR_LC_SCHEDULING_INFO *ls = get_scheduling_info_from_lcid(mac, l);
    rem[l - 1] = ls ? ls->LCID_buffer_remain : 0;
  }
  if (ph == 0) {
    LOG_I(PHY, "[fpusch] rec k%u ep%u DCI %u.%u UL %u.%u rsn %u pid %u ndi %u retx %u rv %u tda %u S%u L%u nrb %u tbs %u hi %u lo %u "
               "bsr_t %u bsr_v 0x%llx phr %u pad %u lead %u | act srv %u kind %u bsr %u phr %u | OAI before: SR pend %d cnt %d bsr_act 0x%x "
               "reg_lcid %ld remain %u/%u/%u/%u staged %u/%u/%u/%u\n",
          r.v[RF_KIND], r.v[RF_EPOCH], r.v[RF_DLF], r.v[RF_DLS], r.v[RF_ULF], r.v[RF_ULS], r.v[RF_REASON], r.v[RF_PID], r.v[RF_NDI],
          r.v[RF_RETX], r.v[RF_RV], r.v[RF_TDA], r.v[RF_S], r.v[RF_L], r.v[RF_NRB], r.v[RF_TBS], r.v[RF_HI_BYTES], r.v[RF_LO_BYTES],
          r.v[RF_BSR_T], (unsigned long long)r.bsr, r.v[RF_PHR], r.v[RF_PAD], r.v[RF_LEAD], a->served, a->kind, a->bsr_type, a->phr,
          sr->pending, sr->counter, (unsigned)si->BSR_reporting_active, (long)si->regularBSR_trigger_lcid, rem[0], rem[1], rem[2],
          rem[3], fph_staged_lcid(&g_fph, 1), fph_staged_lcid(&g_fph, 2), fph_staged_lcid(&g_fph, 3), fph_staged_lcid(&g_fph, 4));
  } else {
    budget--;
    LOG_I(PHY, "[fpusch] rec    after H7: SR pend %d cnt %d bsr_act 0x%x reg_lcid %ld (budget left %d)\n", sr->pending, sr->counter,
          (unsigned)si->BSR_reporting_active, (long)si->regularBSR_trigger_lcid, budget);
  }
}
static void fp_rec_drain(NR_UE_MAC_INST_t *mac)
{
  if (atomic_exchange(&g_fp_rq_over, 0))
    g_fpd.resync = 1;
  unsigned h = atomic_load_explicit(&g_fp_rq_h, memory_order_relaxed);
  const unsigned t = atomic_load_explicit(&g_fp_rq_t, memory_order_acquire);
  for (; h != t; h++) {
    fph_act_t a;
    memset(&a, 0, sizeof a);
    fph_drv_rec(&g_fpd, g_fp_rq[h % FP_RQ], FP_REC_WORDS, g_fp_rq_ns[h % FP_RQ], &a);
    c1_rec(g_fp_rq[h % FP_RQ], g_fp_rq_ns[h % FP_RQ]);
    if (a.resync)
      atomic_fetch_add(&g_fp_cnt[3], 1);
    if (g_fph.phx_n != g_fp_phx_seen) { /* a PHR difference (cons_ph): which pathloss would make OAI's bytes the board's? (diagnostics only; at most 40 lines,
         the class counts go to the exit line) */
      g_fp_phx_seen = g_fph.phx_n;
      const fph_phx_t *x = &g_fph.phx;
      uint8_t ps = 0, cs = 0, pp = 0, cp = 0;
      const int rs = fp_ph_with(&x->k, x->k.a_pl_sent, &ps, &cs), rp = fp_ph_with(&x->k, x->k.a_pl_prev, &pp, &cp);
      const int cls = rs < 0 && rp < 0 ? 3 : !rs && ps == x->b_ph && cs == x->b_pc ? 0 : !rp && pp == x->b_ph && cp == x->b_pc ? 1 : 2;
      g_fp_phx_cls[cls]++;
      if (g_fph.phx_n <= 40)
        LOG_W(PHY, "[fpusch] PHR differs #%u UL %u (DCI %u): board PH %u PCMAX %u, OAI PH %u PCMAX %u (tx %d pcmax %d, PRB %u@%u qm %u); "
                   "OAI's a_pl %d, sent to the board %d (TX slot %u) / before %d -> OAI's PH with them %d / %d: %s\n",
              g_fph.phx_n, x->ul, x->k.dl, x->b_ph, x->b_pc, x->o_ph, x->o_pc, x->k.tx_power, x->k.pcmax, x->k.n_prb, x->k.rb_start,
              x->k.qm, x->k.a_pl, x->k.a_pl_sent, x->k.c2_slot, x->k.a_pl_prev, rs ? -1 : ps, rp ? -1 : pp,
              cls == 0 ? "= the board's with the last pathloss sent (c2 lag)" : cls == 1 ? "= the board's with the pathloss before (c2 lag)"
              : cls == 2 ? "UNEXPLAINED by the pathloss" : "tx clamped at P_CMAX: not decidable");
    }
    const int sh = g_fph.mode == FPH_MODE_SHADOW;
    fp_reclog(mac, g_fp_rq[h % FP_RQ], g_fp_rq_ns[h % FP_RQ], &a, 0);
    if (!sh && a.served && (a.bsr_type || a.phr))
      nr_ue_fp_ce_sent(0, a.bsr_type, a.phr);
    fp_reclog(mac, g_fp_rq[h % FP_RQ], g_fp_rq_ns[h % FP_RQ], &a, 1);
    /* the board's new TB (kind 0) gets the same */
    if (!sh && a.served && a.kind == FK_NEW && mac->data_inactivity_timer)
      nr_timer_start(mac->data_inactivity_timer);
  }
  atomic_store_explicit(&g_fp_rq_h, h, memory_order_release);
  fp_ev_log();
}

#include "executables/ue_fab_ul2a.h"
int ue_fab_p10(void *uev, const void *procv, void *pdv)
{
  const char h5_x __attribute__((cleanup(h5_p10_end), unused)) = 0;
  if (!ue_fab_m() || !g_cell.valid)
    return 0;
  PHY_VARS_NR_UE *ue = uev;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_tx_t *pd = pdv;
  const int on = ue_fab_mask(g_fab) | ue_fab_shadow(g_fab);
  const int idx = (proc->frame_tx & 1) * 20 + proc->nr_slot_tx % 20;
  g_ul_auth[idx] = 0;
  if (!(on & UE_FAB_UL))
    return 0;
  /* the job's lead at this point = its air time (OAI's TX timestamp on the board counter) - the board's now, in us;
    ue_ul_job refuses a job that arrives with less than D_ul = 500 us */
  const int64_t t_p10 = now_us();
  int lead_us = INT32_MIN;
  if (g_tp_board_now && g_tp_first_ts) {
    const int64_t bn = g_tp_board_now(), ft = g_tp_first_ts();
    const double fs = ue->frame_parms.samples_per_subframe * 1000.0;
    if (bn >= 0 && ft >= 0 && fs > 0)
      lead_us = (int)((double)((int64_t)proc->timestamp_tx + ft - bn) * 1e6 / fs);
  }
  const int cover = lead_us != INT32_MIN && lead_us < atomic_load(&g_ul_guard_us);
  fapi_nr_ul_config_request_pdu_t pdus[5];
  u7c_opt_t opt[5];
  int n = 0;
  const uint8_t *tb = NULL;
  memset(opt, 0, sizeof(opt));
  NR_UE_PRACH *pr = ue->prach_vars[proc->gNB_id];
  int tab_miss = 0; /* a table the slot needs is not on the board */
  if (pr->active) {
    pdus[n].pdu_type = FAPI_NR_UL_CONFIG_TYPE_PRACH;
    pdus[n].prach_config_pdu = pr->prach_pdu;
    const int row = u7c_prach_row(&pr->prach_pdu);
    if (row >= 0 && (row >= atomic_load(&g_xu_rows) || !atomic_load(&g_ru_ok))) {
      atomic_fetch_add(&g_ul_tab, 1);
      tab_miss = 1;
    }
    opt[n++].gain = ul_gain(); /* was 0x400 */
  }
  if (pd->ulsch.status == NR_ACTIVE) {
    pdus[n].pdu_type = FAPI_NR_UL_CONFIG_TYPE_PUSCH;
    pdus[n].pusch_config_pdu = pd->ulsch.pusch_pdu;
    tb = ue->ul_harq_processes[pd->ulsch.pusch_pdu.pusch_data.harq_process_id].payload_AB;
    opt[n++].gain = ul_gain(); /* was 0x400 */
  }
  if (pd->srs_vars.active) {
    pdus[n].pdu_type = FAPI_NR_UL_CONFIG_TYPE_SRS;
    pdus[n].srs_config_pdu = pd->srs_vars.srs_config_pdu;
    const int sl = srs_slot(&pd->srs_vars.srs_config_pdu);
    if (sl < 0) {
      atomic_fetch_add(&g_ul_srs_tab, 1);
      tab_miss = 1;
    } else
      opt[n].srs_table_slot = (uint8_t)sl;
    opt[n++].gain = ul_gain(); /* was 0x400 */
  }
  for (int k = 0; k < 2; k++)
    if (pd->pucch_vars.active[k]) {
      pdus[n].pdu_type = FAPI_NR_UL_CONFIG_TYPE_PUCCH;
      pdus[n].pucch_config_pdu = pd->pucch_vars.pucch_pdu[k];
      opt[n++].gain = ul_gain(); /* was 0x400 */
    }
  static __thread fkh_uci_t fk_u; /* F-ACK in force with UL authority: the PUCCH goes as a UCI_JOB */
  int fk_n = 0;
  /* an owned slot's PUCCH is the UCI pass's (counted hdronly when nothing else is in it: the main job still goes) */
  const int b6d_own = g_b6d.on && b6d_p10_own(&g_b6d, proc->frame_tx, proc->nr_slot_tx, n);
  if (g_fack_req && fack_on() && (ue_fab_mask(g_fab) & UE_FAB_UL) && !b6d_own)
    fk_n = fack_p10(ue, proc, pdus, opt, &n, &fk_u);
  if (g_rl_k1)
    k1log_pucch(ue, proc, pd, fk_n);
  int fp_srv = 0, fp_S = 0, fp_L = 0;
  if (g_fp_on && !atomic_load(&g_fp_sh)) { /* mode 3 = the host's job always goes (the board sends none) */
    const uint16_t t = fph_abs(proc->frame_tx, proc->nr_slot_tx);
    int r_srv = 1; /* no consistent read in 64 tries = keep out (DTX at worst) */
    (void)fp_pub_served(t, &r_srv, &fp_S, &fp_L);
    fp_srv = r_srv;
  }
  if (fp_srv) {
    /* the host sends no main job; the PUCCH still goes as the UCI_JOB (F-ACK). A host PDU here would be a hand-over bug:
      counted, not sent */
    if (n)
      atomic_fetch_add(&g_fp_cnt[1], 1);
    if (b6d_own)
      b6d_main_note(&g_b6d, proc->frame_tx, proc->nr_slot_tx, 1, ue->N_TA_offset, ue->timing_advance, fp_S, fp_L);
    if (fk_n)
      c1_uci(lead_us);
    if (fk_n)
      (void)fack_send_uci(&fk_u);
    atomic_fetch_add(&g_fp_cnt[0], 1);
    g_ul_auth[idx] = 1;
    if (pr->active) { /* PRFIX_P10_PRACH: a PRACH in a slot the board keeps (it never makes one): it cannot go on air here, but OAI's PRACH
         bookkeeping must run as for any slot P10 takes - else the flag sticks and every later host
         job replays the stale preamble. OAI's MAC
         then sees no RAR and retries, as for an unanswered preamble. Not expected since the RA hold
         covers the start-up flush and the RA disarm: logged (fp_glue's 2nd count has the slot too) */
      static atomic_uint lost;
      if (pr->prach_pdu.prach_slot == proc->nr_slot_tx && atomic_fetch_add(&lost, 1) < 16)
        LOG_E(PHY, "[fpusch] PRACH occasion %d.%d inside the board's keep-out (arm state %d): NOT on air, OAI's PRACH bookkeeping done "
                   "(its RA retries)\n", proc->frame_tx, proc->nr_slot_tx, g_fp_pub.arm.st);
      p10_prach_done(ue, proc);
    }
    return 1;
  }
  if (fk_n && !n)
    atomic_fetch_add(&g_fk_cnt[6], 1); /* the main job is a header only: the composer composes the slot and asks ue_fack */
  if (!n && !fk_n && !b6d_own) {
    ue_fab_ul_job_note(g_fab, proc->frame_tx, proc->nr_slot_tx, t_p10, lead_us, 0, 0, -1, 0); /* clears the slot */
    return 0;
  }
  static __thread u9w_t *w;
  if (!w)
    w = malloc(sizeof(u9w_t) * UE_FAB_W_UL); /* once per thread, not per slot */
  ue_fab_job_t j;
  u9w_init(&j.w, w, UE_FAB_W_UL);
  int rej[5] = {0};
  u7c_slot_t s = {.frame = proc->frame_tx, .slot = proc->nr_slot_tx, .n_ta_offset = ue->N_TA_offset, .ta = ue->timing_advance};
  if (ue->nrUE_config.cell_config.frame_duplex_type != FDD) { /* OAI's burst flags of this slot (RU_write) in the
       job: the fabric trims and ends its bursts as OAI's writes do */
    const int spf = ue->frame_parms.slots_per_frame, sl = proc->nr_slot_tx;
    u7c_burst_tdd(&s, ul_slot_is_dl(&ue->nrUE_config, (sl + spf - 1) % spf), ul_slot_is_dl(&ue->nrUE_config, sl),
                  ul_slot_is_dl(&ue->nrUE_config, (sl + 1) % spf));
  }
  ue_fab_ul(&g_cell, &s, pdus, n, opt, tb, ue_fab_next_tag(g_fab), &j, rej);
  j.ts = proc->timestamp_tx;
  for (int k = 0; k < n; k++)
    if (rej[k])
      j.verdict = rej[k]; /* a PDU the fabric cannot make: the whole slot stays in OAI (UL is one grid) */
  if (tab_miss && j.verdict == 0)
    j.verdict = 103; /* table not on the board: OAI keeps the slot */
  int auth = (ue_fab_mask(g_fab) & UE_FAB_UL) && j.verdict == 0;
  if (auth && g_fabsrc && atomic_load(&g_src_on) != src_want(1, 0)) { /* not in the authority mode yet */
    atomic_fetch_add(&g_ul_noauth, 1);
    auth = 0;
  }
  /* The late guard / pacer never move an R5 slot to OAI. */
  const int pusch_on = pd->ulsch.status == NR_ACTIVE;
  const int ul_pid = pusch_on ? pd->ulsch.pusch_pdu.pusch_data.harq_process_id : -1;
  const int ul_nd = pusch_on && pd->ulsch.pusch_pdu.pusch_data.new_data_indicator;
  if (pr->active)
    (void)ul2a_prach(proc->frame_tx, proc->nr_slot_tx);
  int ul2a_tk = 0;
  int ul2a = ul2a_owner(proc->frame_tx, proc->nr_slot_tx, &ul2a_tk), ul2a_dtx = 0;
  if (ul2a == A10_P_R5 && !auth) {
    (void)ul2a_post(&j, ul_pid, 0, 0, 0, 2);
    ul2a = A10_P_KEEP; /* OAI's own way, no 0x16 */
  }
  if (ul2a == A10_P_A53 && pusch_on && !ul_nd && j.verdict == 0 && !ul2a_buf_ok(proc->frame_tx, proc->nr_slot_tx, ul_pid))
    ul2a = A10_P_DTX;
  if (ul2a == A10_P_DTX)
    auth = 0, ul2a_dtx = 1;
  /* the late guard. Authority: a job the board would refuse as late is not sent, the slot stays in OAI (OAI's own
    packets go out, as without the board). Shadow: sent anyway, only marked (the run proves guard vs the board's
    verdicts). */
  int types = 0;
  for (int k = 0; k < n; k++)
    types |= pdus[k].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PRACH ? 1 : pdus[k].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH ? 2
             : pdus[k].pdu_type == FAPI_NR_UL_CONFIG_TYPE_SRS ? 4 : 8;
  if (auth && g_ul_cover && (!g_ulown_ok || !atomic_load(&g_lead_ok))) { /* no pacer callback / lead != H: no UL authority */
    atomic_fetch_add(&g_ul_nopacer, 1);
    auth = 0;
    j.verdict = 106;
  }
  if (auth && ulpath_prach_host(g_ul_cover, g_ulpath, g_ul_prach_host) && pr->active) { /* a PRACH slot stays in OAI */
    atomic_fetch_add(&g_ul_prach_kept, 1);
    auth = 0;
    j.verdict = 105;
    if (ul2a == A10_P_R5) { /* the R5 sends nothing there (KEEP) */
      (void)ul2a_post(&j, ul_pid, 0, 0, 0, 1);
      ul2a = A10_P_KEEP;
    }
  }
  if (auth && cover && ul2a != A10_P_R5) { /* an R5 slot is never moved to OAI by the late guard (the R5's deadline rule: DTX) */
    atomic_fetch_add(&g_ul_kept, 1);
    auth = 0;
    if (j.verdict == 0)
      j.verdict = 104; /* kept in OAI by the late guard (not sent) */
  }
  ue_fab_ul_job_note(g_fab, proc->frame_tx, proc->nr_slot_tx, t_p10, lead_us, n, types, j.verdict, cover);
  if (pd->ulsch.status == NR_ACTIVE) /* the slot's TB, for the ULTB line of a DIFF slot */
    ue_fab_ul_job_tb(g_fab, proc->frame_tx, proc->nr_slot_tx, tb, (int)pd->ulsch.pusch_pdu.pusch_data.tb_size,
                     pd->ulsch.pusch_pdu.pusch_data.harq_process_id, pd->ulsch.pusch_pdu.pusch_data.rv_index);
  else
    ue_fab_ul_job_tb(g_fab, proc->frame_tx, proc->nr_slot_tx, NULL, 0, 0, 0);
  if (g_ul_cover) /* the slot's owner-to-be, BEFORE the send (the pacer asks ue_fab_ul_owned) */
    ue_fab_ul_job_auth(g_fab, proc->frame_tx, proc->nr_slot_tx, auth, g_tp_first_ts ? (int64_t)proc->timestamp_tx + g_tp_first_ts() : -1,
                       (int)get_samples_per_slot(proc->nr_slot_tx, &ue->frame_parms));
  if (fk_n && j.verdict == 0 && auth)
    (void)fack_send_uci(&fk_u); /* 0x1D before the main job, only when the board sends the slot */
  else if (fk_n)
    atomic_fetch_add(&g_fk_cnt[11], 1);
  int sent;
  if (ul2a == A10_P_R5) /* the R5 sends the job (the UCI_JOB above went first); posted = sent for the bookkeeping */
    sent = ul2a_post(&j, ul_pid, pusch_on ? (uint32_t)pd->ulsch.pusch_pdu.pusch_data.tb_size : 0u, ul_nd, fk_n && auth, 0) == 0;
  else if (ul2a == A10_P_DTX || ul2a == A10_P_KEEP)
    sent = 0;
  else
    sent = (j.verdict == 0) && send_job(&j);
  if (ul2a_tk)
    ul2a_a53_done(proc->frame_tx, proc->nr_slot_tx, ul_pid, ul_nd, sent && ul2a == A10_P_A53, ul2a_tk);
  if (b6d_own) /* the UCI pass sends its UCI_JOB only if this main job went to the board, with the TA this job was built with */
    b6d_main_note(&g_b6d, proc->frame_tx, proc->nr_slot_tx, auth && sent, s.n_ta_offset, s.ta,
                  pd->ulsch.status == NR_ACTIVE ? pd->ulsch.pusch_pdu.start_symbol_index : 0,
                  pd->ulsch.status == NR_ACTIVE ? pd->ulsch.pusch_pdu.nr_of_symbols : 0);
  ue_fab_ul_job_sent(g_fab, proc->frame_tx, proc->nr_slot_tx, sent);
  if (g_rl_ul)
    ullog_p10(ue, proc, pd, &j, rej, pdus, n, types, auth, sent, cover, lead_us, fk_n, t_p10);
  if (auth && sent) /* merge stays on until this slot has aired (lead unknown: 3 ms) */
    atomic_store(&g_auth_air_us, t_p10 + (lead_us != INT32_MIN && lead_us > 0 ? lead_us : 3000));
  if (sent && pr->active)
    prach_host_crc(&j, proc);
  if (g_ul_cover) { /* the pacer decides who sends it */
    g_ul_auth[idx] = 0;
    return 0;
  }
  g_ul_auth[idx] = ulpath_p10_take(g_ulpath, auth, sent, j.verdict, types); /* auth && sent with UE_FAB_ULPATH off */
  if (g_ul_auth[idx] && !(auth && sent)) {
    /* a guard-kept slot OAI could not make in time (its lead at P10 < the guard; a PUSCH = ms of software ULSCH on the
      A53, run k): not made by OAI either - DTX on air, OAI's TX procedure and write skipped as for a board slot
      (P11), its PRACH bookkeeping here; the gNB's HARQ / SR handle the miss as for any lost slot */
    atomic_fetch_add(&g_ul_kept_skip[0], 1);
    if (types & ULPATH_T_PUSCH)
      atomic_fetch_add(&g_ul_kept_skip[1], 1);
    if (pr->active)
      atomic_fetch_add(&g_ul_kept_skip[2], 1);
  }
  if (ul2a_dtx || (ul2a == A10_P_R5 && !g_ul_auth[idx])) /* nobody's / the R5's slot: OAI's TX is skipped (no double, no stale TB) */
    g_ul_auth[idx] = 1;
  if (g_ul_auth[idx]) /* OAI's TX procedure is skipped for this slot: its PRACH bookkeeping here */
    p10_prach_done(ue, proc);
  return g_ul_auth[idx];
}

int ue_fab_p11(int frame, int slot)
{
  if (!ue_fab_m())
    return 0;
  return g_ul_auth[(frame & 1) * 20 + slot % 20];
}

/* P12: wait for the slot's DCI records; hand them to the MAC as nr_pdcch_dci_indication does.: the deadline comes
  from T(n) (pa_deadline: T + D_dci, a late-sent job at least send + D_s2; T unknown: entry + 400 us; wall backstop
  entry + 900 + 200 us); the wait is a CLOCK_MONOTONIC condition variable signalled by the record thread; a flagged
  group goes to OAI (dci_flagged); the MAC delivery's if_mutex wait is measured */
static int p12_take(int frame, int slot, ue_fab_dci_slot_t *d, int64_t D)
{
  int got;
  pthread_mutex_lock(&g_p12_mu);
  while (!(got = ue_fab_dci_take(g_fab, frame, slot, d)) && now_us() < D) {
    struct timespec ts = {.tv_sec = D / 1000000, .tv_nsec = (D % 1000000) * 1000};
    pthread_cond_timedwait(&g_p12_cv, &g_p12_mu, &ts);
  }
  pthread_mutex_unlock(&g_p12_mu);
  return got;
}
void ue_fab_ifm(int64_t wait_ns)
{
  if (t_p12 && g_pa)
    pa_ifm(g_pa, wait_ns);
}
/* P12's outcome of a DCI slot, before OAI's DCI path runs (H2 reads it into the hook) */
static void fp_p12_fb(const UE_nr_rxtx_proc_t *proc, int code)
{
  if (!g_fp_req)
    return;
  const int i = (proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20;
  g_pc_fb[i] = (uint8_t)code, g_pc_fb_abs[i] = fph_abs(proc->frame_rx, proc->nr_slot_rx);
}
static int nh_p12(uint16_t dl)
{
  const int i = dl % (2 * 20);
  return g_pc_fb_abs[i] == dl ? g_pc_fb[i] : FPH_FB_UNKNOWN;
}
static int p12_body(void *uev, const void *procv, void *pdv);
int ue_fab_p12(void *uev, const void *procv, void *pdv) /* P12 is glue time in the slot CPU timer (the MAC's DCI delivery: mac) */
{
  if (!ue_fab_ct_on)
    return p12_body(uev, procv, pdv);
  const int ps = ue_fab_ct_sw(UE_FAB_CT_GLUE);
  const int64_t a = gs_in(); /* P12's glue part (the MAC's DCI delivery inside is the mac segment) */
  const int r = p12_body(uev, procv, pdv);
  gs_out(GS_P12, a);
  ue_fab_ct_sw(ps);
  return r;
}
static int p12_body(void *uev, const void *procv, void *pdv)
{
  t_zero0 = ue_re_zero_count ? ue_re_zero_count() : 0; /* for ue_fab_p12s: zero-filled CORESET symbols since here */
  if (t_audit)
    return 0; /* ue_fab_p12a: OAI's own decode runs, ue_fab_p12s gives its list to the comparator */
  c6cls(C6C_PDCCH_FB);
  if (!ue_fab_m() || !g_cell.valid)
    return 0;
  PHY_VARS_NR_UE *ue = uev;
  const UE_nr_rxtx_proc_t *proc = procv;
  nr_phy_data_t *pd = pdv;
  fp_p12_fb(proc, FPH_FB_UNKNOWN);
  /* REs of this slot (surely) at the host? Without them the board's list is used whatever the PDCCH stage's mode, and a
    slot with no usable list is a counted loss */
  const int x = c6x(proc->frame_rx, proc->nr_slot_rx);
  if (!(ue_fab_mask(g_fab) & UE_FAB_PDCCH) && x == 1) {
    c6cls(C6C_PDCCH_FB);
    return 0;
  }
  if (pd->phy_pdcch_config.nb_search_space == 0)
    return 0;
  const int pci = (proc->frame_rx & 1) * 20 + proc->nr_slot_rx % 20;
  const int64_t entry = now_us(), T_us = g_pc_T[pci];
  if (!g_pc_sent[pci]) {
    /* no job went out for this slot (refused before the board's grid): no record can come, so no wait, no "missing" (the
      watchdog would count it); OAI's own PDCCH processing runs. The same for a verdict / the symbol rule / host-late / send
      error, by cause */
    atomic_fetch_add(&g_pdcch_unsent, 1);
    {
      const int uc = g_pc_cause[pci];
      fp_p12_fb(proc, uc == PC_US_VERDICT ? FPH_FB_VERDICT : uc == PC_US_PREGRID ? FPH_FB_PREGRID : uc == PC_US_HOSTLATE ? FPH_FB_HOSTLATE
                                                                                                             : FPH_FB_SEND);
    }
    pa_p12(g_pa, PA_FB_UNSENT, g_pc_cause[pci] < 0 ? PC_US_SEND : g_pc_cause[pci], T_us, 0, 0, 0, entry);
    return c6_pdcch_fb(ue, proc, pd, x, g_pc_cause[pci] == PC_US_VERDICT ? C6LC_VERDICT : g_pc_cause[pci] == PC_US_HOSTLATE ? C6LC_HOSTLATE : C6LC_UNSENT);
  }
  ue_fab_dci_slot_t d;
  /* an early slot = its job went out before T(n) (hard T + D_dci); later (RE-only read, catch-up) -> the d_s2_us term */
  const int64_t D = pa_deadline(g_pa, T_us, g_pc_tsend[pci], T_us && g_pc_tsend[pci] <= T_us, entry);
  int got = p12_take(proc->frame_rx, proc->nr_slot_rx, &d, D);
  const int ring_got = got;
  if (!got && g_dmir_mode) /* the R5's mirror copy of the group (UE_FAB_DMIR=2 delivers it; 1 = shadow, compare only) */
    got = ue_dmir_p12(proc->frame_rx, proc->nr_slot_rx, &d);
  if (got && atomic_load(&g_c6_drill_n) > 0 && atomic_fetch_sub(&g_c6_drill_n, 1) > 0)
    got = 0;
  if (!got) {
    const int64_t t = now_us();
    ue_fab_dci_missing(g_fab, t);
    pa_p12(g_pa, PA_FB_MISSING, 0, T_us, 0, t - entry, D == entry + pa_cfg(g_pa)->w_max_us + pa_cfg(g_pa)->wall_pad_us, t);
    pa_s2(g_pa, T_us && g_pc_tsend[pci] > T_us, T_us, 0);
    fp_p12_fb(proc, FPH_FB_MISSING);
    return c6_pdcch_fb(ue, proc, pd, x, C6LC_MISSING); /* OAI's own PDCCH processing (with REs); a later group is dropped (dci_late) */
  }
  const int64_t t_grp = now_us();
  if (pa_group_check(&d) != PA_DELIVER) {
    /* rejected search space / overflow / list full / reader miss: the whole slot to OAI, no partial list */
    ue_fab_dci_flagged(g_fab, t_grp);
    pa_p12(g_pa, PA_FB_FLAGGED, 0, T_us, t_grp, t_grp - entry, 0, t_grp);
    pa_s2(g_pa, T_us && g_pc_tsend[pci] > T_us, T_us, t_grp);
    if (g_pc && g_pc_audit && x == 1)
      pc_board(g_pc, 1, &d, t_grp);
    fp_p12_fb(proc, FPH_FB_FLAGGED);
    return c6_pdcch_fb(ue, proc, pd, x, C6LC_FLAGGED);
  }
  nr_downlink_indication_t dl = {.gNB_index = proc->gNB_id, .module_id = ue->Mod_id, .cc_id = ue->CC_id, .hfn = proc->hfn_rx,
                                 .frame = proc->frame_rx, .slot = proc->nr_slot_rx, .phy_data = pd, .dci_ind = &d.ind};
  d.ind.SFN = proc->frame_rx;
  d.ind.slot = proc->nr_slot_rx;
  if (g_c6) c6c_ok(g_c6, C6L_PDCCH);
  if (g_pc && g_pc_audit && x == 1) {
    pc_board(g_pc, 1, &d, t_grp);
    t_pc_save = pd->phy_pdcch_config;
    t_pc_saved = 1;
  }
  fp_p12_fb(proc, FPH_FB_BOARD);
  t_p12 = 1;
  const int ct_ps = UE_FAB_CT(UE_FAB_CT_MAC);
  ue->if_inst->dl_indication(&dl);
  UE_FAB_CT(ct_ps);
  t_p12 = 0;
  pd->phy_pdcch_config.nb_search_space = 0; /* dci_nr.c:600 */
  if (g_rl) { /* the board list the MAC got, for P7's DL record */
    t_rl_abs = rl_abs(proc->frame_rx, proc->nr_slot_rx);
    t_rl_ind.number_of_dcis = d.ind.number_of_dcis;
    memcpy(t_rl_ind.dci_list, d.ind.dci_list, sizeof(fapi_nr_dci_indication_pdu_t) * (d.ind.number_of_dcis < 10 ? (d.ind.number_of_dcis > 0 ? d.ind.number_of_dcis : 0) : 10));
  }
  pa_p12(g_pa, PA_DELIVER, 0, T_us, t_grp, t_grp - entry, 0, now_us());
  pa_s2(g_pa, T_us && g_pc_tsend[pci] > T_us, T_us, t_grp);
  if (ring_got && g_dmir_mode) /* sampled compare R5 copy vs ring-A words (after the MAC delivery) */
    ue_dmir_sample(proc->frame_rx, proc->nr_slot_rx);
  return 1;
}

/* OAI's own list of the slot, before its dl_indication (dci_nr.c) */
int ue_fab_p12s(const void *procv, void *pdv, const void *dciv)
{
  (void)pdv;
  if (t_swp0) { /* OAI's own pdcch_processing from ue_fab_p13e to here */
    if (g_e_hist)
      g_e_hist(EH_SWPDCCH, now_us() - t_swp0);
    t_swp0 = 0;
  }
  if (!ue_fab_m() || !g_pc || !g_fab)
    return 0;
  const UE_nr_rxtx_proc_t *proc = procv;
  const uint64_t z = ue_re_zero_count ? ue_re_zero_count() : 0;
  const int want = !!(ue_fab_shadow(g_fab) & UE_FAB_PDCCH) || t_audit;
  pc_oai(g_pc, ue_fab_epoch(g_fab), proc->frame_rx, proc->nr_slot_rx, (const fapi_nr_dci_indication_t *)dciv, z != t_zero0, want,
         now_us());
  return t_audit;
}

/* after P7: OAI's own pdcch_processing on the saved search spaces of a slot whose DCIs came from
  the board; nothing reaches the MAC (ue_fab_p12s returns 1); its time is in the iteration, after the PDSCH job */
static void gs_p12a_body(void *uev, const void *procv, void *pdv);
void ue_fab_p12a(void *uev, const void *procv, void *pdv) /* UE_FAB_SLOT_CPU=2 sub-segment GS_P12A */
{
  const int64_t a = gs_in();
  gs_p12a_body(uev, procv, pdv);
  gs_out(GS_P12A, a);
}
static void gs_p12a_body(void *uev, const void *procv, void *pdv)
{
  if (!t_pc_saved)
    return;
  t_pc_saved = 0;
  nr_phy_data_t *pd = pdv;
  if (!ue_fab_m() || !g_pc) {
    pa_audit(g_pa, 0);
    return;
  }
  const int keep = pd->phy_pdcch_config.nb_search_space;
  NR_UE_PDCCH_CONFIG *cur = &pd->phy_pdcch_config;
  static __thread NR_UE_PDCCH_CONFIG tmp;
  tmp = *cur;
  *cur = t_pc_save;
  t_audit = 1;
  c6cls(C6C_PDCCH_AUD);
  pdcch_processing(uev, procv, pd);
  c6cls(C6C_OTHER);
  t_audit = 0;
  *cur = tmp;
  cur->nb_search_space = keep;
  pa_audit(g_pa, 1);
}

/* OAI's own PDCCH decode of an early slot first waits for the slot's CORESET symbols 0 .. last (bounded:
  T + (last + 1) x 35.68 + 300 us, wall backstop; a time-out decodes what is there, as the RE-only read does, cs_timeout); then
  the decode's time is measured up to ue_fab_p12s */
/* Neighbour cells: pbch_processing asks before it starts OAI's known-neighbour measurement task
  (check_neighboring_cells_task): 1 = skip it in this slot, because the slot was read early or caught up and its
  time-domain samples (which the task copies) are not in yet. EARLY off: every slot is read in the RE-only way -> 0 (OAI unchanged). The next
  such slot starts the task (every SSB slot is one: where an in-sync neighbour's SSB can be measured). */
int ue_fab_p13n(const void *procv)
{
  if (!ue_fab_m() || !g_e_slot)
    return 0;
  const UE_nr_rxtx_proc_t *proc = procv;
  if (g_e_slot(proc->frame_rx, proc->nr_slot_rx, NULL, NULL) < EC_EARLY)
    return 0;
  atomic_fetch_add(&g_ncell_skip, 1);
  return 1;
}
void ue_fab_p13e(void *uev, const void *procv, int last_symb)
{
  (void)uev;
  t_swp0 = 0;
  if (!ue_fab_m() || !g_cell.valid || !g_e_decide)
    return;
  const UE_nr_rxtx_proc_t *proc = procv;
  if (c6x(proc->frame_rx, proc->nr_slot_rx) == 1)
    g_e_wait_cs(proc->frame_rx, proc->nr_slot_rx, last_symb); /* returns at once for a slot that was not read early */
  t_swp0 = now_us();
}
static void gs_p13c_body(int frame, int slot, void *tsv, int64_t rx_end);
void ue_fab_p13c(int frame, int slot, void *tsv, int64_t rx_end) /* UE_FAB_SLOT_CPU=2 sub-segment GS_P13C */
{
  const int64_t a = gs_in();
  gs_p13c_body(frame, slot, tsv, rx_end);
  gs_out(GS_P13C, a);
}
static void gs_p13c_body(int frame, int slot, void *tsv, int64_t rx_end)
{
  if (!ue_fab_m() || !g_e_decide || g_e_slot(frame, slot, NULL, NULL) < EC_EARLY)
    return;
  const int64_t m = g_e_b2host_us(rx_end);
  if (!m)
    return;
  struct timespec rt, mt, *ts = tsv;
  clock_gettime(CLOCK_REALTIME, &rt);
  clock_gettime(CLOCK_MONOTONIC, &mt);
  const int64_t r = m + ((int64_t)rt.tv_sec * 1000000 + rt.tv_nsec / 1000) - ((int64_t)mt.tv_sec * 1000000 + mt.tv_nsec / 1000);
  ts->tv_sec = r / 1000000;
  ts->tv_nsec = (r % 1000000) * 1000;
}
void ue_fab_txdl_miss(int frame, int slot)
{
  (void)frame;
  (void)slot;
  atomic_fetch_add(&g_txdl_miss, 1);
}
void ue_fab_ta_lag(int slots)
{
  if (g_e_hist) /* UE_thread (ue_ta_procedures): EARLY on / off kept apart */
    g_e_hist(g_early_on ? EH_TA_LAG_E : EH_TA_LAG, slots);
}

int ue_fab_p14(int slot, int symbol, int n_re, void *rxdataF_sym)
{
  (void)slot;
  (void)symbol;
  /* the C6 stub is gone - in RE-only mode this point is never reached (ue_re_fep answers first) and a zero-fill here
    would also hit mask slots; the RE reads are counted in the plugin's re_get by class instead */
  (void)rxdataF_sym;
  (void)n_re;
  return 0;
}

void ue_fab_resync_hook(void)
{
  if (ue_fab_m() && g_fab)
    ue_fab_resync(g_fab);
  if (ue_fab_m() && g_fab && g_fack_req) {
    fkh_cb_clear(&g_fkcb);
    for (int i = 0; i < 2 * 20; i++)
      atomic_store(&g_fk_nowait[i], 0);
    fack_epoch_write(); /* the new epoch on the board before the first UCI_JOB of it */
    b6d_clear(&g_b6d); /* no TX-slot record of the old timeline (OAI reset every TX barrier); F-ACK is out of force until the new epoch is
         acknowledged, so RA is held again (ue_fab_ra_hold) and new slots are not owned */
  }
  if (ue_fab_m() && g_pc)
    pc_resync(g_pc); /* open PDCCH comparator slots of the old timeline dropped (epoch_drop) */
  if (ue_fab_m() && g_e_resync)
    g_e_resync(); /* tick table cleared, lock dropped (the plugin does it at "sync lost" too) */
  memset(g_slot_Tus, 0, sizeof g_slot_Tus);
  if (g_c6)
    atomic_store(&g_c6_resync, 1); /* C6 -> WAIT (re-arm by the rule after relock + T_arm) */
}
