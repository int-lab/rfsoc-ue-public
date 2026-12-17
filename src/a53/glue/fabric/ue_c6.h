/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_c6.h: Decides which OFDM symbols the fabric sends to the A53 as resource elements: interface.
 */
/* ue_c6.h -- the controller: the OAI-free state machine that decides when the host mask is armed (only the planned
 * software RE consumers' slots reach the host) and when it falls back to all slots. Used as is by the OAI glue, the
 * chain simulation and the unit tests. The plugin side (timeline, "REs for slot n?", the paced read, the RE-read
 * counters) is radio_plugin/rfsoc_ue_c6.h.
 *
 * States: OFF (bit 32 not in UE_FAB) -> WAIT (bit 32: SSB_ONLY wanted, mask all-ones) -> ARMING (the arm rule held:
 * the computed mask written, read back pending) -> ARMED (hmask_o read back equal) -> DISARMED (a watchdog-class
 * trigger: all-ones, cause latched; back only by the operator); plugin-side transitions, a resync, leaving
 * RRC_CONNECTED and a configuration change go to WAIT instead (re-arm by the rule: cold starts and resyncs need no
 * operator). Disarm: BEFORE the stage change takes effect - the caller passes "leaving" = a pending change at THIS
 * boundary that removes PDSCH / MEAS / PDCCH from authority (watchdog, SIGUSR1 / UE_FAB_CTL) or EARLY going off for
 * any reason */
#ifndef UE_C6_H
#define UE_C6_H
#include <stdint.h>
#include <pthread.h>
#include "ue_c6_cls.h"

enum { C6S_OFF = 0, C6S_SHADOW, C6S_WAIT, C6S_ARMING, C6S_ARMED, C6S_DISARMED, C6S_N };
/* disarm / wait causes */
enum { C6D_PDSCH = 0, C6D_MEAS, C6D_PDCCH, C6D_EARLY, C6D_KC6, C6D_REFUSED, C6D_CLOCK, C6D_LOCK, C6D_PLUGIN, C6D_RESYNC,
       C6D_RRC, C6D_CFG, C6D_OPERATOR, C6D_DRILL, C6D_MASKMISS, C6D_N };
/* loss classes (c6_noRE_*) and their causes */
enum { C6L_PDCCH = 0, C6L_TB, C6L_MEAS, C6L_N };
enum { C6LC_VERDICT = 0, C6LC_UNSENT, C6LC_MISSING, C6LC_FLAGGED, C6LC_LATE, C6LC_HOSTLATE, C6LC_FULL, C6LC_MAYBE, C6LC_TRANS,
       C6LC_OTHER, C6LC_N };

typedef struct {
  int t_arm_ms, k_c6, win_ms, rate_k, lock_lost_ms, clk_inv_ms, stall_gap_ms, rb_period_ms, resend_ms, probe_slots;
  int rearm_auto; /* 0: a watchdog-class disarm waits for the operator (C6); 1: back to WAIT */
  /* the mask in force from the grid's ALIGN, the arm rule (RE state >= ALIGN, MAC state, tick-lock grace
    e_lock_ms from grid-on, no T_arm for the first arm of a grid), configuration changes while armed stay armed
    (old | new at once, armed probe), MAC states */
  int early, e_lock_ms, e_rb_ms; /* e_rb_ms: the SSB_ONLY read-back period in WAIT until it reads 1 */
  /* Every other disarm / wait cause is unchanged (a stage leaving authority, EARLY off, plugin, resync, RRC, refusals,
    clock, lock). */
  int hold;
} c6_cfg_t;
void c6_cfg_default(c6_cfg_t *c);

/* per slot boundary, UE_thread, BEFORE the core applies pending stage changes */
typedef struct {
  int64_t now_us;
  int bit32, shadow32;       /* bit 32 (UE_FAB_SSBONLY) in the requested authority / shadow mask */
  int auth_ok;               /* PDSCH, MEAS, PDCCH in authority (as in force now) */
  int leaving;               /* bits of C6D_PDSCH / MEAS / PDCCH / EARLY that leave at this boundary (1 << cause) */
  int early_on, locked, clk_valid, s2, rrc_connected;
  int plugin_cause;          /* rfsoc_ue_c6_abi.h C6P_* taken from the plugin */
  uint64_t events;           /* the plugin's K_c6 event count (monotonic) */
  int dirty;
  int resync;                /* OAI resynced since the last call */
  int rearm;                 /* the operator's SIGUSR1 (with bit 32): leave DISARMED */
  int cfg_changed;           /* the MAC configuration changed (hook): probe window */
  int drill;                 /* UE_FAB_C6_DRILL fired a forced trigger (test only) */
  uint64_t mask;             /* the computed mask (40 bits); 0 = not computed */
  int mask_ok;               /* the computation is complete (the observation window is over) */
  int full_conf;             /* the plugin's newest HOSTMASK write is all-ones and known in force (RE pattern / read-back) */
  /* ignored when cfg.early = 0 */
  int mac_ok;                /* the MAC state is RECEIVING_SIB / PERFORMING_RA / CONNECTED (not IDLE / NOT_SYNC / BARRED /
                                DETACHING / NOT_SYNC_RECONF) */
  int sib_ok;                /* SIB1 applied (MAC state PERFORMING_RA / CONNECTED): the grid-start mask may be published */
  int re_align, grid_on;     /* the plugin's RE state >= ALIGN / >= ON (grid running) */
} c6_in_t;
typedef struct {
  int write;                 /* 1 = write HOSTMASK `mask` now (immediate path), before the stage change */
  uint64_t mask;
  int ssb_only;              /* STREAM2.SSB_ONLY wanted (regs_apply builds STREAM2 from it; the one STREAM2 writer) */
  int stream2_rewrite;       /* regs_apply must write STREAM2 again (the board was reset: START) */
  int rb;                    /* 1 = request a read-back (hmask_o twice + state) */
  int on;                    /* the plugin module judges (ue_fab_tp_c6_on) */
  int shadow;                /* shadow mode: the plugin counts against the virtual mask */
  int disarmed_now;          /* a disarm happened in this step (cause in last_cause) */
  uint64_t gridmask;
} c6_act_t;

typedef struct {
  uint64_t arm, disarm[C6D_N], wait_entry[C6D_N], noRE[C6L_N][C6LC_N], own_reset, mask_change, rb_req, rb_ok, rb_lost,
      rb_ssb_bad, resend, arm_block_refused, kc6_events, armed_slots, slots, reon_max, reon_sum, reon_n;
  int64_t armed_us;
  /* configuration changes handled armed; mask grow / shrink writes while armed; armed-probe disarms; lock-grace disarms */
  uint64_t e_grid_arm, e_rule_arm0, e_cfg_stay, e_grow, e_shrink, e_probe_disarm, e_lock_grace;
  uint64_t hold_kc6; /* K_c6 trips held (cfg.hold) */
} c6_cnt_t;

typedef struct c6c c6c_t;
c6c_t *c6c_new(const c6_cfg_t *cfg);
void c6c_free(c6c_t *c);
const c6_cfg_t *c6c_cfg(const c6c_t *c);
void c6c_step(c6c_t *c, const c6_in_t *in, c6_act_t *out);
/* the read-back thread's result: rc = ue_fab_tp_c6_readback's (1 newest confirmed, 0 older, -1 lost, -2 reads differ), ssb =
   ue_refork state bit 21 (-1 unknown) */
void c6c_rb_result(c6c_t *c, int rc, int ssb);
/* a counted loss on a slot without REs: class C6L_*, cause C6LC_*, cfg = an id of the configuration; any
  thread */
void c6c_loss(c6c_t *c, int cls, int cause, int cfg, int64_t now_us);
/* a job refused by its compiler: during the probe window after a configuration change it blocks arming
  (c6_arm_block_refused) until the next change; ignored otherwise */
void c6c_verdict(c6c_t *c, int cls, int cfg);
/* an occasion of class cls the board handled (clears the consecutive-verdict rule of that class) */
void c6c_ok(c6c_t *c, int cls);
void c6c_own_reset(c6c_t *c);
int c6c_state(const c6c_t *c);
int c6c_last_cause(const c6c_t *c);
void c6c_counters(c6c_t *c, c6_cnt_t *o);
int c6c_summary(c6c_t *c, char *out, int n);
const char *c6c_state_name(int s);
const char *c6c_cause_name(int d);

/* mask computer: OAI's own per-slot decisions over nframes frames (>= 2; 128 covers every SSB / PRS / TRS period up to
   1280 ms): is_consumer(ctx, frame, slot) = an SSB / TRS / PRS slot. Bit 20 (frame & 1) + slot. *superset = slots of the
   20-ms mask that are not consumers in some frame of that parity (periods > 20 ms: counted, harmless) */
uint64_t c6_mask_compute(int (*is_consumer)(void *ctx, int frame, int slot), void *ctx, int nframes, int *superset);
#endif
