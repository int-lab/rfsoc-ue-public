/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_c6.c: Decides which OFDM symbols the fabric sends to the A53 as resource elements: implementation.
 */
#include "ue_c6.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ALL40 ((1ull << 40) - 1)
#define C6_C6P_START 16 /* rfsoc_ue_c6_abi.h C6P_START (board reset: STREAM2 must be written again) */
/* rfsoc_ue_c6_abi.h C6P_SYNCLOST / C6P_REALIGN (a new grid follows) and C6P_GRIDMASK (the plugin wrote the published
  grid-start mask before its ALIGN) */
#define C6_C6P_SYNCLOST 2
#define C6_C6P_REALIGN 4
#define C6_C6P_GRIDMASK 32

struct c6c {
  c6_cfg_t cfg;
  pthread_mutex_t mu;
  int st, cause;
  int ssb_rb;            /* SSB_ONLY read back: -1 unknown, 0, 1 */
  int rb_pending, rb_rc; /* a posted read-back result (rb_rc valid when rb_pending) */
  int rb_ssb_post;
  int64_t t_clean, t_rb, t_resend, t_last, t_inv, t_lockl, t_armed, t_disarm;
  uint64_t mask_w, ev_last;
  int64_t ev_t[64];
  int ev_n;
  int probe_left;        /* slots of the configuration probe window still to go (all-ones) */
  int refused;
  uint64_t hold_rate;
  int refused_probe;     /* a refusal seen during the probe window */
  int64_t loss_t[C6L_N][8];
  int loss_i[C6L_N];
  int last_vcfg[C6L_N];
  int reon_on, reon_slots;
  int drill_latch;
  int grid_first;        /* the next arm is the first of this grid (session start, resync, re-ALIGN): no T_arm */
  int lock_seen;         /* tick lock seen since grid-on (before: the e_lock_ms grace from grid-on) */
  int64_t t_grid;        /* when the RE state reached ON (grid-on), 0 = not yet */
  int e_pend;            /* a grow / shrink write while armed is not yet read back (no shrink before it is) */
  uint64_t gm_pub;       /* the grid-start mask published to the plugin (0 = none) */
  int old_grid;          /* a resync / sync loss seen while the RE state still shows the old grid: no T_arm-free arm until the RE
                            state has left it (the new grid's ALIGN) */
  c6_cnt_t k;
  int hold_full;         /* UE_FAB_C6_HOLD_FULL=1 (with cfg.hold): a full table of pending blocks is a host stall, not a refusal */
  int64_t full_t0;       /* ... for at most C6_FULL_MAX_US without one block that got a place: then it is a refusal as before (0 = none now) */
};

void c6_cfg_default(c6_cfg_t *c)
{
  *c = (c6_cfg_t){.t_arm_ms = 2000, .k_c6 = 4, .win_ms = 1000, .rate_k = 4, .lock_lost_ms = 100, .clk_inv_ms = 20,
                  .stall_gap_ms = 5, .rb_period_ms = 100, .resend_ms = 1000, .probe_slots = 40, .rearm_auto = 0,
                  .early = 0, .e_lock_ms = 100, .e_rb_ms = 10};
}
c6c_t *c6c_new(const c6_cfg_t *cfg)
{
  c6c_t *c = calloc(1, sizeof *c);
  if (!c) return NULL;
  if (cfg) c->cfg = *cfg;
  else c6_cfg_default(&c->cfg);
  { const char *e = getenv("UE_FAB_C6_HOLD_FULL"); c->hold_full = e && atoi(e) > 0; }
  pthread_mutex_init(&c->mu, NULL);
  c->ssb_rb = -1;
  for (int i = 0; i < C6L_N; i++) c->last_vcfg[i] = -1;
  return c;
}
void c6c_free(c6c_t *c)
{
  if (!c) return;
  pthread_mutex_destroy(&c->mu);
  free(c);
}
const c6_cfg_t *c6c_cfg(const c6c_t *c) { return &c->cfg; }
static const char *SN[C6S_N] = {"off", "shadow", "wait", "arming", "armed", "disarmed"};
static const char *DN[C6D_N] = {"pdsch", "meas", "pdcch", "early", "kc6", "refused", "clock", "lock", "plugin", "resync",
                                "rrc", "cfg", "operator", "drill", "maskmiss"};
const char *c6c_state_name(int s) { return s >= 0 && s < C6S_N ? SN[s] : "?"; }
const char *c6c_cause_name(int d) { return d >= 0 && d < C6D_N ? DN[d] : "?"; }

/* all-ones now; to = WAIT (re-arm by the rule) or DISARMED (operator) */
static void disarm_l(c6c_t *c, int cause, int to, int64_t now, c6_act_t *o)
{
  const int was_masked = c->st == C6S_ARMING || c->st == C6S_ARMED;
  if (was_masked) {
    o->write = 1;
    o->mask = ALL40;
    c->mask_w = ALL40;
    o->rb = 1;
    c->k.disarm[cause]++;
    o->disarmed_now = 1;
    c->reon_on = 1;
    c->reon_slots = 0;
    c->t_disarm = now;
    c->rb_rc = 0;
  }
  if (to == C6S_WAIT) c->k.wait_entry[cause]++;
  c->cause = cause;
  c->st = to;
  c->t_clean = now;
  if (c->cfg.early) { /* a failure disarm re-arms with T_arm; a plugin / resync cause starts a new grid (grid_first is set
       again from the plugin cause bits after the triggers) */
    c->e_pend = 0;
    c->grid_first = 0;
  }
}

void c6c_step(c6c_t *c, const c6_in_t *in, c6_act_t *o)
{
  memset(o, 0, sizeof *o);
  pthread_mutex_lock(&c->mu);
  const int64_t now = in->now_us;
  const c6_cfg_t *g = &c->cfg;
  c->k.slots++;
  /* posted read-back */
  if (c->rb_pending) {
    c->rb_pending = 0;
    if (c->rb_ssb_post >= 0) c->ssb_rb = c->rb_ssb_post;
    if (c->rb_rc == 1) c->k.rb_ok++;
    if (c->rb_rc == 1) c->e_pend = 0; /* the newest write is in force */
    if (c->rb_rc == -1) c->k.rb_lost++;
    if (c->st == C6S_ARMING && c->rb_rc == 1 && c->mask_w != ALL40) {
      if (c->ssb_rb == 1)
      {
        c->st = C6S_ARMED;
        c->k.arm++;
        c->t_armed = now;
        c->grid_first = 0; /* the next arm of this grid is a re-arm (T_arm) */
      }
    }
    if (c->rb_rc == -1 && c->mask_w) { /* the newest write is lost: send it again, in any state (also an all-ones write of a disarm lost in a link drop) */
      o->write = 1;
      o->mask = c->mask_w;
      c->k.resend++;
      c->t_resend = now;
    }
    if (c->st == C6S_ARMED && c->ssb_rb == 0) c->k.rb_ssb_bad++;
    if (c->ssb_rb == 0 && in->bit32) /* SSB_ONLY read back 0 although wanted (a daemon START reset the board): write STREAM2
                                         again (regs_apply); the next read-back must show 1 before ARMED */
      o->stream2_rewrite = 1;
  }
  /* reon: slots from a disarm to the all-ones confirmation (the RE stream complete again) */
  if (c->reon_on) {
    c->reon_slots++;
    if (in->full_conf && c->mask_w == ALL40) {
      c->reon_on = 0;
      if ((uint64_t)c->reon_slots > c->k.reon_max) c->k.reon_max = c->reon_slots;
      c->k.reon_sum += c->reon_slots;
      c->k.reon_n++;
    }
  }
  /* K_c6 events */
  if (in->events > c->ev_last) {
    uint64_t d = in->events - c->ev_last;
    c->k.kc6_events += d;
    c->t_clean = now;
    if (d > 64) d = 64;
    for (uint64_t i = 0; i < d; i++) {
      if (c->ev_n == 64) { memmove(c->ev_t, c->ev_t + 1, 63 * sizeof(int64_t)); c->ev_n--; }
      c->ev_t[c->ev_n++] = now;
    }
  }
  c->ev_last = in->events;
  {
    int k = 0;
    for (int i = 0; i < c->ev_n; i++)
      if (now - c->ev_t[i] <= (int64_t)g->win_ms * 1000) c->ev_t[k++] = c->ev_t[i];
    c->ev_n = k;
  }
  if (in->dirty || in->resync || in->plugin_cause) c->t_clean = now;
  if (g->early) {
    if (!in->re_align) c->t_grid = 0, c->lock_seen = 0, c->old_grid = 0;
    else if (in->grid_on && !c->t_grid) c->t_grid = now;
    if (in->locked && in->grid_on) c->lock_seen = 1;
  }
  /* stall grace: a gap between two boundaries longer than stall_gap_ms restarts the invalid-clock / lock timers */
  const int stall = c->t_last && now - c->t_last > (int64_t)g->stall_gap_ms * 1000;
  c->t_last = now;
  if (in->clk_valid) c->t_inv = 0;
  else if (!c->t_inv || stall) c->t_inv = now;
  if (in->locked) c->t_lockl = 0;
  else if (!c->t_lockl || stall) c->t_lockl = now;

  const int masked = c->st == C6S_ARMING || c->st == C6S_ARMED;
  /* ---- leaving the session / operator ---- */
  if (!in->bit32) {
    if (masked || c->st == C6S_WAIT || c->st == C6S_DISARMED) {
      disarm_l(c, C6D_OPERATOR, C6S_OFF, now, o);
      o->rb = 1;
    }
    c->st = in->shadow32 ? C6S_SHADOW : C6S_OFF;
    if (c->reon_on && now - c->t_rb >= (int64_t)g->rb_period_ms * 1000) {
      o->rb = 1;
      c->t_rb = now;
    }
    /* exit: all-ones first, then SSB_ONLY 0; the plugin keeps judging until all-ones is in force (the slots in transition
      stay "no RE" / "maybe") */
    o->on = c->reon_on;
    o->ssb_only = c->reon_on;
    o->shadow = in->shadow32;
    goto out;
  }
  if (c->st == C6S_OFF || c->st == C6S_SHADOW) {
    c->st = C6S_WAIT;
    c->k.wait_entry[C6D_OPERATOR]++;
    c->cause = C6D_OPERATOR;
    c->t_clean = now;
    c->ssb_rb = -1;
    c->mask_w = ALL40;
    o->stream2_rewrite = 1;
    o->rb = 1;
    c->t_rb = now;
    c->grid_first = 1; /* a new session (used only with cfg.early) */
  }
  /* ---- triggers (masked states): disarm BEFORE the stage change of this boundary ---- */
  if (masked) {
    int cause = -1, to = C6S_DISARMED;
    if (in->leaving) {
      for (int b = 0; b < C6D_N && cause < 0; b++)
        if (in->leaving >> b & 1) cause = b;
    }
    if (cause < 0 && !in->auth_ok) cause = C6D_PDCCH;   /* a stage is already out of authority (no peek): disarm now */
    if (cause < 0 && !in->early_on) cause = C6D_EARLY;
    if (cause < 0 && in->plugin_cause) { cause = C6D_PLUGIN; to = C6S_WAIT; }
    if (cause < 0 && in->resync) { cause = C6D_RESYNC; to = C6S_WAIT; }
    if (cause < 0 && (g->early ? !in->mac_ok : !in->rrc_connected)) { cause = C6D_RRC; to = C6S_WAIT; }
    if (cause < 0 && in->cfg_changed && !g->early) { cause = C6D_CFG; to = C6S_WAIT; }
    if (cause < 0 && in->drill) cause = C6D_DRILL;
    if (cause < 0 && c->ev_n >= g->k_c6) {
      if (g->hold) { /* count-only, a fresh window */
        c->k.hold_kc6++;
        c->ev_n = 0;
      } else
        cause = C6D_KC6;
    }
    if (cause < 0 && c->refused) cause = C6D_REFUSED;
    if (cause < 0 && g->early && c->refused_probe == 1) { cause = C6D_REFUSED; to = C6S_WAIT; c->k.e_probe_disarm++; }
    /* clock / tick lock: not a stage failure: WAIT, re-armed by the rule once they are back (a link drop or a daemon restart;
       the board may have lost SSB_ONLY at a START: STREAM2 is written again and read back) */
    if (cause < 0 && c->t_inv && now - c->t_inv > (int64_t)g->clk_inv_ms * 1000) { cause = C6D_CLOCK; to = C6S_WAIT; }
    if (g->early && !c->lock_seen) {
      if (cause < 0 && !in->locked && c->t_grid && now - c->t_grid > (int64_t)g->e_lock_ms * 1000) { cause = C6D_LOCK; to = C6S_WAIT; c->k.e_lock_grace++; }
    } else if (cause < 0 && c->t_lockl && now - c->t_lockl > (int64_t)g->lock_lost_ms * 1000) { cause = C6D_LOCK; to = C6S_WAIT; }
    if (cause < 0 && !g->early && in->mask_ok && in->mask && (in->mask & ~c->mask_w & ALL40)) { cause = C6D_MASKMISS; to = C6S_WAIT; } /* a new consumer slot */
    if (cause >= 0) {
      if (g->rearm_auto && to == C6S_DISARMED) to = C6S_WAIT;
      if (cause == C6D_REFUSED) c->k.arm_block_refused++;
      disarm_l(c, cause, to, now, o);
      if (cause == C6D_CLOCK || cause == C6D_LOCK) {
        c->ssb_rb = -1;
        o->stream2_rewrite = 1;
      }
      if (cause == C6D_CFG || cause == C6D_MASKMISS) { c->probe_left = g->probe_slots; c->refused_probe = 0; c->k.mask_change++; }
      c->refused = 0;
      c->ev_n = 0;
    } else if (g->early) {
      if (in->cfg_changed) { c->probe_left = g->probe_slots; c->refused_probe = 0; c->k.e_cfg_stay++; }
      /* the mask moves in place: a new consumer bit at once as old | new, bits leave only after the newest write is read
        back (slots 19 / 39 leave only when the plugin reads REs only) */
      if (in->mask_ok && in->mask && (in->mask & ALL40) != ALL40) {
        const uint64_t nm = in->mask & ALL40;
        uint64_t w = 0;
        if (nm & ~c->mask_w) { w = c->mask_w | nm; c->k.e_grow++; }
        else if ((c->mask_w & ~nm) && !c->e_pend && c->st == C6S_ARMED) { w = nm; c->k.e_shrink++; }
        if (w) {
          o->write = 1;
          o->mask = w;
          c->mask_w = w;
          o->rb = 1;
          c->t_rb = now;
          c->t_resend = now;
          c->e_pend = 1;
          c->k.mask_change++;
        }
      }
    }
  } else if ((c->st == C6S_WAIT || c->st == C6S_DISARMED) && in->cfg_changed) {
    c->probe_left = g->probe_slots;
    c->refused_probe = 0;
    c->k.mask_change++;
  }
  if (g->early && (in->resync || (in->plugin_cause & (C6_C6P_SYNCLOST | C6_C6P_REALIGN | C6_C6P_START))))
    c->grid_first = 1;
  if (g->early && (in->resync || (in->plugin_cause & C6_C6P_SYNCLOST)) && in->re_align)
    c->old_grid = 1; /* ... but not on the grid that is being left */
  if (c->st == C6S_DISARMED && in->rearm) {
    c->st = C6S_WAIT;
    c->k.wait_entry[C6D_OPERATOR]++;
    c->t_clean = now;
    c->refused = 0;
  }
  if (in->plugin_cause & C6_C6P_START) { /* the board was reset: SSB_ONLY is 0 there now */
    c->ssb_rb = -1;
    o->stream2_rewrite = 1;
    o->rb = 1;
  }
  if (c->probe_left > 0)
    c->probe_left--;
  if (c->st == C6S_WAIT || c->st == C6S_DISARMED || c->st == C6S_OFF)
    c->refused = 0;
  /* ---- the arm rule ---- */
  /* ok_g = everything but the grid (RE state); the plugin may write the published mask with its ALIGN (C6P_GRIDMASK in
    the next step's cause: that write is the arm) */
  int ok_g = 0;
  if (g->early && c->st == C6S_WAIT) {
    const int lock_ok = in->locked || (!c->lock_seen && (!c->t_grid || now - c->t_grid <= (int64_t)g->e_lock_ms * 1000));
    const int t_ok = (c->grid_first && !c->old_grid) || now - c->t_clean >= (int64_t)g->t_arm_ms * 1000;
    ok_g = in->auth_ok && in->early_on && lock_ok && in->clk_valid && in->sib_ok && in->mac_ok && in->mask_ok && in->mask &&
           in->mask != ALL40 &&
           c->ssb_rb == 1 &&
           !c->probe_left && !c->refused_probe && !c->refused && c->ev_n == 0 && t_ok;
    if ((in->plugin_cause & C6_C6P_GRIDMASK) && c->gm_pub) {
      c->mask_w = c->gm_pub;
      if (ok_g) {
        c->st = C6S_ARMING;
        c->k.e_grid_arm++;
        o->rb = 1;
        c->t_rb = now;
        c->t_resend = now;
        c->rb_rc = 0;
        c->e_pend = 0;
      }
    }
  }
  if (c->st == C6S_WAIT) {
    const int ok = g->early ? ok_g && in->re_align
                            : in->auth_ok && in->early_on && in->locked && in->clk_valid && in->s2 && in->rrc_connected && in->mask_ok && in->mask &&
                   in->mask != ALL40 && c->ssb_rb == 1 && !c->probe_left && !c->refused_probe && !c->refused && c->ev_n == 0 &&
                   now - c->t_clean >= (int64_t)g->t_arm_ms * 1000;
    if (ok && g->early && now - c->t_clean < (int64_t)g->t_arm_ms * 1000) c->k.e_rule_arm0++;
    if (c->refused_probe && !c->probe_left && in->auth_ok) c->k.arm_block_refused++, c->refused_probe = 2; /* counted once */
    if (ok) {
      c->st = C6S_ARMING;
      c->mask_w = in->mask & ALL40;
      o->write = 1;
      o->mask = c->mask_w;
      o->rb = 1;
      c->t_rb = now;
      c->t_resend = now;
      c->rb_rc = 0;
    } else if (c->ssb_rb != 1 && now - c->t_rb >= (int64_t)(g->early ? g->e_rb_ms : g->rb_period_ms) * 1000) {
      o->rb = 1; /* SSB_ONLY not yet read back as 1 (every e_rb_ms with the early mask, so it is known by the ALIGN) */
      c->t_rb = now;
    }
  }
  if (c->st == C6S_ARMING && now - c->t_rb >= (int64_t)g->rb_period_ms * 1000) {
    o->rb = 1;
    c->t_rb = now;
  }
  if (c->st == C6S_ARMED && now - c->t_resend >= (int64_t)g->resend_ms * 1000) { /* once per second, re-sent + read back */
    o->write = 1;
    o->mask = c->mask_w;
    o->rb = 1;
    c->t_resend = now;
    c->t_rb = now;
    c->k.resend++;
  }
  if (c->st == C6S_DISARMED || c->st == C6S_WAIT) {
    if (c->mask_w != ALL40 && c->mask_w) { o->write = 1; o->mask = ALL40; c->mask_w = ALL40; }
    else if (c->mask_w == ALL40 && !in->full_conf && now - c->t_resend >= (int64_t)g->resend_ms * 1000) {
      o->write = 1;
      o->mask = ALL40;
      o->rb = 1;
      c->t_resend = now;
      c->k.resend++;
    }
    if (c->reon_on && now - c->t_rb >= (int64_t)g->rb_period_ms * 1000) { o->rb = 1; c->t_rb = now; }
  }
  if (g->early) { /* none otherwise */
    c->gm_pub = c->st == C6S_WAIT && ok_g && !in->re_align ? in->mask & ALL40 : 0;
    o->gridmask = c->gm_pub;
  }
  o->ssb_only = 1;
  o->on = 1;
  o->shadow = 0;
  if (c->st == C6S_ARMED) {
    c->k.armed_slots++;
    c->k.armed_us = now - c->t_armed;
  }
out:
  if (o->rb) c->k.rb_req++;
  pthread_mutex_unlock(&c->mu);
}

void c6c_rb_result(c6c_t *c, int rc, int ssb)
{
  pthread_mutex_lock(&c->mu);
  c->rb_pending = 1;
  c->rb_rc = rc;
  c->rb_ssb_post = ssb;
  pthread_mutex_unlock(&c->mu);
}
void c6c_loss(c6c_t *c, int cls, int cause, int cfg, int64_t now)
{
  if (cls < 0 || cls >= C6L_N) return;
  if (cause < 0 || cause >= C6LC_N) cause = C6LC_OTHER;
  pthread_mutex_lock(&c->mu);
  c->k.noRE[cls][cause]++;
  if (cause == C6LC_HOSTLATE) { /* a host stall's catch-up slots (jobs refused host-late): not a refusal that lasts, never a
                                   disarm ("no disarm after a stall"); counted only */
    pthread_mutex_unlock(&c->mu);
    return;
  }
  if (cls == C6L_TB && cause == C6LC_VERDICT && cfg == 6) { /* Counted (c6_noRE_tb[verdict]), never a disarm. */
    pthread_mutex_unlock(&c->mu);
    return;
  }
  if (c->st != C6S_ARMING && c->st != C6S_ARMED) {
    pthread_mutex_unlock(&c->mu);
    return;
  }
#define C6_FULL_MAX_US 3000000
  if (cause == C6LC_FULL && !c->full_t0) c->full_t0 = now;
  int64_t *t = c->loss_t[cls];
  const int k = c->cfg.rate_k < 1 ? 1 : c->cfg.rate_k > 8 ? 8 : c->cfg.rate_k;
  t[c->loss_i[cls] % k] = now;
  c->loss_i[cls]++;
  if (c->loss_i[cls] >= k && now - t[c->loss_i[cls] % k] <= (int64_t)c->cfg.win_ms * 1000) {
    if (c->cfg.hold && (cause == C6LC_MISSING || cause == C6LC_FLAGGED || cause == C6LC_LATE
                        || (cause == C6LC_FULL && c->hold_full && now - c->full_t0 <= C6_FULL_MAX_US)
                        )) {
      /* under UE_FAB_WD_HOLD the rate rule is count-only for the losses a host stall makes (as K_c6): counted, a fresh
        window. Configuration refusals (verdict / unsent / full / trans / other) still latch it. */
      c->hold_rate++;
      c->loss_i[cls] = 0;
    } else
      c->refused = 1;
  }
  if (cause == C6LC_VERDICT) {
    if (c->last_vcfg[cls] == cfg) c->refused = 1;
    c->last_vcfg[cls] = cfg;
  }
  pthread_mutex_unlock(&c->mu);
}
void c6c_verdict(c6c_t *c, int cls, int cfg)
{
  (void)cls;
  (void)cfg;
  pthread_mutex_lock(&c->mu);
  if (c->probe_left > 0) c->refused_probe = 1;
  pthread_mutex_unlock(&c->mu);
}
void c6c_ok(c6c_t *c, int cls)
{
  if (cls < 0 || cls >= C6L_N) return;
  pthread_mutex_lock(&c->mu);
  if (cls == C6L_TB) c->full_t0 = 0;
  c->last_vcfg[cls] = -1;
  pthread_mutex_unlock(&c->mu);
}
void c6c_own_reset(c6c_t *c)
{
  pthread_mutex_lock(&c->mu);
  c->k.own_reset++;
  pthread_mutex_unlock(&c->mu);
}
int c6c_state(const c6c_t *c) { return c->st; }
int c6c_last_cause(const c6c_t *c) { return c->cause; }
void c6c_counters(c6c_t *c, c6_cnt_t *o)
{
  pthread_mutex_lock(&c->mu);
  *o = c->k;
  pthread_mutex_unlock(&c->mu);
}
int c6c_summary(c6c_t *c, char *out, int n)
{
  c6_cnt_t k;
  c6c_counters(c, &k);
  int w = snprintf(out, n, "c6_state=%s c6_cause=%s c6_mask=%#012llx c6_arm=%lu c6_armed_slots=%lu/%lu c6_rb=%lu/%lu/%lu c6_rb_ssb_bad=%lu"
                   " c6_resend=%lu c6_mask_change=%lu c6_arm_block_refused=%lu c6_own_reset=%lu c6_kc6_events=%lu c6_reon_slots=max%lu/n%lu/sum%lu c6_disarm=",
                   SN[c->st], DN[c->cause], (unsigned long long)c->mask_w, (unsigned long)k.arm, (unsigned long)k.armed_slots,
                   (unsigned long)k.slots, (unsigned long)k.rb_req, (unsigned long)k.rb_ok, (unsigned long)k.rb_lost,
                   (unsigned long)k.rb_ssb_bad, (unsigned long)k.resend, (unsigned long)k.mask_change, (unsigned long)k.arm_block_refused,
                   (unsigned long)k.own_reset, (unsigned long)k.kc6_events, (unsigned long)k.reon_max, (unsigned long)k.reon_n,
                   (unsigned long)k.reon_sum);
  for (int i = 0; i < C6D_N && w < n; i++)
    w += snprintf(out + w, n - w, "%s%s:%lu", i ? "," : "", DN[i], (unsigned long)k.disarm[i]);
  if (c->cfg.early && w < n) /* only with the switch on */
    w += snprintf(out + w, n - w, " c6e=on c6e_grid_arm=%lu c6e_rule_arm0=%lu c6e_cfg_stay=%lu c6e_grow=%lu c6e_shrink=%lu c6e_probe_disarm=%lu c6e_lock_grace=%lu",
                  (unsigned long)k.e_grid_arm, (unsigned long)k.e_rule_arm0, (unsigned long)k.e_cfg_stay, (unsigned long)k.e_grow,
                  (unsigned long)k.e_shrink, (unsigned long)k.e_probe_disarm, (unsigned long)k.e_lock_grace);
  if (c->cfg.hold && w < n) /* only with UE_FAB_WD_HOLD (the line is unchanged without it) */
    w += snprintf(out + w, n - w, " c6_hold=kc6:%lu c6_hold_rate=%lu", (unsigned long)k.hold_kc6, (unsigned long)c->hold_rate);
  static const char *LN[C6L_N] = {"c6_noRE_pdcch", "c6_noRE_tb", "c6_noRE_meas"};
  static const char *CN[C6LC_N] = {"verdict", "unsent", "missing", "flagged", "late", "hostlate", "full", "maybe", "trans", "other"};
  for (int l = 0; l < C6L_N && w < n; l++) {
    w += snprintf(out + w, n - w, " %s=", LN[l]);
    for (int i = 0; i < C6LC_N && w < n; i++)
      w += snprintf(out + w, n - w, "%s%s:%lu", i ? "," : "", CN[i], (unsigned long)k.noRE[l][i]);
  }
  return w < n ? w : n - 1;
}

uint64_t c6_mask_compute(int (*is_consumer)(void *ctx, int frame, int slot), void *ctx, int nframes, int *superset)
{
  uint64_t m = 0;
  int hit[40] = {0}, seen[40] = {0};
  if (nframes < 2) nframes = 2;
  for (int f = 0; f < nframes; f++)
    for (int s = 0; s < 20; s++) {
      const int ix = (f & 1) * 20 + s;
      seen[ix]++;
      if (is_consumer(ctx, f, s)) {
        hit[ix]++;
        m |= 1ull << ix;
      }
    }
  int sup = 0;
  for (int ix = 0; ix < 40; ix++)
    if (hit[ix] && hit[ix] < seen[ix]) sup += seen[ix] - hit[ix];
  if (superset) *superset = sup;
  return m;
}
