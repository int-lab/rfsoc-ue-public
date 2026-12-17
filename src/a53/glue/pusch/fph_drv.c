/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_drv.c: F-PUSCH driver: decides once per slot what the session with the fabric needs (tables, epoch, arm,
 *   disarm).
 */
#include <stdio.h>
#include <string.h>
#include "fph_drv.h"
#include "fph_k32.h"
#include "fph_s7.h"
static int g_s7, g_s7_st; /* the switch; the self-test is to be repeated while armed */
static fph_s7_t g_s7_n;

/* The fabric serves until the disarm's slot anyway (24 slots = 12 ms), so up to ~14 ms of the daemon's answer time is
  hidden, and a confirmation that comes late (-> FLUSH: nobody sends until the new epoch's first message) finds the
  epoch already written. Rule that makes it safe: ue_ulstage flushes at ANY message that arrives after its epoch
  register changed, so from the pass after the disarm until the new epoch NOTHING is sent (quiet). No confirmation
  in time (FLUSH = the host keeps out) and the daemon has not answered yet: the old epoch is kept, so that the late
  confirmation still
  counts: the fabric stopped at the disarm's slot, the host's slots are its own again at once, whatever the daemon takes.
  0 none, 1 the disarm went out in this pass, 2 asked + quiet, 3 = 2 + the confirmation is overdue. One driver per process (the glue's g_fpd). Off (default) = the driver of before. */
static int g_ep_early;
static int g_pre;
static uint32_t g_n_early, g_n_late_ok;
void fph_drv_ep_early(int on)
{
  g_ep_early = on != 0;
}
uint32_t fph_drv_ep_early_n(int late)
{
  return late ? g_n_late_ok : g_n_early;
}
static uint8_t next_ep(const fph_drv_t *d)
{
  const uint8_t e = (uint8_t)(d->h->epoch + 1);
  return e ? e : 1;
}

void fph_drv_init(fph_drv_t *d, fph_t *h, uint32_t tbs_cap)
{
  memset(d, 0, sizeof *d);
  g_pre = 0;
  g_s7_st = 0;
  d->h = h;
  d->tbs_cap = tbs_cap ? tbs_cap : 27141;
  d->tbs_typ = d->tbs_cap;
  snprintf(d->why, sizeof d->why, "not live");
}

static void unexpected_off(fph_drv_t *d);
static void new_epoch(fph_drv_t *d)
{
  uint8_t e = (uint8_t)(d->h->epoch + 1);
  if (!e)
    e = 1;
  fph_epoch(d->h, e); /* mirror empty; keep out until the board's FR_OFF of e */
  if (g_pre)
    d->resync = 0;
  g_pre = 0; /* the early asked epoch (the same number) is this one */
  d->ep_want = e, d->ep_first = 1, d->ep_off = 0, d->res_q = 0, d->settle = 0;
  d->n_ep++;
}

int fph_drv_enable(fph_drv_t *d, int sw, int cap, int xport, int board_ep)
{
  if (d->live || d->stopping)
    return d->live;
  if (sw && cap && xport && board_ep >= 0) {
    d->live = 1;
    d->h->on = 1;
    d->h->epoch = (uint8_t)board_ep;
    new_epoch(d);
    d->h->arm.st = FPA_FLUSH, d->start_flush = 1; /* the board may be armed from an earlier session: keep out until FR_OFF */
  } else
    snprintf(d->why, sizeof d->why, "%s", !sw ? "switch off" : !cap ? "board has no F-PUSCH (U9STATE fpusch_en / mode)"
                                          : !xport ? "no transport" : "board epoch not read yet");
  return d->live;
}

int fph_drv_rst_req(fph_drv_t *d)
{
  if (!d->rst_req)
    return 0;
  d->rst_req = 0;
  return 1;
}

void fph_drv_ep_ack(fph_drv_t *d, uint8_t e)
{
  d->ep_ack = e, d->ep_ack_v = 1;
}

int fph_drv_rec(fph_drv_t *d, const uint64_t *w, int n, int ns, fph_act_t *a)
{
  const int r = fph_rec(d->h, w, n, ns, a);
  if (r)
    return r;
  if (a->resync)
    d->resync = 1;
  for (int q = 0; q < 2; q++)
    if (a->stg_resend >> q & 1) {
      d->res_q |= (uint8_t)(1u << q), d->res_from[q] = a->resend_from[q];
    }
  if (a->gen_ref) { /* a bounded number of times */
    d->n_gen_ref++;
    d->settle = 0;
    unexpected_off(d); /* an FR_GEN is not a known-cause off period */
    d->recommit = 1;
    d->resync = 1;
    if (!d->tab_reg) {
      d->gen_off = 1;
      snprintf(d->why, sizeof d->why, "FR_GEN although the daemon reports fpusch_tab_reg=0 (daemon / bitstream mismatch)");
    } else if (d->h->arm.n_gen_drop >= FPH_DRV_DROP_MAX) {
      d->gen_off = 1;
      snprintf(d->why, sizeof d->why, "board dropped its arm %u times (FR_GEN NDI 0): arming off",
               d->h->arm.n_gen_drop);
    } else if (++d->gen_run >= FPH_DRV_GEN_MAX) {
      d->gen_off = 1;
      snprintf(d->why, sizeof d->why, "FR_GEN %u times in a row: arming off for the session", d->gen_run);
    }
  }
  if (a->kind == FK_ARM && a->reason == FR_OK && d->h->arm.st == FPA_ARMED)
    d->gen_run = 0;
  if (a->kind == FK_ARM && a->reason == FR_OFF) { /* records of another epoch are dropped by fph_rec: this epoch's flush */
    if (d->ep_off) {
      d->resync = 1;
      d->n_froff_extra++;
    }
    d->ep_off = 1, d->flush_retry = 0;
  }
  return 0;
}

void fph_drv_tbs(fph_drv_t *d, uint16_t now, uint32_t tbs)
{
  (void)now;
  if (!tbs)
    return;
  d->tbs_typ = d->tbs_typ - d->tbs_typ / 8 + tbs / 8;
  if (d->tbs_b[d->tbs_bi] < tbs)
    d->tbs_b[d->tbs_bi] = tbs;
}

static void tbs_age(fph_drv_t *d, uint16_t now)
{
  while (fph_sd(d->tbs_bslot, now) >= 20 || fph_sd(d->tbs_bslot, now) < 0) {
    if (fph_sd(d->tbs_bslot, now) < 0 || fph_sd(d->tbs_bslot, now) > 20 * FPH_DRV_TBSWIN) { /* a jump: restart the window */
      memset(d->tbs_b, 0, sizeof d->tbs_b);
      d->tbs_bslot = now, d->tbs_bi = 0;
      return;
    }
    d->tbs_bslot = (uint16_t)((d->tbs_bslot + 20) % FPH_NSLOT);
    d->tbs_bi = (uint8_t)((d->tbs_bi + 1) % FPH_DRV_TBSWIN);
    d->tbs_b[d->tbs_bi] = 0;
  }
}
static uint32_t tbs_max(const fph_drv_t *d)
{
  uint32_t m = 0;
  for (int i = 0; i < FPH_DRV_TBSWIN; i++)
    m = d->tbs_b[i] > m ? d->tbs_b[i] : m;
  return m ? m : d->tbs_cap; /* no grant in the last 100 ms: plan for the largest the config allows */
}

int fph_drv_recommit(fph_drv_t *d)
{
  if (!d->recommit)
    return 0;
  d->recommit = 0, d->n_recommit++;
  return 1;
}

int fph_drv_tables_writable(const fph_drv_t *d)
{
  return d->h->arm.st == FPA_OFF && !d->h->arm.dis_v && !d->h->arm.dis_done_v; /* the board's arm_v is clear */
}

int fph_drv_done(const fph_drv_t *d)
{
  return d->stopping && d->h->arm.st == FPA_OFF && !d->h->arm.dis_v && !d->start_flush;
}

/* (fph_drv.h): the settle the next arm needs */
static void unexpected_off(fph_drv_t *d)
{
  if (d->arm_run >= FPH_DRV_STABLE) {
    d->n_short = 0; /* an isolated event after a stable arm */
    return;
  }
  if (++d->n_short >= 2) /* the second short arm in a row ended by an unexpected event: churn */
    d->slow = 1, d->n_churn++;
}
uint32_t fph_drv_settle_need(const fph_drv_t *d)
{
  return d->slow ? FPH_DRV_SETTLE : FPH_DRV_SETTLE_FAST;
}
/* the known-cause events that end an off period on purpose clear the brake: the end of an RA, the end of H9's hold */
static void settle_events(fph_drv_t *d, const fph_slot_in_t *in)
{
  const uint8_t ra = in->ra || !in->connected;
  if ((d->ra_was && !ra) || (d->cfgp_was && !in->cfg_pending))
    d->slow = 0, d->n_short = 0;
  d->ra_was = ra, d->cfgp_was = in->cfg_pending;
}

/* the arm preconditions of this slot; 0 + d->why when one fails */
static int arm_pre(fph_drv_t *d, const fph_slot_in_t *in)
{
  if (in->stop || d->stopping)
    return snprintf(d->why, sizeof d->why, "stop"), 0;
  if (in->ra || !in->connected)
    return snprintf(d->why, sizeof d->why, "%s", in->ra ? "RA" : "not connected"), 0;
  if (d->gen_off)
    return 0; /* d->why holds the reason (fph_drv_rec) */
  if (in->cfg_pending && !(g_s7 && fph_s7_armed(d))) /* announced is not applied (fph_s7.h) */
    return snprintf(d->why, sizeof d->why, "RRC reconfiguration pending"), 0;
  if (in->tab_gen != in->cfg_gen)
    return snprintf(d->why, sizeof d->why, "tables of config %u not acknowledged (have %u)", in->cfg_gen, in->tab_gen), 0;
  char w[80];
  if (!fph_arm_check(&d->h->cfg, &in->ac, w, sizeof w))
    return snprintf(d->why, sizeof d->why, "%s", w), 0;
  return 1;
}

/* one message to the board; 1 = handed to the transport */
static int put(fph_drv_t *d, const fph_io_t *io, const uint64_t *w, int n)
{
  if (n <= 0)
    return 0;
  d->n_msgs++;
  if (io->send(io->ctx, w, n)) {
    d->n_send_err++;
    return 0;
  }
  return 1;
}

int fph_drv_slot(fph_drv_t *d, const fph_slot_in_t *in, const fph_io_t *io)
{
  if (!d->live)
    return 0;
  fph_t *h = d->h;
  const uint16_t now = in->now;
  int sent = 0;
  if (fph_drv_done(d) && !d->gave_up)
    return 0;
  tbs_age(d, now);
  if (in->stop)
    d->stopping = 1;
  if (d->start_flush) { /* the first slot: keep out of every slot from now on until the board's FR_OFF */
    h->arm.s_arm = now;
    d->start_flush = 0;
  }
  if (d->gave_up) { /* 20 slots later the board is taken as reset (best effort) */
    if (fph_sd(d->gave_up_t, now) >= 20 && h->arm.st != FPA_OFF) {
      h->arm.st = FPA_OFF, h->arm.dis_v = 0;
      snprintf(d->why, sizeof d->why, "gave up: no FR_OFF after %d epochs, FAB_RST UL sent", FPH_DRV_GIVEUP);
    }
    return 0;
  }
  fph_ctl_t c;
  memset(&c, 0, sizeof c);
  /* the board lost its state while armed (FAB_RST UL from elsewhere; its epoch register cleared and not restored by the
    daemon's keeper: every message dropped, no record): OAI's hooked grants stay unpaired (fp_unseen) - a new epoch */
  /* Bounded per session */
  if (h->arm.st == FPA_ARMED) {
    if (h->c.paired != d->paired_last || h->c.rec_ok != d->recok_last)
      d->unseen_run = 0;
    d->unseen_run += h->c.unseen - d->unseen_last;
    if (d->unseen_run >= FPH_DRV_UNSEEN) {
      d->unseen_run = 0, d->n_unseen_resync++, d->resync = 1; /* re-armed fast (bounded by FPH_DRV_UNSEEN_MAX) */
      if (d->n_unseen_resync >= FPH_DRV_UNSEEN_MAX && !d->gen_off) {
        d->gen_off = 1;
        snprintf(d->why, sizeof d->why, "the board lost its state %u times (no record while armed): arming off for the session",
                 d->n_unseen_resync);
      }
    }
  } else
    d->unseen_run = 0;
  d->unseen_last = h->c.unseen, d->paired_last = h->c.paired, d->recok_last = h->c.rec_ok;
  /* 1 a lost record / unhealed staging / a second FR_OFF (record path): a new epoch - also while stopping (the board's
    state is unknown) */
  /* A new epoch now would throw away the disarm's own confirmation: the host then keeps out until the daemon has
    written the epoch (30-250 ms when it is slow), although the fabric stops at the disarm's slot, 12 ms later. The
    epoch asked early follows right after the disarm anyway and clears the same things: wait for it. */
  const int hold = g_pre && h->arm.dis_v && (h->arm.st == FPA_ARMED || h->arm.st == FPA_WDRAW || g_pre == 3);
  if (d->resync && !hold) {
    d->resync = 0;
    /*       precondition: re-armed with the short settle on purpose (bounded: FLUSH give-up, UNSEEN_MAX; at K2 < rx2tx the long one
      would cost > 100 DTX) */
    new_epoch(d);
  }
  if (g_pre == 3) { /* whichever comes first, the daemon's answer or the late confirmation */
    const int ack = d->ep_ack_v && d->ep_ack == d->ep_want;
    if (!ack && !(h->arm.dis_ok && fph_sd(h->arm.s_dis, now) >= (int32_t)h->arm.rx2tx + 2)) {
      h->arm.flush_age = 0;
      settle_events(d, in);
      return 0;
    }
    if (!ack) /* confirmed and past: as fph_arm_tick's own rule */
      h->arm.st = FPA_OFF, h->arm.dis_v = 0, h->arm.dis_done_v = 1, h->arm.dis_done = h->arm.s_dis, g_n_late_ok++;
    if (ack || !d->stopping)
      new_epoch(d);
    g_pre = 0;
    if (fph_drv_done(d))
      return 0;
  }
  const int t = fph_tick(h, now, in->crnti, &c);
  if (t == FPA_DO_EPOCH) {
    memset(&c, 0, sizeof c);
    if (h->arm.flush_tmo) { /* no FR_OFF 400 slots after the epoch's first message: another epoch, a few times, then FAB_RST UL */
      h->arm.flush_tmo = 0;
      d->n_flush_retry_all++;
      if (++d->flush_retry >= FPH_DRV_GIVEUP) {
        d->gave_up = 1, d->rst_req = 1, d->gave_up_t = now, d->stopping = 1;
        return 0;
      }
      new_epoch(d);
    } else if (g_pre == 2 && h->arm.st == FPA_FLUSH && !(d->ep_ack_v && d->ep_ack == d->ep_want)) {
      g_pre = 3;
      settle_events(d, in);
      return 0;
    } else if (h->arm.st == FPA_FLUSH || !d->stopping) { /* a finished disarm needs no flush once stopping */
      new_epoch(d);
    }
  }
  if (g_pre) { /* a disarm is on its way (only with fph_drv_ep_early) */
    if (h->arm.dis_v && (h->arm.st == FPA_ARMED || h->arm.st == FPA_WDRAW)) {
      if (g_pre == 1)
        g_pre = 2, d->ep_want = next_ep(d), g_n_early++;
      settle_events(d, in);
      return 0;
    } else if (!d->stopping)
      g_pre = 0; /* (a stop that is confirmed needs no new epoch: the asked one stays unused) */
  }
  /* 2 nothing reaches the board while its epoch register holds another epoch: it would drop the message (stg_epoch) */
  if (!d->ep_ack_v || d->ep_ack != h->epoch) {
    d->n_wait_ep++;
    h->arm.flush_age = 0;
    return 0;
  }
  /* 3 arm / disarm */
  settle_events(d, in);
  if (h->arm.st == FPA_ARMED && !h->arm.dis_v) { /* a stable arm (no disarm in force) releases the brake */
    d->arm_run++;
    if (d->arm_run >= FPH_DRV_STABLE)
      d->slow = 0, d->n_short = 0;
  }
  const int pre = arm_pre(d, in);
  d->settle = pre ? d->settle + 1 : 0;
  d->pre_last = (uint8_t)pre;
  if (!(c.ctl & 1) && !d->ep_first) {
    if (h->arm.st == FPA_OFF && d->ep_off && pre && d->settle >= fph_drv_settle_need(d)) {
      h->arm.gen16 = d->tab_reg ? fph_gen16(in->tab_gen) : 0;
      if (fph_arm_req(&h->arm, now, in->crnti, &c))
        d->n_arm++, d->n_arm_fast += !d->slow, d->n_arm_slow += d->slow, d->arm_run = 0;
    } else if ((h->arm.st == FPA_REQ || h->arm.st == FPA_ARMED) && !pre) {
      if (fph_disarm_req(&h->arm, now, in->crnti, &c)) {
        d->n_dis++;
        d->n_dis_stop += d->stopping, d->n_dis_ra += !d->stopping && (in->ra || !in->connected);
        d->n_dis_cfg += !d->stopping && !in->ra && in->connected && (in->tab_gen != in->cfg_gen || in->cfg_pending);
        const int unexp = !d->stopping && !in->ra && in->connected && in->tab_gen == in->cfg_gen && !in->cfg_pending;
        d->n_dis_chk += unexp;
        /* every disarm but stop / RA / H9 is unexpected */
        if (!d->stopping && !in->ra && in->connected && !in->cfg_pending)
          unexpected_off(d);
      }
    }
  }
  /* 4 c1 every slot (it also carries the pending inv_all / ndi_reset; ta_cur = OAI's TA as its own TX of this slot uses
    it, so the board's jobs after this c1 use it too: at most ~2 slots early = one TA step, accepted; [57:48] = 0);
    c2 when it changed; c3 when the TA timer needs it; both also every FPH_DRV_REFRESH slots while the board may
    serve */
  {
    const unsigned keep = c.ctl;
    const fph_ctl_t c0 = c;
    c = in->c1;
    c.ctl = keep | 2;
    c.arm = c0.arm, c.frame = c0.frame, c.slot = c0.slot, c.crnti = c0.crnti;
    c.gen = c0.gen;
  }
  const int refresh = h->arm.st != FPA_OFF && now % FPH_DRV_REFRESH == 0;
  const int want2 = d->ep_first || !d->c2_v || refresh || in->c2.p_o_pusch != d->c2_last.p_o_pusch ||
                    in->c2.a_pl != d->c2_last.a_pl || in->c2.f_pc != d->c2_last.f_pc || in->c2.a_nonint != d->c2_last.a_nonint;
  if (want2) {
    c.ctl |= 4;
    c.p_o_pusch = in->c2.p_o_pusch, c.a_pl = in->c2.a_pl, c.f_pc = in->c2.f_pc, c.a_nonint = in->c2.a_nonint;
  }
  const int want3 = d->ep_first || !d->tat_v || refresh || in->tat_running != d->tat_run_sent || in->tat_inf != d->tat_inf_in ||
                    (in->tat_running && in->tat_end != d->tat_end_sent) ||
                    fph_tat_due(now, in->tat_running, in->tat_inf, in->tat_end, d->tat_inf_sent);
  fph_ctl_t c3;
  memset(&c3, 0, sizeof c3);
  if (want3) {
    fph_tat_ctl(now, in->tat_running, in->tat_inf, in->tat_end, &c3);
    c.ctl |= c3.ctl;
    c.tat_end = c3.tat_end, c.tat_inf = c3.tat_inf;
  }
  static uint64_t w[1100];
  int ctl_ok = 0; /* the message with this slot's controls was handed to the transport */
  /* 5 the epoch's first message: control only (the board flushes and answers FR_OFF; arming waits for it); kept on a
    send error; no FR_OFF FPH_DRV_FROFF_TMO slots after it: another epoch */
  if (d->ep_first) {
    c.ctl &= ~1u;
    if (put(d, io, w, fph_send(h, w, 1100, 0, NULL, 0, 0, NULL, &c, now))) {
      d->ep_first = 0, d->n_first++, d->ep_first_t = now, sent++, ctl_ok = 1;
    }
  } else {
    if (!d->ep_off && fph_sd(d->ep_first_t, now) > FPH_DRV_FROFF_TMO && h->arm.st != FPA_FLUSH) {
      d->n_frofftmo++; /* (FLUSH has its own time-out in the core) */
      new_epoch(d);
      return sent;
    }
    /* 6 resends the record path asked for: up to 64 entries per message, at most 4 messages per queue */
    for (int q = 0; q < 2; q++) {
      if (!(d->res_q >> q & 1))
        continue;
      d->res_q &= (uint8_t)~(1u << q);
      uint16_t from = d->res_from[q];
      for (int it = 0; it < 4; it++) {
        const int n = fph_resend(h, w, 1100, q, from);
        if (n <= 0)
          break;
        sent += put(d, io, w, n);
        d->n_resend++;
        from = (uint16_t)(from + FP_H0_NENT(w[0]));
      }
    }
    /* 7 an arm / disarm (c0) goes in a message of its own, without entries: a lost data message is healed by a resend, a
      lost c0 only by the arm / disarm time-outs (fph_arm_tick), so c0 never shares a message with data */
    int ctl_done = 0;
    if (c.ctl & 1) {
      ctl_done = 1; /* sent or not: the c0 never goes on with data */
      if (put(d, io, w, fph_send(h, w, 1100, 0, NULL, 0, 0, NULL, &c, now))) {
        sent++, ctl_ok = 1;
        if (g_ep_early && !c.arm)
          g_pre = 1; /* the disarm is out: ask for the next epoch at the next pass */
      } else
        d->n_c0_alone_fail++; /* the arm / disarm time-outs recover */
    }
    /* 8 staging while an arm is requested or in force; else the controls */
    if ((h->arm.st == FPA_REQ || h->arm.st == FPA_ARMED) && !h->arm.dis_v) {
      const uint32_t mx = tbs_max(d);
      const int m = fph_stage_step(h, io, now, d->tbs_typ < mx ? d->tbs_typ : mx, mx, ctl_done ? NULL : &c);
      sent += m;
      d->n_msgs += (uint32_t)m;
      ctl_ok |= !ctl_done && m > 0;
    } else if (!ctl_done && (c.ctl & ~2u || h->inv_pend || h->ndi_pend || h->arm.st != FPA_OFF)) { /* c1 while the board may serve */
      if (put(d, io, w, fph_send(h, w, 1100, 0, NULL, 0, 0, NULL, &c, now)))
        sent++, ctl_ok = 1;
    }
  }
  if (ctl_ok) {
    if (want2)
      d->c2_last = in->c2, d->c2_v = 1;
    if (want3)
      d->tat_v = 1, d->tat_run_sent = in->tat_running, d->tat_end_sent = in->tat_end, d->tat_inf_sent = (uint8_t)c3.tat_inf,
      d->tat_inf_in = in->tat_inf;
  }
  return sent;
}

void fph_chk_init(fph_chk_t *k)
{
  memset(k, 0, sizeof *k);
  k->der_cycle = k->st_cycle = UINT32_MAX;
}
static int chk_off(const fph_drv_t *d)
{
  return d->h->arm.st == FPA_OFF && !d->h->arm.dis_v;
}
void fph_s7_on(int on) { g_s7 = on != 0; }
const fph_s7_t *fph_s7_n(void) { return &g_s7_n; }
int fph_s7_armed(const fph_drv_t *d)
{
  return (d->h->arm.st == FPA_REQ || d->h->arm.st == FPA_ARMED) && !d->h->arm.dis_v && !d->stopping && !d->gave_up;
}
void fph_s7_seq(fph_chk_t *k, const fph_drv_t *d, uint64_t seq, int verdict)
{
  if (!g_s7 || !fph_s7_armed(d)) { /* off / a disarm on its way: the next arm makes both checks anyway */
    g_s7_st = 0;
    return;
  }
  if (seq == k->seq || !fph_chk_ok(k, d))
    return;
  if (verdict != FPH_S7_EQUAL) {
    g_s7_n.changed++;
    return; /* fph_chk_due then makes the checks stale: the driver disarms */
  }
  k->seq = seq, g_s7_n.kept++;
  g_s7_st = 1;
}
int fph_chk_due(fph_chk_t *k, const fph_drv_t *d, uint64_t seq)
{
  if (seq != k->seq) { /* an OAI config apply: every pass is stale */
    k->der_cycle = k->st_cycle = UINT32_MAX;
    k->seq = seq, k->n_inval++;
  }
  if (g_s7_st && fph_s7_armed(d))
    return FPH_CHK_SELFTEST; /* kept armed over an apply: the second check again */
  if (!chk_off(d) || d->stopping || d->gave_up)
    return FPH_CHK_NONE;
  if (d->settle == 0) {
    k->bad = 0; /* settling (re)starts: a failed check may be retried when the arm comes near again */
    if (k->der_cycle == d->n_arm || k->st_cycle == d->n_arm)
      k->der_cycle = k->st_cycle = UINT32_MAX;
  }
  if (k->bad || d->settle + 1 < fph_drv_settle_need(d) - FPH_CHK_AT)
    return FPH_CHK_NONE;
  if (k->der_cycle != d->n_arm)
    return FPH_CHK_DERIVE;
  if (k->st_cycle != d->n_arm)
    return FPH_CHK_SELFTEST;
  return FPH_CHK_NONE;
}
void fph_chk_done(fph_chk_t *k, fph_drv_t *d, int what, int pass)
{
  if (g_s7_st) {
    g_s7_st = 0, g_s7_n.st_again++, g_s7_n.st_bad += !pass;
    if (pass) { /* st_cycle stays the pass of the arm in force */
      k->n_st++;
      return;
    }
  }
  if (!pass) {
    d->slow = 1, d->n_chk_slow++;
    k->bad = 1, k->n_fail++;
    k->der_cycle = k->st_cycle = UINT32_MAX;
    return;
  }
  if (what == FPH_CHK_DERIVE)
    k->der_cycle = d->n_arm, k->n_der++;
  else if (what == FPH_CHK_SELFTEST)
    k->st_cycle = d->n_arm, k->n_st++;
}
int fph_chk_ok(const fph_chk_t *k, const fph_drv_t *d)
{
  if (k->bad)
    return 0;
  if (chk_off(d)) /* settling may run without the check; the last slots before the arm need both passes of this cycle */
    return d->settle + 1 < fph_drv_settle_need(d) - FPH_CHK_AT + 2 || (k->der_cycle == d->n_arm && k->st_cycle == d->n_arm);
  return k->der_cycle != UINT32_MAX && k->der_cycle + 1 == d->n_arm && k->st_cycle + 1 == d->n_arm;
}

int fph_drv_c2(fph_drv_t *d, const fph_ctl_t *c2, const fph_io_t *io, uint16_t now)
{
  fph_t *h = d->h;
  if (g_pre >= 2) /* quiet (asked: the register may have changed already) */
    return 0;
  if (!d->live || d->gave_up || d->stopping || !d->c2_v || d->ep_first || !d->ep_ack_v || d->ep_ack != h->epoch ||
      h->arm.st == FPA_OFF)
    return 0;
  if (c2->p_o_pusch == d->c2_last.p_o_pusch && c2->a_pl == d->c2_last.a_pl && c2->f_pc == d->c2_last.f_pc &&
      c2->a_nonint == d->c2_last.a_nonint)
    return 0;
  fph_ctl_t c;
  memset(&c, 0, sizeof c);
  c.ctl = 4; /* c2 only: no c0 (arm state), no c1 (its TA / triggers are H5's, and only H5 may carry inv_all / ndi_reset) */
  c.p_o_pusch = c2->p_o_pusch, c.a_pl = c2->a_pl, c.f_pc = c2->f_pc, c.a_nonint = c2->a_nonint;
  uint64_t w[16];
  if (!put(d, io, w, fph_send(h, w, 16, 0, NULL, 0, 0, NULL, &c, now))) {
    d->n_c2push_fail++; /* c2_last unchanged: the next H5 sends it */
    return 0;
  }
  d->c2_last.p_o_pusch = c2->p_o_pusch, d->c2_last.a_pl = c2->a_pl, d->c2_last.f_pc = c2->f_pc, d->c2_last.a_nonint = c2->a_nonint;
  d->n_c2push++;
  return 1;
}

int fph_drv_summary(const fph_drv_t *d, char *b, int n)
{
  return snprintf(b, (size_t)n, "drv live=%u ep=%u/%u%s st=%u ep_n=%u arm=%u dis=%u(ra %u cfg %u chk %u stop %u) msgs=%u resend=%u "
                  "send_err=%u wait_ep=%u typ=%u flush_tmo=%u froff_tmo=%u froff_extra=%u c0_fail=%u ack_late=%u gave_up=%u "
                  "gen_ref=%u recommit=%u gen_off=%u unseen_rs=%u c2push=%u/%u arm_fast=%u/%u churn=%u chk_slow=%u why='%s'",
                  d->live, d->h->epoch, d->ep_ack, d->ep_ack_v ? "" : "(none)", d->h->arm.st, d->n_ep, d->n_arm, d->n_dis,
                  d->n_dis_ra, d->n_dis_cfg, d->n_dis_chk, d->n_dis_stop, d->n_msgs, d->n_resend, d->n_send_err, d->n_wait_ep,
                  d->tbs_typ, d->n_flush_retry_all, d->n_frofftmo, d->n_froff_extra, d->n_c0_alone_fail, d->h->arm.n_ack_late,
                  d->gave_up, d->n_gen_ref, d->n_recommit, d->gen_off, d->n_unseen_resync, d->n_c2push, d->n_c2push_fail, d->n_arm_fast,
                  d->n_arm_slow, d->n_churn, d->n_chk_slow, d->why);
}

/* (fph_drv.h) */
static int tok(char *b, int n, const char *pfx, const char *w)
{
  int k = snprintf(b, (size_t)n, "%s", pfx);
  for (const unsigned char *p = (const unsigned char *)w; *p && k < n - 1 && k < 72; p++) {
    const unsigned char ch = *p;
    b[k++] = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || ch == '/'
                     || ch == ':' || ch == '+' || ch == '='
                 ? (char)ch
                 : '_';
  }
  if (k < n)
    b[k] = 0;
  return k;
}
int fph_drv_armwhy(const fph_drv_t *d, char *b, int n)
{
  const fph_arm_t *a = &d->h->arm;
  if (n <= 0)
    return 0;
  if (!d->live)
    return tok(b, n, "not_live:", d->why);
  if (d->gave_up)
    return tok(b, n, "gave_up", "");
  if (d->stopping)
    return tok(b, n, "stopping", "");
  if (a->st == FPA_ARMED)
    return tok(b, n, a->dis_v ? "armed_disarming" : "armed", "");
  if (a->st == FPA_REQ)
    return tok(b, n, "arm_requested", "");
  if (a->st == FPA_WDRAW)
    return tok(b, n, "withdraw", "");
  if (d->gen_off)
    return tok(b, n, "off:", d->why);
  if (!d->ep_ack_v || d->ep_ack != d->h->epoch)
    return tok(b, n, "epoch_wait", ""); /* the daemon has not written this epoch to the board yet */
  if (a->st == FPA_FLUSH || !d->ep_off || d->ep_first)
    return tok(b, n, "epoch_flush", ""); /* waiting for the board's FR_OFF of this epoch */
  if (a->dis_v || a->dis_done_v)
    return tok(b, n, "disarm_pending", "");
  if (!d->pre_last)
    return tok(b, n, "", d->why);
  if (d->settle < fph_drv_settle_need(d)) {
    char s[24];
    snprintf(s, sizeof s, "settling_%u/%u", d->settle, (unsigned)fph_drv_settle_need(d));
    return tok(b, n, s, "");
  }
  return tok(b, n, "arm_due", "");
}
