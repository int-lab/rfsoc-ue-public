/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_pdcch_auth.c: Rules for using the fabric's DCI records instead of OAI's PDCCH decoding: implementation.
 */
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "ue_pdcch_auth.h"
#include "ue_pdcch_cmp.h"

#define PA_HB_US 10
#define PA_HLO_US (-5000)
#define PA_HN 2000
#define PA_RING 16

typedef struct {
  uint64_t n[PA_HN + 2];
  uint64_t cnt;
  int64_t min, max;
} pa_hist_t;

struct pa {
  pthread_mutex_t mu;
  pa_cfg_t c;
  pa_cnt_t k;
  pa_hist_t h[PA_NH];
  int64_t ev_auth[PA_RING];
  int n_auth;
  int64_t ev_sh[PA_RING];
  int n_sh;
  int trig_auth, trig_sh, lane_dead, any_ev;
  int trig_ev;        /* the event kind that completed the authority trigger (OFF cause) */
  int off_cause;
  int fired;          /* this authority episode already ended with OFF + RST */
  int prev_mode;      /* 0 off, 1 authority, 2 shadow at the last boundary (-1 before the first) */
  int64_t last_rst;
  int64_t rst_t[PA_RING]; /* the FAB_RST times (cap) */
  int n_rst, gave_up;
  int64_t fence, st_hold_until, t_poll;
  int have_st;
  uint32_t st_dead, st_wd;
  int hold;           /* pa_set_hold */
};

void pa_cfg_default(pa_cfg_t *c)
{
  *c = (pa_cfg_t){.d_dci_us = 650,
                  .d_s2_us = 450, /* 0 = hard T + 650 only */
                  .l_pc_us = 700, .legacy_us = 400, .w_max_us = 900, .wall_pad_us = 200,
                  .wd_k = 4, .wd_win_us = 1000000, .rst_min_us = 1000000,
                  .fence_pad_us = 1000, .st_hold_us = 250000, .rst_cap_n = 3, .rst_cap_win_us = 60000000};
}

static void h_add(pa_hist_t *h, int64_t v)
{
  const int64_t b = v - PA_HLO_US;
  const int i = b < 0 ? 0 : (b >= (int64_t)PA_HN * PA_HB_US ? PA_HN + 1 : 1 + (int)(b / PA_HB_US));
  h->n[i]++;
  if (!h->cnt || v < h->min) h->min = v;
  if (!h->cnt || v > h->max) h->max = v;
  h->cnt++;
}
static int64_t h_q(const pa_hist_t *h, double q)
{
  if (!h->cnt) return -1;
  const uint64_t want = (uint64_t)(q * (double)h->cnt + 0.999999);
  uint64_t s = 0;
  for (int i = 0; i < PA_HN + 2; i++) {
    s += h->n[i];
    if (s >= want && s) {
      if (i == 0) return h->min;
      if (i == PA_HN + 1) return h->max;
      const int64_t up = PA_HLO_US + (int64_t)i * PA_HB_US;
      return up > h->max ? h->max : up;
    }
  }
  return h->max;
}

pa_t *pa_new(const pa_cfg_t *c)
{
  pa_t *p = calloc(1, sizeof(*p));
  if (!p) return NULL;
  pthread_mutex_init(&p->mu, NULL);
  if (c) p->c = *c;
  else pa_cfg_default(&p->c);
  p->last_rst = INT64_MIN / 2;
  p->fence = INT64_MIN;
  p->st_hold_until = INT64_MIN;
  p->prev_mode = -1;
  if (p->c.rst_cap_n > PA_RING) p->c.rst_cap_n = PA_RING;
  return p;
}
void pa_free(pa_t *p)
{
  if (!p) return;
  pthread_mutex_destroy(&p->mu);
  free(p);
}
const pa_cfg_t *pa_cfg(const pa_t *p) { return &p->c; }

int pa_may_send(pa_t *p, int64_t T_us, int64_t now_us)
{
  if (!T_us || now_us <= T_us + p->c.l_pc_us) return 1;
  pthread_mutex_lock(&p->mu);
  p->k.host_late++;
  pthread_mutex_unlock(&p->mu);
  return 0;
}

static uint32_t bits(uint32_t w, int hi, int lo) { return (w >> lo) & ((1u << (hi - lo + 1)) - 1); }

int pa_symbol_rule_words(const uint32_t *w, int n)
{
  if (n < 4) return 0;
  const int nss = bits(w[1], 3, 0);
  int i = 4;
  for (int s = 0; s < nss; s++) {
    if (i + 6 > n) return UE_FAB_V_SYMBOL; /* malformed: never send what cannot be checked */
    const uint32_t s0 = w[i], s1 = w[i + 1];
    i += 6;
    const int ncand = bits(s0, 22, 16), rej = bits(s0, 30, 27);
    const int dur = bits(s1, 19, 18), nocc = bits(s1, 29, 26);
    for (int m = 0; m < nocc; m++) {
      if (i + m * (dur + 1) >= n) return UE_FAB_V_SYMBOL;
      const int sym = bits(w[i + m * (dur + 1)], 3, 0);
      if (!rej && sym + dur - 1 > 2) return UE_FAB_V_SYMBOL;
    }
    i += nocc * (dur + 1) + (ncand + 1) / 2;
  }
  return 0;
}

int pa_symbol_rule(pa_t *p, const ue_fab_job_t *j)
{
  uint32_t w[UE_FAB_W_PDCCH];
  const int n = j->w.n < UE_FAB_W_PDCCH ? j->w.n : UE_FAB_W_PDCCH;
  for (int k = 0; k < n; k++) w[k] = (uint32_t)j->w.v[k].w;
  const int r = pa_symbol_rule_words(w, n);
  if (r && p) {
    pthread_mutex_lock(&p->mu);
    p->k.symbol_rej++;
    pthread_mutex_unlock(&p->mu);
  }
  return r;
}

int64_t pa_deadline(const pa_t *p, int64_t T_us, int64_t t_send_us, int early, int64_t entry_us)
{
  int64_t d;
  if (!T_us)
    d = entry_us + p->c.legacy_us;
  else {
    d = T_us + p->c.d_dci_us;
    /* the d_s2_us term never for an early slot */
    if (!early && p->c.d_s2_us > 0 && t_send_us && t_send_us + p->c.d_s2_us > d) d = t_send_us + p->c.d_s2_us;
  }
  const int64_t lim = entry_us + p->c.w_max_us + p->c.wall_pad_us;
  if (d > lim) d = lim;
  return d;
}

int pa_group_check(const ue_fab_dci_slot_t *d)
{
  return d->flags ? PA_FB_FLAGGED : PA_DELIVER;
}

/* caller holds the mutex */
static void ev_push(pa_t *p, int ev, int64_t now)
{
  p->k.ev[ev]++;
  p->any_ev = 1;
  if (ev == PA_EV_LANEDEAD) {
    p->lane_dead = 1;
    return;
  }
  int64_t *r = ev == PA_EV_NOREC ? p->ev_sh : p->ev_auth;
  int *n = ev == PA_EV_NOREC ? &p->n_sh : &p->n_auth;
  r[*n % PA_RING] = now;
  (*n)++;
  if (*n >= p->c.wd_k) {
    const int64_t oldest = r[(*n - p->c.wd_k) % PA_RING];
    if (now - oldest <= p->c.wd_win_us) {
      if (ev == PA_EV_NOREC) p->trig_sh = 1;
      else p->trig_auth = 1, p->trig_ev = ev;
    }
  }
}

void pa_p12(pa_t *p, int outcome, int unsent_cause, int64_t T_us, int64_t t_grp_us, int64_t wait_us, int wall_tmo, int64_t now_us)
{
  pthread_mutex_lock(&p->mu);
  if (outcome >= 0 && outcome < PA_NOUT) p->k.out[outcome]++;
  if (outcome == PA_FB_UNSENT && unsent_cause >= 0 && unsent_cause < 4) p->k.unsent[unsent_cause]++;
  if (wall_tmo) p->k.wall_tmo++;
  if (outcome != PA_FB_UNSENT) h_add(&p->h[PA_H_WAIT], wait_us);
  if (T_us && t_grp_us) h_add(&p->h[PA_H_GRP_T], t_grp_us - T_us);
  if (T_us && outcome == PA_DELIVER) h_add(&p->h[PA_H_P12_T], now_us - T_us);
  if (outcome == PA_FB_MISSING) ev_push(p, PA_EV_MISSING, now_us);
  if (outcome == PA_FB_FLAGGED) ev_push(p, PA_EV_FLAGGED, now_us);
  pthread_mutex_unlock(&p->mu);
}

void pa_ifm(pa_t *p, int64_t wait_ns)
{
  pthread_mutex_lock(&p->mu);
  h_add(&p->h[PA_H_IFM], wait_ns / 1000);
  pthread_mutex_unlock(&p->mu);
}

void pa_event(pa_t *p, int ev, int64_t now_us)
{
  if (ev < 0 || ev >= PA_NEV) return;
  pthread_mutex_lock(&p->mu);
  ev_push(p, ev, now_us);
  pthread_mutex_unlock(&p->mu);
}

void pa_norec(pa_t *p, int n_new, int n_old, int64_t now_us)
{
  pthread_mutex_lock(&p->mu);
  for (int i = 0; i < n_new; i++) ev_push(p, PA_EV_NOREC, now_us);
  if (n_old > 0) p->k.norec_fenced += (uint32_t)n_old;
  pthread_mutex_unlock(&p->mu);
}
int64_t pa_rst_fence(pa_t *p)
{
  pthread_mutex_lock(&p->mu);
  const int64_t f = p->fence;
  pthread_mutex_unlock(&p->mu);
  return f;
}
int pa_off_cause(pa_t *p)
{
  pthread_mutex_lock(&p->mu);
  const int c = p->off_cause;
  pthread_mutex_unlock(&p->mu);
  return c;
}

int pa_stats(pa_t *p, const uint32_t w[64], int64_t now_us)
{
  /* lane L words 16 + 6 L ..: fwd, off, dead drops, fmt, seg, wd aborts; PDCCH = lane 1 -> 22..27 */
  const uint32_t dead = w[24], wd = w[27];
  int sign = 0;
  pthread_mutex_lock(&p->mu);
  if (now_us < p->st_hold_until) { /* just after a FAB_RST: a new baseline only */
    p->have_st = 0;
    p->k.stats_hold++;
  }
  if (p->have_st) {
    /* a counter that went down was reset (daemon / bitstream restart): new baseline, no event */
    if (dead >= p->st_dead && wd >= p->st_wd && (dead > p->st_dead || wd > p->st_wd)) sign = 1;
  }
  p->have_st = 1;
  p->st_dead = dead;
  p->st_wd = wd;
  if (sign) {
    p->k.lane_dead_reads++;
    ev_push(p, PA_EV_LANEDEAD, now_us);
  }
  pthread_mutex_unlock(&p->mu);
  return sign;
}

int pa_stats_poll(pa_t *p, int (*words)(uint32_t w[64]), int pdcch_on, int period_ms, int64_t now_us)
{
  if (!p || !words || period_ms <= 0) return 0;
  if (!pdcch_on) { /* no PDCCH lane in use: no read; when it comes back the first read is a new baseline */
    pthread_mutex_lock(&p->mu);
    p->have_st = 0;
    p->t_poll = 0;
    pthread_mutex_unlock(&p->mu);
    return 0;
  }
  pthread_mutex_lock(&p->mu);
  const int due = !p->t_poll || now_us >= p->t_poll + (int64_t)period_ms * 1000;
  if (due) p->t_poll = now_us;
  pthread_mutex_unlock(&p->mu);
  if (!due) return 0;
  uint32_t w[64];
  if (words(w) != 1) { /* 0 = no STATS packet yet (STATS off, older plugin, PDCCH added later): w is NOT filled */
    pthread_mutex_lock(&p->mu);
    p->k.stats_none++;
    pthread_mutex_unlock(&p->mu);
    return 0;
  }
  pthread_mutex_lock(&p->mu);
  p->k.stats_reads++;
  pthread_mutex_unlock(&p->mu);
  return pa_stats(p, w, now_us);
}

/* caller holds the mutex: may a FAB_RST go out now? (cap: rst_cap_n within rst_cap_win, then give up for the run) */
static int rst_allowed(pa_t *p, int64_t now, int *act)
{
  if (p->gave_up) {
    p->k.rst_giveup++;
    return 0;
  }
  int n = 0;
  for (int i = 0; i < p->n_rst && i < PA_RING; i++)
    if (now - p->rst_t[i] < p->c.rst_cap_win_us) n++;
  if (n >= p->c.rst_cap_n) {
    p->gave_up = 1;
    p->k.rst_giveup++;
    *act |= PA_ACT_GIVEUP;
    return 0;
  }
  return 1;
}
/* caller holds the mutex: a FAB_RST goes out now: every latch and count restarts after it */
static void on_rst(pa_t *p, int64_t now)
{
  p->last_rst = now;
  p->rst_t[p->n_rst % PA_RING] = now;
  p->n_rst++;
  p->trig_auth = p->trig_sh = p->lane_dead = 0;
  p->n_auth = p->n_sh = 0;
  p->fence = now + p->c.fence_pad_us;
  p->have_st = 0; /* the next STATS read (and every read within st_hold) is a new baseline */
  p->st_hold_until = now + p->c.st_hold_us;
}

int pa_boundary(pa_t *p, int auth, int shadow, int64_t now_us)
{
  int act = 0;
  pthread_mutex_lock(&p->mu);
  const int mode = auth ? 1 : shadow ? 2 : 0;
  if (mode != p->prev_mode && p->prev_mode >= 0) { /* (-1: the first boundary of the run, nothing to carry over) */
    p->trig_auth = p->trig_sh = p->lane_dead = 0;
    p->n_auth = p->n_sh = 0;
  }
  if (auth && p->prev_mode != 1) p->fired = 0; /* the operator put PDCCH (back) into authority: a new episode */
  p->prev_mode = mode;
  if (auth && p->hold) { /* count-only episode; RST only on the board's lane-dead sign */
    if (p->trig_auth || p->lane_dead) {
      p->k.hold_ep++;
      if (p->lane_dead && now_us - p->last_rst >= p->c.rst_min_us && rst_allowed(p, now_us, &act)) {
        act |= PA_ACT_RST;
        p->k.fab_rst++;
        p->k.hold_rst++;
        p->k.rst_cause[PA_EV_LANEDEAD]++;
        on_rst(p, now_us);
      }
      p->trig_auth = 0, p->n_auth = 0, p->lane_dead = 0;
    }
  } else
  if (auth) {
    if ((p->trig_auth || p->lane_dead) && !p->fired) {
      act |= PA_ACT_OFF; /* OFF always (safety), also after a give-up */
      p->k.auto_off++;
      p->off_cause = p->lane_dead ? PA_EV_LANEDEAD : p->trig_ev;
      if (rst_allowed(p, now_us, &act)) {
        act |= PA_ACT_RST;
        p->k.fab_rst++;
        p->k.rst_cause[p->lane_dead ? PA_EV_LANEDEAD : p->trig_ev]++;
        on_rst(p, now_us);
      }
      p->fired = 1;
    }
  } else if (shadow) {
    if (p->trig_sh || p->lane_dead) {
      if (now_us - p->last_rst < p->c.rst_min_us) {
        p->k.rate_drop++;
        p->trig_sh = 0, p->n_sh = 0, p->lane_dead = 0;
      } else {
        const int cause = p->lane_dead ? PA_EV_LANEDEAD : PA_EV_NOREC;
        if (rst_allowed(p, now_us, &act)) {
          act |= PA_ACT_RST;
          p->k.fab_rst++;
          p->k.rst_cause[cause]++;
          on_rst(p, now_us);
        }
        (void)cause;
        p->trig_sh = 0, p->n_sh = 0, p->lane_dead = 0;
      }
    }
  }
  if (act & (PA_ACT_OFF | PA_ACT_RST)) p->trig_auth = 0, p->n_auth = 0, p->lane_dead = 0;
  if (!auth && !shadow) p->trig_auth = p->trig_sh = p->lane_dead = 0, p->n_auth = p->n_sh = 0;
  if (auth && p->fired) p->trig_auth = p->lane_dead = 0; /* nothing more until the mode changes */
  if (!auth) p->trig_auth = 0, p->n_auth = 0;  /* authority events do not carry into shadow */
  p->any_ev = 0;
  pthread_mutex_unlock(&p->mu);
  return act;
}

void pa_audit(pa_t *p, int ran)
{
  pthread_mutex_lock(&p->mu);
  if (ran) p->k.audit_runs++;
  else p->k.audit_skipped++;
  pthread_mutex_unlock(&p->mu);
}

void pa_get_counters(pa_t *p, pa_cnt_t *o)
{
  pthread_mutex_lock(&p->mu);
  *o = p->k;
  pthread_mutex_unlock(&p->mu);
}
int64_t pa_hist_q(pa_t *p, int w, double q)
{
  if (w < 0 || w >= PA_NH) return -1;
  pthread_mutex_lock(&p->mu);
  const int64_t v = h_q(&p->h[w], q);
  pthread_mutex_unlock(&p->mu);
  return v;
}

void pa_s2(pa_t *p, int s2, int64_t T_us, int64_t t_grp_us)
{
  if (!p || !s2) return;
  pthread_mutex_lock(&p->mu);
  p->k.s2_slots++;
  if (T_us && t_grp_us && t_grp_us > T_us + p->c.d_dci_us) p->k.s2_late++;
  pthread_mutex_unlock(&p->mu);
}

void pa_set_hold(pa_t *p, int on)
{
  pthread_mutex_lock(&p->mu);
  p->hold = on ? 1 : 0;
  pthread_mutex_unlock(&p->mu);
}

int pa_summary(pa_t *p, char *out, int n)
{
  static const char *hn[PA_NH] = {"wait", "ifm", "grp_T", "p12_T"};
  pthread_mutex_lock(&p->mu);
  const pa_cnt_t *k = &p->k;
  int len = snprintf(out, n,
                     "pa_deliver=%u pa_fb_unsent=%u pa_fb_missing=%u pa_fb_flagged=%u pa_unsent_v=%u pa_unsent_pg=%u pa_unsent_hl=%u"
                     " pa_unsent_se=%u pa_ev_missing=%u pa_ev_flagged=%u pa_ev_norec=%u pa_ev_lanedead=%u pa_auto_off=%u pa_fab_rst=%u"
                     " pa_wall_tmo=%u pa_host_late=%u pa_symbol_rej=%u pa_audit=%u pa_audit_skip=%u"
                     " pa_rst_giveup=%u pa_rate_drop=%u pa_norec_fenced=%u pa_stats_reads=%u pa_stats_none=%u pa_stats_hold=%u"
                     " pc_s2_slots=%u pc_s2_late=%u pa_rst_c=%u/%u/%u/%u",
                     k->out[0], k->out[1], k->out[2], k->out[3], k->unsent[0], k->unsent[1], k->unsent[2], k->unsent[3], k->ev[0],
                     k->ev[1], k->ev[2], k->ev[3], k->auto_off, k->fab_rst, k->wall_tmo, k->host_late, k->symbol_rej, k->audit_runs,
                     k->audit_skipped, k->rst_giveup, k->rate_drop, k->norec_fenced, k->stats_reads, k->stats_none, k->stats_hold,
                     k->s2_slots, k->s2_late, k->rst_cause[PA_EV_MISSING], k->rst_cause[PA_EV_FLAGGED],
                     k->rst_cause[PA_EV_NOREC], k->rst_cause[PA_EV_LANEDEAD]);
  if (p->hold && len < n) /* only with hold on (the line of a hold-off run is unchanged) */
    len += snprintf(out + len, n - len, " pa_hold_ep=%u pa_hold_rst=%u", k->hold_ep, k->hold_rst);
  for (int w = 0; w < PA_NH && len < n; w++)
    len += snprintf(out + len, n - len, " pa_h_%s=%lld/%lld/%lld/%lld(n%llu)", hn[w], (long long)h_q(&p->h[w], 0.5),
                    (long long)h_q(&p->h[w], 0.99), (long long)h_q(&p->h[w], 0.999), (long long)(p->h[w].cnt ? p->h[w].max : -1),
                    (unsigned long long)p->h[w].cnt);
  pthread_mutex_unlock(&p->mu);
  return len < n ? len : n - 1;
}
