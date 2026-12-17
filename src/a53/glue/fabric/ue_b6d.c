/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_b6d.c: Separate limits for the uplink processing time (K2) and the HARQ-ACK delay (K1): implementation.
 */
/* The K1/K2 split, host side: see ue_b6d.h. One translation unit with ue_fab.c (#include, as ue_fack_host.c: no build list
 * changes). Every function is a no-op / "OAI's way" while b->on is 0. */
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include "ue_b6d.h"
#include "ue_fack_host.h" /* fkh_sym_start: the symbol's air time inside the slot (the board's t_b rule) */

static inline int b6d_abs(const b6d_t *b, int frame, int slot) { return (frame & 1023) * b->spf + slot; }
static inline b6d_slot_t *b6d_at(b6d_t *b, int abs) { return &b->s[abs % B6D_N]; }
static inline b6d_slot_t *b6d_find(b6d_t *b, int frame, int slot) /* under b->mu; NULL = no record of this slot */
{
  const int a = b6d_abs(b, frame, slot);
  b6d_slot_t *r = b6d_at(b, a);
  return r->abs1 == a + 1 ? r : NULL;
}

void b6d_hist_init(b6d_hist_t *h, int lo, int w)
{
  memset(h, 0, sizeof(*h));
  h->lo = lo, h->w = w > 0 ? w : 1;
  h->mn = INT_MAX, h->mx = INT_MIN;
}
void b6d_hist_add(b6d_hist_t *h, int v) /* one writer per histogram (UE_thread); readers may see a torn snapshot */
{
  const int i = v < h->lo ? -1 : (v - h->lo) / h->w;
  if (i < 0) __atomic_add_fetch(&h->under, 1, __ATOMIC_RELAXED);
  else if (i >= B6D_HB) __atomic_add_fetch(&h->over, 1, __ATOMIC_RELAXED);
  else __atomic_add_fetch(&h->n[i], 1, __ATOMIC_RELAXED);
  if (v < h->mn) h->mn = v;
  if (v > h->mx) h->mx = v;
  __atomic_add_fetch(&h->tot, 1, __ATOMIC_RELAXED);
}
int b6d_hist_q(const b6d_hist_t *h, double q)
{
  const uint32_t tot = h->tot;
  if (!tot) return 0;
  if (q <= 0) return h->mn;
  if (q >= 1) return h->mx;
  const uint32_t want = (uint32_t)(q * tot + 0.999999);
  uint32_t c = h->under;
  if (c >= want) return h->lo;
  for (int i = 0; i < B6D_HB; i++)
    if ((c += h->n[i]) >= want) return h->lo + (i + 1) * h->w;
  return h->mx;
}

int b6d_init(b6d_t *b, int build, int k1_min, int spf, int k2_min)
{
  memset(b, 0, sizeof(*b));
  pthread_mutex_init(&b->mu, NULL);
  b->build = build, b->k1_min = k1_min, b->spf = spf, b->k2_min = k2_min;
  b->lead_min_us = INT32_MAX;
  b->bind_lead_us = 200, b->d_uci_us = 10, b->guard_us = 0; /* defaults until the glue read the board's */
  b->loss_ms = 5000;
  b->out_since_us = -1;
  b6d_hist_init(&b->h[B6D_H_START], -1000, 10);  /* pass start: lead to the slot's first sample */
  b6d_hist_init(&b->h[B6D_H_IFM], 0, 5);         /* OAI's if_mutex wait in the pass */
  b6d_hist_init(&b->h[B6D_H_SEND], 0, 5);        /* the UCI_JOB's send call */
  b6d_hist_init(&b->h[B6D_H_MARGIN], -1000, 10); /* sent: margin to t_b - d_uci */
  int e = B6D_E_OK;
  if (spf != 20) e = B6D_E_MU;
  else if (k1_min < 2 || k1_min >= build || build > 8) e = B6D_E_K1;
  else if (build > k2_min) e = B6D_E_K2;
  b->on = e == B6D_E_OK;
  return e;
}
void b6d_off(b6d_t *b) { __atomic_store_n(&b->on, 0, __ATOMIC_RELAXED); }
void b6d_clear(b6d_t *b)
{
  if (!b->on) return;
  pthread_mutex_lock(&b->mu);
  memset(b->s, 0, sizeof(b->s));
  pthread_mutex_unlock(&b->mu);
}
int b6d_short_count(b6d_t *b, int k1, int c)
{
  if (!b6d_short(b, k1)) return 0;
  b6d_count(b, c);
  return 1;
}
void b6d_set_timing(b6d_t *b, int bind_lead_us, int d_uci_us, int guard_us)
{
  if (bind_lead_us >= 0) __atomic_store_n(&b->bind_lead_us, bind_lead_us, __ATOMIC_RELAXED);
  if (d_uci_us >= 0) __atomic_store_n(&b->d_uci_us, d_uci_us, __ATOMIC_RELAXED);
  if (guard_us >= 0) __atomic_store_n(&b->guard_us, guard_us, __ATOMIC_RELAXED);
}
void b6d_tx_created(b6d_t *b, int frame, int slot, int ul, int own, int64_t ts)
{
  if (!b->on) return;
  const int a = b6d_abs(b, frame, slot);
  pthread_mutex_lock(&b->mu);
  *b6d_at(b, a) = (b6d_slot_t){.abs1 = a + 1, .own = ul && own ? 1 : 0, .ts = ts};
  pthread_mutex_unlock(&b->mu);
  if (ul) b6d_count(b, own ? B6D_C_TOK_OWN : B6D_C_TOK_OAI);
}
int b6d_main_pucch(b6d_t *b, int frame, int slot)
{
  if (!b->on) return 1;
  pthread_mutex_lock(&b->mu);
  b6d_slot_t *r = b6d_find(b, frame, slot);
  if (r && r->own) {
    pthread_mutex_unlock(&b->mu);
    b6d_count(b, B6D_C_MAIN_SKIP);
    return 0;
  }
  if (!r) { /* a slot created before the records existed (first slots, after a resync): OAI's way, decided now - but only into an
       EMPTY index: after a resync an old-timeline build must not overwrite a new owned record */
    const int a = b6d_abs(b, frame, slot);
    b6d_slot_t *x = b6d_at(b, a);
    if (x->abs1 != 0) {
      pthread_mutex_unlock(&b->mu);
      b6d_count(b, B6D_C_MAIN_NOREC);
      return 1;
    }
    *x = (b6d_slot_t){.abs1 = a + 1, .ts = -1};
    r = x;
  }
  r->decided = 1;
  pthread_mutex_unlock(&b->mu);
  b6d_count(b, B6D_C_MAIN_RUN);
  return 1;
}
int b6d_owned(b6d_t *b, int frame, int slot)
{
  if (!b->on) return 0;
  pthread_mutex_lock(&b->mu);
  const b6d_slot_t *r = b6d_find(b, frame, slot);
  const int o = r && r->own;
  pthread_mutex_unlock(&b->mu);
  return o;
}
int b6d_p10_own(b6d_t *b, int frame, int slot, int n)
{
  const int o = b6d_owned(b, frame, slot);
  if (o && n == 0) b6d_count(b, B6D_C_HDRONLY);
  return o;
}
void b6d_main_note(b6d_t *b, int frame, int slot, int sent, int nta, int ta, int pusch_s, int pusch_l)
{
  if (!b->on) return;
  pthread_mutex_lock(&b->mu);
  b6d_slot_t *r = b6d_find(b, frame, slot);
  if (r && r->own) {
    r->main = sent ? B6D_MAIN_SENT : B6D_MAIN_NOTSENT;
    r->nta = nta, r->ta = ta, r->pusch_s = pusch_s, r->pusch_l = pusch_l;
  }
  pthread_mutex_unlock(&b->mu);
}
int b6d_main_get(b6d_t *b, int frame, int slot, int *nta, int *ta, int *pusch_s, int *pusch_l)
{
  int m = B6D_MAIN_UNKNOWN;
  *pusch_l = 0;
  if (!b->on) return m;
  pthread_mutex_lock(&b->mu);
  const b6d_slot_t *r = b6d_find(b, frame, slot);
  if (r && r->own && r->main != B6D_MAIN_UNKNOWN) {
    m = r->main;
    *nta = r->nta, *ta = r->ta, *pusch_s = r->pusch_s, *pusch_l = r->pusch_l;
  }
  pthread_mutex_unlock(&b->mu);
  return m;
}
int64_t b6d_slot_ts(b6d_t *b, int frame, int slot)
{
  if (!b->on) return -1;
  pthread_mutex_lock(&b->mu);
  const b6d_slot_t *r = b6d_find(b, frame, slot);
  const int64_t ts = r ? r->ts : -1;
  pthread_mutex_unlock(&b->mu);
  return ts;
}
int b6d_pass_take(b6d_t *b, int frame_rx, int slot_rx, int *frame_s, int *slot_s)
{
  if (!b->on) return 0;
  const int wrap = 1024 * b->spf;
  const int a = (b6d_abs(b, frame_rx, slot_rx) + b->k1_min) % wrap;
  int t = 0;
  pthread_mutex_lock(&b->mu);
  b6d_slot_t *r = b6d_at(b, a);
  if (r->abs1 == a + 1 && r->own && !r->passed) {
    r->passed = 1;
    t = 1;
  }
  pthread_mutex_unlock(&b->mu);
  if (!t) return 0;
  *frame_s = a / b->spf, *slot_s = a % b->spf;
  b6d_count(b, B6D_C_PASS);
  return 1;
}
static const int b6d_p_cnt[] = {[B6D_P_SENT] = B6D_C_UCI_SENT, [B6D_P_NONE] = B6D_C_PASS_NONE, [B6D_P_MULTI] = B6D_C_PASS_MULTI,
                                [B6D_P_LOST] = B6D_C_UCI_LOST, [B6D_P_NOMAIN] = B6D_C_UCI_NOMAIN,
                                [B6D_P_PREMAIN_LATE] = B6D_C_UCI_PREMAIN_LATE, [B6D_P_LATE_HOST] = B6D_C_UCI_LATE_HOST,
                                [B6D_P_FMT] = B6D_C_UCI_FMT, [B6D_P_SENDFAIL] = B6D_C_UCI_SENDFAIL};
int b6d_pass_run(b6d_t *b, const b6d_io_t *io, int frame_rx, int slot_rx, int *fs_o, int *ss_o)
{
  int fs, ss;
  if (!b6d_pass_take(b, frame_rx, slot_rx, &fs, &ss)) return B6D_P_NOTHING;
  if (fs_o) *fs_o = fs;
  if (ss_o) *ss_o = ss;
  const int64_t ts = b6d_slot_ts(b, fs, ss);
  int lead = 0;
  if (ts >= 0 && io->lead_us && io->lead_us(io->ctx, ts, &lead)) b6d_hist_add(&b->h[B6D_H_START], lead);
  b6d_pass_res_t r = {.ifm_ns = -1};
  io->pucch_pass(io->ctx, fs, ss, &r); /* OAI's PUCCH scheduler, under OAI's if_mutex (marks the slot decided there) */
  if (r.ifm_ns >= 0) b6d_hist_add(&b->h[B6D_H_IFM], (int)(r.ifm_ns / 1000));
  if (r.other) b6d_count(b, B6D_C_PASS_OTHER);
  int nta = 0, ta = 0, ps = 0, pl = 0, margin = 0, lk = 0, out = B6D_P_NOTHING;
  const int ms = b6d_main_get(b, fs, ss, &nta, &ta, &ps, &pl);
  if (r.np == 0) out = B6D_P_NONE;
  else if (r.np > 1) out = B6D_P_MULTI;
  else {
    b6d_count(b, B6D_C_PASS_PUCCH);
    if (!io->fack_on(io->ctx)) out = B6D_P_LOST;
    else if (ms == B6D_MAIN_NOTSENT) out = B6D_P_NOMAIN;
  }
  if (out == B6D_P_NOTHING) {
    if (ms == B6D_MAIN_UNKNOWN) { /* the slot's P10 has not run yet: the UE's TA now (what P10 will use), the PUSCH in ul_config */
      b6d_count(b, B6D_C_UCI_PREMAIN);
      io->ta_now(io->ctx, &nta, &ta);
      ps = r.pusch_s, pl = r.pusch_l;
    }
    if (pl > 0 && r.s_b < ps + pl && r.s_b + r.l_b > ps)
      b6d_count(b, B6D_C_UCI_OVL); /* OAI's rule without uci_OnPUSCH: the PUCCH goes anyway (as the F-ACK host's P10) */
    if (ts >= 0 && io->lead_us && (lk = io->lead_us(io->ctx, ts, &lead))) {
      /* t_b = air(S_b) - bind_lead; the stamp ts is the slot's first sample on air (TA included), air(S_b) = ts + sym(S_b) */
      margin = lead + (int)(fkh_sym_start(r.s_b) / 122.88) - __atomic_load_n(&b->bind_lead_us, __ATOMIC_RELAXED) -
               __atomic_load_n(&b->d_uci_us, __ATOMIC_RELAXED);
      if (ms == B6D_MAIN_UNKNOWN && lead < __atomic_load_n(&b->guard_us, __ATOMIC_RELAXED))
        out = B6D_P_PREMAIN_LATE; /* P10 will refuse the main job (late guard): no UCI entry without a main job */
      else if (margin < 0)
        out = B6D_P_LATE_HOST;    /* the board would refuse it (t_b - d_uci passed): DTX either way, counted here */
    }
  }
  if (out != B6D_P_NOTHING) {
    io->release(io->ctx, fs, ss); /* the occasion is released: none of its binds can go out */
    b6d_count(b, b6d_p_cnt[out]);
    return out;
  }
  if (io->uci_build(io->ctx, fs, ss, nta, ta)) {
    b6d_count(b, B6D_C_UCI_FMT);
    return B6D_P_FMT;
  }
  const int64_t t0 = io->now_ns ? io->now_ns(io->ctx) : 0;
  const int ok = io->uci_send(io->ctx);
  if (io->now_ns) b6d_hist_add(&b->h[B6D_H_SEND], (int)((io->now_ns(io->ctx) - t0) / 1000));
  if (!ok) {
    b6d_count(b, B6D_C_UCI_SENDFAIL);
    return B6D_P_SENDFAIL;
  }
  b6d_count(b, B6D_C_UCI_SENT);
  if (lk) {
    b6d_hist_add(&b->h[B6D_H_MARGIN], margin);
    if (margin < 100) b6d_count(b, B6D_C_UCI_TIGHT);
    int m = __atomic_load_n(&b->lead_min_us, __ATOMIC_RELAXED);
    while (margin < m && !__atomic_compare_exchange_n(&b->lead_min_us, &m, margin, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED))
      ;
  }
  return B6D_P_SENT;
}
void b6d_pass_decided(b6d_t *b, int frame, int slot)
{
  if (!b->on) return;
  pthread_mutex_lock(&b->mu);
  b6d_slot_t *r = b6d_find(b, frame, slot);
  if (r) r->decided = 1;
  pthread_mutex_unlock(&b->mu);
}
int b6d_msg4_late(b6d_t *b, int ul_frame, int ul_slot)
{
  if (!b->on) return 0;
  pthread_mutex_lock(&b->mu);
  const b6d_slot_t *r = b6d_find(b, ul_frame, ul_slot);
  const int late = r && r->decided;
  pthread_mutex_unlock(&b->mu);
  if (late) b6d_count(b, B6D_C_MSG4_LATE);
  return late;
}
int b6d_dci(b6d_t *b, int cw, int pid, int k1, int ul_frame, int ul_slot)
{
  if (!b->on) return 0;
  if (cw >= 0 && cw < 2 && pid >= 0 && pid < 32) b->k1[cw][pid] = (uint8_t)(k1 < 0 ? 0 : k1 > 255 ? 255 : k1);
  if (!b6d_short(b, k1)) return 0;
  b6d_count(b, B6D_C_SHORT_DCI);
  if (b6d_owned(b, ul_frame, ul_slot)) return 0;
  b6d_count(b, B6D_C_SHORT_UNOWNED);
  return 1;
}
void b6d_sw_claim(b6d_t *b, int cw, int pid)
{
  if (!b->on) return;
  const int k = cw >= 0 && cw < 2 && pid >= 0 && pid < 32 ? b->k1[cw][pid] : 0;
  b6d_count(b, b6d_short(b, k) ? B6D_C_SWSHORT : B6D_C_SWLONG);
}
int b6d_force(b6d_t *b, int in_force, int64_t now_us)
{
  if (!b->on) return 0;
  if (in_force) {
    if (!b->in_now) {
      b->in_now = 1, b->ever_in = 1, b->acted = 0;
      b6d_count(b, B6D_C_FACK_IN);
    }
    b->out_since_us = -1;
    return 0;
  }
  if (b->in_now) {
    b->in_now = 0;
    b6d_count(b, B6D_C_FACK_OUT);
  }
  if (b->out_since_us < 0) b->out_since_us = now_us;
  const int64_t ms = (now_us - b->out_since_us) / 1000;
  if (ms > b->out_max_ms) b->out_max_ms = (int)(ms > INT_MAX ? INT_MAX : ms);
  if (b->loss_ms > 0 && ms >= b->loss_ms && !b->acted) {
    b->acted = 1;
    b6d_count(b, B6D_C_LOSS_ACT);
    return 1;
  }
  return 0;
}
int b6d_text(const b6d_t *b, char *out, int n)
{
  static const char *nm[B6D_C_N] = {"tok_own", "tok_oai", "main_skip", "main_run", "pass", "pass_pucch", "pass_none", "pass_multi",
                                    "pass_other", "uci_sent", "uci_sendfail", "uci_fmt", "uci_lost", "uci_nomain", "uci_premain",
                                    "uci_ovl", "hdronly", "noinc", "phyjoin", "swshort", "msg4_late", "uci_tight", "phyjoin_err",
                                    "swlong", "short_dci", "short_unowned", "uci_late_host", "uci_premain_late", "main_norec",
                                    "fack_in", "fack_out", "loss_act"};
  static const char *hn[B6D_NH] = {"start", "ifm", "send", "margin"};
  int k = snprintf(out, n, " b6d=%d b6d_build=%d b6d_k1min=%d b6d_k2min=%d b6d_bind_lead_us=%d b6d_d_uci_us=%d b6d_guard_us=%d"
                   " b6d_margin_min_us=%d b6d_fack_now=%d b6d_out_max_ms=%d b6d_loss_ms=%d", b->on, b->build, b->k1_min, b->k2_min,
                   b->bind_lead_us, b->d_uci_us, b->guard_us, b->lead_min_us == INT32_MAX ? -99999 : b->lead_min_us, b->in_now,
                   b->out_max_ms, b->loss_ms);
  for (int i = 0; i < B6D_C_N && k < n; i++)
    k += snprintf(out + k, n - k, " b6d_%s=%u", nm[i], __atomic_load_n(&b->c[i], __ATOMIC_RELAXED));
  for (int i = 0; i < B6D_NH && k < n; i++) /* n / min / p0.1 / p1 / p50 / p99 / p99.9 / max (us) */
    k += snprintf(out + k, n - k, " b6d_h_%s=%u/%d/%d/%d/%d/%d/%d/%d", hn[i], b->h[i].tot, b6d_hist_q(&b->h[i], 0),
                  b6d_hist_q(&b->h[i], 0.001), b6d_hist_q(&b->h[i], 0.01), b6d_hist_q(&b->h[i], 0.5), b6d_hist_q(&b->h[i], 0.99),
                  b6d_hist_q(&b->h[i], 0.999), b6d_hist_q(&b->h[i], 1));
  return k < n ? k : n;
}
