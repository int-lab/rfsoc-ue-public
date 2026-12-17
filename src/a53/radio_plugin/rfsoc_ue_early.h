/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_early.h: Plugin part for the early slot start (a slot is handed to OAI before its last sample).
 */
/* The early slot start. Included at the END of rfsoc_ue_lib.c, after rfsoc_ue_fab.h (sees rfsoc_t,
 * g_r, g_fab, plog, opts_*, board_now, host_samps, re_idx, re_reg_write, ue_fab_tp_reg).
 *
 * In plain words.
 *  - Ticks. Every SLOT_TICK the record thread receives (fab_packet) goes into a 40-entry table indexed
 *    (sfn & 1) * 20 + slot; an entry is used only with its own sfn and the current epoch. The table is cleared and the
 *    lock dropped on resync, on a tick flagged "first slot after ALIGN" (b1), on every TICKLEAD write and on a tick that
 *    does not fit the ticks before it (c_T steps of one slot, one host SLIP step allowed at its frame). Lock = a b1 tick
 *    since the last resync, then 20 ticks that fit (10 ms).
 *  - Clock. Board time is the plugin's own clock model (board_now(): the host clock calibrated on the freshest STATUS
 *    / RX arrivals). It is VALID only while the model runs (clk_valid and not in board_now's 5-ms fallback to the
 *    last rx_head); a board deadline is turned into wall time through the model's inverse.
 *  - The early decision (ue_fab_tp_e_decide, called by the glue in UE_thread before the read): a slot is early only with EARLY on, no
 *    SSB / PRS / neighbour-cell task (OAI's own decisions, passed in), the plugin in the RE-only state (RE_ST_S2) with this slot hinted, a valid
 *    clock, tick lock, and not slot 0 after a late SLIP write.
 *  - The early read (inside rfsoc_read's RE-only branch): an early slot waits for tick(n) until D_tick = T - TL + 250 us (wall
 *    backstop W_max 750 us). Host already past D_tick at entry (a stall, a slow iteration): tick(n)
 *    in the table with c_T == T(n) -> catch-up read (early, at once, tick_host_late, no event); tick missing although
 *    the host is late by less than the table's span (19 ms) -> tick_lost (event); late by more -> tick_host_late (no
 *    event); another c_T -> tick_mismatch (event).
 *  - Waits (RE-only read, CORESET wait ue_fab_p13e, DL-actor wait ue_fab_p13d): one reentrant function. It ends when the symbols are complete,
 *    at its board deadline, or at its wall backstop (now + min(D - board_now, W_max) + 200 us on CLOCK_MONOTONIC: a stopped board
 *    clock - 10G drop, daemon restart - cannot hang OAI's loop), and it sleeps until the EARLIEST of a
 *    signal, the clock-model wall time of its bound, its backstop and a 200-us re-check (it ends at its bound, not one poll later). A
 *    wall expiry counts <wait>_wall_tmo + clock_stall and is an EARLY watchdog event.
 *  - EARLY watchdog: K = 4 events (lost / mismatch / clock) in 1 s -> the glue switches EARLY off at the next boundary.
 *  - Every number is a run-time setting; the RE-only read's backstop can be switched back to the old 1-s guard with
 *    re_s2_backstop=0 (the escape hatch stays).
 *  - Backends: "device" (production: the RE ring of rfsoc_ue_re.h and board_now()) and "ext".
 *
 * The unit tests and the chain simulation use "ext". */
#include "rfsoc_ue_early_abi.h"

#define EW_HB_US 10
#define EW_HLO_US (-20000)
#define EW_HN 4000
typedef struct {
  uint64_t n[EW_HN + 2], cnt;
  int64_t min, max;
} ew_hist_t;
typedef struct {
  int valid, sfn, slot;
  uint32_t epoch, flags;
  int64_t cT, krx;
} ew_tk_t;
typedef struct {
  int sfn;
  uint32_t mask, epoch;
} ew_re_t;
/* per slot index: the early decision and the read's class (UE_thread writes; the glue / DL actors read) */
typedef struct {
  _Atomic int key;        /* (sfn + 1) << 8 | epoch & 0xff, 0 = none */
  _Atomic int dec;        /* 1 = early */
  _Atomic int cls, why;   /* EW_CLS_*, EW_WHY_* */
  _Atomic int64_t T;      /* the host's own T(n), board samples */
  _Atomic int chk;        /* symbol-0 window check: 0 none, 1 pending, 2 done */
  _Atomic int rechk;      /* read early: its RE completeness still to be counted */
} ew_slot_t;

typedef struct {
  /* settings (options e_*, read once at the first use) */
  int d_tick_us, cs_pad_us, wall_pad_us, clk_stale_us, w_tick_us, lock_n, hl_use_tick, hl_span_us, wd_k, wd_win_us;
  int s2_settle_us; /* events within this long after the RE-only state began are not watchdog events (0 = off) */
  uint64_t ev_settle; /* events seen in the settle (counted, not in ew_cnt_t: that struct is the glue's ABI) */
  int s2_backstop, s2_guard_us, re_timeout_ext_us;
  int dil;      /* time dilation (ext backend only; 1 in production) */
  _Atomic int inited;
  int ext;
  double fsh;   /* board samples per HOST second (r->fs; ext: 122.88e6 / D) */
  double fsb;   /* board samples per BOARD second (122.88e6 / 61.44e6) */
  int slot_len_ext;
  int tl;       /* TICKLEAD in samples, as P13 computes with it */
  int tl_want;  /* the value the glue asked for (re-written after START) */
  pthread_mutex_t mu;
  pthread_cond_t cv;
  _Atomic int waiting, waiting_re; /* tick waits / RE waits (the RX thread wakes only the latter) */
  uint32_t epoch;
  ew_tk_t tab[40];
  ew_slot_t sl[40];
  /* lock */
  int aligned, locked, lock_cnt, have_prev, prev_abs;
  int64_t prev_cT;
  /* host SLIP known to the fit check (one pending) and the slot-0 rule */
  int slip_abs0, slip_d, slip_on, slip0_block_abs;
  /* ext backend: clock from the RE marks, RE completeness table */
  int clk_have;
  int64_t off_cur, off_prev, off_win_t0, last_mark_ns, last_emit_b;
  ew_re_t re[40];
  /* watchdog */
  int64_t ev_t[64];
  int ev_n;
  ew_cnt_t k;
  ew_hist_t h[EW_NH];
  int ev_k[64];      /* the kind of each event in ev_t */
  int64_t prev_krx;  /* arrival of the last stored tick */
  int lock_wait_n;   /* consecutive slots decided "no lock" with EARLY on */
} ew_t;
static ew_t g_ew = {.mu = PTHREAD_MUTEX_INITIALIZER};

static int64_t ew_mono_ns(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

static void ew_init(void)
{
  ew_t *e = &g_ew;
  if (atomic_load(&e->inited))
    return;
  pthread_mutex_lock(&e->mu);
  if (!atomic_load(&e->inited)) {
    opt_t o[] = {
        {"e_d_tick_us", 'i', &e->d_tick_us, 0, NULL, 250},     /* D_tick = T - TL + this */
        {"e_cs_pad_us", 'i', &e->cs_pad_us, 0, NULL, 300},     /* D_cs = T + (l_last + 1) * 35.68 + this */
        {"e_wall_pad_us", 'i', &e->wall_pad_us, 0, NULL, 200}, /* backstop pad */
        {"e_clk_stale_us", 'i', &e->clk_stale_us, 0, NULL, 5000}, /* ext backend: clock invalid this long after a mark */
        {"e_w_tick_us", 'i', &e->w_tick_us, 0, NULL, 750},     /* W_max of the tick wait */
        {"e_lock_n", 'i', &e->lock_n, 0, NULL, 20},
        {"e_hl_use_tick", 'i', &e->hl_use_tick, 0, NULL, 1},   /* catch-up read */
        {"e_hl_span_us", 'i', &e->hl_span_us, 0, NULL, 19000}, /* tick table span - one slot */
        {"e_wd_k", 'i', &e->wd_k, 0, NULL, 4},
        {"e_wd_win_us", 'i', &e->wd_win_us, 0, NULL, 1000000},
        {"e_s2_settle_us", 'i', &e->s2_settle_us, 0, NULL, 0},  /* 0 = off */
        {"re_s2_backstop", 'i', &e->s2_backstop, 0, NULL, 1},  /* 0 = the old 1-s guard of the RE-only read */
        {"e_s2_guard_us", 'i', &e->s2_guard_us, 0, NULL, 1000000},
        {"e_re_timeout_us", 'i', &e->re_timeout_ext_us, 0, NULL, 2000}, /* ext backend only (device: re_timeout_us) */
    };
    const int n = sizeof o / sizeof o[0];
    opts_defaults(NULL, o, n);
    opts_from_env(o, n);
    opts_from_oai(o, n);
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&e->cv, &a);
    e->dil = 1;
    e->slip0_block_abs = -1;
    if (g_r) {
      e->fsh = g_r->fs;
      e->fsb = g_r->fs;
    } else {
      e->fsh = e->fsb = 122.88e6;
      e->slot_len_ext = 61440;
    }
    atomic_store(&e->inited, 1);
  }
  pthread_mutex_unlock(&e->mu);
}

/* ------------------------------------------------------------------ units */
static int ew_dev(const ew_t *e) { return !e->ext && g_r; }
static int64_t ew_bus2s(const ew_t *e, double us) { return (int64_t)(us * e->fsb * 1e-6); }        /* board us -> samples */
static int64_t ew_s2bus(const ew_t *e, int64_t s) { return (int64_t)((double)s * 1e6 / e->fsb); } /* samples -> board us */
static int64_t ew_s2hns(const ew_t *e, int64_t s) { return (int64_t)((double)s * 1e9 / e->fsh); } /* samples -> host ns */
static int64_t ew_bus2hns(const ew_t *e, int64_t us) { return us * 1000 * e->dil; }               /* board us -> host ns */
static int ew_slot_len(const ew_t *e) { return ew_dev(e) ? g_r->re.slot_len : e->slot_len_ext; }
static int ew_re_timeout_us(const ew_t *e) { return ew_dev(e) ? g_r->re.timeout_us : e->re_timeout_ext_us; }

/* ------------------------------------------------------------------ clock (device: the plugin's model; ext: marks) */
static int ew_clk_ok(const ew_t *e, int64_t now)
{
  if (ew_dev(e)) {
    rfsoc_t *r = g_r;
    if (!r->clk_model || !atomic_load(&r->clk_valid))
      return 0;
    const int64_t head = atomic_load_explicit(&r->rx_head, memory_order_acquire);
    const int64_t m = host_samps(r, (uint64_t)now) + atomic_load(&r->clk_off);
    return m <= head || m - head < (int64_t)(5e-3 * r->fs); /* board_now()'s own rule: beyond 5 ms it freezes at rx_head */
  }
  return e->clk_have && now - e->last_mark_ns <= ew_bus2hns(e, e->clk_stale_us);
}
static int64_t ew_off_ext(const ew_t *e) { return e->off_cur < e->off_prev ? e->off_cur : e->off_prev; }
/* board time at host time `now` (samples); it stands still when the model is not valid (device: board_now's fallback) */
static int64_t ew_board_at(const ew_t *e, int64_t now)
{
  if (ew_dev(e)) {
    rfsoc_t *r = g_r;
    const int64_t d = (int64_t)(r->rx_delay_us * 1e-6 * r->fs);
    if (ew_clk_ok(e, now)) {
      const int64_t m = host_samps(r, (uint64_t)now) + atomic_load(&r->clk_off), head = atomic_load(&r->rx_head);
      return (m > head ? m : head) + d;
    }
    return atomic_load(&r->rx_head) + d;
  }
  if (!e->clk_have)
    return 0;
  if (!ew_clk_ok(e, now))
    return e->last_emit_b;
  return (int64_t)((double)(now - ew_off_ext(e)) * e->fsh * 1e-9);
}
/* board sample -> host CLOCK_MONOTONIC ns through the model; INT64_MAX without a valid model (only the backstop and the
   re-check can end a wait then) */
static int64_t ew_b2ns(const ew_t *e, int64_t b, int64_t now)
{
  if (!ew_clk_ok(e, now))
    return INT64_MAX;
  if (ew_dev(e)) {
    rfsoc_t *r = g_r;
    const int64_t d = (int64_t)(r->rx_delay_us * 1e-6 * r->fs);
    return (int64_t)r->clk_t0 + (int64_t)((double)(b - d - atomic_load(&r->clk_off)) * 1e9 / r->fs);
  }
  return ew_off_ext(e) + (int64_t)((double)b * 1e9 / e->fsh);
}

/* ------------------------------------------------------------------ RE completeness (bit l = symbol l complete) */
static uint32_t ew_re_mask(const ew_t *e, int sfn, int slot)
{
  if (slot < 0 || slot >= 20)
    return 0;
  sfn &= 1023;
  if (ew_dev(e)) {
    re_t *q = &g_r->re;
    const int sidx = (sfn & 1) * 20 + slot;
    /* an entry older than c6_age_frames frames is absent (the ring is keyed by SFN only: a non-mask slot's entry would be
      a "valid hit" again 10.24 s later); the slot_done fast path checks symbol 0's stamp first */
    if (atomic_load(&q->slot_done[sidx]) == ((((uint64_t)sfn + 1) << 8) | 14) && c6_fresh(g_r, q->meta[re_idx(sfn, slot, 0)].ts))
      return 0x3FFF;
    uint32_t m = 0;
    for (int l = 0; l < 14; l++) {
      const int ix = re_idx(sfn, slot, l);
      const uint32_t st = atomic_load(&q->meta[ix].st);
      if ((st & ~0xffu) == (uint32_t)(sfn + 1) << 8 && (st & 3) == 3 && c6_fresh(g_r, q->meta[ix].ts))
        m |= 1u << l;
    }
    return m;
  }
  const ew_re_t *x = &e->re[(sfn & 1) * 20 + slot];
  return x->epoch == e->epoch + 1 && x->sfn == sfn ? x->mask : 0;
}

/* ------------------------------------------------------------------ histograms, events (caller holds mu) */
static void ew_h_add(ew_hist_t *h, int64_t v)
{
  const int64_t b = v - EW_HLO_US;
  const int i = b < 0 ? 0 : (b >= (int64_t)EW_HN * EW_HB_US ? EW_HN + 1 : 1 + (int)(b / EW_HB_US));
  h->n[i]++;
  if (!h->cnt || v < h->min) h->min = v;
  if (!h->cnt || v > h->max) h->max = v;
  h->cnt++;
}
static int64_t ew_h_q(const ew_hist_t *h, double q)
{
  if (!h->cnt) return -1;
  uint64_t want = (uint64_t)(q * h->cnt + 0.999999), acc = 0;
  if (want < 1) want = 1;
  for (int i = 0; i < EW_HN + 2; i++) {
    acc += h->n[i];
    if (acc >= want) {
      if (i == 0) return h->min;
      if (i == EW_HN + 1) return h->max;
      const int64_t up = EW_HLO_US + (int64_t)i * EW_HB_US;
      return up > h->max ? h->max : up;
    }
  }
  return h->max;
}
static void ew_ev_l(ew_t *e, int ev, int64_t now)
{
  e->k.ev[ev]++;
  /* the first e_s2_settle_us after the RE-only state began carry the backlog of the shadow phase: its late ticks are counted
    (k.ev, why) but are not watchdog events; the slot itself falls back to the RE-only read */
  if (e->s2_settle_us > 0 && ew_dev(e) && g_r->re.state == RE_ST_S2) {
    const int64_t t0 = atomic_load(&g_re_s2_t0_ns);
    if (t0 && now - t0 < (int64_t)e->s2_settle_us * 1000) {
      e->ev_settle++;
      return;
    }
  }
  if (e->ev_n < 64) {
    e->ev_k[e->ev_n] = ev;
    e->ev_t[e->ev_n++] = now;
  } else {
    memmove(e->ev_t, e->ev_t + 1, 63 * sizeof(int64_t));
    memmove(e->ev_k, e->ev_k + 1, 63 * sizeof(int));
    e->ev_t[63] = now;
    e->ev_k[63] = ev;
  }
}
static void ew_tab_clear_l(ew_t *e)
{
  memset(e->tab, 0, sizeof e->tab);
  e->k.tick_clear++;
}
static void ew_lock_drop_l(ew_t *e)
{
  e->locked = 0;
  e->lock_cnt = 0;
  e->have_prev = 0;
}
static const ew_tk_t *ew_tick_get_l(const ew_t *e, int sfn, int slot)
{
  const ew_tk_t *t = &e->tab[(sfn & 1) * 20 + slot];
  if (!t->valid || t->epoch != e->epoch)
    return NULL;
  if (t->sfn != (sfn & 1023))
    return NULL;
  if (t->slot != slot)
    return NULL;
  return t;
}
static void ew_kick_l(ew_t *e) { pthread_cond_broadcast(&e->cv); }

/* ------------------------------------------------------------------ inputs */
/* one SLOT_TICK payload (16 u32, ue_u9msg.h: 0-1 c_T, 2-3 c_emit, 4 sfn | slot << 10, 5 flags b0 slip b1 first after
   ALIGN) received at krx (CLOCK_MONOTONIC ns); called by the record thread (fab_packet) */
static void ew_tick_in(const uint32_t w[16], int64_t krx)
{
  ew_t *e = &g_ew;
  ew_init();
  const int64_t cT = (int64_t)((uint64_t)w[0] | (uint64_t)w[1] << 32);
  const int sfn = w[4] & 0x3FF, slot = (w[4] >> 10) & 31;
  const uint32_t fl = w[5];
  pthread_mutex_lock(&e->mu);
  if (slot >= 20) {
    e->k.tick_bad++;
    pthread_mutex_unlock(&e->mu);
    return;
  }
  const int abs = sfn * 20 + slot;
  e->k.tick_rx++;
  const int64_t bk = ew_board_at(e, krx);
  if (ew_clk_ok(e, krx)) {
    ew_h_add(&e->h[EW_H_TICK_ARR], ew_s2bus(e, bk - (cT - e->tl)));
    if (bk > cT - e->tl + ew_bus2s(e, e->d_tick_us))
      e->k.tick_late++;
  }
  if (fl & 2) { /* first slot after an ALIGN (session start or re-ALIGN): a new grid */
    if (e->aligned)
      e->k.lock_lost_align++;
    ew_tab_clear_l(e);
    ew_lock_drop_l(e);
    e->aligned = 1;
  }
  /* if it is lost the grid is still known to the device: the plugin's own grid is on (state ON / RE-only) and this tick lies
    at or after its ALIGN counter -> aligned (old-grid ticks lie before it) */
  if (!e->aligned && ew_dev(e) && g_r->re.state >= RE_ST_ON && g_r->re.align_c && cT >= g_r->re.align_c) {
    e->aligned = 1;
    e->k.align_nob1++;
  }
  if (e->have_prev && krx - e->prev_krx > ew_bus2hns(e, 100000)) {
    e->k.lock_lost_gap++;
    ew_tab_clear_l(e);
    ew_lock_drop_l(e);
  }
  int store = 1;
  if (e->have_prev) {
    const int dabs = (abs - e->prev_abs + 20480) % 20480;
    if (dabs == 0) {
      e->k.tick_dup++;
      store = 0;
    } else if (dabs > 10240) {
      e->k.tick_old++;
      store = 0;
    } else {
      const int64_t diff = cT - (e->prev_cT + (int64_t)dabs * ew_slot_len(e));
      int fit = diff == 0;
      if (!fit && e->slip_on && diff == e->slip_d) {
        /* the host's own SLIP: allowed once, between a tick before the slip's frame start and one at or after it */
        const int d0 = (e->slip_abs0 - e->prev_abs + 20480) % 20480;
        if (d0 <= dabs) {
          fit = 1;
          e->slip_on = 0;
        }
      }
      if (!fit) {
        e->k.lock_lost_fit++;
        ew_tab_clear_l(e);
        ew_lock_drop_l(e);
      }
    }
  }
  if (store) {
    if (e->aligned) {
      e->lock_cnt++;
      if (!e->locked && e->lock_cnt >= e->lock_n) {
        e->locked = 1;
        e->k.tick_relock++;
      }
    }
    e->have_prev = 1;
    e->prev_abs = abs;
    e->prev_cT = cT;
    e->prev_krx = krx;
    e->tab[(sfn & 1) * 20 + slot] = (ew_tk_t){.valid = 1, .sfn = sfn, .slot = slot, .epoch = e->epoch, .flags = fl, .cT = cT, .krx = krx};
  }
  ew_kick_l(e);
  const int tl_again = (fl & 2) && e->tl_want > 0;
  pthread_mutex_unlock(&e->mu);
  /* the lock count starts again */
  if (tl_again && g_fab)
    ue_fab_tp_ticklead(e->tl_want);
}

/* device: the RX thread after an RE_DL batch (wakes the RE waits; only when somebody waits) */
static void ew_rx_kick(void)
{
  ew_t *e = &g_ew;
  if (!atomic_load(&e->waiting_re))
    return;
  pthread_mutex_lock(&e->mu);
  ew_kick_l(e);
  pthread_mutex_unlock(&e->mu);
}

/* a record packet arrived (record thread): its delta_rx against its own board stamp (low 32 bits: the recmux stamp
  may wrap at 2^32, fine for |delta| < 17 s) */
static void ew_rec_drx(uint64_t bts, int64_t krx)
{
  ew_t *e = &g_ew;
  if (!atomic_load(&e->inited) || !ew_clk_ok(e, krx))
    return;
  const int64_t bk = ew_board_at(e, krx);
  const int32_t d = (int32_t)((uint32_t)bk - (uint32_t)bts);
  pthread_mutex_lock(&e->mu);
  ew_h_add(&e->h[EW_H_DCI_DRX], ew_s2bus(e, d));
  pthread_mutex_unlock(&e->mu);
}

/* ------------------------------------------------------------------ hygiene */
static void ew_resync_l(ew_t *e)
{
  e->epoch++;
  ew_tab_clear_l(e);
  ew_lock_drop_l(e);
  e->aligned = 0; /* the plugin leaves the RE-only state; the new ALIGN's first tick (b1) starts the lock count again */
  e->slip_on = 0;
  e->slip0_block_abs = -1;
  memset(e->re, 0, sizeof e->re);
  ew_kick_l(e);
}
static void ew_resync(void)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  ew_resync_l(e);
  pthread_mutex_unlock(&e->mu);
}
/* a TICKLEAD register write (any writer): lose or duplicate one tick at the write, never an event */
static void ew_ticklead_written(void)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  e->k.tl_writes++;
  ew_tab_clear_l(e);
  ew_lock_drop_l(e);
  ew_kick_l(e);
  pthread_mutex_unlock(&e->mu);
}
/* the host wrote REG_SLIP: d (board samples, = -OAI's shift) for frame `target`; tick(target, 0) already in the
   table -> that slot 0 is not early (its c_T lacks d) */
static void ew_slip_written(int target, int d)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  target &= 1023;
  e->slip_abs0 = target * 20;
  e->slip_d = d;
  e->slip_on = d != 0;
  e->k.slips++;
  if (ew_tick_get_l(e, target, 0))
    e->slip0_block_abs = e->slip_abs0;
  pthread_mutex_unlock(&e->mu);
}
/* after the device's START (RX stream up): START clears ue_refork's lead (ue_refork.cpp:126-129): write it again */
static void ew_start(rfsoc_t *r)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  if (!e->ext)
    e->fsh = e->fsb = r->fs;
  pthread_mutex_unlock(&e->mu);
  if (e->tl_want > 0) {
    re_reg_write(r, P2_REG_TICKLEAD, (uint64_t)e->tl_want, 0);
    ew_ticklead_written();
    plog("early: TICKLEAD %d samples written again after START\n", e->tl_want);
  }
}

/* ------------------------------------------------------------------ waits */
static int64_t ew_wall_end_l(const ew_t *e, int64_t now, int64_t Db, int wmax_us)
{
  int64_t span = Db - ew_board_at(e, now);
  const int64_t cap = ew_bus2s(e, wmax_us);
  if (span > cap) span = cap;
  if (span < 0) span = 0;
  return now + ew_s2hns(e, span) + ew_bus2hns(e, e->wall_pad_us);
}
/* sleep on the condvar until the earliest of: a signal, `until` (the wall backstop), the clock-model wall time of the
   board deadline Db, and 200 board us (a re-check: the board clock moves without a signal). Caller holds mu. */
static void ew_nap_l(ew_t *e, int64_t until, int64_t Db)
{
  const int64_t now = ew_mono_ns();
  int64_t t = now + ew_bus2hns(e, 200);
  if (until < t) t = until;
  if (Db >= 0) {
    const int64_t tb = ew_b2ns(e, Db + 2, now); /* +2 samples: board_now() is past Db when the sleep ends */
    if (tb < t) t = tb;
  }
  if (t <= now) {
    if (until <= now) return;
    t = now + 20000; /* the bound's time is here but board_now() rounds below it: re-check in 20 us */
  }
  struct timespec ts = {.tv_sec = t / 1000000000, .tv_nsec = t % 1000000000};
  pthread_cond_timedwait(&e->cv, &e->mu, &ts);
}
/* a wait's wall backstop fired: a clock stall (counted, EARLY watchdog event) only if the clock model is not valid
  now; with a running clock it was the backstop's own cap */
static void ew_wall_l(ew_t *e)
{
  const int64_t now = ew_mono_ns();
  if (ew_clk_ok(e, now)) {
    e->k.wall_tmo_clkok++;
    return;
  }
  e->k.clock_stall++;
  ew_ev_l(e, EW_EV_CLOCK, now);
}
static void ew_wmax_note_l(ew_t *e, int64_t t0)
{
  const int64_t w = (ew_mono_ns() - t0) / 1000;
  if (w > e->k.wait_max_us) e->k.wait_max_us = w;
}
/* wait until symbols `need` of (sfn, slot) are complete; 1 complete, 0 board deadline Db, -1 wall end */
static int ew_re_wait_l(ew_t *e, int sfn, int slot, uint32_t need, int64_t Db, int64_t wend)
{
  atomic_fetch_add(&e->waiting_re, 1);
  int rc;
  for (;;) {
    if ((ew_re_mask(e, sfn, slot) & need) == need) { rc = 1; break; }
    const int64_t now = ew_mono_ns();
    if (ew_board_at(e, now) > Db) { rc = 0; break; }
    if (now >= wend) { rc = -1; break; }
    ew_nap_l(e, wend, Db);
  }
  atomic_fetch_sub(&e->waiting_re, 1);
  return rc;
}
static void ew_slot_set(ew_t *e, int sfn, int slot, int cls, int why, int64_t T)
{
  ew_slot_t *s = &e->sl[((sfn & 1) * 20 + slot) % 40];
  atomic_store(&s->cls, cls);
  atomic_store(&s->why, why);
  atomic_store(&s->T, T);
  atomic_store(&s->key, (int)(((sfn & 1023) + 1) << 8 | (e->epoch & 0xff)));
}

/* the RE-only read's wait (device: rfsoc_ue_re.h re_wait_slot; ext: the chain sim): until slot n's REs are complete or
   T + slot + re_timeout; wall backstop slot + re_timeout + 200 us or the old 1-s guard (re_s2_backstop 0).
   1 complete, 0 board time-out, -1 wall time-out */
static int ew_s2_wait(int sfn, int slot, int64_t hT)
{
  ew_t *e = &g_ew;
  ew_init();
  const int64_t t0 = ew_mono_ns();
  pthread_mutex_lock(&e->mu);
  const int rt = ew_re_timeout_us(e);
  const int64_t Db = hT + ew_slot_len(e) + ew_bus2s(e, rt);
  /* W_max = slot + re_timeout from T(n) on; it also holds when the board clock stands still */
  int64_t lead = ew_clk_ok(e, t0) ? hT - ew_board_at(e, t0) : 0;
  if (lead < 0) lead = 0;
  if (lead > ew_slot_len(e) + e->tl) lead = ew_slot_len(e) + e->tl;
  const int64_t wend = e->s2_backstop ? ew_wall_end_l(e, t0, Db, (int)ew_s2bus(e, ew_slot_len(e) + lead) + rt)
                                      : t0 + ew_bus2hns(e, e->s2_guard_us);
  const int sidx = ((sfn & 1) * 20 + slot) % 40; /* an SSB slot under RFSOC_UE_V10_SSBPART: symbols 0..L only */
  const int part = g_v10_ssbpart >= 0 && atomic_load(&g_v10_ssb_key[sidx]) == (sfn & 1023) + 1;
  const int r = ew_re_wait_l(e, sfn, slot, part ? (2u << g_v10_ssbpart) - 1 : 0x3FFF, Db, wend);
  atomic_store(&g_v10_part_key[sidx], part && r == 1 ? (sfn & 1023) + 1 : 0);
  if (part) {
    atomic_fetch_add(&g_v10_part_reads, 1);
    if (r != 1) atomic_fetch_add(&g_v10_part_tmo, 1);
  }
  e->k.s2_reads++;
  e->k.s2_slots++;
  if (r == 0) e->k.s2_timeout++;
  if (r < 0) {
    e->k.s2_wall_tmo++;
    ew_wall_l(e);
  }
  const int64_t tn = ew_mono_ns();
  if (ew_clk_ok(e, tn))
    ew_h_add(&e->h[EW_H_READ_S2], ew_s2bus(e, ew_board_at(e, tn) - hT));
  const int64_t w = (tn - t0) / 1000;
  if (w > e->k.s2_wait_max_us) e->k.s2_wait_max_us = w;
  ew_slot_set(e, sfn, slot, EW_CLS_S2, -1, hT);
  pthread_mutex_unlock(&e->mu);
  return r;
}

/* the early read of slot (sfn, slot) whose own T(n) is hT; EW_CLS_EARLY / EW_CLS_CATCHUP (no wait for REs) or
   EW_CLS_S2 (the caller then does the RE-only read); *why as in the header */
static int ew_read_early(int sfn, int slot, int64_t hT, int *why)
{
  ew_t *e = &g_ew;
  ew_init();
  const int64_t t0 = ew_mono_ns();
  pthread_mutex_lock(&e->mu);
  const int64_t Db = hT - e->tl + ew_bus2s(e, e->d_tick_us);
  int w = -1, cls = EW_CLS_S2;
  if (ew_board_at(e, t0) > Db) {
    /* the host itself is late at the read (a stall, a slow iteration): never a wait */
    const ew_tk_t *t = ew_tick_get_l(e, sfn, slot);
    if (t && t->cT == hT && e->hl_use_tick) {
      cls = EW_CLS_CATCHUP; /* the tick is in: catch up, no event */
      w = EW_WHY_HOSTLATE;
      e->k.tick_host_late++;
    } else
    if (t && t->cT != hT) {
      w = EW_WHY_MISMATCH;
      e->k.tick_mismatch++;
      ew_ev_l(e, EW_EV_MISMATCH, t0);
    } else if (!t && ew_board_at(e, t0) - Db < ew_bus2s(e, e->hl_span_us)) {
      w = EW_WHY_LOST; /* the tick should be in the table (sent long ago, its entry not yet reused) */
      e->k.tick_lost++;
      ew_ev_l(e, EW_EV_LOST, t0);
    } else {
      w = EW_WHY_HOSTLATE; /* entry reused (or the catch-up switched off): the table cannot tell, no event */
      e->k.tick_host_late++;
    }
  }
  if (w < 0) {
    const int64_t wend = ew_wall_end_l(e, t0, Db, e->w_tick_us);
    atomic_fetch_add(&e->waiting, 1);
    for (;;) {
      const ew_tk_t *t = ew_tick_get_l(e, sfn, slot);
      if (t) {
        if (t->cT == hT)
          cls = EW_CLS_EARLY;
        else {
          w = EW_WHY_MISMATCH;
          e->k.tick_mismatch++;
          ew_ev_l(e, EW_EV_MISMATCH, ew_mono_ns());
        }
        break;
      }
      const int64_t now = ew_mono_ns();
      if (ew_board_at(e, now) > Db) {
        w = EW_WHY_LOST;
        e->k.tick_lost++;
        ew_ev_l(e, EW_EV_LOST, now);
        break;
      }
      if (now >= wend) {
        w = EW_WHY_WALL;
        e->k.tick_wall_tmo++;
        ew_wall_l(e);
        break;
      }
      ew_nap_l(e, wend, Db);
    }
    atomic_fetch_sub(&e->waiting, 1);
  }
  if (cls != EW_CLS_S2) {
    e->k.early_slots++;
    atomic_store(&e->sl[(sfn & 1) * 20 + slot].rechk, 1);
    const int64_t tn = ew_mono_ns();
    if (ew_clk_ok(e, tn))
      ew_h_add(&e->h[cls == EW_CLS_CATCHUP ? EW_H_READ_HL : EW_H_READ_T], ew_s2bus(e, ew_board_at(e, tn) - hT));
    ew_slot_set(e, sfn, slot, cls, w, hT);
  } else if (w >= 0)
    e->k.why[w]++;
  ew_wmax_note_l(e, t0);
  pthread_mutex_unlock(&e->mu);
  if (why)
    *why = w;
  return cls;
}

/* CORESET wait / DL-actor wait: symbols 0 .. l_last (CORESET, D_cs = T + (l_last + 1) * 35.68 + cs_pad) or the whole slot (DL actor, T + slot +
   re_timeout) of a slot read early; 1 complete, 0 board time-out (zero-filled symbols follow), -1 wall time-out */
static int ew_wait_part(int sfn, int slot, int64_t hT, int l_last, int kind)
{
  ew_t *e = &g_ew;
  ew_init();
  const int64_t t0 = ew_mono_ns();
  pthread_mutex_lock(&e->mu);
  int64_t Db;
  int wmax;
  uint32_t need;
  if (kind == EW_K_CS) {
    if (l_last < 0) l_last = 0;
    if (l_last > 13) l_last = 13;
    Db = hT + ew_bus2s(e, (l_last + 1) * 35.68 + e->cs_pad_us);
    wmax = (int)((l_last + 1) * 35.68 + e->cs_pad_us + ew_s2bus(e, e->tl));
    need = (2u << l_last) - 1;
  } else {
    Db = hT + ew_slot_len(e) + ew_bus2s(e, ew_re_timeout_us(e));
    wmax = (int)(ew_s2bus(e, ew_slot_len(e) + e->tl) + ew_re_timeout_us(e));
    need = 0x3FFF;
  }
  const int64_t wend = ew_wall_end_l(e, t0, Db, wmax);
  const int r = ew_re_wait_l(e, sfn, slot, need, Db, wend);
  if (kind == EW_K_CS) {
    e->k.cs_waits++;
    if (r == 0) e->k.cs_timeout++;
    if (r < 0) { e->k.cs_wall_tmo++; ew_wall_l(e); }
    ew_h_add(&e->h[EW_H_CS_WAIT], (ew_mono_ns() - t0) / 1000 / e->dil);
  } else {
    e->k.dlact_waits++;
    if (r == 0) e->k.dlact_timeout++;
    if (r < 0) { e->k.dlact_wall_tmo++; ew_wall_l(e); }
    ew_h_add(&e->h[EW_H_DLACT_WAIT], (ew_mono_ns() - t0) / 1000 / e->dil);
  }
  ew_wmax_note_l(e, t0);
  pthread_mutex_unlock(&e->mu);
  return r;
}

/* re_get of symbol > L of an SSB slot read partially: wait for that symbol (1 complete, 0 board time-out, -1 wall) */
static int v10_wait_sym(int sfn, int slot, int symbol)
{
  ew_t *e = &g_ew;
  ew_init();
  const int64_t hT = atomic_load(&e->sl[((sfn & 1) * 20 + slot) % 40].T);
  const int64_t t0 = ew_mono_ns();
  pthread_mutex_lock(&e->mu);
  const int rt = ew_re_timeout_us(e);
  const int64_t Db = hT + ew_slot_len(e) + ew_bus2s(e, rt);
  const int64_t wend = ew_wall_end_l(e, t0, Db, (int)ew_s2bus(e, ew_slot_len(e)) + rt);
  const int r = ew_re_wait_l(e, sfn, slot, 1u << symbol, Db, wend);
  pthread_mutex_unlock(&e->mu);
  const uint64_t w = (uint64_t)((ew_mono_ns() - t0) / 1000);
  atomic_fetch_add(&g_v10_get_waits, 1);
  if (r != 1) atomic_fetch_add(&g_v10_get_tmo, 1);
  if (w > atomic_load(&g_v10_get_wait_max_us)) atomic_store(&g_v10_get_wait_max_us, w);
  return r;
}

static int ew_decide(int sfn, int slot, int early_on, int ssb, int prs, int ncell, int *why)
{
  ew_t *e = &g_ew;
  ew_init();
  const int64_t now = ew_mono_ns();
  int w = -1;
  sfn &= 1023;
  pthread_mutex_lock(&e->mu);
  const int slip0 = slot == 0 && e->slip0_block_abs == sfn * 20; /* consumed at this slot whatever else decides it */
  if (slip0)
    e->slip0_block_abs = -1;
  atomic_store(&g_v10_ssb_key[(sfn & 1) * 20 + slot % 20], ssb ? sfn + 1 : 0);
  if (!early_on) w = EW_WHY_OFF;
  else if (ssb) w = EW_WHY_SSB;
  else if (prs) w = EW_WHY_PRS;
  else if (ncell) w = EW_WHY_NCELL;
  else if (ew_dev(e) && g_r->re.state != RE_ST_S2) w = EW_WHY_NOS2;
  else if (ew_dev(e) && (g_r->re.h_frame != sfn || g_r->re.h_slot != slot || !g_r->re.hint_pending)) w = EW_WHY_NOHINT;
  else if (!ew_clk_ok(e, now)) {
    w = EW_WHY_CLK;
    if (e->locked) { /* slots stay non-early until the clock model is valid AND the ticks relock */
      e->k.lock_lost_clk++;
      ew_lock_drop_l(e);
    }
  }
  else if (!e->locked) w = EW_WHY_LOCK;
  else if (slip0) {
    w = EW_WHY_SLIP0;
    e->k.tick_mismatch_slip++; /* no event */
  }
  if (w >= 0) e->k.why[w]++;
  int lock_log = 0;
  if (w == EW_WHY_LOCK) {
    if (++e->lock_wait_n == 200) {
      e->k.lock_wait_long++;
      lock_log = 1;
    }
  } else if (w < 0 || w == EW_WHY_OFF)
    e->lock_wait_n = 0;
  { /* a slot read early never waited for its REs: its completeness is counted here, passively, 6 slots (3 ms > slot +
       re_timeout) later, so an RE gap stays visible when no software consumer waited */
    const int ab = (sfn * 20 + slot + 20480 - 6) % 20480, ps = ab / 20, pl = ab % 20;
    ew_slot_t *o = &e->sl[(ps & 1) * 20 + pl];
    int one = 1;
    if (atomic_load(&o->key) >> 8 == ps + 1 && atomic_compare_exchange_strong(&o->rechk, &one, 0)) {
      e->k.re_checked_early++;
      /* only slots whose REs are expected count (a non-mask slot has none by design) */
      if (ew_re_mask(e, ps, pl) != 0x3FFF && c6_expect_T(ps, pl, atomic_load(&o->T)) == 1 && c6_recent(atomic_load(&o->T))) {
        e->k.re_incomplete_early++;
        c6_gap_note(ps, pl);
      }
    }
  }
  ew_slot_t *s = &e->sl[(sfn & 1) * 20 + (slot % 20)];
  atomic_store(&s->dec, w < 0);
  atomic_store(&s->cls, EW_CLS_NONE);
  atomic_store(&s->key, (int)((sfn + 1) << 8 | (e->epoch & 0xff)));
  atomic_store(&s->chk, 0);
  atomic_store(&s->rechk, 0);
  const uint64_t trx = e->k.tick_rx, tclr = e->k.tick_clear;
  const int al = e->aligned;
  pthread_mutex_unlock(&e->mu);
  if (lock_log)
    plog("early: WARNING EARLY is on but there is no tick lock for 100 ms (aligned %d, ticks %" PRIu64 ", table clears %" PRIu64
         "): every slot reads S2\n", al, trx, tclr);
  if (why) *why = w;
  return w < 0;
}

/* EARLY watchdog at the slot boundary: 1 = K events within the window -> EARLY off now (counted once per episode).
   With EARLY off the events are dropped (they mean nothing then). */
static int ew_boundary(int early_on, int64_t now)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  int k = 0, off = 0;
  if (!early_on)
    e->ev_n = 0;
  for (int i = 0; i < e->ev_n; i++)
    if (now - e->ev_t[i] <= ew_bus2hns(e, e->wd_win_us)) e->ev_t[k++] = e->ev_t[i];
  e->ev_n = k;
  if (early_on && k >= e->wd_k) {
    off = 1;
    e->k.auto_off++;
    e->k.auto_off_ev[e->ev_k[k - 1] % EW_NEV]++; /* the kind of the event that completed it */
    e->ev_n = 0;
  }
  pthread_mutex_unlock(&e->mu);
  return off;
}

/* ------------------------------------------------------------------ device integration */
/* rfsoc_read, RE-only state, a hinted slot: 1 = read early (no RE wait), 0 = the caller does the RE-only read */
static int ew_read_dev(rfsoc_t *r)
{
  ew_t *e = &g_ew;
  if (!atomic_load(&e->inited) || e->ext)
    return 0;
  re_t *q = &r->re;
  ew_slot_t *s = &e->sl[(q->h_frame & 1) * 20 + q->h_slot % 20];
  if (atomic_load(&s->key) >> 8 != (q->h_frame & 1023) + 1 || !atomic_load(&s->dec))
    return 0;
  int why = -1;
  const int cls = ew_read_early(q->h_frame, q->h_slot, q->h_slot_start, &why);
  if (cls == EW_CLS_S2)
    return 0;
  /* the FFT-window check of re_wait_slot, moved: symbol 0's window must sit at T + cp0 - backoff; checked here if symbol 0
     is in already (a catch-up read), else by the RX thread when it comes (ew_sym0) */
  atomic_store(&s->chk, 1);
  const int i0 = re_idx(q->h_frame, q->h_slot, 0);
  const uint32_t st = atomic_load(&q->meta[i0].st);
  if ((st & ~0xffu) == (uint32_t)((q->h_frame & 1023) + 1) << 8 && (st & 1)) {
    int one = 1;
    if (atomic_compare_exchange_strong(&s->chk, &one, 2)) {
      const int64_t exp = q->h_slot_start + q->cp0 - q->backoff;
      pthread_mutex_lock(&e->mu);
      e->k.sym0_checked++;
      pthread_mutex_unlock(&e->mu);
      if (q->meta[i0].ts != exp) {
        atomic_fetch_add(&q->slot_mismatch, 1);
        pthread_mutex_lock(&e->mu);
        e->k.slot_mismatch_early++;
        pthread_mutex_unlock(&e->mu);
      }
    }
  }
  return 1;
}
/* RX thread: symbol 0's upper packet (which carries the window time stamp) of (sfn, slot) arrived */
static void ew_sym0(rfsoc_t *r, int sfn, int slot, int64_t ts)
{
  ew_t *e = &g_ew;
  if (!atomic_load(&e->inited) || e->ext)
    return;
  ew_slot_t *s = &e->sl[(sfn & 1) * 20 + slot % 20];
  int one = 1;
  if (atomic_load(&s->key) >> 8 != (sfn & 1023) + 1 || !atomic_compare_exchange_strong(&s->chk, &one, 2))
    return;
  const int64_t exp = atomic_load(&s->T) + r->re.cp0 - r->re.backoff;
  pthread_mutex_lock(&e->mu);
  e->k.sym0_checked++;
  uint64_t nm = 0;
  if (ts != exp)
    nm = ++e->k.slot_mismatch_early;
  pthread_mutex_unlock(&e->mu);
  if (nm) { /* the log outside the lock */
    atomic_fetch_add(&r->re.slot_mismatch, 1);
    if (nm < 5)
      plog("early: ERROR slot %d.%d window at %" PRId64 ", expected %" PRId64 " (diff %" PRId64 ")\n", sfn, slot, ts, exp, ts - exp);
  }
}

/* ------------------------------------------------------------------ exports (glue, tests, chain sim) */
#define EW_API __attribute__((visibility("default")))
EW_API int ue_fab_tp_e_decide(int sfn, int slot, int early_on, int ssb, int prs, int ncell, int *why)
{
  return ew_decide(sfn, slot, early_on, ssb, prs, ncell, why);
}
/* the read class of slot (sfn, slot) after its read: EW_CLS_*; *T_b = the host's own T(n) (board samples), *T_us = its
   host CLOCK_MONOTONIC time through the clock model (0 = no valid model) */
EW_API int ue_fab_tp_e_slot(int sfn, int slot, int64_t *T_b, int64_t *T_us)
{
  ew_t *e = &g_ew;
  if (!atomic_load(&e->inited) || slot < 0 || slot >= 20)
    return EW_CLS_NONE;
  const ew_slot_t *s = &e->sl[(sfn & 1) * 20 + slot];
  if (atomic_load(&s->key) >> 8 != (sfn & 1023) + 1)
    return EW_CLS_NONE;
  const int c = atomic_load(&s->cls);
  const int64_t T = atomic_load(&s->T);
  if (T_b) *T_b = T;
  if (T_us) {
    pthread_mutex_lock(&e->mu);
    const int64_t ns = c == EW_CLS_NONE ? INT64_MAX : ew_b2ns(e, T, ew_mono_ns());
    pthread_mutex_unlock(&e->mu);
    *T_us = ns == INT64_MAX ? 0 : ns / 1000;
  }
  return c;
}
EW_API int ue_fab_tp_e_read_early(int sfn, int slot, int64_t hT, int *why) { return ew_read_early(sfn, slot, hT, why); }
EW_API int ue_fab_tp_e_read_s2(int sfn, int slot, int64_t hT) { return ew_s2_wait(sfn, slot, hT); }
/* CORESET wait: 1 complete, 0 board time-out, -1 wall time-out; T from the slot's read (ue_fab_tp_e_slot) */
EW_API int ue_fab_tp_e_wait_cs(int sfn, int slot, int l_last)
{
  int64_t T;
  if (ue_fab_tp_e_slot(sfn, slot, &T, NULL) < EW_CLS_EARLY)
    return 1; /* not an early slot: the RE-only read already waited */
  return ew_wait_part(sfn, slot, T, l_last, EW_K_CS);
}
EW_API int ue_fab_tp_e_wait_slot(int sfn, int slot)
{
  int64_t T;
  if (ue_fab_tp_e_slot(sfn, slot, &T, NULL) < EW_CLS_EARLY)
    return 1;
  return ew_wait_part(sfn, slot, T, 13, EW_K_DLACT);
}
/* the same with an explicit T (chain sim: its own slot bookkeeping) */
EW_API int ue_fab_tp_e_wait_cs_T(int sfn, int slot, int64_t hT, int l_last) { return ew_wait_part(sfn, slot, hT, l_last, EW_K_CS); }
EW_API int ue_fab_tp_e_wait_slot_T(int sfn, int slot, int64_t hT) { return ew_wait_part(sfn, slot, hT, 13, EW_K_DLACT); }
EW_API int ue_fab_tp_e_re_have(int sfn, int slot, int l_last)
{
  ew_t *e = &g_ew;
  ew_init();
  const uint32_t need = l_last >= 13 ? 0x3FFF : (2u << (l_last < 0 ? 0 : l_last)) - 1;
  pthread_mutex_lock(&e->mu);
  const int r = (ew_re_mask(e, sfn, slot) & need) == need;
  pthread_mutex_unlock(&e->mu);
  return r;
}
EW_API int ue_fab_tp_e_boundary(int early_on) { return ew_boundary(early_on, ew_mono_ns()); }
EW_API void ue_fab_tp_e_reset_wd(void)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  e->ev_n = 0;
  pthread_mutex_unlock(&e->mu);
}
/* TICKLEAD for EARLY: us -> samples at the RUNNING rate (never a 122.88 number at 61.44), written to the board and
   kept for the re-write after START; 0 = lead off. Returns the samples written, -1 = refused (no transport / device). */
EW_API int ue_fab_tp_e_set_tl_us(int us)
{
  ew_t *e = &g_ew;
  ew_init();
  if (us < 0 || us >= 500)
    return -1;
  const int s = (int)((int64_t)us * (int64_t)e->fsb / 1000000);
  int rc;
  if (g_fab)
    rc = ue_fab_tp_ticklead(s); /* in order with the jobs; also the hygiene (ue_fab_tp_ticklead -> ew_ticklead_written) */
  else if (g_r) {
    re_reg_write(g_r, P2_REG_TICKLEAD, (uint64_t)s, 0);
    ew_ticklead_written();
    rc = 0;
  } else
    rc = -1;
  if (rc)
    return -1;
  pthread_mutex_lock(&e->mu);
  e->tl = s;
  e->tl_want = s;
  pthread_mutex_unlock(&e->mu);
  return s;
}
EW_API int ue_fab_tp_e_tl(void) { return g_ew.tl; }
EW_API void ue_fab_tp_e_resync(void) { ew_resync(); }
/* the chain sim's host SLIP (device: re_slip calls ew_slip_written itself) */
EW_API void ue_fab_tp_e_slip(int target_frame, int d) { ew_slip_written(target_frame, d); }
EW_API int ue_fab_tp_e_locked(void)
{
  ew_init();
  pthread_mutex_lock(&g_ew.mu);
  const int l = g_ew.locked;
  pthread_mutex_unlock(&g_ew.mu);
  return l;
}
EW_API int ue_fab_tp_e_clk_valid(void)
{
  ew_init();
  pthread_mutex_lock(&g_ew.mu);
  const int v = ew_clk_ok(&g_ew, ew_mono_ns());
  pthread_mutex_unlock(&g_ew.mu);
  return v;
}
EW_API int64_t ue_fab_tp_e_board_at(int64_t mono_ns)
{
  ew_init();
  pthread_mutex_lock(&g_ew.mu);
  const int64_t b = ew_board_at(&g_ew, mono_ns);
  pthread_mutex_unlock(&g_ew.mu);
  return b;
}
EW_API int64_t ue_fab_tp_e_b2host_us(int64_t b)
{
  ew_init();
  pthread_mutex_lock(&g_ew.mu);
  const int64_t ns = ew_b2ns(&g_ew, b, ew_mono_ns());
  pthread_mutex_unlock(&g_ew.mu);
  return ns == INT64_MAX ? 0 : ns / 1000;
}
EW_API int ue_fab_tp_e_tick_have(int sfn, int slot, int64_t *cT)
{
  ew_init();
  if (slot < 0 || slot >= 20) return 0;
  pthread_mutex_lock(&g_ew.mu);
  const ew_tk_t *t = ew_tick_get_l(&g_ew, sfn, slot);
  if (t && cT) *cT = t->cT;
  pthread_mutex_unlock(&g_ew.mu);
  return t != NULL;
}
EW_API void ue_fab_tp_e_hist(int which, int64_t v)
{
  if (which < 0 || which >= EW_NH) return;
  ew_init();
  pthread_mutex_lock(&g_ew.mu);
  ew_h_add(&g_ew.h[which], v);
  pthread_mutex_unlock(&g_ew.mu);
}
EW_API int64_t ue_fab_tp_e_hist_q(int which, double q)
{
  if (which < 0 || which >= EW_NH) return -1;
  pthread_mutex_lock(&g_ew.mu);
  const int64_t r = ew_h_q(&g_ew.h[which], q);
  pthread_mutex_unlock(&g_ew.mu);
  return r;
}
EW_API uint64_t ue_fab_tp_e_hist_n(int which) { return which >= 0 && which < EW_NH ? g_ew.h[which].cnt : 0; }
EW_API int64_t ue_fab_tp_e_hist_min(int which) { return which >= 0 && which < EW_NH && g_ew.h[which].cnt ? g_ew.h[which].min : -1; }
EW_API int64_t ue_fab_tp_e_hist_max(int which) { return which >= 0 && which < EW_NH && g_ew.h[which].cnt ? g_ew.h[which].max : -1; }
EW_API void ue_fab_tp_e_counters(ew_cnt_t *o)
{
  ew_init();
  pthread_mutex_lock(&g_ew.mu);
  *o = g_ew.k;
  pthread_mutex_unlock(&g_ew.mu);
}
static const char *EW_WN[EW_NWHY] = {"off", "ssb", "prs", "clk", "lock", "slip0", "host_late", "lost", "mismatch", "wall", "ncell", "nos2", "nohint"};
EW_API const char *ue_fab_tp_e_why_name(int w) { return w >= 0 && w < EW_NWHY ? EW_WN[w] : "?"; }
/* one "key=value" text (the glue's STATS / END line; the chain sim's "C5SIM c5" line uses the same keys) */
EW_API int ue_fab_tp_e_summary(char *out, int n)
{
  ew_cnt_t k;
  ue_fab_tp_e_counters(&k);
  int m = snprintf(out, n,
                   "tick_rx=%lu tick_late=%lu tick_dup=%lu tick_old=%lu relock=%lu clear=%lu lost_fit=%lu lost_align=%lu tl_writes=%lu"
                   " tl=%d locked=%d early=%lu s2=%lu tick_lost=%lu tick_host_late=%lu tick_mismatch=%lu tick_mismatch_slip=%lu"
                   " tick_wall_tmo=%lu clock_stall=%lu s2_timeout=%lu s2_wall_tmo=%lu cs_waits=%lu cs_timeout=%lu cs_wall_tmo=%lu"
                   " dlact_waits=%lu dlact_timeout=%lu dlact_wall_tmo=%lu ev=%lu/%lu/%lu auto_off_early=%lu slot_mismatch_early=%lu"
                   " sym0_checked=%lu slips=%lu re_checked_early=%lu re_incomplete_early=%lu align_nob1=%lu lost_gap=%lu lost_clk=%lu"
                   " wall_tmo_clkok=%lu lock_wait_long=%lu auto_off_ev=%lu/%lu/%lu s2_wait_max_us=%ld wait_max_us=%ld s2_backstop=%d ev_settle=%lu s2_settle_us=%d why=",
                   (unsigned long)k.tick_rx, (unsigned long)k.tick_late, (unsigned long)k.tick_dup, (unsigned long)k.tick_old,
                   (unsigned long)k.tick_relock, (unsigned long)k.tick_clear, (unsigned long)k.lock_lost_fit, (unsigned long)k.lock_lost_align,
                   (unsigned long)k.tl_writes, g_ew.tl, g_ew.locked, (unsigned long)k.early_slots, (unsigned long)k.s2_slots,
                   (unsigned long)k.tick_lost, (unsigned long)k.tick_host_late, (unsigned long)k.tick_mismatch,
                   (unsigned long)k.tick_mismatch_slip, (unsigned long)k.tick_wall_tmo, (unsigned long)k.clock_stall,
                   (unsigned long)k.s2_timeout, (unsigned long)k.s2_wall_tmo, (unsigned long)k.cs_waits, (unsigned long)k.cs_timeout,
                   (unsigned long)k.cs_wall_tmo, (unsigned long)k.dlact_waits, (unsigned long)k.dlact_timeout,
                   (unsigned long)k.dlact_wall_tmo, (unsigned long)k.ev[0], (unsigned long)k.ev[1], (unsigned long)k.ev[2],
                   (unsigned long)k.auto_off, (unsigned long)k.slot_mismatch_early, (unsigned long)k.sym0_checked,
                   (unsigned long)k.slips, (unsigned long)k.re_checked_early, (unsigned long)k.re_incomplete_early,
                   (unsigned long)k.align_nob1, (unsigned long)k.lock_lost_gap, (unsigned long)k.lock_lost_clk,
                   (unsigned long)k.wall_tmo_clkok, (unsigned long)k.lock_wait_long, (unsigned long)k.auto_off_ev[0],
                   (unsigned long)k.auto_off_ev[1], (unsigned long)k.auto_off_ev[2], (long)k.s2_wait_max_us, (long)k.wait_max_us, g_ew.s2_backstop,
                   (unsigned long)g_ew.ev_settle, g_ew.s2_settle_us);
  for (int i = 0; i < EW_NWHY && m < n; i++)
    m += snprintf(out + m, n - m, "%s%s:%lu", i ? "," : "", EW_WN[i], (unsigned long)k.why[i]);
  static const char *hn[EW_NH] = {"read_T", "read_s2_T", "tick_arr", "cs_wait", "dlact_wait", "iter_end_T", "pdcch_send_T", "read_hl_T",
                                  "dci_drx", "sw_pdcch", "dlq", "rar_hold", "ta_lag", "ta_lag_e"};
  for (int i = 0; i < EW_NH && m < n; i++)
    if (g_ew.h[i].cnt)
      m += snprintf(out + m, n - m, " eh_%s=%ld/%ld/%ld/%ld(n%lu)", hn[i], (long)ue_fab_tp_e_hist_q(i, .5), (long)ue_fab_tp_e_hist_q(i, .99),
                    (long)ue_fab_tp_e_hist_q(i, .999), (long)ue_fab_tp_e_hist_max(i), (unsigned long)g_ew.h[i].cnt);
  return m < n ? m : n - 1;
}
/* a run-time setting by name (tests / the chain sim; the plugin options e_* set the same at start). 0 = set */
EW_API int ue_fab_tp_e_set(const char *name, int v)
{
  ew_t *e = &g_ew;
  ew_init();
  struct { const char *n; int *p; } t[] = {
      {"e_d_tick_us", &e->d_tick_us}, {"e_cs_pad_us", &e->cs_pad_us}, {"e_wall_pad_us", &e->wall_pad_us},
      {"e_clk_stale_us", &e->clk_stale_us}, {"e_w_tick_us", &e->w_tick_us}, {"e_lock_n", &e->lock_n},
      {"e_hl_use_tick", &e->hl_use_tick}, {"e_hl_span_us", &e->hl_span_us}, {"e_wd_k", &e->wd_k}, {"e_wd_win_us", &e->wd_win_us},
      {"re_s2_backstop", &e->s2_backstop}, {"e_s2_guard_us", &e->s2_guard_us}, {"e_re_timeout_us", &e->re_timeout_ext_us},
      {"e_s2_settle_us", &e->s2_settle_us}, {"tl", &e->tl}};
  for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++)
    if (!strcmp(t[i].n, name)) {
      pthread_mutex_lock(&e->mu);
      *t[i].p = v;
      pthread_mutex_unlock(&e->mu);
      return 0;
    }
  return -1;
}
/* ext backend (tests / chain sim only, refused with a device): board time from RE marks, fs at 61.44 or 122.88, time
   dilation D (every board time constant x D in host time) */
EW_API int ue_fab_tp_e_ext(int fs61, int dil)
{
  ew_t *e = &g_ew;
  ew_init();
  if (g_r)
    return -1;
  pthread_mutex_lock(&e->mu);
  e->ext = 1;
  e->dil = dil < 1 ? 1 : dil;
  e->fsb = fs61 ? 61.44e6 : 122.88e6;
  e->fsh = e->fsb / e->dil;
  e->slot_len_ext = fs61 ? 30720 : 61440;
  pthread_mutex_unlock(&e->mu);
  return 0;
}
/* ext: RE completeness of (sfn, slot) (bit l = symbol l, cumulative) and the board counter b_emit when the mark left
  the board, received at krx (host CLOCK_MONOTONIC ns). Clock: the smallest arrival - emission offset over the
  current and the previous 1-s window; held after e_clk_stale_us without a mark. */
EW_API void ue_fab_tp_e_ext_re(int sfn, int slot, uint32_t m, int64_t b_emit, int64_t krx)
{
  ew_t *e = &g_ew;
  if (!e->ext || slot < 0 || slot >= 20) return;
  pthread_mutex_lock(&e->mu);
  const int64_t off = krx - (int64_t)((double)b_emit * 1e9 / e->fsh);
  if (!e->clk_have) { e->off_cur = e->off_prev = off; e->off_win_t0 = krx; e->clk_have = 1; }
  if (krx - e->off_win_t0 > ew_bus2hns(e, 1000000)) { e->off_prev = e->off_cur; e->off_cur = off; e->off_win_t0 = krx; }
  if (off < e->off_cur) e->off_cur = off;
  e->last_mark_ns = krx;
  e->last_emit_b = b_emit;
  ew_re_t *x = &e->re[(sfn & 1) * 20 + slot];
  sfn &= 1023;
  if (x->sfn != sfn || x->epoch != e->epoch + 1) { x->sfn = sfn; x->mask = 0; x->epoch = e->epoch + 1; }
  x->mask |= m;
  e->k.re_marks++;
  ew_kick_l(e);
  pthread_mutex_unlock(&e->mu);
}
/* the record being delivered: its board stamp (UQ1 header ts), valid inside the rx callback (the DCI delta_rx) */
EW_API uint64_t ue_fab_tp_rx_bts(void) { return g_fab ? atomic_load(&g_fab->cur_bts) : 0; }
