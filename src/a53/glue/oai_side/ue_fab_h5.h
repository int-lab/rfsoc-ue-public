/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_h5.h: F-PUSCH host side: cheaper staging passes in OAI's MAC step, and their timers.
 */
#ifndef UE_FAB_H5_H
#define UE_FAB_H5_H
#include "fph_h5.h"
static int g_h5_sw, g_h5_cap;
enum { H5_LOCK, H5_REC, H5_IN, H5_DRV, H5_TAIL, H5_PULL, H5_STAT, H5_SEND, H5_NK };
typedef struct { atomic_ullong n, t; atomic_uint max; } h5_t_t; /* written under g_fp_mu only; read by the STATS line without it */
static h5_t_t g_h5t[H5_NK];
static atomic_ullong g_h5_pass, g_h5_cpu_n, g_h5_cpu_w, g_h5_cpu_c;
static uint64_t g_h5_last, g_h5_t0, g_h5_c0; /* under g_fp_mu */
static int g_h5_smp;
static double g_h5_tus = 1000.0; /* timer ticks per us */
static inline uint64_t h5_now(void)
{
#if defined(__aarch64__)
  uint64_t v;
  __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v));
  return v;
#else
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
#endif
}
static uint64_t h5_cpu_ns(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}
static void h5_add(int k, uint64_t dt)
{
  h5_t_t *h = &g_h5t[k];
  atomic_store_explicit(&h->n, atomic_load_explicit(&h->n, memory_order_relaxed) + 1, memory_order_relaxed);
  atomic_store_explicit(&h->t, atomic_load_explicit(&h->t, memory_order_relaxed) + dt, memory_order_relaxed);
  if (dt > atomic_load_explicit(&h->max, memory_order_relaxed))
    atomic_store_explicit(&h->max, dt > UINT_MAX ? UINT_MAX : (unsigned)dt, memory_order_relaxed);
}
static void h5_mark(int k) /* the time since the last mark belongs to part k */
{
  const uint64_t t = h5_now();
  h5_add(k, t - g_h5_last);
  g_h5_last = t;
}
/* H5 entered g_fp_mu; t = read before the lock */
static uint64_t g_h5_in; /* H5's entry, before the lock */
static unsigned g_h5_pass_us; /* the last pass, its wait for g_fp_mu included (the MAC thread, like the flush at the end of P10) */
static void h5_begin(uint64_t t)
{
  g_h5_in = t;
  g_h5_last = g_h5_t0 = t;
  h5_mark(H5_LOCK);
  g_h5_smp = atomic_load_explicit(&g_h5_pass, memory_order_relaxed) % 16 == 0;
  if (g_h5_smp)
    g_h5_c0 = h5_cpu_ns(), g_h5_t0 = h5_now();
}
static void h5_end(void)
{
  h5_mark(H5_TAIL);
  g_h5_pass_us = (unsigned)((double)(g_h5_last - g_h5_in) / g_h5_tus);
  atomic_store_explicit(&g_h5_pass, atomic_load_explicit(&g_h5_pass, memory_order_relaxed) + 1, memory_order_relaxed);
  if (g_h5_smp) {
    atomic_fetch_add_explicit(&g_h5_cpu_w, (unsigned long long)((double)(h5_now() - g_h5_t0) / g_h5_tus * 1000.0), memory_order_relaxed);
    atomic_fetch_add_explicit(&g_h5_cpu_c, h5_cpu_ns() - g_h5_c0, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_h5_cpu_n, 1, memory_order_relaxed);
  }
}
/* ---- switch 2: the messages of one pass wait here until P10 of the slot has ended. Filled under g_fp_mu + g_h5q_mu, sent under g_h5q_mu, in order */
#define H5Q_N 16
static struct { u9w_t w[1100]; int n; int64_t t; } g_h5q[H5Q_N];
static int g_h5q_n;    /* under g_h5q_mu */
static int g_h5_inpass; /* H5's driver runs (g_fp_mu): only its messages may wait - P10 of the same slot follows on the same thread */
static pthread_mutex_t g_h5q_mu = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint g_h5q_msgs, g_h5q_fl, g_h5q_max, g_h5q_err, g_h5q_full;
static atomic_ullong g_h5fl_us;
static atomic_uint g_h5fl_max;
static void h5_fl_add(unsigned us) /* the sending belongs to the pass that made the messages: c1_h5us' sum, its longest and its 'over' counts */
{
  const unsigned p = g_h5_pass_us, s = p + us;
  static const unsigned th[3] = {100, 250, 500};
  atomic_fetch_add_explicit(&g_h5fl_us, us, memory_order_relaxed);
  if (us > atomic_load_explicit(&g_h5fl_max, memory_order_relaxed))
    atomic_store_explicit(&g_h5fl_max, us, memory_order_relaxed);
  atomic_fetch_add_explicit(&g_c1_h5.us, us, memory_order_relaxed);
  if (s > atomic_load_explicit(&g_c1_h5.max, memory_order_relaxed))
    atomic_store_explicit(&g_c1_h5.max, s, memory_order_relaxed);
  for (int i = 0; i < 3; i++)
    if (p <= th[i] && s > th[i])
      atomic_fetch_add_explicit(&g_c1_h5.over[i], 1, memory_order_relaxed);
  g_h5_pass_us = s; /* (a second flush of the same pass adds to it) */
}
static int h5_tx(u9w_t *st, int n)
{
  ue_fab_job_t j;
  memset(&j, 0, sizeof j);
  u9w_init(&j.w, st, 1100);
  j.w.n = n;
  j.stage = 128 /* P2_FAB_STG: UQ1 0x1E */, j.lane_bits = 64;
  aue_job(&j);
  return g_tp.send(&g_tp, &j) != 0 ? -1 : 0;
}
static void h5_flush_(int after) /* after = 1: at the end of P10, outside H5's own timer */
{
  if (!(g_h5_sw & 2))
    return;
  pthread_mutex_lock(&g_h5q_mu);
  if (g_h5q_n) {
    const int64_t t0 = now_us();
    const unsigned w = (unsigned)(now_us() - g_h5q[0].t);
    if (w > atomic_load_explicit(&g_h5q_max, memory_order_relaxed))
      atomic_store_explicit(&g_h5q_max, w, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_h5q_fl, 1, memory_order_relaxed);
    for (int i = 0; i < g_h5q_n; i++)
      if (h5_tx(g_h5q[i].w, g_h5q[i].n)) /* as a lost frame: the board reports the gap and the driver resends */
        atomic_fetch_add_explicit(&g_h5q_err, 1, memory_order_relaxed);
    g_h5q_n = 0;
    if (after)
      h5_fl_add((unsigned)(now_us() - t0)); /* under g_h5q_mu: one writer */
  }
  pthread_mutex_unlock(&g_h5q_mu);
}
static void h5_flush(void) { h5_flush_(0); }
/* ---- switch 8: the pass after P10. All of it under OAI's MAC lock (mac->if_mutex): the list, the run mark */
#define H5P_N 8
static struct { void *mac; int frame, slot; } g_h5p[H5P_N];
static _Atomic int g_h5p_n;
static int g_h5p_run;
static atomic_uint g_h5p_cnt, g_h5p_max, g_h5p_old;
static atomic_ullong g_h5p_us;
static void h5_run_late(void) /* the MAC lock is held: the waiting passes, oldest first */
{
  g_h5p_run = 1;
  for (int i = 0; i < atomic_load(&g_h5p_n); i++)
    ue_fab_fp_stage(g_h5p[i].mac, g_h5p[i].frame, g_h5p[i].slot);
  atomic_store(&g_h5p_n, 0), g_h5p_run = 0;
}
/* H5's first question (the MAC lock is held): 1 = this pass runs after P10. Only while armed and nothing is changing: going live, arm, disarm, epochs, RA keep
   their place in the slot */
static int h5_later(void *mac, int frame, int slot)
{
  if (!(g_h5_sw & 8) || g_h5p_run)
    return 0;
  const int n = atomic_load(&g_h5p_n);
  if (g_fph.arm.st != FPA_ARMED || g_fph.arm.dis_v || n >= H5P_N) {
    if (n)
      h5_run_late();
    return 0;
  }
  g_h5p[n].mac = mac, g_h5p[n].frame = frame, g_h5p[n].slot = slot;
  atomic_store(&g_h5p_n, n + 1);
  return 1;
}
static void h5_p10_end(const char *x)
{
  (void)x;
  if ((g_h5_sw & 8) && atomic_load(&g_h5p_n)) { /* (both UL threads come here; the list is read again under the lock) */
    NR_UE_MAC_INST_t *mac = g_h5p[0].mac; /* one MAC per process */
    const int64_t t = now_us();
    pthread_mutex_lock(&mac->if_mutex);
    const unsigned w = (unsigned)(now_us() - t);
    const int n = atomic_load(&g_h5p_n);
    atomic_fetch_add_explicit(&g_h5p_us, w, memory_order_relaxed);
    if (w > atomic_load_explicit(&g_h5p_max, memory_order_relaxed))
      atomic_store_explicit(&g_h5p_max, w, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_h5p_cnt, n, memory_order_relaxed);
    if (n > 1)
      atomic_fetch_add_explicit(&g_h5p_old, n - 1, memory_order_relaxed);
    h5_run_late();
    pthread_mutex_unlock(&mac->if_mutex);
  }
  h5_flush_(1);
}
/* fp_io_send asks (g_fp_mu held): 1 = the message waits for the end of P10, 0 = send it now (what waited has been sent) */
static int h5_defer(const uint64_t *w, int n)
{
  if (!(g_h5_sw & 2))
    return 0;
  if (!g_h5_inpass || g_fph.arm.st != FPA_ARMED || g_fph.arm.dis_v || (FP_H1_CTL(w[1]) & 1)) {
    h5_flush();
    return 0;
  }
  pthread_mutex_lock(&g_h5q_mu);
  const int full = g_h5q_n >= H5Q_N;
  if (!full) {
    u9w_t *st = g_h5q[g_h5q_n].w;
    for (int i = 0; i < n; i++)
      st[i].w = w[i], st[i].last = i == n - 1;
    g_h5q[g_h5q_n].n = n, g_h5q[g_h5q_n].t = now_us();
    g_h5q_n++;
  }
  pthread_mutex_unlock(&g_h5q_mu);
  if (full) {
    atomic_fetch_add(&g_h5q_full, 1);
    h5_flush();
    return 0;
  }
  atomic_fetch_add_explicit(&g_h5q_msgs, 1, memory_order_relaxed);
  return 1;
}
static void h5_init(void)
{
  const char *e = getenv("UE_FAB_FP_H5");
  g_h5_sw = e ? atoi(e) : 0;
  if (g_h5_sw < 0 || g_h5_sw > 31)
    g_h5_sw = 0;
  e = getenv("UE_FAB_FP_H5_CAP");
  g_h5_cap = e ? atoi(e) : 0;
  if (g_h5_cap < 50 || g_h5_cap > 400)
    g_h5_cap = 0;
  fph_set_h5(g_h5_sw & 1, g_h5_cap);
  fph_set_h5_fit(g_h5_sw >> 2 & 1);
#if defined(__aarch64__)
  uint64_t f;
  __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
  g_h5_tus = f ? (double)f / 1e6 : 100.0;
#endif
  LOG_I(PHY, "[h5] UE_FAB_FP_H5=%d: one message per pass %s, messages leave after P10 (outside the MAC lock) %s, PDUs cut at the TBs' ends %s, the pass runs after P10 %s, TX grid cleared only when OAI builds the slot %s; UE_FAB_FP_H5_CAP=%d\n",
        g_h5_sw, g_h5_sw & 1 ? "ON" : "off", g_h5_sw & 2 ? "ON" : "off", g_h5_sw & 4 ? "ON" : "off", g_h5_sw & 8 ? "ON" : "off", g_h5_sw & 16 ? "ON" : "off", g_h5_cap);
}
int ue_fab_txgrid_lazy(void) { return g_h5_sw >> 4 & 1; }
static unsigned long long h5_us(int k) { return (unsigned long long)((double)atomic_load(&g_h5t[k].t) / g_h5_tus); }
static unsigned h5_mx(int k) { return (unsigned)((double)atomic_load(&g_h5t[k].max) / g_h5_tus); }
static int h5_stats(char *b, int n)
{
  const fph_h5_t *c = fph_h5_n();
  long rlc = 0; /* read without the lock, as every number of this line */
  for (int i = 0; i < FP_MAX_LC; i++)
    rlc += g_fph.sh.lc_base[i] > 0 ? g_fph.sh.lc_base[i] : 0;
  return snprintf(b, (size_t)n, " h5=%d/%d h5us=%llu/%llu/%llu/%llu/%llu/%llu h5in=%llu/%llu/%llu/%llu/%llu/%llu h5max=%u/%u/%u/%u/%u/%u h5cpu=%llu/%llu/%llu "
                  "h5q=%u/%u/%u/%u/%u h5fl=%llu/%u h5back=%u/%ld h5core=%u/%u/%u/%u h5late=%u/%llu/%u/%u", g_h5_sw, g_h5_cap, atomic_load(&g_h5_pass), h5_us(H5_LOCK), h5_us(H5_REC), h5_us(H5_IN), h5_us(H5_DRV),
                  h5_us(H5_TAIL), atomic_load(&g_h5t[H5_PULL].n), h5_us(H5_PULL), atomic_load(&g_h5t[H5_STAT].n), h5_us(H5_STAT), atomic_load(&g_h5t[H5_SEND].n),
                  h5_us(H5_SEND), h5_mx(H5_LOCK), h5_mx(H5_REC), h5_mx(H5_DRV), h5_mx(H5_PULL), h5_mx(H5_STAT), h5_mx(H5_SEND), atomic_load(&g_h5_cpu_n),
                  atomic_load(&g_h5_cpu_w) / 1000, atomic_load(&g_h5_cpu_c) / 1000, atomic_load(&g_h5q_msgs), atomic_load(&g_h5q_fl), atomic_load(&g_h5q_max),
                  atomic_load(&g_h5q_err), atomic_load(&g_h5q_full), atomic_load(&g_h5fl_us), atomic_load(&g_h5fl_max), fph_staged_q(&g_fph, 0) + fph_staged_q(&g_fph, 1), rlc, c->pass, c->msgs, c->rep, c->capped, atomic_load(&g_h5p_cnt),
                  atomic_load(&g_h5p_us), atomic_load(&g_h5p_max), atomic_load(&g_h5p_old));
}
#define H5_ON 1
#endif
