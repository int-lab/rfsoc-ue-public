/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_g20h.h: Lock-free microsecond histogram (one writer, many readers).
 */
/* a lock-free per-event histogram in microseconds, one writer, any number of readers. Bins of 1 us for 0 ..
 * G20H_MAX_US - 1 plus one overflow bin; exact count, sum and maximum. The writer uses relaxed load + store on its
 * own bins (single writer: no read-modify-write needed); the window maximum is a CAS so that a reader's exchange
 * (window reset) is never lost. A reader takes a snapshot (g20h_snap) and reports quantiles of the snapshot or of the
 * difference of two snapshots (the 10-s window of the STATS line). Readers may see a torn snapshot (a bin counted, n
 * not yet): quantiles are taken from the bins' own sum, so a window is at most one event off. Header only (the glue,
 * the test harnesses and the unit test include it). */
#ifndef UE_FAB_G20H_H
#define UE_FAB_G20H_H
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define G20H_MAX_US 2000 /* bins 0..1999 us, then the overflow bin */
#define G20H_NB (G20H_MAX_US + 1)

typedef struct {
  _Atomic uint32_t b[G20H_NB];
  _Atomic uint64_t n, sum_us;
  _Atomic int64_t max_us, wmax_us; /* all-time maximum; window maximum (reset by the reader) */
} g20h_t;

typedef struct {
  uint32_t b[G20H_NB];
  uint64_t n, sum_us;
} g20h_snap_t;

static inline void g20h_add(g20h_t *h, int64_t us)
{
  if (us < 0) us = 0;
  const int i = us >= G20H_MAX_US ? G20H_MAX_US : (int)us;
  atomic_store_explicit(&h->b[i], atomic_load_explicit(&h->b[i], memory_order_relaxed) + 1, memory_order_relaxed);
  atomic_store_explicit(&h->sum_us, atomic_load_explicit(&h->sum_us, memory_order_relaxed) + (uint64_t)us, memory_order_relaxed);
  atomic_store_explicit(&h->n, atomic_load_explicit(&h->n, memory_order_relaxed) + 1, memory_order_release);
  if (us > atomic_load_explicit(&h->max_us, memory_order_relaxed)) atomic_store_explicit(&h->max_us, us, memory_order_relaxed);
  int64_t m = atomic_load_explicit(&h->wmax_us, memory_order_relaxed);
  while (us > m && !atomic_compare_exchange_weak_explicit(&h->wmax_us, &m, us, memory_order_relaxed, memory_order_relaxed))
    ;
}

static inline void g20h_snap(g20h_t *h, g20h_snap_t *s)
{
  s->n = atomic_load_explicit(&h->n, memory_order_acquire);
  s->sum_us = atomic_load_explicit(&h->sum_us, memory_order_relaxed);
  for (int i = 0; i < G20H_NB; i++) s->b[i] = atomic_load_explicit(&h->b[i], memory_order_relaxed);
}

/* d = a - b (a newer); returns the number of events in d (from the bins) */
static inline uint64_t g20h_diff(const g20h_snap_t *a, const g20h_snap_t *b, g20h_snap_t *d)
{
  uint64_t n = 0;
  for (int i = 0; i < G20H_NB; i++) {
    d->b[i] = a->b[i] - b->b[i];
    n += d->b[i];
  }
  d->n = n;
  d->sum_us = a->sum_us - b->sum_us;
  return n;
}

/* the smallest bin value v with count(<= v) >= q * n (n from the bins); G20H_MAX_US = in the overflow bin; -1 = empty */
static inline int g20h_q(const g20h_snap_t *s, double q)
{
  uint64_t n = 0;
  for (int i = 0; i < G20H_NB; i++) n += s->b[i];
  if (!n) return -1;
  uint64_t need = (uint64_t)(q * (double)n + 0.999999);
  if (need < 1) need = 1;
  if (need > n) need = n;
  uint64_t c = 0;
  for (int i = 0; i < G20H_NB; i++) {
    c += s->b[i];
    if (c >= need) return i;
  }
  return G20H_MAX_US;
}

/* "name=n/mean/p50/p99/p999/max/ovf" (max: the window's exact maximum when wmax >= 0, else the all-time one); an overflow
   quantile prints as 2000+ */
static inline int g20h_fmt(char *o, int len, const char *name, const g20h_snap_t *s, int64_t max_us)
{
  uint64_t n = 0;
  for (int i = 0; i < G20H_NB; i++) n += s->b[i];
  char q[3][16];
  const double qq[3] = {0.5, 0.99, 0.999};
  for (int j = 0; j < 3; j++) {
    const int v = g20h_q(s, qq[j]);
    if (v >= G20H_MAX_US) snprintf(q[j], sizeof q[j], "%d+", G20H_MAX_US);
    else snprintf(q[j], sizeof q[j], "%d", v);
  }
  return snprintf(o, len, " %s=%llu/%.1f/%s/%s/%s/%lld/%u", name, (unsigned long long)n, n ? (double)s->sum_us / (double)n : 0.0,
                  q[0], q[1], q[2], (long long)max_us, s->b[G20H_MAX_US]);
}
#endif
