/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_cw.h: The completion thread's wait: sleep until a record arrives or a deadline expires.
 */
/* the completion waiter of UE_FAB_COMPLETION=event. In plain words: the completion thread sleeps in the kernel until
 * either (a) a producer says "something is ready" (a kick), or (b) the earliest deadline the core knows of
 * (ue_fab_next_due) or the glue's own periodic work is due, or (c) a safety cap passes. Producers are the plugin's
 * record thread (ue_fab_rx), UE_thread (registrations, not-sent jobs) and the DL actors (OAI's shadow results); the
 * core decides when to call (ue_fab_set_notify) so that a payload packet that completes nothing costs no wake-up. No
 * lost wake-up: the waiter reads seq BEFORE it polls; a kick bumps seq (always) and calls FUTEX_WAKE only when the
 * waiter says it is (about to be) asleep; the waiter then sleeps only if seq still has the value it read (FUTEX_WAIT
 * compares in the kernel). Both sides use sequentially consistent operations on seq / sleeping (Dekker: at least one
 * sees the other). A "new deadline" notification (due > 0) is dropped only when the waiter has published a wake-up
 * time <= due wake_at
 * 0 = awake: never dropped). Header only. */
#ifndef UE_FAB_CW_H
#define UE_FAB_CW_H
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <limits.h>
#include <linux/futex.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

typedef struct {
  _Atomic uint32_t seq;    /* bumped by every kick (the futex word) */
  _Atomic int sleeping;    /* 1 = the waiter is in or about to enter FUTEX_WAIT */
  _Atomic int64_t wake_at; /* the waiter's next wake-up (us, CLOCK_MONOTONIC); 0 = awake (it re-evaluates anyway) */
  /* counters (relaxed; the STATS line) */
  _Atomic uint64_t kicks, kick_sys, due_skip, waits, w_event, w_timeout, w_eagain, w_intr, guard;
} ue_fab_cw_t;

static inline int64_t cw_now_us(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

static inline void cw_init(ue_fab_cw_t *c)
{
  atomic_store(&c->seq, 0);
  atomic_store(&c->sleeping, 0);
  atomic_store(&c->wake_at, 0);
  atomic_store(&c->kicks, 0), atomic_store(&c->kick_sys, 0), atomic_store(&c->due_skip, 0), atomic_store(&c->waits, 0);
  atomic_store(&c->w_event, 0), atomic_store(&c->w_timeout, 0), atomic_store(&c->w_eagain, 0), atomic_store(&c->w_intr, 0);
  atomic_store(&c->guard, 0);
}

/* any thread: something may be ready (or the waiter must re-evaluate) */
static inline void cw_kick(ue_fab_cw_t *c)
{
  atomic_fetch_add_explicit(&c->kicks, 1, memory_order_relaxed);
  atomic_fetch_add(&c->seq, 1);
  if (atomic_load(&c->sleeping)) {
    atomic_fetch_add_explicit(&c->kick_sys, 1, memory_order_relaxed);
    syscall(SYS_futex, &c->seq, FUTEX_WAKE_PRIVATE, 1, NULL, NULL, 0);
  }
}

/* the core's notify (ue_fab_notify_t): due 0 = ready now; due > 0 = a new head's deadline + 1 */
static inline void cw_notify(void *ctx, int64_t due)
{
  ue_fab_cw_t *c = (ue_fab_cw_t *)ctx;
  if (due > 0) {
    const int64_t w = atomic_load(&c->wake_at);
    if (w > 0 && due >= w) { /* the waiter wakes by then and recomputes */
      atomic_fetch_add_explicit(&c->due_skip, 1, memory_order_relaxed);
      return;
    }
  }
  cw_kick(c);
}

/* the waiter, step 1 (before its poll): mark awake, return the seq the sleep is conditioned on */
static inline uint32_t cw_begin(ue_fab_cw_t *c)
{
  atomic_store(&c->wake_at, 0);
  return atomic_load(&c->seq);
}

/* the waiter, step 2: sleep until wake_us (absolute, CLOCK_MONOTONIC us) unless seq moved since cw_begin. Returns
   0 kicked, 1 timeout, 2 seq had moved (no sleep), 3 interrupted */
static inline int cw_sleep(ue_fab_cw_t *c, uint32_t s, int64_t wake_us)
{
  atomic_store(&c->wake_at, wake_us > 0 ? wake_us : 1);
  atomic_store(&c->sleeping, 1);
  int r;
  if (atomic_load(&c->seq) != s) {
    r = 2;
  } else {
    struct timespec ts = {.tv_sec = wake_us / 1000000, .tv_nsec = (wake_us % 1000000) * 1000};
    atomic_fetch_add_explicit(&c->waits, 1, memory_order_relaxed);
    /* FUTEX_WAIT_BITSET: an ABSOLUTE CLOCK_MONOTONIC time (no FUTEX_CLOCK_REALTIME) */
    const long rc = syscall(SYS_futex, &c->seq, FUTEX_WAIT_BITSET_PRIVATE, s, &ts, NULL, FUTEX_BITSET_MATCH_ANY);
    r = rc == 0 ? 0 : errno == ETIMEDOUT ? 1 : errno == EAGAIN ? 2 : 3;
  }
  atomic_store(&c->sleeping, 0);
  if (r == 0) atomic_fetch_add_explicit(&c->w_event, 1, memory_order_relaxed);
  else if (r == 1) atomic_fetch_add_explicit(&c->w_timeout, 1, memory_order_relaxed);
  else if (r == 2) atomic_fetch_add_explicit(&c->w_eagain, 1, memory_order_relaxed);
  else atomic_fetch_add_explicit(&c->w_intr, 1, memory_order_relaxed);
  return r;
}
#endif
