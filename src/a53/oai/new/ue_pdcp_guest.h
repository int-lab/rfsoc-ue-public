/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_pdcp_guest.h: Lets the PDCP delivery thread use another CPU while its queue fills (UE_FAB_PDCP_GUEST).
 */
/* ue_pdcp_guest.h: the thread "PDCP data ind" may use the ring thread's CPU while its queue is filling. Default OFF =
 * the code of before. Why: this ordinary thread writes the downlink packets to the TUN. It is allowed on CPUs 1 and 3
 * only, because an ordinary thread on the ring's CPU
 * (2) delays the ring thread while it is in the kernel (the plugin's sweep "rfsoc_iso" keeps all ordinary threads off it). Above ~130 Mbit/s the two CPUs have no time
 * left for it: its queue of 10 000 packets fills within 2 s, its caller waits holding RLC's lock, and the cell is lost. With the ring's CPU it carries 200 Mbit/s (3 runs of 3).
 *   UE_FAB_PDCP_GUEST=HI[:LO[:MS]]   move to the ring's CPU when more than HI packets wait (100..9900), go home when fewer than LO wait (default HI / 10) and at
 *                                    least MS ms (default 1000) have passed. Proposed 1000:100:1000.
 * The ring's CPU is the plugin's own setting (RFSOC_UE_RING_CORE, else --rfsoc_ue.rx_core); without it, or without RFSOC_UE_RING_ISOLATE, this is off.
 * - While it is a guest the thread's mask is the ring's CPU ALONE: the sweep leaves a thread with one CPU where it is, so the two do not fight.
 * - Home = the mask the thread had at its start, without the ring's CPU; always exactly this mask is restored, whatever others did to it in between.
 * - Somebody else moved it away: seen by sched_getcpu() (no system call with glibc >= 2.35), put back at most every 2 ms, counted.
 * Everything is done by the thread itself: no other thread waits for it, and nothing is left behind when it ends. No system call per packet. */
#ifndef UE_PDCP_GUEST_H
#define UE_PDCP_GUEST_H
#include <errno.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#ifndef PDG_SETAFF
#define PDG_SETAFF(m) sched_setaffinity(0, sizeof *(m), m)
#define PDG_GETAFF(m) sched_getaffinity(0, sizeof *(m), m)
#define PDG_CPU() sched_getcpu()
#define PDG_NOW() pdg_now()
static inline int64_t pdg_now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000000ll + t.tv_nsec / 1000; }
#endif
typedef struct {
  int hi, lo, core, on, home_ok, said;
  int64_t min_us, t_on, t_last, t_set, t_retry;
  cpu_set_t home, guest;
  /* written by the thread only, read by STATS */
  _Atomic uint32_t now, n, again, err, win, top, live;
  _Atomic uint64_t us, pk;
} pdg_t;
static pdg_t g_pdg;

/* ring_cpu < 0: not known. Returns the line for the log (NULL = the switch is not set) */
static const char *pdg_init(const char *e, int ring_cpu, int isolate, int qsize)
{
  static char b[240];
  pdg_t *g = &g_pdg;
  g->hi = 0;
  if (!e || !*e)
    return NULL;
  int hi = 0, lo = -1, ms = 1000;
  const int k = sscanf(e, "%d:%d:%d", &hi, &lo, &ms);
  if (k < 2)
    lo = hi / 10;
  if (k < 1 || hi < 100 || hi > qsize - 100 || lo < 1 || lo > hi / 2 || ms < 10 || ms > 60000)
    snprintf(b, sizeof b, "UE_FAB_PDCP_GUEST=%s: off (HI 100..%d, LO 1..HI/2, MS 10..60000)", e, qsize - 100);
  else if (ring_cpu < 0 || ring_cpu >= CPU_SETSIZE || isolate < 1)
    snprintf(b, sizeof b, "UE_FAB_PDCP_GUEST=%s: off (the ring's CPU is %d, isolation %d: nothing is kept free)", e, ring_cpu, isolate);
  else {
    g->lo = lo, g->min_us = ms * 1000ll, g->core = ring_cpu, g->hi = hi;
    snprintf(b, sizeof b, "UE_FAB_PDCP_GUEST=%d:%d:%d: the PDCP thread uses the ring's CPU %d while more than %d of %d packets wait", hi, lo, ms, ring_cpu, hi, qsize);
  }
  return b;
}
/* the thread itself, at its start */
static void pdg_thread_start(void)
{
  pdg_t *g = &g_pdg;
  if (!g->hi)
    return;
  g->on = 0;
  g->home_ok = !PDG_GETAFF(&g->home);
  if (g->home_ok) {
    CPU_CLR(g->core, &g->home);
    g->home_ok = CPU_COUNT(&g->home) > 0;
  }
  CPU_ZERO(&g->guest);
  CPU_SET(g->core, &g->guest);
}
/* the thread itself, once per packet, outside every lock; len = packets waiting, this one included. Returns 1 at a move, -1 at a refused one, else 0 */
static inline int pdg_step(int len)
{
  pdg_t *g = &g_pdg;
  if (!g->hi)
    return 0;
  atomic_store_explicit(&g->now, (uint32_t)len, memory_order_relaxed);
  if ((uint32_t)len > atomic_load_explicit(&g->win, memory_order_relaxed)) {
    atomic_store_explicit(&g->win, (uint32_t)len, memory_order_relaxed);
    if ((uint32_t)len > atomic_load_explicit(&g->top, memory_order_relaxed))
      atomic_store_explicit(&g->top, (uint32_t)len, memory_order_relaxed);
  }
  if (!g->on) {
    if (len <= g->hi || !g->home_ok)
      return 0;
    const int64_t t = PDG_NOW();
    if (t < g->t_retry)
      return 0;
    if (PDG_SETAFF(&g->guest)) {
      atomic_fetch_add(&g->err, 1);
      g->t_retry = t + 1000000;
      return -1;
    }
    g->on = 1, g->t_on = g->t_last = g->t_set = t;
    atomic_store(&g->live, 1);
    atomic_fetch_add(&g->n, 1);
    return 1;
  }
  const uint64_t k = atomic_fetch_add_explicit(&g->pk, 1, memory_order_relaxed);
  if (len >= g->lo && (k & 15)) /* the clock every 16 packets is enough */
    return 0;
  const int64_t t = PDG_NOW();
  if (t - g->t_last < 100000) /* a pause without packets is not time on the ring's CPU */
    atomic_fetch_add_explicit(&g->us, (uint64_t)(t - g->t_last), memory_order_relaxed);
  g->t_last = t;
  if (len < g->lo && t - g->t_on >= g->min_us) {
    if (PDG_SETAFF(&g->home)) {
      atomic_fetch_add(&g->err, 1);
      g->t_on = t; /* stays a guest, tries again after MS */
      return -1;
    }
    g->on = 0;
    atomic_store(&g->live, 0);
    return 1;
  }
  if (t - g->t_set >= 2000 && PDG_CPU() != g->core) {
    g->t_set = t;
    atomic_fetch_add(&g->again, 1);
    if (PDG_SETAFF(&g->guest))
      atomic_fetch_add(&g->err, 1);
  }
  return 0;
}
/* " pdcpq=<waiting now>/<most since the last line>/<most ever> guest=<now a guest>/<times>/<ms>/<packets>/<put back>/<refused>" */
static int pdg_stats(char *b, int n)
{
  pdg_t *g = &g_pdg;
  return !g->hi ? 0 : snprintf(b, (size_t)n, " pdcpq=%u/%u/%u guest=%u/%u/%llu/%llu/%u/%u", atomic_load(&g->now), atomic_exchange(&g->win, 0), atomic_load(&g->top), atomic_load(&g->live),
                               atomic_load(&g->n), (unsigned long long)(atomic_load(&g->us) / 1000), (unsigned long long)atomic_load(&g->pk), atomic_load(&g->again), atomic_load(&g->err));
}
#endif
