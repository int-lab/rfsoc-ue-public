/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_pbcha.h: Runs the PBCH processing on a helper thread instead of the slot thread.
 */
/* PBCH off the slot thread (UE_FAB_PBCH_ASYNC=1).
 *
 * In plain words: on the A53 the SSB slot's pbch_processing costs ~600 us of UE_thread CPU, on top of the slot's
 * other work; UE_thread then ends that slot ~T + 2.1 ms and the next 4-5 slots start late (catch-up reads,
 * eh_read_hl_T p50 730 / p99 1660 us), so their PDCCH jobs miss L_pc and, with C6 armed (no REs on the host), their
 * DCIs are lost. Here UE_thread only queues the SSB slot's PBCH; a helper thread runs it. UE_thread keeps the parts
 * of pbch_processing that the same slot needs (nr_ue_dlsch_init of the slot's phy_data, done by the caller) and takes
 * the result (OAI's sampleShift: the timing step applied at the start of the frame's last slot) at a later DL slot of
 * the same frame: as soon as it is done, and at the latest at the first DL slot >= wait_slot (it waits there,
 * bounded). One job in flight; a second SSB slot while one is pending, or an SSB slot at / after wait_slot, runs
 * synchronously as before (counted).
 *
 * This header is the state machine only (no OAI types): the glue (ue_fab.c) and the unit test include it. */
#ifndef UE_FAB_PBCHA_H
#define UE_FAB_PBCHA_H
#include <limits.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>
#include <string.h>

#define PBCHA_JOB_MAX 512 /* the caller's job description (the glue: OAI's UE_nr_rxtx_proc_t), copied under the lock */

enum { PBCHA_IDLE = 0, PBCHA_QUEUED, PBCHA_RUNNING, PBCHA_DONE };
enum { PBCHA_RUN_SYNC = 0, PBCHA_RUN_QUEUED = 1 };

typedef struct {
  pthread_mutex_t mu;
  pthread_cond_t cv_job, cv_done;
  int state, frame, slot, result, stop;
  int gave_up;        /* the bounded wait for the pending job timed out once: never wait for it again (R5) */
  int wait_slot;      /* take (wait if needed) at the first DL slot >= this one (default 10) */
  int wait_tmo_us;    /* bound of that wait (default 3000) */
  int64_t t_q_ns, t_start_ns;
  unsigned char job[PBCHA_JOB_MAX];
  /* counters (read by the STATS line; torn reads are fine) */
  _Atomic uint64_t n_async, n_sync_busy, n_sync_late, n_take, n_take_wait, n_wait_tmo, n_stale, n_shift;
  _Atomic int64_t wait_max_us, lat_max_us, run_max_us, run_sum_us;
} pbcha_t;

static inline int64_t pbcha_now_ns(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

static inline void pbcha_init(pbcha_t *a, int wait_slot, int wait_tmo_us)
{
  pthread_mutex_init(&a->mu, NULL);
  pthread_condattr_t ca;
  pthread_condattr_init(&ca);
  pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
  pthread_cond_init(&a->cv_job, &ca);
  pthread_cond_init(&a->cv_done, &ca);
  pthread_condattr_destroy(&ca);
  a->state = PBCHA_IDLE;
  a->wait_slot = wait_slot > 0 ? wait_slot : 10;
  a->wait_tmo_us = wait_tmo_us > 0 ? wait_tmo_us : 3000;
}

static inline void pbcha_maxs(_Atomic int64_t *m, int64_t v)
{
  if (v > atomic_load(m)) atomic_store(m, v);
}

/* mu held: hand the finished result to the caller; a result of an older frame is dropped (its frame's last slot is gone) */
static inline int pbcha_take_l(pbcha_t *a, int frame)
{
  int r = INT_MAX;
  atomic_fetch_add(&a->n_take, 1);
  if (a->frame != frame)
    atomic_fetch_add(&a->n_stale, 1);
  else
    r = a->result;
  if (r != INT_MAX) atomic_fetch_add(&a->n_shift, 1);
  a->state = PBCHA_IDLE;
  return r;
}

/* UE_thread, at every DL / mixed slot, BEFORE it decides how this slot's PBCH runs. Returns the sampleShift taken from a
   finished job of this frame (INT_MAX: none). Waits (bounded) for a pending job at the first DL slot >= wait_slot of the job's
   frame, or at any slot of a later frame. */
static inline int pbcha_collect(pbcha_t *a, int frame, int slot)
{
  int r = INT_MAX;
  pthread_mutex_lock(&a->mu);
  if (a->state == PBCHA_DONE)
    r = pbcha_take_l(a, frame);
  else if (a->state != PBCHA_IDLE) {
    const int must = !a->gave_up && (a->frame != frame || slot >= a->wait_slot);
    if (must) {
      const int64_t t0 = pbcha_now_ns();
      struct timespec dl;
      const int64_t end = t0 + (int64_t)a->wait_tmo_us * 1000;
      dl.tv_sec = end / 1000000000;
      dl.tv_nsec = end % 1000000000;
      atomic_fetch_add(&a->n_take_wait, 1);
      while (a->state != PBCHA_DONE)
        if (pthread_cond_timedwait(&a->cv_done, &a->mu, &dl) == ETIMEDOUT)
          break;
      pbcha_maxs(&a->wait_max_us, (pbcha_now_ns() - t0) / 1000);
      if (a->state == PBCHA_DONE)
        r = pbcha_take_l(a, frame);
      else {
        atomic_fetch_add(&a->n_wait_tmo, 1); /* still running: taken later (then stale for a past frame), never waited for again */
        a->gave_up = 1;
      }
    }
  }
  pthread_mutex_unlock(&a->mu);
  return r;
}

/* UE_thread, at an SSB slot: queue the job (PBCHA_RUN_QUEUED) or tell the caller to run pbch_processing itself (PBCHA_RUN_SYNC):
   the slot is at / after wait_slot (its result would be needed at once), or a job is still pending. Call pbcha_collect first. */
static inline int pbcha_offer(pbcha_t *a, int frame, int slot, const void *job, size_t job_n)
{
  if (job_n > PBCHA_JOB_MAX || slot >= a->wait_slot) {
    atomic_fetch_add(&a->n_sync_late, 1);
    return PBCHA_RUN_SYNC;
  }
  pthread_mutex_lock(&a->mu);
  if (a->state != PBCHA_IDLE) {
    pthread_mutex_unlock(&a->mu);
    atomic_fetch_add(&a->n_sync_busy, 1);
    return PBCHA_RUN_SYNC;
  }
  a->state = PBCHA_QUEUED;
  a->gave_up = 0;
  a->frame = frame;
  a->slot = slot;
  a->result = INT_MAX;
  memcpy(a->job, job, job_n);
  a->t_q_ns = pbcha_now_ns();
  pthread_cond_signal(&a->cv_job);
  pthread_mutex_unlock(&a->mu);
  atomic_fetch_add(&a->n_async, 1);
  return PBCHA_RUN_QUEUED;
}

/* the helper thread's loop: run(ctx, job) is the PBCH of the queued slot (returns its sampleShift); job = a private copy */
static inline void pbcha_worker(pbcha_t *a, int (*run)(void *, const void *), void *ctx)
{
  pthread_mutex_lock(&a->mu);
  for (;;) {
    while (a->state != PBCHA_QUEUED && !a->stop)
      pthread_cond_wait(&a->cv_job, &a->mu);
    if (a->stop)
      break;
    a->state = PBCHA_RUNNING;
    unsigned char job[PBCHA_JOB_MAX];
    memcpy(job, a->job, sizeof job);
    a->t_start_ns = pbcha_now_ns();
    pthread_mutex_unlock(&a->mu);
    const int r = run(ctx, job);
    pthread_mutex_lock(&a->mu);
    const int64_t t = pbcha_now_ns();
    pbcha_maxs(&a->lat_max_us, (t - a->t_q_ns) / 1000);
    pbcha_maxs(&a->run_max_us, (t - a->t_start_ns) / 1000);
    atomic_fetch_add(&a->run_sum_us, (t - a->t_start_ns) / 1000);
    a->result = r;
    a->state = PBCHA_DONE;
    pthread_cond_broadcast(&a->cv_done);
  }
  pthread_mutex_unlock(&a->mu);
}

static inline void pbcha_stop(pbcha_t *a)
{
  pthread_mutex_lock(&a->mu);
  a->stop = 1;
  pthread_cond_broadcast(&a->cv_job);
  pthread_mutex_unlock(&a->mu);
}
#endif
