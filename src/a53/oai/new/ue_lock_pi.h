/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_lock_pi.h: Priority inheritance for OAI's MAC / RLC / PDCP locks (environment variable UE_FAB_LOCK_PI).
 */
/* ue_lock_pi.h: priority inheritance for OAI's own UE locks, default OFF = the code of before (plain mutexes).
 * Why: OAI's slot and uplink threads (real-time) and ordinary RLC / PDCP threads share these locks. If the ordinary
 * thread loses its CPU while it holds one, the real-time thread waits until it gets a CPU again (1 - 3 ms seen). With
 * inheritance the holder runs at its waiter's priority until it unlocks. UE_FAB_LOCK_PI=MASK 1 MAC if_mutex, 2 RLC
 * manager, 4 RLC clock, 8 PDCP manager, 16 the two PDCP / RLC queues. Recommended 23 (no 8: no real-time thread of
 * the slot path takes the PDCP manager's lock, and its holder writes to the TUN while it has it). Read before main()
 * or before the lock is used; one value per process. */
#ifndef UE_LOCK_PI_H
#define UE_LOCK_PI_H
#include <pthread.h>
#include <stdlib.h>
static inline int ue_lock_pi_mask(void) { const char *e = getenv("UE_FAB_LOCK_PI"); const long v = e ? strtol(e, NULL, 0) : 0; return v > 0 && v < 32 ? (int)v : 0; }
/* pthread_mutex_init(m, UE_PI_ATTR(bit)): NULL (= plain) when the bit is off, the attribute cannot be made, or the system refuses a lock with it (glibc asks the kernel in
 * pthread_mutex_init: tried here on a spare lock first, because OAI ends the UE when an init fails) */
static inline const pthread_mutexattr_t *ue_pi_attr(int bit, pthread_mutexattr_t *a)
{
  pthread_mutex_t spare;
  return (ue_lock_pi_mask() & bit) && !pthread_mutexattr_init(a) && !pthread_mutexattr_setprotocol(a, PTHREAD_PRIO_INHERIT) && !pthread_mutex_init(&spare, a) ? a : NULL;
}
#define UE_PI_ATTR(bit) ue_pi_attr(bit, &(pthread_mutexattr_t){0})
#define UE_PI_SET(attr, bit) do { if (UE_PI_ATTR(bit)) pthread_mutexattr_setprotocol(attr, PTHREAD_PRIO_INHERIT); } while (0)
#define UE_PI_HAS(m) (!!((m)->__data.__kind & 32)) /* glibc: PTHREAD_MUTEX_PRIO_INHERIT_NP; read back from the lock itself */
#define UE_PI_LOG(mac) do { void ue_lock_pi_log(NR_UE_MAC_INST_t *); ue_lock_pi_log(mac); } while (0)
#endif
