/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_stack.h: Maps thread stacks before the radio starts, so that no page fault happens in a slot.
 */
/* OAI locks all memory (mlockall), so a pthread_create with a default stack pre-faults 8 MB, about 2.5 ms. The glue starts
 * two threads with deep stacks (completion; rfsoc_fabctl: u7_jobc srs_run, a 1.4 MB frame) on OAI's UE thread right after the resync, where nobody drains the RX ring. So: fab_stack_map() at init (before the UE thread's first read) maps a stack of the DEFAULT size + 256 kB
 * (glibc carves the TLS and the thread descriptor out of a user stack) with one PROT_NONE guard page below it;
 * fab_stack_start() later creates the thread on it (pthread_attr_setstack: nothing is mapped then). A stack is used
 * once and never unmapped (the threads run until exit). No stack mapped -> a default pthread_create (the old
 * behaviour). */
#ifndef UE_FAB_STACK_H
#define UE_FAB_STACK_H
#include <pthread.h>
#include <stddef.h>
#include <sys/mman.h>
#include <unistd.h>

typedef struct {
  void *base; /* lowest usable address (above the guard page); NULL = not mapped / used */
  size_t sz;  /* usable bytes */
} fab_stack_t;

#define FAB_STACK_EXTRA (256u << 10)

static inline int fab_stack_map(fab_stack_t *s)
{
  s->base = NULL;
  s->sz = 0;
  size_t def = 8u << 20;
  pthread_attr_t a;
  if (!pthread_attr_init(&a)) { /* glibc: the default thread stack size (RLIMIT_STACK) */
    size_t d = 0;
    if (!pthread_attr_getstacksize(&a, &d) && d >= (64u << 10))
      def = d;
    pthread_attr_destroy(&a);
  }
  const size_t pg = (size_t)sysconf(_SC_PAGESIZE);
  const size_t sz = (def + FAB_STACK_EXTRA + pg - 1) / pg * pg;
  void *p = mmap(NULL, sz + pg, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_STACK, -1, 0);
  if (p == MAP_FAILED)
    return -1;
  if (mprotect(p, pg, PROT_NONE)) { /* the guard page (stacks grow down) */
    munmap(p, sz + pg);
    return -1;
  }
  s->base = (char *)p + pg;
  s->sz = sz;
  return 0;
}

/* create the thread on the pre-mapped stack (once); without one: a default pthread_create */
static inline int fab_stack_start(pthread_t *t, fab_stack_t *s, void *(*fn)(void *), void *arg)
{
  pthread_attr_t a;
  pthread_attr_init(&a);
  if (s->base)
    pthread_attr_setstack(&a, s->base, s->sz);
  const int rc = pthread_create(t, &a, fn, arg);
  pthread_attr_destroy(&a);
  if (!rc)
    s->base = NULL; /* used: the next start (if any) gets a default stack */
  return rc;
}
#endif
