/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_probe.c: A side-effect-free copy of OAI's MAC state on which the table derivation runs: implementation.
 */
/* F-PUSCH: the side-effect-free probe MAC; see fph_probe.h */
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <sys/mman.h>
#include "fph_probe.h"

static void *fph_map(size_t n)
{
  void *q = mmap(NULL, n, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  return q == MAP_FAILED ? NULL : q; /* zero-filled */
}
/* one user at a time (the MAC thread, under OAI's if_mutex + the glue's g_fp_mu) */
static struct {
  NR_UE_MAC_INST_t *m;
  fapi_nr_ul_config_request_t *ul;
  fapi_nr_dl_config_request_t *dl;
  int n;
} C;
void fph_probe_spans(uintptr_t sp[3][2])
{
  sp[0][0] = (uintptr_t)C.m, sp[0][1] = (uintptr_t)(C.m ? C.m + 1 : NULL);
  sp[1][0] = (uintptr_t)C.ul, sp[1][1] = (uintptr_t)(C.ul ? C.ul + C.n : NULL);
  sp[2][0] = (uintptr_t)C.dl, sp[2][1] = (uintptr_t)(C.dl ? C.dl + C.n : NULL);
}
int fph_probe_open(fph_probe_t *p, const NR_UE_MAC_INST_t *live)
{
  memset(p, 0, sizeof *p);
  const int n = live->frame_structure.numb_slots_frame;
  if (n <= 0 || n > NR_MAX_SLOTS_PER_FRAME)
    return -1;
  p->n = n;
  /* anonymous mappings, not OAI's heap */
  if (C.n != n) { /* first use (or another slot count: never in one cell) */
    if (C.m)
      munmap(C.m, sizeof *C.m), munmap(C.ul, (size_t)C.n * sizeof *C.ul), munmap(C.dl, (size_t)C.n * sizeof *C.dl);
    memset(&C, 0, sizeof C);
    C.m = fph_map(sizeof *C.m), C.ul = fph_map((size_t)n * sizeof *C.ul), C.dl = fph_map((size_t)n * sizeof *C.dl);
    if (!C.m || !C.ul || !C.dl) {
      if (C.m)
        munmap(C.m, sizeof *C.m);
      if (C.ul)
        munmap(C.ul, (size_t)n * sizeof *C.ul);
      if (C.dl)
        munmap(C.dl, (size_t)n * sizeof *C.dl);
      memset(&C, 0, sizeof C);
      memset(p, 0, sizeof *p);
      return -1;
    }
    C.n = n;
  }
  p->m = C.m, p->ul = C.ul, p->dl = C.dl;
  memset(p->ul, 0, (size_t)n * sizeof *p->ul);
  memset(p->dl, 0, (size_t)n * sizeof *p->dl);
  memcpy(p->m, live, sizeof *p->m);
  /* the shadow's own write targets (OAI: config_ue.c allocates these per slot, one mutex per UL slot) */
  for (int i = 0; i < n; i++)
    pthread_mutex_init(&p->ul[i].mutex_ul_config, NULL);
  p->m->ul_config_request = p->ul;
  p->m->dl_config_request = p->dl;
  pthread_mutex_init(&p->m->if_mutex, NULL); /* a copy of a mutex another thread holds would be held forever */
  for (int k = 0; k < NR_MAX_HARQ_PROCESSES; k++) { /* a fresh UL HARQ table (as flush_harq_buffers): every probe grant new */
    memset(&p->m->ul_harq_info[k], 0, sizeof p->m->ul_harq_info[k]);
    p->m->ul_harq_info[k].last_ndi = -1;
  }
  return 0;
}

void fph_probe_clear(fph_probe_t *p)
{
  for (int i = 0; i < p->n; i++) {
    pthread_mutex_t mu = p->ul[i].mutex_ul_config;
    memset(&p->ul[i], 0, sizeof p->ul[i]);
    p->ul[i].mutex_ul_config = mu;
    memset(&p->dl[i], 0, sizeof p->dl[i]);
  }
}

void fph_probe_close(fph_probe_t *p)
{
  if (p->ul)
    for (int i = 0; i < p->n; i++)
      pthread_mutex_destroy(&p->ul[i].mutex_ul_config);
  if (p->m)
    pthread_mutex_destroy(&p->m->if_mutex); /* the mappings stay for the next probe (C) */
  memset(p, 0, sizeof *p);
}
