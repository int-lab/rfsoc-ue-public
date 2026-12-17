/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s_cmp.h: Comparison of the R5's PDSCH jobs with the A53's.
 */
/* In plain words: the R5 posts its job words of every DCI group it handled (SHADOW ring, r5s_shd_t, within ~0.2 ms of
 * the slot); the A53's own job words of the same slot come from OAI's RECLOG file (RL_T_DL + RL_T_JOB records the
 * glue writes when UE_FAB_DL_RECLOG is on, i.e. The alpha_reclog profile; 20-60 ms later). Both are keyed by (sfn,
 * slot) in a table of 1 024 slots (512 ms). The job's handle (the A53's tag) is the only input the R5 cannot know:
 * its bits are masked. Classes
 *   equal        verdict, TBS and every unmasked word bit equal
 *   ndi          only the new-data bits differ and the R5's new-data bit != the A53 job's (the R5's HARQ mirror
 *                missed a DCI: a ring-R gap, a DCI OAI decoded itself, or the start) - a NAMED class b
 *   cfg_lag      a difference while the R5 decided with another configuration generation than the A53 (the agent delivers a
 *                new CFG 20-60 ms after OAI applied it) - NAMED
 *   other        anything else: a real difference (expected: 0)
 *   a53_only     the A53 sent a job, the R5 has no job for the slot: r5_missing (no group seen: ring gap / before attach) or
 *                r5_refused (the library refused / not mine)
 *   r5_only      the R5 built a job, the A53 logged none: logged (a DL record, no job: P7 did not compile one) / unlogged
 *                (no record: C6 not armed, RECLOG lagging / dropped) */
#ifndef R5S_CMP_H
#define R5S_CMP_H
#include <stdint.h>
#include <string.h>
#include "r5s_page.h"
#include "ue_fab_reclog.h"
#include "r5s_masks.h"

#define R5S_CMP_N 1024u
enum { R5S_C_EQUAL = 0, R5S_C_NDI, R5S_C_CFG_LAG, R5S_C_OTHER, R5S_C_A53_MISSING, R5S_C_A53_REFUSED, R5S_C_R5_LOGGED,
       R5S_C_R5_UNLOGGED, R5S_C_N };
static const char *const r5s_c_names[R5S_C_N] = {"equal", "ndi", "cfg_lag", "other", "a53_only_r5_missing",
                                                 "a53_only_r5_refused", "r5_only_logged", "r5_only_unlogged"};
typedef struct {
  struct {
    uint32_t a20, have_r5, matched, have_dl, dl_gen, dl_ncw;
    int64_t dl_t_us;
    r5s_shd_t r5;
  } e[R5S_CMP_N];
  uint64_t c[R5S_C_N];
  uint64_t n_r5, n_dl, n_job, n_job_cw1;
  uint32_t shown, verbose;
  uint32_t first_other[8]; /* a20 of the first OTHER slots */
} r5s_cmp_t;

static inline void r5s_cmp_init(r5s_cmp_t *c, int verbose)
{
  memset(c, 0, sizeof(*c));
  c->verbose = (uint32_t)verbose;
  for (uint32_t i = 0; i < R5S_CMP_N; i++)
    c->e[i].a20 = 0xFFFFFFFFu;
}
/* the entry of a20 (evicting an older slot: its unmatched R5 job is classified r5_only) */
static inline void r5s_cmp_evict(r5s_cmp_t *c, uint32_t i)
{
  if (c->e[i].a20 != 0xFFFFFFFFu && c->e[i].have_r5 && !c->e[i].matched && c->e[i].r5.nw)
    c->c[c->e[i].have_dl ? R5S_C_R5_LOGGED : R5S_C_R5_UNLOGGED]++;
}
static inline uint32_t r5s_cmp_slot(r5s_cmp_t *c, uint32_t a20)
{
  const uint32_t i = a20 % R5S_CMP_N;
  if (c->e[i].a20 != a20) {
    r5s_cmp_evict(c, i);
    memset(&c->e[i], 0, sizeof(c->e[i]));
    c->e[i].a20 = a20;
  }
  return i;
}
static inline void r5s_cmp_r5(r5s_cmp_t *c, const r5s_shd_t *s)
{
  const uint32_t i = r5s_cmp_slot(c, (uint32_t)s->sfn * 20u + s->slot);
  c->e[i].r5 = *s, c->e[i].have_r5 = 1;
  c->n_r5++;
}
static inline void r5s_cmp_dl(r5s_cmp_t *c, uint32_t a20, uint32_t cfg_gen, uint32_t n_cw, int64_t t_us)
{
  const uint32_t i = r5s_cmp_slot(c, a20);
  c->e[i].have_dl = 1, c->e[i].dl_gen = cfg_gen, c->e[i].dl_ncw = n_cw, c->e[i].dl_t_us = t_us;
  c->n_dl++;
}
/* one RL_T_JOB -> its class */
static inline int r5s_cmp_job(r5s_cmp_t *c, uint32_t a20, const rl_job_t *J)
{
  c->n_job++;
  if (J->cw != 0) {
    c->n_job_cw1++;
    return -1;
  }
  const uint32_t i = r5s_cmp_slot(c, a20);
  const r5s_shd_t *r = &c->e[i].r5;
  int k;
  if (!c->e[i].have_r5)
    k = R5S_C_A53_MISSING;
  else if (r->verdict == -1)
    k = R5S_C_A53_REFUSED;
  else {
    c->e[i].matched = 1;
    uint32_t aw[2 * R5C_PDSCH_W] = {0};
    for (int q = 0; q < J->nw && q < R5C_PDSCH_W; q++)
      aw[2 * q] = (uint32_t)J->w[q], aw[2 * q + 1] = (uint32_t)(J->w[q] >> 32);
    uint32_t dif = 0, dif_nondi = 0;
    for (int q = 0; q < 2 * R5C_PDSCH_W; q++) {
      const uint32_t d = (aw[q] ^ (r->nw ? r->w[q] : 0u)) & ~r5s_tagmask[q];
      dif |= d, dif_nondi |= d & ~r5s_ndimask[q];
    }
    const int same_n = (J->nw ? R5C_PDSCH_W : 0) == r->nw;
    const int eq_v = J->verdict == r->verdict && (!J->nw || J->tbs == r->tbs);
    if (eq_v && same_n && !dif)
      k = R5S_C_EQUAL;
    else if (eq_v && same_n && !dif_nondi && J->ndi_job != r->ndi)
      k = R5S_C_NDI;
    else if (c->e[i].have_dl && c->e[i].dl_gen != r->cfg_gen)
      k = R5S_C_CFG_LAG;
    else {
      k = R5S_C_OTHER;
      if (c->c[R5S_C_OTHER] < 8)
        c->first_other[c->c[R5S_C_OTHER]] = a20;
    }
  }
  c->c[k]++;
  return k;
}
/* the end of a run: the R5 jobs never matched */
static inline void r5s_cmp_flush(r5s_cmp_t *c)
{
  for (uint32_t i = 0; i < R5S_CMP_N; i++) {
    r5s_cmp_evict(c, i);
    c->e[i].a20 = 0xFFFFFFFFu;
  }
}
#endif
