/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s7_a53_auth.h: A53-side procedures of the uplink-job hand-over (fence, take-back).
 */
#ifndef R5S7_A53_AUTH_H
#define R5S7_A53_AUTH_H
#include "r5u2.h"

typedef struct {
  int state;                  /* 0 armed, 1 fenced (waiting for the stop proof), 2 taken back (waiting for re-arm) */
  uint32_t fences, revokes, takebacks, reclaimed, rearms;
  void (*ringr_en_a)(void *ctx); /* P4: ue_ringr ctl = EN_A (the A53's own register; no R5 access) */
  void *ctx;
} r5s7_a53auth_t;

static inline void r5s7_a53auth_init(r5s7_a53auth_t *u) { memset(u, 0, sizeof *u); }
static inline void r5s7_a53_fence(r5s7_a53auth_t *u, r5u2_a53st_t *st, r5u2_a53_t *a)
{
  if (u->ringr_en_a)
    u->ringr_en_a(u->ctx);
  r5u2_a53_fence(st, a);
  u->fences++, u->state = 1;
}
/* Hand-over of the 0x16 writer A53 -> R5: only when the fabric consumed the A53's own last 0x16 frame (cons_a past it): then the
  request "R5 writes" (new token generation); the R5 acks it at its next UL decision when no UL job of its own is
  open */
static inline int r5s7_a53_token_to_r5(r5s7_a53auth_t *u, r5u2_a53st_t *st, r5u2_a53_t *a, uint32_t cons_a, uint32_t a_last_ul_prod)
{
  if (u->state != 0 || (int32_t)(cons_a - a_last_ul_prod) < 0)
    return 0;
  if (R5U2_LD32(a->ulw_req) & 1u)
    return 1;
  st->ulw_gen++;
  R5U2_ST32(a->ulw_req, st->ulw_gen << 1 | 1u);
  R5U2_A53_CLEAN((const void *)&a->ulw_req, 4);
  R5U2_DSB();
  return 1;
}
/* the HARQ epoch alone */
static inline void r5s7_a53_epoch_only(r5s7_a53auth_t *u, r5u2_a53st_t *st, r5u2_a53_t *a)
{
  (void)u;
  st->c.harq_epoch++;
  r5u2_a53_publish(st, a);
}
/* OAI's flush_harq_buffers: fence FIRST, then the epoch */
static inline void r5s7_a53_revoke_begin(r5s7_a53auth_t *u, r5u2_a53st_t *st, r5u2_a53_t *a)
{
  r5s7_a53_fence(u, st, a);
  st->c.harq_epoch++;
  r5u2_a53_publish(st, a);
  u->revokes++;
}
/* poll (each slot): with the stop proof, the take-back (returns the reclaimed count, -1 = no proof yet) */
static inline int r5s7_a53_revoke_poll(r5s7_a53auth_t *u, r5u2_a53st_t *st, r5u2_a53_t *a, const r5u2_r5_t *o, int rproc_stopped,
                                       uint32_t out[][2], int cap)
{
  if (u->state != 1)
    return -1;
  const int n = r5u2_a53_takeback(st, a, o, rproc_stopped, out, cap);
  if (n >= 0)
    u->state = 2, u->takebacks++, u->reclaimed += (uint32_t)n;
  return n;
}
/* OAI may send PUSCH again (RA done / TA valid): re-arm (the R5 soft-restarts: every pid untrusted, store empty) */
static inline void r5s7_a53_revoke_end(r5s7_a53auth_t *u, r5u2_a53st_t *st, r5u2_a53_t *a)
{
  r5u2_a53_rearm(st, a);
  u->rearms++, u->state = 0;
}
#endif
