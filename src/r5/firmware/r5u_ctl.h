/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5u_ctl.h: R5: uplink messages between the A53 and the R5.
 */
#ifndef R5U_CTL_H
#define R5U_CTL_H
#include <stdint.h>
#include <string.h>
#include "r5c_ul1cfg.h"
#include "r5c_ul.h"

#define R5U_CHUNK 96u /* = R5S1_CHUNK */
typedef struct {
  uint32_t gen;
  uint16_t off, len;
  uint8_t data[R5U_CHUNK];
} r5u_chunk_t; /* = r5s1_chunk_t */
_Static_assert(sizeof(r5u_chunk_t) == 104, "r5u_chunk_t = r5s1_chunk_t");
typedef struct {
  uint32_t gen, abs_slot, csum, size;
} r5u_active_t; /* = r5c_cfg_active_t */
#define R5U_NCHUNK ((sizeof(r5c_ul1cfg_t) + R5U_CHUNK - 1u) / R5U_CHUNK)

/* R5C_T_ULTA: the job header's N_TA_offset / TA (samples) as P10 reads them from OAI's PHY (ue->N_TA_offset, ue->timing_advance)
   valid for TX slots from abs_slot on (the A53 posts it when either changes; the R5 keeps the newest whose slot has come) */
typedef struct {
  uint32_t gen, abs_slot;
  int32_t ta;
  uint16_t n_ta_offset, pad;
} r5u_ta_t;
_Static_assert(sizeof(r5u_ta_t) == 16, "r5u_ta_t");

/* R5C_T_PUSCH_SHADOW: one UL grant the R5 decided. 256 B */
typedef struct {
  uint16_t frame_dci, slot_dci, frame_tx, slot_tx; /* the grant's PDCCH slot and the PUSCH slot (OAI's K2 step) */
  int16_t rc, refuse, verdict, nw;  /* R5C_UL_*, R5C_ULR_*, the job verdict (0 or U7C_REJ_*), words in w */
  uint16_t rnti, pid, tb_size_lo, tb_size_hi; /* tb_size = lo | hi << 16 */
  uint8_t ndi, rv, mcs, tb_at;      /* OAI's new_data_indicator, rv, mcs; where the TB words go (6) */
  uint32_t cfg_gen, ta_gen;         /* the configuration / TA generation used */
  uint32_t t_rec;                   /* R5 cycles: record seen -> job built */
  uint32_t pad[2];
  uint64_t w[R5C_UL_JOB_NW];        /* the job words without the TB (88 B) */
  uint8_t last[R5C_UL_JOB_NW], pad2[5]; /* TLAST per word */
  uint32_t pdu[26];                 /* r5c_pusch_t's first 26 members (diagnostics: R5C_PUSCH_FIELDS order) */
} r5u_pusch_shd_t;
_Static_assert(sizeof(r5u_pusch_shd_t) == 256, "r5u_pusch_shd_t");

typedef struct {
  r5c_ul1cfg_t stage, pend;
  uint32_t gen, have, pend_ok, pend_abs;
  uint32_t n_chunk, n_reject, n_superseded, n_applied, n_apply_err;
  r5u_ta_t ta, ta_next;
  uint32_t ta_have, ta_next_have;
} r5u_cfg_rx_t;

/* returns 1 when a generation became pending */
static inline int r5u_ctl_box(r5u_cfg_rx_t *x, uint32_t type, const void *pl, uint32_t len)
{
  if (type == 12u /* R5C_T_UL1CFG_CHUNK */) {
    r5u_chunk_t k;
    if (len < 8u || len > sizeof k) { x->n_reject++; return 0; }
    memcpy(&k, pl, len);
    if (k.off % R5U_CHUNK || k.len > R5U_CHUNK || k.off + k.len > sizeof(r5c_ul1cfg_t)) { x->n_reject++; return 0; }
    if (k.gen != x->gen) x->gen = k.gen, x->have = 0, memset(&x->stage, 0, sizeof x->stage);
    memcpy((uint8_t *)&x->stage + k.off, k.data, k.len);
    x->have |= 1u << (k.off / R5U_CHUNK);
    x->n_chunk++;
    return 0;
  }
  if (type == 13u /* R5C_T_UL1CFG_ACTIVE */) {
    r5u_active_t a;
    if (len != sizeof a) { x->n_reject++; return 0; }
    memcpy(&a, pl, sizeof a);
    if (a.gen != x->gen || x->have != (1u << R5U_NCHUNK) - 1u || a.size != sizeof(r5c_ul1cfg_t) || x->stage.gen != a.gen
        || x->stage.csum != a.csum || r5c_ul1cfg_csum(&x->stage) != a.csum) { x->n_reject++; return 0; }
    if (x->pend_ok) x->n_superseded++;
    x->pend = x->stage, x->pend_ok = 1, x->pend_abs = a.abs_slot;
    return 1;
  }
  if (type == 14u /* R5C_T_ULTA */) {
    if (len != sizeof(r5u_ta_t)) { x->n_reject++; return 0; }
    memcpy(&x->ta_next, pl, sizeof x->ta_next);
    x->ta_next_have = 1;
    return 0;
  }
  return 0;
}
/* at every slot (abs): a pending generation whose slot has come is applied (apply_fn = r5c_ul_apply_cfg); returns its gen or 0 */
static inline uint32_t r5u_ctl_tick(r5u_cfg_rx_t *x, uint32_t abs, int (*apply_fn)(const r5c_ul1cfg_t *))
{
  if (x->ta_next_have && (int32_t)(abs - x->ta_next.abs_slot) >= 0)
    x->ta = x->ta_next, x->ta_have = 1, x->ta_next_have = 0;
  if (!x->pend_ok || (int32_t)(abs - x->pend_abs) < 0)
    return 0;
  x->pend_ok = 0;
  const int r = apply_fn(&x->pend);
  if (r < 0) { x->n_apply_err++; return 0; }
  x->n_applied++;
  return x->pend.gen;
}
#ifdef R5MB_VERSION
/* A53 side (needs ue_r5mb.h first): publish a configuration on CTL2 in 96-B chunks + ACTIVE, post the TA */
static inline int r5u_publish(r5mb_tx_t *t, const r5c_ul1cfg_t *c, uint32_t act_abs)
{
  t->c_cache = t->h->cons;
  R5MB_RMB();
  if (t->n - (t->p - t->c_cache) < R5U_NCHUNK + 1u)
    return -1;
  const uint8_t *b = (const uint8_t *)c;
  for (uint32_t o = 0; o < sizeof *c; o += R5U_CHUNK) {
    r5u_chunk_t *k = (r5u_chunk_t *)r5mb_tx_claim(t);
    if (!k)
      return -1;
    memset(k, 0, sizeof *k);
    k->gen = c->gen, k->off = (uint16_t)o, k->len = (uint16_t)(sizeof *c - o < R5U_CHUNK ? sizeof *c - o : R5U_CHUNK);
    memcpy(k->data, b + o, k->len);
    r5mb_tx_post(t, 12u, sizeof *k, c->gen);
  }
  r5u_active_t *a = (r5u_active_t *)r5mb_tx_claim(t);
  if (!a)
    return -1;
  a->gen = c->gen, a->abs_slot = act_abs, a->csum = c->csum, a->size = sizeof *c;
  r5mb_tx_post(t, 13u, sizeof *a, c->gen);
  return 0;
}
static inline int r5u_post_ta(r5mb_tx_t *t, const r5u_ta_t *ta)
{
  void *b = r5mb_tx_claim(t);
  if (!b)
    return -1;
  memcpy(b, ta, sizeof *ta);
  r5mb_tx_post(t, 14u, sizeof *ta, ta->gen);
  return 0;
}
#endif
#endif
