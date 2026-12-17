/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s1_pub.h: Publishes the PDCCH and PUCCH configuration to the R5.
 */
#ifndef R5S1_PUB_H
#define R5S1_PUB_H
#include <string.h>
#include "r5s1_page.h"
#include "r5c_cfgx.h"

static inline int r5s1_publish(r5mb_tx_t *t, uint32_t t_chunk, uint32_t t_active, const void *cfg, uint32_t size, uint32_t gen,
                               uint32_t csum, uint32_t act_abs)
{
  const uint32_t nch = (size + R5S1_CHUNK - 1u) / R5S1_CHUNK;
  if (r5c_tx_free(t) < nch + 1u)
    return -1;
  const uint8_t *b = (const uint8_t *)cfg;
  for (uint32_t o = 0; o < size; o += R5S1_CHUNK) {
    r5s1_chunk_t *k = (r5s1_chunk_t *)r5mb_tx_claim(t);
    if (!k)
      return -1;
    memset(k, 0, sizeof *k);
    k->gen = gen, k->off = (uint16_t)o, k->len = (uint16_t)(size - o < R5S1_CHUNK ? size - o : R5S1_CHUNK);
    memcpy(k->data, b + o, k->len);
    r5mb_tx_post(t, t_chunk, sizeof *k, gen);
  }
  r5c_cfg_active_t *a = (r5c_cfg_active_t *)r5mb_tx_claim(t);
  if (!a)
    return -1;
  a->gen = gen, a->abs_slot = act_abs, a->csum = csum, a->size = size;
  r5mb_tx_post(t, t_active, sizeof *a, gen);
  return 0;
}
static inline int r5s1_publish_pc(r5mb_tx_t *t, const r5c_pccfg_t *c, uint32_t act_abs)
{
  return r5s1_publish(t, R5C_T_PCCFG_CHUNK, R5C_T_PCCFG_ACTIVE, c, sizeof *c, c->gen, c->csum, act_abs);
}
static inline int r5s1_publish_ul(r5mb_tx_t *t, const r5c_ulcfg_t *c, uint32_t act_abs)
{
  return r5s1_publish(t, R5C_T_ULCFG_CHUNK, R5C_T_ULCFG_ACTIVE, c, sizeof *c, c->gen, c->csum, act_abs);
}
static inline int r5s1_post_part(r5mb_tx_t *t, const r5c_ucipart_t *a)
{
  void *b = r5mb_tx_claim(t);
  if (!b)
    return -1;
  memcpy(b, a, sizeof *a);
  r5mb_tx_post(t, R5C_T_UCIPART, sizeof *a, ((uint32_t)a->frame & 1023u) * 20u + (uint32_t)a->slot);
  return 0;
}

#ifdef R5S1_PCLEARN
/* ------------------------------------------------------------------ the A53 learner: RECLOG_PC records in record
  order -> generations to publish; per slot the generation in force BEFORE it and the learner's verdict on it */
#include "ue_fab_reclog.h"
#include "ue_fab_pclog_rec.h"
typedef struct {
  r5c_pc_t *st;
  uint32_t gen, have;
  r5c_pccfg_t pub;                 /* the newest generation (valid when n_pub moved) */
  uint64_t n_pub, n_snap, n_snap_bad, n_slots, n_trunc, n_exact;
} r5s1_pcl_t;
typedef struct {
  uint32_t a20, gen_before, nw;    /* nw: the glue's words */
  int32_t verdict, pred, trunc;    /* pred: r5c_pc_learn (1 exact with the templates before this slot) */
  uint32_t hash;                   /* r5s1_pc_hash of the glue's words (tag word as 0) */
  uint32_t tag;                    /* the glue's tag (information) */
} r5s1_pcref_t;
static inline void r5s1_pcl_init(r5s1_pcl_t *l, r5c_pc_t *st) { memset(l, 0, sizeof *l); l->st = st; }
static inline void r5s1_pcl_mkpub(r5s1_pcl_t *l)
{
  l->pub = *r5c_pc_cfg(l->st);
  l->pub.magic = R5C_PC_MAGIC, l->pub.ver = R5C_PC_VER, l->pub.gen = ++l->gen, l->pub.csum = r5c_pccfg_csum(&l->pub);
  l->n_pub++;
}
/* RL_T_PCCFG payload -> 1 = a new generation in l->pub */
static inline int r5s1_pcl_snap(r5s1_pcl_t *l, const uint8_t *p)
{
  r5c_pccfg_t s;
  memcpy(&s, p, sizeof s);
  if (s.magic != R5C_PC_MAGIC || s.csum != r5c_pccfg_csum(&s)) { l->n_snap_bad++; return 0; }
  l->n_snap++;
  const int ch = r5c_pc_resnap(l->st, &s);
  if (ch == 1 || !l->have) { l->have = 1; r5s1_pcl_mkpub(l); return 1; }
  return 0;
}
/* RL_T_PDCCH payload of (frame, slot) -> the reference record; returns 1 = a new generation in l->pub */
static inline int r5s1_pcl_slot(r5s1_pcl_t *l, int frame, int slot, const uint8_t *p, uint32_t plen, r5s1_pcref_t *ref)
{
  static r5c_pcrel_t rel[64];
  static uint32_t w[R5C_PC_MAXW];
  rl_pc_t pc;
  memcpy(&pc, p, sizeof pc);
  const uint8_t *q = p + sizeof pc, *e = p + plen;
  const int n = pc.n_rel;
  for (int k = 0; k < n && k < 64; k++) {
    rl_pcent_t en;
    memcpy(&en, q, sizeof en);
    q += sizeof en;
    memset(&rel[k], 0, sizeof rel[k]);
    rel[k].s = en.s, rel[k].ncand = en.ncand;
    for (int c = 0; c < en.ncand; c++) {
      uint32_t v;
      memcpy(&v, q, 4);
      q += 4;
      if (c < R5C_PC_MAXCAND) rel[k].L[c] = (uint8_t)(v >> 16), rel[k].CCE[c] = (uint16_t)v;
    }
  }
  const int nw = pc.nw < R5C_PC_MAXW ? pc.nw : R5C_PC_MAXW;
  if (q + 4 * nw > e) return -1;
  memcpy(w, q, (size_t)nw * 4);
  memset(ref, 0, sizeof *ref);
  ref->a20 = ((uint32_t)frame & 1023u) * 20u + (uint32_t)slot, ref->gen_before = l->have ? l->gen : 0, ref->nw = (uint32_t)nw;
  ref->verdict = pc.verdict, ref->hash = r5s1_pc_hash(w, nw), ref->tag = pc.tag, ref->trunc = n != pc.n_ss;
  ref->pred = -9;
  l->n_slots++;
  if (ref->trunc) { l->n_trunc++; return 0; }
  if (!l->have) return 0;
  int changed = 0;
  ref->pred = r5c_pc_learn(l->st, frame, slot, rel, n, &changed);
  l->n_exact += ref->pred == 1;
  if (changed) { r5s1_pcl_mkpub(l); return 1; }
  return 0;
}
#endif
#endif
