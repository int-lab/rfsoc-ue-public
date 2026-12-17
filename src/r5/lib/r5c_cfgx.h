/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_cfgx.h: Transfers a configuration record in chunks over the A53 -> R5 ring.
 */
/* Header-only, A53 / R5 / x86.
 *
 * A53: r5c_cfg_publish() posts all chunks then CFG_ACTIVE; a full CTL ring returns -1 BEFORE anything is posted (the caller
 * retries later: the CTL rule "bounded wait then retry, never dropped"); the R5 never sees half a generation as active.
 * R5:  r5c_cfg_rx() takes CTL messages; chunks of a newer generation restart the assembly; CFG_ACTIVE is accepted only when
 * every byte of that generation arrived and the config's own checksum / magic / size hold (else counted, the old config
 * stays); r5c_cfg_tick(abs_slot) applies a pending generation at its activation slot (r5c_dci_apply_cfg) - a DCI of an
 * earlier slot is decided with the old one. Wrap-safe slot compare (32-bit absolute slots). */
#ifndef R5C_CFGX_H
#define R5C_CFGX_H
#include <stdint.h>
#include <string.h>
#include "r5c_dlcfg.h"
#include "r5c_msg.h"

#define R5C_CFG_CHUNK 32u
typedef struct {
  uint32_t gen;
  uint16_t off, len;
  uint8_t data[R5C_CFG_CHUNK];
} r5c_cfg_chunk_t; /* 40 B = the CTL box payload (64 - 24) */
typedef struct {
  uint32_t gen, abs_slot, csum, size;
} r5c_cfg_active_t;
_Static_assert(sizeof(r5c_cfg_chunk_t) == 40, "r5c_cfg_chunk_t");
#define R5C_CFG_NCHUNK ((sizeof(r5c_dlcfg_t) + R5C_CFG_CHUNK - 1) / R5C_CFG_CHUNK)

/* free boxes of a TX ring (producer view) */
static inline uint32_t r5c_tx_free(r5mb_tx_t *t)
{
  t->c_cache = t->h->cons;
  R5MB_RMB();
  return t->n - (t->p - t->c_cache);
}
/* A53: 0 = posted (all chunks + CFG_ACTIVE), -1 = not enough free boxes (nothing posted, retry) */
static inline int r5c_cfg_publish(r5mb_tx_t *t, const r5c_dlcfg_t *c, uint32_t act_abs_slot)
{
  if (r5c_tx_free(t) < R5C_CFG_NCHUNK + 1)
    return -1;
  const uint8_t *b = (const uint8_t *)c;
  for (uint32_t o = 0; o < sizeof(*c); o += R5C_CFG_CHUNK) {
    r5c_cfg_chunk_t *k = (r5c_cfg_chunk_t *)r5mb_tx_claim(t);
    if (!k)
      return -1; /* cannot happen after the free check (single producer) */
    k->gen = c->gen, k->off = (uint16_t)o, k->len = (uint16_t)(sizeof(*c) - o < R5C_CFG_CHUNK ? sizeof(*c) - o : R5C_CFG_CHUNK);
    memcpy(k->data, b + o, k->len);
    r5mb_tx_post(t, R5C_T_CELLCFG, sizeof(*k), c->gen);
  }
  r5c_cfg_active_t *a = (r5c_cfg_active_t *)r5mb_tx_claim(t);
  if (!a)
    return -1;
  a->gen = c->gen, a->abs_slot = act_abs_slot, a->csum = c->csum, a->size = sizeof(*c);
  r5mb_tx_post(t, R5C_T_CFG_ACTIVE, sizeof(*a), c->gen);
  return 0;
}

typedef struct {
  r5c_dlcfg_t asm_;            /* the generation being assembled */
  uint32_t asm_gen, asm_have;  /* bytes received (chunks are disjoint and posted once) */
  r5c_dlcfg_t pend;            /* accepted, waiting for its slot */
  uint32_t pend_slot, pend_on;
  uint32_t cur_gen;            /* applied */
  uint32_t n_chunk, n_restart, n_active, n_reject, n_applied, n_apply_fail, n_bad_box, n_other, n_superseded;
} r5c_cfg_rx_t;

/* R5: one CTL message (type, payload) -> 1 = a generation accepted (pending its slot) */
static inline int r5c_cfg_msg(r5c_cfg_rx_t *s, unsigned type, const void *p, int len)
{
  if (type == R5C_T_CELLCFG && len == (int)sizeof(r5c_cfg_chunk_t)) {
    const r5c_cfg_chunk_t *k = (const r5c_cfg_chunk_t *)p;
    if (k->gen != s->asm_gen) {
      if (s->asm_have)
        s->n_restart++;
      s->asm_gen = k->gen, s->asm_have = 0;
    }
    if (k->len > R5C_CFG_CHUNK || (uint32_t)k->off + k->len > sizeof(s->asm_)) {
      s->n_reject++;
      return 0;
    }
    memcpy((uint8_t *)&s->asm_ + k->off, k->data, k->len);
    s->asm_have += k->len;
    s->n_chunk++;
    return 0;
  }
  if (type == R5C_T_CFG_ACTIVE && len == (int)sizeof(r5c_cfg_active_t)) {
    const r5c_cfg_active_t *a = (const r5c_cfg_active_t *)p;
    s->n_active++;
    if (a->gen != s->asm_gen ||
        s->asm_have != sizeof(s->asm_) ||
        a->size != sizeof(s->asm_) || s->asm_.gen != a->gen
        || s->asm_.magic != R5C_DLCFG_MAGIC || s->asm_.size != sizeof(s->asm_) || s->asm_.csum != a->csum
        || r5c_dlcfg_csum(&s->asm_) != a->csum
       ) {
      s->n_reject++;
      s->asm_have = 0;
      return 0;
    }
    if (s->pend_on)
      s->n_superseded++; /* the newest accepted generation wins (the A53 re-publishes after every change) */
    s->pend = s->asm_, s->pend_slot = a->abs_slot, s->pend_on = 1;
    s->asm_have = 0;
    return 1;
  }
  s->n_other++;
  return 0;
}
/* R5, at every slot (strobe) before its DCIs: apply a pending generation whose slot has come; returns the applied gen (0: none) */
static inline uint32_t r5c_cfg_tick(r5c_cfg_rx_t *s, uint32_t abs_slot, int (*apply)(const r5c_dlcfg_t *))
{
  if (!s->pend_on || (int32_t)(abs_slot - s->pend_slot) < 0)
    return 0;
  s->pend_on = 0;
  if (apply(&s->pend)) {
    s->n_apply_fail++;
    return 0;
  }
  s->cur_gen = s->pend.gen;
  s->n_applied++;
  return s->cur_gen;
}
/* R5: drain the CTL ring into the assembler (other message types are returned to the caller through 'other' when set) */
static inline int r5c_cfg_rx(r5c_cfg_rx_t *s, r5mb_rx_t *r)
{
  int acc = 0;
  for (;;) {
    r5mb_msg_hdr_t h;
    uint8_t pl[64];
    const int n = r5mb_rx_take(r, &h, pl, sizeof(pl));
    if (n == -1)
      break;
    if (n == -2) {
      s->n_bad_box++; /* a torn box: its generation misses a chunk -> its CFG_ACTIVE is rejected (asm_have short) */
      continue;
    }
    acc += r5c_cfg_msg(s, h.type, pl, n);
  }
  return acc;
}
#endif
