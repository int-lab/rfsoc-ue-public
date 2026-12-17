/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u9_words.h: The output buffer type every job compiler writes into.
 */
/* the one output type every host job compiler writes into (transport-agnostic).
 * How the words travel is NOT this library's business: the transport (ue_fab.c + plugin 2.0) packs a u9w_buf_t into
 * its wire format. The buffer is caller-owned with a fixed capacity: no allocation on the slot path. */
#ifndef U9_WORDS_H
#define U9_WORDS_H
#include <stdint.h>

typedef struct {
  uint64_t w;
  uint8_t last; /* TLAST of the fabric stream: 1 on the last word of a descriptor */
} u9w_t;

typedef struct {
  u9w_t *v;
  int n;        /* words written */
  int cap;      /* capacity of v */
  int overflow; /* set when a push did not fit (the stream is then unusable) */
} u9w_buf_t;

static inline void u9w_init(u9w_buf_t *b, u9w_t *store, int cap)
{
  b->v = store;
  b->n = 0;
  b->cap = cap;
  b->overflow = 0;
}

static inline void u9w_push(u9w_buf_t *b, uint64_t w, int last)
{
  if (b->n >= b->cap) {
    b->overflow = 1;
    return;
  }
  b->v[b->n].w = w;
  b->v[b->n].last = (uint8_t)(last != 0);
  b->n++;
}

/* field packer: v must fit in [hi:lo]; returns 0 when it does not (the caller rejects: never truncate silently) */
static inline int u9_fit(uint64_t v, int hi, int lo)
{
  const int n = hi - lo + 1;
  return n >= 64 || v < (1ull << n);
}
static inline uint64_t u9_f(uint64_t v, int lo)
{
  return v << lo;
}
#endif
