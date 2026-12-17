/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s4_dmir.h: The R5's copy of the latest DCI records, a fallback when the A53's own copy is late.
 */
#ifndef R5S4_DMIR_H
#define R5S4_DMIR_H
#include <stdint.h>

#define R5S4_DMIR_OFF 0x13000u          /* carve-out offset of the header */
#define R5S4_DMIR_HDR 0x100u
#define R5S4_DMIR_N 64u                 /* entries (a20 % 64) */
#define R5S4_DMIR_W (10u * 16u + 8u)
#define R5S4_DMIR_EH 8u                 /* entry header words */
#define R5S4_DMIR_EB (4u * (R5S4_DMIR_EH + R5S4_DMIR_W)) /* 704 B */
#define R5S4_DMIR_ENT_OFF (R5S4_DMIR_OFF + R5S4_DMIR_HDR)
#define R5S4_DMIR_END (R5S4_DMIR_ENT_OFF + R5S4_DMIR_N * R5S4_DMIR_EB) /* 0x1E100 */
#define R5S4_DMIR_MAGIC 0x524D4434u     /* "4DMR" */
#define R5S4_DMIR_VERSION 1u
#define R5S4_A20 20480u

enum { R5S4_DM_NONE = 0, R5S4_DM_BUSY = 1, R5S4_DM_DONE = 2 };
static inline uint32_t r5s4_dm_w0(uint32_t st, uint32_t gen, uint32_t a20) { return st << 30 | (gen & 0x7FFFu) << 15 | (a20 & 0x7FFFu); }
static inline uint32_t r5s4_dm_st(uint32_t w0) { return w0 >> 30; }
static inline uint32_t r5s4_dm_a20(uint32_t w0) { return w0 & 0x7FFFu; }

typedef struct {
  /* line 0: the R5 at init (magic last) */
  volatile uint32_t magic, version, n, wmax, ent_off, ent_bytes, boot_id, hdr_bytes;
  uint32_t pad0[8];
  /* line 1: the R5 only */
  volatile uint32_t hb_t_lo, hb_t_hi;   /* r5mb_now() at the R5's last main-loop pass of r5s2 (r5s4_dmir_hb) */
  volatile uint32_t hb;                 /* +1 per r5s4_dmir_hb */
  volatile uint32_t puts, big, bad;     /* groups mirrored; groups > R5S4_DMIR_W words (never: the core caps them); a20 out of range */
  volatile uint32_t last_a20, last_abs;
  uint32_t pad1[8];
  uint32_t pad2[32];
} r5s4_dmir_hdr_t;
_Static_assert(sizeof(r5s4_dmir_hdr_t) == R5S4_DMIR_HDR, "dmir header");

typedef struct {
  volatile uint32_t w0;                 /* state | gen | a20 (seqlock word) */
  volatile uint32_t abs;                /* the R5's absolute slot */
  volatile uint32_t boot;               /* = the r5s2 header's boot_id of the R5 that wrote it */
  volatile uint32_t nw;                 /* raw words (8 + 16 x DCIs) */
  volatile uint32_t t_lo, t_hi;         /* r5mb_now() when the R5 had the group (ring-R frame seen) */
  volatile uint32_t t_put_lo;           /* reserved (0) */
  volatile uint32_t sum;                /* FNV-1a of the words (information; the seqlock decides torn) */
  volatile uint32_t w[R5S4_DMIR_W];
} r5s4_dmir_ent_t;
_Static_assert(sizeof(r5s4_dmir_ent_t) == R5S4_DMIR_EB, "dmir entry");
_Static_assert(R5S4_DMIR_END <= 0x20000u, "the mirror stays inside the S0 page (the S1 extension starts at 0x20000)");

#ifndef R5S4_DMIR_A53_ONLY
/* the R5 side */
void r5s4_dmir_init(void *shm, uint32_t boot_id);
void r5s4_dmir_put(uint32_t a20, uint32_t abs, const uint32_t *w, int nw, uint64_t t_seen);
void r5s4_dmir_hb(uint64_t now);
#endif
#endif
