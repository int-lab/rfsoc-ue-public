/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s1_cmp.h: Comparison of the R5's PDCCH / PUCCH jobs with the A53's.
 */
/* PDCCH (R5 post r5s1_pc_shd_t vs the glue's RL_T_PDCCH job through the A53 learner, r5s1_pcref_t), keyed by the slot (a20):
 *   equal          nw, verdict and the word hash (tag word as 0) equal, the R5 used the generation in force before the slot
 *   other          a real difference (the gate: 0)
 *   gen_lag        the R5 used another generation than the one in force before this slot (the A53 publishes 20-60 ms after OAI
 *                  changed: the RECLOG lag) - NAMED
 *   learn          the A53 learner itself could not have predicted this slot (pred != 1: a template learned / changed
 *                  / the record truncated) - NAMED
 *   r5_refused     the R5 refused (no configuration yet / scope / template missing) - NAMED (the A53's path serves the slot)
 *   a53_only       the A53 logged a job, no R5 post (before attach, SHD2 full) - NAMED
 *   r5_only        the R5 built a job, the A53 logged none (RECLOG off / lagging / dropped) - NAMED; empty_both = R5 0 words and
 *                  no A53 job (no search space in the slot) is counted apart */
#ifndef R5S1_CMP_H
#define R5S1_CMP_H
#include <stdint.h>
#include <string.h>
#include "r5s1_page.h"

#define R5S1_PCMP_N 1024u
enum { R5S1_PC_EQUAL = 0, R5S1_PC_OTHER, R5S1_PC_GEN_LAG, R5S1_PC_LEARN, R5S1_PC_R5_REFUSED, R5S1_PC_A53_ONLY, R5S1_PC_R5_ONLY,
       R5S1_PC_EMPTY_BOTH, R5S1_PC_N };
static const char *const r5s1_pc_names[R5S1_PC_N] = {"equal", "other", "gen_lag", "learn", "r5_refused", "a53_only", "r5_only",
                                                     "empty_both"};
typedef struct {
  uint32_t a20, gen_before, nw;
  int32_t verdict, pred, trunc;
  uint32_t hash, tag;
} r5s1_pcref_c_t; /* = r5s1_pcref_t of r5s1_pub.h (32 B, same order) */
_Static_assert(sizeof(r5s1_pcref_c_t) == 32, "pcref");
typedef struct {
  struct {
    uint32_t a20, have_r5, have_a, done;
    r5s1_pc_shd_t r;
    r5s1_pcref_c_t a;
  } e[R5S1_PCMP_N];
  uint64_t c[R5S1_PC_N], n_r5, n_a;
  uint32_t first_other[8];
} r5s1_pcmp_t;

static inline void r5s1_pcmp_init(r5s1_pcmp_t *c)
{
  memset(c, 0, sizeof *c);
  for (uint32_t i = 0; i < R5S1_PCMP_N; i++) c->e[i].a20 = 0xFFFFFFFFu;
}
static inline void r5s1_pcmp_close(r5s1_pcmp_t *c, uint32_t i)
{
  if (c->e[i].a20 == 0xFFFFFFFFu || c->e[i].done) return;
  const int hr = c->e[i].have_r5, ha = c->e[i].have_a;
  const r5s1_pc_shd_t *r = &c->e[i].r;
  const r5s1_pcref_c_t *a = &c->e[i].a;
  int k;
  if (!hr && !ha) return;
  if (hr && !ha) k = r->is.nw == 0 ? R5S1_PC_EMPTY_BOTH : r->is.nw < 0 ? R5S1_PC_R5_REFUSED : R5S1_PC_R5_ONLY;
  else if (!hr) k = R5S1_PC_A53_ONLY;
  else if (r->is.nw < 0) k = R5S1_PC_R5_REFUSED;
  else if (r->is.gen != a->gen_before) k = R5S1_PC_GEN_LAG;
  else if (a->pred != 1) k = R5S1_PC_LEARN;
  else if ((uint32_t)r->is.nw == a->nw && r->is.verdict == a->verdict && r->is.hash == a->hash) k = R5S1_PC_EQUAL;
  else {
    k = R5S1_PC_OTHER;
    if (c->c[R5S1_PC_OTHER] < 8) c->first_other[c->c[R5S1_PC_OTHER]] = c->e[i].a20;
  }
  c->c[k]++;
  c->e[i].done = 1;
}
static inline uint32_t r5s1_pcmp_slot(r5s1_pcmp_t *c, uint32_t a20)
{
  const uint32_t i = a20 % R5S1_PCMP_N;
  if (c->e[i].a20 != a20) {
    r5s1_pcmp_close(c, i);
    memset(&c->e[i], 0, sizeof c->e[i]);
    c->e[i].a20 = a20;
  }
  return i;
}
static inline void r5s1_pcmp_r5(r5s1_pcmp_t *c, const r5s1_pc_shd_t *r)
{
  const uint32_t i = r5s1_pcmp_slot(c, r->a20);
  c->e[i].r = *r, c->e[i].have_r5 = 1, c->n_r5++;
  if (c->e[i].have_a) r5s1_pcmp_close(c, i);
}
static inline void r5s1_pcmp_a53(r5s1_pcmp_t *c, const void *ref32)
{
  r5s1_pcref_c_t a;
  memcpy(&a, ref32, sizeof a);
  const uint32_t i = r5s1_pcmp_slot(c, a.a20);
  c->e[i].a = a, c->e[i].have_a = 1, c->n_a++;
  if (c->e[i].have_r5) r5s1_pcmp_close(c, i);
}
static inline void r5s1_pcmp_flush(r5s1_pcmp_t *c)
{
  for (uint32_t i = 0; i < R5S1_PCMP_N; i++) { r5s1_pcmp_close(c, i); c->e[i].a20 = 0xFFFFFFFFu; }
}
/* the R5-only class is decided only when the A53 side had its chance: an entry whose slot the RECLOG has passed. The
  agent closes entries older than the newest A53 slot by more than 100 slots (r5s1_pcmp_age) */
static inline void r5s1_pcmp_age(r5s1_pcmp_t *c, uint32_t a20_newest)
{
  for (uint32_t i = 0; i < R5S1_PCMP_N; i++)
    if (c->e[i].a20 != 0xFFFFFFFFu && !c->e[i].done && ((a20_newest + 20480u - c->e[i].a20) % 20480u) > 100u
        && ((a20_newest + 20480u - c->e[i].a20) % 20480u) < 10240u)
      r5s1_pcmp_close(c, i);
}

/* the R5's value 0. Returns 0 equal, 1 equal up to STALE, 2 different. */
static inline int r5s1_k1_ref_cmp(const r5c_k1_out_t *o0, const r5c_k1_out_t *o1)
{
  r5c_k1_out_t oc = *o0;
  int st = 0;
  for (int i = 0; i < oc.n_pdu && i < o1->n_pdu; i++) {
    r5c_pucch_t *x = &oc.pdu[i];
    const r5c_pucch_t *y = &o1->pdu[i];
#define R5S1_ST(fl) if (x->fl != y->fl && y->fl == 0) x->fl = 0, st++;
    if (y->format_type == 0) { R5S1_ST(n_bit) R5S1_ST(payload) R5S1_ST(time_domain_occ_idx) R5S1_ST(dmrs_scrambling_id) R5S1_ST(data_scrambling_id) }
    if (y->format_type == 2) { R5S1_ST(initial_cyclic_shift) R5S1_ST(mcs) R5S1_ST(time_domain_occ_idx) }
    R5S1_ST(add_dmrs_flag) R5S1_ST(pi_2bpsk) R5S1_ST(dmrs_cyclic_shift) R5S1_ST(pre_dft_occ_idx) R5S1_ST(pre_dft_occ_len)
#undef R5S1_ST
    if (i == 0 && oc.nw > 4 && o1->nw == oc.nw) {
      uint64_t m0 = 0, m2 = 0;
      if (y->format_type == 0) m0 = 0x1Full << 29 | 7ull << 26, m2 = 0xFFFFFFFFull;
      if (y->format_type == 2) m0 = 0xFull << 18 | 0xFull << 22 | 7ull << 26;
      if ((oc.w[2] ^ o1->w[2]) & m0 && !(o1->w[2] & m0 & (oc.w[2] ^ o1->w[2]))) oc.w[2] = (oc.w[2] & ~m0) | (o1->w[2] & m0), st++;
      if ((oc.w[4] ^ o1->w[4]) & m2 && !(o1->w[4] & m2 & (oc.w[4] ^ o1->w[4]))) oc.w[4] = (oc.w[4] & ~m2) | (o1->w[4] & m2), st++;
    }
  }
  oc.log_w = o1->log_w, oc.log_e = o1->log_e;
  if (memcmp(&oc, o1, sizeof oc)) return 2;
  return st ? 1 : 0;
}
/* ------------------------------------------------------------------ K1 LIVE (agent): the R5's K1 posts vs the A53's RL_T_PUCCH
   records (UE_FAB_DL_RECLOG_K1, glue knob), keyed by the occasion slot. OAI's PDU is compared field by field:
     equal        every field equal (STALE fields: OAI's reused PDU memory where the R5 has 0; HOSTDECIDED with F-ACK off: the
                  F0 mcs and the payload's HARQ-ACK bits carry the A53's decoded values, the R5's are the fabric's at bind time)
     other        a real difference (the gate: 0)
     sr_csi       the A53's PUCCH carries SR / CSI bits the R5 did not have (no UCIPART: the agent reads the A53's part 20-60 ms
                  late) - NAMED
     r5_refused   the R5 refused / OAI's code asserted on the R5 - NAMED
     a53_only     an A53 PUCCH, no R5 post (an SR / CSI-only PUCCH, or the R5 did not see the DCI) - NAMED
     r5_only      an R5 PUCCH, no A53 record (OAI missed the PDCCH, RECLOG drop) - NAMED (counted against the fabric DCI stream) */
#ifdef UE_FAB_K1LOG_REC_H
enum { R5S1_K1_EQUAL = 0, R5S1_K1_OTHER, R5S1_K1_SR_CSI, R5S1_K1_R5_REFUSED, R5S1_K1_A53_ONLY, R5S1_K1_R5_ONLY, R5S1_K1_N };
static const char *const r5s1_k1_names[R5S1_K1_N] = {"equal", "other", "sr_csi", "r5_refused", "a53_only", "r5_only"};
typedef struct {
  struct {
    uint32_t a20, have_r5, have_a, done;
    r5s1_k1_shd_t r;
    rl_pucch_t a;
  } e[R5S1_PCMP_N];
  uint64_t c[R5S1_K1_N], n_r5, n_a, n_stale, n_hostdec;
  uint32_t first_other[8];
} r5s1_k1cmp_t;
static inline void r5s1_k1cmp_init(r5s1_k1cmp_t *c)
{
  memset(c, 0, sizeof *c);
  for (uint32_t i = 0; i < R5S1_PCMP_N; i++) c->e[i].a20 = 0xFFFFFFFFu;
}
static inline void r5s1_k1cmp_close(r5s1_k1cmp_t *c, uint32_t i)
{
  if (c->e[i].a20 == 0xFFFFFFFFu || c->e[i].done || (!c->e[i].have_r5 && !c->e[i].have_a)) return;
  const r5s1_k1_shd_t *r = &c->e[i].r;
  const rl_pucch_t *a = &c->e[i].a;
  const int r5_pucch = c->e[i].have_r5 && r->n_pdu > 0 && (r->rc == R5C_K1_UCI || r->rc == R5C_K1_NONE);
  int k;
  if (c->e[i].have_r5 && (r->rc == R5C_K1_REFUSE || r->rc == R5C_K1_ASSERT || r->rc == R5C_K1_NO_CFG)) k = R5S1_K1_R5_REFUSED;
  else if (!c->e[i].have_a) k = r5_pucch ? R5S1_K1_R5_ONLY : R5S1_K1_EQUAL; /* both without a PUCCH */
  else if (!r5_pucch) k = R5S1_K1_A53_ONLY;
  else {
    r5c_pucch_t x = a->pdu0;
    const r5c_pucch_t *y = &r->pdu0;
    int st = 0;
#define K1ST(fl) if (x.fl != y->fl && y->fl == 0) x.fl = 0, st++;
    if (y->format_type == 0) { K1ST(n_bit) K1ST(payload) K1ST(time_domain_occ_idx) K1ST(dmrs_scrambling_id) K1ST(data_scrambling_id) }
    if (y->format_type == 2) { K1ST(initial_cyclic_shift) K1ST(mcs) K1ST(time_domain_occ_idx) }
    K1ST(add_dmrs_flag) K1ST(pi_2bpsk) K1ST(dmrs_cyclic_shift) K1ST(pre_dft_occ_idx) K1ST(pre_dft_occ_len)
#undef K1ST
    c->n_stale += st > 0;
    const int sr_csi = !r->part_used && (x.format_type != y->format_type || x.n_bit > y->n_bit || x.prb_start != y->prb_start);
    if (sr_csi) k = R5S1_K1_SR_CSI;
    else {
      /* HOSTDECIDED: the values of the HARQ-ACK bits (F0: the mcs cyclic shift; F2: the payload's low n_harq bits) */
      const uint64_t hm = r->n_harq > 0 && r->n_harq < 64 ? ((1ull << r->n_harq) - 1u) : 0;
      if (y->format_type == 0 && x.mcs != y->mcs) x.mcs = y->mcs, c->n_hostdec++;
      if ((x.payload ^ y->payload) & hm) x.payload = (x.payload & ~hm) | (y->payload & hm), c->n_hostdec++;
      if (y->format_type == 0) x.payload = y->payload; /* F0 has no payload on air: the bits are the mcs shift */
      x.pad = y->pad;
      k = memcmp(&x, y, sizeof x) ? R5S1_K1_OTHER : R5S1_K1_EQUAL;
      if (k == R5S1_K1_OTHER && c->c[R5S1_K1_OTHER] < 8) c->first_other[c->c[R5S1_K1_OTHER]] = c->e[i].a20;
    }
  }
  c->c[k]++;
  c->e[i].done = 1;
}
static inline uint32_t r5s1_k1cmp_slot(r5s1_k1cmp_t *c, uint32_t a20)
{
  const uint32_t i = a20 % R5S1_PCMP_N;
  if (c->e[i].a20 != a20) { r5s1_k1cmp_close(c, i); memset(&c->e[i], 0, sizeof c->e[i]); c->e[i].a20 = a20; }
  return i;
}
static inline void r5s1_k1cmp_r5(r5s1_k1cmp_t *c, const r5s1_k1_shd_t *r)
{
  const uint32_t i = r5s1_k1cmp_slot(c, (uint32_t)r->frame * 20u + r->slot);
  c->e[i].r = *r, c->e[i].have_r5 = 1, c->n_r5++;
  if (c->e[i].have_a) r5s1_k1cmp_close(c, i);
}
static inline void r5s1_k1cmp_a53(r5s1_k1cmp_t *c, uint32_t a20, const rl_pucch_t *a)
{
  const uint32_t i = r5s1_k1cmp_slot(c, a20);
  c->e[i].a = *a, c->e[i].have_a = 1, c->n_a++;
  if (c->e[i].have_r5) r5s1_k1cmp_close(c, i);
}
static inline void r5s1_k1cmp_age(r5s1_k1cmp_t *c, uint32_t a20_newest)
{
  for (uint32_t i = 0; i < R5S1_PCMP_N; i++) {
    const uint32_t d = (a20_newest + 20480u - c->e[i].a20) % 20480u;
    if (c->e[i].a20 != 0xFFFFFFFFu && !c->e[i].done && d > 100u && d < 10240u) r5s1_k1cmp_close(c, i);
  }
}
static inline void r5s1_k1cmp_flush(r5s1_k1cmp_t *c)
{
  for (uint32_t i = 0; i < R5S1_PCMP_N; i++) { r5s1_k1cmp_close(c, i); c->e[i].a20 = 0xFFFFFFFFu; }
}
#endif
#endif
