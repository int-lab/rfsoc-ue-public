/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5u2.h: Library of the uplink staging area shared by the A53 and the R5: rings, check words, releases.
 */
#ifndef R5U2_H
#define R5U2_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "ue_ulgrant.h"

#ifdef __cplusplus
extern "C" {
#endif
void r5u2_pack_verb(const fp_cfg_t *cfg, fp_state_t *s, const fp_mem_t *m, const fp_dec_t *d, uint8_t *tb, fp_pack_t *p);
void r5u2_release_verb(fp_state_t *s, const fp_pack_t *p);
void r5u2_phr_bytes_verb(int pc, int t, uint8_t *ph, uint8_t *pcmax_b);
void r5u2_pack_fast(const fp_cfg_t *cfg, fp_state_t *s, const fp_mem_t *m, const fp_dec_t *d, uint8_t *tb, fp_pack_t *p);
void r5u2_release_fast(fp_state_t *s, const fp_pack_t *p);
void r5u2_phr_bytes_fast(int pc, int t, uint8_t *ph, uint8_t *pcmax_b);
uint32_t r5u2_crc32(const uint8_t *b, uint32_t n);
#ifdef __cplusplus
}
#endif
#ifdef R5U2_USE_VERB
#define R5U2_PACK r5u2_pack_verb
#define R5U2_RELEASE r5u2_release_verb
#else
#define R5U2_PACK r5u2_pack_fast
#define R5U2_RELEASE r5u2_release_fast
#endif

/* ------------------------------------------------------------------ barriers + cache hooks. R5 (ARMv7-R): dmb orders
 * its loads; dsb before a publishing store. A53 (AArch64, the glue): payload + entry + control buffer cleaned to PoC
 * (dc cvac per 64-B line), dsb sy, then the index store. On a coherent host the clean is a no-op. A CACHEABLE staging
 * variant must define R5U2_R5_INV as an invalidate by range (dc imvac equivalent: mcr p15 c7 c6 1) or a stale line
 * never heals (3 retries -> gap). The R5 block is Normal-NC on both sides -> R5U2_A53_INV no-op (a cacheable A53
 * mapping must define it as dc ivac by range before every read of the R5 block). */
#if defined(__arm__) || defined(__aarch64__)
#define R5U2_DMB() __asm__ volatile("dmb sy" ::: "memory")
#define R5U2_DSB() __asm__ volatile("dsb sy" ::: "memory")
#else
#define R5U2_DMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define R5U2_DSB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
#if defined(__aarch64__)
static inline void r5u2_a53_clean(const void *p, uint32_t n)
{
  uintptr_t a = (uintptr_t)p & ~(uintptr_t)63, e = (uintptr_t)p + n;
  for (; a < e; a += 64)
    __asm__ volatile("dc cvac, %0" ::"r"(a) : "memory");
}
#define R5U2_A53_CLEAN(p, n) r5u2_a53_clean((p), (n))
#else
#define R5U2_A53_CLEAN(p, n) ((void)(p), (void)(n))
#endif
#ifndef R5U2_R5_INV
#define R5U2_R5_INV(p, n) ((void)(p), (void)(n))
#endif
/* three import hooks for the R5's staging mirror (r5s6_ul2.c) */
#ifndef R5U2_IMP_BEGIN
#define R5U2_IMP_BEGIN(r, q, e) ((void)0)
#endif
#ifndef R5U2_IMP_CHK
#define R5U2_IMP_CHK(r, q, h, src, n) r5u2_chk_run((h), (src), (n))
#endif
#ifndef R5U2_IMP_DONE
#define R5U2_IMP_DONE(r, q, e) ((void)0)
#endif
#ifndef R5U2_A53_INV
#define R5U2_A53_INV(p, n) ((void)(p), (void)(n))
#endif
#define R5U2_LD32(x) (*(const volatile uint32_t *)&(x))
#define R5U2_ST32(x, v) (*(volatile uint32_t *)&(x) = (uint32_t)(v))
/* a no-op in the R5 build */
#ifndef R5U2_WORK
#define R5U2_WORK(n) ((void)(n))
#endif

/* ------------------------------------------------------------------ check word (multiplicative + xorshift per 32-bit word) */
static inline uint32_t r5u2_mix(uint32_t h, uint32_t w)
{
  h = (h ^ w) * 0x9E3779B1u;
  return h ^ (h >> 16);
}
typedef uint32_t __attribute__((may_alias, aligned(4))) r5u2_w32_t;
static inline uint32_t r5u2_chk_run(uint32_t h, const uint8_t *b, uint32_t n)
{
  uint32_t i = 0;
  R5U2_WORK(n);
  if (!((uintptr_t)b & 3u)) {
    const r5u2_w32_t *w = (const r5u2_w32_t *)(const void *)b;
    for (; i + 4 <= n; i += 4)
      h = r5u2_mix(h, w[i >> 2]);
  } else
    for (; i + 4 <= n; i += 4) {
      uint32_t w;
      __builtin_memcpy(&w, b + i, 4);
      h = r5u2_mix(h, w);
    }
  for (; i < n; i++)
    h = r5u2_mix(h, b[i]);
  return h;
}
static inline uint32_t r5u2_chk(const uint8_t *b, uint32_t n) { return r5u2_chk_run(0x811C9DC5u ^ n, b, n); }

/* ------------------------------------------------------------------ shared blocks
 * A53 block = written ONLY by the A53 (R5: read-only MPU region); R5 block = written ONLY by the R5 (its own RW region). */
#define R5U2_MAGIC 0x56334C55u /* "UL3V": v3 layout */
#define R5U2_QSIZE_HI (64u * 1024u)
#define R5U2_QSIZE_LO (256u * 1024u)
#define R5U2_NPID 16
#define R5U2_TB_MAX 27648
#define R5U2_NREP 64
#define R5U2_NDCI 64
#define R5U2_DH 8

typedef struct {     /* one staged RLC PDU (16 B) */
  uint32_t seq;
  uint16_t len;
  uint8_t lcid, lcg;
  uint32_t off;
  uint32_t chk;
} r5u2_ent_t;

typedef struct {     /* the A53's control words, double buffered: written into ctl[idx ^ 1], cleaned, dsb, then idx flips */
  uint32_t gen;
  uint32_t pub[2];
  int32_t lc_base[FP_MAX_LC];
  uint32_t phr_trig, bsrp_trig;
  uint32_t stg_epoch;
  uint32_t drop_to[2], drop_off[2];
  uint32_t harq_epoch;
  uint32_t inv_req;
  uint32_t ndi_on;
  uint32_t ndi_upto;             /* the DL slot (abs) up to which the A53 vouches for its DCI view (min(OAI processed, R5 dci_upto)) */
  uint32_t nd_last[R5U2_NPID];   /* 0 = none */
  uint32_t dl_last[R5U2_NPID];   /* 0 = none */
  uint32_t lc_gen;
  uint32_t chk;
} r5u2_ctl_t;

/* owner word of a TB: b31 valid, b30..24 HARQ epoch (7 bit; wraps after 128 epochs inside the 2^22-slot window: named), b23..0 TX slot */
#define R5U2_OWN(epoch, tx) (0x80000000u | (((uint32_t)(epoch) & 0x7Fu) << 24) | ((uint32_t)(tx) & 0xFFFFFFu))
#define R5U2_OWN_V(w) ((w) >> 31)
#define R5U2_OWN_E(w) (((w) >> 24) & 0x7Fu)
#define R5U2_OWN_T(w) ((w) & 0xFFFFFFu)
static inline int32_t r5u2_d24(uint32_t a, uint32_t b) { return (int32_t)((a - b) << 8) >> 8; }
static inline int r5u2_own_live(uint32_t w, uint32_t epoch, uint32_t now)
{
  return R5U2_OWN_V(w) && R5U2_OWN_E(w) == (epoch & 0x7Fu) && r5u2_d24(now, R5U2_OWN_T(w)) >= 0 &&
         r5u2_d24(now, R5U2_OWN_T(w)) < (1 << 22);
}

typedef struct {
  uint32_t magic, qsize[2];
  r5u2_ctl_t ctl[2];
  volatile uint32_t ctl_idx;
  r5u2_ent_t ent[2][FP_DIR];
  volatile uint32_t a53_tb[R5U2_NPID]; /* owner words of the A53 */
  volatile uint32_t ulw_req;           /* UQ1 0x16 writer token request: gen << 1 | (1 = the R5 writes 0x16) */
  volatile uint32_t r5_gen;            /* A change = fence: the R5 stops at its next check */
  volatile uint32_t stg_epoch_live;    /* = the newest stg_epoch (single word; the R5 checks it at the claim) */
  volatile uint32_t r5_tb_keep[R5U2_NPID]; /* its claim: a restarted R5's block is zeroed, but OAI's buffer must still lose to a TB the old R5 sent */
} r5u2_a53_t;

typedef struct {     /* counts as sent at take-back */
  uint32_t valid, tb_seq, pid, tx_abs, newtb, harq_epoch; /* newtb: a NEW TB (data or no-data) - its owner word counts at take-back */
  uint32_t base[2], map[2];        /* 32-bit seq of the plan's first entry per queue + the packer's map */
  uint32_t phr, phr_trig, bsr, bsrp_trig;
} r5u2_claim_t;

typedef struct {     /* two copies + an index (a dead R5 leaves one complete) */
  uint32_t seq;                    /* publish count of this R5 generation */
  uint32_t gen;                    /* the R5 generation that wrote it (r5_gen >> 1 at adopt) */
  uint32_t rel[2], smap[2];
  uint32_t phr_done, bsrp_done;
  uint32_t stg_epoch_ack, harq_epoch_ack, inv_ack;
  uint32_t stopped[2];
  r5u2_claim_t claim;
  uint32_t chk;
} r5u2_pst_t;

typedef struct {     /* one sent TB record (extra detail over the state) */
  uint32_t tb_seq, tx_abs;
  uint8_t pid, kind, bsr_type, bsr_lcg, bsr_idx, phr, ph, pcmax_b;
  uint32_t base[2], map[2], n_sdu, sdu_bytes, pad, tbs, chk, phr_trig, bsrp_trig;
} r5u2_rep_t;

enum { R5U2_C_NEW, R5U2_C_RETX, R5U2_C_RETX_NOTB, R5U2_C_NODATA, R5U2_C_IMPORT, R5U2_C_GAP, R5U2_C_TORN, R5U2_C_GEN,
       R5U2_C_OVERSIZE, R5U2_C_PID_RANGE, R5U2_C_CHK_RETRY, R5U2_C_NOTSENT, R5U2_C_RETX_A53, R5U2_C_RETX_TBS, R5U2_C_UNTRUSTED,
       R5U2_C_INV_ALL, R5U2_C_NDI_MISSED, R5U2_C_HOL, R5U2_C_WIN, R5U2_C_STG_DROP, R5U2_C_DCI, R5U2_C_HORIZON, R5U2_C_OWN_MISSED,
       R5U2_C_BUSY, R5U2_C_FENCED, R5U2_C_CLAIM_REF, R5U2_C_BG_SYNC, R5U2_C_SHADOW, R5U2_C_SHD_SKIP, R5U2_C_EPOCH_LATE,
       R5U2_C_N };

typedef struct {
  volatile uint32_t pst_idx;
  r5u2_pst_t pst[2];
  volatile uint32_t sseq;              /* seqlock over the TB records only (records are extras: a torn read costs detail) */
  uint32_t tb_seq;
  r5u2_rep_t rep[R5U2_NREP];
  volatile uint32_t r5_tb[R5U2_NPID];
  volatile uint32_t dci_seen[R5U2_NDCI];
  volatile uint32_t dci_pmask[R5U2_NDCI]; /* and the pids it saw in that slot */
  volatile uint32_t dci_upto;
  volatile uint32_t gen_ack;
  volatile uint32_t ulw_ack;
  volatile uint32_t ul_last_prod;
  volatile uint32_t hol[FP_MAX_LC];
  uint32_t cnt[R5U2_C_N];
} r5u2_r5_t;

static inline uint32_t r5u2_ent_chk(const r5u2_ent_t *e, const uint8_t *ring, uint32_t qsize)
{
  uint32_t h = 0x811C9DC5u;
  h = r5u2_mix(h, e->seq), h = r5u2_mix(h, (uint32_t)e->len | (uint32_t)e->lcid << 16 | (uint32_t)e->lcg << 24);
  h = r5u2_mix(h, e->off);
  const uint32_t a = qsize - e->off < e->len ? qsize - e->off : e->len;
  h = r5u2_chk_run(h, ring + e->off, a);
  if (e->len > a)
    h = r5u2_chk_run(h, ring, e->len - a);
  return h;
}
/* the same check word from the entry's SOURCE bytes (the A53's cached copy), split at a0 = the bytes before the
  ring's wrap - equal to r5u2_ent_chk over the ring (r5u2_chk_run mixes words by value: a word read aligned or via
  memcpy is the same word) */
static inline uint32_t r5u2_ent_chk_src(const r5u2_ent_t *e, const uint8_t *src, uint32_t a0)
{
  uint32_t h = 0x811C9DC5u;
  h = r5u2_mix(h, e->seq), h = r5u2_mix(h, (uint32_t)e->len | (uint32_t)e->lcid << 16 | (uint32_t)e->lcg << 24);
  h = r5u2_mix(h, e->off);
  h = r5u2_chk_run(h, src, a0);
  if (e->len > a0)
    h = r5u2_chk_run(h, src + a0, e->len - a0);
  return h;
}
/* the A53's staging write: 8-byte stores to an 8-aligned destination (volatile: exactly these stores reach the
  Normal-NC ring), then the tail bytes */
static inline void r5u2_a53_wr(uint8_t *dst, const uint8_t *src, uint32_t n)
{
  uint32_t i = 0;
  for (; i + 8u <= n; i += 8u) {
    uint64_t w;
    __builtin_memcpy(&w, src + i, 8);
    *(volatile uint64_t *)(void *)(dst + i) = w;
  }
  for (; i < n; i++)
    *(volatile uint8_t *)(dst + i) = src[i];
}
static inline uint32_t r5u2_ctl_chk(const r5u2_ctl_t *c) { return r5u2_chk((const uint8_t *)c, (uint32_t)offsetof(r5u2_ctl_t, chk)); }
static inline uint32_t r5u2_pst_chk(const r5u2_pst_t *p) { return r5u2_chk((const uint8_t *)p, (uint32_t)offsetof(r5u2_pst_t, chk)); }

/* ================================================================== A53 side (the glue; here: tests) */
typedef struct {
  r5u2_ctl_t c;
  uint32_t wr[2], used[2], rel[2];
  uint32_t smap[2];
  uint16_t mlen[2][FP_DIR];
  uint8_t mlcid[2][FP_DIR];
  uint32_t tb_seen, rep_gap, phr_done, bsrp_done, sseq_torn, bad_state, foreign, resyncs;
  uint32_t ulw_gen;
  uint32_t gen;
  uint32_t stopped_seen[2];
} r5u2_a53st_t;

static inline void r5u2_a53_init(r5u2_a53st_t *st, r5u2_a53_t *a, uint32_t qhi, uint32_t qlo, uint32_t seq0)
{
  memset(st, 0, sizeof *st);
  memset(a, 0, sizeof *a);
  a->magic = R5U2_MAGIC, a->qsize[0] = qhi, a->qsize[1] = qlo;
  for (int q = 0; q < 2; q++)
    st->c.pub[q] = st->rel[q] = st->c.drop_to[q] = seq0;
  st->gen = 1;
  a->r5_gen = st->gen << 1 | 1u; /* armed at gen 1 */
}

/* RLC re-establishment (the glue revokes + drains the R5 BEFORE this; the R5 also refuses a claim once stg_epoch_live moved) */
static inline void r5u2_a53_stg_drop(r5u2_a53st_t *st, r5u2_a53_t *a)
{
  st->c.stg_epoch++;
  for (int q = 0; q < 2; q++)
    st->c.drop_to[q] = st->c.pub[q], st->c.drop_off[q] = st->wr[q];
  R5U2_ST32(a->stg_epoch_live, st->c.stg_epoch);
  R5U2_A53_CLEAN((const void *)&a->stg_epoch_live, 4);
}

static inline int r5u2_a53_put(r5u2_a53st_t *st, r5u2_a53_t *a, uint8_t *ring, int q, uint8_t lcid, uint8_t lcg, const uint8_t *b,
                               uint16_t len)
{
  const uint32_t pl = (len + 7u) & ~7u, seq = st->c.pub[q], qs = a->qsize[q];
  if (len == 0 || len > FP_STG_MAX_LEN || seq - st->rel[q] >= FP_WIN || st->used[q] + pl > qs)
    return 1;
#ifdef R5U2_A53_PUT_S8
  for (uint32_t i = 0, o = st->wr[q]; i < len; i++, o = o + 1 == qs ? 0 : o + 1)
    ring[o] = b[i];
  r5u2_ent_t *e = &a->ent[q][seq & (FP_DIR - 1)];
  e->seq = seq, e->len = len, e->lcid = lcid, e->lcg = lcg, e->off = st->wr[q];
  e->chk = r5u2_ent_chk(e, ring, qs);
#else
  /* Now: 8-byte aligned stores (the entry offsets are 8-aligned, wr[q] and qsize are multiples of 8) and the check word
    over the CACHED source with the SAME split at the ring's wrap: no read of the uncached ring at all */
  const uint32_t a0 = qs - st->wr[q] < len ? qs - st->wr[q] : len;
  r5u2_a53_wr(ring + st->wr[q], b, a0);
  if (len > a0)
    r5u2_a53_wr(ring, b + a0, len - a0);
  r5u2_ent_t *e = &a->ent[q][seq & (FP_DIR - 1)];
  e->seq = seq, e->len = len, e->lcid = lcid, e->lcg = lcg, e->off = st->wr[q];
  e->chk = r5u2_ent_chk_src(e, b, a0);
#endif
  {
    const uint32_t a0 = qs - st->wr[q] < len ? qs - st->wr[q] : len;
    R5U2_A53_CLEAN(ring + st->wr[q], a0);
    if (len > a0)
      R5U2_A53_CLEAN(ring, len - a0);
    R5U2_A53_CLEAN(e, sizeof *e);
  }
  st->mlen[q][seq & (FP_DIR - 1)] = len, st->mlcid[q][seq & (FP_DIR - 1)] = lcid;
  st->wr[q] = (st->wr[q] + pl) % qs;
  st->used[q] += pl;
  st->c.pub[q] = seq + 1;
  return 0;
}

static inline void r5u2_a53_publish(r5u2_a53st_t *st, r5u2_a53_t *a)
{
  R5U2_DSB();
  const uint32_t nx = R5U2_LD32(a->ctl_idx) ^ 1u;
  st->c.gen++;
  st->c.chk = r5u2_ctl_chk(&st->c);
  a->ctl[nx] = st->c;
  R5U2_A53_CLEAN(&a->ctl[nx], sizeof a->ctl[nx]);
  R5U2_DSB();
  R5U2_ST32(a->ctl_idx, nx);
  R5U2_A53_CLEAN((const void *)&a->ctl_idx, 4);
  R5U2_DSB();
}

/* 0 = ok, 1 = torn 4 times (live R5 mid-publish) */
static inline int r5u2_a53_read_pst(const r5u2_r5_t *o, r5u2_pst_t *p)
{
  for (int t = 0; t < 4; t++) {
    R5U2_A53_INV(o, sizeof *o);
    const uint32_t i = R5U2_LD32(o->pst_idx) & 1u;
    R5U2_DMB();
    *p = o->pst[i];
    R5U2_DMB();
    if ((R5U2_LD32(o->pst_idx) & 1u) == i && R5U2_LD32(o->pst[i].seq) == p->seq && r5u2_pst_chk(p) == p->chk)
      return 0;
  }
  return 1;
}

/* the R5's sent state -> the mirror. 0 ok; 1 torn; 2 claims releases beyond pub (bad_state, ignored) */
static inline int r5u2_a53_reconcile(r5u2_a53st_t *st, r5u2_a53_t *a, const r5u2_r5_t *o)
{
  (void)a;
  r5u2_pst_t p;
  if (r5u2_a53_read_pst(o, &p)) {
    st->sseq_torn++;
    return 1;
  }
  if (p.gen != st->gen || p.stg_epoch_ack != st->c.stg_epoch) {
    st->foreign++;
    return 3;
  }
  for (int q = 0; q < 2; q++)
    if (p.rel[q] - st->rel[q] > st->c.pub[q] - st->rel[q]) {
      st->bad_state++;
      return 2;
    }
  for (int q = 0; q < 2; q++) {
    while (st->rel[q] != p.rel[q]) {
      st->used[q] -= (st->mlen[q][st->rel[q] & (FP_DIR - 1)] + 7u) & ~7u;
      st->rel[q]++;
    }
    st->smap[q] = p.smap[q];
    st->stopped_seen[q] = p.stopped[q];
  }
  st->phr_done = p.phr_done, st->bsrp_done = p.bsrp_done;
  return 0;
}

static inline uint32_t r5u2_a53_unsent(const r5u2_a53st_t *st, uint8_t lcid)
{
  uint32_t n = 0;
  for (int q = 0; q < 2; q++)
    for (uint32_t s = st->rel[q], i = 0; s != st->c.pub[q]; s++, i++)
      if ((int32_t)(s - st->c.drop_to[q]) >= 0 && !(i < 32 && (st->smap[q] >> i & 1)) && st->mlcid[q][s & (FP_DIR - 1)] == lcid)
        n += st->mlen[q][s & (FP_DIR - 1)];
  return n;
}

/* New R5 generation, NOT armed (the R5 stops at its next check point and acks = the stop proof), and the 0x16 writer
  token back to the A53 (a new gen, "A53 writes") BEFORE the A53's first 0x16 under the fence: a restarted R5 can
  only ack "A53 writes" (no stale "R5 writes" request is left). The caller also sets ue_ringr ctl = EN_A. */
static inline void r5u2_a53_fence(r5u2_a53st_t *st, r5u2_a53_t *a)
{
  if (!(R5U2_LD32(a->r5_gen) & 1u))
    return; /* already fenced (idempotent: one generation per fence, so the take-back's "gen - 1" names the fenced R5) */
  st->gen++;
  st->ulw_gen++;
  R5U2_ST32(a->ulw_req, st->ulw_gen << 1);
  R5U2_ST32(a->r5_gen, st->gen << 1);
  R5U2_A53_CLEAN((const void *)&a->ulw_req, 4);
  R5U2_A53_CLEAN((const void *)&a->r5_gen, 4);
  R5U2_DSB();
}
/* the stop proof: the R5 acked the fence word (alive, stopped at a check point), or the caller knows the core is stopped (remoteproc) */
static inline int r5u2_a53_stopped(const r5u2_a53_t *a, const r5u2_r5_t *o, int rproc_stopped)
{
  return rproc_stopped || R5U2_LD32(o->gen_ack) == R5U2_LD32(a->r5_gen);
}
/* re-arm after the take-back: the same generation, armed. A live fenced R5 soft-restarts on it; a restarted one adopts it */
static inline void r5u2_a53_rearm(r5u2_a53st_t *st, r5u2_a53_t *a)
{
  R5U2_ST32(a->r5_gen, st->gen << 1 | 1u);
  R5U2_A53_CLEAN((const void *)&a->r5_gen, 4);
  R5U2_DSB();
}

/* Needs the stop proof (else -1: the R5 may still act; try again next slot). From the R5's final published state
  (double buffer: complete even if it died mid-publish) every staged entry that is neither SENT (rel / smap), nor
  in the published CLAIM (= claimed counts as sent: the ONE rule), nor below drop_to (dropped by an RLC
  re-establishment) is reclaimed. Then the staging restarts after pub: drop_to = pub, drop_off = wr, stg_epoch++ (a
  restarted R5 adopts it: nothing re-imported). Returns the number reclaimed (out[k] = {q, seq} in queue / seq
  order: the glue re-feeds or drops them), -1 without stop proof. */
static inline int r5u2_a53_takeback(r5u2_a53st_t *st, r5u2_a53_t *a, const r5u2_r5_t *o, int rproc_stopped, uint32_t out_seq[][2],
                                    int cap)
{
  if (!r5u2_a53_stopped(a, o, rproc_stopped))
    return -1;
  r5u2_pst_t p;
  const int ok = !r5u2_a53_read_pst(o, &p) && p.gen == st->gen - 1u && p.stg_epoch_ack == st->c.stg_epoch;
  uint32_t sent_rel[2] = {st->rel[0], st->rel[1]}, sent_map[2] = {0, 0};
  if (ok) /* the R5 published state for this staging epoch: rel / smap are its truth (bounded like reconcile) */
    for (int q = 0; q < 2; q++)
      if (p.rel[q] - st->rel[q] <= st->c.pub[q] - st->rel[q])
        sent_rel[q] = p.rel[q], sent_map[q] = p.smap[q];
  int n = 0;
  for (int q = 0; q < 2; q++) {
    for (uint32_t s = st->rel[q]; s != st->c.pub[q]; s++) {
      if ((int32_t)(s - sent_rel[q]) < 0)
        continue; /* released = sent */
      const uint32_t i = s - sent_rel[q];
      if (i < 32 && (sent_map[q] >> i & 1))
        continue; /* sent, not yet released */
      if (ok && p.claim.valid && s - p.claim.base[q] < 32 && (p.claim.map[q] >> (s - p.claim.base[q]) & 1))
        continue; /* claimed (on air or about to be): counts as sent */
      if ((int32_t)(s - st->c.drop_to[q]) < 0)
        continue; /* dropped by an RLC re-establishment: never re-fed */
      if (n < cap)
        out_seq[n][0] = (uint32_t)q, out_seq[n][1] = s;
      n++;
    }
  }
  for (int pid = 0; pid < R5U2_NPID; pid++) { /* the old generation's owner words (+ the claim's TB) outlive its block */
    uint32_t w = R5U2_LD32(o->r5_tb[pid]);
    if (ok && p.claim.valid && p.claim.newtb && p.claim.pid == (uint32_t)pid)
      w = R5U2_OWN(p.claim.harq_epoch, p.claim.tx_abs);
    const uint32_t k = R5U2_LD32(a->r5_tb_keep[pid]);
    if (R5U2_OWN_V(w) && (!R5U2_OWN_V(k) || R5U2_OWN_E(k) != R5U2_OWN_E(w) || r5u2_d24(R5U2_OWN_T(w), R5U2_OWN_T(k)) > 0))
      R5U2_ST32(a->r5_tb_keep[pid], w);
  }
  R5U2_A53_CLEAN((const void *)a->r5_tb_keep, sizeof a->r5_tb_keep);
  if (ok) {
    st->phr_done = p.phr_done, st->bsrp_done = p.bsrp_done;
    if (p.claim.valid && p.claim.phr)
      st->phr_done = p.claim.phr_trig;
    if (p.claim.valid && p.claim.bsr)
      st->bsrp_done = p.claim.bsrp_trig;
  }
  st->c.stg_epoch++;
  for (int q = 0; q < 2; q++)
    st->c.drop_to[q] = st->c.pub[q], st->c.drop_off[q] = st->wr[q], st->rel[q] = st->c.pub[q], st->used[q] = 0, st->smap[q] = 0;
  R5U2_ST32(a->stg_epoch_live, st->c.stg_epoch);
  r5u2_a53_publish(st, a);
  return n;
}

/* Glue rule: revoke + drain first, as for any stg_drop. */
static inline void r5u2_a53_resync(r5u2_a53st_t *st, r5u2_a53_t *a)
{
  st->resyncs++;
  r5u2_a53_stg_drop(st, a);
  r5u2_a53_publish(st, a);
}

static inline void r5u2_a53_own(r5u2_a53_t *a, int pid, uint32_t harq_epoch, uint32_t tx_abs)
{
  R5U2_DSB();
  R5U2_ST32(a->a53_tb[pid], R5U2_OWN(harq_epoch, tx_abs));
  R5U2_A53_CLEAN((const void *)&a->a53_tb[pid], 4);
  R5U2_DSB();
}
static inline int r5u2_a53_buf_valid(const r5u2_a53_t *a, const r5u2_r5_t *o, int pid, uint32_t harq_epoch, uint32_t now)
{
  const uint32_t wa = R5U2_LD32(a->a53_tb[pid]), wr = R5U2_LD32(o->r5_tb[pid]), wk = R5U2_LD32(a->r5_tb_keep[pid]);
  const int la = r5u2_own_live(wa, harq_epoch, now), lr = r5u2_own_live(wr, harq_epoch, now), lk = r5u2_own_live(wk, harq_epoch, now);
  if (!la)
    return 0;
  return (!lr || r5u2_d24(R5U2_OWN_T(wa), R5U2_OWN_T(wr)) > 0) && (!lk || r5u2_d24(R5U2_OWN_T(wa), R5U2_OWN_T(wk)) > 0);
}
static inline int r5u2_a53_r5_saw(const r5u2_r5_t *o, uint32_t dl_abs, int pid)
{
  if ((int32_t)(R5U2_LD32(o->dci_upto) - (dl_abs + 1)) < 0)
    return -1;
  return R5U2_LD32(o->dci_seen[dl_abs % R5U2_NDCI]) == dl_abs + 1 && (R5U2_LD32(o->dci_pmask[dl_abs % R5U2_NDCI]) >> pid & 1);
}

/* Every C-RNTI UL DCI OAI processes (slot order) -> r5u2_a53ndi_dci; a DCI OAI MISSED (learned from the R5's seen
  table: r5u2_a53_r5_saw for slots <= dci_upto that OAI never processed for the pid) -> r5u2_a53ndi_miss: OAI's
  call on the pid's NEXT DCI is not vouched for (its NDI mirror was incomplete). publish: nd_last[p] = the newest
  vouched new-data slot <= upto. Vouching only up to min(OAI processed, R5 dci_upto) makes every published slot one
  whose misses are known. */
typedef struct {
  int8_t last_ndi[R5U2_NPID];
  uint32_t hs[R5U2_NPID][R5U2_DH];  /* slot abs + 1 */
  uint8_t hn[R5U2_NPID][R5U2_DH], hok[R5U2_NPID][R5U2_DH], cnt[R5U2_NPID], sus[R5U2_NPID];
} r5u2_a53ndi_t;
static inline void r5u2_a53ndi_init(r5u2_a53ndi_t *t)
{
  memset(t, 0, sizeof *t);
  memset(t->last_ndi, -1, sizeof t->last_ndi);
}
static inline int r5u2_a53ndi_dci(r5u2_a53ndi_t *t, uint32_t dl_abs, int pid, int ndi)
{
  const int nd = t->last_ndi[pid] < 0 || t->last_ndi[pid] != ndi;
  t->last_ndi[pid] = (int8_t)ndi;
  const int k = t->cnt[pid]++ & (R5U2_DH - 1);
  t->hs[pid][k] = dl_abs + 1, t->hn[pid][k] = (uint8_t)nd, t->hok[pid][k] = !t->sus[pid];
  t->sus[pid] = 0;
  return nd;
}
static inline void r5u2_a53ndi_miss(r5u2_a53ndi_t *t, uint32_t dl_missed, int pid)
{
  /* the first OAI DCI of pid AFTER the missed one is not vouched; if none was processed yet, the next one */
  int first = -1;
  for (int k = 0; k < R5U2_DH; k++) {
    const uint32_t s = t->hs[pid][k];
    if (s && (int32_t)(s - (dl_missed + 1)) > 0 && (first < 0 || (int32_t)(s - t->hs[pid][first]) < 0))
      first = k;
  }
  if (first >= 0)
    t->hok[pid][first] = 0;
  else
    t->sus[pid] = 1;
}
static inline void r5u2_a53ndi_epoch(r5u2_a53ndi_t *t) { memset(t->last_ndi, -1, sizeof t->last_ndi); }
static inline void r5u2_a53ndi_pub(const r5u2_a53ndi_t *t, r5u2_ctl_t *c, uint32_t upto)
{
  c->ndi_on = 1, c->ndi_upto = upto;
  for (int p = 0; p < R5U2_NPID; p++) {
    uint32_t best = 0, any = 0;
    for (int k = 0; k < R5U2_DH; k++) {
      const uint32_t s = t->hs[p][k];
      if (!s || (int32_t)(s - 1 - upto) > 0)
        continue;
      if (t->hn[p][k] && t->hok[p][k] && (!best || (int32_t)(s - best) > 0))
        best = s;
      if (!any || (int32_t)(s - any) > 0)
        any = s;
    }
    c->nd_last[p] = best, c->dl_last[p] = any;
  }
}

/* ================================================================== R5 side */
typedef struct {
  uint8_t valid, chk_ok;
  uint32_t tbs, tx_abs, chk, tb_seq;
} r5u2_harq_t;

typedef struct {
  fp_cfg_t cfg;
  fp_state_t S;
  fp_mem_t mem;
  uint32_t base32[2], next32[2];
  r5u2_ctl_t c;
  int have_c;
  uint32_t phr_done, bsrp_done, stg_epoch, harq_epoch, inv_seen;
  uint8_t retry[2], stopped[2];
  r5u2_harq_t h[R5U2_NPID];
  int8_t last_ndi[R5U2_NPID];
  uint8_t trusted[R5U2_NPID];
  uint32_t dh_slot[R5U2_NPID][R5U2_DH], dh_tx[R5U2_NPID][R5U2_DH];
  uint8_t dh_new[R5U2_NPID][R5U2_DH], dh_n[R5U2_NPID], dh_cnt[R5U2_NPID];
  uint32_t sync_from[R5U2_NPID]; /* the A53's reports at or before it are handled (the R5's mirror is synced from there) */
  uint32_t hs;                   /* slot abs + 1 of the first DCI this generation processed (its history start) */
  uint32_t horizon;
  uint8_t ndi_req;               /* 1 = the detectors are required (production) */
  uint8_t shadow;
  uint8_t fenced;
  uint32_t gen;
  uint32_t pst_seq;
  r5u2_claim_t claim;
  uint32_t last_dl;
  uint8_t *store;
  int inflight;
  uint32_t imp_budget;
  uint32_t bg_budget;
  struct { uint32_t h, pos; r5u2_ent_t e; uint8_t on; } imp[2];
  struct { uint8_t on; uint8_t pid; uint32_t pos, h, tbs, id; r5u2_rep_t rep; } bg;
  uint8_t lck[64];               /* lcid -> LC row + 1 (HOL scan in one pass) */
  uint32_t ulw_gen_ack;
  uint8_t epoch_pend;
  uint32_t tb_id;                /* identity of the store contents (the bg check word lands only on the TB it was started for) */
} r5u2_r5st_t;

static inline void r5u2_r5_pst(r5u2_r5st_t *r, r5u2_r5_t *o)
{
  const uint32_t nx = (R5U2_LD32(o->pst_idx) & 1u) ^ 1u;
  r5u2_pst_t *p = &o->pst[nx];
  p->seq = ++r->pst_seq, p->gen = r->gen;
  for (int q = 0; q < 2; q++) {
    uint32_t m = 0;
    for (int i = 0; i < 32; i++) {
      const uint16_t sq = (uint16_t)(r->S.q[q].base + i);
      if (sq == r->S.q[q].next)
        break;
      const fp_dent_t *d = &r->S.q[q].d[sq & (FP_DIR - 1)];
      if (d->used && d->sent)
        m |= 1u << i;
    }
    p->rel[q] = r->base32[q], p->smap[q] = m;
    p->stopped[q] = r->stopped[q];
  }
  p->phr_done = r->phr_done, p->bsrp_done = r->bsrp_done;
  p->stg_epoch_ack = r->stg_epoch, p->harq_epoch_ack = r->harq_epoch, p->inv_ack = r->inv_seen;
  p->claim = r->claim;
  p->chk = r5u2_pst_chk(p);
  R5U2_DSB();
  R5U2_ST32(o->pst_idx, nx);
  R5U2_DSB();
}

static inline void r5u2_r5_init(r5u2_r5st_t *r, r5u2_r5_t *o, const fp_cfg_t *cfg, uint8_t *ring0, uint8_t *ring1, uint8_t *store,
                                uint32_t qhi, uint32_t qlo, uint32_t seq0)
{
  memset(r, 0, sizeof *r);
  memset(o, 0, sizeof *o);
  r->cfg = *cfg;
  r->S.q[0].size = qhi, r->S.q[1].size = qlo;
  for (int q = 0; q < 2; q++)
    r->base32[q] = r->next32[q] = seq0, r->S.q[q].base = r->S.q[q].next = (uint16_t)seq0;
  r->mem.ring[0] = ring0, r->mem.ring[1] = ring1, r->mem.store = store;
  r->store = store;
  for (int p = 0; p < R5U2_NPID; p++)
    r->last_ndi[p] = -1, r->trusted[p] = 0;
  r->horizon = 2, r->ndi_req = 1;
  for (int k = 0; k < FP_MAX_LC; k++)
    if (cfg->lc[k].used && cfg->lc[k].lcid < 64)
      r->lck[cfg->lc[k].lcid] = (uint8_t)(k + 1);
}

static inline int r5u2_arm_ok(uint32_t tbs_max_cfg) { return tbs_max_cfg >= 3 && tbs_max_cfg <= R5U2_TB_MAX; }

static inline void r5u2_r5_inv_all(r5u2_r5st_t *r, r5u2_r5_t *o, int untrust)
{
  for (int p = 0; p < R5U2_NPID; p++) {
    r->h[p].valid = 0;
    if (untrust)
      r->trusted[p] = 0;
  }
  o->cnt[R5U2_C_INV_ALL]++;
}

/* 1 = go. A changed word = fenced: ack it (the stop proof) and touch nothing; a word ARMED at a new generation = soft
  restart (fresh state, the next import adopts, as a restarted core would) */
static inline int r5u2_r5_live(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o)
{
  const uint32_t w = R5U2_LD32(a->r5_gen);
  if (!r->have_c) { /* not adopted yet: only an armed word lets the import adopt; an unarmed one is acked (stop proof) */
    if (!(w & 1u) && R5U2_LD32(o->gen_ack) != w) {
      R5U2_DSB();
      R5U2_ST32(o->gen_ack, w);
      R5U2_DSB();
    }
    return (int)(w & 1u);
  }
  if ((w >> 1) == r->gen && (w & 1u) && !r->fenced)
    return 1;
  if (!r->fenced)
    r->fenced = 1, o->cnt[R5U2_C_FENCED]++;
  if (R5U2_LD32(o->gen_ack) != w) {
    R5U2_DSB();
    R5U2_ST32(o->gen_ack, w);
    R5U2_DSB();
  }
  /* Every fence makes a new generation, so an armed word seen while fenced always means a re-arm: soft restart */
  if ((w & 1u) && ((w >> 1) != r->gen || r->fenced)) { /* re-armed (a new generation, or the fenced one adopted in the race) */
    fp_cfg_t cfg = r->cfg;
    uint8_t *r0 = r->mem.ring[0], *r1 = r->mem.ring[1], *st = r->store;
    const uint32_t qh = r->S.q[0].size, ql = r->S.q[1].size, hz = r->horizon, ib = r->imp_budget, bb = r->bg_budget;
    const uint8_t nr = r->ndi_req, sh = r->shadow;
    r5u2_r5_init(r, o, &cfg, r0, r1, st, qh, ql, 0);
    r->horizon = hz, r->imp_budget = ib, r->bg_budget = bb, r->ndi_req = nr, r->shadow = sh;
    R5U2_ST32(o->gen_ack, w);
  }
  return 0;
}

static inline void r5u2_r5_apply_harq_epoch(r5u2_r5st_t *r, r5u2_r5_t *o, uint32_t e)
{
  r5u2_r5_inv_all(r, o, 0);
  for (int p = 0; p < R5U2_NPID; p++)
    r->last_ndi[p] = -1, R5U2_ST32(o->r5_tb[p], 0); /* OAI's flush: the next DCI of each pid is new data (both sides) */
  r->harq_epoch = e, r->epoch_pend = 0;
}

/* returns 1 = verified (e copied), 0 = not done (budget), -1 = bad */
static inline int r5u2_r5_imp_step(r5u2_r5st_t *r, const r5u2_a53_t *a, int q, uint32_t *budget)
{
  fp_queue_t *Q = &r->S.q[q];
  if (!r->imp[q].on) {
    const r5u2_ent_t *ep = &a->ent[q][r->next32[q] & (FP_DIR - 1)];
    R5U2_R5_INV(ep, sizeof *ep);
    memcpy(&r->imp[q].e, ep, sizeof r->imp[q].e);
    const r5u2_ent_t *e = &r->imp[q].e;
    if (e->seq != r->next32[q] || e->off != Q->wr || e->len == 0 || e->len > FP_STG_MAX_LEN)
      return -1;
    uint32_t h = 0x811C9DC5u;
    h = r5u2_mix(h, e->seq), h = r5u2_mix(h, (uint32_t)e->len | (uint32_t)e->lcid << 16 | (uint32_t)e->lcg << 24);
    r->imp[q].h = r5u2_mix(h, e->off), r->imp[q].pos = 0, r->imp[q].on = 1;
    R5U2_IMP_BEGIN(r, q, e);
  }
  const r5u2_ent_t *e = &r->imp[q].e;
  const uint32_t a1 = Q->size - e->off < e->len ? Q->size - e->off : e->len; /* piece 1 = [off, off + a1), piece 2 = the wrap */
  while (r->imp[q].pos < e->len) {
    const uint32_t pos = r->imp[q].pos, in1 = pos < a1;
    const uint32_t pend = in1 ? a1 : e->len, left = pend - pos;
    uint32_t n = left;
    if (*budget != 0xFFFFFFFFu) {
      if (!*budget)
        return 0;
      if (n > *budget)
        n = *budget & ~3u; /* chunk boundaries at word multiples from the piece start (= one r5u2_chk_run over the piece) */
      if (!n)
        return 0;
      *budget -= n;
    }
    const uint8_t *src = in1 ? r->mem.ring[q] + e->off + pos : r->mem.ring[q] + (pos - a1);
    R5U2_R5_INV(src, n);
    r->imp[q].h = R5U2_IMP_CHK(r, q, r->imp[q].h, src, n); /* default = r5u2_chk_run(h, src, n) */
    r->imp[q].pos += n;
  }
  r->imp[q].on = 0;
  return r->imp[q].h == e->chk ? 1 : -1;
}

/* one import (every strobe; budgeted): control snapshot, epochs, new entries < pub (checked in resumable chunks) */
static inline int r5u2_r5_import(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o)
{
  if (!r5u2_r5_live(r, a, o))
    return -2;
  r5u2_ctl_t c;
  int ok = 0;
#ifdef R5U2_CTL_KEEP
  if (R5U2_CTL_KEEP(r, a))
    c = r->c, ok = 1;
#endif
  for (int t = 0; t < 2 && !ok; t++) {
    const uint32_t i0 = R5U2_LD32(a->ctl_idx) & 1u;
    R5U2_DMB();
    R5U2_R5_INV(&a->ctl[i0], sizeof a->ctl[i0]);
    c = a->ctl[i0];
    R5U2_DMB();
    ok = (R5U2_LD32(a->ctl_idx) & 1u) == i0 && R5U2_LD32(a->ctl[i0].gen) == c.gen && r5u2_ctl_chk(&c) == c.chk;
  }
  if (!ok) {
    o->cnt[R5U2_C_TORN]++;
    return -1;
  }
  int pub_state = 0;
  if (!r->have_c) { /* first snapshot of this generation (arm / restart): adopt numbering, generation, epochs; all pids untrusted */
    r->gen = R5U2_LD32(a->r5_gen) >> 1;
    r->harq_epoch = c.harq_epoch, r->inv_seen = c.inv_req, r->stg_epoch = c.stg_epoch;
    for (int q = 0; q < 2; q++) {
      fp_queue_t *Q = &r->S.q[q];
      Q->base = Q->next = (uint16_t)c.drop_to[q], Q->rd = Q->wr = c.drop_off[q], Q->used_bytes = 0;
      r->base32[q] = r->next32[q] = c.drop_to[q];
    }
    for (int p = 0; p < R5U2_NPID; p++)
      r->trusted[p] = 0;
    pub_state = 1;
  } else if (c.harq_epoch != r->harq_epoch) { /* new HARQ epoch: store + NDI reset, staging kept */
    if (!r->inflight) {
      r5u2_r5_apply_harq_epoch(r, o, c.harq_epoch);
      pub_state = 1;
    } else
      r->epoch_pend = 1;
  }
  if (!r->inflight && c.inv_req != r->inv_seen) {
    r5u2_r5_inv_all(r, o, 1);
    r->inv_seen = c.inv_req, pub_state = 1;
  }
  if (!r->inflight && c.stg_epoch != r->stg_epoch) {
    for (int q = 0; q < 2; q++) {
      fp_queue_t *Q = &r->S.q[q];
      for (int i = 0; i < FP_DIR; i++)
        Q->d[i].used = 0, Q->d[i].sent = 0;
      Q->base = Q->next = (uint16_t)c.drop_to[q];
      Q->rd = Q->wr = c.drop_off[q];
      Q->used_bytes = 0;
      r->base32[q] = r->next32[q] = c.drop_to[q];
      r->stopped[q] = 0, r->retry[q] = 0, r->imp[q].on = 0;
    }
    r->stg_epoch = c.stg_epoch, pub_state = 1;
    o->cnt[R5U2_C_STG_DROP]++;
  }
  if (r->stg_epoch != c.stg_epoch) {
    r->c = c, r->have_c = 1; /* the snapshot is kept (horizon / nd_last), the new numbering waits */
    if (pub_state)
      r5u2_r5_pst(r, o);
    return 0;
  }
  if (c.lc_gen != r->c.lc_gen && r->have_c)
    o->cnt[R5U2_C_GEN]++;
  int n = 0;
  uint32_t budget = r->imp_budget ? r->imp_budget : 0xFFFFFFFFu;
  for (int q = 0; q < 2; q++) {
    fp_queue_t *Q = &r->S.q[q];
    R5U2_DMB();
    while (!r->stopped[q] && r->next32[q] != c.pub[q] && (int32_t)(c.pub[q] - r->next32[q]) > 0) {
      if (r->next32[q] - r->base32[q] >= FP_WIN) {
        o->cnt[R5U2_C_WIN]++;
        break;
      }
      const int v = r5u2_r5_imp_step(r, a, q, &budget);
      if (v == 0)
        break; /* budget: resumes at the next call */
      const r5u2_ent_t *e = &r->imp[q].e;
      if (v > 0) {
        int found = 0;
        for (int k = 0; k < FP_MAX_LC; k++)
          found |= r->cfg.lc[k].used && r->cfg.lc[k].lcid == e->lcid && r->cfg.lc[k].lcg == e->lcg;
        if (!found) {
          o->cnt[R5U2_C_GEN]++;
          r->stopped[q] = 1, pub_state = 1;
          break;
        }
      } else {
        r->imp[q].on = 0;
        o->cnt[R5U2_C_CHK_RETRY]++;
        if (++r->retry[q] >= 3) {
          o->cnt[R5U2_C_GAP]++;
          r->stopped[q] = 1, pub_state = 1;
        }
        break;
      }
      r->retry[q] = 0;
      fp_dent_t *d = &Q->d[(uint16_t)r->next32[q] & (FP_DIR - 1)];
      d->seq = (uint16_t)r->next32[q], d->len = e->len, d->lcid = e->lcid, d->lcg = e->lcg, d->used = 1, d->sent = 0, d->off = e->off;
      Q->wr = (Q->wr + ((e->len + 7u) & ~7u)) % Q->size;
      Q->used_bytes += (e->len + 7u) & ~7u;
      Q->next++;
      r->next32[q]++;
      n++;
      R5U2_IMP_DONE(r, q, e);
    }
  }
  memcpy(r->S.lc_base, c.lc_base, sizeof c.lc_base);
  r->c = c, r->have_c = 1;
  o->cnt[R5U2_C_IMPORT] += (uint32_t)n;
  if (pub_state)
    r5u2_r5_pst(r, o);
  return n;
}

/*   tx_abs = the DCI's PUSCH slot (from its TDRA). Returns newdata (OAI's rule). After the DL slot's DCIs: r5u2_r5_dci_done. */
static inline int r5u2_r5_dci(r5u2_r5st_t *r, r5u2_r5_t *o, uint32_t dl_abs, uint32_t tx_abs, int pid, int ndi)
{
  if (pid < 0 || pid >= R5U2_NPID)
    return 0;
  if (r->epoch_pend && !r->inflight)
    r5u2_r5_apply_harq_epoch(r, o, r->c.harq_epoch);
  const int newdata = r->last_ndi[pid] < 0 || r->last_ndi[pid] != ndi;
  r->last_ndi[pid] = (int8_t)ndi;
  if (newdata) {
    r->h[pid].valid = 0;
  }
  const int k = r->dh_n[pid]++ & (R5U2_DH - 1);
  r->dh_slot[pid][k] = dl_abs + 1, r->dh_tx[pid][k] = tx_abs, r->dh_new[pid][k] = (uint8_t)newdata;
  if (r->dh_cnt[pid] < R5U2_DH)
    r->dh_cnt[pid]++;
  if (!r->hs)
    r->hs = dl_abs + 1;
  const uint32_t ix = dl_abs % R5U2_NDCI;
  if (R5U2_LD32(o->dci_seen[ix]) != dl_abs + 1) {
    R5U2_ST32(o->dci_pmask[ix], 1u << pid);
    R5U2_ST32(o->dci_seen[ix], dl_abs + 1);
  } else
    R5U2_ST32(o->dci_pmask[ix], R5U2_LD32(o->dci_pmask[ix]) | 1u << pid);
  r->last_dl = dl_abs;
  o->cnt[R5U2_C_DCI]++;
  return newdata;
}
static inline void r5u2_r5_dci_done(r5u2_r5_t *o, uint32_t dl_abs)
{
  R5U2_DSB();
  R5U2_ST32(o->dci_upto, dl_abs + 1);
  R5U2_DSB();
}

/* The newest history entry is the DCI being served now. "Older than a FULL history" is not a divergence: >= 8 later
  DCIs of the pid contain >= 1 correctly-called new-data DCI after the first one (max 4 HARQ rounds), which already
  emptied the store. */
static inline int r5u2_r5_hist_find(const r5u2_r5st_t *r, int pid, uint32_t a, int *isnew)
{
  const int n = r->dh_cnt[pid];
  uint32_t oldest = 0;
  for (int k = 0; k < n; k++) {
    const int ix = (r->dh_n[pid] - 1 - k) & (R5U2_DH - 1);
    if (r->dh_slot[pid][ix] == a) {
      *isnew = r->dh_new[pid][ix];
      return 1;
    }
    oldest = r->dh_slot[pid][ix];
  }
  return n == R5U2_DH && (int32_t)(a - oldest) < 0 ? -1 : 0;
}
static inline int r5u2_r5_missed(const r5u2_r5st_t *r, int pid)
{
  if (!r->c.ndi_on || !r->hs)
    return 0;
  for (int w = 0; w < 2; w++) {
    const uint32_t a = w ? r->c.nd_last[pid] : r->c.dl_last[pid];
    if (!a || (int32_t)(a - r->hs) < 0 || (int32_t)(a - r->sync_from[pid]) <= 0)
      continue; /* (sync_from saves re-firing on a handled report; dl_last moves with every DCI of the pid, so even without it
                   the detector heals at the pid's next DCI both sides see) */
    int isnew = 0;
    const int f = r5u2_r5_hist_find(r, pid, a, &isnew);
    if (f == 0 || (f == 1 && w && !isnew))
      return 1;
  }
  return 0;
}
static inline int r5u2_r5_own_missed(const r5u2_r5st_t *r, const r5u2_a53_t *a, int pid, uint32_t tx_abs)
{
  if (r->dh_cnt[pid] < 2)
    return 0;
  const uint32_t tx_prev = r->dh_tx[pid][(r->dh_n[pid] - 2) & (R5U2_DH - 1)], wa = R5U2_LD32(a->a53_tb[pid]);
  return r5u2_own_live(wa, r->harq_epoch, tx_abs) && r5u2_d24(R5U2_OWN_T(wa), tx_prev) > 0 && r5u2_d24(R5U2_OWN_T(wa), tx_abs) < 0;
}
static inline int r5u2_r5_horizon_ok(const r5u2_r5st_t *r, uint32_t dl_abs)
{
  return r->c.ndi_on && (int32_t)(dl_abs - r->c.ndi_upto) <= (int32_t)r->horizon;
}

/* budget 0 = finish now. Returns 1 while work is left */
static inline void r5u2_r5_rep_write(r5u2_r5_t *o, const r5u2_rep_t *rep)
{
  R5U2_ST32(o->sseq, o->sseq + 1);
  R5U2_DMB();
  r5u2_rep_t *e = &o->rep[o->tb_seq % R5U2_NREP];
  *e = *rep;
  e->tb_seq = o->tb_seq;
  o->tb_seq++;
  R5U2_DMB();
  R5U2_ST32(o->sseq, o->sseq + 1);
  R5U2_DSB();
}
static inline int r5u2_r5_bg(r5u2_r5st_t *r, r5u2_r5_t *o, uint32_t budget)
{
  if (!r->bg.on)
    return 0;
  const uint8_t *tb = r->store + (uint32_t)r->bg.pid * R5U2_TB_MAX;
  uint32_t n = r->bg.tbs - r->bg.pos;
  if (budget && n > budget)
    n = budget & ~3u;
  r->bg.h = r5u2_chk_run(r->bg.h, tb + r->bg.pos, n);
  r->bg.pos += n;
  if (r->bg.pos < r->bg.tbs)
    return 1;
  r5u2_harq_t *h = &r->h[r->bg.pid];
  if (h->valid && h->tb_seq == r->bg.id)
    h->chk = r->bg.h, h->chk_ok = 1;
  r->bg.rep.chk = r->bg.h;
  r5u2_r5_rep_write(o, &r->bg.rep);
  r->bg.on = 0;
  return 0;
}

/* one served grant, up to the store (nothing released / valid / reported yet) */
enum { R5U2_K_NEW = 1, R5U2_K_RETX = 2, R5U2_K_NODATA_RETX = 3, R5U2_K_NODATA_UNTRUSTED = 4 };
enum { R5U2_A_SEND = 0, R5U2_A_REFUSE_RANGE = 1, R5U2_A_REFUSE_OVERSIZE = 2, R5U2_A_REFUSE_A53 = 3, R5U2_A_REFUSE_TBS = 4,
       R5U2_A_REFUSE_GEN = 5, R5U2_A_REFUSE_BUSY = 6, R5U2_A_REFUSE_FENCED = 7 };
typedef struct {
  int pid, kind;
  uint32_t tx_abs, tbs, phr_trig, bsrp_trig, chk, tb_seq;
  uint32_t base32[2];
  fp_pack_t p;
  const uint8_t *tb;
} r5u2_job_t;

static inline int r5u2_r5_grant(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o, int pid, int newdata, uint32_t tbs,
                                uint32_t tx_abs, uint8_t ph, uint8_t pcmax_b, int a53_can, r5u2_job_t *j)
{
  memset(j, 0, sizeof *j);
  j->pid = pid, j->tx_abs = tx_abs, j->tbs = tbs;
  if (!r5u2_r5_live(r, a, o) || !r->have_c) {
    if (r->have_c)
      return R5U2_A_REFUSE_FENCED;
    return R5U2_A_REFUSE_GEN;
  }
  if (pid < 0 || pid >= R5U2_NPID) {
    o->cnt[R5U2_C_PID_RANGE]++;
    return R5U2_A_REFUSE_RANGE;
  }
  if (tbs < 3 || tbs > R5U2_TB_MAX) {
    o->cnt[R5U2_C_OVERSIZE]++;
    return R5U2_A_REFUSE_OVERSIZE;
  }
  if (r->inflight) {
    o->cnt[R5U2_C_BUSY]++;
    return R5U2_A_REFUSE_BUSY;
  }
  if (!r->dh_cnt[pid]) /* no DCI of the pid processed (the caller runs r5u2_r5_dci first) */
    return R5U2_A_REFUSE_GEN;
  if (r->bg.on && r->bg.pid == pid) { /* the store slot is about to change: finish its check word now (counted) */
    o->cnt[R5U2_C_BG_SYNC]++;
    r5u2_r5_bg(r, o, 0);
  }
  const uint32_t dl = r->dh_slot[pid][(r->dh_n[pid] - 1) & (R5U2_DH - 1)] - 1u;
  int vh = 1, vm = 1, vo = 1;
  if (r->ndi_req) {
    vm = !r5u2_r5_missed(r, pid);
    if (!vm) {
      o->cnt[R5U2_C_NDI_MISSED]++;
      r->h[pid].valid = 0, r->trusted[pid] = 0, r->sync_from[pid] = dl + 1u;
    }
    if (newdata && !r->shadow && r5u2_r5_own_missed(r, a, pid, tx_abs)) {
      vo = 0;
      o->cnt[R5U2_C_OWN_MISSED]++;
      r->h[pid].valid = 0, r->trusted[pid] = 0, r->sync_from[pid] = dl + 1u;
    }
    vh = r5u2_r5_horizon_ok(r, dl);
    if (!vh)
      o->cnt[R5U2_C_HORIZON]++;
  }
  const int vouch_new = vm && vo && vh, vouch_rtx = vouch_new;
  r5u2_harq_t *h = &r->h[pid];
  uint8_t *tb = r->store + (uint32_t)pid * R5U2_TB_MAX;
  int kind;
  if (newdata)
    kind = r->trusted[pid] && vouch_new ? R5U2_K_NEW : R5U2_K_NODATA_UNTRUSTED;
  else {
    const uint32_t wa = R5U2_LD32(a->a53_tb[pid]), wr = R5U2_LD32(o->r5_tb[pid]);
    const int a53_newer = !r->shadow && r5u2_own_live(wa, r->harq_epoch, tx_abs) &&
                          (!r5u2_own_live(wr, r->harq_epoch, tx_abs) || r5u2_d24(R5U2_OWN_T(wa), R5U2_OWN_T(wr)) > 0);
    if (a53_newer) {
      if (a53_can) {
        o->cnt[R5U2_C_RETX_A53]++;
        return R5U2_A_REFUSE_A53;
      }
      h->valid = 0;
      kind = R5U2_K_NODATA_RETX;
    } else if (h->valid && h->tbs == tbs && r->trusted[pid] && vouch_rtx)
      kind = R5U2_K_RETX;
    else if (h->valid && h->tbs != tbs && r->trusted[pid] && vouch_rtx) {
      o->cnt[R5U2_C_RETX_TBS]++;
      return R5U2_A_REFUSE_TBS;
    } else
      kind = r->trusted[pid] && vouch_rtx ? R5U2_K_NODATA_RETX : R5U2_K_NODATA_UNTRUSTED;
  }
  j->kind = kind, j->tb = tb;
  r->inflight = 1;
  if (kind == R5U2_K_RETX) {
    j->chk = h->chk, j->tb_seq = h->tb_seq;
    return R5U2_A_SEND;
  }
  h->valid = 0;
  r->S.phr_pend = r->c.phr_trig != r->phr_done;
  r->S.bsr_per = r->c.bsrp_trig != r->bsrp_done;
  j->phr_trig = r->c.phr_trig, j->bsrp_trig = r->c.bsrp_trig;
  for (int q = 0; q < 2; q++)
    j->base32[q] = r->base32[q]; /* = the packer's queue base (the plan's map is relative to it) */
  fp_dec_t d;
  memset(&d, 0, sizeof d);
  d.tbs = tbs, d.ph = ph, d.pcmax_b = pcmax_b;
  if (kind == R5U2_K_NEW)
    R5U2_PACK(&r->cfg, &r->S, &r->mem, &d, tb, &j->p);
  else {
    const uint8_t ex = r->S.pc.excl;
    r->S.pc.excl = 0xFF;
    R5U2_PACK(&r->cfg, &r->S, &r->mem, &d, tb, &j->p);
    r->S.pc.excl = ex;
  }
  return R5U2_A_SEND;
}

/* Segment 0 carries pay0 TB bytes, every later one pay. Returns the bytes copied (0 = past the end) */
static inline uint32_t r5u2_r5_seg(const r5u2_job_t *j, uint32_t k, uint8_t *dst, uint32_t pay0, uint32_t pay)
{
  const uint32_t o = k ? pay0 + (k - 1) * pay : 0, n0 = k ? pay : pay0;
  if (o >= j->tbs)
    return 0;
  const uint32_t n = j->tbs - o < n0 ? j->tbs - o : n0;
  memcpy(dst, j->tb + o, n);
  return n;
}
static inline uint32_t r5u2_nseg(uint32_t tbs, uint32_t pay0, uint32_t pay) { return tbs <= pay0 ? 1u : 1u + (tbs - pay0 + pay - 1) / pay; }
/* all segments at once */
static inline void r5u2_r5_frames(r5u2_job_t *j, uint8_t *fr, uint32_t seg_pay, uint32_t stride)
{
  for (uint32_t k = 0; r5u2_r5_seg(j, k, fr + k * stride, seg_pay, seg_pay); k++)
    ;
}

/* 1 = go (write prod_r, then commit(sent = 1)); 0 = do NOT send (fenced, or an RLC re-establishment was published
  since the pack) -> commit(sent = 0). Shadow: nothing is claimed. */
static inline int r5u2_r5_claim(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o, const r5u2_job_t *j)
{
  if (!r5u2_r5_live(r, a, o))
    return 0;
  if (R5U2_LD32(a->stg_epoch_live) != r->stg_epoch && j->kind != R5U2_K_RETX) {
    o->cnt[R5U2_C_CLAIM_REF]++;
    return 0;
  }
  if (r->shadow)
    return 1;
  r5u2_claim_t *c = &r->claim;
  c->valid = 1, c->tb_seq = o->tb_seq, c->pid = (uint32_t)j->pid, c->tx_abs = j->tx_abs, c->newtb = j->kind != R5U2_K_RETX;
  c->harq_epoch = r->harq_epoch;
  for (int q = 0; q < 2; q++)
    c->base[q] = j->base32[q], c->map[q] = j->kind == R5U2_K_RETX ? 0 : j->p.map[q];
  c->phr = j->kind != R5U2_K_RETX && j->p.phr, c->phr_trig = j->phr_trig;
  c->bsr = j->kind != R5U2_K_RETX && j->p.bsr_type != FB_NONE, c->bsrp_trig = j->bsrp_trig;
  if (c->newtb) { /* the owner word too counts from the claim on ("claimed = sent"): a TB on air before its commit (an R5 stall
                     between prod_r and the commit) must already beat OAI's older buffer in r5u2_a53_buf_valid. A claim that is
                     then not sent leaves the word: OAI's buffer loses -> a no-data block there (safe direction) */
    R5U2_DSB();
    R5U2_ST32(o->r5_tb[j->pid], R5U2_OWN(r->harq_epoch, j->tx_abs));
  }
  r5u2_r5_pst(r, o);
  return 1;
}

/* The commit (after the claim and the first prod_r: sent = 1; else sent = 0). The state change is small (release
  O(64) entries, triggers, owner word, one state publish that also clears the claim); the TB check word + record
  are queued to r5u2_r5_bg */
static inline void r5u2_r5_commit_x(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o, r5u2_job_t *j, int sent, int shadow)
{
  r5u2_harq_t *h = &r->h[j->pid];
  r->inflight = 0;
  if (a && !r5u2_r5_live(r, a, o)) /* fenced since the claim: publish nothing (the take-back counts the claim as sent) */
    return;
  if (!sent) {
    o->cnt[R5U2_C_NOTSENT]++;
    if (j->kind != R5U2_K_RETX)
      h->valid = 0;
    if (r->claim.valid) {
      r->claim.valid = 0;
      r5u2_r5_pst(r, o);
    }
  } else {
    r5u2_rep_t rep;
    memset(&rep, 0, sizeof rep);
    if (j->kind == R5U2_K_RETX) {
      j->chk = h->chk;
      o->cnt[R5U2_C_RETX]++;
    } else {
      /* head-of-line, one pass over the plan window (O(64)) */
      if (j->kind == R5U2_K_NEW && j->p.pad > 8) {
        uint32_t staged = 0, packed = 0;
        for (int q = 0; q < 2; q++)
          for (int i = 0; i < 32; i++) {
            const uint16_t sq = (uint16_t)(j->p.base[q] + i);
            if (sq == r->S.q[q].next)
              break;
            const fp_dent_t *e = &r->S.q[q].d[sq & (FP_DIR - 1)];
            const uint32_t k = e->lcid < 64 ? r->lck[e->lcid] : 0;
            if (e->used && !e->sent && k)
              staged |= 1u << (k - 1), packed |= (uint32_t)(j->p.map[q] >> i & 1) << (k - 1);
          }
        for (int k = 0; k < FP_MAX_LC; k++)
          if ((staged >> k & 1) && !(packed >> k & 1))
            R5U2_ST32(o->hol[k], o->hol[k] + 1);
      }
      const uint16_t b0[2] = {r->S.q[0].base, r->S.q[1].base};
      R5U2_RELEASE(&r->S, &j->p);
      for (int q = 0; q < 2; q++)
        r->base32[q] += (uint16_t)(r->S.q[q].base - b0[q]);
      if (j->p.phr)
        r->phr_done = j->phr_trig;
      if (j->p.bsr_type != FB_NONE)
        r->bsrp_done = j->bsrp_trig;
      if (r->bg.on) { /* one pending check word at a time (bounded: a TB per slot at most) */
        o->cnt[R5U2_C_BG_SYNC]++;
        r5u2_r5_bg(r, o, 0);
      }
      h->valid = 1, h->chk_ok = 0, h->tbs = j->tbs, h->tx_abs = j->tx_abs, h->tb_seq = ++r->tb_id;
      r->trusted[j->pid] = 1;
      if (!shadow) {
        R5U2_DSB();
        R5U2_ST32(o->r5_tb[j->pid], R5U2_OWN(r->harq_epoch, j->tx_abs));
      } else
        o->cnt[R5U2_C_SHADOW]++;
      o->cnt[j->kind == R5U2_K_NEW ? R5U2_C_NEW : R5U2_C_RETX_NOTB]++;
      if (j->kind == R5U2_K_NODATA_UNTRUSTED)
        o->cnt[R5U2_C_UNTRUSTED]++;
      if (!j->p.n_sdu)
        o->cnt[R5U2_C_NODATA]++;
    }
    rep.tx_abs = j->tx_abs, rep.pid = (uint8_t)j->pid, rep.kind = (uint8_t)j->kind;
    rep.bsr_type = j->p.bsr_type, rep.bsr_lcg = j->p.bsr_lcg, rep.bsr_idx = j->p.bsr_idx, rep.phr = j->p.phr, rep.ph = j->p.ph,
    rep.pcmax_b = j->p.pcmax_b;
    for (int q = 0; q < 2; q++)
      rep.base[q] = j->base32[q], rep.map[q] = j->p.map[q];
    rep.n_sdu = j->p.n_sdu, rep.sdu_bytes = j->p.sdu_bytes, rep.pad = j->p.pad, rep.tbs = j->tbs;
    rep.phr_trig = j->phr_trig, rep.bsrp_trig = j->bsrp_trig;
    if (j->kind == R5U2_K_RETX) {
      rep.chk = h->chk_ok ? h->chk : 0;
      r5u2_r5_rep_write(o, &rep);
    } else { /* the check word over the TB: chunked after the send (r5u2_r5_bg) */
      r->bg.on = 1, r->bg.pid = (uint8_t)j->pid, r->bg.pos = 0, r->bg.tbs = j->tbs, r->bg.h = 0x811C9DC5u ^ j->tbs;
      r->bg.rep = rep, r->bg.id = h->tb_seq;
    }
    r->claim.valid = 0;
    r5u2_r5_pst(r, o);
  }
  if (r->epoch_pend)
    r5u2_r5_apply_harq_epoch(r, o, r->c.harq_epoch);
}
static inline void r5u2_r5_commit(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o, r5u2_job_t *j, int sent)
{
  r5u2_r5_commit_x(r, a, o, j, sent, 0);
}
/* the A53 stays the only 0x16 writer (token / forward box / pacing off) */
static inline void r5u2_r5_commit_shadow(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o, r5u2_job_t *j)
{
  r5u2_r5_commit_x(r, a, o, j, 1, 1);
}
static inline int r5u2_r5_shadow_budget(r5u2_r5_t *o, int32_t slack_us, uint32_t est_us, uint32_t margin_us)
{
  if (slack_us < (int32_t)(est_us + margin_us)) {
    o->cnt[R5U2_C_SHD_SKIP]++;
    return 0;
  }
  return 1;
}

/* the R5's only TX ring Policy: lazy UL segments + reservation. The R5 is the ONLY writer of ring S, so a reservation
 * is local arithmetic.
 *  - a UL job may be CLAIMED only if no other UL job is open and free >= nseg + dl_res (else: not sent, commit(0), counted);
 *  - its segments are written (store -> slot copy) and published one at a time, the next not before `gap` after the previous;
 *  - a DL frame (PDSCH 0x12 / PDCCH 0x14 / MEAS 0x18: small) is published when due, BETWEEN UL segments, iff free >
 *    ul_left (the reserved slots stay free)
 *  - main-loop priority per iteration: DL frames due -> the next UL segment if due -> the UL grant (pack) -> bg -> import chunk.
 * Invariant (P10): after a claim, every reserved segment finds a free slot; DL frames never wait behind UL segments. */
typedef struct {
  uint32_t nslot, prod, ul_left, ul_next, dl_res, gap, next_at;
  uint32_t dl_sent, dl_refused, ul_refused, ul_jobs, ul_segs;
} r5u2_rs_t;
static inline void r5u2_rs_init(r5u2_rs_t *s, uint32_t nslot, uint32_t dl_res, uint32_t gap)
{
  memset(s, 0, sizeof *s);
  s->nslot = nslot, s->dl_res = dl_res, s->gap = gap;
}
static inline uint32_t r5u2_rs_free(const r5u2_rs_t *s, uint32_t cons) { return s->nslot - (s->prod - cons); }
static inline int r5u2_rs_ul_ok(r5u2_rs_t *s, uint32_t cons, uint32_t nseg)
{
  if (s->ul_left || r5u2_rs_free(s, cons) < nseg + s->dl_res) {
    s->ul_refused++;
    return 0;
  }
  return 1;
}
static inline void r5u2_rs_ul_open(r5u2_rs_t *s, uint32_t nseg, uint32_t now)
{
  s->ul_left = nseg, s->ul_next = 0, s->next_at = now, s->ul_jobs++;
}
static inline int r5u2_rs_ul_due(const r5u2_rs_t *s, uint32_t now) { return s->ul_left && (int32_t)(now - s->next_at) >= 0; }
static inline uint32_t r5u2_rs_ul_pub(r5u2_rs_t *s, uint32_t now) /* the caller wrote segment ul_next into slot prod % nslot */
{
  const uint32_t k = s->ul_next++;
  s->prod++, s->ul_left--, s->ul_segs++, s->next_at = now + s->gap;
  return k;
}
static inline int r5u2_rs_dl(r5u2_rs_t *s, uint32_t cons)
{
  if (r5u2_rs_free(s, cons) <= s->ul_left) {
    s->dl_refused++;
    return 0;
  }
  s->prod++, s->dl_sent++;
  return 1;
}

/* the UQ1 0x16 writer token */
static inline int r5u2_r5_ulw_poll(r5u2_r5st_t *r, const r5u2_a53_t *a, r5u2_r5_t *o, int ul_job_open)
{
  if (r->have_c && !r5u2_r5_live(r, a, o))
    return 0; /* a fenced R5 never acks and never writes */
  const uint32_t req = R5U2_LD32(a->ulw_req);
  if (req != R5U2_LD32(o->ulw_ack) && !ul_job_open) {
    R5U2_DSB();
    R5U2_ST32(o->ulw_ack, req);
    R5U2_DSB();
    r->ulw_gen_ack = req;
  }
  return (R5U2_LD32(o->ulw_ack) & 1u) != 0;
}
static inline int r5u2_a53_ulw_mine(const r5u2_a53_t *a, const r5u2_r5_t *o, uint32_t cons_r, int fenced)
{
  if (fenced)
    return 1;
  const uint32_t req = R5U2_LD32(a->ulw_req), ack = R5U2_LD32(o->ulw_ack);
  R5U2_DMB();
  const uint32_t lp = R5U2_LD32(o->ul_last_prod);
  return !(req & 1u) && ack == req && (int32_t)(cons_r - lp) >= 0;
}
#endif
