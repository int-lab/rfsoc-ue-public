/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_ul2.c: R5: uplink data path in comparison mode: imports staged SDUs, packs the MAC PDU, checks it. It
 *   sends nothing.
 */
#include <stdint.h>
#include <string.h>
#include "r5c_msg.h"
#include "r5s2_page.h" /* the r5s2 outcome table (read only: which CPU sent a slot's PDCCH job) */
#if defined(R5MB_R5)
static inline void r5s7_inv(const void *p, uint32_t n)
{
  if (!n)
    return;
  for (uintptr_t a = (uintptr_t)p & ~31u, e = (uintptr_t)p + n; a < e; a += 32u)
    __asm__ volatile("mcr p15, 0, %0, c7, c6, 1" ::"r"(a) : "memory"); /* DCIMVAC */
  __asm__ volatile("dsb" ::: "memory");
}
#define R5U2_R5_INV(p, n) r5s7_inv((const void *)(p), (uint32_t)(n))
static inline void r5s8_cinv(const void *p, uint32_t n) /* clean + invalidate by line (DCCIMVAC): the micro-benchmark's cold OCM / store */
{
  for (uintptr_t a = (uintptr_t)p & ~31u, e = (uintptr_t)p + n; a < e; a += 32u)
    __asm__ volatile("mcr p15, 0, %0, c7, c14, 1" ::"r"(a) : "memory");
  __asm__ volatile("dsb" ::: "memory");
}
#define R5S8_CINV(p, n) r5s8_cinv((const void *)(p), (uint32_t)(n))
#endif
#ifndef R5S8_CINV
#define R5S8_CINV(p, n) ((void)(p), (void)(n))
#endif
#include "r5s8_cpy.h" /* word-wide copies, the fast FNV, the mirror type */
static void r5s8_imp_begin(void *r, int q, const void *e);
static uint32_t r5s8_imp_chk(void *r, int q, uint32_t h, const uint8_t *src, uint32_t n);
static void r5s8_imp_done(void *r, int q, const void *e);
#define R5U2_IMP_BEGIN(r, q, e) r5s8_imp_begin((r), (q), (e))
#define R5U2_IMP_CHK(r, q, h, src, n) r5s8_imp_chk((r), (q), (h), (src), (n))
#define R5U2_IMP_DONE(r, q, e) r5s8_imp_done((r), (q), (e))
#include "r5u2.h"
#include "r5s6_ul2.h"

#define NPEND 32
#define IMP_BUDGET 1024u /* the initial / maximum chunk sizes (the learned rate shrinks them so a step stays <= R5S7_STEP_TARGET_US) */
#define BG_BUDGET 1024u
#define BG_BUDGET_NOW BG_BUDGET
#define ALLOWU(e, k) allow((e), (k))
#define FNV_CHUNK 1024u
#define COPY_CHUNK 2048u /* the segment copy in chunks (one 8-KiB segment per step) */
#define DEFER_MAX 2000u /* idle calls a pack may be deferred by the budget guard before it is skipped (~2 ms) */
#define TPU 100u        /* system-counter ticks per us (R5MB_TICKS_PER_US) */
/* the step scheduler's bounds */
#define R5S7_STEP_TARGET_US 25u   /* a streaming step's chunk is sized to take <= this (learned rate) */
#define R5S7_MARGIN_US 30u        /* a step must END at least this long before the next slot boundary */
#ifndef R5S7_SLOT_BUDGET_US /* the images keep this value */
#define R5S7_SLOT_BUDGET_US 250u  /* UL-2 work per 500-us slot at most (the DL path + the agent's probe keep the rest) */
#endif
#define R5S7_CHUNK_MIN 256u
#define R5S7_PACK_MAX_US 80u      /* the pack (one call of the pinned packer: not chunkable) runs only if its learned estimate is <= this
                                     (the hard bound of the longest UL-2 step; a larger estimate = the TB is skipped, cause BUDGET) */
#define R5S7_PACK_A (8u * TPU)    /* the pack's fixed part (QEMU: ~3.9 k instructions at 64 B) */
#define R5S7_IMP_POLL_TICKS (1000u * TPU) /* a full import (control snapshot + the fence word) at least every 1 ms even with nothing new */
enum { R5S7_SK_IMP = 0, R5S7_SK_COPY, R5S7_SK_FNV, R5S7_SK_BG, R5S8_SK_PULL, R5S7_SK_N }; /* the mirror pull */
#define PULL_CHUNK 2048u /* the background pull's largest chunk */
#define R5S9_PACK_MAX_US 140u     /* the longest pack the guard admits (80); the DCI window + the room rule keep it off the DL work */
#define R5S9_A_SEED_US 14u        /* the pack's fixed part, seed */
#define R5S9_A_SMALL 2048u        /* the fixed part is learned from data packs up to this TBS */
#define R5S9_B_LARGE 2049u        /* the per-KiB rate from data packs from this TBS (contiguous with pa: with an unseeded uncached rate a 4-kB pack is
     never admitted, a 2-3 kB one is - no slow-start lock-in) */
#define R5S9_EST_ADD (2u * TPU)   /* + 2 us on top of x 9/8 */
#define R5S9_DCI_LO_US 100u       /* the DCI window starts here (the DCI reaches the R5 at T + ~136 us at the earliest: dcilat) */
#define R5S9_DCI_HI_SEED_US 300u  /* its learned end (a high quantile of the group's arrival), seed */
#define R5S9_DCI_HI_MAX_US 470u
#define R5S9_ULF_MAGIC 0x55460000u /* hdr rsv[0] = magic | UL-first mode (the glue's UE_FAB_UL2_FIRST); else the default */
#ifndef R5S9_ULF_DEFAULT
#define R5S9_ULF_DEFAULT 1u
#endif
#define R5S9_SERVE_END_US 330u    /* the served deadline work ends by T + this: the PDSCH chain (<= 62 us) + send then leave the R5 by ~T + 410 us,
     before the A53's G5W wait ends (UE_FAB_R5S2_G5W_US 500: after it the A53 steals
     the PDSCH slot); the next strobe (T + 500) is far */
#ifndef R5S9B_IMP_CHUNK_MAX /* the images keep this value */
#define R5S9B_IMP_CHUNK_MAX 2048u    /* the largest import step (256 .. 1024 B by a learned per-KiB rate that sat at its cap) */
#endif
#ifndef R5S9B_IMP_STEP_GOAL_US /* the images keep this value */
#define R5S9B_IMP_STEP_GOAL_US 80u   /* the chunk doubles while a step takes <= half of this, halves above it */
#endif
#ifndef R5S9B_IMP_STEP_MAX_US /* the images keep this value */
#define R5S9B_IMP_STEP_MAX_US 160u   /* the import step's estimate never exceeds this (a run of interrupted steps cannot lock imports out) */
#endif
#define R5S9_K2_TIGHT 3u          /* mode 1 serves grants with K2 <= this (UL job deadline T + K2 x 500 - 650 < D_job T + 1300) */
#define R5S8_EST_MARGIN_8THS 9u

typedef struct {
  uint8_t valid, pid, newdata, ndi, k2, has_pull;
  uint8_t ulf, pcst;           /* UL-first flags, the slot's PDCCH-job state */
  uint16_t dci_us;             /* the DCI record's arrival at the R5 (t_seen) - T, us (0xFFFF unknown) */
  uint32_t tx_u, dl_u, tbs, defer, cause;
  uint64_t t_dci, T;
  int have_T;
  uint16_t frame_tx, slot_tx;
  r5s6_pull_t pull;
  uint64_t t_pull;
} pend_t;

static struct {
  const r5s6_plat_t *p;
  uint8_t *shm;
  r5s6_page_t *pg;
  r5mb_tx_t *shd2;
  r5s6_hdr_t *hdr;
  r5u2_a53_t *A;
  r5u2_r5_t *O;
  r5s6_r5x_t *X;
  uint8_t *ring0, *ring1, *store, *scr;
  int on, have_cfg;
  uint32_t cfg_gen, cfg_seq;
  fp_cfg_t cfg;
  r5u2_r5st_t R;
  pend_t pend[NPEND];
  uint32_t pull_rd;
  uint32_t last_dl_u;
  uint8_t vndi[16]; /* the NDI bit r5u2's mirror sees */
  uint64_t T_last;
  /* the job in progress */
  int phase; /* 0 none, 1 copy segments, 2 check word, 3 post */
  pend_t g;
  r5u2_job_t j;
  r5s6_shd_t rec;
  uint32_t seg, fnv, fnv_pos;
  uint64_t t_job0;
  /* the step scheduler */
  uint32_t cpos;               /* the copy's TB offset (chunked) */
  uint32_t tpk[R5S7_SK_N];     /* learned cost, system-counter ticks (10 ns) per KiB, of the streaming step kinds */
  uint32_t pack_b;              /* learned pack cost: R5S7_PACK_A + pack_b x TBS / 1024 ticks (pack_b = ticks per KiB) */
  uint32_t pa;                 /* the pack's learned fixed part (ticks) */
  uint32_t dci_hi;             /* the learned end of the DCI window (us after T) */
  int serving;                 /* inside r5s9_serve (UL first) */
  uint64_t serve_limit;        /* the served work must end by this */
  int ulf_grp;                 /* the current DCI group went UL first (grants get the flag) */
  int ulf_desk;
  uint64_t t_seen_grp;         /* the current DCI group's arrival at the R5 */
  uint32_t serve_k2max;        /* the grants r5s9_serve may start (mode 1: K2 <= 3; mode 2: all) */
  uint32_t pmiss;              /* pmiss x (SDU bytes outside the mirror) / 1024 ticks (pack_b is then the all-in-mirror rate) */
  int mir_on;                  /* the mirror is in use */
  uint32_t hit0, miss0;        /* r5s8_mir's byte counters before the current pack */
  uint64_t imp_full_t;         /* the last import call that read the control snapshot */
  uint64_t slot_t0;            /* the slot the per-slot UL-2 budget counts in */
  uint32_t slot_used;
  int unguarded;
  int hold;
  /* at the end */
  uint32_t a20_last;           /* the slot number (sfn x 20 + sl) of the last group done (T_last's slot) */
  uint16_t grp_a20[20];        /* per slot index, the slot number of the last DCI group done there */
  uint32_t grp_have;           /* slot indices that ever carried a DCI group (bit mask) */
  uint32_t imp_step;           /* the learned time of one full import step (imp_chunk bytes), ticks - the step's estimate */
  uint32_t imp_chunk;          /* staged bytes one import step checks (256 .. R5S9B_IMP_CHUNK_MAX, doubled / halved by imp_step) */
} S6;

static inline volatile uint32_t *K(void) { return S6.pg->k; }
static inline void kinc(int k) { S6.pg->k[k]++; }
static inline void kmax(int k, uint32_t v)
{
  if (v > S6.pg->k[k])
    S6.pg->k[k] = v;
}

#ifndef R5S8_MIR_Q0
#define R5S8_MIR_Q0 2048u   /* Q_hi (SRBs: RRC / NAS, small; a larger entry is read from the ring) */
#endif
#ifndef R5S8_MIR_Q1
#define R5S8_MIR_Q1 32768u  /* Q_lo (DRBs): >= the largest TB (R5U2_TB_MAX 27 648) */
#endif
_Static_assert(!(R5S8_MIR_Q0 & (R5S8_MIR_Q0 - 1u)) && !(R5S8_MIR_Q1 & (R5S8_MIR_Q1 - 1u)), "s8: mirror sizes are powers of two");
_Static_assert(R5S6_QHI_BYTES % R5S8_MIR_Q0 == 0u && R5S6_QLO_BYTES % R5S8_MIR_Q1 == 0u, "s8: a mirror size divides its ring size");
static uint8_t g_mir0[R5S8_MIR_Q0] __attribute__((aligned(32))); /* R5: OCM bss (r5_tcm4: *r5s6_ul2.o(.bss) -> .ocm_bss) */
static uint8_t g_mir1[R5S8_MIR_Q1] __attribute__((aligned(32)));
static r5s8_mir_t g_mir;
static struct {
  uint32_t mbase[2], mcnt[2];                /* the interval = the live entries [mbase, mbase + mcnt) (seq32) */
  uint8_t cur[2];                            /* the entry the import is checking is being copied into the mirror */
  uint32_t echk[2][FP_DIR];                  /* per imported entry: the check word its import verified (for the pull; every live entry
                                                was imported, so the slot of a live seq is its own) */
  uint8_t pon[2];
  uint32_t pseq[2], ppos[2];                 /* the background pull in progress */
  uint8_t pfail[2];
  uint32_t pfail_seq[2];                     /* an entry whose pulled copy did not verify: not retried until the head moves */
} M8;
static inline uint32_t plen8(uint32_t len) { return (len + 7u) & ~7u; }
static void mir_reset(int q, uint32_t lo, uint32_t base)
{
  g_mir.lo[q] = lo, g_mir.span[q] = 0, M8.mbase[q] = base, M8.mcnt[q] = 0, M8.pon[q] = 0;
}
static void mir_init(void)
{
  memset(&g_mir, 0, sizeof g_mir), memset(&M8, 0, sizeof M8);
  g_mir.buf[0] = g_mir0, g_mir.buf[1] = g_mir1, g_mir.msz[0] = R5S8_MIR_Q0, g_mir.msz[1] = R5S8_MIR_Q1;
  g_mir.ring[0] = S6.ring0, g_mir.ring[1] = S6.ring1, g_mir.qsz[0] = R5S6_QHI_BYTES, g_mir.qsz[1] = R5S6_QLO_BYTES;
  r5s8_mir = &g_mir, S6.mir_on = 1;
}
/* the FRONT SYNC: the interval starts at the oldest live entry (base); released entries leave it; a queue reset / numbering jump /
   a head beyond the interval empties it (the live entries after it are pulled again, never trusted) */
static void mir_sync(int q)
{
  const r5u2_r5st_t *r = &S6.R;
  const fp_queue_t *Q = &r->S.q[q];
  const uint32_t base = r->base32[q], next = r->next32[q];
  if (base == next) { /* drained (normal) or a queue reset (epoch / restart / new LC table): empty at the write offset */
    if (g_mir.span[q] || g_mir.lo[q] != Q->wr || M8.mbase[q] != base) {
      if (g_mir.span[q] && (base != M8.mbase[q] + M8.mcnt[q] || (g_mir.lo[q] + g_mir.span[q]) % Q->size != Q->wr))
        kinc(R5S6_K_S8_MIR_RESET); /* not simply drained: a reset / numbering jump */
      mir_reset(q, Q->wr, base);
    }
    return;
  }
  const uint32_t lo_new = Q->d[base & (FP_DIR - 1)].off, k = base - M8.mbase[q];
  if (!k) {
    if (lo_new != g_mir.lo[q])
      kinc(R5S6_K_S8_MIR_RESET), mir_reset(q, lo_new, base);
    return;
  }
  const uint32_t dist = (lo_new + Q->size - g_mir.lo[q]) % Q->size;
  if ((int32_t)k < 0 || k >= M8.mcnt[q] || dist > g_mir.span[q]) {
    if ((int32_t)k < 0 || k > M8.mcnt[q] || (k < M8.mcnt[q] && dist > g_mir.span[q]))
      kinc(R5S6_K_S8_MIR_RESET); /* k == mcnt: the head simply moved past the interval (its next entries are pulled) */
    mir_reset(q, lo_new, base);
    return;
  }
  g_mir.lo[q] = lo_new, g_mir.span[q] -= dist, M8.mbase[q] = base, M8.mcnt[q] -= k;
}
/* the import hooks (r5u2_r5_imp_step / r5u2_r5_import) */
static void r5s8_imp_begin(void *rv, int q, const void *ev)
{
  const r5u2_ent_t *e = (const r5u2_ent_t *)ev;
  (void)rv;
  M8.cur[q] = 0;
  if (!S6.mir_on)
    return;
  mir_sync(q);
  M8.cur[q] = (g_mir.lo[q] + g_mir.span[q]) % S6.R.S.q[q].size == e->off && g_mir.span[q] + plen8(e->len) <= g_mir.msz[q] &&
              M8.mbase[q] + M8.mcnt[q] == S6.R.next32[q];
}
static uint32_t r5s8_imp_chk(void *rv, int q, uint32_t h, const uint8_t *src, uint32_t n)
{
  (void)rv;
  if (!M8.cur[q])
    return r5u2_chk_run(h, src, n);
  const uint32_t ms = g_mir.msz[q], mo = (uint32_t)(src - S6.R.mem.ring[q]) & (ms - 1u);
  uint32_t a = ms - mo;
  if (a > n)
    a = n;
  if (a < n && (a & 3u)) {
    M8.cur[q] = 0;
    return r5u2_chk_run(h, src, n);
  }
  uint8_t *m = g_mir.buf[q];
  r5s8_cpy(m + mo, src, a);
  if (n > a)
    r5s8_cpy(m, src + a, n - a);
  h = r5u2_chk_run(h, m + mo, a); /* the check word over the MIRROR's bytes: what the import verifies is what the packer will copy */
  h = n > a ? r5u2_chk_run(h, m, n - a) : h;
  return h;
}
static void r5s8_imp_done(void *rv, int q, const void *ev)
{
  const r5u2_ent_t *e = (const r5u2_ent_t *)ev;
  (void)rv;
  const uint32_t seq = S6.R.next32[q] - 1u;
  M8.echk[q][seq & (FP_DIR - 1)] = e->chk;
  if (!M8.cur[q])
    return;
  M8.cur[q] = 0;
  mir_sync(q);
  if ((g_mir.lo[q] + g_mir.span[q]) % S6.R.S.q[q].size == e->off && g_mir.span[q] + plen8(e->len) <= g_mir.msz[q] &&
      M8.mbase[q] + M8.mcnt[q] == seq) {
    g_mir.span[q] += plen8(e->len), M8.mcnt[q]++;
    kinc(R5S6_K_S8_MIR_IMP_ENT);
  }
}
/* the check word of entry (seq, len, lcid, lcg, off) over the MIRROR's copy (= r5u2_ent_chk over the ring's bytes) */
static uint32_t mir_run(int q, uint32_t h, uint32_t ro, uint32_t n)
{
  const uint32_t ms = g_mir.msz[q], mo = ro & (ms - 1u);
  uint32_t a = ms - mo;
  if (a > n)
    a = n;
  h = r5u2_chk_run(h, g_mir.buf[q] + mo, a);
  return n > a ? r5u2_chk_run(h, g_mir.buf[q], n - a) : h;
}
static uint32_t mir_ent_chk(int q, uint32_t seq, const fp_dent_t *d)
{
  const uint32_t qs = S6.R.S.q[q].size;
  uint32_t h = 0x811C9DC5u;
  h = r5u2_mix(h, seq), h = r5u2_mix(h, (uint32_t)d->len | (uint32_t)d->lcid << 16 | (uint32_t)d->lcg << 24), h = r5u2_mix(h, d->off);
  const uint32_t a1 = qs - d->off < d->len ? qs - d->off : d->len;
  h = mir_run(q, h, d->off, a1);
  return d->len > a1 ? mir_run(q, h, 0, d->len - a1) : h;
}

int r5s6_rs_ul_publish(void)
{
  if (S6.pg)
    kinc(R5S6_K_UL_FRAMES_WRITTEN); /* never reached: the shadow has no ring-S path */
  return -1;
}

int r5s6_init(const r5s6_plat_t *p, uint8_t *shm, uint32_t len, uint8_t *store, r5mb_tx_t *shd2) /* store */
{
  memset(&S6, 0, sizeof S6);
  S6.p = p, S6.shm = shm, S6.shd2 = shd2;
  S6.hold = -1;
  S6.pg = (r5s6_page_t *)(shm + R5S6_OFF);
  memset((void *)S6.pg, 0, sizeof *S6.pg);
  S6.pg->magic = R5S6_MAGIC, S6.pg->version = R5S6_VERSION, S6.pg->bytes = sizeof *S6.pg, S6.pg->n_k = R5S6_K_N;
  K()[R5S6_K_SHM_LEN] = len;
  /* room check: the 1-MiB carve-out (the first 256 KiB of the other parts + the UL-2 area); else the UL-2 part stays OFF */
  _Static_assert(R5S6_STORE_OFF + R5U2_NPID * R5U2_TB_MAX <= R5S6_SHM_BYTES, "store");
  _Static_assert(R5S6_A53_OFF + sizeof(r5u2_a53_t) <= R5S6_R5_OFF, "A53 block");
  _Static_assert(R5S6_HDR_OFF + sizeof(r5s6_hdr_t) <= R5S6_A53_OFF, "header");
  _Static_assert(R5S6_R5_OFF + sizeof(r5u2_r5_t) <= R5S6_R5X_OFF, "R5 block");
  _Static_assert(R5S6_QHI_OFF >= R5S6_WB_OFF && R5S6_QLO_OFF + R5S6_QLO_BYTES <= R5S6_WB_OFF + R5S6_WB_BYTES && R5S6_QHI_OFF + R5S6_QHI_BYTES <= R5S6_QLO_OFF, "s7: rings = the WB window");
  _Static_assert(R5S6_HDR_OFF >= R5S6_WB_OFF + R5S6_WB_BYTES && R5S6_A53_OFF >= R5S6_WB_OFF + R5S6_WB_BYTES, "s7: nothing but the rings in the WB window");
  _Static_assert((R5S6_WB_OFF & (R5S6_WB_BYTES - 1u)) == 0u && (1u << R5S6_WB_LOG2) == R5S6_WB_BYTES, "s7: one aligned MPU region");
  _Static_assert(R5S6_SCR_OFF + R5S6_NSCR * R5S6_SCR_STRIDE <= R5S7_DBOX_AREA && R5S7_DBOX_AREA + 0x1100u <= R5S6_STORE_OFF, "s7: scratch / box");
  _Static_assert(R5S6_UL2_OFF + R5S6_MAP_BYTES >= R5S6_SCR_OFF + R5S6_NSCR * R5S6_SCR_STRIDE, "s7: the glue's map");
  _Static_assert(R5S6_SEG_PAY0 + 128u <= R5S6_SCR_STRIDE && R5S6_SEG_PAY + 128u <= R5S6_SCR_STRIDE, "segments");
  if (len < R5S6_SHM_BYTES) {
    K()[R5S6_K_STATE] = R5S6_ST_NOROOM;
    return R5S6_ST_NOROOM;
  }
  S6.hdr = (r5s6_hdr_t *)(shm + R5S6_HDR_OFF);
  S6.A = (r5u2_a53_t *)(shm + R5S6_A53_OFF);
  S6.O = (r5u2_r5_t *)(shm + R5S6_R5_OFF);
  S6.X = (r5s6_r5x_t *)(shm + R5S6_R5X_OFF);
  S6.ring0 = shm + R5S6_QHI_OFF, S6.ring1 = shm + R5S6_QLO_OFF, S6.scr = shm + R5S6_SCR_OFF;
  S6.store = store ? store : shm + R5S6_STORE_OFF; /* r5tbs (board) */
  _Static_assert(R5U2_NPID * R5U2_TB_MAX <= 16u * 27648u, "s7: the store fits r5tbs (fw/ue_r5_s7.c asserts 16 x 27 KiB <= 512 KiB)");
  memset((void *)S6.O, 0, sizeof *S6.O);
  memset((void *)S6.X, 0, sizeof *S6.X);
  S6.X->magic = R5S6_HDR_MAGIC;
  S6.on = 1;
  S6.tpk[R5S7_SK_IMP] = 7450u, S6.tpk[R5S7_SK_COPY] = 8800u, S6.tpk[R5S7_SK_FNV] = 19350u, S6.tpk[R5S7_SK_BG] = 5250u;
  S6.pack_b = 3630u; /* 36.3 ns/B: large TBS wait until small packs teach the real (cached) rate */
  S6.tpk[R5S8_SK_PULL] = 7450u; /* the pull = the import's read path (the uncached rate measured on the board, as the import's) */
  S6.pmiss = 3630u; /* the board's boot micro-benchmark (r5s6_mbench, before arming) replaces them with the measured rates (no slow start
       on the board) */
  mir_init();
  S6.pa = 800u;
  S6.pa = R5S9_A_SEED_US * TPU, S6.dci_hi = R5S9_DCI_HI_SEED_US;
  S6.ulf_desk = -1;
  S6.imp_step = R5S7_STEP_TARGET_US * TPU, S6.imp_chunk = R5S7_CHUNK_MIN; /* start small (the memory may be uncached) */
  S6.on = 1;
  K()[R5S6_K_STATE] = R5S6_ST_ON;
  return R5S6_ST_ON;
}

/* the LC table (A53 header, seqlock): a new generation = a fresh r5u2 R5 state (every pid untrusted, staging adopted at import) */
static void cfg_poll(void)
{
  r5s6_hdr_t *h = S6.hdr;
  const uint32_t s0 = R5U2_LD32(h->cfg_seq);
  if (s0 == S6.cfg_seq || (s0 & 1u))
    return;
  R5U2_DMB();
  uint8_t c[32];
  memcpy(c, h->cfg, 32);
  const uint32_t gen = h->cfg_gen, chk = h->cfg_chk, hz = h->horizon;
  R5U2_DMB();
  if (R5U2_LD32(h->cfg_seq) != s0 || r5s6_cfg_chk(c, gen) != chk)
    return;
  S6.cfg_seq = s0;
  if (S6.have_cfg && gen == S6.cfg_gen)
    return;
  memset(&S6.cfg, 0, sizeof S6.cfg);
  for (int r = 0; r < FP_MAX_LC; r++)
    S6.cfg.lc[r].used = c[3 * r], S6.cfg.lc[r].lcid = c[3 * r + 1], S6.cfg.lc[r].lcg = c[3 * r + 2];
  S6.cfg.phr_cfg = c[24];
  r5u2_r5_init(&S6.R, S6.O, &S6.cfg, S6.ring0, S6.ring1, S6.store, R5S6_QHI_BYTES, R5S6_QLO_BYTES, 0);
  S6.R.imp_budget = IMP_BUDGET, S6.R.bg_budget = BG_BUDGET, S6.R.shadow = 1;
  S6.R.horizon = hz ? hz : 2;
  S6.cfg_gen = gen, S6.have_cfg = 1;
  S6.phase = 0;
  for (int q = 0; q < 2; q++) /* a fresh state: nothing mirrored */
    mir_reset(q, 0, 0);
  memset(S6.pend, 0, sizeof S6.pend);
  K()[R5S6_K_CFG_GEN] = gen;
  kinc(R5S6_K_CFG_INIT);
}

static int ref_get(uint32_t *u, uint32_t *a20)
{
  r5s6_hdr_t *h = S6.hdr;
  for (int t = 0; t < 3; t++) {
    const uint32_t s0 = R5U2_LD32(h->ref_seq);
    if (!s0 || (s0 & 1u))
      continue;
    R5U2_DMB();
    const uint32_t ru = h->ref_u, ra = h->ref_a20;
    R5U2_DMB();
    if (R5U2_LD32(h->ref_seq) == s0) {
      *u = ru, *a20 = ra;
      return 1;
    }
  }
  return 0;
}

void r5s6_grant(const r5u_pusch_shd_t *s, int sfn, int sl, uint64_t T, int have_T)
{
  if (!S6.on)
    return;
  kinc(R5S6_K_GRANTS);
  if (R5U2_LD32(S6.hdr->arm) != 1u) {
    kinc(R5S6_K_NOREF);
    return;
  }
  cfg_poll();
  uint32_t ru, ra;
  if (!S6.have_cfg) {
    kinc(R5S6_K_NOCFG);
    return;
  }
  if (!ref_get(&ru, &ra)) {
    kinc(R5S6_K_NOREF);
    return;
  }
  const uint32_t dl_u = r5s6_u_of((uint32_t)sfn * 20u + (uint32_t)sl, ru, ra);
  const uint32_t tx_u = r5s6_u_of(((uint32_t)s->frame_tx & 1023u) * 20u + s->slot_tx, ru, ra);
  /* r5u_pusch_shd_t.ndi = OAI's PUSCH PDU new_data_indicator = the NEW-DATA CALL of OAI's own HARQ code on the R5, not
    the DCI's raw bit: r5u2 keeps its own NDI mirror, so it gets a bit that toggles exactly on that call */
  const int pid = s->pid & 15;
  if (s->ndi & 1)
    S6.vndi[pid] ^= 1u;
  const int ndi = S6.vndi[pid];
  const int nd = r5u2_r5_dci(&S6.R, S6.O, dl_u, tx_u, pid, ndi);
  kinc(R5S6_K_DCI);
  S6.last_dl_u = dl_u;
  int f = -1;
  for (int i = 0; i < NPEND; i++)
    if (!S6.pend[i].valid) {
      f = i;
      break;
    }
  if (f < 0) {
    kinc(R5S6_K_PEND_FULL);
    return;
  }
  pend_t *g = &S6.pend[f];
  memset(g, 0, sizeof *g);
  g->valid = 1, g->pid = (uint8_t)pid, g->newdata = (uint8_t)nd, g->ndi = (uint8_t)ndi;
  g->tx_u = tx_u, g->dl_u = dl_u, g->tbs = (uint32_t)s->tb_size_lo | (uint32_t)s->tb_size_hi << 16;
  g->k2 = (uint8_t)(tx_u - dl_u), g->t_dci = S6.p->now(), g->T = T, g->have_T = have_T;
  g->frame_tx = s->frame_tx, g->slot_tx = s->slot_tx;
  g->ulf = S6.ulf_grp ? 1u : 0u;
  g->dci_us = 0xFFFFu;
  if (have_T && S6.t_seen_grp >= T && S6.t_seen_grp - T < 0xFFFEu * (uint64_t)TPU)
    g->dci_us = (uint16_t)((S6.t_seen_grp - T) / TPU);
  {
    const uint32_t a20 = ((uint32_t)sfn * 20u + (uint32_t)sl) % R5S2_A20;
    const uint32_t w0 = *(const volatile uint32_t *)&r5s2_tab(S6.shm, R5S2_C_PC)[a20 % R5S2_NTAB].w0;
    g->pcst = (uint8_t)((w0 & 0xFFFFu) == a20 ? (w0 >> 16) & 15u : 15u);
    kinc(g->pcst == R5S2_E_SENT ? R5S6_K_S9_PC_R5 : R5S6_K_S9_PC_OTHER);
  }
}

void r5s6_group_done(int sfn, int sl, uint64_t T, int have_T)
{
  if (!S6.on || !S6.have_cfg)
    return;
  if (have_T) {
    S6.T_last = T;
    const uint32_t a = ((uint32_t)sfn * 20u + (uint32_t)sl) % 20480u, ix = (uint32_t)sl % 20u; /* this slot index carries DCI groups */
    S6.a20_last = a, S6.grp_a20[ix] = (uint16_t)a;
    if (!(S6.grp_have >> ix & 1u)) S6.grp_have |= 1u << ix, K()[R5S6_K_S9B_GRP_SLOTS] = S6.grp_have;
  }
  if (have_T) { /* the DCI window's end = a high quantile of the group's done time after T (up by half the excess, down 1/256 per
       group: a rare late group - an A53-sent PDCCH slot - widens the window for ~100 ms, not for
       seconds) */
    const uint64_t now = S6.p->now();
    uint32_t us = now > T ? (uint32_t)((now - T) / TPU) : 0u;
    if (us > R5S9_DCI_HI_MAX_US) us = R5S9_DCI_HI_MAX_US;
    if (us + 10u > S6.dci_hi) S6.dci_hi += (us + 10u - S6.dci_hi + 1u) / 2u;
    else S6.dci_hi -= S6.dci_hi / 256u;
    if (S6.dci_hi < R5S9_DCI_LO_US + 20u) S6.dci_hi = R5S9_DCI_LO_US + 20u;
    K()[R5S6_K_S9_DCI_HI_US] = S6.dci_hi;
  }
  uint32_t ru, ra;
  if (!ref_get(&ru, &ra))
    return;
  r5u2_r5_dci_done(S6.O, r5s6_u_of((uint32_t)sfn * 20u + (uint32_t)sl, ru, ra));
  kinc(R5S6_K_DCI_DONE);
}

/* shadow only: entries of the staging that belong to no packed TB (a pull without a grant, a no-data decision) are released as if
   sent (their bytes went on air in OAI's own TB), so the staging stays in step with OAI's pulls. Released up to to[q] (only entries
   already imported). */
static void discard_to(const uint32_t to[2])
{
  r5u2_r5st_t *r = &S6.R;
  int any = 0;
  for (int q = 0; q < 2; q++)
    while ((int32_t)(to[q] - r->base32[q]) > 0 && (int32_t)(r->next32[q] - r->base32[q]) > 0) {
      uint32_t n = to[q] - r->base32[q], m = r->next32[q] - r->base32[q];
      if (n > m) n = m;
      if (n > 32) n = 32;
      fp_pack_t p;
      memset(&p, 0, sizeof p);
      p.base[q] = r->S.q[q].base, p.map[q] = n == 32 ? 0xFFFFFFFFu : (1u << n) - 1u;
      const uint16_t b0 = r->S.q[q].base;
      R5U2_RELEASE(&r->S, &p);
      const uint16_t mv = (uint16_t)(r->S.q[q].base - b0);
      if (!mv)
        break;
      r->base32[q] += mv, any = 1;
    }
  if (any)
    r5u2_r5_pst(r, S6.O);
}

static void rec_base(r5s6_shd_t *x, const pend_t *g)
{
  memset(x, 0, sizeof *x);
  x->frame_tx = g->frame_tx, x->slot_tx = g->slot_tx, x->pid = g->pid, x->newdata = g->newdata, x->ndi = g->ndi, x->k2 = g->k2;
  x->tx_u = g->tx_u, x->tbs = g->tbs, x->cause = g->cause, x->defer = g->defer, x->t_dci_lo = (uint32_t)g->t_dci;
  if (g->has_pull)
    x->oai_fnv = g->pull.oai_fnv, x->pull_seq = g->pull.seq, x->t_pull_lo = (uint32_t)g->t_pull;
  x->slack3_us = x->slack2_us = x->slack_k2_us = (int32_t)0x80000000;
  /* per grant, the DCI time and the PDCCH-job sender of its DL slot: rsv[3] = the PDCCH entry state in the r5s2 page
    (2 = the R5 sent the job, 4 refused / 0 none = the A53's, 3 withdrawn, 15 not this slot's entry) | UL-first
    flags << 8; rsv[4] = (DCI record arrival - T) us | us << 16 (0xFFFF = no T) */
  x->rsv[3] = (uint32_t)g->pcst | (uint32_t)g->ulf << 8;
  {
    const uint32_t tg = g->have_T && g->t_dci >= g->T ? (uint32_t)((g->t_dci - g->T) / TPU) : 0xFFFFu;
    x->rsv[4] = (uint32_t)g->dci_us | (tg > 0xFFFEu ? 0xFFFFu : tg) << 16;
  }
}
static void post(const r5s6_shd_t *x)
{
  void *b = r5mb_tx_claim(S6.shd2);
  if (!b) {
    kinc(R5S6_K_SHD2_FULL);
    return;
  }
  memcpy(b, x, sizeof *x);
  r5mb_tx_post(S6.shd2, R5C_T_UL2_SHADOW, sizeof *x, x->tx_u);
  kinc(R5S6_K_POSTED);
}
static void skip(pend_t *g, uint32_t cause, int kc)
{
  g->cause |= cause;
  r5s6_shd_t x;
  rec_base(&x, g);
  x.act = R5S6_ACT_SKIP;
  kinc(kc);
  post(&x);
  g->valid = 0;
  /* the skipped TB's staged entries are on air in OAI's TB: release them NOW. Only the imported ones, only in the
    pull's staging epoch; never while a job is open (skip runs from try_start only: phase 0, nothing in flight) */
  if (g->has_pull && !g->pull.flags && S6.R.have_c && S6.R.stg_epoch == g->pull.stg_epoch && !S6.R.inflight) {
    const uint32_t b0 = S6.R.base32[0] + S6.R.base32[1];
    discard_to(g->pull.pub_after);
    if (S6.R.base32[0] + S6.R.base32[1] != b0)
      kinc(R5S6_K_S8_SKIP_REL);
  }
}

/* the pull ring: attach each new pull to the pending grant of its TX slot */
static int pull_scan(void)
{
  r5s6_hdr_t *h = S6.hdr;
  const uint32_t wr = R5U2_LD32(h->pull_wr);
  int did = 0;
  while (S6.pull_rd != wr && did < 4) {
    R5U2_DMB();
    r5s6_pull_t p;
    memcpy(&p, (const void *)&h->pull[S6.pull_rd % R5S6_NPULL], sizeof p);
    did++;
    if (p.seq != S6.pull_rd || r5s6_pull_chk(&p) != p.chk) {
      if ((int32_t)(wr - S6.pull_rd) > (int32_t)R5S6_NPULL - 2) { /* overwritten: lost */
        kinc(R5S6_K_PULL_BAD);
        S6.pull_rd++;
        continue;
      }
      break; /* not complete yet */
    }
    S6.pull_rd++;
    S6.X->pull_rd = S6.pull_rd;
    kinc(R5S6_K_PULLS);
    pend_t *g = 0;
    for (int i = 0; i < NPEND; i++)
      if (S6.pend[i].valid && S6.pend[i].tx_u == p.tx_u && S6.pend[i].newdata && !S6.pend[i].has_pull)
        g = &S6.pend[i];
    if (!g) { /* OAI built a new TB the R5 has no new-data grant for (a DCI 0_0 / a missed or mis-called DCI): its entries are
                 discarded when the next pack starts (cause LEFTOVER there) */
      kinc(R5S6_K_PULL_NOGRANT);
      continue;
    }
    g->pull = p, g->has_pull = 1, g->t_pull = S6.p->now();
    if (p.flags)
      g->cause |= R5S6_C_PUTFAIL;
  }
  return did;
}

/* the budget guard (seeded conservatively, the board measures): the pack's estimated time by TBS vs the time to the
   next slot boundary (DL work comes with each slot strobe) */
/* the guard for EVERY step: est_ticks + the margin must fit before the next slot boundary (T_last + k x 500 us: the
  strobe's DL work, the next PDCCH job build) and inside the per-slot UL-2 budget. No slot reference yet: only
  steps <= the step target. */
/* does the slot starting at slot0 (> T_last, a whole number of slots after it) expect a DCI group? Its slot index
  carried one, one or two frames ago (the TDD pattern: the UL slots never do). Unknown (no group yet) = expected. */
static int r5s9b_grp_expected(uint64_t slot0)
{
#if defined(R5S9B_NOWIN)
  (void)slot0;
  return 0;
#elif defined(R5S9B_WIN_ALL)
  (void)slot0;
  return 1;
#else
  if (!S6.grp_have || slot0 <= S6.T_last)
    return 1;
  const uint64_t n = (slot0 - S6.T_last) / (500u * TPU);
  if (n >= 40u)
    return 1; /* no group for >= 2 frames: nothing learned applies */
  const uint32_t a = (S6.a20_last + (uint32_t)n) % 20480u, ix = a % 20u;
  if (!(S6.grp_have >> ix & 1u))
    return 0;
  const uint32_t d = (a + 20480u - S6.grp_a20[ix]) % 20480u;
  return d <= 40u;
#endif
}
static int allow(uint32_t est_ticks, int kind)
{
  if (S6.unguarded)
    return 1;
  const uint64_t now = S6.p->now();
  if (S6.serving) { /* UL first - only the deadline work (pack, segment copy), and only if it ends by the serve limit */
    if (kind != R5S6_B_PACK && kind != R5S6_B_COPY)
      return 0;
    if (now + est_ticks > S6.serve_limit) {
      kinc(R5S6_K_S9_SERVE_CUT);
      return 0;
    }
    return 1;
  }
  if (!S6.T_last) {
    if (est_ticks <= R5S7_STEP_TARGET_US * TPU)
      return 1;
    kinc(R5S6_K_S7_DEFER_ROOM);
    return 0;
  }
  const uint64_t since = (now - S6.T_last) % (500u * TPU), slot0 = now - since;
  if (slot0 != S6.slot_t0)
    S6.slot_t0 = slot0, S6.slot_used = 0;
  const uint32_t room = (uint32_t)(500u * TPU - since);
  /* the DCI WINDOW: while this slot's DCI group is not done (T_last is the T of the last group done), a step must end
    before T + R5S9_DCI_LO_US or start after T + the learned window end (the group's work never waits behind a long pack);
    only in
     a slot that is expected to carry a DCI group (its slot index carried one, one or two frames ago) */
  if (slot0 != S6.T_last && since < (uint64_t)S6.dci_hi * TPU && since + est_ticks > (uint64_t)R5S9_DCI_LO_US * TPU) {
    if (!r5s9b_grp_expected(slot0)) {
      kinc(R5S6_K_S9B_WIN_NOGRP);
    } else {
      kinc(R5S6_K_S9_DCIWIN);
      return 0;
    }
  }
  if (est_ticks + R5S7_MARGIN_US * TPU > room) {
    kinc(R5S6_K_S7_DEFER_ROOM);
    if (kind == R5S6_B_PACK)
      (void)r5u2_r5_shadow_budget(S6.O, (int32_t)(room / TPU), est_ticks / TPU, R5S7_MARGIN_US); /* r5u2's shd_skip count */
    return 0;
  }
  if (S6.slot_used + est_ticks > R5S7_SLOT_BUDGET_US * TPU) {
    kinc(R5S6_K_S7_DEFER_SLOT);
    return 0;
  }
  return 1;
}
static void spent(uint64_t t0)
{
  const uint64_t now = S6.p->now();
  if (now - (S6.T_last ? (now - S6.T_last) % (500u * TPU) : 0u) == S6.slot_t0)
    S6.slot_used += (uint32_t)(now - t0);
}
/* the chunk of a streaming step: as many bytes as fit the step target at the learned rate (word multiple, >= R5S7_CHUNK_MIN) */
static uint32_t chunk(int sk, uint32_t cap)
{
  uint32_t n = (uint32_t)((uint64_t)R5S7_STEP_TARGET_US * TPU * 1024u / (S6.tpk[sk] ? S6.tpk[sk] : 1u));
  if (n > cap) n = cap;
  if (n < R5S7_CHUNK_MIN) n = R5S7_CHUNK_MIN;
  return n & ~3u;
}
/* learn a streaming kind's cost: up at once, down by 1/64 per step (a cold-cache outlier keeps the next chunks small for a while) */
static void learn(int sk, uint32_t ticks, uint32_t bytes)
{
  if (bytes < 128u)
    return;
  uint32_t obs = (uint32_t)((uint64_t)ticks * 1024u / bytes);
  /* an interrupt / a preemption inside a step inflates one sample: up by at most 2x per sample, never above 2x the measured uncached
    rate (the worst real memory path) - otherwise one outlier could make every chunk "too long" forever (no step = no new sample) */
  static const uint32_t cap[R5S7_SK_N] = {2u * 7450u, 2u * 8800u, 2u * 19350u, 2u * 5250u, 2u * 7450u /* pull */};
  if (obs > 2u * S6.tpk[sk]) obs = 2u * S6.tpk[sk];
  if (obs > cap[sk]) obs = cap[sk];
  uint32_t v = S6.tpk[sk] - S6.tpk[sk] / 64u;
  if (obs > v) v = obs;
  S6.tpk[sk] = v ? v : 1u;
  K()[sk == R5S8_SK_PULL ? R5S6_K_S8_TPK_PULL : R5S6_K_S7_TPK_IMP + sk] = S6.tpk[sk]; /* the pull's own slot */
  if (ticks > R5S7_STEP_TARGET_US * TPU * 2u)
    kinc(R5S6_K_S7_STEP_OVER);
}
static void work(int kind, uint32_t bytes)
{
  if (S6.p->work)
    S6.p->work(kind, bytes);
}
static void block(uint64_t t0, int kind);
/* the background PULL - one bounded chunk of the first live entry after the mirror interval (an entry that did not
  fit at its import, or after an interval reset), oldest first, only while it fits; the entry joins the interval
  only when the check word over the MIRROR's
  copy = the one its import verified (a take-back / torn read / reset in between = not joined). 1 = did a chunk, 0 = nothing, -1 =
  deferred by the guard */
static int mir_pull(void)
{
  const r5u2_r5st_t *r = &S6.R;
  for (int q = 0; q < 2; q++) {
    mir_sync(q);
    const fp_queue_t *Q = &r->S.q[q];
    const uint32_t sq = M8.mbase[q] + M8.mcnt[q];
    if ((int32_t)(r->next32[q] - sq) <= 0 || (M8.pfail[q] && M8.pfail_seq[q] == sq))
      continue;
    const fp_dent_t *d = &Q->d[sq & (FP_DIR - 1)];
    if (!d->used || (g_mir.lo[q] + g_mir.span[q]) % Q->size != d->off || g_mir.span[q] + plen8(d->len) > g_mir.msz[q])
      continue;
    if (!M8.pon[q] || M8.pseq[q] != sq)
      M8.pon[q] = 1, M8.pseq[q] = sq, M8.ppos[q] = 0;
    uint32_t n = d->len - M8.ppos[q];
    const uint32_t want = chunk(R5S8_SK_PULL, PULL_CHUNK);
    if (n > want)
      n = want;
    if (!allow((uint32_t)((uint64_t)n * S6.tpk[R5S8_SK_PULL] / 1024u) + 2u * TPU, R5S6_B_PULL))
      return -1;
    const uint64_t t0 = S6.p->now();
    for (uint32_t done = 0; done < n;) { /* ring wrap + mirror wrap pieces */
      const uint32_t ro = (d->off + M8.ppos[q] + done) % Q->size, mo = ro & (g_mir.msz[q] - 1u);
      uint32_t c = n - done;
      if (c > Q->size - ro) c = Q->size - ro;
      if (c > g_mir.msz[q] - mo) c = g_mir.msz[q] - mo;
      R5U2_R5_INV(S6.R.mem.ring[q] + ro, c);
      r5s8_cpy(g_mir.buf[q] + mo, S6.R.mem.ring[q] + ro, c);
      done += c;
    }
    M8.ppos[q] += n;
    if (M8.ppos[q] >= d->len) {
      M8.pon[q] = 0;
      if (mir_ent_chk(q, sq, d) == M8.echk[q][sq & (FP_DIR - 1)]) {
        g_mir.span[q] += plen8(d->len), M8.mcnt[q]++;
        kinc(R5S6_K_S8_MIR_PULL_ENT);
      } else
        M8.pfail[q] = 1, M8.pfail_seq[q] = sq, kinc(R5S6_K_S8_MIR_PULL_BAD);
    }
    work(R5S6_B_PULL, n);
    learn(R5S8_SK_PULL, (uint32_t)(S6.p->now() - t0), n), spent(t0);
    block(t0, R5S6_B_PULL);
    return 1;
  }
  return 0;
}

static void block(uint64_t t0, int kind)
{
  const uint32_t d = (uint32_t)(S6.p->now() - t0);
  if (d > K()[R5S6_K_BLOCK_MAX_TICKS])
    K()[R5S6_K_BLOCK_MAX_TICKS] = d, K()[R5S6_K_BLOCK_MAX_KIND] = (uint32_t)kind;
}

/* start one job: the oldest ready pending grant */
static int try_start(void)
{
  r5u2_r5st_t *r = &S6.R;
  pend_t *g = 0;
  for (int i = 0; i < NPEND; i++) {
    pend_t *c = &S6.pend[i];
    if (!c->valid)
      continue;
    if (c->newdata && !c->has_pull) { /* still waiting for OAI's TB: expire once its TX slot has passed by 4 slots */
      if ((int32_t)(S6.last_dl_u - c->tx_u) > 4) {
        skip(c, R5S6_C_NOPULL | R5S6_C_EXPIRED, R5S6_K_NOPULL);
        return 1;
      }
      continue;
    }
    if (!g || (int32_t)(c->tx_u - g->tx_u) < 0)
      g = c;
  }
  if (!g)
    return 0;
#ifndef R5MB_R5
  if (!S6.hold)
    return 0;
#endif
  if (g->has_pull) {
    const r5s6_pull_t *p = &g->pull;
    if (p->flags) { /* not staged (parse / window / ring / no LC table): named; its entries (if any) are discarded at the next pack */
      skip(g, R5S6_C_PUTFAIL, R5S6_K_PULL_PUTFAIL);
      return 1;
    }
    if (!r->have_c || r->stg_epoch != p->stg_epoch) {
      if ((int32_t)(p->stg_epoch - r->stg_epoch) > 0 || !r->have_c)
        return 0; /* the import adopts the newer staging epoch first */
      skip(g, R5S6_C_LATE, R5S6_K_PULL_LATE);
      return 1;
    }
    for (int q = 0; q < 2; q++)
      if ((int32_t)(r->next32[q] - p->pub_after[q]) < 0)
        return 0; /* not imported yet */
    if ((int32_t)(r->c.gen - p->ctl_gen) < 0)
      return 0; /* the control snapshot of this pull not imported yet */
    for (int q = 0; q < 2; q++)
      if ((int32_t)(r->base32[q] - p->pub_before[q]) > 0) {
        skip(g, R5S6_C_LATE, R5S6_K_PULL_LATE);
        return 1;
      }
    if (r->base32[0] != p->pub_before[0] || r->base32[1] != p->pub_before[1]) {
      g->cause |= R5S6_C_LEFTOVER;
      kinc(R5S6_K_LEFTOVER);
      discard_to(p->pub_before);
      return 1;
    }
  }
  if (r->bg.on) /* the previous TB's r5u2 check word first (chunked): the commit never hashes synchronously (BG_SYNC 0) */
    return 0;
  /* the estimate = A + pack_b x TBS + pmiss x (the pull window's SDU bytes outside the mirror) */
  uint32_t miss_est = 0;
  for (int q = 0; q < 2; q++) {
    mir_sync(q);
    if (g->has_pull)
      for (uint32_t sq = M8.mbase[q] + M8.mcnt[q]; (int32_t)(g->pull.pub_after[q] - sq) > 0 && (int32_t)(r->next32[q] - sq) > 0; sq++)
        miss_est += r->S.q[q].d[sq & (FP_DIR - 1)].len;
  }
  if (miss_est > g->tbs)
    miss_est = g->tbs;
  /* the learned fixed part + rate x TBS + miss rate x ring bytes, x 9/8 + 2 us */
  const uint32_t pe = (S6.pa + (uint32_t)((uint64_t)S6.pack_b * g->tbs / 1024u) + (uint32_t)((uint64_t)S6.pmiss * miss_est / 1024u)) * R5S8_EST_MARGIN_8THS / 8u + R5S9_EST_ADD;
  if (pe > R5S9_PACK_MAX_US * TPU && !S6.unguarded) { /* too long a step even with the DCI window: skipped (named), never run */
    g->cause |= R5S6_C_BUDGET;
    kinc(R5S6_K_S7_STEP_OVER);
    skip(g, R5S6_C_BUDGET, R5S6_K_EXPIRED);
    return 1;
  }
  if (S6.serving && (g->k2 > S6.serve_k2max || S6.p->now() + pe > S6.serve_limit)) /* not this group's deadline work / does not fit */
    return 0;
  if (!ALLOWU(pe, R5S6_B_PACK)) {
    g->cause |= R5S6_C_BUDGET;
    g->defer++;
    kinc(R5S6_K_DEFER);
    if (g->defer > DEFER_MAX)
      skip(g, R5S6_C_BUDGET, R5S6_K_EXPIRED);
    return 0;
  }
  /* the pack (the deadline work's first half) */
  const uint64_t t0 = S6.p->now();
  const uint32_t c0 = S6.p->cyc();
  uint8_t ph = 0, pcb = 0;
  S6.hit0 = g_mir.hit_b, S6.miss0 = g_mir.miss_b;
  uint16_t nx[2] = {r->S.q[0].next, r->S.q[1].next};
  if (g->has_pull) {
    const r5s6_pull_t *p = &g->pull;
    memcpy(r->S.lc_base, p->lc_base, sizeof r->S.lc_base); /* OAI's buffer state of THIS TB (P3S copy) */
    for (int k = 0; k < FP_MAX_LC; k++)
      r->S.pc.r0[k] = p->r0[k] & 0xFFFFFFu; /* OAI's round-0 PBR targets + its LCP exclusions of this TB */
    r->S.pc.excl = p->excl;
    r->phr_done = r->c.phr_trig - p->phr_pend, r->bsrp_done = r->c.bsrp_trig - p->bsr_per; /* -> pend = OAI's trigger flags */
    r5u2_phr_bytes_fast(p->pcmax, p->tx_power, &ph, &pcb);                                  /* the PH source (OAI's per-grant inputs) */
    for (int q = 0; q < 2; q++) /* the pack window = this pull's entries (later pulls may already be imported) */
      r->S.q[q].next = (uint16_t)p->pub_after[q];
  }
  {
    const int k = (r->dh_n[g->pid] - 1) & (R5U2_DH - 1);
    if (!r->dh_cnt[g->pid] || r->dh_slot[g->pid][k] != g->dl_u + 1u)
      g->cause |= R5S6_C_HIST;
  }
  const int a = r5u2_r5_grant(r, S6.A, S6.O, g->pid, g->newdata, g->tbs, g->tx_u, ph, pcb, 0, &S6.j);
  r->S.q[0].next = nx[0], r->S.q[1].next = nx[1];
  work(R5S6_B_PACK, a == R5U2_A_SEND ? g->tbs : 0u);
  const uint32_t cy = S6.p->cyc() - c0;
  const uint32_t tk = (uint32_t)(S6.p->now() - t0);
  spent(t0);
  const uint32_t hitb = g_mir.hit_b - S6.hit0, missb = g_mir.miss_b - S6.miss0; /* this pack's SDU bytes from the mirror / ring */
  /* the two terms learned SEPARATELY - the fixed part pa from small data packs, the rate pack_b from larger (> 2 KiB)
    mirror-hit packs, pmiss from packs with >= 1 KiB from the ring; each a high-quantile tracker: up by half the
    excess (the sample capped at 2x: <= +50 % per pack), down by 1/1024 per sample (~p98), by 1/16 while a sample is
    below half the estimate */
  if (a == R5U2_A_SEND && S6.j.kind == R5U2_K_NEW && S6.j.p.sdu_bytes * 2u >= g->tbs) {
    if (tk > pe && pe)
      kinc(R5S6_K_S9_EST_OVER);
    if (g->tbs <= R5S9_A_SMALL && missb * 16u <= g->tbs) {
      const uint32_t b = (uint32_t)((uint64_t)S6.pack_b * g->tbs / 1024u);
      uint32_t obs = tk > b ? tk - b : 0u;
      if (obs > 2u * S6.pa) obs = 2u * S6.pa; /* one sample moves the estimate by at most +50 % (an interrupted pack is not the cost) */
      if (obs > S6.pa) S6.pa += (obs - S6.pa + 1u) / 2u;
      else S6.pa -= obs * 2u < S6.pa ? S6.pa / 16u : S6.pa / 1024u; /* far below (a pessimistic seed): down fast */
      if (S6.pa < 2u * TPU) S6.pa = 2u * TPU;
      kinc(R5S6_K_S9_LEARN_A);
    } else if (g->tbs >= R5S9_B_LARGE && missb * 16u <= g->tbs) {
      uint32_t obs = tk > S6.pa ? (uint32_t)((uint64_t)(tk - S6.pa) * 1024u / g->tbs) : 0u;
      if (obs > 2u * 3630u) obs = 2u * 3630u;
      if (obs > 2u * S6.pack_b) obs = 2u * S6.pack_b; /* at most +50 % per sample */
      if (obs > S6.pack_b) S6.pack_b += (obs - S6.pack_b + 1u) / 2u;
      else S6.pack_b -= obs * 2u < S6.pack_b ? S6.pack_b / 16u : S6.pack_b / 1024u; /* far below (a pessimistic seed): down fast */
      if (S6.pack_b < 50u) S6.pack_b = 50u;
      kinc(R5S6_K_S8_PACK_HIT);
    } else if (missb >= 1024u) {
      const uint32_t base = S6.pa + (uint32_t)((uint64_t)S6.pack_b * g->tbs / 1024u);
      uint32_t obs = tk > base ? (uint32_t)((uint64_t)(tk - base) * 1024u / missb) : 0u;
      if (obs > 2u * 3630u) obs = 2u * 3630u;
      if (obs > 2u * S6.pmiss) obs = 2u * S6.pmiss; /* at most +50 % per sample */
      if (obs > S6.pmiss) S6.pmiss += (obs - S6.pmiss + 1u) / 2u;
      else S6.pmiss -= obs * 2u < S6.pmiss ? S6.pmiss / 16u : S6.pmiss / 1024u; /* far below (a pessimistic seed): down fast */
      if (S6.pmiss < 50u) S6.pmiss = 50u;
      kinc(R5S6_K_S8_PACK_MISS);
    }
    K()[R5S6_K_S7_EST_PACK_MAX] = S6.pa + (uint32_t)((uint64_t)(S6.pack_b + S6.pmiss) * 20480u / 1024u);
    K()[R5S6_K_S8_EST_HIT20] = S6.pa + (uint32_t)((uint64_t)S6.pack_b * 20480u / 1024u);
    K()[R5S6_K_S8_TPK_PHIT] = S6.pack_b, K()[R5S6_K_S8_TPK_PMISS] = S6.pmiss, K()[R5S6_K_S9_PA] = S6.pa;
  }
  if (S6.serving)
    S6.g.ulf |= 2u, g->ulf |= 2u, kinc(R5S6_K_S9_SERVED);
  K()[R5S6_K_S8_HIT_KB] += hitb >> 10, K()[R5S6_K_S8_MISS_KB] += missb >> 10;
  block(t0, R5S6_B_PACK);
  if (g->cause & R5S6_C_HIST)
    kinc(R5S6_K_HIST);
  if (a != R5U2_A_SEND) {
    g->cause |= R5S6_C_REFUSED;
    S6.g = *g;
    g->valid = 0;
    r5s6_shd_t x;
    rec_base(&x, &S6.g);
    x.act = R5S6_ACT_SKIP, x.a_rc = (uint32_t)a;
    kinc(R5S6_K_REFUSED);
    post(&x);
    return 1;
  }
  S6.g = *g;
  g->valid = 0;
  rec_base(&S6.rec, &S6.g);
  S6.rec.kind = (uint8_t)S6.j.kind, S6.rec.cyc_pack = cy, S6.rec.t_pack_ticks = tk;
  S6.rec.rsv[0] = hitb, S6.rec.rsv[1] = missb, S6.rec.rsv[2] = pe; /* SDU bytes from the mirror / the ring, the pack estimate (ticks) */
  if (S6.j.kind != R5U2_K_RETX) {
    const fp_pack_t *pp = &S6.j.p;
    S6.rec.bsr_type = pp->bsr_type, S6.rec.bsr_lcg = pp->bsr_lcg, S6.rec.bsr_idx = pp->bsr_idx, S6.rec.phr = pp->phr;
    S6.rec.ph = pp->ph, S6.rec.pcmax_b = pp->pcmax_b, S6.rec.n_sdu = pp->n_sdu, S6.rec.sdu_bytes = pp->sdu_bytes, S6.rec.pad = pp->pad;
  }
  if (S6.j.kind == R5U2_K_RETX && !S6.R.h[S6.g.pid].valid)
    S6.rec.cause |= R5S6_C_NOSTORE;
  if (tk > K()[R5S6_K_PACK_MAX_TICKS])
    K()[R5S6_K_PACK_MAX_TICKS] = tk, K()[R5S6_K_PACK_MAX_TBS] = g->tbs;
  S6.phase = 1, S6.seg = 0, S6.t_job0 = t0, S6.cpos = 0;
  if (S6.hold > 0)
    S6.hold--;
  return 1;
}

static void finish_post(void)
{
  r5s6_shd_t *x = &S6.rec;
  x->fnv = S6.fnv;
  x->act = R5S6_ACT_PACKED;
  x->nseg = S6.seg;
  const uint32_t dl_ticks = x->t_pack_ticks + x->t_copy_ticks; /* the deadline work */
  if (S6.g.have_T) {
    const int64_t proj = (int64_t)S6.g.t_dci + dl_ticks;
    x->slack3_us = (int32_t)(((int64_t)S6.g.T + (int64_t)R5S6_K2_3_OFF_US * TPU - proj) / (int64_t)TPU);
    x->slack2_us = (int32_t)(((int64_t)S6.g.T + (int64_t)R5S6_K2_2_OFF_US * TPU - proj) / (int64_t)TPU);
    x->slack_k2_us = (int32_t)(((int64_t)S6.g.T + ((int64_t)S6.g.k2 * 500 - 1300) * TPU - (int64_t)(S6.t_job0 + dl_ticks)) /
                               (int64_t)TPU);
  }
  {
    uint32_t bin = dl_ticks / (R5S6_BIN_US * TPU);
    if (bin >= R5S6_NBIN)
      bin = R5S6_NBIN - 1;
    S6.pg->hist_pack[r5s6_tbs_cls(x->tbs)][bin]++;
  }
  kmax(R5S6_K_COPY_MAX_TICKS, x->t_copy_ticks);
  kinc(R5S6_K_PACKED);
  kinc(x->kind == R5U2_K_NEW ? R5S6_K_PK_NEW : x->kind == R5U2_K_RETX ? R5S6_K_PK_RETX
       : x->kind == R5U2_K_NODATA_RETX ? R5S6_K_PK_NODATA_RETX : R5S6_K_PK_NODATA_UNTR);
  post(x);
  S6.phase = 0;
}

static void export_cnt(void)
{
  const uint32_t *c = S6.O->cnt;
  volatile uint32_t *k = K();
  k[R5S6_K_C_NDI_MISSED] = c[R5U2_C_NDI_MISSED], k[R5S6_K_C_HORIZON] = c[R5U2_C_HORIZON], k[R5S6_K_C_BG_SYNC] = c[R5U2_C_BG_SYNC];
  k[R5S6_K_C_STG_DROP] = c[R5U2_C_STG_DROP], k[R5S6_K_C_GAP] = c[R5U2_C_GAP], k[R5S6_K_C_CHK_RETRY] = c[R5U2_C_CHK_RETRY];
  k[R5S6_K_C_TORN] = c[R5U2_C_TORN], k[R5S6_K_C_FENCED] = c[R5U2_C_FENCED], k[R5S6_K_C_SHD_SKIP] = c[R5U2_C_SHD_SKIP];
  k[R5S6_K_C_UNTRUSTED] = c[R5U2_C_UNTRUSTED], k[R5S6_K_C_NODATA] = c[R5U2_C_NODATA], k[R5S6_K_C_WIN] = c[R5U2_C_WIN];
  k[R5S6_K_C_GEN] = c[R5U2_C_GEN], k[R5S6_K_GEN_ACK] = S6.O->gen_ack;
  if (S6.R.c.ndi_on && S6.last_dl_u) {
    const int32_t lag = (int32_t)(S6.last_dl_u - S6.R.c.ndi_upto);
    if (lag > 0)
      kmax(R5S6_K_HZ_LAG_MAX, (uint32_t)lag);
  }
}

int r5s6_idle(void)
{
  if (!S6.on)
    return 0;
  kinc(R5S6_K_IDLE_CALLS);
  if (R5U2_LD32(S6.hdr->arm) != 1u)
    return 0;
  cfg_poll();
  if (!S6.have_cfg)
    return 0;
  const uint64_t t0 = S6.p->now();
  r5u2_r5st_t *r = &S6.R;
  if (S6.phase == 1) { /* the lazy segments into the scratch frames (never published), in learned-size chunks */
    if (S6.cpos < S6.j.tbs) {
      const uint32_t want = chunk(R5S7_SK_COPY, COPY_CHUNK);
      if (!allow((uint32_t)((uint64_t)want * S6.tpk[R5S7_SK_COPY] / 1024u), R5S6_B_COPY))
        return 0;
      const uint32_t c0 = S6.p->cyc();
      /* the segment of cpos and the bytes of it this chunk copies (segment 0: R5S6_SEG_PAY0 TB bytes, later ones R5S6_SEG_PAY) */
      const uint32_t k = S6.cpos < R5S6_SEG_PAY0 ? 0u : 1u + (S6.cpos - R5S6_SEG_PAY0) / R5S6_SEG_PAY;
      const uint32_t o = k ? R5S6_SEG_PAY0 + (k - 1u) * R5S6_SEG_PAY : 0u, e = o + (k ? R5S6_SEG_PAY : R5S6_SEG_PAY0);
      uint32_t n = (e < S6.j.tbs ? e : S6.j.tbs) - S6.cpos;
      if (n > want) n = want;
      r5s8_cpy(S6.scr + (k % R5S6_NSCR) * R5S6_SCR_STRIDE + 128u + (S6.cpos - o), S6.j.tb + S6.cpos, n); /* LDM / STM */
      S6.cpos += n;
      if (S6.cpos == (e < S6.j.tbs ? e : S6.j.tbs))
        S6.seg = k + 1u;
      work(R5S6_B_COPY, n);
      const uint32_t d = (uint32_t)(S6.p->now() - t0);
      S6.rec.t_copy_ticks += d, S6.rec.cyc_copy += S6.p->cyc() - c0;
      learn(R5S7_SK_COPY, d, n), spent(t0);
      block(t0, R5S6_B_COPY);
      return 1;
    }
    if (!allow(20u * TPU, R5S6_B_COPY)) /* the commit: O(64) entries + one state publish */
      return 0;
    /* all segments ready: the shadow commit (releases the staging; no owner word, no claim) */
    (void)r5u2_r5_claim(r, S6.A, S6.O, &S6.j); /* shadow: only the fence / staging-epoch checks */
    r5u2_r5_commit_shadow(r, S6.A, S6.O, &S6.j);
    if (S6.g.has_pull) /* a no-data decision left OAI's SDUs of this TB in the staging: release them (they are on air in OAI's TB) */
      discard_to(S6.g.pull.pub_after);
    S6.phase = 2, S6.fnv = r5s6_fnv_init(), S6.fnv_pos = 0;
    work(R5S6_B_POST, 0);
    spent(t0);
    block(t0, R5S6_B_COPY);
    return 1;
  }
  if (S6.phase == 2) { /* the RL_T_ULJOB-style check word over the TB, in chunks */
    uint32_t n = S6.j.tbs - S6.fnv_pos;
    const uint32_t want = chunk(R5S7_SK_FNV, FNV_CHUNK);
    if (n > want)
      n = want;
    if (!allow((uint32_t)((uint64_t)n * S6.tpk[R5S7_SK_FNV] / 1024u), R5S6_B_FNV))
      return 0;
#ifdef R5S8_OLD_FNV
    S6.fnv = r5s6_fnv_run(S6.fnv, S6.j.tb + S6.fnv_pos, n);
#else
    S6.fnv = r5s8_fnv_run(S6.fnv, S6.j.tb + S6.fnv_pos, n); /* r5s6_fnv_run, 8 bytes per load */
#endif
    S6.fnv_pos += n;
    if (S6.fnv_pos >= S6.j.tbs) {
      S6.fnv = r5s6_fnv_pad(S6.fnv, S6.j.tbs);
      S6.phase = 3;
    }
    work(R5S6_B_FNV, n);
    S6.rec.t_fnv_ticks += (uint32_t)(S6.p->now() - t0);
    kmax(R5S6_K_FNV_MAX_TICKS, (uint32_t)(S6.p->now() - t0));
    learn(R5S7_SK_FNV, (uint32_t)(S6.p->now() - t0), n), spent(t0);
    block(t0, R5S6_B_FNV);
    return 1;
  }
  if (S6.phase == 3) {
    finish_post();
    export_cnt();
    work(R5S6_B_POST, 0);
    block(t0, R5S6_B_POST);
    return 1;
  }
  if (pull_scan()) {
    work(R5S6_B_PULLSCAN, 0);
    block(t0, R5S6_B_PULLSCAN);
    return 1;
  }
  if (try_start())
    return 1;
  /* background: the r5u2 check word of the last commit, then the import (both in chunks) */
  if (r->bg.on) {
    const uint32_t bn = chunk(R5S7_SK_BG, BG_BUDGET_NOW); /* the armed cap */
    if (!ALLOWU((uint32_t)((uint64_t)bn * S6.tpk[R5S7_SK_BG] / 1024u), R5S6_B_BG))
      return 0;
    const uint32_t p0 = r->bg.pos;
    (void)r5u2_r5_bg(r, S6.O, bn);
    const uint32_t bb = r->bg.on ? r->bg.pos - p0 : bn;
    work(R5S6_B_BG, bb);
    kmax(R5S6_K_BG_MAX_TICKS, (uint32_t)(S6.p->now() - t0));
    learn(R5S7_SK_BG, (uint32_t)(S6.p->now() - t0), bb), spent(t0);
    block(t0, R5S6_B_BG);
    return 1;
  }
  /* nothing new (the A53 publishes with ctl.gen + 1), no entry half-checked, the fence word read < 1 ms ago: no import
    (before, the R5 read the whole control snapshot from Normal-NC DDR on every idle call: 4.7 M imports, up to 149 us each) */
  if (!r->imp[0].on && !r->imp[1].on && r->have_c && S6.p->now() - S6.imp_full_t < R5S7_IMP_POLL_TICKS &&
      R5U2_LD32(S6.A->ctl[R5U2_LD32(S6.A->ctl_idx) & 1u].gen) == r->c.gen) {
    if (r5u2_r5_live(r, S6.A, S6.O))
      return mir_pull() > 0; /* nothing to import: the background pull (lowest priority) */
    return 0;
  }
  /* the import chunk sized by the learned time of one whole step (not by a per-KiB rate), estimated by that time. At a
     full-buffer UL (one 15-kB TB per 2.5 ms) the R5 could not import as fast as the A53 staged, the
    A53's 32-entry window overflowed and it re-synced (stg_drop 4 838, every pull of the old epoch 'late'). The
    chunk starts at 256 B (for an uncached staging) and doubles while two steps still fit
    R5S9B_IMP_STEP_GOAL_US. */
  r->imp_budget = S6.imp_chunk;
  if (!ALLOWU(S6.imp_step + 5u * TPU, R5S6_B_IMPORT))
    return 0;
  S6.imp_full_t = S6.p->now();
  uint32_t w0[2], p0[2];
  for (int q = 0; q < 2; q++)
    w0[q] = r->S.q[q].wr, p0[q] = r->imp[q].on ? r->imp[q].pos : 0u;
  const int n = r5u2_r5_import(r, S6.A, S6.O);
  uint32_t ib = 0; /* the staged bytes this import step checked (queue write offset moved + the open entry's progress) */
  for (int q = 0; q < 2; q++) {
    const uint32_t sz = r->S.q[q].size ? r->S.q[q].size : 1u;
    const int32_t d = (int32_t)((r->S.q[q].wr + sz - w0[q]) % sz) + (int32_t)(r->imp[q].on ? r->imp[q].pos : 0u) - (int32_t)p0[q];
    if (d > 0) ib += (uint32_t)d;
  }
  if (r->imp_budget && ib > r->imp_budget) /* a numbering jump (adopt / staging epoch) is not checked work: one call checks <= budget */
    ib = r->imp_budget;
  work(R5S6_B_IMPORT, ib);
  kinc(R5S6_K_IMPORTS);
  if (n > 0)
    K()[R5S6_K_IMP_ENT] += (uint32_t)n;
  kmax(R5S6_K_IMP_MAX_TICKS, (uint32_t)(S6.p->now() - t0));
  learn(R5S7_SK_IMP, (uint32_t)(S6.p->now() - t0), ib), spent(t0);
  { /* the step's time (a step that checked >= half a chunk): up by half the excess (one sample <= 2x: +50 %), down 1/64;
       the chunk doubles while two steps would still fit R5S9B_IMP_STEP_GOAL_US (the estimate doubles with it) and
       halves above it */
    uint32_t d = (uint32_t)(S6.p->now() - t0);
    if (ib * 2u >= S6.imp_chunk || d > S6.imp_step) {
      if (d > 2u * S6.imp_step) d = 2u * S6.imp_step;
      if (d > S6.imp_step) S6.imp_step += (d - S6.imp_step + 1u) / 2u;
      else S6.imp_step -= S6.imp_step / 64u;
      if (S6.imp_step < 2u * TPU) S6.imp_step = 2u * TPU;
      if (S6.imp_step > R5S9B_IMP_STEP_MAX_US * TPU) S6.imp_step = R5S9B_IMP_STEP_MAX_US * TPU;
      if (S6.imp_chunk < R5S9B_IMP_CHUNK_MAX && 2u * S6.imp_step + 5u * TPU <= R5S9B_IMP_STEP_GOAL_US * TPU)
        S6.imp_chunk *= 2u, S6.imp_step *= 2u;
      else if (S6.imp_chunk > R5S7_CHUNK_MIN && S6.imp_step > R5S9B_IMP_STEP_GOAL_US * TPU)
        S6.imp_chunk /= 2u;
      K()[R5S6_K_S9B_IMP_STEP] = S6.imp_step | S6.imp_chunk << 20;
    }
  }
  block(t0, R5S6_B_IMPORT);
  export_cnt();
  return n > 0;
}

/* the boot-time MICRO-BENCHMARK. Runs once, before the R5 is armed and before the glue attaches (r5shm was just
  zeroed): it reads the (unused, zeroed) staging window (write-back, read-only), the scratch frames (Normal-NC) and
  writes / reads the TB store (r5tbs, write-back). 13 numbers in the r5s6 page (the agent prints them in R5S6_PAGE).
  Every pass = 8 KiB (the store passes 27 KiB). Cycle counter -> ns at mhz. */
static volatile uint32_t g_mb_sink;
static uint32_t mb_ns_kib(uint32_t cyc, uint32_t bytes, uint32_t mhz) { return (uint32_t)((uint64_t)cyc * 1000u * 1024u / ((uint64_t)mhz * (bytes ? bytes : 1u))); }
static uint32_t mb_sum_w(const volatile uint32_t *p, uint32_t n)
{
  uint32_t s = 0;
  for (uint32_t i = 0; i < n / 4u; i += 4) s += p[i] + p[i + 1] + p[i + 2] + p[i + 3];
  return s;
}
void r5s6_mbench(uint32_t mhz)
{
  if (!S6.on || !S6.p->cyc)
    return;
  volatile uint32_t *k = K();
  const uint32_t N = 8192u, NS = R5U2_TB_MAX;
  uint8_t *stg = S6.ring1, *scr = S6.scr, *st = S6.store;
  uint32_t c0, sink = 0;
  c0 = S6.p->cyc(), sink += mb_sum_w((const volatile uint32_t *)scr, N), k[R5S6_K_S7_MB_NC_RD_W] = mb_ns_kib(S6.p->cyc() - c0, N, mhz);
  c0 = S6.p->cyc(), sink += r5s6_fnv_run(0, scr, 2048u), k[R5S6_K_S7_MB_NC_RD_B] = mb_ns_kib(S6.p->cyc() - c0, 2048u, mhz);
  c0 = S6.p->cyc();
  for (uint32_t i = 0; i < N; i += 64u) memset(scr + i, (int)i, 64u);
  __asm__ volatile("" ::: "memory");
  k[R5S6_K_S7_MB_NC_WR] = mb_ns_kib(S6.p->cyc() - c0, N, mhz);
#ifdef R5U2_R5_INV
  c0 = S6.p->cyc(), R5U2_R5_INV(stg, N);
  k[R5S6_K_S7_MB_INV_LINE_PS] = (uint32_t)((uint64_t)(S6.p->cyc() - c0) * 1000000u / ((uint64_t)mhz * (N / 32u)));
  c0 = S6.p->cyc(), sink += mb_sum_w((const volatile uint32_t *)stg, N), k[R5S6_K_S7_MB_WB_COLD_W] = mb_ns_kib(S6.p->cyc() - c0, N, mhz);
  c0 = S6.p->cyc(), sink += mb_sum_w((const volatile uint32_t *)stg, N), k[R5S6_K_S7_MB_WB_WARM_W] = mb_ns_kib(S6.p->cyc() - c0, N, mhz);
  R5U2_R5_INV(stg + N, 2048u);
  c0 = S6.p->cyc(), sink += r5s6_fnv_run(0, stg + N, 2048u), k[R5S6_K_S7_MB_WB_COLD_B] = mb_ns_kib(S6.p->cyc() - c0, 2048u, mhz);
#endif
  c0 = S6.p->cyc(), memcpy(st, stg, NS < 0x30000u ? NS : 0x30000u), k[R5S6_K_S7_MB_ST_WR] = mb_ns_kib(S6.p->cyc() - c0, NS, mhz);
  c0 = S6.p->cyc(), sink += mb_sum_w((const volatile uint32_t *)st, NS & ~15u), k[R5S6_K_S7_MB_ST_RD] = mb_ns_kib(S6.p->cyc() - c0, NS & ~15u, mhz);
  c0 = S6.p->cyc(), memcpy(scr, st, N), k[R5S6_K_S7_MB_CP_ST_NC] = mb_ns_kib(S6.p->cyc() - c0, N, mhz);
  c0 = S6.p->cyc(), sink += r5s6_fnv_run(0, st, 2048u), k[R5S6_K_S7_MB_FNV_ST] = mb_ns_kib(S6.p->cyc() - c0, 2048u, mhz);
  c0 = S6.p->cyc(), sink += r5u2_chk_run(0, st, 2048u), k[R5S6_K_S7_MB_CHK_ST] = mb_ns_kib(S6.p->cyc() - c0, 2048u, mhz);
  { /* the NEW copy paths, 8 KiB each (the OCM mirror buffer is free before arming): OCM read cold / warm; the import's
       mirror fill (cold staging -> OCM + the check word over the copy, 2-KiB pieces); the pull (cold staging ->
       OCM); the store write-allocate alone (aligned); store -> Normal-NC frames with r5s8_cpy (LDM / STM) and with
       memcpy; Then the learned pack rates are SEEDED from these (no slow start) */
    const uint32_t NO = R5S8_MIR_Q1 < N ? R5S8_MIR_Q1 : N;
    uint8_t *ocm = g_mir1;
    R5S8_CINV(ocm, NO);
    c0 = S6.p->cyc(), sink += mb_sum_w((const volatile uint32_t *)ocm, NO), k[R5S6_K_S8_MB_OCM_COLD_W] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    c0 = S6.p->cyc(), sink += mb_sum_w((const volatile uint32_t *)ocm, NO), k[R5S6_K_S8_MB_OCM_WARM_W] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    R5U2_R5_INV(stg, NO);
    c0 = S6.p->cyc();
    for (uint32_t i = 0; i < NO; i += 2048u) {
      const uint32_t c = NO - i < 2048u ? NO - i : 2048u;
      r5s8_cpy(ocm + i, stg + i, c), sink += r5u2_chk_run(0, ocm + i, c);
    }
    k[R5S6_K_S8_MB_IMP_MIR] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    R5U2_R5_INV(stg, NO);
    c0 = S6.p->cyc(), r5s8_cpy(ocm, stg, NO), k[R5S6_K_S8_MB_PULL] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    uint32_t nb = 0, o = 0, d = 3;
    R5S8_CINV(st, NO + 512u);
    c0 = S6.p->cyc();
    for (o = 0, d = 3, nb = 0; o + 1400u <= NO; o += 1400u, d += 1403u, nb += 1400u) r5s8_cpy(st + d, ocm + o, 1400u);
    k[R5S6_K_S8_MB_PACKCP] = mb_ns_kib(S6.p->cyc() - c0, nb, mhz);
    R5S8_CINV(st, NO + 512u);
    c0 = S6.p->cyc();
    for (o = 0, d = 3, nb = 0; o + 1400u <= NO; o += 1400u, d += 1403u, nb += 1400u) memcpy(st + d, ocm + o, 1400u);
    k[R5S6_K_S8_MB_PACKCP_OLD] = mb_ns_kib(S6.p->cyc() - c0, nb, mhz);
    R5S8_CINV(st, NO);
    c0 = S6.p->cyc(), r5s8_cpy(st, ocm, NO), k[R5S6_K_S8_MB_ST_WA] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    c0 = S6.p->cyc(), r5s8_cpy(scr, st, NO), k[R5S6_K_S8_MB_CPY8_ST_NC] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    c0 = S6.p->cyc(), memcpy(scr, st, NO), k[R5S6_K_S8_MB_MEMCPY_ST_NC] = mb_ns_kib(S6.p->cyc() - c0, NO, mhz);
    sink += mb_sum_w((const volatile uint32_t *)st, 2048u);
    c0 = S6.p->cyc(), sink += r5s6_fnv_run(0, st, 2048u), k[R5S6_K_S8_MB_FNV_ST_W] = mb_ns_kib(S6.p->cyc() - c0, 2048u, mhz);
    c0 = S6.p->cyc(), sink += r5s8_fnv_run(0, st, 2048u), k[R5S6_K_S8_MB_FNV8_ST] = mb_ns_kib(S6.p->cyc() - c0, 2048u, mhz);
    memset(ocm, 0, NO);
    /* the seeds (ticks of 10 ns per KiB): all-in-mirror pack = the measured pack copy (cold store) x 5/4 + 0.4 ns/B of packer logic;
       the ring's extra = a cold staging read (s7_mb_wb_cold_w). Never below 1 ns/B / 2 ns/B (a fast benchmark must not admit a slow pack:
       the learned rates go UP at once anyway) */
    uint32_t ph = k[R5S6_K_S8_MB_PACKCP] / 10u * 5u / 4u + 40u, pm = k[R5S6_K_S7_MB_WB_COLD_W] / 10u;
    if (ph < 100u) ph = 100u;
    if (pm < 200u) pm = 200u;
    if (ph < 2u * 3630u && pm < 2u * 3630u && k[R5S6_K_S8_MB_PACKCP])
      S6.pack_b = ph, S6.pmiss = pm, K()[R5S6_K_S8_TPK_PHIT] = ph, K()[R5S6_K_S8_TPK_PMISS] = pm;
    k[R5S6_K_S8_MB_DONE] = 1u;
  }
  memset(scr, 0, N), memset(st, 0, NS); /* leave both as they were (zeroed) */
  g_mb_sink = sink; /* keeps every timed read alive (the compiler may not drop a pure FNV / check-word call) */
  k[R5S6_K_S7_MB_DONE] = 1u;
}

void r5s6_desk_unguarded(int on) { S6.unguarded = on; }
/* the R5 image never calls it and compiles the check out */
void r5s6_desk_hold(int n) { S6.hold = n; }
void r5s6_desk_seed(uint32_t phit, uint32_t pmiss) { S6.pack_b = phit, S6.pmiss = pmiss; }

/* else the core runs UL-1 (r5s5_core_group -> r5s6_grant) BEFORE the PDSCH chain and then r5s9_serve(T): the deadline
  work (pack + segment copy) of the grants that qualify runs at once, each step only if it ends by T +
  R5S9_SERVE_END_US (330 us: the PDSCH job then leaves by ~T + 410 us, before the A53's G5W steal bound T + 500 us;
  D_job T + 1300 us). The check word, the record post and every background step stay in r5s6_idle (DL first). Mode:
  the glue's hdr rsv[0] (R5S9_ULF_MAGIC | m), else R5S9_ULF_DEFAULT; 1 = grants with K2 <= R5S9_K2_TIGHT (their UL
  deadline is the tighter one), 2 = every grant. */
int r5s9_group_begin(uint64_t t_seen)
{
  S6.t_seen_grp = t_seen;
  S6.ulf_grp = 0;
  if (!S6.on || !S6.hdr)
    return 0;
  uint32_t m = R5S9_ULF_DEFAULT;
  const uint32_t w = R5U2_LD32(S6.hdr->rsv[0]);
  if ((w & 0xFFFF0000u) == R5S9_ULF_MAGIC)
    m = w & 0xFFu;
  if (S6.ulf_desk >= 0)
    m = (uint32_t)S6.ulf_desk;
  if (m > 2u)
    m = 0u;
  K()[R5S6_K_S9_ULF_MODE] = m;
  if (!m || R5U2_LD32(S6.hdr->arm) != 1u)
    return 0;
  S6.ulf_grp = 1;
  kinc(R5S6_K_S9_ULF_GROUPS);
  return (int)m;
}
void r5s9_serve(uint64_t T, int have_T, int mode)
{
  S6.ulf_grp = 0;
  if (!S6.on || !have_T || !mode)
    return;
  const uint64_t lim = T + (uint64_t)R5S9_SERVE_END_US * TPU;
  if (S6.p->now() >= lim) {
    kinc(R5S6_K_S9_SERVE_LATE);
    return;
  }
  const uint32_t k2max = mode == 2 ? 255u : R5S9_K2_TIGHT;
  { /* nothing qualifies -> return at once: no pull scan, no copy chunk of an older job */
    int any = S6.phase == 1 && S6.g.k2 <= k2max;
    for (int i = 0; i < NPEND && !any; i++)
      any = S6.pend[i].valid && S6.pend[i].k2 <= k2max;
    if (!any)
      return;
  }
  S6.serving = 1, S6.serve_limit = lim, S6.serve_k2max = k2max;
  for (int n = 0; n < 64 && S6.p->now() < lim; n++) {
    if (S6.phase == 1 && S6.g.k2 > k2max) /* an older, not-tight job's copy stays in r5s6_idle (DL first) */
      break;
    if (S6.phase >= 2 || !r5s6_idle())
      break;
  }
  S6.serving = 0;
}
void r5s9_desk_ulf(int m) { S6.ulf_desk = m; }

int r5s6_phase(void) { return S6.phase; }
