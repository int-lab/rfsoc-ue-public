/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s10_auth.h: Shared layout and helpers of the uplink-job hand-over between the A53 and the R5 (optional).
 */
/* UL-2 AUTHORITY (P4) - the shared layout + the pure job helpers. Nothing here is in the shadow image ue_r5_s10.elf.
 *
 * In plain words: in authority the R5 is the ONLY writer of UL job frames (UQ1 type 0x16) for the slots it owns. Per
 * UL slot the A53 still builds OAI's job but sends no 0x16; it posts ONE small record (this file's r5s10_rec_t) into
 * a box in the R5's carve-out: the job header payload (OAI's TA / burst flags), the descriptors that are not the
 * PUSCH (SRS, PUCCH, PRACH), where the PUSCH stands in OAI's order, OAI's TX timestamp, the job tag and a check word
 * over OAI's WHOLE job (what the A53 would have sent). The R5 builds the slot's job from that record + ITS OWN PUSCH,
 * cuts it into frames exactly as the A53's transport does (<= 1008 words per frame, never one word before a
 * descriptor's end) and publishes them on ring S - the ring its DL jobs use (ONE prod_r) - one segment at a time, the
 * fence checked before every segment. The R5 keeps a check word over the job it sent: equal to the A53's = the job on
 * air is the one OAI would have sent (the agent counts both).
 *
 * Layout: 0x90000 the box (A53-written), 0x91800 the A53's authority control (A53-written), 0x92000 the R5's
 * authority status (R5-written). The glue maps [0x90000, 0x94000) on its own (ue_fab_ul2a.h) */
/* r5s10_actl_t.lead_us (the A53's late guard, the R5's UL lead) and three R5 counters at the end of k[] (seg_late,
 * job_m9retx, cfg_defer) */
#ifndef R5S10_AUTH_H
#define R5S10_AUTH_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define R5S10_AREA_OFF 0x90000u
#define R5S10_AREA_BYTES 0x4000u
#define R5S10_BOX_OFF 0x90000u
#define R5S10_ACTL_OFF 0x91800u
#define R5S10_RST_OFF 0x92000u
#define R5S10_NBOX 16u
#define R5S10_DMAX 4      /* forwarded (non-PUSCH) descriptors per slot: SRS 1 + PUCCH 2 + PRACH 1 (u7c_slot's limits) */
#define R5S10_DW 4        /* payload words per forwarded descriptor (SRS 2, PUCCH 3, PRACH 3) */
#define R5S10_MAXW 1008u  /* words per frame: P2_MAXP 8064 / 8 (rfsoc_ue_fab.h fab_send) */
#define R5S10_MAXSEG 8u   /* a 27 648-B TB = 3 456 words + <= 40 descriptor words: 4 frames; 8 = room */
#define R5S10_PW 64       /* descriptor words of one job outside the TB (header 3 + forwarded <= 4 x 5 + PUSCH 3 + 5) */
#define R5S10_MAGIC_ACTL 0x41303153u /* "S10A" */
#define R5S10_MAGIC_RST 0x52303153u  /* "S10R" */
enum { R5S10_T_HDR = 0x40, R5S10_T_CW = 0x41, R5S10_T_MAP = 0x42, R5S10_T_PUCCH = 0x43, R5S10_T_PRACH = 0x44, R5S10_T_SRS = 0x45 }; /* = u7_jobc.h U7C_* */

/* record flags */
enum {
  R5S10_F_PUSCH = 1u << 0,   /* OAI's job of the slot has a PUSCH (its TB = the pull the R5 packed) */
  R5S10_F_PRACH = 1u << 1,   /* a PRACH slot (u7c_slot: only the PRACH descriptor goes; the PUSCH is not sent) */
  R5S10_F_KEEP = 1u << 2,    /* the A53 keeps the slot in OAI (verdict != 0: the fabric cannot make it): the R5 sends NOTHING */
  R5S10_F_FK = 1u << 3,      /* F-ACK: the A53 sent the slot's 0x1D UCI_JOB: a main job (header only at least) must follow */
  R5S10_F_NEWDATA = 1u << 4, /* OAI's PUSCH is new data (else a retransmission of pid) */
};

typedef struct {
  uint32_t seq;               /* record number (box slot = seq % N); valid iff chk matches and seq is the expected one */
  uint32_t tx_u;              /* TX slot (U numbering = the pull records') */
  uint32_t tag;               /* the job tag (UQ1 aux3) the A53 would have sent the job with (ue_fab_next_tag) */
  uint32_t ts_lo, ts_hi;      /* OAI's TX timestamp of the slot (UQ1 ts, proc->timestamp_tx) */
  uint32_t job_chk;           /* r5s10_job_chk over OAI's WHOLE job (words + TLAST) = what the A53 would have sent */
  uint16_t frame, slot;       /* the slot (UQ1 aux0 = frame & 1023 | slot << 10) */
  uint8_t flags, n, pusch_pos, pid; /* R5S10_F_*, forwarded descriptors, the PUSCH's index among the descriptors (CW + MAP = one), OAI's pid */
  uint32_t tbs;               /* OAI's PUSCH TBS (0 = none) */
  uint32_t job_nw;            /* OAI's job length in words (information) */
  uint64_t hdr[2];            /* OAI's job header payload words (u7c_hdr: TA, burst flags, n_desc, PRACH bit) */
  uint8_t type[R5S10_DMAX], len[R5S10_DMAX], pos[R5S10_DMAX]; /* forwarded descriptors: u7c type, payload words, index in the job's descriptor order */
  uint8_t rsv[4];
  uint64_t w[R5S10_DMAX][R5S10_DW];
  uint32_t t_us;              /* A53 monotonic us when posted */
  uint32_t chk;
} r5s10_rec_t;
_Static_assert(sizeof(r5s10_rec_t) <= 256, "r5s10_rec_t");
typedef struct {
  volatile uint32_t wr;       /* records posted (A53) */
  uint32_t rsv[15];
  r5s10_rec_t rec[R5S10_NBOX];
} r5s10_box_t;
_Static_assert(R5S10_BOX_OFF + sizeof(r5s10_box_t) <= R5S10_ACTL_OFF, "box");

/* the A53's authority control (A53-written) */
typedef struct {
  volatile uint32_t magic;
  volatile uint32_t want;     /* gen << 1 | 1 = the glue wants UL authority (the R5 leaves the shadow at a clean point); 0 = shadow */
  volatile uint32_t from_u;   /* the first TX slot (U) the R5 owns in this arm generation (records below it are never posted) */
  volatile uint32_t box_from; /* the box seq of this arm generation's first record */
  volatile uint32_t lead_us;  /* 0 = the R5's default */
  uint32_t rsv[11];
} r5s10_actl_t;
_Static_assert(R5S10_ACTL_OFF + sizeof(r5s10_actl_t) <= R5S10_RST_OFF, "actl");

/* the R5's authority status (R5-written) */
enum {
  R5S10_K_WANT_SEEN, R5S10_K_TO_AUTH, R5S10_K_TO_SHADOW, R5S10_K_JOBS, R5S10_K_FIRST, R5S10_K_DONE, R5S10_K_SEGS, R5S10_K_PUSCH_SENT,
  R5S10_K_RECONLY, R5S10_K_NOTHING, R5S10_K_DTX_NOBOX, R5S10_K_DTX_LATE, R5S10_K_DTX_ROOM, R5S10_K_DTX_TOKEN, R5S10_K_DTX_FENCED,
  R5S10_K_DTX_CLAIM, R5S10_K_DTX_BUSY, R5S10_K_DTX_SKIP, R5S10_K_DTX_NOT, R5S10_K_DTX_RS, R5S10_K_PRACH_DROP, R5S10_K_KEEP,
  R5S10_K_FENCED_MID, R5S10_K_JOB_EQ, R5S10_K_JOB_DIFF, R5S10_K_DL_REF_RES, R5S10_K_BOX_TAKEN, R5S10_K_BOX_LATE, R5S10_K_BOX_TORN,
  R5S10_K_BOX_OLD, R5S10_K_PUSCH_NOREC, R5S10_K_TBS_DIFF, R5S10_K_FRAMES, R5S10_K_DTX_PLAN, R5S10_K_LEAD_MIN_US, R5S10_K_SEG_GAP_MAX,
  R5S10_K_JOB_PART, R5S10_K_JOB_M9,
  R5S10_K_SEG_LATE, R5S10_K_JOB_M9RETX, R5S10_K_CFG_DEFER, /* a segment after the first published past T - lead; a RETX of a stored no-data block (named, not a difference); an
       LC-table change held to a clean point */
  R5S10_K_LEAD_US,
  R5S10_K_N };
#define R5S10_K_NAMES "want_seen", "to_auth", "to_shadow", "jobs", "first", "done", "segs", "pusch_sent", "reconly", "nothing", "dtx_nobox", \
  "dtx_late", "dtx_room", "dtx_token", "dtx_fenced", "dtx_claim", "dtx_busy", "dtx_skip", "dtx_not", "dtx_rs", "prach_drop", "keep", \
  "fenced_mid", "job_eq", "job_diff", "dl_ref_res", "box_taken", "box_late", "box_torn", "box_old", "pusch_norec", "tbs_diff", "frames", \
  "dtx_plan", "lead_min_us", "seg_gap_max", "job_part", "job_m9", "seg_late", "job_m9retx", "cfg_defer", "lead_us"
typedef struct {
  volatile uint32_t magic, cap; /* cap 1 = an authority image */
  volatile uint32_t hb;
  volatile uint32_t mode;       /* 0 shadow, 1 authority */
  volatile uint32_t rd;         /* box records consumed (taken / late / torn): the A53 never overwrites one not yet consumed */
  volatile uint32_t last_tx_u;  /* the newest TX slot the R5 built (or decided) a job for */
  volatile uint32_t last_prod;  /* ring S prod after the R5's last UL segment (= r5u2's ul_last_prod) */
  volatile uint32_t cons_seen;  /* the newest cons_r the R5 read */
  volatile uint32_t open;       /* 1 = a UL job is open (segments pending) */
  volatile uint32_t open_tx_u;
  uint32_t rsv[6];
  volatile uint32_t k[R5S10_K_N];
} r5s10_rst_t;
_Static_assert(R5S10_RST_OFF + sizeof(r5s10_rst_t) <= R5S10_AREA_OFF + R5S10_AREA_BYTES, "rst");

#include "r5s10f_blk.h"

/* ------------------------------------------------------------------ the record (A53 post / R5 take) */
static inline uint32_t r5s10_rec_chk(const r5s10_rec_t *r)
{
  uint32_t h = 0x811C9DC5u;
  const uint8_t *b = (const uint8_t *)r;
  for (size_t i = 0; i < offsetof(r5s10_rec_t, chk); i++)
    h = (h ^ b[i]) * 16777619u;
  return h ^ 0x5A5A0010u;
}
typedef uint64_t __attribute__((may_alias)) r5s10_u64a_t; /* the record moves as 8-byte words (no strict-aliasing assumption) */
#ifndef R5S10_FENCE
#define R5S10_FENCE() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
/* A53: 0 posted, 1 box full (the R5 did not consume: stalled - counted; the glue's stall detector fences) */
static inline int r5s10_post(r5s10_box_t *b, uint32_t *seq, uint32_t rd, const r5s10_rec_t *in)
{
  if (*seq - rd >= R5S10_NBOX)
    return 1;
  r5s10_rec_t x = *in;
  x.seq = *seq;
  x.chk = r5s10_rec_chk(&x);
  r5s10_rec_t *r = &b->rec[*seq % R5S10_NBOX];
  /* 8-byte stores into the Normal-NC box (the record is 8-aligned) */
  const r5s10_u64a_t *s = (const r5s10_u64a_t *)(const void *)&x;
  volatile r5s10_u64a_t *d = (volatile r5s10_u64a_t *)(void *)r;
  for (size_t i = 0; i < sizeof x / 8u; i++)
    d[i] = s[i];
  R5S10_FENCE();
  b->wr = ++*seq;
  R5S10_FENCE();
  return 0;
}
/* R5: the oldest not-yet-consumed record, if complete (1 -> *out; the caller consumes it with r5s10_consume). Torn / foreign
   records are consumed + counted here (-1). 0 = nothing. */
static inline int r5s10_peek(const r5s10_box_t *b, uint32_t rd, r5s10_rec_t *out)
{
  const uint32_t wr = b->wr;
  R5S10_FENCE();
  if (rd == wr)
    return 0;
  const volatile r5s10_u64a_t *s = (const volatile r5s10_u64a_t *)(const void *)&b->rec[rd % R5S10_NBOX];
  r5s10_u64a_t *d = (r5s10_u64a_t *)(void *)out;
  for (size_t i = 0; i < sizeof *out / 8u; i++)
    d[i] = s[i];
  if (out->seq != rd || r5s10_rec_chk(out) != out->chk)
    return -1;
  return 1;
}

/* ------------------------------------------------------------------ the job check word (words + TLAST, the A53's and the R5's) */
static inline uint32_t r5s10_chk_init(void) { return 0x811C9DC5u; }
static inline uint32_t r5s10_chk_word(uint32_t h, uint64_t w, int last)
{
  h = (h ^ (uint32_t)w) * 16777619u;
  h = (h ^ (uint32_t)(w >> 32)) * 16777619u;
  return (h ^ (uint32_t)(last ? 1u : 0u)) * 16777619u;
}

/* ------------------------------------------------------------------ the job plan (descriptor words + where the TB goes) */
typedef struct {
  uint64_t w[R5S10_PW];
  uint8_t last[R5S10_PW];
  uint32_t npre, nw_tb, npost; /* words before the TB (w[0..npre)), TB words, words after it (w[npre..npre+npost)) */
  uint32_t tbs;                /* TB bytes (nw_tb = ceil(tbs / 8)); 0 = no PUSCH in the job */
  uint32_t total;              /* words of the whole job */
  uint32_t nseg, cut[R5S10_MAXSEG]; /* frames: frame k = words [k ? cut[k-1] : 0, cut[k]) */
  int pusch_sent;              /* the R5's PUSCH is in the job */
} r5s10_plan_t;

static inline int r5s10_last_at(const r5s10_plan_t *p, uint32_t i)
{
  if (i < p->npre)
    return p->last[i];
  if (i < p->npre + p->nw_tb)
    return i == p->npre + p->nw_tb - 1u;
  return p->last[i - p->nw_tb];
}
/* word i of the job (TB words: little-endian, zero padded = u7c_slot) */
static inline uint64_t r5s10_word_at(const r5s10_plan_t *p, const uint8_t *tb, uint32_t i)
{
  if (i < p->npre)
    return p->w[i];
  if (i < p->npre + p->nw_tb) {
    const uint32_t k = i - p->npre, o = 8u * k;
    uint64_t v = 0;
    if (o + 8u <= p->tbs)
      memcpy(&v, tb + o, 8);
    else
      for (uint32_t b = 0; o + b < p->tbs; b++)
        v |= (uint64_t)tb[o + b] << (8u * b);
    return v;
  }
  return p->w[i - p->nw_tb];
}
/* the transport's cut (rfsoc_ue_fab.h fab_send): <= R5S10_MAXW words per frame, never end a frame exactly one word before a
   descriptor's end. 0 = ok, -1 = too many frames */
static inline int r5s10_cut(r5s10_plan_t *p)
{
  uint32_t s = 0;
  p->nseg = 0;
  while (s < p->total) {
    uint32_t e = s + R5S10_MAXW < p->total ? s + R5S10_MAXW : p->total;
    if (e < p->total && r5s10_last_at(p, e) && !r5s10_last_at(p, e - 1u))
      e--;
    if (p->nseg >= R5S10_MAXSEG || e <= s)
      return -1;
    p->cut[p->nseg++] = e;
    s = e;
  }
  return 0;
}

/* compose slot t's job (u7c_slot's order: the header, the PRACH first and in a PRACH slot ONLY the PRACH, then the grid descriptors in
   OAI's order with the PUSCH at pusch_pos). pw = the R5's PUSCH-only job words from UL-1 (r5u_pusch_shd_t.w: header 3 + CW H + 2 +
   MAP H + 4 = 11 words, tb_at = 6) or NULL; tbs = its TB bytes. The HEADER payload is ALWAYS the record's (OAI's TA / burst flags at
   P10; its descriptor count and PRACH bit rewritten for what goes). Returns 0, -1 = overflow / bad record. */
static inline int r5s10_compose(r5s10_plan_t *p, const uint64_t *pw, const uint8_t *pl, uint32_t tbs, const r5s10_rec_t *r)
{
  memset(p, 0, sizeof *p);
  const int prach = (r->flags & R5S10_F_PRACH) != 0;
  const int pusch = pw && !prach;
  int nd = 0;
  for (int i = 0; i < r->n && i < R5S10_DMAX; i++)
    if (!prach || r->type[i] == R5S10_T_PRACH)
      nd++;
  if (r->n > R5S10_DMAX)
    return -1;
  if (pusch)
    nd += 2;
  uint32_t n = 0;
  int in_post = 0;
#define PUTL(x, l) do { if (n >= R5S10_PW) return -1; p->last[n] = (uint8_t)(l); p->w[n++] = (x); } while (0)
  const uint64_t p0 = (r->hdr[0] & ~((uint64_t)0xF << 15) & ~((uint64_t)1 << 31)) | ((uint64_t)nd << 15) | ((uint64_t)prach << 31);
  PUTL((uint64_t)R5S10_T_HDR | (2ull << 8), 0);
  PUTL(p0, 0);
  PUTL(r->hdr[1], 1);
  for (int i = 0; i < r->n; i++)
    if (r->type[i] == R5S10_T_PRACH) {
      PUTL((uint64_t)r->type[i] | ((uint64_t)r->len[i] << 8), 0);
      for (int k = 0; k < r->len[i]; k++) PUTL(r->w[i][k], k == r->len[i] - 1);
    }
  if (!prach)
    for (int pos = 0; pos <= 8; pos++) {
      if (pusch && pos == r->pusch_pos) {
        const uint32_t nw = (tbs + 7u) / 8u;
        if ((pw[3] & 0xFF) != R5S10_T_CW || (uint32_t)(pw[3] >> 8) != 2u + nw || (pw[6] & 0xFF) != R5S10_T_MAP)
          return -1;
        PUTL(pw[3], pl[3]);
        PUTL(pw[4], pl[4]);
        PUTL(pw[5], nw == 0);
        p->npre = n, p->nw_tb = nw, p->tbs = tbs, in_post = 1;
        for (int k = 6; k < 11; k++) PUTL(pw[k], pl[k]);
      }
      for (int i = 0; i < r->n; i++)
        if (r->type[i] != R5S10_T_PRACH && r->pos[i] == pos) {
          PUTL((uint64_t)r->type[i] | ((uint64_t)r->len[i] << 8), 0);
          for (int k = 0; k < r->len[i]; k++) PUTL(r->w[i][k], k == r->len[i] - 1);
        }
    }
#undef PUTL
  if (!in_post)
    p->npre = n, p->nw_tb = 0, p->tbs = 0;
  p->npost = n - p->npre;
  p->total = n + p->nw_tb;
  p->pusch_sent = pusch;
  return r5s10_cut(p);
}

/* the UQ1 header of frame k of a UL job (rfsoc_ue_wire.h uq1_hdr_t, 38 B, = rfsoc_ue_fab.h fab_build for type 0x16): magic, version,
   type, FIRST / LAST, nsamps = payload / 4, seq (the R5's own 0x16 counter), aux0 frame | slot << 10, ts, aux1 = the frame's byte
   offset, aux2 = the job's bytes, aux3 = the tag, aux4 0 */
static inline void r5s10_st16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8); }
static inline void r5s10_st32(uint8_t *p, uint32_t v) { r5s10_st16(p, (uint16_t)v), r5s10_st16(p + 2, (uint16_t)(v >> 16)); }
static inline void r5s10_uq1(uint8_t *u, const r5s10_plan_t *p, const r5s10_rec_t *r, uint32_t k, uint32_t seq)
{
  const uint32_t s = k ? p->cut[k - 1u] : 0u, e = p->cut[k];
  memset(u, 0, 38);
  r5s10_st16(u + 0, 0x5155u);
  u[2] = 1u;
  u[3] = 0x16u;
  r5s10_st16(u + 4, (uint16_t)((k == 0 ? 1u : 0u) | (k == p->nseg - 1u ? 2u : 0u)));
  r5s10_st16(u + 6, (uint16_t)((e - s) * 8u / 4u));
  r5s10_st32(u + 8, seq);
  r5s10_st32(u + 12, (uint32_t)(r->frame & 0x3FFu) | (uint32_t)(r->slot & 0x1Fu) << 10);
  r5s10_st32(u + 16, r->ts_lo), r5s10_st32(u + 20, r->ts_hi);
  r5s10_st32(u + 24, (s * 8u) & 0xFFFFFFu);
  r5s10_st32(u + 28, (p->total * 8u) & 0xFFFFFFu);
  r5s10_st32(u + 32, r->tag);
}
/* the payload of frame k: words [s, e) little-endian into dst (8-aligned); returns bytes; *h runs the job check word. Range-wise: the
   descriptor words before the TB, the TB's whole words (8-byte copies), its zero-padded last word, the words after it */
static inline uint32_t r5s10_payload(uint8_t *dst, const r5s10_plan_t *p, const uint8_t *tb, uint32_t k, uint32_t *h)
{
  const uint32_t s = k ? p->cut[k - 1u] : 0u, e = p->cut[k], npre = p->npre, ntb = p->nw_tb, tbs = p->tbs;
  uint32_t hh = *h;
  r5s10_u64a_t *d = (r5s10_u64a_t *)(void *)dst;
  for (uint32_t i = s; i < e; i++) {
    uint64_t v;
    int l;
    if (i < npre)
      v = p->w[i], l = p->last[i];
    else if (i < npre + ntb) {
      const uint32_t o = 8u * (i - npre);
      if (o + 8u <= tbs)
        memcpy(&v, tb + o, 8);
      else {
        v = 0;
        for (uint32_t b = 0; o + b < tbs; b++)
          v |= (uint64_t)tb[o + b] << (8u * b);
      }
      l = i == npre + ntb - 1u;
    } else
      v = p->w[i - ntb], l = p->last[i - ntb];
    d[i - s] = v;
    hh = r5s10_chk_word(hh, v, l);
  }
  *h = hh;
  return 8u * (e - s);
}
/* the payload of frame k WITHOUT the job check word. The descriptor words one by one, the TB's whole words as ONE
  block copy (cpy = r5s8_cpy: 32-B LDM / STM, MBENCH store -> Normal-NC 0.75 ns/B), its zero-padded last word, the
  words after it. Same bytes as r5s10_payload. */
typedef void (*r5s10f_cpy_t)(uint8_t *d, const uint8_t *s, uint32_t n);
static inline uint32_t r5s10f_payload(uint8_t *dst, const r5s10_plan_t *p, const uint8_t *tb, uint32_t k, r5s10f_cpy_t cpy)
{
  const uint32_t s = k ? p->cut[k - 1u] : 0u, e = p->cut[k], npre = p->npre, ntb = p->nw_tb, tbs = p->tbs, nfull = tbs / 8u;
  r5s10_u64a_t *d = (r5s10_u64a_t *)(void *)dst;
  uint32_t i = s;
  for (; i < e && i < npre; i++)
    d[i - s] = p->w[i];
  if (i < e && i < npre + nfull) { /* the TB's whole words [i, b) */
    const uint32_t b = e < npre + nfull ? e : npre + nfull;
    cpy((uint8_t *)(void *)&d[i - s], tb + 8u * (i - npre), 8u * (b - i));
    i = b;
  }
  for (; i < e && i < npre + ntb; i++) { /* the zero-padded last word */
    const uint32_t o = 8u * (i - npre);
    uint64_t v = 0;
    for (uint32_t c = 0; o + c < tbs; c++)
      v |= (uint64_t)tb[o + c] << (8u * c);
    d[i - s] = v;
  }
  for (; i < e; i++)
    d[i - s] = p->w[i - ntb];
  return 8u * (e - s);
}
/* the job check word over words [a, b) of the job (= r5s10_payload's running hash, range-wise): returns the new
  running value. w / last = the job's descriptor words (before the TB: [0, npre), after it: [npre, ...)) */
/* the block copy of the SAME cached words 6 462 ns: not the memory - the loop.
  0x3ee14: bl memcpy per word. The same check word (r5s10_chk_word, bit-exact: the A53's / the glue's job check
  word is unchanged) with the TB's whole words in their own tight loop: two inline 32-bit loads (__builtin_memcpy:
  one LDR each), and the word's three FNV steps folded into two multiplies (TLAST 0: (h ^ 0) * P = h * P, so h3 =
  (((h ^ lo) * P) ^ hi) * P^2 mod 2^32). */
#define R5S10G_FNV_P 16777619u
#define R5S10G_FNV_P2 (16777619u * 16777619u) /* mod 2^32 */
static inline uint32_t r5s10f_chk_tbw(uint32_t h, const uint8_t *tb, uint32_t n)
{
  for (const uint8_t *e = tb + 8u * n; tb != e; tb += 8) {
    uint32_t lo, hi;
    __builtin_memcpy(&lo, tb, 4);
    __builtin_memcpy(&hi, tb + 4, 4);
    h = (((h ^ lo) * R5S10G_FNV_P) ^ hi) * R5S10G_FNV_P2;
  }
  return h;
}
/* the descriptor words, the TB's padded last word (and its TLAST), the words after the TB - one out-of-line copy (in
  BTCM1's .text_c with the other r5s10f_ helpers; it runs over a few words per call) */
static __attribute__((noinline, unused)) uint32_t r5s10f_hash_slow(uint32_t hh, const uint64_t *w, const uint8_t *last, uint32_t npre, uint32_t ntb, uint32_t tbs,
                                        const uint8_t *tb, uint32_t a, uint32_t b)
{
  for (uint32_t i = a; i < b; i++) {
    uint64_t v;
    int l;
    if (i < npre)
      v = w[i], l = last[i];
    else if (i < npre + ntb) {
      const uint32_t o = 8u * (i - npre);
      if (o + 8u <= tbs)
        memcpy(&v, tb + o, 8);
      else {
        v = 0;
        for (uint32_t c = 0; o + c < tbs; c++)
          v |= (uint64_t)tb[o + c] << (8u * c);
      }
      l = i == npre + ntb - 1u;
    } else
      v = w[i - ntb], l = last[i - ntb];
    hh = r5s10_chk_word(hh, v, l);
  }
  return hh;
}
static inline uint32_t r5s10f_hash_w(uint32_t hh, const uint64_t *w, const uint8_t *last, uint32_t npre, uint32_t ntb, uint32_t tbs,
                                     const uint8_t *tb, uint32_t a, uint32_t b)
{
  /* the TB's words before its LAST word (whole 8-byte words, TLAST 0) in the tight loop; the last TB word (padded /
    TLAST 1) and every descriptor word per word as before */
  const uint32_t nf = ntb && tb ? ntb - 1u : 0u, f0 = npre, f1 = npre + (nf < tbs / 8u ? nf : tbs / 8u);
  const uint32_t s = a > f0 ? a : f0, e = b < f1 ? b : f1;
  if (s < e) {
    hh = r5s10f_hash_slow(hh, w, last, npre, ntb, tbs, tb, a, s);
    hh = r5s10f_chk_tbw(hh, tb + 8u * (s - npre), e - s);
    a = e;
  }
  return r5s10f_hash_slow(hh, w, last, npre, ntb, tbs, tb, a, b);
}
static inline uint32_t r5s10f_hash(uint32_t hh, const r5s10_plan_t *p, const uint8_t *tb, uint32_t a, uint32_t b)
{
  return r5s10f_hash_w(hh, p->w, p->last, p->npre, p->nw_tb, p->tbs, tb, a, b);
}
#endif
