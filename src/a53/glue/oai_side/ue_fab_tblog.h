/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_tblog.h: Optional binary log with one record per downlink transport block.
 */
/* One fixed 48-byte binary record per
 *   TB   every DL transport block the glue's P7 saw: the DCI side (MCS / table, PRBs, symbols, TBS, layers, RV, OAI's
 *        new-data bit, the job's NDI, P7's decision, the PDCCH / PDSCH job times against the slot's T(n), the slot class)
 *        joined in the glue by (frame.slot, cw, pid) with the fabroot core's result (ue_fab_set_tbres: act, host ACK,
 *        record ACK, front code, reason, C, failed CBs, LDPC iterations, host-late, guard, record / finish times);
 *   PC   every PDCCH job of a slot that was NOT sent (cause: host-late / verdict / pre-grid / send error);
 *   UCI  every PUCCH occasion that carries CSI as OAI's MAC built it (HARQ bits + payload, SR, CSI part 1 bits + payload,
 *        RI / i2 sent, measured i2, CQI sent).
 *
 * Threads: producers (the completion thread for TB results, UE_thread for P7-only TBs / PC / resync drops, OAI's MAC for
 * UCI) never do file I/O and never wait: a record is copied into a bounded lock-free MPSC queue of fixed cells (Vyukov) or
 * dropped + counted when the queue is full. The consumer is the glue's SCHED_OTHER log thread (rfsoc_fablog, every 20 ms):
 * it writes the queued records to a RING FILE of at most max_bytes (header + a whole number of records; when full it goes
 * on right after the header = the file keeps the newest records). Every record carries a global sequence number (taken
 * before the enqueue, so a dropped record leaves a gap) and a 16-bit FNV-1a checksum. Knob off: no state at all.
 *
 * P7 side table: per (frame % 16, slot % 32, cw) the DCI side of the TB, written by UE_thread at P7 BEFORE the core
 * registration (so every later result of that registration sees it: the core's mutex orders them), read by the result
 * hook; key = (sfn, slot, cw, pid) checked on read (an entry is reused only 160 ms later).
 *
 * File (little-endian): tbl_fhdr_t (64 B), then 48-byte records tbl_rec_t.
 *
 * UE_FAB_TBLOGX=<file> = a SIDECAR ring file (magic "UETBLOGX", file version 2, the same 64-B header and 48-B frame)
 * with one record of type 4 (TBX, record version 2) per TB result record of the main file: the fabric's own
 * channel-estimate numbers for that TB, joined by tb_seq = the TB record's seq in the main file. The main file stays
 * version 1 byte for byte (every v1 reader / judge reads it as before); a v1 reader given the sidecar refuses it
 * (magic). */
#ifndef UE_FAB_TBLOG_H
#define UE_FAB_TBLOG_H
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define TBL_FMAGIC "UETBLOG1"
#define TBL_VER 1u
#define TBL_REC 48u
#define TBL_P7N 512 /* (frame & 15) * 32 + (slot & 31) */
#define TBL_FMAGIC_X "UETBLOGX" /* the v2 sidecar */
#define TBL_VER_X 2u
enum { TBL_T_TB = 1, TBL_T_PC = 2, TBL_T_UCI = 3, TBL_T_TBX = 4 };
#define TBL_NONE16 INT16_MIN /* a time that is not known */
#define TBL_PC_HOSTLATE 2    /* = ue_pdcch_cmp.h PC_US_HOSTLATE (the glue asserts it) */

typedef struct {
  char magic[8];
  uint32_t ver, rec_bytes, hdr_bytes, max_bytes;
  int64_t t0_mono_us, t0_real_us; /* CLOCK_MONOTONIC / CLOCK_REALTIME us at open (record t_ms counts from t0_mono) */
  uint32_t qcells, spf;           /* queue cells; slots per frame (0 = not known at open) */
  uint32_t rsv[4];
} tbl_fhdr_t; /* 64 B */

typedef struct {
  uint8_t type, ver;
  uint16_t csum;   /* FNV-1a over bytes 4..47 (seq included), folded to 16 bits; never 0 for a written record */
  uint32_t seq;    /* global, from 1; a gap = a dropped record */
  uint32_t t_ms;   /* CLOCK_MONOTONIC ms - t0 when the record was made */
  uint16_t frame;  /* sfn [9:0] | (hfn & 63) << 10 */
  uint8_t slot;
  uint8_t cls;     /* [3:0] the slot class (glue's SC_*: 0 ssb 1 ssbcsi 2 csi 3-6 k1-k4 7 dl 8 ul; 15 = not classified),
                      [4] a CSI-RS / CSI-IM occasion in the slot (P9), [5] an SSB slot by OAI's p13b rule (only with SLOT_CLS) */
} tbl_hdr_t; /* 16 B */

/* type TB: act 0 = P7 only (OAI decodes: no core registration), else the core's 1 record, 2 NACK at the deadline,
   3 immediate NACK, 4 shadow, 5 voided (never sent), 6 dropped by a resync */
typedef struct {
  uint8_t pid, act, p8, verdict; /* p8 = P7's UE_FAB_P8_* (0xFF: no P7 entry), verdict = the job's compile verdict */
  uint8_t mcs, mtab_nl, qm, rv_nd; /* mtab_nl = mcs_table [1:0] | Nl [4:2] | cw [5]; rv_nd = rv [1:0] | OAI new data [2]
                                      | the job's NDI (ndi_job, C6 first reception) [3] | UE round (DLround, 0..7) [6:4] */
  uint8_t rnti_type, k1;
  uint16_t nprb;
  uint8_t sym, fc, reason, C;    /* sym = start symbol [3:0] | number of symbols [7:4] (14 -> 0xE); fc / reason / C: the record (0xFF none; C saturates
       at 254) */
  uint32_t tbs;                  /* bits */
  uint8_t cbf, it_max, fl, fl2;  /* failed CBs, max LDPC iterations (0xFF none);
                                    fl  [0] host ACK (what OAI's MAC got) [1] record ACK [2] record in [3] record late
                                        [4] host-late job (UE_FAB_TB_HL_US) [5] OAI's stale guard [6] record bad [7] shadow
                                    fl2 [0] F-ACK [1] C6 no-RE slot [2] the slot's PDCCH job was sent [3] payload short
                                        [4] epoch drop [5] T(n) unknown [6] no P7 entry (join miss) [7] PDCCH host-late */
  int16_t t_pc, t_job, t_rec, t_fin; /* us against the slot's T(n): PDCCH job send, PDSCH job send, record arrival,
                                        finish (TBL_NONE16: none / T unknown; saturated at +-32767) */
} tbl_tb_t; /* 32 B */

typedef struct {
  uint8_t cause, verdict, nss, rsv0; /* cause: ue_pdcch_cmp.h PC_US_* (0 verdict 1 pre-grid 2 host-late 3 send error) */
  int16_t t_send, rsv1;              /* the job's time against T(n) (TBL_NONE16: T unknown) */
  uint32_t tag;
  uint8_t rsv[20];
} tbl_pc_t; /* 32 B */

typedef struct {
  uint8_t fmt, n_harq, n_sr, sr;     /* PUCCH format; HARQ bits; SR bits / payload */
  uint8_t p1_bits, ri, i2, i2_meas;  /* CSI part-1 bits; RI index sent (0 = rank 1); i2 sent; i2 measured */
  uint8_t cqi, nrep, rsv0, rsv1;     /* CQI sent; payload builds of this occasion so far (2 = built twice) */
  uint32_t ack;                      /* HARQ payload (OAI's bit order) */
  uint64_t p1;                       /* CSI part-1 payload as put on air (bit-reversed by OAI) */
  uint8_t rsv[8];
} tbl_uci_t; /* 32 B */

/* type TBX (sidecar only, record version 2): the header's frame / slot / cls = the TB record's */
typedef struct {
  uint32_t tb_seq;          /* the TB record's seq in the main file (0: that record was dropped) */
  uint32_t level;           /* TB record: channel level (ue_pdsch_eq, OAI's avg |h|^2 of the first data symbol)
       0xFFFFFFFF = no TB record */
  uint32_t nvar, nvar_last; /* measurement record: OAI's accumulated nvar over the DMRS symbols, the last symbol's (0: none) */
  int16_t pos[4];           /* per DMRS-symbol entry (estimation order): the delay IDFT's peak position (delay_max_pos, int13;
                               OAI's est_delay = pos when valid, else 0; OAI then clamps it to +-20); TBL_NONE16 = no entry */
  uint8_t pk[4];            /* [6:0] tbl_l2c(delay_max_val) (the peak |x|^2 >> 1; 0 = 0), [7] delay valid (peak / mean > 15) */
  uint32_t w;               /* [11:0] sum of LDPC iterations, [17:12] log2_maxh, [23:18] CBs the engine passed with a CRC
                               fail, [29:24] CBs the engine failed with a CRC ok, [30] measurement record joined, [31] a DMRS
                               symbol of rank >= 4 was skipped */
} tbl_tbx_t; /* 32 B */

typedef struct {
  tbl_hdr_t h;
  union {
    tbl_tb_t tb;
    tbl_pc_t pc;
    tbl_uci_t uci;
    tbl_tbx_t tbx;
    uint8_t raw[32];
  } u;
} tbl_rec_t;
_Static_assert(sizeof(tbl_fhdr_t) == 64 && sizeof(tbl_hdr_t) == 16 && sizeof(tbl_tb_t) == 32 && sizeof(tbl_pc_t) == 32
                   && sizeof(tbl_uci_t) == 32 && sizeof(tbl_tbx_t) == 32 && sizeof(tbl_rec_t) == TBL_REC, "tblog layout");

/* the DCI side of one TB (P7), keyed */
typedef struct {
  _Atomic uint32_t key;
  uint8_t mcs, mtab_nl, qm, rv_nd, rnti_type, k1, sym, p8, verdict, cls, pc_sent, pc_cause;
  uint16_t nprb;
  int16_t t_pc, t_job;
  int64_t T_us;
} tbl_p7_t;

typedef struct {
  _Atomic uint64_t seq;
  uint8_t b[TBL_REC];
  uint8_t pad[64 - 8 - TBL_REC];
} tbl_cell_t;

typedef struct {
  FILE *f;
  uint32_t max_bytes, hdr_bytes;
  long pos;                 /* consumer: file write position */
  tbl_cell_t *cell;
  uint32_t n;               /* cells (power of two) */
  _Atomic uint64_t enq;     /* producers */
  uint64_t deq;             /* consumer */
  _Atomic uint32_t seq;
  int64_t t0;
  _Atomic uint32_t spf_req; /* tbl_set_spf: slots per frame once the cell is known; the consumer writes it into the header */
  int spf_done;
  /* counters */
  _Atomic uint64_t n_rec[5], n_drop, n_bytes, n_wrap, n_werr, n_miss, n_r0, n_r0_nack, n_rx, n_rx_nack;
  tbl_p7_t p7[TBL_P7N][2];
} tbl_t;

static inline uint16_t tbl_csum(const uint8_t *b)
{
  uint32_t h = 2166136261u;
  for (unsigned i = 4; i < TBL_REC; i++)
    h = (h ^ b[i]) * 16777619u;
  h = (h >> 16) ^ (h & 0xFFFF);
  return h ? (uint16_t)h : 1;
}
static inline int16_t tbl_s16(int64_t v)
{
  return v > 32767 ? 32767 : v < -32767 ? -32767 : (int16_t)v;
}
static inline uint8_t tbl_u8(int v) /* -1 -> 0xFF, saturate at 254 */
{
  return v < 0 ? 0xFF : v > 254 ? 254 : (uint8_t)v;
}
static inline int tbl_p7_idx(int frame, int slot) { return (frame & 15) * 32 + (slot & 31); }
static inline uint32_t tbl_p7_key(int frame, int slot, int cw, int pid)
{
  return 0x80000000u | (uint32_t)(frame & 1023) << 16 | (uint32_t)(slot & 63) << 8 | (uint32_t)(pid & 63) << 1 | (uint32_t)(cw & 1);
}

/* open: path, ring file bound (bytes), queue cells, t0 / real-time t0 (us), slots per frame. NULL on error.
  tbl_open_v = the same with the file's magic / version (the v2 sidecar: TBL_FMAGIC_X, TBL_VER_X) */
static inline tbl_t *tbl_open_v(const char *path, uint64_t max_bytes, uint32_t cells, int64_t t0_mono, int64_t t0_real, int spf,
                                const char *magic, uint32_t ver);
static inline tbl_t *tbl_open(const char *path, uint64_t max_bytes, uint32_t cells, int64_t t0_mono, int64_t t0_real, int spf)
{
  return tbl_open_v(path, max_bytes, cells, t0_mono, t0_real, spf, TBL_FMAGIC, TBL_VER);
}
static inline tbl_t *tbl_open_v(const char *path, uint64_t max_bytes, uint32_t cells, int64_t t0_mono, int64_t t0_real, int spf,
                                const char *magic, uint32_t ver)
{
  uint32_t n = 1024;
  while (n < cells && n < (1u << 20))
    n <<= 1;
  tbl_t *l = calloc(1, sizeof(*l));
  if (!l)
    return NULL;
  l->cell = calloc(n, sizeof(tbl_cell_t));
  l->f = fopen(path, "wb");
  if (!l->cell || !l->f) {
    if (l->f)
      fclose(l->f);
    free(l->cell);
    free(l);
    return NULL;
  }
  l->n = n;
  for (uint32_t i = 0; i < n; i++)
    atomic_store_explicit(&l->cell[i].seq, i, memory_order_relaxed);
  tbl_fhdr_t h;
  memset(&h, 0, sizeof(h));
  memcpy(h.magic, magic, 8);
  h.ver = ver, h.rec_bytes = TBL_REC, h.hdr_bytes = sizeof(h);
  if (max_bytes < sizeof(h) + 64 * TBL_REC)
    max_bytes = sizeof(h) + 64 * TBL_REC;
  if (max_bytes > 0xFFFFFFFFull - TBL_REC)
    max_bytes = 0xFFFFFFFFull - TBL_REC;
  h.max_bytes = (uint32_t)(sizeof(h) + (max_bytes - sizeof(h)) / TBL_REC * TBL_REC);
  h.t0_mono_us = t0_mono, h.t0_real_us = t0_real, h.qcells = n, h.spf = (uint32_t)(spf > 0 ? spf : 0);
  l->spf_done = spf > 0;
  l->max_bytes = h.max_bytes, l->hdr_bytes = sizeof(h), l->t0 = t0_mono;
  if (fwrite(&h, sizeof(h), 1, l->f) != 1)
    atomic_fetch_add(&l->n_werr, 1);
  fflush(l->f);
  l->pos = sizeof(h);
  return l;
}

/* producer (any thread): r's header type / frame / slot / cls and body filled; seq, csum, ver, t_ms are set here.
   0 = queued, -1 = dropped (queue full) */
static inline int tbl_push(tbl_t *l, tbl_rec_t *r, int64_t now_us)
{
  r->h.ver = r->h.type == TBL_T_TBX ? TBL_VER_X : TBL_VER; /* TBX = record version 2 */
  r->h.seq = atomic_fetch_add_explicit(&l->seq, 1, memory_order_relaxed) + 1;
  r->h.t_ms = (uint32_t)((now_us - l->t0) / 1000);
  r->h.csum = tbl_csum((const uint8_t *)r);
  uint64_t pos = atomic_load_explicit(&l->enq, memory_order_relaxed);
  tbl_cell_t *c;
  for (;;) {
    c = &l->cell[pos & (l->n - 1)];
    const uint64_t s = atomic_load_explicit(&c->seq, memory_order_acquire);
    const int64_t d = (int64_t)(s - pos);
    if (d == 0) {
      if (atomic_compare_exchange_weak_explicit(&l->enq, &pos, pos + 1, memory_order_relaxed, memory_order_relaxed))
        break;
    } else if (d < 0) {
      atomic_fetch_add_explicit(&l->n_drop, 1, memory_order_relaxed);
      return -1;
    } else
      pos = atomic_load_explicit(&l->enq, memory_order_relaxed);
  }
  memcpy(c->b, r, TBL_REC);
  atomic_store_explicit(&c->seq, pos + 1, memory_order_release);
  if (r->h.type >= 1 && r->h.type <= 4)
    atomic_fetch_add_explicit(&l->n_rec[r->h.type], 1, memory_order_relaxed);
  return 0;
}

/* the cell's slots per frame (opened before the cell was known): the consumer patches the file header */
static inline void tbl_set_spf(tbl_t *l, int spf)
{
  if (l && spf > 0)
    atomic_store(&l->spf_req, (uint32_t)spf);
}
/* consumer (one thread): everything queued to the ring file; returns the records written */
static inline int tbl_drain(tbl_t *l)
{
  if (!l || !l->f)
    return 0;
  if (!l->spf_done && atomic_load(&l->spf_req)) {
    const uint32_t v = atomic_load(&l->spf_req);
    if (fseek(l->f, (long)offsetof(tbl_fhdr_t, spf), SEEK_SET) || fwrite(&v, 4, 1, l->f) != 1 || fseek(l->f, l->pos, SEEK_SET))
      atomic_fetch_add(&l->n_werr, 1);
    l->spf_done = 1;
  }
  int n = 0;
  uint8_t b[TBL_REC];
  for (;;) {
    tbl_cell_t *c = &l->cell[l->deq & (l->n - 1)];
    if (atomic_load_explicit(&c->seq, memory_order_acquire) != l->deq + 1)
      break;
    memcpy(b, c->b, TBL_REC);
    atomic_store_explicit(&c->seq, l->deq + l->n, memory_order_release);
    l->deq++;
    if (l->pos + (long)TBL_REC > (long)l->max_bytes) {
      l->pos = l->hdr_bytes;
      atomic_fetch_add(&l->n_wrap, 1);
      if (fseek(l->f, l->pos, SEEK_SET))
        atomic_fetch_add(&l->n_werr, 1);
    }
    if (fwrite(b, 1, TBL_REC, l->f) != TBL_REC)
      atomic_fetch_add(&l->n_werr, 1);
    l->pos += TBL_REC;
    atomic_fetch_add_explicit(&l->n_bytes, TBL_REC, memory_order_relaxed);
    n++;
  }
  if (n)
    fflush(l->f);
  return n;
}
static inline void tbl_close(tbl_t *l)
{
  if (!l || !l->f)
    return;
  tbl_drain(l);
  fclose(l->f);
  l->f = NULL;
}

/* UE_thread (P7): the DCI side of (frame, slot, cw, pid) */
static inline void tbl_p7_put(tbl_t *l, int frame, int slot, int cw, int pid, const tbl_p7_t *v)
{
  tbl_p7_t *e = &l->p7[tbl_p7_idx(frame, slot)][cw & 1];
  atomic_store_explicit(&e->key, 0, memory_order_relaxed);
  atomic_thread_fence(memory_order_release);
  e->mcs = v->mcs, e->mtab_nl = v->mtab_nl, e->qm = v->qm, e->rv_nd = v->rv_nd, e->rnti_type = v->rnti_type, e->k1 = v->k1;
  e->sym = v->sym, e->p8 = v->p8, e->verdict = v->verdict, e->cls = v->cls, e->pc_sent = v->pc_sent, e->pc_cause = v->pc_cause;
  e->nprb = v->nprb, e->t_pc = v->t_pc, e->t_job = v->t_job, e->T_us = v->T_us;
  atomic_store_explicit(&e->key, tbl_p7_key(frame, slot, cw, pid), memory_order_release);
}
/* the result side: 1 = *o is the entry of (frame, slot, cw, pid) */
static inline int tbl_p7_get(tbl_t *l, int frame, int slot, int cw, int pid, tbl_p7_t *o)
{
  tbl_p7_t *e = &l->p7[tbl_p7_idx(frame, slot)][cw & 1];
  const uint32_t k = tbl_p7_key(frame, slot, cw, pid);
  if (atomic_load_explicit(&e->key, memory_order_acquire) != k)
    return 0;
  o->mcs = e->mcs, o->mtab_nl = e->mtab_nl, o->qm = e->qm, o->rv_nd = e->rv_nd, o->rnti_type = e->rnti_type, o->k1 = e->k1;
  o->sym = e->sym, o->p8 = e->p8, o->verdict = e->verdict, o->cls = e->cls, o->pc_sent = e->pc_sent, o->pc_cause = e->pc_cause;
  o->nprb = e->nprb, o->t_pc = e->t_pc, o->t_job = e->t_job, o->T_us = e->T_us;
  atomic_thread_fence(memory_order_acquire);
  if (atomic_load_explicit(&e->key, memory_order_relaxed) != k)
    return 0;
  return 1;
}

/* the DCI side into a TB record (also the P7-only record) */
static inline void tbl_tb_p7(tbl_rec_t *r, const tbl_p7_t *p)
{
  r->u.tb.mcs = p->mcs, r->u.tb.mtab_nl = p->mtab_nl, r->u.tb.qm = p->qm, r->u.tb.rv_nd = p->rv_nd;
  r->u.tb.rnti_type = p->rnti_type, r->u.tb.k1 = p->k1, r->u.tb.nprb = p->nprb, r->u.tb.sym = p->sym;
  r->u.tb.p8 = p->p8, r->u.tb.verdict = p->verdict;
  r->u.tb.t_pc = p->t_pc, r->u.tb.t_job = p->t_job;
  r->h.cls = p->cls;
  if (p->pc_sent)
    r->u.tb.fl2 |= 4;
  if (p->pc_cause == TBL_PC_HOSTLATE)
    r->u.tb.fl2 |= 128;
  if (!p->T_us)
    r->u.tb.fl2 |= 32;
}

#ifdef UE_FAB_H
/* the result hook's record: the core's result (ue_fab_tbres_t) joined with the P7 side; counts round 0 (rv 0) / retx */
static inline void tbl_tb_result(tbl_t *l, const ue_fab_tbres_t *x, tbl_rec_t *r)
{
  memset(r, 0, sizeof(*r));
  r->h.type = TBL_T_TB;
  r->h.frame = (uint16_t)((x->frame & 1023) | (x->hfn & 63) << 10);
  r->h.slot = (uint8_t)x->slot;
  r->h.cls = 15;
  tbl_tb_t *t = &r->u.tb;
  t->pid = (uint8_t)x->pid;
  t->act = (uint8_t)x->act;
  t->p8 = 0xFF;
  t->tbs = x->tbs;
  t->rnti_type = (uint8_t)x->rnti_type, t->k1 = (uint8_t)x->k1;
  t->mtab_nl = (uint8_t)((x->cw & 1) << 5);
  t->fc = tbl_u8(x->front_code), t->reason = tbl_u8(x->reason), t->C = tbl_u8(x->C), t->cbf = tbl_u8(x->cb_fails);
  t->it_max = tbl_u8(x->it_max);
  t->fl = (uint8_t)((x->ack ? 1 : 0) | (x->rec_ack == 1 ? 2 : 0) | (x->have_rec == 1 ? 4 : 0) | (x->have_rec == -1 ? 8 : 0)
                    | (x->hl ? 16 : 0) | (x->guard ? 32 : 0) | (x->rec_bad ? 64 : 0) | (x->shadow ? 128 : 0));
  t->fl2 = (uint8_t)((x->fack ? 1 : 0) | (x->c6_nore ? 2 : 0) | (x->pl_short ? 8 : 0) | (x->epoch_drop ? 16 : 0));
  t->t_pc = t->t_job = t->t_rec = t->t_fin = TBL_NONE16;
  tbl_p7_t p;
  if (tbl_p7_get(l, x->frame, x->slot, x->cw, x->pid, &p)) {
    tbl_tb_p7(r, &p);
    if (p.T_us) {
      t->t_rec = x->t_rec_us ? tbl_s16(x->t_rec_us - p.T_us) : TBL_NONE16;
      t->t_fin = x->t_fin_us ? tbl_s16(x->t_fin_us - p.T_us) : TBL_NONE16;
    }
    if (x->act >= 1 && x->act <= 3 && !x->shadow && !x->epoch_drop) { /* what the gNB counts: rv 0 = its round 0 */
      const int r0 = (p.rv_nd & 3) == 0;
      atomic_fetch_add_explicit(r0 ? &l->n_r0 : &l->n_rx, 1, memory_order_relaxed);
      if (!x->ack)
        atomic_fetch_add_explicit(r0 ? &l->n_r0_nack : &l->n_rx_nack, 1, memory_order_relaxed);
    }
  } else {
    t->fl2 |= 64;
    atomic_fetch_add_explicit(&l->n_miss, 1, memory_order_relaxed);
  }
}
#endif

#ifdef UE_FAB_H
/* log code of a peak power: 0 = 0, else 4 floor(log2 v) + the 2 bits after the leading one + 1 (v ~ 2^e (1 + (m +
  0.5) / 4); 1 .. 127) */
static inline uint8_t tbl_l2c(uint32_t v)
{
  if (!v)
    return 0;
  const int e = 31 - __builtin_clz(v);
  const uint32_t m = e >= 2 ? (v >> (e - 2)) & 3 : (v << (2 - e)) & 3;
  const int c = 4 * e + (int)m + 1;
  return (uint8_t)(c > 127 ? 127 : c);
}
/* the TBX record of one result (x) whose TB record is tb (its seq: tb_seq, 0 = dropped); out: per-TB facts for the counters:
   *nent entries, *clamp = an entry with a valid delay and |pos| >= 20, *incons = an entry whose est_delay != (valid ? pos : 0) */
static inline void tbl_tbx_result(const ue_fab_tbres_t *x, const tbl_rec_t *tb, uint32_t tb_seq, tbl_rec_t *r, int *nent,
                                  int *clamp, int *incons)
{
  memset(r, 0, sizeof(*r));
  r->h.type = TBL_T_TBX;
  r->h.frame = tb->h.frame, r->h.slot = tb->h.slot, r->h.cls = tb->h.cls;
  tbl_tbx_t *t = &r->u.tbx;
  t->tb_seq = tb_seq;
  const int hr = x->have_rec == 1;
  t->level = hr ? x->level : 0xFFFFFFFFu;
  uint32_t w = 0;
  if (hr)
    w = (uint32_t)(x->it_sum & 0xFFF) | (uint32_t)(x->log2_maxh & 63) << 12 | (uint32_t)(x->pne_p1c0 & 63) << 18
        | (uint32_t)(x->pne_p0c1 & 63) << 24;
  *nent = *clamp = *incons = 0;
  for (int q = 0; q < 4; q++)
    t->pos[q] = TBL_NONE16;
  if (x->meas) {
    w |= 1u << 30 | (x->m.skipped ? 1u << 31 : 0);
    t->nvar = x->m.nvar, t->nvar_last = x->m.nvar_last;
    for (int q = 0; q < 4; q++) {
      if (!x->m.e_valid[q])
        continue;
      (*nent)++;
      t->pos[q] = x->m.e_pos[q];
      t->pk[q] = (uint8_t)(tbl_l2c(x->m.e_max[q]) | (x->m.e_dvalid[q] ? 128 : 0));
      if (x->m.e_dvalid[q] && (x->m.e_pos[q] >= 20 || x->m.e_pos[q] <= -20))
        *clamp = 1;
      if (x->m.e_est[q] != (x->m.e_dvalid[q] ? x->m.e_pos[q] : 0))
        *incons = 1;
    }
  }
  t->w = w;
}
#endif

static inline int tbl_stats(tbl_t *l, char *b, int n)
{
  const uint64_t r0 = atomic_load(&l->n_r0), rx = atomic_load(&l->n_rx);
  const int k = snprintf(b, n,
                         " | tblog rec tb %llu pc %llu uci %llu drop %llu bytes %llu wrap %llu werr %llu joinmiss %llu;"
                         " rv0 %llu nack %llu (%.3f %%) retx %llu nack %llu",
                         (unsigned long long)atomic_load(&l->n_rec[TBL_T_TB]), (unsigned long long)atomic_load(&l->n_rec[TBL_T_PC]),
                         (unsigned long long)atomic_load(&l->n_rec[TBL_T_UCI]), (unsigned long long)atomic_load(&l->n_drop),
                         (unsigned long long)atomic_load(&l->n_bytes), (unsigned long long)atomic_load(&l->n_wrap),
                         (unsigned long long)atomic_load(&l->n_werr), (unsigned long long)atomic_load(&l->n_miss),
                         (unsigned long long)r0, (unsigned long long)atomic_load(&l->n_r0_nack),
                         r0 ? 100.0 * (double)atomic_load(&l->n_r0_nack) / (double)r0 : 0.0, (unsigned long long)rx,
                         (unsigned long long)atomic_load(&l->n_rx_nack));
  return k < 0 ? 0 : k < n ? k : n - 1;
}
#endif
