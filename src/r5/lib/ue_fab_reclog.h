/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_reclog.h: The configuration log: a shared-memory ring of records that the R5's agent reads.
 */
/* plus a CFG record (r5c_dlcfg_t: the R5's DL configuration, filled under OAI's if_mutex) at the start and after
 * every MAC configuration apply. Input of the R5 DCI -> PDSCH-PDU library's replay and of rl_read.py.
 *
 * Threads: the producer (UE_thread: P7 / P12 / the record thread's raw table) never does file I/O: a record is copied into
 * an SPSC byte ring (RL_RING bytes) or dropped + counted when it is full; the consumer is the glue's SCHED_OTHER log thread
 * (rfsoc_fablog, every 20 ms) which writes the ring to the file. The file is a ring file of at most max_bytes: when the next
 * record does not fit it continues right after the file header (wraps counted); every record carries a sequence number and
 * an FNV-1a checksum, so the reader keeps the newest complete records (a record torn by the wrap fails its checksum).
 * Knob off (no UE_FAB_DL_RECLOG): no state, no thread change, the STATS line unchanged.
 *
 * File: rl_fhdr_t (+ nf rl_field_t: the PDU's / DCI indication's member offsets as compiled on the board = self-describing
 * for the reader), then records rl_hdr_t + payload. Little-endian (A53 / x86). */
#ifndef UE_FAB_RECLOG_H
#define UE_FAB_RECLOG_H
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RL_FMAGIC "UEFABRL1"
#define RL_VER 1u
#define RL_RMAGIC 0x31524C52u /* 'RLR1' */
enum { RL_T_DL = 1, RL_T_CFG = 2, RL_T_JOB = 3 }; /* RL_T_JOB = the A53's PDSCH job of a DL record's codeword */
/* rl_dl_t.flags */
enum { RL_F_C6 = 1, RL_F_BOARD = 2, RL_F_RAW = 4, RL_F_RAW_TRUNC = 8, RL_F_RAW_STALE = 16, RL_F_IND_TRUNC = 32, RL_F_NO_DL = 64,
       RL_F_PDU_TRUNC = 128 };
#define RL_RAW_MAXW (10 * 16 + 8) /* = the core's DCI_MAXW */
#define RL_REC_MAX 4096
#define RL_SLOTS 40 /* (frame & 1) * 20 + slot */

typedef struct {
  char magic[8];
  uint32_t ver, fhdr_bytes;   /* fhdr_bytes: this header + the field table (records start there) */
  uint32_t max_bytes;         /* the ring file's size bound */
  uint32_t sz_pdu, sz_ind, sz_csirs, off_csirs, sz_cfg; /* sizeof as compiled on the board */
  uint32_t nf;                /* rl_field_t entries following */
  int64_t t0_us;              /* CLOCK_MONOTONIC us at open */
} rl_fhdr_t;                  /* 56 B */
typedef struct {
  char name[40];              /* "pdu.<member>" / "ind.<member>" / "cw.<member>" */
  uint16_t off;
  uint8_t size, kind;         /* kind 0 unsigned, 1 signed, 2 double, 3 bytes */
} rl_field_t;                 /* 44 B */
typedef struct {
  uint32_t magic;             /* RL_RMAGIC */
  uint16_t type, len;         /* len: header + payload bytes */
  uint32_t seq, csum;         /* csum: FNV-1a over the payload */
  int64_t t_us;               /* CLOCK_MONOTONIC us when the record was made */
  uint16_t frame, slot, hfn;
  uint16_t pad;
} rl_hdr_t;                   /* 32 B */
typedef struct {
  uint32_t flags;             /* RL_F_* */
  uint32_t cfg_gen;           /* the latest CFG record's gen when this record was made (0: none yet) */
  int64_t t_raw_us;           /* the raw group's arrival (packet receive time, CLOCK_MONOTONIC us; 0: none) */
  uint16_t nw;                /* raw words that follow */
  uint8_t n_ind, n_cw;        /* DCI indication entries / codewords that follow */
  uint16_t sz_pdu;            /* PDU bytes that follow (the rel15 up to its CSI-RS list + the used entries) */
  uint16_t pad;
} rl_dl_t;                    /* 24 B; then w[nw], ind[n_ind] (sz_ind each), cw[n_cw] (rl_cw_t), pdu (sz_pdu) */
typedef struct {
  int16_t rnti_type;          /* NR_UE_DLSCH_t.rnti_type */
  uint16_t rnti;
  uint8_t active, ndi;        /* dlsch[c].active, cw_info.new_data_indicator (OAI's new-data decision) */
  int8_t act, verdict;        /* P7: UE_FAB_P8_* decision, the job's verdict (-1: P7 did not reach it) */
  uint32_t tbs;               /* dlsch[c].cw_info.TBS */
  uint8_t harq_pid, nl, qm, mcs;
} rl_cw_t;                    /* 16 B */
/* (RL_T_JOB, written right after its slot's DL record, one per codeword P7 compiled a job for): what the glue's
  ue_fab_pdsch got and produced = the R5 chain's bit-exact reference */
typedef struct {
  uint8_t cw, nw;             /* codeword; 64-bit job words valid (14, or 0 on the no-cell / bad-input paths) */
  int8_t verdict, act;        /* the job's verdict (ue_fab_pdsch: 0 send, code 2..7, 100..102), P7's decision (UE_FAB_P8_*) */
  uint8_t ctx, ndi, ndi_job;  /* ue_fab_pdsch's HARQ context (pid, 32 broadcast), OAI's new-data bit, the job's new-data bit */
  int8_t rnti_type;
  uint16_t rnti, sent;        /* sent: the job went to the board */
  uint32_t tag, tbs;          /* the job's tag (handle), TBS (bits) */
  uint32_t pad;
  uint64_t w[14];             /* 10 descriptor + 4 back words (TLAST on 13) */
} rl_job_t;                   /* 136 B */
_Static_assert(sizeof(rl_job_t) == 136, "rl_job_t layout");
_Static_assert(sizeof(rl_fhdr_t) == 56 && sizeof(rl_field_t) == 44 && sizeof(rl_hdr_t) == 32 && sizeof(rl_dl_t) == 24
                   && sizeof(rl_cw_t) == 16, "reclog layout");

static inline uint32_t rl_fnv(const void *p, size_t n, uint32_t h)
{
  const uint8_t *b = p;
  for (size_t i = 0; i < n; i++)
    h = (h ^ b[i]) * 16777619u;
  return h;
}

typedef struct {
  _Atomic uint32_t seq;        /* even = stable (seqlock; writer = the record thread) */
  uint16_t sfn, slot, nw, trunc;
  int64_t t_us;
  uint32_t w[RL_RAW_MAXW];
} rl_raw_t;

typedef struct {
  FILE *f;
  uint32_t max_bytes, fhdr_bytes;
  long pos;                    /* consumer: file write position */
  uint8_t *ring;               /* SPSC byte ring, size rsz (power of two) */
  uint32_t rsz;
  _Atomic uint64_t head, tail; /* bytes produced / consumed */
  uint32_t seq;                /* producer */
  uint32_t cfg_gen, cfg_csum;  /* producer: the last CFG record written */
  int all;                     /* UE_FAB_DL_RECLOG_ALL=1: also slots without C6 armed */
  /* counters (STATS ' reclog=') */
  _Atomic uint64_t n_rec, n_drop, n_cfg, n_bytes, n_wrap, n_raw, n_raw_miss, n_werr, n_cfg_busy;
  /* the record thread's group accumulator + the per-slot raw table */
  uint32_t acc[RL_RAW_MAXW];
  int nacc, acc_over;
  rl_raw_t raw[RL_SLOTS];
} rl_t;

/* open (path, ring file bound, SPSC ring bytes, the field table); NULL on error (the caller logs and runs without RECLOG) */
static inline rl_t *rl_open(const char *path, uint32_t max_bytes, uint32_t ring_bytes, const rl_field_t *fl, int nf,
                            uint32_t sz_pdu, uint32_t sz_ind, uint32_t sz_csirs, uint32_t off_csirs, uint32_t sz_cfg, int64_t t0)
{
  uint32_t r = 1u << 16;
  while (r < ring_bytes && r < (1u << 28))
    r <<= 1;
  rl_t *l = calloc(1, sizeof(*l));
  if (!l)
    return NULL;
  l->ring = malloc(r);
  l->f = fopen(path, "wb");
  if (!l->ring || !l->f) {
    if (l->f)
      fclose(l->f);
    free(l->ring);
    free(l);
    return NULL;
  }
  l->rsz = r;
  rl_fhdr_t h;
  memset(&h, 0, sizeof(h));
  memcpy(h.magic, RL_FMAGIC, 8);
  h.ver = RL_VER;
  h.fhdr_bytes = (uint32_t)(sizeof(h) + (size_t)nf * sizeof(rl_field_t));
  h.sz_pdu = sz_pdu, h.sz_ind = sz_ind, h.sz_csirs = sz_csirs, h.off_csirs = off_csirs, h.sz_cfg = sz_cfg;
  h.nf = (uint32_t)nf;
  h.t0_us = t0;
  if (max_bytes < h.fhdr_bytes + 4 * RL_REC_MAX)
    max_bytes = h.fhdr_bytes + 4 * RL_REC_MAX;
  h.max_bytes = max_bytes;
  l->max_bytes = max_bytes;
  l->fhdr_bytes = h.fhdr_bytes;
  if (fwrite(&h, sizeof(h), 1, l->f) != 1 || (nf && fwrite(fl, sizeof(*fl), (size_t)nf, l->f) != (size_t)nf))
    atomic_fetch_add(&l->n_werr, 1);
  fflush(l->f);
  l->pos = h.fhdr_bytes;
  return l;
}

/* producer: one record from n parts (concatenated payload); 0 = queued, -1 = dropped (ring full / too big) */
static inline int rl_put(rl_t *l, int type, int frame, int slot, int hfn, int64_t t_us, const void *const *pp, const uint32_t *pn,
                         int n)
{
  uint32_t len = sizeof(rl_hdr_t);
  for (int i = 0; i < n; i++)
    len += pn[i];
  len = (len + 3u) & ~3u;
  if (len > RL_REC_MAX) {
    atomic_fetch_add(&l->n_drop, 1);
    return -1;
  }
  const uint64_t h = atomic_load_explicit(&l->head, memory_order_relaxed);
  const uint64_t t = atomic_load_explicit(&l->tail, memory_order_acquire);
  if (h + len - t > l->rsz) {
    atomic_fetch_add(&l->n_drop, 1);
    return -1;
  }
  uint8_t rec[RL_REC_MAX];
  rl_hdr_t *r = (rl_hdr_t *)rec;
  memset(r, 0, sizeof(*r));
  uint32_t o = sizeof(*r), hs = 2166136261u;
  for (int i = 0; i < n; i++) {
    memcpy(rec + o, pp[i], pn[i]);
    o += pn[i];
  }
  memset(rec + o, 0, len - o);
  hs = rl_fnv(rec + sizeof(*r), len - sizeof(*r), hs);
  r->magic = RL_RMAGIC;
  r->type = (uint16_t)type;
  r->len = (uint16_t)len;
  r->seq = ++l->seq;
  r->csum = hs;
  r->t_us = t_us;
  r->frame = (uint16_t)frame, r->slot = (uint16_t)slot, r->hfn = (uint16_t)hfn;
  const uint32_t m = l->rsz - 1, a = (uint32_t)(h & m), k = l->rsz - a < len ? l->rsz - a : len;
  memcpy(l->ring + a, rec, k);
  memcpy(l->ring, rec + k, len - k);
  atomic_store_explicit(&l->head, h + len, memory_order_release);
  atomic_fetch_add(&l->n_rec, 1);
  return 0;
}

/* consumer (log thread): everything queued to the file; returns the records written */
static inline int rl_drain(rl_t *l)
{
  if (!l)
    return 0;
  int n = 0;
  uint64_t t = atomic_load_explicit(&l->tail, memory_order_relaxed);
  const uint64_t h = atomic_load_explicit(&l->head, memory_order_acquire);
  uint8_t rec[RL_REC_MAX];
  while (t < h) {
    const uint32_t m = l->rsz - 1, a = (uint32_t)(t & m);
    rl_hdr_t r;
    for (uint32_t i = 0; i < sizeof(r); i++)
      ((uint8_t *)&r)[i] = l->ring[(a + i) & m];
    const uint32_t len = r.len;
    if (r.magic != RL_RMAGIC || len < sizeof(r) || len > RL_REC_MAX || t + len > h) { /* cannot happen (single producer) */
      atomic_fetch_add(&l->n_werr, 1);
      t = h;
      break;
    }
    for (uint32_t i = 0; i < len; i++)
      rec[i] = l->ring[(a + i) & m];
    t += len;
    if (l->pos + (long)len > (long)l->max_bytes) { /* ring file: continue after the header */
      l->pos = l->fhdr_bytes;
      atomic_fetch_add(&l->n_wrap, 1);
      if (fseek(l->f, l->pos, SEEK_SET))
        atomic_fetch_add(&l->n_werr, 1);
    }
    if (fwrite(rec, 1, len, l->f) != len)
      atomic_fetch_add(&l->n_werr, 1);
    l->pos += len;
    atomic_fetch_add(&l->n_bytes, len);
    n++;
  }
  atomic_store_explicit(&l->tail, t, memory_order_release);
  if (n)
    fflush(l->f);
  return n;
}

static inline void rl_close(rl_t *l)
{
  if (!l)
    return;
  rl_drain(l);
  fclose(l->f);
  l->f = NULL;
}

/* the record thread (one writer): one UQ1 0x15 packet; a complete group goes into the per-slot table under its (sfn,
  slot), parse = the caller's (ue_fab_parse_dci: returns 0 and the group's sfn / slot) */
static inline void rl_raw_rx(rl_t *l, int flags, const uint8_t *p, int len, int64_t t_us,
                             int (*parse)(const uint32_t *w, int n, int *sfn, int *slot))
{
  if (len % 4)
    return;
  if (flags & 0x1)
    l->nacc = 0, l->acc_over = 0;
  for (int o = 0; o < len; o += 4) {
    if (l->nacc >= RL_RAW_MAXW) {
      l->acc_over = 1, l->nacc = 0;
      return;
    }
    l->acc[l->nacc++] = (uint32_t)p[o] | (uint32_t)p[o + 1] << 8 | (uint32_t)p[o + 2] << 16 | (uint32_t)p[o + 3] << 24;
  }
  if (l->nacc >= 8 && (l->nacc - 8) % 16 == 0 && (l->acc[l->nacc - 8] >> 24) == 0x51) {
    int sfn = -1, slot = -1;
    const int n = l->nacc;
    l->nacc = 0;
    if (parse(l->acc, n, &sfn, &slot) || sfn < 0 || slot < 0)
      return;
    rl_raw_t *e = &l->raw[(sfn & 1) * 20 + slot % 20];
    const uint32_t s0 = atomic_load_explicit(&e->seq, memory_order_relaxed);
    atomic_store_explicit(&e->seq, s0 + 1, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    e->sfn = (uint16_t)sfn, e->slot = (uint16_t)slot, e->nw = (uint16_t)n, e->trunc = (uint16_t)l->acc_over, e->t_us = t_us;
    memcpy(e->w, l->acc, (size_t)n * 4);
    atomic_store_explicit(&e->seq, s0 + 2, memory_order_release);
    atomic_fetch_add(&l->n_raw, 1);
  }
}
/* UE_thread: the raw group of (sfn, slot); returns the word count (0: none / stale / torn) */
static inline int rl_raw_get(rl_t *l, int sfn, int slot, uint32_t *w, int64_t *t_us, int *trunc)
{
  rl_raw_t *e = &l->raw[(sfn & 1) * 20 + slot % 20];
  for (int tries = 0; tries < 3; tries++) {
    const uint32_t s0 = atomic_load_explicit(&e->seq, memory_order_acquire);
    if (s0 & 1)
      continue;
    const int nw = e->nw, sf = e->sfn, sl = e->slot;
    if (sf != (sfn & 1023) || sl != slot || nw <= 0 || nw > RL_RAW_MAXW)
      return 0;
    memcpy(w, e->w, (size_t)nw * 4);
    *t_us = e->t_us;
    *trunc = e->trunc;
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&e->seq, memory_order_relaxed) == s0)
      return nw;
  }
  return 0;
}

#ifdef RL_WITH_OAI_TYPES
/* the field table of the file header (the glue's rl_init and the host test's OAI reference build the SAME table): the PDU's
   members (fapi_nr_dl_config_dlsch_pdu_rel15_t) and the DCI indication's (fapi_nr_dci_indication_pdu_t) as compiled here */
static inline int rl_fields_oai(rl_field_t *fl, int cap)
{
  int nf = 0;
#define RLF(pfx, T, mem, k) (nf < cap ? (snprintf(fl[nf].name, sizeof fl[nf].name, "%s%s", pfx, #mem), fl[nf].off = (uint16_t)offsetof(T, mem), fl[nf].size = (uint8_t)sizeof(((T *)0)->mem), fl[nf].kind = k, nf++) : 0)
  typedef fapi_nr_dl_config_dlsch_pdu_rel15_t P;
  RLF("pdu.", P, BWPSize, 0); RLF("pdu.", P, BWPStart, 0); RLF("pdu.", P, SubcarrierSpacing, 0); RLF("pdu.", P, resource_alloc, 0);
  RLF("pdu.", P, rb_bitmap, 3); RLF("pdu.", P, number_rbs, 0); RLF("pdu.", P, start_rb, 0); RLF("pdu.", P, number_symbols, 0);
  RLF("pdu.", P, start_symbol, 0); RLF("pdu.", P, refPoint, 0); RLF("pdu.", P, dlDmrsSymbPos, 0); RLF("pdu.", P, dmrsConfigType, 0);
  RLF("pdu.", P, prb_bundling_size_ind, 0); RLF("pdu.", P, rate_matching_ind, 0); RLF("pdu.", P, zp_csi_rs_trigger, 0);
  RLF("pdu.", P, n_codewords, 0);
  RLF("pdu.", P, cw_info[0].mcs, 0); RLF("pdu.", P, cw_info[0].new_data_indicator, 0); RLF("pdu.", P, cw_info[0].rv, 0);
  RLF("pdu.", P, cw_info[0].targetCodeRate, 0); RLF("pdu.", P, cw_info[0].qamModOrder, 0); RLF("pdu.", P, cw_info[0].TBS, 0);
  RLF("pdu.", P, cw_info[0].ldpcBaseGraph, 0); RLF("pdu.", P, cw_info[0].Nl, 0);
  RLF("pdu.", P, cw_info[1].mcs, 0); RLF("pdu.", P, cw_info[1].new_data_indicator, 0); RLF("pdu.", P, cw_info[1].rv, 0);
  RLF("pdu.", P, cw_info[1].targetCodeRate, 0); RLF("pdu.", P, cw_info[1].qamModOrder, 0); RLF("pdu.", P, cw_info[1].TBS, 0);
  RLF("pdu.", P, cw_info[1].ldpcBaseGraph, 0); RLF("pdu.", P, cw_info[1].Nl, 0);
  RLF("pdu.", P, harq_process_nbr, 0); RLF("pdu.", P, vrb_to_prb_mapping, 0); RLF("pdu.", P, dai, 0); RLF("pdu.", P, scaling_factor_S, 2);
  RLF("pdu.", P, pucch_resource_id, 0); RLF("pdu.", P, pdsch_to_harq_feedback_time_ind, 0); RLF("pdu.", P, n_dmrs_cdm_groups, 0);
  RLF("pdu.", P, dmrs_ports, 0); RLF("pdu.", P, n_front_load_symb, 0); RLF("pdu.", P, tci_state, 0); RLF("pdu.", P, cbgti, 0);
  RLF("pdu.", P, codeBlockGroupFlushIndicator, 0); RLF("pdu.", P, PTRSPortIndex, 0); RLF("pdu.", P, PTRSTimeDensity, 0);
  RLF("pdu.", P, PTRSFreqDensity, 0); RLF("pdu.", P, PTRSReOffset, 0); RLF("pdu.", P, nEpreRatioOfPDSCHToPTRS, 0);
  RLF("pdu.", P, mcs_table, 0); RLF("pdu.", P, tbslbrm, 0); RLF("pdu.", P, nscid, 0); RLF("pdu.", P, dlDmrsScramblingId, 0);
  RLF("pdu.", P, dlDataScramblingId, 0); RLF("pdu.", P, pduBitmap, 0); RLF("pdu.", P, k1_feedback, 0);
  RLF("pdu.", P, numCsiRsForRateMatching, 0);
  typedef fapi_nr_dci_indication_pdu_t I;
  RLF("ind.", I, rnti, 0); RLF("ind.", I, dci_format, 0); RLF("ind.", I, coreset_type, 0); RLF("ind.", I, ss_type, 1);
  RLF("ind.", I, n_CCE, 1); RLF("ind.", I, N_CCE, 1); RLF("ind.", I, cset_start, 1); RLF("ind.", I, payloadSize, 0);
  RLF("ind.", I, payloadBits, 3);
#undef RLF
  return nf;
}
#endif

static inline int rl_stats(rl_t *l, char *b, int n)
{
  if (!l || n < 8)
    return 0;
  return snprintf(b, n, " reclog=%llu/%llu/%llu raw=%llu/%llu bytes=%llu wraps=%llu werr=%llu cfg_busy=%llu",
                  (unsigned long long)atomic_load(&l->n_rec), (unsigned long long)atomic_load(&l->n_drop),
                  (unsigned long long)atomic_load(&l->n_cfg), (unsigned long long)atomic_load(&l->n_raw),
                  (unsigned long long)atomic_load(&l->n_raw_miss), (unsigned long long)atomic_load(&l->n_bytes),
                  (unsigned long long)atomic_load(&l->n_wrap), (unsigned long long)atomic_load(&l->n_werr),
                  (unsigned long long)atomic_load(&l->n_cfg_busy));
}
#endif
