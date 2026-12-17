/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab.c: The host side of the fabric: records, deadlines, watchdogs. OAI-independent core, implementation.
 */
/* record side + completion core + stage watchdog (API and rules: ue_fab.h). Plain C, no OAI library call: OAI is
 * reached only through ue_fab_ops_t, the finisher through ue_fab_fin_t. Thread model: ue_fab_rx (transport thread),
 * ue_fab_*_register (UE_thread at P7 / P9), ue_fab_poll (the one completion thread), ue_fab_dci_take (UE_thread at
 * P12); one mutex; callbacks into OAI are made by ue_fab_poll OUTSIDE the mutex, one entry at a time, in order. */
#include <stdlib.h>
#include <string.h>
#include "ue_fab.h"
#include <stdarg.h>
#include "ue_ulcrc.c" /* one translation unit (every build list that has ue_fab.c gets the comparator) */
#include "ue_fack_host.c" /* F-ACK host helpers, one translation unit as ue_ulcrc.c (no build list changes) */
#include "ue_b6d.c" /* the rx2tx split's records + UCI pass rules, one unit as ue_fack_host.c */



#define NPID 33 /* owner table: HARQ pids 0..31 + 32 = the broadcast context */
#define DONE_HIST 128
#define U8_MAXW 1200 /* 8 + 273 RB x 4 words (8 ports) = 1100 */
#define DCI_MAXW (10 * 16 + 8)

static const int st_bit[UE_FAB_NST] = {1 /* PDSCH */, 2 /* MEAS */, 4 /* UL */, 8 /* PDCCH */};
/* FAB_RST bits (ue_u9msg.h U9_L_*): PDSCH b0, PDCCH b1, MEAS b2, UL b3 */
static int fab_rst_bits(int mask) { return (mask & 1 ? 1 : 0) | (mask & 8 ? 2 : 0) | (mask & 2 ? 4 : 0) | (mask & 4 ? 8 : 0); }

typedef struct {
  ue_fab_tb_reg_t r;
  int epoch;
  int have_rec, have_oai, oai_ack;
  ue_fab_u5tb_t rec;
  uint32_t pl_hi;   /* payload bytes received (highest offset + length) */
  /* completeness = the received byte intervals cover [0, pdu_length), not pl_hi (else a lost MIDDLE payload packet would be
   * ACKed with stale bytes). Any split is allowed. */
  int npl;
  uint32_t pls[32], ple[32];
  uint8_t *pl;      /* pool slot */
  uint32_t oai_crc; /* shadow: OAI's payload checksum */
  int finishing;
  int nojob; /* registered, but the job was never sent: finished silently (no delivery, no join) */
  int64_t t_rec, t_pl, t_oai; /* record arrival, last new payload packet, OAI decode done (0 = none) */
  uint32_t fk_gen; /* the TB generation of an F-ACK TB (deliver once per generation) */
  int mx_have;          /* the measurement record of this tag (taken from the cache when finishing starts) */
  ue_fab_u5meas_t mx;
} pend_t;
/* the measurement records by handle (ue_fab_set_tbres_meas on only); direct-mapped by a hash of the handle, the full
  handle checked; a record not taken before its slot is reused is counted (mc_over) */
#define MC_N 256
typedef struct {
  uint32_t handle;
  int valid;
  ue_fab_u5meas_t m;
} mcache_t;

typedef struct {
  uint64_t n[UE_FAB_HN + 2]; /* [0] under, [1..HN] bins, [HN+1] over */
  uint64_t cnt;
  int64_t min, max;
} fhist_t;

typedef struct {
  ue_fab_meas_reg_t r;
  int epoch, have_rec, nw;
  uint64_t w[U8_MAXW];
  /* shadow: measurement comparison */
  int have_oai, finishing;   /* finishing: the completion thread works on it outside the mutex: invisible to writers */
  ue_fab_meas_oai_t oai;
  int64_t t_rec, t_oai;
  /* nojob = registered, then not sent (ue_fab_meas_unsent); abandoned = P9 gave up waiting (take entry) */
  int nojob, abandoned;
} fmeas_t;

/* resolved results of take entries (MEAS authority), until P9 takes them; Identity = (kind, frame, slot, res), epoch
  checked at take. */
#define MRES_N 32
#define MRES_KEEP_US 50000 /* a result nobody asked for within 50 ms is dropped */
typedef struct {
  int used, taken, epoch;
  ue_fab_meas_reg_t r;
  ue_fab_meas_res_t res;
} mres_t;

typedef struct {
  int used, sfn, slot;
  ue_fab_dci_slot_t d;
  int raw_ok, raw_sfn, raw_slot, nw; /* the group's raw words (kept after the take, for P12's sampled mirror compare) */
  uint32_t w[DCI_MAXW];
} dcig_t;
#define UE_FAB_DMW 8
typedef struct {
  int used, sfn, slot, inj, nw, age;
  uint32_t w[DCI_MAXW];
} dmw_t;

typedef struct { uint32_t tag; int how; int fack, ack, hack, hl; } done_t; /* how: 1 delivered from a record, 2 NACK at the deadline / imm; fack = an F-ACK TB, ack = the record's ack (-1 none),
     hack = the host's final ack
     hl = the TB's job was host-late (UE_FAB_TB_HL_US) */
/* the newest F-ACK TB per (cw, HARQ id) for the codebook's lookup (state 1 pending, 2 decided) */
typedef struct { uint32_t tag; int frame, slot, occ, state, ack, epoch; } fk_last_t;

/* one entry per UL slot (frame & 1023, slot): what the host sent (P10) and what the board said (UL_STAT). The host's
  note clears the board half first, so a status record is never matched with the job of 10.24 s earlier. */
#define ULS_N (1024 * 20)
/* the PUSCH TB of each UL slot as P10 handed it over (ULTB line of a DIFF slot). Static (BSS, 1.6 MB): locked and
  faulted by OAI's mlockall at process start, NOT in the post-resync window where a 1.6 MB calloc under
  mlockall(MCL_FUTURE) added ~5 ms to the start-up stall (the ring allows 24 ms). One ue_fab per process; a later
  ue_fab_new (tests) shares it: each entry is rewritten by P10 before its slot's symbols are compared. */
struct ultb { int32_t tbs; uint8_t pid, rv; uint64_t x; uint8_t head[64]; };
static struct ultb g_ultb[ULS_N];
typedef struct {
  int64_t t_send, t_stat;      /* host send (us, CLOCK_MONOTONIC) / UL_STAT arrival (record clock) */
  int32_t lead_us;             /* host: air - board_now at the send (us; INT32_MIN = unknown) */
  int16_t npdu, hverdict;      /* host: PDUs in the job, the glue's verdict (0 = compiled; else kept in OAI) */
  uint8_t types, sent, cover;  /* host: PDU types (1 PRACH 2 PUSCH 4 SRS 8 PUCCH), sent 0/1, cover = the late guard would keep it in OAI */
  int8_t verdict;              /* board: -1 none, 0 sent, 1 late, 2 early, 3 format, 4 duplicate */
  uint8_t n_desc, acc, rej, rej_desc, pusch, prach, logged;
  /* own = the pacer's decision (0 none, 1 fabric, 2 host, 3 fabric handed back to the host by a verdict 5); cnt = how a
    refusal (verdict 1 / 5) was counted (0 not yet, 1 covered, 2 not covered, 3 partly: handed back mid-slot); ts0
    / len = the slot on the device clock */
  uint8_t auth, own, cnt;
  int32_t len;
  int64_t ts0;
  int64_t t_tail;              /* the job's last frame left the host (us, CLOCK_MONOTONIC; 0 = not (yet) known) */
  uint8_t undec, ur;           /* a later refusal counted (once) */
} uls_t;

struct ue_fab {
  pthread_mutex_t mu;
  ue_fab_ops_t ops;
  ue_fab_fin_t fin;
  int fin_set;
  int mask, shadow, mask_req, shadow_req, req;
  int tb_hl_us; /* UE_FAB_TB_HL_US */
  int mu_pi;    /* UE_FAB_MU_PI: f->mu with priority inheritance */
  int wd_hold;  /* UE_FAB_WD_HOLD: the stage watchdog counts, never drops */
  int epoch;
  uint32_t seq;
  uint8_t owner[2][NPID];
  uint8_t c6_reset[2][NPID]; /* the next board job of this process is its first reception */
  pend_t pend[UE_FAB_MAX_PEND];
  int head, n;
  uint8_t *pool;
  fmeas_t meas[UE_FAB_MAX_MEAS];
  int mhead, mn;
  u8_fin_state_t fst;
  int im_stale;         /* the last CSI-IM entry finished without a usable record: fst is behind OAI's state */
  mres_t mres[MRES_N];
  dcig_t dci[UE_FAB_DCI_SLOTS];
  int dci_next;
  ue_fab_dci_sink_t dci_sink; /* the PDCCH comparator (shadow groups) */
  void *dci_sink_ctx;
  ue_ulcrc_cmp_t ulcrc; /* uplink comparison (UL): host CRCs vs the board's CRC records */
  uint32_t dciw[DCI_MAXW];
  int dcin;
  dmw_t dmw[UE_FAB_DMW];
  int dmw_next;
  uint32_t dm_k[UE_FAB_DMK_N];
  uint8_t carry[32];
  int have_carry;
  uint64_t u8w[U8_MAXW];
  int u8n, u8open;
  int64_t wd_t[UE_FAB_NST][UE_FAB_WD_K];
  int wd_i[UE_FAB_NST], wd_pending[UE_FAB_NST];
  done_t done[DONE_HIST];
  int done_i;
  /* Records / payload packets of an R5-owned PDSCH TB (tag bit 23 with the split on) that arrive BEFORE
    the A53 registered the TB (the R5 sends at T + ~190 us, the A53's P7 registers at T + 160..1500 us): kept here
    and handed to the entry at its registration (zero copy: the payload buffers are swapped). Without the split:
    never used. */
  struct r5e_s {
    uint32_t tag;
    int used, have_rec, npl;
    ue_fab_u5tb_t rec;
    int64_t t_first, t_rec, t_pl;
    uint32_t pl_hi, pls[32], ple[32];
    uint8_t *pl;
  } r5e[16];
  uint8_t *r5e_pool;
  uint32_t r5e_stash, r5e_pl, r5e_join, r5e_drop;
  /* the R5 SENT a slot's PDSCH job, the A53 took no TB of that slot (its own DCI copy missed P12's deadline -> OAI's
    fallback found no DCI; or OAI decodes it itself). ue_fab_r5e_void (P7): the stash of that tag is released at
    once, a later record / payload of it is dropped; counted by reason, never a TTL drop */
  struct { uint32_t tag; int64_t t; int reason, seen; } r5v[16];
  uint32_t r5v_i, r5e_void[2];
  /* CSI-RS / CSI-IM records can come AFTER their entry finished at its deadline with no record; the entry has left the
    queue, so the record matches nothing. Here: the last MEAS
     entries finished without a record, matched by the record's identity -> meas_rec_after,
    not rec_unknown */
  struct { int epoch, frame, slot, kind, res; } mgone[32];
  uint32_t mgone_i, meas_rec_after;
  u8_c16_t ls[2 * 273 * 8];
  ue_fab_cnt_t c;
  fhist_t h[UE_FAB_NH]; /* shadow timing (completion thread only) */
  FILE *shlog;
  FILE *mlog;           /* one SHM line per finished shadow MEAS occasion */
  uls_t *uls;           /* ULS_N per-slot UL entries */
  struct ultb *ultb; /* ULS_N per-slot PUSCH TB notes (static storage, see g_ultb) */
  int (*slip_fn)(int frame); /* the plugin's slip of a frame (ue_fab_set_slip_fn) */
  /* jobs the late guard keeps / would keep in OAI (cover), and the board's late verdicts with / without it */
  uint32_t ul_cover, ul_late_cov, ul_late_nocov, ul_stat_nonote;
  uint32_t ul_nodata, ul_nodata_cov, ul_nodata_nocov;
  uint32_t ul_auth_board, ul_auth_host, ul_auth_undec, ul_auth_stale, ul_nodata_part;
  uint32_t ul_undec_tail, ul_undec_intime; /* ul_auth_undec split by the job's tail (ue_fab_ul_job_tail) */
  uint32_t ul_undec_refused;
  int ul_dul_us;                          /* the board's D_ul in us (0 = 1100) */
  int ul_merge;
  int32_t own_ring[64];
  uint32_t own_ri;
  int log_oaimiss;      /* UE_FAB_ULCRC_LOG_OAIMISS */
  char (*lq)[256];      /* the log ring (lq_put / ue_fab_log_drain) */
  uint32_t lq_h, lq_t;
  uint64_t lq_drop;
  /* the last rec_unknown event, noted under f->mu, logged by ue_fab_rx after the unlock */
  int dg_kind, dg_fin; uint32_t dg_tag, dg_off;
  pthread_mutex_t lq_m;
  /* (F-ACK): mode, seen-on flag (summary), deliver-once flags, codebook lookup, sent-UCI ring, STATS deltas */
  int fack, fack_seen;
  uint32_t fk_gen_cur[2][FKH_NPID], fk_gen_dlv[2][FKH_NPID], fk_gen_n; /* deliver once per TB generation */
  fk_last_t fk_last[2][FKH_NPID];
  fkh_sent_t fk_sent[FKH_SENT_N];
  fkh_ctr_t fk_jd[FKH_JD_UCNT_WORDS + FKH_FORK_WORDS]; /* STATS words 64..71 */
  uint64_t fk_jd_sum[FKH_JD_UCNT_WORDS + FKH_FORK_WORDS];
  int b6d_build; /* the UL build-ahead B when the K1/K2 split is on (0 = off): a TB with K1 < B never joins */
  /* event-driven completion. */
  ue_fab_notify_t notify;
  void *notify_ctx;
  /* the per-TB result hook (ue_fab_set_tbres; NULL = off, the core as before) */
  ue_fab_tbres_fn tbres;
  void *tbres_ctx;
  /* measurement-record cache (ue_fab_set_tbres_meas; 0 = off: nothing stored) */
  int tbres_meas;
  mcache_t *mc;
  uint64_t mc_put, mc_hit, mc_miss, mc_over;
  int p9_fin;
  uint32_t p9f_n[2], p9f_late; /* take entries finished by P9 / by the completion thread (after D_meas, or without a record); P9 after D_meas */
};
/* a take entry that P9 (OAI's DL actor) finishes itself once its record is in; the completion thread leaves it alone until D_meas. A job
   that was not sent and an entry P9 gave up on stay with the completion thread. Mutex held. */
static int p9_owns(const ue_fab_t *f, const fmeas_t *m) { return f->p9_fin && m->r.take && !m->r.shadow && !m->nojob && !m->abandoned; }
static int head_ready_locked(const ue_fab_t *f);
/* after the mutex is released: tell the waiter (due 0 = ready now; > 0 = a new head's deadline + 1) */
static inline void notify_out(const ue_fab_t *f, int64_t due)
{
  if (f->notify) f->notify(f->notify_ctx, due);
}

/* ------------------------------------------------------------------ histograms */
static void fh_add(fhist_t *h, int64_t v)
{
  int64_t b = v - UE_FAB_HLO_US;
  int i = b < 0 ? 0 : (b >= (int64_t)UE_FAB_HN * UE_FAB_HB_US ? UE_FAB_HN + 1 : 1 + (int)(b / UE_FAB_HB_US));
  h->n[i]++;
  if (!h->cnt || v < h->min) h->min = v;
  if (!h->cnt || v > h->max) h->max = v;
  h->cnt++;
}
uint64_t ue_fab_hist_n(const ue_fab_t *f, int w) { return (w >= 0 && w < UE_FAB_NH) ? f->h[w].cnt : 0; }
int64_t ue_fab_hist_min(const ue_fab_t *f, int w) { return (w >= 0 && w < UE_FAB_NH) ? f->h[w].min : 0; }
int64_t ue_fab_hist_max(const ue_fab_t *f, int w) { return (w >= 0 && w < UE_FAB_NH) ? f->h[w].max : 0; }
int64_t ue_fab_hist_q(const ue_fab_t *f, int w, double q)
{
  if (w < 0 || w >= UE_FAB_NH || !f->h[w].cnt) return 0;
  const fhist_t *h = &f->h[w];
  uint64_t need = (uint64_t)(q * (double)h->cnt + 0.999999), acc = 0;
  if (need < 1) need = 1;
  for (int i = 0; i < UE_FAB_HN + 2; i++) {
    acc += h->n[i];
    if (acc >= need) {
      if (i == 0) return h->min;
      if (i == UE_FAB_HN + 1) return h->max;
      int64_t up = UE_FAB_HLO_US + (int64_t)i * UE_FAB_HB_US;
      return up > h->max ? h->max : up;
    }
  }
  return h->max;
}
void ue_fab_set_shlog(ue_fab_t *f, FILE *fp) { f->shlog = fp; }
void ue_fab_set_mlog(ue_fab_t *f, FILE *fp) { f->mlog = fp; }
static const char *const mf_names[UE_FAB_MF_N] = {"rsrp", "dBm", "ri", "pmi", "cqi", "noise", "nused", "l2mh", "sinr", "im"};
const char *ue_fab_mf_name(int field) { return (field >= 0 && field < UE_FAB_MF_N) ? mf_names[field] : "?"; }

/* ------------------------------------------------------------------ bit helpers */
static uint64_t bits(const uint8_t *b, int hi, int lo) /* little-endian byte array, hi - lo < 64 */
{
  uint64_t v = 0;
  for (int k = hi; k >= lo; k--) v = (v << 1) | ((b[k >> 3] >> (k & 7)) & 1);
  return v;
}
static uint64_t f64(uint64_t w, int hi, int lo) { return (w >> lo) & (hi - lo == 63 ? ~0ull : ((1ull << (hi - lo + 1)) - 1)); }

/* ------------------------------------------------------------------ parsers */
#define UE_REC_MAGIC 0x55E50100u
int ue_fab_parse_u5tb(const uint8_t b0[32], const uint8_t b1[32], ue_fab_u5tb_t *r)
{
  if (bits(b0, 1, 0) != 1) return -1;
  r->frame = bits(b0, 11, 2);
  r->slot = bits(b0, 16, 12);
  r->handle = bits(b0, 48, 17);
  r->rnti = bits(b0, 64, 49);
  r->pid = bits(b0, 69, 65);
  r->ack = 1 - (int)bits(b0, 70, 70);
  r->log2_maxh = bits(b0, 84, 79);
  r->level = bits(b0, 118, 87);
  r->pdu_length = bits(b0, 138, 119);
  r->pl_addr = bits(b0, 159, 139);
  r->stale = bits(b0, 160, 160);
  r->all_zero = bits(b0, 161, 161);
  r->reason = bits(b0, 165, 162);
  r->C = bits(b0, 172, 167);
  r->cb_fails = bits(b0, 178, 173);
  r->it_max = bits(b0, 184, 179);
  r->it_sum = bits(b0, 196, 185);
  r->t_done = bits(b0, 233, 202);
  r->ctx = bits(b0, 239, 234);
  r->front_code = bits(b0, 243, 240);
  r->pne_p1c0 = bits(b0, 249, 244);
  r->pne_p0c1 = bits(b0, 255, 250);
  r->t_out = bits(b1, 31, 0);
  r->magic = bits(b1, 63, 32);
  return r->magic == UE_REC_MAGIC ? 0 : -2;
}

int ue_fab_parse_u5meas(const uint8_t b0[32], const uint8_t b1[32], ue_fab_u5meas_t *r)
{
  (void)b1; /* the 4 per-DMRS-symbol entries: not used by the host (no OAI consumer); parse_u5meas_ent */
  if (bits(b0, 1, 0) != 3) return -1;
  r->frame = bits(b0, 11, 2);
  r->slot = bits(b0, 16, 12);
  r->handle = bits(b0, 48, 17);
  r->n_dmrs = bits(b0, 51, 49);
  r->skipped = bits(b0, 52, 52);
  r->nvar = bits(b0, 84, 53);
  r->nvar_last = bits(b0, 116, 85);
  r->t_out = bits(b0, 148, 117);
  return 0;
}

/* beat 1 = 4 little-endian 64-bit entries (ue_u5.h) */
static void parse_u5meas_ent(const uint8_t b1[32], ue_fab_u5meas_t *r)
{
  for (int q = 0; q < 4; q++) {
    uint64_t w = 0;
    for (int k = 7; k >= 0; k--) w = w << 8 | b1[8 * q + k];
    r->e_sym[q] = (uint8_t)f64(w, 3, 0), r->e_rank[q] = (uint8_t)f64(w, 5, 4);
    r->e_dvalid[q] = (uint8_t)f64(w, 6, 6), r->e_valid[q] = (uint8_t)f64(w, 7, 7);
    const int est = (int)f64(w, 20, 8), pos = (int)f64(w, 33, 21); /* int13 */
    r->e_est[q] = (int16_t)(est >= 4096 ? est - 8192 : est);
    r->e_pos[q] = (int16_t)(pos >= 4096 ? pos - 8192 : pos);
    r->e_max[q] = (uint32_t)f64(w, 63, 34);
  }
}

int ue_fab_parse_dci(const uint32_t *w, int n, ue_fab_dci_slot_t *o)
{
  memset(o, 0, sizeof(*o));
  int i = 0, nd = 0;
  while (i + 16 <= n && (w[i] >> 24) == 0xD0) {
    if (nd >= 10) return -1;
    const uint32_t *r = &w[i];
    fapi_nr_dci_indication_pdu_t *d = &o->ind.dci_list[nd];
    memset(d, 0, sizeof(*d));
    d->rnti = r[2] & 0xFFFF;
    d->n_CCE = (r[2] >> 16) & 0xFF;
    d->N_CCE = (r[2] >> 24) & 0x1F;
    d->dci_format = r[3] & 7;
    d->ss_type = (r[3] >> 3) & 7;
    d->coreset_type = (r[3] >> 6) & 15;
    d->payloadSize = (r[3] >> 10) & 0x7F;
    d->cset_start = r[4] & 0xFFFF;
    /* OAI: memcpy(dci->payloadBits, dci_estimation, (dci_length + 7) / 8) of a little-endian uint64 (dci_nr.c:522) */
    const uint64_t pay = (uint64_t)r[5] | ((uint64_t)r[6] << 32);
    const int nb = (d->payloadSize + 7) / 8;
    for (int b = 0; b < nb && b < 8; b++) d->payloadBits[b] = (pay >> (8 * b)) & 0xFF;
    nd++;
    i += 16;
  }
  if (i + 8 != n || (w[i] >> 24) != 0x51) return -2;
  const uint32_t *s = &w[i];
  o->ndci = s[0] & 15;
  if (o->ndci != nd) return -3;
  o->flags = (s[0] >> 8) & 0xFF;
  o->nss = s[1] & 15;
  o->slot = (s[1] >> 8) & 0xFF;
  o->sfn = (s[1] >> 16) & 0x3FF;
  o->decodes = s[2] & 0xFF;
  o->skipped_found = (s[2] >> 8) & 0xFF;
  o->skipped_after_hit = (s[2] >> 16) & 0xFF;
  o->rej_ss = (s[2] >> 24) & 15;
  o->log2_maxh4 = s[3];
  o->job_id = s[4];
  o->rej_reason = s[5];
  o->cut = s[6];
  o->rd_miss = s[7];
  o->ind.SFN = o->sfn;
  o->ind.slot = o->slot;
  o->ind.number_of_dcis = nd;
  return 0;
}

int ue_fab_parse_ulstat(uint64_t w0, uint64_t w1, ue_fab_ulstat_t *o)
{
  o->seq = f64(w0, 15, 0);
  o->frame = f64(w0, 25, 16);
  o->slot = f64(w0, 30, 26);
  o->verdict = f64(w0, 33, 31);
  o->n_desc = f64(w0, 37, 34);
  o->acc_mask = f64(w0, 45, 38);
  o->rej_code = f64(w0, 49, 46);
  o->rej_desc = f64(w0, 52, 50);
  o->pusch = f64(w0, 53, 53);
  o->prach = f64(w0, 54, 54);
  o->clip = f64(w0, 55, 55);
  o->clip_mask = f64(w1, 13, 0);
  o->peak_power = f64(w1, 61, 14);
  return o->verdict <= 4 ? 0 : -1; /* 4 = duplicate slot (ue_ul_job 1.1, reject 13); 7 = a CRC record (rx_u7) */
}

int ue_fab_parse_u8csi(const uint64_t *w, int n, const u8_fin_cfg_t *cfg, u8_csi_rec_in_t *r, u8_c16_t *ls)
{
  if (n < 8 || (w[0] & 0xFF) != 0xC1 || f64(w[0], 9, 8) != 1) return -1;
  if (cfg->nrx != 1) return -2; /* the record's LS block is per RB x port of one RX chain (chain: 1 RX) */
  const int P = cfg->ports, NR = cfg->nr_of_rbs, wpr = (P + 1) / 2, ls_en = f64(w[0], 42, 42);
  if (P < 1 || P > 8 || NR < 1 || NR > 273) return -3;
  memset(r, 0, sizeof(*r));
  r->rsrp_sum = w[1];
  r->meas_count = (uint32_t)w[2];
  r->gn = (int64_t)(w[2] >> 32);
  r->gsr = (int64_t)w[3];
  r->gsi = (int64_t)w[4];
  r->gsr2 = w[5];
  r->gsi2 = w[6];
  memset(ls, 0, sizeof(u8_c16_t) * NR * P);
  int rbi = 0;
  for (int rb = cfg->start_rb; rb < cfg->start_rb + NR && ls_en; rb++) {
    if (cfg->freq_density <= 1 && cfg->freq_density != (rb % 2)) continue;
    for (int q = 0; q < P; q++) {
      const int k = 8 + rbi * wpr + q / 2;
      if (k >= n) return -4;
      const uint32_t v = (q & 1) ? (uint32_t)(w[k] >> 32) : (uint32_t)w[k];
      ls[(rb - cfg->start_rb) * P + q] = (u8_c16_t){(int16_t)(v & 0xffff), (int16_t)(v >> 16)};
    }
    rbi++;
  }
  if (ls_en && (int)f64(w[0], 41, 33) != rbi) return -5; /* n_ls = RBs in the LS block */
  r->ls = ls;
  return 0;
}

int ue_fab_parse_u8im(const uint64_t *w, int n, u8_im_rec_in_t *r)
{
  if (n < 6 || (w[0] & 0xFF) != 0xC2 || f64(w[0], 9, 8) != 2) return -1;
  *r = (u8_im_rec_in_t){.sr = (int64_t)w[1], .si = (int64_t)w[2], .sr2 = w[3], .si2 = w[4], .count = (int64_t)w[5]};
  return 0;
}

void ue_fab_meas_fill(const u8_fin_out_t *o, int gNB_index, int Nid_cell, fapi_nr_l1_measurements_t *m)
{
  /* csi_rx.c:1323-1336 */
  *m = (fapi_nr_l1_measurements_t){
      .gNB_index = gNB_index,
      .meas_type = NFAPI_NR_CSI_MEAS,
      .Nid_cell = Nid_cell,
      .is_neighboring_cell = false,
      .rsrp_dBm = o->rsrp_dBm,
      .rank_indicator = o->ri,
      .i_1_1 = o->i11,
      .i_1_2 = o->i12,
      .i_1_3 = o->i13,
      .i_2 = o->i2,
      .cqi = o->cqi,
      .radiolink_monitoring = RLM_no_monitoring,
  };
}

int ue_fab_pdu_type(int rnti_type)
{
  switch (rnti_type) { /* phy_procedures_nr_ue.c nr_ue_dlsch_procedures */
    case TYPE_RA_RNTI_: return FAPI_NR_RX_PDU_TYPE_RAR;
    case TYPE_SI_RNTI_: return FAPI_NR_RX_PDU_TYPE_SIB;
    case TYPE_C_RNTI_: return FAPI_NR_RX_PDU_TYPE_DLSCH;
    case TYPE_P_RNTI_: return FAPI_NR_RX_PDU_TYPE_PCCH;
    default: return -1;
  }
}

/* ------------------------------------------------------------------ life cycle */
/* the uplink comparison lines (ULDIFF / ULSTAMP / ULSLIPW / ULSLOT / ULSTAT) go into a memory ring; ue_fab_log_drain writes them to
  the MEAS log from a non-RT thread. Full ring: the line is dropped and counted (log_drop in STATS). */
#define LQ_N 16384
#define LQ_W 256
static void lq_put(ue_fab_t *f, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void lq_put_rt(ue_fab_t *f, const char *line); /* trylock only (the plugin's RT pacer), below */
static void lq_put(ue_fab_t *f, const char *fmt, ...)
{
  if (!f->lq) return;
  pthread_mutex_lock(&f->lq_m);
  if (f->lq_t - f->lq_h >= LQ_N) {
    f->lq_drop++;
    pthread_mutex_unlock(&f->lq_m);
    return;
  }
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(f->lq[f->lq_t % LQ_N], LQ_W, fmt, ap);
  va_end(ap);
  f->lq_t++;
  pthread_mutex_unlock(&f->lq_m);
}
static void lq_put_rt(ue_fab_t *f, const char *line)
{
  if (!f->lq) return;
  if (pthread_mutex_trylock(&f->lq_m)) {
    __atomic_fetch_add(&f->lq_drop, 1, __ATOMIC_RELAXED);
    return;
  }
  if (f->lq_t - f->lq_h >= LQ_N)
    f->lq_drop++;
  else {
    const size_t L = strnlen(line, LQ_W - 1);
    memcpy(f->lq[f->lq_t % LQ_N], line, L);
    f->lq[f->lq_t % LQ_N][L] = 0;
    f->lq_t++;
  }
  pthread_mutex_unlock(&f->lq_m);
}
int ue_fab_log_drain(ue_fab_t *f)
{
  if (!f || !f->lq || !f->mlog) return 0;
  static __thread char (*buf)[LQ_W];
  if (!buf && !(buf = malloc(sizeof(*buf) * 512))) return 0;
  int tot = 0;
  for (;;) {
    pthread_mutex_lock(&f->lq_m);
    int k = 0;
    while (k < 512 && f->lq_h != f->lq_t) memcpy(buf[k++], f->lq[f->lq_h++ % LQ_N], LQ_W);
    pthread_mutex_unlock(&f->lq_m);
    for (int i = 0; i < k; i++) { /* a line cut at LQ_W still ends with its own newline */
      const size_t L = strnlen(buf[i], LQ_W);
      fwrite(buf[i], 1, L, f->mlog);
      if (!L || buf[i][L - 1] != '\n') fputc('\n', f->mlog);
    }
    tot += k;
    if (k < 512) break;
  }
  return tot;
}

/* the slot's host / board facts as text (ULSLOT lines, ULSTAT lines) */
static int uls_text(const uls_t *u, char *o, int n)
{
  return snprintf(o, (size_t)n, "host sent %d npdu %d types 0x%x hverdict %d lead_us %d cover %d | board verdict %d n_desc %d acc 0x%02x rej %d/%d pusch %d prach %d stat_minus_send_us %lld auth %d own %d tail_minus_send_us %lld",
                  u->sent, u->npdu, u->types, u->hverdict, u->lead_us, u->cover, u->verdict, u->n_desc, u->acc, u->rej, u->rej_desc,
                  u->pusch, u->prach, (long long)(u->t_stat && u->t_send ? u->t_stat - u->t_send : 0), u->auth, __atomic_load_n(&u->own, __ATOMIC_RELAXED),
                  (long long)(u->t_send && __atomic_load_n(&u->t_tail, __ATOMIC_ACQUIRE) > 0 ? __atomic_load_n(&u->t_tail, __ATOMIC_ACQUIRE) - u->t_send : 0));
}
static int uls_verdict(void *ctx, int frame, int slot)
{
  ue_fab_t *f = ctx;
  if (!f->uls || frame < 0 || frame > 1023 || slot < 0 || slot > 19) return -1;
  return f->uls[frame * 20 + slot].verdict;
}
static int uls_slip(void *ctx, int frame)
{
  ue_fab_t *f = ctx;
  return f->slip_fn ? f->slip_fn(frame & 1023) : 0;
}
/* one ULDIFF line per symbol / PRACH that is not "equal" (into the MEAS log when set) */
static void ulcrc_diff(void *ctx, const ue_ulcrc_ent_t *h, const ue_ulcrc_ent_t *b, int cls)
{
  ue_fab_t *f = ctx;
  static const char *cn[9] = {"equal", "DIFF", "board_missing", "oai_missing", "stamp", "board_late", "stamp_slip", "slipw",
                              "board_nodata"};
  if (!f->mlog) return;
  /* oai_missing (the board's ZERO records of symbols OAI does not send: named, harmless) is counted, not logged by
    default: 2.4 M lines / 330 MB per 12 min were written under the comparator mutex, which the plugin's TX writer thread
    takes with its TX queue lock held (UE_FAB_ULCRC_LOG_OAIMISS=1 logs them again) */
  if (cls == UE_ULCRC_OAI_MISSING && !f->log_oaimiss) return;
  const ue_ulcrc_ent_t *e = h ? h : b;
  if (cls == UE_ULCRC_SLIPW && h && b) { /* d per slip-window slot with the host's lead (job arrival vs the frame start) */
    const uls_t *u = f->uls ? &f->uls[(h->frame & 1023) * 20 + h->slot % 20] : NULL;
    lq_put(f, "ULSLIPW frame %d slot %d d %d slip %d lead_us %d\n", h->frame, h->slot, (int32_t)(b->stamp - h->stamp),
            f->slip_fn ? f->slip_fn(h->frame & 1023) : 0, u ? u->lead_us : 0);
    return;
  }
  if ((cls == UE_ULCRC_STAMP || cls == UE_ULCRC_STAMP_SLIP) && h && b) { /* equal symbol, different stamp (board - host) */
    /* the slip OAI applied at the start of this frame and whether the difference is that slip (win 1) */
    lq_put(f, "ULSTAMP kind %d frame %d slot %d sym %d d %d host_stamp %u board_stamp %u slip %d win %d\n", h->kind, h->frame,
            h->slot, h->sym, (int32_t)(b->stamp - h->stamp), h->stamp, b->stamp, f->slip_fn && h->frame >= 0 ? f->slip_fn(h->frame & 1023) : 0,
            cls == UE_ULCRC_STAMP_SLIP);
    return;
  }
  lq_put(f, "ULDIFF %s kind %d frame %d slot %d sym %d host_crc %08x board_crc %08x host_stamp %u board_stamp %u n_re %d/%d\n",
          cls >= 0 && cls < 9 ? cn[cls] : "?", e->kind, h ? h->frame : -1, e->slot, e->sym, h ? h->crc : 0, b ? b->crc : 0,
          h ? h->stamp : 0, b ? b->stamp : 0, h ? h->n_re : -1, b ? b->n_re : -1);
  /* once per slot, what the host sent and what the board said about it (named cause of every non-equal slot) */
  if (h && h->kind == 0 && h->frame >= 0 && f->uls) {
    uls_t *u = &f->uls[(h->frame & 1023) * 20 + h->slot % 20];
    if (!(u->logged & (1u << (cls & 7)))) {
      u->logged |= (uint8_t)(1u << (cls & 7));
      char t[320];
      uls_text(u, t, sizeof t);
      lq_put(f, "ULSLOT %s frame %d slot %d stamp %u %s\n", cls >= 0 && cls < 9 ? cn[cls] : "?", h->frame, h->slot, h->stamp, t);
      if (cls == UE_ULCRC_DIFFER && f->ultb) { /* the TB P10 handed over for this slot */
        const struct ultb *q = &f->ultb[(h->frame & 1023) * 20 + h->slot % 20];
        char hx[129];
        const int nh = q->tbs < 64 ? (q->tbs > 0 ? q->tbs : 0) : 64;
        for (int i = 0; i < nh; i++) snprintf(hx + 2 * i, 3, "%02x", q->head[i]);
        hx[2 * nh] = 0;
        lq_put(f, "ULTB frame %d slot %d tbs %d pid %d rv %d xor %016llx head %s\n", h->frame, h->slot, q->tbs, q->pid, q->rv,
               (unsigned long long)q->x, nh ? hx : "-");
      }
    }
  }
}
/* the glue's per-slot notes. ue_fab_ul_job_note BEFORE the job is sent (clears the board half), ue_fab_ul_job_sent
  after */
void ue_fab_ul_job_note(ue_fab_t *f, int frame, int slot, int64_t t_send_us, int lead_us, int npdu, int types, int hverdict, int cover)
{
  if (!f || !f->uls || frame < 0 || slot < 0 || slot > 19) return;
  uls_t *u = &f->uls[(frame & 1023) * 20 + slot];
  *u = (uls_t){.t_send = t_send_us, .lead_us = lead_us, .npdu = (int16_t)npdu, .types = (uint8_t)types, .hverdict = (int16_t)hverdict,
               .cover = (uint8_t)cover, .verdict = -1};
  if (cover) f->ul_cover++;
  __atomic_thread_fence(__ATOMIC_RELEASE);
}
void ue_fab_ul_job_tb(ue_fab_t *f, int frame, int slot, const uint8_t *tb, int tbs, int pid, int rv)
{
  if (!f || !f->ultb || frame < 0 || slot < 0 || slot > 19) return;
  struct ultb *q = &f->ultb[(frame & 1023) * 20 + slot];
  q->tbs = tb ? tbs : 0;
  q->pid = (uint8_t)pid;
  q->rv = (uint8_t)rv;
  q->x = 0;
  memset(q->head, 0, sizeof q->head);
  if (!tb || tbs <= 0) return;
  memcpy(q->head, tb, tbs < 64 ? (size_t)tbs : 64);
  uint64_t x = 0, w;
  int i = 0;
  for (; i + 8 <= tbs; i += 8) { memcpy(&w, tb + i, 8); x ^= w; }
  for (int k = 0; i < tbs; i++, k++) x ^= (uint64_t)tb[i] << (8 * k);
  q->x = x;
}
void ue_fab_ul_job_sent(ue_fab_t *f, int frame, int slot, int sent)
{
  if (!f || !f->uls || frame < 0 || slot < 0 || slot > 19) return;
  f->uls[(frame & 1023) * 20 + slot].sent = (uint8_t)!!sent;
}
/* (ue_fab.h): the plugin's UL sender thread (or the P10 caller for a one-frame job) */
void ue_fab_ul_job_tail(ue_fab_t *f, int frame, int slot, int64_t t_us)
{
  if (!f || !f->uls || frame < 0 || slot < 0 || slot > 19) return;
  __atomic_store_n(&f->uls[(frame & 1023) * 20 + slot].t_tail, t_us > 0 ? t_us : 1, __ATOMIC_RELEASE);
}
void ue_fab_set_ul_dul_us(ue_fab_t *f, int dul_us)
{
  if (f) __atomic_store_n(&f->ul_dul_us, dul_us, __ATOMIC_RELAXED);
}
/* the job's last frame left >= D_ul before the slot's air time (air = the P10 send + its lead): the board could take it */
static int ul_tail_intime(const ue_fab_t *f, const uls_t *u)
{
  const int64_t tt = __atomic_load_n(&u->t_tail, __ATOMIC_ACQUIRE);
  const int dul = __atomic_load_n(&f->ul_dul_us, __ATOMIC_RELAXED);
  if (tt <= 0 || u->lead_us == INT32_MIN || !u->t_send) return 0;
  return u->t_send + u->lead_us - tt >= (dul > 0 ? dul : 1100);
}
/* Counted once, by whichever side (pacer / record thread) sees both facts: each writes its fact (seq_cst), then reads
  the other's; ur = counted. */
static void undec_ref(ue_fab_t *f, uls_t *u)
{
  uint8_t z = 0;
  if (__atomic_compare_exchange_n(&u->ur, &z, (uint8_t)1, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST))
    __atomic_fetch_add(&f->ul_undec_refused, 1, __ATOMIC_RELAXED);
}
/* UE_FAB_UL_COVER 1 - who sends a UL slot (ue_fab.h). Lock-free: the pacer calls it with the plugin's TX queue lock
  held, the record thread stores verdicts under f->mu; per slot the two meet through seq_cst atomics on own /
  verdict (each side writes its fact, then reads the other's; at least one sees both) and cnt (exactly one side
  counts). */
void ue_fab_ul_job_auth(ue_fab_t *f, int frame, int slot, int auth, int64_t ts0, int len)
{
  if (!f || !f->uls || frame < 0 || slot < 0 || slot > 19) return;
  const int i = (frame & 1023) * 20 + slot;
  uls_t *u = &f->uls[i];
  u->ts0 = ts0;
  u->len = len;
  __atomic_store_n(&u->auth, (uint8_t)!!auth, __ATOMIC_RELEASE);
  if (auth) __atomic_store_n(&f->own_ring[__atomic_fetch_add(&f->own_ri, 1, __ATOMIC_RELAXED) & 63], i + 1, __ATOMIC_RELEASE);
}
static const char *own_why(const uls_t *u, int v)
{
  if (v == 1) return "late";
  if (v == 5) return "nodata";
  if (v == 2) return "early";
  if (v == 3) return "format";
  if (v == 4) return "dup";
  if (u->hverdict == 104) return "guard";
  if (u->hverdict == 103) return "table";
  if (u->hverdict == 105) return "prach_host";
  if (u->hverdict == -1 || u->npdu == 0) return "nojob";
  if (u->hverdict) return "rej";
  if (!u->auth) return "noauth";
  if (!u->sent) return "notsent";
  return "undecided";
}
static void own_line(ue_fab_t *f, const uls_t *u, int frame, int slot, const char *what, const char *why, int64_t now)
{
  if (!f->mlog) return;
  char t[320], l[512];
  uls_text(u, t, sizeof t);
  snprintf(l, sizeof l, "ULAUTH %s frame %d slot %d why %s dec_minus_send_us %lld %s\n", what, frame, slot, why,
           (long long)(u->t_send ? now - u->t_send : 0), t);
  lq_put_rt(f, l);
}
/* a refusal of a slot in authority: counted once, by whichever side sees both facts */
static void ref_count(ue_fab_t *f, int v, int cls)
{
  uint32_t *c = v == 1 ? (cls == 1 ? &f->ul_late_cov : &f->ul_late_nocov) : cls == 1 ? &f->ul_nodata_cov : cls == 2 ? &f->ul_nodata_nocov : &f->ul_nodata_part;
  __atomic_fetch_add(c, 1, __ATOMIC_RELAXED);
}
static void auth_refusal(ue_fab_t *f, uls_t *u, int frame, int slot, int v)
{
  if (__atomic_load_n(&u->undec, __ATOMIC_SEQ_CST))
    undec_ref(f, u);
  const uint8_t o = __atomic_load_n(&u->own, __ATOMIC_SEQ_CST);
  uint8_t z = 0;
  if (o == 2 || o == 3) { /* the host sends (or took the rest of the slot back) */
    if (__atomic_compare_exchange_n(&u->cnt, &z, (uint8_t)(o == 2 ? 1 : 3), 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) ref_count(f, v, o == 2 ? 1 : 3);
  } else if (o == 1) { /* the fabric owned it when the pacer decided: not covered, unless the pacer hands it back (verdict 5) */
    if (__atomic_compare_exchange_n(&u->cnt, &z, (uint8_t)2, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
      ref_count(f, v, 2);
      if (f->mlog) {
        char t[320];
        uls_text(u, t, sizeof t);
        lq_put(f, "ULAUTH nocov frame %d slot %d why %s (the pacer had given the slot to the fabric) %s\n", frame, slot, v == 1 ? "late" : "nodata", t);
      }
    }
  } /* o == 0: the pacer counts it at its decision */
}
int ue_fab_ul_owned(ue_fab_t *f, int frame, int slot, int64_t now_us)
{
  if (!f || !f->uls || !__atomic_load_n(&f->ul_merge, __ATOMIC_ACQUIRE)) return -1;
  if (frame < 0 || slot < 0 || slot > 19) return 0;
  uls_t *u = &f->uls[(frame & 1023) * 20 + slot];
  if (!u->t_send || now_us - u->t_send > 20000 || now_us < u->t_send) { /* no fresh P10 note: the host's slot */
    uint8_t z = 0, o1 = 1;
    if (__atomic_compare_exchange_n(&u->own, &z, (uint8_t)2, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST) ||
        __atomic_compare_exchange_n(&u->own, &o1, (uint8_t)2, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
      __atomic_fetch_add(&f->ul_auth_stale, 1, __ATOMIC_RELAXED);
      __atomic_fetch_add(&f->ul_auth_host, 1, __ATOMIC_RELAXED);
      own_line(f, u, frame, slot, "host", "stale", now_us); /* every host slot has its line */
    }
    return 0;
  }
  uint8_t o = __atomic_load_n(&u->own, __ATOMIC_SEQ_CST);
  if (o == 1) { /* the fabric's: hand the rest back if it refused the slot after all */
    if (__atomic_load_n(&u->verdict, __ATOMIC_SEQ_CST) != 5) return 1;
    uint8_t one = 1;
    if (__atomic_compare_exchange_n(&u->own, &one, (uint8_t)3, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
      const uint8_t old = __atomic_exchange_n(&u->cnt, (uint8_t)3, __ATOMIC_SEQ_CST);
      if (old == 2) __atomic_fetch_sub(&f->ul_nodata_nocov, 1, __ATOMIC_RELAXED);
      if (old != 3) ref_count(f, 5, 3);
      own_line(f, u, frame, slot, "part", "nodata", now_us);
    }
    return 0;
  }
  if (o) return 0; /* the host's for good */
  const int8_t v0 = __atomic_load_n(&u->verdict, __ATOMIC_SEQ_CST);
  const uint8_t want = __atomic_load_n(&u->auth, __ATOMIC_ACQUIRE) && u->sent && v0 == 0 ? 1 : 2;
  uint8_t z = 0;
  if (!__atomic_compare_exchange_n(&u->own, &z, want, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return z == 1 ? 1 : 0; /* raced */
  const int8_t v = __atomic_load_n(&u->verdict, __ATOMIC_SEQ_CST); /* after own is public: a refusal stored meanwhile is seen here or by auth_refusal */
  if (want == 1) {
    if (v == 5) { /* refused between the two loads, nothing dropped yet: the host's, fully covered */
      uint8_t one = 1;
      if (__atomic_compare_exchange_n(&u->own, &one, (uint8_t)2, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
        const uint8_t old = __atomic_exchange_n(&u->cnt, (uint8_t)1, __ATOMIC_SEQ_CST);
        if (old == 2) __atomic_fetch_sub(&f->ul_nodata_nocov, 1, __ATOMIC_RELAXED);
        if (old != 1) ref_count(f, 5, 1);
        __atomic_fetch_add(&f->ul_auth_host, 1, __ATOMIC_RELAXED);
        own_line(f, u, frame, slot, "host", "nodata", now_us);
      }
      return 0;
    }
    __atomic_fetch_add(&f->ul_auth_board, 1, __ATOMIC_RELAXED);
    return 1;
  }
  __atomic_fetch_add(&f->ul_auth_host, 1, __ATOMIC_RELAXED);
  const char *why = own_why(u, v);
  if (v < 0 && u->auth && u->sent) { /* no verdict at the decision point -> the host sends (the rule, notes 23) */
    __atomic_fetch_add(&f->ul_auth_undec, 1, __ATOMIC_RELAXED);
    if (ul_tail_intime(f, u)) { /* the board had the whole job in time: a record-path / board stall - two copies possible */
      __atomic_fetch_add(&f->ul_undec_intime, 1, __ATOMIC_RELAXED);
      why = "undec_intime";
    } else { /* the job's tail was late (or not sent yet): the board refuses the slot, the host's is the only copy */
      __atomic_fetch_add(&f->ul_undec_tail, 1, __ATOMIC_RELAXED);
      why = "undec_tail";
    }
    __atomic_store_n(&u->undec, (uint8_t)1, __ATOMIC_SEQ_CST);
    const int8_t v2 = __atomic_load_n(&u->verdict, __ATOMIC_SEQ_CST);
    if (v2 == 1 || v2 == 5)
      undec_ref(f, u);
  }
  if (v == 1 || v == 5) {
    z = 0;
    if (__atomic_compare_exchange_n(&u->cnt, &z, (uint8_t)1, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) ref_count(f, v, 1);
  }
  own_line(f, u, frame, slot, "host", why, now_us);
  return 0;
}
int ue_fab_ul_hold_us(long h_lead_samples, double fs_hz)
{
  if (h_lead_samples <= 0 || fs_hz <= 0) return -1;
  return (int)(h_lead_samples * 1e6 / fs_hz + 0.5);
}
int ue_fab_ul_lead_ok(int hold_us, int tx_lead_us)
{
  return hold_us > 0 && tx_lead_us > 0 && hold_us - tx_lead_us <= 1 && tx_lead_us - hold_us <= 1;
}
void ue_fab_set_ul_merge(ue_fab_t *f, int on)
{
  if (f) __atomic_store_n(&f->ul_merge, !!on, __ATOMIC_RELEASE);
}
int ue_fab_ul_owned_ts(ue_fab_t *f, int64_t ts_dev, int64_t now_us)
{
  if (!f || !f->uls || !__atomic_load_n(&f->ul_merge, __ATOMIC_ACQUIRE)) return -1;
  for (int k = 0; k < 64; k++) {
    const int32_t i = __atomic_load_n(&f->own_ring[k], __ATOMIC_ACQUIRE) - 1;
    if (i < 0) continue;
    const uls_t *u = &f->uls[i];
    if (u->len > 0 && ts_dev >= u->ts0 && ts_dev < u->ts0 + u->len) return ue_fab_ul_owned(f, i / 20, i % 20, now_us);
  }
  return 0; /* no slot handed to the fabric covers this time: the host's */
}
void ue_fab_set_slip_fn(ue_fab_t *f, int (*fn)(int frame))
{
  if (f) f->slip_fn = fn;
}
int ue_fab_mu_pi(ue_fab_t *f)
{
#if defined(__GLIBC__) && defined(PTHREAD_MUTEX_PRIO_INHERIT_NP)
  return f && (f->mu.__data.__kind & PTHREAD_MUTEX_PRIO_INHERIT_NP) ? 1 : 0;
#else
  return f && f->mu_pi ? 1 : 0;
#endif
}
ue_fab_t *ue_fab_new(const ue_fab_ops_t *ops, int mask, int shadow)
{
  ue_fab_t *f = calloc(1, sizeof(*f));
  if (!f) return NULL;
  f->pool = calloc(UE_FAB_MAX_PEND, UE_FAB_TB_MAXB);
  if (!f->pool) { free(f); return NULL; }
  { /* UE_FAB_MU_PI=1 = f->mu with priority inheritance. The completion thread (FIFO 40, on UE_thread's CPU) takes it in
       every poll. Without inheritance a completion thread preempted inside f->mu by UE_thread (FIFO 97, 1.3-3.5 ms
       slot iterations under DL load) blocks the ring thread for that long: records reach the glue ms late -> PDSCH
       watchdog. With it, the holder runs at the waiter's priority until it unlocks. */
    const char *x = getenv("UE_FAB_MU_PI");
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    f->mu_pi = x && atoi(x) > 0 && !pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&f->mu, f->mu_pi ? &ma : NULL);
    pthread_mutexattr_destroy(&ma);
  }
  f->ops = *ops;
  f->mask = f->mask_req = mask;
  f->shadow = f->shadow_req = shadow;
  for (int i = 0; i < UE_FAB_MAX_PEND; i++) f->pend[i].pl = f->pool + (size_t)i * UE_FAB_TB_MAXB;
  f->r5e_pool = calloc(16, UE_FAB_TB_MAXB); /* 16 x 36.9 kB (NULL: the stash is off, records stay rec_unknown) */
  for (int i = 0; i < 16 && f->r5e_pool; i++) f->r5e[i].pl = f->r5e_pool + (size_t)i * UE_FAB_TB_MAXB;
  ue_ulcrc_init(&f->ulcrc, 61440); /* AGE 2 frames at 122.88 MS/s (4 at 61.44) */
  f->ulcrc.on_diff = ulcrc_diff;
  f->ulcrc.ctx = f;
  f->uls = calloc(ULS_N, sizeof(uls_t));
  f->ultb = g_ultb; /* static, see g_ultb */
  f->lq = calloc(LQ_N, LQ_W);            /* 4 MB log ring */
  pthread_mutex_init(&f->lq_m, NULL);
  if (f->uls)
    for (int i = 0; i < ULS_N; i++) f->uls[i].verdict = -1;
  f->ulcrc.slot_verdict = uls_verdict;
  f->ulcrc.slip_at = uls_slip;
  { const char *x = getenv("UE_FAB_RX2TX"); if (x && atoi(x) > 0) f->ulcrc.rx2tx = atoi(x); }
  { const char *x = getenv("UE_FAB_ULCRC_LOG_OAIMISS"); f->log_oaimiss = x && atoi(x) > 0; }
  { const char *x = getenv("UE_FAB_TB_HL_US"); f->tb_hl_us = x && atoi(x) > 0 ? atoi(x) : 0; }
  { const char *x = getenv("UE_FAB_WD_HOLD"); f->wd_hold = x && atoi(x) > 0 ? 1 : 0; }
  return f;
}
static int ulcrc_on(const ue_fab_t *f)
{
  const int sh = (f->shadow & st_bit[UE_FAB_ST_UL]) && !(f->mask & st_bit[UE_FAB_ST_UL]);
  return sh || ((f->mask & st_bit[UE_FAB_ST_UL]) && __atomic_load_n(&f->ul_merge, __ATOMIC_ACQUIRE));
}
void ue_fab_ul_host_crc(ue_fab_t *f, int kind, int frame, int slot, int sym, uint32_t stamp, int n_re, uint32_t crc, int zero, int64_t now_us)
{
  if (!f || !ulcrc_on(f)) return;
  ue_ulcrc_host(&f->ulcrc, kind, frame, slot, sym, stamp, n_re, crc, zero, now_us);
}
ue_ulcrc_cmp_t *ue_fab_ulcrc(ue_fab_t *f) { return &f->ulcrc; }
int ue_fab_ul_src_want(int ul_auth, int ul_shadow, int src_max)
{
  if (ul_auth) return src_max >= 3 ? 3 : 1;
  if (ul_shadow) return src_max >= 2 ? 2 : 0;
  return 0;
}
void ue_fab_free(ue_fab_t *f)
{
  if (!f) return;
  pthread_mutex_destroy(&f->mu);
  free(f->pool);
  free(f->r5e_pool);
  free(f->uls);
  free(f->lq);
  free(f->mc);
  free(f);
}
void ue_fab_set_fin(ue_fab_t *f, const ue_fab_fin_t *fin)
{
  f->fin = *fin;
  f->fin_set = fin->fin_csi && fin->fin_im;
}
int ue_fab_mask(const ue_fab_t *f) { return f->mask; }
int ue_fab_shadow(const ue_fab_t *f) { return f->shadow; }
int ue_fab_epoch(const ue_fab_t *f) { return f->epoch; }
const ue_fab_cnt_t *ue_fab_counters(const ue_fab_t *f) { return &f->c; }
void ue_fab_set_masks(ue_fab_t *f, int mask, int shadow)
{
  pthread_mutex_lock(&f->mu);
  f->mask_req = mask;
  f->shadow_req = shadow;
  f->req = 1;
  pthread_mutex_unlock(&f->mu);
}
int ue_fab_tag_split; /* (UE_FAB_R5S2): the A53's tags keep bit 23 = 0 (bit 23 = 1: the R5's deterministic tags); 0 = as before */
uint32_t ue_fab_next_tag(ue_fab_t *f)
{
  pthread_mutex_lock(&f->mu);
  const uint32_t m = ue_fab_tag_split ? 0x7FFFFFu : 0xFFFFFFu;
  f->seq = (f->seq + 1) & m;
  /* ue_fack 0.6 keeps each TB's result at tag[7:0] (256 entries, full tag compared at bind). The R5's PDSCH tags have
    EVEN low bytes ((a20 * 2) & 255); with the split every A53 tag gets an ODD low byte, so an A53 TB and an R5 TB
    never share an F-ACK entry (the A53's own reuse distance halves: 128 tags ~ 30 slots > the K1 window) */
  if (ue_fab_tag_split && !(f->seq & 1u)) f->seq = (f->seq + 1) & m;
  if (!f->seq) f->seq = 1;
  const uint32_t t = ((uint32_t)(f->epoch & 0xFF) << UE_FAB_TAG_EPOCH_SHIFT) | f->seq;
  pthread_mutex_unlock(&f->mu);
  return t;
}

/* ------------------------------------------------------------------ watchdog */
static void wd_event(ue_fab_t *f, int st, int cause, int64_t now)
{
  f->c.wd_events[st]++;
  int64_t *t = f->wd_t[st];
  t[f->wd_i[st] % UE_FAB_WD_K] = now;
  f->wd_i[st]++;
  if (f->wd_i[st] >= UE_FAB_WD_K) {
    /* the K-th last event (the oldest in the ring) within the window -> K events in 1 s */
    const int64_t oldest = t[f->wd_i[st] % UE_FAB_WD_K];
    if (now - oldest <= UE_FAB_WD_WIN_US && (f->mask & st_bit[st]) && !f->wd_pending[st]) {
      if (f->wd_hold) { /* count-only - one held episode, a fresh window of K events for the next one */
        f->c.wd_hold_ep[st]++;
        f->wd_i[st] = 0;
        return;
      }
      f->wd_pending[st] = cause;
    }
  }
}
int ue_fab_wd_hold(const ue_fab_t *f) { return f && f->wd_hold ? 1 : 0; }
/* the TB's PDSCH job left the host after D_job (ue_fab.h UE_FAB_TB_HL_US): its late / missing record is the host's
  lateness, not the PDSCH stage's (no watchdog event; counted at the deadline NACK as tb_late_hostjob) */
static int tb_hostjob_late(const ue_fab_t *f, const ue_fab_tb_reg_t *r)
{
  return f->tb_hl_us > 0 && r->t_job_us > 0 && r->t_job_us > r->deadline_us - f->tb_hl_us;
}

void ue_fab_slot_boundary(ue_fab_t *f, int frame, int slot, int64_t now_us)
{
  (void)now_us;
  pthread_mutex_lock(&f->mu);
  if (f->req) {
    f->mask = f->mask_req;
    f->shadow = f->shadow_req;
    f->req = 0;
  }
  for (int st = 0; st < UE_FAB_NST; st++)
    if (f->wd_pending[st]) {
      if (f->mask & st_bit[st]) {
        f->mask &= ~st_bit[st];
        f->shadow |= st_bit[st];
        f->c.auto_off[st]++;
        f->c.auto_off_cause[st] = f->wd_pending[st];
      }
      f->wd_pending[st] = 0;
      f->wd_i[st] = 0;
    }
  /* a mirror slot whose ring-A copy never came within 64 slots: forgotten (counted) */
  for (int i = 0; i < UE_FAB_DMW; i++)
    if (f->dmw[i].used && ++f->dmw[i].age > 64) {
      f->dmw[i].used = 0;
      f->dm_k[UE_FAB_DMK_NOLATE]++;
    }
  /* DCI groups of slots P12 never took (it gave up, or the group came after): late */
  for (int i = 0; i < UE_FAB_DCI_SLOTS; i++) {
    dcig_t *g = &f->dci[i];
    if (!g->used) continue;
    const int age = ((frame - g->sfn) & 1023) * 20 + slot - g->slot; /* slots_per_frame 20 (mu 1) */
    if (age > 2) {
      g->used = 0;
      f->c.dci_late++;
    }
  }
  pthread_mutex_unlock(&f->mu);
}

/* ------------------------------------------------------------------ owner rule */
int ue_fab_tb_owner(const ue_fab_t *f, int cw, int pid) { return (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) ? 0 : f->owner[cw][pid]; }

int ue_fab_pdsch_decide(ue_fab_t *f, int cw, int pid, int ndi, int job_ok)
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) return UE_FAB_P8_OAI;
  pthread_mutex_lock(&f->mu);
  const int on = f->mask & 1;
  uint8_t *o = &f->owner[cw][pid];
  int act;
  if (ndi) { /* round 0: the owner for all rounds of this TB */
    if (on && job_ok) {
      *o = UE_FAB_OWN_BOARD;
      act = UE_FAB_P8_BOARD;
      f->c.tb_board++;
    } else {
      if (on) f->c.tb_fallback++; /* round 0's job refused or not sent: software owns the TB */
      *o = UE_FAB_OWN_SW;
      act = UE_FAB_P8_OAI;
      f->c.tb_sw++;
    }
  } else if (*o == UE_FAB_OWN_BOARD) {
    /* board-owned TB: stays with the board until the NDI toggles; OAI holds no soft bits for it */
    act = (on && job_ok) ? UE_FAB_P8_BOARD : UE_FAB_P8_NACK;
  } else {
    if (*o == UE_FAB_OWN_NONE) *o = UE_FAB_OWN_SW; /* unknown history (start, resync): OAI */
    act = UE_FAB_P8_OAI;
  }
  pthread_mutex_unlock(&f->mu);
  return act;
}

void ue_fab_peek_masks(ue_fab_t *f, int *mask, int *shadow)
{
  pthread_mutex_lock(&f->mu);
  int m = f->req ? f->mask_req : f->mask, s = f->req ? f->shadow_req : f->shadow;
  for (int st = 0; st < UE_FAB_NST; st++)
    if (f->wd_pending[st] && (m & st_bit[st])) {
      m &= ~st_bit[st];
      s |= st_bit[st];
    }
  pthread_mutex_unlock(&f->mu);
  if (mask) *mask = m;
  if (shadow) *shadow = s;
}

int ue_fab_pdsch_decide_c6(ue_fab_t *f, int cw, int pid, int ndi, int job_ok, int nore, int *ndi_job)
{
  *ndi_job = ndi;
  if (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) return nore ? UE_FAB_P8_NACK : UE_FAB_P8_OAI;
  pthread_mutex_lock(&f->mu);
  const int on = f->mask & 1;
  uint8_t *o = &f->owner[cw][pid], *rs = &f->c6_reset[cw][pid];
  int act;
  if (ndi) { /* round 0 */
    *rs = 0;
    if (on && job_ok) {
      *o = UE_FAB_OWN_BOARD;
      act = UE_FAB_P8_BOARD;
      f->c.tb_board++;
    } else if (nore) {
      *o = UE_FAB_OWN_BOARD; /* the board's next round is its first reception */
      *rs = 1;
      act = UE_FAB_P8_NACK;
      f->c.tb_fallback++;
    } else {
      if (on) f->c.tb_fallback++;
      *o = UE_FAB_OWN_SW;
      act = UE_FAB_P8_OAI;
      f->c.tb_sw++;
    }
  } else if (*o == UE_FAB_OWN_BOARD) {
    act = (on && job_ok) ? UE_FAB_P8_BOARD : UE_FAB_P8_NACK;
    if (act == UE_FAB_P8_BOARD && *rs) *ndi_job = 1;
  } else if (nore) { /* software-owned (or unknown) TB, no REs: convert */
    *o = UE_FAB_OWN_BOARD;
    *rs = 1;
    if (on && job_ok) {
      act = UE_FAB_P8_BOARD;
      *ndi_job = 1;
    } else
      act = UE_FAB_P8_NACK;
  } else {
    if (*o == UE_FAB_OWN_NONE) *o = UE_FAB_OWN_SW;
    act = UE_FAB_P8_OAI;
  }
  pthread_mutex_unlock(&f->mu);
  return act;
}
void ue_fab_c6_reset_sent(ue_fab_t *f, int cw, int pid)
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) return;
  pthread_mutex_lock(&f->mu);
  f->c6_reset[cw][pid] = 0;
  pthread_mutex_unlock(&f->mu);
}
int ue_fab_c6_reset_pending(const ue_fab_t *f, int cw, int pid)
{
  return (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) ? 0 : f->c6_reset[cw][pid];
}
int ue_fab_c6_arm_convert(ue_fab_t *f)
{
  int n = 0;
  pthread_mutex_lock(&f->mu);
  for (int c = 0; c < 2; c++)
    for (int p = 0; p < NPID; p++)
      if (f->owner[c][p] == UE_FAB_OWN_SW) {
        f->owner[c][p] = UE_FAB_OWN_BOARD;
        f->c6_reset[c][p] = 1;
        n++;
      }
  pthread_mutex_unlock(&f->mu);
  return n;
}

static int unsent_locked(ue_fab_t *f, int cw, int pid, int ndi) /* the owner rule below, mutex held */
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) return UE_FAB_P8_OAI;
  if (!ndi) return UE_FAB_P8_NACK;
  if (f->owner[cw][pid] == UE_FAB_OWN_BOARD) {
    f->owner[cw][pid] = UE_FAB_OWN_SW;
    if (f->c.tb_board) f->c.tb_board--;
    f->c.tb_fallback++;
    f->c.tb_sw++;
  }
  return UE_FAB_P8_OAI;
}
int ue_fab_pdsch_unsent(ue_fab_t *f, int cw, int pid, int ndi)
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= NPID) return UE_FAB_P8_OAI;
  if (!ndi) return UE_FAB_P8_NACK;
  pthread_mutex_lock(&f->mu);
  if (f->owner[cw][pid] == UE_FAB_OWN_BOARD) {
    f->owner[cw][pid] = UE_FAB_OWN_SW;
    if (f->c.tb_board) f->c.tb_board--;
    f->c.tb_fallback++;
    f->c.tb_sw++;
  }
  pthread_mutex_unlock(&f->mu);
  return UE_FAB_P8_OAI;
}

/* ------------------------------------------------------------------ registration */
#define R5E_TTL_US 20000 /* a stashed TB not claimed by a registration within 20 ms: dropped (counted) */
static int r5e_tag(const ue_fab_t *f, uint32_t tag)
{
  return ue_fab_tag_split && f->r5e_pool && (tag & 0x800000u) && (int)(tag >> UE_FAB_TAG_EPOCH_SHIFT) == (f->epoch & 0xFF);
}
static struct r5e_s *r5e_find(ue_fab_t *f, uint32_t tag)
{
  for (int i = 0; i < 16; i++)
    if (f->r5e[i].used && f->r5e[i].tag == tag) return &f->r5e[i];
  return NULL;
}
static struct r5e_s *r5e_get(ue_fab_t *f, uint32_t tag, int64_t now)
{
  struct r5e_s *x = r5e_find(f, tag), *fr = NULL, *old = NULL;
  if (x) return x;
  for (int i = 0; i < 16; i++) {
    struct r5e_s *y = &f->r5e[i];
    if (y->used && now - y->t_first > R5E_TTL_US) y->used = 0, f->r5e_drop++; /* never claimed */
    if (!y->used) { if (!fr) fr = y; }
    else if (!old || y->t_first < old->t_first) old = y;
  }
  if (!fr) fr = old, f->r5e_drop++; /* full: the oldest goes */
  uint8_t *pl = fr->pl;
  memset(fr, 0, sizeof(*fr));
  fr->pl = pl, fr->used = 1, fr->tag = tag, fr->t_first = now;
  return fr;
}
/* a new registration: an early record / payload of its tag moves into the entry (payload buffers swapped) */
static void r5e_join(ue_fab_t *f, pend_t *e)
{
  struct r5e_s *x = r5e_tag(f, e->r.tag) ? r5e_find(f, e->r.tag) : NULL;
  if (!x) return;
  uint8_t *pl = e->pl;
  e->pl = x->pl, x->pl = pl;
  e->have_rec = x->have_rec, e->rec = x->rec, e->t_rec = x->t_rec;
  e->npl = x->npl, e->pl_hi = x->pl_hi, e->t_pl = x->t_pl;
  memcpy(e->pls, x->pls, sizeof e->pls), memcpy(e->ple, x->ple, sizeof e->ple);
  x->used = 0;
  f->r5e_join++;
}
/* is this R5 tag voided (no registration will come)? The first record / payload of it is counted once; never stashed */
static int r5v_hit(ue_fab_t *f, uint32_t tag, int64_t now)
{
  for (int i = 0; i < 16; i++)
    if (f->r5v[i].tag == tag && f->r5v[i].t && now - f->r5v[i].t <= R5E_TTL_US) {
      if (!f->r5v[i].seen) f->r5v[i].seen = 1, f->r5e_void[f->r5v[i].reason & 1]++;
      return 1;
    }
  return 0;
}
void ue_fab_r5e_void(ue_fab_t *f, uint32_t tag, int reason, int64_t now_us)
{
  pthread_mutex_lock(&f->mu);
  if (r5e_tag(f, tag)) {
    struct r5e_s *x = r5e_find(f, tag);
    int seen = 0;
    if (x) x->used = 0, f->r5e_void[reason & 1]++, seen = 1; /* stashed already: released now (not a TTL drop) */
    int k = -1;
    for (int i = 0; i < 16 && k < 0; i++)
      if (f->r5v[i].tag == tag) k = i;
    if (k < 0) k = (int)(f->r5v_i++ % 16u);
    f->r5v[k].tag = tag, f->r5v[k].t = now_us ? now_us : 1, f->r5v[k].reason = reason & 1, f->r5v[k].seen = seen;
  }
  pthread_mutex_unlock(&f->mu);
}

int ue_fab_tb_register(ue_fab_t *f, const ue_fab_tb_reg_t *r)
{
  pthread_mutex_lock(&f->mu);
  if (f->n >= UE_FAB_MAX_PEND) {
    f->c.pend_full++;
    pthread_mutex_unlock(&f->mu);
    return -1;
  }
  pend_t *e = &f->pend[(f->head + f->n) % UE_FAB_MAX_PEND];
  uint8_t *pl = e->pl;
  memset(e, 0, sizeof(*e));
  e->pl = pl;
  e->r = *r;
  e->epoch = f->epoch;
  f->n++;
  f->c.tb_reg++;
  r5e_join(f, e); /* its record / payload may already be here */
  const int64_t nt_due = !f->notify ? -1 : f->n == 1 ? (r->immediate_nack || head_ready_locked(f) ? 0 : r->deadline_us + 1) : -1; /* a head complete at its registration */
  if (r->fack && r->cw >= 0 && r->cw < 2 && r->pid >= 0 && r->pid < FKH_NPID) { /* F-ACK TB */
    f->c.fack_reg++;
    if (r->new_data) { /* a new TB generation (also set by ue_fab_fack_newdata for every new-data decision) */
      if (!++f->fk_gen_n) ++f->fk_gen_n;
      f->fk_gen_cur[r->cw][r->pid] = f->fk_gen_n;
    }
    e->fk_gen = f->fk_gen_cur[r->cw][r->pid];
    const int spf = r->slots_per_frame > 0 ? r->slots_per_frame : 20;
    f->fk_last[r->cw][r->pid] = (fk_last_t){.tag = r->tag, .frame = r->frame, .slot = r->slot,
                                            .occ = ((r->frame & 1023) * spf + r->slot + r->k1) % (1024 * spf), .state = 1,
                                            .ack = -1, .epoch = f->epoch};
  }
  pthread_mutex_unlock(&f->mu);
  if (nt_due >= 0) notify_out(f, nt_due);
  return 0;
}

static int done_how(const ue_fab_t *f, uint32_t tag); /* below (records in) */
int ue_fab_tb_unsent(ue_fab_t *f, uint32_t tag, int cw, int pid, int ndi, int board)
{
  int act = UE_FAB_P8_OAI;
  pthread_mutex_lock(&f->mu);
  pend_t *e = NULL;
  for (int i = f->n - 1; i >= 0 && tag; i--) { /* the newest first: it was registered just now */
    pend_t *x = &f->pend[(f->head + i) % UE_FAB_MAX_PEND];
    if (x->r.tag == tag && !x->nojob && !x->r.immediate_nack) { e = x; break; }
  }
  if (e && !e->finishing) {
    if (e->r.c6_nore) { /* no REs for OAI on this slot: a NACK; the board's next round is its first */
      act = UE_FAB_P8_NACK;
      if (cw >= 0 && cw <= 1 && pid >= 0 && pid < NPID) {
        f->owner[cw][pid] = UE_FAB_OWN_BOARD;
        f->c6_reset[cw][pid] = 1;
      }
    } else if (board) act = unsent_locked(f, cw, pid, ndi); /* round 0: OAI (owner -> software); later round: NACK */
    if (e->r.fack) { /* not sent = not board-decided: OAI's barrier rule again (increment and join both) */
      e->r.fack = 0;
      if (f->c.fack_reg) f->c.fack_reg--;
      if (e->r.cw >= 0 && e->r.cw < 2 && e->r.pid >= 0 && e->r.pid < FKH_NPID && f->fk_last[e->r.cw][e->r.pid].tag == tag)
        f->fk_last[e->r.cw][e->r.pid].state = 0;
    }
    if (act == UE_FAB_P8_NACK) {
      e->r.immediate_nack = 1; /* = what the old code registered after a failed send of a later round */
      e->r.tag = 0;
    } else
      e->nojob = 1;
    f->c.tb_unsent++;
  } else if (e || done_how(f, tag) == 2) {
    /* the deadline came first (a stall after a failed send): poll_tb has NACKed it (delivered, joined) or is doing so -
       that NACK stands, OAI must not decode the TB as well; the owner stays as it was */
    act = board ? UE_FAB_P8_NACK : UE_FAB_P8_OAI;
    f->c.tb_unsent_late++;
  } /* else: dropped by a resync (new epoch: barriers reset, owners cleared): OAI */
  const int nt_rdy = f->notify && head_ready_locked(f);
  pthread_mutex_unlock(&f->mu);
  if (nt_rdy) notify_out(f, 0);
  return act;
}

int ue_fab_pdsch_issue(ue_fab_t *f, const ue_fab_tb_reg_t *r, int act, int want, int cw, int pid, int ndi,
                       int (*send)(void *sctx), void *sctx, int *sent)
{
  int s = 0;
  if (act == UE_FAB_P8_OAI && !want) {
    *sent = 0;
    return act;
  }
  if (ue_fab_tb_register(f, r)) { /* table full (pend_full): nothing goes out, OAI decodes */
    if (act == UE_FAB_P8_BOARD) (void)ue_fab_pdsch_unsent(f, cw, pid, ndi); /* round 0: software owner again */
    *sent = 0;
    return UE_FAB_P8_OAI;
  }
  if (want) s = send(sctx); /* the entry exists: the board's record can come back at any time from now on */
  if (want && !s) /* one locked step: owner rule + entry */
    act = ue_fab_tb_unsent(f, r->tag, cw, pid, ndi, act == UE_FAB_P8_BOARD);
  *sent = s;
  return act;
}

int ue_fab_meas_register(ue_fab_t *f, const ue_fab_meas_reg_t *r)
{
  pthread_mutex_lock(&f->mu);
  if (f->mn >= UE_FAB_MAX_MEAS) {
    f->c.pend_full++;
    pthread_mutex_unlock(&f->mu);
    return -1;
  }
  fmeas_t *m = &f->meas[(f->mhead + f->mn) % UE_FAB_MAX_MEAS];
  m->r = *r;
  m->epoch = f->epoch;
  m->have_rec = 0;
  m->nw = 0;
  m->have_oai = m->finishing = 0;
  m->t_rec = m->t_oai = 0;
  m->nojob = m->abandoned = 0;
  f->mn++;
  f->c.meas_reg++;
  const int64_t nt_due = f->notify && f->mn == 1 ? r->deadline_us + 1 : -1;
  pthread_mutex_unlock(&f->mu);
  if (nt_due >= 0) notify_out(f, nt_due);
  return 0;
}

void ue_fab_meas_unsent(ue_fab_t *f, uint32_t tag)
{
  pthread_mutex_lock(&f->mu);
  for (int i = f->mn - 1; i >= 0; i--) { /* the newest first: it was registered just now */
    fmeas_t *m = &f->meas[(f->mhead + i) % UE_FAB_MAX_MEAS];
    if (m->r.tag != tag || m->finishing || m->nojob) continue;
    m->nojob = 1;
    f->c.meas_unsent++;
    break;
  }
  const int nt_rdy = f->notify && head_ready_locked(f);
  pthread_mutex_unlock(&f->mu);
  if (nt_rdy) notify_out(f, 0);
}

static uint32_t crc_bytes(const uint8_t *p, uint32_t n) /* FNV-1a, for the shadow comparison only */
{
  uint32_t h = 2166136261u;
  for (uint32_t i = 0; i < n; i++) h = (h ^ p[i]) * 16777619u;
  return h;
}

void ue_fab_shadow_oai(ue_fab_t *f, int frame, int slot, int pid, int ack, const uint8_t *pdu, uint32_t len)
{
  ue_fab_shadow_oai_t(f, frame, slot, pid, ack, pdu, len, 0);
}
void ue_fab_shadow_oai_t(ue_fab_t *f, int frame, int slot, int pid, int ack, const uint8_t *pdu, uint32_t len, int64_t now_us)
{
  pthread_mutex_lock(&f->mu);
  for (int i = 0; i < f->n; i++) {
    pend_t *e = &f->pend[(f->head + i) % UE_FAB_MAX_PEND];
    if (e->r.shadow && e->r.frame == frame && e->r.slot == slot && e->r.pid == pid && !e->have_oai && !e->finishing &&
        !e->nojob) { /* nojob */
      e->have_oai = 1;
      e->oai_ack = ack;
      e->oai_crc = (ack && pdu) ? crc_bytes(pdu, len) : 0;
      e->t_oai = now_us;
      break;
    }
  }
  const int nt_rdy = f->notify && head_ready_locked(f);
  pthread_mutex_unlock(&f->mu);
  if (nt_rdy) notify_out(f, 0);
}

/* ------------------------------------------------------------------ records in */
static int done_how(const ue_fab_t *f, uint32_t tag)
{
  for (int i = 0; i < DONE_HIST; i++)
    if (f->done[i].tag == tag && tag) return f->done[i].how;
  return 0;
}
static const done_t *done_of(const ue_fab_t *f, uint32_t tag)
{
  for (int i = 0; i < DONE_HIST; i++)
    if (f->done[i].tag == tag && tag) return &f->done[i];
  return NULL;
}

static pend_t *find_tag(ue_fab_t *f, uint32_t tag)
{
  for (int i = 0; i < f->n; i++) {
    pend_t *e = &f->pend[(f->head + i) % UE_FAB_MAX_PEND];
    /* never an entry being finished (the completion thread reads it without the mutex: a payload written into it then is
     * a torn read) */
    if (e->r.tag == tag && !e->r.immediate_nack && !e->finishing && !e->nojob) return e; /* nojob */
  }
  return NULL;
}

/* is an entry with this tag being finished right now (finishing = 1, invisible to find_tag)? */
static int tag_finishing(ue_fab_t *f, uint32_t tag)
{
  for (int i = 0; i < f->n; i++) {
    const pend_t *e = &f->pend[(f->head + i) % UE_FAB_MAX_PEND];
    if (e->r.tag == tag && e->finishing) return 1;
  }
  return 0;
}

/* the measurement-record cache (mutex held) */
static inline uint32_t mc_idx(uint32_t h) { return (h * 2654435761u) >> 24 & (MC_N - 1); }
static void mc_put(ue_fab_t *f, const ue_fab_u5meas_t *m)
{
  mcache_t *c = &f->mc[mc_idx(m->handle)];
  if (c->valid) f->mc_over++;
  c->handle = m->handle, c->valid = 1, c->m = *m;
  f->mc_put++;
}
static void mc_take(ue_fab_t *f, pend_t *e)
{
  e->mx_have = 0;
  if (!f->tbres_meas || !f->mc) return;
  mcache_t *c = &f->mc[mc_idx(e->r.tag)];
  if (c->valid && c->handle == e->r.tag) {
    e->mx = c->m, e->mx_have = 1, c->valid = 0;
    f->mc_hit++;
  } else
    f->mc_miss++;
}
void ue_fab_set_tbres_meas(ue_fab_t *f, int on)
{
  mcache_t *c = on ? calloc(MC_N, sizeof(mcache_t)) : NULL; /* start-up only (before any record): no allocation later */
  pthread_mutex_lock(&f->mu);
  if (on && !f->mc && c) f->mc = c, c = NULL;
  f->tbres_meas = on && f->mc;
  pthread_mutex_unlock(&f->mu);
  free(c);
}

/* a TB record arrived (mutex held) */
static void on_tb_rec(ue_fab_t *f, const ue_fab_u5tb_t *r, int64_t now)
{
  if ((int)(r->handle >> UE_FAB_TAG_EPOCH_SHIFT) != (f->epoch & 0xFF)) {
    f->c.rec_old_epoch++;
    return;
  }
  pend_t *e = find_tag(f, r->handle);
  if (!e) {
    const int how = done_how(f, r->handle);
    const done_t *dn = done_of(f, r->handle);
    if (how == 2 && dn && dn->fack) /* an F-ACK TB after its backstop: counted, not a watchdog event */
      f->c.fack_rec_after++;
    else if (how == 2) { /* finished as a NACK at its deadline: never delivered after a NACK */
      f->c.tb_rec_late++;
      if (!(dn && dn->hl)) /* a host-late job's record: no watchdog event */
        wd_event(f, UE_FAB_ST_PDSCH, UE_FAB_WD_LATE, now);
    } else if (how == 1)
      f->c.rec_dup++;
    else if (r5e_tag(f, r->handle) && r5v_hit(f, r->handle, now)) { /* a voided R5 TB (no registration will come) */
    } else if (r5e_tag(f, r->handle) && !tag_finishing(f, r->handle)) { /* an R5 TB before its registration */
      struct r5e_s *x = r5e_get(f, r->handle, now);
      if (x->have_rec) f->c.rec_dup++;
      else x->rec = *r, x->have_rec = 1, x->t_rec = now, f->r5e_stash++;
    } else {
      f->c.rec_unknown++;
      f->dg_kind = 1, f->dg_tag = r->handle, f->dg_off = 0, f->dg_fin = tag_finishing(f, r->handle);
    }
    return;
  }
  if (e->have_rec) {
    f->c.rec_dup++;
    return;
  }
  if (now > e->r.deadline_us && !e->r.shadow) {
    /* the poll has not run since the deadline passed: the record is late all the same */
    if (e->r.fack)
      f->c.fack_rec_after++; /* after the F-ACK backstop: not a watchdog event */
    else {
      f->c.tb_rec_late++;
      if (!tb_hostjob_late(f, &e->r)) /* a host-late job's record: no watchdog event */
        wd_event(f, UE_FAB_ST_PDSCH, UE_FAB_WD_LATE, now);
    }
    e->have_rec = -1; /* late: the entry finishes as a deadline NACK */
    return;
  }
  e->rec = *r;
  e->have_rec = 1;
  e->t_rec = now;
}

/* do the received payload intervals cover [a, b)? */
static int pl_covers(const pend_t *e, uint32_t a, uint32_t b)
{
  uint32_t cov = a;
  for (int changed = 1; changed && cov < b;) {
    changed = 0;
    for (int i = 0; i < e->npl; i++)
      if (e->pls[i] <= cov && e->ple[i] > cov) {
        cov = e->ple[i];
        changed = 1;
      }
  }
  return cov >= b;
}
static int pl_complete(const pend_t *e, uint32_t n) { return pl_covers(e, 0, n); }

/* can ue_fab_poll finish a queue head NOW without waiting for a deadline? (= poll_tb / poll_meas's "ready" rules with
  the time terms left out; the time terms are ue_fab_next_due's). Mutex held. A head being finished is the
  completion thread's own work (it loops until nothing is ready), so it never needs a wake-up. */
static int head_ready_locked(const ue_fab_t *f)
{
  if (f->n) {
    const pend_t *e = &f->pend[f->head];
    if (!e->finishing) {
      if (e->nojob || e->r.immediate_nack) return 1;
      if (e->r.shadow) {
        if (e->have_rec == 1 && e->have_oai && (!e->rec.ack || pl_complete(e, e->rec.pdu_length))) return 1;
      } else if (e->have_rec == -1 || (e->have_rec == 1 && (!e->rec.ack || pl_complete(e, e->rec.pdu_length))))
        return 1;
    }
  }
  if (f->mn) {
    const fmeas_t *m = &f->meas[f->mhead];
    if (p9_owns(f, m)) return 0; /* event mode: P9 is coming for it; the completion thread's own time is D_meas + 1 (ue_fab_next_due) */
    if (!m->finishing && (m->nojob || (m->r.shadow ? (m->have_rec != 0 && m->have_oai) : m->have_rec != 0))) return 1;
  }
  return 0;
}
void ue_fab_set_notify(ue_fab_t *f, ue_fab_notify_t fn, void *ctx)
{
  pthread_mutex_lock(&f->mu);
  f->notify = fn;
  f->notify_ctx = ctx;
  pthread_mutex_unlock(&f->mu);
}

static int rx_u5(ue_fab_t *f, int flags, uint32_t aux0, uint32_t aux1, const uint8_t *p, int len, int64_t now)
{
  if (flags & 0x4) { /* PAYLOAD: aux1 = handle, aux0 = byte offset in the TB */
    pend_t *e = find_tag(f, aux1);
    if (!e && r5e_tag(f, aux1) && !done_how(f, aux1) && r5v_hit(f, aux1, now)) /* a voided R5 TB's payload */
      return 0;
    if (!e && r5e_tag(f, aux1) && !done_how(f, aux1) && !tag_finishing(f, aux1)) { /* payload before the registration */
      if ((uint64_t)aux0 + (uint64_t)len > UE_FAB_TB_MAXB) {
        f->c.rec_bad++;
        return -1;
      }
      struct r5e_s *x = r5e_get(f, aux1, now);
      for (int i = 0; i < x->npl; i++)
        if (x->pls[i] <= aux0 && x->ple[i] >= aux0 + (uint32_t)len && len > 0) { f->c.rec_dup++; return 0; }
      if (len > 0) {
        if (x->npl >= 32) {
          f->c.rec_bad++;
          return -1;
        }
        x->pls[x->npl] = aux0, x->ple[x->npl] = aux0 + (uint32_t)len, x->npl++;
        memcpy(x->pl + aux0, p, len);
        if (aux0 + (uint32_t)len > x->pl_hi) x->pl_hi = aux0 + (uint32_t)len;
        x->t_pl = now;
      }
      f->r5e_pl++;
      return 0;
    }
    if (!e) {
      f->c.rec_unknown++;
      f->dg_kind = 2, f->dg_tag = aux1, f->dg_off = aux0, f->dg_fin = tag_finishing(f, aux1);
      return 0;
    }
    if ((uint64_t)aux0 + (uint64_t)len > UE_FAB_TB_MAXB) {
      f->c.rec_bad++;
      return -1;
    }
    if (len > 0 && pl_covers(e, aux0, aux0 + (uint32_t)len)) {
      f->c.rec_dup++;
      return 0;
    }
    if (len > 0) {
      if (e->npl >= 32) {
        f->c.rec_bad++;
        return -1;
      }
      e->pls[e->npl] = aux0;
      e->ple[e->npl] = aux0 + (uint32_t)len;
      e->npl++;
    }
    memcpy(e->pl + aux0, p, len);
    if (aux0 + len > e->pl_hi) e->pl_hi = aux0 + len;
    if (len > 0) e->t_pl = now;
    return 0;
  }
  if (len % 32) {
    f->c.rec_bad++;
    return -1;
  }
  for (int o = 0; o < len; o += 32) {
    const uint8_t *b = p + o;
    if (!f->have_carry) {
      const int kind = b[0] & 3;
      if (kind == 2) { /* end-of-slot marker */
        f->c.rec_eos++;
        continue;
      }
      if (kind != 1 && kind != 3) {
        f->c.rec_bad++;
        continue;
      }
      memcpy(f->carry, b, 32);
      f->have_carry = 1;
      continue;
    }
    f->have_carry = 0;
    if ((f->carry[0] & 3) == 1) {
      ue_fab_u5tb_t r;
      if (ue_fab_parse_u5tb(f->carry, b, &r)) {
        f->c.rec_bad++;
        continue;
      }
      on_tb_rec(f, &r, now);
    } else {
      ue_fab_u5meas_t m;
      if (!ue_fab_parse_u5meas(f->carry, b, &m)) {
        f->c.rec_u5meas++;
        if (f->tbres_meas && f->mc) { /* kept for the TB result of the same handle */
          parse_u5meas_ent(b, &m);
          mc_put(f, &m);
        }
      }
    }
  }
  return 0;
}

static int rx_u6(ue_fab_t *f, int flags, const uint8_t *p, int len, int64_t now)
{
  (void)now;
  if (len % 4) {
    f->c.rec_bad++;
    return -1;
  }
  if (flags & 0x1) f->dcin = 0; /* FIRST */
  for (int o = 0; o < len; o += 4) {
    if (f->dcin >= DCI_MAXW) {
      f->c.rec_bad++;
      f->dcin = 0;
      return -1;
    }
    f->dciw[f->dcin++] = (uint32_t)p[o] | (uint32_t)p[o + 1] << 8 | (uint32_t)p[o + 2] << 16 | (uint32_t)p[o + 3] << 24;
  }
  /* the group ends with the slot record */
  if (f->dcin >= 8 && (f->dcin - 8) % 16 == 0 && (f->dciw[f->dcin - 8] >> 24) == 0x51) {
    ue_fab_dci_slot_t d;
    const int rc = ue_fab_parse_dci(f->dciw, f->dcin, &d);
    const int nw_raw = f->dcin;
    f->dcin = 0;
    if (rc) {
      f->c.rec_bad++;
      return -1;
    }
    if ((int)(d.job_id >> UE_FAB_TAG_EPOCH_SHIFT) != (f->epoch & 0xFF)) {
      f->c.rec_old_epoch++;
      return 0;
    }
    /* P12 already took (inj) or compared (shadow) the R5's mirror copy of this slot: byte compare; an injected slot's
      late copy is dropped here (first wins: the MAC has the mirror's list), a shadow slot's goes on as before */
    for (int i = 0; i < UE_FAB_DMW; i++) {
      dmw_t *m = &f->dmw[i];
      if (!m->used || m->sfn != d.sfn || m->slot != d.slot) continue;
      const int eq = m->nw == nw_raw && !memcmp(m->w, f->dciw, (size_t)nw_raw * 4u);
      f->dm_k[eq ? UE_FAB_DMK_EQ : UE_FAB_DMK_DIFF]++;
      m->used = 0;
      if (m->inj) {
        f->dm_k[UE_FAB_DMK_LATE_DROP]++;
        f->c.dci_late++; /* as before: a group that came after P12 gave up its wait */
        return 0;
      }
      break;
    }
    /* a group of a slot the PDCCH comparator registered goes there, never to P12's ring */
    if (f->dci_sink && f->dci_sink(f->dci_sink_ctx, &d, now)) {
      f->c.dci_to_cmp++;
      return 0;
    }
    for (int i = 0; i < UE_FAB_DCI_SLOTS; i++)
      if (f->dci[i].used && f->dci[i].sfn == d.sfn && f->dci[i].slot == d.slot) {
        f->c.rec_dup++;
        return 0;
      }
    dcig_t *g = &f->dci[f->dci_next];
    f->dci_next = (f->dci_next + 1) % UE_FAB_DCI_SLOTS;
    if (g->used) f->c.dci_late++; /* overwritten before P12 took it */
    g->used = 1;
    g->sfn = d.sfn;
    g->slot = d.slot;
    g->d = d;
    g->raw_ok = 1, g->raw_sfn = d.sfn, g->raw_slot = d.slot, g->nw = nw_raw;
    memcpy(g->w, f->dciw, (size_t)nw_raw * 4u);
    f->c.dci_slots++;
    f->c.dci_recs += d.ndci;
    if (d.flags & 0x08) f->c.dci_fc_miss++;
    if (d.flags & 0x10) f->c.dci_fc_late++;
    if (d.flags & 0x20) f->c.dci_fc_step++;
    f->c.dci_fc_zf += d.rd_miss & 0xFF;
  }
  return 0;
}

/* one F-ACK status record (mutex held): verdict counts, the bound bits' sources, the consistency check of every
  decided bit against the host's own TB record of the same tag */
static void fack_st(ue_fab_t *f, uint64_t w0, uint64_t w1)
{
  fkh_st_t s;
  if (fkh_st_parse(w0, w1, &s)) {
    f->c.fack_st_bad++;
    return;
  }
  f->c.fack_st[s.verdict & 7]++;
  const fkh_sent_t *u = &f->fk_sent[s.seq % FKH_SENT_N];
  if (!u->used || (u->seq & 0xFFF) != s.seq || u->frame != s.frame || u->slot != s.slot || u->nb != s.nb) {
    f->c.fack_st_bad++;
    return;
  }
  if (s.verdict != 0) return; /* refused / expired: no bit went out (the gNB sees DTX) */
  for (int i = 0; i < s.nb; i++) {
    const int code = s.code[i];
    if (code == 0 || code == 1) { f->c.fack_b_const++; continue; }
    if (code == 4) { f->c.fack_b_dflt++; continue; }
    if (code == 5) { f->c.fack_b_idmm++; continue; }
    code == 2 ? f->c.fack_b_ack++ : f->c.fack_b_nack++;
    int hack = -1, hbad = 0; /* the record's ack as the host has it (finished or still pending), and whether the host refuses
                                 the record (pdu_length / pid: rec_bad) */
    const done_t *d = done_of(f, u->b[i].tag);
    if (d && d->ack >= 0) {
      hack = d->ack;
      hbad = d->how == 1 && d->ack && !d->hack;
    } else {
      pend_t *e = find_tag(f, u->b[i].tag);
      if (e && e->have_rec == 1) {
        hack = e->rec.ack;
        hbad = e->rec.pdu_length != e->r.tbs / 8 || e->rec.pid != (e->r.pid & 31);
      }
    }
    if (hack < 0) f->c.fack_cons_unk++;
    else if (code == 2 && hack && hbad) f->c.fack_cons_recbad++; /* CRC ok on both sides, the host refuses the record */
    else if (code == 2 && !hack) f->c.fack_cons_bad++;
    else if (code == 3 && hack) f->c.fack_cons_strict++;
  }
}

static int rx_u7(ue_fab_t *f, const uint8_t *p, int len, int64_t now)
{
  if (len % 16) {
    f->c.rec_bad++;
    return -1;
  }
  for (int o = 0; o < len; o += 16) {
    uint64_t w0 = 0, w1 = 0;
    for (int b = 0; b < 8; b++) {
      w0 |= (uint64_t)p[o + b] << (8 * b);
      w1 |= (uint64_t)p[o + 8 + b] << (8 * b);
    }
    if (f->fack_seen && fkh_st_is(w0)) { /* an F-ACK status record (ue_fack st, kind 6) */
      fack_st(f, w0, w1);
      continue;
    }
    if (((w0 >> 31) & 7) == 7) { /* a CRC record of ue_ulsrc 1.5 / ue_prtx 1.2 (uplink comparison) */
      ue_ulcrc_rec_t r;
      if (ue_ulcrc_parse(w0, w1, &r)) {
        f->c.ul_crc_bad++;
        continue;
      }
      f->c.ul_crc_rec++;
      if (ulcrc_on(f))
        ue_ulcrc_board(&f->ulcrc, &r, now);
      continue;
    }
    if (((w0 >> 31) & 7) == 5) {
      const int fr = (int)((w0 >> 16) & 0x3FF), sl = (int)((w0 >> 26) & 0x1F);
      f->ul_nodata++;
      if (f->uls && sl < 20) {
        uls_t *u = &f->uls[fr * 20 + sl];
        if (__atomic_load_n(&f->ul_merge, __ATOMIC_ACQUIRE)) { /* merge - covered = the host's packets went out (the pacer) */
          __atomic_store_n(&u->verdict, (int8_t)5, __ATOMIC_SEQ_CST);
          auth_refusal(f, u, fr, sl, 5);
        } else {
          u->cover ? f->ul_nodata_cov++ : f->ul_nodata_nocov++;
          __atomic_store_n(&u->verdict, (int8_t)5, __ATOMIC_RELEASE); /* the comparator's class board_nodata, never DIFF */
        }
        if (f->mlog) {
          char t[320];
          uls_text(u, t, sizeof t);
          lq_put(f, "ULSTAT frame %d slot %d seq -1 verdict 5 board_nodata now %lld %s\n", fr, sl, (long long)now, t);
        }
      }
      continue;
    }
    ue_fab_ulstat_t s;
    if (ue_fab_parse_ulstat(w0, w1, &s)) {
      f->c.rec_bad++;
      continue;
    }
    f->c.ul_stat++;
    if (f->uls && s.frame < 1024 && s.slot < 20) { /* the slot's board verdict, and a ULSTAT line unless plainly sent */
      uls_t *u = &f->uls[s.frame * 20 + s.slot];
      u->n_desc = (uint8_t)s.n_desc;
      u->acc = (uint8_t)s.acc_mask;
      u->rej = (uint8_t)s.rej_code;
      u->rej_desc = (uint8_t)s.rej_desc;
      u->pusch = (uint8_t)s.pusch;
      u->prach = (uint8_t)s.prach;
      u->t_stat = now;
      if (!u->t_send) f->ul_stat_nonote++;
      if (__atomic_load_n(&f->ul_merge, __ATOMIC_ACQUIRE)) { /* merge - covered = the host's packets went out (the pacer) */
        __atomic_store_n(&u->verdict, (int8_t)s.verdict, __ATOMIC_SEQ_CST);
        if (s.verdict == 1) auth_refusal(f, u, s.frame, s.slot, 1);
      } else {
        if (s.verdict == 1) u->cover ? f->ul_late_cov++ : f->ul_late_nocov++;
        __atomic_store_n(&u->verdict, (int8_t)s.verdict, __ATOMIC_RELEASE);
      }
      if ((s.verdict || s.rej_code) && f->mlog) {
        char t[320];
        uls_text(u, t, sizeof t);
        lq_put(f, "ULSTAT frame %d slot %d seq %d verdict %d now %lld %s\n", s.frame, s.slot, s.seq, s.verdict, (long long)now, t);
      }
    }
    switch (s.verdict) {
      case 0: f->c.ul_sent++; break;
      case 1: f->c.ul_late++; wd_event(f, UE_FAB_ST_UL, UE_FAB_WD_LATE, now); break;
      case 2: f->c.ul_early++; break;
      case 4: f->c.ul_dup++; break; /* the job was not sent (a second job for its slot) */
      default: f->c.ul_fmt++; break;
    }
    if (s.verdict == 0 && s.rej_code) f->c.ul_rej++;
    if (s.clip) f->c.ul_clip++;
  }
  return 0;
}

/* one "MBAD" line per refused packet / record (rare; under the mutex): why, flags, length, the first words, so a
  refused board record can be read afterwards (the first MEAS jobs after the grid came up gave 2 rec_bad, the
  occasion no_rec) */
static void mbad_log(ue_fab_t *f, const char *why, int flags, int len, const uint64_t *w, int nw, int64_t now)
{
  if (!f->mlog) return;
  fprintf(f->mlog, "MBAD %s flags %d len %d now %lld", why, flags, len, (long long)now);
  for (int i = 0; i < nw && i < 4; i++) fprintf(f->mlog, " w%d %016llx", i, (unsigned long long)w[i]);
  fprintf(f->mlog, "\n");
}
static uint64_t le64(const uint8_t *p, int len)
{
  uint64_t w = 0;
  for (int b = 0; b < 8 && b < len; b++) w |= (uint64_t)p[b] << (8 * b);
  return w;
}

static int rx_u8(ue_fab_t *f, int flags, const uint8_t *p, int len, int64_t now)
{
  if (len % 8) {
    f->c.rec_bad++;
    const uint64_t w = le64(p, len);
    mbad_log(f, "len", flags, len, &w, len >= 8, now);
    return -1;
  }
  if (flags & 0x1) {
    f->u8n = 0;
    f->u8open = 1;
  }
  if (!f->u8open) {
    const uint64_t w = le64(p, len);
    mbad_log(f, "nofirst", flags, len, &w, len >= 8, now);
    f->c.rec_bad++;
    return -1;
  }
  for (int o = 0; o < len; o += 8) {
    if (f->u8n >= U8_MAXW) {
      f->c.rec_bad++;
      mbad_log(f, "overflow", flags, len, f->u8w, 1, now);
      f->u8open = 0;
      return -1;
    }
    uint64_t w = 0;
    for (int b = 0; b < 8; b++) w |= (uint64_t)p[o + b] << (8 * b);
    f->u8w[f->u8n++] = w;
  }
  if (!(flags & 0x2)) return 0; /* LAST: the record is whole */
  f->u8open = 0;
  const uint64_t w0 = f->u8w[0];
  const int tag = w0 & 0xFF, kind = f64(w0, 9, 8), frame = f64(w0, 19, 10), slot = f64(w0, 24, 20), res = f64(w0, 26, 25);
  if (tag != 0xC1 && tag != 0xC2) {
    f->c.rec_bad++;
    mbad_log(f, "tag", flags, len, f->u8w, f->u8n, now);
    return -1;
  }
  for (int i = 0; i < f->mn; i++) {
    fmeas_t *m = &f->meas[(f->mhead + i) % UE_FAB_MAX_MEAS];
    if (m->finishing || m->r.kind != kind || m->have_rec || m->nojob) continue;
    /* identity: the job's frame / slot / resource, echoed by the board in the record's first word */
    if (m->r.frame != frame || m->r.slot != slot) continue;
    if (kind == 1 && res != m->r.res) continue;
    if (now > m->r.deadline_us) {
      f->c.meas_rec_late++;
      wd_event(f, UE_FAB_ST_MEAS, UE_FAB_WD_LATE, now);
      m->have_rec = -1;
      return 0;
    }
    memcpy(m->w, f->u8w, sizeof(uint64_t) * f->u8n);
    m->nw = f->u8n;
    m->have_rec = 1;
    m->t_rec = now;
    return 0;
  }
  for (int i = 0; i < 32; i++) { /* the record of an entry that already finished at its deadline without one */
    const int j = (int)((f->mgone_i - 1u - (uint32_t)i) % 32u);
    if (f->mgone_i < (uint32_t)i + 1u) break;
    if (f->mgone[j].epoch != f->epoch || f->mgone[j].kind != kind || f->mgone[j].frame != frame || f->mgone[j].slot != slot) continue;
    if (kind == 1 && f->mgone[j].res != res) continue;
    f->mgone[j].kind = -1; /* one record per finished entry */
    f->meas_rec_after++;
    mbad_log(f, "after", flags, len, f->u8w, f->u8n < 2 ? f->u8n : 2, now);
    return 0;
  }
  f->c.rec_unknown++;
  mbad_log(f, "unknown", flags, len, f->u8w, f->u8n < 2 ? f->u8n : 2, now); /* no entry with this identity */
  return 0;
}

int ue_fab_rx(ue_fab_t *f, int type, int flags, uint32_t aux0, uint32_t aux1, const uint8_t *p, int len, int64_t now_us)
{
  int rc;
  pthread_mutex_lock(&f->mu);
  switch (type) {
    case 0x13: rc = rx_u5(f, flags, aux0, aux1, p, len, now_us); break;
    case 0x15: rc = rx_u6(f, flags, p, len, now_us); break;
    case 0x17: rc = rx_u7(f, p, len, now_us); break;
    case 0x19: rc = rx_u8(f, flags, p, len, now_us); break;
    default: f->c.rec_bad++; rc = -1;
  }
  const int dk = f->dg_kind, dfin = f->dg_fin; /* a rec_unknown event of this packet */
  const uint32_t dtag = f->dg_tag, doff = f->dg_off;
  f->dg_kind = 0;
  /* only TB (0x13) and MEAS (0x19) records feed ue_fab_poll (DCIs go to P12, UL status to the counters) */
  const int nt_rdy = f->notify && (type == 0x13 || type == 0x19) && head_ready_locked(f);
  pthread_mutex_unlock(&f->mu);
  if (nt_rdy) notify_out(f, 0);
  if (dk) { /* ring only (trylock, never waits), outside f->mu */
    char t[200];
    snprintf(t, sizeof t, "RECUNK %s tag %08x off %u finishing %d now %lld\n", dk == 1 ? "record" : "payload", dtag, doff, dfin,
             (long long)now_us);
    lq_put_rt(f, t);
  }
  return rc;
}

/* ------------------------------------------------------------------ MEAS shadow: OAI's result */
static int meas_cmp(int kind, int bitmap, const u8_fin_out_t *b, uint32_t b_im, const ue_fab_meas_oai_t *o);
static void meas_log(ue_fab_t *f, const fmeas_t *m, int cls, int dmask, int bside, const u8_fin_out_t *b, uint32_t b_im);
enum { SHM_EQ = 0, SHM_DIFF, SHM_DIFFX, SHM_NO_REC, SHM_NO_OAI, SHM_REC_BAD, SHM_NONE, SHM_N };
static void shm_count(ue_fab_t *f, int cls, int dmask) /* under the mutex */
{
  uint32_t *cc[SHM_N] = {&f->c.shm_eq, &f->c.shm_diff, &f->c.shm_diffx, &f->c.shm_no_rec, &f->c.shm_no_oai, &f->c.shm_rec_bad,
                         &f->c.shm_none};
  (*cc[cls])++;
  for (int i = 0; i < UE_FAB_MF_N; i++)
    if (dmask >> i & 1) f->c.shm_f[i]++;
}
/* compare as the shadow does (same classes, same SHM line). The finisher ran with the job's RX gain term; OAI's dBm
  used its own term at measurement time: the board's dBm is moved by the difference (dBm is linear in the term,
  csi_rx.c:240), counted shm_gain_chg. Under the mutex. */
static void audit_cmp(ue_fab_t *f, mres_t *mr, const ue_fab_meas_oai_t *o, int64_t now)
{
  u8_fin_out_t b = mr->res.o;
  if (mr->r.kind == 1 && o->gain_term != mr->res.gain_term) {
    b.rsrp_dBm += mr->res.gain_term - o->gain_term;
    f->c.shm_gain_chg++;
  }
  const int dmask = meas_cmp(mr->r.kind, mr->r.cfg.bitmap, &b, mr->res.im_power, o);
  const int cls = !dmask ? SHM_EQ : (dmask & ((1 << UE_FAB_MF_NREPORT) - 1)) ? SHM_DIFF : SHM_DIFFX;
  shm_count(f, cls, dmask);
  f->c.mt_audit++;
  fmeas_t m;
  memset(&m, 0, sizeof m);
  m.r = mr->r;
  m.have_rec = 1;
  m.have_oai = 1;
  m.oai = *o;
  m.t_rec = mr->res.t_rec;
  m.t_oai = now;
  meas_log(f, &m, cls, dmask, 1, &b, mr->res.im_power);
  mr->used = 0;
}
int ue_fab_meas_oai(ue_fab_t *f, const ue_fab_meas_oai_t *o, int64_t now_us)
{
  pthread_mutex_lock(&f->mu);
  fmeas_t *hit = NULL;
  int dup = 0, audit = 0;
  for (int i = 0; i < f->mn; i++) {
    fmeas_t *m = &f->meas[(f->mhead + i) % UE_FAB_MAX_MEAS];
    if (m->finishing || !m->r.shadow || m->r.kind != o->kind || m->nojob) continue;
    if (m->r.frame != o->frame || m->r.slot != o->slot || (o->kind == 1 && m->r.res != o->res)) continue;
    if (m->have_oai) { dup = 1; continue; }
    hit = m;
    break;
  }
  if (hit) {
    hit->oai = *o;
    hit->have_oai = 1;
    hit->t_oai = now_us;
  } else {
    for (int i = 0; i < MRES_N && !audit; i++) {
      mres_t *mr = &f->mres[i];
      if (!mr->used || !mr->taken || !mr->r.audit || mr->r.kind != o->kind || mr->r.frame != o->frame || mr->r.slot != o->slot ||
          (o->kind == 1 && mr->r.res != o->res) || mr->epoch != f->epoch)
        continue;
      audit_cmp(f, mr, o, now_us);
      audit = 1;
    }
    if (!audit) {
      if (dup) f->c.shm_oai_dup++;
      else f->c.shm_oai_nojob++;
    }
  }
  const int nt_rdy = f->notify && hit && head_ready_locked(f);
  pthread_mutex_unlock(&f->mu);
  if (nt_rdy) notify_out(f, 0);
  return audit;
}
void ue_fab_shadow_meas_oai(ue_fab_t *f, const ue_fab_meas_oai_t *o, int64_t now_us) { (void)ue_fab_meas_oai(f, o, now_us); }

/* ------------------------------------------------------------------ MEAS authority: P9 takes the result */
int ue_fab_meas_take(ue_fab_t *f, int frame, int slot, int kind, int res, int give_up, int64_t now_us, ue_fab_meas_res_t *out)
{
  int rc = -2;
  pthread_mutex_lock(&f->mu);
  /* resolved (the completion thread put it in mres) */
  for (int i = 0; i < MRES_N; i++) {
    mres_t *mr = &f->mres[i];
    if (!mr->used || mr->taken || mr->r.kind != kind || mr->r.frame != frame || mr->r.slot != slot || (kind == 1 && mr->r.res != res))
      continue;
    *out = mr->res;
    if (mr->epoch != f->epoch && out->status == UE_FAB_MT_OK) out->status = UE_FAB_MT_EPOCH;
    rc = out->status == UE_FAB_MT_OK ? 1 : -1;
    if (rc == 1) f->c.mt_ok++;
    else f->c.mt_fb[out->status]++;
    if (out->t_job) fh_add(&f->h[UE_FAB_H_MTAKE], now_us - out->t_job);
    if (rc == 1 && mr->r.audit) mr->taken = 1; /* kept until OAI's own value of the occasion arrives */
    else mr->used = 0;
    break;
  }
  if (rc == -2)
    for (int i = 0; i < f->mn; i++) { /* still pending (incl. The one being finished right now) */
      fmeas_t *m = &f->meas[(f->mhead + i) % UE_FAB_MAX_MEAS];
      if (!m->r.take || m->abandoned || m->r.kind != kind || m->r.frame != frame || m->r.slot != slot || (kind == 1 && m->r.res != res))
        continue;
      memset(out, 0, sizeof *out);
      out->kind = kind;
      out->res = res;
      out->bitmap = m->r.cfg.bitmap;
      out->t_job = m->r.t_job_us;
      out->deadline_us = m->r.deadline_us;
      if (!give_up) rc = 0;
      else {
        m->abandoned = 1; /* resolved later by the completion thread (the finisher still runs: CSI-IM state), discarded */
        out->status = UE_FAB_MT_WAIT;
        f->c.mt_fb[UE_FAB_MT_WAIT]++;
        if (out->t_job) fh_add(&f->h[UE_FAB_H_MTAKE], now_us - out->t_job);
        rc = -1;
      }
      break;
    }
  if (rc == -2) f->c.mt_none++;
  pthread_mutex_unlock(&f->mu);
  return rc;
}

/* ------------------------------------------------------------------ P12 */
int ue_fab_dci_take(ue_fab_t *f, int frame, int slot, ue_fab_dci_slot_t *out)
{
  int got = 0;
  pthread_mutex_lock(&f->mu);
  for (int i = 0; i < UE_FAB_DCI_SLOTS; i++)
    if (f->dci[i].used && f->dci[i].sfn == frame && f->dci[i].slot == slot) {
      *out = f->dci[i].d;
      f->dci[i].used = 0;
      got = 1;
      break;
    }
  pthread_mutex_unlock(&f->mu);
  return got;
}
int ue_fab_dci_mirror(ue_fab_t *f, int frame, int slot, const uint32_t *w, int nw, int inject, ue_fab_dci_slot_t *out, int64_t now_us)
{
  (void)now_us;
  if (nw < 8 || nw > DCI_MAXW || (nw - 8) % 16 || (w[nw - 8] >> 24) != 0x51)
    return -1;
  ue_fab_dci_slot_t d;
  int r = 0;
  pthread_mutex_lock(&f->mu);
  /* first wins: the ring-A copy came meanwhile -> P12 takes it (the mirror words are compared with it) */
  for (int i = 0; i < UE_FAB_DCI_SLOTS; i++)
    if (f->dci[i].used && f->dci[i].sfn == frame && f->dci[i].slot == slot) {
      dcig_t *g = &f->dci[i];
      const int eq = g->raw_ok && g->raw_sfn == frame && g->raw_slot == slot && g->nw == nw && !memcmp(g->w, w, (size_t)nw * 4u);
      f->dm_k[eq ? UE_FAB_DMK_EQ : UE_FAB_DMK_DIFF]++;
      f->dm_k[UE_FAB_DMK_RING_WON]++;
      if (inject) {
        *out = g->d;
        g->used = 0;
        r = 2;
      }
      pthread_mutex_unlock(&f->mu);
      return r;
    }
  if (ue_fab_parse_dci(w, nw, &d) || d.sfn != frame || d.slot != slot) {
    f->dm_k[UE_FAB_DMK_PARSE]++;
    pthread_mutex_unlock(&f->mu);
    return -1;
  }
  if ((int)(d.job_id >> UE_FAB_TAG_EPOCH_SHIFT) != (f->epoch & 0xFF)) {
    f->dm_k[UE_FAB_DMK_EPOCH]++;
    pthread_mutex_unlock(&f->mu);
    return -1;
  }
  dmw_t *m = &f->dmw[f->dmw_next];
  f->dmw_next = (f->dmw_next + 1) % UE_FAB_DMW;
  if (m->used) f->dm_k[UE_FAB_DMK_NOLATE]++;
  m->used = 1, m->sfn = frame, m->slot = slot, m->inj = inject != 0, m->nw = nw, m->age = 0;
  memcpy(m->w, w, (size_t)nw * 4u);
  if (inject) {
    *out = d;
    f->c.dci_slots++;
    f->c.dci_recs += d.ndci;
    f->dm_k[UE_FAB_DMK_FED]++;
    r = 1;
  }
  pthread_mutex_unlock(&f->mu);
  return r;
}
/* the raw words of the ring-A group of (frame, slot) P12 took last (0: not kept any more) */
int ue_fab_dci_raw(ue_fab_t *f, int frame, int slot, uint32_t *w, int cap)
{
  int n = 0;
  pthread_mutex_lock(&f->mu);
  for (int i = 0; i < UE_FAB_DCI_SLOTS; i++)
    if (f->dci[i].raw_ok && f->dci[i].raw_sfn == frame && f->dci[i].raw_slot == slot && f->dci[i].nw <= cap) {
      n = f->dci[i].nw;
      memcpy(w, f->dci[i].w, (size_t)n * 4u);
      break;
    }
  pthread_mutex_unlock(&f->mu);
  return n;
}
void ue_fab_dmir_counts(ue_fab_t *f, uint32_t *k)
{
  pthread_mutex_lock(&f->mu);
  memcpy(k, f->dm_k, sizeof f->dm_k);
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_dci_missing(ue_fab_t *f, int64_t now_us)
{
  pthread_mutex_lock(&f->mu);
  f->c.dci_missing++;
  wd_event(f, UE_FAB_ST_PDCCH, UE_FAB_WD_MISSING, now_us);
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_set_dci_sink(ue_fab_t *f, ue_fab_dci_sink_t fn, void *ctx)
{
  pthread_mutex_lock(&f->mu);
  f->dci_sink = fn;
  f->dci_sink_ctx = ctx;
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_dci_flagged(ue_fab_t *f, int64_t now_us)
{
  pthread_mutex_lock(&f->mu);
  f->c.dci_flagged++;
  wd_event(f, UE_FAB_ST_PDCCH, UE_FAB_WD_FLAGGED, now_us);
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_stage_off(ue_fab_t *f, int st, int cause)
{
  if (st < 0 || st >= UE_FAB_NST)
    return;
  pthread_mutex_lock(&f->mu);
  if (f->wd_hold && (f->mask & st_bit[st])) /* count-only (the caller's own episode logic decides what else to do) */
    f->c.wd_hold_req[st]++;
  else
  if ((f->mask & st_bit[st]) && !f->wd_pending[st])
    f->wd_pending[st] = cause;
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_ul_missing(ue_fab_t *f, int64_t now_us)
{
  pthread_mutex_lock(&f->mu);
  f->c.ul_missing++;
  wd_event(f, UE_FAB_ST_UL, UE_FAB_WD_MISSING, now_us);
  pthread_mutex_unlock(&f->mu);
}

/* ------------------------------------------------------------------ resync */
static void tbres_fill(const ue_fab_t *f, const pend_t *e, int act, int ack, int guard, int epoch_drop, int64_t now,
                       ue_fab_tbres_t *o);
void ue_fab_resync(ue_fab_t *f)
{
  pthread_mutex_lock(&f->mu);
  f->epoch = (f->epoch + 1) & 0xFF;
  f->c.resync++;
  for (int i = 0; i < 16; i++) /* the old timeline's early TBs are gone with it */
    if (f->r5e[i].used) f->r5e[i].used = 0, f->r5e_drop++;
  memset(f->r5v, 0, sizeof f->r5v); /* the old epoch's voids (its tags never come back) */
  /* pending entries of the old timeline: dropped, no barrier join (OAI reset every TX barrier, nr-ue.c:975-980).
     An entry the completion thread is finishing right now is left to it (it re-checks the epoch when it is done). */
  int keep = 0;
  for (int i = 0; i < f->n; i++) {
    pend_t *e = &f->pend[(f->head + i) % UE_FAB_MAX_PEND];
    if (e->finishing) keep = i + 1;
  }
  f->c.tb_epoch_drop += f->n - keep;
  /* the dropped registrations' result records (act 6), handed over after the unlock */
  const ue_fab_tbres_fn tbres = f->tbres;
  void *const tbres_ctx = f->tbres_ctx;
  ue_fab_tbres_t drop[UE_FAB_MAX_PEND];
  int ndrop = 0;
  if (tbres) {
    const int64_t t = 0; /* the core has no clock here (every time is an argument): t_fin 0 = none */
    for (int i = keep; i < f->n; i++) {
      pend_t *e = &f->pend[(f->head + i) % UE_FAB_MAX_PEND];
      if (!e->nojob) {
        if (!e->finishing) mc_take(f, e);
        tbres_fill(f, e, 6, 0, 0, 0, t, &drop[ndrop++]);
      }
    }
  }
  f->n = keep;
  /* a MEAS entry the completion thread is finishing stays (it is the head; the thread pops it itself) */
  f->mn = (f->mn && f->meas[f->mhead].finishing) ? 1 : 0;
  for (int i = 0; i < UE_FAB_DCI_SLOTS; i++) f->dci[i].used = 0, f->dci[i].raw_ok = 0; /* raw_ok */
  for (int i = 0; i < UE_FAB_DMW; i++) f->dmw[i].used = 0;
  f->have_carry = 0;
  f->dcin = 0;
  f->u8open = 0;
  memset(f->owner, 0, sizeof(f->owner));
  memset(f->c6_reset, 0, sizeof(f->c6_reset));
  memset(f->fk_last, 0, sizeof(f->fk_last));   /* no F-ACK TB of the old timeline is bound any more */
  memset(f->fk_gen_cur, 0, sizeof(f->fk_gen_cur));
  memset(f->fk_gen_dlv, 0, sizeof(f->fk_gen_dlv));
  const int active = f->mask | f->shadow;
  pthread_mutex_unlock(&f->mu);
  for (int i = 0; i < ndrop; i++)
    tbres(tbres_ctx, &drop[i]);
  notify_out(f, 0); /* the heads changed (rare): one re-evaluation */
  if (f->ops.stage_reset && fab_rst_bits(active)) f->ops.stage_reset(f->ops.ctx, fab_rst_bits(active));
}

void ue_fab_fack_set(ue_fab_t *f, int on)
{
  pthread_mutex_lock(&f->mu);
  f->fack = on ? 1 : 0;
  if (on) f->fack_seen = 1;
  pthread_mutex_unlock(&f->mu);
}
int ue_fab_fack_on(const ue_fab_t *f) { return f->fack; }
void ue_fab_b6d_set(ue_fab_t *f, int build) /* set once at the glue's cell_init, before the first registration */
{
  pthread_mutex_lock(&f->mu);
  f->b6d_build = build > 0 ? build : 0;
  pthread_mutex_unlock(&f->mu);
}
int ue_fab_fack_lookup(ue_fab_t *f, int cw, int pid, int ul_frame, int ul_slot, uint32_t *tag, int *pdsch_frame,
                       int *pdsch_slot, int *ack)
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= FKH_NPID) return 0;
  int r = 0;
  pthread_mutex_lock(&f->mu);
  const fk_last_t *l = &f->fk_last[cw][pid];
  /* the newest F-ACK TB of this process, of this epoch, for exactly this occasion (slots_per_frame 20: mu 1, as the
     registration's default) */
  const int occ = ((ul_frame & 1023) * 20 + ul_slot) % (1024 * 20);
  if (l->state && l->epoch == f->epoch && l->occ == occ) {
    *tag = l->tag;
    *pdsch_frame = l->frame;
    *pdsch_slot = l->slot;
    *ack = l->ack;
    r = l->state == 1 ? 1 : 2;
  }
  r == 1 ? f->c.fack_lk_pend++ : r == 2 ? f->c.fack_lk_done++ : f->c.fack_lk_none++;
  pthread_mutex_unlock(&f->mu);
  return r;
}
void ue_fab_fack_uci_sent(ue_fab_t *f, int seq, int frame, int slot, int nb, const uint32_t *tags, const int *src)
{
  pthread_mutex_lock(&f->mu);
  fkh_sent_t *u = &f->fk_sent[(seq & 0xFFF) % FKH_SENT_N];
  memset(u, 0, sizeof(*u));
  u->used = 1, u->seq = seq & 0xFFF, u->frame = frame & 1023, u->slot = slot, u->nb = nb > FKH_NB ? FKH_NB : nb;
  for (int i = 0; i < u->nb; i++) u->b[i].tag = tags[i], u->b[i].src = src[i];
  f->c.fack_uci_sent++;
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_fack_newdata(ue_fab_t *f, int cw, int pid)
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= FKH_NPID) return;
  pthread_mutex_lock(&f->mu);
  if (!++f->fk_gen_n) ++f->fk_gen_n;
  f->fk_gen_cur[cw][pid] = f->fk_gen_n;
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_fack_uci_fmt(ue_fab_t *f)
{
  pthread_mutex_lock(&f->mu);
  f->c.fack_uci_fmt++;
  pthread_mutex_unlock(&f->mu);
}
void ue_fab_fack_stats(ue_fab_t *f, const uint32_t *w, int nw)
{
  if (nw < FKH_ST_WORDS_V11) return; /* a 64-word STATS record: no UCI lane */
  const int n = nw >= FKH_ST_WORDS_MAX ? FKH_JD_UCNT_WORDS + FKH_FORK_WORDS : FKH_JD_UCNT_WORDS; /* 72: + the fork's two */
  pthread_mutex_lock(&f->mu);
  for (int i = 0; i < n; i++) {
    const uint64_t r0 = f->fk_jd[i].resets;
    f->fk_jd_sum[i] += fkh_ctr_update(&f->fk_jd[i], w[64 + i]);
    if (f->fk_jd[i].resets != r0) f->c.fack_jd_reset++;
  }
  pthread_mutex_unlock(&f->mu);
}

/* ------------------------------------------------------------------ completion */
static int finish_tb(ue_fab_t *f, pend_t *e, int how_ack, int from_rec) /* returns the guard g */
{
  const ue_fab_tb_reg_t *r = &e->r;
  const int join = !r->fack && r->k1 && (r->rnti_type == TYPE_C_RNTI_ || r->rnti_type == TYPE_RA_RNTI_)
                   && !(f->b6d_build > 0 && r->k1 < f->b6d_build)
                   ;
  if (r->fack && r->k1 && (r->rnti_type == TYPE_C_RNTI_ || r->rnti_type == TYPE_RA_RNTI_))
    __atomic_add_fetch(&f->c.fack_join_skip, 1, __ATOMIC_RELAXED);
  if (!r->fack && f->b6d_build > 0 && r->k1 && r->k1 < f->b6d_build && (r->rnti_type == TYPE_C_RNTI_ || r->rnti_type == TYPE_RA_RNTI_))
    __atomic_add_fetch(&f->c.b6d_join_skip, 1, __ATOMIC_RELAXED); /* K1 < B (nr-ue.c skipped the increment) */
  const int join_idx = r->slot + r->k1 + r->frame * r->slots_per_frame;
  const int g = f->ops.harq_check ? f->ops.harq_check(f->ops.ctx, r->cw, r->pid, r->frame, r->slot) : 0;
  int ack = how_ack;
  const int spf = r->slots_per_frame > 0 ? r->slots_per_frame : 20;
  const int occ = ((r->frame & 1023) * spf + r->slot + r->k1) % (1024 * spf);
  int dlv = 1; /* an F-ACK TB: the codebook's decided state, deliver once per TB generation */
  if (r->fack) {
    pthread_mutex_lock(&f->mu);
    if (r->cw >= 0 && r->cw < 2 && r->pid >= 0 && r->pid < FKH_NPID) {
      if (f->fk_last[r->cw][r->pid].tag == r->tag) {
        f->fk_last[r->cw][r->pid].state = g ? 0 : 2;
        f->fk_last[r->cw][r->pid].ack = ack;
      }
      if (ack && e->fk_gen && f->fk_gen_dlv[r->cw][r->pid] == e->fk_gen) {
        dlv = 0;
        f->c.fack_dedup++;
      } else if (ack)
        f->fk_gen_dlv[r->cw][r->pid] = e->fk_gen;
    }
    pthread_mutex_unlock(&f->mu);
  }
  if (g) {
    /* OAI's guards: no ACK, no HARQ write, barrier join only */
    __atomic_add_fetch(&f->c.tb_stale_guard, 1, __ATOMIC_RELAXED);
    if (r->fack && ack && dlv && f->ops.deliver_tb) {
      /* the MAC's HARQ write is refused there (occasion check), the PHY process is not touched */
      ue_fab_tb_ind_t ind = {.frame = r->frame, .slot = r->slot, .hfn = r->hfn, .pdu_type = ue_fab_pdu_type(r->rnti_type),
                             .harq_pid = r->pid, .cw = r->cw, .ack = ack, .pdu_length = r->tbs / 8, .pdu = e->pl,
                             .rnti = r->rnti, .fack = 1, .occ_frame = occ / spf, .occ_slot = occ % spf};
      f->ops.deliver_tb(f->ops.ctx, &ind);
      __atomic_add_fetch(&f->c.fack_guard_dlv, 1, __ATOMIC_RELAXED);
    }
  } else {
    if (f->ops.harq_commit) f->ops.harq_commit(f->ops.ctx, r->cw, r->pid, r->frame, r->slot, ack);
    if (f->ops.deliver_tb && dlv) {
      ue_fab_tb_ind_t ind = {.frame = r->frame, .slot = r->slot, .hfn = r->hfn, .pdu_type = ue_fab_pdu_type(r->rnti_type),
                             .harq_pid = r->pid, .cw = r->cw, .ack = ack, .pdu_length = r->tbs / 8,
                             .pdu = ack ? e->pl : NULL, .rnti = r->rnti, .fack = r->fack, .occ_frame = occ / spf,
                             .occ_slot = occ % spf};
      f->ops.deliver_tb(f->ops.ctx, &ind);
    }
    __atomic_add_fetch(ack ? &f->c.tb_ack : &f->c.tb_nack, 1, __ATOMIC_RELAXED);
  }
  if (join && f->ops.barrier_join) {
    f->ops.barrier_join(f->ops.ctx, join_idx);
    __atomic_add_fetch(&f->c.barrier_joins, 1, __ATOMIC_RELAXED);
  }
  (void)from_rec;
  return g;
}

/* one finished shadow entry -> exactly one class (ue_fab.h), the timing histograms and the TB log line. Completion
 * thread only (the entry is the head and marked finishing, as for the authority path). */
static void sh_classify(ue_fab_t *f, const pend_t *e)
{
  const int hr = e->have_rec == 1, ho = e->have_oai;
  const char *cls;
  uint32_t *c;
  int bok = -1;
  if (hr && (e->rec.pdu_length != e->r.tbs / 8 || e->rec.pid != (e->r.pid & 31))) {
    c = &f->c.sh_rec_bad; cls = "rec_bad";
  } else if (hr && e->rec.ack && !pl_complete(e, e->rec.pdu_length)) {
    c = &f->c.sh_pl_short; cls = "pl_short";
  } else if (hr && ho) {
    bok = e->rec.ack;
    if (bok && e->oai_ack) {
      const int same = crc_bytes(e->pl, e->rec.pdu_length) == e->oai_crc;
      c = same ? &f->c.sh_eq : &f->c.sh_diff; cls = same ? "eq" : "DIFF";
    } else if (e->oai_ack) {
      c = &f->c.sh_oai_only; cls = "oai_only";
    } else if (bok) {
      c = &f->c.sh_board_only; cls = "board_only";
    } else {
      c = &f->c.sh_both_nack; cls = "both_nack";
    }
  } else if (ho) {
    c = &f->c.sh_no_rec; cls = "no_rec";
  } else if (hr) {
    c = &f->c.sh_no_oai; cls = "no_oai";
  } else {
    c = &f->c.sh_none; cls = "none";
  }
  __atomic_add_fetch(c, 1, __ATOMIC_RELAXED);
  /* the board's TB is complete when its record and (for an ACK) its last payload packet are in */
  int64_t tb = 0;
  if (hr) tb = (e->rec.ack && e->t_pl > e->t_rec) ? e->t_pl : e->t_rec;
  const int64_t tj = e->r.t_job_us, to = ho ? e->t_oai : 0;
  if (tb && to) fh_add(&f->h[UE_FAB_H_DELTA], tb - to);
  if (tb && tj) fh_add(&f->h[UE_FAB_H_BOARD], tb - tj);
  if (to && tj) fh_add(&f->h[UE_FAB_H_OAI], to - tj);
  if (f->shlog)
    fprintf(f->shlog,
            "SH %d.%02d tag %08x cw %d pid %d rnti %04x type %d tbs %u cls %s oai %d board %d C %d cbf %d it %d/%d"
            " t_job %lld board_us %lld oai_us %lld delta_us %lld rsn %d stale %d fc %d ctx %d\n",
            e->r.frame, e->r.slot, e->r.tag, e->r.cw, e->r.pid, e->r.rnti & 0xFFFF, e->r.rnti_type, e->r.tbs, cls,
            ho ? e->oai_ack : -1, hr ? e->rec.ack : -1, hr ? e->rec.C : -1, hr ? e->rec.cb_fails : -1, hr ? e->rec.it_max : -1,
            hr ? e->rec.it_sum : -1, (long long)tj, (long long)(tb && tj ? tb - tj : -1), (long long)(to && tj ? to - tj : -1),
            (long long)(tb && to ? tb - to : 0), hr ? e->rec.reason : -1, hr ? e->rec.stale : -1, hr ? e->rec.front_code : -1,
            hr ? e->rec.ctx : -1);
}

/* one finished registration -> the result hook's copy (ue_fab.h ue_fab_tbres_t) */
static void tbres_fill(const ue_fab_t *f, const pend_t *e, int act, int ack, int guard, int epoch_drop, int64_t now,
                       ue_fab_tbres_t *o)
{
  const ue_fab_tb_reg_t *r = &e->r;
  const int hr = e->have_rec == 1;
  memset(o, 0, sizeof(*o));
  o->tag = r->tag, o->frame = r->frame, o->slot = r->slot, o->hfn = r->hfn, o->cw = r->cw, o->pid = r->pid;
  o->rnti_type = r->rnti_type, o->k1 = r->k1, o->tbs = r->tbs;
  o->act = act, o->ack = ack, o->have_rec = e->have_rec;
  o->rec_ack = hr ? e->rec.ack : -1, o->front_code = hr ? e->rec.front_code : -1, o->reason = hr ? e->rec.reason : -1;
  o->C = hr ? e->rec.C : -1, o->cb_fails = hr ? e->rec.cb_fails : -1, o->it_max = hr ? e->rec.it_max : -1;
  o->it_sum = hr ? e->rec.it_sum : -1, o->stale = hr ? e->rec.stale : -1;
  o->rec_bad = act == 1 && hr && (e->rec.pdu_length != r->tbs / 8 || e->rec.pid != (r->pid & 31));
  o->pl_short = act == 2 && hr;
  o->hl = tb_hostjob_late(f, r);
  o->guard = guard, o->epoch_drop = epoch_drop;
  o->shadow = r->shadow, o->fack = r->fack, o->new_data = r->new_data, o->c6_nore = r->c6_nore;
  o->t_job_us = r->t_job_us, o->deadline_us = r->deadline_us, o->t_rec_us = e->t_rec, o->t_pl_us = e->t_pl, o->t_fin_us = now;
  o->log2_maxh = hr ? e->rec.log2_maxh : -1, o->level = hr ? e->rec.level : 0;
  o->pne_p1c0 = hr ? e->rec.pne_p1c0 : -1, o->pne_p0c1 = hr ? e->rec.pne_p0c1 : -1;
  o->meas = e->mx_have;
  if (e->mx_have) o->m = e->mx;
}
void ue_fab_set_tbres(ue_fab_t *f, ue_fab_tbres_fn fn, void *ctx)
{
  pthread_mutex_lock(&f->mu);
  f->tbres_ctx = ctx;
  __atomic_store_n(&f->tbres, fn, __ATOMIC_RELEASE);
  pthread_mutex_unlock(&f->mu);
}

static int poll_tb(ue_fab_t *f, int64_t now)
{
  pthread_mutex_lock(&f->mu);
  if (!f->n) {
    pthread_mutex_unlock(&f->mu);
    return 0;
  }
  pend_t *e = &f->pend[f->head];
  int act = 0; /* 1 deliver record, 2 NACK deadline, 3 NACK immediate, 4 shadow done, 5 voided (never sent) */
  if (e->nojob)
    act = 5;
  else if (e->r.immediate_nack)
    act = 3;
  else if (e->r.shadow) {
    /* a board ACK is complete only with its payload (the record arrives before the payload packets; finishing at the
     * record gave pl_short for ~40 % of the TBs and rec_unknown for their payload packets) */
    if ((e->have_rec == 1 && e->have_oai && (!e->rec.ack || pl_complete(e, e->rec.pdu_length))) || now > e->r.deadline_us)
      act = 4;
  } else if (e->have_rec == 1) {
    const int ack = e->rec.ack;
    if (!ack || pl_complete(e, e->rec.pdu_length)) act = 1;
    else if (now > e->r.deadline_us) act = 2;
  } else if (now > e->r.deadline_us || e->have_rec == -1)
    act = 2;
  if (!act) {
    pthread_mutex_unlock(&f->mu);
    return 0;
  }
  e->finishing = 1;
  mc_take(f, e); /* the entry's measurement record */
  const int epoch = e->epoch;
  int ack = 0, how = 2;
  int guard = 0, fin_ok = 0; /* finish_tb's guard; finish_tb ran (epoch unchanged) */
  if (act == 1) {
    ack = e->rec.ack;
    /* the record must describe this registration: pdu_length = TBS / 8 (OAI's RX_IND rule), same pid */
    if (e->rec.pdu_length != e->r.tbs / 8 || e->rec.pid != (e->r.pid & 31)) {
      f->c.rec_bad++;
      ack = 0;
    }
    how = 1;
    if (f->tb_hl_us > 0) { /* the NACK-rate breakdown (knob on only) */
      const int hl = tb_hostjob_late(f, &e->r);
      if (e->rec.ack) hl ? f->c.tb_rec_ack_hl++ : f->c.tb_rec_ack_ok++;
      else {
        hl ? f->c.tb_rec_nack_hl++ : f->c.tb_rec_nack_ok++;
        if (e->r.slot == 0) f->c.tb_rec_nack_s0++;
        f->c.tb_rec_nack_fc[e->rec.front_code & 15]++;
      }
    }
  } else if (act == 2) {
    f->c.tb_nack_late++;
    const int hl = tb_hostjob_late(f, &e->r);
    if (hl) f->c.tb_late_hostjob++;
    if (e->have_rec == 1) f->c.tb_pl_short++;
    else if (e->have_rec == 0 && !hl) wd_event(f, UE_FAB_ST_PDSCH, UE_FAB_WD_MISSING, now);
    if (e->r.fack) { /* the backstop of an F-ACK TB */
      if (e->have_rec == 1 && e->rec.ack) f->c.fack_pl_lost++;
      else if (e->have_rec == 0) f->c.fack_missing++;
    }
  } else if (act == 3)
    f->c.tb_nack_imm++;
  pthread_mutex_unlock(&f->mu);
  if (act == 2 || act == 3) { /* one ring line per late / immediate NACK (trylock, never waits; outside f->mu) */
    char t[240];
    snprintf(t, sizeof t, "TBLATE act %d frame %d slot %d tag %08x have_rec %d shadow %d t_job %lld deadline %lld now %lld over_us %lld\n", act,
             e->r.frame, e->r.slot, e->r.tag, e->have_rec, e->r.shadow, (long long)e->r.t_job_us, (long long)e->r.deadline_us,
             (long long)now, (long long)(now - e->r.deadline_us));
    lq_put_rt(f, t);
  }

  if (act == 5)
    ; /* voided: no delivery, no join, no comparison */
  else if (act == 4) {
    if (e->have_rec == 1 && e->have_oai) {
      __atomic_add_fetch(&f->c.sh_tb_cmp, 1, __ATOMIC_RELAXED);
      const uint32_t crc = e->rec.ack ? crc_bytes(e->pl, e->rec.pdu_length) : 0;
      if (e->rec.ack != e->oai_ack || crc != e->oai_crc) __atomic_add_fetch(&f->c.sh_tb_diff, 1, __ATOMIC_RELAXED);
    }
    sh_classify(f, e);
  }
  else if (epoch == f->epoch)
  {
    guard = finish_tb(f, e, ack, act == 1);
    fin_ok = 1;
  }
  /* else: OAI resynchronised while this entry was being finished: its barrier was reset, nothing to deliver */
  /* the result record (copied while the entry is still the finishing head; handed over after the unlock) */
  ue_fab_tbres_t res;
  const int want_res = __atomic_load_n(&f->tbres, __ATOMIC_ACQUIRE) != NULL;
  if (want_res)
    tbres_fill(f, e, act, act >= 1 && act <= 3 && fin_ok ? ack : 0, guard, act >= 1 && act <= 3 && !fin_ok, now, &res);

  pthread_mutex_lock(&f->mu);
  if (act != 5) {
    f->done[f->done_i].tag = e->r.tag;
    f->done[f->done_i].how = how;
    f->done[f->done_i].fack = e->r.fack;
    f->done[f->done_i].ack = e->have_rec == 1 ? e->rec.ack : -1;
    f->done[f->done_i].hack = ack;
    f->done[f->done_i].hl = how == 2 && tb_hostjob_late(f, &e->r);
    f->done_i = (f->done_i + 1) % DONE_HIST;
  }
  e->finishing = 0;
  /* the resync may have dropped everything after this entry; this one is the head */
  if (f->n && &f->pend[f->head] == e) {
    f->head = (f->head + 1) % UE_FAB_MAX_PEND;
    f->n--;
  }
  f->c.tb_done++;
  const ue_fab_tbres_fn tbres = f->tbres;
  void *const tbres_ctx = f->tbres_ctx;
  pthread_mutex_unlock(&f->mu);
  if (want_res && tbres)
    tbres(tbres_ctx, &res);
  return 1;
}

/* shadow MEAS classes (ue_fab.h ue_fab_cnt_t shm_*; enum SHM_* above) */
static const char *const shm_names[SHM_N] = {"eq", "DIFF", "diffx", "no_rec", "no_oai", "rec_bad", "none"};

/* the finisher's output (board side) vs OAI's result of the same occasion: every field exact. Returns the
  differing-field mask (bit UE_FAB_MF_*). */
static int meas_cmp(int kind, int bitmap, const u8_fin_out_t *b, uint32_t b_im, const ue_fab_meas_oai_t *o)
{
  int d = 0;
  if (kind == 2) return b_im != o->im_power ? 1 << UE_FAB_MF_IM : 0;
  if (b->rsrp != o->rsrp) d |= 1 << UE_FAB_MF_RSRP;
  if (b->rsrp_dBm != o->rsrp_dBm) d |= 1 << UE_FAB_MF_DBM;
  if (b->ri != o->ri) d |= 1 << UE_FAB_MF_RI;
  if (b->i11 != o->i11 || b->i12 != o->i12 || b->i13 != o->i13 || b->i2 != o->i2) d |= 1 << UE_FAB_MF_PMI;
  if (b->cqi != o->cqi) d |= 1 << UE_FAB_MF_CQI;
  if (b->noise != o->noise) d |= 1 << UE_FAB_MF_NOISE;
  /* the noise OAI feeds the PMI / SINR (CSI-IM power if one was ever measured, else the gap noise) exists only when the
    PMI runs (bitmap bit 3, csi_rx.c:1254-1262); the finisher returns before it for bitmap 1 */
     
  if ((bitmap & 8) && b->noise_used != o->noise_used) d |= 1 << UE_FAB_MF_NUSED;
  if (b->log2_maxh != o->log2_maxh) d |= 1 << UE_FAB_MF_L2MH;
  if (b->sinr != o->sinr) d |= 1 << UE_FAB_MF_SINR;
  return d;
}

/* one SHM line (completion thread; the entry is marked finishing, so its fields are stable) */
static void meas_log(ue_fab_t *f, const fmeas_t *m, int cls, int dmask, int bside, const u8_fin_out_t *b, uint32_t b_im)
{
  if (!f->mlog) return;
  char dl[96] = "", bv[160] = "-", ov[160] = "-";
  for (int i = 0; i < UE_FAB_MF_N; i++)
    if (dmask >> i & 1) snprintf(dl + strlen(dl), sizeof dl - strlen(dl), "%s%s", dl[0] ? "," : "", mf_names[i]);
  if (m->r.kind == 2) {
    if (bside) snprintf(bv, sizeof bv, "%u", b_im);
    if (m->have_oai) snprintf(ov, sizeof ov, "%u", m->oai.im_power);
  } else {
    /* rsrp/dBm/ri/i11.i12.i13.i2/cqi/noise/nused/l2mh/sinr */
    if (bside)
      snprintf(bv, sizeof bv, "%u/%d/%u/%u.%u.%u.%u/%u/%u/%u/%d/%d", b->rsrp, b->rsrp_dBm, b->ri, b->i11, b->i12, b->i13, b->i2, b->cqi,
               b->noise, b->noise_used, b->log2_maxh, b->sinr);
    if (m->have_oai) {
      const ue_fab_meas_oai_t *o = &m->oai;
      snprintf(ov, sizeof ov, "%u/%d/%u/%u.%u.%u.%u/%u/%u/%u/%d/%d", o->rsrp, o->rsrp_dBm, o->ri, o->i11, o->i12, o->i13, o->i2, o->cqi,
               o->noise, o->noise_used, o->log2_maxh, o->sinr);
    }
  }
  const int64_t tj = m->r.t_job_us;
  fprintf(f->mlog, "SHM %d.%d %s res %d bm %d cls %s diff %s b %s o %s gain %d/%s%d rec_us %lld oai_us %lld mdelta_us %lld\n",
          m->r.frame, m->r.slot, m->r.kind == 2 ? "im" : "csi", m->r.kind == 2 ? -1 : m->r.res, m->r.kind == 2 ? 0 : m->r.cfg.bitmap,
          shm_names[cls], dl[0] ? dl : "-", bv, ov, m->r.cfg.rx_gain_term, m->have_oai ? "" : "-", m->have_oai ? m->oai.gain_term : 0,
          (long long)(m->have_rec == 1 && tj ? m->t_rec - tj : -1), (long long)(m->have_oai && tj ? m->t_oai - tj : -1),
          (long long)(m->have_rec == 1 && m->have_oai ? m->t_rec - m->t_oai : 0));
}

/* key -1: the completion thread; else P9 asks for frame << 8 | slot and takes only the queue head, only when it is that occasion's take
   entry with its record in. The rest is one function: m->finishing keeps the two threads apart, the mutex orders fst / im_stale / ls. */
static int poll_meas_by(ue_fab_t *f, int64_t now, int key)
{
  pthread_mutex_lock(&f->mu);
  if (!f->mn || f->meas[f->mhead].finishing) {
    pthread_mutex_unlock(&f->mu);
    return 0;
  }
  fmeas_t *m = &f->meas[f->mhead];
  if (key >= 0 ? !p9_owns(f, m) || m->have_rec != 1 || m->r.frame != key >> 8 || m->r.slot != (key & 0xFF)
               : p9_owns(f, m) && now <= m->r.deadline_us) {
    pthread_mutex_unlock(&f->mu);
    return 0;
  }
  /* authority: the record (or its deadline); shadow: BOTH results (or the shadow wait) - judged only on complete data,
    decided under the writers' mutex */
  /* a registered job that was not sent resolves at once, in order (no record can come; not late) */
  const int ready = m->nojob || (m->r.shadow ? ((m->have_rec != 0 && m->have_oai) || now > m->r.deadline_us)
                                             : (m->have_rec != 0 || now > m->r.deadline_us));
  if (!ready) {
    pthread_mutex_unlock(&f->mu);
    return 0;
  }
  const int have_rec = m->have_rec;
  if (have_rec != 1 && !m->nojob) {
    f->c.meas_late++;
    if (have_rec == 0) wd_event(f, UE_FAB_ST_MEAS, UE_FAB_WD_MISSING, now);
  }
  if (f->p9_fin && m->r.take && !m->r.shadow) f->p9f_n[key < 0]++, f->p9f_late += key >= 0 && now > m->r.deadline_us;
  if (have_rec == 0 && !m->nojob) { /* its record may still come (it then matches this, not rec_unknown) */
    const int j = (int)(f->mgone_i++ % 32u);
    f->mgone[j].epoch = m->epoch, f->mgone[j].frame = m->r.frame, f->mgone[j].slot = m->r.slot, f->mgone[j].kind = m->r.kind;
    f->mgone[j].res = m->r.res;
  }
  m->finishing = 1; /* from here the writers skip it; the completion thread works without the mutex */
  pthread_mutex_unlock(&f->mu);

  /* the finisher runs here, in registration order (CSI-IM before the CSI-RS of the slot, as OAI's pdsch_processing),
     for authority AND shadow entries: its CSI-IM state must follow every board CSI-IM record, as OAI's does */
  int parsed = 0, im_crash = 0, gain_chg = 0;
  u8_fin_out_t o;
  memset(&o, 0, sizeof o);
  uint32_t b_im = 0;
  if (have_rec == 1 && f->fin_set) {
    if (m->r.kind == 2) {
      u8_im_rec_in_t im;
      if (ue_fab_parse_u8im(m->w, m->nw, &im)) parsed = -1;
      else {
        im_crash = f->fin.fin_im(&f->fst, &im, U8_FIN_OAI);
        b_im = f->fst.im_power;
        parsed = 1;
      }
    } else {
      u8_fin_cfg_t cfg = m->r.cfg;
      /* shadow: the RX gain term is a host input of the finisher, not a board result: use the one OAI's dBm used */
      if (m->r.shadow && m->have_oai && cfg.rx_gain_term != m->oai.gain_term) {
        gain_chg = 1;
        cfg.rx_gain_term = m->oai.gain_term;
      }
      u8_csi_rec_in_t r;
      if (ue_fab_parse_u8csi(m->w, m->nw, &cfg, &r, f->ls)) parsed = -1;
      else {
        f->fin.fin_csi(&f->fst, &cfg, &r, U8_FIN_OAI, &o);
        parsed = 1;
      }
    }
  } else if (have_rec == 1)
    parsed = -1; /* no finisher */
  /* the finisher's CSI-IM state follows OAI's only while every CSI-IM record reaches it (OAI's
    interference_plus_noise_power is per UE and never cleared): a CSI-IM entry without a usable record makes it
    stale until the next good one (completion thread only) */
  if (m->r.kind == 2) f->im_stale = !(parsed == 1 && !im_crash);

  int cls = -1, dmask = 0;
  int mt = -1; /* take entry -> status */
  if (m->r.take && !m->r.shadow) {
    mt = m->nojob ? UE_FAB_MT_NOJOB : have_rec == 0 ? UE_FAB_MT_MISSING : have_rec == -1 ? UE_FAB_MT_LATE
       : (parsed != 1 || (m->r.kind == 2 && im_crash) || (m->r.kind == 1 && o.oai_crash)) ? UE_FAB_MT_BAD
       : (m->r.kind == 1 && (m->r.cfg.bitmap & 8) && f->im_stale) ? UE_FAB_MT_IMSTALE : UE_FAB_MT_OK;
  } else if (m->nojob) {
    /* shadow entry whose job was not sent: no class */
  } else if (!m->r.shadow) {
    if (parsed == 1 && m->r.kind == 1 && m->r.cfg.bitmap != 0 && f->ops.deliver_meas) { /* csi_rx.c: no TRS measurement to the MAC */
      pthread_mutex_lock(&f->mu);
      const int same_epoch = m->epoch == f->epoch;
      pthread_mutex_unlock(&f->mu);
      if (same_epoch) {
        fapi_nr_l1_measurements_t l1;
        ue_fab_meas_fill(&o, f->fin.gNB_index, f->fin.Nid_cell, &l1);
        f->ops.deliver_meas(f->ops.ctx, m->r.frame, m->r.slot, m->r.hfn, &l1);
      }
    }
  } else {
    if (parsed == -1) cls = SHM_REC_BAD;
    else if (parsed == 1 && m->have_oai) {
      dmask = meas_cmp(m->r.kind, m->r.cfg.bitmap, &o, b_im, &m->oai);
      cls = !dmask ? SHM_EQ : (dmask & ((1 << UE_FAB_MF_NREPORT) - 1)) ? SHM_DIFF : SHM_DIFFX;
    } else if (parsed == 1) cls = SHM_NO_OAI;
    else if (m->have_oai) cls = SHM_NO_REC;
    else cls = SHM_NONE;
    meas_log(f, m, cls, dmask, parsed == 1, &o, b_im);
    if (m->have_rec == 1 && m->have_oai) fh_add(&f->h[UE_FAB_H_MDELTA], m->t_rec - m->t_oai);
    if (m->have_rec == 1 && m->r.t_job_us) fh_add(&f->h[UE_FAB_H_MBOARD], m->t_rec - m->r.t_job_us);
  }

  pthread_mutex_lock(&f->mu);
  if (parsed == -1 && f->fin_set) f->c.rec_bad++;
  if (im_crash) f->c.meas_im_crash++;
  if (gain_chg) f->c.shm_gain_chg++;
  if (cls >= 0) shm_count(f, cls, dmask);
  if (mt >= 0) {
    if (m->r.t_job_us) fh_add(&f->h[UE_FAB_H_MRES], now - m->r.t_job_us);
    if (m->abandoned) f->c.mt_late_res++; /* P9 gave up before this was ready (counted mt_fb WAIT there) */
    else
    {
      mres_t *mr = NULL;
      for (int i = 0; i < MRES_N && !mr; i++)
        if (!f->mres[i].used) mr = &f->mres[i];
      if (!mr) { /* full (P9 never asked for 32 results): the oldest goes */
        mr = &f->mres[0];
        for (int i = 1; i < MRES_N; i++)
          if (f->mres[i].res.t_res < mr->res.t_res) mr = &f->mres[i];
        f->c.mt_untaken++;
      }
      mr->used = 1;
      mr->taken = 0;
      mr->epoch = m->epoch;
      mr->r = m->r;
      mr->res = (ue_fab_meas_res_t){.status = mt, .kind = m->r.kind, .res = m->r.kind == 1 ? m->r.res : -1,
                                    .bitmap = m->r.cfg.bitmap, .audit = m->r.audit, .gain_term = m->r.cfg.rx_gain_term,
                                    .o = o, .im_power = b_im, .t_job = m->r.t_job_us, .t_rec = have_rec == 1 ? m->t_rec : 0,
                                    .t_res = now, .deadline_us = m->r.deadline_us};
      mr->res.o.interp = NULL;
    }
  }
  m->finishing = 0;
  if (f->mn && &f->meas[f->mhead] == m) {
    f->mhead = (f->mhead + 1) % UE_FAB_MAX_MEAS;
    f->mn--;
  }
  f->c.meas_done++;
  pthread_mutex_unlock(&f->mu);
  return 1;
}

static int poll_meas(ue_fab_t *f, int64_t now) { return poll_meas_by(f, now, -1); }
void ue_fab_set_p9fin(ue_fab_t *f, int on)
{
  pthread_mutex_lock(&f->mu);
  f->p9_fin = on != 0;
  pthread_mutex_unlock(&f->mu);
}
int ue_fab_meas_fin(ue_fab_t *f, int frame, int slot, int64_t now_us)
{
  return f->p9_fin ? poll_meas_by(f, now_us, frame << 8 | (slot & 0xFF)) : 0;
}

static void mres_purge(ue_fab_t *f, int64_t now)
{
  pthread_mutex_lock(&f->mu);
  for (int i = 0; i < MRES_N; i++) {
    mres_t *mr = &f->mres[i];
    if (!mr->used || now - mr->res.t_res <= MRES_KEEP_US) continue;
    if (!mr->taken) f->c.mt_untaken++;
    else {
      shm_count(f, SHM_NO_OAI, 0);
      f->c.mt_audit++;
      fmeas_t m;
      memset(&m, 0, sizeof m);
      m.r = mr->r;
      m.have_rec = 1;
      m.t_rec = mr->res.t_rec;
      meas_log(f, &m, SHM_NO_OAI, 0, 1, &mr->res.o, mr->res.im_power);
    }
    mr->used = 0;
  }
  pthread_mutex_unlock(&f->mu);
}

int ue_fab_poll(ue_fab_t *f, int64_t now_us)
{
  int n = 0, k;
  mres_purge(f, now_us);
  do {
    k = poll_tb(f, now_us);
    k += poll_meas(f, now_us);
    n += k;
  } while (k);
  return n;
}

/* the earliest time (us) at which ue_fab_poll can act with no new event: a head's deadline + 1 (poll_tb / poll_meas
  act on now > deadline), a MEAS result's purge (now - t_res > MRES_KEEP_US). INT64_MAX: nothing timed pending. A
  head that is ready now gives a time <= its deadline + 1 as well: the caller polls at once when due <= now. */
int64_t ue_fab_next_due(ue_fab_t *f)
{
  int64_t due = INT64_MAX;
  pthread_mutex_lock(&f->mu);
  if (head_ready_locked(f)) due = 0;
  if (f->n) {
    const pend_t *e = &f->pend[f->head];
    if (!e->finishing && e->r.deadline_us + 1 < due) due = e->r.deadline_us + 1;
  }
  if (f->mn) {
    const fmeas_t *m = &f->meas[f->mhead];
    if (!m->finishing && m->r.deadline_us + 1 < due) due = m->r.deadline_us + 1;
  }
  for (int i = 0; i < MRES_N; i++)
    if (f->mres[i].used && f->mres[i].res.t_res + MRES_KEEP_US + 1 < due) due = f->mres[i].res.t_res + MRES_KEEP_US + 1;
  pthread_mutex_unlock(&f->mu);
  return due;
}

/* ------------------------------------------------------------------ summary line */
int ue_fab_summary(const ue_fab_t *f, char *out, int n)
{
  const ue_fab_cnt_t *c = &f->c;
  int k = snprintf(out, n,
                   "mask=%d shadow=%d epoch=%d tb_reg=%u tb_done=%u tb_ack=%u tb_nack=%u tb_nack_late=%u tb_nack_imm=%u"
                   " tb_rec_late=%u tb_stale_guard=%u tb_pl_short=%u tb_fallback=%u tb_board=%u tb_sw=%u tb_epoch_drop=%u"
                   " rec_dup=%u rec_unknown=%u rec_old_epoch=%u rec_bad=%u rec_u5meas=%u rec_eos=%u barrier_joins=%u"
                   " meas_reg=%u meas_done=%u meas_late=%u meas_rec_late=%u dci_slots=%u dci_recs=%u dci_late=%u dci_missing=%u"
                   " ul_stat=%u ul_late=%u ul_rej=%u ul_missing=%u resync=%u auto_off=%u/%u/%u/%u wd=%u/%u/%u/%u pend_full=%u"
                   " sh_cmp=%u sh_diff_any=%u sh_eq=%u sh_DIFF=%u sh_oai_only=%u sh_board_only=%u sh_both_nack=%u sh_pl_short=%u"
                   " sh_rec_bad=%u sh_no_rec=%u sh_no_oai=%u sh_none=%u",
                   f->mask, f->shadow, f->epoch, c->tb_reg, c->tb_done, c->tb_ack, c->tb_nack, c->tb_nack_late, c->tb_nack_imm,
                   c->tb_rec_late, c->tb_stale_guard, c->tb_pl_short, c->tb_fallback, c->tb_board, c->tb_sw, c->tb_epoch_drop,
                   c->rec_dup, c->rec_unknown, c->rec_old_epoch, c->rec_bad, c->rec_u5meas, c->rec_eos, c->barrier_joins,
                   c->meas_reg, c->meas_done, c->meas_late, c->meas_rec_late, c->dci_slots, c->dci_recs, c->dci_late,
                   c->dci_missing, c->ul_stat, c->ul_late, c->ul_rej, c->ul_missing, c->resync, c->auto_off[0], c->auto_off[1],
                   c->auto_off[2], c->auto_off[3], c->wd_events[0], c->wd_events[1], c->wd_events[2], c->wd_events[3],
                   c->pend_full, c->sh_tb_cmp, c->sh_tb_diff, c->sh_eq, c->sh_diff, c->sh_oai_only, c->sh_board_only,
                   c->sh_both_nack, c->sh_pl_short, c->sh_rec_bad, c->sh_no_rec, c->sh_no_oai, c->sh_none);
  if (k < n)
    k += snprintf(out + k, n - k, " dci_fc_miss=%u dci_fc_late=%u dci_fc_step=%u dci_fc_zf=%u", c->dci_fc_miss, c->dci_fc_late,
                  c->dci_fc_step, c->dci_fc_zf);
  if (k < n)
    k += snprintf(out + k, n - k, " tb_unsent=%u tb_unsent_late=%u", c->tb_unsent, c->tb_unsent_late);
  if (k < n && ue_fab_tag_split) /* only with the R5 tag split (the line of any other run is unchanged) */
    k += snprintf(out + k, n - k, " r5early=%u/%u/%u/%u r5e_void=%u/%u meas_rec_after=%u", f->r5e_stash, f->r5e_pl, f->r5e_join,
                  f->r5e_drop, f->r5e_void[0], f->r5e_void[1], f->meas_rec_after); /* voids (nodci / oai), MEAS after */
  if (k < n && f->tb_hl_us > 0) /* only with the knob on (the line of a knob-off run is unchanged) */
  {
    k += snprintf(out + k, n - k, " tb_hl_us=%d tb_late_hostjob=%u tb_rec=ack:%u/%u,nack:%u/%u,nack_s0:%u,nack_fc:", f->tb_hl_us,
                  c->tb_late_hostjob, c->tb_rec_ack_ok, c->tb_rec_ack_hl, c->tb_rec_nack_ok, c->tb_rec_nack_hl, c->tb_rec_nack_s0);
    for (int i = 0; i < 16 && k < n; i++) k += snprintf(out + k, n - k, "%s%u", i ? "/" : "", c->tb_rec_nack_fc[i]);
  }
  if (k < n && f->p9_fin) /* only with the knob on (the line of a knob-off run is unchanged) */
    k += snprintf(out + k, n - k, " p9fin=%u/%u/%u", f->p9f_n[0], f->p9f_n[1], f->p9f_late);
  if (k < n && f->mu_pi) /* only with the knob on (the line of a knob-off run is unchanged) */
    k += snprintf(out + k, n - k, " mu_pi=%d", f->mu_pi);
  if (k < n && f->wd_hold) /* only with the knob on (the line of a knob-off run is unchanged); order pdsch/meas/ul/pdcch */
    k += snprintf(out + k, n - k, " wd_hold=%d hold_ep=%u/%u/%u/%u hold_req=%u/%u/%u/%u", f->wd_hold, c->wd_hold_ep[0], c->wd_hold_ep[1],
                  c->wd_hold_ep[2], c->wd_hold_ep[3], c->wd_hold_req[0], c->wd_hold_req[1], c->wd_hold_req[2], c->wd_hold_req[3]);
  if (k < n && f->fack_seen) /* only once F-ACK was on (the line of an F-ACK-off run is unchanged) */
    k += snprintf(out + k, n - k,
                  " fack=%d fack_reg=%u fack_join_skip=%u fack_dedup=%u fack_missing=%u fack_rec_after=%u fack_pl_lost=%u"
                  " fack_lk=%u/%u/%u fack_uci_sent=%u fack_uci_fmt=%u fack_st=%u/%u/%u/%u/%u/%u/%u/%u fack_st_bad=%u"
                  " fack_bits=ack:%u,nack:%u,dflt:%u,idmm:%u,const:%u fack_cons_bad=%u fack_cons_strict=%u fack_cons_unk=%u fack_cons_recbad=%u"
                  " fack_guard_dlv=%u fack_jd_reset=%u fack_jd=%llu/%llu/%llu/%llu/%llu/%llu fack_fork=%llu/%llu",
                  f->fack, c->fack_reg, c->fack_join_skip, c->fack_dedup, c->fack_missing, c->fack_rec_after, c->fack_pl_lost,
                  c->fack_lk_pend, c->fack_lk_done, c->fack_lk_none, c->fack_uci_sent, c->fack_uci_fmt, c->fack_st[0],
                  c->fack_st[1], c->fack_st[2], c->fack_st[3], c->fack_st[4], c->fack_st[5], c->fack_st[6], c->fack_st[7],
                  c->fack_st_bad, c->fack_b_ack, c->fack_b_nack, c->fack_b_dflt, c->fack_b_idmm, c->fack_b_const,
                  c->fack_cons_bad, c->fack_cons_strict, c->fack_cons_unk, c->fack_cons_recbad, c->fack_guard_dlv, c->fack_jd_reset,
                  (unsigned long long)f->fk_jd_sum[0], (unsigned long long)f->fk_jd_sum[1], (unsigned long long)f->fk_jd_sum[2],
                  (unsigned long long)f->fk_jd_sum[3], (unsigned long long)f->fk_jd_sum[4], (unsigned long long)f->fk_jd_sum[5],
                  (unsigned long long)f->fk_jd_sum[6], (unsigned long long)f->fk_jd_sum[7]);
  if (k < n && f->b6d_build > 0) /* only with the K1/K2 split on */
    k += snprintf(out + k, n - k, " b6d_build=%d b6d_join_skip=%u", f->b6d_build, c->b6d_join_skip);
  /* MEAS shadow classes + the per-field difference counts */
  if (k < n)
    k += snprintf(out + k, n - k,
                  " shm_eq=%u shm_DIFF=%u shm_diffx=%u shm_no_rec=%u shm_no_oai=%u shm_rec_bad=%u shm_none=%u shm_oai_nojob=%u"
                  " shm_oai_dup=%u shm_gain_chg=%u meas_im_crash=%u shmf=",
                  c->shm_eq, c->shm_diff, c->shm_diffx, c->shm_no_rec, c->shm_no_oai, c->shm_rec_bad, c->shm_none,
                  c->shm_oai_nojob, c->shm_oai_dup, c->shm_gain_chg, c->meas_im_crash);
  for (int i = 0; i < UE_FAB_MF_N && k < n; i++) k += snprintf(out + k, n - k, "%s%s:%u", i ? "," : "", mf_names[i], c->shm_f[i]);
  if (k < n)
    k += snprintf(out + k, n - k,
                  " mt_ok=%u mt_fb=%u mt_fb_nojob=%u mt_fb_missing=%u mt_fb_late=%u mt_fb_bad=%u mt_fb_imstale=%u mt_fb_wait=%u"
                  " mt_fb_epoch=%u mt_none=%u meas_unsent=%u mt_untaken=%u mt_late_res=%u mt_audit=%u",
                  c->mt_ok,
                  c->mt_fb[1] + c->mt_fb[2] + c->mt_fb[3] + c->mt_fb[4] + c->mt_fb[5] + c->mt_fb[6] + c->mt_fb[7],
                  c->mt_fb[UE_FAB_MT_NOJOB], c->mt_fb[UE_FAB_MT_MISSING], c->mt_fb[UE_FAB_MT_LATE], c->mt_fb[UE_FAB_MT_BAD],
                  c->mt_fb[UE_FAB_MT_IMSTALE], c->mt_fb[UE_FAB_MT_WAIT], c->mt_fb[UE_FAB_MT_EPOCH], c->mt_none, c->meas_unsent,
                  c->mt_untaken, c->mt_late_res, c->mt_audit);
  /* uplink comparison (UL CRC records) */
  if (k < n)
    k += snprintf(out + k, n - k, " ul_dup=%u ul_crc_rec=%u ul_crc_bad=%u ", c->ul_dup, c->ul_crc_rec, c->ul_crc_bad);
  if (k < n)
    k += ue_ulcrc_summary((ue_ulcrc_cmp_t *)&f->ulcrc, out + k, n - k);
  if (k < n)
    k += snprintf(out + k, (size_t)(n - k), " ul_cover=%u ul_late_cov=%u ul_late_nocov=%u ul_stat_nonote=%u ulcrc_log_drop=%llu", f->ul_cover, f->ul_late_cov,
                  f->ul_late_nocov, f->ul_stat_nonote, (unsigned long long)f->lq_drop);
  if (k < n)
    k += snprintf(out + k, (size_t)(n - k), " ul_auth_board=%u ul_auth_host=%u ul_auth_undec=%u ul_auth_stale=%u ul_nodata_part=%u",
                  f->ul_auth_board, f->ul_auth_host, f->ul_auth_undec, f->ul_auth_stale, f->ul_nodata_part);
  if (k < n)
    k += snprintf(out + k, (size_t)(n - k), " ul_undec_tail=%u ul_undec_intime=%u ul_undec_refused=%u", f->ul_undec_tail, f->ul_undec_intime,
                  f->ul_undec_refused);
  if (k < n)
    k += snprintf(out + k, (size_t)(n - k), " ul_nodata=%u ul_nodata_cov=%u ul_nodata_nocov=%u", f->ul_nodata, f->ul_nodata_cov, f->ul_nodata_nocov);
  static const char *hn[UE_FAB_NH] = {"delta", "board", "oai", "mdelta", "mboard", "mres", "mtake"};
  for (int w = 0; w < UE_FAB_NH && k < n; w++)
    k += snprintf(out + k, n - k, " %s_n=%llu %s_min=%lld %s_p1=%lld %s_p50=%lld %s_p99=%lld %s_p999=%lld %s_max=%lld", hn[w],
                  (unsigned long long)ue_fab_hist_n(f, w), hn[w], (long long)ue_fab_hist_min(f, w), hn[w],
                  (long long)ue_fab_hist_q(f, w, 0.01), hn[w], (long long)ue_fab_hist_q(f, w, 0.5), hn[w],
                  (long long)ue_fab_hist_q(f, w, 0.99), hn[w], (long long)ue_fab_hist_q(f, w, 0.999), hn[w],
                  (long long)ue_fab_hist_max(f, w));
  return k;
}
