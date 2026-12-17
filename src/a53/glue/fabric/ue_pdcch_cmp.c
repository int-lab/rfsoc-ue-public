/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_pdcch_cmp.c: PDCCH comparator of the shadow mode (fabric result against OAI's result): implementation.
 */
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <stdint.h>
#include "ue_pdcch_cmp.h"

#define PC_TAB 16    /* open slots (<= 3 in flight; resync / stalls leave a few more) */
#define PC_HIST 64   /* identities of classed slots (late / duplicate groups) */
#define PC_LOG 512   /* classed slots waiting for pc_drain */
#define PC_HB_US 10
#define PC_HLO_US (-20000)
#define PC_HN 4000

typedef struct {
  int used, mode, sfn, slot, epoch;
  uint32_t tag;
  int unsent, us_cause;
  int have_b, have_o, o_inc;
  ue_fab_dci_slot_t b;
  fapi_nr_dci_indication_t o;
  int64_t t_job, t_T, t_b, t_o;
} pc_ent_t;

typedef struct {
  int mode, cls, sfn, slot, epoch, us_cause, inc_cause, have_b, have_o;
  uint32_t tag, fmask;
  ue_fab_dci_slot_t b;
  fapi_nr_dci_indication_t o;
  int64_t t_job, t_T, t_b, t_o;
} pc_res_t;

typedef struct { uint32_t tag; int cls; } pc_hid_t;

typedef struct {
  uint64_t n[PC_HN + 2];
  uint64_t cnt;
  int64_t min, max;
} pc_hist_t;

struct pc {
  pthread_mutex_t mu;
  int spf;
  pc_ent_t e[PC_TAB];
  pc_hid_t hid[PC_HIST];
  int hid_i;
  pc_res_t *log;
  int log_head, log_n;
  pc_cnt_t c;
  pc_hist_t h[PC_NH];
};

static const char *cls_names[PC_NCLS] = {"eq", "diff", "oai_only", "board_only", "order", "no_rec", "incomplete", "unsent", "no_oai"};
static const char *f_names[PC_NF] = {"ss_type", "coreset_type", "cset_start", "payloadSize", "payload", "pad"};
static const char *us_names[PC_NUS] = {"v", "pg", "hl", "se"};
const char *pc_cls_name(int c) { return c >= 0 && c < PC_NCLS ? cls_names[c] : "?"; }
const char *pc_f_name(int f) { return f >= 0 && f < PC_NF ? f_names[f] : "?"; }

static void h_add(pc_hist_t *h, int64_t v)
{
  const int64_t b = v - PC_HLO_US;
  const int i = b < 0 ? 0 : (b >= (int64_t)PC_HN * PC_HB_US ? PC_HN + 1 : 1 + (int)(b / PC_HB_US));
  h->n[i]++;
  if (!h->cnt || v < h->min) h->min = v;
  if (!h->cnt || v > h->max) h->max = v;
  h->cnt++;
}
static int64_t h_q(const pc_hist_t *h, double q)
{
  if (!h->cnt) return -1;
  const uint64_t want = (uint64_t)(q * (double)h->cnt + 0.999999);
  uint64_t s = 0;
  for (int i = 0; i < PC_HN + 2; i++) {
    s += h->n[i];
    if (s >= want && s) {
      if (i == 0) return h->min;
      if (i == PC_HN + 1) return h->max;
      const int64_t up = PC_HLO_US + (int64_t)i * PC_HB_US;
      return up > h->max ? h->max : up;
    }
  }
  return h->max;
}

pc_t *pc_new(int slots_per_frame)
{
  pc_t *p = calloc(1, sizeof(*p));
  if (!p) return NULL;
  p->log = calloc(PC_LOG, sizeof(pc_res_t));
  if (!p->log) {
    free(p);
    return NULL;
  }
  pthread_mutex_init(&p->mu, NULL);
  p->spf = slots_per_frame > 0 ? slots_per_frame : 20;
  return p;
}
void pc_free(pc_t *p)
{
  if (!p) return;
  pthread_mutex_destroy(&p->mu);
  free(p->log);
  free(p);
}

/* ------------------------------------------------------------------ the comparison (pure) */
static int dkey_eq(const fapi_nr_dci_indication_pdu_t *a, const fapi_nr_dci_indication_pdu_t *b)
{
  return a->rnti == b->rnti && a->n_CCE == b->n_CCE && a->N_CCE == b->N_CCE && a->dci_format == b->dci_format;
}
static uint32_t dfields(const fapi_nr_dci_indication_pdu_t *a, const fapi_nr_dci_indication_pdu_t *b)
{
  uint32_t m = 0;
  if (a->ss_type != b->ss_type) m |= 1u << PC_F_SSTYPE;
  if (a->coreset_type != b->coreset_type) m |= 1u << PC_F_CTYPE;
  if (a->cset_start != b->cset_start) m |= 1u << PC_F_CSET;
  if (a->payloadSize != b->payloadSize) m |= 1u << PC_F_PSIZE;
  const int ps = a->payloadSize;
  for (int by = 0; by < 16; by++) {
    const int lo = 8 * by;
    const uint8_t keep = ps >= lo + 8 ? 0xFF : ps <= lo ? 0x00 : (uint8_t)((1u << (ps - lo)) - 1);
    if ((a->payloadBits[by] & keep) != (b->payloadBits[by] & keep)) m |= 1u << PC_F_PAYLOAD;
    /* bits above payloadSize must be 0 on both sides */
    const int psb = b->payloadSize;
    const uint8_t keepb = psb >= lo + 8 ? 0xFF : psb <= lo ? 0x00 : (uint8_t)((1u << (psb - lo)) - 1);
    if ((a->payloadBits[by] & ~keep) || (b->payloadBits[by] & ~keepb)) m |= 1u << PC_F_PAD;
  }
  return m;
}

/* class of a filled entry (both sides in, job sent); per-DCI counters into c when c != NULL */
static int compare(const pc_ent_t *e, uint32_t *fmask, pc_cnt_t *c)
{
  const fapi_nr_dci_indication_t *o = &e->o, *b = &e->b.ind;
  const int no = o->number_of_dcis > 10 ? 10 : o->number_of_dcis, nb = b->number_of_dcis > 10 ? 10 : b->number_of_dcis;
  int bm[10] = {0}, om[10];
  int diff = 0, oonly = 0, bonly = 0, order = 0;
  uint32_t fm = 0;
  for (int i = 0; i < no; i++) {
    om[i] = -1;
    for (int j = 0; j < nb; j++)
      if (!bm[j] && dkey_eq(&o->dci_list[i], &b->dci_list[j])) {
        bm[j] = 1;
        om[i] = j;
        break;
      }
    if (om[i] < 0) {
      oonly++;
      if (c) c->dci_oai_only++;
      continue;
    }
    if (om[i] != i) order = 1;
    const uint32_t m = dfields(&o->dci_list[i], &b->dci_list[om[i]]);
    if (m) {
      diff++;
      fm |= m;
      if (c) {
        c->dci_diff++;
        for (int f = 0; f < PC_NF; f++)
          if (m >> f & 1) c->f[f]++;
      }
    } else if (c)
      c->dci_eq++;
  }
  for (int j = 0; j < nb; j++)
    if (!bm[j]) {
      bonly++;
      if (c) c->dci_board_only++;
    }
  *fmask = fm;
  if (diff) return PC_DIFF;
  if (oonly) return PC_OAI_ONLY;
  if (bonly) return PC_BOARD_ONLY;
  if (order) return PC_ORDER;
  return PC_EQ;
}

/* classify + leave the table (caller holds the mutex). aged: called from the boundary */
static int finish(pc_t *p, pc_ent_t *e, int aged)
{
  int cls, inc = -1;
  uint32_t fm = 0;
  if (e->unsent) cls = PC_UNSENT;
  else if (!e->have_b) cls = PC_NO_REC;
  else if (!e->have_o) cls = PC_NO_OAI;
  else {
    int flagged = e->b.flags != 0;
    if (e->o_inc) inc = PC_INC_OAI_ZERO;
    else if (flagged) inc = PC_INC_FLAGS;
    cls = inc >= 0 ? PC_INCOMPLETE : compare(e, &fm, &p->c);
  }
  (void)aged;
  p->c.cls[e->mode][cls]++;
  if (cls == PC_UNSENT) p->c.unsent[e->us_cause]++;
  if (cls == PC_INCOMPLETE) p->c.inc[inc]++;
  if (e->have_b && e->t_job) h_add(&p->h[PC_H_REC_JOB], e->t_b - e->t_job);
  if (e->have_b && e->t_T) h_add(&p->h[PC_H_REC_T], e->t_b - e->t_T);
  if (e->have_o && e->t_job && !e->unsent) h_add(&p->h[PC_H_OAI_JOB], e->t_o - e->t_job);
  if (e->have_b && e->have_o) h_add(&p->h[PC_H_REC_OAI], e->t_b - e->t_o);
  p->hid[p->hid_i % PC_HIST] = (pc_hid_t){.tag = e->tag, .cls = cls};
  p->hid_i++;
  if (p->log_n < PC_LOG) {
    pc_res_t *r = &p->log[(p->log_head + p->log_n) % PC_LOG];
    *r = (pc_res_t){.mode = e->mode, .cls = cls, .sfn = e->sfn, .slot = e->slot, .epoch = e->epoch, .us_cause = e->us_cause,
                    .inc_cause = inc, .have_b = e->have_b, .have_o = e->have_o, .tag = e->tag, .fmask = fm,
                    .t_job = e->t_job, .t_T = e->t_T, .t_b = e->t_b, .t_o = e->t_o};
    if (e->have_b) r->b = e->b;
    if (e->have_o) r->o = e->o;
    p->log_n++;
  } else
    p->c.log_drop++;
  e->used = 0;
  return cls;
}
/* both sides in (or unsent + OAI in): classify now */
static void try_finish(pc_t *p, pc_ent_t *e)
{
  if (e->unsent ? e->have_o : (e->have_b && e->have_o)) finish(p, e, 0);
}

static pc_ent_t *find_id(pc_t *p, int epoch, int sfn, int slot)
{
  for (int i = 0; i < PC_TAB; i++)
    if (p->e[i].used && p->e[i].epoch == epoch && p->e[i].sfn == sfn && p->e[i].slot == slot) return &p->e[i];
  return NULL;
}

/* ------------------------------------------------------------------ API */
int pc_job(pc_t *p, int mode, int sfn, int slot, uint32_t tag, int64_t t_T_us, int64_t now_us)
{
  pthread_mutex_lock(&p->mu);
  const int ep = (int)(tag >> 24);
  pc_ent_t *e = find_id(p, ep, sfn, slot);
  if (e) { /* a second job for the same slot: the first is replaced (counted reg_dup) */
    e->used = 0;
    p->c.reg_dup++;
  }
  e = NULL;
  for (int i = 0; i < PC_TAB && !e; i++)
    if (!p->e[i].used) e = &p->e[i];
  if (!e) {
    p->c.tab_full++;
    pthread_mutex_unlock(&p->mu);
    return -1;
  }
  memset(e, 0, sizeof(*e));
  e->used = 1;
  e->mode = mode == PC_MODE_AUDIT ? PC_MODE_AUDIT : PC_MODE_SHADOW;
  e->sfn = sfn;
  e->slot = slot;
  e->epoch = ep;
  e->tag = tag;
  e->t_T = t_T_us;
  e->t_job = now_us;
  p->c.reg++;
  pthread_mutex_unlock(&p->mu);
  return 0;
}

void pc_unsent(pc_t *p, uint32_t tag, int cause)
{
  pthread_mutex_lock(&p->mu);
  for (int i = 0; i < PC_TAB; i++)
    if (p->e[i].used && p->e[i].tag == tag) {
      p->e[i].unsent = 1;
      p->e[i].us_cause = cause >= 0 && cause < PC_NUS ? cause : PC_US_SEND;
      try_finish(p, &p->e[i]);
      break;
    }
  pthread_mutex_unlock(&p->mu);
}

int pc_board(pc_t *p, int via_take, const ue_fab_dci_slot_t *d, int64_t now_us)
{
  const int want_mode = via_take ? PC_MODE_AUDIT : PC_MODE_SHADOW;
  const int ep = (int)(d->job_id >> 24);
  pthread_mutex_lock(&p->mu);
  pc_ent_t *e = NULL;
  e = find_id(p, ep, d->sfn, d->slot);
  int took = 0;
  if (e && e->mode == want_mode) {
    if (e->tag != d->job_id) {
      p->c.rec_stray++;
      took = 1;
    } else
    if (e->unsent) /* the host counted this job as not sent (a send error after a partial frame): no class change */
      p->c.rec_unsent++, took = 1;
    else
    if (e->have_b)
      p->c.rec_dup++, took = 1;
    else {
      e->b = *d;
      e->have_b = 1;
      e->t_b = now_us;
      took = 1;
      try_finish(p, e);
    }
  } else if (!e) {
    /* a classed slot of the comparator: late (after no_rec) or a duplicate */
    for (int i = 0; i < PC_HIST && !took; i++)
      if (p->hid[i].tag && p->hid[i].tag == d->job_id) {
        if (p->hid[i].cls == PC_NO_REC) p->c.rec_late++;
        else if (p->hid[i].cls == PC_UNSENT) p->c.rec_unsent++;
        else p->c.rec_dup++;
        took = 1;
      }
    /* the slot is registered (same identity) but its job id is another: a stray group of an older job */
    if (!took)
      for (int i = 0; i < PC_TAB && !took; i++)
        if (p->e[i].used && p->e[i].mode == want_mode && p->e[i].sfn == (int)d->sfn && p->e[i].slot == (int)d->slot) {
          p->c.rec_stray++;
          took = 1;
        }
  }
  pthread_mutex_unlock(&p->mu);
  return took;
}

int pc_oai(pc_t *p, int epoch, int sfn, int slot, const fapi_nr_dci_indication_t *l, int incomplete, int want_reg, int64_t now_us)
{
  pthread_mutex_lock(&p->mu);
  pc_ent_t *e = find_id(p, epoch & 0xFF, sfn, slot);
  int took = 0;
  if (!e) {
    if (want_reg) p->c.oai_unreg++;
  } else if (e->have_o)
    p->c.oai_dup++;
  else {
    e->o = *l;
    if (e->o.number_of_dcis > 10) e->o.number_of_dcis = 10;
    e->o_inc = !!incomplete;
    e->have_o = 1;
    e->t_o = now_us;
    took = 1;
    try_finish(p, e);
  }
  pthread_mutex_unlock(&p->mu);
  return took;
}

int pc_boundary_ex(pc_t *p, int sfn, int slot, int64_t now_us, int64_t reg_after_us, int *n_old)
{
  (void)now_us;
  int nrec = 0, nold = 0;
  pthread_mutex_lock(&p->mu);
  for (int i = 0; i < PC_TAB; i++) {
    pc_ent_t *e = &p->e[i];
    if (!e->used) continue;
    const int age = ((sfn - e->sfn) & 1023) * p->spf + slot - e->slot;
    if (age > 2) {
      const int mode = e->mode;
      const int64_t t_job = e->t_job;
      if (finish(p, e, 1) == PC_NO_REC && mode == PC_MODE_SHADOW) {
        if (t_job >= reg_after_us) nrec++;
        else nold++;
      }
    }
  }
  pthread_mutex_unlock(&p->mu);
  if (n_old) *n_old += nold;
  return nrec;
}
int pc_boundary(pc_t *p, int sfn, int slot, int64_t now_us)
{
  return pc_boundary_ex(p, sfn, slot, now_us, INT64_MIN, NULL);
}

void pc_resync(pc_t *p)
{
  pthread_mutex_lock(&p->mu);
  for (int i = 0; i < PC_TAB; i++)
    if (p->e[i].used) {
      p->e[i].used = 0;
      p->c.epoch_drop++;
    }
  memset(p->hid, 0, sizeof(p->hid));
  pthread_mutex_unlock(&p->mu);
}

static void put_list(FILE *fp, const char *what, int sfn, int slot, const fapi_nr_dci_indication_t *l)
{
  const int n = l->number_of_dcis > 10 ? 10 : l->number_of_dcis;
  for (int i = 0; i < n; i++) {
    const fapi_nr_dci_indication_pdu_t *d = &l->dci_list[i];
    uint64_t lo = 0, hi = 0;
    for (int b = 0; b < 8; b++) {
      lo |= (uint64_t)d->payloadBits[b] << (8 * b);
      hi |= (uint64_t)d->payloadBits[8 + b] << (8 * b);
    }
    fprintf(fp, "%s %d.%02d i %d rnti %04x cce %d L %d fmt %d sst %d ct %d cs %d ps %d pay %016llx%016llx\n", what, sfn, slot, i,
            d->rnti, d->n_CCE, d->N_CCE, (int)d->dci_format, d->ss_type, d->coreset_type, d->cset_start, d->payloadSize,
            (unsigned long long)hi, (unsigned long long)lo);
  }
}

int pc_drain(pc_t *p, FILE *fp, int all)
{
  int lines = 0;
  for (;;) {
    pc_res_t r;
    pthread_mutex_lock(&p->mu);
    if (!p->log_n) {
      pthread_mutex_unlock(&p->mu);
      break;
    }
    r = p->log[p->log_head];
    p->log_head = (p->log_head + 1) % PC_LOG;
    p->log_n--;
    pthread_mutex_unlock(&p->mu);
    if (!fp || (!all && r.cls == PC_EQ)) continue;
    char fl[64] = "-";
    int k = 0;
    for (int f = 0; f < PC_NF; f++)
      if (r.fmask >> f & 1) k += snprintf(fl + k, sizeof fl - k, "%s%s", k ? "," : "", f_names[f]);
    fprintf(fp, "SHP %d.%02d tag %08x mode %s cls %s nb %d no %d flags %d dec %d l2mh %08x rej %08x cut %u diff %s us %s inc %s"
                " rec_T_us %lld rec_job_us %lld oai_job_us %lld rec_oai_us %lld\n",
            r.sfn, r.slot, r.tag, r.mode ? "audit" : "shadow", cls_names[r.cls], r.have_b ? r.b.ndci : -1,
            r.have_o ? r.o.number_of_dcis : -1, r.have_b ? r.b.flags : -1, r.have_b ? r.b.decodes : -1, r.have_b ? r.b.log2_maxh4 : 0,
            r.have_b ? r.b.rej_reason : 0, r.have_b ? r.b.cut : 0, fl, r.cls == PC_UNSENT ? us_names[r.us_cause] : "-",
            r.inc_cause == PC_INC_OAI_ZERO ? "oai_zero" : r.inc_cause == PC_INC_FLAGS ? "flags" : "-",
            (long long)(r.have_b && r.t_T ? r.t_b - r.t_T : -1), (long long)(r.have_b && r.t_job ? r.t_b - r.t_job : -1),
            (long long)(r.have_o && r.t_job ? r.t_o - r.t_job : -1), (long long)(r.have_b && r.have_o ? r.t_b - r.t_o : 0));
    lines++;
    if (r.cls != PC_EQ) {
      if (r.have_b) put_list(fp, "SHPB", r.sfn, r.slot, &r.b.ind);
      if (r.have_o) put_list(fp, "SHPO", r.sfn, r.slot, &r.o);
    }
  }
  return lines;
}

void pc_get_counters(pc_t *p, pc_cnt_t *out)
{
  pthread_mutex_lock(&p->mu);
  *out = p->c;
  out->open = 0;
  for (int i = 0; i < PC_TAB; i++) out->open += !!p->e[i].used;
  pthread_mutex_unlock(&p->mu);
}
int64_t pc_hist_q(pc_t *p, int w, double q)
{
  if (w < 0 || w >= PC_NH) return -1;
  pthread_mutex_lock(&p->mu);
  const int64_t v = h_q(&p->h[w], q);
  pthread_mutex_unlock(&p->mu);
  return v;
}
uint64_t pc_hist_n(pc_t *p, int w) { return w >= 0 && w < PC_NH ? p->h[w].cnt : 0; }
int64_t pc_hist_max(pc_t *p, int w) { return w >= 0 && w < PC_NH && p->h[w].cnt ? p->h[w].max : -1; }

int pc_summary(pc_t *p, char *out, int n)
{
  static const char *hn[PC_NH] = {"rec_T", "rec_job", "oai_job", "rec_oai"};
  pthread_mutex_lock(&p->mu);
  const pc_cnt_t *c = &p->c;
  int open = 0;
  for (int i = 0; i < PC_TAB; i++) open += !!p->e[i].used;
  int k = snprintf(out, n, "pc_reg=%u pc_open=%d", c->reg, open);
  for (int m = 0; m < PC_NMODE; m++)
    for (int i = 0; i < PC_NCLS && k < n; i++) k += snprintf(out + k, n - k, " %s_%s=%u", m ? "pca" : "pc", cls_names[i], c->cls[m][i]);
  if (k < n)
    k += snprintf(out + k, n - k, " pc_unsent_v=%u pc_unsent_pg=%u pc_unsent_hl=%u pc_unsent_se=%u pc_inc_zero=%u pc_inc_flags=%u"
                  " pc_dci_eq=%u pc_dci_diff=%u pc_dci_oai_only=%u pc_dci_board_only=%u", c->unsent[0], c->unsent[1], c->unsent[2],
                  c->unsent[3], c->inc[0], c->inc[1], c->dci_eq, c->dci_diff, c->dci_oai_only, c->dci_board_only);
  for (int f = 0; f < PC_NF && k < n; f++) k += snprintf(out + k, n - k, " pc_f_%s=%u", f_names[f], c->f[f]);
  if (k < n)
    k += snprintf(out + k, n - k, " pc_rec_late=%u pc_rec_dup=%u pc_rec_stray=%u pc_oai_dup=%u pc_oai_unreg=%u pc_epoch_drop=%u"
                  " pc_tab_full=%u pc_log_drop=%u pc_reg_dup=%u pc_rec_unsent=%u", c->rec_late, c->rec_dup, c->rec_stray, c->oai_dup, c->oai_unreg,
                  c->epoch_drop, c->tab_full, c->log_drop, c->reg_dup, c->rec_unsent);
  for (int w = 0; w < PC_NH && k < n; w++)
    k += snprintf(out + k, n - k, " pc_h_%s=%lld/%lld/%lld/%lld(n%llu)", hn[w], (long long)h_q(&p->h[w], 0.5),
                  (long long)h_q(&p->h[w], 0.99), (long long)h_q(&p->h[w], 0.999), (long long)(p->h[w].cnt ? p->h[w].max : -1),
                  (unsigned long long)p->h[w].cnt);
  pthread_mutex_unlock(&p->mu);
  return k < n ? k : n - 1;
}

int pc_judge(const pc_cnt_t *c, int m, uint64_t min_slots, double max_frac, char *why, int n)
{
  uint64_t tot = 0;
  for (int i = 0; i < PC_NCLS; i++) tot += c->cls[m][i];
  static const int zero[] = {PC_DIFF, PC_OAI_ONLY, PC_BOARD_ONLY, PC_ORDER, PC_NO_REC, PC_NO_OAI};
  for (unsigned i = 0; i < sizeof zero / sizeof zero[0]; i++)
    if (c->cls[m][zero[i]]) {
      snprintf(why, n, "%s=%u (must be 0)", cls_names[zero[i]], c->cls[m][zero[i]]);
      return 0;
    }
  if (c->tab_full || c->reg_dup || c->oai_unreg || c->rec_stray) {
    snprintf(why, n, "tab_full=%u reg_dup=%u oai_unreg=%u rec_stray=%u (each must be 0)", c->tab_full, c->reg_dup, c->oai_unreg, c->rec_stray);
    return 0;
  }
  /* every registered slot is in exactly one place: classed (either mode), dropped by a resync, replaced, or still open */
  uint64_t all = 0;
  for (int mm = 0; mm < PC_NMODE; mm++)
    for (int i = 0; i < PC_NCLS; i++) all += c->cls[mm][i];
  if ((uint64_t)c->reg != all + c->epoch_drop + c->reg_dup + c->open) {
    snprintf(why, n, "reg %u != classed %llu + epoch_drop %u + reg_dup %u + open %u", c->reg, (unsigned long long)all, c->epoch_drop,
             c->reg_dup, c->open);
    return 0;
  }
  if (tot < min_slots) {
    snprintf(why, n, "classed slots %llu < %llu", (unsigned long long)tot, (unsigned long long)min_slots);
    return 0;
  }
  if ((double)c->cls[m][PC_INCOMPLETE] > max_frac * (double)tot || (double)c->cls[m][PC_UNSENT] > max_frac * (double)tot) {
    snprintf(why, n, "incomplete %u / unsent %u of %llu slots > %.3f %%", c->cls[m][PC_INCOMPLETE], c->cls[m][PC_UNSENT],
             (unsigned long long)tot, 100.0 * max_frac);
    return 0;
  }
  /* every incomplete / unsent slot has a named cause (the cause arrays count both modes) */
  uint32_t ninc = 0, nus = 0;
  for (int i = 0; i < PC_NINC; i++) ninc += c->inc[i];
  for (int i = 0; i < PC_NUS; i++) nus += c->unsent[i];
  if (ninc != c->cls[0][PC_INCOMPLETE] + c->cls[1][PC_INCOMPLETE] || nus != c->cls[0][PC_UNSENT] + c->cls[1][PC_UNSENT]) {
    snprintf(why, n, "a slot without a named cause (inc %u vs %u, unsent %u vs %u)", ninc,
             c->cls[0][PC_INCOMPLETE] + c->cls[1][PC_INCOMPLETE], nus, c->cls[0][PC_UNSENT] + c->cls[1][PC_UNSENT]);
    return 0;
  }
  snprintf(why, n, "%llu slots: eq %u, incomplete %u, unsent %u", (unsigned long long)tot, c->cls[m][PC_EQ], c->cls[m][PC_INCOMPLETE],
           c->cls[m][PC_UNSENT]);
  return 1;
}
