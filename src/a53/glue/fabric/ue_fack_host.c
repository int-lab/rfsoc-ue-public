/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fack_host.c: Fabric HARQ-ACK (ue_fack), host side: implementation.
 */
/* F-ACK host side: see ue_fack_host.h. Pure C, no OAI dependency. */
#include <string.h>
#include "ue_fack_host.h"

/* ------------------------------------------------------------------ codebook bookkeeping */
void fkh_cb_init(fkh_cb_t *c)
{
  memset(c, 0, sizeof(*c));
  pthread_mutex_init(&c->mu, NULL);
}
void fkh_cb_clear(fkh_cb_t *c)
{
  pthread_mutex_lock(&c->mu);
  memset(c->occ, 0, sizeof(c->occ));
  pthread_mutex_unlock(&c->mu);
}
static fkh_occ_t *occ_of(fkh_cb_t *c, int frame, int slot) { return &c->occ[((frame & 3) * 20 + (slot % 20)) % FKH_NOCC]; }

void fkh_cb_begin(fkh_cb_t *c, int frame, int slot)
{
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->n && (o->frame != frame || o->slot != slot)) c->n_untaken++; /* 40 ms old and never taken by P10 */
  memset(o, 0, sizeof(*o));
  o->used = 1;
  o->frame = frame & 1023;
  o->slot = slot;
  pthread_mutex_unlock(&c->mu);
}
int fkh_cb_pend(fkh_cb_t *c, int frame, int slot, int idx, uint32_t tag, int pdsch_frame, int pdsch_slot, int pid)
{
  int r = -1;
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && !o->closed && o->frame == (frame & 1023) && o->slot == slot) {
    if (o->n >= FKH_NPEND) {
      o->overflow++;
      c->n_overflow++;
    } else {
      o->p[o->n++] = (fkh_pend_t){.idx = idx, .tag = tag, .frame = pdsch_frame & 1023, .slot = pdsch_slot, .pid = pid};
      c->n_pend++;
      r = 0;
    }
  }
  pthread_mutex_unlock(&c->mu);
  return r;
}
void fkh_cb_drop(fkh_cb_t *c, int frame, int slot, int idx)
{
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->frame == (frame & 1023) && o->slot == slot)
    for (int i = 0; i < o->n; i++)
      if (o->p[i].idx == idx) {
        o->p[i] = o->p[--o->n];
        c->n_drop_dup++;
        i--;
      }
  pthread_mutex_unlock(&c->mu);
}
void fkh_cb_end(fkh_cb_t *c, int frame, int slot, int n_harq, int two_tb)
{
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->frame == (frame & 1023) && o->slot == slot) {
    o->closed = 1;
    o->n_harq = n_harq;
    o->two_tb = two_tb;
    /* a position outside the final codebook is dropped: constant NACK */
    for (int i = 0; i < o->n; i++)
      if (o->p[i].idx < 0 || o->p[i].idx >= n_harq) {
        o->p[i] = o->p[--o->n];
        c->n_stale++;
        i--;
      }
  }
  pthread_mutex_unlock(&c->mu);
}
int fkh_cb_take(fkh_cb_t *c, int frame, int slot, fkh_pend_t *out, int cap, int *n_harq_out)
{
  int n = 0;
  *n_harq_out = 0;
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->frame == (frame & 1023) && o->slot == slot) {
    if (o->closed) {
      n = o->n < cap ? o->n : cap;
      memcpy(out, o->p, sizeof(fkh_pend_t) * n);
      *n_harq_out = o->n_harq;
      c->n_taken += n;
    } else if (o->n)
      c->n_stale++; /* begun, never closed (get_downlink_ack returned early): its positions are not trusted */
    o->used = 0;
  }
  pthread_mutex_unlock(&c->mu);
  return n;
}

/* ------------------------------------------------------------------ F0 LUT: TS 38.213 Tables 9.2.3-3/4, 9.2.5-1/2
   in OAI's order (index = the payload value OAI passes, ack_payload = reverse_bits(o_ACK)); = get_pucch0_mcs */
int fkh_f0_mcs(int n_harq, int n_sr, int ack_payload, int sr_payload)
{
  static const int h1[2] = {0, 6}, h2[4] = {0, 3, 9, 6}, s1[2] = {3, 9}, s2[4] = {1, 4, 10, 7};
  if (n_sr == 0 || sr_payload == 0)
    return n_harq == 1 ? h1[ack_payload & 1] : h2[ack_payload & 3];
  if (sr_payload == 1) {
    if (n_harq == 1) return s1[ack_payload & 1];
    if (n_harq == 2) return s2[ack_payload & 3];
  }
  return 0;
}
uint16_t fkh_f0_lut(int n_harq, int n_sr, int sr_payload)
{
  uint16_t l = 0;
  for (int i = 0; i < 4; i++) l |= (uint16_t)((fkh_f0_mcs(n_harq, n_sr, i, sr_payload) & 15) << (4 * i));
  return l;
}

/* ------------------------------------------------------------------ UCI_JOB */
int32_t fkh_off(int s_b, int n_ta_offset, int ta, double fs_hz)
{
  const double k = fs_hz > 0 ? 122.88e6 / fs_hz : 1.0;
  const double o = (double)fkh_sym_start(s_b) - ((double)n_ta_offset + (double)ta) * k;
  return (int32_t)(o < 0 ? o - 0.5 : o + 0.5);
}
static uint64_t fkh_bits(uint64_t w, int hi, int lo) { return (w >> lo) & ((1ull << (hi - lo + 1)) - 1); }
const char *fkh_fmt_name(int code)
{
  static const char *n[] = {"ok", "nb", "s_b", "src", "pos", "pos_dup", "pucch", "off", "bound_bit_set", "field"};
  return code >= 0 && code < (int)(sizeof n / sizeof n[0]) ? n[code] : "?";
}
int fkh_uci_check(const fkh_uci_t *u, int spslot)
{
  if (u->nb < 0 || u->nb > FKH_NB) return FKH_FMT_NB;
  if (u->frame < 0 || u->frame > 1023 || u->slot < 0 || u->slot > 19) return FKH_FMT_FIELD;
  const uint64_t w0 = u->w[0], w1 = u->w[1];
  const int fmt = (int)fkh_bits(w0, 1, 0), S = (int)fkh_bits(w0, 10, 7), L = (int)fkh_bits(w0, 14, 11), nbit = (int)fkh_bits(w0, 33, 29),
            nprb = (int)fkh_bits(w0, 56, 52);
  if (u->s_b != S || S > 13) return FKH_FMT_SB;
  if (fmt > 2 || L < 1 || L > 2 || S + L > 14) return FKH_FMT_PUCCH;
  if (fmt == 0 && nbit > 2) return FKH_FMT_PUCCH;
  if (fmt == 1) return FKH_FMT_PUCCH; /* F1 is always longer than 2 symbols (L >= 4): refused */
  if (fmt == 2 && (nbit < 3 || nbit > 11 || nprb < 1 || nprb > 16)) return FKH_FMT_PUCCH;
  if (spslot > 0 && (u->off < -spslot || u->off >= spslot)) return FKH_FMT_OFF;
  uint32_t seen = 0;
  for (int i = 0; i < u->nb; i++) {
    const fkh_bind_t *b = &u->b[i];
    if (b->src < 0 || b->src > 2) return FKH_FMT_SRC;
    const int lim = fmt == 0 ? 2 : nbit;
    if (b->pos < 0 || b->pos >= lim || b->pos > 15) return FKH_FMT_POS;
    if (seen & (1u << b->pos)) return FKH_FMT_POSDUP;
    seen |= 1u << b->pos;
    if (b->src == FKH_SRC_BOUND && ((w1 >> b->pos) & 1)) return FKH_FMT_BOUNDBIT; /* bound bits must be 0 in the payload */
    if (b->frame < 0 || b->frame > 1023 || b->slot < 0 || b->slot > 19 || b->pid < 0 || b->pid > 31) return FKH_FMT_FIELD;
  }
  return FKH_FMT_OK;
}
int fkh_uci_pack(const fkh_uci_t *u, uint64_t *w, int cap, int spslot)
{
  const int r = fkh_uci_check(u, spslot);
  if (r) return -r;
  if (cap < 5 + u->nb) return -FKH_FMT_NB;
  w[0] = (uint64_t)FKH_UCI_H0 | ((uint64_t)(4 + u->nb) << 8) | ((uint64_t)u->nb << 16) | ((uint64_t)(u->frame & 1023) << 20)
         | ((uint64_t)(u->slot & 31) << 30) | ((uint64_t)(u->s_b & 15) << 35) | ((uint64_t)(u->seq & 0xFFFF) << 39);
  w[1] = (uint64_t)(uint32_t)u->off | ((uint64_t)u->lut << 32);
  w[2] = u->w[0];
  w[3] = u->w[1];
  w[4] = u->w[2];
  for (int i = 0; i < u->nb; i++) {
    const fkh_bind_t *b = &u->b[i];
    w[5 + i] = (uint64_t)b->tag | ((uint64_t)(b->frame & 1023) << 32) | ((uint64_t)(b->slot & 31) << 42)
               | ((uint64_t)(b->pid & 31) << 47) | ((uint64_t)(b->pos & 15) << 52) | ((uint64_t)(b->src & 3) << 56);
  }
  return 5 + u->nb;
}

/* ------------------------------------------------------------------ status records ue_fack 0.4 puts 0xA in w0 [3:0]
  and its verdict in [37:35]. On the UL_STAT path (ue_ulst_mux) the host tells records apart by w0 [33:31]
  (ue_ul_job: verdict 0..4, ue_ulsrc: 5 = no data, 7 = CRC record) - in 0.4's layout those bits are host-seq bits
  [14:12], so an F-ACK record would be read as an ul_job verdict. The 0.5 layout (parsed here, built by
  fkh_st_w0 for the tests / emulator): w0 [3:0] 0xA, [13:4] frame, [18:14] slot, [30:19] host seq [11:0], [33:31]
  6, [36:34] verdict, [47:37] sent payload [10:0], [51:48] sent m_CS, [55:52] nb, [56] 1 (w1 follows)
  w1 = 0.4's w1 unchanged */
int fkh_st_is(uint64_t w0) { return fkh_bits(w0, 3, 0) == 0xA && fkh_bits(w0, 33, 31) == 6; }
int fkh_st_parse(uint64_t w0, uint64_t w1, fkh_st_t *o)
{
  if (!fkh_st_is(w0) || !fkh_bits(w0, 56, 56)) return -1;
  o->frame = (int)fkh_bits(w0, 13, 4);
  o->slot = (int)fkh_bits(w0, 18, 14);
  o->seq = (int)fkh_bits(w0, 30, 19);
  o->verdict = (int)fkh_bits(w0, 36, 34);
  o->payload = (int)fkh_bits(w0, 47, 37);
  o->mcs = (int)fkh_bits(w0, 51, 48);
  o->nb = (int)fkh_bits(w0, 55, 52);
  if (o->slot > 19 || o->nb > FKH_NB) return -1;
  for (int i = 0; i < FKH_NB; i++) o->code[i] = i < o->nb ? (int)fkh_bits(w1, 3 * i + 2, 3 * i) : -1;
  o->margin = (int)fkh_bits(w1, 47, 24);
  o->lateness = (int)fkh_bits(w1, 63, 48);
  return 0;
}
uint64_t fkh_st_w0(const fkh_st_t *s)
{
  return 0xAull | ((uint64_t)(s->frame & 1023) << 4) | ((uint64_t)(s->slot & 31) << 14) | ((uint64_t)(s->seq & 0xFFF) << 19)
         | (6ull << 31) | ((uint64_t)(s->verdict & 7) << 34) | ((uint64_t)(s->payload & 0x7FF) << 37)
         | ((uint64_t)(s->mcs & 15) << 48) | ((uint64_t)(s->nb & 15) << 52) | (1ull << 56);
}
uint64_t fkh_st_w1(const fkh_st_t *s)
{
  uint64_t w = 0;
  for (int i = 0; i < s->nb && i < FKH_NB; i++) w |= (uint64_t)(s->code[i] & 7) << (3 * i);
  return w | ((uint64_t)(s->margin & 0xFFFFFF) << 24) | ((uint64_t)(s->lateness & 0xFFFF) << 48);
}

/* ------------------------------------------------------------------ STATS deltas */
uint32_t fkh_ctr_update(fkh_ctr_t *c, uint32_t v)
{
  uint32_t d = 0;
  if (!c->have) {
    c->have = 1; /* first read: a baseline, no delta */
  } else if (v < c->last) {
    c->resets++; /* lower: a stage reset (or the killed iteration's port), never 2^32 - 1 */
  } else
    d = v - c->last;
  c->last = v;
  c->sum += d;
  return d;
}
