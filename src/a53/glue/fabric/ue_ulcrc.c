/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_ulcrc.c: Per-symbol uplink CRC comparator of the shadow mode: implementation.
 */
#include "ue_ulcrc.h"
#include <stdio.h>
#include <string.h>

static uint32_t g_tab[8][256];   /* slicing-by-8 (the plugin computes ~18 symbols x 13 kB per 2.5 ms on its TX thread) */
static pthread_once_t g_once = PTHREAD_ONCE_INIT;
static void mk_tab(void)
{
  for (uint32_t i = 0; i < 256; i++) {
    uint32_t c = i;
    for (int k = 0; k < 8; k++)
      c = (c & 1) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    g_tab[0][i] = c;
  }
  for (uint32_t i = 0; i < 256; i++)
    for (int t = 1; t < 8; t++)
      g_tab[t][i] = (g_tab[t - 1][i] >> 8) ^ g_tab[0][g_tab[t - 1][i] & 0xFF];
}
uint32_t ue_ulcrc_update(uint32_t c, const void *p, size_t n)
{
  pthread_once(&g_once, mk_tab);
  const uint8_t *b = p;
  while (n >= 8) {
    const uint32_t lo = c ^ ((uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24);
    const uint32_t hi = (uint32_t)b[4] | (uint32_t)b[5] << 8 | (uint32_t)b[6] << 16 | (uint32_t)b[7] << 24;
    c = g_tab[7][lo & 0xFF] ^ g_tab[6][(lo >> 8) & 0xFF] ^ g_tab[5][(lo >> 16) & 0xFF] ^ g_tab[4][lo >> 24] ^
        g_tab[3][hi & 0xFF] ^ g_tab[2][(hi >> 8) & 0xFF] ^ g_tab[1][(hi >> 16) & 0xFF] ^ g_tab[0][hi >> 24];
    b += 8;
    n -= 8;
  }
  while (n--)
    c = g_tab[0][(c ^ *b++) & 0xFF] ^ (c >> 8);
  return c;
}
uint32_t ue_ulcrc_buf(const void *p, size_t n) { return ~ue_ulcrc_update(0xFFFFFFFFu, p, n); }
uint32_t ue_ulcrc_symbol(const int16_t *row, int n_re)
{
  if (!row || n_re <= 0)
    return 0;
  const int h = n_re / 2;
  uint32_t c = ue_ulcrc_update(0xFFFFFFFFu, row + 2 * h, 4u * h); /* upper segment first, as the packets */
  c = ue_ulcrc_update(c, row, 4u * h);
  return ~c;
}
uint32_t ue_ulcrc_words(const uint32_t *w, int n)
{
  uint32_t c = 0xFFFFFFFFu;
  for (int i = 0; i < n; i++) {
    const uint8_t b[4] = {(uint8_t)w[i], (uint8_t)(w[i] >> 8), (uint8_t)(w[i] >> 16), (uint8_t)(w[i] >> 24)};
    c = ue_ulcrc_update(c, b, 4);
  }
  return ~c;
}
static int16_t gain_q610(int32_t x, int g)
{
  const int64_t y = ((int64_t)x * g + 512) >> 10;
  return y > 32767 ? 32767 : y < -32768 ? -32768 : (int16_t)y;
}
int ue_ulcrc_prach_bins(const uint32_t *xu_row, const uint32_t *ru, int amp, int shift, int k0, int dftlen, int gain, uint32_t *bins)
{
  if (shift < 0 || shift >= 139 || k0 < 0 || k0 >= dftlen || (dftlen != 4096 && dftlen != 2048 && dftlen != 1024))
    return -1;
  memset(bins, 0, sizeof(uint32_t) * dftlen);
  int k = k0, off2 = 0;
  for (int n = 0; n < 139; n++) { /* nr_prach.c:303-320, as ue_prach.cpp MAP */
    const int16_t xr = (int16_t)(xu_row[n] & 0xFFFF), xi = (int16_t)(xu_row[n] >> 16);
    const int16_t rr = (int16_t)(ru[off2] & 0xFFFF), ri = (int16_t)(ru[off2] >> 16);
    const int16_t tr = (int16_t)(((int32_t)xr * amp) >> 15), ti = (int16_t)(((int32_t)xi * amp) >> 15);
    const int16_t pr = (int16_t)(((int64_t)tr * rr - (int64_t)ti * ri) >> 15);
    const int16_t pi = (int16_t)(((int64_t)tr * ri + (int64_t)ti * rr) >> 15);
    bins[k] = (uint16_t)gain_q610(pr, gain) | ((uint32_t)(uint16_t)gain_q610(pi, gain) << 16);
    k = k + 1 == dftlen ? 0 : k + 1;
    off2 = off2 + shift >= 139 ? off2 + shift - 139 : off2 + shift;
  }
  return 0;
}
int ue_ulcrc_parse(uint64_t w0, uint64_t w1, ue_ulcrc_rec_t *r)
{
  if (((w0 >> 31) & 7) != 7 || ((w0 >> 16) & 0x3FF) != 0x3FF)
    return -1;
  r->n_re = (int)(w0 & 0xFFFF);
  r->slot = (int)((w0 >> 26) & 31);
  r->sym = (int)((w0 >> 34) & 15);
  r->zero = (int)((w0 >> 38) & 1);
  r->kind = (int)((w0 >> 39) & 1);
  r->tx = (int)((w0 >> 40) & 1);
  r->held = (int)((w0 >> 41) & 1);
  r->crc = (uint32_t)w1;
  r->stamp = (uint32_t)(w1 >> 32);
  return 0;
}

void ue_ulcrc_init(ue_ulcrc_cmp_t *c, int samples_per_slot)
{
  memset(c, 0, sizeof *c);
  pthread_mutex_init(&c->m, NULL);
  c->age = (uint32_t)samples_per_slot * 40u; /* 2 frames */
  c->sd_min = INT64_MAX;
  c->sd_max = INT64_MIN;
  c->rx2tx = 6;
}
static int32_t sdiff(uint32_t a, uint32_t b) { return (int32_t)(a - b); }
/* the board refused this host symbol's slot as LATE (its UL_STAT verdict 1) */
static int late_slot(ue_ulcrc_cmp_t *c, const ue_ulcrc_ent_t *h)
{
  return c->slot_verdict && h->kind == 0 && h->frame >= 0 && c->slot_verdict(c->ctx, h->frame & 1023, h->slot) == 1;
}
static int nodata_slot(ue_ulcrc_cmp_t *c, const ue_ulcrc_ent_t *h)
{
  return c->slot_verdict && h->kind == 0 && h->frame >= 0 && c->slot_verdict(c->ctx, h->frame & 1023, h->slot) == 5;
}
static void classify(ue_ulcrc_cmp_t *c, ue_ulcrc_ent_t *h, ue_ulcrc_ent_t *b)
{
  int cls;
  if (h && b) {
    const int same = h->crc == b->crc && h->zero == b->zero && (h->zero || h->n_re == b->n_re);
    cls = same ? UE_ULCRC_EQUAL : UE_ULCRC_DIFFER;
    if (!same && b->zero && !h->zero && late_slot(c, h)) { /* a ZERO board symbol in a late-refused slot */
      cls = UE_ULCRC_BOARD_LATE;
      c->board_late++;
    } else if (!same && b->zero && !h->zero && nodata_slot(c, h)) {
      cls = UE_ULCRC_BOARD_NODATA;
      c->board_nodata++;
    } else if (h->kind == 1)
      same ? c->pr_equal++ : c->pr_differ++;
    else
      same ? c->equal++ : c->differ++;
    const int64_t d = sdiff(b->stamp, h->stamp);
    /* the clock slip of this frame, if this is a TX slot < rx2tx (OAI: still the old timing there) */
    const int s = (c->slip_at && h->kind == 0 && h->frame >= 0 && h->slot < c->rx2tx) ? c->slip_at(c->ctx, h->frame & 1023) : 0;
    if (s && h->sym == 0 && c->on_diff) /* one line per slot in the slip window, whatever d (which slots match, which not) */
      c->on_diff(c->ctx, h, b, UE_ULCRC_SLIPW);
    if (d) {
      c->stamp_diff++;
      /* is it the clock slip of this frame, applied by the board from slot 0 and by OAI from slot rx2tx? */
      const int win = s && d == -(int64_t)s, wsign = s && !win && d == (int64_t)s;
      if (win) c->stamp_slip++;
      else if (wsign) c->stamp_slip_sign++;
      else c->stamp_other++;
      if (same && c->on_diff && (c->stamp_diff <= 200000 || !win)) /* each stamp mismatch of an equal symbol, for its cause */
        c->on_diff(c->ctx, h, b, win ? UE_ULCRC_STAMP_SLIP : UE_ULCRC_STAMP);
    }
    if (d < c->sd_min) c->sd_min = d;
    if (d > c->sd_max) c->sd_max = d;
  } else if (h) {
    if (late_slot(c, h)) { /* the board never composed the slot: its job came after D_ul (ue_ul_job verdict 1) */
      cls = UE_ULCRC_BOARD_LATE;
      c->board_late++;
    } else if (nodata_slot(c, h)) {
      cls = UE_ULCRC_BOARD_NODATA;
      c->board_nodata++;
    } else {
      cls = UE_ULCRC_BOARD_MISSING;
      c->board_missing++;
    }
  } else {
    cls = UE_ULCRC_OAI_MISSING;
    c->oai_missing++;
  }
  if (cls != UE_ULCRC_EQUAL && c->on_diff)
    c->on_diff(c->ctx, h, b, cls);
  if (h) h->used = 0;
  if (b) b->used = 0;
}
static int pairs(const ue_ulcrc_ent_t *h, const ue_ulcrc_ent_t *b, uint32_t slot_len)
{
  if (h->kind != b->kind)
    return 0;
  const int32_t d = sdiff(b->stamp, h->stamp);
  if (h->kind == 1) /* PRACH: no slot in the record; one per PRACH occasion: by stamp */
    return d > -(int32_t)slot_len && d < (int32_t)slot_len;
  return h->slot == b->slot && h->sym == b->sym && d > -(int32_t)(10 * slot_len) && d < (int32_t)(10 * slot_len);
}
static void age_out(ue_ulcrc_cmp_t *c)
{
  for (int i = 0; i < UE_ULCRC_N; i++) {
    if (c->host[i].used && sdiff(c->newest, c->host[i].stamp) > (int32_t)c->age)
      classify(c, &c->host[i], NULL);
    if (c->board[i].used && sdiff(c->newest, c->board[i].stamp) > (int32_t)c->age)
      classify(c, NULL, &c->board[i]);
  }
}
static void add(ue_ulcrc_cmp_t *c, ue_ulcrc_ent_t *mine, ue_ulcrc_ent_t *other, const ue_ulcrc_ent_t *e, int is_host)
{
  if (!c->have_newest || sdiff(e->stamp, c->newest) > 0) {
    c->newest = e->stamp;
    c->have_newest = 1;
  }
  const uint32_t sl = c->age / 40u;
  for (int i = 0; i < UE_ULCRC_N; i++)
    if (other[i].used && (is_host ? pairs(e, &other[i], sl) : pairs(&other[i], e, sl))) {
      ue_ulcrc_ent_t t = *e;
      t.used = 1;
      if (is_host) classify(c, &t, &other[i]);
      else classify(c, &other[i], &t);
      age_out(c);
      return;
    }
  int k = -1;
  for (int i = 0; i < UE_ULCRC_N && k < 0; i++)
    if (!mine[i].used)
      k = i;
  if (k < 0) { /* full: the oldest goes as missing */
    c->overflow++;
    k = 0;
    for (int i = 1; i < UE_ULCRC_N; i++)
      if (sdiff(mine[k].stamp, mine[i].stamp) > 0)
        k = i;
    if (is_host) classify(c, &mine[k], NULL);
    else classify(c, NULL, &mine[k]);
  }
  mine[k] = *e;
  mine[k].used = 1;
  age_out(c);
}
void ue_ulcrc_host(ue_ulcrc_cmp_t *c, int kind, int frame, int slot, int sym, uint32_t stamp, int n_re, uint32_t crc, int zero, int64_t t_us)
{
  ue_ulcrc_ent_t e = {.kind = kind, .frame = frame, .slot = slot % 20, .sym = sym, .stamp = stamp, .n_re = zero ? 0 : n_re,
                      .crc = zero ? 0 : crc, .zero = zero, .t_us = t_us};
  pthread_mutex_lock(&c->m);
  c->n_host++;
  add(c, c->host, c->board, &e, 1);
  pthread_mutex_unlock(&c->m);
}
void ue_ulcrc_board(ue_ulcrc_cmp_t *c, const ue_ulcrc_rec_t *r, int64_t t_us)
{
  ue_ulcrc_ent_t e = {.kind = r->kind, .frame = -1, .slot = r->slot, .sym = r->sym, .stamp = r->stamp, .n_re = r->n_re,
                      .crc = r->crc, .zero = r->zero, .t_us = t_us};
  pthread_mutex_lock(&c->m);
  c->n_board++;
  if (!r->tx) c->not_tx++;
  add(c, c->board, c->host, &e, 0);
  pthread_mutex_unlock(&c->m);
}
void ue_ulcrc_flush(ue_ulcrc_cmp_t *c)
{
  pthread_mutex_lock(&c->m);
  for (int i = 0; i < UE_ULCRC_N; i++) {
    if (c->host[i].used) classify(c, &c->host[i], NULL);
    if (c->board[i].used) classify(c, NULL, &c->board[i]);
  }
  pthread_mutex_unlock(&c->m);
}
int ue_ulcrc_summary(ue_ulcrc_cmp_t *c, char *out, int n)
{
  pthread_mutex_lock(&c->m);
  const int k = snprintf(out, (size_t)n,
                         "ulcrc_host=%llu ulcrc_board=%llu ulcrc_equal=%llu ulcrc_differ=%llu ulcrc_board_missing=%llu "
                         "ulcrc_oai_missing=%llu ulcrc_pr_equal=%llu ulcrc_pr_differ=%llu ulcrc_stamp_diff=%llu ulcrc_sd_min=%lld "
                         "ulcrc_sd_max=%lld ulcrc_overflow=%llu ulcrc_not_tx=%llu ulcrc_board_late=%llu ulcrc_board_nodata=%llu ulcrc_stamp_slip=%llu "
                         "ulcrc_stamp_slip_sign=%llu ulcrc_stamp_other=%llu",
                         (unsigned long long)c->n_host, (unsigned long long)c->n_board, (unsigned long long)c->equal,
                         (unsigned long long)c->differ, (unsigned long long)c->board_missing, (unsigned long long)c->oai_missing,
                         (unsigned long long)c->pr_equal, (unsigned long long)c->pr_differ, (unsigned long long)c->stamp_diff,
                         (long long)(c->sd_min == INT64_MAX ? 0 : c->sd_min), (long long)(c->sd_max == INT64_MIN ? 0 : c->sd_max),
                         (unsigned long long)c->overflow, (unsigned long long)c->not_tx, (unsigned long long)c->board_late, (unsigned long long)c->board_nodata,
                         (unsigned long long)c->stamp_slip, (unsigned long long)c->stamp_slip_sign, (unsigned long long)c->stamp_other);
  pthread_mutex_unlock(&c->m);
  return k;
}
