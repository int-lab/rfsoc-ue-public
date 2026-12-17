/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_tab.c: The register-table rows that the host owns, and the messages that load them: implementation.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fp_host.h"
#include "fph_tab.h"

static void own_range(uint8_t *own, int a, int n)
{
  for (int i = 0; i < n; i++)
    own[a + i] = 1;
}
int fph_tab_host(const fp_cfg_t *c, uint32_t t[FPT_WORDS], uint8_t own[FPT_WORDS])
{
  fp_tcfg_t tc;
  fpt_regs_t g;
  memset(&tc, 0, sizeof tc);
  memset(&g, 0, sizeof g);
  fph_frm_off(c, tc.frm_off); /* the SLOT rows' frame offsets: the host's rule on the same tables */
  fpt_pack(c, &tc, &g, t);
  memset(own, 0, FPT_WORDS);
  for (int x = 0; x < FP_N_CTX; x++)
    own_range(own, FPT_CTX(x), 128);
  own[FPT_CRNTI] = own[FPT_MISC] = own[FPT_TBSMAX] = 1;
  own_range(own, FPT_PREC, 4);
  own_range(own, FPT_PCMAX, 8);
  own_range(own, FPT_AP, 16);
  own_range(own, FPT_LC, FP_MAX_LC);
  own_range(own, FPT_SLOT, 20);
  own_range(own, FPT_MROM, 276);
  own[FPH_TAB_GEN_ROW] = 0; /* never a host row (the host's lines and CRC cover only its own rows) */
  int n = 0;
  for (int r = 0; r < FPT_WORDS; r++) {
    if (!own[r])
      t[r] = 0;
    n += own[r];
  }
  return n;
}
int fph_tab_line(const uint32_t *t, const uint8_t *own, int *row, char *buf, int n)
{
  int r = *row;
  while (r < FPT_WORDS && !own[r])
    r++;
  if (r >= FPT_WORDS || n < 32 + 8 * FPH_TAB_RUN) {
    *row = FPT_WORDS;
    return 0;
  }
  int k = snprintf(buf, (size_t)n, "FPTAB first=%d hex=", r);
  int m = 0;
  for (; m < FPH_TAB_RUN && r + m < FPT_WORDS && own[r + m]; m++)
    for (int b = 0; b < 4; b++) /* little-endian bytes, as MEMW */
      k += snprintf(buf + k, (size_t)(n - k), "%02x", (t[r + m] >> (8 * b)) & 0xFFu);
  *row = r + m;
  return k;
}
uint32_t fph_tab_crc(const uint32_t *t, const uint8_t *own)
{
  uint32_t c = 0xFFFFFFFFu;
  for (int r = 0; r < FPT_WORDS; r++)
    if (own[r])
      for (int b = 0; b < 4; b++) {
        c ^= (t[r] >> (8 * b)) & 0xFFu;
        for (int k = 0; k < 8; k++)
          c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
      }
  return ~c;
}
int fph_tab_commit(uint32_t gen, const fp_cfg_t *c, const uint32_t *t, const uint8_t *own, char *buf, int n)
{
  return snprintf(buf, (size_t)n, "FPTAB commit gen=%08x crc=%08x phr_cfg=%d", gen, fph_tab_crc(t, own), c->phr_cfg & 1);
}

static int key_long(const char *rep, const char *key, long *v)
{
  char k[48];
  snprintf(k, sizeof k, " %s=", key);
  const char *q = strstr(rep, k);
  if (!q)
    return 0;
  char *e;
  *v = strtol(q + strlen(k), &e, 10);
  return e != q + strlen(k) && (*e == ' ' || *e == '\0' || *e == '\n' || *e == '\r');
}
int fph_board_parse(const char *rep, fph_board_t *b)
{
  memset(b, 0, sizeof *b);
  long v;
  b->en = key_long(rep, "fpusch_en", &v) ? (int)v : 0;
  b->mode = key_long(rep, "fpusch_mode", &v) ? (int)v : 0;
  b->tab = key_long(rep, "fpusch_tab", &v) && v == 1;
  b->tab_reg = key_long(rep, "fpusch_tab_reg", &v) && v == 1;
  long hi = -1, lo = -1;
  const int h = key_long(rep, "fpusch_stg_hi", &hi), l = key_long(rep, "fpusch_stg_lo", &lo);
  b->rings_ok = h && l && hi >= FPH_RING_MIN && lo >= FPH_RING_MIN && hi <= FPH_RING_MAX && lo <= FPH_RING_MAX && !(hi & 7) && !(lo & 7);
  b->stg_hi = hi > 0 ? (uint32_t)hi : 0, b->stg_lo = lo > 0 ? (uint32_t)lo : 0;
  return b->en == 1 && (b->mode == 2 || b->mode == 3) && b->rings_ok; /* mode 3 (shadow) */
}

/* one table load */
static char g_load_line[700];
const char *fph_tab_last_line(void)
{
  return g_load_line;
}
/* the delta load. The host rows of the last load the daemon ACKNOWLEDGED (in this process) are on the board; a new
  load sends only the lines whose words differ (an RRC reconfiguration changes a few rows: ~2 round trips instead
  of 16, ~45 ms less with the board off at K2 < rx2tx). Safe by construction: the commit's CRC is the daemon's
  read-back of EVERY host row, so a board that does not hold what the host believes (a FAB_RST without keeper, a
  new bitstream, another writer) refuses the commit; the host then sends the full table at once (one retry) - never
  an acknowledgement of rows the board does not hold. */
static uint32_t g_ack_t[FPT_WORDS];
static int g_ack_v;
static uint32_t g_n_skip, g_n_full_retry;
void fph_tab_forget(void)
{
  g_ack_v = 0;
}
void fph_tab_delta_stats(uint32_t *skipped, uint32_t *full_retry)
{
  *skipped = g_n_skip, *full_retry = g_n_full_retry;
}
/* see fph_tab.h */
static int g_pre_on;
void fph_tab_pre_enable(int on)
{
  g_pre_on = on != 0;
}
static int ctl_call(fph_ctl_fn ctl, void *ctx, const char *line, char *rep, int rep_n)
{
  if (!g_pre_on)
    return ctl(ctx, line, rep, rep_n);
  rep[0] = 0;
  const int r = ctl(ctx, line, rep, rep_n);
  return r && strncmp(rep, "ERR", 3) ? r : 0;
}
int fph_tab_preload(fph_ctl_fn ctl, void *ctx, const uint32_t *t_in, int *n_lines, char *rep, int rep_n)
{
  static uint32_t t[FPT_WORDS];
  static uint8_t own[FPT_WORDS];
  fp_cfg_t z;
  *n_lines = 0;
  if (!g_pre_on || g_ack_v)
    return 4;
  memset(&z, 0, sizeof z);
  fph_tab_host(&z, t, own); /* own[]: which rows are the host's (the same for every configuration) */
  for (int r = 0; r < FPT_WORDS; r++)
    t[r] = own[r] ? t_in[r] : 0;
  int row = 0, xp = 0;
  while (fph_tab_line(t, own, &row, g_load_line, (int)sizeof g_load_line) > 0) {
    xp = ctl_call(ctl, ctx, g_load_line, rep, rep_n), (*n_lines)++;
    if (xp || strncmp(rep, "OK", 2))
      return xp ? 2 : strstr(rep, "is armed") ? 3 : 1;
  }
  memcpy(g_ack_t, t, sizeof g_ack_t), g_ack_v = 1; /* each line's OK = the daemon read its rows back */
  return 0;
}
int fph_tab_load(fph_ctl_fn ctl, void *ctx, uint32_t gen, const fp_cfg_t *c, int tab_reg, int *n_lines, char *rep, int rep_n)
{
  static uint32_t t[FPT_WORDS];
  static uint8_t own[FPT_WORDS];
  char *line = g_load_line;
  const int line_n = (int)sizeof g_load_line;
  fph_tab_host(c, t, own);
  int nl = 0, xp = 0, err = 0;
  for (int pass = 0; pass < 2; pass++) {
    const int delta = pass == 0 && g_ack_v;
    int row = 0, r0 = 0;
    xp = 0, err = 0;
    rep[0] = 0;
    while (!err && (r0 = row, fph_tab_line(t, own, &row, line, line_n) > 0)) {
      if (delta && !memcmp(&t[r0], &g_ack_t[r0], (size_t)(row - r0) * 4)) { /* [r0, row): the line's rows (+ skipped non-host
                                                                             rows, 0 in both) */
        g_n_skip++;
        continue;
      }
      xp = ctl_call(ctl, ctx, line, rep, rep_n), err = xp || strncmp(rep, "OK", 2), nl++;
    }
    if (!err) {
      fph_tab_commit(gen, c, t, own, line, line_n);
      char want[40];
      snprintf(want, sizeof want, "OK FPTAB gen=%08x", gen);
      xp = ctl_call(ctl, ctx, line, rep, rep_n), err = xp || strncmp(rep, want, strlen(want));
      if (!err && tab_reg) {
        const char *qg = strstr(rep, " tab_gen=");
        err = !qg || !strncmp(qg + 9, "none", 4) || strtoul(qg + 9, NULL, 16) != fph_gen16(gen);
      }
    }
    if (!err) {
      memcpy(g_ack_t, t, sizeof g_ack_t), g_ack_v = 1;
      break;
    }
    g_ack_v = 0; /* the board's rows are not known any more */
    if (!delta || xp || strstr(rep, "is armed"))
      break; /* a full load failed, no answer, or the board is armed: as before (the glue retries / gives up) */
    g_n_full_retry++; /* the board did not hold the rows the host believed: the whole table now */
  }
  if (n_lines)
    *n_lines = nl;
  if (err && !xp && strstr(rep, "is armed")) /* the daemon refused because ue_ulgrant still has state [8]: transient */
    return 3;
  return !err ? 0 : xp ? 2 : 1;
}
int64_t fph_tab_armed_next(fph_tabwait_t *w, uint32_t gen, int64_t now_us)
{
  if (!w->n || w->gen != gen)
    w->gen = gen, w->first_us = now_us, w->n = 0;
  w->n++;
  if (now_us - w->first_us >= FPH_TAB_ARMED_MAX_US)
    return -1;
  return now_us + FPH_TAB_ARMED_RETRY_US;
}
