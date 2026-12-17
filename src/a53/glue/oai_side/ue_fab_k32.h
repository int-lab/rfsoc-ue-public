/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_k32.h: F-PUSCH host side: loads the fabric's tables before the random access, needed for K2 of 3 or 2.
 */
/* ue_fab_k32.h - K2 3 / 2 on the stand-alone UE: the fabric's tables are on the board BEFORE the random access.
 * Included once by ue_fab.c after ue_fab_c1.h. In plain words: below rx2tx nobody can send a PUSCH until F-PUSCH is
 * armed, and it can only arm once the daemon has written the tables of RRCSetup's configuration. All rows but the
 * C-RNTI's are the same at every attach to the same cell, so: UE_FAB_FP_PRELOAD=<file> (unset / empty = OFF: not one
 * call differs) at rfsoc_fabctl's start (before the PRACH tables: OAI's random access waits for those, 3 s at most)
 * the rows of <file> go to the daemon WITHOUT a commit; after Msg4 the table load is the existing delta load: the
 * lines that differ (the C-RNTI line) + the commit, ~30 ms. At the first acknowledged load of the process the file is
 * (re)written if it differs. Nothing is armable before a commit, and the commit's CRC is the daemon's read-back of
 * every row: a wrong file costs one refused commit and the full table, never a wrong grant.
 * STATS: " k32_ep=<epochs asked early>/<late confirmations that freed the slots before the daemon answered>/<error
 *        answers>"; " k32_pre=<lines sent>/<ms>/<result: 0 done, 1 refused, 2 no answer, 3 armed, 4 not allowed, 5 no
 *        / bad file, 9 off>/<file writes>". */
#ifndef UE_FAB_K32_H
#define UE_FAB_K32_H
#include "fph_k32.h"
static const char *g_k32_file; /* UE_FAB_FP_PRELOAD */
static int g_k32_ep;            /* UE_FAB_FP_EPEARLY */
static atomic_uint g_k32_ep_err;
static unsigned g_k32_pre_n, g_k32_pre_ms, g_k32_pre_rc = 9, g_k32_wr; /* rfsoc_fabctl writes, the STATS line reads */
typedef struct {
  char magic[8]; /* "K32TAB01" */
  uint32_t words, crc;
} k32_hdr_t;
static void k32_init(void)
{
  const char *e = getenv("UE_FAB_FP_PRELOAD");
  g_k32_file = e && *e ? e : NULL;
  fph_tab_pre_enable(g_k32_file != NULL);
  if ((e = getenv("UE_FAB_FP_EPEARLY")) && atoi(e) == 1) {
    g_k32_ep = 1;
    fph_drv_ep_early(1);
    LOG_I(PHY, "[k32] UE_FAB_FP_EPEARLY=1: the next epoch is asked when a disarm goes out; an error answer is retried after 5 ms\n");
  }
  if (g_k32_file)
    LOG_I(PHY, "[k32] UE_FAB_FP_PRELOAD=%s: the fabric's tables go to the board before the random access (no commit); after Msg4 only what differs\n",
          g_k32_file);
}
static int k32_read(uint32_t t[FPT_WORDS], uint8_t own[FPT_WORDS])
{
  k32_hdr_t h;
  static uint32_t z[FPT_WORDS];
  fp_cfg_t c;
  memset(&c, 0, sizeof c);
  fph_tab_host(&c, z, own);
  FILE *f = fopen(g_k32_file, "rb");
  const int ok = f && fread(&h, sizeof h, 1, f) == 1 && !memcmp(h.magic, "K32TAB01", 8) && h.words == FPT_WORDS
                 && fread(t, sizeof *t, FPT_WORDS, f) == FPT_WORDS && fph_tab_crc(t, own) == h.crc;
  if (f)
    fclose(f);
  return ok;
}
/* rfsoc_fabctl's start: the daemon's F-PUSCH set-up is known, nothing of this process is on the board yet */
static void k32_preload(char *rep, int rep_n)
{
  static uint32_t t[FPT_WORDS];
  static uint8_t own[FPT_WORDS];
  if (!g_k32_file || atomic_load(&g_fp_cap) != 1 || !g_fp_tab_cap)
    return;
  if (!k32_read(t, own)) {
    g_k32_pre_rc = 5;
    LOG_I(PHY, "[k32] no usable table file %s: the first load after Msg4 is a full one (it writes the file)\n", g_k32_file);
    return;
  }
  pthread_mutex_lock(&g_fp_mu); /* the rule of every table load: only while the board is off (the session is not even live yet) */
  const int ok = !g_fpd.live && !atomic_load(&g_fp_tabreq_gen) && !atomic_load(&g_fp_stop);
  pthread_mutex_unlock(&g_fp_mu);
  int n = 0;
  const int64_t t0 = now_us();
  const int r = ok ? fph_tab_preload(fp_ctl_cb, NULL, t, &n, rep, rep_n) : 4;
  g_k32_pre_n = (unsigned)n, g_k32_pre_ms = (unsigned)((now_us() - t0) / 1000), g_k32_pre_rc = (unsigned)r;
  if (r == 0)
    LOG_I(PHY, "[k32] pre-load: %d lines in %u ms, no commit; the load after Msg4 sends what differs\n", n, g_k32_pre_ms);
  else
    LOG_W(PHY, "[k32] pre-load stopped (rc %d, line %d '%.50s' -> '%.80s'): the load after Msg4 is a full one\n", r, n, fph_tab_last_line(), rep);
}
/* rfsoc_fabctl: a load was acknowledged; the process's first one = RRCSetup's tables = the next start's pre-load */
static void k32_acked(const fp_cfg_t *c)
{
  static int done;
  static uint32_t t[FPT_WORDS], o[FPT_WORDS];
  static uint8_t own[FPT_WORDS];
  if (!g_k32_file || done)
    return;
  done = 1;
  const int had = k32_read(o, own);
  fph_tab_host(c, t, own);
  t[FPT_CRNTI] = had ? o[FPT_CRNTI] : t[FPT_CRNTI]; /* new at every attach: not a reason to write */
  if (had && !memcmp(o, t, sizeof t))
    return;
  k32_hdr_t h = {.words = FPT_WORDS, .crc = fph_tab_crc(t, own)};
  memcpy(h.magic, "K32TAB01", 8);
  char tmp[300];
  if (snprintf(tmp, sizeof tmp, "%s.tmp", g_k32_file) >= (int)sizeof tmp)
    return;
  FILE *f = fopen(tmp, "wb");
  int ok = f && fwrite(&h, sizeof h, 1, f) == 1 && fwrite(t, sizeof *t, FPT_WORDS, f) == FPT_WORDS;
  if (f && fclose(f))
    ok = 0;
  if (ok && !rename(tmp, g_k32_file))
    g_k32_wr++;
  LOG_I(PHY, "[k32] table file %s %s\n", g_k32_file, g_k32_wr ? "written: the next start pre-loads it" : "NOT written");
}
/* rfsoc_fabctl: the daemon refused / did not answer the epoch's REGW: how long to wait before the next try (us) */
static int k32_ep_retry_us(void)
{
  const unsigned n = atomic_fetch_add(&g_k32_ep_err, 1);
  return g_k32_ep && n % 64 < 20 ? 5000 : 100000;
}
static int k32_stats(char *b, int n)
{
  return g_k32_file || g_k32_ep ? snprintf(b, (size_t)n, " k32_pre=%u/%u/%u/%u k32_ep=%u/%u/%u", g_k32_pre_n, g_k32_pre_ms, g_k32_pre_rc, g_k32_wr,
                                           fph_drv_ep_early_n(0), fph_drv_ep_early_n(1), atomic_load(&g_k32_ep_err)) : 0;
}
#endif
