/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_s7.h: F-PUSCH host side: keeps the fabric's uplink armed when a re-configuration changes no table.
 */
/* ue_fab_s7.h  - no second disarm at the attach, and none at an apply that changes no table. Included once by
 * ue_fab.c after ue_fab_c1.h. UE_FAB_FP_LCPRE=<lcid>:<lcg>/...   (unset / empty = OFF) the bearers this cell ends up
 * with, in OAI's priority order, the first one included: for example "1:0/2:0/4:1" (SRB1, SRB2, data). At the first arm
 * OAI knows SRB1 only; the RRCReconfiguration ~0.25 s later adds the rest = two table words. With the switch the
 * missing rows are in the fabric's table from the first arm. A row without data changes nothing in a TB. Only if
 * OAI's own rows are the BEGINNING of the list; UE_FAB_FP_KEEPARM=1                (unset / 0 = OFF) an apply that
 * leaves the tables byte for byte equal keeps the arm (host/fph_s7.h). Disarm as before if: the tables differ, the
 * derivation is not clean, a bearer OAI had is gone, or an RLC bearer was released or re-established since the arm
 * (the fabric may still hold PDUs of the old one: the tables cannot show that). RLC's two functions are counted by
 * the linker's --wrap. */
#ifndef UE_FAB_S7_H
#define UE_FAB_S7_H
#include "fph_s7.h"
static int g_s7_keep, g_s7_npre;
static fp_lc_t g_s7_pre[FP_MAX_LC];
static uint64_t g_s7_real = ~0ull;  /* bit lcid: OAI has this bearer (the latest derivation); under g_fp_mu */
static uint64_t g_s7_held;          /* ... the bearers OAI had in the last pass whose tables were accepted */
static atomic_uint g_s7_rlc;        /* bearers released / re-established (RRC's thread) */
static unsigned g_s7_rlc_seen;
static int s7_parse(const char *e, fp_lc_t o[FP_MAX_LC]) /* number of rows, 0 = none / not usable */
{
  int n = 0;
  memset(o, 0, sizeof(fp_lc_t) * FP_MAX_LC);
  while (e && *e) {
    char *q;
    const long l = strtol(e, &q, 10);
    if (q == e || *q != ':' || l < 1 || l > 32 || n >= FP_MAX_LC)
      return 0;
    e = q + 1;
    const long g = strtol(e, &q, 10);
    if (q == e || (*q && *q != '/') || (*q == '/' && !q[1]) || g < 0 || g > 7)
      return 0;
    for (int i = 0; i < n; i++)
      if (o[i].lcid == l)
        return 0;
    o[n++] = (fp_lc_t){1, (uint8_t)l, (uint8_t)g};
    e = *q ? q + 1 : q;
  }
  return n;
}
static void s7_init(void)
{
  const char *e = getenv("UE_FAB_FP_LCPRE");
  g_s7_npre = s7_parse(e, g_s7_pre);
  if (e && *e && !g_s7_npre)
    LOG_E(PHY, "[s7] UE_FAB_FP_LCPRE=%s is not a list of <lcid>:<lcg>: ignored (the second arm as before)\n", e);
  g_s7_keep = (e = getenv("UE_FAB_FP_KEEPARM")) && atoi(e) == 1;
  fph_s7_on(g_s7_keep);
  if (g_s7_npre || g_s7_keep)
    LOG_I(PHY, "[s7] UE_FAB_FP_LCPRE: %d bearer rows in the tables from the first arm; UE_FAB_FP_KEEPARM=%d: an apply that changes no table %s\n", g_s7_npre, g_s7_keep,
          g_s7_keep ? "keeps the arm" : "disarms as before");
}
/* OAI's rows d->cfg.lc[0..n_lc) -> completed with the missing ones of the list; the rows' mask */
static uint64_t s7_rows(fph_derived_t *d)
{
  uint64_t m = 0;
  for (int i = 0; i < d->n_lc; i++)
    m |= 1ull << (d->cfg.lc[i].lcid & 63);
  if (d->n_lc < 1 || d->n_lc >= g_s7_npre)
    return m;
  for (int i = 0; i < d->n_lc; i++)
    if (d->cfg.lc[i].lcid != g_s7_pre[i].lcid || d->cfg.lc[i].lcg != g_s7_pre[i].lcg)
      return m;
  for (int i = d->n_lc; i < g_s7_npre; i++)
    d->cfg.lc[i] = g_s7_pre[i];
  d->gen = fph_tables_gen(&d->cfg);
  return m;
}
/* fph_derive + the preset rows; every derivation of the glue goes through here (the one for the tables and the arm-time compare) */
static int s7_derive(const NR_UE_MAC_INST_t *mac, int n_rb, fph_derived_t *d)
{
  const int r = fph_derive(mac, n_rb, d);
  if (!r && d->n_lc >= 0)
    g_s7_real = s7_rows(d);
  return r;
}
/* does OAI have this bearer? 0 = its RLC is not asked */
static int s7_has(int lcid)
{
  return !g_s7_npre || (g_s7_real >> (lcid & 63) & 1);
}
static int s7_same(const fp_cfg_t *a, const fp_cfg_t *b) /* byte for byte, c2's inputs excluded (the arm-time compare's rule) */
{
  fp_cfg_t x = *a, y = *b;
  x.p_o_pusch = y.p_o_pusch = 0, x.a_pl = y.a_pl = 0, x.a_nonint = y.a_nonint = 0, x.f_pc = y.f_pc = 0;
  return !memcmp(&x, &y, sizeof x);
}
/* derive now although an apply has been announced (H9's hold)? While armed: yes (fph_s7.h); off: as before */
static int s7_now(void) { return g_s7_keep && fph_s7_armed(&g_fpd); }
/* H5, under g_fp_mu, before the arm-time checks: fresh = g_fp_der was made from the configuration of this seq; clean = the glue's der_ok; tg = the acknowledged tables' gen */
static void s7_verdict(uint64_t seq, int fresh, int clean, uint32_t tg)
{
  if (!g_s7_keep)
    return;
  const unsigned rl = atomic_load(&g_s7_rlc);
  if (!fph_s7_armed(&g_fpd)) { /* nothing staged: what OAI has now is what the next arm starts with */
    g_s7_held = g_s7_real, g_s7_rlc_seen = rl;
    fph_s7_seq(&g_fp_chk, &g_fpd, seq, FPH_S7_CHANGED);
    return;
  }
  const int v = fresh && clean && tg && g_fp_der.gen == tg && atomic_load(&g_fp_tabreq_gen) == tg && s7_same(&g_fp_der.cfg, &g_fp_tabreq)
                    && rl == g_s7_rlc_seen && !(g_s7_held & ~g_s7_real)
                    ? FPH_S7_EQUAL : FPH_S7_CHANGED;
  const uint64_t h0 = g_s7_held;
  if (v == FPH_S7_EQUAL)
    g_s7_held = g_s7_real;
  const uint32_t k0 = fph_s7_n()->kept, c0 = fph_s7_n()->changed;
  fph_s7_seq(&g_fp_chk, &g_fpd, seq, v);
  if (fph_s7_n()->kept != k0)
    LOG_I(PHY, "[s7] a configuration apply, the fabric's tables stay %08x (OAI's bearers %llx): still armed\n", tg, (unsigned long long)g_s7_real);
  else if (fph_s7_n()->changed != c0)
    LOG_I(PHY, "[s7] a configuration apply: tables %08x -> %08x, bearers %llx -> %llx, RLC bearers released / re-established %u: disarm and arm again\n", tg, g_fp_der.gen,
          (unsigned long long)h0, (unsigned long long)g_s7_real, rl - g_s7_rlc_seen);
}
static int s7_stats(char *b, int n)
{
  const fph_s7_t *s = fph_s7_n();
  return g_s7_npre || g_s7_keep ? snprintf(b, (size_t)n, " s7=%d/%d/%u/%u/%u/%u/%u", g_s7_keep, g_s7_npre, s->kept, s->changed, s->st_again, s->st_bad,
                                           atomic_load(&g_s7_rlc)) : 0;
}
void __real_nr_rlc_release_entity(int ue_id, logical_chan_id_t lcid);
void __wrap_nr_rlc_release_entity(int ue_id, logical_chan_id_t lcid);
void __wrap_nr_rlc_release_entity(int ue_id, logical_chan_id_t lcid)
{
  atomic_fetch_add(&g_s7_rlc, 1); /* before: a pass in between must see it */
  __real_nr_rlc_release_entity(ue_id, lcid);
}
void __real_nr_rlc_reestablish_entity(int ue_id, int lcid);
void __wrap_nr_rlc_reestablish_entity(int ue_id, int lcid);
void __wrap_nr_rlc_reestablish_entity(int ue_id, int lcid)
{
  atomic_fetch_add(&g_s7_rlc, 1);
  __real_nr_rlc_reestablish_entity(ue_id, lcid);
}
#endif
