/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fp_host.c: F-PUSCH host side: small interface functions (epochs, staging, state).
 */
#include <string.h>
#include "fp_host.h"
/* c1 [57:48] is unused by the board = reserved, written 0; ta_cur applies to every job the board emits after the c1
  (the host sends c1 in the MAC TX slot in which OAI's TX uses it) */
#define C1_TA_SLOT(c) ((void)(c), (uint64_t)0)
/* c0 [47:32] = gen (the board refuses an arm whose gen is 0 or != its tab_gen: FR_GEN) */
#define C0_GEN(c) ((uint64_t)(c)->gen << 32)
#include "ue_ulgrant.h"
#include <stdio.h>
#include "fph_kmin.h"

static const fp_rfdef_t RFH[RF_N] = {FP_REC_FIELDS};

int fph_stage(uint64_t *w, int cap, int queue, uint8_t epoch, uint16_t seq, const fph_ent_t *e, int n_ent,
              uint8_t lc_rows, const int32_t *lc_base, const fph_ctl_t *c)
{
  if (n_ent < 0 || n_ent > FP_STG_MAX_ENT || (queue & ~1))
    return -1;
  uint32_t pw = 0;
  for (int k = 0; k < n_ent; k++) {
    if (e[k].len < 1 || e[k].len > FP_STG_MAX_LEN || e[k].lcid > 63 || e[k].lcg > 7)
      return -1;
    pw += (e[k].len + 7u) / 8u;
  }
  const int nrows = __builtin_popcount(lc_rows), nb = (nrows + 1) / 2;
  const unsigned ctl = c ? (c->ctl & 15) : 0;
  const int nc = __builtin_popcount(ctl);
  const int n = 2 + nb + nc + n_ent + (int)pw;
  if (n > cap)
    return -1;
  int i = 0;
  w[i++] = (uint64_t)FP_STAGE_MAGIC | (uint64_t)(queue & 1) << 8 | (uint64_t)(n_ent & 0x7F) << 9 | (uint64_t)epoch << 16 |
           (uint64_t)seq << 24 | (uint64_t)(pw & 0xFFFFFF) << 40;
  w[i++] = (uint64_t)lc_rows | (uint64_t)ctl << 8;
  for (int k = 0, r = 0; r < 8; r++)
    if (lc_rows >> r & 1) {
      const uint64_t v = (uint32_t)lc_base[r];
      if (k & 1)
        w[i - 1] |= v << 32;
      else
        w[i++] = v;
      k++;
    }
  if (ctl & 1)
    w[i++] = (uint64_t)(c->arm & 1) | (uint64_t)(c->frame & 1023) << 1 | (uint64_t)(c->slot & 31) << 11 |
             (uint64_t)c->crnti << 16 | C0_GEN(c);
  if (ctl & 2)
    w[i++] = (uint64_t)(c->bsr_per & 1) | (uint64_t)c->bsr_seq << 8 | (uint64_t)(c->phr_pend & 1) << 16 |
             (uint64_t)c->phr_seq << 24 | (uint64_t)(uint16_t)c->ta_cur << 32 | C1_TA_SLOT(c) |
             (uint64_t)(c->inv_all & 1) << 58 | (uint64_t)(c->tat_valid & 1) << 59 | (uint64_t)(c->ndi_reset & 1) << 60;
  if (ctl & 4)
    w[i++] = (uint64_t)(uint8_t)c->p_o_pusch | (uint64_t)(uint16_t)c->a_pl << 8 | (uint64_t)(c->a_nonint & 1) << 24 |
             (uint64_t)(uint8_t)c->f_pc << 32;
  if (ctl & 8)
    w[i++] = (uint64_t)(c->tat_end % 20480) | (uint64_t)(c->tat_inf & 1) << 20;
  for (int k = 0; k < n_ent; k++)
    w[i++] = (uint64_t)e[k].len | (uint64_t)(e[k].lcid & 63) << 16 | (uint64_t)(e[k].lcg & 7) << 22;
  for (int k = 0; k < n_ent; k++) {
    /* the same little-endian words, copied 8 bytes at a time (the byte loop cost ~12 A53 instructions per byte = 0.3 ms
      for a 27-kB pass) */
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "fph_stage: little-endian hosts only"
#endif
    const int full = e[k].len / 8, rest = e[k].len % 8;
    memcpy(&w[i], e[k].bytes, 8 * (size_t)full), i += full;
    if (rest) { /* the last word: the bytes above the entry's end are 0 */
      uint64_t v = 0;
      memcpy(&v, e[k].bytes + 8 * full, (size_t)rest);
      w[i++] = v;
    }
  }
  return i;
}

int fph_rec_parse(const uint64_t *w, int n, fph_rec_t *r)
{
  memset(r, 0, sizeof *r);
  if (n != FP_REC_WORDS)
    return -1;
  for (int f = 0; f < RF_N; f++) {
    const fp_rfdef_t *d = &RFH[f];
    const uint64_t m = d->width >= 64 ? ~0ull : ((1ull << d->width) - 1);
    const uint64_t v = (w[d->word] >> d->lsb) & m;
    if (f == RF_BSR_V)
      r->bsr = v;
    else if (f == RF_CRC)
      r->crc = (uint32_t)v;
    else
      r->v[f] = (uint32_t)v;
  }
  return r->v[RF_MAGIC] == FP_REC_MAGIC ? 0 : -1;
}

const char *fph_rec_name(int f)
{
  return f >= 0 && f < RF_N ? RFH[f].name : "?";
}

/* ---------------------------------------------------------------------------------------------- v0.7: framer table, arming rule */
/* c1 (host/fph_kmin.h): the smallest K2 the gNB can grant; 0 = every entry counts */
static int g_kmin;
void fph_set_kmin(int kmin) { g_kmin = kmin < 0 || kmin > 15 ? 0 : kmin; }
int fph_get_kmin(void) { return g_kmin; }
static int fph_tda_reaches(const fp_cfg_t *c, int s, int k2) /* a TDA with this k2 fits UL slot s (period index) */
{
  if (k2 < g_kmin) return 0;
  for (int x = 0; x < FP_N_CTX; x++) {
    if (!c->ctx[x].valid) continue;
    for (int i = 0; i < c->ctx[x].n_tda; i++) {
      const fp_tda_t *t = &c->ctx[x].tda[i];
      if (!t->valid || t->k2 != k2) continue;
      if (c->ul_slot_type[s] == 1 && t->S < c->s_ul_first) continue;
      return 1;
    }
  }
  return 0;
}
void fph_frm_off(const void *cfgv, uint8_t frm_off[20])
{
  const fp_cfg_t *c = (const fp_cfg_t *)cfgv;
  for (int s = 0; s < 20; s++) {
    frm_off[s] = 0;
    if (!c->ul_slot_type[s]) continue;
    for (int k2 = 1; k2 <= 15; k2++)
      if (c->ul_slot_type[(s + 80 - k2) % 20] != 2 && fph_tda_reaches(c, s, k2)) { frm_off[s] = (uint8_t)k2; break; }
  }
  if (!g_kmin) return;
  /* UL slots no grantable entry reaches (the S slot at m 7 / 6, the U slot at m 5) are decided header-only. Their
    deciding DL slot
    dec = s - k: a PDCCH slot (only those give a slot record), k >= kmin, and strictly before every slot that can grant a LATER UL slot
    (else that PUSCH job would leave first and this slot's job would miss its air time). The smallest such k = the latest decision */
  for (int s = 0; s < 20; s++) {
    if (!c->ul_slot_type[s] || frm_off[s]) continue;
    for (int k = g_kmin; k <= 15 && !frm_off[s]; k++) {
      if (c->ul_slot_type[(s + 80 - k) % 20] == 2) continue;
      int ok = 1;
      for (int u = s + 1; u < s + 40 && ok; u++)
        for (int k2 = 1; c->ul_slot_type[u % 20] && k2 <= 15 && ok; k2++)
          if (c->ul_slot_type[(u + 80 - k2) % 20] != 2 && fph_tda_reaches(c, u % 20, k2) && u - k2 <= s - k) ok = 0;
      if (ok) frm_off[s] = (uint8_t)k;
    }
  }
}
static int order_ok_calc(const void *cfgv, char *why, int why_len)
{
  const fp_cfg_t *c = (const fp_cfg_t *)cfgv;
  uint8_t fo[20];
  fph_frm_off(c, fo);
  if (g_kmin) /* every UL slot has a deciding DL slot, and no slot is decided before an earlier one */
    for (int t = 0; t < 40; t++) {
      if (!c->ul_slot_type[t % 20]) continue;
      if (!fo[t % 20]) {
        if (why) snprintf(why, (size_t)why_len, "UL slot %d: no grant with K2 >= %d reaches it and no DL slot can decide it", t % 20, g_kmin);
        return 0;
      }
      for (int u = t + 1; u < t + 40; u++)
        if (c->ul_slot_type[u % 20] && u - fo[u % 20] < t - fo[t % 20]) {
          if (why) snprintf(why, (size_t)why_len, "UL slot %d is decided before UL slot %d (K2 >= %d)", u % 20, t % 20, g_kmin);
          return 0;
        }
    }
  for (int t = 0; t < 40; t++) {
    if (!c->ul_slot_type[t % 20]) continue;
    const int dec = t - fo[t % 20];
    for (int u = t + 1; u < t + 40; u++) {
      if (!c->ul_slot_type[u % 20]) continue;
      for (int k2 = 1; k2 <= 15; k2++) {
        const int n = u - k2;
        if (c->ul_slot_type[((n % 20) + 20) % 20] == 2 || !fph_tda_reaches(c, u % 20, k2)) continue;
        if (n <= dec) {
          if (why) snprintf(why, (size_t)why_len, "UL slot %d (k2 %d from PDCCH slot %d) can be granted no later than slot %d is decided (%d)",
                            u % 20, k2, ((n % 20) + 20) % 20, t % 20, ((dec % 20) + 20) % 20);
          return 0;
        }
      }
    }
  }
  if (why && why_len) why[0] = 0;
  return 1;
}
/* The driver asks on EVERY uplink pass (fph_drv.c arm_pre -> fph_arm_check), and working it out costs ~364 000 A53
 * instructions (0.3-0.45 ms); the answer changes only when the tables change. Key = every input the rule reads:
 * g_kmin, ul_slot_type[20], s_ul_first, and per context valid / n_tda / tda[0..15] order_ok_calc, fph_frm_off and
 * fph_tda_reaches read nothing
 * else: no other global, no time, no arm state). An entry count above the table's 16 (never made by the derivation; the rule would read past
 * tda[]) is not kept but worked out each time. Compared bytes include padding: a difference there only costs one more calculation.
 * One thread: H5 under g_fp_mu is the only caller in the UE (fph_set_kmin runs once before it); fph_frm_off itself is not cached. */
int fph_arm_order_ok(const void *cfgv, char *why, int why_len)
{
  const fp_cfg_t *c = (const fp_cfg_t *)cfgv;
  typedef struct { int kmin; uint8_t ty[20], sul, v[FP_N_CTX], n[FP_N_CTX]; fp_tda_t t[FP_N_CTX][16]; } okey_t;
  static okey_t k, q;
  static int have, res;
  static char w[160];
  _Static_assert(sizeof c->ul_slot_type == 20 && sizeof c->ctx[0].tda == sizeof q.t[0], "the key holds the whole tables");
  for (int x = 0; x < FP_N_CTX; x++)
    if (c->ctx[x].n_tda > 16)
      return order_ok_calc(cfgv, why, why_len);
  memset(&q, 0, sizeof q);
  q.kmin = g_kmin;
  q.sul = c->s_ul_first;
  memcpy(q.ty, c->ul_slot_type, sizeof q.ty);
  for (int x = 0; x < FP_N_CTX; x++) {
    q.v[x] = c->ctx[x].valid;
    q.n[x] = c->ctx[x].n_tda;
    memcpy(q.t[x], c->ctx[x].tda, sizeof q.t[x]);
  }
  if (!have || memcmp(&k, &q, sizeof k)) {
    res = order_ok_calc(cfgv, w, sizeof w);
    memcpy(&k, &q, sizeof k), have = 1;
  }
  if (why && why_len)
    snprintf(why, (size_t)why_len, "%s", w);
  return res;
}
