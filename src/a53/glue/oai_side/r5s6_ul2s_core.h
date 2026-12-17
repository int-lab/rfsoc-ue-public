/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_ul2s_core.h: Copies OAI's uplink SDUs into the R5's shared memory: OAI-independent core.
 */
/* One caller-held lock around every call.
 *   ul2s_attach  the UL-2 area of the R5's carve-out (r5s6_shm.h) mapped: r5u2 A53 block + header initialised, armed
 *   ul2s_cfg     OAI's LC table (lc_ordered_list order) + PHR configured: published (seqlock) on a change, with a staging drop
 *   ul2s_ref     the slot numbering reference (U of a recent slot)
 *   ul2s_pre     the start of OAI's nr_ue_get_sdu: LCID_buffer_remain per LC row + the PHR / periodic-BSR triggers
 *   ul2s_post    OAI built the TB of TX slot tx_u: its MAC SDUs (parsed out of OAI's MAC PDU) are staged (a COPY of OAI's pull,
 *                P3S), lc_base = remain - staged per row, the ctl published, then ONE pull record (r5s6_pull_t) */
#ifndef R5S6_UL2S_CORE_H
#define R5S6_UL2S_CORE_H
#include <stdint.h>
#include <string.h>
#include "r5u2.h"
#include "r5s6_shm.h"

enum { UL2S_K_ATTACH, UL2S_K_CFG, UL2S_K_DCI, UL2S_K_NDI_DIFF, UL2S_K_PRE, UL2S_K_POST, UL2S_K_NOPRE, UL2S_K_PARSE, UL2S_K_NOROW,
       UL2S_K_PUTFAIL, UL2S_K_RESYNC, UL2S_K_PULLS, UL2S_K_SDUS, UL2S_K_SDU_BYTES, UL2S_K_SLOTS, UL2S_K_MISS, UL2S_K_TORN,
       UL2S_K_FOREIGN, UL2S_K_PUB, UL2S_K_HZ_LAG_MAX, UL2S_K_WIN, UL2S_K_N };
#define UL2S_K_NAMES "attach", "cfg", "dci", "ndi_diff", "pre", "post", "nopre", "parse", "norow", "putfail", "resync", "pulls", \
                     "sdus", "sdu_bytes", "slots", "miss", "torn", "foreign", "pub", "hz_lag_max", "win"

typedef struct {
  uint8_t *m; /* [R5S6_UL2_OFF, + R5S6_MAP_BYTES) of the carve-out */
  r5s6_hdr_t *h;
  r5u2_a53_t *A;
  const r5u2_r5_t *O;
  uint8_t *ring[2];
  r5u2_a53st_t st;
  r5u2_a53ndi_t ndi;
  uint8_t cfg[32];
  uint32_t cfg_gen;
  int have_cfg;
  uint8_t lcid_row[64]; /* lcid -> row + 1 */
  int pre_valid;
  int32_t remain[FP_MAX_LC];
  uint32_t r0[FP_MAX_LC];
  uint8_t excl;
  uint8_t phr_pend, bsr_per;
  uint32_t oai_seen[64], oai_pmask[64], oai_upto;
  uint32_t scan_from;
  int8_t oai_last[R5U2_NPID];
  uint32_t k[UL2S_K_N];
} ul2s_t;

static inline void ul2s_attach(ul2s_t *u, uint8_t *m, uint32_t horizon, uint32_t pid)
{
  memset(u, 0, sizeof *u);
  u->m = m;
  u->h = (r5s6_hdr_t *)(m + (R5S6_HDR_OFF - R5S6_UL2_OFF));
  u->A = (r5u2_a53_t *)(m + (R5S6_A53_OFF - R5S6_UL2_OFF));
  u->O = (const r5u2_r5_t *)(m + (R5S6_R5_OFF - R5S6_UL2_OFF));
  u->ring[0] = m + (R5S6_QHI_OFF - R5S6_UL2_OFF), u->ring[1] = m + (R5S6_QLO_OFF - R5S6_UL2_OFF);
  memset(u->h, 0, sizeof *u->h);
  r5u2_a53_init(&u->st, u->A, R5S6_QHI_BYTES, R5S6_QLO_BYTES, 0);
  r5u2_a53ndi_init(&u->ndi);
  memset(u->oai_last, -1, sizeof u->oai_last);
  u->h->magic = R5S6_HDR_MAGIC, u->h->version = R5S6_VERSION, u->h->bytes = sizeof *u->h, u->h->a53_pid = pid;
  u->h->horizon = horizon;
  r5u2_a53_publish(&u->st, u->A);
  R5U2_DSB();
  R5U2_ST32(u->h->arm, 1u);
  R5U2_DSB();
  u->k[UL2S_K_ATTACH]++;
}
static inline void ul2s_detach(ul2s_t *u)
{
  if (u->h)
    R5U2_ST32(u->h->arm, 0u);
  R5U2_DSB();
}

/* lc[r] = {used, lcid, lcg} in OAI's lc_ordered_list order (priority order) */
static inline void ul2s_cfg(ul2s_t *u, const uint8_t lc[][3], int nlc, int phr_cfg)
{
  uint8_t c[32];
  memset(c, 0, sizeof c);
  for (int r = 0; r < nlc && r < FP_MAX_LC; r++)
    c[3 * r] = lc[r][0], c[3 * r + 1] = lc[r][1], c[3 * r + 2] = lc[r][2];
  c[24] = (uint8_t)(phr_cfg != 0);
  if (u->have_cfg && !memcmp(c, u->cfg, sizeof c))
    return;
  memcpy(u->cfg, c, sizeof c);
  memset(u->lcid_row, 0, sizeof u->lcid_row);
  for (int r = 0; r < FP_MAX_LC; r++)
    if (c[3 * r] && c[3 * r + 1] < 64)
      u->lcid_row[c[3 * r + 1]] = (uint8_t)(r + 1);
  u->cfg_gen++, u->have_cfg = 1;
  r5s6_hdr_t *h = u->h;
  const uint32_t s0 = h->cfg_seq;
  R5U2_ST32(h->cfg_seq, s0 + 1u);
  R5U2_DSB();
  memcpy(h->cfg, c, sizeof c);
  h->cfg_gen = u->cfg_gen;
  h->cfg_chk = r5s6_cfg_chk(c, u->cfg_gen);
  R5U2_DSB();
  R5U2_ST32(h->cfg_seq, s0 + 2u);
  R5U2_DSB();
  /* the R5 re-initialises its state on a new table: the staging restarts after everything staged so far */
  r5u2_a53_stg_drop(&u->st, u->A);
  r5u2_a53_publish(&u->st, u->A);
  u->k[UL2S_K_CFG]++;
}

static inline void ul2s_ref(ul2s_t *u, uint32_t ref_u, uint32_t a20)
{
  r5s6_hdr_t *h = u->h;
  uint32_t s0 = h->ref_seq;
  if (s0 & 1u)
    s0++;
  R5U2_ST32(h->ref_seq, s0 + 1u); /* odd while written */
  R5U2_DSB();
  h->ref_u = ref_u, h->ref_a20 = a20 % 20480u;
  R5U2_DSB();
  R5U2_ST32(h->ref_seq, s0 + 2u); /* even, never 0 */
  R5U2_DSB();
}

static inline void ul2s_dci(ul2s_t *u, uint32_t dl_u, int pid, int ndi, int oai_newdata)
{
  if (pid < 0 || pid >= R5U2_NPID)
    return;
  const int nd = r5u2_a53ndi_dci(&u->ndi, dl_u, pid, ndi & 1);
  if (nd != (oai_newdata != 0))
    u->k[UL2S_K_NDI_DIFF]++;
  const uint32_t ix = dl_u % 64u;
  if (u->oai_seen[ix] != dl_u + 1u)
    u->oai_seen[ix] = dl_u + 1u, u->oai_pmask[ix] = 0;
  u->oai_pmask[ix] |= 1u << pid;
  u->k[UL2S_K_DCI]++;
}

/* r0 (may be NULL = every LC uncapped): OAI's round-0 PBR target per row; excl: rows OAI's LCP skips (Bj <= 0 / suspended) */
static inline void ul2s_pre(ul2s_t *u, const int32_t *remain_row, int phr_pend, int bsr_per, const uint32_t *r0, uint8_t excl)
{
  memcpy(u->remain, remain_row, sizeof u->remain);
  if (r0)
    memcpy(u->r0, r0, sizeof u->r0);
  else
    memset(u->r0, 0, sizeof u->r0);
  u->excl = excl;
  u->phr_pend = (uint8_t)(phr_pend != 0), u->bsr_per = (uint8_t)(bsr_per != 0);
  u->pre_valid = 1;
  u->k[UL2S_K_PRE]++;
}

/* the UL-SCH MAC PDU's subPDUs (TS 38.321 6.1.2 / 6.2.1 Table 6.2.1-2): SDUs (LCID 1..32) out; 0 ok, 1 unknown / truncated */
typedef struct { uint8_t lcid; uint16_t len; uint32_t off; } ul2s_sdu_t;
static inline int ul2s_parse(const uint8_t *tb, uint32_t tbs, ul2s_sdu_t *sdu, int cap, int *n)
{
  uint32_t i = 0;
  *n = 0;
  while (i < tbs) {
    const uint8_t b0 = tb[i], lcid = b0 & 0x3F, F = (b0 >> 6) & 1;
    if (lcid == 63)
      return 0; /* padding: the rest */
    uint32_t L, h;
    if ((lcid >= 1 && lcid <= 32) || lcid == 60 || lcid == 62 || lcid == 56) {
      if (F) {
        if (i + 3 > tbs) return 1;
        L = (uint32_t)tb[i + 1] << 8 | tb[i + 2], h = 3;
      } else {
        if (i + 2 > tbs) return 1;
        L = tb[i + 1], h = 2;
      }
    } else if (lcid == 57 || lcid == 58)
      L = 2, h = 1; /* single-entry PHR, C-RNTI */
    else if (lcid == 59 || lcid == 61)
      L = 1, h = 1; /* short (truncated) BSR */
    else
      return 1;
    if (i + h + L > tbs)
      return 1;
    if (lcid >= 1 && lcid <= 32) {
      if (*n >= cap)
        return 1;
      sdu[*n].lcid = lcid, sdu[*n].len = (uint16_t)L, sdu[*n].off = i + h;
      (*n)++;
    }
    i += h + L;
  }
  return 0;
}

static inline uint32_t ul2s_tb_fnv(const uint8_t *tb, uint32_t tbs) { return r5s6_fnv_pad(r5s6_fnv_run(r5s6_fnv_init(), tb, tbs), tbs); }

/* returns 0 = a pull published (flags may say it could not be staged), < 0 = no pull (no attach / no LC table / no pre) */
static inline int ul2s_post(ul2s_t *u, uint32_t tx_u, const uint8_t *tb, uint32_t tbs, int tx_power, int pcmax, uint32_t t_us)
{
  u->k[UL2S_K_POST]++;
  if (!u->pre_valid) {
    u->k[UL2S_K_NOPRE]++;
    return -1;
  }
  u->pre_valid = 0;
  r5s6_pull_t p;
  memset(&p, 0, sizeof p);
  p.tx_u = tx_u, p.tbs = tbs, p.tx_power = (int16_t)tx_power, p.pcmax = (int16_t)pcmax;
  memcpy(p.r0, u->r0, sizeof p.r0);
  p.excl = u->excl;
  p.phr_pend = u->phr_pend, p.bsr_per = u->bsr_per, p.oai_fnv = ul2s_tb_fnv(tb, tbs), p.cfg_gen = u->cfg_gen, p.t_us = t_us;
  ul2s_sdu_t sdu[FP_WIN * 2];
  int n = 0;
  if (!u->have_cfg)
    p.flags |= R5S6_PF_NOCFG;
  else if (ul2s_parse(tb, tbs, sdu, FP_WIN * 2, &n)) {
    p.flags |= R5S6_PF_PARSE;
    u->k[UL2S_K_PARSE]++;
  }
  int32_t staged[FP_MAX_LC] = {0};
  for (int i = 0; i < n && !p.flags; i++)
    if (!u->lcid_row[sdu[i].lcid]) {
      p.flags |= R5S6_PF_PARSE;
      u->k[UL2S_K_NOROW]++;
    }
  /* the R5's earlier releases first; a stopped queue / a backlog the R5 never released (R5 not running) -> resync */
  (void)r5u2_a53_reconcile(&u->st, u->A, u->O);
  if (!p.flags) {
    int need[2] = {0, 0};
    uint32_t bytes[2] = {0, 0};
    for (int i = 0; i < n; i++) {
      const int q = sdu[i].lcid <= 3 ? 0 : 1;
      need[q]++, bytes[q] += (sdu[i].len + 7u) & ~7u;
    }
    if (need[0] > FP_WIN || need[1] > FP_WIN) {
      p.flags |= R5S6_PF_WIN; /* one TB plan sees at most FP_WIN entries per queue (the pinned packer's map width) */
      u->k[UL2S_K_WIN]++;
    }
    for (int q = 0; q < 2 && !p.flags; q++)
      if (u->st.stopped_seen[q] || u->st.c.pub[q] - u->st.rel[q] + (uint32_t)need[q] > FP_WIN ||
          u->st.used[q] + bytes[q] > u->A->qsize[q] / 2) {
        r5u2_a53_resync(&u->st, u->A); /* every staged entry dropped (the R5 adopts the new epoch) */
        u->st.stopped_seen[0] = u->st.stopped_seen[1] = 0;
        for (int k = 0; k < 2; k++)
          u->st.rel[k] = u->st.c.pub[k], u->st.used[k] = 0;
        u->k[UL2S_K_RESYNC]++;
        break;
      }
  }
  for (int q = 0; q < 2; q++)
    p.pub_before[q] = u->st.c.pub[q];
  for (int i = 0; i < n && !p.flags; i++) {
    const int q = sdu[i].lcid <= 3 ? 0 : 1, row = u->lcid_row[sdu[i].lcid] - 1;
    if (r5u2_a53_put(&u->st, u->A, u->ring[q], q, sdu[i].lcid, u->cfg[3 * row + 2], tb + sdu[i].off, sdu[i].len)) {
      p.flags |= R5S6_PF_PUT;
      u->k[UL2S_K_PUTFAIL]++;
      break;
    }
    staged[row] += sdu[i].len;
    p.n_sdu++, p.sdu_bytes += sdu[i].len;
  }
  for (int r = 0; r < FP_MAX_LC; r++) {
    const int32_t b = u->remain[r] - staged[r];
    u->st.c.lc_base[r] = p.lc_base[r] = b > 0 ? b : 0;
  }
  if (u->phr_pend)
    u->st.c.phr_trig++;
  if (u->bsr_per)
    u->st.c.bsrp_trig++;
  for (int q = 0; q < 2; q++)
    p.pub_after[q] = u->st.c.pub[q];
  p.stg_epoch = u->st.c.stg_epoch;
  r5u2_a53_publish(&u->st, u->A);
  p.ctl_gen = u->st.c.gen;
  /* the pull record: payload, then the check word, then pull_wr */
  r5s6_hdr_t *h = u->h;
  p.seq = h->pull_wr;
  p.chk = r5s6_pull_chk(&p);
  r5s6_pull_t *d = &h->pull[p.seq % R5S6_NPULL];
  R5U2_ST32(d->chk, 0u);
  R5U2_DSB();
  memcpy(d, &p, sizeof p);
  R5U2_A53_CLEAN(d, sizeof *d);
  R5U2_DSB();
  R5U2_ST32(h->pull_wr, p.seq + 1u);
  R5U2_DSB();
  u->k[UL2S_K_PULLS]++, u->k[UL2S_K_SDUS] += p.n_sdu, u->k[UL2S_K_SDU_BYTES] += p.sdu_bytes;
  return 0;
}

/* once per slot; oai_done_u = the newest DL slot whose DCIs OAI has surely processed */
static inline void ul2s_slot(ul2s_t *u, uint32_t oai_done_u)
{
  u->k[UL2S_K_SLOTS]++;
  const int rc = r5u2_a53_reconcile(&u->st, u->A, u->O);
  if (rc == 1) u->k[UL2S_K_TORN]++;
  if (rc == 3) u->k[UL2S_K_FOREIGN]++;
  if (rc == 0 && (u->st.stopped_seen[0] || u->st.stopped_seen[1])) {
    r5u2_a53_resync(&u->st, u->A);
    u->st.stopped_seen[0] = u->st.stopped_seen[1] = 0;
    u->k[UL2S_K_RESYNC]++;
  }
  const uint32_t r5_upto = R5U2_LD32(u->O->dci_upto); /* U + 1 */
  uint32_t upto = oai_done_u;
  if (!r5_upto)
    upto = 0;
  else if ((int32_t)(r5_upto - 1u - upto) < 0)
    upto = r5_upto - 1u;
  if (upto) {
    if (!u->scan_from || (int32_t)(upto - u->scan_from) > 64)
      u->scan_from = upto - 64u > upto ? 0 : upto - 64u;
    for (uint32_t s = u->scan_from + 1u; (int32_t)(s - upto) <= 0; s++) {
      const uint32_t ix = s % 64u;
      const uint32_t m = R5U2_LD32(u->O->dci_seen[ix]) == s + 1u ? R5U2_LD32(u->O->dci_pmask[ix]) : 0u;
      const uint32_t o = u->oai_seen[ix] == s + 1u ? u->oai_pmask[ix] : 0u;
      for (int p = 0; p < R5U2_NPID; p++)
        if ((m >> p & 1u) && !(o >> p & 1u)) {
          r5u2_a53ndi_miss(&u->ndi, s, p);
          u->k[UL2S_K_MISS]++;
        }
    }
    u->scan_from = upto;
    r5u2_a53ndi_pub(&u->ndi, &u->st.c, upto);
  }
  r5u2_a53_publish(&u->st, u->A);
  u->k[UL2S_K_PUB]++;
}
#endif
