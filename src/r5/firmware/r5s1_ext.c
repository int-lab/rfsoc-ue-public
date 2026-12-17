/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s1_ext.c: R5: PDCCH job and HARQ-ACK / PUCCH job of a slot.
 */
#include <string.h>
#include "r5s1_ext.h"

const char *const r5s1_k_names[R5S1_K_N] = {R5S1_K_NAMES};

static uint8_t g_pc_buf[2][sizeof(r5c_pccfg_t)];
static uint8_t g_ul_buf[2][sizeof(r5c_ulcfg_t)];

static inline void kinc(r5s1_t *x, int k) { x->st.k[k]++; }
static inline void kmax(r5s1_t *x, int k, uint32_t v) { if (v > x->st.k[k]) x->st.k[k] = v; }
static inline uint32_t cyc(r5s1_t *x) { return x->p->cyc ? x->p->cyc() : 0u; }
/* a build duration in R5 cycles as a latency sample (histogram unit: system-counter ticks of 10 ns = 5 cycles at 500 MHz) */
static inline void lat_cyc(r5s1_t *x, int l, uint32_t c)
{
  if (!x->p->cyc)
    return;
  r5mb_lat_add(&x->st.lat[l], 0, c / 5u);
  x->cyc_sum[l] += c, x->cyc_n[l]++;
  if (!x->cyc_min[l] || c < x->cyc_min[l])
    x->cyc_min[l] = c;
}

static uint32_t fnv(uint32_t h, const void *p, uint32_t n)
{
  const uint8_t *b = (const uint8_t *)p;
  for (uint32_t i = 0; i < n; i++)
    h = (h ^ b[i]) * 16777619u;
  return h;
}

/* ------------------------------------------------------------------ SHD2 */
static void post(r5s1_t *x, uint32_t type, const void *p, uint32_t len, uint32_t abs)
{
  if (x->s->mode != R5C_MODE_SHADOW)
    return;
  void *b = r5mb_tx_claim(&x->shd2);
  if (!b) {
    kinc(x, R5S1_K_SHD2_FULL); /* never block the R5: the A53 counts the missing slot */
    x->eh->n_shd2_full = x->st.k[R5S1_K_SHD2_FULL];
    return;
  }
  memcpy(b, p, len);
  r5mb_tx_post(&x->shd2, type, len, abs);
  kinc(x, R5S1_K_SHD2_POST);
}

/* ------------------------------------------------------------------ CTL2: the generation-numbered configuration assembler */
static void asm_chunk(r5s1_t *x, r5s1_asm_t *a, const r5s1_chunk_t *k)
{
  if (k->gen != a->asm_gen) {
    if (a->asm_have)
      a->n_restart++, kinc(x, R5S1_K_CHUNK_RESTART);
    a->asm_gen = k->gen, a->asm_have = 0;
  }
  if (k->len > R5S1_CHUNK || (uint32_t)k->off + k->len > a->size) {
    a->n_reject++;
    return;
  }
  memcpy(a->buf + k->off, k->data, k->len);
  a->asm_have += k->len;
  a->n_chunk++;
}
static int pc_valid(const uint8_t *b, uint32_t gen)
{
  r5c_pccfg_t c;
  memcpy(&c, b, sizeof c);
  return c.magic == R5C_PC_MAGIC && c.ver == R5C_PC_VER && c.gen == gen && r5c_pccfg_csum(&c) == c.csum;
}
static int ul_valid(const uint8_t *b, uint32_t gen)
{
  r5c_ulcfg_t c;
  memcpy(&c, b, sizeof c);
  return c.magic == R5C_ULCFG_MAGIC && c.ver == R5C_ULCFG_VER && c.size == sizeof c && c.gen == gen && c.csum == r5c_ulcfg_csum(&c);
}
static void asm_active(r5s1_t *x, r5s1_asm_t *a, const r5c_cfg_active_t *ac, int (*valid)(const uint8_t *, uint32_t), int k_rej)
{
  if (ac->gen != a->asm_gen || a->asm_have != a->size || ac->size != a->size || !valid(a->buf, ac->gen)) {
    a->n_reject++, a->asm_have = 0;
    kinc(x, k_rej);
    return;
  }
  memcpy(a->pend, a->buf, a->size);
  a->pend_slot = ac->abs_slot, a->pend_on = 1, a->asm_have = 0;
}

static void ctl2_drain(r5s1_t *x)
{
  for (int i = 0; i < 64; i++) {
    r5mb_msg_hdr_t h;
    uint32_t pl[32];
    const int n = r5mb_rx_take(&x->ctl2, &h, pl, sizeof pl);
    if (n == -1)
      break;
    if (n == -2) {
      kinc(x, R5S1_K_CTL2_BAD);
      continue;
    }
    if ((h.type == R5C_T_PCCFG_CHUNK || h.type == R5C_T_ULCFG_CHUNK) && n == (int)sizeof(r5s1_chunk_t))
      asm_chunk(x, h.type == R5C_T_PCCFG_CHUNK ? &x->pc_as : &x->ul_as, (const r5s1_chunk_t *)pl);
    else if (h.type == R5C_T_PCCFG_ACTIVE && n == (int)sizeof(r5c_cfg_active_t))
      asm_active(x, &x->pc_as, (const r5c_cfg_active_t *)pl, pc_valid, R5S1_K_PC_CFG_REJECT);
    else if (h.type == R5C_T_ULCFG_ACTIVE && n == (int)sizeof(r5c_cfg_active_t))
      asm_active(x, &x->ul_as, (const r5c_cfg_active_t *)pl, ul_valid, R5S1_K_K1_CFG_REJECT);
    else if (h.type == R5C_T_UCIPART && n == (int)sizeof(r5c_ucipart_t)) {
      const r5c_ucipart_t *a = (const r5c_ucipart_t *)pl;
      const uint32_t a20 = ((uint32_t)a->frame & 1023u) * 20u + (uint32_t)a->slot;
      const uint32_t nx = x->occ_next % 20480u;
      /* already evaluated (the occasion is behind occ_next within half a hyperframe): late, counted, not used */
      if (x->have_occ && ((nx + 20480u - a20) % 20480u) - 1u < 10240u)
        kinc(x, R5S1_K_K1_PART_LATE);
      else
        x->part[a20 % R5S1_NPART].a = *a, x->part[a20 % R5S1_NPART].a20 = a20, x->part[a20 % R5S1_NPART].valid = 1;
    } else {
#ifdef R5S_S2
      if (x->p->ctl2_other) {
        x->p->ctl2_other(x->p->s2_ctx, h.type, pl, n);
        continue;
      }
#endif
      kinc(x, R5S1_K_CTL2_OTHER);
    }
  }
  x->st.lat[R5S1_L_CTL2] = x->ctl2.lat;
}

/* ------------------------------------------------------------------ configuration activation */
static void ul_tick(r5s1_t *x, uint32_t abs)
{
  r5s1_asm_t *a = &x->ul_as;
  if (!a->pend_on || (int32_t)(abs - a->pend_slot) < 0)
    return;
  a->pend_on = 0;
  r5c_ulcfg_t c;
  memcpy(&c, a->pend, sizeof c);
  if (!x->ul_ok)
    r5c_k1_flush(); /* the first configuration: an empty HARQ-ACK table (k1_live's order) */
  const int rc = r5c_k1_apply_cfg(&c);
  if (x->p->ref_ulcfg)
    x->p->ref_ulcfg(x->p->ref_ctx, &c, rc);
  if (rc) {
    a->n_apply_fail++, x->ul_ok = 0;
    kinc(x, R5S1_K_K1_CFG_REJECT);
    return;
  }
  x->ul_ok = 1, a->cur_gen = c.gen, x->eh->ul_gen = c.gen;
  kinc(x, R5S1_K_K1_CFG_APPLIED);
}
static void pc_tick(r5s1_t *x, uint32_t abs_for)
{
  r5s1_asm_t *a = &x->pc_as;
  if (!a->pend_on || (int32_t)(abs_for - a->pend_slot) < 0)
    return;
  a->pend_on = 0;
  r5c_pccfg_t c;
  memcpy(&c, a->pend, sizeof c);
  if (r5c_pc_apply(x->pc, &c)) {
    a->n_apply_fail++;
    kinc(x, R5S1_K_PC_CFG_REJECT);
    return;
  }
  x->pc_ok = 1, a->cur_gen = c.gen, x->eh->pc_gen = c.gen;
  kinc(x, R5S1_K_PC_CFG_APPLIED);
}

/* ------------------------------------------------------------------ PDCCH: at the strobe of slot n, the job of slot n + 1 */
static uint32_t g_pcw[R5C_PC_MAXW];
static void pdcch_slot(r5s1_t *x, uint32_t n, uint64_t T)
{
  const uint32_t abs = n + 1u, a20 = abs % 20480u;
  pc_tick(x, abs);
  r5s1_pc_shd_t p;
  memset(&p, 0, sizeof p);
  const uint32_t c0 = cyc(x);
  int v = 0, nw;
  if (!x->pc_ok)
    nw = R5C_PCR_NOCFG;
  else
#ifdef R5S_S2
    nw = r5c_pc_job(x->pc, (int)(a20 / 20u), (int)(a20 % 20u), x->p->pc_tag ? x->p->pc_tag(x->p->s2_ctx, a20) : 0u, g_pcw, &v);
#else
    nw = r5c_pc_job(x->pc, (int)(a20 / 20u), (int)(a20 % 20u), 0u, g_pcw, &v);
#endif
  const uint32_t c = cyc(x) - c0;
#ifdef R5S_S2
  if (x->p->pc_job) /* send (or refuse) right after the build, before the SHADOW post */
    x->p->pc_job(x->p->s2_ctx, a20, abs, nw, v, g_pcw, T);
#endif
  const uint64_t tb = x->s->p->now();
  x->busy_cyc += c;
  if (nw > 0) { /* the build-time statistics count real jobs only (a refusal / an empty slot costs ~20-2 500 instructions) */
    kmax(x, R5S1_K_CYC_PC_MAX, c);
    lat_cyc(x, R5S1_L_PC_BUILD, c);
  }
  const uint64_t T1 = T + 50000u; /* T(n + 1) */
  r5mb_lat_add(&x->st.lat[R5S1_L_PC_LEAD], tb, T1);
  p.is.abs_slot = abs, p.is.tag = 0, p.is.gen = x->pc_as.cur_gen, p.is.nw = (int16_t)nw, p.is.verdict = (int16_t)v;
  p.is.t_issue = (uint32_t)tb;
  p.a20 = a20, p.t_T_lo = (uint32_t)T, p.t_T_hi = (uint32_t)(T >> 32), p.t_built_lo = (uint32_t)tb, p.t_built_hi = (uint32_t)(tb >> 32);
  p.lead_us = (int32_t)(((int64_t)T1 - (int64_t)tb) / (int64_t)R5MB_TICKS_PER_US);
  p.cyc = c;
  if (nw < 0) {
    kinc(x, nw == R5C_PCR_NOCFG ? R5S1_K_PC_REF_NOCFG : nw == R5C_PCR_SCOPE ? R5S1_K_PC_REF_SCOPE
            : nw == R5C_PCR_TMPL ? R5S1_K_PC_REF_TMPL : R5S1_K_PC_REF_OTHER);
  } else if (nw == 0) {
    kinc(x, R5S1_K_PC_EMPTY);
  } else {
    kinc(x, R5S1_K_PC_JOBS);
    kinc(x, v == 0 ? R5S1_K_PC_V_SEND : R5S1_K_PC_V_OTHER);
    p.is.hash = r5s1_pc_hash(g_pcw, nw);
    p.w0 = g_pcw[0], p.w1 = nw > 1 ? g_pcw[1] : 0;
    if (tb > T1)
      kinc(x, R5S1_K_PC_LATE);
  }
  uint32_t h = x->pc_hash;
  h = fnv(h, &a20, 4), h = fnv(h, &p.is.nw, 2), h = fnv(h, &p.is.verdict, 2), h = fnv(h, &p.is.hash, 4), h = fnv(h, &p.is.gen, 4);
  x->pc_hash = h, x->st.k[R5S1_K_PC_HASH] = h;
  if (x->p->on_pc)
    x->p->on_pc(x->p->ref_ctx, &p, nw > 0 ? g_pcw : 0);
  post(x, R5C_T_PDCCH_SHADOW, &p, sizeof p, abs);
  x->eh->n_pc_posts = x->eh->n_pc_posts + 1;
}

/* ------------------------------------------------------------------ K1 */
static r5c_k1_out_t g_ko;
static r5s1_k1_shd_t g_ks;
static void k1_eval(r5s1_t *x, uint32_t s)
{
  const uint32_t a20 = s % 20480u;
  r5c_ucipart_t a;
  int used = 0;
  if (x->part[a20 % R5S1_NPART].valid && x->part[a20 % R5S1_NPART].a20 == a20) {
    a = x->part[a20 % R5S1_NPART].a, used = 1;
    x->part[a20 % R5S1_NPART].valid = 0;
  } else { /* the HARQ-only part (k1_live's lab timing values; the UCI_JOB's seq / timing words are the A53's: masked) */
    memset(&a, 0, sizeof a);
    a.frame = (int16_t)(a20 / 20u), a.slot = (int16_t)(a20 % 20u);
    a.nta = 25600 / 16, a.ta = 0, a.fs_hz = 122880000u, a.gain = 0x400, a.seq = s;
  }
  const int pend = x->pend[s % R5S1_NPEND].abs == s ? (int)x->pend[s % R5S1_NPEND].n : 0;
  x->pend[s % R5S1_NPEND].n = 0;
  if (!pend && !(used && (a.sr_on || a.csi_n))) {
    kinc(x, R5S1_K_K1_SKIP);
    return;
  }
  if (!x->ul_ok) {
    kinc(x, R5S1_K_K1_NOCFG);
    return;
  }
  const uint32_t c0 = cyc(x);
  r5c_k1_occasion(&a, &g_ko);
  const uint32_t c = cyc(x) - c0;
  const uint64_t tn = x->s->p->now();
  x->busy_cyc += c;
  kinc(x, R5S1_K_K1_OCC);
  if (used)
    kinc(x, R5S1_K_K1_PART_USED);
  kinc(x, g_ko.rc == R5C_K1_UCI ? R5S1_K_K1_UCI : g_ko.rc == R5C_K1_NONE ? R5S1_K_K1_NONE : g_ko.rc == R5C_K1_REFUSE ? R5S1_K_K1_REFUSE
          : g_ko.rc == R5C_K1_ASSERT ? R5S1_K_K1_ASSERT : R5S1_K_K1_NOCFG);
  kmax(x, R5S1_K_CYC_K1OCC_MAX, c);
  lat_cyc(x, R5S1_L_K1_OCC, c);
  /* T(s) from the last mapped strobe (the occasion is normally evaluated before its own strobe) */
  int64_t lead = 0;
  if (x->s->have_sabs && x->s->T[x->s->sabs % R5S_TT].valid && x->s->T[x->s->sabs % R5S_TT].abs == x->s->sabs) {
    const uint64_t Ts = x->s->T[x->s->sabs % R5S_TT].t + (uint64_t)((int64_t)(int32_t)(s - x->s->sabs) * 50000);
    r5mb_lat_add(&x->st.lat[R5S1_L_K1_LEAD], tn, Ts);
    lead = ((int64_t)Ts - (int64_t)tn) / (int64_t)R5MB_TICKS_PER_US;
  }
  r5s1_k1_shd_t *k = &g_ks;
  memset(k, 0, sizeof *k);
  k->abs = s, k->frame = (uint16_t)(a20 / 20u), k->slot = (uint16_t)(a20 % 20u);
  k->rc = (int8_t)g_ko.rc, k->part_used = (int8_t)used, k->n_pdu = (int8_t)g_ko.n_pdu, k->n_harq = (int8_t)g_ko.n_harq;
  k->n_pend = (int8_t)g_ko.n_pend, k->nw = (int8_t)g_ko.nw, k->assert_hit = (int8_t)(g_ko.assert_line != 0);
  k->refuse = (uint32_t)g_ko.refuse, k->cyc = c, k->t_lo = (uint32_t)tn, k->t_hi = (uint32_t)(tn >> 32), k->lead_us = (int32_t)lead;
  if (g_ko.n_pdu)
    k->pdu0 = g_ko.pdu[0];
  memcpy(k->w, g_ko.w, sizeof k->w);
  x->k1_hash = fnv(x->k1_hash, &g_ko, sizeof g_ko);
  x->st.k[R5S1_K_K1_HASH] = x->k1_hash;
  if (x->p->ref_occ)
    x->p->ref_occ(x->p->ref_ctx, &a, &g_ko);
  post(x, R5C_T_K1_SHADOW, k, sizeof *k, s);
  x->eh->n_k1_posts = x->eh->n_k1_posts + 1;
}
static void k1_run(r5s1_t *x)
{
  if (!x->have_w || !(x->eh->parts_on & R5S1_P_K1))
    return;
  ul_tick(x, x->wm);
  const uint32_t kmin = x->eh->k1_kmin ? x->eh->k1_kmin : 1u;
  const uint32_t target = x->wm + kmin;
  if (!x->have_occ)
    x->occ_next = x->wm, x->have_occ = 1;
  if ((int32_t)(target - x->occ_next) < 0)
    return;
  if (target - x->occ_next > R5S1_NPEND) { /* a long gap (ring R / start): the occasions in between cannot be complete */
    x->st.k[R5S1_K_K1_GAP_SKIP] += target - R5S1_NPEND - x->occ_next;
    x->occ_next = target - R5S1_NPEND;
  }
  for (; (int32_t)(target - x->occ_next) >= 0; x->occ_next++)
    k1_eval(x, x->occ_next);
}
static void wm_to(r5s1_t *x, uint32_t w)
{
  if (!x->have_w || (int32_t)(w - x->wm) > 0)
    x->wm = w, x->have_w = 1;
}

/* ------------------------------------------------------------------ hooks */
static void hk_slot(void *ctx, uint32_t abs, uint64_t t)
{
  r5s1_t *x = (r5s1_t *)ctx;
  if (x->have_slot) {
    kmax(x, R5S1_K_CYC_SLOT_MAX, x->busy_cyc);
    lat_cyc(x, R5S1_L_SLOT_BUSY, x->busy_cyc);
  }
  x->busy_cyc = 0, x->have_slot = 1;
  if (x->s->mode != R5C_MODE_OFF && (x->eh->parts_on & R5S1_P_PDCCH))
    pdcch_slot(x, abs, t);
}
static void hk_tick(void *ctx, uint32_t abs)
{
  r5s1_t *x = (r5s1_t *)ctx;
  wm_to(x, abs - 2u);
  k1_run(x);
}
static void hk_group_begin(void *ctx, uint32_t abs)
{
  r5s1_t *x = (r5s1_t *)ctx;
  (void)abs;
  x->cyc_grp0 = cyc(x);
  ul_tick(x, abs);
}
static void hk_dci(void *ctx, uint32_t abs, int sfn, int sl, int rc, int refuse, const r5c_pdu_t *po)
{
  r5s1_t *x = (r5s1_t *)ctx;
  if (!(x->eh->parts_on & R5S1_P_K1))
    return;
  if (!(rc == R5C_DCI_OK || (rc == R5C_DCI_REFUSE && refuse == R5C_RF_CSI_SLOT)))
    return;
  if (!x->ul_ok) {
    kinc(x, R5S1_K_K1_NOCFG);
    return;
  }
  const r5c_k1_dci_t d = {.pri = po->pri, .k1 = po->k1, .dai = po->dai, .tpc = po->tpc, .n_cce = po->n_cce, .N_cce = po->N_cce};
  const int pid = (int)po->harq_process_nbr;
  const uint32_t tag = x->tagseq++ & 0xFFFFFFu;
  const uint32_t c0 = cyc(x);
  const int r = r5c_k1_dl(sfn & 1023, sl, pid, 0, &d, tag);
  const uint32_t c = cyc(x) - c0;
  x->busy_cyc += c;
  kmax(x, R5S1_K_CYC_K1DL_MAX, c);
  lat_cyc(x, R5S1_L_K1_DL, c);
  kinc(x, r ? R5S1_K_K1_DL_ERR : R5S1_K_K1_DL);
  x->k1_hash = fnv(x->k1_hash, &r, sizeof r);
  if (!r) {
    const uint32_t s = abs + (uint32_t)po->k1;
    if (x->pend[s % R5S1_NPEND].abs != s)
      x->pend[s % R5S1_NPEND].abs = s, x->pend[s % R5S1_NPEND].n = 0;
    x->pend[s % R5S1_NPEND].n++;
  }
  if (x->p->ref_dl)
    x->p->ref_dl(x->p->ref_ctx, sfn & 1023, sl, pid, 0, &d, tag, r);
}
static void hk_group_end(void *ctx, uint32_t abs, int verdict, uint64_t t_seen)
{
  r5s1_t *x = (r5s1_t *)ctx;
  (void)verdict, (void)t_seen;
  const uint32_t c = cyc(x) - x->cyc_grp0;
  kmax(x, R5S1_K_CYC_PDSCH_MAX, c);
  lat_cyc(x, R5S1_L_PDSCH, c);
  x->busy_cyc += c;
  wm_to(x, abs);
  k1_run(x);
}
static void hk_gap(void *ctx)
{
  (void)ctx; /* the HARQ-ACK table stays (OAI keeps it too); occasions whose DCIs were lost are short on both sides when the
                fabric missed them, and the compare names them by the R5's ring-R gap counter */
}

/* ------------------------------------------------------------------ init / poll / export */
void r5s1_init(r5s1_t *x, r5s_t *s, const r5s1_plat_t *p)
{
  memset(x, 0, sizeof *x);
  x->s = s, x->p = p, x->shm = s->shm;
  memset(x->shm + R5S1_EXT_OFF, 0, R5S1_SHM_BYTES - R5S1_EXT_OFF);
  r5mb_ring_format(x->shm + R5S1_CTL2_OFF, R5S1_CTL2_GEOM);
  r5mb_ring_format(x->shm + R5S1_SHD2_OFF, R5S1_SHD2_GEOM);
  r5mb_rx_attach(&x->ctl2, x->shm + R5S1_CTL2_OFF);
  r5mb_tx_attach(&x->shd2, x->shm + R5S1_SHD2_OFF);
  x->pc_as.buf = g_pc_buf[0], x->pc_as.pend = g_pc_buf[1], x->pc_as.size = sizeof(r5c_pccfg_t);
  x->ul_as.buf = g_ul_buf[0], x->ul_as.pend = g_ul_buf[1], x->ul_as.size = sizeof(r5c_ulcfg_t);
  x->pc = r5c_pc_state();
  x->tagseq = 1;
  x->pc_hash = x->k1_hash = 2166136261u;
  for (int i = 0; i < R5S1_NLAT; i++)
    r5mb_lat_init(&x->st.lat[i]);
  x->st.version = R5S1_VERSION;
  x->eh = (r5s1_ext_t *)(x->shm + R5S1_EXT_OFF);
  r5s1_ext_t *e = x->eh;
  e->version = R5S1_VERSION, e->ext_bytes = R5S1_SHM_BYTES - R5S1_EXT_OFF, e->caps = R5S1_P_PDSCH | R5S1_P_PDCCH | R5S1_P_K1;
  e->ctl2_off = R5S1_CTL2_OFF, e->shd2_off = R5S1_SHD2_OFF, e->stat_off = R5S1_STAT_OFF, e->stat_bytes = R5S1_STAT_BYTES;
  e->sz_pccfg = sizeof(r5c_pccfg_t), e->sz_ulcfg = sizeof(r5c_ulcfg_t), e->sz_ucipart = sizeof(r5c_ucipart_t);
  s->ctl->r5_fw_id = R5S1_FW_ID;
  x->hk = (r5s_hooks_t){.ctx = x, .slot = hk_slot, .tick = hk_tick, .group_begin = hk_group_begin, .dci = hk_dci,
                        .group_end = hk_group_end, .gap = hk_gap};
  s->hk = &x->hk;
  R5MB_WMB();
  e->magic = R5S1_MAGIC;
  R5MB_WMB();
  r5s1_export(x);
}

void r5s1_export(r5s1_t *x)
{
  x->st.pc_gen = x->pc_as.cur_gen, x->st.ul_gen = x->ul_as.cur_gen, x->st.abs_now = x->s->sabs;
  r5mb_export(x->shm + R5S1_STAT_OFF, &x->st, sizeof x->st);
}

void r5s1_poll(r5s1_t *x)
{
  ctl2_drain(x);
  /* the r5s1 statistics (~9 KB to Normal-NC memory) every 10 ms like the r5s core's, and at the stop */
  static uint64_t last;
  static uint32_t stopped;
  const uint64_t now = x->s->p->now();
  const uint32_t st = x->s->pg->ack == R5S_ACK_STOPPED;
  if (now - last >= 1000000u || (st && !stopped)) {
    last = now, stopped = st;
    r5s1_export(x);
  }
}
