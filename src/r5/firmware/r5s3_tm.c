/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s3_tm.c: R5: computes the PDCCH templates from the published configuration.
 */
#include <string.h>
#include "r5s3_tm.h"
#include "r5s2_page.h"

/* the staging record, the computation's scratch (aligned) and its result: BTCM0 (.bss) on the R5 */
static r5t_cfg_t g_tm;
static r5c_pccfg_t g_pc;
static r5t_res_t g_res;

static inline void kinc(r5s3_t *t, int k) { t->pg->k[k] = t->pg->k[k] + 1u; }
static inline void kset(r5s3_t *t, int k, uint32_t v) { t->pg->k[k] = v; }

void r5s3_init(r5s3_t *t, r5s1_t *x, uint8_t *shm, uint32_t (*cyc)(void))
{
  memset(t, 0, sizeof *t);
  t->x = x, t->cyc = cyc;
  t->pg = (volatile r5s3_page_t *)(shm + R5S3_OFF);
  for (int i = 0; i < R5S3_K_N; i++)
    t->pg->k[i] = 0;
  t->pg->version = R5S3_VERSION, t->pg->bytes = R5S3_BYTES, t->pg->n_k = R5S3_K_N;
  R5MB_WMB();
  t->pg->magic = R5S3_MAGIC;
  R5MB_WMB();
}

static int pc_part_ok(const r5c_pccfg_t *c, uint32_t gen)
{
  return c->magic == R5C_PC_MAGIC && c->ver == R5C_PC_VER && c->gen == gen && r5c_pccfg_csum(c) == c->csum;
}
/* the templates / search spaces of two generations differ (everything from the C-RNTI on: ss[] with the computed templates) */
static int tmpl_differ(const r5c_pccfg_t *a, const r5c_pccfg_t *b)
{
  const size_t o = offsetof(r5c_pccfg_t, crnti);
  return memcmp((const uint8_t *)a + o, (const uint8_t *)b + o, sizeof *a - o) != 0;
}

/* r5c_pc_apply's structural checks (cond/r5c_pdcch.c build): a generation that fails them would be rejected by pc_tick and leave the
   OLD one in force - never in authority: such a generation becomes "refuse everything" instead */
static int pc_struct_ok(const r5c_pccfg_t *c)
{
  if (c->n_ss > R5C_PC_MAXSS || c->n_uss > c->n_ss)
    return 0;
  const int8_t ix[4] = {c->css_ra, c->css_osi, c->css_pag, c->ss0};
  for (int i = 0; i < 4; i++)
    if (ix[i] < -1 || ix[i] >= c->n_ss)
      return 0;
  return 1;
}
/* a publish that cannot be used (bad transfer / structure): the generation in force is revoked at the next PDCCH job (its copy with
   R5T_PCS_TSCOPE: the R5 refuses as R5C_PCR_SCOPE, the A53 sends) until the next good publish - the R5 never keeps a generation the
   glue has already replaced */
static void pend_refuse(r5s3_t *t)
{
  r5s1_t *x = t->x;
  if (!x->pc_ok)
    return; /* nothing in force: the R5 refuses (no configuration) anyway */
  g_pc = *r5c_pc_cfg(x->pc);
  g_pc.scope |= R5T_PCS_TSCOPE;
  g_pc.csum = r5c_pccfg_csum(&g_pc);
  if (x->pc_as.pend_on)
    kinc(t, R5S3_K_PEND_REPLACED);
  memcpy(x->pc_as.pend, &g_pc, sizeof g_pc);
  x->pc_as.pend_slot = (x->s->have_sabs ? x->s->sabs : 0u) - 1u, x->pc_as.pend_on = 1;
}

static void tm_active(r5s3_t *t, const r5c_cfg_active_t *ac)
{
  r5s1_t *x = t->x;
  r5s1_asm_t *pa = &x->pc_as;
  kinc(t, R5S3_K_TM_ACTIVE);
  if (ac->gen != t->tm_gen || t->tm_have != sizeof(r5t_cfg_t) || ac->size != sizeof(r5t_cfg_t) || g_tm.magic != R5T_MAGIC ||
      g_tm.ver != R5T_VER || g_tm.gen != ac->gen || r5t_cfg_csum(&g_tm) != g_tm.csum || ac->csum != g_tm.csum) {
    kinc(t, R5S3_K_TM_BAD);
    t->tm_have = 0;
    pend_refuse(t);
    return;
  }
  t->tm_have = 0;
  /* the ASN.1 part of the same generation, assembled by the r5s1 extension's PCCFG assembler (type 4 chunks; no type 5 ACTIVE) */
  if (pa->asm_gen != ac->gen || pa->asm_have != pa->size || pa->size != sizeof(r5c_pccfg_t)) {
    kinc(t, R5S3_K_PC_BAD);
    pa->asm_have = 0;
    pend_refuse(t);
    return;
  }
  memcpy(&g_pc, pa->buf, sizeof g_pc);
  pa->asm_have = 0;
  if (!pc_part_ok(&g_pc, ac->gen) || !pc_struct_ok(&g_pc)) {
    kinc(t, R5S3_K_PC_BAD);
    pend_refuse(t);
    return;
  }
  /* OAI's own config_dci_pdu + nr_dci_size on the R5 */
  const uint32_t c0 = t->cyc ? t->cyc() : 0u;
  const int rc = r5t_compute(&g_tm, &g_pc, &g_res); /* rc < 0: g_pc.scope has R5T_PCS_TSCOPE -> the R5 refuses from act on */
  const uint32_t c = t->cyc ? t->cyc() - c0 : 0u;
  kinc(t, R5S3_K_COMPUTED);
  kset(t, R5S3_K_CYC_LAST, c);
  if (c > t->pg->k[R5S3_K_CYC_MAX])
    kset(t, R5S3_K_CYC_MAX, c);
  if (rc < 0 || g_pc.scope)
    kinc(t, R5S3_K_TSCOPE);
  if (g_tm.scope & R5S3_TS_GUARD)
    kinc(t, R5S3_K_GUARD_GEN);
  kset(t, R5S3_K_NTMPL, g_res.n_tmpl);
  if (g_res.assert_line)
    kset(t, R5S3_K_ASSERT_LINE, g_res.assert_line);
  /* the activation slot in the R5's absolute numbering (abs % 20480 = sfn * 20 + slot = the glue's abs % 20480) */
  const uint32_t ref = x->s->have_sabs ? x->s->sabs : 0u;
  uint32_t ps;
  if (g_tm.act_abs == R5T_ACT_NOW)
    ps = ref - 1u; /* the next PDCCH job (slot ref + 1 or later) */
  else
    ps = ref + (uint32_t)r5s2_cd(g_tm.act_abs % R5S2_A20, ref % R5S2_A20);
  kset(t, R5S3_K_ACT_A20, g_tm.act_abs == R5T_ACT_NOW ? 0xFFFFFFFFu : g_tm.act_abs % R5S2_A20);
  /* late: the R5 already decided PDCCH jobs of slots >= the activation slot with the generation in force */
  if (t->have_last && (int32_t)(t->last_pc_abs - ps) >= 0) {
    kinc(t, R5S3_K_LATE_PUB);
    if (x->pc_ok) {
      const r5c_pccfg_t *cur = r5c_pc_cfg(x->pc);
      if ((cur->scope == 0) != (g_pc.scope == 0))
        kinc(t, R5S3_K_LATE_SCOPE);
      else if (cur->scope == 0 && tmpl_differ(cur, &g_pc)) {
        kinc(t, R5S3_K_LATE_GEN);
        t->pg->k[R5S3_K_LATE_SLOTS] = t->pg->k[R5S3_K_LATE_SLOTS] + (t->last_pc_abs - ps + 1u);
      }
    }
  }
  if (pa->pend_on)
    kinc(t, R5S3_K_PEND_REPLACED);
  memcpy(pa->pend, &g_pc, sizeof g_pc);
  pa->pend_slot = ps, pa->pend_on = 1; /* r5s1_ext.c pc_tick promotes it at the first PDCCH job >= ps (r5c_pc_apply) */
  kset(t, R5S3_K_GEN_LAST, ac->gen);
}

int r5s3_ctl2(r5s3_t *t, uint32_t type, const void *pl, int n)
{
  if (type == R5C_T_TMCFG_CHUNK && n == (int)sizeof(r5s1_chunk_t)) {
    const r5s1_chunk_t *k = (const r5s1_chunk_t *)pl;
    if (k->gen != t->tm_gen)
      t->tm_gen = k->gen, t->tm_have = 0;
    if (k->len > R5S1_CHUNK || (uint32_t)k->off + k->len > sizeof g_tm) {
      t->n_chunk_bad++;
      kinc(t, R5S3_K_TM_BAD);
      return 1;
    }
    memcpy((uint8_t *)&g_tm + k->off, k->data, k->len);
    t->tm_have += k->len;
    kinc(t, R5S3_K_TM_CHUNK);
    return 1;
  }
  if (type == R5C_T_TMCFG_ACTIVE && n == (int)sizeof(r5c_cfg_active_t)) {
    tm_active(t, (const r5c_cfg_active_t *)pl);
    return 1;
  }
  if (type == R5C_T_TMCFG_CHUNK || type == R5C_T_TMCFG_ACTIVE) {
    kinc(t, R5S3_K_TM_BAD);
    return 1;
  }
  return 0;
}
