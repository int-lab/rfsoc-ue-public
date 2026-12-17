/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s5_ul.c: R5: PUSCH job of an uplink grant (compared only, not sent).
 */
#include <stdint.h>
#include <string.h>
#include "r5c_msg.h"
#include "r5s5_ul.h"
#include "r5u_ext.h" /* r5u_on_dci, the CTL2 assembler (r5u_ctl.h), the library r5c_ul.h */
#ifdef R5S_UL2
#include "r5s6_ul2.h"
#endif

static struct {
  const r5s5_plat_t *p;
  r5s5_page_t *pg;
  r5mb_tx_t *shd2;
  r5u_ext_t x;
  r5u_pusch_shd_t rec;
  int last_apply;
  uint32_t slack_min_set;
} U;

static void kinc(int k) { U.pg->k[k]++; }
static int apply_rec(const r5c_ul1cfg_t *c) { return U.last_apply = r5c_ul_apply_cfg(c); }
static void export_rx(void)
{
  volatile uint32_t *k = U.pg->k;
  const r5u_cfg_rx_t *r = &U.x.rx;
  k[R5S5_K_CHUNK] = r->n_chunk, k[R5S5_K_REJECT] = r->n_reject, k[R5S5_K_SUPERSEDED] = r->n_superseded;
  k[R5S5_K_APPLIED] = r->n_applied, k[R5S5_K_APPLY_ERR] = r->n_apply_err;
  k[R5S5_K_TA_GEN] = r->ta_have ? r->ta.gen : 0;
}

void r5s5_init(const r5s5_plat_t *p, r5s5_page_t *pg, r5mb_tx_t *shd2)
{
  memset(&U, 0, sizeof U);
  U.p = p, U.pg = pg, U.shd2 = shd2;
}

int r5s5_ctl2(uint32_t type, const void *pl, int n)
{
  if (type != R5C_T_UL1CFG_CHUNK && type != R5C_T_UL1CFG_ACTIVE && type != R5C_T_ULTA)
    return 0;
  if (n < 0)
    n = 0;
  const int pend = r5u_ctl_box(&U.x.rx, type, pl, (uint32_t)n);
  if (pend)
    kinc(R5S5_K_ACTIVE);
  if (type == R5C_T_ULTA)
    kinc(R5S5_K_TA_MSG);
  export_rx();
  return 1;
}

void r5s5_group(uint32_t abs, int sfn, int sl, const r5c_dci_in_t *din, int nd, uint32_t mode, uint64_t T, int have_T)
{
  volatile uint32_t *k = U.pg->k;
  kinc(R5S5_K_GROUPS);
  /* a pending configuration / TA whose slot has come (the agent posts act = the R5's slot + 1) */
  const uint32_t g = r5u_ctl_tick(&U.x.rx, abs, apply_rec);
  if (g)
    k[R5S5_K_CFG_GEN] = g, k[R5S5_K_APPLY_RC] = (uint32_t)U.last_apply;
  export_rx();
  for (int i = 0; i < nd; i++) {
    const uint32_t c0 = U.p->cyc();
    r5u_pusch_shd_t *s = &U.rec;
    if (!r5u_on_dci(&U.x, &din[i], sfn, sl, s)) {
      k[R5S5_K_DCI] = U.x.n_dci, k[R5S5_K_NOTMINE] = U.x.n_notmine;
      continue;
    }
    if (s->rc == R5C_UL_NO_CFG) { /* no configuration in force: r5c_ul_dci stops before the format check (a DL DCI too): count only */
      k[R5S5_K_DCI] = U.x.n_dci, k[R5S5_K_NOCFG] = U.x.n_nocfg;
      continue;
    }
    const uint32_t cy = U.p->cyc() - c0;
    const uint64_t t_ready = U.p->now();
    s->t_rec = cy;
    k[R5S5_K_CYC_LAST] = cy;
    if (cy > k[R5S5_K_CYC_MAX])
      k[R5S5_K_CYC_MAX] = cy;
    int32_t slack = R5S5_SLACK_NONE;
    uint32_t k2 = 0;
    if (s->rc == R5C_UL_OK) {
      k2 = (((uint32_t)s->frame_tx & 1023u) * 20u + s->slot_tx + 20480u - ((uint32_t)sfn * 20u + (uint32_t)sl)) % 20480u;
      if (have_T) {
        const int64_t dl = (int64_t)T + (int64_t)k2 * 500 * (int64_t)R5MB_TICKS_PER_US - (int64_t)R5S5_D_UL_US * (int64_t)R5MB_TICKS_PER_US;
        slack = (int32_t)((dl - (int64_t)t_ready) / (int64_t)R5MB_TICKS_PER_US);
        kinc(R5S5_K_SLACK_N);
        if (!U.slack_min_set || slack < (int32_t)k[R5S5_K_SLACK_MIN_US])
          k[R5S5_K_SLACK_MIN_US] = (uint32_t)slack, U.slack_min_set = 1;
        if (slack < 0)
          kinc(R5S5_K_SLACK_NEG);
        else if (slack < 200)
          kinc(R5S5_K_SLACK_LT200);
      } else
        kinc(R5S5_K_NO_T);
    }
    s->pad[0] = (uint32_t)slack, s->pad[1] = k2;
    k[R5S5_K_DCI] = U.x.n_dci, k[R5S5_K_MINE] = U.x.n_mine, k[R5S5_K_OK] = U.x.n_ok, k[R5S5_K_JOB_OK] = U.x.n_job_ok;
    k[R5S5_K_NOTMINE] = U.x.n_notmine, k[R5S5_K_NOCFG] = U.x.n_nocfg, k[R5S5_K_DROP] = U.x.n_drop, k[R5S5_K_ASSERT] = U.x.n_assert;
    for (int b = 1; b <= 7; b++)
      k[R5S5_K_REF_CFG + b - 1] = U.x.n_refuse[b];
    if (s->rc == R5C_UL_OK && s->verdict)
      kinc(R5S5_K_JOB_REJ);
#ifdef R5S_UL2
    if (s->rc == R5C_UL_OK)
      r5s6_grant(s, sfn, sl, T, have_T);
#endif
    if (mode != R5C_MODE_SHADOW) {
      kinc(R5S5_K_NOPOST);
      continue;
    }
    void *b = r5mb_tx_claim(U.shd2);
    if (!b) { /* never block the R5: the agent counts the grant as a53_only */
      kinc(R5S5_K_SHD2_FULL);
      continue;
    }
    memcpy(b, s, sizeof *s);
    r5mb_tx_post(U.shd2, R5C_T_PUSCH_SHADOW, sizeof *s, abs);
    kinc(R5S5_K_POSTED);
  }
#ifdef R5S_UL2
  r5s6_group_done(sfn, sl, T, have_T); /* every C-RNTI UL DCI of this slot went through r5s6_grant */
#endif
}
