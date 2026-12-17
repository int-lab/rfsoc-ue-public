/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s5_ula.h: R5 agent: forwards the uplink configuration and compares the R5's PUSCH jobs.
 */
/* the agent's UL-1 SHADOW part (r5s6_agent.c includes it once).
 *  forward  RL_T_UL1CFG (the glue's r5c_ul1cfg_t, re-logged every 1 s with its generation) -> CTL2 R5C_T_UL1CFG_CHUNK x 4 + _ACTIVE
 *           (r5u_publish, act = the R5's slot + 1) when the generation / checksum changed (retried while CTL2 is full);
 *           the TA inputs of the A53's jobs (RL_T_ULJOB nta / ta) -> R5C_T_ULTA (a new agent generation per change, from now on)
 *  compare each R5 record (SHD2 R5C_T_PUSCH_SHADOW, keyed by its TX slot) with the A53's live job of the same TX slot
 *           (RL_T_ULJOB): r5u_ext.h r5u_cmp's classes EQUAL / TA_LAG / MIXED / STALE / R5_REFUSED / OTHER, +
 *           a53_only (no R5 record) and r5_only (an R5 grant no A53 job came for); an R5 record with rc OAI_DROP /
 *           ASSERT against a real A53 job = OTHER (r5u_cmp would call it R5_REFUSED), so only the scope refusals
 *           (R5C_UL_REFUSE) are named
 *  timing   the R5's slack to the UL job deadline (record pad[0], us) - gate on the board: none < 0, < 200 us for <= 0.1 % */
#ifndef R5S5_ULA_H
#define R5S5_ULA_H
#include "r5s5_page.h"

#define R5S5_ULA_N 1024 /* TX slots (512 ms): the RECLOG reaches the agent 20-60 ms after the R5 record */
typedef struct {
  int on;
  /* configuration */
  r5c_ul1cfg_t cfg;
  int cfg_have, cfg_pending;
  uint32_t cfg_gen_pub, cfg_csum_pub, n_cfg_rec, n_cfg_pub, n_cfg_retry;
  /* TA */
  int32_t nta, ta;
  uint32_t ta_gen, ta_have, ta_pending, n_ta_pub;
  /* the R5's records by TX slot */
  struct { int valid; uint32_t a20; r5u_pusch_shd_t s; } tab[R5S5_ULA_N];
  uint64_t n_r5, n_r5_ok, n_r5_bad, n_a53, n_a53_only, n_r5_only, n_other_rc, cls[R5U_C_N];
  uint64_t n_slack, n_slack_neg, n_slack_lt200, n_mixed_skip;
  int32_t slack_min, slack_max;
  uint32_t n_printed;
} r5s5_ula_t;

static void ula_init(r5s5_ula_t *u) { memset(u, 0, sizeof *u); u->slack_min = 0x7FFFFFFF, u->slack_max = -0x7FFFFFFF; }

/* SHD2: one R5 record */
static void ula_r5(r5s5_ula_t *u, const void *b)
{
  r5u_pusch_shd_t s;
  memcpy(&s, b, sizeof s);
  u->n_r5++;
  if (s.rc != R5C_UL_OK && s.rc != R5C_UL_REFUSE && s.rc != R5C_UL_OAI_DROP && s.rc != R5C_UL_ASSERT) { u->n_r5_bad++; return; }
  if (s.rc == R5C_UL_OK) {
    u->n_r5_ok++;
    const int32_t sl = (int32_t)s.pad[0];
    if (sl != R5S5_SLACK_NONE) {
      u->n_slack++;
      if (sl < 0) u->n_slack_neg++;
      else if (sl < 200) u->n_slack_lt200++;
      if (sl < u->slack_min) u->slack_min = sl;
      if (sl > u->slack_max) u->slack_max = sl;
    }
  }
  /* the TX slot: OK / REFUSE (SRS / ANT) have it; a drop / assert has no TX slot -> keyed by nothing (counted only) */
  if (s.rc != R5C_UL_OK && !(s.rc == R5C_UL_REFUSE && s.frame_tx | s.slot_tx)) return;
  const uint32_t a20 = ((uint32_t)s.frame_tx & 1023u) * 20u + s.slot_tx;
  const uint32_t i = a20 % R5S5_ULA_N;
  if (u->tab[i].valid) u->n_r5_only++; /* overwritten unmatched: no A53 job came for it */
  u->tab[i].valid = 1, u->tab[i].a20 = a20, u->tab[i].s = s;
}

static void ula_cfg(r5s5_ula_t *u, const void *b)
{
  r5c_ul1cfg_t c;
  memcpy(&c, b, sizeof c);
  u->n_cfg_rec++, u->on = 1;
  if (c.magic != R5C_UL1CFG_MAGIC || c.size != sizeof c || r5c_ul1cfg_csum(&c) != c.csum) return;
  u->cfg = c, u->cfg_have = 1;
  if (c.gen != u->cfg_gen_pub || c.csum != u->cfg_csum_pub) u->cfg_pending = 1;
}

/* RECLOG: the A53's job of TX slot a20 */
static void ula_job(r5s5_ula_t *u, uint32_t a20, const void *b)
{
  rl_uljob_t j;
  memcpy(&j, b, sizeof j);
  u->on = 1, u->n_a53++;
  if (!u->ta_have || j.nta != u->nta || j.ta != u->ta) /* the A53's TA inputs changed: a new generation, forwarded at once */
    u->nta = j.nta, u->ta = j.ta, u->ta_gen++, u->ta_have = 1, u->ta_pending = 1;
  const uint32_t i = a20 % R5S5_ULA_N;
  if (!u->tab[i].valid || u->tab[i].a20 != a20) { u->n_a53_only++; return; }
  const r5u_pusch_shd_t *s = &u->tab[i].s;
  u->tab[i].valid = 0;
  int c = r5u_cmp(s, &j, u->ta_gen);
  if (c == R5U_C_R5_REFUSED && s->rc != R5C_UL_REFUSE) c = R5U_C_OTHER, u->n_other_rc++;
  u->cls[c]++;
  if (c == R5U_C_OTHER && u->n_printed++ < 5)
    printf("r5s5_agent: UL OTHER tx %u.%u: R5 rc %d refuse %d verdict %d nw %d tb %u@%u ta_gen %u / A53 nw %u rej %d verdict %d tb %u@%u "
           "n_pdus %u types %u\n", a20 / 20u, a20 % 20u, s->rc, s->refuse, s->verdict, s->nw,
           (unsigned)(s->tb_size_lo | (uint32_t)s->tb_size_hi << 16), s->tb_at, s->ta_gen, j.nw, j.rej_pusch, j.verdict, j.tb_nw, j.tb_at,
           j.n_pdus, j.types);
}

/* CTL2: the newest configuration + TA (r5_abs = the R5's current slot) */
static void ula_forward(r5s5_ula_t *u, r5mb_tx_t *t, uint32_t r5_abs)
{
  if (u->cfg_pending && u->cfg_have) {
    if (!r5u_publish(t, &u->cfg, r5_abs + 1u)) u->cfg_pending = 0, u->cfg_gen_pub = u->cfg.gen, u->cfg_csum_pub = u->cfg.csum, u->n_cfg_pub++;
    else u->n_cfg_retry++;
  }
  if (u->ta_pending) {
    const r5u_ta_t ta = {.gen = u->ta_gen, .abs_slot = r5_abs, .ta = u->ta, .n_ta_offset = (uint16_t)u->nta};
    if (!r5u_post_ta(t, &ta)) u->ta_pending = 0, u->n_ta_pub++;
  }
}

/* the r5s5 page (the R5's own counters) */
static const char *const r5s5_k_names[R5S5_K_N] = {R5S5_K_NAMES};
static void ula_page(const uint8_t *shm, char *out, size_t n)
{
  const r5s5_page_t *pg = (const r5s5_page_t *)(shm + R5S5_OFF);
  size_t o = (size_t)snprintf(out, n, "magic %s", pg->magic == R5S5_MAGIC ? "R5S5" : "NONE");
  for (int i = 0; i < R5S5_K_N && o < n; i++)
    o += (size_t)snprintf(out + o, n - o, i == R5S5_K_OCM_FNV_EXP || i == R5S5_K_OCM_FNV_GOT ? " %s=%08x" : i == R5S5_K_SLACK_MIN_US ? " %s=%d" : " %s=%u",
                          r5s5_k_names[i], i == R5S5_K_SLACK_MIN_US ? (unsigned)(int)pg->k[i] : pg->k[i]);
}

/* the verdict: OTHER 0, equal > 0, the R5's OCM OK, at most 10 % of the A53's jobs without an R5 record (HOLLOW
   guard), and on the board the timing gate; required = the stage demands it (a UE without UE_FAB_DL_RECLOG_UL = FAIL, not silence) */
static int ula_verdict(const r5s5_ula_t *u, const uint8_t *shm, int desk, int required)
{
  const r5s5_page_t *pg = (const r5s5_page_t *)(shm + R5S5_OFF);
  const int ocm = pg->magic == R5S5_MAGIC ? (int)pg->k[R5S5_K_OCM] : -1;
  char pgs[1600];
  ula_page(shm, pgs, sizeof pgs);
  printf("R5S5_PAGE %s\n", pgs);
  if (!u->on || !u->n_a53) {
    printf("R5S_VERDICT S1B_UL %s: no RL_T_ULJOB records (the UE binary needs UE_FAB_DL_RECLOG_UL=1); R5 records %llu, ocm %d\n",
           required ? "FAIL (required, NOT JUDGED)" : "NOT_JUDGED", (unsigned long long)u->n_r5, ocm);
    return required ? 0 : 1;
  }
  const int hollow = !u->cls[R5U_C_EQUAL] || u->n_a53_only * 10u > u->n_a53;
  const int slack_ok = u->n_slack > 0 && !u->n_slack_neg && u->n_slack_lt200 * 1000u <= u->n_slack;
  const int ok = ocm == R5S5_OCM_OK && !u->cls[R5U_C_OTHER] && !hollow && !u->n_r5_bad && (slack_ok || desk);
  printf("R5S_VERDICT S1B_UL %s: equal %llu, OTHER %llu (named: ta_lag %llu, mixed %llu, stale %llu, r5_refused %llu; a53_only %llu of %llu "
         "A53 jobs, r5_only %llu; drop/assert vs a real job %llu); R5 records %llu (ok %llu, bad %llu), ocm %d; configs logged %llu "
         "forwarded %llu (retries %llu), TA forwarded %llu; R5 slack to the UL deadline (T + K2 x 0.5 ms - 1.3 ms): n %llu min %d max %d us, "
         "< 200 us %llu, < 0 %llu%s%s\n",
         ok ? "PASS" : hollow ? "FAIL (HOLLOW)" : "FAIL", (unsigned long long)u->cls[R5U_C_EQUAL], (unsigned long long)u->cls[R5U_C_OTHER],
         (unsigned long long)u->cls[R5U_C_TA_LAG], (unsigned long long)u->cls[R5U_C_MIXED], (unsigned long long)u->cls[R5U_C_STALE],
         (unsigned long long)u->cls[R5U_C_R5_REFUSED], (unsigned long long)u->n_a53_only, (unsigned long long)u->n_a53,
         (unsigned long long)u->n_r5_only, (unsigned long long)u->n_other_rc, (unsigned long long)u->n_r5, (unsigned long long)u->n_r5_ok,
         (unsigned long long)u->n_r5_bad, ocm, (unsigned long long)u->n_cfg_rec, (unsigned long long)u->n_cfg_pub,
         (unsigned long long)u->n_cfg_retry, (unsigned long long)u->n_ta_pub, (unsigned long long)u->n_slack,
         u->n_slack ? u->slack_min : 0, u->n_slack ? u->slack_max : 0, (unsigned long long)u->n_slack_lt200,
         (unsigned long long)u->n_slack_neg, desk ? (slack_ok ? "; timing (desk: information) met" : "; timing (desk: information, NOT a failure) NOT met") : "",
         ocm != R5S5_OCM_OK ? "; the R5's OCM part is NOT running (overlay without the `sram` node?)" : "");
  return ok;
}
#endif
