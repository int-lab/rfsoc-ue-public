/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s10f_ula.h: R5 agent: per-slot ledger of sent and missing uplink transmissions.
 */
#ifndef R5S10F_ULA_H
#define R5S10F_ULA_H
#include "r5s10f_blk.h"
static const char *const R10F_KN[R5S10F_K_N] = {R5S10F_K_NAMES};
static const char *const R10E_RN[6] = {R5S10E_RSV_NAMES};
static const volatile r5s10f_blk_t *r10f_blk(const volatile r5s10_rst_t *r)
{
  if (!r) return NULL;
  const volatile r5s10f_blk_t *b = (const volatile r5s10f_blk_t *)(const volatile void *)((const volatile uint8_t *)r + (R5S10F_OFF - R5S10_RST_OFF));
  return b->magic == R5S10F_MAGIC ? b : NULL;
}
static void r10f_live(const volatile r5s10_rst_t *r)
{
  const volatile r5s10f_blk_t *b = r10f_blk(r);
  if (!b) return;
  printf("R5S10F_LIVE pusch_exp %u sent %u dtx_slots %u (nogrant %u notpacked %u nojob %u) tail_late %u rec_miss %u; seg steps %u max %u us (%u B); "
         "hash chunks %u max %u us lag max %u us; urgent later %u; b1 %u; rsv fnv_by_job %u grant_wait %u/%u urgent %u orphan %u\n",
         b->k[R5S10F_K_PUSCH_EXP], b->k[R5S10F_K_PUSCH_SENT], b->k[R5S10F_K_PUSCH_DTX], b->k[R5S10F_K_DTX_NOGRANT], b->k[R5S10F_K_DTX_NOTPACKED],
         b->k[R5S10F_K_DTX_NOJOB], b->k[R5S10F_K_TAIL_LATE], b->k[R5S10F_K_REC_MISS], b->k[R5S10F_K_SEG_STEPS], b->k[R5S10F_K_SEG_MAX_US],
         b->k[R5S10F_K_SEG_MAX_BYTES], b->k[R5S10F_K_HASH_STEPS], b->k[R5S10F_K_HASH_MAX_US], b->k[R5S10F_K_HASH_LAG_MAX_US],
         b->k[R5S10F_K_URG_LATER], b->k[R5S10F_K_B1_NOHOLD], r->rsv[0], r->rsv[1], r->rsv[2], r->rsv[3], r->rsv[5]);
}
static int r10f_final(const volatile r5s10_rst_t *r)
{
  if (!r) return 1;
  printf("R5S10E_RSV");
  for (int i = 0; i < 6; i++) printf(" %s=%u", R10E_RN[i], r->rsv[i]);
  printf(" (r5shm + 0x%x)\n", (unsigned)(R5S10_RST_OFF + 40u));
  const volatile r5s10f_blk_t *b = r10f_blk(r);
  if (!b) { printf("R5S10F_FINAL absent (not an authority image)\n"); return 1; }
  printf("R5S10F_FINAL ver=%u", b->ver);
  for (int i = 0; i < R5S10F_K_N; i++) printf(" %s=%u", R10F_KN[i], b->k[i]);
  printf(" (r5shm + 0x%x)\n", (unsigned)R5S10F_OFF);
  const uint32_t ex = b->k[R5S10F_K_PUSCH_EXP], dx = b->k[R5S10F_K_PUSCH_DTX], ev = r->k[R5S10_K_DTX_NOBOX] + r->k[R5S10_K_DTX_LATE] +
    r->k[R5S10_K_DTX_ROOM] + r->k[R5S10_K_DTX_TOKEN] + r->k[R5S10_K_DTX_FENCED] + r->k[R5S10_K_DTX_CLAIM] + r->k[R5S10_K_DTX_BUSY] +
    r->k[R5S10_K_DTX_SKIP] + r->k[R5S10_K_DTX_NOT] + r->k[R5S10_K_DTX_RS] + r->k[R5S10_K_DTX_PLAN];
  printf("R5S10F_DTX PUSCH slots expected %u, sent %u, DTX %u (%.3f %%; compare the gNB's ulsch_DTX of OUR C-RNTI over the armed window): "
         "no grant at the R5 %u, grant seen not packed %u, packed no job %u; sent with a late tail %u; record-only / PUCCH slots %u, sent %u, "
         "nothing to send %u, MISSED %u (the gNB's pucch0_DTX side); KEEP %u, PRACH %u, slots counted %u (reused early %u); the DTX "
         "EVENTS %u (skip %u late %u nobox %u: one slot can count twice)\n",
         ex, b->k[R5S10F_K_PUSCH_SENT], dx, ex ? 100.0 * dx / ex : 0.0, b->k[R5S10F_K_DTX_NOGRANT], b->k[R5S10F_K_DTX_NOTPACKED],
         b->k[R5S10F_K_DTX_NOJOB], b->k[R5S10F_K_TAIL_LATE], b->k[R5S10F_K_REC_SLOTS], b->k[R5S10F_K_REC_SENT], b->k[R5S10F_K_REC_NOTHING],
         b->k[R5S10F_K_REC_MISS], b->k[R5S10F_K_KEEP], b->k[R5S10F_K_PRACH], b->k[R5S10F_K_FIN_SLOTS], b->k[R5S10F_K_OLD], ev,
         r->k[R5S10_K_DTX_SKIP], r->k[R5S10_K_DTX_LATE], r->k[R5S10_K_DTX_NOBOX]);
  const uint32_t dfr = b->k[R5S10F_K_HASH_DEFER], lv = b->k[R5S10F_K_LATE_EQ] + b->k[R5S10F_K_LATE_DIFF], lab = b->k[R5S10F_K_LATE_ABANDON];
  printf("R5S10F_STEP segment steps %u, longest %u us (%u B; must be <= 50); job check word: at the open (small jobs) %u, closed before it was "
         "complete %u -> background verdict: equal / named %u, DIFFERS %u, given up %u (a newer job closed first %u / its pid packed again %u), open "
         "%u; chunks %u, longest %u us, DONE -> background verdict max %u us; later segments sent urgent %u; B1 heads not held %u\n",
         b->k[R5S10F_K_SEG_STEPS], b->k[R5S10F_K_SEG_MAX_US], b->k[R5S10F_K_SEG_MAX_BYTES], b->k[R5S10F_K_HASH_INLINE], dfr,
         b->k[R5S10F_K_LATE_EQ], b->k[R5S10F_K_LATE_DIFF], lab, b->k[R5S10F_K_LATE_OPEN], lab - b->k[R5S10F_K_LATE_OPEN],
         dfr >= lv + lab ? dfr - lv - lab : 0u, b->k[R5S10F_K_HASH_STEPS], b->k[R5S10F_K_HASH_MAX_US], b->k[R5S10F_K_HASH_LAG_MAX_US],
         b->k[R5S10F_K_URG_LATER], b->k[R5S10F_K_B1_NOHOLD]);
  printf("R5S10F_MBENCH a full 8-KiB frame (1 008 words) store -> Normal-NC: per-word payload + check word %u ns, block copy %u ns, "
         "the check word alone %u ns (done %u: 1 = the two check words agree)\n",
         b->k[R5S10F_K_MB_SEG_OLD_NS], b->k[R5S10F_K_MB_SEG_NEW_NS], b->k[R5S10F_K_MB_HASH_NS], b->k[R5S10F_K_MB_DONE]);
  /* the A/B of the check-word loop on this board, the cold store (the segment step's split) and the UL-2 steps by kind */
  printf("R5S10G_MBENCH 8-KiB frame: check word %u ns (warm) / %u ns (cold store), per-word loop %u ns (warm); block copy %u ns "
         "(warm) / %u ns (cold store); check-word rate seed %u ticks/KiB; first-segment lead chunks %u\n",
         b->k[R5S10F_K_MB_HASH_NS], b->k[R5S10G_K_MB_HASH_COLD_NS], b->k[R5S10G_K_MB_HASH_SLOW_NS], b->k[R5S10F_K_MB_SEG_NEW_NS],
         b->k[R5S10G_K_MB_CPY_COLD_NS], b->k[R5S10G_K_TPK_SEED], b->k[R5S10G_K_LEAD]);
  {
    static const char *const kn[8] = {"import", "pack", "copy/segment", "fnv/check-word chunk", "bg (r5u2 check word / background verdict)",
                                      "post", "pullscan", "pull"};
    printf("R5S10G_STEPS guarded UL-2 steps by kind (count, total ms, mean us):");
    for (int i = 0; i < 8; i++) {
      const uint32_t n = b->k[R5S10G_K_ST_N1 + i], us = b->k[R5S10G_K_ST_US1 + i];
      printf(" %s %u %.1f %.1f;", kn[i], n, us / 1000.0, n ? (double)us / n : 0.0);
    }
    printf("\n");
  }
  { /* the split kinds */
    static const char *const kh[7] = {"job check-word chunk", "background verdict", "job close (no segment)", "import on the kept snapshot",
                                      "import poll (nothing to check)", "touch (next segment's lines)", "r5u2 check word in a segment gap"};
    printf("R5S10H_STEPS split kinds (count, total ms, mean us):");
    for (int i = 0; i < 7; i++) {
      const uint32_t n = b->k[R5S10H_K_ST_N9 + i], us = b->k[R5S10H_K_ST_US9 + i];
      printf(" %s %u %.1f %.1f;", kh[i], n, us / 1000.0, n ? (double)us / n : 0.0);
    }
    printf(" gap-bg steps %u, touch steps %u, boot cold check-word rate %u ticks/KiB\n", b->k[R5S10H_K_GAPBG], b->k[R5S10H_K_TOUCH], b->k[R5S10H_K_TPK_COLD]);
  }
  const int ok = (!ex || dx * 1000u <= ex * 5u) && b->k[R5S10F_K_SEG_MAX_US] <= 50u && b->k[R5S10F_K_OLD] == 0 && b->k[R5S10F_K_LATE_DIFF] == 0;
  printf("R5S10F_VERDICT DTX %s: PUSCH DTX slots %u of %u (<= 0.5 %%), longest segment step %u us (<= 50), ledger reuse %u, background "
         "differences %u (0; also in job_diff); background verdict coverage %u of %u closed-early jobs (information; HARD = S10_AUTH)\n",
         ok ? "PASS" : "FAIL", dx, ex, b->k[R5S10F_K_SEG_MAX_US], b->k[R5S10F_K_OLD], b->k[R5S10F_K_LATE_DIFF], lv, dfr);
  return ok;
}
#endif
