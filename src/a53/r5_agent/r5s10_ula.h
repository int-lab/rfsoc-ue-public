/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s10_ula.h: R5 agent: view of the optional uplink-job hand-over.
 */
#ifndef R5S10_ULA_H
#define R5S10_ULA_H
#include "r5s10_auth.h"
static const char *const R10_KN[R5S10_K_N] = {R5S10_K_NAMES};
#include "r5s10f_ula.h"
static uint32_t r10_dtx(const volatile r5s10_rst_t *r)
{
  return r->k[R5S10_K_DTX_NOBOX] + r->k[R5S10_K_DTX_LATE] + r->k[R5S10_K_DTX_ROOM] + r->k[R5S10_K_DTX_TOKEN] + r->k[R5S10_K_DTX_FENCED] +
         r->k[R5S10_K_DTX_CLAIM] + r->k[R5S10_K_DTX_BUSY] + r->k[R5S10_K_DTX_SKIP] + r->k[R5S10_K_DTX_NOT] + r->k[R5S10_K_DTX_RS] +
         r->k[R5S10_K_DTX_PLAN];
}
/* the authority area's status block, if this is an authority image (else NULL) */
static const volatile r5s10_rst_t *r10_rst(const uint8_t *area)
{
  if (!area) return NULL;
  const volatile r5s10_rst_t *r = (const volatile r5s10_rst_t *)(area + (R5S10_RST_OFF - R5S10_AREA_OFF));
  return r->magic == R5S10_MAGIC_RST && r->cap == 1u ? r : NULL;
}
static int r10_verdict(const volatile r5s10_rst_t *r, uint64_t cls_dtx, uint64_t cls_other, uint64_t cls_eq)
{
  if (!r) return 1;
  printf("R5S10_RST mode=%u hb=%u rd=%u last_tx_u=%u", r->mode, r->hb, r->rd, r->last_tx_u);
  for (int i = 0; i < R5S10_K_N; i++) printf(" %s=%u", R10_KN[i], r->k[i]);
  printf("\n");
  const uint32_t ps = r->k[R5S10_K_PUSCH_SENT], dtx = r10_dtx(r);
  const int ok = r->k[R5S10_K_TO_AUTH] > 0 && ps > 0 && r->k[R5S10_K_JOB_DIFF] == 0 && cls_other == 0 && r->k[R5S10_K_FRAMES] > 0 &&
                 r->k[R5S10_K_SEG_LATE] == 0;
  printf("R5S_VERDICT S10_AUTH %s: R5 UL jobs %u (PUSCH %u, record-only %u), job = the A53's would-be job %u / differs %u, TB compares: equal %llu "
         "OTHER %llu dtx %llu; R5 DTX %u (%.2f %% of PUSCH sent + DTX: nobox %u late %u room %u token %u fenced %u claim %u busy %u skip %u "
         "no_T %u ring %u plan %u), cut after the first segment %u, PRACH-slot drops %u, KEEP %u; ring S: UL frames %u, DL frames refused by the "
         "UL reservation %u; box taken %u late %u torn %u old %u; lead at the job's claim min %u us, segment gap max %u us; lead in force %u us, "
         "segments after the fabric's D_ul %u (must be 0), M9 retransmissions %u (named), LC changes held to a clean point %u\n",
         ok ? "PASS" : "FAIL", r->k[R5S10_K_JOBS], ps, r->k[R5S10_K_RECONLY], r->k[R5S10_K_JOB_EQ], r->k[R5S10_K_JOB_DIFF],
         (unsigned long long)cls_eq, (unsigned long long)cls_other, (unsigned long long)cls_dtx, dtx, 100.0 * dtx / (double)(ps + dtx ? ps + dtx : 1),
         r->k[R5S10_K_DTX_NOBOX], r->k[R5S10_K_DTX_LATE], r->k[R5S10_K_DTX_ROOM], r->k[R5S10_K_DTX_TOKEN], r->k[R5S10_K_DTX_FENCED],
         r->k[R5S10_K_DTX_CLAIM], r->k[R5S10_K_DTX_BUSY], r->k[R5S10_K_DTX_SKIP], r->k[R5S10_K_DTX_NOT], r->k[R5S10_K_DTX_RS], r->k[R5S10_K_DTX_PLAN],
         r->k[R5S10_K_FENCED_MID], r->k[R5S10_K_PRACH_DROP], r->k[R5S10_K_KEEP], r->k[R5S10_K_FRAMES], r->k[R5S10_K_DL_REF_RES],
         r->k[R5S10_K_BOX_TAKEN], r->k[R5S10_K_BOX_LATE], r->k[R5S10_K_BOX_TORN], r->k[R5S10_K_BOX_OLD],
         r->k[R5S10_K_LEAD_MIN_US] == 0xFFFFFFFFu ? 0u : r->k[R5S10_K_LEAD_MIN_US], r->k[R5S10_K_SEG_GAP_MAX], r->k[R5S10_K_LEAD_US],
         r->k[R5S10_K_SEG_LATE], r->k[R5S10_K_JOB_M9RETX], r->k[R5S10_K_CFG_DEFER]);
  (void)r10f_final(r);
  return ok;
}
#endif
