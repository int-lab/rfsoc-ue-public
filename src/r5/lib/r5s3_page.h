/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s3_page.h: Shared page: PDCCH template statistics.
 */
#ifndef R5S3_PAGE_H
#define R5S3_PAGE_H
#include <stdint.h>

#define R5S3_OFF 0x3F000u          /* inside the r5s2 page's 16 KiB (R5S2_OFF 0x3C000 + 0x3000: after its statistics, not used by it) */
#define R5S3_BYTES 0x400u
#define R5S3_MAGIC 0x33533552u     /* "R5S3" */
#define R5S3_VERSION 1u
#define R5S3_TS_GUARD (1u << 11)   /* r5t_cfg_t.scope bit the AGENT sets on a guard trip (the R5 refuses that generation: scope) */

enum {
  R5S3_K_TM_CHUNK = 0, R5S3_K_TM_ACTIVE, R5S3_K_TM_BAD, R5S3_K_PC_BAD, R5S3_K_COMPUTED, R5S3_K_TSCOPE, R5S3_K_GUARD_GEN,
  R5S3_K_PEND_REPLACED, R5S3_K_LATE_PUB, R5S3_K_LATE_SCOPE, R5S3_K_LATE_GEN, R5S3_K_LATE_SLOTS, R5S3_K_GEN_LAST, R5S3_K_ACT_A20,
  R5S3_K_NTMPL, R5S3_K_CYC_LAST, R5S3_K_CYC_MAX, R5S3_K_ASSERT_LINE, R5S3_K_N
};
#define R5S3_K_NAMES                                                                                                             \
  "tm_chunk", "tm_active", "tm_bad", "pc_bad", "computed", "tscope", "guard_gen", "pend_replaced", "late_pub", "late_scope",       \
  "late_gen", "late_slots", "gen_last", "act_a20", "ntmpl", "cyc_last", "cyc_max", "assert_line"

typedef struct {
  volatile uint32_t magic, version, bytes, n_k;
  volatile uint32_t k[R5S3_K_N];
} r5s3_page_t;
_Static_assert(sizeof(r5s3_page_t) <= R5S3_BYTES, "r5s3 page");

#endif
