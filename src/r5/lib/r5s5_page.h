/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s5_page.h: Shared page: uplink job statistics.
 */
/* Fixed-width fields, one writer, no dependency on the R5 code.
 * Place: the r5s page's unused tail (the DCI mirror ends at 0x1E100, the r5s1 extension starts at 0x20000; r5s_init zeroes it at boot). */
#ifndef R5S5_PAGE_H
#define R5S5_PAGE_H
#include <stdint.h>

#define R5S5_OFF 0x1F000u
#define R5S5_BYTES 0x400u
#define R5S5_MAGIC 0x35533552u /* "R5S5" */
#define R5S5_VERSION 1u

/* OCM state (k[R5S5_K_OCM]): the UL-1 code + data live in the OCM window 0xFFFC0000 (128 KiB, remoteproc `sram` carve-out of the
   overlay r5fss_lockstep_ocm.dtbo); the R5 checks the loaded bytes against the build's FNV before it calls anything there */
enum { R5S5_OCM_UNCHECKED = 0, R5S5_OCM_OK = 1, R5S5_OCM_BAD = 2 };

enum {
  R5S5_K_OCM = 0, R5S5_K_OCM_FNV_EXP, R5S5_K_OCM_FNV_GOT, R5S5_K_OCM_BYTES,
  R5S5_K_GROUPS, R5S5_K_DCI, R5S5_K_MINE, R5S5_K_OK, R5S5_K_JOB_OK, R5S5_K_JOB_REJ, R5S5_K_NOTMINE, R5S5_K_NOCFG, R5S5_K_DROP,
  R5S5_K_ASSERT, R5S5_K_REF_CFG, R5S5_K_REF_NBITS, R5S5_K_REF_CSI, R5S5_K_REF_SRS, R5S5_K_REF_PID, R5S5_K_REF_MIMO, R5S5_K_REF_ANT,
  R5S5_K_CHUNK, R5S5_K_ACTIVE, R5S5_K_REJECT, R5S5_K_SUPERSEDED, R5S5_K_APPLIED, R5S5_K_APPLY_ERR, R5S5_K_APPLY_RC, R5S5_K_CFG_GEN,
  R5S5_K_TA_MSG, R5S5_K_TA_GEN, R5S5_K_POSTED, R5S5_K_SHD2_FULL, R5S5_K_NOPOST, R5S5_K_CTL2_OFF, R5S5_K_GROUP_OFF,
  R5S5_K_CYC_LAST, R5S5_K_CYC_MAX, R5S5_K_SLACK_N, R5S5_K_SLACK_MIN_US, R5S5_K_SLACK_NEG, R5S5_K_SLACK_LT200, R5S5_K_NO_T,
  R5S5_K_N
};
#define R5S5_K_NAMES                                                                                                               \
  "ocm", "ocm_fnv_exp", "ocm_fnv_got", "ocm_bytes", "groups", "dci", "mine", "ok", "job_ok", "job_rej", "notmine", "nocfg", "drop", \
  "assert", "ref_cfg", "ref_nbits", "ref_csi", "ref_srs", "ref_pid", "ref_mimo", "ref_ant", "chunk", "active", "reject",           \
  "superseded", "applied", "apply_err", "apply_rc", "cfg_gen", "ta_msg", "ta_gen", "posted", "shd2_full", "nopost", "ctl2_off",    \
  "group_off", "cyc_last", "cyc_max", "slack_n", "slack_min_us", "slack_neg", "slack_lt200", "no_t"

typedef struct {
  volatile uint32_t magic, version, bytes, n_k;
  volatile uint32_t k[R5S5_K_N];
} r5s5_page_t;
_Static_assert(sizeof(r5s5_page_t) <= R5S5_BYTES, "r5s5 page");

/* the record's extra words (r5u_pusch_shd_t.pad[0..1], r5u_ctl.h): pad[0] = the R5's slack to the UL job deadline in us
   (T(DCI slot) + K2 x 500 us - 1.3 ms - the time the job words were ready; INT32_MIN = no T(n) for the DCI's slot), pad[1] = K2 */
#define R5S5_SLACK_NONE ((int32_t)0x80000000)
#define R5S5_D_UL_US 1300 /* the board's UL job deadline before air (the glue's late guard: D_ul 1 100 + transit 200 us) */

#endif
