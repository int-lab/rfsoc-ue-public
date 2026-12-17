/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_fab_abi.h: Interface between the glue and the plugin's transport.
 */
/* rfsoc_ue_fab_abi.h - plugin 2.0: the ABI between OAI's glue executables/ue_fab.c and the radio plugin's transport.
 * The glue looks up two functions with dlsym: int ue_fab_tp_open(ue_fab_tp_t *tp, ue_fab_rx_cb_t rx, void *ctx);
 * fills tp->send / tp->ctx, opens the record port int ue_fab_tp_reg(int id, uint64_t arg0, uint64_t arg1); u9_words.h
 * is shared as is. */
#ifndef RFSOC_UE_FAB_ABI_H
#define RFSOC_UE_FAB_ABI_H
#include <stdint.h>
#include "u9_words.h"

/* = ue_fab_jobs.h UE_FAB_* stage bits */
enum { P2_FAB_PDSCH = 1, P2_FAB_MEAS = 2, P2_FAB_UL = 4, P2_FAB_PDCCH = 8 };

typedef struct {            /* = ue_fab_job_t */
  int stage;
  int frame, slot;
  uint32_t tag;
  int lane_bits;
  u9w_buf_t w;
  int verdict;
  uint64_t ts;
  uint32_t tbs;
  int n_rej_ss;
  int ports;
} p2_fab_job_t;

typedef struct p2_fab_tp {  /* = ue_fab_tp_t */
  void *ctx;
  int (*send)(struct p2_fab_tp *tp, const p2_fab_job_t *job);
} p2_fab_tp_t;

/* p / len = the packet's payload (valid during the call). Called from the plugin's record thread. */
typedef void (*p2_fab_rx_cb_t)(void *ctx, int type, int flags, uint32_t aux0, uint32_t aux1, const uint8_t *p, int len);

/* plugin2/scripts/check_consts.sh compares every value with the header */
#define P2_T_REG 0x05
#define P2_T_PDSCH_JOB 0x12
#define P2_T_TB_REC 0x13
#define P2_T_PDCCH_JOB 0x14
#define P2_T_DCI_REC 0x15
#define P2_T_UL_JOB 0x16
#define P2_T_UL_STAT 0x17
#define P2_T_MEAS_JOB 0x18
#define P2_T_MEAS_REC 0x19
#define P2_T_SLOT_TICK 0x1A
#define P2_T_STATS 0x1B
#define P2_F_FIRST 0x1
#define P2_F_LAST 0x2
#define P2_F_PAYLOAD 0x4
#define P2_F_LOSS 0x8
#define P2_F_TSEST 0x10
#define P2_MAXP 8064
#define P2_PDSCH_JOB_B 112
#define P2_MEAS_JOB_B 16
#define P2_PDCCH_JOB_MAXB 2048
#define P2_UL_JOB_MAXB 65528
#define P2_U6_MAGIC 0x55360001u
#define P2_REG_STREAM2 0x16
#define P2_REG_HOSTMASK 0x17
#define P2_REG_TICKLEAD 0x18
#define P2_REG_FAB_EN 0x19
#define P2_REG_FAB_RST 0x1A
#define P2_REG_STATS 0x1B
#define P2_REC_PORT 50132
#define P2_TK_WORDS 16
#define P2_ST_WORDS 64
/* 70 words also taken; a 64-word record stays valid (older boards) */
#define P2_FAB_UCI 64
#define P2_T_UCI_JOB 0x1D
#define P2_UCI_JOB_MINB 40
#define P2_UCI_JOB_MAXB 104
#define P2_ST_WORDS_MAX 84 /* ue_recmux 1.3: 64 + jd_ucnt 6 (64..69) + fork fk_ev / fk_drop (70, 71); ue_recmux 1.4: + fp_st 12 (72..83) */
#define P2_FAB_STG 128     /* F-PUSCH: a UL_STAGE message, UQ1 type 0x1E (ue_jobdmx 1.2 lane l_stg) */
#define P2_T_STG 0x1E
#define P2_STG_MAXB 8000   /* one message per 8-kB frame (FIRST | LAST), >= 2 words, h0 [7:0] = 0x47 */
#define P2_T_ULG_REC 0x1F  /* board -> host: ULG_REC, 9 x 64-bit words = 18 UQ1 samples; fewer = a fragment (FAB_RST RECORDS) */
#endif
