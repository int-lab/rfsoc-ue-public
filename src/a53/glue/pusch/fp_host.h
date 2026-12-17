/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fp_host.h: F-PUSCH host side: interface of fp_host.c.
 */
#ifndef FP_HOST_H
#define FP_HOST_H
#include <stdint.h>
#include "ue_fpusch.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t len;
  uint8_t lcid, lcg;
  const uint8_t *bytes;
} fph_ent_t;

typedef struct {       /* optional control words; present = the bit is set in `ctl` */
  unsigned ctl;        /* bit 0 c0, bit 1 c1, bit 2 c2, bit 3 c3 */
  /* c0 */
  int arm;             /* 1 arm from (frame, slot), 0 disarm from (frame, slot) */
  uint16_t frame;
  uint8_t slot;
  uint16_t crnti;
  uint16_t gen;        /* 0 = a board without the table-generation word: the old behaviour */
  int bsr_per, phr_pend, inv_all, tat_valid, ndi_reset;
  uint8_t bsr_seq, phr_seq;
  int16_t ta_cur;
  uint16_t ta_slot;    /* IGNORED: c1 [57:48] is reserved; the encoder writes 0 */
  /* c2 */
  int8_t p_o_pusch, f_pc;
  int16_t a_pl;
  int a_nonint;
  /* c3 */
  uint32_t tat_end;    /* frame * 20 + slot (mod 20480) */
  int tat_inf;         /* timeAlignmentTimer infinity */
} fph_ctl_t;

/* one UL_STAGE message into w (capacity cap words); returns the word count, or -1 (too big / bad argument) */
int fph_stage(uint64_t *w, int cap, int queue, uint8_t epoch, uint16_t seq, const fph_ent_t *e, int n_ent,
              uint8_t lc_rows, const int32_t *lc_base, const fph_ctl_t *c);

/* ULG_REC */
typedef struct {
  uint32_t v[RF_N];    /* every field but the two 64 / 32-bit ones */
  uint64_t bsr;
  uint32_t crc;
} fph_rec_t;
int fph_rec_parse(const uint64_t *w, int n, fph_rec_t *r); /* 0 ok, -1 length / magic */
/* frm_off[s] = the smallest k2 (1..15) of any valid context's TDA that fits UL slot s from a PDCCH slot (not a U
 * slot; an S slot needs S >= s_ul_first), 0 = none. fph_arm_order_ok: 1 when no job can overtake an earlier slot's
 * job: for every UL-capable t < t' (two periods), every PDCCH slot that can grant t' lies strictly after dec(t) = t -
 * frm_off[t] (dec(t) = t when frm_off[t] = 0); else 0 and a reason in why. */
struct fp_cfg_s;
void fph_frm_off(const void *cfg, uint8_t frm_off[20]);
int fph_arm_order_ok(const void *cfg, char *why, int why_len);
const char *fph_rec_name(int f);

#ifdef __cplusplus
}
#endif
#endif
