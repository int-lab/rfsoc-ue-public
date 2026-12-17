/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_rect.h: PDSCH rate-matching rectangles on the R5: interface.
 */
#ifndef R5C_RECT_H
#define R5C_RECT_H
#include <stdint.h>
#include "r5c_dci.h"
#include "r5c_msg.h"

typedef struct {
  int rc;            /* u5r_rects: 0, 5 (code 5: a row / pattern it refuses, > 8 rectangles) or -1 (bad input) */
  int n;             /* rectangles kept */
  r5c_rect_t r[16];
  uint8_t kind[16];  /* 1 NZP / TRS, 2 ZP, 3 SSB */
  int n_csi, n_ssb, n_pruned, n_dup, ssb_in_slot;
} r5c_rects_t;

/* the cell of a configuration (r5c_dlcfg_t ver 2: has_cell) -> the R5's u5r_ssb_t; 0 or -1 (no cell) */
int r5c_rect_cell(const r5c_dlcfg_t *c);
/* the rectangles of one PDSCH (the library's PDU incl. its CSI-RS list); rnti_type = OAI's nr_rnti_type_t (C-RNTI 0) */
int r5c_rects(const r5c_pdu_t *po, int rnti_type, int frame, int slot, r5c_rects_t *o);
/* the whole chain after the DCI: rectangles -> request (as r5c_req_from_oai packs it) -> r5c_pdsch_build. ctx / ndi /
  rnti / handle as the glue passes them to ue_fab_pdsch (ctx = HARQ pid for C-RNTI, ndi = the new-data bit the job
  carries). Returns the verdict exactly as the glue's ue_fab_pdsch returns it (0 send, code 2..7, 101 bad input,
  102 no cell) */
int r5c_pdsch_chain(const r5c_pdu_t *po, int rnti_type, int ctx, int ndi, uint16_t rnti, uint32_t handle, int frame, int slot,
                    uint32_t abs_slot, r5c_job_out_t *out, r5c_rects_t *rects);
/* counters: u5r_rects' first refusal reasons (U5R_WHY_*: ok, row, freq_domain, pattern, field, rectangles) */
extern uint32_t r5c_rect_why_n[6];
#endif
