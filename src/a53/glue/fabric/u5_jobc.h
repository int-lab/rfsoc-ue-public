/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u5_jobc.h: PDSCH job compiler: interface.
 */
/* job compiler as a C library. Input: OAI's UE PDSCH PDU (fapi_nr_dl_config_dlsch_pdu_rel15_t, as the UE MAC hands it
 * to the PHY = test point D-o) plus what the PDU does not carry (frame, slot, RNTI, HARQ context, NDI, handle, FFT
 * size, the rate-matching rectangles of the job compiler).
 * Output: the 640-bit front descriptor (hls/common/ue_u5.h ue_job_pack), the 4 back job words (d9.h + context, as
 * hls/tb/tb_u5_back.cpp send_words) and the coding parameters. G, E and the segmentation come from OAI's own functions
 * (nr_get_G, nr_get_E, nr_segmentation in libPHY_NR_COMMON.a); k0 / Ncb (TS 38.212 5.4.2.1) and the reject rule are
 * this file's. Checked against the Python job compiler (scripts/u5_job.py) by jobc_test (scripts/run_jobc.sh). */
#ifndef U5_JOBC_H
#define U5_JOBC_H
#include <stdint.h>
#include "fapi_nr_ue_interface.h"
#define U5_JOBC_NMASK 8
typedef struct { uint16_t sym; uint16_t rb0, rb1, pat; uint8_t par; } u5_rect_t;   /* as the job file's maskN */
typedef struct {
  int frame, slot, fft, ctx, ndi, rnti;
  uint32_t handle;
  int n_rect;
  u5_rect_t rect[16];
} u5_jobc_in_t;
typedef struct {
  int rej;                       /* front reject code (scripts/u5_job.py REJ), 0 = decode */
  uint32_t G, G_direct, TBS, BG, C, K, Z, F, Kp, E1, E2, first_rE2, Ncb, k0, N, tbslbrm, qm, rv;
  uint8_t desc[80];              /* front descriptor, little-endian */
  uint64_t w[4];                 /* back job words */
} u5_jobc_out_t;
int u5_jobc(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_jobc_in_t *in, u5_jobc_out_t *o);
#endif
