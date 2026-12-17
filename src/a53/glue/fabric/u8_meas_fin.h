/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u8_meas_fin.h: CSI measurement finisher: interface.
 */
/* measurement finisher: turns one CSI_MEAS record (and the CSIIM_MEAS record before it) into what OAI's PHY sends to
  the MAC (fapi_nr_l1_measurements_t: RSRP dBm, RI, PMI, CQI). Built from OAI's own code: u8_meas_fin.c #includes
  OAI v3.0.0's csi_rx.c (unchanged) and calls its functions for RI, PMI, CQI and dB; the few lines
  that sit inside OAI's "accumulate" functions (the RSRP / noise divisions, the CSI-IM noise formula, the filt24
  interpolation and log2_maxh) are copied with their line numbers. Modes
  U8_FIN_OAI  OAI's widths: uint32 RSRP sum, int32 CSI-IM sums, int64 -> uint32 gap noise, the signed SINR passed as
  unsigned to the CQI table (so SINR < 0 -> CQI 15). Default; all checks.
  U8_FIN_STD exact sums (no wraps), SINR < 0 -> CQI 0 (the table's low end), no division by zero. Everything else
  as OAI. It runs inside the UE program; tests can run it on stored records. */

#ifndef U8_MEAS_FIN_H
#define U8_MEAS_FIN_H
#include <stdint.h>

typedef enum { U8_FIN_OAI = 0, U8_FIN_STD = 1 } u8_fin_mode_t;

typedef struct { int16_t r, i; } u8_c16_t;

typedef struct {
  int n_fft, nrx, ports, start_rb, nr_of_rbs, freq_density, bitmap;
  int rx_gain_term; /* (int)rx_gain - (int)rx_gain_offset of the RX chain */
} u8_fin_cfg_t;

typedef struct { /* CSI_MEAS (exact sums; for nrx > 1 over all RX antennas, as OAI's accumulators) */
  uint64_t rsrp_sum;
  uint32_t meas_count;
  int64_t gsr, gsi;
  uint64_t gsr2, gsi2;
  int64_t gn;
  const u8_c16_t *ls; /* [nrx][nr_of_rbs][ports], RB start_rb first; RBs the density skips are 0 */
} u8_csi_rec_in_t;

typedef struct { /* CSIIM_MEAS */
  int64_t sr, si;
  uint64_t sr2, si2;
  int64_t count;
} u8_im_rec_in_t;

typedef struct { /* across occasions: OAI's csi_im_meas_computed is set once and never cleared */
  int im_computed;
  uint32_t im_power;
} u8_fin_state_t;

typedef struct {
  uint32_t rsrp, noise, noise_used;
  int rsrp_dBm;
  int16_t log2_maxh;
  uint8_t ri, i11, i12, i13, i2, cqi;
  int32_t sinr;
  int oai_crash;    /* OAI would divide by zero here (gap count 0); the outputs are the standard mode's guard */
  u8_c16_t *interp; /* optional: [nrx][ports][n_fft] interpolated channel */
} u8_fin_out_t;

/* CSI-IM record -> state (interference + noise power). Returns 1 if OAI would divide by zero (count 0): the state is
   then left unchanged. */
int u8_fin_im(u8_fin_state_t *st, const u8_im_rec_in_t *r, u8_fin_mode_t mode);
/* CSI-RS record -> measurements */
void u8_fin_csi(const u8_fin_state_t *st, const u8_fin_cfg_t *c, const u8_csi_rec_in_t *r, u8_fin_mode_t mode, u8_fin_out_t *o);
#endif
