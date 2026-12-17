/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * u8_meas_fin.c: CSI measurement finisher: the fabric's sums -> RSRP, RI, PMI, CQI with OAI's own functions.
 */
/* measurement finisher (API and modes: u8_meas_fin.h). OAI's csi_rx.c is #included unchanged: RI
  (nr_csi_rs_ri_estimation), PMI + precoded SINR (nr_csi_rs_pmi_estimation), CQI (nr_csi_rs_cqi_estimation) and
  dB_fixed are OAI's own functions; the copied lines carry their csi_rx.c line numbers. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "openair1/PHY/NR_UE_TRANSPORT/csi_rx_oai.c"
#include "u8_meas_fin.h"

int u8_fin_im(u8_fin_state_t *st, const u8_im_rec_in_t *r, u8_fin_mode_t mode)
{
  if (r->count == 0)
    return 1; /* csi_rx.c:1071 divides by count */
  uint32_t p;
  if (mode == U8_FIN_OAI) {
    /* csi_rx.c:1020-1074 with int32 sums: the exact sums mod 2^32; two's-complement wraps made explicit (OAI's signed
       overflow is undefined; x86 GCC wraps, which test cases show) */
    const int32_t count = (int32_t)r->count, sum_re = (int32_t)(uint32_t)r->sr, sum_im = (int32_t)(uint32_t)r->si;
    const int32_t sum2_re = (int32_t)(uint32_t)r->sr2, sum2_im = (int32_t)(uint32_t)r->si2;
    const int32_t power_re = (int32_t)((uint32_t)(sum2_re / count) - (uint32_t)((sum_re / count) * (sum_re / count)));
    const int32_t power_im = (int32_t)((uint32_t)(sum2_im / count) - (uint32_t)((sum_im / count) * (sum_im / count)));
    p = (uint32_t)power_re + (uint32_t)power_im;
  } else {
    const int64_t c = r->count;
    int64_t v = (int64_t)r->sr2 / c - (r->sr / c) * (r->sr / c) + (int64_t)r->si2 / c - (r->si / c) * (r->si / c);
    p = v < 0 ? 0 : v > (int64_t)UINT32_MAX ? UINT32_MAX : (uint32_t)v;
  }
  st->im_power = p; /* csi_rx.c:1151-1152: interference_plus_noise_power, csi_im_meas_computed = true (never cleared) */
  st->im_computed = 1;
  return 0;
}

static PHY_VARS_NR_UE *fin_ue;

void u8_fin_csi(const u8_fin_state_t *st, const u8_fin_cfg_t *c, const u8_csi_rec_in_t *r, u8_fin_mode_t mode, u8_fin_out_t *o)
{
  const int N = c->n_fft, P = c->ports, nrx = c->nrx;
  u8_c16_t *keep = o->interp;
  memset(o, 0, sizeof(*o));
  o->interp = keep;
  if (!fin_ue)
    fin_ue = calloc(1, sizeof(*fin_ue));
  NR_DL_FRAME_PARMS *fp = &fin_ue->frame_parms;
  fp->nb_antennas_rx = nrx;
  fp->ofdm_symbol_size = N;
  fp->symbols_per_slot = 14;
  fp->samples_per_slot_wCP = 14 * N;
  fapi_nr_dl_config_csirs_pdu_rel15_t pdu = {0};
  pdu.start_rb = c->start_rb;
  pdu.nr_of_rbs = c->nr_of_rbs;
  pdu.freq_density = c->freq_density;
  pdu.measurement_bitmap = c->bitmap;

  /* ---- RSRP (csi_rx.c:238-241) ---- */
  if (mode == U8_FIN_OAI) {
    const uint32_t rsrp_sum = (uint32_t)r->rsrp_sum; /* OAI's uint32 accumulator */
    const uint16_t meas_count = (uint16_t)r->meas_count;
    o->rsrp = rsrp_sum / meas_count;
    o->rsrp_dBm = dB_fixed(o->rsrp) + 30 - SQ15_SQUARED_NORM_FACTOR_DB - c->rx_gain_term - dB_fixed(N);
  } else {
    const uint64_t v = r->rsrp_sum / r->meas_count;
    o->rsrp = v > UINT32_MAX ? UINT32_MAX : (uint32_t)v;
    o->rsrp_dBm = dB_fixed64(v) + 30 - SQ15_SQUARED_NORM_FACTOR_DB - c->rx_gain_term - dB_fixed(N);
  }
  /* ---- gap noise (csi_rx.c:243-244, int64 arithmetic, assigned to uint32) ---- */
  if (r->gn == 0) {
    o->oai_crash = 1;
    o->noise = 0;
  } else {
    const int64_t n_count = r->gn, sum_nr = r->gsr, sum_ni = r->gsi, sum_nr2 = (int64_t)r->gsr2, sum_ni2 = (int64_t)r->gsi2;
    const int64_t v = sum_nr2 / n_count - (sum_nr / n_count) * (sum_nr / n_count) + sum_ni2 / n_count - (sum_ni / n_count) * (sum_ni / n_count);
    if (mode == U8_FIN_OAI)
      o->noise = (uint32_t)v;
    else
      o->noise = v < 0 ? 0 : v > (int64_t)UINT32_MAX ? UINT32_MAX : (uint32_t)v;
  }
  if (c->bitmap == 1)
    return; /* RSRP only: OAI does no channel estimation (csi_rx.c:1234) */

  /* ---- interpolation + log2_maxh (csi_rx.c:313-367, copied) ---- */
  c16_t (*itp)[P][N] = aligned_alloc(64, sizeof(c16_t) * nrx * P * N);
  memset(itp, 0, sizeof(c16_t) * nrx * P * N);
  const int stop_rb = c->start_rb + c->nr_of_rbs;
  int maxh = 0;
  for (int ant_rx = 0; ant_rx < nrx; ant_rx++) {
    for (int rb = c->start_rb; rb < stop_rb; rb++) {
      if (c->freq_density <= 1 && c->freq_density != (rb % 2))
        continue;
      uint16_t k = rb * NR_NB_SC_PER_RB;
      for (uint16_t port_tx = 0; port_tx < P; port_tx++) {
        const u8_c16_t l = r->ls[((size_t)ant_rx * c->nr_of_rbs + (rb - c->start_rb)) * P + port_tx];
        const c16_t csi_rs_ls_estimated_channel16 = {.r = l.r, .i = l.i};
        c16_t *csi_rs_estimated_channel16 = &itp[ant_rx][port_tx][k];
        if (k == 0) {
          multadd_real_vector_complex_scalar(filt24_start, csi_rs_ls_estimated_channel16, csi_rs_estimated_channel16, 24);
        } else if (rb == (stop_rb - 1)) {
          multadd_real_vector_complex_scalar(filt24_end, csi_rs_ls_estimated_channel16, csi_rs_estimated_channel16 - 12, 24);
        } else {
          multadd_real_vector_complex_scalar(filt24_middle, csi_rs_ls_estimated_channel16, csi_rs_estimated_channel16 - 12, 24);
        }
      }
    }
    if (c->bitmap == 0)
      continue;
    for (int rb = c->start_rb; rb < stop_rb; rb++) {
      if (c->freq_density <= 1 && c->freq_density != (rb % 2))
        continue;
      uint16_t k = rb * NR_NB_SC_PER_RB;
      for (uint16_t port_tx = 0; port_tx < P; port_tx++) {
        c16_t *h = &itp[ant_rx][port_tx][k];
        maxh = cmax3(maxh, abs(h->r), abs(h->i));
      }
    }
  }
  int16_t log2_maxh = 0;
  if (c->bitmap > 1)
    log2_maxh = log2_approx(maxh - 1);
  o->log2_maxh = log2_maxh;

  /* ---- RI, PMI, SINR, CQI (csi_rx.c:1245-1270, OAI's functions) ---- */
  uint8_t ri = 0;
  if (c->bitmap & 2)
    ri = nr_csi_rs_ri_estimation(fin_ue, &pdu, P, (const c16_t(*)[P][N])itp, log2_maxh);
  csi_rs_pmi_t pmi = {0};
  uint8_t cqi = 0;
  int32_t sinr = 0;
  const uint32_t noise_used = st->im_computed ? st->im_power : o->noise;
  if (c->bitmap & 8) {
    nr_csi_rs_pmi_estimation(fin_ue, &pdu, P, (const c16_t(*)[P][N])itp, noise_used, ri, &pmi, &sinr);
    if (c->bitmap & 16) {
      if (mode == U8_FIN_OAI)
        nr_csi_rs_cqi_estimation(sinr, &cqi); /* int32 -> uint32, as in OAI */
      else
        nr_csi_rs_cqi_estimation(sinr < 0 ? 0 : (uint32_t)sinr, &cqi);
    }
  }
  o->noise_used = noise_used;
  o->ri = ri;
  o->i11 = pmi.i_1_1;
  o->i12 = pmi.i_1_2;
  o->i13 = pmi.i_1_3;
  o->i2 = pmi.i_2;
  o->sinr = sinr;
  o->cqi = cqi;
  if (o->interp)
    memcpy(o->interp, itp, sizeof(c16_t) * nrx * P * N);
  free(itp);
}
