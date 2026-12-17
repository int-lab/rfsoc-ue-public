/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u8_pack.c: Measurement (CSI-RS / CSI-IM) job compiler and 128-bit job-word packer.
 */
/* MEAS job compiler (struct form) + job-word packer. See u8_pack.h. */
#include <string.h>
#include "u8_pack.h"
#include "PHY/nr_phy_common/inc/nr_phy_common_csi_rs.h" /* get_csi_mapping_parms, get_cdm_group_size */

const char *u8p_rej_name(int code)
{
  static const char *n[] = {"ok", "zp", "bitmap", "ports", "density", "symbols", "field"};
  return code >= 0 && code <= 6 ? n[code] : "?";
}

static int rho_x2(int dens) { return dens <= 1 ? 1 : dens == 2 ? 2 : 6; } /* u8_meas_job.h u8_rho_x2 */

int u8p_nzp(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, int frame, int slot, int res, u8p_job_t *j)
{
  memset(j, 0, sizeof(*j));
  j->kind = 1;
  /* the reject rule of u8_compile_nzp, in its order */
  if (c->csi_type == 2)
    return U8P_REJ_ZP;
  if (!(c->measurement_bitmap == 0 || c->measurement_bitmap == 1 || c->measurement_bitmap == 26 || c->measurement_bitmap == 27))
    return U8P_REJ_BITMAP;
  csi_mapping_parms_t m = get_csi_mapping_parms(c->row, c->freq_domain, c->symb_l0, c->symb_l1);
  if (m.ports > 8)
    return U8P_REJ_PORTS;
  if (c->freq_density == 3 && m.ports > 1)
    return U8P_REJ_DENSITY;
  for (int i = 0; i < m.size; i++)
    for (int lp = 0; lp <= m.lprime; lp++) {
      const int d = m.loverline[i] + lp - c->symb_l0;
      if (d < 0 || d > 3)
        return U8P_REJ_SYMBOLS;
    }
  const int rho2 = rho_x2(c->freq_density);
  j->frame = frame;
  j->slot = slot;
  j->res = res;
  j->csi_type = c->csi_type;
  j->scramb = c->scramb_id;
  j->start = c->start_rb;
  j->nrb = c->nr_of_rbs;
  j->dens = c->freq_density;
  j->ports = m.ports;
  j->size = m.size;
  j->gs = get_cdm_group_size(c->cdm_type);
  j->kprime = m.kprime;
  j->lprime = m.lprime;
  for (int i = 0; i < 4; i++) {
    j->kbar[i] = i < m.size ? m.koverline[i] : 0;
    j->lbar_off[i] = i < m.size ? m.loverline[i] - c->symb_l0 : 0;
    j->j[i] = i < m.size ? m.j[i] : 0;
  }
  j->alpha_x2 = m.ports == 1 ? rho2 : 2 * rho2;
  j->rho_x2 = rho2;
  j->pcoss = c->power_control_offset_ss;
  j->ls_en = c->measurement_bitmap != 1;
  j->l0 = c->symb_l0;
  return U8P_OK;
}

int u8p_im(const fapi_nr_dl_config_csiim_pdu_rel15_t *c, int frame, int slot, int n_rb_dl, u8p_job_t *j)
{
  memset(j, 0, sizeof(*j));
  j->kind = 2;
  j->frame = frame;
  j->slot = slot;
  /* unclamped, as u8_compile_im (the fabric clamps with bwp_size as OAI's PHY does) */
  j->im_start = c->start_rb;
  j->im_nrb = c->nr_of_rbs;
  j->im_bwp = c->bwp_size;
  for (int i = 0; i < 4; i++) {
    j->im_k[i] = c->k_csiim[i];
    j->im_l[i] = c->l_csiim[i];
  }
  j->dc = n_rb_dl * 12 / 2;
  return U8P_OK;
}

/* set bits [hi:lo] of the 128-bit word; 0 when v does not fit (never truncate) */
static int put(uint64_t w[2], int hi, int lo, long long v)
{
  const int n = hi - lo + 1;
  if (v < 0 || (n < 63 && (unsigned long long)v >= (1ull << n)))
    return 0;
  for (int b = 0; b < n; b++)
    if ((v >> b) & 1) {
      const int k = lo + b;
      w[k >> 6] |= 1ull << (k & 63);
    }
  return 1;
}

int u8p_pack(const u8p_job_t *j, uint64_t w[2])
{
  int ok = 1;
  w[0] = w[1] = 0;
  /* frame: the bench packs frame & 1023 (tb_u8_meas.cpp:46, :62); OAI's frame is 0..1023 anyway */
  ok &= put(w, 1, 0, j->kind);
  ok &= put(w, 11, 2, j->frame & 1023);
  ok &= put(w, 16, 12, j->slot);
  if (j->kind == 1) { /* tb_u8_meas.cpp pack_nzp */
    ok &= put(w, 18, 17, j->res);
    ok &= put(w, 20, 19, j->csi_type);
    ok &= put(w, 30, 21, j->scramb);
    ok &= put(w, 39, 31, j->start);
    ok &= put(w, 48, 40, j->nrb);
    ok &= put(w, 50, 49, j->dens);
    ok &= put(w, 54, 51, j->ports);
    ok &= put(w, 57, 55, j->size);
    ok &= put(w, 60, 58, j->gs);
    ok &= put(w, 61, 61, j->kprime);
    ok &= put(w, 63, 62, j->lprime);
    for (int i = 0; i < 4; i++) {
      ok &= put(w, 67 + 4 * i, 64 + 4 * i, j->kbar[i]);
      ok &= put(w, 81 + 2 * i, 80 + 2 * i, j->lbar_off[i]);
      ok &= put(w, 90 + 3 * i, 88 + 3 * i, j->j[i]);
    }
    ok &= put(w, 103, 100, j->alpha_x2);
    ok &= put(w, 106, 104, j->rho_x2);
    ok &= put(w, 108, 107, j->pcoss);
    ok &= put(w, 109, 109, j->ls_en);
    ok &= put(w, 113, 110, j->l0);
  } else if (j->kind == 2) { /* tb_u8_meas.cpp pack_im */
    ok &= put(w, 25, 17, j->im_start);
    ok &= put(w, 35, 26, j->im_nrb);
    ok &= put(w, 44, 36, j->im_bwp);
    for (int i = 0; i < 4; i++) {
      ok &= put(w, 48 + 4 * i, 45 + 4 * i, j->im_k[i]);
      ok &= put(w, 64 + 4 * i, 61 + 4 * i, j->im_l[i]);
    }
    ok &= put(w, 88, 77, j->dc);
  } else
    ok = 0;
  return ok ? 0 : U8P_REJ_FIELD;
}
