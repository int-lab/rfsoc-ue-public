/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fp_arith.h: Arithmetic shared by the C model and the HLS core of ue_ulgrant.
 */
#ifndef FP_ARITH_H
#define FP_ARITH_H
#include <stdint.h>
#include "oai_tables.h"

static inline int fpa_riv(uint32_t riv, uint32_t N, uint16_t *start, uint16_t *size)
{
  if (!N)
    return 0;
  const int tmp = (int)(riv / N), tmp2 = (int)(riv % N);
  int sz, st;
  if (tmp <= (int)(N >> 1) + 1 && tmp + tmp2 < (int)N)
    sz = tmp + 1, st = tmp2;
  else
    sz = (int)N + 1 - tmp, st = (int)N - 1 - tmp2;
  *start = (uint16_t)st;
  *size = (uint16_t)sz;
  return !(sz < 1 || sz > (int)N - st);
}

static inline uint32_t fpa_flog2(uint32_t x) // floor_log2_u32 (common/utils/bits.h): 0 for 0
{
  uint32_t r = 0;
  for (int i = 31; i >= 0; i--)
    if (x >> i & 1) {
      r = i;
      break;
    }
  return r;
}

static inline uint32_t fpa_tbs_bytes(uint32_t qm, uint32_t R, uint32_t nprb, uint32_t L, uint32_t n_dmrs_re)
{
  if (qm == 0 || R == 0 || nprb == 0)
    return 0;
  const uint32_t nbp_re = 12 * L - n_dmrs_re; // uint32 as OAI (wraps if negative: min(156, huge) = 156)
  const uint32_t nb_re = (nbp_re < 156 ? nbp_re : 156) * nprb;
  const uint32_t R_5 = R / 5;
  const uint32_t Ninfo = (nb_re * R_5 * qm) >> 11;
  uint32_t tbs = 0;
  if (Ninfo <= 3824) {
    const int val = (int)fpa_flog2(Ninfo);
    const uint32_t n = val - 6 > 3 ? val - 6 : 3;
    uint32_t np = (Ninfo >> n) << n;
    if (np < 24)
      np = 24;
    for (int i = 0; i < (int)(sizeof OAI_TBS_TABLE / sizeof OAI_TBS_TABLE[0]); i++)
      if (OAI_TBS_TABLE[i] >= np) {
        tbs = OAI_TBS_TABLE[i];
        break;
      }
  } else {
    const uint32_t n = fpa_flog2(Ninfo - 24) - 5;
    uint32_t np = ((((Ninfo - 24) << 1) + (1u << n)) / (1u << (n + 1))) << n; // ROUNDIDIV
    if (np < 3840)
      np = 3840;
    if (R <= 2560) {
      const uint32_t C = (np + 24 + 3815) / 3816;
      tbs = (C << 3) * ((np + 24 + (C << 3) - 1) / (C << 3)) - 24;
    } else if (np > 8424) {
      const uint32_t C = (np + 24 + 8423) / 8424;
      tbs = (C << 3) * ((np + 24 + (C << 3) - 1) / (C << 3)) - 24;
    } else
      tbs = (((np + 24 + 7) / 8) << 3) - 24;
  }
  return tbs >> 3;
}

static inline uint32_t fpa_G(uint32_t nprb, uint32_t L, uint32_t cdm, uint32_t ndmrs, uint32_t qm)
{
  return (12 * L - 6 * cdm * ndmrs) * nprb * qm;
}

static inline uint8_t fpa_bg(uint32_t tbs_bytes, uint32_t R)
{
  const uint32_t A = tbs_bytes << 3;
  return ((A <= 292) || (A <= 3824 && R <= 6827) || R <= 2560) ? 2 : 1;
}

static inline uint8_t fpa_C(uint32_t tbs_bytes, uint8_t bg)
{
  const uint32_t A = tbs_bytes << 3, B = A > 3824 ? A + 24 : A + 16, Kcb = bg == 1 ? 8448 : 3840;
  if (B <= Kcb)
    return 1;
  return (uint8_t)((B + Kcb - 24 - 1) / (Kcb - 24));
}

static inline void fpa_phr_bytes(int pc, int t, uint8_t *ph, uint8_t *pcmax_b)
{
  const int h = pc - t;
  int p;
  p = h < 22 ? (h + 32 > 0 ? h + 32 : 0) : (55 + (h - 22) / 2 < 63 ? 55 + (h - 22) / 2 : 63);
  *ph = (uint8_t)p;
  *pcmax_b = (uint8_t)((pc + 29 > 0 ? pc + 29 : 0) & 0x3f);
}

static inline int fpa_rate_bad(uint32_t tbs_bytes, uint32_t G)
{
  const uint32_t A = tbs_bytes << 3, L = A > 3824 ? 24 : 16;
  return 20 * (A + L) > 19 * G;
}

#endif
