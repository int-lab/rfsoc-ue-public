/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5u2_pack.c: R5: the MAC PDU packer.
 */
#include <stdint.h>
#include <string.h>
#ifdef R5U2_FAST
#define fp_pack r5u2_pack_fast
#define fp_release r5u2_release_fast
#define fp_bsr_idx r5u2_bsr_idx_fast
#define fp_phr_bytes r5u2_phr_bytes_fast
#else
#define fp_pack r5u2_pack_verb
#define fp_release r5u2_release_verb
#define fp_bsr_idx r5u2_bsr_idx_verb
#define fp_phr_bytes r5u2_phr_bytes_verb
#endif
#include "ue_ulgrant.h"
#include "fp_arith.h" /* includes oai_tables.h (the BSR tables) */
#include "r5u2.h"

#ifdef R5U2_FAST
#include "r5s8_cpy.h"
r5s8_mir_t *r5s8_mir;
#define R5U2_RING_COPY(D, S, OFF, LEN, SIZE) r5s8_ring_copy((D), (S), (OFF), (LEN), (SIZE))
static inline void r5u2_ring_copy(uint8_t *d, const uint8_t *s, uint32_t off, uint32_t len, uint32_t size)
{
  off %= size;
  uint32_t a = size - off;
  if (a > len)
    a = len;
  memcpy(d, s + off, a);
  if (len > a)
    memcpy(d + a, s, len - a);
}
#ifndef R5U2_RING_COPY
#define R5U2_RING_COPY(D, S, OFF, LEN, SIZE) r5u2_ring_copy((D), (S), (OFF), (LEN), (SIZE))
#endif
#define R5U2_PAD_FILL(TB, CUR, T, B)                                                                                           \
  do {                                                                                                                         \
    memset((TB) + (CUR), (B), (T) - (CUR));                                                                                    \
    (CUR) = (T);                                                                                                               \
  } while (0)
#ifdef R5U2_NOCRC
#define R5U2_TB_CRC(TB, T) 0u
#else
#define R5U2_TB_CRC(TB, T) r5u2_crc32((TB), (T))
#endif
#include "../oai/fp_pack_fast.inc"
#else
#include "gen/fp_pack_verb.inc"
#endif

#if defined(R5U2_FAST)
/* table CRC-32 (reflected 0xEDB88320) = the model's bit-serial one; used only where the CRC is wanted (x86 tests, the R5's
 * after-send check) */
uint32_t r5u2_crc32(const uint8_t *b, uint32_t n)
{
  static uint32_t t[256];
  static int init;
  if (!init) {
    for (uint32_t i = 0; i < 256; i++) {
      uint32_t c = i;
      for (int k = 0; k < 8; k++)
        c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
      t[i] = c;
    }
    init = 1;
  }
  uint32_t c = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < n; i++)
    c = t[(c ^ b[i]) & 0xFF] ^ (c >> 8);
  return ~c;
}
#endif
