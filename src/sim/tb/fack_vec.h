/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fack_vec.h: Format of data/fack_vec.bin.
 */
/* One record = one PUCCH case x one HARQ-ACK combination: the OAI PDU fields as OAI's MAC would fill them for that
 * combination, and the non-zero REs of OAI's own nr_generate_pucch0/1/2 grid (AMP 512, natural layout). */
#ifndef FACK_VEC_H
#define FACK_VEC_H
#include <stdint.h>
#define FACK_VEC_MAGIC 0x564B4146u /* "FAKV" */
typedef struct {
  uint32_t magic, case_id, combo;     /* combo = o_ACK in codebook order (bit i = codebook position i) */
  uint32_t fmt, slot, start, nsym, freq_hop, group_hop, seq_hop, m0, mcs, occ, n_bit, prb0, prb1, prb_size, hopping_id,
      rnti, dsid, msid;              /* prb0 = prb_start + bwp_start, prb1 = second_hop_prb + bwp_start */
  uint32_t payload_lo, payload_hi;
  uint32_t n_harq, n_sr, sr, csi, csi_bits;
  uint32_t lut;                       /* [4i+3:4i] = OAI get_pucch0_mcs(n_harq, n_sr, i, sr) (F0 only, else 0) */
  uint32_t fft, amp, common;          /* common = 1: Table 9.2.1-1 resource (Msg4) */
  uint32_t n_re;                      /* then n_re x fack_re_t */
} fack_vec_t;
typedef struct { uint16_t l, k; int16_t re, im; } fack_re_t;
#endif
