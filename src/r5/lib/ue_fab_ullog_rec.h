/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_ullog_rec.h: Record layouts of ue_fab_ullog.h.
 */
#ifndef UE_FAB_ULLOG_REC_H
#define UE_FAB_ULLOG_REC_H
#include <stdint.h>
#include <string.h>
enum { RL_T_UL1CFG = 16, RL_T_ULJOB = 17 };
/* RL_T_UL1CFG payload: r5c_ul1cfg_t (340 B, sealed: magic / gen / csum), written when its checksum changed */
/* RL_T_ULJOB payload: one per UL slot whose TX build (P10) carried a PUSCH; frame / slot of the record = the TX slot */
#define RL_ULJ_MAXW 24
typedef struct {
  int32_t verdict;     /* the job's final verdict (0 sent / U7C_REJ_* / 103 table / 104 late guard / 105 PRACH kept / 106 no pacer) */
  int32_t rej_pusch;   /* u7c_slot's verdict of the PUSCH PDU itself (rej[] of the PUSCH) */
  int32_t lead_us;     /* P10's lead (air - board now) */
  uint8_t auth, sent, cover, n_pdus; /* the board's slot / the job went out / the late guard fired / OAI's PDUs in the slot */
  uint8_t types;       /* 1 PRACH, 2 PUSCH, 4 SRS, 8 PUCCH (P10's types) */
  uint8_t fack;        /* the slot's PUCCH went as a UCI_JOB (F-ACK) */
  uint8_t nw;          /* job words logged (the TB words left out) */
  uint8_t tb_at;       /* where the TB words were (index into w, 255 none) */
  int32_t nta, ta;     /* ue->N_TA_offset, ue->timing_advance (the header's inputs) */
  uint32_t nw_total;   /* the job's words incl. The TB */
  uint32_t tb_nw, tb_fnv; /* the TB words and their FNV-1a (the MAC PDU OAI made) */
  int32_t t_p10_us;    /* P10's start - the record's t (diagnostics) */
  uint32_t pad;
  uint64_t w[RL_ULJ_MAXW];
  uint8_t last[RL_ULJ_MAXW];
  r5c_pusch_t pdu;     /* OAI's PUSCH PDU (pd->ulsch.pusch_pdu), flattened like the R5 library (tx_power included; context = -1) */
} rl_uljob_t;
/* the job words of a slot (V = an array of u9w_t {w, last}, N words) -> r: every descriptor as written except the
  PUSCH_CW's TB words (u7c_slot: CW H word = 0x41 | (2 + nw) << 8, then cw0, cw1, the TB): their count + FNV-1a
  instead. */
#define RL_ULJOB_WORDS(r, V, N)                                                                                                  \
  do {                                                                                                                           \
    (r)->tb_at = 255, (r)->tb_nw = 0, (r)->nw_total = (uint32_t)(N);                                                            \
    uint32_t h_ = 2166136261u;                                                                                                   \
    int i_ = 0, o_ = 0;                                                                                                          \
    while (i_ < (N)) {                                                                                                           \
      const uint64_t H_ = (V)[i_].w;                                                                                             \
      const int ty_ = (int)(H_ & 0xFF), len_ = (int)((H_ >> 8) & 0xFFFF);                                                        \
      for (int k_ = 0; k_ <= len_ && i_ + k_ < (N); k_++) {                                                                      \
        if (ty_ == 0x41 && k_ >= 3) {                                                                                            \
          if ((r)->tb_at == 255) (r)->tb_at = (uint8_t)o_;                                                                       \
          (r)->tb_nw++;                                                                                                          \
          const uint64_t v_ = (V)[i_ + k_].w;                                                                                    \
          for (int b_ = 0; b_ < 8; b_++) h_ = (h_ ^ (uint8_t)(v_ >> (8 * b_))) * 16777619u;                                      \
        } else if (o_ < RL_ULJ_MAXW) {                                                                                           \
          (r)->w[o_] = (V)[i_ + k_].w, (r)->last[o_] = (V)[i_ + k_].last, o_++;                                                  \
        }                                                                                                                        \
      }                                                                                                                          \
      i_ += len_ + 1;                                                                                                            \
    }                                                                                                                            \
    (r)->nw = (uint8_t)o_, (r)->tb_fnv = h_;                                                                                     \
  } while (0)
#ifdef UE_FAB_ULLOG_GLUE /* the glue only (OAI's FAPI type) */
static inline void rl_pusch_flat(const nfapi_nr_ue_pusch_pdu_t *p, r5c_pusch_t *o)
{
  memset(o, 0, sizeof(*o));
#define RLU_CP(f) o->f = p->f;
  R5C_PUSCH_FIELDS(RLU_CP)
#undef RLU_CP
#define RLU_CPD(f) o->f = p->pusch_data.f;
  R5C_PUSCH_DATA_FIELDS(RLU_CPD)
#undef RLU_CPD
#define RLU_CPU(f) o->f = p->pusch_uci.f;
  R5C_PUSCH_UCI_FIELDS(RLU_CPU)
#undef RLU_CPU
  o->csi_p1_bits = (uint32_t)p->pusch_uci.csi_payload.p1_bits, o->csi_p2_bits = (uint32_t)p->pusch_uci.csi_payload.p2_bits;
  o->low_papr_group_number = p->dfts_ofdm.low_papr_group_number, o->low_papr_sequence_number = p->dfts_ofdm.low_papr_sequence_number;
  o->tx_power = p->tx_power;
  o->frame_tx = o->slot_tx = o->k2 = o->srs_req = o->csi_req = -1;
}
#endif
#endif
