/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_k1log_rec.h: Record layouts of ue_fab_k1log.h.
 */
#ifndef UE_FAB_K1LOG_REC_H
#define UE_FAB_K1LOG_REC_H
#include <stdint.h>
#include <string.h>
enum { RL_T_ULCFG = 6, RL_T_PUCCH = 7 };
/* RL_T_ULCFG payload: r5c_ulcfg_t (504 B, sealed: magic / gen / csum), written when its checksum changed */
/* RL_T_PUCCH payload: one per UL slot in which OAI's MAC put a PUCCH (P10, the slot's TX build), frame / slot = the TX slot */
typedef struct {
  uint8_t n_pucch;     /* OAI's PUCCH PDUs in this slot (pucch_vars.active[0..1]) */
  uint8_t fack;        /* 1: F-ACK built the UCI_JOB (the payload's HARQ bits are then the fabric's at bind time) */
  uint8_t kept;        /* reserved (0) */
  uint8_t rsv0;
  int32_t nta, ta;     /* ue->N_TA_offset, ue->timing_advance at the build (the UCI_JOB's timing inputs) */
  uint32_t rsv1;
  r5c_pucch_t pdu0;    /* OAI's first PUCCH PDU, flattened like r5c_k1's flat(): every field but pucch_tx_power */
} rl_pucch_t;          /* 128 B */
_Static_assert(sizeof(rl_pucch_t) == 128, "rl_pucch_t layout");
#ifdef UE_FAB_K1LOG_GLUE /* the glue only (OAI's FAPI type) */
static inline void rl_pucch_flat(const fapi_nr_ul_config_pucch_pdu *p, r5c_pucch_t *o)
{
  memset(o, 0, sizeof(*o));
#define RL_PUCCH_CP(f) o->f = p->f;
  R5C_PUCCH_FIELDS(RL_PUCCH_CP)
#undef RL_PUCCH_CP
  o->payload = p->payload;
}
#endif
#endif
