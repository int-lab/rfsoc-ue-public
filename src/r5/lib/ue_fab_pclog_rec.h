/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_pclog_rec.h: Record layouts of ue_fab_pclog.h.
 */
#ifndef UE_FAB_PCLOG_REC_H
#define UE_FAB_PCLOG_REC_H
#include <stdint.h>
#include <string.h>
enum { RL_T_PDCCH = 4, RL_T_PCCFG = 5 };
/* RL_T_PDCCH payload: rl_pc_t, n_rel x (rl_pcent_t + ncand x uint32 (L << 16 | CCE)), nw x uint32 job words */
typedef struct {
  uint32_t tag;               /* the glue's job tag (header word H2 of ue_pdcch_job.h) */
  int16_t verdict;            /* the glue's verdict (ue_fab_pdcch + symbol rule) */
  int8_t cause;               /* -1 sent, else PC_US_* */
  uint8_t n_ss;               /* OAI's nb_search_space */
  uint8_t n_rel;              /* entries that follow (< n_ss: the record bound) */
  uint8_t flags;              /* 1 PDCCH authority, 2 shadow, 4 UE_FAB_R5PC on */
  uint16_t nw;                /* job words that follow */
  int32_t t_send_us;          /* send time - T(n) (INT32_MIN: T unknown) */
  uint32_t pc_gen;            /* the predictor's configuration generation at this slot (0: none / off) */
  int8_t pred;                /* r5c_pc_learn's result (1 exact, 0 learned / miss, < 0 R5C_PCR_*); -128 predictor off */
  int8_t r5_cmp;              /* the R5's job (before learning) vs the glue's: 1 equal, 0 differ, -1 refused; -128 off */
  int16_t r5_nw;              /* the R5's word count (or R5C_PCR_*) */
} rl_pc_t;                    /* 24 B */
typedef struct {
  r5c_pcstat_t s;
  uint8_t ncand, pad[3];
} rl_pcent_t;                 /* 48 B */
_Static_assert(sizeof(rl_pc_t) == 24 && sizeof(rl_pcent_t) == 48, "pclog layout");

/* one RL_T_PDCCH record: h (n_rel / nw filled here), OAI's n DCI-config PDUs (as many as fit), the glue's nw job words */
static inline int r5pc_rec_put(rl_t *l, int frame, int slot, int hfn, int64_t t, const rl_pc_t *h0, const r5c_pcrel_t *rel, int n,
                               const uint32_t *w, int nw)
{
  rl_pc_t h = *h0;
  uint8_t ent[RL_REC_MAX];
  uint32_t eb = 0;
  const uint32_t room = RL_REC_MAX - (uint32_t)sizeof(rl_hdr_t) - (uint32_t)sizeof(h) - (uint32_t)nw * 4u - 8u;
  int m = 0;
  for (; m < n; m++) {
    const uint32_t need = (uint32_t)sizeof(rl_pcent_t) + 4u * rel[m].ncand;
    if (eb + need > room)
      break;
    rl_pcent_t e;
    memset(&e, 0, sizeof(e));
    e.s = rel[m].s, e.ncand = rel[m].ncand;
    memcpy(ent + eb, &e, sizeof(e));
    eb += (uint32_t)sizeof(e);
    for (int c = 0; c < rel[m].ncand; c++) {
      const uint32_t v = (uint32_t)rel[m].L[c] << 16 | rel[m].CCE[c];
      memcpy(ent + eb, &v, 4);
      eb += 4;
    }
  }
  h.n_rel = (uint8_t)m, h.nw = (uint16_t)nw;
  const void *pp[3] = {&h, ent, w};
  const uint32_t pn[3] = {(uint32_t)sizeof(h), eb, (uint32_t)nw * 4u};
  return rl_put(l, RL_T_PDCCH, frame, slot, hfn, t, pp, pn, 3);
}
#endif
