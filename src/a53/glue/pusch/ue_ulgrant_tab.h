/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_ulgrant_tab.h: Register table of ue_ulgrant.
 */
/* F-PUSCH: ue_ulgrant 0.1 / 0.2's register table. The daemon writes it over AXI-Lite (1G REGW) while F-PUSCH is
 * disarmed; the core reads it word by word (s_axilite array; ap_memory in the RTL benches). One 32-bit word per row,
 * FPT_WORDS words. fpt_pack() turns the model's fp_cfg_t + fp_tcfg_t into the table (bench, daemon); its layout is
 * the reference for the core. */
#ifndef UE_ULGRANT_TAB_H
#define UE_ULGRANT_TAB_H
#include <stdint.h>
#include <string.h>
#include "ue_ulgrant.h" /* fp_cfg_t, fp_tcfg_t */

#define FPT_WORDS 1024
/* per DCI context x (FP_CTX_*): rows at 128 x + */
#define FPT_CTX(x) (128 * (x))
#define FPT_C_HDR 0    /* valid [0], psize [7:1], n_tda [12:8], mcs_table [15:13] */
#define FPT_C_RIV 1    /* n_riv [15:0], bwp_start [31:16] */
#define FPT_C_SCR 2    /* data_scr_id [15:0], dmrs_scr_id[0] [31:16] */
#define FPT_C_SCR1 3   /* dmrs_scr_id[1] [15:0] */
#define FPT_C_PADLO 4  /* pad_mask [31:0] */
#define FPT_C_PADHI 5  /* pad_mask [63:32] */
#define FPT_C_FLD 8    /* + field FF_*: offset [5:0], width [12:8] */
#define FPT_C_TDA 32   /* + index: valid [0], k2 [6:1], S [10:7], L [14:11], cdm00 [16:15], DMRS bitmap [30:17] */
#define FPT_C_MCS 64   /* + MCS: Qm [3:0], R (x 10240) [31:16] */
/* global rows */
#define FPT_G 512
#define FPT_CRNTI (FPT_G + 0)  /* crnti [15:0] (until the first c0 arm), n_rb_ul [24:16] */
#define FPT_MISC (FPT_G + 1)   /* n_rb_mpr [8:0], s_ul_first [15:12], early_max [23:16], k2_skip [31:24] */
#define FPT_TBSMAX (FPT_G + 2) /* tbs_max (bytes) */
#define FPT_MODE (FPT_G + 3)   /* phr_cfg [0], mode [9:8] (0 off, 1 shadow, 2 authority, 3 mirror shadow) */
#define FPT_PREC (FPT_G + 4)   /* prec_l1 [31:0], [63:32] at +5; prec_bad at +6 / +7 */
#define FPT_PCMAX (FPT_G + 8)  /* + 2 qi + inner: (int8) P_CMAX [7:0] */
#define FPT_AP (FPT_G + 16)    /* + value: valid [0], cdm [2:1], mirror [3] */
#define FPT_LC (FPT_G + 32)    /* + row: used [15], lcid [13:8], lcg [2:0] (ue_ulgrant_plan.h's LC row) */
#define FPT_SLOT (FPT_G + 40)  /* + slot of the period: ul_slot_type [1:0], frm_off [7:4] */
#define FPT_GAIN (FPT_G + 60)  /* gain_q610 [15:0] */
#define FPT_TBSB (FPT_G + 61)  /* TB store: DDR word index of pid 0 (pid p at + 4096 p) */
#define FPT_DDEC (FPT_G + 62)  /* d_dec (ticks) */
#define FPT_DFRM (FPT_G + 63)  /* d_frm (ticks) */
#define FPT_DHMIN (FPT_G + 64) /* d_hmin (ticks) */
#define FPT_GTMO (FPT_G + 65)  /* g_tmo (ticks) */
#define FPT_TAOFF (FPT_G + 66) /* ta_off (int32 ticks) */
#define FPT_NTAO (FPT_G + 67)  /* n_ta_off [15:0] */
#define FPT_RING (FPT_G + 68)  /* base_w0, base_w1, size_w0, size_w1 (= ue_ulstage's registers) */
#define FPT_SYM (FPT_G + 72)   /* + i: sym_tick[2 i] [15:0], sym_tick[2 i + 1] [31:16] (7 rows) */
#define FPT_MROM (FPT_G + 80)  /* + n_PRB (0..275): m_rom [7:0] */
/* v0.5: the packing policy */
#define FPT_POL (FPT_G + 360)  /* pol FPO_* [7:0], pad_byte [15:8] */
#define FPT_LCP (FPT_G + 361)  /* + LC row: prio [3:0], excluded [4], round-0 cap (bytes) [31:8] (= the plan's lc_pol) */
/* v0.2 core: the table generation tab_gen [15:0], written by the daemon: 0 FIRST at a table load, gen16 LAST at the
 * commit (never a host row). An arm is taken only with c0 [47:32] = this word != 0; while armed, the word must stay
 * equal to the arm's gen, else the core stops serving and disarms (kind 4 FR_GEN, NDI 0). */
#define FPT_GEN (FPT_WORDS - 1)

typedef struct {
  uint8_t mode;
  uint16_t gain;
  uint32_t tbs_base_w, base_w[2], size_w[2];
} fpt_regs_t;

static inline void fpt_pack(const fp_cfg_t *c, const fp_tcfg_t *tc, const fpt_regs_t *g, uint32_t *t)
{
  memset(t, 0, FPT_WORDS * sizeof *t);
  for (int x = 0; x < FP_N_CTX; x++) {
    const fp_ctx_t *k = &c->ctx[x];
    uint32_t *r = t + FPT_CTX(x);
    r[FPT_C_HDR] = (k->valid & 1u) | (uint32_t)(k->psize & 127) << 1 | (uint32_t)(k->n_tda & 31) << 8 | (uint32_t)(k->mcs_table & 7) << 13;
    r[FPT_C_RIV] = k->n_riv | (uint32_t)k->bwp_start << 16;
    r[FPT_C_SCR] = k->data_scr_id | (uint32_t)k->dmrs_scr_id[0] << 16;
    r[FPT_C_SCR1] = k->dmrs_scr_id[1];
    r[FPT_C_PADLO] = (uint32_t)k->pad_mask;
    r[FPT_C_PADHI] = (uint32_t)(k->pad_mask >> 32);
    for (int f = 0; f < FF_N; f++)
      r[FPT_C_FLD + f] = (k->f[f].off & 63u) | (uint32_t)(k->f[f].w & 31) << 8;
    for (int i = 0; i < 16; i++) {
      const fp_tda_t *d = &k->tda[i];
      r[FPT_C_TDA + i] = (d->valid & 1u) | (uint32_t)(d->k2 & 63) << 1 | (uint32_t)(d->S & 15) << 7 | (uint32_t)(d->L & 15) << 11 |
                         (uint32_t)(d->cdm00 & 3) << 15 | (uint32_t)(d->dmrs & 0x3FFF) << 17;
    }
    for (int m = 0; m < 32; m++)
      r[FPT_C_MCS + m] = (k->mcs[m].qm & 15u) | (uint32_t)k->mcs[m].r << 16;
  }
  t[FPT_CRNTI] = c->crnti | (uint32_t)(c->n_rb_ul & 511) << 16;
  t[FPT_MISC] = (c->n_rb_mpr & 511u) | (uint32_t)(c->s_ul_first & 15) << 12 | (uint32_t)c->early_max << 16 | (uint32_t)c->k2_skip << 24;
  t[FPT_TBSMAX] = c->tbs_max;
  t[FPT_MODE] = (c->phr_cfg & 1u) | (uint32_t)(g->mode & 3) << 8;
  t[FPT_PREC + 0] = (uint32_t)c->prec_l1, t[FPT_PREC + 1] = (uint32_t)(c->prec_l1 >> 32);
  t[FPT_PREC + 2] = (uint32_t)c->prec_bad, t[FPT_PREC + 3] = (uint32_t)(c->prec_bad >> 32);
  for (int q = 0; q < 4; q++)
    for (int i = 0; i < 2; i++)
      t[FPT_PCMAX + 2 * q + i] = (uint8_t)c->pcmax_tab[q][i];
  for (int v = 0; v < 16; v++)
    t[FPT_AP + v] = (c->ap[v].valid & 1u) | (uint32_t)(c->ap[v].cdm & 3) << 1 | (uint32_t)(c->ap[v].mirror & 1) << 3;
  for (int r = 0; r < FP_MAX_LC; r++)
    t[FPT_LC + r] = c->lc[r].used ? (0x8000u | (uint32_t)(c->lc[r].lcid & 63) << 8 | (c->lc[r].lcg & 7u)) : 0;
  for (int s = 0; s < 20; s++)
    t[FPT_SLOT + s] = (c->ul_slot_type[s] & 3u) | (uint32_t)(tc->frm_off[s] & 15) << 4;
  t[FPT_GAIN] = g->gain;
  t[FPT_TBSB] = g->tbs_base_w;
  t[FPT_DDEC] = tc->d_dec, t[FPT_DFRM] = tc->d_frm, t[FPT_DHMIN] = tc->d_hmin, t[FPT_GTMO] = tc->g_tmo;
  t[FPT_TAOFF] = (uint32_t)tc->ta_off;
  t[FPT_NTAO] = tc->n_ta_off;
  t[FPT_RING + 0] = g->base_w[0], t[FPT_RING + 1] = g->base_w[1], t[FPT_RING + 2] = g->size_w[0], t[FPT_RING + 3] = g->size_w[1];
  for (int i = 0; i < 7; i++)
    t[FPT_SYM + i] = tc->sym_tick[2 * i] | (uint32_t)tc->sym_tick[2 * i + 1] << 16;
  for (int n = 0; n < 276; n++)
    t[FPT_MROM + n] = c->m_rom[n];
  t[FPT_GEN] = tc->tab_gen; /* v0.2: the bench / model's table generation (the host's own rows leave it 0) */
}
/* v0.5: the packing-policy rows (after fpt_pack; zero rows = OAI) */
static inline void fpt_pack_pol(const fp_pcfg_t *p, uint32_t *t)
{
  t[FPT_POL] = p->pol | (uint32_t)p->pad_byte << 8;
  for (int r = 0; r < FP_MAX_LC; r++)
    t[FPT_LCP + r] = (p->prio[r] & 15u) | (uint32_t)((p->excl >> r) & 1) << 4 | (p->r0[r] & 0xFFFFFFu) << 8;
}
#endif
