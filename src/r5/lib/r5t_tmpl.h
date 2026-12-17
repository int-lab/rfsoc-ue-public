/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5t_tmpl.h: PDCCH templates: interface.
 */
/* Replaces the A53's learner (r5c_pc_learn) as the source of r5c_pccfg_t.ss[].tmpl. Same TU on the R5, the A53
 * (cross-check) and x86 (tests). */
#ifndef R5T_TMPL_H
#define R5T_TMPL_H
#include <stdint.h>
#include "r5t_cfg.h"
#include "r5c_pccfg.h"

enum { R5T_OK = 0, R5T_E_HDR = -1, R5T_E_SCOPE = -2, R5T_E_PC = -3, R5T_E_ASSERT = -4 };

/* per search space: what config_dci_pdu did (OAI's own early returns) */
enum { R5T_SS_TMPL = 1,      /* a template (OAI emits a PDU when the slot's candidates are > 0) */
       R5T_SS_NOMIB = 2,     /* "Incoherent call ... mib" (scope: never in connected mode) */
       R5T_SS_SIZE0 = 3,     /* nr_dci_size returned 0: OAI emits nothing for this SS, ever (marked msym_ok 0: the R5 skips it as OAI does) */
       R5T_SS_MSYM = 4,      /* invalid monitoringSymbolsWithinSlot (= r5c_pcss_t.msym_ok 0) */
       R5T_SS_ASSERT = 5 };  /* OAI's AssertFatal fired: OAI's UE dies at the first slot with this search space; the R5 refuses
                                the whole generation (pc->scope |= R5T_PCS_TSCOPE) */

typedef struct {
  int8_t ss_rc[R5T_MAXSS];   /* R5T_SS_* per pccfg.ss[] index */
  uint8_t nb11[R5T_MAXSS][24]; /* per search space with formats 0_1 / 1_1: OAI's def_dci_pdu_rel15[.][NR_DL_DCI_FORMAT_1_1] widths
                                  after config_dci_pdu (r5c_dlcfg_t R5C_NB_* order) = what OAI's DCI 1_1 extraction uses */
  uint32_t nb11_mask;        /* bit i: nb11[i] valid */
  uint32_t n_tmpl, assert_line, log_e, log_w;
} r5t_res_t;

/* compute every template of pc (pc->ss[] ASN.1 part as r5c_pccfg_fill made it; t = the same snapshot's r5t_cfg_t) into
   pc->ss[i].tmpl / tmpl_ok, recompute pc->csum. 0 = ok, < 0 = R5T_E_* (pc left with tmpl_ok = 0 everywhere). */
int r5t_compute(const r5t_cfg_t *t, r5c_pccfg_t *pc, r5t_res_t *res);
/* the constants the TU re-declares (compared with OAI's headers by the host test); i out of range -> -999 */
long r5t_const(int i);
#define R5T_NCONST 26
#endif
