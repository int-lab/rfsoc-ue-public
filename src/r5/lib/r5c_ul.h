/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_ul.h: Uplink DCI -> PUSCH job: interface.
 */
/* Same source on the R5 (armr5 gcc, no OS) and x86.
 *
 * + C-RNTI DCI 0_0 (NFAPI_NR_FORMAT_0_0_AND_1_0, identifier 0) through OAI's own nr_extract_dci_00_10 C-RNTI
 * branch -> extract_00_c_rnti -> nr_ue_process_dci_ul_00 -> nr_config_pusch_pdu (the same HARQ mirror
 * ul_harq_info[pid] as 0_1, as in OAI); r5c_ul_res_t.nr_format = R5C_UL_NRF_00 for it. 1_0 / TC-RNTI / RA / Msg3 stay
 * NOT_MINE. No change to r5c_ul1cfg_t: the 0_0 widths come from OAI's nr_dci_size text on the published BWP sizes +
 * the DCI's payload size.
 *
 * Scope v1: C-RNTI DCI 0_1 (and 0_0) in connected mode, a PUSCH-only UL job (with F-ACK the PUCCH is a separate
 * UCI_JOB; a slot that also carries SRS / PRACH stays the A53's). Everything else: R5C_UL_NOT_MINE / R5C_UL_REFUSE
 * (the A53 path serves it). */
#ifndef R5C_UL_H
#define R5C_UL_H
#include <stdint.h>
#include "r5c_ul1cfg.h"
#include "r5c_dci.h" /* r5c_dci_in_t (one DCI as the MAC receives it) */

#include "r5c_pusch.h" /* r5c_pusch_t + its X-macro field lists (plain C, no dependencies: also in the glue's log) */

enum {
  R5C_UL_OK = 0,        /* PUSCH PDU produced (= OAI's ul_config entry for (frame_tx, slot_tx)) */
  R5C_UL_NOT_MINE = 1,  /* not a C-RNTI DCI 0_1 / 0_0 (a DL DCI 1_1 / 1_0, another RNTI incl. TC-RNTI): the A53 / OAI */
  R5C_UL_OAI_DROP = 2,  /* OAI's code returned -1 (OAI drops this grant: TBS 0, invalid FDRA / TDA, K2 < rx2tx, no UL slot) */
  R5C_UL_ASSERT = 3,    /* OAI's code hit an AssertFatal (OAI would abort): never sent */
  R5C_UL_REFUSE = 4,    /* outside v1's scope (config / slot / CSI or SRS request): the A53 path */
  R5C_UL_NO_CFG = 5,    /* no valid configuration applied */
};
/* why REFUSE (r5c_ul_res_t.refuse): SRS request / ANT = OAI's code ran to the end (out filled; ANT: the pid's history is then marked
   unknown = new data on its next grant); CSI = OAI's code stopped at its CSI-report call (pid history unknown); the rest: not run */
enum { R5C_ULR_CFG = 1, R5C_ULR_NBITS = 2, R5C_ULR_CSI = 4, R5C_ULR_SRS = 8, R5C_ULR_PID = 16, R5C_ULR_MIMO = 32,
       R5C_ULR_ANT = 64 /* antenna_ports value OAI cannot decode: OAI goes on with the entry's stale CDM groups / ports (its TBS too) */ };

typedef struct {
  int rc;               /* R5C_UL_* */
  int refuse;           /* R5C_ULR_* */
  int assert_line;      /* OAI's source line of the AssertFatal (R5C_UL_ASSERT) */
  uint32_t log_w, log_e; /* LOG_W / LOG_E lines OAI's code would have printed */
  int log_e_line;       /* OAI's source line of the last LOG_E (diagnostics) */
  int nr_format;        /* nr_dci_format_t extracted (R5C_UL_NRF_*; -1 none) */
} r5c_ul_res_t;
/* OAI's nr_dci_format_t values (checked against OAI's headers by the host test) */
enum { R5C_UL_NRF_10 = 0, R5C_UL_NRF_11 = 1, R5C_UL_NRF_00 = 6, R5C_UL_NRF_01 = 7 };

/* the R5's UL HARQ mirror (OAI's NR_UE_UL_HARQ_INFO_t R / TBS / last_ndi / round), flushed at a HARQ epoch (flush_harq_buffers) */
void r5c_ul_flush_harq(void);
void r5c_ul_harq(int pid, uint32_t *R, uint32_t *TBS, int *last_ndi, int *round);
/* apply a configuration (magic / version / size / checksum checked): 0, < 0 broken record, or the scope bits (> 0: the R5 refuses
   every grant). The HARQ mirror survives generations (flushed at the first one / a new C-RNTI) */
int r5c_ul_apply_cfg(const r5c_ul1cfg_t *c);
/* one DCI at (frame, slot) -> R5C_UL_*; out filled on R5C_UL_OK (and on REFUSE CSI / SRS) */
int r5c_ul_dci(const r5c_dci_in_t *in, int frame, int slot, r5c_pusch_t *out, r5c_ul_res_t *res);

/* the slot's UL job words exactly as P10 (ue_fab_ul -> u7c_slot) builds them for a slot whose only PDU is this PUSCH:
  header 0x40 (3 words) + PUSCH_CW 0x41 (H word with length 2 + nw, 2 payload words, then the TB inline as nw =
  ceil(tb_size / 8) 8-byte LE words, TLAST on the last) + PUSCH_MAP 0x42 (5 words). The TB words are NOT written; w
  / last get the other 11 words (cap >= R5C_UL_JOB_NW). Returns 11, or the glue's verdict negated (-U7C_REJ_*: the
  slot is not the fabric's). The header's TA inputs (n_ta_offset, ta) are the A53's (R5C_T_ULTA). */
#define R5C_UL_JOB_NW 11
int r5c_ul_job(const r5c_pusch_t *p, int n_ta_offset, int32_t ta, uint64_t *w, uint8_t *last, int cap, int *tb_at, int *tb_nw);

/* the enum / constant values the shim uses, in r5c_ul_const_names order (the host test compares them with OAI's headers) */
extern const char *const r5c_ul_const_names[];
int r5c_ul_consts(long *v, int n);
#endif
