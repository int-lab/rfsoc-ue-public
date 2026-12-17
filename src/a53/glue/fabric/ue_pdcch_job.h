/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_pdcch_job.h: PDCCH job compiler: interface.
 */
/* PDCCH job compiler: OAI's DL_CONFIG DCI PDUs of one slot -> the per-slot PDCCH job of the fabric. The compiler
 * copies what the MAC decided (candidates, DCI sizes); it never recomputes them. It adds what the fabric needs
 * ready-made: the CORESET's RB range, the monitoring occasions, the Gold c_init of every DMRS symbol and of the
 * descrambling sequence, the "same LLRs" flag and the reject flags.
 *
 * Job = 32-bit words: header (4 words)
 *     H0  0x55360001 (magic, layout version 1)
 *     H1  nss [3:0] | slot [15:8] | sfn [25:16]
 *     H2  job id
 *     H3  total number of words
 *   per search space
 *     S0  rnti [15:0] | n_cand [22:16] | n_opt [25:24] | is_si [26] | reject [30:27] | share [31]
 *         reject: 0 none, 1 rej_rboff (coreset.rb_offset != 0), 2 rej_gap (non-contiguous bitmap), 3 DCI size > 64,
 *                 4 a candidate's CCEs exceed N_CCE, 5 other (empty CORESET, duration, no occasion)
 *         share : the LLRs of the previous search space are valid for this one (same CORESET, occasion and DMRS)
 *     S1  n_rb [8:0] | pil_rb [17:9] | dur [19:18] | Lb [22:20] | R [25:23] | n_occ [29:26]
 *         pil_rb = dmrs_ref + rb_offset of OAI (first pilot RB of the Gold sequence); Lb = RegBundleSize (0 = not
 *         interleaved, as OAI's PHY reads it); R = InterleaverSize
 *     S2  n_shift [9:0] | first_rb [18:10] | coreset_type [22:19]      first_rb = BWPStart + cset_start (grid RB)
 *     S3  c_init of the descrambling sequence = ((scrambling_rnti << 16) + n_ID) mod 2^31
 *     S4  option 0: length [6:0] | format [10:8] | ss_type [13:11];  option 1: the same at [22:16] [26:24] [29:27]
 *     S5  cset_start of the DCI record [15:0] = BWPStart + cset_start + coreset.rb_offset
 *     per occasion: O0 start symbol [3:0]; then dur words: c_init of the DMRS of each symbol
 *     candidates, two per word: bits [15:0] and [31:16], each alc [2:0] (log2 L) | cce [10:3] */
#ifndef UE_PDCCH_JOB_H
#define UE_PDCCH_JOB_H
#include <stdint.h>
#include "fapi_nr_ue_interface.h"
#include "nfapi_nr_interface.h"

#define UE_PDCCH_JOB_MAGIC 0x55360001u
#define UE_PDCCH_JOB_MAXW 512
enum { UE_PDCCH_REJ_NONE = 0, UE_PDCCH_REJ_RBOFF = 1, UE_PDCCH_REJ_GAP = 2, UE_PDCCH_REJ_SIZE = 3, UE_PDCCH_REJ_CCE = 4, UE_PDCCH_REJ_OTHER = 5 };

typedef struct {
  uint32_t w[UE_PDCCH_JOB_MAXW];
  int nw;
  int nss;
  struct {
    int reject, share, n_rb, cset_start, first_rb, pil_rb, n_occ, start_symb[14], dur, n_cce;
    uint32_t dmrs_cinit[14][3], scr_cinit;
  } ss[FAPI_NR_MAX_SS];
} ue_pdcch_job_t;

/* returns the number of words, or -1 if the job does not fit */
int ue_pdcch_job_compile(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *pdu, int nss, int sfn, int slot, int symbols_per_slot,
                         uint32_t job_id, ue_pdcch_job_t *job);
#endif
