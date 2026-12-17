/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_jobs.h: The common job layer of the four job compilers: interface.
 */
/* The common job layer that executables/ue_fab.c calls, with the four stage compilers plugged in (implementation:
 * ue_fab_jobs.c). Transport-agnostic: it produces lane words (u9_words.h) and a verdict;
 * how the words become UQ1 frames is the transport's job (plugin 2.0), reached only through ue_fab_tp_t.
 *
 *   OAI hook (P7 / P9 / P10 / P12)  ->  ue_fab_<stage>(cell, OAI structs)  ->  ue_fab_job_t  ->  tp->send(tp, job)
 *
 * One rule for all four: a compiler never truncates; a PDU it cannot express gets a verdict != 0 and the hook keeps
 * that PDU (or slot) in OAI's software path and counts it (REJ codes, reject flags, U7C_REJ_*, reasons). */
#ifndef UE_FAB_JOBS_H
#define UE_FAB_JOBS_H
#include <stdint.h>
#include "u9_words.h"
#include "u5_rect.h"
#include "u7_jobc.h"
#include "u8_pack.h"

enum { UE_FAB_PDSCH = 1, UE_FAB_MEAS = 2, UE_FAB_UL = 4, UE_FAB_PDCCH = 8, UE_FAB_EARLY = 16, UE_FAB_SSBONLY = 32 };
/* lane word capacities per job (caller-owned storage) */
enum { UE_FAB_W_PDSCH = 14, UE_FAB_W_MEAS = 2, UE_FAB_W_PDCCH = 512, UE_FAB_W_UL = 8191 };
/* verdicts besides the stages' own reject codes */
enum { UE_FAB_V_OK = 0, UE_FAB_V_OVERFLOW = 100, UE_FAB_V_BAD_INPUT = 101, UE_FAB_V_NO_CELL = 102 };

/* one compiled job (caller-owned storage; no allocation on the slot path) */
typedef struct {
  int stage;          /* UE_FAB_* */
  int frame, slot;    /* target slot (transport: aux0) */
  uint32_t tag;       /* host job tag (transport: aux3; PDSCH: also the descriptor's handle = the record's handle) */
  int lane_bits;      /* 64 or 32 */
  u9w_buf_t w;        /* lane words in fabric order, TLAST per descriptor / on the last word (others) */
  int verdict;        /* 0 = send; else the stage's reject code (job not sent, slot stays in OAI) */
  uint64_t ts;        /* UL only: the slot's TX time stamp (transport: ts) */
  /* stage extras the record side needs (copied into the pending entry at registration) */
  uint32_t tbs;       /* PDSCH: TBS in bits (OAI's cw_info.TBS) -> pdu_length = tbs / 8 */
  int n_rej_ss;       /* PDCCH: search spaces the compiler marked rejected */
  int ports;          /* MEAS: CSI-RS ports (the finisher's config) */
} ue_fab_job_t;

/* the cell as OAI's UE has it, filled once per CONFIG.request (fapi_nr_config_request_t + NR_DL_FRAME_PARMS) */
typedef struct {
  int valid;
  int fft, n_rb_dl, symbols_per_slot, slots_per_frame, nrx; /* fp-> */
  u7c_ctx_t ul;
  u5r_ssb_t ssb;
  int rx_gain_term;  /* finisher: openair0_cfg rx_gain[0] - rx_gain_offset[0] (csi_rx.c:240) */
  int prune;         /* rectangles: drop rectangles that mask nothing (default 1) */
} ue_fab_cell_t;

/* transport, set by ue_fab.c from the plugin with dlsym (ue_re.c pattern) */
typedef struct ue_fab_tp {
  void *ctx;
  int (*send)(struct ue_fab_tp *tp, const ue_fab_job_t *job); /* 0 = queued */
} ue_fab_tp_t;

/* the DL part of the cell from OAI's CONFIG.request: the glue's cell_init and the full-path test share this one
 * mapping fapi_nr_config_request_t -> SSB view. fp values as NR_DL_FRAME_PARMS (ofdm_symbol_size, N_RB_DL,
 * symbols_per_slot, slots_per_frame, nb_antennas_rx, numerology_index, ssb_type, Lmax, freq_range). Sets prune = 1.
 * Returns u5r_ssb_init's result (< 0: no SSB view; C-RNTI PDSCHs are then refused). */
int ue_fab_cell_dl(ue_fab_cell_t *c, const fapi_nr_config_request_t *cfg, int fft, int n_rb_dl, int symbols_per_slot,
                   int slots_per_frame, int nrx, int mu, int ssb_type, int lmax, int fr);
/* P7: one PDSCH. p = phy_data->dlsch_config, rnti_type from the DL_CONFIG pdu_type (fapi_nr_ue_l1.c:188-206), si_ind
 * from the DCI stash, ctx / ndi from configure_dlsch (fapi_nr_ue_l1.c:26-65).
 * words: 10 descriptor words (ue_jobw_t, little-endian) + 4 back words, TLAST on the last. */
int ue_fab_pdsch(const ue_fab_cell_t *c, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, int rnti, int rnti_type, int si_ind,
                 int harq_ctx, int ndi, int frame, int slot, uint32_t tag, ue_fab_job_t *out);
/* the same with the rectangles given (u5_jobc_in_t.rect): the packing half, also used by the test on jobs */
int ue_fab_pdsch_rects(const ue_fab_cell_t *c, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const u5_rect_t *rect,
                       int n_rect, int rnti, int harq_ctx, int ndi, int frame, int slot, uint32_t tag, ue_fab_job_t *out);
/* P12: the slot's search spaces (ue_pdcch_job_compile), phy_data->phy_pdcch_config (fapi_nr_ue_l1.c:159-163) */
int ue_fab_pdcch(const ue_fab_cell_t *c, const fapi_nr_dl_config_dci_dl_pdu_rel15_t *ss, int nss, int frame, int slot,
                 uint32_t tag, ue_fab_job_t *out);
/* P10: one UL slot (u7c_slot) */
int ue_fab_ul(ue_fab_cell_t *c, const u7c_slot_t *s, const fapi_nr_ul_config_request_pdu_t *pdus, int n, const u7c_opt_t *opt,
              const uint8_t *tb, uint32_t tag, ue_fab_job_t *out, int *rej);
/* P9: one CSI-RS (csi != NULL, resource index res) or one CSI-IM (im != NULL) measurement: u8_pack.c */
int ue_fab_meas(const ue_fab_cell_t *c, const fapi_nr_dl_config_csirs_pdu_rel15_t *csi,
                const fapi_nr_dl_config_csiim_pdu_rel15_t *im, int res, int frame, int slot, uint32_t tag, ue_fab_job_t *out);
/* UE_FAB_JOBC_FAST (0 = u5_jobc, 1 = u5_jobc_g20, 2 = g20 + every 64th job checked) and its counters v[0] g20 jobs,
  v[1] u5_jobc jobs, v[2] checked, v[3] differences (reference used) */
int ue_fab_jobc_mode(void);
void ue_fab_jobc_stats(uint64_t v[4]);
#endif
