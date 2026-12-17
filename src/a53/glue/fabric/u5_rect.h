/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u5_rect.h: PDSCH rate-matching rectangles: interface and rules.
 */
/* the rate-matching rectangles in C.
 *
 * In plain words: the front descriptor carries up to 8 "rectangles" (symbols x RB range x 12-bit RE pattern x
 * even/odd RB) of REs the PDSCH does not use. This file builds them from what OAI's UE already has
 *
 *   CSI-RS the PDSCH PDU itself: fapi_nr_dl_config_dlsch_pdu_rel15_t.csiRsForRateMatching[] (fapi_nr_ue_interface.h
 *           :527-528), filled by OAI's UE MAC in configure_ratematching_csi (nr_ue_procedures.c:199-270): C-RNTI
 *           only; periodic ZP resources of p-ZP-CSI-RS-ResourceSet (csi_type 2), the periodic NZP resources of
 *           csi-MeasConfig due in this slot (csi_type 1), then the CSI-RS PDUs of this slot's dl_config. Each entry
 *           is mapped from RRC by configure_csi_resource_mapping (nr_ue_scheduler.c:2809). The RE pattern per RB is
 *           OAI's own rule (build_csi_overlap_bitmap, nr_dlsch_demodulation.c:52-109): every single-symbol row, the
 *           lowest num_k set bits of freq_domain (OAI's num_k per row), density 0 = even RBs, 1 = odd RBs, 2 / 3 =
 *           every RB.
 *   SSB OAI's UE does NOT rate-match the PDSCH around SS/PBCH blocks; TS 38.214 5.1.4 says it must. The host does it
 *           from the UE's cell config (fapi_nr_config_request_t.ssb_table, fapi_nr_ue_interface.h:663-675, :742):
 *           first subcarrier = nr_get_ssb_start_sc (nr_phy_common.c:161, as nr_parms.c:408 fills
 *           fp->ssb_start_subcarrier), start symbol per index = nr_get_ssb_start_symbol (nr_parms.c:28), transmitted
 *           indices = ssb_mask_list (bit 31 - i % 32, is_ssb_index_transmitted phy_procedures_nr_ue.c:834), frames
 *           and half-frames = OAI's period rule (get_ssb_index_in_symbol :939, is_ssb_in_symbol :910). Rule by RNTI
 *           type (TS 38.214 5.1.4): SI-RNTI with the DCI 1_0 system-information indicator 0 (SIB1): no SSB rectangle;
 *           everything else: yes. OAI's UE MAC knows the indicator only inside its DCI decoder
 *           (nr_ue_procedures.c:3548, dci_pdu_rel15->system_info_indicator); it is not in the FAPI PDU, so the hook
 *           must pass it.
 *
 * Order (byte-compatible with u5_job.py): NZP / TRS entries in PDU order, then ZP, then SSB blocks by index.
 * Identical rectangles are kept once. With prune = 1 a rectangle that misses the PDSCH (no common symbol, or no RB of
 * its parity inside the PDSCH's CRBs) is left out: it masks nothing, but it would use one of the 8 slots. Rejects
 * (REJ 5, never truncated): a multi-symbol CSI-RS row (5, 7, 8, 10-18) or a row outside 1..18, a freq_domain with
 * fewer set bits than the row needs, an RE index > 11, l0 >= 14 or nr_of_rbs 0 (reason = u5r_last_why(), counted once
 * per refused PDSCH by its first reason / row, u5r_rej_text for the STATS / END line; one line per new reason and one
 * the first time each row is accepted (rectangle kept / pruned / duplicate), formatted on the PDSCH path, written to
 * stderr by u5r_rej_text, i.e. from the STATS / END line, never on the radio thread), more than 8 rectangles (cannot
 * arise from OAI at mu 1: at most 4 CSI-RS entries, fapi_nr_ue_interface.h:19, + 2 SSBs per slot). Refused as bad
 * input (U5R_BAD_INPUT): a CSI count above OAI's array, an SI-RNTI PDSCH without the SI indicator, an RNTI type that
 * has no PDSCH, a rule that needs SSB positions without an SSB view, an SSB SCS other than the PDSCH's. */
#ifndef U5_RECT_H
#define U5_RECT_H
#include <stdint.h>
#include "u5_jobc.h"               /* u5_rect_t: the job file's maskN = the descriptor's rectangle fields */
#include "fapi_nr_ue_interface.h"

#define U5R_MAX_SSB 64
/* the UE's SSB view: filled once per CONFIG.request from fapi_nr_config_request_t + NR_DL_FRAME_PARMS */
typedef struct {
  int valid;                      /* 0 = no view: u5r_rects then refuses (U5R_BAD_INPUT) a PDSCH whose rule needs it */
  int mu;                         /* SCS of the SSB (= ssb_config.scs_common in FR1 here) */
  int slots_per_frame;
  int lmax;                       /* fp->Lmax */
  int start_sc;                   /* fp->ssb_start_subcarrier, in SSB-SCS subcarriers from point A */
  int period;                     /* ssb_table.ssb_period: 0 ms5, 1 ms10, 2 ms20, ... */
  uint32_t mask[2];               /* ssb_table.ssb_mask_list[0..1].ssb_mask */
  int16_t sym_abs[U5R_MAX_SSB];   /* nr_get_ssb_start_symbol per index (symbol in the half frame) */
} u5r_ssb_t;

/* fills the view with OAI's own functions. ssb_type: OAI's fp->ssb_type (1 = case B, 2 = case C at mu 1);
 * fr: 0 = FR1, 1 = FR2 (frequency_range_t). Returns 0 or < 0 on bad input. */
int u5r_ssb_init(u5r_ssb_t *s, int mu, int ssb_type, int lmax, int slots_per_frame, int scs_common,
                 int ssb_offset_point_a, int ssb_subcarrier_offset, int fr, int ssb_period, uint32_t mask0, uint32_t mask1);

/* is SSB index i in (frame, slot)? returns its first symbol in the slot, or -1 (OAI's rule, see above) */
int u5r_ssb_sym_in_slot(const u5r_ssb_t *s, int i, int frame, int slot);

enum { U5R_OK = 0, U5R_REJ = 5, U5R_BAD_INPUT = -1 };
/* why a PDSCH got code 5 from the rectangles (the first reason of the PDU) */
enum { U5R_WHY_OK = 0, U5R_WHY_ROW = 1, U5R_WHY_FD = 2, U5R_WHY_PAT = 3, U5R_WHY_FIELD = 4, U5R_WHY_MANY = 5, U5R_WHY_N = 6 };
typedef struct {
  int rej;                        /* 0 or 5 (front reject code) */
  int n;                          /* rectangles kept */
  u5_rect_t r[16];
  uint8_t kind[16];               /* 1 NZP / TRS, 2 ZP, 3 SSB (as u5_job.py) */
  int n_csi, n_ssb, n_pruned, n_dup;
  int ssb_in_slot;                /* an SSB of the burst is in this slot (whether or not the rule applies) */
} u5r_out_t;

/* p = OAI's UE PDSCH PDU; rnti_type = OAI's nr_rnti_type_t (nr_common.h:33) of the PDSCH; si_ind = the DCI 1_0
 * system-information indicator (only read for TYPE_SI_RNTI_; -1 = unknown = refused); ssb = NULL when the
 * host has none (only legal when the rule says "no SSB"). Returns rej (0 / 5) or U5R_BAD_INPUT. */
int u5r_rects(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, int rnti_type, int si_ind, const u5r_ssb_t *ssb,
              int frame, int slot, int prune, u5r_out_t *o);

/* the RE pattern of one CSI-RS entry (OAI build_csi_overlap_bitmap); returns 0 when the entry is refused (see above) */
int u5r_csi_rect(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, u5_rect_t *r);
/* U5R_WHY_* of the first refusal of the calling thread's last u5r_rects (0 = none); thread-local, so u5r_out_t keeps
 * its layout */
int u5r_last_why(void);
/* the same, returning U5R_WHY_OK or the reason it is refused */
int u5r_csi_rect_why(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, u5_rect_t *r);
/* " u5r_rej=<row>/<freq_domain>/<pattern>/<field>/<rectangles> u5r_rej_rows=<row>:<n>,... " (process totals of the
 * PDSCHs u5r_rects refused, by first reason, whatever verdict ue_fab_pdsch finally gives); writes the pending [u5r]
 * lines to stderr first; returns the characters written */
int u5r_rej_text(char *b, int n);
#endif
