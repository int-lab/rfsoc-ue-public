/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_dci.h: DCI -> PDSCH parameters: interface.
 */
/* r5c_dci.c compiles OAI's own nr_ue_process_dci_dl_11 + extract_11_c_rnti + get_dl_tda_info + FDRA + fill_dmrs_mask
 * + set_antenna_port_parameters + get_cw_info + nr_compute_tbs* against a reduced OAI MAC instance rebuilt from
 * r5c_dlcfg_t (the A53 publishes it: r5c_dlcfg_a53.h). Same source on the R5 (armr5 gcc, no OS) and x86.
 *
 * Everything else returns R5C_DCI_NOT_MINE / R5C_DCI_REFUSE (the A53 path serves it). OAI's AssertFatal inside the
 * copied code (a DCI OAI would abort on) is caught (setjmp) and returned as R5C_DCI_ASSERT. */
#ifndef R5C_DCI_H
#define R5C_DCI_H
#include <stdint.h>
#include "r5c_dlcfg.h"

/* one DCI as the MAC receives it (= fapi_nr_dci_indication_pdu_t's fields; from the fabric's DCI record) */
typedef struct {
  uint16_t rnti;
  uint8_t dci_format;   /* nfapi_nr_dci_formats_e: 0 = 0_0/1_0, 1 = 0_1/1_1 */
  uint8_t coreset_type; /* nfapi_nr_coreset_config_type_e: 0 MIB/SIB1 (CORESET 0), 1 PDCCH-Config */
  int16_t ss_type;      /* NR_SearchSpace__searchSpaceType_PR_common 1 / ue_Specific 2 */
  uint8_t payloadSize;  /* bits */
  uint8_t pad;
  int32_t n_CCE, N_CCE, cset_start;
  uint8_t payload[16] __attribute__((aligned(16))); /* payloadBits (OAI reads it as uint64 little-endian) */
} r5c_dci_in_t;

/* the PDSCH PDU fields OAI's dl_11 writes (X-macro: the library and the host reference fill the same flat struct) */
#define R5C_PDU_FIELDS(X)                                                                                                      \
  X(BWPSize) X(BWPStart) X(SubcarrierSpacing) X(resource_alloc) X(number_rbs) X(start_rb) X(number_symbols) X(start_symbol)   \
  X(refPoint) X(dlDmrsSymbPos) X(dmrsConfigType) X(prb_bundling_size_ind) X(rate_matching_ind) X(zp_csi_rs_trigger)           \
  X(n_codewords) X(harq_process_nbr) X(vrb_to_prb_mapping) X(n_dmrs_cdm_groups) X(dmrs_ports) X(n_front_load_symb)            \
  X(tci_state) X(cbgti) X(codeBlockGroupFlushIndicator) X(PTRSPortIndex) X(PTRSTimeDensity) X(PTRSFreqDensity)                \
  X(PTRSReOffset) X(nEpreRatioOfPDSCHToPTRS) X(mcs_table) X(tbslbrm) X(nscid) X(dlDmrsScramblingId) X(dlDataScramblingId)     \
  X(pduBitmap) X(k1_feedback) X(numCsiRsForRateMatching)
/* one csiRsForRateMatching entry (fapi_nr_dl_config_csirs_pdu_rel15_t's members, in its order) */
#define R5C_CSI_FIELDS(X) X(subcarrier_spacing) X(cyclic_prefix) X(start_rb) X(nr_of_rbs) X(csi_type) X(row) X(freq_domain)        \
  X(symb_l0) X(symb_l1) X(cdm_type) X(freq_density) X(scramb_id) X(power_control_offset) X(power_control_offset_ss)             \
  X(measurement_bitmap) X(last_trs_slot)
#define R5C_CSI_NF 16
#define R5C_CSI_MAX 4 /* NFAPI_MAX_NUM_CSI_RATEMATCH */
#define R5C_CW_FIELDS(X) X(mcs) X(new_data_indicator) X(rv) X(targetCodeRate) X(qamModOrder) X(TBS) X(ldpcBaseGraph) X(Nl)
#define R5C_X_DECL(f) uint32_t f;
typedef struct {
  R5C_PDU_FIELDS(R5C_X_DECL)
  struct {
    R5C_CW_FIELDS(R5C_X_DECL)
  } cw[2];
  uint8_t rb_bitmap[36];
  /* set_harq_status's inputs (the K1 / PUCCH step b): pucch_resource_indicator, K1, DAI, TPC, n_CCE, N_CCE */
  int32_t pri, k1, dai, tpc, n_cce, N_cce, srs_req;
  /* the CSI-RS list OAI's configure_ratematching_csi built (numCsiRsForRateMatching entries). csi_unset[i] bit k =
    field k (R5C_CSI_FIELDS order) was NOT written by OAI's code (exported as 0 here; in OAI's own PDU that member
    keeps whatever the dl_config list entry held before: stale bytes, never read by the rectangles / the job) */
  struct {
    R5C_CSI_FIELDS(R5C_X_DECL)
  } csi[R5C_CSI_MAX];
  uint32_t csi_unset[R5C_CSI_MAX];
} r5c_pdu_t;

enum {
  R5C_DCI_OK = 0,        /* PDSCH PDU produced (= OAI's dl_config entry) */
  R5C_DCI_NOT_MINE = 1,  /* not a C-RNTI DCI 1_1 (UL grant, other RNTI / format): the A53 / OAI */
  R5C_DCI_OAI_DROP = 2,  /* OAI's code returned -1 (OAI drops this DCI: false DCI, invalid field) */
  R5C_DCI_ASSERT = 3,    /* OAI's code hit an AssertFatal (OAI would abort): never sent */
  R5C_DCI_REFUSE = 4,    /* outside v1's scope (config / slot): the A53 path */
  R5C_DCI_NO_CFG = 5,    /* no valid configuration applied */
};
/* why REFUSE (r5c_dci_res_t.refuse). R5C_RF_CSI_SLOT (only with a configuration that carries no CSI-RS map, i.e. a
  ver-1 record): OAI's code ran (HARQ mirror updated, out = the PDU without its csiRsForRateMatching list); every
  other reason: OAI's code did not run */
enum { R5C_RF_CSI_SLOT = 1, R5C_RF_CFG = 2, R5C_RF_NBITS = 4, R5C_RF_SIZE = 8, R5C_RF_PID = 16, R5C_RF_K1IDX = 32, R5C_RF_ANT = 64 };

typedef struct {
  int rc;              /* R5C_DCI_* */
  int refuse;          /* R5C_RF_* */
  int assert_line;     /* OAI's source line of the AssertFatal (R5C_DCI_ASSERT) */
  uint32_t log_w, log_e; /* LOG_W / LOG_E lines OAI's code would have printed */
  int nr_format;       /* nr_dci_format_t extracted (1 = 1_1, 7 = 0_1, -1 none) */
  int row_uni;         /* the slot's 1_1 widths: 0 the snapshot's row, 2 the uniform row, 3 kept from the previous generation of
                          the same config (OAI had cleared the slot's copy at the snapshot) */
} r5c_dci_res_t;

/* the R5's HARQ mirror (get_cw_info's state: OAI's NR_UE_DL_HARQ_STATUS_t R / TBS / last_ndi / round), flushed at a HARQ epoch */
void r5c_dci_flush_harq(void);
void r5c_dci_harq(int pid, int cw, uint32_t *R, uint32_t *TBS, int *last_ndi, int *round);
/* apply a configuration (magic / version / size / checksum checked); 0 or R5C_CFG_* reasons the R5 refuses everything. The
   HARQ mirror is kept across generations (flushed at the first one / a new C-RNTI; OAI's flushes: r5c_dci_flush_harq) */
int r5c_dci_apply_cfg(const r5c_dlcfg_t *c);
/* one DCI at (frame, slot): returns R5C_DCI_*; out filled on R5C_DCI_OK */
int r5c_dci_dl(const r5c_dci_in_t *in, int frame, int slot, r5c_pdu_t *out, r5c_dci_res_t *res);
/* the fabric's DCI record group -> DCIs (the glue core's parser, verbatim); returns the count or < 0 */
int r5c_dci_from_record(const uint32_t *w, int n, r5c_dci_in_t *out, int cap, int *sfn, int *slot, uint32_t *job_id, int *flags);
/* the enum / constant values the shim uses, in r5c_dci_const_names order (the host test compares them with OAI's headers) */
extern const char *const r5c_dci_const_names[];
int r5c_dci_consts(long *v, int n);
#endif
