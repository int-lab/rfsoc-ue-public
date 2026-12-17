/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * oai_pc_types.inc: Extract of OAI's MAC: types of the search-space code.
 */
#define NR_MAX_NUM_BWP 4

#define FAPI_NR_MAX_SS_PER_BWP                     10

#define FAPI_NR_MAX_SS                             FAPI_NR_MAX_SS_PER_BWP*NR_MAX_NUM_BWP

typedef enum {
  NFAPI_NR_FORMAT_0_0_AND_1_0,
  NFAPI_NR_FORMAT_0_1_AND_1_1,
} nfapi_nr_dci_formats_e;

typedef enum {
  NFAPI_NR_CSET_CONFIG_MIB_SIB1 = 0,
  NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG, // implicit assumption of coreset Id other than 0
} nfapi_nr_coreset_config_type_e;

typedef struct {
  /// frequency_domain_resource;
  uint8_t frequency_domain_resource[6];
  uint32_t rb_offset;
  uint8_t StartSymbolIndex;
  uint16_t StartSymbolBitmap;
  uint8_t duration;
  uint8_t CceRegMappingType; //  interleaved or noninterleaved
  uint8_t RegBundleSize;     //  valid if CCE to REG mapping type is interleaved type
  uint8_t InterleaverSize;   //  valid if CCE to REG mapping type is interleaved type
  uint8_t ShiftIndex;        //  valid if CCE to REG mapping type is interleaved type
  uint8_t CoreSetType;
  uint8_t precoder_granularity;
  uint16_t pdcch_dmrs_scrambling_id;
  uint16_t scrambling_rnti;
  uint8_t tci_state_pdcch;
  uint8_t tci_present_in_dci;
} fapi_nr_coreset_t;

typedef struct {
  uint16_t rnti;
  uint16_t BWPSize;
  uint16_t BWPStart;
  uint8_t SubcarrierSpacing;
  fapi_nr_coreset_t coreset;
  uint8_t number_of_candidates;
  uint16_t CCE[64];
  uint8_t L[64];
  // 3GPP TS 38.212 Sec. 7.3.1.0, 3GPP TS 138.131 sec. 6.3.2 (SearchSpace)
  // The maximum number of DCI lengths allowed by the spec are 4, with max 3 for C-RNTI.
  // But a given search space may only support a maximum of 2 DCI formats at a time
  // depending on its search space type configured by RRC. Hence for blind decoding, UE
  // needs to monitor only upto 2 DCI lengths for a given search space.
  uint8_t num_dci_options;  // Num DCIs the UE actually needs to decode (1 or 2)
  uint8_t dci_length_options[2];
  nfapi_nr_dci_formats_e dci_format_options[2];
  uint8_t ss_type_options[2];
} fapi_nr_dl_config_dci_dl_pdu_rel15_t;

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

#define UE_FAB_V_SYMBOL 103 /* PDCCH job verdict: an occasion's last CORESET symbol is > 2 (cbrd would answer zeros) */

