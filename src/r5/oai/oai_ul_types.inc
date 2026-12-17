/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * oai_ul_types.inc: Extract of OAI's MAC: types of the uplink code.
 */
#define cmax(a,b) ({ __typeof__ (a) _a = (a); \
                     __typeof__ (b) _b = (b); \
                     _a > _b ? _a : _b; })

#define cmin(a,b) ({ __typeof__ (a) _a = (a); \
                     __typeof__ (b) _b = (b); \
                     _a < _b ? _a : _b; })

#define max(a,b) cmax(a,b)

#define min(a,b) cmin(a,b)

#define sizeofArray(a) (sizeof(a)/sizeof(*(a)))

typedef enum {
  nrRA_UE_IDLE,
  nrRA_GENERATE_PREAMBLE,
  nrRA_WAIT_RAR,
  nrRA_WAIT_MSGB,
  nrRA_WAIT_CONTENTION_RESOLUTION,
  nrRA_SUCCEEDED,
  nrRA_FAILED,
} nrRA_UE_state_t;

typedef struct {
  uint32_t R;
  uint32_t TBS;
  int last_ndi;
  int round;
} NR_UE_UL_HARQ_INFO_t;

typedef struct {
  uint8_t freq_hopping;
  uint8_t mcs;
  uint8_t Msg3_t_alloc;
  uint16_t Msg3_f_alloc;
} RAR_grant_t;

#define NR_MAX_HARQ_PROCESSES 32

#define NR_MAX_SLOTS_PER_FRAME 160

#define CEILIDIV(a,b) ((a+b-1)/b)

#define ROUNDIDIV(a,b) (((a<<1)+b)/(b<<1))

#define NR_NB_SC_PER_RB 12

#define NR_MAX_PDSCH_TBS 3824

#define MAX_FRAME_NUMBER 0x400

typedef enum {
  pusch_dmrs_type1 = 0,
  pusch_dmrs_type2 = 1
} pusch_dmrs_type_t;

#define RNTI_NAMES /* see 38.321  Table 7.1-2  RNTI usage */      \
  R(TYPE_C_RNTI_) /* Cell RNTI */                                  \
  R(TYPE_CS_RNTI_) /* Configured Scheduling RNTI */                \
  R(TYPE_TC_RNTI_) /* Temporary C-RNTI */                          \
  R(TYPE_P_RNTI_) /* Paging RNTI */                                \
  R(TYPE_SI_RNTI_) /* System information RNTI */                   \
  R(TYPE_RA_RNTI_) /* Random Access RNTI */                        \
  R(TYPE_MSGB_RNTI_) /* Random Access MsgB RNTI */                 \
  R(TYPE_SP_CSI_RNTI_) /* Semipersistent CSI reporting on PUSCH */ \
  R(TYPE_SFI_RNTI_) /* Slot Format Indication on the given cell */ \
  R(TYPE_INT_RNTI_) /* Indication pre-emption in DL */            \
  R(TYPE_TPC_PUSCH_RNTI_) /* PUSCH power control */               \
  R(TYPE_TPC_PUCCH_RNTI_) /* PUCCH power control */               \
  R(TYPE_TPC_SRS_RNTI_)                                           \
  R(TYPE_MCS_C_RNTI_)

#define R(k) k ,
typedef enum { RNTI_NAMES } nr_rnti_type_t;
#undef R

#define FAPI_NR_UL_CONFIG_TYPE_DONE  0x00

#define FAPI_NR_UL_CONFIG_TYPE_PRACH 0x01

#define FAPI_NR_UL_CONFIG_TYPE_PUCCH 0x02

#define FAPI_NR_UL_CONFIG_TYPE_PUSCH 0x03

#define FAPI_NR_UL_CONFIG_TYPE_SRS   0x04

#define FAPI_NR_END 0xff

#define PUSCH_PDU_BITMAP_PUSCH_DATA 0x1

#define PUSCH_PDU_BITMAP_PUSCH_PTRS 0x4

#define NFAPI_UE_MAX_NUM_CB 8

typedef enum {
  NFAPI_NR_FORMAT_0_0_AND_1_0,
  NFAPI_NR_FORMAT_0_1_AND_1_1,
} nfapi_nr_dci_formats_e;

typedef enum {
  NFAPI_NR_CSET_CONFIG_MIB_SIB1 = 0,
  NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG, // implicit assumption of coreset Id other than 0
} nfapi_nr_coreset_config_type_e;

typedef enum {
  NR_DL_DCI_FORMAT_1_0 = 0,
  NR_DL_DCI_FORMAT_1_1,
  NR_DL_DCI_FORMAT_2_0,
  NR_DL_DCI_FORMAT_2_1,
  NR_DL_DCI_FORMAT_2_2,
  NR_DL_DCI_FORMAT_2_3,
  NR_UL_DCI_FORMAT_0_0,
  NR_UL_DCI_FORMAT_0_1,
  NR_DCI_NONE
} nr_dci_format_t;

typedef struct {
  uint32_t val;
  uint8_t nbits;
} dci_field_t;

typedef struct {

  uint8_t     format_indicator; //1 bit
  uint8_t     ra_preamble_index; //6 bits
  uint8_t     ss_pbch_index; //6 bits
  uint8_t     prach_mask_index; //4 bits
  uint8_t     mcs; //5 bits
  uint8_t     ndi; //1 bit
  uint8_t     rv; //2 bits
  dci_field_t harq_pid; // 4/5 bits
  uint8_t     tpc; //2 bits
  uint8_t     short_messages_indicator; //2 bits
  uint8_t     short_messages; //8 bits
  uint8_t     tb_scaling; //2 bits
  uint8_t     pucch_resource_indicator; //3 bits
  uint8_t     system_info_indicator; //1 bit
  uint8_t     ulsch_indicator;
  uint8_t     slot_format_indicator_count;
  uint8_t     *slot_format_indicators;

  uint8_t     pre_emption_indication_count;
  uint16_t    *pre_emption_indications; //14 bit each

  uint8_t     block_number_count;
  uint8_t     *block_numbers;
  uint8_t     padding;

  dci_field_t mcs2; //variable
  dci_field_t ndi2; //variable
  dci_field_t rv2; //variable
  dci_field_t frequency_domain_assignment; //variable
  dci_field_t time_domain_assignment; //variable
  dci_field_t frequency_hopping_flag; //variable
  dci_field_t vrb_to_prb_mapping; //variable
  dci_field_t dai[2]; //variable
  dci_field_t pdsch_to_harq_feedback_timing_indicator; //variable
  dci_field_t carrier_indicator; //variable
  dci_field_t bwp_indicator; //variable
  dci_field_t prb_bundling_size_indicator; //variable
  dci_field_t rate_matching_indicator; //variable
  dci_field_t zp_csi_rs_trigger; //variable
  dci_field_t transmission_configuration_indication; //variable
  dci_field_t srs_request; //variable
  dci_field_t cbgti; //variable
  dci_field_t cbgfi; //variable
  dci_field_t srs_resource_indicator; //variable
  dci_field_t precoding_information; //variable
  dci_field_t csi_request; //variable
  dci_field_t ptrs_dmrs_association; //variable
  dci_field_t beta_offset_indicator; //variable
  dci_field_t cloded_loop_indicator; //variable
  dci_field_t ul_sul_indicator; //variable
  dci_field_t antenna_ports; //variable
  dci_field_t dmrs_sequence_initialization;
  dci_field_t reserved; //1_0/C-RNTI:10 bits, 1_0/P-RNTI: 6 bits, 1_0/SI-&RA-RNTI: 16 bits

} dci_pdu_rel15_t;

typedef enum {
  typeA = 0,
  typeB = 1
} mappingType_t;

typedef struct NR_tda_info {
  mappingType_t mapping_type;
  int startSymbolIndex;
  int nrOfSymbols;
  long k2;
  bool valid_tda;
} NR_tda_info_t;

typedef enum {
  RA_4_STEP = 0,
  RA_2_STEP = 1,
} nr_ra_type_t;

#define MAX_FRONTLOAD_SYMB 2
#define MAX_CDM_GROUPS 3
#define MAX_TYPE1_DMRS_MASK 256
#define MAX_TYPE2_DMRS_MASK 4096

int get_dci_antenna_ports_val(uint8_t rank, uint16_t dmrs_ports, uint8_t cdm, int dmrs_type, uint8_t front_load, int tp);
int decode_dci_antenna_ports_val(uint8_t rank,
                                 const long *dmrs_type,
                                 long tp,
                                 uint8_t val,
                                 uint8_t *cdm,
                                 uint16_t *dmrs_ports,
                                 int *front_load);

typedef struct {
  uint8_t cdm_groups;
  uint16_t port_mask;
  uint8_t num_front_load_symb;
} dci_port_rev_t;

// Type 1 UE reverse tables
static const dci_port_rev_t lut_rev_t1_r1[] = {{1, 1, 1},
                                               {1, 2, 1},
                                               {2, 1, 1},
                                               {2, 2, 1},
                                               {2, 4, 1},
                                               {2, 8, 1},
                                               {2, 1, 2},
                                               {2, 2, 2},
                                               {2, 4, 2},
                                               {2, 8, 2},
                                               {2, 16, 2},
                                               {2, 32, 2},
                                               {2, 64, 2},
                                               {2, 128, 2}};
static const dci_port_rev_t lut_rev_t1_r2[] =
    {{1, 3, 1}, {2, 3, 1}, {2, 12, 1}, {2, 5, 1}, {2, 3, 2}, {2, 12, 2}, {2, 48, 2}, {2, 192, 2}, {2, 17, 2}, {2, 68, 2}};
static const dci_port_rev_t lut_rev_t1_r3[] = {{2, 7, 1}, {2, 19, 2}, {2, 76, 2}};
static const dci_port_rev_t lut_rev_t1_r4[] = {{2, 15, 1}, {2, 51, 2}, {2, 204, 2}, {2, 85, 2}};

// Type 2 UE reverse tables
static const dci_port_rev_t lut_rev_t2_r1[] = {
    {1, 1, 1},   {1, 2, 1},   {2, 1, 1},    {2, 2, 1},    {2, 4, 1}, {2, 8, 1}, {3, 1, 1},  {3, 2, 1},  {3, 4, 1},  {3, 8, 1},
    {3, 16, 1},  {3, 32, 1},  {3, 1, 2},    {3, 2, 2},    {3, 4, 2}, {3, 8, 2}, {3, 16, 2}, {3, 32, 2}, {3, 64, 2}, {3, 128, 2},
    {3, 256, 2}, {3, 512, 2}, {3, 1024, 2}, {3, 2048, 2}, {1, 1, 2}, {1, 2, 2}, {1, 64, 2}, {1, 128, 2}};
static const dci_port_rev_t lut_rev_t2_r2[] = {{1, 3, 1},
                                               {2, 3, 1},
                                               {2, 12, 1},
                                               {3, 3, 1},
                                               {3, 12, 1},
                                               {3, 48, 1},
                                               {2, 5, 1},
                                               {3, 3, 2},
                                               {3, 12, 2},
                                               {3, 48, 2},
                                               {3, 192, 2},
                                               {3, 768, 2},
                                               {3, 3072, 2},
                                               {1, 3, 2},
                                               {1, 192, 2},
                                               {2, 3, 2},
                                               {2, 12, 2},
                                               {2, 192, 2},
                                               {2, 768, 2}};
static const dci_port_rev_t lut_rev_t2_r3[] = {{2, 7, 1}, {3, 7, 1}, {3, 56, 1}, {3, 67, 2}, {3, 268, 2}, {3, 1072, 2}};
static const dci_port_rev_t lut_rev_t2_r4[] = {{2, 15, 1}, {3, 15, 1}, {3, 195, 2}, {3, 780, 2}, {3, 3120, 2}};

static const dci_port_rev_t lut_tp_rev[] = {{2, 1, 1},
                                            {2, 2, 1},
                                            {2, 4, 1},
                                            {2, 8, 1},
                                            {2, 1, 2},
                                            {2, 2, 2},
                                            {2, 4, 2},
                                            {2, 8, 2},
                                            {2, 16, 2},
                                            {2, 32, 2},
                                            {2, 64, 2},
                                            {2, 128, 2}};

typedef enum {
  pusch_dmrs_pos0 = 0,
  pusch_dmrs_pos1 = 1,
  pusch_dmrs_pos2 = 2,
  pusch_dmrs_pos3 = 3,
} pusch_dmrs_AdditionalPosition_t;

typedef enum {
  pusch_len1 = 1,
  pusch_len2 = 2
} pusch_maxLength_t;

#define NFAPI_MAX_NUM_CSI_RATEMATCH 4

typedef struct {
  uint16_t rnti;
  nfapi_nr_dci_formats_e dci_format;
  uint8_t coreset_type;
  int ss_type;
  // n_CCE index of first CCE for PDCCH reception
  int n_CCE;
  // N_CCE is L, or number of CCEs for DCI
  int N_CCE;
  int cset_start;
  uint8_t payloadSize;
  uint8_t payloadBits[16] __attribute__((aligned(16))); // will be cast as uint64
} fapi_nr_dci_indication_pdu_t;

typedef struct {
  uint8_t subcarrier_spacing;       // subcarrierSpacing [3GPP TS 38.211, sec 4.2], Value:0->4
  uint8_t cyclic_prefix;            // 1: Extended
  uint16_t start_rb;                // PRB where this CSI resource starts related to common resource block #0 (CRB#0). Only multiples of 4 are allowed. [3GPP TS 38.331, sec 6.3.2 parameter CSIFrequencyOccupation], Value: 0 ->274
  uint16_t nr_of_rbs;               // Number of PRBs across which this CSI resource spans. Only multiples of 4 are allowed. [3GPP TS 38.331, sec 6.3.2 parameter CSI-FrequencyOccupation], Value: 24 -> 276
  uint8_t csi_type;                 // CSI Type [3GPP TS 38.211, sec 7.4.1.5], Value: 0:TRS; 1:CSI-RS NZP; 2:CSI-RS ZP
  uint8_t row;                      // Row entry into the CSI Resource location table. [3GPP TS 38.211, sec 7.4.1.5.3 and table 7.4.1.5.3-1], Value: 1-18
  uint16_t freq_domain;             // Bitmap defining the frequencyDomainAllocation [3GPP TS 38.211, sec 7.4.1.5.3] [3GPP TS 38.331 CSIResourceMapping], Value: Up to the 12 LSBs, actual size is determined by the Row parameter
  uint8_t symb_l0;                  // The time domain location l0 and firstOFDMSymbolInTimeDomain [3GPP TS 38.211, sec 7.4.1.5.3], Value: 0->13
  uint8_t symb_l1;                  // The time domain location l1 and firstOFDMSymbolInTimeDomain2 [3GPP TS 38.211, sec 7.4.1.5.3], Value: 2->12
  uint8_t cdm_type;                 // The cdm-Type field [3GPP TS 38.211, sec 7.4.1.5.3 and table 7.4.1.5.3-1], Value: 0: noCDM; 1: fd-CDM2; 2: cdm4-FD2-TD2; 3: cdm8-FD2-TD4
  uint8_t freq_density;             // The density field, p and comb offset (for dot5). [3GPP TS 38.211, sec 7.4.1.5.3 and table 7.4.1.5.3-1], Value: 0: dot5 (even RB); 1: dot5 (odd RB); 2: one; 3: three
  uint16_t scramb_id;               // ScramblingID of the CSI-RS [3GPP TS 38.214, sec 5.2.2.3.1], Value: 0->1023
  uint8_t power_control_offset;     // Ratio of PDSCH EPRE to NZP CSI-RSEPRE [3GPP TS 38.214, sec 5.2.2.3.1], Value: 0->23 representing -8 to 15 dB in 1dB steps; 255: L1 is configured with ProfileSSS
  uint8_t power_control_offset_ss;  // Ratio of NZP CSI-RS EPRE to SSB/PBCH block EPRE [3GPP TS 38.214, sec 5.2.2.3.1], Values: 0: -3dB; 1: 0dB; 2: 3dB; 3: 6dB; 255: L1 is configured with ProfileSSS
  uint8_t measurement_bitmap;       // bit 0 RSRP, bit 1 RI, bit 2 LI, bit 3 PMI, bit 4 CQI, bit 5 i1
  uint8_t last_trs_slot;            // indicates to PHY if the slot is end of TRS burst
} fapi_nr_dl_config_csirs_pdu_rel15_t;

typedef enum{vrb_to_prb_mapping_non_interleaved = 0, vrb_to_prb_mapping_interleaved = 1} vrb_to_prb_mapping_t;

typedef struct {
  uint8_t mcs;
  bool new_data_indicator;
  uint8_t rv;
  uint16_t targetCodeRate;
  uint8_t qamModOrder;
  uint32_t TBS;
  uint8_t ldpcBaseGraph;
  uint8_t Nl;
} fapi_nr_dl_cw_info_t;

typedef struct {
  uint16_t BWPSize;
  uint16_t BWPStart;
  uint8_t SubcarrierSpacing;
  uint8_t resource_alloc;
  uint8_t rb_bitmap[36];
  uint16_t number_rbs;
  uint16_t start_rb;
  uint16_t number_symbols;
  uint16_t start_symbol;
  uint8_t refPoint;
  uint16_t dlDmrsSymbPos;
  uint8_t dmrsConfigType;
  uint8_t prb_bundling_size_ind;
  uint8_t rate_matching_ind;
  uint8_t zp_csi_rs_trigger;
  uint8_t n_codewords;
  fapi_nr_dl_cw_info_t cw_info[2];
  uint8_t harq_process_nbr;
  vrb_to_prb_mapping_t vrb_to_prb_mapping;
  uint8_t dai;
  double scaling_factor_S;
  uint8_t pucch_resource_id;
  uint8_t pdsch_to_harq_feedback_time_ind;
  uint8_t n_dmrs_cdm_groups;
  uint16_t dmrs_ports;
  uint8_t n_front_load_symb;
  uint8_t tci_state;
  uint8_t cbgti;
  uint8_t codeBlockGroupFlushIndicator;
  //  to be check the fields needed to L1 with NR_DL_UE_HARQ_t and NR_UE_DLSCH_t
  // PTRS [TS38.214, sec 5.1.6.3]
  /// PT-RS antenna ports [TS38.214, sec 5.1.6.3] [TS38.211, table 7.4.1.2.2-1] Bitmap occupying the 6 LSBs with: bit 0: antenna port 1000 bit 5: antenna port 1005 and for each bit 0: PTRS port not used 1: PTRS port used
  uint8_t PTRSPortIndex;
  /// PT-RS time density [TS38.214, table 5.1.6.3-1] 0: 1 1: 2 2: 4
  uint8_t PTRSTimeDensity;
  /// PT-RS frequency density [TS38.214, table 5.1.6.3-2] 0: 2 1: 4
  uint8_t PTRSFreqDensity;
  /// PT-RS resource element offset [TS38.211, table 7.4.1.2.2-1] Value: 0->3
  uint8_t PTRSReOffset;
  ///  PT-RS-to-PDSCH EPRE ratio [TS38.214, table 4.1-2] Value :0->3
  uint8_t nEpreRatioOfPDSCHToPTRS;
  /// MCS table for this DLSCH
  uint8_t mcs_table;
  uint32_t tbslbrm;
  uint8_t nscid;
  uint16_t dlDmrsScramblingId;
  uint16_t dlDataScramblingId;
  uint16_t pduBitmap;
  uint32_t k1_feedback;
  uint8_t numCsiRsForRateMatching;
  fapi_nr_dl_config_csirs_pdu_rel15_t csiRsForRateMatching[NFAPI_MAX_NUM_CSI_RATEMATCH];
} fapi_nr_dl_config_dlsch_pdu_rel15_t;

typedef struct {
  uint32_t pdu_length;
  uint8_t* fapiTxPdu;
} fapi_nr_tx_request_body_t;

typedef struct
{
  uint8_t rv_index;
  uint8_t harq_process_id;
  bool new_data_indicator;
  uint32_t tb_size;
  uint16_t num_cb;
  uint8_t cb_present_and_position[(NFAPI_UE_MAX_NUM_CB+7) / 8];

} nfapi_nr_ue_pusch_data_t;

typedef struct csi_payload {
  uint64_t part1_payload;
  uint64_t part2_payload;
  int p1_bits;
  int p2_bits;
} nfapi_nr_ue_csi_payload_t;

typedef struct
{
  // payloads with fixed array size
  // no place to free the dinamically allocated
  // vector without L1 implementation
  uint16_t harq_ack_bit_length;
  uint64_t harq_payload;
  nfapi_nr_ue_csi_payload_t csi_payload;
  uint8_t  alpha_scaling; // 0 = 0.5, 1 = 0.65, 2 = 0.8, 3 = 1
  uint8_t  beta_offset_harq_ack;
  uint8_t  beta_offset_csi1;
  uint8_t  beta_offset_csi2;

} nfapi_nr_ue_pusch_uci_t;

typedef struct
{
  uint16_t ptrs_port_index;//PT-RS antenna ports [TS38.214, sec6.2.3.1 and 38.212, section 7.3.1.1.2] Bitmap occupying the 12 LSBs with: bit 0: antenna port 0 bit 11: antenna port 11 and for each bit 0: PTRS port not used 1: PTRS port used
  uint8_t  ptrs_dmrs_port;//DMRS port corresponding to PTRS.
  uint8_t  ptrs_re_offset;//PT-RS resource element offset value taken from 0~11
} nfapi_nr_ue_ptrs_ports_t;

typedef struct
{
  uint8_t  num_ptrs_ports;
  nfapi_nr_ue_ptrs_ports_t* ptrs_ports_list;
  uint8_t  ptrs_time_density;
  uint8_t  ptrs_freq_density;
  uint8_t  ul_ptrs_power;

}nfapi_nr_ue_pusch_ptrs_t;

typedef struct
{
  uint8_t  low_papr_group_number;//Group number for Low PAPR sequence generation.
  uint16_t low_papr_sequence_number;//[TS38.211, sec 5.2.2] For DFT-S-OFDM.
  uint8_t  ul_ptrs_sample_density;//Number of PTRS groups [But I suppose this sentence is misplaced, so as the next one. --Chenyu]
  uint8_t  ul_ptrs_time_density_transform_precoding;//Number of samples per PTRS group

} nfapi_nr_ue_dfts_ofdm_t;

typedef struct
{
  uint16_t beam_idx;//Index of the digital beam weight vector pre-stored at cell configuration. The vector maps this input port to output TXRUs. Value: 0->65535

}nfapi_nr_ue_dig_bf_interface_t;

typedef struct
{
  nfapi_nr_ue_dig_bf_interface_t* dig_bf_interface_list;

} nfapi_nr_ue_ul_beamforming_number_of_prgs_t;

typedef struct
{
  uint16_t num_prgs;
  uint16_t prg_size;
  //watchout: dig_bf_interface here, in table 3-43 it's dig_bf_interfaces
  uint8_t  dig_bf_interface;
  nfapi_nr_ue_ul_beamforming_number_of_prgs_t* prgs_list;//

} nfapi_nr_ue_ul_beamforming_t;

typedef struct
{
  uint16_t pdu_bit_map;//Bitmap indicating presence of optional PDUs (see above)
  uint16_t rnti;
  uint32_t handle;//An opaque handling returned in the RxData.indication and/or UCI.indication message
  //BWP
  uint16_t bwp_size;
  uint16_t bwp_start;
  uint8_t  subcarrier_spacing;
  uint8_t  cyclic_prefix;
  //pusch information always include
  uint16_t target_code_rate;
  uint8_t  qam_mod_order;
  uint8_t  mcs_index;
  uint8_t  mcs_table;
  uint8_t  transform_precoding;
  uint16_t data_scrambling_id;
  uint8_t  nrOfLayers;
  uint8_t  Tpmi;
  //DMRS
  uint16_t  ul_dmrs_symb_pos;
  uint8_t  dmrs_config_type;
  uint16_t ul_dmrs_scrambling_id;
  uint8_t  scid;
  uint8_t  num_dmrs_cdm_grps_no_data;
  uint16_t dmrs_ports;//DMRS ports. [TS38.212 7.3.1.1.2] provides description between DCI 0-1 content and DMRS ports. Bitmap occupying the 11 LSBs with: bit 0: antenna port 1000 bit 11: antenna port 1011 and for each bit 0: DMRS port not used 1: DMRS port used
  //Pusch Allocation in frequency domain [TS38.214, sec 6.1.2.2]
  uint8_t  resource_alloc;
  uint8_t  rb_bitmap[36];
  uint16_t rb_start;
  uint16_t rb_size;
  uint8_t  vrb_to_prb_mapping;
  uint8_t  frequency_hopping;
  uint16_t tx_direct_current_location;//The uplink Tx Direct Current location for the carrier. Only values in the value range of this field between 0 and 3299, which indicate the subcarrier index within the carrier corresponding 1o the numerology of the corresponding uplink BWP and value 3300, which indicates "Outside the carrier" and value 3301, which indicates "Undetermined position within the carrier" are used. [TS38.331, UplinkTxDirectCurrentBWP IE]
  uint8_t  uplink_frequency_shift_7p5khz;
  //Resource Allocation in time domain
  uint8_t  start_symbol_index;
  uint8_t  nr_of_symbols;
  uint32_t tbslbrm;
  uint8_t ldpcBaseGraph;
  uint8_t ulsch_indicator;
  //Optional Data only included if indicated in pduBitmap
  nfapi_nr_ue_pusch_data_t pusch_data;
  nfapi_nr_ue_pusch_uci_t  pusch_uci;
  nfapi_nr_ue_pusch_ptrs_t pusch_ptrs;
  nfapi_nr_ue_dfts_ofdm_t dfts_ofdm;
  //beamforming
  nfapi_nr_ue_ul_beamforming_t beamforming;
  //OAI specific
  int16_t tx_power;
  fapi_nr_tx_request_body_t tx_request_body;
} nfapi_nr_ue_pusch_pdu_t;

typedef struct {
  /// PHY cell ID
  uint16_t phys_cell_id;
  /// Num PRACH occasions
  uint8_t  num_prach_ocas;
  /// PRACH format
  uint8_t  prach_format;
  /// Num RA
  uint8_t  num_ra;
  uint8_t  prach_slot;
  uint8_t  prach_start_symbol;
  /// 38.211 (NCS 38.211 6.3.3.1).
  uint16_t num_cs;
  /// Parameter: prach-rootSequenceIndex, see TS 38.211 (6.3.3.2).
  uint16_t root_seq_id;
  /// Parameter: High-speed-flag, see TS 38.211 (6.3.3.1). 1 corresponds to Restricted set and 0 to Unrestricted set.
  uint8_t  restricted_set;
  /// see TS 38.211 (6.3.3.2).
  uint16_t freq_msg1;
  /// Preamble index for PRACH (0-63)
  uint8_t ra_PreambleIndex;
  /// Requested PRACH transmit power in dBm
  int16_t prach_tx_power;
} fapi_nr_ul_config_prach_pdu;

typedef struct {
  uint16_t rnti;
  uint16_t bwp_size;
  uint16_t bwp_start;
  uint8_t format_type;
  uint8_t start_symbol_index;
  uint8_t nr_of_symbols;
  uint16_t prb_start;
  uint16_t prb_size;
  uint32_t hopping_id;
  uint8_t freq_hop_flag;
  uint8_t group_hop_flag;
  uint8_t sequence_hop_flag;
  uint16_t second_hop_prb;
  uint16_t initial_cyclic_shift;
  uint8_t time_domain_occ_idx;
  uint8_t add_dmrs_flag;
  uint16_t dmrs_scrambling_id;
  uint16_t data_scrambling_id;
  uint8_t dmrs_cyclic_shift;
  uint8_t pi_2bpsk;
  uint8_t mcs;
  uint8_t pre_dft_occ_idx;
  uint8_t pre_dft_occ_len;
  int16_t pucch_tx_power;
  uint32_t n_bit;
  uint64_t payload;
} fapi_nr_ul_config_pucch_pdu;

typedef struct {
  uint16_t rnti;                      // UE RNTI, Value: 1->65535
  uint32_t handle;                    // An opaque handling returned in the SRS.indication
  uint16_t bwp_size;                  // Bandwidth part size [3GPP TS 38.213, sec 12]. Number of contiguous PRBs allocated to the BWP, Value: 1->275
  uint16_t bwp_start;                 // Bandwidth part start RB index from reference CRB [3GPP TS 38.213, sec 12], Value: 0->274
  uint8_t subcarrier_spacing;         // subcarrierSpacing [3GPP TS 38.211, sec 4.2], Value:0->4
  uint8_t cyclic_prefix;              // 1: Extended
  uint8_t num_ant_ports;              // Number of antenna ports N_SRS_ap [3GPP TS 38.211, Sec 6.4.1.4.1], Value: 0 = 1 port, 1 = 2 ports, 2 = 4 ports
  uint8_t num_symbols;                // Number of symbols N_SRS_symb [3GPP TS 38.211, Sec 6.4.1.4.1], Value: 0 = 1 symbol, 1 = 2 symbols, 2 = 4 symbols
  uint8_t num_repetitions;            // Repetition factor R [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 = 1, 1 = 2, 2 = 4
  uint8_t time_start_position;        // Starting position in the time domain l_0 [3GPP TS 38.211, Sec 6.4.1.4.1], Note: the MAC undertakes the translation from startPosition to l_0, Value: 0 --> 13
  uint8_t config_index;               // SRS bandwidth config index C_SRS [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 --> 63
  uint16_t sequence_id;               // SRS sequence ID n_SRS_ID [3GPP TS 38.211, Sec 6.4.1.4.2], Value: 0 --> 1023
  uint8_t bandwidth_index;            // SRS bandwidth index B_SRS [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 --> 3
  uint8_t comb_size;                  // Transmission comb size K_TC [3GPP TS 38.211, Sec 6.4.1.4.2], Value: 0 = comb size 2, 1 = comb size 4, 2 = comb size 8 (Rel16)
  uint8_t comb_offset;                // Transmission comb offset K'_TC[3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 --> 1 (combSize = 0), Value: 0 --> 3 (combSize = 1), Value: 0 --> 7 (combSize = 2)
  uint8_t cyclic_shift;               // Cyclic shift n_CS_SRS [3GPP TS 38.211, Sec 6.4.1.4.2], Value: 0 --> 7 (combSize = 0), Value: 0 --> 11 (combSize = 1), Value: 0 --> 5 (combSize = 2)
  uint8_t frequency_position;         // Frequency domain position n_RRC [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 --> 67
  uint16_t frequency_shift;           // Frequency domain shift n_shift [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 --> 268
  uint8_t frequency_hopping;          // Frequency hopping b_hop [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0 --> 3
  uint8_t group_or_sequence_hopping;  // Group or sequence hopping configuration (RRC parameter groupOrSequenceHopping in SRSResource IE), Value: 0 = No hopping, 1 = Group hopping groupOrSequenceHopping, 2 = Sequence hopping
  uint8_t resource_type;              // Type of SRS resource allocation [3GPP TS 38.211, Sec 6.4.1.4.3], Value: 0: aperiodic, 1: semi-persistent, 2: periodic
  uint16_t t_srs;                     // SRS-Periodicity in slots [3GPP TS 38.211, Sec 6.4.1.4.4], Value: 1,2,3,4,5,8,10,16,20,32,40,64,80,160,320,640,1280,2560
  uint16_t t_offset;                  // Slot offset value [3GPP TS 38.211, Sec 6.4.1.4.3], Value:0->2559
  nfapi_nr_ue_ul_beamforming_t beamforming;
  int16_t tx_power;
} fapi_nr_ul_config_srs_pdu;

typedef struct {
  int pdu_type;
  union {
    fapi_nr_ul_config_prach_pdu prach_config_pdu;
    fapi_nr_ul_config_pucch_pdu pucch_config_pdu;
    nfapi_nr_ue_pusch_pdu_t     pusch_config_pdu;
    fapi_nr_ul_config_srs_pdu   srs_config_pdu;
  };
  pthread_mutex_t* lock;
  int* privateNBpdus;
} fapi_nr_ul_config_request_pdu_t;

typedef struct {
  int epoch_hfn;
  int epoch_sfn;
  int epoch_subframe;

  // orbital angular velocity in rad/ms
  double omega;
  // satellite position vector at epoch time
  position_t pos_sat_0;
  // satellite position vector at 90° orbit
  position_t pos_sat_90;
  // satellite velocity vector at epoch time
  position_t vel_sat_0;
  // satellite velocity vector at 90° orbit
  position_t vel_sat_90;

  // N_common_ta_adj represents common round-trip-time between gNB and SAT received in SIB19 (ms)
  double N_common_ta_adj;
  // drift rate of common ta in µs/s
  double N_common_ta_drift;
  // change rate of common ta drift in µs/s²
  double N_common_ta_drift_variant;

  // cell scheduling offset expressed in terms of 15kHz SCS
  long cell_specific_k_offset;

  bool is_targetcell;
  bool params_changed;
} fapi_nr_ntn_config_t;

typedef struct {
  uint64_t w;
  uint8_t last; /* TLAST of the fabric stream: 1 on the last word of a descriptor */
} u9w_t;

typedef struct {
  u9w_t *v;
  int n;        /* words written */
  int cap;      /* capacity of v */
  int overflow; /* set when a push did not fit (the stream is then unusable) */
} u9w_buf_t;

static inline void u9w_init(u9w_buf_t *b, u9w_t *store, int cap)
{
  b->v = store;
  b->n = 0;
  b->cap = cap;
  b->overflow = 0;
}

static inline void u9w_push(u9w_buf_t *b, uint64_t w, int last)
{
  if (b->n >= b->cap) {
    b->overflow = 1;
    return;
  }
  b->v[b->n].w = w;
  b->v[b->n].last = (uint8_t)(last != 0);
  b->n++;
}

static inline int u9_fit(uint64_t v, int hi, int lo)
{
  const int n = hi - lo + 1;
  return n >= 64 || v < (1ull << n);
}

static inline uint64_t u9_f(uint64_t v, int lo)
{
  return v << lo;
}

enum { U7C_HDR = 0x40, U7C_CW = 0x41, U7C_MAP = 0x42, U7C_PUCCH = 0x43, U7C_PRACH = 0x44, U7C_SRS = 0x45 };

enum {
  U7C_OK = 0,
  U7C_REJ_FIELD = 1,      /* a value does not fit its descriptor bits / is out of the fabric's range */
  U7C_REJ_UCI = 2,
  U7C_REJ_TP = 3,         /* transform precoding */
  U7C_REJ_PTRS = 4,       /* PT-RS (pdu_bit_map bit) */
  U7C_REJ_LAYERS = 5,     /* nrOfLayers != 1 or DMRS port other than 1000 */
  U7C_REJ_DMRS = 6,       /* DMRS type 2 */
  U7C_REJ_HOP = 7,        /* PUSCH frequency hopping / SRS hopping / PUCCH group or sequence hopping */
  U7C_REJ_ALLOC = 8,      /* PUSCH type-0 allocation or interleaved VRB */
  U7C_REJ_NOTB = 9,       /* PUSCH without TB bytes, or TB size 0 */
  U7C_REJ_PUCCH_FMT = 10, /* PUCCH format 3 / 4 */
  U7C_REJ_F2_BITS = 11,
  U7C_REJ_PRACH_LONG = 12,/* long sequence (839) or a dftlen other than 4096 / 2048 / 1024 */
  U7C_REJ_PRACH_RS = 13,  /* restricted set */
  U7C_REJ_SRS_PORTS = 14, /* more than 1 SRS port */
  U7C_REJ_SRS_OAI = 15,   /* OAI's generate_srs_nr refused the configuration */
  U7C_REJ_LIMIT = 16,     /* more PDUs of a kind than the fabric takes per slot (1 PUSCH, 2 PUCCH, 1 PRACH, 1 SRS) */
  U7C_REJ_BUF = 17,       /* output buffer too small */
};

#define U7C_MAX_FD 8

typedef struct {
  int fft;                  /* fp->ofdm_symbol_size */
  int n_rb_ul;              /* fp->N_RB_UL */
  int mu;                   /* fp->numerology_index (the PUSCH SCS) */
  int samples_per_subframe; /* fp->samples_per_subframe */
  int slots_per_subframe;   /* fp->slots_per_subframe */
  int nb_prefix_samples, nb_prefix_samples0; /* fp-> (prach_start for a start symbol != 0) */
  /* nrUE_config.prach_config (generate_nr_prach reads these, nr_prach.c:35-40) */
  int prach_sequence_length; /* 0 = 839, 1 = 139 */
  int prach_mu;              /* prach_sub_c_spacing */
  int n_fd;                  /* num_prach_fd_occasions */
  int k1[U7C_MAX_FD];        /* num_prach_fd_occasions_list[i].k1 (msg1-FrequencyStart, PRBs) */
} u7c_cell_t;

typedef struct {
  int frame, slot;
  int burst_start, burst_end; /* header [28], [29] */
  int ta_target;              /* header [30] */
  uint16_t n_ta_offset;       /* samples, header [47:32] */
  int32_t ta;                 /* samples, signed, header p1 */
  uint16_t seq;               /* host sequence number, header [63:48] */
} u7c_slot_t;

typedef struct {
  uint16_t gain;
  uint16_t pdu_index;     /* PUSCH: dlsch_front's pdu index (pairs CW and MAP in the chain) */
  uint8_t srs_table_slot; /* SRS: which of the 4 downloaded sequence tables (host cache) */
} u7c_opt_t;

typedef struct {
  u7c_cell_t cell;
  int16_t *srs_scratch;  /* 14 x fft c16, for generate_srs_nr */
  uint8_t srs_key[sizeof(fapi_nr_ul_config_srs_pdu)];
  int srs_key_valid;
  int srs_rej;
  int srs_first, srs_ktc, srs_msc, srs_l0, srs_nsym;
  /* counters (the host's stats) */
  uint32_t n_slots, n_desc, n_rej[32], n_dropped_prach_slot;
} u7c_ctx_t;

