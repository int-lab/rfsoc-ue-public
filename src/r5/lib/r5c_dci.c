/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_dci.c: DCI 1_1 / 1_0 -> PDSCH parameters, built from OAI's own code.
 */
/* This translation unit = the shim around OAI's own text: reduced OAI MAC / ASN.1 types (only the members the copied
 * code touches, OAI's member names: the verbatim code itself checks every member it uses at compile time), LOG_* ->
 * counters, AssertFatal -> longjmp (the DCI is not served), the four MAC side effects of dl_11 that are not the PDU
 * (set_harq_status, accumulate_dl_stats, aperiodic SRS, PTRS) as recorders. Nothing of OAI's DCI arithmetic is
 * re-typed here. */
#include <math.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "r5c_dci.h"

/* ---- names (no clash with OAI's objects in the host test) */
#define NRRIV2BW r5o_NRRIV2BW
#define NRRIV2PRBOFFSET r5o_NRRIV2PRBOFFSET
#define SLIV2SL r5o_SLIV2SL
#define nr_get_Qm_dl r5o_nr_get_Qm_dl
#define nr_get_code_rate_dl r5o_nr_get_code_rate_dl
#define get_BG r5o_get_BG
#define nr_compute_tbs r5o_nr_compute_tbs
#define nr_compute_tbslbrm r5o_nr_compute_tbslbrm
#define get_info_from_tda_tables r5o_get_info_from_tda_tables
#define get_default_table_type r5o_get_default_table_type
#define set_tda_info_from_list r5o_set_tda_info_from_list
#define get_dl_tdalist r5o_get_dl_tdalist
#define get_dl_tda_info r5o_get_dl_tda_info
#define getRBGSize r5o_getRBGSize
#define fill_dmrs_mask r5o_fill_dmrs_mask
#define get_FeedbackDisabled r5o_get_FeedbackDisabled
#define set_antenna_port_parameters r5o_set_antenna_port_parameters
#define get_dl_config_request r5o_get_dl_config_request
#define get_rnti_type r5o_get_rnti_type
#define ue_fab_parse_dci r5o_ue_fab_parse_dci
#define nr_ue_process_dci_freq_dom_resource_assignment r5o_nr_ue_process_dci_freq_dom_resource_assignment
#define csi_period_offset r5o_csi_period_offset
#define configure_csi_resource_mapping r5o_configure_csi_resource_mapping
#define table_5_1_2_1_1_2_time_dom_res_alloc_A_dmrs_typeA_pos2 r5o_tA2
#define table_5_1_2_1_1_2_time_dom_res_alloc_A_dmrs_typeA_pos3 r5o_tA3
#define table_5_1_2_1_1_3_time_dom_res_alloc_A_extCP_dmrs_typeA_pos2 r5o_tAe2
#define table_5_1_2_1_1_3_time_dom_res_alloc_A_extCP_dmrs_typeA_pos3 r5o_tAe3
#define table_5_1_2_1_1_4_time_dom_res_alloc_B_dmrs_typeA_pos2 r5o_tB2
#define table_5_1_2_1_1_4_time_dom_res_alloc_B_dmrs_typeA_pos3 r5o_tB3
#define table_5_1_2_1_1_5_time_dom_res_alloc_C_dmrs_typeA_pos2 r5o_tC2
#define table_5_1_2_1_1_5_time_dom_res_alloc_C_dmrs_typeA_pos3 r5o_tC3

/* ---- LOG / AssertFatal */
static jmp_buf g_jb;
static int g_in_oai;                 /* inside a guarded call: AssertFatal longjmps */
static uint32_t g_log_w, g_log_e;
static int g_assert_line;
static void r5o_assert(int line)
{
  g_assert_line = line;
  if (g_in_oai)
    longjmp(g_jb, 1);
  for (;;) {
  } /* outside a guarded call: never (stop here: the R5's watchdog / the A53 sees no heartbeat) */
}
#define LOG_E(c, ...) (g_log_e++)
#define LOG_W(c, ...) (g_log_w++)
#define LOG_I(c, ...) do { } while (0)
#define LOG_D(c, ...) do { } while (0)
#define AssertFatal(cond, ...) do { if (!(cond)) r5o_assert(__LINE__); } while (0)
#define rnti_types(x) ""

/* ---- reduced ASN.1 types (members as OAI's generated headers; values checked by the host test) */
#define A_SEQUENCE_OF(T) struct { T **array; int count; int size; }
typedef long NR_ZP_CSI_RS_ResourceId_t;
typedef struct NR_PTRS_DownlinkConfig { long dummy; } NR_PTRS_DownlinkConfig_t;
typedef struct { int present; union { void *release; NR_PTRS_DownlinkConfig_t *setup; } choice; } NR_SetupRelease_PTRS_DownlinkConfig_t;
typedef struct NR_DMRS_DownlinkConfig {
  long *dmrs_Type;
  long *dmrs_AdditionalPosition;
  long *maxLength;
  long *scramblingID0;
  long *scramblingID1;
  NR_SetupRelease_PTRS_DownlinkConfig_t *phaseTrackingRS;
} NR_DMRS_DownlinkConfig_t;
enum { NR_SetupRelease_DMRS_DownlinkConfig_PR_NOTHING, NR_SetupRelease_DMRS_DownlinkConfig_PR_release, NR_SetupRelease_DMRS_DownlinkConfig_PR_setup };
typedef struct NR_SetupRelease_DMRS_DownlinkConfig {
  int present;
  union { void *release; NR_DMRS_DownlinkConfig_t *setup; } choice;
} NR_SetupRelease_DMRS_DownlinkConfig_t;
typedef struct NR_PDSCH_TimeDomainResourceAllocation {
  long *k0;
  long mappingType;
  long startSymbolAndLength;
} NR_PDSCH_TimeDomainResourceAllocation_t;
typedef struct NR_PDSCH_TimeDomainResourceAllocationList {
  A_SEQUENCE_OF(NR_PDSCH_TimeDomainResourceAllocation_t) list;
} NR_PDSCH_TimeDomainResourceAllocationList_t;
typedef struct { int present; union { void *release; NR_PDSCH_TimeDomainResourceAllocationList_t *setup; } choice; } NR_SetupRelease_PDSCH_TimeDomainResourceAllocationList_t;
/* the CSI-RS resource members OAI's csi_period_offset / configure_csi_resource_mapping read (OAI's generated
  NR_CSI-RS-ResourceMapping.h / NR_CSI-ResourcePeriodicityAndOffset.h / NR_CSI-ReportConfig.h; enum values checked
  by the host test) */
typedef struct { uint8_t *buf; size_t size; int bits_unused; } BIT_STRING_t;
typedef int NULL_t;
typedef enum { NR_CSI_ResourcePeriodicityAndOffset_PR_NOTHING, NR_CSI_ResourcePeriodicityAndOffset_PR_slots4,
               NR_CSI_ResourcePeriodicityAndOffset_PR_slots5, NR_CSI_ResourcePeriodicityAndOffset_PR_slots8,
               NR_CSI_ResourcePeriodicityAndOffset_PR_slots10, NR_CSI_ResourcePeriodicityAndOffset_PR_slots16,
               NR_CSI_ResourcePeriodicityAndOffset_PR_slots20, NR_CSI_ResourcePeriodicityAndOffset_PR_slots32,
               NR_CSI_ResourcePeriodicityAndOffset_PR_slots40, NR_CSI_ResourcePeriodicityAndOffset_PR_slots64,
               NR_CSI_ResourcePeriodicityAndOffset_PR_slots80, NR_CSI_ResourcePeriodicityAndOffset_PR_slots160,
               NR_CSI_ResourcePeriodicityAndOffset_PR_slots320, NR_CSI_ResourcePeriodicityAndOffset_PR_slots640
} NR_CSI_ResourcePeriodicityAndOffset_PR;
typedef struct NR_CSI_ResourcePeriodicityAndOffset {
  NR_CSI_ResourcePeriodicityAndOffset_PR present;
  union { long slots4, slots5, slots8, slots10, slots16, slots20, slots32, slots40, slots64, slots80, slots160, slots320, slots640; } choice;
} NR_CSI_ResourcePeriodicityAndOffset_t;
typedef enum { NR_CSI_ReportPeriodicityAndOffset_PR_NOTHING, NR_CSI_ReportPeriodicityAndOffset_PR_slots4,
               NR_CSI_ReportPeriodicityAndOffset_PR_slots5, NR_CSI_ReportPeriodicityAndOffset_PR_slots8,
               NR_CSI_ReportPeriodicityAndOffset_PR_slots10, NR_CSI_ReportPeriodicityAndOffset_PR_slots16,
               NR_CSI_ReportPeriodicityAndOffset_PR_slots20, NR_CSI_ReportPeriodicityAndOffset_PR_slots40,
               NR_CSI_ReportPeriodicityAndOffset_PR_slots80, NR_CSI_ReportPeriodicityAndOffset_PR_slots160,
               NR_CSI_ReportPeriodicityAndOffset_PR_slots320 } NR_CSI_ReportPeriodicityAndOffset_PR;
typedef struct NR_CSI_ReportConfig { /* csi_period_offset's report branch (always called with csirep NULL here) */
  struct {
    struct {
      struct {
        struct { NR_CSI_ReportPeriodicityAndOffset_PR present;
                 union { long slots4, slots5, slots8, slots10, slots16, slots20, slots40, slots80, slots160, slots320; } choice;
        } reportSlotConfig;
      } *periodic;
    } choice;
  } reportConfigType;
} NR_CSI_ReportConfig_t;
enum { NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_NOTHING, NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row1,
       NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row2, NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row4,
       NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_other };
enum { NR_CSI_RS_ResourceMapping__nrofPorts_p1 = 0, NR_CSI_RS_ResourceMapping__nrofPorts_p2 = 1, NR_CSI_RS_ResourceMapping__nrofPorts_p4 = 2,
       NR_CSI_RS_ResourceMapping__nrofPorts_p8 = 3, NR_CSI_RS_ResourceMapping__nrofPorts_p12 = 4, NR_CSI_RS_ResourceMapping__nrofPorts_p16 = 5,
       NR_CSI_RS_ResourceMapping__nrofPorts_p24 = 6, NR_CSI_RS_ResourceMapping__nrofPorts_p32 = 7 };
enum { NR_CSI_RS_ResourceMapping__cdm_Type_noCDM = 0, NR_CSI_RS_ResourceMapping__cdm_Type_fd_CDM2 = 1,
       NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2 = 2, NR_CSI_RS_ResourceMapping__cdm_Type_cdm8_FD2_TD4 = 3 };
enum { NR_CSI_RS_ResourceMapping__density_PR_NOTHING, NR_CSI_RS_ResourceMapping__density_PR_dot5, NR_CSI_RS_ResourceMapping__density_PR_one,
       NR_CSI_RS_ResourceMapping__density_PR_three, NR_CSI_RS_ResourceMapping__density_PR_spare };
enum { NR_CSI_RS_ResourceMapping__density__dot5_evenPRBs = 0, NR_CSI_RS_ResourceMapping__density__dot5_oddPRBs = 1 };
typedef struct NR_CSI_FrequencyOccupation { long startingRB; long nrofRBs; } NR_CSI_FrequencyOccupation_t;
typedef struct NR_CSI_RS_ResourceMapping {
  struct { int present; union { BIT_STRING_t row1, row2, row4, other; } choice; } frequencyDomainAllocation;
  long nrofPorts;
  long firstOFDMSymbolInTimeDomain;
  long *firstOFDMSymbolInTimeDomain2;
  long cdm_Type;
  struct { int present; union { long dot5; NULL_t one, three, spare; } choice; } density;
  NR_CSI_FrequencyOccupation_t freqBand;
} NR_CSI_RS_ResourceMapping_t;
typedef struct NR_ZP_CSI_RS_Resource {
  NR_ZP_CSI_RS_ResourceId_t zp_CSI_RS_ResourceId;
  NR_CSI_RS_ResourceMapping_t resourceMapping;
  NR_CSI_ResourcePeriodicityAndOffset_t *periodicityAndOffset;
} NR_ZP_CSI_RS_Resource_t;
typedef struct NR_ZP_CSI_RS_ResourceSet {
  struct { A_SEQUENCE_OF(NR_ZP_CSI_RS_ResourceId_t) list; } zp_CSI_RS_ResourceIdList;
} NR_ZP_CSI_RS_ResourceSet_t;
typedef struct { int present; union { void *release; NR_ZP_CSI_RS_ResourceSet_t *setup; } choice; } NR_SetupRelease_ZP_CSI_RS_ResourceSet_t;
typedef struct NR_PDSCH_Config {
  long *dataScramblingIdentityPDSCH;
  NR_SetupRelease_DMRS_DownlinkConfig_t *dmrs_DownlinkForPDSCH_MappingTypeA;
  NR_SetupRelease_DMRS_DownlinkConfig_t *dmrs_DownlinkForPDSCH_MappingTypeB;
  long *vrb_ToPRB_Interleaver;
  long resourceAllocation;
  NR_SetupRelease_PDSCH_TimeDomainResourceAllocationList_t *pdsch_TimeDomainAllocationList;
  long rbg_Size;
  long *mcs_Table;
  long *maxNrofCodeWordsScheduledByDCI;
  struct { A_SEQUENCE_OF(NR_ZP_CSI_RS_Resource_t) list; } *zp_CSI_RS_ResourceToAddModList;
  NR_SetupRelease_ZP_CSI_RS_ResourceSet_t *p_ZP_CSI_RS_ResourceSet;
} NR_PDSCH_Config_t;
enum { NR_PDSCH_Config__resourceAllocation_resourceAllocationType0 = 0, NR_PDSCH_Config__resourceAllocation_resourceAllocationType1 = 1,
       NR_PDSCH_Config__resourceAllocation_dynamicSwitch = 2 };
enum { NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n1 = 0, NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2 = 1 };
enum { NR_PDSCH_Config__mcs_Table_qam256 = 0, NR_PDSCH_Config__mcs_Table_qam64LowSE = 1 };
enum { NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos0 = 0, NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos1 = 1,
       NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos3 = 2 };
enum { NR_ServingCellConfigCommon__dmrs_TypeA_Position_pos2 = 0, NR_ServingCellConfigCommon__dmrs_TypeA_Position_pos3 = 1 };
enum { NR_SearchSpace__searchSpaceType_PR_NOTHING = 0, NR_SearchSpace__searchSpaceType_PR_common = 1,
       NR_SearchSpace__searchSpaceType_PR_ue_Specific = 2 };
typedef struct NR_NZP_CSI_RS_Resource {
  NR_CSI_RS_ResourceMapping_t resourceMapping;
  NR_CSI_ResourcePeriodicityAndOffset_t *periodicityAndOffset;
} NR_NZP_CSI_RS_Resource_t;
typedef struct NR_CSI_MeasConfig {
  struct { A_SEQUENCE_OF(NR_NZP_CSI_RS_Resource_t) list; } *nzp_CSI_RS_ResourceToAddModList;
} NR_CSI_MeasConfig_t;
typedef struct NR_PUCCH_ResourceSet {
  struct { A_SEQUENCE_OF(long) list; } resourceList;
} NR_PUCCH_ResourceSet_t;
typedef struct NR_PUCCH_Config {
  struct { A_SEQUENCE_OF(NR_PUCCH_ResourceSet_t) list; } *resourceSetToAddModList;
  struct { A_SEQUENCE_OF(long) list; } *dl_DataToUL_ACK;
} NR_PUCCH_Config_t;
typedef struct { uint8_t *buf; size_t size; int bits_unused; } NR_DownlinkHARQ_FeedbackDisabled_r17_t;
typedef uint32_t frame_t;
typedef struct { uint16_t rb_size, rb_start; } nfapi_nr_ue_pusch_pdu_t; /* the UL part of the FDRA function (never called with it) */

/* ---- OAI's macros / enums / FAPI typedefs (verbatim) */
#define FAPI_NR_DL_CONFIG_LIST_NUM 2 /* OAI: 10 - the R5's slot list holds the one DLSCH entry dl_11 adds (index 0) */
typedef struct { double X, Y, Z; } position_t;
#include "../oai/oai_dci_types.inc"

/* ---- reduced MAC types (OAI's member names) */
typedef struct {
  uint32_t R;
  uint32_t TBS;
  int last_ndi;
  int round;
} NR_UE_DL_HARQ_STATUS_t;
typedef struct NR_UE_DL_BWP {
  int scs;
  long *cyclicprefix;
  uint16_t BWPSize;
  uint16_t BWPStart;
  NR_PDSCH_TimeDomainResourceAllocationList_t *tdaList_Common;
  NR_PDSCH_Config_t *pdsch_Config;
} NR_UE_DL_BWP_t;
typedef struct NR_UE_UL_BWP {
  NR_PUCCH_Config_t *pucch_Config;
} NR_UE_UL_BWP_t;
typedef struct {
  long *xOverhead_PDSCH;
  long *maxMIMO_Layers_PDSCH;
  NR_CSI_MeasConfig_t *csi_MeasConfig;
  int dl_bw_tbslbrm;
  NR_DownlinkHARQ_FeedbackDisabled_r17_t *downlinkHARQ_FeedbackDisabled_r17;
} NR_UE_ServingCell_Info_t;
typedef struct { uint16_t ra_rnti, MsgB_rnti, t_crnti; nrRA_UE_state_t ra_state; } RA_config_t;
#define NR_MAX_HARQ_ROUNDS_FOR_STATS 16
typedef struct {
  RA_config_t ra;
  uint16_t crnti;
  long physCellId;
  int dmrs_TypeA_Position;
  NR_UE_ServingCell_Info_t sc_info;
  NR_UE_DL_BWP_t *current_DL_BWP;
  NR_UE_UL_BWP_t *current_UL_BWP;
  uint32_t uecap_maxMIMO_PDSCH_layers;
  long rx2tx_capability;
  struct { int numb_slots_frame; } frame_structure;
  struct { struct { fapi_nr_ntn_config_t ntn_config; } config_req; } phy_config;
  fapi_nr_dl_config_request_t *dl_config_request;
  NR_UE_DL_HARQ_STATUS_t dl_harq_info[NR_MAX_HARQ_PROCESSES][2];
  struct { struct { uint64_t rounds[NR_MAX_HARQ_ROUNDS_FOR_STATS]; } dl; } stats;
} NR_UE_MAC_INST_t;

/* ---- the MAC side effects dl_11 calls (recorders; the PDU is OAI's) */
static r5c_pdu_t *g_out;
long ue_fab_b6d_k1_relief(void) __attribute__((weak)); /* nr_ue_k1_floor: the A53's k1_floor is published already reduced */
static void set_harq_status(NR_UE_MAC_INST_t *mac, uint8_t pucch_id, uint8_t harq_id, int cw_id, int8_t delta_pucch,
                            uint16_t data_toul_fb, uint8_t dai, int n_CCE, int N_CCE, frame_t frame, int slot)
{
  (void)mac, (void)harq_id, (void)cw_id, (void)frame, (void)slot;
  if (g_out)
    g_out->pri = pucch_id, g_out->tpc = delta_pucch, g_out->k1 = data_toul_fb, g_out->dai = dai, g_out->n_cce = n_CCE, g_out->N_cce = N_CCE;
}
static void accumulate_dl_stats(NR_UE_MAC_INST_t *mac, fapi_nr_dl_config_dlsch_pdu_rel15_t *p, fapi_nr_dl_cw_info_t *cw, int nrb)
{
  (void)mac, (void)p, (void)cw, (void)nrb;
}
static void nr_ue_aperiodic_srs_scheduling(NR_UE_MAC_INST_t *mac, long req, int frame, int slot)
{
  (void)mac, (void)frame, (void)slot;
  if (g_out)
    g_out->srs_req = (int32_t)req;
}
static bool set_dl_ptrs_values(NR_PTRS_DownlinkConfig_t *c, uint16_t rb, uint8_t mcs, uint8_t tab, uint8_t *K, uint8_t *L,
                               uint8_t *port, uint8_t *epre, uint8_t *reoff, uint8_t nsym)
{
  AssertFatal(false, "PTRS: not in the R5 v1 (config refused)\n");
  return false;
}
/* csi_period_offset (nr_mac_common.c) and configure_csi_resource_mapping (nr_ue_scheduler.c) are OAI's own text now,
  compiled ahead of configure_ratematching_csi in gen/oai_dci_code.inc */

#include "../oai/oai_dci_code.inc"

/* ---- the R5's MAC instance, rebuilt from r5c_dlcfg_t */
static struct {
  int ok;
  r5c_dlcfg_t c;
  NR_UE_MAC_INST_t mac;
  NR_UE_DL_BWP_t dl;
  NR_UE_UL_BWP_t ul;
  NR_PDSCH_Config_t pdsch;
  NR_SetupRelease_DMRS_DownlinkConfig_t srA, srB;
  NR_DMRS_DownlinkConfig_t dA, dB;
  long dA_type, dA_add, dA_len, dA_s0, dA_s1, dB_type, dB_add, dB_len, dB_s0, dB_s1;
  long vrb, data_scr, maxcw, mcs_table, xoh, maxmimo, cp;
  NR_SetupRelease_PDSCH_TimeDomainResourceAllocationList_t tda_sr;
  NR_PDSCH_TimeDomainResourceAllocationList_t tda_ded, tda_common;
  NR_PDSCH_TimeDomainResourceAllocation_t tded[R5C_TDA_MAX], tcom[R5C_TDA_MAX];
  NR_PDSCH_TimeDomainResourceAllocation_t *pded[R5C_TDA_MAX], *pcom[R5C_TDA_MAX];
  long k0ded[R5C_TDA_MAX], k0com[R5C_TDA_MAX];
  NR_PUCCH_Config_t pucch;
  struct { A_SEQUENCE_OF(NR_PUCCH_ResourceSet_t) list; } rsl;
  NR_PUCCH_ResourceSet_t rs[R5C_PUCCH_SETS];
  NR_PUCCH_ResourceSet_t *prs[R5C_PUCCH_SETS];
  struct { A_SEQUENCE_OF(long) list; } k1l;
  long k1v[R5C_K1_MAX];
  long *pk1[R5C_K1_MAX];
  fapi_nr_dl_config_request_t dlreq[R5C_SLOTS];
  dci_pdu_rel15_t dci[R5C_SLOTS]; /* def_dci_pdu_rel15[slot][NR_DL_DCI_FORMAT_1_1] */
  int ant_rows;                   /* rows of the smallest one-codeword antenna-port table of the DMRS configs */
  uint8_t row_ok[R5C_SLOTS];      /* 1 = the snapshot's row, 3 = kept from the same config, 2 = the uniform row, 0 = none */
  uint8_t nbr[R5C_SLOTS][R5C_NB_N]; /* the width rows in use */
  int ever;                       /* a configuration was applied before (HARQ mirror kept across generations) */
  /* the CSI-RS objects configure_ratematching_csi reads (sc_info.csi_MeasConfig, pdsch_Config ZP list + p-ZP set) */
  NR_CSI_MeasConfig_t meas;
  struct { A_SEQUENCE_OF(NR_NZP_CSI_RS_Resource_t) list; } nzpl;
  NR_NZP_CSI_RS_Resource_t nzp[R5C_CSI_RES_MAX];
  NR_NZP_CSI_RS_Resource_t *pnzp[R5C_CSI_RES_MAX];
  struct { A_SEQUENCE_OF(NR_ZP_CSI_RS_Resource_t) list; } zpl;
  NR_ZP_CSI_RS_Resource_t zp[R5C_CSI_RES_MAX];
  NR_ZP_CSI_RS_Resource_t *pzp[R5C_CSI_RES_MAX];
  NR_SetupRelease_ZP_CSI_RS_ResourceSet_t zps;
  NR_ZP_CSI_RS_ResourceSet_t zpset;
  NR_ZP_CSI_RS_ResourceId_t zpid[R5C_CSI_RES_MAX];
  NR_ZP_CSI_RS_ResourceId_t *pzpid[R5C_CSI_RES_MAX];
  NR_CSI_ResourcePeriodicityAndOffset_t po_n[R5C_CSI_RES_MAX], po_z[R5C_CSI_RES_MAX];
  long sym2_n[R5C_CSI_RES_MAX], sym2_z[R5C_CSI_RES_MAX];
  uint8_t fb_n[R5C_CSI_RES_MAX][2], fb_z[R5C_CSI_RES_MAX][2];
} g;
/* one CSI-RS resource object from its RRC members (r5c_csi_res_t) */
static void csi_res_build(NR_CSI_RS_ResourceMapping_t *m, NR_CSI_ResourcePeriodicityAndOffset_t **pop, NR_CSI_ResourcePeriodicityAndOffset_t *po,
                          long *sym2, uint8_t *fb, const r5c_csi_res_t *r)
{
  memset(m, 0, sizeof(*m));
  *pop = NULL;
  if (r->has_po) {
    memset(po, 0, sizeof(*po));
    po->present = (NR_CSI_ResourcePeriodicityAndOffset_PR)r->po_present;
    po->choice.slots640 = r->po_value;
    *pop = po;
  }
  m->frequencyDomainAllocation.present = r->fda_present;
  fb[0] = r->fda_buf[0], fb[1] = r->fda_buf[1];
  BIT_STRING_t *b = &m->frequencyDomainAllocation.choice.row1; /* union: every choice is a BIT STRING at the same place */
  b->buf = r->fda_size ? fb : NULL, b->size = r->fda_size;
  m->nrofPorts = r->nrofPorts;
  m->firstOFDMSymbolInTimeDomain = r->first_sym;
  if (r->has_first_sym2) *sym2 = r->first_sym2, m->firstOFDMSymbolInTimeDomain2 = sym2;
  m->cdm_Type = r->cdm_type;
  m->density.present = r->density_present;
  if (r->density_present == NR_CSI_RS_ResourceMapping__density_PR_dot5) m->density.choice.dot5 = r->density_dot5;
  m->freqBand.startingRB = r->startingRB, m->freqBand.nrofRBs = r->nrofRBs;
}
static int ant_rows1(const r5c_dmrs_cfg_t *d)
{
  /* set_antenna_port_parameters' one-codeword tables (rows: sizeof of the verbatim tables) */
  return !d->has_type ? (!d->has_maxlen ? (int)(sizeof(table_7_3_2_3_3_1) / sizeof(table_7_3_2_3_3_1[0]))
                                        : (int)(sizeof(table_7_3_2_3_3_2_oneCodeword) / sizeof(table_7_3_2_3_3_2_oneCodeword[0])))
                      : (!d->has_maxlen ? (int)(sizeof(table_7_3_2_3_3_3_oneCodeword) / sizeof(table_7_3_2_3_3_3_oneCodeword[0]))
                                        : (int)(sizeof(table_7_3_2_3_3_4_oneCodeword) / sizeof(table_7_3_2_3_3_4_oneCodeword[0])));
}

void r5c_dci_flush_harq(void)
{
  for (int p = 0; p < NR_MAX_HARQ_PROCESSES; p++)
    for (int c = 0; c < 2; c++) { /* nr_ue_scheduler.c flush_harq_buffers, DL part */
      memset(&g.mac.dl_harq_info[p][c], 0, sizeof(g.mac.dl_harq_info[p][c]));
      g.mac.dl_harq_info[p][c].last_ndi = -1;
    }
}

static void dmrs_build(NR_SetupRelease_DMRS_DownlinkConfig_t *sr, NR_DMRS_DownlinkConfig_t *d, const r5c_dmrs_cfg_t *c, long *ty,
                       long *ad, long *ln, long *s0, long *s1)
{
  memset(d, 0, sizeof(*d));
  sr->present = c->setup ? NR_SetupRelease_DMRS_DownlinkConfig_PR_setup : NR_SetupRelease_DMRS_DownlinkConfig_PR_release;
  sr->choice.setup = d;
  if (c->has_type) *ty = c->type, d->dmrs_Type = ty;
  if (c->has_addpos) *ad = c->addpos, d->dmrs_AdditionalPosition = ad;
  if (c->has_maxlen) *ln = c->maxlen, d->maxLength = ln;
  if (c->has_scr0) *s0 = c->scr0, d->scramblingID0 = s0;
  if (c->has_scr1) *s1 = c->scr1, d->scramblingID1 = s1;
}
static void tda_build(NR_PDSCH_TimeDomainResourceAllocationList_t *l, NR_PDSCH_TimeDomainResourceAllocation_t *t,
                      NR_PDSCH_TimeDomainResourceAllocation_t **pt, long *k0, const r5c_tda_t *c, int n)
{
  for (int i = 0; i < n; i++) {
    t[i].k0 = c[i].has_k0 ? (k0[i] = c[i].k0, &k0[i]) : NULL;
    t[i].mappingType = c[i].mapping;
    t[i].startSymbolAndLength = c[i].sliv;
    pt[i] = &t[i];
  }
  l->list.array = pt, l->list.count = n, l->list.size = n;
}

int r5c_dci_apply_cfg(const r5c_dlcfg_t *c)
{
  const int was_ok = g.ok;
  g.ok = 0;
  if (c->magic != R5C_DLCFG_MAGIC || c->ver != R5C_DLCFG_VER || c->size != sizeof(*c) || c->csum != r5c_dlcfg_csum(c))
    return -1;
  /* v1 scope (r5c_dlcfg_a53.h R5C_CFG_*): refuse what OAI's copied code would need and the R5 does not carry */
  int why = 0;
  if (!c->has_dl_bwp) why |= 1;
  if (!c->has_pdsch) why |= 2;
  if (c->dmrsA.has_ptrs || c->dmrsB.has_ptrs) why |= 16;
  if (c->fb_disabled) why |= 32;
  if (c->has_maxcw && c->maxcw == NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2) why |= 64;
  if (c->has_pdsch && c->ra_type == NR_PDSCH_Config__resourceAllocation_dynamicSwitch) why |= 128;
  if (c->ntn_koffset) why |= 256;
  if (c->n_csi_rm == 255 || c->csi_over) why |= 512;
  if (!c->has_pucch) why |= 1024;
  if (c->numb_slots_frame > R5C_SLOTS || !c->numb_slots_frame) why |= 2048;
  if (why)
    return why;
  /* a new generation keeps the HARQ mirror (OAI's HARQ state survives a configuration change; OAI's own flushes come as
    HARQ epochs, r5c_dci_flush_harq); flushed only at the first configuration or a new C-RNTI */
  static NR_UE_DL_HARQ_STATUS_t keep[NR_MAX_HARQ_PROCESSES][2];
  const int keep_harq = g.ever && g.c.crnti == c->crnti;
  if (keep_harq)
    memcpy(keep, g.mac.dl_harq_info, sizeof(keep));
  /* the same MAC configuration as the generation before (every byte but gen / csum / the width rows equal, the same
    mac_applies count) -> OAI refills each slot's 1_1 row with the same nr_dci_size result: the rows the R5 knew
    stay known */
  static uint8_t keep_nbr[R5C_SLOTS][R5C_NB_N];
  static uint8_t keep_ok[R5C_SLOTS];
  int keep_r = 0;
  if (was_ok) {
    r5c_dlcfg_t a = g.c, b = *c;
    a.gen = b.gen = 0, a.csum = b.csum = 0;
    memset(a.nb11, 0, sizeof(a.nb11)), memset(b.nb11, 0, sizeof(b.nb11));
    memset(a.nb11_valid, 0, sizeof(a.nb11_valid)), memset(b.nb11_valid, 0, sizeof(b.nb11_valid));
    keep_r = !memcmp(&a, &b, sizeof(a));
    if (keep_r)
      memcpy(keep_nbr, g.nbr, sizeof(keep_nbr)), memcpy(keep_ok, g.row_ok, sizeof(keep_ok));
  }
  memset(&g, 0, sizeof(g));
  g.ever = 1;
  g.c = *c;
  NR_UE_MAC_INST_t *m = &g.mac;
  m->ra.ra_rnti = c->ra_rnti, m->ra.MsgB_rnti = c->ra_msgb_rnti, m->ra.t_crnti = c->ra_t_crnti, m->ra.ra_state = (nrRA_UE_state_t)c->ra_state;
  m->crnti = c->crnti;
  m->physCellId = c->physCellId;
  m->dmrs_TypeA_Position = c->dmrs_TypeA_Position;
  m->frame_structure.numb_slots_frame = c->numb_slots_frame;
  m->rx2tx_capability = c->k1_floor; /* nr_ue_k1_floor = GET_DURATION_RX_TO_TX (rx2tx_capability + 0) - relief (weak: none) */
  m->uecap_maxMIMO_PDSCH_layers = c->uecap_maxmimo;
  m->sc_info.dl_bw_tbslbrm = c->dl_bw_tbslbrm;
  if (c->has_xoh) g.xoh = c->xoh, m->sc_info.xOverhead_PDSCH = &g.xoh;
  if (c->has_maxmimo) g.maxmimo = c->maxmimo, m->sc_info.maxMIMO_Layers_PDSCH = &g.maxmimo;
  m->current_DL_BWP = &g.dl;
  m->current_UL_BWP = &g.ul;
  g.dl.scs = c->scs;
  if (c->has_cp) g.cp = 1, g.dl.cyclicprefix = &g.cp;
  g.dl.BWPSize = c->BWPSize, g.dl.BWPStart = c->BWPStart;
  if (c->has_tda_common) {
    tda_build(&g.tda_common, g.tcom, g.pcom, g.k0com, c->tda_common, c->n_tda_common);
    g.dl.tdaList_Common = &g.tda_common;
  }
  g.dl.pdsch_Config = &g.pdsch;
  NR_PDSCH_Config_t *p = &g.pdsch;
  p->resourceAllocation = c->ra_type;
  p->rbg_Size = c->rbg_size;
  if (c->has_vrb_il) g.vrb = c->vrb_il, p->vrb_ToPRB_Interleaver = &g.vrb;
  if (c->has_data_scr) g.data_scr = c->data_scr, p->dataScramblingIdentityPDSCH = &g.data_scr;
  if (c->has_maxcw) g.maxcw = c->maxcw, p->maxNrofCodeWordsScheduledByDCI = &g.maxcw;
  if (c->has_mcs_table) g.mcs_table = c->mcs_table, p->mcs_Table = &g.mcs_table;
  if (c->dmrsA.present) {
    dmrs_build(&g.srA, &g.dA, &c->dmrsA, &g.dA_type, &g.dA_add, &g.dA_len, &g.dA_s0, &g.dA_s1);
    p->dmrs_DownlinkForPDSCH_MappingTypeA = &g.srA;
  }
  if (c->dmrsB.present) {
    dmrs_build(&g.srB, &g.dB, &c->dmrsB, &g.dB_type, &g.dB_add, &g.dB_len, &g.dB_s0, &g.dB_s1);
    p->dmrs_DownlinkForPDSCH_MappingTypeB = &g.srB;
  }
  if (c->has_tda_ded) {
    tda_build(&g.tda_ded, g.tded, g.pded, g.k0ded, c->tda_ded, c->n_tda_ded);
    g.tda_sr.present = 2 /* setup */, g.tda_sr.choice.setup = &g.tda_ded;
    p->pdsch_TimeDomainAllocationList = &g.tda_sr;
  }
  /* PUCCH: only the counts / K1 values dl_11 reads */
  for (int i = 0; i < c->pucch_nsets; i++) {
    g.rs[i].resourceList.list.count = c->pucch_set_n[i];
    g.prs[i] = &g.rs[i];
  }
  g.rsl.list.array = g.prs, g.rsl.list.count = c->pucch_nsets;
  for (int i = 0; i < c->n_k1; i++)
    g.k1v[i] = c->k1[i], g.pk1[i] = &g.k1v[i];
  g.k1l.list.array = g.pk1, g.k1l.list.count = c->n_k1;
  g.pucch.resourceSetToAddModList = (void *)&g.rsl;
  g.pucch.dl_DataToUL_ACK = (void *)&g.k1l;
  g.ul.pucch_Config = &g.pucch;
  m->dl_config_request = g.dlreq;
  /* the CSI-RS resources (OAI's configure_ratematching_csi + csi_period_offset + configure_csi_resource_mapping run on
    them) */
  if (c->has_csi_map) {
    if (c->has_meas_nzp) {
      for (int i = 0; i < c->n_nzp; i++) {
        csi_res_build(&g.nzp[i].resourceMapping, &g.nzp[i].periodicityAndOffset, &g.po_n[i], &g.sym2_n[i], g.fb_n[i], &c->nzp[i]);
        g.pnzp[i] = &g.nzp[i];
      }
      g.nzpl.list.array = g.pnzp, g.nzpl.list.count = g.nzpl.list.size = c->n_nzp;
      g.meas.nzp_CSI_RS_ResourceToAddModList = (void *)&g.nzpl;
      m->sc_info.csi_MeasConfig = &g.meas;
    }
    if (c->has_zp_list) {
      for (int i = 0; i < c->n_zp; i++) {
        csi_res_build(&g.zp[i].resourceMapping, &g.zp[i].periodicityAndOffset, &g.po_z[i], &g.sym2_z[i], g.fb_z[i], &c->zp[i]);
        g.zp[i].zp_CSI_RS_ResourceId = c->zp[i].id;
        g.pzp[i] = &g.zp[i];
      }
      g.zpl.list.array = g.pzp, g.zpl.list.count = g.zpl.list.size = c->n_zp;
      p->zp_CSI_RS_ResourceToAddModList = (void *)&g.zpl;
    }
    if (c->has_zp_set) {
      g.zps.present = 2 /* setup */;
      if (c->zp_set_setup) {
        for (int i = 0; i < c->n_zp_set; i++)
          g.zpid[i] = c->zp_set_id[i], g.pzpid[i] = &g.zpid[i];
        g.zpset.zp_CSI_RS_ResourceIdList.list.array = g.pzpid;
        g.zpset.zp_CSI_RS_ResourceIdList.list.count = g.zpset.zp_CSI_RS_ResourceIdList.list.size = c->n_zp_set;
        g.zps.choice.setup = &g.zpset;
      }
      p->p_ZP_CSI_RS_ResourceSet = &g.zps;
    }
  }
  /* the DCI 1_1 width rows: the snapshot's own (row_ok 1); a row OAI had cleared at the snapshot (NR_IF_Module.c:302,
    memset after every DL DCI; refilled by nr_dci_size before that slot's next decode,
    nr_ue_dci_configuration.c:209) takes
    (a) the row the R5 knew for that slot when the MAC configuration is unchanged (row_ok 3), else (b) the one row every known
    slot has when the A53 says the widths are slot-independent (nb11_uni: every USS 1_1 CORESET has the same
    tci-PresentInDCI; row_ok 2); else it stays empty (DCIs there refused, R5C_RF_NBITS) */
  for (int sl = 0; sl < R5C_SLOTS; sl++) {
    g.row_ok[sl] = 0;
    if (c->nb11_valid[sl])
      memcpy(g.nbr[sl], c->nb11[sl], R5C_NB_N), g.row_ok[sl] = 1;
    else if (keep_r && keep_ok[sl])
      memcpy(g.nbr[sl], keep_nbr[sl], R5C_NB_N), g.row_ok[sl] = 3;
  }
  int uni = -1, uni_ok = 1;
  for (int sl = 0; sl < R5C_SLOTS; sl++) {
    if (!g.row_ok[sl])
      continue;
    if (uni < 0)
      uni = sl;
    else if (memcmp(g.nbr[sl], g.nbr[uni], R5C_NB_N))
      uni_ok = 0;
  }
  for (int sl = 0; sl < R5C_SLOTS; sl++)
    if (!g.row_ok[sl] && uni >= 0 && uni_ok && c->nb11_uni)
      memcpy(g.nbr[sl], g.nbr[uni], R5C_NB_N), g.row_ok[sl] = 2;
  for (int sl = 0; sl < R5C_SLOTS; sl++) {
    dci_pdu_rel15_t *d = &g.dci[sl];
    const uint8_t *n = g.nbr[sl];
    d->carrier_indicator.nbits = n[R5C_NB_CARRIER];
    d->bwp_indicator.nbits = n[R5C_NB_BWP];
    d->frequency_domain_assignment.nbits = n[R5C_NB_FDRA];
    d->time_domain_assignment.nbits = n[R5C_NB_TDRA];
    d->vrb_to_prb_mapping.nbits = n[R5C_NB_VRB];
    d->prb_bundling_size_indicator.nbits = n[R5C_NB_PRBB];
    d->rate_matching_indicator.nbits = n[R5C_NB_RMI];
    d->zp_csi_rs_trigger.nbits = n[R5C_NB_ZP];
    d->mcs2.nbits = n[R5C_NB_MCS2];
    d->ndi2.nbits = n[R5C_NB_NDI2];
    d->rv2.nbits = n[R5C_NB_RV2];
    d->harq_pid.nbits = n[R5C_NB_HARQ];
    d->dai[0].nbits = n[R5C_NB_DAI0];
    d->pdsch_to_harq_feedback_timing_indicator.nbits = n[R5C_NB_K1];
    d->antenna_ports.nbits = n[R5C_NB_ANT];
    d->transmission_configuration_indication.nbits = n[R5C_NB_TCI];
    d->srs_request.nbits = n[R5C_NB_SRS];
    d->cbgti.nbits = n[R5C_NB_CBGTI];
    d->cbgfi.nbits = n[R5C_NB_CBGFI];
    d->dmrs_sequence_initialization.nbits = n[R5C_NB_DMRSI];
    d->reserved.nbits = n[R5C_NB_RESERVED];
  }
  g.ant_rows = ant_rows1(&c->dmrsA);
  if (c->dmrsB.present && ant_rows1(&c->dmrsB) < g.ant_rows)
    g.ant_rows = ant_rows1(&c->dmrsB);
  if (keep_harq)
    memcpy(g.mac.dl_harq_info, keep, sizeof(keep));
  else
    r5c_dci_flush_harq();
  g.ok = 1;
  return 0;
}

/* nr_ue_process_dci_indication_pdu + nr_extract_dci_info (NFAPI_NR_FORMAT_0_1_AND_1_1, C-RNTI) + nr_ue_process_dci (1_1): the
   dispatch lines of OAI around the copied functions (the only OAI control flow written here; nr_ue_procedures.c:4192-4262) */
int r5c_dci_dl(const r5c_dci_in_t *in, int frame, int slot, r5c_pdu_t *out, r5c_dci_res_t *res)
{
  memset(res, 0, sizeof(*res));
  res->nr_format = -1;
  if (!g.ok)
    return res->rc = R5C_DCI_NO_CFG;
  if (slot < 0 || slot >= g.c.numb_slots_frame)
    return res->rc = R5C_DCI_REFUSE, res->refuse = R5C_RF_SIZE, res->rc;
  /* a CSI-RS rate-matching slot (OAI adds csiRsForRateMatching there, v1 does not) is still decided by OAI's code - the
    HARQ mirror stays OAI's and the PDU is available - and then refused (R5C_RF_CSI_SLOT, out = the PDU without the
    list) */
  int csi_slot = 0;
  for (int i = 0; i < g.c.n_csi_rm && !g.c.has_csi_map; i++) /* only a map-less (ver-1) configuration refuses */
    if ((frame * g.c.numb_slots_frame + slot - g.c.csi_rm_offset[i]) % g.c.csi_rm_period[i] == 0)
      csi_slot = 1;
  if (in->dci_format != NFAPI_NR_FORMAT_0_1_AND_1_1)
    return res->rc = R5C_DCI_NOT_MINE;
  if (!g.row_ok[slot])
    return res->rc = R5C_DCI_REFUSE, res->refuse = R5C_RF_NBITS, res->rc;
  res->row_uni = g.row_ok[slot] > 1 ? g.row_ok[slot] : 0; /* 2 uniform, 3 kept (0: the snapshot's own row) */
  static fapi_nr_dci_indication_pdu_t dind;
  memset(&dind, 0, sizeof(dind));
  dind.rnti = in->rnti, dind.dci_format = (nfapi_nr_dci_formats_e)in->dci_format, dind.coreset_type = in->coreset_type;
  dind.ss_type = in->ss_type, dind.n_CCE = in->n_CCE, dind.N_CCE = in->N_CCE, dind.cset_start = in->cset_start;
  dind.payloadSize = in->payloadSize;
  memcpy(dind.payloadBits, in->payload, sizeof(dind.payloadBits));
  NR_UE_MAC_INST_t *mac = &g.mac;
  memset(out, 0, sizeof(*out));
  g_out = out;
  g_log_w = g_log_e = 0;
  fapi_nr_dl_config_request_t *dl_config = &g.dlreq[slot];
  dl_config->number_pdus = 0;
  memset(&dl_config->dl_config_list[0], 0, sizeof(dl_config->dl_config_list[0]));
  /* number_pdus 0 = OAI's state when a DCI is processed (the PHY's nr_ue_scheduled_response_dl consumed the slot's
    dl_config at the slot start and set number_pdus = 0, fapi_nr_ue_l1.c:222), so configure_ratematching_csi's
    third branch (copies of this slot's CSI-RS PDUs) finds nothing, as on the board. The CSI-RS entries are
    poisoned (0xA5) to see which members OAI's code writes: the others stay stale in OAI's PDU (csi_unset) */
  memset(dl_config->dl_config_list[0].dlsch_config_pdu.dlsch_config_rel15.csiRsForRateMatching, 0xA5,
         sizeof(dl_config->dl_config_list[0].dlsch_config_pdu.dlsch_config_rel15.csiRsForRateMatching));
  int rc;
  g_in_oai = 1;
  if (setjmp(g_jb)) {
    g_in_oai = 0, g_out = NULL;
    res->assert_line = g_assert_line, res->log_w = g_log_w, res->log_e = g_log_e;
    return res->rc = R5C_DCI_ASSERT;
  }
  {
    /* nr_extract_dci_info, case NFAPI_NR_FORMAT_0_1_AND_1_1 */
    const uint8_t *dci_pdu = dind.payloadBits;
    int pos = dind.payloadSize;
    const int rnti_type = get_rnti_type(mac, dind.rnti);
    if (rnti_type != TYPE_C_RNTI_) {
      g_in_oai = 0, g_out = NULL;
      return res->rc = R5C_DCI_NOT_MINE;
    }
    int format_indicator = 0;
    EXTRACT_DCI_ITEM(format_indicator, 1);
    if (format_indicator != 1) {
      g_in_oai = 0, g_out = NULL;
      res->nr_format = NR_UL_DCI_FORMAT_0_1;
      return res->rc = R5C_DCI_NOT_MINE;
    }
    dci_pdu_rel15_t *def = &g.dci[slot];
    def->format_indicator = format_indicator;
    extract_11_c_rnti(def, dci_pdu, pos);
    res->nr_format = NR_DL_DCI_FORMAT_1_1;
    /* fields OAI uses as unchecked array indices (undefined behaviour in OAI; a gNB never sends them): not served by the R5 -
       the HARQ pid (dl_harq_info[16][2]), the K1 indicator (dl_DataToUL_ACK list), the antenna-port value (the DMRS port
       tables of mac_tables.c: the smaller of the type A / B configs' one-codeword tables) */
    int ub = 0;
    if (def->harq_pid.val >= NR_MAX_HARQ_PROCESSES)
      ub = R5C_RF_PID;
    else if ((int)def->pdsch_to_harq_feedback_timing_indicator.val >= g.c.n_k1)
      ub = R5C_RF_K1IDX;
    else if ((int)def->antenna_ports.val >= g.ant_rows)
      ub = R5C_RF_ANT;
    if (ub) {
      g_in_oai = 0, g_out = NULL;
      return res->rc = R5C_DCI_REFUSE, res->refuse = ub, res->rc;
    }
    rc = nr_ue_process_dci_dl_11(mac, frame, slot, def, &dind);
  }
  g_in_oai = 0, g_out = NULL;
  res->log_w = g_log_w, res->log_e = g_log_e;
  if (rc < 0)
    return res->rc = R5C_DCI_OAI_DROP;
  const fapi_nr_dl_config_dlsch_pdu_rel15_t *p = &dl_config->dl_config_list[0].dlsch_config_pdu.dlsch_config_rel15;
#define CPY(f) out->f = p->f;
  R5C_PDU_FIELDS(CPY)
#undef CPY
  for (int c = 0; c < 2; c++) {
#define CPYC(f) out->cw[c].f = p->cw_info[c].f;
    R5C_CW_FIELDS(CPYC)
#undef CPYC
  }
  memcpy(out->rb_bitmap, p->rb_bitmap, sizeof(out->rb_bitmap));
  for (int i = 0; i < (int)p->numCsiRsForRateMatching && i < R5C_CSI_MAX; i++) { /* the CSI-RS list, poison = not written */
    const fapi_nr_dl_config_csirs_pdu_rel15_t *e = &p->csiRsForRateMatching[i];
    uint32_t un = 0;
    int k = 0;
#define CSIF(f) { const int u = sizeof(e->f) == 1 ? e->f == 0xA5 : sizeof(e->f) == 2 ? e->f == 0xA5A5 : e->f == 0xA5A5A5A5u; \
                  out->csi[i].f = u ? 0 : e->f; un |= (uint32_t)u << k; k++; }
    R5C_CSI_FIELDS(CSIF)
#undef CSIF
    out->csi_unset[i] = un;
  }
  if (csi_slot)
    return res->rc = R5C_DCI_REFUSE, res->refuse = R5C_RF_CSI_SLOT, res->rc;
  return res->rc = R5C_DCI_OK;
}

const char *const r5c_dci_const_names[] = {
    "NR_SetupRelease_DMRS_DownlinkConfig_PR_setup", "NR_PDSCH_Config__resourceAllocation_resourceAllocationType0",
    "NR_PDSCH_Config__resourceAllocation_resourceAllocationType1", "NR_PDSCH_Config__resourceAllocation_dynamicSwitch",
    "NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2", "NR_PDSCH_Config__mcs_Table_qam256", "NR_PDSCH_Config__mcs_Table_qam64LowSE",
    "NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos0", "NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos1",
    "NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos3", "NR_ServingCellConfigCommon__dmrs_TypeA_Position_pos2",
    "NR_ServingCellConfigCommon__dmrs_TypeA_Position_pos3", "NR_SearchSpace__searchSpaceType_PR_common",
    "NR_SearchSpace__searchSpaceType_PR_ue_Specific", "NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG", "NFAPI_NR_FORMAT_0_1_AND_1_1",
    "TYPE_C_RNTI_", "NR_DL_DCI_FORMAT_1_1", "nrRA_WAIT_RAR", "nrRA_WAIT_CONTENTION_RESOLUTION", "typeB", "NR_MAX_NUM_BWP",
    "NR_MAX_HARQ_ROUNDS_FOR_STATS", "sizeof(frame_t)",
    "NR_CSI_ResourcePeriodicityAndOffset_PR_slots4", "NR_CSI_ResourcePeriodicityAndOffset_PR_slots80",
    "NR_CSI_ResourcePeriodicityAndOffset_PR_slots640", "NR_CSI_ReportPeriodicityAndOffset_PR_slots40",
    "NR_CSI_ReportPeriodicityAndOffset_PR_slots320", "NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row1",
    "NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row2", "NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row4",
    "NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_other", "NR_CSI_RS_ResourceMapping__nrofPorts_p1",
    "NR_CSI_RS_ResourceMapping__nrofPorts_p2", "NR_CSI_RS_ResourceMapping__nrofPorts_p8", "NR_CSI_RS_ResourceMapping__nrofPorts_p32",
    "NR_CSI_RS_ResourceMapping__cdm_Type_fd_CDM2", "NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2",
    "NR_CSI_RS_ResourceMapping__cdm_Type_cdm8_FD2_TD4", "NR_CSI_RS_ResourceMapping__density_PR_dot5",
    "NR_CSI_RS_ResourceMapping__density_PR_one", "NR_CSI_RS_ResourceMapping__density_PR_three",
    "NR_CSI_RS_ResourceMapping__density__dot5_evenPRBs", "NFAPI_MAX_NUM_CSI_RATEMATCH", "FAPI_NR_DL_CONFIG_TYPE_CSI_RS",
    "sizeof(fapi_nr_dl_config_csirs_pdu_rel15_t)", NULL};
int r5c_dci_consts(long *v, int n)
{
  const long a[] = {NR_SetupRelease_DMRS_DownlinkConfig_PR_setup, NR_PDSCH_Config__resourceAllocation_resourceAllocationType0,
                    NR_PDSCH_Config__resourceAllocation_resourceAllocationType1, NR_PDSCH_Config__resourceAllocation_dynamicSwitch,
                    NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2, NR_PDSCH_Config__mcs_Table_qam256,
                    NR_PDSCH_Config__mcs_Table_qam64LowSE, NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos0,
                    NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos1, NR_DMRS_DownlinkConfig__dmrs_AdditionalPosition_pos3,
                    NR_ServingCellConfigCommon__dmrs_TypeA_Position_pos2, NR_ServingCellConfigCommon__dmrs_TypeA_Position_pos3,
                    NR_SearchSpace__searchSpaceType_PR_common, NR_SearchSpace__searchSpaceType_PR_ue_Specific,
                    NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG, NFAPI_NR_FORMAT_0_1_AND_1_1, TYPE_C_RNTI_, NR_DL_DCI_FORMAT_1_1,
                    nrRA_WAIT_RAR, nrRA_WAIT_CONTENTION_RESOLUTION, typeB, NR_MAX_NUM_BWP, NR_MAX_HARQ_ROUNDS_FOR_STATS,
                    sizeof(frame_t),
                    NR_CSI_ResourcePeriodicityAndOffset_PR_slots4, NR_CSI_ResourcePeriodicityAndOffset_PR_slots80,
                    NR_CSI_ResourcePeriodicityAndOffset_PR_slots640, NR_CSI_ReportPeriodicityAndOffset_PR_slots40,
                    NR_CSI_ReportPeriodicityAndOffset_PR_slots320, NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row1,
                    NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row2, NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row4,
                    NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_other, NR_CSI_RS_ResourceMapping__nrofPorts_p1,
                    NR_CSI_RS_ResourceMapping__nrofPorts_p2, NR_CSI_RS_ResourceMapping__nrofPorts_p8, NR_CSI_RS_ResourceMapping__nrofPorts_p32,
                    NR_CSI_RS_ResourceMapping__cdm_Type_fd_CDM2, NR_CSI_RS_ResourceMapping__cdm_Type_cdm4_FD2_TD2,
                    NR_CSI_RS_ResourceMapping__cdm_Type_cdm8_FD2_TD4, NR_CSI_RS_ResourceMapping__density_PR_dot5,
                    NR_CSI_RS_ResourceMapping__density_PR_one, NR_CSI_RS_ResourceMapping__density_PR_three,
                    NR_CSI_RS_ResourceMapping__density__dot5_evenPRBs, NFAPI_MAX_NUM_CSI_RATEMATCH, FAPI_NR_DL_CONFIG_TYPE_CSI_RS,
                    sizeof(fapi_nr_dl_config_csirs_pdu_rel15_t)};
  const int k = (int)(sizeof(a) / sizeof(a[0]));
  for (int i = 0; i < k && i < n; i++)
    v[i] = a[i];
  return k;
}
/* the fabric's DCI record group (DCI_REC: n x 16 words + the 8-word slot record, as ring A / ring R carry it) -> the
  DCIs as the MAC receives them, by the glue core's own parser (ue_fab_parse_dci, verbatim); returns the DCI count
  or < 0 (the parser's code: -1 too many, -2 no slot record, -3 count mismatch) */
int r5c_dci_from_record(const uint32_t *w, int n, r5c_dci_in_t *out, int cap, int *sfn, int *slot, uint32_t *job_id, int *flags)
{
  static ue_fab_dci_slot_t d;
  const int rc = ue_fab_parse_dci(w, n, &d);
  if (rc)
    return rc < 0 ? rc : -9;
  *sfn = d.sfn, *slot = d.slot, *job_id = d.job_id, *flags = d.flags;
  int k = 0;
  for (; k < d.ind.number_of_dcis && k < cap; k++) {
    const fapi_nr_dci_indication_pdu_t *p = &d.ind.dci_list[k];
    r5c_dci_in_t *o = &out[k];
    memset(o, 0, sizeof(*o));
    o->rnti = p->rnti, o->dci_format = (uint8_t)p->dci_format, o->coreset_type = p->coreset_type, o->ss_type = (int16_t)p->ss_type;
    o->n_CCE = p->n_CCE, o->N_CCE = p->N_CCE, o->cset_start = p->cset_start, o->payloadSize = p->payloadSize;
    memcpy(o->payload, p->payloadBits, sizeof(o->payload));
  }
  return k;
}

/* the HARQ mirror of (pid, cw) */
void r5c_dci_harq(int pid, int cw, uint32_t *R, uint32_t *TBS, int *last_ndi, int *round)
{
  const NR_UE_DL_HARQ_STATUS_t *h = &g.mac.dl_harq_info[pid & 15][cw & 1];
  *R = h->R, *TBS = h->TBS, *last_ndi = h->last_ndi, *round = h->round;
}
