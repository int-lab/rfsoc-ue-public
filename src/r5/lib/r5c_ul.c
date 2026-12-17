/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_ul.c: Uplink DCI -> PUSCH parameters and job, built from OAI's own code.
 */
#include <math.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "r5c_ul.h"

/* ---- names (no clash with OAI's objects / the glue's u7_jobc.o / r5c_dci.c in one image) */
#define NRRIV2BW r5u_NRRIV2BW
#define NRRIV2PRBOFFSET r5u_NRRIV2PRBOFFSET
#define SLIV2SL r5u_SLIV2SL
#define nr_get_G r5u_nr_get_G
#define nr_get_Qm_dl r5u_nr_get_Qm_dl
#define nr_get_Qm_ul r5u_nr_get_Qm_ul
#define nr_get_code_rate_ul r5u_nr_get_code_rate_ul
#define get_BG r5u_get_BG
#define nr_compute_tbs r5u_nr_compute_tbs
#define nr_compute_tbslbrm r5u_nr_compute_tbslbrm
#define table_6_1_2_1_1_2 r5u_t6121112
#define table_6_1_2_1_1_3 r5u_t6121113
#define get_j_for_k2 r5u_get_j_for_k2
#define get_delta_for_k2 r5u_get_delta_for_k2
#define get_ul_tdalist r5u_get_ul_tdalist
#define get_ul_tda_info r5u_get_ul_tda_info
#define get_rb_bwp_dci r5u_get_rb_bwp_dci
#define getRBGSize r5u_getRBGSize
#define get_pusch_dmrs_pos r5u_get_pusch_dmrs_pos
#define get_l_prime r5u_get_l_prime
#define get_transformPrecoding r5u_get_transformPrecoding
#define get_pusch_mcs_table r5u_get_pusch_mcs_table
#define decode_dci_antenna_ports_val r5u_decode_dci_antenna_ports_val
#define set_precoding_information_parameters r5u_set_precoding_information_parameters
#define ul_ports_config r5u_ul_ports_config
#define get_rnti_type r5u_get_rnti_type
#define nr_ue_process_dci_freq_dom_resource_assignment r5u_nr_ue_process_dci_freq_dom_resource_assignment
#define nr_config_pusch_pdu r5u_nr_config_pusch_pdu
#define nr_ue_pusch_scheduler r5u_nr_ue_pusch_scheduler
#define u7c_desc r5u_u7c_desc
#define u7c_hdr r5u_u7c_hdr
#define u7c_burst_tdd r5u_u7c_burst_tdd
#define u7c_pusch r5u_u7c_pusch

/* ---- LOG / AssertFatal */
static jmp_buf g_jb;
static int g_in_oai;
static uint32_t g_log_w, g_log_e;
static int g_assert_line;
static int g_refuse_jmp; /* a shim's refusal (CSI request): longjmp value 2 */
static void r5u_assert(int line)
{
  g_assert_line = line;
  if (g_in_oai)
    longjmp(g_jb, 1);
  for (;;) {
  }
}
static int g_log_e_line;
#define LOG_E(c, ...) (g_log_e++, g_log_e_line = __LINE__)
#define LOG_W(c, ...) (g_log_w++)
#define LOG_I(c, ...) do { } while (0)
#define LOG_A(c, ...) do { } while (0)
#define LOG_D(c, ...) do { } while (0)
#define AssertFatal(cond, ...) do { if (!(cond)) r5u_assert(__LINE__); } while (0)
#define rnti_types(x) ""
#define T(...) do { } while (0)

/* ---- reduced ASN.1 types (members as OAI's generated headers; values checked by the host test) */
#define A_SEQUENCE_OF(T) struct { T **array; int count; int size; }
typedef struct NR_PUSCH_TimeDomainResourceAllocation {
  long *k2;
  long mappingType;
  long startSymbolAndLength;
} NR_PUSCH_TimeDomainResourceAllocation_t;
typedef struct NR_PUSCH_TimeDomainResourceAllocationList {
  A_SEQUENCE_OF(NR_PUSCH_TimeDomainResourceAllocation_t) list;
} NR_PUSCH_TimeDomainResourceAllocationList_t;
typedef struct { int present; union { void *release; NR_PUSCH_TimeDomainResourceAllocationList_t *setup; } choice; } NR_SetupRelease_PUSCH_TimeDomainResourceAllocationList_t;
typedef struct NR_PTRS_UplinkConfig { long dummy; } NR_PTRS_UplinkConfig_t;
typedef struct { int present; union { void *release; NR_PTRS_UplinkConfig_t *setup; } choice; } NR_SetupRelease_PTRS_UplinkConfig_t;
typedef struct NR_DMRS_UplinkConfig {
  long *dmrs_Type;
  long *dmrs_AdditionalPosition;
  NR_SetupRelease_PTRS_UplinkConfig_t *phaseTrackingRS;
  long *maxLength;
  struct { long *scramblingID0; long *scramblingID1; } *transformPrecodingDisabled;
  struct { long *nPUSCH_Identity; long *sequenceGroupHopping; long *sequenceHopping; } *transformPrecodingEnabled;
} NR_DMRS_UplinkConfig_t;
typedef struct { int present; union { void *release; NR_DMRS_UplinkConfig_t *setup; } choice; } NR_SetupRelease_DMRS_UplinkConfig_t;
typedef struct NR_BetaOffsets {
  long *betaOffsetACK_Index1, *betaOffsetACK_Index2, *betaOffsetACK_Index3;
  long *betaOffsetCSI_Part1_Index1, *betaOffsetCSI_Part1_Index2, *betaOffsetCSI_Part2_Index1, *betaOffsetCSI_Part2_Index2;
} NR_BetaOffsets_t;
enum { NR_UCI_OnPUSCH__betaOffsets_PR_NOTHING, NR_UCI_OnPUSCH__betaOffsets_PR_dynamic, NR_UCI_OnPUSCH__betaOffsets_PR_semiStatic };
typedef struct NR_UCI_OnPUSCH {
  struct { int present; union { void *dynamic; NR_BetaOffsets_t *semiStatic; } choice; } *betaOffsets;
  long scaling;
} NR_UCI_OnPUSCH_t;
typedef struct { int present; union { void *release; NR_UCI_OnPUSCH_t *setup; } choice; } NR_SetupRelease_UCI_OnPUSCH_t;
typedef struct NR_PUSCH_PowerControl { long *tpc_Accumulation; } NR_PUSCH_PowerControl_t;
typedef struct NR_PUSCH_Config {
  long *dataScramblingIdentityPUSCH;
  long *txConfig;
  NR_SetupRelease_DMRS_UplinkConfig_t *dmrs_UplinkForPUSCH_MappingTypeA;
  NR_SetupRelease_DMRS_UplinkConfig_t *dmrs_UplinkForPUSCH_MappingTypeB;
  NR_PUSCH_PowerControl_t *pusch_PowerControl;
  long *frequencyHopping;
  long resourceAllocation;
  NR_SetupRelease_PUSCH_TimeDomainResourceAllocationList_t *pusch_TimeDomainAllocationList;
  long *mcs_Table;
  long *mcs_TableTransformPrecoder;
  long *transformPrecoder;
  long *codebookSubset;
  long *maxRank;
  NR_SetupRelease_UCI_OnPUSCH_t *uci_OnPUSCH;
} NR_PUSCH_Config_t;
/* ASN.1 enum values (NR_PUSCH-Config.h / NR_DMRS-UplinkConfig.h / NR_MIB.h / NR_SearchSpace.h; checked by the host test) */
enum { NR_PUSCH_Config__txConfig_codebook = 0, NR_PUSCH_Config__txConfig_nonCodebook = 1 };
enum { NR_PUSCH_Config__resourceAllocation_resourceAllocationType0 = 0, NR_PUSCH_Config__resourceAllocation_resourceAllocationType1 = 1,
       NR_PUSCH_Config__resourceAllocation_dynamicSwitch = 2 };
enum { NR_PUSCH_Config__mcs_Table_qam256 = 0, NR_PUSCH_Config__mcs_Table_qam64LowSE = 1 };
enum { NR_PUSCH_Config__transformPrecoder_enabled = 0, NR_PUSCH_Config__transformPrecoder_disabled = 1 };
enum { NR_PUSCH_Config__codebookSubset_fullyAndPartialAndNonCoherent = 0, NR_PUSCH_Config__codebookSubset_partialAndNonCoherent = 1,
       NR_PUSCH_Config__codebookSubset_nonCoherent = 2 };
enum { NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos0 = 0, NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos1 = 1,
       NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos3 = 2 };
enum { NR_PUSCH_TimeDomainResourceAllocation__mappingType_typeA = 0, NR_PUSCH_TimeDomainResourceAllocation__mappingType_typeB = 1 };
enum { NR_MIB__dmrs_TypeA_Position_pos2 = 0, NR_MIB__dmrs_TypeA_Position_pos3 = 1 };
enum { NR_SearchSpace__searchSpaceType_PR_NOTHING = 0, NR_SearchSpace__searchSpaceType_PR_common = 1,
       NR_SearchSpace__searchSpaceType_PR_ue_Specific = 2 };
typedef struct NR_SRS_Config NR_SRS_Config_t; /* opaque: get_pusch_nb_antenna_ports is the A53's table (nant_sri) */
typedef struct { long *transformPrecoder; } NR_ConfiguredGrantConfig_t;
typedef struct { long *msg3_transformPrecoder; } NR_RACH_ConfigCommon_t;
typedef struct NR_MsgA_PUSCH_Resource_r16 {
  long *startSymbolAndLengthMsgA_PO_r16;
  long msgA_PUSCH_TimeDomainOffset_r16;
  long nrofPRBs_PerMsgA_PO_r16;
  long *msgA_IntraSlotFrequencyHopping_r16;
  long frequencyStartMsgA_PUSCH_r16;
  long msgA_MCS_r16;
} NR_MsgA_PUSCH_Resource_r16_t;
typedef struct {
  struct { NR_MsgA_PUSCH_Resource_r16_t *msgA_PUSCH_ResourceGroupA_r16; long *msgA_TransformPrecoder_r16; } *msgA_PUSCH_Config_r16;
} NR_MsgA_ConfigCommon_r16_t;
typedef uint32_t frame_t;
typedef uint16_t rnti_t; /* common/platform_types.h */
/* the DL part of the shared FDRA function (never called with a DL PDU here) */
typedef struct NR_PDSCH_Config { long resourceAllocation; long rbg_Size; } NR_PDSCH_Config_t;
enum { NR_PDSCH_Config__resourceAllocation_resourceAllocationType0 = 0, NR_PDSCH_Config__resourceAllocation_resourceAllocationType1 = 1,
       NR_PDSCH_Config__resourceAllocation_dynamicSwitch = 2 };
typedef int slot_t;
typedef struct { int dummy; } pthread_mutex_t; /* fapi_nr_ul_config_request_pdu_t's lock pointer type (never used here) */
typedef struct { double X, Y, Z; } position_t;

/* ---- OAI's / the glue's macros, enums, typedefs (verbatim) */
#include "../oai/oai_ul_types.inc"

/* ---- reduced MAC types (OAI's member names) */
typedef struct { int active; } NR_timer_t;
typedef struct NR_UE_UL_BWP {
  int scs;
  long *cyclicprefix;
  uint16_t BWPSize;
  uint16_t BWPStart;
  NR_PUSCH_TimeDomainResourceAllocationList_t *tdaList_Common;
  NR_PUSCH_Config_t *pusch_Config;
  NR_SRS_Config_t *srs_Config;
  NR_ConfiguredGrantConfig_t *configuredGrantConfig;
  NR_RACH_ConfigCommon_t *rach_ConfigCommon;
  NR_MsgA_ConfigCommon_r16_t *msgA_ConfigCommon_r16;
} NR_UE_UL_BWP_t;
typedef struct NR_UE_DL_BWP { uint16_t BWPSize; } NR_UE_DL_BWP_t;
typedef struct {
  uint16_t initial_ul_BWPSize, initial_ul_BWPStart, initial_dl_BWPSize;
  long *xOverhead_PUSCH;
  void *rateMatching_PUSCH;
  long *maxMIMO_Layers_PUSCH;
  int ul_bw_tbslbrm;
} NR_UE_ServingCell_Info_t;
typedef struct { uint16_t ra_rnti, MsgB_rnti, t_crnti; nrRA_UE_state_t ra_state; nr_ra_type_t ra_type; } RA_config_t;
#define NR_MAX_HARQ_ROUNDS_FOR_STATS 16
typedef struct {
  RA_config_t ra;
  uint16_t crnti;
  long physCellId;
  int dmrs_TypeA_Position;
  NR_UE_ServingCell_Info_t sc_info;
  NR_UE_DL_BWP_t *current_DL_BWP;
  NR_UE_UL_BWP_t *current_UL_BWP;
  struct { int num_rbs; } type0_PDCCH_CSS_config;
  uint32_t uecap_maxMIMO_PUSCH_layers_cb, uecap_maxMIMO_PUSCH_layers_nocb;
  long rx2tx_capability;
  struct { int numb_slots_frame; } frame_structure;
  struct { struct { fapi_nr_ntn_config_t ntn_config; } config_req; } phy_config;
  NR_UE_UL_HARQ_INFO_t ul_harq_info[NR_MAX_HARQ_PROCESSES];
  struct {
    NR_timer_t retxBSR_Timer;
    struct { bool is_configured, was_mac_reset; NR_timer_t periodicPHR_Timer; } phr_info;
  } scheduling_info;
  struct {
    uint32_t bad_dci;
    struct { uint64_t rounds[NR_MAX_HARQ_ROUNDS_FOR_STATS]; uint64_t total_bits, target_code_rate, total_symbols, rb_size, nr_of_symbols; } ul;
  } stats;
} NR_UE_MAC_INST_t;

/* ---- the R5's state */
static struct {
  int ok, ever;
  r5c_ul1cfg_t c;
  NR_UE_MAC_INST_t mac;
  NR_UE_UL_BWP_t ul;
  NR_UE_DL_BWP_t dl;
  NR_PUSCH_Config_t pusch;
  long cp, dsi, txc, fh, mcst, mcstp, tp, cbs, maxrank, xoh, maxmimo, tpcacc;
  NR_PUSCH_PowerControl_t pc;
  NR_SetupRelease_DMRS_UplinkConfig_t srA, srB;
  NR_DMRS_UplinkConfig_t dA, dB;
  struct { long *scramblingID0; long *scramblingID1; } tpdA, tpdB;
  struct { long *nPUSCH_Identity; long *sequenceGroupHopping; long *sequenceHopping; } tpeA, tpeB;
  long dA_v[8], dB_v[8];
  NR_SetupRelease_PTRS_UplinkConfig_t ptrs;
  NR_SetupRelease_PUSCH_TimeDomainResourceAllocationList_t tda_sr;
  NR_PUSCH_TimeDomainResourceAllocationList_t tda_ded, tda_common;
  NR_PUSCH_TimeDomainResourceAllocation_t tded[R5C_UL_TDA_MAX], tcom[R5C_UL_TDA_MAX];
  NR_PUSCH_TimeDomainResourceAllocation_t *pded[R5C_UL_TDA_MAX], *pcom[R5C_UL_TDA_MAX];
  long k2ded[R5C_UL_TDA_MAX], k2com[R5C_UL_TDA_MAX];
  NR_RACH_ConfigCommon_t rach;
  long msg3tp;
  int rm_dummy;
  dci_pdu_rel15_t dci[R5C_UL_SLOTS]; /* def_dci_pdu_rel15[slot][NR_UL_DCI_FORMAT_0_1] (widths; values as OAI: kept between DCIs) */
  dci_pdu_rel15_t dci00[R5C_UL_SLOTS]; /* def_dci_pdu_rel15[slot][NR_UL_DCI_FORMAT_0_0] (widths set per DCI, r5u_dci_size_00) */
  fapi_nr_ul_config_request_pdu_t pdu;  /* the one ul_config entry nr_ue_process_dci_ul_01 adds */
  int nbpdus;
  r5c_pusch_t *out;
} g;

/* ---- the MAC side effects nr_ue_process_dci_ul_01 / nr_config_pusch_pdu call (shims; the PDU is OAI's) */
static inline int ue_fab_m(void) { return 0; }
static int (*const ue_fab_fp_k2ok)(int, int, long) = 0; /* F-PUSCH off: OAI's "K2 < rx2tx -> skipped" rule applies */
static int fpusch_served(NR_UE_MAC_INST_t *mac, int frame, int slot, int frame_tx, int slot_tx, rnti_t rnti, const nfapi_nr_ue_pusch_pdu_t *p)
{
  (void)mac, (void)frame, (void)slot, (void)frame_tx, (void)slot_tx, (void)rnti, (void)p;
  return 0;
}
static void nr_timer_start(NR_timer_t *t) { t->active = 1; } /* MAC timers stay OAI's (A53): the R5's copy is unused */
static int get_pusch_tx_power_ue(NR_UE_MAC_INST_t *mac, int nb_rb, int start_prb, uint16_t nb_symb_with_data, uint16_t nb_dmrs_prb,
                                 uint16_t nb_ptrs_prb, uint16_t qm, uint16_t R, uint16_t beta_offset_csi1, uint32_t sum_bits,
                                 int delta_pusch, bool is_rar_tx_retx, bool transform_precoding)
{
  return 0; /* power control: not part of the job (the glue's constant gain); tx_power is not compared */
}
static nfapi_nr_ue_csi_payload_t nr_ue_aperiodic_csi_reporting(NR_UE_MAC_INST_t *mac, dci_field_t csi_request, int tda, long *k2)
{
  (void)mac, (void)csi_request, (void)tda, (void)k2;
  g_refuse_jmp = R5C_ULR_CSI; /* UCI on PUSCH: the compiler refuses it anyway; the R5 does not run OAI's CSI report code */
  longjmp(g_jb, 2);
}
static void nr_ue_aperiodic_srs_scheduling(NR_UE_MAC_INST_t *mac, long resource_trigger, int frame, int slot)
{
  (void)mac, (void)frame, (void)slot;
  if (g.out)
    g.out->srs_req = (int32_t)resource_trigger; /* the aperiodic SRS would join the slot's job: refused after OAI's code ran */
}
static uint8_t get_pusch_nb_antenna_ports(NR_PUSCH_Config_t *pusch_Config, NR_SRS_Config_t *srs_config, dci_field_t sri)
{
  (void)pusch_Config, (void)srs_config;
  const uint32_t s = sri.nbits > 0 ? sri.val : 0;
  return s < R5C_UL_SRI_MAX ? g.c.nant_sri[s] : 1; /* OAI's own result per SRI, computed on the A53 */
}
static bool set_ul_ptrs_values(NR_PTRS_UplinkConfig_t *c, uint16_t rb, uint8_t mcs, uint8_t tab, uint8_t *K, uint8_t *L, uint8_t *re,
                               uint8_t *n, uint8_t *pw, uint8_t nsym)
{
  AssertFatal(false, "PTRS: not in the R5 v1 (config refused)\n");
  return false;
}
static fapi_nr_ul_config_request_pdu_t *lockGet_ul_config(NR_UE_MAC_INST_t *mac, frame_t frame_tx, int slot_tx, uint8_t pdu_type)
{
  /* nr_ue_scheduler.c:51: is_ul_slot from the A53's table; the R5 holds one entry per grant (OAI: the slot's list, 10 entries).
     A fresh zeroed entry: OAI's live entry keeps old bytes in members nr_config_pusch_pdu does not write (class STALE) */
  if (!(slot_tx >= 0 && slot_tx < R5C_UL_SLOTS && (g.c.ul_slot_mask >> slot_tx & 1))) {
    LOG_E(NR_MAC, "Lock of UL config for PDU type %d called for slot %d which is not UL\n", pdu_type, slot_tx);
    return NULL;
  }
  memset(&g.pdu, 0, sizeof(g.pdu));
  g.pdu.pdu_type = pdu_type;
  g.nbpdus = 1;
  g.pdu.privateNBpdus = &g.nbpdus;
  return &g.pdu;
}
static void remove_ul_config_last_item(fapi_nr_ul_config_request_pdu_t *pdu) { (*pdu->privateNBpdus)--; }
static void release_ul_config(fapi_nr_ul_config_request_pdu_t *pdu, bool clearIt) { (void)pdu, (void)clearIt; }
#include "../oai/oai_ul_code.inc"

/* OAI's 0_0 field widths = nr_dci_size(DL_BWP, UL_BWP, sc_info, .., dci_pdu, NR_UL_DCI_FORMAT_0_0, .., ss_type, cset0_bwp_size,
   alt_size): only its N_RB lines and its "case NR_UL_DCI_FORMAT_0_0" body run (verbatim fragments; the other formats' code and the
   HARQ-bit helpers do not touch a 0_0 row). OAI runs it when it configures the slot's search space, with alt_size = the unpadded
   1_0 size; the caller passes the DCI's own payload size, which is the aligned 1_0 size the PHY searched (num_dci_options = 1 for
   0_0 / 1_0). Same widths: USS: payload = max(0_0, 1_0) >= the 0_0 size -> padding branch, FDRA width unchanged either way; CSS:
   payload = the 1_0 size (OAI never pads 1_0 in a CSS) = OAI's alt_size -> the same padding / truncation. */
static uint16_t r5u_dci_size_00(const NR_UE_DL_BWP_t *DL_BWP, const NR_UE_UL_BWP_t *UL_BWP, const NR_UE_ServingCell_Info_t *sc_info,
                                dci_pdu_rel15_t *dci_pdu, int ss_type, uint16_t cset0_bwp_size, uint16_t alt_size)
{
  const nr_dci_format_t format = NR_UL_DCI_FORMAT_0_0;
  uint16_t size = 0;
#include "../oai/frag_nr_dci_size_nrb.inc"
  switch (format) {
#include "../oai/frag_nr_dci_size_00.inc"
    default:
      break;
  }
  return size;
}

void r5c_ul_flush_harq(void)
{
  for (int k = 0; k < NR_MAX_HARQ_PROCESSES; k++) { /* nr_ue_scheduler.c flush_harq_buffers, UL part */
    memset(&g.mac.ul_harq_info[k], 0, sizeof(g.mac.ul_harq_info[k]));
    g.mac.ul_harq_info[k].last_ndi = -1;
  }
}
void r5c_ul_harq(int pid, uint32_t *R, uint32_t *TBS, int *last_ndi, int *round)
{
  const NR_UE_UL_HARQ_INFO_t *h = &g.mac.ul_harq_info[pid & 15];
  *R = h->R, *TBS = h->TBS, *last_ndi = h->last_ndi, *round = h->round;
}

static void dmrs_build(NR_SetupRelease_DMRS_UplinkConfig_t *sr, NR_DMRS_UplinkConfig_t *d, void *tpdv, void *tpev, long *v,
                       const r5c_dmrs_ul_t *c)
{
  struct { long *scramblingID0; long *scramblingID1; } *tpd = tpdv;
  struct { long *nPUSCH_Identity; long *sequenceGroupHopping; long *sequenceHopping; } *tpe = tpev;
  memset(d, 0, sizeof(*d));
  memset(tpd, 0, sizeof(*tpd));
  memset(tpe, 0, sizeof(*tpe));
  sr->present = 2 /* setup */;
  sr->choice.setup = d;
  if (c->has_type) v[0] = c->type, d->dmrs_Type = &v[0];
  if (c->has_addpos) v[1] = c->addpos, d->dmrs_AdditionalPosition = &v[1];
  if (c->has_maxlen) v[2] = c->maxlen, d->maxLength = &v[2];
  if (c->has_ptrs) d->phaseTrackingRS = &g.ptrs;
  if (c->has_tpd) {
    d->transformPrecodingDisabled = (void *)tpd;
    if (c->has_scr0) v[3] = c->scr0, tpd->scramblingID0 = &v[3];
    if (c->has_scr1) v[4] = c->scr1, tpd->scramblingID1 = &v[4];
  }
  if (c->has_tpe) {
    d->transformPrecodingEnabled = (void *)tpe;
    if (c->has_npusch) v[5] = c->npusch, tpe->nPUSCH_Identity = &v[5];
    if (c->has_sgh) v[6] = 0, tpe->sequenceGroupHopping = &v[6];
    if (c->has_sh) v[7] = 0, tpe->sequenceHopping = &v[7];
  }
}
static void tda_build(NR_PUSCH_TimeDomainResourceAllocationList_t *l, NR_PUSCH_TimeDomainResourceAllocation_t *t,
                      NR_PUSCH_TimeDomainResourceAllocation_t **pt, long *k2, const r5c_tda_ul_t *c, int n)
{
  for (int i = 0; i < n; i++) {
    t[i].k2 = c[i].has_k2 ? (k2[i] = c[i].k2, &k2[i]) : NULL;
    t[i].mappingType = c[i].mapping;
    t[i].startSymbolAndLength = c[i].sliv;
    pt[i] = &t[i];
  }
  l->list.array = pt, l->list.count = n, l->list.size = n;
}

int r5c_ul_apply_cfg(const r5c_ul1cfg_t *c)
{
  g.ok = 0;
  if (c->magic != R5C_UL1CFG_MAGIC || c->ver != R5C_UL1CFG_VER || c->size != sizeof(*c) || c->csum != r5c_ul1cfg_csum(c))
    return -1;
  uint32_t why = c->scope;
  if (!c->has_ul_bwp) why |= R5C_ULS_NO_BWP;
  if (!c->has_pusch) why |= R5C_ULS_NO_PUSCH;
  if (c->has_pusch && !c->has_txconfig) why |= R5C_ULS_TXCFG;
  if (c->dmrsA.has_ptrs || c->dmrsB.has_ptrs) why |= R5C_ULS_PTRS;
  if (c->ntn_koffset) why |= R5C_ULS_NTN;
  if (c->ra_type == RA_2_STEP && c->ra_state < nrRA_SUCCEEDED) why |= R5C_ULS_RA2;
  if (c->numb_slots_frame != R5C_UL_SLOTS) why |= R5C_ULS_SLOTS;
  if ((c->n_tda_common != 255 && c->n_tda_common > R5C_UL_TDA_MAX) || (c->n_tda_ded != 255 && c->n_tda_ded > R5C_UL_TDA_MAX))
    why |= R5C_ULS_TDA;
  if (!c->dmrsA.present && !c->dmrsB.present) why |= R5C_ULS_NO_PUSCH; /* ul_ports_config would dereference NULL */
  if (why)
    return (int)why;
  static NR_UE_UL_HARQ_INFO_t keep[NR_MAX_HARQ_PROCESSES];
  const int keep_harq = g.ever && g.c.crnti == c->crnti;
  if (keep_harq)
    memcpy(keep, g.mac.ul_harq_info, sizeof(keep));
  memset(&g, 0, sizeof(g));
  g.ever = 1;
  g.c = *c;
  NR_UE_MAC_INST_t *m = &g.mac;
  m->ra.ra_rnti = c->ra_rnti, m->ra.MsgB_rnti = c->ra_msgb_rnti, m->ra.t_crnti = c->ra_t_crnti;
  m->ra.ra_state = (nrRA_UE_state_t)c->ra_state, m->ra.ra_type = (nr_ra_type_t)c->ra_type;
  m->crnti = c->crnti;
  m->physCellId = c->physCellId;
  m->dmrs_TypeA_Position = c->dmrs_TypeA_Position;
  m->frame_structure.numb_slots_frame = c->numb_slots_frame;
  m->rx2tx_capability = c->rx2tx_capability;
  m->uecap_maxMIMO_PUSCH_layers_cb = c->uecap_cb, m->uecap_maxMIMO_PUSCH_layers_nocb = c->uecap_nocb;
  m->sc_info.initial_ul_BWPSize = c->initial_ul_BWPSize, m->sc_info.initial_ul_BWPStart = c->initial_ul_BWPStart;
  m->sc_info.initial_dl_BWPSize = c->initial_dl_BWPSize;
  m->sc_info.ul_bw_tbslbrm = (int)c->ul_bw_tbslbrm;
  if (c->has_xoh) g.xoh = c->xoh, m->sc_info.xOverhead_PUSCH = &g.xoh;
  if (c->has_rm) m->sc_info.rateMatching_PUSCH = &g.rm_dummy;
  if (c->has_maxmimo) g.maxmimo = c->maxmimo, m->sc_info.maxMIMO_Layers_PUSCH = &g.maxmimo;
  m->type0_PDCCH_CSS_config.num_rbs = c->cset0_num_rbs;
  if (c->has_dl_bwp) g.dl.BWPSize = c->dl_BWPSize, m->current_DL_BWP = &g.dl;
  m->current_UL_BWP = &g.ul;
  NR_UE_UL_BWP_t *u = &g.ul;
  u->scs = c->scs;
  if (c->has_cp) g.cp = 1, u->cyclicprefix = &g.cp;
  u->BWPStart = c->BWPStart, u->BWPSize = c->BWPSize;
  if (c->n_tda_common != 255) {
    tda_build(&g.tda_common, g.tcom, g.pcom, g.k2com, c->tda_common, c->n_tda_common);
    u->tdaList_Common = &g.tda_common;
  }
  if (c->rach_msg3_tp) g.msg3tp = 0, g.rach.msg3_transformPrecoder = &g.msg3tp, u->rach_ConfigCommon = &g.rach;
  u->pusch_Config = &g.pusch;
  NR_PUSCH_Config_t *p = &g.pusch;
  if (c->has_dsi) g.dsi = c->dsi, p->dataScramblingIdentityPUSCH = &g.dsi;
  if (c->has_txconfig) g.txc = c->txconfig, p->txConfig = &g.txc;
  if (c->dmrsA.present) {
    dmrs_build(&g.srA, &g.dA, &g.tpdA, &g.tpeA, g.dA_v, &c->dmrsA);
    p->dmrs_UplinkForPUSCH_MappingTypeA = &g.srA;
  }
  if (c->dmrsB.present) {
    dmrs_build(&g.srB, &g.dB, &g.tpdB, &g.tpeB, g.dB_v, &c->dmrsB);
    p->dmrs_UplinkForPUSCH_MappingTypeB = &g.srB;
  }
  if (c->has_tpc_acc) g.tpcacc = 0, g.pc.tpc_Accumulation = &g.tpcacc, p->pusch_PowerControl = &g.pc;
  if (c->has_fh) g.fh = c->fh, p->frequencyHopping = &g.fh;
  p->resourceAllocation = c->ra_type_pusch;
  if (c->n_tda_ded != 255) {
    tda_build(&g.tda_ded, g.tded, g.pded, g.k2ded, c->tda_ded, c->n_tda_ded);
    g.tda_sr.present = 2 /* setup */, g.tda_sr.choice.setup = &g.tda_ded;
    p->pusch_TimeDomainAllocationList = &g.tda_sr;
  }
  if (c->has_mcs_table) g.mcst = c->mcs_table, p->mcs_Table = &g.mcst;
  if (c->has_mcs_table_tp) g.mcstp = c->mcs_table_tp, p->mcs_TableTransformPrecoder = &g.mcstp;
  if (c->has_tp) g.tp = c->tp, p->transformPrecoder = &g.tp;
  if (c->has_cbsubset) g.cbs = c->cbsubset, p->codebookSubset = &g.cbs;
  if (c->has_maxrank) g.maxrank = c->maxrank, p->maxRank = &g.maxrank;
  for (int sl = 0; sl < R5C_UL_SLOTS; sl++) {
    dci_pdu_rel15_t *d = &g.dci[sl];
    const uint8_t *n = c->nb01;
    d->carrier_indicator.nbits = n[R5C_NB01_CARRIER];
    d->ul_sul_indicator.nbits = n[R5C_NB01_SUL];
    d->bwp_indicator.nbits = n[R5C_NB01_BWP];
    d->time_domain_assignment.nbits = n[R5C_NB01_TDRA];
    d->harq_pid.nbits = n[R5C_NB01_HARQ];
    d->dai[0].nbits = n[R5C_NB01_DAI0];
    d->dai[1].nbits = n[R5C_NB01_DAI1];
    d->srs_resource_indicator.nbits = n[R5C_NB01_SRI];
    d->precoding_information.nbits = n[R5C_NB01_PRECOD];
    d->antenna_ports.nbits = n[R5C_NB01_ANT];
    d->srs_request.nbits = n[R5C_NB01_SRSREQ];
    d->csi_request.nbits = n[R5C_NB01_CSIREQ];
    d->cbgti.nbits = n[R5C_NB01_CBGTI];
    d->ptrs_dmrs_association.nbits = n[R5C_NB01_PTRS];
    d->beta_offset_indicator.nbits = n[R5C_NB01_BETA];
    d->dmrs_sequence_initialization.nbits = n[R5C_NB01_DMRSI];
  }
  if (keep_harq)
    memcpy(g.mac.ul_harq_info, keep, sizeof(keep));
  else
    r5c_ul_flush_harq();
  g.ok = 1;
  return 0;
}

/* nr_ue_process_dci_indication_pdu + nr_extract_dci_info (NFAPI_NR_FORMAT_0_1_AND_1_1, C-RNTI, identifier 0) + nr_ue_process_dci
   (0_1): the dispatch lines of OAI around the copied functions (the only OAI control flow written here; nr_ue_procedures.c:4204-4268,
   :1750-1760). + NFAPI_NR_FORMAT_0_0_AND_1_0 -> nr_extract_dci_00_10 (TYPE_C_RNTI_, identifier 0: nr_ue_procedures.c:4146-4166)
   -> nr_ue_process_dci (0_0: :1754-1756); 1_0 and every other RNTI type (TC-RNTI / Msg3, RA, SI, P) stay NOT_MINE. */
static dci_pdu_rel15_t *g_def; /* the row OAI's code used (0_1: g.dci[slot], 0_0: g.dci00[slot]); static: read after a longjmp */
int r5c_ul_dci(const r5c_dci_in_t *in, int frame, int slot, r5c_pusch_t *out, r5c_ul_res_t *res)
{
  memset(res, 0, sizeof(*res));
  res->nr_format = -1;
  if (!g.ok)
    return res->rc = R5C_UL_NO_CFG;
  if (slot < 0 || slot >= R5C_UL_SLOTS)
    return res->rc = R5C_UL_REFUSE, res->refuse = R5C_ULR_CFG, res->rc;
  if (in->dci_format != NFAPI_NR_FORMAT_0_1_AND_1_1 && in->dci_format != NFAPI_NR_FORMAT_0_0_AND_1_0)
    return res->rc = R5C_UL_NOT_MINE;
  static fapi_nr_dci_indication_pdu_t dind;
  memset(&dind, 0, sizeof(dind));
  dind.rnti = in->rnti, dind.dci_format = (nfapi_nr_dci_formats_e)in->dci_format, dind.coreset_type = in->coreset_type;
  dind.ss_type = in->ss_type, dind.n_CCE = in->n_CCE, dind.N_CCE = in->N_CCE, dind.cset_start = in->cset_start;
  dind.payloadSize = in->payloadSize;
  memcpy(dind.payloadBits, in->payload, sizeof(dind.payloadBits));
  NR_UE_MAC_INST_t *mac = &g.mac;
  memset(out, 0, sizeof(*out));
  out->frame_tx = out->slot_tx = out->k2 = -1;
  g.out = out;
  g_log_w = g_log_e = 0;
  g_refuse_jmp = 0;
  g_def = &g.dci[slot];
  int rc;
  g_in_oai = 1;
  const int j = setjmp(g_jb);
  if (j) {
    g_in_oai = 0, g.out = NULL;
    res->log_w = g_log_w, res->log_e = g_log_e;
    if (j == 2) { /* a shim's refusal (CSI request): OAI's code stopped there; the pid's NDI history is unknown from now on */
      g.mac.ul_harq_info[g_def->harq_pid.val & 15].last_ndi = -1;
      return res->rc = R5C_UL_REFUSE, res->refuse = g_refuse_jmp, res->rc;
    }
    res->assert_line = g_assert_line;
    return res->rc = R5C_UL_ASSERT;
  }
  if (dind.dci_format == NFAPI_NR_FORMAT_0_0_AND_1_0) {
    const uint8_t *dci_pdu = dind.payloadBits;
    int pos = dind.payloadSize;
    const int rnti_type = get_rnti_type(mac, dind.rnti);
    if (rnti_type != TYPE_C_RNTI_) { /* TC-RNTI (Msg3 retransmission) / RA / SI / P / MsgB: OAI's other branches */
      g_in_oai = 0, g.out = NULL;
      return res->rc = R5C_UL_NOT_MINE;
    }
    int format_indicator = -1;
    EXTRACT_DCI_ITEM(format_indicator, 1);
    if (format_indicator == 1) { /* DCI 1_0 (and OAI's PDCCH-order check): the DL side */
      g_in_oai = 0, g.out = NULL;
      res->nr_format = NR_DL_DCI_FORMAT_1_0;
      return res->rc = R5C_UL_NOT_MINE;
    }
    dci_pdu_rel15_t *def = g_def = &g.dci00[slot];
    /* the 0_0 widths OAI set at the slot's PDCCH configuration (nr_ue_dci_configuration.c:208 -> nr_dci_size) */
    (void)r5u_dci_size_00(mac->current_DL_BWP, mac->current_UL_BWP, &mac->sc_info, def, dind.ss_type,
                          (uint16_t)mac->type0_PDCCH_CSS_config.num_rbs, dind.payloadSize);
    extract_00_c_rnti(def, dci_pdu, pos);
    def->format_indicator = format_indicator;
    res->nr_format = NR_UL_DCI_FORMAT_0_0;
    rc = nr_ue_process_dci_ul_00(mac, frame, slot, def, &dind);
  } else {
    const uint8_t *dci_pdu = dind.payloadBits;
    int pos = dind.payloadSize;
    const int rnti_type = get_rnti_type(mac, dind.rnti);
    if (rnti_type != TYPE_C_RNTI_) {
      g_in_oai = 0, g.out = NULL;
      return res->rc = R5C_UL_NOT_MINE;
    }
    int format_indicator = 0;
    EXTRACT_DCI_ITEM(format_indicator, 1);
    if (format_indicator != 0) {
      g_in_oai = 0, g.out = NULL;
      res->nr_format = NR_DL_DCI_FORMAT_1_1;
      return res->rc = R5C_UL_NOT_MINE;
    }
    if (!(g.c.nb01_slots >> slot & 1)) { /* the slot's 0_1 widths are not the published row */
      g_in_oai = 0, g.out = NULL;
      return res->rc = R5C_UL_REFUSE, res->refuse = R5C_ULR_NBITS, res->rc;
    }
    dci_pdu_rel15_t *def = &g.dci[slot];
    def->format_indicator = format_indicator;
    const int n_RB = get_nrb_for_dci(mac, NR_UL_DCI_FORMAT_0_1, dind.ss_type);
    if (n_RB == 0) {
      g_in_oai = 0, g.out = NULL;
      mac->stats.bad_dci++;
      res->log_w = g_log_w, res->log_e = g_log_e;
      return res->rc = R5C_UL_OAI_DROP; /* nr_extract_dci_info returns NR_DCI_NONE */
    }
    extract_01_c_rnti(def, dci_pdu, pos, n_RB);
    res->nr_format = NR_UL_DCI_FORMAT_0_1;
    /* OAI indexes ul_harq_info[pid] unchecked (pid >= 16: undefined behaviour in OAI; a gNB never sends it): not served */
    if (def->harq_pid.val >= NR_MAX_HARQ_PROCESSES) {
      g_in_oai = 0, g.out = NULL;
      return res->rc = R5C_UL_REFUSE, res->refuse = R5C_ULR_PID, res->rc;
    }
    out->csi_req = (int32_t)(def->csi_request.nbits ? def->csi_request.val : 0);
    rc = nr_ue_process_dci_ul_01(mac, frame, slot, def, &dind);
  }
  g_in_oai = 0, g.out = NULL;
  res->log_w = g_log_w, res->log_e = g_log_e, res->log_e_line = g_log_e_line;
  if (rc < 0 || g.nbpdus != 1) {
    mac->stats.bad_dci++;
    return res->rc = R5C_UL_OAI_DROP;
  }
  const nfapi_nr_ue_pusch_pdu_t *p = &g.pdu.pusch_config_pdu;
#define CPY(f) out->f = p->f;
  R5C_PUSCH_FIELDS(CPY)
#undef CPY
#define CPYD(f) out->f = p->pusch_data.f;
  R5C_PUSCH_DATA_FIELDS(CPYD)
#undef CPYD
#define CPYU(f) out->f = p->pusch_uci.f;
  R5C_PUSCH_UCI_FIELDS(CPYU)
#undef CPYU
  out->csi_p1_bits = (uint32_t)p->pusch_uci.csi_payload.p1_bits, out->csi_p2_bits = (uint32_t)p->pusch_uci.csi_payload.p2_bits;
  out->low_papr_group_number = p->dfts_ofdm.low_papr_group_number;
  out->low_papr_sequence_number = p->dfts_ofdm.low_papr_sequence_number;
  out->tx_power = p->tx_power;
  /* the TX slot / K2 OAI used: recomputed with OAI's own helpers (TDA as get_ul_tda_info gave it to nr_ue_pusch_scheduler) */
  {
    const int coreset_type = dind.coreset_type == NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG;
    const NR_tda_info_t t = get_ul_tda_info(mac->current_UL_BWP, coreset_type, dind.ss_type, TYPE_C_RNTI_,
                                            g_def->time_domain_assignment.val);
    frame_t ftx;
    int stx;
    get_pusch_frame_slot(frame, slot, (int)t.k2, 0, mac->frame_structure.numb_slots_frame, &ftx, &stx);
    out->k2 = (int32_t)t.k2, out->frame_tx = (int32_t)ftx, out->slot_tx = stx;
  }
  if (res->nr_format == NR_UL_DCI_FORMAT_0_1) {
    /* ul_ports_config: an antenna_ports value decode_dci_antenna_ports_val refuses -> OAI LOG_Es and continues with the ul_config
       entry's old num_dmrs_cdm_grps_no_data / dmrs_ports (stale bytes; its TBS depends on them): not the R5's (never from a gNB).
       (0_0 has no antenna-ports field; OAI's 0_0 path never calls ul_ports_config) */
    const NR_PUSCH_Config_t *pc = mac->current_UL_BWP->pusch_Config;
    const long *dt = pc->dmrs_UplinkForPUSCH_MappingTypeA ? pc->dmrs_UplinkForPUSCH_MappingTypeA->choice.setup->dmrs_Type
                                                          : pc->dmrs_UplinkForPUSCH_MappingTypeB->choice.setup->dmrs_Type;
    uint8_t cdm;
    uint16_t ports;
    int fl;
    if (decode_dci_antenna_ports_val(p->nrOfLayers, dt, p->transform_precoding, g.dci[slot].antenna_ports.val, &cdm, &ports, &fl) < 0) {
      g.mac.ul_harq_info[p->pusch_data.harq_process_id & 15].last_ndi = -1;
      return res->rc = R5C_UL_REFUSE, res->refuse = R5C_ULR_ANT, res->rc;
    }
  }
  if (out->srs_req > 0)
    return res->rc = R5C_UL_REFUSE, res->refuse = R5C_ULR_SRS, res->rc;
  return res->rc = R5C_UL_OK;
}

/* P10 for a PUSCH-only slot: ue_fab_ul -> u7c_slot. The descriptors are the glue's own text (u7c_pusch / u7c_hdr / u7c_desc /
   u7c_burst_tdd); the sequence below is u7c_slot's for a list holding one PUSCH PDU (u7_jobc.c:345-445: no PRACH -> header with 2
   descriptors, PUSCH_CW with the TB inline, PUSCH_MAP), re-stated without the TB loop (the host test compares it with the glue's
   REAL u7c_slot / ue_fab_ul output word by word, TB words excluded) */
int r5c_ul_job(const r5c_pusch_t *f, int n_ta_offset, int32_t ta, uint64_t *w, uint8_t *last, int cap, int *tb_at, int *tb_nw)
{
  if (!g.ok)
    return -(int)U7C_REJ_FIELD;
  if (cap < R5C_UL_JOB_NW)
    return -(int)U7C_REJ_BUF;
  static nfapi_nr_ue_pusch_pdu_t pp;
  memset(&pp, 0, sizeof(pp));
  nfapi_nr_ue_pusch_pdu_t *p = &pp;
#define BACK(fl) p->fl = f->fl;
  R5C_PUSCH_FIELDS(BACK)
#undef BACK
#define BACKD(fl) p->pusch_data.fl = f->fl;
  R5C_PUSCH_DATA_FIELDS(BACKD)
#undef BACKD
#define BACKU(fl) p->pusch_uci.fl = f->fl;
  R5C_PUSCH_UCI_FIELDS(BACKU)
#undef BACKU
  p->pusch_uci.csi_payload.p1_bits = (int)f->csi_p1_bits, p->pusch_uci.csi_payload.p2_bits = (int)f->csi_p2_bits;
  /* ue_fab_p10: opt memset 0, gain = ul_gain(); the TDD burst flags of the slot (u7c_burst_tdd on ul_slot_is_dl of s-1 / s / s+1) */
  u7c_opt_t opt;
  memset(&opt, 0, sizeof(opt));
  opt.gain = g.c.gain;
  u7c_slot_t s = {.frame = f->frame_tx, .slot = f->slot_tx, .n_ta_offset = (uint16_t)n_ta_offset, .ta = ta};
  if (!g.c.fdd) {
    const int spf = g.c.numb_slots_frame, sl = f->slot_tx;
    u7c_burst_tdd(&s, g.c.dl_slot_mask >> ((sl + spf - 1) % spf) & 1, g.c.dl_slot_mask >> sl & 1, g.c.dl_slot_mask >> ((sl + 1) % spf) & 1);
  }
  static u7c_ctx_t cx;
  cx.cell.n_rb_ul = g.c.n_rb_ul;
  static const uint8_t tb_present; /* u7c_pusch only checks the TB pointer for NULL (U7C_REJ_NOTB) */
  uint64_t cw[2], map[4];
  const int r = u7c_pusch(&cx, p, &tb_present, &opt, s.slot, s.frame, cw, map, NULL);
  if (r)
    return -r;
  u9w_t store[R5C_UL_JOB_NW];
  u9w_buf_t b;
  u9w_init(&b, store, R5C_UL_JOB_NW);
  u7c_hdr(&b, &s, 2, cx.cell.n_rb_ul, 0);
  const uint32_t nw = (p->pusch_data.tb_size + 7) / 8;
  u9w_push(&b, (uint64_t)U7C_CW | ((uint64_t)(2 + nw) << 8), 0);
  u9w_push(&b, cw[0], 0);
  u9w_push(&b, cw[1], nw == 0);
  *tb_at = b.n, *tb_nw = (int)nw; /* the A53's TB words go here (the last one with TLAST) */
  u7c_desc(&b, U7C_MAP, map, 4);
  if (b.overflow)
    return -(int)U7C_REJ_BUF;
  for (int i = 0; i < b.n; i++)
    w[i] = b.v[i].w, last[i] = b.v[i].last;
  return b.n;
}

const char *const r5c_ul_const_names[] = {
    "NR_PUSCH_Config__txConfig_codebook", "NR_PUSCH_Config__resourceAllocation_resourceAllocationType0",
    "NR_PUSCH_Config__resourceAllocation_resourceAllocationType1", "NR_PUSCH_Config__mcs_Table_qam256",
    "NR_PUSCH_Config__mcs_Table_qam64LowSE", "NR_PUSCH_Config__transformPrecoder_enabled",
    "NR_PUSCH_Config__transformPrecoder_disabled", "NR_PUSCH_Config__codebookSubset_partialAndNonCoherent",
    "NR_PUSCH_Config__codebookSubset_nonCoherent", "NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos0",
    "NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos1", "NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos3",
    "NR_PUSCH_TimeDomainResourceAllocation__mappingType_typeB", "NR_MIB__dmrs_TypeA_Position_pos3",
    "NR_SearchSpace__searchSpaceType_PR_common", "NR_SearchSpace__searchSpaceType_PR_ue_Specific",
    "NR_UCI_OnPUSCH__betaOffsets_PR_semiStatic", "NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG", "NFAPI_NR_FORMAT_0_1_AND_1_1", "TYPE_C_RNTI_",
    "NR_UL_DCI_FORMAT_0_1", "nrRA_SUCCEEDED", "RA_2_STEP", "typeB", "NR_MAX_HARQ_ROUNDS_FOR_STATS", "FAPI_NR_UL_CONFIG_TYPE_PUSCH",
    "sizeof(nfapi_nr_ue_pusch_pdu_t)", "sizeof(dci_pdu_rel15_t)", "offsetof(nfapi_nr_ue_pusch_pdu_t, pusch_data)",
     "NFAPI_NR_FORMAT_0_0_AND_1_0", "NR_UL_DCI_FORMAT_0_0", "NR_DL_DCI_FORMAT_1_0", "NR_DL_DCI_FORMAT_1_1", "R5C_UL_NRF_00",
    "R5C_UL_NRF_01", "R5C_UL_NRF_10", "R5C_UL_NRF_11", NULL};
int r5c_ul_consts(long *v, int n)
{
  const long a[] = {NR_PUSCH_Config__txConfig_codebook, NR_PUSCH_Config__resourceAllocation_resourceAllocationType0,
                    NR_PUSCH_Config__resourceAllocation_resourceAllocationType1, NR_PUSCH_Config__mcs_Table_qam256,
                    NR_PUSCH_Config__mcs_Table_qam64LowSE, NR_PUSCH_Config__transformPrecoder_enabled,
                    NR_PUSCH_Config__transformPrecoder_disabled, NR_PUSCH_Config__codebookSubset_partialAndNonCoherent,
                    NR_PUSCH_Config__codebookSubset_nonCoherent, NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos0,
                    NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos1, NR_DMRS_UplinkConfig__dmrs_AdditionalPosition_pos3,
                    NR_PUSCH_TimeDomainResourceAllocation__mappingType_typeB, NR_MIB__dmrs_TypeA_Position_pos3,
                    NR_SearchSpace__searchSpaceType_PR_common, NR_SearchSpace__searchSpaceType_PR_ue_Specific,
                    NR_UCI_OnPUSCH__betaOffsets_PR_semiStatic, NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG, NFAPI_NR_FORMAT_0_1_AND_1_1,
                    TYPE_C_RNTI_, NR_UL_DCI_FORMAT_0_1, nrRA_SUCCEEDED, RA_2_STEP, typeB, NR_MAX_HARQ_ROUNDS_FOR_STATS,
                    FAPI_NR_UL_CONFIG_TYPE_PUSCH, -1 /* struct sizes differ between the reduced and OAI's layouts: not compared */,
                    -1, -1, NFAPI_NR_FORMAT_0_0_AND_1_0, NR_UL_DCI_FORMAT_0_0, NR_DL_DCI_FORMAT_1_0, NR_DL_DCI_FORMAT_1_1,
                    R5C_UL_NRF_00, R5C_UL_NRF_01, R5C_UL_NRF_10, R5C_UL_NRF_11};
  const int k = (int)(sizeof(a) / sizeof(a[0]));
  for (int i = 0; i < k && i < n; i++)
    v[i] = a[i];
  return k;
}
