/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5t_tmpl.c: Computes the PDCCH templates with OAI's own code.
 */
/* This TU = the shim around OAI's own text. Here only
 *   - reduced OAI MAC / ASN.1 types with OAI's member names
 *   - LOG_* -> counters, AssertFatal / DevAssert -> longjmp, get_softmodem_params() -> phy_test 0 (scope bit otherwise),
 *   - the builder r5t_cfg_t -> those objects, and the loop "config_dci_pdu(mac, C-RNTI, ss) for every search space of
 *     r5c_pccfg_t" -> the static part of OAI's PDU = the template (whatever the slot's candidates: the PDU slot is
 *     read even when OAI does not count it, its static part is written before the candidates). */
#include <limits.h>
#include <math.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "r5t_tmpl.h"

#define getRBGSize r5t_getRBGSize
#define getNRBG r5t_getNRBG
#define getAntPortBitWidth r5t_getAntPortBitWidth
#define get_transformPrecoding r5t_get_transformPrecoding
#define get_pusch_nb_antenna_ports r5t_get_pusch_nb_antenna_ports
#define srs_codebook_nb_res r5t_srs_codebook_nb_res
#define srs_non_codebook_nb_res r5t_srs_non_codebook_nb_res
#define srs_binomial_sum r5t_srs_binomial_sum
#define get_dl_tdalist r5t_get_dl_tdalist
#define get_ul_tdalist r5t_get_ul_tdalist
#define get_rb_bwp_dci r5t_get_rb_bwp_dci
#define get_nrofHARQ_ProcessesForPDSCH r5t_get_nrofHARQ_ProcessesForPDSCH
#define get_nrofHARQ_ProcessesForPUSCH r5t_get_nrofHARQ_ProcessesForPUSCH
#define nr_dci_size r5t_nr_dci_size
#define ul_ant_bits r5t_ul_ant_bits
#define nr_pdcch_monitoring_symbols_mask r5t_nr_pdcch_monitoring_symbols_mask
#define find_aggregation_candidates r5t_find_aggregation_candidates
#define get_Y r5t_get_Y
#define get_softmodem_params r5t_get_softmodem_params

/* ---- LOG / AssertFatal */
static jmp_buf g_jb;
static int g_in_oai;
static uint32_t g_log_e, g_log_w;
static int g_assert_line;
static void r5t_assert(int line)
{
  g_assert_line = line;
  if (g_in_oai)
    longjmp(g_jb, 1);
  for (;;) {
  }
}
#define LOG_E(c, ...) (g_log_e++)
#define LOG_W(c, ...) (g_log_w++)
#define LOG_I(c, ...) do { } while (0)
#define LOG_D(c, ...) do { } while (0)
#define LOG_T(c, ...) do { } while (0)
#define AssertFatal(cond, ...) do { if (!(cond)) r5t_assert(__LINE__); } while (0)
#define DevAssert(cond) do { if (!(cond)) r5t_assert(__LINE__); } while (0)
typedef struct { int phy_test; } r5t_softmodem_params_t;
static const r5t_softmodem_params_t g_smp = {0};
static const r5t_softmodem_params_t *get_softmodem_params(void) { return &g_smp; }

/* ---- reduced ASN.1 types (members as OAI's generated headers; enum values checked by the host test) */
#define A_SEQUENCE_OF(T) struct { T **array; int count; int size; }
typedef uint16_t rnti_t;
typedef long NR_BWP_Id_t;
typedef int NULL_t;
typedef struct { uint8_t *buf; size_t size; int bits_unused; } BIT_STRING_t;

enum { NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_NOTHING };
enum { NR_SearchSpace__nrofCandidates__aggregationLevel1_n0 = 0, NR_SearchSpace__nrofCandidates__aggregationLevel2_n0 = 0,
       NR_SearchSpace__nrofCandidates__aggregationLevel4_n0 = 0, NR_SearchSpace__nrofCandidates__aggregationLevel8_n0 = 0,
       NR_SearchSpace__nrofCandidates__aggregationLevel16_n0 = 0 };
typedef enum { NR_SearchSpace__searchSpaceType_PR_NOTHING, NR_SearchSpace__searchSpaceType_PR_common,
               NR_SearchSpace__searchSpaceType_PR_ue_Specific } NR_SearchSpace__searchSpaceType_PR;
enum { NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_0_And_1_0 = 0,
       NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_1_And_1_1 = 1 };
struct NR_SearchSpace__searchSpaceType__common {
  struct { long dummy; } *dci_Format0_0_AndFormat1_0;
};
struct NR_SearchSpace__searchSpaceType__ue_Specific {
  long dci_Formats;
};
typedef struct NR_SearchSpace {
  long searchSpaceId;
  long *controlResourceSetId;
  BIT_STRING_t *monitoringSymbolsWithinSlot;
  struct NR_SearchSpace__nrofCandidates {
    long aggregationLevel1, aggregationLevel2, aggregationLevel4, aggregationLevel8, aggregationLevel16;
  } *nrofCandidates;
  struct NR_SearchSpace__searchSpaceType {
    NR_SearchSpace__searchSpaceType_PR present;
    union {
      struct NR_SearchSpace__searchSpaceType__common *common;
      struct NR_SearchSpace__searchSpaceType__ue_Specific *ue_Specific;
    } choice;
  } *searchSpaceType;
} NR_SearchSpace_t;

typedef enum { NR_ControlResourceSet__cce_REG_MappingType_PR_NOTHING, NR_ControlResourceSet__cce_REG_MappingType_PR_interleaved,
               NR_ControlResourceSet__cce_REG_MappingType_PR_nonInterleaved } NR_ControlResourceSet__cce_REG_MappingType_PR;
enum { NR_ControlResourceSet__cce_REG_MappingType__interleaved__reg_BundleSize_n6 = 2,
       NR_ControlResourceSet__cce_REG_MappingType__interleaved__interleaverSize_n6 = 2 };
struct NR_ControlResourceSet__cce_REG_MappingType__interleaved {
  long reg_BundleSize, interleaverSize;
  long *shiftIndex;
};
typedef struct NR_ControlResourceSet {
  long controlResourceSetId;
  BIT_STRING_t frequencyDomainResources;
  long duration;
  struct {
    NR_ControlResourceSet__cce_REG_MappingType_PR present;
    union {
      struct NR_ControlResourceSet__cce_REG_MappingType__interleaved *interleaved;
      NULL_t nonInterleaved;
    } choice;
  } cce_REG_MappingType;
  long precoderGranularity;
  long *tci_PresentInDCI;
  long *pdcch_DMRS_ScramblingID;
  struct { long *rb_Offset_r16; } *ext1;
} NR_ControlResourceSet_t;

typedef struct { A_SEQUENCE_OF(struct { long dummy; }) list; } NR_PDSCH_TimeDomainResourceAllocationList_t;
typedef struct { A_SEQUENCE_OF(struct { long dummy; }) list; } NR_PUSCH_TimeDomainResourceAllocationList_t;
typedef struct { int present; union { void *release; NR_PDSCH_TimeDomainResourceAllocationList_t *setup; } choice; } r5t_sr_pdsch_tda_t;
typedef struct { int present; union { void *release; NR_PUSCH_TimeDomainResourceAllocationList_t *setup; } choice; } r5t_sr_pusch_tda_t;
typedef struct NR_DMRS_DownlinkConfig { long *dmrs_Type; long *maxLength; } NR_DMRS_DownlinkConfig_t;
typedef struct NR_SetupRelease_DMRS_DownlinkConfig {
  int present;
  union { void *release; NR_DMRS_DownlinkConfig_t *setup; } choice;
} NR_SetupRelease_DMRS_DownlinkConfig_t;
typedef struct NR_DMRS_UplinkConfig { long *dmrs_Type; long *maxLength; void *phaseTrackingRS; } NR_DMRS_UplinkConfig_t;
typedef struct { int present; union { void *release; NR_DMRS_UplinkConfig_t *setup; } choice; } r5t_sr_dmrs_ul_t;
typedef struct NR_RateMatchPatternGroup { long dummy; } NR_RateMatchPatternGroup_t;
enum { NR_PDSCH_Config__prb_BundlingType_PR_NOTHING, NR_PDSCH_Config__prb_BundlingType_PR_staticBundling,
       NR_PDSCH_Config__prb_BundlingType_PR_dynamicBundling };
enum { NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n1 = 0, NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2 = 1 };
typedef struct NR_PDSCH_Config {
  NR_SetupRelease_DMRS_DownlinkConfig_t *dmrs_DownlinkForPDSCH_MappingTypeA;
  NR_SetupRelease_DMRS_DownlinkConfig_t *dmrs_DownlinkForPDSCH_MappingTypeB;
  long *vrb_ToPRB_Interleaver;
  long resourceAllocation;
  r5t_sr_pdsch_tda_t *pdsch_TimeDomainAllocationList;
  NR_RateMatchPatternGroup_t *rateMatchPatternGroup1, *rateMatchPatternGroup2;
  long rbg_Size;
  long *maxNrofCodeWordsScheduledByDCI;
  struct { int present; } prb_BundlingType;
  struct { A_SEQUENCE_OF(struct { long dummy; }) list; } *aperiodic_ZP_CSI_RS_ResourceSetsToAddModList;
  struct { long *harq_ProcessNumberSizeDCI_1_1_r17; } *ext3;
} NR_PDSCH_Config_t;
enum { NR_PUSCH_Config__txConfig_codebook = 0, NR_PUSCH_Config__txConfig_nonCodebook = 1 };
enum { NR_PUSCH_Config__resourceAllocation_resourceAllocationType0 = 0, NR_PUSCH_Config__resourceAllocation_resourceAllocationType1 = 1,
       NR_PUSCH_Config__resourceAllocation_dynamicSwitch = 2 };
enum { NR_PUSCH_Config__transformPrecoder_enabled = 0, NR_PUSCH_Config__transformPrecoder_disabled = 1 };
enum { NR_PUSCH_Config__codebookSubset_fullyAndPartialAndNonCoherent = 0, NR_PUSCH_Config__codebookSubset_partialAndNonCoherent = 1,
       NR_PUSCH_Config__codebookSubset_nonCoherent = 2 };
enum { NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpower = 0, NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode1 = 1,
       NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode2 = 2 };
enum { NR_UCI_OnPUSCH__betaOffsets_PR_NOTHING, NR_UCI_OnPUSCH__betaOffsets_PR_dynamic, NR_UCI_OnPUSCH__betaOffsets_PR_semiStatic };
typedef struct NR_UCI_OnPUSCH { struct { int present; } *betaOffsets; } NR_UCI_OnPUSCH_t;
typedef struct NR_PUSCH_Config {
  long *txConfig;
  r5t_sr_dmrs_ul_t *dmrs_UplinkForPUSCH_MappingTypeA, *dmrs_UplinkForPUSCH_MappingTypeB;
  long *frequencyHopping;
  long resourceAllocation;
  r5t_sr_pusch_tda_t *pusch_TimeDomainAllocationList;
  long *transformPrecoder;
  long *codebookSubset;
  long *maxRank;
  long *rbg_Size;
  struct { int present; union { void *release; NR_UCI_OnPUSCH_t *setup; } choice; } *uci_OnPUSCH;
  struct { long *ul_FullPowerTransmission_r16; } *ext1;
  struct { long *harq_ProcessNumberSizeDCI_0_1_r17; } *ext2;
} NR_PUSCH_Config_t;
typedef struct NR_PUCCH_Config { struct { A_SEQUENCE_OF(long) list; } *dl_DataToUL_ACK; } NR_PUCCH_Config_t;
enum { NR_SRS_ResourceSet__usage_beamManagement = 0, NR_SRS_ResourceSet__usage_codebook = 1, NR_SRS_ResourceSet__usage_nonCodebook = 2,
       NR_SRS_ResourceSet__usage_antennaSwitching = 3 };
typedef struct NR_SRS_ResourceSet { long usage; } NR_SRS_ResourceSet_t;
typedef struct NR_SRS_Resource { long nrofSRS_Ports; } NR_SRS_Resource_t;
typedef struct NR_SRS_Config {
  struct { A_SEQUENCE_OF(NR_SRS_ResourceSet_t) list; } *srs_ResourceSetToAddModList;
  struct { A_SEQUENCE_OF(NR_SRS_Resource_t) list; } *srs_ResourceToAddModList;
} NR_SRS_Config_t;
enum { NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_semiStatic = 0, NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic = 1 };

typedef struct NR_UE_DL_BWP {
  NR_BWP_Id_t bwp_id;
  int scs;
  long *cyclicprefix;
  uint16_t BWPSize;
  uint16_t BWPStart;
  NR_PDSCH_TimeDomainResourceAllocationList_t *tdaList_Common;
  NR_PDSCH_Config_t *pdsch_Config;
} NR_UE_DL_BWP_t;
typedef struct NR_UE_UL_BWP {
  uint16_t BWPSize;
  uint16_t BWPStart;
  struct { long *msg3_transformPrecoder; } *rach_ConfigCommon;
  NR_PUSCH_TimeDomainResourceAllocationList_t *tdaList_Common;
  struct { long *transformPrecoder; } *configuredGrantConfig;
  NR_PUSCH_Config_t *pusch_Config;
  NR_PUCCH_Config_t *pucch_Config;
  NR_SRS_Config_t *srs_Config;
} NR_UE_UL_BWP_t;
typedef struct {
  void *crossCarrierSchedulingConfig;
  void *supplementaryUplink;
  struct { long maxCodeBlockGroupsPerTransportBlock; bool codeBlockGroupFlushIndicator; } *pdsch_CGB_Transmission;
  long *nrofHARQ_ProcessesForPDSCH;
  struct { long maxCodeBlockGroupsPerTransportBlock; } *pusch_CGB_Transmission;
  long *maxMIMO_Layers_PUSCH;
  struct { long *reportTriggerSize; } *csi_MeasConfig;
  uint16_t initial_dl_BWPSize;
  uint16_t initial_ul_BWPSize;
  int n_dl_bwp;
  int n_ul_bwp;
  long *nrofHARQ_ProcessesForPDSCH_v1700;
  long *nrofHARQ_ProcessesForPUSCH_r17;
} NR_UE_ServingCell_Info_t;
typedef struct {
  NR_ControlResourceSet_t *commonControlResourceSet;
  A_SEQUENCE_OF(NR_ControlResourceSet_t) list_Coreset;
} NR_BWP_PDCCH_t;

#include "../oai/oai_tm_types.inc"

typedef struct {
  long subCarrierSpacingCommon;
} r5t_mib_t;
typedef struct {
  r5t_mib_t *mib;
  NR_UE_DL_BWP_t *current_DL_BWP;
  NR_UE_UL_BWP_t *current_UL_BWP;
  NR_BWP_PDCCH_t config_BWP_PDCCH[NR_MAX_NUM_BWP];
  NR_ControlResourceSet_t *coreset0;
  long physCellId;
  uint16_t crnti;
  struct { nrRA_UE_state_t ra_state; uint16_t ra_rnti, MsgB_rnti, t_crnti; } ra;
  NR_UE_ServingCell_Info_t sc_info;
  long pdsch_HARQ_ACK_Codebook;
  struct { int32_t num_rbs; int32_t cset_start_rb; } type0_PDCCH_CSS_config;
  frequency_range_t frequency_range;
  dci_pdu_rel15_t def_dci_pdu_rel15[1][8]; /* OAI: [NR_MAX_SLOTS_PER_FRAME][8]; config_dci_pdu is called with dl_config->slot 0 */
} NR_UE_MAC_INST_t;
typedef struct {
  uint8_t slot;
  int number_pdus;
  struct { uint8_t pdu_type; fapi_nr_dl_config_dci_pdu dci_config_pdu; } dl_config_list[2];
} fapi_nr_dl_config_request_t;

int ul_ant_bits(NR_DMRS_UplinkConfig_t *NR_DMRS_UplinkConfig, long transformPrecoder); /* OAI: nr_mac_common.h */
#include "../oai/oai_tm_code.inc"

/* ---- the objects rebuilt from r5t_cfg_t (static storage: the R5 has no malloc) */
typedef struct {
  NR_UE_MAC_INST_t mac;
  r5t_mib_t mib;
  NR_UE_DL_BWP_t dl;
  NR_UE_UL_BWP_t ul;
  NR_PDSCH_Config_t pd;
  NR_PUSCH_Config_t pu;
  NR_PUCCH_Config_t pc;
  NR_SRS_Config_t srs;
  NR_PDSCH_TimeDomainResourceAllocationList_t dl_tdac, pd_tda;
  NR_PUSCH_TimeDomainResourceAllocationList_t ul_tdac, pu_tda;
  r5t_sr_pdsch_tda_t pd_tda_sr;
  r5t_sr_pusch_tda_t pu_tda_sr;
  NR_SetupRelease_DMRS_DownlinkConfig_t pd_dm_sr[2];
  NR_DMRS_DownlinkConfig_t pd_dm[2];
  r5t_sr_dmrs_ul_t pu_dm_sr[2];
  NR_DMRS_UplinkConfig_t pu_dm[2];
  long one; /* the value of every "present" OPTIONAL whose value OAI does not read */
  long l_vrb, l_maxcw, l_pd5, l_tx, l_rank, l_cbs, l_fp, l_tp, l_pu5, l_cgtp, l_msg3, l_npd, l_mimo, l_rts, l_shift[R5T_MAXCS],
      l_scr[R5T_MAXCS], l_rbo[R5T_MAXCS], l_cp;
  NR_RateMatchPatternGroup_t rmg;
  struct { A_SEQUENCE_OF(struct { long dummy; }) list; } azp;
  struct { long *harq_ProcessNumberSizeDCI_1_1_r17; } pd_ext3;
  struct { long *ul_FullPowerTransmission_r16; } pu_ext1;
  struct { long *harq_ProcessNumberSizeDCI_0_1_r17; } pu_ext2;
  struct { int present; union { void *release; NR_UCI_OnPUSCH_t *setup; } choice; } uci_sr;
  NR_UCI_OnPUSCH_t uci;
  struct { int present; } beta;
  struct { A_SEQUENCE_OF(long) list; } k1;
  struct { A_SEQUENCE_OF(NR_SRS_ResourceSet_t) list; } srs_sets;
  struct { A_SEQUENCE_OF(NR_SRS_Resource_t) list; } srs_res;
  NR_SRS_ResourceSet_t srs_set_o[R5T_MAXSRS];
  NR_SRS_Resource_t srs_res_o[R5T_MAXSRS];
  NR_SRS_ResourceSet_t *srs_set_p[R5T_MAXSRS];
  NR_SRS_Resource_t *srs_res_p[R5T_MAXSRS];
  struct { long *msg3_transformPrecoder; } rach;
  struct { long *transformPrecoder; } cg;
  struct { long maxCodeBlockGroupsPerTransportBlock; bool codeBlockGroupFlushIndicator; } pd_cbg;
  struct { long maxCodeBlockGroupsPerTransportBlock; } pu_cbg;
  struct { long *reportTriggerSize; } csim;
  NR_ControlResourceSet_t cs[R5T_MAXCS];
  NR_ControlResourceSet_t *cs_list[R5T_MAXCS];
  struct NR_ControlResourceSet__cce_REG_MappingType__interleaved il[R5T_MAXCS];
  struct { long *rb_Offset_r16; } cs_ext1[R5T_MAXCS];
  uint8_t cs_fdr[R5T_MAXCS][8];
  NR_SearchSpace_t ss;
  long ss_cset;
  BIT_STRING_t ss_msym;
  uint8_t ss_msym_b[8];
  struct NR_SearchSpace__nrofCandidates ss_nc;
  struct NR_SearchSpace__searchSpaceType ss_ty;
  struct NR_SearchSpace__searchSpaceType__common ss_common;
  struct NR_SearchSpace__searchSpaceType__ue_Specific ss_ue;
  struct { long dummy; } ss_fmt00;
  fapi_nr_dl_config_request_t dlc;
} r5t_obj_t;
static r5t_obj_t g_o;
static struct { long dummy; } g_elem; /* list entries OAI never reads (only .count) */
static void *g_elem_p[16];

#define SETOPT(has, ptr, store, val) do { if (has) { (store) = (long)(val); (ptr) = &(store); } else (ptr) = NULL; } while (0)
static void list_n(void *lst, int n) /* A_SEQUENCE_OF of an unread element type: count only (OAI reads list.count) */
{
  struct { void **array; int count; int size; } *l = lst;
  for (int i = 0; i < 16; i++)
    g_elem_p[i] = &g_elem;
  l->array = g_elem_p, l->count = n, l->size = n;
}

static void build_dmrs_dl(r5t_obj_t *o, int k, const r5t_dmrs_t *d, NR_SetupRelease_DMRS_DownlinkConfig_t **out)
{
  if (!d->present) { *out = NULL; return; }
  o->pd_dm_sr[k].present = 2; /* setup (OAI reads ->choice.setup without checking present in nr_dci_size) */
  o->pd_dm_sr[k].choice.setup = &o->pd_dm[k];
  o->pd_dm[k].dmrs_Type = d->has_type ? &o->one : NULL;
  o->pd_dm[k].maxLength = d->has_maxlen ? &o->one : NULL;
  *out = &o->pd_dm_sr[k];
}
static void build_dmrs_ul(r5t_obj_t *o, int k, const r5t_dmrs_t *d, r5t_sr_dmrs_ul_t **out)
{
  if (!d->present) { *out = NULL; return; }
  o->pu_dm_sr[k].present = 2;
  o->pu_dm_sr[k].choice.setup = &o->pu_dm[k];
  o->pu_dm[k].dmrs_Type = d->has_type ? &o->one : NULL;
  o->pu_dm[k].maxLength = d->has_maxlen ? &o->one : NULL;
  o->pu_dm[k].phaseTrackingRS = d->has_ptrs ? (void *)&o->one : NULL;
  *out = &o->pu_dm_sr[k];
}

static void build(r5t_obj_t *o, const r5t_cfg_t *t0)
{
  const r5t_cfg_t *t = t0;
  memset(o, 0, sizeof(*o));
  o->one = 1;
  NR_UE_MAC_INST_t *m = &o->mac;
  m->mib = t->has_mib ? &o->mib : NULL;
  o->mib.subCarrierSpacingCommon = t->scs_common;
  m->physCellId = t->physCellId;
  m->crnti = t->crnti;
  m->ra.ra_state = (nrRA_UE_state_t)t->ra_state;
  m->pdsch_HARQ_ACK_Codebook = t->harq_cb;
  m->type0_PDCCH_CSS_config.num_rbs = t->t0_num_rbs;
  m->type0_PDCCH_CSS_config.cset_start_rb = t->t0_cset_start_rb;
  m->frequency_range = t->fr2 ? FR2 : FR1;
  /* DL BWP */
  NR_UE_DL_BWP_t *dl = &o->dl;
  m->current_DL_BWP = dl;
  dl->bwp_id = t->bwp_id;
  dl->scs = t->dl_scs;
  SETOPT(t->dl_has_cp, dl->cyclicprefix, o->l_cp, 1);
  dl->BWPSize = t->dl_size, dl->BWPStart = t->dl_start;
  if (t->dl_has_tdac) { list_n(&o->dl_tdac.list, t->dl_n_tdac); dl->tdaList_Common = &o->dl_tdac; }
  if (t->has_pdsch) {
    NR_PDSCH_Config_t *p = &o->pd;
    dl->pdsch_Config = p;
    build_dmrs_dl(o, 0, &t->pd_dmrsA, &p->dmrs_DownlinkForPDSCH_MappingTypeA);
    build_dmrs_dl(o, 1, &t->pd_dmrsB, &p->dmrs_DownlinkForPDSCH_MappingTypeB);
    SETOPT(t->pd_vrb, p->vrb_ToPRB_Interleaver, o->l_vrb, 0);
    p->resourceAllocation = t->pd_ra;
    if (t->pd_has_tda) {
      list_n(&o->pd_tda.list, t->pd_n_tda);
      o->pd_tda_sr.present = 2, o->pd_tda_sr.choice.setup = &o->pd_tda;
      p->pdsch_TimeDomainAllocationList = &o->pd_tda_sr;
    }
    p->rateMatchPatternGroup1 = t->pd_rm1 ? &o->rmg : NULL;
    p->rateMatchPatternGroup2 = t->pd_rm2 ? &o->rmg : NULL;
    p->rbg_Size = t->pd_rbg;
    SETOPT(t->pd_has_maxcw, p->maxNrofCodeWordsScheduledByDCI, o->l_maxcw, t->pd_maxcw);
    p->prb_BundlingType.present = t->pd_dynbundle ? NR_PDSCH_Config__prb_BundlingType_PR_dynamicBundling
                                                  : NR_PDSCH_Config__prb_BundlingType_PR_staticBundling;
    if (t->pd_has_azp) { list_n(&o->azp.list, t->pd_n_azp); p->aperiodic_ZP_CSI_RS_ResourceSetsToAddModList = (void *)&o->azp; }
    if (t->pd_harq5) { o->pd_ext3.harq_ProcessNumberSizeDCI_1_1_r17 = &o->one; p->ext3 = (void *)&o->pd_ext3; }
  }
  /* UL BWP */
  NR_UE_UL_BWP_t *ul = &o->ul;
  m->current_UL_BWP = ul;
  ul->BWPSize = t->ul_size, ul->BWPStart = t->ul_start;
  if (t->ul_has_tdac) { list_n(&o->ul_tdac.list, t->ul_n_tdac); ul->tdaList_Common = &o->ul_tdac; }
  o->rach.msg3_transformPrecoder = t->ul_msg3tp ? &o->one : NULL;
  ul->rach_ConfigCommon = (void *)&o->rach;
  if (t->ul_has_cg) {
    SETOPT(t->ul_cg_has_tp, o->cg.transformPrecoder, o->l_cgtp, t->ul_cg_tp);
    ul->configuredGrantConfig = (void *)&o->cg;
  }
  if (t->has_pusch) {
    NR_PUSCH_Config_t *p = &o->pu;
    ul->pusch_Config = p;
    SETOPT(t->pu_has_tx, p->txConfig, o->l_tx, t->pu_tx);
    build_dmrs_ul(o, 0, &t->pu_dmrsA, &p->dmrs_UplinkForPUSCH_MappingTypeA);
    build_dmrs_ul(o, 1, &t->pu_dmrsB, &p->dmrs_UplinkForPUSCH_MappingTypeB);
    p->frequencyHopping = t->pu_fh ? &o->one : NULL;
    p->resourceAllocation = t->pu_ra;
    if (t->pu_has_tda) {
      list_n(&o->pu_tda.list, t->pu_n_tda);
      o->pu_tda_sr.present = 2, o->pu_tda_sr.choice.setup = &o->pu_tda;
      p->pusch_TimeDomainAllocationList = &o->pu_tda_sr;
    }
    SETOPT(t->pu_has_tp, p->transformPrecoder, o->l_tp, t->pu_tp);
    SETOPT(t->pu_has_cbs, p->codebookSubset, o->l_cbs, t->pu_cbs);
    SETOPT(t->pu_has_rank, p->maxRank, o->l_rank, t->pu_rank);
    p->rbg_Size = t->pu_has_rbg ? &o->one : NULL;
    if (t->pu_has_uci) {
      o->beta.present = t->pu_beta_present;
      o->uci.betaOffsets = (void *)&o->beta;
      o->uci_sr.present = 2, o->uci_sr.choice.setup = &o->uci;
      p->uci_OnPUSCH = (void *)&o->uci_sr;
    }
    if (t->pu_has_fp) {
      SETOPT(1, o->pu_ext1.ul_FullPowerTransmission_r16, o->l_fp, t->pu_fp);
      p->ext1 = (void *)&o->pu_ext1;
    }
    if (t->pu_harq5) { o->pu_ext2.harq_ProcessNumberSizeDCI_0_1_r17 = &o->one; p->ext2 = (void *)&o->pu_ext2; }
  }
  if (t->has_pucch) {
    ul->pucch_Config = &o->pc;
    if (t->pc_has_k1) { list_n(&o->k1.list, t->pc_n_k1); o->pc.dl_DataToUL_ACK = (void *)&o->k1; }
  }
  if (t->has_srs) {
    for (int i = 0; i < R5T_MAXSRS; i++) {
      o->srs_set_o[i].usage = t->srs_usage[i], o->srs_set_p[i] = &o->srs_set_o[i];
      o->srs_res_o[i].nrofSRS_Ports = t->srs_ports[i], o->srs_res_p[i] = &o->srs_res_o[i];
    }
    o->srs_sets.list.array = o->srs_set_p, o->srs_sets.list.count = o->srs_sets.list.size = t->srs_nsets;
    o->srs_res.list.array = o->srs_res_p, o->srs_res.list.count = o->srs_res.list.size = t->srs_nres;
    o->srs.srs_ResourceSetToAddModList = (void *)&o->srs_sets;
    o->srs.srs_ResourceToAddModList = (void *)&o->srs_res;
    ul->srs_Config = &o->srs;
  }
  /* serving cell */
  NR_UE_ServingCell_Info_t *sc = &m->sc_info;
  sc->crossCarrierSchedulingConfig = t->has_ccs ? (void *)&o->one : NULL;
  sc->supplementaryUplink = t->has_sul ? (void *)&o->one : NULL;
  if (t->has_pd_cbg) {
    o->pd_cbg.maxCodeBlockGroupsPerTransportBlock = t->pd_cbg_max, o->pd_cbg.codeBlockGroupFlushIndicator = t->pd_cbg_flush;
    sc->pdsch_CGB_Transmission = (void *)&o->pd_cbg;
  }
  SETOPT(t->has_nharq_pd, sc->nrofHARQ_ProcessesForPDSCH, o->l_npd, t->nharq_pd);
  if (t->has_pu_cbg) { o->pu_cbg.maxCodeBlockGroupsPerTransportBlock = t->pu_cbg_max; sc->pusch_CGB_Transmission = (void *)&o->pu_cbg; }
  SETOPT(t->has_maxmimo_pu, sc->maxMIMO_Layers_PUSCH, o->l_mimo, t->maxmimo_pu);
  if (t->has_csimeas) {
    SETOPT(t->has_rts, o->csim.reportTriggerSize, o->l_rts, t->rts);
    sc->csi_MeasConfig = (void *)&o->csim;
  }
  sc->initial_dl_BWPSize = t->init_dl_size, sc->initial_ul_BWPSize = t->init_ul_size;
  sc->n_dl_bwp = t->n_dl_bwp, sc->n_ul_bwp = t->n_ul_bwp;
  sc->nrofHARQ_ProcessesForPDSCH_v1700 = t->has_nharq_pd17 ? &o->one : NULL;
  sc->nrofHARQ_ProcessesForPUSCH_r17 = t->has_nharq_pu17 ? &o->one : NULL;
  /* CORESETs */
  NR_BWP_PDCCH_t *pp = &m->config_BWP_PDCCH[t->bwp_id < NR_MAX_NUM_BWP ? t->bwp_id : 0];
  int nl = 0;
  for (int i = 0; i < t->n_cs && i < R5T_MAXCS; i++) {
    const r5t_cset_t *c = &t->cs[i];
    NR_ControlResourceSet_t *x = &o->cs[i];
    x->controlResourceSetId = c->id;
    memcpy(o->cs_fdr[i], c->fdr, 6);
    x->frequencyDomainResources.buf = o->cs_fdr[i], x->frequencyDomainResources.size = 6, x->frequencyDomainResources.bits_unused = 3;
    x->duration = c->duration;
    if (c->interleaved) {
      x->cce_REG_MappingType.present = NR_ControlResourceSet__cce_REG_MappingType_PR_interleaved;
      o->il[i].reg_BundleSize = c->reg_bundle, o->il[i].interleaverSize = c->il_size;
      SETOPT(c->has_shift, o->il[i].shiftIndex, o->l_shift[i], c->shift);
      x->cce_REG_MappingType.choice.interleaved = &o->il[i];
    } else
      x->cce_REG_MappingType.present = NR_ControlResourceSet__cce_REG_MappingType_PR_nonInterleaved;
    x->precoderGranularity = c->precoder;
    x->tci_PresentInDCI = c->has_tci ? &o->one : NULL;
    SETOPT(c->has_scr, x->pdcch_DMRS_ScramblingID, o->l_scr[i], c->scr);
    if (c->has_ext1) {
      SETOPT(c->has_rbo, o->cs_ext1[i].rb_Offset_r16, o->l_rbo[i], c->rbo);
      x->ext1 = (void *)&o->cs_ext1[i];
    }
    if (i == 0 && t->cs0_present)
      m->coreset0 = x;
    else if (i == t->ccs_idx)
      pp->commonControlResourceSet = x;
    else
      o->cs_list[nl++] = x;
  }
  pp->list_Coreset.array = o->cs_list, pp->list_Coreset.count = pp->list_Coreset.size = nl;
}

static void build_ss(r5t_obj_t *o, const r5t_ss_t *s)
{
  NR_SearchSpace_t *x = &o->ss;
  memset(x, 0, sizeof(*x));
  x->searchSpaceId = s->id;
  o->ss_cset = s->cset_id;
  x->controlResourceSetId = &o->ss_cset;
  if (s->msym_size) {
    o->ss_msym_b[0] = s->msym[0], o->ss_msym_b[1] = s->msym[1];
    o->ss_msym.buf = o->ss_msym_b, o->ss_msym.size = s->msym_size, o->ss_msym.bits_unused = 2;
    x->monitoringSymbolsWithinSlot = &o->ss_msym;
  }
  o->ss_nc.aggregationLevel1 = s->ncand[0], o->ss_nc.aggregationLevel2 = s->ncand[1], o->ss_nc.aggregationLevel4 = s->ncand[2];
  o->ss_nc.aggregationLevel8 = s->ncand[3], o->ss_nc.aggregationLevel16 = s->ncand[4];
  x->nrofCandidates = &o->ss_nc;
  o->ss_ty.present = (NR_SearchSpace__searchSpaceType_PR)s->type;
  if (s->type == NR_SearchSpace__searchSpaceType_PR_common) {
    o->ss_common.dci_Format0_0_AndFormat1_0 = s->fmt ? (void *)&o->ss_fmt00 : NULL;
    o->ss_ty.choice.common = &o->ss_common;
  } else {
    o->ss_ue.dci_Formats = s->fmt;
    o->ss_ty.choice.ue_Specific = &o->ss_ue;
  }
  x->searchSpaceType = &o->ss_ty;
}

static void rel_to_stat(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *r, r5c_pcstat_t *s)
{
  memset(s, 0, sizeof(*s));
  s->rnti = r->rnti, s->BWPSize = r->BWPSize, s->BWPStart = r->BWPStart, s->SubcarrierSpacing = r->SubcarrierSpacing;
  memcpy(s->fdr, r->coreset.frequency_domain_resource, 6);
  s->rb_offset = r->coreset.rb_offset, s->StartSymbolBitmap = r->coreset.StartSymbolBitmap, s->duration = r->coreset.duration;
  s->CceRegMappingType = r->coreset.CceRegMappingType, s->RegBundleSize = r->coreset.RegBundleSize;
  s->InterleaverSize = r->coreset.InterleaverSize, s->ShiftIndex = r->coreset.ShiftIndex, s->CoreSetType = r->coreset.CoreSetType;
  s->precoder_granularity = r->coreset.precoder_granularity, s->pdcch_dmrs_scrambling_id = r->coreset.pdcch_dmrs_scrambling_id;
  s->scrambling_rnti = r->coreset.scrambling_rnti, s->num_dci_options = r->num_dci_options;
  for (int i = 0; i < 2; i++)
    s->dci_length[i] = r->dci_length_options[i], s->dci_format[i] = (uint32_t)r->dci_format_options[i], s->ss_type[i] = r->ss_type_options[i];
}

static void nb11_from(const dci_pdu_rel15_t *d, uint8_t *n)
{
  /* r5c_dlcfg_a53.h's order (R5C_NB_*) */
  n[0] = d->carrier_indicator.nbits, n[1] = d->bwp_indicator.nbits, n[2] = d->frequency_domain_assignment.nbits;
  n[3] = d->time_domain_assignment.nbits, n[4] = d->vrb_to_prb_mapping.nbits, n[5] = d->prb_bundling_size_indicator.nbits;
  n[6] = d->rate_matching_indicator.nbits, n[7] = d->zp_csi_rs_trigger.nbits, n[8] = d->mcs2.nbits, n[9] = d->ndi2.nbits;
  n[10] = d->rv2.nbits, n[11] = d->harq_pid.nbits, n[12] = d->dai[0].nbits, n[13] = d->pdsch_to_harq_feedback_timing_indicator.nbits;
  n[14] = d->antenna_ports.nbits, n[15] = d->transmission_configuration_indication.nbits, n[16] = d->srs_request.nbits;
  n[17] = d->cbgti.nbits, n[18] = d->cbgfi.nbits, n[19] = d->dmrs_sequence_initialization.nbits, n[20] = d->reserved.nbits;
}

/* slot 0: the static part does not depend on the slot (only the candidates do, through get_Y: r5c_pdcch.c per slot) */
static int run_cfg(r5t_obj_t *o)
{
  g_in_oai = 1;
  if (setjmp(g_jb)) {
    g_in_oai = 0;
    return -1;
  }
  config_dci_pdu(&o->mac, &o->dlc, TYPE_C_RNTI_, 0, &o->ss);
  g_in_oai = 0;
  return 0;
}

int r5t_compute(const r5t_cfg_t *t, r5c_pccfg_t *pc, r5t_res_t *res)
{
  memset(res, 0, sizeof(*res));
  for (int i = 0; i < pc->n_ss && i < R5C_PC_MAXSS; i++) {
    pc->ss[i].tmpl_ok = 0;
    memset(&pc->ss[i].tmpl, 0, sizeof(pc->ss[i].tmpl));
  }
  int rc = R5T_OK;
  if (t->magic != R5T_MAGIC || t->ver != R5T_VER || t->csum != r5t_cfg_csum(t))
    rc = R5T_E_HDR;
  else if (t->scope)
    rc = R5T_E_SCOPE;
  else if (t->n_ss != pc->n_ss || t->n_ss > R5T_MAXSS || t->n_cs > R5T_MAXCS)
    rc = R5T_E_PC;
  else
    for (int i = 0; i < t->n_ss; i++)
      if (t->ss[i].id != pc->ss[i].id || t->ss[i].cset_id != pc->ss[i].cset_id)
        rc = R5T_E_PC;
  if (rc) {
    pc->scope |= R5T_PCS_TSCOPE;
    pc->csum = r5c_pccfg_csum(pc);
    return rc;
  }
  r5t_obj_t *o = &g_o;
  build(o, t);
  for (int i = 0; i < t->n_ss; i++) {
    build_ss(o, &t->ss[i]);
    fapi_nr_dl_config_request_t *dl = &o->dlc;
    memset(dl, 0, sizeof(*dl));
    memset(o->mac.def_dci_pdu_rel15, 0, sizeof(o->mac.def_dci_pdu_rel15));
    const uint32_t w0 = g_log_w;
    if (run_cfg(o)) {
      res->ss_rc[i] = R5T_SS_ASSERT;
      res->assert_line = (uint32_t)g_assert_line;
      continue;
    }
    const fapi_nr_dl_config_dci_dl_pdu_rel15_t *r = &dl->dl_config_list[0].dci_config_pdu.dci_config_rel15;
    if (!o->mac.mib)
      res->ss_rc[i] = R5T_SS_NOMIB;
    else if (g_log_w != w0)
      res->ss_rc[i] = R5T_SS_MSYM; /* the only LOG_W of config_dci_pdu: "Invalid monitoringSymbolsWithinSlot ... skip" */
    else if (r->num_dci_options == 0) {
      res->ss_rc[i] = R5T_SS_SIZE0; /* returned at "dci_size == 0" before num_dci_options was written: OAI emits no PDU for
                                       this search space -> marked like OAI's other "skip DCI config" case (msym_ok 0) */
      pc->ss[i].msym_ok = 0;
    }
    else {
      res->ss_rc[i] = R5T_SS_TMPL;
      rel_to_stat(r, &pc->ss[i].tmpl);
      pc->ss[i].tmpl_ok = 1;
      res->n_tmpl++;
      if (t->ss[i].type == NR_SearchSpace__searchSpaceType_PR_ue_Specific
          && t->ss[i].fmt == NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_1_And_1_1) {
        nb11_from(&o->mac.def_dci_pdu_rel15[0][NR_DL_DCI_FORMAT_1_1], res->nb11[i]);
        res->nb11_mask |= 1u << i;
      }
    }
  }
  res->log_e = g_log_e, res->log_w = g_log_w;
  for (int i = 0; i < t->n_ss; i++)
    if (res->ss_rc[i] == R5T_SS_ASSERT)
      pc->scope |= R5T_PCS_TSCOPE; /* OAI's UE would exit at the first slot of this search space: nothing issued */
  pc->csum = r5c_pccfg_csum(pc);
  return R5T_OK;
}

long r5t_const(int i)
{
  static const long v[R5T_NCONST] = {
      NR_SearchSpace__searchSpaceType_PR_common, NR_SearchSpace__searchSpaceType_PR_ue_Specific,
      NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_0_And_1_0,
      NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_1_And_1_1,
      NR_ControlResourceSet__cce_REG_MappingType_PR_interleaved, NR_ControlResourceSet__cce_REG_MappingType_PR_nonInterleaved,
      NR_ControlResourceSet__cce_REG_MappingType__interleaved__reg_BundleSize_n6,
      NR_ControlResourceSet__cce_REG_MappingType__interleaved__interleaverSize_n6,
      NR_PDSCH_Config__prb_BundlingType_PR_staticBundling, NR_PDSCH_Config__prb_BundlingType_PR_dynamicBundling,
      NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2, NR_PUSCH_Config__txConfig_codebook, NR_PUSCH_Config__txConfig_nonCodebook,
      NR_PUSCH_Config__resourceAllocation_resourceAllocationType0, NR_PUSCH_Config__transformPrecoder_enabled,
      NR_PUSCH_Config__transformPrecoder_disabled, NR_PUSCH_Config__codebookSubset_partialAndNonCoherent,
      NR_PUSCH_Config__codebookSubset_nonCoherent, NR_PUSCH_Config__ext1__ul_FullPowerTransmission_r16_fullpowerMode1,
      NR_UCI_OnPUSCH__betaOffsets_PR_dynamic, NR_SRS_ResourceSet__usage_codebook, NR_SRS_ResourceSet__usage_nonCodebook,
      NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic, FR2, nrRA_WAIT_RAR, TYPE_C_RNTI_};
  return i >= 0 && i < R5T_NCONST ? v[i] : -999;
}
