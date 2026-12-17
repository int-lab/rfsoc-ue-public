/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_k1.c: HARQ-ACK / PUCCH job of a slot, built from OAI's own code.
 */
#include <setjmp.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "r5c_k1.h"

#define get_FeedbackDisabled r5k_get_FeedbackDisabled
#define get_nrofHARQ_ProcessesForPDSCH r5k_get_nrofHARQ_ProcessesForPDSCH
#define compute_pucch_crc_size r5k_compute_pucch_crc_size
#define get_max_code_rate r5k_get_max_code_rate
#define compute_pucch_prb_size r5k_compute_pucch_prb_size
#define reverse_bits r5k_reverse_bits
#define initial_pucch_resource r5k_initial_pucch_resource
#define nr_ue_harq_dai_cumul r5k_nr_ue_harq_dai_cumul
#define get_initial_pucch_resource r5k_get_initial_pucch_resource
#define nr_ue_configure_pucch r5k_nr_ue_configure_pucch
#define find_pucch_resource_from_list r5k_find_pucch_resource_from_list
#define get_pucch_start_symbol_length r5k_get_pucch_start_symbol_length
#define order_resources r5k_order_resources
#define check_overlapping_resources r5k_check_overlapping_resources
#define multiplex_pucch_resource r5k_multiplex_pucch_resource
#define configure_initial_pucch r5k_configure_initial_pucch
#define get_downlink_ack r5k_get_downlink_ack
#define u7c_pucch r5k_u7c_pucch
#define fkh_f0_mcs r5k_fkh_f0_mcs
#define fkh_f0_lut r5k_fkh_f0_lut
#define fkh_off r5k_fkh_off
#define fkh_uci_check r5k_fkh_uci_check
#define fkh_uci_pack r5k_fkh_uci_pack
#define fkh_cb_begin r5k_fkh_cb_begin
#define fkh_cb_pend r5k_fkh_cb_pend
#define fkh_cb_drop r5k_fkh_cb_drop
#define fkh_cb_end r5k_fkh_cb_end
#define fkh_cb_take r5k_fkh_cb_take

/* ---- LOG / AssertFatal */
static jmp_buf g_jb;
static int g_in_oai, g_assert_line;
static uint32_t g_log_w, g_log_e;
static void r5k_assert(int line)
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
#define AssertFatal(cond, ...) do { if (!(cond)) r5k_assert(__LINE__); } while (0)
#define DevAssert(cond) AssertFatal(cond, "")
#undef assert
#define assert(cond) AssertFatal(cond, "")
/* OAI's verbatim ackfix_maxpos() reads UE_HARQ_ACK_MAXPOS ONCE from the environment. The A53 publishes the value it
  ran with in r5c_ulcfg_t.maxpos; here getenv() returns it as the same decimal string, so ackfix_maxpos latches
  exactly OAI's value at its first call. A later configuration with ANOTHER value is refused (OAI would keep the
  first one too: the environment is per process). */
static char g_maxpos_env[12];      /* "" = unset (OAI: no cap) */
static int g_maxpos_latched = -1;  /* the value of the first applied configuration */
static const char *r5k_getenv_maxpos(void) { return g_maxpos_env[0] ? g_maxpos_env : (const char *)0; }
static int r5k_atoi(const char *s) /* = atoi for "[0-9]*" (the only input is our own string) */
{
  int v = 0;
  while (*s >= '0' && *s <= '9')
    v = v * 10 + (*s++ - '0');
  return v;
}
#define getenv(x) ((char *)r5k_getenv_maxpos())
#define atoi(s) r5k_atoi(s)
/* the F-ACK single-threaded build: fkh_cb_t's mutex is a plain int on the R5 (one thread touches the codebook) */
typedef int r5k_mutex_t;
#define pthread_mutex_t r5k_mutex_t
#define pthread_mutex_lock(m) ((void)(m))
#define pthread_mutex_unlock(m) ((void)(m))

/* ---- basic OAI types */
typedef uint32_t frame_t;
typedef uint32_t slot_t;
typedef uint16_t rnti_t;
#define A_SEQUENCE_OF(T) struct { T **array; int count; int size; }

/* ---- reduced ASN.1 types (members as OAI's generated headers; enum values checked by the host test) */
typedef long NR_PUCCH_ResourceId_t;
typedef long NR_PRB_Id_t;
typedef long NR_PUCCH_MaxCodeRate_t;
enum { NR_PUCCH_MaxCodeRate_zeroDot08 = 0, NR_PUCCH_MaxCodeRate_zeroDot15 = 1, NR_PUCCH_MaxCodeRate_zeroDot25 = 2,
       NR_PUCCH_MaxCodeRate_zeroDot35 = 3, NR_PUCCH_MaxCodeRate_zeroDot45 = 4, NR_PUCCH_MaxCodeRate_zeroDot60 = 5,
       NR_PUCCH_MaxCodeRate_zeroDot80 = 6 };
typedef enum { NR_PUCCH_Resource__format_PR_NOTHING, NR_PUCCH_Resource__format_PR_format0, NR_PUCCH_Resource__format_PR_format1,
               NR_PUCCH_Resource__format_PR_format2, NR_PUCCH_Resource__format_PR_format3, NR_PUCCH_Resource__format_PR_format4
} NR_PUCCH_Resource__format_PR;
enum { NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_semiStatic = 0, NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic = 1 };
typedef struct { long initialCyclicShift, nrofSymbols, startingSymbolIndex; } NR_PUCCH_format0_t;
typedef struct { long initialCyclicShift, nrofSymbols, startingSymbolIndex, timeDomainOCC; } NR_PUCCH_format1_t;
typedef struct { long nrofPRBs, nrofSymbols, startingSymbolIndex; } NR_PUCCH_format2_t;
typedef struct { long nrofPRBs, nrofSymbols, startingSymbolIndex; } NR_PUCCH_format3_t;
typedef struct { long nrofSymbols, occ_Length, occ_Index, startingSymbolIndex; } NR_PUCCH_format4_t;
typedef struct NR_PUCCH_Resource {
  NR_PUCCH_ResourceId_t pucch_ResourceId;
  NR_PRB_Id_t startingPRB;
  long *intraSlotFrequencyHopping;
  NR_PRB_Id_t *secondHopPRB;
  struct {
    NR_PUCCH_Resource__format_PR present;
    union { NR_PUCCH_format0_t *format0; NR_PUCCH_format1_t *format1; NR_PUCCH_format2_t *format2; NR_PUCCH_format3_t *format3;
            NR_PUCCH_format4_t *format4; } choice;
  } format;
} NR_PUCCH_Resource_t;
typedef struct NR_PUCCH_ResourceSet {
  NR_PUCCH_ResourceId_t pucch_ResourceSetId;
  struct { A_SEQUENCE_OF(NR_PUCCH_ResourceId_t) list; } resourceList;
  long *maxPayloadSize;
} NR_PUCCH_ResourceSet_t;
struct NR_PUCCH_Config__resourceSetToAddModList { A_SEQUENCE_OF(NR_PUCCH_ResourceSet_t) list; };
struct NR_PUCCH_Config__resourceToAddModList { A_SEQUENCE_OF(NR_PUCCH_Resource_t) list; };
typedef struct NR_PUCCH_FormatConfig {
  long *interslotFrequencyHopping, *additionalDMRS;
  NR_PUCCH_MaxCodeRate_t *maxCodeRate;
  long *nrofSlots, *pi2BPSK, *simultaneousHARQ_ACK_CSI;
} NR_PUCCH_FormatConfig_t;
struct NR_SetupRelease_PUCCH_FormatConfig { int present; union { void *release; NR_PUCCH_FormatConfig_t *setup; } choice; };
typedef struct NR_PUCCH_Config {
  struct NR_PUCCH_Config__resourceSetToAddModList *resourceSetToAddModList;
  struct NR_PUCCH_Config__resourceToAddModList *resourceToAddModList;
  struct NR_SetupRelease_PUCCH_FormatConfig *format1, *format2, *format3, *format4;
} NR_PUCCH_Config_t;
typedef struct NR_PUCCH_ConfigCommon { long *pucch_ResourceCommon; long pucch_GroupHopping; long *hoppingId; } NR_PUCCH_ConfigCommon_t;
struct NR_DMRS_UplinkConfig__transformPrecodingDisabled { long *scramblingID0; };
typedef struct NR_DMRS_UplinkConfig { struct NR_DMRS_UplinkConfig__transformPrecodingDisabled *transformPrecodingDisabled; } NR_DMRS_UplinkConfig_t;
struct NR_SetupRelease_DMRS_UplinkConfig { int present; union { void *release; NR_DMRS_UplinkConfig_t *setup; } choice; };
typedef struct NR_PUSCH_Config {
  long *dataScramblingIdentityPUSCH;
  struct NR_SetupRelease_DMRS_UplinkConfig *dmrs_UplinkForPUSCH_MappingTypeA, *dmrs_UplinkForPUSCH_MappingTypeB;
} NR_PUSCH_Config_t;
typedef struct { uint8_t *buf; size_t size; int bits_unused; } BIT_STRING_t;
typedef BIT_STRING_t NR_DownlinkHARQ_FeedbackDisabled_r17_t;

/* ---- the verbatim types (macros, FAPI PUCCH PDU, PUCCH_sched_t, NR_UE_DL_HARQ_STATUS_t, the glue's F-ACK / types) */
#include "../oai/oai_k1_types.inc"

/* ---- reduced MAC types */
typedef struct { uint16_t BWPSize, BWPStart; int scs; NR_PUCCH_Config_t *pucch_Config; NR_PUCCH_ConfigCommon_t *pucch_ConfigCommon;
                 NR_PUSCH_Config_t *pusch_Config; } NR_UE_UL_BWP_t;
typedef struct { long *maxNrofCodeWordsScheduledByDCI; } NR_PDSCH_Config_t;
typedef struct { NR_PDSCH_Config_t *pdsch_Config; } NR_UE_DL_BWP_t;
typedef struct {
  void *pdsch_CGB_Transmission;
  long *nrofHARQ_ProcessesForPDSCH;
  NR_DownlinkHARQ_FeedbackDisabled_r17_t *downlinkHARQ_FeedbackDisabled_r17;
  long *nrofHARQ_ProcessesForPDSCH_v1700;
} NR_UE_ServingCell_Info_t;
typedef struct { int sched_frame, sched_slot; fapi_nr_ul_config_pucch_pdu pucch_pdu; } RA_PUCCH_SCHED_t;
typedef enum { UE_NOT_SYNC, UE_NOT_SYNC_RECONF, UE_BARRED, UE_RECEIVING_SIB, UE_IDLE, UE_PERFORMING_RA, UE_CONNECTED,
               UE_DETACHING } NR_UE_L2_STATE_t;
typedef struct {
  NR_UE_L2_STATE_t state;
  long physCellId;
  uint16_t crnti;
  bool harq_ACK_SpatialBundlingPUCCH;
  long pdsch_HARQ_ACK_Codebook;
  NR_UE_ServingCell_Info_t sc_info;
  struct { int numb_slots_frame; } frame_structure;
  NR_UE_UL_BWP_t *current_UL_BWP;
  NR_UE_DL_BWP_t *current_DL_BWP;
  struct { RA_PUCCH_SCHED_t *ra_pucch; } ra;
  NR_UE_DL_HARQ_STATUS_t dl_harq_info[NR_MAX_HARQ_PROCESSES][2];
} NR_UE_MAC_INST_t;
typedef struct { uint8_t pdu_type; fapi_nr_ul_config_pucch_pdu pucch_config_pdu; } fapi_nr_ul_config_request_pdu_t;
#define FAPI_NR_UL_CONFIG_TYPE_PUCCH 0x02
#define free_and_zero(p) do { (p) = NULL; } while (0)
typedef struct { int dummy; } u7c_ctx_t;

void fkh_cb_begin(fkh_cb_t *c, int frame, int slot);
int fkh_cb_pend(fkh_cb_t *c, int frame, int slot, int idx, uint32_t tag, int pdsch_frame, int pdsch_slot, int pid);
void fkh_cb_drop(fkh_cb_t *c, int frame, int slot, int idx);
void fkh_cb_end(fkh_cb_t *c, int frame, int slot, int n_harq, int two_tb);
int fkh_cb_take(fkh_cb_t *c, int frame, int slot, fkh_pend_t *out, int cap, int *n_harq_out);
NR_PUCCH_Resource_t *find_pucch_resource_from_list(struct NR_PUCCH_Config__resourceToAddModList *resourceToAddModList, long resource_id);

/* ---- the occasion's context (one PUCCH occasion at a time; R5 single thread) */
static NR_UE_MAC_INST_t g_mac;
static const r5c_ucipart_t *g_part;
static r5c_k1_out_t *g_out;
static fapi_nr_ul_config_request_pdu_t g_pdu[3];
static int g_npdu, g_refuse;
static fkh_cb_t g_fkcb;
static struct { int frame, slot, n_harq, n_sr, ack, sr, set; } g_f0; /* glue: ue_fab_fack_f0's record (this occasion) */
static struct { int state, occ, frame, slot; uint32_t tag; } g_last[2][NR_MAX_HARQ_PROCESSES]; /* glue: the core's fk_last */
static struct { int valid, cw, pid, frame, slot; uint32_t tag; } g_claim;                        /* glue: t_fk_claim */

/* OAI's UL config list (nr_ue_scheduler.c): one occasion's PUCCH PDUs */
static fapi_nr_ul_config_request_pdu_t *lockGet_ul_config(NR_UE_MAC_INST_t *mac, frame_t frame, int slot, int type)
{
  (void)mac, (void)frame, (void)slot;
  if (g_npdu >= 3)
    return NULL;
  g_pdu[g_npdu].pdu_type = type;
  return &g_pdu[g_npdu++];
}
static void release_ul_config(fapi_nr_ul_config_request_pdu_t *p, bool clear) { (void)p, (void)clear; }
static void remove_ul_config_last_item(fapi_nr_ul_config_request_pdu_t *p) { (void)p; g_npdu--; }
/* UCI on PUSCH: only with a PUSCH that overlaps the PUCCH in time (tested cell: PUCCH at 13, PUSCH to 12 - never); the A53 says
   whether this slot has one (it builds the PUSCH): then the R5 refuses the occasion (the A53 / OAI path) */
static bool schedule_uci_on_pusch(NR_UE_MAC_INST_t *mac, frame_t frame, int slot, PUCCH_sched_t *pucch, NR_UE_UL_BWP_t *bwp)
{
  (void)mac, (void)frame, (void)slot, (void)pucch, (void)bwp;
  return false; /* the occasion is refused below when the A53 marked an overlapping PUSCH */
}
static NR_PUCCH_Resource_t *res_by_id(long id);
/* the A53's inputs (OAI's own functions ran there; their results arrive in r5c_ucipart_t) */
static bool trigger_periodic_scheduling_request(NR_UE_MAC_INST_t *mac, PUCCH_sched_t *pucch, frame_t frame, int slot)
{
  (void)mac, (void)frame, (void)slot;
  if (!g_part->sr_on)
    return false;
  pucch->pucch_resource = res_by_id(g_part->sr_res_id);
  pucch->n_sr = g_part->n_sr;
  pucch->sr_payload = g_part->sr_payload;
  return true;
}
static int nr_get_csi_measurements(NR_UE_MAC_INST_t *mac, frame_t frame, int slot, nfapi_nr_ue_csi_payload_t *csi_payload,
                                   NR_PUCCH_Resource_t **csi_pucch)
{
  (void)mac, (void)frame, (void)slot;
  if (g_part->csi_n <= 0)
    return 0;
  *csi_pucch = res_by_id(g_part->csi_res_id);
  csi_payload->part1_payload = g_part->p1, csi_payload->part2_payload = g_part->p2;
  csi_payload->p1_bits = g_part->p1_bits, csi_payload->p2_bits = g_part->p2_bits;
  return g_part->csi_n;
}
/* PUCCH power: not in the fabric's job (u7c_pucch takes the glue's gain); OAI's value is not computed on the R5 */
static int get_sum_delta_pucch(NR_UE_MAC_INST_t *mac, int slot, frame_t frame) { (void)mac, (void)slot, (void)frame; return 0; }
static int16_t get_pucch_tx_power_ue(NR_UE_MAC_INST_t *mac, int scs, NR_PUCCH_Config_t *pucch_Config, int sum_delta_pucch,
                                     uint8_t format_type, uint16_t nb_of_prbs, uint8_t freq_hop_flag, uint8_t add_dmrs_flag,
                                     uint8_t nb_symb_pucch, int subframe_number, int O_uci, uint16_t start_prb)
{
  return 0;
}
/* glue: the F-ACK hooks of OAI's MAC (executables/ue_fab.c ue_fab_fack_cb_* / ue_fab_fack_f0), F-ACK in force */
static void ue_fab_fack_cb_begin(int frame, int slot) { g_claim.valid = 0; fkh_cb_begin(&g_fkcb, frame, slot); }
static int ue_fab_fack_cb_claim(int frame, int slot, int cw, int pid, int *ack)
{
  (void)ack;
  g_claim.valid = 0;
  if (cw < 0 || cw > 1 || pid < 0 || pid >= NR_MAX_HARQ_PROCESSES)
    return 0;
  /* ue_fab_fack_lookup: the newest F-ACK TB of this process for exactly this occasion */
  const int occ = (((int)frame & 1023) * 20 + slot) % (1024 * 20);
  if (!g_last[cw][pid].state || g_last[cw][pid].occ != occ)
    return 0;
  g_claim.valid = 1, g_claim.cw = cw, g_claim.pid = pid, g_claim.frame = g_last[cw][pid].frame, g_claim.slot = g_last[cw][pid].slot;
  g_claim.tag = g_last[cw][pid].tag;
  return 1;
}
static void ue_fab_fack_cb_pos(int frame, int slot, int idx)
{
  if (!g_claim.valid)
    return;
  g_claim.valid = 0;
  fkh_cb_pend(&g_fkcb, frame, slot, idx, g_claim.tag, g_claim.frame, g_claim.slot, g_claim.pid);
}
static void ue_fab_fack_cb_drop(int frame, int slot, int idx) { g_claim.valid = 0; fkh_cb_drop(&g_fkcb, frame, slot, idx); }
static void ue_fab_fack_cb_end(int frame, int slot, int n_harq, int two_tb)
{
  g_claim.valid = 0;
  fkh_cb_end(&g_fkcb, frame, slot, n_harq, two_tb);
}
static void ue_fab_fack_f0(int frame, int slot, int n_harq, int n_sr, int ack_payload, int sr_payload)
{
  g_f0.frame = frame & 1023, g_f0.slot = slot, g_f0.n_harq = n_harq, g_f0.n_sr = n_sr, g_f0.ack = ack_payload, g_f0.sr = sr_payload;
  g_f0.set = 1;
}
#define ue_fab_b6d_dci ((void (*)(int, int, int, int, int))0) /* the K1/K2 split: off (a K1 < rx2tx DCI is OAI's own rule here) */

/* ---- the verbatim code */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#include "../oai/oai_k1_code.inc"
#pragma GCC diagnostic pop

/* ---- the configuration -> a reduced MAC instance */
static struct {
  NR_UE_UL_BWP_t ul;
  NR_UE_DL_BWP_t dl;
  NR_PDSCH_Config_t pdsch;
  long maxcw, nharq, nharq17, res_common, hopping_id, pusch_scr, scrA, scrB;
  NR_DownlinkHARQ_FeedbackDisabled_r17_t fbdis;
  uint8_t fbdis_buf[4];
  NR_PUCCH_ConfigCommon_t pcc;
  NR_PUSCH_Config_t pusch;
  struct NR_SetupRelease_DMRS_UplinkConfig srA, srB;
  NR_DMRS_UplinkConfig_t dA, dB;
  struct NR_DMRS_UplinkConfig__transformPrecodingDisabled tA, tB;
  NR_PUCCH_Config_t pc;
  struct NR_PUCCH_Config__resourceSetToAddModList rsl;
  struct NR_PUCCH_Config__resourceToAddModList rl;
  NR_PUCCH_ResourceSet_t set[R5C_UL_NSET];
  NR_PUCCH_ResourceSet_t *pset[R5C_UL_NSET];
  long set_ids[R5C_UL_NSET][R5C_UL_SETN], *pset_ids[R5C_UL_NSET][R5C_UL_SETN], set_maxp[R5C_UL_NSET];
  NR_PUCCH_Resource_t res[R5C_UL_NRES];
  NR_PUCCH_Resource_t *pres[R5C_UL_NRES];
  long res_hop[R5C_UL_NRES], res_shop[R5C_UL_NRES];
  union { NR_PUCCH_format0_t f0; NR_PUCCH_format1_t f1; NR_PUCCH_format2_t f2; NR_PUCCH_format3_t f3; NR_PUCCH_format4_t f4; } fmt[R5C_UL_NRES];
  struct NR_SetupRelease_PUCCH_FormatConfig fsr[4];
  NR_PUCCH_FormatConfig_t fcfg[4];
  long fval[4][6];
  int ok;
} g;
static NR_PUCCH_Resource_t *res_by_id(long id) /* OAI's find_pucch_resource_from_list on the rebuilt list (NULL: OAI asserts) */
{
  NR_PUCCH_Resource_t *r = g.pc.resourceToAddModList ? find_pucch_resource_from_list(g.pc.resourceToAddModList, id) : NULL;
  AssertFatal(r != NULL, "Couldn't find PUCCH Resource ID\n");
  return r;
}
static long *opt(long *slot, int v) { if (v < 0) return NULL; *slot = v; return slot; }

int r5c_k1_apply_cfg(const r5c_ulcfg_t *c)
{
  g.ok = 0;
  if (!r5c_ulcfg_ok(c))
    return R5C_UL_NO_BWP;
  if (c->refuse)
    return c->refuse;
  if (c->nres > R5C_UL_NRES || c->nsets > R5C_UL_NSET)
    return R5C_UL_RES;
  if (c->maxpos < 0 || c->maxpos > 1000 || (g_maxpos_latched >= 0 && c->maxpos != g_maxpos_latched))
    return R5C_UL_CODEBOOK; /* another value = refused */
  NR_UE_MAC_INST_t *m = &g_mac;
  NR_UE_DL_HARQ_STATUS_t keep_h[NR_MAX_HARQ_PROCESSES][2];
  memcpy(keep_h, m->dl_harq_info, sizeof(keep_h)); /* the HARQ-ACK table survives a configuration change (as OAI's) */
  memset(m, 0, sizeof(*m));
  memset(&g, 0, sizeof(g));
  memcpy(m->dl_harq_info, keep_h, sizeof(keep_h));
  m->state = (NR_UE_L2_STATE_t)c->state;
  m->physCellId = c->pci;
  m->crnti = c->crnti;
  m->harq_ACK_SpatialBundlingPUCCH = c->spatial_bundling;
  m->pdsch_HARQ_ACK_Codebook = c->codebook;
  m->frame_structure.numb_slots_frame = c->spf;
  m->sc_info.pdsch_CGB_Transmission = c->cbg ? (void *)&g : NULL;
  m->sc_info.nrofHARQ_ProcessesForPDSCH = opt(&g.nharq, c->nharq_ie);
  m->sc_info.nrofHARQ_ProcessesForPDSCH_v1700 = opt(&g.nharq17, c->nharq_v1700);
  if (c->fbdis_present) {
    memcpy(g.fbdis_buf, c->fbdis, 4);
    g.fbdis.buf = g.fbdis_buf, g.fbdis.size = 4;
    m->sc_info.downlinkHARQ_FeedbackDisabled_r17 = &g.fbdis;
  }
  g.pdsch.maxNrofCodeWordsScheduledByDCI = opt(&g.maxcw, c->max_cw);
  g.dl.pdsch_Config = &g.pdsch;
  m->current_DL_BWP = &g.dl;
  g.ul.BWPSize = c->ul_bwp_size, g.ul.BWPStart = c->ul_bwp_start, g.ul.scs = c->ul_scs;
  g.pcc.pucch_ResourceCommon = opt(&g.res_common, c->res_common);
  g.pcc.pucch_GroupHopping = c->group_hop;
  g.pcc.hoppingId = opt(&g.hopping_id, c->hopping_id);
  g.ul.pucch_ConfigCommon = &g.pcc;
  if (c->has_pusch_cfg) {
    g.pusch.dataScramblingIdentityPUSCH = opt(&g.pusch_scr, c->pusch_data_scr);
    if (c->dmrs_a_present) {
      g.srA.choice.setup = &g.dA;
      if (c->dmrs_a_tpd) g.dA.transformPrecodingDisabled = &g.tA, g.tA.scramblingID0 = opt(&g.scrA, c->dmrs_a_scr0);
      g.pusch.dmrs_UplinkForPUSCH_MappingTypeA = &g.srA;
    }
    if (c->dmrs_b_present) {
      g.srB.choice.setup = &g.dB;
      if (c->dmrs_b_tpd) g.dB.transformPrecodingDisabled = &g.tB, g.tB.scramblingID0 = opt(&g.scrB, c->dmrs_b_scr0);
      g.pusch.dmrs_UplinkForPUSCH_MappingTypeB = &g.srB;
    }
    g.ul.pusch_Config = &g.pusch;
  }
  if (c->has_pucch_cfg) {
    for (int i = 0; i < c->nres; i++) {
      const r5c_ulres_t *s = &c->res[i];
      NR_PUCCH_Resource_t *r = &g.res[i];
      r->pucch_ResourceId = s->id, r->startingPRB = s->start_prb;
      r->intraSlotFrequencyHopping = s->intra_hop ? opt(&g.res_hop[i], 0) : NULL;
      r->secondHopPRB = opt(&g.res_shop[i], s->second_hop);
      r->format.present = (NR_PUCCH_Resource__format_PR)s->fmt;
      switch (s->fmt) {
        case 1: g.fmt[i].f0 = (NR_PUCCH_format0_t){s->ics, s->nsym, s->s0}; r->format.choice.format0 = &g.fmt[i].f0; break;
        case 2: g.fmt[i].f1 = (NR_PUCCH_format1_t){s->ics, s->nsym, s->s0, s->occ}; r->format.choice.format1 = &g.fmt[i].f1; break;
        case 3: g.fmt[i].f2 = (NR_PUCCH_format2_t){s->nprb, s->nsym, s->s0}; r->format.choice.format2 = &g.fmt[i].f2; break;
        case 4: g.fmt[i].f3 = (NR_PUCCH_format3_t){s->nprb, s->nsym, s->s0}; r->format.choice.format3 = &g.fmt[i].f3; break;
        case 5: g.fmt[i].f4 = (NR_PUCCH_format4_t){s->nsym, s->occ_len, s->occ_idx, s->s0}; r->format.choice.format4 = &g.fmt[i].f4; break;
        default: return R5C_UL_RES;
      }
      g.pres[i] = r;
    }
    g.rl.list.array = g.pres, g.rl.list.count = g.rl.list.size = c->nres;
    g.pc.resourceToAddModList = &g.rl;
    if (c->has_sets) {
      for (int i = 0; i < c->nsets; i++) {
        const r5c_ulset_t *s = &c->set[i];
        if (s->n > R5C_UL_SETN)
          return R5C_UL_SET;
        g.set[i].pucch_ResourceSetId = s->set_id;
        g.set[i].maxPayloadSize = opt(&g.set_maxp[i], s->max_payload);
        for (int k = 0; k < s->n; k++)
          g.set_ids[i][k] = s->res_id[k], g.pset_ids[i][k] = &g.set_ids[i][k];
        g.set[i].resourceList.list.array = g.pset_ids[i], g.set[i].resourceList.list.count = g.set[i].resourceList.list.size = s->n;
        g.pset[i] = &g.set[i];
      }
      g.rsl.list.array = g.pset, g.rsl.list.count = g.rsl.list.size = c->nsets;
      g.pc.resourceSetToAddModList = &g.rsl;
    }
    struct NR_SetupRelease_PUCCH_FormatConfig **fp[4] = {&g.pc.format1, &g.pc.format2, &g.pc.format3, &g.pc.format4};
    for (int k = 0; k < 4; k++) {
      const r5c_ulfmt_t *f = &c->fmt[k];
      if (!f->present)
        continue;
      NR_PUCCH_FormatConfig_t *x = &g.fcfg[k];
      x->maxCodeRate = opt(&g.fval[k][0], f->max_code_rate);
      x->simultaneousHARQ_ACK_CSI = opt(&g.fval[k][1], f->simul_csi);
      x->additionalDMRS = opt(&g.fval[k][2], f->add_dmrs);
      x->pi2BPSK = opt(&g.fval[k][3], f->pi2bpsk);
      x->interslotFrequencyHopping = opt(&g.fval[k][4], f->inter_hop);
      x->nrofSlots = opt(&g.fval[k][5], f->nrof_slots);
      g.fsr[k].present = 2, g.fsr[k].choice.setup = x;
      *fp[k] = &g.fsr[k];
    }
    g.ul.pucch_Config = &g.pc;
  }
  m->current_UL_BWP = &g.ul;
  if (g_maxpos_latched < 0) { /* OAI's UE_HARQ_ACK_MAXPOS, as the decimal string its getenv would return */
    g_maxpos_latched = c->maxpos;
    char t[12];
    int n = 0, v = c->maxpos;
    do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v && n < 11);
    for (int i = 0; i < n; i++) g_maxpos_env[i] = t[n - 1 - i];
    g_maxpos_env[n] = 0;
    if (!c->maxpos) g_maxpos_env[0] = 0; /* 0 = unset (OAI: x = 0 -> no cap either way) */
  }
  g.ok = 1;
  return 0;
}

void r5c_k1_flush(void)
{
  memset(g_mac.dl_harq_info, 0, sizeof(g_mac.dl_harq_info));
  memset(g_last, 0, sizeof(g_last));
  memset(&g_fkcb, 0, sizeof(g_fkcb));
}

int r5c_k1_dl(int frame, int slot, int pid, int cw, const r5c_k1_dci_t *d, uint32_t tag)
{
  if (!g.ok)
    return R5C_K1_NO_CFG;
  if (pid < 0 || pid >= NR_MAX_HARQ_PROCESSES || cw < 0 || cw > 1)
    return R5C_K1_REFUSE;
  g_in_oai = 1;
  if (setjmp(g_jb)) {
    g_in_oai = 0;
    return R5C_K1_ASSERT;
  }
  set_harq_status(&g_mac, (uint8_t)d->pri, (uint8_t)pid, cw, (int8_t)d->tpc, (uint16_t)d->k1, (uint8_t)d->dai, d->n_cce, d->N_cce,
                  (frame_t)frame, slot);
  g_in_oai = 0;
  /* glue: the core registers the F-ACK TB of this process for its occasion (fk_last, epoch 0 here) */
  const NR_UE_DL_HARQ_STATUS_t *h = &g_mac.dl_harq_info[pid][cw];
  g_last[cw][pid].state = tag ? 1 : 0;
  g_last[cw][pid].occ = (((int)h->ul_frame & 1023) * 20 + h->ul_slot) % (1024 * 20);
  g_last[cw][pid].frame = frame & 1023, g_last[cw][pid].slot = slot, g_last[cw][pid].tag = tag;
  return 0;
}

static void flat(const fapi_nr_ul_config_pucch_pdu *p, r5c_pucch_t *o)
{
  memset(o, 0, sizeof(*o));
#define R5C_K1_CP(f) o->f = p->f;
  R5C_PUCCH_FIELDS(R5C_K1_CP)
  o->payload = p->payload;
}

int r5c_k1_occasion(const r5c_ucipart_t *a, r5c_k1_out_t *o)
{
  memset(o, 0, sizeof(*o));
  if (!g.ok)
    return o->rc = R5C_K1_NO_CFG;
  const int frame = a->frame, slot = a->slot;
  g_part = a, g_out = o, g_npdu = 0, g_refuse = 0, g_f0.set = 0;
  memset(g_pdu, 0, sizeof(g_pdu));
  g_log_w = g_log_e = 0;
  g_in_oai = 1;
  if (setjmp(g_jb)) {
    g_in_oai = 0;
    o->assert_line = g_assert_line, o->log_w = g_log_w, o->log_e = g_log_e;
    return o->rc = R5C_K1_ASSERT;
  }
  if (g_mac.ra.ra_pucch)
    g_refuse |= R5C_K1_RF_RAPUCCH;
  /* UB guard: OAI's merge_harq_with_csi indexes the resource list of the set it picks (by O_UCI) with the PRI and the
    set list with that set id, neither checked (an out-of-range PRI / a missing set = out-of-bounds read in OAI). A
    gNB never sends such a PRI. The R5 refuses the occasion before running OAI's code when an entry of this
    occasion has a PRI beyond any set, or when CSI could be merged and set 1 is missing */
  if (g.pc.resourceSetToAddModList) {
    const int occ_now = ((int)(frame & 1023)) * g_mac.frame_structure.numb_slots_frame + slot;
    for (int p = 0; p < NR_MAX_HARQ_PROCESSES; p++)
      for (int cw = 0; cw < 2; cw++) {
        const NR_UE_DL_HARQ_STATUS_t *h = &g_mac.dl_harq_info[p][cw];
        if (!h->active || h->fb_done || ((int)h->ul_frame * g_mac.frame_structure.numb_slots_frame + h->ul_slot) != occ_now)
          continue;
        for (int k = 0; k < g.rsl.list.count; k++)
          if (h->pucch_resource_indicator >= g.rsl.list.array[k]->resourceList.list.count)
            g_refuse |= R5C_K1_RF_PRI;
        const int nset = g.rsl.list.count;
        if (a->csi_n > 0 && (nset < 2 || g.rsl.list.array[nset - 1]->maxPayloadSize))
          g_refuse |= R5C_K1_RF_PRI; /* find_pucch_resource_set could return a set index >= the list count (OAI gNB: no maxPayloadSize) */
      }
    if (g_refuse & R5C_K1_RF_PRI) {
      g_in_oai = 0;
      o->refuse = g_refuse;
      return o->rc = R5C_K1_REFUSE;
    }
  }
  nr_ue_pucch_scheduler(&g_mac, (frame_t)frame, slot);
  g_in_oai = 0;
  o->log_w = g_log_w, o->log_e = g_log_e;
  o->n_pdu = g_npdu;
  for (int i = 0; i < g_npdu; i++)
    flat(&g_pdu[i].pucch_config_pdu, &o->pdu[i]);
  /* glue: fack_p10's UCI_JOB assembly (executables/ue_fab.c) for the slot's PUCCH */
  fkh_pend_t pend[FKH_NPEND];
  int n_harq = 0;
  const int np = fkh_cb_take(&g_fkcb, frame, slot, pend, FKH_NPEND, &n_harq);
  o->n_harq = n_harq, o->n_pend = np;
  if (g_part->pusch_overlap && g_npdu)
    g_refuse |= R5C_K1_RF_PUSCH;
  if (g_refuse) {
    o->refuse = g_refuse;
    return o->rc = R5C_K1_REFUSE;
  }
  if (g_npdu == 0)
    return o->rc = R5C_K1_NONE;
  if (g_npdu > 1) { /* a second PUCCH: never in the tested cell; the glue leaves it in the main job (refused there) */
    o->refuse = R5C_K1_RF_NPDU;
    return o->rc = R5C_K1_REFUSE;
  }
  const fapi_nr_ul_config_pucch_pdu pc = g_pdu[0].pucch_config_pdu;
  fkh_uci_t u;
  memset(&u, 0, sizeof(u));
  const u7c_opt_t uo = {.gain = (uint16_t)a->gain};
  int fr = 0;
  if (u7c_pucch(NULL, &pc, &uo, slot, u.w, &fr) || fr) {
    o->refuse = R5C_K1_RF_U7C;
    return o->rc = R5C_K1_REFUSE;
  }
  u.frame = frame & 1023, u.slot = slot, u.s_b = pc.start_symbol_index;
  u.seq = (int)(a->seq & 0xFFFF);
  u.off = fkh_off(u.s_b, a->nta, a->ta, (double)a->fs_hz);
  if (pc.format_type == 0) {
    if (!g_f0.set || g_f0.frame != (frame & 1023) || g_f0.slot != slot || fkh_f0_mcs(g_f0.n_harq, g_f0.n_sr, g_f0.ack, g_f0.sr) != pc.mcs) {
      o->refuse = R5C_K1_RF_F0;
      return o->rc = R5C_K1_REFUSE;
    }
    u.lut = fkh_f0_lut(g_f0.n_harq, g_f0.n_sr, g_f0.sr);
    u.w[1] = (u.w[1] & ~0xFFFFFFFFull) | (uint32_t)g_f0.ack;
    /* glue: fack_f0_nbit_fix: an F0 n_bit > 2 can only be stale PDU memory in OAI (its dedicated-F0 branch never writes
      n_bit): cleared to 0. The R5's PDU memory is fresh per occasion (n_bit 0), so this never fires here */
    if (((u.w[0] >> 29) & 0x1F) > 2)
      u.w[0] &= ~(0x1Full << 29);
  }
  for (int i = 0; i < np && u.nb < FKH_NB; i++)
    u.b[u.nb++] = (fkh_bind_t){.tag = pend[i].tag, .frame = pend[i].frame, .slot = pend[i].slot, .pid = pend[i].pid & 31,
                               .pos = fkh_pos(n_harq, pend[i].idx), .src = FKH_SRC_BOUND};
  const int nw = fkh_uci_pack(&u, o->w, 13, 61440);
  if (nw <= 0) {
    o->refuse = R5C_K1_RF_FKH;
    return o->rc = R5C_K1_REFUSE;
  }
  o->nw = nw;
  return o->rc = R5C_K1_UCI;
}

void r5c_k1_harq(int pid, int cw, int32_t v[12])
{
  const NR_UE_DL_HARQ_STATUS_t *h = &g_mac.dl_harq_info[pid][cw];
  v[0] = h->active, v[1] = h->ack_received, v[2] = h->pucch_resource_indicator, v[3] = h->pucch_ResourceCommon;
  v[4] = (int32_t)h->ul_frame, v[5] = h->ul_slot, v[6] = h->n_CCE, v[7] = h->N_CCE, v[8] = h->dai_cumul, v[9] = h->fb_done;
  v[10] = h->dai_conflict | (h->dci_abs_slot << 1), v[11] = h->delta_pucch;
}

const char *const r5c_k1_const_names[] = {"NR_PUCCH_MaxCodeRate_zeroDot80", "NR_PUCCH_Resource__format_PR_format4",
                                          "NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic", "UE_CONNECTED",
                                          "FAPI_NR_UL_CONFIG_TYPE_PUCCH", "NR_MAX_HARQ_PROCESSES", "MAX_FRAME_NUMBER", NULL};
int r5c_k1_consts(long *v, int n)
{
  const long x[] = {NR_PUCCH_MaxCodeRate_zeroDot80, NR_PUCCH_Resource__format_PR_format4,
                    NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic, UE_CONNECTED, FAPI_NR_UL_CONFIG_TYPE_PUCCH,
                    NR_MAX_HARQ_PROCESSES, MAX_FRAME_NUMBER};
  const int k = (int)(sizeof x / sizeof x[0]);
  for (int i = 0; i < k && i < n; i++)
    v[i] = x[i];
  return k;
}
