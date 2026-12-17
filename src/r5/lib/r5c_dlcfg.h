/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_dlcfg.h: The downlink configuration record that the A53 publishes to the R5.
 */
/* Plain fixed-width C (A53 LP64 = R5 ILP32 = x86 LP64: every member is naturally aligned, no pointers, no enums, no
 * long): the SAME bytes on all three; static-asserted below. Each member names the OAI expression it holds
 * (r5c_dlcfg_a53.h is the only writer); "has_*" = the ASN.1 OPTIONAL pointer was non-NULL. Nothing here is
 * interpreted by the R5 beyond rebuilding the few OAI objects OAI's own DCI code reads: r5c_dci.c.
 *
 * Out of scope of version 1 (the R5 refuses the DCI, counted, the A53 path stays): DCIs in a slot with CSI-RS rate matching
 * (csi_rm_*), PTRS (dmrs*.has_ptrs), HARQ feedback disabled r17, NTN, two codewords (maxcw = n2), RBG
 * type 0 / dynamic switch (handled: type 0; dynamic switch = OAI asserts), BWP switching (bwp_indicator != 0 -> OAI's check). */
#ifndef R5C_DLCFG_H
#define R5C_DLCFG_H
#include <stdint.h>
#include <stddef.h>

#define R5C_DLCFG_MAGIC 0x47464344u /* 'DCFG' */
#define R5C_DLCFG_VER 2u     /* the CSI-RS resources (rate matching) and the cell (SSB view) */
#define R5C_DLCFG_V1_SIZE 780u /* ver-1 records: r5c_dlcfg_upgrade_v1 */
#define R5C_TDA_MAX 16
#define R5C_K1_MAX 8
#define R5C_PUCCH_SETS 4
#define R5C_SLOTS 20 /* mu 1: def_dci_pdu_rel15[slot][format] per slot of the frame */
#define R5C_CSI_RM_MAX 8
#define R5C_CSI_RES_MAX 8 /* NZP (csi_MeasConfig) and ZP (pdsch_Config) resources each; more -> R5C_CFG_LIST */
#define R5C_SSB_MAX 64

/* the dci_pdu_rel15_t field widths extract_11_c_rnti / extract_10_c_rnti read (nbits), in this order */
enum { R5C_NB_CARRIER = 0, R5C_NB_BWP, R5C_NB_FDRA, R5C_NB_TDRA, R5C_NB_VRB, R5C_NB_PRBB, R5C_NB_RMI, R5C_NB_ZP, R5C_NB_MCS2,
       R5C_NB_NDI2, R5C_NB_RV2, R5C_NB_HARQ, R5C_NB_DAI0, R5C_NB_K1, R5C_NB_ANT, R5C_NB_TCI, R5C_NB_SRS, R5C_NB_CBGTI, R5C_NB_CBGFI,
       R5C_NB_DMRSI, R5C_NB_RESERVED, R5C_NB_N = 24 };

typedef struct {
  uint8_t present;          /* dmrs_DownlinkForPDSCH_MappingType{A,B} != NULL (OAI reads ->choice.setup without the present check) */
  uint8_t setup;            /* ->present == NR_SetupRelease_DMRS_DownlinkConfig_PR_setup (fill_dmrs_mask's check) */
  uint8_t has_type;         /* dmrs_Type != NULL (= type 2) */
  uint8_t type;             /* *dmrs_Type */
  uint8_t has_addpos;       /* dmrs_AdditionalPosition != NULL */
  uint8_t addpos;           /* *dmrs_AdditionalPosition (ASN enum: 0 pos0, 1 pos1, 2 pos3) */
  uint8_t has_maxlen;       /* maxLength != NULL (= len2) */
  uint8_t maxlen;
  uint8_t has_scr0, has_scr1, has_ptrs, pad0;
  uint16_t scr0, scr1;      /* *scramblingID0 / *scramblingID1 */
} r5c_dmrs_cfg_t;           /* 16 B */

typedef struct {
  uint8_t has_k0, k0;       /* k0 OPTIONAL */
  uint8_t mapping;          /* mappingType (ASN: 0 typeA, 1 typeB) */
  uint8_t sliv;             /* startSymbolAndLength (0..127) */
} r5c_tda_t;

/* one CSI-RS resource exactly as RRC gives it (the ASN.1 members OAI's configure_ratematching_csi / csi_period_offset
  / configure_csi_resource_mapping read); the R5 rebuilds the ASN.1 object and runs OAI's own code on it */
typedef struct {
  uint16_t id;              /* zp_CSI_RS_ResourceId (ZP) / nzp_CSI_RS_ResourceId (NZP) */
  uint8_t has_po;           /* periodicityAndOffset != NULL */
  uint8_t po_present;       /* ->present (NR_CSI_ResourcePeriodicityAndOffset_PR_*) */
  uint16_t po_value;        /* ->choice.slotsN */
  uint8_t fda_present;      /* resourceMapping.frequencyDomainAllocation.present (PR_row1 / row2 / row4 / other) */
  uint8_t fda_size;         /* that BIT STRING's size (bytes, <= 2 kept; OAI reads buf[0] and, for row2, buf[1]) */
  uint8_t fda_buf[2];
  uint8_t nrofPorts, first_sym;        /* nrofPorts, firstOFDMSymbolInTimeDomain */
  uint8_t has_first_sym2, first_sym2;  /* firstOFDMSymbolInTimeDomain2 OPTIONAL */
  uint8_t cdm_type, density_present;   /* cdm_Type, density.present */
  uint8_t density_dot5, pad0;          /* density.choice.dot5 */
  uint16_t startingRB, nrofRBs;        /* freqBand */
} r5c_csi_res_t;            /* 22 B */

typedef struct {
  uint32_t magic, ver, size, gen; /* gen: the A53's config generation (CFG_ACTIVE / RECLOG CFG order) */
  uint32_t csum;                  /* word FNV-1a over the struct with csum = 0 (r5c_dlcfg_csum) */
  uint16_t crnti;                 /* mac->crnti */
  uint16_t physCellId;            /* mac->physCellId */
  uint16_t ra_rnti, ra_t_crnti, ra_msgb_rnti; /* mac->ra.{ra_rnti, t_crnti, MsgB_rnti} (get_rnti_type) */
  uint8_t ra_state;               /* mac->ra.ra_state */
  uint8_t dmrs_TypeA_Position;    /* mac->dmrs_TypeA_Position */
  uint8_t numb_slots_frame;       /* mac->frame_structure.numb_slots_frame */
  uint8_t has_dl_bwp;             /* mac->current_DL_BWP != NULL */
  uint8_t scs;                    /* current_DL_BWP->scs */
  uint8_t has_cp;
  uint16_t BWPSize, BWPStart;     /* current_DL_BWP->BWPSize / BWPStart */
  /* pdsch_Config (current_DL_BWP->pdsch_Config) */
  uint8_t has_pdsch;              /* != NULL */
  uint8_t ra_type;                /* resourceAllocation (0 type0, 1 type1, 2 dynamicSwitch) */
  uint8_t rbg_size;               /* rbg_Size (0 config1, 1 config2) */
  uint8_t has_vrb_il, vrb_il;     /* vrb_ToPRB_Interleaver */
  uint8_t has_data_scr;           /* dataScramblingIdentityPDSCH */
  uint16_t data_scr;
  uint8_t has_maxcw, maxcw;       /* maxNrofCodeWordsScheduledByDCI */
  uint8_t has_mcs_table, mcs_table; /* mcs_Table (0 qam256, 1 qam64LowSE) */
  r5c_dmrs_cfg_t dmrsA, dmrsB;
  uint8_t has_tda_ded;            /* pdsch_TimeDomainAllocationList != NULL (its choice.setup is the list) */
  uint8_t n_tda_ded;
  uint8_t has_tda_common;         /* current_DL_BWP->tdaList_Common != NULL */
  uint8_t n_tda_common;
  r5c_tda_t tda_ded[R5C_TDA_MAX];
  r5c_tda_t tda_common[R5C_TDA_MAX];
  uint8_t zp_rm;                  /* pdsch_Config->zp_CSI_RS_ResourceToAddModList != NULL (rate matching: v1 refuses) */
  uint8_t nzp_rm;                 /* sc_info.csi_MeasConfig->nzp_CSI_RS_ResourceToAddModList has a periodic resource */
  /* serving cell (mac->sc_info) */
  uint8_t has_xoh, xoh;           /* xOverhead_PDSCH */
  uint8_t has_maxmimo, maxmimo;   /* maxMIMO_Layers_PDSCH */
  uint8_t uecap_maxmimo;          /* mac->uecap_maxMIMO_PDSCH_layers */
  uint8_t fb_disabled;            /* downlinkHARQ_FeedbackDisabled_r17 != NULL (v1 refuses) */
  uint16_t dl_bw_tbslbrm;         /* sc_info.dl_bw_tbslbrm */
  /* UL BWP PUCCH (dl_11's PRI sanity check + K1) */
  uint8_t has_pucch;              /* current_UL_BWP && current_UL_BWP->pucch_Config */
  uint8_t pucch_nsets;            /* resourceSetToAddModList->list.count (<= 4) */
  uint8_t pucch_set_n[R5C_PUCCH_SETS]; /* ->list.array[i]->resourceList.list.count */
  uint8_t n_k1;                   /* dl_DataToUL_ACK->list.count (<= 8) */
  uint8_t k1[R5C_K1_MAX];         /* *dl_DataToUL_ACK->list.array[i] */
  uint8_t k1_floor;               /* nr_ue_k1_floor(mac, scs) = rx2tx - the K1/K2 split relief: OAI asserts on a smaller K1 */
  uint8_t ntn_koffset;            /* GET_NTN_UE_K_OFFSET(...) (v1: must be 0) */
  /* DCI field widths: def_dci_pdu_rel15[slot][NR_DL_DCI_FORMAT_1_1].<field>.nbits (R5C_NB_*), per slot of the frame (OAI
     fills them only for slots with a monitored search space: an all-zero row = OAI has no 1_1 sizes for that slot) */
  uint8_t nb11[R5C_SLOTS][R5C_NB_N];
  uint8_t nb11_valid[R5C_SLOTS];  /* the row was filled (harq_pid width != 0: OAI configured 1_1 for that slot) */
  /* CSI-RS rate matching (configure_ratematching_csi): the periodic NZP resources of sc_info.csi_MeasConfig and the ZP resources
     of pdsch_Config, as OAI's csi_period_offset gives them; v1 refuses a DCI in a slot where (frame * spf + slot - offset) %
     period == 0 for any of them (OAI rate-matches around them there; the R5 v1 does not build csiRsForRateMatching) */
  uint8_t n_csi_rm;               /* entries used (<= R5C_CSI_RM_MAX); 255 = more than fit (v1 refuses everything) */
  uint8_t nb11_uni;               /* 1 = OAI's DCI 1_1 widths are the same in every monitored slot (every USS with formats 0-1-And-1-1 of the BWP has a
       CORESET with the same tci-PresentInDCI; the TDRA width of a USS never depends
       on the CORESET): a row OAI cleared after its DCI (NR_IF_Module.c:302) takes the
       filled one. 0 = per-slot rows only (older A53 builds wrote 0 here) */
  uint16_t csi_rm_period[R5C_CSI_RM_MAX], csi_rm_offset[R5C_CSI_RM_MAX];
  uint16_t mac_applies;           /* OAI MAC configuration applies seen by the A53 (ue_fab_c6_maccfg), mod 2^16: equal in two generations whose other
       bytes are equal = the same MAC config (the R5 keeps the 1_1 width rows it
       knows) */
  /* ---- ver 2: CSI-RS rate matching from the RRC configuration (OAI's configure_ratematching_csi runs on the R5) and
    the cell the rectangles need (u5_rect's SSB view). Ver-1 records upgrade with has_csi_map = has_cell = 0. */
  uint8_t has_csi_map;            /* 1: the members below were filled */
  uint8_t has_meas_nzp;           /* sc_info.csi_MeasConfig && ->nzp_CSI_RS_ResourceToAddModList */
  uint8_t n_nzp;                  /* its count (every resource, OAI's loop skips the ones without periodicityAndOffset) */
  uint8_t has_zp_list;            /* pdsch_Config->zp_CSI_RS_ResourceToAddModList != NULL */
  uint8_t n_zp;                   /* its count */
  uint8_t has_zp_set;             /* pdsch_Config->p_ZP_CSI_RS_ResourceSet != NULL */
  uint8_t zp_set_setup;           /* ->choice.setup != NULL (the union pointer, as OAI checks it) */
  uint8_t n_zp_set;               /* ->choice.setup->zp_CSI_RS_ResourceIdList.list.count */
  uint8_t zp_set_id[R5C_CSI_RES_MAX];
  r5c_csi_res_t nzp[R5C_CSI_RES_MAX], zp[R5C_CSI_RES_MAX];
  /* the cell (the glue's g_cell: fft, u5r_ssb_t from CONFIG.request; u5r_ssb_init's result, not the inputs) */
  uint8_t has_cell, ssb_valid, ssb_mu, ssb_lmax;
  uint16_t fft, ssb_spf;
  int16_t ssb_start_sc;
  uint8_t ssb_period, csi_over;   /* csi_over: more NZP / ZP / set entries than fit (the R5 refuses: R5C_CFG_LIST) */
  uint32_t ssb_mask[2];
  int16_t ssb_sym[R5C_SSB_MAX];   /* u5r_ssb_t.sym_abs */
} r5c_dlcfg_t;

#define R5C_SA(c, m) _Static_assert(c, m)
R5C_SA(sizeof(r5c_dmrs_cfg_t) == 16, "r5c_dmrs_cfg_t layout");
R5C_SA(sizeof(r5c_tda_t) == 4, "r5c_tda_t layout");
R5C_SA(sizeof(r5c_dlcfg_t) % 4 == 0, "r5c_dlcfg_t: whole words");
R5C_SA(sizeof(r5c_csi_res_t) == 22, "r5c_csi_res_t layout (no padding: 11 x 16 bit)");
R5C_SA(offsetof(r5c_dlcfg_t, has_csi_map) == R5C_DLCFG_V1_SIZE, "ver-1 prefix unchanged");
R5C_SA(sizeof(r5c_dlcfg_t) == 1296, "r5c_dlcfg_t size (same on A53 / R5 / x86)");

static inline uint32_t r5c_dlcfg_csum(const r5c_dlcfg_t *c)
{
  const uint32_t *w = (const uint32_t *)c;
  uint32_t h = 2166136261u;
  for (unsigned i = 0; i < sizeof(*c) / 4; i++)
    h = (h ^ (i == 4 ? 0u : w[i])) * 16777619u; /* word 4 = csum */
  return h;
}
/* the cell for the R5's rectangles (the glue's g_cell after u5r_ssb_init); recomputes the checksum. Called after
  r5c_dlcfg_fill by the glue (u5r_ssb_t is the glue's type: the caller passes its members); plain C (no OAI types) */
static inline void r5c_dlcfg_set_cell(r5c_dlcfg_t *c, int fft, int ssb_valid, int mu, int spf, int lmax, int start_sc, int period,
                                      const uint32_t mask[2], const int16_t *sym_abs)
{
  c->has_cell = 1;
  c->fft = (uint16_t)fft;
  c->ssb_valid = (uint8_t)(ssb_valid != 0);
  c->ssb_mu = (uint8_t)mu;
  c->ssb_spf = (uint16_t)spf;
  c->ssb_lmax = (uint8_t)(lmax > R5C_SSB_MAX ? R5C_SSB_MAX : lmax);
  c->ssb_start_sc = (int16_t)start_sc;
  c->ssb_period = (uint8_t)period;
  c->ssb_mask[0] = mask[0], c->ssb_mask[1] = mask[1];
  for (int i = 0; i < R5C_SSB_MAX; i++)
    c->ssb_sym[i] = i < c->ssb_lmax ? sym_abs[i] : 0;
  c->csum = r5c_dlcfg_csum(c);
}

/* a ver-1 record -> ver 2 with no CSI-RS map and no cell: the R5 then refuses DCIs in CSI-RS slots (R5C_RF_CSI_SLOT)
  as before and builds no rectangles. Returns 0, -1 if it is not a valid ver-1 record. */
static inline int r5c_dlcfg_upgrade_v1(const void *v1, uint32_t n, r5c_dlcfg_t *out)
{
  const uint32_t *w = (const uint32_t *)v1;
  if (n != R5C_DLCFG_V1_SIZE || w[0] != R5C_DLCFG_MAGIC || w[1] != 1u || w[2] != R5C_DLCFG_V1_SIZE)
    return -1;
  uint32_t h = 2166136261u;
  for (unsigned i = 0; i < R5C_DLCFG_V1_SIZE / 4; i++)
    h = (h ^ (i == 4 ? 0u : w[i])) * 16777619u;
  if (h != w[4])
    return -1;
  unsigned char *o = (unsigned char *)out;
  for (unsigned i = 0; i < sizeof(*out); i++)
    o[i] = i < R5C_DLCFG_V1_SIZE ? ((const unsigned char *)v1)[i] : 0;
  out->ver = R5C_DLCFG_VER;
  out->size = sizeof(*out);
  out->csum = r5c_dlcfg_csum(out);
  return 0;
}
#endif
