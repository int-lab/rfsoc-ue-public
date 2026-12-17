/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_ul1cfg.h: The uplink configuration record that the A53 publishes to the R5.
 */
/* Plain fixed-width C (A53 LP64 = R5 ILP32 = x86 LP64; no pointers / enums / long): the SAME bytes on all three (static-asserted).
 * "has_*" = the ASN.1 OPTIONAL pointer was non-NULL. Each member names the OAI expression it holds. The R5 rebuilds only the OAI
 * objects OAI's own copied code reads (r5c_ul.c).
 *
 * Out of scope of version 1 (the A53 says why in .scope; the R5 then refuses every UL grant, counted; the A53 path
 * stays): not connected / RA in progress, 2-step RA, NTN, PTRS, txConfig codebook with > 1 SRS port (UL MIMO: the
 * fabric makes 1 layer), a slot whose 0_1 widths differ from the published row (that slot only), more than 16 TDA
 * entries. Per grant (R5C_UL_REFUSE): CSI request > 0 (UCI on PUSCH: the compiler refuses it too), SRS request > 0
 * (aperiodic SRS in the slot's job). */
#ifndef R5C_UL1CFG_H
#define R5C_UL1CFG_H
#include <stdint.h>
#include <stddef.h>

#define R5C_UL1CFG_MAGIC 0x31434C55u /* 'ULC1' */
#define R5C_UL1CFG_VER 1u
#define R5C_UL_TDA_MAX 16
#define R5C_UL_SLOTS 20
#define R5C_UL_SRI_MAX 16

/* the dci_pdu_rel15_t field widths extract_01_c_rnti reads (nbits), in this order (the FDRA width is computed by OAI itself) */
enum { R5C_NB01_CARRIER = 0, R5C_NB01_SUL, R5C_NB01_BWP, R5C_NB01_TDRA, R5C_NB01_HARQ, R5C_NB01_DAI0, R5C_NB01_DAI1, R5C_NB01_SRI,
       R5C_NB01_PRECOD, R5C_NB01_ANT, R5C_NB01_SRSREQ, R5C_NB01_CSIREQ, R5C_NB01_CBGTI, R5C_NB01_PTRS, R5C_NB01_BETA, R5C_NB01_DMRSI,
       R5C_NB01_N = 16 };

/* scope reasons (r5c_ul1cfg_t.scope; 0 = in scope) */
enum { R5C_ULS_NOT_CONNECTED = 1, R5C_ULS_NO_BWP = 2, R5C_ULS_NO_PUSCH = 4, R5C_ULS_RA2 = 8, R5C_ULS_NTN = 16, R5C_ULS_PTRS = 32,
       R5C_ULS_MIMO = 64, R5C_ULS_TDA = 128, R5C_ULS_NO_ROW = 256, R5C_ULS_SLOTS = 512, R5C_ULS_CELL = 1024,
       R5C_ULS_TXCFG = 2048 /* txConfig absent: OAI's ul_layers_config dereferences it unchecked (a NULL read in OAI itself) */ };

typedef struct {
  uint8_t present;          /* dmrs_UplinkForPUSCH_MappingType{A,B} != NULL (OAI reads ->choice.setup without the present check) */
  uint8_t has_type, type;   /* dmrs_Type (NULL = type 1) */
  uint8_t has_addpos, addpos; /* dmrs_AdditionalPosition (ASN: 0 pos0, 1 pos1, 2 pos3) */
  uint8_t has_maxlen, maxlen; /* maxLength (NULL = len1) */
  uint8_t has_ptrs;         /* phaseTrackingRS != NULL (scope: refused) */
  uint8_t has_tpd, has_scr0, has_scr1; /* transformPrecodingDisabled + scramblingID0 / 1 */
  uint8_t has_tpe, has_npusch, has_sgh, has_sh, pad0; /* transformPrecodingEnabled + nPUSCH_Identity / sequenceGroupHopping / sequenceHopping */
  uint16_t scr0, scr1, npusch, pad1;
} r5c_dmrs_ul_t;            /* 24 B */

typedef struct {
  uint8_t has_k2, k2;       /* k2 OPTIONAL */
  uint8_t mapping;          /* mappingType (ASN: 0 typeA, 1 typeB) */
  uint8_t sliv;             /* startSymbolAndLength (0..127) */
} r5c_tda_ul_t;

typedef struct {
  uint32_t magic, ver, size, gen, csum; /* csum = word FNV-1a over the record with csum = 0 */
  uint32_t scope;           /* R5C_ULS_* (0 = the R5 may serve C-RNTI DCI 0_1) */
  uint32_t mac_applies;     /* the A53's count of MAC configuration applies at the fill */
  /* MAC (mac->...) */
  uint16_t crnti, ra_rnti, ra_t_crnti, ra_msgb_rnti; /* get_rnti_type's inputs */
  uint8_t ra_state, ra_type, dmrs_TypeA_Position, numb_slots_frame;
  uint16_t physCellId, pad0;
  int32_t rx2tx_capability; /* mac->rx2tx_capability (GET_DURATION_RX_TO_TX) */
  int32_t ntn_koffset;      /* GET_NTN_UE_K_OFFSET (scope: 0) */
  uint32_t ul_slot_mask;    /* bit s = is_ul_slot(s, &mac->frame_structure) (lockGet_ul_config's check) */
  /* BWPs (mac->current_UL_BWP / current_DL_BWP / sc_info / type0_PDCCH_CSS_config) */
  uint8_t has_ul_bwp, has_dl_bwp, scs, has_cp;
  uint16_t BWPStart, BWPSize, dl_BWPSize, cset0_num_rbs;
  uint16_t initial_ul_BWPStart, initial_ul_BWPSize, initial_dl_BWPSize, pad1;
  uint8_t rach_msg3_tp;     /* current_UL_BWP->rach_ConfigCommon && ->msg3_transformPrecoder */
  uint8_t n_tda_common;     /* tdaList_Common entries; 255 = NULL */
  uint8_t n_tda_ded;        /* pusch_Config->pusch_TimeDomainAllocationList->choice.setup entries; 255 = NULL */
  uint8_t pad2;
  r5c_tda_ul_t tda_common[R5C_UL_TDA_MAX], tda_ded[R5C_UL_TDA_MAX];
  /* pusch_Config (has_pusch = current_UL_BWP->pusch_Config != NULL) */
  uint8_t has_pusch, has_txconfig, txconfig, has_dsi;
  uint16_t dsi, pad3;       /* *dataScramblingIdentityPUSCH */
  uint8_t has_fh, fh, ra_type_pusch, has_mcs_table; /* frequencyHopping, resourceAllocation, mcs_Table */
  uint8_t mcs_table, has_mcs_table_tp, mcs_table_tp, has_tp;
  uint8_t tp, has_maxrank, maxrank, has_cbsubset;  /* transformPrecoder, maxRank, codebookSubset */
  uint8_t cbsubset, has_tpc_acc, has_uci_onpusch, pad4;
  r5c_dmrs_ul_t dmrsA, dmrsB;
  /* sc_info */
  uint8_t has_xoh, xoh, has_rm, has_maxmimo; /* xOverhead_PUSCH, rateMatching_PUSCH != NULL, maxMIMO_Layers_PUSCH */
  uint8_t maxmimo, uecap_cb, uecap_nocb, pad5; /* uecap_maxMIMO_PUSCH_layers_cb / _nocb */
  uint32_t ul_bw_tbslbrm;
  /* get_pusch_nb_antenna_ports(pusch_Config, srs_Config, sri) for sri = 0 .. 15 (OAI's own function on the A53; only read with
     txConfig codebook; the R5 refuses (scope MIMO) any value > 1) */
  uint8_t nant_sri[R5C_UL_SRI_MAX];
  /* the DCI 0_1 widths: one row (def_dci_pdu_rel15[s][NR_UL_DCI_FORMAT_0_1] nbits) + the slots whose row equals it */
  uint8_t nb01[R5C_NB01_N];
  uint32_t nb01_slots;
  /* the job (the glue's P10 / u7c_slot inputs that are not in the PDU) */
  uint16_t n_rb_ul;         /* g_cell.ul.cell.n_rb_ul (= fp->N_RB_UL) */
  uint16_t gain;            /* ul_gain() */
  uint32_t dl_slot_mask;    /* bit s = ul_slot_is_dl(&ue->nrUE_config, s) (u7c_burst_tdd's inputs) */
  uint8_t fdd, pad6[3];     /* cell_config.frame_duplex_type == FDD: no burst flags */
} r5c_ul1cfg_t;
_Static_assert(sizeof(r5c_dmrs_ul_t) == 24, "r5c_dmrs_ul_t layout");
_Static_assert(sizeof(r5c_ul1cfg_t) == 340, "r5c_ul1cfg_t layout");

static inline uint32_t r5c_ul1cfg_csum(const r5c_ul1cfg_t *c)
{
  r5c_ul1cfg_t t = *c;
  t.csum = 0;
  const uint32_t *w = (const uint32_t *)(const void *)&t;
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < sizeof(t) / 4; i++)
    h = (h ^ w[i]) * 16777619u;
  return h;
}
static inline void r5c_ul1cfg_seal(r5c_ul1cfg_t *c, uint32_t gen)
{
  c->magic = R5C_UL1CFG_MAGIC, c->ver = R5C_UL1CFG_VER, c->size = sizeof(*c), c->gen = gen;
  c->csum = r5c_ul1cfg_csum(c);
}
#endif
