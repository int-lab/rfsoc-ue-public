/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5t_cfg.h: The RRC configuration record from which the R5 computes its PDCCH templates.
 */
/* Plain fixed-width C (A53 LP64 = R5 ILP32 = x86 LP64: uint8/16/32 only, naturally aligned, no pointers / enums / long): the
 * SAME bytes on all three, static-asserted. "has_*" = the ASN.1 OPTIONAL pointer was non-NULL. Written only by the A53
 * (r5t_cfg_a53.h, OAI headers, under mac->if_mutex, at the same instant as r5c_pccfg_fill); the R5 rebuilds reduced OAI
 * objects from it and runs OAI's own config_dci_pdu (r5t_tmpl.c). ss[i] belongs to r5c_pccfg_t.ss[i] (same index, same order).
 *
 * Activation: gen (A53 generation, shared with the r5c_pccfg_t published with it) + act_abs (the absolute slot from which OAI's
 * MAC uses this configuration, = the slot after the last one OAI's ue_dci_configuration had configured when the A53 took the
 * snapshot under if_mutex; R5T_ACT_NOW = at once). The R5 uses a generation for slots >= act_abs only (two slots of
 * generations kept: old for slots < act_abs, new from act_abs). */
#ifndef R5T_CFG_H
#define R5T_CFG_H
#include <stdint.h>
#include <stddef.h>

#define R5T_MAGIC 0x4C504D54u /* 'TMPL' */
#define R5T_VER 1u
#define R5T_MAXCS 5          /* coreset0 + commonControlResourceSet + list_Coreset (OAI: maxNrofControlResourceSets-1 = 11; > 3 -> scope) */
#define R5T_MAXSS 16         /* = R5C_PC_MAXSS */
#define R5T_MAXSRS 8         /* SRS resource sets / resources kept */
#define R5T_ACT_NOW 0xFFFFFFFFu

/* scope bits of r5t_cfg_t (0 = the R5 computes every template; else it refuses as R5C_PCR_SCOPE: the A53 path) */
enum {
  R5T_S_NO_DL_BWP = 1 << 0,  /* current_DL_BWP NULL (config_dci_pdu dereferences it for coreset id > 0) */
  R5T_S_NO_UL_BWP = 1 << 1,  /* current_UL_BWP NULL (nr_dci_size dereferences UL_BWP->BWPSize when DL_BWP is set) */
  R5T_S_CSET = 1 << 2,       /* more CORESETs than fit / a search space's CORESET OAI cannot find (OAI asserts) */
  R5T_S_SRS = 1 << 3,        /* srs_Config without srs_ResourceSetToAddModList, or more sets / resources than fit */
  R5T_S_UCI = 1 << 4,        /* uci_OnPUSCH without setup / betaOffsets (OAI dereferences them unchecked) */
  R5T_S_DMRS = 1 << 5,       /* a dmrs_*MappingType* without choice.setup (OAI dereferences ->choice.setup unchecked) */
  R5T_S_PHYTEST = 1 << 6,    /* get_softmodem_params()->phy_test (get_pusch_nb_antenna_ports' hack) */
  R5T_S_SS = 1 << 7,         /* a search space member OAI dereferences unchecked (searchSpaceType choice, common dci_Format pointer) */
  R5T_S_SRI = 1 << 8,        /* the 0_1 SRI width > 0 with a codebook set: OAI reads the LAST decoded SRI value (stale MAC state) */
  R5T_S_PCCFG = 1 << 9,      /* the companion r5c_pccfg_t does not match (count / ids) */
  R5T_S_NULL = 1 << 10,      /* OAI would dereference an absent member (pdsch CBG without pdsch_Config; codebook PUSCH with > 1
                                SRS port and no maxRank): OAI itself would crash - never computed */
};
/* r5c_pccfg_t.scope bit r5t_compute sets when it computed nothing (header / scope / mismatch): the R5 refuses (R5C_PCR_SCOPE) */
#define R5T_PCS_TSCOPE (1u << 15)

typedef struct {
  int16_t id;                /* controlResourceSetId */
  uint8_t fdr[6];            /* frequencyDomainResources.buf[0..5] */
  uint8_t duration;
  uint8_t interleaved;       /* cce_REG_MappingType.present == interleaved */
  uint8_t reg_bundle, il_size; /* ->interleaved->reg_BundleSize / interleaverSize (ASN.1 enums) */
  uint8_t has_shift, has_scr, has_rbo, has_tci;
  uint16_t shift;            /* *shiftIndex */
  uint16_t scr;              /* *pdcch_DMRS_ScramblingID */
  uint8_t rbo;               /* *ext1->rb_Offset_r16 */
  uint8_t precoder;          /* precoderGranularity */
  uint8_t has_ext1, pad;
} r5t_cset_t;                /* 24 B */

typedef struct {
  int16_t id;                /* searchSpaceId (= r5c_pccfg_t.ss[i].id) */
  int16_t cset_id;           /* *controlResourceSetId */
  uint8_t type;              /* searchSpaceType->present */
  uint8_t fmt;               /* ue_Specific->dci_Formats (ASN.1 enum) / common: dci_Format0_0_AndFormat1_0 != NULL */
  uint8_t msym_size;         /* monitoringSymbolsWithinSlot->size (0: absent or buf NULL; capped 2) */
  uint8_t msym[2];           /* ->buf[0..1] */
  uint8_t ncand[5];          /* nrofCandidates (ASN.1 enums) */
} r5t_ss_t;                  /* 14 B */

typedef struct {
  uint8_t present;           /* dmrs_*ForP*SCH_MappingType* != NULL (with ->choice.setup) */
  uint8_t has_type, has_maxlen, has_ptrs; /* setup->dmrs_Type / maxLength / phaseTrackingRS (UL) != NULL */
} r5t_dmrs_t;

typedef struct {
  uint32_t magic, ver, gen, csum; /* csum: word FNV-1a with csum = 0 */
  uint32_t act_abs;          /* activation: absolute slot (hfn * 1024 + frame) * spf + slot, R5T_ACT_NOW = at once */
  uint32_t scope;            /* R5T_S_* */
  uint32_t pc_csum;          /* r5c_pccfg_t.csum of the companion snapshot (ss[] order) */
  /* MAC */
  uint16_t crnti, physCellId;
  uint16_t t0_num_rbs, t0_cset_start_rb; /* type0_PDCCH_CSS_config.num_rbs / cset_start_rb */
  uint8_t ra_state, has_mib, scs_common, fr2; /* ra.ra_state; mib->subCarrierSpacingCommon; frequency_range == FR2 */
  uint8_t harq_cb;           /* pdsch_HARQ_ACK_Codebook */
  uint8_t bwp_id;            /* current_DL_BWP->bwp_id (config_BWP_PDCCH index) */
  uint8_t n_cs, n_ss;
  /* DL BWP */
  uint16_t dl_size, dl_start;
  uint8_t dl_scs, dl_has_cp, dl_has_tdac, dl_n_tdac;
  uint8_t has_pdsch, pd_rbg, pd_ra, pd_has_tda;
  uint8_t pd_n_tda, pd_vrb, pd_dynbundle, pd_rm1;
  uint8_t pd_rm2, pd_has_azp, pd_n_azp, pd_has_maxcw;
  uint8_t pd_maxcw, pd_harq5, pad0[2];
  r5t_dmrs_t pd_dmrsA, pd_dmrsB;
  /* UL BWP */
  uint16_t ul_size, ul_start;
  uint8_t ul_has_tdac, ul_n_tdac, ul_msg3tp, ul_has_cg;
  uint8_t ul_cg_has_tp, ul_cg_tp, has_pusch, pu_has_rbg;
  uint8_t pu_ra, pu_has_tda, pu_n_tda, pu_fh;
  uint8_t pu_has_tx, pu_tx, pu_has_rank, pu_rank;
  uint8_t pu_has_cbs, pu_cbs, pu_has_fp, pu_fp;
  uint8_t pu_has_tp, pu_tp, pu_has_uci, pu_beta_present;
  uint8_t pu_harq5, has_pucch, pc_has_k1, pc_n_k1;
  r5t_dmrs_t pu_dmrsA, pu_dmrsB;
  uint8_t has_srs, srs_nsets, srs_nres, pad1;
  uint8_t srs_usage[R5T_MAXSRS], srs_ports[R5T_MAXSRS];
  /* serving cell (sc_info) */
  uint16_t init_dl_size, init_ul_size;
  uint8_t has_nharq_pd, nharq_pd, has_nharq_pd17, has_nharq_pu17;
  uint8_t has_ccs, has_sul, n_dl_bwp, n_ul_bwp;
  uint8_t has_pd_cbg, pd_cbg_max, pd_cbg_flush, has_pu_cbg;
  uint8_t pu_cbg_max, has_maxmimo_pu, maxmimo_pu, has_csimeas;
  uint8_t has_rts, rts, pad2[2];
  r5t_cset_t cs[R5T_MAXCS];  /* cs[0] = mac->coreset0 (id 0) when present (n_cs counts it) */
  uint8_t cs0_present, ccs_idx; /* coreset0 present; index in cs[] of commonControlResourceSet (255 none) */
  uint8_t pad3[2];
  r5t_ss_t ss[R5T_MAXSS];
} r5t_cfg_t;

#define R5T_SA(c, m) _Static_assert(c, m)
R5T_SA(sizeof(r5t_cset_t) == 24, "r5t_cset_t layout");
R5T_SA(sizeof(r5t_ss_t) == 14, "r5t_ss_t layout");
R5T_SA(sizeof(r5t_cfg_t) % 4 == 0, "r5t_cfg_t: whole words");
R5T_SA(sizeof(r5t_cfg_t) == 508, "r5t_cfg_t size (same on A53 / R5 / x86)");

static inline uint32_t r5t_cfg_csum(const r5t_cfg_t *c)
{
  const uint32_t *w = (const uint32_t *)c;
  uint32_t h = 2166136261u;
  for (unsigned i = 0; i < sizeof(*c) / 4; i++)
    h = (h ^ (i == 3 ? 0u : w[i])) * 16777619u; /* word 3 = csum */
  return h;
}
#endif
