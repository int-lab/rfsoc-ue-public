/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_dlcfg_a53.h: Fills the downlink configuration record from OAI's live MAC.
 */
/* Compiled in OAI's context (OAI headers: NR_UE_MAC_INST_t, the ASN.1 types). The caller holds mac->if_mutex (OAI
 * applies RRC configuration under it; the pointers below are only valid while it is held). Used by: the glue
 * (UE_FAB_DL_RECLOG's CFG record; later the CTL CELLCFG publish) and the host test, which builds a real OAI MAC
 * instance, fills r5c_dlcfg_t with THIS function and compares OAI's PDU with the R5 library's. Returns 0, or a bit
 * mask of reasons the R5 v1 cannot serve this configuration (R5C_CFG_*; the struct is still filled). */
#ifndef R5C_DLCFG_A53_H
#define R5C_DLCFG_A53_H
#include <string.h>
#include "r5c_dlcfg.h"

enum { R5C_CFG_NO_BWP = 1, R5C_CFG_NO_PDSCH = 2, R5C_CFG_ZP = 4, R5C_CFG_NZP = 8, R5C_CFG_PTRS = 16, R5C_CFG_FBDIS = 32,
       R5C_CFG_2CW = 64, R5C_CFG_DYNSW = 128, R5C_CFG_NTN = 256, R5C_CFG_LIST = 512, R5C_CFG_NO_PUCCH = 1024 };

static inline void r5c_dmrs_fill(r5c_dmrs_cfg_t *d, const struct NR_SetupRelease_DMRS_DownlinkConfig *s)
{
  memset(d, 0, sizeof(*d));
  if (!s)
    return;
  d->present = 1;
  d->setup = s->present == NR_SetupRelease_DMRS_DownlinkConfig_PR_setup;
  const NR_DMRS_DownlinkConfig_t *c = s->choice.setup;
  if (!c)
    return;
  if (c->dmrs_Type) d->has_type = 1, d->type = (uint8_t)*c->dmrs_Type;
  if (c->dmrs_AdditionalPosition) d->has_addpos = 1, d->addpos = (uint8_t)*c->dmrs_AdditionalPosition;
  if (c->maxLength) d->has_maxlen = 1, d->maxlen = (uint8_t)*c->maxLength;
  if (c->scramblingID0) d->has_scr0 = 1, d->scr0 = (uint16_t)*c->scramblingID0;
  if (c->scramblingID1) d->has_scr1 = 1, d->scr1 = (uint16_t)*c->scramblingID1;
  d->has_ptrs = c->phaseTrackingRS != NULL;
}

static inline int r5c_tda_fill(r5c_tda_t *t, uint8_t *n, const NR_PDSCH_TimeDomainResourceAllocationList_t *l)
{
  *n = 0;
  if (!l)
    return 0;
  const int c = l->list.count;
  for (int i = 0; i < c && i < R5C_TDA_MAX; i++) {
    const NR_PDSCH_TimeDomainResourceAllocation_t *a = l->list.array[i];
    t[i].has_k0 = a->k0 != NULL;
    t[i].k0 = a->k0 ? (uint8_t)*a->k0 : 0;
    t[i].mapping = (uint8_t)a->mappingType;
    t[i].sliv = (uint8_t)a->startSymbolAndLength;
  }
  *n = (uint8_t)(c < R5C_TDA_MAX ? c : R5C_TDA_MAX);
  return c > R5C_TDA_MAX ? R5C_CFG_LIST : 0;
}

static inline void r5c_csi_rm_add(r5c_dlcfg_t *c, int per, int off)
{
  if (c->n_csi_rm == 255)
    return;
  if (c->n_csi_rm >= R5C_CSI_RM_MAX || per <= 0 || per > 65535 || off < 0 || off > 65535) {
    c->n_csi_rm = 255;
    return;
  }
  c->csi_rm_period[c->n_csi_rm] = (uint16_t)per, c->csi_rm_offset[c->n_csi_rm] = (uint16_t)off;
  c->n_csi_rm++;
}

/* one CSI-RS resource's RRC members (r5c_csi_res_t); returns 1 if it does not fit (a BIT STRING > 2 bytes) */
static inline int r5c_csi_res_fill(r5c_csi_res_t *r, long id, const NR_CSI_RS_ResourceMapping_t *m,
                                   const NR_CSI_ResourcePeriodicityAndOffset_t *po)
{
  memset(r, 0, sizeof(*r));
  r->id = (uint16_t)id;
  if (po) {
    r->has_po = 1;
    r->po_present = (uint8_t)po->present;
    r->po_value = (uint16_t)po->choice.slots640; /* every choice is a long at the same place */
  }
  const BIT_STRING_t *b = NULL;
  r->fda_present = (uint8_t)m->frequencyDomainAllocation.present;
  switch (m->frequencyDomainAllocation.present) {
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row1: b = &m->frequencyDomainAllocation.choice.row1; break;
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row2: b = &m->frequencyDomainAllocation.choice.row2; break;
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_row4: b = &m->frequencyDomainAllocation.choice.row4; break;
    case NR_CSI_RS_ResourceMapping__frequencyDomainAllocation_PR_other: b = &m->frequencyDomainAllocation.choice.other; break;
    default: break;
  }
  int over = 0;
  if (b && b->buf) {
    r->fda_size = (uint8_t)(b->size > 2 ? 2 : b->size);
    for (int i = 0; i < r->fda_size; i++)
      r->fda_buf[i] = b->buf[i];
    over = b->size > 2;
  }
  r->nrofPorts = (uint8_t)m->nrofPorts;
  r->first_sym = (uint8_t)m->firstOFDMSymbolInTimeDomain;
  if (m->firstOFDMSymbolInTimeDomain2)
    r->has_first_sym2 = 1, r->first_sym2 = (uint8_t)*m->firstOFDMSymbolInTimeDomain2;
  r->cdm_type = (uint8_t)m->cdm_Type;
  r->density_present = (uint8_t)m->density.present;
  if (m->density.present == NR_CSI_RS_ResourceMapping__density_PR_dot5)
    r->density_dot5 = (uint8_t)m->density.choice.dot5;
  r->startingRB = (uint16_t)m->freqBand.startingRB;
  r->nrofRBs = (uint16_t)m->freqBand.nrofRBs;
  return over;
}

/* mac_applies: the caller's count of OAI MAC configuration applies. k1_floor: the caller's nr_ue_k1_floor(mac, scs)
  (static in nr_ue_procedures.c: rx2tx - the the K1/K2 split relief); ntn_koffset:
  GET_NTN_UE_K_OFFSET(&mac->phy_config.config_req.ntn_config, scs) */
static inline int r5c_dlcfg_fill(r5c_dlcfg_t *c, const NR_UE_MAC_INST_t *mac, uint32_t gen, int k1_floor, int ntn_koffset,
                                 uint16_t mac_applies)
{
  int why = 0;
  memset(c, 0, sizeof(*c));
  c->magic = R5C_DLCFG_MAGIC;
  c->ver = R5C_DLCFG_VER;
  c->size = sizeof(*c);
  c->gen = gen;
  c->crnti = mac->crnti;
  c->physCellId = (uint16_t)mac->physCellId;
  c->ra_rnti = mac->ra.ra_rnti;
  c->ra_t_crnti = mac->ra.t_crnti;
  c->ra_msgb_rnti = mac->ra.MsgB_rnti;
  c->ra_state = (uint8_t)mac->ra.ra_state;
  c->dmrs_TypeA_Position = (uint8_t)mac->dmrs_TypeA_Position;
  c->numb_slots_frame = (uint8_t)mac->frame_structure.numb_slots_frame;
  c->k1_floor = (uint8_t)(k1_floor < 0 ? 0 : k1_floor > 255 ? 255 : k1_floor);
  c->ntn_koffset = (uint8_t)ntn_koffset;
  c->mac_applies = mac_applies;
  if (ntn_koffset)
    why |= R5C_CFG_NTN;
  const NR_UE_DL_BWP_t *b = mac->current_DL_BWP;
  if (!b) {
    why |= R5C_CFG_NO_BWP;
  } else {
    c->has_dl_bwp = 1;
    c->scs = (uint8_t)b->scs;
    c->has_cp = b->cyclicprefix != NULL;
    c->BWPSize = b->BWPSize;
    c->BWPStart = b->BWPStart;
    c->has_tda_common = b->tdaList_Common != NULL;
    why |= r5c_tda_fill(c->tda_common, &c->n_tda_common, b->tdaList_Common);
    const NR_PDSCH_Config_t *p = b->pdsch_Config;
    if (!p) {
      why |= R5C_CFG_NO_PDSCH;
    } else {
      c->has_pdsch = 1;
      c->ra_type = (uint8_t)p->resourceAllocation;
      if (p->resourceAllocation == NR_PDSCH_Config__resourceAllocation_dynamicSwitch)
        why |= R5C_CFG_DYNSW;
      c->rbg_size = (uint8_t)p->rbg_Size;
      if (p->vrb_ToPRB_Interleaver) c->has_vrb_il = 1, c->vrb_il = (uint8_t)*p->vrb_ToPRB_Interleaver;
      if (p->dataScramblingIdentityPDSCH) c->has_data_scr = 1, c->data_scr = (uint16_t)*p->dataScramblingIdentityPDSCH;
      if (p->maxNrofCodeWordsScheduledByDCI) {
        c->has_maxcw = 1, c->maxcw = (uint8_t)*p->maxNrofCodeWordsScheduledByDCI;
        if (*p->maxNrofCodeWordsScheduledByDCI == NR_PDSCH_Config__maxNrofCodeWordsScheduledByDCI_n2)
          why |= R5C_CFG_2CW;
      }
      if (p->mcs_Table) c->has_mcs_table = 1, c->mcs_table = (uint8_t)*p->mcs_Table;
      r5c_dmrs_fill(&c->dmrsA, p->dmrs_DownlinkForPDSCH_MappingTypeA);
      r5c_dmrs_fill(&c->dmrsB, p->dmrs_DownlinkForPDSCH_MappingTypeB);
      if (c->dmrsA.has_ptrs || c->dmrsB.has_ptrs)
        why |= R5C_CFG_PTRS;
      if (p->pdsch_TimeDomainAllocationList) {
        c->has_tda_ded = 1;
        why |= r5c_tda_fill(c->tda_ded, &c->n_tda_ded, p->pdsch_TimeDomainAllocationList->choice.setup);
      }
      c->zp_rm = p->zp_CSI_RS_ResourceToAddModList != NULL;
      if (c->zp_rm)
        why |= R5C_CFG_ZP;
    }
  }
  const NR_UE_ServingCell_Info_t *s = &mac->sc_info;
  if (s->csi_MeasConfig && s->csi_MeasConfig->nzp_CSI_RS_ResourceToAddModList) {
    const struct NR_CSI_MeasConfig__nzp_CSI_RS_ResourceToAddModList *l = s->csi_MeasConfig->nzp_CSI_RS_ResourceToAddModList;
    for (int i = 0; i < l->list.count; i++)
      if (l->list.array[i]->periodicityAndOffset) {
        c->nzp_rm = 1;
        int per = 0, off = 0;
        csi_period_offset(NULL, l->list.array[i]->periodicityAndOffset, &per, &off);
        r5c_csi_rm_add(c, per, off);
      }
    if (c->nzp_rm)
      why |= R5C_CFG_NZP;
  }
  if (b && b->pdsch_Config && b->pdsch_Config->zp_CSI_RS_ResourceToAddModList) {
    const struct NR_PDSCH_Config__zp_CSI_RS_ResourceToAddModList *l = b->pdsch_Config->zp_CSI_RS_ResourceToAddModList;
    for (int i = 0; i < l->list.count; i++)
      if (l->list.array[i]->periodicityAndOffset) {
        int per = 0, off = 0;
        csi_period_offset(NULL, l->list.array[i]->periodicityAndOffset, &per, &off);
        r5c_csi_rm_add(c, per, off);
      }
  }
  /* the resources themselves (OAI's configure_ratematching_csi runs on them on the R5) */
  c->has_csi_map = 1;
  if (s->csi_MeasConfig && s->csi_MeasConfig->nzp_CSI_RS_ResourceToAddModList) {
    const struct NR_CSI_MeasConfig__nzp_CSI_RS_ResourceToAddModList *l = s->csi_MeasConfig->nzp_CSI_RS_ResourceToAddModList;
    c->has_meas_nzp = 1;
    c->n_nzp = (uint8_t)(l->list.count > R5C_CSI_RES_MAX ? R5C_CSI_RES_MAX : l->list.count);
    c->csi_over |= l->list.count > R5C_CSI_RES_MAX;
    for (int i = 0; i < c->n_nzp; i++)
      c->csi_over |= r5c_csi_res_fill(&c->nzp[i], l->list.array[i]->nzp_CSI_RS_ResourceId, &l->list.array[i]->resourceMapping,
                                      l->list.array[i]->periodicityAndOffset);
  }
  if (b && b->pdsch_Config && b->pdsch_Config->zp_CSI_RS_ResourceToAddModList) {
    const struct NR_PDSCH_Config__zp_CSI_RS_ResourceToAddModList *l = b->pdsch_Config->zp_CSI_RS_ResourceToAddModList;
    c->has_zp_list = 1;
    c->n_zp = (uint8_t)(l->list.count > R5C_CSI_RES_MAX ? R5C_CSI_RES_MAX : l->list.count);
    c->csi_over |= l->list.count > R5C_CSI_RES_MAX;
    for (int i = 0; i < c->n_zp; i++)
      c->csi_over |= r5c_csi_res_fill(&c->zp[i], l->list.array[i]->zp_CSI_RS_ResourceId, &l->list.array[i]->resourceMapping,
                                      l->list.array[i]->periodicityAndOffset);
  }
  if (b && b->pdsch_Config && b->pdsch_Config->p_ZP_CSI_RS_ResourceSet) {
    const NR_SetupRelease_ZP_CSI_RS_ResourceSet_t *zs = b->pdsch_Config->p_ZP_CSI_RS_ResourceSet;
    c->has_zp_set = 1;
    if (zs->choice.setup) { /* OAI checks the union pointer only (AssertFatal(zp_set && zp_set->choice.setup)) */
      c->zp_set_setup = 1;
      const int n = zs->choice.setup->zp_CSI_RS_ResourceIdList.list.count;
      c->n_zp_set = (uint8_t)(n > R5C_CSI_RES_MAX ? R5C_CSI_RES_MAX : n);
      c->csi_over |= n > R5C_CSI_RES_MAX;
      for (int i = 0; i < c->n_zp_set; i++)
        c->zp_set_id[i] = (uint8_t)*zs->choice.setup->zp_CSI_RS_ResourceIdList.list.array[i];
    }
  }
  if (c->csi_over)
    why |= R5C_CFG_LIST;
  if (s->xOverhead_PDSCH) c->has_xoh = 1, c->xoh = (uint8_t)*s->xOverhead_PDSCH;
  if (s->maxMIMO_Layers_PDSCH) c->has_maxmimo = 1, c->maxmimo = (uint8_t)*s->maxMIMO_Layers_PDSCH;
  c->uecap_maxmimo = (uint8_t)mac->uecap_maxMIMO_PDSCH_layers;
  c->fb_disabled = s->downlinkHARQ_FeedbackDisabled_r17 != NULL;
  if (c->fb_disabled)
    why |= R5C_CFG_FBDIS;
  c->dl_bw_tbslbrm = (uint16_t)s->dl_bw_tbslbrm;
  const NR_UE_UL_BWP_t *u = mac->current_UL_BWP;
  if (u && u->pucch_Config && u->pucch_Config->resourceSetToAddModList && u->pucch_Config->dl_DataToUL_ACK) {
    const NR_PUCCH_Config_t *pc = u->pucch_Config;
    c->has_pucch = 1;
    const int ns = pc->resourceSetToAddModList->list.count;
    c->pucch_nsets = (uint8_t)(ns < R5C_PUCCH_SETS ? ns : R5C_PUCCH_SETS);
    for (int i = 0; i < c->pucch_nsets; i++)
      c->pucch_set_n[i] = (uint8_t)pc->resourceSetToAddModList->list.array[i]->resourceList.list.count;
    const int nk = pc->dl_DataToUL_ACK->list.count;
    c->n_k1 = (uint8_t)(nk < R5C_K1_MAX ? nk : R5C_K1_MAX);
    for (int i = 0; i < c->n_k1; i++)
      c->k1[i] = (uint8_t)*pc->dl_DataToUL_ACK->list.array[i];
    if (ns > R5C_PUCCH_SETS || nk > R5C_K1_MAX)
      why |= R5C_CFG_LIST;
  } else {
    why |= R5C_CFG_NO_PUCCH;
  }
  if (b) { /* nb11_uni from OAI's search-space config of the active BWP */
    const NR_BWP_PDCCH_t *pc = &mac->config_BWP_PDCCH[b->bwp_id];
    int n11 = 0, tci = -1, same = 1;
    for (int i = 0; i < pc->list_SS.count; i++) {
      const NR_SearchSpace_t *ss = pc->list_SS.array[i];
      if (!ss || !ss->searchSpaceType || ss->searchSpaceType->present != NR_SearchSpace__searchSpaceType_PR_ue_Specific
          || ss->searchSpaceType->choice.ue_Specific->dci_Formats
                 != NR_SearchSpace__searchSpaceType__ue_Specific__dci_Formats_formats0_1_And_1_1)
        continue;
      n11++;
      int t = -1;
      for (int k = 0; k < pc->list_Coreset.count; k++)
        if (ss->controlResourceSetId && pc->list_Coreset.array[k]->controlResourceSetId == *ss->controlResourceSetId)
          t = pc->list_Coreset.array[k]->tci_PresentInDCI != NULL;
      if (t < 0 || (tci >= 0 && t != tci))
        same = 0;
      tci = t;
    }
    c->nb11_uni = n11 > 0 && same;
  }
  for (int sl = 0; sl < R5C_SLOTS && sl < NR_MAX_SLOTS_PER_FRAME; sl++) {
    const dci_pdu_rel15_t *d = &mac->def_dci_pdu_rel15[sl][NR_DL_DCI_FORMAT_1_1];
    uint8_t *n = c->nb11[sl];
    n[R5C_NB_CARRIER] = d->carrier_indicator.nbits;
    n[R5C_NB_BWP] = d->bwp_indicator.nbits;
    n[R5C_NB_FDRA] = d->frequency_domain_assignment.nbits;
    n[R5C_NB_TDRA] = d->time_domain_assignment.nbits;
    n[R5C_NB_VRB] = d->vrb_to_prb_mapping.nbits;
    n[R5C_NB_PRBB] = d->prb_bundling_size_indicator.nbits;
    n[R5C_NB_RMI] = d->rate_matching_indicator.nbits;
    n[R5C_NB_ZP] = d->zp_csi_rs_trigger.nbits;
    n[R5C_NB_MCS2] = d->mcs2.nbits;
    n[R5C_NB_NDI2] = d->ndi2.nbits;
    n[R5C_NB_RV2] = d->rv2.nbits;
    n[R5C_NB_HARQ] = d->harq_pid.nbits;
    n[R5C_NB_DAI0] = d->dai[0].nbits;
    n[R5C_NB_K1] = d->pdsch_to_harq_feedback_timing_indicator.nbits;
    n[R5C_NB_ANT] = d->antenna_ports.nbits;
    n[R5C_NB_TCI] = d->transmission_configuration_indication.nbits;
    n[R5C_NB_SRS] = d->srs_request.nbits;
    n[R5C_NB_CBGTI] = d->cbgti.nbits;
    n[R5C_NB_CBGFI] = d->cbgfi.nbits;
    n[R5C_NB_DMRSI] = d->dmrs_sequence_initialization.nbits;
    n[R5C_NB_RESERVED] = d->reserved.nbits;
    c->nb11_valid[sl] = d->harq_pid.nbits != 0;
  }
  c->csum = r5c_dlcfg_csum(c);
  return why;
}
#endif
