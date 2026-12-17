/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5t_cfg_a53.h: Fills the RRC configuration record from OAI's live MAC.
 */
/*   r5t_cfg_fill   the RRC-level members OAI's config_dci_pdu + nr_dci_size read, from OAI's live MAC (caller holds
 *                  mac->if_mutex, right after r5c_pccfg_fill on the same MAC: ss[] = that snapshot's ss[] objects, same order).
 *                  Copies RRC configuration only; nothing is learned from OAI's per-slot output. */
#ifndef R5T_CFG_A53_H
#define R5T_CFG_A53_H
#include <string.h>
#include "r5t_cfg.h"
#include "r5c_pccfg.h"

/* the ASN.1 search-space objects behind r5c_pccfg_t.ss[], in r5c_pccfg_fill's order (list_SS, SS0, ra / otherSI / paging) */
static inline int r5t_ss_objs(const NR_UE_MAC_INST_t *mac, const NR_BWP_PDCCH_t *pp, const NR_SearchSpace_t **o, int max)
{
  int n = 0;
  if (pp->list_SS.count > FAPI_NR_MAX_SS_PER_BWP || pp->list_SS.count >= max)
    return -1;
  for (int i = 0; i < pp->list_SS.count; i++)
    o[n++] = pp->list_SS.array[i];
  if (mac->search_space_zero)
    o[n++] = mac->search_space_zero;
  const long ids[3] = {pp->ra_SS_id, pp->otherSI_SS_id, pp->paging_SS_id};
  for (int k = 0; k < 3; k++) {
    const long id = ids[k];
    if (id < 0)
      continue;
    const NR_SearchSpace_t *ss = NULL;
    if (id == 0)
      ss = mac->search_space_zero;
    else
      for (int i = 0; i < pp->list_common_SS.count; i++)
        if (pp->list_common_SS.array[i]->searchSpaceId == id) {
          ss = pp->list_common_SS.array[i];
          break;
        }
    if (!ss)
      continue;
    int seen = 0;
    for (int i = 0; i < n; i++)
      seen |= o[i] == ss;
    if (seen)
      continue;
    if (n >= max)
      return -1;
    o[n++] = ss;
  }
  return n;
}

static inline void r5t_dmrs_dl(r5t_dmrs_t *d, const NR_SetupRelease_DMRS_DownlinkConfig_t *s, uint32_t *sc)
{
  memset(d, 0, sizeof(*d));
  if (!s)
    return;
  if (!s->choice.setup) { *sc |= R5T_S_DMRS; return; }
  d->present = 1, d->has_type = s->choice.setup->dmrs_Type != NULL, d->has_maxlen = s->choice.setup->maxLength != NULL;
}
static inline void r5t_dmrs_ul(r5t_dmrs_t *d, const NR_SetupRelease_DMRS_UplinkConfig_t *s, uint32_t *sc)
{
  memset(d, 0, sizeof(*d));
  if (!s)
    return;
  if (!s->choice.setup) { *sc |= R5T_S_DMRS; return; }
  d->present = 1, d->has_type = s->choice.setup->dmrs_Type != NULL, d->has_maxlen = s->choice.setup->maxLength != NULL;
  d->has_ptrs = s->choice.setup->phaseTrackingRS != NULL;
}
static inline void r5t_cset(r5t_cset_t *c, const NR_ControlResourceSet_t *x)
{
  memset(c, 0, sizeof(*c));
  c->id = (int16_t)x->controlResourceSetId;
  for (int i = 0; i < 6 && i < (int)x->frequencyDomainResources.size; i++)
    c->fdr[i] = x->frequencyDomainResources.buf[i];
  c->duration = (uint8_t)x->duration;
  c->interleaved = x->cce_REG_MappingType.present == NR_ControlResourceSet__cce_REG_MappingType_PR_interleaved;
  if (c->interleaved && x->cce_REG_MappingType.choice.interleaved) {
    const struct NR_ControlResourceSet__cce_REG_MappingType__interleaved *il = x->cce_REG_MappingType.choice.interleaved;
    c->reg_bundle = (uint8_t)il->reg_BundleSize, c->il_size = (uint8_t)il->interleaverSize;
    if (il->shiftIndex) c->has_shift = 1, c->shift = (uint16_t)*il->shiftIndex;
  }
  c->precoder = (uint8_t)x->precoderGranularity;
  c->has_tci = x->tci_PresentInDCI != NULL;
  if (x->pdcch_DMRS_ScramblingID) c->has_scr = 1, c->scr = (uint16_t)*x->pdcch_DMRS_ScramblingID;
  if (x->ext1) {
    c->has_ext1 = 1;
    if (x->ext1->rb_Offset_r16) c->has_rbo = 1, c->rbo = (uint8_t)*x->ext1->rb_Offset_r16;
  }
}

static inline uint32_t r5t_cfg_fill(r5t_cfg_t *t, const r5c_pccfg_t *pc, const NR_UE_MAC_INST_t *mac, uint32_t gen, uint32_t act_abs)
{
  memset(t, 0, sizeof(*t));
  t->magic = R5T_MAGIC, t->ver = R5T_VER, t->gen = gen, t->act_abs = act_abs, t->pc_csum = pc->csum;
  uint32_t sc = 0;
  t->crnti = mac->crnti, t->physCellId = (uint16_t)mac->physCellId;
  t->t0_num_rbs = (uint16_t)mac->type0_PDCCH_CSS_config.num_rbs, t->t0_cset_start_rb = (uint16_t)mac->type0_PDCCH_CSS_config.cset_start_rb;
  t->ra_state = (uint8_t)mac->ra.ra_state;
  t->has_mib = mac->mib != NULL;
  if (mac->mib) t->scs_common = (uint8_t)mac->mib->subCarrierSpacingCommon;
  t->fr2 = mac->frequency_range == FR2;
  t->harq_cb = (uint8_t)mac->pdsch_HARQ_ACK_Codebook;
  if (get_softmodem_params()->phy_test) sc |= R5T_S_PHYTEST;
  const NR_UE_DL_BWP_t *dl = mac->current_DL_BWP;
  const NR_UE_UL_BWP_t *ul = mac->current_UL_BWP;
  if (!dl) sc |= R5T_S_NO_DL_BWP;
  if (!ul) sc |= R5T_S_NO_UL_BWP;
  t->bwp_id = (uint8_t)(dl ? dl->bwp_id : 0);
  if (dl) {
    t->dl_size = dl->BWPSize, t->dl_start = dl->BWPStart, t->dl_scs = (uint8_t)dl->scs, t->dl_has_cp = dl->cyclicprefix != NULL;
    if (dl->tdaList_Common) t->dl_has_tdac = 1, t->dl_n_tdac = (uint8_t)dl->tdaList_Common->list.count;
    const NR_PDSCH_Config_t *p = dl->pdsch_Config;
    if (p) {
      t->has_pdsch = 1;
      t->pd_rbg = (uint8_t)p->rbg_Size, t->pd_ra = (uint8_t)p->resourceAllocation;
      if (p->pdsch_TimeDomainAllocationList && p->pdsch_TimeDomainAllocationList->choice.setup)
        t->pd_has_tda = 1, t->pd_n_tda = (uint8_t)p->pdsch_TimeDomainAllocationList->choice.setup->list.count;
      else if (p->pdsch_TimeDomainAllocationList) sc |= R5T_S_DMRS;
      t->pd_vrb = p->vrb_ToPRB_Interleaver != NULL;
      t->pd_dynbundle = p->prb_BundlingType.present == NR_PDSCH_Config__prb_BundlingType_PR_dynamicBundling;
      t->pd_rm1 = p->rateMatchPatternGroup1 != NULL, t->pd_rm2 = p->rateMatchPatternGroup2 != NULL;
      if (p->aperiodic_ZP_CSI_RS_ResourceSetsToAddModList)
        t->pd_has_azp = 1, t->pd_n_azp = (uint8_t)p->aperiodic_ZP_CSI_RS_ResourceSetsToAddModList->list.count;
      if (p->maxNrofCodeWordsScheduledByDCI) t->pd_has_maxcw = 1, t->pd_maxcw = (uint8_t)*p->maxNrofCodeWordsScheduledByDCI;
      t->pd_harq5 = p->ext3 && p->ext3->harq_ProcessNumberSizeDCI_1_1_r17;
      r5t_dmrs_dl(&t->pd_dmrsA, p->dmrs_DownlinkForPDSCH_MappingTypeA, &sc);
      r5t_dmrs_dl(&t->pd_dmrsB, p->dmrs_DownlinkForPDSCH_MappingTypeB, &sc);
    }
  }
  if (ul) {
    t->ul_size = ul->BWPSize, t->ul_start = ul->BWPStart;
    if (ul->tdaList_Common) t->ul_has_tdac = 1, t->ul_n_tdac = (uint8_t)ul->tdaList_Common->list.count;
    t->ul_msg3tp = ul->rach_ConfigCommon && ul->rach_ConfigCommon->msg3_transformPrecoder;
    if (ul->configuredGrantConfig) {
      t->ul_has_cg = 1;
      if (ul->configuredGrantConfig->transformPrecoder) t->ul_cg_has_tp = 1, t->ul_cg_tp = (uint8_t)*ul->configuredGrantConfig->transformPrecoder;
    }
    const NR_PUSCH_Config_t *p = ul->pusch_Config;
    if (p) {
      t->has_pusch = 1;
      t->pu_has_rbg = p->rbg_Size != NULL, t->pu_ra = (uint8_t)p->resourceAllocation;
      if (p->pusch_TimeDomainAllocationList && p->pusch_TimeDomainAllocationList->choice.setup)
        t->pu_has_tda = 1, t->pu_n_tda = (uint8_t)p->pusch_TimeDomainAllocationList->choice.setup->list.count;
      else if (p->pusch_TimeDomainAllocationList) sc |= R5T_S_DMRS;
      t->pu_fh = p->frequencyHopping != NULL;
      if (p->txConfig) t->pu_has_tx = 1, t->pu_tx = (uint8_t)*p->txConfig;
      if (p->maxRank) t->pu_has_rank = 1, t->pu_rank = (uint8_t)*p->maxRank;
      if (p->codebookSubset) t->pu_has_cbs = 1, t->pu_cbs = (uint8_t)*p->codebookSubset;
      if (p->ext1 && p->ext1->ul_FullPowerTransmission_r16) t->pu_has_fp = 1, t->pu_fp = (uint8_t)*p->ext1->ul_FullPowerTransmission_r16;
      if (p->transformPrecoder) t->pu_has_tp = 1, t->pu_tp = (uint8_t)*p->transformPrecoder;
      if (p->uci_OnPUSCH) {
        if (!p->uci_OnPUSCH->choice.setup || !p->uci_OnPUSCH->choice.setup->betaOffsets)
          sc |= R5T_S_UCI;
        else
          t->pu_has_uci = 1, t->pu_beta_present = (uint8_t)p->uci_OnPUSCH->choice.setup->betaOffsets->present;
      }
      t->pu_harq5 = p->ext2 && p->ext2->harq_ProcessNumberSizeDCI_0_1_r17;
      r5t_dmrs_ul(&t->pu_dmrsA, p->dmrs_UplinkForPUSCH_MappingTypeA, &sc);
      r5t_dmrs_ul(&t->pu_dmrsB, p->dmrs_UplinkForPUSCH_MappingTypeB, &sc);
    }
    if (ul->pucch_Config) {
      t->has_pucch = 1;
      if (ul->pucch_Config->dl_DataToUL_ACK) t->pc_has_k1 = 1, t->pc_n_k1 = (uint8_t)ul->pucch_Config->dl_DataToUL_ACK->list.count;
    }
    const NR_SRS_Config_t *s = ul->srs_Config;
    if (s) {
      t->has_srs = 1;
      if (!s->srs_ResourceSetToAddModList || s->srs_ResourceSetToAddModList->list.count > R5T_MAXSRS)
        sc |= R5T_S_SRS;
      else {
        t->srs_nsets = (uint8_t)s->srs_ResourceSetToAddModList->list.count;
        int cb = 0;
        for (int i = 0; i < t->srs_nsets; i++) {
          t->srs_usage[i] = (uint8_t)s->srs_ResourceSetToAddModList->list.array[i]->usage;
          cb |= t->srs_usage[i] == NR_SRS_ResourceSet__usage_codebook;
        }
        if (s->srs_ResourceToAddModList) {
          const int nr = s->srs_ResourceToAddModList->list.count;
          t->srs_nres = (uint8_t)(nr > R5T_MAXSRS ? R5T_MAXSRS : nr);
          for (int i = 0; i < t->srs_nres; i++)
            t->srs_ports[i] = (uint8_t)s->srs_ResourceToAddModList->list.array[i]->nrofSRS_Ports;
          if (nr > R5T_MAXSRS) sc |= R5T_S_SRS;
        } else if (cb)
          sc |= R5T_S_SRS; /* OAI dereferences srs_ResourceToAddModList for a codebook set */
        /* the 0_1 SRI width > 0 makes get_pusch_nb_antenna_ports read the last decoded SRI value (mac state): out of scope */
        int ncb = 0;
        for (int i = 0; i < t->srs_nsets; i++) ncb += t->srs_usage[i] == NR_SRS_ResourceSet__usage_codebook;
        if (p && p->txConfig && *p->txConfig == NR_PUSCH_Config__txConfig_codebook && ncb > 1) sc |= R5T_S_SRI;
      }
    }
  }
  const NR_UE_ServingCell_Info_t *si = &mac->sc_info;
  if (si->pdsch_CGB_Transmission && !(dl && dl->pdsch_Config)) sc |= R5T_S_NULL; /* nr_dci_size 1_1 CBGTI: pdsch_Config->... */
  if (ul && ul->pusch_Config && !ul->pusch_Config->maxRank
      && !(ul->pusch_Config->txConfig && *ul->pusch_Config->txConfig == NR_PUSCH_Config__txConfig_nonCodebook)
      && t->has_srs && t->srs_nres > 0) { /* compute_precoding_info_size: *maxRank when the codebook resource has > 1 port */
    int cb = 0;
    for (int i = 0; i < t->srs_nsets; i++) cb |= t->srs_usage[i] == NR_SRS_ResourceSet__usage_codebook;
    if (cb && t->srs_ports[0] > 0) sc |= R5T_S_NULL;
  }
  t->has_ccs = si->crossCarrierSchedulingConfig != NULL, t->has_sul = si->supplementaryUplink != NULL;
  if (si->pdsch_CGB_Transmission) {
    t->has_pd_cbg = 1, t->pd_cbg_max = (uint8_t)si->pdsch_CGB_Transmission->maxCodeBlockGroupsPerTransportBlock;
    t->pd_cbg_flush = si->pdsch_CGB_Transmission->codeBlockGroupFlushIndicator != 0;
  }
  if (si->nrofHARQ_ProcessesForPDSCH) t->has_nharq_pd = 1, t->nharq_pd = (uint8_t)*si->nrofHARQ_ProcessesForPDSCH;
  t->has_nharq_pd17 = si->nrofHARQ_ProcessesForPDSCH_v1700 != NULL, t->has_nharq_pu17 = si->nrofHARQ_ProcessesForPUSCH_r17 != NULL;
  if (si->pusch_CGB_Transmission) t->has_pu_cbg = 1, t->pu_cbg_max = (uint8_t)si->pusch_CGB_Transmission->maxCodeBlockGroupsPerTransportBlock;
  if (si->maxMIMO_Layers_PUSCH) t->has_maxmimo_pu = 1, t->maxmimo_pu = (uint8_t)*si->maxMIMO_Layers_PUSCH;
  if (si->csi_MeasConfig) {
    t->has_csimeas = 1;
    if (si->csi_MeasConfig->reportTriggerSize) t->has_rts = 1, t->rts = (uint8_t)*si->csi_MeasConfig->reportTriggerSize;
  }
  t->init_dl_size = si->initial_dl_BWPSize, t->init_ul_size = si->initial_ul_BWPSize;
  t->n_dl_bwp = (uint8_t)si->n_dl_bwp, t->n_ul_bwp = (uint8_t)si->n_ul_bwp;
  /* CORESETs: coreset0 first, then the BWP's common CORESET, then list_Coreset (ue_get_coreset's lookup order is preserved by
     the R5 builder: commonControlResourceSet is checked first, then the list in order) */
  const NR_BWP_PDCCH_t *pp = &mac->config_BWP_PDCCH[dl ? dl->bwp_id : 0];
  t->ccs_idx = 255;
  int n = 0;
  if (mac->coreset0) { r5t_cset(&t->cs[n++], mac->coreset0); t->cs0_present = 1; }
  if (pp->commonControlResourceSet) { t->ccs_idx = (uint8_t)n; r5t_cset(&t->cs[n++], pp->commonControlResourceSet); }
  if (n + pp->list_Coreset.count > R5T_MAXCS)
    sc |= R5T_S_CSET;
  else
    for (int i = 0; i < pp->list_Coreset.count; i++)
      r5t_cset(&t->cs[n++], pp->list_Coreset.array[i]);
  t->n_cs = (uint8_t)n;
  /* search spaces = pc->ss[] */
  const NR_SearchSpace_t *o[R5T_MAXSS];
  const int ns = r5t_ss_objs(mac, pp, o, R5T_MAXSS);
  if (ns != pc->n_ss)
    sc |= R5T_S_PCCFG;
  else {
    t->n_ss = (uint8_t)ns;
    for (int i = 0; i < ns; i++) {
      const NR_SearchSpace_t *s = o[i];
      r5t_ss_t *x = &t->ss[i];
      x->id = (int16_t)s->searchSpaceId;
      x->cset_id = (int16_t)(s->controlResourceSetId ? *s->controlResourceSetId : -1);
      if (x->id != pc->ss[i].id) sc |= R5T_S_PCCFG;
      if (!s->searchSpaceType || !s->controlResourceSetId || !s->nrofCandidates) { sc |= R5T_S_SS; continue; }
      x->type = (uint8_t)s->searchSpaceType->present;
      if (x->type == NR_SearchSpace__searchSpaceType_PR_common) {
        if (!s->searchSpaceType->choice.common) sc |= R5T_S_SS;
        else x->fmt = s->searchSpaceType->choice.common->dci_Format0_0_AndFormat1_0 != NULL;
      } else if (x->type == NR_SearchSpace__searchSpaceType_PR_ue_Specific) {
        if (!s->searchSpaceType->choice.ue_Specific) sc |= R5T_S_SS;
        else x->fmt = (uint8_t)s->searchSpaceType->choice.ue_Specific->dci_Formats;
      } else
        sc |= R5T_S_SS;
      const BIT_STRING_t *ms = s->monitoringSymbolsWithinSlot;
      if (ms && ms->buf) {
        x->msym_size = (uint8_t)(ms->size > 2 ? 2 : ms->size);
        x->msym[0] = ms->buf[0];
        if (ms->size >= 2) x->msym[1] = ms->buf[1];
      }
      x->ncand[0] = (uint8_t)s->nrofCandidates->aggregationLevel1, x->ncand[1] = (uint8_t)s->nrofCandidates->aggregationLevel2;
      x->ncand[2] = (uint8_t)s->nrofCandidates->aggregationLevel4, x->ncand[3] = (uint8_t)s->nrofCandidates->aggregationLevel8;
      x->ncand[4] = (uint8_t)s->nrofCandidates->aggregationLevel16;
      /* the CORESET must exist where OAI looks (ue_get_coreset asserts otherwise) */
      if (x->cset_id > 0) {
        int f = pp->commonControlResourceSet && pp->commonControlResourceSet->controlResourceSetId == x->cset_id;
        for (int k = 0; k < pp->list_Coreset.count && !f; k++) f = pp->list_Coreset.array[k]->controlResourceSetId == x->cset_id;
        if (!f) sc |= R5T_S_CSET;
      } else if (!mac->coreset0)
        sc |= R5T_S_CSET;
    }
  }
  t->scope = sc;
  t->csum = r5t_cfg_csum(t);
  return sc;
}
#endif
