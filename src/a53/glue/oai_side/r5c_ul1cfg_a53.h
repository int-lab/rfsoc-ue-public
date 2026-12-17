/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_ul1cfg_a53.h: Fills the uplink configuration record from OAI's live MAC.
 */
/* the caller holds mac->if_mutex, as r5c_dlcfg_fill / r5c_ulcfg_fill + the glue's PHY / cell view (the job's inputs
 * that are not in OAI's MAC). The ONLY writer of the record; compiled with OAI's headers. Returns r5c_ul1cfg_t.scope
 * (0 = the R5 may serve C-RNTI DCI 0_1). n_rb_ul / gain / dl_slot_mask / fdd: the glue's g_cell.ul.cell.n_rb_ul,
 * ul_gain(), ul_slot_is_dl(&ue->nrUE_config, s), FDD. */
#ifndef R5C_UL1CFG_A53_H
#define R5C_UL1CFG_A53_H
#include <string.h>
#include "r5c_ul1cfg.h"

static inline void r5c_ul1cfg_dmrs(r5c_dmrs_ul_t *o, const struct NR_SetupRelease_DMRS_UplinkConfig *s)
{
  memset(o, 0, sizeof(*o));
  if (!s)
    return;
  o->present = 1; /* OAI reads ->choice.setup without the present check (nr_config_pusch_pdu, ul_ports_config) */
  const NR_DMRS_UplinkConfig_t *d = s->choice.setup;
  if (!d)
    return;
  if (d->dmrs_Type) o->has_type = 1, o->type = (uint8_t)*d->dmrs_Type;
  if (d->dmrs_AdditionalPosition) o->has_addpos = 1, o->addpos = (uint8_t)*d->dmrs_AdditionalPosition;
  if (d->maxLength) o->has_maxlen = 1, o->maxlen = (uint8_t)*d->maxLength;
  o->has_ptrs = d->phaseTrackingRS != NULL;
  if (d->transformPrecodingDisabled) {
    o->has_tpd = 1;
    if (d->transformPrecodingDisabled->scramblingID0) o->has_scr0 = 1, o->scr0 = (uint16_t)*d->transformPrecodingDisabled->scramblingID0;
    if (d->transformPrecodingDisabled->scramblingID1) o->has_scr1 = 1, o->scr1 = (uint16_t)*d->transformPrecodingDisabled->scramblingID1;
  }
  if (d->transformPrecodingEnabled) {
    o->has_tpe = 1;
    if (d->transformPrecodingEnabled->nPUSCH_Identity) o->has_npusch = 1, o->npusch = (uint16_t)*d->transformPrecodingEnabled->nPUSCH_Identity;
    o->has_sgh = d->transformPrecodingEnabled->sequenceGroupHopping != NULL;
    o->has_sh = d->transformPrecodingEnabled->sequenceHopping != NULL;
  }
}
static inline int r5c_ul1cfg_tda(r5c_tda_ul_t *o, const NR_PUSCH_TimeDomainResourceAllocationList_t *l)
{
  if (!l)
    return 255;
  const int n = l->list.count;
  for (int i = 0; i < n && i < R5C_UL_TDA_MAX; i++) {
    const NR_PUSCH_TimeDomainResourceAllocation_t *t = l->list.array[i];
    o[i].has_k2 = t->k2 != NULL, o[i].k2 = t->k2 ? (uint8_t)*t->k2 : 0;
    o[i].mapping = (uint8_t)t->mappingType, o[i].sliv = (uint8_t)t->startSymbolAndLength;
  }
  return n;
}

static inline uint32_t r5c_ul1cfg_fill(r5c_ul1cfg_t *c, NR_UE_MAC_INST_t *m, uint32_t mac_applies, int connected, uint16_t n_rb_ul,
                                       uint16_t gain, uint32_t dl_slot_mask, int fdd)
{
  memset(c, 0, sizeof(*c));
  uint32_t why = 0;
  c->mac_applies = mac_applies;
  if (!connected) why |= R5C_ULS_NOT_CONNECTED;
  c->crnti = m->crnti, c->ra_rnti = m->ra.ra_rnti, c->ra_t_crnti = m->ra.t_crnti, c->ra_msgb_rnti = m->ra.MsgB_rnti;
  c->ra_state = (uint8_t)m->ra.ra_state, c->ra_type = (uint8_t)m->ra.ra_type;
  c->dmrs_TypeA_Position = (uint8_t)m->dmrs_TypeA_Position;
  c->numb_slots_frame = (uint8_t)m->frame_structure.numb_slots_frame;
  c->physCellId = (uint16_t)m->physCellId;
  c->rx2tx_capability = m->rx2tx_capability;
  c->ntn_koffset = m->phy_config.config_req.ntn_config.cell_specific_k_offset;
  for (int s = 0; s < R5C_UL_SLOTS && s < m->frame_structure.numb_slots_frame; s++)
    if (is_ul_slot(s, &m->frame_structure))
      c->ul_slot_mask |= 1u << s;
  c->initial_ul_BWPStart = m->sc_info.initial_ul_BWPStart, c->initial_ul_BWPSize = m->sc_info.initial_ul_BWPSize;
  c->initial_dl_BWPSize = m->sc_info.initial_dl_BWPSize;
  c->cset0_num_rbs = (uint16_t)m->type0_PDCCH_CSS_config.num_rbs;
  if (m->current_DL_BWP) c->has_dl_bwp = 1, c->dl_BWPSize = m->current_DL_BWP->BWPSize;
  c->n_tda_common = c->n_tda_ded = 255;
  c->has_xoh = m->sc_info.xOverhead_PUSCH != NULL, c->xoh = m->sc_info.xOverhead_PUSCH ? (uint8_t)*m->sc_info.xOverhead_PUSCH : 0;
  c->has_rm = m->sc_info.rateMatching_PUSCH != NULL;
  c->has_maxmimo = m->sc_info.maxMIMO_Layers_PUSCH != NULL;
  c->maxmimo = m->sc_info.maxMIMO_Layers_PUSCH ? (uint8_t)*m->sc_info.maxMIMO_Layers_PUSCH : 0;
  c->uecap_cb = (uint8_t)m->uecap_maxMIMO_PUSCH_layers_cb, c->uecap_nocb = (uint8_t)m->uecap_maxMIMO_PUSCH_layers_nocb;
  c->ul_bw_tbslbrm = (uint32_t)m->sc_info.ul_bw_tbslbrm;
  c->n_rb_ul = n_rb_ul, c->gain = gain, c->dl_slot_mask = dl_slot_mask, c->fdd = (uint8_t)(fdd != 0);
  if (!n_rb_ul) why |= R5C_ULS_CELL;
  NR_UE_UL_BWP_t *u = m->current_UL_BWP;
  if (!u) {
    c->scope = why | R5C_ULS_NO_BWP;
    return c->scope;
  }
  c->has_ul_bwp = 1, c->scs = (uint8_t)u->scs, c->has_cp = u->cyclicprefix != NULL;
  c->BWPStart = u->BWPStart, c->BWPSize = u->BWPSize;
  c->rach_msg3_tp = u->rach_ConfigCommon && u->rach_ConfigCommon->msg3_transformPrecoder;
  c->n_tda_common = (uint8_t)r5c_ul1cfg_tda(c->tda_common, u->tdaList_Common);
  NR_PUSCH_Config_t *p = u->pusch_Config;
  if (!p) {
    c->scope = why | R5C_ULS_NO_PUSCH;
    return c->scope;
  }
  c->has_pusch = 1;
  if (p->txConfig) c->has_txconfig = 1, c->txconfig = (uint8_t)*p->txConfig;
  else why |= R5C_ULS_TXCFG;
  if (p->dataScramblingIdentityPUSCH) c->has_dsi = 1, c->dsi = (uint16_t)*p->dataScramblingIdentityPUSCH;
  if (p->frequencyHopping) c->has_fh = 1, c->fh = (uint8_t)*p->frequencyHopping;
  c->ra_type_pusch = (uint8_t)p->resourceAllocation;
  if (p->mcs_Table) c->has_mcs_table = 1, c->mcs_table = (uint8_t)*p->mcs_Table;
  if (p->mcs_TableTransformPrecoder) c->has_mcs_table_tp = 1, c->mcs_table_tp = (uint8_t)*p->mcs_TableTransformPrecoder;
  if (p->transformPrecoder) c->has_tp = 1, c->tp = (uint8_t)*p->transformPrecoder;
  if (p->maxRank) c->has_maxrank = 1, c->maxrank = (uint8_t)*p->maxRank;
  if (p->codebookSubset) c->has_cbsubset = 1, c->cbsubset = (uint8_t)*p->codebookSubset;
  c->has_tpc_acc = p->pusch_PowerControl && p->pusch_PowerControl->tpc_Accumulation;
  c->has_uci_onpusch = p->uci_OnPUSCH != NULL;
  if (p->pusch_TimeDomainAllocationList)
    c->n_tda_ded = (uint8_t)r5c_ul1cfg_tda(c->tda_ded, p->pusch_TimeDomainAllocationList->choice.setup);
  r5c_ul1cfg_dmrs(&c->dmrsA, p->dmrs_UplinkForPUSCH_MappingTypeA);
  r5c_ul1cfg_dmrs(&c->dmrsB, p->dmrs_UplinkForPUSCH_MappingTypeB);
  if (c->dmrsA.has_ptrs || c->dmrsB.has_ptrs) why |= R5C_ULS_PTRS;
  if ((c->n_tda_common != 255 && c->n_tda_common > R5C_UL_TDA_MAX) || (c->n_tda_ded != 255 && c->n_tda_ded > R5C_UL_TDA_MAX))
    why |= R5C_ULS_TDA;
  if (m->ra.ra_type == RA_2_STEP && m->ra.ra_state < nrRA_SUCCEEDED) why |= R5C_ULS_RA2;
  if (c->ntn_koffset) why |= R5C_ULS_NTN;
  /* OAI's own get_pusch_nb_antenna_ports per SRI value (only read with txConfig codebook): the fabric makes 1 layer */
  for (int s = 0; s < R5C_UL_SRI_MAX; s++) {
    c->nant_sri[s] = 1;
    if (c->has_txconfig && c->txconfig == NR_PUSCH_Config__txConfig_codebook) {
      int ok = 1;
      if (u->srs_Config) { /* OAI indexes srs_ResourceToAddModList->list.array[sri] unchecked: only valid SRIs */
        const struct NR_SRS_Config__srs_ResourceToAddModList *rl = u->srs_Config->srs_ResourceToAddModList;
        ok = rl && s < rl->list.count;
      }
      if (ok) {
        dci_field_t f = {.val = (uint32_t)s, .nbits = 4};
        c->nant_sri[s] = get_pusch_nb_antenna_ports(p, u->srs_Config, f);
      }
      if (c->nant_sri[s] > 1) why |= R5C_ULS_MIMO;
    }
  }
  /* the DCI 0_1 widths: the first slot's row; nb01_slots = the slots with exactly that row (OAI keeps UL rows between DCIs) */
  int ref = -1;
  for (int s = 0; s < R5C_UL_SLOTS && s < m->frame_structure.numb_slots_frame; s++) {
    const dci_pdu_rel15_t *d = &m->def_dci_pdu_rel15[s][NR_UL_DCI_FORMAT_0_1];
    uint8_t n[R5C_NB01_N];
    n[R5C_NB01_CARRIER] = d->carrier_indicator.nbits, n[R5C_NB01_SUL] = d->ul_sul_indicator.nbits;
    n[R5C_NB01_BWP] = d->bwp_indicator.nbits, n[R5C_NB01_TDRA] = d->time_domain_assignment.nbits;
    n[R5C_NB01_HARQ] = d->harq_pid.nbits, n[R5C_NB01_DAI0] = d->dai[0].nbits, n[R5C_NB01_DAI1] = d->dai[1].nbits;
    n[R5C_NB01_SRI] = d->srs_resource_indicator.nbits, n[R5C_NB01_PRECOD] = d->precoding_information.nbits;
    n[R5C_NB01_ANT] = d->antenna_ports.nbits, n[R5C_NB01_SRSREQ] = d->srs_request.nbits, n[R5C_NB01_CSIREQ] = d->csi_request.nbits;
    n[R5C_NB01_CBGTI] = d->cbgti.nbits, n[R5C_NB01_PTRS] = d->ptrs_dmrs_association.nbits;
    n[R5C_NB01_BETA] = d->beta_offset_indicator.nbits, n[R5C_NB01_DMRSI] = d->dmrs_sequence_initialization.nbits;
    int any = 0;
    for (int k = 0; k < R5C_NB01_N; k++)
      any |= n[k];
    if (!any)
      continue; /* no 0_1 sizes there (nr_dci_size has not run for this slot) */
    if (ref < 0)
      ref = s, memcpy(c->nb01, n, sizeof(n));
    if (!memcmp(n, c->nb01, sizeof(n)))
      c->nb01_slots |= 1u << s;
  }
  if (ref < 0) why |= R5C_ULS_NO_ROW;
  c->scope = why;
  return why;
}
#endif
