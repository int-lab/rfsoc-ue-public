/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_ulcfg_a53.h: Fills the HARQ-ACK / PUCCH configuration record from OAI's live MAC.
 */
/* the caller holds mac->if_mutex, as r5c_dlcfg_fill. The ONLY writer of the record; compiled with OAI's headers.
 * Returns r5c_ulcfg_t.refuse (0 = in scope). */
#ifndef R5C_ULCFG_A53_H
#define R5C_ULCFG_A53_H
#include <string.h>
#include "r5c_ulcfg.h"

static inline int r5c_ulcfg_fill(r5c_ulcfg_t *c, const NR_UE_MAC_INST_t *m, uint32_t gen, uint32_t mac_applies, int maxpos)
{
  memset(c, 0, sizeof(*c));
  int why = 0;
  c->mac_applies = mac_applies, c->maxpos = maxpos;
  c->pci = (uint16_t)m->physCellId, c->crnti = m->crnti;
  c->spf = (int8_t)m->frame_structure.numb_slots_frame;
  c->state = (int8_t)m->state;
  if (m->state != UE_CONNECTED) why |= R5C_UL_NOT_CONNECTED;
  if (c->spf != 20) why |= R5C_UL_SPF; /* mu 1 (the glue's F-ACK rule) */
  c->codebook = (int8_t)m->pdsch_HARQ_ACK_Codebook;
  c->spatial_bundling = m->harq_ACK_SpatialBundlingPUCCH;
  c->cbg = m->sc_info.pdsch_CGB_Transmission != NULL;
  c->nharq_ie = m->sc_info.nrofHARQ_ProcessesForPDSCH ? (int8_t)*m->sc_info.nrofHARQ_ProcessesForPDSCH : -1;
  c->nharq_v1700 = m->sc_info.nrofHARQ_ProcessesForPDSCH_v1700 ? (int8_t)*m->sc_info.nrofHARQ_ProcessesForPDSCH_v1700 : -1;
  if (m->sc_info.downlinkHARQ_FeedbackDisabled_r17) {
    const BIT_STRING_t *b = m->sc_info.downlinkHARQ_FeedbackDisabled_r17;
    c->fbdis_present = 1;
    for (size_t i = 0; i < 4 && i < b->size; i++) c->fbdis[i] = b->buf[i];
  }
  const NR_UE_DL_BWP_t *dl = m->current_DL_BWP;
  c->max_cw = dl && dl->pdsch_Config && dl->pdsch_Config->maxNrofCodeWordsScheduledByDCI
                  ? (int8_t)*dl->pdsch_Config->maxNrofCodeWordsScheduledByDCI : -1;
  const NR_UE_UL_BWP_t *u = m->current_UL_BWP;
  if (!u) {
    c->refuse = why | R5C_UL_NO_BWP;
    return c->refuse;
  }
  c->ul_cfg_ok = 1;
  c->ul_bwp_size = u->BWPSize, c->ul_bwp_start = u->BWPStart, c->ul_scs = (int8_t)u->scs;
  const NR_PUCCH_ConfigCommon_t *pcc = u->pucch_ConfigCommon;
  if (!pcc) {
    why |= R5C_UL_NO_PUCCHCOMMON;
  } else {
    c->res_common = pcc->pucch_ResourceCommon ? (int16_t)*pcc->pucch_ResourceCommon : -1;
    c->group_hop = (int16_t)pcc->pucch_GroupHopping;
    c->hopping_id = pcc->hoppingId ? (int32_t)*pcc->hoppingId : -1;
  }
  const NR_PUSCH_Config_t *pu = u->pusch_Config;
  if (pu) {
    c->has_pusch_cfg = 1;
    c->pusch_data_scr = pu->dataScramblingIdentityPUSCH ? (int32_t)*pu->dataScramblingIdentityPUSCH : -1;
    c->uci_on_pusch = pu->uci_OnPUSCH != NULL;
    const struct NR_SetupRelease_DMRS_UplinkConfig *s[2] = {pu->dmrs_UplinkForPUSCH_MappingTypeA, pu->dmrs_UplinkForPUSCH_MappingTypeB};
    int32_t *pr[2] = {&c->dmrs_a_present, &c->dmrs_b_present}, *tp[2] = {&c->dmrs_a_tpd, &c->dmrs_b_tpd},
            *sc[2] = {&c->dmrs_a_scr0, &c->dmrs_b_scr0};
    for (int k = 0; k < 2; k++) {
      *sc[k] = -1;
      if (!s[k]) continue;
      *pr[k] = 1; /* OAI's nr_ue_configure_pucch reads choice.setup without checking present (as here) */
      const NR_DMRS_UplinkConfig_t *d = s[k]->choice.setup;
      if (d && d->transformPrecodingDisabled) {
        *tp[k] = 1;
        *sc[k] = d->transformPrecodingDisabled->scramblingID0 ? (int32_t)*d->transformPrecodingDisabled->scramblingID0 : -1;
      }
    }
  }
  const NR_PUCCH_Config_t *pc = u->pucch_Config;
  if (pc) {
    c->has_pucch_cfg = 1;
    if (pc->resourceToAddModList) {
      const int n = pc->resourceToAddModList->list.count;
      if (n > R5C_UL_NRES) why |= R5C_UL_RES;
      c->nres = (int8_t)(n > R5C_UL_NRES ? R5C_UL_NRES : n);
      for (int i = 0; i < c->nres; i++) {
        const NR_PUCCH_Resource_t *r = pc->resourceToAddModList->list.array[i];
        r5c_ulres_t *o = &c->res[i];
        o->id = (int16_t)r->pucch_ResourceId, o->start_prb = (int16_t)r->startingPRB;
        o->second_hop = r->secondHopPRB ? (int16_t)*r->secondHopPRB : -1;
        o->intra_hop = r->intraSlotFrequencyHopping != NULL;
        o->fmt = (uint8_t)r->format.present;
        switch (r->format.present) {
          case NR_PUCCH_Resource__format_PR_format0:
            o->ics = r->format.choice.format0->initialCyclicShift, o->nsym = r->format.choice.format0->nrofSymbols;
            o->s0 = r->format.choice.format0->startingSymbolIndex;
            break;
          case NR_PUCCH_Resource__format_PR_format1:
            o->ics = r->format.choice.format1->initialCyclicShift, o->nsym = r->format.choice.format1->nrofSymbols;
            o->s0 = r->format.choice.format1->startingSymbolIndex, o->occ = r->format.choice.format1->timeDomainOCC;
            break;
          case NR_PUCCH_Resource__format_PR_format2:
            o->nprb = r->format.choice.format2->nrofPRBs, o->nsym = r->format.choice.format2->nrofSymbols;
            o->s0 = r->format.choice.format2->startingSymbolIndex;
            break;
          case NR_PUCCH_Resource__format_PR_format3:
            o->nprb = r->format.choice.format3->nrofPRBs, o->nsym = r->format.choice.format3->nrofSymbols;
            o->s0 = r->format.choice.format3->startingSymbolIndex;
            break;
          case NR_PUCCH_Resource__format_PR_format4:
            o->nsym = r->format.choice.format4->nrofSymbols, o->occ_len = r->format.choice.format4->occ_Length;
            o->occ_idx = r->format.choice.format4->occ_Index, o->s0 = r->format.choice.format4->startingSymbolIndex;
            break;
          default:
            why |= R5C_UL_RES;
        }
      }
    }
    if (pc->resourceSetToAddModList) {
      c->has_sets = 1;
      const int n = pc->resourceSetToAddModList->list.count;
      if (n > R5C_UL_NSET) why |= R5C_UL_SET;
      c->nsets = (int8_t)(n > R5C_UL_NSET ? R5C_UL_NSET : n);
      for (int i = 0; i < c->nsets; i++) {
        const NR_PUCCH_ResourceSet_t *s = pc->resourceSetToAddModList->list.array[i];
        r5c_ulset_t *o = &c->set[i];
        o->set_id = (int16_t)s->pucch_ResourceSetId;
        o->max_payload = s->maxPayloadSize ? (int16_t)*s->maxPayloadSize : -1;
        const int k = s->resourceList.list.count;
        if (k > R5C_UL_SETN) why |= R5C_UL_SET;
        o->n = (int16_t)(k > R5C_UL_SETN ? R5C_UL_SETN : k);
        for (int j = 0; j < o->n; j++) o->res_id[j] = (int16_t)*s->resourceList.list.array[j];
      }
    }
    const struct NR_SetupRelease_PUCCH_FormatConfig *f[4] = {pc->format1, pc->format2, pc->format3, pc->format4};
    for (int k = 0; k < 4; k++) {
      r5c_ulfmt_t *o = &c->fmt[k];
      o->max_code_rate = o->simul_csi = o->add_dmrs = o->pi2bpsk = o->inter_hop = o->nrof_slots = -1;
      if (!f[k] || !f[k]->choice.setup) continue;
      const NR_PUCCH_FormatConfig_t *x = f[k]->choice.setup;
      o->present = 1;
      if (x->maxCodeRate) o->max_code_rate = (int8_t)*x->maxCodeRate;
      if (x->simultaneousHARQ_ACK_CSI) o->simul_csi = (int8_t)*x->simultaneousHARQ_ACK_CSI;
      if (x->additionalDMRS) o->add_dmrs = (int8_t)*x->additionalDMRS;
      if (x->pi2BPSK) o->pi2bpsk = (int8_t)*x->pi2BPSK;
      if (x->interslotFrequencyHopping) o->inter_hop = (int8_t)*x->interslotFrequencyHopping;
      if (x->nrofSlots) o->nrof_slots = (int8_t)*x->nrofSlots;
    }
  }
  if (c->codebook != NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic) why |= R5C_UL_CODEBOOK;
  if (c->cbg) why |= R5C_UL_CBG;
  if (c->max_cw == 2) why |= R5C_UL_TWOCW; /* F-ACK scope: one codeword (the tested cell) */
  if (c->fbdis_present) why |= R5C_UL_FBDIS;
  if (c->uci_on_pusch) why |= R5C_UL_UCIPUSCH;
  c->refuse = why;
  r5c_ulcfg_seal(c, gen);
  return why;
}
#endif
