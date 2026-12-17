/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_pccfg_a53.h: Fills the PDCCH configuration record from OAI's live MAC.
 */
/*   r5c_pccfg_fill      the ASN.1 part of r5c_pccfg_t from OAI's live MAC (caller holds mac->if_mutex): scope flags, C-RNTI,
 *                       slots per frame, the BWP's list_SS in OAI's order, the common search spaces the connected-mode fallback
 *                       can pick (ra / otherSI / paging via OAI's own lookup rule) and SS0. Templates are NOT filled here: the
 *                       learner (r5c_pc_learn, r5c_pdcch.c) takes them from OAI's own per-slot output.
 *   r5c_pcrel_from_oai  one OAI DCI-config PDU (phy_pdcch_config.pdcch_config[k]) -> r5c_pcrel_t (the learner's / log's form). */
#ifndef R5C_PCCFG_A53_H
#define R5C_PCCFG_A53_H
#include <string.h>
#include "r5c_pccfg.h"

static inline void r5c_pcrel_from_oai(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *r, r5c_pcrel_t *o)
{
  memset(o, 0, sizeof(*o));
  r5c_pcstat_t *s = &o->s;
  s->rnti = r->rnti, s->BWPSize = r->BWPSize, s->BWPStart = r->BWPStart, s->SubcarrierSpacing = r->SubcarrierSpacing;
  memcpy(s->fdr, r->coreset.frequency_domain_resource, 6);
  s->rb_offset = r->coreset.rb_offset, s->StartSymbolBitmap = r->coreset.StartSymbolBitmap, s->duration = r->coreset.duration;
  s->CceRegMappingType = r->coreset.CceRegMappingType, s->RegBundleSize = r->coreset.RegBundleSize;
  s->InterleaverSize = r->coreset.InterleaverSize, s->ShiftIndex = r->coreset.ShiftIndex, s->CoreSetType = r->coreset.CoreSetType;
  s->precoder_granularity = r->coreset.precoder_granularity, s->pdcch_dmrs_scrambling_id = r->coreset.pdcch_dmrs_scrambling_id;
  s->scrambling_rnti = r->coreset.scrambling_rnti, s->num_dci_options = r->num_dci_options;
  for (int i = 0; i < 2; i++)
    s->dci_length[i] = r->dci_length_options[i], s->dci_format[i] = (uint32_t)r->dci_format_options[i], s->ss_type[i] = r->ss_type_options[i];
  o->ncand = r->number_of_candidates;
  for (int j = 0; j < r->number_of_candidates && j < R5C_PC_MAXCAND; j++)
    o->L[j] = r->L[j], o->CCE[j] = r->CCE[j];
}

/* one ASN.1 search space -> r5c_pcss_t; a member OAI dereferences unchecked / asserts on -> scope */
static inline void r5c_pcss_from_asn(r5c_pcss_t *o, const NR_SearchSpace_t *ss, uint32_t *scope)
{
  memset(o, 0, sizeof(*o));
  o->id = (int32_t)ss->searchSpaceId;
  if (ss->controlResourceSetId)
    o->cset_id = (int32_t)*ss->controlResourceSetId;
  else
    *scope |= R5C_PCS_PERIOD;
  if (ss->searchSpaceType)
    o->type = (uint8_t)ss->searchSpaceType->present;
  else
    *scope |= R5C_PCS_PERIOD;
  const struct NR_SearchSpace__monitoringSlotPeriodicityAndOffset *po = ss->monitoringSlotPeriodicityAndOffset;
  if (!po || po->present < NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1
      || po->present > NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl2560)
    *scope |= R5C_PCS_PERIOD; /* get_monitoring_period_offset: AssertFatal */
  else {
    o->po_present = (uint8_t)po->present;
    o->po_value = po->present == NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1 ? 0 : (uint16_t)po->choice.sl2;
  }
  if (ss->duration)
    o->has_dur = 1, o->duration = (uint16_t)*ss->duration;
  if (ss->nrofCandidates) {
    o->ncand_present = 1;
    o->ncand[0] = (uint8_t)ss->nrofCandidates->aggregationLevel1, o->ncand[1] = (uint8_t)ss->nrofCandidates->aggregationLevel2;
    o->ncand[2] = (uint8_t)ss->nrofCandidates->aggregationLevel4, o->ncand[3] = (uint8_t)ss->nrofCandidates->aggregationLevel8;
    o->ncand[4] = (uint8_t)ss->nrofCandidates->aggregationLevel16;
  } else
    *scope |= R5C_PCS_PERIOD;
  const BIT_STRING_t *ms = ss->monitoringSymbolsWithinSlot;
  o->msym_ok = ms && ms->buf && ms->size >= 2;
}

/* ss[] index for a common SS id as ue_dci_configuration resolves it (get_common_search_space, config_ue.c:641): -1 for id -1;
   SS0 for id 0; the BWP's list_common_SS entry otherwise (missing: OAI asserts -> scope) */
static inline int r5c_pccfg_css(r5c_pccfg_t *c, const NR_UE_MAC_INST_t *mac, const NR_BWP_PDCCH_t *pp, long id,
                                const NR_SearchSpace_t **seen, uint32_t *scope)
{
  if (id < 0)
    return -1;
  const NR_SearchSpace_t *ss = NULL;
  if (id == 0)
    ss = mac->search_space_zero;
  else
    for (int i = 0; i < pp->list_common_SS.count; i++)
      if (pp->list_common_SS.array[i]->searchSpaceId == id) {
        ss = pp->list_common_SS.array[i];
        break;
      }
  if (!ss) {
    if (id != 0)
      *scope |= R5C_PCS_LIST;
    return -1; /* id 0 with no SS0: is_ss_monitor_occasion(NULL) = false, as -1 here */
  }
  for (int i = 0; i < c->n_ss; i++)
    if (seen[i] == ss)
      return i;
  if (c->n_ss >= R5C_PC_MAXSS) {
    *scope |= R5C_PCS_LIST;
    return -1;
  }
  seen[c->n_ss] = ss;
  r5c_pcss_from_asn(&c->ss[c->n_ss], ss, scope);
  return c->n_ss++;
}

/* fill the ASN.1 part (caller holds mac->if_mutex). sym = the fabric cell's symbols per slot (0 = no cell). Returns c->scope. */
static inline uint32_t r5c_pccfg_fill(r5c_pccfg_t *c, const NR_UE_MAC_INST_t *mac, int sym, uint32_t mac_applies)
{
  memset(c, 0, sizeof(*c));
  c->magic = R5C_PC_MAGIC, c->ver = R5C_PC_VER, c->mac_applies = mac_applies;
  c->css_ra = c->css_osi = c->css_pag = c->ss0 = -1;
  uint32_t sc = 0;
  if (mac->state != UE_CONNECTED) sc |= R5C_PCS_NOT_CONNECTED;
  if (mac->get_sib1) sc |= R5C_PCS_SIB1;
  for (int i = 0; i < MAX_SI_GROUPS; i++)
    if (mac->get_otherSI[i]) sc |= R5C_PCS_OTHERSI;
  if (mac->ra.ra_state == nrRA_WAIT_RAR) sc |= R5C_PCS_RA;
  if (!mac->mib) sc |= R5C_PCS_NO_MIB;
  if (mac->update_pdcch_config) sc |= R5C_PCS_UPDATE;
  if (sym <= 0) sc |= R5C_PCS_NO_CELL;
  const NR_UE_DL_BWP_t *bwp = mac->current_DL_BWP;
  const int scs = bwp ? bwp->scs : mac->numerology;
  const int spf = get_slots_per_frame_from_scs(scs);
  if (spf < 10 || spf > 80) sc |= R5C_PCS_SCS;
  c->spf = (uint16_t)spf, c->sym = (uint16_t)(sym > 0 ? sym : 0), c->crnti = mac->crnti;
  const NR_BWP_PDCCH_t *pp = &mac->config_BWP_PDCCH[bwp ? bwp->bwp_id : 0];
  const NR_SearchSpace_t *seen[R5C_PC_MAXSS] = {0};
  if (pp->list_SS.count > FAPI_NR_MAX_SS_PER_BWP || pp->list_SS.count >= R5C_PC_MAXSS) {
    sc |= R5C_PCS_LIST;
  } else {
    for (int i = 0; i < pp->list_SS.count; i++) {
      seen[i] = pp->list_SS.array[i];
      r5c_pcss_from_asn(&c->ss[i], pp->list_SS.array[i], &sc);
    }
    c->n_uss = c->n_ss = (uint8_t)pp->list_SS.count;
    if (mac->search_space_zero) {
      /* SS0 first among the common ones (the final fallback); deduplicated against the ids below */
      seen[c->n_ss] = mac->search_space_zero;
      r5c_pcss_from_asn(&c->ss[c->n_ss], mac->search_space_zero, &sc);
      c->ss0 = (int8_t)c->n_ss++;
    } else
      sc |= R5C_PCS_NO_SS0;
    c->css_ra = (int8_t)r5c_pccfg_css(c, mac, pp, pp->ra_SS_id, seen, &sc);
    c->css_osi = (int8_t)r5c_pccfg_css(c, mac, pp, pp->otherSI_SS_id, seen, &sc);
    c->css_pag = (int8_t)r5c_pccfg_css(c, mac, pp, pp->paging_SS_id, seen, &sc);
  }
  c->scope = sc;
  return sc;
}
#endif
