/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * fph_derive_gen.inc: The derivation itself; runs OAI's own DCI code on probe payloads.
 */
static int ctx_fmt(int ctx) { return ctx == FP_CTX_01 ? NR_UL_DCI_FORMAT_0_1 : NR_UL_DCI_FORMAT_0_0; }
static int ctx_nfapi(int ctx) { return ctx == FP_CTX_01 ? NFAPI_NR_FORMAT_0_1_AND_1_1 : NFAPI_NR_FORMAT_0_0_AND_1_0; }
static int ctx_ss(int ctx) { return ctx <= FP_CTX_00_CSS ? NR_SearchSpace__searchSpaceType_PR_common : NR_SearchSpace__searchSpaceType_PR_ue_Specific; }
static int ctx_cset(int ctx) { return ctx == FP_CTX_00_CSS0 ? NFAPI_NR_CSET_CONFIG_MIB_SIB1 : NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG; }

static NR_ControlResourceSet_t *ded_coreset(NR_UE_MAC_INST_t *mac)
{
  NR_BWP_Id_t id = mac->current_DL_BWP ? mac->current_DL_BWP->bwp_id : 0;
  NR_BWP_PDCCH_t *pc = &mac->config_BWP_PDCCH[id];
  for (int i = 0; i < pc->list_Coreset.count; i++)
    if (pc->list_Coreset.array[i]->controlResourceSetId > 0)
      return pc->list_Coreset.array[i];
  return NULL;
}

/* config_dci_pdu's size computation (nr_ue_dci_configuration.c:81-200) for one context, into def_dci_pdu_rel15[slot] */
static int ctx_size(NR_UE_MAC_INST_t *mac, int slot, int ctx)
{
  /* dlsim's phy-test UE has no CORESET 0: the dedicated CORESET stands in for context 0's size computation (the
     0_0 size in a CSS depends on the initial BWP, not on the CORESET); its TDA list is still OAI's common-list rule */
  NR_ControlResourceSet_t *cs = ctx == FP_CTX_00_CSS0 && mac->coreset0 ? mac->coreset0 : ded_coreset(mac);
  if (!cs)
    return 0;
  const int fmt = ctx_fmt(ctx), ss = ctx_ss(ctx);
  uint16_t alt = 0;
  dci_pdu_rel15_t tmp;
  if (fmt == NR_UL_DCI_FORMAT_0_0)
    alt = nr_dci_size(mac->current_DL_BWP, mac->current_UL_BWP, &mac->sc_info, mac->pdsch_HARQ_ACK_Codebook, &tmp,
                      NR_DL_DCI_FORMAT_1_0, TYPE_C_RNTI_, cs, ss, mac->type0_PDCCH_CSS_config.num_rbs, 0);
  return nr_dci_size(mac->current_DL_BWP, mac->current_UL_BWP, &mac->sc_info, mac->pdsch_HARQ_ACK_Codebook,
                     &mac->def_dci_pdu_rel15[slot][fmt], fmt, TYPE_C_RNTI_, cs, ss, mac->type0_PDCCH_CSS_config.num_rbs, alt);
}

/* our field id -> OAI's dci_pdu_rel15_t member */
static void rel15_vals(const dci_pdu_rel15_t *d, uint32_t v[FF_N])
{
  v[FF_IDENT] = d->format_indicator;
  v[FF_CARRIER] = d->carrier_indicator.val;
  v[FF_ULSUL] = d->ul_sul_indicator.val;
  v[FF_BWPI] = d->bwp_indicator.val;
  v[FF_FDRA] = d->frequency_domain_assignment.val;
  v[FF_TDRA] = d->time_domain_assignment.val;
  v[FF_HOP] = d->frequency_hopping_flag.val;
  v[FF_MCS] = d->mcs;
  v[FF_NDI] = d->ndi;
  v[FF_RV] = d->rv;
  v[FF_HARQ] = d->harq_pid.val;
  v[FF_DAI1] = d->dai[0].val;
  v[FF_DAI2] = d->dai[1].val;
  v[FF_TPC] = d->tpc;
  v[FF_SRI] = d->srs_resource_indicator.val;
  v[FF_PREC] = d->precoding_information.val;
  v[FF_AP] = d->antenna_ports.val;
  v[FF_SRS] = d->srs_request.val;
  v[FF_CSI] = d->csi_request.val;
  v[FF_CBGTI] = d->cbgti.val;
  v[FF_PTRS] = d->ptrs_dmrs_association.val;
  v[FF_BETA] = d->beta_offset_indicator.val;
  v[FF_DMRSID] = d->dmrs_sequence_initialization.val;
  v[FF_ULSCH] = d->ulsch_indicator;
}
static void rel15_zero(dci_pdu_rel15_t *d)
{
  d->format_indicator = d->mcs = d->ndi = d->rv = d->tpc = d->ulsch_indicator = 0;
  d->carrier_indicator.val = d->ul_sul_indicator.val = d->bwp_indicator.val = d->frequency_domain_assignment.val = 0;
  d->time_domain_assignment.val = d->frequency_hopping_flag.val = d->harq_pid.val = d->dai[0].val = d->dai[1].val = 0;
  d->srs_resource_indicator.val = d->precoding_information.val = d->antenna_ports.val = d->srs_request.val = 0;
  d->csi_request.val = d->cbgti.val = d->ptrs_dmrs_association.val = d->beta_offset_indicator.val = 0;
  d->dmrs_sequence_initialization.val = 0;
}

/* a DL-format payload can decode as a PDCCH order and start OAI's RA: every probe restores the MAC's RA state */
static NR_UE_MAC_INST_t *snap_mac;
static NR_UE_L2_STATE_t snap_state;
static RA_config_t snap_ra;
static void snap_take(NR_UE_MAC_INST_t *mac)
{
  snap_mac = mac;
  snap_state = mac->state;
  snap_ra = mac->ra;
}
static void snap_restore(void)
{ /* only checks: restoring OAI's RA struct after a PDCCH order would leave dangling pointers (crashed c0 at 09:55) */
  if (snap_mac && (snap_mac->state != snap_state || snap_mac->ra.ra_state != snap_ra.ra_state)) {
    printf("FATAL: an OAI probe changed the MAC / RA state\n");
    exit(3);
  }
}
/* OAI's extraction of one payload in context ctx at DL slot `slot` (sizes configured first) */
static int oai_extract(NR_UE_MAC_INST_t *mac, int ctx, int slot, uint64_t pl, uint32_t v[FF_N])
{
  const int sz = ctx_size(mac, slot, ctx);
  dci_pdu_rel15_t *d = &mac->def_dci_pdu_rel15[slot][ctx_fmt(ctx)];
  rel15_zero(d);
  uint64_t buf[2] = {pl, 0};
  const int f = fpx_extract(mac, ctx_nfapi(ctx), sz, mac->crnti, ctx_ss(ctx), (const uint8_t *)buf, slot);
  rel15_vals(d, v);
  snap_restore();
  return f;
}

static uint64_t fld_put(const fp_ctx_t *c, uint64_t pl, int f, uint32_t v)
{
  if (!c->f[f].w)
    return pl;
  const uint64_t m = ((1ull << c->f[f].w) - 1) << c->f[f].off;
  return (pl & ~m) | (((uint64_t)v << c->f[f].off) & m);
}

/* the full OAI DCI path for one payload; returns 0 and the PUSCH PDU when OAI configured one */
static int oai_dci(NR_UE_MAC_INST_t *mac, int ctx, int frame, int slot, uint64_t pl, nfapi_nr_ue_pusch_pdu_t *p,
                   int *ul_frame, int *ul_slot)
{
  const int sz = ctx_size(mac, slot, ctx);
  rel15_zero(&mac->def_dci_pdu_rel15[slot][ctx_fmt(ctx)]);
  fapi_nr_dci_indication_pdu_t d;
  memset(&d, 0, sizeof d);
  d.rnti = mac->crnti;
  d.dci_format = ctx_nfapi(ctx);
  d.coreset_type = ctx_cset(ctx);
  d.ss_type = ctx_ss(ctx);
  d.n_CCE = 0;
  d.N_CCE = 4;
  d.payloadSize = sz;
  memcpy(d.payloadBits, &pl, 8);
  fpx_clear_ul(mac);
  const nr_dci_format_t f = nr_ue_process_dci_indication_pdu(mac, frame, slot, &d);
  snap_restore();
  if (f == NR_DCI_NONE)
    return -1;
  if (!fpx_take_pusch(mac, ul_frame, ul_slot, p))
    return -2;
  return 0;
}

/* ------------------------------------------------------------------------------------------------ host derivation */
static int slot_type(NR_UE_MAC_INST_t *mac, int s)
{
  if (!is_ul_slot(s, &mac->frame_structure))
    return 0;
  return is_mixed_slot(s, &mac->frame_structure) ? 1 : 2;
}
static int find_dl_slot_for(NR_UE_MAC_INST_t *mac, int k2, int want_type)
{
  for (int s = 0; s < 20; s++)
    if (slot_type(mac, (s + k2) % 20) == want_type && !is_ul_slot(s, &mac->frame_structure))
      return s;
  for (int s = 0; s < 20; s++)
    if (slot_type(mac, (s + k2) % 20) != 0)
      return s;
  return -1;
}

static int derive_ctx(NR_UE_MAC_INST_t *mac, int ctx, fp_ctx_t *c, uint32_t *bad)
{
  memset(c, 0, sizeof *c);
  const int slot = 1, sz = ctx_size(mac, slot, ctx);
  if (sz <= 0 || sz > 64)
    return 0;
  c->psize = sz;
  /* field map: one-hot probes of nr_extract_dci_info */
  int minb[FF_N], cnt[FF_N], offk[FF_N];
  for (int f = 0; f < FF_N; f++)
    minb[f] = 99, cnt[f] = 0, offk[f] = -1;
  uint64_t covered = 0;
  for (int b = 0; b < sz; b++) {
    uint32_t v[FF_N];
    const int f = oai_extract(mac, ctx, slot, 1ull << b, v);
    if (b == sz - 1) { /* the format identifier: 1 = a DL format */
      if (f == ctx_fmt(ctx))
        (*bad)++;
      continue;
    }
    if (f != ctx_fmt(ctx)) {
      (*bad)++;
      continue;
    }
    int nz = 0;
    for (int k = 0; k < FF_N; k++)
      if (v[k]) {
        nz++;
        if (v[k] & (v[k] - 1)) {
          (*bad)++;
          continue;
        }
        const int kb = __builtin_ctz(v[k]), o = b - kb;
        if (offk[k] < 0)
          offk[k] = o;
        else if (offk[k] != o)
          (*bad)++;
        cnt[k]++;
        if (b < minb[k])
          minb[k] = b;
        covered |= 1ull << b;
      }
    if (nz > 1)
      (*bad)++;
  }
  c->f[FF_IDENT].off = sz - 1;
  c->f[FF_IDENT].w = 1;
  covered |= 1ull << (sz - 1);
  for (int k = 0; k < FF_N; k++)
    if (k != FF_IDENT && cnt[k]) {
      if (offk[k] != minb[k])
        (*bad)++;
      c->f[k].off = offk[k];
      c->f[k].w = cnt[k];
    }
  c->pad_mask = (sz == 64 ? ~0ull : ((1ull << sz) - 1)) & ~covered;
  /* the PUSCH-side tables: probe OAI's full DCI path (TDA by TDA) */
  NR_tda_info_t t0 = get_ul_tda_info(mac->current_UL_BWP, ctx == FP_CTX_00_CSS0 ? 0 : 1, ctx_ss(ctx), TYPE_C_RNTI_, 0);
  (void)t0;
  int n = 0;
  for (int i = 0; i < 16; i++) {
    NR_tda_info_t t = get_ul_tda_info(mac->current_UL_BWP, ctx == FP_CTX_00_CSS0 ? 0 : 1, ctx_ss(ctx), TYPE_C_RNTI_, i);
    if (!t.valid_tda)
      break;
    n = i + 1;
    fp_tda_t *d = &c->tda[i];
    d->k2 = t.k2;
    d->S = t.startSymbolIndex;
    d->L = t.nrOfSymbols;
    d->valid = t.nrOfSymbols != 0;
  }
  c->n_tda = n;
  /* the DCI fields of a plain valid grant */
  const int nriv_guess = mac->current_UL_BWP->BWPSize;
  for (int i = 0; i < n; i++) {
    fp_tda_t *d = &c->tda[i];
    if (!d->valid)
      continue;
    const int want = d->S >= 10 ? 1 : 2;
    const int s = find_dl_slot_for(mac, d->k2, want);
    int done = 0;
    for (int ap = 0; ap < 8 && !done; ap++)
      for (int pr = 0; pr < 16 && !done; pr++) {
        uint64_t pl = 0;
        pl = fld_put(c, pl, FF_TDRA, i);
        pl = fld_put(c, pl, FF_FDRA, 0); /* RIV 0 = 1 RB at 0: valid for every N */
        pl = fld_put(c, pl, FF_MCS, 5);
        pl = fld_put(c, pl, FF_ULSCH, 1);
        pl = fld_put(c, pl, FF_AP, ap);
        pl = fld_put(c, pl, FF_PREC, pr);
        nfapi_nr_ue_pusch_pdu_t p;
        int uf, us;
        fpx_reset_ul_harq(mac);
        if (oai_dci(mac, ctx, 0, s, pl, &p, &uf, &us) == 0 && p.nrOfLayers == 1 && p.dmrs_ports == 1) {
          d->dmrs = p.ul_dmrs_symb_pos;
          d->cdm00 = p.num_dmrs_cdm_grps_no_data;
          if (!c->n_riv) {
            c->n_riv = p.bwp_size;
            c->bwp_start = p.bwp_start;
            c->mcs_table = p.mcs_table;
            c->data_scr_id = p.data_scrambling_id;
            c->dmrs_scr_id[0] = c->dmrs_scr_id[1] = p.ul_dmrs_scrambling_id;
          }
          done = 1;
        }
      }
    if (!done)
      (*bad)++;
  }
  if (!c->n_riv)
    c->n_riv = nriv_guess, (*bad)++;
  for (int m = 0; m < 32; m++) {
    c->mcs[m].qm = nr_get_Qm_ul(m, c->mcs_table);
    c->mcs[m].r = nr_get_code_rate_ul(m, c->mcs_table);
  }
  /* n_SCID 1's DMRS scrambling id (0_1) */
  if (ctx == FP_CTX_01 && c->f[FF_DMRSID].w) {
    for (int i = 0; i < n; i++)
      if (c->tda[i].valid) {
        const int s = find_dl_slot_for(mac, c->tda[i].k2, 2);
        uint64_t pl = 0;
        pl = fld_put(c, pl, FF_TDRA, i);
        pl = fld_put(c, pl, FF_MCS, 5);
        pl = fld_put(c, pl, FF_ULSCH, 1);
        pl = fld_put(c, pl, FF_DMRSID, 1);
        nfapi_nr_ue_pusch_pdu_t p;
        int uf, us;
        fpx_reset_ul_harq(mac);
        if (oai_dci(mac, ctx, 0, s, pl, &p, &uf, &us) == 0)
          c->dmrs_scr_id[1] = p.ul_dmrs_scrambling_id;
        break;
      }
  }
  fpx_reset_ul_harq(mac);
  c->valid = 1;
  return 1;
}

/* antenna ports and precoding (DCI 0_1): probe each value */
static void derive_01_tables(NR_UE_MAC_INST_t *mac, fp_cfg_t *cfg, uint32_t *bad)
{
  const fp_ctx_t *c = &cfg->ctx[FP_CTX_01];
  int ti = -1;
  for (int i = 0; i < c->n_tda; i++)
    if (c->tda[i].valid && c->tda[i].S < 10) {
      ti = i;
      break;
    }
  if (ti < 0) {
    (*bad)++;
    return;
  }
  const int s = find_dl_slot_for(mac, c->tda[ti].k2, 2);
  const int wap = c->f[FF_AP].w, wpr = c->f[FF_PREC].w;
  int pr1 = 0;
  cfg->prec_l1 = cfg->prec_bad = 0;
  for (int v = 0; v < (1 << wpr) && v < 64; v++) {
    uint64_t pl = 0;
    pl = fld_put(c, pl, FF_TDRA, ti);
    pl = fld_put(c, pl, FF_MCS, 5);
    pl = fld_put(c, pl, FF_ULSCH, 1);
    pl = fld_put(c, pl, FF_PREC, v);
    nfapi_nr_ue_pusch_pdu_t p;
    int uf, us;
    fpx_reset_ul_harq(mac);
    const int r = oai_dci(mac, FP_CTX_01, 0, s, pl, &p, &uf, &us);
    if (r != 0)
      cfg->prec_bad |= 1ull << v;
    else if (p.nrOfLayers == 1) {
      cfg->prec_l1 |= 1ull << v;
      if (!pr1)
        pr1 = v + 1;
    }
  }
  if (!wpr)
    cfg->prec_l1 = 1; /* the value 0 of an absent field */
  for (int v = 0; v < 16; v++) {
    cfg->ap[v].valid = 0;
    if (v >= (1 << wap))
      continue;
    uint64_t pl = 0;
    pl = fld_put(c, pl, FF_TDRA, ti);
    pl = fld_put(c, pl, FF_MCS, 5);
    pl = fld_put(c, pl, FF_ULSCH, 1);
    pl = fld_put(c, pl, FF_PREC, pr1 ? pr1 - 1 : 0);
    pl = fld_put(c, pl, FF_AP, v);
    nfapi_nr_ue_pusch_pdu_t p;
    int uf, us;
    fpx_reset_ul_harq(mac);
    if (oai_dci(mac, FP_CTX_01, 0, s, pl, &p, &uf, &us) == 0) {
      cfg->ap[v].cdm = p.num_dmrs_cdm_grps_no_data; /* OAI's CDM for every value it decodes (the TBS mirror needs it) */
      cfg->ap[v].mirror = p.ul_dmrs_symb_pos == c->tda[ti].dmrs;
      cfg->ap[v].valid = p.dmrs_ports == 1 && cfg->ap[v].mirror; /* the board serves 1 port, port 0, len 1 */
    }
  }
  fpx_reset_ul_harq(mac);
}

static int oai_pcmax(NR_UE_MAC_INST_t *mac, int qm, int nprb, int start)
{
  return (int)nr_get_Pcmax(mac->p_Max, mac->nr_band, mac->frame_structure.frame_type, mac->frequency_range,
                           mac->current_UL_BWP->channel_bandwidth, qm, false, mac->current_UL_BWP->scs,
                           mac->current_UL_BWP->BWPSize, false, nprb, start);
}

/* the host's PHR inputs from OAI's state, as get_pusch_tx_power_ue reads them (C-RNTI grant, no RAR, deltaMCS off) */
static void host_power_inputs(NR_UE_MAC_INST_t *mac, fp_cfg_t *cfg, float *alpha_out, int *pl_out)
{
  NR_UE_UL_BWP_t *bwp = mac->current_UL_BWP;
  NR_PUSCH_Config_t *pc = bwp->pusch_Config;
  const bool sets = pc && pc->pusch_PowerControl && pc->pusch_PowerControl->p0_AlphaSets;
  const float tab[8] = {0.0f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f};
  int p0n, p0u = 0;
  float alpha = 1.0f;
  if (!sets || bwp->p0_NominalWithGrant == NULL) {
    p0n = mac->ra.prach_resources.ra_preamble_rx_target_power + (bwp->msg3_DeltaPreamble ? *bwp->msg3_DeltaPreamble : 0);
    if (pc && pc->pusch_PowerControl && pc->pusch_PowerControl->msg3_Alpha)
      alpha = tab[*pc->pusch_PowerControl->msg3_Alpha];
  } else {
    p0n = *bwp->p0_NominalWithGrant;
    if (pc->pusch_PowerControl->p0_AlphaSets->list.array[0]->alpha)
      alpha = tab[*pc->pusch_PowerControl->p0_AlphaSets->list.array[0]->alpha];
  }
  if (sets && pc->pusch_PowerControl->p0_AlphaSets->list.array[0]->p0)
    p0u = *pc->pusch_PowerControl->p0_AlphaSets->list.array[0]->p0;
  const int pl = compute_nr_SSB_PL(mac);
  const float a = alpha * pl; /* OAI: alpha * pathloss (float) */
  cfg->p_o_pusch = p0n + p0u;
  cfg->a_pl = (int16_t)floorf(a);
  cfg->a_nonint = (float)cfg->a_pl != a;
  cfg->f_pc = mac->f_b_f_c;
  if (alpha_out)
    *alpha_out = alpha;
  if (pl_out)
    *pl_out = pl;
}

static void derive_cfg(NR_UE_MAC_INST_t *mac, int N_RB, fp_cfg_t *cfg, uint32_t *bad)
{
  memset(cfg, 0, sizeof *cfg);
  for (int x = 0; x < FP_N_CTX; x++)
    derive_ctx(mac, x, &cfg->ctx[x], bad);
  if (cfg->ctx[FP_CTX_01].valid)
    derive_01_tables(mac, cfg, bad);
  cfg->crnti = mac->crnti;
  cfg->n_rb_ul = N_RB;
  cfg->n_rb_mpr = mac->current_UL_BWP->BWPSize;
  for (int q = 0; q < 4; q++) {
    const int N = cfg->n_rb_mpr;
    cfg->pcmax_tab[q][1] = oai_pcmax(mac, 2 * (q + 1), 1, N / 2); /* inner (start >= rb_low, <= rb_high, n <= N/2) */
    cfg->pcmax_tab[q][0] = oai_pcmax(mac, 2 * (q + 1), 1, 0);     /* outer */
  }
  const int mu = mac->current_UL_BWP->scs;
  for (int n = 0; n < 276; n++)
    cfg->m_rom[n] = n ? (uint8_t)(int)(10 * log10((pow(2, mu)) * n)) : 0; /* get_pusch_tx_power_ue's expression */
  for (int s = 0; s < 20; s++)
    cfg->ul_slot_type[s] = slot_type(mac, s);
  cfg->s_ul_first = 14;
  for (int s = 0; s < 20; s++)
    if (cfg->ul_slot_type[s] == 1) {
      cfg->s_ul_first = 14 - mac->frame_structure.period_cfg.tdd_slot_bitmap[s % mac->frame_structure.numb_slots_period].num_ul_symbols;
      break;
    }
  cfg->early_max = 8;
  cfg->k2_skip = 0;
  cfg->tbs_max = 27141;
  cfg->phr_cfg = mac->scheduling_info.phr_info.is_configured;
  host_power_inputs(mac, cfg, NULL, NULL);
}

