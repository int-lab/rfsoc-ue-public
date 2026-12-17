/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * oai_pc_code.inc: Extract of OAI's MAC: PDCCH search spaces (functions).
 */
static void coreset_rballoc(const uint8_t *fdr, int *n_rb, int *rb_offset, int *gap)
{
  uint64_t bitmap = (((uint64_t)fdr[0]) << 37) | (((uint64_t)fdr[1]) << 29) | (((uint64_t)fdr[2]) << 21) | (((uint64_t)fdr[3]) << 13)
                    | (((uint64_t)fdr[4]) << 5) | (((uint64_t)fdr[5]) >> 3);
  int count = 0, start = 0, start_set = 0, last = -1;
  for (int i = 0; i < 45; i++)
    if ((bitmap >> (44 - i)) & 1) {
      count++;
      if (!start_set) {
        start = i;
        start_set = 1;
      }
      last = i;
    }
  *rb_offset = 6 * start;
  *n_rb = 6 * count;
  *gap = count > 0 && (last - start + 1) != count;
}

int ue_pdcch_job_compile(const fapi_nr_dl_config_dci_dl_pdu_rel15_t *pdu, int nss, int sfn, int slot, int symbols_per_slot,
                         uint32_t job_id, ue_pdcch_job_t *job)
{
  memset(job, 0, sizeof(*job));
  if (nss > FAPI_NR_MAX_SS)
    nss = FAPI_NR_MAX_SS;
  uint32_t *w = job->w;
  int n = 4;
  job->nss = nss;
  for (int s = 0; s < nss; s++) {
    const fapi_nr_dl_config_dci_dl_pdu_rel15_t *p = &pdu[s];
    const fapi_nr_coreset_t *c = &p->coreset;
    int n_rb, cset_start, gap;
    coreset_rballoc(c->frequency_domain_resource, &n_rb, &cset_start, &gap);
    const int dur = c->duration;
    const int n_cce = dur ? n_rb * dur / 6 : 0;
    /* monitoring occasions (get_pdcch_mon_occasions_slot, dci_nr.c:348) */
    int n_occ = 0;
    for (int l = 0; l < symbols_per_slot; l++)
      if ((c->StartSymbolBitmap >> (symbols_per_slot - 1 - l)) & 1)
        job->ss[s].start_symb[n_occ++] = l;
    int rej = UE_PDCCH_REJ_NONE;
    if (c->rb_offset != 0)
      rej = UE_PDCCH_REJ_RBOFF;
    else if (gap)
      rej = UE_PDCCH_REJ_GAP;
    else if (n_rb == 0 || n_rb > 270 || dur < 1 || dur > 3 || n_occ == 0 || n_occ > 14 || p->num_dci_options < 1 || p->num_dci_options > 2
             || p->number_of_candidates > 64)
      rej = UE_PDCCH_REJ_OTHER;
    else {
      for (int k = 0; k < p->num_dci_options; k++)
        if (p->dci_length_options[k] > 64 || p->dci_length_options[k] < 12)
          rej = UE_PDCCH_REJ_SIZE;
      for (int j = 0; j < p->number_of_candidates && !rej; j++) {
        const int L = p->L[j];
        if ((L != 1 && L != 2 && L != 4 && L != 8 && L != 16) || p->CCE[j] + L > n_cce)
          rej = UE_PDCCH_REJ_CCE;
      }
      /* the REG bundle must fit the duration and the interleaver must be non-zero when interleaved */
      const int Lb = c->RegBundleSize;
      /* TS 38.211 7.3.2.2: C = N_REG / (L R) must be an integer ("the UE is not expected to handle" otherwise). OAI
       * takes the integer part and then maps two bundles to one position; the fabric rejects such a CORESET. */
      if (Lb != 0 && (((Lb != 2 && Lb != 3 && Lb != 6) || (Lb % dur) != 0) || c->InterleaverSize == 0 || (n_rb * dur) % (c->InterleaverSize * Lb) != 0))
        rej = UE_PDCCH_REJ_OTHER;
      if (Lb == 0 && 6 % dur != 0)
        rej = UE_PDCCH_REJ_OTHER;
    }
    const int dmrs_ref = c->CoreSetType == NFAPI_NR_CSET_CONFIG_PDCCH_CONFIG ? p->BWPStart : 0;
    const int pil_rb = dmrs_ref + cset_start + c->rb_offset;
    const int first_rb = p->BWPStart + cset_start;
    const uint32_t nid = c->pdcch_dmrs_scrambling_id;
    for (int m = 0; m < n_occ && m < 14; m++)
      for (int d = 0; d < dur && d < 3; d++) {
        const int l = job->ss[s].start_symb[m] + d;
        uint64_t x = ((uint64_t)symbols_per_slot * slot + l + 1) * ((nid << 1) + 1); /* nr_gold_pdcch, refsig.c:89 */
        x <<= 17;
        x += (nid << 1);
        job->ss[s].dmrs_cinit[m][d] = (uint32_t)(x % (1U << 31));
      }
    const uint32_t scr = (uint32_t)((((uint64_t)c->scrambling_rnti << 16) + nid) % (1U << 31));
    /* same LLRs as the previous search space: same CORESET, one occasion, same DMRS */
    int share = 0;
    if (s > 0 && !rej && !job->ss[s - 1].reject && n_occ == 1 && job->ss[s - 1].n_occ == 1 && job->ss[s - 1].n_rb == n_rb
        && job->ss[s - 1].first_rb == first_rb && job->ss[s - 1].pil_rb == pil_rb && job->ss[s - 1].dur == dur
        && job->ss[s - 1].start_symb[0] == job->ss[s].start_symb[0]
        && memcmp(job->ss[s - 1].dmrs_cinit[0], job->ss[s].dmrs_cinit[0], sizeof(job->ss[s].dmrs_cinit[0])) == 0)
      share = 1;
    job->ss[s].reject = rej;
    job->ss[s].share = share;
    job->ss[s].n_rb = n_rb;
    job->ss[s].cset_start = cset_start;
    job->ss[s].first_rb = first_rb;
    job->ss[s].pil_rb = pil_rb;
    job->ss[s].n_occ = n_occ;
    job->ss[s].dur = dur;
    job->ss[s].n_cce = n_cce;
    job->ss[s].scr_cinit = scr;
    const int ncand = rej ? 0 : p->number_of_candidates;
    const int nocc_w = rej ? 0 : n_occ;
    if (n + 6 + nocc_w * (1 + dur) + (ncand + 1) / 2 > UE_PDCCH_JOB_MAXW)
      return -1;
    w[n++] = p->rnti | ((uint32_t)ncand << 16) | ((uint32_t)(p->num_dci_options & 3) << 24) | ((uint32_t)(p->rnti == 0xFFFF) << 26)
             | ((uint32_t)rej << 27) | ((uint32_t)share << 31);
    w[n++] = (n_rb & 0x1FF) | ((uint32_t)(pil_rb & 0x1FF) << 9) | ((uint32_t)(dur & 3) << 18) | ((uint32_t)(c->RegBundleSize & 7) << 20)
             | ((uint32_t)(c->InterleaverSize & 7) << 23) | ((uint32_t)(nocc_w & 15) << 26);
    w[n++] = c->ShiftIndex | ((uint32_t)(first_rb & 0x1FF) << 10) | ((uint32_t)(c->CoreSetType & 15) << 19);
    w[n++] = scr;
    w[n++] = (p->dci_length_options[0] & 0x7F) | ((uint32_t)(p->dci_format_options[0] & 7) << 8) | ((uint32_t)(p->ss_type_options[0] & 7) << 11)
             | ((uint32_t)(p->dci_length_options[1] & 0x7F) << 16) | ((uint32_t)(p->dci_format_options[1] & 7) << 24)
             | ((uint32_t)(p->ss_type_options[1] & 7) << 27);
    w[n++] = (uint16_t)(p->BWPStart + cset_start + c->rb_offset);
    for (int m = 0; m < nocc_w; m++) {
      w[n++] = job->ss[s].start_symb[m];
      for (int d = 0; d < dur; d++)
        w[n++] = job->ss[s].dmrs_cinit[m][d];
    }
    for (int j = 0; j < ncand; j++) {
      const int L = p->L[j];
      const uint32_t alc = L == 1 ? 0 : L == 2 ? 1 : L == 4 ? 2 : L == 8 ? 3 : 4;
      const uint32_t cw = alc | ((uint32_t)(p->CCE[j] & 0xFF) << 3);
      if (j & 1)
        w[n - 1] |= cw << 16;
      else
        w[n++] = cw;
    }
  }
  w[0] = UE_PDCCH_JOB_MAGIC;
  w[1] = (uint32_t)(nss & 15) | ((uint32_t)(slot & 0xFF) << 8) | ((uint32_t)(sfn & 0x3FF) << 16);
  w[2] = job_id;
  w[3] = (uint32_t)n;
  job->nw = n;
  return n;
}

static uint32_t bits(uint32_t w, int hi, int lo) { return (w >> lo) & ((1u << (hi - lo + 1)) - 1); }

int pa_symbol_rule_words(const uint32_t *w, int n)
{
  if (n < 4) return 0;
  const int nss = bits(w[1], 3, 0);
  int i = 4;
  for (int s = 0; s < nss; s++) {
    if (i + 6 > n) return UE_FAB_V_SYMBOL; /* malformed: never send what cannot be checked */
    const uint32_t s0 = w[i], s1 = w[i + 1];
    i += 6;
    const int ncand = bits(s0, 22, 16), rej = bits(s0, 30, 27);
    const int dur = bits(s1, 19, 18), nocc = bits(s1, 29, 26);
    for (int m = 0; m < nocc; m++) {
      if (i + m * (dur + 1) >= n) return UE_FAB_V_SYMBOL;
      const int sym = bits(w[i + m * (dur + 1)], 3, 0);
      if (!rej && sym + dur - 1 > 2) return UE_FAB_V_SYMBOL;
    }
    i += nocc * (dur + 1) + (ncand + 1) / 2;
  }
  return 0;
}

void find_aggregation_candidates(int *aggregation_level, int *nr_of_candidates, const NR_SearchSpace_t *ss, int L)
{
  AssertFatal(L >= 1 && L <= 16,"L %d not ok\n", L);
  *nr_of_candidates = 0;
  switch (L) {
    case 1:
      if (ss->nrofCandidates->aggregationLevel1 != NR_SearchSpace__nrofCandidates__aggregationLevel1_n0) {
        *aggregation_level = 1;
        *nr_of_candidates = ss->nrofCandidates->aggregationLevel1;
      }
      break;
    case 2:
      if (ss->nrofCandidates->aggregationLevel2 != NR_SearchSpace__nrofCandidates__aggregationLevel2_n0) {
        *aggregation_level = 2;
        *nr_of_candidates = ss->nrofCandidates->aggregationLevel2;
      }
      break;
    case 4:
       if (ss->nrofCandidates->aggregationLevel4 != NR_SearchSpace__nrofCandidates__aggregationLevel4_n0) {
         *aggregation_level = 4;
         *nr_of_candidates = ss->nrofCandidates->aggregationLevel4;
       }
       break;
    case 8:
       if (ss->nrofCandidates->aggregationLevel8 != NR_SearchSpace__nrofCandidates__aggregationLevel8_n0) {
         *aggregation_level = 8;
         *nr_of_candidates = ss->nrofCandidates->aggregationLevel8;
       }
       break;
    case 16:
       if (ss->nrofCandidates->aggregationLevel16 != NR_SearchSpace__nrofCandidates__aggregationLevel16_n0) {
         *aggregation_level = 16;
         *nr_of_candidates = ss->nrofCandidates->aggregationLevel16;
       }
       break;
  }
}

void get_monitoring_period_offset(const NR_SearchSpace_t *ss, int *period, int *offset)
{
  switch(ss->monitoringSlotPeriodicityAndOffset->present) {
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1:
      *period = 1;
      *offset = 0;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl2:
      *period = 2;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl2;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl4:
      *period = 4;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl4;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl5:
      *period = 5;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl5;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl8:
      *period = 8;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl8;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl10:
      *period = 10;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl10;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl16:
      *period = 16;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl16;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl20:
      *period = 20;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl20;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl40:
      *period = 40;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl40;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl80:
      *period = 80;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl80;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl160:
      *period = 160;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl160;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl320:
      *period = 320;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl320;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl640:
      *period = 640;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl640;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl1280:
      *period = 1280;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl1280;
      break;
    case NR_SearchSpace__monitoringSlotPeriodicityAndOffset_PR_sl2560:
      *period = 2560;
      *offset = ss->monitoringSlotPeriodicityAndOffset->choice.sl2560;
      break;
  default:
    AssertFatal(1==0,"Invalid monitoring slot periodicity value\n");
    break;
  }
}

uint32_t get_Y(const NR_SearchSpace_t *ss, int slot, rnti_t rnti) {

  if(ss->searchSpaceType->present == NR_SearchSpace__searchSpaceType_PR_common)
    return 0;

  const int cid = *ss->controlResourceSetId % 3;
  const uint32_t A[3] = {39827, 39829, 39839};
  const uint32_t D = 65537;
  uint32_t Y;

  Y = (A[cid] * rnti) % D;
  for (int s = 0; s < slot; s++)
    Y = (A[cid] * Y) % D;

  return Y;
}

static void fill_dci_search_candidates(const NR_SearchSpace_t *ss, fapi_nr_dl_config_dci_dl_pdu_rel15_t *rel15, const uint32_t Y)
{
  LOG_T(NR_MAC_DCI, "Filling search candidates for DCI\n");

  int i = 0;
  for (int maxL = 16; maxL > 0; maxL >>= 1) {
    int aggregation, max_number_of_candidates;
    find_aggregation_candidates(&aggregation, &max_number_of_candidates, ss, maxL);
    if (max_number_of_candidates == 0)
      continue;
    LOG_T(NR_MAC_DCI, "L %d, max number of candidates %d, aggregation %d\n", maxL, max_number_of_candidates, aggregation);
    int N_cce_sym = 0; // nb of rbs of coreset per symbol
    for (int f = 0; f < 6; f++) {
      for (int t = 0; t < 8; t++) {
        N_cce_sym += ((rel15->coreset.frequency_domain_resource[f] >> t) & 1);
      }
    }
    int N_cces = N_cce_sym * rel15->coreset.duration;
    if (N_cces < aggregation)
      continue;
    for (int j = 0; j < max_number_of_candidates; j++) {
      int first_cce = aggregation * ((Y + ((j * N_cces) / (aggregation * max_number_of_candidates)) + 0) % (N_cces / aggregation));
      LOG_T(NR_MAC_DCI,
            "Candidate %d of %d first_cce %d (L %d N_cces %d Y %d)\n",
            j,
            max_number_of_candidates,
            first_cce,
            aggregation,
            N_cces,
            Y);
      // to avoid storing more than one candidate with the same aggregation and starting CCE (duplicated candidate)
      bool duplicated = false;
      for (int k = 0; k < i; k++) {
        if (rel15->CCE[k] == first_cce && rel15->L[k] == aggregation) {
          duplicated = true;
          LOG_T(NR_MAC_DCI, "Candidate %d of %d is duplicated\n", j, max_number_of_candidates);
        }
      }
      if (!duplicated) {
        rel15->CCE[i] = first_cce;
        rel15->L[i] = aggregation;
        i++;
      }
    }
  }
  rel15->number_of_candidates = i;
}

bool is_ss_monitor_occasion(const int frame, const int slot, const int slots_per_frame, const NR_SearchSpace_t *ss)
{
  if (!ss)
    return false;
  const int duration = ss->duration ? *ss->duration : 1;
  bool monitor = false;
  int period, offset;
  get_monitoring_period_offset(ss, &period, &offset);
  // The UE monitors PDCCH candidates for search space set ss for 'duration' consecutive slots
  for (int i = 0; i < duration; i++) {
    if (((frame * slots_per_frame + slot - offset - i) % period) == 0) {
      monitor = true;
      break;
    }
  }
  return monitor;
}

