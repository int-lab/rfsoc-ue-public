/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * oai_k1_code.inc: Extract of OAI's MAC and PHY: HARQ-ACK codebook and PUCCH (functions and tables).
 */
static const uint8_t bit_reverse_table_256[] = {
    0x00, 0x80, 0x40, 0xC0, 0x20, 0xA0, 0x60, 0xE0, 0x10, 0x90, 0x50, 0xD0, 0x30, 0xB0, 0x70, 0xF0, 0x08, 0x88, 0x48, 0xC8,
    0x28, 0xA8, 0x68, 0xE8, 0x18, 0x98, 0x58, 0xD8, 0x38, 0xB8, 0x78, 0xF8, 0x04, 0x84, 0x44, 0xC4, 0x24, 0xA4, 0x64, 0xE4,
    0x14, 0x94, 0x54, 0xD4, 0x34, 0xB4, 0x74, 0xF4, 0x0C, 0x8C, 0x4C, 0xCC, 0x2C, 0xAC, 0x6C, 0xEC, 0x1C, 0x9C, 0x5C, 0xDC,
    0x3C, 0xBC, 0x7C, 0xFC, 0x02, 0x82, 0x42, 0xC2, 0x22, 0xA2, 0x62, 0xE2, 0x12, 0x92, 0x52, 0xD2, 0x32, 0xB2, 0x72, 0xF2,
    0x0A, 0x8A, 0x4A, 0xCA, 0x2A, 0xAA, 0x6A, 0xEA, 0x1A, 0x9A, 0x5A, 0xDA, 0x3A, 0xBA, 0x7A, 0xFA, 0x06, 0x86, 0x46, 0xC6,
    0x26, 0xA6, 0x66, 0xE6, 0x16, 0x96, 0x56, 0xD6, 0x36, 0xB6, 0x76, 0xF6, 0x0E, 0x8E, 0x4E, 0xCE, 0x2E, 0xAE, 0x6E, 0xEE,
    0x1E, 0x9E, 0x5E, 0xDE, 0x3E, 0xBE, 0x7E, 0xFE, 0x01, 0x81, 0x41, 0xC1, 0x21, 0xA1, 0x61, 0xE1, 0x11, 0x91, 0x51, 0xD1,
    0x31, 0xB1, 0x71, 0xF1, 0x09, 0x89, 0x49, 0xC9, 0x29, 0xA9, 0x69, 0xE9, 0x19, 0x99, 0x59, 0xD9, 0x39, 0xB9, 0x79, 0xF9,
    0x05, 0x85, 0x45, 0xC5, 0x25, 0xA5, 0x65, 0xE5, 0x15, 0x95, 0x55, 0xD5, 0x35, 0xB5, 0x75, 0xF5, 0x0D, 0x8D, 0x4D, 0xCD,
    0x2D, 0xAD, 0x6D, 0xED, 0x1D, 0x9D, 0x5D, 0xDD, 0x3D, 0xBD, 0x7D, 0xFD, 0x03, 0x83, 0x43, 0xC3, 0x23, 0xA3, 0x63, 0xE3,
    0x13, 0x93, 0x53, 0xD3, 0x33, 0xB3, 0x73, 0xF3, 0x0B, 0x8B, 0x4B, 0xCB, 0x2B, 0xAB, 0x6B, 0xEB, 0x1B, 0x9B, 0x5B, 0xDB,
    0x3B, 0xBB, 0x7B, 0xFB, 0x07, 0x87, 0x47, 0xC7, 0x27, 0xA7, 0x67, 0xE7, 0x17, 0x97, 0x57, 0xD7, 0x37, 0xB7, 0x77, 0xF7,
    0x0F, 0x8F, 0x4F, 0xCF, 0x2F, 0xAF, 0x6F, 0xEF, 0x1F, 0x9F, 0x5F, 0xDF, 0x3F, 0xBF, 0x7F, 0xFF};

uint64_t reverse_bits(uint64_t in, int n_bits)
{
  // Reverse n_bits in uint64_t variable, example:
  // n_bits: 10
  // in:      10 0000 1111
  // return:  11 1100 0001

  assert(n_bits <= 64); // Maximum bits to reverse is 64
  uint64_t rev_bits = 0;
  uint8_t *p = (uint8_t *)&in;
  uint8_t *q = (uint8_t *)&rev_bits;
  int n_bytes = n_bits >> 3;
  for (int n = 0; n < n_bytes; n++) {
    q[n_bytes - 1 - n] = bit_reverse_table_256[p[n]];
  }

  // Reverse remaining bits (not aligned with 8-bit)
  rev_bits = rev_bits << (n_bits % 8);
  for (int i = n_bytes * 8; i < n_bits; i++) {
    rev_bits |= ((in >> i) & 0x1) << (n_bits - i - 1);
  }
  return rev_bits;
}

int get_FeedbackDisabled(NR_DownlinkHARQ_FeedbackDisabled_r17_t *downlinkHARQ_FeedbackDisabled_r17, int harq_pid)
{
  if (downlinkHARQ_FeedbackDisabled_r17 == NULL)
    return 0;

  const int byte_index = harq_pid / 8;
  const int bit_index = harq_pid % 8;

  return (downlinkHARQ_FeedbackDisabled_r17->buf[byte_index] >> (7 - bit_index)) & 1;
}

int get_nrofHARQ_ProcessesForPDSCH(const NR_UE_ServingCell_Info_t *sc_info)
{
  if (sc_info && sc_info->nrofHARQ_ProcessesForPDSCH_v1700)
    return 32;

  if (!sc_info || !sc_info->nrofHARQ_ProcessesForPDSCH)
    return 8;

  int IEvalues[] = {2, 4, 6, 10, 12, 16};
  return IEvalues[*sc_info->nrofHARQ_ProcessesForPDSCH];
}

int compute_pucch_crc_size(int O_uci)
{
  if (O_uci < 12)
    return 0;
  else{
    if (O_uci < 20)
      return 6;
    else {
      if (O_uci < 360)
        return 11;
      else
        AssertFatal(1==0,"Case for segmented PUCCH not yet implemented");
    }
  }
}

float get_max_code_rate(NR_PUCCH_MaxCodeRate_t *maxCodeRate)
{
  int rtimes100;
  switch(*maxCodeRate){
    case NR_PUCCH_MaxCodeRate_zeroDot08 :
      rtimes100 = 8;
      break;
    case NR_PUCCH_MaxCodeRate_zeroDot15 :
      rtimes100 = 15;
      break;
    case NR_PUCCH_MaxCodeRate_zeroDot25 :
      rtimes100 = 25;
      break;
    case NR_PUCCH_MaxCodeRate_zeroDot35 :
      rtimes100 = 35;
      break;
    case NR_PUCCH_MaxCodeRate_zeroDot45 :
      rtimes100 = 45;
      break;
    case NR_PUCCH_MaxCodeRate_zeroDot60 :
      rtimes100 = 60;
      break;
    case NR_PUCCH_MaxCodeRate_zeroDot80 :
      rtimes100 = 80;
      break;
  default :
    AssertFatal(1==0,"Invalid MaxCodeRate");
  }

  float r = (float)rtimes100 / 100;
  return r;
}

uint16_t compute_pucch_prb_size(uint8_t nr_prbs,
                                uint16_t O_csi,
                                uint16_t O_ack,
                                uint8_t O_sr,
                                NR_PUCCH_MaxCodeRate_t *maxCodeRate,
                                uint8_t Qm,
                                uint8_t n_symb,
                                uint8_t n_re_ctrl)
{
  // TODO: Consider also the case where there is a HARQ-ACK in response to a PDSCH reception without a corresponding PDCCH
  //  as described in the 3GPP TS 38.213 - Section 9.2.5.2
  if (O_csi > 0 && O_ack == 0) {
    return nr_prbs;
  }

  int O_uci = O_csi + O_ack + O_sr;
  int O_crc = compute_pucch_crc_size(O_uci);
  int O_tot = O_uci + O_crc;

  float r = get_max_code_rate(maxCodeRate);

  AssertFatal(O_tot <= (nr_prbs * n_re_ctrl * n_symb * Qm * r),
              "MaxCodeRate %.2f can't support %d UCI bits and %d CRC bits with %d PRBs",
              r,
              O_uci,
              O_crc,
              nr_prbs);

  // TODO fix this for multiple CSI reports
  for (int i = nr_prbs; i > 0; i--) {
    // compute code rate factor for next prb value
    int next_prb_factor = (i - 1) * n_symb * Qm * n_re_ctrl * r;
    // if it does not sa
    if (O_tot > next_prb_factor)
      return i;
  }

  AssertFatal(false , "Couldn't find adequate number of PRBs\n");
  return 0;
}

static const int sequence_cyclic_shift_1_harq_ack_bit[2]
/*        HARQ-ACK Value        0    1 */
/* Sequence cyclic shift */ = { 0,   6 };

static const int sequence_cyclic_shift_1_harq_ack_bit_positive_sr[2]
/*        HARQ-ACK Value        0    1 */
/* Sequence cyclic shift */ = { 3,   9 };

static const int sequence_cyclic_shift_2_harq_ack_bits_positive_sr[4]
/*        HARQ-ACK Value      (0,0)  (0,1)   (1,0)  (1,1) */
/* Sequence cyclic shift */ = {  1,     4,     10,     7 };

static const int sequence_cyclic_shift_2_harq_ack_bits[4]
/*        HARQ-ACK Value       (0,0)  (0,1)  (1,0)  (1,1) */
/* Sequence cyclic shift */ = {   0,     3,     9,     6 };

static int get_pucch0_mcs(const int O_ACK, const int O_SR, const int ack_payload, const int sr_payload)
{
  int mcs = 0;
  if (O_SR == 0 || sr_payload == 0) { /* only ack is transmitted TS 36.213 9.2.3 UE procedure for reporting HARQ-ACK */
    if (O_ACK == 1)
      mcs = sequence_cyclic_shift_1_harq_ack_bit[ack_payload & 0x1]; /* only harq of 1 bit */
    else
      mcs = sequence_cyclic_shift_2_harq_ack_bits[ack_payload & 0x3]; /* only harq with 2 bits */
  } else { /* SR + eventually ack are transmitted TS 36.213 9.2.5.1 UE procedure for multiplexing HARQ-ACK or CSI and SR */
    if (sr_payload == 1) { /* positive scheduling request */
      if (O_ACK == 1)
        mcs = sequence_cyclic_shift_1_harq_ack_bit_positive_sr[ack_payload & 0x1]; /* positive SR and harq of 1 bit */
      else if (O_ACK == 2)
        mcs = sequence_cyclic_shift_2_harq_ack_bits_positive_sr[ack_payload & 0x3]; /* positive SR and harq with 2 bits */
      else
        mcs = 0; /* only positive SR */
    }
  }
  return mcs;
}

const initial_pucch_resource_t initial_pucch_resource[16] = {
/*              format           first symbol     Number of symbols        PRB offset    nb index for       set of initial CS */
/*  0  */ {  0,      12,                  2,                   0,            2,       {    0,   3,    0,    0  }   },
/*  1  */ {  0,      12,                  2,                   0,            3,       {    0,   4,    8,    0  }   },
/*  2  */ {  0,      12,                  2,                   3,            3,       {    0,   4,    8,    0  }   },
/*  3  */ {  1,      10,                  4,                   0,            2,       {    0,   6,    0,    0  }   },
/*  4  */ {  1,      10,                  4,                   0,            4,       {    0,   3,    6,    9  }   },
/*  5  */ {  1,      10,                  4,                   2,            4,       {    0,   3,    6,    9  }   },
/*  6  */ {  1,      10,                  4,                   4,            4,       {    0,   3,    6,    9  }   },
/*  7  */ {  1,       4,                 10,                   0,            2,       {    0,   6,    0,    0  }   },
/*  8  */ {  1,       4,                 10,                   0,            4,       {    0,   3,    6,    9  }   },
/*  9  */ {  1,       4,                 10,                   2,            4,       {    0,   3,    6,    9  }   },
/* 10  */ {  1,       4,                 10,                   4,            4,       {    0,   3,    6,    9  }   },
/* 11  */ {  1,       0,                 14,                   0,            2,       {    0,   6,    0,    0  }   },
/* 12  */ {  1,       0,                 14,                   0,            4,       {    0,   3,    6,    9  }   },
/* 13  */ {  1,       0,                 14,                   2,            4,       {    0,   3,    6,    9  }   },
/* 14  */ {  1,       0,                 14,                   4,            4,       {    0,   3,    6,    9  }   },
/* 15  */ {  1,       0,                 14,                   0,            4,       {    0,   3,    6,    9  }   },
};

static inline bool nr_ue_has_dedicated_pucch_resource_set(const NR_PUCCH_Config_t *cfg)
{
  return cfg && cfg->resourceSetToAddModList && cfg->resourceSetToAddModList->list.array[0];
}

static struct {
  uint64_t dup, conflict, nopos, expired, fallback;
  int last_log;
} ackfix_st = {.last_log = -1};

static void ackfix_report(NR_UE_MAC_INST_t *mac, frame_t frame, int slot)
{
  static uint64_t sum_logged;
  const uint64_t sum = ackfix_st.dup + ackfix_st.conflict + ackfix_st.nopos + ackfix_st.expired + ackfix_st.fallback;
  if (sum == sum_logged)
    return;
  const int wrap = MAX_FRAME_NUMBER * mac->frame_structure.numb_slots_frame;
  const int now = (int)frame * mac->frame_structure.numb_slots_frame + slot;
  if (ackfix_st.last_log >= 0 && ((now - ackfix_st.last_log) % wrap + wrap) % wrap < 100 * mac->frame_structure.numb_slots_frame)
    return;
  ackfix_st.last_log = now;
  sum_logged = sum;
  LOG_W(NR_MAC,
        "[ackfix] %d.%d HARQ-ACK codebook repairs so far: doubled positions %lu, contradicting DCIs NACKed %lu, without position "
        "%lu, unserved occasions closed %lu, count fallbacks %lu\n",
        frame,
        slot,
        (unsigned long)ackfix_st.dup,
        (unsigned long)ackfix_st.conflict,
        (unsigned long)ackfix_st.nopos,
        (unsigned long)ackfix_st.expired,
        (unsigned long)ackfix_st.fallback);
}

static int ackfix_maxpos(void)
{
  static int v = -1;
  if (v < 0) {
    const char *e = getenv("UE_HARQ_ACK_MAXPOS");
    int x = e ? atoi(e) : 0;
    v = x > 0 ? x : 0;
    if (v)
      LOG_I(NR_MAC, "[ackfix] HARQ-ACK codebook capped at %d positions per PUCCH occasion (UE_HARQ_ACK_MAXPOS)\n", v);
  }
  return v;
}

int nr_ue_harq_dai_cumul(NR_UE_MAC_INST_t *mac, int harq_id, frame_t ul_frame, int ul_slot, int dai, int dci_abs, int *conflict)
{
  const int num_dl_harq = get_nrofHARQ_ProcessesForPDSCH(&mac->sc_info);
  const int spf = mac->frame_structure.numb_slots_frame;
  const int wrap = MAX_FRAME_NUMBER * spf;
  const int occ = (int)ul_frame * spf + ul_slot; /* frame_t is unsigned: all slot arithmetic in int */
  const int maxpos = ackfix_maxpos();
  dai &= 3;
  int L = 0, L_abs = dci_abs;
  for (int i = 0; i < num_dl_harq; i++) {
    if (i == harq_id)
      continue;
    for (int c = 0; c < NR_DL_MAX_NB_CW; c++) {
      const NR_UE_DL_HARQ_STATUS_t *h = &mac->dl_harq_info[i][c];
      if (!h->active || h->fb_done || h->ul_frame != ul_frame || h->ul_slot != ul_slot || h->dai_cumul <= 0)
        continue;
      const int h_k1 = ((occ - h->dci_abs_slot) % wrap + wrap) % wrap;
      const int h_age = ((dci_abs - h->dci_abs_slot) % wrap + wrap) % wrap;
      if (h_age > h_k1)
        continue; /* not before this DCI within its own K1 window: an entry of an earlier SFN cycle */
      if (h->dai_cumul > L) {
        L = h->dai_cumul;
        L_abs = h->dci_abs_slot;
      }
    }
  }
  *conflict = 0;
  if (L <= 0) {
    if (maxpos && dai + 1 > maxpos) {
      *conflict = 1;
      return 0;
    }
    return dai + 1;
  }
  const int gap = ((dci_abs - L_abs) % wrap + wrap) % wrap;
  const int v = 4 * ((L - 1) / 4) + dai + 1;
  if (v > L) {
    if ((v - L >= 2 && gap < v - L) || (maxpos && v > maxpos)) {
      *conflict = 1;
      return 0;
    }
    return v;
  }
  if (gap >= v + 4 - L && !(maxpos && v + 4 > maxpos))
    return v + 4;
  *conflict = 1;
  return v;
}

static void set_harq_status(NR_UE_MAC_INST_t *mac,
                            uint8_t pucch_id,
                            uint8_t harq_id,
                            int cw_id,
                            int8_t delta_pucch,
                            uint16_t data_toul_fb,
                            uint8_t dai,
                            int n_CCE,
                            int N_CCE,
                            frame_t frame,
                            int slot)
{
  NR_UE_DL_HARQ_STATUS_t *current_harq = &mac->dl_harq_info[harq_id][cw_id];
  const NR_PUCCH_Config_t *pucch_Config = mac->current_UL_BWP ? mac->current_UL_BWP->pucch_Config : NULL;
  const NR_PUCCH_ConfigCommon_t *pucch_ConfigCommon = mac->current_UL_BWP ? mac->current_UL_BWP->pucch_ConfigCommon : NULL;
  current_harq->active = true;
  current_harq->ack_received = false;
  current_harq->pucch_resource_indicator = pucch_id;
  // TS 38.213: PRI applies to the resource set at DCI detection
  // No dedicated PUCCH-ResourceSet yet: freeze pucch-ResourceCommon (9.2.1), else -1 (9.2.3)
  if (!nr_ue_has_dedicated_pucch_resource_set(pucch_Config)) {
    AssertFatal(pucch_ConfigCommon && pucch_ConfigCommon->pucch_ResourceCommon,
                "pucch_ResourceCommon required for Table 9.2.1-1 HARQ-ACK\n");
    current_harq->pucch_ResourceCommon = *pucch_ConfigCommon->pucch_ResourceCommon;
  } else {
    current_harq->pucch_ResourceCommon = -1;
  }
  current_harq->n_CCE = n_CCE;
  current_harq->N_CCE = N_CCE;
  current_harq->dai_cumul = 0;
  current_harq->delta_pucch = delta_pucch;
  // FIXME k0 != 0 currently not taken into consideration
  int slots_per_frame = mac->frame_structure.numb_slots_frame;
  current_harq->ul_frame = frame;
  current_harq->ul_slot = slot + data_toul_fb;
  if (current_harq->ul_slot >= slots_per_frame) {
    current_harq->ul_frame = (frame + current_harq->ul_slot / slots_per_frame) % MAX_FRAME_NUMBER;
    current_harq->ul_slot %= slots_per_frame;
  }
  // counter DAI in DCI ranges from 0 to 3
  int dai_conflict = 0;
  current_harq->fb_done = false;
  current_harq->dci_abs_slot = (int)frame * slots_per_frame + slot;
  current_harq->dai_cumul = nr_ue_harq_dai_cumul(mac,
                                                 harq_id,
                                                 current_harq->ul_frame,
                                                 current_harq->ul_slot,
                                                 dai,
                                                 current_harq->dci_abs_slot,
                                                 &dai_conflict);
  current_harq->dai_conflict = dai_conflict;
  LOG_D(NR_MAC,
        "Setting harq_status for harq_id %d, dl %d.%d, sched ul %d.%d fb time %d total dai %d\n",
        harq_id,
        frame,
        slot,
        current_harq->ul_frame,
        current_harq->ul_slot,
        data_toul_fb,
        current_harq->dai_cumul);
  if (ue_fab_b6d_dci)
    ue_fab_b6d_dci(cw_id, harq_id, data_toul_fb, current_harq->ul_frame, current_harq->ul_slot);
}

initial_pucch_resource_t get_initial_pucch_resource(const int idx)
{
  return initial_pucch_resource[idx];
}

int nr_ue_configure_pucch(NR_UE_MAC_INST_t *mac,
                           int slot,
                           frame_t frame,
                           uint16_t rnti,
                           PUCCH_sched_t *pucch,
                           fapi_nr_ul_config_pucch_pdu *pucch_pdu)
{
  NR_UE_UL_BWP_t *current_UL_BWP = mac->current_UL_BWP;
  NR_UE_ServingCell_Info_t *sc_info = &mac->sc_info;
  NR_PUCCH_FormatConfig_t *pucchfmt;
  long *pusch_id = NULL;
  long *id0 = NULL;
  const int scs = current_UL_BWP->scs;
  int subframe_number = slot / (mac->frame_structure.numb_slots_frame / 10);
  pucch_pdu->rnti = rnti;

  LOG_D(NR_MAC, "initial_pucch_id %d, pucch_resource %p\n", pucch->initial_pucch_id, pucch->pucch_resource);
  // configure pucch from Table 9.2.1-1
  // only for ack/nack
  if (pucch->initial_pucch_id > -1 && pucch->pucch_resource == NULL) {
    const initial_pucch_resource_t pucch_resourcecommon = get_initial_pucch_resource(pucch->pucch_ResourceCommon);
    pucch_pdu->format_type = pucch_resourcecommon.format;
    pucch_pdu->start_symbol_index = pucch_resourcecommon.startingSymbolIndex;
    pucch_pdu->nr_of_symbols = pucch_resourcecommon.nrofSymbols;

    pucch_pdu->bwp_size = current_UL_BWP->BWPSize;
    pucch_pdu->bwp_start = current_UL_BWP->BWPStart;

    pucch_pdu->prb_size = 1; // format 0 or 1
    int RB_BWP_offset;
    if (pucch->pucch_ResourceCommon == 15)
      RB_BWP_offset = pucch_pdu->bwp_size >> 2;
    else
      RB_BWP_offset = pucch_resourcecommon.PRB_offset;

    int N_CS = pucch_resourcecommon.nb_CS_indexes;

    if (pucch->initial_pucch_id >> 3 == 0) {
      const int tmp = pucch->initial_pucch_id / N_CS;
      pucch_pdu->prb_start = RB_BWP_offset + tmp;
      pucch_pdu->second_hop_prb = pucch_pdu->bwp_size - 1 - RB_BWP_offset - tmp;
      pucch_pdu->initial_cyclic_shift = pucch_resourcecommon.initial_CS_indexes[pucch->initial_pucch_id % N_CS];
    } else {
      const int tmp = (pucch->initial_pucch_id - 8) / N_CS;
      pucch_pdu->prb_start = pucch_pdu->bwp_size - 1 - RB_BWP_offset - tmp;
      pucch_pdu->second_hop_prb = RB_BWP_offset + tmp;
      pucch_pdu->initial_cyclic_shift = pucch_resourcecommon.initial_CS_indexes[(pucch->initial_pucch_id - 8) % N_CS];
    }
    pucch_pdu->freq_hop_flag = 1;
    pucch_pdu->time_domain_occ_idx = 0;
    // Only HARQ transmitted in default PUCCH
    pucch_pdu->mcs = get_pucch0_mcs(pucch->n_harq, 0, pucch->ack_payload, 0);
    if (ue_fab_fack_f0)
      ue_fab_fack_f0(frame, slot, pucch->n_harq, 0, pucch->ack_payload, 0);
    pucch_pdu->payload = pucch->ack_payload;
    pucch_pdu->n_bit = 1;
  } else if (pucch->pucch_resource != NULL) {

    NR_PUCCH_Resource_t *pucchres = pucch->pucch_resource;

    if (mac->harq_ACK_SpatialBundlingPUCCH ||
        mac->pdsch_HARQ_ACK_Codebook != NR_PhysicalCellGroupConfig__pdsch_HARQ_ACK_Codebook_dynamic) {
      LOG_E(NR_MAC, "PUCCH Unsupported cell group configuration\n");
      return -1;
    } else if (sc_info->pdsch_CGB_Transmission) {
      LOG_E(NR_MAC, "PUCCH Unsupported code block group for serving cell config\n");
      return -1;
    }

    NR_PUSCH_Config_t *pusch_Config = current_UL_BWP ? current_UL_BWP->pusch_Config : NULL;
    if (pusch_Config) {
      pusch_id = pusch_Config->dataScramblingIdentityPUSCH;
      struct NR_SetupRelease_DMRS_UplinkConfig *tmp = pusch_Config->dmrs_UplinkForPUSCH_MappingTypeA;
      if (tmp && tmp->choice.setup->transformPrecodingDisabled != NULL)
        id0 = tmp->choice.setup->transformPrecodingDisabled->scramblingID0;
      else {
        struct NR_SetupRelease_DMRS_UplinkConfig *tmp = pusch_Config->dmrs_UplinkForPUSCH_MappingTypeB;
        if (tmp && tmp->choice.setup->transformPrecodingDisabled != NULL)
          id0 = tmp->choice.setup->transformPrecodingDisabled->scramblingID0;
      }
    }

    NR_PUCCH_Config_t *pucch_Config = current_UL_BWP->pucch_Config;
    AssertFatal(pucch_Config, "no pucch_Config\n");

    pucch_pdu->bwp_size = current_UL_BWP->BWPSize;
    pucch_pdu->bwp_start = current_UL_BWP->BWPStart;
    pucch_pdu->prb_start = pucchres->startingPRB;
    pucch_pdu->freq_hop_flag = pucchres->intraSlotFrequencyHopping!= NULL ?  1 : 0;
    pucch_pdu->second_hop_prb = pucchres->secondHopPRB!= NULL ?  *pucchres->secondHopPRB : 0;
    pucch_pdu->prb_size = 1; // format 0 or 1

    int n_uci = pucch->n_sr + pucch->n_harq + pucch->csi_payload.p1_bits;
    if (n_uci > (sizeof(uint64_t) * 8)) {
      LOG_E(NR_MAC, "PUCCH number of UCI bits exceeds payload size\n");
      return -1;
    }

    switch(pucchres->format.present) {
      case NR_PUCCH_Resource__format_PR_format0 :
        pucch_pdu->format_type = 0;
        pucch_pdu->initial_cyclic_shift = pucchres->format.choice.format0->initialCyclicShift;
        pucch_pdu->nr_of_symbols = pucchres->format.choice.format0->nrofSymbols;
        pucch_pdu->start_symbol_index = pucchres->format.choice.format0->startingSymbolIndex;
        pucch_pdu->mcs = get_pucch0_mcs(pucch->n_harq, pucch->n_sr, pucch->ack_payload, pucch->sr_payload);
        if (ue_fab_fack_f0)
          ue_fab_fack_f0(frame, slot, pucch->n_harq, pucch->n_sr, pucch->ack_payload, pucch->sr_payload);
        break;
      case NR_PUCCH_Resource__format_PR_format1 :
        pucch_pdu->format_type = 1;
        pucch_pdu->initial_cyclic_shift = pucchres->format.choice.format1->initialCyclicShift;
        pucch_pdu->nr_of_symbols = pucchres->format.choice.format1->nrofSymbols;
        pucch_pdu->start_symbol_index = pucchres->format.choice.format1->startingSymbolIndex;
        pucch_pdu->time_domain_occ_idx = pucchres->format.choice.format1->timeDomainOCC;
        if (pucch->n_harq > 0) {
          // only HARQ bits are transmitted, resource selection depends on SR
          // resource selection handled in function multiplex_pucch_resource
          pucch_pdu->n_bit = pucch->n_harq;
          pucch_pdu->payload = pucch->ack_payload;
        }
        else {
          // For a positive SR transmission using PUCCH format 1,
          // the UE transmits the PUCCH as described in 38.211 by setting b(0) = 0
          pucch_pdu->n_bit = pucch->n_sr;
          pucch_pdu->payload = 0;
        }
        break;
      case NR_PUCCH_Resource__format_PR_format2 :
        pucch_pdu->format_type = 2;
        pucch_pdu->n_bit = n_uci;
        pucch_pdu->nr_of_symbols = pucchres->format.choice.format2->nrofSymbols;
        pucch_pdu->start_symbol_index = pucchres->format.choice.format2->startingSymbolIndex;
        pucch_pdu->data_scrambling_id = pusch_id != NULL ? *pusch_id : mac->physCellId;
        pucch_pdu->dmrs_scrambling_id = id0 != NULL ? *id0 : mac->physCellId;
        pucch_pdu->prb_size = compute_pucch_prb_size(pucchres->format.choice.format2->nrofPRBs,
                                                     pucch->csi_payload.p1_bits,
                                                     pucch->n_harq,
                                                     pucch->n_sr,
                                                     pucch_Config->format2->choice.setup->maxCodeRate,
                                                     2,
                                                     pucchres->format.choice.format2->nrofSymbols,
                                                     8);
        pucch_pdu->payload = (pucch->csi_payload.part1_payload << (pucch->n_harq + pucch->n_sr))
                             | (pucch->sr_payload << pucch->n_harq) | pucch->ack_payload;
        break;
      case NR_PUCCH_Resource__format_PR_format3 :
        pucch_pdu->format_type = 3;
        pucch_pdu->n_bit = n_uci;
        pucch_pdu->nr_of_symbols = pucchres->format.choice.format3->nrofSymbols;
        pucch_pdu->start_symbol_index = pucchres->format.choice.format3->startingSymbolIndex;
        pucch_pdu->data_scrambling_id = pusch_id != NULL ? *pusch_id : mac->physCellId;
        if (pucch_Config->format3 == NULL) {
          pucch_pdu->pi_2bpsk = 0;
          pucch_pdu->add_dmrs_flag = 0;
        }
        else {
          pucchfmt = pucch_Config->format3->choice.setup;
          pucch_pdu->pi_2bpsk = pucchfmt->pi2BPSK!= NULL ?  1 : 0;
          pucch_pdu->add_dmrs_flag = pucchfmt->additionalDMRS!= NULL ?  1 : 0;
        }
        int f3_dmrs_symbols;
        if (pucchres->format.choice.format3->nrofSymbols==4)
          f3_dmrs_symbols = 1<<pucch_pdu->freq_hop_flag;
        else {
          if(pucchres->format.choice.format3->nrofSymbols<10)
            f3_dmrs_symbols = 2;
          else
            f3_dmrs_symbols = 2<<pucch_pdu->add_dmrs_flag;
        }
        pucch_pdu->prb_size = compute_pucch_prb_size(pucchres->format.choice.format3->nrofPRBs,
                                                     pucch->csi_payload.p1_bits,
                                                     pucch->n_harq,
                                                     pucch->n_sr,
                                                     pucch_Config->format3->choice.setup->maxCodeRate,
                                                     2 - pucch_pdu->pi_2bpsk,
                                                     pucchres->format.choice.format3->nrofSymbols - f3_dmrs_symbols,
                                                     12);
        pucch_pdu->payload = (pucch->csi_payload.part1_payload << (pucch->n_harq + pucch->n_sr))
                             | (pucch->sr_payload << pucch->n_harq) | pucch->ack_payload;
        break;
      case NR_PUCCH_Resource__format_PR_format4 :
        pucch_pdu->format_type = 4;
        pucch_pdu->nr_of_symbols = pucchres->format.choice.format4->nrofSymbols;
        pucch_pdu->start_symbol_index = pucchres->format.choice.format4->startingSymbolIndex;
        pucch_pdu->pre_dft_occ_len = pucchres->format.choice.format4->occ_Length;
        pucch_pdu->pre_dft_occ_idx = pucchres->format.choice.format4->occ_Index;
        pucch_pdu->data_scrambling_id = pusch_id!= NULL ? *pusch_id : mac->physCellId;
        if (pucch_Config->format3 == NULL) {
          pucch_pdu->pi_2bpsk = 0;
          pucch_pdu->add_dmrs_flag = 0;
        }
        else {
          pucchfmt = pucch_Config->format3->choice.setup;
          pucch_pdu->pi_2bpsk = pucchfmt->pi2BPSK!= NULL ?  1 : 0;
          pucch_pdu->add_dmrs_flag = pucchfmt->additionalDMRS!= NULL ?  1 : 0;
        }
        pucch_pdu->payload = (pucch->csi_payload.part1_payload << (pucch->n_harq + pucch->n_sr))
                             | (pucch->sr_payload << pucch->n_harq) | pucch->ack_payload;
        break;
      default :
        LOG_E(NR_MAC, "Undefined PUCCH format \n");
        return -1;
    }

    int sum_delta_pucch = get_sum_delta_pucch(mac, slot, frame);

    pucch_pdu->pucch_tx_power = get_pucch_tx_power_ue(mac,
                                                      scs,
                                                      pucch_Config,
                                                      sum_delta_pucch,
                                                      pucch_pdu->format_type,
                                                      pucch_pdu->prb_size,
                                                      pucch_pdu->freq_hop_flag,
                                                      pucch_pdu->add_dmrs_flag,
                                                      pucch_pdu->nr_of_symbols,
                                                      subframe_number,
                                                      n_uci,
                                                      pucch_pdu->prb_start);
  } else {
    LOG_E(NR_MAC, "problem with pucch configuration\n");
    return -1;
  }

  NR_PUCCH_ConfigCommon_t *pucch_ConfigCommon = current_UL_BWP->pucch_ConfigCommon;

  if (pucch_ConfigCommon->hoppingId != NULL)
    pucch_pdu->hopping_id = *pucch_ConfigCommon->hoppingId;
  else
    pucch_pdu->hopping_id = mac->physCellId;

  switch (pucch_ConfigCommon->pucch_GroupHopping){
      case 0 :
      // if neither, both disabled
      pucch_pdu->group_hop_flag = 0;
      pucch_pdu->sequence_hop_flag = 0;
      break;
    case 1 :
      // if enable, group enabled
      pucch_pdu->group_hop_flag = 1;
      pucch_pdu->sequence_hop_flag = 0;
      break;
    case 2 :
      // if disable, sequence disabled
      pucch_pdu->group_hop_flag = 0;
      pucch_pdu->sequence_hop_flag = 1;
      break;
    default:
      LOG_E(NR_MAC, "Group hopping flag undefined (0,1,2) \n");
      return -1;
  }
  return 0;
}

static int find_pucch_resource_set(NR_PUCCH_Config_t *pucch_Config, int size)
{
  // Procedure described in 38.213 Section 9.2.1

  AssertFatal(pucch_Config && pucch_Config->resourceSetToAddModList, "pucch-Config NULL, this function shouldn't have been called\n");
  AssertFatal(size <= 1706, "O_UCI cannot be larger that 1706 bits\n");

  // a first set of PUCCH resources with pucch-ResourceSetId = 0 if O UCI ≤ 2 including 1 or 2 HARQ-ACK information bits
  if (size <= 2)
    return 0;

  const int n_set = pucch_Config->resourceSetToAddModList->list.count;

  int N2 = 1706;
  int N3 = 1706;
  for (int i = 0; i < n_set; i++) {
    NR_PUCCH_ResourceSet_t *pucchresset = pucch_Config->resourceSetToAddModList->list.array[i];
    NR_PUCCH_ResourceId_t id = pucchresset->pucch_ResourceSetId;
    if (id == 1)
      N2 = pucchresset->maxPayloadSize ? *pucchresset->maxPayloadSize : 1706;
    if (id == 2)
      N3 = pucchresset->maxPayloadSize ? *pucchresset->maxPayloadSize : 1706;
  }

  // a second set of PUCCH resources with pucch-ResourceSetId = 1, if provided by higher layers, if 2 < O UCI ≤ N 2
  if (size <= N2)
    return 1;
  // a third set of PUCCH resources with pucch-ResourceSetId = 2, if provided by higher layers, if N 2 < O UCI ≤ N 3
  if (size <= N3)
    return 2;
  // a fourth set of PUCCH resources with pucch-ResourceSetId = 3, if provided by higher layers, if N 3 < O UCI ≤ 1706
  return 3;
}

NR_PUCCH_Resource_t *find_pucch_resource_from_list(struct NR_PUCCH_Config__resourceToAddModList *resourceToAddModList,
                                                   long resource_id)
{
  NR_PUCCH_Resource_t *pucch_resource = NULL;
  int n_list = resourceToAddModList->list.count;
  for (int i = 0; i < n_list; i++) {
    if (resourceToAddModList->list.array[i]->pucch_ResourceId == resource_id)
      pucch_resource = resourceToAddModList->list.array[i];
  }
  return pucch_resource;
}

static bool check_mux_acknack_csi(NR_PUCCH_Resource_t *csi_res, NR_PUCCH_Config_t *pucch_Config)
{
  bool ret;
  switch (csi_res->format.present) {
    case NR_PUCCH_Resource__format_PR_format2:
      ret = pucch_Config->format2->choice.setup->simultaneousHARQ_ACK_CSI ? true : false;
      break;
    case NR_PUCCH_Resource__format_PR_format3:
      ret = pucch_Config->format3->choice.setup->simultaneousHARQ_ACK_CSI ? true : false;
      break;
    case NR_PUCCH_Resource__format_PR_format4:
      ret = pucch_Config->format4->choice.setup->simultaneousHARQ_ACK_CSI ? true : false;
      break;
    default:
      AssertFatal(false, "Invalid PUCCH format for CSI\n");
  }
  return ret;
}

void get_pucch_start_symbol_length(NR_PUCCH_Resource_t *pucch_resource, int *start, int *length)
{
  switch (pucch_resource->format.present) {
    case NR_PUCCH_Resource__format_PR_format0:
      *length = pucch_resource->format.choice.format0->nrofSymbols;
      *start = pucch_resource->format.choice.format0->startingSymbolIndex;
      break;
    case NR_PUCCH_Resource__format_PR_format1:
      *length = pucch_resource->format.choice.format1->nrofSymbols;
      *start = pucch_resource->format.choice.format1->startingSymbolIndex;
      break;
    case NR_PUCCH_Resource__format_PR_format2:
      *length = pucch_resource->format.choice.format2->nrofSymbols;
      *start = pucch_resource->format.choice.format2->startingSymbolIndex;
      break;
    case NR_PUCCH_Resource__format_PR_format3:
      *length = pucch_resource->format.choice.format3->nrofSymbols;
      *start = pucch_resource->format.choice.format3->startingSymbolIndex;
      break;
    case NR_PUCCH_Resource__format_PR_format4:
      *length = pucch_resource->format.choice.format4->nrofSymbols;
      *start = pucch_resource->format.choice.format4->startingSymbolIndex;
      break;
    default:
      AssertFatal(false, "Invalid PUCCH format\n");
  }
}

void order_resources(PUCCH_sched_t *pucch, int num_res)
{
  int k = 0;
  while (k < num_res - 1) {
    int l = 0;
    while (l < num_res - 1 - k) {
      NR_PUCCH_Resource_t *pucch_resource = pucch[l].pucch_resource;
      int curr_start, curr_length;
      get_pucch_start_symbol_length(pucch_resource, &curr_start, &curr_length);
      pucch_resource = pucch[l + 1].pucch_resource;
      int next_start, next_length;
      get_pucch_start_symbol_length(pucch_resource, &next_start, &next_length);
      if (curr_start > next_start || (curr_start == next_start && curr_length < next_length)) {
        // swap resources
        PUCCH_sched_t temp_res = pucch[l];
        pucch[l] = pucch[l + 1];
        pucch[l + 1] = temp_res;
      }
      l++;
    }
    k++;
  }
}

bool check_overlapping_resources(PUCCH_sched_t *pucch, int j, int o)
{
  // assuming overlapping means if two resources overlaps in time,
  // ie share a symbol in the slot regardless of PRB
  NR_PUCCH_Resource_t *pucch_resource = pucch[j - o].pucch_resource;
  int curr_start, curr_length;
  get_pucch_start_symbol_length(pucch_resource, &curr_start, &curr_length);
  pucch_resource = pucch[j + 1].pucch_resource;
  int next_start, next_length;
  get_pucch_start_symbol_length(pucch_resource, &next_start, &next_length);

  if (curr_start == next_start)
    return true;
  if (curr_start + curr_length - 1 < next_start)
    return false;
  else
    return true;
}

static bool is_f0_or_f1(const NR_PUCCH_Resource_t *r)
{
  return r->format.present == NR_PUCCH_Resource__format_PR_format0 || r->format.present == NR_PUCCH_Resource__format_PR_format1;
}

static bool is_f1(const NR_PUCCH_Resource_t *r)
{
  return r->format.present == NR_PUCCH_Resource__format_PR_format1;
}

static bool is_f2_or_above(const NR_PUCCH_Resource_t *r)
{
  return r->format.present == NR_PUCCH_Resource__format_PR_format2 || r->format.present == NR_PUCCH_Resource__format_PR_format3
         || r->format.present == NR_PUCCH_Resource__format_PR_format4;
}

static void absorb_payload(PUCCH_sched_t *dst, PUCCH_sched_t *src)
{
  if (src->n_sr > 0 && dst->n_sr == 0) {
    dst->n_sr = src->n_sr;
    dst->sr_payload = src->sr_payload;
    src->n_sr = 0;
    src->sr_payload = 0;
  }
  if (src->n_harq > 0 && dst->n_harq == 0) {
    dst->n_harq = src->n_harq;
    dst->ack_payload = src->ack_payload;
    src->n_harq = 0;
    src->ack_payload = 0;
  }
  if (src->csi_payload.p1_bits > 0 && dst->csi_payload.p1_bits == 0) {
    dst->csi_payload = src->csi_payload;
    src->csi_payload = (typeof(src->csi_payload)){0};
  }
}

static void keep(PUCCH_sched_t *res, int i, PUCCH_sched_t *winner)
{
  static const PUCCH_sched_t empty = {0};
  if (winner == &res[i]) {
    res[i + 1] = res[i];
  }
  /* if winner is already res[i+1] there's nothing to copy */
  res[i] = empty;
}

static void merge_sr_harq_into_harq_resource(PUCCH_sched_t *res, int i, PUCCH_sched_t *harq_sch, PUCCH_sched_t *sr_sch)
{
  AssertFatal(harq_sch->n_harq > 0 && sr_sch->n_sr > 0, "Expected one HARQ-only and one SR-only resource\n");
  harq_sch->n_sr = sr_sch->n_sr;
  harq_sch->sr_payload = sr_sch->sr_payload;
  keep(res, i, harq_sch);
}

static void merge_f1_f1_positive_sr(PUCCH_sched_t *res, int i, PUCCH_sched_t *harq_sch, PUCCH_sched_t *sr_sch)
{
  sr_sch->n_harq = harq_sch->n_harq;
  sr_sch->ack_payload = harq_sch->ack_payload;
  sr_sch->n_sr = 0;
  sr_sch->sr_payload = 0;
  keep(res, i, sr_sch);
}

static void merge_harq_with_csi(PUCCH_sched_t *res,
                                int i,
                                PUCCH_sched_t *harq_sch,
                                PUCCH_sched_t *csi_sch,
                                NR_PUCCH_Resource_t *csi_res,
                                NR_PUCCH_Config_t *pucch_Config)
{
  AssertFatal(harq_sch->n_harq > 0, "Expected HARQ in harq_sch\n");
  AssertFatal(csi_sch->n_harq == 0, "Standard disallows >1 PUCCH with HARQ per slot\n");

  if (check_mux_acknack_csi(csi_res, pucch_Config)) {
    /* merge CSI (and any SR from csi_sch) into the HARQ resource */
    absorb_payload(harq_sch, csi_sch);

    if (!is_f2_or_above(harq_sch->pucch_resource)) {
      /* A PUCCH resource with CSI report means format >= 2. Hence the resource for
      multiplexed HARQ ACK and CSI report is chosen by HARQ ACK resource indicator
      from resource set id >= 1. As per 38.213 9.5.2. */
      int o_uci = harq_sch->n_harq + harq_sch->csi_payload.p1_bits + harq_sch->csi_payload.p2_bits;
      int res_set_id = find_pucch_resource_set(pucch_Config, o_uci);
      AssertFatal(res_set_id > 0, "Resource set id can't be 0 when multiplexing CSI and HARQ ACK and/or SR\n");
      const NR_PUCCH_ResourceSet_t *res_set = pucch_Config->resourceSetToAddModList->list.array[res_set_id];
      DevAssert(harq_sch->harq_ack_pucch_res_ind >= 0);
      long res_id = *res_set->resourceList.list.array[harq_sch->harq_ack_pucch_res_ind];
      harq_sch->pucch_resource = find_pucch_resource_from_list(pucch_Config->resourceToAddModList, res_id);
    }

    keep(res, i, harq_sch);
  } else {
    /* drop CSI; HARQ resource survives */
    if (csi_sch->n_sr > 0) {
      /* pull SR that was co-located with CSI over to the HARQ resource */
      AssertFatal(harq_sch->n_sr == 0, "We don't support more than 1 SR in a slot\n");
      if (is_f1(harq_sch->pucch_resource)) {
        LOG_E(MAC, "Not sure what to do here\n");
      }
      harq_sch->n_sr = csi_sch->n_sr;
      harq_sch->sr_payload = csi_sch->sr_payload;
    }
    keep(res, i, harq_sch);
  }
}

static void merge_f2p_f2p(PUCCH_sched_t *res, int i, NR_PUCCH_Config_t *pucch_Config)
{
  PUCCH_sched_t *harq_sch, *csi_sch;

  if (res[i + 1].csi_payload.p1_bits > 0) {
    AssertFatal(res[i].csi_payload.p1_bits == 0, "Multiplexing multiple CSI reports in a single PUCCH not supported yet\n");
    AssertFatal(res[i].n_harq > 0 && res[i + 1].n_harq == 0, "Expected HARQ in res[i] when CSI is in res[i+1]\n");
    harq_sch = &res[i];
    csi_sch = &res[i + 1];
  } else {
    AssertFatal(res[i].csi_payload.p1_bits > 0, "We expect at least one of the 2 PUCCH F2+ resources to carry CSI\n");
    AssertFatal(res[i + 1].csi_payload.p1_bits == 0, "Multiplexing multiple CSI reports in a single PUCCH not supported yet\n");
    AssertFatal(res[i + 1].n_harq > 0 && res[i].n_harq == 0, "Expected HARQ in res[i+1] when CSI is in res[i]\n");
    harq_sch = &res[i + 1];
    csi_sch = &res[i];
  }

  /* re-use the HARQ resource pointer for the mux check (standard says
   * simultaneousHARQ-ACK-CSI must be the same for F2/3/4, so either works) */
  merge_harq_with_csi(res, i, harq_sch, csi_sch, harq_sch->pucch_resource, pucch_Config);
}

static void merge_pair(PUCCH_sched_t *res, int i, NR_PUCCH_Config_t *pucch_Config)
{
  static const PUCCH_sched_t empty = {0};

  NR_PUCCH_Resource_t *cr = res[i].pucch_resource;
  NR_PUCCH_Resource_t *nr = res[i + 1].pucch_resource;

  bool curr_low = is_f0_or_f1(cr);
  bool next_low = is_f0_or_f1(nr);
  bool curr_high = is_f2_or_above(cr);
  bool next_high = is_f2_or_above(nr);

  /* both low-format */
  if (curr_low && next_low) {
    bool curr_sr = res[i].n_sr > 0 && res[i].n_harq == 0;
    bool curr_harq = res[i].n_sr == 0 && res[i].n_harq > 0;
    bool next_sr = res[i + 1].n_sr > 0 && res[i + 1].n_harq == 0;
    bool next_harq = res[i + 1].n_sr == 0 && res[i + 1].n_harq > 0;

    AssertFatal(curr_sr != curr_harq && next_sr != next_harq,
                "Expected one SR-only and one HARQ-only resource in the low-format pair\n");
    AssertFatal(curr_sr != next_sr, "We cannot have two SR resources or two HARQ resources here\n");

    bool f1_sr = is_f1(curr_sr ? cr : nr);
    bool f1_harq = is_f1(curr_harq ? cr : nr);

    PUCCH_sched_t *sr_sch = curr_sr ? &res[i] : &res[i + 1];
    PUCCH_sched_t *harq_sch = curr_harq ? &res[i] : &res[i + 1];

    if (!f1_sr && !f1_harq) {
      /* F0+F0 or F0+F1(SR) + F0(HARQ): HARQ resource wins, absorb SR */
      merge_sr_harq_into_harq_resource(res, i, harq_sch, sr_sch);
    } else if (f1_harq && !f1_sr) {
      /* F1(HARQ) + F0(SR): HARQ resource wins, SR just disappears (only HARQ sent) */
      keep(res, i, harq_sch);
    } else if (!f1_harq && f1_sr) {
      /* F0(HARQ) + F1(SR) or F1(SR) + F0(HARQ): HARQ resource wins */
      merge_sr_harq_into_harq_resource(res, i, harq_sch, sr_sch);
    } else {
      if (sr_sch->sr_payload == 0) {
        /* negative SR -> HARQ only in HARQ resource */
        keep(res, i, harq_sch);
      } else {
        /* positive SR -> HARQ only in SR resource */
        merge_f1_f1_positive_sr(res, i, harq_sch, sr_sch);
      }
    }
    return;
  }

  /* low + high */
  if (curr_low && next_high) {
    if (res[i].n_sr > 0 && res[i].n_harq == 0) {
      /* SR in low format -> into high-format resource */
      AssertFatal(res[i + 1].n_sr == 0, "We don't support multiple SR in a slot\n");
      res[i + 1].n_sr = res[i].n_sr;
      res[i + 1].sr_payload = res[i].sr_payload;
      res[i] = empty;
    } else if (res[i].n_harq > 0) {
      merge_harq_with_csi(res, i, &res[i], &res[i + 1], nr, pucch_Config);
    }
    return;
  }

  /* high + low */
  if (curr_high && next_low) {
    if (res[i + 1].n_sr > 0 && res[i + 1].n_harq == 0) {
      /* SR in low format -> into high-format resource */
      AssertFatal(res[i].n_sr == 0, "We don't support multiple SR in a slot\n");
      res[i].n_sr = res[i + 1].n_sr;
      res[i].sr_payload = res[i + 1].sr_payload;
      keep(res, i, &res[i]);
    } else if (res[i + 1].n_harq > 0) {
      merge_harq_with_csi(res, i, &res[i + 1], &res[i], cr, pucch_Config);
    }
    return;
  }

  /* both high-format */
  if (curr_high && next_high) {
    merge_f2p_f2p(res, i, pucch_Config);
    return;
  }

  AssertFatal(false, "Invalid PUCCH format combination: curr=%d next=%d\n", cr->format.present, nr->format.present);
}

static void merge_resources(PUCCH_sched_t *res, int num_res, NR_PUCCH_Config_t *pucch_Config)
{
  for (int i = 0; i < num_res - 1; i++)
    merge_pair(res, i, pucch_Config);
}

void multiplex_pucch_resource(NR_UE_MAC_INST_t *mac, PUCCH_sched_t *pucch, int num_res)
{
  NR_PUCCH_Config_t *pucch_Config = mac->current_UL_BWP->pucch_Config;
  order_resources(pucch, num_res);
  // following pseudocode in Ref. 38.213 section 9.2.5 to multiplex resources
  int j = 0;
  int o = 0;
  while (j <= num_res - 1) {
    if ((j < num_res - 1) && check_overlapping_resources(pucch, j, o)) {
      o++;
      j++;
    } else {
      if (o > 0) { // if there are overlapping resources, merge them
        merge_resources(&pucch[j - o], o + 1, pucch_Config);
        // move the resources to occupy the places left empty
        int num_empty = o;
        for (int i = j; i < num_res; i++)
          pucch[i - num_empty] = pucch[i];
        for (int e = num_res - num_empty; e < num_res; e++)
          memset(&pucch[e], 0, sizeof(pucch[e]));
        j = 0;
        o = 0;
        num_res = num_res - num_empty;
        order_resources(pucch, num_res);
      } else
        j++;
    }
  }
}

void configure_initial_pucch(PUCCH_sched_t *pucch, int res_ind, int pucch_ResourceCommon)
{
  /* see TS 38.213 9.2.1  PUCCH Resource Sets */
  int delta_PRI = res_ind;
  int n_CCE_0 = pucch->n_CCE;
  int N_CCE_0 = pucch->N_CCE;
  if (N_CCE_0 == 0)
    AssertFatal(1 == 0, "PUCCH No compatible pucch format found\n");
  int r_PUCCH = ((2 * n_CCE_0) / N_CCE_0) + (2 * delta_PRI);
  pucch->initial_pucch_id = r_PUCCH;
  pucch->pucch_resource = NULL; // not a dedicated PUCCH-Resource
  AssertFatal(pucch_ResourceCommon >= 0 && pucch_ResourceCommon < sizeofArray(initial_pucch_resource),
              "invalid pucch_ResourceCommon %d\n",
              pucch_ResourceCommon);
  pucch->pucch_ResourceCommon = pucch_ResourceCommon; // Table 9.2.1-1 row index
}

bool get_downlink_ack(NR_UE_MAC_INST_t *mac, frame_t frame, int slot, PUCCH_sched_t *pucch)
{
  uint32_t ack_data[NR_DL_MAX_NB_CW][NR_MAX_HARQ_PROCESSES] = {{0},{0}};
  uint32_t dai[NR_DL_MAX_NB_CW][NR_MAX_HARQ_PROCESSES] = {{0},{0}};       /* for serving cell */
  uint32_t dai_total[NR_DL_MAX_NB_CW][NR_MAX_HARQ_PROCESSES] = {{0},{0}}; /* for multiple cells */
  int number_harq_feedback = 0;
  uint32_t dai_max = 0;
  /* Aggregated Table 9.2.1-1 row for this PUCCH occasion, -1 if all HARQs are dedicated */
  int occasion_pucch_ResourceCommon = -1;

  NR_UE_DL_BWP_t *current_DL_BWP = mac->current_DL_BWP;
  NR_UE_UL_BWP_t *current_UL_BWP = mac->current_UL_BWP;

  bool two_transport_blocks = false;
  int number_of_code_word = 1;
  if (current_DL_BWP
      && current_DL_BWP->pdsch_Config
      && current_DL_BWP->pdsch_Config->maxNrofCodeWordsScheduledByDCI
      && current_DL_BWP->pdsch_Config->maxNrofCodeWordsScheduledByDCI[0] == 2) {
    two_transport_blocks = true;
    number_of_code_word = 2;
  }

  const int num_dl_harq = get_nrofHARQ_ProcessesForPDSCH(&mac->sc_info);
  int res_ind = -1;
  if (ue_fab_fack_cb_begin)
    ue_fab_fack_cb_begin(frame, slot);

  const int ackfix_spf = mac->frame_structure.numb_slots_frame;
  const int ackfix_wrap = MAX_FRAME_NUMBER * ackfix_spf;
  const int ackfix_now = (int)frame * ackfix_spf + slot;
  NR_UE_DL_HARQ_STATUS_t *ackfix_last = NULL, *ackfix_first = NULL;
  int ackfix_last_age = ackfix_wrap;
  for (int code_word = 0; code_word < NR_DL_MAX_NB_CW; code_word++) {
    for (int dl_harq_pid = 0; dl_harq_pid < num_dl_harq; dl_harq_pid++) {
      NR_UE_DL_HARQ_STATUS_t *h = &mac->dl_harq_info[dl_harq_pid][code_word];
      if (!h->active || h->fb_done)
        continue;
      const int occ = (int)h->ul_frame * ackfix_spf + h->ul_slot; /* frame_t is unsigned: int first */
      const int occ_age = ((ackfix_now - occ) % ackfix_wrap + ackfix_wrap) % ackfix_wrap;
      if (occ_age > 0 && occ_age < ackfix_wrap / 2) {
        h->fb_done = true;
        ackfix_st.expired++;
        continue;
      }
      if (occ_age != 0 || h->dai_conflict || h->dai_cumul <= 0 || h->dai_cumul > (two_transport_blocks ? 16 : 32)
          || code_word >= number_of_code_word || get_FeedbackDisabled(mac->sc_info.downlinkHARQ_FeedbackDisabled_r17, dl_harq_pid))
        continue; /* only entries whose bits this PUCCH carries can choose its resource */
      const int dci_age = ((ackfix_now - h->dci_abs_slot) % ackfix_wrap + ackfix_wrap) % ackfix_wrap;
      if (dci_age < ackfix_last_age || (dci_age == ackfix_last_age && h->dai_cumul > ackfix_last->dai_cumul)) {
        ackfix_last_age = dci_age;
        ackfix_last = h;
      }
    }
  }
  if (ackfix_last)
    res_ind = ackfix_last->pucch_resource_indicator;
  const int ackfix_maxidx = two_transport_blocks ? 16 : 32; /* o_ACK bits: 2 per position with two TBs */
  bool ackfix_suspect[NR_DL_MAX_NB_CW][NR_MAX_HARQ_PROCESSES] = {{false}};
  int ackfix_common = -1; /* any HARQ fixed on Table 9.2.1-1 keeps the whole occasion common (as before) */

  /* look for dl acknowledgment which should be done on current uplink slot */
  for (int code_word = 0; code_word < number_of_code_word; code_word++) {
    for (int dl_harq_pid = 0; dl_harq_pid < num_dl_harq; dl_harq_pid++) {
      NR_UE_DL_HARQ_STATUS_t *current_harq = &mac->dl_harq_info[dl_harq_pid][code_word];
      if (!current_harq->active || current_harq->fb_done || current_harq->ul_frame != frame || current_harq->ul_slot != slot)
        continue;
      LOG_D(PHY, "HARQ pid %d is active for %d.%d\n", dl_harq_pid, current_harq->ul_frame, current_harq->ul_slot);
      current_harq->fb_done = true;
      if (get_FeedbackDisabled(mac->sc_info.downlinkHARQ_FeedbackDisabled_r17, dl_harq_pid)) {
        LOG_W(NR_MAC, "skipping DLSCH ACK/NACK reporting for harq pid %d\n", dl_harq_pid);
        current_harq->active = false;
        current_harq->ack_received = false;
        continue;
      }
      int fack_r = 0, fack_ack = 0;
      if (!current_harq->ack_received && ue_fab_fack_cb_claim)
        fack_r = ue_fab_fack_cb_claim(frame, slot, code_word, dl_harq_pid, &fack_ack);
      if (!current_harq->ack_received && !fack_r)
        LOG_E(NR_MAC, "DLSCH ACK/NACK reporting initiated for harq pid %d before DLSCH decoding completed\n", dl_harq_pid);
      const int ack = current_harq->ack_received ? current_harq->ack : fack_r == 2 ? fack_ack : 0;
      if (current_harq->ack_received) {
        current_harq->active = false;
        current_harq->ack_received = false;
      }
      if (current_harq->dai_conflict && current_harq->dai_cumul <= 0) {
        ackfix_st.nopos++; /* an impossible counter jump: no position, the codebook does not grow for it */
        continue;
      }
      if (current_harq->dai_cumul <= 0 || current_harq->dai_cumul > ackfix_maxidx) {
        LOG_E(NR_MAC, "PUCCH Downlink DAI is invalid (%d), harq pid %d skipped\n", current_harq->dai_cumul, dl_harq_pid);
        continue; /* OAI returned false here: no HARQ bit at all */
      }
      if (!ackfix_first)
        ackfix_first = current_harq;
      if (current_harq->pucch_ResourceCommon >= 0) {
        if (ackfix_common >= 0 && ackfix_common != current_harq->pucch_ResourceCommon)
          LOG_E(NR_MAC, "mixed occasion pucch_ResourceCommon %d vs %d (kept the first)\n", ackfix_common, current_harq->pucch_ResourceCommon);
        else
          ackfix_common = current_harq->pucch_ResourceCommon;
      }
      if (res_ind == -1)
        res_ind = current_harq->pucch_resource_indicator;
      bool suspect = current_harq->dai_conflict;
      if (current_harq->pucch_resource_indicator != res_ind) {
        LOG_W(NR_MAC,
              "Value of pucch_resource_indicator %d not matching the last DCI's %d (Possibly due to a false DCI): NACK at its "
              "position\n",
              current_harq->pucch_resource_indicator,
              res_ind);
        suspect = true;
      }
      if (current_harq->dai_cumul > dai_max)
        dai_max = current_harq->dai_cumul;
      const int dai_index = current_harq->dai_cumul - 1;
      if (dai[code_word][dai_index] == 0) {
        number_harq_feedback++;
        dai[code_word][dai_index] = (dai_index % 4) + 1; // value between 1 and 4
        ack_data[code_word][dai_index] = suspect ? 0 : ack;
        ackfix_suspect[code_word][dai_index] = suspect;
        if (fack_r == 1 && !suspect && ue_fab_fack_cb_pos)
          ue_fab_fack_cb_pos(frame, slot, two_transport_blocks ? 2 * dai_index + code_word : dai_index);
      } else {
        const int fack_idx = two_transport_blocks ? 2 * dai_index + code_word : dai_index;
        if (ackfix_suspect[code_word][dai_index] && !suspect) {
          if (fack_r == 1 && ue_fab_fack_cb_pos)
            ue_fab_fack_cb_pos(frame, slot, fack_idx); /* the earlier claim was suspect (never bound): this one counts */
        } else if (ackfix_suspect[code_word][dai_index] || !suspect) {
          if (ue_fab_fack_cb_drop)
            ue_fab_fack_cb_drop(frame, slot, fack_idx); /* two clean or two suspect claims: NACK, never bound */
        }
        ackfix_st.dup++;
        if (ackfix_suspect[code_word][dai_index] && !suspect) {
          ack_data[code_word][dai_index] = ack;
          ackfix_suspect[code_word][dai_index] = false;
        } else if (!(!ackfix_suspect[code_word][dai_index] && suspect)) {
          ack_data[code_word][dai_index] = 0;
        }
      }
      ackfix_st.conflict += suspect;
      LOG_D(NR_MAC, "%4d.%2d Sent %d ack on harq pid %d\n", frame, slot, ack, dl_harq_pid);
    }
  }
  NR_UE_DL_HARQ_STATUS_t *ackfix_res = ackfix_last ? ackfix_last : ackfix_first;
  if (ackfix_res) {
    pucch->harq_ack_pucch_res_ind = res_ind;
    pucch->n_CCE = ackfix_res->n_CCE;
    pucch->N_CCE = ackfix_res->N_CCE;
  }
  occasion_pucch_ResourceCommon = ackfix_common;

  /* no any ack to transmit */
  if (number_harq_feedback == 0) {
    return false;
  }
  else  if (number_harq_feedback > (sizeof(uint32_t)*8)) {
    LOG_E(MAC,"PUCCH number of ack bits exceeds payload size\n");
    return false;
  }

  for (int code_word = 0; code_word < number_of_code_word; code_word++) {
    for (uint32_t i = 0; i < dai_max ; i++ ) {
      if (dai[code_word][i] == 0) {
        dai[code_word][i] = (i % 4) + 1; // it covers case for which PDCCH DCI has not been successfully decoded and so it has been missed
        ack_data[code_word][i] = 0;      // nack data transport block which has been missed
        number_harq_feedback++;
      }
      if (two_transport_blocks == true) {
        dai_total[code_word][i] = dai[code_word][i]; /* for a single cell, dai_total is the same as dai of first cell */
      }
    }
  }

  int M = dai_max;
  int j = 0;
  uint32_t V_temp = 0;
  uint32_t V_temp2 = 0;
  int O_ACK = 0;
  uint32_t o_ACK = 0;
  int O_bit_number_cw0 = 0;
  int O_bit_number_cw1 = 0;

  for (int m = 0; m < M ; m++) {
    if (dai[0][m] <= V_temp) {
      j = j + 1;
    }

    V_temp = dai[0][m]; /* value of the counter DAI for format 1_0 and format 1_1 on serving cell c */

    if (dai_total[0][m] == 0) {
      V_temp2 = dai[0][m];
    } else {
      V_temp2 = dai[1][m];         /* second code word has been received */
      O_bit_number_cw1 = (8 * j) + 2*(V_temp - 1) + 1;
      o_ACK = o_ACK | (ack_data[1][m] << O_bit_number_cw1);
    }

    if (two_transport_blocks == true) {
      O_bit_number_cw0 = (8 * j) + 2*(V_temp - 1);
    }
    else {
      O_bit_number_cw0 = (4 * j) + (V_temp - 1);
    }

    o_ACK = o_ACK | (ack_data[0][m] << O_bit_number_cw0);
    LOG_D(MAC,"m %d bit number %d o_ACK %d\n",m,O_bit_number_cw0,o_ACK);
  }

  if (V_temp2 < V_temp) {
    j = j + 1;
  }

  if (two_transport_blocks == true) {
    O_ACK = 2 * ( 4 * j + V_temp2);  /* for two transport blocks */
  }
  else {
    O_ACK = 4 * j + V_temp2;         /* only one transport block */
  }

  if (number_harq_feedback != O_ACK) {
    LOG_E(MAC, "PUCCH Error for number of bits for acknowledgment (%d vs O_ACK %d): sending O_ACK bits\n", number_harq_feedback, O_ACK);
    ackfix_st.fallback++;
    number_harq_feedback = O_ACK;
  }
  ackfix_report(mac, frame, slot);
  if (ue_fab_fack_cb_end)
    ue_fab_fack_cb_end(frame, slot, number_harq_feedback, two_transport_blocks);

  NR_PUCCH_Config_t *pucch_Config = current_UL_BWP ? current_UL_BWP->pucch_Config : NULL;
  // Any HARQ on 9.2.1 keeps the whole occasion on Table 9.2.1-1 (PRI/set at DCI)
  // Else if dedicated ResourceSet still absent at TX, use current BWP pucch-ResourceCommon
  if (occasion_pucch_ResourceCommon >= 0 || !nr_ue_has_dedicated_pucch_resource_set(pucch_Config)) {
    int pucch_ResourceCommon = occasion_pucch_ResourceCommon;
    if (pucch_ResourceCommon < 0) { // Fall back to active BWP pucch-ResourceCommon
      AssertFatal(current_UL_BWP && current_UL_BWP->pucch_ConfigCommon && current_UL_BWP->pucch_ConfigCommon->pucch_ResourceCommon,
                  "pucch_ResourceCommon NULL\n");
      pucch_ResourceCommon = *current_UL_BWP->pucch_ConfigCommon->pucch_ResourceCommon;
    }
    configure_initial_pucch(pucch, res_ind, pucch_ResourceCommon);
  } else {
    int resource_set_id = find_pucch_resource_set(pucch_Config, O_ACK);
    int n_list = pucch_Config->resourceSetToAddModList->list.count;
    AssertFatal(resource_set_id < n_list, "Invalid PUCCH resource set id %d\n", resource_set_id);
    n_list = pucch_Config->resourceSetToAddModList->list.array[resource_set_id]->resourceList.list.count;
    AssertFatal(res_ind < n_list, "Invalid PUCCH resource id %d\n", res_ind);
    long *acknack_resource_id =
        pucch_Config->resourceSetToAddModList->list.array[resource_set_id]->resourceList.list.array[res_ind];
    AssertFatal(acknack_resource_id != NULL, "Couldn't find PUCCH Resource ID in ResourceSet\n");
    NR_PUCCH_Resource_t *acknack_resource = find_pucch_resource_from_list(pucch_Config->resourceToAddModList, *acknack_resource_id);
    AssertFatal(acknack_resource != NULL, "Couldn't find PUCCH Resource ID for ACK/NACK in PUCCH resource list\n");
    pucch->pucch_resource = acknack_resource;
    LOG_D(MAC, "frame %d slot %d pucch acknack payload %d\n", frame, slot, o_ACK);
  }
  pucch->ack_payload = reverse_bits(o_ACK, number_harq_feedback);
  pucch->n_harq = number_harq_feedback;

  return (number_harq_feedback > 0);
}

static void nr_ue_pucch_scheduler(NR_UE_MAC_INST_t *mac, frame_t frame, int slot)
{
  PUCCH_sched_t pucch[3] = {0}; // TODO the size might change in the future in case of multiple SR or multiple CSI in a slot
  int num_res = 0;

  if (mac->ra.ra_pucch) {
    // scheduling PUCCH prepared in advance for MSG4
    RA_PUCCH_SCHED_t *ra_pucch = mac->ra.ra_pucch;
    if (ra_pucch->sched_frame == frame && ra_pucch->sched_slot == slot) {
      fapi_nr_ul_config_request_pdu_t *pdu = lockGet_ul_config(mac, frame, slot, FAPI_NR_UL_CONFIG_TYPE_PUCCH);
      if (!pdu) {
        LOG_E(NR_MAC, "Error in pucch allocation\n");
        return;
      }
      pdu->pucch_config_pdu = ra_pucch->pucch_pdu;
      free_and_zero(mac->ra.ra_pucch);
      release_ul_config(pdu, false);
      return;
    }
  }

  // SR
  if (mac->state == UE_CONNECTED && trigger_periodic_scheduling_request(mac, &pucch[0], frame, slot)) {
    num_res++;
    // TODO check if the PUCCH resource for the SR transmission occasion overlap with a UL-SCH resource
  }

  // CSI
  int csi_res = 0;
  if (mac->state == UE_CONNECTED)
    csi_res = nr_get_csi_measurements(mac, frame, slot, &pucch[num_res].csi_payload, &pucch[num_res].pucch_resource);
  if (csi_res > 0) {
    num_res += csi_res;
  }

  // ACKNACK
  bool any_harq = get_downlink_ack(mac, frame, slot, &pucch[num_res]);
  if (any_harq)
    num_res++;

  if (num_res == 0)
    return;
  // do no transmit pucch if only SR scheduled and it is negative
  if (num_res == 1 && pucch[0].n_sr > 0 && pucch[0].sr_payload == 0)
    return;

  // Common HARQ (TS 38.213 clause 9.2.1, Table 9.2.1-1): keep only ACK in this slot, drop dedicated resources
  int common_harq = -1;
  for (int i = 0; i < num_res; i++) {
    if (pucch[i].pucch_resource == NULL && pucch[i].n_harq > 0) {
      common_harq = i;
      break;
    }
  }
  if (common_harq >= 0) {
    const PUCCH_sched_t harq = pucch[common_harq];
    memset(pucch, 0, sizeof(pucch));
    pucch[0] = harq;
    num_res = 1;
  } else if (num_res > 1) {
    // multiplex dedicated PUCCH-Resource (TS 38.213 clause 9.2.5.1 / 9.2.5.2)
    multiplex_pucch_resource(mac, pucch, num_res);
  }

  for (int j = 0; j < num_res; j++) {
    if (pucch[j].n_harq + pucch[j].n_sr + pucch[j].csi_payload.p1_bits != 0) {
      LOG_D(NR_MAC,
            "%d.%d configure pucch, O_ACK %d, O_SR %d, O_CSI %d\n",
            frame,
            slot,
            pucch[j].n_harq,
            pucch[j].n_sr,
            pucch[j].csi_payload.p1_bits);

      // checking if we need to schedule pucch[j] on PUSCH
      if (schedule_uci_on_pusch(mac, frame, slot, &pucch[j], mac->current_UL_BWP))
        continue;

      fapi_nr_ul_config_request_pdu_t *pdu = lockGet_ul_config(mac, frame, slot, FAPI_NR_UL_CONFIG_TYPE_PUCCH);
      if (!pdu) {
        LOG_E(NR_MAC, "Error in pucch allocation\n");
        return;
      }
      int ret = nr_ue_configure_pucch(mac,
                                      slot,
                                      frame,
                                      mac->crnti, // FIXME not sure this is valid for all pucch instances
                                      &pucch[j],
                                      &pdu->pucch_config_pdu);
      if (ret != 0)
        remove_ul_config_last_item(pdu);
      release_ul_config(pdu, false);
    }
  }
}

int u7c_pucch(const u7c_ctx_t *c, const fapi_nr_ul_config_pucch_pdu *p, const u7c_opt_t *o, int slot, uint64_t w[3],
              int *fab_rej)
{
  (void)c;
  int rej = U7C_OK;
  const int f = p->format_type, L = p->nr_of_symbols, S = p->start_symbol_index;
  if (f > 2)
    rej = U7C_REJ_PUCCH_FMT;
  else if (f == 2 && p->n_bit > 11)
    rej = U7C_REJ_F2_BITS;
  else if (p->group_hop_flag || p->sequence_hop_flag)
    rej = U7C_REJ_HOP; /* not supported: no test vector covers group / sequence hopping */
  const int prb = p->prb_start + p->bwp_start, prb2 = p->second_hop_prb + p->bwp_start;
  if (rej == U7C_OK
      && !(u9_fit(slot, 4, 0) && u9_fit(S, 3, 0) && u9_fit(L, 3, 0) && u9_fit(p->initial_cyclic_shift, 3, 0)
           && u9_fit(p->mcs, 3, 0) && u9_fit(p->time_domain_occ_idx, 2, 0) && u9_fit(prb, 8, 0) && u9_fit(prb2, 8, 0)
           && u9_fit(p->hopping_id, 9, 0) && u9_fit(p->data_scrambling_id, 15, 0) && u9_fit(p->dmrs_scrambling_id, 15, 0)
           && (f != 2 || p->payload <= 0xFFFFFFFFull)))
    rej = U7C_REJ_FIELD;
  /* ue_u7.h 0x43 (u7_pucch_job.py words): w0 format [1:0], slot [6:2], start symbol [10:7], symbols [14:11], freq hop
   * [15], group hop [16], sequence hop [17], m0 [21:18], m_cs [25:22] (F0: OAI's PDU field mcs), OCC [28:26] (F1),
   * n_bit [33:29] F0 / F1 <= 2, F2 <= 11 when accepted */
  const uint64_t nbit = p->n_bit < 31 ? p->n_bit : 31, nprb = p->prb_size < 31 ? p->prb_size : 31;
  w[0] = (uint64_t)(f & 3) | u9_f(slot & 31, 2) | u9_f(S & 15, 7) | u9_f(L & 15, 11) | u9_f(p->freq_hop_flag & 1, 15)
         | u9_f(p->group_hop_flag & 1, 16) | u9_f(p->sequence_hop_flag & 1, 17) | u9_f(p->initial_cyclic_shift & 15, 18)
         | u9_f(p->mcs & 15, 22) | u9_f(p->time_domain_occ_idx & 7, 26) | u9_f(nbit, 29) | u9_f(prb & 0x1FF, 34)
         | u9_f(prb2 & 0x1FF, 43) | u9_f(nprb, 52);
  w[1] = (p->payload & 0xFFFFFFFFull) | u9_f(p->hopping_id & 0x3FF, 32) | u9_f(p->rnti, 42);
  w[2] = (uint64_t)p->data_scrambling_id | u9_f(p->dmrs_scrambling_id, 16) | u9_f(o->gain, 32);
  if (fab_rej) { /* ue_ul_job's PUCCH check (u7_harness.py _check PUCCH) */
    int k = L >= 1 && S + L <= 14 && f <= 2;
    if (f == 2)
      k = k && nbit >= 3 && nbit <= 11 && nprb >= 1 && nprb <= 16 && L <= 2;
    if (f == 0)
      k = k && L <= 2;
    if (f == 1)
      k = k && L >= 4 && nbit <= 2;
    *fab_rej = !k;
  }
  return rej;
}

static fkh_occ_t *occ_of(fkh_cb_t *c, int frame, int slot) { return &c->occ[((frame & 3) * 20 + (slot % 20)) % FKH_NOCC]; }

void fkh_cb_begin(fkh_cb_t *c, int frame, int slot)
{
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->n && (o->frame != frame || o->slot != slot)) c->n_untaken++; /* 40 ms old and never taken by P10 */
  memset(o, 0, sizeof(*o));
  o->used = 1;
  o->frame = frame & 1023;
  o->slot = slot;
  pthread_mutex_unlock(&c->mu);
}

int fkh_cb_pend(fkh_cb_t *c, int frame, int slot, int idx, uint32_t tag, int pdsch_frame, int pdsch_slot, int pid)
{
  int r = -1;
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && !o->closed && o->frame == (frame & 1023) && o->slot == slot) {
    if (o->n >= FKH_NPEND) {
      o->overflow++;
      c->n_overflow++;
    } else {
      o->p[o->n++] = (fkh_pend_t){.idx = idx, .tag = tag, .frame = pdsch_frame & 1023, .slot = pdsch_slot, .pid = pid};
      c->n_pend++;
      r = 0;
    }
  }
  pthread_mutex_unlock(&c->mu);
  return r;
}

void fkh_cb_drop(fkh_cb_t *c, int frame, int slot, int idx)
{
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->frame == (frame & 1023) && o->slot == slot)
    for (int i = 0; i < o->n; i++)
      if (o->p[i].idx == idx) {
        o->p[i] = o->p[--o->n];
        c->n_drop_dup++;
        i--;
      }
  pthread_mutex_unlock(&c->mu);
}

void fkh_cb_end(fkh_cb_t *c, int frame, int slot, int n_harq, int two_tb)
{
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->frame == (frame & 1023) && o->slot == slot) {
    o->closed = 1;
    o->n_harq = n_harq;
    o->two_tb = two_tb;
    /* a position outside the final codebook is dropped: constant NACK */
    for (int i = 0; i < o->n; i++)
      if (o->p[i].idx < 0 || o->p[i].idx >= n_harq) {
        o->p[i] = o->p[--o->n];
        c->n_stale++;
        i--;
      }
  }
  pthread_mutex_unlock(&c->mu);
}

int fkh_cb_take(fkh_cb_t *c, int frame, int slot, fkh_pend_t *out, int cap, int *n_harq_out)
{
  int n = 0;
  *n_harq_out = 0;
  pthread_mutex_lock(&c->mu);
  fkh_occ_t *o = occ_of(c, frame, slot);
  if (o->used && o->frame == (frame & 1023) && o->slot == slot) {
    if (o->closed) {
      n = o->n < cap ? o->n : cap;
      memcpy(out, o->p, sizeof(fkh_pend_t) * n);
      *n_harq_out = o->n_harq;
      c->n_taken += n;
    } else if (o->n)
      c->n_stale++; /* begun, never closed (get_downlink_ack returned early): its positions are not trusted */
    o->used = 0;
  }
  pthread_mutex_unlock(&c->mu);
  return n;
}

int fkh_f0_mcs(int n_harq, int n_sr, int ack_payload, int sr_payload)
{
  static const int h1[2] = {0, 6}, h2[4] = {0, 3, 9, 6}, s1[2] = {3, 9}, s2[4] = {1, 4, 10, 7};
  if (n_sr == 0 || sr_payload == 0)
    return n_harq == 1 ? h1[ack_payload & 1] : h2[ack_payload & 3];
  if (sr_payload == 1) {
    if (n_harq == 1) return s1[ack_payload & 1];
    if (n_harq == 2) return s2[ack_payload & 3];
  }
  return 0;
}

uint16_t fkh_f0_lut(int n_harq, int n_sr, int sr_payload)
{
  uint16_t l = 0;
  for (int i = 0; i < 4; i++) l |= (uint16_t)((fkh_f0_mcs(n_harq, n_sr, i, sr_payload) & 15) << (4 * i));
  return l;
}

int32_t fkh_off(int s_b, int n_ta_offset, int ta, double fs_hz)
{
  const double k = fs_hz > 0 ? 122.88e6 / fs_hz : 1.0;
  const double o = (double)fkh_sym_start(s_b) - ((double)n_ta_offset + (double)ta) * k;
  return (int32_t)(o < 0 ? o - 0.5 : o + 0.5);
}

static uint64_t fkh_bits(uint64_t w, int hi, int lo) { return (w >> lo) & ((1ull << (hi - lo + 1)) - 1); }

int fkh_uci_check(const fkh_uci_t *u, int spslot)
{
  if (u->nb < 0 || u->nb > FKH_NB) return FKH_FMT_NB;
  if (u->frame < 0 || u->frame > 1023 || u->slot < 0 || u->slot > 19) return FKH_FMT_FIELD;
  const uint64_t w0 = u->w[0], w1 = u->w[1];
  const int fmt = (int)fkh_bits(w0, 1, 0), S = (int)fkh_bits(w0, 10, 7), L = (int)fkh_bits(w0, 14, 11), nbit = (int)fkh_bits(w0, 33, 29),
            nprb = (int)fkh_bits(w0, 56, 52);
  if (u->s_b != S || S > 13) return FKH_FMT_SB;
  if (fmt > 2 || L < 1 || L > 2 || S + L > 14) return FKH_FMT_PUCCH;
  if (fmt == 0 && nbit > 2) return FKH_FMT_PUCCH;
  if (fmt == 1) return FKH_FMT_PUCCH; /* F1 is always longer than 2 symbols (L >= 4): refused */
  if (fmt == 2 && (nbit < 3 || nbit > 11 || nprb < 1 || nprb > 16)) return FKH_FMT_PUCCH;
  if (spslot > 0 && (u->off < -spslot || u->off >= spslot)) return FKH_FMT_OFF;
  uint32_t seen = 0;
  for (int i = 0; i < u->nb; i++) {
    const fkh_bind_t *b = &u->b[i];
    if (b->src < 0 || b->src > 2) return FKH_FMT_SRC;
    const int lim = fmt == 0 ? 2 : nbit;
    if (b->pos < 0 || b->pos >= lim || b->pos > 15) return FKH_FMT_POS;
    if (seen & (1u << b->pos)) return FKH_FMT_POSDUP;
    seen |= 1u << b->pos;
    if (b->src == FKH_SRC_BOUND && ((w1 >> b->pos) & 1)) return FKH_FMT_BOUNDBIT; /* bound bits must be 0 in the payload */
    if (b->frame < 0 || b->frame > 1023 || b->slot < 0 || b->slot > 19 || b->pid < 0 || b->pid > 31) return FKH_FMT_FIELD;
  }
  return FKH_FMT_OK;
}

int fkh_uci_pack(const fkh_uci_t *u, uint64_t *w, int cap, int spslot)
{
  const int r = fkh_uci_check(u, spslot);
  if (r) return -r;
  if (cap < 5 + u->nb) return -FKH_FMT_NB;
  w[0] = (uint64_t)FKH_UCI_H0 | ((uint64_t)(4 + u->nb) << 8) | ((uint64_t)u->nb << 16) | ((uint64_t)(u->frame & 1023) << 20)
         | ((uint64_t)(u->slot & 31) << 30) | ((uint64_t)(u->s_b & 15) << 35) | ((uint64_t)(u->seq & 0xFFFF) << 39);
  w[1] = (uint64_t)(uint32_t)u->off | ((uint64_t)u->lut << 32);
  w[2] = u->w[0];
  w[3] = u->w[1];
  w[4] = u->w[2];
  for (int i = 0; i < u->nb; i++) {
    const fkh_bind_t *b = &u->b[i];
    w[5 + i] = (uint64_t)b->tag | ((uint64_t)(b->frame & 1023) << 32) | ((uint64_t)(b->slot & 31) << 42)
               | ((uint64_t)(b->pid & 31) << 47) | ((uint64_t)(b->pos & 15) << 52) | ((uint64_t)(b->src & 3) << 56);
  }
  return 5 + u->nb;
}

