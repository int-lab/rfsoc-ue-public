/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * u5r_code.inc: The rate-matching rectangle code of the A53 glue (u5_rect.c) as an extract for the R5.
 */
#define RNTI_NAMES /* see 38.321  Table 7.1-2  RNTI usage */      \
  R(TYPE_C_RNTI_) /* Cell RNTI */                                  \
  R(TYPE_CS_RNTI_) /* Configured Scheduling RNTI */                \
  R(TYPE_TC_RNTI_) /* Temporary C-RNTI */                          \
  R(TYPE_P_RNTI_) /* Paging RNTI */                                \
  R(TYPE_SI_RNTI_) /* System information RNTI */                   \
  R(TYPE_RA_RNTI_) /* Random Access RNTI */                        \
  R(TYPE_MSGB_RNTI_) /* Random Access MsgB RNTI */                 \
  R(TYPE_SP_CSI_RNTI_) /* Semipersistent CSI reporting on PUSCH */ \
  R(TYPE_SFI_RNTI_) /* Slot Format Indication on the given cell */ \
  R(TYPE_INT_RNTI_) /* Indication pre-emption in DL */            \
  R(TYPE_TPC_PUSCH_RNTI_) /* PUSCH power control */               \
  R(TYPE_TPC_PUCCH_RNTI_) /* PUCCH power control */               \
  R(TYPE_TPC_SRS_RNTI_)                                           \
  R(TYPE_MCS_C_RNTI_)

#define R(k) k ,
typedef enum { RNTI_NAMES } nr_rnti_type_t;
#undef R

int u5r_ssb_sym_in_slot(const u5r_ssb_t *s, int i, int frame, int slot)
{
  if (!s || !s->valid || i < 0 || i >= s->lmax)
    return -1;
  if (!((s->mask[i / 32] >> (31 - (i % 32))) & 1)) /* is_ssb_index_transmitted, phy_procedures_nr_ue.c:834-839 */
    return -1;
  if (s->period != 0 && (frame % (1 << (s->period - 1)))) /* get_ssb_index_in_symbol, phy_procedures_nr_ue.c:943 */
    return -1;
  const int a = s->sym_abs[i];
  if (a / 14 == slot)
    return a % 14;
  const int hf = a + s->slots_per_frame * 14 / 2; /* second half frame only for ms5, is_ssb_in_symbol :924-925 */
  if (s->period == 0 && hf / 14 == slot)
    return hf % 14;
  return -1;
}

static const int8_t u5r_num_k[19] = {0, 1, 1, 1, 1, 1, 4, 2, 2, 6, 3, 4, 4, 3, 3, 3, 4, 4, 4}; /* OAI num_k[row - 1] */

int u5r_csi_rect_why(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, u5_rect_t *r)
{
  int mult = 2, k0_step = 0, num_k0 = 1, num_kp = 2;
  switch (c->row) {
    case 1: num_kp = 1; mult = 1; k0_step = 4; num_k0 = 3; break;
    case 2: num_kp = 1; mult = 1; break;
    case 4: num_kp = 2; mult = 4; k0_step = 2; num_k0 = 2; break;
    case 3: case 6: case 9: break; /* OAI's default branch, single symbol */
    default: return U5R_WHY_ROW;   /* multi-symbol rows and rows outside 1..18 */
  }
  uint32_t pat = 0;
  int found = 0, over = 0;
  for (int bit = 0; bit < 13 && found < u5r_num_k[c->row]; bit++) {
    if (!((c->freq_domain >> bit) & 1))
      continue;
    for (int k0 = 0; k0 < num_k0; k0++)
      for (int kp = 0; kp < num_kp; kp++) {
        const int re = bit * mult + k0 * k0_step + kp; /* up to 51 for row 4: no shift beyond the word */
        if (re > 11)
          over = 1;
        else
          pat |= 1u << re;
      }
    found++;
  }
  if (found < u5r_num_k[c->row])
    return U5R_WHY_FD;
  if (over)
    return U5R_WHY_PAT; /* only for bits outside the row's RRC bitmap (OAI's MAC never produces them) */
  if (c->symb_l0 >= 14 || c->nr_of_rbs == 0)
    return U5R_WHY_FIELD;
  memset(r, 0, sizeof *r); /* defined padding: add() de-duplicates with memcmp */
  r->sym = (uint16_t)(1u << c->symb_l0); /* single-symbol rows occupy l0 only (TS 38.211 Table 7.4.1.5.3-1) */
  r->rb0 = c->start_rb;
  r->rb1 = (uint16_t)(c->start_rb + c->nr_of_rbs - 1);
  r->pat = (uint16_t)pat;
  r->par = c->freq_density == 0 ? 1 : c->freq_density == 1 ? 2 : 0; /* u5_jobc masked(): par 1 skips odd, 2 even */
  return U5R_WHY_OK;
}

static int hits(const u5_rect_t *r, int s0, int ns, int crb0, int nrb)
{
  const uint32_t sm = ((1u << ns) - 1) << s0;
  if (!(r->sym & sm))
    return 0;
  const int a = r->rb0 > crb0 ? r->rb0 : crb0, b = r->rb1 < crb0 + nrb - 1 ? r->rb1 : crb0 + nrb - 1;
  for (int rb = a; rb <= b; rb++)
    if (!((r->par == 1 && (rb & 1)) || (r->par == 2 && !(rb & 1))))
      return 1;
  return 0;
}

static void add(u5r_out_t *o, const u5_rect_t *r, int kind, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, int prune)
{
  if (prune && !hits(r, p->start_symbol, p->number_symbols, p->BWPStart + p->start_rb, p->number_rbs)) {
    o->n_pruned++;
    return;
  }
  for (int i = 0; i < o->n; i++)
    if (!memcmp(&o->r[i], r, sizeof *r)) {
      o->n_dup++;
      return;
    }
  if (o->n >= 16) { /* more than the descriptor could ever take: reject, never truncate */
    o->rej = U5R_REJ;
    o->n++;
    return;
  }
  o->r[o->n] = *r;
  o->kind[o->n] = (uint8_t)kind;
  o->n++;
}

int u5r_rects(const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, int rnti_type, int si_ind, const u5r_ssb_t *ssb,
              int frame, int slot, int prune, u5r_out_t *o)
{
  memset(o, 0, sizeof *o);
  o->ssb_in_slot = 0;
  u5r_why_last = 0;
  int first_why = 0;
  const fapi_nr_dl_config_csirs_pdu_rel15_t *first_c = NULL;
  if (p->numCsiRsForRateMatching > NFAPI_MAX_NUM_CSI_RATEMATCH)
    return U5R_BAD_INPUT;
  /* CSI-RS: NZP / TRS first, then ZP (u5_job.py order = the shim's resource order) */
  for (int pass = 0; pass < 2; pass++)
    for (int i = 0; i < p->numCsiRsForRateMatching; i++) {
      const fapi_nr_dl_config_csirs_pdu_rel15_t *c = &p->csiRsForRateMatching[i];
      if ((c->csi_type == 2) != (pass == 1))
        continue;
      u5_rect_t r;
      const int why = u5r_csi_rect_why(c, &r);
      if (why != U5R_WHY_OK) {
        o->rej = U5R_REJ;
        if (!first_why) {
          first_why = why;
          first_c = c;
        }
        continue;
      }
      o->n_csi++;
      const int n0 = o->n, np0 = o->n_pruned;
      add(o, &r, c->csi_type == 2 ? 2 : 1, p, prune);
      first_ok(c, p, o->n > n0 ? "kept" : o->n_pruned > np0 ? "pruned (masks no RE of the PDSCH)" : "duplicate", frame, slot);
    }
  /* SSB: TS 38.214 5.1.4 by RNTI type (u5_job.py ssb_rm_rule) */
  int rule;
  switch (rnti_type) {
    case TYPE_SI_RNTI_:
      if (si_ind != 0 && si_ind != 1)
        return U5R_BAD_INPUT;
      rule = si_ind == 1;
      break;
    case TYPE_RA_RNTI_: case TYPE_MSGB_RNTI_: case TYPE_P_RNTI_: case TYPE_TC_RNTI_:
    case TYPE_C_RNTI_: case TYPE_MCS_C_RNTI_: case TYPE_CS_RNTI_:
      rule = 1;
      break;
    default:
      return U5R_BAD_INPUT; /* not a PDSCH RNTI */
  }
  if (ssb && ssb->valid) {
    for (int i = 0; i < ssb->lmax; i++) {
      const int l = u5r_ssb_sym_in_slot(ssb, i, frame, slot);
      if (l < 0)
        continue;
      o->ssb_in_slot = 1;
      if (!rule)
        continue;
      if (l + 4 > 14)
        return U5R_BAD_INPUT;
      u5_rect_t r;
      memset(&r, 0, sizeof r);
      r.sym = (uint16_t)(0xFu << l);
      r.rb0 = (uint16_t)(ssb->start_sc / 12);
      r.rb1 = (uint16_t)((ssb->start_sc + 239) / 12);
      r.pat = 0xFFF;
      r.par = 0;
      o->n_ssb++;
      add(o, &r, 3, p, prune);
    }
  } else if (rule) {
    return U5R_BAD_INPUT; /* the rule needs the SSB positions and the host has none */
  }
  if (o->n > U5_JOBC_NMASK) {
    o->rej = U5R_REJ;
    if (!first_why)
      first_why = U5R_WHY_MANY;
  }
  if (first_why) { /* once per refused PDSCH, its first reason */
    u5r_why_last = first_why;
    why_count(first_why, first_c, frame, slot, o->n);
  }
  return o->rej;
}

