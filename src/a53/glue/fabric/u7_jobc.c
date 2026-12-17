/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u7_jobc.c: Uplink job compiler: OAI's uplink PDUs (PUSCH, PUCCH, PRACH, SRS) -> one fabric job per slot.
 */
/* uplink job compiler (interface, scope and sources in u7_jobc.h). */
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include "u7_jobc.h"
#include "PHY/defs_nr_common.h"
#include "PHY/nr_phy_common/inc/nr_phy_common_srs.h"
#include "PHY/NR_REFSIG/ul_ref_seq_nr.h"
#include "common/utils/nr/nr_common.h"

/* OAI functions used (prototypes as in OAI's sources; linked from libPHY_NR_COMMON.a / libnr_common.a) */
uint32_t nr_get_G(uint16_t nb_rb, uint16_t nb_symb_sch, uint8_t nb_re_dmrs, uint16_t length_dmrs, uint32_t unav_res,
                  uint8_t Qm, uint8_t Nl);

const char *u7c_rej_name(int c)
{
  static const char *n[] = {"ok", "field", "uci_on_pusch", "transform_precoding", "ptrs", "layers_or_port", "dmrs_type2",
                            "hopping", "alloc", "no_tb", "pucch_format", "f2_bits", "prach_long", "prach_restricted",
                            "srs_ports", "srs_oai", "limit", "buffer"};
  return (c >= 0 && c < (int)(sizeof n / sizeof n[0])) ? n[c] : "?";
}

int u7c_init(u7c_ctx_t *c, const u7c_cell_t *cell, int gen_ul_refsig)
{
  memset(c, 0, sizeof *c);
  c->cell = *cell;
  c->srs_scratch = calloc((size_t)14 * cell->fft, 2 * sizeof(int16_t));
  if (!c->srs_scratch)
    return -1;
  if (gen_ul_refsig)
    generate_ul_reference_signal_sequences(SHRT_MAX); /* as nr_srssim / gen_srs_table; nr-uesoftmodem did it at init */
  return 0;
}

void u7c_free(u7c_ctx_t *c)
{
  free(c->srs_scratch);
  c->srs_scratch = NULL;
}

void u7c_desc(u9w_buf_t *b, int type, const uint64_t *payload, int n)
{
  u9w_push(b, (uint64_t)type | ((uint64_t)n << 8), 0);
  for (int i = 0; i < n; i++)
    u9w_push(b, payload[i], i == n - 1);
}

void u7c_hdr(u9w_buf_t *b, const u7c_slot_t *s, int n_desc, int n_rb, int prach)
{
  /* ue_u7_ul.h 0x40: p0 frame [9:0], slot [14:10], n_desc [18:15], N_RB_UL [27:19], burst start [28], burst end [29],
   * TA-target [30], PRACH slot [31], N_TA_offset [47:32], seq [63:48]; p1 TA [31:0] */
  uint64_t p[2];
  p[0] = (uint64_t)s->frame | u9_f(s->slot, 10) | u9_f(n_desc, 15) | u9_f(n_rb, 19) | u9_f(s->burst_start & 1, 28)
         | u9_f(s->burst_end & 1, 29) | u9_f(s->ta_target & 1, 30) | u9_f(prach & 1, 31) | u9_f(s->n_ta_offset, 32)
         | u9_f(s->seq, 48);
  p[1] = (uint32_t)s->ta;
  u7c_desc(b, U7C_HDR, p, 2);
}

void u7c_burst_tdd(u7c_slot_t *s, int prev_dl, int cur_dl, int next_dl) /* (u7_jobc.h) */
{
  s->burst_start = !cur_dl && prev_dl;
  s->burst_end = !cur_dl && next_dl;
}

/* ---------------------------------------------------------------------------------------------------- PUSCH */
int u7c_pusch(const u7c_ctx_t *c, const nfapi_nr_ue_pusch_pdu_t *p, const uint8_t *tb, const u7c_opt_t *o, int slot,
              int frame, uint64_t cw[2], uint64_t map[4], uint32_t *G_out)
{
  (void)tb;
  int rej = U7C_OK;
  /* scope; OAI's own conditions: UCI nr_ulsch_ue.c:905, PT-RS :855, transform precoding :334 */
  if (p->pusch_uci.harq_ack_bit_length != 0 || p->pusch_uci.csi_payload.p1_bits != 0)
    rej = U7C_REJ_UCI;
  else if (p->transform_precoding != 1) /* transformPrecoder_disabled = 1 (impl_defs_nr.h:92) */
    rej = U7C_REJ_TP;
  else if (p->pdu_bit_map & 0x4) /* PUSCH_PDU_BITMAP_PUSCH_PTRS (nfapi_nr_interface_scf.h:1388) */
    rej = U7C_REJ_PTRS;
  else if (p->nrOfLayers != 1 || p->dmrs_ports != 1)
    rej = U7C_REJ_LAYERS;
  else if (p->dmrs_config_type != 0) /* pusch_dmrs_type1 = 0 (nr_common.h:141) */
    rej = U7C_REJ_DMRS;
  else if (p->frequency_hopping)
    rej = U7C_REJ_HOP;
  else if (p->vrb_to_prb_mapping)
    rej = U7C_REJ_ALLOC; /* resource_alloc is not looked at: OAI's UE PHY uses rb_start / rb_size only */
  else if (!tb || p->pusch_data.tb_size == 0)
    rej = U7C_REJ_NOTB;

  /* G exactly as nr_ue_ulsch_procedures (nr_ulsch_ue.c:832-865): DMRS REs per RB 6 x CDM groups (type 1), DMRS symbols
   * counted in the allocation, unav_res 0 without PT-RS */
  int ndmrs = 0;
  for (int l = p->start_symbol_index; l < p->start_symbol_index + p->nr_of_symbols; l++)
    ndmrs += (p->ul_dmrs_symb_pos >> l) & 1;
  const int cdm = p->num_dmrs_cdm_grps_no_data, qm = p->qam_mod_order;
  const uint32_t G = nr_get_G(p->rb_size, p->nr_of_symbols, 6 * cdm, ndmrs, 0, qm, p->nrOfLayers ? p->nrOfLayers : 1);
  if (G_out)
    *G_out = G;
  const int bwp0 = p->bwp_start, bwpn = c->cell.n_rb_ul - p->bwp_start; /* as u7_job.py: carrier N_RB_UL - BWP start */
  const uint32_t tbs = p->pusch_data.tb_size;                            /* bytes */
  /* field ranges (ue_u7_ul.h, ue_pusch_map.h); fabric rules mirrored from u7_harness.py UlJobModel._check */
  if (rej == U7C_OK
      && !(u9_fit(tbs, 19, 0) && (p->ldpcBaseGraph == 1 || p->ldpcBaseGraph == 2) && p->pusch_data.rv_index < 4
           && (qm == 2 || qm == 4 || qm == 6 || qm == 8) && u9_fit(G, 23, 0) && G != 0 && u9_fit(p->tbslbrm, 23, 0)
           && u9_fit(bwp0, 8, 0) && bwpn > 0 && u9_fit(bwpn, 8, 0) && u9_fit(p->rb_start, 8, 0) && p->rb_size != 0
           && u9_fit(p->rb_size, 8, 0) && p->rb_start + p->rb_size <= bwpn && bwp0 + bwpn <= 273 && p->nr_of_symbols != 0
           && p->start_symbol_index + p->nr_of_symbols <= 14 && (cdm == 1 || cdm == 2) && p->scid < 2
           && ((G + 63) >> 6) <= 4096 && u9_fit(slot, 4, 0) && u9_fit(frame, 9, 0)))
    rej = U7C_REJ_FIELD;
  /* PUSCH_CW payload = dlsch_front words 1, 2 (job type 5): TBSize B [19:0], BG [20] (1 = BG2),
   * rv [22:21], Qm [26:23], Nl-1 [28:27], pdu index [47:32], f offset [63:48] = 0; G [23:0], Tbslbrm [47:24], last [48] */
  cw[0] = (uint64_t)tbs | u9_f(p->ldpcBaseGraph == 2, 20) | u9_f(p->pusch_data.rv_index & 3, 21) | u9_f(qm & 15, 23)
          | u9_f(0, 27) | u9_f(o->pdu_index, 32);
  cw[1] = (uint64_t)G | u9_f(p->tbslbrm, 24) | u9_f(1, 48);
  /* PUSCH_MAP payload = ue_pusch_map words 1..3 (job type 6) + gain: RNTI, data scrambling id, DMRS
   * scrambling id, pdu index; BWP start, BWP size, RB start, n_RB, S, L, DMRS bitmap, CDM groups, port 0; G, f offset
   * 0, SCID, refPoint 0 (DMRS from CRB 0, nr_ulsch_ue.c:320), Qm / 2, 1 layer (0), 1 logical port */
  map[0] = (uint64_t)p->rnti | u9_f(p->data_scrambling_id, 16) | u9_f(p->ul_dmrs_scrambling_id, 32) | u9_f(o->pdu_index, 48);
  map[1] = (uint64_t)bwp0 | u9_f(bwpn & 0x1FF, 9) | u9_f(p->rb_start, 18) | u9_f(p->rb_size, 27)
           | u9_f(p->start_symbol_index & 15, 36) | u9_f(p->nr_of_symbols & 15, 40) | u9_f(p->ul_dmrs_symb_pos & 0x3FFF, 44)
           | u9_f(cdm & 3, 58) | u9_f(0, 60);
  map[2] = (uint64_t)G | u9_f(0, 24) | u9_f(p->scid & 1, 40) | u9_f(0, 41) | u9_f((qm / 2) & 7, 42) | u9_f(0, 45) | u9_f(1, 47);
  map[3] = o->gain;
  return rej;
}

/* ---------------------------------------------------------------------------------------------------- PUCCH */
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

/* ---------------------------------------------------------------------------------------------------- PRACH */
int u7c_prach(const u7c_ctx_t *c, const fapi_nr_ul_config_prach_pdu *p, const u7c_opt_t *o, int slot, uint64_t w[3],
              int *dftlen_out)
{
  const u7c_cell_t *cl = &c->cell;
  int rej = U7C_OK;
  /* generate_nr_prach, nr_prach.c:33-46 */
  const int fd = p->num_ra;
  if (cl->prach_sequence_length != 1 || p->prach_format < 4 || p->prach_format > 10)
    return U7C_REJ_PRACH_LONG; /* long formats (839): another NFFT, refused (ue_u7 PRACH, part 3) */
  if (p->restricted_set != 0)
    return U7C_REJ_PRACH_RS;
  if (fd < 0 || fd >= cl->n_fd)
    return U7C_REJ_FIELD;
  const int N_ZC = 139, NCS = p->num_cs, pi = p->ra_PreambleIndex, mu = cl->prach_mu;
  const int n_ra_prb = cl->k1[fd]; /* nrUE_config.prach_config.num_prach_fd_occasions_list[fd].k1 (nr_prach.c:40) */
  /* unrestricted set: nr_prach.c:85-90 */
  const int off = NCS == 0 ? pi : pi / (N_ZC / NCS);
  const int shift = NCS == 0 ? 0 : (pi % (N_ZC / NCS)) * NCS;
  /* start bin: nr_prach.c:44, :177-184 (K and k_bar from OAI's functions) */
  int k = 12 * n_ra_prb - 6 * cl->n_rb_ul;
  const unsigned K = get_prach_K(cl->prach_sequence_length, p->prach_format, cl->mu, mu);
  const int kbar = get_PRACH_k_bar(mu, cl->mu);
  if (k < 0)
    k += cl->fft;
  k = k * (int)K + kbar;
  /* prach_start: nr_prach.c:57-70 */
  const int S = p->prach_start_symbol;
  int prach_start;
  if (S == 0)
    prach_start = 0;
  else if (cl->slots_per_subframe == 1)
    prach_start = S <= 7 ? (cl->fft + cl->nb_prefix_samples) * (S - 1) + (cl->fft + cl->nb_prefix_samples0)
                         : (cl->fft + cl->nb_prefix_samples) * (S - 2) + (cl->fft + cl->nb_prefix_samples0) * 2;
  else
    prach_start = (slot % (cl->slots_per_subframe / 2) == 0)
                      ? (cl->fft + cl->nb_prefix_samples) * (S - 1) + (cl->fft + cl->nb_prefix_samples0)
                      : (cl->fft + cl->nb_prefix_samples) * S;
  /* Ncp / dftlen at 30.72 MS/s, + 16 on a 0.5 ms boundary, scaled to the sample rate: nr_prach.c:194-275 */
  static const int ncp_tab[7] = {288, 576, 864, 216, 936, 1240, 2048};
  int Ncp = ncp_tab[p->prach_format - 4] >> mu, dftlen = 2048 >> mu;
  if (cl->mu == 0) {
    if (S == 0 || S == 7)
      Ncp += 16;
  } else if (slot % (cl->slots_per_subframe / 2) == 0 && S == 0)
    Ncp += 16;
  switch (cl->samples_per_subframe) {
    case 7680: Ncp >>= 2; dftlen >>= 2; break;
    case 15360: Ncp >>= 1; dftlen >>= 1; break;
    case 23040: Ncp = (Ncp * 3) / 4; dftlen = (dftlen * 3) / 4; break;
    case 30720: break;
    case 46080: Ncp = (Ncp * 3) / 2; dftlen = (dftlen * 3) / 2; break;
    case 61440: Ncp <<= 1; dftlen <<= 1; break;
    case 92160: Ncp *= 3; dftlen *= 3; break;
    case 122880: Ncp <<= 2; dftlen <<= 2; break;
    case 184320: Ncp *= 6; dftlen *= 6; break;
    case 245760: Ncp <<= 3; dftlen <<= 3; break;
    default: return U7C_REJ_FIELD;
  }
  static const int copies[11] = {1, 2, 4, 4, 2, 4, 6, 2, 12, 1, 4}; /* nr_prach.c:335 */
  if (dftlen_out)
    *dftlen_out = dftlen;
  const int dcode = dftlen == 4096 ? 0 : dftlen == 2048 ? 1 : dftlen == 1024 ? 2 : -1;
  if (dcode < 0)
    return U7C_REJ_PRACH_LONG; /* the shared xfft_tx needs dftlen = an OFDM NFFT the fabric runs (part 3) */
  if (!(u9_fit(off, 5, 0) && shift < N_ZC && u9_fit(k, 11, 0) && k < dftlen && u9_fit(Ncp, 15, 0) && u9_fit(prach_start, 15, 0)))
    rej = U7C_REJ_FIELD;
  /* ue_u7.h 0x44: w0 root slot [5:0], shift [15:8], k [27:16], dftlen code [29:28]; w1 Ncp [15:0], copies [19:16],
   * prach_start [35:20]; w2 gain [15:0] */
  w[0] = (uint64_t)(off & 63) | u9_f(shift & 255, 8) | u9_f(k & 0xFFF, 16) | u9_f(dcode, 28);
  w[1] = (uint64_t)(Ncp & 0xFFFF) | u9_f(copies[p->prach_format] & 15, 16) | u9_f(prach_start & 0xFFFF, 20);
  w[2] = o->gain;
  return rej;
}

/* ---------------------------------------------------------------------------------------------------- SRS */
/* run OAI's generate_srs_nr on the scratch grid with the PDU as OAI's UE configures it (configure_srs_info,
 * phy_procedures_nr_ue.c:246-262 / :268-284 working; the same mapping as gen_srs_table.c), cache the result */
static int srs_run(u7c_ctx_t *c, const fapi_nr_ul_config_srs_pdu *p, int amp)
{
  const u7c_cell_t *cl = &c->cell;
  if (p->num_ant_ports != 0)
    return U7C_REJ_SRS_PORTS;
  if (p->frequency_hopping < p->bandwidth_index || p->group_or_sequence_hopping != 0)
    return U7C_REJ_HOP; /* b_hop < B_SRS = frequency hopping (38.211 6.4.1.4.3), not supported */
  NR_DL_FRAME_PARMS fp;
  memset(&fp, 0, sizeof fp);
  fp.ofdm_symbol_size = cl->fft;
  fp.symbols_per_slot = 14;
  fp.slots_per_frame = 10 * cl->slots_per_subframe;
  fp.N_RB_UL = cl->n_rb_ul;
  fp.nb_antennas_tx = 1;
  nr_srs_info_t s;
  memset(&s, 0, sizeof s);
  s.B_SRS = p->bandwidth_index;
  s.C_SRS = p->config_index;
  s.b_hop = p->frequency_hopping;
  s.comb_size = p->comb_size;
  s.K_TC_overbar = p->comb_offset;
  s.n_SRS_cs = p->cyclic_shift;
  s.n_ID_SRS = p->sequence_id;
  s.n_shift = p->frequency_shift;
  s.n_RRC = p->frequency_position;
  s.groupOrSequenceHopping = p->group_or_sequence_hopping;
  s.l_offset = p->time_start_position;
  s.T_SRS = p->t_srs;
  s.T_offset = p->t_offset;
  s.R = 1 << p->num_repetitions;
  s.N_symb_SRS = 1 << p->num_symbols;
  s.n_srs_ports = 1 << p->num_ant_ports;
  s.resource_type = p->resource_type;
  const int l0 = p->time_start_position;
  if (l0 + s.N_symb_SRS > 14)
    return U7C_REJ_FIELD; /* generate_srs_nr would AssertFatal (nr_phy_common_srs.c:169) */
  memset(c->srs_scratch, 0, (size_t)14 * cl->fft * 2 * sizeof(int16_t));
  c16_t *tx[1] = {(c16_t *)c->srs_scratch};
  /* frame 0 / slot 8 as gen_srs_table: without hopping k_0 does not depend on them (compute_n_b, b_hop >= B_SRS) */
  if (!generate_srs_nr(&fp, tx, (uint16_t)(l0 * cl->fft), p->bwp_start, &s, amp, 0, 8, 1))
    return U7C_REJ_SRS_OAI;
  const int K_TC = 2 << p->comb_size;
  c->srs_first = p->bwp_start * 12 + s.k_0_p[0][0]; /* k_0_p is uint8 in OAI: n_shift > 21 wraps; copied as it is */
  c->srs_ktc = K_TC;
  c->srs_msc = get_m_srs(p->config_index, p->bandwidth_index) * 12 / K_TC;
  c->srs_l0 = l0;
  c->srs_nsym = 1 << p->num_symbols;
  return U7C_OK;
}

int u7c_srs(u7c_ctx_t *c, const fapi_nr_ul_config_srs_pdu *p, const u7c_opt_t *o, uint64_t w[2])
{
  if (!c->srs_key_valid || memcmp(c->srs_key, p, sizeof *p)) {
    c->srs_rej = srs_run(c, p, 512);
    memcpy(c->srs_key, p, sizeof *p);
    c->srs_key_valid = 1;
  }
  if (c->srs_rej)
    return c->srs_rej;
  int rej = U7C_OK;
  /* ue_u7.h 0x45: w0 first subcarrier [11:0], K_TC [15:12], M_sc [26:16], l0 [30:27], N_symb [33:31], table slot
   * [35:34]; w1 gain [15:0]. Fabric rule (u7_harness.py _check SRS): K_TC 2/4/8, M_sc 1..1632, N_symb 1/2/4,
   * l0 + N_symb <= 14, last k < FFT */
  const int lastk = c->srs_first + c->srs_ktc * (c->srs_msc - 1);
  if (!(u9_fit(c->srs_first, 11, 0) && c->srs_msc >= 1 && c->srs_msc <= 1632 && lastk < c->cell.fft && o->srs_table_slot < 4))
    rej = U7C_REJ_FIELD;
  w[0] = (uint64_t)(c->srs_first & 0xFFF) | u9_f(c->srs_ktc & 15, 12) | u9_f(c->srs_msc & 0x7FF, 16) | u9_f(c->srs_l0 & 15, 27)
         | u9_f(c->srs_nsym & 7, 31) | u9_f(o->srs_table_slot & 3, 34);
  w[1] = o->gain;
  return rej;
}

int u7c_srs_table(u7c_ctx_t *c, const fapi_nr_ul_config_srs_pdu *p, int amp, uint32_t *tab, int cap)
{
  c->srs_key_valid = 0; /* the run below uses its own amp */
  const int r = srs_run(c, p, amp);
  if (r)
    return -r;
  if (c->srs_msc > cap)
    return -U7C_REJ_BUF;
  const c16_t *g = (const c16_t *)c->srs_scratch;
  for (int k = 0; k < c->srs_msc; k++) {
    const c16_t v = g[c->srs_l0 * c->cell.fft + c->srs_first + c->srs_ktc * k];
    tab[k] = (uint16_t)v.r | ((uint32_t)(uint16_t)v.i << 16);
  }
  return c->srs_msc;
}

/* ---------------------------------------------------------------------------------------------------- slot */
int u7c_slot(u7c_ctx_t *c, const u7c_slot_t *s, const fapi_nr_ul_config_request_pdu_t *pdus, int n_pdus,
             const u7c_opt_t *opt, const uint8_t *tb, u9w_buf_t *out, int *rej)
{
  /* descriptors are staged first (the header carries their count) */
  enum { MAXD = 8 };
  uint64_t pay[MAXD][4];
  int typ[MAXD], len[MAXD], nd = 0, prach_slot = 0, npusch = 0, npucch = 0, nprach = 0, nsrs = 0;
  int cw_i = -1;
  for (int i = 0; i < n_pdus && pdus[i].pdu_type != FAPI_NR_END; i++)
    if (pdus[i].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PRACH)
      prach_slot = 1;
  /* pass 1: PRACH (first descriptor, ue_ul_job rule di == 0); pass 2: PUSCH, SRS, PUCCH in OAI's PDU order */
  for (int pass = 0; pass < 2; pass++)
    for (int i = 0; i < n_pdus && pdus[i].pdu_type != FAPI_NR_END; i++) {
      const fapi_nr_ul_config_request_pdu_t *q = &pdus[i];
      const int t = q->pdu_type;
      if ((pass == 0) != (t == FAPI_NR_UL_CONFIG_TYPE_PRACH))
        continue;
      int r = U7C_OK, fr = 0;
      if (prach_slot && t != FAPI_NR_UL_CONFIG_TYPE_PRACH) {
        c->n_dropped_prach_slot++; /* not sent */
        if (rej)
          rej[i] = -1;
        continue;
      }
      if (nd >= MAXD)
        r = U7C_REJ_LIMIT;
      else if (t == FAPI_NR_UL_CONFIG_TYPE_PUSCH) {
        if (npusch)
          r = U7C_REJ_LIMIT;
        else {
          uint64_t cw[2], map[4];
          r = u7c_pusch(c, &q->pusch_config_pdu, tb, &opt[i], s->slot, s->frame, cw, map, NULL);
          if (!r) {
            npusch++;
            cw_i = nd;
            typ[nd] = U7C_CW; len[nd] = 2; pay[nd][0] = cw[0]; pay[nd][1] = cw[1]; nd++;
            typ[nd] = U7C_MAP; len[nd] = 4; memcpy(pay[nd], map, sizeof map); nd++;
          }
        }
      } else if (t == FAPI_NR_UL_CONFIG_TYPE_PUCCH) {
        uint64_t w[3];
        r = npucch >= 2 ? U7C_REJ_LIMIT : u7c_pucch(c, &q->pucch_config_pdu, &opt[i], s->slot, w, &fr);
        if (!r && fr)
          r = U7C_REJ_FIELD;
        if (!r) {
          npucch++;
          typ[nd] = U7C_PUCCH; len[nd] = 3; memcpy(pay[nd], w, sizeof w); nd++;
        }
      } else if (t == FAPI_NR_UL_CONFIG_TYPE_PRACH) {
        uint64_t w[3];
        r = nprach ? U7C_REJ_LIMIT : u7c_prach(c, &q->prach_config_pdu, &opt[i], s->slot, w, NULL);
        if (!r) {
          nprach++;
          typ[nd] = U7C_PRACH; len[nd] = 3; memcpy(pay[nd], w, sizeof w); nd++;
        }
      } else if (t == FAPI_NR_UL_CONFIG_TYPE_SRS) {
        uint64_t w[2];
        r = nsrs ? U7C_REJ_LIMIT : u7c_srs(c, &q->srs_config_pdu, &opt[i], w);
        if (!r) {
          nsrs++;
          typ[nd] = U7C_SRS; len[nd] = 2; memcpy(pay[nd], w, sizeof w); nd++;
        }
      } else
        continue; /* FAPI_NR_UL_CONFIG_TYPE_DONE */
      if (rej)
        rej[i] = r;
      if (r)
        c->n_rej[r & 31]++;
    }
  /* PUSCH_CW carries the TB inline: emit header, then descriptors (CW with its TB words) */
  const int start = out->n;
  u7c_hdr(out, s, nd, c->cell.n_rb_ul, prach_slot);
  for (int d = 0; d < nd; d++) {
    if (d == cw_i) {
      const nfapi_nr_ue_pusch_pdu_t *p = NULL;
      for (int i = 0; i < n_pdus && pdus[i].pdu_type != FAPI_NR_END; i++)
        if (pdus[i].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH)
          p = &pdus[i].pusch_config_pdu;
      const uint32_t tbs = p->pusch_data.tb_size, nw = (tbs + 7) / 8;
      u9w_push(out, (uint64_t)U7C_CW | ((uint64_t)(2 + nw) << 8), 0);
      u9w_push(out, pay[d][0], 0);
      u9w_push(out, pay[d][1], nw == 0);
      for (uint32_t k = 0; k < nw; k++) { /* TB in 8-byte words, little-endian, zero padded (u7_job.py tbp.view("<u8")) */
        uint64_t v = 0;
        for (int b = 0; b < 8; b++)
          if (8 * k + b < tbs)
            v |= (uint64_t)tb[8 * k + b] << (8 * b);
        u9w_push(out, v, k == nw - 1);
      }
    } else
      u7c_desc(out, typ[d], pay[d], len[d]);
  }
  c->n_slots++;
  c->n_desc += nd;
  if (out->overflow) {
    out->n = start;
    return -U7C_REJ_BUF;
  }
  return nd;
}

/* the PRACH / SRS BRAM tables and their loader. */
#include <math.h>
#include <stdio.h>
#include "PHY/NR_TRANSPORT/nr_transport_common_proto.h" /* compute_nr_prach_seq (nr_prach_common.c:59) */

int u7c_prach_xu_table(int prach_sequence_length, int num_sequences, int root_seq_idx, uint32_t *w, int cap_words)
{
  if (prach_sequence_length != 1)
    return -U7C_REJ_PRACH_LONG; /* 839: not a table ue_prach reads */
  if (num_sequences < 1 || num_sequences > U7C_XU_ROWS || root_seq_idx < 0 || root_seq_idx > 137 || !w || cap_words < 0)
    return -U7C_REJ_FIELD;
  /* OAI's own call, into a private X_u (generate_nr_prach writes ue->X_u, [64][839]) */
  c16_t(*xu)[839] = calloc(U7C_XU_ROWS, sizeof *xu);
  if (!xu)
    return -U7C_REJ_BUF;
  compute_nr_prach_seq(1, (uint8_t)num_sequences, (uint8_t)root_seq_idx, xu);
  int rows = cap_words / U7C_NZC;
  if (rows > num_sequences)
    rows = num_sequences;
  for (int r = 0; r < rows; r++)
    for (int n = 0; n < U7C_NZC; n++)
      w[r * U7C_NZC + n] = (uint16_t)xu[r][n].r | ((uint32_t)(uint16_t)xu[r][n].i << 16);
  free(xu);
  return rows;
}

void u7c_prach_ru_table(uint32_t ru[U7C_NZC])
{
  for (int o = 0; o < U7C_NZC; o++) { /* nr_prach.c:313-314, N_ZC 139 */
    const double w = 2 * M_PI * (double)o / U7C_NZC;
    const int16_t r = (int16_t)(floor(32767.0 * cos(w))), i = (int16_t)(floor(32767.0 * sin(w)));
    ru[o] = (uint16_t)r | ((uint32_t)(uint16_t)i << 16);
  }
}

int u7c_prach_row(const fapi_nr_ul_config_prach_pdu *p)
{
  if (p->restricted_set != 0 || p->prach_format < 4 || p->prach_format > 10)
    return -1;
  const int NCS = p->num_cs, pi = p->ra_PreambleIndex;
  if (NCS < 0 || NCS > U7C_NZC || pi < 0 || pi > 63)
    return -1;
  const int off = NCS == 0 ? pi : pi / (U7C_NZC / NCS); /* nr_prach.c:87 */
  return off < U7C_XU_ROWS ? off : -1;
}

const char *u7c_ld_name(int c)
{
  switch (c) {
    case U7C_LD_OK: return "ok";
    case U7C_LD_BOUNDS: return "outside_segment";
    case U7C_LD_MEMW: return "memw_refused";
    case U7C_LD_MEMR: return "memr_refused";
    case U7C_LD_DIFF: return "readback_differs";
    case U7C_LD_ARG: return "bad_argument";
  }
  return "?";
}

static int hexval(int c)
{
  return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

int u7c_mem_load(u7c_ctl_fn ctl, void *ctx, const char *seg, int first, const uint32_t *w, int n, int seg_words, int chunk,
                 u7c_load_st_t *st)
{
  u7c_load_st_t dummy;
  if (!st)
    st = &dummy;
  memset(st, 0, sizeof *st);
  st->bad_word = -1;
  if (!ctl || !seg || !*seg || strlen(seg) > 40 || !w || n <= 0 || chunk <= 0 || chunk > U7C_LD_MAXCHUNK)
    return U7C_LD_ARG;
  if (first < 0 || seg_words <= 0 || first + n > seg_words)
    return U7C_LD_BOUNDS; /* nothing sent */
  /* a line: "MEMW seg=<seg> first=<word> hex=<8 hex digits per word, LE bytes>" (ue_radiod.py MEMW) */
  char *line = malloc(64 + 8 * U7C_LD_MAXCHUNK + 8), *rep = malloc(128 + 8 * U7C_LD_MAXCHUNK + 64);
  const int rsz = 128 + 8 * U7C_LD_MAXCHUNK + 64;
  if (!line || !rep) {
    free(line);
    free(rep);
    return U7C_LD_ARG;
  }
  int rc = U7C_LD_OK;
  for (int o = 0; o < n && rc == U7C_LD_OK; o += chunk) {
    const int k = n - o < chunk ? n - o : chunk;
    int p = sprintf(line, "MEMW seg=%s first=%d hex=", seg, first + o);
    for (int i = 0; i < k; i++) {
      const uint32_t v = w[o + i];
      p += sprintf(line + p, "%02x%02x%02x%02x", v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, v >> 24);
    }
    st->memw_lines++;
    if (ctl(ctx, line, rep, rsz)) {
      snprintf(st->reply, sizeof st->reply, "%s", rep);
      rc = U7C_LD_MEMW;
    }
  }
  for (int o = 0; o < n && rc == U7C_LD_OK; o += U7C_LD_MAXCHUNK) {
    const int k = n - o < U7C_LD_MAXCHUNK ? n - o : U7C_LD_MAXCHUNK;
    sprintf(line, "MEMR seg=%s first=%d n=%d", seg, first + o, k);
    st->memr_lines++;
    if (ctl(ctx, line, rep, rsz)) {
      snprintf(st->reply, sizeof st->reply, "%s", rep);
      rc = U7C_LD_MEMR;
      break;
    }
    /* "OK MEMR seg=.. first=.. n=.. hex=<...>" */
    const char *h = strstr(rep, " hex=");
    if (!h || (int)strlen(h + 5) < 8 * k) {
      snprintf(st->reply, sizeof st->reply, "%s", rep);
      rc = U7C_LD_MEMR;
      break;
    }
    h += 5;
    for (int i = 0; i < k; i++) {
      uint32_t v = 0;
      for (int b = 0; b < 4; b++) {
        const int a = hexval(h[8 * i + 2 * b]), c = hexval(h[8 * i + 2 * b + 1]);
        if (a < 0 || c < 0) {
          rc = U7C_LD_MEMR;
          break;
        }
        v |= (uint32_t)(a << 4 | c) << (8 * b);
      }
      if (rc)
        break;
      st->words++;
      if (v != w[o + i]) {
        st->bad_word = o + i;
        st->got = v;
        st->want = w[o + i];
        rc = U7C_LD_DIFF;
        break;
      }
    }
  }
  free(line);
  free(rep);
  return rc;
}
