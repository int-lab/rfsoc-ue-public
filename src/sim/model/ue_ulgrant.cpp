// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ue_ulgrant.cpp: Reference model of ue_ulgrant: DCI parser, grant rules, MAC PDU packer (plain C).
// The benches (tb/tb_fpusch.cpp) compare this model with OAI's own code.
#include <string.h>
#include "ue_ulgrant.h"
#include "oai_tables.h"
#include "fp_arith.h" // the arithmetic the HLS top shares (moved verbatim)
#include "ue_fpusch_g16.h" // default unchanged

static const fp_rfdef_t RF[RF_N] = {FP_REC_FIELDS};

// ------------------------------------------------------------------------------------------------ arithmetic
uint32_t fp_get(uint64_t pl, fp_fld_t f)
{
  if (!f.w)
    return 0;
  return (uint32_t)((pl >> f.off) & ((1ull << f.w) - 1));
}

uint16_t fp_abs(uint16_t frame, uint8_t slot)
{
  return (uint16_t)(((uint32_t)(frame & 1023) * 20 + slot) % FP_NSLOT);
}
static uint32_t fp_dist(uint16_t a, uint16_t b) // slots from a to b, mod 20480 ("past" if >= 10240)
{
  return ((uint32_t)b + FP_NSLOT - a) % FP_NSLOT;
}

// OAI's NRRIV2BW / NRRIV2PRBOFFSET (common/utils/nr/nr_common.c:410-423) and the validity test of
// nr_ue_process_dci_freq_dom_resource_assignment (proc :~1290, rb_size < 1 || rb_size > N - rb_start)
int fp_riv(uint32_t riv, uint32_t N, uint16_t *start, uint16_t *size)
{
  return fpa_riv(riv, N, start, size);
}

// nr_compute_tbs (NR_MAC_COMMON/nr_compute_tbs_common.c:24-86), Nl 1, no overhead, no scaling; bytes (>> 3 as
// nr_config_pusch_pdu, sched :776)
uint32_t fp_tbs_bytes(uint32_t qm, uint32_t R, uint32_t nprb, uint32_t L, uint32_t n_dmrs_re)
{
  return fpa_tbs_bytes(qm, R, nprb, L, n_dmrs_re);
}

// nr_get_G (NR_TRANSPORT/nr_tbs_tools.c:16) as u7_jobc / nr_ulsch_ue: DMRS REs per RB 6 x CDM groups, Nl 1, no PT-RS
uint32_t fp_G(uint32_t nprb, uint32_t L, uint32_t cdm, uint32_t ndmrs, uint32_t qm)
{
  return fpa_G(nprb, L, cdm, ndmrs, qm);
}

// get_BG (NR_MAC_COMMON/nr_mac_common.c:3750): float R / 10240 <= 0.6667 <=> R <= 6827, <= 0.25 <=> R <= 2560
uint8_t fp_bg(uint32_t tbs_bytes, uint32_t R)
{
  return fpa_bg(tbs_bytes, R);
}

// nr_segmentation's C (PHY/CODING/nr_segmentation.c get_C) with B = A + CRC (nr_ulsch_coding.c:34-41)
uint8_t fp_C(uint32_t tbs_bytes, uint8_t bg)
{
  return fpa_C(tbs_bytes, bg);
}

// nr_locate_BsrIndexByBufferSize (sched :1963-1999): OAI's own bisection over its tables
uint8_t fp_bsr_idx(uint32_t value, int is_long)
{
  if (value == 0)
    return 0;
  const int size = is_long ? 256 : 32;
  int jl = 0, ju = size - 1;
  for (int it = 0; it < 9 && ju - jl > 1; it++) {
    const int jm = (ju + jl) / 2;
    const uint32_t t = is_long ? OAI_LONG_BSR[jm] : OAI_SHORT_BSR[jm];
    if (value >= t)
      jl = jm;
    else
      ju = jm;
  }
  const uint32_t tl = is_long ? OAI_LONG_BSR[jl] : OAI_SHORT_BSR[jl];
  return (uint8_t)(value == tl ? jl : jl + 1);
}

// get_pusch_tx_power_ue (NR_MAC_UE/nr_ue_power_procedures.c:424-569) with delta_pusch = 0 (sched :809, OAI never
// accumulates TPC), deltaMCS off; nr_get_Pcmax's inner / outer rule (get_mpr :57-66); nr_ue_fill_phr (sched :1909-1945)
void fp_phr_bytes(int pc, int t, uint8_t *ph, uint8_t *pcmax_b);
void fp_power(const fp_cfg_t *cfg, uint32_t qm, uint32_t nprb, uint32_t start, int16_t *tx, int16_t *pcmax, uint8_t *ph,
              uint8_t *pcmax_b)
{
  const int N = cfg->n_rb_mpr;
  const int rb_low = (int)(nprb / 2) > 1 ? (int)(nprb / 2) : 1, rb_high = N - rb_low - (int)nprb;
  const int inner = (int)start >= rb_low && (int)start <= rb_high && (int)nprb <= (N / 2) + (N & 1);
  const int qi = (qm >> 1) - 1;
  const int pc = cfg->pcmax_tab[qi & 3][inner];
  const int M = cfg->m_rom[nprb < 276 ? nprb : 275];
  int S = cfg->p_o_pusch + M + cfg->a_pl + cfg->f_pc;
  if (cfg->a_nonint && S < 0)
    S += 1; // (int) of a negative non-integer sum truncates toward 0
  const int t = pc < S ? pc : S;
  *tx = (int16_t)t;
  *pcmax = (int16_t)pc;
  fp_phr_bytes(pc, t, ph, pcmax_b);
}

void fp_phr_bytes(int pc, int t, uint8_t *ph, uint8_t *pcmax_b)
{
  fpa_phr_bytes(pc, t, ph, pcmax_b);
}

// ------------------------------------------------------------------------------------------------ state
void fp_inv_all(fp_state_t *s)
{
  for (int p = 0; p < FP_NPID; p++)
    s->h[p].st_valid = 0, s->h[p].st_pending = 0;
}
static void fp_ndi_reset(fp_state_t *s)
{
  for (int p = 0; p < FP_NPID; p++)
    s->h[p].last_ndi = -1, s->h[p].m_tbs = 0, s->h[p].m_r = 0;
}
void fp_reset(fp_state_t *s)
{
  const uint32_t sz0 = s->q[0].size, sz1 = s->q[1].size; // ring sizes are daemon registers (no reset)
  const fp_tcfg_t tc = s->tc;                                // v0.4: so are the timing / framer registers
  const fp_pcfg_t pc = s->pc;                                // v0.5: and the packing policy
  memset(s, 0, sizeof *s);
  s->pc = pc;
  fp_ndi_reset(s);
  s->q[0].size = sz0;
  s->q[1].size = sz1;
  s->tc = tc;
}

static int ctx_of(const fp_dci_t *in)
{
  if (in->fmt == FP_NFAPI_01)
    return FP_CTX_01;
  if (in->ss_type == FP_SS_COMMON)
    return in->cset == FP_CSET_0 ? FP_CTX_00_CSS0 : FP_CTX_00_CSS;
  return FP_CTX_00_USS;
}

// v0.8: the arm holds only while table word 1023 still carries the gen it was taken with (a table load writes 0 there
// first; a new commit another gen): until then nothing is served or framed.
static int gen_ok(const fp_state_t *s)
{
  return !s->tc.gen_chk || s->arm_gen == s->tc.tab_gen;
}

static int armed_for(const fp_state_t *s, uint16_t t)
{
  if (!s->arm_v || !gen_ok(s) || fp_dist(s->s_arm, t) >= FP_NSLOT / 2)
    return 0;
  if (s->dis_v && fp_dist(s->s_dis, t) < FP_NSLOT / 2)
    return 0;
  return 1;
}

static void refuse(fp_dec_t *o, int r)
{
  if (o->reason == FR_OK)
    o->reason = (uint8_t)r;
}

// ------------------------------------------------------------------------------------------------ the decision
void fp_decide(const fp_cfg_t *cfg, fp_state_t *s, const fp_dci_t *in, uint16_t now_abs, fp_dec_t *o)
{
  memset(o, 0, sizeof *o);
  s->c.dci_seen++;
  // 1. select: our C-RNTI, a UL format (identifier 0; proc extract: format_indicator 0 = UL)
  if (in->rnti != cfg->crnti || (in->fmt != FP_NFAPI_00 && in->fmt != FP_NFAPI_01) || in->psize == 0 || in->psize > 64)
    return;
  if ((in->pl >> (in->psize - 1)) & 1)
    return; // a DL format
  o->ours = 1;
  s->c.dci_ours++;
  const int x = ctx_of(in);
  o->ctx = (uint8_t)x;
  const fp_ctx_t *c = &cfg->ctx[x];
  o->dl_abs = fp_abs(in->frame, in->slot);
  if (!c->valid) {
    refuse(o, FR_FMT);
    s->c.ref[FR_FMT]++;
    return;
  }
  if (in->psize != c->psize) {
    refuse(o, FR_SIZE);
    s->c.ref[FR_SIZE]++;
    return;
  }
  uint32_t v[FF_N];
  for (int f = 0; f < FF_N; f++)
    v[f] = fp_get(in->pl, c->f[f]);
  o->pid = (uint8_t)v[FF_HARQ];
  o->ndi = (uint8_t)v[FF_NDI];
  o->rv = (uint8_t)v[FF_RV];
  o->mcs = (uint8_t)v[FF_MCS];
  o->tda = (uint8_t)v[FF_TDRA];
  o->tpc = (uint8_t)v[FF_TPC];
  // 2. OAI's checks BEFORE its NDI update (OAI returns -1, last_ndi untouched): the TDA (proc :535 / :640
  //    get_ul_tda_info: index < list size, L != 0), the target slot must be UL (lockGet_ul_config, sched :52), the
  //    host copy's k2 < rx2tx skip (copy sched :2787), < 1 layer (sched :~470), the RIV (sched :649 -> proc RIV test)
  const fp_tda_t *t = &c->tda[v[FF_TDRA] & 15];
  if (v[FF_TDRA] >= c->n_tda || !t->valid) {
    refuse(o, FR_TDA);
  } else {
    o->ul_abs = (uint16_t)((o->dl_abs + t->k2) % FP_NSLOT);
    if (cfg->ul_slot_type[o->ul_abs % 20] == 0)
      refuse(o, FR_SLOT);
    else if (t->k2 < cfg->k2_skip && !armed_for(s, o->ul_abs))
      refuse(o, FR_OFF);
    else if (x == FP_CTX_01 && (cfg->prec_bad >> (v[FF_PREC] & 63) & 1))
      refuse(o, FR_LAYERS);
    else if (x == FP_CTX_01 && c->f[FF_ULSCH].w && !v[FF_ULSCH] && !v[FF_CSI])
      refuse(o, FR_ULSCH0); // proc :656: no UL-SCH and no CSI request -> "Invalid CSI K2", -1 before the NDI update
    else if (!fp_riv(v[FF_FDRA], c->n_riv, &o->rb_start, &o->n_prb))
      refuse(o, FR_RIV);
  }
  if (o->reason != FR_OK) {
    s->c.ref[o->reason]++;
    if (o->reason == FR_TDA || o->reason == FR_RIV)
      s->c.ref[FR_SANE]++; // a false DCI's signature (counted in both)
    return;
  }
  // 3. OAI's NDI rule (sched :677-685): new data iff NDI != last NDI (-1 after a reset); memset of the entry on new data
  fp_harq_t *h = &s->h[o->pid];
  o->ndi_upd = 1;
  o->newdata = h->last_ndi < 0 || (int)o->ndi != h->last_ndi;
  if (o->newdata) {
    h->m_tbs = 0, h->m_r = 0, h->m_unknown = 0;
    h->gen++;
    // the stored TB is valid only while it is the pid's latest new transmission. A new-data DCI ends that at once,
    // served or not (fp_commit writes the new TB if it is served). Done here, at the decision, so no later path (late,
    // DDR, a dropped job, a reset) can leave the old TB valid.
    h->st_valid = 0, h->st_pending = 0;
  }
  h->last_ndi = (int8_t)o->ndi;
  // 4. geometry, MCS row, TBS (sched :690-787)
  o->S = t->S;
  o->L = t->L;
  o->dmrs = t->dmrs;
  o->bwp_start = c->bwp_start;
  o->scid = x == FP_CTX_01 ? (uint8_t)(v[FF_DMRSID] & 1) : 0;
  o->cdm = x == FP_CTX_01 ? cfg->ap[v[FF_AP] & 15].cdm : t->cdm00;
  o->data_scr = c->data_scr_id;
  o->dmrs_scr = c->dmrs_scr_id[o->scid];
  o->qm = c->mcs[o->mcs].qm;
  const uint16_t rr = c->mcs[o->mcs].r;
  int ndm = 0;
  for (int l = 0; l < 14; l++)
    if (l >= o->S && l < o->S + o->L && (o->dmrs >> l & 1))
      ndm++;
  const uint32_t cdm_ok = o->cdm ? o->cdm : 2;
  const int apodd = x == FP_CTX_01 && !cfg->ap[v[FF_AP] & 15].mirror;
  if (apodd)
    o->odd |= 1; // named difference: OAI decodes this antenna-port value into an odd DMRS (not mirrored; refused below)
  if (rr > 0) {
    o->r = rr;
    o->tbs = fp_tbs_bytes(o->qm, rr, o->n_prb, o->L, 6 * cdm_ok * ndm);
    h->m_tbs = o->tbs, h->m_r = rr;
    h->m_unknown = (uint8_t)apodd;
  } else if (h->m_unknown) {
    o->odd |= 2;
    refuse(o, FR_MCS); // a reserved-MCS retransmission whose TBS the board cannot know
    s->c.ref[FR_MCS]++;
    return;
  } else {
    o->r = h->m_r;
    o->tbs = h->m_tbs; // a reserved MCS: TBS from the HARQ entry (sched :784-786)
  }
  if (o->tbs == 0) { // sched :823: "Invalid TBS = 0" -> -1 (after the NDI update)
    refuse(o, FR_MCS);
    s->c.ref[FR_MCS]++;
    return;
  }
  o->oai_pdu = 1;
  o->G = fp_G(o->n_prb, o->L, cdm_ok, ndm, o->qm);
  o->bg = fp_bg(o->tbs, o->r);
  o->C = fp_C(o->tbs, o->bg);
  fp_power(cfg, o->qm, o->n_prb, o->rb_start, &o->tx_power, &o->pcmax, &o->ph, &o->pcmax_b);
  // 5. The board's own refusals (OAI would build these; the gNB sees DTX)
  const uint32_t ulsch = (x == FP_CTX_01 && c->f[FF_ULSCH].w) ? v[FF_ULSCH] : 1; // 0_0: always UL-SCH
  if (!armed_for(s, o->ul_abs))
    refuse(o, FR_OFF);
  else if (in->pl & c->pad_mask)
    refuse(o, FR_SANE);
  else if (v[FF_CSI])
    refuse(o, FR_CSI);
  else if (!ulsch)
    refuse(o, FR_ULSCH0);
  else if (v[FF_SRS])
    refuse(o, FR_SRS);
  else if (v[FF_HOP])
    refuse(o, FR_HOP);
  else if (x == FP_CTX_01 && !cfg->ap[v[FF_AP] & 15].valid)
    refuse(o, FR_AP);
  else if (x == FP_CTX_01 && !(cfg->prec_l1 >> (v[FF_PREC] & 63) & 1))
    refuse(o, FR_LAYERS);
  else if (cfg->ul_slot_type[o->ul_abs % 20] == 1 && o->S < cfg->s_ul_first)
    refuse(o, FR_SLOT); // a full-slot TDA aimed at an S slot
  else if (o->tbs > cfg->tbs_max)
    refuse(o, FR_TBS);
  else if (((o->G + 63) >> 6) > 4096)
    refuse(o, FR_GMAX); // v0.7: G limit (ue_ul_job 1.x / u7_jobc), a board limit like tbs_max
  else if (!s->tat_valid || (s->tat_end != 0xFFFF && fp_dist(s->tat_end, o->ul_abs) < FP_NSLOT / 2))
    refuse(o, FR_TAT);
  else {
    const uint32_t dd = fp_dist(now_abs, o->ul_abs);
    // v0.4: also late when the lead to the PUSCH's first symbol is below d_dec (ticks; 0 = the v0.2 slot rule only)
    if (dd >= FP_NSLOT / 2 || dd == 0 || (dd <= 64 && fp_tleft(s, now_abs, s->now_tick, o->ul_abs, o->S) < (int32_t)s->tc.d_dec))
      refuse(o, FR_LATE);
    else
    if (dd > cfg->early_max)
      refuse(o, FR_EARLY);
    else if (s->taken_tag[o->ul_abs & 63] == o->ul_abs + 1)
      refuse(o, FR_DUP);
  }
  // 6. HARQ: new data, retransmission from the store, or a retransmission without a stored TB
  if (o->reason == FR_OK) {
    const int rbad = fp_rate_bad(o->tbs, o->G);
    if (o->newdata && rbad)
      refuse(o, FR_RATE);
    else if (o->newdata)
      o->serve = FS_NEW;
    else if (h->st_pending)
      refuse(o, FR_RETX_EARLY);
    else if (h->st_valid && h->st_epoch == s->epoch) {
      if (h->st_tbs != o->tbs)
        refuse(o, FR_RETX_TBS); // non-reserved: the DCI's TBS; reserved: OAI's entry
      else
        o->serve = FS_RETX;
    } else if (rr == 0)
      refuse(o, FR_MCS); // no stored TB and no TBS of our own
    else if (rbad)
      refuse(o, FR_RATE);
    else
      o->serve = FS_RETX_NO_TB;
  }
  if (o->reason != FR_OK) {
    o->serve = FS_NONE;
    s->c.ref[o->reason]++;
    if (o->reason == FR_OFF)
      s->c.off++;
  }
}

void fp_commit(fp_state_t *s, const fp_dec_t *d, int served, uint32_t tb_crc)
{
  if (!d->ours || !d->ndi_upd)
    return;
  fp_harq_t *h = &s->h[d->pid];
  if (served && d->serve != FS_NONE) {
    s->taken_tag[d->ul_abs & 63] = (uint16_t)(d->ul_abs + 1);
    if (d->serve == FS_RETX)
      s->c.srv_retx++;
    else {
      if (d->serve == FS_NEW)
        s->c.srv_new++;
      else
        s->c.retx_no_tb++;
      h->st_valid = 0; // valid only after the TB-store write response
      h->st_pending = 1;
      h->st_epoch = s->epoch;
      h->st_tbs = d->tbs;
      h->st_crc = tb_crc;
      h->st_gen = h->gen;
    }
    return;
  }
  // not served: the stored-TB rule was applied at the decision (fp_decide) already
}

void fp_bresp(fp_state_t *s, uint8_t pid)
{
  fp_harq_t *h = &s->h[pid & 15];
  if (h->st_pending) {
    h->st_pending = 0;
    h->st_valid = h->st_epoch == s->epoch; // an epoch change while the write was in flight leaves it invalid
  }
}

// ------------------------------------------------------------------------------------------------ the packer
static uint32_t pad8(uint32_t n)
{
  return (n + 7) & ~7u;
}

void fp_pack(const fp_cfg_t *cfg, fp_state_t *s, const fp_mem_t *m, const fp_dec_t *d, uint8_t *tb, fp_pack_t *p)
{
  memset(p, 0, sizeof *p);
  const uint32_t T = d->tbs;
  p->len = T;
  p->base[0] = s->q[0].base;
  p->base[1] = s->q[1].base;
  // LC_rem = OAI's LCID_buffer_remain: lc_base (RLC) + staged, unsent bytes
  int32_t rem[FP_MAX_LC];
  int nrow = 0;
  for (int r = 0; r < FP_MAX_LC; r++) {
    rem[r] = 0;
    if (!cfg->lc[r].used)
      continue;
    nrow = r + 1;
    rem[r] = s->lc_base[r];
    for (int q = 0; q < 2; q++)
      for (int i = 0; i < FP_WIN; i++) {
        const uint16_t sq = (uint16_t)(s->q[q].base + i);
        if (sq == s->q[q].next)
          break;
        const fp_dent_t *e = &s->q[q].d[sq & (FP_DIR - 1)];
        if (e->used && !e->sent && e->lcid == cfg->lc[r].lcid)
          rem[r] += e->len;
      }
  }
  // v0.5: the packing policy registers (all zero = OAI's rules); the LC service order = rows by ascending prio, equal
  // prio in row order
  const fp_pcfg_t *pc = &s->pc;
  int ord[FP_MAX_LC];
  {
    int n = 0;
    for (int pv = 0; pv < 16; pv++)
      for (int r = 0; r < FP_MAX_LC; r++)
        if ((pc->prio[r] & 15) == pv)
          ord[n++] = r;
  }
  // nr_update_bsr (sched :1496-1518): LCG_bytes; a regular BSR is triggered on every TB when any LC has an LCG
  uint32_t lcg_bytes[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  int any_lc = 0;
  for (int r = 0; r < nrow; r++)
    if (cfg->lc[r].used) {
      lcg_bytes[cfg->lc[r].lcg & 7] += rem[r];
      any_lc = 1;
    }
  int nlcg = 0;
  for (int g = 0; g < 8; g++)
    nlcg += lcg_bytes[g] > 0;
  // nr_ue_get_sdu_mac_ce_pre (sched :2001-2062)
  uint32_t bsr_len = 0;
  const int reg = any_lc && !(pc->pol & FPO_NOREG), per = s->bsr_per && !(pc->pol & FPO_NOPER);
  if (reg || per) {
    const uint32_t lsz = nlcg + 3, ssz = 2;
    if (nlcg > 1 && T >= lsz)
      bsr_len = lsz;
    else if ((nlcg > 0 && T >= ssz) || per)
      bsr_len = ssz;
  }
  uint32_t phr_len = 0;
  if (cfg->phr_cfg && s->phr_pend && !(pc->pol & FPO_NOPHR)) {
    if (T >= bsr_len + 3)
      phr_len = 3;
    else
      s->c.phr_noroom++;
  }
  const uint32_t end = T - bsr_len - phr_len;
  uint32_t cur = 0;
  // LCP (sched :2422-2520 with a whole-PDU RLC, PBR infinite, distinct priorities): LC by LC in row (priority) order;
  // an LC's entries are its Q_hi entries then its Q_lo entries, each in staging order; the first entry that does not fit
  // ends that LC (OAI: the RLC hands out 0 bytes -> lcids_data_status false); nothing is added when < 3 bytes remain
  // v0.5 LCP (OAI sched :2422-2520 with a whole-PDU RLC, distinct priorities): LC by LC in the policy order; an LC's
  // entries are its Q_hi entries then its Q_lo entries, each in staging order; the first entry that does not fit ends
  // that LC for the whole TB (OAI: the RLC hands out 0 bytes -> lcids_data_status false; FPO_SKIP: tried further);
  // nothing is added when < 3 bytes remain. Round 0 serves a capped LC (r0 != 0, OAI's PBR target) only up to its cap
  // (req = min(room - hs, rem, cap - served)); a capped LC reaching its cap leaves round 0 alive; round 1 (OAI's next
  // lcp_allocation_counter, only while > 3 bytes are left) serves the capped, still-alive LCs on the room left, uncapped.
  // Without caps this is v0.4's single pass exactly.
  int full = 0;
  uint8_t dead = 0;
  int any_cap = 0;
  for (int r = 0; r < FP_MAX_LC; r++)
    any_cap |= cfg->lc[r].used && !(pc->excl >> r & 1) && (pc->r0[r] & 0xFFFFFFu) != 0;
  for (int rnd = 0; rnd < 2 && !full; rnd++) {
    if (rnd == 1 && !(any_cap && end - cur > 3))
      break;
    for (int j = 0; j < FP_MAX_LC && !full; j++) {
      const int r = ord[j];
      const uint32_t cap = pc->r0[r] & 0xFFFFFFu;
      if (!cfg->lc[r].used || (pc->excl >> r & 1) || (dead >> r & 1) || (rnd == 1 && !cap))
        continue;
      uint32_t tot = 0;
      int ended = 0;
    for (int q = 0; q < 2 && !full && !ended; q++) {
      for (int i = 0; i < FP_WIN && !full && !ended; i++) {
        const uint16_t sq = (uint16_t)(s->q[q].base + i);
        if (sq == s->q[q].next)
          break;
        const fp_dent_t *e = &s->q[q].d[sq & (FP_DIR - 1)];
        if (!e->used || e->sent || e->lcid != cfg->lc[r].lcid || (p->map[q] >> i & 1))
          continue;
        const int rr = r;
        const uint32_t room = end - cur;
        if (room < 3) {
          full = 1;
          break;
        }
        const uint32_t hs = room < 256 ? 2 : 3;
        uint32_t req = (room - hs) < (uint32_t)rem[rr] ? (room - hs) : (uint32_t)rem[rr];
        if (rnd == 0 && cap && cap - tot < req)
          req = cap - tot;
        if (e->len > req) {
          if (!(pc->pol & FPO_SKIP)) {
            ended = 1;
            dead |= (uint8_t)(1u << rr);
          }
          continue;
        }
        const uint32_t hs2 = req < 256 ? 2 : 3;
        if (hs2 == 2) {
          tb[cur] = e->lcid & 0x3f;
          tb[cur + 1] = (uint8_t)e->len;
        } else {
          tb[cur] = 0x40 | (e->lcid & 0x3f);
          tb[cur + 1] = (uint8_t)(e->len >> 8);
          tb[cur + 2] = (uint8_t)e->len;
        }
        cur += hs2;
        const uint8_t *src = m->ring[q];
        for (uint32_t k = 0; k < e->len; k++)
          tb[cur + k] = src[(e->off + k) % s->q[q].size];
        cur += e->len;
        rem[rr] -= e->len;
        lcg_bytes[e->lcg & 7] -= e->len;
        p->map[q] |= 1u << i;
        p->qbytes[q] += e->len;
        p->n_sdu++;
        p->sdu_bytes += e->len;
        tot += e->len;
        if (rnd == 0 && cap && tot >= cap)
          ended = 1; // OAI: only the PBR target in round 0 (the LC stays alive for round 1)
      }
    }
  }
  }
  // nr_ue_get_sdu_mac_ce_post (sched :2063-2189): the BSR on what is left (a padding BSR whatever was reserved)
  int lcg_max = 0;
  for (int j = 0; j < FP_MAX_LC; j++) // the highest-priority LC (policy order) with data, all LCs (OAI: lc_ordered_list)
    if (cfg->lc[ord[j]].used && rem[ord[j]] != 0) {
      lcg_max = cfg->lc[ord[j]].lcg & 7;
      break;
    }
  const uint32_t padding_len = T - cur - phr_len;
  int n2 = 0;
  for (int g = 0; g < 8; g++)
    n2 += lcg_bytes[g] > 0;
  const uint32_t lsz2 = n2 + 3;
  p->bsr_type = FB_NONE;
  if ((pc->pol & FPO_NOPAD) && !bsr_len)
    ; // v0.5: no padding BSR (none was reserved)
  else if (n2 < 2 && padding_len >= 2)
    p->bsr_type = FB_SHORT;
  else if (padding_len >= lsz2)
    p->bsr_type = FB_LONG;
  else if (padding_len == 2)
    p->bsr_type = FB_SHORT_TRUNC;
  else if (padding_len >= 3)
    p->bsr_type = FB_LONG_TRUNC;
  p->bsr_lcg = (uint8_t)lcg_max;
  p->bsr_idx = fp_bsr_idx(lcg_bytes[lcg_max], 0);
  for (int g = 0; g < 8; g++)
    p->lcg_idx[g] = fp_bsr_idx(lcg_bytes[g], 1);
  // nr_write_ce_ulsch_pdu (proc :~4542): PHR, then BSR
  uint32_t ce = cur;
  if (phr_len) {
    tb[ce] = 0x39;
    tb[ce + 1] = d->ph & 0x3f;
    tb[ce + 2] = d->pcmax_b & 0x3f;
    ce += 3;
    p->phr = 1, p->ph = d->ph, p->pcmax_b = d->pcmax_b;
  }
  if (p->bsr_type == FB_SHORT || p->bsr_type == FB_SHORT_TRUNC) {
    tb[ce] = p->bsr_type == FB_SHORT ? 0x3D : 0x3B;
    tb[ce + 1] = (uint8_t)((p->bsr_idx & 31) | (lcg_max << 5));
    ce += 2;
  } else if (p->bsr_type == FB_LONG || p->bsr_type == FB_LONG_TRUNC) {
    const uint32_t sh = ce;
    ce += 2;
    const uint32_t mark = ce;
    uint8_t bm = 0;
    ce++;
    for (int g = 0; g < 8; g++) {
      if (p->lcg_idx[g] && ce < T) {
        bm |= (uint8_t)(1u << g);
        tb[ce++] = p->lcg_idx[g];
      }
    }
    tb[mark] = bm;
    tb[sh] = p->bsr_type == FB_LONG ? 0x3E : 0x3C;
    tb[sh + 1] = (uint8_t)(ce - mark);
  }
  cur = ce;
  // padding (sched :2524-2546): one subheader byte LCID 63, then zeros
  p->pad = T - cur;
  if (T > cur) {
    tb[cur++] = 0x3F;
    while (cur < T)
      tb[cur++] = pc->pad_byte; // OAI: 0 (v0.5 register)
  }
  p->crc = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < T; i++) {
    p->crc ^= tb[i];
    for (int k = 0; k < 8; k++)
      p->crc = (p->crc >> 1) ^ (0xEDB88320u & (0u - (p->crc & 1u)));
  }
  p->crc = ~p->crc;
}

void fp_release(fp_state_t *s, const fp_pack_t *p)
{
  for (int q = 0; q < 2; q++) {
    fp_queue_t *Q = &s->q[q];
    for (int i = 0; i < FP_WIN; i++)
      if (p->map[q] >> i & 1)
        Q->d[(uint16_t)(p->base[q] + i) & (FP_DIR - 1)].sent = 1;
    for (int i = 0; i < FP_DIR && Q->base != Q->next; i++) {
      fp_dent_t *e = &Q->d[Q->base & (FP_DIR - 1)];
      if (!e->used || !e->sent)
        break;
      Q->rd = (Q->rd + pad8(e->len)) % Q->size;
      Q->used_bytes -= pad8(e->len);
      e->used = 0;
      Q->base++;
    }
  }
  if (p->phr)
    s->phr_pend = 0; // served once
  if (p->bsr_type != FB_NONE)
    s->bsr_per = 0; // v0.4: so is the periodic-BSR trigger (the host re-sends only a new trigger seq)
  s->c.bytes_sdu += p->sdu_bytes;
  s->c.bytes_pad += p->pad;
  s->c.bsr_sent += p->bsr_type != FB_NONE;
  s->c.phr_sent += p->phr;
  if (!p->n_sdu)
    s->c.srv_nodata++;
}

// ------------------------------------------------------------------------------------------------ job words (u7_jobc)
static uint64_t F(uint64_t v, int lo)
{
  return v << lo;
}
// The burst flags of a job header ([28] START, [29] END) = OAI's RU_write rule as the host applies it
// (host_fpus/src/u7_jobc.c u7c_burst_tdd + ue_fab.c ul_slot_is_dl): START = this slot is not a DL slot and the
// previous one is; END = this slot is not a DL slot and the next one is.
// ul_slot_is_dl: num_dl == 14 = no UL symbols (type 0) and not marked slot_ndl (table FPT_SLOT [2]).
static int fp_slot_dl(const fp_cfg_t *cfg, const fp_tcfg_t *tc, int slot)
{
  return cfg->ul_slot_type[slot] == 0 && !tc->slot_ndl[slot];
}
int fp_job(const fp_cfg_t *cfg, const fp_state_t *s, const fp_dec_t *d, const uint8_t *tb, uint16_t gain, uint64_t *w,
           uint8_t *last, int cap)
{
  const int frame = d->ul_abs / 20, slot = d->ul_abs % 20;
  const uint32_t nw = (d->tbs + 7) / 8;
  if ((int)(3 + 3 + nw + 5) > cap)
    return -1;
  int n = 0;
  const int cur_dl = fp_slot_dl(cfg, &s->tc, slot), prev_dl = fp_slot_dl(cfg, &s->tc, (slot + 19) % 20),
            next_dl = fp_slot_dl(cfg, &s->tc, (slot + 1) % 20);
  // 0x40 header (u7c_hdr): frame, slot, n_desc 2, N_RB_UL, burst start / end, TA target 0, PRACH 0, N_TA_offset, seq;
  // p1 = TA [31:0], FAB [32], stk [63:48] = the tick offset of the PUSCH's first symbol in the slot
  w[n] = 0x40 | (2ull << 8), last[n++] = 0;
  w[n] = (uint64_t)frame | F(slot, 10) | F(2, 15) | F(cfg->n_rb_ul, 19) | F(!cur_dl && prev_dl, 28) | F(!cur_dl && next_dl, 29) |
         F(s->tc.n_ta_off, 32),
  last[n++] = 0;
  w[n] = (uint64_t)(uint32_t)s->ta_cur | F(1, 32) | F(s->tc.sym_tick[d->S % 14], 48), last[n++] = 1;
  // 0x41 PUSCH_CW + TB words (u7c_pusch cw[0..1], u7c_slot's inline TB)
  w[n] = 0x41 | ((uint64_t)(2 + nw) << 8), last[n++] = 0;
  w[n] = (uint64_t)d->tbs | F(d->bg == 2, 20) | F(d->rv & 3, 21) | F(d->qm & 15, 23) | F(0, 27) | F(0, 32), last[n++] = 0;
  w[n] = (uint64_t)d->G | F(0, 24) | F(1, 48), last[n++] = nw == 0;
  for (uint32_t k = 0; k < nw; k++) {
    uint64_t v = 0;
    for (int b = 0; b < 8; b++)
      if (8 * k + b < d->tbs)
        v |= (uint64_t)tb[8 * k + b] << (8 * b);
    w[n] = v, last[n++] = k == nw - 1;
  }
  // 0x42 PUSCH_MAP (u7c_pusch map[0..3])
  const uint32_t bwpn = cfg->n_rb_ul - d->bwp_start;
  w[n] = 0x42 | (4ull << 8), last[n++] = 0;
  w[n] = (uint64_t)cfg->crnti | F(d->data_scr, 16) | F(d->dmrs_scr, 32) | F(0, 48), last[n++] = 0;
  w[n] = (uint64_t)d->bwp_start | F(bwpn & 0x1FF, 9) | F(d->rb_start, 18) | F(d->n_prb, 27) | F(d->S & 15, 36) |
         F(d->L & 15, 40) | F(d->dmrs & 0x3FFF, 44) | F(d->cdm & 3, 58) | F(0, 60),
  last[n++] = 0;
  w[n] = (uint64_t)d->G | F(0, 24) | F(d->scid & 1, 40) | F(0, 41) | F((d->qm / 2) & 7, 42) | F(0, 45) | F(1, 47),
  last[n++] = 0;
  w[n] = gain, last[n++] = 1;
  return n;
}

// ------------------------------------------------------------------------------------------------ ULG_REC
static void rset(uint64_t w[FP_REC_WORDS], int f, uint64_t v)
{
  const fp_rfdef_t *r = &RF[f];
  const uint64_t m = r->width == 64 ? ~0ull : ((1ull << r->width) - 1);
  w[r->word] = (w[r->word] & ~(m << r->lsb)) | ((v & m) << r->lsb);
}
uint64_t fp_rec_get(const uint64_t w[FP_REC_WORDS], int f)
{
  const fp_rfdef_t *r = &RF[f];
  const uint64_t m = r->width == 64 ? ~0ull : ((1ull << r->width) - 1);
  return (w[r->word] >> r->lsb) & m;
}
void fp_rec(fp_state_t *s, const fp_dec_t *d, const fp_pack_t *p, int kind, int32_t lead, uint32_t gather,
            uint64_t w[FP_REC_WORDS])
{
  for (int i = 0; i < FP_REC_WORDS; i++)
    w[i] = 0;
  rset(w, RF_MAGIC, FP_REC_MAGIC);
  rset(w, RF_KIND, kind);
  rset(w, RF_EPOCH, s->epoch);
  rset(w, RF_SEQ, s->rec_seq++);
  rset(w, RF_DLF, d->dl_abs / 20);
  rset(w, RF_DLS, d->dl_abs % 20);
  rset(w, RF_ULF, d->ul_abs / 20);
  rset(w, RF_ULS, d->ul_abs % 20);
  rset(w, RF_REASON, d->reason);
  rset(w, RF_PID, d->pid);
  rset(w, RF_NDI, d->ndi);
  rset(w, RF_RETX, d->serve == FS_RETX);
  rset(w, RF_RNT, d->serve == FS_RETX_NO_TB); // v0.7: retx_no_tb visible to the host's pairing
  rset(w, RF_RV, d->rv);
  rset(w, RF_MCS, d->mcs);
  rset(w, RF_QM, d->qm);
  rset(w, RF_TDA, d->tda);
  rset(w, RF_RBS, d->rb_start);
  rset(w, RF_NRB, d->n_prb);
  rset(w, RF_S, d->S);
  rset(w, RF_L, d->L);
  rset(w, RF_CDM, d->cdm);
  rset(w, RF_SCID, d->scid);
  rset(w, RF_CTX, d->ctx);
  rset(w, RF_TPC, d->tpc);
  rset(w, RF_R, d->r);
  rset(w, RF_TBS, d->tbs);
  rset(w, RF_C, d->C);
  rset(w, RF_BG, d->bg == 2);
  rset(w, RF_DMRS, d->dmrs);
  rset(w, RF_G, d->G);
  rset(w, RF_LEAD, (uint32_t)lead);
  rset(w, RF_GATHER, gather > 0xFFFF ? 0xFFFF : gather);
  rset(w, RF_HI_NEXT, s->q[0].next);
  rset(w, RF_LO_NEXT, s->q[1].next);
  if (p) {
    rset(w, RF_HI_BASE, p->base[0]);
    rset(w, RF_HI_MAP, p->map[0]);
    rset(w, RF_HI_BYTES, p->qbytes[0]);
    rset(w, RF_LO_BASE, p->base[1]);
    rset(w, RF_LO_MAP, p->map[1]);
    rset(w, RF_LO_BYTES, p->qbytes[1]);
    rset(w, RF_BSR_T, p->bsr_type);
    rset(w, RF_BSR_SEQ, s->bsr_seq);
    rset(w, RF_PHR, p->phr);
    rset(w, RF_PH, p->ph);
    rset(w, RF_PCMAX, p->pcmax_b);
    rset(w, RF_PHR_SEQ, s->phr_seq);
    rset(w, RF_PAD, p->pad);
    uint64_t b = 0;
    if (p->bsr_type == FB_SHORT || p->bsr_type == FB_SHORT_TRUNC)
      b = (p->bsr_lcg & 7) | ((uint64_t)(p->bsr_idx & 31) << 3);
    else
      for (int g = 0; g < 8; g++)
        b |= (uint64_t)p->lcg_idx[g] << (8 * g);
    rset(w, RF_BSR_V, b);
    rset(w, RF_CRC, p->crc);
  }
}

// ------------------------------------------------------------------------------------------------ ue_ulstage
int fp_stage_rx(fp_cfg_t *cfg, fp_state_t *s, const fp_mem_t *m, const uint64_t *w, uint32_t n, uint16_t now_abs)
{
  if (n < 2)
    return s->c.stg_fmt++, 3;
  const uint64_t h0 = w[0], h1 = w[1];
  const unsigned q = FP_H0_QUEUE(h0), ne = FP_H0_NENT(h0), seq = FP_H0_SEQ(h0), pw = FP_H0_PWORDS(h0);
  const unsigned rows = FP_H1_LCROWS(h1), ctl = FP_H1_CTL(h1);
  if (FP_H0_MAGIC(h0) != FP_STAGE_MAGIC || ne > FP_STG_MAX_ENT)
    return s->c.stg_fmt++, 3;
  if (FP_H0_EPOCH(h0) != s->epoch)
    return s->c.stg_epoch++, 2;
  const unsigned nrows = __builtin_popcount(rows), nb = (nrows + 1) / 2, nc = __builtin_popcount(ctl);
  const uint32_t ent0 = 2 + nb + nc, pay0 = ent0 + ne;
  if (n != pay0 + pw)
    return s->c.stg_fmt++, 3;
  fp_queue_t *Q = &s->q[q];
  uint32_t need = 0, words = 0;
  for (unsigned k = 0; k < ne; k++) {
    const uint64_t e = w[ent0 + k];
    const unsigned len = e & 0xFFFF, lcid = (e >> 16) & 0x3F, lcg = (e >> 22) & 7;
    int ok = len >= 1 && len <= FP_STG_MAX_LEN && (e >> 25) == 0;
    int found = 0;
    for (int r = 0; r < FP_MAX_LC; r++)
      if (cfg->lc[r].used && cfg->lc[r].lcid == lcid)
        found = 1, ok = ok && cfg->lc[r].lcg == lcg;
    if (!ok || !found)
      return s->c.stg_fmt++, 3;
    need += pad8(len);
    words += pad8(len) / 8;
  }
  if (words != pw)
    return s->c.stg_fmt++, 3;
  // control words: the arm slot must leave the board arm_lead (20) slots
  uint32_t ci = 2 + nb;
  for (int b = 0; b < 4; b++)
    if (ctl >> b & 1) {
      const uint64_t c = w[ci++];
      if (b == 0) {
        const uint16_t sa = fp_abs((c >> 1) & 1023, (c >> 11) & 31);
        const uint32_t dd = fp_dist(now_abs, sa);
        if (((c >> 11) & 31) >= 20 || dd < 20 || dd >= FP_NSLOT / 2)
          return s->c.stg_fmt++, 3;
      }
    }
  if (ne) {
    if ((uint16_t)seq != Q->next)
      return s->c.stg_gap++, 1;
    if (need > Q->size - Q->used_bytes)
      return s->c.stg_full++, 4;
    if ((uint16_t)(Q->next - Q->base) + ne > FP_DIR)
      return s->c.stg_dfull++, 5;
  }
  // taken: lc_base, controls, entries
  ci = 2;
  {
    unsigned k = 0;
    for (int r = 0; r < 8; r++)
      if (rows >> r & 1) {
        const uint64_t bw = w[ci + k / 2];
        s->lc_base[r] = (int32_t)(uint32_t)(k & 1 ? bw >> 32 : bw);
        k++;
      }
    ci += nb;
  }
  for (int b = 0; b < 4; b++)
    if (ctl >> b & 1)
      fp_ctl_apply(cfg, s, b, w[ci++]); // v0.4: the same function ue_ulgrant's model applies to a CTL dir word
  uint32_t pwi = pay0;
  for (unsigned k = 0; k < ne; k++) {
    const uint64_t e = w[ent0 + k];
    fp_dent_t *d = &Q->d[(uint16_t)(Q->next) & (FP_DIR - 1)];
    d->seq = Q->next;
    d->len = e & 0xFFFF;
    d->lcid = (e >> 16) & 0x3F;
    d->lcg = (e >> 22) & 7;
    d->used = 1;
    d->sent = 0;
    d->off = Q->wr;
    for (uint32_t i = 0; i < d->len; i++)
      m->ring[q][(Q->wr + i) % Q->size] = (uint8_t)(w[pwi + i / 8] >> (8 * (i % 8)));
    pwi += pad8(d->len) / 8;
    Q->wr = (Q->wr + pad8(d->len)) % Q->size;
    Q->used_bytes += pad8(d->len);
    Q->next++;
  }
  s->c.stg_msgs++;
  return 0;
}

// 38.214 lets the UE skip it. Rate = (A + L_CRC) / G with A = 8 TBS, L_CRC = 24 (A > 3824) else 16; integer: 20 (A +
// L) > 19 G.
int fp_rate_bad(uint32_t tbs_bytes, uint32_t G)
{
  return fpa_rate_bad(tbs_bytes, G);
}

// ticks from `now` to the air time of symbol `sym` of slot t (sym_tick, ta_off: fp_tcfg_t); past slots -> -2^30, slots
// more than 64 ahead -> +2^30 (only near slots are ever compared)
int32_t fp_tleft(const fp_state_t *s, uint16_t now_abs, uint16_t now_tick, uint16_t t, uint8_t sym)
{
  const uint32_t dd = fp_dist(now_abs, t);
  if (dd >= FP_NSLOT / 2)
    return -(1 << 30);
  if (dd > 64)
    return 1 << 30;
  return (int32_t)(dd * FP_SLOT_TICKS) - (int32_t)now_tick + (int32_t)s->tc.sym_tick[sym % 14] - s->tc.ta_off;
}

// ue_ulstage sends FLUSH on `dir` at the first message of a new epoch (and the first after a reset), then waits for
// ue_ulgrant's acknowledgement before it takes the message. ue_ulgrant then: both queues empty (directory, read
// pointers), every TB-store entry invalid, disarmed (framer stopped), the new epoch. v0.4 decision: the last-NDI
// table and the TBS mirror are KEPT - they mirror OAI's DCI history, which an epoch change of the board's data path
// does not touch. The host's c1 ndi_reset clears them when OAI flushes its HARQ.
void fp_flush(fp_state_t *s, uint8_t epoch)
{
  s->epoch = epoch;
  for (int q = 0; q < 2; q++) {
    const uint32_t sz = s->q[q].size;
    memset(&s->q[q], 0, sizeof s->q[q]);
    s->q[q].size = sz;
  }
  fp_inv_all(s);
  s->arm_v = 0, s->dis_v = 0, s->fr_v = 0;
  s->c.flush++;
}

// one control word (c0 arm / disarm, c1 triggers / TA / flags, c2 power inputs, c3 TA timer) as ue_ulgrant applies a CTL
// dir word (fp_stage_rx applies the same after its checks). Returns 1 for c0 (an arm-state change: ULG_REC kind 4).
int fp_ctl_apply(fp_cfg_t *cfg, fp_state_t *s, int b, uint64_t c)
{
  if (b == 0) {
    const uint16_t sa = fp_abs((c >> 1) & 1023, (c >> 11) & 31);
    if (c & 1) {
      if (fp_gen_refused(c, &s->tc)) { // v0.8: refused, state unchanged (kind 4 FR_GEN, NDI 1)
        s->c.ref[FR_GEN]++;
        return 1;
      }
      s->arm_gen = (uint16_t)(c >> 32);
      s->arm_v = 1, s->s_arm = sa, s->dis_v = 0;
      cfg->crnti = (uint16_t)(c >> 16);
      fp_inv_all(s); // stored-TB rule: at every arm
      s->c.inv_all++;
      // v0.4 framer: starts at s_arm; every DUP / framed tag of an earlier arm is cleared (a tag from 20 480 slots ago
      // would otherwise match its slot again after the frame-number wrap)
      s->fr_v = 1, s->fr_next = sa;
      for (int i = 0; i < 64; i++)
        s->taken_tag[i] = 0;
    } else
      s->dis_v = 1, s->s_dis = sa;
    return 1;
  }
  if (b == 1) {
    if (c & 1)
      s->bsr_per = 1, s->bsr_seq = (uint8_t)(c >> 8);
    if (c >> 16 & 1)
      s->phr_pend = 1, s->phr_seq = (uint8_t)(c >> 24);
    s->ta_cur = (int16_t)(c >> 32);
    s->ta_slot = (uint16_t)((c >> 48) & 1023);
    if (c >> 58 & 1) {
      fp_inv_all(s);
      s->c.inv_all++;
    }
    s->tat_valid = (uint8_t)(c >> 59 & 1);
    if (c >> 60 & 1)
      fp_ndi_reset(s);
  } else if (b == 2) {
    cfg->p_o_pusch = (int8_t)(c & 0xFF);
    cfg->a_pl = (int16_t)((c >> 8) & 0xFFFF);
    cfg->a_nonint = (uint8_t)(c >> 24 & 1);
    cfg->f_pc = (int8_t)((c >> 32) & 0xFF);
  } else {
    s->tat_end = (c >> 20 & 1) ? 0xFFFF : (uint16_t)((c & 0xFFFFF) % FP_NSLOT);
  }
  return 0;
}

int fp_job_hdr(const fp_cfg_t *cfg, const fp_state_t *s, uint16_t ul_abs, uint64_t *w, uint8_t *last)
{
  const int frame = ul_abs / 20, slot = ul_abs % 20;
  const int st = cfg->ul_slot_type[slot];
  const int cur_dl = fp_slot_dl(cfg, &s->tc, slot), prev_dl = fp_slot_dl(cfg, &s->tc, (slot + 19) % 20),
            next_dl = fp_slot_dl(cfg, &s->tc, (slot + 1) % 20);
  w[0] = 0x40 | (2ull << 8), last[0] = 0;
  w[1] = (uint64_t)frame | F(slot, 10) | F(0, 15) | F(cfg->n_rb_ul, 19) | F(!cur_dl && prev_dl, 28) | F(!cur_dl && next_dl, 29) |
         F(s->tc.n_ta_off, 32),
  last[1] = 0;
  const int s0 = st == 1 ? cfg->s_ul_first : 0; // the lead is measured to the slot's first UL symbol (as the framer's)
  w[2] = (uint64_t)(uint32_t)s->ta_cur | F(1, 32) | F(s->tc.sym_tick[s0 % 14], 48), last[2] = 1;
  return 3;
}

uint32_t fp_crc32(const uint8_t *b, uint32_t n)
{
  uint32_t c = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < n; i++) {
    c ^= b[i];
    for (int k = 0; k < 8; k++)
      c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

// ------------------------------------------------------------------------------------------------ the event-loop model
// ue_ulgrant (HLS, hls/ue_ulgrant_top.cpp) handles one event per pass: a dir word from ue_ulstage, a fork record (DCI,
// slot, drop marker), or - when neither waits - the framer's time-out walk. fpm_* do the same with the model's functions;
// the C bench (tb/tb_ulgrant.cpp) feeds both and compares every job word, every ULG_REC word, the counters and the wires.
void fpm_init(fpm_t *m)
{
  fp_reset(&m->s);
  m->ep_v = 0;
  m->nrec = m->njob = 0;
}

static void fpm_rec(fpm_t *m, const fp_dec_t *d, const fp_pack_t *p, int kind, int32_t lead, uint32_t gather)
{
  if (m->nrec < FPM_RECS)
    fp_rec(&m->s, d, p, kind, lead, gather, m->rec[m->nrec++]);
}
static void fpm_rec_simple(fpm_t *m, int kind, uint16_t dl, uint16_t ul, int reason, int ndi, int32_t lead)
{
  fp_dec_t d;
  memset(&d, 0, sizeof d);
  d.dl_abs = dl, d.ul_abs = ul, d.reason = (uint8_t)reason, d.ndi = (uint8_t)ndi;
  fpm_rec(m, &d, NULL, kind, lead, 0);
}

int fpm_stage(fpm_t *m, uint8_t epoch, const uint64_t *w, uint32_t n, uint16_t now_abs)
{
  m->nrec = m->njob = 0;
  if (!m->ep_v || epoch != m->s.epoch) {
    fp_flush(&m->s, epoch);
    m->ep_v = 1;
    fpm_rec_simple(m, FK_ARM, 0, 0, FR_OFF, 0, 0); // kind 4, reason "off": disarmed by the epoch change
  }
  const uint16_t nx0 = m->s.q[0].next, nx1 = m->s.q[1].next;
  const int rc = fp_stage_rx(&m->cfg, &m->s, &m->mem, w, n, now_abs);
  if (rc == 0 && n >= 2 && (FP_H1_CTL(w[1]) & 1)) { // the c0 word (after h0, h1, the lc_base words)
    const unsigned nb = (__builtin_popcount(FP_H1_LCROWS(w[1])) + 1) / 2;
    const uint64_t c = w[2 + nb];
    const int gref = (c & 1) && fp_gen_refused(c, &m->s.tc);
    fpm_rec_simple(m, FK_ARM, 0, fp_abs((c >> 1) & 1023, (c >> 11) & 31), gref ? FR_GEN : FR_OK, (int)(c & 1), 0);
    if (m->nrec) { // the core sends it at the CTL word, before the message's ENT words: the queues' next seqs of then
      rset(m->rec[m->nrec - 1], RF_HI_NEXT, nx0);
      rset(m->rec[m->nrec - 1], RF_LO_NEXT, nx1);
    }
  }
  return rc;
}

void fpm_drop(fpm_t *m, uint32_t n)
{
  m->nrec = m->njob = 0;
  fp_inv_all(&m->s); // stored-TB rule: a lost DCI record may have been a new-data DCI
  m->s.c.dfork_drop += n;
  m->s.c.inv_fork++;
}

static void tadd(uint16_t now_abs, uint16_t now_tick, uint32_t add, uint16_t *a, uint16_t *t)
{
  const uint32_t x = (uint32_t)now_tick + add;
  *a = (uint16_t)((now_abs + x / FP_SLOT_TICKS) % FP_NSLOT);
  *t = (uint16_t)(x % FP_SLOT_TICKS);
}

static void fpm_walk(fpm_t *m, uint16_t now_abs, uint16_t now_tick, int ovd, uint16_t ovd_dl);
// v0.7: the arm state compares target slots with s_arm / s_dis by half-range distance (20 480 slots, "past" >= 10
// 240). A FIXED s_arm therefore turned every target into "before s_arm" 5.12 s after arming (and back 5.12 s later);
// a disarm's s_dis likewise. The tick keeps both references near `now`: while s_arm lies more than 64 slots in the
// past it follows now - 64; a disarm is complete (arm and disarm both cleared) once now is more than 64 slots past
// s_dis. Runs in every pass that samples `now` (fork records and idle passes).
static void fp_arm_tick(fp_state_t *s, uint16_t now_abs)
{
  if (s->arm_v) {
    const uint32_t da = fp_dist(s->s_arm, now_abs);
    if (da > 64 && da < FP_NSLOT / 2)
      s->s_arm = (uint16_t)((now_abs + FP_NSLOT - 64) % FP_NSLOT);
  }
  if (s->dis_v) {
    const uint32_t dd = fp_dist(s->s_dis, now_abs);
    if (dd > 64 && dd < FP_NSLOT / 2)
      s->arm_v = 0, s->dis_v = 0;
  }
  // the TA timer end is a fixed reference too: once now has reached it, the timer has expired - sticky until the host
  // sends a new TA state (c1 tat_valid / c3) - else a finite tat_end looked "ahead" again 5.12 s after it passed
  if (s->tat_valid && s->tat_end != 0xFFFF && fp_dist(s->tat_end, now_abs) < FP_NSLOT / 2)
    s->tat_valid = 0;
}
void fpm_dci(fpm_t *m, const fp_dci_t *in, uint16_t now_abs, uint16_t now_tick, uint32_t gather_ticks)
{
  m->nrec = m->njob = 0;
  fp_arm_tick(&m->s, now_abs);
  if (m->mode == 0) {
    m->s.c.off++;
    return;
  }
  fpm_walk(m, now_abs, now_tick, 1, fp_abs(in->frame, in->slot)); // v0.7: overdue slots first
  fp_state_t *s = &m->s;
  s->now_tick = now_tick;
  fp_dec_t d;
  fp_decide(&m->cfg, s, in, now_abs, &d);
  if (!d.ours)
    return;
  if (d.serve == FS_NONE) {
    fp_commit(s, &d, 0, 0);
    if (d.reason != FR_OFF)
      fpm_rec(m, &d, NULL, FK_REFUSED, 0, 0);
    return;
  }
  fp_pack_t p;
  memset(&p, 0, sizeof p);
  uint32_t crc;
  if (d.serve == FS_RETX) {
    memcpy(m->tb, m->mem.store + ((uint32_t)d.pid << 15), d.tbs);
    crc = fp_crc32(m->tb, d.tbs);
  } else {
    fp_pack(&m->cfg, s, &m->mem, &d, m->tb, &p);
    crc = p.crc;
  }
  if (gather_ticks > s->tc.g_tmo) {
    d.reason = FR_DDR;
    s->c.ref[FR_DDR]++;
    fp_commit(s, &d, 0, 0);
    d.serve = FS_NONE;
    fpm_rec(m, &d, NULL, FK_REFUSED, 0, gather_ticks);
    return;
  }
  uint16_t ea, et;
  tadd(now_abs, now_tick, gather_ticks, &ea, &et);
  const int32_t lead = fp_tleft(s, ea, et, d.ul_abs, d.S);
  if (m->mode == 2) { // (v0.7: appended after the overdue slots' header-only jobs)
    const int nj = fp_job(&m->cfg, s, &d, m->tb, m->gain, m->job + m->njob, m->jl + m->njob, FPM_JOBW - m->njob);
    if (nj > 0)
      m->njob += nj;
  }
  fp_commit(s, &d, 1, crc);
  if (d.serve != FS_RETX) {
    memcpy(m->mem.store + ((uint32_t)d.pid << 15), m->tb, d.tbs);
    fp_bresp(s, d.pid);
    fp_release(s, &p);
    fpm_rec(m, &d, &p, FK_NEW, lead, gather_ticks);
  } else {
    fpm_rec(m, &d, NULL, FK_RETX, lead, gather_ticks);
    if (m->nrec)
      rset(m->rec[m->nrec - 1], RF_CRC, crc); // a retransmission reports the stored TB's CRC
  }
}

// the framer's job for slot t: header-only (reason 0 = decided by its slot record, FR_TMO = by the time-out) or nothing
// when even the header-only job would be too late for ue_ul_job (FR_MISS)
static void fpm_frame(fpm_t *m, uint16_t t, uint16_t dl, int reason, int32_t lead)
{
  fp_state_t *s = &m->s;
  s->taken_tag[t & 63] = (uint16_t)(t + 1);
  if (lead < (int32_t)s->tc.d_hmin) {
    s->c.frm_miss++;
    fpm_rec_simple(m, FK_HDR, dl, t, FR_MISS, 0, lead);
    return;
  }
  if (reason == FR_TMO || reason == FR_OVR)
    s->c.frm_tmo++;
  else
    s->c.frm_hdr++;
  if (m->mode == 2 && m->njob + 3 <= FPM_JOBW)
    m->njob += fp_job_hdr(&m->cfg, s, t, m->job + m->njob, m->jl + m->njob);
  fpm_rec_simple(m, FK_HDR, dl, t, reason, 0, lead);
}
static uint8_t sym0(const fp_cfg_t *cfg, uint16_t t)
{
  return cfg->ul_slot_type[t % 20] == 1 ? cfg->s_ul_first : 0;
}

// a slot record (0x51) of DL slot n decides every UL slot t = n + k with frm_off[t] = k that no grant took
void fpm_slotrec(fpm_t *m, uint16_t dl_abs, uint16_t now_abs, uint16_t now_tick)
{
  m->nrec = m->njob = 0;
  fp_state_t *s = &m->s;
  fp_arm_tick(s, now_abs);
  if (m->mode == 0 || !s->fr_v)
    return;
  fpm_walk(m, now_abs, now_tick, 1, dl_abs); // v0.7: overdue slots first
  if (!s->fr_v)
    return;
  for (int k = 1; k < 16; k++) {
    const uint16_t t = (uint16_t)((dl_abs + k) % FP_NSLOT);
    if (s->tc.frm_off[t % 20] != k)
      continue;
    if (m->cfg.ul_slot_type[t % 20] == 0 || !armed_for(s, t) || s->taken_tag[t & 63] == t + 1 ||
        fp_dist(s->fr_next, t) >= FP_NSLOT / 2)
      continue;
    fpm_frame(m, t, dl_abs, FR_OK, fp_tleft(s, now_abs, now_tick, t, sym0(&m->cfg, t)));
  }
}

// v0.7: the walk also runs at the start of a fork record of DL slot ovd_dl (ovd = 1): an open UL slot whose deciding
// DL slot (t - frm_off[t]) lies before ovd_dl is framed then (FR_OVR) whatever its lead - its slot record never came
// and no DCI for it can come any more (records arrive in DL slot order); framed later by the time-out, its job could
// follow a later slot's PUSCH job, and ue_ulsrc, holding the later slot to its air time, would make it miss its own.
static void fpm_walk(fpm_t *m, uint16_t now_abs, uint16_t now_tick, int ovd, uint16_t ovd_dl)
{
  fp_state_t *s = &m->s;
  if (m->mode == 0 || !s->fr_v || !gen_ok(s)) // v0.8: no header-only job from a table that is not the arm's
    return;
  for (int it = 0; it < 4; it++) {
    const uint16_t t = s->fr_next;
    if (s->dis_v && fp_dist(s->s_dis, t) < FP_NSLOT / 2) {
      s->fr_v = 0;
      return;
    }
    if (m->cfg.ul_slot_type[t % 20] != 0 && s->taken_tag[t & 63] != t + 1) {
      const int32_t tl = fp_tleft(s, now_abs, now_tick, t, sym0(&m->cfg, t));
      const uint16_t dec = (uint16_t)((t + FP_NSLOT - s->tc.frm_off[t % 20]) % FP_NSLOT);
      const uint32_t dd = fp_dist(dec, ovd_dl);
      const int over = ovd && dd != 0 && dd < FP_NSLOT / 2;
      if (tl > (int32_t)s->tc.d_frm && !over)
        return;
      fpm_frame(m, t, 0, tl > (int32_t)s->tc.d_frm ? FR_OVR : FR_TMO, tl);
    }
    s->taken_tag[(t + 40) & 63] = 0; // defensive: a tag of the same slot 20 480 slots ago (the framer rewrites every
                                     // UL slot's index far more often, so this never decides in a continuous run)
    s->fr_next = (uint16_t)((t + 1) % FP_NSLOT);
  }
}

// no input waits: the framer walks from fr_next (at most 4 slots per pass); a slot that is not UL, or already taken, is
// passed at once (and the DUP tag 40 slots ahead is cleared); an open UL slot is framed header-only once its lead is
// <= d_frm; the walk ends at the disarm slot
void fpm_idle(fpm_t *m, uint16_t now_abs, uint16_t now_tick)
{
  m->nrec = m->njob = 0;
  fp_arm_tick(&m->s, now_abs);
  fp_state_t *s = &m->s;
  if (s->arm_v && !gen_ok(s)) { // v0.8: the table changed under a live arm: disarmed, kind 4 FR_GEN NDI 0
    s->arm_v = 0, s->dis_v = 0, s->fr_v = 0;
    s->c.ref[FR_GEN]++;
    fpm_rec_simple(m, FK_ARM, 0, now_abs, FR_GEN, 0, 0);
    return;
  }
  fpm_walk(m, now_abs, now_tick, 0, 0);
}
