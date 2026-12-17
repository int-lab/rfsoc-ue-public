/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fp_pack_fast.inc: The MAC PDU packer of ue_ulgrant's reference model, fast variant for the R5.
 */
static uint32_t pad8(uint32_t n)
{
  return (n + 7) & ~7u;
}
/* ---- unit fp_bsr_idx */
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
/* ---- unit fp_phr_bytes */
void fp_phr_bytes(int pc, int t, uint8_t *ph, uint8_t *pcmax_b)
{
  fpa_phr_bytes(pc, t, ph, pcmax_b);
}
/* ---- unit fp_pack */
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
        R5U2_RING_COPY(tb + cur, src, e->off, e->len, s->q[q].size);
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
    R5U2_PAD_FILL(tb, cur, T, pc->pad_byte);
  }
  p->crc = R5U2_TB_CRC(tb, T);
}
/* ---- unit fp_release */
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
