/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u5_rect.c: PDSCH rate-matching rectangles (SSB, CORESET, CSI-RS, DMRS): implementation.
 */
/* rate-matching rectangles (interface, sources and rules in u5_rect.h). */
#include <stdio.h>
#include <string.h>
#include <stdatomic.h>
#include <stdarg.h>
#include "u5_rect.h"
#include "PHY/defs_nr_common.h"
#include "common/utils/nr/nr_common.h"

/* OAI v3.0.0 (pristine build): libnr_phy_common.a nr_phy_common.c:161, libPHY_NR_UE.a nr_parms.c:28 */
int nr_get_ssb_start_sc(int scs, int ssb_offset_point_a, int ssb_sco, frequency_range_t freq_range);
int nr_get_ssb_start_symbol(const NR_DL_FRAME_PARMS *fp, uint8_t i_ssb);

int u5r_ssb_init(u5r_ssb_t *s, int mu, int ssb_type, int lmax, int slots_per_frame, int scs_common,
                 int ssb_offset_point_a, int ssb_subcarrier_offset, int fr, int ssb_period, uint32_t mask0, uint32_t mask1)
{
  memset(s, 0, sizeof *s);
  if (lmax < 1 || lmax > U5R_MAX_SSB || slots_per_frame < 1 || ssb_period < 0 || ssb_period > 5)
    return -1;
  static NR_DL_FRAME_PARMS fp; /* large; only numerology_index and ssb_type are read (nr_parms.c:30-31) */
  memset(&fp, 0, sizeof fp);
  fp.numerology_index = mu;
  fp.ssb_type = ssb_type;
  s->mu = mu;
  s->slots_per_frame = slots_per_frame;
  s->lmax = lmax;
  s->start_sc = nr_get_ssb_start_sc(scs_common, ssb_offset_point_a, ssb_subcarrier_offset, fr ? FR2 : FR1);
  s->period = ssb_period;
  s->mask[0] = mask0;
  s->mask[1] = mask1;
  if (scs_common != mu)
    return -1; /* rectangles are in PDSCH-SCS RBs; mixed SCS is not handled (scope) */
  for (int i = 0; i < lmax; i++)
    s->sym_abs[i] = (int16_t)nr_get_ssb_start_symbol(&fp, (uint8_t)i);
  s->valid = 1;
  return 0;
}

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

/* OAI's own rule (build_csi_overlap_bitmap, nr_dlsch_demodulation.c :52-109 of the installed copy) for EVERY
 * single-symbol row of TS 38.211 Table 7.4.1.5.3-1 (rows 1, 2, 3, 4, 6, 9; overlap_csi_symbol :35-50: num_l0 = 1 and
 * no l1). rows 1 / 2 / 4: OAI's own cases (num_kp, mult, k0_step, num_k0); rows 3 / 6 / 9: OAI's default branch:
 * num_kp 2, mult 2 (k' = 0, 1 at 2 x the set bit), one symbol; num_k per row = OAI's table: the lowest num_k set bits
 * of freq_domain (bits 0..12 as OAI scans them); density 0 / 1 = even / odd RBs only, 2 / 3 = every RB (OAI: shift by
 * 16 x density, or both halves). Still refused (code 5; the PDSCH stays in OAI): the multi-symbol rows 5, 7, 8,
 * 10-18, a row outside 1..18, fewer set bits than the row needs (OAI would AssertFatal), an RE index beyond 11, l0 >=
 * 14, nr_of_rbs 0. RB range: the rectangle covers start_rb .. start_rb + nr_of_rbs - 1 (TS 38.211 7.4.1.5.3); OAI's
 * bitmap ignores the range and masks every PDSCH RB. Equal whenever the resource covers the PDSCH's RBs (OAI's MAC
 * clips freqBand to the BWP, configure_csi_resource_mapping nr_ue_scheduler.c:2811; OAI's gNB configures 0 .. BWP
 * rounded up to 4, nr_radio_config.c:483-484, so every OAI cell is equal). */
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

int u5r_csi_rect(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, u5_rect_t *r)
{
  return u5r_csi_rect_why(c, r) == U5R_WHY_OK;
}

static _Atomic unsigned u5r_why_n[U5R_WHY_N], u5r_row_n[19];
static _Atomic uint64_t u5r_seen, u5r_ready, u5r_printed; /* bits 0-7 refusal reasons, 8-26 refused rows, 32-50 accepted rows */
static char u5r_msg[64][200];
static __thread int u5r_why_last;

int u5r_last_why(void)
{
  return u5r_why_last;
}

static void note(int bit, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void note(int bit, const char *fmt, ...)
{
  const uint64_t m = 1ull << bit;
  if (atomic_fetch_or(&u5r_seen, m) & m)
    return;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(u5r_msg[bit], sizeof u5r_msg[bit], fmt, ap);
  va_end(ap);
  atomic_fetch_or(&u5r_ready, m); /* seq_cst: the text is written before the flag */
}

static void why_count(int why, const fapi_nr_dl_config_csirs_pdu_rel15_t *c, int frame, int slot, int n)
{
  static const char *const name[U5R_WHY_N] = {"ok", "row", "freq_domain", "pattern", "field", "rectangles"};
  atomic_fetch_add(&u5r_why_n[why], 1);
  if (why == U5R_WHY_ROW) {
    const int row = c->row <= 18 ? c->row : 0;
    atomic_fetch_add(&u5r_row_n[row], 1);
    note(8 + row, "[u5r] %d.%d new PDSCH refusal reason (code 5, PDSCH stays in OAI): row - CSI-RS row %d freq_domain 0x%x l0 %d "
         "density %d csi_type %d rb %d+%d", frame, slot, c->row, c->freq_domain, c->symb_l0, c->freq_density, c->csi_type,
         c->start_rb, c->nr_of_rbs);
  } else if (c) {
    note(why, "[u5r] %d.%d new PDSCH refusal reason (code 5, PDSCH stays in OAI): %s - CSI-RS row %d freq_domain 0x%x l0 %d "
         "density %d csi_type %d rb %d+%d", frame, slot, name[why], c->row, c->freq_domain, c->symb_l0, c->freq_density,
         c->csi_type, c->start_rb, c->nr_of_rbs);
  } else {
    note(why, "[u5r] %d.%d new PDSCH refusal reason (code 5, PDSCH stays in OAI): %s - %d rectangles", frame, slot, name[why], n);
  }
}

/* one line per CSI-RS row the first time it is ACCEPTED: what happened to its rectangle */
static void first_ok(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, const fapi_nr_dl_config_dlsch_pdu_rel15_t *p, const char *what,
                     int frame, int slot)
{
  if (c->row > 18)
    return;
  note(32 + c->row, "[u5r] %d.%d first PDSCH with CSI-RS row %d (freq_domain 0x%x l0 %d density %d csi_type %d rb %d+%d): rectangle "
       "%s; PDSCH symbols %d-%d CRB %d+%d", frame, slot, c->row, c->freq_domain, c->symb_l0, c->freq_density, c->csi_type,
       c->start_rb, c->nr_of_rbs, what, p->start_symbol, p->start_symbol + p->number_symbols - 1, p->BWPStart + p->start_rb,
       p->number_rbs);
}

int u5r_rej_text(char *b, int n)
{
  const uint64_t pend = atomic_load(&u5r_ready) & ~atomic_load(&u5r_printed);
  for (int bit = 0; bit < 64; bit++)
    if (((pend >> bit) & 1) && !(atomic_fetch_or(&u5r_printed, 1ull << bit) & (1ull << bit)))
      fprintf(stderr, "%s\n", u5r_msg[bit]);
  if (n <= 0)
    return 0;
  int k = snprintf(b, n, " u5r_rej=%u/%u/%u/%u/%u u5r_rej_rows=", atomic_load(&u5r_why_n[U5R_WHY_ROW]),
                   atomic_load(&u5r_why_n[U5R_WHY_FD]), atomic_load(&u5r_why_n[U5R_WHY_PAT]),
                   atomic_load(&u5r_why_n[U5R_WHY_FIELD]), atomic_load(&u5r_why_n[U5R_WHY_MANY]));
  int any = 0;
  for (int row = 0; row < 19 && k < n; row++) {
    const unsigned v = atomic_load(&u5r_row_n[row]);
    if (v) {
      k += snprintf(b + k, n - k, "%s%d:%u", any ? "," : "", row, v);
      any = 1;
    }
  }
  if (k < n)
    k += snprintf(b + k, n - k, "%s ", any ? "" : "-");
  return k < n ? k : n - 1;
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
