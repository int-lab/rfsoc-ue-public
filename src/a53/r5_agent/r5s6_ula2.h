/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_ula2.h: R5 agent: compares the R5's uplink data packing with the A53's.
 */
/* the agent's UL-2 SHADOW part (r5s6_agent.c includes it once, after r5s5_ula.h).
 *  compare  each R5 record (SHD2 R5C_T_UL2_SHADOW, r5s6_shd_t, keyed by its TX slot) with the A53's live job of the same TX slot
 *           (RL_T_ULJOB: tb_fnv = FNV-1a of OAI's REAL MAC PDU, zero padded to 8 B = the same rule as the record's fnv):
 *             equal          the R5's TB == OAI's TB (byte-exact by check word)
 *             named classes r5_nodata, r5_nodata_retx, ndi_diff (the R5's NDI call differs from OAI's), nostore (an
 *                            R5 retransmission without its TB), skip_nopull (OAI built no TB the R5 saw / the pull
 *                            came too late), skip_late, skip_putfail (the A53 could not stage OAI's TB: > 32 SDUs of
 *                            a queue, ring), skip_refused, skip_budget, hist (another DCI of the pid before the pack)
 *             OTHER          anything else (a packed NEW / RETX TB that differs, a TBS difference, the glue's pull check word !=
 *                            the job's TB check word) = a bug
 *           + a53_only (an A53 PUSCH job no R5 record came for: DCI 0_0, the R5 had no LC table / numbering yet) and r5_only
 *  timing per TBS class: pack + copy (the deadline work, R5 system-counter ticks) p50 / p99.9 / max; the projected
 *           slack at K2 = 3 (T + 837 us) and K2 = 2 (T + 337 us) - DCI time + pack + copy, and the gates:
 *           K2 = 3 iff the 0.1st percentile >= 200 us in every TBS class seen, K2 = 2 iff >= 50 us in the largest
 *           class; the R5's longest main-loop block + its kind, BG_SYNC, budget-guard deferrals / skips
 *           (< 0.1 % of grants)
 *  verdict  R5S_VERDICT S6_UL2 PASS = OTHER 0, equal > 0, equal >= 50 % of the compared slots and a53_only <= 10 % of the A53's PUSCH
 *           jobs (HOLLOW guards), the R5 wrote 0 ring-S UL frames, the r5s6 page ON. Timing = information + the gate lines. */
/* the R5 skipped that grant (its pull came too late) and its new-data DCI had already emptied the pid's store
 * (r5u2_r5_dci); at OAI's first retransmission (371.4) the R5 had no TB -> its own no-data block (kind 3, named
 * r5_nodata_retx); R5S9_DCI and R5S9_ULF (UL first + the recalibrated guard's learned terms).
 * a20 = (frame & 1023) x 20 + slot repeats every 10.24 s, and a PARKED A53 job (its R5 record never came: the first
 * ~31 grants after the agent's start are 'noref', the glue not armed yet) was taken as stale only after U2_PARK_MAX
 * (400) later A53 TB jobs. At the start of a run the UE is near idle (ping): only 144 TB jobs came in the next 10.24
 * s, so the R5 records of tx 58.4 / 68.4 / 78.4 ONE WRAP LATER (tbs 76 / 1761 / 2242) were compared with the parked
 * jobs of hfn 2 -> OTHER (TBS diff + glue diff). The R5 and the glue were right (the record's pull fnv = OAI's TB of
 * hfn 3: RECLOG #429 / #462 / #501). Now both tables also keep the entry's UNWRAPPED slot on the agent's own clock
 * (ula2_now: every RECLOG record's a20, unwrapped on the +-5.12-s circle): a park / a table entry matches only the
 * same unwrapped slot; an older one is a53_only / r5_only (as the count rule did). */
#define ULA2_HAVE_NOW 1 /* ula2_now exists */
#ifndef R5S6_ULA2_H
#define R5S6_ULA2_H
#include "r5s6_page.h"
#include "r5s6_shm.h"

#define U2_N 1024
#define U2_PARK_MAX 400u /* a parked A53 job waits for its R5 record at most this many later A53 PUSCH jobs (~2-4 s) */
#define U2_SB 400 /* slack bins of 10 us from -1000 us */
#define U2_C_M9RETX (1u << 22) /* r5s10_ul2a.inc's R5S10J_C_M9RETX (a DONE retransmission of the R5's own no-data block) */
enum { U2_EQ, U2_NODATA, U2_NODATA_RETX, U2_NDI, U2_NOSTORE, U2_SK_NOPULL, U2_SK_LATE, U2_SK_PUT, U2_SK_REF, U2_SK_BUDGET, U2_HIST,
       U2_NODATA_COPY, U2_OTHER, U2_DTX /* an authority DTX */, U2_NC };
static const char *const U2_NAMES[U2_NC] = {"equal", "r5_nodata", "r5_nodata_retx", "ndi_diff", "nostore", "skip_nopull", "skip_late",
                                           "skip_putfail", "skip_refused", "skip_budget", "hist", "r5_nodata_copy", "OTHER", "dtx"};
typedef struct { int nd; uint32_t tbs, tb_nw, tb_fnv, types; } u2job_t; /* the A53 job's fields the compare uses */
typedef struct {
  struct { int valid, orig_nodata; uint32_t a20; r5s6_shd_t s; uint32_t u; int uv; } tab[U2_N]; /* u / uv (the unwrapped slot) */
  uint8_t pid_nodata[16]; /* the R5's last new-data decision of the pid made a no-data block (kind 4 / 3) */
  struct { int valid; uint32_t a20; uint64_t idx; u2job_t j; uint32_t u; int uv; } park[U2_N]; /* A53 jobs whose R5 record had not come yet (two-sided match); + u / uv */
  uint64_t n_parked, n_late_match;
  uint64_t n_r5, n_a53, n_a53_tb, n_a53_only, n_r5_only, cls[U2_NC], n_glue_diff, n_tbs_diff;
  uint64_t dl_hist[R5S6_NCLS][200];     /* pack + copy, 5-us bins (0..1 ms) */
  uint64_t s3[R5S6_NCLS][U2_SB], s2[R5S6_NCLS][U2_SB], n_cls[R5S6_NCLS];
  uint64_t bud[R5S6_NCLS][U2_SB];                          /* T + 837 us - t_dci (10-us bins from -1000 us) */
  uint64_t hit_b[R5S6_NCLS], miss_b[R5S6_NCLS], est_over[R5S6_NCLS], n_pk[R5S6_NCLS]; /* mirror bytes; packs whose real time > estimate */
  uint32_t dl_max[R5S6_NCLS];
  uint32_t n_printed;
  uint64_t dci_h[2][100], gr_h[2][100], n_pc[2], n_ulf, n_served, n_dci_unk;
  uint32_t now_u, now_a20; int now_have;  /* the agent's slot clock (the newest RECLOG a20, unwrapped) */
  uint64_t n_wrap_park, n_wrap_tab;       /* entries one (or more) 10.24-s wraps old that the a20 key alone would have matched */
  uint64_t n_m9_lost;                     /* retransmissions of the R5's own no-data block (record bit U2_C_M9RETX) whose pid's no-data record the agent never saw
       (r5_nodata_copy by the R5's word only; bounded by the R5's lost records) */

} r5s6_ula2_t;
static void ula2_init(r5s6_ula2_t *u) { memset(u, 0, sizeof *u); }
/* the agent's slot clock - every RECLOG record's a20 (the agent loop, next to RL.a20_newest): unwrapped forward only */
static void ula2_now(r5s6_ula2_t *u, uint32_t a20)
{
  a20 %= 20480u;
  if (!u->now_have) { u->now_u = 20480u + a20, u->now_a20 = a20, u->now_have = 1; return; }
  int32_t d = (int32_t)a20 - (int32_t)u->now_a20;
  if (d > 10240) d -= 20480;
  if (d <= -10240) d += 20480;
  if (d > 0) u->now_u += (uint32_t)d, u->now_a20 = a20;
}
/* the unwrapped slot of a20 (the nearest on the clock's +-5.12-s circle); *v = 0 before the clock runs */
static uint32_t ula2_u(const r5s6_ula2_t *u, uint32_t a20, int *v)
{
  *v = u->now_have;
  if (!u->now_have) return a20;
  int32_t d = (int32_t)(a20 % 20480u) - (int32_t)u->now_a20;
  if (d > 10240) d -= 20480;
  if (d <= -10240) d += 20480;
  return u->now_u + (uint32_t)d;
}
/* two entries of the same a20 are the same slot */
static int ula2_same(uint32_t ua, int va, uint32_t ub, int vb)
{
  return !(va && vb) || ua == ub;
}
static void ula2_cmp(r5s6_ula2_t *u, uint32_t a20, const r5s6_shd_t *s, const u2job_t *j, int orig_nodata);

static void ula2_r5(r5s6_ula2_t *u, const void *b)
{
  r5s6_shd_t s;
  memcpy(&s, b, sizeof s);
  u->n_r5++;
  const uint32_t a20 = ((uint32_t)s.frame_tx & 1023u) * 20u + s.slot_tx, i = a20 % U2_N;
  int rv;
  const uint32_t ru = ula2_u(u, a20, &rv);
  if (u->park[i].valid && u->park[i].a20 == a20 && u->n_a53_tb - u->park[i].idx > U2_PARK_MAX) { /* a stale park (its record never came; this record is for the same a20 one 10.24-s wrap later): a53_only */
    u->park[i].valid = 0, u->n_a53_only++;
  }
  if (u->park[i].valid && u->park[i].a20 == a20 && !ula2_same(u->park[i].u, u->park[i].uv, ru, rv)) { /* the same a20 but an older wrap (an idle start: fewer than U2_PARK_MAX jobs in between) */
    u->park[i].valid = 0, u->n_a53_only++, u->n_wrap_park++;
  }
  const int orig_nodata = s.kind == 2 && u->pid_nodata[s.pid & 15]; /* the pid's last new-data decision (R5 decision order) */
  if (s.act == R5S6_ACT_PACKED && (s.kind == 1 || s.kind == 3 || s.kind == 4)) /* kind 3 (a no-data block at a retransmission grant) */
    u->pid_nodata[s.pid & 15] = s.kind != 1;
  if (s.act == R5S6_ACT_PACKED && s.kind == 2 && (s.cause & U2_C_M9RETX))
    u->pid_nodata[s.pid & 15] = 1;
  if (u->park[i].valid && u->park[i].a20 == a20) { /* its A53 job came first: compare now */
    u->park[i].valid = 0, u->n_late_match++;
    ula2_cmp(u, a20, &s, &u->park[i].j, orig_nodata);
  } else {
    if (u->tab[i].valid)
      u->n_r5_only++;
    u->tab[i].valid = 1, u->tab[i].a20 = a20, u->tab[i].s = s, u->tab[i].orig_nodata = orig_nodata;
    u->tab[i].u = ru, u->tab[i].uv = rv;
  }
  if (s.act == R5S6_ACT_PACKED) {
    const int c = r5s6_tbs_cls(s.tbs);
    const uint32_t us = (s.t_pack_ticks + s.t_copy_ticks) / 100u;
    u->dl_hist[c][us / 5u < 199u ? us / 5u : 199u]++;
    if (us > u->dl_max[c]) u->dl_max[c] = us;
    if (s.slack3_us != (int32_t)0x80000000) {
      int b3 = (s.slack3_us + 1000) / 10, b2 = (s.slack2_us + 1000) / 10;
      b3 = b3 < 0 ? 0 : b3 >= U2_SB ? U2_SB - 1 : b3, b2 = b2 < 0 ? 0 : b2 >= U2_SB ? U2_SB - 1 : b2;
      u->s3[c][b3]++, u->s2[c][b2]++, u->n_cls[c]++;
      int bb = (s.slack3_us + (int32_t)us + 1000) / 10; /* the budget = slack + pack + copy */
      bb = bb < 0 ? 0 : bb >= U2_SB ? U2_SB - 1 : bb;
      u->bud[c][bb]++;
    }
  }
  {
    const int sd = (s.rsv[3] & 15u) == 2u ? 0 : 1;
    const uint32_t du = s.rsv[4] & 0xFFFFu, gu = s.rsv[4] >> 16;
    u->n_pc[sd]++;
    if (du == 0xFFFFu) u->n_dci_unk++;
    else u->dci_h[sd][du / 10u < 99u ? du / 10u : 99u]++;
    if (gu != 0xFFFFu) u->gr_h[sd][gu / 10u < 99u ? gu / 10u : 99u]++;
    u->n_ulf += s.rsv[3] >> 8 & 1u, u->n_served += s.rsv[3] >> 9 & 1u;
  }
  if (s.act == R5S6_ACT_PACKED && s.kind == 1) {
    const int c = r5s6_tbs_cls(s.tbs);
    u->hit_b[c] += s.rsv[0], u->miss_b[c] += s.rsv[1], u->est_over[c] += s.t_pack_ticks > s.rsv[2] && s.rsv[2], u->n_pk[c]++;
  }
}

/* one compare (the R5's record s, the A53's job j of the same TX slot a20) */
static void ula2_cmp(r5s6_ula2_t *u, uint32_t a20, const r5s6_shd_t *s, const u2job_t *j, int orig_nodata)
{
  const int oai_new = j->nd != 0;
  int c;
  if (s->tbs != j->tbs || (s->tbs + 7u) / 8u != j->tb_nw)
    c = U2_OTHER, u->n_tbs_diff++;
  else if (s->act == R5S6_ACT_PACKED && s->fnv == j->tb_fnv)
    c = U2_EQ;
  else if (s->act == R5S6_ACT_SKIP && (s->cause & (1u << 19))) /* R5S10_C_DTX (authority: the R5 did not send this grant) */
    c = U2_DTX;
  else if (s->act == R5S6_ACT_SKIP)
    c = s->cause & (R5S6_C_NOPULL | R5S6_C_EXPIRED) ? U2_SK_NOPULL : s->cause & R5S6_C_PUTFAIL ? U2_SK_PUT : s->cause & R5S6_C_LATE ? U2_SK_LATE
        : s->cause & R5S6_C_REFUSED ? U2_SK_REF : s->cause & R5S6_C_BUDGET ? U2_SK_BUDGET : U2_OTHER;
  else if ((int)s->newdata != oai_new)
    c = U2_NDI;
  else if (s->kind == 4)
    c = U2_NODATA;
  else if (s->kind == 3)
    c = U2_NODATA_RETX;
  else if (s->cause & R5S6_C_NOSTORE)
    c = U2_NOSTORE;
  else if (s->cause & R5S6_C_HIST)
    c = U2_HIST;
  else if (s->kind == 2 && orig_nodata && (s->cause & (1u << 16)) && !(s->cause & U2_C_M9RETX)) /* the agent thinks the pid holds a no-data block but the R5 says it did not send one -> the two disagree (e.g. a lost
       kind-1 record): OTHER */
    c = U2_OTHER;
  else if (s->kind == 2 && orig_nodata) /* the R5 retransmits ITS no-data block (named r5_nodata at its new-data grant) while OAI retransmits its data TB */
    c = U2_NODATA_COPY;
  else if (s->kind == 2 && s->act == R5S6_ACT_PACKED && (s->cause & U2_C_M9RETX)) /* the R5 says ITS no-data block went again (R5S10J_C_M9RETX) but the agent never saw the pid's no-data record: named, the
       verdict bounds it by the R5's lost records */
    c = U2_NODATA_COPY, u->n_m9_lost++;
  else
    c = U2_OTHER;
  if (s->act == R5S6_ACT_PACKED && s->kind == 1 && s->pull_seq | s->oai_fnv && s->oai_fnv != j->tb_fnv && c != U2_NDI)
    c = U2_OTHER, u->n_glue_diff++; /* the glue staged a TB that is not the one the job sent */
  u->cls[c]++;
  if (c == U2_OTHER && u->n_printed++ < 8)
    printf("r5s6_agent: UL2 OTHER tx %u.%u pid %u: R5 act %u kind %u newdata %u tbs %u fnv %08x (pull %u oai %08x) n_sdu %u pad %u bsr %u/%u/%u phr %u "
           "cause %x | A53 new %d tbs %u tb_fnv %08x tb_nw %u types %u\n", a20 / 20u, a20 % 20u, s->pid, s->act, s->kind, s->newdata, s->tbs,
           s->fnv, s->pull_seq, s->oai_fnv, s->n_sdu, s->pad, s->bsr_type, s->bsr_lcg, s->bsr_idx, s->phr, s->cause, oai_new,
           (unsigned)j->tbs, j->tb_fnv, j->tb_nw, j->types);
}
/* the A53's job of TX slot a20 (RL_T_ULJOB); without the R5's record yet it is PARKED; the record matches it when it
  comes (ula2_r5) */
static void ula2_job(r5s6_ula2_t *u, uint32_t a20, const rl_uljob_t *jr)
{
  u->n_a53++;
  if (!(jr->types & 2) || !jr->tb_nw)
    return;
  u->n_a53_tb++;
  const u2job_t j = {jr->pdu.new_data_indicator != 0, jr->pdu.tb_size, jr->tb_nw, jr->tb_fnv, jr->types};
  const uint32_t i = a20 % U2_N;
  int jv;
  const uint32_t ju = ula2_u(u, a20, &jv);
  if (u->tab[i].valid && u->tab[i].a20 == a20 && !ula2_same(u->tab[i].u, u->tab[i].uv, ju, jv)) { /* an R5 record one wrap old (its A53 job never came): r5_only, never compared with this job */
    u->tab[i].valid = 0, u->n_r5_only++, u->n_wrap_tab++;
  }
  if (!u->tab[i].valid || u->tab[i].a20 != a20) {
    if (u->park[i].valid)
      u->n_a53_only++; /* the parked one never got its record */
    u->park[i].valid = 1, u->park[i].a20 = a20, u->park[i].idx = u->n_a53_tb, u->park[i].j = j, u->n_parked++;
    u->park[i].u = ju, u->park[i].uv = jv;
    return;
  }
  u->tab[i].valid = 0;
  ula2_cmp(u, a20, &u->tab[i].s, &j, u->tab[i].orig_nodata);
}

static int u2_pct(const uint64_t *h, int nb, uint64_t n, double q) /* the bin index at quantile q (0 = lowest) */
{
  if (!n) return -1;
  uint64_t want = (uint64_t)(q * (double)n), acc = 0;
  for (int b = 0; b < nb; b++) { acc += h[b]; if (acc > want) return b; }
  return nb - 1;
}
static const char *const U2_CLSN[R5S6_NCLS] = {"<=256B", "<=1kB", "<=4kB", "<=10kB", "<=20kB", ">20kB"};
static const char *const U2_BLK[] = {"none", "import", "pack", "copy", "check_word", "bg", "post", "pull_scan", "mirror_pull" };

/* the no-data retransmissions named only by the R5's record bit beyond the R5's lost records (SHD2 full): these count
  as OTHER */
static uint64_t u2_m9_excess(const r5s6_ula2_t *u, const uint8_t *shm)
{
  const r5s6_page_t *pg = shm ? (const r5s6_page_t *)(shm + R5S6_OFF) : 0;
  const uint64_t lost = pg && pg->magic == R5S6_MAGIC ? pg->k[R5S6_K_SHD2_FULL] : 0u;
  return u->n_m9_lost > lost ? u->n_m9_lost - lost : 0u;
}
static int ula2_verdict(const r5s6_ula2_t *u, const uint8_t *shm, int desk, int required)
{
  const r5s6_page_t *pg = (const r5s6_page_t *)(shm + R5S6_OFF);
  const int pgok = pg->magic == R5S6_MAGIC;
  static const char *const kn[R5S6_K_N] = {R5S6_K_NAMES};
  printf("R5S6_PAGE magic %s", pgok ? "R5S6" : "NONE");
  for (int i = 0; pgok && i < R5S6_K_N; i++) printf(" %s=%u", kn[i], pg->k[i]);
  printf("\n");
  /* timing (P3T) */
  int k3 = 1, k2 = 1, seen = 0, maxc = -1;
  for (int c = 0; c < R5S6_NCLS; c++) {
    uint64_t nd = 0;
    for (int b = 0; b < 200; b++) nd += u->dl_hist[c][b];
    if (!nd) continue;
    seen++, maxc = c;
    const int p50 = u2_pct(u->dl_hist[c], 200, nd, 0.5), p999 = u2_pct(u->dl_hist[c], 200, nd, 0.999);
    const int s3lo = u2_pct(u->s3[c], U2_SB, u->n_cls[c], 0.001), s2lo = u2_pct(u->s2[c], U2_SB, u->n_cls[c], 0.001);
    const int s3min = u2_pct(u->s3[c], U2_SB, u->n_cls[c], 0.0), s2min = u2_pct(u->s2[c], U2_SB, u->n_cls[c], 0.0);
    printf("R5S6_TIMING tbs %s: n %llu pack+copy p50 %d p99.9 %d max %u us; projected slack K2=3 p0.1 %d min %d us, K2=2 p0.1 %d min %d us (n %llu)\n",
           U2_CLSN[c], (unsigned long long)nd, p50 * 5, p999 * 5 + 5, u->dl_max[c], s3lo < 0 ? 0 : s3lo * 10 - 1000, s3min < 0 ? 0 : s3min * 10 - 1000,
           s2lo < 0 ? 0 : s2lo * 10 - 1000, s2min < 0 ? 0 : s2min * 10 - 1000, (unsigned long long)u->n_cls[c]);
    if (!u->n_cls[c] || s3lo * 10 - 1000 < 200) k3 = 0;
    {
      const int b01 = u2_pct(u->bud[c], U2_SB, u->n_cls[c], 0.001), b50 = u2_pct(u->bud[c], U2_SB, u->n_cls[c], 0.5);
      const uint64_t hb = u->hit_b[c] + u->miss_b[c];
      printf("R5S8_TIMING tbs %s: DCI-to-deadline budget (T + 837 us - R5 DCI time) p0.1 %d p50 %d us; SDU bytes from the mirror %llu %%; packs "
             "longer than their estimate %llu of %llu\n", U2_CLSN[c], b01 < 0 ? 0 : b01 * 10 - 1000, b50 < 0 ? 0 : b50 * 10 - 1000,
             (unsigned long long)(hb ? 100u * u->hit_b[c] / hb : 0u), (unsigned long long)u->est_over[c], (unsigned long long)u->n_pk[c]);
    }
  }
  for (int sd = 0; sd < 2; sd++) { /* per grant the DCI time and which CPU sent that slot's PDCCH job */
    uint64_t nd = 0, ng = 0;
    for (int b = 0; b < 100; b++) nd += u->dci_h[sd][b], ng += u->gr_h[sd][b];
    if (!u->n_pc[sd]) continue;
    printf("R5S9_DCI grants whose slot's PDCCH job %s: %llu; DCI record at the R5 after T p50 %d p99 %d p99.9 %d us (n %llu), UL-1 done p50 %d p99.9 %d us\n",
           sd ? "the R5 did NOT send (the A53's / none)" : "the R5 sent", (unsigned long long)u->n_pc[sd], u2_pct(u->dci_h[sd], 100, nd, 0.5) * 10 + 10,
           u2_pct(u->dci_h[sd], 100, nd, 0.99) * 10 + 10, u2_pct(u->dci_h[sd], 100, nd, 0.999) * 10 + 10, (unsigned long long)nd,
           u2_pct(u->gr_h[sd], 100, ng, 0.5) * 10 + 10, u2_pct(u->gr_h[sd], 100, ng, 0.999) * 10 + 10);
  }
  printf("R5S9_ULF UL first: grants of UL-first groups %llu, packed while served at the DCI %llu; page: mode %u, served %u, cut by the limit %u, "
         "too late to serve %u; guard: fixed part %.1f us, rate %u ticks/KiB, DCI window end %u us, deferred by the window %u, packs over the "
         "estimate %u\n", (unsigned long long)u->n_ulf, (unsigned long long)u->n_served, pgok ? pg->k[R5S6_K_S9_ULF_MODE] : 0, pgok ? pg->k[R5S6_K_S9_SERVED] : 0,
         pgok ? pg->k[R5S6_K_S9_SERVE_CUT] : 0, pgok ? pg->k[R5S6_K_S9_SERVE_LATE] : 0, pgok ? pg->k[R5S6_K_S9_PA] / 100.0 : 0.0,
         pgok ? pg->k[R5S6_K_S8_TPK_PHIT] : 0, pgok ? pg->k[R5S6_K_S9_DCI_HI_US] : 0, pgok ? pg->k[R5S6_K_S9_DCIWIN] : 0, pgok ? pg->k[R5S6_K_S9_EST_OVER] : 0);
  if (maxc >= 0) {
    const int s2lo = u2_pct(u->s2[maxc], U2_SB, u->n_cls[maxc], 0.001);
    if (!u->n_cls[maxc] || s2lo * 10 - 1000 < 50) k2 = 0;
  }
  const uint32_t grants = pgok ? pg->k[R5S6_K_GRANTS] : 0, defer = pgok ? pg->k[R5S6_K_DEFER] : 0, bskip = pgok ? pg->k[R5S6_K_C_SHD_SKIP] : 0;
  printf("R5S6_BLOCK longest UL-2 main-loop step %u us (%s); pack max %u us at TBS %u, copy max %u us, import step max %u us, check-word chunk "
         "max %u us, bg max %u us; BG_SYNC %u; budget guard: deferrals %u (r5u2 shd_skip %u), skipped by the guard %llu of %u grants\n",
         pgok ? pg->k[R5S6_K_BLOCK_MAX_TICKS] / 100u : 0, pgok && pg->k[R5S6_K_BLOCK_MAX_KIND] < 9 ? U2_BLK[pg->k[R5S6_K_BLOCK_MAX_KIND]] : "?",
         pgok ? pg->k[R5S6_K_PACK_MAX_TICKS] / 100u : 0, pgok ? pg->k[R5S6_K_PACK_MAX_TBS] : 0, pgok ? pg->k[R5S6_K_COPY_MAX_TICKS] / 100u : 0,
         pgok ? pg->k[R5S6_K_IMP_MAX_TICKS] / 100u : 0, pgok ? pg->k[R5S6_K_FNV_MAX_TICKS] / 100u : 0, pgok ? pg->k[R5S6_K_BG_MAX_TICKS] / 100u : 0,
         pgok ? pg->k[R5S6_K_C_BG_SYNC] : 0, defer, bskip, (unsigned long long)u->cls[U2_SK_BUDGET], grants);
  printf("R5S6_GATE P3T_K2_3 %s (0.1st percentile of the projected slack >= 200 us in every TBS class seen: %d classes); P3T_K2_2 %s (>= 50 us in "
         "the largest class %s); budget skips %s 0.1 %% of grants%s\n", seen && k3 ? "MET" : "NOT MET", seen, seen && k2 ? "MET" : "NOT MET",
         maxc >= 0 ? U2_CLSN[maxc] : "-", u->cls[U2_SK_BUDGET] * 1000u <= (uint64_t)grants ? "<=" : ">", desk ? " (desk: information only)" : "");
  if (!u->n_a53_tb || !u->n_r5) {
    printf("R5S_VERDICT S6_UL2 %s: A53 PUSCH jobs with a TB %llu, R5 records %llu (the UE needs UE_FAB_DL_RECLOG_UL=1 + UE_FAB_UL2S=1, the R5 the "
           "1-MiB carve-out); page state %u\n", required ? "FAIL (required, NOT JUDGED)" : "NOT_JUDGED", (unsigned long long)u->n_a53_tb,
           (unsigned long long)u->n_r5, pgok ? pg->k[R5S6_K_STATE] : 99u);
    return !required;
  }
  uint64_t cmp = 0, still = 0;
  for (int c = 0; c < U2_NC; c++) cmp += u->cls[c];
  for (int i = 0; i < U2_N; i++) still += u->park[i].valid != 0; /* parked jobs whose record never came */
  const uint64_t a53_only = u->n_a53_only + still;
  const int hollow = !u->cls[U2_EQ] || u->cls[U2_EQ] * 2 < cmp || a53_only * 10 > u->n_a53_tb;
  const int ulw = pgok ? (int)pg->k[R5S6_K_UL_FRAMES_WRITTEN] : -1;
  const uint64_t m9x = u2_m9_excess(u, shm); /* no-data retransmissions named only by the R5's bit beyond its lost records = OTHER */
  const int ok = pgok && pg->k[R5S6_K_STATE] == R5S6_ST_ON && !u->cls[U2_OTHER] && !m9x && !hollow && ulw == 0;
  printf("R5S_VERDICT S6_UL2 %s: equal %llu of %llu compared, OTHER %llu (glue pull != job TB %llu, TBS diff %llu); named:", ok ? "PASS" : hollow ? "FAIL (HOLLOW)" : "FAIL",
         (unsigned long long)u->cls[U2_EQ], (unsigned long long)cmp, (unsigned long long)u->cls[U2_OTHER], (unsigned long long)u->n_glue_diff,
         (unsigned long long)u->n_tbs_diff);
  for (int c = 1; c < U2_OTHER; c++) printf(" %s %llu", U2_NAMES[c], (unsigned long long)u->cls[c]);
  printf("; a53_only %llu of %llu A53 PUSCH jobs, r5_only %llu (records matched after their A53 job %llu); R5 records %llu; R5 ring-S UL frames written %d (must be 0); page state %u\n",
         (unsigned long long)a53_only, (unsigned long long)u->n_a53_tb, (unsigned long long)u->n_r5_only, (unsigned long long)u->n_late_match, (unsigned long long)u->n_r5, ulw,
         pgok ? pg->k[R5S6_K_STATE] : 99u);
  printf("R5S10J_ULA2 M9 retransmissions named by the R5's record bit with the pid's M9 record never seen %llu (bound: the R5's lost S6 records "
         "shd2_full %u; beyond it %llu = OTHER)\n", (unsigned long long)u->n_m9_lost, pgok ? pg->k[R5S6_K_SHD2_FULL] : 0u, (unsigned long long)m9x);
  printf("R5S9B_ULA2 wrap-old entries the a20 key alone would have matched: parked A53 jobs %llu (-> a53_only), R5 records %llu (-> r5_only); clock %s\n",
         (unsigned long long)u->n_wrap_park, (unsigned long long)u->n_wrap_tab, u->now_have ? "on" : "OFF (no RECLOG)");
  return ok;
}
#endif
