/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s6_agent.c: R5 agent: the Linux program that feeds the R5 with configuration and reads its records.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#define R5S1_PCLEARN
#include "r5s1_pub.h"
#include "r5s2_auth.h"
_Static_assert(R5S_PAGE_OFF + offsetof(r5s_page_t, pad2) == R5S2_AGENT_VALID_OFF, "the agent validity words = r5s_page_t pad2 (its line)");
static r5s2_hdr_t *S2H;        /* the r5s2 page */
static int s2_rings_ok = -1;   /* ring S handed to the R5 (1), refused (0), not configured (-1) */
static const volatile uint32_t *RRG; /* ue_ringr's registers (READ-ONLY map) */
static uint32_t rr0_frames, rr0_bad, rr0_gap, rr_p0; /* their values when ring S was handed over */
#include "r5s_cmp.h"
#include "ue_fab_k1log_rec.h"
#include "r5s1_cmp.h"
#include "r5s3_tma.h"
#include "r5u_ctl.h" /* the UL-1 messages, r5c_ul1cfg.h, r5c_pusch.h */
#include "ue_fab_ullog_rec.h" /* RL_T_UL1CFG / RL_T_ULJOB */
#include "r5u_ext.h" /* r5u_cmp */
#include "r5s5_ula.h"
static r5s5_ula_t ULA;
static int REQ_UL;     /* --require-ul */
#include "r5s6_ula2.h"
#include "r5s10_ula.h" /* the authority view (prints nothing on the shadow image) */
#include "r5s10c_a4.h"
static r5s10c_a4_t *A4;             /* the hand-over area in the R5's page (r5shm + R5S10C_A4_OFF) */
static int A4_WANT = 1, A4_REQ;     /* --no-a4 = relay as before; A4_REQ = the request is set */
static uint32_t n_cons_skip;        /* relay passes skipped because the R5 is the writer */
static volatile int K_RUN, K_ON, K_FENCE, K_WHY; /* the keeper thread (K_WHY 1 = daemon gone, 2 = hand-over changed) */
static volatile uint64_t K_TICKS, K_LATE_MAX;    /* its ticks, its longest wake-up lateness (ns) */
static const volatile r5s10_rst_t *R10; /* the R5's authority status (NULL = a shadow image) */
static r5s6_ula2_t ULA2;
static int REQ_UL2;      /* --require-ul2 */

static const char *const r5s_k_names[R5S_K_N] = {R5S_K_NAMES};
static const char *MEMP = "/dev/mem";
static uint64_t FBASE;
static volatile sig_atomic_t g_stop;
static void on_sig(int s) { (void)s; g_stop = 1; }
static uint64_t mono_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec; }

static void *map_pa(uint64_t pa, size_t len, int wr)
{
  int fd = open(MEMP, (wr ? O_RDWR : O_RDONLY) | O_SYNC);
  if (fd < 0) { printf("r5s2_agent: open %s: %s\n", MEMP, strerror(errno)); return NULL; }
  const uint64_t off = pa - FBASE, pg = off & ~0xFFFull;
  const size_t ml = (size_t)(off - pg) + len;
  void *p = mmap(NULL, ml, wr ? PROT_READ | PROT_WRITE : PROT_READ, MAP_SHARED, fd, (off_t)pg);
  close(fd);
  if (p == MAP_FAILED) { printf("r5s2_agent: mmap %#" PRIx64 " + %zu: %s\n", pa, len, strerror(errno)); return NULL; }
  return (uint8_t *)p + (off - pg);
}
/* ------------------------------------------------------------------ the hand-over file (tolerant reader, as the plugin) */
static char JS[32768];
static size_t JN;
static int json_load(const char *path)
{
  FILE *f = fopen(path, "r");
  if (!f) return -1;
  JN = fread(JS, 1, sizeof JS - 1, f);
  fclose(f);
  JS[JN] = 0;
  return 0;
}
static int jint(const char *s, const char *key, long long *v)
{
  char k[64];
  snprintf(k, sizeof k, "\"%s\"", key);
  const char *p = strstr(s, k);
  if (!p) return -1;
  p += strlen(k);
  while (*p == ' ' || *p == ':' || *p == '\n' || *p == '\t') p++;
  char *e;
  *v = strtoll(p, &e, 0);
  return e == p ? -1 : 0;
}
static const char *jobj(const char *key)
{
  char k[64];
  snprintf(k, sizeof k, "\"%s\"", key);
  const char *p = strstr(JS, k);
  return p ? strchr(p, '{') : NULL;
}

/* ------------------------------------------------------------------ RECLOG follower */
typedef struct {
  int fd;
  uint32_t fhdr, maxb, seq, have_seq;
  long pos;
  uint64_t n_rec, n_gap, n_wrap, n_cfg, n_dl, n_job, n_bad;
  r5c_dlcfg_t cfg;
  int cfg_pending;
  /* PDCCH and HARQ-ACK parts */
  uint64_t n_pc, n_pccfg, n_ulcfg, n_pucch, n_pc_bad;
  uint8_t pc_last[sizeof(r5c_pccfg_t)];  /* the newest RL_T_PCCFG at open (fed to the learner first) */
  int pc_last_have;
  uint8_t tm_last[sizeof(rl_tmcfg_t)];   /* the newest RL_T_TMCFG at open (forwarded first) */
  int tm_last_have;
  r5c_ulcfg_t ul;                        /* the newest RL_T_ULCFG */
  int ul_pending, ul_have;
  uint32_t ul_csum_pub;
  uint32_t a20_newest;
} rlf_t;
static uint8_t RB[RL_REC_MAX];
static int rl_at(rlf_t *r, long pos, rl_hdr_t *h)
{
  if (pread(r->fd, h, sizeof *h, pos) != (ssize_t)sizeof *h) return -1;
  if (h->magic != RL_RMAGIC || h->len < sizeof *h || h->len > RL_REC_MAX) return -1;
  if (pread(r->fd, RB, h->len - sizeof *h, pos + (long)sizeof *h) != (ssize_t)(h->len - sizeof *h)) return -1;
  if (rl_fnv(RB, h->len - sizeof *h, 2166136261u) != h->csum) return -1;
  { /* the checksum covers the payload only. The glue's log thread writes the ring file through stdio, which splits a
       record at its 4-KiB buffer boundary into two write()s; between them the header's first bytes (magic, len,
       seq, csum) are new and its last bytes (t_us, frame, slot, hfn) still the previous pass's. A header read there
       + a payload read after the second write() passed every check with a STALE slot. Read the header again: once
       the payload is complete, the header (written before it) is final -> it must be byte-equal, else the record is
       not complete yet (retried at the next pass, like a checksum failure). */
    rl_hdr_t h2;
    if (pread(r->fd, &h2, sizeof h2, pos) != (ssize_t)sizeof h2 || memcmp(&h2, h, sizeof h2)) return -1;
  }
  return 0;
}
static int rlf_open(rlf_t *r, const char *path)
{
  memset(r, 0, sizeof *r);
  r->fd = open(path, O_RDONLY);
  if (r->fd < 0) return -1;
  rl_fhdr_t H;
  if (pread(r->fd, &H, sizeof H, 0) != (ssize_t)sizeof H || memcmp(H.magic, RL_FMAGIC, 8) || H.ver != RL_VER || H.sz_cfg != sizeof(r5c_dlcfg_t)) {
    printf("r5s2_agent: %s is not a RECLOG v1 file with the ver-2 r5c_dlcfg_t (need the alpha_reclog profile build)\n", path);
    close(r->fd);
    return -1;
  }
  r->fhdr = H.fhdr_bytes, r->maxb = H.max_bytes;
  /* the newest record (and the newest CFG) of what is there: start after it */
  struct stat st;
  fstat(r->fd, &st);
  long best = -1;
  uint32_t bseq = 0, cseq = 0;
  int have_c = 0;
  for (long p = r->fhdr; p + (long)sizeof(rl_hdr_t) <= st.st_size;) {
    rl_hdr_t h;
    if (rl_at(r, p, &h)) { p += 4; continue; }
    if (best < 0 || (int32_t)(h.seq - bseq) > 0) best = p, bseq = h.seq;
    if (h.type == RL_T_CFG && (!have_c || (int32_t)(h.seq - cseq) > 0)) memcpy(&r->cfg, RB, sizeof r->cfg), cseq = h.seq, have_c = 1;
    static uint32_t pseq, useq, tseq;
    if (h.type == RL_T_TMCFG && h.len - sizeof h == sizeof(rl_tmcfg_t) && (!r->tm_last_have || (int32_t)(h.seq - tseq) > 0))
      memcpy(r->tm_last, RB, sizeof r->tm_last), tseq = h.seq, r->tm_last_have = 1;
    if (h.type == RL_T_PCCFG && h.len - sizeof h == sizeof(r5c_pccfg_t) && (!r->pc_last_have || (int32_t)(h.seq - pseq) > 0))
      memcpy(r->pc_last, RB, sizeof r->pc_last), pseq = h.seq, r->pc_last_have = 1;
    if (h.type == RL_T_ULCFG && h.len - sizeof h == sizeof(r5c_ulcfg_t) && (!r->ul_have || (int32_t)(h.seq - useq) > 0))
      memcpy(&r->ul, RB, sizeof r->ul), useq = h.seq, r->ul_have = 1, r->ul_pending = 1;
    p += h.len;
  }
  if (best >= 0) {
    rl_hdr_t h;
    rl_at(r, best, &h);
    r->pos = best + h.len, r->seq = bseq, r->have_seq = 1;
  } else r->pos = r->fhdr;
  r->cfg_pending = have_c;
  return 0;
}

/* ------------------------------------------------------------------ state */
static r5c_ctl_t *CTL;
static r5s_page_t *PG;
static uint8_t *SHM;
static r5s1_ext_t *EH;
static r5mb_tx_t CTX2;
static r5mb_rx_t SRX2;
static r5s1_pcmp_t PCMP;
static r5s1_k1cmp_t KCMP;
static r5s1_pcl_t PCL;
static int pc_pend;                  /* a learner generation waiting for CTL2 room */
static r5s3_tma_t TMA;               /* the computed templates (forward + mirror + guard) */
static int LEARN;                    /* --learn = the learner forwarding instead */
static uint64_t n_pc_pub, n_ul_pub, n_pc_post, n_k1_post;
static r5mb_lat_t L_PCL, L_K1L;      /* the R5's PDCCH lead / K1 lead as posted (us, R5 clock) */
static const char *const r5s1_k_names_a[R5S1_K_N] = {R5S1_K_NAMES};
static const char *const r5s1_l_names[R5S1_NLAT] = {R5S1_LAT_NAMES};
static int import_stats1(r5s1_stats_t *st)
{
  return r5mb_import(SHM + R5S1_STAT_OFF, st, sizeof *st, 50) == (int)sizeof *st ? 0 : -1;
}
static r5mb_tx_t CTX;
static r5mb_rx_t SRX;
static volatile uint32_t *REGW;
static uint32_t O_PROD = 0xA8, O_CONS = 0x58, NR;
static uint32_t cons_w, fenced, n_cons_wr, n_cons_bad;
static long long JGEN;
static r5s_cmp_t CMP;
static r5mb_lat_t L_R2A, L_SHD, L_A53, L_R5;   /* R5 stamp -> A53 sees; SHADOW post -> take; T(n) -> A53 record; T(n) -> R5 built */
static int64_t OFF_SC;                          /* system counter - CLOCK_MONOTONIC (in 10-ns ticks) */

static int import_stats(r5s_stats_t *st)
{
  return r5mb_import(SHM + R5S_PAGE_OFF + R5S_STAT_OFF, st, sizeof *st, 50) == (int)sizeof *st ? 0 : -1;
}
/* percentile in us, capped at the maximum (bins: 1 us up to 256 us, then octaves 256-512-1024 ... whose upper edge is reported;
   for "slack" (job built -> deadline) the number that matters is min = the worst-case margin) */
static uint32_t pct(const r5mb_lat_t *l, uint32_t pm)
{
  const uint32_t p = r5mb_lat_pct(l, pm), mx = (l->max_t + R5MB_TICKS_PER_US - 1u) / R5MB_TICKS_PER_US;
  return p < mx ? p : mx;
}
static void pr_lat(const char *nm, const r5mb_lat_t *l)
{
  if (!l->n) { printf(" %s n=0", nm); return; }
  printf(" %s n=%u min=%.1f p50=%u p99=%u p99.9=%u max=%.1f neg=%u", nm, l->n, l->min_t / (double)R5MB_TICKS_PER_US, pct(l, 500), pct(l, 990), pct(l, 999),
         l->max_t / (double)R5MB_TICKS_PER_US, l->n_neg);
}
static const char *LN[R5S_NLAT] = {"tick_lead", "dci", "build", "ready", "slack", "strobe_dev", "fab_tick_to_dci", "vis_a2r", "ctl"};
static void report(const char *tag, int full)
{
  r5s_stats_t st;
  if (import_stats(&st)) { printf("%s: R5 statistics not readable (seqlock busy)\n", tag); return; }
  printf("%s R5 mode %u cfg_gen %u abs %u |", tag, st.cur_mode, st.cfg_gen, st.abs_now);
  for (int i = 0; i < R5S_K_N; i++)
    if (full || st.k[i]) printf(" %s=%u", r5s_k_names[i], st.k[i]);
  printf("\n%s R5 latency us:", tag);
  for (int i = 0; i < R5S_NLAT; i++) if (full || st.lat[i].n) pr_lat(LN[i], &st.lat[i]);
  printf("\n%s A53: cons_r writes %u (refused %u) fenced %u; latency us:", tag, n_cons_wr, n_cons_bad, fenced);
  pr_lat("vis_r2a", &L_R2A), pr_lat("shadow_post_to_take", &L_SHD), pr_lat("A53_record_vs_T", &L_A53), pr_lat("R5_built_vs_T", &L_R5);
  if (A4)
    printf("\n%s A4: %s req %08x ack %08x | R5 cons_r writes %u (last %u) closed %u take %u give %u why %u wr_quiesced %u | agent relay "
           "skipped %u; keeper %s ticks %llu late_max %.1f ms fence %d", tag, r5s10c_r5_can(A4) ? (A4_REQ ? "R5-writer" : "relay") : "no-A4-image",
           A4->req, A4->ack, A4->n_wr, A4->last, A4->n_closed, A4->n_take, A4->n_give, A4->why, A4->n_wr_quiesced, n_cons_skip,
           K_ON ? "on" : "OFF", (unsigned long long)K_TICKS, K_LATE_MAX / 1e6, K_WHY);
  printf("\n%s CMP: R5 posts %llu, A53 DL %llu, jobs %llu:", tag, (unsigned long long)CMP.n_r5, (unsigned long long)CMP.n_dl,
         (unsigned long long)CMP.n_job);
  for (int i = 0; i < R5S_C_N; i++) printf(" %s=%llu", r5s_c_names[i], (unsigned long long)CMP.c[i]);
  printf("\n");
  r5s1_stats_t s1;
  if (!import_stats1(&s1)) {
    printf("%s R5S1 pc_gen %u ul_gen %u |", tag, s1.pc_gen, s1.ul_gen);
    for (int i = 0; i < R5S1_K_N; i++)
      if (full || s1.k[i]) printf(" %s=%u", r5s1_k_names_a[i], s1.k[i]);
    printf("\n%s R5S1 latency us (build times: R5 cycles / 500 = us at 500 MHz):", tag);
    for (int i = 0; i < R5S1_NLAT; i++) if (full || s1.lat[i].n) pr_lat(r5s1_l_names[i], &s1.lat[i]);
    printf("\n");
  }
  printf("%s CMP PDCCH: R5 posts %llu, A53 jobs %llu, generations published %llu (learner exact %llu of %llu):", tag,
         (unsigned long long)PCMP.n_r5, (unsigned long long)PCMP.n_a, (unsigned long long)n_pc_pub, (unsigned long long)PCL.n_exact,
         (unsigned long long)PCL.n_slots);
  for (int i = 0; i < R5S1_PC_N; i++) printf(" %s=%llu", r5s1_pc_names[i], (unsigned long long)PCMP.c[i]);
  printf("\n%s CMP K1: R5 posts %llu, A53 PUCCH records %llu, UL configurations published %llu:", tag, (unsigned long long)KCMP.n_r5,
         (unsigned long long)KCMP.n_a, (unsigned long long)n_ul_pub);
  for (int i = 0; i < R5S1_K1_N; i++) printf(" %s=%llu", r5s1_k1_names[i], (unsigned long long)KCMP.c[i]);
  printf(" (STALE %llu, HOSTDECIDED %llu)\n", (unsigned long long)KCMP.n_stale, (unsigned long long)KCMP.n_hostdec);
  tma_report(tag, &TMA, SHM ? (const volatile r5s3_page_t *)(SHM + R5S3_OFF) : NULL);
  if (S2H) {
    static r5s2_stats_t s2;
    if (r5mb_import(SHM + R5S2_STAT_OFF, &s2, sizeof s2, 50) > 0) {
      static const char *const KN[R5S2_K_N] = {R5S2_K_NAMES}, *const LN2[R5S2_NLAT] = {R5S2_LAT_NAMES};
      printf("%s R5S2 auth_state %u rs_state %u gen_ack %u q_ack %u/%u rs_prod %u glue_hb %u |", tag, S2H->auth_state, S2H->rs_state,
             S2H->auth_gen_ack, S2H->q_ack, S2H->q_req, S2H->rs_prod, S2H->g_hb);
      for (int i = 0; i < R5S2_K_N; i++) if (full || s2.k[i]) printf(" %s=%u", KN[i], s2.k[i]);
      printf("\n%s R5S2 latency us:", tag);
      for (int i = 0; i < R5S2_NLAT; i++) if (full || s2.lat[i].n) pr_lat(LN2[i], &s2.lat[i]);
      pr_lat("vis_g2r", &s2.vis_g2r);
      printf("\n");
    }
  }
  fflush(stdout);
}
static void cons_update(void)
{
  if (fenced || K_FENCE || !REGW) return; /* the keeper's fence */
  if (A4 && A4_REQ && r5s10c_r5_owns(A4)) { n_cons_skip++; return; }
  const uint32_t r = PG->r5_cons;
  if (r == cons_w) return;
  const uint32_t prod = REGW[O_PROD / 4];
  if ((uint32_t)(r - cons_w) > (uint32_t)(prod - cons_w) || (uint32_t)(prod - r) > NR) { /* the R5 claims more than was written */
    n_cons_bad++;
    return;
  }
  REGW[O_CONS / 4] = r;
  __sync_synchronize();
  cons_w = r, n_cons_wr++;
}
static const char *JP = "/dev/shm/ue_ring.json";

/* A thread pinned to --probe-cpu (default 0, the housekeeping core; -1 unpinned, -2 off) runs a 2-ms window every 20
  ms: it stores PING (+1, at most every 200 us; one outstanding), DSB, read-back, stamps t_done, and in between
  spins on the R5's PONG word, stamping the read that first returns a new value and the gap since its previous
  read. Upper bound of the delay = first-seen - t_done (signed: the two sides' counters may differ by an offset,
  which cancels in a2r + r2a). Kept only when the reader's gap <= R5S2_PROBE_GAP_A53 / the R5's <=
  R5S2_PROBE_GAP_R5. */
#define PRB_BIAS 2000            /* histogram bin 0 = -20 us */
#define PRB_NB (PRB_BIAS + 50000) /* .. +480 us (the last bin = overflow) */
static uint32_t PRH[2][PRB_NB], PRL[2][PRB_NB]; /* [0] a2r, [1] r2a: upper / lower bounds, 10-ns bins */
static uint64_t PR_KEPT[2], PR_DISC[2], PR_UNRES[2], PR_WIN;
static int64_t PR_MAX[2] = {INT64_MIN, INT64_MIN};
static volatile int PR_STOP;
static int PR_CPU = 0, PR_PERIOD_MS = 100, PR_CONT = 0; /* a 2-ms window every 100 ms (2 % of one core); stops once done (>= 12 000 each way) unless --probe-cont (the
     --probe-only stage) */
static void prb_add(int d, int64_t up, int64_t lo)
{
  const int64_t bu = up + PRB_BIAS, bl = lo + PRB_BIAS;
  PRH[d][bu < 0 ? 0 : bu >= PRB_NB ? PRB_NB - 1 : bu]++, PRL[d][bl < 0 ? 0 : bl >= PRB_NB ? PRB_NB - 1 : bl]++;
  if (up > PR_MAX[d]) PR_MAX[d] = up;
  PR_KEPT[d]++;
}
static int32_t prb_pct(const uint32_t *hh, double p)
{
  uint64_t tot = 0, acc = 0;
  for (int i = 0; i < PRB_NB; i++) tot += hh[i];
  if (!tot) return 0;
  for (int i = 0; i < PRB_NB; i++) { acc += hh[i]; if ((double)acc >= p * (double)tot) return i - PRB_BIAS; }
  return PRB_NB - 1 - PRB_BIAS;
}
#if defined(__aarch64__)
#define PRB_DSB() __asm__ volatile("dsb sy" ::: "memory")
#else
#define PRB_DSB() __sync_synchronize()
#endif
static void *probe_thread(void *arg)
{
  (void)arg;
  if (PR_CPU >= 0) { cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(PR_CPU, &cs); sched_setaffinity(0, sizeof cs, &cs); }
  volatile uint32_t *ap = (volatile uint32_t *)(SHM + R5S2_AGENT_PROBE_OFF);
  r5s2_hdr_t *h = S2H;
  uint32_t seq = ap[R5S2_AP_PING], last_pong = h->pr_pong;
  while (!PR_STOP) {
    if (!PR_CONT && PR_KEPT[0] >= 12000u && PR_KEPT[1] >= 12000u) break; /* done: no more probe traffic in this run */
    ap[R5S2_AP_ON] = R5S2_PROBE_ON;
    PRB_DSB();
    uint64_t t = r5mb_now(), ta_prev = 0, next_ping = t + 5000u; /* the first ping 50 us in: the R5 has seen ON by then */
    const uint64_t tend = t + 200000u;
    int have_prev = 0;
    struct { uint32_t s; uint64_t td; int on; } pa = {0, 0, 0};
    struct { uint32_t s; uint64_t ts, gap; int on; } pr = {0, 0, 0, 0};
    while (t < tend && !PR_STOP) {
      const uint64_t ta = r5mb_now();
      const uint32_t v = h->pr_pong;
      const uint64_t tb = r5mb_now();
      if (v != last_pong) {
        if (have_prev) { if (pr.on) PR_UNRES[1]++; pr.s = v, pr.ts = tb, pr.gap = tb - ta_prev, pr.on = 1; }
        last_pong = v;
      }
      ta_prev = ta, have_prev = 1, t = tb;
      while (r5mb_now() - ta < 50u) /* <= 1 uncached read per 0.5 us (counter reads only in between) */
        ;
      if (pr.on && h->pr_t2_seq == pr.s) {
        __sync_synchronize();
        const uint64_t td = ((uint64_t)h->pr_t2_hi << 32) | h->pr_t2_lo;
        __sync_synchronize();
        if (h->pr_t2_seq == pr.s) {
          if (pr.gap <= R5S2_PROBE_GAP_A53) prb_add(1, (int64_t)(pr.ts - td), (int64_t)(pr.ts - pr.gap - td));
          else PR_DISC[1]++;
          pr.on = 0;
        }
      }
      if (pa.on && h->pr_seen_seq == pa.s) {
        __sync_synchronize();
        const uint64_t ts = ((uint64_t)h->pr_seen_hi << 32) | h->pr_seen_lo;
        const uint32_t g = h->pr_gap;
        __sync_synchronize();
        if (h->pr_seen_seq == pa.s) {
          if (g <= R5S2_PROBE_GAP_R5) prb_add(0, (int64_t)(ts - pa.td), (int64_t)(ts - g - pa.td));
          else PR_DISC[0]++;
          pa.on = 0;
        }
      }
      if (!pa.on && t >= next_ping) { /* A53 -> R5: store, DSB, read-back, then the stamp (where the glue's wait starts) */
        const uint32_t s = (++seq) & 0x7FFFFFFFu;
        ap[R5S2_AP_PING] = s;
        PRB_DSB();
        (void)ap[R5S2_AP_PING];
        const uint64_t td = r5mb_now();
        pa.s = s, pa.td = td, pa.on = 1, next_ping = td + R5S2_PROBE_PING_TICKS;
        have_prev = 0; /* the ping's own store / DSB is not reader time */
      }
    }
    ap[R5S2_AP_ON] = 0;
    PR_UNRES[0] += (uint64_t)pa.on, PR_UNRES[1] += (uint64_t)pr.on, PR_WIN++;
    const uint64_t n = PR_KEPT[0] < PR_KEPT[1] ? PR_KEPT[0] : PR_KEPT[1];
    ap[R5S2_AP_A2R] = (uint32_t)prb_pct(PRH[0], 0.9999), ap[R5S2_AP_R2A] = (uint32_t)prb_pct(PRH[1], 0.9999);
    ap[R5S2_AP_N] = (uint32_t)n, ap[R5S2_AP_DISC] = (uint32_t)(PR_DISC[0] + PR_DISC[1]);
    __sync_synchronize();
    ap[R5S2_AP_DONE] = n >= R5S2_PROBE_MIN_N;
    usleep(PR_PERIOD_MS > 2 ? (useconds_t)(PR_PERIOD_MS - 2) * 1000u : 0u);
  }
  ap[R5S2_AP_ON] = 0;
  return NULL;
}
/* the TIMING MODE (one explicit switch). Board (default): every timing gate is STRICT (PDSCH slack / late, PDCCH after
  the slot start, sent PDSCH after D_job / PDCCH late, the ms-scale handshake waits). Every functional
   criterion is unchanged. */
static int DESK, WSC = 1;
static long DAEMON_PID;   /* --daemon-pid: the u20 daemon that owns the ring cores; gone = FENCE (a stale hand-over file after a hard
                            daemon kill + another bitstream must never lead to a PL write at 0xA00D0058) */
static int hand_over_same(void)
{
  if (DAEMON_PID && kill((pid_t)DAEMON_PID, 0) && errno == ESRCH) return 0;
  if (json_load(JP)) return 0;
  long long g = -1, on = 0;
  jint(JS, "gen", &g);
  const char *rr = jobj("ring_r");
  if (rr) jint(rr, "rr_on", &on);
  return g == JGEN && on == 1;
}

static void rs_valid(int on) /* the R5 writes ring S only while this says the daemon owning it is alive */
{
  volatile uint32_t *v = (volatile uint32_t *)((uint8_t *)SHM + R5S2_AGENT_VALID_OFF);
  if (!on) { v[0] = 0; __sync_synchronize(); return; }
  const uint64_t t = r5mb_now();
  v[1] = (uint32_t)t, v[2] = (uint32_t)(t >> 32);
  R5MB_WMB();
  v[0] = R5S2_V | (uint32_t)JGEN;
}

/* the KEEPER thread - every 1 ms: the daemon-pid fence, every 10 ms the hand-over fence (tmpfs json), then the ring-S
  validity word and the stamp of r5s10c_a4.h. No printf / file write here (the main thread may hold stdout's lock while its
  write blocks on the SD card); on a fence it revokes both (validity 0, ring-R request 0) and the main thread reports. */
static void *keeper_thread(void *arg)
{
  (void)arg;
  uint64_t tn = mono_ns(), t_chk = tn;
  while (K_RUN) {
    tn += 1000000ull;
    struct timespec ts = {(time_t)(tn / 1000000000ull), (long)(tn % 1000000000ull)};
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
    const uint64_t now = mono_ns();
    if (now > tn && now - tn > K_LATE_MAX) K_LATE_MAX = now - tn;
    if (now > tn + 50000000ull) tn = now; /* after a long stall: no catch-up burst */
    K_TICKS++;
    if (!K_FENCE) {
      if (DAEMON_PID && kill((pid_t)DAEMON_PID, 0) && errno == ESRCH) K_WHY = 1, K_FENCE = 1;
      else if (now >= t_chk) { t_chk = now + 10000000ull; if (!hand_over_same()) K_WHY = 2, K_FENCE = 1; }
      if (K_FENCE && A4) A4->n_fence = A4->n_fence + 1u;
    }
    if (K_FENCE) {
      rs_valid(0);
      if (A4) A4->req = 0;
      __sync_synchronize();
      continue;
    }
    if (s2_rings_ok == 1) rs_valid(1);
    if (A4) r5s10c_live(A4, r5mb_now());
  }
  return NULL;
}

int main(int argc, char **argv)
{
  setvbuf(stdout, NULL, _IOLBF, 0);
  if (argc < 3) { printf("usage: r5s2_agent PA observe|shadow SECS [opts] | PA snap | PA stop\n"); return 2; }
  const char *e;
  if ((e = getenv("R5S_MEM"))) MEMP = e;
  if ((e = getenv("R5S_FILE_BASE"))) FBASE = strtoull(e, NULL, 16);
  const uint64_t pa = strtoull(argv[1], NULL, 16);
  const char *mode = argv[2];
  const int secs = argc > 3 ? atoi(argv[3]) : 0;
  const char *jp = "/dev/shm/ue_ring.json", *rp = NULL;
  int print_s = 10, cpu = 0;
  uint32_t gate_us = 300;
  uint32_t slack_gate_us = 200;
  long ue_pid = 0;
  uint32_t parts = R5S1_P_PDSCH | R5S1_P_PDCCH | R5S1_P_K1, kmin = 1, req = 0;
  const char *ulf = NULL;
  for (int i = 4; i < argc; i++) {
    if (!strcmp(argv[i], "--json") && i + 1 < argc) jp = JP = argv[++i];
    else if (!strcmp(argv[i], "--reclog") && i + 1 < argc) rp = argv[++i];
    else if (!strcmp(argv[i], "--print") && i + 1 < argc) print_s = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--ue-pid") && i + 1 < argc) ue_pid = atol(argv[++i]);
    else if (!strcmp(argv[i], "--cpu") && i + 1 < argc) cpu = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--ready-gate-us") && i + 1 < argc) gate_us = (uint32_t)atoi(argv[++i]);
    else if (!strcmp(argv[i], "--slack-gate-us") && i + 1 < argc) slack_gate_us = (uint32_t)atoi(argv[++i]);
    else if (!strcmp(argv[i], "--daemon-pid") && i + 1 < argc) DAEMON_PID = atol(argv[++i]);
    else if (!strcmp(argv[i], "--probe-cpu") && i + 1 < argc) PR_CPU = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--probe-period-ms") && i + 1 < argc) PR_PERIOD_MS = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--probe-cont")) PR_CONT = 1;
    else if (!strcmp(argv[i], "--parts") && i + 1 < argc) parts = (uint32_t)strtoul(argv[++i], NULL, 0);
    else if (!strcmp(argv[i], "--kmin") && i + 1 < argc) kmin = (uint32_t)atoi(argv[++i]);
    else if (!strcmp(argv[i], "--ulcfg") && i + 1 < argc) ulf = argv[++i];
    else if (!strcmp(argv[i], "--require-parts") && i + 1 < argc) req = (uint32_t)strtoul(argv[++i], NULL, 0); /* the parts that must be judged */
    else if (!strcmp(argv[i], "--desk")) DESK = 1, WSC = 50; /* timing = information (x86 fake board only) */
    else if (!strcmp(argv[i], "--learn")) LEARN = 1; /* the learner forwarding (no TMCFG) */
    else if (!strcmp(argv[i], "--require-ul")) REQ_UL = 1;
    else if (!strcmp(argv[i], "--require-ul2")) REQ_UL2 = 1;
    else if (!strcmp(argv[i], "--no-a4")) A4_WANT = 0;
  }
  if (getenv("R5S3_LEARN") && atoi(getenv("R5S3_LEARN")) == 1) LEARN = 1;
  printf("R5S_TIMING_MODE %s\n", DESK ? "desk (x86: timing criteria printed, never failing; functional criteria strict)" : "board (timing gates strict)");
  if (!parts || parts > 7 || !kmin || kmin > 15 || req > 7) { printf("r5s2_agent: --parts 1..7, --kmin 1..15, --require-parts 0..7\n"); return 2; } /* the argument ranges */
  if (cpu >= 0) { cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(cpu, &cs); sched_setaffinity(0, sizeof cs, &cs); }
  const int wr = strcmp(mode, "snap") != 0;
  if (wr && (!(e = getenv("R5S1_APPROVED_A1")) || strcmp(e, "yes"))) {
    printf("r5s2_agent: REFUSED: '%s' writes (CTL ring, ue_ringw.cons_r) needs a permission: set R5S1_APPROVED_A1=yes\n", mode);
    return 3;
  }
  if (pa & 0x3FFFF) { printf("r5s2_agent: PA %#" PRIx64 " not 256-KiB aligned\n", pa); return 2; }
  SHM = map_pa(pa, R5S1_SHM_BYTES, wr);
  if (!SHM) return 2;
  CTL = (r5c_ctl_t *)SHM, PG = (r5s_page_t *)(SHM + R5S_PAGE_OFF), EH = (r5s1_ext_t *)(SHM + R5S1_EXT_OFF);
  S2H = (r5s2_hdr_t *)(SHM + R5S2_OFF);
  { /* the authority area (read only; the shadow image leaves it zero -> no page, nothing changes) */
    const r5s6_page_t *p6 = (const r5s6_page_t *)(SHM + R5S6_OFF); /* only a 1-MiB carve-out has the area (else no mapping at all) */
    if (p6->magic == R5S6_MAGIC && p6->k[R5S6_K_SHM_LEN] >= R5S6_SHM_BYTES)
      R10 = r10_rst(map_pa(pa + R5S10_AREA_OFF, R5S10_AREA_BYTES, 0));
  }
  if (CTL->magic != R5C_MAGIC || CTL->r5_fw_id != R5S2_FW_ID || PG->magic != R5S_MAGIC || EH->magic != R5S1_MAGIC || S2H->magic != R5S2_MAGIC) {
    printf("r5s2_agent: no ue_r5_s2 page at %#" PRIx64 " (ctl magic %08x fw %04x page magic %08x ext magic %08x)\n", pa, CTL->magic,
           CTL->r5_fw_id, PG->magic, EH->magic);
    return 2;
  }
  const uint32_t hb0 = PG->hb;
  usleep(50000);
  printf("r5s2_agent: page OK at %#" PRIx64 ", R5 hb %u -> %u, mode %u, ring_state %u, ack %u, r5_cons %u, frames %u\n", pa, hb0, PG->hb,
         CTL->cur_mode, PG->ring_state, PG->ack, PG->r5_cons, PG->frames);
  if (!strcmp(mode, "snap")) { report("R5S_SNAP", 1); return 0; }
  if (!strcmp(mode, "stop")) {
    PG->stop_req = R5S_STOP;
    __sync_synchronize();
    for (int i = 0; i < 100 * WSC && PG->ack != R5S_ACK_STOPPED; i++) usleep(10000);
    report("R5S_STOP", 1);
    printf("R5S_VERDICT STOP %s (ack %u, mode %u)\n", PG->ack == R5S_ACK_STOPPED ? "ACKED" : "NO_ACK", PG->ack, CTL->cur_mode);
    return PG->ack == R5S_ACK_STOPPED ? 0 : 1;
  }
  const int plumb = !strcmp(mode, "plumb");
  const uint32_t want = !strcmp(mode, "shadow") ? R5C_MODE_SHADOW : !strcmp(mode, "observe") || plumb ? R5C_MODE_OBSERVE : 99;
  if (want == 99) { printf("r5s2_agent: mode %s?\n", mode); return 2; }
  if (PG->hb == hb0) { printf("r5s2_agent: the R5's heartbeat does not move\n"); return 2; }
  pthread_t prt;
  int pr_run = 0;
  if (PR_CPU >= -1) { /* the store-to-visible probe (its own thread, own line of the page) */
    volatile uint32_t *ap = (volatile uint32_t *)(SHM + R5S2_AGENT_PROBE_OFF);
    ap[R5S2_AP_DONE] = 0, ap[R5S2_AP_N] = 0;
    pr_run = pthread_create(&prt, NULL, probe_thread, NULL) == 0;
    printf("r5s2_agent: store-to-visible probe %s (cpu %d; 2-ms windows every %d ms, %s; a ping at most every 50 us, an R5 store every 100 us)\n",
           pr_run ? "started" : "NOT started", PR_CPU, PR_PERIOD_MS, PR_CONT ? "the whole run" : "until 12 000 samples each way");
  }
  /* ---- the hand-over file: ring R on, approved, its geometry */
  if (json_load(jp)) { printf("r5s2_agent: REFUSED: no hand-over file %s (u20 daemon not up?)\n", jp); return 3; }
  if (DAEMON_PID && kill((pid_t)DAEMON_PID, 0) && errno == ESRCH) { printf("r5s2_agent: REFUSED: the daemon pid %ld is gone\n", DAEMON_PID); return 3; }
  long long on = 0, nl = 0, sl = 0, ds = 0, cls = 0, bw = 0, op = 0, oc = 0;
  jint(JS, "gen", &JGEN);
  const char *rr = jobj("ring_r"), *bs = jobj("bases"), *rg = jobj("regs");
  if (!rr || jint(rr, "rr_on", &on) || on != 1 || jint(rr, "rr_n_log2", &nl) || jint(rr, "rr_slots", &sl) || jint(rr, "rr_desc", &ds)) {
    printf("r5s2_agent: REFUSED: ring R is not on in %s (daemon without A1 / flag file)\n", jp);
    return 3;
  }
  jint(rr, "rr_cls", &cls);
  if (!bs || jint(bs, "ue_ringw", &bw)) { printf("r5s2_agent: no ue_ringw base in %s\n", jp); return 3; }
  const char *rgw = rg ? strstr(rg, "\"ue_ringw\"") : NULL;
  if (rgw && !jint(rgw, "prod_r", &op) && !jint(rgw, "cons_r", &oc)) O_PROD = (uint32_t)op, O_CONS = (uint32_t)oc;
  if (O_PROD != 0xA8 || O_CONS != 0x58) { printf("r5s2_agent: REFUSED: register offsets prod_r %#x cons_r %#x are not ue_ringw 1.0's\n", O_PROD, O_CONS); return 3; }
  NR = 1u << nl;
  REGW = map_pa((uint64_t)bw, 0x1000, 1);
  const volatile uint32_t *RD = map_pa((uint64_t)ds, NR * 16u < 4096 ? 4096 : NR * 16u, 0);
  if (!REGW || !RD) return 2;
  rlf_t RL;
  memset(&RL, 0, sizeof RL);
  int have_rl = 0;
  if (rp) {
    if (rlf_open(&RL, rp)) { if (want == R5C_MODE_SHADOW) { printf("r5s2_agent: REFUSED: shadow needs the RECLOG file %s\n", rp); return 3; } }
    else have_rl = 1;
  } else if (want == R5C_MODE_SHADOW) { printf("r5s2_agent: REFUSED: shadow needs --reclog\n"); return 3; }
  signal(SIGINT, on_sig), signal(SIGTERM, on_sig);
  r5mb_tx_attach(&CTX, SHM + R5C_OFF_CTL_A2R);
  r5mb_rx_attach(&SRX, SHM + R5C_OFF_SHD_R2A);
  r5mb_tx_attach(&CTX2, SHM + R5S1_CTL2_OFF);
  r5mb_rx_attach(&SRX2, SHM + R5S1_SHD2_OFF);
  r5s1_pcmp_init(&PCMP);
  r5s1_k1cmp_init(&KCMP);
  r5s1_pcl_init(&PCL, calloc(1, r5c_pc_state_size()));
  r5mb_lat_init(&L_PCL), r5mb_lat_init(&L_K1L);
  EH->parts_on = parts | R5S1_P_PDSCH, EH->k1_kmin = kmin;
  tma_init(&TMA, !LEARN);
  TMA.pg = SHM ? (const volatile r5s3_page_t *)(SHM + R5S3_OFF) : NULL; /* the R5's r5s3 page (the re-forward check on refreshes) */
  ula_init(&ULA);
  ula2_init(&ULA2);
  printf("r5s3_agent: PDCCH templates %s\n", TMA.on ? "COMPUTED by the R5 (RL_T_TMCFG forwarded, learner = guard only)" : "LEARNED (--learn: the S2 forwarding)");
  if (!TMA.on && have_rl && RL.pc_last_have && r5s1_pcl_snap(&PCL, RL.pc_last)) pc_pend = 1; /* the snapshot in force when we attached */
  if (TMA.on && have_rl && RL.tm_last_have) tma_rec_inforce(&TMA, RL.tm_last, sizeof(rl_tmcfg_t)); /* the generation in force; act NOW */
  if (!(have_rl && RL.ul_have) && ulf) { /* no RL_T_ULCFG in the RECLOG: a given configuration */
    FILE *uf = fopen(ulf, "rb");
    if (uf && fread(&RL.ul, sizeof RL.ul, 1, uf) == 1) RL.ul_have = 1, RL.ul_pending = 1;
    if (uf) fclose(uf);
  }
  r5s_cmp_init(&CMP, 0);
  r5mb_lat_init(&L_R2A), r5mb_lat_init(&L_SHD), r5mb_lat_init(&L_A53), r5mb_lat_init(&L_R5);
  { const uint64_t a = r5mb_now(), m = mono_ns(), b = r5mb_now(); OFF_SC = (int64_t)((a + b) / 2) - (int64_t)(m / 10u); }
  PG->agent_pid = (uint32_t)getpid();
  /* ---- attach ring R: the R5 starts at prod_r (the backlog is skipped), cons_r = prod_r */
  const uint32_t P = REGW[O_PROD / 4];
  r5s_ringr_cfg_t rc = {(uint32_t)sl, (uint32_t)ds, (uint32_t)nl, P, 0, 0, (uint32_t)JGEN, (uint32_t)cls};
  if (P) rc.seq_prev = RD[((P - 1u) & (NR - 1u)) * 4u + 1u], rc.have_seq = 1;
  REGW[O_CONS / 4] = P;
  __sync_synchronize();
  cons_w = P;
  void *b = r5mb_tx_claim(&CTX);
  if (!b) { printf("r5s2_agent: CTL ring full at attach\n"); return 2; }
  memcpy(b, &rc, sizeof rc);
  r5mb_tx_post(&CTX, R5S_T_RINGR, sizeof rc, 0);
#ifndef R5S3B_OLD_ATTACH
  /* The R5's poll drains the CTL ring, THEN reads mode_gen, and refuses any mode while ring R is not set up (ring_ok 0
    -> OFF, acked). Posting RINGR and bumping mode_gen back to back lets the R5 read the CTL ring's prod BEFORE the
    post and mode_gen AFTER the bump: it acks the request as OFF and sets ring R up one poll later. So: the mode
    request only once the R5 has TAKEN RINGR (CTL cons past it) and set ring R up (ring_state OK); ringr_setup runs
    inside the same ctl_drain, before that poll's mode check, so from here the request can only meet ring_ok 1. */
  {
    const uint32_t p_rr = CTX.p;
    int taken = 0, i;
    for (i = 0; i < 100 * WSC; i++) {
      if ((int32_t)(CTX.h->cons - p_rr) >= 0) {
        R5MB_RMB(); /* cons before ring_state (the R5 stores ring_state after it took the box) */
        if (PG->ring_state == R5S_RS_OK) { taken = 1; break; }
      }
      usleep(2000);
    }
    if (!taken) {
      printf("r5s2_agent: ring R configuration NOT taken by the R5 in %d ms: CTL prod %u cons %u (RINGR at %u), ring_state %u, mode %u\n",
             2 * i, CTX.h->prod, CTX.h->cons, p_rr, PG->ring_state, CTL->cur_mode);
      printf("R5S_VERDICT ATTACH FAIL (the R5 did not set ring R up: ring_state %u)\n", PG->ring_state);
      return 1;
    }
    printf("r5s3_agent: RINGR taken by the R5 after ~%d ms (CTL cons %u, ring_state %u): now the mode request\n", 2 * i, CTX.h->cons, PG->ring_state);
  }
#endif
  CTL->want_mode = want;
  R5MB_WMB();
  const uint32_t mg = CTL->mode_gen + 1;
  CTL->mode_gen = mg;
  for (int i = 0; i < 100 * WSC && CTL->mode_gen_ack != mg; i++) usleep(2000);
  R5MB_RMB(); /* mode_gen_ack before cur_mode (the R5 writes cur_mode, a barrier, then the ack; the A53 reads them in that order) */
  const uint32_t ack_ok = CTL->mode_gen_ack == mg, cm = CTL->cur_mode;
  printf("r5s2_agent: ring R %u x 8 KiB at %#llx (desc %#llx), gen %lld, cls_r %#llx; attached at prod_r %u (seq_prev %u); mode %s -> R5 %u "
         "(ack %s), ring_state %u\n", NR, sl, ds, JGEN, cls, P, rc.seq_prev, mode, cm, ack_ok ? "yes" : "NO",
         PG->ring_state);
  if (!ack_ok || cm != want) {
    usleep(20000); /* the state 20 ms later tells a stale read (mode now = want) from a refusal (mode still OFF) */
    R5MB_RMB();
    printf("r5s2_agent: 20 ms later: mode %u, ack %u (request %u), ring_state %u, CTL prod %u cons %u\n", CTL->cur_mode, CTL->mode_gen_ack, mg,
           PG->ring_state, CTX.h->prod, CTX.h->cons);
    printf("R5S_VERDICT ATTACH FAIL (the R5 did not take the mode)\n");
    return 1;
  }
  { /* ring S (ue_ringr ring R) -> R5S2_T_RINGS on CTL2 */
    long long rs_on = 0, rnl = 0, rbuf = 0, rbl = 0, rsl = 0, rds = 0, br = 0, nla = 0, ras = 0;
    const char *ph = jobj("phys");
    if (rr && !jint(rr, "rs_on", &rs_on) && rs_on == 1 && !jint(rr, "rs_n_log2", &rnl) && !jint(rr, "rs_buf", &rbuf) && !jint(rr, "rs_buf_log2", &rbl)
        && !jint(rr, "rs_slots", &rsl) && !jint(rr, "rs_desc", &rds) && bs && !jint(bs, "ue_ringr", &br) && !jint(JS, "n_log2_s2b", &nla)
        && ph && !jint(ph, "r_slots", &ras) && (br == 0xA00E0000ll || getenv("R5S_MEM"))) { /* the board's ue_ringr */
      const volatile uint32_t *RR = map_pa((uint64_t)br, 0x1000, 0); /* READ-ONLY: the agent never writes ue_ringr */
      RRG = RR;
      const uint8_t *RA = RR ? (const uint8_t *)map_pa((uint64_t)ras, (1u << nla) * 8192u, 0) : NULL;
      r5s2_rings_cfg_t c;
      memset(&c, 0, sizeof c);
      int ok = RR && RA;
      if (ok) {
        const uint32_t prod_r = RR[0x58 / 4], cons_r = RR[0x78 / 4], prod_a = RR[0x50 / 4];
        const uint8_t *f = RA + (size_t)((prod_a - 1u) & ((1u << nla) - 1u)) * 8192u;
        ok = prod_r == cons_r && prod_a != 0 && f[12] == 0x08 && f[13] == 0x00 && f[23] == 17 && f[42] == 0x55 && f[43] == 0x51;
        printf("r5s2_agent: ring S %u x 8 KiB at %#llx (desc %#llx, buffer %#llx / 2^%lld); ue_ringr prod_r %u cons_r %u prod_a %u; header %s\n",
               1u << rnl, rsl, rds, rbuf, rbl, prod_r, cons_r, prod_a, ok ? "copied from the A53's newest ring-A frame" : "NOT usable");
        c.slots_pa = (uint32_t)rsl, c.desc_pa = (uint32_t)rds, c.buf_pa = (uint32_t)rbuf, c.buf_log2 = (uint32_t)rbl, c.n_log2 = (uint32_t)rnl;
        c.p0 = cons_r, c.json_gen = (uint32_t)JGEN;
        rr0_frames = RR[0x98 / 4], rr0_bad = RR[0xB8 / 4], rr0_gap = RR[0xD8 / 4], rr_p0 = cons_r; /* baseline */
        memcpy(c.hdr, (const void *)f, 42);
      }
      void *b2 = ok ? r5mb_tx_claim(&CTX2) : NULL;
      if (b2) {
        rs_valid(1);
        memcpy(b2, &c, sizeof c);
        r5mb_tx_post(&CTX2, R5S2_T_RINGS, sizeof c, 0);
        for (int i = 0; i < 100 * WSC && S2H->rs_state == 0; i++) usleep(2000);
      }
      s2_rings_ok = S2H->rs_state == 1;
      printf("r5s2_agent: ring S -> R5 rs_state %u (%s)\n", S2H->rs_state, s2_rings_ok ? "ready: the glue's window decides" : "REFUSED");
    } else
      printf("r5s2_agent: no ring S in the hand-over (the daemon gives no permission): the R5 can send nothing\n");
  }
  /* the keeper (from here on it owns the fences + the ring-S validity) and the ring-R index request (after the hand-over file's
    last use by this thread: the keeper re-reads it into the same buffer) */
  pthread_t kt;
  A4 = r5s10c_a4(SHM);
  K_RUN = 1;
  K_ON = pthread_create(&kt, NULL, keeper_thread, NULL) == 0;
  if (!K_ON) K_RUN = 0;
  if (A4_WANT && K_ON && r5s10c_r5_can(A4)) {
    r5s10c_live(A4, r5mb_now());
    R5MB_WMB();
    A4->req = r5s10c_req_word((uint32_t)JGEN);
    A4_REQ = 1;
    int i;
    for (i = 0; i < 100 * WSC && A4->ack != A4->req; i++) usleep(1000);
    printf("r5s10c_agent: A4: the R5 writes ue_ringw.cons_r itself: req %08x, ack %08x after ~%d ms (%s); the agent relays only "
           "while the R5 is not the writer; keeper thread on (1 ms: daemon pid, ring-S validity, A4 stamp; 10 ms: hand-over)\n",
           A4->req, A4->ack, i, A4->ack == A4->req ? "TAKEN" : "not yet: the agent relays meanwhile");
  } else
    printf("r5s10c_agent: A4 OFF (%s): the agent relays ue_ringw.cons_r; keeper thread %s\n",
           !A4_WANT ? "--no-a4" : !K_ON ? "no keeper thread" : "the R5 image has no A4 (no magic)", K_ON ? "on" : "NOT started (main-loop fences)");
  fflush(stdout);
  /* ---- the loop: 1 ms */
  const uint64_t t0 = mono_ns();
  uint64_t t_next = t0, t_print = t0 + (uint64_t)print_s * 1000000000ull, t_chk = t0, t_rl = t0;
  uint32_t vis_seq = 0, r2a_seen = PG->vis_r2a_seq, tick = 0;
  int end = 0;
  while (!end) {
    t_next += 1000000ull;
    struct timespec ts = {(time_t)(t_next / 1000000000ull), (long)(t_next % 1000000000ull)};
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
    const uint64_t now = mono_ns();
    tick++;
    CTL->a53_hb = tick, PG->agent_hb = tick;
    /* the daemon (the ring-S buffer's owner) checked EVERY tick; the validity word follows it */
    if (K_ON) { /* the keeper checks + revokes; this thread reports */
      if (K_FENCE && !fenced) {
        rs_valid(0);
        if (K_WHY == 1) printf("r5s2_agent: FENCE: the u20 daemon (pid %ld) is gone: ring S invalid for the R5, no more register writes\n", DAEMON_PID);
        else printf("r5s2_agent: FENCE: the ring hand-over changed / ring R off (daemon restart, STOP, overlay load): no more register writes\n");
        fenced = 1, end = 1;
      }
    } else if (DAEMON_PID && kill((pid_t)DAEMON_PID, 0) && errno == ESRCH) {
      rs_valid(0);
      if (!fenced) printf("r5s2_agent: FENCE: the u20 daemon (pid %ld) is gone: ring S invalid for the R5, no more register writes\n", DAEMON_PID);
      fenced = 1, end = 1;
    } else if (s2_rings_ok == 1 && !fenced)
      rs_valid(1);
    cons_update();
    for (;;) { /* SHADOW posts */
      r5mb_msg_hdr_t h;
      r5s_shd_t s;
      const int n = r5mb_rx_take(&SRX, &h, &s, sizeof s);
      if (n == -1) break;
      if (n != (int)sizeof s || h.type != R5C_T_PDSCH_SHADOW) continue;
      r5s_cmp_r5(&CMP, &s);
      if (s.have_T && s.nw) r5mb_lat_add(&L_R5, r5s_u64(s.t_T_lo, s.t_T_hi), r5s_u64(s.t_built_lo, s.t_built_hi));
    }
    L_SHD = SRX.lat;
    for (;;) { /* SHD2: the PDCCH and K1 posts */
      r5mb_msg_hdr_t h;
      uint32_t b[128];
      const int n = r5mb_rx_take(&SRX2, &h, b, sizeof b);
      if (n == -1) break;
      if (h.type == R5C_T_PDCCH_SHADOW && n == (int)sizeof(r5s1_pc_shd_t)) {
        const r5s1_pc_shd_t *pp = (const r5s1_pc_shd_t *)b;
        r5s1_pcmp_r5(&PCMP, pp), n_pc_post++;
        if (pp->is.nw > 0) r5mb_lat_add(&L_PCL, 0, (uint64_t)(pp->lead_us > 0 ? pp->lead_us : 0) * R5MB_TICKS_PER_US);
      } else if (h.type == R5C_T_K1_SHADOW && n == (int)sizeof(r5s1_k1_shd_t)) {
        const r5s1_k1_shd_t *kk = (const r5s1_k1_shd_t *)b;
        r5s1_k1cmp_r5(&KCMP, kk), n_k1_post++;
        r5mb_lat_add(&L_K1L, 0, (uint64_t)(kk->lead_us > 0 ? kk->lead_us : 0) * R5MB_TICKS_PER_US);
      }
      if (h.type == R5C_T_PUSCH_SHADOW && n == (int)sizeof(r5u_pusch_shd_t))
        ula_r5(&ULA, b);
      if (h.type == R5C_T_UL2_SHADOW && n == (int)sizeof(r5s6_shd_t))
        ula2_r5(&ULA2, b);
    }
    if (now >= t_chk) { /* 10 ms: fence checks + the visibility stamps */
      t_chk = now + 10000000ull;
      if (!K_ON && !hand_over_same()) { rs_valid(0); fenced = 1; printf("r5s2_agent: FENCE: the ring hand-over changed / ring R off (daemon restart, STOP, overlay load): no more register writes\n"); end = 1; }
      if (ue_pid && kill((pid_t)ue_pid, 0) && errno == ESRCH) { printf("r5s2_agent: the UE (pid %ld) has exited\n", ue_pid); end = 1; }
      if (!access("/dev/shm/r5s_stop", F_OK)) { printf("r5s2_agent: /dev/shm/r5s_stop\n"); end = 1; }
      const uint64_t tv = r5mb_now();
      PG->vis_a2r_t_lo = (uint32_t)tv, PG->vis_a2r_t_hi = (uint32_t)(tv >> 32);
      R5MB_WMB();
      PG->vis_a2r_seq = ++vis_seq;
      const uint32_t rs = PG->vis_r2a_seq;
      if (rs != r2a_seen) { R5MB_RMB(); r2a_seen = rs; r5mb_lat_add(&L_R2A, r5s_u64(PG->vis_r2a_t_lo, PG->vis_r2a_t_hi), r5mb_now()); }
    }
    if (have_rl && now >= t_rl) { /* 20 ms: the RECLOG file */
      t_rl = now + 20000000ull;
      for (int k = 0; k < 4000; k++) {
        rl_hdr_t h;
        if (rl_at(&RL, RL.pos, &h) || (RL.have_seq && (int32_t)(h.seq - RL.seq) <= 0)) {
          rl_hdr_t h2; /* the writer wrapped to the start? */
          if (!rl_at(&RL, RL.fhdr, &h2) && RL.have_seq && (int32_t)(h2.seq - RL.seq) > 0 && RL.pos != (long)RL.fhdr) { RL.pos = RL.fhdr, RL.n_wrap++; continue; }
          break;
        }
        if (RL.have_seq && h.seq != RL.seq + 1u) RL.n_gap++;
        RL.seq = h.seq, RL.have_seq = 1, RL.pos += h.len, RL.n_rec++;
        const uint32_t a20 = (uint32_t)(h.frame & 1023) * 20u + h.slot;
        ula2_now(&ULA2, a20);
        if (h.type == RL_T_CFG) { memcpy(&RL.cfg, RB, sizeof RL.cfg); RL.cfg_pending = 1; RL.n_cfg++; }
        else if (h.type == RL_T_DL) {
          const rl_dl_t *d = (const rl_dl_t *)RB;
          r5s_cmp_dl(&CMP, a20, d->cfg_gen, d->n_cw, h.t_us);
          const uint32_t i = a20 % R5S_CMP_N;
          if (CMP.e[i].have_r5 && CMP.e[i].r5.have_T && d->n_cw)
            r5mb_lat_add(&L_A53, r5s_u64(CMP.e[i].r5.t_T_lo, CMP.e[i].r5.t_T_hi), (uint64_t)((int64_t)h.t_us * 100 + OFF_SC));
          RL.n_dl++;
        } else if (h.type == RL_T_JOB) { rl_job_t J; memcpy(&J, RB, sizeof J); r5s_cmp_job(&CMP, a20, &J); RL.n_job++; }
        else if (h.type == RL_T_TMCFG) { if (TMA.on) tma_rec(&TMA, RB, h.len - (uint32_t)sizeof h, a20); }
        else if (h.type == RL_T_PCCFG && h.len - sizeof h == sizeof(r5c_pccfg_t)) { if (!TMA.on && r5s1_pcl_snap(&PCL, RB)) pc_pend = 1; RL.n_pccfg++; }
        else if (h.type == RL_T_PDCCH) {
          r5s1_pcref_t ref;
          const int ch = TMA.on ? (tma_pdcch(&TMA, h.frame & 1023, h.slot, RB, h.len - (uint32_t)sizeof h, &ref) < 0 ? -1 : 0)
                                : r5s1_pcl_slot(&PCL, h.frame & 1023, h.slot, RB, h.len - (uint32_t)sizeof h, &ref);
          if (ch < 0) RL.n_pc_bad++;
          else { r5s1_pcmp_a53(&PCMP, &ref); if (ch == 1) pc_pend = 1; }
          RL.n_pc++;
        } else if (h.type == RL_T_ULCFG && h.len - sizeof h == sizeof(r5c_ulcfg_t)) {
          memcpy(&RL.ul, RB, sizeof RL.ul), RL.ul_have = 1, RL.n_ulcfg++;
          if (RL.ul.csum != RL.ul_csum_pub) RL.ul_pending = 1;
        } else if (h.type == RL_T_PUCCH && h.len - sizeof h == sizeof(rl_pucch_t)) {
          rl_pucch_t pu;
          memcpy(&pu, RB, sizeof pu);
          r5s1_k1cmp_a53(&KCMP, a20, &pu), RL.n_pucch++;
        }
        if (h.type == RL_T_UL1CFG && h.len - sizeof h == sizeof(r5c_ul1cfg_t)) ula_cfg(&ULA, RB);
        if (h.type == RL_T_ULJOB && h.len - sizeof h == sizeof(rl_uljob_t)) ula_job(&ULA, a20, RB);
        if (h.type == RL_T_ULJOB && h.len - sizeof h == sizeof(rl_uljob_t)) { rl_uljob_t j2; memcpy(&j2, RB, sizeof j2); ula2_job(&ULA2, a20, &j2); }
        RL.a20_newest = a20;
      }
      r5s1_pcmp_age(&PCMP, RL.a20_newest);
      r5s1_k1cmp_age(&KCMP, RL.a20_newest);
      if (RL.cfg_pending && !r5c_cfg_publish(&CTX, &RL.cfg, CTL->r5_abs)) RL.cfg_pending = 0; /* full CTL: retried next time */
    }
    { /* CTL2: a pending PDCCH generation / UL configuration (retried while CTL2 is full) */
      if (pc_pend && (parts & R5S1_P_PDCCH) && !r5s1_publish_pc(&CTX2, &PCL.pub, CTL->r5_abs + 1u)) pc_pend = 0, n_pc_pub++;
      if (TMA.on && (parts & R5S1_P_PDCCH)) (void)tma_forward(&TMA, &CTX2); /* the newest generation (retried when CTL2 is full) */
      ula_forward(&ULA, &CTX2, CTL->r5_abs);
      if (RL.ul_pending && RL.ul_have && (parts & R5S1_P_K1) && !r5s1_publish_ul(&CTX2, &RL.ul, CTL->r5_abs + 1u))
        RL.ul_pending = 0, RL.ul_csum_pub = RL.ul.csum, n_ul_pub++;
    }
    const int s5_pr = now >= t_print;
    if (now >= t_print) { t_print += (uint64_t)print_s * 1000000000ull; report("R5S_LIVE", 0); }
    if (s5_pr) {
      const r5s5_page_t *p5 = (const r5s5_page_t *)(SHM + R5S5_OFF);
      printf("R5S5_LIVE ul: cfg rec %llu fwd %llu, TA fwd %llu; R5 records %llu, A53 jobs %llu: equal %llu OTHER %llu ta_lag %llu mixed %llu "
             "stale %llu r5_refused %llu a53_only %llu r5_only %llu; slack min %d us (<200 %llu, <0 %llu); page ocm %u applied %u posted %u full %u nocfg %u\n",
             (unsigned long long)ULA.n_cfg_rec, (unsigned long long)ULA.n_cfg_pub, (unsigned long long)ULA.n_ta_pub, (unsigned long long)ULA.n_r5,
             (unsigned long long)ULA.n_a53, (unsigned long long)ULA.cls[R5U_C_EQUAL], (unsigned long long)ULA.cls[R5U_C_OTHER],
             (unsigned long long)ULA.cls[R5U_C_TA_LAG], (unsigned long long)ULA.cls[R5U_C_MIXED], (unsigned long long)ULA.cls[R5U_C_STALE],
             (unsigned long long)ULA.cls[R5U_C_R5_REFUSED], (unsigned long long)ULA.n_a53_only, (unsigned long long)ULA.n_r5_only,
             ULA.n_slack ? ULA.slack_min : 0, (unsigned long long)ULA.n_slack_lt200, (unsigned long long)ULA.n_slack_neg,
             p5->magic == R5S5_MAGIC ? p5->k[R5S5_K_OCM] : 99u, p5->k[R5S5_K_APPLIED], p5->k[R5S5_K_POSTED], p5->k[R5S5_K_SHD2_FULL], p5->k[R5S5_K_NOCFG]);
      const r5s6_page_t *p6 = (const r5s6_page_t *)(SHM + R5S6_OFF);
      printf("R5S6_LIVE ul2: R5 records %llu, A53 PUSCH jobs %llu: equal %llu OTHER %llu r5_nodata %llu ndi_diff %llu skip_nopull %llu skip_putfail %llu "
             "a53_only %llu; page state %u grants %u pulls %u packed %u leftover %u defer %u block_max %u us ul_frames_written %u\n",
             (unsigned long long)ULA2.n_r5, (unsigned long long)ULA2.n_a53_tb, (unsigned long long)ULA2.cls[U2_EQ], (unsigned long long)ULA2.cls[U2_OTHER],
             (unsigned long long)ULA2.cls[U2_NODATA], (unsigned long long)ULA2.cls[U2_NDI], (unsigned long long)ULA2.cls[U2_SK_NOPULL],
             (unsigned long long)ULA2.cls[U2_SK_PUT], (unsigned long long)ULA2.n_a53_only, p6->magic == R5S6_MAGIC ? p6->k[R5S6_K_STATE] : 99u,
             p6->k[R5S6_K_GRANTS], p6->k[R5S6_K_PULLS], p6->k[R5S6_K_PACKED], p6->k[R5S6_K_LEFTOVER], p6->k[R5S6_K_DEFER],
             p6->k[R5S6_K_BLOCK_MAX_TICKS] / 100u, p6->k[R5S6_K_UL_FRAMES_WRITTEN]);
      if (R10) r10f_live(R10); /* the DTX ledger + the step costs, every report */
    }
    if (secs > 0 && now - t0 >= (uint64_t)secs * 1000000000ull) end = 1;
    if (g_stop) end = 1;
  }
  /* ---- the end: ring S invalid first (the R5 sends nothing more), then the R5 back to OFF (it stops reading ring R), last cons_r,
     final report */
  if (K_ON) { K_RUN = 0; pthread_join(kt, NULL); } /* no keeper stamp / validity from here on */
  uint32_t a4_ack_end = 0; int a4_back = 1;
  if (A4 && A4_REQ) { /* hand cons_r back (the R5 stops, acks 0), then this thread's last relay below */
    a4_ack_end = A4->ack;
    A4->req = 0;
    __sync_synchronize();
    int i;
    for (i = 0; i < 50 * WSC && A4->ack != 0; i++) usleep(1000);
    a4_back = A4->ack == 0;
    printf("r5s10c_agent: A4 handed back: ack %08x after ~%d ms (%s)\n", A4->ack, i, a4_back ? "the agent writes the last cons_r" : "NO ACK: the agent does not write");
    if (!a4_back) fenced = 1; /* never two writers */
    A4_REQ = 0;
  }
  rs_valid(0);
  if (pr_run) { PR_STOP = 1; pthread_join(prt, NULL); pr_run = 0; }
  usleep(5000);
  CTL->want_mode = R5C_MODE_OFF;
  R5MB_WMB();
  CTL->mode_gen = CTL->mode_gen + 1;
  for (int i = 0; i < 50 * WSC && CTL->cur_mode != R5C_MODE_OFF; i++) usleep(2000);
  cons_update();
  r5s_cmp_flush(&CMP);
  /* the SHD2 posts still in the ring, then close every open slot */
  for (;;) {
    r5mb_msg_hdr_t h;
    uint32_t b[128];
    const int n = r5mb_rx_take(&SRX2, &h, b, sizeof b);
    if (n == -1) break;
    if (h.type == R5C_T_PDCCH_SHADOW && n == (int)sizeof(r5s1_pc_shd_t)) r5s1_pcmp_r5(&PCMP, (const r5s1_pc_shd_t *)b);
    else if (h.type == R5C_T_K1_SHADOW && n == (int)sizeof(r5s1_k1_shd_t)) r5s1_k1cmp_r5(&KCMP, (const r5s1_k1_shd_t *)b);
    else if (h.type == R5C_T_PUSCH_SHADOW && n == (int)sizeof(r5u_pusch_shd_t)) ula_r5(&ULA, b);
    else if (h.type == R5C_T_UL2_SHADOW && n == (int)sizeof(r5s6_shd_t)) ula2_r5(&ULA2, b);
  }
  r5s1_pcmp_flush(&PCMP);
  r5s1_k1cmp_flush(&KCMP);
  if (have_rl) printf("R5S1_RECLOG PDCCH %llu (bad %llu) PCCFG %llu ULCFG %llu PUCCH %llu\n", (unsigned long long)RL.n_pc,
                      (unsigned long long)RL.n_pc_bad, (unsigned long long)RL.n_pccfg, (unsigned long long)RL.n_ulcfg, (unsigned long long)RL.n_pucch);
  if (have_rl) printf("R5S_RECLOG records %llu (DL %llu JOB %llu CFG %llu), seq gaps %llu, wraps %llu\n", (unsigned long long)RL.n_rec,
                      (unsigned long long)RL.n_dl, (unsigned long long)RL.n_job, (unsigned long long)RL.n_cfg, (unsigned long long)RL.n_gap,
                      (unsigned long long)RL.n_wrap);
  report("R5S_FINAL", 1);
  r5s_stats_t st;
  if (plumb && !import_stats(&st)) {
    const uint32_t creg = fenced ? 0xFFFFFFFFu : REGW[O_CONS / 4], prod = fenced ? 0 : REGW[O_PROD / 4];
    const int ok = !st.k[R5S_K_GAPS] && !st.k[R5S_K_LOST] && !st.k[R5S_K_BAD_FRAME] && !st.k[R5S_K_DESC_RETRY] && !n_cons_bad && !fenced &&
                   creg == PG->r5_cons && prod == PG->r5_cons && !PG->fault[0] && CTL->cur_mode == R5C_MODE_OFF && !st.lat[R5S_L_VIS_A2R].n_neg &&
                   st.lat[R5S_L_VIS_A2R].n > 0;
    printf("R5S_VERDICT PLUMB %s: R5 frames %u (other_type %u, ticks %u, dci_pkts %u), gaps %u lost %u bad %u desc_retry %u start_lost %u; "
           "ue_ringw cons_r %u = prod_r %u = R5 r5_cons %u; cons_r writes %u refused %u; fault %08x; R5 mode now %u (OFF expected); "
           "visibility A53->R5 n %u max %.1f us, R5->A53 max %.1f us\n", ok ? "PASS" : "FAIL", st.k[R5S_K_FRAMES], st.k[R5S_K_OTHER_TYPE],
           st.k[R5S_K_TICKS], st.k[R5S_K_DCI_PKTS], st.k[R5S_K_GAPS], st.k[R5S_K_LOST], st.k[R5S_K_BAD_FRAME], st.k[R5S_K_DESC_RETRY],
           st.k[R5S_K_START_LOST], creg, prod, PG->r5_cons, n_cons_wr, n_cons_bad, PG->fault[0], CTL->cur_mode, st.lat[R5S_L_VIS_A2R].n,
           st.lat[R5S_L_VIS_A2R].max_t / (double)R5MB_TICKS_PER_US, L_R2A.max_t / (double)R5MB_TICKS_PER_US);
    return ok ? 0 : 1;
  }
  if (!import_stats(&st)) {
    const int s0 = !st.k[R5S_K_GAPS] && !st.k[R5S_K_LOST] && !st.k[R5S_K_BAD_FRAME] && st.k[R5S_K_TICKS] > 0 && st.lat[R5S_L_DCI].n > 0 &&
                   !st.lat[R5S_L_DCI].n_neg && !st.lat[R5S_L_VIS_A2R].n_neg && !n_cons_bad;
    printf("R5S_VERDICT S0 %s: ring R gaps %u lost %u bad %u, ticks %u, DCI groups with T(n) %u (p50 %u us, p99.9 %u us), clock n_neg %u/%u, "
           "cons_r refused %u, R5 mode now %u\n", s0 ? "PASS" : "FAIL", st.k[R5S_K_GAPS], st.k[R5S_K_LOST], st.k[R5S_K_BAD_FRAME], st.k[R5S_K_TICKS],
           st.lat[R5S_L_DCI].n, pct(&st.lat[R5S_L_DCI], 500), pct(&st.lat[R5S_L_DCI], 999), st.lat[R5S_L_DCI].n_neg,
           st.lat[R5S_L_VIS_A2R].n_neg, n_cons_bad, CTL->cur_mode);
    if (A4) {
      const int can = r5s10c_r5_can(A4), asked = A4_WANT && K_ON && can;
      const int ok4 = asked && A4->n_take >= 1 && A4->n_wr > 0 && n_cons_skip > 0 && A4->n_wr_quiesced == 0 && a4_back; /* the end's owner:
                      information (the stage's quiesce comes before the agent's end and closes the gate: why 4) */
      printf("R5S_VERDICT A4 %s: %s; R5 cons_r writes %u (last %u, = r5_cons %u), closed %u, take %u give %u (last why %u), after a quiesce %u; "
             "R5 owner at the agent's end %s, handed back %s; agent relay writes %u (skipped while the R5 wrote %u); keeper ticks %llu late_max %.1f ms; "
             "ring R gaps %u lost %u\n", !asked ? "OFF" : ok4 ? "PASS" : "FAIL",
             !A4_WANT ? "--no-a4 (the agent relayed)" : !K_ON ? "no keeper" : !can ? "the image has no A4" : "the R5 wrote ue_ringw.cons_r",
             A4->n_wr, A4->last, PG->r5_cons, A4->n_closed, A4->n_take, A4->n_give, A4->why, A4->n_wr_quiesced, a4_ack_end ? "yes" : "NO",
             a4_back ? "yes" : "NO", n_cons_wr, n_cons_skip, (unsigned long long)K_TICKS, K_LATE_MAX / 1e6, st.k[R5S_K_GAPS], st.k[R5S_K_LOST]);
    }
    if (want == R5C_MODE_SHADOW) {
      const uint32_t p999 = pct(&st.lat[R5S_L_READY], 999);
      /* the PDSCH timing gate against the real fabric deadline D_job = T(n) + 1.3 ms. The slack histogram (job built ->
        T(n) + D_job; n_neg = after the deadline) has exact 1-us bins below 256 us: count the jobs with slack < the
        gate */
      const r5mb_lat_t *sl = &st.lat[R5S_L_SLACK];
      uint64_t below = sl->n_neg;
      for (uint32_t b = 0; b < slack_gate_us && b < R5MB_LAT_LIN; b++) below += sl->bins[b];
      const uint64_t njob = (uint64_t)sl->n + sl->n_neg;
      const int slack_ok = njob > 0 && below * 1000u <= njob && st.k[R5S_K_LATE] == 0 && sl->n_neg == 0;
      const int s1 = CMP.c[R5S_C_OTHER] == 0 && CMP.c[R5S_C_EQUAL] > 0 && (slack_ok || DESK);
      printf("R5S_VERDICT S1B %s: equal %llu, OTHER %llu (named: ndi %llu, cfg_lag %llu; scope: a53_only %llu / %llu, r5_only %llu / %llu); "
             "PDSCH slack to D_job (T + 1.3 ms): min %.1f us, jobs with slack < %u us %llu of %llu (gate <= 0.1 %%), late %u; "
             "R5 job ready vs T p99.9 %u us (information: the DCI record itself arrives at up to p99.9 %u us)%s\n", s1 ? "PASS" : "FAIL",
             (unsigned long long)CMP.c[R5S_C_EQUAL], (unsigned long long)CMP.c[R5S_C_OTHER], (unsigned long long)CMP.c[R5S_C_NDI],
             (unsigned long long)CMP.c[R5S_C_CFG_LAG], (unsigned long long)CMP.c[R5S_C_A53_MISSING], (unsigned long long)CMP.c[R5S_C_A53_REFUSED],
             (unsigned long long)CMP.c[R5S_C_R5_LOGGED], (unsigned long long)CMP.c[R5S_C_R5_UNLOGGED], sl->n ? sl->min_t / (double)R5MB_TICKS_PER_US : 0.0,
             slack_gate_us, (unsigned long long)below, (unsigned long long)njob, st.k[R5S_K_LATE], p999, pct(&st.lat[R5S_L_DCI], 999),
             DESK ? (slack_ok ? "; timing (desk: information) met" : "; timing (desk: information, NOT a failure) NOT met") : "");
      (void)gate_us;
      r5s1_stats_t st1;
      const int have1 = !import_stats1(&st1);
      /* PDCCH: judged when the UE logged its PDCCH jobs (UE_FAB_DL_RECLOG_PC); gate: OTHER 0, equal > 0, every R5 job ready
         before its slot (pc_lead n_neg 0) */
      const int pcj = (parts & R5S1_P_PDCCH) && PCMP.n_a > 0;
      const int pcok = PCMP.c[R5S1_PC_OTHER] == 0 && PCMP.c[R5S1_PC_EQUAL] > 0 && have1 && (DESK || st1.lat[R5S1_L_PC_LEAD].n_neg == 0);
      if (pcj)
        printf("R5S_VERDICT S1B_PDCCH %s: equal %llu, OTHER %llu (named: gen_lag %llu, learn %llu, r5_refused %llu, a53_only %llu, r5_only %llu, "
               "empty_both %llu); R5 jobs ready before their slot: lead p1 %u us, after the slot start %u%s\n", pcok ? "PASS" : "FAIL",
               (unsigned long long)PCMP.c[R5S1_PC_EQUAL], (unsigned long long)PCMP.c[R5S1_PC_OTHER], (unsigned long long)PCMP.c[R5S1_PC_GEN_LAG],
               (unsigned long long)PCMP.c[R5S1_PC_LEARN], (unsigned long long)PCMP.c[R5S1_PC_R5_REFUSED], (unsigned long long)PCMP.c[R5S1_PC_A53_ONLY],
               (unsigned long long)PCMP.c[R5S1_PC_R5_ONLY], (unsigned long long)PCMP.c[R5S1_PC_EMPTY_BOTH], r5mb_lat_pct(&L_PCL, 10),
               have1 ? st1.lat[R5S1_L_PC_LEAD].n_neg : 0, DESK ? " (desk: timing information)" : "");
      else
        printf("R5S_VERDICT S1B_PDCCH NOT_JUDGED: no RL_T_PDCCH records (the UE binary needs UE_FAB_DL_RECLOG_PC=1) or the part is off; R5 posts %llu\n",
               (unsigned long long)PCMP.n_r5);
      const int k1j = (parts & R5S1_P_K1) && KCMP.n_a > 0;
      const int k1ok = KCMP.c[R5S1_K1_OTHER] == 0 && KCMP.c[R5S1_K1_EQUAL] > 0;
      if (k1j)
        printf("R5S_VERDICT S1B_K1 %s: equal %llu, OTHER %llu (named: sr_csi %llu, r5_refused %llu, a53_only %llu, r5_only %llu; STALE %llu, "
               "HOSTDECIDED %llu); K1 lead before the occasion p1 %u us\n", k1ok ? "PASS" : "FAIL", (unsigned long long)KCMP.c[R5S1_K1_EQUAL],
               (unsigned long long)KCMP.c[R5S1_K1_OTHER], (unsigned long long)KCMP.c[R5S1_K1_SR_CSI], (unsigned long long)KCMP.c[R5S1_K1_R5_REFUSED],
               (unsigned long long)KCMP.c[R5S1_K1_A53_ONLY], (unsigned long long)KCMP.c[R5S1_K1_R5_ONLY], (unsigned long long)KCMP.n_stale,
               (unsigned long long)KCMP.n_hostdec, r5mb_lat_pct(&L_K1L, 10));
      else
        printf("R5S_VERDICT S1B_K1 NOT_JUDGED: no RL_T_PUCCH records (the UE binary needs UE_FAB_DL_RECLOG_K1=1) or no UL configuration; R5 "
               "posts %llu (UL configurations published %llu)\n", (unsigned long long)KCMP.n_r5, (unsigned long long)n_ul_pub);
      /* a part the caller REQUIRES that could not be judged is a FAIL, never a silent pass (e.g. The UE's K1 log
        never fired) */
      const int pc_miss = (req & R5S1_P_PDCCH) && !pcj, k1_miss = (req & R5S1_P_K1) && !k1j;
      const int all = s1 && (!pcj || pcok) && (!k1j || k1ok) && !pc_miss && !k1_miss;
      printf("R5S_VERDICT S1B_ALL %s: PDSCH %s, PDCCH %s, K1 %s%s%s\n", all ? "PASS" : "FAIL", s1 ? "PASS" : "FAIL",
             pcj ? (pcok ? "PASS" : "FAIL") : pc_miss ? "FAIL (required, NOT JUDGED: no RL_T_PDCCH records)" : "not judged",
             k1j ? (k1ok ? "PASS" : "FAIL") : k1_miss ? "FAIL (required, NOT JUDGED: no RL_T_PUCCH records or no UL configuration)" : "not judged",
             req ? "; required parts " : "", req ? (req == 6 ? "PDCCH + K1" : req == 2 ? "PDCCH" : req == 4 ? "K1" : "?") : "");
    }
  }
  if (S2H) {
    static r5s2_stats_t s2;
    if (r5mb_import(SHM + R5S2_STAT_OFF, &s2, sizeof s2, 200) > 0) {
      const uint32_t *k = s2.k;
      const uint32_t sent = k[R5S2_K_SENT_PD] + k[R5S2_K_SENT_PC];
      const int fault = (CTL->r5_flags & R5C_RF_FAULT) != 0;
      const double sh_pd = 100.0 * k[R5S2_K_SENT_PD] / (double)(k[R5S2_K_SENT_PD] + k[R5S2_K_MISS_PD] ? k[R5S2_K_SENT_PD] + k[R5S2_K_MISS_PD] : 1);
      const double sh_pc = 100.0 * k[R5S2_K_SENT_PC] / (double)(k[R5S2_K_SENT_PC] + k[R5S2_K_MISS_PC] ? k[R5S2_K_SENT_PC] + k[R5S2_K_MISS_PC] : 1);
      const double min_share = getenv("R5S2_MIN_SHARE") ? atof(getenv("R5S2_MIN_SHARE")) : 95.0;
      /* the fabric: every published ring-S frame consumed and counted good (wait <= 50 ms for the last ones). (seen once: "frames_r
        +522744 (= R5 sent 522703, published 522744)"): the R5's exported statistics (k[]) are a SNAPSHOT
        the R5 writes every 0x3FFF main-loop passes (~16-30 ms); the fabric counters and the page's rs_prod are
        LIVE. The agent ended on --secs with the window still armed, so the snapshot missed the R5's last 41 sends.
        The exact invariant is now taken from LIVE counters only, in one consistent sample: the page's rs_prod /
        n_sent[] / pl_writes (the R5 updates them right after each prod_r write) read twice around the fabric's
        prod_r / cons_r / frames_r, until both reads agree, prod_r = rs_prod (no send in flight) and cons_r =
        prod_r (all consumed). frames_r = published = sent = prod_r writes, exactly. */
      uint32_t fr = 0, bl = 0, sg = 0, pr = 0, cr = 0, pub = 0, sent_l = 0, wr_l = 0, spd_l = 0, spc_l = 0;
      int fab_ok = 0, stable = 0;
      if (RRG) {
        for (int i = 0; i < 200 * WSC && !stable; i++) {
          const uint32_t p1 = S2H->rs_prod, a1 = S2H->n_sent[0], b1 = S2H->n_sent[1], w1 = S2H->pl_writes, u1 = R10 ? R10->k[R5S10_K_FRAMES] : 0u; /* UL frames */
          R5MB_RMB();
          pr = RRG[0x58 / 4], cr = RRG[0x78 / 4];
          fr = RRG[0x98 / 4] - rr0_frames, bl = RRG[0xB8 / 4] - rr0_bad, sg = RRG[0xD8 / 4] - rr0_gap;
          R5MB_RMB();
          const uint32_t p2 = S2H->rs_prod, a2 = S2H->n_sent[0], b2 = S2H->n_sent[1], w2 = S2H->pl_writes, u2 = R10 ? R10->k[R5S10_K_FRAMES] : 0u;
          stable = p1 == p2 && a1 == a2 && b1 == b2 && w1 == w2 && u1 == u2 && pr == p1 && cr == pr;
          if (stable) pub = p1 - rr_p0, spd_l = a1, spc_l = b1, sent_l = a1 + b1 + u1, wr_l = w1; /* ring S also carries the R5's UL frames */
          else usleep(250);
        }
        fab_ok = stable && fr == pub && sent_l == pub && wr_l == sent_l && bl == 0 && sg == 0;
      }
      if (!RRG) sent_l = sent, spd_l = k[R5S2_K_SENT_PD], spc_l = k[R5S2_K_SENT_PC];
      const uint32_t dpd = S2H->n_dbl[0], dpc = S2H->n_dbl[1];
      const int ok = s2_rings_ok == 1 && k[R5S2_K_SENT_PD] > 0 && k[R5S2_K_SENT_PC] > 0 && (R10 ? k[R5S2_K_PL_WRITES] >= sent : k[R5S2_K_PL_WRITES] == sent) /* UL frames (a snapshot; the live check is fab_ok) */
                     && sh_pd >= min_share && sh_pc >= min_share && fab_ok && dpd == 0 && dpc == 0 && !S2H->vis_refused
                     && (DESK || (s2.lat[R5S2_L_SLACK_PD].n_neg == 0 && k[R5S2_K_LATE_PC] == 0))
                     && k[R5S2_K_RS_BAD] == 0 && !fault;
      printf("R5S_VERDICT S2 %s: R5 sent PDSCH %u PDCCH %u (share of the sendable: PDSCH %.2f %% PDCCH %.2f %%, need >= %.1f %%; missed %u / %u); "
             "fabric ue_ringr: frames_r +%u (= R5 sent %u, published %u), bad_len_r +%u, seq_gap_r +%u, prod_r %s cons_r (live counters, %s; the R5's "
             "exported statistics: sent %u, snapshot lag %d, information); doubles (glue audit) "
             "PDSCH %u PDCCH %u of %u / %u re-read; probe p99.99 a2r %.2f r2a %.2f us (n %u, discarded %u%s); withdrawn steal %u revoke %u quiesce %u "
             "full %u, refused off %u verdict %u scope %u empty %u past %u stolen %u nowin %u nook %u order %u agent %u gstale %u (not in the share: the glue "
             "was stale, nobody decided); PDSCH job out p50 %u / "
             "p99.9 %u us after T, slack min %.1f us (after D_job %u); PDCCH lead p1 %u us (late %u)%s; glue stale %u; rings %s%s\n",
             ok ? "PASS" : "FAIL", spd_l, spc_l, sh_pd, sh_pc, min_share, k[R5S2_K_MISS_PD], k[R5S2_K_MISS_PC],
             fr, sent_l, pub, bl, sg, pr == cr ? "=" : "!=", stable ? "one stable sample" : "NO stable sample in 50 ms",
             sent, (int32_t)(sent_l - sent), dpd, dpc, S2H->n_audit[0], S2H->n_audit[1],
             (int32_t)prb_pct(PRH[0], 0.9999) / 100.0, (int32_t)prb_pct(PRH[1], 0.9999) / 100.0, (unsigned)(PR_KEPT[0] < PR_KEPT[1] ? PR_KEPT[0] : PR_KEPT[1]),
             (unsigned)(PR_DISC[0] + PR_DISC[1]), S2H->vis_refused ? ", ARM REFUSED" : "",
             k[R5S2_K_WD_STEAL], k[R5S2_K_WD_REVOKE], k[R5S2_K_WD_QUIESCE], k[R5S2_K_WD_FULL], k[R5S2_K_REF_OFF], k[R5S2_K_REF_VERDICT],
             k[R5S2_K_REF_SCOPE], k[R5S2_K_REF_EMPTY], k[R5S2_K_REF_PAST], k[R5S2_K_REF_STOLEN], k[R5S2_K_REF_NOWIN], k[R5S2_K_REF_NOOK],
             k[R5S2_K_REF_ORDER], k[R5S2_K_REF_AGENT], k[R5S2_K_REF_GSTALE], r5mb_lat_pct(&s2.lat[R5S2_L_OUT_PD], 500), r5mb_lat_pct(&s2.lat[R5S2_L_OUT_PD], 999),
             s2.lat[R5S2_L_SLACK_PD].n ? s2.lat[R5S2_L_SLACK_PD].min_t / 100.0 : 0.0, s2.lat[R5S2_L_SLACK_PD].n_neg,
             r5mb_lat_pct(&s2.lat[R5S2_L_LEAD_PC], 10), k[R5S2_K_LATE_PC], DESK ? " (desk: timing information)" : "", k[R5S2_K_GLUE_STALE], s2_rings_ok == 1 ? "ok" : "NOT ok",
             fault ? "; R5 FAULT" : "");
      /* the probe-only stage (UE_FAB_R5S2_PROBE_ONLY): the measured store-to-visible bound, both ways */
      { /* the measured store-to-visible bounds (the stage's --probe-only result; the gate: a2r + r2a <= the wait V) */
        const uint64_t n = PR_KEPT[0] < PR_KEPT[1] ? PR_KEPT[0] : PR_KEPT[1];
        const int32_t ua = prb_pct(PRH[0], 0.9999), ur = prb_pct(PRH[1], 0.9999);
        printf("R5S_VERDICT S2PROBE %s: p99.99 a2r %.2f us, r2a %.2f us over %llu samples (%llu discarded); sum %.2f us (the wait V must be "
               ">= this: 2x margin over the double-free bound (a2r + r2a) / 2); upper bounds p50 a2r %.2f r2a %.2f, p99.9 a2r %.2f r2a %.2f, "
               "max a2r %.2f r2a %.2f us; lower bounds p99.99 a2r %.2f r2a %.2f us; kept a2r %llu r2a %llu, discarded (reader gap) %llu / %llu, "
               "unresolved %llu / %llu, windows %llu; R5 side: probe calls %u, PONG stores %u, pings seen %u, longest call past its idle "
               "budget %.2f us (p99.9 %u us)\n",
               n >= R5S2_PROBE_MIN_N ? "MEASURED" : "TOO FEW", ua / 100.0, ur / 100.0, (unsigned long long)n,
               (unsigned long long)(PR_DISC[0] + PR_DISC[1]), (ua + ur) / 100.0, prb_pct(PRH[0], 0.5) / 100.0, prb_pct(PRH[1], 0.5) / 100.0,
               prb_pct(PRH[0], 0.999) / 100.0, prb_pct(PRH[1], 0.999) / 100.0, PR_KEPT[0] ? PR_MAX[0] / 100.0 : 0.0,
               PR_KEPT[1] ? PR_MAX[1] / 100.0 : 0.0, prb_pct(PRL[0], 0.9999) / 100.0, prb_pct(PRL[1], 0.9999) / 100.0,
               (unsigned long long)PR_KEPT[0], (unsigned long long)PR_KEPT[1], (unsigned long long)PR_DISC[0], (unsigned long long)PR_DISC[1],
               (unsigned long long)PR_UNRES[0], (unsigned long long)PR_UNRES[1], (unsigned long long)PR_WIN, k[R5S2_K_PROBE_CALLS], S2H->pr_emit,
               S2H->pr_seen_n, S2H->pr_over_max / 100.0, r5mb_lat_pct(&s2.lat[R5S2_L_VIS_A2R], 999));
      }
    } else
      printf("R5S_VERDICT S2 FAIL: the R5's S2 statistics are not readable\n");
  }
  { /* the verdict on the computed templates. HARD: the R5 runs ue_r5_s3 (r5s3 page), generations were logged + forwarded +
       computed, no bad transfer, no template refusal (ref_tmpl 0). Information / board judge: guard trips (= RA
       starts expected), late generations (late_gen 0 unless a real PDCCH reconfiguration), the PDCCH share (line
       "R5S_VERDICT S2") */
    const volatile r5s3_page_t *pg = SHM ? (const volatile r5s3_page_t *)(SHM + R5S3_OFF) : NULL;
    r5s1_stats_t s1;
    const int h1 = !import_stats1(&s1);
    if (!TMA.on)
      printf("R5S_VERDICT S3 OFF: --learn (the S2 learner forwarding; no TMCFG sent)\n");
    else {
      const int pgok = pg && pg->magic == R5S3_MAGIC;
      const uint32_t comp = pgok ? pg->k[R5S3_K_COMPUTED] : 0, tbad = pgok ? pg->k[R5S3_K_TM_BAD] : 0, pbad = pgok ? pg->k[R5S3_K_PC_BAD] : 0;
      const uint32_t rtm = h1 ? s1.k[R5S1_K_PC_REF_TMPL] : 0xFFFFFFFFu;
      if (TMA.tp_open) TMA.n_trip_unexpl++, TMA.tp_open = 0; /* the run ended inside the window without a state change */
      const int ok = pgok && TMA.n_rec > 0 && TMA.n_fwd > 0 && comp > 0 && tbad == 0 && pbad == 0 && TMA.n_bad == 0 && rtm == 0 && TMA.n_mir_fail == 0
                     && TMA.n_trip_unexpl == 0;
      printf("R5S_VERDICT S3 %s: TMCFG records %llu (bad %llu), forwarded %llu (guarded %llu, skipped %llu), R5 computed %u (tm_bad %u pc_bad %u, "
             "refused-by-scope generations %u, template assert line %u), ref_tmpl %u, ref_scope %u, ref_nocfg %u; guard_trip %llu (explained by an RA / scope "
             "publish %llu, UNEXPLAINED %llu; slots %llu of %llu compared; first at a20 %u %u %u; expected = the RA starts), late generations: published late %u, scope changes %u, "
             "template changes late_gen %u (%u slots)%s; r5t_compute R5 cycles last %u max %u\n",
             ok ? "PASS" : "FAIL", (unsigned long long)TMA.n_rec, (unsigned long long)TMA.n_bad, (unsigned long long)TMA.n_fwd,
             (unsigned long long)TMA.n_fwd_guard, (unsigned long long)TMA.n_skip, comp, tbad, pbad, pgok ? pg->k[R5S3_K_TSCOPE] : 0,
             pgok ? pg->k[R5S3_K_ASSERT_LINE] : 0, rtm, h1 ? s1.k[R5S1_K_PC_REF_SCOPE] : 0, h1 ? s1.k[R5S1_K_PC_REF_NOCFG] : 0,
             (unsigned long long)TMA.n_trip, (unsigned long long)TMA.n_trip_ra, (unsigned long long)TMA.n_trip_unexpl, (unsigned long long)TMA.n_slots_bad, (unsigned long long)TMA.n_cmp, TMA.trip_a20[0], TMA.trip_a20[1],
             TMA.trip_a20[2], pgok ? pg->k[R5S3_K_LATE_PUB] : 0, pgok ? pg->k[R5S3_K_LATE_SCOPE] : 0, pgok ? pg->k[R5S3_K_LATE_GEN] : 0,
             pgok ? pg->k[R5S3_K_LATE_SLOTS] : 0, pgok && pg->k[R5S3_K_LATE_GEN] ? " WATCH (a PDCCH reconfiguration issued late: name it)" : "",
             pgok ? pg->k[R5S3_K_CYC_LAST] : 0, pgok ? pg->k[R5S3_K_CYC_MAX] : 0);
    }
  }
  if (want == R5C_MODE_SHADOW) (void)ula_verdict(&ULA, SHM, DESK, REQ_UL); /* prints the line R5S_VERDICT S1B_UL */
  if (want == R5C_MODE_SHADOW) (void)ula2_verdict(&ULA2, SHM, DESK, REQ_UL2); /* R5S_VERDICT S6_UL2 + timing / gate lines */
  if (R10) (void)r10_verdict(R10, ULA2.cls[U2_DTX], ULA2.cls[U2_OTHER] + u2_m9_excess(&ULA2, SHM), ULA2.cls[U2_EQ]); /* the no-data retransmissions that the lost records do not explain */ /* only with an image that sends uplink itself */
  return fenced ? 4 : 0;
}
