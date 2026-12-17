/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_c1.h: F-PUSCH host side: switches for the smallest K2 and for arming order.
 */
/* A grant with K2 < m that comes anyway is counted here (low) and refused by the board (DUP). UE_FAB_FP_GATE=1
 * the first arm waits until the R5's DL window is armed (the R5 sends the PDCCH jobs, so the DCIs come at ~T + 0.15
 * ms); Not for K2 < rx2tx: there every grant before the arm is a DTX and the gNB drops the UE after 100 in a row.
 * UE_FAB_FP_ST_N=n     payloads per context of the arm-time self-test: it runs in OAI's slot context.
 * <UE_FAB_CTL>.fpoff   at SIGUSR1: if this file exists, F-PUSCH stops for the session (the driver's normal disarm,
 * confirmed by the board; then OAI's own PUSCH path). For K2 >= rx2tx only: below it nobody can send a PUSCH
 * afterwards. UE_FAB_FP_CHK_N=n    authority only: re-make and compare 1 TB in n After a confirmed stop (fpoff) the
 * rule "a retransmission of a TB the fabric built = no PUSCH" goes on: the A53 only has an older payload for that
 * HARQ process; the gNB then asks for new data. One log line per staging epoch: '[c1] epoch N asked -> acknowledged X
 * ms -> flushed Y ms' (nobody's PUSCH between the flush and the answer). Measurements (STATS " c1=..."; diagnostics
 * only, never in a decision): the A53's time in H5 (staging + driver) and H10 (the shadow's TB), the lead of the
 * UCI_JOB in fabric-served slots, the padding by cause, the longest run of skipped grants, derive / commit / arm
 * times. */
#ifndef UE_FAB_C1_H
#define UE_FAB_C1_H
#include "fph_kmin.h"
static int g_c1_kmin, g_c1_gate, g_c1_dl_ok, g_c1_st_n = FP_ST_N;
typedef struct { atomic_ullong n, us; atomic_uint max, over[3]; } c1_t_t; /* over: > 100 / 250 / 500 us */
static c1_t_t g_c1_h5, g_c1_h10;
static atomic_uint g_c1_low, g_c1_skip, g_c1_skip_run, g_c1_skip_max, g_c1_held, g_c1_fpoff;
static atomic_uint g_c1_uci_n, g_c1_uci_lt[3];  /* UCI_JOBs of fabric-served slots; lead < 210 / 400 / 650 us at P10 */
static atomic_int g_c1_uci_min = 1 << 30;
static atomic_ullong g_c1_pad[4];               /* padding bytes of the board's new TBs: under-run (RLC had data, nothing staged), no fit (the
                                                   next whole PDU was too big), no data, TBs that were >= 90 % padding (count) */
static int64_t g_c1_t_req, g_c1_t_ack;          /* us: tables derived / committed (MAC thread, g_fp_mu) */
static uint32_t g_c1_req_gen, g_c1_ack_gen;
static int g_c1_st_prev;
static atomic_int g_c1_was_on;
static atomic_uint g_c1_stop_dtx;               /* ... retransmissions held back since */
static uint8_t g_c1_ep_want;                    /* the epoch time line (MAC thread, g_fp_mu) */
static int g_c1_ep_st;                          /* 0 idle, 1 asked, 2 acknowledged */
static int64_t g_c1_t_ep, g_c1_t_epack, g_c1_t_off;
static atomic_uint g_c1_ep_n, g_c1_ep_us[2], g_c1_rearm_ms; /* epochs after the first; the longest asked -> acknowledged / -> flushed (us); off -> armed (ms) */
static atomic_uint g_c1_arm_ms[3];              /* the last arm: derive -> commit, commit -> armed, derive -> armed (ms) */
static void c1_t_add(c1_t_t *h, int64_t us)
{
  const unsigned u = us < 0 ? 0u : us > 1000000 ? 1000000u : (unsigned)us;
  atomic_fetch_add_explicit(&h->n, 1, memory_order_relaxed);
  atomic_fetch_add_explicit(&h->us, u, memory_order_relaxed);
  if (u > atomic_load_explicit(&h->max, memory_order_relaxed))
    atomic_store_explicit(&h->max, u, memory_order_relaxed);
  static const unsigned th[3] = {100, 250, 500};
  for (int i = 0; i < 3; i++)
    if (u > th[i])
      atomic_fetch_add_explicit(&h->over[i], 1, memory_order_relaxed);
}
static void c1_h5_end(const int64_t *t0) { c1_t_add(&g_c1_h5, now_us() - *t0); }
static void c1_h10_end(const int64_t *t0) { c1_t_add(&g_c1_h10, now_us() - *t0); }
#define C1_TIMER(fn) const int64_t c1_t0_ __attribute__((cleanup(fn))) = now_us()
static void c1_init(void)
{
  const char *e;
  if ((e = getenv("UE_FAB_FP_KMIN")))
    g_c1_kmin = atoi(e);
  if (g_c1_kmin < 0 || g_c1_kmin > 15)
    g_c1_kmin = 0;
  fph_set_kmin(g_c1_kmin);
  if ((e = getenv("UE_FAB_FP_GATE")))
    g_c1_gate = atoi(e) != 0;
  if ((e = getenv("UE_FAB_FP_ST_N")) && atoi(e) >= 100 && atoi(e) <= FP_ST_N)
    g_c1_st_n = atoi(e);
  int cn = 1;
  if ((e = getenv("UE_FAB_FP_CHK_N")) && atoi(e) >= 1 && atoi(e) <= 64)
    cn = atoi(e);
  fph_set_chk_n(cn);
  const int rx = get_nrUE_params()->ue_capability_rx2tx;
  if (g_c1_gate && g_c1_kmin && g_c1_kmin < rx) {
    LOG_W(PHY, "[c1] UE_FAB_FP_GATE=1 ignored: K2 %d < rx2tx %d, every grant before the arm would be lost\n", g_c1_kmin, rx);
    g_c1_gate = 0;
  }
  LOG_I(PHY, "[c1] F-PUSCH on the stand-alone UE: UE_FAB_FP_KMIN=%d (entries with a smaller K2 leave the arming rules) rx2tx %d, first arm %s, "
             "self-test %d payloads per context, authority compares 1 TB in %d\n", g_c1_kmin, rx,
        g_c1_gate ? "after the R5's DL window is armed" : "not gated", g_c1_st_n, cn);
}
/* H1 (OAI's "K2 < rx2tx: skip" rule asks): k2 = the grant's, srv = the board serves it */
static void c1_h1(long k2, int srv)
{
  if (k2 >= 0 && k2 < g_c1_kmin)
    atomic_fetch_add(&g_c1_low, 1);
  if (srv) {
    atomic_store(&g_c1_skip_run, 0);
    return;
  }
  atomic_fetch_add(&g_c1_skip, 1);
  const unsigned r = atomic_fetch_add(&g_c1_skip_run, 1) + 1;
  if (r > atomic_load(&g_c1_skip_max))
    atomic_store(&g_c1_skip_max, r);
}
/* 1 = the first arm still waits for the R5's DL window (the driver then sees "configuration pending": not armed, nothing staged) */
static int c1_hold(void)
{
  if (!g_c1_gate || g_c1_dl_ok)
    return 0;
  if (g_r5s2_on && g_r5s2.armed) {
    g_c1_dl_ok = 1;
    LOG_I(PHY, "[c1] the R5's DL window is armed: F-PUSCH may arm now (held for %u UL slots)\n", atomic_load(&g_c1_held));
    return 0;
  }
  atomic_fetch_add(&g_c1_held, 1);
  return 1;
}
static int c1_stopped_dtx(int pid, int newdata)
{
  if (!atomic_load(&g_c1_was_on))
    return 0;
  pthread_mutex_lock(&g_fp_mu);
  const int r = fph_host_retx_dtx(&g_fph, pid, newdata);
  pthread_mutex_unlock(&g_fp_mu);
  if (r)
    atomic_fetch_add(&g_c1_stop_dtx, 1);
  return r;
}
/* the epoch time line. A new epoch = the session's first one or a resync: the driver asks, the daemon writes the
  board's register (acknowledged), the driver's next message makes the board flush (FR_OFF). One line per epoch
  (the first 64); read at H5 passes (<= 2.5 ms apart) */
static void c1_epoch(void)
{
  const int64_t t = now_us();
  if (g_fpd.ep_want != g_c1_ep_want) {
    if (g_c1_ep_want)
      atomic_fetch_add(&g_c1_ep_n, 1);
    g_c1_ep_want = g_fpd.ep_want, g_c1_t_ep = t, g_c1_ep_st = 1;
  }
  if (g_c1_ep_st == 1 && g_fpd.ep_ack_v && g_fpd.ep_ack == g_fpd.ep_want)
    g_c1_t_epack = t, g_c1_ep_st = 2;
  if (g_c1_ep_st == 2 && g_fpd.ep_off) {
    const unsigned a = (unsigned)(g_c1_t_epack - g_c1_t_ep), f = (unsigned)(t - g_c1_t_ep), n = atomic_load(&g_c1_ep_n);
    g_c1_ep_st = 0;
    if (n && a > atomic_load(&g_c1_ep_us[0])) /* the first epoch (before any arm) is not a resync: logged, not in the maxima */
      atomic_store(&g_c1_ep_us[0], a);
    if (n && f > atomic_load(&g_c1_ep_us[1]))
      atomic_store(&g_c1_ep_us[1], f);
    if (n < 64)
      LOG_I(PHY, "[c1] epoch %u asked -> acknowledged %.1f ms -> flushed %.1f ms (%s)\n", g_fpd.ep_want, a / 1000.0, f / 1000.0,
            n ? "a resync" : "the first one");
  }
}
/* end of H5 (MAC thread, under g_fp_mu): the arm's time line */
static void c1_slot(void)
{
  c1_epoch();
  const uint32_t rq = atomic_load(&g_fp_tabreq_gen), ak = atomic_load(&g_fp_tab_gen);
  if (rq != g_c1_req_gen)
    g_c1_req_gen = rq, g_c1_t_req = now_us();
  if (ak != g_c1_ack_gen) {
    g_c1_ack_gen = ak;
    if (ak)
      g_c1_t_ack = now_us();
  }
  const int st = g_fph.arm.st;
  if (st != FPA_ARMED && g_c1_st_prev == FPA_ARMED)
    g_c1_t_off = now_us(); /* left ARMED */
  if (st == FPA_ARMED && g_c1_st_prev != FPA_ARMED) {
    const int64_t t = now_us(), t0 = g_c1_t_off > g_c1_t_ack ? g_c1_t_off : g_c1_t_ack; /* a re-arm with the same tables counts from the disarm */
    atomic_store(&g_c1_arm_ms[0], (unsigned)((g_c1_t_ack - g_c1_t_req) / 1000)), atomic_store(&g_c1_arm_ms[1], (unsigned)((t - t0) / 1000));
    if (g_c1_t_off) {
      const unsigned o = (unsigned)((t - g_c1_t_off) / 1000);
      if (o > atomic_load(&g_c1_rearm_ms))
        atomic_store(&g_c1_rearm_ms, o);
      LOG_I(PHY, "[c1] armed again %u ms after the last disarm\n", o);
    }
    atomic_store(&g_c1_arm_ms[2], (unsigned)((t - g_c1_t_req) / 1000));
    LOG_I(PHY, "[c1] ARMED (%s, arm %u): tables derived -> committed %u ms, committed -> armed %u ms; derive max %.2f ms, self-test max %.2f ms; "
               "grants skipped before it: longest run %u\n", g_fph.mode == FPH_MODE_SHADOW ? "shadow" : "authority", g_fpd.n_arm,
          atomic_load(&g_c1_arm_ms[0]), atomic_load(&g_c1_arm_ms[1]), g_fp_der_ms_max, g_fp_st_ms_max, atomic_load(&g_c1_skip_max));
  }
  g_c1_st_prev = st;
}
/* a ULG_REC after the core took it: the padding of a new TB by cause (the mirror now: staged bytes left, RLC bytes left) */
static void c1_rec(const uint64_t *w, int ns)
{
  fph_rec_t r;
  if (ns != 18 || fph_rec_parse(w, FP_REC_WORDS, &r) || r.v[RF_KIND] != FK_NEW || r.v[RF_EPOCH] != g_fph.epoch)
    return;
  const uint32_t pad = r.v[RF_PAD], tbs = r.v[RF_TBS];
  if (tbs && pad * 10u >= tbs * 9u)
    atomic_fetch_add(&g_c1_pad[3], 1);
  if (!pad)
    return;
  long rlc = 0;
  for (int i = 0; i < FP_MAX_LC; i++)
    rlc += g_fph.sh.lc_base[i] > 0 ? g_fph.sh.lc_base[i] : 0;
  const uint32_t stg = fph_staged_q(&g_fph, 0) + fph_staged_q(&g_fph, 1);
  atomic_fetch_add(&g_c1_pad[stg ? 1 : rlc > 0 ? 0 : 2], pad);
}
/* P10, a fabric-served slot with a PUCCH: how long before the air its UCI_JOB leaves */
static void c1_uci(int lead_us)
{
  if (lead_us == INT32_MIN)
    return;
  atomic_fetch_add(&g_c1_uci_n, 1);
  if (lead_us < atomic_load(&g_c1_uci_min))
    atomic_store(&g_c1_uci_min, lead_us);
  static const int th[3] = {210, 400, 650};
  for (int i = 0; i < 3; i++)
    if (lead_us < th[i])
      atomic_fetch_add(&g_c1_uci_lt[i], 1);
}
/* SIGUSR1 (UE_thread): <UE_FAB_CTL>.fpoff = stop F-PUSCH for the session */
static void c1_sigusr1(const char *ctl)
{
  char p[300];
  if (!ctl || !*ctl || !g_fp_req)
    return;
  snprintf(p, sizeof p, "%s.fpoff", ctl);
  if (access(p, F_OK) || atomic_exchange(&g_c1_fpoff, 1))
    return;
  atomic_store(&g_fp_stop, 1);
  LOG_W(PHY, "[c1] %s: F-PUSCH stops (the driver disarms, the board confirms); then OAI's own PUSCH path\n", p);
}
static int c1_hist(const c1_t_t *h, char *b, int n)
{
  const unsigned long long c = atomic_load(&h->n), u = atomic_load(&h->us);
  return snprintf(b, (size_t)n, "%llu/%.3f/%u/%u/%u/%u", c, c ? (double)u / (double)c : 0.0, atomic_load(&h->max), atomic_load(&h->over[0]),
                  atomic_load(&h->over[1]), atomic_load(&h->over[2]));
}
static int c1_stats(char *b, int n)
{
  char a[96], d[96];
  c1_hist(&g_c1_h5, a, sizeof a), c1_hist(&g_c1_h10, d, sizeof d);
  const fph_rtx_t *const x = fph_rtx_n();
  int k0 = snprintf(b, (size_t)n, " c1_rtx=%u/%u/%u/%u", x->eq, x->diff, x->nochk, x->eq_own);
  if (x->diff)
    k0 += snprintf(b + k0, (size_t)(n - k0), " c1_rtxd=pid:%u,new:%u,again:%u,bytes:%u:%u,crc:%08x:%08x", x->pid, x->ul_new, x->ul_re, x->tbs_new, x->tbs_re, x->crc_new, x->crc_re);
  for (int q = 0; q < 2; q++)
    k0 += snprintf(b + k0, (size_t)(n - k0), " c1_rtx%d=%u/%u/%u/%u/%u/%u/%u/%u", q + 3, x->slot[q][0], x->slot[q][1], x->slot[q][2], x->slot[q][3], x->slot[q][4], x->slot[q][5], x->slot[q][6], x->slot[q][7]);
  k0 += snprintf(b + k0, (size_t)(n - k0), " c1_nh=%u/%u/%u", fph_nh()->miss, fph_nh()->ovr, fph_nh()->harq);
  b += k0, n -= k0;
  return k0 + snprintf(b, (size_t)n, " c1=%d/%d/%d/%u c1_low=%u c1_skip=%u/%u c1_h5us=%s c1_h10us=%s c1_uci=%u/%d/%u/%u/%u c1_pad=%llu/%llu/%llu/%llu "
                  "c1_armms=%u/%u/%u c1_probe=%ld/%.2f/%ld/%.2f c1_fpoff=%u c1_ep=%u/%u/%u/%u c1_chk=%u c1_sdtx=%u", g_c1_kmin, g_c1_gate, g_c1_dl_ok, atomic_load(&g_c1_held),
                  atomic_load(&g_c1_low), atomic_load(&g_c1_skip), atomic_load(&g_c1_skip_max), a, d, atomic_load(&g_c1_uci_n),
                  atomic_load(&g_c1_uci_n) ? atomic_load(&g_c1_uci_min) : -1, atomic_load(&g_c1_uci_lt[0]), atomic_load(&g_c1_uci_lt[1]),
                  atomic_load(&g_c1_uci_lt[2]), atomic_load(&g_c1_pad[0]), atomic_load(&g_c1_pad[1]), atomic_load(&g_c1_pad[2]),
                  atomic_load(&g_c1_pad[3]), atomic_load(&g_c1_arm_ms[0]), atomic_load(&g_c1_arm_ms[1]), atomic_load(&g_c1_arm_ms[2]),
                  g_fp_der_runs, g_fp_der_ms_max, g_fp_st_runs, g_fp_st_ms_max, atomic_load(&g_c1_fpoff),
                  atomic_load(&g_c1_ep_n), atomic_load(&g_c1_ep_us[0]), atomic_load(&g_c1_ep_us[1]), atomic_load(&g_c1_rearm_ms), fph_chk_skipped(),
                  atomic_load(&g_c1_stop_dtx));
}
#endif
