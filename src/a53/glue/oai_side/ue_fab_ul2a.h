/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_ul2a.h: Glue of the optional uplink-job hand-over to the R5 (off in the released configuration).
 */
#ifndef UE_FAB_UL2A_H
#define UE_FAB_UL2A_H
#include "executables/r5s10_a53.h"

static int g_ul2a_on;
static int g_ul2a_arm_s = 30;
static int g_ul2a_gate_on = 1, g_ul2a_stable_s = 5;
static uint32_t g_ul2a_rnti;                        /* the C-RNTI the gate last saw */
static int g_ul2a_g_conn, g_ul2a_g_dl;              /* the gate's parts (STATS) */
static r5s10_a53_t g_ul2a;                 /* under g_ul2s_mx */
static uint8_t *g_ul2a_m, *g_ul2a_for;
static int64_t g_ul2a_t_att;
static uint32_t g_ul2a_last_u;             /* the newest RX slot ul2a_glue_slot saw (dates a revoke) */
static atomic_uint g_ul2a_busy, g_ul2a_maperr, g_ul2a_refused_mode;

static void ul2a_glue_init(void)
{
  const char *e = getenv("UE_FAB_UL2A");
  if (!e || atoi(e) != 1)
    return;
  if (!g_ul2s_on) {
    LOG_W(PHY, "[ue_fab] ul2a: UE_FAB_UL2A=1 needs UE_FAB_UL2S=1: off\n");
    return;
  }
  const char *a = getenv("UE_FAB_UL2A_ARM_S");
  if (a && *a)
    g_ul2a_arm_s = atoi(a);
  if ((a = getenv("UE_FAB_UL2A_STABLE_S")) && *a)
    g_ul2a_stable_s = atoi(a) > 0 ? atoi(a) : 1;
  if ((a = getenv("UE_FAB_UL2A_GATE")) && *a)
    g_ul2a_gate_on = atoi(a) != 0;
  g_ul2a_on = 1;
  LOG_I(PHY, "[ue_fab] ul2a: arm gate %s (UE connected + C-RNTI unchanged + no RA + the DL S2 window armed, %d s stable; the timer "
             "UE_FAB_UL2A_ARM_S %d s is a lower bound; the gate dropping fences: why 7 SCOPE)\n",
        g_ul2a_gate_on ? "ON" : "OFF (UE_FAB_UL2A_GATE=0: armed by the timer only)", g_ul2a_stable_s, g_ul2a_arm_s);
  LOG_I(PHY, "[ue_fab] ul2a: UE_FAB_UL2A=1 (the R5 becomes the only UL job writer %d s after the UL-2 attach; revoke at OAI's HARQ "
             "flush, take-back on an R5 stall / death)\n", g_ul2a_arm_s);
}

/* log thread, after ul2s_poll_map: map the authority area of the same carve-out; a new attach = a new R5 boot = re-init */
static void ul2a_poll_map(void)
{
  if (!g_ul2a_on)
    return;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2a_for != g_ul2s_for) {
    munmap(g_ul2a_m, R5S10_AREA_BYTES);
    g_ul2a_m = NULL, g_ul2a_for = NULL;
    /* FENCED / TAKEN / WAIT / ARMED here without the detach line before = the UE_thread did not run the detach (e.g. the
      UE out of its slot loop in a re-sync) */
    LOG_I(PHY, "[ue_fab] ul2a: left the authority area (state %d why %d ever_armed %d gone %d)\n", g_ul2a.state, g_ul2a.why,
          g_ul2a.ever_armed, g_ul2a.gone);
  }
  const int need = g_ul2s_m && !g_ul2a_m;
  pthread_mutex_unlock(&g_ul2s_mx);
  if (!need)
    return;
  char buf[512] = {0};
  FILE *f = fopen(g_r5s2_file, "r");
  if (!f)
    return;
  (void)!fread(buf, 1, sizeof buf - 1, f);
  fclose(f);
  const char *p = strstr(buf, "\"pa\":");
  const unsigned long long pa = p ? strtoull(p + 5, NULL, 0) : 0ull;
  if (!pa || (pa & (R5S6_SHM_BYTES - 1u)) || pa >= 0x80000000ull || !ue_r5s2_rproc_running()) {
    atomic_fetch_add(&g_ul2a_maperr, 1);
    return;
  }
  const int fd = open(g_r5s2_mem, O_RDWR | O_SYNC);
  if (fd < 0) { atomic_fetch_add(&g_ul2a_maperr, 1); return; }
  void *m = mmap(NULL, R5S10_AREA_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)(pa + R5S10_AREA_OFF));
  close(fd);
  if (m == MAP_FAILED) { atomic_fetch_add(&g_ul2a_maperr, 1); return; }
  pthread_mutex_lock(&g_ul2s_mx);
  if (!g_ul2s_m) { pthread_mutex_unlock(&g_ul2s_mx); munmap(m, R5S10_AREA_BYTES); return; }
  a10_attach(&g_ul2a, (uint8_t *)m, &g_ul2s.st, g_ul2s.A, g_ul2s.O, 0u);
  g_ul2a_m = (uint8_t *)m, g_ul2a_for = g_ul2s_for, g_ul2a_t_att = now_us();
  const int cap = g_ul2a.capable;
  pthread_mutex_unlock(&g_ul2s_mx);
  LOG_I(PHY, "[ue_fab] ul2a: authority area at pa %#llx + %#x: the R5 image is %s\n", pa, R5S10_AREA_OFF,
        cap ? "authority-capable (arming after the delay)" : "a SHADOW image: the A53 stays the UL writer");
}

/* the modes UL authority cannot run with (the A53 must be the only other path; never a pacer / framer / UCI pass deciding the slot) */
static int ul2a_mode_ok(void)
{
  const int ok = (ue_fab_mask(g_fab) & UE_FAB_UL) && !g_ul_cover && !(g_fp_on && !atomic_load(&g_fp_sh)) && !g_b6d.on;
  if (!ok && atomic_fetch_add(&g_ul2a_refused_mode, 1) == 0)
    LOG_W(PHY, "[ue_fab] ul2a: UL authority mask %d, UL_COVER %d, F-PUSCH %d, B6d %d: the R5 is not armed (A53 stays the writer)\n",
          (ue_fab_mask(g_fab) & UE_FAB_UL) != 0, g_ul_cover, g_fp_on && !atomic_load(&g_fp_sh), g_b6d.on);
  return ok;
}

/* the arm gate now (UE_thread, outside the lock): connected with an unchanged C-RNTI and no RA in progress, the R5's
  downlink window armed */
static int ul2a_gate_now(void)
{
  NR_UE_MAC_INST_t *mac = get_mac_inst(0);
  int conn = mac && mac->state == UE_CONNECTED && (mac->ra.ra_state == nrRA_UE_IDLE || mac->ra.ra_state == nrRA_SUCCEEDED) && mac->crnti;
  if (mac && (uint32_t)mac->crnti != g_ul2a_rnti) { /* a new C-RNTI = a new scope: the stable time starts again */
    g_ul2a_rnti = (uint32_t)mac->crnti;
    conn = 0;
  }
  const int dl = g_r5s2_on && g_r5s2.armed;
  g_ul2a_g_conn = conn, g_ul2a_g_dl = dl;
  return conn && dl;
}
/* UE_thread, once per slot, right after ul2s_glue_slot (u = the RX slot, U numbering) */
static void ul2a_glue_slot(const UE_nr_rxtx_proc_t *proc)
{
  if (!g_ul2a_on)
    return;
  const uint32_t u = (uint32_t)proc->hfn_rx * 20480u + (uint32_t)(proc->frame_rx & 1023) * 20u + (uint32_t)proc->nr_slot_rx;
  static int rp = 1;
  static uint32_t rp_u;
  if (u - rp_u >= 20u) /* the remoteproc state every 10 ms */
    rp = ue_r5s2_rproc_running(), rp_u = u;
  const int gate = g_ul2a_gate_on ? ul2a_gate_now() : 1;
  if (!g_ul2a_m) {
    if (g_ul2a.gone && !pthread_mutex_trylock(&g_ul2s_mx)) {
      a10_gone_poll(&g_ul2a, rp);
      if (!g_ul2a.gone)
        LOG_I(PHY, "[ue_fab] ul2a: the R5's core is stopped: the A53 sends UL again (gone ends)\n");
      pthread_mutex_unlock(&g_ul2s_mx);
    }
    return;
  }
  if (pthread_mutex_trylock(&g_ul2s_mx)) {
    atomic_fetch_add(&g_ul2a_busy, 1);
    return;
  }
  if (g_ul2a_m && g_ul2s_m && g_ul2s.h->ref_seq) {
    g_ul2a_last_u = u;
    if (!g_ul2a.arm_at_u)
      g_ul2a.arm_at_u = u + (uint32_t)g_ul2a_arm_s * 2000u;
    g_ul2a.lead_us = (uint32_t)atomic_load(&g_ul_guard_us);
    const int st0 = g_ul2a.state;
    if (g_ul2a_gate_on) /* the arm gate */
      a10_gate(&g_ul2a, gate, u, (uint32_t)g_ul2a_stable_s * 2000u);
    a10_slot(&g_ul2a, u, rp, ul2a_mode_ok());
    if (g_ul2a.state != st0)
      LOG_I(PHY, "[ue_fab] ul2a: state %d -> %d at %d.%d (from_u %u, why %d)\n", st0, g_ul2a.state, proc->frame_rx, proc->nr_slot_rx,
            g_ul2a.from_u, g_ul2a.why);
  }
  pthread_mutex_unlock(&g_ul2s_mx);
}

/* OAI's flush_harq_buffers (via ue_fab_fp_harq_flush): the revoke (fence first, then the HARQ epoch) */
static void ul2a_glue_flush(void)
{
  if (!g_ul2a_on)
    return;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2s_m) {
    const int st0 = g_ul2a.state;
    a10_revoke(&g_ul2a, g_ul2a_last_u);
    if (st0 != g_ul2a.state)
      LOG_I(PHY, "[ue_fab] ul2a: OAI's HARQ flush: REVOKE (fence first, then the HARQ epoch) in state %d\n", st0);
  }
  pthread_mutex_unlock(&g_ul2s_mx);
}
/* OAI processed a C-RNTI UL grant (it may send PUSCH again: the re-arm condition after a revoke) */
static void ul2a_glue_grant(void)
{
  if (!g_ul2a_on)
    return;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m)
    a10_ra_ok(&g_ul2a);
  pthread_mutex_unlock(&g_ul2s_mx);
}

/* P10: who sends this slot (A10_P_*), for a slot the A53 would send (verdict 0, UL authority). */
static int ul2a_owner(int frame, int slot, int *tk)
{
  *tk = 0;
  if (!g_ul2a_on)
    return A10_P_A53;
  int o = A10_P_A53;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2s_m && g_ul2s.h->ref_seq) {
    o = a10_owner(&g_ul2a, ul2s_u_now(&g_ul2s, frame, slot));
    *tk = o == A10_P_A53;
  } else if (g_ul2a.gone) {
    g_ul2a.k[A10_K_DTX_GONE]++;
    o = A10_P_DTX;
  }
  pthread_mutex_unlock(&g_ul2s_mx);
  return o;
}
static void ul2a_a53_done(int frame, int slot, int pid, int newdata, int sent, int tk)
{
  if (!g_ul2a_on || !tk)
    return;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2s_m && g_ul2s.h->ref_seq)
    a10_a53_done(&g_ul2a, ul2s_u_now(&g_ul2s, frame, slot), pid, newdata, sent);
  else if (g_ul2a.a_inflight > 0) /* the area left meanwhile: only the count (the A block is unmapped) */
    g_ul2a.a_inflight--;
  pthread_mutex_unlock(&g_ul2s_mx);
}
static int ul2a_prach(int frame, int slot)
{
  if (!g_ul2a_on)
    return 0;
  int r = 0, st0 = -1;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2s_m && g_ul2s.h->ref_seq)
    st0 = g_ul2a.state, r = a10_prach(&g_ul2a, ul2s_u_now(&g_ul2s, frame, slot), g_ul2a_last_u);
  pthread_mutex_unlock(&g_ul2s_mx);
  if (r)
    LOG_W(PHY, "[ue_fab] ul2a: a PRACH in R5-owned slot %d.%d (state %d): a random access after the arm -> REVOKE (fence first, then "
               "the HARQ epoch; the preamble of this slot is DTX, OAI's RA retries)\n", frame, slot, st0);
  return r;
}
/* past the bound the area is 'gone' (every slot DTX until the R5's core stops) */
static void ul2a_pre_detach(void)
{
  if (!g_ul2a_on)
    return;
  pthread_mutex_lock(&g_ul2s_mx);
  const int go = g_ul2a_m && g_ul2s_m && atomic_load(&g_r5s2_map) != g_ul2s_for;
  const int st0 = g_ul2a.state;
  pthread_mutex_unlock(&g_ul2s_mx);
  if (!go)
    return;
  int ok = 0, n = 0;
  for (; n < 500 && !ok; n++) { /* <= 1 s: UE_thread runs the fence's take-back meanwhile (a10_slot) */
    pthread_mutex_lock(&g_ul2s_mx);
    ok = a10_detach_ok(&g_ul2a, g_ul2a_last_u, 2000u);
    pthread_mutex_unlock(&g_ul2s_mx);
    if (!ok)
      usleep(2000);
  }
  pthread_mutex_lock(&g_ul2s_mx);
  a10_detached(&g_ul2a);
  const int st1 = g_ul2a.state, gone = g_ul2a.gone;
  pthread_mutex_unlock(&g_ul2s_mx);
  LOG_I(PHY, "[ue_fab] ul2a: the stage's detach in state %d: %s (state %d after %d ms)\n", st0,
        gone ? "NO take-back within the bound: every UL slot DTX until the R5's core is stopped" : "fenced + taken back first: the A53 sends UL",
        st1, n * 2);
}
/* P10, an R5 slot: the record of OAI's job j (keep = the A53 keeps the slot in OAI: a KEEP record). 0 = posted, -1 = not (DTX) */
static int ul2a_post(const ue_fab_job_t *j, int pid, uint32_t tbs, int newdata, int fk, int keep)
{
  r5s10_rec_t r;
  int rc = -1;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2s_m) {
    const uint32_t tx_u = ul2s_u_now(&g_ul2s, j->frame, j->slot);
    if (!j->w.n || a10_rec_from_job(&r, &j->w.v[0].w, sizeof j->w.v[0], &j->w.v[0].last, sizeof j->w.v[0], j->w.n, tx_u, j->frame, j->slot, j->tag, j->ts,
                                    pid, tbs, newdata, fk)) {
      g_ul2a.k[A10_K_PARSE]++;
      memset(&r, 0, sizeof r), r.tx_u = tx_u, r.frame = (uint16_t)j->frame, r.slot = (uint16_t)j->slot;
      keep = 1; /* a job this parser does not know: the R5 sends nothing for it (KEEP record); the caller DTXes it */
      rc = -2;
    }
    if (keep)
      r.flags |= R5S10_F_KEEP;
    if (keep == 2)
      g_ul2a.k[A10_K_KEEP_R5]++;
    const int p = a10_post(&g_ul2a, &r, (uint32_t)now_us());
    if (rc != -2)
      rc = p;
  }
  pthread_mutex_unlock(&g_ul2s_mx);
  return rc;
}
/* P10: a retransmission's buffer check */
static int ul2a_buf_ok(int frame, int slot, int pid)
{
  if (!g_ul2a_on)
    return 1;
  int ok = 1;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2a_m && g_ul2s_m && g_ul2s.h->ref_seq)
    ok = a10_buf_ok(&g_ul2a, pid, ul2s_u_now(&g_ul2s, frame, slot));
  pthread_mutex_unlock(&g_ul2s_mx);
  return ok;
}

static int ul2a_glue_stats(char *b, int cap)
{
  if (!g_ul2a_on)
    return 0;
  const uint32_t *k = g_ul2a.k;
  const r5s10_rst_t *s = g_ul2a_m ? g_ul2a.rst : NULL;
  const ue_fab_cnt_t *c = g_fab ? ue_fab_counters(g_fab) : NULL;
  return snprintf(b, cap, " ul2a=%d/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u ul2a_age=%u gone=%d"
                  " r5=%u/%u/%u/%u/%u/%u/%u/%u/%u/%u/%u ulv=%u/%u/%u/%u/%u/%u maperr=%u ul2a_gate=%d/%d/%d/%u", g_ul2a.state,
                  k[A10_K_ARMS], k[A10_K_ACKED], k[A10_K_POSTED], k[A10_K_KEEP], k[A10_K_BOXFULL], k[A10_K_DTX_FENCED], k[A10_K_DTX_TAKEN],
                  k[A10_K_DTX_BUF], k[A10_K_A53_UL], k[A10_K_A53_UL_ARMED], k[A10_K_REVOKES], k[A10_K_STALLS], k[A10_K_DEATHS],
                  k[A10_K_REFUSALS], k[A10_K_TAKEBACKS], k[A10_K_RECLAIMED], k[A10_K_REARMS], k[A10_K_RA], k[A10_K_RDSTALLS],
                  k[A10_K_MODEOFFS], k[A10_K_DETACHES], k[A10_K_DTX_GONE], k[A10_K_KEEP_R5], k[A10_K_INFLIGHT_MAX], k[A10_K_TOKEN_WAIT],
                  k[A10_K_SCOPEOFFS], k[A10_K_GATE_WAIT],
                  a10_age(&g_ul2a), g_ul2a.gone, s ? s->mode : 0u,
                  s ? s->k[R5S10_K_JOBS] : 0u, s ? s->k[R5S10_K_PUSCH_SENT] : 0u, s ? s->k[R5S10_K_JOB_EQ] : 0u,
                  s ? s->k[R5S10_K_JOB_DIFF] : 0u,
                  s ? s->k[R5S10_K_DTX_NOBOX] + s->k[R5S10_K_DTX_LATE] + s->k[R5S10_K_DTX_ROOM] + s->k[R5S10_K_DTX_TOKEN] +
                          s->k[R5S10_K_DTX_FENCED] + s->k[R5S10_K_DTX_CLAIM] + s->k[R5S10_K_DTX_BUSY] + s->k[R5S10_K_DTX_SKIP] +
                          s->k[R5S10_K_DTX_NOT] + s->k[R5S10_K_DTX_RS] + s->k[R5S10_K_DTX_PLAN]
                    : 0u,
                  s ? s->k[R5S10_K_SEG_LATE] : 0u, s ? s->k[R5S10_K_JOB_M9RETX] : 0u, s ? s->k[R5S10_K_CFG_DEFER] : 0u,
                  s ? s->k[R5S10_K_LEAD_US] : 0u, s ? s->k[R5S10_K_JOB_M9] : 0u,
                  c ? c->ul_fmt : 0u, c ? c->ul_early : 0u, c ? c->ul_late : 0u, c ? c->ul_rej : 0u, c ? c->ul_missing : 0u, c ? c->ul_dup : 0u,
                  atomic_load(&g_ul2a_maperr),
                  /* the gate (ok / connected / DL window / slots stable so far) */
                  !g_ul2a_gate_on || (g_ul2a.gate_on && g_ul2a.gate_ok), g_ul2a_g_conn, g_ul2a_g_dl,
                  g_ul2a.gate_on && g_ul2a.gate_ok ? g_ul2a.last_cur_u - g_ul2a.gate_u : 0u);
}
#endif
