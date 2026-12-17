/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_r5s2.h: Glue of the claim protocol: maps the R5's page and asks before every downlink job.
 */
/* Included by executables/ue_fab.c. Protocol: r5s2_page.h / r5s2_a53.h.
 *
 * In plain words:
 *  - The stage writes /dev/shm/ue_r5s2.json ({"approval": "R5S1_APPROVED_A2=yes", "pa": <the R5's carve-out>, ...}) once the R5 runs
 *    ue_r5_s2.elf. The glue's log thread (never UE_thread) finds it, maps the R5's page (/dev/mem, O_SYNC = Normal-NC, as the agent),
 *    checks the magic / firmware id and publishes the mapping to UE_thread. Removing the file (or "detach": 1 in it) = the stage's stop.
 *  - On UE_thread, once per slot (ue_fab_pre): the glue heartbeat; the window: armed UE_FAB_R5S2_ARM_MS after the attach (from >= 4
 *    slots ahead and past every slot an earlier R5 boot may own), re-armed with the new epoch after every resync, revoked when the R5
 *    is silent for 20 ms (re-armed only for a new boot), detached (after 100 ms of steals) on the stage's stop.
 *  - Before the glue would send a slot's PDCCH job (ue_fab_pre) or PDSCH job (P7, codeword 0), it asks
 *    r5s2_a53_decide: R5 owner = the glue sends nothing, marks the slot as sent (P12 waits for the DCI group; PDCCH)
 *    or registers the TB entry with the R5's tag (the TB record matches it; PDSCH); Knobs (read once at start-up;
 *    need UE_FAB on): UE_FAB_R5S2=1, UE_FAB_R5S2_FILE (/dev/shm/ue_r5s2.json), UE_FAB_R5S2_ARM_MS (2000),
 *    UE_FAB_R5S2_PARTS (3 = PDSCH | PDCCH), UE_FAB_R5S2_VIS_US (3: the visibility wait of the claim / steal pair,
 *    both CPUs), UE_FAB_R5S2_MEM.
 * T(n) unknown (0) or the bound already past: no wait. Three waits in a row that ended without an R5 answer (timeout
 *   / gone) stop the waiting for 1 s (backoff). PDCCH: never waits.
 *   Knobs: UE_FAB_R5S2_G5W (1 = on, the default in this binary; 0 = the decision without the wait, for comparison),
 *   UE_FAB_R5S2_G5W_US (500), UE_FAB_R5S2_G5W_CAP_US (400). */
#ifndef UE_FAB_R5S2_H
#define UE_FAB_R5S2_H
#include <fcntl.h>
#include <sys/mman.h>
#include <pthread.h>
#include "r5s2_a53.h"

static int g_r5s2_on;                     /* UE_FAB_R5S2 */
static char g_r5s2_file[192] = "/dev/shm/ue_r5s2.json";
static char g_r5s2_mem[192] = "/dev/mem";
static char g_r5s2_rproc[192] = "/sys/class/remoteproc";
static int g_r5s2_probe_only, g_r5s2_probe_s = 2, g_r5s2_vis_refused;
static int g_r5s2_arm_ms = 2000, g_r5s2_parts = 3, g_r5s2_vis_us = 3;
static _Atomic(uint8_t *) g_r5s2_map;     /* published by the log thread, taken over by UE_thread */
static _Atomic uint32_t g_r5s2_detach_req;/* the attach file is gone / says detach (log thread -> UE_thread) */
static r5s2_a53_t g_r5s2;                 /* UE_thread only */
static int64_t g_r5s2_t_att;
static uint32_t g_r5s2_boot, g_r5s2_epoch;
static atomic_uint g_r5s2_k[20];          /* 0 pd r5, 1 pd a53, 2 pc r5, 3 pc a53, 4 ndi_diff, 5 vdiff, 6 r5dead, 7 detach, 8 maperr, 9 boots,
                                             10 attached, 11 armed, 12 pd_oai_r5sent, 13 pc_audit_skip, 14 no running R5,
                                             15 ever attached, 16 ever armed */
static uint8_t *g_r5s2_cur;               /* UE_thread's mapping (released only after the detach) */
/* r5s2_a53_attach clears the header's own */
static int g_r5s2_g5w = 1, g_r5s2_g5w_us = 500, g_r5s2_g5w_cap_us = 400;
static atomic_uint g_r5s2_w[6];           /* G5W_ENTER .. G5W_GONE */
static atomic_uint g_r5s2_w_boff[2];      /* 0 backoffs started, 1 PDSCH decisions without a wait during a backoff */
static uint64_t g_r5s2_w_max;             /* the longest wait (ticks), UE_thread only */
static int g_r5s2_w_streak;               /* waits in a row that ended without an R5 answer (timeout / gone) */
static int64_t g_r5s2_w_boff_until;       /* now_us() until which no wait (backoff) */
/* ue_fab_tag_split: declared in hfsrc/ue_fab.h (the core) */

static void ue_r5s2_init(void)
{
  const char *e = getenv("UE_FAB_R5S2");
  g_r5s2_on = e && atoi(e) == 1;
  if (!g_r5s2_on)
    return;
  if ((e = getenv("UE_FAB_R5S2_FILE")) && *e) snprintf(g_r5s2_file, sizeof g_r5s2_file, "%s", e);
  if ((e = getenv("UE_FAB_R5S2_ARM_MS"))) g_r5s2_arm_ms = atoi(e);
  if ((e = getenv("UE_FAB_R5S2_PARTS"))) g_r5s2_parts = atoi(e) & 3;
  if ((e = getenv("UE_FAB_R5S2_VIS_US"))) g_r5s2_vis_us = atoi(e);
  if ((e = getenv("UE_FAB_R5S2_MEM")) && *e) snprintf(g_r5s2_mem, sizeof g_r5s2_mem, "%s", e);
  if ((e = getenv("UE_FAB_R5S2_RPROC")) && *e) snprintf(g_r5s2_rproc, sizeof g_r5s2_rproc, "%s", e);
  if ((e = getenv("UE_FAB_R5S2_PROBE_ONLY"))) g_r5s2_probe_only = atoi(e) == 1;
  if ((e = getenv("UE_FAB_R5S2_PROBE_S"))) g_r5s2_probe_s = atoi(e) > 0 ? atoi(e) : 2;
  if (g_r5s2_vis_us < 0 || g_r5s2_vis_us > 100) g_r5s2_vis_us = 3;
  if ((e = getenv("UE_FAB_R5S2_G5W"))) g_r5s2_g5w = atoi(e) != 0;
  if ((e = getenv("UE_FAB_R5S2_G5W_US"))) g_r5s2_g5w_us = atoi(e);
  if ((e = getenv("UE_FAB_R5S2_G5W_CAP_US"))) g_r5s2_g5w_cap_us = atoi(e);
  if (g_r5s2_g5w_us < 0 || g_r5s2_g5w_us > 2000) g_r5s2_g5w_us = 500;
  if (g_r5s2_g5w_cap_us < 0 || g_r5s2_g5w_cap_us > 1000) g_r5s2_g5w_cap_us = 400;
  LOG_I(PHY, "[ue_fab] UE_FAB_R5S2_G5W=%d (PDSCH: read-only wait for the R5's decision until min(T + %d us, now + %d us); 3 waits "
        "without an answer -> 1 s without waiting)\n", g_r5s2_g5w, g_r5s2_g5w_us, g_r5s2_g5w_cap_us);
  ue_fab_tag_split = 1;
  LOG_I(PHY, "[ue_fab] r5s2: UE_FAB_R5S2=1 file %s arm_ms %d parts %d vis_us %d (the A53's tags keep bit 23 = 0)\n", g_r5s2_file,
        g_r5s2_arm_ms, g_r5s2_parts, g_r5s2_vis_us);
}

/* attach only to a page of a RUNNING ue_r5_s2.elf (a stopped R5's memory is Linux's again) */
static int ue_r5s2_rproc_running(void)
{
  char p[320], b[64];
  for (int i = 0; i < 8; i++) {
    snprintf(p, sizeof p, "%s/remoteproc%d/firmware", g_r5s2_rproc, i);
    FILE *f = fopen(p, "r");
    if (!f) continue;
    const int okf = fgets(b, sizeof b, f) && !strncmp(b, "ue_r5_s2.elf", 12);
    fclose(f);
    if (!okf) continue;
    snprintf(p, sizeof p, "%s/remoteproc%d/state", g_r5s2_rproc, i);
    if (!(f = fopen(p, "r"))) continue;
    const int run = fgets(b, sizeof b, f) && !strncmp(b, "running", 7);
    fclose(f);
    if (run) return 1;
  }
  return 0;
}
/* r5s2_page.h R5S2_AGENT_PROBE_OFF. The glue only READS its published result for the arm gate: no spinning in any UE
  thread (a ping-pong inside the glue made the log thread and the R5 spin). The lock serialises every
  page write with UE_thread's leave. */
static pthread_mutex_t g_r5s2_mu = PTHREAD_MUTEX_INITIALIZER;
static void r5s2_lock(void) { pthread_mutex_lock(&g_r5s2_mu); }
static void r5s2_unlock(void) { pthread_mutex_unlock(&g_r5s2_mu); }
static _Atomic int g_r5s2_probe_state;   /* 0 none, 1 waiting for the agent's result, 3 the agent's probe is done (>= 10 000 each way) */
static _Atomic uint32_t g_r5s2_p9999[2];  /* ticks (signed): the agent's p99.99 upper bounds a2r, r2a */
static _Atomic uint64_t g_r5s2_probe_kept, g_r5s2_probe_disc;
static void ue_r5s2_probe_read(void)
{
  r5s2_lock();
  if (g_r5s2.attached && !g_r5s2.nowrite) {
    volatile const uint32_t *ap = (volatile const uint32_t *)(g_r5s2.shm + R5S2_AGENT_PROBE_OFF);
    const uint32_t done = ap[R5S2_AP_DONE];
    __sync_synchronize();
    atomic_store(&g_r5s2_p9999[0], ap[R5S2_AP_A2R]), atomic_store(&g_r5s2_p9999[1], ap[R5S2_AP_R2A]);
    atomic_store(&g_r5s2_probe_kept, ap[R5S2_AP_N]), atomic_store(&g_r5s2_probe_disc, ap[R5S2_AP_DISC]);
    if (done == 1 && atomic_load(&g_r5s2_probe_state) == 1) atomic_store(&g_r5s2_probe_state, 3);
  }
  r5s2_unlock();
}

/* log thread (every 20 ms): attach / detach requests from the stage's file; the probe batches */
static void ue_r5s2_poll_file(void)
{
  if (!g_r5s2_on)
    return;
  const int64_t t = now_us();
  ue_r5s2_probe_read(); /* the agent's probe result (read only) */
  static int64_t last;
  if (t - last < 200000)
    return;
  last = t;
  char buf[512] = {0};
  FILE *f = fopen(g_r5s2_file, "r");
  if (f) {
    (void)!fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
  }
  const int want = f && strstr(buf, "\"R5S1_APPROVED_A2=yes\"") && !strstr(buf, "\"detach\": 1");
  if (!want) {
    if (atomic_load(&g_r5s2_map) || g_r5s2_cur)
      atomic_store(&g_r5s2_detach_req, 1);
    return;
  }
  if (atomic_load(&g_r5s2_map))
    return; /* one mapping until UE_thread has detached from it */
  if (!ue_r5s2_rproc_running()) { /* never map a stopped R5's (freed) memory */
    atomic_fetch_add(&g_r5s2_k[14], 1);
    return;
  }
  const char *p = strstr(buf, "\"pa\":");
  if (!p) return;
  const unsigned long long pa = strtoull(p + 5, NULL, 0);
  if (!pa || (pa & 0x3FFFFull) || pa >= 0x80000000ull) {
    atomic_fetch_add(&g_r5s2_k[8], 1);
    return;
  }
  const int fd = open(g_r5s2_mem, O_RDWR | O_SYNC);
  if (fd < 0) { atomic_fetch_add(&g_r5s2_k[8], 1); return; }
  void *m = mmap(NULL, 0x40000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)pa);
  close(fd);
  if (m == MAP_FAILED) { atomic_fetch_add(&g_r5s2_k[8], 1); return; }
  const r5c_ctl_t *c = m;
  const r5s2_hdr_t *h = (const r5s2_hdr_t *)((uint8_t *)m + R5S2_OFF);
  if (c->magic != R5C_MAGIC || c->r5_fw_id != R5S2_FW_ID || h->magic != R5S2_MAGIC) {
    munmap(m, 0x40000);
    atomic_fetch_add(&g_r5s2_k[8], 1);
    return;
  }
  atomic_store(&g_r5s2_detach_req, 0);
  atomic_store(&g_r5s2_map, (uint8_t *)m);
}

static void ue_r5s2_slot(int frame, int slot)
{
  if (!g_r5s2_on)
    return;
  const uint32_t a20 = r5s2_a20(frame, slot);
  r5s2_lock();
  uint8_t *m = atomic_load(&g_r5s2_map);
  if (m && m != g_r5s2_cur && !g_r5s2.attached) { /* a new page (first attach or a new R5 boot after a detach) */
    if (r5s2_a53_attach(&g_r5s2, m, (uint32_t)getpid()) == 0) {
      g_r5s2_cur = m, g_r5s2_t_att = now_us(), g_r5s2_boot = g_r5s2.boot_id;
      g_r5s2.vis_ticks = (uint32_t)g_r5s2_vis_us * R5MB_TICKS_PER_US;
      atomic_fetch_add(&g_r5s2_k[9], 1);
      atomic_store(&g_r5s2_k[10], 1), atomic_store(&g_r5s2_k[15], 1);
      atomic_store(&g_r5s2_probe_state, 1); /* the agent's probe result before any arm (both modes) */
      LOG_I(PHY, "[ue_fab] r5s2: attached to the R5's page (boot %u); probe, then the window (%s)\n", g_r5s2.boot_id,
            g_r5s2_probe_only ? "PROBE ONLY: never armed" : "armed when the probe passes");
    } else
      atomic_fetch_add(&g_r5s2_k[8], 1);
  }
  if (g_r5s2.attached && r5s2_a53_detach_poll(&g_r5s2))
    LOG_I(PHY, "[ue_fab] r5s2: left the page (%s)\n", g_r5s2.det_why == R5S2_DET_QUIESCE ? "quiesce request: one ack write"
          : g_r5s2.det_why == R5S2_DET_PAGE ? "the page is not the R5's any more: no write" : "stage detach");
  if (g_r5s2.attached) {
    const int alive = r5s2_a53_tick(&g_r5s2, (int32_t)a20); /* may leave the page (quiesce / dead R5 / invalid page) */
    if (!g_r5s2.attached) {
      if (g_r5s2.det_why == R5S2_DET_R5DEAD) atomic_fetch_add(&g_r5s2_k[6], 1);
      LOG_W(PHY, "[ue_fab] r5s2: left the page without a write (%s): the old R5's last slots + %u stay its own, the A53 sends the rest\n",
            g_r5s2.det_why == R5S2_DET_R5DEAD ? "the R5 is silent > 20 ms" : g_r5s2.det_why == R5S2_DET_PAGE ? "the page is not the R5's any more"
            : "quiesce request: one ack write", R5S2_HOLD_SLOTS);
    }
    (void)alive;
  }
  if (!g_r5s2.attached) {
    if (g_r5s2_cur) { /* left: the final copy / hold is ours, release the mapping (the R5's memory may be freed next) */
      munmap(g_r5s2_cur, 0x40000);
      atomic_store(&g_r5s2_map, NULL);
      g_r5s2_cur = NULL;
      atomic_store(&g_r5s2_k[10], 0), atomic_store(&g_r5s2_k[11], 0);
    }
    r5s2_unlock();
    return;
  }
  if (g_r5s2.dbl_seen && g_r5s2.armed) { /* a double was seen: revoke at once, never re-arm */
    r5s2_a53_revoke(&g_r5s2);
    atomic_store(&g_r5s2_k[11], 0);
    LOG_E(PHY, "[ue_fab] r5s2: DOUBLE detected (pd %llu pc %llu): window revoked for good\n", (unsigned long long)g_r5s2.n_dbl[0],
          (unsigned long long)g_r5s2.n_dbl[1]);
  }
  if (atomic_load(&g_r5s2_detach_req) && !g_r5s2.detaching) {
    r5s2_a53_detach_begin(&g_r5s2);
    atomic_fetch_add(&g_r5s2_k[7], 1);
    LOG_I(PHY, "[ue_fab] r5s2: detach requested: window revoked, steals go on for 100 ms\n");
  }
  if (g_r5s2.detaching || g_r5s2.dbl_seen || g_r5s2_probe_only) {
    r5s2_unlock();
    return;
  }
  const uint32_t ep = (uint32_t)ue_fab_epoch(g_fab) & 0xFFu;
  if (g_r5s2.armed && ep != g_r5s2_epoch) { /* a resync: the old epoch's tags are dropped by the core anyway */
    r5s2_a53_revoke(&g_r5s2);
    r5s2_a53_arm(&g_r5s2, r5s2_a53_min_from(&g_r5s2, a20), ep, (uint32_t)g_r5s2_parts);
    g_r5s2_epoch = ep;
  } else if (!g_r5s2.armed && !g_r5s2_vis_refused && atomic_load(&g_r5s2_probe_state) == 3 &&
             now_us() - g_r5s2_t_att >= (int64_t)g_r5s2_arm_ms * 1000) {
    /* arm only if the agent's measured p99.99 a2r + r2a (2x the double-free bound (a2r + r2a) / 2) fits the wait */
    const int64_t need = (int64_t)(int32_t)atomic_load(&g_r5s2_p9999[0]) + (int32_t)atomic_load(&g_r5s2_p9999[1]);
    if (need > (int64_t)g_r5s2.vis_ticks) {
      g_r5s2_vis_refused = 1;
      g_r5s2.h->vis_refused = 1;
      LOG_E(PHY, "[ue_fab] r5s2: NOT armed: measured store-to-visible p99.99 a2r %.2f + r2a %.2f us > the wait %d us\n",
            (int32_t)atomic_load(&g_r5s2_p9999[0]) / 100.0, (int32_t)atomic_load(&g_r5s2_p9999[1]) / 100.0, g_r5s2_vis_us);
    } else {
      r5s2_a53_arm(&g_r5s2, r5s2_a53_min_from(&g_r5s2, a20), ep, (uint32_t)g_r5s2_parts);
      g_r5s2_epoch = ep;
      atomic_store(&g_r5s2_k[11], 1), atomic_store(&g_r5s2_k[16], 1);
      LOG_I(PHY, "[ue_fab] r5s2: window armed from a20 %u (epoch %u, parts %d; probe p99.99 a2r %.2f r2a %.2f us, wait %d us; UL-only mask %05x)\n",
            (a20 + 4u) % R5S2_A20, ep, g_r5s2_parts, (int32_t)atomic_load(&g_r5s2_p9999[0]) / 100.0, (int32_t)atomic_load(&g_r5s2_p9999[1]) / 100.0,
            g_r5s2_vis_us, g_r5s2.ulmask & 0xFFFFFu); /* DDDSU = 84210 (slots 4 / 9 / 14 / 19) */
    }
  }
  r5s2_unlock();
}

/* 0 = unknown -> a PDSCH slot first waits (read only) for the R5's decision, bounded (see the header comment) */
static inline int ue_r5s2_owns_t(int cls, int frame, int slot, int64_t T_us, uint32_t *tag)
{
  if (!g_r5s2_on || (!g_r5s2.attached && !g_r5s2.snap_ok && !(g_r5s2.hold[cls] & R5S2_V)))
    return 0;
  uint64_t wu = 0;
  int64_t tn = 0;
  if (g_r5s2_g5w && cls == R5S2_C_PD && T_us > 0 && g_r5s2.attached && g_r5s2.armed) {
    tn = now_us();
    if (tn < g_r5s2_w_boff_until)
      atomic_fetch_add(&g_r5s2_w_boff[1], 1);
    else {
      int64_t rel = T_us + g_r5s2_g5w_us - tn;
      if (rel > g_r5s2_g5w_cap_us) rel = g_r5s2_g5w_cap_us;
      if (rel > 0) wu = r5mb_now() + (uint64_t)rel * R5MB_TICKS_PER_US;
    }
  }
  r5s2_lock();
  const int own = (wu ? r5s2_a53_decide_w(&g_r5s2, cls, r5s2_a20(frame, slot), wu, tag)
                      : r5s2_a53_decide(&g_r5s2, cls, r5s2_a20(frame, slot), tag)) == R5S2_OWN_R5;
  const int lw = wu ? g_r5s2.last_w : -1;
  if (wu && g_r5s2.w_ticks_max[cls] > g_r5s2_w_max) g_r5s2_w_max = g_r5s2.w_ticks_max[cls];
  r5s2_unlock();
  if (lw > G5W_ENTER && lw <= G5W_GONE) { /* a wait happened: its outcome; 3 in a row without an R5 answer -> 1 s backoff */
    atomic_fetch_add(&g_r5s2_w[G5W_ENTER], 1), atomic_fetch_add(&g_r5s2_w[lw], 1);
    if (lw == G5W_TIMEOUT || lw == G5W_GONE) {
      if (++g_r5s2_w_streak >= 3) {
        g_r5s2_w_streak = 0, g_r5s2_w_boff_until = now_us() + 1000000;
        atomic_fetch_add(&g_r5s2_w_boff[0], 1);
      }
    } else
      g_r5s2_w_streak = 0;
  }
  atomic_fetch_add(&g_r5s2_k[cls == R5S2_C_PD ? (own ? 0 : 1) : (own ? 2 : 3)], 1);
  return own;
}
static inline int ue_r5s2_owns(int cls, int frame, int slot, uint32_t *tag) { return ue_r5s2_owns_t(cls, frame, slot, 0, tag); }
/* the R5's new-data bit of a slot it SENT (-1 unknown) */
static inline int ue_r5s2_ndi(uint32_t a20)
{
  if (!g_r5s2.attached || !r5s2_a53_page_ok(&g_r5s2))
    return -1;
  const r5s2_ent_t *e = &g_r5s2.tab[R5S2_C_PD][a20 % R5S2_NTAB];
  const uint32_t w0 = e->w0;
  return r5s2_ent_a20(w0) == a20 && r5s2_ent_st(w0) == R5S2_E_SENT ? (int)((e->info >> 7) & 1u) : -1;
}
/* the R5's tag of a PDSCH slot it SENT (1), else 0 (not attached / no entry / not SENT) */
static inline int ue_r5s2_sent_tag(uint32_t a20, uint32_t *tag)
{
  if (!g_r5s2.attached || !r5s2_a53_page_ok(&g_r5s2))
    return 0;
  const r5s2_ent_t *e = &g_r5s2.tab[R5S2_C_PD][a20 % R5S2_NTAB];
  const uint32_t w0 = e->w0;
  R5MB_RMB();
  const uint32_t tg = e->tag;
  R5MB_RMB();
  if (e->w0 != w0 || r5s2_ent_a20(w0) != a20 || r5s2_ent_st(w0) != R5S2_E_SENT || !tg)
    return 0;
  *tag = tg;
  return 1;
}
static int ue_r5s2_stats(char *b, int cap)
{
  if (!g_r5s2_on)
    return 0;
  static const char *const dn[R5S2_D_N] = {R5S2_D_NAMES};
  int k = snprintf(b, cap, " r5s2=%u/%u/%u/%u/%u/%u pd=%u/%u pc=%u/%u", atomic_load(&g_r5s2_k[10]), atomic_load(&g_r5s2_k[11]), g_r5s2.gen,
                   atomic_load(&g_r5s2_k[9]), atomic_load(&g_r5s2_k[15]), atomic_load(&g_r5s2_k[16]), atomic_load(&g_r5s2_k[0]),
                   atomic_load(&g_r5s2_k[1]), atomic_load(&g_r5s2_k[2]), atomic_load(&g_r5s2_k[3]));
  {
    static const char *const wn[] = {R5S2_DET_NAMES};
    k += snprintf(b + k, cap - k, " dbl=%llu/%llu audit=%llu/%llu det=%s vis=%.2f/%.2f n=%llu/%llu refused=%d probe=%s",
                  (unsigned long long)g_r5s2.n_dbl[0], (unsigned long long)g_r5s2.n_dbl[1], (unsigned long long)g_r5s2.n_audit[0],
                  (unsigned long long)g_r5s2.n_audit[1], wn[g_r5s2.det_why >= 0 && g_r5s2.det_why <= 5 ? g_r5s2.det_why : 0],
                  (int32_t)atomic_load(&g_r5s2_p9999[0]) / 100.0, (int32_t)atomic_load(&g_r5s2_p9999[1]) / 100.0,
                  (unsigned long long)atomic_load(&g_r5s2_probe_kept), (unsigned long long)atomic_load(&g_r5s2_probe_disc), g_r5s2_vis_refused,
                  g_r5s2_probe_only ? "only" : "gate");
  }
  for (int c = 0; c < R5S2_NC && k < cap - 40; c++) {
    k += snprintf(b + k, cap - k, c ? " |" : " dec=");
    for (int i = 0; i < R5S2_D_N && k < cap - 24; i++)
      if (g_r5s2.n_dec[c][i])
        k += snprintf(b + k, cap - k, " %s:%llu", dn[i], (unsigned long long)g_r5s2.n_dec[c][i]);
  }
  if (k < cap - 120)
    k += snprintf(b + k, cap - k, " ndi_diff=%u vdiff=%u steal_us_max=%.1f r5dead=%u detach=%u maperr=%u oai_r5sent=%u",
                  atomic_load(&g_r5s2_k[4]), atomic_load(&g_r5s2_k[5]), g_r5s2.steal_ticks_max / (double)R5MB_TICKS_PER_US,
                  atomic_load(&g_r5s2_k[6]), atomic_load(&g_r5s2_k[7]), atomic_load(&g_r5s2_k[8]), atomic_load(&g_r5s2_k[12]));
  if (k < cap - 120)
    k += snprintf(b + k, cap - k, " g5w=%u/%u/%u/%u/%u/%u/%.0f g5w_boff=%u/%u g5w_on=%d", atomic_load(&g_r5s2_w[0]),
                  atomic_load(&g_r5s2_w[1]), atomic_load(&g_r5s2_w[2]), atomic_load(&g_r5s2_w[3]), atomic_load(&g_r5s2_w[4]),
                  atomic_load(&g_r5s2_w[5]), g_r5s2_w_max / (double)R5MB_TICKS_PER_US, atomic_load(&g_r5s2_w_boff[0]),
                  atomic_load(&g_r5s2_w_boff[1]), g_r5s2_g5w);
  return k;
}
#endif
