/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_dmir.h: Reads the R5's copy of the DCI records when the A53's own copy is late.
 */
/* Needs UE_FAB_R5S2=1 (the mirror lives in the page the module ue_fab_r5s2.h maps; nothing here maps or writes anything).
 *
 * In plain words: the R5 reads every DCI group from ring R and copies it, word for word, into a 64-entry table in its carve-out.
 * When P12's wait for the A53's own ring-A copy ends with nothing (host stall), P12 asks this module: is the R5's copy of this slot
 * there, complete, from the R5 we are attached to, fresh? Then (UE_FAB_DMIR=2) the copy goes to OAI's MAC exactly as a ring-A group
 * would (the core's ue_fab_dci_mirror, first wins under the core mutex); the ring-A copy that comes later is compared byte for byte
 * and dropped. UE_FAB_DMIR=1 = shadow: the same take + checks, nothing delivered, only the compare with the late copy; plus (both
 * modes) a sampled compare of on-time slots (every UE_FAB_DMIR_SMP-th board slot, after the MAC delivery).
 *
 * Validity (all must hold, else not used): attached to the R5's r5s2 page and the page valid (r5s2_a53_page_ok); the mirror header's
 * magic; the entry's boot = the attached R5's boot (and the header's); the R5's mirror heartbeat < UE_FAB_DMIR_HB_US (5000) old;
 * entry a20 = the slot's a20; the entry's R5 absolute slot within +-32 of the R5's current slot (ctl->r5_abs: rules out the same a20
 * one lap = 10.24 s earlier); state DONE and both reads of w0 (before / after the body) equal (seqlock: not torn).
 *
 * Knobs (read once at start-up): UE_FAB_DMIR, UE_FAB_DMIR_SMP (32; 0 = no sampled compare), UE_FAB_DMIR_HB_US (5000).
 * In the STATS line smp = sampled on-time slots. */
#ifndef UE_FAB_DMIR_H
#define UE_FAB_DMIR_H
#define R5S4_DMIR_A53_ONLY
#include "r5s4_dmir.h"

static int g_dmir_mode, g_dmir_smp = 32, g_dmir_hb_us = 5000;
enum { DMG_FED = 0, DMG_NONE, DMG_TORN, DMG_STALE, DMG_SHADOW_OK, DMG_BOOT, DMG_HB, DMG_LAP, DMG_NOPAGE, DMG_SMP_N, DMG_SMP_EQ,
       DMG_SMP_DIFF, DMG_SMP_NONE, DMG_N };
static atomic_uint g_dmir_k[DMG_N];
static uint32_t g_dmir_smp_i;

static void ue_dmir_init(void)
{
  const char *e = getenv("UE_FAB_DMIR");
  g_dmir_mode = e ? atoi(e) : 0;
  if (g_dmir_mode < 0 || g_dmir_mode > 2) g_dmir_mode = 0;
  if ((e = getenv("UE_FAB_DMIR_SMP"))) g_dmir_smp = atoi(e) > 0 ? atoi(e) : 0;
  if ((e = getenv("UE_FAB_DMIR_HB_US"))) g_dmir_hb_us = atoi(e) > 0 && atoi(e) <= 100000 ? atoi(e) : 5000;
  if (g_dmir_mode && !g_r5s2_on) {
    LOG_W(PHY, "[ue_fab] dmir: UE_FAB_DMIR=%d needs UE_FAB_R5S2=1 (the R5's page): mirror OFF\n", g_dmir_mode);
    g_dmir_mode = 0;
  }
  LOG_I(PHY, "[ue_fab] dmir: UE_FAB_DMIR=%d (%s) smp %d hb_us %d\n", g_dmir_mode,
        g_dmir_mode == 2 ? "INJECT: the R5's copy of a DCI group P12 missed goes to the MAC" : g_dmir_mode == 1 ? "SHADOW: compare only" : "off",
        g_dmir_smp, g_dmir_hb_us);
}

/* the reader. DMR_OK fills w / *nw. */
enum { DMR_OK = 0, DMR_NONE, DMR_TORN, DMR_BOOT, DMR_HB, DMR_LAP, DMR_NOPAGE };
#ifndef DMIR_TEST_MID
#define DMIR_TEST_MID() do { } while (0)
#endif
static inline int ue_dmir_read(const uint8_t *shm, uint32_t boot, uint32_t a20, uint64_t now_t, uint32_t hb_ticks, uint32_t *w, int *nw)
{
  const r5s4_dmir_hdr_t *h = (const r5s4_dmir_hdr_t *)(shm + R5S4_DMIR_OFF);
  if (h->magic != R5S4_DMIR_MAGIC || h->n != R5S4_DMIR_N || h->wmax != R5S4_DMIR_W)
    return DMR_NOPAGE;
  if (h->boot_id != boot)
    return DMR_BOOT;
  uint32_t hi = h->hb_t_hi, lo = h->hb_t_lo;
  R5MB_RMB();
  if (h->hb_t_hi != hi) hi = h->hb_t_hi, lo = h->hb_t_lo;
  const uint64_t hb = (uint64_t)hi << 32 | lo;
  if (!hb || (now_t > hb && now_t - hb > hb_ticks))
    return DMR_HB;
  const r5s4_dmir_ent_t *e = (const r5s4_dmir_ent_t *)(shm + R5S4_DMIR_ENT_OFF) + a20 % R5S4_DMIR_N;
  const uint32_t w0 = e->w0;
  if (r5s4_dm_a20(w0) != a20 || r5s4_dm_st(w0) == R5S4_DM_NONE)
    return DMR_NONE;
  if (r5s4_dm_st(w0) != R5S4_DM_DONE)
    return DMR_TORN; /* the R5 is writing this very entry */
  R5MB_RMB();
  const uint32_t n = e->nw, eb = e->boot, eabs = e->abs;
  if (n < 8 || n > R5S4_DMIR_W)
    return DMR_TORN;
  for (uint32_t i = 0; i < n; i++)
    w[i] = e->w[i];
  DMIR_TEST_MID();
  R5MB_RMB();
  if (e->w0 != w0)
    return DMR_TORN;
  if (eb != boot)
    return DMR_BOOT;
  const int32_t d = (int32_t)(eabs - ((const r5c_ctl_t *)shm)->r5_abs);
  if (d > 32 || d < -32)
    return DMR_LAP;
  (void)eb, (void)eabs;
  *nw = (int)n;
  return DMR_OK;
}

static inline void dmir_cnt(int r)
{
  atomic_fetch_add(&g_dmir_k[r == DMR_NONE ? DMG_NONE : r == DMR_TORN ? DMG_TORN : DMG_STALE], 1);
  if (r == DMR_BOOT) atomic_fetch_add(&g_dmir_k[DMG_BOOT], 1);
  if (r == DMR_HB) atomic_fetch_add(&g_dmir_k[DMG_HB], 1);
  if (r == DMR_LAP) atomic_fetch_add(&g_dmir_k[DMG_LAP], 1);
  if (r == DMR_NOPAGE) atomic_fetch_add(&g_dmir_k[DMG_NOPAGE], 1);
}

/* P12 (UE_thread), its wait for the ring-A copy ended with nothing: 1 = *d holds the slot's group (the R5's copy, or the ring-A copy
   that came in the meantime); 0 = not delivered (P12's miss path as before) */
static int ue_dmir_p12(int frame, int slot, ue_fab_dci_slot_t *d)
{
  if (!g_dmir_mode)
    return 0;
  static __thread uint32_t w[R5S4_DMIR_W];
  int nw = 0, r;
  const uint32_t a20 = r5s2_a20(frame, slot);
  r5s2_lock();
  if (!g_r5s2.attached || !g_r5s2.shm || !r5s2_a53_page_ok(&g_r5s2))
    r = DMR_NOPAGE;
  else
    r = ue_dmir_read(g_r5s2.shm, g_r5s2.boot_id, a20, r5mb_now(), (uint32_t)g_dmir_hb_us * R5MB_TICKS_PER_US, w, &nw);
  r5s2_unlock();
  if (r != DMR_OK) {
    dmir_cnt(r);
    return 0;
  }
  const int x = ue_fab_dci_mirror(g_fab, frame, slot, w, nw, g_dmir_mode == 2, d, now_us());
  if (x < 0) {
    atomic_fetch_add(&g_dmir_k[DMG_STALE], 1); /* words the core refused (parse / epoch: counted there too) */
    return 0;
  }
  if (g_dmir_mode == 1)
    atomic_fetch_add(&g_dmir_k[DMG_SHADOW_OK], 1);
  else if (x == 1)
    atomic_fetch_add(&g_dmir_k[DMG_FED], 1);
  return x > 0;
}

/* P12 after the MAC got a ring-A group: every g_dmir_smp-th such slot, the R5's copy vs the ring-A words (information + the
   shadow gate's evidence) */
static void ue_dmir_sample(int frame, int slot)
{
  if (!g_dmir_mode || !g_dmir_smp || ++g_dmir_smp_i % (uint32_t)g_dmir_smp)
    return;
  static __thread uint32_t w[R5S4_DMIR_W], wr[R5S4_DMIR_W];
  int nw = 0, r;
  const int nr = ue_fab_dci_raw(g_fab, frame, slot, wr, (int)R5S4_DMIR_W);
  if (!nr)
    return;
  r5s2_lock();
  if (!g_r5s2.attached || !g_r5s2.shm || !r5s2_a53_page_ok(&g_r5s2))
    r = DMR_NOPAGE;
  else
    r = ue_dmir_read(g_r5s2.shm, g_r5s2.boot_id, r5s2_a20(frame, slot), r5mb_now(), (uint32_t)g_dmir_hb_us * R5MB_TICKS_PER_US, w, &nw);
  r5s2_unlock();
  atomic_fetch_add(&g_dmir_k[DMG_SMP_N], 1);
  if (r != DMR_OK)
    atomic_fetch_add(&g_dmir_k[DMG_SMP_NONE], 1);
  else
    atomic_fetch_add(&g_dmir_k[nw == nr && !memcmp(w, wr, (size_t)nw * 4u) ? DMG_SMP_EQ : DMG_SMP_DIFF], 1);
}

static int ue_dmir_stats(char *b, int cap)
{
  if (!g_r5s2_on)
    return 0;
  uint32_t c[UE_FAB_DMK_N];
  ue_fab_dmir_counts(g_fab, c);
#define DK(i) atomic_load(&g_dmir_k[i])
  return snprintf(b, cap, " dmir=%u/%u/%u/%u/%u/%u dmir_x=%d/%u/%u/%u/%u/%u/%u/%u/%u/%u dmir_smp=%u/%u/%u/%u", c[UE_FAB_DMK_FED],
                  c[UE_FAB_DMK_EQ], c[UE_FAB_DMK_DIFF], DK(DMG_NONE), DK(DMG_TORN), DK(DMG_STALE), g_dmir_mode, c[UE_FAB_DMK_RING_WON],
                  c[UE_FAB_DMK_LATE_DROP], DK(DMG_SHADOW_OK), c[UE_FAB_DMK_NOLATE], c[UE_FAB_DMK_PARSE] + c[UE_FAB_DMK_EPOCH], DK(DMG_BOOT),
                  DK(DMG_HB), DK(DMG_LAP), DK(DMG_NOPAGE), DK(DMG_SMP_N), DK(DMG_SMP_EQ), DK(DMG_SMP_DIFF), DK(DMG_SMP_NONE));
#undef DK
}
#endif
