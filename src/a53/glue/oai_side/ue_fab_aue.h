/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_aue.h: F-PUSCH host side: epoch tagging of staging messages and keeping the staging over a harmless re-
 *   configuration.
 */
/* ue_fab_aue.h: two small repairs of F-PUSCH's host side. Included once by ue_fab.c, after ue_fab_c1.h (and
 * ue_fab_h5.h where that exists). 1 UE_FAB_FP_STGFRAME (default 1; 0 = as before): a staging message (UQ1 0x1E)
 * carries the frame + slot of the MAC's TX slot. The fabric does not read these header bits (ue_jobdmx 1.2, beat 1).
 * 2 UE_FAB_FP_KEEP (default 1; 0 = as before), authority only: the A53 goes on sending while the fabric is known to
 * be NOT armed. Nobody sent then (6 ms in a good run, 286 ms in the bad one). What decides is the fabric's own flag:
 * ue_ulgrant.state bit 8 (arm_v = an arm taken, pending or in force; the daemon uses the same bit before it writes
 * tables). Only this process can set it (a c0 "arm"), so "0" stays true until we ask. a session start: read once,
 * next to the epoch register (control thread), before the hooks go live: 0 -> no keep-out at all; b later flushes (a
 * resync): after UE_FAB_FP_KEEP_MS (default 10) without the fabric's confirmation the control thread reads the bit,
 * only after the new epoch is in the register (older messages are then dropped): 0 -> the slots go back to the A53. 1
 * -> the fabric still serves the grants itself: the A53 keeps out, and asks again. The arm itself is unchanged: it
 * still needs the fabric's answer to the new epoch, and the tables are written only after it, as before. STATS "
 * aue=stgframe/keep/start bit/given back/reads/still armed/longest keep-out (ms)". */
#ifndef UE_FAB_AUE_H
#define UE_FAB_AUE_H
static int g_aue_stgframe = 1, g_aue_keep = 1, g_aue_keep_ms = 10;
static atomic_int g_aue_fr, g_aue_sl;             /* the TX slot of the last H5 pass: what a staging message carries */
static atomic_int g_aue_start = -1;               /* arm_v at the session's start: -1 not read, 0 not armed, 1 armed */
static atomic_uint g_aue_ask, g_aue_ans;          /* a read asked for (number) / answered: number << 1 | arm_v */
static atomic_uint g_aue_back, g_aue_reads, g_aue_armed, g_aue_out_ms;
static int64_t g_aue_t_flush, g_aue_t_ask;        /* us, MAC thread under g_fp_mu: the keep-out began / the last read was asked; 0 = none */
static uint8_t g_aue_ep;                          /* the epoch the open read belongs to */
static void aue_init(void)
{
  const char *e;
  if ((e = getenv("UE_FAB_FP_STGFRAME")))
    g_aue_stgframe = atoi(e) != 0;
  if ((e = getenv("UE_FAB_FP_KEEP")))
    g_aue_keep = atoi(e) != 0;
  if ((e = getenv("UE_FAB_FP_KEEP_MS")) && atoi(e) >= 3 && atoi(e) <= 1000)
    g_aue_keep_ms = atoi(e);
  LOG_I(PHY, "[aue] staging messages carry %s; authority: the A53 %s\n", g_aue_stgframe ? "their TX frame (UE_FAB_FP_STGFRAME=1)" : "frame 0 (UE_FAB_FP_STGFRAME=0)",
        g_aue_keep ? "sends until the fabric is armed (UE_FAB_FP_KEEP=1)" : "keeps out of every flush (UE_FAB_FP_KEEP=0)");
}
/* a staging message's header: never a frame older than the last pass (fp_pl's RX frame could lie before the ALIGN frame at its boundary) */
static void aue_job(ue_fab_job_t *j)
{
  if (g_aue_stgframe)
    j->frame = atomic_load_explicit(&g_aue_fr, memory_order_relaxed), j->slot = atomic_load_explicit(&g_aue_sl, memory_order_relaxed);
}
static void aue_pass(int frame, int slot)
{
  atomic_store_explicit(&g_aue_fr, frame, memory_order_relaxed), atomic_store_explicit(&g_aue_sl, slot, memory_order_relaxed);
}
/* control thread: arm_v, or -1 (no answer). Only with fpusch_en 1: ue_ulgrant is then mapped (a refused REGR would switch TX off) */
static int aue_read(void)
{
  char rep[256];
  const char *q = !g_ctl("REGR core=ue_ulgrant reg=state", rep, sizeof rep) ? strstr(rep, " val=") : NULL;
  if (!q)
    return -1;
  atomic_fetch_add(&g_aue_reads, 1);
  return (int)(strtoul(q + 5, NULL, 0) >> 8 & 1);
}
static void aue_start_read(void)
{
  if (!g_aue_keep)
    return;
  atomic_store(&g_aue_start, aue_read());
  LOG_I(PHY, "[aue] the fabric at the session's start: %s\n", atomic_load(&g_aue_start) == 0 ? "not armed" : atomic_load(&g_aue_start) == 1 ? "ARMED (an earlier session): keep out until its flush" : "state not read: keep out until its flush");
}
static void aue_poll(void) /* control thread, every pass (after the epoch's REGW) */
{
  const unsigned a = atomic_load(&g_aue_ask);
  if (!a || atomic_load(&g_aue_ans) >> 1 == (a & 0x7FFFFFFFu))
    return;
  const int v = aue_read();
  if (v >= 0)
    atomic_store(&g_aue_ans, a << 1 | (unsigned)v);
  else
    usleep(10000);
}
/* fp_go_live, under g_fp_mu, before anything is published: 1 = no keep-out */
static int aue_live(void)
{
  if (atomic_load(&g_aue_start) != 0)
    return 0;
  if (!g_aue_keep || g_fph.mode != FPH_MODE_AUTH || g_fph.arm.st != FPA_FLUSH)
    return 0;
  g_fph.arm.st = FPA_OFF, g_fpd.start_flush = 0;
  LOG_I(PHY, "[aue] the fabric is not armed: the A53 goes on sending through the first flush\n");
  return 1;
}
/* the tables go to the daemon only after the fabric confirmed the epoch (before: the keep-out state had the same effect) */
static int aue_tables_ok(void) { return !g_aue_keep || g_fph.mode != FPH_MODE_AUTH || g_fpd.ep_off; }
/* H5, under g_fp_mu, right after the driver: a flush that takes long */
static void aue_slot(void)
{
  const int64_t t = now_us();
  if (g_fph.arm.st != FPA_FLUSH || g_fpd.gave_up) {
    g_aue_t_flush = g_aue_t_ask = 0;
    return;
  }
  if (!g_aue_t_flush)
    g_aue_t_flush = t;
  const unsigned ms = (unsigned)((t - g_aue_t_flush) / 1000);
  if (ms > atomic_load(&g_aue_out_ms))
    atomic_store(&g_aue_out_ms, ms);
  if (!g_aue_keep || g_fph.mode != FPH_MODE_AUTH)
    return;
  if (g_aue_t_ask && g_aue_ep != g_fph.epoch)
    g_aue_t_ask = 0; /* another epoch since: its own read */
  if (g_aue_t_ask) {
    const unsigned n = atomic_load(&g_aue_ans);
    if (n >> 1 != (atomic_load(&g_aue_ask) & 0x7FFFFFFFu))
      return;
    if (n & 1) {
      if (t - g_aue_t_ask >= (int64_t)g_aue_keep_ms * 1000)
        g_aue_t_ask = 0, atomic_fetch_add(&g_aue_armed, 1);
      return;
    }
    g_fph.arm.st = FPA_OFF, g_fph.arm.dis_v = 0, g_aue_t_ask = g_aue_t_flush = 0;
    if (atomic_fetch_add(&g_aue_back, 1) < 32)
      LOG_W(PHY, "[aue] no flush confirmation for %u ms (epoch %u) and the fabric is not armed: the A53 sends again\n", ms, g_fph.epoch);
    return;
  }
  if (ms >= (unsigned)g_aue_keep_ms && g_fpd.ep_ack_v && g_fpd.ep_ack == g_fph.epoch)
    g_aue_ep = g_fph.epoch, g_aue_t_ask = t, atomic_fetch_add(&g_aue_ask, 1);
}
static int aue_stats(char *b, int n)
{
  return snprintf(b, (size_t)n, " aue=%d/%d/%d/%u/%u/%u/%u", g_aue_stgframe, g_aue_keep, atomic_load(&g_aue_start), atomic_load(&g_aue_back),
                  atomic_load(&g_aue_reads), atomic_load(&g_aue_armed), atomic_load(&g_aue_out_ms));
}
#endif
