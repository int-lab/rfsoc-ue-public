/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_ul2s.h: Glue of the copy of uplink SDUs for the R5.
 */
/* UE_FAB_UL2_FIRST (0 / 1 / 2, default unset = the R5's default 1) written into the UL-2 header (rsv[0]) at
 * attach = the R5's UL-grant-first mode (r5s6_ul2.c r5s9_group_begin); the staging put itself is fixed in r5u2.h (no
 * uncached read-back, 8-byte stores). */
/* ONE knob, default off (off = no state, no mapping, no call does anything, the STATS line unchanged)
 *
 *   UE_FAB_UL2S=1 (needs UE_FAB_R5S2=1: the R5's carve-out address comes from the stage's attach file): the log
 *                  thread maps the UL-2 area of a RUNNING ue_r5_s2.elf whose r5s6 page says ON (pa + 0x40000, 256 KiB,
 *                  /dev/mem O_SYNC = Normal-NC) and initialises the r5u2 A53 block + header (r5s6_ul2s_core.h
 *                  ul2s_attach, armed). Then: OAI's MAC, every C-RNTI UL DCI it configured a PUSCH for (0_0 and 0_1;
 *                  OAI is taken as having processed every DCI up to RX slot - 2) The A53 stays the only UL job
 *                  writer: nothing here changes OAI's TB or the job; the R5 only packs its shadow copy. One mutex
 *                  around every call (the MAC's two threads + UE_thread); UE_thread only TRY-locks (busy = the slot's
 *                  update skipped, counted). STATS: " ul2s=att/pulls/sdus/resync/parse/win/miss/ndi_diff/nopre/busy". */
#ifndef UE_FAB_UL2S_H
#define UE_FAB_UL2S_H
#include "executables/r5s6_ul2s_oai.h"
#include "executables/r5s6_page.h"

static int g_ul2s_on;
static int g_ul2s_first = -1;              /* UE_FAB_UL2_FIRST (the R5's UL-first mode, hdr rsv[0]); -1 = not written (the R5's default) */
static ul2s_t g_ul2s;                      /* under g_ul2s_mx */
static uint8_t *g_ul2s_m;                  /* the mapping (under g_ul2s_mx) */
static uint8_t *g_ul2s_for;
static pthread_mutex_t g_ul2s_mx = PTHREAD_MUTEX_INITIALIZER;
static atomic_uint g_ul2s_busy, g_ul2s_maperr;

static void ul2s_glue_init(void)
{
  const char *e = getenv("UE_FAB_UL2S");
  g_ul2s_on = e && atoi(e) == 1 && g_r5s2_on;
  { /* the R5's UL grant first mode */
    const char *f = getenv("UE_FAB_UL2_FIRST");
    if (f && *f >= '0' && *f <= '2' && !f[1])
      g_ul2s_first = *f - '0';
    if (g_ul2s_on)
      LOG_I(PHY, "[ue_fab] ul2: UE_FAB_UL2_FIRST=%d (the R5's UL-first mode; -1 = its default)\n", g_ul2s_first);
  }
  if (g_ul2s_on)
    LOG_I(PHY, "[ue_fab] ul2: UE_FAB_UL2S=1 (the R5's UL-2 shadow: staging copy of OAI's pulls, pull records, NB1 view; the A53 "
               "still sends every UL job)\n");
  else if (e && atoi(e) == 1)
    LOG_W(PHY, "[ue_fab] ul2: UE_FAB_UL2S=1 needs UE_FAB_R5S2=1: off\n");
}

static void ul2s_poll_map(void)
{
  if (!g_ul2s_on)
    return;
  uint8_t *pg = atomic_load(&g_r5s2_map);
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2s_m && pg != g_ul2s_for) { /* the stage detached / a new boot: leave */
    ul2s_detach(&g_ul2s);
    munmap(g_ul2s_m, R5S6_MAP_BYTES);
    g_ul2s_m = NULL, g_ul2s_for = NULL;
    LOG_I(PHY, "[ue_fab] ul2: left the UL-2 area\n");
  }
  pthread_mutex_unlock(&g_ul2s_mx);
  if (!pg || g_ul2s_m)
    return;
  const r5s6_page_t *p6 = (const r5s6_page_t *)(pg + R5S6_OFF);
  if (p6->magic != R5S6_MAGIC || p6->k[R5S6_K_STATE] != R5S6_ST_ON || p6->k[R5S6_K_SHM_LEN] < R5S6_SHM_BYTES)
    return; /* an image without the UL-2 part, or its carve-out is not the 1-MiB one: the shadow stays off */
  char buf[512] = {0};
  FILE *f = fopen(g_r5s2_file, "r");
  if (!f)
    return;
  (void)!fread(buf, 1, sizeof buf - 1, f);
  fclose(f);
  const char *p = strstr(buf, "\"pa\":");
  if (!p)
    return;
  const unsigned long long pa = strtoull(p + 5, NULL, 0);
  if (!pa || (pa & (R5S6_SHM_BYTES - 1u)) || pa >= 0x80000000ull || !ue_r5s2_rproc_running()) {
    atomic_fetch_add(&g_ul2s_maperr, 1);
    return;
  }
  const int fd = open(g_r5s2_mem, O_RDWR | O_SYNC);
  if (fd < 0) { atomic_fetch_add(&g_ul2s_maperr, 1); return; }
  void *m = mmap(NULL, R5S6_MAP_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)(pa + R5S6_UL2_OFF));
  close(fd);
  if (m == MAP_FAILED) { atomic_fetch_add(&g_ul2s_maperr, 1); return; }
  pthread_mutex_lock(&g_ul2s_mx);
  ul2s_attach(&g_ul2s, (uint8_t *)m, 7u , (uint32_t)getpid());
  if (g_ul2s_first >= 0)
    R5U2_ST32(g_ul2s.h->rsv[0], 0x55460000u | (uint32_t)g_ul2s_first);
  g_ul2s_m = (uint8_t *)m, g_ul2s_for = pg;
  pthread_mutex_unlock(&g_ul2s_mx);
  LOG_I(PHY, "[ue_fab] ul2: attached to the UL-2 area at pa %#llx + %#x (armed; the R5 adopts at its next import)\n", pa, R5S6_UL2_OFF);
}

static inline uint32_t ul2s_u_now(const ul2s_t *u, int frame, int slot)
{
  return r5s6_u_of((uint32_t)(frame & 1023) * 20u + (uint32_t)slot, u->h->ref_u, u->h->ref_a20);
}

/* UE_thread, once per slot (next to ullog_slot) */
static void ul2s_glue_slot(const UE_nr_rxtx_proc_t *proc)
{
  if (!g_ul2s_on)
    return;
  if (pthread_mutex_trylock(&g_ul2s_mx)) {
    atomic_fetch_add(&g_ul2s_busy, 1);
    return;
  }
  if (g_ul2s_m) {
    const uint32_t u = (uint32_t)proc->hfn_rx * 20480u + (uint32_t)(proc->frame_rx & 1023) * 20u + (uint32_t)proc->nr_slot_rx;
    ul2s_ref(&g_ul2s, u, u % 20480u);
    ul2s_slot(&g_ul2s, u - 2u);
  }
  pthread_mutex_unlock(&g_ul2s_mx);
}

/* OAI's MAC: a C-RNTI UL grant it configured (fpusch_served -> ue_fab_fp_pusch) */
static void ul2s_glue_grant(const ue_fab_fp_pdu_t *p)
{
  if (!g_ul2s_on)
    return;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2s_m && g_ul2s.h->ref_seq)
    ul2s_dci(&g_ul2s, ul2s_u_now(&g_ul2s, p->dl_frame, p->dl_slot), p->pid, p->ndi, p->newdata);
  pthread_mutex_unlock(&g_ul2s_mx);
}

/* nr_ue_get_sdu's two hooks */
void ue_fab_ul2s_pre(void *macv, int frame, int slot)
{
  (void)frame, (void)slot;
  if (!g_ul2s_on)
    return;
  NR_UE_MAC_INST_t *mac = macv;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2s_m && mac->state == UE_CONNECTED)
    ul2s_oai_pre(&g_ul2s, mac);
  pthread_mutex_unlock(&g_ul2s_mx);
}
void ue_fab_ul2s_post(void *macv, int frame, int slot, const uint8_t *tb, uint32_t tbs, int tx_power, int pcmax)
{
  if (!g_ul2s_on)
    return;
  NR_UE_MAC_INST_t *mac = macv;
  pthread_mutex_lock(&g_ul2s_mx);
  if (g_ul2s_m && mac->state == UE_CONNECTED && g_ul2s.h->ref_seq)
    (void)ul2s_post(&g_ul2s, ul2s_u_now(&g_ul2s, frame, slot), tb, tbs, tx_power, pcmax, (uint32_t)now_us());
  pthread_mutex_unlock(&g_ul2s_mx);
}

static int ul2s_glue_stats(char *b, int cap)
{
  if (!g_ul2s_on)
    return 0;
  const uint32_t *k = g_ul2s.k;
  return snprintf(b, cap, " ul2s=%u/%u/%u/%u/%u/%u/%u/%u/%u/%u maperr=%u", k[UL2S_K_ATTACH], k[UL2S_K_PULLS], k[UL2S_K_SDUS],
                  k[UL2S_K_RESYNC], k[UL2S_K_PARSE], k[UL2S_K_WIN], k[UL2S_K_MISS], k[UL2S_K_NDI_DIFF], k[UL2S_K_NOPRE],
                  atomic_load(&g_ul2s_busy), atomic_load(&g_ul2s_maperr));
}
#endif
