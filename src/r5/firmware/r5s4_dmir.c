/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s4_dmir.c: R5: copies the DCI records into the shared page.
 */
#include <stdint.h>
#include <stddef.h>
#include "r5s4_dmir.h"
#include "r5s_page.h"

#ifndef R5S4_WMB
#if defined(__arm__) || defined(__aarch64__)
#define R5S4_WMB() __asm__ volatile("dmb" ::: "memory")
#else
#define R5S4_WMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
#endif

/* the r5s statistics export ends before the mirror */
_Static_assert(R5S_PAGE_OFF + R5S_STAT_OFF + 8u + sizeof(r5s_stats_t) + 0x400u <= R5S4_DMIR_OFF, "the S0 export ends before the mirror");

static r5s4_dmir_hdr_t *g_dh;
static r5s4_dmir_ent_t *g_de;
static uint32_t g_dboot;
static uint16_t g_dgen[R5S4_DMIR_N];

void r5s4_dmir_init(void *shm, uint32_t boot_id)
{
  uint8_t *b = (uint8_t *)shm;
  g_dh = (r5s4_dmir_hdr_t *)(b + R5S4_DMIR_OFF);
  g_de = (r5s4_dmir_ent_t *)(b + R5S4_DMIR_ENT_OFF);
  g_dboot = boot_id;
  volatile uint32_t *z = (volatile uint32_t *)g_dh;
  for (uint32_t i = 0; i < (R5S4_DMIR_END - R5S4_DMIR_OFF) / 4u; i++) /* r5s_init zeroed it already; again, word-wise (NC) */
    z[i] = 0;
  for (uint32_t i = 0; i < R5S4_DMIR_N; i++)
    g_dgen[i] = 0;
  g_dh->version = R5S4_DMIR_VERSION, g_dh->n = R5S4_DMIR_N, g_dh->wmax = R5S4_DMIR_W, g_dh->ent_off = R5S4_DMIR_ENT_OFF;
  g_dh->ent_bytes = R5S4_DMIR_EB, g_dh->boot_id = boot_id, g_dh->hdr_bytes = R5S4_DMIR_HDR;
  R5S4_WMB();
  g_dh->magic = R5S4_DMIR_MAGIC;
  R5S4_WMB();
}

void r5s4_dmir_put(uint32_t a20, uint32_t abs, const uint32_t *w, int nw, uint64_t t_seen)
{
  if (!g_dh)
    return;
  if (a20 >= R5S4_A20) {
    g_dh->bad = g_dh->bad + 1u;
    return;
  }
  if (nw <= 0 || (uint32_t)nw > R5S4_DMIR_W) {
    g_dh->big = g_dh->big + 1u;
    return;
  }
  const uint32_t i = a20 % R5S4_DMIR_N;
  r5s4_dmir_ent_t *e = &g_de[i];
  const uint32_t gen = (uint32_t)(++g_dgen[i]) & 0x7FFFu;
  e->w0 = r5s4_dm_w0(R5S4_DM_BUSY, gen, a20);
  R5S4_WMB();
  uint32_t h = 2166136261u;
  for (int k = 0; k < nw; k++) {
    const uint32_t v = w[k];
    e->w[k] = v;
    h = (h ^ v) * 16777619u;
  }
  e->abs = abs, e->boot = g_dboot, e->nw = (uint32_t)nw, e->sum = h;
  e->t_lo = (uint32_t)t_seen, e->t_hi = (uint32_t)(t_seen >> 32);
  R5S4_WMB();
  e->w0 = r5s4_dm_w0(R5S4_DM_DONE, gen, a20);
  g_dh->puts = g_dh->puts + 1u, g_dh->last_a20 = a20, g_dh->last_abs = abs;
}

void r5s4_dmir_hb(uint64_t now)
{
  if (!g_dh)
    return;
  g_dh->hb_t_lo = (uint32_t)now;
  g_dh->hb_t_hi = (uint32_t)(now >> 32);
  g_dh->hb = g_dh->hb + 1u;
}
