/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_k1log.h: Publishes the HARQ-ACK / PUCCH configuration to the R5 through the configuration log.
 */
/* Included by executables/ue_fab.c after ue_fab_pclog.h (uses g_rl, g_rl_maccfg, now_us, rl_put). ONE knob, default
 * off (off = no state, no call, the STATS line unchanged)
 *
 *   UE_FAB_DL_RECLOG_K1=1  (needs UE_FAB_DL_RECLOG): two more RECLOG record types (ue_fab_k1log_rec.h)
 *     RL_T_ULCFG the UL / PUCCH configuration r5c_ulcfg_t, at start, after every MAC configuration apply and every 20
 *                 ms when its checksum changed (sealed, generation- numbered): the R5 agent forwards it to the R5
 *                 (CTL2)
 *     RL_T_PUCCH  per UL slot in which OAI's MAC put a PUCCH (P10, the slot's TX build): OAI's first PUCCH PDU (flattened, every
 *                 field but pucch_tx_power), the PDU count, F-ACK in force, N_TA_offset / TA: the agent's K1 compare source
 *   P10 runs on a UL actor, the RECLOG ring is single-producer (UE_thread): P10 only queues the record in a small array under a
 *   mutex taken with TRYLOCK on both sides (a busy lock or a full array = a counted drop; a UL actor never waits) that UE_thread
 *   drains into the RECLOG at its next slot (k1log_slot).
 *   STATS: " k1log=ulcfg/pucch/drop snap=n/busy". */
#ifndef UE_FAB_K1LOG_H
#define UE_FAB_K1LOG_H
#define UE_FAB_K1LOG_GLUE
#include "r5c_ulcfg.h"
#include "r5c_k1.h" /* r5c_pucch_t / R5C_PUCCH_FIELDS only (the R5 library itself is not linked) */
#include "executables/r5c_ulcfg_a53.h"
#include "ue_fab_k1log_rec.h"

static int g_rl_k1;
static atomic_int g_k1l_dirty = 1;
static int64_t g_k1l_t;
static uint32_t g_k1l_csum, g_k1l_gen;
static atomic_uint g_k1l_k[6]; /* 0 ULCFG records 1 PUCCH records 2 PUCCH queue drops 3 snapshots 4 if_mutex busy 5 rl_put drops */
#define K1L_Q 128u
static struct {
  int frame, slot, hfn;
  int64_t t;
  rl_pucch_t r;
} g_k1l_q[K1L_Q];
static uint32_t g_k1l_qp, g_k1l_qc; /* under g_k1l_mx (P10 producers, UE_thread consumer; both only trylock: never block) */
static pthread_mutex_t g_k1l_mx = PTHREAD_MUTEX_INITIALIZER;

static int k1l_maxpos(void) /* = OAI's ackfix_maxpos (nr_ue_procedures.c: UE_HARQ_ACK_MAXPOS, 0 / unset = none) */
{
  const char *e = getenv("UE_HARQ_ACK_MAXPOS");
  const int x = e ? atoi(e) : 0;
  return x > 0 ? x : 0;
}
static void k1log_init(void)
{
  const char *l = getenv("UE_FAB_DL_RECLOG_K1");
  g_rl_k1 = g_rl && l && atoi(l) == 1;
  if (g_rl_k1)
    LOG_I(PHY, "[ue_fab] UE_FAB_DL_RECLOG_K1=1 (RL_T_ULCFG %zu B on change, RL_T_PUCCH %zu B per UL slot with a PUCCH)\n",
          sizeof(r5c_ulcfg_t), sizeof(rl_pucch_t));
  else if (l && atoi(l) == 1)
    LOG_W(PHY, "[ue_fab] UE_FAB_DL_RECLOG_K1=1 needs UE_FAB_DL_RECLOG: off\n");
}
static inline void k1log_maccfg(void) { atomic_store(&g_k1l_dirty, 1); }

/* P10 (a UL actor): OAI's PUCCH of this TX slot -> the queue */
static void k1log_pucch(const PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, const nr_phy_data_tx_t *pd, int fack)
{
  int np = 0, k0 = -1;
  for (int k = 0; k < 2; k++)
    if (pd->pucch_vars.active[k]) {
      np++;
      if (k0 < 0)
        k0 = k;
    }
  if (!np)
    return;
  rl_pucch_t r;
  memset(&r, 0, sizeof(r));
  r.n_pucch = (uint8_t)np, r.fack = (uint8_t)(fack != 0), r.nta = ue->N_TA_offset, r.ta = ue->timing_advance;
  rl_pucch_flat(&pd->pucch_vars.pucch_pdu[k0], &r.pdu0);
  if (pthread_mutex_trylock(&g_k1l_mx)) { /* UE_thread drains right now: dropped (counted), never wait on a UL actor */
    atomic_fetch_add(&g_k1l_k[2], 1);
    return;
  }
  if (g_k1l_qp - g_k1l_qc >= K1L_Q)
    atomic_fetch_add(&g_k1l_k[2], 1);
  else {
    typeof(g_k1l_q[0]) *e = &g_k1l_q[g_k1l_qp % K1L_Q];
    e->r = r, e->frame = proc->frame_tx, e->slot = proc->nr_slot_tx, e->hfn = proc->hfn_tx, e->t = now_us();
    g_k1l_qp++;
  }
  pthread_mutex_unlock(&g_k1l_mx);
}

/* UE_thread, once per slot (next to r5pc_snap): drain the PUCCH queue, the UL configuration snapshot when due */
static void k1log_slot(void *uev, const UE_nr_rxtx_proc_t *proc, int64_t t)
{
  if (!pthread_mutex_trylock(&g_k1l_mx)) {
    for (; g_k1l_qc != g_k1l_qp; g_k1l_qc++) {
      const typeof(g_k1l_q[0]) *e = &g_k1l_q[g_k1l_qc % K1L_Q];
      const void *pp[1] = {&e->r};
      const uint32_t pn[1] = {sizeof(e->r)};
      if (rl_put(g_rl, RL_T_PUCCH, e->frame, e->slot, e->hfn, e->t, pp, pn, 1))
        atomic_fetch_add(&g_k1l_k[5], 1);
      else
        atomic_fetch_add(&g_k1l_k[1], 1);
    }
    pthread_mutex_unlock(&g_k1l_mx);
  }
  if (!atomic_load(&g_k1l_dirty) && t - g_k1l_t < 20000)
    return;
  PHY_VARS_NR_UE *ue = uev;
  NR_UE_MAC_INST_t *mac = get_mac_inst(ue->Mod_id);
  if (!mac)
    return;
  if (pthread_mutex_trylock(&mac->if_mutex)) {
    atomic_fetch_add(&g_k1l_k[4], 1);
    return; /* the MAC holds it: next slot */
  }
  atomic_store(&g_k1l_dirty, 0);
  g_k1l_t = t;
  r5c_ulcfg_t c;
  (void)r5c_ulcfg_fill(&c, mac, 0, atomic_load(&g_rl_maccfg), k1l_maxpos());
  pthread_mutex_unlock(&mac->if_mutex);
  atomic_fetch_add(&g_k1l_k[3], 1);
  r5c_ulcfg_seal(&c, 0); /* the content's checksum (generation 0) decides whether it changed */
  if (c.csum == g_k1l_csum)
    return;
  g_k1l_csum = c.csum;
  r5c_ulcfg_seal(&c, ++g_k1l_gen);
  const void *pp[1] = {&c};
  const uint32_t pn[1] = {sizeof(c)};
  if (rl_put(g_rl, RL_T_ULCFG, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 1))
    atomic_fetch_add(&g_k1l_k[5], 1), g_k1l_csum = 0; /* dropped: try again at the next snapshot */
  else
    atomic_fetch_add(&g_k1l_k[0], 1);
}

static int k1log_stats(char *b, int cap)
{
  if (!g_rl_k1)
    return 0;
  return snprintf(b, cap, " k1log=%u/%u/%u snap=%u/%u rldrop=%u", atomic_load(&g_k1l_k[0]), atomic_load(&g_k1l_k[1]),
                  atomic_load(&g_k1l_k[2]), atomic_load(&g_k1l_k[3]), atomic_load(&g_k1l_k[4]), atomic_load(&g_k1l_k[5]));
}
#endif
