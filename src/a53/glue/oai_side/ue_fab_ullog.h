/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_ullog.h: Publishes the uplink configuration to the R5 through the configuration log.
 */
/* Included by executables/ue_fab.c after ue_fab_k1log.h (uses g_rl, g_rl_maccfg, g_cell, now_us, rl_put, ul_gain).
 * ONE knob, default off (off = no state, no call, the STATS line unchanged)
 *
 *   UE_FAB_DL_RECLOG_UL=1  (needs UE_FAB_DL_RECLOG): two more RECLOG record types (ue_fab_ullog_rec.h)
 *     re-written every 1 s with the same generation so a ring-file wrap cannot lose it: the R5 agent forwards it to
 *                  the R5 (CTL2 R5C_T_UL1CFG_*)
 *     RL_T_ULJOB   per UL slot whose TX build (P10) carried a PUSCH: OAI's PUSCH PDU (flattened), the job's verdict / auth / sent /
 *                  late guard / lead, N_TA_offset / TA, and the job words WITHOUT the TB words (their count + FNV-1a instead):
 *                  the source of the agent's UL-1 comparison (the R5 builds the same words from the DCI 0_1 record)
 *   P10 runs on a UL actor, the RECLOG ring is single-producer (UE_thread): P10 only queues the record (mutex taken with TRYLOCK on
 *   both sides; busy / full = a counted drop; a UL actor never waits); UE_thread drains it at its next slot (ullog_slot).
 *   STATS: " ullog=cfg/job/drop snap=n/busy". */
#ifndef UE_FAB_ULLOG_H
#define UE_FAB_ULLOG_H
#define UE_FAB_ULLOG_GLUE
#include "r5c_ul1cfg.h"
#include "r5c_pusch.h"
#include "executables/r5c_ul1cfg_a53.h"
#include "ue_fab_ullog_rec.h"

static int ul_slot_is_dl(const fapi_nr_config_request_t *cfg, int slot); /* ue_fab.c */
static int g_rl_ul;
static atomic_int g_ull_dirty = 1;
static int64_t g_ull_t, g_ull_tw;
static uint32_t g_ull_csum, g_ull_gen;
static atomic_uint g_ull_k[6]; /* 0 UL1CFG records 1 ULJOB records 2 ULJOB queue drops 3 snapshots 4 if_mutex busy 5 rl_put drops */
#define ULL_Q 64u
static struct {
  int frame, slot, hfn;
  int64_t t;
  rl_uljob_t r;
} g_ull_q[ULL_Q];
static uint32_t g_ull_qp, g_ull_qc;
static pthread_mutex_t g_ull_mx = PTHREAD_MUTEX_INITIALIZER;

static void ullog_init(void)
{
  const char *l = getenv("UE_FAB_DL_RECLOG_UL");
  g_rl_ul = g_rl && l && atoi(l) == 1;
  if (g_rl_ul)
    LOG_I(PHY, "[ue_fab] UE_FAB_DL_RECLOG_UL=1 (RL_T_UL1CFG %zu B on change, RL_T_ULJOB %zu B per UL slot with a PUSCH)\n",
          sizeof(r5c_ul1cfg_t), sizeof(rl_uljob_t));
  else if (l && atoi(l) == 1)
    LOG_W(PHY, "[ue_fab] UE_FAB_DL_RECLOG_UL=1 needs UE_FAB_DL_RECLOG: off\n");
}
static inline void ullog_maccfg(void) { atomic_store(&g_ull_dirty, 1); }

/* P10 (a UL actor): OAI's PUSCH of this TX slot + the job P10 built for it -> the queue */
static void ullog_p10(const PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, const nr_phy_data_tx_t *pd, const ue_fab_job_t *j,
                      const int *rej, const fapi_nr_ul_config_request_pdu_t *pdus, int n, int types, int auth, int sent, int cover,
                      int lead_us, int fack, int64_t t_p10)
{
  if (pd->ulsch.status != NR_ACTIVE)
    return;
  rl_uljob_t r;
  memset(&r, 0, sizeof(r));
  r.verdict = j->verdict, r.lead_us = lead_us, r.auth = (uint8_t)auth, r.sent = (uint8_t)sent, r.cover = (uint8_t)cover;
  r.n_pdus = (uint8_t)n, r.types = (uint8_t)types, r.fack = (uint8_t)(fack != 0), r.nta = ue->N_TA_offset, r.ta = ue->timing_advance;
  for (int k = 0; k < n; k++)
    if (pdus[k].pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH)
      r.rej_pusch = rej[k];
  rl_pusch_flat(&pd->ulsch.pusch_pdu, &r.pdu);
  RL_ULJOB_WORDS(&r, j->w.v, j->w.n); /* the job words, the TB words left out (ue_fab_ullog_rec.h) */
  if (pthread_mutex_trylock(&g_ull_mx)) {
    atomic_fetch_add(&g_ull_k[2], 1);
    return;
  }
  if (g_ull_qp - g_ull_qc >= ULL_Q)
    atomic_fetch_add(&g_ull_k[2], 1);
  else {
    typeof(g_ull_q[0]) *e = &g_ull_q[g_ull_qp % ULL_Q];
    const int64_t t = now_us();
    r.t_p10_us = (int32_t)(t_p10 - t);
    e->r = r, e->frame = proc->frame_tx, e->slot = proc->nr_slot_tx, e->hfn = proc->hfn_tx, e->t = t;
    g_ull_qp++;
  }
  pthread_mutex_unlock(&g_ull_mx);
}

static void ullog_slot(void *uev, const UE_nr_rxtx_proc_t *proc, int64_t t)
{
  if (!pthread_mutex_trylock(&g_ull_mx)) {
    for (; g_ull_qc != g_ull_qp; g_ull_qc++) {
      const typeof(g_ull_q[0]) *e = &g_ull_q[g_ull_qc % ULL_Q];
      const void *pp[1] = {&e->r};
      const uint32_t pn[1] = {sizeof(e->r)};
      if (rl_put(g_rl, RL_T_ULJOB, e->frame, e->slot, e->hfn, e->t, pp, pn, 1))
        atomic_fetch_add(&g_ull_k[5], 1);
      else
        atomic_fetch_add(&g_ull_k[1], 1);
    }
    pthread_mutex_unlock(&g_ull_mx);
  }
  if (!atomic_load(&g_ull_dirty) && t - g_ull_t < 20000)
    return;
  PHY_VARS_NR_UE *ue = uev;
  NR_UE_MAC_INST_t *mac = get_mac_inst(ue->Mod_id);
  if (!mac)
    return;
  uint32_t dlm = 0;
  for (int s = 0; s < R5C_UL_SLOTS; s++)
    if (ul_slot_is_dl(&ue->nrUE_config, s))
      dlm |= 1u << s;
  const int fdd = ue->nrUE_config.cell_config.frame_duplex_type == FDD;
  if (pthread_mutex_trylock(&mac->if_mutex)) {
    atomic_fetch_add(&g_ull_k[4], 1);
    return;
  }
  atomic_store(&g_ull_dirty, 0);
  g_ull_t = t;
  r5c_ul1cfg_t c;
  (void)r5c_ul1cfg_fill(&c, mac, atomic_load(&g_rl_maccfg), mac->state == UE_CONNECTED,
                        g_cell.valid ? (uint16_t)g_cell.ul.cell.n_rb_ul : 0, ul_gain(), dlm, fdd);
  pthread_mutex_unlock(&mac->if_mutex);
  atomic_fetch_add(&g_ull_k[3], 1);
  r5c_ul1cfg_seal(&c, 0);
  /* The current one is written again every second, same generation */
  const int same = c.csum == g_ull_csum;
  if (same && t - g_ull_tw < 1000000)
    return;
  g_ull_csum = c.csum;
  g_ull_tw = t;
  r5c_ul1cfg_seal(&c, same ? g_ull_gen : ++g_ull_gen);
  const void *pp[1] = {&c};
  const uint32_t pn[1] = {sizeof(c)};
  if (rl_put(g_rl, RL_T_UL1CFG, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 1))
    atomic_fetch_add(&g_ull_k[5], 1), g_ull_csum = 0;
  else
    atomic_fetch_add(&g_ull_k[0], 1);
}

static int ullog_stats(char *b, int cap)
{
  if (!g_rl_ul)
    return 0;
  return snprintf(b, cap, " ullog=%u/%u/%u snap=%u/%u rldrop=%u", atomic_load(&g_ull_k[0]), atomic_load(&g_ull_k[1]),
                  atomic_load(&g_ull_k[2]), atomic_load(&g_ull_k[3]), atomic_load(&g_ull_k[4]), atomic_load(&g_ull_k[5]));
}
#endif
