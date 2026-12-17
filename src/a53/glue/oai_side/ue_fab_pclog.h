/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_pclog.h: Publishes the PDCCH configuration to the R5 through the configuration log.
 */
/* Included by executables/ue_fab.c after rl_p7 (uses g_rl, g_cell, now_us, rl_put). Two knobs, both default off (off
 * = no state, no call, the STATS line unchanged)
 *
 *   UE_FAB_R5PC=1          the template publisher + on-board predictor: the ASN.1 snapshot (r5c_pccfg_fill under mac->if_mutex,
 *                          trylock) at start, after every MAC config apply and every UE_FAB_R5PC_SNAP_MS (default 20) when it
 *                          changed; per slot (gs_pre_body, after the glue's own PDCCH job) (1) the job the R5 would have issued
 *                          for this slot with the configuration published so far (r5c_pc_job, the R5's code compiled for the
 *                          A53) is compared word by word with the glue's job, (2) the learner takes OAI's own DCI-config PDUs
 *                          of the slot (r5c_pc_learn); a changed configuration is a new generation, handed to the plugin's
 *                          ue_fab_tp_r5pc_publish(cfg, bytes, frame, slot) if it has one (dlsym).
 *                          STATS: " r5pc=gen/pub/pub_err eq=N ne=N empty=eq/ne ref=tmpl/scope/other
 *                          pred=exact/changed/not snap=n/busy us=avg/max" (us = this code on UE_thread per slot).
 *
 * One more knob, default off (off = this file's behaviour above, byte for byte): UE_FAB_R5TM=1          (needs
 * UE_FAB_DL_RECLOG_PC=1) in the same snapshot (same if_mutex hold, right after r5c_pccfg_fill) the RRC-level record
 * r5t_cfg_fill (tmpl/r5t_cfg_a53.h) is taken too; when the pair changed, ONE RL_T_TMCFG
 *                          record (generation g, act_abs = this slot + 1) goes to the log and the agent forwards it to the R5. Snapshots are taken at start, after every MAC config apply (ue_fab_c6_maccfg), every
 *                          UE_FAB_R5PC_SNAP_MS, and - new - AT ONCE when the polled MAC state word changes (every
 *                          slot, no lock: state, ra.ra_state, get_sib1, update_pdcch_config, any get_otherSI, crnti;
 *                          rl_tm_key): an RA start / end is published in the slot the glue first sees it (the
 *                          RA-start lag of the 20-ms snapshot goes to ~1 slot). The newest generation is logged again
 *                          (same gen, why REFRESH) every UE_FAB_R5TM_REFRESH_MS (1000) without a change, so an agent
 *                          that attaches late (or a RECLOG ring that wrapped) still finds the generation in force.
 *                          STATS: " r5tm=gen/logged/polltrig/busy". */
#ifndef UE_FAB_PCLOG_H
#define UE_FAB_PCLOG_H
#include "r5c_pccfg.h"
#include "executables/r5c_pccfg_a53.h"
#include "r5c_pdcch.h"

#include "ue_fab_pclog_rec.h" /* the record layout + packer */
#include "executables/r5t_cfg_a53.h"      /* r5t_cfg_fill (tmpl/, copy) */
#include "rl_tmcfg.h"         /* RL_T_TMCFG */

/* the mailbox code in the plugin, if there is one, publishes a generation to the R5 (CTL ring, activation slot): resolved like
  the other transport hooks (dlsym RTLD_DEFAULT); absent = generations are counted only */
typedef int (*ue_fab_r5pc_pub_t)(const void *cfg, uint32_t bytes, int frame, int slot);
static ue_fab_r5pc_pub_t g_r5pc_pub;
static atomic_uint g_r5pc_pub_err;

static int g_r5pc_on, g_rl_pc;
static int g_r5pc_snap_us = 20000;
static atomic_int g_r5pc_dirty = 1;
static int64_t g_r5pc_snap_t;
static uint32_t g_r5pc_gen, g_r5pc_rl_csum;
static r5c_pc_t *g_r5pc;
static atomic_uint g_r5pc_k[16]; /* 0 eq 1 ne 2 ref_tmpl 3 ref_scope 4 ref_other 5 exact 6 learn/changed 7 miss 8 snaps 9 busy 10 pub 11 empty_eq 12 empty_ne */
static atomic_ullong g_r5pc_us_sum;
static atomic_uint g_r5pc_us_max, g_r5pc_us_n;
/* UE_FAB_R5TM (UE_thread only, except g_r5tm_why's MAC-apply bit) */
static int g_r5tm_on;
static uint32_t g_r5tm_gen, g_r5tm_key, g_r5tm_have_key, g_r5tm_h, g_r5tm_have_h;
static atomic_uint g_r5tm_why = RL_TM_W_START;
static atomic_uint g_r5tm_k[4]; /* 0 records, 1 poll-triggered snapshots, 2 busy (trylock), 3 snapshots */
static int64_t g_r5tm_log_t, g_r5tm_refresh_us = 1000000;
static rl_tmcfg_t g_r5tm_last; /* the newest generation's record (refresh) */

static void r5pc_init(void)
{
  const char *e = getenv("UE_FAB_R5PC");
  g_r5pc_on = e && atoi(e) == 1;
  const char *l = getenv("UE_FAB_DL_RECLOG_PC");
  g_rl_pc = g_rl && l && atoi(l) == 1;
  const char *s = getenv("UE_FAB_R5PC_SNAP_MS");
  if (s && atoi(s) >= 1 && atoi(s) <= 10000)
    g_r5pc_snap_us = atoi(s) * 1000;
  if (g_r5pc_on || g_rl_pc)
    g_r5pc = r5c_pc_state();
  if (g_r5pc_on)
    g_r5pc_pub = (ue_fab_r5pc_pub_t)dlsym(RTLD_DEFAULT, "ue_fab_tp_r5pc_publish");
  {
    const char *m = getenv("UE_FAB_R5TM");
    g_r5tm_on = g_rl_pc && m && atoi(m) == 1;
    const char *rf = getenv("UE_FAB_R5TM_REFRESH_MS");
    if (rf && atoi(rf) >= 20 && atoi(rf) <= 60000)
      g_r5tm_refresh_us = atoi(rf) * 1000;
    if (m && atoi(m) == 1)
      LOG_I(PHY, "[ue_fab] r5tm: UE_FAB_R5TM=%d (RL_T_TMCFG %zu B per generation, per-slot MAC state poll)%s\n", g_r5tm_on, sizeof(rl_tmcfg_t),
            g_r5tm_on ? "" : ": needs UE_FAB_DL_RECLOG_PC=1 -> off");
  }
  if (g_r5pc_on || g_rl_pc)
    LOG_I(PHY, "[ue_fab] UE_FAB_R5PC=%d (predictor + template publisher, plugin publish hook %s) UE_FAB_DL_RECLOG_PC=%d (RL_T_PDCCH %zu B + entries, RL_T_PCCFG %zu B), snapshot every %d ms\n",
          g_r5pc_on, g_r5pc_pub ? "yes" : "none", g_rl_pc, sizeof(rl_pc_t), sizeof(r5c_pccfg_t), g_r5pc_snap_us / 1000);
  else if (l && atoi(l) == 1)
    LOG_W(PHY, "[ue_fab] UE_FAB_DL_RECLOG_PC=1 needs UE_FAB_DL_RECLOG: off\n");
}
/* ue_fab_c6_maccfg: a MAC config apply -> a new snapshot at the next slot */
static inline void r5pc_maccfg(void) { atomic_store(&g_r5pc_dirty, 1); atomic_fetch_or(&g_r5tm_why, RL_TM_W_MACCFG);  }

static void r5pc_publish(const UE_nr_rxtx_proc_t *proc)
{
  r5c_pccfg_t c = *r5c_pc_cfg(g_r5pc);
  c.magic = R5C_PC_MAGIC, c.ver = R5C_PC_VER, c.gen = ++g_r5pc_gen;
  c.csum = r5c_pccfg_csum(&c);
  if (g_r5pc_pub && g_r5pc_pub(&c, (uint32_t)sizeof(c), proc->frame_rx, proc->nr_slot_rx))
    atomic_fetch_add(&g_r5pc_pub_err, 1);
  atomic_fetch_add(&g_r5pc_k[10], 1);
}

/* UE_thread (gs_pre_body, before the PDCCH job): the snapshot when due */
/* the generation content hash (everything but gen / csum / act / pc_csum) */
static uint32_t r5tm_hash(const r5c_pccfg_t *pc, const r5t_cfg_t *tm)
{
  r5c_pccfg_t a = *pc;
  r5t_cfg_t b = *tm;
  a.gen = 0, a.csum = 0, b.gen = 0, b.csum = 0, b.act_abs = 0, b.pc_csum = 0;
  return rl_fnv(&b, sizeof b, rl_fnv(&a, sizeof a, 2166136261u));
}
static void r5pc_snap(void *uev, const UE_nr_rxtx_proc_t *proc, int64_t t)
{
  if (g_r5tm_on) { /* the per-slot MAC state poll (no lock: word reads of what OAI's MAC writes) -> a snapshot at once */
    const NR_UE_MAC_INST_t *pm = get_mac_inst(((PHY_VARS_NR_UE *)uev)->Mod_id);
    if (pm) {
      uint32_t osi = 0;
      for (int i = 0; i < MAX_SI_GROUPS; i++)
        osi |= pm->get_otherSI[i] ? 1u : 0u;
      const uint32_t key = rl_tm_key((uint32_t)pm->state, (uint32_t)pm->ra.ra_state, pm->get_sib1 ? 1u : 0u, pm->update_pdcch_config ? 1u : 0u, osi,
                                     (uint32_t)pm->crnti);
      if (!g_r5tm_have_key || key != g_r5tm_key) {
        if (g_r5tm_have_key) {
          atomic_store(&g_r5pc_dirty, 1);
          atomic_fetch_or(&g_r5tm_why, RL_TM_W_POLL);
          atomic_fetch_add(&g_r5tm_k[1], 1);
        }
        g_r5tm_key = key, g_r5tm_have_key = 1;
      }
    }
  }
  if (!atomic_load(&g_r5pc_dirty) && t - g_r5pc_snap_t < g_r5pc_snap_us)
    return;
  PHY_VARS_NR_UE *ue = uev;
  NR_UE_MAC_INST_t *mac = get_mac_inst(ue->Mod_id);
  if (!mac)
    return;
  if (pthread_mutex_trylock(&mac->if_mutex)) {
    atomic_fetch_add(&g_r5pc_k[9], 1);
    if (g_r5tm_on)
      atomic_fetch_add(&g_r5tm_k[2], 1);
    return; /* the MAC holds it: next slot */
  }
  atomic_store(&g_r5pc_dirty, 0);
  g_r5pc_snap_t = t;
  r5c_pccfg_t s;
  r5c_pccfg_fill(&s, mac, g_cell.valid ? g_cell.symbols_per_slot : 0, atomic_load(&g_rl_maccfg));
  static __thread r5t_cfg_t tm; /* the RRC record of the same instant (same if_mutex hold) */
  if (g_r5tm_on)
    r5t_cfg_fill(&tm, &s, mac, 0, 0);
  pthread_mutex_unlock(&mac->if_mutex);
  if (g_r5tm_on) { /* a new generation when the pair changed -> one RL_T_TMCFG record */
    atomic_fetch_add(&g_r5tm_k[3], 1);
    const uint32_t h = r5tm_hash(&s, &tm);
    const uint32_t why = atomic_exchange(&g_r5tm_why, 0);
    if (!g_r5tm_have_h || h != g_r5tm_h) {
      g_r5tm_h = h, g_r5tm_have_h = 1;
      static __thread rl_tmcfg_t r;
      memset(&r, 0, sizeof r);
      const uint32_t spf = s.spf ? s.spf : 20u;
      r.magic = RL_TM_MAGIC, r.gen = ++g_r5tm_gen, r.why = why ? why : RL_TM_W_PERIODIC, r.poll_key = g_r5tm_key;
      r.n_poll = atomic_load(&g_r5tm_k[1]), r.mac_applies = s.mac_applies;
      r.pc = s;
      r.pc.gen = r.gen, r.pc.csum = r5c_pccfg_csum(&r.pc);
      r.tm = tm;
      r.tm.gen = r.gen, r.tm.pc_csum = r.pc.csum;
      r.tm.act_abs = ((uint32_t)proc->hfn_rx * 1024u + (uint32_t)proc->frame_rx) * spf + (uint32_t)proc->nr_slot_rx + 1u;
      r.tm.csum = r5t_cfg_csum(&r.tm);
      r.act_abs = r.tm.act_abs;
      const void *pp[1] = {&r};
      const uint32_t pn[1] = {sizeof(r)};
      if (!rl_put(g_rl, RL_T_TMCFG, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 1)) {
        atomic_fetch_add(&g_r5tm_k[0], 1);
        g_r5tm_last = r, g_r5tm_log_t = t;
      } else { /* the RECLOG ring was full: the same content again at the next slot (a new generation number then) */
        g_r5tm_have_h = 0;
        atomic_store(&g_r5pc_dirty, 1);
        atomic_fetch_or(&g_r5tm_why, why);
      }
    } else if (g_r5tm_last.magic == RL_TM_MAGIC && t - g_r5tm_log_t >= g_r5tm_refresh_us) { /* the same generation again (refresh) */
      g_r5tm_last.why = RL_TM_W_REFRESH;
      const void *pp[1] = {&g_r5tm_last};
      const uint32_t pn[1] = {sizeof(g_r5tm_last)};
      if (!rl_put(g_rl, RL_T_TMCFG, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 1))
        g_r5tm_log_t = t;
    }
  }
  atomic_fetch_add(&g_r5pc_k[8], 1);
  if (r5c_pc_resnap(g_r5pc, &s) == 1)
    r5pc_publish(proc);
  if (g_rl_pc) {
    s.gen = g_r5pc_gen; /* the generation the snapshot went into */
    s.csum = 0;
    const uint32_t cs = r5c_pccfg_csum(&s);
    if (cs != g_r5pc_rl_csum) {
      g_r5pc_rl_csum = cs;
      s.csum = cs;
      const void *pp[1] = {&s};
      const uint32_t pn[1] = {sizeof(s)};
      rl_put(g_rl, RL_T_PCCFG, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, pp, pn, 1);
    }
  }
}

/* UE_thread (gs_pre_body, after the PDCCH job): j = the glue's job (NULL: no search space in this slot), cause -1 sent */
static void r5pc_slot(const UE_nr_rxtx_proc_t *proc, const nr_phy_data_t *pd, const ue_fab_job_t *j, int cause, int64_t T_us,
                      int64_t t, int flags)
{
  const int64_t a = now_us();
  static __thread r5c_pcrel_t rel[FAPI_NR_MAX_SS];
  static __thread uint32_t r5w[R5C_PC_MAXW];
  const int nss = pd->phy_pdcch_config.nb_search_space;
  const int n = nss < FAPI_NR_MAX_SS ? nss : FAPI_NR_MAX_SS;
  for (int k = 0; k < n; k++)
    r5c_pcrel_from_oai(&pd->phy_pdcch_config.pdcch_config[k], &rel[k]);
  int8_t pred = -128, cmp = -128;
  int r5n = 0;
  if (g_r5pc_on) {
    int rv = 0;
    r5n = r5c_pc_job(g_r5pc, proc->frame_rx, proc->nr_slot_rx, j ? j->tag : 0, r5w, &rv);
    if (r5n < 0) {
      cmp = -1;
      atomic_fetch_add(&g_r5pc_k[r5n == R5C_PCR_TMPL || r5n == R5C_PCR_NOCFG ? 2 : r5n == R5C_PCR_SCOPE ? 3 : 4], 1);
    } else if (!j) {
      cmp = r5n == 0;
      atomic_fetch_add(&g_r5pc_k[cmp ? 11 : 12], 1);
    } else {
      int eq = r5n == j->w.n && rv == j->verdict;
      for (int k = 0; eq && k < r5n; k++)
        eq = r5w[k] == (uint32_t)j->w.v[k].w;
      cmp = (int8_t)eq;
      atomic_fetch_add(&g_r5pc_k[eq ? 0 : 1], 1);
    }
    int changed = 0;
    pred = (int8_t)r5c_pc_learn(g_r5pc, proc->frame_rx, proc->nr_slot_rx, rel, n, &changed);
    atomic_fetch_add(&g_r5pc_k[pred == 1 ? 5 : changed ? 6 : 7], 1);
    if (changed)
      r5pc_publish(proc);
  }
  if (g_rl_pc && j) {
    rl_pc_t h = {.tag = j->tag, .verdict = (int16_t)j->verdict, .cause = (int8_t)cause, .n_ss = (uint8_t)nss, .flags = (uint8_t)flags,
                 .nw = (uint16_t)j->w.n, .t_send_us = T_us ? (int32_t)(t - T_us) : INT32_MIN, .pc_gen = g_r5pc_on ? g_r5pc_gen : 0,
                 .pred = pred, .r5_cmp = cmp, .r5_nw = (int16_t)r5n};
    static __thread uint32_t jw[R5C_PC_MAXW];
    const int nw = j->w.n < R5C_PC_MAXW ? j->w.n : R5C_PC_MAXW;
    for (int k = 0; k < nw; k++)
      jw[k] = (uint32_t)j->w.v[k].w;
    r5pc_rec_put(g_rl, proc->frame_rx, proc->nr_slot_rx, proc->hfn_rx, t, &h, rel, n, jw, nw);
  }
  const int64_t d = now_us() - a;
  atomic_fetch_add(&g_r5pc_us_sum, (unsigned long long)d);
  atomic_fetch_add(&g_r5pc_us_n, 1);
  if (d > (int64_t)atomic_load(&g_r5pc_us_max))
    atomic_store(&g_r5pc_us_max, (unsigned)d);
}

static int r5pc_stats(char *b, int cap)
{
  if (!g_r5pc_on && !g_rl_pc)
    return 0;
#define K(i) atomic_load(&g_r5pc_k[i])
  const unsigned n = atomic_load(&g_r5pc_us_n);
  int k = snprintf(b, cap, " r5pc=%u/%u/%u eq=%u ne=%u empty=%u/%u ref=%u/%u/%u pred=%u/%u/%u snap=%u/%u us=%llu/%u", g_r5pc_gen, K(10), atomic_load(&g_r5pc_pub_err), K(0),
                  K(1), K(11), K(12), K(2), K(3), K(4), K(5), K(6), K(7), K(8), K(9),
                  n ? (unsigned long long)(atomic_load(&g_r5pc_us_sum) / n) : 0ull, atomic_load(&g_r5pc_us_max));
  if (g_r5tm_on && k > 0 && k < cap)
    k += snprintf(b + k, cap - k, " r5tm=%u/%u/%u/%u", g_r5tm_gen, atomic_load(&g_r5tm_k[0]), atomic_load(&g_r5tm_k[1]), atomic_load(&g_r5tm_k[2]));
  return k;
#undef K
}
#endif
