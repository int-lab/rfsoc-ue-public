/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s3_tma.h: R5 agent: forwards the PDCCH template configuration to the R5 and cross-checks the templates.
 */
/* Runs on x86 and aarch64.
 *
 * In plain words:
 *  - FORWARD: every RL_T_TMCFG record the UE glue logs (one configuration generation: the ASN.1 search-space part + the RRC record of
 *    the same instant, its generation and activation slot) is sent to the R5 on CTL2 as PCCFG chunks (type 4) + TMCFG chunks (type 11)
 *    + one TMCFG_ACTIVE (type 15). Only the NEWEST is sent per RECLOG pass (the older ones of the same pass are counted as skipped).
 *    No learned generation is ever sent (no PCCFG_ACTIVE, type 5).
 *  - MIRROR: the agent runs the same r5t_compute (tmpl/r5t_tmpl.c, the R5's code) on every record and applies it to a mirror
 *    r5c_pc_t at the record's activation slot, in RECLOG order -> per slot the job the R5 builds with the generation in force.
 *  - GUARD (what is left of the learner): per RL_T_PDCCH record (the glue's own PDCCH job from OAI's DCI-config list)
 *    the mirror's job is compared with the glue's. A difference = OAI's list changed without a new generation
 *    (expected only at an RA start, between OAI entering RA and the glue's poll). A trip revokes that generation on
 *    the R5: it is re-sent with the scope bit R5S3_TS_GUARD (gen | 1 << 31, act NOW), the R5 refuses its PDCCH jobs
 *    (ref_scope; the A53 sends) until the glue's next generation. Counted: guard_trip (once per generation),
 *    guard_slots (slots that differed). When a newer generation is already there (the RA scope), nothing is re-sent: the newer one replaces it anyway. A trip is
 *    EXPLAINED when an out-of-scope generation (the glue's RA / not-connected / SIB publish) is logged within
 *    TMA_EXPLAIN_SLOTS before or after it (the RA-start lag); an UNEXPLAINED trip (the computed templates disagree
 *    with OAI while the glue saw no state change) fails the verdict.
 *  - COMPARE (the classes of r5s1_cmp.h): gen_before = the mirror's generation in force; pred = 1 (in TM mode a difference
 *    between the R5 and the glue is OTHER), except the guard's mismatch slots: pred = 0 -> class 'learn' (= named: the glue's list
 *    changed without a publish, the RA-start lag).
 *
 *  - CLEAN WINDOW: while the newest generation is guarded, every compared slot where the mirror's job = the glue's job counts; a
 *    difference restarts the count. After TMA_GUARD_CLEAN (x 2^k, k = re-trips of the same generation, max 2^TMA_GUARD_MAXSHIFT)
 *    consecutive equal slots the guard is READY to expire.
 *  - The glue's periodic REFRESH of that same generation (byte-equal content) then restores it: it is forwarded again UNguarded with
 *    act NOW (its templates are the ones in force before the trip; the old act slot may lie anywhere on the 10.24-s a20 circle), and
 *    the trip latch is re-armed so a new difference trips (and guards) again - with the doubled clean window (bounded flapping).
 *  - A later generation from the glue replaces a guarded one as before (nw_guard 0) and clears the window state.
 *  - Each trip prints one TMA_TRIP line (the slot, the glue's record vs the mirror's job: n_ss, nw, verdict, cause, hash, the first
 *    differing word) so the trigger of the next trip can be named from the agent log alone (the 256-MB RECLOG ring may have wrapped
 *    past the trip slot).
 * The verdict rules are unchanged (an UNEXPLAINED trip still fails the verdict); restores / re-trips are counted in the report line.
 *
 * pc_bad (a chunk / checksum / size problem on CTL2) makes the R5 refuse PDCCH jobs "until the next good publish" - and the next publish
 * never came: the glue logs a new generation only on a content change and the agent dropped its 1-s refreshes. Now every refresh of the
 * newest generation also checks what the R5 HOLDS (its r5s3 page: gen_last = the generation of its last GOOD transfer, bit 31 = guarded):
 * if it is not the generation the agent last forwarded (nw.gen, | bit 31 while guarded) on TWO consecutive refreshes (>= 1 s after a
 * forward: the R5 sets gen_last as soon as it receives a good TMCFG_ACTIVE, the generation is forwarded again (act
 * NOW, as a restore: its templates are the ones in force) - one TMA_REFORWARD line each, counted in the report. No
 * page: never.
 *
 * The RECLOG checksum covers the payload only; the agent reads header and payload with two preads while the glue's
 * log thread is mid-way through writing (glibc splits a record at its 4-KiB stdio buffer boundary; the file is a ring
 * file, so the bytes behind the writer are the previous pass's). Header bytes 0..15 (magic, len, seq, csum) new +
 * bytes 24..29 (frame, slot, hfn) STALE + the payload complete by the second pread = a record that passes every check
 * with the wrong slot. t3u2: the payload was bit-exactly the R5's job of frame 864 slot 13, labelled frame 257 slot
 * 0. The root fix is in the agent's rl_at (patch/rl_at_reread.diff: read the header again after the payload,
 * byte-equal). Here the guard's own rule (defence in depth, also for an agent without that fix): the job carries its
 * slot in word 1 (nss | slot << 8 | sfn << 16, ue_pdcch_job_compile, same proc->frame_rx / nr_slot_rx as the record
 * header - 0 mismatches in 462 419 board records); a record whose word 1 is not the header's (frame & 1023, slot) is
 * a TORN record: not compared, never a trip, counted (n_torn) and named (TMA_TORN, first 8). */
#ifndef R5S3_TMA_H
#define R5S3_TMA_H
#include "rl_tmcfg.h"
#include "r5t_tmpl.h"
#include "r5s3_page.h"

typedef struct {
  int on;                         /* TM mode (default; --learn = the learner forwarding) */
  r5c_pc_t *mir;
  uint32_t mir_gen;
  int mir_have;
  rl_tmcfg_t mp;                  /* the mirror's pending generation (computed) */
  int mp_have;
  rl_tmcfg_t nw;                  /* the newest record (to forward) */
  int nw_have, nw_guard, fwd_pend;
  uint32_t trip_gen;
  int trip_have;
  uint64_t n_rec, n_bad, n_fwd, n_fwd_guard, n_skip, n_full, n_trip, n_slots_bad, n_cmp, n_eq, n_mir_ref, n_nomir, n_trunc;
  uint64_t n_rec_poll, n_rec_mac, n_rec_start, n_mir_fail, n_refresh;
  uint32_t trip_a20[8];
  uint32_t scope_a20, tp_a20;     /* the newest out-of-scope record's slot; the open (not yet explained) trip's slot */
  int scope_have, tp_open;
  uint64_t n_trip_ra, n_trip_unexpl;
  /* the guard's expiry */
  uint32_t g_clean, g_need, g_gen, g_shift; /* consecutive equal compares while guarded, the window, its generation, the backoff */
  int g_ready, nw_now;                      /* window complete (restore at the next refresh); forward with act NOW */
  uint64_t n_unguard, n_retrip, n_refresh_diff;
  /* the R5 holds the forwarded generation? (its r5s3 page) */
  const volatile r5s3_page_t *pg;
  int rf_miss;
  uint64_t n_reforward;
  uint64_t n_torn;                /* RL_T_PDCCH records whose job word 1 is another slot than the header's (torn header read) */
} r5s3_tma_t;
#define TMA_EXPLAIN_SLOTS 40      /* 20 ms at 30 kHz: the glue's per-slot poll publishes an RA start within 1-2 slots */
#ifndef TMA_GUARD_CLEAN
#define TMA_GUARD_CLEAN 2000u     /* equal compared slots before a guarded generation may expire (~1-1.3 s of PDCCH slots) */
#endif
#define TMA_GUARD_MAXSHIFT 6u     /* the window doubles per re-trip of the same generation, at most x 64 (~1.5 min) */

static inline void tma_init(r5s3_tma_t *t, int on)
{
  memset(t, 0, sizeof *t);
  t->on = on;
  t->mir = (r5c_pc_t *)calloc(1, r5c_pc_state_size());
}
static inline int tma_valid(const rl_tmcfg_t *r)
{
  return r->magic == RL_TM_MAGIC && r->pc.magic == R5C_PC_MAGIC && r->pc.ver == R5C_PC_VER && r5c_pccfg_csum(&r->pc) == r->pc.csum &&
         r->tm.magic == R5T_MAGIC && r->tm.ver == R5T_VER && r5t_cfg_csum(&r->tm) == r->tm.csum && r->pc.gen == r->gen && r->tm.gen == r->gen;
}
/* an RL_T_TMCFG record (record order) logged at slot a20 */
static inline void tma_rec(r5s3_tma_t *t, const uint8_t *p, uint32_t len, uint32_t a20)
{
  rl_tmcfg_t r;
  if (len != sizeof r) { t->n_bad++; return; }
  memcpy(&r, p, sizeof r);
  if (!tma_valid(&r)) { t->n_bad++; return; }
  if (t->nw_have && r.gen == t->nw.gen) { /* the glue's refresh of the generation we have: nothing new ... */
    t->n_refresh++;
    /* except for a GUARDED generation whose clean window is complete: the glue re-asserts it -> restore it on the R5 */
    if (t->nw_guard && t->g_ready) {
      if (memcmp(&r.pc, &t->nw.pc, sizeof r.pc) || memcmp(&r.tm, &t->nw.tm, sizeof r.tm)) { t->n_refresh_diff++; return; }
      t->nw_guard = 0, t->nw_now = 1, t->fwd_pend = 1, t->trip_have = 0, t->g_ready = 0, t->g_clean = 0, t->n_unguard++;
      printf("TMA_RESTORE gen %u at a20 %u (the glue's refresh): >= %u equal slots since the last difference -> forwarded again unguarded, act NOW\n",
             r.gen, a20, t->g_need);
      return;
    }
    /* the second lock-in path - the R5 does not hold what was forwarded (a bad transfer refused it): re-forward on the
      2nd miss */
    if (t->pg && t->pg->magic == R5S3_MAGIC && !t->fwd_pend) {
      const uint32_t want = t->nw.gen | (t->nw_guard ? 0x80000000u : 0u), have = t->pg->k[R5S3_K_GEN_LAST];
      if (have != want && ++t->rf_miss >= 2) {
        t->rf_miss = 0, t->fwd_pend = 1, t->nw_now = 1, t->n_reforward++;
        printf("TMA_REFORWARD gen %u%s at a20 %u: the R5 holds gen %u%s (tm_bad %u pc_bad %u) on 2 refreshes -> forwarded again, act NOW\n",
               t->nw.gen, t->nw_guard ? " (guarded)" : "", a20, have & 0x7FFFFFFFu, have >> 31 ? " (guarded)" : "",
               t->pg->k[R5S3_K_TM_BAD], t->pg->k[R5S3_K_PC_BAD]);
      } else if (have == want)
        t->rf_miss = 0;
    }
    return;
  }
  t->n_rec++;
  if (r.pc.scope) { /* out of scope (RA / not connected / SI): explains a trip just before it */
    t->scope_a20 = a20, t->scope_have = 1;
    if (t->tp_open && r5s2_cd(a20, t->tp_a20) >= 0 && r5s2_cd(a20, t->tp_a20) <= TMA_EXPLAIN_SLOTS) t->n_trip_ra++, t->tp_open = 0;
  }
  t->n_rec_poll += (r.why & RL_TM_W_POLL) != 0, t->n_rec_mac += (r.why & RL_TM_W_MACCFG) != 0, t->n_rec_start += (r.why & RL_TM_W_START) != 0;
  if (t->fwd_pend) t->n_skip++; /* the previous newest was never sent (same RECLOG pass): the R5 gets this one */
  t->nw = r, t->nw_have = 1, t->nw_guard = 0, t->fwd_pend = 1;
  t->nw_now = 0, t->g_ready = 0, t->g_clean = 0; /* a new generation replaces a guarded one; its window state goes */
  t->mp = r;
  r5t_res_t res;
  (void)r5t_compute(&t->mp.tm, &t->mp.pc, &res); /* the R5's own computation (rc < 0: TSCOPE, the mirror refuses like the R5) */
  t->mp_have = 1;
}
/* The R5 places act_abs on the +-5.12-s a20 circle around its own slot (r5s3_tm.c: ps = ref + r5s2_cd(act, ref)): if
  the activation lies more than 5.12 s (mod 10.24 s) in the past it reads as up to 5.12 s in the FUTURE and the R5
  refuses every PDCCH job ('no configuration') until then. s9sh2: gen 6 activated at a20 10174 (hfn 0), the agent
  opened at hfn 2 a20 ~64 = 15.4 s later = 5.2 s past the half circle -> 10 110 slots refused (5.06 s; the A53 sent
  those PDCCH jobs). Earlier runs opened < 5.12 s (mod 10.24) after the activation -> 16-24 slots. Not UL first.
  Now: the generation in force is forwarded with act NOW, the agent's mirror too. */
#define TMA_HAVE_INFORCE_TEST 1
static inline void tma_rec_inforce(r5s3_tma_t *t, const uint8_t *p, uint32_t len)
{
  tma_rec(t, p, len, 0u);
  if (t->nw_have && t->fwd_pend && !t->nw_guard) {
    t->nw_now = 1;
    if (t->mp_have) t->mp.act_abs = R5T_ACT_NOW; /* the mirror: applied at the next PDCCH record */
  }
}
static inline void tma_promote(r5s3_tma_t *t, uint32_t a20)
{
  if (!t->mp_have) return;
  if (t->mp.act_abs != R5T_ACT_NOW && r5s2_cd(a20, t->mp.act_abs % R5S2_A20) < 0) return;
  if (r5c_pc_apply(t->mir, &t->mp.pc) == 0) t->mir_gen = t->mp.gen, t->mir_have = 1;
  else t->mir_have = 0, t->n_mir_fail++;
  t->mp_have = 0;
}
/* an RL_T_PDCCH record of (frame, slot): the reference for the job comparison + the guard */
static inline int tma_pdcch(r5s3_tma_t *t, int frame, int slot, const uint8_t *p, uint32_t plen, r5s1_pcref_t *ref)
{
  static r5c_pcrel_t rel[64];
  static uint32_t w[R5C_PC_MAXW], mw[R5C_PC_MAXW];
  rl_pc_t pc;
  if (plen < sizeof pc) return -1;
  memcpy(&pc, p, sizeof pc);
  const uint8_t *q = p + sizeof pc, *e = p + plen;
  const int n = pc.n_rel;
  for (int k = 0; k < n && k < 64; k++) { /* the record's DCI-config entries (parsed as r5s1_pcl_slot does; not used by the guard) */
    rl_pcent_t en;
    if (q + sizeof en > e) return -1;
    memcpy(&en, q, sizeof en);
    q += sizeof en;
    memset(&rel[k], 0, sizeof rel[k]);
    rel[k].s = en.s, rel[k].ncand = en.ncand;
    q += 4u * en.ncand;
  }
  const int nw = pc.nw < R5C_PC_MAXW ? pc.nw : R5C_PC_MAXW;
  if (q + 4 * nw > e) return -1;
  memcpy(w, q, (size_t)nw * 4);
  const uint32_t a20 = ((uint32_t)frame & 1023u) * 20u + (uint32_t)slot;
  if (nw >= 2 && w[0] == 0x55360001u /* UE_PDCCH_JOB_MAGIC */ &&
      (((w[1] >> 16) & 0x3FFu) != ((uint32_t)frame & 1023u) || ((w[1] >> 8) & 0xFFu) != (uint32_t)slot)) {
    t->n_torn++;
    if (t->n_torn <= 8)
      printf("TMA_TORN %llu: RL_T_PDCCH record labelled frame %d slot %d (a20 %u) carries the job of frame %u slot %u (word 1 %08x, tag %08x): a torn RECLOG "
             "header read (stale frame / slot behind a half-written header) - not compared, not a trip\n",
             (unsigned long long)t->n_torn, frame, slot, a20, (w[1] >> 16) & 0x3FFu, (w[1] >> 8) & 0xFFu, w[1], pc.tag);
    return -1; /* the caller counts it as a bad PDCCH record (n_pc_bad) and leaves the job comparison alone */
  }
  tma_promote(t, a20);
  if (t->tp_open && r5s2_cd(a20, t->tp_a20) > TMA_EXPLAIN_SLOTS) t->n_trip_unexpl++, t->tp_open = 0; /* no state change followed */
  memset(ref, 0, sizeof *ref);
  ref->a20 = a20, ref->gen_before = t->mir_have ? t->mir_gen : 0, ref->nw = (uint32_t)nw;
  ref->verdict = pc.verdict, ref->hash = r5s1_pc_hash(w, nw), ref->tag = pc.tag, ref->trunc = n != pc.n_ss;
  ref->pred = 1;
  if (ref->trunc) { t->n_trunc++; ref->pred = -9; return 0; }
  if (!t->mir_have) { t->n_nomir++; return 0; }
  int mv = 0;
  const int mn = r5c_pc_job(t->mir, frame, slot, pc.tag, mw, &mv);
  if (mn < 0) { t->n_mir_ref++; return 0; } /* the R5 refuses this slot too (scope): the A53 path */
  t->n_cmp++;
  const int eq = mn == nw && mv == pc.verdict && r5s1_pc_hash(mw, mn) == ref->hash;
  if (eq) {
    t->n_eq++;
    /* the guarded generation's clean window */
    if (t->nw_guard && t->nw_have && t->nw.gen == t->mir_gen && !t->g_ready && ++t->g_clean >= t->g_need) t->g_ready = 1;
    return 0;
  }
  t->n_slots_bad++;
  t->g_clean = 0, t->g_ready = 0; /* a difference restarts the window */
  ref->pred = 0; /* class 'learn' (named): OAI's list changed without a generation */
  if (!t->trip_have || t->trip_gen != t->mir_gen) {
    if (t->n_trip < 8) t->trip_a20[t->n_trip] = a20;
    t->n_trip++, t->trip_gen = t->mir_gen, t->trip_have = 1;
    if (t->tp_open) t->n_trip_unexpl++; /* the previous one was never explained */
    if (t->scope_have && r5s2_cd(a20, t->scope_a20) >= 0 && r5s2_cd(a20, t->scope_a20) <= TMA_EXPLAIN_SLOTS) t->n_trip_ra++, t->tp_open = 0;
    else t->tp_open = 1, t->tp_a20 = a20;
    if (t->nw_have && t->nw.gen == t->mir_gen && !t->nw_guard) {
      t->nw_guard = 1, t->nw_now = 0, t->fwd_pend = 1; /* revoke it on the R5 */
      /* the window it must stay clean for before it may expire; doubled per re-trip of the same generation */
      if (t->g_gen == t->mir_gen && t->n_unguard) { t->n_retrip++; if (t->g_shift < TMA_GUARD_MAXSHIFT) t->g_shift++; }
      else t->g_gen = t->mir_gen, t->g_shift = 0;
      t->g_need = TMA_GUARD_CLEAN << t->g_shift, t->g_clean = 0, t->g_ready = 0;
    }
    if (t->n_trip <= 8) { /* name the slot (the RECLOG ring may have wrapped by the time anyone looks) */
      int fd = -1;
      for (int k = 0; k < nw && k < mn; k++) if (w[k] != mw[k]) { fd = k; break; }
      printf("TMA_TRIP %llu gen %u a20 %u (frame %d slot %d): glue n_ss %d n_rel %d nw %d verdict %d cause %d tag %08x hash %08x t_send %d us | "
             "mirror nw %d verdict %d hash %08x | first differing word %d: glue %08x mirror %08x | guarded %d window %u\n",
             (unsigned long long)t->n_trip, t->mir_gen, a20, frame, slot, pc.n_ss, n, nw, pc.verdict, pc.cause, pc.tag, ref->hash, pc.t_send_us, mn, mv,
             r5s1_pc_hash(mw, mn), fd, fd >= 0 ? w[fd] : 0u, fd >= 0 ? mw[fd] : 0u, t->nw_guard, t->g_need);
    }
  }
  return 1;
}
static inline int tma_post(r5mb_tx_t *tx, uint32_t type, const void *cfg, uint32_t size, uint32_t gen)
{
  for (uint32_t o = 0; o < size; o += R5S1_CHUNK) {
    r5s1_chunk_t *k = (r5s1_chunk_t *)r5mb_tx_claim(tx);
    if (!k) return -1;
    memset(k, 0, sizeof *k);
    k->gen = gen, k->off = (uint16_t)o, k->len = (uint16_t)(size - o < R5S1_CHUNK ? size - o : R5S1_CHUNK);
    memcpy(k->data, (const uint8_t *)cfg + o, k->len);
    r5mb_tx_post(tx, type, sizeof *k, gen);
  }
  return 0;
}
#define TMA_BOXES ((sizeof(r5c_pccfg_t) + R5S1_CHUNK - 1u) / R5S1_CHUNK + (sizeof(r5t_cfg_t) + R5S1_CHUNK - 1u) / R5S1_CHUNK + 1u)
/* CTL2: the newest generation (guarded if its generation tripped); a full CTL2 = retried next time, nothing posted */
static inline int tma_forward(r5s3_tma_t *t, r5mb_tx_t *tx)
{
  if (!t->fwd_pend || !t->nw_have) return 0;
  if (r5c_tx_free(tx) < TMA_BOXES) { t->n_full++; return -1; }
  rl_tmcfg_t r = t->nw;
  if (t->nw_now && !t->nw_guard) { /* a restored generation (or a re-forwarded one): its templates are the ones in force -> now */
    r.tm.act_abs = R5T_ACT_NOW, r.tm.csum = r5t_cfg_csum(&r.tm);
  }
  if (t->nw_guard) {
    r.gen |= 0x80000000u;
    r.pc.gen = r.gen, r.pc.csum = r5c_pccfg_csum(&r.pc);
    r.tm.gen = r.gen, r.tm.scope |= R5S3_TS_GUARD, r.tm.act_abs = R5T_ACT_NOW, r.tm.pc_csum = r.pc.csum, r.tm.csum = r5t_cfg_csum(&r.tm);
  }
  if (tma_post(tx, R5C_T_PCCFG_CHUNK, &r.pc, sizeof r.pc, r.gen) || tma_post(tx, R5C_T_TMCFG_CHUNK, &r.tm, sizeof r.tm, r.gen)) return -1;
  r5c_cfg_active_t *a = (r5c_cfg_active_t *)r5mb_tx_claim(tx);
  if (!a) return -1;
  a->gen = r.gen, a->abs_slot = r.tm.act_abs, a->csum = r.tm.csum, a->size = sizeof r.tm;
  r5mb_tx_post(tx, R5C_T_TMCFG_ACTIVE, sizeof *a, r.gen);
  t->fwd_pend = 0, t->n_fwd++, t->nw_now = 0;
  t->n_fwd_guard += t->nw_guard != 0;
  return 0;
}
static inline void tma_report(const char *tag, const r5s3_tma_t *t, const volatile r5s3_page_t *pg)
{
  static const char *const KN[R5S3_K_N] = {R5S3_K_NAMES};
  printf("%s S3 agent: TMCFG records %llu (bad %llu; start %llu maccfg %llu poll %llu; refreshes %llu), forwarded %llu (guarded %llu, skipped %llu, CTL2 full %llu); "
         "mirror gen %u; guard: compared %llu equal %llu, slots different %llu, trips %llu (explained by an RA / scope publish %llu, unexplained %llu%s), mirror refused %llu, no mirror %llu, trunc %llu",
         tag, (unsigned long long)t->n_rec, (unsigned long long)t->n_bad, (unsigned long long)t->n_rec_start, (unsigned long long)t->n_rec_mac,
         (unsigned long long)t->n_rec_poll, (unsigned long long)t->n_refresh, (unsigned long long)t->n_fwd, (unsigned long long)t->n_fwd_guard, (unsigned long long)t->n_skip,
         (unsigned long long)t->n_full, t->mir_gen, (unsigned long long)t->n_cmp, (unsigned long long)t->n_eq, (unsigned long long)t->n_slots_bad,
         (unsigned long long)t->n_trip, (unsigned long long)t->n_trip_ra, (unsigned long long)t->n_trip_unexpl, t->tp_open ? ", 1 open" : "",
         (unsigned long long)t->n_mir_ref, (unsigned long long)t->n_nomir, (unsigned long long)t->n_trunc);
  printf("; re-forwards %llu", (unsigned long long)t->n_reforward);
  printf("; torn records %llu", (unsigned long long)t->n_torn);
  printf("; guard expiry: restores %llu, re-trips %llu, window %u%s", (unsigned long long)t->n_unguard, (unsigned long long)t->n_retrip, t->g_need,
         t->nw_guard ? (t->g_ready ? " (guarded, ready)" : " (guarded)") : "");
  if (pg && pg->magic == R5S3_MAGIC) {
    printf("\n%s S3 R5 |", tag);
    for (int i = 0; i < R5S3_K_N; i++) printf(" %s=%u", KN[i], pg->k[i]);
  } else if (pg)
    printf("\n%s S3 R5: no S3 page (magic %08x)", tag, pg->magic);
  printf("\n");
}
#endif
