/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s2_a53.h: Who sends a slot's downlink jobs, the R5 or the A53: the A53's side of the claim protocol.
 */
/* Reads the R5's claims DIRECTLY from the shared page (no agent in between).
 * Protocol: r5s2_page.h. Call r5s2_a53_tick() once per slot and r5s2_a53_decide() right before the A53 would send a slot's PDSCH /
 * PDCCH job, for EVERY such slot while attached (armed or not: an R5 can be mid-claim when the glue revokes).
 * Rules
 * 
 *  -   the steal marks are refreshed every slot to now - 64 when older (a circular a20 mark never ages past half a lap, so the R5's
 *      compare stays valid after any DL-idle gap); the "too old" rule needs the R5's done mark to have MOVED within 20 ms.
 *  -   the visibility wait starts AFTER the steal store + dsb sy + read-back; dsb sy / dmb sy (the R5 is outside the A53's domains);
 *      the store-to-visible delay is measured by the agent (r5_agent/r5s6_agent.c, r5s2_page.h); the glue
 *        reads it.
 *  -   the page is written ONLY while it is valid (magic + boot), the R5 is alive and no quiesce is requested; on a quiesce request the
 *      glue writes ONE word (g_magic = 0: its ack - the stopper waits for it, so the memory is still the R5's) and never again; on a
 *      dead R5 or an invalid page it detaches WITHOUT any write (the old R5's last decisions + 64 slots stay its own: hold).
 *  -   After a send the A53 reads the entry again: SENT / CLAIM there = a double (counted per class, dbl_seen: the glue revokes at once and never re-arms).
 *
 *  -   the tie: the A53 saw CLAIM (R5 owns, nothing sent) while the R5's re-check saw the A53's steal (WITHDRAWN, nothing sent) = a
 *      PDSCH job NOBODY sent (the TB is lost: deadline NACK on the host, NACK-default on the board). The A53 now waits (bounded,
 *      R5S2_CLAIM_WAIT) for the claim to resolve: SENT -> R5; WITHDRAWN -> the A53 sends (WITHDRAWN is final, the R5 never wrote prod_r
 *      for it: no double possible); still CLAIM at the bound -> R5 as before (an R5 dead mid-claim), counted "claimunres".
 *  -   after leaving the page, the final copy ("snapshot", 64 entries) and the hold marks were compared in the circular a20 numbering
 *      ONLY: the same a20 values matched again every 10.24-s lap, for good (44 PDCCH slots per lap decided "R5", nobody sent them -> missing
 *      DCIs every lap). Both now apply only within R5S2_POST_TICKS (1 s) of leaving / of the hold.
 *
 * G5W = the A53 WAITS for the R5's decision before it steals. Without it, all 417 A53 PDSCH sends of the armed
 *  window were steal races (R5 view: ref_stolen 238 + wd_steal 179; glue view: noent 213 + refused 28 + withdrawn 94
 *  + claimwd 82), ~2.4 per 10 s, Poisson-like, none from REF_AGENT / scope. r5s2_a53_decide_w() first only READS the
 *  slot's entry (no steal store) while the R5 is alive and armed, until: SENT -> R5 (no steal at all); REFUSED /
 *  WITHDRAWN -> the normal path (A53 sends); the R5's live done mark passed the slot with no entry (it skipped it) ->
 *  normal path; wait_until (the glue: min(T(n) + G5W_US, now + G5W_CAP_US)) -> normal path. A CLAIM is polled on (it
 *  resolves in ~V + the R5's re-check; nothing of ours can withdraw it, we have not stolen). Correctness is
 *  unchanged: the read phase writes nothing; every A53 send still goes through the steal + Dekker re-check of
 *  r5s2_a53_decide. */
#ifndef R5S2_A53_H
#define R5S2_A53_H
#include <stdint.h>
#include <string.h>
#include "ue_r5mb.h"
#include "r5c_msg.h"
#include "r5s2_page.h"

#if defined(R5S2_A53_FULLMB)
#elif defined(__aarch64__) && !defined(R5MB_HOSTCLOCK)
#define R5S2_A53_FULLMB() __asm__ volatile("dmb sy" ::: "memory")
#define R5S2_A53_DSB() __asm__ volatile("dsb sy" ::: "memory")
#else
#include <stdatomic.h>
#define R5S2_A53_FULLMB() atomic_thread_fence(memory_order_seq_cst)
#define R5S2_A53_DSB() atomic_thread_fence(memory_order_seq_cst)
#endif
#ifndef R5S2_A53_HOOK
#define R5S2_A53_HOOK(a, c, n) ((void)0)
#endif
#ifndef R5S2_A53_HOOK_PREWAIT
#define R5S2_A53_HOOK_PREWAIT(a, c, n, it) ((void)0)
#endif
#ifndef R5S2_A53_HOOK_CLAIMWAIT
#define R5S2_A53_HOOK_CLAIMWAIT(a, c, n) ((void)0)
#endif
/* 4 x V, at least 30 us. UE_thread spins only on a CLAIM decision (measured: 4 of 143 745 PDSCH decisions) */
#ifndef R5S2_CLAIM_WAIT_MIN_TICKS
#define R5S2_CLAIM_WAIT_MIN_TICKS 3000u
#endif
#ifndef R5S2_POST_TICKS
#define R5S2_POST_TICKS 100000000ull
#endif

enum { R5S2_OWN_A53 = 0, R5S2_OWN_R5 = 1 };
enum { /* why the A53 decided (counters) */
  R5S2_D_SENT = 0,   /* R5 entry SENT: R5 owns */
  R5S2_D_CLAIM,      /* R5 entry CLAIM (its decision in flight): R5 owns (it sends or withdraws; a withdraw = a missed slot) */
  R5S2_D_REFUSED,    /* R5 entry REFUSED: A53 sends */
  R5S2_D_WITHDRAWN,  /* R5 entry WITHDRAWN: A53 sends */
  R5S2_D_NOENT,      /* no entry of this slot (the R5 never claimed it before our steal was visible): A53 sends */
  R5S2_D_STALE,      /* an entry with this a20 but not of the current R5 lap / a dead R5: ignored, A53 sends */
  R5S2_D_TOOOLD,     /* the A53 is > 48 slots behind the R5's live decisions: cannot know, R5 owns (nothing sent by the A53) */
  R5S2_D_TORN,       /* the entry changed during 3 reads: treated as CLAIM (R5 owns) */
  R5S2_D_NOTATT,     /* not attached / never armed: A53 (no steal needed) */
  R5S2_D_HOLD,       /* the page went invalid / the R5 died: a slot the old R5 may have claimed -> R5 owns (nothing sent) */
  R5S2_D_PAGEGONE,   /* the page went invalid / the R5 died, a slot after the hold: A53 */
  R5S2_D_CLAIMWD,
  R5S2_D_CLAIMUNRES, /* a lost job if it never sends */
  R5S2_D_N
};
#define R5S2_D_NAMES "sent", "claim", "refused", "withdrawn", "noent", "stale", "tooold", "torn", "notatt", "hold", "pagegone", "claimwd", "claimunres"
enum { R5S2_DET_NONE = 0, R5S2_DET_STAGE, R5S2_DET_QUIESCE, R5S2_DET_R5DEAD, R5S2_DET_PAGE, R5S2_DET_DOUBLE };
#define R5S2_DET_NAMES "none", "stage", "quiesce", "r5dead", "page", "double"

#define R5S2_AUDIT_N 128
typedef struct {
  uint8_t *shm;
  r5s2_hdr_t *h;
  r5c_ctl_t *ctl;
  r5s2_ent_t *tab[R5S2_NC];
  int attached, armed, armed_ever;
  uint32_t boot_id, gen, epoch, parts, vis_ticks;
  uint32_t last_r5hb;
  uint64_t t_r5hb;
  uint64_t n_dec[R5S2_NC][R5S2_D_N];
  uint64_t n_arm, n_revoke, n_r5dead, steal_ticks_max;
  int last_why;                  /* the reason of the last decision (R5S2_D_*) */
  uint32_t done_seen[R5S2_NC];   /* the R5's newest decided slot per class, as last read from a valid page (1 << 31 | a20) */
  uint64_t t_done[R5S2_NC];      /* r5mb_now() when the R5's done mark last moved */
  uint32_t hold[R5S2_NC];        /* after the page went invalid / the R5 died: slots <= hold stay the old R5's */
  int detaching;                 /* r5s2_a53_detach_begin: revoked, steals continue until detached */
  uint32_t q0;                   /* q_req when attached (a later change = a quiesce request) */
  uint32_t hold_epoch, hold_epoch_ok; /* the old R5's tag epoch for held slots (after a re-attach) */
  int snap_ok;                   /* the final tables, copied when the R5 stopped for good (quiesce / detach): decisions after */
  uint32_t snap_done[R5S2_NC];
  r5s2_ent_t snap[R5S2_NC][R5S2_NTAB];
  uint64_t t_det;
  uint64_t t_left;
  uint64_t t_hold;
  int nowrite;                   /* the page is never written again */
  int det_why;                   /* R5S2_DET_* (why the glue left the page) */
  struct { uint32_t a20, r5abs; uint64_t t; int8_t cls, on; } au[R5S2_AUDIT_N];
  uint32_t au_p;
  uint64_t n_dbl[R5S2_NC], n_audit[R5S2_NC];
  int dbl_seen;
  /* the probe */
  uint32_t vis_p9999[2];         /* a2r, r2a (ticks), from the last probe */
  uint32_t ulmask;               /* R5S2_V | UL-only slots (a20 % 20), set by the glue before arming (0 = unknown) */
  /* the longest wait (ticks) */
  uint64_t n_w[R5S2_NC][6];
  uint64_t w_ticks_max[R5S2_NC];
  int last_w;                    /* how the last r5s2_a53_decide_w call's wait ended (G5W_*), -1 = it did not wait */
} r5s2_a53_t;
enum { G5W_ENTER = 0, G5W_SENT, G5W_REF, G5W_PASSED, G5W_TIMEOUT, G5W_GONE };
#define G5W_NAMES "enter", "sent", "ref", "passed", "timeout", "gone"

#define R5S2_R5_DEAD_TICKS 2000000u   /* 20 ms without r5_hb: the glue leaves the page (no write) */
#define R5S2_R5_FRESH_TICKS 500000000u /* 5 s: an entry of an R5 silent for longer than this is never trusted (< 10.24 s lap) */
#define R5S2_DONE_LIVE_TICKS 2000000u /* the R5's done mark is "live" only if it moved within 20 ms */
#define R5S2_AUDIT_AFTER_TICKS 100000u /* re-read 1 ms after the A53's decision */
#define R5S2_MARK_LAG 64u             /* the steal marks never lag more than this behind the glue's present slot */

static inline int r5s2_a53_page_ok(const r5s2_a53_t *a)
{
  return a->h->magic == R5S2_MAGIC && a->h->boot_id == a->boot_id && a->ctl->r5_fw_id == R5S2_FW_ID;
}
static inline int r5s2_a53_can_write(const r5s2_a53_t *a)
{
  return a->attached && !a->nowrite && r5s2_a53_page_ok(a) && a->h->q_req == a->q0;
}

static inline int r5s2_a53_attach(r5s2_a53_t *a, uint8_t *shm, uint32_t pid)
{
  /* a re-attach (new R5 boot) keeps the old R5's hold marks: its last claims may still be undecided by the A53 */
  uint32_t hold[R5S2_NC], ds[R5S2_NC];
  const uint32_t hep = a->attached ? a->epoch : a->hold_epoch, hok = a->attached ? 1u : a->hold_epoch_ok;
  const uint64_t th = a->attached ? r5mb_now() : a->t_hold;
  for (int k = 0; k < R5S2_NC; k++)
    hold[k] = (a->attached && (a->done_seen[k] & R5S2_V)) ? R5S2_V | (((a->done_seen[k] & 0x7FFFFFFFu) + 64u) % R5S2_A20)
              : (a->hold[k] & R5S2_V) ? a->hold[k] : 0u, ds[k] = 0;
  memset(a, 0, sizeof *a);
  for (int k = 0; k < R5S2_NC; k++)
    a->hold[k] = hold[k], a->done_seen[k] = ds[k];
  a->hold_epoch = hep, a->hold_epoch_ok = hok, a->t_hold = th;
  r5c_ctl_t *c = (r5c_ctl_t *)shm;
  r5s2_hdr_t *h = (r5s2_hdr_t *)(shm + R5S2_OFF);
  if (c->magic != R5C_MAGIC || c->r5_fw_id != R5S2_FW_ID || h->magic != R5S2_MAGIC || h->version != R5S2_VERSION)
    return -1;
  a->shm = shm, a->h = h, a->ctl = c;
  for (int k = 0; k < R5S2_NC; k++)
    a->tab[k] = r5s2_tab(shm, k);
  a->boot_id = h->boot_id;
  a->gen = h->auth_gen;
  a->q0 = h->q_req;
  a->last_r5hb = h->r5_hb, a->t_r5hb = r5mb_now();
  h->g_pid = pid;
  R5MB_WMB();
  h->g_magic = R5S2_GLUE_MAGIC;
  R5MB_WMB();
  a->attached = 1;
  return 0;
}
/* copy the R5's final decisions (memory still the R5's: before the ack / while the page is valid) */
static inline void r5s2_a53_snapshot(r5s2_a53_t *a)
{
  for (int k = 0; k < R5S2_NC; k++) {
    a->snap_done[k] = a->h->done[k];
    for (uint32_t i = 0; i < R5S2_NTAB; i++) {
      const r5s2_ent_t *e = &a->tab[k][i];
      a->snap[k][i].w0 = e->w0, a->snap[k][i].r5abs = e->r5abs, a->snap[k][i].tag = e->tag, a->snap[k][i].info = e->info;
    }
  }
  a->snap_ok = 1;
}
/* hold = the old R5's last decision + 96 slots (48 ms): it was silent for >= 20 ms before we noticed, and a zombie R5 resuming claims
   only while our time stamp is < 5 ms old (= our leave + ~10 slots): 96 covers both with ~20 ms to spare */
#define R5S2_HOLD_SLOTS 96u
static inline void r5s2_a53_hold_from_seen(r5s2_a53_t *a)
{
  for (int k = 0; k < R5S2_NC; k++)
    if (a->done_seen[k] & R5S2_V) {
      const uint32_t cand = R5S2_V | (((a->done_seen[k] & 0x7FFFFFFFu) + R5S2_HOLD_SLOTS) % R5S2_A20);
      if (!(a->hold[k] & R5S2_V) || r5s2_cd(cand & 0x7FFFFFFFu, a->hold[k] & 0x7FFFFFFFu) > 0)
        a->hold[k] = cand, a->hold_epoch = a->epoch, a->hold_epoch_ok = 1, a->t_hold = r5mb_now();
    }
}
static void r5s2_a53_audit(r5s2_a53_t *a, int all, int wr);
/* leave the page. how: R5S2_DET_*. A quiesce request: the final copy + ONE ack write (g_magic = 0; the stopper waits for it). A dead
   R5 / an invalid page: NO write at all; the old R5's last decisions + 64 slots stay its own (hold). The stage's detach / a double:
   the final copy, g_magic = 0 (the page is valid and the R5 alive: no stopper acts before this ack). */
static inline void r5s2_a53_leave(r5s2_a53_t *a, int how)
{
  if (!a->attached)
    return;
  const int pok = r5s2_a53_page_ok(a);
  if (pok)
    r5s2_a53_audit(a, 1, 0); /* the pending re-reads against the live page (no write: leaving) */
  if (pok && how != R5S2_DET_PAGE)
    r5s2_a53_snapshot(a);
  if (how == R5S2_DET_R5DEAD || how == R5S2_DET_PAGE)
    r5s2_a53_hold_from_seen(a);
  else if (pok)
    a->h->g_magic = 0; /* the glue's LAST write */
  a->nowrite = 1, a->attached = 0, a->armed = 0, a->det_why = how, a->t_left = r5mb_now();
}
/* now_a20 < 0: no refresh. Returns 1 while attached and the R5 alive. */
static inline int r5s2_a53_tick(r5s2_a53_t *a, int32_t now_a20)
{
  if (!a->attached)
    return 0;
  r5s2_hdr_t *h = a->h;
  const uint64_t t = r5mb_now();
  if (!r5s2_a53_page_ok(a)) { r5s2_a53_leave(a, R5S2_DET_PAGE); return 0; }
  if (h->q_req != a->q0) { r5s2_a53_leave(a, R5S2_DET_QUIESCE); return 0; }
  const uint32_t rh = h->r5_hb;
  if (rh != a->last_r5hb)
    a->last_r5hb = rh, a->t_r5hb = t;
  for (int k = 0; k < R5S2_NC; k++) {
    const uint32_t dn = h->done[k];
    if ((dn & R5S2_V) && dn != a->done_seen[k]) {
      if (!(a->done_seen[k] & R5S2_V) || r5s2_cd(dn & 0x7FFFFFFFu, a->done_seen[k] & 0x7FFFFFFFu) > 0)
        a->done_seen[k] = dn;
      a->t_done[k] = t;
    }
  }
  if (t - a->t_r5hb >= R5S2_R5_DEAD_TICKS) { a->n_r5dead++; r5s2_a53_leave(a, R5S2_DET_R5DEAD); return 0; }
  h->g_t_lo = (uint32_t)t, h->g_t_hi = (uint32_t)(t >> 32);
  R5MB_WMB();
  h->g_hb = h->g_hb + 1u;
  if (now_a20 >= 0)
    for (int k = 0; k < R5S2_NC; k++) { /* a mark older than now - 64 moves to now - 64 (those slots are decided long ago) */
      const uint32_t m = h->steal[k], fl = ((uint32_t)now_a20 + R5S2_A20 - R5S2_MARK_LAG) % R5S2_A20;
      if (!(m & R5S2_V) || r5s2_cd(fl, m & 0x7FFFFFFFu) > 0)
        h->steal[k] = R5S2_V | fl;
    }
  r5s2_a53_audit(a, 0, 1);
  return 1;
}
static inline int r5s2_a53_hb(r5s2_a53_t *a) { return r5s2_a53_tick(a, -1); }
static inline void r5s2_a53_publish(r5s2_a53_t *a, uint32_t want, uint32_t from_a20, uint32_t epoch, uint32_t parts)
{
  if (!r5s2_a53_can_write(a))
    return;
  r5s2_hdr_t *h = a->h;
  h->auth_want = want, h->auth_from = R5S2_V | (from_a20 % R5S2_A20), h->epoch = epoch & 0xFFu, h->parts = parts;
  h->pad2[0] = a->vis_ticks;
  h->pad2[R5S2_ULMASK_W] = a->ulmask;
  R5MB_WMB();
  h->auth_gen = ++a->gen;
  R5S2_A53_FULLMB();
}
/* open the window from slot from_a20 on (the glue gives a slot >= 4 ahead of its present); tags carry epoch */
static inline void r5s2_a53_arm(r5s2_a53_t *a, uint32_t from_a20, uint32_t epoch, uint32_t parts)
{
  if (!r5s2_a53_can_write(a) || a->dbl_seen)
    return;
  a->armed_ever = 1; /* from now on every A53 send of a slot goes through the steal (before the R5 can see the window) */
  R5S2_A53_FULLMB();
  a->armed = 1, a->epoch = epoch & 0xFFu, a->parts = parts;
  r5s2_a53_publish(a, 1, from_a20, epoch, parts);
  a->n_arm++;
}
/* end the window now (resync / epoch change, a double, stop): the R5's next claims fail their re-check; slots it already claimed
   stay its own (the steal rule finds them) */
static inline void r5s2_a53_revoke(r5s2_a53_t *a)
{
  if (!a->attached || !a->armed)
    return;
  a->armed = 0;
  r5s2_a53_publish(a, 0, a->h->auth_from & 0x7FFFFFFFu, a->epoch, a->parts);
  a->n_revoke++;
}
static inline int r5s2_a53_acked(const r5s2_a53_t *a) { return a->attached && a->h->auth_gen_ack == a->gen && a->h->auth_state == 2; }
/* the earliest window start for a (re-)arm at the glue's present slot now_a20: >= 4 ahead, and past every slot a previous R5 boot
   may still own (the hold marks), so the new R5 never sends a held slot */
static inline uint32_t r5s2_a53_min_from(const r5s2_a53_t *a, uint32_t now_a20)
{
  uint32_t f = (now_a20 + 4u) % R5S2_A20;
  for (int k = 0; k < R5S2_NC; k++)
    if ((a->hold[k] & R5S2_V) && r5s2_cd((a->hold[k] & 0x7FFFFFFFu) + 1u, f) > 0 && r5s2_cd(a->hold[k] & 0x7FFFFFFFu, now_a20) > -128)
      f = ((a->hold[k] & 0x7FFFFFFFu) + 1u) % R5S2_A20;
  return f;
}
/* the stage's stop: revoke now; the steals go on for >= 100 ms (the R5 claims only with a glue time stamp < 5 ms old), then
   r5s2_a53_detach_poll leaves the page */
static inline void r5s2_a53_detach_begin(r5s2_a53_t *a)
{
  if (!a->attached || a->detaching)
    return;
  r5s2_a53_revoke(a);
  a->detaching = 1, a->t_det = r5mb_now();
}
/* the end of a stage detach: 1 = left the page now */
static inline int r5s2_a53_detach_poll(r5s2_a53_t *a)
{
  if (!a->attached)
    return 0;
  if (!r5s2_a53_page_ok(a)) { r5s2_a53_leave(a, R5S2_DET_PAGE); return 1; }
  if (a->h->q_req != a->q0) { r5s2_a53_leave(a, R5S2_DET_QUIESCE); return 1; }
  /* no window for >= 100 ms (the R5 took the revoke, or it is silent: its claims re-check the revoked window anyway) */
  if (a->detaching && r5mb_now() - a->t_det > 10000000u &&
      (a->h->auth_state != 2u || r5mb_now() - a->t_r5hb > R5S2_R5_DEAD_TICKS)) {
    r5s2_a53_leave(a, R5S2_DET_STAGE);
    return 1;
  }
  return 0;
}
/* re-read the entries of the slots the A53 sent (>= 1 ms later, or all: at leave). SENT / CLAIM of the same lap = a double. */
static void r5s2_a53_audit(r5s2_a53_t *a, int all, int wr)
{
  const uint64_t t = r5mb_now();
  for (uint32_t i = 0; i < R5S2_AUDIT_N; i++) {
    if (!a->au[i].on || (!all && t - a->au[i].t < R5S2_AUDIT_AFTER_TICKS))
      continue;
    const int k = a->au[i].cls;
    const r5s2_ent_t *e = &a->tab[k][a->au[i].a20 % R5S2_NTAB];
    const uint32_t w0 = e->w0, ab = e->r5abs;
    const int st = r5s2_ent_st(w0);
    const int32_t d = (int32_t)(ab - a->au[i].r5abs);
    a->n_audit[k]++;
    if (r5s2_ent_a20(w0) == a->au[i].a20 && (st == R5S2_E_SENT || st == R5S2_E_CLAIM) && d > -64 && d < 64) {
      a->n_dbl[k]++;
      a->dbl_seen = 1;
    }
    a->au[i].on = 0;
  }
  if (wr && r5s2_a53_can_write(a))
    for (int k = 0; k < R5S2_NC; k++)
      a->h->n_dbl[k] = (uint32_t)a->n_dbl[k], a->h->n_audit[k] = (uint32_t)a->n_audit[k];
}
static inline void r5s2_a53_audit_add(r5s2_a53_t *a, int cls, uint32_t a20)
{
  uint32_t i = a->au_p++ % R5S2_AUDIT_N;
  if (a->au[i].on) { /* the ring is full (> 128 A53 sends within 1 ms: impossible at 2 slots / ms): check it now */
    r5s2_a53_audit(a, 1, 0);
  }
  a->au[i].cls = (int8_t)cls, a->au[i].a20 = a20, a->au[i].r5abs = a->ctl->r5_abs, a->au[i].t = r5mb_now(), a->au[i].on = 1;
}

/* Returns 1 = the R5 SENT the slot (*tag set; nothing stolen), 0 = go on with the normal decision. */
#ifndef R5S2_G5W_HB_TICKS
#define R5S2_G5W_HB_TICKS 50000u /* the R5's main loop must bump r5_hb within 500 us while we wait, else G5W_GONE */
#endif
static inline int r5s2_a53_g5w(r5s2_a53_t *a, int cls, uint32_t a20, uint64_t wait_until, uint32_t *tag)
{
  a->last_w = -1;
  if (!wait_until || !a->attached || !a->armed || a->detaching || a->nowrite || !r5s2_a53_page_ok(a))
    return 0;
  r5s2_hdr_t *h = a->h;
  const uint64_t t0 = r5mb_now();
  if (t0 >= wait_until || t0 - a->t_r5hb >= R5S2_R5_DEAD_TICKS / 4u || h->auth_state != 2u)
    return 0; /* no time left / an R5 not heard for 5 ms / the R5 has not taken the window: no wait */
  a->n_w[cls][G5W_ENTER]++;
  const r5s2_ent_t *e = &a->tab[cls][a20 % R5S2_NTAB];
  int why = G5W_TIMEOUT;
  uint32_t hb0 = h->r5_hb;
  uint64_t t_hb = t0;
  for (uint32_t it = 0;; it++) {
    R5S2_A53_HOOK_PREWAIT(a, cls, a20, it);
    const uint32_t w0 = e->w0;
    R5MB_RMB();
    const uint32_t ab = e->r5abs, tg = e->tag;
    R5MB_RMB();
    const uint64_t t = r5mb_now();
    if (e->w0 == w0 && r5s2_ent_a20(w0) == a20) {
      const int st = r5s2_ent_st(w0);
      const int32_t d = (int32_t)(a->ctl->r5_abs - ab);
      if (st != R5S2_E_NONE && d >= -8 && d < (int32_t)(R5S2_A20 / 2u)) { /* this lap's entry (as decide's freshness rule) */
        if (st == R5S2_E_SENT) {
          a->n_w[cls][G5W_SENT]++;
          if (t - t0 > a->w_ticks_max[cls]) a->w_ticks_max[cls] = t - t0;
          a->n_dec[cls][a->last_why = R5S2_D_SENT]++;
          a->last_w = G5W_SENT;
          *tag = tg ? tg : r5s2_tag(a->epoch, a20, cls);
          return 1;
        }
        if (st == R5S2_E_REFUSED || st == R5S2_E_WITHDRAWN) { why = G5W_REF; break; }
        /* CLAIM: the R5's decision is in flight; we have not stolen, so it ends SENT unless the window is revoked: poll on */
      }
    }
    { /* the R5 passed this slot without an entry for it (no DCI group / no job of this slot on the R5): it never comes back */
      const uint32_t dn = h->done[cls];
      if ((dn & R5S2_V) && r5s2_cd(a20, dn & 0x7FFFFFFFu) < 0 && !(r5s2_ent_a20(e->w0) == a20 && r5s2_ent_st(e->w0) == R5S2_E_CLAIM)) {
        why = G5W_PASSED;
        break;
      }
    }
    const uint32_t hb = h->r5_hb; /* the R5 must keep running while we wait (its main loop bumps r5_hb every pass) */
    if (hb != hb0) hb0 = hb, t_hb = t;
    if (t - t_hb > R5S2_G5W_HB_TICKS || !r5s2_a53_page_ok(a) || h->auth_state != 2u) { why = G5W_GONE; break; } /* R5 silent 500 us / gone */
    if (t >= wait_until) break;
  }
  const uint64_t t1 = r5mb_now();
  if (t1 - t0 > a->w_ticks_max[cls]) a->w_ticks_max[cls] = t1 - t0;
  a->n_w[cls][why]++;
  a->last_w = why;
  return 0;
}
static inline int r5s2_a53_decide(r5s2_a53_t *a, int cls, uint32_t a20, uint32_t *tag);
/* the decision with the G5W wait first (wait_until = 0: exactly r5s2_a53_decide) */
static inline int r5s2_a53_decide_w(r5s2_a53_t *a, int cls, uint32_t a20, uint64_t wait_until, uint32_t *tag)
{
  a20 %= R5S2_A20;
  a->last_w = -1;
  const int hold_live = (a->hold[cls] & R5S2_V) && r5mb_now() - a->t_hold < R5S2_POST_TICKS;
  if (!(hold_live && r5s2_le_mark(a20, a->hold[cls])) && r5s2_a53_g5w(a, cls, a20, wait_until, tag))
    return R5S2_OWN_R5;
  return r5s2_a53_decide(a, cls, a20, tag);
}

/* who sends slot a20's job of class cls. R5: *tag = the tag to register (the R5's). A53: the A53 sends its own job (its steal is
   already visible to the R5, which will never send this slot). */
static inline int r5s2_a53_decide(r5s2_a53_t *a, int cls, uint32_t a20, uint32_t *tag)
{
  a20 %= R5S2_A20;
  const uint64_t tnow = r5mb_now();
  const int hold_live = (a->hold[cls] & R5S2_V) && tnow - a->t_hold < R5S2_POST_TICKS;
  if (!a->attached && ((a->snap_ok && tnow - a->t_left < R5S2_POST_TICKS) || hold_live)) {
    if (a->snap_ok && tnow - a->t_left < R5S2_POST_TICKS) { /* left the page after the R5 stopped claiming: its last 64 decisions per class from the final copy */
      const uint32_t dn = a->snap_done[cls];
      if ((dn & R5S2_V) && r5s2_le_mark(a20, dn) && r5s2_cd(a20, dn & 0x7FFFFFFFu) > -(int32_t)R5S2_NTAB) {
        const r5s2_ent_t *e = &a->snap[cls][a20 % R5S2_NTAB];
        const int st = r5s2_ent_st(e->w0);
        if (r5s2_ent_a20(e->w0) == a20 && (st == R5S2_E_CLAIM || st == R5S2_E_SENT)) {
          a->n_dec[cls][a->last_why = (st == R5S2_E_SENT ? R5S2_D_SENT : R5S2_D_CLAIM)]++;
          *tag = e->tag;
          return R5S2_OWN_R5;
        }
      }
    }
    if (hold_live && r5s2_le_mark(a20, a->hold[cls]) && r5s2_cd(a20, a->hold[cls] & 0x7FFFFFFFu) > -160) {
      a->n_dec[cls][a->last_why = (R5S2_D_HOLD)]++;
      *tag = r5s2_tag(a->hold_epoch_ok ? a->hold_epoch : a->epoch, a20, cls);
      return R5S2_OWN_R5;
    }
    a->n_dec[cls][a->last_why = (a->det_why == R5S2_DET_R5DEAD || a->det_why == R5S2_DET_PAGE ? R5S2_D_PAGEGONE : R5S2_D_NOTATT)]++;
    return R5S2_OWN_A53;
  }
  if (!a->attached || !a->armed_ever) {
    a->n_dec[cls][a->last_why = (R5S2_D_NOTATT)]++;
    return R5S2_OWN_A53;
  }
  r5s2_hdr_t *h = a->h;
  if (r5s2_a53_detach_poll(a)) /* detach finished / a quiesce request / the page gone: decide without the page */
    return r5s2_a53_decide(a, cls, a20, tag);
  if (!r5s2_a53_can_write(a)) { /* (a quiesce request between the checks) */
    r5s2_a53_leave(a, R5S2_DET_QUIESCE);
    return r5s2_a53_decide(a, cls, a20, tag);
  }
  if (hold_live && r5s2_le_mark(a20, a->hold[cls]) && r5s2_cd(a20, a->hold[cls] & 0x7FFFFFFFu) > -160) {
    a->n_dec[cls][a->last_why = (R5S2_D_HOLD)]++; /* a slot the previous R5 boot may have claimed */
    *tag = r5s2_tag(a->hold_epoch_ok ? a->hold_epoch : a->epoch, a20, cls);
    return R5S2_OWN_R5;
  }
  uint64_t t0 = 0;
  /* steal: never move the mark backwards (a later slot already stolen covers this one) */
  if (!r5s2_le_mark(a20, h->steal[cls]))
    h->steal[cls] = R5S2_V | a20;
  R5S2_A53_FULLMB();
  R5S2_A53_DSB();
  (void)h->steal[cls];
  R5S2_A53_DSB();
  t0 = r5mb_now();               /* the wait starts AFTER the store is complete (dsb + read-back) */
  if (a->vis_ticks)
    while (r5mb_now() - t0 < a->vis_ticks) { }
  R5S2_A53_HOOK(a, cls, a20);
  const uint64_t ds = t0 ? r5mb_now() - t0 : 0;
  if (ds > a->steal_ticks_max)
    a->steal_ticks_max = ds;
  const r5s2_ent_t *e = &a->tab[cls][a20 % R5S2_NTAB];
  uint32_t w0 = 0, abs = 0, tg = 0;
  int ok = 0;
  for (int i = 0; i < 3 && !ok; i++) {
    w0 = e->w0;
    R5MB_RMB();
    abs = e->r5abs, tg = e->tag;
    R5MB_RMB();
    ok = e->w0 == w0;
  }
  const uint32_t ex = r5s2_tag(a->epoch, a20, cls);
  if (!r5s2_a53_page_ok(a)) { /* re-formatted while we read it */
    r5s2_a53_leave(a, R5S2_DET_PAGE);
    return r5s2_a53_decide(a, cls, a20, tag);
  }
  {
    const uint32_t dn = h->done[cls];
    if ((dn & R5S2_V) && (!(a->done_seen[cls] & R5S2_V) || r5s2_cd(dn & 0x7FFFFFFFu, a->done_seen[cls] & 0x7FFFFFFFu) > 0))
      a->done_seen[cls] = dn, a->t_done[cls] = r5mb_now();
  }
  if (!ok) { /* torn three times: the R5 is writing it right now = a claim in flight */
    a->n_dec[cls][a->last_why = (R5S2_D_TORN)]++;
    *tag = ex;
    return R5S2_OWN_R5;
  }
  const int st = r5s2_ent_st(w0);
  const uint32_t ea = r5s2_ent_a20(w0);
  /* freshness: the entry is this lap's (its r5abs less than half a lap behind the R5's present; an entry of the last lap is ~20480
     behind) and the R5 was heard within 5 s (< one 10.24-s lap) */
  const uint32_t now_abs = a->ctl->r5_abs;
  const int32_t d = (int32_t)(now_abs - abs);
  const int fresh = ea == a20 && st != R5S2_E_NONE && d >= -8 && d < (int32_t)(R5S2_A20 / 2u) && (r5mb_now() - a->t_r5hb) < R5S2_R5_FRESH_TICKS;
  if (fresh && st == R5S2_E_CLAIM) {
    /* Wait for it (bounded): a WITHDRAWN means the R5 saw our steal and will never send this slot (WITHDRAWN is final,
      prod_r was not written) -> the A53 sends; without the wait both sides gave the slot up (the tie = a lost
      job). */
    const uint64_t tw = r5mb_now(), lim = 4ull * a->vis_ticks > R5S2_CLAIM_WAIT_MIN_TICKS ? 4ull * a->vis_ticks : R5S2_CLAIM_WAIT_MIN_TICKS;
    int st2 = st;
    for (;;) {
      R5S2_A53_HOOK_CLAIMWAIT(a, cls, a20);
      const uint32_t w2 = e->w0;
      if (r5s2_ent_a20(w2) != a20) { st2 = R5S2_E_CLAIM; break; } /* overwritten (a20 + 64): cannot know -> as a claim (R5) */
      st2 = r5s2_ent_st(w2);
      if (st2 != R5S2_E_CLAIM || r5mb_now() - tw >= lim) break;
    }
    if (st2 == R5S2_E_WITHDRAWN) {
      a->n_dec[cls][a->last_why = R5S2_D_CLAIMWD]++;
      r5s2_a53_audit_add(a, cls, a20);
      return R5S2_OWN_A53;
    }
    a->n_dec[cls][a->last_why = (st2 == R5S2_E_SENT ? R5S2_D_CLAIM : R5S2_D_CLAIMUNRES)]++;
    *tag = tg ? tg : ex;
    return R5S2_OWN_R5;
  }
  if (fresh && st == R5S2_E_SENT) {
    a->n_dec[cls][a->last_why = R5S2_D_SENT]++;
    *tag = tg ? tg : ex;
    return R5S2_OWN_R5;
  }
  if (fresh) {
    a->n_dec[cls][a->last_why = (st == R5S2_E_REFUSED ? R5S2_D_REFUSED : R5S2_D_WITHDRAWN)]++;
    r5s2_a53_audit_add(a, cls, a20);
    return R5S2_OWN_A53;
  }
  /* no entry of this slot: was the R5 already far past it (then the entry may have been overwritten: cannot know)? Only with a LIVE
     done mark (moved within 20 ms): an old mark after an idle gap says nothing about this slot */
  const uint32_t dn = h->done[cls];
  if ((dn & R5S2_V) && r5s2_cd(a20, dn & 0x7FFFFFFFu) < -48 && r5mb_now() - a->t_done[cls] < R5S2_DONE_LIVE_TICKS) {
    a->n_dec[cls][a->last_why = (R5S2_D_TOOOLD)]++;
    *tag = ex;
    return R5S2_OWN_R5;
  }
  a->n_dec[cls][a->last_why = (ea == a20 && st != R5S2_E_NONE ? R5S2_D_STALE : R5S2_D_NOENT)]++;
  r5s2_a53_audit_add(a, cls, a20);
  return R5S2_OWN_A53;
}

/* percentile of a histogram (bins of 1 tick; the last bin = overflow) */
static inline uint32_t r5s2_hist_pct(const uint32_t *hh, uint32_t nb, double p)
{
  uint64_t tot = 0, acc = 0;
  for (uint32_t i = 0; i < nb; i++) tot += hh[i];
  if (!tot) return 0;
  for (uint32_t i = 0; i < nb; i++) {
    acc += hh[i];
    if ((double)acc >= p * (double)tot) return i;
  }
  return nb - 1;
}
#endif
