/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s10_a53.h: Hand-over of uplink job sending between the A53 and the R5, A53 side (optional, off in the
 *   released configuration).
 */
/* One caller-held lock (the UL-2 shadow's g_ul2s_mx) around every call.
 *
 * In plain words, the states of the 0x16 writer (one writer at a time, never two):
 *   OFF the A53 sends every UL job. With UE_FAB_UL2A=1 and an authority-capable R5 image, after the arm delay
 *   WAIT   the A53 picks from_u = the first TX slot whose P10 has not run yet, publishes it and "want" (the R5 leaves its shadow at a clean
 *          point) and from then on posts ONE box record per UL slot >= from_u instead of sending the job. Once its own last 0x16 has gone
 *          on air (the TX slot passed: the fabric consumed it), it hands the writer token to the R5 (r5s7_a53_token_to_r5); when the R5
 *          acks it -> ARMED. (Records of slots before the ack: the R5 refuses them without the token = DTX, counted: the arm's cost.)
 *   ARMED  the R5 is the only 0x16 writer. A HARQ flush (OAI's flush_harq_buffers: TA expiry, RA) -> REVOKE: the fence FIRST, then the
 *          HARQ epoch (r5s7_a53_revoke_begin). The R5's heartbeat older than 20 slots / its core stopped -> FENCE (stall / death).
 *          The R5 never switching to authority within 400 slots -> FENCE (refusal: the A53 falls back).
 *   FENCED nobody sends 0x16 (DTX) until the stop proof (the R5 acked the fence, or its core is stopped) -> the take-back
 *          (r5u2_a53_takeback: every staged entry neither sent nor CLAIMED - claimed counts as sent - is reclaimed; counted, not re-fed:
 *          the named loss, RLC recovers) -> TAKEN.
 *   TAKEN  nobody sends until the R5's last UL job has gone on air (its TX slot passed) -> HOLD.
 *   HOLD the A53 sends every UL job again (as OFF); its TBs get owner words (r5u2_a53_own) so that a later
 *          retransmission of a pid whose newest TB the R5 sent is never served from OAI's stale buffer. Re-arm
 *          (r5s7_a53_revoke_end + a new WAIT) once OAI may send PUSCH again (RA done) after a revoke, after a refusal
 *          never, after a stall when the R5's heartbeat moves again (and its core runs). */
/*   -   the token hand-over counts the A53's P10s in flight: every owner() = A53 is one, a10_a53_done ends it (sent or not); the token
 *       is requested only with none in flight AND cur_u > from_u (every slot before from_u has aired); an A53 0x16 sent in WAIT once
 *       the token is asked for counts as a53_ul_armed too (A10_HAVE_INFLIGHT);
 *   -   an R5-owned slot is never sent by the A53: A10_P_KEEP (a KEEP record; OAI's own way, no 0x16 from anybody); WAIT / ARMED with
 *       enable gone (UL out of the authority mask, F-PUSCH / the K1/K2 split / UL_COVER) -> fence (A10_W_MODE; re-armed when enable is back);
 *   -   the area going away (the stage's detach): a10_detach_ok fences first and holds the detach until the take-back is done (or a
 *       bound passed); left while not OFF / HOLD -> 'gone': every slot DTX until the R5's core is stopped (a10_owner_unmapped);
 *   -   a PRACH in an R5-owned slot = an RA after the arm (SR failure: OAI does not flush) -> the revoke (a10_prach; counted 'ra');
 *   -   records pending and the R5's rd not moving for A10_STALL_SLOTS while ARMED -> fence as a stall (counted 'rdstalls');
 *   -   the age of the state (slots) for the STATS line: the stage aborts on FENCED > 20 s;
 *   -   a flush in FENCED / TAKEN / HOLD after a non-revoke fence turns it into a revoke (the re-arm then waits for OAI's next grant);
 *   -   the glue's late guard (us) goes into the control block at the arm: the R5's lead = the A53's guard (r5s10_actl_t.lead_us). */
/* The gate dropping in WAIT / ARMED fences (why SCOPE, counted 'scopeoffs'); the re-arm after ANY fence also needs
 * the gate stable again. 'gate_wait' = slots an arm waited for the gate only. A caller that never calls a10_gate has
 * no gate. */
#ifndef R5S10_A53_H
#define R5S10_A53_H
#define A10_HAVE_INFLIGHT 1
#define A10_HAVE_GATE 1
#include <stdint.h>
#include <string.h>
#include "r5u2.h"
#include "r5s10_auth.h"
#include "r5s7_a53_auth.h"

#ifndef A10_STALL_SLOTS
#define A10_STALL_SLOTS 20 /* the R5's heartbeat older than 10 ms = stalled (4 slots would be too few: the R5's UL-2 step pauses for agent probe
                              windows / long DL work on the board; a stall costs DTX until the fence anyway) */
#endif
enum { A10_OFF = 0, A10_WAIT, A10_ARMED, A10_FENCED, A10_TAKEN, A10_HOLD };
enum { A10_P_A53 = 0, A10_P_R5 = 1, A10_P_DTX = 2, A10_P_KEEP = 3 }; /* who sends a slot: the A53, the R5 (record posted), nobody */
enum { A10_W_REVOKE = 1, A10_W_STALL, A10_W_DEAD, A10_W_REFUSE, A10_W_MODE, A10_W_DETACH, A10_W_SCOPE }; /* MODE: enable gone, DETACH: the area going away, SCOPE: the gate */
enum { A10_K_ARMS, A10_K_ACKED, A10_K_POSTED, A10_K_KEEP, A10_K_BOXFULL, A10_K_DTX_FENCED, A10_K_DTX_TAKEN, A10_K_DTX_BUF, A10_K_A53_UL,
       A10_K_A53_UL_ARMED, A10_K_REVOKES, A10_K_STALLS, A10_K_DEATHS, A10_K_REFUSALS, A10_K_TAKEBACKS, A10_K_RECLAIMED, A10_K_REARMS,
       A10_K_OWN, A10_K_PARSE, A10_K_DTX_STRAGGLER,
       A10_K_RA, A10_K_RDSTALLS, A10_K_MODEOFFS, A10_K_DETACHES, A10_K_DTX_GONE, A10_K_KEEP_R5, A10_K_INFLIGHT_MAX, A10_K_TOKEN_WAIT,
       A10_K_SCOPEOFFS, A10_K_GATE_WAIT,
       A10_K_N };
#define A10_K_NAMES "arms", "acked", "posted", "keep", "boxfull", "dtx_fenced", "dtx_taken", "dtx_buf", "a53_ul", "a53_ul_armed", "revokes", \
                    "stalls", "deaths", "refusals", "takebacks", "reclaimed", "rearms", "own", "parse", "dtx_straggler", \
                    "ra", "rdstalls", "modeoffs", "detaches", "dtx_gone", "keep_r5", "inflight_max", "token_wait", "scopeoffs", "gate_wait"

typedef struct {
  int capable;                 /* the R5's status block says: an authority image */
  int state, why;
  r5s10_box_t *box;
  r5s10_actl_t *actl;
  const r5s10_rst_t *rst;
  r5u2_a53st_t *st;
  r5u2_a53_t *A;
  const r5u2_r5_t *O;
  r5s7_a53auth_t au;
  uint32_t seq, gen, from_u;
  uint32_t max_tx_u; int have_tx;    /* the newest TX slot P10 ran for */
  uint32_t a_last_u; int a_have_last; /* the newest TX slot the A53 sent a 0x16 for */
  uint32_t r5_last_u;                /* the R5's newest job slot at the take-back */
  uint32_t hb, hb_u; int hb_have;    /* the R5's heartbeat and the slot it last moved */
  uint32_t t_state_u;                /* the slot the state was entered */
  int ever_armed, ra_ok;
  uint32_t arm_at_u;                 /* the first slot an arm may start (the glue's delay) */
  uint32_t k[A10_K_N];
  int a_inflight;                    /* P10s that got owner() = A53 and have not called a10_a53_done yet */
  int gone;                          /* the area left while not OFF / HOLD: every slot DTX until the R5's core is stopped */
  uint32_t detach_u; int detach_on;  /* the slot the detach was first asked for */
  uint32_t rd_seen, rd_u; int rd_have; /* the R5's box rd and the slot it last moved */
  uint32_t lead_us;                  /* the glue's late guard (us), written into the control block at the arm */
  uint32_t last_cur_u;               /* the newest slot a10_slot saw (the state's age for STATS) */
  /* the arm gate (a10_gate) */
  int gate_on, gate_ok;              /* the caller gates (0 = never called: no gate); the gate now */
  uint32_t gate_u, gate_stable;      /* the slot the gate last became ok; slots it must stay ok before an arm */
} r5s10_a53_t;

/* the caller's gate, every slot BEFORE a10_slot (ok = connected + unchanged C-RNTI + no RA + the R5's downlink window armed) */
static inline void a10_gate(r5s10_a53_t *u, int ok, uint32_t cur_u, uint32_t stable_slots)
{
  if (!u->gate_on)
    u->gate_on = 1, u->gate_ok = 0;
  if (ok && !u->gate_ok)
    u->gate_u = cur_u;
  u->gate_ok = ok != 0, u->gate_stable = stable_slots;
}
static inline int a10_gate_ready(const r5s10_a53_t *u, uint32_t cur_u)
{
  return !u->gate_on || (u->gate_ok && (int32_t)(cur_u - u->gate_u) >= (int32_t)u->gate_stable);
}
static inline int a10_gate_lost(const r5s10_a53_t *u)
{
  return u->gate_on && !u->gate_ok;
}

static inline void a10_attach(r5s10_a53_t *u, uint8_t *area, r5u2_a53st_t *st, r5u2_a53_t *A, const r5u2_r5_t *O, uint32_t arm_at_u)
{
  memset(u, 0, sizeof *u);
  u->box = (r5s10_box_t *)(area + (R5S10_BOX_OFF - R5S10_AREA_OFF));
  u->actl = (r5s10_actl_t *)(area + (R5S10_ACTL_OFF - R5S10_AREA_OFF));
  u->rst = (const r5s10_rst_t *)(area + (R5S10_RST_OFF - R5S10_AREA_OFF));
  u->st = st, u->A = A, u->O = O;
  r5s7_a53auth_init(&u->au);
  u->capable = u->rst->magic == R5S10_MAGIC_RST && u->rst->cap == 1u;
  u->actl->want = 0, u->actl->from_u = 0, u->actl->box_from = 0;
  u->seq = u->box->wr; /* a fresh attach continues the box numbering (the R5's rd is the box's) */
  R5U2_DSB();
  u->actl->magic = R5S10_MAGIC_ACTL;
  u->arm_at_u = arm_at_u;
  u->state = A10_OFF;
}
static inline uint32_t a10_age(const r5s10_a53_t *u) { return u->last_cur_u - u->t_state_u; }
static inline void a10_to(r5s10_a53_t *u, int s, uint32_t cur_u) { u->state = s, u->t_state_u = cur_u; }
static inline void a10_fence(r5s10_a53_t *u, int why, uint32_t cur_u)
{
  r5s7_a53_fence(&u->au, u->st, u->A);
  R5U2_ST32(u->actl->want, 0u); /* the R5 returns to the shadow at its next clean point (after the stop proof / restart) */
  u->why = why;
  u->k[why == A10_W_STALL ? A10_K_STALLS : why == A10_W_DEAD ? A10_K_DEATHS : why == A10_W_MODE ? A10_K_MODEOFFS
       : why == A10_W_DETACH ? A10_K_DETACHES : why == A10_W_SCOPE ? A10_K_SCOPEOFFS : A10_K_REFUSALS]++;
  a10_to(u, A10_FENCED, cur_u);
}

/* OAI's flush_harq_buffers (TA expiry / MAC reset / RA): armed -> the fence FIRST, then the HARQ epoch; never armed
  -> nothing */
static inline void a10_revoke(r5s10_a53_t *u, uint32_t cur_u)
{
  u->ra_ok = 0;
  if (u->state != A10_WAIT && u->state != A10_ARMED) {
    /* a death / refusal / detach stays final */
    if ((u->state == A10_FENCED || u->state == A10_TAKEN || u->state == A10_HOLD) &&
        (u->why == A10_W_STALL || u->why == A10_W_MODE || u->why == A10_W_SCOPE)) /* SCOPE */
      u->why = A10_W_REVOKE;
    return;
  }
  r5s7_a53_revoke_begin(&u->au, u->st, u->A);
  R5U2_ST32(u->actl->want, 0u);
  u->why = A10_W_REVOKE;
  u->k[A10_K_REVOKES]++;
  a10_to(u, A10_FENCED, cur_u);
}
static inline void a10_ra_ok(r5s10_a53_t *u) { u->ra_ok = 1; }

/* once per slot (cur_u = the RX slot being processed, U numbering); rproc_running = the R5's core runs (remoteproc); enable = UE_FAB_UL2A
   and the board makes UL (the authority mask) */
static inline void a10_slot(r5s10_a53_t *u, uint32_t cur_u, int rproc_running, int enable)
{
  u->last_cur_u = cur_u;
  const uint32_t hb = u->rst->hb;
  if (!u->hb_have || hb != u->hb)
    u->hb = hb, u->hb_u = cur_u, u->hb_have = 1;
  const int stalled = (int32_t)(cur_u - u->hb_u) > A10_STALL_SLOTS;
  {
    const uint32_t rd = R5U2_LD32(u->rst->rd);
    if (!u->rd_have || rd != u->rd_seen || u->seq == rd)
      u->rd_seen = rd, u->rd_u = cur_u, u->rd_have = 1;
  }
  const int rd_stalled = u->state == A10_ARMED && (int32_t)(cur_u - u->rd_u) > A10_STALL_SLOTS;
  switch (u->state) {
  case A10_OFF:
    if (u->detach_on)
      break;
    if (!enable || !u->capable || !u->have_tx || (int32_t)(cur_u - u->arm_at_u) < 0 || !rproc_running || stalled)
      break;
    if (!a10_gate_ready(u, cur_u)) { /* connected + the R5's downlink window armed, stable for the gate's time */
      u->k[A10_K_GATE_WAIT]++;
      break;
    }
    u->gen++;
    u->from_u = u->max_tx_u + 1u;
    R5U2_ST32(u->actl->lead_us, u->lead_us);
    R5U2_ST32(u->actl->from_u, u->from_u);
    R5U2_ST32(u->actl->box_from, u->seq);
    R5U2_DSB();
    R5U2_ST32(u->actl->want, u->gen << 1 | 1u);
    R5U2_DSB();
    u->k[A10_K_ARMS]++;
    a10_to(u, A10_WAIT, cur_u);
    break;
  case A10_WAIT:
    if (!rproc_running) { a10_fence(u, A10_W_DEAD, cur_u); break; }
    if (stalled) { a10_fence(u, A10_W_STALL, cur_u); break; }
    if (!enable) { a10_fence(u, A10_W_MODE, cur_u); break; }
    if (a10_gate_lost(u)) { a10_fence(u, A10_W_SCOPE, cur_u); break; } /* the scope changed (RA / C-RNTI / RRC / DL window) */
    if (u->a_inflight == 0 && (int32_t)(cur_u - u->from_u) > 0)
      (void)r5s7_a53_token_to_r5(&u->au, u->st, u->A, 1u, 0u);
    else if (!(R5U2_LD32(u->A->ulw_req) & 1u))
      u->k[A10_K_TOKEN_WAIT]++;
    if ((R5U2_LD32(u->A->ulw_req) & 1u) && R5U2_LD32(u->O->ulw_ack) == R5U2_LD32(u->A->ulw_req) && u->rst->mode == 1u) {
      u->ever_armed = 1;
      u->k[A10_K_ACKED]++;
      u->rd_u = cur_u;
      a10_to(u, A10_ARMED, cur_u);
    } else if ((int32_t)(cur_u - u->t_state_u) > 400) /* the R5 refuses (no switch / no ack in 200 ms): the A53 falls back */
      a10_fence(u, A10_W_REFUSE, cur_u);
    break;
  case A10_ARMED:
    if (!rproc_running) a10_fence(u, A10_W_DEAD, cur_u);
    else if (stalled) a10_fence(u, A10_W_STALL, cur_u);
    else if (rd_stalled) { u->k[A10_K_RDSTALLS]++; a10_fence(u, A10_W_STALL, cur_u); }
    else if (!enable) a10_fence(u, A10_W_MODE, cur_u);
    else if (a10_gate_lost(u)) a10_fence(u, A10_W_SCOPE, cur_u);
    break;
  case A10_FENCED: {
    uint32_t out[64][2];
    const int n = r5s7_a53_revoke_poll(&u->au, u->st, u->A, u->O, !rproc_running, out, 64);
    if (n >= 0) {
      u->k[A10_K_TAKEBACKS]++, u->k[A10_K_RECLAIMED] += (uint32_t)n; /* reclaimed = counted, not re-fed */
      u->r5_last_u = u->rst->last_tx_u;
      a10_to(u, A10_TAKEN, cur_u);
    }
    break; }
  case A10_TAKEN:
    if ((int32_t)(cur_u - u->r5_last_u) > 1 && (!rproc_running || !u->rst->open || u->why == A10_W_DEAD || u->why == A10_W_STALL ||
                                                   (int32_t)(cur_u - u->r5_last_u) > 8))
      a10_to(u, A10_HOLD, cur_u);
    break;
  case A10_HOLD: {
    int again = 0;
    if (u->detach_on)
      break;
    if (u->why == A10_W_REVOKE) again = u->ra_ok;
    else if (u->why == A10_W_STALL || u->why == A10_W_DEAD) again = rproc_running && !stalled && (int32_t)(cur_u - u->t_state_u) > 2000;
    else if (u->why == A10_W_MODE) again = rproc_running && !stalled && (int32_t)(cur_u - u->t_state_u) > 2000; /* enable back */
    else if (u->why == A10_W_SCOPE) again = rproc_running && !stalled; /* the gate stable again (below) */
    if (again && enable && (int32_t)(cur_u - u->t_state_u) > 20 && a10_gate_ready(u, cur_u)) { /* every re-arm gated */
      r5s7_a53_revoke_end(&u->au, u->st, u->A); /* the same generation, armed: the R5 soft-restarts (every pid untrusted) */
      u->k[A10_K_REARMS]++;
      a10_to(u, A10_OFF, cur_u);
    }
    break; }
  }
}

/* P10, before the job would be sent: who sends TX slot tx_u (A10_P_*). */
static inline int a10_owner0(r5s10_a53_t *u, uint32_t tx_u)
{
  if (!u->have_tx || (int32_t)(tx_u - u->max_tx_u) > 0)
    u->max_tx_u = tx_u, u->have_tx = 1;
  if (u->gone) { /* a10_owner_unmapped */
    u->k[A10_K_DTX_GONE]++;
    return A10_P_DTX;
  }
  switch (u->state) {
  case A10_WAIT:
  case A10_ARMED:
    if ((int32_t)(tx_u - u->from_u) >= 0)
      return A10_P_R5;
    /* a slot before from_u whose P10 runs late (another OAI UL actor): the A53's - unless the token is already asked for / at the R5
       (then a 0x16 of the A53 could meet the R5's frames on the fabric: nobody sends it, DTX, counted) */
    if (u->state == A10_ARMED || (R5U2_LD32(u->A->ulw_req) & 1u)) {
      u->k[A10_K_DTX_STRAGGLER]++;
      return A10_P_DTX;
    }
    return A10_P_A53;
  case A10_FENCED:
    u->k[A10_K_DTX_FENCED]++;
    return A10_P_DTX;
  case A10_TAKEN:
    u->k[A10_K_DTX_TAKEN]++;
    return A10_P_DTX;
  default:
    return A10_P_A53;
  }
}
/* P10: who sends TX slot tx_u. */
static inline int a10_owner(r5s10_a53_t *u, uint32_t tx_u)
{
  const int o = a10_owner0(u, tx_u);
  if (o == A10_P_A53) {
    u->a_inflight++;
    if ((uint32_t)u->a_inflight > u->k[A10_K_INFLIGHT_MAX])
      u->k[A10_K_INFLIGHT_MAX] = (uint32_t)u->a_inflight;
  }
  return o;
}
/* Every owner() = A53 must end here exactly once. pid >= 0 with new data: its owner word */
static inline void a10_a53_done(r5s10_a53_t *u, uint32_t tx_u, int pid, int newdata, int sent)
{
  if (u->a_inflight > 0)
    u->a_inflight--;
  if (!sent)
    return;
  u->k[A10_K_A53_UL]++;
  if (u->state == A10_ARMED || (u->state == A10_WAIT && (R5U2_LD32(u->A->ulw_req) & 1u)))
    u->k[A10_K_A53_UL_ARMED]++; /* never: the single-writer counter (the agent / judge / stage require 0); WAIT with the token asked for too */
  if (!u->a_have_last || (int32_t)(tx_u - u->a_last_u) > 0)
    u->a_last_u = tx_u;
  u->a_have_last = 1;
  if (u->ever_armed && pid >= 0 && pid < R5U2_NPID && newdata) {
    r5u2_a53_own(u->A, pid, u->st->c.harq_epoch, tx_u);
    u->k[A10_K_OWN]++;
  }
}
static inline void a10_a53_sent(r5s10_a53_t *u, uint32_t tx_u, int pid, int newdata) { a10_a53_done(u, tx_u, pid, newdata, 1); }

/* the slot itself is then fenced (DTX: OAI's RA retries; Msg3 never meets an R5 without the TC-RNTI grant). 1 =
  revoked */
static inline int a10_prach(r5s10_a53_t *u, uint32_t tx_u, uint32_t cur_u)
{
  if ((u->state != A10_WAIT && u->state != A10_ARMED) || (int32_t)(tx_u - u->from_u) < 0)
    return 0;
  u->k[A10_K_RA]++;
  a10_revoke(u, cur_u);
  return 1;
}

/* 1 = unmap now. WAIT / ARMED: the fence first (the R5 stops at its next check point and acks; nothing of the A53
  goes until the take-back), and the unmap waits; FENCED / TAKEN: wait (UE_thread's a10_slot runs the take-back and
  the R5's last air time); OFF / HOLD: yes. Bounded: after max_wait slots the unmap goes anyway and the caller
  marks the area 'gone' (a10_detached) */
static inline int a10_detach_ok(r5s10_a53_t *u, uint32_t cur_u, uint32_t max_wait)
{
  if (!u->detach_on)
    u->detach_on = 1, u->detach_u = cur_u;
  if (u->state == A10_WAIT || u->state == A10_ARMED)
    a10_fence(u, A10_W_DETACH, cur_u);
  if (u->state == A10_OFF || u->state == A10_HOLD)
    return 1;
  return (int32_t)(cur_u - u->detach_u) > (int32_t)max_wait;
}
/* the re-arm never comes from here (why DETACH is final) */
static inline void a10_detached(r5s10_a53_t *u)
{
  if (u->state != A10_OFF && u->state != A10_HOLD)
    u->gone = 1;
  if (u->state == A10_HOLD || u->state == A10_OFF)
    u->why = A10_W_DETACH;
}
static inline int a10_owner_unmapped(r5s10_a53_t *u)
{
  if (u->gone) {
    u->k[A10_K_DTX_GONE]++;
    return A10_P_DTX;
  }
  u->a_inflight++;
  return A10_P_A53;
}
static inline void a10_gone_poll(r5s10_a53_t *u, int rproc_running)
{
  if (u->gone && !rproc_running)
    u->gone = 0;
}
static inline int a10_buf_ok(r5s10_a53_t *u, int pid, uint32_t tx_u)
{
  if (!u->ever_armed || pid < 0 || pid >= R5U2_NPID)
    return 1;
  const uint32_t wr = R5U2_LD32(u->O->r5_tb[pid]), wk = R5U2_LD32(u->A->r5_tb_keep[pid]);
  if (!R5U2_OWN_V(wr) && !R5U2_OWN_V(wk))
    return 1; /* the R5 never sent a TB of this pid */
  if (r5u2_a53_buf_valid(u->A, u->O, pid, u->st->c.harq_epoch, tx_u))
    return 1;
  u->k[A10_K_DTX_BUF]++;
  return 0;
}

/* the record of slot tx_u from OAI's compiled job (u7c_slot's words + TLAST): the header payload, every descriptor that is not the
   PUSCH (CW + MAP) with its position (the PUSCH pair = one position), the job check word. wd / ld: word i's value / TLAST at strides
   sw / sl bytes. 0 ok, -1 = not a job this parser knows (counted; the caller DTXes the slot: never a guessed record) */
static inline int a10_rec_from_job(r5s10_rec_t *r, const void *wd, size_t sw, const void *ld, size_t sl, int n, uint32_t tx_u, int frame, int slot,
                                   uint32_t tag, uint64_t ts, int pid, uint32_t tbs, int newdata, int fk)
{
#define W(i) (*(const uint64_t *)(const void *)((const uint8_t *)wd + (size_t)(i) * sw))
#define L(i) (*(const uint8_t *)((const uint8_t *)ld + (size_t)(i) * sl))
  memset(r, 0, sizeof *r);
  r->tx_u = tx_u, r->tag = tag, r->ts_lo = (uint32_t)ts, r->ts_hi = (uint32_t)(ts >> 32);
  r->frame = (uint16_t)frame, r->slot = (uint16_t)slot, r->pid = (uint8_t)(pid & 0xFF), r->job_nw = (uint32_t)n;
  if (fk) r->flags |= R5S10_F_FK;
  if (n < 3 || (W(0) & 0xFFFF) != (uint64_t)(R5S10_T_HDR | 2u << 8))
    return -1;
  uint32_t h = r5s10_chk_init();
  for (int i = 0; i < n; i++)
    h = r5s10_chk_word(h, W(i), L(i));
  r->job_chk = h;
  r->hdr[0] = W(1), r->hdr[1] = W(2);
  if (W(1) >> 31 & 1u)
    r->flags |= R5S10_F_PRACH;
  int i = 3, pos = 0;
  while (i < n) {
    const uint32_t t = (uint32_t)(W(i) & 0xFF), len = (uint32_t)(W(i) >> 8 & 0xFFFFFF);
    if ((uint32_t)i + 1u + len > (uint32_t)n)
      return -1;
    if (t == R5S10_T_CW) {
      r->flags |= R5S10_F_PUSCH | (newdata ? R5S10_F_NEWDATA : 0u);
      r->pusch_pos = (uint8_t)pos++;
      r->tbs = tbs;
      if (len < 2u || (len - 2u) != (tbs + 7u) / 8u)
        return -1;
    } else if (t == R5S10_T_MAP) {
      if (!(r->flags & R5S10_F_PUSCH) || len != 4u)
        return -1;
    } else if (t == R5S10_T_PUCCH || t == R5S10_T_SRS || t == R5S10_T_PRACH) {
      if (r->n >= R5S10_DMAX || len > R5S10_DW)
        return -1;
      r->type[r->n] = (uint8_t)t, r->len[r->n] = (uint8_t)len, r->pos[r->n] = (uint8_t)(t == R5S10_T_PRACH ? 0 : pos++);
      for (uint32_t k = 0; k < len; k++)
        r->w[r->n][k] = W(i + 1 + (int)k);
      r->n++;
    } else
      return -1;
    i += 1 + (int)len;
  }
#undef W
#undef L
  return 0;
}
/* post the slot's record (A10_P_R5 slots): 0 posted, -1 box full (the R5 stalls: counted; the slot is DTX - the stall detector fences) */
static inline int a10_post(r5s10_a53_t *u, r5s10_rec_t *r, uint32_t t_us)
{
  r->t_us = t_us;
  if (r5s10_post(u->box, &u->seq, R5U2_LD32(u->rst->rd), r)) {
    u->k[A10_K_BOXFULL]++;
    return -1;
  }
  u->k[(r->flags & R5S10_F_KEEP) ? A10_K_KEEP : A10_K_POSTED]++;
  return 0;
}
#endif
