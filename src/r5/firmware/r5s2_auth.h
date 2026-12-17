/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s2_auth.h: R5: sending of downlink jobs, interface.
 */
#ifndef R5S2_AUTH_H
#define R5S2_AUTH_H
#include <stdint.h>
#include "ue_r5mb.h"
#include "r5c_msg.h"
#include "r5s2_page.h"

typedef struct {
  uint64_t (*now)(void);
  uint32_t (*rd)(uint32_t pa);                     /* ue_ringr register read (only R5S2_RINGR_CONS_R) */
  void (*wr)(uint32_t pa, uint32_t v);             /* ue_ringr register write (only R5S2_RINGR_PROD_R) */
  uint8_t *(*map_rs)(uint32_t pa, uint32_t log2);  /* ring S buffer -> pointer (MPU RW Normal-NC; NULL = refused) */
  uint32_t (*irq_save)(void);                      /* mask the strobe IRQ (claim re-check -> prod_r write) */
  void (*irq_restore)(uint32_t s);
  uint32_t (*cyc)(void);                           /* cycle counter (x86 0) */
  void (*test_hook)(int where, int cls, uint32_t a20);
  uint32_t (*now_lo)(void);                        /* ONE read of the counter's low word (NULL: (uint32_t)now()) */
} r5s2_plat_t;

typedef struct {
  uint32_t version, auth_state, auth_gen_ack, abs_now;
  uint32_t k[R5S2_K_N];
  r5mb_lat_t lat[R5S2_NLAT];
  r5mb_lat_t vis_g2r;                              /* glue stamp (g_hb, g_t) -> the R5 sees it: the A53 -> R5 visibility bound */
} r5s2_stats_t;
_Static_assert(sizeof(r5s2_stats_t) + 8 <= R5S2_STAT_BYTES, "S2 stats fit");

typedef struct {
  const r5s2_plat_t *p;
  uint8_t *shm;
  r5s2_hdr_t *h;
  r5c_ctl_t *ctl;
  r5s2_ent_t *tab[R5S2_NC];
  /* ring S */
  uint8_t *rs_slots, *rs_desc;
  uint32_t rs_n, rs_p, rs_seq, rs_ok;
  uint8_t hdr42[42];
  uint32_t uq1_seq[R5S2_NC];
  /* permits */
  uint32_t armed, gen_seen, q_seen, quiesced, epoch, parts, from;
  uint32_t last_ghb, have_ghb, glue_stale;
  uint64_t t_ghb;
  uint32_t last[R5S2_NC], have_last[R5S2_NC];      /* newest claimed / decided slot per class (a20, for the A53's marks) */
  uint32_t last_abs[R5S2_NC];                      /* the same in the R5's unwrapped numbering (the order rule) */
  uint32_t from_abs, from_pending;                 /* the window's start, unwrapped (fixed at the first decision after an arm) */
  uint32_t vis_ticks;
  uint32_t ulmask;                                 /* R5S2_V | UL-only slots (a20 % 20) from the glue, 0 = none known */
  uint32_t rs_gen;                                 /* the ring-S configuration's daemon generation (the agent's validity word) */
  uint32_t last_ping;
  uint64_t pr_ta_prev, pr_last_emit;               /* the last PONG store */
  uint32_t pr_have_prev, pr_emit_seq, pr_skip, pr_win, pr_l1, pr_l2;
  r5s2_stats_t st;
} r5s2_t;

#define R5S2_GLUE_STALE_TICKS 2000000u /* 20 ms without a glue heartbeat -> no new claims (the window is the glue's) */
#ifndef R5S2_VIS_TICKS_DEF
#if defined(R5MB_R5)
#define R5S2_VIS_TICKS_DEF 300u        /* 3 us, r5c_own.h's V; the glue may raise it (line 2 pad2[0], ticks) */
#else
#define R5S2_VIS_TICKS_DEF 0u
#endif
#endif
#define R5S2_D_JOB_TICKS 130000u       /* the fabric's PDSCH deadline D_job = T(n) + 1.3 ms */
#define R5S2_PD_SEND_TICKS 120000u     /* the R5 sends a PDSCH job only up to T(n) + 1.2 ms (0.1 ms for the ring + fabric transit) */

void r5s2_init(r5s2_t *x, const r5s2_plat_t *p, uint8_t *shm, uint32_t boot_id);
/* CTL2 message R5S2_T_RINGS (from the r5s1 extension's drain): 0 = ring S ready */
int r5s2_rings(r5s2_t *x, const r5s2_rings_cfg_t *c);
/* every main-loop pass: heartbeat, quiesce handshake, window ack, glue staleness, visibility stamp */
void r5s2_step(r5s2_t *x);
/* the store-to-visible probe's R5 side, called INSTEAD of the idle loop's busy wait (budget = that wait, ticks).
  Returns 0 (nothing done: the caller waits as before) unless the agent's probe window is on; then it reads the
  agent's PING for the budget and stores a PONG at most every R5S2_PROBE_EMIT_TICKS. Never in a job path; its
  overrun past the budget is counted. */
int r5s2_probe_idle(r5s2_t *x, uint32_t budget);
/* the decision of one job: send it (returns 1) or record why not (0). T = T(n) of the job's slot (PDSCH) / of the issuing strobe
   (PDCCH: the job is for n + 1); have_T 0 = unknown. words = the job's bytes (little-endian), nbytes 112 (PDSCH) / 4 * nw. */
int r5s2_job(r5s2_t *x, int cls, uint32_t a20, uint32_t r5abs, const void *words, uint32_t nbytes, uint64_t T, int have_T,
             int verdict, uint32_t ndi, uint32_t pid);
/* a slot the R5 decides not to send (no OK DCI, no template, empty, scope): REFUSED entry (the A53 sends its own) */
void r5s2_refuse(r5s2_t *x, int cls, uint32_t a20, uint32_t r5abs, int reason);
/* the tag the R5 builds slot a20's job of class cls with (0 when no epoch is known yet = not armed) */
uint32_t r5s2_tag_for(const r5s2_t *x, uint32_t a20, int cls);
/* the R5 may send class cls now at all (armed, part on, ring S ok, no quiesce) */
int r5s2_active(const r5s2_t *x, int cls);
void r5s2_export(r5s2_t *x);
extern const char *const r5s2_k_names[R5S2_K_N];
#endif
