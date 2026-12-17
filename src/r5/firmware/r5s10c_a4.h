/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s10c_a4.h: R5: writes the consumer index of its receive ring itself (hand-over with the agent).
 */
/* The R5 writes ring R's consumer index ue_ringw.cons_r (0xA00D0058) itself. Before, the
  agent's main loop copied it. That loop also prints the agent's report lines into agent.log on the board's SD card; an SD write stall of 0.65 s
  and 1.7 s stopped the relay, ring R (256 frames = 71 ms) ran full and the fabric dropped 2 128 / 6 045 frames (the A53
  took over). Now the R5 frees each ring-R slot right after it consumed the frame; the agent's main
  loop is off that path.

  One writer at a time, by handshake (both sides in this file, the area at r5shm + R5S10C_A4_OFF):
  agent: req = R5S10C_A4_REQ | (ring generation & 0xFFFF) asks the R5 to write; 0 = the agent relays.
  live = r5mb_now() of the agent's KEEPER thread every 1 ms (seqlock live_seq) (no file I/O in that thread: the daemon-pid / hand-over fence,
  the ring-S validity word, this stamp). The keeper clears req (and the ring-S validity) on a fence.
  R5:     magic = R5S10C_A4_MAGIC at init (this image can write cons_r). For each consumed ring-R frame (r5s_core.c ring_one) it
  writes cons_r only while the GATE holds: req = REQ | gen, live fresh (< R5S10C_A4_LIVE_TICKS), no quiesce requested /
  done (the same rule as ring S's prod_r). ack = req while it is the writer, 0 when not (written after its last
  write); the main loop re-evaluates the gate every few microseconds (r5s10c_a4_step) so ack follows req / live / quiesce
  also while ring R is idle.
  agent:  relays r5_cons -> cons_r ONLY while ack != req (fallback: an image without this function, the gate closed, before the hand-over).
  Hand-over race (benign): the agent may read ack = 0, then the R5 takes over and writes c1, then the agent's relay store of an older
  r5_cons c0 <= c1 lands: cons_r goes back by the frames consumed in that window (the fabric sees LESS free room, never more: no
  overwrite) and the R5's next frame (~0.3 ms) writes the current value again.
  Safety bound: the R5 never writes beyond what it consumed (each consumed frame's descriptor carried a new seq, so c <= prod_r); a
  dead agent (process gone, no stamp) closes the gate after R5S10C_A4_LIVE_TICKS; the daemon's quiesce (before any bitstream load /
  ring clear) closes it at once. */
#ifndef R5S10C_A4_H
#define R5S10C_A4_H
#include <stdint.h>

#define R5S10C_A4_OFF 0x3F800u        /* in the r5s2 page's unused tail (R5S3 page 0x3F000 + 0x400 .. 0x40000), zeroed by the R5 at boot */
#define R5S10C_A4_MAGIC 0x31433441u   /* "A4C1" */
#define R5S10C_A4_REQ 0xA4000000u     /* | (ring generation & 0xFFFF) */
#define R5S10C_A4_LIVE_TICKS 25000000u /* 250 ms of the 100-MHz system counter: the keeper's stamp must be younger (ring R holds 71 ms;
                                          a keeper hiccup up to this bound costs nothing; a dead agent stops the R5's writes after it) */
#define R5S10C_RINGW_CONS_R 0xA00D0058u /* ue_ringw.cons_r */
#define R5S10C_RINGW_WIN 0xA00D0040u    /* the 32-B Device MPU window over it (0x40 n_log2_a, 0x48 n_log2_r, 0x50 cons_a, 0x58 cons_r):
                                           the build's PL scan refuses any store into it other than 0x58 */
#if defined(__aarch64__)
#define R5S10C_RMB() __asm__ volatile("dmb ish" ::: "memory")
#elif defined(__arm__)
#define R5S10C_RMB() __asm__ volatile("dmb" ::: "memory")
#else
#define R5S10C_RMB() __sync_synchronize()
#endif
enum { R5S10C_W_REQ = 1, R5S10C_W_LIVE = 2, R5S10C_W_QUIESCE = 4, R5S10C_W_RING = 8 }; /* gate-closed reasons (bits) */

typedef struct {
  /* line 0 (64 B): the agent's */
  volatile uint32_t req;
  volatile uint32_t live_lo, live_hi;
  volatile uint32_t live_seq;
  volatile uint32_t n_fence;          /* the keeper's fence events (information) */
  volatile uint32_t pad0[11];
  /* line 1 (64 B): the R5's */
  volatile uint32_t magic;
  volatile uint32_t ack;
  volatile uint32_t n_wr;             /* cons_r writes */
  volatile uint32_t last;             /* the value of the last write */
  volatile uint32_t n_closed;         /* frames consumed while the gate was closed (the agent relays those) */
  volatile uint32_t n_take, n_give;   /* gate open / close transitions */
  volatile uint32_t why;              /* the reasons of the current / last close (R5S10C_W_*) */
  volatile uint32_t n_wr_quiesced;    /* must stay 0: a write after a quiesce request (impossible by the gate; counted) */
  volatile uint32_t pad1[7];
} r5s10c_a4_t;
_Static_assert(sizeof(r5s10c_a4_t) == 128, "two 64-byte lines, one writer each");

static inline r5s10c_a4_t *r5s10c_a4(uint8_t *shm) { return (r5s10c_a4_t *)(shm + R5S10C_A4_OFF); }

/* ------------------------------------------------------------------ the R5 side */
typedef struct {
  r5s10c_a4_t *a;
  uint32_t on;                        /* the gate was open at the last evaluation */
  void (*wr)(uint32_t v);             /* the store to ue_ringw.cons_r */
} r5s10c_r5_t;

static inline void r5s10c_r5_init(r5s10c_r5_t *r, uint8_t *shm, void (*wr)(uint32_t))
{
  r->a = r5s10c_a4(shm), r->on = 0, r->wr = wr; /* the R5 zeroed the whole r5shm at its boot (the counters start at 0) */
  r->a->ack = 0;
  r->a->magic = R5S10C_A4_MAGIC;
}
/* the gate: quiet = no quiesce requested or done (r5s2_t: !quiesced && q_seen == h->q_req), ring = ring R is set up (ring_ok) */
static inline uint32_t r5s10c_gate(const r5s10c_r5_t *r, uint64_t now, int quiet, int ring)
{
  const r5s10c_a4_t *a = r->a;
  uint32_t why = 0;
  const uint32_t q = a->req;
  if ((q & 0xFF000000u) != R5S10C_A4_REQ) why |= R5S10C_W_REQ;
  const uint32_t s1 = a->live_seq;      /* the keeper's seqlock: odd = writing */
  R5S10C_RMB();
  const uint64_t t = (uint64_t)a->live_hi << 32 | a->live_lo;
  R5S10C_RMB();
  const int torn = (s1 & 1u) || a->live_seq != s1; /* only while the keeper writes = it is alive: no LIVE verdict from this read */
  if (!torn && (!t || (int64_t)(now - t) >= (int64_t)R5S10C_A4_LIVE_TICKS || (int64_t)(now - t) < -100000)) why |= R5S10C_W_LIVE;
  if (!quiet) why |= R5S10C_W_QUIESCE;
  if (!ring) why |= R5S10C_W_RING;
  return why;
}
static inline void r5s10c_set(r5s10c_r5_t *r, uint32_t why)
{
  r5s10c_a4_t *a = r->a;
  if (!why && !r->on) { r->on = 1, a->n_take++; }
  else if (why && r->on) { r->on = 0, a->n_give++; }
  if (why && a->why != why) a->why = why; /* the reasons of the current / last close */
  const uint32_t ack = why ? 0u : a->req;
  if (a->ack != ack) a->ack = ack;
}
/* ONE evaluation: the gate, the write when wr (after the R5 consumed ring-R frames up to c: r5s_core.c ring_one), ack. The main loop calls
   it with wr = 0 every few microseconds so that ack follows req / live / quiesce also while ring R is idle. */
static inline void r5s10c_r5_eval(r5s10c_r5_t *r, uint32_t c, int wr, uint64_t now, int quiet, int ring)
{
  const uint32_t why = r5s10c_gate(r, now, quiet, ring);
  if (wr) {
    if (!why) {
      r->wr(c);                       /* the store + DSB (the platform's) */
      r->a->n_wr++, r->a->last = c;
    } else
      r->a->n_closed++;
  }
  r5s10c_set(r, why);
}
static inline void r5s10c_r5_cons(r5s10c_r5_t *r, uint32_t c, uint64_t now, int quiet, int ring) { r5s10c_r5_eval(r, c, 1, now, quiet, ring); }
static inline void r5s10c_r5_step(r5s10c_r5_t *r, uint64_t now, int quiet, int ring) { r5s10c_r5_eval(r, 0, 0, now, quiet, ring); }

/* ------------------------------------------------------------------ the agent side */
static inline int r5s10c_r5_can(const r5s10c_a4_t *a) { return a->magic == R5S10C_A4_MAGIC; }
static inline uint32_t r5s10c_req_word(uint32_t gen) { return R5S10C_A4_REQ | (gen & 0xFFFFu); }
/* the R5 is the writer: the agent must not relay */
static inline int r5s10c_r5_owns(const r5s10c_a4_t *a) { const uint32_t q = a->req; return q && a->ack == q; }
/* the keeper's stamp (seqlock: seq odd while writing) */
static inline void r5s10c_live(r5s10c_a4_t *a, uint64_t t)
{
  const uint32_t s = a->live_seq;
  a->live_seq = s | 1u;
  R5S10C_RMB();
  a->live_lo = (uint32_t)t, a->live_hi = (uint32_t)(t >> 32);
  R5S10C_RMB();
  a->live_seq = (s | 1u) + 1u;
}
#endif
