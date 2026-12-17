/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s_core.h: R5: core loop, interface.
 */
/* Platform hooks give it the clock, the address mapping of ring R and the GIC quiesce. Never writes a PL register:
 * ring R is read from PS DDR only.
 *
 * Per frame of ring R (descriptor polling, no IRQ R):
 *   SLOT_TICK (0x1A)  -> (sfn, slot) of the next slot; the next slot strobe (GIC 123) gets that slot's number
 *   DCI_REC (0x15) -> accumulate the group (N x 16 words + the 8-word slot record, the glue's rule) ->
 *                        r5c_dci_from_record -> r5c_dci_dl (OAI's DCI 1_1 code) -> r5c_pdsch_chain (rectangles +
 *                        builder) -> 14 job words -> OBSERVE: counters + latency only; SHADOW: also one SHADOW
 *                        message to the A53 (r5s_shd_t) a ring gap (DROP_BEFORE, seq jump) -> counted, the group
 *                        accumulator reset, the HARQ mirror flushed */
#ifndef R5S_CORE_H
#define R5S_CORE_H
#include <stdint.h>
#include "r5s_page.h"
#include "r5c_cfgx.h"
#include "r5c_dci.h"
#include "r5c_rect.h"

typedef struct {
  uint64_t (*now)(void);                                   /* the system counter (100 MHz) */
  const volatile uint8_t *(*map)(uint32_t pa, uint32_t len, int ro_idx); /* ring R region -> pointer (NULL = refuse) */
  void (*quiesce)(void);                                   /* GIC ID 123 off (stop request) */
} r5s_plat_t;

#ifdef R5S_HOOKS
/* the r5s1 extension's hooks (PDCCH job + K1 next to the PDSCH chain). Called on the main loop (never from
  the ISR). */
typedef struct {
  void *ctx;
  void (*slot)(void *ctx, uint32_t abs, uint64_t t);   /* a strobe mapped to slot abs (T(abs) = t) */
  void (*tick)(void *ctx, uint32_t abs);               /* SLOT_TICK of slot abs read (~250 us before T(abs)) */
  void (*group_begin)(void *ctx, uint32_t abs);        /* a DCI group of slot abs, before its DCIs are decided */
  void (*dci)(void *ctx, uint32_t abs, int sfn, int sl, int rc, int refuse, const r5c_pdu_t *po); /* each decided DCI */
  void (*group_end)(void *ctx, uint32_t abs, int verdict, uint64_t t_seen); /* after the PDSCH part (-1: no OK DCI) */
  void (*gap)(void *ctx);                              /* a ring-R gap (frames lost) */
#ifdef R5S_S2
  /* the handle (tag) the PDSCH job of slot a20 is built with, and the decided job (got < 0: no OK DCI in the group; jo
    = NULL then) */
  uint32_t (*pd_handle)(void *ctx, uint32_t a20);
  void (*pd_job)(void *ctx, uint32_t a20, uint32_t abs, int got, int verdict, const r5c_job_out_t *jo, int ndi, int pid,
                 uint64_t T, int have_T);
#endif
} r5s_hooks_t;
#endif

#define R5S_SQ 16 /* strobe queue (ISR -> main loop) */
#define R5S_TT 64 /* slot table: strobe time per absolute slot */
#define R5S_ACC_W (10 * 16 + 8)

typedef struct {
  const r5s_plat_t *p;
  uint8_t *shm;
  r5c_ctl_t *ctl;
  r5s_page_t *pg;
  r5mb_rx_t ctl_rx;
  r5mb_tx_t shd_tx;
  r5c_cfg_rx_t cfg;
  uint32_t mode, mode_gen_seen, cfg_gen;
  /* ring R */
  const volatile uint8_t *rr_slots, *rr_desc;
  uint32_t rr_n, c, seq_prev;
  int have_seq, ring_ok, first; /* first: the first frame after RINGR (its seq jump = frames dropped before the attach) */
  r5s_ringr_cfg_t rcfg;
  /* strobe queue (ISR producer, main consumer) */
  volatile uint32_t sq_p, sq_c;
  volatile uint32_t sq_lo[R5S_SQ], sq_hi[R5S_SQ];
  /* slot map */
  int have_tick, tick_used, have_sabs, have_abs, have_prev_strobe;
  uint32_t tick_abs, sabs, abs_last;
  uint64_t tick_t, tick_tpl, prev_strobe_t;
  struct {
    uint32_t abs, valid;
    uint64_t t, tpl_tick;
  } T[R5S_TT];
  /* DCI group accumulator */
  uint32_t acc[R5S_ACC_W];
  int nacc, acc_over;
  uint64_t acc_tpl;
  /* bookkeeping */
  uint32_t vis_seq, hash, last_export_lo, polls;
  uint64_t last_export, last_a53_t;
  uint32_t last_a53_hb, a53_stale;
  r5s_stats_t st;
#ifdef R5S_HOOKS
  const r5s_hooks_t *hk;
#endif
} r5s_t;

/* format the carve-out (r5c layout + the page, magic last) and attach the rings */
void r5s_init(r5s_t *s, const r5s_plat_t *p, void *shm, uint32_t sc_freq, int sim);
void r5s_strobe_isr(r5s_t *s, uint64_t t);
/* one main-loop step: CTL messages, mode / stop requests, strobes, up to max_frames ring-R frames, stamps, export.
   Returns the frames handled. */
int r5s_poll(r5s_t *s, int max_frames);
/* the light step between full ones (strobes + ring R only: one descriptor read when idle) */
int r5s_poll_ring(r5s_t *s, int max_frames);
void r5s_export(r5s_t *s);
/* the counters' names (R5S_K_NAMES) */
extern const char *const r5s_k_names[R5S_K_N];
#endif
