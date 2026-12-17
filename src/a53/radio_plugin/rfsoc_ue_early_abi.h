/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_early_abi.h: Constants and counters of rfsoc_ue_early.h.
 */
/* The OAI glue does not include it: it looks the ue_fab_tp_e_* functions up with dlsym and uses only ints. */
#ifndef RFSOC_UE_EARLY_ABI_H
#define RFSOC_UE_EARLY_ABI_H
#include <stdint.h>

/* the class of a slot's read (ue_fab_tp_e_slot) */
enum { EW_CLS_NONE = -1, EW_CLS_S2 = 0, EW_CLS_EARLY = 1, EW_CLS_CATCHUP = 2,
       EW_CLS_PACED = 3 /* a non-mask slot read on the clock, no RE wait (rfsoc_ue_c6.h) */ };
/* why a slot is not early, or why the early read gave up -> RE-only read; EW_WHY_HOSTLATE with an early class = a catch-up read */
enum { EW_WHY_OFF = 0, EW_WHY_SSB, EW_WHY_PRS, EW_WHY_CLK, EW_WHY_LOCK, EW_WHY_SLIP0, EW_WHY_HOSTLATE, EW_WHY_LOST,
       EW_WHY_MISMATCH, EW_WHY_WALL, EW_WHY_NCELL, EW_WHY_NOS2, EW_WHY_NOHINT, EW_NWHY };
/* EARLY watchdog events */
enum { EW_EV_LOST = 0, EW_EV_MISMATCH, EW_EV_CLOCK, EW_NEV };
/* waits (counters and the wall-backstop kind) */
enum { EW_K_TICK = 0, EW_K_S2, EW_K_CS, EW_K_DLACT, EW_NK };
/* histograms (board us, 10-us bins, -20 .. +20 ms) */
enum { EW_H_READ_T = 0, /* early read return - T(n) */
       EW_H_READ_S2,    /* RE-only read return - T(n) */
       EW_H_TICK_ARR,   /* tick arrival - (T - TL) */
       EW_H_CS_WAIT,    /* CORESET wait (board us) */
       EW_H_DLACT_WAIT, /* DL-actor wait (board us) */
       EW_H_ITER_END,   /* iteration end - T(n) (glue: ue_fab_tp_e_hist) */
       EW_H_JOB_SEND,   /* PDCCH job send - T(n) (glue) */
       EW_H_READ_HL,    /* catch-up read return - T(n) */
       EW_H_DCI_DRX,    /* DCI group (record packet) arrival - its board stamp (delta_rx) */
       EW_H_SWPDCCH,    /* OAI's own pdcch_processing time */
       EW_H_DLQ,        /* DL actor start - the slot's UE_thread hand-over (dlact_queue_delay; glue) */
       EW_H_RAR_HOLD,   /* RA-RNTI TB delivered / NACKed - T(RAR slot) (rar_hold; glue) */
       EW_H_TA_LAG,     /* TA command applied N slots after its target (ta_apply_lag; glue; unit = slots), EARLY off */
       EW_H_TA_LAG_E,   /* the same while EARLY is on (compared with the EARLY-off blocks) */
       EW_NH };

typedef struct {
  uint64_t tick_rx, tick_late, tick_dup, tick_old, tick_bad, tick_relock, tick_clear, lock_lost_fit, lock_lost_align, tl_writes;
  uint64_t early_slots, s2_slots, why[EW_NWHY];
  uint64_t tick_lost, tick_host_late, tick_mismatch, tick_mismatch_slip, tick_wall_tmo, clock_stall;
  uint64_t s2_reads, s2_timeout, s2_wall_tmo, cs_waits, cs_timeout, cs_wall_tmo, dlact_waits, dlact_timeout, dlact_wall_tmo;
  uint64_t ev[EW_NEV], auto_off, re_marks, slot_mismatch_early, sym0_checked, slips;
  uint64_t re_checked_early, re_incomplete_early; /* RE completeness of early slots, checked 6 slots later (passive) */
  uint64_t align_nob1, lock_lost_gap, lock_lost_clk, wall_tmo_clkok, lock_wait_long, auto_off_ev[EW_NEV];
  int64_t s2_wait_max_us, wait_max_us; /* longest wait in host us: RE-only read / any early-slot wait */
} ew_cnt_t;
#endif
