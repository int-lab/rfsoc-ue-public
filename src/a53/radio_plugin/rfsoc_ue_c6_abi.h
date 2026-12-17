/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_c6_abi.h: Constants and counters of rfsoc_ue_c6.h.
 */
/* rfsoc_ue_c6_abi.h - plugin 2.0 + C6: the enums and the counter block of the plugin's C6 module (rfsoc_ue_c6.h),
 * shared by the plugin, its unit tests, the OAI-free C6 controller (src/ue_c6.[ch]) and the chain simulation. The OAI
 * glue looks the ue_fab_tp_c6_* functions up with dlsym and uses only ints. */
#ifndef RFSOC_UE_C6_ABI_H
#define RFSOC_UE_C6_ABI_H
#include <stdint.h>

/* the answer to "do REs of slot n reach the host?": NO = the mask in force excludes it, YES = included under
  every mask that can be in force at T(n), MAYBE = a write is in transition or not yet confirmed: never waited for,
  used only if complete at call time */
enum { C6E_NO = 0, C6E_YES = 1, C6E_MAYBE = 2 };
#include "ue_c6_cls.h" /* the RE-read classes C6C_* */
/* why the plugin itself wrote all-ones */
enum { C6P_DEFAULTS = 1, /* fab_defaults_write (CONFIG / START / STOP): all-ones + SSB_ONLY 0 written by the plugin */
       C6P_SYNCLOST = 2, /* re_sync_state(0) -> RE stream off */
       C6P_REALIGN = 4,  /* a new ALIGN (session start / after a resync) */
       C6P_S2ENTRY = 8,  /* the test before the RE-only state found a mask other than all-ones in force (it would never be entered) */
       C6P_START = 16,   /* the device's START (ue_refork resets: all-ones, SSB_ONLY 0) */
       C6P_GRIDMASK = 32 }; /* with the ALIGN the plugin wrote the glue's published grid-start mask, not all-ones (latched together
            with C6P_REALIGN; never with the switch off) */
/* how a HOSTMASK write became "known in force" */
enum { C6F_NONE = 0, C6F_READBACK = 1, C6F_PATTERN = 2, C6F_BASE = 3 };

typedef struct {
  uint64_t writes, write_err, write_rej, resends, confirmed_rb, confirmed_pat, rb_mismatch, rb_lost, pruned;
  uint64_t zf_masked[C6C_N], zf_maybe[C6C_N], zf_gap[C6C_N], would_miss[C6C_N], reads[C6C_N];
  uint64_t zf_late;
  uint64_t frame_neg_miss, age_miss, age_miss_mask;  /* re_get(frame < 0) while on; entries older than 2 frames */
  uint64_t re_unexpected, re_gap_mask, mask_mismatch, seq_ok_jumps, seq_gapflag_skip, seq_maybe;
  uint64_t paced, paced_lastmodel, paced_noclk, paced_wait_max_us;
  int64_t ahead_max_us;      /* max (T(n) - board time) at a read's return, board us */
  int64_t ahead_at_sfn, ahead_at_slot;
  uint64_t plug_disarm[5];   /* by C6P_* bit index */
  uint64_t host_pkts, host_bytes; /* RE_DL packets / bytes that reached the host while the module was on */
  uint64_t ext_marks;        /* chain sim: marks seen through ue_fab_tp_c6_ext_mark */
} c6p_cnt_t;
#endif
