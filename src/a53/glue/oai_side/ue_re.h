/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_re.h: Resource elements from / to the fabric instead of OAI's software FFT / IFFT: interface.
 */
/* ue_re.h -- resource elements from / to the RFSoC board instead of the software FFT / IFFT. Everything is inactive
 * unless the environment has UE_RE=1 AND the radio plugin (librfsoc_ue.so 1.1) exports the RE API AND runs with
 * re_mode > 0. The functions are weak references, so libraries that are also linked into the simulators (PHY,
 * SCHED_NR_UE) still link without ue_re.c: always call through the ue_re_m() test. */
#ifndef UE_RE_H
#define UE_RE_H
#include <stdint.h>
#include <stdbool.h>
struct PHY_VARS_NR_UE_s;
struct NR_DL_FRAME_PARMS;
/* mode bits: 1 use the board's REs, 2 compare them with OAI's own FFT (shadow), 4 RE only (no software FFT),
   8 uplink through RE_UL, 16 RE path configured */
int ue_re_mode(void) __attribute__((weak));
void ue_re_set_frame(int frame) __attribute__((weak)); /* thread-local "frame being received" for P1 */
/* P1: returns 1 if rxdataF_sym[0 .. N_RE) was filled (no software FFT needed) */
int ue_re_fep(int mode, int slot, int symbol, int n_re, void *rxdataF_sym) __attribute__((weak));
/* P1, shadow: after OAI's own FFT; compares, and in "use" mode overwrites rxdataF_sym with the board's REs */
void ue_re_fep_post(int mode, int slot, int symbol, int n_re, void *rxdataF_sym) __attribute__((weak));
/* P2 (UE thread) */
void ue_re_sync(void *ue, int synced, int frame) __attribute__((weak));
void ue_re_slot(void *ue, int frame, int slot, int first_sym_samp, int slot_off) __attribute__((weak));
void ue_re_shift(int shift, int target_frame) __attribute__((weak));
/* returns 1 if the grid was parked (then the caller must not modulate) */
int ue_re_tx_park(int frame, int slot, const void *txdataF, int stride, const bool *used) __attribute__((weak));
/* announces a write of a parked slot */
int ue_re_tx_parked(int frame, int slot) __attribute__((weak));
void ue_re_tx_note(int64_t ts_rel, int n, int kind, int frame, int slot, int off) __attribute__((weak));
static inline int ue_re_m(void)
{
  return ue_re_mode ? ue_re_mode() : 0;
}
#endif
