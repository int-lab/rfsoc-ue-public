/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_ulcrc.h: Per-symbol uplink CRC comparator of the shadow mode: interface.
 */
/* ue_ulcrc - uplink comparison: the host side of the per-symbol UL CRC records of ue_ulsrc 1.5 / ue_prtx 1.2.
 *   - the CRC: CRC-32/IEEE (reflected 0xEDB88320, init / xorout 0xFFFFFFFF = zlib.crc32) over a symbol's RE_UL
 *     payload in packet order: the upper segment (REs n_re/2 .. n_re-1 of OAI's grid row) then the lower (0 ..
 *     n_re/2-1), 4 bytes per RE little-endian (int16 I then int16 Q, as OAI's c16_t in memory) = exactly what plugin
 *     sends (rfsoc_ue_re_tx.h re_emit_symbol) and what the fabric composes; a ZERO symbol: n_re 0, crc 0
 *   - PRACH: the frequency-domain bins of OAI's generate_nr_prach (nr_prach.c:303-320) = ue_prach's from X_u / the
 *     phasor table, then their CRC
 *   - the record (UL_STAT path, marker verdict 7): w0 [15:0] n_re, [25:16] 0x3FF, [30:26] slot (0x1F: PRACH), [33:31] 7,
 *     [37:34] symbol (14: PRACH), [38] zero, [39] kind (0 grid, 1 PRACH), [40] transmitted, [41] held; w1 [31:0] CRC,
 *     [63:32] the play stamp's low 32 bits
 *   - the comparator: host entries (from the plugin, per RE_UL symbol it builds; per PRACH from the glue) and board records,
 *     paired by identity (kind 0: slot + symbol, stamps within half a frame; kind 1: stamp within one slot), classes
 *     equal / differ / board-missing / OAI-missing (an entry with no partner once the newest stamp is AGE samples ahead),
 *     plus the stamp difference (record - host) per pair (UL-TA-PREV: at most one slot per TA command)
 * Plain C, no OAI headers; thread-safe (one mutex: the plugin's sender thread and the record thread both call it). */
#ifndef UE_ULCRC_H
#define UE_ULCRC_H
#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

uint32_t ue_ulcrc_update(uint32_t c, const void *p, size_t n);                 /* raw register (no init / xorout) */
uint32_t ue_ulcrc_buf(const void *p, size_t n);                                /* = zlib.crc32(p) */
uint32_t ue_ulcrc_symbol(const int16_t *row, int n_re);                        /* grid row (OAI layout) -> record CRC */
uint32_t ue_ulcrc_words(const uint32_t *w, int n);                             /* n LE words in order */
/* -1 = refused */
int ue_ulcrc_prach_bins(const uint32_t *xu_row, const uint32_t *ru, int amp, int shift, int k0, int dftlen, int gain, uint32_t *bins);

typedef struct {
  int n_re, slot, sym, zero, kind, tx, held;
  uint32_t crc, stamp;
} ue_ulcrc_rec_t;
int ue_ulcrc_parse(uint64_t w0, uint64_t w1, ue_ulcrc_rec_t *r);               /* 0 = a CRC record, -1 = not one */

#define UE_ULCRC_N 512
typedef struct {
  int used, kind, slot, sym, frame, n_re, zero;
  uint32_t crc, stamp;
  int64_t t_us;
} ue_ulcrc_ent_t;
typedef struct {
  pthread_mutex_t m;
  ue_ulcrc_ent_t host[UE_ULCRC_N], board[UE_ULCRC_N];
  uint32_t newest;                 /* newest stamp seen (either side) */
  int have_newest;
  uint32_t age;                    /* samples (default 2 frames at the rate given to init) */
  /* counters (STATS) */
  uint64_t n_host, n_board, equal, differ, board_missing, oai_missing, stamp_diff, pr_equal, pr_differ, overflow, not_tx;
  int64_t sd_min, sd_max;          /* stamp difference record - host of the pairs (samples, signed) */
  void (*on_diff)(void *ctx, const ue_ulcrc_ent_t *h, const ue_ulcrc_ent_t *b, int cls);   /* optional: DIFF log */
  void *ctx;
  /* (optional, may be NULL): the board's UL_STAT verdict of a slot (frame 0..1023, slot): -1 = no status record (yet),
    0 sent, 1 late, 2 early, 3 format, 4 duplicate (ue_ul_job 1.1); and the clock slip OAI applied at the start of
    frame (samples, OAI's iq_shift; 0 = none / unknown) */
  int (*slot_verdict)(void *ctx, int frame, int slot);
  int (*slip_at)(void *ctx, int frame);
  int rx2tx;                       /* OAI's ue-capability-rx2tx (TX slots 0..rx2tx-1 of a frame keep the old timing in OAI) */
  /* stamp_slip = equal content, stamp
    difference = the slip of the frame in a TX slot < rx2tx (board: the slip from slot 0; OAI: from slot rx2tx); stamp_slip_sign
    = the same with the opposite sign (counted apart: the sign rule would be wrong); stamp_other = every other stamp mismatch */
  uint64_t board_late, stamp_slip, stamp_slip_sign, stamp_other;
  uint64_t board_nodata;
} ue_ulcrc_cmp_t;
enum { UE_ULCRC_EQUAL = 0, UE_ULCRC_DIFFER = 1, UE_ULCRC_BOARD_MISSING = 2, UE_ULCRC_OAI_MISSING = 3,
       UE_ULCRC_STAMP = 4 /* equal content, stamps differ (on_diff only, not a counted class) */,
       UE_ULCRC_BOARD_LATE = 5 , UE_ULCRC_STAMP_SLIP = 6 /* on_diff only (logged like STAMP) */,
       UE_ULCRC_SLIPW = 7 /* on_diff only: symbol 0 of every pair in a slip window (TX slot < rx2tx of a frame with a slip) */,
       UE_ULCRC_BOARD_NODATA = 8  };
void ue_ulcrc_init(ue_ulcrc_cmp_t *c, int samples_per_slot);
void ue_ulcrc_host(ue_ulcrc_cmp_t *c, int kind, int frame, int slot, int sym, uint32_t stamp, int n_re, uint32_t crc, int zero, int64_t t_us);
void ue_ulcrc_board(ue_ulcrc_cmp_t *c, const ue_ulcrc_rec_t *r, int64_t t_us);
void ue_ulcrc_flush(ue_ulcrc_cmp_t *c);   /* end of session: every entry left is missing on the other side */
int ue_ulcrc_summary(ue_ulcrc_cmp_t *c, char *out, int n);
#endif
