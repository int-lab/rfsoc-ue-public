/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_tab.h: The register-table rows that the host owns: interface.
 */
/* F-PUSCH P8 / P10 host half: the board tables the HOST owns, as rows of ue_ulgrant's register table
 * (hls/ue_ulgrant_tab.h, fpt_pack = the layout reference), and the 1G daemon lines that carry them. Host rows: the 4
 * DCI contexts (field maps, pad masks, TDA / MCS tables, scrambling ids), CRNTI, MISC, TBSMAX, PREC, PCMAX, AP, LC,
 * SLOT (slot types + the frame offsets fph_frm_off derives from the same tables), MROM. Daemon rows (never in a host
 * line): MODE (the host's phr_cfg bit rides on the commit line), GAIN, TBSB, the deadlines, TA offsets, rings, symbol
 * ticks, the packing policy. The glue sends nothing unless U9STATE says fpusch_tab=1: FPTAB first=<row> hex=<8 hex
 * digits per little-endian word>   (<= FPH_TAB_RUN words, host rows only; daemon: refused unless ue_ulgrant is
 * disarmed; every word read back) FPTAB commit gen=<8 hex> crc=<8 hex> phr_cfg=<0|1>            daemon: compares crc
 * with the CRC-32 (IEEE, little-endian bytes, rows in order) of ITS read-back of every host row, writes MODE's phr
 * bit, answers "OK FPTAB gen=<8 hex>" */
#ifndef FPH_TAB_H
#define FPH_TAB_H
#include <stdint.h>
#include "ue_ulgrant_tab.h"
#include "fph_core.h"
#ifdef __cplusplus
extern "C" {
#endif
#define FPH_TAB_RUN 64 /* words per line (512 hex digits) */
/* t = the host rows (other rows 0), own[r] = 1 for a host row; returns the number of host rows */
int fph_tab_host(const fp_cfg_t *c, uint32_t t[FPT_WORDS], uint8_t own[FPT_WORDS]);
/* the next FPTAB line from row *row on (a run of consecutive host rows, <= FPH_TAB_RUN); 0 = no more rows, else the length */
int fph_tab_line(const uint32_t *t, const uint8_t *own, int *row, char *buf, int n);
uint32_t fph_tab_crc(const uint32_t *t, const uint8_t *own);
int fph_tab_commit(uint32_t gen, const fp_cfg_t *c, const uint32_t *t, const uint8_t *own, char *buf, int n);
/* the daemon writes it 0 at a load's first line and gen16 (fph_gen16) LAST at the commit. Never a host row. */
#define FPH_TAB_GEN_ROW 1023
/* the daemon's F-PUSCH set-up from a U9STATE reply: fpusch_en, fpusch_mode, fpusch_tab (FPTAB taken), fpusch_tab_reg
  (the board compares c0 [47:32] with its generation), fpusch_stg_hi / fpusch_stg_lo (ring bytes, the sizes of
  ue_ulstage's rings = the host mirror's). rings_ok = both present, FPH_RING_MIN..FPH_RING_MAX, multiples of 8.
  Returns 1 when F-PUSCH may go on (en 1, mode 2, rings_ok); missing keys = 0 / not ok */
typedef struct {
  int en, mode, tab, tab_reg, rings_ok;
  uint32_t stg_hi, stg_lo;
} fph_board_t;
int fph_board_parse(const char *rep, fph_board_t *b);
/* load the host rows of c and commit gen through the daemon (ctl = one control line -> its reply, 0 = answered).
  tab_reg: the commit's reply must name the generation word gen16 (" tab_gen=<4 hex>"). Returns 0 acknowledged, 1
  refused / wrong answer, 2 no answer (transport), 3 refused because ue_ulgrant is still armed (state [8]: the core
  clears it 64 slots after s_dis or at a FLUSH) - transient: retry (fph_tab_armed_next). *n_lines = lines sent; rep
  = the last reply. Not reentrant (static buffers). */
typedef int (*fph_ctl_fn)(void *ctx, const char *line, char *rep, int rep_n);
int fph_tab_load(fph_ctl_fn ctl, void *ctx, uint32_t gen, const fp_cfg_t *c, int tab_reg, int *n_lines, char *rep, int rep_n);
const char *fph_tab_last_line(void); /* the last line fph_tab_load sent (the failing one after a refusal) */
/* fph_tab_load sends only the lines that differ from the last ACKNOWLEDGED load of this process; a refused delta
  commit (the daemon's CRC of its read-back of every host row != ours) is followed at once by the full table (one
  retry).
  fph_tab_forget: the next load is a full one. Stats: lines skipped, full retries after a refused delta. */
void fph_tab_forget(void);
void fph_tab_delta_stats(uint32_t *skipped, uint32_t *full_retry);
/* the pre-load. Below rx2tx nobody can send a PUSCH before the fabric is armed, and on the A53 the first table load
  after Msg4 takes ~150 ms (15 lines + commit, each a round trip to the daemon on a busy CPU). Nearly all rows are
  the same at every attach to the same cell: fph_tab_preload sends them BEFORE the random access, without a commit;
  the load after Msg4 is then the delta load of before (the lines that differ: the C-RNTI line) + the commit.
  Safety does not depend on what is pre-loaded: nothing is armable until a commit, and the commit's CRC is the
  daemon's read-back of every host row; a wrong belief costs one refused commit + the full table.
  fph_tab_pre_enable(1): allow it, and read an "ERR ..." reply as an ANSWER (the live plugin returns -1 for every
  reply that is not "OK", so a refused delta commit looked like "no answer" = retry in 1 s instead of the full
  table at once). 0 (default) = every function as before, call for call.
  fph_tab_preload: t = host rows (others ignored); once per process, before the first acknowledged load. 0 = done (*n_lines sent), 1 refused, 2 no
  answer, 3 "is armed", 4 = not allowed / a table is already known: nothing sent. After 1-3 the next load is a full one. */
void fph_tab_pre_enable(int on);
int fph_tab_preload(fph_ctl_fn ctl, void *ctx, const uint32_t *t_in, int *n_lines, char *rep, int rep_n);
/* the "is armed" refusal is retried every 20 ms for at most 1 s per generation; then it is final (the glue: no arm
  for this configuration, counted + logged). Returns the next try's time (us) or -1 = give up. */
#define FPH_TAB_ARMED_RETRY_US 20000
#define FPH_TAB_ARMED_MAX_US 1000000
typedef struct {
  uint32_t gen, n;
  int64_t first_us;
} fph_tabwait_t;
int64_t fph_tab_armed_next(fph_tabwait_t *w, uint32_t gen, int64_t now_us);
#ifdef __cplusplus
}
#endif
#endif
