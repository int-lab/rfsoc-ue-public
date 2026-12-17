/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_pdcch_cmp.h: PDCCH comparator of the shadow mode: interface.
 */
/* ue_pdcch_cmp.h -- the PDCCH shadow comparator.
 *
 * In plain words. For every DL / S slot whose PDCCH job was registered, the board's DCI group (DCI records + slot
 * record, parsed by the core's ue_fab_parse_dci) and OAI's own list (ue_fab_p12s, right before OAI's dl_indication) are put
 * side by side and the slot ends in exactly ONE class:
 *   eq          both lists identical (also both empty)
 *   diff        a DCI with the same key (RNTI, n_CCE, L, format) on both sides differs in another field
 *               (ss_type, coreset_type, cset_start, payloadSize, payload bits, or a pad bit above payloadSize != 0)
 *   oai_only a key only in OAI's list
 *   board_only  a key only in the board's list
 *   order       same DCIs, other order (the board must emit OAI's order: search space, occasion, candidate)
 *   no_rec      the job went out, no board group 2 slots after the slot (the core's aging rule)
 *   incomplete inputs not complete: OAI's CORESET symbols had a zero-filled RE symbol in this slot, or the slot
 *               record's flags != 0
 *   unsent      the job was refused / not sent
 *   no_oai the board group came, OAI's list never did (OAI's PDCCH did not run for the slot) Precedence when several
 * apply: unsent > no_rec > no_oai > incomplete > diff > oai_only > board_only > order > eq.
 *
 * Pairing is by IDENTITY: a slot is (epoch, sfn, slot) and its job tag; a board group belongs to the entry whose tag
 * equals the group's job id, never to "the oldest open entry". Classification happens under the mutex, only when both
 * sides are in (or the entry aged out), and a classified entry leaves the table in the same critical section. Nothing
 * here waits; nothing writes a file except pc_drain (the caller's non-RT thread).
 *
 * Two modes, two counter sets: SHADOW (OAI's list goes to the MAC, the board's is only compared; the
 * board group comes straight from the record thread) and AUDIT (ue_fab_p12a: the board's list went to the MAC,
 * the group is handed in by P12 after its take, OAI's own decode afterwards feeds the comparator only).
 *
 * 
 *
 * pc_judge also requires tab_full = reg_dup = oai_unreg = rec_stray = 0 and the identity
 * reg = (classed slots of both modes) + epoch_drop + reg_dup + open, so every registered slot is in exactly one
 * place. pc_get_counters fills `open` (entries still in the table) under the same lock. */
#ifndef UE_PDCCH_CMP_H
#define UE_PDCCH_CMP_H
#include <stdint.h>
#include <stdio.h>
#include "ue_fab.h" /* ue_fab_dci_slot_t (the parsed group), fapi_nr_dci_indication_t */

enum { PC_EQ = 0, PC_DIFF, PC_OAI_ONLY, PC_BOARD_ONLY, PC_ORDER, PC_NO_REC, PC_INCOMPLETE, PC_UNSENT, PC_NO_OAI, PC_NCLS };
enum { PC_MODE_SHADOW = 0, PC_MODE_AUDIT = 1, PC_NMODE };
/* why a job was not sent */
enum { PC_US_VERDICT = 0, PC_US_PREGRID, PC_US_HOSTLATE, PC_US_SEND, PC_NUS };
/* why a slot is incomplete */
enum { PC_INC_OAI_ZERO = 0, PC_INC_FLAGS, PC_NINC };
/* compared fields (diff mask bits) */
enum { PC_F_SSTYPE = 0, PC_F_CTYPE, PC_F_CSET, PC_F_PSIZE, PC_F_PAYLOAD, PC_F_PAD, PC_NF };
/* histograms (10 us bins, -20 .. +20 ms, exact min / max) */
enum { PC_H_REC_T = 0,   /* board group arrival - T(n) (only when the registration knew T(n)) */
       PC_H_REC_JOB,     /* board group arrival - job sent */
       PC_H_OAI_JOB,     /* OAI's list (ue_fab_p12s) - job sent */
       PC_H_REC_OAI,     /* board group arrival - OAI's list */
       PC_NH };

typedef struct {
  uint32_t reg, cls[PC_NMODE][PC_NCLS];
  uint32_t unsent[PC_NUS], inc[PC_NINC];
  uint32_t dci_eq, dci_diff, dci_oai_only, dci_board_only; /* per DCI (both modes) */
  uint32_t f[PC_NF];                                       /* per field: DCIs in which it differed */
  uint32_t rec_late;  /* a group after its slot was classed no_rec */
  uint32_t rec_dup;   /* a second group for a classed / filled slot */
  uint32_t rec_stray; /* a group whose (epoch, sfn, slot) is registered but whose job id is not the tag */
  uint32_t oai_dup, oai_unreg, epoch_drop, tab_full, log_drop, reg_dup;
  uint32_t rec_unsent; /* a group of a slot whose job the host counted as not sent (a partial send error) */
  uint32_t open;       /* entries still in the table (a level, filled by pc_get_counters; not a counter) */
} pc_cnt_t;

typedef struct pc pc_t;

pc_t *pc_new(int slots_per_frame);
void pc_free(pc_t *p);
/* register a slot BEFORE its job is sent (UE_thread, ue_fab_pre): the record can be back before a later registration.
 * mode PC_MODE_SHADOW / AUDIT; tag = the job's tag (epoch [31:24]); t_T_us = T(n) on the host's monotonic clock if
 * known (0 = unknown); now_us = the send time. Returns 0, -1 table full (counted tab_full). */
int pc_job(pc_t *p, int mode, int sfn, int slot, uint32_t tag, int64_t t_T_us, int64_t now_us);
/* the registered job was then NOT sent (cause PC_US_*): no group can come; the slot classes unsent */
void pc_unsent(pc_t *p, uint32_t tag, int cause);
/* a board group. via_take 0 = from the record thread (consumed only by a SHADOW entry), 1 = from P12 after its take
 * (consumed only by an AUDIT entry). Returns 1 = the comparator took it (also when it was late / a duplicate /
 * stray of a registered slot: counted and dropped), 0 = not the comparator's (an authority slot: the caller keeps it). */
int pc_board(pc_t *p, int via_take, const ue_fab_dci_slot_t *d, int64_t now_us);
/* OAI's own list of (epoch, sfn, slot) (ue_fab_p12s, UE_thread; never waits). incomplete = a CORESET symbol of this slot was
 * zero-filled by the RE hook (ue_re_fep c_zero). Returns 1 when a registered entry took it, 0 = none (counted oai_unreg
 * only if the caller says the slot should have had one: want_reg) */
int pc_oai(pc_t *p, int epoch, int sfn, int slot, const fapi_nr_dci_indication_t *l, int incomplete, int want_reg, int64_t now_us);
/* slot boundary (UE_thread, once per slot): entries older than 2 slots are classed (no_rec / no_oai / unsent).
 * Returns the number of SHADOW entries classed no_rec now (the dead-lane watchdog counts them). */
int pc_boundary(pc_t *p, int sfn, int slot, int64_t now_us);
/* those registered before (in flight across a FAB_RST PDCCH) are added to *n_old (may be NULL) */
int pc_boundary_ex(pc_t *p, int sfn, int slot, int64_t now_us, int64_t reg_after_us, int *n_old);
/* OAI resynchronised: every open entry is dropped (epoch_drop), the history is cleared */
void pc_resync(pc_t *p);
/* the completion thread: write the finished slots' lines ("SHP ..." per slot; non-eq slots also "SHPB" / "SHPO" lines
 * with both lists and the slot record's fields) to fp (NULL = drop them). all = 1: also eq slots. Returns lines. */
int pc_drain(pc_t *p, FILE *fp, int all);
void pc_get_counters(pc_t *p, pc_cnt_t *out);
int64_t pc_hist_q(pc_t *p, int which, double q); /* q-quantile (upper bin edge, us); -1 = no sample */
uint64_t pc_hist_n(pc_t *p, int which);
int64_t pc_hist_max(pc_t *p, int which);
/* every counter + the histograms' p50 / p99 / p99.9 / max as "key=value ..." (STATS / END line); returns length */
int pc_summary(pc_t *p, char *out, int n);
const char *pc_cls_name(int c);
const char *pc_f_name(int f);
/* the agreement rule: in mode m, diff = oai_only = board_only = order = no_rec = no_oai = 0, and incomplete, unsent
 * each <= max_frac (0.001) of the classed slots; and >= min_slots classed slots (a longer run uses 960 000 for 10
 * min; tests pass less).
 * reg = classed (both modes) + epoch_drop + reg_dup + open (needs the counters of ONE pc_get_counters call, from 0).
 * Returns 1 = PASS, 0 = FAIL with the reason in why. */
int pc_judge(const pc_cnt_t *c, int mode, uint64_t min_slots, double max_frac, char *why, int n);
#endif
