/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fack_host.h: Fabric HARQ-ACK (ue_fack), host side: interface.
 */
/* F-ACK, host side.
 *
 * In plain words: with F-ACK the HARQ-ACK bit of a PDSCH the board decodes is written by the board (ue_fack) just before
 * the PUCCH symbol goes out. The host still builds the PUCCH (which slot, which resource, how many bits, SR / CSI), but
 * leaves every "pending" ACK bit at 0 and tells the board which bit belongs to which PDSCH job (the UCI_JOB, UQ1 type
 * 0x1D). This file is the pure-C part of that host work, testable without OAI:
 *   - the codebook bookkeeping: which positions of a PUCCH occasion are pending (bound to a PDSCH job tag);
 *   - the UCI_JOB packer and its format rules (= ue_fack's refusal rules)
 *   - the F0 cyclic-shift LUT (TS 38.213 Tables 9.2.3-3/4, 9.2.5-1/2 = OAI's get_pucch0_mcs, checked by the unit test
 *     against the text of OAI's own function);
 *   - the deliver-once flags (TS 38.321 5.3.2.2: a TB goes to the MAC only at its first successful decoding);
 *   - the status-record parser and the host's consistency check
 *   - the STATS delta rule (a counter that reads lower = a reset, never a delta). Everything here is inert unless the
 * glue's F-ACK switch is on (UE_FAB bit 64, default off). */
#ifndef UE_FACK_HOST_H
#define UE_FACK_HOST_H
#include <stdint.h>
#include <pthread.h>

#define FKH_NB 8         /* bind words per UCI_JOB (ue_fack FK_NB) */
#define FKH_NOCC 80      /* codebook occasions kept: (frame & 3) * 20 + slot (4 frames = 40 ms) */
#define FKH_NPEND 16     /* pending positions per occasion (more = constant NACK, counted) */
#define FKH_UCI_MAXW (5 + FKH_NB)
#define FKH_UCI_TYPE 0x1D /* UQ1 job type (ue_jobdmx 1.1 lane l_uci) */
#define FKH_UCI_H0 0x46   /* h0 [7:0] */

/* bind word sources (b_i [57:56]) */
enum { FKH_SRC_NACK = 0, FKH_SRC_ACK = 1, FKH_SRC_BOUND = 2, FKH_SRC_INVALID = 3 };

/* one pending codebook position (filled by the MAC hook, consumed by P10) */
typedef struct {
  int idx;       /* codebook index i (o_ACK bit i): dai_cumul - 1 (one TB) or 2 (dai_cumul - 1) + cw (two TBs) */
  uint32_t tag;  /* PDSCH job handle (epoch [31:24] / sequence [23:0]) */
  int frame, slot, pid; /* the PDSCH's frame / slot / HARQ id (the board's TB record carries the same) */
} fkh_pend_t;

typedef struct {
  int used, frame, slot, closed; /* closed = get_downlink_ack finished the codebook (n_harq final) */
  int n_harq, two_tb, n;
  int overflow;                  /* more pending positions than FKH_NPEND: the rest became constant NACKs */
  fkh_pend_t p[FKH_NPEND];
} fkh_occ_t;

typedef struct {
  pthread_mutex_t mu;
  fkh_occ_t occ[FKH_NOCC];
  /* counters */
  uint64_t n_pend, n_drop_dup, n_overflow, n_taken, n_stale, n_untaken;
} fkh_cb_t;

void fkh_cb_init(fkh_cb_t *c);
void fkh_cb_clear(fkh_cb_t *c); /* every occasion dropped (resync), counters kept */
/* MAC (get_downlink_ack) side, PUCCH occasion frame.slot: begin clears the occasion; pend adds a position; drop
  removes a position again; end fixes n_harq */
void fkh_cb_begin(fkh_cb_t *c, int frame, int slot);
int fkh_cb_pend(fkh_cb_t *c, int frame, int slot, int idx, uint32_t tag, int pdsch_frame, int pdsch_slot, int pid);
void fkh_cb_drop(fkh_cb_t *c, int frame, int slot, int idx);
void fkh_cb_end(fkh_cb_t *c, int frame, int slot, int n_harq, int two_tb);
/* P10 side: copy the occasion out and release it; returns the number of pending positions (0 = none / not closed);
   *n_harq_out = the codebook size the positions refer to */
int fkh_cb_take(fkh_cb_t *c, int frame, int slot, fkh_pend_t *out, int cap, int *n_harq_out);

/* payload bit of a codebook index (OAI sends reverse_bits(o_ACK, n_harq)) */
static inline int fkh_pos(int n_harq, int idx) { return n_harq - 1 - idx; }

/* F0 m_CS for payload value i (= OAI's get_pucch0_mcs(n_harq, n_sr, i, sr_payload)) and the 4-entry LUT word */
int fkh_f0_mcs(int n_harq, int n_sr, int ack_payload, int sr_payload);
uint16_t fkh_f0_lut(int n_harq, int n_sr, int sr_payload);

/* one UCI_JOB */
typedef struct {
  uint32_t tag;
  int frame, slot, pid, pos, src;
} fkh_bind_t;
typedef struct {
  int frame, slot, s_b, seq;
  int32_t off;      /* rf ticks: sym_start(S_b) - N_TA_offset - TA (122.88 MHz ticks) */
  uint16_t lut;     /* F0 LUT, 0 for F1 / F2 */
  uint64_t w[3];    /* the 0x43 descriptor (u7c_pucch) with every bound bit 0 */
  int nb;
  fkh_bind_t b[FKH_NB];
} fkh_uci_t;
/* rf-tick air time of symbol l inside the slot */
static inline int32_t fkh_sym_start(int l) { return l <= 0 ? 0 : 4448 + 4384 * (l - 1); }
/* off from the slot's TX timing: n_ta_offset and ta in samples at fs_hz */
int32_t fkh_off(int s_b, int n_ta_offset, int ta, double fs_hz);
/* format check = ue_fack 0.4's FMT rules (+ off range, spslot); 0 = ok, else a reason code (> 0) */
enum { FKH_FMT_OK = 0, FKH_FMT_NB, FKH_FMT_SB, FKH_FMT_SRC, FKH_FMT_POS, FKH_FMT_POSDUP, FKH_FMT_PUCCH, FKH_FMT_OFF,
       FKH_FMT_BOUNDBIT, FKH_FMT_FIELD };
int fkh_uci_check(const fkh_uci_t *u, int spslot);
const char *fkh_fmt_name(int code);
/* pack: returns the number of words (5 + nb) or -reason */
int fkh_uci_pack(const fkh_uci_t *u, uint64_t *w, int cap, int spslot);

/* status record (ue_fack st, 2 x 64 bit), layout version 0.5 (see the .c: the 0.4 layout collides with UL_STAT) */
typedef struct {
  int frame, slot, seq, verdict, payload, mcs, nb;
  int code[FKH_NB];   /* per bind: 0 const NACK, 1 const ACK, 2 ACK decoded, 3 NACK decoded, 4 NACK default, 5 id mismatch */
  int margin;         /* min decode margin (ticks), 0xFFFFFF = none */
  int lateness;       /* bind lateness / 16 */
} fkh_st_t;
int fkh_st_is(uint64_t w0);                      /* is this UL_STAT-path record an F-ACK status record? */
int fkh_st_parse(uint64_t w0, uint64_t w1, fkh_st_t *o);
uint64_t fkh_st_w0(const fkh_st_t *s);           /* the inverse (tests, emulator) */
uint64_t fkh_st_w1(const fkh_st_t *s);

/* sent-UCI ring (seq -> what was bound), for the status record's consistency check */
#define FKH_SENT_N 256
typedef struct {
  int used, seq, frame, slot, nb;
  fkh_bind_t b[FKH_NB];
} fkh_sent_t;

/* deliver-once flags (per codeword, HARQ id; 33 = the broadcast context index 32 as the core's owner table) */
#define FKH_NPID 33
typedef struct {
  uint8_t delivered[2][FKH_NPID];
  uint64_t n_dedup;
} fkh_dlv_t;
static inline void fkh_dlv_newdata(fkh_dlv_t *d, int cw, int pid)
{
  if (cw >= 0 && cw < 2 && pid >= 0 && pid < FKH_NPID) d->delivered[cw][pid] = 0;
}
/* 1 = deliver this successful TB to the MAC (first success since the last new data), 0 = already delivered */
static inline int fkh_dlv_take(fkh_dlv_t *d, int cw, int pid)
{
  if (cw < 0 || cw > 1 || pid < 0 || pid >= FKH_NPID) return 1;
  if (d->delivered[cw][pid]) {
    d->n_dedup++;
    return 0;
  }
  d->delivered[cw][pid] = 1;
  return 1;
}

/* STATS counters: delta of a free-running 32-bit counter; a lower value = a stage reset: delta 0, new base */
typedef struct {
  uint32_t last;
  int have;
  uint64_t sum, resets;
} fkh_ctr_t;
uint32_t fkh_ctr_update(fkh_ctr_t *c, uint32_t v);
#define FKH_JD_UCNT_WORDS 6 /* STATS words 64..69: ue_jobdmx 1.1 jd_ucnt (fwd, off, dead, fmt, seg, wd) */
#define FKH_ST_WORDS_V11 70 /* : 64 + jd_ucnt */
#define FKH_FORK_WORDS 2    /* STATS words 70, 71: u9j_tbfork n_ev (forwarded), n_drop (FIFO full) */
#define FKH_ST_WORDS_MAX 72
#endif
