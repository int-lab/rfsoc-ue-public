/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_core.h: F-PUSCH host core: interface.
 */
/* F-PUSCH P8: the HOST core of F-PUSCH. Plain C, no OAI, no I/O, no allocation, no locks. One instance per UE (fph_t,
 * ~0.4 MB: keep it static).
 *
 * What it holds: 1 the switch (UE_FAB bit 128 FPUSCH, only with bit 64 FACK in force), default off; 2 the arm /
 *   disarm hand-over by TARGET slot with the board's acknowledgement; 3 the SR / BSR view: the staged-unsent bytes
 *   per LCID; 4 the mirror: the reference model's ue_ulstage state (fp_stage_rx) fed with the host's own UL_STAGE
 *   words, so mirror and board agree by construction; released by the ULG_REC maps (fp_release); credit = what the
 *   mirror would accept; 5 the staging plan (deficit, chunk rule, control PDUs to Q_hi); 6 ULG_REC handling
 *   (fragments, seq gaps, kinds 0-4, BSR / PHR "sent" actions as outputs for the glue); 7 pairing with OAI's own
 *   PUSCH PDU and the mirror-shadow packer (fp_pack on the mirror) -> fp_cons_tb. */
#ifndef FPH_CORE_H
#define FPH_CORE_H
#include <stdint.h>
#include "ue_ulgrant.h"
#include "fp_host.h"
#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------------------------------ 1 switch */
#define FPH_BIT_FACK 64u
#define FPH_BIT_FPUSCH 128u
/* 1 = F-PUSCH asked for AND allowed: bit 128 and bit 64 in UE_FAB, F-ACK in force (UL_SRC 1 acknowledged,
 * ue_fack.en), and the board's ue_ulgrant mode 2 (authority) or 3. Mode 1 (shadow from an empty staging) has no host
 * path: refused. Anything else = 0 (OAI's path everywhere). *why gets the reason of a refusal (static string). */
#define FPH_MODE_AUTH 2
#define FPH_MODE_SHADOW 3
int fph_switch(unsigned ue_fab_bits, int fack_in_force, int mode, const char **why);

/* ------------------------------------------------------------------------------------------------ slots */
#define FPH_NSLOT 20480u /* 1024 frames x 20 slots (mu 1) */
static inline uint16_t fph_abs(int frame, int slot)
{
  return (uint16_t)((((unsigned)frame & 1023u) * 20u + (unsigned)slot) % FPH_NSLOT);
}
/* signed slot distance b - a in [-10240, 10239] */
static inline int32_t fph_sd(uint16_t a, uint16_t b)
{
  int32_t d = (int32_t)(((uint32_t)b + FPH_NSLOT - a) % FPH_NSLOT);
  return d >= (int32_t)(FPH_NSLOT / 2) ? d - (int32_t)FPH_NSLOT : d;
}

/* ------------------------------------------------------------------------------------------------ 2 arm hand-over */
/* Until then the host keeps out of every slot the board may own: [s_arm, s_dis) after a withdraw, all slots >= s_arm
 * while an epoch change is pending (FPA_FLUSH). Keeping out = no host PUSCH (DTX at worst), no host main job. */
enum { FPA_OFF = 0, FPA_REQ = 1, FPA_ARMED = 2, FPA_WDRAW = 3, FPA_FLUSH = 4 };
/* fph_arm_tick results */
#define FPA_DO_C0 1     /* *c holds a c0 to send */
#define FPA_DO_EPOCH 2  /* start a new epoch (no disarm acknowledgement in time, or a finished disarm: flush the stranded staging) */
typedef struct {
  uint8_t st;          /* FPA_* */
  uint8_t dis_ok;      /* the board acknowledged the disarm (kind 4, arm 0, s_dis) */
  uint8_t dis_v;       /* a disarm is in force: target slots >= s_dis are the host's again */
  uint16_t s_arm, s_dis;
  uint8_t arm_lead;    /* 20 slots */
  uint8_t rx2tx;       /* OAI's build-ahead B (slots) */
  uint32_t n_req, n_ack, n_late, n_stale, n_dis, n_dis_ack, n_flush_tmo;
  uint16_t flush_age;
  /* Before the acknowledgement the host builds every grant itself; a grant decided at TX slot now can target now +
    k2max. So an acknowledgement is taken only while now + k2max + 2 < s_arm (else the board may serve a slot the
    host already built: withdraw), and the withdraw deadline is the later of the two */
  uint8_t k2max;        /* the largest k2 of every TDA the board serves (fph_init: from cfg) */
  uint16_t now_last;    /* the last tick's now (the record thread's acknowledgement check) */
  uint32_t n_ack_late;  /* acknowledgements that came too late to arm (-> withdraw) */
  uint8_t flush_tmo;
  uint16_t gen16;
  uint32_t n_gen_ref;   /* arms the board refused with FR_GEN */
  uint32_t n_gen_drop;  /* live arms the board dropped (FR_GEN, NDI 0: its table word changed) */
  uint8_t dis_done_v;   /* a disarm completed at dis_done; ue_ulgrant keeps state [8] (arm_v) until 64 slots after s_dis (its own completion
       rule, the arm tick) unless a FLUSH (FR_OFF) came first */
  uint16_t dis_done;
} fph_arm_t;
void fph_arm_init(fph_arm_t *a, int rx2tx);
/* ask for arming at now (the slot the host is processing): fills the c0 fields of *c (ctl bit 0) and returns 1 when a c0 must
 * go out (state OFF, or a finished disarm); s_arm = now + arm_lead, never inside a disarm still in force */
int fph_arm_req(fph_arm_t *a, uint16_t now, uint16_t crnti, fph_ctl_t *c);
/* disarm from s_dis = now + arm_lead (target slots < s_dis stay the board's); returns 1 when a c0 must go out */
int fph_disarm_req(fph_arm_t *a, uint16_t now, uint16_t crnti, fph_ctl_t *c);
/* the board's ULG_REC kind 4 (arm = 1 / 0, the slot it carries) */
void fph_arm_ack(fph_arm_t *a, int arm, uint16_t s);
/* REQ for that s_arm -> OFF (the host built every slot itself until the acknowledgement anyway); WDRAW -> stays here
 * (keeping out of [s_arm, s_dis)); the driver's new epoch then turns it into FLUSH (keeping out until that epoch's
 * FR_OFF). Returns 1 when it refused this host's current arm request */
int fph_arm_gen_ref(fph_arm_t *a, uint16_t s);
/* the reason ue_ulgrant (>= 0.2) gives a refused arm (kind 4, NDI 1) whose c0 [47:32] is 0 or != its table generation
 * (FPT_GEN, word 1023), and a live arm it dropped because word 1023 changed under it (kind 4, NDI 0). ue_fpusch.h's
 * FR_GEN */
#define FPH_FR_GEN FR_GEN
typedef char fph_fr_gen_is_30[(FR_GEN == 30) ? 1 : -1];
/* ARMED / WDRAW -> OFF (the board serves nothing any more; the host builds every slot); REQ / FLUSH stay (their own
 * record follows). Returns 1 when it ended an arm the host held (the driver then re-commits as after a refusal) */
int fph_arm_gen_drop(fph_arm_t *a);
/* slots after s_dis until ue_ulgrant's state [8] is clear for sure after a completed disarm: its tick clears arm_v
  once now is > 64 slots past s_dis; + 2 margin; + rx2tx because the host's now is the TX slot (ahead of the
  board's) */
#define FPH_DIS_DONE_SLOTS(a) (64 + 4 + (int32_t)(a)->rx2tx) /* the board clears at s_dis + 65 */
/* the 16-bit table generation the board holds for the host's 32-bit gen (the daemon's commit: gen & 0xFFFF, 0 -> 1; 0 = none) */
static inline uint16_t fph_gen16(uint32_t gen)
{
  return (uint16_t)gen ? (uint16_t)gen : 1;
}
/* once per processed slot: an arm request whose acknowledgement has not come by s_arm - rx2tx - 2 is withdrawn (disarm for
 * that s_arm, returned 1 with *c filled); a finished disarm (now past s_dis) returns to OFF */
int fph_arm_tick(fph_arm_t *a, uint16_t now, uint16_t crnti, fph_ctl_t *c);
/* the host keeps out of target slot t (the board owns it or may own it). This is BOTH the MAC hook's fab_served rule AND the
 * host's main-job suppression rule (one function: they can never disagree) */
int fph_served(const fph_arm_t *a, uint16_t t);
/* the board owns t for sure (acknowledged armed): only then is OAI's PDU a pairing record */
int fph_owned(const fph_arm_t *a, uint16_t t);

/* arm preconditions: all must hold before a c0 arm goes out; 0 + a reason otherwise */
typedef struct {
  int connected;        /* RA done: MAC connected, C-RNTI known */
  int tables_acked;     /* the daemon acknowledged the field maps / TDA / MCS / antenna-port / LC / pcmax tables */
  int fack_in_force;    /* UL_SRC 1 acknowledged, ue_fack.en 1 */
  int mode;             /* u9.fpusch_mode (2 = authority) */
  int srs_configured, uci_on_pusch, delta_mcs, cbg, ptrs, sri, tp_enabled;
  int pusch_last_sym;   /* the last symbol of every PUSCH TDA (max over contexts / TDAs) */
  int rx2tx;
  int pwr_other;
  int pucch_first_sym;  /* the first symbol of every dedicated PUCCH resource (min) */
  int selftest_ok;      /* the arm-time self-test (OAI's extraction on a shadow of the live MAC vs the board's field maps, fph_selftest)
       passed for THIS arm, on the tables the daemon acknowledged, and their derivation had no
       probe failure */
} fph_armcfg_t;
int fph_arm_check(const fp_cfg_t *cfg, const fph_armcfg_t *a, char *why, int why_len);

/* c3 (TA timer) for the board: the board's tat_end must stay within 5.12 s of now, so a timer that runs longer than
 * FPH_TAT_REACH slots from now (or is infinite) goes as "infinite"; the host re-sends c3 at every TA-timer (re)start
 * and once the end comes within reach (fph_tat_due), and sends tat_valid 0 itself at expiry (OAI's own expiry path
 * then flushes HARQ (H6) and starts the RA, which disarms). end = the first slot at which the timer has expired;
 * running = OAI's timer runs; infinite = timeAlignmentTimer infinity. Fills c->ctl bit 3. */
#define FPH_TAT_REACH 10000u /* < 10 240 - the board's follow margin */
void fph_tat_ctl(uint16_t now, int running, int infinite, uint16_t end, fph_ctl_t *c);
/* 1 = a c3 sent as "infinite" earlier must now be re-sent finite (end within reach); sent_inf = what the last c3 carried */
int fph_tat_due(uint16_t now, int running, int infinite, uint16_t end, int sent_inf);

/* ------------------------------------------------------------------------------------------------ 5 staging plan helpers */
#define FPH_CHUNK_MIN 64u
uint32_t fph_chunk(uint32_t typ_tbs, uint32_t max_tbs);
/* stg_target = 2 x the largest TBS of the last 100 ms, >= 4 kB, <= ring / 2 */
uint32_t fph_target(uint32_t max_tbs, uint32_t ring_size);
int fph_queue_of(int lc_queue, int rlc_am, uint8_t first_byte);

/* ------------------------------------------------------------------------------------------------ 7 pairing records */
typedef struct {       /* H2: OAI's own PUSCH PDU of a fabric-served grant (nr_config_pusch_pdu's result) */
  uint16_t ul;         /* target slot (abs) */
  uint16_t dl;         /* DCI slot (abs) */
  uint8_t pid, ndi, newdata, rv, mcs, qm, S, L;
  uint16_t rb_start, n_prb;
  uint32_t tbs;
  int16_t tx_power, pcmax;
  /* (diagnostics only, never in a decision): the pathloss term floor(alpha * PL) OAI's grant used (its MAC at H2), the
    last two values the host sent the board in c2 and the TX slot (abs) of that send; pl_v = 0: not filled */
  int16_t a_pl, a_pl_sent, a_pl_prev;
  uint16_t c2_slot;
  uint8_t pl_v;
  /* (diagnostics only, never in a decision): fb = how the DCI reached OAI's MAC (the glue's P12 outcome of the DCI
    slot, FPH_FB_*); p_* = this pid's previous hooked grant (filled by fph_hook) - the chain events below carry
    them */
  uint8_t fb, p_v;
  uint16_t p_dl, p_ul;
} fph_hook_t;
enum { FPH_FB_UNKNOWN = 0, FPH_FB_BOARD, FPH_FB_VERDICT, FPH_FB_PREGRID, FPH_FB_HOSTLATE, FPH_FB_SEND, FPH_FB_MISSING, FPH_FB_FLAGGED,
       FPH_FB_N };
/* one event per increment of unseen / sh_norec + sh_norec_w (H10 give-up) / cons_ndi / sh_lost, with the slots and
  the pid a judge needs to trace an unseen chain (diagnostics only; the glue logs them, fph_t.ev / ev_n) */
enum { FPH_EV_UNSEEN = 1, FPH_EV_NOREC, FPH_EV_NDI, FPH_EV_LOST, FPH_EV_N };
typedef struct {
  uint8_t kind, pid, fb, w, p_v, ndi, newdata, dl_v;
  uint16_t dl, ul, p_dl, p_ul;
} fph_ev_t;
#define FPH_EV 64
typedef struct {       /* the last PHR difference (cons_ph) - the hook, the board's bytes, OAI's bytes */
  fph_hook_t k;
  uint16_t ul;
  uint8_t b_ph, b_pc, o_ph, o_pc;
  uint16_t b_nprb, b_rbs;
} fph_phx_t;

/* outcome of one ULG_REC for the glue (applied under OAI's MAC lock: H7) */
typedef struct {
  uint8_t kind;        /* FK_* (255 = dropped) */
  uint8_t served;      /* kind 0 / 1 */
  uint8_t bsr_type;    /* FB_*: apply OAI's "BSR sent" actions when != FB_NONE (kind 0 only) */
  uint8_t bsr_trunc;
  uint8_t phr;         /* apply OAI's "PHR sent" actions */
  uint8_t sdu;         /* an SDU went out: restart the dataInactivityTimer */
  uint8_t arm_change;  /* kind 4 */
  uint8_t resync;      /* a record was lost / staging did not heal: the glue starts a new epoch */
  uint8_t stg_resend;  /* bit q: the board's expected seq of queue q stays behind the mirror: fph_resend(q, resend_from[q]) */
  uint16_t resend_from[2];
  uint8_t reason;
  uint16_t ul;
  uint8_t gen_ref;     /* kind 4 FR_GEN (the board refused an arm: wrong / no table generation) */
} fph_act_t;

/* the host's counters */
typedef struct {
  uint32_t cons_tbs, cons_geo, cons_harq, cons_rv, cons_tb, cons_ph, unseen, rec_gap, nohook;
  uint32_t cons_ref;
  uint32_t cons_arm;
  uint32_t cons_ndi;    /* (RF_RNT, ULG_REC v0.7): the board built NEW data without retx_no_tb while OAI's DCI said retransmission, or
       retx_no_tb while OAI said new data = the NDI tables of OAI and the board diverged */
  uint32_t rnt;         /* retx_no_tb records paired with an OAI retransmission (expected after an epoch flush: no stored TB) */
  uint32_t retx_dtx;
  uint32_t stg_lag, wdraw, epoch_req, tb_lag_unchecked;
  uint32_t ph_pm1;      /* PHR index off by one in the named alpha < 1 case (counted apart) */
  uint32_t rec_frag, rec_bad, rec_epoch, rec_ok, rec_kind[5];
  uint32_t ref_exp[FR_N]; /* refusals by reason (expected classes; not errors) */
  uint32_t paired, tb_checked, tb_snap_old, tb_unchecked;
  uint32_t stg_msgs, stg_bytes, stg_refused, stg_resend, ctl_q_hi, stg_lost, stg_send_err;
  uint32_t inv_req;
  /* mode 3 (shadow) - the host airs, at OAI's PUSCH build (H10), the TB the board reported (re-made from the mirror) */
  uint32_t sh_air;      /* new TBs the host aired from a board record (the compare below ran on the aired bytes) */
  uint32_t cons_air;    /* MUST BE 0: the aired bytes' CRC != the board's TB CRC, or OAI's PDU (pid / TBS) != the record's */
  uint32_t sh_dtx;      /* a served new grant the host could not air (record without a checkable TB: mirror out of step) */
  uint32_t sh_norec;    /* an OWNED slot (acknowledged arm) had no record by OAI's build (after the bounded wait): DTX */
  uint32_t sh_norec_w;  /* the same in a withdraw window (the board may or may not have taken the arm): DTX, expected rarely */
  uint32_t sh_air_lag;  /* aired board TBs whose CRC differed while the staging lagged (tb_lag_unchecked: not judged) */
  uint32_t sh_late;     /* a record that came after H10 had given its slot up (already counted in sh_norec / sh_norec_w) */
  uint32_t sh_lost;     /* MUST BE 0: a board NEW record whose TB was never aired (OAI built no PDU for it / the record came late) */
  uint32_t sh_rnt;      /* explained, reported: a board NEW TB with RF_RNT (retx_no_tb: the board holds no TB for the pid - its new TB
       predates the arm, or an epoch flush / inv_all) while OAI retransmits: shadow airs OAI's
       retransmission (the air is always OAI's PDU in mode 3); the SDUs the board packed there
       are not aired (RLC recovers) - a board-only slot, explained by RF_RNT */
  uint32_t sh_oai;      /* a served grant the board refused (or a retransmission record): OAI's own PDU went out */
  uint32_t rec_rebase;  /* ULG_REC seq re-based at a board reset (the epoch's second FR_OFF), not counted as a gap */
  uint64_t pad_bytes, tb_bytes; /* padding bytes (RF_PAD) and TB bytes (RF_TBS) of the board's NEW TBs (kind 0; this epoch's records, as rec_kind) -
       fph_summary prints fp_pad=<pad>/<tb> */
} fph_cnt_t;

/* ------------------------------------------------------------------------------------------------ the instance */
#define FPH_RING_MAX (256u * 1024u) /* (the instance is ~0.7 MB; the static scratch of fph_resend / fph_stage_step ~1 MB more) */
#define FPH_SNAP 32 /* control-only (base) messages may reach the board > 8 slots late */
#define FPH_PAIR 64
typedef struct {       /* the control state as of one sent message (the board may plan with any of the last few) */
  uint8_t v;
  uint16_t next[2];    /* the mirror's next seq per queue after the message */
  int32_t lc_base[FP_MAX_LC];
  uint8_t bsr_per, phr_pend;
  int16_t p_o_pusch, a_pl, f_pc;
  uint8_t a_nonint;
} fph_snap_t;
#define FPH_SHTB 16     /* board TBs waiting for OAI's build of their slot (k2 - rx2tx < 16) */
typedef struct {
  uint8_t v, kind, has_tb, pid, rnt, lag; /* kind 255 = given up (H10 DTX'd the slot before its record came) */
  uint8_t bsr_type, phr;
  uint16_t ul;
  uint32_t tbs, crc;
  uint8_t tb[FP_TB_MAX];
} fph_shtb_t;
typedef struct {
  uint8_t on;           /* fph_switch() result at session start */
  uint8_t mode;         /* FPH_MODE_AUTH (default) or FPH_MODE_SHADOW (fph_set_mode, only while not live) */
  uint8_t froff_ep;     /* an FR_OFF of this epoch has arrived (a second one = a board reset: rec_seq re-based) */
  uint8_t epoch;
  fp_cfg_t cfg;         /* the board's tables (as the daemon / host write them) + the dynamic c2 inputs */
  fp_state_t sh;        /* mirror: the model's ue_ulstage state + the packing policy (sh.pc) */
  fp_mem_t mem;
  uint8_t ring[2][FPH_RING_MAX];
  fph_arm_t arm;
  fph_snap_t snap[FPH_SNAP];
  uint8_t snap_i;
  fph_hook_t hk[FPH_PAIR];
  uint8_t hk_v[FPH_PAIR];
  fph_rec_t rk[FPH_PAIR]; /* records waiting for their hook (the board decides before OAI's MAC runs the DCI) */
  uint8_t rk_v[FPH_PAIR];
  fp_state_t tmp;          /* the shadow packer's scratch */
  uint16_t srv_slot[FPH_PAIR]; /* target slots with a fabric-served hook (H4) */
  uint8_t srv_v[FPH_PAIR];
  uint8_t srv_S[FPH_PAIR], srv_L[FPH_PAIR]; /* the served PUSCH's symbols */
  uint8_t pid_fab[16];
  uint16_t lag_next[2];
  uint8_t lag_cnt[2], lag_resends[2];
  uint16_t rec_seq;     /* next expected ULG_REC seq */
  uint8_t rec_seq_v;
  uint8_t inv_pend, ndi_pend; /* c1 inv_all / ndi_reset to send with the next message */
  uint8_t ph_tol;       /* 1 = PHR +-1 allowed; 0 in the tested cell */
  fph_cnt_t c;
  fph_phx_t phx;        /* the last cons_ph event (phx_n counts them; the glue logs new ones) */
  uint32_t phx_n;
  fph_ev_t ev[FPH_EV];  /* the chain events (ring; ev_n counts them, ev_cnt by kind; the glue logs new ones) */
  uint32_t ev_n, ev_cnt[FPH_EV_N];
  uint16_t pid_dl[16], pid_ul[16]; /* each pid's last hooked grant (its DCI / UL slot) */
  uint8_t pid_v[16];
  uint8_t tb[FP_TB_MAX];
  fph_shtb_t shtb[FPH_SHTB]; /* mode 3's board TBs by UL slot */
  uint8_t sh_ce_bsr, sh_ce_phr; /* the CE actions of the last aired board TB (fph_shadow_ce) */
} fph_t;

/* size_* = the board's stg_size_* (bytes, multiple of 8, <= FPH_RING_MAX); cfg = the tables the daemon wrote (LC table, PHR,
 * pcmax_tab, ...); pc = the packing policy (zero = OAI) */
int fph_init(fph_t *h, const fp_cfg_t *cfg, const fp_pcfg_t *pc, uint32_t size_hi, uint32_t size_lo, uint8_t epoch, int rx2tx);
/* OAI's configuration changed (a new derivation, fph_derive): the core's tables (pairing, shadow packer, arm order,
  k2max) follow - only while the board is off (no arm requested / in force, no disarm pending; the daemon rewrites
  the board's tables then). 0 = taken, -1 = refused (board may serve) */
int fph_set_cfg(fph_t *h, const fp_cfg_t *cfg);
/* the ring sizes the daemon gave ue_ulstage (U9STATE fpusch_stg_hi / fpusch_stg_lo, bytes): only while the session is
  not live (h->on 0) and the board off; FPH_RING_MIN <= size <= FPH_RING_MAX, multiple of 8. 0 taken, -1 refused */
#define FPH_RING_MIN (16u * 1024u) /* one maximum message (8 kB) stays free (fph_room) + the 4-kB staging floor (fph_target) */
int fph_set_rings(fph_t *h, uint32_t size_hi, uint32_t size_lo);
/* the board's ue_ulgrant mode (U9STATE fpusch_mode): 2 authority, 3 shadow; only while the session is not live (h->on
  0) and the board off. 0 taken, -1 refused */
int fph_set_mode(fph_t *h, int mode);
/* a new epoch (resync): mirror empty, disarmed, pairing cleared (the board flushes the same at the new epoch) */
void fph_epoch(fph_t *h, uint8_t epoch);

/* 3 the SR / BSR view: staged, unsent bytes of this LCID (both queues) */
uint32_t fph_staged_lcid(const fph_t *h, int lcid);
uint32_t fph_staged_q(const fph_t *h, int q);
/* H3: the value nr_update_rlc_buffers_status writes: RLC bytes + staged-unsent bytes (OAI's total without staging) */
uint32_t fph_buffer_remain(const fph_t *h, int lcid, uint32_t rlc_bytes);
/* bytes the mirror (= the board) can still take in queue q, keeping one maximum message free */
uint32_t fph_room(const fph_t *h, int q);

/* 4 / 5 one UL_STAGE: builds the words (seq = the mirror's next), applies them to the mirror first; returns the word count
 * (> 0: send them), 0 = the mirror refused (no credit: do not send, nothing changed), -1 = bad argument. Pending inv_all /
 * ndi_reset are added to c1 (and cleared). now = the current slot (the c0 lead check) */
int fph_send(fph_t *h, uint64_t *w, int cap, int q, const fph_ent_t *e, int n_ent, uint8_t lc_rows, const int32_t *lc_base,
             const fph_ctl_t *c, uint16_t now);
/* after the board reported stg_gap / a lower expected seq: re-send the mirror's entries of queue q from seq `from` (one
 * message, at most cap words / 64 entries); returns the word count, 0 = nothing to resend */
int fph_resend(fph_t *h, uint64_t *w, int cap, int q, uint16_t from);

/* 5 H5 the staging step (once per MAC TX slot while armed or arming): per LC row in the LC table's order, pull RLC PDUs of
 * `chunk` bytes while the row's queue is below stg_target and the board has room (ring bytes, directory, one 8-kB frame per
 * message); an AM control PDU goes to Q_hi; then one UL_STAGE per queue with every row's lc_base (RLC bytes after the pull)
 * and the caller's control words (c: c0..c3, may be NULL) on the first message. Returns the number of messages sent;
 * stg_lost counts PDUs pulled but not staged (must stay 0: the room is checked before every pull). */
typedef struct {
  int (*pull)(void *ctx, int lcid, uint8_t *buf, int max); /* nr_ue_fp_pull: one RLC PDU <= max bytes, 0 = none */
  uint32_t (*rlc_bytes)(void *ctx, int lcid);              /* RLC bytes still waiting (OAI's status, without staging) */
  int (*send)(void *ctx, const uint64_t *w, int n);         /* the plugin's non-blocking UQ1 0x1E send: 0 ok */
  void *ctx;
  uint8_t lc_queue[FP_MAX_LC];                              /* per LC row: 0 = Q_hi (SRBs), 1 = Q_lo (DRBs) */
  uint8_t lc_am[FP_MAX_LC];                                 /* per LC row: RLC AM (control PDUs recognisable) */
} fph_io_t;
int fph_stage_step(fph_t *h, const fph_io_t *io, uint16_t now, uint32_t typ_tbs, uint32_t max_tbs, const fph_ctl_t *c);

/* 7 H2: OAI configured a PUSCH PDU for a fabric-served grant */
void fph_hook(fph_t *h, const fph_hook_t *k);
/* 6 one ULG_REC packet: words of the record, ns = the UQ1 packet's segment count. Returns 0 taken, 1 dropped */
int fph_rec(fph_t *h, const uint64_t *w, int n, int ns, fph_act_t *act);
/* once per processed slot: unpaired hook records whose slot is `late` slots past -> fp_unseen (+ inv_all request);
 * the arm tick (late acknowledgement); returns 1 when *c holds a c0 to send */
int fph_tick(fph_t *h, uint16_t now, uint16_t crnti, fph_ctl_t *c);
/* OAI flushed its HARQ state (H6): the next message carries inv_all + ndi_reset */
void fph_harq_flush(fph_t *h);
int fph_host_retx_dtx(fph_t *h, int pid, int newdata);
int fph_srv_sl(const fph_t *h, uint16_t t, int *S, int *L);
/* H4: TX slot t carries a fabric-served grant (OAI passes BSRsent = true to nr_update_sr then). Known only when the grant came
 * before t's build (k2 >= OAI's build-ahead B); for k2 < B the served record's BSR-sent action clears the SR afterwards */
int fph_bsrsent(const fph_t *h, uint16_t t);
/* Results */
#define FPH_SB_OAI 0  /* OAI's own path (nr_ue_get_sdu): the board does not decide this slot, refused it, or not mode 3 */
#define FPH_SB_TB 1   /* buf holds the board's TB as the host re-made it (tbs bytes); the aired bytes were compared with the
                         board's CRC (cons_air) */
#define FPH_SB_WAIT 2 /* the board may decide this slot and its record has not come yet: drain the record queue and ask again, at
                         most a bounded time, then fph_shadow_giveup */
#define FPH_SB_DTX 3  /* no PUSCH (the board consumed staged data the host cannot re-make); its retransmissions are DTX'd too */
int fph_shadow_build(fph_t *h, uint16_t ul, int pid, uint32_t tbs, uint8_t *buf, uint32_t cap);
void fph_shadow_ce(const fph_t *h, uint8_t *bsr_type, uint8_t *phr);
int fph_shadow_giveup(fph_t *h, uint16_t ul, int pid); /* after the bounded wait: FPH_SB_DTX (sh_norec) */
/* the guard of every judge: a session in which hooks were live is judged only when something was compared - paired >
  0 (and in mode 3 sh_air > 0). Returns 1 = judgeable; 0 = NOT a pass (why names it) */
int fph_guard(const fph_t *h, const char **why);
/* the summary for the glue's stats line */
int fph_summary(const fph_t *h, char *b, int n);
/* the refusal reasons' names (ULG_REC reason = the FR_ enum, ue_fpusch.h order; fs_judge_au.py FR_NAMES) */
const char *fph_fr_name(unsigned r);

/* the TB CRC-32 (reflected 0xEDB88320, init / xorout 0xFFFFFFFF = the model's fp_crc32 and fp_pack's CRC, the board's
 * ULG_REC CRC) table-driven, slicing-by-8: the same value as the model's bit loop at ~0.4 ns/B instead of ~6.9 ns/B.
 * The bit loop ran up to 3 times per aired TB on OAI's MAC TX path under its if_mutex in mode 3. */
uint32_t fph_crc32(const uint8_t *b, uint32_t n);
/* ring[(off + i) % size] <- src[i] / dst[i] <- ring[(off + i) % size], i < len */
void fph_ring_put(uint8_t *ring, uint32_t size, uint32_t off, const uint8_t *src, uint32_t len);
void fph_ring_get(uint8_t *dst, const uint8_t *ring, uint32_t size, uint32_t off, uint32_t len);

#ifdef __cplusplus
}
#endif
#endif
