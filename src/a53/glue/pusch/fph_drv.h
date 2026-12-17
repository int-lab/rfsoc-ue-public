/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_drv.h: F-PUSCH driver: interface.
 */
/* F-PUSCH P8: the host's switch-on path as plain C. The layer between OAI's glue and the core (fph_core): it decides,
 * once per MAC TX slot, everything the session needs to do with the board - the epoch (through the daemon's 1G REGW,
 * asynchronous), the epoch's first control message, arm / disarm (RA, reconfiguration, stop, failed preconditions),
 * c1 every slot, c2 when it changes, c3 when the TA timer needs it, the resends the record path asked for, and the
 * staging step. No OAI, no I/O of its own (callbacks), no allocation; the glue holds g_fp_mu around every call (MAC
 * thread: fph_drv_slot / fph_drv_tbs; record thread: fph_drv_rec; control thread: fph_drv_ep_ack). */
#ifndef FPH_DRV_H
#define FPH_DRV_H
#include "fph_core.h"
#ifdef __cplusplus
extern "C" {
#endif

#define FPH_DRV_SETTLE 200  /* slots (100 ms at mu 1) the arm preconditions must hold before an arm request */
/* at K2 < rx2tx every PUSCH grant while the board is not armed is DTX on air, and OAI's DU drops the UE after
  pusch_FailureThres (100) consecutive DTX; a 200-pass settle (~0.5 s live, H5 = OAI's UL TX slots only) is ~200
  DTX. So the settle is FPH_DRV_SETTLE_FAST driver passes (~30 slots live: just room for the arm-time check, derive
  + compare and the self-test in two passes FPH_CHK_AT before the arm) - and FPH_DRV_SETTLE only as a brake
  (d->slow)
  (a) an arm-time check failed (the tables disagree with OAI: retrying every few passes would run fph_derive /
  fph_selftest on OAI's MAC thread again and again), (b) CHURN: the SECOND arm in a row that lasted <
  FPH_DRV_STABLE passes and was ended by an UNEXPECTED off event (a precondition failure while armed that is not an
  RA / H9 / stop - a table generation moving without H9 included - or an FR_GEN). Record-path resyncs (lost record
  / message, board reset, the unseen watchdog) re-arm fast on purpose (transport events, bounded by their own
  caps). slow clears after FPH_DRV_STABLE armed passes (no disarm in force) and at the end of an RA or of H9's hold */
#define FPH_DRV_SETTLE_FAST (FPH_CHK_AT + 4)
#define FPH_DRV_STABLE 400 /* armed passes (~0.5 s live) after which an arm counts as stable (no churn) */
#define FPH_DRV_TBSWIN 10
#define FPH_DRV_GIVEUP 3    /* FLUSH time-outs in a row before FAB_RST UL */
#define FPH_DRV_FROFF_TMO 100 /* slots from the epoch's first message to its FR_OFF before another epoch */
#define FPH_DRV_DROP_MAX 4  /* safe but silent otherwise */
#define FPH_DRV_GEN_MAX 3   /* FR_GEN refusals in a row (no arm acknowledged in between) before arming stops for the session */
#define FPH_DRV_UNSEEN 4    /* hooked grants in a row without the board's record while armed (no record paired in between): the board lost its
     state (a FAB_RST UL from elsewhere, the epoch register cleared and not restored) -> a
     new epoch; only while no record of the epoch arrives at all */
#define FPH_DRV_UNSEEN_MAX 8 /* such resyncs per session before arming stops (gen_off, why names it) */
#define FPH_DRV_REFRESH 20  /* c2 / c3 re-sent this often while the board may serve (control messages are never resent) */   /* the TBS window: 10 buckets of 20 slots = 100 ms */

typedef struct {        /* per MAC TX slot, from OAI (the glue fills it) */
  uint16_t now;         /* the slot the MAC is processing (abs, fph_abs) */
  uint16_t crnti;
  uint8_t connected;    /* RA done, C-RNTI known (OAI: UE_CONNECTED) */
  uint8_t ra;           /* OAI performs (or is about to perform) an RA: disarm first */
  uint8_t stop;         /* session stop: disarm, then fph_drv_done() */
  uint8_t cfg_pending;
  uint32_t cfg_gen;     /* generation of OAI's PUSCH / DCI-size config (changes at every RRC (re)configuration that touches it) */
  uint32_t tab_gen;     /* the generation the daemon acknowledged the board's tables for (field maps, TDA / MCS / antenna ports, LC,
                           pcmax); arming needs tab_gen == cfg_gen */
  fph_armcfg_t ac;      /* the arm preconditions from OAI's config (fph_arm_check) */
  fph_ctl_t c1;         /* OAI's c1 fields of this slot (bsr_per, phr_pend, bsr_seq, phr_seq, ta_cur, ta_slot, tat_valid) */
  fph_ctl_t c2;         /* OAI's power-control inputs (p_o_pusch, a_pl, f_pc, a_nonint) */
  uint8_t tat_running, tat_inf;
  uint16_t tat_end;     /* the first slot at which OAI's timeAlignmentTimer has expired */
} fph_slot_in_t;

typedef struct {
  fph_t *h;
  uint8_t live;         /* the F-PUSCH hooks are live (glue: g_fp_on): switch + board capability + transport */
  uint8_t stopping;
  uint8_t ep_want;      /* the epoch the board must hold (the control thread writes it with REGW, then fph_drv_ep_ack) */
  uint8_t ep_ack;       /* ... acknowledged by the daemon */
  uint8_t ep_ack_v;
  uint8_t ep_first;     /* the epoch's first message (control only: c1 c2 c3) is still to send */
  uint8_t ep_off;       /* the board's FR_OFF of this epoch arrived (only then an arm request) */
  uint8_t resync;       /* latched by the record path: a new epoch at the next slot */
  uint8_t res_q;        /* latched resend requests, bit q */
  uint16_t res_from[2];
  uint32_t settle;      /* consecutive slots the arm preconditions held */
  uint8_t c2_v, tat_v, tat_inf_sent;
  fph_ctl_t c2_last;
  uint16_t tat_end_sent;
  uint8_t tat_run_sent;
  uint32_t tbs_cap, tbs_typ;
  uint32_t tbs_b[FPH_DRV_TBSWIN];
  uint16_t tbs_bslot;   /* the slot of the current bucket's start */
  uint8_t tbs_bi;
  uint32_t n_ep, n_arm, n_dis, n_dis_ra, n_dis_cfg, n_dis_chk, n_dis_stop, n_first, n_msgs, n_resend, n_send_err, n_wait_ep;
  uint8_t start_flush;  /* the first slot after enable: keep out of every slot until the board's FR_OFF (it may be armed from
                           an earlier session) */
  uint16_t ep_first_t;  /* the slot the epoch's first message went out (FR_OFF time-out) */
  uint8_t flush_retry;  /* FLUSH time-outs in a row; at FPH_DRV_GIVEUP: FAB_RST UL and F-PUSCH off for the session */
  uint8_t gave_up, rst_req;
  uint16_t gave_up_t;
  uint8_t tat_inf_in;   /* the last tat_inf input (a change re-sends c3) */
  uint32_t n_c0_alone_fail, n_frofftmo, n_flush_retry_all, n_froff_extra;
  char why[96];         /* the last reason an arm was not requested */
  uint8_t tab_reg;      /* the glue: U9STATE fpusch_tab_reg=1 (the board compares c0 [47:32] with its tab_gen); 0 = c0 carries 0 */
  uint8_t recommit;     /* latched on FR_GEN: the glue drops its acknowledged gen and loads + commits the tables again */
  uint8_t gen_run;      /* FR_GEN refusals in a row */
  uint8_t gen_off;      /* arming stopped for the session (FPH_DRV_GEN_MAX refusals, FR_GEN although tab_reg = 0, or
                           FPH_DRV_UNSEEN_MAX board-state losses) */
  uint32_t n_gen_ref, n_recommit;
  uint32_t unseen_last, paired_last, unseen_run, n_unseen_resync, recok_last;
  uint8_t pre_last;     /* the arm preconditions held in the last evaluated slot (d->why = the first that failed) */
  uint32_t n_c2push, n_c2push_fail; /* c2 sent at OAI's pathloss change (fph_drv_c2), and such sends that failed */
  /* the settle this off period needs (fph_drv_settle_need): slow = 1 = the brake (FPH_DRV_SETTLE_FAST comment) */
  uint8_t slow;
  uint8_t ra_was, cfgp_was; /* the last evaluated pass's in->ra / !connected and in->cfg_pending (edge detection) */
  uint32_t arm_run;         /* consecutive passes the current / last arm was in force (FPA_ARMED, no disarm in force) */
  uint8_t n_short;          /* consecutive short arms (< FPH_DRV_STABLE) ended by an unexpected event (2 = churn: slow) */
  uint32_t n_arm_fast, n_arm_slow, n_churn, n_chk_slow;
} fph_drv_t;
/* the settle (driver passes) the next arm needs: FPH_DRV_SETTLE_FAST or FPH_DRV_SETTLE */
uint32_t fph_drv_settle_need(const fph_drv_t *d);

void fph_drv_init(fph_drv_t *d, fph_t *h, uint32_t tbs_cap);
/* the hooks may be live: sw = fph_switch() (UE_FAB 128 + 64, F-ACK in force, mode 2), cap = the board reports F-PUSCH (U9STATE
 * fpusch_en=1 fpusch_mode=2), xport = the plugin has the 0x1E send / 0x1F receive. A newly live driver asks for a new epoch
 * (the board's register may hold anything from an earlier session). Returns live. Never turns live off (fph_drv_done does). */
int fph_drv_enable(fph_drv_t *d, int sw, int cap, int xport, int board_ep);
/* board_ep: the value the board's ue_ulstage.epoch register holds now (REGR; -1 unknown = not live): the first epoch
  is board_ep + 1, so the REGW always changes the register and the board flushes (an armed earlier session
  included) */
/* the daemon wrote the board's epoch e (REGW acknowledged) */
void fph_drv_ep_ack(fph_drv_t *d, uint8_t e);
/* one ULG_REC packet (record thread): fph_rec, and the resync / resend / FR_OFF effects latched for the next slot */
int fph_drv_rec(fph_drv_t *d, const uint64_t *w, int n, int ns, fph_act_t *a);
/* H2: the TBS of a hooked grant (the staging plan's typical / largest TBS) */
void fph_drv_tbs(fph_drv_t *d, uint16_t now, uint32_t tbs);
/* the per-slot driver (H5, MAC thread). Returns the number of UL_STAGE messages handed to io->send */
int fph_drv_slot(fph_drv_t *d, const fph_slot_in_t *in, const fph_io_t *io);
/* 1 once after an FR_GEN: the glue invalidates its acknowledged generation (the control thread then loads + commits
  the tables again, which it does only while the board is off) */
int fph_drv_recommit(fph_drv_t *d);
/* the daemon may (re)write the board's tables: the board is confirmed disarmed (no arm in force, none requested) */
int fph_drv_tables_writable(const fph_drv_t *d);
/* stop finished: the board confirmed off; the glue may set the hooks dead (g_fp_on 0) */
int fph_drv_done(const fph_drv_t *d);
int fph_drv_rst_req(fph_drv_t *d);
int fph_drv_summary(const fph_drv_t *d, char *b, int n);
/* OAI's MAC stored a new own-SSB RSRP (glue H11, under if_mutex + g_fp_mu): if c2 (the power inputs, pathloss term
  a_pl included) differs from the c2 the board last got and the board may serve (epoch acknowledged, its first
  message out, an arm requested / in force), a control-only message with c2 goes out NOW - not at the next UL TX
  slot's H5, which let the board decide PHs with the old pathloss in between. Returns 1 = sent. Otherwise nothing:
  H5 sends c2 when it changed, as before. */
int fph_drv_c2(fph_drv_t *d, const fph_ctl_t *c2, const fph_io_t *io, uint16_t now);
/* ONE token (no blanks) saying why the board is not armed now - armed / arm_requested / withdraw / epoch_flush /
  epoch_wait / settling_N/<need> / arm_due / the first failing arm precondition (d->why, blanks -> '_') / not_live
  / gave_up / off:<why>; the glue's STATS line prints it as fp_armwhy */
int fph_drv_armwhy(const fph_drv_t *d, char *b, int n);

/* The glue runs, in two different MAC slots, (1) FPH_CHK_DERIVE: fph_derive on a shadow + a byte compare with the
 * tables the daemon acknowledged (every table, c2 excluded), (2) FPH_CHK_SELFTEST: fph_selftest (OAI's extraction vs
 * the field maps). selftest_ok (fph_arm_check) = fph_chk_ok: while off, settling may start without the check, but the
 * arm needs both passes of THIS arm cycle (driver n_arm); while an arm is requested / in force, the passes of the
 * cycle that requested it. Any OAI configuration apply (seq: the glue's post-apply hook, every
 * nr_rrc_mac_config_req_*) and any failure invalidate them (failure: until settling restarts) - an armed board then
 * disarms (fph_arm_check fails while REQ / ARMED). */
#define FPH_CHK_AT 8 /* the check starts when the arm is this many settle slots away */
enum { FPH_CHK_NONE = 0, FPH_CHK_DERIVE = 1, FPH_CHK_SELFTEST = 2 };
typedef struct {
  uint32_t der_cycle, st_cycle; /* n_arm of the passes (UINT32_MAX: none) */
  uint64_t seq;                 /* the key the passes belong to: OAI's config-apply count | the acknowledged tables' gen << 32 */
  uint8_t bad;                  /* a check failed: no ok until settling restarts */
  uint32_t n_der, n_st, n_fail, n_inval;
} fph_chk_t;
void fph_chk_init(fph_chk_t *k);
/* once per MAC TX slot, BEFORE fph_drv_slot: seq = OAI's config-apply count | (uint64_t)acknowledged tables' gen <<
  32; returns the check to run in this slot */
int fph_chk_due(fph_chk_t *k, const fph_drv_t *d, uint64_t seq);
void fph_chk_done(fph_chk_t *k, fph_drv_t *d, int what, int pass); /* a failed pass sets d->slow */
int fph_chk_ok(const fph_chk_t *k, const fph_drv_t *d);

#ifdef __cplusplus
}
#endif
#endif
