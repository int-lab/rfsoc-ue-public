/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_c6.h: Plugin part that sets which OFDM symbols the fabric sends to the A53.
 */
/* rfsoc_ue_c6.h - librfsoc_ue.so 2.0 + C6: the plugin half of "REs to the host only where software still needs them".
 * Included at the END of rfsoc_ue_lib.c, after rfsoc_ue_early.h (sees rfsoc_t, g_r, g_fab, re_t, plog, opts_*,
 * board_now, re_reg_write, fab_reg_now, the ew_* early module).
 *
 * In plain words.
 *  - One writer of HOSTMASK at run time: ue_fab_tp_c6_hostmask() sends the REG frame at once (never the queued UL
 *    path) and stamps it with the board time at sendto. Every write enters a timeline (16 entries, newest last).
 *    fab_defaults_write (CONFIG / START / STOP) is the other writer: it writes all-ones, the timeline takes it as
 *    such.
 *  - "REs for slot n?": the masks that can be in force when slot n starts (T(n)) are the newest write KNOWN
 *    in force at T(n) (confirmed: hmask_o read back twice equal, or the RE pattern) and every later write sent before
 *    T(n). All of them include the slot -> YES; none -> NO; else MAYBE. A write is never "known" by its echo. The
 *    run-time setting c6_apply_us (200) is the transit bound: a write sent within c6_apply_us before T(n) is only
 *    possibly in force. Pattern confirmation (RX thread): a slot's REs arrive and exactly one candidate mask (not the
 *    base) admits it -> that write is in force from that slot on (the disarm case: all-ones confirms itself within a
 *    slot or two).
 *  - Every RE read (re_get: the single place OAI's RE hook passes) is counted by the calling thread's class (the
 *    glue's hooks set it): a missing symbol of a NO slot = zf_masked[class] (a bug: must be 0), of a MAYBE slot =
 *    zf_maybe, of a YES slot = zf_gap. Shadow mode (virtual mask): reads that DO get REs but whose slot the virtual
 *    mask excludes = would_miss[class], no behaviour change. With the module on: an entry older than c6_age_frames
 *    (2) frames is a miss, also in every ew_re_mask path incl. slot_done; re_get(frame < 0) is a miss.
 *  - The paced read: the read of a NO / MAYBE slot never waits for REs and never returns before the slot's wall-time
 *    estimate: D = T(n) - TL + e_d_tick_us on the clock model; with no valid model, the LAST valid model on CLOCK_MONOTONIC;
 *    never valid -> at once (counted). The largest "T(n) - board time" at a read's return is kept (ahead_max_us; line:
 *    < 2 slots).
 *  - Plugin-side transitions: sync lost, a new ALIGN, the test before the RE-only state with a non-full mask, START / defaults:
 *    all-ones at once (entering the RE-only state needs slot 19 complete) and a cause latched for the glue's controller (-> WAIT).
 *  - RE accounting with a mask: a seq jump between two host RE packets must equal 28 x the slots between them that
 *    are NO (MAYBE slots: either), else mask_mismatch (a K_c6 event); a packet with GAP_BEFORE (host FIFO drop) is
 *    excluded; dl_seq_err counts only unexplained jumps. REs of a NO slot = re_unexpected (used, harmless). */
#include "rfsoc_ue_c6_abi.h"

#define C6_TL 16
typedef struct {
  uint64_t mask;
  int64_t stamp;   /* board samples at sendto (INT64_MIN: the base) */
  int64_t conf_b;  /* known in force for slots starting at or after this board time (conf != 0) */
  int conf;        /* C6F_* */
  uint32_t wseq;   /* the REG write sequence of the frame */
} c6_w_t;
typedef struct {
  pthread_mutex_t mu;
  _Atomic int inited, on, shadow;
  int apply_us, age_frames, seq_on, rb_resend_ms;
  uint64_t vmask;           /* shadow mode: the virtual mask (counting only) */
  c6_w_t w[C6_TL];
  int n;
  /* last valid clock model: board time lv_b at CLOCK_MONOTONIC lv_ns */
  int64_t lv_b, lv_ns;
  int lv_have;
  /* seq check state (RX thread / ext marks) */
  int sq_have, sq_abs, sq_p;
  uint32_t sq_next;
  int64_t sq_T;
  _Atomic int cause;        /* C6P_* bits latched for the glue */
  c6p_cnt_t k;
  /* on only after ue_fab_tp_c6_early(1) (UE_FAB_C6_EARLY=1 in the glue); Counters outside c6p_cnt_t (its layout is
    shared) */
  _Atomic int early;
  _Atomic uint64_t gm;      /* the grid-start mask the glue published */
  uint64_t e_gm_writes, e_gm_none, e_sh_skip, e_sh_wait, e_sh_fft, e_s2_yes, e_s2_maybe, e_s2_no;
} c6_t;
static c6_t g_c6 = {.mu = PTHREAD_MUTEX_INITIALIZER};
static __thread int t_c6_cls; /* the calling thread's RE-read class (C6C_*), set by the glue's hooks */

static void c6_init(void)
{
  c6_t *c = &g_c6;
  if (atomic_load(&c->inited))
    return;
  pthread_mutex_lock(&c->mu);
  if (!atomic_load(&c->inited)) {
    opt_t o[] = {
        {"c6_apply_us", 'i', &c->apply_us, 0, NULL, 200},     /* D_apply: send -> board register bound */
        {"c6_age_frames", 'i', &c->age_frames, 0, NULL, 2},   /* an RE entry older than this is a miss */
        {"c6_seq_check", 'i', &c->seq_on, 0, NULL, 1},        /* seq-based mask_mismatch */
        {"c6_rb_resend_ms", 'i', &c->rb_resend_ms, 0, NULL, 1000},
    };
    const int n = sizeof o / sizeof o[0];
    opts_defaults(NULL, o, n);
    opts_from_env(o, n);
    opts_from_oai(o, n);
    c->w[0] = (c6_w_t){.mask = (1ull << 40) - 1, .stamp = INT64_MIN, .conf_b = INT64_MIN, .conf = C6F_BASE};
    c->n = 1;
    atomic_store(&c->inited, 1);
  }
  pthread_mutex_unlock(&c->mu);
}

/* ------------------------------------------------------------------ board time */
/* caller holds g_ew.mu; *valid = 1 the model is valid now, 2 the last valid model extrapolated, 0 none */
static int64_t c6_board_est_l(ew_t *e, int64_t now, int *valid)
{
  c6_t *c = &g_c6;
  if (ew_clk_ok(e, now)) {
    const int64_t b = ew_board_at(e, now);
    c->lv_b = b;
    c->lv_ns = now;
    c->lv_have = 1;
    *valid = 1;
    return b;
  }
  if (c->lv_have) {
    *valid = 2;
    return c->lv_b + (int64_t)((double)(now - c->lv_ns) * e->fsh * 1e-9);
  }
  *valid = 0;
  return ew_board_at(e, now);
}
static int64_t c6_board_est(int *valid)
{
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  const int64_t b = c6_board_est_l(e, ew_mono_ns(), valid);
  pthread_mutex_unlock(&e->mu);
  return b;
}
static int64_t c6_apply_s(void) { return (int64_t)((double)g_c6.apply_us * g_ew.fsb * 1e-6); }

/* ------------------------------------------------------------------ timeline (caller holds g_c6.mu) */
static void c6_prune_l(c6_t *c, int64_t now_b)
{
  /* writes before the newest write known in force since more than 40 ms are dead weight: that one stays as the base.
    The 40-ms history is kept on purpose: the seq check, the passive completeness check (6 slots late) and the
    consumers judge slots of the recent past, and must see the mask those slots really had */
  const int64_t keep = (int64_t)(40e-3 * g_ew.fsb);
  int j = -1;
  for (int i = c->n - 1; i >= 0 && j < 0; i--)
    if (c->w[i].conf && (c->w[i].conf_b == INT64_MIN || c->w[i].conf_b < now_b - keep))
      j = i;
  if (j > 0) {
    memmove(c->w, c->w + j, (size_t)(c->n - j) * sizeof c->w[0]);
    c->n -= j;
    c->k.pruned += (uint64_t)j;
  }
  if (c->n >= C6_TL) { /* full (a dead link, or many writes within 40 ms): drop the oldest entry after the base, counted */
    memmove(c->w + 1, c->w + 2, (size_t)(c->n - 2) * sizeof c->w[0]);
    c->n--;
    c->k.pruned++;
  }
}
static void c6_add_l(c6_t *c, uint64_t m, int64_t stamp, uint32_t wseq, int conf)
{
  c6_prune_l(c, stamp);
  c->w[c->n++] = (c6_w_t){.mask = m, .stamp = stamp, .conf_b = conf ? stamp : 0, .conf = conf, .wseq = wseq};
}
/* bit ix at slot start T (have_T 0: T unknown = every write sent so far is a candidate) */
static int c6_expect_l(const c6_t *c, int ix, int64_t T, int have_T)
{
  int j = -1; /* the base: the newest write known in force at T */
  for (int i = c->n - 1; i >= 0; i--)
    if (c->w[i].conf && (!have_T || c->w[i].conf_b <= T)) {
      j = i;
      break;
    }
  if (j < 0)
    return C6E_MAYBE;
  int yes = 0, no = 0;
  for (int i = j; i < c->n; i++) {
    if (i > j && have_T && c->w[i].stamp > T)
      break; /* sent after the slot started: not in force for it */
    if (c->w[i].mask >> ix & 1) yes++;
    else no++;
  }
  return no == 0 ? C6E_YES : yes == 0 ? C6E_NO : C6E_MAYBE;
}
static int c6_ix(int sfn, int slot) { return (sfn & 1) * 20 + slot; }

/* T(n) of a slot the early module knows (its read set it), else 0 */
static int c6_slot_T(int sfn, int slot, int64_t *T)
{
  ew_t *e = &g_ew;
  if (!atomic_load(&e->inited) || slot < 0 || slot >= 20)
    return 0;
  const ew_slot_t *s = &e->sl[(sfn & 1) * 20 + slot];
  if (atomic_load(&s->key) >> 8 != (sfn & 1023) + 1 || atomic_load(&s->cls) == EW_CLS_NONE)
    return 0;
  *T = atomic_load(&s->T);
  return 1;
}
static int c6_expect(int sfn, int slot, int64_t T, int have_T)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->on))
    return C6E_YES;
  pthread_mutex_lock(&c->mu);
  const int r = c6_expect_l(c, c6_ix(sfn, slot), T, have_T);
  pthread_mutex_unlock(&c->mu);
  return r;
}

/* small helpers for the hooks in rfsoc_ue_re.h / rfsoc_ue_early.h / rfsoc_ue_lib.c (declared there) */
static int c6_on(void) { return atomic_load(&g_c6.on); }
static int c6_full(void)
{
  c6_t *c = &g_c6;
  pthread_mutex_lock(&c->mu);
  const int f = c->w[c->n - 1].mask == (1ull << 40) - 1;
  pthread_mutex_unlock(&c->mu);
  return f;
}
static int c6_expect_T(int sfn, int slot, int64_t T) { return c6_expect(sfn, slot, T, 1); }
static int c6_recent(int64_t T)
{
  if (!atomic_load(&g_c6.on))
    return 1;
  ew_t *e = &g_ew;
  int v;
  const int64_t b = c6_board_est_l(e, ew_mono_ns(), &v); /* caller (ew_decide) holds g_ew.mu */
  return !v || b - T < (int64_t)(15e-3 * e->fsb);
}
static void c6_gap_note(int sfn, int slot)
{
  if (!atomic_load(&g_c6.on))
    return;
  pthread_mutex_lock(&g_c6.mu);
  const uint64_t n = ++g_c6.k.re_gap_mask;
  pthread_mutex_unlock(&g_c6.mu);
  if (n <= 20) /* outside the lock */
    plog("c6: re_gap_mask #%" PRIu64 ": slot %d.%d expected (mask) but incomplete\n", n, sfn, slot);
}
static void c6_neg_note(void)
{
  pthread_mutex_lock(&g_c6.mu);
  g_c6.k.frame_neg_miss++;
  pthread_mutex_unlock(&g_c6.mu);
}
static int c6e_on(void) { return atomic_load(&g_c6.on) && atomic_load(&g_c6.early); }
/* the ALIGN may go (early mask off, or the module on with a published grid mask) */
static int v10_c6e_ready(void) { return !atomic_load(&g_c6.early) || (atomic_load(&g_c6.on) && atomic_load(&g_c6.gm) != 0); }

/* ------------------------------------------------------------------ the immediate HOSTMASK write */
static int c6_write(uint64_t m)
{
  c6_t *c = &g_c6;
  c6_init();
  if (m >= 1ull << 40) {
    c->k.write_rej++;
    return -1;
  }
  int64_t st = INT64_MIN;
  uint32_t wseq = 0;
  int rc = 0;
  if (g_r && fab_dev_live()) {
    t_reg_stamp = &st;
    re_reg_write(g_r, P2_REG_HOSTMASK, m, 0); /* send_mtx: in order with every other REG frame, stamped at sendto */
    t_reg_stamp = NULL;
    wseq = g_r->re.wseq;
  } else if (g_fab) {
    int v;
    st = c6_board_est(&v);
    rc = fab_reg_now(g_fab, P2_REG_HOSTMASK, m, 0);
  } else
    rc = -1;
  pthread_mutex_lock(&c->mu);
  if (rc) c->k.write_err++;
  else {
    c->k.writes++;
    c6_add_l(c, m, st, wseq, 0);
  }
  pthread_mutex_unlock(&c->mu);
  return rc;
}

/* plugin-side transitions: all-ones now (unless the newest write already is all-ones), cause latched */
static void c6_plugin_disarm(int cause)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->inited) || !atomic_load(&c->on))
    return;
  pthread_mutex_lock(&c->mu);
  const int need = c->w[c->n - 1].mask != (1ull << 40) - 1;
  for (int b = 0; b < 5; b++)
    if (cause >> b & 1) c->k.plug_disarm[b]++;
  pthread_mutex_unlock(&c->mu);
  atomic_fetch_or(&c->cause, cause);
  if (need)
    c6_write((1ull << 40) - 1);
}
/* With a published early mask: that mask (M_g = M_ssb | {19, 39}) is written on the immediate path BEFORE the
  ALIGN register write (the caller writes ALIGN next), cause REALIGN | GRIDMASK latched (the glue's controller
  takes it as its arm and asks for the read-back). */
static void c6e_align(void)
{
  c6_t *c = &g_c6;
  uint64_t gm = atomic_load(&c->gm);
  if (!c6e_on() || !gm || gm >= (1ull << 40) - 1) {
    if (c6e_on()) {
      pthread_mutex_lock(&c->mu);
      c->e_gm_none++;
      pthread_mutex_unlock(&c->mu);
    }
    c6_plugin_disarm(C6P_REALIGN);
    return;
  }
  pthread_mutex_lock(&c->mu);
  c->k.plug_disarm[2]++; /* a REALIGN event */
  c->e_gm_writes++;
  pthread_mutex_unlock(&c->mu);
  atomic_store(&c->gm, 0); /* one grid, one use: the glue publishes again for the next */
  c6_write(gm);
  atomic_fetch_or(&c->cause, C6P_REALIGN | C6P_GRIDMASK);
}
/* a NO slot is read by OAI's own FFT of the IQ that still flows (ue_re_fep finds no REs). 1 = do not wait. */
static int c6e_shadow_skip(int sfn, int slot, int64_t T)
{
  if (!c6e_on())
    return 0;
  const int x = c6_expect(sfn, slot, T, 1);
  pthread_mutex_lock(&g_c6.mu);
  if (x == C6E_NO) g_c6.e_sh_skip++;
  else g_c6.e_sh_wait++;
  pthread_mutex_unlock(&g_c6.mu);
  return x == C6E_NO;
}
/* Returns C6E_YES, C6E_MAYBE (not confirmed yet: try at the next frame), C6E_NO */
static int c6e_s2_bit(int frame, int64_t T19)
{
  const int x = c6_expect((frame - 1) & 1023, 19, T19, 1);
  pthread_mutex_lock(&g_c6.mu);
  if (x == C6E_YES) g_c6.e_s2_yes++;
  else if (x == C6E_MAYBE) g_c6.e_s2_maybe++;
  else g_c6.e_s2_no++;
  pthread_mutex_unlock(&g_c6.mu);
  return x;
}

/* fab_defaults_write wrote STREAM2 0x1 and HOSTMASK all-ones at board time b */
static void c6_defaults_written(int64_t b, int start)
{
  c6_t *c = &g_c6;
  c6_init();
  if (!atomic_load(&c->on))
    return;
  pthread_mutex_lock(&c->mu);
  c6_add_l(c, (1ull << 40) - 1, b, 0, 0);
  c->k.plug_disarm[start ? 4 : 0]++;
  pthread_mutex_unlock(&c->mu);
  atomic_fetch_or(&c->cause, start ? C6P_START | C6P_DEFAULTS : C6P_DEFAULTS);
}

static void c6_defaults_written_now(rfsoc_t *r, int start)
{
  if (atomic_load(&g_c6.inited) && atomic_load(&g_c6.on))
    c6_defaults_written(board_now(r), start);
}

/* ------------------------------------------------------------------ RE arrival: pattern confirmation, unexpected, seq */
/* the first packet of (sfn, slot) whose slot starts at T arrived (caller: RX thread / ext marks) */
static void c6_slot_seen(int sfn, int slot, int64_t T)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->on))
    return;
  const int ix = c6_ix(sfn, slot);
  pthread_mutex_lock(&c->mu);
  const int x = c6_expect_l(c, ix, T, 1);
  if (x == C6E_NO)
    c->k.re_unexpected++;
  else if (x == C6E_MAYBE) {
    int j = 0;
    for (int i = c->n - 1; i >= 0; i--)
      if (c->w[i].conf && c->w[i].conf_b <= T) { j = i; break; }
    int hit = -1, nh = 0;
    for (int i = j; i < c->n && c->w[i].stamp <= T; i++)
      if (c->w[i].mask >> ix & 1) {
        if (hit < 0 || c->w[i].mask != c->w[hit].mask) nh++;
        hit = i;
      }
    if (nh == 1 && hit > j) {
      c->w[hit].conf = C6F_PATTERN;
      c->w[hit].conf_b = T;
      c->k.confirmed_pat++;
      c6_prune_l(c, T);
    }
  }
  pthread_mutex_unlock(&c->mu);
}
/* a host RE packet: seq, its slot (abs = sfn * 20 + slot), its index in the slot p (0..27), the slot's T, GAP_BEFORE.
   Returns 1 = the seq is continuous or the jump is explained by the mask (no dl_seq_err) */
static int c6_seq(uint32_t seq, int abs, int p, int64_t T, int gap, int slot_len)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->on) || !c->seq_on)
    return -1; /* not judged here */
  pthread_mutex_lock(&c->mu);
  int ok = 1;
  if (c->sq_have && seq != c->sq_next) {
    const int64_t miss = (int64_t)(uint32_t)(seq - c->sq_next);
    const int dab = (abs - c->sq_abs + 20480) % 20480;
    if (dab > 80) { /* a new grid (re-ALIGN) or a long outage: no judgement, start again */
      ok = 1;
    } else {
      const int64_t structural = dab == 0 ? p - c->sq_p - 1 : (27 - c->sq_p) + p;
      int nno = 0, nmay = 0;
      for (int k = 1; k < dab; k++) {
        const int a = (c->sq_abs + k) % 20480;
        const int x = c6_expect_l(c, c6_ix(a / 20, a % 20), c->sq_T + (int64_t)k * slot_len, 1);
        if (x == C6E_NO) nno++;
        else if (x == C6E_MAYBE) nmay++;
      }
      const int64_t rest = miss - structural;
      if (gap) {
        c->k.seq_gapflag_skip++;
        ok = 1; /* a host FIFO drop also makes a jump: not a mask event */
      } else if (structural == 0 && rest % 28 == 0 && rest / 28 >= nno && rest / 28 <= nno + nmay) {
        ok = 1;
        c->k.seq_ok_jumps++;
        if (nmay) c->k.seq_maybe++;
      } else {
        ok = 0;
        c->k.mask_mismatch++;
        if (c->k.mask_mismatch <= 20)
          plog("c6: mask_mismatch #%" PRIu64 ": seq jump %" PRId64 " (structural %" PRId64 ") from %d.%d p%d to %d.%d p%d; slots between NO %d MAYBE %d\n",
               c->k.mask_mismatch, miss, structural, c->sq_abs / 20, c->sq_abs % 20, c->sq_p, abs / 20, abs % 20, p, nno, nmay);
      }
    }
  }
  c->sq_have = 1;
  c->sq_next = seq + 1;
  c->sq_abs = abs;
  c->sq_p = p;
  c->sq_T = T;
  pthread_mutex_unlock(&c->mu);
  return ok;
}

/* device: called by re_dl_packet for every RE_DL packet (RX thread); returns 0 = count dl_seq_err */
static int c6_dl_packet(rfsoc_t *r, const uq1_hdr_t *h, int sfn, int slot, int sym, int first, int bytes, int seq_cont)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->on))
    return seq_cont;
  c->k.host_pkts++;
  c->k.host_bytes += (uint64_t)bytes;
  const int64_t T = (int64_t)h->ts - (sym == 0 ? r->re.cp0 : r->re.cp0 + sym * r->re.cp1 + 0) - (int64_t)sym * r->re.nfft + r->re.backoff;
  const int ok = c6_seq(h->seq, (sfn & 1023) * 20 + slot, sym * 2 + (first ? 0 : 1), T, !!(h->flags & UQ1_REF_GAP_BEFORE), r->re.slot_len);
  if (first && sym == 0)
    c6_slot_seen(sfn, slot, T);
  return ok < 0 ? seq_cont : ok;
}

/* ------------------------------------------------------------------ re_get accounting */
/* the entry's age: 1 = fresh enough (a board counter less than c6_age_frames frames old) */
static int c6_fresh(rfsoc_t *r, int64_t ts)
{
  if (!atomic_load(&g_c6.on))
    return 1;
  return board_now(r) - ts < (int64_t)g_c6.age_frames * r->spf;
}
/* after re_get decided: hit = REs copied; frame / slot as asked (frame < 0 never reaches here while on) */
static void c6_get_note(int frame, int slot, int hit, int age_miss)
{
  c6_t *c = &g_c6;
  const int on = atomic_load(&c->on), sh = atomic_load(&c->shadow);
  if (!on && !sh)
    return;
  int cls = t_c6_cls;
  if (cls < 0 || cls >= C6C_N) cls = C6C_OTHER;
  int64_t T = 0;
  const int hT = frame >= 0 && c6_slot_T(frame, slot, &T);
  pthread_mutex_lock(&c->mu);
  c->k.reads[cls]++;
  if (age_miss) c->k.age_miss++;
  if (sh && hit && frame >= 0 && !(c->vmask >> c6_ix(frame, slot) & 1))
    c->k.would_miss[cls]++;
  if (on && !hit) {
    const int x = frame < 0 ? C6E_NO : c6_expect_l(c, c6_ix(frame, slot), T, hT);
    if (x == C6E_NO && atomic_load(&c->early) && g_r && g_r->re.state != RE_ST_S2) {
      c->e_sh_fft++;
      if (age_miss) c->k.age_miss_mask++;
      pthread_mutex_unlock(&c->mu);
      return;
    }
    if (hT && g_r && board_now(g_r) - T > (int64_t)(15e-3 * g_r->fs))
      c->k.zf_late++;
    else if (x == C6E_NO) c->k.zf_masked[cls]++;
    else if (x == C6E_MAYBE) c->k.zf_maybe[cls]++;
    else c->k.zf_gap[cls]++;
    if (age_miss && x == C6E_NO) c->k.age_miss_mask++;
  }
  pthread_mutex_unlock(&c->mu);
}

/* ------------------------------------------------------------------ the clock-paced read */
static int c6_paced(int sfn, int slot, int64_t hT)
{
  ew_t *e = &g_ew;
  c6_t *c = &g_c6;
  ew_init();
  c6_init();
  const int64_t t0 = ew_mono_ns();
  pthread_mutex_lock(&e->mu);
  const int64_t Db = hT - e->tl + ew_bus2s(e, e->d_tick_us);
  int v;
  int64_t b = c6_board_est_l(e, t0, &v);
  if (v == 1) {
    /* valid model: sleep to the bound's wall time (wake on a signal, the 200-us re-check and the bound itself) */
    const int64_t wend = t0 + ew_s2hns(e, Db - b > 0 ? Db - b : 0) + ew_bus2hns(e, e->wall_pad_us);
    for (;;) {
      const int64_t now = ew_mono_ns();
      b = c6_board_est_l(e, now, &v);
      if (b > Db || now >= wend) break;
      if (v != 1) { /* the model went invalid while sleeping: the last valid one finishes the wait */
        const int64_t te = c->lv_ns + ew_s2hns(e, Db - c->lv_b);
        if (now >= te) break;
        struct timespec ts = {.tv_sec = te / 1000000000, .tv_nsec = te % 1000000000};
        pthread_cond_timedwait(&e->cv, &e->mu, &ts);
        continue;
      }
      ew_nap_l(e, wend, Db);
    }
  } else if (v == 2) {
    const int64_t te = c->lv_ns + ew_s2hns(e, Db - c->lv_b);
    while (ew_mono_ns() < te) {
      struct timespec ts = {.tv_sec = te / 1000000000, .tv_nsec = te % 1000000000};
      pthread_cond_timedwait(&e->cv, &e->mu, &ts);
    }
  }
  const int64_t tn = ew_mono_ns();
  int v2;
  const int64_t bn = c6_board_est_l(e, tn, &v2);
  ew_slot_set(e, sfn, slot, EW_CLS_PACED, -1, hT);
  pthread_mutex_unlock(&e->mu);
  pthread_mutex_lock(&c->mu);
  c->k.paced++;
  if (v == 2) c->k.paced_lastmodel++;
  if (v == 0) c->k.paced_noclk++;
  const uint64_t w = (uint64_t)((tn - t0) / 1000);
  if (w > c->k.paced_wait_max_us) c->k.paced_wait_max_us = w;
  if (v2) {
    const int64_t ah = ew_s2bus(e, hT - bn);
    if (ah > c->k.ahead_max_us) {
      c->k.ahead_max_us = ah;
      c->k.ahead_at_sfn = sfn;
      c->k.ahead_at_slot = slot;
    }
  }
  pthread_mutex_unlock(&c->mu);
  return v;
}
/* any read's return (early / RE-only / paced): the "ahead" line */
static void c6_ahead_note(int sfn, int slot, int64_t hT)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->on))
    return;
  int v;
  const int64_t b = c6_board_est(&v);
  if (!v)
    return;
  const int64_t ah = ew_s2bus(&g_ew, hT - b);
  pthread_mutex_lock(&c->mu);
  if (ah > c->k.ahead_max_us) {
    c->k.ahead_max_us = ah;
    c->k.ahead_at_sfn = sfn;
    c->k.ahead_at_slot = slot;
  }
  pthread_mutex_unlock(&c->mu);
}
/* device: rfsoc_read's RE-only branch, a hinted slot: 1 = handled here (no RE wait) */
static int c6_dev_read(rfsoc_t *r)
{
  if (!atomic_load(&g_c6.on))
    return 0;
  re_t *q = &r->re;
  if (c6_expect(q->h_frame, q->h_slot, q->h_slot_start, 1) == C6E_YES)
    return 0;
  if (ew_read_dev(r)) { /* EARLY: the tick came, no RE wait anyway */
    c6_ahead_note(q->h_frame, q->h_slot, q->h_slot_start);
    return 1;
  }
  c6_paced(q->h_frame, q->h_slot, q->h_slot_start);
  return 1;
}

/* ------------------------------------------------------------------ exports */
#define C6_API __attribute__((visibility("default")))
/* on: the module judges (bit 32 in authority); shadow: virtual mask vmask (counting only) */
C6_API void ue_fab_tp_c6_on(int on, int shadow, uint64_t vmask)
{
  c6_t *c = &g_c6;
  c6_init();
  pthread_mutex_lock(&c->mu);
  if (on && !atomic_load(&c->on)) { /* a new session of the module: the board's state is all-ones until we write */
    c->n = 0;
    c->w[c->n++] = (c6_w_t){.mask = (1ull << 40) - 1, .stamp = INT64_MIN, .conf_b = INT64_MIN, .conf = C6F_BASE};
    c->sq_have = 0;
  }
  c->vmask = vmask & ((1ull << 40) - 1);
  atomic_store(&c->shadow, !!shadow);
  atomic_store(&c->on, !!on);
  pthread_mutex_unlock(&c->mu);
}
C6_API int ue_fab_tp_c6_hostmask(uint64_t m) { return c6_write(m); }
/* the grid-start mask for the next ALIGN (0 = none); the RE state (0 OFF, 1 ALIGN, 2 ON, 3 RE-only; the ext backend: 3);
  the ext backend's ALIGN (chain sim) */
C6_API void ue_fab_tp_c6_early(int on) { c6_init(); atomic_store(&g_c6.early, !!on); }
C6_API void ue_fab_tp_c6_gridmask(uint64_t m) { atomic_store(&g_c6.gm, m & ((1ull << 40) - 1)); }
C6_API int ue_fab_tp_c6_re_state(void) { return g_r ? g_r->re.state : RE_ST_S2; }
C6_API void ue_fab_tp_c6_ext_align(void) { c6e_align(); }
/* hmask_o read back twice and the reply's CLOCK_MONOTONIC time: 1 = the newest write confirmed, 0 = an older write
   confirmed (the newest still in transit), -1 = the reads show none of the writes after the base (the newest is lost:
   re-send), -2 = the two reads differ (no judgement) */
static int c6_readback2(uint64_t a, uint64_t b, int64_t t_reply_ns, int64_t t_send_ns);
C6_API int ue_fab_tp_c6_readback(uint64_t a, uint64_t b, int64_t t_reply_ns) { return c6_readback2(a, b, t_reply_ns, t_reply_ns); }
/* the confirmation time stays the reply's (conservative) */
C6_API int ue_fab_tp_c6_readback2(uint64_t a, uint64_t b, int64_t t_reply_ns, int64_t t_send_ns) { return c6_readback2(a, b, t_reply_ns, t_send_ns); }
static int c6_readback2(uint64_t a, uint64_t b, int64_t t_reply_ns, int64_t t_send_ns)
{
  c6_t *c = &g_c6;
  c6_init();
  if (a != b) {
    pthread_mutex_lock(&c->mu);
    c->k.rb_mismatch++;
    pthread_mutex_unlock(&c->mu);
    return -2;
  }
  ew_t *e = &g_ew;
  ew_init();
  pthread_mutex_lock(&e->mu);
  int v;
  const int64_t br = c6_board_est_l(e, t_reply_ns, &v), bs = c6_board_est_l(e, t_send_ns, &v);
  pthread_mutex_unlock(&e->mu);
  a &= (1ull << 40) - 1;
  pthread_mutex_lock(&c->mu);
  int hit = -1;
  for (int i = c->n - 1; i >= 0; i--)
    if (c->w[i].mask == a && (c->w[i].stamp == INT64_MIN || c->w[i].stamp <= br)) { hit = i; break; }
  int rc;
  if (hit < 0) {
    rc = -1;
    c->k.rb_lost++;
  } else {
    if (!c->w[hit].conf || c->w[hit].conf_b > br) {
      if (!c->w[hit].conf) c->k.confirmed_rb++;
      c->w[hit].conf = c->w[hit].conf ? c->w[hit].conf : C6F_READBACK;
      /* in force from the first slot that starts after the read, or after stamp + D_apply if that is earlier (the
         board takes a write at the first slot start after it arrives; D_apply bounds the transit) */
      const int64_t ap = c->w[hit].stamp == INT64_MIN ? INT64_MIN : c->w[hit].stamp + c6_apply_s();
      c->w[hit].conf_b = ap < br ? ap : br;
    }
    rc = hit == c->n - 1 ? 1 : 0;
    /* the newest write is older than apply + 2 ms and still not what the board has -> lost */
    if (rc == 0 && c->w[c->n - 1].stamp != INT64_MIN && bs - c->w[c->n - 1].stamp > c6_apply_s() + (int64_t)(2e-3 * e->fsb)) {
      rc = -1;
      c->k.rb_lost++;
    }
    c6_prune_l(c, br);
  }
  pthread_mutex_unlock(&c->mu);
  return rc;
}
C6_API int ue_fab_tp_c6_expect(int sfn, int slot)
{
  int64_t T = 0;
  const int h = c6_slot_T(sfn, slot, &T);
  return c6_expect(sfn, slot, T, h);
}
C6_API int ue_fab_tp_c6_expect_T(int sfn, int slot, int64_t T) { return c6_expect(sfn, slot, T, 1); }
/* the newest write: its mask, 1 = confirmed (known in force), 0 = in transit */
C6_API int ue_fab_tp_c6_newest(uint64_t *m)
{
  c6_t *c = &g_c6;
  c6_init();
  pthread_mutex_lock(&c->mu);
  if (m) *m = c->w[c->n - 1].mask;
  const int cf = c->w[c->n - 1].conf != 0;
  pthread_mutex_unlock(&c->mu);
  return cf;
}
C6_API int ue_fab_tp_c6_class(int cls)
{
  const int o = t_c6_cls;
  t_c6_cls = cls;
  return o;
}
C6_API int ue_fab_tp_c6_take_cause(void) { return atomic_exchange(&g_c6.cause, 0); }
C6_API void ue_fab_tp_c6_counters(c6p_cnt_t *o)
{
  c6_init();
  pthread_mutex_lock(&g_c6.mu);
  *o = g_c6.k;
  pthread_mutex_unlock(&g_c6.mu);
}
/* the K_c6 event count (monotonic): zf_masked + zf_gap (every class) + mask_mismatch */
C6_API uint64_t ue_fab_tp_c6_events(void)
{
  c6p_cnt_t k;
  ue_fab_tp_c6_counters(&k);
  uint64_t s = k.mask_mismatch;
  for (int i = 0; i < C6C_N; i++)
    s += k.zf_masked[i] + k.zf_gap[i];
  return s;
}
C6_API int ue_fab_tp_c6_read_paced(int sfn, int slot, int64_t hT) { return c6_paced(sfn, slot, hT); }
C6_API void ue_fab_tp_c6_ahead(int sfn, int slot, int64_t hT) { c6_ahead_note(sfn, slot, hT); }
/* chain sim (ext backend): one mark of a slot's REs reached the host: its seq (28 per slot, numbered before the mask as
   ue_fft does), GAP_BEFORE, the slot's T; the first mark of a slot is its "first packet" */
C6_API void ue_fab_tp_c6_ext_mark(int sfn, int slot, uint32_t seq, int p, int gap, int64_t T, int first)
{
  c6_t *c = &g_c6;
  if (!atomic_load(&c->on))
    return;
  pthread_mutex_lock(&c->mu);
  c->k.ext_marks++;
  pthread_mutex_unlock(&c->mu);
  c6_seq(seq, (sfn & 1023) * 20 + slot, p, T, gap, ew_slot_len(&g_ew));
  if (first)
    c6_slot_seen(sfn, slot, T);
}
/* chain sim / tests: the plugin-side disarm and the defaults writer, as the device calls them */
C6_API void ue_fab_tp_c6_plugin_event(int cause)
{
  if (cause & (C6P_DEFAULTS | C6P_START)) {
    int v;
    c6_defaults_written(c6_board_est(&v), !!(cause & C6P_START));
  } else
    c6_plugin_disarm(cause);
}
C6_API int ue_fab_tp_c6_set(const char *name, int v)
{
  c6_t *c = &g_c6;
  c6_init();
  struct { const char *n; int *p; } t[] = {{"c6_apply_us", &c->apply_us}, {"c6_age_frames", &c->age_frames},
                                          {"c6_seq_check", &c->seq_on}, {"c6_rb_resend_ms", &c->rb_resend_ms}};
  for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++)
    if (!strcmp(t[i].n, name)) {
      pthread_mutex_lock(&c->mu);
      *t[i].p = v;
      pthread_mutex_unlock(&c->mu);
      return 0;
    }
  return -1;
}
C6_API int ue_fab_tp_c6_summary(char *out, int n)
{
  c6p_cnt_t k;
  ue_fab_tp_c6_counters(&k);
  static const char *cn[C6C_N] = {"other", "ssb", "pdcch_fb", "pdcch_aud", "pdsch_sw", "csi_fb", "csi_aud", "trs"};
  uint64_t m;
  const int cf = ue_fab_tp_c6_newest(&m);
  int w = snprintf(out, n,
                   "c6p_on=%d c6p_shadow=%d hostmask=%#012llx%s writes=%lu write_err=%lu resends=%lu conf_rb=%lu conf_pat=%lu rb_mismatch=%lu"
                   " rb_lost=%lu re_unexpected=%lu re_gap_mask=%lu mask_mismatch=%lu seq_ok=%lu seq_gap=%lu seq_maybe=%lu frame_neg_miss=%lu"
                   " age_miss=%lu age_miss_mask=%lu paced=%lu paced_lastmodel=%lu paced_noclk=%lu paced_wait_max_us=%lu ahead_max_us=%ld(%ld.%ld)"
                   " host_pkts=%lu host_bytes=%lu plug_disarm=%lu/%lu/%lu/%lu/%lu apply_us=%d zf_late=%lu",
                   atomic_load(&g_c6.on), atomic_load(&g_c6.shadow), (unsigned long long)m, cf ? "" : "(transit)",
                   (unsigned long)k.writes, (unsigned long)k.write_err, (unsigned long)k.resends, (unsigned long)k.confirmed_rb,
                   (unsigned long)k.confirmed_pat, (unsigned long)k.rb_mismatch, (unsigned long)k.rb_lost,
                   (unsigned long)k.re_unexpected, (unsigned long)k.re_gap_mask, (unsigned long)k.mask_mismatch,
                   (unsigned long)k.seq_ok_jumps, (unsigned long)k.seq_gapflag_skip, (unsigned long)k.seq_maybe,
                   (unsigned long)k.frame_neg_miss, (unsigned long)k.age_miss, (unsigned long)k.age_miss_mask, (unsigned long)k.paced,
                   (unsigned long)k.paced_lastmodel, (unsigned long)k.paced_noclk, (unsigned long)k.paced_wait_max_us,
                   (long)k.ahead_max_us, (long)k.ahead_at_sfn, (long)k.ahead_at_slot, (unsigned long)k.host_pkts,
                   (unsigned long)k.host_bytes, (unsigned long)k.plug_disarm[0], (unsigned long)k.plug_disarm[1],
                   (unsigned long)k.plug_disarm[2], (unsigned long)k.plug_disarm[3], (unsigned long)k.plug_disarm[4], g_c6.apply_us,
                   (unsigned long)k.zf_late);
  if (atomic_load(&g_c6.early) && w < n) { /* only with the switch on */
    pthread_mutex_lock(&g_c6.mu);
    w += snprintf(out + w, n - w, " c6pe=on gm_writes=%lu gm_none=%lu sh_skip=%lu sh_wait=%lu sh_fft=%lu s2_bit=%lu/%lu/%lu",
                  (unsigned long)g_c6.e_gm_writes, (unsigned long)g_c6.e_gm_none, (unsigned long)g_c6.e_sh_skip,
                  (unsigned long)g_c6.e_sh_wait, (unsigned long)g_c6.e_sh_fft, (unsigned long)g_c6.e_s2_yes, (unsigned long)g_c6.e_s2_maybe, (unsigned long)g_c6.e_s2_no);
    pthread_mutex_unlock(&g_c6.mu);
  }
  const char *tn[4] = {"zf_masked", "zf_maybe", "zf_gap", "would_miss"};
  const uint64_t *tv[4] = {k.zf_masked, k.zf_maybe, k.zf_gap, k.would_miss};
  for (int t = 0; t < 4 && w < n; t++) {
    w += snprintf(out + w, n - w, " %s=", tn[t]);
    for (int i = 0; i < C6C_N && w < n; i++)
      w += snprintf(out + w, n - w, "%s%s:%lu", i ? "," : "", cn[i], (unsigned long)tv[t][i]);
  }
  return w < n ? w : n - 1;
}
/* the plugin's RE state is RE-only; the ext backend (chain sim) has no device: 1 */
C6_API int ue_fab_tp_c6_s2(void) { return g_r ? g_r->re.state == RE_ST_S2 : 1; }
/* chain sim (ext backend): the STATUS stand-in - a clock input only (no RE table entry): the device's STATUS packets do not
   pass the host mask, so with C6 armed the ext clock must not depend on RE marks (1 slot in 40 would leave it invalid) */
C6_API void ue_fab_tp_c6_ext_clk(int64_t b_emit, int64_t krx)
{
  ew_t *e = &g_ew;
  if (!e->ext)
    return;
  pthread_mutex_lock(&e->mu);
  const int64_t off = krx - (int64_t)((double)b_emit * 1e9 / e->fsh);
  if (!e->clk_have) { e->off_cur = e->off_prev = off; e->off_win_t0 = krx; e->clk_have = 1; }
  if (krx - e->off_win_t0 > ew_bus2hns(e, 1000000)) { e->off_prev = e->off_cur; e->off_cur = off; e->off_win_t0 = krx; }
  if (off < e->off_cur) e->off_cur = off;
  e->last_mark_ns = krx;
  e->last_emit_b = b_emit;
  ew_kick_l(e);
  pthread_mutex_unlock(&e->mu);
}
