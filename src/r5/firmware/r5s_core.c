/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5s_core.c: R5: reads the fabric's records and builds the PDSCH job of every DCI.
 */
#include <string.h>
#include "r5s_core.h"
#ifdef R5S_DMIR
#include "r5s4_dmir.h"
#endif
#ifdef R5S_ULF /* UL grant first (r5s6_ul2.c r5s9_group_begin / r5s9_serve) */
int r5s9_group_begin(uint64_t t_seen);
void r5s9_serve(uint64_t T, int have_T, int mode);
#endif
#ifdef R5S_UL1 /* the UL-1 shadow (fw/ue_r5_s5.c -> r5s5_ul.c in the OCM), after the group's whole DL part */
void r5s5_core_group(uint32_t abs, int sfn, int sl, const r5c_dci_in_t *din, int nd, uint32_t mode, uint64_t T, int have_T);
#endif

const char *const r5s_k_names[R5S_K_N] = {R5S_K_NAMES};

#define RING_SLOT_B 8192u
#define RING_DESC_B 16u
#define DF_DROP_BEFORE 1u
#define DF_NOT_IN_A 4u
#define T_DCI_REC 0x15u
#define T_SLOT_TICK 0x1Au
#define UQ1_OFF 42u
#define UQ1_HDR 38u
#define PL_OFF (UQ1_OFF + UQ1_HDR) /* 80: payload of the UQ1 packet */
#define FR_MAX (PL_OFF + 4u * R5S_ACC_W)

static inline void kinc(r5s_t *s, int k) { s->st.k[k]++; }

static uint32_t fnv(uint32_t h, const void *p, uint32_t n)
{
  const uint8_t *b = (const uint8_t *)p;
  for (uint32_t i = 0; i < n; i++)
    h = (h ^ b[i]) * 16777619u;
  return h;
}

void r5s_init(r5s_t *s, const r5s_plat_t *p, void *shm, uint32_t sc_freq, int sim)
{
  memset(s, 0, sizeof(*s));
  s->p = p;
  s->shm = (uint8_t *)shm;
  r5c_shm_format(shm, R5S_FW_ID);
  memset(s->shm + R5S_PAGE_OFF, 0, R5S_SHM_BYTES - R5S_PAGE_OFF);
  s->ctl = (r5c_ctl_t *)shm;
  s->pg = (r5s_page_t *)(s->shm + R5S_PAGE_OFF);
  r5mb_rx_attach(&s->ctl_rx, s->shm + R5C_OFF_CTL_A2R);
  r5mb_tx_attach(&s->shd_tx, s->shm + R5C_OFF_SHD_R2A);
  for (int i = 0; i < R5S_NLAT; i++)
    r5mb_lat_init(&s->st.lat[i]);
  s->st.version = R5S_VERSION;
  s->hash = 2166136261u;
  r5s_page_t *g = s->pg;
  g->version = R5S_VERSION, g->page_bytes = R5S_SHM_BYTES - R5S_PAGE_OFF, g->stat_off = R5S_STAT_OFF;
  g->stat_bytes = R5S_STAT_BYTES, g->fw_caps = 3 /* OBSERVE | SHADOW */, g->sc_freq = sc_freq, g->sim = (uint32_t)sim;
  R5MB_WMB();
  g->magic = R5S_MAGIC;
  R5MB_WMB();
  r5s_export(s);
}

void r5s_strobe_isr(r5s_t *s, uint64_t t)
{
  const uint32_t p = s->sq_p;
  if (p - s->sq_c >= R5S_SQ) {   /* the main loop is > 16 strobes behind: dropped (counted by the gap in the slot map) */
    return;
  }
  s->sq_lo[p % R5S_SQ] = (uint32_t)t, s->sq_hi[p % R5S_SQ] = (uint32_t)(t >> 32);
  R5MB_WMB();
  s->sq_p = p + 1;
}

/* ------------------------------------------------------------------ the slot map (SLOT_TICK -> strobe -> T(n)) */
static uint32_t unwrap(r5s_t *s, uint32_t a20)
{
  if (!s->have_abs) {
    s->have_abs = 1, s->abs_last = a20;
    return a20;
  }
  int32_t d = (int32_t)((a20 + 20480u - s->abs_last % 20480u) % 20480u);
  if (d >= 10240)
    d -= 20480;
  const uint32_t a = s->abs_last + (uint32_t)d;
  if (d > 0)
    s->abs_last = a;
  return a;
}

static void strobe_map(r5s_t *s, uint64_t t)
{
  kinc(s, R5S_K_STROBES);
  if (s->have_prev_strobe) {
    const uint64_t d = t - s->prev_strobe_t, dev = d > 50000u ? d - 50000u : 50000u - d;
    r5mb_lat_add(&s->st.lat[R5S_L_STROBE], 0, dev);
  }
  s->have_prev_strobe = 1, s->prev_strobe_t = t;
  uint32_t abs = 0;
  int ok = 0;
  if (s->have_tick && !s->tick_used && t >= s->tick_t && t - s->tick_t < 45000u) { /* the tick of this slot (sent ~250 us early) */
    abs = s->tick_abs, s->tick_used = 1, ok = 1;
    r5mb_lat_add(&s->st.lat[R5S_L_TICK_LEAD], s->tick_t, t);
    if (s->have_sabs && abs != s->sabs + 1u)
      kinc(s, R5S_K_TICK_JUMP);
  } else if (s->have_sabs) {
    abs = s->sabs + 1u, ok = 1;
    kinc(s, R5S_K_STROBE_NOTICK);
  } else
    kinc(s, R5S_K_STROBE_UNMAPPED);
  if (!ok)
    return;
  s->sabs = abs, s->have_sabs = 1;
  s->T[abs % R5S_TT].abs = abs, s->T[abs % R5S_TT].t = t, s->T[abs % R5S_TT].valid = 1;
  s->T[abs % R5S_TT].tpl_tick = s->tick_abs == abs ? s->tick_tpl : 0;
  s->ctl->r5_abs = abs;
#ifdef R5S_HOOKS
  if (s->hk && s->hk->slot)
    s->hk->slot(s->hk->ctx, abs, t);
#endif
}

static void strobes_drain(r5s_t *s)
{
  while (s->sq_c != s->sq_p) {
    R5MB_RMB();
    const uint32_t c = s->sq_c;
    const uint64_t t = r5s_u64(s->sq_lo[c % R5S_SQ], s->sq_hi[c % R5S_SQ]);
    s->sq_c = c + 1;
    strobe_map(s, t);
  }
}

/* ------------------------------------------------------------------ CTL messages, mode, stop */
static int cfg_apply(const r5c_dlcfg_t *c)
{
  const int rc = r5c_dci_apply_cfg(c);
  if (!rc)
    (void)r5c_rect_cell(c); /* no cell = the chain's verdict 102, as the glue */
  return rc;
}

static void ringr_setup(r5s_t *s, const r5s_ringr_cfg_t *rc)
{
  kinc(s, R5S_K_RINGR_CFG);
  s->ring_ok = 0, s->pg->ring_state = R5S_RS_BADCFG;
  const uint32_t n = rc->n_log2 >= 4 && rc->n_log2 <= 12 ? 1u << rc->n_log2 : 0;
  if (!n || (rc->slots_pa & 0xFFFu) || (rc->desc_pa & 0xFFFu) || rc->slots_pa >= 0x80000000u || rc->desc_pa >= 0x80000000u) {
    kinc(s, R5S_K_RINGR_BAD);
    return;
  }
  const uint32_t dlen = n * RING_DESC_B < 4096u ? 4096u : n * RING_DESC_B;
  s->rr_slots = s->p->map(rc->slots_pa, n * RING_SLOT_B, 0);
  s->rr_desc = s->p->map(rc->desc_pa, dlen, 1);
  if (!s->rr_slots || !s->rr_desc) {
    kinc(s, R5S_K_RINGR_BAD);
    return;
  }
  s->rcfg = *rc;
  s->rr_n = n, s->c = rc->c0, s->seq_prev = rc->seq_prev, s->have_seq = rc->have_seq != 0;
  s->nacc = 0, s->acc_over = 0;
  s->pg->r5_cons = s->c;
  s->pg->r5_seq = s->seq_prev;
  s->first = 1;
  s->ring_ok = 1, s->pg->ring_state = R5S_RS_OK;
}

static void ctl_drain(r5s_t *s)
{
  for (int i = 0; i < 64; i++) {
    r5mb_msg_hdr_t h;
    uint32_t pl[16];
    const int n = r5mb_rx_take(&s->ctl_rx, &h, pl, sizeof(pl));
    if (n == -1)
      break;
    if (n == -2) {
      kinc(s, R5S_K_CTL_BAD);
      s->cfg.n_bad_box++;
      continue;
    }
    if (h.type == R5S_T_RINGR && n == (int)sizeof(r5s_ringr_cfg_t))
      ringr_setup(s, (const r5s_ringr_cfg_t *)pl);
    else if (h.type == R5C_T_CELLCFG || h.type == R5C_T_CFG_ACTIVE)
      (void)r5c_cfg_msg(&s->cfg, h.type, pl, n);
    else
      kinc(s, R5S_K_CTL_BAD);
  }
  s->st.lat[R5S_L_CTL] = s->ctl_rx.lat;
}

static void mode_check(r5s_t *s)
{
  r5s_page_t *g = s->pg;
  if (g->stop_req == R5S_STOP && g->ack != R5S_ACK_STOPPED) {
    s->mode = R5C_MODE_OFF;
    s->ctl->cur_mode = R5C_MODE_OFF;
    if (s->p->quiesce)
      s->p->quiesce();
    r5s_export(s);
    R5MB_WMB();
    g->ack = R5S_ACK_STOPPED;
    return;
  }
  const uint32_t mg = s->ctl->mode_gen;
  if (mg == s->mode_gen_seen)
    return;
  R5MB_RMB();
  uint32_t want = s->ctl->want_mode;
  if (want > R5C_MODE_SHADOW) /* this core never goes to AUTH (no PL access, no authority) */
    want = R5C_MODE_SHADOW;
  if (want != R5C_MODE_OFF && !s->ring_ok)
    want = R5C_MODE_OFF;
  if (g->ack == R5S_ACK_STOPPED)
    want = R5C_MODE_OFF;
  if (want != s->mode)
    kinc(s, R5S_K_MODE_CHANGES);
  s->mode = want;
  s->ctl->cur_mode = want;
  R5MB_WMB();
  s->ctl->mode_gen_ack = mg;
  s->mode_gen_seen = mg;
}

/* ------------------------------------------------------------------ one DCI group -> job */
static void group_done(r5s_t *s, uint64_t t_seen, uint64_t tpl)
{
  static r5c_dci_in_t din[10];
  static r5c_pdu_t po;
  static r5c_job_out_t jo;
  static r5s_shd_t sh;
  kinc(s, R5S_K_GROUPS);
  int sfn = -1, sl = -1, fl = 0;
  uint32_t jid = 0;
  const int nd = r5c_dci_from_record(s->acc, s->nacc, din, 10, &sfn, &sl, &jid, &fl);
#ifdef R5S_DMIR
  const int nacc_dm = s->nacc;
#endif
  s->nacc = 0;
  if (nd < 0 || sfn < 0 || sl < 0 || sl >= 20) {
    kinc(s, R5S_K_GROUP_BAD);
    return;
  }
  s->st.k[R5S_K_DCIS] += (uint32_t)nd;
  const uint32_t a20 = (uint32_t)sfn * 20u + (uint32_t)sl, abs = unwrap(s, a20);
#ifdef R5S_DMIR
  r5s4_dmir_put(a20, abs, s->acc, nacc_dm, t_seen); /* the raw group, as early as the R5 has it */
#endif
  const uint32_t g = r5c_cfg_tick(&s->cfg, abs, cfg_apply);
  if (g)
    s->cfg_gen = g, kinc(s, R5S_K_CFG_APPLIED);
  int have_T = s->T[abs % R5S_TT].valid && s->T[abs % R5S_TT].abs == abs;
  const uint64_t T = have_T ? s->T[abs % R5S_TT].t : 0;
  if (have_T)
    r5mb_lat_add(&s->st.lat[R5S_L_DCI], T, t_seen);
  else
    kinc(s, R5S_K_DCI_NO_T);
  if (have_T && s->T[abs % R5S_TT].tpl_tick && tpl)
    r5mb_lat_add(&s->st.lat[R5S_L_FAB], s->T[abs % R5S_TT].tpl_tick, tpl);
  int got = -1, last_rc = R5C_DCI_NOT_MINE;
#ifdef R5S_HOOKS
  if (s->hk && s->hk->group_begin)
    s->hk->group_begin(s->hk->ctx, abs);
#endif
  for (int i = 0; i < nd && got < 0; i++) {
    r5c_dci_res_t res;
    last_rc = r5c_dci_dl(&din[i], sfn, sl, &po, &res);
    kinc(s, R5S_K_RC_OK + (last_rc >= 0 && last_rc <= 5 ? last_rc : 5));
#ifdef R5S_HOOKS
    if (s->hk && s->hk->dci)
      s->hk->dci(s->hk->ctx, abs, sfn, sl, last_rc, (int)res.refuse, &po);
#endif
    if (last_rc == R5C_DCI_OK)
      got = i;
  }
#if defined(R5S_UL1) && defined(R5S_ULF)
  /* the PDSCH job follows by ~T + 410 us (the A53's G5W steal bound T + 500; D_job T + 1.3 ms). */
  const int ulf = r5s9_group_begin(t_seen);
  if (ulf) {
    r5s5_core_group(abs, sfn, sl, din, nd, s->mode, T, have_T);
    r5s9_serve(T, have_T, ulf);
  }
#endif
  memset(&sh, 0, sizeof sh);
  sh.abs = abs, sh.sfn = (uint16_t)sfn, sh.slot = (uint16_t)sl, sh.cfg_gen = s->cfg_gen, sh.ndci = (uint8_t)nd;
  sh.t_seen_lo = (uint32_t)t_seen, sh.t_seen_hi = (uint32_t)(t_seen >> 32), sh.have_T = (uint8_t)have_T;
  sh.t_T_lo = (uint32_t)T, sh.t_T_hi = (uint32_t)(T >> 32);
  if (got < 0) {
    kinc(s, R5S_K_NO_OK);
    sh.verdict = -1, sh.dci_rc = (uint8_t)last_rc;
#ifdef R5S_S2
    if (s->hk && s->hk->pd_job)
      s->hk->pd_job(s->hk->ctx, a20, abs, -1, -1, 0, 0, 0, T, have_T);
#endif
  } else {
    const int ndi = (int)po.cw[0].new_data_indicator;
#ifdef R5S_S2
    const uint32_t hdl = s->hk && s->hk->pd_handle ? s->hk->pd_handle(s->hk->ctx, a20) : 0u; /* the R5's tag (the compare masks it) */
#else
    const uint32_t hdl = 0u;
#endif
    const int v = r5c_pdsch_chain(&po, 0 /* C-RNTI */, (int)po.harq_process_nbr, ndi, din[got].rnti, hdl /* handle: the R5 has no
                                  A53 tag; the compare masks it */, sfn, sl, abs, &jo, 0);
#ifdef R5S_S2
    if (s->hk && s->hk->pd_job)
      s->hk->pd_job(s->hk->ctx, a20, abs, got, v, &jo, ndi, (int)po.harq_process_nbr, T, have_T);
#endif
    const uint64_t tb = s->p->now();
    kinc(s, R5S_K_JOBS);
    kinc(s, v == 0 ? R5S_K_V_SEND : v > 0 && v < 8 ? R5S_K_V_U5 : v == 101 ? R5S_K_V_BAD : v == 102 ? R5S_K_V_NOCELL : R5S_K_V_OTHER);
    r5mb_lat_add(&s->st.lat[R5S_L_BUILD], t_seen, tb);
    if (have_T) {
      r5mb_lat_add(&s->st.lat[R5S_L_READY], T, tb);
      r5mb_lat_add(&s->st.lat[R5S_L_SLACK], tb, T + R5S_D_JOB_TICKS);
      if (tb > T + R5S_D_JOB_TICKS)
        kinc(s, R5S_K_LATE);
      const int64_t sl_t = (int64_t)(T + R5S_D_JOB_TICKS) - (int64_t)tb;
      sh.slack_us = (int32_t)(sl_t / (int64_t)R5MB_TICKS_PER_US);
    }
    sh.rnti = din[got].rnti, sh.pid = (uint8_t)po.harq_process_nbr, sh.ndi = (uint8_t)ndi;
    sh.verdict = v, sh.tbs = jo.tbs, sh.nw = (uint8_t)(v == 101 || v == 102 ? 0 : R5C_PDSCH_W);
    sh.t_built_lo = (uint32_t)tb, sh.t_built_hi = (uint32_t)(tb >> 32);
    if (sh.nw)
      memcpy(sh.w, jo.w, sizeof sh.w);
    uint32_t h = s->hash;
    h = fnv(h, &a20, 4), h = fnv(h, &v, 4), h = fnv(h, &jo.tbs, 4), h = fnv(h, &ndi, 4);
    if (sh.nw)
      h = fnv(h, jo.w, sizeof jo.w);
    s->hash = h;
    s->st.k[R5S_K_HASH] = h, s->st.k[R5S_K_HASH_N]++;
    s->pg->n_jobs = s->st.k[R5S_K_JOBS];
  }
  if (s->mode == R5C_MODE_SHADOW) {
    void *b = r5mb_tx_claim(&s->shd_tx);
    if (!b)
      kinc(s, R5S_K_SHADOW_FULL); /* never block the R5: the A53 counts the missing slot */
    else {
      memcpy(b, &sh, sizeof sh);
      r5mb_tx_post(&s->shd_tx, R5C_T_PDSCH_SHADOW, sizeof sh, abs);
      kinc(s, R5S_K_SHADOW_POST);
      s->pg->n_shadow = s->st.k[R5S_K_SHADOW_POST];
    }
  }
#ifdef R5S_HOOKS
  if (s->hk && s->hk->group_end)
    s->hk->group_end(s->hk->ctx, abs, sh.verdict, t_seen);
#endif
#ifdef R5S_UL1
#ifdef R5S_ULF
  if (!ulf) /* else already done before the PDSCH chain */
#endif
  r5s5_core_group(abs, sfn, sl, din, nd, s->mode, T, have_T);
#endif
}

/* ------------------------------------------------------------------ ring R: one frame */
#ifdef R5S10C_A4
void r5s10c_core_cons(uint32_t c);
#endif
static uint32_t frbuf[FR_MAX / 4 + 4];

static int ring_one(r5s_t *s)
{
  const volatile uint32_t *d = (const volatile uint32_t *)(s->rr_desc + (size_t)(s->c & (s->rr_n - 1u)) * RING_DESC_B);
  /* seq FIRST: the fabric writes the 16-B descriptor as one beat; a new seq means the whole descriptor and the frame
    (written before it, after its write responses) are in DDR */
  const uint32_t seq = d[1];
  if (s->have_seq && (int32_t)(seq - s->seq_prev) <= 0)
    return 0;                                        /* a stale descriptor of an earlier lap: nothing new */
  R5MB_RMB();
  const uint32_t d0 = d[0];
  const uint32_t len = d0 & 0xFFFFu;
  uint32_t fl = d0 >> 16;
  if (!len)
    return 0;
  const uint64_t t_seen = s->p->now();
  const uint64_t tpl = r5s_u64(d[2], d[3]);
  /* copy the headers + the UQ1 payload out of the slot (pointer lifetime; NC reads, word-wise) */
  uint32_t need = len < FR_MAX ? len : FR_MAX;
  const volatile uint32_t *src = (const volatile uint32_t *)(s->rr_slots + (size_t)(s->c & (s->rr_n - 1u)) * RING_SLOT_B);
  for (uint32_t i = 0; i < (need + 3u) / 4u; i++)
    frbuf[i] = src[i];
  R5MB_RMB();
  if (d[1] != seq || (d[0] & 0xFFFFu) != len) {      /* overwritten while read (cannot happen while cons_r = r5_cons) */
    kinc(s, R5S_K_DESC_RETRY);
    return 0;
  }
  /* the first frame after the attach: ring R ran full while nobody read it (EN_R since START): its jump is expected */
  if (s->first) {
    s->first = 0;
    if (s->have_seq && seq != s->seq_prev + 1u)
      s->st.k[R5S_K_START_LOST] += seq - s->seq_prev - 1u;
    fl &= ~DF_DROP_BEFORE;
    s->seq_prev = seq - 1u, s->have_seq = 1;
  }
  /* gap: the fabric dropped ring-R frames before this one (ring R full) */
  if ((s->have_seq && seq != s->seq_prev + 1u) || (fl & DF_DROP_BEFORE)) {
    kinc(s, R5S_K_GAPS);
    if (fl & DF_DROP_BEFORE)
      kinc(s, R5S_K_DROP_BEFORE);
    if (s->have_seq && seq != s->seq_prev + 1u)
      s->st.k[R5S_K_LOST] += seq - s->seq_prev - 1u;
    s->nacc = 0, s->acc_over = 0;
    r5c_dci_flush_harq();                            /* every HARQ pid new on its next DCI */
    kinc(s, R5S_K_HARQ_FLUSH);
#ifdef R5S_HOOKS
    if (s->hk && s->hk->gap)
      s->hk->gap(s->hk->ctx);
#endif
  }
  if (fl & DF_NOT_IN_A)
    kinc(s, R5S_K_NOT_IN_A);
  s->c++, s->seq_prev = seq, s->have_seq = 1;
  kinc(s, R5S_K_FRAMES);
  const uint8_t *b = (const uint8_t *)frbuf;
  const uint32_t ns = (uint32_t)b[UQ1_OFF + 6] | (uint32_t)b[UQ1_OFF + 7] << 8;
  const uint32_t iplen = (uint32_t)b[16] << 8 | b[17];
  const int ok = len >= PL_OFF && b[12] == 0x08 && b[13] == 0x00 && iplen + 14u == len && b[UQ1_OFF] == 0x55 &&
                 b[UQ1_OFF + 1] == 0x51 && b[UQ1_OFF + 2] == 1 && len == PL_OFF + 4u * ns;
  const uint32_t ty = b[UQ1_OFF + 3], uf = (uint32_t)b[UQ1_OFF + 4] | (uint32_t)b[UQ1_OFF + 5] << 8;
  if (!ok)
    kinc(s, R5S_K_BAD_FRAME);
  else if (ty == T_SLOT_TICK) {
    kinc(s, R5S_K_TICKS);
    if (ns >= 16) {
      const uint32_t w4 = frbuf[PL_OFF / 4 + 4];
      const uint32_t sfn = w4 & 0x3FFu, sl = (w4 >> 10) & 31u;
      if (sl < 20) {
        s->have_tick = 1, s->tick_used = 0, s->tick_abs = unwrap(s, sfn * 20u + sl), s->tick_t = t_seen, s->tick_tpl = tpl;
        const uint32_t g = r5c_cfg_tick(&s->cfg, s->tick_abs, cfg_apply);
        if (g)
          s->cfg_gen = g, kinc(s, R5S_K_CFG_APPLIED);
#ifdef R5S_HOOKS
        if (s->hk && s->hk->tick)
          s->hk->tick(s->hk->ctx, s->tick_abs);
#endif
      } else
        kinc(s, R5S_K_BAD_FRAME);
    }
  } else if (ty == T_DCI_REC) {
    kinc(s, R5S_K_DCI_PKTS);
    if (uf & 1u)
      s->nacc = 0, s->acc_over = 0;
    for (uint32_t i = 0; i < ns; i++) {
      if (s->nacc >= R5S_ACC_W) {
        s->acc_over = 1, s->nacc = 0;
        kinc(s, R5S_K_GROUP_OVF);
        break;
      }
      s->acc[s->nacc++] = frbuf[PL_OFF / 4 + i];
    }
    if (s->nacc >= 8 && (s->nacc - 8) % 16 == 0 && (s->acc[s->nacc - 8] >> 24) == 0x51)
      group_done(s, t_seen, tpl);
  } else
    kinc(s, R5S_K_OTHER_TYPE);
  /* free the slot: the A53 agent copies r5_cons into ue_ringw.cons_r */
  s->pg->r5_seq = seq;
  R5MB_WMB();
  s->pg->r5_cons = s->c;
  s->pg->frames = s->st.k[R5S_K_FRAMES];
#ifdef R5S10C_A4
  r5s10c_core_cons(s->c);
#endif
  return 1;
}

void r5s_export(r5s_t *s)
{
  s->st.cur_mode = s->mode, s->st.cfg_gen = s->cfg_gen, s->st.abs_now = s->sabs;
  s->st.k[R5S_K_CFG_REJECT] = s->cfg.n_reject;
  s->st.k[R5S_K_A53_STALE] = s->a53_stale;
  r5mb_export(s->shm + R5S_PAGE_OFF + R5S_STAT_OFF, &s->st, sizeof s->st);
}

int r5s_poll_ring(r5s_t *s, int max_frames)
{
  strobes_drain(s);
  int n = 0;
  if (s->mode != R5C_MODE_OFF && s->ring_ok)
    while (n < max_frames && ring_one(s)) {
      n++;
      strobes_drain(s);
    }
  return n;
}

int r5s_poll(r5s_t *s, int max_frames)
{
  ctl_drain(s);
  mode_check(s);
  strobes_drain(s);
  int n = 0;
  if (s->mode != R5C_MODE_OFF && s->ring_ok) {
    while (n < max_frames && ring_one(s)) {
      n++;
      strobes_drain(s);
    }
    if ((uint32_t)n > s->st.k[R5S_K_BURST_MAX])
      s->st.k[R5S_K_BURST_MAX] = (uint32_t)n;
  }
  /* visibility stamp A53 -> R5 (t first, seq last on the A53 side) */
  const uint32_t vs = s->pg->vis_a2r_seq;
  if (vs != s->vis_seq) {
    R5MB_RMB();
    const uint64_t t = r5s_u64(s->pg->vis_a2r_t_lo, s->pg->vis_a2r_t_hi), now = s->p->now();
    s->vis_seq = vs;
    r5mb_lat_add(&s->st.lat[R5S_L_VIS_A2R], t, now);
    kinc(s, R5S_K_VIS_N);
    s->pg->vis_seq_echo = vs;
  }
  if ((++s->polls & 0x3Fu) == 0) {
    const uint64_t now = s->p->now();
    s->pg->hb = s->pg->hb + 1;
    s->ctl->r5_hb = s->ctl->r5_hb + 1;
    s->ctl->r5_t_lo = (uint32_t)now, s->ctl->r5_t_hi = (uint32_t)(now >> 32);
    /* the R5's own stamp for the R5 -> A53 direction */
    s->pg->vis_r2a_t_lo = (uint32_t)now, s->pg->vis_r2a_t_hi = (uint32_t)(now >> 32);
    R5MB_WMB();
    s->pg->vis_r2a_seq = s->pg->vis_r2a_seq + 1;
    const uint32_t hb = s->ctl->a53_hb;
    if (hb != s->last_a53_hb)
      s->last_a53_hb = hb, s->last_a53_t = now;
    else if (s->last_a53_t && now - s->last_a53_t > 1000000u) /* 10 ms without the agent's heartbeat */
      s->a53_stale++, s->last_a53_t = now;
    if (now - s->last_export >= 1000000u) {          /* every 10 ms */
      s->last_export = now;
      r5s_export(s);
    }
  }
  return n;
}
