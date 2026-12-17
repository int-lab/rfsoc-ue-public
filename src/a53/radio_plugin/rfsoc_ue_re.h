/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_re.h: Plugin part for downlink resource elements.
 */
/* rfsoc_ue_re.h - resource-element (RE) path of librfsoc_ue.so 1.1, part 1: types, REG_WRITE sender, table upload,
 * RE_DL ring, slot hint / grid state machine. Included by rfsoc_ue_lib.c (needs rfsoc_t, plog, ctl_cmd, board_now). */
#define RE_ST_OFF 0   /* behaviour: IQ only */
#define RE_ST_ALIGN 1 /* ALIGN + STREAM sent, the grid starts at frame align_frame */
#define RE_ST_ON 2    /* shadow: IQ and RE both flow */
#define RE_ST_S2 3    /* RE only: IQ off, reads are paced by RE arrival */
/* CLOCK_MONOTONIC ns of the latest entry into the RE-only state (0 = not entered since start / resync); the EARLY watchdog's settle */
static _Atomic int64_t g_re_s2_t0_ns;

static rfsoc_t *g_r; /* the one device instance (the API below is called by OAI's ue_re.c through dlsym) */

static void re_reg_write(rfsoc_t *r, uint16_t id, uint64_t arg0, uint64_t arg1)
{
  struct __attribute__((packed)) {
    uq1_hdr_t h;
    uq1_reg_t g;
  } p;
  memset(&p, 0, sizeof p);
  p.h.magic = UQ1_MAGIC;
  p.h.version = UQ1_VERSION;
  p.h.type = UQ1_T_REG_WRITE;
  p.g.n = 1;
  p.g.id = id;
  p.g.arg0 = arg0;
  p.g.arg1 = arg1;
  pthread_mutex_lock(&r->re.send_mtx); /* never between the two packets of an RE_UL symbol */
  p.h.seq = r->re.reg_seq++;
  p.g.wseq = ++r->re.wseq;
  if (t_reg_stamp) /* the HOSTMASK write's timeline stamp = board time at sendto */
    *t_reg_stamp = board_now(r);
  if (rtp_on()) { /* config class (bounded wait <= 200 us on a full ring, then an error, counted) */
    if (rtp_send1(&p, sizeof p) < 0)
      atomic_fetch_add(&r->send_err, 1);
  } else if (sendto(r->tx_sock, &p, sizeof p, 0, (struct sockaddr *)&r->board_addr, sizeof r->board_addr) < 0)
    atomic_fetch_add(&r->send_err, 1);
  pthread_mutex_unlock(&r->re.send_mtx);
  atomic_fetch_add(&r->re.reg_sent, 1);
  if (r->re.log)
    plog("RE: REG_WRITE wseq %u id 0x%02x arg0 %" PRId64 " (0x%" PRIx64 ") arg1 0x%" PRIx64 "\n", r->re.wseq, id,
         (int64_t)arg0, arg0, arg1);
}

/* RECFG + RETAB over the control link (only while RE_EN = 0). Returns 0 when the board has the tables. */
static int re_upload(rfsoc_t *r)
{
  re_t *e = &r->re;
  if (r->ctrl_sock < 0) {
    plog("RE: no control link (no_ctrl=1): tables NOT uploaded; the board must have them from elsewhere\n");
    return -1;
  }
  char cmd[2400], rep[512];
  snprintf(cmd, sizeof cmd, "RECFG nrb=%d backoff=%d rot_rx=1 rot_tx=1", e->n_rb, e->backoff);
  if (ctl_cmd(r, cmd, rep, sizeof rep)) {
    plog("RE: ERROR %s refused: %s\n", cmd, rep);
    return -1;
  }
  plog("RE: %s -> %s\n", cmd, rep);
  char *p = strstr(rep, "fft_lat=");
  if (p)
    sscanf(p + 8, "%d,%d", &e->fft_lat[0], &e->fft_lat[1]);
  p = strstr(rep, "re_tx_min_us=");
  if (p && atoi(p + 13) > e->tx_min_us) {
    e->tx_min_us = atoi(p + 13);
    plog("RE: re_tx_min_us raised to the board's %d us\n", e->tx_min_us);
  }
  const char *names[3] = {"rot_dl", "rot_ul", "ts"};
  const int16_t *tabs[3] = {&e->rot_dl[0][0], &e->rot_ul[0][0], e->ts_tbl};
  const int lens[3] = {28, 28, e->n_re};
  for (int t = 0; t < 3; t++)
    for (int i = 0; i < lens[t]; i += 256) {
      int k = lens[t] - i < 256 ? lens[t] - i : 256;
      int n = snprintf(cmd, sizeof cmd, "RETAB %s %d ", names[t], i);
      for (int j = 0; j < k; j++) {
        uint16_t re = (uint16_t)tabs[t][2 * (i + j)], im = (uint16_t)tabs[t][2 * (i + j) + 1];
        n += snprintf(cmd + n, sizeof cmd - n, "%02x%02x%02x%02x", re & 0xff, re >> 8, im & 0xff, im >> 8);
      }
      if (ctl_cmd(r, cmd, rep, sizeof rep)) {
        plog("RE: ERROR RETAB %s %d refused: %s\n", names[t], i, rep);
        return -1;
      }
    }
  plog("RE: tables uploaded (rot_dl 28, rot_ul 28, ts %d), fft_lat %d,%d ticks\n", e->n_re, e->fft_lat[0], e->fft_lat[1]);
  return 0;
}

/* ---- RE_DL receive (RX thread) ---- */
static inline int re_idx(int sfn, int slot, int sym)
{
  return ((sfn & 1) * 20 + slot) * 14 + sym;
}

static void re_dl_packet(rfsoc_t *r, const uq1_hdr_t *h, const uint8_t *pl, int ns)
{
  re_t *e = &r->re;
  static uint32_t next_seq;
  static bool have_seq;
  atomic_fetch_add(&e->dl_pkts, 1);
  const int seq_cont = !(have_seq && h->seq != next_seq); /* judged below (a masked slot is a jump) */
  if (!seq_cont && !c6_on())
    atomic_fetch_add(&e->dl_seq_err, 1);
  next_seq = h->seq + 1;
  have_seq = true;
  if (h->flags & UQ1_REF_GAP_BEFORE)
    atomic_fetch_add(&e->dl_gapflag, 1);
  int sfn = h->aux0 & 1023, slot = (h->aux0 >> 10) & 31, sym = (h->aux0 >> 15) & 15;
  int first = h->aux1 & 0xffff, nre = h->aux1 >> 16;
  if (!e->ring || slot >= 20 || sym >= 14 || nre != e->n_re || ns != nre / 2 || (first != 0 && first != nre / 2)) {
    atomic_fetch_add(&e->dl_bad, 1);
    return;
  }
  /* A re-ALIGN leaves the fabric's old grid running until the new one starts (the fabric keeps a valid grid until
     c_align): packets of the old grid carry frame labels of another time base and must not enter the ring. */
  if ((int64_t)h->ts < e->align_c - (int64_t)e->slot_len) {
    atomic_fetch_add(&e->dl_bad, 1);
    return;
  }
  if (c6_on() && !c6_dl_packet(r, h, sfn, slot, sym, first, (int)UQ1_HDR_LEN + 4 * ns, seq_cont))
    atomic_fetch_add(&e->dl_seq_err, 1); /* a jump the mask does not explain */
  atomic_store(&e->wseq_echo, h->aux2);
  atomic_store(&e->b_redrops, h->aux3 >> 16);
  int idx = re_idx(sfn, slot, sym), sidx = (sfn & 1) * 20 + slot;
  uint32_t tag = (uint32_t)(sfn + 1) << 8;
  uint32_t st = atomic_load(&e->meta[idx].st);
  if ((st & ~0xffu) != tag)
    st = tag;
  uint64_t sd = atomic_load(&e->slot_done[sidx]);
  if ((sd >> 8) != (uint64_t)(sfn + 1))
    atomic_store(&e->slot_done[sidx], (uint64_t)(sfn + 1) << 8);
  memcpy(e->ring + ((size_t)idx * RE_MAXN + first) * 2, pl, 4u * ns);
  uint32_t bit = first ? 1 : 2;
  bool was = (st & 3) == 3;
  st |= bit;
  if (h->flags & UQ1_REF_FFT_OVF) {
    st |= 4;
    atomic_fetch_add(&e->dl_ovf_all, 1);
  }
  if (first) { /* the upper packet comes first and carries the symbol's flags too */
    e->meta[idx].ts = (int64_t)h->ts;
    if (sym == 0) {
      if (h->flags & UQ1_REF_SLIP_APPLIED)
        atomic_fetch_add(&e->slip_applied, 1);
      if (h->flags & UQ1_REF_SLIP_LATE)
        atomic_fetch_add(&e->slip_late, 1);
      if (h->flags & UQ1_REF_NCO_CHANGED)
        atomic_fetch_add(&e->nco_changed, 1);
    }
  }
  atomic_store(&e->meta[idx].st, st);
  if (first && sym == 0)
    ew_sym0(r, sfn, slot, (int64_t)h->ts); /* the FFT-window check of a slot that was read early */
  if (!was && (st & 3) == 3) {
    atomic_fetch_add(&e->dl_syms, 1);
    atomic_fetch_add(&e->slot_done[sidx], 1);
  }
}

/* STATUS (1 kHz while IQ_EN = 0): the board counters and the clock in RE-only mode */
static void re_status_packet(rfsoc_t *r, const uq1_hdr_t *h)
{
  atomic_fetch_add(&r->re.stat_pkts, 1);
  atomic_store(&r->b_aux0, h->aux0);
  atomic_store(&r->b_aux1, h->aux1);
  atomic_store(&r->b_aux2, h->aux2);
  atomic_store(&r->b_aux3, h->aux3);
  atomic_store(&r->b_aux4, h->aux4);
  if (!atomic_load(&r->started))
    return;
  int64_t head = atomic_load_explicit(&r->rx_head, memory_order_relaxed);
  if ((int64_t)h->ts > head)
    atomic_store_explicit(&r->rx_head, (int64_t)h->ts, memory_order_release);
}

/* ---- API called by OAI's ue_re.c (UE thread unless said otherwise) ---- */

int re_mode(void)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.mode)
    return 0;
  re_t *e = &r->re;
  int st = e->state, m = 0x10; /* b4: RE path configured (hooks active) */
  if (st >= RE_ST_ON && e->mode >= 2)
    m |= 1; /* b0: use the fabric REs */
  if (st == RE_ST_ON && e->cmp)
    m |= 2; /* b1: compare fabric REs with OAI's own FFT (shadow) */
  if (st == RE_ST_S2)
    m |= 4; /* b2: RE only: no software FFT, a missing symbol is zero */
  if (e->mode >= 2 && e->ul_opt && e->tabs_sent)
    m |= 8; /* b3: uplink through RE_UL */
  return m;
}

static _Atomic int *re_uploading;
static void *re_upload_thread(void *arg)
{
  rfsoc_t *r = arg;
  bool ok = re_upload(r) == 0;
  r->re.tabs_sent = ok;
  if (re_uploading)
    atomic_store(re_uploading, 0);
  return NULL;
}

/* OAI's tables and sizes; called at every "sync found" before re_sync_state(1) */
void re_tables(int n_rb, int nfft, int cp0, int cp1, int backoff, const int16_t *rot_dl, const int16_t *rot_ul,
               const int16_t *ts_tbl)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.mode)
    return;
  re_t *e = &r->re;
  if (n_rb * 12 > RE_MAXN || (nfft != 2048 && nfft != 4096)) {
    plog("RE: ERROR unsupported size n_rb %d nfft %d: RE path stays off\n", n_rb, nfft);
    return;
  }
  bool same = e->cfg_ok && e->n_rb == n_rb && e->nfft == nfft && e->backoff == backoff
              && !memcmp(e->rot_dl, rot_dl, sizeof e->rot_dl) && !memcmp(e->rot_ul, rot_ul, sizeof e->rot_ul)
              && !memcmp(e->ts_tbl, ts_tbl, 4u * n_rb * 12);
  e->n_rb = n_rb;
  e->n_re = 12 * n_rb;
  e->nfft = nfft;
  e->cp0 = cp0;
  e->cp1 = cp1;
  e->backoff = backoff;
  e->slot_len = cp0 + 13 * cp1 + 14 * nfft;
  memcpy(e->rot_dl, rot_dl, sizeof e->rot_dl);
  memcpy(e->rot_ul, rot_ul, sizeof e->rot_ul);
  memcpy(e->ts_tbl, ts_tbl, 4u * e->n_re);
  e->cfg_ok = true;
  if (same && e->tabs_sent)
    return;
  if (e->state != RE_ST_OFF) {
    plog("RE: ERROR tables changed while RE is on (state %d): not uploaded\n", e->state);
    return;
  }
  /* The upload is about 20 control-link round trips (55 ms on the board's 1G link). Done in the UE thread it stalled
    the first reads after sync and every PBCH failed: it runs in its own thread, and the grid (re_slot_hint) starts
    only when tabs_sent is set. */
  static _Atomic int uploading;
  if (atomic_exchange(&uploading, 1))
    return;
  e->tabs_sent = false;
  re_uploading = &uploading;
  pthread_t th;
  /* 512 kB like the plugin's other threads. This runs on OAI's UE thread at sync, and under OAI's mlockall(MCL_FUTURE)
    a default 8 MB stack is pre-faulted inside pthread_create (2.5 ms measured) while nobody drains the RX ring.
    re_upload's deepest frame is 3.2 kB (-fstack-usage). */
  pthread_attr_t at;
  pthread_attr_init(&at);
  pthread_attr_setstacksize(&at, 512 << 10);
  const int rc = pthread_create(&th, &at, re_upload_thread, r);
  pthread_attr_destroy(&at);
  if (rc == 0)
    pthread_detach(th);
  else {
    e->tabs_sent = re_upload(r) == 0;
    atomic_store(&uploading, 0);
  }
}

static void re_stream_off(rfsoc_t *r, const char *why)
{
  re_t *e = &r->re;
  if (e->state == RE_ST_OFF)
    return;
  plog("RE: %s -> IQ on, RE off (state %d -> OFF)\n", why, e->state);
  re_reg_write(r, UQ1_REG_STREAM, UQ1_STREAM_IQ_EN, 0);
  if (e->nco_rx_w)
    re_reg_write(r, UQ1_REG_NCO_RX, 0, 0);
  if (e->nco_tx_w)
    re_reg_write(r, UQ1_REG_NCO_TX, 0, 0);
  e->nco_rx_w = e->nco_tx_w = 0;
  if (e->state == RE_ST_S2) {
    e->resync_cursor = true;
    e->resync_pkts = atomic_load(&r->rx_pkts);
  }
  e->state = RE_ST_OFF;
}

/* OAI's iq_shift per target frame (the last value given = the one OAI applies at slot 19), for the glue's uplink
  comparator (ue_fab_tp_slip): a stamp difference in TX slots < rx2tx of that frame is this slip */
static int16_t g_slip_tab[1024];
void re_sync_state(int synced, int frame)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.mode)
    return;
  re_t *e = &r->re;
  if (synced && !e->synced)
    plog("RE: sync found (frame %d), mode %d, tables %s\n", frame, e->mode, e->tabs_sent ? "on the board" : "MISSING");
  if (!synced && r->syncwin_ms) { /* OAI's 2-frame sync read follows: ask the relay for a gap-free burst */
    atomic_store(&r->syncwin_pending, 1);
    syncwin_hint(r);
  }
  if (!synced) {
    c6_plugin_disarm(C6P_SYNCLOST); /* all-ones before the next ALIGN / RE-only state */
    re_stream_off(r, "sync lost");
    ew_resync(); /* tick table cleared, tick lock dropped (relock after the new ALIGN) */
    memset(g_slip_tab, 0, sizeof g_slip_tab); /* a new timeline */
  }
  e->synced = synced != 0;
  e->slip_valid = false;
}

/* OAI's iq_shift for the start of frame T (called when a value is known, and again at slot 19 with the value OAI
  applies): the board's frame T starts -shift samples later */
void re_slip(int shift, int target_frame)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.mode || !r->re.synced)
    return;
  re_t *e = &r->re;
  target_frame &= 1023;
  if (shift != g_slip_tab[target_frame] && (shift >= 3 || shift <= -3))
    plog("RE: slip %d samples at frame %d (|slip| >= 3)\n", shift, target_frame); /* rare, large OAI timing steps */
  __atomic_store_n(&g_slip_tab[target_frame], (int16_t)shift, __ATOMIC_RELAXED);
  int prev = (e->slip_valid && e->slip_T == target_frame) ? e->slip_val : 0;
  e->slip_T = target_frame;
  e->slip_val = shift;
  e->slip_valid = true;
  if (shift == prev)
    return;
  if (e->state >= RE_ST_ON) {
    re_reg_write(r, UQ1_REG_SLIP, (uint64_t)(uint16_t)(int16_t)(-shift) | ((uint64_t)target_frame << 16), 0);
    atomic_fetch_add(&e->slips_sent, 1);
    ew_slip_written(target_frame, -shift); /* the tick fit check takes this step; rule for slot 0 */
  } /* RE_ST_ALIGN: folded into a re-sent ALIGN at slot 19 (re_slot_hint); RE_ST_OFF: folded into the ALIGN */
}

void re_cfo(double freq_offset, double dl_doppler, double ul_doppler, int mode, double ul_over_dl)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.mode)
    return;
  re_t *e = &r->re;
  int32_t wrx = 0, wtx = 0;
  if (mode && e->state >= RE_ST_ON) {
    double frx = dl_doppler + freq_offset;
    double u = mode == 1 ? -freq_offset * ul_over_dl : mode == 2 ? freq_offset * ul_over_dl : 0;
    double ftx = ul_doppler + u;
    if (frx > 100e3) frx = 100e3;
    if (frx < -100e3) frx = -100e3;
    if (ftx > 100e3) ftx = 100e3;
    if (ftx < -100e3) ftx = -100e3;
    wrx = (int32_t)llround(frx * 4294967296.0 / r->fs);
    if (re_mode() & 8)
      wtx = (int32_t)llround(ftx * 4294967296.0 / r->fs);
  }
  if (wrx != e->nco_rx_w) {
    re_reg_write(r, UQ1_REG_NCO_RX, (uint64_t)(uint32_t)wrx, 0);
    e->nco_rx_w = wrx;
    atomic_fetch_add(&e->nco_sent, 1);
  }
  if (wtx != e->nco_tx_w) {
    re_reg_write(r, UQ1_REG_NCO_TX, (uint64_t)(uint32_t)wtx, 0);
    e->nco_tx_w = wtx;
    atomic_fetch_add(&e->nco_sent, 1);
  }
}

/* Before each slot read of the UE thread. slot_off = samples from the frame start to this slot's start;
   first_sym_samp = OAI's get_firstSymSamp(slot) (the read begins that far into the slot). */
void re_slot_hint(int frame, int slot, int first_sym_samp, int slot_off)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.mode || !r->re.synced || !r->re.cfg_ok || !r->re.tabs_sent || !r->cursor_valid)
    return;
  re_t *e = &r->re;
  frame &= 1023;
  const int64_t ss = r->cursor - first_sym_samp; /* this slot's first sample, board counter */
  e->h_frame = frame;
  e->h_slot = slot;
  e->h_slot_start = ss;
  e->hint_pending = true;
  const int nxt = (frame + 1) & 1023;
  const int shift_next = (e->slip_valid && e->slip_T == nxt) ? e->slip_val : 0;
  switch (e->state) {
    case RE_ST_OFF:
      if (slot == 19 && g_v10_alignwait_ms > 0) { /* ALIGN only with the glue's grid mask (bounded) */
        static uint64_t t_def0, t_rdy, t_last;
        const uint64_t tnow = now_ns();
        if (t_last && tnow - t_last > 100000000ull) /* a new sync attempt (no OFF-state slot 19 for > 100 ms): fresh deferral */
          t_def0 = t_rdy = 0;
        t_last = tnow;
        const int rdy = v10_c6e_ready();
        if (rdy && !t_rdy) t_rdy = now_ns();
        if (!rdy) t_rdy = 0;
        if (rdy && (!g_v10_alignsettle_ms || now_ns() - t_rdy >= (uint64_t)g_v10_alignsettle_ms * 1000000ull)) {
          t_def0 = 0;
          t_rdy = 0;
        } else {
          const uint64_t tn = now_ns();
          if (!t_def0) {
            t_def0 = tn;
            plog("v10 alignwait: ALIGN deferred at %d.19 (C6-early grid mask not published yet)\n", frame);
          }
          if (tn - t_def0 < (uint64_t)g_v10_alignwait_ms * 1000000ull) {
            atomic_fetch_add(&g_v10_align_defer, 1);
            break;
          }
          atomic_fetch_add(&g_v10_align_defer_to, 1);
          plog("v10 alignwait: TIMEOUT after %d ms: ALIGN now (%s)\n", g_v10_alignwait_ms, rdy ? "mask published, settle cut" : "all-ones");
          t_def0 = 0;
          t_rdy = 0;
        }
      }
      if (slot == 19) {
        /* frame + 1 starts at ss + slot - shift (OAI shortens this slot's read by the shift); the grid starts one
           frame later, so the ALIGN reaches the board >= 10 ms ahead */
        c6e_align(); /* a new grid starts with all-ones */
        e->align_frame = (frame + 2) & 1023;
        e->align_c = ss + e->slot_len - shift_next + r->spf;
        re_reg_write(r, UQ1_REG_ALIGN, (uint64_t)e->align_c, (uint64_t)e->align_frame);
        re_reg_write(r, UQ1_REG_STREAM, UQ1_STREAM_IQ_EN | UQ1_STREAM_RE_EN | UQ1_STREAM_UL_RE_EN, 0);
        e->state = RE_ST_ALIGN;
        plog("RE: ALIGN frame %d at counter %" PRId64 " (sent in %d.19, %.2f ms ahead)\n", e->align_frame, e->align_c,
             frame, samps_to_us(r, e->align_c - board_now(r)) / 1e3);
      }
      break;
    case RE_ST_ALIGN:
      if (slot == 19 && nxt == e->align_frame && shift_next) { /* a slip lands exactly on the grid start */
        e->align_c -= shift_next;
        re_reg_write(r, UQ1_REG_ALIGN, (uint64_t)e->align_c, (uint64_t)e->align_frame);
        plog("RE: ALIGN re-sent for a slip of %d: counter %" PRId64 "\n", shift_next, e->align_c);
      }
      if (slot == 0 && frame == e->align_frame) {
        if (ss != e->align_c) {
          atomic_fetch_add(&e->grid_err, 1);
          plog("RE: ERROR grid start %" PRId64 " != ALIGN %" PRId64 " (diff %" PRId64 ")\n", ss, e->align_c, ss - e->align_c);
        }
        e->state = RE_ST_ON;
        e->on_frames = 0;
        plog("RE: grid on at frame %d (shadow: IQ + RE)\n", frame);
      }
      break;
    case RE_ST_ON:
      if (slot == 0) {
        e->on_frames++;
        if (e->mode == 3 && e->on_frames >= e->s2_frames) {
          int s2x = C6E_YES;
          if (c6_on() && !c6_full()) { /* the RE-only state needs slot 19 complete: never with a mask in force */
            if (c6e_on()) s2x = c6e_s2_bit(frame, ss - e->slot_len);
            if (!c6e_on() || s2x == C6E_NO) c6_plugin_disarm(C6P_S2ENTRY);
          }
          uint64_t sd = atomic_load(&e->slot_done[((frame - 1) & 1) * 20 + 19]);
          if (s2x == C6E_MAYBE) {
            /* not confirmed yet: the next frame decides (the read-back normally confirms before grid-on) */
          } else if (sd == ((((uint64_t)((frame - 1) & 1023) + 1) << 8) | 14)) {
            re_reg_write(r, UQ1_REG_STREAM, UQ1_STREAM_RE_EN | UQ1_STREAM_UL_RE_EN, 0);
            e->state = RE_ST_S2;
            atomic_store(&g_re_s2_t0_ns, (int64_t)now_ns());
            plog("RE: S2 from frame %d slot 0: IQ off, reads paced by RE arrival\n", frame);
          } else if (e->on_frames % 100 == 0)
            plog("RE: not entering S2: slot %d.19 incomplete (0x%" PRIx64 ")\n", (frame - 1) & 1023, sd);
        }
      }
      break;
    default:
      break;
  }
}

/* RE-only state: block until the hinted slot's 28 RE_DL packets are in, or its end + re_timeout has passed. The wait is
  rfsoc_ue_early.h's ew_s2_wait - a CLOCK_MONOTONIC condition variable that sleeps to the clock-model wall time of
  its bound (no 200-us overshoot past it), with the wall backstop slot + re_timeout + 200 us; plugin option
  re_s2_backstop=0 = the old 1-s guard. The "RE stream lost" log stays: after 1 s of consecutive time-outs. */
static void re_wait_slot(rfsoc_t *r)
{
  re_t *e = &r->re;
  const int sidx = (e->h_frame & 1) * 20 + e->h_slot;
  static uint64_t tmo0, lost_log; /* UE thread only: start of the current run of time-outs, last "lost" log */
  uint64_t t0 = now_ns();
  const int rc = ew_s2_wait(e->h_frame, e->h_slot, e->h_slot_start);
  const uint64_t t1 = now_ns(), w = t1 - t0;
  if (w > atomic_load(&r->rd_wait_ns_max))
    atomic_store(&r->rd_wait_ns_max, w);
  if (rc != 1) {
    c6_gap_note(e->h_frame, e->h_slot); /* an expected (mask) slot incomplete at its deadline (re_gap_mask) */
    uint64_t n = atomic_fetch_add(&e->timeouts, 1);
    if (n < 5 || n % 1000 == 0)
      plog("RE: slot %d.%d incomplete at its deadline (0x%" PRIx64 ")%s, timeouts %" PRIu64 "\n", e->h_frame, e->h_slot,
           atomic_load(&e->slot_done[sidx]), rc < 0 ? " (wall backstop: board clock not running)" : "", n + 1);
    if (!tmo0)
      tmo0 = t0;
    if (t1 - tmo0 > 1000000000ull && t1 - lost_log > 1000000000ull) {
      lost_log = t1;
      plog("ERROR: RFSoC RE stream lost (no complete slot for %.1f s)\n", (t1 - tmo0) * 1e-9);
    }
    return;
  }
  tmo0 = 0;
  /* the fabric's window of symbol 0 must sit where OAI's slot is */
  const int i0 = re_idx(e->h_frame, e->h_slot, 0);
  const int64_t exp = e->h_slot_start + e->cp0 - e->backoff;
  if (e->meta[i0].ts != exp) {
    uint64_t n = atomic_fetch_add(&e->slot_mismatch, 1);
    if (n < 5 || n % 1000 == 0)
      plog("RE: ERROR slot %d.%d window at %" PRId64 ", expected %" PRId64 " (diff %" PRId64 "), mismatches %" PRIu64 "\n",
           e->h_frame, e->h_slot, e->meta[i0].ts, exp, e->meta[i0].ts - exp, n + 1);
  }
}

/* One symbol's REs for nr_slot_fep (any thread). frame < 0 = unknown: the newer of the two stored frames.
   Returns 0 = absent, 1 = copied, 2 = copied and the FFT overflowed in this symbol. */
int re_get(int frame, int slot, int symbol, int16_t *dst, int n_re)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.ring || n_re != r->re.n_re || slot < 0 || slot >= 20 || symbol < 0 || symbol >= 14)
    return 0;
  re_t *e = &r->re;
  atomic_fetch_add(&e->get_calls, 1);
  int idx = -1, age = 0;
  if (frame < 0 && c6_on()) { /* : "the newer of two frames" cannot be judged against a mask: a miss */
    c6_neg_note();
  } else if (frame >= 0) {
    frame &= 1023;
    idx = re_idx(frame, slot, symbol);
    uint32_t st = atomic_load(&e->meta[idx].st);
    if (g_v10_ssbpart >= 0 && symbol > g_v10_ssbpart && atomic_load(&g_v10_part_key[(frame & 1) * 20 + slot]) == frame + 1 &&
        ((st & ~0xffu) != (uint32_t)(frame + 1) << 8 || (st & 3) != 3)) { /* a partially read SSB slot */
      v10_wait_sym(frame, slot, symbol);
      st = atomic_load(&e->meta[idx].st);
    }
    if ((st & ~0xffu) != (uint32_t)(frame + 1) << 8 || (st & 3) != 3)
      idx = -1;
    else if (!c6_fresh(r, e->meta[idx].ts)) {
      idx = -1;
      age = 1;
    }
  } else {
    int a = re_idx(0, slot, symbol), b = re_idx(1, slot, symbol);
    bool oa = (atomic_load(&e->meta[a].st) & 3) == 3, ob = (atomic_load(&e->meta[b].st) & 3) == 3;
    if (oa && ob)
      idx = e->meta[a].ts > e->meta[b].ts ? a : b;
    else if (oa)
      idx = a;
    else if (ob)
      idx = b;
  }
  if (idx < 0) {
    atomic_fetch_add(&e->missing, 1);
    ts_miss(r, frame, slot, symbol);
    c6_get_note(frame, slot, 0, age); /* zf_masked / zf_maybe / zf_gap by the caller's class */
    return 0;
  }
  c6_get_note(frame, slot, 1, 0);
  ts_get(r, frame, slot, symbol, e->meta[idx].ts);
  memcpy(dst, e->ring + (size_t)idx * RE_MAXN * 2, 4u * n_re);
  atomic_fetch_add(&e->get_hits, 1);
  if (atomic_load(&e->meta[idx].st) & 4) {
    atomic_fetch_add(&e->dl_ovf_used, 1);
    return 2;
  }
  return 1;
}
