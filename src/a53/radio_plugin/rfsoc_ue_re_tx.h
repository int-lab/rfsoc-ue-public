/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_re_tx.h: Plugin part for uplink resource elements.
 */
/* rfsoc_ue_re_tx.h - RE path of librfsoc_ue.so 1.1, part 2: the uplink. OAI parks each UL slot's grid (re_tx_park) and
 * announces its writes (re_tx_note); the in-order trx_write turns a parked slot into RE_UL packets.
 * Included by rfsoc_ue_lib.c after the TX queue code. */
/* uplink comparison: the glue registers a callback that gets every RE_UL symbol this plugin queues (the row it sends,
  after tx_dgain; NULL = an empty symbol) with its board stamp: the glue's CRC of it is compared with the board's
  CRC record. Called on the writer thread (txq_mtx held): the callback only computes a CRC (~5 us per 273-PRB
  symbol). */
typedef void (*ue_fab_ulcrc_cb_t)(int frame, int slot, int sym, int64_t stamp, const int16_t *row, int n_re);
static ue_fab_ulcrc_cb_t g_ulcrc_cb;
__attribute__((visibility("default"))) void ue_fab_tp_set_ulcrc(ue_fab_ulcrc_cb_t cb) { g_ulcrc_cb = cb; }
/* The glue registers a callback the TX pacer asks, per symbol at its send point (tx_lead before air): -1 = UL not in
  authority (nothing changes), 1 = the fabric owns the slot (the host's packets of it are dropped), 0 = the host
  sends it (merge FABSRC 3 passes it). frame < 0: look the slot up by ts_dev (OAI's device timestamp, for a TX_IQ
  burst = OAI's PRACH slot). Called with the TX queue lock
  held: the callback must not block (ue_fab_ul_owned is lock-free). */
typedef int (*ue_fab_ulown_cb_t)(int frame, int slot, int64_t ts_dev);
static ue_fab_ulown_cb_t g_ulown_cb;
__attribute__((visibility("default"))) void ue_fab_tp_set_ulown(ue_fab_ulown_cb_t cb) { g_ulown_cb = cb; }
/* returns the lead now in force (-1: no device). The pacer reads it every round. */
__attribute__((visibility("default"))) int ue_fab_tp_set_tx_lead_us(int us)
{
  rfsoc_t *r = g_r;
  if (!r)
    return -1;
  if (us > 0 && us < 5000)
    __atomic_store_n(&r->tx_lead_us, us, __ATOMIC_RELAXED);
  return __atomic_load_n(&r->tx_lead_us, __ATOMIC_RELAXED);
}
/* 1024 = unity. */
__attribute__((visibility("default"))) int ue_fab_tp_ul_gain_q10(void)
{
  rfsoc_t *r = g_r;
  return r ? r->tx_dgain_q10 : 1024;
}
/* the board counter of OAI's timestamp 0 (OAI's TX timestamps + this = the board's): for the glue's PRACH stamps */
__attribute__((visibility("default"))) int64_t ue_fab_tp_first_ts(void)
{
  rfsoc_t *r = g_r;
  return r ? r->first_ts : -1;
}
/* the board's sample counter now (the pacer's clock model) and OAI's slip of a frame, for the glue: the UL job's lead
  at its send (late guard, per-slot logs) and the uplink comparison's slip class */
__attribute__((visibility("default"))) int64_t ue_fab_tp_board_now(void)
{
  rfsoc_t *r = g_r;
  return r ? board_now(r) : -1;
}
/* the TX sample advance the plugin takes off every TX stamp (tag = ts - tx_sample_advance - cl_sample_advance; the
  board's ue_ultime2.tx_adv = its negative): the glue's PRACH host stamp needs it as the RE_UL symbol stamps have
  it */
__attribute__((visibility("default"))) int ue_fab_tp_tx_adv(void)
{
  rfsoc_t *r = g_r;
  return r ? r->tx_sample_advance + r->cl_sample_advance : 0;
}
__attribute__((visibility("default"))) int ue_fab_tp_slip(int frame)
{
  return __atomic_load_n(&g_slip_tab[frame & 1023], __ATOMIC_RELAXED);
}
#define RE_NOTE_DUMMY 1
#define RE_NOTE_MAIN 2  /* the slot's samples from `off` on: sent as RE_UL symbols from the parked grid */

/* UL actor thread: copy the slot grid out of OAI's stack array. grid = 14 symbols, `stride` REs apart,
   RE k of a symbol at index k (OAI's "FFT shifted" txdataF). used[l] != 0: the symbol carries something. */
void re_tx_park(int frame, int slot, const int16_t *grid, int stride, const uint8_t *used)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.ring)
    return;
  re_t *e = &r->re;
  pthread_mutex_lock(&e->note_mtx);
  re_hold_t *h = &e->hold[e->hold_i++ % RE_NHOLD];
  h->valid = false;
  pthread_mutex_unlock(&e->note_mtx);
  h->frame = frame;
  h->slot = slot;
  h->mask = 0;
  /* the fabric's gain arithmetic (ue_u7.h gain_q610: y = sat16((x g + 2^9) >> 10), [-32768, 32767]), not (x g8) >> 8
    clamped to +-32767: with the same g the plugin's RE_UL symbols and the fabric's are bit-identical */
  const int32_t g = r->tx_dgain_q10;
  int pi = 0, po = 0;
  uint64_t clip = 0;
  for (int l = 0; l < 14; l++) {
    if (!used[l])
      continue;
    h->mask |= 1u << l;
    const int16_t *in = grid + 2 * (size_t)l * stride;
    int16_t *out = h->g + 2 * (size_t)l * RE_MAXN;
    for (int i = 0; i < 2 * e->n_re; i++) {
      int32_t v = in[i], a = v < 0 ? -v : v;
      if (a > pi)
        pi = a;
      if (g != 1024) {
        int64_t y = ((int64_t)v * g + 512) >> 10;
        if (y > 32767) {
          y = 32767;
          clip++;
        } else if (y < -32768) {
          y = -32768;
          clip++;
        }
        v = (int32_t)y;
        a = v < 0 ? -v : v;
      }
      if (a > po)
        po = a;
      out[i] = (int16_t)v;
    }
  }
  if (pi > atomic_load(&e->ul_peak_in))
    atomic_store(&e->ul_peak_in, pi);
  if (po > atomic_load(&e->ul_peak_out))
    atomic_store(&e->ul_peak_out, po);
  if (clip)
    atomic_fetch_add(&e->ul_clip, clip);
  pthread_mutex_lock(&e->note_mtx);
  h->valid = true;
  pthread_mutex_unlock(&e->note_mtx);
  atomic_fetch_add(&e->parks, 1);
}

/* UL actor thread, before the write goes to OAI's reorder writer: ts_rel = OAI's (relative) timestamp of the
   write; trx_write gets it plus OAI's firstTS, which is the first timestamp trx_read returned (first_ts).
   off = samples from the slot start (as transmitted) to this write's first sample */
void re_tx_note(int64_t ts_rel, int n, int kind, int frame, int slot, int off)
{
  rfsoc_t *r = g_r;
  if (!r || !r->re.ring)
    return;
  re_t *e = &r->re;
  pthread_mutex_lock(&e->note_mtx);
  re_note_t *q = &e->note[e->note_i++ % RE_NNOTE];
  q->ts = ts_rel + r->first_ts;
  q->n = n;
  q->kind = kind;
  q->frame = frame;
  q->slot = slot;
  q->off = off;
  q->valid = true;
  pthread_mutex_unlock(&e->note_mtx);
}

static txpkt_t *re_txq_new(rfsoc_t *r, uint16_t flags, int nsamps, int64_t ts, int sym, int par, int first, int play, int frame,
                           int slot)
{
  if (txq_count(r) >= TXQ_SZ) {
    atomic_fetch_add(&r->txq_full, 1);
    return NULL;
  }
  re_t *e = &r->re;
  uint32_t idx = r->txq_tail;
  txpkt_t *p = &r->txq[idx % TXQ_SZ];
  memset(&p->h, 0, sizeof p->h);
  p->h.magic = UQ1_MAGIC;
  p->h.version = UQ1_VERSION;
  p->h.type = UQ1_T_RE_UL;
  p->h.flags = flags;
  p->h.nsamps = nsamps;
  p->h.aux0 = (uint32_t)sym | ((uint32_t)par << 4) | (e->ul_burst_id << 16);
  p->h.ts = (uint64_t)ts;
  p->h.aux1 = (uint32_t)first | ((uint32_t)e->n_re << 16);
  p->h.aux2 = (uint32_t)play;
  p->fr = (int16_t)frame; /* the pacer's ownership key */
  p->sl = (int16_t)slot;
  r->txq_tail = idx + 1;
  return p;
}

/* queue one symbol (grid row, or NULL = empty symbol); records it as the burst's last symbol */
static void re_emit_symbol(rfsoc_t *r, const int16_t *row, int64_t ts, int sym, int par, int play, int frame, int slot)
{
  re_t *e = &r->re;
  uint16_t fl = 0;
  if (!e->emitted) {
    fl |= UQ1_TXF_BURST_START;
    e->emitted = true;
  }
  const int half = e->n_re / 2;
  e->last_first = -1;
  if (!row) {
    txpkt_t *p = re_txq_new(r, fl | UQ1_REU_ZERO | UQ1_REU_LAST, 0, ts, sym, par, 0, play, frame, slot);
    if (!p)
      return;
    e->last_first = r->txq_tail - 1;
    e->last_n = 1;
    atomic_fetch_add(&e->ul_zero, 1);
    if (g_ulcrc_cb)
      g_ulcrc_cb(frame, slot, sym, ts, NULL, 0);
  } else {
    txpkt_t *p = re_txq_new(r, fl | UQ1_REU_SEG_UPPER, half, ts, sym, par, half, play, frame, slot);
    if (!p)
      return;
    memcpy(p->s, row + 2 * half, 4u * half);
    txpkt_t *q = re_txq_new(r, fl | UQ1_REU_LAST, half, ts, sym, par, 0, play, frame, slot);
    if (!q) {
      r->txq_tail--; /* never half a symbol */
      return;
    }
    memcpy(q->s, row, 4u * half);
    e->last_first = r->txq_tail - 2;
    e->last_n = 2;
    atomic_fetch_add(&e->ul_syms, 1);
    if (g_ulcrc_cb)
      g_ulcrc_cb(frame, slot, sym, ts, row, e->n_re); /* exactly the REs of the two packets above */
  }
  if (play)
    atomic_fetch_add(&e->ul_cut, 1);
}

static void re_burst_end(rfsoc_t *r)
{
  re_t *e = &r->re;
  if (!e->burst_open)
    return;
  e->nzeros = 0; /* trailing empty symbols are not sent */
  if (e->emitted) {
    if (e->last_first >= 0 && (int32_t)((uint32_t)e->last_first - r->txq_head) >= 0) {
      for (int k = 0; k < e->last_n; k++)
        r->txq[(e->last_first + k) % TXQ_SZ].h.flags |= UQ1_TXF_BURST_END;
    } else
      atomic_fetch_add(&r->end_flag_missed, 1); /* already sent: the board's gate rule closes the gate */
  }
  e->burst_open = false;
  e->emitted = false;
  e->last_first = -1;
}

/* the in-order write of a parked slot; called with txq_mtx held. tag = board counter of the write's first sample */
static void re_ul_write(rfsoc_t *r, const re_note_t *nt, int64_t tag, int n, int flag)
{
  re_t *e = &r->re;
  bool start = (flag == TX_BURST_START || flag == TX_BURST_START_AND_END);
  bool end = (flag == TX_BURST_END || flag == TX_BURST_START_AND_END || flag == TX_BURST_END_NO_TIME_SPEC);
  if (start || !e->burst_open) {
    if (e->burst_open)
      re_burst_end(r);
    e->burst_open = true;
    e->emitted = false;
    e->nzeros = 0;
    e->last_first = -1;
    e->ul_burst_id++;
    atomic_fetch_add(&r->bursts, 1);
  }
  re_hold_t *h = NULL;
  pthread_mutex_lock(&e->note_mtx);
  for (int i = 0; i < RE_NHOLD; i++)
    if (e->hold[i].valid && e->hold[i].frame == nt->frame && e->hold[i].slot == nt->slot)
      h = &e->hold[i];
  pthread_mutex_unlock(&e->note_mtx);
  if (!h) {
    atomic_fetch_add(&e->no_hold, 1);
  } else {
    const int par = nt->slot & 1;
    for (int l = 0; l < 14; l++) {
      const int s = l ? e->cp0 + e->nfft + (l - 1) * (e->cp1 + e->nfft) : 0;
      const int len = (l ? e->cp1 : e->cp0) + e->nfft;
      if (s < nt->off)
        continue; /* the DL part of a mixed slot (OAI's own skip) */
      if (s >= nt->off + n)
        break; /* past the (shortened) write: not sent */
      const int64_t ts = tag + (s - nt->off);
      int play = nt->off + n - s;
      play = play >= len ? 0 : (play + 3) & ~3;
      if (h->mask & (1u << l)) {
        for (int z = 0; z < e->nzeros; z++) /* empty symbols inside the burst keep the sample stream contiguous */
          re_emit_symbol(r, NULL, e->zeros[z].ts, e->zeros[z].sym, e->zeros[z].par, e->zeros[z].play, e->zeros[z].frame, e->zeros[z].slot);
        e->nzeros = 0;
        re_emit_symbol(r, h->g + 2 * (size_t)l * RE_MAXN, ts, l, par, play, nt->frame, nt->slot);
      } else if (e->emitted && e->nzeros < RE_NZERO) {
        e->zeros[e->nzeros++] = (re_zero_t){.ts = ts, .sym = l, .par = par, .play = play, .frame = nt->frame, .slot = nt->slot};
      }
    }
    h->valid = false;
  }
  if (end)
    re_burst_end(r);
}

/* the TX pacer's per-packet rule, called for the head packet i once it is due (txq_mtx held).
  Returns 1 = drop it (its slot is the fabric's). RE_UL: the decision is made at a symbol's first packet (upper
  segment or ZERO) and holds for its lower segment. For a host symbol the burst flags are moved onto what really
  goes out
  - START: the symbol gets BURST_START (both packets) if the wire has no open burst of its burst id (its burst's first
  symbols were the fabric's and were dropped);
  - END: it gets BURST_END (both packets) if the next queued RE_UL packet of the same burst is in ANOTHER slot that the
  fabric owns (asked now; the answer is the slot's decision for good). If that slot is not queued yet, nothing can be
  done: dropping its END later is counted own_noend (the board's gate rule then closes the gate);
  TX_IQ (RE mode only = OAI's PRACH slot, one burst per slot): decided at the burst's START packet by time, the whole burst
  dropped or kept. With no callback, or the callback saying -1 (UL not in authority), nothing changes. */
static int re_own_filter(rfsoc_t *r, uint32_t i)
{
  const ue_fab_ulown_cb_t cb = g_ulown_cb;
  if (!cb)
    return 0;
  re_t *e = &r->re;
  txpkt_t *p = &r->txq[i % TXQ_SZ];
  if (p->h.type == UQ1_T_RE_UL) {
    const bool first = (p->h.flags & (UQ1_REU_SEG_UPPER | UQ1_REU_ZERO)) != 0;
    const uint32_t bid = p->h.aux0 >> 16;
    if (first)
      e->own_cur = cb(p->fr, p->sl, -1);
    if (e->own_cur < 0)
      return 0;
    if (e->own_cur == 1) {
      atomic_fetch_add(&e->own_drop, 1);
      if (first)
        atomic_fetch_add(&e->own_syms_drop, 1);
      if ((p->h.flags & UQ1_TXF_BURST_END) && (p->h.flags & UQ1_REU_LAST) && e->wire_open && e->wire_bid == bid)
        atomic_fetch_add(&e->own_noend, 1); /* the host's part of this burst went out without an END (counted per symbol) */
      return 1;
    }
    if (!first)
      return 0;
    int n = 1;
    if (p->h.flags & UQ1_REU_SEG_UPPER) {
      const uint32_t j = i + 1;
      const txpkt_t *q = &r->txq[j % TXQ_SZ];
      if (j != r->txq_tail && (int64_t)j != r->open_pkt && q->h.type == UQ1_T_RE_UL && (q->h.flags & UQ1_REU_LAST) && q->fr == p->fr &&
          q->sl == p->sl)
        n = 2;
    }
    uint16_t add = 0;
    const int sym = (int)(p->h.aux0 & 15);
    const int nf = e->wire_sym < 13 ? e->wire_fr : e->wire_sl < 19 ? e->wire_fr : (e->wire_fr + 1) & 1023;
    const int ns = e->wire_sym < 13 ? e->wire_sl : (e->wire_sl + 1) % 20, nsym = e->wire_sym < 13 ? e->wire_sym + 1 : 0;
    const bool same = e->wire_open && e->wire_bid == bid;
    const bool contig = same && p->fr == nf && p->sl == ns && sym == nsym;
    if (!(p->h.flags & UQ1_TXF_BURST_START) && !contig) {
      add |= UQ1_TXF_BURST_START;
      atomic_fetch_add(&e->own_start, 1);
      if (same)
        atomic_fetch_add(&e->own_noend, 1); /* the run before the gap went out without an END */
    }
    if (!(p->h.flags & UQ1_TXF_BURST_END)) {
      uint32_t j = i + (uint32_t)n;
      for (int k = 0; k < 64 && j != r->txq_tail && (int64_t)j != r->open_pkt; k++, j++) {
        const txpkt_t *q = &r->txq[j % TXQ_SZ];
        if (q->h.type != UQ1_T_RE_UL)
          continue;
        if ((q->h.aux0 >> 16) != bid || (q->h.flags & UQ1_TXF_BURST_START))
          break; /* another burst */
        if ((q->fr != p->fr || q->sl != p->sl) && cb(q->fr, q->sl, -1) == 1) {
          add |= UQ1_TXF_BURST_END;
          atomic_fetch_add(&e->own_end, 1);
        }
        break;
      }
    }
    for (int k = 0; k < n; k++)
      r->txq[(i + (uint32_t)k) % TXQ_SZ].h.flags |= add;
    return 0; /* own_host_syms is counted when the symbol really leaves (re_own_sent): a re-examined head counts once */
  }
  if (p->h.type == UQ1_T_TX_IQ && (re_mode() & 8)) {
    if ((p->h.flags & UQ1_TXF_BURST_START) && p->h.aux0 != e->own_iq_bid) { /* once per burst (a re-examined head: cached) */
      e->own_iq_bid = p->h.aux0;
      e->own_iq_v = cb(-1, -1, (int64_t)p->h.ts + r->tx_sample_advance + r->cl_sample_advance);
      if (e->own_iq_v == 1)
        atomic_fetch_add(&e->own_iq_bursts, 1);
    } else if (p->h.aux0 != e->own_iq_bid)
      return 0;
    if (e->own_iq_v == 1) {
      atomic_fetch_add(&e->own_iq_drop, 1);
      return 1;
    }
  }
  return 0;
}

/* an RE_UL packet the pacer really sends: the burst state on the wire */
static inline void re_own_sent(rfsoc_t *r, const txpkt_t *p)
{
  re_t *e = &r->re;
  if (p->h.flags & UQ1_TXF_BURST_START) {
    e->wire_open = 1;
    e->wire_bid = p->h.aux0 >> 16;
  }
  if (p->h.flags & UQ1_TXF_BURST_END)
    e->wire_open = 0;
  e->wire_fr = p->fr; /* the last symbol on the wire (contiguity rule in re_own_filter) */
  e->wire_sl = p->sl;
  e->wire_sym = (int)(p->h.aux0 & 15);
  if (e->own_cur >= 0 && g_ulown_cb && (p->h.flags & (UQ1_REU_SEG_UPPER | UQ1_REU_ZERO)))
    atomic_fetch_add(&e->own_host_syms, 1);
}

/* looks up the note of a write (by its device timestamp); returns false if OAI did not announce it */
static bool re_note_take(rfsoc_t *r, int64_t ts_dev, int n, re_note_t *out)
{
  re_t *e = &r->re;
  bool found = false;
  pthread_mutex_lock(&e->note_mtx);
  for (int i = 0; i < RE_NNOTE; i++)
    if (e->note[i].valid && e->note[i].ts == ts_dev && e->note[i].n == n) {
      *out = e->note[i];
      e->note[i].valid = false;
      found = true;
      break;
    }
  pthread_mutex_unlock(&e->note_mtx);
  return found;
}
