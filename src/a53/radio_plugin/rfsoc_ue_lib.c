/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * rfsoc_ue_lib.c: Radio plugin librfsoc_ue.so: OAI's radio device for the RFSoC fabric.
 */
/* off unless rfsoc_ue.re_mode > 0.
 *
 * Board link: UDP, UQ1 wire format (rfsoc_ue_wire.h). The board (or ue_board_emu) streams RX_IQ
 * packets continuously; their 64-bit sample counter is OAI's timestamp. TX bursts are trimmed,
 * split into TX_IQ packets, and released by a pacer tx_lead before their air time.
 * Control: TCP text lines to ue_radiod (or the emulator) unless no_ctrl=1.
 *
 * No OAI source change: OAI's config API is reached through weak symbols, so the same .so also runs
 * in the stand-alone test program (options from the environment variable RFSOC_UE_OPTS,
 * "key=value,key=value"). */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <sched.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "common_lib.h"
#include "common/config/config_paramdesc.h"
#include "executables/softmodem-common.h"
#include "rfsoc_ue_wire.h"

/* the transport back-end is chosen by the environment variable RFSOC_UE_TRANSPORT = udp | ring */
struct mmsghdr;
struct rfsoc_s;
static int rtp_on(void);                                       /* 1 = ring transport selected */
static int rtp_send1(const void *udp, unsigned len);           /* one UDP payload (UQ1 message) -> ring; 0 ok, < 0 dropped / error */
static int rtp_sendmmsg(struct mmsghdr *m, int n);             /* all n messages (gathered iovecs) or none; returns n or <= 0 */
static int rtp_start(struct rfsoc_s *r);                       /* map + threads (rfsoc_start) */
static void rtp_end(void);                                     /* stop + unmap (rfsoc_end) */
static void rtp_print(const char *tag);                        /* the ring counters line (print_stats) */
static void rtp_fab_quiesce(void);                             /* ue_fab_tp_close: wait until the ring thread left fab_packet */

/* OAI symbols, weak so that a test program can load the plugin without OAI */
extern configmodule_interface_t *uniqCfg __attribute__((weak));
extern int config_get(configmodule_interface_t *cfg, paramdef_t *params, int numparams, const char *prefix)
    __attribute__((weak));
extern softmodem_params_t *get_softmodem_params(void) __attribute__((weak));

#define RING_LOG2 23 /* was 22 = 34.1 ms at 122.88 MS/s */
#define RING_SZ (1u << RING_LOG2) /* 8 Mi samples = 32 MiB = 68.3 ms at 122.88 MS/s; overrun beyond 58.3 ms (1 frame kept free) */
#define RING_MASK (RING_SZ - 1)
#define TXQ_SZ 2048 /* TX packets queued (16 MB); > 6 ms at 122.88 MS/s */
#define BATCH 32
#define HIST_BINS 160 /* 50-us bins, -1000 us .. +7000 us */
#define HIST_US0 (-1000)
#define HIST_BIN_US 50

static void plog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void plog(const char *fmt, ...)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  struct tm tm;
  gmtime_r(&ts.tv_sec, &tm);
  char buf[1024];
  int n = snprintf(buf, sizeof buf, "[RFSOC_UE] %02d:%02d:%02d.%06ld ", tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec / 1000);
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf + n, sizeof buf - n, fmt, ap);
  va_end(ap);
  fputs(buf, stderr);
  fflush(stderr);
}

static inline uint64_t now_ns(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}

typedef struct {
  uint64_t n[HIST_BINS];
  uint64_t cnt;
  double min, max;
} hist_t;

static void hist_add(hist_t *h, double us)
{
  int b = (int)floor((us - HIST_US0) / HIST_BIN_US);
  if (b < 0)
    b = 0;
  if (b >= HIST_BINS)
    b = HIST_BINS - 1;
  h->n[b]++;
  if (h->cnt == 0 || us < h->min)
    h->min = us;
  if (h->cnt == 0 || us > h->max)
    h->max = us;
  h->cnt++;
}

static double hist_pct(const hist_t *h, double p)
{
  if (!h->cnt)
    return NAN;
  uint64_t want = (uint64_t)ceil(p * h->cnt), acc = 0;
  if (want == 0)
    want = 1;
  for (int b = 0; b < HIST_BINS; b++) {
    acc += h->n[b];
    if (acc >= want)
      return HIST_US0 + (b + 1) * HIST_BIN_US; /* upper bin edge */
  }
  return h->max;
}

typedef struct {
  uq1_hdr_t h;
  uint32_t s[UQ1_MAX_SAMPS];
  int16_t fr, sl; /* OAI's frame / slot of an RE_UL packet (-1 for TX_IQ); private, never sent (the iovecs end at s) */
} txpkt_t;

/* ---- RE path state (rfsoc_ue_re.h) */
#define RE_MAXN 3276          /* REs per symbol at 273 PRB */
#define RE_SYMS (2 * 20 * 14) /* the RE ring: 2 frames x 20 slots x 14 symbols */
#define RE_NHOLD 8
#define RE_NNOTE 64
#define RE_NZERO 32
typedef struct {
  _Atomic uint32_t st; /* [1:0] halves present (1 upper, 2 lower), [2] FFT overflow, [31:8] sfn + 1 */
  int64_t ts;          /* board counter of the FFT window's first sample */
} re_meta_t;
typedef struct {
  int frame, slot;
  uint32_t mask;
  bool valid;
  int16_t *g; /* 14 x RE_MAXN c16 */
} re_hold_t;
typedef struct {
  int64_t ts;
  int n, kind, frame, slot, off;
  bool valid;
} re_note_t;
typedef struct {
  int64_t ts;
  int sym, par, play;
  int frame, slot; /* the slot this empty symbol belongs to (uplink comparison CRC callback) */
} re_zero_t;
typedef struct {
  /* options */
  int mode;       /* 1 = shadow, observe only; 2 = shadow, REs used (+ UL through RE); 3 = RE-only after s2_frames */
  int s2_frames, tx_min_us, timeout_us, ul_opt, log, cmp;
  /* configuration from OAI (re_tables) */
  int nfft, n_re, n_rb, cp0, cp1, backoff, slot_len;
  bool cfg_ok, tabs_sent;
  int16_t rot_dl[28][2], rot_ul[28][2];
  int16_t *ts_tbl;
  int fft_lat[2];
  /* grid state (UE thread) */
  int state;
  bool synced, hint_pending, slip_valid, resync_cursor;
  uint64_t resync_pkts;
  int64_t align_c, h_slot_start;
  int align_frame, on_frames, h_frame, h_slot, slip_T, slip_val;
  int32_t nco_rx_w, nco_tx_w;
  uint32_t wseq, reg_seq;
  pthread_mutex_t send_mtx;
  /* RE_DL ring */
  int16_t *ring;
  re_meta_t meta[RE_SYMS];
  _Atomic uint64_t slot_done[40]; /* (sfn + 1) << 8 | complete symbols */
  /* uplink */
  re_hold_t hold[RE_NHOLD];
  re_note_t note[RE_NNOTE];
  unsigned hold_i, note_i;
  pthread_mutex_t note_mtx;
  bool burst_open, emitted;
  re_zero_t zeros[RE_NZERO];
  int nzeros, last_n;
  int64_t last_first;
  uint32_t ul_burst_id, ul_seq;
  double sym_tok;
  int own_cur, own_iq_v, wire_open, wire_fr, wire_sl, wire_sym;
  uint32_t wire_bid, own_iq_bid;
  _Atomic uint64_t own_drop, own_syms_drop, own_host_syms, own_start, own_end, own_noend, own_iq_drop, own_iq_bursts;
  /* counters */
  _Atomic uint64_t dl_pkts, dl_bad, dl_gapflag, dl_seq_err, dl_syms, dl_ovf_all, dl_ovf_used, missing, slot_mismatch,
      timeouts, get_calls, get_hits, ul_syms, ul_zero, ul_cut, ul_late, reg_sent, stat_pkts, slip_applied, slip_late,
      nco_changed, grid_err, no_hold, slips_sent, nco_sent, parks, ul_clip, ul_dummy, ul_iq_writes;
  _Atomic uint32_t wseq_echo, b_redrops;
  _Atomic int ul_peak_in, ul_peak_out;
} re_t;

typedef struct rfsoc_s { /* named (rtp_start) */
  /* options */
  char data_ip[64], bind_ip[64], ctrl_ip[64], tx_file[256];
  int host_port, board_port, cap_port, ctrl_port;
  int tx_lead_us, tx_min_us, tx_cap_mbps, tx_cap_burst, rx_delay_us;
  int rx_core, tx_core, tx_enable, loop, rx_gain_max, long_burst, no_ctrl, stats_s, rt_prio, test;
  int clk_model;      /* 1 = board time from the host clock, calibrated on the freshest RX arrivals (default) */
  uint64_t clk_t0;    /* now_ns() at init */
  _Atomic int64_t clk_off; /* samples: board counter - host clock in samples, freshest arrival of the last ~100 ms */
  _Atomic int clk_valid;
  _Atomic int64_t clk_stale_max; /* largest (model - newest RX counter) seen, samples: how stale rx_head gets */
  int tx_dgain_db;    /* digital TX gain, dB (OAI's UE sends at a fixed small amplitude and expects analog gain) */
  int32_t tx_dgain_q8; /* linear gain * 256; 256 = off */
  int32_t tx_dgain_q10;
  _Atomic uint64_t tx_clip; /* I or Q values saturated by the digital gain */
  _Atomic int tx_peak_in, tx_peak_out; /* largest |I| or |Q| before / after the gain */
  double fs;
  int spf; /* samples per 10 ms frame */
  int tx_sample_advance, cl_sample_advance;
  /* sockets */
  int rx_sock, tx_sock, ctrl_sock;
  struct sockaddr_in board_addr;
  int rcvbuf_req, rcvbuf_got, sndbuf_got;
  /* RX ring */
  uint32_t *ring;
  _Atomic int64_t rx_head; /* counter after the newest sample in the ring */
  _Atomic int started;
  int64_t first_ts;
  int64_t cursor; /* next sample trx_read returns */
  bool cursor_valid;
  /* UE on the A53 behind the 1G relay: sync window. OAI's initial sync needs 2 frames of CONTIGUOUS samples;
    the relay forwards only short IQ runs. With RFSOC_UE_V10_SYNCWIN=<timeout ms> set, every "not synchronised"
    (re_sync_state(0), just before OAI's 2-frame sync read) sends the relay a hint datagram and the next read waits
    until the RX ring holds >= 2 frames + 1 slot of gap-free samples (the relay's burst), then moves the cursor
    forward to its start. The jump lies BEFORE the sync buffer, so OAI's timeline after it stays continuous. Off
    when the variable is unset. */
  int syncwin_ms;          /* 0 = off */
  _Atomic int syncwin_pending;
  _Atomic int64_t run_start; /* first sample of the current gap-free stretch of the RX stream */
  _Atomic uint64_t syncwin_ok, syncwin_to, syncwin_hints;
  pthread_mutex_t rd_mtx;
  pthread_cond_t rd_cond;
  _Atomic int rd_waiting;
  /* TX queue (single producer side under txq_mtx, single consumer = pacer) */
  txpkt_t *txq;
  uint32_t txq_head, txq_tail; /* head = next to send, tail = next free; under txq_mtx */
  pthread_mutex_t txq_mtx;
  pthread_cond_t tx_cond;
  /* RFSOC_UE_TX_KICK=always|need. The RX batch end wakes the pacer because, with no running clock model, board_now()
    moves only with RX (rx_head). need (ring transport only): the batch end signals only when the pacer set
    tx_kick_want before waiting on board time without a running model (or in tx_file mode); the waker clears it and
    signals under txq_mtx (no lost wake-up: the pacer holds txq_mtx from setting the flag until
    pthread_cond_timedwait releases it). Writers signal on every enqueue as before; keep-alives ride the 2-ms
    timeout. */
  int tx_kick_need;
  _Atomic int tx_kick_want;
  _Atomic uint64_t tx_wakes, tx_kicks, tx_kick_skips;
  /* burst assembly (under txq_mtx) */
  bool in_burst, seen_nz, burst_emitted;
  int64_t burst_next_tag;  /* expected tag of the next sample of this burst */
  int64_t zrun_start;      /* start tag of a pending zero run inside the burst */
  int64_t zrun_len;
  int64_t open_pkt;        /* index of the packet still being filled, -1 none */
  int64_t last_pkt;        /* index of the last packet emitted for the burst, -1 none */
  uint32_t burst_id, tx_seq;
  /* threads */
  pthread_t rx_thr, tx_thr, st_thr, ctl_thr;
  _Atomic int run;
  /* token bucket */
  double tb_tokens, tb_rate_Bps, tb_depth;
  uint64_t tb_last_ns;
  /* control (posted values, latest wins) */
  pthread_mutex_t ctl_mtx;
  pthread_cond_t ctl_cond;
  bool freq_pending, gain_pending;
  double rx_freq, tx_freq, rx_gain, tx_gain;
  /* tx_file test mode */
  uint32_t *tf_buf;
  size_t tf_len;
  int64_t tf_next;
  /* host counters */
  _Atomic uint64_t rx_pkts, rx_bytes, rx_bad, rx_seq_err, rx_gap_events, rx_gap_samps, rx_old, rx_gapflag;
  _Atomic uint64_t rx_ret_gap_max_ns, rx_batch_max, sock_drops;
  _Atomic uint64_t rd_calls, rd_samps, rd_jumps, rd_wait_ns_max, rd_overrun;
  /* reader overruns delivered as zeros (events, samples); the reader thread's event state */
  _Atomic uint64_t rd_zfill, rd_zfill_samps;
  bool rd_zf_on;
  int64_t rd_zf_ts0, rd_zf_ev;
  _Atomic uint64_t wr_calls, wr_samps, tx_pkts, tx_samps, tx_bytes, host_late, host_late_samps, txq_full, cap_waits,
      empty_bursts, bursts, tx_discont, end_flag_missed, keepalives, mid_no_burst, send_err;
  int fab_defaults, u9_board;
  _Atomic uint64_t fab_def_sets, fab_def_frames;
  /* 0 = send them as before */
  int fab_pregrid;
  _Atomic uint64_t fab_pregrid_n[5];
  uint64_t first_nz_hist[16]; /* first non-zero offset from burst start, in units of 1/14 slot (~symbols) */
  hist_t wr_lead, send_lead;   /* us; under txq_mtx (wr) / pacer only (send) */
  /* board counters from the newest RX header */
  _Atomic uint32_t b_aux0, b_aux1, b_aux2, b_aux3, b_aux4, b_flags;
  uint64_t last_stats_ns;
  pthread_mutex_t ctl_io_mtx; /* one control-link exchange at a time (heartbeat thread vs table upload) */
  re_t re;
  int ts_log;
  char ts_file[256];
} rfsoc_t;

/* ------------------------------------------------------------------ options */

typedef struct {
  const char *name;
  char type; /* 's' string, 'i' int, 'd' double */
  void *ptr;
  size_t sz;
  const char *def_s;
  int def_i;
} opt_t;

static void opts_defaults(rfsoc_t *r, opt_t *o, int n)
{
  for (int i = 0; i < n; i++) {
    if (o[i].type == 's')
      snprintf((char *)o[i].ptr, o[i].sz, "%s", o[i].def_s);
    else
      *(int *)o[i].ptr = o[i].def_i;
  }
  (void)r;
}

static void opts_from_env(opt_t *o, int n)
{
  const char *e = getenv("RFSOC_UE_OPTS");
  if (!e)
    return;
  char *dup = strdup(e), *save = NULL;
  for (char *tok = strtok_r(dup, ",", &save); tok; tok = strtok_r(NULL, ",", &save)) {
    char *eq = strchr(tok, '=');
    if (!eq)
      continue;
    *eq = 0;
    for (int i = 0; i < n; i++)
      if (!strcmp(o[i].name, tok)) {
        if (o[i].type == 's')
          snprintf((char *)o[i].ptr, o[i].sz, "%s", eq + 1);
        else
          *(int *)o[i].ptr = atoi(eq + 1);
      }
  }
  free(dup);
}

static void opts_from_oai(opt_t *o, int n)
{
  if (!&uniqCfg || !config_get || !uniqCfg)
    return;
  paramdef_t p[n];
  char *sp[n];
  memset(p, 0, sizeof p);
  for (int i = 0; i < n; i++) {
    snprintf(p[i].optname, sizeof p[i].optname, "%s", o[i].name);
    p[i].helpstr = "librfsoc_ue option\n";
    if (o[i].type == 's') {
      sp[i] = NULL;
      p[i].strptr = &sp[i];
      p[i].defstrval = (char *)o[i].ptr; /* already holds the default (or env value) */
      p[i].type = TYPE_STRING;
    } else {
      p[i].iptr = (int32_t *)o[i].ptr;
      p[i].defintval = *(int *)o[i].ptr;
      p[i].type = TYPE_INT;
    }
  }
  int ret = config_get(uniqCfg, p, n, "rfsoc_ue");
  if (ret < 0) {
    plog("config_get(rfsoc_ue) failed (%d), using defaults\n", ret);
    return;
  }
  for (int i = 0; i < n; i++)
    if (o[i].type == 's' && sp[i])
      snprintf((char *)o[i].ptr, o[i].sz, "%s", sp[i]);
}

/* ------------------------------------------------------------------ helpers */

static void set_rt(const char *name, int core, int prio)
{
  pthread_setname_np(pthread_self(), name);
  prctl(PR_SET_TIMERSLACK, 1UL);
  if (core >= 0) {
    cpu_set_t cs;
    CPU_ZERO(&cs);
    CPU_SET(core, &cs);
    int e = pthread_setaffinity_np(pthread_self(), sizeof cs, &cs);
    plog("%s: pinned to CPU %d: %s\n", name, core, e ? strerror(e) : "ok");
  }
  if (prio > 0) {
    struct sched_param sp = {.sched_priority = prio};
    int e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (e)
      plog("%s: SCHED_FIFO %d not permitted (%s), continuing with normal priority\n", name, prio, strerror(e));
    else
      plog("%s: SCHED_FIFO %d\n", name, prio);
  }
}

static inline int64_t host_samps(rfsoc_t *r, uint64_t t_ns)
{
  return (int64_t)((double)(t_ns - r->clk_t0) * 1e-9 * r->fs);
}

/* The board's sample counter "now". The newest RX packet alone is stale by up to one NIC batch (interrupt coalescing:
   32 packets = 0.5 ms at 122.88 MS/s seen, more under load), which made the pacer send late. So: the host clock,
   converted to samples, plus the offset of the freshest arrivals of the last ~100 ms (largest counter-minus-clock). */
static inline int64_t board_now(rfsoc_t *r)
{
  int64_t head = atomic_load_explicit(&r->rx_head, memory_order_acquire);
  int64_t d = (int64_t)(r->rx_delay_us * 1e-6 * r->fs);
  if (r->clk_model && atomic_load(&r->clk_valid)) {
    int64_t m = host_samps(r, now_ns()) + atomic_load(&r->clk_off);
    if (m > head && m - head < (int64_t)(5e-3 * r->fs)) { /* > 5 ms ahead: the stream stalled, do not run on */
      if (m - head > atomic_load(&r->clk_stale_max))
        atomic_store(&r->clk_stale_max, m - head);
      return m + d;
    }
  }
  return head + d;
}

/* board_now() is on its clock-model branch (it runs between RX batches without RX); the same rule as board_now */
static inline bool clk_running(rfsoc_t *r)
{
  if (!r->clk_model || !atomic_load(&r->clk_valid))
    return false;
  const int64_t head = atomic_load_explicit(&r->rx_head, memory_order_acquire);
  const int64_t m = host_samps(r, now_ns()) + atomic_load(&r->clk_off);
  return m > head && m - head < (int64_t)(5e-3 * r->fs);
}

static inline double samps_to_us(rfsoc_t *r, int64_t s)
{
  return s * 1e6 / r->fs;
}

/* ------------------------------------------------------------------ control link */

static int ctl_cmd(rfsoc_t *r, const char *cmd, char *reply, size_t rsz)
{
  if (r->ctrl_sock < 0)
    return -1;
  char line[2500];
  int n = snprintf(line, sizeof line, "%s\n", cmd);
  pthread_mutex_lock(&r->ctl_io_mtx);
  if (send(r->ctrl_sock, line, n, MSG_NOSIGNAL) != n) {
    pthread_mutex_unlock(&r->ctl_io_mtx);
    return -1;
  }
  if (!reply) {
    pthread_mutex_unlock(&r->ctl_io_mtx);
    return 0;
  }
  size_t got = 0;
  while (got + 1 < rsz) {
    ssize_t k = recv(r->ctrl_sock, reply + got, 1, 0);
    if (k <= 0) {
      pthread_mutex_unlock(&r->ctl_io_mtx);
      return -1;
    }
    if (reply[got] == '\n')
      break;
    got++;
  }
  pthread_mutex_unlock(&r->ctl_io_mtx);
  reply[got] = 0;
  return strncmp(reply, "OK", 2) == 0 ? 0 : -1;
}

static void *ctl_thread(void *arg)
{
  rfsoc_t *r = arg;
  pthread_setname_np(pthread_self(), "rfsoc_ctl");
  uint64_t last_hb = 0;
  pthread_mutex_lock(&r->ctl_mtx);
  while (atomic_load(&r->run)) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += 100000000;
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    if (!r->freq_pending && !r->gain_pending)
      pthread_cond_timedwait(&r->ctl_cond, &r->ctl_mtx, &ts);
    bool f = r->freq_pending, g = r->gain_pending;
    double rf = r->rx_freq, tf = r->tx_freq, rg = r->rx_gain, tg = r->tx_gain;
    r->freq_pending = r->gain_pending = false;
    pthread_mutex_unlock(&r->ctl_mtx);
    char cmd[256], rep[256];
    if (f) {
      snprintf(cmd, sizeof cmd, "FREQ rx=%.0f tx=%.0f", rf, tf);
      int e = ctl_cmd(r, cmd, rep, sizeof rep);
      plog("retune %s -> %s\n", cmd, e ? "FAILED" : rep);
    }
    if (g) {
      snprintf(cmd, sizeof cmd, "GAIN rx=%.1f tx=%.1f", rg, tg);
      int e = ctl_cmd(r, cmd, rep, sizeof rep);
      plog("gain %s -> %s\n", cmd, e ? "FAILED" : rep);
    }
    uint64_t t = now_ns();
    if (t - last_hb >= 100000000ull) {
      ctl_cmd(r, "HB", NULL, 0);
      last_hb = t;
    }
    pthread_mutex_lock(&r->ctl_mtx);
  }
  pthread_mutex_unlock(&r->ctl_mtx);
  return NULL;
}

#include "rfsoc_ue_ts.h"
/* the P13 module (rfsoc_ue_early.h, included at the end) seen from the RE path and the reads */
static void ew_rx_kick(void);
static void ew_sym0(rfsoc_t *r, int sfn, int slot, int64_t ts);
static int ew_s2_wait(int sfn, int slot, int64_t hT);
static int ew_read_dev(rfsoc_t *r);
static void ew_resync(void);
static void ew_slip_written(int target, int d);
static void ew_start(rfsoc_t *r);
static void ew_ticklead_written(void);
/* rfsoc_ue_c6.h, included at the end */
#include "rfsoc_ue_c6_abi.h"
static int c6_on(void);
static int c6_full(void);
static int c6_fresh(rfsoc_t *r, int64_t ts);
static int c6_expect_T(int sfn, int slot, int64_t T);
static int c6_recent(int64_t T);
static void c6_gap_note(int sfn, int slot);
static void c6_neg_note(void);
static void c6_get_note(int frame, int slot, int hit, int age_miss);
static void c6_plugin_disarm(int cause);
static void c6_defaults_written_now(rfsoc_t *r, int start);
static int c6_dl_packet(rfsoc_t *r, const uq1_hdr_t *h, int sfn, int slot, int sym, int first, int bytes, int seq_cont);
static int c6_dev_read(rfsoc_t *r);
static int c6e_on(void); /* early mask (rfsoc_ue_c6.h) */
static void c6e_align(void);
static int c6e_shadow_skip(int sfn, int slot, int64_t T);
static int c6e_s2_bit(int frame, int64_t T19);
static void re_wait_slot(rfsoc_t *r);
static void re_shadow_wait(rfsoc_t *r)
{
  if (!c6e_shadow_skip(r->re.h_frame, r->re.h_slot, r->re.h_slot_start))
    re_wait_slot(r);
}
static __thread int64_t *t_reg_stamp; /* re_reg_write: board_now() at sendto, when set (C6 timeline stamp) */
static void syncwin_hint(rfsoc_t *r);
/* over the 1G relay the SSB slot's 183-kB RE burst is complete only ~T+1.8 ms, and the SSB slot is never read early, so
   OAI's slot thread sent that slot's MEAS job (CSI-RS / CSI-IM on slot 0) after the board's 3-bank ring
  had moved on (MEAS_LOST 0xC3 verdict 2 on every occasion -> MEAS watchdog -> C6 disarm). With the knob the RE-only
  read of a slot OAI marked SSB returns once symbols 0..L are complete (the SSB is symbols 2-5); a later re_get of
  a symbol > L of that slot waits for it (bound: T + slot + re_timeout, as the RE-only read). */
static int g_v10_ssbpart = -1;
static _Atomic int g_v10_ssb_key[40], g_v10_part_key[40];
static _Atomic uint64_t g_v10_part_reads, g_v10_part_tmo, g_v10_get_waits, g_v10_get_tmo, g_v10_get_wait_max_us;
static int v10_wait_sym(int sfn, int slot, int symbol);
/* RFSOC_UE_V10_ALIGNWAIT=ms (unset = off): with the early mask on, the ALIGN waits (OFF state, IQ keeps flowing for OAI's
  SIB1) until the glue has published the grid mask, at most this long; otherwise a fast table upload put the ALIGN
  before SIB1 -> all-ones grid -> 2.9 Gbit/s of REs into the 1G relay -> STATUS/clock stalls -> EARLY watchdog ->
  no host mask */
static int g_v10_alignwait_ms = 0, g_v10_alignsettle_ms = 0; /* settle: ms after the mask is published (EARLY lock, host catch-up) */
static _Atomic uint64_t g_v10_align_defer, g_v10_align_defer_to;
static int v10_c6e_ready(void);
#include "rfsoc_ue_re.h"

/* ------------------------------------------------------------------ RX thread */

static void ring_zero(rfsoc_t *r, int64_t from, int64_t n)
{
  if (n >= RING_SZ) {
    memset(r->ring, 0, RING_SZ * 4);
    return;
  }
  uint32_t a = (uint32_t)from & RING_MASK;
  uint32_t first = n < (int64_t)(RING_SZ - a) ? (uint32_t)n : RING_SZ - a;
  memset(r->ring + a, 0, first * 4ull);
  if ((int64_t)first < n)
    memset(r->ring, 0, (n - first) * 4ull);
}

static void ring_put(rfsoc_t *r, int64_t ts, const void *src, uint32_t n)
{
  uint32_t a = (uint32_t)ts & RING_MASK;
  uint32_t first = n < RING_SZ - a ? n : RING_SZ - a;
  memcpy(r->ring + a, src, first * 4ull);
  if (first < n)
    memcpy(r->ring, (const uint32_t *)src + first, (n - first) * 4ull);
}

/* the RX stream's per-packet work (port 50130: RX_IQ / STATUS / RE_DL) and its per-batch tail, taken out of rx_thread
  unchanged so that the UDP thread (one recvmmsg batch) and the ring thread (one drain) call the same code.
  buf = the UDP payload (UQ1 header first), valid only during the call: every handler copies what it keeps
  (ring_put, re_dl_packet, re_status_packet (a)). */
typedef struct {
  uint32_t next_seq;
  bool have_seq;
} rx_seq_t;

static void rx_stream_pkt(rfsoc_t *r, const uint8_t *buf, unsigned len, rx_seq_t *sq, bool *clk_src)
{
  const uint8_t ptype = len >= UQ1_HDR_LEN ? buf[3] : 0;
  if (r->re.mode && (ptype == UQ1_T_RE_DL || ptype == UQ1_T_STATUS)) {
    int nre = uq1_check(buf, len, ptype);
    uq1_hdr_t hh;
    memcpy(&hh, buf, sizeof hh);
    if (nre < 0)
      atomic_fetch_add(&r->rx_bad, 1);
    else if (ptype == UQ1_T_RE_DL)
      re_dl_packet(r, &hh, buf + UQ1_HDR_LEN, nre);
    else {
      re_status_packet(r, &hh);
      *clk_src = true;
    }
    return;
  }
  int ns = uq1_check(buf, len, UQ1_T_RX_IQ);
  if (ns < 0) {
    atomic_fetch_add(&r->rx_bad, 1);
    return;
  }
  *clk_src = true;
  uq1_hdr_t h;
  memcpy(&h, buf, sizeof h);
  if (sq->have_seq && h.seq != sq->next_seq)
    atomic_fetch_add(&r->rx_seq_err, 1);
  sq->next_seq = h.seq + 1;
  sq->have_seq = true;
  if (h.flags & UQ1_RXF_GAP_BEFORE)
    atomic_fetch_add(&r->rx_gapflag, 1);
  int64_t ts = (int64_t)h.ts;
  int64_t head = atomic_load_explicit(&r->rx_head, memory_order_relaxed);
  if (!atomic_load(&r->started)) {
    r->first_ts = ts;
    head = ts;
    atomic_store(&r->run_start, ts);
  } else if (ts < head) {
    atomic_fetch_add(&r->rx_old, 1);
    return;
  } else if (ts > head) {
    atomic_fetch_add(&r->rx_gap_events, 1);
    atomic_fetch_add(&r->rx_gap_samps, (uint64_t)(ts - head));
    ring_zero(r, head, ts - head);
    atomic_store(&r->run_start, ts); /* a new gap-free stretch */
  }
  ring_put(r, ts, buf + UQ1_HDR_LEN, (uint32_t)ns);
  atomic_store_explicit(&r->rx_head, ts + ns, memory_order_release);
  if (!atomic_load(&r->started))
    atomic_store(&r->started, 1);
  atomic_fetch_add(&r->rx_pkts, 1);
  atomic_fetch_add(&r->rx_bytes, len);
  atomic_store(&r->b_aux0, h.aux0);
  atomic_store(&r->b_aux1, h.aux1);
  atomic_store(&r->b_aux2, h.aux2);
  atomic_store(&r->b_aux3, h.aux3);
  atomic_store(&r->b_aux4, h.aux4);
  atomic_store(&r->b_flags, h.flags);
}

/* after a batch of n > 0 stream packets received at tnow */
static void rx_stream_batch_end(rfsoc_t *r, uint64_t tnow, bool clk_src)
{
  if (clk_src && atomic_load(&r->started)) { /* clock model: block maximum over two 50 ms blocks */
    static int64_t blk_max[2];
    static uint64_t blk_t;
    static int blk_have;
    int64_t dd = atomic_load_explicit(&r->rx_head, memory_order_relaxed) - host_samps(r, tnow);
    if (!blk_have) {
      blk_max[0] = blk_max[1] = dd;
      blk_t = tnow;
      blk_have = 1;
    } else if (tnow - blk_t > 50000000ull) {
      blk_max[1] = blk_max[0];
      blk_max[0] = dd;
      blk_t = tnow;
    } else if (dd > blk_max[0])
      blk_max[0] = dd;
    atomic_store(&r->clk_off, blk_max[0] > blk_max[1] ? blk_max[0] : blk_max[1]);
    atomic_store(&r->clk_valid, 1);
  }
  if (atomic_load(&r->rd_waiting)) {
    pthread_mutex_lock(&r->rd_mtx);
    pthread_cond_broadcast(&r->rd_cond);
    pthread_mutex_unlock(&r->rd_mtx);
  }
  ew_rx_kick(); /* the RE waits (RE-only read, CORESET, DL actor) - only when one waits */
  /* wake the pacer: the board's clock paces it */
  if (!r->tx_kick_need) {
    pthread_cond_signal(&r->tx_cond);
    return;
  }
  if (atomic_load_explicit(&r->tx_kick_want, memory_order_relaxed) && atomic_exchange(&r->tx_kick_want, 0)) {
    pthread_mutex_lock(&r->txq_mtx);
    pthread_cond_signal(&r->tx_cond);
    pthread_mutex_unlock(&r->txq_mtx);
    atomic_fetch_add_explicit(&r->tx_kicks, 1, memory_order_relaxed);
  } else
    atomic_fetch_add_explicit(&r->tx_kick_skips, 1, memory_order_relaxed);
}

static void *rx_thread(void *arg)
{
  rfsoc_t *r = arg;
  set_rt("rfsoc_rx", r->rx_core, r->rt_prio);
  static uint8_t bufs[BATCH][UQ1_MAX_PAYLOAD + 64];
  struct mmsghdr msgs[BATCH];
  struct iovec iov[BATCH];
  for (int i = 0; i < BATCH; i++) {
    iov[i].iov_base = bufs[i];
    iov[i].iov_len = sizeof bufs[i];
    memset(&msgs[i], 0, sizeof msgs[i]);
    msgs[i].msg_hdr.msg_iov = &iov[i];
    msgs[i].msg_hdr.msg_iovlen = 1;
  }
  rx_seq_t sq = {0, false};
  static uint8_t cbuf[BATCH][128]; /* SO_RXQ_OVFL + (ts_log) SO_TIMESTAMPING */
  int one = 1;
  setsockopt(r->rx_sock, SOL_SOCKET, SO_RXQ_OVFL, &one, sizeof one); /* kernel drop counter of this socket */
  uint64_t last_ret = 0;
  while (atomic_load(&r->run)) {
    for (int i = 0; i < BATCH; i++) {
      msgs[i].msg_hdr.msg_control = cbuf[i];
      msgs[i].msg_hdr.msg_controllen = sizeof cbuf[i];
    }
    int n = recvmmsg(r->rx_sock, msgs, BATCH, MSG_WAITFORONE, NULL);
    uint64_t tnow = now_ns();
    const uint64_t trt = g_ts.on ? rt_ns() : 0;
    if (n > 0 && last_ret && atomic_load(&r->started)) {
      uint64_t gap = tnow - last_ret;
      if (gap > atomic_load(&r->rx_ret_gap_max_ns))
        atomic_store(&r->rx_ret_gap_max_ns, gap);
      if ((uint64_t)n > atomic_load(&r->rx_batch_max))
        atomic_store(&r->rx_batch_max, n);
    }
    if (n > 0) {
      last_ret = tnow;
      for (struct cmsghdr *cm = CMSG_FIRSTHDR(&msgs[n - 1].msg_hdr); cm; cm = CMSG_NXTHDR(&msgs[n - 1].msg_hdr, cm))
        if (cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SO_RXQ_OVFL) {
          uint32_t d;
          memcpy(&d, CMSG_DATA(cm), sizeof d);
          atomic_store(&r->sock_drops, d);
        }
    }
    if (n <= 0) {
      if (n < 0 && errno != EAGAIN && errno != EINTR && errno != EWOULDBLOCK)
        plog("recvmmsg: %s\n", strerror(errno));
      continue;
    }
    bool clk_src = false; /* a packet whose counter is "now" on the board arrived (RX_IQ or STATUS) */
    for (int i = 0; i < n; i++) {
      if (g_ts.on)
        ts_rx(r, &msgs[i].msg_hdr, i, n, bufs[i], msgs[i].msg_len, tnow, trt);
      rx_stream_pkt(r, bufs[i], msgs[i].msg_len, &sq, &clk_src);
    }
    rx_stream_batch_end(r, tnow, clk_src);
  }
  return NULL;
}

/* ------------------------------------------------------------------ TX queue / burst assembly */

static inline uint32_t txq_count(rfsoc_t *r)
{
  return r->txq_tail - r->txq_head;
}

/* returns the packet to fill at tag (contiguous with the open packet if possible); NULL if the queue is full */
static txpkt_t *txq_open(rfsoc_t *r, int64_t tag)
{
  if (r->open_pkt >= 0) {
    txpkt_t *p = &r->txq[r->open_pkt % TXQ_SZ];
    if ((int64_t)p->h.ts + p->h.nsamps == tag && p->h.nsamps < UQ1_MAX_SAMPS)
      return p;
    r->open_pkt = -1; /* close it: full or not contiguous */
  }
  if (txq_count(r) >= TXQ_SZ) {
    atomic_fetch_add(&r->txq_full, 1);
    return NULL;
  }
  uint32_t idx = r->txq_tail;
  txpkt_t *p = &r->txq[idx % TXQ_SZ];
  memset(&p->h, 0, sizeof p->h);
  p->h.magic = UQ1_MAGIC;
  p->h.version = UQ1_VERSION;
  p->h.type = UQ1_T_TX_IQ;
  p->h.ts = (uint64_t)tag;
  p->h.aux0 = r->burst_id;
  p->fr = p->sl = -1; /* a TX_IQ packet (in RE mode: OAI's PRACH slot); the pacer looks its slot up by time */
  if (!r->burst_emitted) {
    p->h.flags |= UQ1_TXF_BURST_START;
    r->burst_emitted = true;
  }
  /* the packet becomes visible to the pacer only when it is closed (see txq_publish) */
  r->open_pkt = idx;
  r->last_pkt = idx;
  r->txq_tail = idx + 1; /* reserved; pacer never sends the open packet */
  return p;
}

static void emit_samples(rfsoc_t *r, int64_t tag, const uint32_t *s, int64_t n)
{
  while (n > 0) {
    txpkt_t *p = txq_open(r, tag);
    if (!p)
      return;
    int64_t room = UQ1_MAX_SAMPS - p->h.nsamps;
    int64_t k = n < room ? n : room;
    if (s) {
      const int16_t *in = (const int16_t *)s;
      int16_t *out = (int16_t *)&p->s[p->h.nsamps];
      const int32_t g = r->tx_dgain_q8;
      int pi = 0, po = 0;
      uint64_t clip = 0;
      for (int64_t i = 0; i < 2 * k; i++) {
        int32_t v = in[i], a = v < 0 ? -v : v;
        if (a > pi)
          pi = a;
        if (g != 256) {
          v = (v * g) >> 8;
          if (v > 32767) {
            v = 32767;
            clip++;
          } else if (v < -32767) {
            v = -32767;
            clip++;
          }
          a = v < 0 ? -v : v;
        }
        if (a > po)
          po = a;
        out[i] = (int16_t)v;
      }
      if (pi > atomic_load(&r->tx_peak_in))
        atomic_store(&r->tx_peak_in, pi);
      if (po > atomic_load(&r->tx_peak_out))
        atomic_store(&r->tx_peak_out, po);
      if (clip)
        atomic_fetch_add(&r->tx_clip, clip);
    } else
      memset(&p->s[p->h.nsamps], 0, k * 4);
    p->h.nsamps += k;
    tag += k;
    n -= k;
    if (s)
      s += k;
    atomic_fetch_add(&r->tx_samps, k);
  }
}

/* trims and queues one OAI write; called with txq_mtx held */
static void burst_write(rfsoc_t *r, int64_t tag, const uint32_t *s, int n, int flag)
{
  bool start = (flag == TX_BURST_START || flag == TX_BURST_START_AND_END);
  bool end = (flag == TX_BURST_END || flag == TX_BURST_START_AND_END || flag == TX_BURST_END_NO_TIME_SPEC);
  if (start) {
    if (r->in_burst && r->burst_emitted)
      atomic_fetch_add(&r->end_flag_missed, 1); /* previous burst had no END */
    r->in_burst = true;
    r->seen_nz = false;
    r->burst_emitted = false;
    r->zrun_len = 0;
    r->open_pkt = -1;
    r->last_pkt = -1;
    r->burst_id++;
    r->burst_next_tag = tag;
    atomic_fetch_add(&r->bursts, 1);
  } else if (!r->in_burst) {
    /* MIDDLE / END without START: continuous TX or a lost start */
    if (atomic_fetch_add(&r->mid_no_burst, 1) == 0)
      plog("ERROR: write with burst flag %d outside a burst (FDD / --continuous-tx are not supported); "
           "treating it as a burst start\n", flag);
    r->in_burst = true;
    r->seen_nz = false;
    r->burst_emitted = false;
    r->zrun_len = 0;
    r->open_pkt = -1;
    r->last_pkt = -1;
    r->burst_id++;
    r->burst_next_tag = tag;
  }
  if (tag != r->burst_next_tag) {
    atomic_fetch_add(&r->tx_discont, 1);
    r->open_pkt = -1;
    if (r->seen_nz)
      r->zrun_len = 0; /* drop the pending zeros: the stream jumped */
  }
  r->burst_next_tag = tag + n;
  int i = 0;
  if (!r->seen_nz) {
    while (i < n && s[i] == 0)
      i++;
    if (i < n)
      r->seen_nz = true;
  }
  while (i < n) {
    if (s[i] == 0) {
      int j = i;
      while (j < n && s[j] == 0)
        j++;
      if (r->zrun_len == 0)
        r->zrun_start = tag + i;
      r->zrun_len += j - i;
      i = j;
      continue;
    }
    int j = i;
    while (j < n && s[j] != 0)
      j++;
    if (r->zrun_len) {
      emit_samples(r, r->zrun_start, NULL, r->zrun_len); /* zeros inside a burst stay */
      r->zrun_len = 0;
    }
    emit_samples(r, tag + i, s + i, j - i);
    i = j;
  }
  if (end) {
    r->zrun_len = 0; /* trailing zeros dropped */
    if (r->last_pkt >= 0) {
      if ((int32_t)((uint32_t)r->last_pkt - r->txq_head) >= 0)
        r->txq[r->last_pkt % TXQ_SZ].h.flags |= UQ1_TXF_BURST_END;
      else
        atomic_fetch_add(&r->end_flag_missed, 1); /* already sent: the board's gate rule closes the gate */
    } else {
      atomic_fetch_add(&r->empty_bursts, 1);
    }
    r->in_burst = false;
    r->open_pkt = -1;
    r->last_pkt = -1;
  }
}

#include "rfsoc_ue_re_tx.h"
static void fab_defaults_write(rfsoc_t *r, const char *where); /* rfsoc_ue_fab.h */

/* ------------------------------------------------------------------ pacer */

static void tb_refill(rfsoc_t *r, uint64_t t)
{
  if (r->tb_last_ns) {
    r->tb_tokens += (t - r->tb_last_ns) * 1e-9 * r->tb_rate_Bps;
    if (r->tb_tokens > r->tb_depth)
      r->tb_tokens = r->tb_depth;
  }
  r->tb_last_ns = t;
}

static void send_keepalive(rfsoc_t *r)
{
  uq1_hdr_t h = {.magic = UQ1_MAGIC, .version = UQ1_VERSION, .type = UQ1_T_TX_IQ, .seq = r->tx_seq++};
  if (rtp_on()) { /* keep-alive class (dropped silently on a full ring, counted there) */
    (void)rtp_send1(&h, sizeof h);
  } else if (sendto(r->tx_sock, &h, sizeof h, 0, (struct sockaddr *)&r->board_addr, sizeof r->board_addr) < 0)
    atomic_fetch_add(&r->send_err, 1);
  atomic_fetch_add(&r->keepalives, 1);
}

static void tf_fill(rfsoc_t *r); /* tx_file test mode */

static void *tx_thread(void *arg)
{
  rfsoc_t *r = arg;
  set_rt("rfsoc_tx", r->tx_core, r->rt_prio > 0 ? r->rt_prio - 1 : 0);
  struct mmsghdr msgs[8];
  struct iovec iov[16];
  uint32_t idx[8];
  uint64_t last_send = now_ns();
  int64_t lead = (int64_t)(r->tx_lead_us * 1e-6 * r->fs);
  const int64_t minslack = (int64_t)(r->tx_min_us * 1e-6 * r->fs);
  uint64_t sym_last = 0;
  r->re.sym_tok = 2;
  pthread_mutex_lock(&r->txq_mtx);
  while (atomic_load(&r->run)) {
    if (r->tf_buf)
      tf_fill(r);
    int nb = 0;
    lead = (int64_t)(__atomic_load_n(&r->tx_lead_us, __ATOMIC_RELAXED) * 1e-6 * r->fs); /* the glue may set it (= the board's hold H) */
    int64_t due_samps = -1; /* samples until the head packet may be sent */
    uint64_t t = now_ns();
    tb_refill(r, t);
    int64_t bn = board_now(r);
    bool cap_blocked = false;
    while (nb < 8 && r->txq_head != r->txq_tail) {
      uint32_t i = r->txq_head;
      if ((int64_t)i == r->open_pkt)
        break; /* still being filled by a writer */
      txpkt_t *p = &r->txq[i % TXQ_SZ];
      int64_t slack = (int64_t)p->h.ts - bn;
      if (slack > lead) {
        due_samps = slack - lead;
        break;
      }
      /* a host packet may get its burst START / END moved here (re_own_filter, rfsoc_ue_re_tx.h) */
      if (re_own_filter(r, i)) {
        r->txq_head++;
        continue;
      }
      const bool is_re = p->h.type == UQ1_T_RE_UL;
      /* an RE_UL symbol must be whole at the board re_tx_min before its ts (IFFT pipeline + scheduler) */
      if (slack < (is_re ? (int64_t)(r->re.tx_min_us * 1e-6 * r->fs) : minslack)) {
        atomic_fetch_add(&r->host_late, 1);
        atomic_fetch_add(&r->host_late_samps, p->h.nsamps);
        if (is_re)
          atomic_fetch_add(&r->re.ul_late, 1);
        r->txq_head++;
        continue;
      }
      if (is_re) {
        /* a symbol = 1 packet (ZERO) or upper + lower: never split over two sends; at most 2 symbols back to back, then one
          per symbol time */
        const bool first_of_sym = (p->h.flags & (UQ1_REU_SEG_UPPER | UQ1_REU_ZERO)) != 0;
        if (first_of_sym) {
          if (nb >= 7)
            break;
          if (sym_last) {
            r->re.sym_tok += (double)(t - sym_last) * 1e-9 * r->fs / (r->re.nfft + r->re.cp1);
            if (r->re.sym_tok > 2)
              r->re.sym_tok = 2;
          }
          sym_last = t;
          if (r->re.sym_tok < 1) {
            cap_blocked = true;
            break;
          }
          r->re.sym_tok -= 1;
        }
        p->h.seq = r->re.ul_seq++;
        re_own_sent(r, p); /* the burst state on the wire (re_own_filter's START / END rule) */
      } else {
        double cost = (double)uq1_wire_bytes(p->h.nsamps);
        if (r->tb_tokens < cost) {
          cap_blocked = true;
          break;
        }
        r->tb_tokens -= cost;
        p->h.seq = r->tx_seq++;
      }
      hist_add(&r->send_lead, samps_to_us(r, slack));
      /* header and samples as two iovecs: the packed 38-byte header is followed by 2 bytes of padding in txpkt_t */
      iov[2 * nb].iov_base = &p->h;
      iov[2 * nb].iov_len = UQ1_HDR_LEN;
      iov[2 * nb + 1].iov_base = p->s;
      iov[2 * nb + 1].iov_len = 4u * p->h.nsamps;
      memset(&msgs[nb], 0, sizeof msgs[nb]);
      msgs[nb].msg_hdr.msg_iov = &iov[2 * nb];
      msgs[nb].msg_hdr.msg_iovlen = 2;
      msgs[nb].msg_hdr.msg_name = &r->board_addr;
      msgs[nb].msg_hdr.msg_namelen = sizeof r->board_addr;
      idx[nb] = i;
      nb++;
      r->txq_head++; /* slot stays valid until the producer wraps (TXQ_SZ >> 8) */
    }
    if (nb) {
      pthread_mutex_unlock(&r->txq_mtx);
      pthread_mutex_lock(&r->re.send_mtx);
      int sent = rtp_on() ? rtp_sendmmsg(msgs, nb) : sendmmsg(r->tx_sock, msgs, nb, 0);
      pthread_mutex_unlock(&r->re.send_mtx);
      pthread_mutex_lock(&r->txq_mtx);
      if (sent < nb)
        atomic_fetch_add(&r->send_err, nb - (sent < 0 ? 0 : sent));
      for (int k = 0; k < (sent < 0 ? 0 : sent); k++) {
        atomic_fetch_add(&r->tx_pkts, 1);
        atomic_fetch_add(&r->tx_bytes, UQ1_HDR_LEN + iov[2 * k + 1].iov_len);
      }
      (void)idx;
      last_send = now_ns();
      continue; /* more may be due */
    }
    if (cap_blocked)
      atomic_fetch_add(&r->cap_waits, 1);
    if (t - last_send > 100000000ull) {
      pthread_mutex_unlock(&r->txq_mtx);
      send_keepalive(r);
      pthread_mutex_lock(&r->txq_mtx);
      last_send = now_ns();
    }
    /* wait for the next RX packet (board clock) or a writer; short timeout when the cap blocks */
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    long add = cap_blocked ? 5000 : 2000000;
    if (!cap_blocked && r->clk_model && due_samps >= 0) { /* the model runs between RX batches: wake when due */
      long due_ns = (long)((double)due_samps / r->fs * 1e9);
      add = due_ns < 20000 ? 20000 : due_ns > 2000000 ? 2000000 : due_ns;
    }
    ts.tv_nsec += add;
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    /* Queue empty / packet being filled: the writer signals. Cap-blocked: 5-us timeout. Keep-alive: host clock, the 2-ms
      timeout. */
    if (r->tx_kick_need && !cap_blocked && (r->tf_buf || (due_samps >= 0 && !clk_running(r))))
      atomic_store(&r->tx_kick_want, 1);
    pthread_cond_timedwait(&r->tx_cond, &r->txq_mtx, &ts);
    atomic_store_explicit(&r->tx_kick_want, 0, memory_order_relaxed);
    atomic_fetch_add_explicit(&r->tx_wakes, 1, memory_order_relaxed);
  }
  pthread_mutex_unlock(&r->txq_mtx);
  return NULL;
}

/* tx_file: keep the queue filled 2 x tx_lead ahead with the looping file as one endless burst */
static void tf_fill(rfsoc_t *r)
{
  if (!atomic_load(&r->started))
    return;
  int64_t bn = board_now(r);
  if (r->tf_next == 0) {
    r->tf_next = bn + (int64_t)(2 * r->tx_lead_us * 1e-6 * r->fs);
    burst_write(r, r->tf_next, r->tf_buf, 0, TX_BURST_START);
  }
  int64_t horizon = bn + (int64_t)(2 * r->tx_lead_us * 1e-6 * r->fs);
  while (r->tf_next < horizon && txq_count(r) < TXQ_SZ - 4) {
    size_t off = (size_t)(r->tf_next % (int64_t)r->tf_len);
    int n = UQ1_MAX_SAMPS;
    if ((size_t)n > r->tf_len - off)
      n = (int)(r->tf_len - off);
    burst_write(r, r->tf_next, r->tf_buf + off, n, TX_BURST_MIDDLE);
    r->open_pkt = -1;
    r->tf_next += n;
  }
}

/* ------------------------------------------------------------------ stats */

static void print_stats(rfsoc_t *r, const char *tag)
{
  uint32_t a0 = atomic_load(&r->b_aux0), a1 = atomic_load(&r->b_aux1), a2 = atomic_load(&r->b_aux2),
           a3 = atomic_load(&r->b_aux3), a4 = atomic_load(&r->b_aux4);
  pthread_mutex_lock(&r->txq_mtx);
  hist_t wl = r->wr_lead, sl = r->send_lead;
  uint32_t qn = txq_count(r);
  pthread_mutex_unlock(&r->txq_mtx);
  plog("%s rx_pkts=%" PRIu64 " rx_head=%" PRId64 " rx_bad=%" PRIu64 " rx_seq_err=%" PRIu64 " rx_gap_events=%" PRIu64
       " rx_gap_samps=%" PRIu64 " rx_gapflag=%" PRIu64 " rx_old=%" PRIu64 " rd_calls=%" PRIu64 " rd_jumps=%" PRIu64
       " rd_zfill=%" PRIu64 " rd_zfill_samps=%" PRIu64 " rd_overrun=%" PRIu64 " rd_wait_max_us=%.0f wr_calls=%" PRIu64 " bursts=%" PRIu64 " empty_bursts=%" PRIu64
       " tx_pkts=%" PRIu64 " tx_samps=%" PRIu64 " host_late=%" PRIu64 " txq_full=%" PRIu64 " cap_waits=%" PRIu64
       " tx_discont=%" PRIu64 " end_flag_missed=%" PRIu64 " mid_no_burst=%" PRIu64 " keepalives=%" PRIu64
       " send_err=%" PRIu64 " txq=%u rcvbuf=%d sndbuf=%d sock_drops=%" PRIu64 " rx_ret_gap_max_us=%.0f rx_batch_max=%" PRIu64
       " | board: late=%u underflow=%u txfill=%u rxdrop=%u txdrop=%u %s=%u badlen=%u gate_no_end=%u"
       " | wr_lead_us min/p1/p50/p99=%.0f/%.0f/%.0f/%.0f send_lead_us min/p50/max=%.0f/%.0f/%.0f\n",
       tag, atomic_load(&r->rx_pkts), atomic_load(&r->rx_head), atomic_load(&r->rx_bad), atomic_load(&r->rx_seq_err),
       atomic_load(&r->rx_gap_events), atomic_load(&r->rx_gap_samps), atomic_load(&r->rx_gapflag),
       atomic_load(&r->rx_old), atomic_load(&r->rd_calls), atomic_load(&r->rd_jumps), atomic_load(&r->rd_zfill),
       atomic_load(&r->rd_zfill_samps), atomic_load(&r->rd_overrun),
       atomic_load(&r->rd_wait_ns_max) / 1e3, atomic_load(&r->wr_calls), atomic_load(&r->bursts),
       atomic_load(&r->empty_bursts), atomic_load(&r->tx_pkts), atomic_load(&r->tx_samps), atomic_load(&r->host_late),
       atomic_load(&r->txq_full), atomic_load(&r->cap_waits), atomic_load(&r->tx_discont),
       atomic_load(&r->end_flag_missed), atomic_load(&r->mid_no_burst), atomic_load(&r->keepalives),
       atomic_load(&r->send_err), qn, r->rcvbuf_got, r->sndbuf_got, atomic_load(&r->sock_drops),
       atomic_load(&r->rx_ret_gap_max_ns) / 1e3, atomic_load(&r->rx_batch_max), a0 & 0xffff, a0 >> 16, a1, a2 & 0xffff,
       a2 >> 16, rtp_on() ? "ring_in_drop16" : "macovf", a3 & 0xffff, a3 >> 16, a4 & 0xffff, wl.cnt ? wl.min : NAN, hist_pct(&wl, 0.01), hist_pct(&wl, 0.5),
       hist_pct(&wl, 0.99), sl.cnt ? sl.min : NAN, hist_pct(&sl, 0.5), sl.cnt ? sl.max : NAN);
  if (r->re.mode) {
    re_t *e = &r->re;
    plog("%s RE state=%d dl_pkts=%" PRIu64 " dl_syms=%" PRIu64 " dl_bad=%" PRIu64 " dl_seq_err=%" PRIu64 " dl_gapflag=%" PRIu64
         " board_re_drops=%u re_missing=%" PRIu64 " re_slot_mismatch=%" PRIu64 " re_timeouts=%" PRIu64 " get=%" PRIu64 "/%" PRIu64
         " fft_ovf_all=%" PRIu64 " fft_ovf_dl=%" PRIu64 " fft_ovf_other=%" PRIu64 " status_pkts=%" PRIu64 " reg_sent=%" PRIu64
         " wseq=%u/%u slips_sent=%" PRIu64 " slip_applied=%" PRIu64 " slip_late=%" PRIu64 " nco_sent=%" PRIu64
         " nco_changed=%" PRIu64 " grid_err=%" PRIu64 " | ul: parks=%" PRIu64 " syms=%" PRIu64 " zero=%" PRIu64 " cut=%" PRIu64
         " late=%" PRIu64 " dummy=%" PRIu64 " iq_writes=%" PRIu64 " no_hold=%" PRIu64 " peak_in=%d peak_out=%d clip=%" PRIu64 "\n",
         tag, e->state, atomic_load(&e->dl_pkts), atomic_load(&e->dl_syms), atomic_load(&e->dl_bad),
         atomic_load(&e->dl_seq_err), atomic_load(&e->dl_gapflag), atomic_load(&e->b_redrops), atomic_load(&e->missing),
         atomic_load(&e->slot_mismatch), atomic_load(&e->timeouts), atomic_load(&e->get_hits), atomic_load(&e->get_calls),
         atomic_load(&e->dl_ovf_all), atomic_load(&e->dl_ovf_used), atomic_load(&e->dl_ovf_all) - atomic_load(&e->dl_ovf_used),
         atomic_load(&e->stat_pkts), atomic_load(&e->reg_sent), atomic_load(&e->wseq_echo), e->wseq,
         atomic_load(&e->slips_sent), atomic_load(&e->slip_applied), atomic_load(&e->slip_late), atomic_load(&e->nco_sent),
         atomic_load(&e->nco_changed), atomic_load(&e->grid_err), atomic_load(&e->parks), atomic_load(&e->ul_syms),
         atomic_load(&e->ul_zero), atomic_load(&e->ul_cut), atomic_load(&e->ul_late), atomic_load(&e->ul_dummy),
         atomic_load(&e->ul_iq_writes), atomic_load(&e->no_hold), atomic_load(&e->ul_peak_in), atomic_load(&e->ul_peak_out),
         atomic_load(&e->ul_clip));
  }
  if (r->u9_board || atomic_load(&r->fab_def_sets))
    plog("%s U9 u9_board=%d fab_defaults=%" PRIu64 " fab_default_frames=%" PRIu64 " fab_pregrid=%d job_pregrid=%" PRIu64
         "/%" PRIu64 "/%" PRIu64 "/%" PRIu64 "\n", tag, r->u9_board, atomic_load(&r->fab_def_sets), atomic_load(&r->fab_def_frames),
         r->fab_pregrid, atomic_load(&r->fab_pregrid_n[0]), atomic_load(&r->fab_pregrid_n[1]), atomic_load(&r->fab_pregrid_n[2]),
         atomic_load(&r->fab_pregrid_n[3]));
  if (g_v10_ssbpart >= 0)
    plog("%s V10 align_defer=%" PRIu64 " align_defer_timeout=%" PRIu64 "\n", tag, atomic_load(&g_v10_align_defer),
         atomic_load(&g_v10_align_defer_to));
  if (g_v10_ssbpart >= 0)
    plog("%s V10 ssbpart=%d part_reads=%" PRIu64 " part_tmo=%" PRIu64 " get_waits=%" PRIu64 " get_tmo=%" PRIu64 " get_wait_max_us=%" PRIu64 "\n",
         tag, g_v10_ssbpart, atomic_load(&g_v10_part_reads), atomic_load(&g_v10_part_tmo), atomic_load(&g_v10_get_waits),
         atomic_load(&g_v10_get_tmo), atomic_load(&g_v10_get_wait_max_us));
  char fz[256];
  int n = 0;
  for (int i = 0; i < 16; i++)
    n += snprintf(fz + n, sizeof fz - n, "%s%" PRIu64, i ? "," : "", r->first_nz_hist[i]);
  plog("%s first_nonzero_symbol_hist=[%s] tx_dgain_db=%d tx_peak_in=%d tx_peak_out=%d tx_clip=%" PRIu64
       " clk_model=%d rx_stale_max_us=%.0f\n", tag, fz,
       r->tx_dgain_db, atomic_load(&r->tx_peak_in), atomic_load(&r->tx_peak_out), atomic_load(&r->tx_clip), r->clk_model,
       (double)atomic_load(&r->clk_stale_max) / r->fs * 1e6);
  if (rtp_on())
    rtp_print(tag);
}

static void *st_thread(void *arg)
{
  rfsoc_t *r = arg;
  pthread_setname_np(pthread_self(), "rfsoc_stat");
  while (atomic_load(&r->run)) {
    for (int i = 0; i < r->stats_s * 10 && atomic_load(&r->run); i++)
      usleep(100000);
    if (atomic_load(&r->run))
      print_stats(r, "STATS");
  }
  return NULL;
}

/* ------------------------------------------------------------------ openair0 entry points */

static int rfsoc_start(openair0_device_t *dev)
{
  rfsoc_t *r = dev->priv;
  char rep[512], cmd[512];
  /* lock our buffers before the sockets and RT threads exist */
  if (mlock(r->ring, RING_SZ * 4ull) || mlock(r->txq, sizeof(txpkt_t) * TXQ_SZ))
    plog("mlock of the ring / queue failed (%s), continuing\n", strerror(errno));
  else
    plog("ring (%u samples) and TX queue (%d packets) locked in memory\n", RING_SZ, TXQ_SZ);

  /* sockets */
  pthread_attr_t at;
  pthread_attr_init(&at);
  pthread_attr_setstacksize(&at, 512 << 10);
  int one = 1;
  if (rtp_on()) {
    /* the ring instead of the RX / TX sockets. Nothing is ever sent on it. The ring thread replaces rx_thread (port
      50130) and fab_rec_thread (port 50132); the pacer (tx_thread) and the UL sender stay as producers of the ring
      sender. */
    r->rx_sock = -1;
    r->tx_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (r->tx_sock < 0 || rtp_start(r)) {
      plog("ERROR: ring transport not started\n");
      return -1;
    }
    atomic_store(&r->run, 1);
    pthread_create(&r->tx_thr, &at, tx_thread, r);
    pthread_create(&r->st_thr, &at, st_thread, r);
    goto ring_up;
  }
  r->rx_sock = socket(AF_INET, SOCK_DGRAM, 0);
  r->tx_sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (r->rx_sock < 0 || r->tx_sock < 0) {
    plog("socket: %s\n", strerror(errno));
    return -1;
  }
  setsockopt(r->rx_sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  int req = r->rcvbuf_req;
  if (setsockopt(r->rx_sock, SOL_SOCKET, SO_RCVBUFFORCE, &req, sizeof req) < 0) {
    plog("SO_RCVBUFFORCE %d not permitted (%s; needs CAP_NET_ADMIN), falling back to SO_RCVBUF (capped at rmem_max)\n",
         req, strerror(errno));
    setsockopt(r->rx_sock, SOL_SOCKET, SO_RCVBUF, &req, sizeof req);
  }
  socklen_t sl = sizeof r->rcvbuf_got;
  getsockopt(r->rx_sock, SOL_SOCKET, SO_RCVBUF, &r->rcvbuf_got, &sl);
  int sreq = 4 << 20;
  if (setsockopt(r->tx_sock, SOL_SOCKET, SO_SNDBUFFORCE, &sreq, sizeof sreq) < 0)
    setsockopt(r->tx_sock, SOL_SOCKET, SO_SNDBUF, &sreq, sizeof sreq);
  sl = sizeof r->sndbuf_got;
  getsockopt(r->tx_sock, SOL_SOCKET, SO_SNDBUF, &r->sndbuf_got, &sl);
  plog("socket buffers read back: rcvbuf requested %d, effective %d B = ~%d datagrams at ~16 kB "
       "truesize (loopback) = ~%.2f ms at %.2f MS/s; sndbuf %d B\n",
       req, r->rcvbuf_got, r->rcvbuf_got / 16640, (r->rcvbuf_got / 16640) * 1920 / r->fs * 1e3, r->fs / 1e6,
       r->sndbuf_got);
  struct timeval tv = {.tv_sec = 0, .tv_usec = 100000};
  setsockopt(r->rx_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(r->host_port)};
  inet_pton(AF_INET, r->bind_ip, &a.sin_addr);
  /* the RX thread exists (and has settled) before bind, so the small socket buffer never waits for thread creation
     (with OAI's mlockall(MCL_FUTURE) a new 8 MB stack is pre-faulted: milliseconds) or the control exchange */
  atomic_store(&r->run, 1);
  pthread_create(&r->rx_thr, &at, rx_thread, r);
  pthread_create(&r->tx_thr, &at, tx_thread, r);
  pthread_create(&r->st_thr, &at, st_thread, r);
  usleep(50000);
  if (bind(r->rx_sock, (struct sockaddr *)&a, sizeof a) < 0) {
    plog("bind %s:%d: %s\n", r->bind_ip, r->host_port, strerror(errno));
    return -1;
  }
ring_up:
  ts_init(r);
  memset(&r->board_addr, 0, sizeof r->board_addr);
  r->board_addr.sin_family = AF_INET;
  r->board_addr.sin_port = htons(r->board_port);
  inet_pton(AF_INET, r->data_ip, &r->board_addr.sin_addr);

  /* control link */
  r->ctrl_sock = -1;
  if (!r->no_ctrl) {
    r->ctrl_sock = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in c = {.sin_family = AF_INET, .sin_port = htons(r->ctrl_port)};
    inet_pton(AF_INET, r->ctrl_ip, &c.sin_addr);
    if (connect(r->ctrl_sock, (struct sockaddr *)&c, sizeof c) < 0) {
      plog("ERROR: control link to %s:%d: %s (set rfsoc_ue.no_ctrl=1 for a board started by hand)\n", r->ctrl_ip,
           r->ctrl_port, strerror(errno));
      return -1;
    }
    setsockopt(r->ctrl_sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    snprintf(cmd, sizeof cmd, "HELLO wire=%u bit=%s rate=%.0f host_ip=%s host_port=%d cap_port=%d", UQ1_VERSION,
             r->re.mode ? "ue_u4" : "ue_u3", r->fs, r->bind_ip, r->host_port, r->cap_port);
    if (ctl_cmd(r, cmd, rep, sizeof rep)) {
      plog("ERROR: HELLO refused: %s\n", rep);
      return -1;
    }
    plog("control: %s\n", rep);
    r->u9_board = strstr(rep, " rec_port=") != NULL; /* a daemon */
    openair0_config_t *cfg = dev->openair0_cfg;
    snprintf(cmd, sizeof cmd,
             "CONFIG rate=%.0f rx_freq=%.0f tx_freq=%.0f rx_gain=%.1f tx_gain=%.1f lead_ns=10000 lag_ns=500 loop=%d "
             "long_burst=%d test=%d tx_enable=%d",
             r->fs, cfg->rx_freq[0], cfg->tx_freq[0], cfg->rx_gain[0], cfg->tx_gain[0], r->loop, r->long_burst,
             r->test, r->tx_enable);
    if (ctl_cmd(r, cmd, rep, sizeof rep)) {
      plog("ERROR: CONFIG refused: %s\n", rep);
      return -1;
    }
    plog("control: %s\n", rep);
    char *p = strstr(rep, "tx_sample_advance=");
    if (p) {
      r->tx_sample_advance = atoi(p + 18);
      cfg->tx_sample_advance = r->tx_sample_advance;
    }
    fab_defaults_write(r, "CONFIG");
  }

  if (r->ctrl_sock >= 0) {
    if (ctl_cmd(r, "START", rep, sizeof rep)) {
      plog("ERROR: START refused: %s\n", rep);
      return -1;
    }
    plog("control: %s\n", rep);
    pthread_create(&r->ctl_thr, &at, ctl_thread, r);
  }
  /* wait <= 2 s for the first RX packet */
  for (int i = 0; i < 200 && !atomic_load(&r->started); i++)
    usleep(10000);
  if (!atomic_load(&r->started)) {
    plog("ERROR: no RX_IQ packet from %s within 2 s (board / emulator running? host_port %d)\n", r->data_ip,
         r->host_port);
    return -1;
  }
  plog("RX stream up: first ts %" PRId64 "\n", r->first_ts);
  fab_defaults_write(r, "START"); /* again, now that the board's 10G path certainly runs */
  c6_defaults_written_now(r, 1); /* START reset ue_refork (all-ones, SSB_ONLY 0): the C6 timeline knows it */
  ew_start(r); /* START cleared ue_refork's TICKLEAD: EARLY's lead written again (if the glue asked for one) */
  return 0;
}

static void syncwin_hint(rfsoc_t *r)
{
  static const char m[8] = {'V', '1', '0', 'B', 0, 0, 0, 0};
  if (rtp_on()) /* no relay on the ring (and an 8-byte frame would be refused by ue_ringr's length rule) */
    return;
  if (sendto(r->tx_sock, m, sizeof m, 0, (struct sockaddr *)&r->board_addr, sizeof r->board_addr) == (ssize_t)sizeof m)
    atomic_fetch_add(&r->syncwin_hints, 1);
}

/* wait for 2 frames + 1 slot of gap-free samples at or after the cursor; move the cursor to their start */
static void syncwin_wait(rfsoc_t *r)
{
  const int64_t W = 2 * (int64_t)r->spf + r->spf / 20;
  const uint64_t t0 = now_ns();
  uint64_t t_hint = t0;
  int64_t start = 0, head = 0;
  bool ok = false;
  pthread_mutex_lock(&r->rd_mtx);
  atomic_fetch_add(&r->rd_waiting, 1);
  for (;;) {
    head = atomic_load_explicit(&r->rx_head, memory_order_acquire);
    const int64_t rs = atomic_load(&r->run_start);
    start = rs > r->cursor ? rs : r->cursor;
    if (head - start >= W) {
      ok = true;
      break;
    }
    const uint64_t t = now_ns();
    if (t - t0 > (uint64_t)r->syncwin_ms * 1000000ull)
      break;
    if (t - t_hint > 400000000ull) { /* the hint (UDP) may be lost: repeat it */
      syncwin_hint(r);
      t_hint = t;
    }
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += 2000000;
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    pthread_cond_timedwait(&r->rd_cond, &r->rd_mtx, &ts);
  }
  atomic_fetch_sub(&r->rd_waiting, 1);
  pthread_mutex_unlock(&r->rd_mtx);
  atomic_store(&r->syncwin_pending, 0);
  if (ok) {
    atomic_fetch_add(&r->syncwin_ok, 1);
    plog("v10 syncwin: %.1f ms gap-free from ts %" PRId64 " after %.0f ms; cursor %" PRId64 " -> %" PRId64 " (+%.2f ms)\n",
         (head - start) * 1e3 / r->fs, start, (now_ns() - t0) / 1e6, r->cursor, start, (start - r->cursor) * 1e3 / r->fs);
    r->cursor = start;
  } else {
    atomic_fetch_add(&r->syncwin_to, 1);
    plog("v10 syncwin: TIMEOUT after %d ms (no 2-frame gap-free stretch; run start %" PRId64 ", head %" PRId64 ", cursor %" PRId64
         "): this sync attempt reads what is there\n", r->syncwin_ms, (int64_t)atomic_load(&r->run_start), head, r->cursor);
  }
}

static int rfsoc_read(openair0_device_t *dev, openair0_timestamp_t *ptimestamp, void **buff, int nsamps, int nant)
{
  rfsoc_t *r = dev->priv;
  if (nant != 1) {
    plog("ERROR: trx_read with %d antennas (the UE is 1x1)\n", nant);
    return -1;
  }
  atomic_fetch_add(&r->rd_calls, 1);
  if (!r->cursor_valid) {
    while (!atomic_load(&r->started))
      usleep(1000);
    r->cursor = r->first_ts;
    r->cursor_valid = true;
  }
  if (r->re.state == RE_ST_S2) {
    /* RE-only: no samples exist; the read is paced by the arrival of the hinted slot's REs and OAI's buffer is not
      touched. The cursor keeps OAI's sample arithmetic, so its timestamps stay consistent. */
    if (r->re.hint_pending) {
      r->re.hint_pending = false;
      if (!c6_dev_read(r) && !ew_read_dev(r)) /* a NO / MAYBE slot never waits for REs */
        re_wait_slot(r);
    }
    *ptimestamp = r->cursor;
    r->cursor += nsamps;
    atomic_fetch_add(&r->rd_samps, nsamps);
    ts_read(r, *ptimestamp, nsamps);
    return nsamps;
  }
  if (r->syncwin_ms && atomic_load(&r->syncwin_pending))
    syncwin_wait(r);
  const bool hint = r->re.hint_pending;
  r->re.hint_pending = false;
  if (r->re.resync_cursor) { /* back from RE-only: restart on the first fresh RX_IQ samples */
    uint64_t t0 = now_ns();
    while (atomic_load(&r->rx_pkts) < r->re.resync_pkts + 4 && now_ns() - t0 < 1000000000ull)
      usleep(200);
    r->cursor = atomic_load_explicit(&r->rx_head, memory_order_acquire);
    r->re.resync_cursor = false;
    r->rd_zf_on = false; /* the restart ends any zero-fill event */
    plog("RE: IQ stream resumed, read cursor restarted at %" PRId64 "\n", r->cursor);
  }
  int64_t need = r->cursor + nsamps;
  int64_t head = atomic_load_explicit(&r->rx_head, memory_order_acquire);
  if (head < need) {
    uint64_t t0 = now_ns();
    pthread_mutex_lock(&r->rd_mtx);
    atomic_fetch_add(&r->rd_waiting, 1);
    while ((head = atomic_load_explicit(&r->rx_head, memory_order_acquire)) < need) {
      struct timespec ts;
      clock_gettime(CLOCK_REALTIME, &ts);
      ts.tv_nsec += 2000000;
      if (ts.tv_nsec >= 1000000000) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000;
      }
      pthread_cond_timedwait(&r->rd_cond, &r->rd_mtx, &ts);
      if (now_ns() - t0 > 1000000000ull) {
        atomic_fetch_sub(&r->rd_waiting, 1);
        pthread_mutex_unlock(&r->rd_mtx);
        plog("ERROR: RFSoC RX stream lost (no samples for 1 s at ts %" PRId64 ")\n", r->cursor);
        return 0; /* OAI asserts on the short read */
      }
    }
    atomic_fetch_sub(&r->rd_waiting, 1);
    pthread_mutex_unlock(&r->rd_mtx);
    uint64_t w = now_ns() - t0;
    if (w > atomic_load(&r->rd_wait_ns_max))
      atomic_store(&r->rd_wait_ns_max, w);
  }
  /* shadow: OAI demodulates right after this read, so the slot's REs must be in as well (the board's FFT output
     trails the samples by its pipeline latency); bounded by re_timeout */
  if (r->re.state == RE_ST_ON && hint) {
    re_shadow_wait(r);
    head = atomic_load_explicit(&r->rx_head, memory_order_acquire);
  }
  int64_t oldest_ok = head - (int64_t)RING_SZ + r->spf;
  int64_t z = 0; /* samples of this read delivered as zeros */
  /* overrun: the reader fell more than (ring - 1 frame) behind, the oldest samples it wants are overwritten. They are
    delivered as ZEROS under their own timestamps, so the timeline OAI sees stays continuous. OAI's TX timestamps
    are RX timestamp + offset, and its TX write-reorder queue (common_lib.c writerEnqueue, MAX_GAP 100 samples, 20
    entries) waits for every timestamp: the old jump left a TX gap it never closed -> AssertFatal "Write queue
    full" 20 slots later. Same rule as a gap in the RX packet stream (zero-filled, counted). OAI then catches up by
    reading faster than real time; its UL writes for the missed span are late and dropped by the pacer (host_late).
    Counted: rd_zfill (events), rd_zfill_samps; one ERROR line when an event starts, one line when the reader is
    back on valid samples. */
  if (r->cursor < oldest_ok) {
    z = oldest_ok - r->cursor < (int64_t)nsamps ? oldest_ok - r->cursor : (int64_t)nsamps;
    if (!r->rd_zf_on) {
      r->rd_zf_on = true;
      r->rd_zf_ts0 = r->cursor;
      r->rd_zf_ev = 0;
      atomic_fetch_add(&r->rd_zfill, 1);
      plog("ERROR: reader overrun at ts %" PRId64 ": %.2f ms behind the RX head (ring %.2f ms, 1 frame kept free): the "
           "overwritten samples are delivered as zeros, timestamps stay continuous (no jump)\n",
           r->cursor, (head - r->cursor) * 1e3 / r->fs, RING_SZ * 1e3 / r->fs);
    }
    r->rd_zf_ev += z;
    atomic_fetch_add(&r->rd_zfill_samps, (uint64_t)z);
  } else if (r->rd_zf_on) {
    r->rd_zf_on = false;
    plog("reader overrun over: %" PRId64 " samples (%.2f ms) from ts %" PRId64 " were delivered as zeros; now %.2f ms "
         "behind the RX head\n", r->rd_zf_ev, r->rd_zf_ev * 1e3 / r->fs, r->rd_zf_ts0, (head - r->cursor) * 1e3 / r->fs);
  }
  if (z)
    memset(buff[0], 0, (size_t)z * 4);
  if (z < nsamps) {
    const int64_t c0 = r->cursor + z; /* the first sample taken from the ring */
    const uint32_t n = (uint32_t)(nsamps - z);
    uint32_t *dst = (uint32_t *)buff[0] + z;
    uint32_t a = (uint32_t)c0 & RING_MASK;
    uint32_t first = n < RING_SZ - a ? n : RING_SZ - a;
    memcpy(dst, r->ring + a, first * 4ull);
    if (first < n)
      memcpy(dst + first, r->ring, (n - first) * 4ull);
    /* check the RX thread did not lap us during the copy */
    if (atomic_load_explicit(&r->rx_head, memory_order_acquire) - (int64_t)RING_SZ > c0)
      atomic_fetch_add(&r->rd_overrun, 1);
  }
  *ptimestamp = r->cursor;
  r->cursor += nsamps;
  atomic_fetch_add(&r->rd_samps, nsamps);
  ts_read(r, *ptimestamp, nsamps);
  return nsamps;
}

static int rfsoc_write(openair0_device_t *dev, openair0_timestamp_t ts, void **buff, int nsamps, int nant, int flags)
{
  rfsoc_t *r = dev->priv;
  if (nant != 1) {
    plog("ERROR: trx_write with %d antennas (the UE is 1x1)\n", nant);
    return -1;
  }
  int flag = flags & 0xf;
  atomic_fetch_add(&r->wr_calls, 1);
  atomic_fetch_add(&r->wr_samps, nsamps);
  if (r->tf_buf || !r->tx_enable || flag == TX_BURST_INVALID)
    return nsamps;
  int64_t tag = (int64_t)ts - r->tx_sample_advance - r->cl_sample_advance;
  if (re_mode() & 8) { /* uplink through RE_UL */
    re_note_t nt;
    if (re_note_take(r, (int64_t)ts, nsamps, &nt)) {
      if (nt.kind == RE_NOTE_DUMMY) {
        atomic_fetch_add(&r->re.ul_dummy, 1);
        return nsamps;
      }
      pthread_mutex_lock(&r->txq_mtx);
      hist_add(&r->wr_lead, samps_to_us(r, tag - board_now(r)));
      re_ul_write(r, &nt, tag, nsamps, flag);
      pthread_mutex_unlock(&r->txq_mtx);
      pthread_cond_signal(&r->tx_cond);
      return nsamps;
    }
    atomic_fetch_add(&r->re.ul_iq_writes, 1);
    pthread_mutex_lock(&r->txq_mtx);
    if (flag == TX_BURST_END || flag == TX_BURST_START_AND_END || flag == TX_BURST_END_NO_TIME_SPEC || flag == TX_BURST_START)
      re_burst_end(r);
    pthread_mutex_unlock(&r->txq_mtx);
    flag = TX_BURST_START_AND_END;
  }
  pthread_mutex_lock(&r->txq_mtx);
  hist_add(&r->wr_lead, samps_to_us(r, tag - board_now(r)));
  bool start = (flag == TX_BURST_START || flag == TX_BURST_START_AND_END);
  burst_write(r, tag, (const uint32_t *)buff[0], nsamps, flag);
  /* first non-zero histogram: offset of the first non-zero sample from the burst start, in symbols; 15 = none in the
    START write */
  if (start) {
    const uint32_t *s = buff[0];
    int i = 0;
    while (i < nsamps && s[i] == 0)
      i++;
    int sym = (int)((double)i / (r->fs * 1e-3 / 2 / 14)); /* 30 kHz: 14 symbols per 0.5 ms */
    if (i == nsamps)
      sym = 15;
    if (sym > 15)
      sym = 15;
    r->first_nz_hist[sym]++;
  }
  r->open_pkt = -1; /* publish everything written so far */
  pthread_mutex_unlock(&r->txq_mtx);
  pthread_cond_signal(&r->tx_cond);
  return nsamps;
}

static int rfsoc_set_freq(openair0_device_t *dev, openair0_config_t *cfg)
{
  rfsoc_t *r = dev->priv;
  pthread_mutex_lock(&r->ctl_mtx);
  r->rx_freq = cfg->rx_freq[0];
  r->tx_freq = cfg->tx_freq[0];
  r->freq_pending = true;
  pthread_cond_signal(&r->ctl_cond);
  pthread_mutex_unlock(&r->ctl_mtx);
  if (r->ctrl_sock < 0)
    plog("set_freq rx %.0f tx %.0f (no control link: logged only)\n", cfg->rx_freq[0], cfg->tx_freq[0]);
  return 0;
}

static int rfsoc_set_gains(openair0_device_t *dev, openair0_config_t *cfg)
{
  rfsoc_t *r = dev->priv;
  double g = cfg->rx_gain[0] - cfg->rx_gain_offset[0];
  int ret = 0;
  if (g > r->rx_gain_max) {
    ret = (int)floor(r->rx_gain_max - g); /* negative excess (nr-ue-ru.c:417-423) */
    g = r->rx_gain_max;
  }
  double att = r->rx_gain_max - g;
  if (att > 27)
    att = 27;
  pthread_mutex_lock(&r->ctl_mtx);
  r->rx_gain = g;
  r->tx_gain = cfg->tx_gain[0];
  r->gain_pending = true;
  pthread_cond_signal(&r->ctl_cond);
  pthread_mutex_unlock(&r->ctl_mtx);
  plog("set_gains rx %.1f dB -> DSA %.0f dB (ret %d)\n", g, att, ret);
  return ret;
}

static int rfsoc_get_stats(openair0_device_t *dev)
{
  print_stats(dev->priv, "FINAL");
  return 0;
}

static int rfsoc_reset_stats(openair0_device_t *dev)
{
  rfsoc_t *r = dev->priv;
  print_stats(r, "RESET");
  atomic_store(&r->rx_gap_events, 0);
  atomic_store(&r->rx_gap_samps, 0);
  atomic_store(&r->rx_old, 0);
  atomic_store(&r->host_late, 0);
  atomic_store(&r->rd_jumps, 0);
  atomic_store(&r->rd_zfill, 0);
  atomic_store(&r->rd_zfill_samps, 0);
  return 0;
}

static int rfsoc_stop(openair0_device_t *dev)
{
  rfsoc_t *r = dev->priv;
  char rep[256];
  /* the switches all off while the 10G path still runs (boards only, as at CONFIG / START). */
  fab_defaults_write(r, "STOP");
  usleep(2000); /* the three REG_WRITE frames reach the board before the stream stops */
  if (r->ctrl_sock >= 0)
    ctl_cmd(r, "STOP", rep, sizeof rep);
  return 0;
}

static void rfsoc_end(openair0_device_t *dev)
{
  rfsoc_t *r = dev->priv;
  if (!r || !atomic_load(&r->run))
    return;
  atomic_store(&r->run, 0);
  pthread_cond_broadcast(&r->tx_cond);
  pthread_cond_broadcast(&r->ctl_cond);
  if (!rtp_on())
    pthread_join(r->rx_thr, NULL);
  pthread_join(r->tx_thr, NULL);
  pthread_join(r->st_thr, NULL);
  ts_end(r);
  if (r->ctrl_sock >= 0) {
    pthread_join(r->ctl_thr, NULL);
    char rep[256];
    ctl_cmd(r, "BYE", rep, sizeof rep);
    close(r->ctrl_sock);
  }
  print_stats(r, "END");
  if (rtp_on())
    rtp_end(); /* after the last REG_WRITE / BYE: the sender drains its queues first */
  if (r->rx_sock >= 0)
    close(r->rx_sock);
  close(r->tx_sock);
}

int device_init(openair0_device_t *dev, openair0_config_t *cfg)
{
  rfsoc_t *r = calloc(1, sizeof *r);
  opt_t o[] = {
      {"ctrl_ip", 's', r->ctrl_ip, sizeof r->ctrl_ip, "192.168.2.120", 0},
      {"ctrl_port", 'i', &r->ctrl_port, 0, NULL, UQ1_CTRL_PORT},
      {"data_ip", 's', r->data_ip, sizeof r->data_ip, "192.168.10.130", 0},
      {"bind_ip", 's', r->bind_ip, sizeof r->bind_ip, "0.0.0.0", 0},
      {"host_port", 'i', &r->host_port, 0, NULL, UQ1_HOST_PORT},
      {"board_port", 'i', &r->board_port, 0, NULL, UQ1_BOARD_PORT},
      {"cap_port", 'i', &r->cap_port, 0, NULL, UQ1_CAP_PORT},
      {"tx_lead_us", 'i', &r->tx_lead_us, 0, NULL, 500},
      {"tx_min_us", 'i', &r->tx_min_us, 0, NULL, 50},
      {"tx_cap_mbps", 'i', &r->tx_cap_mbps, 0, NULL, 6000},
      {"tx_cap_burst", 'i', &r->tx_cap_burst, 0, NULL, 8},
      {"rx_delay_us", 'i', &r->rx_delay_us, 0, NULL, 30},
      {"rx_core", 'i', &r->rx_core, 0, NULL, -1},
      {"tx_core", 'i', &r->tx_core, 0, NULL, -1},
      {"tx_enable", 'i', &r->tx_enable, 0, NULL, 1},
      {"loop", 'i', &r->loop, 0, NULL, 0},
      {"rx_gain_max", 'i', &r->rx_gain_max, 0, NULL, 110},
      {"long_burst", 'i', &r->long_burst, 0, NULL, 0},
      /* digital TX gain in dB, applied (with saturation) when OAI's samples are copied into packets: OAI's UE sends at a
        fixed amplitude (AMP = 512 per RE) and leaves the level to the radio's analog gain */
      {"tx_dgain_db", 'i', &r->tx_dgain_db, 0, NULL, 0},
      {"clk_model", 'i', &r->clk_model, 0, NULL, 1},
      {"tx_file", 's', r->tx_file, sizeof r->tx_file, "", 0},
      /* test=1 asks the board for test mode (needs ue_radiod --allow-test-mode; front ends off): with long_burst=-1 the
        2-slot long-burst cut is off, so a tx_file plays continuously */
      {"test", 'i', &r->test, 0, NULL, 0},
      {"no_ctrl", 'i', &r->no_ctrl, 0, NULL, 0},
      {"stats_s", 'i', &r->stats_s, 0, NULL, 10},
      {"rt_prio", 'i', &r->rt_prio, 0, NULL, 80},
      {"rcvbuf", 'i', &r->rcvbuf_req, 0, NULL, 32 << 20},
      /* RE path: 0 = off, 1 = shadow, observe only, 2 = shadow, REs used, 3 = RE-only */
      {"re_mode", 'i', &r->re.mode, 0, NULL, 0},
      {"re_s2_frames", 'i', &r->re.s2_frames, 0, NULL, 20},   /* frames of shadow before IQ is switched off */
      {"re_tx_min_us", 'i', &r->re.tx_min_us, 0, NULL, 250},  /* an RE_UL symbol leaves the host >= this before ts */
      {"re_timeout_us", 'i', &r->re.timeout_us, 0, NULL, 400}, /* RE-only: wait this long after the slot end for its REs */
      {"re_ul", 'i', &r->re.ul_opt, 0, NULL, 1},              /* 0 = uplink stays on TX_IQ even in modes 2 / 3 */
      {"re_cmp", 'i', &r->re.cmp, 0, NULL, 1},                /* shadow compare (ue_re.c) while IQ flows */
      {"re_log", 'i', &r->re.log, 0, NULL, 0},
      {"ts_log", 'i', &r->ts_log, 0, NULL, 0},
      {"ts_file", 's', r->ts_file, sizeof r->ts_file, "rx_ts.bin", 0},
      {"fab_defaults", 'i', &r->fab_defaults, 0, NULL, 1},
      {"fab_pregrid", 'i', &r->fab_pregrid, 0, NULL, 1},
  };
  int no = sizeof o / sizeof o[0];
  opts_defaults(r, o, no);
  opts_from_env(o, no);
  opts_from_oai(o, no);
  if (rtp_on() && !strcmp(r->ctrl_ip, "192.168.2.120")) { /* the UE runs on the board: the daemon is local */
    snprintf(r->ctrl_ip, sizeof r->ctrl_ip, "127.0.0.1");
    plog("ring transport: control link to the local ue_radiod (ctrl_ip 127.0.0.1; set rfsoc_ue.ctrl_ip to override)\n");
  }
  { /* RFSOC_UE_TX_KICK=always (default, every RX batch wakes the pacer) | need (ring transport only) */
    const char *tk = getenv("RFSOC_UE_TX_KICK");
    if (tk && strcmp(tk, "always") && strcmp(tk, "need"))
      plog("WARNING: RFSOC_UE_TX_KICK=%s unknown (always | need): always\n", tk);
    r->tx_kick_need = tk && !strcmp(tk, "need") && rtp_on();
    if (tk && !strcmp(tk, "need") && !rtp_on())
      plog("RFSOC_UE_TX_KICK=need applies to the ring transport only: UDP keeps always\n");
    else if (tk)
      plog("tx kick: %s\n", r->tx_kick_need ? "need (RX batch end wakes the pacer only when it waits on RX-driven board time)" : "always");
  }
  { /* the 1G relay's sync window (see syncwin_wait) */
    const char *sw = getenv("RFSOC_UE_V10_SYNCWIN");
    r->syncwin_ms = sw ? atoi(sw) : 0;
    if (r->syncwin_ms)
      plog("v10 syncwin ON: each sync attempt asks the relay for a gap-free IQ burst and waits <= %d ms for 2 frames of it\n",
           r->syncwin_ms);
    const char *aw = getenv("RFSOC_UE_V10_ALIGNWAIT");
    g_v10_alignwait_ms = aw ? atoi(aw) : 0;
    const char *as = getenv("RFSOC_UE_V10_ALIGNSETTLE");
    g_v10_alignsettle_ms = as ? atoi(as) : 0;
    if (g_v10_alignwait_ms > 0)
      plog("v10 alignwait ON: with C6-early the ALIGN waits <= %d ms for the glue's grid mask, then %d ms more (settle)\n",
           g_v10_alignwait_ms, g_v10_alignsettle_ms);
    const char *sp = getenv("RFSOC_UE_V10_SSBPART");
    g_v10_ssbpart = sp && *sp ? atoi(sp) : -1;
    if (g_v10_ssbpart > 12) g_v10_ssbpart = 12;
    if (g_v10_ssbpart >= 0)
      plog("ssbpart ON: the S2 read of an SSB slot returns at symbol %d; later symbols are waited for in re_get\n", g_v10_ssbpart);
  }
  r->clk_t0 = now_ns();
  r->tx_dgain_q8 = (int32_t)lround(256.0 * pow(10.0, r->tx_dgain_db / 20.0));
  r->tx_dgain_q10 = (int32_t)lround(1024.0 * pow(10.0, r->tx_dgain_db / 20.0));
  if (r->tx_dgain_q10 < 0 || r->tx_dgain_q10 > 0xFFFF)
    r->tx_dgain_q10 = 0xFFFF; /* the fabric's field: unsigned 16 bit */
  if (r->tx_dgain_db)
    plog("digital TX gain %d dB (x%.2f), saturating\n", r->tx_dgain_db, r->tx_dgain_q8 / 256.0);

  plog("librfsoc_ue (UQ1 wire v%u, header %u B): rate %.0f, rx/tx channels %d/%d, duplex %s, "
       "data %s:%d <- host :%d, ctrl %s, tx_lead %d us, tx_min %d us, cap %d Mb/s burst %d\n",
       UQ1_VERSION, UQ1_HDR_LEN, cfg->sample_rate, cfg->rx_num_channels, cfg->tx_num_channels,
       cfg->duplex_mode == duplex_mode_TDD ? "TDD" : "FDD", r->data_ip, r->board_port, r->host_port,
       r->no_ctrl ? "none (no_ctrl)" : r->ctrl_ip, r->tx_lead_us, r->tx_min_us, r->tx_cap_mbps, r->tx_cap_burst);
  if (cfg->sample_rate != 61.44e6 && cfg->sample_rate != 122.88e6) {
    plog("ERROR: sample rate %.0f not offered by the board (61.44 or 122.88 MS/s only; run nr-uesoftmodem without -E)\n",
         cfg->sample_rate);
    return -1;
  }
  if (cfg->rx_num_channels != 1 || cfg->tx_num_channels != 1) {
    plog("ERROR: %d RX / %d TX channels requested; U3 is 1x1 (UD5): use --ue-nb-ant-rx 1 --ue-nb-ant-tx 1\n",
         cfg->rx_num_channels, cfg->tx_num_channels);
    return -1;
  }
  if (cfg->duplex_mode != duplex_mode_TDD) {
    plog("ERROR: FDD requested; the board's PA gate needs TDD bursts (U3-A10)\n");
    return -1;
  }
  if (get_softmodem_params && get_softmodem_params() && get_softmodem_params()->continuous_tx) {
    plog("ERROR: --continuous-tx is not supported (U3-A10)\n");
    return -1;
  }
  r->fs = cfg->sample_rate;
  r->spf = (int)(r->fs / 100);
  r->cl_sample_advance = cfg->command_line_sample_advance;
  r->tx_sample_advance = 0; /* calibration from the board's CONFIG reply; 0 for the emulator */
  cfg->tx_sample_advance = 0;
  r->ring = aligned_alloc(64, RING_SZ * 4ull);
  r->txq = aligned_alloc(64, sizeof(txpkt_t) * TXQ_SZ);
  if (!r->ring || !r->txq) {
    plog("ERROR: out of memory\n");
    return -1;
  }
  memset(r->ring, 0, RING_SZ * 4ull);
  memset(r->txq, 0, sizeof(txpkt_t) * TXQ_SZ);
  r->open_pkt = r->last_pkt = -1;
  pthread_mutex_init(&r->ctl_io_mtx, NULL);
  pthread_mutex_init(&r->re.send_mtx, NULL);
  pthread_mutex_init(&r->re.note_mtx, NULL);
  r->re.last_first = -1;
  if (r->re.mode) {
    r->re.ring = aligned_alloc(64, (size_t)RE_SYMS * RE_MAXN * 4);
    r->re.ts_tbl = calloc(RE_MAXN, 4);
    bool ok = r->re.ring && r->re.ts_tbl;
    for (int i = 0; i < RE_NHOLD && ok; i++)
      ok = (r->re.hold[i].g = calloc(14 * RE_MAXN, 4)) != NULL;
    if (!ok) {
      plog("ERROR: out of memory (RE ring)\n");
      return -1;
    }
    memset(r->re.ring, 0, (size_t)RE_SYMS * RE_MAXN * 4);
    plog("RE path 1.1: re_mode %d (%s), s2 after %d frames, re_tx_min %d us, re_timeout %d us, re_ul %d, re_cmp %d\n",
         r->re.mode, r->re.mode == 1 ? "S0 shadow-observe" : r->re.mode == 2 ? "S1 shadow-use" : "S2 RE-only",
         r->re.s2_frames, r->re.tx_min_us, r->re.timeout_us, r->re.ul_opt, r->re.cmp);
  }
  g_r = r;
  pthread_mutex_init(&r->rd_mtx, NULL);
  pthread_cond_init(&r->rd_cond, NULL);
  pthread_mutex_init(&r->txq_mtx, NULL);
  pthread_cond_init(&r->tx_cond, NULL);
  pthread_mutex_init(&r->ctl_mtx, NULL);
  pthread_cond_init(&r->ctl_cond, NULL);
  r->tb_rate_Bps = r->tx_cap_mbps * 1e6 / 8.0;
  r->tb_depth = r->tx_cap_burst * (double)uq1_wire_bytes(UQ1_MAX_SAMPS);
  r->tb_tokens = r->tb_depth;
  if (r->tx_file[0]) {
    FILE *f = fopen(r->tx_file, "rb");
    if (!f) {
      plog("ERROR: tx_file %s: %s\n", r->tx_file, strerror(errno));
      return -1;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    r->tf_len = sz / 4;
    r->tf_buf = malloc(r->tf_len * 4);
    if (fread(r->tf_buf, 4, r->tf_len, f) != r->tf_len) {
      plog("ERROR: tx_file short read\n");
      fclose(f);
      return -1;
    }
    fclose(f);
    plog("tx_file test mode: %zu samples looped as one burst; OAI's writes ignored (U3-A11a)\n", r->tf_len);
  }

  dev->priv = r;
  dev->type = USRP_X300_DEV; /* closest entry of OAI's fixed device list; OAI only prints it */
  dev->trx_start_func = rfsoc_start;
  dev->trx_read_func = rfsoc_read;
  dev->trx_write_func = rfsoc_write;
  dev->trx_set_freq_func = rfsoc_set_freq;
  dev->trx_set_gains_func = rfsoc_set_gains;
  dev->trx_get_stats_func = rfsoc_get_stats;
  dev->trx_reset_stats_func = rfsoc_reset_stats;
  dev->trx_stop_func = rfsoc_stop;
  dev->trx_end_func = rfsoc_end;
  dev->trx_write_init = NULL;
  dev->get_timestamp = NULL;
  dev->trx_config_func = NULL;
  dev->trx_ctlsend_func = NULL;
  dev->trx_ctlrecv_func = NULL;
  dev->trx_set_beams = NULL;
  dev->openair0_cfg = cfg;
  return 0;
}
#include "rfsoc_ue_fab.h"
#include "rfsoc_ue_early.h" /* the early slot start P13 (inactive until the glue decides a slot early) */
#include "rfsoc_ue_c6.h" /* HOSTMASK timeline, RE-read classes, paced read (inactive until ue_fab_tp_c6_on) */
#include "rfsoc_ue_ring.h" /* the DMA ring transport (inactive unless RFSOC_UE_TRANSPORT=ring) */
