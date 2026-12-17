/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_split.c: Optional split of the UE into a PHY process and a MAC process (not used on the board).
 */
/*   UE_SPLIT=phy  this process runs the PHY (radio, UE_thread, actors). The PHY->MAC entries of nr_ue_if_module_t
 *                 (dl_indication, ul_indication, slot_indication, meas_ind) become requests to the MAC process; the
 *                 calling PHY thread blocks until CALL_END and itself applies every answer (DL_CONFIG / UL_CONFIG /
 *                 CONFIG_REQ / SYNCH_REQ) with OAI's real PHY functions -- the same thread semantics as the
 *                 synchronous call it replaces. Cross calls outside the table  are patched in nr-ue.c /
 *                 fapi_nr_ue_l1.c and go through ue_split_* below. UE_SPLIT=mac  this process runs RRC / NAS / PDCP /
 *                 RLC / MAC but no radio and no UE_thread. One receiver thread executes the requests strictly in
 *                 order with OAI's real MAC functions; the MAC->PHY entries (scheduled_response, phy_config_request,
 *                 synch_request) become answers to the current request.
 *   unset         unchanged OAI (every hook below is a no-op).
 * Transport: UDP, PHY 127.0.0.1:50110, MAC 127.0.0.1:50111 (UE_SPLIT_PHY_ADDR / UE_SPLIT_MAC_ADDR = "ip:port" to
 * override). Payloads are C struct images (LP64) with pointer fields zeroed and the pointed-to data appended; both
 * processes are the same binary, so the layouts agree (HELLO carries a layout hash anyway).
 * Statistics: every 10 s one "[split]" line per side; UE_SPLIT_STATS=<file> also writes per-request round trips. */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "PHY/defs_nr_UE.h"
#include "NR_IF_Module.h"
#include "NR_MAC_UE/mac_proto.h"
#include "RRC/NR_UE/L2_interface_ue.h"
#include "common/utils/time_manager/time_manager.h"
#include "common/utils/threadPool/notified_fifo.h"
#include "ue_split.h"

void update_harq_status(NR_UE_MAC_INST_t *mac, uint8_t harq_pid, int cw_idx, uint8_t ack_nack); /* NR_IF_Module.c */
extern void (*ue_split_harq_hook)(int mod_id, uint8_t pid, int cw, uint8_t ack);         /* fapi_nr_ue_l1.c */

/* ---------------- wire ---------------- */
#define SPLIT_MAGIC 0x31464555u /* "UEF1" */
enum {
  M_HELLO = 0x01, M_HELLO_ACK = 0x02,
  /* MAC -> PHY answers */
  M_CONFIG_REQ = 0x10, M_SYNCH_REQ = 0x11, M_DL_CONFIG = 0x12, M_UL_CONFIG = 0x13, M_CALL_END = 0x14, M_SYNC_FRAME = 0x15,
  /* PHY -> MAC requests (R = reply expected) and notices */
  M_SLOT_RX = 0x20,   /* R slot_indication(false), preceded on the MAC side by the RRC->MAC queue drain */
  M_SLOT_TX = 0x21,   /*    slot_indication(true) */
  M_DL_IND = 0x22,    /* R  dl_indication: empty (DL scheduler), DCIs, or rx_ind (TB / SSB / measurements) */
  M_UL_IND = 0x23,    /* R  ul_indication */
  M_MEAS_IND = 0x24,  /*    meas_ind */
  M_HARQ_STATUS = 0x25, /*  update_harq_status from the PHY's DL config handler */
  M_RRC_TICK = 0x26,  /*    nr_ue_rrc_timer_trigger */
  M_WAIT_MIB = 0x27,  /* R after initial sync: MAC waits for the RRC's MIB message, answers SYNC_FRAME */
  M_TM_TICK = 0x28,   /*    rfsim PDCP/RLC ms tick */
  M_MAC_STATS = 0x29, /*    print_ue_mac_stats */
};
#define F_REPLY 1

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t version, type;
  uint16_t flags;
  uint32_t len, seq, ref_seq, handle;
  uint16_t hfn, frame;
  uint8_t slot, ue_id;
  uint16_t reserved;
  uint64_t t_tx_ns;
} split_hdr_t; /* 40 bytes */
_Static_assert(sizeof(split_hdr_t) == 40, "header");

#define MAXMSG 65000
static int g_mode; /* 0 off, 1 phy, 2 mac */
static int g_sock = -1;
static struct sockaddr_in g_peer;
static atomic_uint g_seq;
static pthread_mutex_t g_send_mx = PTHREAD_MUTEX_INITIALIZER;

static uint64_t now_ns(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000000000ull + t.tv_nsec;
}

static uint32_t layout_hash(void)
{
  uint32_t v[] = {sizeof(fapi_nr_dl_config_request_t), sizeof(fapi_nr_ul_config_request_pdu_t), sizeof(fapi_nr_dci_indication_t),
                  sizeof(fapi_nr_rx_indication_body_t), sizeof(fapi_nr_config_request_t), sizeof(nr_downlink_indication_t),
                  sizeof(fapi_nr_synch_request_t), offsetof(fapi_nr_ul_config_request_pdu_t, lock)};
  uint32_t h = 2166136261u;
  for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++)
    h = (h ^ v[i]) * 16777619u;
  return h;
}

static void parse_addr(const char *env, const char *def, struct sockaddr_in *a)
{
  const char *s = getenv(env);
  char buf[64];
  snprintf(buf, sizeof buf, "%s", s ? s : def);
  char *c = strchr(buf, ':');
  AssertFatal(c, "bad %s\n", env);
  *c = 0;
  memset(a, 0, sizeof *a);
  a->sin_family = AF_INET;
  a->sin_port = htons(atoi(c + 1));
  inet_pton(AF_INET, buf, &a->sin_addr);
}

/* stats */
static atomic_ulong st_tx_msgs, st_rx_msgs, st_tx_bytes, st_rx_bytes, st_bad, st_timeout, st_unsol;

static uint32_t send_msg(int type, uint16_t flags, uint32_t ref, int frame, int slot, const void *p1, size_t l1, const void *p2,
                         size_t l2)
{
  uint8_t buf[MAXMSG];
  AssertFatal(sizeof(split_hdr_t) + l1 + l2 <= MAXMSG, "split message type %d too big: %zu\n", type, l1 + l2);
  split_hdr_t *h = (split_hdr_t *)buf;
  memset(h, 0, sizeof *h);
  h->magic = SPLIT_MAGIC;
  h->version = 1;
  h->type = type;
  h->flags = flags;
  h->len = l1 + l2;
  h->ref_seq = ref;
  h->frame = frame;
  h->slot = slot;
  if (l1)
    memcpy(buf + sizeof *h, p1, l1);
  if (l2)
    memcpy(buf + sizeof *h + l1, p2, l2);
  pthread_mutex_lock(&g_send_mx);
  h->seq = atomic_fetch_add(&g_seq, 1) + 1;
  h->t_tx_ns = now_ns();
  ssize_t n = sendto(g_sock, buf, sizeof *h + l1 + l2, 0, (struct sockaddr *)&g_peer, sizeof g_peer);
  pthread_mutex_unlock(&g_send_mx);
  if (n < 0)
    LOG_E(PHY, "[split] sendto type %d: %s\n", type, strerror(errno));
  atomic_fetch_add(&st_tx_msgs, 1);
  atomic_fetch_add(&st_tx_bytes, sizeof *h + l1 + l2);
  return h->seq;
}

static void open_socket(const char *my_env, const char *my_def, const char *peer_env, const char *peer_def)
{
  struct sockaddr_in me;
  parse_addr(my_env, my_def, &me);
  parse_addr(peer_env, peer_def, &g_peer);
  g_sock = socket(AF_INET, SOCK_DGRAM, 0);
  /* SO_RCVBUFFORCE works with CAP_NET_ADMIN (setcap); otherwise the kernel caps SO_RCVBUF at net.core.rmem_max (default
    208 kB -> 416 kB effective). Log what we got. */
  int big = 16 << 20;
  if (setsockopt(g_sock, SOL_SOCKET, SO_RCVBUFFORCE, &big, sizeof big) != 0)
    setsockopt(g_sock, SOL_SOCKET, SO_RCVBUF, &big, sizeof big);
  if (setsockopt(g_sock, SOL_SOCKET, SO_SNDBUFFORCE, &big, sizeof big) != 0)
    setsockopt(g_sock, SOL_SOCKET, SO_SNDBUF, &big, sizeof big);
  int rb = 0, sb = 0;
  socklen_t sl = sizeof rb;
  getsockopt(g_sock, SOL_SOCKET, SO_RCVBUF, &rb, &sl);
  sl = sizeof sb;
  getsockopt(g_sock, SOL_SOCKET, SO_SNDBUF, &sb, &sl);
  LOG_I(PHY, "[split] socket buffers: rcv %d B, snd %d B%s\n", rb, sb,
        rb < (8 << 20) ? " (below 8 MB: raise net.core.rmem_max or give CAP_NET_ADMIN)" : "");
  AssertFatal(bind(g_sock, (struct sockaddr *)&me, sizeof me) == 0, "[split] bind: %s\n", strerror(errno));
}

/* a received message (heap) */
typedef struct rxmsg_s {
  split_hdr_t h;
  uint8_t *p;
  struct rxmsg_s *next;
} rxmsg_t;

static rxmsg_t *recv_msg(void)
{
  static uint8_t buf[MAXMSG + 64];
  for (;;) {
    ssize_t n = recv(g_sock, buf, sizeof buf, 0);
    if (n < (ssize_t)sizeof(split_hdr_t))
      continue;
    split_hdr_t *h = (split_hdr_t *)buf;
    if (h->magic != SPLIT_MAGIC || h->len != n - sizeof *h) {
      atomic_fetch_add(&st_bad, 1);
      continue;
    }
    rxmsg_t *m = malloc(sizeof *m + h->len);
    m->h = *h;
    m->p = (uint8_t *)(m + 1);
    memcpy(m->p, buf + sizeof *h, h->len);
    m->next = NULL;
    atomic_fetch_add(&st_rx_msgs, 1);
    atomic_fetch_add(&st_rx_bytes, n);
    return m;
  }
}

/* ---------------- serialisation helpers ---------------- */
typedef struct {
  uint8_t *b;
  size_t n, cap;
} wbuf_t;
static void wput(wbuf_t *w, const void *p, size_t l)
{
  AssertFatal(w->n + l <= w->cap, "[split] serialise overflow\n");
  memcpy(w->b + w->n, p, l);
  w->n += l;
}
typedef struct {
  const uint8_t *b;
  size_t n, off;
} rbuf_t;
static const void *rget(rbuf_t *r, size_t l)
{
  AssertFatal(r->off + l <= r->n, "[split] truncated message\n");
  const void *p = r->b + r->off;
  r->off += l;
  return p;
}

#define RX_HAS_TB(t) ((t) == FAPI_NR_RX_PDU_TYPE_DLSCH || (t) == FAPI_NR_RX_PDU_TYPE_RAR || (t) == FAPI_NR_RX_PDU_TYPE_SIB || (t) == FAPI_NR_RX_PDU_TYPE_PCCH)
/* DL_IND payload: dlhdr, [dci image], [u16 n, n x (body image, u32 data_len, data)] */
typedef struct __attribute__((packed)) {
  int32_t gNB_index, cc_id, hfn, frame, slot, ssb_index;
  uint8_t has_dci, has_rx, module_id, pad;
} dlhdr_t;

static void ser_dl_ind(wbuf_t *w, const nr_downlink_indication_t *d)
{
  dlhdr_t h = {d->gNB_index, d->cc_id, d->hfn, d->frame, d->slot, d->ssb_index, d->dci_ind != NULL, d->rx_ind != NULL, d->module_id, 0};
  wput(w, &h, sizeof h);
  if (d->dci_ind)
    wput(w, d->dci_ind, sizeof(*d->dci_ind));
  if (d->rx_ind) {
    uint16_t n = d->rx_ind->number_pdus;
    wput(w, &n, 2);
    for (int i = 0; i < n; i++) {
      fapi_nr_rx_indication_body_t b = d->rx_ind->rx_indication_body[i];
      uint32_t dl = 0;
      const uint8_t *data = NULL;
      /* SIB, RAR, DLSCH and PCCH all carry their TB in pdsch_pdu (phy_procedures_nr_ue.c nr_fill_rx_indication) */
      if (RX_HAS_TB(b.pdu_type) && b.pdsch_pdu.pdu) {
        dl = b.pdsch_pdu.pdu_length;
        data = b.pdsch_pdu.pdu;
        b.pdsch_pdu.pdu = NULL;
      }
      wput(w, &b, sizeof b);
      wput(w, &dl, 4);
      if (dl)
        wput(w, data, dl);
    }
  }
}

/* rebuilds into caller storage; data pointers point into the message */
static void deser_dl_ind(rbuf_t *r, nr_downlink_indication_t *d, fapi_nr_dci_indication_t *dci, fapi_nr_rx_indication_t *rx)
{
  const dlhdr_t *h = rget(r, sizeof *h);
  memset(d, 0, sizeof *d);
  d->module_id = h->module_id;
  d->gNB_index = h->gNB_index;
  d->cc_id = h->cc_id;
  d->hfn = h->hfn;
  d->frame = h->frame;
  d->slot = h->slot;
  d->ssb_index = h->ssb_index;
  if (h->has_dci) {
    memcpy(dci, rget(r, sizeof *dci), sizeof *dci);
    d->dci_ind = dci;
  }
  if (h->has_rx) {
    uint16_t n = *(const uint16_t *)rget(r, 2);
    rx->number_pdus = n;
    for (int i = 0; i < n; i++) {
      fapi_nr_rx_indication_body_t *b = &rx->rx_indication_body[i];
      memcpy(b, rget(r, sizeof *b), sizeof *b);
      uint32_t dl = *(const uint32_t *)rget(r, 4);
      uint8_t *data = dl ? (uint8_t *)rget(r, dl) : NULL;
      if (RX_HAS_TB(b->pdu_type))
        b->pdsch_pdu.pdu = data;
    }
    d->rx_ind = rx;
  }
}

/* UL_CONFIG payload: i32 frame, slot, u16 n, then n x (pdu image, u32 data_len, data, u32 nptrs, ptrs) */
static void deser_ul_config(rbuf_t *r, fapi_nr_ul_config_request_t *u)
{
  /* caller owns u (its mutex initialised) */
  u->frame = *(const int32_t *)rget(r, 4);
  u->slot = *(const int32_t *)rget(r, 4);
  int n = *(const uint16_t *)rget(r, 2);
  AssertFatal(n <= FAPI_NR_UL_CONFIG_LIST_NUM, "UL_CONFIG with %d PDUs\n", n);
  u->number_pdus = n;
  for (int i = 0; i < n; i++) {
    fapi_nr_ul_config_request_pdu_t *p = &u->ul_config_list[i];
    memcpy(p, rget(r, sizeof *p), sizeof *p);
    uint32_t dl = *(const uint32_t *)rget(r, 4);
    uint8_t *data = dl ? (uint8_t *)rget(r, dl) : NULL;
    uint32_t np = *(const uint32_t *)rget(r, 4);
    nfapi_nr_ue_ptrs_ports_t *ports = np ? (nfapi_nr_ue_ptrs_ports_t *)rget(r, np * sizeof(nfapi_nr_ue_ptrs_ports_t)) : NULL;
    p->lock = NULL;
    p->privateNBpdus = NULL;
    if (p->pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH) {
      p->pusch_config_pdu.tx_request_body.fapiTxPdu = data;
      p->pusch_config_pdu.pusch_ptrs.ptrs_ports_list = ports;
      p->pusch_config_pdu.beamforming.prgs_list = NULL;
    }
  }
}

/* CONFIG_REQ payload: config image, tdd list, prach occasion list, unused root lists */
static void ser_config(wbuf_t *w, const fapi_nr_config_request_t *c)
{
  fapi_nr_config_request_t img = *c;
  img.tdd_table.max_tdd_periodicity_list = NULL;
  img.prach_config.num_prach_fd_occasions_list = NULL;
  img.ssb_table.ssb_beam_id_list = NULL;
  wput(w, &img, sizeof img);
  uint32_t ntdd = c->tdd_table.max_tdd_periodicity_list ? c->tdd_table.tdd_period_in_slots : 0;
  wput(w, &ntdd, 4);
  if (ntdd)
    wput(w, c->tdd_table.max_tdd_periodicity_list, ntdd * sizeof(*c->tdd_table.max_tdd_periodicity_list));
  uint32_t nocc = c->prach_config.num_prach_fd_occasions_list ? c->prach_config.num_prach_fd_occasions : 0;
  wput(w, &nocc, 4);
  for (uint32_t i = 0; i < nocc; i++) {
    fapi_nr_num_prach_fd_occasions_t o = c->prach_config.num_prach_fd_occasions_list[i];
    uint32_t nun = o.unused_root_sequences_list ? o.num_unused_root_sequences : 0;
    const uint8_t *un = o.unused_root_sequences_list;
    o.unused_root_sequences_list = NULL;
    wput(w, &o, sizeof o);
    wput(w, &nun, 4);
    if (nun)
      wput(w, un, nun);
  }
}
static void deser_config(rbuf_t *r, fapi_nr_config_request_t *c)
{
  /* the lists are heap copies owned by the PHY from now on (old copies are leaked on purpose: other PHY threads may
     still read them; config requests are rare) */
  memcpy(c, rget(r, sizeof *c), sizeof *c);
  uint32_t ntdd = *(const uint32_t *)rget(r, 4);
  if (ntdd) {
    size_t l = ntdd * sizeof(*c->tdd_table.max_tdd_periodicity_list);
    c->tdd_table.max_tdd_periodicity_list = malloc(l);
    memcpy(c->tdd_table.max_tdd_periodicity_list, rget(r, l), l);
  }
  uint32_t nocc = *(const uint32_t *)rget(r, 4);
  if (nocc) {
    c->prach_config.num_prach_fd_occasions_list = calloc(nocc, sizeof(fapi_nr_num_prach_fd_occasions_t));
    for (uint32_t i = 0; i < nocc; i++) {
      fapi_nr_num_prach_fd_occasions_t *o = &c->prach_config.num_prach_fd_occasions_list[i];
      memcpy(o, rget(r, sizeof *o), sizeof *o);
      uint32_t nun = *(const uint32_t *)rget(r, 4);
      if (nun) {
        o->unused_root_sequences_list = malloc(nun);
        memcpy(o->unused_root_sequences_list, rget(r, nun), nun);
      }
    }
  }
}

/* ---------------- statistics of round trips (PHY side) ---------------- */
typedef struct {
  atomic_ulong n, sum_ns, max_ns;
  atomic_ulong hist[16]; /* bucket k: < 2^(k+2) us (k=0: <4 us ... k=15: >= 64 ms) */
} rtstat_t;
static rtstat_t rt_stat[0x30];
static FILE *g_statf;
static void rt_add(int type, uint64_t ns)
{
  rtstat_t *s = &rt_stat[type & 0x2f];
  atomic_fetch_add(&s->n, 1);
  atomic_fetch_add(&s->sum_ns, ns);
  unsigned long m = atomic_load(&s->max_ns);
  while (ns > m && !atomic_compare_exchange_weak(&s->max_ns, &m, ns))
    ;
  uint64_t us = ns / 1000;
  int k = 0;
  while (k < 15 && us >= (4ull << k))
    k++;
  atomic_fetch_add(&s->hist[k], 1);
}
static const char *tname(int t)
{
  switch (t) {
    case M_SLOT_RX: return "SLOT_RX";
    case M_DL_IND: return "DL_IND";
    case M_UL_IND: return "UL_IND";
    case M_WAIT_MIB: return "WAIT_MIB";
    case 0x2a: return "DL_IND/DCI";
    case 0x2b: return "DL_IND/RX";
    case 0x2c: return "DL_IND/sched";
    default: return "?";
  }
}
static void *stats_thread(void *a)
{
  (void)a;
  for (;;) {
    sleep(10);
    char line[1024];
    int o = snprintf(line, sizeof line, "[split %s] msgs tx %lu rx %lu bytes tx %lu rx %lu bad %lu", g_mode == 1 ? "phy" : "mac",
                     atomic_load(&st_tx_msgs), atomic_load(&st_rx_msgs), atomic_load(&st_tx_bytes), atomic_load(&st_rx_bytes),
                     atomic_load(&st_bad));
    o += snprintf(line + o, sizeof line - o, " timeouts %lu unsolicited %lu", atomic_load(&st_timeout), atomic_load(&st_unsol));
    for (int t = 0x20; t < 0x30 && o < (int)sizeof line - 80; t++) {
      unsigned long n = atomic_load(&rt_stat[t].n);
      if (n)
        o += snprintf(line + o, sizeof line - o, " | %s n %lu avg %.1f max %.1f us", tname(t), n,
                      atomic_load(&rt_stat[t].sum_ns) / 1e3 / n, atomic_load(&rt_stat[t].max_ns) / 1e3);
    }
    LOG_I(PHY, "%s\n", line);
    if (g_statf) {
      fprintf(g_statf, "%lu", (unsigned long)(now_ns() / 1000000));
      for (int t = 0x20; t < 0x30; t++) {
        unsigned long n = atomic_load(&rt_stat[t].n);
        if (!n)
          continue;
        fprintf(g_statf, " %s:%lu:%lu:%lu:", tname(t), n, atomic_load(&rt_stat[t].sum_ns) / 1000, atomic_load(&rt_stat[t].max_ns) / 1000);
        for (int k = 0; k < 16; k++)
          fprintf(g_statf, "%s%lu", k ? "," : "", atomic_load(&rt_stat[t].hist[k]));
      }
      fprintf(g_statf, "\n");
      fflush(g_statf);
    }
  }
  return NULL;
}

/* ================================================================ PHY side ================================================ */
typedef struct pend_s {
  uint32_t seq;
  pthread_cond_t cv;
  rxmsg_t *head, *tail;
  struct pend_s *next;
} pend_t;
static pthread_mutex_t p_mx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t p_hello_cv = PTHREAD_COND_INITIALIZER;
static int p_hello_ok;
static pend_t *p_pending;
static nr_ue_dl_indication_f *p_real_dl;
static nr_ue_scheduled_response_f *p_real_sched;
static nr_ue_phy_config_request_f *p_real_cfg;
static nr_ue_synch_request_f *p_real_sync;

static void phy_wait_hello(void)
{
  pthread_mutex_lock(&p_mx);
  while (!p_hello_ok)
    pthread_cond_wait(&p_hello_cv, &p_mx);
  pthread_mutex_unlock(&p_mx);
}

static void phy_apply_config(rxmsg_t *m)
{
  rbuf_t r = {m->p, m->h.len, 0};
  if (m->h.type == M_CONFIG_REQ) {
    nr_phy_config_t c = {.Mod_id = m->h.ue_id, .CC_id = 0};
    deser_config(&r, &c.config_req);
    p_real_cfg(&c);
  } else if (m->h.type == M_SYNCH_REQ) {
    nr_synch_request_t s = {.Mod_id = m->h.ue_id, .CC_id = 0};
    memcpy(&s.synch_req, rget(&r, sizeof s.synch_req), sizeof s.synch_req);
    p_real_sync(&s);
  }
}

/* send a request and apply its answers in this thread; returns CALL_END's value (or SYNC_FRAME's for WAIT_MIB) */
static int phy_call(int type, int stat_type, int frame, int slot, const void *pl, size_t len, void *phy_data)
{
  phy_wait_hello();
  pend_t p = {.cv = PTHREAD_COND_INITIALIZER};
  uint64_t t0 = now_ns();
  /* register under the send lock, before sending: the answer may come back before we wait */
  pthread_mutex_lock(&g_send_mx);
  uint8_t buf[MAXMSG];
  split_hdr_t *h = (split_hdr_t *)buf;
  memset(h, 0, sizeof *h);
  h->magic = SPLIT_MAGIC;
  h->version = 1;
  h->type = type;
  h->flags = F_REPLY;
  h->len = len;
  h->frame = frame;
  h->slot = slot;
  if (len)
    memcpy(buf + sizeof *h, pl, len);
  h->seq = atomic_fetch_add(&g_seq, 1) + 1;
  p.seq = h->seq;
  pthread_mutex_lock(&p_mx);
  p.next = p_pending;
  p_pending = &p;
  pthread_mutex_unlock(&p_mx);
  h->t_tx_ns = now_ns();
  sendto(g_sock, buf, sizeof *h + len, 0, (struct sockaddr *)&g_peer, sizeof g_peer);
  pthread_mutex_unlock(&g_send_mx);
  atomic_fetch_add(&st_tx_msgs, 1);
  atomic_fetch_add(&st_tx_bytes, sizeof *h + len);

  int ret = 0;
  /* A timeout ends the call like CALL_END with 0 answers (late answers become orphans). */
  static int tmo_ms = -1;
  if (tmo_ms < 0) {
    const char *e = getenv("UE_SPLIT_TIMEOUT_MS");
    tmo_ms = e ? atoi(e) : 200;
  }
  struct timespec dl;
  clock_gettime(CLOCK_REALTIME, &dl);
  dl.tv_sec += tmo_ms / 1000;
  dl.tv_nsec += (long)(tmo_ms % 1000) * 1000000L;
  if (dl.tv_nsec >= 1000000000L) {
    dl.tv_sec++;
    dl.tv_nsec -= 1000000000L;
  }
  for (bool done = false; !done;) {
    pthread_mutex_lock(&p_mx);
    bool timed_out = false;
    while (!p.head && !timed_out)
      timed_out = pthread_cond_timedwait(&p.cv, &p_mx, &dl) == ETIMEDOUT && !p.head;
    if (timed_out) {
      for (pend_t **pp = &p_pending; *pp; pp = &(*pp)->next)
        if (*pp == &p) {
          *pp = p.next;
          break;
        }
      pthread_mutex_unlock(&p_mx);
      atomic_fetch_add(&st_timeout, 1);
      LOG_W(PHY, "[split phy] request type 0x%x %d.%d timed out after %d ms (handled as 0 answers)\n", type, frame, slot, tmo_ms);
      rt_add(stat_type, now_ns() - t0);
      return 0;
    }
    rxmsg_t *m = p.head;
    p.head = m->next;
    if (!p.head)
      p.tail = NULL;
    pthread_mutex_unlock(&p_mx);
    rbuf_t r = {m->p, m->h.len, 0};
    switch (m->h.type) {
      case M_DL_CONFIG: {
        fapi_nr_dl_config_request_t *dl = calloc(1, sizeof *dl);
        size_t l = m->h.len < sizeof *dl ? m->h.len : sizeof *dl;
        memcpy(dl, rget(&r, l), l);
        nr_scheduled_response_t s = {.module_id = m->h.ue_id, .CC_id = 0, .dl_config = dl, .phy_data = phy_data, .mac = NULL};
        p_real_sched(&s);
        free(dl);
      } break;
      case M_UL_CONFIG: {
        fapi_nr_ul_config_request_t *ul = calloc(1, sizeof *ul);
        pthread_mutex_init(&ul->mutex_ul_config, NULL);
        deser_ul_config(&r, ul);
        nr_scheduled_response_t s = {.module_id = m->h.ue_id, .CC_id = 0, .ul_config = ul, .phy_data = phy_data, .mac = NULL};
        p_real_sched(&s);
        pthread_mutex_destroy(&ul->mutex_ul_config);
        free(ul);
      } break;
      case M_CONFIG_REQ:
      case M_SYNCH_REQ:
        phy_apply_config(m);
        break;
      case M_SYNC_FRAME:
        ret = *(const int32_t *)rget(&r, 4);
        break;
      case M_CALL_END:
        if (type != M_WAIT_MIB)
          ret = *(const int32_t *)rget(&r, 4);
        done = true;
        break;
      default:
        atomic_fetch_add(&st_bad, 1);
    }
    free(m);
  }
  pthread_mutex_lock(&p_mx);
  for (pend_t **pp = &p_pending; *pp; pp = &(*pp)->next)
    if (*pp == &p) {
      *pp = p.next;
      break;
    }
  pthread_mutex_unlock(&p_mx);
  rt_add(stat_type, now_ns() - t0);
  return ret;
}

static void *phy_rx_thread(void *a)
{
  (void)a;
  uint32_t lh = layout_hash();
  /* HELLO until acknowledged */
  struct timeval tv = {0, 100000};
  setsockopt(g_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  uint8_t hb[sizeof(split_hdr_t) + 64];
  while (!p_hello_ok) {
    send_msg(M_HELLO, 0, 0, 0, 0, &lh, 4, NULL, 0);
    ssize_t n = recv(g_sock, hb, sizeof hb, 0);
    split_hdr_t *h = (split_hdr_t *)hb;
    if (n >= (ssize_t)sizeof *h + 4 && h->magic == SPLIT_MAGIC && h->type == M_HELLO_ACK) {
      AssertFatal(*(uint32_t *)(hb + sizeof *h) == lh, "[split] layout hash mismatch with the MAC process\n");
      pthread_mutex_lock(&p_mx);
      p_hello_ok = 1;
      pthread_cond_broadcast(&p_hello_cv);
      pthread_mutex_unlock(&p_mx);
      LOG_I(PHY, "[split phy] connected to the MAC process\n");
    }
  }
  tv.tv_usec = 0;
  setsockopt(g_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  for (;;) {
    rxmsg_t *m = recv_msg();
    if (m->h.type == M_HELLO_ACK) {
      free(m);
      continue;
    }
    pthread_mutex_lock(&p_mx);
    pend_t *p = p_pending;
    while (p && p->seq != m->h.ref_seq)
      p = p->next;
    if (p) {
      if (p->tail)
        p->tail->next = m;
      else
        p->head = m;
      p->tail = m;
      pthread_cond_signal(&p->cv);
      pthread_mutex_unlock(&p_mx);
    } else {
      pthread_mutex_unlock(&p_mx);
      if (m->h.type == M_CONFIG_REQ || m->h.type == M_SYNCH_REQ)
        phy_apply_config(m); /* unsolicited (MAC init) */
      else {
        atomic_fetch_add(&st_bad, 1);
        LOG_W(PHY, "[split phy] orphan message type 0x%x ref %u\n", m->h.type, m->h.ref_seq);
      }
      free(m);
    }
  }
  return NULL;
}

/* PHY-side proxies of the PHY->MAC table entries */
static int phy_dl_indication(nr_downlink_indication_t *d)
{
  if (d->dci_ind && d->dci_ind->number_of_dcis == 0 && !d->rx_ind)
    return 0; /* no MAC effect (NR_IF_Module.c:264): not sent */
  static __thread uint8_t *buf;
  if (!buf)
    buf = malloc(MAXMSG);
  wbuf_t w = {buf, 0, MAXMSG - 64};
  ser_dl_ind(&w, d);
  int st = d->dci_ind ? 0x2a : d->rx_ind ? 0x2b : 0x2c;
  return phy_call(M_DL_IND, st, d->frame, d->slot, buf, w.n, d->phy_data);
}
static int phy_ul_indication(nr_uplink_indication_t *u)
{
  int32_t pl[3] = {u->gNB_index, u->cc_id, u->module_id};
  return phy_call(M_UL_IND, M_UL_IND, u->frame, u->slot, pl, sizeof pl, u->phy_data);
}
static void phy_slot_indication(uint8_t mod_id, bool is_tx)
{
  uint8_t pl[2] = {mod_id, is_tx};
  if (is_tx) {
    phy_wait_hello();
    send_msg(M_SLOT_TX, 0, 0, 0, 0, pl, 2, NULL, 0);
  } else
    phy_call(M_SLOT_RX, M_SLOT_RX, 0, 0, pl, 2, NULL);
}
static void phy_meas_ind(module_id_t m, uint32_t g, uint16_t nid, bool csi, bool neigh, int rsrp)
{
  int32_t pl[6] = {m, g, nid, csi, neigh, rsrp};
  phy_wait_hello();
  send_msg(M_MEAS_IND, 0, 0, 0, 0, pl, sizeof pl, NULL, 0);
}
static void phy_harq_status(int mod_id, uint8_t pid, int cw, uint8_t ack)
{
  int32_t pl[4] = {mod_id, pid, cw, ack};
  send_msg(M_HARQ_STATUS, 0, 0, 0, 0, pl, sizeof pl, NULL, 0);
}

/* ================================================================ MAC side ================================================ */
static uint32_t m_cur_ref;     /* seq of the request being executed (receiver thread only); 0 = none */
static int m_connected;
static pthread_mutex_t m_q_mx = PTHREAD_MUTEX_INITIALIZER;
typedef struct qd_s {
  int type;
  size_t len;
  struct qd_s *next;
  uint8_t p[];
} qd_t;
static qd_t *m_q_head, **m_q_tail = &m_q_head; /* answers produced before the PHY connected (MAC init) */
static int m_nanswers;
static __thread int m_is_worker; /* 1 in mac_rx_thread; MAC->PHY calls from other threads are unsolicited */
static nr_ue_dl_indication_f *m_real_dl;
static nr_ue_ul_indication_f *m_real_ul;
static nr_ue_slot_indication_f *m_real_slot;
static nr_ue_meas_ind_f *m_real_meas;

static void mac_answer(int type, int frame, int slot, const void *p, size_t len)
{
  pthread_mutex_lock(&m_q_mx);
  if (!m_connected) {
    qd_t *q = malloc(sizeof *q + len);
    q->type = type;
    q->len = len;
    q->next = NULL;
    memcpy(q->p, p, len);
    *m_q_tail = q;
    m_q_tail = &q->next;
    pthread_mutex_unlock(&m_q_mx);
    return;
  }
  pthread_mutex_unlock(&m_q_mx);
  if (m_is_worker) {
    send_msg(type, 0, m_cur_ref, frame, slot, p, len, NULL, 0);
    m_nanswers++;
  } else {
    send_msg(type, 0, 0, frame, slot, p, len, NULL, 0); /* ref 0: the PHY applies it on receipt */
    atomic_fetch_add(&st_unsol, 1);
  }
}

/* MAC-side proxies of the MAC->PHY entries */
static int8_t mac_scheduled_response(nr_scheduled_response_t *s)
{
  static __thread uint8_t *buf; /* per thread */
  if (!buf)
    buf = malloc(MAXMSG);
  if (s->dl_config) {
    fapi_nr_dl_config_request_t *dl = s->dl_config;
    mac_answer(M_DL_CONFIG, dl->sfn, dl->slot, dl, sizeof *dl);
    dl->number_pdus = 0; /* what the PHY's handler does (fapi_nr_ue_l1.c:213) */
  }
  if (s->ul_config) {
    fapi_nr_ul_config_request_t *u = s->ul_config;
    fapi_nr_ul_config_request_pdu_t *pdu = fapiLockIterator(u, u->frame, u->slot);
    if (!pdu)
      return 0; /* the PHY's handler returns too (fapi_nr_ue_l1.c:300-304) */
    wbuf_t w = {buf, 0, MAXMSG};
    int32_t fr = u->frame, sl = u->slot;
    wput(&w, &fr, 4);
    wput(&w, &sl, 4);
    size_t npos = w.n;
    uint16_t n = 0;
    wput(&w, &n, 2);
    for (; pdu->pdu_type != FAPI_NR_END; pdu++) {
      if (pdu->pdu_type == FAPI_NR_UL_CONFIG_TYPE_DONE)
        continue;
      fapi_nr_ul_config_request_pdu_t img = *pdu;
      uint32_t dl = 0, np = 0;
      const void *data = NULL, *ports = NULL;
      if (img.pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH) {
        if (img.pusch_config_pdu.tx_request_body.fapiTxPdu) {
          dl = img.pusch_config_pdu.tx_request_body.pdu_length;
          data = img.pusch_config_pdu.tx_request_body.fapiTxPdu;
        }
        if (img.pusch_config_pdu.pusch_ptrs.ptrs_ports_list) {
          np = img.pusch_config_pdu.pusch_ptrs.num_ptrs_ports;
          ports = img.pusch_config_pdu.pusch_ptrs.ptrs_ports_list;
        }
        img.pusch_config_pdu.tx_request_body.fapiTxPdu = NULL;
        img.pusch_config_pdu.pusch_ptrs.ptrs_ports_list = NULL;
        img.pusch_config_pdu.beamforming.prgs_list = NULL;
      }
      img.lock = NULL;
      img.privateNBpdus = NULL;
      wput(&w, &img, sizeof img);
      wput(&w, &dl, 4);
      if (dl)
        wput(&w, data, dl);
      wput(&w, &np, 4);
      if (np)
        wput(&w, ports, np * sizeof(nfapi_nr_ue_ptrs_ports_t));
      pdu->pdu_type = FAPI_NR_UL_CONFIG_TYPE_DONE; /* as the PHY's handler */
      n++;
    }
    memcpy(w.b + npos, &n, 2);
    release_ul_config(pdu, true); /* number_pdus = 0 + unlock, as the PHY's handler */
    mac_answer(M_UL_CONFIG, fr, sl, buf, w.n);
  }
  return 0;
}
static void mac_phy_config_request(nr_phy_config_t *c)
{
  static __thread uint8_t *buf; /* per thread: the RRC thread calls this too */
  if (!buf)
    buf = malloc(MAXMSG);
  wbuf_t w = {buf, 0, MAXMSG};
  ser_config(&w, &c->config_req);
  mac_answer(M_CONFIG_REQ, 0, 0, buf, w.n);
}
static void mac_synch_request(nr_synch_request_t *s)
{
  mac_answer(M_SYNCH_REQ, 0, 0, &s->synch_req, sizeof s->synch_req);
}

static void mac_drain(int mod)
{
  for (;;) {
    notifiedFIFO_elt_t *elt = pollNotifiedFIFO(&get_mac_inst(mod)->input_nf);
    if (!elt)
      break;
    process_msg_rcc_to_mac(NotifiedFifoData(elt), mod);
    delNotifiedFIFO_elt(elt);
  }
}

static atomic_ulong m_exec_ns[0x30], m_exec_n[0x30], m_exec_max[0x30], m_queue_max_ns;

static void *mac_rx_thread(void *a)
{
  m_is_worker = 1;
  (void)a;
  uint32_t lh = layout_hash();
  static nr_downlink_indication_t d;
  static fapi_nr_dci_indication_t dci;
  static fapi_nr_rx_indication_t rx;
  for (;;) {
    rxmsg_t *m = recv_msg();
    rbuf_t r = {m->p, m->h.len, 0};
    uint64_t t0 = now_ns();
    uint64_t q = t0 - m->h.t_tx_ns; /* same host clock on loopback */
    if (q > atomic_load(&m_queue_max_ns) && q < 10000000000ull)
      atomic_store(&m_queue_max_ns, q);
    m_cur_ref = m->h.seq;
    m_nanswers = 0;
    int32_t ret = 0;
    int mod = 0;
    switch (m->h.type) {
      case M_HELLO: {
        AssertFatal(m->h.len >= 4 && *(uint32_t *)m->p == lh, "[split] layout hash mismatch with the PHY process\n");
        send_msg(M_HELLO_ACK, 0, m->h.seq, 0, 0, &lh, 4, NULL, 0);
        pthread_mutex_lock(&m_q_mx);
        if (!m_connected) {
          m_connected = 1;
          for (qd_t *qd = m_q_head; qd;) {
            send_msg(qd->type, 0, 0, 0, 0, qd->p, qd->len, NULL, 0);
            qd_t *nx = qd->next;
            free(qd);
            qd = nx;
          }
          m_q_head = NULL;
          m_q_tail = &m_q_head;
          LOG_I(NR_MAC, "[split mac] PHY process connected\n");
        }
        pthread_mutex_unlock(&m_q_mx);
        free(m);
        continue;
      }
      case M_SLOT_RX: {
        const uint8_t *pl = rget(&r, 2);
        mod = pl[0];
        mac_drain(mod); /* #3: OAI drains the RRC->MAC queue right before slot_indication(rx) */
        m_real_slot(mod, false);
      } break;
      case M_SLOT_TX: {
        const uint8_t *pl = rget(&r, 2);
        m_real_slot(pl[0], true);
      } break;
      case M_DL_IND:
        memset(&rx, 0, sizeof rx);
        deser_dl_ind(&r, &d, &dci, &rx);
        mod = d.module_id;
        ret = m_real_dl(&d);
        break;
      case M_UL_IND: {
        const int32_t *pl = rget(&r, 12);
        nr_uplink_indication_t u = {.module_id = pl[2], .gNB_index = pl[0], .cc_id = pl[1], .frame = m->h.frame, .slot = m->h.slot};
        mod = u.module_id;
        ret = m_real_ul(&u);
      } break;
      case M_MEAS_IND: {
        const int32_t *pl = rget(&r, 24);
        m_real_meas(pl[0], pl[1], pl[2], pl[3], pl[4], pl[5]);
      } break;
      case M_HARQ_STATUS: {
        const int32_t *pl = rget(&r, 16);
        NR_UE_MAC_INST_t *mac = get_mac_inst(pl[0]);
        pthread_mutex_lock(&mac->if_mutex);
        update_harq_status(mac, pl[1], pl[2], pl[3]);
        pthread_mutex_unlock(&mac->if_mutex);
      } break;
      case M_RRC_TICK: {
        const int32_t *pl = rget(&r, 16);
        nr_ue_rrc_timer_trigger(pl[0], pl[1], pl[2], pl[3]);
      } break;
      case M_TM_TICK: {
        const uint64_t *pl = rget(&r, 16);
        time_manager_iq_samples(pl[0], pl[1]);
      } break;
      case M_MAC_STATS: {
        const int32_t *pl = rget(&r, 12);
        print_ue_mac_stats(pl[0], pl[1], pl[2]);
      } break;
      case M_WAIT_MIB: {
        const int32_t *pl = rget(&r, 4);
        mod = pl[0];
        NR_UE_MAC_INST_t *mac = get_mac_inst(mod);
        notifiedFIFO_elt_t *elt = pullNotifiedFIFO(&mac->input_nf); /* as nr-ue.c:859-863 */
        AssertFatal(elt != NULL, "fifo error while waiting for MIB");
        process_msg_rcc_to_mac(NotifiedFifoData(elt), mod);
        delNotifiedFIFO_elt(elt);
        int32_t f = mac->mib_frame;
        mac_answer(M_SYNC_FRAME, 0, 0, &f, 4);
      } break;
      default:
        atomic_fetch_add(&st_bad, 1);
        LOG_W(NR_MAC, "[split mac] unknown message 0x%x\n", m->h.type);
    }
    if (m->h.flags & F_REPLY) {
      int32_t pl[2] = {ret, m_nanswers};
      send_msg(M_CALL_END, 0, m->h.seq, m->h.frame, m->h.slot, pl, sizeof pl, NULL, 0);
    }
    uint64_t dt = now_ns() - t0;
    int t = m->h.type & 0x2f;
    atomic_fetch_add(&m_exec_ns[t], dt);
    atomic_fetch_add(&m_exec_n[t], 1);
    if (dt > atomic_load(&m_exec_max[t]))
      atomic_store(&m_exec_max[t], dt);
    m_cur_ref = 0;
    free(m);
  }
  return NULL;
}

static void *mac_stats_thread(void *a)
{
  (void)a;
  for (;;) {
    sleep(10);
    char line[1024];
    int o = snprintf(line, sizeof line, "[split mac] msgs tx %lu rx %lu bytes tx %lu rx %lu bad %lu queue-max %.1f us", atomic_load(&st_tx_msgs),
                     atomic_load(&st_rx_msgs), atomic_load(&st_tx_bytes), atomic_load(&st_rx_bytes), atomic_load(&st_bad),
                     atomic_load(&m_queue_max_ns) / 1e3);
    for (int t = 0x20; t < 0x30 && o < (int)sizeof line - 64; t++) {
      unsigned long n = atomic_load(&m_exec_n[t]);
      if (n)
        o += snprintf(line + o, sizeof line - o, " | 0x%x n %lu exec avg %.1f max %.1f us", t, n, atomic_load(&m_exec_ns[t]) / 1e3 / n,
                      atomic_load(&m_exec_max[t]) / 1e3);
    }
    LOG_I(NR_MAC, "%s\n", line);
  }
  return NULL;
}

/* ================================================================ public ================================================== */
int ue_split_mode(void)
{
  return g_mode;
}

void ue_split_install(nr_ue_if_module_t *m)
{
  const char *s = getenv("UE_SPLIT");
  if (!s || g_mode)
    return;
  if (!strcmp(s, "phy")) {
    g_mode = 1;
    open_socket("UE_SPLIT_PHY_ADDR", "127.0.0.1:50110", "UE_SPLIT_MAC_ADDR", "127.0.0.1:50111");
    p_real_dl = m->dl_indication;
    p_real_sched = m->scheduled_response;
    p_real_cfg = m->phy_config_request;
    p_real_sync = m->synch_request;
    (void)p_real_dl;
    m->dl_indication = phy_dl_indication;
    m->ul_indication = phy_ul_indication;
    m->slot_indication = phy_slot_indication;
    m->meas_ind = phy_meas_ind;
    ue_split_harq_hook = phy_harq_status;
    const char *sf = getenv("UE_SPLIT_STATS");
    if (sf)
      g_statf = fopen(sf, "w");
    pthread_t t;
    pthread_create(&t, NULL, phy_rx_thread, NULL);
    pthread_detach(t);
    pthread_create(&t, NULL, stats_thread, NULL);
    pthread_detach(t);
    fprintf(stderr, "[split] PHY process: PHY->MAC calls go to the MAC process\n");
  } else if (!strcmp(s, "mac")) {
    g_mode = 2;
    open_socket("UE_SPLIT_MAC_ADDR", "127.0.0.1:50111", "UE_SPLIT_PHY_ADDR", "127.0.0.1:50110");
    m_real_dl = m->dl_indication;
    m_real_ul = m->ul_indication;
    m_real_slot = m->slot_indication;
    m_real_meas = m->meas_ind;
    m->scheduled_response = mac_scheduled_response;
    m->phy_config_request = mac_phy_config_request;
    m->synch_request = mac_synch_request;
    fprintf(stderr, "[split] MAC process: MAC->PHY calls go to the PHY process (receiver starts after init)\n");
  } else
    AssertFatal(0, "UE_SPLIT must be phy or mac, not %s\n", s);
}

void ue_split_mac_start(void)
{
  if (g_mode != 2)
    return;
  pthread_t t;
  pthread_create(&t, NULL, mac_rx_thread, NULL);
  pthread_detach(t);
  pthread_create(&t, NULL, mac_stats_thread, NULL);
  pthread_detach(t);
  LOG_I(NR_MAC, "[split mac] waiting for the PHY process\n");
}

void ue_split_rrc_tick(int mod, int hfn, int frame, int gnb)
{
  int32_t pl[4] = {mod, hfn, frame, gnb};
  phy_wait_hello();
  send_msg(M_RRC_TICK, 0, 0, frame, 0, pl, sizeof pl, NULL, 0);
}
void ue_split_tm_tick(uint64_t count, uint64_t per_s)
{
  uint64_t pl[2] = {count, per_s};
  if (!p_hello_ok)
    return; /* before the MAC process is there no RLC/PDCP timers run anyway */
  send_msg(M_TM_TICK, 0, 0, 0, 0, pl, sizeof pl, NULL, 0);
}
void ue_split_mac_stats(int mod, int frame, int slot)
{
  int32_t pl[3] = {mod, frame, slot};
  send_msg(M_MAC_STATS, 0, 0, frame, slot, pl, sizeof pl, NULL, 0);
}
int ue_split_wait_mib(int mod)
{
  int32_t pl[1] = {mod};
  return phy_call(M_WAIT_MIB, M_WAIT_MIB, 0, 0, pl, sizeof pl, NULL);
}
