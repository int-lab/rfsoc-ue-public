/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_if_trace.h: Optional trace of every call between OAI's PHY and MAC (environment variable UE_IFTRACE).
 */
/* ue_if_trace.h -- trace of every PHY<->MAC call through nr_ue_if_module_t (instrumentation only). Included at the
 * end of NR_IF_Module.c. Active only if the environment variable UE_IFTRACE=<file> is set: nr_ue_if_module_init()
 * then wraps the 7 non-sidelink entries. Each call -> one 52-byte record (CLOCK_MONOTONIC enter/exit, type,
 * frame/slot, PDU counts, TB/payload bytes, nesting) in a lock-free ring, written to <file> by a low-priority flush
 * thread every 50 ms. Not part of OAI; the split (step 4) replaces the same function pointers. */
#ifndef UE_IF_TRACE_H
#define UE_IF_TRACE_H
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/syscall.h>

enum { IFT_SCHED_RESP = 1, IFT_PHY_CONFIG, IFT_SYNCH_REQ, IFT_DL_IND, IFT_UL_IND, IFT_SLOT_IND, IFT_MEAS_IND };

typedef struct __attribute__((packed)) {
  uint64_t t0, t1;     /* ns, CLOCK_MONOTONIC: enter, exit */
  uint64_t parent_t0;  /* enter time of the enclosing traced call on this thread (0 = none) */
  uint32_t tid;        /* kernel thread id */
  uint32_t bytes;      /* DL_IND: sum of DLSCH/RAR/SIB TB bytes; SCHED_RESP: sum of PUSCH TB bytes */
  uint16_t frame, slot;
  uint16_t n1, n2;     /* DL_IND: #DCI, #rx PDUs; SCHED_RESP: #dl_config PDUs, #ul_config PDUs; SLOT_IND: is_tx; MEAS: csi */
  uint16_t mask;       /* bit (1<<pdu_type) of the dl_config (SCHED_RESP) / rx_ind (DL_IND) PDU types */
  uint16_t ulmask;     /* SCHED_RESP: bit (1<<pdu_type) of ul_config PDU types */
  uint8_t type, depth;
  uint8_t pad[2];
  uint32_t valid;      /* written last: 0x55E1F00D */
} ift_rec_t;           /* 52 bytes */

#define IFT_N (1u << 20)
static ift_rec_t *ift_ring;
static atomic_uint_fast64_t ift_head;
static FILE *ift_f;
static __thread uint64_t ift_cur_t0;
static __thread uint8_t ift_depth;
static nr_ue_scheduled_response_f *ift_o_sched;
static nr_ue_phy_config_request_f *ift_o_cfg;
static nr_ue_synch_request_f *ift_o_sync;
static nr_ue_dl_indication_f *ift_o_dl;
static nr_ue_ul_indication_f *ift_o_ul;
static nr_ue_slot_indication_f *ift_o_slot;
static nr_ue_meas_ind_f *ift_o_meas;

static inline uint64_t ift_now(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}
static inline ift_rec_t *ift_begin(uint8_t type, uint64_t *saved)
{
  ift_rec_t *r = &ift_ring[atomic_fetch_add(&ift_head, 1) & (IFT_N - 1)];
  r->valid = 0;
  r->type = type;
  r->parent_t0 = ift_cur_t0;
  r->depth = ift_depth++;
  r->tid = (uint32_t)syscall(SYS_gettid);
  r->bytes = r->frame = r->slot = r->n1 = r->n2 = r->mask = r->ulmask = 0;
  *saved = ift_cur_t0;
  r->t0 = ift_now();
  ift_cur_t0 = r->t0;
  return r;
}
static inline void ift_end(ift_rec_t *r, uint64_t saved)
{
  r->t1 = ift_now();
  ift_cur_t0 = saved;
  ift_depth--;
  atomic_thread_fence(memory_order_release);
  r->valid = 0x55E1F00D;
}

static int8_t ift_sched(nr_scheduled_response_t *s)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_SCHED_RESP, &sv);
  if (s->dl_config) {
    r->frame = s->dl_config->sfn;
    r->slot = s->dl_config->slot;
    r->n1 = s->dl_config->number_pdus;
    for (int i = 0; i < s->dl_config->number_pdus && i < FAPI_NR_DL_CONFIG_LIST_NUM; i++)
      r->mask |= 1u << (s->dl_config->dl_config_list[i].pdu_type & 15);
  }
  if (s->ul_config) {
    r->frame = s->ul_config->frame;
    r->slot = s->ul_config->slot;
    r->n2 = s->ul_config->number_pdus;
    for (int i = 0; i < s->ul_config->number_pdus && i < FAPI_NR_UL_CONFIG_LIST_NUM; i++) {
      fapi_nr_ul_config_request_pdu_t *p = &s->ul_config->ul_config_list[i];
      r->ulmask |= 1u << (p->pdu_type & 15);
      if (p->pdu_type == FAPI_NR_UL_CONFIG_TYPE_PUSCH)
        r->bytes += p->pusch_config_pdu.tx_request_body.pdu_length;
    }
  }
  int8_t ret = ift_o_sched(s);
  ift_end(r, sv);
  return ret;
}
static void ift_cfg(nr_phy_config_t *c)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_PHY_CONFIG, &sv);
  ift_o_cfg(c);
  ift_end(r, sv);
}
static void ift_sync(nr_synch_request_t *c)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_SYNCH_REQ, &sv);
  ift_o_sync(c);
  ift_end(r, sv);
}
static int ift_dl(nr_downlink_indication_t *d)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_DL_IND, &sv);
  r->frame = d->frame;
  r->slot = d->slot;
  if (d->dci_ind)
    r->n1 = d->dci_ind->number_of_dcis;
  if (d->rx_ind) {
    r->n2 = d->rx_ind->number_pdus;
    for (int i = 0; i < d->rx_ind->number_pdus && i < NFAPI_RX_IND_MAX_PDU; i++) {
      fapi_nr_rx_indication_body_t *b = &d->rx_ind->rx_indication_body[i];
      r->mask |= 1u << (b->pdu_type & 15);
      if (b->pdu_type == FAPI_NR_RX_PDU_TYPE_DLSCH || b->pdu_type == FAPI_NR_RX_PDU_TYPE_RAR
          || b->pdu_type == FAPI_NR_RX_PDU_TYPE_SIB)
        r->bytes += b->pdsch_pdu.pdu_length;
    }
  }
  int ret = ift_o_dl(d);
  ift_end(r, sv);
  return ret;
}
static int ift_ul(nr_uplink_indication_t *u)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_UL_IND, &sv);
  r->frame = u->frame;
  r->slot = u->slot;
  int ret = ift_o_ul(u);
  ift_end(r, sv);
  return ret;
}
static void ift_slot(uint8_t mod_id, bool is_tx)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_SLOT_IND, &sv);
  r->n1 = is_tx;
  ift_o_slot(mod_id, is_tx);
  ift_end(r, sv);
}
static void ift_meas(module_id_t m, uint32_t g, uint16_t nid, bool csi, bool neigh, int rsrp)
{
  uint64_t sv;
  ift_rec_t *r = ift_begin(IFT_MEAS_IND, &sv);
  r->n1 = csi;
  r->n2 = (uint16_t)(int16_t)rsrp;
  ift_o_meas(m, g, nid, csi, neigh, rsrp);
  ift_end(r, sv);
}

static void *ift_flush(void *arg)
{
  (void)arg;
  uint64_t tail = 0;
  for (;;) {
    usleep(50000);
    uint64_t head = atomic_load(&ift_head);
    if (head - tail > IFT_N) { /* overrun: skip what was overwritten */
      fprintf(stderr, "[iftrace] overrun, %lu records lost\n", (unsigned long)(head - tail - IFT_N));
      tail = head - IFT_N;
    }
    while (tail < head) {
      ift_rec_t *r = &ift_ring[tail & (IFT_N - 1)];
      if (r->valid != 0x55E1F00D) {
        /* still in flight (long call); retry next round unless very old */
        if (head - tail < IFT_N / 2)
          break;
      }
      atomic_thread_fence(memory_order_acquire);
      fwrite(r, sizeof *r, 1, ift_f);
      tail++;
    }
    fflush(ift_f);
  }
  return NULL;
}

static void ue_if_trace_install(nr_ue_if_module_t *m)
{
  const char *fn = getenv("UE_IFTRACE");
  if (!fn || ift_ring)
    return;
  ift_f = fopen(fn, "wb");
  ift_ring = calloc(IFT_N, sizeof(ift_rec_t));
  if (!ift_f || !ift_ring) {
    fprintf(stderr, "[iftrace] cannot open %s\n", fn);
    return;
  }
  ift_o_sched = m->scheduled_response; m->scheduled_response = ift_sched;
  ift_o_cfg = m->phy_config_request;   m->phy_config_request = ift_cfg;
  ift_o_sync = m->synch_request;       m->synch_request = ift_sync;
  ift_o_dl = m->dl_indication;         m->dl_indication = ift_dl;
  ift_o_ul = m->ul_indication;         m->ul_indication = ift_ul;
  ift_o_slot = m->slot_indication;     m->slot_indication = ift_slot;
  ift_o_meas = m->meas_ind;            m->meas_ind = ift_meas;
  pthread_t t;
  pthread_create(&t, NULL, ift_flush, NULL);
  pthread_detach(t);
  fprintf(stderr, "[iftrace] PHY<->MAC trace -> %s (%zu-byte records)\n", fn, sizeof(ift_rec_t));
}
#endif
