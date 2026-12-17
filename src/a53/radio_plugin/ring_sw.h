/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ring_sw.h: Software side of the shared-memory rings: interface.
 */
/* Plain C, no allocation in the hot path. Layout: ring_defs.h.
 *
 * Board -> software (ring_rx_*; ue_ringw writes):
 *   drain = read prod (MMIO) -> dmb ld -> per frame: dc civac over the descriptor, read it, dc civac over the frame's
 *   lines -> RING_GAP check (DROP_BEFORE flag or a seq jump) -> the handler (pointer + length) -> cons += 1 locally;
 *   cons (MMIO) is written every `k_pub` frames and at the end of the drain, and only past frames whose handler has
 *   RETURNED ( (b)). POINTER LIFETIME (rule 2 (a)): a handler gets a pointer into a ring slot that ue_ringw reuses as
 *   soon as cons passes it. It must COPY everything it keeps (a TB payload, an IQ run, a record for a pending entry)
 *   before it returns. Never write into a board -> software buffer. TB completeness (rule 2 (c)): ring_tb_* assembles
 *   TB_REC + payload segments; a TB with a missing segment (a RING_GAP while it was pending, a non-contiguous offset,
 *   a payload without its record) counts ring_tb_partial and is NEVER delivered (its pending entry expires: NACK, no
 *   RLC delivery). Software -> board (ring_tx_*; ue_ringr reads)
 *   send = (full check per class (3)) -> the 42-byte header template + UDP payload into the slot (cached) -> the
 *   descriptor -> dc cvac over both -> dsb sy -> prod (MMIO). One producer per ring ( (4)): the caller is the single
 *   sender thread (A53 `rfsoc_tx`) or R5_0; this code takes no lock. R5 build (RING_SW_R5): ring memory is a normal
 *   non-cacheable MPU region, so no cache maintenance; instead dsb + a read-back of the descriptor's last word before
 *   the prod write. Mapping: rings in CMA, mapped through /dev/mem WITHOUT O_SYNC (cached normal memory); never a
 *   no-map region, never O_SYNC (device memory faults on the unaligned UQ1 header at +42). MMIO registers of the
 *   cores are mapped separately (O_SYNC); /dev/uio4 is only read / written (IRQ A), never mmapped. */
#ifndef RING_SW_H
#define RING_SW_H
#include <stdint.h>
#include <stddef.h>
#include "ring_defs.h"
#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ platform hooks */
#if defined(RING_SW_TEST)
/* unit tests: every cache / barrier / MMIO operation goes through hooks that record them (test_sw.c checks them) */
extern void (*ring_hook_inval)(const void *p, size_t n);
extern void (*ring_hook_clean)(const void *p, size_t n);
extern void (*ring_hook_barrier)(int kind);            /* 0 dmb ld, 1 dsb sy */
extern uint32_t (*ring_hook_mmio_rd)(volatile const uint32_t *a);
extern void (*ring_hook_mmio_wr)(volatile uint32_t *a, uint32_t v);
#define RING_INVAL(p, n) ring_hook_inval((p), (n))
#define RING_CLEAN(p, n) ring_hook_clean((p), (n))
#define RING_DMB_LD() ring_hook_barrier(0)
#define RING_DSB() ring_hook_barrier(1)
#define RING_RD(a) ring_hook_mmio_rd(a)
#define RING_WR(a, v) ring_hook_mmio_wr((a), (v))
#elif defined(RING_SW_R5)
#define RING_INVAL(p, n) ((void)0)
#define RING_CLEAN(p, n) ((void)0)
#define RING_DMB_LD() __asm__ volatile("dmb" ::: "memory")
#define RING_DSB() __asm__ volatile("dsb" ::: "memory")
#define RING_RD(a) (*(a))
#define RING_WR(a, v) (*(a) = (v))
#elif defined(__aarch64__)
static inline void ring_dc_range(const void *p, size_t n, int clean_only)
{
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)63, e = (uintptr_t)p + n;
    for (; a < e; a += 64) {
        if (clean_only) __asm__ volatile("dc cvac, %0" ::"r"(a) : "memory");
        else __asm__ volatile("dc civac, %0" ::"r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}
#define RING_INVAL(p, n) ring_dc_range((p), (n), 0)
#define RING_CLEAN(p, n) ring_dc_range((p), (n), 1)
#define RING_DMB_LD() __asm__ volatile("dmb ishld" ::: "memory")
#define RING_DSB() __asm__ volatile("dsb sy" ::: "memory")
#define RING_RD(a) (*(a))
#define RING_WR(a, v) (*(a) = (v))
#else
/* host build without hooks (x86 tools, e.g. a ring dump of a memory image): coherent, compiler barriers only */
#define RING_INVAL(p, n) ((void)0)
#define RING_CLEAN(p, n) ((void)0)
#define RING_DMB_LD() __asm__ volatile("" ::: "memory")
#define RING_DSB() __asm__ volatile("" ::: "memory")
#define RING_RD(a) (*(a))
#define RING_WR(a, v) (*(a) = (v))
#endif

/* ------------------------------------------------------------------ board -> software */
typedef struct {
    const uint8_t *frame;     /* into the ring slot: valid ONLY until the handler returns (copy what you keep) */
    unsigned len, flags;
    uint32_t seq;
    uint64_t t_pl;
    int gap;                  /* RING_GAP before this frame: DROP_BEFORE or a seq jump ( (5)) */
    uint32_t lost;            /* frames lost before this one by the seq jump (0 if unknown / none) */
} ring_frame_t;
typedef void (*ring_rx_fn)(void *ctx, const ring_frame_t *f);

typedef struct {
    const uint8_t *slots, *desc;           /* mapped ring buffer and descriptor array */
    uint32_t n;                            /* slots (power of 2) */
    volatile const uint32_t *prod;         /* ue_ringw prod_a / prod_r register (MMIO) */
    volatile uint32_t *cons;               /* ue_ringw cons_a / cons_r register (MMIO) */
    uint32_t c, c_pub, exp_seq;
    int seq_valid;
    unsigned k_pub;                        /* cons is written every k_pub frames (and at the end of a drain) */
    uint64_t frames, gaps, drop_before, seq_lost, bad_desc;
} ring_rx_t;

void ring_rx_init(ring_rx_t *r, const void *slots, const void *desc, uint32_t n, volatile const uint32_t *prod,
                  volatile uint32_t *cons, unsigned k_pub);
/* hand up to `max` frames to fn (0 = all available); returns the number handed out */
unsigned ring_rx_drain(ring_rx_t *r, ring_rx_fn fn, void *ctx, unsigned max);

/* UDP view of a frame: 0 = an IPv4 / UDP frame */
int ring_udp(const uint8_t *f, unsigned len, uint16_t *dport, const uint8_t **pl, unsigned *plen);

/* ------------------------------------------------------------------ TB completeness (rule 2 (c)) */
#define RING_TB_PEND 32
typedef struct {
    int used;
    uint32_t handle, len, got, gen;
    uint8_t *buf;                          /* malloc'ed copy (pointer lifetime: never a ring pointer) */
} ring_tb_ent_t;
typedef void (*ring_tb_fn)(void *ctx, uint32_t handle, const uint8_t *tb, uint32_t len);
typedef struct {
    ring_tb_ent_t e[RING_TB_PEND];
    int b1;                                /* the next 32-byte record beat is a TB record's second beat */
    int gap_pending, pay_seq_valid;
    uint32_t pay_seq;                      /* UQ1 seq of the last TB payload packet */
    uint32_t gen;                          /* +1 on every RING_GAP of the ring the TBs come from */
    ring_tb_fn deliver;
    void *ctx;
    int count_only;                        /* (plugin): track completeness only - no copy, no delivery (the glue copies the segments itself and never delivers a
         TB whose byte intervals do not cover it, ue_fab.c pl_complete) */
    uint64_t tb_rec, tb_done, ring_tb_partial, tb_orphan, tb_overflow, pay_lost;
} ring_tb_t;
void ring_tb_init(ring_tb_t *t, ring_tb_fn deliver, void *ctx);
void ring_tb_free(ring_tb_t *t);
/* a RING_GAP (DROP_BEFORE / ring seq jump): TBs opened before it are partial if the next TB payload packet's UQ1 seq
 * shows a lost payload packet (or there is no payload seq reference yet) - counted, dropped, never delivered */
void ring_tb_gap(ring_tb_t *t);
/* a TB_REC (0x13) UQ1 message (UDP payload): records (TB records with ACK and pdu_length > 0 open a pending TB) or,
 * flag PAYLOAD, a payload segment (aux0 offset, aux1 handle); a TB is delivered (copied) when complete */
void ring_tb_msg(ring_tb_t *t, const uint8_t *uq, unsigned ulen);

/* ------------------------------------------------------------------ software -> board */
enum { RING_TXC_JOB = 0, RING_TXC_CFG = 1, RING_TXC_KA = 2 };   /* (3) classes */
typedef struct {
    uint8_t *slots, *desc;
    uint32_t n;
    volatile uint32_t *prod;               /* ue_ringr prod_a / prod_r (MMIO) */
    volatile const uint32_t *cons;         /* ue_ringr cons_a / cons_r (MMIO) */
    uint32_t p, seq, c_cache;
    uint8_t hdr[42];                       /* Ethernet / IPv4 / UDP template (ring_hdr_template) */
    unsigned wait_us;                      /* CFG class: bounded wait (default 200 us) */
    uint64_t (*now_ns)(void);              /* clock for the bounded wait (NULL = CLOCK_MONOTONIC) */
    uint64_t frames, tx_full_job, tx_full_wait, tx_full_err, tx_full_ka;
} ring_tx_t;

void ring_hdr_template(uint8_t hdr[42], const uint8_t board_mac[6], const uint8_t host_mac[6], uint32_t board_ip,
                       uint32_t host_ip, uint16_t board_port, uint16_t host_port);
void ring_tx_init(ring_tx_t *t, void *slots, void *desc, uint32_t n, volatile uint32_t *prod,
                  volatile const uint32_t *cons, const uint8_t hdr[42]);
/* one frame = template + `plen` bytes of UDP payload (a UQ1 message: 38 + 4 nsamps bytes). Returns 0 = queued,
 * -1 = dropped (JOB / KA class on a full ring), -2 = CFG class still full after the bounded wait, -3 = too long */
int ring_tx_send(ring_tx_t *t, const uint8_t *udp, unsigned plen, int cls, uint64_t stamp);

#ifdef __cplusplus
}
#endif
#endif
