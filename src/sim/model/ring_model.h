/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ring_model.h: Model of the fabric side of the rings: interface.
 */
/* the benches compare the cores with them at quiescent points.
 * Memory = a flat byte array standing for physical addresses [0, mem_size). */
#ifndef RING_MODEL_H
#define RING_MODEL_H
#include <stdint.h>
#include "ring_defs.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* registers (software writes) */
    uint64_t base_a, base_r, desc_a, desc_r;
    unsigned n_log2_a, n_log2_r;
    uint32_t cons_a, cons_r, cls_r, cls_urgent;
    unsigned holdoff, n_max, tick_us, wd_ms, ctl;
    /* state */
    uint32_t prod_a, prod_r, seq_a, seq_r, urg_end, cl_a;
    int dba, dbr, armed, irq_a, irq_r, wd_flag;
    uint64_t t_arm, t_wd;
    uint32_t hwm;
    /* counters */
    uint32_t frames_a, frames_r, drop_full_a, drop_full_r, drop_len, drop_off, irqs_a, irqs_r, wd_cnt;
} ringw_model_t;

void ringw_model_clear(ringw_model_t *m, uint64_t tnow);
/* one frame of `len` bytes (any length; > RING_MAX_LEN or 0 = drop_len) arriving at time tnow (t_pl = tnow) */
void ringw_model_frame(ringw_model_t *m, uint8_t *mem, const uint8_t *fr, unsigned len, uint64_t tnow);
/* the per-call tail: IRQ levels, watchdog, high-water mark at time tnow with the current cons registers */
void ringw_model_tick(ringw_model_t *m, uint64_t tnow, unsigned fifo_cnt);

typedef struct {
    uint64_t base_a, base_r, desc_a, desc_r;
    unsigned n_log2_a, n_log2_r, ctl;
    uint32_t prod_a, prod_r;
    uint32_t cons_a, cons_r, exp_a, exp_r;
    uint32_t frames_a, frames_r, bad_len_a, bad_len_r, seq_gap_a, seq_gap_r;
} ringr_model_t;

void ringr_model_clear(ringr_model_t *m);
/* one step: if a ring has a frame (R first) take it; returns 0 = nothing, 1 = a frame consumed and emitted (bytes in
 * out[0..*olen)), 2 = a frame consumed and refused (bad length); *ring = 0 (A) / 1 (R) */
int ringr_model_step(ringr_model_t *m, const uint8_t *mem, uint8_t *out, unsigned *olen, int *ring);
static inline uint16_t ringr_model_drop16(const ringr_model_t *m)
{ return (uint16_t)(m->bad_len_a + m->bad_len_r + m->seq_gap_a + m->seq_gap_r); }

#ifdef __cplusplus
}
#endif
#endif
