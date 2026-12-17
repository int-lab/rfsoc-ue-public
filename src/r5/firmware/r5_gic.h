/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_gic.h: R5: interrupt controller, interface.
 */
#ifndef R5_GIC_H
#define R5_GIC_H
#include <stdint.h>
typedef void (*r5_irq_fn)(void *ctx, unsigned id);
void r5_gic_init(void);
int r5_gic_attach(unsigned id, int edge, uint8_t prio, r5_irq_fn fn, void *ctx);
void r5_irq_dispatch(void);
void r5_irq_enable(void);
void r5_irq_disable(void);
extern volatile uint32_t r5_irq_spurious, r5_irq_unhandled;
#endif
