/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_gic.c: R5: interrupt controller set-up.
 */
/* IDs: 123 = slot strobe (pl_ps_irq0[2], rising edge, 1 us pulse), 122 = IRQ R (ring R level: prod_r != cons_r).
 * The APU GIC keeps both masked (no Linux node); only R5_0 is targeted here (ITARGETSR byte = 0x01) [verify the RPU GIC's
 * CPU numbering: R5_0 = bit 0]. */
#include <stdint.h>
#include "r5_hw.h"
#include "r5_gic.h"

static r5_irq_fn g_handlers[GIC_ID_MAX];
static void *g_ctx[GIC_ID_MAX];
volatile uint32_t r5_irq_spurious, r5_irq_unhandled;

void r5_gic_init(void)
{
    mmio_w32(GICD_CTLR, 0);
    for (unsigned n = 0; n < GIC_ID_MAX / 32; n++) {
        mmio_w32(GICD_ICENABLER(n), 0xFFFFFFFFu);
        mmio_w32(GICD_ICPENDR(n), 0xFFFFFFFFu);
    }
    mmio_w32(GICC_PMR, 0xF0);       /* priorities < 0xF0 pass */
    mmio_w32(GICC_CTLR, 1);
    mmio_w32(GICD_CTLR, 1);
}

int r5_gic_attach(unsigned id, int edge, uint8_t prio, r5_irq_fn fn, void *ctx)
{
    if (id >= GIC_ID_MAX || id < 32)
        return -1;
    g_handlers[id] = fn;
    g_ctx[id] = ctx;
    uint32_t a = GICD_ICFGR(id / 16), sh = 2 * (id % 16) + 1, v = mmio_r32(a);
    v = edge ? (v | (1u << sh)) : (v & ~(1u << sh));                  /* [verify] edge option for PL IRQs (UG1085 ICDICFR) */
    mmio_w32(a, v);
    mmio_w8(GICD_IPRIORITYR + id, prio);
    mmio_w8(GICD_ITARGETSR + id, 0x01);
    mmio_w32(GICD_ISENABLER(id / 32), 1u << (id % 32));
    return 0;
}

/* called from _irq (r5_start.S) in IRQ mode */
void r5_irq_dispatch(void)
{
    uint32_t iar = mmio_r32(GICC_IAR), id = iar & 0x3FF;
    if (id >= 1020) {
        r5_irq_spurious++;
        return;
    }
    if (id < GIC_ID_MAX && g_handlers[id])
        g_handlers[id](g_ctx[id], id);
    else
        r5_irq_unhandled++;
    mmio_w32(GICC_EOIR, iar);
}

void r5_irq_enable(void) { __asm__ volatile("cpsie i" ::: "memory"); }
void r5_irq_disable(void) { __asm__ volatile("cpsid i" ::: "memory"); }
