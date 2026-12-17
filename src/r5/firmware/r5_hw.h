/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_hw.h: R5: addresses of the hardware registers it uses.
 */
#ifndef R5_HW_H
#define R5_HW_H
#include <stdint.h>

/* ---- R5_0 local view (split mode, VINITHI = 0) */
#define R5_ATCM_BASE      0x00000000u   /* 64 KiB: vectors + code + rodata */
#define R5_BTCM_BASE      0x00020000u   /* 64 KiB: data, bss, trace buffer, stacks */
#define R5_TCM_SIZE       0x00010000u

/* ---- reserved DDR (route 2 = remoteproc; ordinary Linux RAM until the overlay reserves it) */
#define R5_DDR_FW_BASE    0x3ED00000u   /* rproc_0_fw_image, 256 KiB (no-map) */
#define R5_DDR_FW_SIZE    0x00040000u
#define R5_VRING0_BASE    0x3ED40000u   /* 16 KiB */
#define R5_VRING1_BASE    0x3ED44000u   /* 16 KiB */
#define R5_VBUF_BASE      0x3ED48000u   /* 1 MiB shared-dma-pool */
#define R5_VBUF_SIZE      0x00100000u

/* ---- PL (M_AXI_HPM0_FPD): Device, 256 MiB */
#define R5_PL_BASE        0xA0000000u
#define R5_PL_SIZE_LOG2   28

/* ---- RPU GIC (PL390 / GICv1) [verify UG1085 "RPU GIC"]: distributor and CPU interface */
#define GICD_BASE         0xF9000000u
#define GICC_BASE         0xF9001000u
#define GICD_CTLR         (GICD_BASE + 0x000)
#define GICD_ISENABLER(n) (GICD_BASE + 0x100 + 4 * (n))
#define GICD_ICENABLER(n) (GICD_BASE + 0x180 + 4 * (n))
#define GICD_ICPENDR(n)   (GICD_BASE + 0x280 + 4 * (n))
#define GICD_IPRIORITYR   (GICD_BASE + 0x400)   /* byte per id */
#define GICD_ITARGETSR    (GICD_BASE + 0x800)   /* byte per id */
#define GICD_ICFGR(n)     (GICD_BASE + 0xC00 + 4 * (n))
#define GICC_CTLR         (GICC_BASE + 0x000)
#define GICC_PMR          (GICC_BASE + 0x004)
#define GICC_IAR          (GICC_BASE + 0x00C)
#define GICC_EOIR         (GICC_BASE + 0x010)

/* PL -> PS interrupts pl_ps_irq0[0..7] = GIC ids 121..128 ([0] ring A (APU only), [1] IRQ R, [2] slot strobe) */
#define IRQ_ID_RING_R     122u
#define IRQ_ID_SLOT       123u
#define GIC_ID_MAX        192u

/* ---- PMU (power management unit) global registers: read-only checks done from JTAG, not from here */
#define PMU_GLOBAL_PWR_STATE  0xFFD80100u   /* [verify bits in UG1087] */
#define RPU_GLBL_CNTL         0xFF9A0000u   /* bit 3 SLSPLIT [verify] */

/* ---- Cadence UART0: ONLY for the QEMU build (-DR5_UART_QEMU). */
#define UART0_BASE        0xFF000000u

static inline void mmio_w32(uint32_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline uint32_t mmio_r32(uint32_t a) { return *(volatile uint32_t *)a; }
static inline void mmio_w8(uint32_t a, uint8_t v) { *(volatile uint8_t *)a = v; }
static inline void dsb(void) { __asm__ volatile("dsb" ::: "memory"); }
static inline void isb(void) { __asm__ volatile("isb" ::: "memory"); }

/* PMU cycle counter (PMCCNTR), enabled by r5_pmu_init() */
static inline uint32_t r5_cycles(void)
{
    uint32_t v;
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(v));
    return v;
}
void r5_pmu_init(void);
#endif
