/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_mpu.c: R5: memory protection unit set-up.
 */
/* Higher region number wins on overlap (Cortex-R5 TRM). SCTLR.BR = 0: an access outside every region faults. */
#include <stdint.h>
#include "r5_hw.h"
#include "r5_mpu.h"

/* DRACR attribute words */
#define AP_RW        (3u << 8)
#define AP_RO        (6u << 8)                              /* privileged + user read-only */
#define XN           (1u << 12)
#define NORMAL_WB    ((1u << 3) | (1u << 1) | (1u << 0))   /* TEX 001, C 1, B 1: write-back, write-allocate */
#define NORMAL_NC    (1u << 3)                              /* TEX 001, C 0, B 0 */
#define DEVICE_NS    (2u << 3)                              /* TEX 010, C 0, B 0: non-shareable device */

static void mpu_set(unsigned n, uint32_t base, unsigned log2size, uint32_t attr)
{
    __asm__ volatile("mcr p15, 0, %0, c6, c2, 0" ::"r"(n));                              /* RGNR */
    __asm__ volatile("mcr p15, 0, %0, c6, c1, 0" ::"r"(base));                           /* DRBAR */
    __asm__ volatile("mcr p15, 0, %0, c6, c1, 4" ::"r"(attr));                           /* DRACR */
    __asm__ volatile("mcr p15, 0, %0, c6, c1, 2" ::"r"(((log2size - 1u) << 1) | 1u));    /* DRSR + enable */
    dsb();
    isb();
}

void r5_mpu_region(unsigned n, uint32_t base, unsigned log2size, int kind)
{
    uint32_t a = kind == R5_MPU_NORMAL_NC_RO ? AP_RO | NORMAL_NC | XN
               : AP_RW | (kind == R5_MPU_NORMAL_WB ? NORMAL_WB : kind == R5_MPU_NORMAL_NC ? NORMAL_NC | XN : DEVICE_NS | XN);
    mpu_set(n, base, log2size, a);
}

void r5_mpu_init(void)
{
#ifdef R5_MPU_MIN
    r5_mpu_region(0, 0x00000000u, 18, R5_MPU_NORMAL_WB);         /* TCM 0x0-0x3FFFF (lockstep ATCM 128 K + BTCM 128 K) */
    r5_mpu_region(1, 0xF9000000u, 16, R5_MPU_DEVICE);             /* RPU GIC (distributor + CPU interface) only */
    r5_mpu_region(2, 0xFF260000u, 16, R5_MPU_DEVICE);             /* IOU_SCNTRS (system counter, read-only use) [verify] */
    r5_mpu_region(3, 0xFF9A0000u, 16, R5_MPU_DEVICE);             /* RPU_GLBL_CNTL / RPU0_CFG (read-only use) */
    /* NOT mapped: CRL_APB / PMU_GLOBAL / UART / OCM / PL - a stray pointer there faults instead of resetting something */
#else
    r5_mpu_region(0, 0x00000000u, 31, R5_MPU_NORMAL_WB);         /* DDR low 2 GiB (TCM at 0 / 0x20000 overrides internally) */
    r5_mpu_region(1, R5_DDR_FW_BASE, 18, R5_MPU_NORMAL_WB);       /* rproc_0_fw_image 256 KiB (route 2 code / data) */
    r5_mpu_region(2, R5_VRING0_BASE, 18, R5_MPU_NORMAL_NC);       /* vrings + first 224 KiB of the vdev buffer */
    r5_mpu_region(3, 0x3ED80000u, 20, R5_MPU_NORMAL_NC);          /* rest of the vdev buffer (to 0x3EE4_8000) */
    r5_mpu_region(4, R5_PL_BASE, R5_PL_SIZE_LOG2, R5_MPU_DEVICE); /* PL registers via HPM0 */
    r5_mpu_region(5, 0xF8000000u, 27, R5_MPU_DEVICE);             /* LPD / FPD peripherals: GIC, IPI, UART, OCM, CSU */
#endif
    /* 6..15: runtime (r5_mpu_region from the config: the shared page, ring R, the A53 <-> R5 side rings) */

    uint32_t s;
    __asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(s));
    s |= (1u << 0) | (1u << 2) | (1u << 12);                       /* M, C, I */
    s &= ~(1u << 17);                                              /* BR = 0: no background region */
    dsb();
    __asm__ volatile("mcr p15, 0, %0, c1, c0, 0" ::"r"(s));
    isb();
}

void r5_pmu_init(void)
{
    uint32_t v = (1u << 0) | (1u << 2);                            /* PMCR.E, PMCR.C (reset the cycle counter) */
    __asm__ volatile("mcr p15, 0, %0, c9, c12, 0" ::"r"(v));
    v = 1u << 31;                                                  /* PMCNTENSET: cycle counter */
    __asm__ volatile("mcr p15, 0, %0, c9, c12, 1" ::"r"(v));
    isb();
}
