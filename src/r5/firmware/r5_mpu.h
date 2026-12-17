/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_mpu.h: R5: memory protection unit, interface.
 */
#ifndef R5_MPU_H
#define R5_MPU_H
#include <stdint.h>
enum { R5_MPU_NORMAL_WB = 0, R5_MPU_NORMAL_NC = 1, R5_MPU_DEVICE = 2, R5_MPU_NORMAL_NC_RO = 3 /* ring R (read-only, XN) */ };
void r5_mpu_init(void);
/* n = 6..15 for runtime regions; base aligned to 2^log2size; NORMAL_NC is the ring / shared-memory type */
void r5_mpu_region(unsigned n, uint32_t base, unsigned log2size, int kind);
#endif
