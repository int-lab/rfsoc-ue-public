/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_k32.h: Switch for an early epoch request.
 */
#ifndef FPH_K32_H
#define FPH_K32_H
#include <stdint.h>
void fph_drv_ep_early(int on);      /* before the session goes live */
uint32_t fph_drv_ep_early_n(int late); /* 0: epochs asked early; 1: late confirmations that freed the slots before the daemon answered */
#endif
