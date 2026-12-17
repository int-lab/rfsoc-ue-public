/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5o_glue.c: Counters and assert handler for the OAI code on the R5.
 */
#include "../oai/nr_tbs_tools.c"
#include "../oai/nr_segmentation.c"
volatile uint32_t r5o_log_e, r5o_log_w;
