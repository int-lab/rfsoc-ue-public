/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_jobb.h: PDSCH job builder: interface.
 */
#ifndef R5C_JOBB_H
#define R5C_JOBB_H
#include "r5c_msg.h"
/* returns the verdict (0 = send) and fills o (words, tbs, verdict); o->abs_slot / handle copied from the request */
int r5c_pdsch_build(const r5c_pdsch_req_t *rq, r5c_job_out_t *o);
#endif
