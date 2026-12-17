/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5_log.h: R5: trace buffer, interface.
 */
#ifndef R5_LOG_H
#define R5_LOG_H
#include <stdarg.h>
#include <stdint.h>
#define R5_TRACE_LEN 4096
extern char r5_trace_buf[R5_TRACE_LEN];
extern volatile uint32_t r5_trace_wr;
void r5_log(const char *f, ...); /* %d %u %x %s %c only; uint32_t args are fine (32-bit) */
void r5_vlog(const char *f, va_list ap);
#endif
