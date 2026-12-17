/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5o_log.h: Logging and asserts for the OAI code on the R5.
 */
/* LOG_D / LOG_I: nothing; LOG_E / LOG_W: a counter (r5o_log_e / r5o_log_w); AssertFatal: r5o_assert(line). */
#ifndef R5O_LOG_H
#define R5O_LOG_H
#include <stdint.h>
extern volatile uint32_t r5o_log_e, r5o_log_w;
void r5o_assert(int line);
#define LOG_E(c, ...) ((void)(r5o_log_e++))
#define LOG_W(c, ...) ((void)(r5o_log_w++))
#define LOG_I(c, ...) ((void)0)
#define LOG_D(c, ...) ((void)0)
#define AssertFatal(cond, ...) do { if (!(cond)) r5o_assert(__LINE__); } while (0)
#endif
