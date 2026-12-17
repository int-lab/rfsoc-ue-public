/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_s7.h: Switch for keeping the fabric's uplink armed over a re-configuration.
 */
/* In plain words: until now EVERY apply of OAI's MAC made the arm-time checks stale, and stale while armed = disarm
 * (77-90 ms without uplink at K2 2). With the switch on, the glue derives the tables in the first pass after the
 * apply and gives a verdict
 *   FPH_S7_EQUAL    the tables are byte for byte those the fabric holds and nothing staged belongs to a bearer that was released / re-established:
 *                   stay armed; the second arm-time check (the self-test of the DCI field maps) is repeated in a later pass, while armed; if it fails: disarm.
 *   FPH_S7_CHANGED anything else: disarm, new tables, arm again. An announced apply does not disarm by itself: the glue derives under the hold too (a second apply moves seq again = another derivation), so a table that did
 * change is noticed as early as before. Everything that is not a table and that the arm asks for (SRS, UCI on PUSCH,
 * power branch, transform precoding, symbols, PT-RS, CBG, F-ACK, mode) is asked again in every pass, as before. One
 * driver per process. Off (default) = the driver of before. */
#ifndef FPH_S7_H
#define FPH_S7_H
#include <stdint.h>
#include "fph_drv.h"
#ifdef __cplusplus
extern "C" {
#endif
enum { FPH_S7_CHANGED = 0, FPH_S7_EQUAL = 1 };
void fph_s7_on(int on); /* before the session goes live */
/* each pass, before fph_chk_due: an apply that keeps the checks valid is noted here, everything else is left to fph_chk_due */
void fph_s7_seq(fph_chk_t *k, const fph_drv_t *d, uint64_t seq, int verdict);
int fph_s7_armed(const fph_drv_t *d); /* an arm is asked for or in force, no disarm on its way */
typedef struct { uint32_t kept, changed, st_again, st_bad; } fph_s7_t;
const fph_s7_t *fph_s7_n(void);
#ifdef __cplusplus
}
#endif
#endif
