/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_h5.h: Switches for cheaper staging passes.
 */
#ifndef FPH_H5_H
#define FPH_H5_H
void fph_set_h5(int one, int cap_pct); /* cap_pct 0 or 50..400 */
void fph_set_h5_fit(int on);
void fph_h5_note(uint16_t ul, uint32_t tbs); /* fph_rec calls it: the board built / repeated a TB for this slot (tbs 0 = a repeat) */
#define FPH_FIT_MIN 48     /* a smaller rest of a TB is left as padding (a PDU costs 5-6 bytes of headers and ~10 us) */
#define FPH_FIT_CHUNK 1600 /* the largest PDU asked for with fit (an IP packet of 1 500 B + headers in one piece) */
typedef struct { uint32_t pass, msgs, rep, capped; } fph_h5_t; /* staging steps, messages of them, repeats, passes the cap ended */
const fph_h5_t *fph_h5_n(void);
#endif
