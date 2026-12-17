/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * ue_fab_dlcfg_canon.h: Canonical form of the downlink configuration record (so an unchanged configuration is
 *   recognised).
 */
/* Included by executables/ue_fab.c before rl_cfg
 *
 * In plain words: OAI clears a slot's DCI 1_1 width row after each DCI it decodes there (NR_IF_Module.c:302) and refills it before
 * that slot's next decode (nr_ue_dci_configuration.c:209). A snapshot therefore catches a different set of filled rows every time:
 * the checksum changed every ~2 s (rl_cfg's period) although the MAC configuration did not (the R5 then applied it again and again; every
 * change was in nb11 / nb11_valid only). The canonical form: while every OTHER byte of the
 * record is unchanged (gen / csum / nb11 / nb11_valid excluded, mac_applies included = the same MAC configuration), a row the
 * snapshot found cleared takes the row last seen filled for that slot. Same rule as the R5's own keep_r (r5c_dci.c: "the rows the R5
 * knew stay known"), now on the A53 before the checksum: the R5 ends with the same rows (or more), and a generation is published
 * only when a byte outside the rows changes or a row is seen for the first time / with other widths.
 * Any other byte change (a MAC config apply, RA state, the cell, K1 floor ...) resets the remembered rows to the snapshot's own. */
#ifndef UE_FAB_DLCFG_CANON_H
#define UE_FAB_DLCFG_CANON_H
#include <stdint.h>
#include <string.h>

typedef struct {
  int have;
  r5c_dlcfg_t key;                  /* the last snapshot with gen / csum / nb11 / nb11_valid zeroed */
  uint8_t row[R5C_SLOTS][R5C_NB_N]; /* the 1_1 width rows seen filled under this key */
  uint8_t ok[R5C_SLOTS];
  uint64_t n_reset, n_filled;       /* key changes; rows filled from memory (summed over snapshots) */
} r5c_dlcfg_canon_t;

/* c: a filled snapshot (gen as the caller wants it in the checksum). Rewrites cleared rows from memory, recomputes c->csum.
   Returns the number of rows filled from memory. */
static inline int r5c_dlcfg_canon(r5c_dlcfg_canon_t *m, r5c_dlcfg_t *c)
{
  r5c_dlcfg_t k = *c;
  k.gen = 0, k.csum = 0;
  memset(k.nb11, 0, sizeof k.nb11), memset(k.nb11_valid, 0, sizeof k.nb11_valid);
  if (!m->have || memcmp(&k, &m->key, sizeof k)) {
    m->key = k, m->have = 1, m->n_reset++;
    memset(m->ok, 0, sizeof m->ok);
  }
  for (int sl = 0; sl < R5C_SLOTS; sl++)
    if (c->nb11_valid[sl])
      memcpy(m->row[sl], c->nb11[sl], R5C_NB_N), m->ok[sl] = 1;
  int filled = 0;
  for (int sl = 0; sl < R5C_SLOTS; sl++)
    if (!c->nb11_valid[sl] && m->ok[sl])
      memcpy(c->nb11[sl], m->row[sl], R5C_NB_N), c->nb11_valid[sl] = 1, filled++;
  m->n_filled += (uint64_t)filled;
  c->csum = r5c_dlcfg_csum(c);
  return filled;
}
#endif
