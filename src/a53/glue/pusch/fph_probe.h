/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * fph_probe.h: A side-effect-free copy of OAI's MAC state on which the table derivation runs: interface.
 */
/* F-PUSCH: the side-effect-free probe MAC. The host derives the board's tables (field maps, TDA / DMRS
 * / antenna-port / precoding tables, ...) by running OAI's OWN DCI path on probe payloads (derive_cfg of
 * fpusch/ref/fp_gen.c). So the probe runs on a SHADOW instance: a byte copy of the live NR_UE_MAC_INST_t (taken under
 * its if_mutex) whose write targets outside the struct - the UL / DL config request arrays - are the shadow's own,
 * with fresh mutexes and a fresh UL HARQ table. The configuration (ASN.1 trees, BWP structs) is shared and only read.
 * Tested on a PC: the whole writable memory of the process is compared before / after a full
 * derivation on the shadow - not one byte of the live instance, its config arrays, BWP structs or LC lists changes;
 * the same derivation on the live instance (control) changes them; the shadow's tables = the live derivation's.
 * Compiled in OAI's context (mac_defs.h). */
#ifndef FPH_PROBE_H
#define FPH_PROBE_H
#include "LAYER2/NR_MAC_UE/mac_defs.h"

typedef struct {
  NR_UE_MAC_INST_t *m;               /* the shadow instance (malloc'd) */
  fapi_nr_ul_config_request_t *ul;   /* its own config request arrays */
  fapi_nr_dl_config_request_t *dl;
  int n;                             /* slots per frame */
} fph_probe_t;

/* the shadow of `live` (the caller holds live->if_mutex or knows no other thread writes it). 0 ok, -1 no memory / no cell */
int fph_probe_open(fph_probe_t *p, const NR_UE_MAC_INST_t *live);
/* before each probe DCI: the shadow's UL / DL config requests empty again (the probe takes its PDU from them) */
void fph_probe_clear(fph_probe_t *p);
void fph_probe_close(fph_probe_t *p);
/* the reused shadow mappings {start, end} m, ul, dl */
void fph_probe_spans(uintptr_t sp[3][2]);
#endif
