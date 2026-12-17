/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u8_pack.h: Measurement job compiler: interface.
 */
/* MEAS job compiler + 128-bit job-word packer in plain C.
 *
 * u8p_nzp / u8p_im are the struct form of own compiler: same OAI calls (get_csi_mapping_parms, get_cdm_group_size),
 * same reject rule. u8p_pack is the C twin of the bench's pack_nzp / pack_im. */
#ifndef U8_PACK_H
#define U8_PACK_H
#include <stdint.h>
#include "fapi_nr_ue_interface.h"

enum { U8P_OK = 0, U8P_REJ_ZP = 1, U8P_REJ_BITMAP = 2, U8P_REJ_PORTS = 3, U8P_REJ_DENSITY = 4, U8P_REJ_SYMBOLS = 5,
       U8P_REJ_FIELD = 6 /* a value does not fit its job-word field (never truncated) */ };
const char *u8p_rej_name(int code); /* "zp", "bitmap", "ports", "density", "symbols" = job.txt reasons */

typedef struct {
  int kind;            /* 1 NZP CSI-RS, 2 CSI-IM */
  int frame, slot;
  /* NZP */
  int res, csi_type, scramb, start, nrb, dens, ports, size, gs, kprime, lprime;
  int kbar[4], lbar_off[4], j[4];
  int alpha_x2, rho_x2, pcoss, ls_en, l0;
  /* CSI-IM */
  int im_start, im_nrb, im_bwp, im_k[4], im_l[4], dc;
} u8p_job_t;

/* NZP CSI-RS PDU -> job fields; returns U8P_OK or a U8P_REJ_* code (job not to be sent) */
int u8p_nzp(const fapi_nr_dl_config_csirs_pdu_rel15_t *c, int frame, int slot, int res, u8p_job_t *j);
/* CSI-IM PDU -> job fields */
int u8p_im(const fapi_nr_dl_config_csiim_pdu_rel15_t *c, int frame, int slot, int n_rb_dl, u8p_job_t *j);
/* fields -> the 128-bit job word as 2 little-endian 64-bit words (w[0] = bits 63:0). Returns 0, or U8P_REJ_FIELD when
 * a value does not fit (the word is then not to be sent). */
int u8p_pack(const u8p_job_t *j, uint64_t w[2]);
#endif
