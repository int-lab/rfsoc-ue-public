/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * u8_fin_link.c: Links the CSI measurement finisher into the UE program under private names.
 */
/* measurement finisher linked into nr-uesoftmodem.
 *
 * In plain words: the finisher is u8_meas_fin.c, unchanged. It #includes OAI's csi_rx.c (of OAI v3.0.0)
 * to call OAI's own RI / PMI / CQI / dB functions. nr-uesoftmodem already contains OAI's csi_rx.o, so the four
 * functions csi_rx.c defines with global linkage would be defined twice. Here they are renamed u8fin_* for this one
 * translation unit (declarations and definitions alike, so the copy is complete and private); every other csi_rx.c
 * function is static. OAI's own pdsch_processing keeps calling OAI's own csi_rx.o (checked after the build:
 * scripts/c3_fin_check.sh). The copy is compiled with nr-uesoftmodem's own flags (same SIMD code as OAI's csi_rx.o).
 *
 * Same source as OAI's: the finisher's csi_rx.c must equal the working tree's; scripts/c3_fin_check.sh compares the
 * file and its directory's headers.
 * Exports: u8_fin_im, u8_fin_csi (u8_meas_fin.h); the glue (executables/ue_fab.c) passes them to ue_fab_set_fin. */
#define nr_ue_csi_rs_procedures u8fin_nr_ue_csi_rs_procedures
#define nr_ue_csi_im_procedures u8fin_nr_ue_csi_im_procedures
#define is_csi_rs_in_symbol u8fin_is_csi_rs_in_symbol
#define nr_csi_rs_cqi_estimation u8fin_nr_csi_rs_cqi_estimation
#include "u8_meas_fin.c"
