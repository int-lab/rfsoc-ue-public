/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Qiang Liu
 * r5c_pusch.h: The plain form of one PUSCH job.
 */
#ifndef R5C_PUSCH_H
#define R5C_PUSCH_H
#include <stdint.h>
/* the PUSCH PDU fields OAI's nr_config_pusch_pdu writes for a C-RNTI DCI 0_1 + those P10's compiler reads (X-macro: the library
   and the host reference fill the same flat struct). vrb_to_prb_mapping / frequency_hopping are NOT written by OAI for 0_1 (the
   latter unless hopping is configured): in OAI's live PDU they hold the ul_config entry's old bytes (named class STALE) */
#define R5C_PUSCH_FIELDS(X)                                                                                                    \
  X(pdu_bit_map) X(rnti) X(bwp_size) X(bwp_start) X(subcarrier_spacing) X(target_code_rate) X(qam_mod_order) X(mcs_index)     \
  X(mcs_table) X(transform_precoding) X(data_scrambling_id) X(nrOfLayers) X(Tpmi) X(ul_dmrs_symb_pos) X(dmrs_config_type)     \
  X(ul_dmrs_scrambling_id) X(scid) X(num_dmrs_cdm_grps_no_data) X(dmrs_ports) X(resource_alloc) X(rb_start) X(rb_size)        \
  X(vrb_to_prb_mapping) X(frequency_hopping) X(start_symbol_index) X(nr_of_symbols) X(tbslbrm) X(ldpcBaseGraph)              \
  X(ulsch_indicator) X(handle) X(cyclic_prefix) X(tx_direct_current_location) X(uplink_frequency_shift_7p5khz)
#define R5C_PUSCH_DATA_FIELDS(X) X(rv_index) X(harq_process_id) X(new_data_indicator) X(tb_size) X(num_cb)
#define R5C_PUSCH_UCI_FIELDS(X) X(harq_ack_bit_length) X(alpha_scaling) X(beta_offset_harq_ack) X(beta_offset_csi1) X(beta_offset_csi2)
#define R5C_PUSCH_NF 33
#define R5C_UL_X_DECL(f) uint32_t f;
typedef struct {
  R5C_PUSCH_FIELDS(R5C_UL_X_DECL)
  R5C_PUSCH_DATA_FIELDS(R5C_UL_X_DECL)
  R5C_PUSCH_UCI_FIELDS(R5C_UL_X_DECL)
  uint32_t csi_p1_bits, csi_p2_bits;   /* pusch_uci.csi_payload.p1_bits / p2_bits */
  uint32_t low_papr_group_number, low_papr_sequence_number; /* dfts_ofdm (transform precoding only) */
  int32_t tx_power;                    /* get_pusch_tx_power_ue: NOT computed on the R5 (0; the job does not carry it) */
  /* the step's context (not PDU members): the TX slot OAI chose (nr_ue_pusch_scheduler) and the DCI's side requests */
  int32_t frame_tx, slot_tx, k2, srs_req, csi_req;
} r5c_pusch_t;

#endif
