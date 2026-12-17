# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Floorplan and implementation-only constraints. Used in implementation only, processed late.
# All pblocks are soft and follow the clock regions. They keep cores that exchange wide streams close to each other,
# close to the UltraRAM columns they use and close to the hard SD-FEC sites.


# Radio front end (122.88 MHz): FFT, IFFT, packet parser, samplers
create_pblock pb_ue_fe
resize_pblock [get_pblocks pb_ue_fe] -add {CLOCKREGION_X4Y6:CLOCKREGION_X5Y7 CLOCKREGION_X5Y5:CLOCKREGION_X5Y5}
set_property IS_SOFT TRUE [get_pblocks pb_ue_fe]
add_cells_to_pblock [get_pblocks pb_ue_fe] [get_cells -hier -filter {NAME =~ */ue_fft || NAME =~ */ue_ifft || NAME =~ */xfft_rx || NAME =~ */xfft_tx || NAME =~ */xfft_rx_rs || NAME =~ */xfft_tx_rs}]
add_cells_to_pblock [get_pblocks pb_ue_fe] [get_cells -hier -filter {NAME =~ */ue_rxp || NAME =~ */ue_rxpk || NAME =~ */ue_txmux || NAME =~ */ue_hb || NAME =~ */ue_time || NAME =~ */rxf_fifo || NAME =~ */ref_fifo}]
add_cells_to_pblock [get_pblocks pb_ue_fe] [get_cells -hier -filter {NAME =~ */ue_refork || NAME =~ */ue_prtx || NAME =~ */ue_ulsrc}]

# Transmit sample buffer: 16 UltraRAMs of row X0Y7
create_pblock pb_ue_txs
resize_pblock [get_pblocks pb_ue_txs] -add {CLOCKREGION_X0Y7:CLOCKREGION_X1Y7}
set_property IS_SOFT TRUE [get_pblocks pb_ue_txs]
add_cells_to_pblock [get_pblocks pb_ue_txs] [get_cells -hier -filter {NAME =~ */ue_txs}]

# Converter side: front-end control and the AXI-Lite interconnect of the radio cores
create_pblock pb_ue_rfe
resize_pblock [get_pblocks pb_ue_rfe] -add {CLOCKREGION_X5Y2:CLOCKREGION_X5Y4}
set_property IS_SOFT TRUE [get_pblocks pb_ue_rfe]
add_cells_to_pblock [get_pblocks pb_ue_rfe] [get_cells -hier -filter {NAME =~ */trx_ctrl || NAME =~ */sc_rf}]

# Job and record hub, next to the processor system
create_pblock pb_ue_ctl
resize_pblock [get_pblocks pb_ue_ctl] -add {CLOCKREGION_X1Y0:CLOCKREGION_X2Y1}
set_property IS_SOFT TRUE [get_pblocks pb_ue_ctl]
add_cells_to_pblock [get_pblocks pb_ue_ctl] [get_cells -hier -filter {NAME =~ */ue_jobdmx || NAME =~ */ue_recmux || NAME =~ */tb_dm || NAME =~ */dmcmd}]

# SD-FEC sites of the two LDPC decoders. A device rule (DRC FECPL-3) allows only certain site combinations:
# {X0Y2, X0Y4} for the decoders with X0Y6 for the encoder is one of them.
set_property LOC FE_X0Y2 [get_cells -hier -filter {REF_NAME == FE && NAME =~ */sd_fec_dec0/*}]
set_property LOC FE_X0Y4 [get_cells -hier -filter {REF_NAME == FE && NAME =~ */sd_fec_dec1/*}]

# Ring of the received resource elements (17 UltraRAMs) with its writer, its readers and the PDSCH dispatcher
create_pblock pb_ue_ring
resize_pblock [get_pblocks pb_ue_ring] -add {CLOCKREGION_X0Y4:CLOCKREGION_X1Y5}
set_property IS_SOFT TRUE [get_pblocks pb_ue_ring]
add_cells_to_pblock [get_pblocks pb_ue_ring] [get_cells -hier -filter {NAME =~ */ue_rering || NAME =~ */ue_pdsch_rd || NAME =~ */ring_mem || NAME =~ */ring_rd || NAME =~ */ue_rarb || NAME =~ */ue_pdisp || NAME =~ */fstart}]

# HARQ combiner and the input side of the LDPC decoders (UltraRAM row X0Y3)
create_pblock pb_ue_harq
resize_pblock [get_pblocks pb_ue_harq] -add {CLOCKREGION_X0Y3:CLOCKREGION_X2Y3}
set_property IS_SOFT TRUE [get_pblocks pb_ue_harq]
add_cells_to_pblock [get_pblocks pb_ue_harq] [get_cells -hier -filter {NAME =~ */du_harq_comb || NAME =~ */du_ldpc_feed || NAME =~ */chbuf_mem}]

# PDSCH channel estimation with its inverse DFT
create_pblock pb_ue_dle
resize_pblock [get_pblocks pb_ue_dle] -add {CLOCKREGION_X2Y2:CLOCKREGION_X4Y2}
set_property IS_SOFT TRUE [get_pblocks pb_ue_dle]
add_cells_to_pblock [get_pblocks pb_ue_dle] [get_cells -hier -filter {NAME =~ */ue_chest || NAME =~ */du_idft4096}]

# PDCCH blind decoding
create_pblock pb_ue_pdc
resize_pblock [get_pblocks pb_ue_pdc] -add {CLOCKREGION_X3Y0:CLOCKREGION_X5Y1}
set_property IS_SOFT TRUE [get_pblocks pb_ue_pdc]
add_cells_to_pblock [get_pblocks pb_ue_pdc] [get_cells -hier -filter {NAME =~ */ue_pdcch_ctl || NAME =~ */ue_pdcch_est || NAME =~ */ue_pdcch_cand || NAME =~ */ue_polar_sc || NAME =~ */ue_polar_ctl || NAME =~ */ue_pdcch_cbrd || NAME =~ */cb_mem}]

# SD-FEC site of the LDPC encoder
set_property LOC FE_X0Y6 [get_cells -hier -filter {REF_NAME == FE && NAME =~ */sd_fec_enc/*}]

# Uplink composer and the buffer of encoded bits (UltraRAM row X0Y6)
create_pblock pb_ue_ulc
resize_pblock [get_pblocks pb_ue_ulc] -add {CLOCKREGION_X0Y6:CLOCKREGION_X1Y6}
set_property IS_SOFT TRUE [get_pblocks pb_ue_ulc]
add_cells_to_pblock [get_pblocks pb_ue_ulc] [get_cells -hier -filter {NAME =~ */ue_ulcomp2p || NAME =~ */ul_fbuf}]

# The decoder control works with the HARQ combiner every clock; the measurement core reads the resource-element ring
add_cells_to_pblock [get_pblocks pb_ue_harq] [get_cells -hier -filter {NAME =~ */ue_pdsch_dec_ctl || NAME =~ */ue_pdsch_ind}]
add_cells_to_pblock [get_pblocks pb_ue_ring] [get_cells -hier -filter {NAME =~ */ue_meas}]

# Status read-back of the RF data converter crosses clock domains. The IP declares these paths false, but its constraint
# does not match inside this block design, so it is repeated here.
set_false_path -from [get_clocks -quiet {RFADC*_CLK RFDAC*_CLK}] -to [get_pins -filter {REF_PIN_NAME == D} -of [get_cells -hier -filter {NAME =~ */usp_rf_data_converter/inst/IP2Bus_Data_reg[*]}]]
