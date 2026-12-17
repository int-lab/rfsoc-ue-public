# Verilog modules

Small hand-written modules that the block design uses as module references. No signal processing.

| File | Task |
|---|---|
| `u9_glue.v` | resets per stage, start pulses, memories, stream multiplexers, clock crossings |
| `u9_dmcmd.v` | widens the data-mover commands to 40-bit addresses |
| `u9j_glue.v` | copies the decoder's results to `ue_fack` |
| `dcifork.v` | copies the uplink DCIs to `ue_ulgrant` |
| `fp_now_src.v` | gives `ue_ulgrant` the time bus as an always-full FIFO |
| `ulgrec_drop.v` | queue of `ue_ulgrant`'s records that drops instead of blocking |
| `ring_tcnt.v` | time counter of the ring cores |
| `slot_strobe.v` | interrupt to the Cortex-R5 at every slot start |
| `cnt_gray_cdc.v` | carries a counter into another clock domain |
| `sysref_capture.v` | captures SYSREF for the multi-tile synchronisation of the converters |
