# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Runs before place_design.
# 1. The tight clocks get extra setup uncertainty during placement and physical optimisation, so that the tools also work
#    on the paths that just pass. route_pre.tcl removes it: routing and sign-off use the real clocks.
#    Only setup: plain uncertainty would also tighten hold.
set_param general.maxThreads 4
foreach {c v} {clk_out1_ue_9a_clk_rf_0 0.30 clk_out3_ue_9a_clk_rf_0 0.20 mmcm_clkout0 0.10 clk_pl_1 0.15} {
  set k [get_clocks -quiet $c]; if {[llength $k] != 1} { puts "place_pre: clock $c not found"; continue }
  set_clock_uncertainty -setup $v $k; puts "place_pre: $c +$v ns"
}
# 2. The internal reset nets of the two SD-FEC decoders stay on normal routing. If the placer puts a clock buffer on them,
#    the detour to the buffer is longer than one period of the 245.76 MHz clock.
foreach d {dec0 dec1} {
  set n [get_nets -quiet "ue_9a_i/sd_fec_${d}/inst/STD_5G_G.STD_5G_I/SDFEC_5G_IP.CDC_I/CDC_SYNC_RST_I0/syncstages_ff\[1\]"]
  if {[llength $n] != 1} {
    set n {}
    foreach x [get_nets -quiet -hierarchical -filter "NAME =~ ue_9a_i/sd_fec_${d}/*CDC_SYNC_RST_I0/syncstages_ff*"] { if {[string match {*\[1\]} [get_property NAME $x]]} { lappend n $x } }
  }
  if {[llength $n] != 1} { puts "place_pre: reset net of sd_fec_$d not found"; continue }
  if {[catch {set_property CLOCK_BUFFER_TYPE NONE $n} e]} { puts "place_pre: sd_fec_$d: $e" }
}
