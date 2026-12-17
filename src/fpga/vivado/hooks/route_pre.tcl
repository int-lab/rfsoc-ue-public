# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Runs before route_design: removes the extra setup uncertainty of place_pre.tcl.
foreach c {clk_out1_ue_9a_clk_rf_0 clk_out3_ue_9a_clk_rf_0 mmcm_clkout0 clk_pl_1} {
  set k [get_clocks -quiet $c]; if {[llength $k] != 1} { puts "route_pre: clock $c not found"; continue }
  set_clock_uncertainty -setup 0 $k; puts "route_pre: $c real clock"
}
