# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Timing closure after impl_1, without any change of the design. The released bitstream needed it.
#   vivado -mode batch -source close_timing.tcl -tclargs <output directory>     (the one given to build.tcl)
# A  from the routed checkpoint: extra setup uncertainty on the tight clocks -> phys_opt_design, replication of the drivers
#    of the worst paths -> real clocks -> route_design -> phys_opt_design. Up to three rounds while it gains.
# B  only if A does not reach the target: placement again from the optimised checkpoint with more extra uncertainty.
# The best result with all clocks met becomes <output directory>/close/ue_fabric.bit. Target: 0.10 ns on the two radio
# clocks. The released bitstream came from the second round of A with 0.05 / 0.15 ns there and 0.017 ns as the worst slack of all clocks.
set out [file normalize [lindex $argv 0]]
set S $out/project/ue_9a.runs/impl_1; set O $out/close; file mkdir $O
set_param general.maxThreads 4
set X clk_out3_ue_9a_clk_rf_0      ;# 245.76 MHz, receive and decoder cores
set RF clk_out1_ue_9a_clk_rf_0     ;# 122.88 MHz, radio front end and uplink cores
set DDR mmcm_clkout0               ;# 300 MHz, DDR4 controller
set RING clk_pl_1                  ;# 150 MHz, shared-memory rings
proc wns {c} { set p [get_timing_paths -quiet -to [get_clocks $c] -setup -max_paths 1 -nworst 1]; expr {[llength $p] ? [get_property SLACK $p] : 99} }
proc allclk {} {
  set worst 99; set wh 99
  foreach c [get_clocks] {
    set s [get_timing_paths -quiet -to $c -setup -max_paths 1 -nworst 1]; set h [get_timing_paths -quiet -to $c -hold -max_paths 1 -nworst 1]
    if {[llength $s] && [get_property SLACK $s] ne "" && [get_property SLACK $s] < $worst} { set worst [get_property SLACK $s] }
    if {[llength $h] && [get_property SLACK $h] ne "" && [get_property SLACK $h] < $wh} { set wh [get_property SLACK $h] }
  }
  return [list $worst $wh]
}
proc meas {tag} {
  global X RF DDR
  lassign [allclk] w h
  set r [list [wns $X] [wns $RF] [wns $DDR] $w $h]
  puts [format "RESULT %-6s 245.76 MHz %s, 122.88 MHz %s, DDR4 %s, worst setup %s, worst hold %s" $tag {*}$r]
  return $r
}
proc extra {on v} { foreach {c x} $v { set k [get_clocks -quiet $c]; if {[llength $k] == 1} { set_clock_uncertainty -setup [expr {$on ? $x : 0}] $k } } }
proc repl {} {
  # two registers with a high fan-out that often limit the two radio clocks, then the drivers of the present worst paths
  foreach pin {ue_9a_i/ue_pdsch_dec_ctl/inst/hs_reg[3]/Q ue_9a_i/ue_prtx/inst/zpad_loc_1_reg_1036_reg[0]/Q} {
    set n [get_nets -quiet -of_objects [get_pins -quiet $pin]]
    if {[llength $n]} { catch {phys_opt_design -force_replication_on_nets $n} }
  }
  global X RF RING
  set nets {}
  foreach c [list $X $RF $RING] {
    if {[llength [get_clocks -quiet $c]] != 1} { continue }
    foreach p [get_timing_paths -quiet -to [get_clocks $c] -setup -max_paths 6 -nworst 1] {
      if {[get_property SLACK $p] > 0.10} { continue }
      set sp [get_property STARTPOINT_PIN $p]; set q [get_pins -quiet -of_objects [get_cells -quiet -of_objects $sp] -filter {DIRECTION == OUT}]
      foreach n [get_nets -quiet -of_objects $q] { if {[get_property FLAT_PIN_COUNT $n] > 2 && [get_property TYPE $n] ne "GLOBAL_CLOCK" && [lsearch -exact $nets $n] < 0} { lappend nets $n } }
    }
  }
  foreach n $nets { catch {phys_opt_design -force_replication_on_nets $n} }
}
set best ""; set best_m -99
proc keep {tag r} {
  global best best_m O
  lassign $r x rf d w h
  set m [expr {min($x, $rf)}]
  if {$w >= 0 && $h >= 0 && $m > $best_m} { set best_m $m; set best $tag; write_checkpoint -force $O/$tag.dcp }
}
proc done {r} { lassign $r x rf d w h; expr {$x >= 0.10 && $rf >= 0.10 && $w >= 0 && $h >= 0} }
# ---------------------------------------------------------------- A: from the routed checkpoint
open_checkpoint $S/ue_9a_wrapper_postroute_physopt.dcp
set r [meas A0]; keep A0 $r
set prev [expr {min([lindex $r 0], [lindex $r 1])}]
for {set i 1} {$i <= 3 && ![done $r]} {incr i} {
  extra 1 [list $RF 0.15 $X 0.15 $RING 0.10]
  phys_opt_design -directive AggressiveExplore
  repl
  extra 0 [list $RF 0 $X 0 $RING 0]
  route_design -directive AggressiveExplore
  phys_opt_design -directive AggressiveExplore
  set r [meas A$i]; keep A$i $r
  set m [expr {min([lindex $r 0], [lindex $r 1])}]
  if {$m <= $prev + 0.005} { break }
  set prev $m
}
set okA [done $r]
close_design
# ---------------------------------------------------------------- B: placement again (only if A missed the target)
if {!$okA && $best_m < 0.10} {
  open_checkpoint $S/ue_9a_wrapper_opt.dcp
  extra 1 [list $RF 0.40 $X 0.35 $DDR 0.10 $RING 0.15]
  place_design -directive ExtraTimingOpt
  phys_opt_design -directive AggressiveExplore
  extra 0 [list $RF 0 $X 0 $DDR 0 $RING 0]
  route_design -directive AggressiveExplore
  phys_opt_design -directive AggressiveExplore
  set r [meas B1]; keep B1 $r
  close_design
}
if {$best eq ""} { error "no result with all clocks met" }
puts "BEST $best"
open_checkpoint $O/$best.dcp
set r [meas FINAL]
report_timing_summary -max_paths 20 -file $O/timing.rpt
report_drc -file $O/drc.rpt
report_utilization -file $O/utilization.rpt
write_bitstream -force $O/ue_fabric.bit
file copy -force $out/ue_fabric.hwh $O/ue_fabric.hwh
