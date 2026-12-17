# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Creates the Vivado project of the UE's fabric, synthesises, implements, writes the bitstream.
#   vivado -mode batch -source build.tcl -tclargs <output directory> <HLS IP directory> [stage]
#     stage: all (default) | project | synth | impl
# Settings by environment: BOARD_FILES = directory with the board files of the RFSoC 4x2 (realdigital.org:rfsoc4x2),
# VIVADO_JOBS = parallel out-of-context synthesis runs (default 4; about 4 GB of memory each)
set here [file dirname [file normalize [info script]]]
set rtl  [file normalize $here/../rtl]
set out  [file normalize [lindex $argv 0]]
set ip   [file normalize [lindex $argv 1]]
set stage [expr {[llength $argv] > 2 ? [lindex $argv 2] : "all"}]
set jobs [expr {[info exists ::env(VIVADO_JOBS)] ? $::env(VIVADO_JOBS) : 4}]
set part xczu48dr-ffvg1517-2-e
set name ue_9a                  ;# block-design name: the cell paths in the constraints start with it
if {![string match 2025.2* [version -short]]} { puts "WARNING: made with Vivado 2025.2, this is [version -short]" }

if {$stage in {all project}} {
  if {[info exists ::env(BOARD_FILES)]} { set_param board.repoPaths $::env(BOARD_FILES) }
  create_project $name $out/project -part $part -force
  set_property board_part realdigital.org:rfsoc4x2:part0:1.0 [current_project]
  set_property ip_repo_paths [lsort [glob -type d $ip/*]] [current_project]
  update_ip_catalog -rebuild
  add_files -norecurse [lsort [glob $rtl/*.v]]
  update_compile_order -fileset sources_1
  source $here/block_design.tcl
  set bd [get_files $name.bd]
  # every IP is synthesised out of context, so a change of one core does not touch the others
  set_property synth_checkpoint_mode Hierarchical $bd
  generate_target all $bd
  add_files -norecurse [make_wrapper -files $bd -top]
  set_property top ${name}_wrapper [current_fileset]
  add_files -fileset constrs_1 -norecurse [lsort [glob $here/constraints/*.xdc]]
  set fp [get_files floorplan.xdc]
  set_property used_in {implementation} $fp
  set_property processing_order LATE $fp
  set i [get_runs impl_1]
  set_property STEPS.PLACE_DESIGN.TCL.PRE [file normalize $here/hooks/place_pre.tcl] $i
  set_property STEPS.ROUTE_DESIGN.TCL.PRE [file normalize $here/hooks/route_pre.tcl] $i
  set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED true $i
  set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE AggressiveExplore $i
  set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED true $i
} else { open_project $out/project/$name.xpr }

if {$stage in {all synth}} {
  launch_runs synth_1 -jobs $jobs; wait_on_run synth_1
  if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} { error "synthesis failed" }
}
if {$stage in {all impl}} {
  launch_runs impl_1 -to_step write_bitstream -jobs 1; wait_on_run impl_1
  if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { error "implementation failed" }
  open_run impl_1
  report_timing_summary -file $out/timing.rpt
  report_utilization -hierarchical -hierarchical_depth 2 -file $out/utilization.rpt
  file copy -force $out/project/$name.runs/impl_1/${name}_wrapper.bit $out/ue_fabric.bit
  file copy -force $out/project/$name.gen/sources_1/bd/$name/hw_handoff/$name.hwh $out/ue_fabric.hwh
  set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]; set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
  puts "TIMING worst setup slack $wns ns, worst hold slack $whs ns"
  if {$wns < 0 || $whs < 0} { puts "TIMING not met: run close_timing.tcl" }
}
