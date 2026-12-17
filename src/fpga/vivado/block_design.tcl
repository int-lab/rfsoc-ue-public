# The block design of the UE's fabric (design name ue_9a), written by Vivado 2025.2 (write_bd_tcl) from the project of the
# released bitstream. Sourced by build.tcl; it needs the HLS cores in the IP catalogue and the modules of ../rtl.

################################################################
# This is a generated script based on design: ue_9a
#
# Though there are limitations about the generated script,
# the main purpose of this utility is to make learning
# IP Integrator Tcl commands easier.
################################################################

namespace eval _tcl {
proc get_script_folder {} {
   set script_path [file normalize [info script]]
   set script_folder [file dirname $script_path]
   return $script_folder
}
}
variable script_folder
set script_folder [_tcl::get_script_folder]

################################################################
# Check if script is running in correct Vivado version.
################################################################
set scripts_vivado_version 2025.2
set current_vivado_version [version -short]

if { [string first $scripts_vivado_version $current_vivado_version] == -1 } {
   puts ""
   if { [string compare $scripts_vivado_version $current_vivado_version] > 0 } {
      catch {common::send_gid_msg -ssname BD::TCL -id 2042 -severity "ERROR" " This script was generated using Vivado <$scripts_vivado_version> and is being run in <$current_vivado_version> of Vivado. Sourcing the script failed since it was created with a future version of Vivado."}

   } else {
     catch {common::send_gid_msg -ssname BD::TCL -id 2041 -severity "ERROR" "This script was generated using Vivado <$scripts_vivado_version> and is being run in <$current_vivado_version> of Vivado. Please run the script in Vivado <$scripts_vivado_version> then open the design in Vivado <$current_vivado_version>. Upgrade the design by running \"Tools => Report => Report IP Status...\", then run write_bd_tcl to create an updated script."}

   }

   return 1
}

################################################################
# START
################################################################

# To test this script, run the following commands from Vivado Tcl console:
# source ue_9a_script.tcl


# The design that will be created by this Tcl script contains the following 
# module references:
# sysref_capture, cnt_gray_cdc, u9_slotx, u9_rstgen, u9_pktmux, u9_dmcmd, u9_urampk, u9_ringrd, u9_fstart, u9_urampk, u9_now, u9_af2, u9_or2, u9_or2, u9_const, u9_bram32, u9_mstart, u9_lostw, u9_pktmux, u9_inv, u9_ddr_stat, u9_ringclr, u9_cntx, u9j_tbfork, dcifork, fp_now_src, ulgrec_drop, ring_tcnt, slot_strobe

# Please add the sources of those modules before sourcing this Tcl script.

# If there is no project opened, this script will create a
# project, but make sure you do not have an existing project
# <./myproj/project_1.xpr> in the current working folder.

set list_projs [get_projects -quiet]
if { $list_projs eq "" } {
   create_project project_1 myproj -part xczu48dr-ffvg1517-2-e
   set_property BOARD_PART realdigital.org:rfsoc4x2:part0:1.0 [current_project]
}


# CHANGE DESIGN NAME HERE
variable design_name
set design_name ue_9a

# If you do not already have an existing IP Integrator design open,
# you can create a design using the following command:
#    create_bd_design $design_name

# Creating design if needed
set errMsg ""
set nRet 0

set cur_design [current_bd_design -quiet]
set list_cells [get_bd_cells -quiet]

if { ${design_name} eq "" } {
   # USE CASES:
   #    1) Design_name not set

   set errMsg "Please set the variable <design_name> to a non-empty value."
   set nRet 1

} elseif { ${cur_design} ne "" && ${list_cells} eq "" } {
   # USE CASES:
   #    2): Current design opened AND is empty AND names same.
   #    3): Current design opened AND is empty AND names diff; design_name NOT in project.
   #    4): Current design opened AND is empty AND names diff; design_name exists in project.

   if { $cur_design ne $design_name } {
      common::send_gid_msg -ssname BD::TCL -id 2001 -severity "INFO" "Changing value of <design_name> from <$design_name> to <$cur_design> since current design is empty."
      set design_name [get_property NAME $cur_design]
   }
   common::send_gid_msg -ssname BD::TCL -id 2002 -severity "INFO" "Constructing design in IPI design <$cur_design>..."

} elseif { ${cur_design} ne "" && $list_cells ne "" && $cur_design eq $design_name } {
   # USE CASES:
   #    5) Current design opened AND has components AND same names.

   set errMsg "Design <$design_name> already exists in your project, please set the variable <design_name> to another value."
   set nRet 1
} elseif { [get_files -quiet ${design_name}.bd] ne "" } {
   # USE CASES: 
   #    6) Current opened design, has components, but diff names, design_name exists in project.
   #    7) No opened design, design_name exists in project.

   set errMsg "Design <$design_name> already exists in your project, please set the variable <design_name> to another value."
   set nRet 2

} else {
   # USE CASES:
   #    8) No opened design, design_name not in project.
   #    9) Current opened design, has components, but diff names, design_name not in project.

   common::send_gid_msg -ssname BD::TCL -id 2003 -severity "INFO" "Currently there is no design <$design_name> in project, so creating one..."

   create_bd_design $design_name

   common::send_gid_msg -ssname BD::TCL -id 2004 -severity "INFO" "Making design <$design_name> as current_bd_design."
   current_bd_design $design_name

}

common::send_gid_msg -ssname BD::TCL -id 2005 -severity "INFO" "Currently the variable <design_name> is equal to \"$design_name\"."

if { $nRet != 0 } {
   catch {common::send_gid_msg -ssname BD::TCL -id 2006 -severity "ERROR" $errMsg}
   return $nRet
}

set bCheckIPsPassed 1
##################################################################
# CHECK IPs
##################################################################
set bCheckIPs 1
if { $bCheckIPs == 1 } {
   set list_check_ips "\ 
xilinx.com:ip:zynq_ultra_ps_e:3.5\
xilinx.com:ip:usp_rf_data_converter:2.6\
xilinx.com:ip:clk_wiz:6.0\
xilinx.com:ip:axi_gpio:2.0\
xilinx.com:ip:proc_sys_reset:5.0\
xilinx.com:ip:util_ds_buf:2.2\
unl.edu:ue:ue_time:1.0\
unl.edu:ue:ue_hb:1.0\
unl.edu:ue:ue_txs:1.1\
unl.edu:ue:ue_fft:1.0\
unl.edu:ue:ue_ifft:1.0\
unl.edu:ue:ue_rxpk:1.1\
unl.edu:ue:ue_rxp:1.3\
unl.edu:ue:ue_txmux:1.2\
unl.edu:ue:ue_refork:1.2\
unl.edu:ue:ue_prtx:1.2\
unl.edu:ue:ue_ulsrc:1.6\
unl.edu:oru:trx_ctrl:1.0\
xilinx.com:ip:xlconstant:1.1\
xilinx.com:ip:xfft:9.1\
xilinx.com:ip:axis_register_slice:1.1\
xilinx.com:ip:axis_data_fifo:2.0\
unl.edu:ue:ue_jobdmx:1.2\
unl.edu:ue:ue_recmux:1.4\
xilinx.com:ip:xlconcat:2.1\
xilinx.com:ip:axis_dwidth_converter:1.1\
xilinx.com:ip:axis_broadcaster:1.1\
xilinx.com:ip:axi_datamover:5.1\
unl.edu:ue:ue_rering:1.2\
unl.edu:ue:ue_pdsch_rd:1.1\
unl.edu:ue:ue_chest:1.1\
unl.edu:ue:du_idft4096:1.2\
unl.edu:ue:ue_pdsch_eq:1.1\
unl.edu:ue:ue_pdisp:1.1\
unl.edu:ue:ue_rarb:1.2\
unl.edu:ue:ue_cbtap:1.1\
unl.edu:ue:du_descr:1.0\
unl.edu:ue:ue_pdsch_dec_ctl:1.3\
unl.edu:ue:du_deint:1.0\
unl.edu:ue:du_harq_comb:1.0\
unl.edu:ue:du_ldpc_feed:1.0\
unl.edu:ue:ue_ldpc_out:1.3\
unl.edu:ue:ue_pdsch_ind:1.1\
unl.edu:ue:du_sbuf_rd:1.0\
unl.edu:ue:du_sbuf_wr:1.0\
unl.edu:ue:du_pl_wr:1.1\
xilinx.com:ip:sd_fec:1.1\
unl.edu:ue:ue_pdcch_ctl:1.3\
unl.edu:ue:ue_pdcch_est:1.0\
unl.edu:ue:ue_pdcch_cand:1.0\
unl.edu:ue:ue_polar_sc:1.0\
unl.edu:ue:ue_polar_ctl:1.1\
unl.edu:ue:ue_pdcch_cbrd:1.2\
unl.edu:ue:ue_meas:1.1\
unl.edu:ue:ue_ul_job:1.4\
unl.edu:ue:ue_ulsch_back:1.0\
unl.edu:ue:ul_fbuf:1.2\
unl.edu:ue:ue_pusch_map:1.2\
unl.edu:ue:ue_pucch:1.0\
unl.edu:ue:ue_srs:1.1\
unl.edu:ue:ue_prach:1.1\
unl.edu:ue:ue_ulcomp2p:1.3\
unl.edu:ue:ue_ultime2:1.5\
xilinx.com:ip:blk_mem_gen:8.4\
xilinx.com:ip:axi_bram_ctrl:4.1\
xilinx.com:ip:ddr4:2.2\
xilinx.com:ip:smartconnect:1.0\
xilinx.com:ip:axi_clock_converter:2.1\
unl.edu:ue:dlsch_front:1.1\
unl.edu:ue:ue_ulst_mux:1.1\
unl.edu:ue:ue_fack:0.6\
unl.edu:ue:ue_pucmux_d:1.0\
unl.edu:ue:ue_pucmux_r:1.0\
unl.edu:ue:ue_ulgrant:0.4\
unl.edu:ue:ue_ulstage:0.1\
xilinx.com:ip:axi_crossbar:2.1\
unl.edu:ue:ue_ringw:1.0\
unl.edu:ue:ue_ringr:1.0\
xilinx.com:ip:xlslice:1.0\
xilinx.com:ip:axi_register_slice:2.1\
"

   set list_ips_missing ""
   common::send_gid_msg -ssname BD::TCL -id 2011 -severity "INFO" "Checking if the following IPs exist in the project's IP catalog: $list_check_ips ."

   foreach ip_vlnv $list_check_ips {
      set ip_obj [get_ipdefs -all $ip_vlnv]
      if { $ip_obj eq "" } {
         lappend list_ips_missing $ip_vlnv
      }
   }

   if { $list_ips_missing ne "" } {
      catch {common::send_gid_msg -ssname BD::TCL -id 2012 -severity "ERROR" "The following IPs are not found in the IP Catalog:\n  $list_ips_missing\n\nResolution: Please add the repository containing the IP(s) to the project." }
      set bCheckIPsPassed 0
   }

}

##################################################################
# CHECK Modules
##################################################################
set bCheckModules 1
if { $bCheckModules == 1 } {
   set list_check_mods "\ 
sysref_capture\
cnt_gray_cdc\
u9_slotx\
u9_rstgen\
u9_pktmux\
u9_dmcmd\
u9_urampk\
u9_ringrd\
u9_fstart\
u9_urampk\
u9_now\
u9_af2\
u9_or2\
u9_or2\
u9_const\
u9_bram32\
u9_mstart\
u9_lostw\
u9_pktmux\
u9_inv\
u9_ddr_stat\
u9_ringclr\
u9_cntx\
u9j_tbfork\
dcifork\
fp_now_src\
ulgrec_drop\
ring_tcnt\
slot_strobe\
"

   set list_mods_missing ""
   common::send_gid_msg -ssname BD::TCL -id 2020 -severity "INFO" "Checking if the following modules exist in the project's sources: $list_check_mods ."

   foreach mod_vlnv $list_check_mods {
      if { [can_resolve_reference $mod_vlnv] == 0 } {
         lappend list_mods_missing $mod_vlnv
      }
   }

   if { $list_mods_missing ne "" } {
      catch {common::send_gid_msg -ssname BD::TCL -id 2021 -severity "ERROR" "The following module(s) are not found in the project: $list_mods_missing" }
      common::send_gid_msg -ssname BD::TCL -id 2022 -severity "INFO" "Please add source files for the missing module(s) above."
      set bCheckIPsPassed 0
   }
}

if { $bCheckIPsPassed != 1 } {
  common::send_gid_msg -ssname BD::TCL -id 2023 -severity "WARNING" "Will not continue with creation of design due to the error(s) above."
  return 3
}

##################################################################
# DESIGN PROCs
##################################################################



# Procedure to create entire design; Provide argument to make
# procedure reusable. If parentCell is "", will use root.
proc create_root_design { parentCell } {

  variable script_folder
  variable design_name

  if { $parentCell eq "" } {
     set parentCell [get_bd_cells /]
  }

  # Get object for parentCell
  set parentObj [get_bd_cells $parentCell]
  if { $parentObj == "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2090 -severity "ERROR" "Unable to find parent cell <$parentCell>!"}
     return
  }

  # Make sure parentObj is hier blk
  set parentType [get_property TYPE $parentObj]
  if { $parentType ne "hier" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2091 -severity "ERROR" "Parent <$parentObj> has TYPE = <$parentType>. Expected to be <hier>."}
     return
  }

  # Save current instance; Restore later
  set oldCurInst [current_bd_instance .]

  # Set parent object as current
  current_bd_instance $parentObj


  # Create interface ports
  set adc2_clk [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 adc2_clk ]
  set_property -dict [ list \
   CONFIG.FREQ_HZ {491520000} \
   ] $adc2_clk

  set dac2_clk [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 dac2_clk ]
  set_property -dict [ list \
   CONFIG.FREQ_HZ {491520000} \
   ] $dac2_clk

  set sysref_in [ create_bd_intf_port -mode Slave -vlnv xilinx.com:display_usp_rf_data_converter:diff_pins_rtl:1.0 sysref_in ]

  set vin0_01 [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin0_01 ]

  set vin1_01 [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin1_01 ]

  set vin2_01 [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin2_01 ]

  set vin2_23 [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin2_23 ]

  set vin3_01 [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin3_01 ]

  set vout00 [ create_bd_intf_port -mode Master -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vout00 ]

  set vout10 [ create_bd_intf_port -mode Master -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vout10 ]

  set vout20 [ create_bd_intf_port -mode Master -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vout20 ]

  set vout30 [ create_bd_intf_port -mode Master -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vout30 ]

  set pl_clk [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 pl_clk ]
  set_property -dict [ list \
   CONFIG.FREQ_HZ {122880000} \
   ] $pl_clk

  set pl_sysref [ create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 pl_sysref ]

  set c0_ddr4 [ create_bd_intf_port -mode Master -vlnv xilinx.com:interface:ddr4_rtl:1.0 c0_ddr4 ]


  # Create ports
  set pps_in [ create_bd_port -dir I pps_in ]
  set pmod0 [ create_bd_port -dir O -from 5 -to 0 pmod0 ]
  set c0_sys_clk_p [ create_bd_port -dir I -type clk -freq_hz 200000000 c0_sys_clk_p ]
  set c0_sys_clk_n [ create_bd_port -dir I -type clk -freq_hz 200000000 c0_sys_clk_n ]

  # Create instance: zynq_ultra_ps_e, and set properties
  set zynq_ultra_ps_e [ create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:3.5 zynq_ultra_ps_e ]
  set_property -dict [list \
    CONFIG.CAN0_BOARD_INTERFACE {custom} \
    CONFIG.CAN1_BOARD_INTERFACE {custom} \
    CONFIG.CSU_BOARD_INTERFACE {custom} \
    CONFIG.DP_BOARD_INTERFACE {custom} \
    CONFIG.GEM0_BOARD_INTERFACE {custom} \
    CONFIG.GEM1_BOARD_INTERFACE {custom} \
    CONFIG.GEM2_BOARD_INTERFACE {custom} \
    CONFIG.GEM3_BOARD_INTERFACE {custom} \
    CONFIG.GPIO_BOARD_INTERFACE {custom} \
    CONFIG.IIC0_BOARD_INTERFACE {custom} \
    CONFIG.IIC1_BOARD_INTERFACE {custom} \
    CONFIG.NAND_BOARD_INTERFACE {custom} \
    CONFIG.PCIE_BOARD_INTERFACE {custom} \
    CONFIG.PJTAG_BOARD_INTERFACE {custom} \
    CONFIG.PMU_BOARD_INTERFACE {custom} \
    CONFIG.PSU_BANK_0_IO_STANDARD {LVCMOS18} \
    CONFIG.PSU_BANK_1_IO_STANDARD {LVCMOS18} \
    CONFIG.PSU_BANK_2_IO_STANDARD {LVCMOS18} \
    CONFIG.PSU_BANK_3_IO_STANDARD {LVCMOS33} \
    CONFIG.PSU_DDR_RAM_HIGHADDR {0xFFFFFFFF} \
    CONFIG.PSU_DDR_RAM_HIGHADDR_OFFSET {0x800000000} \
    CONFIG.PSU_DDR_RAM_LOWADDR_OFFSET {0x80000000} \
    CONFIG.PSU_DYNAMIC_DDR_CONFIG_EN {0} \
    CONFIG.PSU_IMPORT_BOARD_PRESET {} \
    CONFIG.PSU_MIO_0_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_0_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_0_SLEW {fast} \
    CONFIG.PSU_MIO_10_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_10_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_10_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_10_SLEW {fast} \
    CONFIG.PSU_MIO_11_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_11_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_11_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_11_SLEW {fast} \
    CONFIG.PSU_MIO_12_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_12_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_12_SLEW {fast} \
    CONFIG.PSU_MIO_13_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_13_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_13_POLARITY {Default} \
    CONFIG.PSU_MIO_13_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_13_SLEW {fast} \
    CONFIG.PSU_MIO_14_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_14_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_14_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_14_SLEW {fast} \
    CONFIG.PSU_MIO_15_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_15_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_15_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_15_SLEW {fast} \
    CONFIG.PSU_MIO_16_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_16_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_16_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_16_SLEW {fast} \
    CONFIG.PSU_MIO_17_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_17_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_17_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_17_SLEW {fast} \
    CONFIG.PSU_MIO_18_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_18_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_19_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_19_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_19_SLEW {fast} \
    CONFIG.PSU_MIO_1_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_1_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_1_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_1_SLEW {fast} \
    CONFIG.PSU_MIO_20_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_20_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_20_POLARITY {Default} \
    CONFIG.PSU_MIO_20_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_20_SLEW {fast} \
    CONFIG.PSU_MIO_21_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_21_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_21_POLARITY {Default} \
    CONFIG.PSU_MIO_21_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_21_SLEW {fast} \
    CONFIG.PSU_MIO_22_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_22_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_22_POLARITY {Default} \
    CONFIG.PSU_MIO_22_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_22_SLEW {fast} \
    CONFIG.PSU_MIO_23_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_23_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_23_POLARITY {Default} \
    CONFIG.PSU_MIO_23_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_23_SLEW {fast} \
    CONFIG.PSU_MIO_24_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_24_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_24_POLARITY {Default} \
    CONFIG.PSU_MIO_24_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_24_SLEW {fast} \
    CONFIG.PSU_MIO_25_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_25_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_25_POLARITY {Default} \
    CONFIG.PSU_MIO_25_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_25_SLEW {fast} \
    CONFIG.PSU_MIO_26_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_26_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_26_POLARITY {Default} \
    CONFIG.PSU_MIO_26_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_26_SLEW {fast} \
    CONFIG.PSU_MIO_27_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_27_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_27_SLEW {fast} \
    CONFIG.PSU_MIO_28_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_28_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_29_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_29_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_29_SLEW {fast} \
    CONFIG.PSU_MIO_2_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_2_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_2_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_2_SLEW {fast} \
    CONFIG.PSU_MIO_30_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_30_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_31_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_31_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_31_POLARITY {Default} \
    CONFIG.PSU_MIO_31_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_31_SLEW {fast} \
    CONFIG.PSU_MIO_32_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_32_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_32_SLEW {fast} \
    CONFIG.PSU_MIO_33_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_33_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_33_SLEW {fast} \
    CONFIG.PSU_MIO_34_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_34_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_34_SLEW {fast} \
    CONFIG.PSU_MIO_35_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_35_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_35_SLEW {fast} \
    CONFIG.PSU_MIO_36_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_36_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_36_SLEW {fast} \
    CONFIG.PSU_MIO_37_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_37_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_37_SLEW {fast} \
    CONFIG.PSU_MIO_38_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_38_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_38_POLARITY {Default} \
    CONFIG.PSU_MIO_38_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_38_SLEW {fast} \
    CONFIG.PSU_MIO_39_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_39_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_39_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_39_SLEW {fast} \
    CONFIG.PSU_MIO_3_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_3_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_3_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_3_SLEW {fast} \
    CONFIG.PSU_MIO_40_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_40_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_40_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_40_SLEW {fast} \
    CONFIG.PSU_MIO_41_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_41_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_41_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_41_SLEW {fast} \
    CONFIG.PSU_MIO_42_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_42_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_42_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_42_SLEW {fast} \
    CONFIG.PSU_MIO_43_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_43_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_43_POLARITY {Default} \
    CONFIG.PSU_MIO_43_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_43_SLEW {fast} \
    CONFIG.PSU_MIO_44_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_44_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_44_POLARITY {Default} \
    CONFIG.PSU_MIO_44_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_44_SLEW {fast} \
    CONFIG.PSU_MIO_45_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_45_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_46_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_46_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_46_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_46_SLEW {fast} \
    CONFIG.PSU_MIO_47_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_47_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_47_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_47_SLEW {fast} \
    CONFIG.PSU_MIO_48_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_48_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_48_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_48_SLEW {fast} \
    CONFIG.PSU_MIO_49_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_49_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_49_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_49_SLEW {fast} \
    CONFIG.PSU_MIO_4_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_4_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_4_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_4_SLEW {fast} \
    CONFIG.PSU_MIO_50_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_50_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_50_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_50_SLEW {fast} \
    CONFIG.PSU_MIO_51_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_51_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_51_SLEW {fast} \
    CONFIG.PSU_MIO_52_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_52_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_53_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_53_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_54_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_54_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_54_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_54_SLEW {fast} \
    CONFIG.PSU_MIO_55_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_55_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_56_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_56_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_56_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_56_SLEW {fast} \
    CONFIG.PSU_MIO_57_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_57_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_57_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_57_SLEW {fast} \
    CONFIG.PSU_MIO_58_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_58_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_58_SLEW {fast} \
    CONFIG.PSU_MIO_59_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_59_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_59_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_59_SLEW {fast} \
    CONFIG.PSU_MIO_5_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_5_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_5_SLEW {fast} \
    CONFIG.PSU_MIO_60_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_60_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_60_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_60_SLEW {fast} \
    CONFIG.PSU_MIO_61_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_61_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_61_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_61_SLEW {fast} \
    CONFIG.PSU_MIO_62_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_62_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_62_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_62_SLEW {fast} \
    CONFIG.PSU_MIO_63_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_63_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_63_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_63_SLEW {fast} \
    CONFIG.PSU_MIO_64_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_64_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_64_SLEW {fast} \
    CONFIG.PSU_MIO_65_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_65_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_65_SLEW {fast} \
    CONFIG.PSU_MIO_66_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_66_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_66_SLEW {fast} \
    CONFIG.PSU_MIO_67_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_67_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_67_SLEW {fast} \
    CONFIG.PSU_MIO_68_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_68_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_68_SLEW {fast} \
    CONFIG.PSU_MIO_69_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_69_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_69_SLEW {fast} \
    CONFIG.PSU_MIO_6_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_6_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_6_SLEW {fast} \
    CONFIG.PSU_MIO_70_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_70_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_71_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_71_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_72_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_72_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_73_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_73_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_74_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_74_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_75_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_75_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_76_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_76_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_76_SLEW {fast} \
    CONFIG.PSU_MIO_77_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_77_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_77_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_77_SLEW {fast} \
    CONFIG.PSU_MIO_7_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_7_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_7_SLEW {fast} \
    CONFIG.PSU_MIO_8_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_8_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_8_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_8_SLEW {fast} \
    CONFIG.PSU_MIO_9_DRIVE_STRENGTH {12} \
    CONFIG.PSU_MIO_9_INPUT_TYPE {cmos} \
    CONFIG.PSU_MIO_9_PULLUPDOWN {pullup} \
    CONFIG.PSU_MIO_9_SLEW {fast} \
    CONFIG.PSU_MIO_TREE_PERIPHERALS {Quad SPI Flash#Quad SPI Flash#Quad SPI Flash#Quad SPI Flash#Quad SPI Flash#Quad SPI Flash#Feedback Clk#Quad SPI Flash#Quad SPI Flash#Quad SPI Flash#Quad SPI Flash#Quad\
SPI Flash#Quad SPI Flash#GPIO0 MIO#I2C 0#I2C 0#I2C 1#I2C 1#UART 0#UART 0#GPIO0 MIO#GPIO0 MIO#GPIO0 MIO#GPIO0 MIO#GPIO0 MIO#GPIO0 MIO#GPIO1 MIO#DPAUX#DPAUX#DPAUX#DPAUX#GPIO1 MIO#PMU GPO 0#PMU GPO 1#PMU\
GPO 2#PMU GPO 3#PMU GPO 4#PMU GPO 5#GPIO1 MIO#SD 1#SD 1#SD 1#SD 1#GPIO1 MIO#GPIO1 MIO#SD 1#SD 1#SD 1#SD 1#SD 1#SD 1#SD 1#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#USB 0#Gem 3#Gem\
3#Gem 3#Gem 3#Gem 3#Gem 3#Gem 3#Gem 3#Gem 3#Gem 3#Gem 3#Gem 3#MDIO 3#MDIO 3} \
    CONFIG.PSU_MIO_TREE_SIGNALS {sclk_out#miso_mo1#mo2#mo3#mosi_mi0#n_ss_out#clk_for_lpbk#n_ss_out_upper#mo_upper[0]#mo_upper[1]#mo_upper[2]#mo_upper[3]#sclk_out_upper#gpio0[13]#scl_out#sda_out#scl_out#sda_out#rxd#txd#gpio0[20]#gpio0[21]#gpio0[22]#gpio0[23]#gpio0[24]#gpio0[25]#gpio1[26]#dp_aux_data_out#dp_hot_plug_detect#dp_aux_data_oe#dp_aux_data_in#gpio1[31]#gpo[0]#gpo[1]#gpo[2]#gpo[3]#gpo[4]#gpo[5]#gpio1[38]#sdio1_data_out[4]#sdio1_data_out[5]#sdio1_data_out[6]#sdio1_data_out[7]#gpio1[43]#gpio1[44]#sdio1_cd_n#sdio1_data_out[0]#sdio1_data_out[1]#sdio1_data_out[2]#sdio1_data_out[3]#sdio1_cmd_out#sdio1_clk_out#ulpi_clk_in#ulpi_dir#ulpi_tx_data[2]#ulpi_nxt#ulpi_tx_data[0]#ulpi_tx_data[1]#ulpi_stp#ulpi_tx_data[3]#ulpi_tx_data[4]#ulpi_tx_data[5]#ulpi_tx_data[6]#ulpi_tx_data[7]#rgmii_tx_clk#rgmii_txd[0]#rgmii_txd[1]#rgmii_txd[2]#rgmii_txd[3]#rgmii_tx_ctl#rgmii_rx_clk#rgmii_rxd[0]#rgmii_rxd[1]#rgmii_rxd[2]#rgmii_rxd[3]#rgmii_rx_ctl#gem3_mdc#gem3_mdio_out}\
\
    CONFIG.PSU_PERIPHERAL_BOARD_PRESET {} \
    CONFIG.PSU_SD0_INTERNAL_BUS_WIDTH {8} \
    CONFIG.PSU_SD1_INTERNAL_BUS_WIDTH {8} \
    CONFIG.PSU_SMC_CYCLE_T0 {NA} \
    CONFIG.PSU_SMC_CYCLE_T1 {NA} \
    CONFIG.PSU_SMC_CYCLE_T2 {NA} \
    CONFIG.PSU_SMC_CYCLE_T3 {NA} \
    CONFIG.PSU_SMC_CYCLE_T4 {NA} \
    CONFIG.PSU_SMC_CYCLE_T5 {NA} \
    CONFIG.PSU_SMC_CYCLE_T6 {NA} \
    CONFIG.PSU_USB3__DUAL_CLOCK_ENABLE {1} \
    CONFIG.PSU_VALUE_SILVERSION {3} \
    CONFIG.PSU__ACPU0__POWER__ON {1} \
    CONFIG.PSU__ACPU1__POWER__ON {1} \
    CONFIG.PSU__ACPU2__POWER__ON {1} \
    CONFIG.PSU__ACPU3__POWER__ON {1} \
    CONFIG.PSU__ACTUAL__IP {1} \
    CONFIG.PSU__ACT_DDR_FREQ_MHZ {1066.656006} \
    CONFIG.PSU__AUX_REF_CLK__FREQMHZ {33.333} \
    CONFIG.PSU__CAN0_LOOP_CAN1__ENABLE {0} \
    CONFIG.PSU__CAN0__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__CAN1__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__CRF_APB__ACPU_CTRL__ACT_FREQMHZ {1199.988037} \
    CONFIG.PSU__CRF_APB__ACPU_CTRL__FREQMHZ {1200} \
    CONFIG.PSU__CRF_APB__ACPU_CTRL__SRCSEL {APLL} \
    CONFIG.PSU__CRF_APB__ACPU__FRAC_ENABLED {0} \
    CONFIG.PSU__CRF_APB__AFI0_REF_CTRL__ACT_FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI0_REF_CTRL__DIVISOR0 {2} \
    CONFIG.PSU__CRF_APB__AFI0_REF_CTRL__FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI0_REF_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__AFI0_REF__ENABLE {0} \
    CONFIG.PSU__CRF_APB__AFI1_REF_CTRL__ACT_FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI1_REF_CTRL__DIVISOR0 {2} \
    CONFIG.PSU__CRF_APB__AFI1_REF_CTRL__FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI1_REF_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__AFI1_REF__ENABLE {0} \
    CONFIG.PSU__CRF_APB__AFI2_REF_CTRL__ACT_FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI2_REF_CTRL__DIVISOR0 {2} \
    CONFIG.PSU__CRF_APB__AFI2_REF_CTRL__FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI2_REF_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__AFI2_REF__ENABLE {0} \
    CONFIG.PSU__CRF_APB__AFI3_REF_CTRL__ACT_FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI3_REF_CTRL__DIVISOR0 {2} \
    CONFIG.PSU__CRF_APB__AFI3_REF_CTRL__FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI3_REF_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__AFI3_REF__ENABLE {0} \
    CONFIG.PSU__CRF_APB__AFI4_REF_CTRL__ACT_FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI4_REF_CTRL__DIVISOR0 {2} \
    CONFIG.PSU__CRF_APB__AFI4_REF_CTRL__FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI4_REF_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__AFI4_REF__ENABLE {0} \
    CONFIG.PSU__CRF_APB__AFI5_REF_CTRL__ACT_FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI5_REF_CTRL__DIVISOR0 {2} \
    CONFIG.PSU__CRF_APB__AFI5_REF_CTRL__FREQMHZ {667} \
    CONFIG.PSU__CRF_APB__AFI5_REF_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__AFI5_REF__ENABLE {0} \
    CONFIG.PSU__CRF_APB__APLL_CTRL__FRACFREQ {27.138} \
    CONFIG.PSU__CRF_APB__APLL_CTRL__SRCSEL {PSS_REF_CLK} \
    CONFIG.PSU__CRF_APB__APM_CTRL__ACT_FREQMHZ {1} \
    CONFIG.PSU__CRF_APB__APM_CTRL__DIVISOR0 {1} \
    CONFIG.PSU__CRF_APB__APM_CTRL__FREQMHZ {1} \
    CONFIG.PSU__CRF_APB__DBG_FPD_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRF_APB__DBG_FPD_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRF_APB__DBG_FPD_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRF_APB__DBG_TRACE_CTRL__ACT_FREQMHZ {250} \
    CONFIG.PSU__CRF_APB__DBG_TRACE_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRF_APB__DBG_TRACE_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRF_APB__DBG_TSTMP_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRF_APB__DBG_TSTMP_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRF_APB__DBG_TSTMP_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRF_APB__DDR_CTRL__ACT_FREQMHZ {533.328003} \
    CONFIG.PSU__CRF_APB__DDR_CTRL__FREQMHZ {1067} \
    CONFIG.PSU__CRF_APB__DDR_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__DPDMA_REF_CTRL__ACT_FREQMHZ {599.994019} \
    CONFIG.PSU__CRF_APB__DPDMA_REF_CTRL__FREQMHZ {600} \
    CONFIG.PSU__CRF_APB__DPDMA_REF_CTRL__SRCSEL {APLL} \
    CONFIG.PSU__CRF_APB__DPLL_CTRL__FRACFREQ {27.138} \
    CONFIG.PSU__CRF_APB__DPLL_CTRL__SRCSEL {PSS_REF_CLK} \
    CONFIG.PSU__CRF_APB__DP_AUDIO_REF_CTRL__ACT_FREQMHZ {24.999750} \
    CONFIG.PSU__CRF_APB__DP_AUDIO_REF_CTRL__FREQMHZ {25} \
    CONFIG.PSU__CRF_APB__DP_AUDIO_REF_CTRL__SRCSEL {RPLL} \
    CONFIG.PSU__CRF_APB__DP_AUDIO__FRAC_ENABLED {0} \
    CONFIG.PSU__CRF_APB__DP_STC_REF_CTRL__ACT_FREQMHZ {26.785446} \
    CONFIG.PSU__CRF_APB__DP_STC_REF_CTRL__FREQMHZ {27} \
    CONFIG.PSU__CRF_APB__DP_STC_REF_CTRL__SRCSEL {RPLL} \
    CONFIG.PSU__CRF_APB__DP_VIDEO_REF_CTRL__ACT_FREQMHZ {299.997009} \
    CONFIG.PSU__CRF_APB__DP_VIDEO_REF_CTRL__FREQMHZ {300} \
    CONFIG.PSU__CRF_APB__DP_VIDEO_REF_CTRL__SRCSEL {VPLL} \
    CONFIG.PSU__CRF_APB__DP_VIDEO__FRAC_ENABLED {0} \
    CONFIG.PSU__CRF_APB__GDMA_REF_CTRL__ACT_FREQMHZ {599.994019} \
    CONFIG.PSU__CRF_APB__GDMA_REF_CTRL__FREQMHZ {600} \
    CONFIG.PSU__CRF_APB__GDMA_REF_CTRL__SRCSEL {APLL} \
    CONFIG.PSU__CRF_APB__GPU_REF_CTRL__ACT_FREQMHZ {0} \
    CONFIG.PSU__CRF_APB__GPU_REF_CTRL__FREQMHZ {500} \
    CONFIG.PSU__CRF_APB__GPU_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRF_APB__GTGREF0_REF_CTRL__ACT_FREQMHZ {-1} \
    CONFIG.PSU__CRF_APB__GTGREF0_REF_CTRL__DIVISOR0 {-1} \
    CONFIG.PSU__CRF_APB__GTGREF0_REF_CTRL__FREQMHZ {-1} \
    CONFIG.PSU__CRF_APB__GTGREF0_REF_CTRL__SRCSEL {NA} \
    CONFIG.PSU__CRF_APB__GTGREF0__ENABLE {NA} \
    CONFIG.PSU__CRF_APB__PCIE_REF_CTRL__ACT_FREQMHZ {250} \
    CONFIG.PSU__CRF_APB__SATA_REF_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRF_APB__SATA_REF_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRF_APB__SATA_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRF_APB__TOPSW_LSBUS_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRF_APB__TOPSW_LSBUS_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRF_APB__TOPSW_LSBUS_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRF_APB__TOPSW_MAIN_CTRL__ACT_FREQMHZ {533.328003} \
    CONFIG.PSU__CRF_APB__TOPSW_MAIN_CTRL__FREQMHZ {533.33} \
    CONFIG.PSU__CRF_APB__TOPSW_MAIN_CTRL__SRCSEL {DPLL} \
    CONFIG.PSU__CRF_APB__VPLL_CTRL__FRACFREQ {27.138} \
    CONFIG.PSU__CRF_APB__VPLL_CTRL__SRCSEL {PSS_REF_CLK} \
    CONFIG.PSU__CRL_APB__ADMA_REF_CTRL__ACT_FREQMHZ {499.994995} \
    CONFIG.PSU__CRL_APB__ADMA_REF_CTRL__FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__ADMA_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__AFI6_REF_CTRL__ACT_FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__AFI6_REF_CTRL__FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__AFI6_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__AFI6__ENABLE {0} \
    CONFIG.PSU__CRL_APB__AMS_REF_CTRL__ACT_FREQMHZ {49.999500} \
    CONFIG.PSU__CRL_APB__AMS_REF_CTRL__FREQMHZ {50} \
    CONFIG.PSU__CRL_APB__AMS_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__CAN0_REF_CTRL__ACT_FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__CAN0_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__CAN0_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__CAN1_REF_CTRL__ACT_FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__CAN1_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__CAN1_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__CPU_R5_CTRL__ACT_FREQMHZ {499.994995} \
    CONFIG.PSU__CRL_APB__CPU_R5_CTRL__FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__CPU_R5_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__CSU_PLL_CTRL__ACT_FREQMHZ {180} \
    CONFIG.PSU__CRL_APB__CSU_PLL_CTRL__DIVISOR0 {3} \
    CONFIG.PSU__CRL_APB__CSU_PLL_CTRL__SRCSEL {SysOsc} \
    CONFIG.PSU__CRL_APB__DBG_LPD_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRL_APB__DBG_LPD_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRL_APB__DBG_LPD_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__DEBUG_R5_ATCLK_CTRL__ACT_FREQMHZ {1000} \
    CONFIG.PSU__CRL_APB__DEBUG_R5_ATCLK_CTRL__DIVISOR0 {6} \
    CONFIG.PSU__CRL_APB__DEBUG_R5_ATCLK_CTRL__FREQMHZ {1000} \
    CONFIG.PSU__CRL_APB__DEBUG_R5_ATCLK_CTRL__SRCSEL {RPLL} \
    CONFIG.PSU__CRL_APB__DLL_REF_CTRL__ACT_FREQMHZ {1499.984985} \
    CONFIG.PSU__CRL_APB__DLL_REF_CTRL__FREQMHZ {1500} \
    CONFIG.PSU__CRL_APB__DLL_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__GEM0_REF_CTRL__ACT_FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM0_REF_CTRL__FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM0_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__GEM1_REF_CTRL__ACT_FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM1_REF_CTRL__FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM1_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__GEM2_REF_CTRL__ACT_FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM2_REF_CTRL__FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM2_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__GEM3_REF_CTRL__ACT_FREQMHZ {124.998749} \
    CONFIG.PSU__CRL_APB__GEM3_REF_CTRL__FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__GEM3_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__GEM_TSU_REF_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRL_APB__GEM_TSU_REF_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRL_APB__GEM_TSU_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__I2C0_REF_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__I2C0_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__I2C0_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__I2C1_REF_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__I2C1_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__I2C1_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__IOPLL_CTRL__FRACFREQ {27.138} \
    CONFIG.PSU__CRL_APB__IOPLL_CTRL__SRCSEL {PSS_REF_CLK} \
    CONFIG.PSU__CRL_APB__IOU_SWITCH_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRL_APB__IOU_SWITCH_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRL_APB__IOU_SWITCH_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__LPD_LSBUS_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__LPD_LSBUS_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__LPD_LSBUS_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__LPD_SWITCH_CTRL__ACT_FREQMHZ {499.994995} \
    CONFIG.PSU__CRL_APB__LPD_SWITCH_CTRL__FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__LPD_SWITCH_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__NAND_REF_CTRL__ACT_FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__NAND_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__NAND_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__OCM_MAIN_CTRL__ACT_FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__OCM_MAIN_CTRL__DIVISOR0 {3} \
    CONFIG.PSU__CRL_APB__OCM_MAIN_CTRL__FREQMHZ {500} \
    CONFIG.PSU__CRL_APB__OCM_MAIN_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__PCAP_CTRL__ACT_FREQMHZ {187.498123} \
    CONFIG.PSU__CRL_APB__PCAP_CTRL__FREQMHZ {200} \
    CONFIG.PSU__CRL_APB__PCAP_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__PL1_REF_CTRL__ACT_FREQMHZ {149.998505} \
    CONFIG.PSU__CRL_APB__PL1_REF_CTRL__FREQMHZ {150} \
    CONFIG.PSU__CRL_APB__PL1_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__PL2_REF_CTRL__ACT_FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__PL3_REF_CTRL__ACT_FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__QSPI_REF_CTRL__ACT_FREQMHZ {124.998749} \
    CONFIG.PSU__CRL_APB__QSPI_REF_CTRL__FREQMHZ {125} \
    CONFIG.PSU__CRL_APB__QSPI_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__RPLL_CTRL__FRACFREQ {27.138} \
    CONFIG.PSU__CRL_APB__RPLL_CTRL__SRCSEL {PSS_REF_CLK} \
    CONFIG.PSU__CRL_APB__SDIO0_REF_CTRL__ACT_FREQMHZ {200} \
    CONFIG.PSU__CRL_APB__SDIO0_REF_CTRL__FREQMHZ {200} \
    CONFIG.PSU__CRL_APB__SDIO0_REF_CTRL__SRCSEL {RPLL} \
    CONFIG.PSU__CRL_APB__SDIO1_REF_CTRL__ACT_FREQMHZ {187.498123} \
    CONFIG.PSU__CRL_APB__SDIO1_REF_CTRL__FREQMHZ {200} \
    CONFIG.PSU__CRL_APB__SDIO1_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__SPI0_REF_CTRL__ACT_FREQMHZ {214} \
    CONFIG.PSU__CRL_APB__SPI0_REF_CTRL__FREQMHZ {200} \
    CONFIG.PSU__CRL_APB__SPI0_REF_CTRL__SRCSEL {RPLL} \
    CONFIG.PSU__CRL_APB__SPI1_REF_CTRL__ACT_FREQMHZ {214} \
    CONFIG.PSU__CRL_APB__SPI1_REF_CTRL__FREQMHZ {200} \
    CONFIG.PSU__CRL_APB__SPI1_REF_CTRL__SRCSEL {RPLL} \
    CONFIG.PSU__CRL_APB__TIMESTAMP_REF_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__TIMESTAMP_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__TIMESTAMP_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__UART0_REF_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__UART0_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__UART0_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__UART1_REF_CTRL__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__CRL_APB__UART1_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__CRL_APB__UART1_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__USB0_BUS_REF_CTRL__ACT_FREQMHZ {249.997498} \
    CONFIG.PSU__CRL_APB__USB0_BUS_REF_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRL_APB__USB0_BUS_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__USB1_BUS_REF_CTRL__ACT_FREQMHZ {250} \
    CONFIG.PSU__CRL_APB__USB1_BUS_REF_CTRL__FREQMHZ {250} \
    CONFIG.PSU__CRL_APB__USB1_BUS_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__USB3_DUAL_REF_CTRL__ACT_FREQMHZ {19.999800} \
    CONFIG.PSU__CRL_APB__USB3_DUAL_REF_CTRL__FREQMHZ {20} \
    CONFIG.PSU__CRL_APB__USB3_DUAL_REF_CTRL__SRCSEL {IOPLL} \
    CONFIG.PSU__CRL_APB__USB3__ENABLE {1} \
    CONFIG.PSU__CSUPMU__PERIPHERAL__VALID {1} \
    CONFIG.PSU__CSU__CSU_TAMPER_0__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_10__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_11__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_12__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_1__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_2__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_3__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_4__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_5__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_6__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_7__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_8__ENABLE {0} \
    CONFIG.PSU__CSU__CSU_TAMPER_9__ENABLE {0} \
    CONFIG.PSU__CSU__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__DDRC__AL {0} \
    CONFIG.PSU__DDRC__BG_ADDR_COUNT {1} \
    CONFIG.PSU__DDRC__BRC_MAPPING {ROW_BANK_COL} \
    CONFIG.PSU__DDRC__BUS_WIDTH {64 Bit} \
    CONFIG.PSU__DDRC__CL {15} \
    CONFIG.PSU__DDRC__CLOCK_STOP_EN {0} \
    CONFIG.PSU__DDRC__COMPONENTS {UDIMM} \
    CONFIG.PSU__DDRC__CWL {14} \
    CONFIG.PSU__DDRC__DDR4_ADDR_MAPPING {0} \
    CONFIG.PSU__DDRC__DDR4_CAL_MODE_ENABLE {0} \
    CONFIG.PSU__DDRC__DDR4_CRC_CONTROL {0} \
    CONFIG.PSU__DDRC__DDR4_MAXPWR_SAVING_EN {0} \
    CONFIG.PSU__DDRC__DDR4_T_REF_MODE {0} \
    CONFIG.PSU__DDRC__DDR4_T_REF_RANGE {Normal (0-85)} \
    CONFIG.PSU__DDRC__DEVICE_CAPACITY {8192 MBits} \
    CONFIG.PSU__DDRC__DM_DBI {DM_NO_DBI} \
    CONFIG.PSU__DDRC__DRAM_WIDTH {16 Bits} \
    CONFIG.PSU__DDRC__ECC {Disabled} \
    CONFIG.PSU__DDRC__ECC_SCRUB {0} \
    CONFIG.PSU__DDRC__ENABLE {1} \
    CONFIG.PSU__DDRC__ENABLE_2T_TIMING {0} \
    CONFIG.PSU__DDRC__ENABLE_DP_SWITCH {0} \
    CONFIG.PSU__DDRC__EN_2ND_CLK {0} \
    CONFIG.PSU__DDRC__FGRM {1X} \
    CONFIG.PSU__DDRC__FREQ_MHZ {1} \
    CONFIG.PSU__DDRC__LPDDR3_DUALRANK_SDP {0} \
    CONFIG.PSU__DDRC__LP_ASR {manual normal} \
    CONFIG.PSU__DDRC__MEMORY_TYPE {DDR 4} \
    CONFIG.PSU__DDRC__PARITY_ENABLE {0} \
    CONFIG.PSU__DDRC__PER_BANK_REFRESH {0} \
    CONFIG.PSU__DDRC__PHY_DBI_MODE {0} \
    CONFIG.PSU__DDRC__PLL_BYPASS {0} \
    CONFIG.PSU__DDRC__PWR_DOWN_EN {0} \
    CONFIG.PSU__DDRC__RANK_ADDR_COUNT {0} \
    CONFIG.PSU__DDRC__RD_DQS_CENTER {0} \
    CONFIG.PSU__DDRC__ROW_ADDR_COUNT {16} \
    CONFIG.PSU__DDRC__SELF_REF_ABORT {0} \
    CONFIG.PSU__DDRC__SPEED_BIN {DDR4_2133P} \
    CONFIG.PSU__DDRC__STATIC_RD_MODE {0} \
    CONFIG.PSU__DDRC__TRAIN_DATA_EYE {1} \
    CONFIG.PSU__DDRC__TRAIN_READ_GATE {1} \
    CONFIG.PSU__DDRC__TRAIN_WRITE_LEVEL {1} \
    CONFIG.PSU__DDRC__T_FAW {30.0} \
    CONFIG.PSU__DDRC__T_RAS_MIN {33} \
    CONFIG.PSU__DDRC__T_RC {47.06} \
    CONFIG.PSU__DDRC__T_RCD {15} \
    CONFIG.PSU__DDRC__T_RP {15} \
    CONFIG.PSU__DDRC__VIDEO_BUFFER_SIZE {0} \
    CONFIG.PSU__DDRC__VREF {1} \
    CONFIG.PSU__DDR_HIGH_ADDRESS_GUI_ENABLE {1} \
    CONFIG.PSU__DDR_QOS_ENABLE {0} \
    CONFIG.PSU__DDR_QOS_HP0_RDQOS {} \
    CONFIG.PSU__DDR_QOS_HP0_WRQOS {} \
    CONFIG.PSU__DDR_QOS_HP1_RDQOS {} \
    CONFIG.PSU__DDR_QOS_HP1_WRQOS {} \
    CONFIG.PSU__DDR_QOS_HP2_RDQOS {} \
    CONFIG.PSU__DDR_QOS_HP2_WRQOS {} \
    CONFIG.PSU__DDR_QOS_HP3_RDQOS {} \
    CONFIG.PSU__DDR_QOS_HP3_WRQOS {} \
    CONFIG.PSU__DDR_SW_REFRESH_ENABLED {1} \
    CONFIG.PSU__DDR__INTERFACE__FREQMHZ {533.500} \
    CONFIG.PSU__DEVICE_TYPE {RFSOC} \
    CONFIG.PSU__DISPLAYPORT__LANE0__ENABLE {1} \
    CONFIG.PSU__DISPLAYPORT__LANE0__IO {GT Lane1} \
    CONFIG.PSU__DISPLAYPORT__LANE1__ENABLE {1} \
    CONFIG.PSU__DISPLAYPORT__LANE1__IO {GT Lane0} \
    CONFIG.PSU__DISPLAYPORT__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__DLL__ISUSED {1} \
    CONFIG.PSU__DPAUX__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__DPAUX__PERIPHERAL__IO {MIO 27 .. 30} \
    CONFIG.PSU__DP__LANE_SEL {Dual Lower} \
    CONFIG.PSU__DP__REF_CLK_FREQ {27} \
    CONFIG.PSU__DP__REF_CLK_SEL {Ref Clk1} \
    CONFIG.PSU__ENABLE__DDR__REFRESH__SIGNALS {0} \
    CONFIG.PSU__ENET0__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__ENET1__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__ENET2__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__ENET3__FIFO__ENABLE {0} \
    CONFIG.PSU__ENET3__GRP_MDIO__ENABLE {1} \
    CONFIG.PSU__ENET3__GRP_MDIO__IO {MIO 76 .. 77} \
    CONFIG.PSU__ENET3__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__ENET3__PERIPHERAL__IO {MIO 64 .. 75} \
    CONFIG.PSU__ENET3__PTP__ENABLE {0} \
    CONFIG.PSU__ENET3__TSU__ENABLE {0} \
    CONFIG.PSU__EN_AXI_STATUS_PORTS {0} \
    CONFIG.PSU__EN_EMIO_TRACE {0} \
    CONFIG.PSU__EP__IP {0} \
    CONFIG.PSU__EXPAND__CORESIGHT {0} \
    CONFIG.PSU__EXPAND__FPD_SLAVES {0} \
    CONFIG.PSU__EXPAND__GIC {0} \
    CONFIG.PSU__EXPAND__LOWER_LPS_SLAVES {0} \
    CONFIG.PSU__EXPAND__UPPER_LPS_SLAVES {0} \
    CONFIG.PSU__FPDMASTERS_COHERENCY {0} \
    CONFIG.PSU__FPD_SLCR__WDT1__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__FPGA_PL0_ENABLE {1} \
    CONFIG.PSU__FPGA_PL1_ENABLE {1} \
    CONFIG.PSU__FPGA_PL2_ENABLE {0} \
    CONFIG.PSU__FPGA_PL3_ENABLE {0} \
    CONFIG.PSU__FP__POWER__ON {1} \
    CONFIG.PSU__FTM__CTI_IN_0 {0} \
    CONFIG.PSU__FTM__CTI_IN_1 {0} \
    CONFIG.PSU__FTM__CTI_IN_2 {0} \
    CONFIG.PSU__FTM__CTI_IN_3 {0} \
    CONFIG.PSU__FTM__CTI_OUT_0 {0} \
    CONFIG.PSU__FTM__CTI_OUT_1 {0} \
    CONFIG.PSU__FTM__CTI_OUT_2 {0} \
    CONFIG.PSU__FTM__CTI_OUT_3 {0} \
    CONFIG.PSU__FTM__GPI {0} \
    CONFIG.PSU__FTM__GPO {0} \
    CONFIG.PSU__GEM3_COHERENCY {0} \
    CONFIG.PSU__GEM3_ROUTE_THROUGH_FPD {0} \
    CONFIG.PSU__GEM__TSU__ENABLE {0} \
    CONFIG.PSU__GEN_IPI_0__MASTER {APU} \
    CONFIG.PSU__GEN_IPI_10__MASTER {NONE} \
    CONFIG.PSU__GEN_IPI_1__MASTER {RPU0} \
    CONFIG.PSU__GEN_IPI_2__MASTER {RPU1} \
    CONFIG.PSU__GEN_IPI_3__MASTER {PMU} \
    CONFIG.PSU__GEN_IPI_4__MASTER {PMU} \
    CONFIG.PSU__GEN_IPI_5__MASTER {PMU} \
    CONFIG.PSU__GEN_IPI_6__MASTER {PMU} \
    CONFIG.PSU__GEN_IPI_7__MASTER {NONE} \
    CONFIG.PSU__GEN_IPI_8__MASTER {NONE} \
    CONFIG.PSU__GEN_IPI_9__MASTER {NONE} \
    CONFIG.PSU__GPIO0_MIO__IO {MIO 0 .. 25} \
    CONFIG.PSU__GPIO0_MIO__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__GPIO1_MIO__IO {MIO 26 .. 51} \
    CONFIG.PSU__GPIO1_MIO__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__GPIO2_MIO__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__GPIO_EMIO_WIDTH {1} \
    CONFIG.PSU__GPIO_EMIO__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__GPIO_EMIO__WIDTH {[94:0]} \
    CONFIG.PSU__GPU_PP0__POWER__ON {0} \
    CONFIG.PSU__GPU_PP1__POWER__ON {0} \
    CONFIG.PSU__GT_REF_CLK__FREQMHZ {33.333} \
    CONFIG.PSU__GT__LINK_SPEED {HBR} \
    CONFIG.PSU__GT__PRE_EMPH_LVL_4 {0} \
    CONFIG.PSU__GT__VLT_SWNG_LVL_4 {0} \
    CONFIG.PSU__HPM0_FPD__NUM_READ_THREADS {4} \
    CONFIG.PSU__HPM0_FPD__NUM_WRITE_THREADS {4} \
    CONFIG.PSU__HPM0_LPD__NUM_READ_THREADS {4} \
    CONFIG.PSU__HPM0_LPD__NUM_WRITE_THREADS {4} \
    CONFIG.PSU__HPM1_FPD__NUM_READ_THREADS {4} \
    CONFIG.PSU__HPM1_FPD__NUM_WRITE_THREADS {4} \
    CONFIG.PSU__I2C0_LOOP_I2C1__ENABLE {0} \
    CONFIG.PSU__I2C0__GRP_INT__ENABLE {0} \
    CONFIG.PSU__I2C0__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__I2C0__PERIPHERAL__IO {MIO 14 .. 15} \
    CONFIG.PSU__I2C1__GRP_INT__ENABLE {0} \
    CONFIG.PSU__I2C1__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__I2C1__PERIPHERAL__IO {MIO 16 .. 17} \
    CONFIG.PSU__IOU_SLCR__IOU_TTC_APB_CLK__TTC0_SEL {APB} \
    CONFIG.PSU__IOU_SLCR__IOU_TTC_APB_CLK__TTC1_SEL {APB} \
    CONFIG.PSU__IOU_SLCR__IOU_TTC_APB_CLK__TTC2_SEL {APB} \
    CONFIG.PSU__IOU_SLCR__IOU_TTC_APB_CLK__TTC3_SEL {APB} \
    CONFIG.PSU__IOU_SLCR__TTC0__ACT_FREQMHZ {100.000000} \
    CONFIG.PSU__IOU_SLCR__TTC1__ACT_FREQMHZ {100.000000} \
    CONFIG.PSU__IOU_SLCR__TTC2__ACT_FREQMHZ {100.000000} \
    CONFIG.PSU__IOU_SLCR__TTC3__ACT_FREQMHZ {100.000000} \
    CONFIG.PSU__IOU_SLCR__WDT0__ACT_FREQMHZ {99.999001} \
    CONFIG.PSU__IRQ_P2F_ADMA_CHAN__INT {0} \
    CONFIG.PSU__IRQ_P2F_AIB_AXI__INT {0} \
    CONFIG.PSU__IRQ_P2F_AMS__INT {0} \
    CONFIG.PSU__IRQ_P2F_APM_FPD__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_COMM__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_CPUMNT__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_CTI__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_EXTERR__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_IPI__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_L2ERR__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_PMU__INT {0} \
    CONFIG.PSU__IRQ_P2F_APU_REGS__INT {0} \
    CONFIG.PSU__IRQ_P2F_ATB_LPD__INT {0} \
    CONFIG.PSU__IRQ_P2F_CLKMON__INT {0} \
    CONFIG.PSU__IRQ_P2F_CSUPMU_WDT__INT {0} \
    CONFIG.PSU__IRQ_P2F_DDR_SS__INT {0} \
    CONFIG.PSU__IRQ_P2F_DPDMA__INT {0} \
    CONFIG.PSU__IRQ_P2F_DPORT__INT {0} \
    CONFIG.PSU__IRQ_P2F_EFUSE__INT {0} \
    CONFIG.PSU__IRQ_P2F_ENT3_WAKEUP__INT {0} \
    CONFIG.PSU__IRQ_P2F_ENT3__INT {0} \
    CONFIG.PSU__IRQ_P2F_FPD_APB__INT {0} \
    CONFIG.PSU__IRQ_P2F_FPD_ATB_ERR__INT {0} \
    CONFIG.PSU__IRQ_P2F_FP_WDT__INT {0} \
    CONFIG.PSU__IRQ_P2F_GDMA_CHAN__INT {0} \
    CONFIG.PSU__IRQ_P2F_GPIO__INT {0} \
    CONFIG.PSU__IRQ_P2F_GPU__INT {0} \
    CONFIG.PSU__IRQ_P2F_I2C0__INT {0} \
    CONFIG.PSU__IRQ_P2F_I2C1__INT {0} \
    CONFIG.PSU__IRQ_P2F_LPD_APB__INT {0} \
    CONFIG.PSU__IRQ_P2F_LPD_APM__INT {0} \
    CONFIG.PSU__IRQ_P2F_LP_WDT__INT {0} \
    CONFIG.PSU__IRQ_P2F_OCM_ERR__INT {0} \
    CONFIG.PSU__IRQ_P2F_PCIE_DMA__INT {0} \
    CONFIG.PSU__IRQ_P2F_PCIE_LEGACY__INT {0} \
    CONFIG.PSU__IRQ_P2F_PCIE_MSC__INT {0} \
    CONFIG.PSU__IRQ_P2F_PCIE_MSI__INT {0} \
    CONFIG.PSU__IRQ_P2F_PL_IPI__INT {0} \
    CONFIG.PSU__IRQ_P2F_QSPI__INT {0} \
    CONFIG.PSU__IRQ_P2F_R5_CORE0_ECC_ERR__INT {0} \
    CONFIG.PSU__IRQ_P2F_R5_CORE1_ECC_ERR__INT {0} \
    CONFIG.PSU__IRQ_P2F_RPU_IPI__INT {0} \
    CONFIG.PSU__IRQ_P2F_RPU_PERMON__INT {0} \
    CONFIG.PSU__IRQ_P2F_RTC_ALARM__INT {0} \
    CONFIG.PSU__IRQ_P2F_RTC_SECONDS__INT {0} \
    CONFIG.PSU__IRQ_P2F_SATA__INT {0} \
    CONFIG.PSU__IRQ_P2F_SDIO1_WAKE__INT {0} \
    CONFIG.PSU__IRQ_P2F_SDIO1__INT {0} \
    CONFIG.PSU__IRQ_P2F_TTC0__INT0 {0} \
    CONFIG.PSU__IRQ_P2F_TTC0__INT1 {0} \
    CONFIG.PSU__IRQ_P2F_TTC0__INT2 {0} \
    CONFIG.PSU__IRQ_P2F_TTC1__INT0 {0} \
    CONFIG.PSU__IRQ_P2F_TTC1__INT1 {0} \
    CONFIG.PSU__IRQ_P2F_TTC1__INT2 {0} \
    CONFIG.PSU__IRQ_P2F_TTC2__INT0 {0} \
    CONFIG.PSU__IRQ_P2F_TTC2__INT1 {0} \
    CONFIG.PSU__IRQ_P2F_TTC2__INT2 {0} \
    CONFIG.PSU__IRQ_P2F_TTC3__INT0 {0} \
    CONFIG.PSU__IRQ_P2F_TTC3__INT1 {0} \
    CONFIG.PSU__IRQ_P2F_TTC3__INT2 {0} \
    CONFIG.PSU__IRQ_P2F_UART0__INT {0} \
    CONFIG.PSU__IRQ_P2F_USB3_ENDPOINT__INT0 {0} \
    CONFIG.PSU__IRQ_P2F_USB3_ENDPOINT__INT1 {0} \
    CONFIG.PSU__IRQ_P2F_USB3_OTG__INT0 {0} \
    CONFIG.PSU__IRQ_P2F_USB3_OTG__INT1 {0} \
    CONFIG.PSU__IRQ_P2F_USB3_PMU_WAKEUP__INT {0} \
    CONFIG.PSU__IRQ_P2F_XMPU_FPD__INT {0} \
    CONFIG.PSU__IRQ_P2F_XMPU_LPD__INT {0} \
    CONFIG.PSU__IRQ_P2F__INTF_FPD_SMMU__INT {0} \
    CONFIG.PSU__IRQ_P2F__INTF_PPD_CCI__INT {0} \
    CONFIG.PSU__L2_BANK0__POWER__ON {1} \
    CONFIG.PSU__LPDMA0_COHERENCY {0} \
    CONFIG.PSU__LPDMA1_COHERENCY {0} \
    CONFIG.PSU__LPDMA2_COHERENCY {0} \
    CONFIG.PSU__LPDMA3_COHERENCY {0} \
    CONFIG.PSU__LPDMA4_COHERENCY {0} \
    CONFIG.PSU__LPDMA5_COHERENCY {0} \
    CONFIG.PSU__LPDMA6_COHERENCY {0} \
    CONFIG.PSU__LPDMA7_COHERENCY {0} \
    CONFIG.PSU__LPD_SLCR__CSUPMU_WDT_CLK_SEL__SELECT {APB} \
    CONFIG.PSU__LPD_SLCR__CSUPMU__ACT_FREQMHZ {100.000000} \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH {128} \
    CONFIG.PSU__M_AXI_GP0_SUPPORTS_NARROW_BURST {1} \
    CONFIG.PSU__M_AXI_GP1_SUPPORTS_NARROW_BURST {1} \
    CONFIG.PSU__M_AXI_GP2_SUPPORTS_NARROW_BURST {1} \
    CONFIG.PSU__NAND__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__NAND__READY_BUSY__ENABLE {0} \
    CONFIG.PSU__NUM_FABRIC_RESETS {1} \
    CONFIG.PSU__OCM_BANK0__POWER__ON {1} \
    CONFIG.PSU__OCM_BANK1__POWER__ON {1} \
    CONFIG.PSU__OCM_BANK2__POWER__ON {1} \
    CONFIG.PSU__OCM_BANK3__POWER__ON {1} \
    CONFIG.PSU__OVERRIDE_HPX_QOS {0} \
    CONFIG.PSU__OVERRIDE__BASIC_CLOCK {0} \
    CONFIG.PSU__PCIE__ACS_VIOLAION {0} \
    CONFIG.PSU__PCIE__AER_CAPABILITY {0} \
    CONFIG.PSU__PCIE__CLASS_CODE_BASE {} \
    CONFIG.PSU__PCIE__CLASS_CODE_INTERFACE {} \
    CONFIG.PSU__PCIE__CLASS_CODE_SUB {} \
    CONFIG.PSU__PCIE__DEVICE_ID {} \
    CONFIG.PSU__PCIE__INTX_GENERATION {0} \
    CONFIG.PSU__PCIE__MSIX_CAPABILITY {0} \
    CONFIG.PSU__PCIE__MSI_CAPABILITY {0} \
    CONFIG.PSU__PCIE__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__PCIE__PERIPHERAL__ENDPOINT_ENABLE {1} \
    CONFIG.PSU__PCIE__PERIPHERAL__ROOTPORT_ENABLE {0} \
    CONFIG.PSU__PCIE__RESET__POLARITY {Active Low} \
    CONFIG.PSU__PCIE__REVISION_ID {} \
    CONFIG.PSU__PCIE__SUBSYSTEM_ID {} \
    CONFIG.PSU__PCIE__SUBSYSTEM_VENDOR_ID {} \
    CONFIG.PSU__PCIE__VENDOR_ID {} \
    CONFIG.PSU__PJTAG__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__PL_CLK0_BUF {TRUE} \
    CONFIG.PSU__PL_CLK1_BUF {TRUE} \
    CONFIG.PSU__PL__POWER__ON {1} \
    CONFIG.PSU__PMU_COHERENCY {0} \
    CONFIG.PSU__PMU__AIBACK__ENABLE {0} \
    CONFIG.PSU__PMU__EMIO_GPI__ENABLE {0} \
    CONFIG.PSU__PMU__EMIO_GPO__ENABLE {0} \
    CONFIG.PSU__PMU__GPI0__ENABLE {0} \
    CONFIG.PSU__PMU__GPI1__ENABLE {0} \
    CONFIG.PSU__PMU__GPI2__ENABLE {0} \
    CONFIG.PSU__PMU__GPI3__ENABLE {0} \
    CONFIG.PSU__PMU__GPI4__ENABLE {0} \
    CONFIG.PSU__PMU__GPI5__ENABLE {0} \
    CONFIG.PSU__PMU__GPO0__ENABLE {1} \
    CONFIG.PSU__PMU__GPO0__IO {MIO 32} \
    CONFIG.PSU__PMU__GPO1__ENABLE {1} \
    CONFIG.PSU__PMU__GPO1__IO {MIO 33} \
    CONFIG.PSU__PMU__GPO2__ENABLE {1} \
    CONFIG.PSU__PMU__GPO2__IO {MIO 34} \
    CONFIG.PSU__PMU__GPO2__POLARITY {low} \
    CONFIG.PSU__PMU__GPO3__ENABLE {1} \
    CONFIG.PSU__PMU__GPO3__IO {MIO 35} \
    CONFIG.PSU__PMU__GPO3__POLARITY {low} \
    CONFIG.PSU__PMU__GPO4__ENABLE {1} \
    CONFIG.PSU__PMU__GPO4__IO {MIO 36} \
    CONFIG.PSU__PMU__GPO4__POLARITY {low} \
    CONFIG.PSU__PMU__GPO5__ENABLE {1} \
    CONFIG.PSU__PMU__GPO5__IO {MIO 37} \
    CONFIG.PSU__PMU__GPO5__POLARITY {low} \
    CONFIG.PSU__PMU__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__PMU__PLERROR__ENABLE {0} \
    CONFIG.PSU__PRESET_APPLIED {1} \
    CONFIG.PSU__PROTECTION__DDR_SEGMENTS {NONE} \
    CONFIG.PSU__PROTECTION__ENABLE {0} \
    CONFIG.PSU__PROTECTION__FPD_SEGMENTS {SA:0xFD1A0000; SIZE:1280; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware    |     SA:0xFD000000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write;\
subsystemId:PMU Firmware    |     SA:0xFD010000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware    |     SA:0xFD020000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write;\
subsystemId:PMU Firmware    |     SA:0xFD030000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware    |     SA:0xFD040000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write;\
subsystemId:PMU Firmware    |     SA:0xFD050000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware    |     SA:0xFD610000; SIZE:512; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write;\
subsystemId:PMU Firmware    |     SA:0xFD5D0000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware    |    SA:0xFD1A0000 ; SIZE:1280; UNIT:KB; RegionTZ:Secure ; WrAllowed:Read/Write;\
subsystemId:Secure Subsystem} \
    CONFIG.PSU__PROTECTION__LPD_SEGMENTS {SA:0xFF980000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware| SA:0xFF5E0000; SIZE:2560; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write;\
subsystemId:PMU Firmware| SA:0xFFCC0000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware| SA:0xFF180000; SIZE:768; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU\
Firmware| SA:0xFF410000; SIZE:640; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware| SA:0xFFA70000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware|\
SA:0xFF9A0000; SIZE:64; UNIT:KB; RegionTZ:Secure; WrAllowed:Read/Write; subsystemId:PMU Firmware|SA:0xFF5E0000 ; SIZE:2560; UNIT:KB; RegionTZ:Secure ; WrAllowed:Read/Write; subsystemId:Secure Subsystem|SA:0xFFCC0000\
; SIZE:64; UNIT:KB; RegionTZ:Secure ; WrAllowed:Read/Write; subsystemId:Secure Subsystem|SA:0xFF180000 ; SIZE:768; UNIT:KB; RegionTZ:Secure ; WrAllowed:Read/Write; subsystemId:Secure Subsystem|SA:0xFF9A0000\
; SIZE:64; UNIT:KB; RegionTZ:Secure ; WrAllowed:Read/Write; subsystemId:Secure Subsystem} \
    CONFIG.PSU__PROTECTION__MASTERS {USB1:NonSecure;0|USB0:NonSecure;1|S_AXI_LPD:NA;0|S_AXI_HPC1_FPD:NA;0|S_AXI_HPC0_FPD:NA;0|S_AXI_HP3_FPD:NA;0|S_AXI_HP2_FPD:NA;0|S_AXI_HP1_FPD:NA;0|S_AXI_HP0_FPD:NA;1|S_AXI_ACP:NA;0|S_AXI_ACE:NA;0|SD1:NonSecure;1|SD0:NonSecure;0|SATA1:NonSecure;1|SATA0:NonSecure;1|RPU1:Secure;1|RPU0:Secure;1|QSPI:NonSecure;1|PMU:NA;1|PCIe:NonSecure;0|NAND:NonSecure;0|LDMA:NonSecure;1|GPU:NonSecure;1|GEM3:NonSecure;1|GEM2:NonSecure;0|GEM1:NonSecure;0|GEM0:NonSecure;0|FDMA:NonSecure;1|DP:NonSecure;1|DAP:NA;1|Coresight:NA;1|CSU:NA;1|APU:NA;1}\
\
    CONFIG.PSU__PROTECTION__MASTERS_TZ {GEM0:NonSecure|SD1:NonSecure|GEM2:NonSecure|GEM1:NonSecure|GEM3:NonSecure|PCIe:NonSecure|DP:NonSecure|NAND:NonSecure|GPU:NonSecure|USB1:NonSecure|USB0:NonSecure|LDMA:NonSecure|FDMA:NonSecure|QSPI:NonSecure|SD0:NonSecure}\
\
    CONFIG.PSU__PROTECTION__OCM_SEGMENTS {NONE} \
    CONFIG.PSU__PROTECTION__PRESUBSYSTEMS {NONE} \
    CONFIG.PSU__PROTECTION__SLAVES {LPD;USB3_1_XHCI;FE300000;FE3FFFFF;0|LPD;USB3_1;FF9E0000;FF9EFFFF;0|LPD;USB3_0_XHCI;FE200000;FE2FFFFF;1|LPD;USB3_0;FF9D0000;FF9DFFFF;1|LPD;UART1;FF010000;FF01FFFF;0|LPD;UART0;FF000000;FF00FFFF;1|LPD;TTC3;FF140000;FF14FFFF;1|LPD;TTC2;FF130000;FF13FFFF;1|LPD;TTC1;FF120000;FF12FFFF;1|LPD;TTC0;FF110000;FF11FFFF;1|FPD;SWDT1;FD4D0000;FD4DFFFF;1|LPD;SWDT0;FF150000;FF15FFFF;1|LPD;SPI1;FF050000;FF05FFFF;0|LPD;SPI0;FF040000;FF04FFFF;0|FPD;SMMU_REG;FD5F0000;FD5FFFFF;1|FPD;SMMU;FD800000;FDFFFFFF;1|FPD;SIOU;FD3D0000;FD3DFFFF;1|FPD;SERDES;FD400000;FD47FFFF;1|LPD;SD1;FF170000;FF17FFFF;1|LPD;SD0;FF160000;FF16FFFF;0|FPD;SATA;FD0C0000;FD0CFFFF;1|LPD;RTC;FFA60000;FFA6FFFF;1|LPD;RSA_CORE;FFCE0000;FFCEFFFF;1|LPD;RPU;FF9A0000;FF9AFFFF;1|LPD;R5_TCM_RAM_GLOBAL;FFE00000;FFE3FFFF;1|LPD;R5_1_Instruction_Cache;FFEC0000;FFECFFFF;1|LPD;R5_1_Data_Cache;FFED0000;FFEDFFFF;1|LPD;R5_1_BTCM_GLOBAL;FFEB0000;FFEBFFFF;1|LPD;R5_1_ATCM_GLOBAL;FFE90000;FFE9FFFF;1|LPD;R5_0_Instruction_Cache;FFE40000;FFE4FFFF;1|LPD;R5_0_Data_Cache;FFE50000;FFE5FFFF;1|LPD;R5_0_BTCM_GLOBAL;FFE20000;FFE2FFFF;1|LPD;R5_0_ATCM_GLOBAL;FFE00000;FFE0FFFF;1|LPD;QSPI_Linear_Address;C0000000;DFFFFFFF;1|LPD;QSPI;FF0F0000;FF0FFFFF;1|LPD;PMU_RAM;FFDC0000;FFDDFFFF;1|LPD;PMU_GLOBAL;FFD80000;FFDBFFFF;1|FPD;PCIE_MAIN;FD0E0000;FD0EFFFF;0|FPD;PCIE_LOW;E0000000;EFFFFFFF;0|FPD;PCIE_HIGH2;8000000000;BFFFFFFFFF;0|FPD;PCIE_HIGH1;600000000;7FFFFFFFF;0|FPD;PCIE_DMA;FD0F0000;FD0FFFFF;0|FPD;PCIE_ATTRIB;FD480000;FD48FFFF;0|LPD;OCM_XMPU_CFG;FFA70000;FFA7FFFF;1|LPD;OCM_SLCR;FF960000;FF96FFFF;1|OCM;OCM;FFFC0000;FFFFFFFF;1|LPD;NAND;FF100000;FF10FFFF;0|LPD;MBISTJTAG;FFCF0000;FFCFFFFF;1|LPD;LPD_XPPU_SINK;FF9C0000;FF9CFFFF;1|LPD;LPD_XPPU;FF980000;FF98FFFF;1|LPD;LPD_SLCR_SECURE;FF4B0000;FF4DFFFF;1|LPD;LPD_SLCR;FF410000;FF4AFFFF;1|LPD;LPD_GPV;FE100000;FE1FFFFF;1|LPD;LPD_DMA_7;FFAF0000;FFAFFFFF;1|LPD;LPD_DMA_6;FFAE0000;FFAEFFFF;1|LPD;LPD_DMA_5;FFAD0000;FFADFFFF;1|LPD;LPD_DMA_4;FFAC0000;FFACFFFF;1|LPD;LPD_DMA_3;FFAB0000;FFABFFFF;1|LPD;LPD_DMA_2;FFAA0000;FFAAFFFF;1|LPD;LPD_DMA_1;FFA90000;FFA9FFFF;1|LPD;LPD_DMA_0;FFA80000;FFA8FFFF;1|LPD;IPI_CTRL;FF380000;FF3FFFFF;1|LPD;IOU_SLCR;FF180000;FF23FFFF;1|LPD;IOU_SECURE_SLCR;FF240000;FF24FFFF;1|LPD;IOU_SCNTRS;FF260000;FF26FFFF;1|LPD;IOU_SCNTR;FF250000;FF25FFFF;1|LPD;IOU_GPV;FE000000;FE0FFFFF;1|LPD;I2C1;FF030000;FF03FFFF;1|LPD;I2C0;FF020000;FF02FFFF;1|FPD;GPU;FD4B0000;FD4BFFFF;0|LPD;GPIO;FF0A0000;FF0AFFFF;1|LPD;GEM3;FF0E0000;FF0EFFFF;1|LPD;GEM2;FF0D0000;FF0DFFFF;0|LPD;GEM1;FF0C0000;FF0CFFFF;0|LPD;GEM0;FF0B0000;FF0BFFFF;0|FPD;FPD_XMPU_SINK;FD4F0000;FD4FFFFF;1|FPD;FPD_XMPU_CFG;FD5D0000;FD5DFFFF;1|FPD;FPD_SLCR_SECURE;FD690000;FD6CFFFF;1|FPD;FPD_SLCR;FD610000;FD68FFFF;1|FPD;FPD_DMA_CH7;FD570000;FD57FFFF;1|FPD;FPD_DMA_CH6;FD560000;FD56FFFF;1|FPD;FPD_DMA_CH5;FD550000;FD55FFFF;1|FPD;FPD_DMA_CH4;FD540000;FD54FFFF;1|FPD;FPD_DMA_CH3;FD530000;FD53FFFF;1|FPD;FPD_DMA_CH2;FD520000;FD52FFFF;1|FPD;FPD_DMA_CH1;FD510000;FD51FFFF;1|FPD;FPD_DMA_CH0;FD500000;FD50FFFF;1|LPD;EFUSE;FFCC0000;FFCCFFFF;1|FPD;Display\
Port;FD4A0000;FD4AFFFF;1|FPD;DPDMA;FD4C0000;FD4CFFFF;1|FPD;DDR_XMPU5_CFG;FD050000;FD05FFFF;1|FPD;DDR_XMPU4_CFG;FD040000;FD04FFFF;1|FPD;DDR_XMPU3_CFG;FD030000;FD03FFFF;1|FPD;DDR_XMPU2_CFG;FD020000;FD02FFFF;1|FPD;DDR_XMPU1_CFG;FD010000;FD01FFFF;1|FPD;DDR_XMPU0_CFG;FD000000;FD00FFFF;1|FPD;DDR_QOS_CTRL;FD090000;FD09FFFF;1|FPD;DDR_PHY;FD080000;FD08FFFF;1|DDR;DDR_LOW;0;7FFFFFFF;1|DDR;DDR_HIGH;800000000;87FFFFFFF;1|FPD;DDDR_CTRL;FD070000;FD070FFF;1|LPD;Coresight;FE800000;FEFFFFFF;1|LPD;CSU_DMA;FFC80000;FFC9FFFF;1|LPD;CSU;FFCA0000;FFCAFFFF;1|LPD;CRL_APB;FF5E0000;FF85FFFF;1|FPD;CRF_APB;FD1A0000;FD2DFFFF;1|FPD;CCI_REG;FD5E0000;FD5EFFFF;1|LPD;CAN1;FF070000;FF07FFFF;0|LPD;CAN0;FF060000;FF06FFFF;0|FPD;APU;FD5C0000;FD5CFFFF;1|LPD;APM_INTC_IOU;FFA20000;FFA2FFFF;1|LPD;APM_FPD_LPD;FFA30000;FFA3FFFF;1|FPD;APM_5;FD490000;FD49FFFF;1|FPD;APM_0;FD0B0000;FD0BFFFF;1|LPD;APM2;FFA10000;FFA1FFFF;1|LPD;APM1;FFA00000;FFA0FFFF;1|LPD;AMS;FFA50000;FFA5FFFF;1|FPD;AFI_5;FD3B0000;FD3BFFFF;1|FPD;AFI_4;FD3A0000;FD3AFFFF;1|FPD;AFI_3;FD390000;FD39FFFF;1|FPD;AFI_2;FD380000;FD38FFFF;1|FPD;AFI_1;FD370000;FD37FFFF;1|FPD;AFI_0;FD360000;FD36FFFF;1|LPD;AFIFM6;FF9B0000;FF9BFFFF;1|FPD;ACPU_GIC;F9010000;F907FFFF;1}\
\
    CONFIG.PSU__PROTECTION__SUBSYSTEMS {PMU Firmware:PMU|Secure Subsystem:} \
    CONFIG.PSU__PSS_ALT_REF_CLK__ENABLE {0} \
    CONFIG.PSU__PSS_ALT_REF_CLK__FREQMHZ {33.333} \
    CONFIG.PSU__PSS_REF_CLK__FREQMHZ {33.333} \
    CONFIG.PSU__QSPI_COHERENCY {0} \
    CONFIG.PSU__QSPI_ROUTE_THROUGH_FPD {0} \
    CONFIG.PSU__QSPI__GRP_FBCLK__ENABLE {1} \
    CONFIG.PSU__QSPI__GRP_FBCLK__IO {MIO 6} \
    CONFIG.PSU__QSPI__PERIPHERAL__DATA_MODE {x4} \
    CONFIG.PSU__QSPI__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__QSPI__PERIPHERAL__IO {MIO 0 .. 12} \
    CONFIG.PSU__QSPI__PERIPHERAL__MODE {Dual Parallel} \
    CONFIG.PSU__REPORT__DBGLOG {0} \
    CONFIG.PSU__RPU_COHERENCY {0} \
    CONFIG.PSU__RPU__POWER__ON {1} \
    CONFIG.PSU__SATA__LANE0__ENABLE {0} \
    CONFIG.PSU__SATA__LANE1__IO {GT Lane3} \
    CONFIG.PSU__SATA__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__SATA__REF_CLK_FREQ {125} \
    CONFIG.PSU__SATA__REF_CLK_SEL {Ref Clk3} \
    CONFIG.PSU__SAXIGP2__DATA_WIDTH {128} \
    CONFIG.PSU__SD0__CLK_100_SDR_OTAP_DLY {0x3} \
    CONFIG.PSU__SD0__CLK_200_SDR_OTAP_DLY {0x3} \
    CONFIG.PSU__SD0__CLK_50_DDR_ITAP_DLY {0x3D} \
    CONFIG.PSU__SD0__CLK_50_DDR_OTAP_DLY {0x4} \
    CONFIG.PSU__SD0__CLK_50_SDR_ITAP_DLY {0x15} \
    CONFIG.PSU__SD0__CLK_50_SDR_OTAP_DLY {0x5} \
    CONFIG.PSU__SD0__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__SD0__RESET__ENABLE {0} \
    CONFIG.PSU__SD1_COHERENCY {0} \
    CONFIG.PSU__SD1_ROUTE_THROUGH_FPD {0} \
    CONFIG.PSU__SD1__CLK_100_SDR_OTAP_DLY {0x3} \
    CONFIG.PSU__SD1__CLK_200_SDR_OTAP_DLY {0x3} \
    CONFIG.PSU__SD1__CLK_50_DDR_ITAP_DLY {0x3D} \
    CONFIG.PSU__SD1__CLK_50_DDR_OTAP_DLY {0x4} \
    CONFIG.PSU__SD1__CLK_50_SDR_ITAP_DLY {0x15} \
    CONFIG.PSU__SD1__CLK_50_SDR_OTAP_DLY {0x5} \
    CONFIG.PSU__SD1__DATA_TRANSFER_MODE {8Bit} \
    CONFIG.PSU__SD1__GRP_CD__ENABLE {1} \
    CONFIG.PSU__SD1__GRP_CD__IO {MIO 45} \
    CONFIG.PSU__SD1__GRP_POW__ENABLE {0} \
    CONFIG.PSU__SD1__GRP_WP__ENABLE {0} \
    CONFIG.PSU__SD1__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__SD1__PERIPHERAL__IO {MIO 39 .. 51} \
    CONFIG.PSU__SD1__SLOT_TYPE {SD 3.0} \
    CONFIG.PSU__SPI0_LOOP_SPI1__ENABLE {0} \
    CONFIG.PSU__SPI0__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__SPI1__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__SWDT0__CLOCK__ENABLE {0} \
    CONFIG.PSU__SWDT0__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__SWDT0__PERIPHERAL__IO {NA} \
    CONFIG.PSU__SWDT0__RESET__ENABLE {0} \
    CONFIG.PSU__SWDT1__CLOCK__ENABLE {0} \
    CONFIG.PSU__SWDT1__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__SWDT1__PERIPHERAL__IO {NA} \
    CONFIG.PSU__SWDT1__RESET__ENABLE {0} \
    CONFIG.PSU__TCM0A__POWER__ON {1} \
    CONFIG.PSU__TCM0B__POWER__ON {1} \
    CONFIG.PSU__TCM1A__POWER__ON {1} \
    CONFIG.PSU__TCM1B__POWER__ON {1} \
    CONFIG.PSU__TESTSCAN__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__TRACE__INTERNAL_WIDTH {32} \
    CONFIG.PSU__TRACE__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__TRISTATE__INVERTED {1} \
    CONFIG.PSU__TSU__BUFG_PORT_PAIR {0} \
    CONFIG.PSU__TTC0__CLOCK__ENABLE {0} \
    CONFIG.PSU__TTC0__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__TTC0__PERIPHERAL__IO {NA} \
    CONFIG.PSU__TTC0__WAVEOUT__ENABLE {0} \
    CONFIG.PSU__TTC1__CLOCK__ENABLE {0} \
    CONFIG.PSU__TTC1__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__TTC1__PERIPHERAL__IO {NA} \
    CONFIG.PSU__TTC1__WAVEOUT__ENABLE {0} \
    CONFIG.PSU__TTC2__CLOCK__ENABLE {0} \
    CONFIG.PSU__TTC2__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__TTC2__PERIPHERAL__IO {NA} \
    CONFIG.PSU__TTC2__WAVEOUT__ENABLE {0} \
    CONFIG.PSU__TTC3__CLOCK__ENABLE {0} \
    CONFIG.PSU__TTC3__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__TTC3__PERIPHERAL__IO {NA} \
    CONFIG.PSU__TTC3__WAVEOUT__ENABLE {0} \
    CONFIG.PSU__UART0_LOOP_UART1__ENABLE {0} \
    CONFIG.PSU__UART0__BAUD_RATE {115200} \
    CONFIG.PSU__UART0__MODEM__ENABLE {0} \
    CONFIG.PSU__UART0__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__UART0__PERIPHERAL__IO {MIO 18 .. 19} \
    CONFIG.PSU__UART1__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__USB0_COHERENCY {0} \
    CONFIG.PSU__USB0__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__USB0__PERIPHERAL__IO {MIO 52 .. 63} \
    CONFIG.PSU__USB0__REF_CLK_FREQ {26} \
    CONFIG.PSU__USB0__REF_CLK_SEL {Ref Clk2} \
    CONFIG.PSU__USB1__PERIPHERAL__ENABLE {0} \
    CONFIG.PSU__USB2_0__EMIO__ENABLE {0} \
    CONFIG.PSU__USB3_0__EMIO__ENABLE {0} \
    CONFIG.PSU__USB3_0__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__USB3_0__PERIPHERAL__IO {GT Lane2} \
    CONFIG.PSU__USB__RESET__MODE {Boot Pin} \
    CONFIG.PSU__USB__RESET__POLARITY {Active Low} \
    CONFIG.PSU__USE__ADMA {0} \
    CONFIG.PSU__USE__APU_LEGACY_INTERRUPT {0} \
    CONFIG.PSU__USE__AUDIO {0} \
    CONFIG.PSU__USE__CLK {0} \
    CONFIG.PSU__USE__CLK0 {0} \
    CONFIG.PSU__USE__CLK1 {0} \
    CONFIG.PSU__USE__CLK2 {0} \
    CONFIG.PSU__USE__CLK3 {0} \
    CONFIG.PSU__USE__CROSS_TRIGGER {0} \
    CONFIG.PSU__USE__DDR_INTF_REQUESTED {0} \
    CONFIG.PSU__USE__DEBUG__TEST {0} \
    CONFIG.PSU__USE__EVENT_RPU {0} \
    CONFIG.PSU__USE__FABRIC__RST {1} \
    CONFIG.PSU__USE__FTM {0} \
    CONFIG.PSU__USE__GDMA {0} \
    CONFIG.PSU__USE__IRQ {0} \
    CONFIG.PSU__USE__IRQ0 {1} \
    CONFIG.PSU__USE__IRQ1 {0} \
    CONFIG.PSU__USE__M_AXI_GP0 {1} \
    CONFIG.PSU__USE__M_AXI_GP1 {0} \
    CONFIG.PSU__USE__M_AXI_GP2 {0} \
    CONFIG.PSU__USE__PROC_EVENT_BUS {0} \
    CONFIG.PSU__USE__RPU_LEGACY_INTERRUPT {0} \
    CONFIG.PSU__USE__RST0 {0} \
    CONFIG.PSU__USE__RST1 {0} \
    CONFIG.PSU__USE__RST2 {0} \
    CONFIG.PSU__USE__RST3 {0} \
    CONFIG.PSU__USE__RTC {0} \
    CONFIG.PSU__USE__STM {0} \
    CONFIG.PSU__USE__S_AXI_ACE {0} \
    CONFIG.PSU__USE__S_AXI_ACP {0} \
    CONFIG.PSU__USE__S_AXI_GP0 {0} \
    CONFIG.PSU__USE__S_AXI_GP1 {0} \
    CONFIG.PSU__USE__S_AXI_GP2 {1} \
    CONFIG.PSU__USE__S_AXI_GP3 {0} \
    CONFIG.PSU__USE__S_AXI_GP4 {0} \
    CONFIG.PSU__USE__S_AXI_GP5 {0} \
    CONFIG.PSU__USE__S_AXI_GP6 {0} \
    CONFIG.PSU__USE__USB3_0_HUB {0} \
    CONFIG.PSU__USE__USB3_1_HUB {0} \
    CONFIG.PSU__USE__VIDEO {0} \
    CONFIG.PSU__VIDEO_REF_CLK__ENABLE {0} \
    CONFIG.PSU__VIDEO_REF_CLK__FREQMHZ {33.333} \
    CONFIG.QSPI_BOARD_INTERFACE {custom} \
    CONFIG.SATA_BOARD_INTERFACE {custom} \
    CONFIG.SD0_BOARD_INTERFACE {custom} \
    CONFIG.SD1_BOARD_INTERFACE {custom} \
    CONFIG.SPI0_BOARD_INTERFACE {custom} \
    CONFIG.SPI1_BOARD_INTERFACE {custom} \
    CONFIG.SUBPRESET1 {Custom} \
    CONFIG.SUBPRESET2 {Custom} \
    CONFIG.SWDT0_BOARD_INTERFACE {custom} \
    CONFIG.SWDT1_BOARD_INTERFACE {custom} \
    CONFIG.TRACE_BOARD_INTERFACE {custom} \
    CONFIG.TTC0_BOARD_INTERFACE {custom} \
    CONFIG.TTC1_BOARD_INTERFACE {custom} \
    CONFIG.TTC2_BOARD_INTERFACE {custom} \
    CONFIG.TTC3_BOARD_INTERFACE {custom} \
    CONFIG.UART0_BOARD_INTERFACE {custom} \
    CONFIG.UART1_BOARD_INTERFACE {custom} \
    CONFIG.USB0_BOARD_INTERFACE {custom} \
    CONFIG.USB1_BOARD_INTERFACE {custom} \
  ] $zynq_ultra_ps_e


  # Create instance: usp_rf_data_converter, and set properties
  set usp_rf_data_converter [ create_bd_cell -type ip -vlnv xilinx.com:ip:usp_rf_data_converter:2.6 usp_rf_data_converter ]
  set_property -dict [list \
    CONFIG.ADC0_Clock_Source {2} \
    CONFIG.ADC0_Multi_Tile_Sync {true} \
    CONFIG.ADC0_PLL_Enable {false} \
    CONFIG.ADC0_Refclk_Freq {4915.200} \
    CONFIG.ADC0_Sampling_Rate {4.9152} \
    CONFIG.ADC1_Clock_Source {2} \
    CONFIG.ADC1_Multi_Tile_Sync {true} \
    CONFIG.ADC1_PLL_Enable {false} \
    CONFIG.ADC1_Refclk_Freq {4915.200} \
    CONFIG.ADC1_Sampling_Rate {4.9152} \
    CONFIG.ADC2_Clock_Dist {2} \
    CONFIG.ADC2_Multi_Tile_Sync {true} \
    CONFIG.ADC2_PLL_Enable {true} \
    CONFIG.ADC2_Refclk_Freq {491.520} \
    CONFIG.ADC2_Sampling_Rate {4.9152} \
    CONFIG.ADC3_Clock_Source {2} \
    CONFIG.ADC3_PLL_Enable {false} \
    CONFIG.ADC3_Refclk_Freq {4915.200} \
    CONFIG.ADC3_Sampling_Rate {4.9152} \
    CONFIG.ADC_Data_Type00 {1} \
    CONFIG.ADC_Data_Type10 {1} \
    CONFIG.ADC_Data_Type20 {1} \
    CONFIG.ADC_Data_Type22 {1} \
    CONFIG.ADC_Data_Type30 {1} \
    CONFIG.ADC_Data_Width00 {1} \
    CONFIG.ADC_Data_Width10 {1} \
    CONFIG.ADC_Data_Width20 {1} \
    CONFIG.ADC_Data_Width22 {1} \
    CONFIG.ADC_Data_Width30 {1} \
    CONFIG.ADC_Decimation_Mode00 {40} \
    CONFIG.ADC_Decimation_Mode10 {40} \
    CONFIG.ADC_Decimation_Mode20 {40} \
    CONFIG.ADC_Decimation_Mode22 {40} \
    CONFIG.ADC_Decimation_Mode30 {40} \
    CONFIG.ADC_Mixer_Mode00 {0} \
    CONFIG.ADC_Mixer_Mode10 {0} \
    CONFIG.ADC_Mixer_Mode20 {0} \
    CONFIG.ADC_Mixer_Mode22 {0} \
    CONFIG.ADC_Mixer_Mode30 {0} \
    CONFIG.ADC_Mixer_Type00 {2} \
    CONFIG.ADC_Mixer_Type10 {2} \
    CONFIG.ADC_Mixer_Type20 {2} \
    CONFIG.ADC_Mixer_Type22 {2} \
    CONFIG.ADC_Mixer_Type30 {2} \
    CONFIG.ADC_Slice00_Enable {true} \
    CONFIG.ADC_Slice10_Enable {true} \
    CONFIG.ADC_Slice20_Enable {true} \
    CONFIG.ADC_Slice22_Enable {true} \
    CONFIG.ADC_Slice30_Enable {true} \
    CONFIG.DAC0_Clock_Source {6} \
    CONFIG.DAC0_Multi_Tile_Sync {true} \
    CONFIG.DAC0_PLL_Enable {false} \
    CONFIG.DAC0_Refclk_Freq {4915.200} \
    CONFIG.DAC0_Sampling_Rate {4.9152} \
    CONFIG.DAC1_Clock_Source {6} \
    CONFIG.DAC1_Multi_Tile_Sync {true} \
    CONFIG.DAC1_PLL_Enable {false} \
    CONFIG.DAC1_Refclk_Freq {4915.200} \
    CONFIG.DAC1_Sampling_Rate {4.9152} \
    CONFIG.DAC2_Clock_Dist {2} \
    CONFIG.DAC2_Multi_Tile_Sync {true} \
    CONFIG.DAC2_PLL_Enable {true} \
    CONFIG.DAC2_Refclk_Freq {491.520} \
    CONFIG.DAC2_Sampling_Rate {4.9152} \
    CONFIG.DAC3_Clock_Source {6} \
    CONFIG.DAC3_PLL_Enable {false} \
    CONFIG.DAC3_Refclk_Freq {4915.200} \
    CONFIG.DAC3_Sampling_Rate {4.9152} \
    CONFIG.DAC_Data_Width00 {2} \
    CONFIG.DAC_Data_Width10 {2} \
    CONFIG.DAC_Data_Width20 {2} \
    CONFIG.DAC_Data_Width30 {2} \
    CONFIG.DAC_Interpolation_Mode00 {40} \
    CONFIG.DAC_Interpolation_Mode10 {40} \
    CONFIG.DAC_Interpolation_Mode20 {40} \
    CONFIG.DAC_Interpolation_Mode30 {40} \
    CONFIG.DAC_Mixer_Mode00 {0} \
    CONFIG.DAC_Mixer_Mode10 {0} \
    CONFIG.DAC_Mixer_Mode20 {0} \
    CONFIG.DAC_Mixer_Mode30 {0} \
    CONFIG.DAC_Mixer_Type00 {2} \
    CONFIG.DAC_Mixer_Type10 {2} \
    CONFIG.DAC_Mixer_Type20 {2} \
    CONFIG.DAC_Mixer_Type30 {2} \
    CONFIG.DAC_Slice00_Enable {true} \
    CONFIG.DAC_Slice10_Enable {true} \
    CONFIG.DAC_Slice20_Enable {true} \
    CONFIG.DAC_Slice30_Enable {true} \
  ] $usp_rf_data_converter


  # Create instance: clk_rf, and set properties
  set clk_rf [ create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz:6.0 clk_rf ]
  set_property -dict [list \
    CONFIG.CLKOUT1_MATCHED_ROUTING {true} \
    CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {122.880} \
    CONFIG.CLKOUT2_MATCHED_ROUTING {true} \
    CONFIG.CLKOUT2_REQUESTED_OUT_FREQ {614.400} \
    CONFIG.CLKOUT2_USED {true} \
    CONFIG.CLKOUT3_MATCHED_ROUTING {true} \
    CONFIG.CLKOUT3_REQUESTED_OUT_FREQ {245.760} \
    CONFIG.CLKOUT3_USED {true} \
    CONFIG.PRIM_IN_FREQ {122.880} \
    CONFIG.PRIM_SOURCE {Global_buffer} \
    CONFIG.RESET_TYPE {ACTIVE_LOW} \
    CONFIG.USE_LOCKED {true} \
    CONFIG.USE_PHASE_ALIGNMENT {true} \
    CONFIG.USE_RESET {true} \
  ] $clk_rf


  # Create instance: rf_clk_ctrl, and set properties
  set rf_clk_ctrl [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 rf_clk_ctrl ]
  set_property -dict [list \
    CONFIG.C_ALL_INPUTS_2 {1} \
    CONFIG.C_ALL_OUTPUTS {1} \
    CONFIG.C_DOUT_DEFAULT {0x00000000} \
    CONFIG.C_GPIO2_WIDTH {1} \
    CONFIG.C_GPIO_WIDTH {1} \
    CONFIG.C_IS_DUAL {1} \
  ] $rf_clk_ctrl


  # Create instance: rst_ps, and set properties
  set rst_ps [ create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_ps ]

  # Create instance: rst_rf, and set properties
  set rst_rf [ create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_rf ]

  # Create instance: rst_d8, and set properties
  set rst_d8 [ create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_d8 ]

  # Create instance: ibufds_pl_clk, and set properties
  set ibufds_pl_clk [ create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 ibufds_pl_clk ]

  # Create instance: ibufds_pl_sysref, and set properties
  set ibufds_pl_sysref [ create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 ibufds_pl_sysref ]

  # Create instance: bufg_pl_clk, and set properties
  set bufg_pl_clk [ create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 bufg_pl_clk ]
  set_property CONFIG.C_BUF_TYPE {BUFG} $bufg_pl_clk


  # Create instance: synch_sysref, and set properties
  set block_name sysref_capture
  set block_cell_name synch_sysref
  if { [catch {set synch_sysref [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $synch_sysref eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: ue_time, and set properties
  set ue_time [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_time:1.0 ue_time ]

  # Create instance: ue_hb, and set properties
  set ue_hb [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_hb:1.0 ue_hb ]

  # Create instance: ue_txs, and set properties
  set ue_txs [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_txs:1.1 ue_txs ]

  # Create instance: ue_fft, and set properties
  set ue_fft [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_fft:1.0 ue_fft ]

  # Create instance: ue_ifft, and set properties
  set ue_ifft [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ifft:1.0 ue_ifft ]

  # Create instance: ue_rxpk, and set properties
  set ue_rxpk [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_rxpk:1.1 ue_rxpk ]

  # Create instance: ue_rxp, and set properties
  set ue_rxp [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_rxp:1.3 ue_rxp ]

  # Create instance: ue_txmux, and set properties
  set ue_txmux [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_txmux:1.2 ue_txmux ]

  # Create instance: ue_refork, and set properties
  set ue_refork [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_refork:1.2 ue_refork ]

  # Create instance: ue_prtx, and set properties
  set ue_prtx [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_prtx:1.2 ue_prtx ]

  # Create instance: ue_ulsrc, and set properties
  set ue_ulsrc [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ulsrc:1.6 ue_ulsrc ]

  # Create instance: trx_ctrl, and set properties
  set trx_ctrl [ create_bd_cell -type ip -vlnv unl.edu:oru:trx_ctrl:1.0 trx_ctrl ]

  # Create instance: dac1_zero, and set properties
  set dac1_zero [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 dac1_zero ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {32} \
  ] $dac1_zero


  # Create instance: one, and set properties
  set one [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 one ]
  set_property -dict [list \
    CONFIG.CONST_VAL {1} \
    CONFIG.CONST_WIDTH {1} \
  ] $one


  # Create instance: e_zero, and set properties
  set e_zero [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 e_zero ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {1} \
  ] $e_zero


  # Create instance: xfft_rx, and set properties
  set xfft_rx [ create_bd_cell -type ip -vlnv xilinx.com:ip:xfft:9.1 xfft_rx ]
  set_property -dict [list \
    CONFIG.aresetn {true} \
    CONFIG.cyclic_prefix_insertion {false} \
    CONFIG.data_format {fixed_point} \
    CONFIG.implementation_options {pipelined_streaming_io} \
    CONFIG.input_width {16} \
    CONFIG.output_ordering {natural_order} \
    CONFIG.ovflo {true} \
    CONFIG.phase_factor_width {16} \
    CONFIG.rounding_modes {convergent_rounding} \
    CONFIG.run_time_configurable_transform_length {true} \
    CONFIG.scaling_options {scaled} \
    CONFIG.throttle_scheme {nonrealtime} \
    CONFIG.transform_length {4096} \
    CONFIG.xk_index {true} \
  ] $xfft_rx


  # Create instance: xfft_rx_rs, and set properties
  set xfft_rx_rs [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_register_slice:1.1 xfft_rx_rs ]

  # Create instance: xfft_tx, and set properties
  set xfft_tx [ create_bd_cell -type ip -vlnv xilinx.com:ip:xfft:9.1 xfft_tx ]
  set_property -dict [list \
    CONFIG.aresetn {true} \
    CONFIG.cyclic_prefix_insertion {false} \
    CONFIG.data_format {fixed_point} \
    CONFIG.implementation_options {pipelined_streaming_io} \
    CONFIG.input_width {16} \
    CONFIG.output_ordering {natural_order} \
    CONFIG.ovflo {true} \
    CONFIG.phase_factor_width {16} \
    CONFIG.rounding_modes {convergent_rounding} \
    CONFIG.run_time_configurable_transform_length {true} \
    CONFIG.scaling_options {scaled} \
    CONFIG.throttle_scheme {nonrealtime} \
    CONFIG.transform_length {4096} \
    CONFIG.xk_index {true} \
  ] $xfft_tx


  # Create instance: xfft_tx_rs, and set properties
  set xfft_tx_rs [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_register_slice:1.1 xfft_tx_rs ]

  # Create instance: ref_fifo, and set properties
  set ref_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ref_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {4096} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.FIFO_MODE {2} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {3251} \
  ] $ref_fifo


  # Create instance: rxf_fifo, and set properties
  set rxf_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rxf_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.FIFO_MODE {2} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {1062} \
  ] $rxf_fifo


  # Create instance: ovf_cdc, and set properties
  set block_name cnt_gray_cdc
  set block_cell_name ovf_cdc
  if { [catch {set ovf_cdc [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ovf_cdc eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: job_cdc, and set properties
  set job_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 job_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {1024} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {504} \
  ] $job_cdc


  # Create instance: ue_jobdmx, and set properties
  set ue_jobdmx [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_jobdmx:1.2 ue_jobdmx ]

  # Create instance: ue_recmux, and set properties
  set ue_recmux [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_recmux:1.4 ue_recmux ]

  # Create instance: slotx, and set properties
  set block_name u9_slotx
  set block_cell_name slotx
  if { [catch {set slotx [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $slotx eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: rstgen, and set properties
  set block_name u9_rstgen
  set block_cell_name rstgen
  if { [catch {set rstgen [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $rstgen eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: pd_fifo, and set properties
  set pd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 pd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {48} \
  ] $pd_fifo


  # Create instance: pc_fifo, and set properties
  set pc_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 pc_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {1024} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {1008} \
  ] $pc_fifo


  # Create instance: ul_cdc, and set properties
  set ul_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ul_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {4096} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {4080} \
  ] $ul_cdc


  # Create instance: ms_fifo, and set properties
  set ms_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ms_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {48} \
  ] $ms_fifo


  # Create instance: rp_fifo, and set properties
  set rp_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rp_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {2032} \
  ] $rp_fifo


  # Create instance: lane_af, and set properties
  set lane_af [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 lane_af ]
  set_property CONFIG.NUM_PORTS {7} $lane_af


  # Create instance: ms_dw, and set properties
  set ms_dw [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_dwidth_converter:1.1 ms_dw ]
  set_property -dict [list \
    CONFIG.HAS_TKEEP {1} \
    CONFIG.HAS_TLAST {1} \
    CONFIG.HAS_TSTRB {0} \
    CONFIG.M_TDATA_NUM_BYTES {16} \
    CONFIG.S_TDATA_NUM_BYTES {8} \
  ] $ms_dw


  # Create instance: ring_cdc, and set properties
  set ring_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ring_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {1203} \
  ] $ring_cdc


  # Create instance: rp_mux, and set properties
  set block_name u9_pktmux
  set block_cell_name rp_mux
  if { [catch {set rp_mux [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $rp_mux eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: ring_bc, and set properties
  set ring_bc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_broadcaster:1.1 ring_bc ]
  set_property -dict [list \
    CONFIG.HAS_TKEEP {1} \
    CONFIG.HAS_TLAST {1} \
    CONFIG.HAS_TREADY {1} \
    CONFIG.HAS_TSTRB {1} \
    CONFIG.M00_TDATA_REMAP {tdata[63:0]} \
    CONFIG.M01_TDATA_REMAP {tdata[63:0]} \
    CONFIG.M_TDATA_NUM_BYTES {8} \
    CONFIG.M_TUSER_WIDTH {0} \
    CONFIG.NUM_MI {2} \
    CONFIG.S_TDATA_NUM_BYTES {8} \
    CONFIG.S_TUSER_WIDTH {0} \
    CONFIG.TDEST_WIDTH {0} \
    CONFIG.TID_WIDTH {0} \
  ] $ring_bc

  set_property -dict [list \
    CONFIG.HAS_TREADY.VALUE_MODE {auto} \
    CONFIG.HAS_TSTRB.VALUE_MODE {auto} \
    CONFIG.M_TUSER_WIDTH.VALUE_MODE {auto} \
    CONFIG.S_TUSER_WIDTH.VALUE_MODE {auto} \
    CONFIG.TDEST_WIDTH.VALUE_MODE {auto} \
    CONFIG.TID_WIDTH.VALUE_MODE {auto} \
  ] $ring_bc


  # Create instance: tick_cdc, and set properties
  set tick_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 tick_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {32} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {24} \
  ] $tick_cdc


  # Create instance: rec_cdc, and set properties
  set rec_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rec_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {1024} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.FIFO_MODE {2} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {1008} \
  ] $rec_cdc


  # Create instance: dmcmd, and set properties
  set block_name u9_dmcmd
  set block_cell_name dmcmd
  if { [catch {set dmcmd [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $dmcmd eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: tb_dm, and set properties
  set tb_dm [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_datamover:5.1 tb_dm ]
  set_property -dict [list \
    CONFIG.c_addr_width {40} \
    CONFIG.c_dummy {1} \
    CONFIG.c_enable_s2mm {0} \
    CONFIG.c_include_mm2s {Full} \
    CONFIG.c_include_mm2s_dre {false} \
    CONFIG.c_m_axi_mm2s_addr_width {40} \
    CONFIG.c_m_axi_mm2s_data_width {128} \
    CONFIG.c_m_axis_mm2s_tdata_width {128} \
    CONFIG.c_mm2s_btt_used {23} \
    CONFIG.c_mm2s_burst_size {64} \
  ] $tb_dm


  # Create instance: ue_rering, and set properties
  set ue_rering [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_rering:1.2 ue_rering ]

  # Create instance: ue_pdsch_rd, and set properties
  set ue_pdsch_rd [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdsch_rd:1.1 ue_pdsch_rd ]

  # Create instance: ue_chest, and set properties
  set ue_chest [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_chest:1.1 ue_chest ]

  # Create instance: du_idft4096, and set properties
  set du_idft4096 [ create_bd_cell -type ip -vlnv unl.edu:ue:du_idft4096:1.2 du_idft4096 ]

  # Create instance: ue_pdsch_eq, and set properties
  set ue_pdsch_eq [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdsch_eq:1.1 ue_pdsch_eq ]

  # Create instance: ue_pdisp, and set properties
  set ue_pdisp [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdisp:1.1 ue_pdisp ]

  # Create instance: ue_rarb, and set properties
  set ue_rarb [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_rarb:1.2 ue_rarb ]

  # Create instance: ue_cbtap, and set properties
  set ue_cbtap [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_cbtap:1.1 ue_cbtap ]

  # Create instance: ring_mem, and set properties
  set block_name u9_urampk
  set block_cell_name ring_mem
  if { [catch {set ring_mem [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ring_mem eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
    set_property -dict [list \
    CONFIG.AW {18} \
    CONFIG.ROWS {68796} \
    CONFIG.WR_REG {0} \
  ] $ring_mem


  # Create instance: ring_rd, and set properties
  set block_name u9_ringrd
  set block_cell_name ring_rd
  if { [catch {set ring_rd [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ring_rd eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: e_z8, and set properties
  set e_z8 [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 e_z8 ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {8} \
  ] $e_z8


  # Create instance: e_z29, and set properties
  set e_z29 [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 e_z29 ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {29} \
  ] $e_z29


  # Create instance: fstart, and set properties
  set block_name u9_fstart
  set block_cell_name fstart
  if { [catch {set fstart [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $fstart eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: idft_ofifo, and set properties
  set idft_ofifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 idft_ofifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {40} \
  ] $idft_ofifo


  # Create instance: chbuf_mem, and set properties
  set block_name u9_urampk
  set block_cell_name chbuf_mem
  if { [catch {set chbuf_mem [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $chbuf_mem eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
    set_property -dict [list \
    CONFIG.AW {14} \
    CONFIG.ROWS {6552} \
    CONFIG.WR_REG {2} \
  ] $chbuf_mem


  # Create instance: mrec_fifo, and set properties
  set mrec_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 mrec_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $mrec_fifo


  # Create instance: du_descr, and set properties
  set du_descr [ create_bd_cell -type ip -vlnv unl.edu:ue:du_descr:1.0 du_descr ]

  # Create instance: ue_pdsch_dec_ctl, and set properties
  set ue_pdsch_dec_ctl [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdsch_dec_ctl:1.3 ue_pdsch_dec_ctl ]

  # Create instance: du_deint, and set properties
  set du_deint [ create_bd_cell -type ip -vlnv unl.edu:ue:du_deint:1.0 du_deint ]

  # Create instance: du_harq_comb, and set properties
  set du_harq_comb [ create_bd_cell -type ip -vlnv unl.edu:ue:du_harq_comb:1.0 du_harq_comb ]

  # Create instance: du_ldpc_feed, and set properties
  set du_ldpc_feed [ create_bd_cell -type ip -vlnv unl.edu:ue:du_ldpc_feed:1.0 du_ldpc_feed ]

  # Create instance: ue_ldpc_out, and set properties
  set ue_ldpc_out [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ldpc_out:1.3 ue_ldpc_out ]

  # Create instance: ue_pdsch_ind, and set properties
  set ue_pdsch_ind [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdsch_ind:1.1 ue_pdsch_ind ]

  # Create instance: du_sbuf_rd, and set properties
  set du_sbuf_rd [ create_bd_cell -type ip -vlnv unl.edu:ue:du_sbuf_rd:1.0 du_sbuf_rd ]

  # Create instance: du_sbuf_wr, and set properties
  set du_sbuf_wr [ create_bd_cell -type ip -vlnv unl.edu:ue:du_sbuf_wr:1.0 du_sbuf_wr ]

  # Create instance: du_pl_wr, and set properties
  set du_pl_wr [ create_bd_cell -type ip -vlnv unl.edu:ue:du_pl_wr:1.1 du_pl_wr ]
  set_property CONFIG.C_M_AXI_GMEM_CACHE_VALUE {"0010"} $du_pl_wr


  # Create instance: ev_fifo, and set properties
  set ev_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ev_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {32} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {22} \
  ] $ev_fifo


  # Create instance: body_fifo, and set properties
  set body_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 body_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {54} \
  ] $body_fifo


  # Create instance: dcmd_fifo, and set properties
  set dcmd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 dcmd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {5} \
  ] $dcmd_fifo


  # Create instance: cbd_fifo, and set properties
  set cbd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 cbd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {52} \
  ] $cbd_fifo


  # Create instance: ocmd_fifo, and set properties
  set ocmd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ocmd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {5} \
  ] $ocmd_fifo


  # Create instance: rec_fifo, and set properties
  set rec_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rec_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {32} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {20} \
  ] $rec_fifo


  # Create instance: e_fifo, and set properties
  set e_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 e_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {55} \
  ] $e_fifo


  # Create instance: rdcmd_fifo, and set properties
  set rdcmd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rdcmd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {8} \
  ] $rdcmd_fifo


  # Create instance: rddata_fifo, and set properties
  set rddata_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rddata_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $rddata_fifo


  # Create instance: drain_fifo, and set properties
  set drain_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 drain_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {56} \
  ] $drain_fifo


  # Create instance: cbd2_fifo, and set properties
  set cbd2_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 cbd2_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $cbd2_fifo


  # Create instance: wrcmd_fifo, and set properties
  set wrcmd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 wrcmd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {7} \
  ] $wrcmd_fifo


  # Create instance: wrdata_fifo, and set properties
  set wrdata_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 wrdata_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {128} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {119} \
  ] $wrdata_fifo


  # Create instance: cbd3_fifo, and set properties
  set cbd3_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 cbd3_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {7} \
  ] $cbd3_fifo


  # Create instance: ctrl0_fifo, and set properties
  set ctrl0_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ctrl0_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {7} \
  ] $ctrl0_fifo


  # Create instance: ctrl1_fifo, and set properties
  set ctrl1_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ctrl1_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {7} \
  ] $ctrl1_fifo


  # Create instance: din0_fifo, and set properties
  set din0_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 din0_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {256} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {247} \
  ] $din0_fifo


  # Create instance: din1_fifo, and set properties
  set din1_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 din1_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {256} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {247} \
  ] $din1_fifo


  # Create instance: stat0_fifo, and set properties
  set stat0_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 stat0_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $stat0_fifo


  # Create instance: stat1_fifo, and set properties
  set stat1_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 stat1_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $stat1_fifo


  # Create instance: dout0_fifo, and set properties
  set dout0_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 dout0_fifo ]
  set_property CONFIG.FIFO_DEPTH {128} $dout0_fifo


  # Create instance: dout1_fifo, and set properties
  set dout1_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 dout1_fifo ]
  set_property CONFIG.FIFO_DEPTH {128} $dout1_fifo


  # Create instance: plcmd_fifo, and set properties
  set plcmd_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 plcmd_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {6} \
  ] $plcmd_fifo


  # Create instance: pldata_fifo, and set properties
  set pldata_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 pldata_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {128} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {118} \
  ] $pldata_fifo


  # Create instance: tbres_fifo, and set properties
  set tbres_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 tbres_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {6} \
  ] $tbres_fifo


  # Create instance: recout_fifo, and set properties
  set recout_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 recout_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {57} \
  ] $recout_fifo


  # Create instance: llr_fifo, and set properties
  set llr_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 llr_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $llr_fifo


  # Create instance: bjob_fifo, and set properties
  set bjob_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 bjob_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $bjob_fifo


  # Create instance: now_d8, and set properties
  set block_name u9_now
  set block_cell_name now_d8
  if { [catch {set now_d8 [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $now_d8 eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: din_af, and set properties
  set block_name u9_af2
  set block_cell_name din_af
  if { [catch {set din_af [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $din_af eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: wr_af_or, and set properties
  set block_name u9_or2
  set block_cell_name wr_af_or
  if { [catch {set wr_af_or [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $wr_af_or eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: pl_af_or, and set properties
  set block_name u9_or2
  set block_cell_name pl_af_or
  if { [catch {set pl_af_or [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $pl_af_or eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: d9_bases, and set properties
  set block_name u9_const
  set block_cell_name d9_bases
  if { [catch {set d9_bases [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $d9_bases eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: sd_fec_dec0, and set properties
  set sd_fec_dec0 [ create_bd_cell -type ip -vlnv xilinx.com:ip:sd_fec:1.1 sd_fec_dec0 ]
  set_property -dict [list \
    CONFIG.DIN_Lanes {1} \
    CONFIG.DIN_Words {16} \
    CONFIG.DIN_Words_Configuration {Fixed} \
    CONFIG.DOUT_Lanes {1} \
    CONFIG.DOUT_Words {16} \
    CONFIG.DOUT_Words_Configuration {Fixed} \
    CONFIG.LDPC_Decode {true} \
    CONFIG.Standard {5G} \
  ] $sd_fec_dec0


  # Create instance: sd_fec_dec1, and set properties
  set sd_fec_dec1 [ create_bd_cell -type ip -vlnv xilinx.com:ip:sd_fec:1.1 sd_fec_dec1 ]
  set_property -dict [list \
    CONFIG.DIN_Lanes {1} \
    CONFIG.DIN_Words {16} \
    CONFIG.DIN_Words_Configuration {Fixed} \
    CONFIG.DOUT_Lanes {1} \
    CONFIG.DOUT_Words {16} \
    CONFIG.DOUT_Words_Configuration {Fixed} \
    CONFIG.LDPC_Decode {true} \
    CONFIG.Standard {5G} \
  ] $sd_fec_dec1


  # Create instance: ue_pdcch_ctl, and set properties
  set ue_pdcch_ctl [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdcch_ctl:1.3 ue_pdcch_ctl ]

  # Create instance: ue_pdcch_est, and set properties
  set ue_pdcch_est [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdcch_est:1.0 ue_pdcch_est ]

  # Create instance: ue_pdcch_cand, and set properties
  set ue_pdcch_cand [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdcch_cand:1.0 ue_pdcch_cand ]

  # Create instance: ue_polar_sc, and set properties
  set ue_polar_sc [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_polar_sc:1.0 ue_polar_sc ]

  # Create instance: ue_polar_ctl, and set properties
  set ue_polar_ctl [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_polar_ctl:1.1 ue_polar_ctl ]

  # Create instance: ue_pdcch_cbrd, and set properties
  set ue_pdcch_cbrd [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pdcch_cbrd:1.2 ue_pdcch_cbrd ]

  # Create instance: u6_rdc, and set properties
  set u6_rdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_rdc ]
  set_property CONFIG.FIFO_DEPTH {16} $u6_rdc


  # Create instance: u6_re, and set properties
  set u6_re [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_re ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {1024} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {1000} \
  ] $u6_re


  # Create instance: u6_ecmd, and set properties
  set u6_ecmd [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_ecmd ]
  set_property CONFIG.FIFO_DEPTH {16} $u6_ecmd


  # Create instance: u6_ests, and set properties
  set u6_ests [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_ests ]
  set_property CONFIG.FIFO_DEPTH {16} $u6_ests


  # Create instance: u6_ccmd, and set properties
  set u6_ccmd [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_ccmd ]
  set_property CONFIG.FIFO_DEPTH {64} $u6_ccmd


  # Create instance: u6_llr, and set properties
  set u6_llr [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_llr ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {4096} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $u6_llr


  # Create instance: u6_d, and set properties
  set u6_d [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_d ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $u6_d


  # Create instance: u6_preq, and set properties
  set u6_preq [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_preq ]
  set_property CONFIG.FIFO_DEPTH {64} $u6_preq


  # Create instance: u6_pcfg, and set properties
  set u6_pcfg [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_pcfg ]
  set_property CONFIG.FIFO_DEPTH {16} $u6_pcfg


  # Create instance: u6_u, and set properties
  set u6_u [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_u ]
  set_property CONFIG.FIFO_DEPTH {64} $u6_u


  # Create instance: u6_res, and set properties
  set u6_res [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_res ]
  set_property CONFIG.FIFO_DEPTH {64} $u6_res


  # Create instance: u6_rec, and set properties
  set u6_rec [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_rec ]
  set_property CONFIG.FIFO_DEPTH {256} $u6_rec


  # Create instance: cb_mem, and set properties
  set block_name u9_bram32
  set block_cell_name cb_mem
  if { [catch {set cb_mem [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $cb_mem eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
    set_property -dict [list \
    CONFIG.AW {15} \
    CONFIG.DEPTH {20480} \
  ] $cb_mem


  # Create instance: cb_tmo, and set properties
  set cb_tmo [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 cb_tmo ]
  set_property -dict [list \
    CONFIG.CONST_VAL {983040} \
    CONFIG.CONST_WIDTH {20} \
  ] $cb_tmo


  # Create instance: ue_meas, and set properties
  set ue_meas [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_meas:1.1 ue_meas ]

  # Create instance: mstart, and set properties
  set block_name u9_mstart
  set block_cell_name mstart
  if { [catch {set mstart [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $mstart eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: meas_rec_fifo, and set properties
  set meas_rec_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 meas_rec_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $meas_rec_fifo


  # Create instance: lostw, and set properties
  set block_name u9_lostw
  set block_cell_name lostw
  if { [catch {set lostw [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $lostw eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: u8_mux, and set properties
  set block_name u9_pktmux
  set block_cell_name u8_mux
  if { [catch {set u8_mux [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $u8_mux eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
    set_property CONFIG.MODE {1} $u8_mux


  # Create instance: ue_ul_job, and set properties
  set ue_ul_job [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ul_job:1.4 ue_ul_job ]

  # Create instance: ue_ulsch_back, and set properties
  set ue_ulsch_back [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ulsch_back:1.0 ue_ulsch_back ]

  # Create instance: ul_fbuf, and set properties
  set ul_fbuf [ create_bd_cell -type ip -vlnv unl.edu:ue:ul_fbuf:1.2 ul_fbuf ]

  # Create instance: ue_pusch_map, and set properties
  set ue_pusch_map [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pusch_map:1.2 ue_pusch_map ]

  # Create instance: ue_pucch, and set properties
  set ue_pucch [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pucch:1.0 ue_pucch ]

  # Create instance: ue_srs, and set properties
  set ue_srs [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_srs:1.1 ue_srs ]

  # Create instance: ue_prach, and set properties
  set ue_prach [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_prach:1.1 ue_prach ]

  # Create instance: ue_ulcomp2p, and set properties
  set ue_ulcomp2p [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ulcomp2p:1.3 ue_ulcomp2p ]

  # Create instance: ue_ultime2, and set properties
  set ue_ultime2 [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ultime2:1.5 ue_ultime2 ]

  # Create instance: sd_fec_enc, and set properties
  set sd_fec_enc [ create_bd_cell -type ip -vlnv xilinx.com:ip:sd_fec:1.1 sd_fec_enc ]
  set_property -dict [list \
    CONFIG.DIN_Lanes {1} \
    CONFIG.DIN_Words {16} \
    CONFIG.DIN_Words_Configuration {Fixed} \
    CONFIG.DOUT_Lanes {1} \
    CONFIG.DOUT_Words {16} \
    CONFIG.DOUT_Words_Configuration {Fixed} \
    CONFIG.LDPC_Decode {false} \
    CONFIG.LDPC_Encode {true} \
    CONFIG.Standard {5G} \
  ] $sd_fec_enc


  # Create instance: ulfe_fifo, and set properties
  set ulfe_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulfe_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ulfe_fifo


  # Create instance: ulmp_fifo, and set properties
  set ulmp_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulmp_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ulmp_fifo


  # Create instance: ulpc_fifo, and set properties
  set ulpc_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulpc_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ulpc_fifo


  # Create instance: ulpr_fifo, and set properties
  set ulpr_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulpr_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ulpr_fifo


  # Create instance: ulsr_fifo, and set properties
  set ulsr_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulsr_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ulsr_fifo


  # Create instance: ulcc_fifo, and set properties
  set ulcc_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulcc_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ulcc_fifo


  # Create instance: ultm_fifo, and set properties
  set ultm_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ultm_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ultm_fifo


  # Create instance: par_fifo, and set properties
  set par_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 par_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $par_fifo


  # Create instance: fdesc_fifo, and set properties
  set fdesc_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fdesc_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $fdesc_fifo


  # Create instance: f_fifo, and set properties
  set f_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 f_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $f_fifo


  # Create instance: freq_fifo, and set properties
  set freq_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 freq_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $freq_fifo


  # Create instance: grid_fifo, and set properties
  set grid_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 grid_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $grid_fifo


  # Create instance: srs_fifo, and set properties
  set srs_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 srs_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {8192} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $srs_fifo


  # Create instance: pucch_fifo, and set properties
  set pucch_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 pucch_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $pucch_fifo


  # Create instance: um_fifo, and set properties
  set um_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 um_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $um_fifo


  # Create instance: ut_fifo, and set properties
  set ut_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ut_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $ut_fifo


  # Create instance: symh_fifo, and set properties
  set symh_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 symh_fifo ]
  set_property CONFIG.FIFO_DEPTH {64} $symh_fifo


  # Create instance: res_fifo, and set properties
  set res_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 res_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $res_fifo


  # Create instance: prec_fifo, and set properties
  set prec_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 prec_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $prec_fifo


  # Create instance: prb_fifo, and set properties
  set prb_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 prb_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {1024} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $prb_fifo


  # Create instance: fresp_fifo, and set properties
  set fresp_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fresp_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {8} \
  ] $fresp_fifo


  # Create instance: ulst_cdc, and set properties
  set ulst_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulst_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {48} \
  ] $ulst_cdc


  # Create instance: ue_prach_xu_mem, and set properties
  set ue_prach_xu_mem [ create_bd_cell -type ip -vlnv xilinx.com:ip:blk_mem_gen:8.4 ue_prach_xu_mem ]
  set_property -dict [list \
    CONFIG.Memory_Type {True_Dual_Port_RAM} \
    CONFIG.use_bram_block {BRAM_Controller} \
  ] $ue_prach_xu_mem


  # Create instance: ue_prach_xu_ctl, and set properties
  set ue_prach_xu_ctl [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_bram_ctrl:4.1 ue_prach_xu_ctl ]
  set_property CONFIG.SINGLE_PORT_BRAM {1} $ue_prach_xu_ctl


  # Create instance: ue_prach_ru_mem, and set properties
  set ue_prach_ru_mem [ create_bd_cell -type ip -vlnv xilinx.com:ip:blk_mem_gen:8.4 ue_prach_ru_mem ]
  set_property -dict [list \
    CONFIG.Memory_Type {True_Dual_Port_RAM} \
    CONFIG.use_bram_block {BRAM_Controller} \
  ] $ue_prach_ru_mem


  # Create instance: ue_prach_ru_ctl, and set properties
  set ue_prach_ru_ctl [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_bram_ctrl:4.1 ue_prach_ru_ctl ]
  set_property CONFIG.SINGLE_PORT_BRAM {1} $ue_prach_ru_ctl


  # Create instance: ue_srs_seq_mem, and set properties
  set ue_srs_seq_mem [ create_bd_cell -type ip -vlnv xilinx.com:ip:blk_mem_gen:8.4 ue_srs_seq_mem ]
  set_property -dict [list \
    CONFIG.Memory_Type {True_Dual_Port_RAM} \
    CONFIG.use_bram_block {BRAM_Controller} \
  ] $ue_srs_seq_mem


  # Create instance: ue_srs_seq_ctl, and set properties
  set ue_srs_seq_ctl [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_bram_ctrl:4.1 ue_srs_seq_ctl ]
  set_property CONFIG.SINGLE_PORT_BRAM {1} $ue_srs_seq_ctl


  # Create instance: ddr_clk_ibuf, and set properties
  set ddr_clk_ibuf [ create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 ddr_clk_ibuf ]
  set_property CONFIG.C_BUF_TYPE {IBUFDS} $ddr_clk_ibuf


  # Create instance: ddr_clk_bufg, and set properties
  set ddr_clk_bufg [ create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 ddr_clk_bufg ]
  set_property CONFIG.C_BUF_TYPE {BUFG} $ddr_clk_bufg


  # Create instance: ddr4_0, and set properties
  set ddr4_0 [ create_bd_cell -type ip -vlnv xilinx.com:ip:ddr4:2.2 ddr4_0 ]
  set_property -dict [list \
    CONFIG.C0.DDR4_AxiArbitrationScheme {RD_PRI_REG} \
    CONFIG.C0.DDR4_AxiDataWidth {512} \
    CONFIG.C0.DDR4_AxiNarrowBurst {false} \
    CONFIG.C0.DDR4_CasLatency {17} \
    CONFIG.C0.DDR4_CasWriteLatency {12} \
    CONFIG.C0.DDR4_ChipSelect {true} \
    CONFIG.C0.DDR4_DataMask {DM_NO_DBI} \
    CONFIG.C0.DDR4_DataWidth {64} \
    CONFIG.C0.DDR4_InputClockPeriod {4998} \
    CONFIG.C0.DDR4_Mem_Add_Map {ROW_COLUMN_BANK} \
    CONFIG.C0.DDR4_MemoryPart {MT40A1G16RC-062E} \
    CONFIG.C0.DDR4_MemoryType {Components} \
    CONFIG.C0.DDR4_OnDieTermination {RZQ/6} \
    CONFIG.C0.DDR4_Ordering {Normal} \
    CONFIG.C0.DDR4_OutputDriverImpedenceControl {RZQ/7} \
    CONFIG.C0.DDR4_TimePeriod {833} \
    CONFIG.Debug_Signal {Disable} \
    CONFIG.System_Clock {No_Buffer} \
  ] $ddr4_0


  # Create instance: ddr_rst_inv, and set properties
  set block_name u9_inv
  set block_cell_name ddr_rst_inv
  if { [catch {set ddr_rst_inv [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ddr_rst_inv eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: ddr_stat, and set properties
  set block_name u9_ddr_stat
  set block_cell_name ddr_stat
  if { [catch {set ddr_stat [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ddr_stat eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: rst_ddr4, and set properties
  set rst_ddr4 [ create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_ddr4 ]

  # Create instance: gpio_ddr, and set properties
  set gpio_ddr [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 gpio_ddr ]
  set_property -dict [list \
    CONFIG.C_ALL_INPUTS {1} \
    CONFIG.C_GPIO_WIDTH {2} \
  ] $gpio_ddr


  # Create instance: sc_ddr4, and set properties
  set sc_ddr4 [ create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc_ddr4 ]
  set_property -dict [list \
    CONFIG.NUM_CLKS {1} \
    CONFIG.NUM_MI {1} \
    CONFIG.NUM_SI {5} \
  ] $sc_ddr4


  # Create instance: cc_sbrd, and set properties
  set cc_sbrd [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_sbrd ]

  # Create instance: cc_sbwr, and set properties
  set cc_sbwr [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_sbwr ]

  # Create instance: cc_plwr, and set properties
  set cc_plwr [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_plwr ]

  # Create instance: cc_dm, and set properties
  set cc_dm [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_dm ]

  # Create instance: sc_ctrl, and set properties
  set sc_ctrl [ create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc_ctrl ]
  set_property -dict [list \
    CONFIG.NUM_CLKS {2} \
    CONFIG.NUM_MI {8} \
    CONFIG.NUM_SI {1} \
  ] $sc_ctrl


  # Create instance: cc_iq, and set properties
  set cc_iq [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_iq ]
  set_property CONFIG.PROTOCOL {AXI4LITE} $cc_iq


  # Create instance: sc_rf, and set properties
  set sc_rf [ create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc_rf ]
  set_property -dict [list \
    CONFIG.NUM_CLKS {1} \
    CONFIG.NUM_MI {13} \
    CONFIG.NUM_SI {1} \
  ] $sc_rf


  # Create instance: cc_ul, and set properties
  set cc_ul [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_ul ]
  set_property CONFIG.PROTOCOL {AXI4LITE} $cc_ul


  # Create instance: sc_ul, and set properties
  set sc_ul [ create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc_ul ]
  set_property -dict [list \
    CONFIG.NUM_CLKS {1} \
    CONFIG.NUM_MI {16} \
    CONFIG.NUM_SI {1} \
  ] $sc_ul


  # Create instance: cc_d8, and set properties
  set cc_d8 [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_d8 ]
  set_property CONFIG.PROTOCOL {AXI4LITE} $cc_d8


  # Create instance: sc_d8, and set properties
  set sc_d8 [ create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc_d8 ]
  set_property -dict [list \
    CONFIG.NUM_CLKS {1} \
    CONFIG.NUM_MI {15} \
    CONFIG.NUM_SI {1} \
  ] $sc_d8


  # Create instance: ringclr, and set properties
  set block_name u9_ringclr
  set block_cell_name ringclr
  if { [catch {set ringclr [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ringclr eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: pldone_fifo, and set properties
  set pldone_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 pldone_fifo ]
  set_property CONFIG.FIFO_DEPTH {16} $pldone_fifo


  # Create instance: dlsch_front, and set properties
  set dlsch_front [ create_bd_cell -type ip -vlnv unl.edu:ue:dlsch_front:1.1 dlsch_front ]

  # Create instance: ue_ulst_mux, and set properties
  set ue_ulst_mux [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ulst_mux:1.1 ue_ulst_mux ]

  # Create instance: crca_fifo, and set properties
  set crca_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 crca_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {32} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {24} \
    CONFIG.TDATA_NUM_BYTES {16} \
  ] $crca_fifo


  # Create instance: crcb_fifo, and set properties
  set crcb_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 crcb_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {8} \
    CONFIG.TDATA_NUM_BYTES {16} \
  ] $crcb_fifo


  # Create instance: u6_rds, and set properties
  set u6_rds [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 u6_rds ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {8} \
  ] $u6_rds


  # Create instance: jdx, and set properties
  set block_name u9_cntx
  set block_cell_name jdx
  if { [catch {set jdx [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $jdx eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: ue_fack, and set properties
  set ue_fack [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_fack:0.6 ue_fack ]

  # Create instance: ue_pucmux_d, and set properties
  set ue_pucmux_d [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pucmux_d:1.0 ue_pucmux_d ]

  # Create instance: ue_pucmux_r, and set properties
  set ue_pucmux_r [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_pucmux_r:1.0 ue_pucmux_r ]

  # Create instance: tbfork, and set properties
  set block_name u9j_tbfork
  set block_cell_name tbfork
  if { [catch {set tbfork [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $tbfork eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: uci_cdc, and set properties
  set uci_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 uci_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {48} \
  ] $uci_cdc


  # Create instance: tbev_cdc, and set properties
  set tbev_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 tbev_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {32} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {24} \
  ] $tbev_cdc


  # Create instance: fk_pc, and set properties
  set fk_pc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fk_pc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {6} \
  ] $fk_pc


  # Create instance: fk_ba, and set properties
  set fk_ba [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fk_ba ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {6} \
  ] $fk_ba


  # Create instance: fk_st, and set properties
  set fk_st [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fk_st ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {16} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.PROG_FULL_THRESH {6} \
  ] $fk_st


  # Create instance: fk_breq, and set properties
  set fk_breq [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fk_breq ]
  set_property CONFIG.FIFO_DEPTH {16} $fk_breq


  # Create instance: bre_fifo, and set properties
  set bre_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 bre_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
  ] $bre_fifo


  # Create instance: fk_af, and set properties
  set fk_af [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 fk_af ]
  set_property CONFIG.NUM_PORTS {3} $fk_af


  # Create instance: ue_ulgrant, and set properties
  set ue_ulgrant [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ulgrant:0.4 ue_ulgrant ]

  # Create instance: ue_ulstage, and set properties
  set ue_ulstage [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ulstage:0.1 ue_ulstage ]

  # Create instance: dcifork, and set properties
  set block_name dcifork
  set block_cell_name dcifork
  if { [catch {set dcifork [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $dcifork eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: now_src, and set properties
  set block_name fp_now_src
  set block_cell_name now_src
  if { [catch {set now_src [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $now_src eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: ulgrec_drop, and set properties
  set block_name ulgrec_drop
  set block_cell_name ulgrec_drop
  if { [catch {set ulgrec_drop [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ulgrec_drop eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: fork_cdc, and set properties
  set fork_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 fork_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {512} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {480} \
  ] $fork_cdc


  # Create instance: stg_cdc, and set properties
  set stg_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 stg_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {2032} \
  ] $stg_cdc


  # Create instance: ulg_cdc, and set properties
  set ulg_cdc [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ulg_cdc ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {64} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {48} \
  ] $ulg_cdc


  # Create instance: job_g, and set properties
  set job_g [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 job_g ]
  set_property CONFIG.FIFO_DEPTH {16} $job_g


  # Create instance: dir_q, and set properties
  set dir_q [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 dir_q ]
  set_property CONFIG.FIFO_DEPTH {16} $dir_q


  # Create instance: fp_cat, and set properties
  set fp_cat [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 fp_cat ]
  set_property -dict [list \
    CONFIG.IN0_WIDTH {192} \
    CONFIG.IN1_WIDTH {32} \
    CONFIG.IN2_WIDTH {32} \
    CONFIG.IN3_WIDTH {32} \
    CONFIG.IN4_WIDTH {32} \
    CONFIG.IN5_WIDTH {32} \
    CONFIG.IN6_WIDTH {32} \
    CONFIG.NUM_PORTS {7} \
  ] $fp_cat


  # Create instance: fp_zero32, and set properties
  set fp_zero32 [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 fp_zero32 ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {32} \
  ] $fp_zero32


  # Create instance: fp_xbar, and set properties
  set fp_xbar [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_crossbar:2.1 fp_xbar ]
  set_property -dict [list \
    CONFIG.M00_READ_ISSUING {4} \
    CONFIG.M00_WRITE_ISSUING {4} \
    CONFIG.NUM_MI {1} \
    CONFIG.NUM_SI {2} \
    CONFIG.S00_READ_ACCEPTANCE {2} \
    CONFIG.S00_SINGLE_THREAD {1} \
    CONFIG.S00_WRITE_ACCEPTANCE {2} \
    CONFIG.S01_READ_ACCEPTANCE {2} \
    CONFIG.S01_SINGLE_THREAD {1} \
    CONFIG.S01_WRITE_ACCEPTANCE {2} \
    CONFIG.STRATEGY {2} \
  ] $fp_xbar


  # Create instance: cc_fp, and set properties
  set cc_fp [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter:2.1 cc_fp ]

  # Create instance: ue_ringw, and set properties
  set ue_ringw [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ringw:1.0 ue_ringw ]

  # Create instance: ue_ringr, and set properties
  set ue_ringr [ create_bd_cell -type ip -vlnv unl.edu:ue:ue_ringr:1.0 ue_ringr ]

  # Create instance: ring_tcnt, and set properties
  set block_name ring_tcnt
  set block_cell_name ring_tcnt
  if { [catch {set ring_tcnt [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $ring_tcnt eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: slot_strobe, and set properties
  set block_name slot_strobe
  set block_cell_name slot_strobe
  if { [catch {set slot_strobe [create_bd_cell -type module -reference $block_name $block_cell_name] } errmsg] } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2095 -severity "ERROR" "Unable to add referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   } elseif { $slot_strobe eq "" } {
     catch {common::send_gid_msg -ssname BD::TCL -id 2096 -severity "ERROR" "Unable to referenced block <$block_name>. Please add the files for ${block_name}'s definition into the project."}
     return 1
   }
  
  # Create instance: ring_tx_fifo, and set properties
  set ring_tx_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ring_tx_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.FIFO_MODE {2} \
    CONFIG.HAS_RD_DATA_COUNT {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
  ] $ring_tx_fifo


  # Create instance: ring_rx_fifo, and set properties
  set ring_rx_fifo [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 ring_rx_fifo ]
  set_property -dict [list \
    CONFIG.FIFO_DEPTH {2048} \
    CONFIG.FIFO_MEMORY_TYPE {block} \
    CONFIG.FIFO_MODE {2} \
    CONFIG.HAS_PROG_FULL {1} \
    CONFIG.IS_ACLK_ASYNC {1} \
    CONFIG.PROG_FULL_THRESH {1520} \
  ] $ring_rx_fifo


  # Create instance: sc_hp, and set properties
  set sc_hp [ create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc_hp ]
  set_property -dict [list \
    CONFIG.NUM_MI {1} \
    CONFIG.NUM_SI {2} \
  ] $sc_hp


  # Create instance: irq_cat, and set properties
  set irq_cat [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 irq_cat ]
  set_property CONFIG.NUM_PORTS {3} $irq_cat


  # Create instance: drop_cat, and set properties
  set drop_cat [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 drop_cat ]
  set_property -dict [list \
    CONFIG.IN0_WIDTH {16} \
    CONFIG.IN1_WIDTH {16} \
    CONFIG.NUM_PORTS {2} \
  ] $drop_cat


  # Create instance: rtf_cnt, and set properties
  set rtf_cnt [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlslice:1.0 rtf_cnt ]
  set_property -dict [list \
    CONFIG.DIN_FROM {15} \
    CONFIG.DIN_TO {0} \
    CONFIG.DIN_WIDTH {32} \
  ] $rtf_cnt


  # Create instance: ring_z, and set properties
  set ring_z [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 ring_z ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {1} \
  ] $ring_z


  # Create instance: ring_z16, and set properties
  set ring_z16 [ create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 ring_z16 ]
  set_property -dict [list \
    CONFIG.CONST_VAL {0} \
    CONFIG.CONST_WIDTH {16} \
  ] $ring_z16


  # Create instance: rst_ring, and set properties
  set rst_ring [ create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_ring ]

  # Create instance: rs_rw_ctl, and set properties
  set rs_rw_ctl [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_register_slice:2.1 rs_rw_ctl ]
  set_property -dict [list \
    CONFIG.PROTOCOL {AXI4LITE} \
    CONFIG.REG_AR {7} \
    CONFIG.REG_AW {7} \
    CONFIG.REG_B {7} \
    CONFIG.REG_R {7} \
    CONFIG.REG_W {7} \
  ] $rs_rw_ctl


  # Create instance: rs_rr_ctl, and set properties
  set rs_rr_ctl [ create_bd_cell -type ip -vlnv xilinx.com:ip:axi_register_slice:2.1 rs_rr_ctl ]
  set_property -dict [list \
    CONFIG.PROTOCOL {AXI4LITE} \
    CONFIG.REG_AR {7} \
    CONFIG.REG_AW {7} \
    CONFIG.REG_B {7} \
    CONFIG.REG_R {7} \
    CONFIG.REG_W {7} \
  ] $rs_rr_ctl


  # Create instance: rs_tx_ring, and set properties
  set rs_tx_ring [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_register_slice:1.1 rs_tx_ring ]
  set_property CONFIG.REG_CONFIG {8} $rs_tx_ring


  # Create instance: rs_rx_ring, and set properties
  set rs_rx_ring [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_register_slice:1.1 rs_rx_ring ]
  set_property CONFIG.REG_CONFIG {8} $rs_rx_ring


  # Create instance: rs_tx_rf, and set properties
  set rs_tx_rf [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_register_slice:1.1 rs_tx_rf ]
  set_property CONFIG.REG_CONFIG {8} $rs_tx_rf


  # Create instance: rs_rx_rf, and set properties
  set rs_rx_rf [ create_bd_cell -type ip -vlnv xilinx.com:ip:axis_register_slice:1.1 rs_rx_rf ]
  set_property CONFIG.REG_CONFIG {8} $rs_rx_rf


  # Create interface connections
  connect_bd_intf_net -intf_net adc2_clk_0_1 [get_bd_intf_ports adc2_clk] [get_bd_intf_pins usp_rf_data_converter/adc2_clk]
  connect_bd_intf_net -intf_net bjob_fifo_M_AXIS [get_bd_intf_pins bjob_fifo/M_AXIS] [get_bd_intf_pins ue_pdsch_dec_ctl/job_in]
  connect_bd_intf_net -intf_net body_fifo_M_AXIS [get_bd_intf_pins body_fifo/M_AXIS] [get_bd_intf_pins du_deint/body_in]
  connect_bd_intf_net -intf_net bre_fifo_M_AXIS [get_bd_intf_pins bre_fifo/M_AXIS] [get_bd_intf_pins ue_ulcomp2p/bre]
  connect_bd_intf_net -intf_net cbd2_fifo_M_AXIS [get_bd_intf_pins cbd2_fifo/M_AXIS] [get_bd_intf_pins du_ldpc_feed/cbd_in]
  connect_bd_intf_net -intf_net cbd3_fifo_M_AXIS [get_bd_intf_pins cbd3_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/cbd_in]
  connect_bd_intf_net -intf_net cbd_fifo_M_AXIS [get_bd_intf_pins cbd_fifo/M_AXIS] [get_bd_intf_pins du_harq_comb/cbd_in]
  connect_bd_intf_net -intf_net cc_d8_M_AXI [get_bd_intf_pins cc_d8/M_AXI] [get_bd_intf_pins sc_d8/S00_AXI]
  connect_bd_intf_net -intf_net cc_dm_M_AXI [get_bd_intf_pins cc_dm/M_AXI] [get_bd_intf_pins sc_ddr4/S03_AXI]
  connect_bd_intf_net -intf_net cc_fp_M_AXI [get_bd_intf_pins cc_fp/M_AXI] [get_bd_intf_pins sc_ddr4/S04_AXI]
  connect_bd_intf_net -intf_net cc_iq_M_AXI [get_bd_intf_pins cc_iq/M_AXI] [get_bd_intf_pins sc_rf/S00_AXI]
  connect_bd_intf_net -intf_net cc_plwr_M_AXI [get_bd_intf_pins cc_plwr/M_AXI] [get_bd_intf_pins sc_ddr4/S02_AXI]
  connect_bd_intf_net -intf_net cc_sbrd_M_AXI [get_bd_intf_pins cc_sbrd/M_AXI] [get_bd_intf_pins sc_ddr4/S00_AXI]
  connect_bd_intf_net -intf_net cc_sbwr_M_AXI [get_bd_intf_pins cc_sbwr/M_AXI] [get_bd_intf_pins sc_ddr4/S01_AXI]
  connect_bd_intf_net -intf_net cc_ul_M_AXI [get_bd_intf_pins cc_ul/M_AXI] [get_bd_intf_pins sc_ul/S00_AXI]
  connect_bd_intf_net -intf_net crca_fifo_M_AXIS [get_bd_intf_pins crca_fifo/M_AXIS] [get_bd_intf_pins ue_ulst_mux/ca]
  connect_bd_intf_net -intf_net crcb_fifo_M_AXIS [get_bd_intf_pins crcb_fifo/M_AXIS] [get_bd_intf_pins ue_ulst_mux/cb]
  connect_bd_intf_net -intf_net ctrl0_fifo_M_AXIS [get_bd_intf_pins ctrl0_fifo/M_AXIS] [get_bd_intf_pins sd_fec_dec0/S_AXIS_CTRL]
  connect_bd_intf_net -intf_net ctrl1_fifo_M_AXIS [get_bd_intf_pins ctrl1_fifo/M_AXIS] [get_bd_intf_pins sd_fec_dec1/S_AXIS_CTRL]
  connect_bd_intf_net -intf_net dac2_clk_0_1 [get_bd_intf_ports dac2_clk] [get_bd_intf_pins usp_rf_data_converter/dac2_clk]
  connect_bd_intf_net -intf_net dcifork_f [get_bd_intf_pins dcifork/f] [get_bd_intf_pins fork_cdc/S_AXIS]
  connect_bd_intf_net -intf_net dcifork_m [get_bd_intf_pins dcifork/m] [get_bd_intf_pins u6_rec/S_AXIS]
  connect_bd_intf_net -intf_net dcmd_fifo_M_AXIS [get_bd_intf_pins dcmd_fifo/M_AXIS] [get_bd_intf_pins du_deint/dcmd]
  connect_bd_intf_net -intf_net ddr4_0_C0_DDR4 [get_bd_intf_pins ddr4_0/C0_DDR4] [get_bd_intf_ports c0_ddr4]
  connect_bd_intf_net -intf_net din0_fifo_M_AXIS [get_bd_intf_pins din0_fifo/M_AXIS] [get_bd_intf_pins sd_fec_dec0/S_AXIS_DIN]
  connect_bd_intf_net -intf_net din1_fifo_M_AXIS [get_bd_intf_pins din1_fifo/M_AXIS] [get_bd_intf_pins sd_fec_dec1/S_AXIS_DIN]
  connect_bd_intf_net -intf_net dir_q_M_AXIS [get_bd_intf_pins dir_q/M_AXIS] [get_bd_intf_pins ue_ulgrant/dir]
  connect_bd_intf_net -intf_net dlsch_front_ctrl [get_bd_intf_pins sd_fec_enc/S_AXIS_CTRL] [get_bd_intf_pins dlsch_front/ctrl]
  connect_bd_intf_net -intf_net dlsch_front_desc [get_bd_intf_pins fdesc_fifo/S_AXIS] [get_bd_intf_pins dlsch_front/desc]
  connect_bd_intf_net -intf_net dlsch_front_din [get_bd_intf_pins sd_fec_enc/S_AXIS_DIN] [get_bd_intf_pins dlsch_front/din]
  connect_bd_intf_net -intf_net dlsch_front_par [get_bd_intf_pins par_fifo/S_AXIS] [get_bd_intf_pins dlsch_front/par]
  connect_bd_intf_net -intf_net dmcmd_m_cmd [get_bd_intf_pins dmcmd/m_cmd] [get_bd_intf_pins tb_dm/S_AXIS_MM2S_CMD]
  connect_bd_intf_net -intf_net dout0_fifo_M_AXIS [get_bd_intf_pins dout0_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/dout_0]
  connect_bd_intf_net -intf_net dout1_fifo_M_AXIS [get_bd_intf_pins dout1_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/dout_1]
  connect_bd_intf_net -intf_net drain_fifo_M_AXIS [get_bd_intf_pins drain_fifo/M_AXIS] [get_bd_intf_pins du_ldpc_feed/drain_in]
  connect_bd_intf_net -intf_net du_deint_e_out [get_bd_intf_pins du_deint/e_out] [get_bd_intf_pins e_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_descr_body_out [get_bd_intf_pins du_descr/body_out] [get_bd_intf_pins body_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_descr_ev_out [get_bd_intf_pins du_descr/ev_out] [get_bd_intf_pins ev_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_harq_comb_cbd_out [get_bd_intf_pins du_harq_comb/cbd_out] [get_bd_intf_pins cbd2_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_harq_comb_drain_out [get_bd_intf_pins du_harq_comb/drain_out] [get_bd_intf_pins drain_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_harq_comb_rd_cmd [get_bd_intf_pins du_harq_comb/rd_cmd] [get_bd_intf_pins rdcmd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_idft4096_out_r [get_bd_intf_pins du_idft4096/out_r] [get_bd_intf_pins idft_ofifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_cbd_out [get_bd_intf_pins du_ldpc_feed/cbd_out] [get_bd_intf_pins cbd3_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_ctrl_0 [get_bd_intf_pins du_ldpc_feed/ctrl_0] [get_bd_intf_pins ctrl0_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_ctrl_1 [get_bd_intf_pins du_ldpc_feed/ctrl_1] [get_bd_intf_pins ctrl1_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_din_0 [get_bd_intf_pins du_ldpc_feed/din_0] [get_bd_intf_pins din0_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_din_1 [get_bd_intf_pins du_ldpc_feed/din_1] [get_bd_intf_pins din1_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_wr_cmd [get_bd_intf_pins du_ldpc_feed/wr_cmd] [get_bd_intf_pins wrcmd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_ldpc_feed_wr_data [get_bd_intf_pins du_ldpc_feed/wr_data] [get_bd_intf_pins wrdata_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_pl_wr_done [get_bd_intf_pins du_pl_wr/done] [get_bd_intf_pins pldone_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_pl_wr_m_axi_gmem [get_bd_intf_pins du_pl_wr/m_axi_gmem] [get_bd_intf_pins cc_plwr/S_AXI]
  connect_bd_intf_net -intf_net du_sbuf_rd_data [get_bd_intf_pins du_sbuf_rd/data] [get_bd_intf_pins rddata_fifo/S_AXIS]
  connect_bd_intf_net -intf_net du_sbuf_rd_m_axi_gmem [get_bd_intf_pins du_sbuf_rd/m_axi_gmem] [get_bd_intf_pins cc_sbrd/S_AXI]
  connect_bd_intf_net -intf_net du_sbuf_wr_m_axi_gmem [get_bd_intf_pins du_sbuf_wr/m_axi_gmem] [get_bd_intf_pins cc_sbwr/S_AXI]
  connect_bd_intf_net -intf_net e_fifo_M_AXIS [get_bd_intf_pins e_fifo/M_AXIS] [get_bd_intf_pins du_harq_comb/e_in]
  connect_bd_intf_net -intf_net ev_fifo_M_AXIS [get_bd_intf_pins ev_fifo/M_AXIS] [get_bd_intf_pins ue_pdsch_dec_ctl/ev_in]
  connect_bd_intf_net -intf_net f_fifo_M_AXIS [get_bd_intf_pins f_fifo/M_AXIS] [get_bd_intf_pins ul_fbuf/f]
  connect_bd_intf_net -intf_net fdesc_fifo_M_AXIS [get_bd_intf_pins fdesc_fifo/M_AXIS] [get_bd_intf_pins ul_fbuf/desc]
  connect_bd_intf_net -intf_net fk_ba_M_AXIS [get_bd_intf_pins fk_ba/M_AXIS] [get_bd_intf_pins ue_ulcomp2p/ba]
  connect_bd_intf_net -intf_net fk_breq_M_AXIS [get_bd_intf_pins fk_breq/M_AXIS] [get_bd_intf_pins ue_fack/breq]
  connect_bd_intf_net -intf_net fk_pc_M_AXIS [get_bd_intf_pins fk_pc/M_AXIS] [get_bd_intf_pins ue_pucmux_d/pc_b]
  connect_bd_intf_net -intf_net fk_st_M_AXIS [get_bd_intf_pins fk_st/M_AXIS] [get_bd_intf_pins ue_ulst_mux/fk]
  connect_bd_intf_net -intf_net fork_cdc_M_AXIS [get_bd_intf_pins fork_cdc/M_AXIS] [get_bd_intf_pins ue_ulgrant/fork_r]
  connect_bd_intf_net -intf_net fp_xbar_M00_AXI [get_bd_intf_pins fp_xbar/M00_AXI] [get_bd_intf_pins cc_fp/S_AXI]
  connect_bd_intf_net -intf_net freq_fifo_M_AXIS [get_bd_intf_pins freq_fifo/M_AXIS] [get_bd_intf_pins ul_fbuf/req]
  connect_bd_intf_net -intf_net fresp_fifo_M_AXIS [get_bd_intf_pins fresp_fifo/M_AXIS] [get_bd_intf_pins ue_pusch_map/fin]
  connect_bd_intf_net -intf_net fstart_m_p1 [get_bd_intf_pins fstart/m_p1] [get_bd_intf_pins ue_chest/p1]
  connect_bd_intf_net -intf_net fstart_m_p2 [get_bd_intf_pins fstart/m_p2] [get_bd_intf_pins ue_pdsch_eq/p2]
  connect_bd_intf_net -intf_net grid_fifo_M_AXIS [get_bd_intf_pins grid_fifo/M_AXIS] [get_bd_intf_pins ue_ulcomp2p/grid]
  connect_bd_intf_net -intf_net idft_ofifo_M_AXIS [get_bd_intf_pins idft_ofifo/M_AXIS] [get_bd_intf_pins ue_chest/idft_out]
  connect_bd_intf_net -intf_net job_cdc_M_AXIS [get_bd_intf_pins job_cdc/M_AXIS] [get_bd_intf_pins ue_jobdmx/in_r]
  connect_bd_intf_net -intf_net job_g_M_AXIS [get_bd_intf_pins job_g/M_AXIS] [get_bd_intf_pins ue_ul_job/g]
  connect_bd_intf_net -intf_net llr_fifo_M_AXIS [get_bd_intf_pins llr_fifo/M_AXIS] [get_bd_intf_pins du_descr/llr_in]
  connect_bd_intf_net -intf_net lostw_m_rec [get_bd_intf_pins lostw/m_rec] [get_bd_intf_pins u8_mux/s_b]
  connect_bd_intf_net -intf_net meas_rec_fifo_M_AXIS [get_bd_intf_pins meas_rec_fifo/M_AXIS] [get_bd_intf_pins u8_mux/s_a]
  connect_bd_intf_net -intf_net mrec_fifo_M_AXIS [get_bd_intf_pins mrec_fifo/M_AXIS] [get_bd_intf_pins ue_pdsch_ind/meas_in]
  connect_bd_intf_net -intf_net ms_dw_M_AXIS [get_bd_intf_pins ms_dw/M_AXIS] [get_bd_intf_pins ue_rarb/m_job]
  connect_bd_intf_net -intf_net ms_fifo_M_AXIS [get_bd_intf_pins ms_fifo/M_AXIS] [get_bd_intf_pins ms_dw/S_AXIS]
  connect_bd_intf_net -intf_net ocmd_fifo_M_AXIS [get_bd_intf_pins ocmd_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/ocmd]
  connect_bd_intf_net -intf_net par_fifo_M_AXIS [get_bd_intf_pins par_fifo/M_AXIS] [get_bd_intf_pins ue_ulsch_back/par]
  connect_bd_intf_net -intf_net pc_fifo_M_AXIS [get_bd_intf_pins pc_fifo/M_AXIS] [get_bd_intf_pins ue_pdcch_ctl/job_in]
  connect_bd_intf_net -intf_net pd_fifo_M_AXIS [get_bd_intf_pins pd_fifo/M_AXIS] [get_bd_intf_pins ue_pdisp/job_in]
  connect_bd_intf_net -intf_net pl_clk_1 [get_bd_intf_ports pl_clk] [get_bd_intf_pins ibufds_pl_clk/CLK_IN_D]
  connect_bd_intf_net -intf_net pl_sysref_1 [get_bd_intf_ports pl_sysref] [get_bd_intf_pins ibufds_pl_sysref/CLK_IN_D]
  connect_bd_intf_net -intf_net plcmd_fifo_M_AXIS [get_bd_intf_pins plcmd_fifo/M_AXIS] [get_bd_intf_pins du_pl_wr/cmd]
  connect_bd_intf_net -intf_net pldata_fifo_M_AXIS [get_bd_intf_pins pldata_fifo/M_AXIS] [get_bd_intf_pins du_pl_wr/data]
  connect_bd_intf_net -intf_net pldone_fifo_M_AXIS [get_bd_intf_pins pldone_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/pl_done]
  connect_bd_intf_net -intf_net prb_fifo_M_AXIS [get_bd_intf_pins prb_fifo/M_AXIS] [get_bd_intf_pins ue_prtx/prbins]
  connect_bd_intf_net -intf_net prec_fifo_M_AXIS [get_bd_intf_pins prec_fifo/M_AXIS] [get_bd_intf_pins ue_prtx/prec]
  connect_bd_intf_net -intf_net pucch_fifo_M_AXIS [get_bd_intf_pins pucch_fifo/M_AXIS] [get_bd_intf_pins ue_ulcomp2p/pucch]
  connect_bd_intf_net -intf_net rdcmd_fifo_M_AXIS [get_bd_intf_pins rdcmd_fifo/M_AXIS] [get_bd_intf_pins du_sbuf_rd/cmd]
  connect_bd_intf_net -intf_net rddata_fifo_M_AXIS [get_bd_intf_pins rddata_fifo/M_AXIS] [get_bd_intf_pins du_harq_comb/rd_data]
  connect_bd_intf_net -intf_net rec_cdc_M_AXIS [get_bd_intf_pins rec_cdc/M_AXIS] [get_bd_intf_pins ue_txmux/rec]
  connect_bd_intf_net -intf_net rec_fifo_M_AXIS [get_bd_intf_pins rec_fifo/M_AXIS] [get_bd_intf_pins ue_pdsch_ind/rec_in]
  connect_bd_intf_net -intf_net recout_fifo_M_AXIS [get_bd_intf_pins recout_fifo/M_AXIS] [get_bd_intf_pins ue_recmux/u5]
  connect_bd_intf_net -intf_net ref_fifo_M_AXIS [get_bd_intf_pins ref_fifo/M_AXIS] [get_bd_intf_pins ue_txmux/ref_r]
  connect_bd_intf_net -intf_net res_fifo_M_AXIS [get_bd_intf_pins res_fifo/M_AXIS] [get_bd_intf_pins ue_ulsrc/res]
  connect_bd_intf_net -intf_net ring_bc_M00_AXIS [get_bd_intf_pins ring_bc/M00_AXIS] [get_bd_intf_pins ue_rering/pk_in]
  connect_bd_intf_net -intf_net ring_bc_M01_AXIS [get_bd_intf_pins ring_bc/M01_AXIS] [get_bd_intf_pins ue_cbtap/pk_in]
  connect_bd_intf_net -intf_net ring_cdc_M_AXIS [get_bd_intf_pins ring_cdc/M_AXIS] [get_bd_intf_pins rp_mux/s_a]
  connect_bd_intf_net -intf_net ring_rx_fifo_M_AXIS [get_bd_intf_pins ring_rx_fifo/M_AXIS] [get_bd_intf_pins rs_rx_rf/S_AXIS]
  connect_bd_intf_net -intf_net ring_tx_fifo_M_AXIS [get_bd_intf_pins ring_tx_fifo/M_AXIS] [get_bd_intf_pins rs_tx_ring/S_AXIS]
  connect_bd_intf_net -intf_net rp_fifo_M_AXIS [get_bd_intf_pins rp_fifo/M_AXIS] [get_bd_intf_pins rp_mux/s_b]
  connect_bd_intf_net -intf_net rp_mux_m [get_bd_intf_pins rp_mux/m] [get_bd_intf_pins ring_bc/S_AXIS]
  connect_bd_intf_net -intf_net rs_rr_ctl_M_AXI [get_bd_intf_pins rs_rr_ctl/M_AXI] [get_bd_intf_pins ue_ringr/s_axi_ctrl]
  connect_bd_intf_net -intf_net rs_rw_ctl_M_AXI [get_bd_intf_pins rs_rw_ctl/M_AXI] [get_bd_intf_pins ue_ringw/s_axi_ctrl]
  connect_bd_intf_net -intf_net rs_rx_rf_M_AXIS [get_bd_intf_pins rs_rx_rf/M_AXIS] [get_bd_intf_pins ue_rxp/in_r]
  connect_bd_intf_net -intf_net rs_rx_ring_M_AXIS [get_bd_intf_pins rs_rx_ring/M_AXIS] [get_bd_intf_pins ring_rx_fifo/S_AXIS]
  connect_bd_intf_net -intf_net rs_tx_rf_M_AXIS [get_bd_intf_pins rs_tx_rf/M_AXIS] [get_bd_intf_pins ring_tx_fifo/S_AXIS]
  connect_bd_intf_net -intf_net rs_tx_ring_M_AXIS [get_bd_intf_pins rs_tx_ring/M_AXIS] [get_bd_intf_pins ue_ringw/in_r]
  connect_bd_intf_net -intf_net rxf_fifo_M_AXIS [get_bd_intf_pins rxf_fifo/M_AXIS] [get_bd_intf_pins ue_txmux/rxf]
  connect_bd_intf_net -intf_net sc_ctrl_M00_AXI [get_bd_intf_pins sc_ctrl/M00_AXI] [get_bd_intf_pins usp_rf_data_converter/s_axi]
  connect_bd_intf_net -intf_net sc_ctrl_M01_AXI [get_bd_intf_pins sc_ctrl/M01_AXI] [get_bd_intf_pins cc_iq/S_AXI]
  connect_bd_intf_net -intf_net sc_ctrl_M02_AXI [get_bd_intf_pins sc_ctrl/M02_AXI] [get_bd_intf_pins rf_clk_ctrl/S_AXI]
  connect_bd_intf_net -intf_net sc_ctrl_M03_AXI [get_bd_intf_pins sc_ctrl/M03_AXI] [get_bd_intf_pins rs_rw_ctl/S_AXI]
  connect_bd_intf_net -intf_net sc_ctrl_M04_AXI [get_bd_intf_pins sc_ctrl/M04_AXI] [get_bd_intf_pins rs_rr_ctl/S_AXI]
  connect_bd_intf_net -intf_net sc_ctrl_M05_AXI [get_bd_intf_pins sc_ctrl/M05_AXI] [get_bd_intf_pins cc_ul/S_AXI]
  connect_bd_intf_net -intf_net sc_ctrl_M06_AXI [get_bd_intf_pins sc_ctrl/M06_AXI] [get_bd_intf_pins cc_d8/S_AXI]
  connect_bd_intf_net -intf_net sc_ctrl_M07_AXI [get_bd_intf_pins sc_ctrl/M07_AXI] [get_bd_intf_pins gpio_ddr/S_AXI]
  connect_bd_intf_net -intf_net sc_d8_M00_AXI [get_bd_intf_pins sc_d8/M00_AXI] [get_bd_intf_pins ue_jobdmx/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M01_AXI [get_bd_intf_pins sc_d8/M01_AXI] [get_bd_intf_pins ue_recmux/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M02_AXI [get_bd_intf_pins sc_d8/M02_AXI] [get_bd_intf_pins ue_rarb/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M03_AXI [get_bd_intf_pins sc_d8/M03_AXI] [get_bd_intf_pins ue_pdisp/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M04_AXI [get_bd_intf_pins sc_d8/M04_AXI] [get_bd_intf_pins ue_rering/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M05_AXI [get_bd_intf_pins sc_d8/M05_AXI] [get_bd_intf_pins du_idft4096/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M06_AXI [get_bd_intf_pins sc_d8/M06_AXI] [get_bd_intf_pins du_descr/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M07_AXI [get_bd_intf_pins sc_d8/M07_AXI] [get_bd_intf_pins du_deint/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M08_AXI [get_bd_intf_pins sc_d8/M08_AXI] [get_bd_intf_pins du_harq_comb/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M09_AXI [get_bd_intf_pins sc_d8/M09_AXI] [get_bd_intf_pins du_ldpc_feed/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M10_AXI [get_bd_intf_pins sc_d8/M10_AXI] [get_bd_intf_pins ue_ldpc_out/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M11_AXI [get_bd_intf_pins sc_d8/M11_AXI] [get_bd_intf_pins ue_pdsch_dec_ctl/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M12_AXI [get_bd_intf_pins sc_d8/M12_AXI] [get_bd_intf_pins ue_pdsch_ind/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_d8_M13_AXI [get_bd_intf_pins sc_d8/M13_AXI] [get_bd_intf_pins sd_fec_dec0/S_AXI]
  connect_bd_intf_net -intf_net sc_d8_M14_AXI [get_bd_intf_pins sc_d8/M14_AXI] [get_bd_intf_pins sd_fec_dec1/S_AXI]
  connect_bd_intf_net -intf_net sc_ddr4_M00_AXI [get_bd_intf_pins sc_ddr4/M00_AXI] [get_bd_intf_pins ddr4_0/C0_DDR4_S_AXI]
  connect_bd_intf_net -intf_net sc_hp_M00_AXI [get_bd_intf_pins sc_hp/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e/S_AXI_HP0_FPD]
  connect_bd_intf_net -intf_net sc_rf_M00_AXI [get_bd_intf_pins sc_rf/M00_AXI] [get_bd_intf_pins ue_time/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M01_AXI [get_bd_intf_pins sc_rf/M01_AXI] [get_bd_intf_pins ue_rxp/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M02_AXI [get_bd_intf_pins sc_rf/M02_AXI] [get_bd_intf_pins ue_txs/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M03_AXI [get_bd_intf_pins sc_rf/M03_AXI] [get_bd_intf_pins ue_rxpk/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M04_AXI [get_bd_intf_pins sc_rf/M04_AXI] [get_bd_intf_pins ue_txmux/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M05_AXI [get_bd_intf_pins sc_rf/M05_AXI] [get_bd_intf_pins trx_ctrl/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M06_AXI [get_bd_intf_pins sc_rf/M06_AXI] [get_bd_intf_pins ue_fft/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M07_AXI [get_bd_intf_pins sc_rf/M07_AXI] [get_bd_intf_pins ue_ifft/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M08_AXI [get_bd_intf_pins sc_rf/M08_AXI] [get_bd_intf_pins ue_refork/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M09_AXI [get_bd_intf_pins sc_rf/M09_AXI] [get_bd_intf_pins ue_ulst_mux/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M10_AXI [get_bd_intf_pins sc_rf/M10_AXI] [get_bd_intf_pins ue_fack/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M11_AXI [get_bd_intf_pins sc_rf/M11_AXI] [get_bd_intf_pins ue_ulgrant/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_rf_M12_AXI [get_bd_intf_pins sc_rf/M12_AXI] [get_bd_intf_pins ue_ulstage/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M00_AXI [get_bd_intf_pins sc_ul/M00_AXI] [get_bd_intf_pins ue_ul_job/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M01_AXI [get_bd_intf_pins sc_ul/M01_AXI] [get_bd_intf_pins dlsch_front/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M02_AXI [get_bd_intf_pins sc_ul/M02_AXI] [get_bd_intf_pins sd_fec_enc/S_AXI]
  connect_bd_intf_net -intf_net sc_ul_M03_AXI [get_bd_intf_pins sc_ul/M03_AXI] [get_bd_intf_pins ue_ulsch_back/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M04_AXI [get_bd_intf_pins sc_ul/M04_AXI] [get_bd_intf_pins ul_fbuf/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M05_AXI [get_bd_intf_pins sc_ul/M05_AXI] [get_bd_intf_pins ue_pusch_map/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M06_AXI [get_bd_intf_pins sc_ul/M06_AXI] [get_bd_intf_pins ue_pucch/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M07_AXI [get_bd_intf_pins sc_ul/M07_AXI] [get_bd_intf_pins ue_srs/s_axi_control]
  connect_bd_intf_net -intf_net sc_ul_M08_AXI [get_bd_intf_pins sc_ul/M08_AXI] [get_bd_intf_pins ue_prach/s_axi_control]
  connect_bd_intf_net -intf_net sc_ul_M09_AXI [get_bd_intf_pins sc_ul/M09_AXI] [get_bd_intf_pins ue_ulcomp2p/s_axi_control]
  connect_bd_intf_net -intf_net sc_ul_M10_AXI [get_bd_intf_pins sc_ul/M10_AXI] [get_bd_intf_pins ue_ultime2/s_axi_control]
  connect_bd_intf_net -intf_net sc_ul_M11_AXI [get_bd_intf_pins sc_ul/M11_AXI] [get_bd_intf_pins ue_ulsrc/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M12_AXI [get_bd_intf_pins sc_ul/M12_AXI] [get_bd_intf_pins ue_prtx/s_axi_ctrl]
  connect_bd_intf_net -intf_net sc_ul_M13_AXI [get_bd_intf_pins sc_ul/M13_AXI] [get_bd_intf_pins ue_prach_xu_ctl/S_AXI]
  connect_bd_intf_net -intf_net sc_ul_M14_AXI [get_bd_intf_pins sc_ul/M14_AXI] [get_bd_intf_pins ue_prach_ru_ctl/S_AXI]
  connect_bd_intf_net -intf_net sc_ul_M15_AXI [get_bd_intf_pins sc_ul/M15_AXI] [get_bd_intf_pins ue_srs_seq_ctl/S_AXI]
  connect_bd_intf_net -intf_net sd_fec_dec0_M_AXIS_DOUT [get_bd_intf_pins sd_fec_dec0/M_AXIS_DOUT] [get_bd_intf_pins dout0_fifo/S_AXIS]
  connect_bd_intf_net -intf_net sd_fec_dec0_M_AXIS_STATUS [get_bd_intf_pins sd_fec_dec0/M_AXIS_STATUS] [get_bd_intf_pins stat0_fifo/S_AXIS]
  connect_bd_intf_net -intf_net sd_fec_dec1_M_AXIS_DOUT [get_bd_intf_pins sd_fec_dec1/M_AXIS_DOUT] [get_bd_intf_pins dout1_fifo/S_AXIS]
  connect_bd_intf_net -intf_net sd_fec_dec1_M_AXIS_STATUS [get_bd_intf_pins sd_fec_dec1/M_AXIS_STATUS] [get_bd_intf_pins stat1_fifo/S_AXIS]
  connect_bd_intf_net -intf_net sd_fec_enc_M_AXIS_DOUT [get_bd_intf_pins sd_fec_enc/M_AXIS_DOUT] [get_bd_intf_pins ue_ulsch_back/dout]
  connect_bd_intf_net -intf_net sd_fec_enc_M_AXIS_STATUS [get_bd_intf_pins sd_fec_enc/M_AXIS_STATUS] [get_bd_intf_pins ue_ulsch_back/status]
  connect_bd_intf_net -intf_net srs_fifo_M_AXIS [get_bd_intf_pins srs_fifo/M_AXIS] [get_bd_intf_pins ue_ulcomp2p/srs]
  connect_bd_intf_net -intf_net stat0_fifo_M_AXIS [get_bd_intf_pins stat0_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/status_0]
  connect_bd_intf_net -intf_net stat1_fifo_M_AXIS [get_bd_intf_pins stat1_fifo/M_AXIS] [get_bd_intf_pins ue_ldpc_out/status_1]
  connect_bd_intf_net -intf_net stg_cdc_M_AXIS [get_bd_intf_pins stg_cdc/M_AXIS] [get_bd_intf_pins ue_ulstage/stg]
  connect_bd_intf_net -intf_net symh_fifo_M_AXIS [get_bd_intf_pins symh_fifo/M_AXIS] [get_bd_intf_pins ue_ulsrc/symh]
  connect_bd_intf_net -intf_net sysref_in_0_1 [get_bd_intf_ports sysref_in] [get_bd_intf_pins usp_rf_data_converter/sysref_in]
  connect_bd_intf_net -intf_net tb_dm_M_AXIS_MM2S [get_bd_intf_pins tb_dm/M_AXIS_MM2S] [get_bd_intf_pins ue_recmux/dm_dat]
  connect_bd_intf_net -intf_net tb_dm_M_AXI_MM2S [get_bd_intf_pins tb_dm/M_AXI_MM2S] [get_bd_intf_pins cc_dm/S_AXI]
  connect_bd_intf_net -intf_net tbev_cdc_M_AXIS [get_bd_intf_pins tbev_cdc/M_AXIS] [get_bd_intf_pins ue_fack/tbev]
  connect_bd_intf_net -intf_net tbfork_ev [get_bd_intf_pins tbfork/ev] [get_bd_intf_pins tbev_cdc/S_AXIS]
  connect_bd_intf_net -intf_net tbfork_m [get_bd_intf_pins tbfork/m] [get_bd_intf_pins rec_fifo/S_AXIS]
  connect_bd_intf_net -intf_net tbres_fifo_M_AXIS [get_bd_intf_pins tbres_fifo/M_AXIS] [get_bd_intf_pins ue_pdsch_dec_ctl/tbres_in]
  connect_bd_intf_net -intf_net tick_cdc_M_AXIS [get_bd_intf_pins tick_cdc/M_AXIS] [get_bd_intf_pins ue_recmux/tick]
  connect_bd_intf_net -intf_net u6_ccmd_M_AXIS [get_bd_intf_pins u6_ccmd/M_AXIS] [get_bd_intf_pins ue_pdcch_cand/cmd_in]
  connect_bd_intf_net -intf_net u6_d_M_AXIS [get_bd_intf_pins u6_d/M_AXIS] [get_bd_intf_pins ue_polar_sc/d_in]
  connect_bd_intf_net -intf_net u6_ecmd_M_AXIS [get_bd_intf_pins u6_ecmd/M_AXIS] [get_bd_intf_pins ue_pdcch_est/cmd_in]
  connect_bd_intf_net -intf_net u6_ests_M_AXIS [get_bd_intf_pins u6_ests/M_AXIS] [get_bd_intf_pins ue_pdcch_ctl/est_sts]
  connect_bd_intf_net -intf_net u6_llr_M_AXIS [get_bd_intf_pins u6_llr/M_AXIS] [get_bd_intf_pins ue_pdcch_cand/llr_in]
  connect_bd_intf_net -intf_net u6_pcfg_M_AXIS [get_bd_intf_pins u6_pcfg/M_AXIS] [get_bd_intf_pins ue_polar_sc/cfg_in]
  connect_bd_intf_net -intf_net u6_preq_M_AXIS [get_bd_intf_pins u6_preq/M_AXIS] [get_bd_intf_pins ue_polar_ctl/req_in]
  connect_bd_intf_net -intf_net u6_rdc_M_AXIS [get_bd_intf_pins u6_rdc/M_AXIS] [get_bd_intf_pins ue_pdcch_cbrd/rd_cmd]
  connect_bd_intf_net -intf_net u6_rds_M_AXIS [get_bd_intf_pins u6_rds/M_AXIS] [get_bd_intf_pins ue_pdcch_ctl/rd_sts]
  connect_bd_intf_net -intf_net u6_re_M_AXIS [get_bd_intf_pins u6_re/M_AXIS] [get_bd_intf_pins ue_pdcch_est/re_in]
  connect_bd_intf_net -intf_net u6_rec_M_AXIS [get_bd_intf_pins u6_rec/M_AXIS] [get_bd_intf_pins ue_recmux/u6]
  connect_bd_intf_net -intf_net u6_res_M_AXIS [get_bd_intf_pins u6_res/M_AXIS] [get_bd_intf_pins ue_pdcch_ctl/polar_res]
  connect_bd_intf_net -intf_net u6_u_M_AXIS [get_bd_intf_pins u6_u/M_AXIS] [get_bd_intf_pins ue_polar_ctl/u_in]
  connect_bd_intf_net -intf_net u8_mux_m [get_bd_intf_pins u8_mux/m] [get_bd_intf_pins ue_recmux/u8]
  connect_bd_intf_net -intf_net uci_cdc_M_AXIS [get_bd_intf_pins uci_cdc/M_AXIS] [get_bd_intf_pins ue_fack/uci]
  connect_bd_intf_net -intf_net ue_chest_idft_in [get_bd_intf_pins ue_chest/idft_in] [get_bd_intf_pins du_idft4096/in_r]
  connect_bd_intf_net -intf_net ue_chest_rec [get_bd_intf_pins ue_chest/rec] [get_bd_intf_pins mrec_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_fack_ba [get_bd_intf_pins ue_fack/ba] [get_bd_intf_pins fk_ba/S_AXIS]
  connect_bd_intf_net -intf_net ue_fack_pc [get_bd_intf_pins ue_fack/pc] [get_bd_intf_pins fk_pc/S_AXIS]
  connect_bd_intf_net -intf_net ue_fack_st [get_bd_intf_pins ue_fack/st] [get_bd_intf_pins fk_st/S_AXIS]
  connect_bd_intf_net -intf_net ue_fft_fin [get_bd_intf_pins ue_fft/fin] [get_bd_intf_pins xfft_rx_rs/S_AXIS]
  connect_bd_intf_net -intf_net ue_fft_out_r [get_bd_intf_pins ue_fft/out_r] [get_bd_intf_pins ue_refork/fin]
  connect_bd_intf_net -intf_net ue_hb_dac [get_bd_intf_pins ue_hb/dac] [get_bd_intf_pins usp_rf_data_converter/s20_axis]
  connect_bd_intf_net -intf_net ue_ifft_fin [get_bd_intf_pins ue_ifft/fin] [get_bd_intf_pins ue_prtx/ifin]
  connect_bd_intf_net -intf_net ue_jobdmx_l_ms [get_bd_intf_pins ue_jobdmx/l_ms] [get_bd_intf_pins ms_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_jobdmx_l_pc [get_bd_intf_pins ue_jobdmx/l_pc] [get_bd_intf_pins pc_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_jobdmx_l_pd [get_bd_intf_pins ue_jobdmx/l_pd] [get_bd_intf_pins pd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_jobdmx_l_rp [get_bd_intf_pins ue_jobdmx/l_rp] [get_bd_intf_pins rp_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_jobdmx_l_stg [get_bd_intf_pins ue_jobdmx/l_stg] [get_bd_intf_pins stg_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_jobdmx_l_uci [get_bd_intf_pins ue_jobdmx/l_uci] [get_bd_intf_pins uci_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_jobdmx_l_ul [get_bd_intf_pins ue_jobdmx/l_ul] [get_bd_intf_pins ul_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_ldpc_out_pl_cmd [get_bd_intf_pins ue_ldpc_out/pl_cmd] [get_bd_intf_pins plcmd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ldpc_out_pl_data [get_bd_intf_pins ue_ldpc_out/pl_data] [get_bd_intf_pins pldata_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ldpc_out_tbres [get_bd_intf_pins ue_ldpc_out/tbres] [get_bd_intf_pins tbres_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_meas_rec [get_bd_intf_pins ue_meas/rec] [get_bd_intf_pins meas_rec_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_cand_d_out [get_bd_intf_pins ue_pdcch_cand/d_out] [get_bd_intf_pins u6_d/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_cbrd_rd_sts [get_bd_intf_pins ue_pdcch_cbrd/rd_sts] [get_bd_intf_pins u6_rds/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_cbrd_re_out [get_bd_intf_pins ue_pdcch_cbrd/re_out] [get_bd_intf_pins u6_re/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_ctl_cand_cmd [get_bd_intf_pins ue_pdcch_ctl/cand_cmd] [get_bd_intf_pins u6_ccmd/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_ctl_est_cmd [get_bd_intf_pins ue_pdcch_ctl/est_cmd] [get_bd_intf_pins u6_ecmd/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_ctl_polar_req [get_bd_intf_pins ue_pdcch_ctl/polar_req] [get_bd_intf_pins u6_preq/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_ctl_rd_cmd [get_bd_intf_pins ue_pdcch_ctl/rd_cmd] [get_bd_intf_pins u6_rdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_ctl_rec_out [get_bd_intf_pins ue_pdcch_ctl/rec_out] [get_bd_intf_pins dcifork/s]
  connect_bd_intf_net -intf_net ue_pdcch_est_llr_out [get_bd_intf_pins ue_pdcch_est/llr_out] [get_bd_intf_pins u6_llr/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdcch_est_sts_out [get_bd_intf_pins ue_pdcch_est/sts_out] [get_bd_intf_pins u6_ests/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdisp_b_out [get_bd_intf_pins ue_pdisp/b_out] [get_bd_intf_pins bjob_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdsch_dec_ctl_cbd [get_bd_intf_pins ue_pdsch_dec_ctl/cbd] [get_bd_intf_pins cbd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdsch_dec_ctl_dcmd [get_bd_intf_pins ue_pdsch_dec_ctl/dcmd] [get_bd_intf_pins dcmd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdsch_dec_ctl_ocmd [get_bd_intf_pins ue_pdsch_dec_ctl/ocmd] [get_bd_intf_pins ocmd_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdsch_dec_ctl_rec [get_bd_intf_pins ue_pdsch_dec_ctl/rec] [get_bd_intf_pins tbfork/s]
  connect_bd_intf_net -intf_net ue_pdsch_eq_llr [get_bd_intf_pins ue_pdsch_eq/llr] [get_bd_intf_pins llr_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdsch_ind_rec_out [get_bd_intf_pins ue_pdsch_ind/rec_out] [get_bd_intf_pins recout_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pdsch_rd_p1 [get_bd_intf_pins ue_pdsch_rd/p1] [get_bd_intf_pins fstart/s_p1]
  connect_bd_intf_net -intf_net ue_pdsch_rd_p2 [get_bd_intf_pins ue_pdsch_rd/p2] [get_bd_intf_pins fstart/s_p2]
  connect_bd_intf_net -intf_net ue_polar_ctl_cfg_out [get_bd_intf_pins ue_polar_ctl/cfg_out] [get_bd_intf_pins u6_pcfg/S_AXIS]
  connect_bd_intf_net -intf_net ue_polar_ctl_res_out [get_bd_intf_pins ue_polar_ctl/res_out] [get_bd_intf_pins u6_res/S_AXIS]
  connect_bd_intf_net -intf_net ue_polar_sc_u_out [get_bd_intf_pins ue_polar_sc/u_out] [get_bd_intf_pins u6_u/S_AXIS]
  connect_bd_intf_net -intf_net ue_prach_bins_r [get_bd_intf_pins ue_prach/bins_r] [get_bd_intf_pins prb_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_prach_ru_PORTA [get_bd_intf_pins ue_prach/ru_PORTA] [get_bd_intf_pins ue_prach_ru_mem/BRAM_PORTB]
  connect_bd_intf_net -intf_net ue_prach_ru_ctl_BRAM_PORTA [get_bd_intf_pins ue_prach_ru_ctl/BRAM_PORTA] [get_bd_intf_pins ue_prach_ru_mem/BRAM_PORTA]
  connect_bd_intf_net -intf_net ue_prach_xu_PORTA [get_bd_intf_pins ue_prach/xu_PORTA] [get_bd_intf_pins ue_prach_xu_mem/BRAM_PORTB]
  connect_bd_intf_net -intf_net ue_prach_xu_ctl_BRAM_PORTA [get_bd_intf_pins ue_prach_xu_ctl/BRAM_PORTA] [get_bd_intf_pins ue_prach_xu_mem/BRAM_PORTA]
  connect_bd_intf_net -intf_net ue_prtx_crc [get_bd_intf_pins ue_prtx/crc] [get_bd_intf_pins crcb_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_prtx_ifout [get_bd_intf_pins ue_prtx/ifout] [get_bd_intf_pins ue_ifft/fout]
  connect_bd_intf_net -intf_net ue_prtx_xin [get_bd_intf_pins ue_prtx/xin] [get_bd_intf_pins xfft_tx_rs/S_AXIS]
  connect_bd_intf_net -intf_net ue_pucch_re_out [get_bd_intf_pins ue_pucch/re_out] [get_bd_intf_pins ue_pucmux_r/re_in]
  connect_bd_intf_net -intf_net ue_pucmux_d_jin [get_bd_intf_pins ue_pucmux_d/jin] [get_bd_intf_pins ue_pucch/jin]
  connect_bd_intf_net -intf_net ue_pucmux_r_bre [get_bd_intf_pins ue_pucmux_r/bre] [get_bd_intf_pins bre_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pucmux_r_pucch [get_bd_intf_pins ue_pucmux_r/pucch] [get_bd_intf_pins pucch_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pusch_map_freq [get_bd_intf_pins ue_pusch_map/freq] [get_bd_intf_pins freq_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_pusch_map_out_r [get_bd_intf_pins ue_pusch_map/out_r] [get_bd_intf_pins grid_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_recmux_dm_cmd [get_bd_intf_pins ue_recmux/dm_cmd] [get_bd_intf_pins dmcmd/s_cmd]
  connect_bd_intf_net -intf_net ue_recmux_out_r [get_bd_intf_pins ue_recmux/out_r] [get_bd_intf_pins rec_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_refork_host [get_bd_intf_pins ue_refork/host] [get_bd_intf_pins ref_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_refork_ring [get_bd_intf_pins ue_refork/ring] [get_bd_intf_pins ring_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_refork_tick [get_bd_intf_pins ue_refork/tick] [get_bd_intf_pins tick_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_ringr_m_axi_gmem [get_bd_intf_pins ue_ringr/m_axi_gmem] [get_bd_intf_pins sc_hp/S01_AXI]
  connect_bd_intf_net -intf_net ue_ringr_out_r [get_bd_intf_pins ue_ringr/out_r] [get_bd_intf_pins rs_rx_ring/S_AXIS]
  connect_bd_intf_net -intf_net ue_ringw_m_axi_gmem [get_bd_intf_pins ue_ringw/m_axi_gmem] [get_bd_intf_pins sc_hp/S00_AXI]
  connect_bd_intf_net -intf_net ue_rxp_job [get_bd_intf_pins ue_rxp/job] [get_bd_intf_pins job_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_rxpk_out_r [get_bd_intf_pins ue_rxpk/out_r] [get_bd_intf_pins rxf_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_srs_re_out [get_bd_intf_pins ue_srs/re_out] [get_bd_intf_pins srs_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_srs_seq_PORTA [get_bd_intf_pins ue_srs/seq_PORTA] [get_bd_intf_pins ue_srs_seq_mem/BRAM_PORTB]
  connect_bd_intf_net -intf_net ue_srs_seq_ctl_BRAM_PORTA [get_bd_intf_pins ue_srs_seq_ctl/BRAM_PORTA] [get_bd_intf_pins ue_srs_seq_mem/BRAM_PORTA]
  connect_bd_intf_net -intf_net ue_txmux_out_r [get_bd_intf_pins ue_txmux/out_r] [get_bd_intf_pins rs_tx_rf/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_cc [get_bd_intf_pins ue_ul_job/cc] [get_bd_intf_pins ulcc_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_fe [get_bd_intf_pins ue_ul_job/fe] [get_bd_intf_pins ulfe_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_mp [get_bd_intf_pins ue_ul_job/mp] [get_bd_intf_pins ulmp_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_pc [get_bd_intf_pins ue_ul_job/pc] [get_bd_intf_pins ulpc_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_pr [get_bd_intf_pins ue_ul_job/pr] [get_bd_intf_pins ulpr_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_sr [get_bd_intf_pins ue_ul_job/sr] [get_bd_intf_pins ulsr_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ul_job_st [get_bd_intf_pins ue_ul_job/st] [get_bd_intf_pins ue_ulst_mux/st]
  connect_bd_intf_net -intf_net ue_ul_job_tm [get_bd_intf_pins ue_ul_job/tm] [get_bd_intf_pins ultm_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulcomp2p_breq [get_bd_intf_pins ue_ulcomp2p/breq] [get_bd_intf_pins fk_breq/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulcomp2p_res [get_bd_intf_pins ue_ulcomp2p/res] [get_bd_intf_pins res_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulcomp2p_symh [get_bd_intf_pins ue_ulcomp2p/symh] [get_bd_intf_pins symh_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulcomp2p_um [get_bd_intf_pins ue_ulcomp2p/um] [get_bd_intf_pins um_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulgrant_job [get_bd_intf_pins ue_ulgrant/job] [get_bd_intf_pins job_g/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulgrant_m_axi_gmem [get_bd_intf_pins ue_ulgrant/m_axi_gmem] [get_bd_intf_pins fp_xbar/S00_AXI]
  connect_bd_intf_net -intf_net ue_ulgrant_now [get_bd_intf_pins now_src/now] [get_bd_intf_pins ue_ulgrant/now]
  connect_bd_intf_net -intf_net ue_ulgrant_rec [get_bd_intf_pins ue_ulgrant/rec] [get_bd_intf_pins ulgrec_drop/s]
  connect_bd_intf_net -intf_net ue_ulsch_back_f [get_bd_intf_pins ue_ulsch_back/f] [get_bd_intf_pins f_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulsrc_crc [get_bd_intf_pins ue_ulsrc/crc] [get_bd_intf_pins crca_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulsrc_prec [get_bd_intf_pins ue_ulsrc/prec] [get_bd_intf_pins prec_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulst_mux_out_r [get_bd_intf_pins ue_ulst_mux/out_r] [get_bd_intf_pins ulst_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulstage_dir [get_bd_intf_pins ue_ulstage/dir] [get_bd_intf_pins dir_q/S_AXIS]
  connect_bd_intf_net -intf_net ue_ulstage_m_axi_gmem [get_bd_intf_pins ue_ulstage/m_axi_gmem] [get_bd_intf_pins fp_xbar/S01_AXI]
  connect_bd_intf_net -intf_net ue_ultime2_sym [get_bd_intf_pins ue_ultime2/sym] [get_bd_intf_pins ut_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ul_cdc_M_AXIS [get_bd_intf_pins ul_cdc/M_AXIS] [get_bd_intf_pins ue_ul_job/job]
  connect_bd_intf_net -intf_net ul_fbuf_resp [get_bd_intf_pins ul_fbuf/resp] [get_bd_intf_pins fresp_fifo/S_AXIS]
  connect_bd_intf_net -intf_net ulcc_fifo_M_AXIS [get_bd_intf_pins ulcc_fifo/M_AXIS] [get_bd_intf_pins ue_ulcomp2p/cc]
  connect_bd_intf_net -intf_net ulfe_fifo_M_AXIS [get_bd_intf_pins ulfe_fifo/M_AXIS] [get_bd_intf_pins dlsch_front/job]
  connect_bd_intf_net -intf_net ulg_cdc_M_AXIS [get_bd_intf_pins ulg_cdc/M_AXIS] [get_bd_intf_pins ue_recmux/fp]
  connect_bd_intf_net -intf_net ulgrec_drop_m [get_bd_intf_pins ulgrec_drop/m] [get_bd_intf_pins ulg_cdc/S_AXIS]
  connect_bd_intf_net -intf_net ulmp_fifo_M_AXIS [get_bd_intf_pins ulmp_fifo/M_AXIS] [get_bd_intf_pins ue_pusch_map/in_r]
  connect_bd_intf_net -intf_net ulpc_fifo_M_AXIS [get_bd_intf_pins ulpc_fifo/M_AXIS] [get_bd_intf_pins ue_pucmux_d/pc_a]
  connect_bd_intf_net -intf_net ulpr_fifo_M_AXIS [get_bd_intf_pins ulpr_fifo/M_AXIS] [get_bd_intf_pins ue_prach/jin]
  connect_bd_intf_net -intf_net ulsr_fifo_M_AXIS [get_bd_intf_pins ulsr_fifo/M_AXIS] [get_bd_intf_pins ue_srs/jin]
  connect_bd_intf_net -intf_net ulst_cdc_M_AXIS [get_bd_intf_pins ulst_cdc/M_AXIS] [get_bd_intf_pins ue_recmux/u7]
  connect_bd_intf_net -intf_net ultm_fifo_M_AXIS [get_bd_intf_pins ultm_fifo/M_AXIS] [get_bd_intf_pins ue_ultime2/tm]
  connect_bd_intf_net -intf_net um_fifo_M_AXIS [get_bd_intf_pins um_fifo/M_AXIS] [get_bd_intf_pins ue_ultime2/um]
  connect_bd_intf_net -intf_net usp_rf_data_converter_m22_axis [get_bd_intf_pins usp_rf_data_converter/m22_axis] [get_bd_intf_pins ue_hb/adc_i]
  connect_bd_intf_net -intf_net usp_rf_data_converter_m23_axis [get_bd_intf_pins usp_rf_data_converter/m23_axis] [get_bd_intf_pins ue_hb/adc_q]
  connect_bd_intf_net -intf_net usp_rf_data_converter_vout00 [get_bd_intf_ports vout00] [get_bd_intf_pins usp_rf_data_converter/vout00]
  connect_bd_intf_net -intf_net usp_rf_data_converter_vout10 [get_bd_intf_ports vout10] [get_bd_intf_pins usp_rf_data_converter/vout10]
  connect_bd_intf_net -intf_net usp_rf_data_converter_vout20 [get_bd_intf_ports vout20] [get_bd_intf_pins usp_rf_data_converter/vout20]
  connect_bd_intf_net -intf_net usp_rf_data_converter_vout30 [get_bd_intf_ports vout30] [get_bd_intf_pins usp_rf_data_converter/vout30]
  connect_bd_intf_net -intf_net ut_fifo_M_AXIS [get_bd_intf_pins ut_fifo/M_AXIS] [get_bd_intf_pins ue_ulsrc/ut]
  connect_bd_intf_net -intf_net vin0_01_0_1 [get_bd_intf_ports vin0_01] [get_bd_intf_pins usp_rf_data_converter/vin0_01]
  connect_bd_intf_net -intf_net vin1_01_0_1 [get_bd_intf_ports vin1_01] [get_bd_intf_pins usp_rf_data_converter/vin1_01]
  connect_bd_intf_net -intf_net vin2_01_0_1 [get_bd_intf_ports vin2_01] [get_bd_intf_pins usp_rf_data_converter/vin2_01]
  connect_bd_intf_net -intf_net vin2_23_0_1 [get_bd_intf_ports vin2_23] [get_bd_intf_pins usp_rf_data_converter/vin2_23]
  connect_bd_intf_net -intf_net vin3_01_0_1 [get_bd_intf_ports vin3_01] [get_bd_intf_pins usp_rf_data_converter/vin3_01]
  connect_bd_intf_net -intf_net wrcmd_fifo_M_AXIS [get_bd_intf_pins wrcmd_fifo/M_AXIS] [get_bd_intf_pins du_sbuf_wr/cmd]
  connect_bd_intf_net -intf_net wrdata_fifo_M_AXIS [get_bd_intf_pins wrdata_fifo/M_AXIS] [get_bd_intf_pins du_sbuf_wr/data]
  connect_bd_intf_net -intf_net xfft_rx_M_AXIS_DATA [get_bd_intf_pins xfft_rx/M_AXIS_DATA] [get_bd_intf_pins ue_fft/fout]
  connect_bd_intf_net -intf_net xfft_rx_rs_M_AXIS [get_bd_intf_pins xfft_rx_rs/M_AXIS] [get_bd_intf_pins xfft_rx/S_AXIS_DATA]
  connect_bd_intf_net -intf_net xfft_tx_M_AXIS_DATA [get_bd_intf_pins xfft_tx/M_AXIS_DATA] [get_bd_intf_pins ue_prtx/xout]
  connect_bd_intf_net -intf_net xfft_tx_rs_M_AXIS [get_bd_intf_pins xfft_tx_rs/M_AXIS] [get_bd_intf_pins xfft_tx/S_AXIS_DATA]
  connect_bd_intf_net -intf_net zynq_ultra_ps_e_M_AXI_HPM0_FPD [get_bd_intf_pins zynq_ultra_ps_e/M_AXI_HPM0_FPD] [get_bd_intf_pins sc_ctrl/S00_AXI]

  # Create port connections
  connect_bd_net -net body_fifo_prog_full  [get_bd_pins body_fifo/prog_full] \
  [get_bd_pins du_descr/body_afull]
  connect_bd_net -net bufg_pl_clk_BUFG_O  [get_bd_pins bufg_pl_clk/BUFG_O] \
  [get_bd_pins clk_rf/clk_in1] \
  [get_bd_pins synch_sysref/pl_clk]
  connect_bd_net -net c0_sys_clk_n_1  [get_bd_ports c0_sys_clk_n] \
  [get_bd_pins ddr_clk_ibuf/IBUF_DS_N]
  connect_bd_net -net c0_sys_clk_p_1  [get_bd_ports c0_sys_clk_p] \
  [get_bd_pins ddr_clk_ibuf/IBUF_DS_P]
  connect_bd_net -net cb_mem_rq  [get_bd_pins cb_mem/rq] \
  [get_bd_pins ue_pdcch_cbrd/mem_q0]
  connect_bd_net -net cb_tmo_dout  [get_bd_pins cb_tmo/dout] \
  [get_bd_pins ue_pdcch_cbrd/tmo]
  connect_bd_net -net cbd3_fifo_prog_full  [get_bd_pins cbd3_fifo/prog_full] \
  [get_bd_pins du_ldpc_feed/cbo_afull]
  connect_bd_net -net cbd_fifo_prog_full  [get_bd_pins cbd_fifo/prog_full] \
  [get_bd_pins ue_pdsch_dec_ctl/cbd_afull]
  connect_bd_net -net chbuf_mem_rq  [get_bd_pins chbuf_mem/rq] \
  [get_bd_pins ue_pdsch_eq/chbuf_q0]
  connect_bd_net -net clk_rf_clk_out1  [get_bd_pins clk_rf/clk_out1] \
  [get_bd_pins rst_rf/slowest_sync_clk] \
  [get_bd_pins ovf_cdc/dst_clk] \
  [get_bd_pins sd_fec_enc/m_axis_dout_aclk] \
  [get_bd_pins sd_fec_enc/m_axis_status_aclk] \
  [get_bd_pins sd_fec_enc/s_axi_aclk] \
  [get_bd_pins sd_fec_enc/s_axis_ctrl_aclk] \
  [get_bd_pins sd_fec_enc/s_axis_din_aclk] \
  [get_bd_pins cc_iq/m_axi_aclk] \
  [get_bd_pins sc_rf/aclk] \
  [get_bd_pins cc_ul/m_axi_aclk] \
  [get_bd_pins sc_ul/aclk] \
  [get_bd_pins usp_rf_data_converter/s0_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/s1_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/s2_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/s3_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/m0_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/m1_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/m2_axis_aclk] \
  [get_bd_pins usp_rf_data_converter/m3_axis_aclk] \
  [get_bd_pins synch_sysref/rf_clk] \
  [get_bd_pins ue_time/ap_clk] \
  [get_bd_pins ue_hb/ap_clk] \
  [get_bd_pins ue_rxpk/ap_clk] \
  [get_bd_pins ue_txmux/ap_clk] \
  [get_bd_pins trx_ctrl/ap_clk] \
  [get_bd_pins ue_fft/ap_clk] \
  [get_bd_pins ue_ifft/ap_clk] \
  [get_bd_pins xfft_rx/aclk] \
  [get_bd_pins xfft_tx/aclk] \
  [get_bd_pins xfft_rx_rs/aclk] \
  [get_bd_pins xfft_tx_rs/aclk] \
  [get_bd_pins ref_fifo/s_axis_aclk] \
  [get_bd_pins rxf_fifo/s_axis_aclk] \
  [get_bd_pins job_cdc/s_axis_aclk] \
  [get_bd_pins ring_cdc/s_axis_aclk] \
  [get_bd_pins tick_cdc/s_axis_aclk] \
  [get_bd_pins rec_cdc/m_axis_aclk] \
  [get_bd_pins ul_cdc/m_axis_aclk] \
  [get_bd_pins ulst_cdc/s_axis_aclk] \
  [get_bd_pins slotx/rf_clk] \
  [get_bd_pins ue_prach_xu_ctl/s_axi_aclk] \
  [get_bd_pins ue_prach_ru_ctl/s_axi_aclk] \
  [get_bd_pins ue_srs_seq_ctl/s_axi_aclk] \
  [get_bd_pins ue_ulsch_back/ap_clk] \
  [get_bd_pins ue_pucch/ap_clk] \
  [get_bd_pins ulfe_fifo/s_axis_aclk] \
  [get_bd_pins ulmp_fifo/s_axis_aclk] \
  [get_bd_pins ulpc_fifo/s_axis_aclk] \
  [get_bd_pins ulpr_fifo/s_axis_aclk] \
  [get_bd_pins ulsr_fifo/s_axis_aclk] \
  [get_bd_pins ulcc_fifo/s_axis_aclk] \
  [get_bd_pins ultm_fifo/s_axis_aclk] \
  [get_bd_pins par_fifo/s_axis_aclk] \
  [get_bd_pins fdesc_fifo/s_axis_aclk] \
  [get_bd_pins f_fifo/s_axis_aclk] \
  [get_bd_pins freq_fifo/s_axis_aclk] \
  [get_bd_pins grid_fifo/s_axis_aclk] \
  [get_bd_pins srs_fifo/s_axis_aclk] \
  [get_bd_pins pucch_fifo/s_axis_aclk] \
  [get_bd_pins um_fifo/s_axis_aclk] \
  [get_bd_pins ut_fifo/s_axis_aclk] \
  [get_bd_pins symh_fifo/s_axis_aclk] \
  [get_bd_pins res_fifo/s_axis_aclk] \
  [get_bd_pins prec_fifo/s_axis_aclk] \
  [get_bd_pins prb_fifo/s_axis_aclk] \
  [get_bd_pins fresp_fifo/s_axis_aclk] \
  [get_bd_pins rstgen/rf_clk] \
  [get_bd_pins dlsch_front/ap_clk] \
  [get_bd_pins ue_txs/ap_clk] \
  [get_bd_pins ue_prtx/ap_clk] \
  [get_bd_pins crca_fifo/s_axis_aclk] \
  [get_bd_pins crcb_fifo/s_axis_aclk] \
  [get_bd_pins ue_rxp/ap_clk] \
  [get_bd_pins jdx/src_clk] \
  [get_bd_pins ue_refork/ap_clk] \
  [get_bd_pins ue_ultime2/ap_clk] \
  [get_bd_pins ue_ulsrc/ap_clk] \
  [get_bd_pins ue_prach/ap_clk] \
  [get_bd_pins ue_srs/ap_clk] \
  [get_bd_pins ue_ulcomp2p/ap_clk] \
  [get_bd_pins ue_ulst_mux/ap_clk] \
  [get_bd_pins ue_pucmux_d/ap_clk] \
  [get_bd_pins ue_pucmux_r/ap_clk] \
  [get_bd_pins uci_cdc/m_axis_aclk] \
  [get_bd_pins tbev_cdc/m_axis_aclk] \
  [get_bd_pins fk_pc/s_axis_aclk] \
  [get_bd_pins fk_ba/s_axis_aclk] \
  [get_bd_pins fk_st/s_axis_aclk] \
  [get_bd_pins fk_breq/s_axis_aclk] \
  [get_bd_pins bre_fifo/s_axis_aclk] \
  [get_bd_pins ue_fack/ap_clk] \
  [get_bd_pins ue_ul_job/ap_clk] \
  [get_bd_pins ue_ulgrant/ap_clk] \
  [get_bd_pins ue_ulstage/ap_clk] \
  [get_bd_pins ulgrec_drop/clk] \
  [get_bd_pins fork_cdc/m_axis_aclk] \
  [get_bd_pins stg_cdc/m_axis_aclk] \
  [get_bd_pins ulg_cdc/s_axis_aclk] \
  [get_bd_pins job_g/s_axis_aclk] \
  [get_bd_pins dir_q/s_axis_aclk] \
  [get_bd_pins fp_xbar/aclk] \
  [get_bd_pins cc_fp/s_axi_aclk] \
  [get_bd_pins ul_fbuf/ap_clk] \
  [get_bd_pins ue_pusch_map/ap_clk] \
  [get_bd_pins ring_tx_fifo/s_axis_aclk] \
  [get_bd_pins ring_rx_fifo/m_axis_aclk] \
  [get_bd_pins slot_strobe/clk] \
  [get_bd_pins rs_tx_rf/aclk] \
  [get_bd_pins rs_rx_rf/aclk]
  connect_bd_net -net clk_rf_clk_out2  [get_bd_pins clk_rf/clk_out2] \
  [get_bd_pins sd_fec_dec0/core_clk] \
  [get_bd_pins sd_fec_dec1/core_clk] \
  [get_bd_pins sd_fec_enc/core_clk]
  connect_bd_net -net clk_rf_clk_out3  [get_bd_pins clk_rf/clk_out3] \
  [get_bd_pins rst_d8/slowest_sync_clk] \
  [get_bd_pins sd_fec_dec0/m_axis_dout_aclk] \
  [get_bd_pins sd_fec_dec0/m_axis_status_aclk] \
  [get_bd_pins sd_fec_dec0/s_axi_aclk] \
  [get_bd_pins sd_fec_dec0/s_axis_ctrl_aclk] \
  [get_bd_pins sd_fec_dec0/s_axis_din_aclk] \
  [get_bd_pins sd_fec_dec1/m_axis_dout_aclk] \
  [get_bd_pins sd_fec_dec1/m_axis_status_aclk] \
  [get_bd_pins sd_fec_dec1/s_axi_aclk] \
  [get_bd_pins sd_fec_dec1/s_axis_ctrl_aclk] \
  [get_bd_pins sd_fec_dec1/s_axis_din_aclk] \
  [get_bd_pins cc_d8/m_axi_aclk] \
  [get_bd_pins sc_d8/aclk] \
  [get_bd_pins job_cdc/m_axis_aclk] \
  [get_bd_pins ring_cdc/m_axis_aclk] \
  [get_bd_pins tick_cdc/m_axis_aclk] \
  [get_bd_pins rec_cdc/s_axis_aclk] \
  [get_bd_pins ul_cdc/s_axis_aclk] \
  [get_bd_pins ulst_cdc/m_axis_aclk] \
  [get_bd_pins rp_fifo/s_axis_aclk] \
  [get_bd_pins rp_mux/clk] \
  [get_bd_pins ring_bc/aclk] \
  [get_bd_pins slotx/d8_clk] \
  [get_bd_pins dmcmd/clk] \
  [get_bd_pins tb_dm/m_axi_mm2s_aclk] \
  [get_bd_pins tb_dm/m_axis_mm2s_cmdsts_aclk] \
  [get_bd_pins cc_dm/s_axi_aclk] \
  [get_bd_pins cb_mem/clk] \
  [get_bd_pins now_d8/clk] \
  [get_bd_pins cc_sbrd/s_axi_aclk] \
  [get_bd_pins cc_sbwr/s_axi_aclk] \
  [get_bd_pins cc_plwr/s_axi_aclk] \
  [get_bd_pins du_descr/ap_clk] \
  [get_bd_pins du_deint/ap_clk] \
  [get_bd_pins du_harq_comb/ap_clk] \
  [get_bd_pins du_ldpc_feed/ap_clk] \
  [get_bd_pins du_sbuf_rd/ap_clk] \
  [get_bd_pins du_sbuf_wr/ap_clk] \
  [get_bd_pins ev_fifo/s_axis_aclk] \
  [get_bd_pins body_fifo/s_axis_aclk] \
  [get_bd_pins dcmd_fifo/s_axis_aclk] \
  [get_bd_pins cbd_fifo/s_axis_aclk] \
  [get_bd_pins ocmd_fifo/s_axis_aclk] \
  [get_bd_pins rec_fifo/s_axis_aclk] \
  [get_bd_pins e_fifo/s_axis_aclk] \
  [get_bd_pins rdcmd_fifo/s_axis_aclk] \
  [get_bd_pins rddata_fifo/s_axis_aclk] \
  [get_bd_pins drain_fifo/s_axis_aclk] \
  [get_bd_pins cbd2_fifo/s_axis_aclk] \
  [get_bd_pins wrcmd_fifo/s_axis_aclk] \
  [get_bd_pins wrdata_fifo/s_axis_aclk] \
  [get_bd_pins cbd3_fifo/s_axis_aclk] \
  [get_bd_pins ctrl0_fifo/s_axis_aclk] \
  [get_bd_pins ctrl1_fifo/s_axis_aclk] \
  [get_bd_pins din0_fifo/s_axis_aclk] \
  [get_bd_pins din1_fifo/s_axis_aclk] \
  [get_bd_pins stat0_fifo/s_axis_aclk] \
  [get_bd_pins stat1_fifo/s_axis_aclk] \
  [get_bd_pins dout0_fifo/s_axis_aclk] \
  [get_bd_pins dout1_fifo/s_axis_aclk] \
  [get_bd_pins plcmd_fifo/s_axis_aclk] \
  [get_bd_pins pldata_fifo/s_axis_aclk] \
  [get_bd_pins tbres_fifo/s_axis_aclk] \
  [get_bd_pins recout_fifo/s_axis_aclk] \
  [get_bd_pins llr_fifo/s_axis_aclk] \
  [get_bd_pins bjob_fifo/s_axis_aclk] \
  [get_bd_pins pd_fifo/s_axis_aclk] \
  [get_bd_pins idft_ofifo/s_axis_aclk] \
  [get_bd_pins mrec_fifo/s_axis_aclk] \
  [get_bd_pins fstart/clk] \
  [get_bd_pins ue_pdcch_est/ap_clk] \
  [get_bd_pins ue_pdcch_cand/ap_clk] \
  [get_bd_pins ue_polar_sc/ap_clk] \
  [get_bd_pins pc_fifo/s_axis_aclk] \
  [get_bd_pins u6_rdc/s_axis_aclk] \
  [get_bd_pins u6_re/s_axis_aclk] \
  [get_bd_pins u6_ecmd/s_axis_aclk] \
  [get_bd_pins u6_ests/s_axis_aclk] \
  [get_bd_pins u6_ccmd/s_axis_aclk] \
  [get_bd_pins u6_llr/s_axis_aclk] \
  [get_bd_pins u6_d/s_axis_aclk] \
  [get_bd_pins u6_preq/s_axis_aclk] \
  [get_bd_pins u6_pcfg/s_axis_aclk] \
  [get_bd_pins u6_u/s_axis_aclk] \
  [get_bd_pins u6_res/s_axis_aclk] \
  [get_bd_pins u6_rec/s_axis_aclk] \
  [get_bd_pins ms_fifo/s_axis_aclk] \
  [get_bd_pins meas_rec_fifo/s_axis_aclk] \
  [get_bd_pins ms_dw/aclk] \
  [get_bd_pins mstart/clk] \
  [get_bd_pins lostw/clk] \
  [get_bd_pins u8_mux/clk] \
  [get_bd_pins ue_meas/ap_clk] \
  [get_bd_pins ue_pdsch_rd/ap_clk] \
  [get_bd_pins ue_pdsch_eq/ap_clk] \
  [get_bd_pins ue_chest/ap_clk] \
  [get_bd_pins chbuf_mem/clk] \
  [get_bd_pins ring_mem/clk] \
  [get_bd_pins ring_rd/clk] \
  [get_bd_pins du_idft4096/ap_clk] \
  [get_bd_pins ue_pdsch_dec_ctl/ap_clk] \
  [get_bd_pins ue_pdsch_ind/ap_clk] \
  [get_bd_pins ue_rarb/ap_clk] \
  [get_bd_pins ue_rering/ap_clk] \
  [get_bd_pins ue_pdisp/ap_clk] \
  [get_bd_pins ringclr/d8_clk] \
  [get_bd_pins rstgen/d8_clk] \
  [get_bd_pins ue_cbtap/ap_clk] \
  [get_bd_pins ue_polar_ctl/ap_clk] \
  [get_bd_pins du_pl_wr/ap_clk] \
  [get_bd_pins pldone_fifo/s_axis_aclk] \
  [get_bd_pins ue_ldpc_out/ap_clk] \
  [get_bd_pins ue_pdcch_cbrd/ap_clk] \
  [get_bd_pins ue_pdcch_ctl/ap_clk] \
  [get_bd_pins u6_rds/s_axis_aclk] \
  [get_bd_pins jdx/dest_clk] \
  [get_bd_pins uci_cdc/s_axis_aclk] \
  [get_bd_pins tbev_cdc/s_axis_aclk] \
  [get_bd_pins tbfork/clk] \
  [get_bd_pins ue_jobdmx/ap_clk] \
  [get_bd_pins ue_recmux/ap_clk] \
  [get_bd_pins dcifork/clk] \
  [get_bd_pins fork_cdc/s_axis_aclk] \
  [get_bd_pins stg_cdc/s_axis_aclk] \
  [get_bd_pins ulg_cdc/m_axis_aclk]
  connect_bd_net -net clk_rf_locked  [get_bd_pins clk_rf/locked] \
  [get_bd_pins rf_clk_ctrl/gpio2_io_i] \
  [get_bd_pins rst_rf/dcm_locked] \
  [get_bd_pins rst_d8/dcm_locked]
  connect_bd_net -net crca_fifo_prog_full  [get_bd_pins crca_fifo/prog_full] \
  [get_bd_pins ue_ulsrc/crc_afull]
  connect_bd_net -net crcb_fifo_prog_full  [get_bd_pins crcb_fifo/prog_full] \
  [get_bd_pins ue_prtx/crc_afull]
  connect_bd_net -net ctrl0_fifo_prog_full  [get_bd_pins ctrl0_fifo/prog_full] \
  [get_bd_pins din_af/ctrl0_pf]
  connect_bd_net -net ctrl1_fifo_prog_full  [get_bd_pins ctrl1_fifo/prog_full] \
  [get_bd_pins din_af/ctrl1_pf]
  connect_bd_net -net d9_bases_pl_base  [get_bd_pins d9_bases/pl_base] \
  [get_bd_pins du_pl_wr/base_w]
  connect_bd_net -net d9_bases_sb_base  [get_bd_pins d9_bases/sb_base] \
  [get_bd_pins du_sbuf_rd/base_w] \
  [get_bd_pins du_sbuf_wr/base_w]
  connect_bd_net -net dac1_zero_dout  [get_bd_pins dac1_zero/dout] \
  [get_bd_pins usp_rf_data_converter/s00_axis_tdata]
  connect_bd_net -net dcifork_n_bad  [get_bd_pins dcifork/n_bad] \
  [get_bd_pins fp_cat/In3]
  connect_bd_net -net dcifork_n_drop  [get_bd_pins dcifork/n_drop] \
  [get_bd_pins fp_cat/In2]
  connect_bd_net -net dcifork_n_ovf  [get_bd_pins dcifork/n_ovf] \
  [get_bd_pins fp_cat/In4]
  connect_bd_net -net dcifork_n_rec  [get_bd_pins dcifork/n_rec] \
  [get_bd_pins fp_cat/In1]
  connect_bd_net -net dcmd_fifo_prog_full  [get_bd_pins dcmd_fifo/prog_full] \
  [get_bd_pins ue_pdsch_dec_ctl/dcmd_afull]
  connect_bd_net -net ddr4_0_c0_ddr4_ui_clk  [get_bd_pins ddr4_0/c0_ddr4_ui_clk] \
  [get_bd_pins rst_ddr4/slowest_sync_clk] \
  [get_bd_pins cc_sbrd/m_axi_aclk] \
  [get_bd_pins cc_sbwr/m_axi_aclk] \
  [get_bd_pins cc_plwr/m_axi_aclk] \
  [get_bd_pins cc_dm/m_axi_aclk] \
  [get_bd_pins sc_ddr4/aclk] \
  [get_bd_pins cc_fp/m_axi_aclk]
  connect_bd_net -net ddr4_0_c0_ddr4_ui_clk_sync_rst  [get_bd_pins ddr4_0/c0_ddr4_ui_clk_sync_rst] \
  [get_bd_pins rst_ddr4/ext_reset_in] \
  [get_bd_pins ddr_stat/ui_rst]
  connect_bd_net -net ddr4_0_c0_init_calib_complete  [get_bd_pins ddr4_0/c0_init_calib_complete] \
  [get_bd_pins rst_ddr4/dcm_locked] \
  [get_bd_pins ddr_stat/calib_done]
  connect_bd_net -net ddr_clk_bufg_BUFG_O  [get_bd_pins ddr_clk_bufg/BUFG_O] \
  [get_bd_pins ddr4_0/c0_sys_clk_i]
  connect_bd_net -net ddr_clk_ibuf_IBUF_OUT  [get_bd_pins ddr_clk_ibuf/IBUF_OUT] \
  [get_bd_pins ddr_clk_bufg/BUFG_I]
  connect_bd_net -net ddr_rst_inv_o  [get_bd_pins ddr_rst_inv/o] \
  [get_bd_pins ddr4_0/sys_rst]
  connect_bd_net -net ddr_stat_stat  [get_bd_pins ddr_stat/stat] \
  [get_bd_pins gpio_ddr/gpio_io_i]
  connect_bd_net -net din0_fifo_prog_full  [get_bd_pins din0_fifo/prog_full] \
  [get_bd_pins din_af/din0_pf]
  connect_bd_net -net din1_fifo_prog_full  [get_bd_pins din1_fifo/prog_full] \
  [get_bd_pins din_af/din1_pf]
  connect_bd_net -net din_af_afull  [get_bd_pins din_af/afull] \
  [get_bd_pins du_ldpc_feed/din_afull]
  connect_bd_net -net drain_fifo_prog_full  [get_bd_pins drain_fifo/prog_full] \
  [get_bd_pins du_harq_comb/drain_afull]
  connect_bd_net -net drop_cat_dout  [get_bd_pins drop_cat/dout] \
  [get_bd_pins ovf_cdc/src_cnt]
  connect_bd_net -net e_fifo_prog_full  [get_bd_pins e_fifo/prog_full] \
  [get_bd_pins du_deint/e_afull]
  connect_bd_net -net e_z29_dout  [get_bd_pins e_z29/dout] \
  [get_bd_pins ue_rarb/c_req]
  connect_bd_net -net e_z8_dout  [get_bd_pins e_z8/dout] \
  [get_bd_pins ue_rarb/c_req_seq] \
  [get_bd_pins ue_rarb/c_done_seq]
  connect_bd_net -net e_zero_dout  [get_bd_pins e_zero/dout] \
  [get_bd_pins ue_fft/re_afull] \
  [get_bd_pins trx_ctrl/raw_ul] \
  [get_bd_pins trx_ctrl/raw_fp] \
  [get_bd_pins ue_txmux/cap_TVALID] \
  [get_bd_pins u8_mux/sel]
  connect_bd_net -net ev_fifo_prog_full  [get_bd_pins ev_fifo/prog_full] \
  [get_bd_pins du_descr/ev_afull]
  connect_bd_net -net fk_af_dout  [get_bd_pins fk_af/dout] \
  [get_bd_pins ue_fack/afull]
  connect_bd_net -net fk_ba_prog_full  [get_bd_pins fk_ba/prog_full] \
  [get_bd_pins fk_af/In1]
  connect_bd_net -net fk_pc_prog_full  [get_bd_pins fk_pc/prog_full] \
  [get_bd_pins fk_af/In0]
  connect_bd_net -net fk_st_prog_full  [get_bd_pins fk_st/prog_full] \
  [get_bd_pins fk_af/In2]
  connect_bd_net -net fork_cdc_prog_full  [get_bd_pins fork_cdc/prog_full] \
  [get_bd_pins dcifork/f_afull]
  connect_bd_net -net fp_cat_dout  [get_bd_pins fp_cat/dout] \
  [get_bd_pins ue_recmux/fp_st]
  connect_bd_net -net fp_zero32_dout  [get_bd_pins fp_zero32/dout] \
  [get_bd_pins fp_cat/In5] \
  [get_bd_pins fp_cat/In6]
  connect_bd_net -net fresp_fifo_prog_full  [get_bd_pins fresp_fifo/prog_full] \
  [get_bd_pins ul_fbuf/resp_afull]
  connect_bd_net -net fstart_ch_start  [get_bd_pins fstart/ch_start] \
  [get_bd_pins ue_chest/ap_start]
  connect_bd_net -net fstart_eq_start  [get_bd_pins fstart/eq_start] \
  [get_bd_pins ue_pdsch_eq/ap_start]
  connect_bd_net -net fstart_f_done_seq  [get_bd_pins fstart/f_done_seq] \
  [get_bd_pins ue_pdisp/f_done_seq]
  connect_bd_net -net fstart_jobw  [get_bd_pins fstart/jobw] \
  [get_bd_pins ue_pdsch_rd/jobw] \
  [get_bd_pins ue_pdsch_eq/jobw] \
  [get_bd_pins ue_chest/jobw]
  connect_bd_net -net fstart_p_done_seq  [get_bd_pins fstart/p_done_seq] \
  [get_bd_pins ue_rarb/p_done_seq]
  connect_bd_net -net fstart_rd_start  [get_bd_pins fstart/rd_start] \
  [get_bd_pins ue_pdsch_rd/ap_start]
  connect_bd_net -net ibufds_pl_clk_IBUF_OUT  [get_bd_pins ibufds_pl_clk/IBUF_OUT] \
  [get_bd_pins bufg_pl_clk/BUFG_I]
  connect_bd_net -net ibufds_pl_sysref_IBUF_OUT  [get_bd_pins ibufds_pl_sysref/IBUF_OUT] \
  [get_bd_pins synch_sysref/sysref_in]
  connect_bd_net -net idft_ofifo_prog_full  [get_bd_pins idft_ofifo/prog_full] \
  [get_bd_pins du_idft4096/out_afull]
  connect_bd_net -net irq_cat_dout  [get_bd_pins irq_cat/dout] \
  [get_bd_pins zynq_ultra_ps_e/pl_ps_irq0]
  connect_bd_net -net jdx_cnt_out  [get_bd_pins jdx/cnt_out] \
  [get_bd_pins ue_recmux/rxp_jdrop]
  connect_bd_net -net job_cdc_prog_full  [get_bd_pins job_cdc/prog_full] \
  [get_bd_pins ue_rxp/job_afull]
  connect_bd_net -net lane_af_dout  [get_bd_pins lane_af/dout] \
  [get_bd_pins ue_jobdmx/lane_afull]
  connect_bd_net -net ms_fifo_prog_full  [get_bd_pins ms_fifo/prog_full] \
  [get_bd_pins lane_af/In3]
  connect_bd_net -net mstart_ap_start  [get_bd_pins mstart/ap_start] \
  [get_bd_pins ue_meas/ap_start]
  connect_bd_net -net mstart_jobw  [get_bd_pins mstart/jobw] \
  [get_bd_pins ue_meas/jobw]
  connect_bd_net -net mstart_m_done_seq  [get_bd_pins mstart/m_done_seq] \
  [get_bd_pins ue_rarb/m_done_seq]
  connect_bd_net -net now_d8_now_q  [get_bd_pins now_d8/now_q] \
  [get_bd_pins ue_pdsch_dec_ctl/now_clk] \
  [get_bd_pins ue_pdsch_ind/now_clk] \
  [get_bd_pins ue_ldpc_out/now_clk]
  connect_bd_net -net now_d8_slot_q  [get_bd_pins now_d8/slot_q] \
  [get_bd_pins ue_pdsch_dec_ctl/now_slot]
  connect_bd_net -net ocmd_fifo_prog_full  [get_bd_pins ocmd_fifo/prog_full] \
  [get_bd_pins ue_pdsch_dec_ctl/ocmd_afull]
  connect_bd_net -net one_dout  [get_bd_pins one/dout] \
  [get_bd_pins usp_rf_data_converter/s00_axis_tvalid] \
  [get_bd_pins xfft_rx/s_axis_config_tvalid] \
  [get_bd_pins xfft_rx/m_axis_status_tready] \
  [get_bd_pins xfft_tx/s_axis_config_tvalid] \
  [get_bd_pins xfft_tx/m_axis_status_tready] \
  [get_bd_pins tb_dm/m_axis_mm2s_sts_tready] \
  [get_bd_pins ue_pdcch_est/ap_start] \
  [get_bd_pins ue_pdcch_cand/ap_start] \
  [get_bd_pins ue_polar_sc/ap_start] \
  [get_bd_pins ue_polar_ctl/ap_start] \
  [get_bd_pins ue_pdcch_ctl/ap_start] \
  [get_bd_pins ue_ultime2/ap_start] \
  [get_bd_pins ue_prach/ap_start] \
  [get_bd_pins ue_srs/ap_start] \
  [get_bd_pins ue_ulcomp2p/ap_continue] \
  [get_bd_pins ue_ulcomp2p/ap_start]
  connect_bd_net -net ovf_cdc_dst_cnt  [get_bd_pins ovf_cdc/dst_cnt] \
  [get_bd_pins ue_rxpk/macovf16]
  connect_bd_net -net pc_fifo_prog_full  [get_bd_pins pc_fifo/prog_full] \
  [get_bd_pins lane_af/In1]
  connect_bd_net -net pd_fifo_prog_full  [get_bd_pins pd_fifo/prog_full] \
  [get_bd_pins lane_af/In0]
  connect_bd_net -net pl_af_or_o  [get_bd_pins pl_af_or/o] \
  [get_bd_pins ue_ldpc_out/pl_afull]
  connect_bd_net -net plcmd_fifo_prog_full  [get_bd_pins plcmd_fifo/prog_full] \
  [get_bd_pins pl_af_or/a]
  connect_bd_net -net pldata_fifo_prog_full  [get_bd_pins pldata_fifo/prog_full] \
  [get_bd_pins pl_af_or/b]
  connect_bd_net -net pps_in_1  [get_bd_ports pps_in] \
  [get_bd_pins ue_time/pps]
  connect_bd_net -net rdcmd_fifo_prog_full  [get_bd_pins rdcmd_fifo/prog_full] \
  [get_bd_pins du_harq_comb/rdcmd_afull]
  connect_bd_net -net rec_cdc_prog_full  [get_bd_pins rec_cdc/prog_full] \
  [get_bd_pins ue_recmux/out_afull]
  connect_bd_net -net rec_fifo_prog_full  [get_bd_pins rec_fifo/prog_full] \
  [get_bd_pins ue_pdsch_dec_ctl/rec_afull]
  connect_bd_net -net recout_fifo_prog_full  [get_bd_pins recout_fifo/prog_full] \
  [get_bd_pins ue_pdsch_ind/out_afull]
  connect_bd_net -net ref_fifo_prog_full  [get_bd_pins ref_fifo/prog_full] \
  [get_bd_pins ue_refork/host_afull]
  connect_bd_net -net rf_clk_ctrl_gpio_io_o  [get_bd_pins rf_clk_ctrl/gpio_io_o] \
  [get_bd_pins clk_rf/resetn]
  connect_bd_net -net ring_cdc_prog_full  [get_bd_pins ring_cdc/prog_full] \
  [get_bd_pins ue_refork/ring_afull]
  connect_bd_net -net ring_mem_rq  [get_bd_pins ring_mem/rq] \
  [get_bd_pins ue_meas/grid_q0] \
  [get_bd_pins ue_pdsch_rd/grid_q0]
  connect_bd_net -net ring_rd_ra  [get_bd_pins ring_rd/ra] \
  [get_bd_pins ring_mem/ra]
  connect_bd_net -net ring_rd_rce  [get_bd_pins ring_rd/rce] \
  [get_bd_pins ring_mem/rce]
  connect_bd_net -net ring_rx_fifo_prog_full  [get_bd_pins ring_rx_fifo/prog_full] \
  [get_bd_pins ue_ringr/out_afull]
  connect_bd_net -net ring_tcnt_tnow  [get_bd_pins ring_tcnt/tnow] \
  [get_bd_pins ue_ringw/tnow]
  connect_bd_net -net ring_tx_fifo_axis_rd_data_count  [get_bd_pins ring_tx_fifo/axis_rd_data_count] \
  [get_bd_pins rtf_cnt/Din]
  connect_bd_net -net ring_z16_dout  [get_bd_pins ring_z16/dout] \
  [get_bd_pins drop_cat/In1]
  connect_bd_net -net ring_z_dout  [get_bd_pins ring_z/dout] \
  [get_bd_pins ue_ringw/rst_r] \
  [get_bd_pins ue_ringr/rst_r]
  connect_bd_net -net ringclr_clr  [get_bd_pins ringclr/clr] \
  [get_bd_pins ue_rering/clr]
  connect_bd_net -net rp_fifo_prog_full  [get_bd_pins rp_fifo/prog_full] \
  [get_bd_pins lane_af/In4]
  connect_bd_net -net rst_d8_peripheral_aresetn  [get_bd_pins rst_d8/peripheral_aresetn] \
  [get_bd_pins sd_fec_dec0/reset_n] \
  [get_bd_pins sd_fec_dec1/reset_n] \
  [get_bd_pins cc_d8/m_axi_aresetn] \
  [get_bd_pins sc_d8/aresetn] \
  [get_bd_pins rec_cdc/s_axis_aresetn] \
  [get_bd_pins rp_fifo/s_axis_aresetn] \
  [get_bd_pins rp_mux/rst_n] \
  [get_bd_pins ring_bc/aresetn] \
  [get_bd_pins dmcmd/rst_n] \
  [get_bd_pins tb_dm/m_axi_mm2s_aresetn] \
  [get_bd_pins tb_dm/m_axis_mm2s_cmdsts_aresetn] \
  [get_bd_pins cc_dm/s_axi_aresetn] \
  [get_bd_pins cc_sbrd/s_axi_aresetn] \
  [get_bd_pins cc_sbwr/s_axi_aresetn] \
  [get_bd_pins cc_plwr/s_axi_aresetn] \
  [get_bd_pins du_descr/ap_rst_n] \
  [get_bd_pins du_deint/ap_rst_n] \
  [get_bd_pins du_harq_comb/ap_rst_n] \
  [get_bd_pins du_ldpc_feed/ap_rst_n] \
  [get_bd_pins du_sbuf_rd/ap_rst_n] \
  [get_bd_pins du_sbuf_wr/ap_rst_n] \
  [get_bd_pins ev_fifo/s_axis_aresetn] \
  [get_bd_pins body_fifo/s_axis_aresetn] \
  [get_bd_pins dcmd_fifo/s_axis_aresetn] \
  [get_bd_pins cbd_fifo/s_axis_aresetn] \
  [get_bd_pins ocmd_fifo/s_axis_aresetn] \
  [get_bd_pins rec_fifo/s_axis_aresetn] \
  [get_bd_pins e_fifo/s_axis_aresetn] \
  [get_bd_pins rdcmd_fifo/s_axis_aresetn] \
  [get_bd_pins rddata_fifo/s_axis_aresetn] \
  [get_bd_pins drain_fifo/s_axis_aresetn] \
  [get_bd_pins cbd2_fifo/s_axis_aresetn] \
  [get_bd_pins wrcmd_fifo/s_axis_aresetn] \
  [get_bd_pins wrdata_fifo/s_axis_aresetn] \
  [get_bd_pins cbd3_fifo/s_axis_aresetn] \
  [get_bd_pins ctrl0_fifo/s_axis_aresetn] \
  [get_bd_pins ctrl1_fifo/s_axis_aresetn] \
  [get_bd_pins din0_fifo/s_axis_aresetn] \
  [get_bd_pins din1_fifo/s_axis_aresetn] \
  [get_bd_pins stat0_fifo/s_axis_aresetn] \
  [get_bd_pins stat1_fifo/s_axis_aresetn] \
  [get_bd_pins dout0_fifo/s_axis_aresetn] \
  [get_bd_pins dout1_fifo/s_axis_aresetn] \
  [get_bd_pins plcmd_fifo/s_axis_aresetn] \
  [get_bd_pins pldata_fifo/s_axis_aresetn] \
  [get_bd_pins tbres_fifo/s_axis_aresetn] \
  [get_bd_pins recout_fifo/s_axis_aresetn] \
  [get_bd_pins llr_fifo/s_axis_aresetn] \
  [get_bd_pins bjob_fifo/s_axis_aresetn] \
  [get_bd_pins ue_pdsch_dec_ctl/ap_rst_n] \
  [get_bd_pins ue_pdsch_ind/ap_rst_n] \
  [get_bd_pins ue_rarb/ap_rst_n] \
  [get_bd_pins ue_rering/ap_rst_n] \
  [get_bd_pins rstgen/d8_rstn] \
  [get_bd_pins ue_cbtap/ap_rst_n] \
  [get_bd_pins du_pl_wr/ap_rst_n] \
  [get_bd_pins pldone_fifo/s_axis_aresetn] \
  [get_bd_pins ue_ldpc_out/ap_rst_n] \
  [get_bd_pins tbfork/rst_n] \
  [get_bd_pins ue_jobdmx/ap_rst_n] \
  [get_bd_pins ue_recmux/ap_rst_n]
  connect_bd_net -net rst_ddr4_peripheral_aresetn  [get_bd_pins rst_ddr4/peripheral_aresetn] \
  [get_bd_pins ddr4_0/c0_ddr4_aresetn] \
  [get_bd_pins cc_sbrd/m_axi_aresetn] \
  [get_bd_pins cc_sbwr/m_axi_aresetn] \
  [get_bd_pins cc_plwr/m_axi_aresetn] \
  [get_bd_pins cc_dm/m_axi_aresetn] \
  [get_bd_pins sc_ddr4/aresetn] \
  [get_bd_pins cc_fp/m_axi_aresetn]
  connect_bd_net -net rst_ps_peripheral_aresetn  [get_bd_pins rst_ps/peripheral_aresetn] \
  [get_bd_pins cc_iq/s_axi_aresetn] \
  [get_bd_pins cc_ul/s_axi_aresetn] \
  [get_bd_pins cc_d8/s_axi_aresetn] \
  [get_bd_pins usp_rf_data_converter/s_axi_aresetn] \
  [get_bd_pins rf_clk_ctrl/s_axi_aresetn] \
  [get_bd_pins sc_ctrl/aresetn] \
  [get_bd_pins gpio_ddr/s_axi_aresetn]
  connect_bd_net -net rst_rf_peripheral_aresetn  [get_bd_pins rst_rf/peripheral_aresetn] \
  [get_bd_pins cc_iq/m_axi_aresetn] \
  [get_bd_pins sc_rf/aresetn] \
  [get_bd_pins cc_ul/m_axi_aresetn] \
  [get_bd_pins sc_ul/aresetn] \
  [get_bd_pins usp_rf_data_converter/s0_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/s1_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/s2_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/s3_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/m0_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/m1_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/m2_axis_aresetn] \
  [get_bd_pins usp_rf_data_converter/m3_axis_aresetn] \
  [get_bd_pins ue_time/ap_rst_n] \
  [get_bd_pins ue_hb/ap_rst_n] \
  [get_bd_pins ue_rxpk/ap_rst_n] \
  [get_bd_pins ue_txmux/ap_rst_n] \
  [get_bd_pins trx_ctrl/ap_rst_n] \
  [get_bd_pins ue_fft/ap_rst_n] \
  [get_bd_pins ue_ifft/ap_rst_n] \
  [get_bd_pins xfft_rx_rs/aresetn] \
  [get_bd_pins xfft_tx_rs/aresetn] \
  [get_bd_pins ref_fifo/s_axis_aresetn] \
  [get_bd_pins rxf_fifo/s_axis_aresetn] \
  [get_bd_pins job_cdc/s_axis_aresetn] \
  [get_bd_pins ring_cdc/s_axis_aresetn] \
  [get_bd_pins tick_cdc/s_axis_aresetn] \
  [get_bd_pins ue_prach_xu_ctl/s_axi_aresetn] \
  [get_bd_pins ue_prach_ru_ctl/s_axi_aresetn] \
  [get_bd_pins ue_srs_seq_ctl/s_axi_aresetn] \
  [get_bd_pins rstgen/rf_rstn] \
  [get_bd_pins ue_txs/ap_rst_n] \
  [get_bd_pins ue_prtx/ap_rst_n] \
  [get_bd_pins crca_fifo/s_axis_aresetn] \
  [get_bd_pins crcb_fifo/s_axis_aresetn] \
  [get_bd_pins ue_rxp/ap_rst_n] \
  [get_bd_pins ue_refork/ap_rst_n] \
  [get_bd_pins ue_ulsrc/ap_rst_n] \
  [get_bd_pins ulgrec_drop/rst_n_sys] \
  [get_bd_pins ring_tx_fifo/s_axis_aresetn] \
  [get_bd_pins slot_strobe/rst_n] \
  [get_bd_pins rs_tx_rf/aresetn] \
  [get_bd_pins rs_rx_rf/aresetn]
  connect_bd_net -net rst_ring_peripheral_aresetn  [get_bd_pins rst_ring/peripheral_aresetn] \
  [get_bd_pins ring_rx_fifo/s_axis_aresetn] \
  [get_bd_pins ue_ringw/ap_rst_n] \
  [get_bd_pins ue_ringr/ap_rst_n] \
  [get_bd_pins ring_tcnt/rst_n] \
  [get_bd_pins sc_hp/aresetn] \
  [get_bd_pins rs_rw_ctl/aresetn] \
  [get_bd_pins rs_rr_ctl/aresetn] \
  [get_bd_pins rs_tx_ring/aresetn] \
  [get_bd_pins rs_rx_ring/aresetn]
  connect_bd_net -net rstgen_rst_rec  [get_bd_pins rstgen/rst_rec] \
  [get_bd_pins ue_recmux/rst_rec]
  connect_bd_net -net rstgen_rstn_ms  [get_bd_pins rstgen/rstn_ms] \
  [get_bd_pins ms_fifo/s_axis_aresetn] \
  [get_bd_pins meas_rec_fifo/s_axis_aresetn] \
  [get_bd_pins ms_dw/aresetn] \
  [get_bd_pins mstart/rst_n] \
  [get_bd_pins lostw/rst_n] \
  [get_bd_pins u8_mux/rst_n] \
  [get_bd_pins ue_meas/ap_rst_n]
  connect_bd_net -net rstgen_rstn_pc  [get_bd_pins rstgen/rstn_pc] \
  [get_bd_pins ue_pdcch_est/ap_rst_n] \
  [get_bd_pins ue_pdcch_cand/ap_rst_n] \
  [get_bd_pins ue_polar_sc/ap_rst_n] \
  [get_bd_pins pc_fifo/s_axis_aresetn] \
  [get_bd_pins u6_rdc/s_axis_aresetn] \
  [get_bd_pins u6_re/s_axis_aresetn] \
  [get_bd_pins u6_ecmd/s_axis_aresetn] \
  [get_bd_pins u6_ests/s_axis_aresetn] \
  [get_bd_pins u6_ccmd/s_axis_aresetn] \
  [get_bd_pins u6_llr/s_axis_aresetn] \
  [get_bd_pins u6_d/s_axis_aresetn] \
  [get_bd_pins u6_preq/s_axis_aresetn] \
  [get_bd_pins u6_pcfg/s_axis_aresetn] \
  [get_bd_pins u6_u/s_axis_aresetn] \
  [get_bd_pins u6_res/s_axis_aresetn] \
  [get_bd_pins u6_rec/s_axis_aresetn] \
  [get_bd_pins ue_polar_ctl/ap_rst_n] \
  [get_bd_pins ue_pdcch_cbrd/ap_rst_n] \
  [get_bd_pins ue_pdcch_ctl/ap_rst_n] \
  [get_bd_pins u6_rds/s_axis_aresetn] \
  [get_bd_pins dcifork/rst_n]
  connect_bd_net -net rstgen_rstn_pd  [get_bd_pins rstgen/rstn_pd] \
  [get_bd_pins pd_fifo/s_axis_aresetn] \
  [get_bd_pins idft_ofifo/s_axis_aresetn] \
  [get_bd_pins mrec_fifo/s_axis_aresetn] \
  [get_bd_pins fstart/rst_n] \
  [get_bd_pins ue_pdsch_rd/ap_rst_n] \
  [get_bd_pins ue_pdsch_eq/ap_rst_n] \
  [get_bd_pins ue_chest/ap_rst_n] \
  [get_bd_pins du_idft4096/ap_rst_n] \
  [get_bd_pins ue_pdisp/ap_rst_n]
  connect_bd_net -net rstgen_rstn_ul  [get_bd_pins rstgen/rstn_ul] \
  [get_bd_pins sd_fec_enc/reset_n] \
  [get_bd_pins ue_ulsch_back/ap_rst_n] \
  [get_bd_pins ue_pucch/ap_rst_n] \
  [get_bd_pins ulfe_fifo/s_axis_aresetn] \
  [get_bd_pins ulmp_fifo/s_axis_aresetn] \
  [get_bd_pins ulpc_fifo/s_axis_aresetn] \
  [get_bd_pins ulpr_fifo/s_axis_aresetn] \
  [get_bd_pins ulsr_fifo/s_axis_aresetn] \
  [get_bd_pins ulcc_fifo/s_axis_aresetn] \
  [get_bd_pins ultm_fifo/s_axis_aresetn] \
  [get_bd_pins par_fifo/s_axis_aresetn] \
  [get_bd_pins fdesc_fifo/s_axis_aresetn] \
  [get_bd_pins f_fifo/s_axis_aresetn] \
  [get_bd_pins freq_fifo/s_axis_aresetn] \
  [get_bd_pins grid_fifo/s_axis_aresetn] \
  [get_bd_pins srs_fifo/s_axis_aresetn] \
  [get_bd_pins pucch_fifo/s_axis_aresetn] \
  [get_bd_pins um_fifo/s_axis_aresetn] \
  [get_bd_pins ut_fifo/s_axis_aresetn] \
  [get_bd_pins symh_fifo/s_axis_aresetn] \
  [get_bd_pins res_fifo/s_axis_aresetn] \
  [get_bd_pins prec_fifo/s_axis_aresetn] \
  [get_bd_pins prb_fifo/s_axis_aresetn] \
  [get_bd_pins fresp_fifo/s_axis_aresetn] \
  [get_bd_pins ulst_cdc/s_axis_aresetn] \
  [get_bd_pins dlsch_front/ap_rst_n] \
  [get_bd_pins ue_prtx/ul_rstn] \
  [get_bd_pins ue_ultime2/ap_rst_n] \
  [get_bd_pins ue_ulsrc/ul_rstn] \
  [get_bd_pins ue_prach/ap_rst_n] \
  [get_bd_pins ue_srs/ap_rst_n] \
  [get_bd_pins ue_ulcomp2p/ap_rst_n] \
  [get_bd_pins ue_ulst_mux/ap_rst_n] \
  [get_bd_pins ue_pucmux_d/ap_rst_n] \
  [get_bd_pins ue_pucmux_r/ap_rst_n] \
  [get_bd_pins fk_pc/s_axis_aresetn] \
  [get_bd_pins fk_ba/s_axis_aresetn] \
  [get_bd_pins fk_st/s_axis_aresetn] \
  [get_bd_pins fk_breq/s_axis_aresetn] \
  [get_bd_pins bre_fifo/s_axis_aresetn] \
  [get_bd_pins ue_fack/ap_rst_n] \
  [get_bd_pins ue_ul_job/ap_rst_n] \
  [get_bd_pins ue_ulgrant/ap_rst_n] \
  [get_bd_pins ue_ulstage/ap_rst_n] \
  [get_bd_pins ulgrec_drop/rst_n] \
  [get_bd_pins ulg_cdc/s_axis_aresetn] \
  [get_bd_pins job_g/s_axis_aresetn] \
  [get_bd_pins dir_q/s_axis_aresetn] \
  [get_bd_pins fp_xbar/aresetn] \
  [get_bd_pins cc_fp/s_axi_aresetn] \
  [get_bd_pins ul_fbuf/ap_rst_n] \
  [get_bd_pins ue_pusch_map/ap_rst_n]
  connect_bd_net -net rstgen_rstn_ul8  [get_bd_pins rstgen/rstn_ul8] \
  [get_bd_pins ul_cdc/s_axis_aresetn] \
  [get_bd_pins uci_cdc/s_axis_aresetn] \
  [get_bd_pins tbev_cdc/s_axis_aresetn] \
  [get_bd_pins tbfork/ul_rstn] \
  [get_bd_pins dcifork/ul_rstn] \
  [get_bd_pins fork_cdc/s_axis_aresetn] \
  [get_bd_pins stg_cdc/s_axis_aresetn]
  connect_bd_net -net rstgen_srst_ring  [get_bd_pins rstgen/srst_ring] \
  [get_bd_pins ue_refork/srst]
  connect_bd_net -net rtf_cnt_Dout  [get_bd_pins rtf_cnt/Dout] \
  [get_bd_pins ue_ringw/fifo_cnt]
  connect_bd_net -net rxf_fifo_prog_full  [get_bd_pins rxf_fifo/prog_full] \
  [get_bd_pins ue_rxpk/rx_afull]
  connect_bd_net -net slot_strobe_strobe  [get_bd_pins slot_strobe/strobe] \
  [get_bd_pins irq_cat/In2]
  connect_bd_net -net slotx_grid_v  [get_bd_pins slotx/grid_v] \
  [get_bd_pins ringclr/grid_v] \
  [get_bd_pins ue_rarb/grid_v] \
  [get_bd_pins ue_jobdmx/grid_v]
  connect_bd_net -net slotx_slot_g  [get_bd_pins slotx/slot_g] \
  [get_bd_pins ue_jobdmx/slot_g]
  connect_bd_net -net stg_cdc_prog_full  [get_bd_pins stg_cdc/prog_full] \
  [get_bd_pins lane_af/In6]
  connect_bd_net -net synch_sysref_user_sysref  [get_bd_pins synch_sysref/user_sysref] \
  [get_bd_pins usp_rf_data_converter/user_sysref_dac] \
  [get_bd_pins usp_rf_data_converter/user_sysref_adc]
  connect_bd_net -net tb_dm_m_axis_mm2s_sts_tdata  [get_bd_pins tb_dm/m_axis_mm2s_sts_tdata] \
  [get_bd_pins ue_recmux/dm_sts]
  connect_bd_net -net tb_dm_m_axis_mm2s_sts_tvalid  [get_bd_pins tb_dm/m_axis_mm2s_sts_tvalid] \
  [get_bd_pins ue_recmux/dm_sts_vld]
  connect_bd_net -net tb_dm_mm2s_err  [get_bd_pins tb_dm/mm2s_err] \
  [get_bd_pins ue_recmux/dm_err]
  connect_bd_net -net tbev_cdc_prog_full  [get_bd_pins tbev_cdc/prog_full] \
  [get_bd_pins tbfork/ev_afull]
  connect_bd_net -net tbfork_n_drop  [get_bd_pins tbfork/n_drop] \
  [get_bd_pins ue_recmux/fk_drop]
  connect_bd_net -net tbfork_n_ev  [get_bd_pins tbfork/n_ev] \
  [get_bd_pins ue_recmux/fk_ev]
  connect_bd_net -net tbres_fifo_prog_full  [get_bd_pins tbres_fifo/prog_full] \
  [get_bd_pins ue_ldpc_out/tbres_afull]
  connect_bd_net -net tick_cdc_prog_full  [get_bd_pins tick_cdc/prog_full] \
  [get_bd_pins ue_refork/tick_afull]
  connect_bd_net -net trx_ctrl_pins  [get_bd_pins trx_ctrl/pins] \
  [get_bd_ports pmod0]
  connect_bd_net -net u6_rds_prog_full  [get_bd_pins u6_rds/prog_full] \
  [get_bd_pins ue_pdcch_cbrd/rs_afull]
  connect_bd_net -net u6_re_prog_full  [get_bd_pins u6_re/prog_full] \
  [get_bd_pins ue_pdcch_cbrd/re_afull]
  connect_bd_net -net uci_cdc_prog_full  [get_bd_pins uci_cdc/prog_full] \
  [get_bd_pins lane_af/In5]
  connect_bd_net -net ue_cbtap_mem_address0  [get_bd_pins ue_cbtap/mem_address0] \
  [get_bd_pins cb_mem/wa]
  connect_bd_net -net ue_cbtap_mem_ce0  [get_bd_pins ue_cbtap/mem_ce0] \
  [get_bd_pins cb_mem/wce]
  connect_bd_net -net ue_cbtap_mem_d0  [get_bd_pins ue_cbtap/mem_d0] \
  [get_bd_pins cb_mem/wd]
  connect_bd_net -net ue_cbtap_mem_we0  [get_bd_pins ue_cbtap/mem_we0] \
  [get_bd_pins cb_mem/wwe]
  connect_bd_net -net ue_cbtap_n_bad  [get_bd_pins ue_cbtap/n_bad] \
  [get_bd_pins ue_recmux/xc1]
  connect_bd_net -net ue_cbtap_n_sym  [get_bd_pins ue_cbtap/n_sym] \
  [get_bd_pins ue_recmux/cbtap_nsym]
  connect_bd_net -net ue_cbtap_tag0  [get_bd_pins ue_cbtap/tag0] \
  [get_bd_pins ue_pdcch_cbrd/tag0]
  connect_bd_net -net ue_cbtap_tag1  [get_bd_pins ue_cbtap/tag1] \
  [get_bd_pins ue_pdcch_cbrd/tag1]
  connect_bd_net -net ue_chest_ap_done  [get_bd_pins ue_chest/ap_done] \
  [get_bd_pins fstart/ch_done] \
  [get_bd_pins ue_recmux/ch_done]
  connect_bd_net -net ue_chest_ap_idle  [get_bd_pins ue_chest/ap_idle] \
  [get_bd_pins ue_recmux/ch_idle]
  connect_bd_net -net ue_chest_ap_ready  [get_bd_pins ue_chest/ap_ready] \
  [get_bd_pins fstart/ch_ready]
  connect_bd_net -net ue_chest_chbuf_address0  [get_bd_pins ue_chest/chbuf_address0] \
  [get_bd_pins chbuf_mem/wa]
  connect_bd_net -net ue_chest_chbuf_ce0  [get_bd_pins ue_chest/chbuf_ce0] \
  [get_bd_pins chbuf_mem/wce]
  connect_bd_net -net ue_chest_chbuf_d0  [get_bd_pins ue_chest/chbuf_d0] \
  [get_bd_pins chbuf_mem/wd]
  connect_bd_net -net ue_chest_chbuf_we0  [get_bd_pins ue_chest/chbuf_we0] \
  [get_bd_pins chbuf_mem/wwe]
  connect_bd_net -net ue_chest_fft2048_o  [get_bd_pins ue_chest/fft2048_o] \
  [get_bd_pins du_idft4096/n2048]
  connect_bd_net -net ue_fack_en_o  [get_bd_pins ue_fack/en_o] \
  [get_bd_pins ue_pucmux_d/fk] \
  [get_bd_pins ue_pucmux_r/fk] \
  [get_bd_pins ue_ul_job/fk]
  connect_bd_net -net ue_fft_fft_cfg  [get_bd_pins ue_fft/fft_cfg] \
  [get_bd_pins xfft_rx/s_axis_config_tdata]
  connect_bd_net -net ue_fft_fft_rstn  [get_bd_pins ue_fft/fft_rstn] \
  [get_bd_pins xfft_rx/aresetn]
  connect_bd_net -net ue_fft_iq_en  [get_bd_pins ue_fft/iq_en] \
  [get_bd_pins ue_rxpk/iq_en]
  connect_bd_net -net ue_hb_gate  [get_bd_pins ue_hb/gate] \
  [get_bd_pins trx_ctrl/raw_tx]
  connect_bd_net -net ue_hb_rxo  [get_bd_pins ue_hb/rxo] \
  [get_bd_pins ue_rxpk/rxo] \
  [get_bd_pins ue_fft/rxo] \
  [get_bd_pins ue_refork/rxo]
  connect_bd_net -net ue_ifft_fft_cfg  [get_bd_pins ue_ifft/fft_cfg] \
  [get_bd_pins xfft_tx/s_axis_config_tdata]
  connect_bd_net -net ue_ifft_fft_rstn  [get_bd_pins ue_ifft/fft_rstn] \
  [get_bd_pins xfft_tx/aresetn] \
  [get_bd_pins ue_prtx/fft_rstn]
  connect_bd_net -net ue_ifft_pw_out  [get_bd_pins ue_ifft/pw_out] \
  [get_bd_pins ue_txs/pw]
  connect_bd_net -net ue_ifft_txo_out  [get_bd_pins ue_ifft/txo_out] \
  [get_bd_pins ue_hb/txi]
  connect_bd_net -net ue_jobdmx_jd_cnt  [get_bd_pins ue_jobdmx/jd_cnt] \
  [get_bd_pins ue_recmux/jd_cnt]
  connect_bd_net -net ue_jobdmx_jd_scnt  [get_bd_pins ue_jobdmx/jd_scnt] \
  [get_bd_pins fp_cat/In0]
  connect_bd_net -net ue_jobdmx_jd_ucnt  [get_bd_pins ue_jobdmx/jd_ucnt] \
  [get_bd_pins ue_recmux/jd_ucnt]
  connect_bd_net -net ue_jobdmx_replay_mode  [get_bd_pins ue_jobdmx/replay_mode] \
  [get_bd_pins rp_mux/sel] \
  [get_bd_pins ringclr/replay_mode] \
  [get_bd_pins ue_rarb/replay_mode]
  connect_bd_net -net ue_jobdmx_rst_o  [get_bd_pins ue_jobdmx/rst_o] \
  [get_bd_pins ringclr/rst_o] \
  [get_bd_pins rstgen/rst_o]
  connect_bd_net -net ue_jobdmx_stats_ctl  [get_bd_pins ue_jobdmx/stats_ctl] \
  [get_bd_pins ue_recmux/stats_ctl]
  connect_bd_net -net ue_jobdmx_ul_ts  [get_bd_pins ue_jobdmx/ul_ts]
  connect_bd_net -net ue_ldpc_out_abort_seq  [get_bd_pins ue_ldpc_out/abort_seq] \
  [get_bd_pins du_ldpc_feed/abort_seq]
  connect_bd_net -net ue_ldpc_out_abort_valid  [get_bd_pins ue_ldpc_out/abort_valid] \
  [get_bd_pins du_ldpc_feed/abort_valid]
  connect_bd_net -net ue_meas_ap_done  [get_bd_pins ue_meas/ap_done] \
  [get_bd_pins mstart/ap_done]
  connect_bd_net -net ue_meas_ap_ready  [get_bd_pins ue_meas/ap_ready] \
  [get_bd_pins mstart/ap_ready]
  connect_bd_net -net ue_meas_grid_address0  [get_bd_pins ue_meas/grid_address0] \
  [get_bd_pins ring_rd/m_a]
  connect_bd_net -net ue_meas_grid_ce0  [get_bd_pins ue_meas/grid_ce0] \
  [get_bd_pins ring_rd/m_ce]
  connect_bd_net -net ue_pdcch_cbrd_mem_address0  [get_bd_pins ue_pdcch_cbrd/mem_address0] \
  [get_bd_pins cb_mem/ra]
  connect_bd_net -net ue_pdcch_cbrd_mem_ce0  [get_bd_pins ue_pdcch_cbrd/mem_ce0] \
  [get_bd_pins cb_mem/rce]
  connect_bd_net -net ue_pdcch_cbrd_n_late  [get_bd_pins ue_pdcch_cbrd/n_late] \
  [get_bd_pins ue_recmux/xc2]
  connect_bd_net -net ue_pdcch_cbrd_n_miss  [get_bd_pins ue_pdcch_cbrd/n_miss] \
  [get_bd_pins ue_recmux/xc0]
  connect_bd_net -net ue_pdcch_cbrd_n_rd  [get_bd_pins ue_pdcch_cbrd/n_rd] \
  [get_bd_pins ue_recmux/cbrd_nrd]
  connect_bd_net -net ue_pdcch_cbrd_n_tmo  [get_bd_pins ue_pdcch_cbrd/n_tmo] \
  [get_bd_pins ue_recmux/xc3]
  connect_bd_net -net ue_pdisp_f_bank  [get_bd_pins ue_pdisp/f_bank] \
  [get_bd_pins ue_recmux/pdisp_fbank]
  connect_bd_net -net ue_pdisp_f_jobw  [get_bd_pins ue_pdisp/f_jobw] \
  [get_bd_pins fstart/f_jobw]
  connect_bd_net -net ue_pdisp_f_seq  [get_bd_pins ue_pdisp/f_seq] \
  [get_bd_pins fstart/f_seq]
  connect_bd_net -net ue_pdisp_p_req  [get_bd_pins ue_pdisp/p_req] \
  [get_bd_pins ue_rarb/p_req]
  connect_bd_net -net ue_pdisp_p_req_seq  [get_bd_pins ue_pdisp/p_req_seq] \
  [get_bd_pins ue_rarb/p_req_seq]
  connect_bd_net -net ue_pdsch_eq_ap_done  [get_bd_pins ue_pdsch_eq/ap_done] \
  [get_bd_pins fstart/eq_done] \
  [get_bd_pins ue_recmux/eq_done]
  connect_bd_net -net ue_pdsch_eq_ap_idle  [get_bd_pins ue_pdsch_eq/ap_idle] \
  [get_bd_pins ue_recmux/eq_idle]
  connect_bd_net -net ue_pdsch_eq_ap_ready  [get_bd_pins ue_pdsch_eq/ap_ready] \
  [get_bd_pins fstart/eq_ready]
  connect_bd_net -net ue_pdsch_eq_chbuf_address0  [get_bd_pins ue_pdsch_eq/chbuf_address0] \
  [get_bd_pins chbuf_mem/ra]
  connect_bd_net -net ue_pdsch_eq_chbuf_ce0  [get_bd_pins ue_pdsch_eq/chbuf_ce0] \
  [get_bd_pins chbuf_mem/rce]
  connect_bd_net -net ue_pdsch_eq_g_err  [get_bd_pins ue_pdsch_eq/g_err] \
  [get_bd_pins ue_recmux/eq_gerr]
  connect_bd_net -net ue_pdsch_eq_g_err_ap_vld  [get_bd_pins ue_pdsch_eq/g_err_ap_vld] \
  [get_bd_pins ue_recmux/eq_gerr_vld]
  connect_bd_net -net ue_pdsch_eq_lvl  [get_bd_pins ue_pdsch_eq/lvl] \
  [get_bd_pins ue_recmux/eq_lvl]
  connect_bd_net -net ue_pdsch_eq_lvl_ap_vld  [get_bd_pins ue_pdsch_eq/lvl_ap_vld] \
  [get_bd_pins ue_recmux/eq_lvl_vld]
  connect_bd_net -net ue_pdsch_eq_n_beats  [get_bd_pins ue_pdsch_eq/n_beats] \
  [get_bd_pins ue_recmux/eq_nbeats]
  connect_bd_net -net ue_pdsch_eq_n_beats_ap_vld  [get_bd_pins ue_pdsch_eq/n_beats_ap_vld] \
  [get_bd_pins ue_recmux/eq_nbeats_vld]
  connect_bd_net -net ue_pdsch_eq_n_re  [get_bd_pins ue_pdsch_eq/n_re] \
  [get_bd_pins ue_recmux/eq_nre]
  connect_bd_net -net ue_pdsch_eq_n_re_ap_vld  [get_bd_pins ue_pdsch_eq/n_re_ap_vld] \
  [get_bd_pins ue_recmux/eq_nre_vld]
  connect_bd_net -net ue_pdsch_rd_ap_done  [get_bd_pins ue_pdsch_rd/ap_done] \
  [get_bd_pins fstart/rd_done] \
  [get_bd_pins ue_recmux/rd_done]
  connect_bd_net -net ue_pdsch_rd_ap_idle  [get_bd_pins ue_pdsch_rd/ap_idle] \
  [get_bd_pins ue_recmux/rd_idle]
  connect_bd_net -net ue_pdsch_rd_ap_ready  [get_bd_pins ue_pdsch_rd/ap_ready] \
  [get_bd_pins fstart/rd_ready]
  connect_bd_net -net ue_pdsch_rd_grid_address0  [get_bd_pins ue_pdsch_rd/grid_address0] \
  [get_bd_pins ring_rd/p_a]
  connect_bd_net -net ue_pdsch_rd_grid_ce0  [get_bd_pins ue_pdsch_rd/grid_ce0] \
  [get_bd_pins ring_rd/p_ce]
  connect_bd_net -net ue_pdsch_rd_n_p1  [get_bd_pins ue_pdsch_rd/n_p1] \
  [get_bd_pins ue_recmux/rd_np1]
  connect_bd_net -net ue_pdsch_rd_n_p1_ap_vld  [get_bd_pins ue_pdsch_rd/n_p1_ap_vld] \
  [get_bd_pins ue_recmux/rd_np1_vld]
  connect_bd_net -net ue_pdsch_rd_n_p2  [get_bd_pins ue_pdsch_rd/n_p2] \
  [get_bd_pins ue_recmux/rd_np2]
  connect_bd_net -net ue_pdsch_rd_n_p2_ap_vld  [get_bd_pins ue_pdsch_rd/n_p2_ap_vld] \
  [get_bd_pins ue_recmux/rd_np2_vld]
  connect_bd_net -net ue_prtx_pr_done  [get_bd_pins ue_prtx/pr_done] \
  [get_bd_pins ue_ulsrc/pr_done]
  connect_bd_net -net ue_prtx_pw  [get_bd_pins ue_prtx/pw] \
  [get_bd_pins ue_ifft/pw_in]
  connect_bd_net -net ue_rarb_base_r  [get_bd_pins ue_rarb/base_r] \
  [get_bd_pins ring_rd/base]
  connect_bd_net -net ue_rarb_c_gnt  [get_bd_pins ue_rarb/c_gnt] \
  [get_bd_pins ue_recmux/rarb_cgnt]
  connect_bd_net -net ue_rarb_c_gnt_seq  [get_bd_pins ue_rarb/c_gnt_seq] \
  [get_bd_pins ue_recmux/rarb_cgseq]
  connect_bd_net -net ue_rarb_m_bank  [get_bd_pins ue_rarb/m_bank] \
  [get_bd_pins ue_recmux/rarb_mbank]
  connect_bd_net -net ue_rarb_m_go  [get_bd_pins ue_rarb/m_go] \
  [get_bd_pins mstart/m_go]
  connect_bd_net -net ue_rarb_m_go_seq  [get_bd_pins ue_rarb/m_go_seq] \
  [get_bd_pins mstart/m_go_seq]
  connect_bd_net -net ue_rarb_m_lost  [get_bd_pins ue_rarb/m_lost] \
  [get_bd_pins lostw/m_lost]
  connect_bd_net -net ue_rarb_m_lost_seq  [get_bd_pins ue_rarb/m_lost_seq] \
  [get_bd_pins lostw/m_lost_seq]
  connect_bd_net -net ue_rarb_p_gnt  [get_bd_pins ue_rarb/p_gnt] \
  [get_bd_pins ue_pdisp/p_gnt]
  connect_bd_net -net ue_rarb_p_gnt_seq  [get_bd_pins ue_rarb/p_gnt_seq] \
  [get_bd_pins ue_pdisp/p_gnt_seq]
  connect_bd_net -net ue_rarb_rd_busy  [get_bd_pins ue_rarb/rd_busy] \
  [get_bd_pins ue_rering/rd_busy]
  connect_bd_net -net ue_rarb_sel  [get_bd_pins ue_rarb/sel] \
  [get_bd_pins ring_rd/sel]
  connect_bd_net -net ue_refork_grid_v  [get_bd_pins ue_refork/grid_v] \
  [get_bd_pins slotx/grid_v_rf]
  connect_bd_net -net ue_refork_gts  [get_bd_pins ue_refork/gts] \
  [get_bd_pins ue_ultime2/grid]
  connect_bd_net -net ue_refork_now_g  [get_bd_pins ue_refork/now_g] \
  [get_bd_pins ue_ulsch_back/now] \
  [get_bd_pins dlsch_front/now] \
  [get_bd_pins ue_fack/now] \
  [get_bd_pins ue_ul_job/now] \
  [get_bd_pins now_src/now_g] \
  [get_bd_pins ue_ulstage/now] \
  [get_bd_pins ul_fbuf/now] \
  [get_bd_pins ue_pusch_map/now]
  connect_bd_net -net ue_refork_rg_out  [get_bd_pins ue_refork/rg_out] \
  [get_bd_pins ue_fft/rg]
  connect_bd_net -net ue_refork_slot_g  [get_bd_pins ue_refork/slot_g] \
  [get_bd_pins slotx/slot_g_rf] \
  [get_bd_pins slot_strobe/slot_g]
  connect_bd_net -net ue_rering_ring_address0  [get_bd_pins ue_rering/ring_address0] \
  [get_bd_pins ring_mem/wa]
  connect_bd_net -net ue_rering_ring_ce0  [get_bd_pins ue_rering/ring_ce0] \
  [get_bd_pins ring_mem/wce]
  connect_bd_net -net ue_rering_ring_d0  [get_bd_pins ue_rering/ring_d0] \
  [get_bd_pins ring_mem/wd]
  connect_bd_net -net ue_rering_ring_we0  [get_bd_pins ue_rering/ring_we0] \
  [get_bd_pins ring_mem/wwe]
  connect_bd_net -net ue_rering_tag0  [get_bd_pins ue_rering/tag0] \
  [get_bd_pins ue_rarb/tag0]
  connect_bd_net -net ue_rering_tag1  [get_bd_pins ue_rering/tag1] \
  [get_bd_pins ue_rarb/tag1]
  connect_bd_net -net ue_rering_tag2  [get_bd_pins ue_rering/tag2] \
  [get_bd_pins ue_rarb/tag2]
  connect_bd_net -net ue_rering_wr_bank  [get_bd_pins ue_rering/wr_bank] \
  [get_bd_pins ue_rarb/wr_bank]
  connect_bd_net -net ue_ringr_drop16  [get_bd_pins ue_ringr/drop16] \
  [get_bd_pins drop_cat/In0]
  connect_bd_net -net ue_ringw_irq_a  [get_bd_pins ue_ringw/irq_a] \
  [get_bd_pins irq_cat/In0]
  connect_bd_net -net ue_ringw_irq_r  [get_bd_pins ue_ringw/irq_r] \
  [get_bd_pins irq_cat/In1]
  connect_bd_net -net ue_rxp_arp  [get_bd_pins ue_rxp/arp] \
  [get_bd_pins ue_txmux/arp]
  connect_bd_net -net ue_rxp_bad16  [get_bd_pins ue_rxp/bad16] \
  [get_bd_pins ue_rxpk/bad16]
  connect_bd_net -net ue_rxp_jdrop  [get_bd_pins ue_rxp/jdrop] \
  [get_bd_pins jdx/cnt_in]
  connect_bd_net -net ue_rxp_pw  [get_bd_pins ue_rxp/pw] \
  [get_bd_pins ue_prtx/pw_host]
  connect_bd_net -net ue_rxp_rg  [get_bd_pins ue_rxp/rg] \
  [get_bd_pins ue_ifft/rg] \
  [get_bd_pins ue_refork/rg_in]
  connect_bd_net -net ue_rxp_rw  [get_bd_pins ue_rxp/rw] \
  [get_bd_pins ue_ulsrc/rw_host]
  connect_bd_net -net ue_time_loop_o  [get_bd_pins ue_time/loop_o] \
  [get_bd_pins ue_hb/loop_r] \
  [get_bd_pins ue_rxpk/loop_r]
  connect_bd_net -net ue_time_now32  [get_bd_pins ue_time/now32] \
  [get_bd_pins trx_ctrl/now] \
  [get_bd_pins now_d8/now_in]
  connect_bd_net -net ue_time_pps_ev  [get_bd_pins ue_time/pps_ev] \
  [get_bd_pins ue_rxpk/pps_ev]
  connect_bd_net -net ue_time_rate_o  [get_bd_pins ue_time/rate_o] \
  [get_bd_pins ue_hb/rate61] \
  [get_bd_pins ue_rxpk/rate61] \
  [get_bd_pins ue_fft/rate61] \
  [get_bd_pins ue_ifft/rate61] \
  [get_bd_pins ue_txs/rate61] \
  [get_bd_pins ue_refork/rate61] \
  [get_bd_pins ue_ulsrc/rate61]
  connect_bd_net -net ue_time_run_o  [get_bd_pins ue_time/run_o] \
  [get_bd_pins ue_hb/run] \
  [get_bd_pins ue_rxpk/run] \
  [get_bd_pins ue_fft/run] \
  [get_bd_pins ue_ifft/run] \
  [get_bd_pins ue_txs/run] \
  [get_bd_pins ue_refork/run]
  connect_bd_net -net ue_time_test_o  [get_bd_pins ue_time/test_o] \
  [get_bd_pins ue_txs/test_mode] \
  [get_bd_pins ue_rxp/test_mode]
  connect_bd_net -net ue_time_tick  [get_bd_pins ue_time/tick] \
  [get_bd_pins ue_hb/tick] \
  [get_bd_pins ue_ifft/tick] \
  [get_bd_pins ue_txs/tick] \
  [get_bd_pins ue_ulsrc/tick]
  connect_bd_net -net ue_time_txen_o  [get_bd_pins ue_time/txen_o] \
  [get_bd_pins ue_rxpk/tx_en] \
  [get_bd_pins ue_txs/tx_en]
  connect_bd_net -net ue_txs_st  [get_bd_pins ue_txs/st] \
  [get_bd_pins ue_rxpk/st]
  connect_bd_net -net ue_txs_txo  [get_bd_pins ue_txs/txo] \
  [get_bd_pins ue_ifft/txo_in]
  connect_bd_net -net ue_ulgrant_g_ack  [get_bd_pins ue_ulgrant/g_ack] \
  [get_bd_pins ue_ulstage/g_ack]
  connect_bd_net -net ue_ulgrant_g_base0  [get_bd_pins ue_ulgrant/g_base0] \
  [get_bd_pins ue_ulstage/g_base0]
  connect_bd_net -net ue_ulgrant_g_base1  [get_bd_pins ue_ulgrant/g_base1] \
  [get_bd_pins ue_ulstage/g_base1]
  connect_bd_net -net ue_ulgrant_g_rd0  [get_bd_pins ue_ulgrant/g_rd0] \
  [get_bd_pins ue_ulstage/g_rd0]
  connect_bd_net -net ue_ulgrant_g_rd1  [get_bd_pins ue_ulgrant/g_rd1] \
  [get_bd_pins ue_ulstage/g_rd1]
  connect_bd_net -net ue_ulsrc_rw  [get_bd_pins ue_ulsrc/rw] \
  [get_bd_pins ue_ifft/rw]
  connect_bd_net -net ue_ulsrc_sym_cnt  [get_bd_pins ue_ulsrc/sym_cnt] \
  [get_bd_pins ue_prtx/sym_cnt]
  connect_bd_net -net ul_cdc_prog_full  [get_bd_pins ul_cdc/prog_full] \
  [get_bd_pins lane_af/In2]
  connect_bd_net -net ulg_cdc_prog_full  [get_bd_pins ulg_cdc/prog_full] \
  [get_bd_pins ulgrec_drop/f_afull]
  connect_bd_net -net ulst_cdc_prog_full  [get_bd_pins ulst_cdc/prog_full] \
  [get_bd_pins ue_ulst_mux/out_afull]
  connect_bd_net -net wr_af_or_o  [get_bd_pins wr_af_or/o] \
  [get_bd_pins du_ldpc_feed/wr_afull]
  connect_bd_net -net wrcmd_fifo_prog_full  [get_bd_pins wrcmd_fifo/prog_full] \
  [get_bd_pins wr_af_or/a]
  connect_bd_net -net wrdata_fifo_prog_full  [get_bd_pins wrdata_fifo/prog_full] \
  [get_bd_pins wr_af_or/b]
  connect_bd_net -net zynq_ultra_ps_e_pl_clk0  [get_bd_pins zynq_ultra_ps_e/pl_clk0] \
  [get_bd_pins rst_ps/slowest_sync_clk] \
  [get_bd_pins cc_iq/s_axi_aclk] \
  [get_bd_pins cc_ul/s_axi_aclk] \
  [get_bd_pins cc_d8/s_axi_aclk] \
  [get_bd_pins usp_rf_data_converter/s_axi_aclk] \
  [get_bd_pins rf_clk_ctrl/s_axi_aclk] \
  [get_bd_pins zynq_ultra_ps_e/maxihpm0_fpd_aclk] \
  [get_bd_pins sc_ctrl/aclk] \
  [get_bd_pins gpio_ddr/s_axi_aclk] \
  [get_bd_pins ddr_stat/clk]
  connect_bd_net -net zynq_ultra_ps_e_pl_clk1  [get_bd_pins zynq_ultra_ps_e/pl_clk1] \
  [get_bd_pins rst_ring/slowest_sync_clk] \
  [get_bd_pins sc_ctrl/aclk1] \
  [get_bd_pins ring_tx_fifo/m_axis_aclk] \
  [get_bd_pins ring_rx_fifo/s_axis_aclk] \
  [get_bd_pins ue_ringw/ap_clk] \
  [get_bd_pins ue_ringr/ap_clk] \
  [get_bd_pins ring_tcnt/clk] \
  [get_bd_pins sc_hp/aclk] \
  [get_bd_pins zynq_ultra_ps_e/saxihp0_fpd_aclk] \
  [get_bd_pins ovf_cdc/src_clk] \
  [get_bd_pins rs_rw_ctl/aclk] \
  [get_bd_pins rs_rr_ctl/aclk] \
  [get_bd_pins rs_tx_ring/aclk] \
  [get_bd_pins rs_rx_ring/aclk]
  connect_bd_net -net zynq_ultra_ps_e_pl_resetn0  [get_bd_pins zynq_ultra_ps_e/pl_resetn0] \
  [get_bd_pins rst_ps/ext_reset_in] \
  [get_bd_pins rst_rf/ext_reset_in] \
  [get_bd_pins rst_d8/ext_reset_in] \
  [get_bd_pins ddr_rst_inv/a] \
  [get_bd_pins rst_ring/ext_reset_in]

  # Create address segments
  assign_bd_address -offset 0xA0410000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs dlsch_front/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0670000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs du_deint/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0660000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs du_descr/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0680000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs du_harq_comb/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0650000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs du_idft4096/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0690000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs du_ldpc_feed/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA00C0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs gpio_ddr/S_AXI/Reg] -force
  assign_bd_address -offset 0xA0070000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs rf_clk_ctrl/S_AXI/Reg] -force
  assign_bd_address -offset 0xA0700000 -range 0x00040000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs sd_fec_dec0/S_AXI/PARAMS] -force
  assign_bd_address -offset 0xA0740000 -range 0x00040000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs sd_fec_dec1/S_AXI/PARAMS] -force
  assign_bd_address -offset 0xA04C0000 -range 0x00040000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs sd_fec_enc/S_AXI/PARAMS] -force
  assign_bd_address -offset 0xA0360000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs trx_ctrl/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0540000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_fack/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0350000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_fft/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0370000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ifft/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0600000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_jobdmx/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA06A0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ldpc_out/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0630000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_pdisp/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA06B0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_pdsch_dec_ctl/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA06C0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_pdsch_ind/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0470000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_prach/s_axi_control/Reg] -force
  assign_bd_address -offset 0xA0510000 -range 0x00001000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_prach_ru_ctl/S_AXI/Mem0] -force
  assign_bd_address -offset 0xA0500000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_prach_xu_ctl/S_AXI/Mem0] -force
  assign_bd_address -offset 0xA04B0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_prtx/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0450000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_pucch/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0440000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_pusch_map/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0620000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_rarb/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0610000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_recmux/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0380000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_refork/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0640000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_rering/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA00E0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ringr/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA00D0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ringw/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0310000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_rxp/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0330000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_rxpk/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0460000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_srs/s_axi_control/Reg] -force
  assign_bd_address -offset 0xA0520000 -range 0x00008000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_srs_seq_ctl/S_AXI/Mem0] -force
  assign_bd_address -offset 0xA0300000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_time/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0340000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_txmux/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0320000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_txs/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0400000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ul_job/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0480000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ulcomp2p/s_axi_control/Reg] -force
  assign_bd_address -offset 0xA0560000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ulgrant/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0420000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ulsch_back/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA04A0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ulsrc/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0530000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ulst_mux/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0580000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ulstage/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0490000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ue_ultime2/s_axi_control/Reg] -force
  assign_bd_address -offset 0xA0430000 -range 0x00010000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs ul_fbuf/s_axi_ctrl/Reg] -force
  assign_bd_address -offset 0xA0080000 -range 0x00040000 -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e/Data] [get_bd_addr_segs usp_rf_data_converter/s_axi/Reg] -force
  assign_bd_address -offset 0x001000000000 -range 0x000200000000 -target_address_space [get_bd_addr_spaces tb_dm/Data_MM2S] [get_bd_addr_segs ddr4_0/C0_DDR4_MEMORY_MAP/C0_DDR4_ADDRESS_BLOCK] -force
  assign_bd_address -offset 0x001000000000 -range 0x000200000000 -target_address_space [get_bd_addr_spaces du_sbuf_rd/Data_m_axi_gmem] [get_bd_addr_segs ddr4_0/C0_DDR4_MEMORY_MAP/C0_DDR4_ADDRESS_BLOCK] -force
  assign_bd_address -offset 0x001000000000 -range 0x000200000000 -target_address_space [get_bd_addr_spaces du_sbuf_wr/Data_m_axi_gmem] [get_bd_addr_segs ddr4_0/C0_DDR4_MEMORY_MAP/C0_DDR4_ADDRESS_BLOCK] -force
  assign_bd_address -offset 0x001000000000 -range 0x000200000000 -target_address_space [get_bd_addr_spaces du_pl_wr/Data_m_axi_gmem] [get_bd_addr_segs ddr4_0/C0_DDR4_MEMORY_MAP/C0_DDR4_ADDRESS_BLOCK] -force
  assign_bd_address -offset 0x00000000 -range 0x000200000000 -target_address_space [get_bd_addr_spaces ue_ulgrant/Data_m_axi_gmem] [get_bd_addr_segs ddr4_0/C0_DDR4_MEMORY_MAP/C0_DDR4_ADDRESS_BLOCK] -force
  assign_bd_address -offset 0x00000000 -range 0x000200000000 -target_address_space [get_bd_addr_spaces ue_ulstage/Data_m_axi_gmem] [get_bd_addr_segs ddr4_0/C0_DDR4_MEMORY_MAP/C0_DDR4_ADDRESS_BLOCK] -force
  assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces ue_ringw/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_DDR_LOW] -force
  assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces ue_ringr/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_DDR_LOW] -force

  # Exclude Address Segments
  exclude_bd_addr_seg -offset 0x000800000000 -range 0x000800000000 -target_address_space [get_bd_addr_spaces ue_ringr/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_DDR_HIGH]
  exclude_bd_addr_seg -offset 0xFF000000 -range 0x01000000 -target_address_space [get_bd_addr_spaces ue_ringr/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_LPS_OCM]
  exclude_bd_addr_seg -offset 0xC0000000 -range 0x20000000 -target_address_space [get_bd_addr_spaces ue_ringr/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_QSPI]
  exclude_bd_addr_seg -offset 0x000800000000 -range 0x000800000000 -target_address_space [get_bd_addr_spaces ue_ringw/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_DDR_HIGH]
  exclude_bd_addr_seg -offset 0xFF000000 -range 0x01000000 -target_address_space [get_bd_addr_spaces ue_ringw/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_LPS_OCM]
  exclude_bd_addr_seg -offset 0xC0000000 -range 0x20000000 -target_address_space [get_bd_addr_spaces ue_ringw/Data_m_axi_gmem] [get_bd_addr_segs zynq_ultra_ps_e/SAXIGP2/HP0_QSPI]


  # Restore current instance
  current_bd_instance $oldCurInst

  validate_bd_design
  save_bd_design
}
# End of create_root_design()


##################################################################
# MAIN FLOW
##################################################################

create_root_design ""


