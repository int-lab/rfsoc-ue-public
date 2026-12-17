# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# 1PPS input and the control lines of an external RF front end.


# 1PPS (SMA connector, through a comparator and a level shifter)
set_property PACKAGE_PIN AH13 [get_ports pps_in]
set_property IOSTANDARD LVCMOS18 [get_ports pps_in]

# PMOD0 pins 0-5: the outputs of trx_ctrl (1.8 V at the FPGA, 3.3 V at the header)
set_property PACKAGE_PIN AF16 [get_ports {pmod0[0]}]
set_property PACKAGE_PIN AG17 [get_ports {pmod0[1]}]
set_property PACKAGE_PIN AJ16 [get_ports {pmod0[2]}]
set_property PACKAGE_PIN AK17 [get_ports {pmod0[3]}]
set_property PACKAGE_PIN AF15 [get_ports {pmod0[4]}]
set_property PACKAGE_PIN AF17 [get_ports {pmod0[5]}]
set_property IOSTANDARD LVCMOS18 [get_ports {pmod0[*]}]
set_property DRIVE 4 [get_ports {pmod0[*]}]

# slow signals without a timing relation to the clocks
set_false_path -from [get_ports pps_in]
set_false_path -to [get_ports {pmod0[*]}]
