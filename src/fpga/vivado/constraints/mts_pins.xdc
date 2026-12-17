# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Qiang Liu
# Clock and SYSREF inputs from the LMK04828 (multi-tile synchronisation of the RF data converters).
# LVDS, AC-coupled on the board, external 100 ohm termination; DQS_BIAS for the AC coupling.


# 122.88 MHz PL clock
set_property PACKAGE_PIN AN11 [get_ports pl_clk_clk_p]
set_property PACKAGE_PIN AP11 [get_ports pl_clk_clk_n]

# 7.68 MHz PL SYSREF
set_property PACKAGE_PIN AP18 [get_ports pl_sysref_clk_p]
set_property PACKAGE_PIN AR18 [get_ports pl_sysref_clk_n]
set_property IOSTANDARD LVDS [get_ports {pl_clk_clk_p pl_clk_clk_n pl_sysref_clk_p pl_sysref_clk_n}]
set_property DQS_BIAS TRUE [get_ports {pl_clk_clk_p pl_clk_clk_n pl_sysref_clk_p pl_sysref_clk_n}]

# fabric clock of the radio front end
create_clock -period 8.138 -name pl_clk [get_ports pl_clk_clk_p]

# The SYSREF is captured in the input flip-flop on the PL clock (sysref_capture.v). Both come from the LMK with a fixed
# offset that the tools do not know, so the pin itself is not timed.
set_false_path -from [get_ports pl_sysref_clk_p]
