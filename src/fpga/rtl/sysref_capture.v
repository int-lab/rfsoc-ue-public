// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// sysref_capture.v: Captures the SYSREF for the multi-tile synchronisation of the RF data converters.
// From the author's O-RU: PL SYSREF capture for multi-tile sync (PG269 "PL SYSREF Capture").
// sysref_in (7.68 MHz, from the LMK04828 SDCLKout9 via IBUFDS) is registered in the input flip-flop on the PL clock
// (the LMK's DCLKout8, 122.88 MHz, via BUFG), then twice on rf_clk = the same clock through a 1:1 phase-aligned MMCM.
// The clocks are related, so every stage is a normal timed path: the capture cycle is fixed by timing analysis
// (input delay constraints in mts_pins.xdc), the same at every start - which is what MTS needs. user_sysref drives
// the converter block's user_sysref_dac / user_sysref_adc, sampled there on the stream clock (rf_clk).
`timescale 1ns / 1ps
module sysref_capture (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 pl_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "FREQ_HZ 122880000" *)
    input  wire pl_clk,
    input  wire sysref_in,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 rf_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "FREQ_HZ 122880000" *)
    input  wire rf_clk,
    output reg  user_sysref = 1'b0
);
    (* IOB = "TRUE" *) reg s_pl = 1'b0;
    reg s_rf = 1'b0;
    always @(posedge pl_clk) s_pl <= sysref_in;
    always @(posedge rf_clk) begin
        s_rf        <= s_pl;
        user_sysref <= s_rf;
    end
endmodule
