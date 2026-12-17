// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// slot_strobe.v: Interrupt pulse to the R5 at every slot start.
`timescale 1ns / 1ps
module slot_strobe #(
    parameter integer PULSE = 123
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] slot_g,
    output reg        strobe   // named "strobe", not "irq": a module-ref pin called irq is inferred as type intr, and xlconcat refuses
                               // mixed intr / data inputs (ue_ringw.irq_a / irq_r are HLS ap_none = data)
);
    reg [7:0] last;
    reg       seen;
    reg [7:0] cnt;
    always @(posedge clk) begin
        if (!rst_n) begin
            last <= 8'd0; seen <= 1'b0; cnt <= 8'd0; strobe <= 1'b0;
        end else begin
            last <= slot_g;
            seen <= 1'b1;
            if (seen && slot_g != last) cnt <= PULSE[7:0];
            else if (cnt != 8'd0)       cnt <= cnt - 8'd1;
            strobe <= (seen && slot_g != last) || (cnt > 8'd1);
        end
    end
endmodule
