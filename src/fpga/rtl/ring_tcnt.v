// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// ring_tcnt.v: Free-running time counter of the ring cores.
module ring_tcnt (input wire clk, input wire rst_n, output reg [63:0] tnow);
  always @(posedge clk) if (!rst_n) tnow <= 64'd0; else tnow <= tnow + 64'd1;
endmodule
