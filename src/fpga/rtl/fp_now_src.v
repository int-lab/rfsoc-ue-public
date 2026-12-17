// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// fp_now_src.v: Gives ue_ulgrant the time bus as an always-full FIFO.
// F-PUSCH: fp_now_src. ue_ulgrant reads `now` through an hls::stream on an ap_fifo port, which the packaged IP
// exposes as an acc_fifo_read interface. This module is that FIFO: always non-empty, its data the time bus
// (ue_refork.now_g); a pop changes nothing.
module fp_now_src (
    input  wire [31:0] now_g,
    (* X_INTERFACE_MODE = "slave" *)
    (* X_INTERFACE_INFO = "xilinx.com:interface:acc_fifo_read:1.0 now RD_DATA" *) output wire [31:0] rd_data,
    (* X_INTERFACE_INFO = "xilinx.com:interface:acc_fifo_read:1.0 now EMPTY_N" *) output wire        empty_n,
    (* X_INTERFACE_INFO = "xilinx.com:interface:acc_fifo_read:1.0 now RD_EN" *)   input  wire        rd_en
);
    assign rd_data = now_g;
    assign empty_n = 1'b1;
endmodule
