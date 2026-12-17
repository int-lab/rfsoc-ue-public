// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Qiang Liu
// u9_glue.v: Small glue modules: resets, start pulses, memories, stream multiplexers, clock crossings.
// No protocol logic beyond what the cores' notes define (front start, start, ring read mux, URAM wrappers, resets,
// CDC).
//
// In plain words.
//   u9_urampk: a 32-bit memory with one write port and one read port, stored as 2 words per 64-bit UltraRAM row
//                (byte-write enables pick the half), read latency 2 as the HLS readers expect (ap_memory latency 2).
//                Used for RE ring (3 banks x 45 864 words = 68 796 rows = 17 URAM) and ue_chbuf 4 x 3 276
//                words = 6 552 rows = 2 URAM). WR_REG adds register stages on the write port (a zone crossing).
//   u9_bram32: a 32-bit simple dual-port block RAM, write latency 1 port, read latency 1 (CORESET buffer).
//   u9_ringrd  : the ring's read-address mux driven by ue_rarb (sel 0 none / 1 P = ue_pdsch_rd / 2 M = ue_meas /
//                3 C = unused); address = base + the reader's address; read data fanned out to both readers.
//                address / enable registered here, so both readers see read latency 3 (1 + u9_urampk's 2).
//   u9_fstart: front start glue (two passes per job, see the module header).
//   u9_mstart: start glue: a new ue_rarb m_go_seq starts ue_meas with jobw = m_go; m_done_seq = done jobs.
//   u9_lostw: ue_rarb's MEAS_LOST word -> one 64-bit AXIS beat with TLAST (into the record path).
//   u9_pktmux  : 2-input whole-packet AXIS mux (64 bit): MODE 0 = input chosen by `sel` (taken between packets),
//                MODE 1 = A first, B when A has no packet waiting (between packets).
//   u9_rstgen  : per-stage resets from ue_jobdmx rst_o (FAB_RST, 32-clock pulse) AND the system reset.
//   u9_now     : ue_time now32 (rf_clk) registered on d8_clk + now_slot = frame * 20 + slot (as the O-DU's d9_now).
//   u9_slotx   : ue_refork slot_g (Gray, rf_clk) / grid_v -> d8_clk (xpm_cdc_array_single / xpm_cdc_single).
//   u9_cntx: a 32-bit counter that moves by at most 1 per source clock, rf_clk -> d8_clk through xpm_cdc_gray. The
//                destination value is always one the counter really had (Gray code: one bit changes per step), 2-3 d8
//                clocks old.
//   u9_pipe64: 64-bit 2-flop pipe d8_clk -> rf_clk (ue_jobdmx ul_ts -> ue_ultime2 sref; d8 = 2 x rf, one MMCM).
//   u9_af2 / u9_or2 / u9_inv / u9_const / u9_ddr_stat: copies of the O-DU's d9_af2 / d8_or2 / d9_inv / d9_const
//   / d9_ddr_stat (the back end comes from the O-DU).
`timescale 1ns / 1ps

module u9_urampk #(parameter AW = 18, parameter ROWS = 68796, parameter WR_REG = 0) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    input  wire          clk,
    input  wire [AW-1:0] wa,      // write port (HLS ap_memory: address0 / ce0 / we0 / d0)
    input  wire          wce,
    input  wire          wwe,
    input  wire [31:0]   wd,
    input  wire [AW-1:0] ra,      // read port (address0 / ce0 / q0), latency 2
    input  wire          rce,
    output wire [31:0]   rq
);
    localparam RW = AW - 1;
    reg [AW-1:0] wa_r [0:2]; reg we_r [0:2]; reg [31:0] wd_r [0:2];
    integer i;
    always @(posedge clk) begin
        wa_r[0] <= wa; we_r[0] <= wce & wwe; wd_r[0] <= wd;
        for (i = 1; i < 3; i = i + 1) begin wa_r[i] <= wa_r[i-1]; we_r[i] <= we_r[i-1]; wd_r[i] <= wd_r[i-1]; end
    end
    wire [AW-1:0] a_w = (WR_REG == 0) ? wa : wa_r[WR_REG-1];
    wire          e_w = (WR_REG == 0) ? (wce & wwe) : we_r[WR_REG-1];
    wire [31:0]   d_w = (WR_REG == 0) ? wd : wd_r[WR_REG-1];
    // read half, delayed with the read latency the same way as the data.: an HLS ap_memory port with latency N treats the
    // memory as an N-stage pipeline that moves only in clocks with ce0 = 1 (the core keeps ce0 high while reads are in
    // flight and drops it when its pipeline stalls). Both read stages are therefore enabled by rce now (xpm enb AND
    // regceb); with regceb = 1 the output register moved on during a stall and the core took the next word in place of
    // the one in flight (board: ue_pdsch_rd lost pilots 4 / 5 of a DMRS symbol whose p1 stream was back-pressured, RTL
    // sim c2dbg).
    reg [1:0] hsel = 2'b00;
    always @(posedge clk) begin if (rce) begin hsel[0] <= ra[0]; hsel[1] <= hsel[0]; end end
    wire [63:0] dout;
    xpm_memory_sdpram #(
        .ADDR_WIDTH_A(RW), .ADDR_WIDTH_B(RW), .AUTO_SLEEP_TIME(0), .BYTE_WRITE_WIDTH_A(8), .CASCADE_HEIGHT(0),
        .CLOCKING_MODE("common_clock"), .ECC_MODE("no_ecc"), .MEMORY_INIT_FILE("none"), .MEMORY_INIT_PARAM("0"),
        .MEMORY_OPTIMIZATION("true"), .MEMORY_PRIMITIVE("ultra"), .MEMORY_SIZE(ROWS * 64), .MESSAGE_CONTROL(0),
        .READ_DATA_WIDTH_B(64), .READ_LATENCY_B(2), .READ_RESET_VALUE_B("0"), .RST_MODE_A("SYNC"), .RST_MODE_B("SYNC"),
        .SIM_ASSERT_CHK(0), .USE_EMBEDDED_CONSTRAINT(0), .USE_MEM_INIT(0), .WAKEUP_TIME("disable_sleep"),
        .WRITE_DATA_WIDTH_A(64), .WRITE_MODE_B("read_first")   // UltraRAM SDP: read_first / write_first only (XPM_MEMORY 40-8)
    ) u_mem (
        .clka(clk), .ena(e_w), .wea(a_w[0] ? 8'hF0 : 8'h0F), .addra(a_w[AW-1:1]), .dina({d_w, d_w}),
        .injectsbiterra(1'b0), .injectdbiterra(1'b0),
        .clkb(clk), .rstb(1'b0), .enb(rce), .regceb(rce), .addrb(ra[AW-1:1]), .doutb(dout),   // regceb = rce (was 1)
        .sbiterrb(), .dbiterrb(), .sleep(1'b0));
    assign rq = hsel[1] ? dout[63:32] : dout[31:0];
endmodule

module u9_bram32 #(parameter AW = 15, parameter DEPTH = 20480) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    input  wire          clk,
    input  wire [AW-1:0] wa,
    input  wire          wce,
    input  wire          wwe,
    input  wire [31:0]   wd,
    input  wire [AW-1:0] ra,      // read latency 1 (HLS ap_memory default)
    input  wire          rce,
    output wire [31:0]   rq
);
    xpm_memory_sdpram #(
        .ADDR_WIDTH_A(AW), .ADDR_WIDTH_B(AW), .AUTO_SLEEP_TIME(0), .BYTE_WRITE_WIDTH_A(32), .CASCADE_HEIGHT(0),
        .CLOCKING_MODE("common_clock"), .ECC_MODE("no_ecc"), .MEMORY_INIT_FILE("none"), .MEMORY_INIT_PARAM("0"),
        .MEMORY_OPTIMIZATION("true"), .MEMORY_PRIMITIVE("block"), .MEMORY_SIZE(DEPTH * 32), .MESSAGE_CONTROL(0),
        .READ_DATA_WIDTH_B(32), .READ_LATENCY_B(1), .READ_RESET_VALUE_B("0"), .RST_MODE_A("SYNC"), .RST_MODE_B("SYNC"),
        .SIM_ASSERT_CHK(0), .USE_EMBEDDED_CONSTRAINT(0), .USE_MEM_INIT(1), .WAKEUP_TIME("disable_sleep"),
        .WRITE_DATA_WIDTH_A(32), .WRITE_MODE_B("read_first")
    ) u_mem (
        .clka(clk), .ena(wce), .wea(wwe), .addra(wa), .dina(wd), .injectsbiterra(1'b0), .injectdbiterra(1'b0),
        .clkb(clk), .rstb(1'b0), .enb(rce), .regceb(1'b1), .addrb(ra), .doutb(rq), .sbiterrb(), .dbiterrb(), .sleep(1'b0));
endmodule

module u9_ringrd (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    input  wire        clk,
    input  wire [1:0]  sel,        // ue_rarb: 0 none, 1 P, 2 M, 3 C (one lease per job: constant while a job reads)
    input  wire [17:0] base,       // ue_rarb: bank x 45 864 (set with sel at the grant)
    input  wire [15:0] p_a,        // ue_pdsch_rd grid_address0 (ap_memory latency 3)
    input  wire        p_ce,
    input  wire [15:0] m_a,        // ue_meas grid_address0 (ap_memory latency 3)
    input  wire        m_ce,
    output wire [17:0] ra,         // -> ring read port (registered)
    output wire        rce
);
    // ring read = 1 + 2 clocks. sel / base come from ue_rarb's lease: set at the grant (before the owner can be started)
    // and released only after the owner's done (>= 3 clocks after its last ce), so every registered read still lands
    // inside its own lease.: this register is the first of the reader's 3 ap_memory stages, so it moves only with the
    // reader's ce (like the two UltraRAM stages behind it, which now take rce = the reader's ce of this clock).
    reg [17:0] ra_r = 18'd0;
    wire       ce_s = (sel == 2'd1) ? p_ce : (sel == 2'd2) ? m_ce : 1'b0;
    always @(posedge clk) if (ce_s) ra_r <= base + {2'b00, (sel == 2'd2) ? m_a : p_a};
    assign ra  = ra_r;
    assign rce = ce_s;
endmodule

// front start glue (ue_pdisp f_* <-> ue_pdsch_rd / ue_chest / ue_pdsch_eq, all ap_ctrl_hs, one start per job).
// verified the front as sequential calls with unbounded streams (rd -> chest -> eq). In hardware ue_pdsch_eq needs
// the whole estimate (ue_chbuf) before its first data RE, and ue_pdsch_rd emits pilots (p1) and data (p2) in symbol
// order, so p2 would need a whole-slot buffer (up to ~42 k words). Instead the job's REs are read TWICE from the ring
// under the same ue_rarb lease: pass 1: ue_pdsch_rd + ue_chest started; p1 -> ue_chest, p2 consumed and dropped here;
// pass 2: ue_pdsch_rd + ue_pdsch_eq started; p2 -> ue_pdsch_eq, p1 consumed and dropped here. p_done_seq (ring
// released, to ue_rarb) after pass 2's ue_pdsch_rd done; f_done_seq (front idle, to ue_pdisp) after ue_pdsch_eq done.
// ap_start is held until the core's ap_ready (ap_ctrl_hs).
module u9_fstart (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_p1:m_p1:s_p2:m_p2, ASSOCIATED_RESET rst_n" *)
    input  wire         clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n,
    input  wire [639:0] f_jobw,
    input  wire [7:0]   f_seq,
    output reg  [7:0]   f_done_seq = 8'd0,
    output reg  [7:0]   p_done_seq = 8'd0,
    output reg  [639:0] jobw = 640'd0,
    output wire         rd_start,
    input  wire         rd_ready,
    input  wire         rd_done,
    output wire         ch_start,
    input  wire         ch_ready,
    input  wire         ch_done,
    output wire         eq_start,
    input  wire         eq_ready,
    input  wire         eq_done,
    output wire [2:0]   state_o,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TDATA" *)  input  wire [31:0] s_p1_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TUSER" *)  input  wire [3:0]  s_p1_tuser,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TKEEP" *)  input  wire [3:0]  s_p1_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TSTRB" *)  input  wire [3:0]  s_p1_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TLAST" *)  input  wire        s_p1_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TVALID" *) input  wire        s_p1_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p1 TREADY" *) output wire        s_p1_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TDATA" *)  output wire [31:0] m_p1_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TUSER" *)  output wire [3:0]  m_p1_tuser,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TKEEP" *)  output wire [3:0]  m_p1_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TSTRB" *)  output wire [3:0]  m_p1_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TLAST" *)  output wire        m_p1_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TVALID" *) output wire        m_p1_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p1 TREADY" *) input  wire        m_p1_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TDATA" *)  input  wire [31:0] s_p2_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TUSER" *)  input  wire [17:0] s_p2_tuser,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TKEEP" *)  input  wire [3:0]  s_p2_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TSTRB" *)  input  wire [3:0]  s_p2_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TLAST" *)  input  wire        s_p2_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TVALID" *) input  wire        s_p2_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_p2 TREADY" *) output wire        s_p2_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TDATA" *)  output wire [31:0] m_p2_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TUSER" *)  output wire [17:0] m_p2_tuser,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TKEEP" *)  output wire [3:0]  m_p2_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TSTRB" *)  output wire [3:0]  m_p2_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TLAST" *)  output wire        m_p2_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TVALID" *) output wire        m_p2_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_p2 TREADY" *) input  wire        m_p2_tready
);
    localparam S_IDLE = 3'd0, S_P1 = 3'd1, S_P2 = 3'd2;
    reg [2:0] st = S_IDLE;
    reg [7:0] seq = 8'd0;
    reg rd_s = 1'b0, ch_s = 1'b0, eq_s = 1'b0;          // ap_start held until ap_ready
    reg rd_d = 1'b0, ch_d = 1'b0, eq_d = 1'b0;          // done seen in this pass
    assign rd_start = rd_s; assign ch_start = ch_s; assign eq_start = eq_s; assign state_o = st;
    wire pass2 = (st == S_P2);
    // p1 goes to ue_chest in pass 1, p2 to ue_pdsch_eq in pass 2; the other stream is consumed and dropped
    assign m_p1_tdata = s_p1_tdata; assign m_p1_tuser = s_p1_tuser; assign m_p1_tkeep = s_p1_tkeep;
    assign m_p1_tstrb = s_p1_tstrb; assign m_p1_tlast = s_p1_tlast;
    assign m_p1_tvalid = s_p1_tvalid & ~pass2;
    assign s_p1_tready = pass2 ? 1'b1 : m_p1_tready;
    assign m_p2_tdata = s_p2_tdata; assign m_p2_tuser = s_p2_tuser; assign m_p2_tkeep = s_p2_tkeep;
    assign m_p2_tstrb = s_p2_tstrb; assign m_p2_tlast = s_p2_tlast;
    assign m_p2_tvalid = s_p2_tvalid & pass2;
    assign s_p2_tready = pass2 ? m_p2_tready : 1'b1;
    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; rd_s <= 1'b0; ch_s <= 1'b0; eq_s <= 1'b0; rd_d <= 1'b0; ch_d <= 1'b0; eq_d <= 1'b0;
            seq <= f_seq; f_done_seq <= f_seq; p_done_seq <= f_seq;
        end else begin
            if (rd_s && rd_ready) rd_s <= 1'b0;
            if (ch_s && ch_ready) ch_s <= 1'b0;
            if (eq_s && eq_ready) eq_s <= 1'b0;
            if (rd_done) rd_d <= 1'b1;
            if (ch_done) ch_d <= 1'b1;
            if (eq_done) eq_d <= 1'b1;
            case (st)
            S_IDLE: if (f_seq != seq) begin
                        seq <= f_seq; jobw <= f_jobw; rd_s <= 1'b1; ch_s <= 1'b1; rd_d <= 1'b0; ch_d <= 1'b0; st <= S_P1;
                    end
            S_P1:   if (rd_d && ch_d && !rd_s && !ch_s) begin
                        rd_s <= 1'b1; eq_s <= 1'b1; rd_d <= 1'b0; eq_d <= 1'b0; st <= S_P2;
                    end
            S_P2:   begin
                        if (rd_d && !rd_s) p_done_seq <= seq;
                        if (rd_d && eq_d && !rd_s && !eq_s) begin f_done_seq <= seq; st <= S_IDLE; end
                    end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

module u9_mstart (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rst_n" *)
    input  wire         clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n,
    input  wire [127:0] m_go,
    input  wire [7:0]   m_go_seq,
    output reg  [7:0]   m_done_seq = 8'd0,
    output reg  [127:0] jobw = 128'd0,
    output reg          ap_start = 1'b0,
    input  wire         ap_ready,
    input  wire         ap_done
);
    reg [7:0] seq = 8'd0; reg busy = 1'b0;
    always @(posedge clk) begin
        if (!rst_n) begin seq <= m_go_seq; m_done_seq <= m_go_seq; ap_start <= 1'b0; busy <= 1'b0; end
        else begin
            if (ap_start && ap_ready) ap_start <= 1'b0;
            if (!busy && m_go_seq != seq) begin seq <= m_go_seq; jobw <= m_go; ap_start <= 1'b1; busy <= 1'b1; end
            else if (busy && ap_done) begin m_done_seq <= seq; busy <= 1'b0; end
        end
    end
endmodule

module u9_lostw (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF m_rec, ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,
    input  wire [63:0] m_lost,
    input  wire [7:0]  m_lost_seq,
    output reg  [31:0] n_drop = 32'd0,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_rec TDATA" *)  output reg  [63:0] m_rec_tdata = 64'd0,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_rec TKEEP" *)  output wire [7:0]  m_rec_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_rec TSTRB" *)  output wire [7:0]  m_rec_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_rec TLAST" *)  output wire        m_rec_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_rec TVALID" *) output reg         m_rec_tvalid = 1'b0,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_rec TREADY" *) input  wire        m_rec_tready
);
    reg [7:0] seq = 8'd0;
    assign m_rec_tkeep = 8'hFF; assign m_rec_tstrb = 8'hFF; assign m_rec_tlast = 1'b1;
    always @(posedge clk) begin
        if (!rst_n) begin seq <= m_lost_seq; m_rec_tvalid <= 1'b0; end
        else begin
            if (m_rec_tvalid && m_rec_tready) m_rec_tvalid <= 1'b0;
            if (m_lost_seq != seq) begin
                seq <= m_lost_seq;
                if (m_rec_tvalid && !m_rec_tready) n_drop <= n_drop + 1;   // one word pending: the newer one is dropped, counted
                else begin m_rec_tdata <= m_lost; m_rec_tvalid <= 1'b1; end
            end
        end
    end
endmodule

module u9_pktmux #(parameter MODE = 0) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_a:s_b:m, ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,
    input  wire        sel,          // MODE 0: 1 = input B (ue_jobdmx replay_mode)
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_a TDATA" *)  input  wire [63:0] s_a_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_a TKEEP" *)  input  wire [7:0]  s_a_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_a TLAST" *)  input  wire        s_a_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_a TVALID" *) input  wire        s_a_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_a TREADY" *) output wire        s_a_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_b TDATA" *)  input  wire [63:0] s_b_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_b TKEEP" *)  input  wire [7:0]  s_b_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_b TLAST" *)  input  wire        s_b_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_b TVALID" *) input  wire        s_b_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_b TREADY" *) output wire        s_b_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TDATA" *)  output wire [63:0] m_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TKEEP" *)  output wire [7:0]  m_tkeep,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TSTRB" *)  output wire [7:0]  m_tstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TLAST" *)  output wire        m_tlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TVALID" *) output wire        m_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m TREADY" *) input  wire        m_tready
);
    reg src = 1'b0, inpkt = 1'b0;   // src 0 = A, 1 = B; changes only between packets
    wire hs = m_tvalid & m_tready;
    wire nxt = (MODE == 0) ? sel : (s_a_tvalid ? 1'b0 : (s_b_tvalid ? 1'b1 : src));
    always @(posedge clk) begin
        if (!rst_n) begin src <= 1'b0; inpkt <= 1'b0; end
        else begin
            if (hs) inpkt <= ~m_tlast;
            if (!inpkt && !(hs && !m_tlast)) src <= nxt;
        end
    end
    assign m_tdata  = src ? s_b_tdata : s_a_tdata;
    assign m_tkeep  = src ? s_b_tkeep : s_a_tkeep;
    assign m_tstrb  = m_tkeep;
    assign m_tlast  = src ? s_b_tlast : s_a_tlast;
    assign m_tvalid = src ? s_b_tvalid : s_a_tvalid;
    assign s_a_tready = ~src & m_tready;
    assign s_b_tready =  src & m_tready;
endmodule

// rstn_ul (rf_clk) is unchanged.
module u9_rstgen (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 d8_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET d8_rstn:rstn_pd:rstn_pc:rstn_ms:rstn_ul8" *)
    input  wire       d8_clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 d8_rstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire       d8_rstn,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 rf_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rf_rstn:rstn_ul" *)
    input  wire       rf_clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rf_rstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire       rf_rstn,
    input  wire [5:0] rst_o,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn_pd RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    output reg        rstn_pd = 1'b0,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn_pc RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    output reg        rstn_pc = 1'b0,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn_ms RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    output reg        rstn_ms = 1'b0,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn_ul8 RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    output reg        rstn_ul8 = 1'b0,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn_ul RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    output reg        rstn_ul = 1'b0,
    output wire       srst_ring,      // rf_clk, active high (ue_refork srst)
    output wire       rst_rec         // d8_clk, active high (ue_recmux rst_rec)
);
    always @(posedge d8_clk) begin
        rstn_pd <= d8_rstn & ~rst_o[0]; rstn_pc <= d8_rstn & ~rst_o[1]; rstn_ms <= d8_rstn & ~rst_o[2];
        rstn_ul8 <= d8_rstn & ~rst_o[3];
    end
    assign rst_rec = rst_o[5];
    wire ul_s, ring_s;
    xpm_cdc_single #(.DEST_SYNC_FF(2), .INIT_SYNC_FF(1), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(1)) u_ul (
        .src_clk(d8_clk), .src_in(rst_o[3]), .dest_clk(rf_clk), .dest_out(ul_s));
    xpm_cdc_single #(.DEST_SYNC_FF(2), .INIT_SYNC_FF(1), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(1)) u_ring (
        .src_clk(d8_clk), .src_in(rst_o[4]), .dest_clk(rf_clk), .dest_out(ring_s));
    always @(posedge rf_clk) rstn_ul <= rf_rstn & ~ul_s;
    assign srst_ring = ring_s;
endmodule

module u9_now (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    input  wire        clk,
    input  wire [31:0] now_in,          // ue_time now32 {frame [30:21], slot [20:16], sample [15:0]} (rf_clk; d8 = 2 x rf)
    output reg  [31:0] now_q = 32'd0,
    output reg  [15:0] slot_q = 16'd0
);
    wire [9:0] fr = now_in[30:21];
    wire [4:0] sl = now_in[20:16];
    always @(posedge clk) begin
        now_q  <= now_in;
        slot_q <= {2'b00, fr, 4'b0000} + {4'b0000, fr, 2'b00} + {11'd0, sl};
    end
endmodule

module u9_slotx (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 rf_clk CLK" *)
    input  wire       rf_clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 d8_clk CLK" *)
    input  wire       d8_clk,
    input  wire [7:0] slot_g_rf,     // ue_refork slot_g (already Gray-coded)
    input  wire       grid_v_rf,
    output wire [7:0] slot_g,
    output wire       grid_v
);
    xpm_cdc_array_single #(.DEST_SYNC_FF(2), .INIT_SYNC_FF(1), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(1), .WIDTH(8)) u_g (
        .src_clk(rf_clk), .src_in(slot_g_rf), .dest_clk(d8_clk), .dest_out(slot_g));
    xpm_cdc_single #(.DEST_SYNC_FF(2), .INIT_SYNC_FF(1), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(1)) u_v (
        .src_clk(rf_clk), .src_in(grid_v_rf), .dest_clk(d8_clk), .dest_out(grid_v));
endmodule

module u9_cntx (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 src_clk CLK" *)
    input  wire        src_clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 dest_clk CLK" *)
    input  wire        dest_clk,
    input  wire [31:0] cnt_in,       // source-clock counter (+1 at most per src_clk)
    output wire [31:0] cnt_out       // the same count on dest_clk
);
    xpm_cdc_gray #(.DEST_SYNC_FF(2), .INIT_SYNC_FF(1), .REG_OUTPUT(1), .SIM_ASSERT_CHK(0), .SIM_LOSSLESS_GRAY_CHK(0), .WIDTH(32)) u_g (
        .src_clk(src_clk), .src_in_bin(cnt_in), .dest_clk(dest_clk), .dest_out_bin(cnt_out));
endmodule

module u9_pipe64 (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    input  wire        clk,             // destination clock (rf_clk); source on d8_clk of the same MMCM
    input  wire [63:0] d,
    output reg  [63:0] q = 64'd0
);
    reg [63:0] q0 = 64'd0;
    always @(posedge clk) begin q0 <= d; q <= q0; end
endmodule

module u9_af2 (
    input  wire       din0_pf,
    input  wire       ctrl0_pf,
    input  wire       din1_pf,
    input  wire       ctrl1_pf,
    output wire [1:0] afull
);
    assign afull = {din1_pf | ctrl1_pf, din0_pf | ctrl0_pf};
endmodule

module u9_or2 (
    input  wire a,
    input  wire b,
    output wire o
);
    assign o = a | b;
endmodule

module u9_inv (
    input  wire a,
    output wire o
);
    assign o = ~a;
endmodule

// PL DDR4 at 0x10_0000_0000 (PYNQ's address, as in the O-DU): soft buffers +0 (32-B words), payload ring +1 GB (16-B words).
module u9_const (
    output wire [63:0] sb_base,
    output wire [63:0] pl_base
);
    assign sb_base = 64'h0000_0000_8000_0000;
    assign pl_base = 64'h0000_0001_0400_0000;
endmodule

module u9_ddr_stat (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    input  wire       clk,
    input  wire       calib_done,
    input  wire       ui_rst,
    output wire [1:0] stat
);
    xpm_cdc_single #(.DEST_SYNC_FF(4), .INIT_SYNC_FF(1), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(0)) u_cal (
        .src_clk(1'b0), .src_in(calib_done), .dest_clk(clk), .dest_out(stat[0]));
    xpm_cdc_single #(.DEST_SYNC_FF(4), .INIT_SYNC_FF(1), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(0)) u_rst (
        .src_clk(1'b0), .src_in(ui_rst), .dest_clk(clk), .dest_out(stat[1]));
endmodule

// Replay mode without a grid (the B-checks) is not cleared by grid_v: there the replayed packets are the ring's
// clock.
module u9_ringclr (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 d8_clk CLK" *)
    input  wire       d8_clk,
    input  wire       grid_v,        // u9_slotx grid_v (d8_clk)
    input  wire       replay_mode,   // ue_jobdmx replay_mode (d8_clk)
    input  wire [5:0] rst_o,         // ue_jobdmx rst_o (d8_clk, 32-clock pulses): bit 4 = FAB_RST RING
    output reg        clr = 1'b1     // ue_rering clr
);
    always @(posedge d8_clk) clr <= (~grid_v & ~replay_mode) | rst_o[4];
endmodule
