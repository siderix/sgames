// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
// Registered valid-only AXI4-Stream holding latch (zero input registers,
// registered outputs only). Resets `data_out` to 0 and `data_out_n` to all-1s.
`timescale 1ns / 1ps

module sgames_axis_latch #(
    parameter integer DATA_BITS = 32,
    parameter integer OUT_BITS  = 32
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axis, ASSOCIATED_RESET rst_n" *)
    input  wire                 clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                 rst_n,
    input  wire [DATA_BITS-1:0] s_axis_tdata,
    input  wire                 s_axis_tvalid,
    output reg  [OUT_BITS-1:0]  data_out   = {OUT_BITS{1'b0}},
    output reg  [OUT_BITS-1:0]  data_out_n = {OUT_BITS{1'b1}}
);
    always @(posedge clk) begin
        if (!rst_n) begin
            data_out   <= {OUT_BITS{1'b0}};
            data_out_n <= {OUT_BITS{1'b1}};
        end else if (s_axis_tvalid) begin
            data_out   <= s_axis_tdata[OUT_BITS-1:0];
            data_out_n <= ~s_axis_tdata[OUT_BITS-1:0];
        end
    end
endmodule
