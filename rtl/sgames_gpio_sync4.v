// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
// Four-bit asynchronous GPIO synchronizer (`ASYNC_REG = TRUE`, 2-FF chain).
`timescale 1ns / 1ps

module sgames_gpio_sync4 #(
    parameter integer FREQ_HZ  = 74250000,
    parameter integer OUT_BITS = 4
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME clk, FREQ_HZ 74250000, ASSOCIATED_RESET rst_n" *)
    input  wire                clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME rst_n, POLARITY ACTIVE_LOW" *)
    input  wire                rst_n,
    input  wire                in_0,
    input  wire                in_1,
    input  wire                in_2,
    input  wire                in_3,
    output wire [OUT_BITS-1:0] value,
    output wire                raw_0,
    output wire                raw_1,
    output wire                raw_2,
    output wire                raw_3
);
    (* ASYNC_REG = "TRUE" *) reg [3:0] sync0;
    (* ASYNC_REG = "TRUE" *) reg [3:0] sync1;

    always @(posedge clk) begin
        if (!rst_n) begin
            sync0 <= 4'b0000;
            sync1 <= 4'b0000;
        end else begin
            sync0 <= {in_3, in_2, in_1, in_0};
            sync1 <= sync0;
        end
    end

    assign value = sync1[OUT_BITS-1:0];
    assign {raw_3, raw_2, raw_1, raw_0} = sync1;
endmodule
