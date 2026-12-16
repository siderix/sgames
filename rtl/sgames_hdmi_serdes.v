// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
`timescale 1ns / 1ps
// Minimal Xilinx 7-Series physical I/O pad leaf for HDMI TMDS serialization.
//
// All 1920x1080@30Hz PPU scanout and 3-lane DVI 1.0 8b/10b TMDS encoding live in
// `sgames_video`. This leaf instantiates 8x `OSERDESE2` (10:1 DDR Master/Slave)
// and 4x `OBUFDS` (`TMDS_33`) primitives plus 3-lane startup blanking muxes
// (`s_axis_tvalid ? lane : CTRL0`) while the pipeline fills after reset.

module sgames_hdmi_serdes (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_pix CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axis, ASSOCIATED_RESET rst" *)
    input  wire        clk_pix,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_ser CLK" *)
    input  wire        clk_ser,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_HIGH" *)
    input  wire        rst,

    // Packed 30-bit 3-lane TMDS triple from Siderix `sgames_video/tmds_out`:
    //   [9:0]=Ch0(Blue+Sync), [19:10]=Ch1(Green), [29:20]=Ch2(Red)
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,

    (* X_INTERFACE_IGNORE = "true" *) output wire       hdmi_clk_p,
    (* X_INTERFACE_IGNORE = "true" *) output wire       hdmi_clk_n,
    (* X_INTERFACE_IGNORE = "true" *) output wire [2:0] hdmi_data_p,
    (* X_INTERFACE_IGNORE = "true" *) output wire [2:0] hdmi_data_n
);
    wire [9:0] lane [0:3];
    assign lane[0] = s_axis_tvalid ? s_axis_tdata[9:0]   : 10'b1101010100;
    assign lane[1] = s_axis_tvalid ? s_axis_tdata[19:10] : 10'b1101010100;
    assign lane[2] = s_axis_tvalid ? s_axis_tdata[29:20] : 10'b1101010100;
    assign lane[3] = 10'b00000_11111; // 1x pixel clock differential pattern

    wire [3:0] ser_out;
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g_ser
            wire sh1, sh2;
            OSERDESE2 #(
                .DATA_RATE_OQ("DDR"), .DATA_RATE_TQ("SDR"), .DATA_WIDTH(10),
                .SERDES_MODE("MASTER"), .TRISTATE_WIDTH(1), .TBYTE_CTL("FALSE"), .TBYTE_SRC("FALSE")
            ) u_m (
                .CLK(clk_ser), .CLKDIV(clk_pix), .RST(rst), .OCE(1'b1), .TCE(1'b0),
                .D1(lane[i][0]), .D2(lane[i][1]), .D3(lane[i][2]), .D4(lane[i][3]),
                .D5(lane[i][4]), .D6(lane[i][5]), .D7(lane[i][6]), .D8(lane[i][7]),
                .SHIFTIN1(sh1), .SHIFTIN2(sh2), .OQ(ser_out[i]),
                .OFB(), .TQ(), .TFB(), .SHIFTOUT1(), .SHIFTOUT2(), .TBYTEOUT(),
                .T1(1'b0), .T2(1'b0), .T3(1'b0), .T4(1'b0), .TBYTEIN(1'b0)
            );
            OSERDESE2 #(
                .DATA_RATE_OQ("DDR"), .DATA_RATE_TQ("SDR"), .DATA_WIDTH(10),
                .SERDES_MODE("SLAVE"), .TRISTATE_WIDTH(1), .TBYTE_CTL("FALSE"), .TBYTE_SRC("FALSE")
            ) u_s (
                .CLK(clk_ser), .CLKDIV(clk_pix), .RST(rst), .OCE(1'b1), .TCE(1'b0),
                .D1(1'b0), .D2(1'b0), .D3(lane[i][8]), .D4(lane[i][9]),
                .D5(1'b0), .D6(1'b0), .D7(1'b0), .D8(1'b0),
                .SHIFTIN1(1'b0), .SHIFTIN2(1'b0), .SHIFTOUT1(sh1), .SHIFTOUT2(sh2),
                .OQ(), .OFB(), .TQ(), .TFB(), .TBYTEOUT(),
                .T1(1'b0), .T2(1'b0), .T3(1'b0), .T4(1'b0), .TBYTEIN(1'b0)
            );
        end
    endgenerate

    OBUFDS #(.IOSTANDARD("TMDS_33")) u_clk (.I(ser_out[3]), .O(hdmi_clk_p),     .OB(hdmi_clk_n));
    OBUFDS #(.IOSTANDARD("TMDS_33")) u_d0  (.I(ser_out[0]), .O(hdmi_data_p[0]), .OB(hdmi_data_n[0]));
    OBUFDS #(.IOSTANDARD("TMDS_33")) u_d1  (.I(ser_out[1]), .O(hdmi_data_p[1]), .OB(hdmi_data_n[1]));
    OBUFDS #(.IOSTANDARD("TMDS_33")) u_d2  (.I(ser_out[2]), .O(hdmi_data_p[2]), .OB(hdmi_data_n[2]));
endmodule
