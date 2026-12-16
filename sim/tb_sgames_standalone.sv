// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
// Standalone SGAMES RTL simulation testbench.
//
// Compiles `rtl/sgames_core.v`, `rtl/sgames_video.v`, `rtl/sgames_axis_latch.v`,
// and `rtl/sgames_gpio_sync4.v` together in a single compilation unit with zero
// proprietary IP netlists and verifies:
//   1. Autonomous 30 Hz VBLANK tick handshake from `sgames_video` to `sgames_core`
//   2. Complete PPU frame packet emission (`0xA55A....` -> `0x5AA50001`) well
//      within the 96,800-cycle VBLANK window
//   3. Zero-skew atomic telemetry publication (`stat0..stat3`, `perf`)
//   4. Strict II = 1 continuous 3-lane DVI 1.0 TMDS output (0 bubbles)
//   5. Exact CTA-861 VIC 34 1920x1080@30Hz framing (VSYNC=11000 clocks,
//      HSYNC=1080 active lines, 2,073,600 pixels) and bit-exact TMDS-decoded
//      RGB CRC match against the Arcade OS Home frame (`0xcd3d442b`)
//
// Plusargs:
//   +FAST_SMOKE=1   Stop after 4 active video lines (quick smoke check)
//   +PPM_OUT=<path> Optional 1920x1080 binary PPM screenshot capture
`timescale 1ns / 1ps

module tb_sgames_standalone;

    reg clk   = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg  [31:0] key_state = 32'd0;
    reg  [3:0]  pb_raw    = 4'd0;
    reg  [1:0]  sw_raw    = 2'b01;

    wire [3:0] btn_sync_v;
    wire [3:0] sw_sync_v;
    sgames_gpio_sync4 #(.FREQ_HZ(74250000), .OUT_BITS(4)) u_btn_sync (
        .clk(clk), .rst_n(rst_n),
        .in_0(pb_raw[0]), .in_1(pb_raw[1]), .in_2(pb_raw[2]), .in_3(pb_raw[3]),
        .value(btn_sync_v), .raw_0(), .raw_1(), .raw_2(), .raw_3()
    );
    sgames_gpio_sync4 #(.FREQ_HZ(74250000), .OUT_BITS(4)) u_sw_sync (
        .clk(clk), .rst_n(rst_n),
        .in_0(sw_raw[0]), .in_1(sw_raw[1]), .in_2(1'b0), .in_3(1'b0),
        .value(sw_sync_v), .raw_0(), .raw_1(), .raw_2(), .raw_3()
    );

    wire [31:0] tick_tdata, ppu_tdata, stat_tdata, tmds_tdata;
    wire        tick_tvalid, tick_tready;
    wire        ppu_tvalid, ppu_tready;
    wire        stat_tvalid, stat_tready;
    wire        tmds_tvalid;

    wire [31:0] stat0_tdata, stat1_tdata, stat2_tdata, stat3_tdata;
    wire        stat0_tvalid, stat1_tvalid, stat2_tvalid, stat3_tvalid;
    wire [31:0] perf_tdata, board_io_tdata, leds_tdata;
    wire        perf_tvalid, board_io_tvalid, leds_tvalid;

    sgames_core u_core (
        .clk             (clk),
        .rst_n           (rst_n),
        .tick_in_tdata   (tick_tdata),
        .tick_in_tvalid  (tick_tvalid),
        .tick_in_tready  (tick_tready),
        .ppu_out_tdata   (ppu_tdata),
        .ppu_out_tvalid  (ppu_tvalid),
        .ppu_out_tready  (ppu_tready),
        .stat_out_tdata  (stat_tdata),
        .stat_out_tvalid (stat_tvalid),
        .stat_out_tready (stat_tready)
    );

    sgames_video u_video (
        .clk                (clk),
        .rst_n              (rst_n),
        .in_param_0         (key_state),
        .in_param_1         (32'd0),
        .in_param_2         (btn_sync_v),
        .in_param_3         (sw_sync_v),
        .ppu_in_tdata       (ppu_tdata),
        .ppu_in_tvalid      (ppu_tvalid),
        .ppu_in_tready      (ppu_tready),
        .stat_in_tdata      (stat_tdata),
        .stat_in_tvalid     (stat_tvalid),
        .stat_in_tready     (stat_tready),
        .tick_out_tdata     (tick_tdata),
        .tick_out_tvalid    (tick_tvalid),
        .tmds_out_tdata     (tmds_tdata),
        .tmds_out_tvalid    (tmds_tvalid),
        .stat0_out_tdata    (stat0_tdata),
        .stat0_out_tvalid   (stat0_tvalid),
        .stat1_out_tdata    (stat1_tdata),
        .stat1_out_tvalid   (stat1_tvalid),
        .stat2_out_tdata    (stat2_tdata),
        .stat2_out_tvalid   (stat2_tvalid),
        .stat3_out_tdata    (stat3_tdata),
        .stat3_out_tvalid   (stat3_tvalid),
        .perf_out_tdata     (perf_tdata),
        .perf_out_tvalid    (perf_tvalid),
        .board_io_out_tdata (board_io_tdata),
        .board_io_out_tvalid(board_io_tvalid),
        .leds_out_tdata     (leds_tdata),
        .leds_out_tvalid    (leds_tvalid)
    );

    wire [31:0] stat0_reg, stat1_reg, stat2_reg, stat3_reg, perf_reg, board_io_reg;
    wire [9:0]  leds_reg;
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(32)) u_l0 (.clk(clk), .rst_n(rst_n), .s_axis_tdata(stat0_tdata),    .s_axis_tvalid(stat0_tvalid),    .data_out(stat0_reg),    .data_out_n());
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(32)) u_l1 (.clk(clk), .rst_n(rst_n), .s_axis_tdata(stat1_tdata),    .s_axis_tvalid(stat1_tvalid),    .data_out(stat1_reg),    .data_out_n());
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(32)) u_l2 (.clk(clk), .rst_n(rst_n), .s_axis_tdata(stat2_tdata),    .s_axis_tvalid(stat2_tvalid),    .data_out(stat2_reg),    .data_out_n());
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(32)) u_l3 (.clk(clk), .rst_n(rst_n), .s_axis_tdata(stat3_tdata),    .s_axis_tvalid(stat3_tvalid),    .data_out(stat3_reg),    .data_out_n());
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(32)) u_lp (.clk(clk), .rst_n(rst_n), .s_axis_tdata(perf_tdata),     .s_axis_tvalid(perf_tvalid),     .data_out(perf_reg),     .data_out_n());
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(32)) u_lb (.clk(clk), .rst_n(rst_n), .s_axis_tdata(board_io_tdata), .s_axis_tvalid(board_io_tvalid), .data_out(board_io_reg), .data_out_n());
    sgames_axis_latch #(.DATA_BITS(32), .OUT_BITS(10)) u_ll (.clk(clk), .rst_n(rst_n), .s_axis_tdata(leds_tdata),     .s_axis_tvalid(leds_tvalid),     .data_out(leds_reg),     .data_out_n());

    // DVI 1.0 10b -> 8b combinational TMDS decoder on `tmds_out_tdata`
    wire [9:0] tmds0 = tmds_tdata[9:0];
    wire [9:0] tmds1 = tmds_tdata[19:10];
    wire [9:0] tmds2 = tmds_tdata[29:20];

    wire is_ctrl0 = (tmds0 == 10'b1101010100) || (tmds0 == 10'b0010101011) ||
                    (tmds0 == 10'b0101010100) || (tmds0 == 10'b1010101011);
    wire dec_de    = tmds_tvalid && !is_ctrl0;
    wire dec_hsync = tmds_tvalid && ((tmds0 == 10'b0010101011) || (tmds0 == 10'b1010101011));
    wire dec_vsync = tmds_tvalid && ((tmds0 == 10'b0101010100) || (tmds0 == 10'b1010101011));

    wire [7:0] d0 = tmds0[9] ? ~tmds0[7:0] : tmds0[7:0];
    wire [7:0] d1 = tmds1[9] ? ~tmds1[7:0] : tmds1[7:0];
    wire [7:0] d2 = tmds2[9] ? ~tmds2[7:0] : tmds2[7:0];

    function automatic [7:0] tmds_decode_byte(input [7:0] d, input bit8);
        integer k;
        reg [7:0] out_b;
        begin
            out_b[0] = d[0];
            for (k = 1; k < 8; k = k + 1)
                out_b[k] = bit8 ? (d[k] ^ d[k-1]) : ~(d[k] ^ d[k-1]);
            tmds_decode_byte = out_b;
        end
    endfunction

    wire [7:0] dec_b = tmds_decode_byte(d0, tmds0[8]);
    wire [7:0] dec_g = tmds_decode_byte(d1, tmds1[8]);
    wire [7:0] dec_r = tmds_decode_byte(d2, tmds2[8]);

    // 32-bit FNV-1a digest over packed 24-bit RGB pixels (matches reference vectors)
    localparam [31:0] GOLDEN_MENU_HOME_CRC = 32'hCD3D_442B;
    localparam [31:0] COMMIT_MAGIC         = 32'h5AA5_0001;
    localparam [31:0] SPRITE_TAG           = 32'h5AA5_0002;

    integer fast_smoke = 0;
    reg [8*256-1:0] ppm_out = "";

    initial begin
        integer rc, pfd, cyc, errors;
        integer tick_seen, pkt_words, expect_spr, pkt_done, core_cyc;
        integer tmds_started, bubbles, vs_clks, vs_done, prev_vs;
        integer active_px, hsync_lines, prev_de;
        integer skew_err, stat_pub_seen;
        reg [31:0] crc_acc, prev_stat3;

        errors        = 0;
        tick_seen     = 0;
        pkt_words     = 0;
        expect_spr    = 0;
        pkt_done      = 0;
        core_cyc      = 0;
        tmds_started  = 0;
        bubbles       = 0;
        vs_clks       = 0;
        vs_done       = 0;
        prev_vs       = 0;
        active_px     = 0;
        hsync_lines   = 0;
        prev_de       = 0;
        skew_err      = 0;
        stat_pub_seen = 0;
        crc_acc       = 32'h811C_9DC5;
        prev_stat3    = 32'd0;
        pfd           = 0;

        rc = $value$plusargs("FAST_SMOKE=%d", fast_smoke);
        rc = $value$plusargs("PPM_OUT=%s", ppm_out);

        if (ppm_out != "" && fast_smoke == 0) begin
            pfd = $fopen(ppm_out, "wb");
            if (pfd != 0)
                $fwrite(pfd, "P6\n1920 1080\n255\n");
        end

        $display("=== SGAMES Standalone RTL Verification (mode=%0s) ===",
                 fast_smoke ? "FAST_SMOKE" : "FULL_1080P30");

        rst_n = 1'b0;
        repeat (16) @(posedge clk);
        rst_n = 1'b1;

        for (cyc = 0; cyc < 2600000; cyc = cyc + 1) begin
            @(posedge clk);

            // Track VBLANK tick handshake
            if (tick_tvalid) begin
                if (!tick_tready) begin
                    $display("FAIL: tick_in_tready dropped during tick_out_tvalid at cyc=%0d", cyc);
                    errors = errors + 1;
                end
                if (!tick_seen)
                    tick_seen = 1;
            end

            // Track sgames_core PPU command packet
            if (tick_seen && !pkt_done) begin
                core_cyc = core_cyc + 1;
                if (ppu_tvalid && ppu_tready) begin
                    pkt_words = pkt_words + 1;
                    if (expect_spr) begin
                        expect_spr = 0;
                    end else if (ppu_tdata == SPRITE_TAG) begin
                        expect_spr = 1;
                    end else if (ppu_tdata == COMMIT_MAGIC) begin
                        pkt_done = 1;
                    end
                end
            end

            // Verify zero-skew atomic telemetry publication on frame_cnt increment
            if (stat3_reg !== prev_stat3) begin
                if (stat3_reg > 0 && perf_reg == 0)
                    skew_err = skew_err + 1;
                stat_pub_seen = stat_pub_seen + 1;
                prev_stat3 = stat3_reg;
            end

            // Track strict II = 1 continuous TMDS stream
            if (tmds_tvalid)
                tmds_started = 1;
            else if (tmds_started)
                bubbles = bubbles + 1;

            // Measure first CTA-861 VIC 34 VSYNC pulse (5 lines = 11,000 clocks)
            if (dec_vsync && !vs_done)
                vs_clks = vs_clks + 1;
            if (prev_vs && !dec_vsync && !vs_done)
                vs_done = 1;
            prev_vs = dec_vsync;

            // Track active 1920x1080 pixels after VBLANK completes
            if (vs_done) begin
                if (dec_de) begin
                    active_px = active_px + 1;
                    crc_acc   = (crc_acc ^ {8'd0, dec_r, dec_g, dec_b}) * 32'h0100_0193;
                    if (pfd != 0)
                        $fwrite(pfd, "%c%c%c", dec_r, dec_g, dec_b);
                end
                if (dec_de && !prev_de)
                    hsync_lines = hsync_lines + 1;
                prev_de = dec_de;

                if (fast_smoke && hsync_lines >= 4 && !dec_de)
                    cyc = 2600000;
                if (!fast_smoke && hsync_lines >= 1080 && !dec_de)
                    cyc = 2600000;
            end
        end

        if (pfd != 0)
            $fclose(pfd);

        if (!tick_seen || !pkt_done) begin
            $display("FAIL: core did not complete frame packet (tick_seen=%0d pkt_done=%0d)", tick_seen, pkt_done);
            errors = errors + 1;
        end
        if (core_cyc <= 0 || core_cyc >= 96800) begin
            $display("FAIL: core_cyc=%0d out of VBLANK budget (< 96800)", core_cyc);
            errors = errors + 1;
        end
        if (bubbles != 0) begin
            $display("FAIL: detected %0d TMDS II=1 valid bubbles", bubbles);
            errors = errors + 1;
        end
        if (vs_clks != 11000) begin
            $display("FAIL: VSYNC width=%0d clocks (expected 11000 for 1080p30 VIC 34)", vs_clks);
            errors = errors + 1;
        end
        if (skew_err != 0 || stat_pub_seen == 0 || stat0_reg !== 32'h0000_0100 || stat3_reg !== 32'd1) begin
            $display("FAIL: telemetry mismatch stat0=0x%08x stat3=%0d perf=%0d skew_err=%0d pubs=%0d",
                     stat0_reg, stat3_reg, perf_reg, skew_err, stat_pub_seen);
            errors = errors + 1;
        end

        if (fast_smoke) begin
            if (active_px != 4 * 1920) begin
                $display("FAIL: smoke active_px=%0d expected 7680", active_px);
                errors = errors + 1;
            end
            if (errors == 0) begin
                $display("PASS SGAMES_STANDALONE_SMOKE core_cyc=%0d beats=%0d vsync=%0d active_px=%0d bubbles=%0d stat0=0x%08x perf=%0d",
                         core_cyc, pkt_words, vs_clks, active_px, bubbles, stat0_reg, perf_reg);
                $finish;
            end
        end else begin
            if (active_px != 1920 * 1080 || hsync_lines != 1080) begin
                $display("FAIL: active_px=%0d hsync_lines=%0d (expected 2073600 / 1080)", active_px, hsync_lines);
                errors = errors + 1;
            end
            if (crc_acc !== GOLDEN_MENU_HOME_CRC) begin
                $display("FAIL: 1080p TMDS RGB CRC=0x%08x != golden 0x%08x", crc_acc, GOLDEN_MENU_HOME_CRC);
                errors = errors + 1;
            end
            if (errors == 0) begin
                $display("PASS SGAMES_STANDALONE_1080P30 core_cyc=%0d beats=%0d pixels=%0d lines=%0d vsync=%0d bubbles=%0d TMDS_CRC=0x%08x == GOLDEN",
                         core_cyc, pkt_words, active_px, hsync_lines, vs_clks, bubbles, crc_acc);
                $finish;
            end
        end

        $display("FAIL SGAMES_STANDALONE errors=%0d", errors);
        $finish;
    end

endmodule
