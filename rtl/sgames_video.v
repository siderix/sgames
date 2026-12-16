`timescale 1ns / 1ps

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
// SGAMES 1920x1080p30 Tilemap/Sprite PPU and DVI 1.0 TMDS video pipeline compiled with Siderix

// Siderix FIFO primitive.
//
// Synchronous depth-N FIFO with separate push / pop strobes.
// The authored surrounding transfer program only pushes when space exists
// and only pops when data exists. Readiness uses pre-edge occupancy.
//
// dout is registered: when `pop` rises, the next cycle's dout
// reflects the popped entry. SHOW_AHEAD exposes the existing head instead,
// for a registered, non-bypassing channel. Neither mode has an input register.

module sgames_video__siderix_fifo #(
    parameter integer DATA_W = 32,
    parameter integer DEPTH  = 4,
    parameter integer SHOW_AHEAD = 0,
    parameter STORAGE_STYLE = "auto",
    parameter integer INITIAL_COUNT = 0,
    parameter [DATA_W*DEPTH-1:0] INIT_WORDS = {DATA_W*DEPTH{1'b0}}
) (
    input  wire              clk,
    input  wire              reset,
    // Used only by SHOW_AHEAD channels. Initialization precedes transfers on
    // the same edge, so a composition starts without a hidden setup clock.
    input  wire              initialize,
    input  wire              push,
    input  wire              pop,
    input  wire [DATA_W-1:0] din,
    output reg  [DATA_W-1:0] dout,
    output wire              empty,
    output wire              full,
    output wire [((DEPTH <= 1) ? 1 : $clog2(DEPTH + 1))-1:0] occupancy
);
    // Address width: ceil_log2(DEPTH), min 1.
    localparam integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH);
    localparam integer COUNT_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH + 1);

    generate
        if (SHOW_AHEAD != 0 && INITIAL_COUNT == 0 && DEPTH == 2) begin : skid2
            // Compact 2-slot shift/skid FIFO: head_q drives dout directly with
            // zero combinational read mux and zero pointer registers.
            reg [DATA_W-1:0] head_q = {DATA_W{1'b0}};
            reg [DATA_W-1:0] skid_q = {DATA_W{1'b0}};
            reg [1:0] skid_level = 2'd0;
            wire [1:0] vis_level = initialize ? 2'd0 : skid_level;
            assign empty = (vis_level == 2'd0);
            assign full  = (vis_level == 2'd2);
            assign occupancy = vis_level;
            wire pop_ok  = pop && !empty;
            wire push_ok = push && (!full || pop_ok);
            initial dout = {DATA_W{1'b0}};
            always @* dout = initialize ? {DATA_W{1'b0}} : head_q;
            always @(posedge clk) begin
                if (reset) begin
                    skid_level <= 2'd0;
                end else begin
                    case ({push_ok, pop_ok})
                        2'b10: begin
                            if (vis_level == 2'd0) head_q <= din;
                            else skid_q <= din;
                            skid_level <= vis_level + 2'd1;
                        end
                        2'b01: begin
                            if (vis_level == 2'd2) head_q <= skid_q;
                            skid_level <= vis_level - 2'd1;
                        end
                        2'b11: begin
                            if (vis_level == 2'd1) head_q <= din;
                            else begin
                                head_q <= skid_q;
                                skid_q <= din;
                            end
                            skid_level <= vis_level;
                        end
                        default: skid_level <= vis_level;
                    endcase
                end
            end
        end else begin : generic_fifo
            (* ram_style = STORAGE_STYLE *) reg [DATA_W-1:0] mem [0:DEPTH-1];
            reg [ADDR_W-1:0] wr_ptr;
            reg [ADDR_W-1:0] rd_ptr;
            reg [COUNT_W-1:0] level;
            integer power_up_index;
            initial for (power_up_index = 0; power_up_index < DEPTH; power_up_index = power_up_index + 1) mem[power_up_index] = 0;
            wire init_channel = (SHOW_AHEAD != 0) && initialize;
            wire [COUNT_W-1:0] visible_level = init_channel ? INITIAL_COUNT : level;
            wire [ADDR_W-1:0] read_index = init_channel ? 0 : rd_ptr;
            wire [ADDR_W-1:0] write_index = init_channel ?
                ((INITIAL_COUNT == DEPTH) ? 0 : INITIAL_COUNT) : wr_ptr;

            assign empty = (visible_level == 0);
            assign full  = (visible_level == DEPTH);
            assign occupancy = visible_level;
            wire pop_accepted = pop && !empty;
            wire push_accepted = push && (!full || pop_accepted);

            if (SHOW_AHEAD) begin : head_output
                always @* dout = init_channel ? INIT_WORDS[0 +: DATA_W] : mem[read_index];
            end else begin : pop_output
                always @(posedge clk) begin
                    if (reset) dout <= {DATA_W{1'b0}};
                    else if (pop && !empty) dout <= mem[rd_ptr];
                end
            end

            // Reset sets the pointers and level, so a word stored during reset outside
            // the initial tokens is never visible; only those tokens take reset priority.
            if (INITIAL_COUNT > 0) begin : mem_with_init
                integer init_index;
                always @(posedge clk) begin
                    if (reset || init_channel)
                        for (init_index = 0; init_index < INITIAL_COUNT; init_index = init_index + 1)
                            mem[init_index] <= INIT_WORDS[init_index*DATA_W +: DATA_W];
                    if (push_accepted && !(reset && write_index < INITIAL_COUNT))
                        mem[write_index] <= din;
                end
            end else begin : mem_no_init
                always @(posedge clk) begin
                    if (push_accepted)
                        mem[write_index] <= din;
                end
            end

            always @(posedge clk) begin
                if (reset) begin
                    wr_ptr <= (INITIAL_COUNT == DEPTH) ? 0 : INITIAL_COUNT;
                    rd_ptr <= 0;
                    level  <= INITIAL_COUNT;
                end else begin
                    if (init_channel) begin
                        wr_ptr <= (INITIAL_COUNT == DEPTH) ? 0 : INITIAL_COUNT;
                        rd_ptr <= 0;
                    end
                    if (push_accepted)
                        wr_ptr <= (write_index == DEPTH - 1) ? 0 : write_index + 1;
                    if (pop_accepted) begin
                        rd_ptr <= (read_index == DEPTH - 1) ? 0 : read_index + 1;
                    end
                    case ({push_accepted, pop_accepted})
                        2'b10: level <= visible_level + 1;
                        2'b01: level <= visible_level - 1;
                        default: level <= visible_level;
                    endcase
                end
            end
        end
    endgenerate
endmodule

// Siderix RAM-backed channel FIFO.
//
// The same registered show-ahead channel as `siderix_fifo` with SHOW_AHEAD=1
// and no initial tokens: pre-edge occupancy decides empty and full, a push
// becomes the visible head on the next clock. Validity qualifies the head;
// storage powers up at zero. One inferred 1W1R RAM uses the selected RAM_STYLE.
// READ_LATENCY 0 drives the head; READ_LATENCY 1 prefetches it with write bypass,
// so the head keeps the registers channel's timing exactly.

module sgames_video__siderix_fifo_ram #(
    parameter integer DATA_W = 32,
    parameter integer DEPTH = 512,
    parameter integer READ_LATENCY = 1,
    parameter RAM_STYLE = "block",
    parameter integer TAIL_W = 0
) (
    input  wire              clk,
    input  wire              reset,
    // Initialization empties the channel before this edge's transfers.
    input  wire              initialize,
    input  wire              push,
    input  wire              pop,
    input  wire [DATA_W-1:0] din,
    output wire [DATA_W-1:0] dout,
    output wire              empty,
    output wire              full,
    output wire [((DEPTH <= 1) ? 1 : $clog2(DEPTH + 1))-1:0] occupancy
);
    localparam integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH);
    localparam integer COUNT_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH + 1);

    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;
    reg [COUNT_W-1:0] level;
    wire [COUNT_W-1:0] visible_level = initialize ? {COUNT_W{1'b0}} : level;
    wire [ADDR_W-1:0] read_index = initialize ? {ADDR_W{1'b0}} : rd_ptr;
    wire [ADDR_W-1:0] write_index = initialize ? {ADDR_W{1'b0}} : wr_ptr;
    assign empty = (visible_level == 0);
    assign full  = (visible_level == DEPTH);
    assign occupancy = visible_level;
    wire pop_accepted = pop && !empty;
    wire push_accepted = push && (!full || pop_accepted);
    wire [ADDR_W-1:0] next_read = !pop_accepted ? read_index :
        (read_index == DEPTH - 1) ? {ADDR_W{1'b0}} : read_index + 1'b1;

    wire [DATA_W-1:0] mem_dout;

    generate
        if (TAIL_W > 0 && TAIL_W < DATA_W) begin : split_mem
            localparam integer MAIN_W = DATA_W - TAIL_W;
            (* ram_style = RAM_STYLE *) reg [MAIN_W-1:0] main_mem [0:DEPTH-1];
            (* ram_style = "distributed" *) reg [TAIL_W-1:0] tail_mem [0:DEPTH-1];
            integer power_up_index;
            initial for (power_up_index = 0; power_up_index < DEPTH; power_up_index = power_up_index + 1) begin
                main_mem[power_up_index] = 0;
                tail_mem[power_up_index] = 0;
            end
            always @(posedge clk)
                // Reset clears the pointers and level, so a word stored during reset
                // is never visible; the RAM write enable carries no reset term.
                if (push_accepted) begin
                    main_mem[write_index] <= din[MAIN_W-1:0];
                    tail_mem[write_index] <= din[DATA_W-1:MAIN_W];
                end
            if (READ_LATENCY == 0) begin : combinational_read
                assign mem_dout = {tail_mem[read_index], main_mem[read_index]};
            end else begin : registered_read
                reg [MAIN_W-1:0] main_q = 0;
                reg [TAIL_W-1:0] tail_q = 0;
                always @(posedge clk) begin
                    main_q <= main_mem[next_read];
                    tail_q <= tail_mem[next_read];
                end
                assign mem_dout = {tail_q, main_q};
            end
        end else begin : unified_mem
            (* ram_style = RAM_STYLE *) reg [DATA_W-1:0] mem [0:DEPTH-1];
            integer power_up_index;
            initial for (power_up_index = 0; power_up_index < DEPTH; power_up_index = power_up_index + 1) mem[power_up_index] = 0;
            always @(posedge clk)
                // Reset clears the pointers and level, so a word stored during reset
                // is never visible; the RAM write enable carries no reset term.
                if (push_accepted) mem[write_index] <= din;
            if (READ_LATENCY == 0) begin : combinational_read
                assign mem_dout = mem[read_index];
            end else begin : registered_read
                reg [DATA_W-1:0] ram_q = 0;
                always @(posedge clk) ram_q <= mem[next_read];
                assign mem_dout = ram_q;
            end
        end

        if (READ_LATENCY == 0) begin : combinational_head
            assign dout = mem_dout;
        end else begin : prefetched_head
            reg [DATA_W-1:0] bypass_q = 0;
            reg bypass_head = 0;
            // The head after this edge is the word this edge writes exactly
            // when the write lands at the next read index.
            always @(posedge clk) begin
                if (reset) bypass_head <= 1'b0;
                else bypass_head <= push_accepted && (write_index == next_read);
                // bypass_head is only high on the single cycle following a colliding push,
                // so unconditional capture avoids a wide push_accepted CE fanout cone.
                bypass_q <= din;
            end
            assign dout = bypass_head ? bypass_q : mem_dout;
        end
    endgenerate

    always @(posedge clk) begin
        if (reset) begin
            wr_ptr <= 0;
            rd_ptr <= 0;
            level  <= 0;
        end else begin
            wr_ptr <= !push_accepted ? write_index :
                (write_index == DEPTH - 1) ? {ADDR_W{1'b0}} : write_index + 1'b1;
            rd_ptr <= next_read;
            case ({push_accepted, pop_accepted})
                2'b10: level <= visible_level + 1'b1;
                2'b01: level <= visible_level - 1'b1;
                default: level <= visible_level;
            endcase
        end
    end
endmodule

module sgames_video__siderix_operator_f0_d1000000003_service0_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    input [31:0] in_param_0,
    input [3:0] in_param_1,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    input [31:0] stream_pin_endpoint0_ingress0,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output [1:0] stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output [1:0] stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    input stream_pin_endpoint1_available_next,
    output [1:0] stream_pin_endpoint1_reserved_next,
    output stream_pin_endpoint1_quota_next,
    output [31:0] stream_pin_endpoint1_field0,
    output [31:0] stream_pin_endpoint1_field1,
    output [31:0] stream_pin_endpoint1_field2
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    string siderix_input_0;
    string siderix_input_1;
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_ppu_in;
    string siderix_stream_cmd_out;
    `endif
    // M14 kernel interface contract:
//   param `ppu_in` (in, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `ppu_in`
//   param `cmd_out` (out, stream [96b, 3 field(s), 12B storage], axis, data=96b) → stream `cmd_out`
//   param `ctrl_in` (in, scalar [32 bits], axilite subordinate id=`control`, offset=0x18 (stub))
//   param `btn_in` (in, scalar [4 bits], axilite subordinate id=`control`, offset=0x20 (stub))
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk2000001_admission_first_q = 1'd1;
reg blk2000001_token_first_s0 = 1'd0;
reg blk2000001_token_first_s1 = 1'd0;
reg blk2000001_token_first_s2 = 1'd0;
reg blk2000001_token_first_s3 = 1'd0;
reg blk2000001_token_last_token_s0 = 1'd0;
reg blk2000001_token_last_token_s1 = 1'd0;
reg blk2000001_token_last_token_s2 = 1'd0;
reg blk2000001_token_last_token_s3 = 1'd0;
reg blk2000001_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk2000001_r0_token_q = 1'd0;
reg [3:0] blk2000001_valid_q = 4'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg [1:0] stream_reserved_p1 = 2'd0;
reg pipeline_b1_v4096_g0_q = 1'd0;
reg pipeline_b1_v4097_g0_q = 1'd0;
reg [3:0] pipeline_b1_v4098_g0_q = 4'd0;
reg [3:0] pipeline_b1_v4099_g0_q = 4'd0;
reg [20:0] pipeline_b1_v4100_g0_q = 21'd0;
reg [31:0] pipeline_b1_v4101_g0_q = 32'd0;
reg pipeline_b1_v4102_g0_q = 1'd0;
reg pipeline_b1_v4103_g0_q = 1'd0;
reg [31:0] pipeline_b1_v4176_g0_q = 32'd0;
wire blk2000001_admission_first = blk2000001_admission_first_q;
wire blk2000001_r0_preparation;
wire blk2000001_r0_admit;
wire blk2000001_r0_preparation_next;
wire blk2000001_r0_live = blk2000001_r0_token_q;
wire blk2000001_r0_c1_active = (blk2000001_r0_live & (((blk2000001_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk2000001_r0_c2_active = (blk2000001_r0_live & (((blk2000001_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk2000001_r0_c3_active = (blk2000001_r0_live & (((blk2000001_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk2000001_r0_c0_selected = (blk2000001_r0_admit & blk2000001_r0_live);
wire blk2000001_r0_c1_selected = (blk2000001_r0_c1_active & blk2000001_r0_live);
wire blk2000001_r0_c2_selected = (blk2000001_r0_c2_active & blk2000001_r0_live);
wire blk2000001_r0_c3_selected = (blk2000001_r0_c3_active & blk2000001_r0_live);
wire [3:0] blk2000001_commit = {blk2000001_r0_c3_selected, blk2000001_r0_c2_selected, blk2000001_r0_c1_selected, blk2000001_r0_c0_selected};
wire [31:0] direct_out_b2000001_c1_s0_use_e1_exclude_c1_s0 = {{28{1'b0}}, in_param_1};
wire [3:0] direct_out_b2000001_c1_s2_use_e1_exclude_c1_s2 = direct_out_b2000001_c1_s0_use_e1_exclude_c1_s0[3:0];
wire direct_out_b2000001_c1_s4_use_e1_exclude_c1_s4;
wire direct_out_b2000001_c1_s5_use_e1_exclude_c1_s5;
wire direct_out_b2000001_c1_s6_use_e1_exclude_c1_s6 = (direct_out_b2000001_c1_s5_use_e1_exclude_c1_s5 & direct_out_b2000001_c1_s4_use_e1_exclude_c1_s4);
wire [7:0] direct_out_b2000001_c1_s7_use_e1_exclude_c1_s7 = direct_out_b2000001_c1_s0_use_e1_exclude_c1_s0[7:0];
wire [3:0] direct_out_b2000001_c1_s8_use_e1_exclude_c1_s8 = direct_out_b2000001_c1_s7_use_e1_exclude_c1_s7[3:0];
wire [3:0] direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9;
wire [3:0] direct_out_b2000001_c1_s10_use_e1_exclude_c1_s10 = (direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9 & 4'd12);
wire [1:0] direct_out_b2000001_c1_s12_use_e1_exclude_c1_s12 = direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9[1:0];
wire direct_out_b2000001_c1_s14_use_e1_exclude_c1_s14 = (|{{28{1'b0}}, direct_out_b2000001_c1_s10_use_e1_exclude_c1_s10});
wire direct_out_b2000001_c1_s16_use_e1_exclude_c1_s16 = (|{{30{1'b0}}, direct_out_b2000001_c1_s12_use_e1_exclude_c1_s12});
wire direct_out_b2000001_c1_s17_use_e1_exclude_c1_s17 = ($unsigned({{28{1'b0}}, direct_out_b2000001_c1_s10_use_e1_exclude_c1_s10}) == $unsigned(32'd12));
wire direct_out_b2000001_c1_s18_use_e1_exclude_c1_s18;
wire direct_out_b2000001_c1_s19_use_e1_exclude_c1_s19 = (direct_out_b2000001_c1_s17_use_e1_exclude_c1_s17 | direct_out_b2000001_c1_s18_use_e1_exclude_c1_s18);
wire [1:0] direct_out_b2000001_c1_s20_use_e1_exclude_c1_s20 = (direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9 >> 2);
wire direct_out_b2000001_c1_s21_use_e1_exclude_c1_s21 = direct_out_b2000001_c1_s20_use_e1_exclude_c1_s20[0];
wire direct_out_b2000001_c1_s22_use_e1_exclude_c1_s22 = ($unsigned(32'd7) < $unsigned({{28{1'b0}}, direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9}));
wire direct_out_b2000001_c1_s23_use_e1_exclude_c1_s23 = ($unsigned({{30{1'b0}}, direct_out_b2000001_c1_s12_use_e1_exclude_c1_s12}) == $unsigned(32'd3));
wire direct_out_b2000001_c1_s24_use_e1_exclude_c1_s24;
wire direct_out_b2000001_c1_s25_use_e1_exclude_c1_s25 = (direct_out_b2000001_c1_s23_use_e1_exclude_c1_s23 | direct_out_b2000001_c1_s24_use_e1_exclude_c1_s24);
wire direct_out_b2000001_c1_s26_use_e1_exclude_c1_s26 = (direct_out_b2000001_c1_s22_use_e1_exclude_c1_s22 | direct_out_b2000001_c1_s19_use_e1_exclude_c1_s19);
wire direct_out_b2000001_c1_s27_use_e1_exclude_c1_s27 = (direct_out_b2000001_c1_s21_use_e1_exclude_c1_s21 | direct_out_b2000001_c1_s19_use_e1_exclude_c1_s19);
wire direct_out_b2000001_c1_s28_use_e1_exclude_c1_s28 = ($unsigned({{30{1'b0}}, direct_out_b2000001_c1_s12_use_e1_exclude_c1_s12}) != $unsigned(32'd2));
wire direct_out_b2000001_c1_s29_use_e1_exclude_c1_s29 = (!direct_out_b2000001_c1_s26_use_e1_exclude_c1_s26);
wire direct_out_b2000001_c1_s30_use_e1_exclude_c1_s30 = (!direct_out_b2000001_c1_s27_use_e1_exclude_c1_s27);
wire [20:0] direct_out_b2000001_c1_s31_use_e1_exclude_c1_s31;
wire [20:0] direct_out_b2000001_c1_s32_use_e1_exclude_c1_s32 = (direct_out_b2000001_c1_s6_use_e1_exclude_c1_s6 ? 21'd1485000 : direct_out_b2000001_c1_s31_use_e1_exclude_c1_s31);
wire direct_out_b2000001_c1_s33_use_e1_exclude_c1_s33 = (direct_out_b2000001_c1_s21_use_e1_exclude_c1_s21 & direct_out_b2000001_c1_s29_use_e1_exclude_c1_s29);
wire direct_out_b2000001_c1_s34_use_e1_exclude_c1_s34 = (direct_out_b2000001_c1_s22_use_e1_exclude_c1_s22 & direct_out_b2000001_c1_s30_use_e1_exclude_c1_s30);
wire [20:0] direct_out_b2000001_c1_s36_use_e1_exclude_c1_s36 = (direct_out_b2000001_c1_s4_use_e1_exclude_c1_s4 ? direct_out_b2000001_c1_s32_use_e1_exclude_c1_s32 : 21'd1);
wire direct_out_b2000001_c2_s1_use_e2_exclude_c2_s1 = in_param_0[0];
wire direct_out_b2000001_c2_s2_use_e2_exclude_c2_s2;
wire direct_out_b2000001_c2_s3_use_e2_exclude_c2_s3 = (!direct_out_b2000001_c2_s1_use_e2_exclude_c2_s1);
wire direct_out_b2000001_c2_s4_use_e2_exclude_c2_s4 = (direct_out_b2000001_c2_s2_use_e2_exclude_c2_s2 & direct_out_b2000001_c2_s3_use_e2_exclude_c2_s3);
wire direct_out_b2000001_c2_s5_use_e2_exclude_c2_s5;
wire direct_out_b2000001_c2_s6_use_e2_exclude_c2_s6;
wire direct_out_b2000001_c2_s7_use_e2_exclude_c2_s7 = (direct_out_b2000001_c2_s5_use_e2_exclude_c2_s5 & direct_out_b2000001_c2_s6_use_e2_exclude_c2_s6);
wire direct_out_b2000001_c2_s8_use_e2_exclude_c2_s8;
wire direct_out_b2000001_c2_s9_use_e2_exclude_c2_s9;
wire direct_out_b2000001_c2_s10_use_e2_exclude_c2_s10 = (direct_out_b2000001_c2_s9_use_e2_exclude_c2_s9 & direct_out_b2000001_c2_s5_use_e2_exclude_c2_s5);
wire [1:0] direct_out_b2000001_c2_s11_use_e2_exclude_c2_s11;
wire direct_out_b2000001_c2_s13_use_e2_exclude_c2_s13;
wire [31:0] direct_out_b2000001_c2_s14_use_e2_exclude_c2_s14;
wire [21:0] direct_out_b2000001_c2_s15_use_e2_exclude_c2_s15 = (direct_out_b2000001_c2_s14_use_e2_exclude_c2_s14[21:0] & 22'd4128768);
wire [30:0] direct_out_b2000001_c2_s16_use_e2_exclude_c2_s16 = ({{9{1'b0}}, direct_out_b2000001_c2_s15_use_e2_exclude_c2_s15} | 31'd1073741824);
wire direct_out_b2000001_c2_s17_use_e2_exclude_c2_s17 = (!(|{{30{1'b0}}, direct_out_b2000001_c2_s11_use_e2_exclude_c2_s11}));
wire direct_out_b2000001_c2_s18_use_e2_exclude_c2_s18;
wire direct_out_b2000001_c2_s19_use_e2_exclude_c2_s19 = (direct_out_b2000001_c2_s17_use_e2_exclude_c2_s17 & direct_out_b2000001_c2_s18_use_e2_exclude_c2_s18);
wire direct_out_b2000001_c2_s20_use_e2_exclude_c2_s20;
wire [31:0] direct_out_b2000001_c2_s21_use_e2_exclude_c2_s21;
wire direct_out_b2000001_c2_s22_use_e2_exclude_c2_s22 = (direct_out_b2000001_c2_s20_use_e2_exclude_c2_s20 & direct_out_b2000001_c2_s19_use_e2_exclude_c2_s19);
wire [1:0] direct_out_b2000001_c2_s23_use_e2_exclude_c2_s23;
wire [2:0] direct_out_b2000001_c2_s24_use_e2_exclude_c2_s24;
wire [3:0] direct_out_b2000001_c2_s25_use_e2_exclude_c2_s25;
wire [3:0] direct_out_b2000001_c2_s26_use_e2_exclude_c2_s26;
wire [27:0] direct_out_b2000001_c2_s27_use_e2_exclude_c2_s27 = ({{24{1'b0}}, direct_out_b2000001_c2_s26_use_e2_exclude_c2_s26} << 24);
wire [10:0] direct_out_b2000001_c2_s28_use_e2_exclude_c2_s28;
wire [8:0] direct_out_b2000001_c2_s29_use_e2_exclude_c2_s29;
wire [9:0] direct_out_b2000001_c2_s30_use_e2_exclude_c2_s30;
wire [27:0] direct_out_b2000001_c2_s31_use_e2_exclude_c2_s31 = (direct_out_b2000001_c2_s27_use_e2_exclude_c2_s27 | {{19{1'b0}}, direct_out_b2000001_c2_s29_use_e2_exclude_c2_s29});
wire [27:0] direct_out_b2000001_c2_s32_use_e2_exclude_c2_s32 = ({{17{1'b0}}, direct_out_b2000001_c2_s28_use_e2_exclude_c2_s28} | direct_out_b2000001_c2_s31_use_e2_exclude_c2_s31);
wire [9:0] direct_out_b2000001_c2_s33_use_e2_exclude_c2_s33 = (direct_out_b2000001_c2_s30_use_e2_exclude_c2_s30 | {{8{1'b0}}, direct_out_b2000001_c2_s23_use_e2_exclude_c2_s23});
wire [2:0] direct_out_b2000001_c2_s34_use_e2_exclude_c2_s34 = ({{2{1'b0}}, direct_out_b2000001_c2_s22_use_e2_exclude_c2_s22} | direct_out_b2000001_c2_s24_use_e2_exclude_c2_s24);
wire [9:0] direct_out_b2000001_c2_s35_use_e2_exclude_c2_s35 = (direct_out_b2000001_c2_s33_use_e2_exclude_c2_s33 | {{7{1'b0}}, direct_out_b2000001_c2_s34_use_e2_exclude_c2_s34});
wire [27:0] direct_out_b2000001_c2_s36_use_e2_exclude_c2_s36 = (direct_out_b2000001_c2_s32_use_e2_exclude_c2_s32 | {{18{1'b0}}, direct_out_b2000001_c2_s35_use_e2_exclude_c2_s35});
wire [27:0] direct_out_b2000001_c2_s37_use_e2_exclude_c2_s37 = (direct_out_b2000001_c2_s36_use_e2_exclude_c2_s36 | {{24{1'b0}}, direct_out_b2000001_c2_s25_use_e2_exclude_c2_s25});
wire [31:0] direct_out_b2000001_c2_s38_use_e2_exclude_c2_s38 = {{4{1'b0}}, direct_out_b2000001_c2_s37_use_e2_exclude_c2_s37};
wire [31:0] direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39;
wire [15:0] direct_out_b2000001_c2_s40_use_e2_exclude_c2_s40 = (direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39 >> 16);
wire direct_out_b2000001_c2_s41_use_e2_exclude_c2_s41 = ($unsigned({{16{1'b0}}, direct_out_b2000001_c2_s40_use_e2_exclude_c2_s40}) == $unsigned(32'd42330));
wire direct_out_b2000001_c2_s42_use_e2_exclude_c2_s42 = ($unsigned(direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39) == $unsigned(32'd1520762881));
wire direct_out_b2000001_c2_s43_use_e2_exclude_c2_s43 = (direct_out_b2000001_c2_s41_use_e2_exclude_c2_s41 & direct_out_b2000001_c2_s8_use_e2_exclude_c2_s8);
wire direct_out_b2000001_c2_s44_use_e2_exclude_c2_s44 = ($unsigned(direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39) < $unsigned(32'd1073741824));
wire direct_out_b2000001_c2_s45_use_e2_exclude_c2_s45 = (direct_out_b2000001_c2_s42_use_e2_exclude_c2_s42 & direct_out_b2000001_c2_s7_use_e2_exclude_c2_s7);
wire direct_out_b2000001_c2_s46_use_e2_exclude_c2_s46 = (direct_out_b2000001_c2_s44_use_e2_exclude_c2_s44 & direct_out_b2000001_c2_s7_use_e2_exclude_c2_s7);
wire [12:0] direct_out_b2000001_c2_s47_use_e2_exclude_c2_s47 = direct_out_b2000001_c2_s40_use_e2_exclude_c2_s40[12:0];
wire [31:0] direct_out_b2000001_c2_s48_use_e2_exclude_c2_s48 = ({{19{1'b0}}, direct_out_b2000001_c2_s47_use_e2_exclude_c2_s47} | 32'd2147483648);
wire direct_out_b2000001_c2_s49_use_e2_exclude_c2_s49;
wire direct_out_b2000001_c2_s50_use_e2_exclude_c2_s50 = (direct_out_b2000001_c2_s4_use_e2_exclude_c2_s4 & direct_out_b2000001_c2_s43_use_e2_exclude_c2_s43);
wire [31:0] direct_out_b2000001_c2_s51_use_e2_exclude_c2_s51 = (direct_out_b2000001_c2_s46_use_e2_exclude_c2_s46 ? direct_out_b2000001_c2_s48_use_e2_exclude_c2_s48 : 32'd0);
wire direct_out_b2000001_c2_s52_use_e2_exclude_c2_s52 = (direct_out_b2000001_c2_s49_use_e2_exclude_c2_s49 | direct_out_b2000001_c2_s50_use_e2_exclude_c2_s50);
wire direct_out_b2000001_c2_s53_use_e2_exclude_c2_s53 = ($unsigned(direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39) == $unsigned(32'd1520762882));
wire [31:0] direct_out_b2000001_c2_s54_use_e2_exclude_c2_s54 = (direct_out_b2000001_c2_s13_use_e2_exclude_c2_s13 ? {{1{1'b0}}, direct_out_b2000001_c2_s16_use_e2_exclude_c2_s16} : direct_out_b2000001_c2_s51_use_e2_exclude_c2_s51);
wire direct_out_b2000001_c2_s55_use_e2_exclude_c2_s55 = (direct_out_b2000001_c2_s52_use_e2_exclude_c2_s52 & direct_out_b2000001_c2_s3_use_e2_exclude_c2_s3);
wire direct_out_b2000001_c2_s56_use_e2_exclude_c2_s56 = (direct_out_b2000001_c2_s53_use_e2_exclude_c2_s53 & direct_out_b2000001_c2_s7_use_e2_exclude_c2_s7);
wire [31:0] direct_out_b2000001_c2_s57_use_e2_exclude_c2_s57 = (direct_out_b2000001_c2_s50_use_e2_exclude_c2_s50 ? 32'd536870912 : direct_out_b2000001_c2_s54_use_e2_exclude_c2_s54);
wire [15:0] direct_out_b2000001_c2_s58_use_e2_exclude_c2_s58 = direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39[15:0];
wire direct_out_b2000001_c2_s59_use_e2_exclude_c2_s59;
wire direct_out_b2000001_c2_s60_use_e2_exclude_c2_s60 = (direct_out_b2000001_c2_s50_use_e2_exclude_c2_s50 | direct_out_b2000001_c2_s1_use_e2_exclude_c2_s1);
wire [31:0] direct_out_b2000001_c2_s61_use_e2_exclude_c2_s61 = (direct_out_b2000001_c2_s45_use_e2_exclude_c2_s45 ? 32'd268435456 : direct_out_b2000001_c2_s57_use_e2_exclude_c2_s57);
wire [31:0] direct_out_b2000001_c2_s62_use_e2_exclude_c2_s62;
wire direct_out_b2000001_c2_s65_use_e2_exclude_c2_s65 = (direct_out_b2000001_c2_s2_use_e2_exclude_c2_s2 ? direct_out_b2000001_c2_s56_use_e2_exclude_c2_s56 : direct_out_b2000001_c2_s59_use_e2_exclude_c2_s59);
wire [31:0] direct_out_b2000001_c2_s66_use_e2_exclude_c2_s66 = (direct_out_b2000001_c2_s60_use_e2_exclude_c2_s60 ? 32'd0 : direct_out_b2000001_c2_s21_use_e2_exclude_c2_s21);
wire [3:0] blk2000001_valid_next_use_e0 = (((blk2000001_valid_q & (4'd15 ^ ({{3{1'b0}}, blk2000001_r0_c3_selected} << 2))) << 1) | {{3{1'b0}}, blk2000001_r0_admit});
wire pipeline_b1_v4096_g0_read_e1_w1u = pipeline_b1_v4096_g0_q;
wire pipeline_b1_v4097_g0_read_e1_w1u = pipeline_b1_v4097_g0_q;
wire [3:0] pipeline_b1_v4098_g0_read_e1_w4u = pipeline_b1_v4098_g0_q;
wire [3:0] pipeline_b1_v4099_g0_read_e1_w4u = pipeline_b1_v4099_g0_q;
wire [20:0] pipeline_b1_v4100_g0_read_e1_w21u = pipeline_b1_v4100_g0_q;
wire [31:0] pipeline_b1_v4101_g0_read_e2_w32s = pipeline_b1_v4101_g0_q;
wire [15:0] pipeline_b1_v4101_g0_read_e2_w16s = pipeline_b1_v4101_g0_q;
wire pipeline_b1_v4102_g0_read_e2_w1u = pipeline_b1_v4102_g0_q;
wire pipeline_b1_v4103_g0_read_e2_w1u = pipeline_b1_v4103_g0_q;
wire [31:0] pipeline_b1_v4176_g0_read_e2_w32u = pipeline_b1_v4176_g0_q;
wire blk2000001_r0_live_next = (blk2000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
wire stream_capture_b1_c1_p0_take_r0;
wire stream_capture_b1_c1_p0_present = (blk2000001_r0_c1_selected & stream_capture_b1_c1_p0_take_r0);
wire stream_capture_b1_c1_p0_write = (blk2000001_r0_c1_selected | stream_capture_b1_c1_p0_take_r0);
wire input_capture_p0_next_owner = (blk2000001_r0_c0_selected ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire [1:0] stream_reserved_p1_next = ((stream_reserved_p1 + {{1{1'b0}}, blk2000001_r0_admit}) - {{1{1'b0}}, blk2000001_r0_c2_selected});
wire [1:0] endpoint1_reserved = stream_reserved_p1;
wire [31:0] blk2000001_write_1_1_4176_data = (stream_capture_b1_c1_p0_take_r0 ? stream_pin_endpoint0_ingress0[31:0] : 32'd0);
// Stationary architectural register homes (one per
// register x invocation context; never per block).

// Producer-qualified local completion-value registers
reg lreg_b2000001_c1_s1_1;
reg [3:0] lreg_b2000001_c1_s9_9;
reg lreg_b2000001_c1_s17_17;
reg lreg_b2000001_c1_s23_23;
reg lreg_b2000001_c1_s25_25;
reg lreg_b2000001_c1_s33_33;
reg lreg_b2000001_c1_s34_34;
reg lreg_b2000001_c1_s35_35;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = blk2000001_r0_preparation;
assign stream_pin_endpoint1_enqueue = blk2000001_r0_c2_selected;
assign stream_pin_endpoint1_release = 2'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_reserved_next = stream_reserved_p1_next;
assign stream_pin_endpoint1_quota_next = blk2000001_r0_preparation_next;
assign stream_pin_endpoint1_field0 = direct_out_b2000001_c2_s61_use_e2_exclude_c2_s61;
assign stream_pin_endpoint1_field1 = direct_out_b2000001_c2_s62_use_e2_exclude_c2_s62;
assign stream_pin_endpoint1_field2 = direct_out_b2000001_c2_s38_use_e2_exclude_c2_s38;
assign blk2000001_r0_preparation = (blk2000001_r0_live & blk2000001_r0_pending_q);
assign blk2000001_r0_admit = ((blk2000001_r0_live & blk2000001_r0_pending_q) & stream_pin_endpoint1_available);
assign blk2000001_r0_preparation_next = (blk2000001_r0_live_next & blk2000001_r0_pending_q);
assign direct_out_b2000001_c1_s4_use_e1_exclude_c1_s4 = ($unsigned({{28{1'b0}}, pipeline_b1_v4099_g0_read_e1_w4u}) == $unsigned({{28{1'b0}}, direct_out_b2000001_c1_s2_use_e1_exclude_c1_s2}));
assign direct_out_b2000001_c1_s5_use_e1_exclude_c1_s5 = ($unsigned(32'd1484998) < $unsigned({{11{1'b0}}, pipeline_b1_v4100_g0_read_e1_w21u}));
assign direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9 = (direct_out_b2000001_c1_s6_use_e1_exclude_c1_s6 ? direct_out_b2000001_c1_s8_use_e1_exclude_c1_s8 : pipeline_b1_v4098_g0_read_e1_w4u);
assign direct_out_b2000001_c1_s18_use_e1_exclude_c1_s18 = (pipeline_b1_v4096_g0_read_e1_w1u & direct_out_b2000001_c1_s14_use_e1_exclude_c1_s14);
assign direct_out_b2000001_c1_s24_use_e1_exclude_c1_s24 = (pipeline_b1_v4097_g0_read_e1_w1u & direct_out_b2000001_c1_s16_use_e1_exclude_c1_s16);
assign direct_out_b2000001_c1_s31_use_e1_exclude_c1_s31 = (pipeline_b1_v4100_g0_read_e1_w21u + 21'd1);
wire direct_out_b2000001_c1_s35_use_e1_exclude_c1_s35 = (pipeline_b1_v4097_g0_read_e1_w1u | direct_out_b2000001_c1_s28_use_e1_exclude_c1_s28);
assign direct_out_b2000001_c2_s2_use_e2_exclude_c2_s2 = lreg_b2000001_c1_s1_1;
assign direct_out_b2000001_c2_s5_use_e2_exclude_c2_s5 = (pipeline_b1_v4103_g0_read_e2_w1u & direct_out_b2000001_c2_s4_use_e2_exclude_c2_s4);
assign direct_out_b2000001_c2_s6_use_e2_exclude_c2_s6 = (!pipeline_b1_v4102_g0_read_e2_w1u);
assign direct_out_b2000001_c2_s8_use_e2_exclude_c2_s8 = (!pipeline_b1_v4103_g0_read_e2_w1u);
assign direct_out_b2000001_c2_s9_use_e2_exclude_c2_s9 = ($unsigned(pipeline_b1_v4101_g0_read_e2_w32s) < $unsigned(32'd48));
assign direct_out_b2000001_c2_s11_use_e2_exclude_c2_s11 = ({lreg_b2000001_c1_s9_9[1], 1'b0} & 2'd2);
assign direct_out_b2000001_c2_s13_use_e2_exclude_c2_s13 = (pipeline_b1_v4102_g0_read_e2_w1u & direct_out_b2000001_c2_s10_use_e2_exclude_c2_s10);
assign direct_out_b2000001_c2_s14_use_e2_exclude_c2_s14 = ({{16{pipeline_b1_v4101_g0_read_e2_w16s[15]}}, pipeline_b1_v4101_g0_read_e2_w16s} << 16);
assign direct_out_b2000001_c2_s18_use_e2_exclude_c2_s18 = (!lreg_b2000001_c1_s25_25);
assign direct_out_b2000001_c2_s20_use_e2_exclude_c2_s20 = lreg_b2000001_c1_s9_9[0];
assign direct_out_b2000001_c2_s21_use_e2_exclude_c2_s21 = (pipeline_b1_v4101_g0_read_e2_w32s + {{31{1'b0}}, direct_out_b2000001_c2_s13_use_e2_exclude_c2_s13});
assign direct_out_b2000001_c2_s23_use_e2_exclude_c2_s23 = (lreg_b2000001_c1_s35_35 ? 2'd0 : 2'd2);
assign direct_out_b2000001_c2_s24_use_e2_exclude_c2_s24 = (lreg_b2000001_c1_s33_33 ? 3'd4 : 3'd0);
assign direct_out_b2000001_c2_s25_use_e2_exclude_c2_s25 = (lreg_b2000001_c1_s34_34 ? 4'd8 : 4'd0);
assign direct_out_b2000001_c2_s26_use_e2_exclude_c2_s26 = lreg_b2000001_c1_s9_9;
assign direct_out_b2000001_c2_s28_use_e2_exclude_c2_s28 = (lreg_b2000001_c1_s23_23 ? 11'd1024 : 11'd0);
assign direct_out_b2000001_c2_s29_use_e2_exclude_c2_s29 = (lreg_b2000001_c1_s17_17 ? 9'd256 : 9'd0);
assign direct_out_b2000001_c2_s30_use_e2_exclude_c2_s30 = (lreg_b2000001_c1_s17_17 ? 10'd512 : 10'd0);
assign direct_out_b2000001_c2_s39_use_e2_exclude_c2_s39 = (direct_out_b2000001_c2_s2_use_e2_exclude_c2_s2 ? pipeline_b1_v4176_g0_read_e2_w32u : 32'd0);
assign direct_out_b2000001_c2_s49_use_e2_exclude_c2_s49 = (pipeline_b1_v4103_g0_read_e2_w1u ^ direct_out_b2000001_c2_s45_use_e2_exclude_c2_s45);
assign direct_out_b2000001_c2_s59_use_e2_exclude_c2_s59 = (pipeline_b1_v4102_g0_read_e2_w1u & direct_out_b2000001_c2_s55_use_e2_exclude_c2_s55);
assign direct_out_b2000001_c2_s62_use_e2_exclude_c2_s62 = (direct_out_b2000001_c2_s13_use_e2_exclude_c2_s13 ? pipeline_b1_v4176_g0_read_e2_w32u : {{16{1'b0}}, direct_out_b2000001_c2_s58_use_e2_exclude_c2_s58});
assign stream_capture_b1_c1_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
always @(posedge clk) begin
    if (!rst_n) blk2000001_admission_first_q <= 1'd1;
    else blk2000001_admission_first_q <= (blk2000001_r0_admit ? 1'd0 : blk2000001_admission_first_q);
    if (!rst_n) blk2000001_token_first_s0 <= 1'd0;
    else blk2000001_token_first_s0 <= blk2000001_admission_first;
    if (!rst_n) blk2000001_token_first_s1 <= 1'd0;
    else blk2000001_token_first_s1 <= blk2000001_token_first_s0;
    if (!rst_n) blk2000001_token_first_s2 <= 1'd0;
    else blk2000001_token_first_s2 <= blk2000001_token_first_s1;
    if (!rst_n) blk2000001_token_first_s3 <= 1'd0;
    else blk2000001_token_first_s3 <= blk2000001_token_first_s2;
    if (!rst_n) blk2000001_token_last_token_s0 <= 1'd0;
    else blk2000001_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk2000001_token_last_token_s1 <= 1'd0;
    else blk2000001_token_last_token_s1 <= blk2000001_token_last_token_s0;
    if (!rst_n) blk2000001_token_last_token_s2 <= 1'd0;
    else blk2000001_token_last_token_s2 <= blk2000001_token_last_token_s1;
    if (!rst_n) blk2000001_token_last_token_s3 <= 1'd0;
    else blk2000001_token_last_token_s3 <= blk2000001_token_last_token_s2;
    if (!rst_n) blk2000001_r0_pending_q <= 1'd1;
    else blk2000001_r0_pending_q <= (1'd0 ? 1'd1 : blk2000001_r0_pending_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk2000001_r0_token_q <= 1'd0;
    else blk2000001_r0_token_q <= (blk2000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk2000001_valid_q <= 4'd0;
    else blk2000001_valid_q <= blk2000001_valid_next_use_e0;
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= blk2000001_r0_c0_selected;
    if (!rst_n) stream_reserved_p1 <= 2'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!rst_n) pipeline_b1_v4096_g0_q <= 1'd0;
    else pipeline_b1_v4096_g0_q <= (blk2000001_r0_c1_selected ? direct_out_b2000001_c1_s19_use_e1_exclude_c1_s19 : pipeline_b1_v4096_g0_q);
    if (!rst_n) pipeline_b1_v4097_g0_q <= 1'd0;
    else pipeline_b1_v4097_g0_q <= (blk2000001_r0_c1_selected ? direct_out_b2000001_c1_s25_use_e1_exclude_c1_s25 : pipeline_b1_v4097_g0_q);
    if (!rst_n) pipeline_b1_v4098_g0_q <= 4'd0;
    else pipeline_b1_v4098_g0_q <= (blk2000001_r0_c1_selected ? direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9 : pipeline_b1_v4098_g0_q);
    if (!rst_n) pipeline_b1_v4099_g0_q <= 4'd0;
    else pipeline_b1_v4099_g0_q <= (blk2000001_r0_c1_selected ? direct_out_b2000001_c1_s8_use_e1_exclude_c1_s8 : pipeline_b1_v4099_g0_q);
    if (!rst_n) pipeline_b1_v4100_g0_q <= 21'd0;
    else pipeline_b1_v4100_g0_q <= (blk2000001_r0_c1_selected ? direct_out_b2000001_c1_s36_use_e1_exclude_c1_s36 : pipeline_b1_v4100_g0_q);
    if (!rst_n) pipeline_b1_v4101_g0_q <= 32'd0;
    else pipeline_b1_v4101_g0_q <= (blk2000001_r0_c2_selected ? direct_out_b2000001_c2_s66_use_e2_exclude_c2_s66 : pipeline_b1_v4101_g0_q);
    if (!rst_n) pipeline_b1_v4102_g0_q <= 1'd0;
    else pipeline_b1_v4102_g0_q <= (blk2000001_r0_c2_selected ? direct_out_b2000001_c2_s65_use_e2_exclude_c2_s65 : pipeline_b1_v4102_g0_q);
    if (!rst_n) pipeline_b1_v4103_g0_q <= 1'd0;
    else pipeline_b1_v4103_g0_q <= (blk2000001_r0_c2_selected ? direct_out_b2000001_c2_s55_use_e2_exclude_c2_s55 : pipeline_b1_v4103_g0_q);
    pipeline_b1_v4176_g0_q <= (stream_capture_b1_c1_p0_write ? blk2000001_write_1_1_4176_data : pipeline_b1_v4176_g0_q);
end

`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk2000001_commit[1])) begin
    if (siderix_input_1 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_1, $unsigned(in_param_1), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_1, $unsigned(in_param_1), siderix_clock);
end
`endif
`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk2000001_commit[1])) begin
    if (siderix_stream_ppu_in == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_stream_ppu_in, $unsigned(stream_capture_b1_c1_p0_present), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_stream_ppu_in, $unsigned(stream_capture_b1_c1_p0_present), siderix_clock);
end
`endif
`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk2000001_commit[2])) begin
    if (siderix_input_0 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_0, $signed(in_param_0), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_0, $signed(in_param_0), siderix_clock);
end
`endif
// Architectural write networks (one-hot per context row)

// Local completion-value write enables

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk2000001_r0_live) begin
        end
    end
end

always @(posedge clk) begin
    lreg_b2000001_c1_s1_1 <= stream_capture_b1_c1_p0_present;
    lreg_b2000001_c1_s9_9 <= direct_out_b2000001_c1_s9_use_e1_exclude_c1_s9;
    lreg_b2000001_c1_s17_17 <= direct_out_b2000001_c1_s17_use_e1_exclude_c1_s17;
    lreg_b2000001_c1_s23_23 <= direct_out_b2000001_c1_s23_use_e1_exclude_c1_s23;
    lreg_b2000001_c1_s25_25 <= direct_out_b2000001_c1_s25_use_e1_exclude_c1_s25;
    lreg_b2000001_c1_s33_33 <= direct_out_b2000001_c1_s33_use_e1_exclude_c1_s33;
    lreg_b2000001_c1_s34_34 <= direct_out_b2000001_c1_s34_use_e1_exclude_c1_s34;
    lreg_b2000001_c1_s35_35 <= direct_out_b2000001_c1_s35_use_e1_exclude_c1_s35;
end

endmodule

// True-dual-port BRAM template for Vivado inference.
//
// This mirrors the production stem BRAM contract: synchronous read,
// symmetric read/write ports, and block-RAM inference through
// `(* ram_style = "block" *)`. Kernel ports write complete words; external
// BRAM windows retain byte write enables. WRITE_GRANULE_W projects that
// explicit port contract without widening the stored payload.
module sgames_video__siderix_bram_tdp #(
    parameter integer WORD_W = 32,
    parameter integer ADDR_W = 8,
    parameter integer DEPTH = 256,
    parameter integer READ_LATENCY = 1,
    parameter integer USE_XPM = 0,
    parameter WRITE_MODE_A = "no_change",
    parameter WRITE_MODE_B = "no_change",
    parameter integer WRITE_GRANULE_W = 8,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer CLEAR_ON_RESET = 0,
    parameter integer READ_ONLY = 0,
    parameter integer INIT_ENABLE = 0,
    parameter [((INIT_ENABLE != 0) ? (DEPTH*WORD_W) : 1)-1:0] INIT_WORDS = 1'b0
) (
    input  wire                     clk,
    input  wire                     reset,
    input  wire                     p0_en,
    input  wire                     p0_we,
    input  wire [ADDR_W-1:0]        p0_addr,
    input  wire [WRITE_LANES-1:0]    p0_be,
    input  wire [WORD_W-1:0]        p0_wdata,
    output wire [WORD_W-1:0]        p0_rdata,
    input  wire                     p1_en,
    input  wire                     p1_we,
    input  wire [ADDR_W-1:0]        p1_addr,
    input  wire [WRITE_LANES-1:0]    p1_be,
    input  wire [WORD_W-1:0]        p1_wdata,
    output wire [WORD_W-1:0]        p1_rdata
);
    localparam integer LOGICAL_DEPTH = (DEPTH < 1) ? 1 : DEPTH;
    localparam integer PHYS_DEPTH = (LOGICAL_DEPTH < 2) ? 2 : LOGICAL_DEPTH;
    localparam integer RD_LAT = (READ_LATENCY < 1) ? 1 : READ_LATENCY;
    localparam integer RD_EXTRA = (RD_LAT > 1) ? (RD_LAT - 1) : 0;

    generate
        if (LOGICAL_DEPTH <= 1) begin : gen_scalar_bank
            // Vivado cannot infer a legal true-dual-port BRAM from a
            // one-word array. Keep the Xilinx synchronous-read contract,
            // but materialize the degenerate bank as one scalar word
            // inside this Xilinx template instead of falling back to the
            // generic async 1RW test RAM.
            (* DONT_TOUCH = "true" *) reg [WORD_W-1:0] mem0;

            reg [WORD_W-1:0] p0_do_s0;
            reg [WORD_W-1:0] p1_do_s0;

            wire [WRITE_LANES-1:0] p0_we_vec = p0_we ? p0_be : {WRITE_LANES{1'b0}};
            wire [WRITE_LANES-1:0] p1_we_vec = p1_we ? p1_be : {WRITE_LANES{1'b0}};

            integer bit_i;

            initial begin
                if (INIT_ENABLE != 0)
                    mem0 = INIT_WORDS[0 +: WORD_W];
                else
                    mem0 = {WORD_W{1'b0}};
            end

            always @(posedge clk) begin
                if (reset) begin
                    if (!READ_ONLY && CLEAR_ON_RESET != 0) begin
                        if (INIT_ENABLE != 0)
                            mem0 <= INIT_WORDS[0 +: WORD_W];
                        else
                            mem0 <= {WORD_W{1'b0}};
                    end
                    p0_do_s0 <= {WORD_W{1'b0}};
                    p1_do_s0 <= {WORD_W{1'b0}};
                end else begin
`ifndef SYNTHESIS
                    if (p0_en && p0_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
                    if (p1_en && p1_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
                    if (p0_en && p0_we && p1_en && p1_we)
                        $fatal(1, "siderix_bram_tdp: simultaneous writes to a one-word TDP bank are undefined");
`endif

                    if (p0_en && ((WRITE_MODE_A == "read_first") || ~|p0_we_vec)) begin
                        p0_do_s0 <= mem0;
                    end
                    if (p1_en && ((WRITE_MODE_B == "read_first") || ~|p1_we_vec)) begin
                        p1_do_s0 <= mem0;
                    end

                    for (bit_i = 0; bit_i < WORD_W; bit_i = bit_i + 1) begin
                        if (!READ_ONLY && p0_en && p0_we && p0_be[bit_i / WRITE_GRANULE_W])
                            mem0[bit_i] <= p0_wdata[bit_i];
                        if (!READ_ONLY && p1_en && p1_we && p1_be[bit_i / WRITE_GRANULE_W])
                            mem0[bit_i] <= p1_wdata[bit_i];
                    end
                end
            end

            if (RD_LAT <= 1) begin : gen_scalar_rd_lat1
                assign p0_rdata = p0_do_s0;
                assign p1_rdata = p1_do_s0;
            end else begin : gen_scalar_rd_latN
                reg [WORD_W-1:0] p0_do_pipe [0:RD_EXTRA-1];
                reg [WORD_W-1:0] p1_do_pipe [0:RD_EXTRA-1];
                integer pipe_i;

                always @(posedge clk) begin
                    if (reset) begin
                        for (pipe_i = 0; pipe_i < RD_EXTRA; pipe_i = pipe_i + 1) begin
                            p0_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                            p1_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                        end
                    end else begin
                        p0_do_pipe[0] <= p0_do_s0;
                        p1_do_pipe[0] <= p1_do_s0;
                        for (pipe_i = RD_EXTRA - 1; pipe_i > 0; pipe_i = pipe_i - 1) begin
                            p0_do_pipe[pipe_i] <= p0_do_pipe[pipe_i - 1];
                            p1_do_pipe[pipe_i] <= p1_do_pipe[pipe_i - 1];
                        end
                    end
                end

                assign p0_rdata = p0_do_pipe[RD_EXTRA - 1];
                assign p1_rdata = p1_do_pipe[RD_EXTRA - 1];
            end
        end else begin : gen_tdp_bank
`ifdef SYNTHESIS
        // Native memory construction selected the circuit and collision mode.
        // One reset contract with the model below: a port in reset neither
        // reads nor writes; the reset pins clear only the output stage.
        if (USE_XPM != 0) begin : gen_xpm_tdp
            (* DONT_TOUCH = "true" *) xpm_memory_tdpram #(
                .MEMORY_SIZE(LOGICAL_DEPTH * WORD_W),
                .MEMORY_PRIMITIVE("block"),
                .CLOCKING_MODE("common_clock"),
                .MEMORY_INIT_FILE("none"),
                .MEMORY_INIT_PARAM("0"),
                .USE_MEM_INIT(1),
                .RAM_DECOMP("area"),
                .WRITE_DATA_WIDTH_A(WORD_W),
                .READ_DATA_WIDTH_A(WORD_W),
                .BYTE_WRITE_WIDTH_A(WRITE_GRANULE_W),
                .ADDR_WIDTH_A(ADDR_W),
                .READ_RESET_VALUE_A("0"),
                .READ_LATENCY_A(RD_LAT),
                .WRITE_MODE_A(WRITE_MODE_A),
                .RST_MODE_A("SYNC"),
                .WRITE_DATA_WIDTH_B(WORD_W),
                .READ_DATA_WIDTH_B(WORD_W),
                .BYTE_WRITE_WIDTH_B(WRITE_GRANULE_W),
                .ADDR_WIDTH_B(ADDR_W),
                .READ_RESET_VALUE_B("0"),
                .READ_LATENCY_B(RD_LAT),
                .WRITE_MODE_B(WRITE_MODE_B),
                .RST_MODE_B("SYNC")
            ) xpm_tdp (
                .sleep(1'b0),
                .clka(clk), .rsta(reset), .ena(p0_en && !reset), .regcea(1'b1),
                .wea((p0_we && !reset) ? p0_be : {WRITE_LANES{1'b0}}),
                .addra(p0_addr), .dina(p0_wdata),
                .injectsbiterra(1'b0), .injectdbiterra(1'b0),
                .douta(p0_rdata), .sbiterra(), .dbiterra(),
                .clkb(clk), .rstb(reset), .enb(p1_en && !reset), .regceb(1'b1),
                .web((p1_we && !reset) ? p1_be : {WRITE_LANES{1'b0}}),
                .addrb(p1_addr), .dinb(p1_wdata),
                .injectsbiterrb(1'b0), .injectdbiterrb(1'b0),
                .doutb(p1_rdata), .sbiterrb(), .dbiterrb()
            );
        end else begin : gen_inferred_tdp
`endif
    // Vivado infers block RAM for non-degenerate true-dual-port banks.
    (* ram_style = "block", rom_style = "block", DONT_TOUCH = "true" *) reg [WORD_W-1:0] mem [0:PHYS_DEPTH-1];

    reg [WORD_W-1:0] p0_do_s0;
    reg [WORD_W-1:0] p1_do_s0;

    wire [WRITE_LANES-1:0] p0_we_vec = p0_we ? p0_be : {WRITE_LANES{1'b0}};
    wire [WRITE_LANES-1:0] p1_we_vec = p1_we ? p1_be : {WRITE_LANES{1'b0}};

    // Elaborating one constant slice per word avoids a quadratic dynamic
    // part-select through a large INIT_WORDS vector in event simulators.  The
    // generated assignments remain the single INIT_WORDS-backed contents used
    // by simulation and FPGA memory initialization.
    if ((INIT_ENABLE != 0) || (CLEAR_ON_RESET != 0)) begin : gen_initial_contents
        genvar init_i;
        for (init_i = 0; init_i < PHYS_DEPTH; init_i = init_i + 1) begin : gen_init_word
            initial begin
                if ((INIT_ENABLE != 0) && (init_i < LOGICAL_DEPTH))
                    mem[init_i] = INIT_WORDS[(init_i*WORD_W) +: WORD_W];
                else
                    mem[init_i] = {WORD_W{1'b0}};
            end
        end
    end

        if (!READ_ONLY && CLEAR_ON_RESET != 0) begin : gen_resettable_write
            integer clear_i;
            integer bit_i;
            always @(posedge clk) begin
                if (reset) begin
                    for (clear_i = 0; clear_i < PHYS_DEPTH; clear_i = clear_i + 1) begin
                        if ((INIT_ENABLE != 0) && (clear_i < LOGICAL_DEPTH))
                            mem[clear_i] <= INIT_WORDS[(clear_i*WORD_W) +: WORD_W];
                        else
                            mem[clear_i] <= {WORD_W{1'b0}};
                    end
                end else begin
`ifndef SYNTHESIS
                    if (p0_en && p0_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
                    if (p1_en && p1_addr >= LOGICAL_DEPTH)
                        $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
`endif
                    for (bit_i = 0; bit_i < WORD_W; bit_i = bit_i + 1) begin
                        if (p0_en && p0_we && p0_be[bit_i / WRITE_GRANULE_W])
                            mem[p0_addr][bit_i] <= p0_wdata[bit_i];
                        if (p1_en && p1_we && p1_be[bit_i / WRITE_GRANULE_W])
                            mem[p1_addr][bit_i] <= p1_wdata[bit_i];
                    end
                end
            end
        end else if (!READ_ONLY) begin : gen_bram_write
            genvar p0_lane;
            for (p0_lane = 0; p0_lane < WRITE_LANES; p0_lane = p0_lane + 1) begin : gen_p0_lane
                localparam integer P0_LO = p0_lane * WRITE_GRANULE_W;
                localparam integer P0_W = ((P0_LO + WRITE_GRANULE_W) <= WORD_W) ? WRITE_GRANULE_W : (WORD_W - P0_LO);
                always @(posedge clk) begin
                    if (!reset) begin
`ifndef SYNTHESIS
                        if (p0_en && p0_addr >= LOGICAL_DEPTH)
                            $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
`endif
                        if (p0_en && p0_we_vec[p0_lane])
                            mem[p0_addr][P0_LO +: P0_W] <= p0_wdata[P0_LO +: P0_W];
                    end
                end
            end

            genvar p1_lane;
            for (p1_lane = 0; p1_lane < WRITE_LANES; p1_lane = p1_lane + 1) begin : gen_p1_lane
                localparam integer P1_LO = p1_lane * WRITE_GRANULE_W;
                localparam integer P1_W = ((P1_LO + WRITE_GRANULE_W) <= WORD_W) ? WRITE_GRANULE_W : (WORD_W - P1_LO);
                always @(posedge clk) begin
                    if (!reset) begin
`ifndef SYNTHESIS
                        if (p1_en && p1_addr >= LOGICAL_DEPTH)
                            $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
`endif
                        if (p1_en && p1_we_vec[p1_lane])
                            mem[p1_addr][P1_LO +: P1_W] <= p1_wdata[P1_LO +: P1_W];
                    end
                end
            end
        end

    always @(posedge clk) begin
        if (reset) begin
            p0_do_s0 <= {WORD_W{1'b0}};
        end else begin
`ifndef SYNTHESIS
            if (p0_en && p0_addr >= LOGICAL_DEPTH)
                $fatal(1, "siderix_bram_tdp: p0_addr %0d out of range for DEPTH=%0d", p0_addr, DEPTH);
`endif
            if (p0_en && ((WRITE_MODE_A == "read_first") || ~|p0_we_vec)) begin
                p0_do_s0 <= mem[p0_addr];
            end
        end
    end

    always @(posedge clk) begin
        if (reset) begin
            p1_do_s0 <= {WORD_W{1'b0}};
        end else begin
`ifndef SYNTHESIS
            if (p1_en && p1_addr >= LOGICAL_DEPTH)
                $fatal(1, "siderix_bram_tdp: p1_addr %0d out of range for DEPTH=%0d", p1_addr, DEPTH);
`endif
            if (p1_en && ((WRITE_MODE_B == "read_first") || ~|p1_we_vec)) begin
                p1_do_s0 <= mem[p1_addr];
            end
        end
    end

        if (RD_LAT <= 1) begin : gen_rd_lat1
            assign p0_rdata = p0_do_s0;
            assign p1_rdata = p1_do_s0;
        end else begin : gen_rd_latN
            reg [WORD_W-1:0] p0_do_pipe [0:RD_EXTRA-1];
            reg [WORD_W-1:0] p1_do_pipe [0:RD_EXTRA-1];
            integer pipe_i;

            always @(posedge clk) begin
                if (reset) begin
                    for (pipe_i = 0; pipe_i < RD_EXTRA; pipe_i = pipe_i + 1) begin
                        p0_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                        p1_do_pipe[pipe_i] <= {WORD_W{1'b0}};
                    end
                end else begin
                    p0_do_pipe[0] <= p0_do_s0;
                    p1_do_pipe[0] <= p1_do_s0;
                    for (pipe_i = RD_EXTRA - 1; pipe_i > 0; pipe_i = pipe_i - 1) begin
                        p0_do_pipe[pipe_i] <= p0_do_pipe[pipe_i - 1];
                        p1_do_pipe[pipe_i] <= p1_do_pipe[pipe_i - 1];
                    end
                end
            end

            assign p0_rdata = p0_do_pipe[RD_EXTRA - 1];
            assign p1_rdata = p1_do_pipe[RD_EXTRA - 1];
        end
`ifdef SYNTHESIS
        end
`endif
        end
    endgenerate
endmodule

module sgames_video__siderix_operator_f0_d1000000005_service1_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    input [31:0] in_param_0,
    input [31:0] in_param_1,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    output [31:0] stream_pin_endpoint0_field1,
    output [31:0] stream_pin_endpoint0_field2,
    input [31:0] stream_pin_endpoint0_ingress0,
    input [31:0] stream_pin_endpoint0_ingress1,
    input [31:0] stream_pin_endpoint0_ingress2,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    output [31:0] stream_pin_endpoint1_field0,
    input stream_pin_endpoint2_available,
    input stream_pin_endpoint2_handshake,
    output stream_pin_endpoint2_consume,
    input stream_pin_endpoint2_drained,
    input stream_pin_endpoint2_valid,
    output stream_pin_endpoint2_ready,
    output [1:0] stream_pin_endpoint2_reserved,
    output stream_pin_endpoint2_quota,
    output stream_pin_endpoint2_enqueue,
    output [1:0] stream_pin_endpoint2_release,
    output stream_pin_endpoint2_publication,
    input stream_pin_endpoint2_available_next,
    output [1:0] stream_pin_endpoint2_reserved_next,
    output stream_pin_endpoint2_quota_next,
    output [31:0] stream_pin_endpoint2_field0,
    output [31:0] stream_pin_endpoint2_field1,
    output [31:0] stream_pin_endpoint2_field2,
    output [31:0] stream_pin_endpoint2_field3,
    input stream_pin_endpoint3_available,
    input stream_pin_endpoint3_handshake,
    output stream_pin_endpoint3_consume,
    input stream_pin_endpoint3_drained,
    input stream_pin_endpoint3_valid,
    output stream_pin_endpoint3_ready,
    output stream_pin_endpoint3_reserved,
    output stream_pin_endpoint3_quota,
    output stream_pin_endpoint3_enqueue,
    output stream_pin_endpoint3_release,
    output stream_pin_endpoint3_publication,
    input stream_pin_endpoint3_available_next,
    output stream_pin_endpoint3_reserved_next,
    output stream_pin_endpoint3_quota_next,
    output [31:0] stream_pin_endpoint3_field0
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    string siderix_input_0;
    string siderix_input_1;
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_cmd_in;
    string siderix_stream_tick_out;
    string siderix_stream_front_out;
    string siderix_stream_meta_out;
    `endif
    // M14 kernel interface contract:
//   param `cmd_in` (in, stream [96b, 3 field(s), 12B storage], axis, data=96b) → stream `cmd_in`
//   param `tick_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `tick_out`
//   param `front_out` (out, stream [128b, 4 field(s), 16B storage], axis, data=128b) → stream `front_out`
//   param `meta_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `meta_out`
//   param `key_state_in` (in, scalar [32 bits], axilite subordinate id=`control`, offset=0x18 (stub))
//   param `ctrl_in` (in, scalar [32 bits], axilite subordinate id=`control`, offset=0x20 (stub))
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk4000003_admission_first_q = 1'd1;
reg blk4000003_token_first_s0 = 1'd0;
reg blk4000003_token_first_s1 = 1'd0;
reg blk4000003_token_first_s2 = 1'd0;
reg blk4000003_token_last_token_s0 = 1'd0;
reg blk4000003_token_last_token_s1 = 1'd0;
reg blk4000003_token_last_token_s2 = 1'd0;
reg blk4000003_r0_pending_q = 1'd1;
reg [31:0] pipeline_b3_v4149_g1_q = 32'd0;
reg [31:0] pipeline_b3_v4150_g1_q = 32'd0;
reg [31:0] pipeline_b3_v4151_g1_q = 32'd0;
reg blk4000001_r0_first_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk4000001_r0_token_q = 1'd0;
reg blk4000002_r0_token_q = 1'd0;
reg blk4000003_r0_token_q = 1'd0;
reg [2:0] blk4000003_valid_q = 3'd0;
reg stream_capture_b3_c0_p0_full_r0 = 1'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg stream_reserved_p1 = 1'd0;
reg [1:0] stream_reserved_p2 = 2'd0;
reg stream_reserved_p3 = 1'd0;
reg [15:0] pipeline_b3_v4098_g0_q = 16'd0;
reg [31:0] pipeline_b3_v4099_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4100_g0_q = 32'd0;
reg pipeline_b3_v4101_g0_q = 1'd0;
reg pipeline_b3_v4102_g0_q = 1'd0;
reg pipeline_b3_v4103_g0_q = 1'd0;
reg pipeline_b3_v4104_g0_q = 1'd0;
reg [15:0] pipeline_b3_v4105_g0_q = 16'd0;
reg pipeline_b3_v4106_g0_q = 1'd0;
reg [15:0] pipeline_b3_v4107_g0_q = 16'd0;
reg [15:0] pipeline_b3_v4108_g0_q = 16'd0;
reg [13:0] pipeline_b3_v4109_g0_q = 14'd0;
reg pipeline_b3_v4110_g0_q = 1'd0;
reg pipeline_b3_v4111_g0_q = 1'd0;
reg pipeline_b3_v4112_g0_q = 1'd0;
reg [10:0] pipeline_b3_v4113_g0_q = 11'd0;
reg [11:0] pipeline_b3_v4114_g0_q = 12'd0;
reg [23:0] pipeline_b3_v4115_g0_q = 24'd0;
reg [31:0] pipeline_b3_v4149_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4150_g0_q = 32'd0;
reg [31:0] pipeline_b3_v4151_g0_q = 32'd0;
wire direct_out_b4000003_c1_s26_use_e1_exclude_c1_s26;
wire direct_out_b4000003_c1_s27_use_e1_exclude_c1_s27;
wire direct_out_b4000003_c1_s52_use_e1_exclude_c1_s52;
wire direct_out_b4000003_c1_s55_use_e1_exclude_c1_s55 = (!direct_out_b4000003_c1_s52_use_e1_exclude_c1_s52);
wire direct_out_b4000003_c1_s67_use_e1_exclude_c1_s67;
wire blk4000001_r0_live = blk4000001_r0_token_q;
wire [1:0] blk4000001_commit = {1'd0, blk4000001_r0_live};
wire [13:0] initial_r4096_read;
wire [14:0] direct_out_b4000001_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, initial_r4096_read} + 15'd1);
wire blk4000001_c0_branch_use_e0 = ($unsigned({{17{1'b0}}, direct_out_b4000001_c0_s0_use_e0_exclude_c0_s0}) != $unsigned(32'd16384));
wire blk4000002_r0_live = blk4000002_r0_token_q;
wire blk4000003_admission_first = blk4000003_admission_first_q;
wire blk4000003_r0_preparation;
wire blk4000003_r0_admit;
wire blk4000003_r0_preparation_next;
wire blk4000003_r0_live = blk4000003_r0_token_q;
wire blk4000003_r0_c1_active = (blk4000003_r0_live & (((blk4000003_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk4000003_r0_c2_active = (blk4000003_r0_live & (((blk4000003_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk4000003_r0_c3_active = (blk4000003_r0_live & (((blk4000003_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk4000003_r0_c0_selected = (blk4000003_r0_admit & blk4000003_r0_live);
wire blk4000003_c1_token_first = blk4000003_token_first_s0;
wire blk4000003_r0_c1_selected = (blk4000003_r0_c1_active & blk4000003_r0_live);
wire blk4000003_c2_token_last = blk4000003_token_last_token_s1;
wire blk4000003_r0_c2_selected = (blk4000003_r0_c2_active & blk4000003_r0_live);
wire blk4000003_r0_c3_selected = (blk4000003_r0_c3_active & blk4000003_r0_live);
wire [3:0] blk4000003_commit = {blk4000003_r0_c3_selected, blk4000003_r0_c2_selected, blk4000003_r0_c1_selected, blk4000003_r0_c0_selected};
wire [9:0] direct_out_b4000003_c0_s2_use_e0_exclude_c0_s2;
wire [9:0] direct_out_b4000003_c0_s3_use_e0_exclude_c0_s3 = (direct_out_b4000003_c0_s2_use_e0_exclude_c0_s2 & 10'd1016);
wire direct_out_b4000003_c0_s4_use_e0_exclude_c0_s4;
wire direct_out_b4000003_c0_s5_use_e0_exclude_c0_s5;
wire [13:0] direct_out_b4000003_c0_s6_use_e0_exclude_c0_s6;
wire [13:0] direct_out_b4000003_c0_s7_use_e0_exclude_c0_s7 = (direct_out_b4000003_c0_s6_use_e0_exclude_c0_s6 & 14'd16256);
wire [11:0] direct_out_b4000003_c0_s8_use_e0_exclude_c0_s8;
wire [15:0] direct_out_b4000003_c0_s9_use_e0_exclude_c0_s9 = ({{4{(($signed(direct_out_b4000003_c0_s8_use_e0_exclude_c0_s8) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b4000003_c0_s8_use_e0_exclude_c0_s8} & 16'd65535);
wire [11:0] direct_out_b4000003_c0_s10_use_e0_exclude_c0_s10;
wire [15:0] direct_out_b4000003_c0_s11_use_e0_exclude_c0_s11 = ({{4{(($signed(direct_out_b4000003_c0_s10_use_e0_exclude_c0_s10) < 12'sd0) ? 1'b1 : 1'b0)}}, direct_out_b4000003_c0_s10_use_e0_exclude_c0_s10} & 16'd65535);
wire [13:0] direct_out_b4000003_c0_s12_use_e0_exclude_c0_s12 = (direct_out_b4000003_c0_s7_use_e0_exclude_c0_s7 - {{4{1'b0}}, direct_out_b4000003_c0_s3_use_e0_exclude_c0_s3});
wire direct_out_b4000003_c0_s13_use_e0_exclude_c0_s13 = (direct_out_b4000003_c0_s5_use_e0_exclude_c0_s5 & direct_out_b4000003_c0_s4_use_e0_exclude_c0_s4);
wire [7:0] direct_out_b4000003_c0_s14_use_e0_exclude_c0_s14;
wire [6:0] direct_out_b4000003_c0_s15_use_e0_exclude_c0_s15 = direct_out_b4000003_c0_s14_use_e0_exclude_c0_s14[6:0];
wire direct_out_b4000003_c0_s16_use_e0_exclude_c0_s16 = ($unsigned({{16{(($signed(direct_out_b4000003_c0_s9_use_e0_exclude_c0_s9) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b4000003_c0_s9_use_e0_exclude_c0_s9}) < $unsigned(32'd44));
wire direct_out_b4000003_c0_s17_use_e0_exclude_c0_s17 = ($unsigned({{16{(($signed(direct_out_b4000003_c0_s11_use_e0_exclude_c0_s11) < 16'sd0) ? 1'b1 : 1'b0)}}, direct_out_b4000003_c0_s11_use_e0_exclude_c0_s11}) < $unsigned(32'd5));
wire [13:0] direct_out_b4000003_c0_s18_use_e0_exclude_c0_s18 = (direct_out_b4000003_c0_s12_use_e0_exclude_c0_s12 + {{7{1'b0}}, direct_out_b4000003_c0_s15_use_e0_exclude_c0_s15});
wire [12:0] direct_out_b4000003_c0_s19_use_e0_exclude_c0_s19 = direct_out_b4000003_c0_s18_use_e0_exclude_c0_s18[12:0];
wire [23:0] direct_out_b4000003_c0_s21_use_e0_exclude_c0_s21 = (direct_out_b4000003_c0_s13_use_e0_exclude_c0_s13 ? 24'd8388608 : 24'd0);
wire [23:0] direct_out_b4000003_c0_s24_use_e0_exclude_c0_s24;
wire [22:0] direct_out_b4000003_c0_s27_use_e0_exclude_c0_s27;
wire [23:0] direct_out_b4000003_c0_s28_use_e0_exclude_c0_s28 = ({{1{1'b0}}, direct_out_b4000003_c0_s27_use_e0_exclude_c0_s27} | direct_out_b4000003_c0_s24_use_e0_exclude_c0_s24);
wire direct_out_b4000003_c0_s29_use_e0_exclude_c0_s29;
wire direct_out_b4000003_c0_s30_use_e0_exclude_c0_s30;
wire direct_out_b4000003_c0_s31_use_e0_exclude_c0_s31 = (direct_out_b4000003_c0_s29_use_e0_exclude_c0_s29 & direct_out_b4000003_c0_s30_use_e0_exclude_c0_s30);
wire direct_out_b4000003_c0_s34_use_e0_exclude_c0_s34;
wire [10:0] direct_out_b4000003_c0_s35_use_e0_exclude_c0_s35;
wire [10:0] direct_out_b4000003_c0_s36_use_e0_exclude_c0_s36 = (direct_out_b4000003_c0_s34_use_e0_exclude_c0_s34 ? 11'd0 : direct_out_b4000003_c0_s35_use_e0_exclude_c0_s35);
wire [11:0] direct_out_b4000003_c0_s37_use_e0_exclude_c0_s37;
wire [11:0] direct_out_b4000003_c0_s38_use_e0_exclude_c0_s38 = (direct_out_b4000003_c0_s30_use_e0_exclude_c0_s30 ? 12'd0 : direct_out_b4000003_c0_s37_use_e0_exclude_c0_s37);
wire direct_out_b4000003_c0_s42_use_e0_exclude_c0_s42 = in_param_1[0];
wire direct_out_b4000003_c0_s43_use_e0_exclude_c0_s43 = (!direct_out_b4000003_c0_s42_use_e0_exclude_c0_s42);
wire direct_out_b4000003_c0_s44_use_e0_exclude_c0_s44 = (direct_out_b4000003_c0_s31_use_e0_exclude_c0_s31 | direct_out_b4000003_c0_s42_use_e0_exclude_c0_s42);
wire direct_out_b4000003_c0_s45_use_e0_exclude_c0_s45 = (direct_out_b4000003_c0_s31_use_e0_exclude_c0_s31 & direct_out_b4000003_c0_s43_use_e0_exclude_c0_s43);
wire direct_out_b4000003_c0_s46_use_e0_exclude_c0_s46 = (!direct_out_b4000003_c0_s44_use_e0_exclude_c0_s44);
wire direct_out_b4000003_c1_s1_use_e1_exclude_c1_s1;
wire [6:0] direct_out_b4000003_c1_s4_use_e1_exclude_c1_s4;
wire [24:0] direct_out_b4000003_c1_s6_use_e1_exclude_c1_s6;
wire [25:0] direct_out_b4000003_c1_s7_use_e1_exclude_c1_s7;
wire [26:0] direct_out_b4000003_c1_s12_use_e1_exclude_c1_s12;
wire [26:0] direct_out_b4000003_c1_s13_use_e1_exclude_c1_s13 = ({{1{1'b0}}, direct_out_b4000003_c1_s7_use_e1_exclude_c1_s7} | direct_out_b4000003_c1_s12_use_e1_exclude_c1_s12);
wire [26:0] direct_out_b4000003_c1_s14_use_e1_exclude_c1_s14 = ({{2{1'b0}}, direct_out_b4000003_c1_s6_use_e1_exclude_c1_s6} | direct_out_b4000003_c1_s13_use_e1_exclude_c1_s13);
wire direct_out_b4000003_c1_s18_use_e1_exclude_c1_s18;
wire [31:0] direct_out_b4000003_c1_s22_use_e1_exclude_c1_s22;
wire direct_out_b4000003_c1_s28_use_e1_exclude_c1_s28 = (!direct_out_b4000003_c1_s27_use_e1_exclude_c1_s27);
wire direct_out_b4000003_c1_s29_use_e1_exclude_c1_s29;
wire direct_out_b4000003_c1_s30_use_e1_exclude_c1_s30 = (direct_out_b4000003_c1_s29_use_e1_exclude_c1_s29 & direct_out_b4000003_c1_s28_use_e1_exclude_c1_s28);
wire direct_out_b4000003_c1_s31_use_e1_exclude_c1_s31;
wire direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32;
wire [1:0] direct_out_b4000003_c1_s33_use_e1_exclude_c1_s33;
wire direct_out_b4000003_c1_s34_use_e1_exclude_c1_s34 = direct_out_b4000003_c1_s33_use_e1_exclude_c1_s33[0];
wire direct_out_b4000003_c1_s35_use_e1_exclude_c1_s35 = (direct_out_b4000003_c1_s34_use_e1_exclude_c1_s34 & direct_out_b4000003_c1_s31_use_e1_exclude_c1_s31);
wire direct_out_b4000003_c1_s36_use_e1_exclude_c1_s36 = (direct_out_b4000003_c1_s1_use_e1_exclude_c1_s1 & direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32);
wire direct_out_b4000003_c1_s37_use_e1_exclude_c1_s37 = (direct_out_b4000003_c1_s36_use_e1_exclude_c1_s36 | direct_out_b4000003_c1_s35_use_e1_exclude_c1_s35);
wire [15:0] direct_out_b4000003_c1_s38_use_e1_exclude_c1_s38;
wire [5:0] direct_out_b4000003_c1_s39_use_e1_exclude_c1_s39 = direct_out_b4000003_c1_s38_use_e1_exclude_c1_s38[5:0];
wire [6:0] direct_out_b4000003_c1_s40_use_e1_exclude_c1_s40;
wire [8:0] direct_out_b4000003_c1_s41_use_e1_exclude_c1_s41 = (direct_out_b4000003_c1_s37_use_e1_exclude_c1_s37 ? 9'd256 : 9'd0);
wire [8:0] direct_out_b4000003_c1_s42_use_e1_exclude_c1_s42 = ({{2{1'b0}}, direct_out_b4000003_c1_s4_use_e1_exclude_c1_s4} | direct_out_b4000003_c1_s41_use_e1_exclude_c1_s41);
wire [8:0] direct_out_b4000003_c1_s43_use_e1_exclude_c1_s43 = ({{2{1'b0}}, direct_out_b4000003_c1_s40_use_e1_exclude_c1_s40} | direct_out_b4000003_c1_s42_use_e1_exclude_c1_s42);
wire [15:0] store_b3_c1_s48_payload_use_e1;
wire [13:0] direct_out_b4000003_c1_s50_use_e1_exclude_c1_s50;
wire [3:0] direct_out_b4000003_c1_s53_use_e1_exclude_c1_s53;
wire direct_out_b4000003_c1_s54_use_e1_exclude_c1_s54 = direct_out_b4000003_c1_s53_use_e1_exclude_c1_s53[0];
wire direct_out_b4000003_c1_s57_use_e1_exclude_c1_s57;
wire direct_out_b4000003_c1_s58_use_e1_exclude_c1_s58 = (!direct_out_b4000003_c1_s26_use_e1_exclude_c1_s26);
wire direct_out_b4000003_c1_s59_use_e1_exclude_c1_s59 = (direct_out_b4000003_c1_s54_use_e1_exclude_c1_s54 & direct_out_b4000003_c1_s31_use_e1_exclude_c1_s31);
wire direct_out_b4000003_c1_s60_use_e1_exclude_c1_s60 = (!direct_out_b4000003_c1_s59_use_e1_exclude_c1_s59);
wire direct_out_b4000003_c1_s61_use_e1_exclude_c1_s61 = (direct_out_b4000003_c1_s18_use_e1_exclude_c1_s18 & direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32);
wire [2:0] direct_out_b4000003_c1_s62_use_e1_exclude_c1_s62;
wire direct_out_b4000003_c1_s63_use_e1_exclude_c1_s63 = direct_out_b4000003_c1_s62_use_e1_exclude_c1_s62[0];
wire direct_out_b4000003_c1_s64_use_e1_exclude_c1_s64 = (!direct_out_b4000003_c1_s57_use_e1_exclude_c1_s57);
wire direct_out_b4000003_c1_s65_use_e1_exclude_c1_s65;
wire direct_out_b4000003_c1_s66_use_e1_exclude_c1_s66;
wire direct_out_b4000003_c1_s69_use_e1_exclude_c1_s69;
wire direct_out_b4000003_c1_s70_use_e1_exclude_c1_s70;
wire direct_out_b4000003_c1_s71_use_e1_exclude_c1_s71;
wire direct_out_b4000003_c1_s72_use_e1_exclude_c1_s72;
wire direct_out_b4000003_c1_s73_use_e1_exclude_c1_s73 = (direct_out_b4000003_c1_s63_use_e1_exclude_c1_s63 & direct_out_b4000003_c1_s64_use_e1_exclude_c1_s64);
wire direct_out_b4000003_c1_s76_use_e1_exclude_c1_s76 = (direct_out_b4000003_c1_s65_use_e1_exclude_c1_s65 | direct_out_b4000003_c1_s66_use_e1_exclude_c1_s66);
wire direct_out_b4000003_c1_s78_use_e1_exclude_c1_s78 = (direct_out_b4000003_c1_s69_use_e1_exclude_c1_s69 & direct_out_b4000003_c1_s72_use_e1_exclude_c1_s72);
wire direct_out_b4000003_c1_s79_use_e1_exclude_c1_s79 = (direct_out_b4000003_c1_s70_use_e1_exclude_c1_s70 & direct_out_b4000003_c1_s31_use_e1_exclude_c1_s31);
wire direct_out_b4000003_c1_s82_use_e1_exclude_c1_s82 = (direct_out_b4000003_c1_s71_use_e1_exclude_c1_s71 | direct_out_b4000003_c1_s76_use_e1_exclude_c1_s76);
wire direct_out_b4000003_c1_s83_use_e1_exclude_c1_s83;
wire [15:0] direct_out_b4000003_c1_s84_use_e1_exclude_c1_s84;
wire direct_out_b4000003_c1_s85_use_e1_exclude_c1_s85;
wire [23:0] direct_out_b4000003_c1_s86_use_e1_exclude_c1_s86;
wire direct_out_b4000003_c1_s87_use_e1_exclude_c1_s87;
wire direct_out_b4000003_c1_s89_use_e1_exclude_c1_s89 = (direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32 | direct_out_b4000003_c1_s79_use_e1_exclude_c1_s79);
wire [15:0] direct_out_b4000003_c1_s90_use_e1_exclude_c1_s90;
wire [12:0] direct_out_b4000003_c1_s91_use_e1_exclude_c1_s91 = direct_out_b4000003_c1_s90_use_e1_exclude_c1_s90[12:0];
wire [13:0] direct_out_b4000003_c1_s92_use_e1_exclude_c1_s92 = ({{1{1'b0}}, direct_out_b4000003_c1_s91_use_e1_exclude_c1_s91} | direct_out_b4000003_c1_s50_use_e1_exclude_c1_s50);
wire [15:0] direct_out_b4000003_c1_s96_use_e1_exclude_c1_s96 = (direct_out_b4000003_c1_s83_use_e1_exclude_c1_s83 ? 16'd0 : direct_out_b4000003_c1_s84_use_e1_exclude_c1_s84);
wire direct_out_b4000003_c1_s97_use_e1_exclude_c1_s97 = (direct_out_b4000003_c1_s85_use_e1_exclude_c1_s85 & direct_out_b4000003_c1_s72_use_e1_exclude_c1_s72);
wire [31:0] direct_out_b4000003_c1_s102_use_e1_exclude_c1_s102 = (direct_out_b4000003_c1_s87_use_e1_exclude_c1_s87 ? 32'd0 : direct_out_b4000003_c1_s22_use_e1_exclude_c1_s22);
wire [23:0] direct_out_b4000003_c1_s103_use_e1_exclude_c1_s103 = (direct_out_b4000003_c1_s87_use_e1_exclude_c1_s87 ? 24'd0 : direct_out_b4000003_c1_s86_use_e1_exclude_c1_s86);
wire [27:0] direct_out_b4000003_c1_s104_use_e1_exclude_c1_s104;
wire [31:0] direct_out_b4000003_c1_s105_use_e1_exclude_c1_s105;
wire [31:0] direct_out_b4000003_c1_s106_use_e1_exclude_c1_s106 = (direct_out_b4000003_c1_s78_use_e1_exclude_c1_s78 ? 32'd2147483648 : 32'd0);
wire [30:0] direct_out_b4000003_c1_s107_use_e1_exclude_c1_s107 = (direct_out_b4000003_c1_s59_use_e1_exclude_c1_s59 ? 31'd1073741824 : 31'd0);
wire [23:0] direct_out_b4000003_c1_s108_use_e1_exclude_c1_s108 = direct_out_b4000003_c1_s105_use_e1_exclude_c1_s105[23:0];
wire [30:0] direct_out_b4000003_c1_s109_use_e1_exclude_c1_s109 = (direct_out_b4000003_c1_s107_use_e1_exclude_c1_s107 | {{3{1'b0}}, direct_out_b4000003_c1_s104_use_e1_exclude_c1_s104});
wire [31:0] direct_out_b4000003_c1_s110_use_e1_exclude_c1_s110 = ({{8{1'b0}}, direct_out_b4000003_c1_s108_use_e1_exclude_c1_s108} | direct_out_b4000003_c1_s106_use_e1_exclude_c1_s106);
wire [31:0] direct_out_b4000003_c1_s111_use_e1_exclude_c1_s111 = ({{1{1'b0}}, direct_out_b4000003_c1_s109_use_e1_exclude_c1_s109} | direct_out_b4000003_c1_s110_use_e1_exclude_c1_s110);
wire [31:0] direct_out_b4000003_c1_s113_use_e1_exclude_c1_s113;
wire [15:0] direct_out_b4000003_c2_s0_use_e2_exclude_c2_s0;
wire [31:0] direct_out_b4000003_c2_s1_use_e2_exclude_c2_s1;
wire [31:0] direct_out_b4000003_c2_s2_use_e2_exclude_c2_s2;
wire [31:0] direct_out_b4000003_c2_s3_use_e2_exclude_c2_s3 = (direct_out_b4000003_c2_s2_use_e2_exclude_c2_s2 | {{16{1'b0}}, direct_out_b4000003_c2_s0_use_e2_exclude_c2_s0});
wire [31:0] direct_out_b4000003_c2_s5_use_e2_exclude_c2_s5;
wire [2:0] blk4000003_valid_next_use_e0 = (((blk4000003_valid_q & (3'd7 ^ ({{2{1'b0}}, blk4000003_r0_c2_selected} << 1))) << 1) | {{2{1'b0}}, blk4000003_r0_admit});
wire [15:0] pipeline_b3_v4098_g0_read_e1_w16s = (blk4000003_c1_token_first ? 16'd0 : pipeline_b3_v4098_g0_q);
wire [31:0] pipeline_b3_v4099_g0_read_e1_w32s = (blk4000003_c1_token_first ? 32'd0 : pipeline_b3_v4099_g0_q);
wire [31:0] pipeline_b3_v4100_g0_read_e1_w32s = (blk4000003_c1_token_first ? 32'd0 : pipeline_b3_v4100_g0_q);
wire pipeline_b3_v4101_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4101_g0_q);
wire pipeline_b3_v4102_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4102_g0_q);
wire pipeline_b3_v4103_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4103_g0_q);
wire pipeline_b3_v4104_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4104_g0_q);
wire [15:0] pipeline_b3_v4105_g0_read_e1_w16s = (blk4000003_c1_token_first ? 16'd0 : pipeline_b3_v4105_g0_q);
wire [6:0] pipeline_b3_v4105_g0_read_e1_w7s = (blk4000003_c1_token_first ? 7'd0 : pipeline_b3_v4105_g0_q);
wire pipeline_b3_v4106_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4106_g0_q);
wire [15:0] pipeline_b3_v4107_g0_read_e1_w16s = (blk4000003_c1_token_first ? 16'd0 : pipeline_b3_v4107_g0_q);
wire [15:0] pipeline_b3_v4108_g0_read_e1_w16s = (blk4000003_c1_token_first ? 16'd0 : pipeline_b3_v4108_g0_q);
wire [13:0] pipeline_b3_v4109_g0_read_e1_w14u = (blk4000003_c1_token_first ? 14'd0 : pipeline_b3_v4109_g0_q);
wire pipeline_b3_v4110_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4110_g0_q);
wire pipeline_b3_v4111_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd0 : pipeline_b3_v4111_g0_q);
wire pipeline_b3_v4112_g0_read_e1_w1u = (blk4000003_c1_token_first ? 1'd1 : pipeline_b3_v4112_g0_q);
wire [10:0] pipeline_b3_v4113_g0_read_e0_w11u = (blk4000003_admission_first ? 11'd1080 : pipeline_b3_v4113_g0_q);
wire [11:0] pipeline_b3_v4114_g0_read_e0_w12u = (blk4000003_admission_first ? 12'd0 : pipeline_b3_v4114_g0_q);
wire [23:0] pipeline_b3_v4115_g0_read_e1_w24u = (blk4000003_c1_token_first ? 24'd0 : pipeline_b3_v4115_g0_q);
wire [31:0] pipeline_b3_v4149_g0_read_e1_w32u = pipeline_b3_v4149_g0_q;
wire [15:0] pipeline_b3_v4149_g0_read_e1_w16u = pipeline_b3_v4149_g0_q;
wire [31:0] pipeline_b3_v4149_g0_last = pipeline_b3_v4149_g1_q;
wire [23:0] pipeline_b3_v4150_g0_read_e1_w24u = pipeline_b3_v4150_g0_q;
wire [27:0] pipeline_b3_v4150_g0_read_e1_w28u = pipeline_b3_v4150_g0_q;
wire [31:0] pipeline_b3_v4150_g0_last = pipeline_b3_v4150_g1_q;
wire [31:0] pipeline_b3_v4151_g0_read_e1_w32s = pipeline_b3_v4151_g0_q;
wire [31:0] pipeline_b3_v4151_g0_read_e1_w32u = pipeline_b3_v4151_g0_q;
wire [15:0] pipeline_b3_v4151_g0_read_e1_w16u = pipeline_b3_v4151_g0_q;
wire [31:0] pipeline_b3_v4151_g0_last = pipeline_b3_v4151_g1_q;
wire blk4000001_r0_take_0 = (blk4000001_r0_live & blk4000001_c0_branch_use_e0);
wire blk4000001_r0_take_1 = (blk4000001_r0_live & (!blk4000001_c0_branch_use_e0));
wire blk4000001_r0_first = blk4000001_r0_first_q;
wire blk4000003_r0_live_next = (blk4000002_r0_live | blk4000003_r0_token_q);
wire stream_capture_b3_c0_p0_take_r0;
wire stream_capture_b3_c0_p0_admission_ready_r0 = (stream_capture_b3_c0_p0_full_r0 | stream_capture_b3_c0_p0_take_r0);
wire input_capture_p0_next_owner = ((((((blk4000003_r0_preparation_next & stream_pin_endpoint2_available_next) & stream_pin_endpoint3_available_next) | blk4000001_r0_live) | (blk4000002_r0_live | blk4000001_r0_take_1)) & (!((stream_capture_b3_c0_p0_full_r0 | stream_capture_b3_c0_p0_take_r0) & (!blk4000003_r0_admit)))) ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire stream_offer_b3_c1_p1 = (blk4000003_r0_c1_selected & direct_out_b4000003_c1_s67_use_e1_exclude_c1_s67);
wire stream_reserved_p1_next = ((stream_reserved_p1 + blk4000003_r0_admit) - blk4000003_r0_c1_selected);
wire endpoint1_reserved = stream_reserved_p1;
wire [31:0] stream_payload_b3_c2_p2_r0_f2;
wire [1:0] stream_reserved_p2_next = ((stream_reserved_p2 + {{1{1'b0}}, blk4000003_r0_admit}) - {{1{1'b0}}, blk4000003_r0_c2_selected});
wire [1:0] endpoint2_reserved = stream_reserved_p2;
wire stream_reserved_p3_next = ((stream_reserved_p3 + blk4000003_r0_admit) - blk4000003_r0_c1_selected);
wire endpoint3_reserved = stream_reserved_p3;
wire [31:0] blk4000003_write_1_0_4151_data = stream_pin_endpoint0_ingress0[31:0];
wire [31:0] blk4000003_write_1_0_4149_data = stream_pin_endpoint0_ingress1[31:0];
wire [31:0] blk4000003_write_1_0_4150_data = stream_pin_endpoint0_ingress2[31:0];
wire arch_r4149_c0_we = (blk4000003_c2_token_last & blk4000003_r0_c2_selected);
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [13:0] arch_r4096;
initial arch_r4096 = 0;
reg [31:0] arch_r4149;
initial arch_r4149 = 0;
reg [31:0] arch_r4150;
initial arch_r4150 = 0;
reg [31:0] arch_r4151;
initial arch_r4151 = 0;

// bank_0 (16400 words × 16 bits)
wire bank_0_p0_en;
wire bank_0_p0_we;
wire [14:0] bank_0_p0_addr;
wire signed [15:0] bank_0_p0_wdata = 16'd0;
wire signed [15:0] bank_0_p0_rdata;
wire bank_0_p1_en;
wire bank_0_p1_we;
wire [14:0] bank_0_p1_addr;
wire signed [15:0] bank_0_p1_wdata = store_b3_c1_s48_payload_use_e1;
wire signed [15:0] bank_0_p1_rdata;
sgames_video__siderix_bram_tdp #(.WORD_W(16), .ADDR_W(15), .DEPTH(16400), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(16), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_0 (
    .clk(clk),
    .reset(!rst_n),
    .p0_en(bank_0_p0_en),
    .p0_we(bank_0_p0_we),
    .p0_addr(bank_0_p0_addr[14:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_0_p0_wdata[15:0]),
    .p0_rdata(bank_0_p0_rdata),
    .p1_en(bank_0_p1_en),
    .p1_we(bank_0_p1_we),
    .p1_addr(bank_0_p1_addr[14:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_0_p1_wdata[15:0]),
    .p1_rdata(bank_0_p1_rdata)
);

// Registered-read memory load pipeline

// Producer-qualified local completion-value registers
reg lreg_b4000003_c0_s16_16;
reg lreg_b4000003_c0_s17_17;
reg [12:0] lreg_b4000003_c0_s20_20;
reg [23:0] lreg_b4000003_c0_s28_28;
reg lreg_b4000003_c0_s32_32;
reg lreg_b4000003_c0_s33_33;
reg [31:0] lreg_b4000003_c0_s41_41;
reg lreg_b4000003_c0_s42_42;
reg lreg_b4000003_c0_s43_43;
reg lreg_b4000003_c0_s45_45;
reg lreg_b4000003_c0_s46_46;
reg [26:0] lreg_b4000003_c1_s15_15;
reg [15:0] lreg_b4000003_c1_s16_16;
reg [8:0] lreg_b4000003_c1_s43_43;
reg [31:0] lreg_b4000003_c1_s45_45;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint0_field1 = stream_pin_endpoint0_ingress1;
assign stream_pin_endpoint0_field2 = stream_pin_endpoint0_ingress2;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = 1'd0;
assign stream_pin_endpoint1_enqueue = stream_offer_b3_c1_p1;
assign stream_pin_endpoint1_release = 1'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_field0 = direct_out_b4000003_c1_s113_use_e1_exclude_c1_s113;
assign stream_pin_endpoint2_consume = 1'd0;
assign stream_pin_endpoint2_ready = 1'd0;
assign stream_pin_endpoint2_reserved = endpoint2_reserved;
assign stream_pin_endpoint2_quota = blk4000003_r0_preparation;
assign stream_pin_endpoint2_enqueue = blk4000003_r0_c2_selected;
assign stream_pin_endpoint2_release = 2'd0;
assign stream_pin_endpoint2_publication = 1'd1;
assign stream_pin_endpoint2_reserved_next = stream_reserved_p2_next;
assign stream_pin_endpoint2_quota_next = blk4000003_r0_preparation_next;
assign stream_pin_endpoint2_field0 = direct_out_b4000003_c2_s1_use_e2_exclude_c2_s1;
assign stream_pin_endpoint2_field1 = direct_out_b4000003_c2_s3_use_e2_exclude_c2_s3;
assign stream_pin_endpoint2_field2 = stream_payload_b3_c2_p2_r0_f2;
assign stream_pin_endpoint2_field3 = direct_out_b4000003_c2_s5_use_e2_exclude_c2_s5;
assign stream_pin_endpoint3_consume = 1'd0;
assign stream_pin_endpoint3_ready = 1'd0;
assign stream_pin_endpoint3_reserved = endpoint3_reserved;
assign stream_pin_endpoint3_quota = blk4000003_r0_preparation;
assign stream_pin_endpoint3_enqueue = blk4000003_r0_c1_selected;
assign stream_pin_endpoint3_release = 1'd0;
assign stream_pin_endpoint3_publication = 1'd1;
assign stream_pin_endpoint3_reserved_next = stream_reserved_p3_next;
assign stream_pin_endpoint3_quota_next = blk4000003_r0_preparation_next;
assign stream_pin_endpoint3_field0 = direct_out_b4000003_c1_s111_use_e1_exclude_c1_s111;
assign direct_out_b4000003_c1_s26_use_e1_exclude_c1_s26 = (pipeline_b3_v4106_g0_read_e1_w1u | lreg_b4000003_c0_s42_42);
assign direct_out_b4000003_c1_s27_use_e1_exclude_c1_s27 = (pipeline_b3_v4104_g0_read_e1_w1u | direct_out_b4000003_c1_s26_use_e1_exclude_c1_s26);
wire direct_out_b4000003_c1_s51_use_e1_exclude_c1_s51 = (pipeline_b3_v4102_g0_read_e1_w1u | direct_out_b4000003_c1_s27_use_e1_exclude_c1_s27);
assign direct_out_b4000003_c1_s52_use_e1_exclude_c1_s52 = (pipeline_b3_v4101_g0_read_e1_w1u | direct_out_b4000003_c1_s51_use_e1_exclude_c1_s51);
wire direct_out_b4000003_c1_s56_use_e1_exclude_c1_s56 = (lreg_b4000003_c0_s32_32 & direct_out_b4000003_c1_s55_use_e1_exclude_c1_s55);
assign direct_out_b4000003_c1_s67_use_e1_exclude_c1_s67 = (lreg_b4000003_c0_s33_33 & direct_out_b4000003_c1_s56_use_e1_exclude_c1_s56);
assign initial_r4096_read = (blk4000001_r0_first ? 14'd0 : arch_r4096);
assign blk4000003_r0_preparation = (blk4000003_r0_live & blk4000003_r0_pending_q);
assign blk4000003_r0_admit = ((((blk4000003_r0_live & blk4000003_r0_pending_q) & stream_pin_endpoint2_available) & stream_pin_endpoint3_available) & stream_capture_b3_c0_p0_admission_ready_r0);
assign blk4000003_r0_preparation_next = (blk4000003_r0_live_next & (blk4000002_r0_live ? 1'd1 : blk4000003_r0_pending_q));
assign direct_out_b4000003_c0_s2_use_e0_exclude_c0_s2 = (pipeline_b3_v4113_g0_read_e0_w11u >> 1);
assign direct_out_b4000003_c0_s4_use_e0_exclude_c0_s4 = ($unsigned({{20{1'b0}}, pipeline_b3_v4114_g0_read_e0_w12u}) < $unsigned(32'd1920));
assign direct_out_b4000003_c0_s5_use_e0_exclude_c0_s5 = ($unsigned({{21{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u}) < $unsigned(32'd1080));
assign direct_out_b4000003_c0_s6_use_e0_exclude_c0_s6 = ({{3{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u} << 3);
assign direct_out_b4000003_c0_s8_use_e0_exclude_c0_s8 = (pipeline_b3_v4114_g0_read_e0_w12u + 12'd2088);
assign direct_out_b4000003_c0_s10_use_e0_exclude_c0_s10 = ({{1{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u} + 12'd3012);
assign direct_out_b4000003_c0_s14_use_e0_exclude_c0_s14 = (pipeline_b3_v4114_g0_read_e0_w12u >> 4);
assign direct_out_b4000003_c0_s24_use_e0_exclude_c0_s24 = ({{12{1'b0}}, pipeline_b3_v4114_g0_read_e0_w12u} | direct_out_b4000003_c0_s21_use_e0_exclude_c0_s21);
assign direct_out_b4000003_c0_s27_use_e0_exclude_c0_s27 = ({{12{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u} << 12);
assign direct_out_b4000003_c0_s29_use_e0_exclude_c0_s29 = ($unsigned({{21{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u}) == $unsigned(32'd1123));
assign direct_out_b4000003_c0_s30_use_e0_exclude_c0_s30 = ($unsigned({{20{1'b0}}, pipeline_b3_v4114_g0_read_e0_w12u}) == $unsigned(32'd2199));
wire direct_out_b4000003_c0_s32_use_e0_exclude_c0_s32 = (!(|{{20{1'b0}}, pipeline_b3_v4114_g0_read_e0_w12u}));
wire direct_out_b4000003_c0_s33_use_e0_exclude_c0_s33 = ($unsigned({{21{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u}) == $unsigned(32'd1080));
assign direct_out_b4000003_c0_s34_use_e0_exclude_c0_s34 = ($unsigned({{21{1'b0}}, pipeline_b3_v4113_g0_read_e0_w11u}) == $unsigned(32'd1124));
assign direct_out_b4000003_c0_s35_use_e0_exclude_c0_s35 = (pipeline_b3_v4113_g0_read_e0_w11u + 11'd1);
assign direct_out_b4000003_c0_s37_use_e0_exclude_c0_s37 = (pipeline_b3_v4114_g0_read_e0_w12u + 12'd1);
wire [10:0] direct_out_b4000003_c0_s39_use_e0_exclude_c0_s39 = (direct_out_b4000003_c0_s30_use_e0_exclude_c0_s30 ? direct_out_b4000003_c0_s36_use_e0_exclude_c0_s36 : pipeline_b3_v4113_g0_read_e0_w11u);
assign direct_out_b4000003_c1_s1_use_e1_exclude_c1_s1 = ($unsigned({{16{(($signed(pipeline_b3_v4105_g0_read_e1_w16s) < 16'sd0) ? 1'b1 : 1'b0)}}, pipeline_b3_v4105_g0_read_e1_w16s}) < $unsigned(32'd48));
assign direct_out_b4000003_c1_s4_use_e1_exclude_c1_s4 = ({{6{1'b0}}, pipeline_b3_v4111_g0_read_e1_w1u} << 6);
assign direct_out_b4000003_c1_s6_use_e1_exclude_c1_s6 = (lreg_b4000003_c0_s16_16 ? 25'd16777216 : 25'd0);
assign direct_out_b4000003_c1_s7_use_e1_exclude_c1_s7 = (lreg_b4000003_c0_s17_17 ? 26'd33554432 : 26'd0);
wire [13:0] direct_out_b4000003_c1_s9_use_e1_exclude_c1_s9 = ({{13{1'b0}}, pipeline_b3_v4112_g0_read_e1_w1u} << 13);
wire [13:0] direct_out_b4000003_c1_s10_use_e1_exclude_c1_s10 = (direct_out_b4000003_c1_s9_use_e1_exclude_c1_s9 | {{1{1'b0}}, lreg_b4000003_c0_s20_20});
assign direct_out_b4000003_c1_s12_use_e1_exclude_c1_s12 = ({{26{1'b0}}, pipeline_b3_v4112_g0_read_e1_w1u} << 26);
wire [26:0] direct_out_b4000003_c1_s15_use_e1_exclude_c1_s15 = ({{3{1'b0}}, lreg_b4000003_c0_s28_28} | direct_out_b4000003_c1_s14_use_e1_exclude_c1_s14);
wire direct_out_b4000003_c1_s17_use_e1_exclude_c1_s17 = (pipeline_b3_v4103_g0_read_e1_w1u | pipeline_b3_v4104_g0_read_e1_w1u);
assign direct_out_b4000003_c1_s18_use_e1_exclude_c1_s18 = ($unsigned({{16{(($signed(pipeline_b3_v4105_g0_read_e1_w16s) < 16'sd0) ? 1'b1 : 1'b0)}}, pipeline_b3_v4105_g0_read_e1_w16s}) == $unsigned(32'd8159));
wire direct_out_b4000003_c1_s19_use_e1_exclude_c1_s19 = (pipeline_b3_v4101_g0_read_e1_w1u | direct_out_b4000003_c1_s17_use_e1_exclude_c1_s17);
wire [31:0] direct_out_b4000003_c1_s20_use_e1_exclude_c1_s20 = (pipeline_b3_v4100_g0_read_e1_w32s + 32'd1);
assign direct_out_b4000003_c1_s22_use_e1_exclude_c1_s22 = (pipeline_b3_v4101_g0_read_e1_w1u ? direct_out_b4000003_c1_s20_use_e1_exclude_c1_s20 : pipeline_b3_v4100_g0_read_e1_w32s);
wire direct_out_b4000003_c1_s23_use_e1_exclude_c1_s23 = (!pipeline_b3_v4111_g0_read_e1_w1u);
wire direct_out_b4000003_c1_s25_use_e1_exclude_c1_s25 = (pipeline_b3_v4102_g0_read_e1_w1u & pipeline_b3_v4106_g0_read_e1_w1u);
assign direct_out_b4000003_c1_s29_use_e1_exclude_c1_s29 = (|pipeline_b3_v4151_g0_read_e1_w32s);
assign direct_out_b4000003_c1_s31_use_e1_exclude_c1_s31 = (pipeline_b3_v4103_g0_read_e1_w1u & direct_out_b4000003_c1_s30_use_e1_exclude_c1_s30);
assign direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32 = (pipeline_b3_v4106_g0_read_e1_w1u & lreg_b4000003_c0_s43_43);
assign direct_out_b4000003_c1_s33_use_e1_exclude_c1_s33 = (pipeline_b3_v4151_g0_read_e1_w32u >> 30);
assign direct_out_b4000003_c1_s38_use_e1_exclude_c1_s38 = (pipeline_b3_v4151_g0_read_e1_w32u >> 16);
assign direct_out_b4000003_c1_s40_use_e1_exclude_c1_s40 = (direct_out_b4000003_c1_s36_use_e1_exclude_c1_s36 ? pipeline_b3_v4105_g0_read_e1_w7s : {{1{1'b0}}, direct_out_b4000003_c1_s39_use_e1_exclude_c1_s39});
wire [31:0] direct_out_b4000003_c1_s44_use_e1_exclude_c1_s44 = (direct_out_b4000003_c1_s36_use_e1_exclude_c1_s36 ? 32'd2013818880 : pipeline_b3_v4149_g0_read_e1_w32u);
wire [13:0] direct_out_b4000003_c1_s46_use_e1_exclude_c1_s46 = (pipeline_b3_v4110_g0_read_e1_w1u ? pipeline_b3_v4109_g0_read_e1_w14u : 14'd8191);
assign store_b3_c1_s48_payload_use_e1 = {{{16{1'b0}}, pipeline_b3_v4108_g0_read_e1_w16s}};
assign direct_out_b4000003_c1_s50_use_e1_exclude_c1_s50 = ({{13{1'b0}}, pipeline_b3_v4111_g0_read_e1_w1u} << 13);
assign direct_out_b4000003_c1_s53_use_e1_exclude_c1_s53 = (pipeline_b3_v4151_g0_read_e1_w32u >> 28);
assign direct_out_b4000003_c1_s57_use_e1_exclude_c1_s57 = (pipeline_b3_v4103_g0_read_e1_w1u | direct_out_b4000003_c1_s27_use_e1_exclude_c1_s27);
assign direct_out_b4000003_c1_s62_use_e1_exclude_c1_s62 = (pipeline_b3_v4151_g0_read_e1_w32u >> 29);
assign direct_out_b4000003_c1_s65_use_e1_exclude_c1_s65 = (pipeline_b3_v4102_g0_read_e1_w1u & direct_out_b4000003_c1_s58_use_e1_exclude_c1_s58);
assign direct_out_b4000003_c1_s66_use_e1_exclude_c1_s66 = (direct_out_b4000003_c1_s19_use_e1_exclude_c1_s19 & lreg_b4000003_c0_s45_45);
assign direct_out_b4000003_c1_s69_use_e1_exclude_c1_s69 = (pipeline_b3_v4101_g0_read_e1_w1u | direct_out_b4000003_c1_s67_use_e1_exclude_c1_s67);
assign direct_out_b4000003_c1_s70_use_e1_exclude_c1_s70 = ($signed(pipeline_b3_v4151_g0_read_e1_w32s) < $signed(32'd0));
assign direct_out_b4000003_c1_s71_use_e1_exclude_c1_s71 = (pipeline_b3_v4106_g0_read_e1_w1u ^ direct_out_b4000003_c1_s61_use_e1_exclude_c1_s61);
assign direct_out_b4000003_c1_s72_use_e1_exclude_c1_s72 = (lreg_b4000003_c0_s46_46 & direct_out_b4000003_c1_s60_use_e1_exclude_c1_s60);
wire direct_out_b4000003_c1_s75_use_e1_exclude_c1_s75 = (pipeline_b3_v4104_g0_read_e1_w1u | direct_out_b4000003_c1_s59_use_e1_exclude_c1_s59);
wire [31:0] direct_out_b4000003_c1_s77_use_e1_exclude_c1_s77 = (direct_out_b4000003_c1_s59_use_e1_exclude_c1_s59 ? direct_out_b4000003_c1_s20_use_e1_exclude_c1_s20 : pipeline_b3_v4099_g0_read_e1_w32s);
wire [15:0] direct_out_b4000003_c1_s81_use_e1_exclude_c1_s81 = (direct_out_b4000003_c1_s73_use_e1_exclude_c1_s73 ? pipeline_b3_v4149_g0_read_e1_w16u : pipeline_b3_v4098_g0_read_e1_w16s);
assign direct_out_b4000003_c1_s83_use_e1_exclude_c1_s83 = (direct_out_b4000003_c1_s76_use_e1_exclude_c1_s76 | lreg_b4000003_c0_s42_42);
assign direct_out_b4000003_c1_s84_use_e1_exclude_c1_s84 = (pipeline_b3_v4105_g0_read_e1_w16s + {{15{1'b0}}, direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32});
assign direct_out_b4000003_c1_s85_use_e1_exclude_c1_s85 = (pipeline_b3_v4103_g0_read_e1_w1u | direct_out_b4000003_c1_s73_use_e1_exclude_c1_s73);
assign direct_out_b4000003_c1_s86_use_e1_exclude_c1_s86 = (pipeline_b3_v4150_g0_read_e1_w24u | pipeline_b3_v4115_g0_read_e1_w24u);
assign direct_out_b4000003_c1_s87_use_e1_exclude_c1_s87 = (direct_out_b4000003_c1_s67_use_e1_exclude_c1_s67 | lreg_b4000003_c0_s42_42);
wire direct_out_b4000003_c1_s88_use_e1_exclude_c1_s88 = (lreg_b4000003_c0_s45_45 & direct_out_b4000003_c1_s75_use_e1_exclude_c1_s75);
assign direct_out_b4000003_c1_s90_use_e1_exclude_c1_s90 = (direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32 ? pipeline_b3_v4105_g0_read_e1_w16s : pipeline_b3_v4151_g0_read_e1_w16u);
wire [15:0] direct_out_b4000003_c1_s93_use_e1_exclude_c1_s93 = (direct_out_b4000003_c1_s32_use_e1_exclude_c1_s32 ? 16'd0 : pipeline_b3_v4149_g0_read_e1_w16u);
wire direct_out_b4000003_c1_s94_use_e1_exclude_c1_s94 = (direct_out_b4000003_c1_s25_use_e1_exclude_c1_s25 | lreg_b4000003_c0_s42_42);
wire direct_out_b4000003_c1_s95_use_e1_exclude_c1_s95 = (direct_out_b4000003_c1_s82_use_e1_exclude_c1_s82 & lreg_b4000003_c0_s43_43);
wire direct_out_b4000003_c1_s98_use_e1_exclude_c1_s98 = (direct_out_b4000003_c1_s88_use_e1_exclude_c1_s88 ? pipeline_b3_v4111_g0_read_e1_w1u : pipeline_b3_v4112_g0_read_e1_w1u);
wire direct_out_b4000003_c1_s99_use_e1_exclude_c1_s99 = (direct_out_b4000003_c1_s88_use_e1_exclude_c1_s88 ? direct_out_b4000003_c1_s23_use_e1_exclude_c1_s23 : pipeline_b3_v4111_g0_read_e1_w1u);
wire [15:0] direct_out_b4000003_c1_s100_use_e1_exclude_c1_s100 = (direct_out_b4000003_c1_s88_use_e1_exclude_c1_s88 ? direct_out_b4000003_c1_s81_use_e1_exclude_c1_s81 : pipeline_b3_v4107_g0_read_e1_w16s);
wire direct_out_b4000003_c1_s101_use_e1_exclude_c1_s101 = (direct_out_b4000003_c1_s75_use_e1_exclude_c1_s75 & lreg_b4000003_c0_s46_46);
assign direct_out_b4000003_c1_s104_use_e1_exclude_c1_s104 = (pipeline_b3_v4150_g0_read_e1_w28u & 28'd251658240);
assign direct_out_b4000003_c1_s105_use_e1_exclude_c1_s105 = (lreg_b4000003_c0_s42_42 ? 32'd0 : direct_out_b4000003_c1_s77_use_e1_exclude_c1_s77);
assign direct_out_b4000003_c1_s113_use_e1_exclude_c1_s113 = ({{8{1'b0}}, direct_out_b4000003_c1_s86_use_e1_exclude_c1_s86} | lreg_b4000003_c0_s41_41);
assign direct_out_b4000003_c2_s0_use_e2_exclude_c2_s0 = (bank_0_p0_rdata & 16'd65535);
assign direct_out_b4000003_c2_s1_use_e2_exclude_c2_s1 = {{5{1'b0}}, lreg_b4000003_c1_s15_15};
assign direct_out_b4000003_c2_s2_use_e2_exclude_c2_s2 = ({{16{1'b0}}, lreg_b4000003_c1_s16_16} << 16);
assign direct_out_b4000003_c2_s5_use_e2_exclude_c2_s5 = {{23{1'b0}}, lreg_b4000003_c1_s43_43};
assign stream_capture_b3_c0_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
assign stream_payload_b3_c2_p2_r0_f2 = lreg_b4000003_c1_s45_45;
always @(posedge clk) begin
    if (!rst_n) blk4000003_admission_first_q <= 1'd1;
    else blk4000003_admission_first_q <= (blk4000003_r0_admit ? 1'd0 : blk4000003_admission_first_q);
    if (!rst_n) blk4000003_token_first_s0 <= 1'd0;
    else blk4000003_token_first_s0 <= blk4000003_admission_first;
    if (!rst_n) blk4000003_token_first_s1 <= 1'd0;
    else blk4000003_token_first_s1 <= blk4000003_token_first_s0;
    if (!rst_n) blk4000003_token_first_s2 <= 1'd0;
    else blk4000003_token_first_s2 <= blk4000003_token_first_s1;
    if (!rst_n) blk4000003_token_last_token_s0 <= 1'd0;
    else blk4000003_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk4000003_token_last_token_s1 <= 1'd0;
    else blk4000003_token_last_token_s1 <= blk4000003_token_last_token_s0;
    if (!rst_n) blk4000003_token_last_token_s2 <= 1'd0;
    else blk4000003_token_last_token_s2 <= blk4000003_token_last_token_s1;
    if (!rst_n) blk4000003_r0_pending_q <= 1'd1;
    else blk4000003_r0_pending_q <= (blk4000002_r0_live ? 1'd1 : blk4000003_r0_pending_q);
    pipeline_b3_v4149_g1_q <= (blk4000003_r0_c1_selected ? pipeline_b3_v4149_g0_q : pipeline_b3_v4149_g1_q);
    pipeline_b3_v4150_g1_q <= (blk4000003_r0_c1_selected ? pipeline_b3_v4150_g0_q : pipeline_b3_v4150_g1_q);
    pipeline_b3_v4151_g1_q <= (blk4000003_r0_c1_selected ? pipeline_b3_v4151_g0_q : pipeline_b3_v4151_g1_q);
    if (!rst_n) blk4000001_r0_first_q <= 1'd1;
    else blk4000001_r0_first_q <= (blk4000001_r0_first_q & (!blk4000001_r0_take_0));
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk4000001_r0_token_q <= 1'd0;
    else blk4000001_r0_token_q <= ((blk4000001_r0_take_0 | (blk4000001_r0_token_q & (!(blk4000001_r0_take_0 | blk4000001_r0_take_1)))) | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk4000002_r0_token_q <= 1'd0;
    else blk4000002_r0_token_q <= (blk4000001_r0_take_1 | (blk4000002_r0_token_q & (!blk4000002_r0_live)));
    if (!rst_n) blk4000003_r0_token_q <= 1'd0;
    else blk4000003_r0_token_q <= (blk4000002_r0_live | blk4000003_r0_token_q);
    if (!rst_n) blk4000003_valid_q <= 3'd0;
    else blk4000003_valid_q <= blk4000003_valid_next_use_e0;
    if (!rst_n) stream_capture_b3_c0_p0_full_r0 <= 1'd0;
    else stream_capture_b3_c0_p0_full_r0 <= ((stream_capture_b3_c0_p0_full_r0 | stream_capture_b3_c0_p0_take_r0) & (!blk4000003_r0_admit));
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= (((((blk4000003_r0_preparation_next & stream_pin_endpoint2_available_next) & stream_pin_endpoint3_available_next) | blk4000001_r0_live) | (blk4000002_r0_live | blk4000001_r0_take_1)) & (!((stream_capture_b3_c0_p0_full_r0 | stream_capture_b3_c0_p0_take_r0) & (!blk4000003_r0_admit))));
    if (!rst_n) stream_reserved_p1 <= 1'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!rst_n) stream_reserved_p2 <= 2'd0;
    else stream_reserved_p2 <= stream_reserved_p2_next;
    if (!rst_n) stream_reserved_p3 <= 1'd0;
    else stream_reserved_p3 <= stream_reserved_p3_next;
    pipeline_b3_v4098_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s81_use_e1_exclude_c1_s81 : pipeline_b3_v4098_g0_q);
    pipeline_b3_v4099_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s105_use_e1_exclude_c1_s105 : pipeline_b3_v4099_g0_q);
    pipeline_b3_v4100_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s102_use_e1_exclude_c1_s102 : pipeline_b3_v4100_g0_q);
    pipeline_b3_v4101_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s78_use_e1_exclude_c1_s78 : pipeline_b3_v4101_g0_q);
    pipeline_b3_v4102_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s94_use_e1_exclude_c1_s94 : pipeline_b3_v4102_g0_q);
    pipeline_b3_v4103_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s97_use_e1_exclude_c1_s97 : pipeline_b3_v4103_g0_q);
    pipeline_b3_v4104_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s101_use_e1_exclude_c1_s101 : pipeline_b3_v4104_g0_q);
    pipeline_b3_v4105_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s96_use_e1_exclude_c1_s96 : pipeline_b3_v4105_g0_q);
    pipeline_b3_v4106_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s95_use_e1_exclude_c1_s95 : pipeline_b3_v4106_g0_q);
    pipeline_b3_v4107_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s100_use_e1_exclude_c1_s100 : pipeline_b3_v4107_g0_q);
    pipeline_b3_v4108_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s93_use_e1_exclude_c1_s93 : pipeline_b3_v4108_g0_q);
    pipeline_b3_v4109_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s92_use_e1_exclude_c1_s92 : pipeline_b3_v4109_g0_q);
    pipeline_b3_v4110_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s89_use_e1_exclude_c1_s89 : pipeline_b3_v4110_g0_q);
    pipeline_b3_v4111_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s99_use_e1_exclude_c1_s99 : pipeline_b3_v4111_g0_q);
    pipeline_b3_v4112_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s98_use_e1_exclude_c1_s98 : pipeline_b3_v4112_g0_q);
    pipeline_b3_v4113_g0_q <= (blk4000003_r0_c0_selected ? direct_out_b4000003_c0_s39_use_e0_exclude_c0_s39 : pipeline_b3_v4113_g0_q);
    pipeline_b3_v4114_g0_q <= (blk4000003_r0_c0_selected ? direct_out_b4000003_c0_s38_use_e0_exclude_c0_s38 : pipeline_b3_v4114_g0_q);
    pipeline_b3_v4115_g0_q <= (blk4000003_r0_c1_selected ? direct_out_b4000003_c1_s103_use_e1_exclude_c1_s103 : pipeline_b3_v4115_g0_q);
    pipeline_b3_v4149_g0_q <= (stream_capture_b3_c0_p0_take_r0 ? blk4000003_write_1_0_4149_data : pipeline_b3_v4149_g0_q);
    pipeline_b3_v4150_g0_q <= (stream_capture_b3_c0_p0_take_r0 ? blk4000003_write_1_0_4150_data : pipeline_b3_v4150_g0_q);
    pipeline_b3_v4151_g0_q <= (stream_capture_b3_c0_p0_take_r0 ? blk4000003_write_1_0_4151_data : pipeline_b3_v4151_g0_q);
end

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk4000001_c0_s1_bank0_en = (blk4000001_r0_live && blk4000001_commit[0]);
wire [14:0] memory_commands_blk4000001_c0_s1_bank0_addr = (initial_r4096_read & 15'h7fff);
wire [0:0] memory_commands_blk4000003_c1_s11_bank0_en = (blk4000003_r0_live && blk4000003_commit[1]);
wire [14:0] memory_commands_blk4000003_c1_s11_bank0_addr = (direct_out_b4000003_c1_s10_use_e1_exclude_c1_s10 & 15'h7fff);
wire [0:0] memory_commands_blk4000003_c1_s48_bank0_en = (blk4000003_r0_live && blk4000003_commit[1]);
wire [14:0] memory_commands_blk4000003_c1_s48_bank0_addr = (direct_out_b4000003_c1_s46_use_e1_exclude_c1_s46 & 15'h7fff);
wire [14:0] memory_commands_bank0_p0_address_0_value = (blk4000001_r0_live ? memory_commands_blk4000001_c0_s1_bank0_addr : memory_commands_blk4000003_c1_s11_bank0_addr);
wire [0:0] memory_commands_bank0_p0_en = (memory_commands_blk4000001_c0_s1_bank0_en | memory_commands_blk4000003_c1_s11_bank0_en);
assign bank_0_p0_en = memory_commands_bank0_p0_en;
assign bank_0_p0_we = memory_commands_blk4000001_c0_s1_bank0_en;
assign bank_0_p0_addr = memory_commands_bank0_p0_address_0_value;
assign bank_0_p1_en = memory_commands_blk4000003_c1_s48_bank0_en;
assign bank_0_p1_we = memory_commands_blk4000003_c1_s48_bank0_en;
assign bank_0_p1_addr = memory_commands_blk4000003_c1_s48_bank0_addr;
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
always @(posedge clk) begin
    if (rst_n && ((((blk4000003_r0_live) && (blk4000003_commit[1])) && ((((direct_out_b4000003_c1_s10_use_e1_exclude_c1_s10) & 15'h7fff) !== bank_0_p0_addr) || ((1'b0) !== bank_0_p0_we) || ((1'b0) && (((16'sd0) !== bank_0_p0_wdata))))) | ((memory_commands_blk4000001_c0_s1_bank0_en) && (((memory_commands_blk4000001_c0_s1_bank0_addr) !== bank_0_p0_addr) || ((1'b1) !== bank_0_p0_we) || ((1'b1) && (((16'd0) !== bank_0_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 0 port 0 received conflicting scheduled commands");
end
`endif
`endif

`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk4000003_commit[0])) begin
    if (siderix_input_1 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_1, $signed(in_param_1), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_1, $signed(in_param_1), siderix_clock);
end
`endif
`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk4000003_commit[0])) begin
    if (siderix_input_0 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_0, $signed(in_param_0), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_0, $signed(in_param_0), siderix_clock);
end
`endif
// Architectural write networks (one-hot per context row)
wire arch_r4096_c0_we = (blk4000001_r0_live && blk4000001_r0_take_0);
wire [13:0] arch_wd_r4096_c0 = direct_out_b4000001_c0_s0_use_e0_exclude_c0_s0[13:0];

// Local completion-value write enables

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk4000001_r0_live) begin
        end
        if (blk4000002_r0_live) begin
        end
        if (blk4000003_r0_live) begin
        end
        if (blk4000001_r0_take_0) begin
        end
        if (blk4000001_r0_take_1) begin
        end
        if (blk4000002_r0_live) begin
        end
    end
    if (arch_r4096_c0_we) arch_r4096 <= arch_wd_r4096_c0;
    if (arch_r4149_c0_we) arch_r4149 <= pipeline_b3_v4149_g0_last;
    if (arch_r4149_c0_we) arch_r4150 <= pipeline_b3_v4150_g0_last;
    if (arch_r4149_c0_we) arch_r4151 <= pipeline_b3_v4151_g0_last;
end

always @(posedge clk) begin
    lreg_b4000003_c0_s16_16 <= direct_out_b4000003_c0_s16_use_e0_exclude_c0_s16;
    lreg_b4000003_c0_s17_17 <= direct_out_b4000003_c0_s17_use_e0_exclude_c0_s17;
    lreg_b4000003_c0_s20_20 <= direct_out_b4000003_c0_s19_use_e0_exclude_c0_s19;
    lreg_b4000003_c0_s28_28 <= direct_out_b4000003_c0_s28_use_e0_exclude_c0_s28;
    lreg_b4000003_c0_s32_32 <= direct_out_b4000003_c0_s32_use_e0_exclude_c0_s32;
    lreg_b4000003_c0_s33_33 <= direct_out_b4000003_c0_s33_use_e0_exclude_c0_s33;
    lreg_b4000003_c0_s41_41 <= in_param_0;
    lreg_b4000003_c0_s42_42 <= direct_out_b4000003_c0_s42_use_e0_exclude_c0_s42;
    lreg_b4000003_c0_s43_43 <= direct_out_b4000003_c0_s43_use_e0_exclude_c0_s43;
    lreg_b4000003_c0_s45_45 <= direct_out_b4000003_c0_s45_use_e0_exclude_c0_s45;
    lreg_b4000003_c0_s46_46 <= direct_out_b4000003_c0_s46_use_e0_exclude_c0_s46;
    lreg_b4000003_c1_s15_15 <= direct_out_b4000003_c1_s15_use_e1_exclude_c1_s15;
    lreg_b4000003_c1_s16_16 <= pipeline_b3_v4107_g0_read_e1_w16s;
    lreg_b4000003_c1_s43_43 <= direct_out_b4000003_c1_s43_use_e1_exclude_c1_s43;
    lreg_b4000003_c1_s45_45 <= direct_out_b4000003_c1_s44_use_e1_exclude_c1_s44;
end

endmodule

// Compiler-authored ordered selectors or balanced priority, per read site.
module sgames_video__siderix_memory_forward #(
    parameter integer WORD_W = 32, ADDR_W = 1, PORTS = 1, READER = 0,
    parameter integer WRITE_GRANULE_W = WORD_W,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer PAIRS = 0, NODES = 0, ROOT = PAIRS,
    parameter [((NODES > 0) ? NODES : 1)-1:0] BALANCED = 0,
    parameter [((PAIRS > 0) ? PAIRS*32 : 1)-1:0] WRITERS = 0, READERS = 0,
    parameter [((PAIRS > 0) ? PAIRS : 1)-1:0] SAME_WORD = 0,
    parameter [((NODES > 0) ? NODES*32 : 1)-1:0] OLDER = 0, NEWER = 0
) (
    input wire [WORD_W-1:0] stored_word,
    input wire [PORTS-1:0] en,
    input wire [PORTS*ADDR_W-1:0] addr,
    input wire [PORTS*WRITE_LANES-1:0] be,
    input wire [PORTS*WORD_W-1:0] wdata,
    output wire [WORD_W-1:0] word
);
    localparam integer MASK_LEAVES = ROOT > PAIRS ? BALANCED[(ROOT > PAIRS) ? (ROOT-PAIRS-1) : 0] : 0;
    wire [WRITE_LANES-1:0] matched [0:PAIRS+NODES] /* verilator split_var */;
    wire [WORD_W-1:0] data [0:PAIRS+NODES] /* verilator split_var */;
    assign matched[PAIRS] = 0;
    assign data[PAIRS] = stored_word;
    genvar p, b, n;
    generate for (p = 0; p < PAIRS; p = p + 1) begin : gen_match
        localparam integer WRITER = WRITERS[p*32 +: 32];
        wire hit = READERS[p*32 +: 32] == READER && en[WRITER] &&
            (SAME_WORD[p] || addr[WRITER*ADDR_W +: ADDR_W] == addr[READER*ADDR_W +: ADDR_W]);
        assign matched[p] = {WRITE_LANES{hit}} & be[WRITER*WRITE_LANES +: WRITE_LANES];
        for (b = 0; b < WORD_W; b = b + 1) begin : gen_data
            assign data[p][b] = wdata[WRITER*WORD_W+b] & (!MASK_LEAVES || matched[p][b/WRITE_GRANULE_W]);
        end
    end
    for (n = 0; n < NODES; n = n + 1) begin : gen_priority
        localparam integer O = OLDER[n*32 +: 32], N = NEWER[n*32 +: 32];
        assign matched[PAIRS+1+n] = matched[O] | matched[N];
        for (b = 0; b < WORD_W; b = b + 1) begin : gen_data
            assign data[PAIRS+1+n][b] = BALANCED[n]
                ? data[N][b] | (data[O][b] & ~matched[N][b/WRITE_GRANULE_W])
                : (matched[N][b/WRITE_GRANULE_W] ? data[N][b] : data[O][b]);
        end
    end endgenerate
    assign word = data[ROOT];
endmodule

module sgames_video__siderix_ram_sdp #(
    parameter integer WORD_W = 36,
    parameter integer ADDR_W = 9,
    parameter integer DEPTH = 512,
    parameter integer READ_LATENCY = 1,
    parameter RAM_STYLE = "block",
    parameter integer FORWARD_NODES = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES : 1)-1:0] FORWARD_BALANCED = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES*32 : 1)-1:0] FORWARD_OLDER = 0, FORWARD_NEWER = 0,
    parameter [2*32-1:0] FORWARD_ROOTS = 0,
    parameter integer FORWARD_PAIRS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS*32 : 1)-1:0] FORWARD_WRITERS = 0, FORWARD_READERS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS : 1)-1:0] FORWARD_SAME_WORD = 0,
    parameter integer WRITE_GRANULE_W = WORD_W,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer CLEAR_ON_RESET = 0,
    parameter integer READ_ONLY = 0,
    parameter integer INIT_ENABLE = 0,
    parameter [((INIT_ENABLE != 0) ? (DEPTH*WORD_W) : 1)-1:0] INIT_WORDS = 1'b0
) (
    input wire clk, input wire reset,
    input wire w_en, input wire [ADDR_W-1:0] w_addr,
    input wire [WORD_W-1:0] w_data,
    input wire [WRITE_LANES-1:0] w_be,
    input wire r_en, input wire [ADDR_W-1:0] r_addr,
    output wire [WORD_W-1:0] r_data, r_data_native
);
    (* ram_style = RAM_STYLE, rom_style = RAM_STYLE *) reg [WORD_W-1:0] mem [0:DEPTH-1];
    wire [WORD_W-1:0] init_word_0;
    generate if (INIT_ENABLE != 0) begin : gen_init
        integer i;
        initial for (i = 0; i < DEPTH; i = i + 1)
            mem[i] = INIT_WORDS[(i*WORD_W) +: WORD_W];
        assign init_word_0 = INIT_WORDS[0 +: WORD_W];
    end else begin : gen_no_init
        assign init_word_0 = {WORD_W{1'b0}};
    end endgenerate

    // Resetting a scalar is a command through the same single write port.
    wire clear_word = reset && (CLEAR_ON_RESET != 0);
    wire [ADDR_W-1:0] write_address = clear_word ? {ADDR_W{1'b0}} : w_addr;
    wire [WORD_W-1:0] write_data = clear_word ? init_word_0 : w_data;
    generate for (genvar lane = 0; lane < WRITE_LANES; lane = lane + 1) begin : gen_write_lane
        localparam integer LO = lane * WRITE_GRANULE_W;
        localparam integer W = (LO + WRITE_GRANULE_W <= WORD_W) ? WRITE_GRANULE_W : WORD_W - LO;
        if (!READ_ONLY) always @(posedge clk)
            if (clear_word || (!reset && w_en && w_be[lane]))
                mem[write_address][LO +: W] <= write_data[LO +: W];
    end endgenerate

    wire [WORD_W-1:0] read_word;
    sgames_video__siderix_memory_forward #(.WORD_W(WORD_W), .ADDR_W(ADDR_W), .PORTS(2), .READER(1),
        .WRITE_GRANULE_W(WRITE_GRANULE_W), .PAIRS(FORWARD_PAIRS),
        .WRITERS(FORWARD_WRITERS), .READERS(FORWARD_READERS), .SAME_WORD(FORWARD_SAME_WORD),
        .NODES(FORWARD_NODES), .OLDER(FORWARD_OLDER), .NEWER(FORWARD_NEWER), .BALANCED(FORWARD_BALANCED),
        .ROOT(FORWARD_ROOTS[32 +: 32])) bypass (
        .stored_word(mem[r_addr]), .en({1'b0, w_en & !reset}), .addr({r_addr, w_addr}),
        .be({{WRITE_LANES{1'b0}}, w_be}), .wdata({{WORD_W{1'b0}}, w_data}), .word(read_word));
    generate
        if (READ_LATENCY == 0) begin : gen_read_async
            assign r_data = read_word;
            assign r_data_native = mem[r_addr];
        end else begin : gen_read_registered
            reg [WORD_W-1:0] r_pipe [0:READ_LATENCY-1];
            integer p;
            always @(posedge clk) begin
                if (reset)
                    for (p = 0; p < READ_LATENCY; p = p + 1)
                        r_pipe[p] <= {WORD_W{1'b0}};
                else begin
                    if (r_en) r_pipe[0] <= read_word;
                    for (p = 1; p < READ_LATENCY; p = p + 1)
                        r_pipe[p] <= r_pipe[p-1];
                end
            end
            assign r_data = r_pipe[READ_LATENCY-1];
            assign r_data_native = r_data;
        end
    endgenerate
endmodule

module sgames_video__siderix_operator_f0_d1000000004_service2_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output control_pin_reset_ready,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    output [31:0] stream_pin_endpoint0_field1,
    output [31:0] stream_pin_endpoint0_field2,
    output [31:0] stream_pin_endpoint0_field3,
    input [31:0] stream_pin_endpoint0_ingress0,
    input [31:0] stream_pin_endpoint0_ingress1,
    input [31:0] stream_pin_endpoint0_ingress2,
    input [31:0] stream_pin_endpoint0_ingress3,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output [1:0] stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output [1:0] stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    input stream_pin_endpoint1_available_next,
    output [1:0] stream_pin_endpoint1_reserved_next,
    output stream_pin_endpoint1_quota_next,
    output [31:0] stream_pin_endpoint1_field0,
    output [31:0] stream_pin_endpoint1_field1,
    output [31:0] stream_pin_endpoint1_field2
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_front_in;
    string siderix_stream_spr_out;
    `endif
    // M14 kernel interface contract:
//   param `front_in` (in, stream [128b, 4 field(s), 16B storage], axis, data=128b) → stream `front_in`
//   param `spr_out` (out, stream [96b, 3 field(s), 12B storage], axis, data=96b) → stream `spr_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

(* DONT_TOUCH = "TRUE" *)
reg scope_reset_n_q = 1'd0;
reg bank520_reset_ready_q = 1'd0;
reg [10:0] bank520_reset_cycle_q = 11'd0;
reg bank524_reset_ready_q = 1'd0;
reg [10:0] bank524_reset_cycle_q = 11'd0;
reg blk3000001_admission_first_q = 1'd1;
reg blk3000001_token_first_s0 = 1'd0;
reg blk3000001_token_first_s1 = 1'd0;
reg blk3000001_token_first_s2 = 1'd0;
reg blk3000001_token_first_s3 = 1'd0;
reg blk3000001_token_last_token_s0 = 1'd0;
reg blk3000001_token_last_token_s1 = 1'd0;
reg blk3000001_token_last_token_s2 = 1'd0;
reg blk3000001_token_last_token_s3 = 1'd0;
reg blk3000001_r0_pending_q = 1'd1;
reg [11:0] pipeline_b1_v4108_g1_q = 12'd0;
reg [31:0] pipeline_b1_v4132_g1_q = 32'd0;
reg [31:0] pipeline_b1_v4132_g2_q = 32'd0;
reg [31:0] pipeline_b1_v4133_g1_q = 32'd0;
reg [31:0] pipeline_b1_v4133_g2_q = 32'd0;
reg [31:0] pipeline_b1_v4134_g1_q = 32'd0;
reg [31:0] pipeline_b1_v4134_g2_q = 32'd0;
reg [31:0] pipeline_b1_v4135_g1_q = 32'd0;
reg [31:0] pipeline_b1_v4135_g2_q = 32'd0;
reg launch_seen_q = 1'd0;
reg blk3000000_r0_token_q = 1'd0;
reg blk3000001_r0_token_q = 1'd0;
reg [3:0] blk3000001_valid_q = 4'd0;
reg stream_capture_b1_c0_p0_full_r0 = 1'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg [1:0] stream_reserved_p1 = 2'd0;
reg [6:0] scalar_stage_r0 = 7'd0;
reg capture_b1_c1_s100_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s100_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s100_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s115_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s115_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s115_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s131_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s131_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s131_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s132_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s132_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s132_enable_source_r0_age1_q = 1'd0;
reg [7:0] pipeline_b1_v4096_g0_q = 8'd0;
reg [7:0] pipeline_b1_v4097_g0_q = 8'd0;
reg [5:0] pipeline_b1_v4098_g0_q = 6'd0;
reg pipeline_b1_v4099_g0_q = 1'd0;
reg pipeline_b1_v4100_g0_q = 1'd0;
reg pipeline_b1_v4101_g0_q = 1'd0;
reg pipeline_b1_v4102_g0_q = 1'd0;
reg [7:0] pipeline_b1_v4103_g0_q = 8'd0;
reg [2:0] pipeline_b1_v4104_g0_q = 3'd0;
reg [10:0] pipeline_b1_v4105_g0_q = 11'd0;
reg [8:0] pipeline_b1_v4106_g0_q = 9'd0;
reg [11:0] pipeline_b1_v4107_g0_q = 12'd0;
reg [11:0] pipeline_b1_v4108_g0_q = 12'd0;
reg [31:0] pipeline_b1_v4109_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4110_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4132_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4133_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4134_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4135_g0_q = 32'd0;
wire bank520_reset_p0_en = (scope_reset_n_q & ($unsigned(bank520_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank520_reset_p0_addr = (bank520_reset_cycle_q << 1);
wire [10:0] bank520_reset_p1_addr = ((bank520_reset_cycle_q << 1) + 11'd1);
wire bank524_reset_p0_en = (scope_reset_n_q & ($unsigned(bank524_reset_cycle_q) < $unsigned(11'd1024)));
wire [10:0] bank524_reset_p0_addr = (bank524_reset_cycle_q << 1);
wire [10:0] bank524_reset_p1_addr = ((bank524_reset_cycle_q << 1) + 11'd1);
wire reset_ready = bank524_reset_ready_q;
wire blk3000000_r0_live = blk3000000_r0_token_q;
wire blk3000000_r0_c0_active = (blk3000000_r0_live & (!(|scalar_stage_r0)));
wire blk3000000_r0_c1_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd1)));
wire blk3000000_r0_c2_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd2)));
wire blk3000000_r0_c3_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd3)));
wire blk3000000_r0_c4_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd4)));
wire blk3000000_r0_c5_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd5)));
wire blk3000000_r0_c6_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd6)));
wire blk3000000_r0_c7_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd7)));
wire blk3000000_r0_c8_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd8)));
wire blk3000000_r0_c9_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd9)));
wire blk3000000_r0_c10_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd10)));
wire blk3000000_r0_c11_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd11)));
wire blk3000000_r0_c12_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd12)));
wire blk3000000_r0_c13_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd13)));
wire blk3000000_r0_c14_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd14)));
wire blk3000000_r0_c15_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd15)));
wire blk3000000_r0_c16_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd16)));
wire blk3000000_r0_c17_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd17)));
wire blk3000000_r0_c18_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd18)));
wire blk3000000_r0_c19_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd19)));
wire blk3000000_r0_c20_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd20)));
wire blk3000000_r0_c21_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd21)));
wire blk3000000_r0_c22_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd22)));
wire blk3000000_r0_c23_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd23)));
wire blk3000000_r0_c24_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd24)));
wire blk3000000_r0_c25_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd25)));
wire blk3000000_r0_c26_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd26)));
wire blk3000000_r0_c27_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd27)));
wire blk3000000_r0_c28_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd28)));
wire blk3000000_r0_c29_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd29)));
wire blk3000000_r0_c30_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd30)));
wire blk3000000_r0_c31_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd31)));
wire blk3000000_r0_c32_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd32)));
wire blk3000000_r0_c33_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd33)));
wire blk3000000_r0_c34_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd34)));
wire blk3000000_r0_c35_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd35)));
wire blk3000000_r0_c36_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd36)));
wire blk3000000_r0_c37_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd37)));
wire blk3000000_r0_c38_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd38)));
wire blk3000000_r0_c39_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd39)));
wire blk3000000_r0_c40_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd40)));
wire blk3000000_r0_c41_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd41)));
wire blk3000000_r0_c42_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd42)));
wire blk3000000_r0_c43_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd43)));
wire blk3000000_r0_c44_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd44)));
wire blk3000000_r0_c45_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd45)));
wire blk3000000_r0_c46_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd46)));
wire blk3000000_r0_c47_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd47)));
wire blk3000000_r0_c48_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd48)));
wire blk3000000_r0_c49_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd49)));
wire blk3000000_r0_c50_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd50)));
wire blk3000000_r0_c51_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd51)));
wire blk3000000_r0_c52_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd52)));
wire blk3000000_r0_c53_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd53)));
wire blk3000000_r0_c54_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd54)));
wire blk3000000_r0_c55_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd55)));
wire blk3000000_r0_c56_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd56)));
wire blk3000000_r0_c57_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd57)));
wire blk3000000_r0_c58_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd58)));
wire blk3000000_r0_c59_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd59)));
wire blk3000000_r0_c60_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd60)));
wire blk3000000_r0_c61_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd61)));
wire blk3000000_r0_c62_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd62)));
wire blk3000000_r0_c63_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd63)));
wire blk3000000_r0_c64_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd64)));
wire blk3000000_r0_c65_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd65)));
wire blk3000000_r0_c66_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd66)));
wire blk3000000_r0_c67_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd67)));
wire blk3000000_r0_c68_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd68)));
wire blk3000000_r0_c69_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd69)));
wire blk3000000_r0_c70_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd70)));
wire blk3000000_r0_c71_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd71)));
wire blk3000000_r0_c72_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd72)));
wire blk3000000_r0_c73_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd73)));
wire blk3000000_r0_c74_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd74)));
wire blk3000000_r0_c75_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd75)));
wire blk3000000_r0_c76_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd76)));
wire blk3000000_r0_c77_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd77)));
wire blk3000000_r0_c78_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd78)));
wire blk3000000_r0_c79_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd79)));
wire blk3000000_r0_c80_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd80)));
wire blk3000000_r0_c81_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd81)));
wire blk3000000_r0_c82_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd82)));
wire blk3000000_r0_c83_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd83)));
wire blk3000000_r0_c84_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd84)));
wire blk3000000_r0_c85_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd85)));
wire blk3000000_r0_c86_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd86)));
wire blk3000000_r0_c87_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd87)));
wire blk3000000_r0_c88_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd88)));
wire blk3000000_r0_c89_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd89)));
wire blk3000000_r0_c90_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd90)));
wire blk3000000_r0_c91_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd91)));
wire blk3000000_r0_c92_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd92)));
wire blk3000000_r0_c93_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd93)));
wire blk3000000_r0_c94_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd94)));
wire blk3000000_r0_c95_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd95)));
wire blk3000000_r0_c96_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd96)));
wire blk3000000_r0_c97_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd97)));
wire blk3000000_r0_c98_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd98)));
wire blk3000000_r0_c99_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd99)));
wire blk3000000_r0_c100_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd100)));
wire blk3000000_r0_c101_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd101)));
wire blk3000000_r0_c102_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd102)));
wire blk3000000_r0_c103_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd103)));
wire blk3000000_r0_c104_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd104)));
wire blk3000000_r0_c105_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd105)));
wire blk3000000_r0_c106_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd106)));
wire blk3000000_r0_c107_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd107)));
wire blk3000000_r0_c108_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd108)));
wire blk3000000_r0_c109_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd109)));
wire blk3000000_r0_c110_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd110)));
wire blk3000000_r0_c111_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd111)));
wire blk3000000_r0_c112_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd112)));
wire blk3000000_r0_c113_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd113)));
wire blk3000000_r0_c114_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd114)));
wire blk3000000_r0_c115_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd115)));
wire blk3000000_r0_c116_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd116)));
wire blk3000000_r0_c117_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd117)));
wire blk3000000_r0_c118_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd118)));
wire blk3000000_r0_c119_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd119)));
wire blk3000000_r0_c120_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd120)));
wire blk3000000_r0_c121_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd121)));
wire blk3000000_r0_c122_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd122)));
wire blk3000000_r0_c123_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd123)));
wire blk3000000_r0_c124_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd124)));
wire blk3000000_r0_c125_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd125)));
wire blk3000000_r0_c126_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd126)));
wire blk3000000_r0_c127_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd127)));
wire blk3000000_r0_c128_active = (blk3000000_r0_live & ($unsigned({{57{1'b0}}, scalar_stage_r0}) == $unsigned(64'd128)));
wire [128:0] blk3000000_commit = {blk3000000_r0_c128_active, blk3000000_r0_c127_active, blk3000000_r0_c126_active, blk3000000_r0_c125_active, blk3000000_r0_c124_active, blk3000000_r0_c123_active, blk3000000_r0_c122_active, blk3000000_r0_c121_active, blk3000000_r0_c120_active, blk3000000_r0_c119_active, blk3000000_r0_c118_active, blk3000000_r0_c117_active, blk3000000_r0_c116_active, blk3000000_r0_c115_active, blk3000000_r0_c114_active, blk3000000_r0_c113_active, blk3000000_r0_c112_active, blk3000000_r0_c111_active, blk3000000_r0_c110_active, blk3000000_r0_c109_active, blk3000000_r0_c108_active, blk3000000_r0_c107_active, blk3000000_r0_c106_active, blk3000000_r0_c105_active, blk3000000_r0_c104_active, blk3000000_r0_c103_active, blk3000000_r0_c102_active, blk3000000_r0_c101_active, blk3000000_r0_c100_active, blk3000000_r0_c99_active, blk3000000_r0_c98_active, blk3000000_r0_c97_active, blk3000000_r0_c96_active, blk3000000_r0_c95_active, blk3000000_r0_c94_active, blk3000000_r0_c93_active, blk3000000_r0_c92_active, blk3000000_r0_c91_active, blk3000000_r0_c90_active, blk3000000_r0_c89_active, blk3000000_r0_c88_active, blk3000000_r0_c87_active, blk3000000_r0_c86_active, blk3000000_r0_c85_active, blk3000000_r0_c84_active, blk3000000_r0_c83_active, blk3000000_r0_c82_active, blk3000000_r0_c81_active, blk3000000_r0_c80_active, blk3000000_r0_c79_active, blk3000000_r0_c78_active, blk3000000_r0_c77_active, blk3000000_r0_c76_active, blk3000000_r0_c75_active, blk3000000_r0_c74_active, blk3000000_r0_c73_active, blk3000000_r0_c72_active, blk3000000_r0_c71_active, blk3000000_r0_c70_active, blk3000000_r0_c69_active, blk3000000_r0_c68_active, blk3000000_r0_c67_active, blk3000000_r0_c66_active, blk3000000_r0_c65_active, blk3000000_r0_c64_active, blk3000000_r0_c63_active, blk3000000_r0_c62_active, blk3000000_r0_c61_active, blk3000000_r0_c60_active, blk3000000_r0_c59_active, blk3000000_r0_c58_active, blk3000000_r0_c57_active, blk3000000_r0_c56_active, blk3000000_r0_c55_active, blk3000000_r0_c54_active, blk3000000_r0_c53_active, blk3000000_r0_c52_active, blk3000000_r0_c51_active, blk3000000_r0_c50_active, blk3000000_r0_c49_active, blk3000000_r0_c48_active, blk3000000_r0_c47_active, blk3000000_r0_c46_active, blk3000000_r0_c45_active, blk3000000_r0_c44_active, blk3000000_r0_c43_active, blk3000000_r0_c42_active, blk3000000_r0_c41_active, blk3000000_r0_c40_active, blk3000000_r0_c39_active, blk3000000_r0_c38_active, blk3000000_r0_c37_active, blk3000000_r0_c36_active, blk3000000_r0_c35_active, blk3000000_r0_c34_active, blk3000000_r0_c33_active, blk3000000_r0_c32_active, blk3000000_r0_c31_active, blk3000000_r0_c30_active, blk3000000_r0_c29_active, blk3000000_r0_c28_active, blk3000000_r0_c27_active, blk3000000_r0_c26_active, blk3000000_r0_c25_active, blk3000000_r0_c24_active, blk3000000_r0_c23_active, blk3000000_r0_c22_active, blk3000000_r0_c21_active, blk3000000_r0_c20_active, blk3000000_r0_c19_active, blk3000000_r0_c18_active, blk3000000_r0_c17_active, blk3000000_r0_c16_active, blk3000000_r0_c15_active, blk3000000_r0_c14_active, blk3000000_r0_c13_active, blk3000000_r0_c12_active, blk3000000_r0_c11_active, blk3000000_r0_c10_active, blk3000000_r0_c9_active, blk3000000_r0_c8_active, blk3000000_r0_c7_active, blk3000000_r0_c6_active, blk3000000_r0_c5_active, blk3000000_r0_c4_active, blk3000000_r0_c3_active, blk3000000_r0_c2_active, blk3000000_r0_c1_active, blk3000000_r0_c0_active};
wire blk3000001_admission_first = blk3000001_admission_first_q;
wire blk3000001_r0_preparation;
wire blk3000001_r0_admit;
wire blk3000001_r0_preparation_next;
wire blk3000001_r0_live = blk3000001_r0_token_q;
wire blk3000001_r0_c1_active = (blk3000001_r0_live & (((blk3000001_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk3000001_r0_c2_active = (blk3000001_r0_live & (((blk3000001_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk3000001_r0_c3_active = (blk3000001_r0_live & (((blk3000001_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk3000001_r0_c4_active = (blk3000001_r0_live & (((blk3000001_valid_q >> 2'd3) & 1'b1) != 1'b0));
wire blk3000001_r0_c0_selected = (blk3000001_r0_admit & blk3000001_r0_live);
wire blk3000001_r0_c1_selected = (blk3000001_r0_c1_active & blk3000001_r0_live);
wire blk3000001_r0_c2_selected = (blk3000001_r0_c2_active & blk3000001_r0_live);
wire blk3000001_c3_token_last = blk3000001_token_last_token_s2;
wire blk3000001_r0_c3_selected = (blk3000001_r0_c3_active & blk3000001_r0_live);
wire blk3000001_r0_c4_selected = (blk3000001_r0_c4_active & blk3000001_r0_live);
wire [4:0] blk3000001_commit = {blk3000001_r0_c4_selected, blk3000001_r0_c3_selected, blk3000001_r0_c2_selected, blk3000001_r0_c1_selected, blk3000001_r0_c0_selected};
wire direct_out_b3000001_c1_s0_use_e1_exclude_c1_s0;
wire direct_out_b3000001_c1_s1_use_e1_exclude_c1_s1 = (!direct_out_b3000001_c1_s0_use_e1_exclude_c1_s0);
wire direct_out_b3000001_c1_s4_use_e1_exclude_c1_s4;
wire [7:0] direct_out_b3000001_c1_s5_use_e1_exclude_c1_s5;
wire [5:0] direct_out_b3000001_c1_s6_use_e1_exclude_c1_s6 = (direct_out_b3000001_c1_s4_use_e1_exclude_c1_s4 ? 6'd32 : 6'd16);
wire [22:0] direct_out_b3000001_c1_s7_use_e1_exclude_c1_s7;
wire [15:0] direct_out_b3000001_c1_s8_use_e1_exclude_c1_s8 = direct_out_b3000001_c1_s7_use_e1_exclude_c1_s7[15:0];
wire [10:0] direct_out_b3000001_c1_s9_use_e1_exclude_c1_s9 = direct_out_b3000001_c1_s8_use_e1_exclude_c1_s8[10:0];
wire [10:0] direct_out_b3000001_c1_s10_use_e1_exclude_c1_s10 = direct_out_b3000001_c1_s7_use_e1_exclude_c1_s7[10:0];
wire [8:0] direct_out_b3000001_c1_s13_use_e1_exclude_c1_s13 = ({{1{(($signed(direct_out_b3000001_c1_s5_use_e1_exclude_c1_s5) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c1_s5_use_e1_exclude_c1_s5} ^ 9'd255);
wire [9:0] direct_out_b3000001_c1_s14_use_e1_exclude_c1_s14 = ({{1{(($signed(direct_out_b3000001_c1_s13_use_e1_exclude_c1_s13) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c1_s13_use_e1_exclude_c1_s13} << 1);
wire [4:0] direct_out_b3000001_c1_s15_use_e1_exclude_c1_s15 = (direct_out_b3000001_c1_s14_use_e1_exclude_c1_s14[4:0] & 5'd30);
wire [3:0] direct_out_b3000001_c1_s17_use_e1_exclude_c1_s17 = (direct_out_b3000001_c1_s15_use_e1_exclude_c1_s15 >> 1);
wire direct_out_b3000001_c1_s18_use_e1_exclude_c1_s18 = direct_out_b3000001_c1_s17_use_e1_exclude_c1_s17[0];
wire direct_out_b3000001_c1_s19_use_e1_exclude_c1_s19;
wire [11:0] direct_out_b3000001_c1_s20_use_e1_exclude_c1_s20 = ({{1{1'b0}}, direct_out_b3000001_c1_s9_use_e1_exclude_c1_s9} + {{6{1'b0}}, direct_out_b3000001_c1_s6_use_e1_exclude_c1_s6});
wire direct_out_b3000001_c1_s21_use_e1_exclude_c1_s21;
wire [2:0] direct_out_b3000001_c1_s23_use_e1_exclude_c1_s23 = (direct_out_b3000001_c1_s15_use_e1_exclude_c1_s15 >> 2);
wire direct_out_b3000001_c1_s24_use_e1_exclude_c1_s24 = direct_out_b3000001_c1_s23_use_e1_exclude_c1_s23[0];
wire direct_out_b3000001_c1_s25_use_e1_exclude_c1_s25 = (direct_out_b3000001_c1_s21_use_e1_exclude_c1_s21 & direct_out_b3000001_c1_s19_use_e1_exclude_c1_s19);
wire direct_out_b3000001_c1_s26_use_e1_exclude_c1_s26;
wire [1:0] direct_out_b3000001_c1_s27_use_e1_exclude_c1_s27 = (direct_out_b3000001_c1_s15_use_e1_exclude_c1_s15 >> 3);
wire direct_out_b3000001_c1_s28_use_e1_exclude_c1_s28 = direct_out_b3000001_c1_s27_use_e1_exclude_c1_s27[0];
wire direct_out_b3000001_c1_s29_use_e1_exclude_c1_s29 = (direct_out_b3000001_c1_s25_use_e1_exclude_c1_s25 & direct_out_b3000001_c1_s26_use_e1_exclude_c1_s26);
wire [4:0] direct_out_b3000001_c1_s30_use_e1_exclude_c1_s30 = (direct_out_b3000001_c1_s4_use_e1_exclude_c1_s4 ? 5'd31 : 5'd15);
wire direct_out_b3000001_c1_s32_use_e1_exclude_c1_s32 = (direct_out_b3000001_c1_s15_use_e1_exclude_c1_s15 >> 4);
wire direct_out_b3000001_c1_s34_use_e1_exclude_c1_s34;
wire direct_out_b3000001_c1_s35_use_e1_exclude_c1_s35;
wire direct_out_b3000001_c1_s37_use_e1_exclude_c1_s37;
wire direct_out_b3000001_c1_s38_use_e1_exclude_c1_s38;
wire direct_out_b3000001_c1_s39_use_e1_exclude_c1_s39;
wire direct_out_b3000001_c1_s40_use_e1_exclude_c1_s40 = (!direct_out_b3000001_c1_s29_use_e1_exclude_c1_s29);
wire direct_out_b3000001_c1_s41_use_e1_exclude_c1_s41;
wire direct_out_b3000001_c1_s42_use_e1_exclude_c1_s42;
wire [11:0] direct_out_b3000001_c1_s43_use_e1_exclude_c1_s43;
wire [10:0] direct_out_b3000001_c1_s45_use_e1_exclude_c1_s45 = direct_out_b3000001_c1_s43_use_e1_exclude_c1_s43[10:0];
wire direct_out_b3000001_c1_s47_use_e1_exclude_c1_s47 = (direct_out_b3000001_c1_s39_use_e1_exclude_c1_s39 & direct_out_b3000001_c1_s37_use_e1_exclude_c1_s37);
wire direct_out_b3000001_c1_s48_use_e1_exclude_c1_s48 = (direct_out_b3000001_c1_s38_use_e1_exclude_c1_s38 & direct_out_b3000001_c1_s40_use_e1_exclude_c1_s40);
wire [1:0] direct_out_b3000001_c1_s50_use_e1_exclude_c1_s50 = (direct_out_b3000001_c1_s29_use_e1_exclude_c1_s29 ? 2'd3 : {{1{1'b0}}, direct_out_b3000001_c1_s42_use_e1_exclude_c1_s42});
wire direct_out_b3000001_c1_s51_use_e1_exclude_c1_s51;
wire direct_out_b3000001_c1_s52_use_e1_exclude_c1_s52;
wire [2:0] direct_out_b3000001_c1_s53_use_e1_exclude_c1_s53;
wire [7:0] direct_out_b3000001_c1_s54_use_e1_exclude_c1_s54 = ({{5{(($signed(direct_out_b3000001_c1_s53_use_e1_exclude_c1_s53) < 3'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c1_s53_use_e1_exclude_c1_s53} & 8'd255);
wire direct_out_b3000001_c1_s55_use_e1_exclude_c1_s55 = (direct_out_b3000001_c1_s47_use_e1_exclude_c1_s47 | direct_out_b3000001_c1_s48_use_e1_exclude_c1_s48);
wire [2:0] direct_out_b3000001_c1_s56_use_e1_exclude_c1_s56 = (direct_out_b3000001_c1_s52_use_e1_exclude_c1_s52 ? 3'd4 : {{1{1'b0}}, direct_out_b3000001_c1_s50_use_e1_exclude_c1_s50});
wire [15:0] direct_out_b3000001_c1_s57_use_e1_exclude_c1_s57;
wire [14:0] direct_out_b3000001_c1_s59_use_e1_exclude_c1_s59 = (direct_out_b3000001_c1_s57_use_e1_exclude_c1_s57 >> 1);
wire direct_out_b3000001_c1_s60_use_e1_exclude_c1_s60 = ($unsigned({{24{(($signed(direct_out_b3000001_c1_s54_use_e1_exclude_c1_s54) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c1_s54_use_e1_exclude_c1_s54}) < $unsigned(32'd4294967294));
wire direct_out_b3000001_c1_s61_use_e1_exclude_c1_s61 = (direct_out_b3000001_c1_s42_use_e1_exclude_c1_s42 & direct_out_b3000001_c1_s55_use_e1_exclude_c1_s55);
wire direct_out_b3000001_c1_s62_use_e1_exclude_c1_s62 = (direct_out_b3000001_c1_s39_use_e1_exclude_c1_s39 ^ direct_out_b3000001_c1_s47_use_e1_exclude_c1_s47);
wire [15:0] direct_out_b3000001_c1_s63_use_e1_exclude_c1_s63 = (direct_out_b3000001_c1_s1_use_e1_exclude_c1_s1 ? direct_out_b3000001_c1_s57_use_e1_exclude_c1_s57 : {{1{1'b0}}, direct_out_b3000001_c1_s59_use_e1_exclude_c1_s59});
wire [2:0] direct_out_b3000001_c1_s64_use_e1_exclude_c1_s64 = (direct_out_b3000001_c1_s47_use_e1_exclude_c1_s47 ? {{2{1'b0}}, direct_out_b3000001_c1_s42_use_e1_exclude_c1_s42} : 3'd4);
wire direct_out_b3000001_c1_s65_use_e1_exclude_c1_s65 = (direct_out_b3000001_c1_s29_use_e1_exclude_c1_s29 & direct_out_b3000001_c1_s38_use_e1_exclude_c1_s38);
wire [3:0] direct_out_b3000001_c1_s66_use_e1_exclude_c1_s66 = direct_out_b3000001_c1_s63_use_e1_exclude_c1_s63[3:0];
wire [7:0] direct_out_b3000001_c1_s67_use_e1_exclude_c1_s67;
wire [7:0] direct_out_b3000001_c1_s68_use_e1_exclude_c1_s68;
wire [26:0] direct_out_b3000001_c1_s69_use_e1_exclude_c1_s69;
wire [7:0] direct_out_b3000001_c1_s70_use_e1_exclude_c1_s70 = direct_out_b3000001_c1_s69_use_e1_exclude_c1_s69[7:0];
wire [3:0] direct_out_b3000001_c1_s71_use_e1_exclude_c1_s71 = direct_out_b3000001_c1_s70_use_e1_exclude_c1_s70[3:0];
wire [4:0] direct_out_b3000001_c1_s73_use_e1_exclude_c1_s73;
wire [8:0] direct_out_b3000001_c1_s74_use_e1_exclude_c1_s74 = ({{4{1'b0}}, direct_out_b3000001_c1_s73_use_e1_exclude_c1_s73} << 4);
wire [8:0] direct_out_b3000001_c1_s75_use_e1_exclude_c1_s75 = ({{5{1'b0}}, direct_out_b3000001_c1_s66_use_e1_exclude_c1_s66} | direct_out_b3000001_c1_s74_use_e1_exclude_c1_s74);
wire [7:0] direct_out_b3000001_c1_s77_use_e1_exclude_c1_s77 = (direct_out_b3000001_c1_s65_use_e1_exclude_c1_s65 ? 8'd0 : direct_out_b3000001_c1_s68_use_e1_exclude_c1_s68);
wire [19:0] direct_out_b3000001_c1_s84_use_e1_exclude_c1_s84;
wire [10:0] direct_out_b3000001_c1_s85_use_e1_exclude_c1_s85 = direct_out_b3000001_c1_s84_use_e1_exclude_c1_s84[10:0];
wire direct_out_b3000001_c1_s86_use_e1_exclude_c1_s86 = ($unsigned({{21{1'b0}}, direct_out_b3000001_c1_s85_use_e1_exclude_c1_s85}) != $unsigned(32'd1080));
wire direct_out_b3000001_c1_s87_use_e1_exclude_c1_s87;
wire direct_out_b3000001_c1_s88_use_e1_exclude_c1_s88 = (direct_out_b3000001_c1_s86_use_e1_exclude_c1_s86 | direct_out_b3000001_c1_s87_use_e1_exclude_c1_s87);
wire direct_out_b3000001_c1_s89_use_e1_exclude_c1_s89;
wire direct_out_b3000001_c1_s91_use_e1_exclude_c1_s91 = ($unsigned({{21{1'b0}}, direct_out_b3000001_c1_s85_use_e1_exclude_c1_s85}) < $unsigned(32'd1079));
wire direct_out_b3000001_c1_s92_use_e1_exclude_c1_s92 = (!direct_out_b3000001_c1_s88_use_e1_exclude_c1_s88);
wire direct_out_b3000001_c1_s93_use_e1_exclude_c1_s93 = ($unsigned({{21{1'b0}}, direct_out_b3000001_c1_s85_use_e1_exclude_c1_s85}) == $unsigned(32'd1124));
wire direct_out_b3000001_c1_s94_use_e1_exclude_c1_s94;
wire direct_out_b3000001_c1_s95_use_e1_exclude_c1_s95 = (direct_out_b3000001_c1_s93_use_e1_exclude_c1_s93 | direct_out_b3000001_c1_s91_use_e1_exclude_c1_s91);
wire [15:0] direct_out_b3000001_c1_s96_use_e1_exclude_c1_s96 = direct_out_b3000001_c1_s84_use_e1_exclude_c1_s84[15:0];
wire [10:0] direct_out_b3000001_c1_s97_use_e1_exclude_c1_s97 = direct_out_b3000001_c1_s96_use_e1_exclude_c1_s96[10:0];
wire direct_out_b3000001_c1_s98_use_e1_exclude_c1_s98 = (direct_out_b3000001_c1_s94_use_e1_exclude_c1_s94 & direct_out_b3000001_c1_s95_use_e1_exclude_c1_s95);
wire direct_out_b3000001_c1_s99_use_e1_exclude_c1_s99 = (direct_out_b3000001_c1_s88_use_e1_exclude_c1_s88 & direct_out_b3000001_c1_s34_use_e1_exclude_c1_s34);
wire direct_out_b3000001_c1_s100_use_e1_exclude_c1_s100 = (direct_out_b3000001_c1_s35_use_e1_exclude_c1_s35 & direct_out_b3000001_c1_s89_use_e1_exclude_c1_s89);
wire [11:0] direct_out_b3000001_c1_s102_use_e1_exclude_c1_s102 = ({{1{1'b0}}, direct_out_b3000001_c1_s97_use_e1_exclude_c1_s97} + 12'd1);
wire direct_out_b3000001_c1_s104_use_e1_exclude_c1_s104 = (direct_out_b3000001_c1_s41_use_e1_exclude_c1_s41 & direct_out_b3000001_c1_s98_use_e1_exclude_c1_s98);
wire [8:0] direct_out_b3000001_c1_s105_use_e1_exclude_c1_s105;
wire direct_out_b3000001_c1_s106_use_e1_exclude_c1_s106 = ($unsigned({{21{1'b0}}, direct_out_b3000001_c1_s85_use_e1_exclude_c1_s85}) == $unsigned(32'd1080));
wire [15:0] direct_out_b3000001_c1_s107_use_e1_exclude_c1_s107;
wire [10:0] direct_out_b3000001_c1_s108_use_e1_exclude_c1_s108 = direct_out_b3000001_c1_s107_use_e1_exclude_c1_s107[10:0];
wire direct_out_b3000001_c1_s110_use_e1_exclude_c1_s110;
wire [11:0] direct_out_b3000001_c1_s111_use_e1_exclude_c1_s111 = (direct_out_b3000001_c1_s93_use_e1_exclude_c1_s93 ? 12'd0 : direct_out_b3000001_c1_s102_use_e1_exclude_c1_s102);
wire [1:0] direct_out_b3000001_c1_s112_use_e1_exclude_c1_s112 = (direct_out_b3000001_c1_s51_use_e1_exclude_c1_s51 ? 2'd2 : {{1{1'b0}}, direct_out_b3000001_c1_s104_use_e1_exclude_c1_s104});
wire direct_out_b3000001_c1_s114_use_e1_exclude_c1_s114 = (!(|{{23{1'b0}}, direct_out_b3000001_c1_s105_use_e1_exclude_c1_s105}));
wire direct_out_b3000001_c1_s115_use_e1_exclude_c1_s115 = direct_out_b3000001_c1_s84_use_e1_exclude_c1_s84[0];
wire direct_out_b3000001_c1_s116_use_e1_exclude_c1_s116 = (direct_out_b3000001_c1_s110_use_e1_exclude_c1_s110 & direct_out_b3000001_c1_s106_use_e1_exclude_c1_s106);
wire [2:0] direct_out_b3000001_c1_s117_use_e1_exclude_c1_s117 = (direct_out_b3000001_c1_s60_use_e1_exclude_c1_s60 ? {{1{1'b0}}, direct_out_b3000001_c1_s112_use_e1_exclude_c1_s112} : direct_out_b3000001_c1_s56_use_e1_exclude_c1_s56);
wire [11:0] direct_out_b3000001_c1_s120_use_e1_exclude_c1_s120;
wire [6:0] direct_out_b3000001_c1_s121_use_e1_exclude_c1_s121 = (direct_out_b3000001_c1_s120_use_e1_exclude_c1_s120[6:0] & 7'd64);
wire [6:0] direct_out_b3000001_c1_s122_use_e1_exclude_c1_s122;
wire [8:0] direct_out_b3000001_c1_s125_use_e1_exclude_c1_s125;
wire direct_out_b3000001_c1_s126_use_e1_exclude_c1_s126 = direct_out_b3000001_c1_s125_use_e1_exclude_c1_s125[0];
wire [2:0] direct_out_b3000001_c1_s128_use_e1_exclude_c1_s128 = (direct_out_b3000001_c1_s39_use_e1_exclude_c1_s39 ? direct_out_b3000001_c1_s64_use_e1_exclude_c1_s64 : direct_out_b3000001_c1_s117_use_e1_exclude_c1_s117);
wire [7:0] direct_out_b3000001_c1_s129_use_e1_exclude_c1_s129 = (direct_out_b3000001_c1_s104_use_e1_exclude_c1_s104 ? 8'd47 : direct_out_b3000001_c1_s67_use_e1_exclude_c1_s67);
wire [31:0] direct_out_b3000001_c2_s1_use_e2_exclude_c2_s1;
wire [27:0] direct_out_b3000001_c2_s2_use_e2_exclude_c2_s2 = (direct_out_b3000001_c2_s1_use_e2_exclude_c2_s1 >> 4);
wire [31:0] direct_out_b3000001_c2_s5_use_e2_exclude_c2_s5;
wire direct_out_b3000001_c2_s6_use_e2_exclude_c2_s6;
wire [23:0] direct_out_b3000001_c2_s7_use_e2_exclude_c2_s7 = (direct_out_b3000001_c2_s5_use_e2_exclude_c2_s5 >> 8);
wire [31:0] direct_out_b3000001_c2_s8_use_e2_exclude_c2_s8;
wire [15:0] direct_out_b3000001_c2_s9_use_e2_exclude_c2_s9 = (direct_out_b3000001_c2_s8_use_e2_exclude_c2_s8 >> 16);
wire [31:0] direct_out_b3000001_c2_s10_use_e2_exclude_c2_s10;
wire [1:0] direct_out_b3000001_c2_s11_use_e2_exclude_c2_s11 = direct_out_b3000001_c2_s10_use_e2_exclude_c2_s10[1:0];
wire direct_out_b3000001_c2_s12_use_e2_exclude_c2_s12 = (|{{30{1'b0}}, direct_out_b3000001_c2_s11_use_e2_exclude_c2_s11});
wire [11:0] direct_out_b3000001_c2_s13_use_e2_exclude_c2_s13;
wire direct_out_b3000001_c2_s17_use_e2_exclude_c2_s17;
wire direct_out_b3000001_c2_s18_use_e2_exclude_c2_s18 = ($unsigned({{20{1'b0}}, direct_out_b3000001_c2_s13_use_e2_exclude_c2_s13}) < $unsigned(32'd1920));
wire direct_out_b3000001_c2_s19_use_e2_exclude_c2_s19 = (direct_out_b3000001_c2_s17_use_e2_exclude_c2_s17 & direct_out_b3000001_c2_s18_use_e2_exclude_c2_s18);
wire [7:0] direct_out_b3000001_c2_s20_use_e2_exclude_c2_s20 = direct_out_b3000001_c2_s10_use_e2_exclude_c2_s10[7:0];
wire [1:0] direct_out_b3000001_c2_s21_use_e2_exclude_c2_s21 = direct_out_b3000001_c2_s20_use_e2_exclude_c2_s20[1:0];
wire [5:0] direct_out_b3000001_c2_s22_use_e2_exclude_c2_s22 = ({{4{1'b0}}, direct_out_b3000001_c2_s21_use_e2_exclude_c2_s21} << 4);
wire direct_out_b3000001_c2_s32_use_e2_exclude_c2_s32;
wire direct_out_b3000001_c2_s33_use_e2_exclude_c2_s33;
wire direct_out_b3000001_c2_s34_use_e2_exclude_c2_s34;
wire direct_out_b3000001_c2_s35_use_e2_exclude_c2_s35 = (direct_out_b3000001_c2_s6_use_e2_exclude_c2_s6 & direct_out_b3000001_c2_s33_use_e2_exclude_c2_s33);
wire direct_out_b3000001_c2_s36_use_e2_exclude_c2_s36 = (direct_out_b3000001_c2_s34_use_e2_exclude_c2_s34 | direct_out_b3000001_c2_s35_use_e2_exclude_c2_s35);
wire direct_out_b3000001_c2_s37_use_e2_exclude_c2_s37;
wire direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38;
wire [5:0] direct_out_b3000001_c2_s39_use_e3_exclude_c2_s39;
wire direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41;
wire [5:0] direct_out_b3000001_c2_s42_use_e3_exclude_c2_s42;
wire [5:0] direct_out_b3000001_c2_s43_use_e3_exclude_c2_s43;
wire direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44 = (direct_out_b3000001_c2_s37_use_e2_exclude_c2_s37 | direct_out_b3000001_c2_s36_use_e2_exclude_c2_s36);
wire [5:0] direct_out_b3000001_c2_s45_use_e3_exclude_c2_s45;
wire direct_out_b3000001_c2_s46_use_e2_exclude_c2_s46;
wire direct_out_b3000001_c2_s47_use_e2_exclude_c2_s47 = (direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44 | direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38);
wire direct_out_b3000001_c2_s49_use_e2_exclude_c2_s49;
wire direct_out_b3000001_c2_s50_use_e2_exclude_c2_s50 = (direct_out_b3000001_c2_s46_use_e2_exclude_c2_s46 | direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44);
wire [10:0] direct_out_b3000001_c2_s51_use_e2_exclude_c2_s51;
wire direct_out_b3000001_c2_s55_use_e2_exclude_c2_s55 = (direct_out_b3000001_c2_s6_use_e2_exclude_c2_s6 & direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41);
wire direct_out_b3000001_c2_s57_use_e2_exclude_c2_s57 = (direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38 | direct_out_b3000001_c2_s49_use_e2_exclude_c2_s49);
wire direct_out_b3000001_c2_s61_use_e2_exclude_c2_s61 = (direct_out_b3000001_c2_s32_use_e2_exclude_c2_s32 | direct_out_b3000001_c2_s37_use_e2_exclude_c2_s37);
wire [5:0] direct_out_b3000001_c2_s63_use_e2_exclude_c2_s63;
wire [10:0] direct_out_b3000001_c2_s64_use_e2_exclude_c2_s64 = (direct_out_b3000001_c2_s50_use_e2_exclude_c2_s50 ? direct_out_b3000001_c2_s51_use_e2_exclude_c2_s51 : 11'd2047);
wire [7:0] store_b1_c2_s66_payload_use_e2 = {{{26{1'b0}}, direct_out_b3000001_c2_s63_use_e2_exclude_c2_s63}};
wire [7:0] direct_out_b3000001_c3_s0_use_e3_exclude_c3_s0 = ({{2{(($signed(direct_out_b3000001_c2_s39_use_e3_exclude_c2_s39) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c2_s39_use_e3_exclude_c2_s39} & 8'd255);
wire [5:0] direct_out_b3000001_c3_s1_use_e3_exclude_c3_s1 = direct_out_b3000001_c3_s0_use_e3_exclude_c3_s0[5:0];
wire [7:0] direct_out_b3000001_c3_s2_use_e3_exclude_c3_s2 = ({{2{(($signed(direct_out_b3000001_c2_s42_use_e3_exclude_c2_s42) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c2_s42_use_e3_exclude_c2_s42} & 8'd255);
wire [5:0] direct_out_b3000001_c3_s3_use_e3_exclude_c3_s3 = direct_out_b3000001_c3_s2_use_e3_exclude_c3_s2[5:0];
wire [7:0] direct_out_b3000001_c3_s4_use_e3_exclude_c3_s4 = ({{2{(($signed(direct_out_b3000001_c2_s43_use_e3_exclude_c2_s43) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c2_s43_use_e3_exclude_c2_s43} & 8'd255);
wire [5:0] direct_out_b3000001_c3_s5_use_e3_exclude_c3_s5 = direct_out_b3000001_c3_s4_use_e3_exclude_c3_s4[5:0];
wire [7:0] direct_out_b3000001_c3_s6_use_e3_exclude_c3_s6 = ({{2{(($signed(direct_out_b3000001_c2_s45_use_e3_exclude_c2_s45) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b3000001_c2_s45_use_e3_exclude_c2_s45} & 8'd255);
wire [5:0] direct_out_b3000001_c3_s7_use_e3_exclude_c3_s7 = direct_out_b3000001_c3_s6_use_e3_exclude_c3_s6[5:0];
wire [7:0] direct_out_b3000001_c3_s10_use_e3_exclude_c3_s10;
wire [5:0] direct_out_b3000001_c3_s11_use_e3_exclude_c3_s11 = direct_out_b3000001_c3_s10_use_e3_exclude_c3_s10[5:0];
wire [5:0] direct_out_b3000001_c3_s13_use_e3_exclude_c3_s13;
wire [31:0] direct_out_b3000001_c3_s15_use_e3_exclude_c3_s15 = {{26{1'b0}}, direct_out_b3000001_c3_s13_use_e3_exclude_c3_s13};
wire [3:0] blk3000001_valid_next_use_e0 = (((blk3000001_valid_q & (4'd15 ^ ({{3{1'b0}}, blk3000001_r0_c3_selected} << 2))) << 1) | {{3{1'b0}}, blk3000001_r0_admit});
wire [7:0] pipeline_b1_v4096_g0_read_e1_w8s = pipeline_b1_v4096_g0_q;
wire [5:0] pipeline_b1_v4096_g0_read_e1_w6s = pipeline_b1_v4096_g0_q;
wire [7:0] pipeline_b1_v4097_g0_read_e1_w8s = pipeline_b1_v4097_g0_q;
wire [5:0] pipeline_b1_v4098_g0_read_e2_w6u = pipeline_b1_v4098_g0_q;
wire pipeline_b1_v4099_g0_read_e1_w1u = pipeline_b1_v4099_g0_q;
wire pipeline_b1_v4100_g0_read_e1_w1u = pipeline_b1_v4100_g0_q;
wire pipeline_b1_v4101_g0_read_e1_w1u = pipeline_b1_v4101_g0_q;
wire pipeline_b1_v4102_g0_read_e2_w1u = pipeline_b1_v4102_g0_q;
wire pipeline_b1_v4103_g0_read_e2_w1s = pipeline_b1_v4103_g0_q;
wire [7:0] pipeline_b1_v4103_g0_read_e2_w8s = pipeline_b1_v4103_g0_q;
wire [2:0] pipeline_b1_v4104_g0_read_e1_w3u = pipeline_b1_v4104_g0_q;
wire [10:0] pipeline_b1_v4105_g0_read_e2_w11u = pipeline_b1_v4105_g0_q;
wire [8:0] pipeline_b1_v4106_g0_read_e1_w9u = pipeline_b1_v4106_g0_q;
wire [11:0] pipeline_b1_v4107_g0_read_e1_w12u = pipeline_b1_v4107_g0_q;
wire [11:0] pipeline_b1_v4108_g0_read_e1_w12u = pipeline_b1_v4108_g0_q;
wire [11:0] pipeline_b1_v4108_g1_read_e2_w12u = pipeline_b1_v4108_g1_q;
wire [31:0] pipeline_b1_v4109_g0_read_e2_w32s = pipeline_b1_v4109_g0_q;
wire [31:0] pipeline_b1_v4110_g0_read_e1_w32s = pipeline_b1_v4110_g0_q;
wire [4:0] pipeline_b1_v4110_g0_read_e1_w5s = pipeline_b1_v4110_g0_q;
wire [15:0] pipeline_b1_v4110_g0_read_e1_w16s = pipeline_b1_v4110_g0_q;
wire [31:0] pipeline_b1_v4132_g0_read_e1_w32s = pipeline_b1_v4132_g0_q;
wire [31:0] pipeline_b1_v4132_g0_last = pipeline_b1_v4132_g2_q;
wire [31:0] pipeline_b1_v4133_g1_read_e2_w32u = pipeline_b1_v4133_g1_q;
wire [31:0] pipeline_b1_v4133_g0_last = pipeline_b1_v4133_g2_q;
wire [8:0] pipeline_b1_v4134_g0_read_e1_w9u = pipeline_b1_v4134_g0_q;
wire [6:0] pipeline_b1_v4134_g0_read_e1_w7u = pipeline_b1_v4134_g0_q;
wire [31:0] pipeline_b1_v4134_g0_last = pipeline_b1_v4134_g2_q;
wire [11:0] pipeline_b1_v4135_g0_read_e1_w12u = pipeline_b1_v4135_g0_q;
wire [31:0] pipeline_b1_v4135_g0_read_e1_w32u = pipeline_b1_v4135_g0_q;
wire [10:0] pipeline_b1_v4135_g0_read_e1_w11u = pipeline_b1_v4135_g0_q;
wire [15:0] pipeline_b1_v4135_g0_read_e1_w16u = pipeline_b1_v4135_g0_q;
wire [31:0] pipeline_b1_v4135_g0_read_e1_w32s = pipeline_b1_v4135_g0_q;
wire [31:0] pipeline_b1_v4135_g0_last = pipeline_b1_v4135_g2_q;
wire blk3000001_r0_live_next = (blk3000000_r0_c127_active | blk3000001_r0_token_q);
wire stream_capture_b1_c0_p0_take_r0;
wire stream_capture_b1_c0_p0_admission_ready_r0 = (stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0);
wire input_capture_p0_next_owner = ((((blk3000001_r0_preparation_next & stream_pin_endpoint1_available_next) | blk3000000_r0_live) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk3000001_r0_admit)))) ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire [31:0] stream_payload_b1_c3_p1_r0_f0;
wire [31:0] stream_payload_b1_c3_p1_r0_f1;
wire [1:0] stream_reserved_p1_next = ((stream_reserved_p1 + {{1{1'b0}}, blk3000001_r0_admit}) - {{1{1'b0}}, blk3000001_r0_c3_selected});
wire [1:0] endpoint1_reserved = stream_reserved_p1;
wire capture_b1_c1_s100_enable_source_issue = blk3000001_commit[1];
wire capture_b1_c1_s100_enable_source_r0_next = capture_b1_c1_s100_enable_source_r0_next_q;
wire capture_b1_c1_s100_row_read_e2_age1_r0 = capture_b1_c1_s100_enable_source_r0_age0_q;
wire capture_b1_c1_s100_row_read_e3_age2_r0 = capture_b1_c1_s100_enable_source_r0_age1_q;
wire capture_b1_c1_s100_enable_source_allocated = (capture_b1_c1_s100_enable_source_issue ? capture_b1_c1_s100_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s115_enable_source_issue = blk3000001_commit[1];
wire capture_b1_c1_s115_enable_source_r0_next = capture_b1_c1_s115_enable_source_r0_next_q;
wire capture_b1_c1_s115_row_read_e3_age2_r0 = capture_b1_c1_s115_enable_source_r0_age1_q;
wire capture_b1_c1_s115_enable_source_allocated = (capture_b1_c1_s115_enable_source_issue ? capture_b1_c1_s115_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s131_enable_source_issue = blk3000001_commit[1];
wire capture_b1_c1_s131_enable_source_r0_next = capture_b1_c1_s131_enable_source_r0_next_q;
wire capture_b1_c1_s131_row_read_e3_age2_r0 = capture_b1_c1_s131_enable_source_r0_age1_q;
wire capture_b1_c1_s131_enable_source_allocated = (capture_b1_c1_s131_enable_source_issue ? capture_b1_c1_s131_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s132_enable_source_issue = blk3000001_commit[1];
wire capture_b1_c1_s132_enable_source_r0_next = capture_b1_c1_s132_enable_source_r0_next_q;
wire capture_b1_c1_s132_row_read_e3_age2_r0 = capture_b1_c1_s132_enable_source_r0_age1_q;
wire capture_b1_c1_s132_enable_source_allocated = (capture_b1_c1_s132_enable_source_issue ? capture_b1_c1_s132_enable_source_r0_next : 1'd0);
wire [31:0] blk3000001_write_1_0_4135_data = stream_pin_endpoint0_ingress0[31:0];
wire [31:0] blk3000001_write_1_0_4132_data = stream_pin_endpoint0_ingress1[31:0];
wire [31:0] blk3000001_write_1_0_4133_data = stream_pin_endpoint0_ingress2[31:0];
wire [31:0] blk3000001_write_1_0_4134_data = stream_pin_endpoint0_ingress3[31:0];
wire arch_r4132_c0_we = (blk3000001_c3_token_last & blk3000001_r0_c3_selected);
// Stationary architectural register homes (one per
// register x invocation context; never per block).
reg [31:0] arch_r4132;
initial arch_r4132 = 0;
reg [31:0] arch_r4133;
initial arch_r4133 = 0;
reg [31:0] arch_r4134;
initial arch_r4134 = 0;
reg [31:0] arch_r4135;
initial arch_r4135 = 0;

// bank_258 (128 words × 32 bits)
wire bank_258_p0_en;
wire [6:0] bank_258_p0_addr;
wire signed [31:0] bank_258_p0_wdata;
wire bank_258_p1_en;
wire signed [31:0] bank_258_p1_rdata;
wire signed [31:0] bank_258_p1_rdata_native;
sgames_video__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(7), .DEPTH(128), .RAM_STYLE("distributed"), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .FORWARD_PAIRS(1), .FORWARD_WRITERS({32'd0}), .FORWARD_READERS({32'd1}), .FORWARD_SAME_WORD({1'd0}), .FORWARD_NODES(1), .FORWARD_OLDER({32'd1}), .FORWARD_NEWER({32'd0}), .FORWARD_ROOTS({32'd2, 32'd1}), .FORWARD_BALANCED({1'd0})) bank_258 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(bank_258_p0_en),
    .w_addr(bank_258_p0_addr[6:0]),
    .w_data(bank_258_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_258_p1_en),
    .r_addr(direct_out_b3000001_c1_s122_use_e1_exclude_c1_s122[6:0]),
    .r_data(bank_258_p1_rdata), .r_data_native(bank_258_p1_rdata_native)
);

// bank_517 (512 words × 32 bits)
wire [8:0] bank_517_p0_addr = 9'd0;
wire signed [31:0] bank_517_p0_wdata = 32'd0;
wire bank_517_p1_en;
wire signed [31:0] bank_517_p1_rdata;
wire signed [31:0] bank_517_p1_rdata_native;
sgames_video__siderix_ram_sdp #(.WORD_W(32), .ADDR_W(9), .DEPTH(512), .RAM_STYLE("block"), .READ_LATENCY(1), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5555550, 32'h5555550, 32'haabeaa0, 32'haabeaa0, 32'ha03c0a0, 32'ha03c0a0, 32'ha03c0a0, 32'ha03c0a0, 32'hf03c0f0, 32'hf03c0f0, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h28000, 32'h28000, 32'h28000, 32'h428040, 32'h128100, 32'h68400, 32'hff000, 32'h2aaffaaa, 32'h2aaffaaa, 32'hff400, 32'h128100, 32'h428040, 32'h1028040, 32'h28000, 32'h28000, 32'h0, 32'h0, 32'h30000, 32'hfc000, 32'hfc000, 32'h1fd000, 32'h1fd000, 32'h6fe400, 32'h6fe400, 32'h1afe900, 32'h1afe900, 32'h6afea40, 32'h6afea40, 32'h6aaaa40, 32'h5555540, 32'h5555540, 32'h0, 32'h0, 32'h5555540, 32'h5555540, 32'h6aaaa40, 32'h6afea40, 32'h6afea40, 32'h1afe900, 32'h1afe900, 32'h6fe400, 32'h6fe400, 32'h1fd000, 32'h1fd000, 32'hfc000, 32'hfc000, 32'h30000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h554, 32'h5a94, 32'h5aa94, 32'h5aaa94, 32'hfffff94, 32'h3fffff94, 32'hfffff94, 32'h5aaa94, 32'h5aa94, 32'h5a94, 32'h554, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h15500000, 32'h16a50000, 32'h16aa5000, 32'h16aaa500, 32'h16fffff0, 32'h16fffffc, 32'h16fffff0, 32'h16aaa500, 32'h16aa5000, 32'h16a50000, 32'h15500000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1c000000, 32'h1bc00000, 32'h1abc0000, 32'h6abc000, 32'h6abc00, 32'h6abc0, 32'h6abc, 32'h6abc0, 32'h6abc00, 32'h6abc000, 32'h1abc0000, 32'h1bc00000, 32'h1c000000, 32'h0, 32'h0, 32'h14000, 32'h14000, 32'h28000, 32'h28000, 32'h28000, 32'hff000, 32'h16affa94, 32'h16affa94, 32'hff000, 32'h28000, 32'h28000, 32'h28000, 32'h14000, 32'h14000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h28000, 32'hbe000, 32'hbe000, 32'h28000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h44400, 32'h1133100, 32'h4cccc40, 32'h3300310, 32'h4c000c4, 32'h13000030, 32'hc0000c4, 32'h13000030, 32'hc0000c4, 32'h13000310, 32'h4c00cc0, 32'h1333310, 32'h4cc440, 32'h111000, 32'h0, 32'h0, 32'h44000, 32'h111100, 32'h488840, 32'h1222210, 32'h48ff880, 32'h123ffe10, 32'h4bffc84, 32'h123ffe10, 32'h4bffc84, 32'h22ff210, 32'h4888840, 32'h1222100, 32'h444400, 32'h11000, 32'h0, 32'h0, 32'h0, 32'h0, 32'hf003c00, 32'hf003c00, 32'h55555554, 32'haaaaaaa8, 32'hfffffffc, 32'hfffffffc, 32'haaaaaaa8, 32'h55555554, 32'haaaa0000, 32'hffff0000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h3c00f0, 32'h3c00f0, 32'h15555555, 32'h2aaaaaaa, 32'h3fffffff, 32'h3fffffff, 32'h2aaaaaaa, 32'h15555555, 32'haaaa, 32'hffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h0, 32'h0, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h0, 32'hbe000, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'hbe000, 32'h3c3c00, 32'h157d7d54, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaffaa4, 32'h2affa80, 32'h2affa80, 32'h2affa80, 32'hf00f00, 32'hf3cf00, 32'hf3cf00, 32'h3c000, 32'h3c000, 32'h3c000, 32'h0, 32'hebe900, 32'hebe900, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hebe900, 32'hebe900, 32'h0, 32'h0, 32'h55555550, 32'h55555550, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hfffffff0, 32'hfffffff0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'hffffffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5555555, 32'h5555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hfffffff, 32'hfffffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55000, 32'h555500, 32'h5aa500, 32'h16aa940, 32'h16aa940, 32'h16aa940, 32'h16aa940, 32'h5aa500, 32'h555500, 32'h55000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55000, 32'h555500, 32'h16aa940, 32'h5aaaa50, 32'h6aaaa90, 32'h16aaaa94, 32'h16beaa94, 32'h16ffaa94, 32'h17ffea94, 32'h7ffea90, 32'h5ffaa50, 32'h17ea940, 32'h555500, 32'h55000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0})) bank_517 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .w_en(1'd0),
    .w_addr(bank_517_p0_addr[8:0]),
    .w_data(bank_517_p0_wdata[31:0]),
    .w_be(1'd1),
    .r_en(bank_517_p1_en),
    .r_addr(pipeline_b1_v4106_g0_read_e1_w9u[8:0]),
    .r_data(bank_517_p1_rdata), .r_data_native(bank_517_p1_rdata_native)
);

// bank_520 (2048 words × 6 bits)
wire bank_520_p0_en;
wire [10:0] bank_520_p0_addr;
wire signed [5:0] bank_520_p0_wdata = 6'd0;
wire signed [5:0] bank_520_p0_rdata;
wire bank_520_p1_en;
wire bank_520_p1_we;
wire [10:0] bank_520_p1_addr;
wire signed [5:0] bank_520_p1_wdata;
wire signed [5:0] bank_520_p1_rdata;
sgames_video__siderix_bram_tdp #(.WORD_W(6), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(6), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_520 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_520_p0_en),
    .p0_we(bank520_reset_p0_en),
    .p0_addr(bank_520_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_520_p0_wdata[5:0]),
    .p0_rdata(bank_520_p0_rdata),
    .p1_en(bank_520_p1_en),
    .p1_we(bank_520_p1_we),
    .p1_addr(bank_520_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_520_p1_wdata[5:0]),
    .p1_rdata(bank_520_p1_rdata)
);

// bank_524 (2048 words × 6 bits)
wire bank_524_p0_en;
wire [10:0] bank_524_p0_addr;
wire signed [5:0] bank_524_p0_wdata = 6'd0;
wire signed [5:0] bank_524_p0_rdata;
wire bank_524_p1_en;
wire bank_524_p1_we;
wire [10:0] bank_524_p1_addr;
wire signed [5:0] bank_524_p1_wdata;
wire signed [5:0] bank_524_p1_rdata;
sgames_video__siderix_bram_tdp #(.WORD_W(6), .ADDR_W(11), .DEPTH(2048), .READ_LATENCY(1), .USE_XPM(1), .WRITE_GRANULE_W(6), .CLEAR_ON_RESET(0), .INIT_ENABLE(0), .WRITE_MODE_A("read_first"), .WRITE_MODE_B("read_first")) bank_524 (
    .clk(clk),
    .reset(!scope_reset_n_q),
    .p0_en(bank_524_p0_en),
    .p0_we(bank524_reset_p0_en),
    .p0_addr(bank_524_p0_addr[10:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_524_p0_wdata[5:0]),
    .p0_rdata(bank_524_p0_rdata),
    .p1_en(bank_524_p1_en),
    .p1_we(bank_524_p1_we),
    .p1_addr(bank_524_p1_addr[10:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_524_p1_wdata[5:0]),
    .p1_rdata(bank_524_p1_rdata)
);

// Registered-read memory load pipeline
wire signed [7:0] mem_ld_k520_p0_w8s = {{2{bank_520_p0_rdata[5]}}, bank_520_p0_rdata};
wire signed [7:0] mem_ld_k524_p0_w8s = {{2{bank_524_p0_rdata[5]}}, bank_524_p0_rdata};

// Producer-qualified local completion-value registers
reg lreg_b3000001_c1_s18_18;
reg lreg_b3000001_c1_s24_24;
reg lreg_b3000001_c1_s28_28;
reg lreg_b3000001_c1_s33_33;
reg lreg_b3000001_c1_s39_39;
reg [11:0] lreg_b3000001_c1_s49_49;
reg lreg_b3000001_c1_s52_52;
reg [3:0] lreg_b3000001_c1_s71_71;
reg lreg_b3000001_c1_s90_90;
reg lreg_b3000001_c1_s92_92;
reg lreg_b3000001_c1_s99_99;
reg lreg_b3000001_c1_s100_100 [0:1];
reg [10:0] lreg_b3000001_c1_s101_101;
reg [10:0] lreg_b3000001_c1_s109_109;
reg lreg_b3000001_c1_s115_115 [0:1];
// Packed logical bits, high-to-low:
//   [7:0]
reg [7:0] lreg_b3000001_c1_s118_118;
reg [6:0] lreg_b3000001_c1_s124_124;
reg [31:0] lreg_b3000001_c1_s131_131 [0:1];
reg [31:0] lreg_b3000001_c1_s132_132 [0:1];
reg lreg_b3000001_c2_s38_38;
reg lreg_b3000001_c2_s41_41;
reg lreg_b3000001_c2_s44_44;
reg lreg_b3000001_c2_s47_47;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint0_field1 = stream_pin_endpoint0_ingress1;
assign stream_pin_endpoint0_field2 = stream_pin_endpoint0_ingress2;
assign stream_pin_endpoint0_field3 = stream_pin_endpoint0_ingress3;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = blk3000001_r0_preparation;
assign stream_pin_endpoint1_enqueue = blk3000001_r0_c3_selected;
assign stream_pin_endpoint1_release = 2'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_reserved_next = stream_reserved_p1_next;
assign stream_pin_endpoint1_quota_next = blk3000001_r0_preparation_next;
assign stream_pin_endpoint1_field0 = stream_payload_b1_c3_p1_r0_f0;
assign stream_pin_endpoint1_field1 = stream_payload_b1_c3_p1_r0_f1;
assign stream_pin_endpoint1_field2 = direct_out_b3000001_c3_s15_use_e3_exclude_c3_s15;
assign blk3000001_r0_preparation = (blk3000001_r0_live & blk3000001_r0_pending_q);
assign blk3000001_r0_admit = (((blk3000001_r0_live & blk3000001_r0_pending_q) & stream_pin_endpoint1_available) & stream_capture_b1_c0_p0_admission_ready_r0);
assign blk3000001_r0_preparation_next = (blk3000001_r0_live_next & (blk3000000_r0_c127_active ? 1'd1 : blk3000001_r0_pending_q));
assign direct_out_b3000001_c1_s0_use_e1_exclude_c1_s0 = (pipeline_b1_v4110_g0_read_e1_w32s >> 31);
wire [6:0] direct_out_b3000001_c1_s3_use_e1_exclude_c1_s3 = (pipeline_b1_v4097_g0_read_e1_w8s >> 1);
assign direct_out_b3000001_c1_s4_use_e1_exclude_c1_s4 = ($signed(pipeline_b1_v4110_g0_read_e1_w32s) < $signed(32'd0));
assign direct_out_b3000001_c1_s5_use_e1_exclude_c1_s5 = (direct_out_b3000001_c1_s1_use_e1_exclude_c1_s1 ? pipeline_b1_v4097_g0_read_e1_w8s : {{1{1'b0}}, direct_out_b3000001_c1_s3_use_e1_exclude_c1_s3});
assign direct_out_b3000001_c1_s7_use_e1_exclude_c1_s7 = (pipeline_b1_v4110_g0_read_e1_w32s >> 9);
assign direct_out_b3000001_c1_s19_use_e1_exclude_c1_s19 = (!($unsigned({{20{1'b0}}, pipeline_b1_v4107_g0_read_e1_w12u}) < $unsigned({{21{1'b0}}, direct_out_b3000001_c1_s10_use_e1_exclude_c1_s10})));
assign direct_out_b3000001_c1_s21_use_e1_exclude_c1_s21 = (|{{27{1'b0}}, pipeline_b1_v4110_g0_read_e1_w5s});
assign direct_out_b3000001_c1_s26_use_e1_exclude_c1_s26 = ($unsigned({{20{1'b0}}, pipeline_b1_v4107_g0_read_e1_w12u}) < $unsigned({{20{1'b0}}, direct_out_b3000001_c1_s20_use_e1_exclude_c1_s20}));
assign direct_out_b3000001_c1_s34_use_e1_exclude_c1_s34 = (!pipeline_b1_v4100_g0_read_e1_w1u);
assign direct_out_b3000001_c1_s35_use_e1_exclude_c1_s35 = (!pipeline_b1_v4101_g0_read_e1_w1u);
assign direct_out_b3000001_c1_s37_use_e1_exclude_c1_s37 = ($unsigned({{24{(($signed(pipeline_b1_v4097_g0_read_e1_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4097_g0_read_e1_w8s}) == $unsigned({{27{1'b0}}, direct_out_b3000001_c1_s30_use_e1_exclude_c1_s30}));
assign direct_out_b3000001_c1_s38_use_e1_exclude_c1_s38 = ($unsigned({{29{1'b0}}, pipeline_b1_v4104_g0_read_e1_w3u}) == $unsigned(32'd2));
assign direct_out_b3000001_c1_s39_use_e1_exclude_c1_s39 = ($unsigned({{29{1'b0}}, pipeline_b1_v4104_g0_read_e1_w3u}) == $unsigned(32'd4));
assign direct_out_b3000001_c1_s41_use_e1_exclude_c1_s41 = (!(|{{29{1'b0}}, pipeline_b1_v4104_g0_read_e1_w3u}));
assign direct_out_b3000001_c1_s42_use_e1_exclude_c1_s42 = (|{{24{(($signed(pipeline_b1_v4096_g0_read_e1_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4096_g0_read_e1_w8s});
assign direct_out_b3000001_c1_s43_use_e1_exclude_c1_s43 = (pipeline_b1_v4110_g0_read_e1_w32s >> 20);
wire [11:0] direct_out_b3000001_c1_s49_use_e1_exclude_c1_s49 = ({{1{1'b0}}, direct_out_b3000001_c1_s45_use_e1_exclude_c1_s45} + {{4{1'b0}}, pipeline_b1_v4097_g0_read_e1_w8s});
assign direct_out_b3000001_c1_s51_use_e1_exclude_c1_s51 = ($unsigned({{29{1'b0}}, pipeline_b1_v4104_g0_read_e1_w3u}) == $unsigned(32'd1));
assign direct_out_b3000001_c1_s52_use_e1_exclude_c1_s52 = ($unsigned({{29{1'b0}}, pipeline_b1_v4104_g0_read_e1_w3u}) == $unsigned(32'd3));
assign direct_out_b3000001_c1_s53_use_e1_exclude_c1_s53 = (pipeline_b1_v4104_g0_read_e1_w3u + 3'd4);
assign direct_out_b3000001_c1_s57_use_e1_exclude_c1_s57 = ({{4{1'b0}}, pipeline_b1_v4107_g0_read_e1_w12u} - {{5{1'b0}}, direct_out_b3000001_c1_s9_use_e1_exclude_c1_s9});
assign direct_out_b3000001_c1_s67_use_e1_exclude_c1_s67 = (pipeline_b1_v4096_g0_read_e1_w8s - {{7{1'b0}}, direct_out_b3000001_c1_s61_use_e1_exclude_c1_s61});
assign direct_out_b3000001_c1_s68_use_e1_exclude_c1_s68 = (pipeline_b1_v4097_g0_read_e1_w8s + {{7{1'b0}}, direct_out_b3000001_c1_s62_use_e1_exclude_c1_s62});
assign direct_out_b3000001_c1_s69_use_e1_exclude_c1_s69 = (pipeline_b1_v4110_g0_read_e1_w32s >> 5);
assign direct_out_b3000001_c1_s73_use_e1_exclude_c1_s73 = pipeline_b1_v4110_g0_read_e1_w16s[4:0];
wire [8:0] direct_out_b3000001_c1_s76_use_e1_exclude_c1_s76 = (direct_out_b3000001_c1_s65_use_e1_exclude_c1_s65 ? direct_out_b3000001_c1_s75_use_e1_exclude_c1_s75 : pipeline_b1_v4106_g0_read_e1_w9u);
wire direct_out_b3000001_c1_s83_use_e1_exclude_c1_s83 = ($unsigned(32'd1919) < $unsigned({{20{1'b0}}, pipeline_b1_v4135_g0_read_e1_w12u}));
assign direct_out_b3000001_c1_s84_use_e1_exclude_c1_s84 = (pipeline_b1_v4135_g0_read_e1_w32u >> 12);
assign direct_out_b3000001_c1_s87_use_e1_exclude_c1_s87 = (pipeline_b1_v4099_g0_read_e1_w1u | direct_out_b3000001_c1_s83_use_e1_exclude_c1_s83);
assign direct_out_b3000001_c1_s89_use_e1_exclude_c1_s89 = (pipeline_b1_v4100_g0_read_e1_w1u & direct_out_b3000001_c1_s88_use_e1_exclude_c1_s88);
wire direct_out_b3000001_c1_s90_use_e1_exclude_c1_s90 = (pipeline_b1_v4101_g0_read_e1_w1u & direct_out_b3000001_c1_s89_use_e1_exclude_c1_s89);
assign direct_out_b3000001_c1_s94_use_e1_exclude_c1_s94 = (!(|{{20{1'b0}}, pipeline_b1_v4135_g0_read_e1_w12u}));
assign direct_out_b3000001_c1_s105_use_e1_exclude_c1_s105 = (pipeline_b1_v4134_g0_read_e1_w9u & 9'd256);
assign direct_out_b3000001_c1_s107_use_e1_exclude_c1_s107 = (direct_out_b3000001_c1_s88_use_e1_exclude_c1_s88 ? {{4{1'b0}}, pipeline_b1_v4108_g0_read_e1_w12u} : pipeline_b1_v4135_g0_read_e1_w16u);
assign direct_out_b3000001_c1_s110_use_e1_exclude_c1_s110 = ($unsigned({{20{1'b0}}, pipeline_b1_v4135_g0_read_e1_w12u}) == $unsigned(32'd2199));
wire [11:0] direct_out_b3000001_c1_s118_use_e1_exclude_c1_s118 = (direct_out_b3000001_c1_s104_use_e1_exclude_c1_s104 ? direct_out_b3000001_c1_s111_use_e1_exclude_c1_s111 : pipeline_b1_v4107_g0_read_e1_w12u);
wire [11:0] direct_out_b3000001_c1_s119_use_e1_exclude_c1_s119 = pipeline_b1_v4135_g0_read_e1_w16u[11:0];
assign direct_out_b3000001_c1_s120_use_e1_exclude_c1_s120 = (pipeline_b1_v4135_g0_read_e1_w32u >> 20);
assign direct_out_b3000001_c1_s122_use_e1_exclude_c1_s122 = (direct_out_b3000001_c1_s121_use_e1_exclude_c1_s121 | {{1{1'b0}}, pipeline_b1_v4096_g0_read_e1_w6s});
wire [6:0] direct_out_b3000001_c1_s124_use_e1_exclude_c1_s124 = (direct_out_b3000001_c1_s114_use_e1_exclude_c1_s114 ? 7'd63 : pipeline_b1_v4134_g0_read_e1_w7u);
assign direct_out_b3000001_c1_s125_use_e1_exclude_c1_s125 = (pipeline_b1_v4135_g0_read_e1_w32u >> 23);
wire direct_out_b3000001_c1_s127_use_e1_exclude_c1_s127 = (pipeline_b1_v4099_g0_read_e1_w1u | direct_out_b3000001_c1_s116_use_e1_exclude_c1_s116);
wire [31:0] direct_out_b3000001_c1_s130_use_e1_exclude_c1_s130 = (direct_out_b3000001_c1_s51_use_e1_exclude_c1_s51 ? bank_258_p1_rdata : pipeline_b1_v4110_g0_read_e1_w32s);
wire [29:0] direct_out_b3000001_c2_s0_use_e2_exclude_c2_s0 = (pipeline_b1_v4109_g0_read_e2_w32s >> 2);
assign direct_out_b3000001_c2_s1_use_e2_exclude_c2_s1 = (lreg_b3000001_c1_s18_18 ? {{2{1'b0}}, direct_out_b3000001_c2_s0_use_e2_exclude_c2_s0} : pipeline_b1_v4109_g0_read_e2_w32s);
wire direct_out_b3000001_c2_s3_use_e2_exclude_c2_s3 = (!pipeline_b1_v4102_g0_read_e2_w1u);
assign direct_out_b3000001_c2_s5_use_e2_exclude_c2_s5 = (lreg_b3000001_c1_s24_24 ? {{4{1'b0}}, direct_out_b3000001_c2_s2_use_e2_exclude_c2_s2} : direct_out_b3000001_c2_s1_use_e2_exclude_c2_s1);
assign direct_out_b3000001_c2_s6_use_e2_exclude_c2_s6 = (!pipeline_b1_v4103_g0_read_e2_w1s);
assign direct_out_b3000001_c2_s8_use_e2_exclude_c2_s8 = (lreg_b3000001_c1_s28_28 ? {{8{1'b0}}, direct_out_b3000001_c2_s7_use_e2_exclude_c2_s7} : direct_out_b3000001_c2_s5_use_e2_exclude_c2_s5);
assign direct_out_b3000001_c2_s10_use_e2_exclude_c2_s10 = (lreg_b3000001_c1_s33_33 ? {{16{1'b0}}, direct_out_b3000001_c2_s9_use_e2_exclude_c2_s9} : direct_out_b3000001_c2_s8_use_e2_exclude_c2_s8);
assign direct_out_b3000001_c2_s13_use_e2_exclude_c2_s13 = lreg_b3000001_c1_s49_49;
wire [10:0] direct_out_b3000001_c2_s16_use_e2_exclude_c2_s16 = (pipeline_b1_v4103_g0_read_e2_w1s ? pipeline_b1_v4105_g0_read_e2_w11u : 11'd2047);
assign direct_out_b3000001_c2_s17_use_e2_exclude_c2_s17 = (lreg_b3000001_c1_s39_39 & direct_out_b3000001_c2_s12_use_e2_exclude_c2_s12);
wire [5:0] direct_out_b3000001_c2_s23_use_e2_exclude_c2_s23 = (direct_out_b3000001_c2_s22_use_e2_exclude_c2_s22 | {{2{1'b0}}, lreg_b3000001_c1_s71_71});
wire [10:0] direct_out_b3000001_c2_s24_use_e2_exclude_c2_s24 = (direct_out_b3000001_c2_s19_use_e2_exclude_c2_s19 ? lreg_b3000001_c1_s49_49[10:0] : pipeline_b1_v4105_g0_read_e2_w11u);
wire [5:0] direct_out_b3000001_c2_s25_use_e2_exclude_c2_s25 = (direct_out_b3000001_c2_s19_use_e2_exclude_c2_s19 ? direct_out_b3000001_c2_s23_use_e2_exclude_c2_s23 : pipeline_b1_v4098_g0_read_e2_w6u);
wire [31:0] direct_out_b3000001_c2_s26_use_e2_exclude_c2_s26 = (lreg_b3000001_c1_s52_52 ? bank_517_p1_rdata : pipeline_b1_v4109_g0_read_e2_w32s);
wire [10:0] direct_out_b3000001_c2_s29_use_e2_exclude_c2_s29 = pipeline_b1_v4108_g1_read_e2_w12u[10:0];
assign direct_out_b3000001_c2_s32_use_e2_exclude_c2_s32 = (direct_out_b3000001_c2_s3_use_e2_exclude_c2_s3 & lreg_b3000001_c1_s90_90);
assign direct_out_b3000001_c2_s33_use_e2_exclude_c2_s33 = (pipeline_b1_v4102_g0_read_e2_w1u & lreg_b3000001_c1_s90_90);
assign direct_out_b3000001_c2_s34_use_e2_exclude_c2_s34 = (lreg_b3000001_c1_s92_92 | direct_out_b3000001_c2_s32_use_e2_exclude_c2_s32);
assign direct_out_b3000001_c2_s37_use_e2_exclude_c2_s37 = (pipeline_b1_v4103_g0_read_e2_w1s & direct_out_b3000001_c2_s33_use_e2_exclude_c2_s33);
assign direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38 = (direct_out_b3000001_c2_s3_use_e2_exclude_c2_s3 & lreg_b3000001_c1_s99_99);
assign direct_out_b3000001_c2_s39_use_e3_exclude_c2_s39 = (lreg_b3000001_c2_s38_38 ? mem_ld_k520_p0_w8s[5:0] : 6'd0);
wire direct_out_b3000001_c2_s40_use_e2_exclude_c2_s40 = (lreg_b3000001_c1_s99_99 | lreg_b3000001_c1_s100_100[capture_b1_c1_s100_row_read_e2_age1_r0]);
assign direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41 = (pipeline_b1_v4102_g0_read_e2_w1u & lreg_b3000001_c1_s99_99);
assign direct_out_b3000001_c2_s42_use_e3_exclude_c2_s42 = (lreg_b3000001_c2_s41_41 ? mem_ld_k520_p0_w8s[5:0] : 6'd0);
assign direct_out_b3000001_c2_s43_use_e3_exclude_c2_s43 = (lreg_b3000001_c1_s100_100[capture_b1_c1_s100_row_read_e3_age2_r0] ? mem_ld_k520_p0_w8s[5:0] : 6'd0);
assign direct_out_b3000001_c2_s45_use_e3_exclude_c2_s45 = (lreg_b3000001_c2_s44_44 ? mem_ld_k520_p0_w8s[5:0] : 6'd0);
assign direct_out_b3000001_c2_s46_use_e2_exclude_c2_s46 = (pipeline_b1_v4102_g0_read_e2_w1u & direct_out_b3000001_c2_s40_use_e2_exclude_c2_s40);
assign direct_out_b3000001_c2_s49_use_e2_exclude_c2_s49 = (pipeline_b1_v4103_g0_read_e2_w1s & direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41);
assign direct_out_b3000001_c2_s51_use_e2_exclude_c2_s51 = (direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44 ? lreg_b3000001_c1_s109_109 : direct_out_b3000001_c2_s16_use_e2_exclude_c2_s16);
wire [7:0] direct_out_b3000001_c2_s52_use_e2_exclude_c2_s52 = lreg_b3000001_c1_s118_118;
wire [7:0] store_b1_c2_s56_payload_use_e2 = {{{26{1'b0}}, pipeline_b1_v4098_g0_read_e2_w6u}};
wire [7:0] store_b1_c2_s58_payload_use_e2 = {{{26{1'b0}}, pipeline_b1_v4098_g0_read_e2_w6u}};
wire [7:0] store_b1_c2_s60_payload_use_e2 = {{{26{1'b0}}, pipeline_b1_v4098_g0_read_e2_w6u}};
wire [7:0] store_b1_c2_s62_payload_use_e2 = {{{26{1'b0}}, pipeline_b1_v4098_g0_read_e2_w6u}};
assign direct_out_b3000001_c2_s63_use_e2_exclude_c2_s63 = (direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44 ? 6'd0 : pipeline_b1_v4098_g0_read_e2_w6u);
wire [7:0] direct_out_b3000001_c2_s67_use_e2_exclude_c2_s67 = (direct_out_b3000001_c2_s19_use_e2_exclude_c2_s19 ? direct_out_b3000001_c2_s52_use_e2_exclude_c2_s52 : pipeline_b1_v4103_g0_read_e2_w8s);
wire [5:0] direct_out_b3000001_c3_s8_use_e3_exclude_c3_s8 = (lreg_b3000001_c2_s41_41 ? direct_out_b3000001_c3_s3_use_e3_exclude_c3_s3 : direct_out_b3000001_c3_s5_use_e3_exclude_c3_s5);
wire [5:0] direct_out_b3000001_c3_s9_use_e3_exclude_c3_s9 = (lreg_b3000001_c2_s38_38 ? direct_out_b3000001_c3_s1_use_e3_exclude_c3_s1 : direct_out_b3000001_c3_s7_use_e3_exclude_c3_s7);
assign direct_out_b3000001_c3_s10_use_e3_exclude_c3_s10 = {{2{mem_ld_k524_p0_w8s[5]}}, mem_ld_k524_p0_w8s[5:0]};
wire [5:0] direct_out_b3000001_c3_s12_use_e3_exclude_c3_s12 = (lreg_b3000001_c2_s47_47 ? direct_out_b3000001_c3_s9_use_e3_exclude_c3_s9 : direct_out_b3000001_c3_s8_use_e3_exclude_c3_s8);
assign direct_out_b3000001_c3_s13_use_e3_exclude_c3_s13 = (lreg_b3000001_c1_s115_115[capture_b1_c1_s115_row_read_e3_age2_r0] ? direct_out_b3000001_c3_s12_use_e3_exclude_c3_s12 : direct_out_b3000001_c3_s11_use_e3_exclude_c3_s11);
assign stream_capture_b1_c0_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
assign stream_payload_b1_c3_p1_r0_f0 = lreg_b3000001_c1_s131_131[capture_b1_c1_s131_row_read_e3_age2_r0];
assign stream_payload_b1_c3_p1_r0_f1 = lreg_b3000001_c1_s132_132[capture_b1_c1_s132_row_read_e3_age2_r0];
always @(posedge clk) begin
    if (!rst_n) scope_reset_n_q <= 1'd0;
    else scope_reset_n_q <= rst_n;
    if (!scope_reset_n_q) bank520_reset_ready_q <= 1'd0;
    else bank520_reset_ready_q <= (bank520_reset_ready_q | ($unsigned(bank520_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank520_reset_cycle_q <= 11'd0;
    else bank520_reset_cycle_q <= (bank520_reset_ready_q ? bank520_reset_cycle_q : (bank520_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) bank524_reset_ready_q <= 1'd0;
    else bank524_reset_ready_q <= (bank524_reset_ready_q | ($unsigned(bank524_reset_cycle_q) == $unsigned(11'd1023)));
    if (!scope_reset_n_q) bank524_reset_cycle_q <= 11'd0;
    else bank524_reset_cycle_q <= (bank524_reset_ready_q ? bank524_reset_cycle_q : (bank524_reset_cycle_q + 11'd1));
    if (!scope_reset_n_q) blk3000001_admission_first_q <= 1'd1;
    else blk3000001_admission_first_q <= (blk3000001_r0_admit ? 1'd0 : blk3000001_admission_first_q);
    if (!scope_reset_n_q) blk3000001_token_first_s0 <= 1'd0;
    else blk3000001_token_first_s0 <= blk3000001_admission_first;
    if (!scope_reset_n_q) blk3000001_token_first_s1 <= 1'd0;
    else blk3000001_token_first_s1 <= blk3000001_token_first_s0;
    if (!scope_reset_n_q) blk3000001_token_first_s2 <= 1'd0;
    else blk3000001_token_first_s2 <= blk3000001_token_first_s1;
    if (!scope_reset_n_q) blk3000001_token_first_s3 <= 1'd0;
    else blk3000001_token_first_s3 <= blk3000001_token_first_s2;
    if (!scope_reset_n_q) blk3000001_token_last_token_s0 <= 1'd0;
    else blk3000001_token_last_token_s0 <= 1'd0;
    if (!scope_reset_n_q) blk3000001_token_last_token_s1 <= 1'd0;
    else blk3000001_token_last_token_s1 <= blk3000001_token_last_token_s0;
    if (!scope_reset_n_q) blk3000001_token_last_token_s2 <= 1'd0;
    else blk3000001_token_last_token_s2 <= blk3000001_token_last_token_s1;
    if (!scope_reset_n_q) blk3000001_token_last_token_s3 <= 1'd0;
    else blk3000001_token_last_token_s3 <= blk3000001_token_last_token_s2;
    if (!scope_reset_n_q) blk3000001_r0_pending_q <= 1'd1;
    else blk3000001_r0_pending_q <= (blk3000000_r0_c127_active ? 1'd1 : blk3000001_r0_pending_q);
    if (!scope_reset_n_q) pipeline_b1_v4108_g1_q <= 12'd0;
    else pipeline_b1_v4108_g1_q <= (blk3000001_r0_c2_selected ? pipeline_b1_v4108_g0_q : pipeline_b1_v4108_g1_q);
    pipeline_b1_v4132_g1_q <= (blk3000001_r0_c1_selected ? pipeline_b1_v4132_g0_q : pipeline_b1_v4132_g1_q);
    pipeline_b1_v4132_g2_q <= (blk3000001_r0_c2_selected ? pipeline_b1_v4132_g1_q : pipeline_b1_v4132_g2_q);
    pipeline_b1_v4133_g1_q <= (blk3000001_r0_c1_selected ? pipeline_b1_v4133_g0_q : pipeline_b1_v4133_g1_q);
    pipeline_b1_v4133_g2_q <= (blk3000001_r0_c2_selected ? pipeline_b1_v4133_g1_q : pipeline_b1_v4133_g2_q);
    pipeline_b1_v4134_g1_q <= (blk3000001_r0_c1_selected ? pipeline_b1_v4134_g0_q : pipeline_b1_v4134_g1_q);
    pipeline_b1_v4134_g2_q <= (blk3000001_r0_c2_selected ? pipeline_b1_v4134_g1_q : pipeline_b1_v4134_g2_q);
    pipeline_b1_v4135_g1_q <= (blk3000001_r0_c1_selected ? pipeline_b1_v4135_g0_q : pipeline_b1_v4135_g1_q);
    pipeline_b1_v4135_g2_q <= (blk3000001_r0_c2_selected ? pipeline_b1_v4135_g1_q : pipeline_b1_v4135_g2_q);
    if (!scope_reset_n_q) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!scope_reset_n_q) blk3000000_r0_token_q <= 1'd0;
    else blk3000000_r0_token_q <= ((blk3000000_r0_token_q & (!blk3000000_r0_c127_active)) | (control_pin_launch_level & (!launch_seen_q)));
    if (!scope_reset_n_q) blk3000001_r0_token_q <= 1'd0;
    else blk3000001_r0_token_q <= (blk3000000_r0_c127_active | blk3000001_r0_token_q);
    if (!scope_reset_n_q) blk3000001_valid_q <= 4'd0;
    else blk3000001_valid_q <= blk3000001_valid_next_use_e0;
    if (!scope_reset_n_q) stream_capture_b1_c0_p0_full_r0 <= 1'd0;
    else stream_capture_b1_c0_p0_full_r0 <= ((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk3000001_r0_admit));
    if (!scope_reset_n_q) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!scope_reset_n_q) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= (((blk3000001_r0_preparation_next & stream_pin_endpoint1_available_next) | blk3000000_r0_live) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk3000001_r0_admit))));
    if (!scope_reset_n_q) stream_reserved_p1 <= 2'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!scope_reset_n_q) scalar_stage_r0 <= 7'd0;
    else scalar_stage_r0 <= (blk3000000_r0_c127_active ? 7'd0 : ((blk3000000_r0_live & (blk3000000_r0_live & (!blk3000000_r0_c127_active))) ? (scalar_stage_r0 + 7'd1) : scalar_stage_r0));
    if (!scope_reset_n_q) capture_b1_c1_s100_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s100_enable_source_r0_next_q <= (capture_b1_c1_s100_enable_source_issue ? (($unsigned(capture_b1_c1_s100_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s100_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s100_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b1_c1_s100_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s100_enable_source_r0_age0_q <= capture_b1_c1_s100_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b1_c1_s100_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s100_enable_source_r0_age1_q <= capture_b1_c1_s100_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b1_c1_s115_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s115_enable_source_r0_next_q <= (capture_b1_c1_s115_enable_source_issue ? (($unsigned(capture_b1_c1_s115_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s115_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s115_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b1_c1_s115_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s115_enable_source_r0_age0_q <= capture_b1_c1_s115_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b1_c1_s115_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s115_enable_source_r0_age1_q <= capture_b1_c1_s115_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b1_c1_s131_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s131_enable_source_r0_next_q <= (capture_b1_c1_s131_enable_source_issue ? (($unsigned(capture_b1_c1_s131_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s131_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s131_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b1_c1_s131_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s131_enable_source_r0_age0_q <= capture_b1_c1_s131_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b1_c1_s131_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s131_enable_source_r0_age1_q <= capture_b1_c1_s131_enable_source_r0_age0_q;
    if (!scope_reset_n_q) capture_b1_c1_s132_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s132_enable_source_r0_next_q <= (capture_b1_c1_s132_enable_source_issue ? (($unsigned(capture_b1_c1_s132_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s132_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s132_enable_source_r0_next_q);
    if (!scope_reset_n_q) capture_b1_c1_s132_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s132_enable_source_r0_age0_q <= capture_b1_c1_s132_enable_source_r0_next;
    if (!scope_reset_n_q) capture_b1_c1_s132_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s132_enable_source_r0_age1_q <= capture_b1_c1_s132_enable_source_r0_age0_q;
    if (!scope_reset_n_q) pipeline_b1_v4096_g0_q <= 8'd0;
    else pipeline_b1_v4096_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s129_use_e1_exclude_c1_s129 : pipeline_b1_v4096_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4097_g0_q <= 8'd0;
    else pipeline_b1_v4097_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s77_use_e1_exclude_c1_s77 : pipeline_b1_v4097_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4098_g0_q <= 6'd0;
    else pipeline_b1_v4098_g0_q <= (blk3000001_r0_c2_selected ? direct_out_b3000001_c2_s25_use_e2_exclude_c2_s25 : pipeline_b1_v4098_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4099_g0_q <= 1'd0;
    else pipeline_b1_v4099_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s127_use_e1_exclude_c1_s127 : pipeline_b1_v4099_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4100_g0_q <= 1'd0;
    else pipeline_b1_v4100_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s126_use_e1_exclude_c1_s126 : pipeline_b1_v4100_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4101_g0_q <= 1'd0;
    else pipeline_b1_v4101_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s115_use_e1_exclude_c1_s115 : pipeline_b1_v4101_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4102_g0_q <= 1'd0;
    else pipeline_b1_v4102_g0_q <= (blk3000001_r0_c2_selected ? direct_out_b3000001_c2_s19_use_e2_exclude_c2_s19 : pipeline_b1_v4102_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4103_g0_q <= 8'd0;
    else pipeline_b1_v4103_g0_q <= (blk3000001_r0_c2_selected ? direct_out_b3000001_c2_s67_use_e2_exclude_c2_s67 : pipeline_b1_v4103_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4104_g0_q <= 3'd0;
    else pipeline_b1_v4104_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s128_use_e1_exclude_c1_s128 : pipeline_b1_v4104_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4105_g0_q <= 11'd0;
    else pipeline_b1_v4105_g0_q <= (blk3000001_r0_c2_selected ? direct_out_b3000001_c2_s24_use_e2_exclude_c2_s24 : pipeline_b1_v4105_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4106_g0_q <= 9'd0;
    else pipeline_b1_v4106_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s76_use_e1_exclude_c1_s76 : pipeline_b1_v4106_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4107_g0_q <= 12'd0;
    else pipeline_b1_v4107_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s118_use_e1_exclude_c1_s118 : pipeline_b1_v4107_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4108_g0_q <= 12'd0;
    else pipeline_b1_v4108_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s119_use_e1_exclude_c1_s119 : pipeline_b1_v4108_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4109_g0_q <= 32'd0;
    else pipeline_b1_v4109_g0_q <= (blk3000001_r0_c2_selected ? direct_out_b3000001_c2_s26_use_e2_exclude_c2_s26 : pipeline_b1_v4109_g0_q);
    if (!scope_reset_n_q) pipeline_b1_v4110_g0_q <= 32'd0;
    else pipeline_b1_v4110_g0_q <= (blk3000001_r0_c1_selected ? direct_out_b3000001_c1_s130_use_e1_exclude_c1_s130 : pipeline_b1_v4110_g0_q);
    pipeline_b1_v4132_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk3000001_write_1_0_4132_data : pipeline_b1_v4132_g0_q);
    pipeline_b1_v4133_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk3000001_write_1_0_4133_data : pipeline_b1_v4133_g0_q);
    pipeline_b1_v4134_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk3000001_write_1_0_4134_data : pipeline_b1_v4134_g0_q);
    pipeline_b1_v4135_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk3000001_write_1_0_4135_data : pipeline_b1_v4135_g0_q);
end
// Asynchronous local-memory load data

wire [7:0] mem_store_b3000001_c2_s54_source = 8'd0;
wire [5:0] mem_store_b3000001_c2_s54_wdata = mem_store_b3000001_c2_s54_source[0 +: 6];
wire [5:0] mem_store_b3000001_c2_s56_wdata = store_b1_c2_s56_payload_use_e2[0 +: 6];
wire [5:0] mem_store_b3000001_c2_s58_wdata = store_b1_c2_s58_payload_use_e2[0 +: 6];
wire [7:0] mem_store_b3000001_c2_s59_source = 8'd0;
wire [5:0] mem_store_b3000001_c2_s59_wdata = mem_store_b3000001_c2_s59_source[0 +: 6];
wire [5:0] mem_store_b3000001_c2_s60_wdata = store_b1_c2_s60_payload_use_e2[0 +: 6];
wire [5:0] mem_store_b3000001_c2_s62_wdata = store_b1_c2_s62_payload_use_e2[0 +: 6];
wire [5:0] mem_store_b3000001_c2_s66_wdata = store_b1_c2_s66_payload_use_e2[0 +: 6];

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk3000000_c0_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[0]);
wire [6:0] memory_commands_blk3000000_c0_s0_bank258_addr = (1'sd0 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c1_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[1]);
wire [6:0] memory_commands_blk3000000_c1_s0_bank258_addr = (2'sd1 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c2_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[2]);
wire [6:0] memory_commands_blk3000000_c2_s0_bank258_addr = (3'sd2 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c3_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[3]);
wire [6:0] memory_commands_blk3000000_c3_s0_bank258_addr = (3'sd3 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c4_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[4]);
wire [6:0] memory_commands_blk3000000_c4_s0_bank258_addr = (4'sd4 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c5_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[5]);
wire [6:0] memory_commands_blk3000000_c5_s0_bank258_addr = (4'sd5 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c6_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[6]);
wire [6:0] memory_commands_blk3000000_c6_s0_bank258_addr = (4'sd6 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c7_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[7]);
wire [6:0] memory_commands_blk3000000_c7_s0_bank258_addr = (4'sd7 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c8_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[8]);
wire [6:0] memory_commands_blk3000000_c8_s0_bank258_addr = (5'sd8 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c9_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[9]);
wire [6:0] memory_commands_blk3000000_c9_s0_bank258_addr = (5'sd9 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c10_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[10]);
wire [6:0] memory_commands_blk3000000_c10_s0_bank258_addr = (5'sd10 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c11_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[11]);
wire [6:0] memory_commands_blk3000000_c11_s0_bank258_addr = (5'sd11 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c12_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[12]);
wire [6:0] memory_commands_blk3000000_c12_s0_bank258_addr = (5'sd12 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c13_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[13]);
wire [6:0] memory_commands_blk3000000_c13_s0_bank258_addr = (5'sd13 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c14_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[14]);
wire [6:0] memory_commands_blk3000000_c14_s0_bank258_addr = (5'sd14 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c15_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[15]);
wire [6:0] memory_commands_blk3000000_c15_s0_bank258_addr = (5'sd15 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c16_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[16]);
wire [6:0] memory_commands_blk3000000_c16_s0_bank258_addr = (6'sd16 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c17_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[17]);
wire [6:0] memory_commands_blk3000000_c17_s0_bank258_addr = (6'sd17 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c18_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[18]);
wire [6:0] memory_commands_blk3000000_c18_s0_bank258_addr = (6'sd18 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c19_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[19]);
wire [6:0] memory_commands_blk3000000_c19_s0_bank258_addr = (6'sd19 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c20_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[20]);
wire [6:0] memory_commands_blk3000000_c20_s0_bank258_addr = (6'sd20 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c21_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[21]);
wire [6:0] memory_commands_blk3000000_c21_s0_bank258_addr = (6'sd21 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c22_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[22]);
wire [6:0] memory_commands_blk3000000_c22_s0_bank258_addr = (6'sd22 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c23_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[23]);
wire [6:0] memory_commands_blk3000000_c23_s0_bank258_addr = (6'sd23 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c24_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[24]);
wire [6:0] memory_commands_blk3000000_c24_s0_bank258_addr = (6'sd24 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c25_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[25]);
wire [6:0] memory_commands_blk3000000_c25_s0_bank258_addr = (6'sd25 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c26_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[26]);
wire [6:0] memory_commands_blk3000000_c26_s0_bank258_addr = (6'sd26 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c27_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[27]);
wire [6:0] memory_commands_blk3000000_c27_s0_bank258_addr = (6'sd27 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c28_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[28]);
wire [6:0] memory_commands_blk3000000_c28_s0_bank258_addr = (6'sd28 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c29_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[29]);
wire [6:0] memory_commands_blk3000000_c29_s0_bank258_addr = (6'sd29 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c30_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[30]);
wire [6:0] memory_commands_blk3000000_c30_s0_bank258_addr = (6'sd30 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c31_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[31]);
wire [6:0] memory_commands_blk3000000_c31_s0_bank258_addr = (6'sd31 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c32_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[32]);
wire [6:0] memory_commands_blk3000000_c32_s0_bank258_addr = (7'sd32 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c33_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[33]);
wire [6:0] memory_commands_blk3000000_c33_s0_bank258_addr = (7'sd33 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c34_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[34]);
wire [6:0] memory_commands_blk3000000_c34_s0_bank258_addr = (7'sd34 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c35_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[35]);
wire [6:0] memory_commands_blk3000000_c35_s0_bank258_addr = (7'sd35 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c36_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[36]);
wire [6:0] memory_commands_blk3000000_c36_s0_bank258_addr = (7'sd36 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c37_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[37]);
wire [6:0] memory_commands_blk3000000_c37_s0_bank258_addr = (7'sd37 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c38_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[38]);
wire [6:0] memory_commands_blk3000000_c38_s0_bank258_addr = (7'sd38 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c39_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[39]);
wire [6:0] memory_commands_blk3000000_c39_s0_bank258_addr = (7'sd39 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c40_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[40]);
wire [6:0] memory_commands_blk3000000_c40_s0_bank258_addr = (7'sd40 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c41_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[41]);
wire [6:0] memory_commands_blk3000000_c41_s0_bank258_addr = (7'sd41 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c42_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[42]);
wire [6:0] memory_commands_blk3000000_c42_s0_bank258_addr = (7'sd42 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c43_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[43]);
wire [6:0] memory_commands_blk3000000_c43_s0_bank258_addr = (7'sd43 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c44_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[44]);
wire [6:0] memory_commands_blk3000000_c44_s0_bank258_addr = (7'sd44 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c45_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[45]);
wire [6:0] memory_commands_blk3000000_c45_s0_bank258_addr = (7'sd45 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c46_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[46]);
wire [6:0] memory_commands_blk3000000_c46_s0_bank258_addr = (7'sd46 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c47_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[47]);
wire [6:0] memory_commands_blk3000000_c47_s0_bank258_addr = (7'sd47 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c48_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[48]);
wire [6:0] memory_commands_blk3000000_c48_s0_bank258_addr = (7'sd48 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c49_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[49]);
wire [6:0] memory_commands_blk3000000_c49_s0_bank258_addr = (7'sd49 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c50_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[50]);
wire [6:0] memory_commands_blk3000000_c50_s0_bank258_addr = (7'sd50 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c51_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[51]);
wire [6:0] memory_commands_blk3000000_c51_s0_bank258_addr = (7'sd51 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c52_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[52]);
wire [6:0] memory_commands_blk3000000_c52_s0_bank258_addr = (7'sd52 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c53_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[53]);
wire [6:0] memory_commands_blk3000000_c53_s0_bank258_addr = (7'sd53 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c54_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[54]);
wire [6:0] memory_commands_blk3000000_c54_s0_bank258_addr = (7'sd54 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c55_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[55]);
wire [6:0] memory_commands_blk3000000_c55_s0_bank258_addr = (7'sd55 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c56_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[56]);
wire [6:0] memory_commands_blk3000000_c56_s0_bank258_addr = (7'sd56 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c57_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[57]);
wire [6:0] memory_commands_blk3000000_c57_s0_bank258_addr = (7'sd57 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c58_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[58]);
wire [6:0] memory_commands_blk3000000_c58_s0_bank258_addr = (7'sd58 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c59_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[59]);
wire [6:0] memory_commands_blk3000000_c59_s0_bank258_addr = (7'sd59 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c60_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[60]);
wire [6:0] memory_commands_blk3000000_c60_s0_bank258_addr = (7'sd60 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c61_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[61]);
wire [6:0] memory_commands_blk3000000_c61_s0_bank258_addr = (7'sd61 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c62_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[62]);
wire [6:0] memory_commands_blk3000000_c62_s0_bank258_addr = (7'sd62 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c63_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[63]);
wire [6:0] memory_commands_blk3000000_c63_s0_bank258_addr = (7'sd63 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c64_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[64]);
wire [6:0] memory_commands_blk3000000_c64_s0_bank258_addr = (8'sd64 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c65_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[65]);
wire [6:0] memory_commands_blk3000000_c65_s0_bank258_addr = (8'sd65 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c66_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[66]);
wire [6:0] memory_commands_blk3000000_c66_s0_bank258_addr = (8'sd66 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c67_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[67]);
wire [6:0] memory_commands_blk3000000_c67_s0_bank258_addr = (8'sd67 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c68_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[68]);
wire [6:0] memory_commands_blk3000000_c68_s0_bank258_addr = (8'sd68 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c69_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[69]);
wire [6:0] memory_commands_blk3000000_c69_s0_bank258_addr = (8'sd69 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c70_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[70]);
wire [6:0] memory_commands_blk3000000_c70_s0_bank258_addr = (8'sd70 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c71_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[71]);
wire [6:0] memory_commands_blk3000000_c71_s0_bank258_addr = (8'sd71 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c72_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[72]);
wire [6:0] memory_commands_blk3000000_c72_s0_bank258_addr = (8'sd72 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c73_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[73]);
wire [6:0] memory_commands_blk3000000_c73_s0_bank258_addr = (8'sd73 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c74_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[74]);
wire [6:0] memory_commands_blk3000000_c74_s0_bank258_addr = (8'sd74 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c75_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[75]);
wire [6:0] memory_commands_blk3000000_c75_s0_bank258_addr = (8'sd75 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c76_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[76]);
wire [6:0] memory_commands_blk3000000_c76_s0_bank258_addr = (8'sd76 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c77_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[77]);
wire [6:0] memory_commands_blk3000000_c77_s0_bank258_addr = (8'sd77 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c78_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[78]);
wire [6:0] memory_commands_blk3000000_c78_s0_bank258_addr = (8'sd78 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c79_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[79]);
wire [6:0] memory_commands_blk3000000_c79_s0_bank258_addr = (8'sd79 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c80_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[80]);
wire [6:0] memory_commands_blk3000000_c80_s0_bank258_addr = (8'sd80 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c81_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[81]);
wire [6:0] memory_commands_blk3000000_c81_s0_bank258_addr = (8'sd81 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c82_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[82]);
wire [6:0] memory_commands_blk3000000_c82_s0_bank258_addr = (8'sd82 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c83_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[83]);
wire [6:0] memory_commands_blk3000000_c83_s0_bank258_addr = (8'sd83 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c84_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[84]);
wire [6:0] memory_commands_blk3000000_c84_s0_bank258_addr = (8'sd84 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c85_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[85]);
wire [6:0] memory_commands_blk3000000_c85_s0_bank258_addr = (8'sd85 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c86_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[86]);
wire [6:0] memory_commands_blk3000000_c86_s0_bank258_addr = (8'sd86 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c87_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[87]);
wire [6:0] memory_commands_blk3000000_c87_s0_bank258_addr = (8'sd87 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c88_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[88]);
wire [6:0] memory_commands_blk3000000_c88_s0_bank258_addr = (8'sd88 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c89_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[89]);
wire [6:0] memory_commands_blk3000000_c89_s0_bank258_addr = (8'sd89 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c90_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[90]);
wire [6:0] memory_commands_blk3000000_c90_s0_bank258_addr = (8'sd90 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c91_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[91]);
wire [6:0] memory_commands_blk3000000_c91_s0_bank258_addr = (8'sd91 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c92_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[92]);
wire [6:0] memory_commands_blk3000000_c92_s0_bank258_addr = (8'sd92 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c93_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[93]);
wire [6:0] memory_commands_blk3000000_c93_s0_bank258_addr = (8'sd93 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c94_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[94]);
wire [6:0] memory_commands_blk3000000_c94_s0_bank258_addr = (8'sd94 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c95_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[95]);
wire [6:0] memory_commands_blk3000000_c95_s0_bank258_addr = (8'sd95 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c96_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[96]);
wire [6:0] memory_commands_blk3000000_c96_s0_bank258_addr = (8'sd96 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c97_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[97]);
wire [6:0] memory_commands_blk3000000_c97_s0_bank258_addr = (8'sd97 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c98_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[98]);
wire [6:0] memory_commands_blk3000000_c98_s0_bank258_addr = (8'sd98 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c99_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[99]);
wire [6:0] memory_commands_blk3000000_c99_s0_bank258_addr = (8'sd99 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c100_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[100]);
wire [6:0] memory_commands_blk3000000_c100_s0_bank258_addr = (8'sd100 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c101_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[101]);
wire [6:0] memory_commands_blk3000000_c101_s0_bank258_addr = (8'sd101 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c102_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[102]);
wire [6:0] memory_commands_blk3000000_c102_s0_bank258_addr = (8'sd102 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c103_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[103]);
wire [6:0] memory_commands_blk3000000_c103_s0_bank258_addr = (8'sd103 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c104_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[104]);
wire [6:0] memory_commands_blk3000000_c104_s0_bank258_addr = (8'sd104 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c105_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[105]);
wire [6:0] memory_commands_blk3000000_c105_s0_bank258_addr = (8'sd105 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c106_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[106]);
wire [6:0] memory_commands_blk3000000_c106_s0_bank258_addr = (8'sd106 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c107_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[107]);
wire [6:0] memory_commands_blk3000000_c107_s0_bank258_addr = (8'sd107 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c108_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[108]);
wire [6:0] memory_commands_blk3000000_c108_s0_bank258_addr = (8'sd108 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c109_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[109]);
wire [6:0] memory_commands_blk3000000_c109_s0_bank258_addr = (8'sd109 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c110_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[110]);
wire [6:0] memory_commands_blk3000000_c110_s0_bank258_addr = (8'sd110 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c111_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[111]);
wire [6:0] memory_commands_blk3000000_c111_s0_bank258_addr = (8'sd111 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c112_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[112]);
wire [6:0] memory_commands_blk3000000_c112_s0_bank258_addr = (8'sd112 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c113_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[113]);
wire [6:0] memory_commands_blk3000000_c113_s0_bank258_addr = (8'sd113 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c114_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[114]);
wire [6:0] memory_commands_blk3000000_c114_s0_bank258_addr = (8'sd114 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c115_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[115]);
wire [6:0] memory_commands_blk3000000_c115_s0_bank258_addr = (8'sd115 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c116_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[116]);
wire [6:0] memory_commands_blk3000000_c116_s0_bank258_addr = (8'sd116 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c117_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[117]);
wire [6:0] memory_commands_blk3000000_c117_s0_bank258_addr = (8'sd117 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c118_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[118]);
wire [6:0] memory_commands_blk3000000_c118_s0_bank258_addr = (8'sd118 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c119_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[119]);
wire [6:0] memory_commands_blk3000000_c119_s0_bank258_addr = (8'sd119 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c120_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[120]);
wire [6:0] memory_commands_blk3000000_c120_s0_bank258_addr = (8'sd120 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c121_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[121]);
wire [6:0] memory_commands_blk3000000_c121_s0_bank258_addr = (8'sd121 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c122_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[122]);
wire [6:0] memory_commands_blk3000000_c122_s0_bank258_addr = (8'sd122 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c123_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[123]);
wire [6:0] memory_commands_blk3000000_c123_s0_bank258_addr = (8'sd123 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c124_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[124]);
wire [6:0] memory_commands_blk3000000_c124_s0_bank258_addr = (8'sd124 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c125_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[125]);
wire [6:0] memory_commands_blk3000000_c125_s0_bank258_addr = (8'sd125 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c126_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[126]);
wire [6:0] memory_commands_blk3000000_c126_s0_bank258_addr = (8'sd126 & 7'h7f);
wire [0:0] memory_commands_blk3000000_c127_s0_bank258_en = (blk3000000_r0_live && blk3000000_commit[127]);
wire [6:0] memory_commands_blk3000000_c127_s0_bank258_addr = (8'sd127 & 7'h7f);
wire [0:0] memory_commands_blk3000001_c1_s79_bank517_en = (blk3000001_r0_live && blk3000001_commit[1]);
wire [0:0] memory_commands_blk3000001_c1_s123_bank258_en = (blk3000001_r0_live && blk3000001_commit[1]);
wire [0:0] memory_commands_blk3000001_c2_s39_bank520_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38));
wire [10:0] memory_commands_blk3000001_c2_s39_bank520_addr = lreg_b3000001_c1_s101_101;
wire [0:0] memory_commands_blk3000001_c2_s42_bank520_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41));
wire [10:0] memory_commands_blk3000001_c2_s42_bank520_addr = lreg_b3000001_c1_s101_101;
wire [0:0] memory_commands_blk3000001_c2_s43_bank520_en = ((blk3000001_r0_live) && (blk3000001_commit[2])) && ((blk3000001_commit[2] & lreg_b3000001_c1_s100_100[capture_b1_c1_s100_row_read_e2_age1_r0]));
wire [10:0] memory_commands_blk3000001_c2_s43_bank520_addr = lreg_b3000001_c1_s101_101;
wire [0:0] memory_commands_blk3000001_c2_s45_bank520_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44));
wire [10:0] memory_commands_blk3000001_c2_s45_bank520_addr = lreg_b3000001_c1_s101_101;
wire [0:0] memory_commands_blk3000001_c2_s48_bank524_en = (blk3000001_r0_live && blk3000001_commit[2]);
wire [10:0] memory_commands_blk3000001_c2_s48_bank524_addr = lreg_b3000001_c1_s101_101;
wire [0:0] memory_commands_blk3000001_c2_s53_bank258_en = (blk3000001_r0_live && blk3000001_commit[2]);
wire [6:0] memory_commands_blk3000001_c2_s53_bank258_addr = lreg_b3000001_c1_s124_124;
wire [0:0] memory_commands_blk3000001_c2_s54_bank524_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & lreg_b3000001_c1_s92_92));
wire [10:0] memory_commands_blk3000001_c2_s54_bank524_addr = lreg_b3000001_c1_s101_101;
wire [0:0] memory_commands_blk3000001_c2_s56_bank524_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s55_use_e2_exclude_c2_s55));
wire [0:0] memory_commands_blk3000001_c2_s58_bank524_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s57_use_e2_exclude_c2_s57));
wire [10:0] memory_commands_blk3000001_c2_s58_bank524_addr = (12'sd2047 & 11'h7ff);
wire [0:0] memory_commands_blk3000001_c2_s59_bank524_en = ((blk3000001_r0_live) && (blk3000001_commit[2])) && ((blk3000001_commit[2] & lreg_b3000001_c1_s100_100[capture_b1_c1_s100_row_read_e2_age1_r0]));
wire [0:0] memory_commands_blk3000001_c2_s60_bank524_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s35_use_e2_exclude_c2_s35));
wire [0:0] memory_commands_blk3000001_c2_s62_bank524_en = ((blk3000001_r0_live && blk3000001_commit[2]) && (blk3000001_commit[2] & direct_out_b3000001_c2_s61_use_e2_exclude_c2_s61));
wire [10:0] memory_commands_blk3000001_c2_s62_bank524_addr = (12'sd2047 & 11'h7ff);
wire [0:0] memory_commands_blk3000001_c2_s66_bank520_en = (blk3000001_r0_live && blk3000001_commit[2]);
wire [0:0] memory_commands_bank258_p0_address_enc0_0 = (|{blk3000000_r0_c1_active, blk3000000_r0_c3_active, blk3000000_r0_c5_active, blk3000000_r0_c7_active, blk3000000_r0_c9_active, blk3000000_r0_c11_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_1 = (|{blk3000000_r0_c13_active, blk3000000_r0_c15_active, blk3000000_r0_c17_active, blk3000000_r0_c19_active, blk3000000_r0_c21_active, blk3000000_r0_c23_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_2 = (|{blk3000000_r0_c25_active, blk3000000_r0_c27_active, blk3000000_r0_c29_active, blk3000000_r0_c31_active, blk3000000_r0_c33_active, blk3000000_r0_c35_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_3 = (|{blk3000000_r0_c37_active, blk3000000_r0_c39_active, blk3000000_r0_c41_active, blk3000000_r0_c43_active, blk3000000_r0_c45_active, blk3000000_r0_c47_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_4 = (|{blk3000000_r0_c49_active, blk3000000_r0_c51_active, blk3000000_r0_c53_active, blk3000000_r0_c55_active, blk3000000_r0_c57_active, blk3000000_r0_c59_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_5 = (|{blk3000000_r0_c61_active, blk3000000_r0_c63_active, blk3000000_r0_c65_active, blk3000000_r0_c67_active, blk3000000_r0_c69_active, blk3000000_r0_c71_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_6 = (|{blk3000000_r0_c73_active, blk3000000_r0_c75_active, blk3000000_r0_c77_active, blk3000000_r0_c79_active, blk3000000_r0_c81_active, blk3000000_r0_c83_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_7 = (|{blk3000000_r0_c85_active, blk3000000_r0_c87_active, blk3000000_r0_c89_active, blk3000000_r0_c91_active, blk3000000_r0_c93_active, blk3000000_r0_c95_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_8 = (|{blk3000000_r0_c97_active, blk3000000_r0_c99_active, blk3000000_r0_c101_active, blk3000000_r0_c103_active, blk3000000_r0_c105_active, blk3000000_r0_c107_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_9 = (|{blk3000000_r0_c109_active, blk3000000_r0_c111_active, blk3000000_r0_c113_active, blk3000000_r0_c115_active, blk3000000_r0_c117_active, blk3000000_r0_c119_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_10 = (|{blk3000000_r0_c121_active, blk3000000_r0_c123_active, blk3000000_r0_c125_active, blk3000000_r0_c127_active});
wire [0:0] memory_commands_bank258_p0_address_enc0_11 = (|{memory_commands_bank258_p0_address_enc0_0, memory_commands_bank258_p0_address_enc0_1, memory_commands_bank258_p0_address_enc0_2, memory_commands_bank258_p0_address_enc0_3, memory_commands_bank258_p0_address_enc0_4, memory_commands_bank258_p0_address_enc0_5});
wire [0:0] memory_commands_bank258_p0_address_enc0_12 = (|{memory_commands_bank258_p0_address_enc0_6, memory_commands_bank258_p0_address_enc0_7, memory_commands_bank258_p0_address_enc0_8, memory_commands_bank258_p0_address_enc0_9, memory_commands_bank258_p0_address_enc0_10});
wire [0:0] memory_commands_bank258_p0_address_enc0_13 = (|{memory_commands_bank258_p0_address_enc0_11, memory_commands_bank258_p0_address_enc0_12});
wire [0:0] memory_commands_bank258_p0_address_enc1_14 = (|{blk3000000_r0_c2_active, blk3000000_r0_c3_active, blk3000000_r0_c6_active, blk3000000_r0_c7_active, blk3000000_r0_c10_active, blk3000000_r0_c11_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_15 = (|{blk3000000_r0_c14_active, blk3000000_r0_c15_active, blk3000000_r0_c18_active, blk3000000_r0_c19_active, blk3000000_r0_c22_active, blk3000000_r0_c23_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_16 = (|{blk3000000_r0_c26_active, blk3000000_r0_c27_active, blk3000000_r0_c30_active, blk3000000_r0_c31_active, blk3000000_r0_c34_active, blk3000000_r0_c35_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_17 = (|{blk3000000_r0_c38_active, blk3000000_r0_c39_active, blk3000000_r0_c42_active, blk3000000_r0_c43_active, blk3000000_r0_c46_active, blk3000000_r0_c47_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_18 = (|{blk3000000_r0_c50_active, blk3000000_r0_c51_active, blk3000000_r0_c54_active, blk3000000_r0_c55_active, blk3000000_r0_c58_active, blk3000000_r0_c59_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_19 = (|{blk3000000_r0_c62_active, blk3000000_r0_c63_active, blk3000000_r0_c66_active, blk3000000_r0_c67_active, blk3000000_r0_c70_active, blk3000000_r0_c71_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_20 = (|{blk3000000_r0_c74_active, blk3000000_r0_c75_active, blk3000000_r0_c78_active, blk3000000_r0_c79_active, blk3000000_r0_c82_active, blk3000000_r0_c83_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_21 = (|{blk3000000_r0_c86_active, blk3000000_r0_c87_active, blk3000000_r0_c90_active, blk3000000_r0_c91_active, blk3000000_r0_c94_active, blk3000000_r0_c95_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_22 = (|{blk3000000_r0_c98_active, blk3000000_r0_c99_active, blk3000000_r0_c102_active, blk3000000_r0_c103_active, blk3000000_r0_c106_active, blk3000000_r0_c107_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_23 = (|{blk3000000_r0_c110_active, blk3000000_r0_c111_active, blk3000000_r0_c114_active, blk3000000_r0_c115_active, blk3000000_r0_c118_active, blk3000000_r0_c119_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_24 = (|{blk3000000_r0_c122_active, blk3000000_r0_c123_active, blk3000000_r0_c126_active, blk3000000_r0_c127_active});
wire [0:0] memory_commands_bank258_p0_address_enc1_25 = (|{memory_commands_bank258_p0_address_enc1_14, memory_commands_bank258_p0_address_enc1_15, memory_commands_bank258_p0_address_enc1_16, memory_commands_bank258_p0_address_enc1_17, memory_commands_bank258_p0_address_enc1_18, memory_commands_bank258_p0_address_enc1_19});
wire [0:0] memory_commands_bank258_p0_address_enc1_26 = (|{memory_commands_bank258_p0_address_enc1_20, memory_commands_bank258_p0_address_enc1_21, memory_commands_bank258_p0_address_enc1_22, memory_commands_bank258_p0_address_enc1_23, memory_commands_bank258_p0_address_enc1_24});
wire [0:0] memory_commands_bank258_p0_address_enc1_27 = (|{memory_commands_bank258_p0_address_enc1_25, memory_commands_bank258_p0_address_enc1_26});
wire [0:0] memory_commands_bank258_p0_address_enc2_28 = (|{blk3000000_r0_c4_active, blk3000000_r0_c5_active, blk3000000_r0_c6_active, blk3000000_r0_c7_active, blk3000000_r0_c12_active, blk3000000_r0_c13_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_29 = (|{blk3000000_r0_c14_active, blk3000000_r0_c15_active, blk3000000_r0_c20_active, blk3000000_r0_c21_active, blk3000000_r0_c22_active, blk3000000_r0_c23_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_30 = (|{blk3000000_r0_c28_active, blk3000000_r0_c29_active, blk3000000_r0_c30_active, blk3000000_r0_c31_active, blk3000000_r0_c36_active, blk3000000_r0_c37_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_31 = (|{blk3000000_r0_c38_active, blk3000000_r0_c39_active, blk3000000_r0_c44_active, blk3000000_r0_c45_active, blk3000000_r0_c46_active, blk3000000_r0_c47_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_32 = (|{blk3000000_r0_c52_active, blk3000000_r0_c53_active, blk3000000_r0_c54_active, blk3000000_r0_c55_active, blk3000000_r0_c60_active, blk3000000_r0_c61_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_33 = (|{blk3000000_r0_c62_active, blk3000000_r0_c63_active, blk3000000_r0_c68_active, blk3000000_r0_c69_active, blk3000000_r0_c70_active, blk3000000_r0_c71_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_34 = (|{blk3000000_r0_c76_active, blk3000000_r0_c77_active, blk3000000_r0_c78_active, blk3000000_r0_c79_active, blk3000000_r0_c84_active, blk3000000_r0_c85_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_35 = (|{blk3000000_r0_c86_active, blk3000000_r0_c87_active, blk3000000_r0_c92_active, blk3000000_r0_c93_active, blk3000000_r0_c94_active, blk3000000_r0_c95_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_36 = (|{blk3000000_r0_c100_active, blk3000000_r0_c101_active, blk3000000_r0_c102_active, blk3000000_r0_c103_active, blk3000000_r0_c108_active, blk3000000_r0_c109_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_37 = (|{blk3000000_r0_c110_active, blk3000000_r0_c111_active, blk3000000_r0_c116_active, blk3000000_r0_c117_active, blk3000000_r0_c118_active, blk3000000_r0_c119_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_38 = (|{blk3000000_r0_c124_active, blk3000000_r0_c125_active, blk3000000_r0_c126_active, blk3000000_r0_c127_active});
wire [0:0] memory_commands_bank258_p0_address_enc2_39 = (|{memory_commands_bank258_p0_address_enc2_28, memory_commands_bank258_p0_address_enc2_29, memory_commands_bank258_p0_address_enc2_30, memory_commands_bank258_p0_address_enc2_31, memory_commands_bank258_p0_address_enc2_32, memory_commands_bank258_p0_address_enc2_33});
wire [0:0] memory_commands_bank258_p0_address_enc2_40 = (|{memory_commands_bank258_p0_address_enc2_34, memory_commands_bank258_p0_address_enc2_35, memory_commands_bank258_p0_address_enc2_36, memory_commands_bank258_p0_address_enc2_37, memory_commands_bank258_p0_address_enc2_38});
wire [0:0] memory_commands_bank258_p0_address_enc2_41 = (|{memory_commands_bank258_p0_address_enc2_39, memory_commands_bank258_p0_address_enc2_40});
wire [0:0] memory_commands_bank258_p0_address_enc3_42 = (|{blk3000000_r0_c8_active, blk3000000_r0_c9_active, blk3000000_r0_c10_active, blk3000000_r0_c11_active, blk3000000_r0_c12_active, blk3000000_r0_c13_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_43 = (|{blk3000000_r0_c14_active, blk3000000_r0_c15_active, blk3000000_r0_c24_active, blk3000000_r0_c25_active, blk3000000_r0_c26_active, blk3000000_r0_c27_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_44 = (|{blk3000000_r0_c28_active, blk3000000_r0_c29_active, blk3000000_r0_c30_active, blk3000000_r0_c31_active, blk3000000_r0_c40_active, blk3000000_r0_c41_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_45 = (|{blk3000000_r0_c42_active, blk3000000_r0_c43_active, blk3000000_r0_c44_active, blk3000000_r0_c45_active, blk3000000_r0_c46_active, blk3000000_r0_c47_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_46 = (|{blk3000000_r0_c56_active, blk3000000_r0_c57_active, blk3000000_r0_c58_active, blk3000000_r0_c59_active, blk3000000_r0_c60_active, blk3000000_r0_c61_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_47 = (|{blk3000000_r0_c62_active, blk3000000_r0_c63_active, blk3000000_r0_c72_active, blk3000000_r0_c73_active, blk3000000_r0_c74_active, blk3000000_r0_c75_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_48 = (|{blk3000000_r0_c76_active, blk3000000_r0_c77_active, blk3000000_r0_c78_active, blk3000000_r0_c79_active, blk3000000_r0_c88_active, blk3000000_r0_c89_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_49 = (|{blk3000000_r0_c90_active, blk3000000_r0_c91_active, blk3000000_r0_c92_active, blk3000000_r0_c93_active, blk3000000_r0_c94_active, blk3000000_r0_c95_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_50 = (|{blk3000000_r0_c104_active, blk3000000_r0_c105_active, blk3000000_r0_c106_active, blk3000000_r0_c107_active, blk3000000_r0_c108_active, blk3000000_r0_c109_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_51 = (|{blk3000000_r0_c110_active, blk3000000_r0_c111_active, blk3000000_r0_c120_active, blk3000000_r0_c121_active, blk3000000_r0_c122_active, blk3000000_r0_c123_active});
wire [0:0] memory_commands_bank258_p0_address_enc3_53 = (|{memory_commands_bank258_p0_address_enc3_42, memory_commands_bank258_p0_address_enc3_43, memory_commands_bank258_p0_address_enc3_44, memory_commands_bank258_p0_address_enc3_45, memory_commands_bank258_p0_address_enc3_46, memory_commands_bank258_p0_address_enc3_47});
wire [0:0] memory_commands_bank258_p0_address_enc3_54 = (|{memory_commands_bank258_p0_address_enc3_48, memory_commands_bank258_p0_address_enc3_49, memory_commands_bank258_p0_address_enc3_50, memory_commands_bank258_p0_address_enc3_51, memory_commands_bank258_p0_address_enc2_38});
wire [0:0] memory_commands_bank258_p0_address_enc3_55 = (|{memory_commands_bank258_p0_address_enc3_53, memory_commands_bank258_p0_address_enc3_54});
wire [0:0] memory_commands_bank258_p0_address_enc4_56 = (|{blk3000000_r0_c16_active, blk3000000_r0_c17_active, blk3000000_r0_c18_active, blk3000000_r0_c19_active, blk3000000_r0_c20_active, blk3000000_r0_c21_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_57 = (|{blk3000000_r0_c22_active, blk3000000_r0_c23_active, blk3000000_r0_c24_active, blk3000000_r0_c25_active, blk3000000_r0_c26_active, blk3000000_r0_c27_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_58 = (|{blk3000000_r0_c28_active, blk3000000_r0_c29_active, blk3000000_r0_c30_active, blk3000000_r0_c31_active, blk3000000_r0_c48_active, blk3000000_r0_c49_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_59 = (|{blk3000000_r0_c50_active, blk3000000_r0_c51_active, blk3000000_r0_c52_active, blk3000000_r0_c53_active, blk3000000_r0_c54_active, blk3000000_r0_c55_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_61 = (|{blk3000000_r0_c62_active, blk3000000_r0_c63_active, blk3000000_r0_c80_active, blk3000000_r0_c81_active, blk3000000_r0_c82_active, blk3000000_r0_c83_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_62 = (|{blk3000000_r0_c84_active, blk3000000_r0_c85_active, blk3000000_r0_c86_active, blk3000000_r0_c87_active, blk3000000_r0_c88_active, blk3000000_r0_c89_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_64 = (|{blk3000000_r0_c112_active, blk3000000_r0_c113_active, blk3000000_r0_c114_active, blk3000000_r0_c115_active, blk3000000_r0_c116_active, blk3000000_r0_c117_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_65 = (|{blk3000000_r0_c118_active, blk3000000_r0_c119_active, blk3000000_r0_c120_active, blk3000000_r0_c121_active, blk3000000_r0_c122_active, blk3000000_r0_c123_active});
wire [0:0] memory_commands_bank258_p0_address_enc4_67 = (|{memory_commands_bank258_p0_address_enc4_56, memory_commands_bank258_p0_address_enc4_57, memory_commands_bank258_p0_address_enc4_58, memory_commands_bank258_p0_address_enc4_59, memory_commands_bank258_p0_address_enc3_46, memory_commands_bank258_p0_address_enc4_61});
wire [0:0] memory_commands_bank258_p0_address_enc4_68 = (|{memory_commands_bank258_p0_address_enc4_62, memory_commands_bank258_p0_address_enc3_49, memory_commands_bank258_p0_address_enc4_64, memory_commands_bank258_p0_address_enc4_65, memory_commands_bank258_p0_address_enc2_38});
wire [0:0] memory_commands_bank258_p0_address_enc4_69 = (|{memory_commands_bank258_p0_address_enc4_67, memory_commands_bank258_p0_address_enc4_68});
wire [0:0] memory_commands_bank258_p0_address_enc5_70 = (|{blk3000000_r0_c32_active, blk3000000_r0_c33_active, blk3000000_r0_c34_active, blk3000000_r0_c35_active, blk3000000_r0_c36_active, blk3000000_r0_c37_active});
wire [0:0] memory_commands_bank258_p0_address_enc5_71 = (|{blk3000000_r0_c38_active, blk3000000_r0_c39_active, blk3000000_r0_c40_active, blk3000000_r0_c41_active, blk3000000_r0_c42_active, blk3000000_r0_c43_active});
wire [0:0] memory_commands_bank258_p0_address_enc5_72 = (|{blk3000000_r0_c44_active, blk3000000_r0_c45_active, blk3000000_r0_c46_active, blk3000000_r0_c47_active, blk3000000_r0_c48_active, blk3000000_r0_c49_active});
wire [0:0] memory_commands_bank258_p0_address_enc5_75 = (|{blk3000000_r0_c62_active, blk3000000_r0_c63_active, blk3000000_r0_c96_active, blk3000000_r0_c97_active, blk3000000_r0_c98_active, blk3000000_r0_c99_active});
wire [0:0] memory_commands_bank258_p0_address_enc5_76 = (|{blk3000000_r0_c100_active, blk3000000_r0_c101_active, blk3000000_r0_c102_active, blk3000000_r0_c103_active, blk3000000_r0_c104_active, blk3000000_r0_c105_active});
wire [0:0] memory_commands_bank258_p0_address_enc5_77 = (|{blk3000000_r0_c106_active, blk3000000_r0_c107_active, blk3000000_r0_c108_active, blk3000000_r0_c109_active, blk3000000_r0_c110_active, blk3000000_r0_c111_active});
wire [0:0] memory_commands_bank258_p0_address_enc5_81 = (|{memory_commands_bank258_p0_address_enc5_70, memory_commands_bank258_p0_address_enc5_71, memory_commands_bank258_p0_address_enc5_72, memory_commands_bank258_p0_address_enc4_59, memory_commands_bank258_p0_address_enc3_46, memory_commands_bank258_p0_address_enc5_75});
wire [0:0] memory_commands_bank258_p0_address_enc5_82 = (|{memory_commands_bank258_p0_address_enc5_76, memory_commands_bank258_p0_address_enc5_77, memory_commands_bank258_p0_address_enc4_64, memory_commands_bank258_p0_address_enc4_65, memory_commands_bank258_p0_address_enc2_38});
wire [0:0] memory_commands_bank258_p0_address_enc5_83 = (|{memory_commands_bank258_p0_address_enc5_81, memory_commands_bank258_p0_address_enc5_82});
wire [0:0] memory_commands_bank258_p0_address_enc6_84 = (|{blk3000000_r0_c64_active, blk3000000_r0_c65_active, blk3000000_r0_c66_active, blk3000000_r0_c67_active, blk3000000_r0_c68_active, blk3000000_r0_c69_active});
wire [0:0] memory_commands_bank258_p0_address_enc6_85 = (|{blk3000000_r0_c70_active, blk3000000_r0_c71_active, blk3000000_r0_c72_active, blk3000000_r0_c73_active, blk3000000_r0_c74_active, blk3000000_r0_c75_active});
wire [0:0] memory_commands_bank258_p0_address_enc6_86 = (|{blk3000000_r0_c76_active, blk3000000_r0_c77_active, blk3000000_r0_c78_active, blk3000000_r0_c79_active, blk3000000_r0_c80_active, blk3000000_r0_c81_active});
wire [0:0] memory_commands_bank258_p0_address_enc6_87 = (|{blk3000000_r0_c82_active, blk3000000_r0_c83_active, blk3000000_r0_c84_active, blk3000000_r0_c85_active, blk3000000_r0_c86_active, blk3000000_r0_c87_active});
wire [0:0] memory_commands_bank258_p0_address_enc6_88 = (|{blk3000000_r0_c88_active, blk3000000_r0_c89_active, blk3000000_r0_c90_active, blk3000000_r0_c91_active, blk3000000_r0_c92_active, blk3000000_r0_c93_active});
wire [0:0] memory_commands_bank258_p0_address_enc6_89 = (|{blk3000000_r0_c94_active, blk3000000_r0_c95_active, blk3000000_r0_c96_active, blk3000000_r0_c97_active, blk3000000_r0_c98_active, blk3000000_r0_c99_active});
wire [0:0] memory_commands_bank258_p0_address_enc6_95 = (|{memory_commands_bank258_p0_address_enc6_84, memory_commands_bank258_p0_address_enc6_85, memory_commands_bank258_p0_address_enc6_86, memory_commands_bank258_p0_address_enc6_87, memory_commands_bank258_p0_address_enc6_88, memory_commands_bank258_p0_address_enc6_89});
wire [0:0] memory_commands_bank258_p0_address_enc6_97 = (|{memory_commands_bank258_p0_address_enc6_95, memory_commands_bank258_p0_address_enc5_82});
wire [6:0] memory_commands_bank258_p0_address_bm98 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c1_s0_bank258_addr : memory_commands_blk3000000_c0_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm99 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c3_s0_bank258_addr : memory_commands_blk3000000_c2_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm100 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c5_s0_bank258_addr : memory_commands_blk3000000_c4_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm101 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c7_s0_bank258_addr : memory_commands_blk3000000_c6_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm102 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c9_s0_bank258_addr : memory_commands_blk3000000_c8_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm103 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c11_s0_bank258_addr : memory_commands_blk3000000_c10_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm104 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c13_s0_bank258_addr : memory_commands_blk3000000_c12_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm105 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c15_s0_bank258_addr : memory_commands_blk3000000_c14_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm106 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c17_s0_bank258_addr : memory_commands_blk3000000_c16_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm107 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c19_s0_bank258_addr : memory_commands_blk3000000_c18_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm108 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c21_s0_bank258_addr : memory_commands_blk3000000_c20_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm109 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c23_s0_bank258_addr : memory_commands_blk3000000_c22_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm110 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c25_s0_bank258_addr : memory_commands_blk3000000_c24_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm111 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c27_s0_bank258_addr : memory_commands_blk3000000_c26_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm112 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c29_s0_bank258_addr : memory_commands_blk3000000_c28_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm113 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c31_s0_bank258_addr : memory_commands_blk3000000_c30_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm114 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c33_s0_bank258_addr : memory_commands_blk3000000_c32_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm115 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c35_s0_bank258_addr : memory_commands_blk3000000_c34_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm116 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c37_s0_bank258_addr : memory_commands_blk3000000_c36_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm117 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c39_s0_bank258_addr : memory_commands_blk3000000_c38_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm118 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c41_s0_bank258_addr : memory_commands_blk3000000_c40_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm119 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c43_s0_bank258_addr : memory_commands_blk3000000_c42_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm120 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c45_s0_bank258_addr : memory_commands_blk3000000_c44_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm121 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c47_s0_bank258_addr : memory_commands_blk3000000_c46_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm122 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c49_s0_bank258_addr : memory_commands_blk3000000_c48_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm123 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c51_s0_bank258_addr : memory_commands_blk3000000_c50_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm124 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c53_s0_bank258_addr : memory_commands_blk3000000_c52_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm125 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c55_s0_bank258_addr : memory_commands_blk3000000_c54_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm126 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c57_s0_bank258_addr : memory_commands_blk3000000_c56_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm127 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c59_s0_bank258_addr : memory_commands_blk3000000_c58_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm128 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c61_s0_bank258_addr : memory_commands_blk3000000_c60_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm129 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c63_s0_bank258_addr : memory_commands_blk3000000_c62_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm130 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c65_s0_bank258_addr : memory_commands_blk3000000_c64_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm131 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c67_s0_bank258_addr : memory_commands_blk3000000_c66_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm132 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c69_s0_bank258_addr : memory_commands_blk3000000_c68_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm133 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c71_s0_bank258_addr : memory_commands_blk3000000_c70_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm134 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c73_s0_bank258_addr : memory_commands_blk3000000_c72_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm135 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c75_s0_bank258_addr : memory_commands_blk3000000_c74_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm136 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c77_s0_bank258_addr : memory_commands_blk3000000_c76_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm137 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c79_s0_bank258_addr : memory_commands_blk3000000_c78_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm138 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c81_s0_bank258_addr : memory_commands_blk3000000_c80_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm139 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c83_s0_bank258_addr : memory_commands_blk3000000_c82_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm140 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c85_s0_bank258_addr : memory_commands_blk3000000_c84_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm141 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c87_s0_bank258_addr : memory_commands_blk3000000_c86_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm142 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c89_s0_bank258_addr : memory_commands_blk3000000_c88_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm143 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c91_s0_bank258_addr : memory_commands_blk3000000_c90_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm144 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c93_s0_bank258_addr : memory_commands_blk3000000_c92_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm145 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c95_s0_bank258_addr : memory_commands_blk3000000_c94_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm146 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c97_s0_bank258_addr : memory_commands_blk3000000_c96_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm147 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c99_s0_bank258_addr : memory_commands_blk3000000_c98_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm148 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c101_s0_bank258_addr : memory_commands_blk3000000_c100_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm149 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c103_s0_bank258_addr : memory_commands_blk3000000_c102_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm150 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c105_s0_bank258_addr : memory_commands_blk3000000_c104_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm151 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c107_s0_bank258_addr : memory_commands_blk3000000_c106_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm152 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c109_s0_bank258_addr : memory_commands_blk3000000_c108_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm153 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c111_s0_bank258_addr : memory_commands_blk3000000_c110_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm154 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c113_s0_bank258_addr : memory_commands_blk3000000_c112_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm155 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c115_s0_bank258_addr : memory_commands_blk3000000_c114_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm156 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c117_s0_bank258_addr : memory_commands_blk3000000_c116_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm157 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c119_s0_bank258_addr : memory_commands_blk3000000_c118_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm158 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c121_s0_bank258_addr : memory_commands_blk3000000_c120_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm159 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c123_s0_bank258_addr : memory_commands_blk3000000_c122_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm160 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c125_s0_bank258_addr : memory_commands_blk3000000_c124_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm161 = (memory_commands_bank258_p0_address_enc0_13 ? memory_commands_blk3000000_c127_s0_bank258_addr : memory_commands_blk3000000_c126_s0_bank258_addr);
wire [6:0] memory_commands_bank258_p0_address_bm162 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm99 : memory_commands_bank258_p0_address_bm98);
wire [6:0] memory_commands_bank258_p0_address_bm163 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm101 : memory_commands_bank258_p0_address_bm100);
wire [6:0] memory_commands_bank258_p0_address_bm164 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm103 : memory_commands_bank258_p0_address_bm102);
wire [6:0] memory_commands_bank258_p0_address_bm165 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm105 : memory_commands_bank258_p0_address_bm104);
wire [6:0] memory_commands_bank258_p0_address_bm166 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm107 : memory_commands_bank258_p0_address_bm106);
wire [6:0] memory_commands_bank258_p0_address_bm167 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm109 : memory_commands_bank258_p0_address_bm108);
wire [6:0] memory_commands_bank258_p0_address_bm168 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm111 : memory_commands_bank258_p0_address_bm110);
wire [6:0] memory_commands_bank258_p0_address_bm169 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm113 : memory_commands_bank258_p0_address_bm112);
wire [6:0] memory_commands_bank258_p0_address_bm170 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm115 : memory_commands_bank258_p0_address_bm114);
wire [6:0] memory_commands_bank258_p0_address_bm171 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm117 : memory_commands_bank258_p0_address_bm116);
wire [6:0] memory_commands_bank258_p0_address_bm172 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm119 : memory_commands_bank258_p0_address_bm118);
wire [6:0] memory_commands_bank258_p0_address_bm173 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm121 : memory_commands_bank258_p0_address_bm120);
wire [6:0] memory_commands_bank258_p0_address_bm174 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm123 : memory_commands_bank258_p0_address_bm122);
wire [6:0] memory_commands_bank258_p0_address_bm175 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm125 : memory_commands_bank258_p0_address_bm124);
wire [6:0] memory_commands_bank258_p0_address_bm176 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm127 : memory_commands_bank258_p0_address_bm126);
wire [6:0] memory_commands_bank258_p0_address_bm177 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm129 : memory_commands_bank258_p0_address_bm128);
wire [6:0] memory_commands_bank258_p0_address_bm178 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm131 : memory_commands_bank258_p0_address_bm130);
wire [6:0] memory_commands_bank258_p0_address_bm179 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm133 : memory_commands_bank258_p0_address_bm132);
wire [6:0] memory_commands_bank258_p0_address_bm180 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm135 : memory_commands_bank258_p0_address_bm134);
wire [6:0] memory_commands_bank258_p0_address_bm181 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm137 : memory_commands_bank258_p0_address_bm136);
wire [6:0] memory_commands_bank258_p0_address_bm182 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm139 : memory_commands_bank258_p0_address_bm138);
wire [6:0] memory_commands_bank258_p0_address_bm183 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm141 : memory_commands_bank258_p0_address_bm140);
wire [6:0] memory_commands_bank258_p0_address_bm184 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm143 : memory_commands_bank258_p0_address_bm142);
wire [6:0] memory_commands_bank258_p0_address_bm185 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm145 : memory_commands_bank258_p0_address_bm144);
wire [6:0] memory_commands_bank258_p0_address_bm186 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm147 : memory_commands_bank258_p0_address_bm146);
wire [6:0] memory_commands_bank258_p0_address_bm187 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm149 : memory_commands_bank258_p0_address_bm148);
wire [6:0] memory_commands_bank258_p0_address_bm188 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm151 : memory_commands_bank258_p0_address_bm150);
wire [6:0] memory_commands_bank258_p0_address_bm189 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm153 : memory_commands_bank258_p0_address_bm152);
wire [6:0] memory_commands_bank258_p0_address_bm190 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm155 : memory_commands_bank258_p0_address_bm154);
wire [6:0] memory_commands_bank258_p0_address_bm191 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm157 : memory_commands_bank258_p0_address_bm156);
wire [6:0] memory_commands_bank258_p0_address_bm192 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm159 : memory_commands_bank258_p0_address_bm158);
wire [6:0] memory_commands_bank258_p0_address_bm193 = (memory_commands_bank258_p0_address_enc1_27 ? memory_commands_bank258_p0_address_bm161 : memory_commands_bank258_p0_address_bm160);
wire [6:0] memory_commands_bank258_p0_address_bm194 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm163 : memory_commands_bank258_p0_address_bm162);
wire [6:0] memory_commands_bank258_p0_address_bm195 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm165 : memory_commands_bank258_p0_address_bm164);
wire [6:0] memory_commands_bank258_p0_address_bm196 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm167 : memory_commands_bank258_p0_address_bm166);
wire [6:0] memory_commands_bank258_p0_address_bm197 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm169 : memory_commands_bank258_p0_address_bm168);
wire [6:0] memory_commands_bank258_p0_address_bm198 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm171 : memory_commands_bank258_p0_address_bm170);
wire [6:0] memory_commands_bank258_p0_address_bm199 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm173 : memory_commands_bank258_p0_address_bm172);
wire [6:0] memory_commands_bank258_p0_address_bm200 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm175 : memory_commands_bank258_p0_address_bm174);
wire [6:0] memory_commands_bank258_p0_address_bm201 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm177 : memory_commands_bank258_p0_address_bm176);
wire [6:0] memory_commands_bank258_p0_address_bm202 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm179 : memory_commands_bank258_p0_address_bm178);
wire [6:0] memory_commands_bank258_p0_address_bm203 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm181 : memory_commands_bank258_p0_address_bm180);
wire [6:0] memory_commands_bank258_p0_address_bm204 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm183 : memory_commands_bank258_p0_address_bm182);
wire [6:0] memory_commands_bank258_p0_address_bm205 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm185 : memory_commands_bank258_p0_address_bm184);
wire [6:0] memory_commands_bank258_p0_address_bm206 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm187 : memory_commands_bank258_p0_address_bm186);
wire [6:0] memory_commands_bank258_p0_address_bm207 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm189 : memory_commands_bank258_p0_address_bm188);
wire [6:0] memory_commands_bank258_p0_address_bm208 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm191 : memory_commands_bank258_p0_address_bm190);
wire [6:0] memory_commands_bank258_p0_address_bm209 = (memory_commands_bank258_p0_address_enc2_41 ? memory_commands_bank258_p0_address_bm193 : memory_commands_bank258_p0_address_bm192);
wire [6:0] memory_commands_bank258_p0_address_bm210 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm195 : memory_commands_bank258_p0_address_bm194);
wire [6:0] memory_commands_bank258_p0_address_bm211 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm197 : memory_commands_bank258_p0_address_bm196);
wire [6:0] memory_commands_bank258_p0_address_bm212 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm199 : memory_commands_bank258_p0_address_bm198);
wire [6:0] memory_commands_bank258_p0_address_bm213 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm201 : memory_commands_bank258_p0_address_bm200);
wire [6:0] memory_commands_bank258_p0_address_bm214 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm203 : memory_commands_bank258_p0_address_bm202);
wire [6:0] memory_commands_bank258_p0_address_bm215 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm205 : memory_commands_bank258_p0_address_bm204);
wire [6:0] memory_commands_bank258_p0_address_bm216 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm207 : memory_commands_bank258_p0_address_bm206);
wire [6:0] memory_commands_bank258_p0_address_bm217 = (memory_commands_bank258_p0_address_enc3_55 ? memory_commands_bank258_p0_address_bm209 : memory_commands_bank258_p0_address_bm208);
wire [6:0] memory_commands_bank258_p0_address_bm218 = (memory_commands_bank258_p0_address_enc4_69 ? memory_commands_bank258_p0_address_bm211 : memory_commands_bank258_p0_address_bm210);
wire [6:0] memory_commands_bank258_p0_address_bm219 = (memory_commands_bank258_p0_address_enc4_69 ? memory_commands_bank258_p0_address_bm213 : memory_commands_bank258_p0_address_bm212);
wire [6:0] memory_commands_bank258_p0_address_bm220 = (memory_commands_bank258_p0_address_enc4_69 ? memory_commands_bank258_p0_address_bm215 : memory_commands_bank258_p0_address_bm214);
wire [6:0] memory_commands_bank258_p0_address_bm221 = (memory_commands_bank258_p0_address_enc4_69 ? memory_commands_bank258_p0_address_bm217 : memory_commands_bank258_p0_address_bm216);
wire [6:0] memory_commands_bank258_p0_address_bm222 = (memory_commands_bank258_p0_address_enc5_83 ? memory_commands_bank258_p0_address_bm219 : memory_commands_bank258_p0_address_bm218);
wire [6:0] memory_commands_bank258_p0_address_bm223 = (memory_commands_bank258_p0_address_enc5_83 ? memory_commands_bank258_p0_address_bm221 : memory_commands_bank258_p0_address_bm220);
wire [6:0] memory_commands_bank258_p0_address_bm224 = (memory_commands_bank258_p0_address_enc6_97 ? memory_commands_bank258_p0_address_bm223 : memory_commands_bank258_p0_address_bm222);
wire [6:0] memory_commands_bank258_p0_address_bm225 = (blk3000001_r0_c2_selected ? memory_commands_blk3000001_c2_s53_bank258_addr : memory_commands_bank258_p0_address_bm224);
wire [31:0] memory_commands_bank258_p0_data_bm225 = (blk3000001_r0_c2_selected ? pipeline_b1_v4133_g1_read_e2_w32u : 32'd2013818880);
wire [0:0] memory_commands_bank258_p0_en = ((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((((memory_commands_blk3000000_c0_s0_bank258_en | memory_commands_blk3000000_c1_s0_bank258_en) | memory_commands_blk3000000_c2_s0_bank258_en) | memory_commands_blk3000000_c3_s0_bank258_en) | memory_commands_blk3000000_c4_s0_bank258_en) | memory_commands_blk3000000_c5_s0_bank258_en) | memory_commands_blk3000000_c6_s0_bank258_en) | memory_commands_blk3000000_c7_s0_bank258_en) | memory_commands_blk3000000_c8_s0_bank258_en) | memory_commands_blk3000000_c9_s0_bank258_en) | memory_commands_blk3000000_c10_s0_bank258_en) | memory_commands_blk3000000_c11_s0_bank258_en) | memory_commands_blk3000000_c12_s0_bank258_en) | memory_commands_blk3000000_c13_s0_bank258_en) | memory_commands_blk3000000_c14_s0_bank258_en) | memory_commands_blk3000000_c15_s0_bank258_en) | memory_commands_blk3000000_c16_s0_bank258_en) | memory_commands_blk3000000_c17_s0_bank258_en) | memory_commands_blk3000000_c18_s0_bank258_en) | memory_commands_blk3000000_c19_s0_bank258_en) | memory_commands_blk3000000_c20_s0_bank258_en) | memory_commands_blk3000000_c21_s0_bank258_en) | memory_commands_blk3000000_c22_s0_bank258_en) | memory_commands_blk3000000_c23_s0_bank258_en) | memory_commands_blk3000000_c24_s0_bank258_en) | memory_commands_blk3000000_c25_s0_bank258_en) | memory_commands_blk3000000_c26_s0_bank258_en) | memory_commands_blk3000000_c27_s0_bank258_en) | memory_commands_blk3000000_c28_s0_bank258_en) | memory_commands_blk3000000_c29_s0_bank258_en) | memory_commands_blk3000000_c30_s0_bank258_en) | memory_commands_blk3000000_c31_s0_bank258_en) | memory_commands_blk3000000_c32_s0_bank258_en) | memory_commands_blk3000000_c33_s0_bank258_en) | memory_commands_blk3000000_c34_s0_bank258_en) | memory_commands_blk3000000_c35_s0_bank258_en) | memory_commands_blk3000000_c36_s0_bank258_en) | memory_commands_blk3000000_c37_s0_bank258_en) | memory_commands_blk3000000_c38_s0_bank258_en) | memory_commands_blk3000000_c39_s0_bank258_en) | memory_commands_blk3000000_c40_s0_bank258_en) | memory_commands_blk3000000_c41_s0_bank258_en) | memory_commands_blk3000000_c42_s0_bank258_en) | memory_commands_blk3000000_c43_s0_bank258_en) | memory_commands_blk3000000_c44_s0_bank258_en) | memory_commands_blk3000000_c45_s0_bank258_en) | memory_commands_blk3000000_c46_s0_bank258_en) | memory_commands_blk3000000_c47_s0_bank258_en) | memory_commands_blk3000000_c48_s0_bank258_en) | memory_commands_blk3000000_c49_s0_bank258_en) | memory_commands_blk3000000_c50_s0_bank258_en) | memory_commands_blk3000000_c51_s0_bank258_en) | memory_commands_blk3000000_c52_s0_bank258_en) | memory_commands_blk3000000_c53_s0_bank258_en) | memory_commands_blk3000000_c54_s0_bank258_en) | memory_commands_blk3000000_c55_s0_bank258_en) | memory_commands_blk3000000_c56_s0_bank258_en) | memory_commands_blk3000000_c57_s0_bank258_en) | memory_commands_blk3000000_c58_s0_bank258_en) | memory_commands_blk3000000_c59_s0_bank258_en) | memory_commands_blk3000000_c60_s0_bank258_en) | memory_commands_blk3000000_c61_s0_bank258_en) | memory_commands_blk3000000_c62_s0_bank258_en) | memory_commands_blk3000000_c63_s0_bank258_en) | memory_commands_blk3000000_c64_s0_bank258_en) | memory_commands_blk3000000_c65_s0_bank258_en) | memory_commands_blk3000000_c66_s0_bank258_en) | memory_commands_blk3000000_c67_s0_bank258_en) | memory_commands_blk3000000_c68_s0_bank258_en) | memory_commands_blk3000000_c69_s0_bank258_en) | memory_commands_blk3000000_c70_s0_bank258_en) | memory_commands_blk3000000_c71_s0_bank258_en) | memory_commands_blk3000000_c72_s0_bank258_en) | memory_commands_blk3000000_c73_s0_bank258_en) | memory_commands_blk3000000_c74_s0_bank258_en) | memory_commands_blk3000000_c75_s0_bank258_en) | memory_commands_blk3000000_c76_s0_bank258_en) | memory_commands_blk3000000_c77_s0_bank258_en) | memory_commands_blk3000000_c78_s0_bank258_en) | memory_commands_blk3000000_c79_s0_bank258_en) | memory_commands_blk3000000_c80_s0_bank258_en) | memory_commands_blk3000000_c81_s0_bank258_en) | memory_commands_blk3000000_c82_s0_bank258_en) | memory_commands_blk3000000_c83_s0_bank258_en) | memory_commands_blk3000000_c84_s0_bank258_en) | memory_commands_blk3000000_c85_s0_bank258_en) | memory_commands_blk3000000_c86_s0_bank258_en) | memory_commands_blk3000000_c87_s0_bank258_en) | memory_commands_blk3000000_c88_s0_bank258_en) | memory_commands_blk3000000_c89_s0_bank258_en) | memory_commands_blk3000000_c90_s0_bank258_en) | memory_commands_blk3000000_c91_s0_bank258_en) | memory_commands_blk3000000_c92_s0_bank258_en) | memory_commands_blk3000000_c93_s0_bank258_en) | memory_commands_blk3000000_c94_s0_bank258_en) | memory_commands_blk3000000_c95_s0_bank258_en) | memory_commands_blk3000000_c96_s0_bank258_en) | memory_commands_blk3000000_c97_s0_bank258_en) | memory_commands_blk3000000_c98_s0_bank258_en) | memory_commands_blk3000000_c99_s0_bank258_en) | memory_commands_blk3000000_c100_s0_bank258_en) | memory_commands_blk3000000_c101_s0_bank258_en) | memory_commands_blk3000000_c102_s0_bank258_en) | memory_commands_blk3000000_c103_s0_bank258_en) | memory_commands_blk3000000_c104_s0_bank258_en) | memory_commands_blk3000000_c105_s0_bank258_en) | memory_commands_blk3000000_c106_s0_bank258_en) | memory_commands_blk3000000_c107_s0_bank258_en) | memory_commands_blk3000000_c108_s0_bank258_en) | memory_commands_blk3000000_c109_s0_bank258_en) | memory_commands_blk3000000_c110_s0_bank258_en) | memory_commands_blk3000000_c111_s0_bank258_en) | memory_commands_blk3000000_c112_s0_bank258_en) | memory_commands_blk3000000_c113_s0_bank258_en) | memory_commands_blk3000000_c114_s0_bank258_en) | memory_commands_blk3000000_c115_s0_bank258_en) | memory_commands_blk3000000_c116_s0_bank258_en) | memory_commands_blk3000000_c117_s0_bank258_en) | memory_commands_blk3000000_c118_s0_bank258_en) | memory_commands_blk3000000_c119_s0_bank258_en) | memory_commands_blk3000000_c120_s0_bank258_en) | memory_commands_blk3000000_c121_s0_bank258_en) | memory_commands_blk3000000_c122_s0_bank258_en) | memory_commands_blk3000000_c123_s0_bank258_en) | memory_commands_blk3000000_c124_s0_bank258_en) | memory_commands_blk3000000_c125_s0_bank258_en) | memory_commands_blk3000000_c126_s0_bank258_en) | memory_commands_blk3000000_c127_s0_bank258_en) | memory_commands_blk3000001_c2_s53_bank258_en);
wire [10:0] memory_commands_bank520_p0_address_group0_0_value = (memory_commands_blk3000001_c2_s39_bank520_en ? memory_commands_blk3000001_c2_s39_bank520_addr : memory_commands_blk3000001_c2_s42_bank520_addr);
wire [0:0] memory_commands_bank520_p0_address_group0_0_valid = (memory_commands_blk3000001_c2_s39_bank520_en | memory_commands_blk3000001_c2_s42_bank520_en);
wire [10:0] memory_commands_bank520_p0_address_group0_1_value = (memory_commands_blk3000001_c2_s43_bank520_en ? memory_commands_blk3000001_c2_s43_bank520_addr : memory_commands_blk3000001_c2_s45_bank520_addr);
wire [0:0] memory_commands_bank520_p0_address_group0_1_valid = (memory_commands_blk3000001_c2_s43_bank520_en | memory_commands_blk3000001_c2_s45_bank520_en);
wire [10:0] memory_commands_bank520_p0_address_group0_2_value = (memory_commands_bank520_p0_address_group0_0_valid ? memory_commands_bank520_p0_address_group0_0_value : memory_commands_bank520_p0_address_group0_1_value);
wire [0:0] memory_commands_bank520_p0_address_group0_2_valid = (memory_commands_bank520_p0_address_group0_0_valid | memory_commands_bank520_p0_address_group0_1_valid);
wire [10:0] memory_commands_bank520_p0_address_0_value = (blk3000001_r0_c2_selected ? memory_commands_bank520_p0_address_group0_2_value : bank520_reset_p0_addr);
wire [0:0] memory_commands_bank520_p0_en = (memory_commands_bank520_p0_address_group0_2_valid | bank520_reset_p0_en);
wire [10:0] memory_commands_bank520_p1_address_0_value = (blk3000001_r0_c2_selected ? direct_out_b3000001_c2_s64_use_e2_exclude_c2_s64 : bank520_reset_p1_addr);
wire [5:0] memory_commands_bank520_p1_data_0_value = (blk3000001_r0_c2_selected ? mem_store_b3000001_c2_s66_wdata : 6'd0);
wire [0:0] memory_commands_bank520_p1_en = (memory_commands_blk3000001_c2_s66_bank520_en | bank520_reset_p0_en);
wire [10:0] memory_commands_bank524_p0_address_0_value = (blk3000001_r0_c2_selected ? memory_commands_blk3000001_c2_s48_bank524_addr : bank524_reset_p0_addr);
wire [0:0] memory_commands_bank524_p0_en = (memory_commands_blk3000001_c2_s48_bank524_en | bank524_reset_p0_en);
wire [10:0] memory_commands_bank524_p1_address_group0_0_value = (memory_commands_blk3000001_c2_s54_bank524_en ? memory_commands_blk3000001_c2_s54_bank524_addr : pipeline_b1_v4105_g0_read_e2_w11u);
wire [0:0] memory_commands_bank524_p1_address_group0_0_valid = (memory_commands_blk3000001_c2_s54_bank524_en | memory_commands_blk3000001_c2_s56_bank524_en);
wire [10:0] memory_commands_bank524_p1_address_group0_1_value = (memory_commands_blk3000001_c2_s58_bank524_en ? memory_commands_blk3000001_c2_s58_bank524_addr : direct_out_b3000001_c2_s29_use_e2_exclude_c2_s29);
wire [0:0] memory_commands_bank524_p1_address_group0_1_valid = (memory_commands_blk3000001_c2_s58_bank524_en | memory_commands_blk3000001_c2_s59_bank524_en);
wire [10:0] memory_commands_bank524_p1_address_group0_2_value = (memory_commands_blk3000001_c2_s60_bank524_en ? pipeline_b1_v4105_g0_read_e2_w11u : memory_commands_blk3000001_c2_s62_bank524_addr);
wire [0:0] memory_commands_bank524_p1_address_group0_2_valid = (memory_commands_blk3000001_c2_s60_bank524_en | memory_commands_blk3000001_c2_s62_bank524_en);
wire [10:0] memory_commands_bank524_p1_address_group0_3_value = (memory_commands_bank524_p1_address_group0_0_valid ? memory_commands_bank524_p1_address_group0_0_value : memory_commands_bank524_p1_address_group0_1_value);
wire [0:0] memory_commands_bank524_p1_address_group0_3_valid = (memory_commands_bank524_p1_address_group0_0_valid | memory_commands_bank524_p1_address_group0_1_valid);
wire [10:0] memory_commands_bank524_p1_address_group0_4_value = (memory_commands_bank524_p1_address_group0_3_valid ? memory_commands_bank524_p1_address_group0_3_value : memory_commands_bank524_p1_address_group0_2_value);
wire [0:0] memory_commands_bank524_p1_address_group0_4_valid = (memory_commands_bank524_p1_address_group0_3_valid | memory_commands_bank524_p1_address_group0_2_valid);
wire [10:0] memory_commands_bank524_p1_address_0_value = (blk3000001_r0_c2_selected ? memory_commands_bank524_p1_address_group0_4_value : bank524_reset_p1_addr);
wire [5:0] memory_commands_bank524_p1_data_group0_0_value = (memory_commands_blk3000001_c2_s54_bank524_en ? mem_store_b3000001_c2_s54_wdata : mem_store_b3000001_c2_s56_wdata);
wire [5:0] memory_commands_bank524_p1_data_group0_1_value = (memory_commands_blk3000001_c2_s58_bank524_en ? mem_store_b3000001_c2_s58_wdata : mem_store_b3000001_c2_s59_wdata);
wire [5:0] memory_commands_bank524_p1_data_group0_2_value = (memory_commands_blk3000001_c2_s60_bank524_en ? mem_store_b3000001_c2_s60_wdata : mem_store_b3000001_c2_s62_wdata);
wire [5:0] memory_commands_bank524_p1_data_group0_3_value = (memory_commands_bank524_p1_address_group0_0_valid ? memory_commands_bank524_p1_data_group0_0_value : memory_commands_bank524_p1_data_group0_1_value);
wire [5:0] memory_commands_bank524_p1_data_group0_4_value = (memory_commands_bank524_p1_address_group0_3_valid ? memory_commands_bank524_p1_data_group0_3_value : memory_commands_bank524_p1_data_group0_2_value);
wire [5:0] memory_commands_bank524_p1_data_0_value = (blk3000001_r0_c2_selected ? memory_commands_bank524_p1_data_group0_4_value : 6'd0);
wire [0:0] memory_commands_bank524_p1_en = (memory_commands_bank524_p1_address_group0_4_valid | bank524_reset_p0_en);
assign bank_258_p0_en = memory_commands_bank258_p0_en;
assign bank_258_p0_addr = memory_commands_bank258_p0_address_bm225;
assign bank_258_p0_wdata = memory_commands_bank258_p0_data_bm225;
assign bank_258_p1_en = memory_commands_blk3000001_c1_s123_bank258_en;
assign bank_517_p1_en = memory_commands_blk3000001_c1_s79_bank517_en;
assign bank_520_p0_en = memory_commands_bank520_p0_en;
assign bank_520_p0_addr = memory_commands_bank520_p0_address_0_value;
assign bank_520_p1_en = memory_commands_bank520_p1_en;
assign bank_520_p1_we = memory_commands_bank520_p1_en;
assign bank_520_p1_addr = memory_commands_bank520_p1_address_0_value;
assign bank_520_p1_wdata = memory_commands_bank520_p1_data_0_value;
assign bank_524_p0_en = memory_commands_bank524_p0_en;
assign bank_524_p0_addr = memory_commands_bank524_p0_address_0_value;
assign bank_524_p1_en = memory_commands_bank524_p1_en;
assign bank_524_p1_we = memory_commands_bank524_p1_en;
assign bank_524_p1_addr = memory_commands_bank524_p1_address_0_value;
assign bank_524_p1_wdata = memory_commands_bank524_p1_data_0_value;
`ifndef SYNTHESIS
`ifndef SIDERIX_DISABLE_SCHEDULE_ASSERTIONS
wire bank_258_p0_command_conflict_n0 = (((((((((memory_commands_blk3000000_c0_s0_bank258_en) && (((memory_commands_blk3000000_c0_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c1_s0_bank258_en) && (((memory_commands_blk3000000_c1_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c2_s0_bank258_en) && (((memory_commands_blk3000000_c2_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c3_s0_bank258_en) && (((memory_commands_blk3000000_c3_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c4_s0_bank258_en) && (((memory_commands_blk3000000_c4_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c5_s0_bank258_en) && (((memory_commands_blk3000000_c5_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c6_s0_bank258_en) && (((memory_commands_blk3000000_c6_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c7_s0_bank258_en) && (((memory_commands_blk3000000_c7_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c8_s0_bank258_en) && (((memory_commands_blk3000000_c8_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c9_s0_bank258_en) && (((memory_commands_blk3000000_c9_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c10_s0_bank258_en) && (((memory_commands_blk3000000_c10_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c11_s0_bank258_en) && (((memory_commands_blk3000000_c11_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c12_s0_bank258_en) && (((memory_commands_blk3000000_c12_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c13_s0_bank258_en) && (((memory_commands_blk3000000_c13_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c14_s0_bank258_en) && (((memory_commands_blk3000000_c14_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c15_s0_bank258_en) && (((memory_commands_blk3000000_c15_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n1 = (((((((((memory_commands_blk3000000_c16_s0_bank258_en) && (((memory_commands_blk3000000_c16_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c17_s0_bank258_en) && (((memory_commands_blk3000000_c17_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c18_s0_bank258_en) && (((memory_commands_blk3000000_c18_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c19_s0_bank258_en) && (((memory_commands_blk3000000_c19_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c20_s0_bank258_en) && (((memory_commands_blk3000000_c20_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c21_s0_bank258_en) && (((memory_commands_blk3000000_c21_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c22_s0_bank258_en) && (((memory_commands_blk3000000_c22_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c23_s0_bank258_en) && (((memory_commands_blk3000000_c23_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c24_s0_bank258_en) && (((memory_commands_blk3000000_c24_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c25_s0_bank258_en) && (((memory_commands_blk3000000_c25_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c26_s0_bank258_en) && (((memory_commands_blk3000000_c26_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c27_s0_bank258_en) && (((memory_commands_blk3000000_c27_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c28_s0_bank258_en) && (((memory_commands_blk3000000_c28_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c29_s0_bank258_en) && (((memory_commands_blk3000000_c29_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c30_s0_bank258_en) && (((memory_commands_blk3000000_c30_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c31_s0_bank258_en) && (((memory_commands_blk3000000_c31_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n2 = (((((((((memory_commands_blk3000000_c32_s0_bank258_en) && (((memory_commands_blk3000000_c32_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c33_s0_bank258_en) && (((memory_commands_blk3000000_c33_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c34_s0_bank258_en) && (((memory_commands_blk3000000_c34_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c35_s0_bank258_en) && (((memory_commands_blk3000000_c35_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c36_s0_bank258_en) && (((memory_commands_blk3000000_c36_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c37_s0_bank258_en) && (((memory_commands_blk3000000_c37_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c38_s0_bank258_en) && (((memory_commands_blk3000000_c38_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c39_s0_bank258_en) && (((memory_commands_blk3000000_c39_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c40_s0_bank258_en) && (((memory_commands_blk3000000_c40_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c41_s0_bank258_en) && (((memory_commands_blk3000000_c41_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c42_s0_bank258_en) && (((memory_commands_blk3000000_c42_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c43_s0_bank258_en) && (((memory_commands_blk3000000_c43_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c44_s0_bank258_en) && (((memory_commands_blk3000000_c44_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c45_s0_bank258_en) && (((memory_commands_blk3000000_c45_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c46_s0_bank258_en) && (((memory_commands_blk3000000_c46_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c47_s0_bank258_en) && (((memory_commands_blk3000000_c47_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n3 = (((((((((memory_commands_blk3000000_c48_s0_bank258_en) && (((memory_commands_blk3000000_c48_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c49_s0_bank258_en) && (((memory_commands_blk3000000_c49_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c50_s0_bank258_en) && (((memory_commands_blk3000000_c50_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c51_s0_bank258_en) && (((memory_commands_blk3000000_c51_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c52_s0_bank258_en) && (((memory_commands_blk3000000_c52_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c53_s0_bank258_en) && (((memory_commands_blk3000000_c53_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c54_s0_bank258_en) && (((memory_commands_blk3000000_c54_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c55_s0_bank258_en) && (((memory_commands_blk3000000_c55_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c56_s0_bank258_en) && (((memory_commands_blk3000000_c56_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c57_s0_bank258_en) && (((memory_commands_blk3000000_c57_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c58_s0_bank258_en) && (((memory_commands_blk3000000_c58_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c59_s0_bank258_en) && (((memory_commands_blk3000000_c59_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c60_s0_bank258_en) && (((memory_commands_blk3000000_c60_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c61_s0_bank258_en) && (((memory_commands_blk3000000_c61_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c62_s0_bank258_en) && (((memory_commands_blk3000000_c62_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c63_s0_bank258_en) && (((memory_commands_blk3000000_c63_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n4 = (((((((((memory_commands_blk3000000_c64_s0_bank258_en) && (((memory_commands_blk3000000_c64_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c65_s0_bank258_en) && (((memory_commands_blk3000000_c65_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c66_s0_bank258_en) && (((memory_commands_blk3000000_c66_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c67_s0_bank258_en) && (((memory_commands_blk3000000_c67_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c68_s0_bank258_en) && (((memory_commands_blk3000000_c68_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c69_s0_bank258_en) && (((memory_commands_blk3000000_c69_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c70_s0_bank258_en) && (((memory_commands_blk3000000_c70_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c71_s0_bank258_en) && (((memory_commands_blk3000000_c71_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c72_s0_bank258_en) && (((memory_commands_blk3000000_c72_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c73_s0_bank258_en) && (((memory_commands_blk3000000_c73_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c74_s0_bank258_en) && (((memory_commands_blk3000000_c74_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c75_s0_bank258_en) && (((memory_commands_blk3000000_c75_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c76_s0_bank258_en) && (((memory_commands_blk3000000_c76_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c77_s0_bank258_en) && (((memory_commands_blk3000000_c77_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c78_s0_bank258_en) && (((memory_commands_blk3000000_c78_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c79_s0_bank258_en) && (((memory_commands_blk3000000_c79_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n5 = (((((((((memory_commands_blk3000000_c80_s0_bank258_en) && (((memory_commands_blk3000000_c80_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c81_s0_bank258_en) && (((memory_commands_blk3000000_c81_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c82_s0_bank258_en) && (((memory_commands_blk3000000_c82_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c83_s0_bank258_en) && (((memory_commands_blk3000000_c83_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c84_s0_bank258_en) && (((memory_commands_blk3000000_c84_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c85_s0_bank258_en) && (((memory_commands_blk3000000_c85_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c86_s0_bank258_en) && (((memory_commands_blk3000000_c86_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c87_s0_bank258_en) && (((memory_commands_blk3000000_c87_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c88_s0_bank258_en) && (((memory_commands_blk3000000_c88_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c89_s0_bank258_en) && (((memory_commands_blk3000000_c89_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c90_s0_bank258_en) && (((memory_commands_blk3000000_c90_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c91_s0_bank258_en) && (((memory_commands_blk3000000_c91_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c92_s0_bank258_en) && (((memory_commands_blk3000000_c92_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c93_s0_bank258_en) && (((memory_commands_blk3000000_c93_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c94_s0_bank258_en) && (((memory_commands_blk3000000_c94_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c95_s0_bank258_en) && (((memory_commands_blk3000000_c95_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n6 = (((((((((memory_commands_blk3000000_c96_s0_bank258_en) && (((memory_commands_blk3000000_c96_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c97_s0_bank258_en) && (((memory_commands_blk3000000_c97_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c98_s0_bank258_en) && (((memory_commands_blk3000000_c98_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c99_s0_bank258_en) && (((memory_commands_blk3000000_c99_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c100_s0_bank258_en) && (((memory_commands_blk3000000_c100_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c101_s0_bank258_en) && (((memory_commands_blk3000000_c101_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c102_s0_bank258_en) && (((memory_commands_blk3000000_c102_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c103_s0_bank258_en) && (((memory_commands_blk3000000_c103_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c104_s0_bank258_en) && (((memory_commands_blk3000000_c104_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c105_s0_bank258_en) && (((memory_commands_blk3000000_c105_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c106_s0_bank258_en) && (((memory_commands_blk3000000_c106_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c107_s0_bank258_en) && (((memory_commands_blk3000000_c107_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c108_s0_bank258_en) && (((memory_commands_blk3000000_c108_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c109_s0_bank258_en) && (((memory_commands_blk3000000_c109_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c110_s0_bank258_en) && (((memory_commands_blk3000000_c110_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c111_s0_bank258_en) && (((memory_commands_blk3000000_c111_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
wire bank_258_p0_command_conflict_n7 = (((((((((memory_commands_blk3000000_c112_s0_bank258_en) && (((memory_commands_blk3000000_c112_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c113_s0_bank258_en) && (((memory_commands_blk3000000_c113_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c114_s0_bank258_en) && (((memory_commands_blk3000000_c114_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c115_s0_bank258_en) && (((memory_commands_blk3000000_c115_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c116_s0_bank258_en) && (((memory_commands_blk3000000_c116_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c117_s0_bank258_en) && (((memory_commands_blk3000000_c117_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c118_s0_bank258_en) && (((memory_commands_blk3000000_c118_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c119_s0_bank258_en) && (((memory_commands_blk3000000_c119_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))) | ((((((((memory_commands_blk3000000_c120_s0_bank258_en) && (((memory_commands_blk3000000_c120_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c121_s0_bank258_en) && (((memory_commands_blk3000000_c121_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c122_s0_bank258_en) && (((memory_commands_blk3000000_c122_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c123_s0_bank258_en) && (((memory_commands_blk3000000_c123_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000000_c124_s0_bank258_en) && (((memory_commands_blk3000000_c124_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c125_s0_bank258_en) && (((memory_commands_blk3000000_c125_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000000_c126_s0_bank258_en) && (((memory_commands_blk3000000_c126_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000000_c127_s0_bank258_en) && (((memory_commands_blk3000000_c127_s0_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((32'd2013818880) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1))))))))))));
always @(posedge clk) begin
    if (rst_n && ((((((((bank_258_p0_command_conflict_n0) | (bank_258_p0_command_conflict_n1))) | (((bank_258_p0_command_conflict_n2) | (bank_258_p0_command_conflict_n3))))) | (((((bank_258_p0_command_conflict_n4) | (bank_258_p0_command_conflict_n5))) | (((bank_258_p0_command_conflict_n6) | (bank_258_p0_command_conflict_n7))))))) | ((memory_commands_blk3000001_c2_s53_bank258_en) && (((memory_commands_blk3000001_c2_s53_bank258_addr) !== bank_258_p0_addr) || ((1'b1) !== memory_commands_bank258_p0_en) || ((1'b1) && (((pipeline_b1_v4133_g1_read_e2_w32u) !== bank_258_p0_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 258 port 0 received conflicting scheduled commands");
    if (rst_n && (((((((((blk3000001_r0_live) && (blk3000001_commit[2])) && ((blk3000001_commit[2] & direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38))) && ((((lreg_b3000001_c1_s101_101) & 11'h7ff) !== bank_520_p0_addr) || ((1'b0) !== bank520_reset_p0_en) || ((1'b0) && (((6'sd0) !== bank_520_p0_wdata))))) | ((((blk3000001_r0_live) && (blk3000001_commit[2])) && ((blk3000001_commit[2] & direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41))) && ((((lreg_b3000001_c1_s101_101) & 11'h7ff) !== bank_520_p0_addr) || ((1'b0) !== bank520_reset_p0_en) || ((1'b0) && (((6'sd0) !== bank_520_p0_wdata))))))) | ((((((blk3000001_r0_live) && (blk3000001_commit[2])) && ((blk3000001_commit[2] & lreg_b3000001_c1_s100_100[capture_b1_c1_s100_row_read_e2_age1_r0]))) && ((((lreg_b3000001_c1_s101_101) & 11'h7ff) !== bank_520_p0_addr) || ((1'b0) !== bank520_reset_p0_en) || ((1'b0) && (((6'sd0) !== bank_520_p0_wdata))))) | ((((blk3000001_r0_live) && (blk3000001_commit[2])) && ((blk3000001_commit[2] & direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44))) && ((((lreg_b3000001_c1_s101_101) & 11'h7ff) !== bank_520_p0_addr) || ((1'b0) !== bank520_reset_p0_en) || ((1'b0) && (((6'sd0) !== bank_520_p0_wdata))))))))) | ((bank520_reset_p0_en) && (((bank520_reset_p0_addr) !== bank_520_p0_addr) || ((1'b1) !== bank520_reset_p0_en) || ((1'b1) && (((6'd0) !== bank_520_p0_wdata) || (('1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 520 port 0 received conflicting scheduled commands");
    if (rst_n && (((bank520_reset_p0_en) && (((bank520_reset_p1_addr) !== bank_520_p1_addr) || ((1'b1) !== bank_520_p1_we) || ((1'b1) && (((6'd0) !== bank_520_p1_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk3000001_c2_s66_bank520_en) && (((direct_out_b3000001_c2_s64_use_e2_exclude_c2_s64) !== bank_520_p1_addr) || ((1'b1) !== bank_520_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s66_wdata) !== bank_520_p1_wdata) || ((1'd1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 520 port 1 received conflicting scheduled commands");
    if (rst_n && ((((blk3000001_r0_live) && (blk3000001_commit[2])) && ((((lreg_b3000001_c1_s101_101) & 11'h7ff) !== bank_524_p0_addr) || ((1'b0) !== bank524_reset_p0_en) || ((1'b0) && (((6'sd0) !== bank_524_p0_wdata))))) | ((bank524_reset_p0_en) && (((bank524_reset_p0_addr) !== bank_524_p0_addr) || ((1'b1) !== bank524_reset_p0_en) || ((1'b1) && (((6'd0) !== bank_524_p0_wdata) || (('1) !== 1'd1)))))))
        $fatal(1, "local-memory bank 524 port 0 received conflicting scheduled commands");
    if (rst_n && (((((((bank524_reset_p0_en) && (((bank524_reset_p1_addr) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((6'd0) !== bank_524_p1_wdata) || (('1) !== 1'd1))))) | ((memory_commands_blk3000001_c2_s54_bank524_en) && (((memory_commands_blk3000001_c2_s54_bank524_addr) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s54_wdata) !== bank_524_p1_wdata) || ((1'd1) !== 1'd1))))))) | ((((memory_commands_blk3000001_c2_s56_bank524_en) && (((pipeline_b1_v4105_g0_read_e2_w11u) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s56_wdata) !== bank_524_p1_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000001_c2_s58_bank524_en) && (((memory_commands_blk3000001_c2_s58_bank524_addr) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s58_wdata) !== bank_524_p1_wdata) || ((1'd1) !== 1'd1))))))))) | ((((((memory_commands_blk3000001_c2_s59_bank524_en) && (((direct_out_b3000001_c2_s29_use_e2_exclude_c2_s29) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s59_wdata) !== bank_524_p1_wdata) || ((1'd1) !== 1'd1))))) | ((memory_commands_blk3000001_c2_s60_bank524_en) && (((pipeline_b1_v4105_g0_read_e2_w11u) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s60_wdata) !== bank_524_p1_wdata) || ((1'd1) !== 1'd1))))))) | ((memory_commands_blk3000001_c2_s62_bank524_en) && (((memory_commands_blk3000001_c2_s62_bank524_addr) !== bank_524_p1_addr) || ((1'b1) !== bank_524_p1_we) || ((1'b1) && (((mem_store_b3000001_c2_s62_wdata) !== bank_524_p1_wdata) || ((1'd1) !== 1'd1)))))))))
        $fatal(1, "local-memory bank 524 port 1 received conflicting scheduled commands");
end
`endif
`endif

// Architectural write networks (one-hot per context row)

// Local completion-value write enables
wire [7:0] lreg_b3000001_c1_s118_118_wd = direct_out_b3000001_c1_s118_use_e1_exclude_c1_s118[7:0];

always @(posedge clk) begin
    if (!scope_reset_n_q) begin
    end else begin
        if (blk3000000_r0_live) begin
        end
        if (blk3000001_r0_live) begin
        end
        if (blk3000000_r0_c127_active) begin
        end
    end
    if (arch_r4132_c0_we) arch_r4132 <= pipeline_b1_v4132_g0_last;
    if (arch_r4132_c0_we) arch_r4133 <= pipeline_b1_v4133_g0_last;
    if (arch_r4132_c0_we) arch_r4134 <= pipeline_b1_v4134_g0_last;
    if (arch_r4132_c0_we) arch_r4135 <= pipeline_b1_v4135_g0_last;
end

always @(posedge clk) begin
    lreg_b3000001_c1_s18_18 <= direct_out_b3000001_c1_s18_use_e1_exclude_c1_s18;
    lreg_b3000001_c1_s24_24 <= direct_out_b3000001_c1_s24_use_e1_exclude_c1_s24;
    lreg_b3000001_c1_s28_28 <= direct_out_b3000001_c1_s28_use_e1_exclude_c1_s28;
    lreg_b3000001_c1_s33_33 <= direct_out_b3000001_c1_s32_use_e1_exclude_c1_s32;
    lreg_b3000001_c1_s39_39 <= direct_out_b3000001_c1_s39_use_e1_exclude_c1_s39;
    lreg_b3000001_c1_s49_49 <= direct_out_b3000001_c1_s49_use_e1_exclude_c1_s49;
    lreg_b3000001_c1_s52_52 <= direct_out_b3000001_c1_s52_use_e1_exclude_c1_s52;
    lreg_b3000001_c1_s71_71 <= direct_out_b3000001_c1_s71_use_e1_exclude_c1_s71;
    lreg_b3000001_c1_s90_90 <= direct_out_b3000001_c1_s90_use_e1_exclude_c1_s90;
    lreg_b3000001_c1_s92_92 <= direct_out_b3000001_c1_s92_use_e1_exclude_c1_s92;
    lreg_b3000001_c1_s99_99 <= direct_out_b3000001_c1_s99_use_e1_exclude_c1_s99;
    if (capture_b1_c1_s100_enable_source_issue) lreg_b3000001_c1_s100_100[capture_b1_c1_s100_enable_source_allocated] <= direct_out_b3000001_c1_s100_use_e1_exclude_c1_s100;
    lreg_b3000001_c1_s101_101 <= pipeline_b1_v4135_g0_read_e1_w11u;
    lreg_b3000001_c1_s109_109 <= direct_out_b3000001_c1_s108_use_e1_exclude_c1_s108;
    if (capture_b1_c1_s115_enable_source_issue) lreg_b3000001_c1_s115_115[capture_b1_c1_s115_enable_source_allocated] <= direct_out_b3000001_c1_s115_use_e1_exclude_c1_s115;
    lreg_b3000001_c1_s118_118 <= lreg_b3000001_c1_s118_118_wd;
    lreg_b3000001_c1_s124_124 <= direct_out_b3000001_c1_s124_use_e1_exclude_c1_s124;
    if (capture_b1_c1_s131_enable_source_issue) lreg_b3000001_c1_s131_131[capture_b1_c1_s131_enable_source_allocated] <= pipeline_b1_v4135_g0_read_e1_w32s;
    if (capture_b1_c1_s132_enable_source_issue) lreg_b3000001_c1_s132_132[capture_b1_c1_s132_enable_source_allocated] <= pipeline_b1_v4132_g0_read_e1_w32s;
    lreg_b3000001_c2_s38_38 <= direct_out_b3000001_c2_s38_use_e2_exclude_c2_s38;
    lreg_b3000001_c2_s41_41 <= direct_out_b3000001_c2_s41_use_e2_exclude_c2_s41;
    lreg_b3000001_c2_s44_44 <= direct_out_b3000001_c2_s44_use_e2_exclude_c2_s44;
    lreg_b3000001_c2_s47_47 <= direct_out_b3000001_c2_s47_use_e2_exclude_c2_s47;
end

    assign control_pin_reset_ready = reset_ready;
endmodule

// Siderix registered integer multiply pipe.
//
// The compiler-visible contract is:
//   issue at cycle C with ce=1
//   dout is the registered completion output at C + PIPE_DEPTH
//
// The low OUT_WIDTH bits match two's-complement wrapping integer multiply.
// Each input carries its authored width and signedness. Unsigned operands
// need a zero sign bit when forming the signed product; these parameters are
// elaboration constants and introduce no runtime selection.
//
// The module has no input register. The multiply is combinational at the
// boundary and PIPE_DEPTH names only output pipeline stages. A new operand pair
// may be accepted every clock; dout for an issue at C appears at C+PIPE_DEPTH.
// No register is reset (`reset` is unused): the schedule observes dout only at
// C+PIPE_DEPTH of an issue, and an idle stage loads zero.

module sgames_video__siderix_int_mul_pipe #(
    parameter integer WIDTH      = 32,
    parameter integer A_WIDTH    = WIDTH,
    parameter integer B_WIDTH    = WIDTH,
    parameter integer A_SIGNED   = 1,
    parameter integer B_SIGNED   = 1,
    parameter integer OUT_WIDTH  = WIDTH,
    parameter integer PIPE_DEPTH = 2
) (
    input  wire             clk,
    input  wire             reset,
    input  wire             ce,
    input  wire [A_WIDTH-1:0] din0,
    input  wire [B_WIDTH-1:0] din1,
    output wire [OUT_WIDTH-1:0] dout
);
    localparam integer ZERO_ON_IDLE = 1;
    localparam integer A_PRODUCT_WIDTH = A_WIDTH + (A_SIGNED ? 0 : 1);
    localparam integer B_PRODUCT_WIDTH = B_WIDTH + (B_SIGNED ? 0 : 1);
    localparam integer PRODUCT_WIDTH = A_PRODUCT_WIDTH + B_PRODUCT_WIDTH;
    localparam integer PIPE_LATENCY = (PIPE_DEPTH < 1) ? 1 : PIPE_DEPTH;

    wire signed [A_PRODUCT_WIDTH-1:0] a_s = din0;
    wire signed [B_PRODUCT_WIDTH-1:0] b_s = din1;
    wire signed [PRODUCT_WIDTH-1:0] product = a_s * b_s;
    wire signed [OUT_WIDTH-1:0]     product_out = product;
    reg         [OUT_WIDTH-1:0]     pipe [0:PIPE_LATENCY-1];
    integer i;

    always @(posedge clk) begin
        if (ce) pipe[0] <= product_out;
        else if (ZERO_ON_IDLE) pipe[0] <= '0;
        for (i = 1; i < PIPE_LATENCY; i = i + 1)
            pipe[i] <= pipe[i-1];
    end

    assign dout = pipe[PIPE_LATENCY-1];
endmodule

module sgames_video__siderix_operator_f0_d1000000001_service3_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    output [31:0] stream_pin_endpoint0_field1,
    output [31:0] stream_pin_endpoint0_field2,
    input [31:0] stream_pin_endpoint0_ingress0,
    input [31:0] stream_pin_endpoint0_ingress1,
    input [31:0] stream_pin_endpoint0_ingress2,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output [2:0] stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output [2:0] stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    input stream_pin_endpoint1_available_next,
    output [2:0] stream_pin_endpoint1_reserved_next,
    output stream_pin_endpoint1_quota_next,
    output [31:0] stream_pin_endpoint1_field0,
    output [31:0] stream_pin_endpoint1_field1
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_spr_in;
    string siderix_stream_layer_out;
    `endif
    // M14 kernel interface contract:
//   param `spr_in` (in, stream [96b, 3 field(s), 12B storage], axis, data=96b) → stream `spr_in`
//   param `layer_out` (out, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `layer_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk1_admission_first_q = 1'd1;
reg blk1_token_first_s0 = 1'd0;
reg blk1_token_first_s1 = 1'd0;
reg blk1_token_first_s2 = 1'd0;
reg blk1_token_first_s3 = 1'd0;
reg blk1_token_first_s4 = 1'd0;
reg blk1_token_last_token_s0 = 1'd0;
reg blk1_token_last_token_s1 = 1'd0;
reg blk1_token_last_token_s2 = 1'd0;
reg blk1_token_last_token_s3 = 1'd0;
reg blk1_token_last_token_s4 = 1'd0;
reg blk1_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk1_r0_token_q = 1'd0;
reg [4:0] blk1_valid_q = 5'd0;
reg stream_capture_b1_c0_p0_full_r0 = 1'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg [2:0] stream_reserved_p1 = 3'd0;
reg capture_b1_c1_s23_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s23_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s23_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s24_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s24_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s24_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s26_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s26_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s26_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s27_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s27_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s27_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s30_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s30_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s30_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s32_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s32_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s32_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s59_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s59_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s59_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s91_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s91_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s91_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s92_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s92_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s92_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s93_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s93_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s93_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s103_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s103_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s103_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c1_s104_enable_source_r0_next_q = 1'd0;
reg capture_b1_c1_s104_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c1_s104_enable_source_r0_age1_q = 1'd0;
reg [1:0] capture_b1_c1_s163_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b1_c1_s163_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b1_c1_s163_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b1_c1_s163_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b1_c1_s168_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b1_c1_s168_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b1_c1_s168_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b1_c1_s168_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b1_c1_s171_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b1_c1_s171_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b1_c1_s171_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b1_c1_s171_enable_source_r0_age2_q = 2'd0;
reg [1:0] capture_b1_c1_s176_enable_source_r0_next_q = 2'd0;
reg [1:0] capture_b1_c1_s176_enable_source_r0_age0_q = 2'd0;
reg [1:0] capture_b1_c1_s176_enable_source_r0_age1_q = 2'd0;
reg [1:0] capture_b1_c1_s176_enable_source_r0_age2_q = 2'd0;
reg capture_b1_c2_s7_enable_source_r0_next_q = 1'd0;
reg capture_b1_c2_s7_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c2_s7_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c2_s13_enable_source_r0_next_q = 1'd0;
reg capture_b1_c2_s13_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c2_s13_enable_source_r0_age1_q = 1'd0;
reg [31:0] pipeline_b1_v4098_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4099_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4100_g0_q = 32'd0;
wire blk1_admission_first = blk1_admission_first_q;
wire blk1_r0_preparation;
wire blk1_r0_admit;
wire blk1_r0_preparation_next;
wire blk1_r0_live = blk1_r0_token_q;
wire blk1_r0_c1_active = (blk1_r0_live & (((blk1_valid_q >> 3'd0) & 1'b1) != 1'b0));
wire blk1_r0_c2_active = (blk1_r0_live & (((blk1_valid_q >> 3'd1) & 1'b1) != 1'b0));
wire blk1_r0_c3_active = (blk1_r0_live & (((blk1_valid_q >> 3'd2) & 1'b1) != 1'b0));
wire blk1_r0_c4_active = (blk1_r0_live & (((blk1_valid_q >> 3'd3) & 1'b1) != 1'b0));
wire blk1_r0_c5_active = (blk1_r0_live & (((blk1_valid_q >> 3'd4) & 1'b1) != 1'b0));
wire blk1_r0_c0_selected = (blk1_r0_admit & blk1_r0_live);
wire blk1_r0_c1_selected = (blk1_r0_c1_active & blk1_r0_live);
wire blk1_r0_c2_selected = (blk1_r0_c2_active & blk1_r0_live);
wire blk1_r0_c3_selected = (blk1_r0_c3_active & blk1_r0_live);
wire blk1_r0_c4_selected = (blk1_r0_c4_active & blk1_r0_live);
wire blk1_r0_c5_selected = (blk1_r0_c5_active & blk1_r0_live);
wire [5:0] blk1_commit = {blk1_r0_c5_selected, blk1_r0_c4_selected, blk1_r0_c3_selected, blk1_r0_c2_selected, blk1_r0_c1_selected, blk1_r0_c0_selected};
wire [15:0] direct_out_b1_c1_s0_use_e1_exclude_c1_s0;
wire [7:0] direct_out_b1_c1_s1_use_e1_exclude_c1_s1 = direct_out_b1_c1_s0_use_e1_exclude_c1_s0[7:0];
wire [31:0] direct_out_b1_c1_s2_use_e1_exclude_c1_s2;
wire [25:0] direct_out_b1_c1_s3_use_e1_exclude_c1_s3 = (direct_out_b1_c1_s2_use_e1_exclude_c1_s2 >> 6);
wire [4:0] direct_out_b1_c1_s4_use_e1_exclude_c1_s4 = direct_out_b1_c1_s3_use_e1_exclude_c1_s3[4:0];
wire [19:0] direct_out_b1_c1_s7_use_e1_exclude_c1_s7;
wire [10:0] direct_out_b1_c1_s8_use_e1_exclude_c1_s8 = direct_out_b1_c1_s7_use_e1_exclude_c1_s7[10:0];
wire [4:0] direct_out_b1_c1_s9_use_e1_exclude_c1_s9 = (direct_out_b1_c1_s8_use_e1_exclude_c1_s8 >> 6);
wire [8:0] direct_out_b1_c1_s12_use_e1_exclude_c1_s12 = ({{1{1'b0}}, direct_out_b1_c1_s1_use_e1_exclude_c1_s1} << 1);
wire [11:0] direct_out_b1_c1_s13_use_e1_exclude_c1_s13 = ({{1{1'b0}}, direct_out_b1_c1_s8_use_e1_exclude_c1_s8} + 12'd29);
wire [5:0] direct_out_b1_c1_s14_use_e1_exclude_c1_s14 = (direct_out_b1_c1_s13_use_e1_exclude_c1_s13 >> 6);
wire [4:0] direct_out_b1_c1_s15_use_e1_exclude_c1_s15 = direct_out_b1_c1_s14_use_e1_exclude_c1_s14[4:0];
wire [31:0] direct_out_b1_c1_s16_use_e1_exclude_c1_s16;
wire [31:0] direct_out_b1_c1_s18_use_e1_exclude_c1_s18 = (direct_out_b1_c1_s16_use_e1_exclude_c1_s16 + 32'd31);
wire [25:0] direct_out_b1_c1_s19_use_e1_exclude_c1_s19 = (direct_out_b1_c1_s18_use_e1_exclude_c1_s18 >> 6);
wire [4:0] direct_out_b1_c1_s20_use_e1_exclude_c1_s20 = direct_out_b1_c1_s19_use_e1_exclude_c1_s19[4:0];
wire [3:0] direct_out_b1_c1_s23_use_e1_exclude_c1_s23 = (direct_out_b1_c1_s8_use_e1_exclude_c1_s8 >> 7);
wire [3:0] direct_out_b1_c1_s24_use_e1_exclude_c1_s24 = (direct_out_b1_c1_s4_use_e1_exclude_c1_s4 >> 1);
wire [25:0] direct_out_b1_c1_s25_use_e1_exclude_c1_s25 = (direct_out_b1_c1_s3_use_e1_exclude_c1_s3 ^ {{21{1'b0}}, direct_out_b1_c1_s9_use_e1_exclude_c1_s9});
wire [5:0] direct_out_b1_c1_s26_use_e1_exclude_c1_s26 = direct_out_b1_c1_s2_use_e1_exclude_c1_s2[5:0];
wire [5:0] direct_out_b1_c1_s27_use_e1_exclude_c1_s27 = direct_out_b1_c1_s7_use_e1_exclude_c1_s7[5:0];
wire [1:0] direct_out_b1_c1_s28_use_e1_exclude_c1_s28 = direct_out_b1_c1_s25_use_e1_exclude_c1_s25[1:0];
wire [20:0] direct_out_b1_c1_s29_use_e1_exclude_c1_s29 = ({{1{1'b0}}, direct_out_b1_c1_s7_use_e1_exclude_c1_s7} + 21'd1);
wire [5:0] direct_out_b1_c1_s30_use_e1_exclude_c1_s30 = direct_out_b1_c1_s29_use_e1_exclude_c1_s29[5:0];
wire [1:0] direct_out_b1_c1_s31_use_e1_exclude_c1_s31;
wire direct_out_b1_c1_s32_use_e1_exclude_c1_s32 = (!(|{{30{1'b0}}, direct_out_b1_c1_s28_use_e1_exclude_c1_s28}));
wire [5:0] direct_out_b1_c1_s33_use_e1_exclude_c1_s33 = (direct_out_b1_c1_s8_use_e1_exclude_c1_s8 >> 5);
wire [2:0] direct_out_b1_c1_s34_use_e1_exclude_c1_s34 = (direct_out_b1_c1_s8_use_e1_exclude_c1_s8 >> 8);
wire direct_out_b1_c1_s35_use_e1_exclude_c1_s35 = ($unsigned({{30{1'b0}}, direct_out_b1_c1_s31_use_e1_exclude_c1_s31}) == $unsigned(32'd1));
wire [3:0] direct_out_b1_c1_s36_use_e1_exclude_c1_s36 = ({{1{1'b0}}, direct_out_b1_c1_s34_use_e1_exclude_c1_s34} + 4'd2);
wire [5:0] direct_out_b1_c1_s37_use_e1_exclude_c1_s37 = ({{1{1'b0}}, direct_out_b1_c1_s9_use_e1_exclude_c1_s9} + 6'd12);
wire [4:0] direct_out_b1_c1_s38_use_e1_exclude_c1_s38 = ({{1{1'b0}}, direct_out_b1_c1_s23_use_e1_exclude_c1_s23} + 5'd6);
wire [7:0] direct_out_b1_c1_s39_use_e1_exclude_c1_s39 = (8'd236 - {{3{1'b0}}, direct_out_b1_c1_s9_use_e1_exclude_c1_s9});
wire [7:0] direct_out_b1_c1_s40_use_e1_exclude_c1_s40 = (8'd241 - {{3{1'b0}}, direct_out_b1_c1_s9_use_e1_exclude_c1_s9});
wire [7:0] direct_out_b1_c1_s41_use_e1_exclude_c1_s41 = (8'd250 - {{4{1'b0}}, direct_out_b1_c1_s23_use_e1_exclude_c1_s23});
wire [6:0] direct_out_b1_c1_s42_use_e1_exclude_c1_s42 = ({{1{1'b0}}, direct_out_b1_c1_s33_use_e1_exclude_c1_s33} + 7'd20);
wire [3:0] direct_out_b1_c1_s43_use_e1_exclude_c1_s43 = (direct_out_b1_c1_s35_use_e1_exclude_c1_s35 ? 4'd14 : 4'd5);
wire [3:0] direct_out_b1_c1_s44_use_e1_exclude_c1_s44 = (direct_out_b1_c1_s35_use_e1_exclude_c1_s35 ? 4'd7 : 4'd8);
wire direct_out_b1_c1_s45_use_e1_exclude_c1_s45 = ($unsigned({{30{1'b0}}, direct_out_b1_c1_s31_use_e1_exclude_c1_s31}) == $unsigned(32'd3));
wire [6:0] direct_out_b1_c1_s46_use_e1_exclude_c1_s46 = (direct_out_b1_c1_s35_use_e1_exclude_c1_s35 ? {{3{1'b0}}, direct_out_b1_c1_s36_use_e1_exclude_c1_s36} : direct_out_b1_c1_s42_use_e1_exclude_c1_s42);
wire [7:0] direct_out_b1_c1_s47_use_e1_exclude_c1_s47 = (direct_out_b1_c1_s45_use_e1_exclude_c1_s45 ? direct_out_b1_c1_s39_use_e1_exclude_c1_s39 : {{4{1'b0}}, direct_out_b1_c1_s36_use_e1_exclude_c1_s36});
wire [7:0] direct_out_b1_c1_s48_use_e1_exclude_c1_s48 = (direct_out_b1_c1_s45_use_e1_exclude_c1_s45 ? direct_out_b1_c1_s40_use_e1_exclude_c1_s40 : {{2{1'b0}}, direct_out_b1_c1_s37_use_e1_exclude_c1_s37});
wire [7:0] direct_out_b1_c1_s49_use_e1_exclude_c1_s49 = (direct_out_b1_c1_s45_use_e1_exclude_c1_s45 ? direct_out_b1_c1_s41_use_e1_exclude_c1_s41 : {{3{1'b0}}, direct_out_b1_c1_s38_use_e1_exclude_c1_s38});
wire [5:0] direct_out_b1_c1_s50_use_e1_exclude_c1_s50 = ({{2{1'b0}}, direct_out_b1_c1_s43_use_e1_exclude_c1_s43} + {{1{1'b0}}, direct_out_b1_c1_s9_use_e1_exclude_c1_s9});
wire [4:0] direct_out_b1_c1_s51_use_e1_exclude_c1_s51 = ({{1{1'b0}}, direct_out_b1_c1_s44_use_e1_exclude_c1_s44} + {{1{1'b0}}, direct_out_b1_c1_s23_use_e1_exclude_c1_s23});
wire direct_out_b1_c1_s52_use_e1_exclude_c1_s52;
wire [7:0] direct_out_b1_c1_s53_use_e1_exclude_c1_s53 = (direct_out_b1_c1_s52_use_e1_exclude_c1_s52 ? {{2{1'b0}}, direct_out_b1_c1_s50_use_e1_exclude_c1_s50} : direct_out_b1_c1_s47_use_e1_exclude_c1_s47);
wire [7:0] direct_out_b1_c1_s54_use_e1_exclude_c1_s54 = (direct_out_b1_c1_s52_use_e1_exclude_c1_s52 ? {{3{1'b0}}, direct_out_b1_c1_s51_use_e1_exclude_c1_s51} : direct_out_b1_c1_s48_use_e1_exclude_c1_s48);
wire [7:0] direct_out_b1_c1_s55_use_e1_exclude_c1_s55 = (direct_out_b1_c1_s52_use_e1_exclude_c1_s52 ? {{1{1'b0}}, direct_out_b1_c1_s46_use_e1_exclude_c1_s46} : direct_out_b1_c1_s49_use_e1_exclude_c1_s49);
wire [8:0] direct_out_b1_c1_s56_use_e1_exclude_c1_s56 = ({{4{1'b0}}, direct_out_b1_c1_s14_use_e1_exclude_c1_s14[4:0]} << 4);
wire [23:0] direct_out_b1_c1_s57_use_e1_exclude_c1_s57 = ({{16{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53} << 16);
wire [15:0] direct_out_b1_c1_s58_use_e1_exclude_c1_s58 = ({{8{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54} << 8);
wire [9:0] direct_out_b1_c1_s59_use_e1_exclude_c1_s59 = ({{5{1'b0}}, direct_out_b1_c1_s15_use_e1_exclude_c1_s15} + {{1{1'b0}}, direct_out_b1_c1_s56_use_e1_exclude_c1_s56});
wire [8:0] direct_out_b1_c1_s60_use_e1_exclude_c1_s60 = ({{1{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53} + 9'd484);
wire [8:0] direct_out_b1_c1_s61_use_e1_exclude_c1_s61 = ({{1{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54} + 9'd492);
wire [8:0] direct_out_b1_c1_s62_use_e1_exclude_c1_s62 = ({{1{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55} + 9'd504);
wire direct_out_b1_c1_s63_use_e1_exclude_c1_s63 = ($unsigned(32'd199) < $unsigned({{24{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53}));
wire [24:0] direct_out_b1_c1_s64_use_e1_exclude_c1_s64 = ({{1{1'b0}}, direct_out_b1_c1_s57_use_e1_exclude_c1_s57} + 25'd3670016);
wire direct_out_b1_c1_s65_use_e1_exclude_c1_s65 = ($unsigned(32'd187) < $unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}));
wire [16:0] direct_out_b1_c1_s66_use_e1_exclude_c1_s66 = ({{1{1'b0}}, direct_out_b1_c1_s58_use_e1_exclude_c1_s58} + 17'd17408);
wire [8:0] direct_out_b1_c1_s67_use_e1_exclude_c1_s67 = ({{1{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53} + 9'd490);
wire [8:0] direct_out_b1_c1_s68_use_e1_exclude_c1_s68 = ({{1{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54} + 9'd494);
wire [8:0] direct_out_b1_c1_s69_use_e1_exclude_c1_s69 = ({{1{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55} + 9'd502);
wire direct_out_b1_c1_s70_use_e1_exclude_c1_s70 = ($unsigned(32'd219) < $unsigned({{24{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53}));
wire [24:0] direct_out_b1_c1_s71_use_e1_exclude_c1_s71 = ({{1{1'b0}}, direct_out_b1_c1_s57_use_e1_exclude_c1_s57} + 25'd2359296);
wire direct_out_b1_c1_s72_use_e1_exclude_c1_s72 = ($unsigned(32'd235) < $unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}));
wire [16:0] direct_out_b1_c1_s73_use_e1_exclude_c1_s73 = ({{1{1'b0}}, direct_out_b1_c1_s58_use_e1_exclude_c1_s58} + 17'd5120);
wire direct_out_b1_c1_s74_use_e1_exclude_c1_s74 = ($unsigned(32'd221) < $unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}));
wire [16:0] direct_out_b1_c1_s75_use_e1_exclude_c1_s75 = ({{1{1'b0}}, direct_out_b1_c1_s58_use_e1_exclude_c1_s58} + 17'd8704);
wire direct_out_b1_c1_s76_use_e1_exclude_c1_s76 = ($unsigned(32'd229) < $unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}));
wire [16:0] direct_out_b1_c1_s77_use_e1_exclude_c1_s77 = ({{1{1'b0}}, direct_out_b1_c1_s58_use_e1_exclude_c1_s58} + 17'd6656);
wire direct_out_b1_c1_s78_use_e1_exclude_c1_s78 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53}) < $unsigned({{23{(($signed(direct_out_b1_c1_s60_use_e1_exclude_c1_s60) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s60_use_e1_exclude_c1_s60}));
wire direct_out_b1_c1_s79_use_e1_exclude_c1_s79 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}) < $unsigned({{23{(($signed(direct_out_b1_c1_s61_use_e1_exclude_c1_s61) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s61_use_e1_exclude_c1_s61}));
wire direct_out_b1_c1_s80_use_e1_exclude_c1_s80 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55}) < $unsigned({{23{(($signed(direct_out_b1_c1_s62_use_e1_exclude_c1_s62) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s62_use_e1_exclude_c1_s62}));
wire [24:0] direct_out_b1_c1_s81_use_e1_exclude_c1_s81 = (direct_out_b1_c1_s63_use_e1_exclude_c1_s63 ? 25'd16711680 : direct_out_b1_c1_s64_use_e1_exclude_c1_s64);
wire [16:0] direct_out_b1_c1_s82_use_e1_exclude_c1_s82 = (direct_out_b1_c1_s65_use_e1_exclude_c1_s65 ? 17'd65280 : direct_out_b1_c1_s66_use_e1_exclude_c1_s66);
wire direct_out_b1_c1_s83_use_e1_exclude_c1_s83 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53}) < $unsigned({{23{(($signed(direct_out_b1_c1_s67_use_e1_exclude_c1_s67) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s67_use_e1_exclude_c1_s67}));
wire direct_out_b1_c1_s84_use_e1_exclude_c1_s84 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}) < $unsigned({{23{(($signed(direct_out_b1_c1_s68_use_e1_exclude_c1_s68) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s68_use_e1_exclude_c1_s68}));
wire direct_out_b1_c1_s85_use_e1_exclude_c1_s85 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55}) < $unsigned({{23{(($signed(direct_out_b1_c1_s69_use_e1_exclude_c1_s69) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s69_use_e1_exclude_c1_s69}));
wire [24:0] direct_out_b1_c1_s86_use_e1_exclude_c1_s86 = (direct_out_b1_c1_s70_use_e1_exclude_c1_s70 ? 25'd16711680 : direct_out_b1_c1_s71_use_e1_exclude_c1_s71);
wire [16:0] direct_out_b1_c1_s87_use_e1_exclude_c1_s87 = (direct_out_b1_c1_s72_use_e1_exclude_c1_s72 ? 17'd65280 : direct_out_b1_c1_s73_use_e1_exclude_c1_s73);
wire [16:0] direct_out_b1_c1_s88_use_e1_exclude_c1_s88 = (direct_out_b1_c1_s74_use_e1_exclude_c1_s74 ? 17'd65280 : direct_out_b1_c1_s75_use_e1_exclude_c1_s75);
wire [16:0] direct_out_b1_c1_s89_use_e1_exclude_c1_s89 = (direct_out_b1_c1_s76_use_e1_exclude_c1_s76 ? 17'd65280 : direct_out_b1_c1_s77_use_e1_exclude_c1_s77);
wire [31:0] direct_out_b1_c1_s90_use_e1_exclude_c1_s90 = (direct_out_b1_c1_s2_use_e1_exclude_c1_s2 + 32'd1);
wire [5:0] direct_out_b1_c1_s91_use_e1_exclude_c1_s91 = direct_out_b1_c1_s90_use_e1_exclude_c1_s90[5:0];
wire [2:0] direct_out_b1_c1_s92_use_e1_exclude_c1_s92 = (direct_out_b1_c1_s15_use_e1_exclude_c1_s15 >> 2);
wire [2:0] direct_out_b1_c1_s93_use_e1_exclude_c1_s93 = (direct_out_b1_c1_s20_use_e1_exclude_c1_s20 >> 2);
wire [8:0] direct_out_b1_c1_s94_use_e1_exclude_c1_s94 = ({{1{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53} + 9'd442);
wire [8:0] direct_out_b1_c1_s95_use_e1_exclude_c1_s95 = ({{1{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54} + 9'd462);
wire [8:0] direct_out_b1_c1_s96_use_e1_exclude_c1_s96 = ({{1{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55} + 9'd492);
wire direct_out_b1_c1_s97_use_e1_exclude_c1_s97 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55}) < $unsigned(32'd167));
wire [23:0] direct_out_b1_c1_s98_use_e1_exclude_c1_s98 = (direct_out_b1_c1_s57_use_e1_exclude_c1_s57 + 24'd393216);
wire direct_out_b1_c1_s99_use_e1_exclude_c1_s99 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55}) < $unsigned(32'd239));
wire [23:0] direct_out_b1_c1_s100_use_e1_exclude_c1_s100 = (direct_out_b1_c1_s57_use_e1_exclude_c1_s57 + 24'd786432);
wire direct_out_b1_c1_s101_use_e1_exclude_c1_s101 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55}) < $unsigned(32'd211));
wire [5:0] direct_out_b1_c1_s103_use_e1_exclude_c1_s103 = direct_out_b1_c1_s18_use_e1_exclude_c1_s18[5:0];
wire [5:0] direct_out_b1_c1_s104_use_e1_exclude_c1_s104 = direct_out_b1_c1_s13_use_e1_exclude_c1_s13[5:0];
wire direct_out_b1_c1_s105_use_e1_exclude_c1_s105 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s53_use_e1_exclude_c1_s53}) < $unsigned({{23{(($signed(direct_out_b1_c1_s94_use_e1_exclude_c1_s94) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s94_use_e1_exclude_c1_s94}));
wire direct_out_b1_c1_s106_use_e1_exclude_c1_s106 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s54_use_e1_exclude_c1_s54}) < $unsigned({{23{(($signed(direct_out_b1_c1_s95_use_e1_exclude_c1_s95) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s95_use_e1_exclude_c1_s95}));
wire direct_out_b1_c1_s107_use_e1_exclude_c1_s107 = ($unsigned({{24{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55}) < $unsigned({{23{(($signed(direct_out_b1_c1_s96_use_e1_exclude_c1_s96) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c1_s96_use_e1_exclude_c1_s96}));
wire [7:0] direct_out_b1_c1_s108_use_e1_exclude_c1_s108 = (direct_out_b1_c1_s78_use_e1_exclude_c1_s78 ? 8'd0 : direct_out_b1_c1_s60_use_e1_exclude_c1_s60[7:0]);
wire [23:0] direct_out_b1_c1_s109_use_e1_exclude_c1_s109 = ({{16{1'b0}}, direct_out_b1_c1_s108_use_e1_exclude_c1_s108} << 16);
wire [7:0] direct_out_b1_c1_s110_use_e1_exclude_c1_s110 = (direct_out_b1_c1_s79_use_e1_exclude_c1_s79 ? 8'd0 : direct_out_b1_c1_s61_use_e1_exclude_c1_s61[7:0]);
wire [15:0] direct_out_b1_c1_s111_use_e1_exclude_c1_s111 = ({{8{1'b0}}, direct_out_b1_c1_s110_use_e1_exclude_c1_s110} << 8);
wire [7:0] direct_out_b1_c1_s112_use_e1_exclude_c1_s112 = (direct_out_b1_c1_s80_use_e1_exclude_c1_s80 ? 8'd0 : direct_out_b1_c1_s62_use_e1_exclude_c1_s62[7:0]);
wire [23:0] direct_out_b1_c1_s113_use_e1_exclude_c1_s113 = ({{16{1'b0}}, direct_out_b1_c1_s112_use_e1_exclude_c1_s112} | direct_out_b1_c1_s109_use_e1_exclude_c1_s109);
wire [24:0] direct_out_b1_c1_s114_use_e1_exclude_c1_s114 = (direct_out_b1_c1_s81_use_e1_exclude_c1_s81 | {{8{1'b0}}, direct_out_b1_c1_s82_use_e1_exclude_c1_s82});
wire [7:0] direct_out_b1_c1_s115_use_e1_exclude_c1_s115 = (direct_out_b1_c1_s97_use_e1_exclude_c1_s97 ? direct_out_b1_c1_s55_use_e1_exclude_c1_s55 : 8'd167);
wire [24:0] direct_out_b1_c1_s116_use_e1_exclude_c1_s116 = (direct_out_b1_c1_s114_use_e1_exclude_c1_s114 | {{17{1'b0}}, direct_out_b1_c1_s115_use_e1_exclude_c1_s115});
wire [31:0] direct_out_b1_c1_s117_use_e1_exclude_c1_s117;
wire [5:0] direct_out_b1_c1_s118_use_e1_exclude_c1_s118 = direct_out_b1_c1_s117_use_e1_exclude_c1_s117[5:0];
wire [7:0] direct_out_b1_c1_s119_use_e1_exclude_c1_s119 = (direct_out_b1_c1_s83_use_e1_exclude_c1_s83 ? 8'd0 : direct_out_b1_c1_s67_use_e1_exclude_c1_s67[7:0]);
wire [7:0] direct_out_b1_c1_s120_use_e1_exclude_c1_s120 = (direct_out_b1_c1_s84_use_e1_exclude_c1_s84 ? 8'd0 : direct_out_b1_c1_s68_use_e1_exclude_c1_s68[7:0]);
wire [7:0] direct_out_b1_c1_s121_use_e1_exclude_c1_s121 = (direct_out_b1_c1_s85_use_e1_exclude_c1_s85 ? 8'd0 : direct_out_b1_c1_s69_use_e1_exclude_c1_s69[7:0]);
wire [7:0] direct_out_b1_c1_s122_use_e1_exclude_c1_s122 = (direct_out_b1_c1_s99_use_e1_exclude_c1_s99 ? direct_out_b1_c1_s55_use_e1_exclude_c1_s55 : 8'd239);
wire [7:0] direct_out_b1_c1_s123_use_e1_exclude_c1_s123 = (direct_out_b1_c1_s101_use_e1_exclude_c1_s101 ? direct_out_b1_c1_s55_use_e1_exclude_c1_s55 : 8'd211);
wire [23:0] direct_out_b1_c1_s124_use_e1_exclude_c1_s124 = ({{7{1'b0}}, direct_out_b1_c1_s89_use_e1_exclude_c1_s89} | direct_out_b1_c1_s100_use_e1_exclude_c1_s100);
wire [23:0] direct_out_b1_c1_s125_use_e1_exclude_c1_s125 = (direct_out_b1_c1_s124_use_e1_exclude_c1_s124 | {{16{1'b0}}, direct_out_b1_c1_s123_use_e1_exclude_c1_s123});
wire [24:0] direct_out_b1_c1_s126_use_e1_exclude_c1_s126 = (direct_out_b1_c1_s86_use_e1_exclude_c1_s86 | {{8{1'b0}}, direct_out_b1_c1_s87_use_e1_exclude_c1_s87});
wire [24:0] direct_out_b1_c1_s127_use_e1_exclude_c1_s127 = (direct_out_b1_c1_s126_use_e1_exclude_c1_s126 | {{17{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55});
wire [23:0] direct_out_b1_c1_s128_use_e1_exclude_c1_s128 = ({{7{1'b0}}, direct_out_b1_c1_s88_use_e1_exclude_c1_s88} | direct_out_b1_c1_s98_use_e1_exclude_c1_s98);
wire [23:0] direct_out_b1_c1_s129_use_e1_exclude_c1_s129 = (direct_out_b1_c1_s128_use_e1_exclude_c1_s128 | {{16{1'b0}}, direct_out_b1_c1_s122_use_e1_exclude_c1_s122});
wire [23:0] direct_out_b1_c1_s130_use_e1_exclude_c1_s130 = ({{16{1'b0}}, direct_out_b1_c1_s119_use_e1_exclude_c1_s119} << 16);
wire [15:0] direct_out_b1_c1_s131_use_e1_exclude_c1_s131 = ({{8{1'b0}}, direct_out_b1_c1_s120_use_e1_exclude_c1_s120} << 8);
wire [23:0] direct_out_b1_c1_s132_use_e1_exclude_c1_s132 = ({{16{1'b0}}, direct_out_b1_c1_s121_use_e1_exclude_c1_s121} | direct_out_b1_c1_s130_use_e1_exclude_c1_s130);
wire [5:0] direct_out_b1_c1_s133_use_e1_exclude_c1_s133;
wire [4:0] direct_out_b1_c1_s134_use_e1_exclude_c1_s134;
wire direct_out_b1_c1_s135_use_e1_exclude_c1_s135 = direct_out_b1_c1_s134_use_e1_exclude_c1_s134[0];
wire [31:0] direct_out_b1_c1_s136_use_e1_exclude_c1_s136;
wire [11:0] direct_out_b1_c1_s137_use_e1_exclude_c1_s137 = (direct_out_b1_c1_s136_use_e1_exclude_c1_s136[11:0] & 12'd4080);
wire [3:0] direct_out_b1_c1_s138_use_e1_exclude_c1_s138 = direct_out_b1_c1_s7_use_e1_exclude_c1_s7[3:0];
wire [11:0] direct_out_b1_c1_s139_use_e1_exclude_c1_s139 = (direct_out_b1_c1_s137_use_e1_exclude_c1_s137 | {{8{1'b0}}, direct_out_b1_c1_s138_use_e1_exclude_c1_s138});
wire [7:0] direct_out_b1_c1_s141_use_e1_exclude_c1_s141 = (direct_out_b1_c1_s105_use_e1_exclude_c1_s105 ? 8'd0 : direct_out_b1_c1_s94_use_e1_exclude_c1_s94[7:0]);
wire [23:0] direct_out_b1_c1_s142_use_e1_exclude_c1_s142 = ({{16{1'b0}}, direct_out_b1_c1_s141_use_e1_exclude_c1_s141} << 16);
wire [7:0] direct_out_b1_c1_s143_use_e1_exclude_c1_s143 = (direct_out_b1_c1_s106_use_e1_exclude_c1_s106 ? 8'd0 : direct_out_b1_c1_s95_use_e1_exclude_c1_s95[7:0]);
wire [15:0] direct_out_b1_c1_s144_use_e1_exclude_c1_s144 = ({{8{1'b0}}, direct_out_b1_c1_s143_use_e1_exclude_c1_s143} << 8);
wire [7:0] direct_out_b1_c1_s145_use_e1_exclude_c1_s145 = (direct_out_b1_c1_s107_use_e1_exclude_c1_s107 ? 8'd0 : direct_out_b1_c1_s96_use_e1_exclude_c1_s96[7:0]);
wire [23:0] direct_out_b1_c1_s146_use_e1_exclude_c1_s146 = ({{16{1'b0}}, direct_out_b1_c1_s145_use_e1_exclude_c1_s145} | direct_out_b1_c1_s142_use_e1_exclude_c1_s142);
wire [23:0] direct_out_b1_c1_s147_use_e1_exclude_c1_s147 = (direct_out_b1_c1_s35_use_e1_exclude_c1_s35 ? 24'd16770728 : 24'd14479103);
wire direct_out_b1_c1_s148_use_e1_exclude_c1_s148 = ($unsigned({{30{1'b0}}, direct_out_b1_c1_s31_use_e1_exclude_c1_s31}) == $unsigned(32'd2));
wire [23:0] direct_out_b1_c1_s149_use_e1_exclude_c1_s149 = ({{8{1'b0}}, direct_out_b1_c1_s111_use_e1_exclude_c1_s111} | direct_out_b1_c1_s113_use_e1_exclude_c1_s113);
wire [24:0] direct_out_b1_c1_s150_use_e1_exclude_c1_s150 = (direct_out_b1_c1_s116_use_e1_exclude_c1_s116 + 25'd88);
wire direct_out_b1_c1_s151_use_e1_exclude_c1_s151 = (!(|{{26{1'b0}}, direct_out_b1_c1_s118_use_e1_exclude_c1_s118}));
wire direct_out_b1_c1_s152_use_e1_exclude_c1_s152 = (!(|{{26{1'b0}}, direct_out_b1_c1_s27_use_e1_exclude_c1_s27}));
wire [23:0] direct_out_b1_c1_s153_use_e1_exclude_c1_s153 = (direct_out_b1_c1_s125_use_e1_exclude_c1_s125 + 24'd44);
wire [24:0] direct_out_b1_c1_s154_use_e1_exclude_c1_s154 = (direct_out_b1_c1_s127_use_e1_exclude_c1_s127 + 25'd4);
wire [23:0] direct_out_b1_c1_s155_use_e1_exclude_c1_s155 = (direct_out_b1_c1_s129_use_e1_exclude_c1_s129 + 24'd16);
wire [23:0] direct_out_b1_c1_s156_use_e1_exclude_c1_s156 = ({{8{1'b0}}, direct_out_b1_c1_s131_use_e1_exclude_c1_s131} | direct_out_b1_c1_s132_use_e1_exclude_c1_s132);
wire [1:0] direct_out_b1_c1_s157_use_e1_exclude_c1_s157 = direct_out_b1_c1_s133_use_e1_exclude_c1_s133[1:0];
wire [3:0] direct_out_b1_c1_s158_use_e1_exclude_c1_s158 = (direct_out_b1_c1_s134_use_e1_exclude_c1_s134 >> 1);
wire direct_out_b1_c1_s159_use_e1_exclude_c1_s159 = direct_out_b1_c1_s158_use_e1_exclude_c1_s158[0];
wire [15:0] direct_out_b1_c1_s160_use_e1_exclude_c1_s160 = (direct_out_b1_c1_s58_use_e1_exclude_c1_s58 | {{8{1'b0}}, direct_out_b1_c1_s55_use_e1_exclude_c1_s55});
wire [23:0] direct_out_b1_c1_s161_use_e1_exclude_c1_s161 = ({{8{1'b0}}, direct_out_b1_c1_s144_use_e1_exclude_c1_s144} | direct_out_b1_c1_s146_use_e1_exclude_c1_s146);
wire [23:0] direct_out_b1_c1_s162_use_e1_exclude_c1_s162 = (direct_out_b1_c1_s148_use_e1_exclude_c1_s148 ? 24'd12124123 : direct_out_b1_c1_s147_use_e1_exclude_c1_s147);
wire [24:0] direct_out_b1_c1_s163_use_e1_exclude_c1_s163 = (direct_out_b1_c1_s45_use_e1_exclude_c1_s45 ? {{1{1'b0}}, direct_out_b1_c1_s149_use_e1_exclude_c1_s149} : direct_out_b1_c1_s150_use_e1_exclude_c1_s150);
wire direct_out_b1_c1_s164_use_e1_exclude_c1_s164 = (direct_out_b1_c1_s152_use_e1_exclude_c1_s152 | direct_out_b1_c1_s151_use_e1_exclude_c1_s151);
wire [24:0] direct_out_b1_c1_s165_use_e1_exclude_c1_s165 = (direct_out_b1_c1_s35_use_e1_exclude_c1_s35 ? direct_out_b1_c1_s154_use_e1_exclude_c1_s154 : {{1{1'b0}}, direct_out_b1_c1_s153_use_e1_exclude_c1_s153});
wire [23:0] direct_out_b1_c1_s166_use_e1_exclude_c1_s166 = (direct_out_b1_c1_s45_use_e1_exclude_c1_s45 ? direct_out_b1_c1_s156_use_e1_exclude_c1_s156 : direct_out_b1_c1_s155_use_e1_exclude_c1_s155);
wire direct_out_b1_c1_s167_use_e1_exclude_c1_s167 = ($unsigned({{30{1'b0}}, direct_out_b1_c1_s157_use_e1_exclude_c1_s157}) == $unsigned(32'd1));
wire [23:0] direct_out_b1_c1_s168_use_e1_exclude_c1_s168 = (direct_out_b1_c1_s57_use_e1_exclude_c1_s57 | {{8{1'b0}}, direct_out_b1_c1_s160_use_e1_exclude_c1_s160});
wire [2:0] direct_out_b1_c1_s169_use_e1_exclude_c1_s169 = (direct_out_b1_c1_s134_use_e1_exclude_c1_s134 >> 2);
wire direct_out_b1_c1_s170_use_e1_exclude_c1_s170 = direct_out_b1_c1_s169_use_e1_exclude_c1_s169[0];
wire [23:0] direct_out_b1_c1_s171_use_e1_exclude_c1_s171 = (direct_out_b1_c1_s45_use_e1_exclude_c1_s45 ? direct_out_b1_c1_s161_use_e1_exclude_c1_s161 : direct_out_b1_c1_s162_use_e1_exclude_c1_s162);
wire [24:0] direct_out_b1_c1_s172_use_e1_exclude_c1_s172 = (direct_out_b1_c1_s52_use_e1_exclude_c1_s52 ? direct_out_b1_c1_s165_use_e1_exclude_c1_s165 : {{1{1'b0}}, direct_out_b1_c1_s166_use_e1_exclude_c1_s166});
wire direct_out_b1_c1_s173_use_e1_exclude_c1_s173 = (direct_out_b1_c1_s167_use_e1_exclude_c1_s167 & direct_out_b1_c1_s164_use_e1_exclude_c1_s164);
wire [1:0] direct_out_b1_c1_s174_use_e1_exclude_c1_s174 = (direct_out_b1_c1_s134_use_e1_exclude_c1_s134 >> 3);
wire direct_out_b1_c1_s175_use_e1_exclude_c1_s175 = direct_out_b1_c1_s174_use_e1_exclude_c1_s174[0];
wire direct_out_b1_c1_s176_use_e1_exclude_c1_s176 = (!(|{{30{1'b0}}, direct_out_b1_c1_s157_use_e1_exclude_c1_s157}));
wire [15:0] direct_out_b1_c1_s178_use_e1_exclude_c1_s178;
wire [17:0] direct_out_b1_c1_s179_use_e1_exclude_c1_s179 = ({{16{1'b0}}, direct_out_b1_c1_s31_use_e1_exclude_c1_s31} << 16);
wire [21:0] direct_out_b1_c1_s180_use_e1_exclude_c1_s180;
wire [19:0] direct_out_b1_c1_s181_use_e1_exclude_c1_s181 = (direct_out_b1_c1_s180_use_e1_exclude_c1_s180[19:0] & 20'd786432);
wire [31:0] direct_out_b1_c1_s182_use_e1_exclude_c1_s182;
wire [20:0] direct_out_b1_c1_s183_use_e1_exclude_c1_s183 = (direct_out_b1_c1_s182_use_e1_exclude_c1_s182[20:0] & 21'd1048576);
wire [29:0] direct_out_b1_c1_s184_use_e1_exclude_c1_s184;
wire [23:0] direct_out_b1_c1_s185_use_e1_exclude_c1_s185 = (direct_out_b1_c1_s184_use_e1_exclude_c1_s184[23:0] & 24'd14680064);
wire [23:0] direct_out_b1_c1_s186_use_e1_exclude_c1_s186 = ({{8{1'b0}}, direct_out_b1_c1_s178_use_e1_exclude_c1_s178} | direct_out_b1_c1_s185_use_e1_exclude_c1_s185);
wire [19:0] direct_out_b1_c1_s188_use_e1_exclude_c1_s188 = ({{2{1'b0}}, direct_out_b1_c1_s179_use_e1_exclude_c1_s179} | direct_out_b1_c1_s181_use_e1_exclude_c1_s181);
wire [31:0] direct_out_b1_c2_s1_use_e2_exclude_c2_s1;
wire [27:0] direct_out_b1_c2_s2_use_e2_exclude_c2_s2 = (direct_out_b1_c2_s1_use_e2_exclude_c2_s1 >> 4);
wire [31:0] direct_out_b1_c2_s3_use_e2_exclude_c2_s3;
wire [23:0] direct_out_b1_c2_s4_use_e2_exclude_c2_s4 = (direct_out_b1_c2_s3_use_e2_exclude_c2_s3 >> 8);
wire [31:0] direct_out_b1_c2_s5_use_e2_exclude_c2_s5;
wire [15:0] direct_out_b1_c2_s6_use_e2_exclude_c2_s6 = (direct_out_b1_c2_s5_use_e2_exclude_c2_s5 >> 16);
wire [31:0] direct_out_b1_c2_s8_use_e2_exclude_c2_s8;
wire [31:0] direct_out_b1_c2_s9_use_e2_exclude_c2_s9 = ({{6{(($signed(direct_out_b1_c2_s8_use_e2_exclude_c2_s8[25:0]) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1_c2_s8_use_e2_exclude_c2_s8[25:0]} << 6);
wire [7:0] direct_out_b1_c2_s10_use_e2_exclude_c2_s10 = (direct_out_b1_c2_s9_use_e2_exclude_c2_s9[7:0] & 8'd192);
wire [10:0] direct_out_b1_c3_s0_use_e3_exclude_c3_s0;
wire [5:0] direct_out_b1_c3_s1_use_e3_exclude_c3_s1 = direct_out_b1_c3_s0_use_e3_exclude_c3_s0[5:0];
wire [10:0] direct_out_b1_c3_s2_use_e3_exclude_c3_s2;
wire [5:0] direct_out_b1_c3_s3_use_e3_exclude_c3_s3 = direct_out_b1_c3_s2_use_e3_exclude_c3_s2[5:0];
wire [5:0] direct_out_b1_c3_s4_use_e3_exclude_c3_s4;
wire [5:0] direct_out_b1_c3_s5_use_e3_exclude_c3_s5;
wire direct_out_b1_c3_s6_use_e3_exclude_c3_s6;
wire [6:0] direct_out_b1_c3_s7_use_e3_exclude_c3_s7 = ({{1{1'b0}}, direct_out_b1_c3_s5_use_e3_exclude_c3_s5} + 7'd1);
wire direct_out_b1_c3_s8_use_e3_exclude_c3_s8;
wire [5:0] direct_out_b1_c3_s9_use_e3_exclude_c3_s9 = direct_out_b1_c3_s7_use_e3_exclude_c3_s7[5:0];
wire direct_out_b1_c3_s10_use_e3_exclude_c3_s10;
wire direct_out_b1_c3_s11_use_e3_exclude_c3_s11;
wire direct_out_b1_c3_s12_use_e3_exclude_c3_s12;
wire direct_out_b1_c3_s13_use_e3_exclude_c3_s13;
wire direct_out_b1_c3_s14_use_e3_exclude_c3_s14 = (direct_out_b1_c3_s10_use_e3_exclude_c3_s10 | direct_out_b1_c3_s6_use_e3_exclude_c3_s6);
wire direct_out_b1_c3_s15_use_e3_exclude_c3_s15;
wire direct_out_b1_c3_s16_use_e3_exclude_c3_s16;
wire direct_out_b1_c3_s17_use_e3_exclude_c3_s17 = (!direct_out_b1_c3_s14_use_e3_exclude_c3_s14);
wire direct_out_b1_c3_s18_use_e3_exclude_c3_s18 = (direct_out_b1_c3_s11_use_e3_exclude_c3_s11 & direct_out_b1_c3_s13_use_e3_exclude_c3_s13);
wire direct_out_b1_c3_s19_use_e3_exclude_c3_s19 = (direct_out_b1_c3_s16_use_e3_exclude_c3_s16 & direct_out_b1_c3_s15_use_e3_exclude_c3_s15);
wire direct_out_b1_c3_s20_use_e3_exclude_c3_s20 = (direct_out_b1_c3_s17_use_e3_exclude_c3_s17 & direct_out_b1_c3_s18_use_e3_exclude_c3_s18);
wire [6:0] direct_out_b1_c3_s21_use_e3_exclude_c3_s21 = ({{1{1'b0}}, direct_out_b1_c3_s4_use_e3_exclude_c3_s4} + 7'd1);
wire [5:0] direct_out_b1_c3_s22_use_e3_exclude_c3_s22 = direct_out_b1_c3_s21_use_e3_exclude_c3_s21[5:0];
wire direct_out_b1_c3_s23_use_e3_exclude_c3_s23 = (direct_out_b1_c3_s19_use_e3_exclude_c3_s19 | direct_out_b1_c3_s20_use_e3_exclude_c3_s20);
wire direct_out_b1_c3_s24_use_e3_exclude_c3_s24;
wire direct_out_b1_c3_s25_use_e3_exclude_c3_s25 = (!direct_out_b1_c3_s23_use_e3_exclude_c3_s23);
wire direct_out_b1_c3_s26_use_e3_exclude_c3_s26;
wire [10:0] direct_out_b1_c3_s27_use_e3_exclude_c3_s27;
wire [5:0] direct_out_b1_c3_s28_use_e3_exclude_c3_s28 = direct_out_b1_c3_s27_use_e3_exclude_c3_s27[5:0];
wire [10:0] direct_out_b1_c3_s29_use_e3_exclude_c3_s29;
wire [5:0] direct_out_b1_c3_s30_use_e3_exclude_c3_s30 = direct_out_b1_c3_s29_use_e3_exclude_c3_s29[5:0];
wire direct_out_b1_c3_s31_use_e3_exclude_c3_s31;
wire direct_out_b1_c3_s32_use_e3_exclude_c3_s32 = (direct_out_b1_c3_s14_use_e3_exclude_c3_s14 & direct_out_b1_c3_s18_use_e3_exclude_c3_s18);
wire direct_out_b1_c3_s33_use_e3_exclude_c3_s33 = (direct_out_b1_c3_s24_use_e3_exclude_c3_s24 & direct_out_b1_c3_s13_use_e3_exclude_c3_s13);
wire direct_out_b1_c3_s34_use_e3_exclude_c3_s34 = (direct_out_b1_c3_s25_use_e3_exclude_c3_s25 | direct_out_b1_c3_s26_use_e3_exclude_c3_s26);
wire direct_out_b1_c3_s37_use_e3_exclude_c3_s37 = (direct_out_b1_c3_s33_use_e3_exclude_c3_s33 | direct_out_b1_c3_s23_use_e3_exclude_c3_s23);
wire direct_out_b1_c3_s38_use_e3_exclude_c3_s38 = (direct_out_b1_c3_s32_use_e3_exclude_c3_s32 & direct_out_b1_c3_s10_use_e3_exclude_c3_s10);
wire direct_out_b1_c3_s39_use_e3_exclude_c3_s39 = (direct_out_b1_c3_s34_use_e3_exclude_c3_s34 | direct_out_b1_c3_s31_use_e3_exclude_c3_s31);
wire direct_out_b1_c3_s40_use_e3_exclude_c3_s40;
wire direct_out_b1_c3_s41_use_e3_exclude_c3_s41;
wire direct_out_b1_c3_s42_use_e3_exclude_c3_s42 = (direct_out_b1_c3_s40_use_e3_exclude_c3_s40 & direct_out_b1_c3_s41_use_e3_exclude_c3_s41);
wire direct_out_b1_c3_s43_use_e3_exclude_c3_s43 = (direct_out_b1_c3_s8_use_e3_exclude_c3_s8 & direct_out_b1_c3_s12_use_e3_exclude_c3_s12);
wire direct_out_b1_c3_s44_use_e3_exclude_c3_s44 = (direct_out_b1_c3_s43_use_e3_exclude_c3_s43 | direct_out_b1_c3_s42_use_e3_exclude_c3_s42);
wire [31:0] direct_out_b1_c4_s0_use_e4_exclude_c4_s0;
wire [24:0] direct_out_b1_c4_s4_use_e4_exclude_c4_s4;
wire [31:0] direct_out_b1_c4_s5_use_e4_exclude_c4_s5 = {{7{1'b0}}, direct_out_b1_c4_s4_use_e4_exclude_c4_s4};
wire [4:0] blk1_valid_next_use_e0 = (((blk1_valid_q & (5'd31 ^ ({{4{1'b0}}, blk1_r0_c4_selected} << 3))) << 1) | {{4{1'b0}}, blk1_r0_admit});
wire [31:0] pipeline_b1_v4098_g0_read_e1_w32u = pipeline_b1_v4098_g0_q;
wire [31:0] pipeline_b1_v4098_g0_read_e1_w32s = pipeline_b1_v4098_g0_q;
wire [27:0] pipeline_b1_v4098_g0_read_e1_w28u = pipeline_b1_v4098_g0_q;
wire [15:0] pipeline_b1_v4098_g0_read_e1_w16u = pipeline_b1_v4098_g0_q;
wire [5:0] pipeline_b1_v4099_g0_read_e1_w6u = pipeline_b1_v4099_g0_q;
wire [31:0] pipeline_b1_v4100_g0_read_e1_w32u = pipeline_b1_v4100_g0_q;
wire [4:0] pipeline_b1_v4100_g0_read_e1_w5u = pipeline_b1_v4100_g0_q;
wire [23:0] pipeline_b1_v4100_g0_read_e1_w24u = pipeline_b1_v4100_g0_q;
wire blk1_r0_live_next = (blk1_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
wire stream_capture_b1_c0_p0_take_r0;
wire stream_capture_b1_c0_p0_admission_ready_r0 = (stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0);
wire input_capture_p0_next_owner = (((blk1_r0_preparation_next & stream_pin_endpoint1_available_next) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1_r0_admit)))) ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire [2:0] stream_reserved_p1_next = ((stream_reserved_p1 + {{2{1'b0}}, blk1_r0_admit}) - {{2{1'b0}}, blk1_r0_c4_selected});
wire [2:0] endpoint1_reserved = stream_reserved_p1;
wire capture_b1_c1_s23_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s23_enable_source_r0_next = capture_b1_c1_s23_enable_source_r0_next_q;
wire capture_b1_c1_s23_row_read_e3_age2_r0 = capture_b1_c1_s23_enable_source_r0_age1_q;
wire capture_b1_c1_s23_enable_source_allocated = (capture_b1_c1_s23_enable_source_issue ? capture_b1_c1_s23_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s24_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s24_enable_source_r0_next = capture_b1_c1_s24_enable_source_r0_next_q;
wire capture_b1_c1_s24_row_read_e3_age2_r0 = capture_b1_c1_s24_enable_source_r0_age1_q;
wire capture_b1_c1_s24_enable_source_allocated = (capture_b1_c1_s24_enable_source_issue ? capture_b1_c1_s24_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s26_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s26_enable_source_r0_next = capture_b1_c1_s26_enable_source_r0_next_q;
wire capture_b1_c1_s26_row_read_e3_age2_r0 = capture_b1_c1_s26_enable_source_r0_age1_q;
wire capture_b1_c1_s26_enable_source_allocated = (capture_b1_c1_s26_enable_source_issue ? capture_b1_c1_s26_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s27_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s27_enable_source_r0_next = capture_b1_c1_s27_enable_source_r0_next_q;
wire capture_b1_c1_s27_row_read_e3_age2_r0 = capture_b1_c1_s27_enable_source_r0_age1_q;
wire capture_b1_c1_s27_enable_source_allocated = (capture_b1_c1_s27_enable_source_issue ? capture_b1_c1_s27_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s30_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s30_enable_source_r0_next = capture_b1_c1_s30_enable_source_r0_next_q;
wire capture_b1_c1_s30_row_read_e3_age2_r0 = capture_b1_c1_s30_enable_source_r0_age1_q;
wire capture_b1_c1_s30_enable_source_allocated = (capture_b1_c1_s30_enable_source_issue ? capture_b1_c1_s30_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s32_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s32_enable_source_r0_next = capture_b1_c1_s32_enable_source_r0_next_q;
wire capture_b1_c1_s32_row_read_e3_age2_r0 = capture_b1_c1_s32_enable_source_r0_age1_q;
wire capture_b1_c1_s32_enable_source_allocated = (capture_b1_c1_s32_enable_source_issue ? capture_b1_c1_s32_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s59_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s59_enable_source_r0_next = capture_b1_c1_s59_enable_source_r0_next_q;
wire capture_b1_c1_s59_row_read_e3_age2_r0 = capture_b1_c1_s59_enable_source_r0_age1_q;
wire capture_b1_c1_s59_enable_source_allocated = (capture_b1_c1_s59_enable_source_issue ? capture_b1_c1_s59_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s91_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s91_enable_source_r0_next = capture_b1_c1_s91_enable_source_r0_next_q;
wire capture_b1_c1_s91_row_read_e3_age2_r0 = capture_b1_c1_s91_enable_source_r0_age1_q;
wire capture_b1_c1_s91_enable_source_allocated = (capture_b1_c1_s91_enable_source_issue ? capture_b1_c1_s91_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s92_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s92_enable_source_r0_next = capture_b1_c1_s92_enable_source_r0_next_q;
wire capture_b1_c1_s92_row_read_e3_age2_r0 = capture_b1_c1_s92_enable_source_r0_age1_q;
wire capture_b1_c1_s92_enable_source_allocated = (capture_b1_c1_s92_enable_source_issue ? capture_b1_c1_s92_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s93_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s93_enable_source_r0_next = capture_b1_c1_s93_enable_source_r0_next_q;
wire capture_b1_c1_s93_row_read_e3_age2_r0 = capture_b1_c1_s93_enable_source_r0_age1_q;
wire capture_b1_c1_s93_enable_source_allocated = (capture_b1_c1_s93_enable_source_issue ? capture_b1_c1_s93_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s103_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s103_enable_source_r0_next = capture_b1_c1_s103_enable_source_r0_next_q;
wire capture_b1_c1_s103_row_read_e3_age2_r0 = capture_b1_c1_s103_enable_source_r0_age1_q;
wire capture_b1_c1_s103_enable_source_allocated = (capture_b1_c1_s103_enable_source_issue ? capture_b1_c1_s103_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s104_enable_source_issue = blk1_commit[1];
wire capture_b1_c1_s104_enable_source_r0_next = capture_b1_c1_s104_enable_source_r0_next_q;
wire capture_b1_c1_s104_row_read_e3_age2_r0 = capture_b1_c1_s104_enable_source_r0_age1_q;
wire capture_b1_c1_s104_enable_source_allocated = (capture_b1_c1_s104_enable_source_issue ? capture_b1_c1_s104_enable_source_r0_next : 1'd0);
wire capture_b1_c1_s163_enable_source_issue = blk1_commit[1];
wire [1:0] capture_b1_c1_s163_enable_source_r0_next = capture_b1_c1_s163_enable_source_r0_next_q;
wire [1:0] capture_b1_c1_s163_row_read_e4_age3_r0 = capture_b1_c1_s163_enable_source_r0_age2_q;
wire [1:0] capture_b1_c1_s163_enable_source_allocated = (capture_b1_c1_s163_enable_source_issue ? capture_b1_c1_s163_enable_source_r0_next : 2'd0);
wire capture_b1_c1_s168_enable_source_issue = blk1_commit[1];
wire [1:0] capture_b1_c1_s168_enable_source_r0_next = capture_b1_c1_s168_enable_source_r0_next_q;
wire [1:0] capture_b1_c1_s168_row_read_e2_age1_r0 = capture_b1_c1_s168_enable_source_r0_age0_q;
wire [1:0] capture_b1_c1_s168_row_read_e4_age3_r0 = capture_b1_c1_s168_enable_source_r0_age2_q;
wire [1:0] capture_b1_c1_s168_enable_source_allocated = (capture_b1_c1_s168_enable_source_issue ? capture_b1_c1_s168_enable_source_r0_next : 2'd0);
wire capture_b1_c1_s171_enable_source_issue = blk1_commit[1];
wire [1:0] capture_b1_c1_s171_enable_source_r0_next = capture_b1_c1_s171_enable_source_r0_next_q;
wire [1:0] capture_b1_c1_s171_row_read_e4_age3_r0 = capture_b1_c1_s171_enable_source_r0_age2_q;
wire [1:0] capture_b1_c1_s171_enable_source_allocated = (capture_b1_c1_s171_enable_source_issue ? capture_b1_c1_s171_enable_source_r0_next : 2'd0);
wire capture_b1_c1_s176_enable_source_issue = blk1_commit[1];
wire [1:0] capture_b1_c1_s176_enable_source_r0_next = capture_b1_c1_s176_enable_source_r0_next_q;
wire [1:0] capture_b1_c1_s176_row_read_e4_age3_r0 = capture_b1_c1_s176_enable_source_r0_age2_q;
wire [1:0] capture_b1_c1_s176_enable_source_allocated = (capture_b1_c1_s176_enable_source_issue ? capture_b1_c1_s176_enable_source_r0_next : 2'd0);
wire capture_b1_c2_s7_enable_source_issue = blk1_commit[2];
wire capture_b1_c2_s7_enable_source_r0_next = capture_b1_c2_s7_enable_source_r0_next_q;
wire capture_b1_c2_s7_row_read_e4_age2_r0 = capture_b1_c2_s7_enable_source_r0_age1_q;
wire capture_b1_c2_s7_enable_source_allocated = (capture_b1_c2_s7_enable_source_issue ? capture_b1_c2_s7_enable_source_r0_next : 1'd0);
wire capture_b1_c2_s13_enable_source_issue = blk1_commit[2];
wire capture_b1_c2_s13_enable_source_r0_next = capture_b1_c2_s13_enable_source_r0_next_q;
wire capture_b1_c2_s13_row_read_e4_age2_r0 = capture_b1_c2_s13_enable_source_r0_age1_q;
wire capture_b1_c2_s13_enable_source_allocated = (capture_b1_c2_s13_enable_source_issue ? capture_b1_c2_s13_enable_source_r0_next : 1'd0);
wire [31:0] blk1_write_1_0_4100_data = stream_pin_endpoint0_ingress0[31:0];
wire [31:0] blk1_write_1_0_4098_data = stream_pin_endpoint0_ingress1[31:0];
wire [31:0] blk1_write_1_0_4099_data = stream_pin_endpoint0_ingress2[31:0];
// Stationary architectural register homes (one per
// register x invocation context; never per block).

// FU c0.int_mul__w10__u5__s6__VDSP1[0]
wire [9:0] fu_c0_int_mul__w10__u5__s6__VDSP1_0_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(10),
    .A_WIDTH(5),
    .B_WIDTH(6),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(10),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w10__u5__s6__VDSP1_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s4_use_e1_exclude_c1_s4),
    .din1(6'd23),
    .dout(fu_c0_int_mul__w10__u5__s6__VDSP1_0_y)
);

// FU c0.int_mul__w10__u5__s6__VDSP1[1]
wire [9:0] fu_c0_int_mul__w10__u5__s6__VDSP1_1_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(10),
    .A_WIDTH(5),
    .B_WIDTH(6),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(10),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w10__u5__s6__VDSP1_1 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s9_use_e1_exclude_c1_s9),
    .din1(6'd19),
    .dout(fu_c0_int_mul__w10__u5__s6__VDSP1_1_y)
);

// FU c0.int_mul__w10__u5__s6__VDSP1[2]
wire [9:0] fu_c0_int_mul__w10__u5__s6__VDSP1_2_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(10),
    .A_WIDTH(5),
    .B_WIDTH(6),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(10),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w10__u5__s6__VDSP1_2 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s20_use_e1_exclude_c1_s20),
    .din1(6'd29),
    .dout(fu_c0_int_mul__w10__u5__s6__VDSP1_2_y)
);

// FU c0.int_mul__w11__u5__s7__VDSP1[0]
wire [10:0] fu_c0_int_mul__w11__u5__s7__VDSP1_0_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(11),
    .A_WIDTH(5),
    .B_WIDTH(7),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(11),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w11__u5__s7__VDSP1_0 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s4_use_e1_exclude_c1_s4),
    .din1(7'd37),
    .dout(fu_c0_int_mul__w11__u5__s7__VDSP1_0_y)
);

// FU c0.int_mul__w11__u5__s7__VDSP1[1]
wire [10:0] fu_c0_int_mul__w11__u5__s7__VDSP1_1_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(11),
    .A_WIDTH(5),
    .B_WIDTH(7),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(11),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w11__u5__s7__VDSP1_1 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s9_use_e1_exclude_c1_s9),
    .din1(7'd47),
    .dout(fu_c0_int_mul__w11__u5__s7__VDSP1_1_y)
);

// FU c0.int_mul__w11__u5__s7__VDSP1[2]
wire [10:0] fu_c0_int_mul__w11__u5__s7__VDSP1_2_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(11),
    .A_WIDTH(5),
    .B_WIDTH(7),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(11),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w11__u5__s7__VDSP1_2 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s15_use_e1_exclude_c1_s15),
    .din1(7'd53),
    .dout(fu_c0_int_mul__w11__u5__s7__VDSP1_2_y)
);

// FU c0.int_mul__w11__u5__s7__VDSP1[3]
wire [10:0] fu_c0_int_mul__w11__u5__s7__VDSP1_3_y;
(* use_dsp = "yes" *)
sgames_video__siderix_int_mul_pipe #(
    .WIDTH(11),
    .A_WIDTH(5),
    .B_WIDTH(7),
    .A_SIGNED(0),
    .B_SIGNED(1),
    .OUT_WIDTH(11),
    .PIPE_DEPTH(2)
) u_fu_c0_int_mul__w11__u5__s7__VDSP1_3 (
    .clk(clk),
    .reset(!rst_n),
    .ce(blk1_r0_live),
    .din0(direct_out_b1_c1_s20_use_e1_exclude_c1_s20),
    .din1(7'd43),
    .dout(fu_c0_int_mul__w11__u5__s7__VDSP1_3_y)
);

// bank_0 (4096 words × 32 bits)
wire bank_0_p0_en;
wire signed [31:0] bank_0_p0_wdata = 32'd0;
wire signed [31:0] bank_0_p0_rdata;
wire [11:0] bank_0_p1_addr = 12'd0;
wire signed [31:0] bank_0_p1_wdata = 32'd0;
wire signed [31:0] bank_0_p1_rdata;
sgames_video__siderix_bram_tdp #(.WORD_W(32), .ADDR_W(12), .DEPTH(4096), .READ_LATENCY(1), .USE_XPM(0), .WRITE_GRANULE_W(32), .CLEAR_ON_RESET(0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5555550, 32'h5555550, 32'haabeaa0, 32'haabeaa0, 32'ha03c0a0, 32'ha03c0a0, 32'ha03c0a0, 32'ha03c0a0, 32'hf03c0f0, 32'hf03c0f0, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h28000, 32'h28000, 32'h28000, 32'h428040, 32'h128100, 32'h68400, 32'hff000, 32'h2aaffaaa, 32'h2aaffaaa, 32'hff400, 32'h128100, 32'h428040, 32'h1028040, 32'h28000, 32'h28000, 32'h0, 32'h0, 32'h30000, 32'hfc000, 32'hfc000, 32'h1fd000, 32'h1fd000, 32'h6fe400, 32'h6fe400, 32'h1afe900, 32'h1afe900, 32'h6afea40, 32'h6afea40, 32'h6aaaa40, 32'h5555540, 32'h5555540, 32'h0, 32'h0, 32'h5555540, 32'h5555540, 32'h6aaaa40, 32'h6afea40, 32'h6afea40, 32'h1afe900, 32'h1afe900, 32'h6fe400, 32'h6fe400, 32'h1fd000, 32'h1fd000, 32'hfc000, 32'hfc000, 32'h30000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h554, 32'h5a94, 32'h5aa94, 32'h5aaa94, 32'hfffff94, 32'h3fffff94, 32'hfffff94, 32'h5aaa94, 32'h5aa94, 32'h5a94, 32'h554, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h15500000, 32'h16a50000, 32'h16aa5000, 32'h16aaa500, 32'h16fffff0, 32'h16fffffc, 32'h16fffff0, 32'h16aaa500, 32'h16aa5000, 32'h16a50000, 32'h15500000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1c000000, 32'h1bc00000, 32'h1abc0000, 32'h6abc000, 32'h6abc00, 32'h6abc0, 32'h6abc, 32'h6abc0, 32'h6abc00, 32'h6abc000, 32'h1abc0000, 32'h1bc00000, 32'h1c000000, 32'h0, 32'h0, 32'h14000, 32'h14000, 32'h28000, 32'h28000, 32'h28000, 32'hff000, 32'h16affa94, 32'h16affa94, 32'hff000, 32'h28000, 32'h28000, 32'h28000, 32'h14000, 32'h14000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h28000, 32'hbe000, 32'hbe000, 32'h28000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h44400, 32'h1133100, 32'h4cccc40, 32'h3300310, 32'h4c000c4, 32'h13000030, 32'hc0000c4, 32'h13000030, 32'hc0000c4, 32'h13000310, 32'h4c00cc0, 32'h1333310, 32'h4cc440, 32'h111000, 32'h0, 32'h0, 32'h44000, 32'h111100, 32'h488840, 32'h1222210, 32'h48ff880, 32'h123ffe10, 32'h4bffc84, 32'h123ffe10, 32'h4bffc84, 32'h22ff210, 32'h4888840, 32'h1222100, 32'h444400, 32'h11000, 32'h0, 32'h0, 32'h0, 32'h0, 32'hf003c00, 32'hf003c00, 32'h55555554, 32'haaaaaaa8, 32'hfffffffc, 32'hfffffffc, 32'haaaaaaa8, 32'h55555554, 32'haaaa0000, 32'hffff0000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h3c00f0, 32'h3c00f0, 32'h15555555, 32'h2aaaaaaa, 32'h3fffffff, 32'h3fffffff, 32'h2aaaaaaa, 32'h15555555, 32'haaaa, 32'hffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h0, 32'h0, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h6e4000, 32'h1b900, 32'h1b900, 32'h1b900, 32'h6e4000, 32'h6e4000, 32'h0, 32'hbe000, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'h1be400, 32'hbe000, 32'h3c3c00, 32'h157d7d54, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaffaa4, 32'h2affa80, 32'h2affa80, 32'h2affa80, 32'hf00f00, 32'hf3cf00, 32'hf3cf00, 32'h3c000, 32'h3c000, 32'h3c000, 32'h0, 32'hebe900, 32'hebe900, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hfebe950, 32'hebe900, 32'hebe900, 32'h0, 32'h0, 32'h55555550, 32'h55555550, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hfffffff0, 32'hfffffff0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'hffffffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5555555, 32'h5555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hfffffff, 32'hfffffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55000, 32'h555500, 32'h5aa500, 32'h16aa940, 32'h16aa940, 32'h16aa940, 32'h16aa940, 32'h5aa500, 32'h555500, 32'h55000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55000, 32'h555500, 32'h16aa940, 32'h5aaaa50, 32'h6aaaa90, 32'h16aaaa94, 32'h16beaa94, 32'h16ffaa94, 32'h17ffea94, 32'h7ffea90, 32'h5ffaa50, 32'h17ea940, 32'h555500, 32'h55000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'h5aaaaaa5, 32'h5aaaaaa5, 32'h5affffa5, 32'h5affffa5, 32'h5affffa5, 32'h5affffa5, 32'h5affffa5, 32'h5affffa5, 32'h5affffa5, 32'h5affffa5, 32'h5aaaaaa5, 32'h5aaaaaa5, 32'h55555555, 32'h55555555, 32'h3c000, 32'h3c000, 32'h3c000, 32'h3c000, 32'h23c200, 32'hbc800, 32'h2e000, 32'h3fffbfff, 32'h3ffeefff, 32'hbc800, 32'h23c200, 32'h83c200, 32'h3c000, 32'h3c000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h2a00000, 32'h2aa0000, 32'h2aaa000, 32'h2aaaa00, 32'h2aaaaa0, 32'h2aaaaaa, 32'h3fffff0, 32'h3ffff00, 32'h3fff000, 32'h3ff0000, 32'h3f00000, 32'h0, 32'h0, 32'h0, 32'h0, 32'hffff00, 32'hffff00, 32'hffff00, 32'haa000, 32'haa000, 32'haa000, 32'haaaa00, 32'h5aaaa50, 32'h5aaaa50, 32'h5aaaa50, 32'h5ffff50, 32'hffff00, 32'h0, 32'h0, 32'hf000f00, 32'h2040204, 32'h0, 32'h0, 32'h909090b, 32'h2020203, 32'h0, 32'h0, 32'h9000900, 32'h2040204, 32'h0, 32'h0, 32'h909090b, 32'h2020203, 32'h0, 32'h0, 32'hff00ff00, 32'h22842284, 32'hdb009b00, 32'h22c822c8, 32'he9b9a9bb, 32'h22222223, 32'hda9b9a9b, 32'h22222223, 32'hf900b900, 32'h22842284, 32'hdb009b00, 32'h22c822c8, 32'he9b9a9bb, 32'h22222223, 32'hda9b9a9b, 32'h33333333, 32'hff0fff0f, 32'h2e862e87, 32'hdb009b00, 32'h22c822c8, 32'he9b9a9bb, 32'h262e262f, 32'hda9b9a9b, 32'h22222223, 32'hf909b90b, 32'h2e862e87, 32'hdb009b00, 32'h22c822c8, 32'he9b9a9bb, 32'h262e262f, 32'hda9b9a9b, 32'h33333333, 32'hffffffff, 32'heea6aea7, 32'hdb9a9b9b, 32'heaea6aeb, 32'he9b9a9bb, 32'he6aea6af, 32'hda9b9a9b, 32'hea6aea6b, 32'hf9a9b9ab, 32'heea6aea7, 32'hdb9a9b9b, 32'heaea6aeb, 32'he9b9a9bb, 32'he6aea6af, 32'hda9b9a9b, 32'hffffffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55400000, 32'hfa900000, 32'hfe900000, 32'hffa40000, 32'hbfe40000, 32'haff90000, 32'hfbfd00f0, 32'hfeff40f0, 32'hfebf40f0, 32'hffafd0f0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h555, 32'h1aaf, 32'h1eab, 32'h7faa, 32'h7fea, 32'h1affa, 32'h3c01abff, 32'h3c07aaff, 32'h3c07eaff, 32'h3c1ffbff, 32'hffabd0f0, 32'hffaad0f0, 32'hffea40f0, 32'hfffa40f0, 32'hfbfd00f0, 32'haafd0000, 32'heab40000, 32'hfaa40000, 32'hfe900000, 32'hff900000, 32'h55400000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h3c1bffff, 32'h3c1affff, 32'h3c06bfff, 32'h3c06afff, 32'h3c01abff, 32'h1aaff, 32'h6abf, 32'h7aaf, 32'h1eab, 32'h1faa, 32'h555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55400000, 32'hff900000, 32'hbfd00000, 32'haff400f0, 32'habf400f0, 32'haafd00f0, 32'hfabd00f0, 32'hfeaf40f0, 32'hfeab40f0, 32'hffaad0f0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h555, 32'h1faa, 32'h1fea, 32'h3c006ffa, 32'h3c006bfe, 32'h3c01aaff, 32'h3c01eabf, 32'h3c07faff, 32'h3c07feff, 32'h3c1affff, 32'hffea90f0, 32'hfffa90f0, 32'hfffe40f0, 32'hfeff40f0, 32'hfabd00f0, 32'hfaad00f0, 32'hfea400f0, 32'hffa400f0, 32'hbfd00000, 32'hafd00000, 32'h55400000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h3c1abfff, 32'h3c1aafff, 32'h3c06abff, 32'h3c07aaff, 32'h3c01eabf, 32'h3c01faaf, 32'h3c007eab, 32'h3c007faa, 32'h1fea, 32'h1ffa, 32'h555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'he8000000, 32'he803c010, 32'he803c150, 32'he803c560, 32'he80156a0, 32'he8015aa0, 32'he8056ab0, 32'he8156bf0, 32'he9596fc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'haf, 32'h100f00af, 32'h150f00af, 32'h254f00af, 32'h2a5500af, 32'h2a9500af, 32'h3aa540af, 32'h3fa550af, 32'hfe595af, 32'he9697c00, 32'heaabf000, 32'heaafc000, 32'heabc0000, 32'hebf00000, 32'hebc00000, 32'he8000000, 32'he8000000, 32'he8000000, 32'he8000000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'hf5a5af, 32'h3faaaf, 32'hfeaaf, 32'hfaaf, 32'h3faf, 32'hfaf, 32'haf, 32'haf, 32'haf, 32'haf, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h3c000, 32'h3c000, 32'he803c000, 32'he8014010, 32'he8014150, 32'he8014560, 32'he80156a0, 32'he8015aa0, 32'he8056ab0, 32'he8156bf0, 32'he9596fc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'hf0000, 32'hf0000, 32'hf00af, 32'h100500af, 32'h150500af, 32'h254500af, 32'h2a5500af, 32'h2a9500af, 32'h3aa540af, 32'h3fa550af, 32'hfe595af, 32'he9697c00, 32'heaabf000, 32'heaafc000, 32'heabc0000, 32'hebf00000, 32'hebc00000, 32'he8000000, 32'he8000000, 32'he8000000, 32'he8000000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'hf5a5af, 32'h3faaaf, 32'hfeaaf, 32'hfaaf, 32'h3faf, 32'hfaf, 32'haf, 32'haf, 32'haf, 32'haf, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h40000000, 32'h50000000, 32'h54000000, 32'h95000080, 32'ha5400080, 32'ha9500080, 32'haa543fb0, 32'haa953fb0, 32'heaa57fb0, 32'h5aa95080, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1, 32'h5, 32'h15, 32'h56, 32'h800015a, 32'h800056a, 32'h80015aa, 32'h3bf056aa, 32'h3bf15aab, 32'h3bf56aaf, 32'h815aa95, 32'h5eaa5480, 32'h5aa95080, 32'heaa54000, 32'haa950000, 32'haa540000, 32'ha9500000, 32'ha5400000, 32'h95000000, 32'h54000000, 32'h50000000, 32'h40000000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h856aad5, 32'h815aa95, 32'h56aaf, 32'h15aab, 32'h56aa, 32'h15aa, 32'h56a, 32'h15a, 32'h56, 32'h15, 32'h5, 32'h1, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h40000000, 32'h50000000, 32'h54000000, 32'h95000000, 32'ha5400000, 32'ha9500000, 32'haa540080, 32'haa950080, 32'heaa54080, 32'hfaa97fb0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1, 32'h5, 32'h15, 32'h56, 32'h15a, 32'h56a, 32'h15aa, 32'h80056aa, 32'h8015aab, 32'h8056aaf, 32'h3bf5aabf, 32'hfeaa7fb0, 32'hfaa97fb0, 32'heaa54080, 32'haa950080, 32'haa540080, 32'ha9500000, 32'ha5400000, 32'h95000000, 32'h54000000, 32'h50000000, 32'h40000000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h3bf6aaff, 32'h3bf5aabf, 32'h8056aaf, 32'h8015aab, 32'h80056aa, 32'h15aa, 32'h56a, 32'h15a, 32'h56, 32'h15, 32'h5, 32'h1, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h14000, 32'h14000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h7d000, 32'h7d000, 32'h7d000, 32'h7d000, 32'h7d000, 32'h7d000, 32'h7d000, 32'h7d000, 32'h7d000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h15555554, 32'h15555554, 32'h10000004, 32'h10000004, 32'h10000004, 32'h10000004, 32'h10000004, 32'h10000004, 32'h15555554, 32'h15555554, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h15555554, 32'h1aaa5554, 32'h1aaa0004, 32'h1aaa0004, 32'h1aaa0004, 32'h1aaa0004, 32'h1aaa0004, 32'h1fff0004, 32'h1fff5554, 32'h15555554, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h15555554, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1aaaaaa4, 32'h1ffffff4, 32'h1ffffff4, 32'h15555554, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h14000, 32'h55000, 32'h155400, 32'haaaa00, 32'h2aaaa80, 32'haaaaaa0, 32'haaaaaa0, 32'hffeaaa0, 32'h3feaa80, 32'hfc2a00, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5555550, 32'h5555550, 32'h5aaaa50, 32'h5aaaa50, 32'h5affa50, 32'h5affa50, 32'h5affa50, 32'h5affa50, 32'h5aaaa50, 32'h5aaaa50, 32'h5555550, 32'h5555550, 32'h0, 32'h0, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h16be940, 32'h0, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'h55555555, 32'h55555555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55000, 32'h55000, 32'h169400, 32'h5aa500, 32'h16be940, 32'h15affa54, 32'h16bffe94, 32'h16bffe94, 32'h15affa54, 32'h16be940, 32'h5aa500, 32'h169400, 32'h55000, 32'h55000, 32'h0, 32'h0, 32'h0, 32'h155400, 32'h5aa500, 32'h1aaaa40, 32'h5aaaa50, 32'h6aaaa90, 32'h6aaaa90, 32'h6ffaa90, 32'h6ffaa90, 32'h5ffaa50, 32'h1ffaa40, 32'h5aa500, 32'h155400, 32'h0, 32'h0, 32'h0, 32'h155400, 32'h1555540, 32'h5f14f50, 32'h5f14f50, 32'h2a0280a8, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h3ffffffc, 32'h3ffffffc, 32'hffffff0, 32'hffffff0, 32'h3ffffc0, 32'h3ffc00, 32'h0, 32'h0, 32'h155400, 32'h1555540, 32'h5555550, 32'h5555550, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h3ffffffc, 32'h3f03c0fc, 32'hff3cff0, 32'hff3cff0, 32'h3ffffc0, 32'h3ffc00, 32'h0, 32'h0, 32'h155400, 32'h1555540, 32'h5555550, 32'h7c55550, 32'h2bcaaaa8, 32'h280aaaa8, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h3c0ffffc, 32'h3fcffffc, 32'hfcffff0, 32'hffffff0, 32'h3ffffc0, 32'h3ffc00, 32'h0, 32'h0, 32'h155400, 32'h1555540, 32'h5555550, 32'h55553d0, 32'h2aaaa3e8, 32'h2aaaa028, 32'h2aaaaaa8, 32'h2aaaaaa8, 32'h3ffff03c, 32'h3ffff3fc, 32'hffff3f0, 32'hffffff0, 32'h3ffffc0, 32'h3ffc00, 32'h0, 32'h0, 32'h55000, 32'h555500, 32'h16aa940, 32'h5aaaa50, 32'h6aaaa90, 32'h16aaaa94, 32'h16aaaa94, 32'h16bfaa94, 32'h16bfaa94, 32'h6afaa90, 32'h5aaaa50, 32'h16aa940, 32'h555500, 32'h55000, 32'h0, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'hf42900, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'h0, 32'h0, 32'h55555555, 32'hffffffff, 32'hffffffff, 32'h0, 32'h0, 32'h0, 32'h0, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555555, 32'haaaaaaaa, 32'hffffffff, 32'h55555555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555000, 32'hffffd000, 32'haaaad000, 32'h5556d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555, 32'h7ffff, 32'h6aaaa, 32'h79555, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h6d000, 32'h5556d000, 32'haaaad000, 32'hfffed000, 32'h55555000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79000, 32'h79555, 32'h7aaaa, 32'h7bfff, 32'h55555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555550, 32'h55555550, 32'h55555550, 32'h55555550, 32'haaaaa950, 32'haaa80950, 32'haaa02950, 32'haa80a950, 32'haa02a010, 32'ha80aa800, 32'ha02aa900, 32'h80aaa940, 32'h2aaa950, 32'haaaa950, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'h55555555, 32'h55555555, 32'haaaaaaaa, 32'haaa80aaa, 32'haaa02aaa, 32'haa80aaaa, 32'haa02a02a, 32'ha80aa80a, 32'ha02aaa02, 32'h80aaaa80, 32'h2aaaaa0, 32'haaaaaa8, 32'h0, 32'h0, 32'h5555555, 32'h5555555, 32'h5555555, 32'h5555555, 32'h7eaaaaa, 32'h7e80aaa, 32'h7e02aaa, 32'h7c0aaaa, 32'h702a02a, 32'h40aa80a, 32'h2aaa02, 32'heaaa80, 32'h3eaaaa0, 32'h7eaaaa8, 32'h2aaa950, 32'h80aaa940, 32'ha02aa900, 32'ha80aa800, 32'haa02a010, 32'haaaa8050, 32'haaaa0150, 32'hbfbc0f70, 32'haaa02950, 32'haaaaa950, 32'hfffffd50, 32'hfffffd50, 32'hfffffd50, 32'h55555550, 32'h0, 32'h0, 32'h2aaaaa0, 32'h80aaaa80, 32'ha02aaa02, 32'ha80aa80a, 32'haa02a02a, 32'haaaa80aa, 32'haaaa02aa, 32'hbfbc0fbf, 32'haaa02aaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'hffffffff, 32'h55555555, 32'h0, 32'h0, 32'h3eaaaa0, 32'heaaa80, 32'h2aaa02, 32'h40aa80a, 32'h702a02a, 32'h7ea80aa, 32'h7ea02aa, 32'hffc0fbf, 32'h7e02aaa, 32'h7eaaaaa, 32'h7ffffff, 32'h7ffffff, 32'h7ffffff, 32'h5555555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555550, 32'h55555550, 32'h55555550, 32'h55555550, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'h55555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'h0, 32'h0, 32'h5555555, 32'h5555555, 32'h5555555, 32'h5555555, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'haaaaa950, 32'hbfbfbf70, 32'haaaaa950, 32'haaaaa950, 32'hfffffd50, 32'hfffffd50, 32'hfffffd50, 32'h55555550, 32'h0, 32'h0, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'hbfbfbfbf, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'hffffffff, 32'h55555555, 32'h0, 32'h0, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7eaaaaa, 32'hfffbfbf, 32'h7eaaaaa, 32'h7eaaaaa, 32'h7ffffff, 32'h7ffffff, 32'h7ffffff, 32'h5555555, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'haa0080, 32'h40154000, 32'h0, 32'h0, 32'h100, 32'h180, 32'h180, 32'h180, 32'h80, 32'h0, 32'h0, 32'h0, 32'h100, 32'h0, 32'h0, 32'h0, 32'haa00aa, 32'h40154015, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'haa00aa, 32'h154015, 32'h0, 32'h0, 32'h2000000, 32'h2400000, 32'h2400000, 32'h2400000, 32'h400000, 32'h0, 32'h0, 32'h0, 32'h2000000, 32'h180, 32'h180, 32'h180, 32'h80, 32'h0, 32'h0, 32'h0, 32'h100, 32'h180, 32'h180, 32'h180, 32'h80, 32'h0, 32'h0, 32'h0, 32'h100, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h2400000, 32'h2400000, 32'h2400000, 32'h400000, 32'h0, 32'h0, 32'h0, 32'h2000000, 32'h2400000, 32'h2400000, 32'h2400000, 32'h400000, 32'h0, 32'h0, 32'h0, 32'h2000000, 32'h180, 32'h180, 32'h180, 32'h80, 32'h0, 32'h0, 32'h0, 32'h100, 32'h180, 32'h180, 32'h180, 32'h550080, 32'h802a8000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h550055, 32'h802a802a, 32'h0, 32'h0, 32'h0, 32'h2400000, 32'h2400000, 32'h2400000, 32'h400000, 32'h0, 32'h0, 32'h0, 32'h2000000, 32'h2400000, 32'h2400000, 32'h2400000, 32'h550055, 32'h2a802a, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55555550, 32'h55555550, 32'h55555550, 32'h55555550, 32'h55555550, 32'h55555550, 32'haaaa5550, 32'haaaa5550, 32'haaaa5550, 32'hffea5550, 32'hffea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'h0, 32'h0, 32'h55555555, 32'h55555555, 32'h55555555, 32'h55555555, 32'h55555555, 32'h55555555, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'h0, 32'h0, 32'h5555555, 32'h5555555, 32'h5aa5555, 32'h5aa5555, 32'h5aa5555, 32'h5aa5555, 32'h5aaaaaa, 32'h5aaaaaa, 32'h5aaaaaa, 32'h5aaabff, 32'h5aaabff, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'habea5550, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'h5aaabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'habea5550, 32'habea5550, 32'habea5550, 32'hffea5550, 32'hffea5550, 32'haaaa5550, 32'haaaa5550, 32'haaaa5550, 32'haaaaaa50, 32'haaaaaa50, 32'haaaaaa50, 32'haaaaaa50, 32'h55555550, 32'h55555550, 32'h0, 32'h0, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffffff, 32'hffffffff, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'hffffaaaa, 32'hffffaaaa, 32'hffffaaaa, 32'hffffaaaa, 32'h55555555, 32'h55555555, 32'h0, 32'h0, 32'h5ffabea, 32'h5ffabea, 32'h5ffabea, 32'h5ffabff, 32'h5ffabff, 32'h5ffaaaa, 32'h5ffaaaa, 32'h5ffaaaa, 32'h5ffffff, 32'h5ffffff, 32'h5ffffff, 32'h5ffffff, 32'h5555555, 32'h5555555, 32'h0, 32'h0, 32'h0, 32'h15555554, 32'h15555554, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3eaaaa94, 32'h3fffffd4, 32'h3fffffd4, 32'h0, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'haaaaaaaa, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h3aaaa80, 32'he94000, 32'h3a5000, 32'he9400, 32'h3a500, 32'he940, 32'h3a50, 32'he90, 32'h555690, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29400, 32'h2a500, 32'haa900, 32'h2b2940, 32'h293a50, 32'hac0e90, 32'h2b00290, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h140050, 32'ha50290, 32'he94a80, 32'h3a6a00, 32'ha6900, 32'hea800, 32'h2a500, 32'haa940, 32'h2b3a40, 32'h290a50, 32'hac0e90, 32'h2b00290, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h550150, 32'h2a90a90, 32'h2a96a90, 32'h2aa6a90, 32'h29aaa94, 32'h29ea7a4, 32'h292a0a4, 32'ha8380a4, 32'ha4000a4, 32'ha4000a4, 32'ha4000a4, 32'ha4000f0, 32'hf000000, 32'h0, 32'h0, 32'h0, 32'h5400, 32'h2a400, 32'haa500, 32'haa940, 32'h2a3a40, 32'ha80a50, 32'ha40e90, 32'h2a00290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h29003c0, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h55500, 32'h2aa900, 32'h7aa950, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h29003c0, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h1569554, 32'haaaaaa4, 32'hffffff0, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa50, 32'h2aaaa90, 32'h3800290, 32'h290, 32'h155690, 32'haaaa80, 32'h2aaaa00, 32'h2900000, 32'h2900150, 32'h2955a90, 32'h3eaabc0, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900a80, 32'h2902a00, 32'h2902900, 32'h295a940, 32'h2aaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaac0, 32'h3ffff00, 32'h0, 32'h0, 32'h14, 32'h155a4, 32'haaaa0, 32'h5eaa90, 32'h2902a90, 32'h290aa90, 32'h290e290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h3c00290, 32'h557c0, 32'h2aa900, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h500000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2955540, 32'h2aaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaac0, 32'h3ffff00, 32'h0, 32'h0, 32'h0, 32'h15500, 32'haa900, 32'h5ea950, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h3c00290, 32'h557c0, 32'h2aa900, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900a90, 32'h2902a90, 32'h2902a90, 32'h290aa90, 32'h292a290, 32'h29a8290, 32'h29a4290, 32'h2ab0290, 32'h2ac0290, 32'h3f003c0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1400014, 32'ha4000a4, 32'ha4000a4, 32'ha4000a4, 32'ha4000a4, 32'ha4054a4, 32'ha42a5a4, 32'ha4aa9a4, 32'ha6b29a4, 32'ha693aa4, 32'haac0ea4, 32'heb003a4, 32'h3c000f0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h2aaaa80, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2901a80, 32'h290aa00, 32'h292a800, 32'h29a8000, 32'h2aa5000, 32'h2aa9400, 32'h29fa500, 32'h290e950, 32'h2903a90, 32'h2900e90, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h55400, 32'h2aa400, 32'h7aa500, 32'h2902900, 32'h2902900, 32'h3802900, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h56950, 32'h2aaa90, 32'h3fffc0, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa40, 32'heaaa00, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h169540, 32'haaaa40, 32'hffff00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa90, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h55540, 32'h2aaa50, 32'h7aaa90, 32'h2900290, 32'h2900290, 32'h2901690, 32'h290aa90, 32'h290ea80, 32'h2900000, 32'h2915550, 32'h3caaa90, 32'hfffc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h500000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2955500, 32'h2aaa900, 32'h2aaa800, 32'h2900000, 32'h2900000, 32'h2955550, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h2aaaa80, 32'h2900000, 32'h2900000, 32'h2955500, 32'h2aaa900, 32'h2aaa800, 32'h2900000, 32'h2900000, 32'h2955550, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h555500, 32'h2aaa940, 32'h2aaaa40, 32'h2900a50, 32'h2900e90, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900ac0, 32'h2955f00, 32'h2aaa400, 32'h3fff000, 32'h0, 32'h0, 32'h0, 32'h55550, 32'h2aaa90, 32'h7aaa80, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900150, 32'h3c15a90, 32'haabc0, 32'hffc00, 32'h0, 32'h0, 32'h0, 32'h555540, 32'h2aaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa80, 32'h2aaaa40, 32'h2900a40, 32'h2900a40, 32'h2955a40, 32'h2aaab00, 32'h3fffc00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa90, 32'h2aaaa90, 32'h2900290, 32'h3c00290, 32'h1556c0, 32'haaaa40, 32'hfeaf00, 32'h3f000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1555554, 32'haaaaaa4, 32'heaaaaa0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h150140, 32'ha94a40, 32'hfa6b00, 32'ha6900, 32'heac00, 32'h2b000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h55500, 32'h2aa900, 32'h3aa900, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h56900, 32'h2aa900, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h50, 32'h290, 32'ha80, 32'h2a00, 32'h2900, 32'ha800, 32'h2a000, 32'ha8000, 32'h2b0000, 32'h290000, 32'hac0000, 32'h2b00000, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h55500, 32'h2aa900, 32'h2aa800, 32'h290000, 32'h290000, 32'h290000, 32'h290000, 32'h290000, 32'h290000, 32'h290000, 32'h295500, 32'h2aa900, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h3aaaa80, 32'he94000, 32'h3a5000, 32'he9400, 32'h3a500, 32'he940, 32'h3a50, 32'he90, 32'h555690, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29400, 32'h2a500, 32'haa900, 32'h2b2940, 32'h293a50, 32'hac0e90, 32'h2b00290, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h140050, 32'ha50290, 32'he94a80, 32'h3a6a00, 32'ha6900, 32'hea800, 32'h2a500, 32'haa940, 32'h2b3a40, 32'h290a50, 32'hac0e90, 32'h2b00290, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h550150, 32'h2a90a90, 32'h2a96a90, 32'h2aa6a90, 32'h29aaa94, 32'h29ea7a4, 32'h292a0a4, 32'ha8380a4, 32'ha4000a4, 32'ha4000a4, 32'ha4000a4, 32'ha4000f0, 32'hf000000, 32'h0, 32'h0, 32'h0, 32'h5400, 32'h2a400, 32'haa500, 32'haa940, 32'h2a3a40, 32'ha80a50, 32'ha40e90, 32'h2a00290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h29003c0, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h55500, 32'h2aa900, 32'h7aa950, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h29003c0, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h1569554, 32'haaaaaa4, 32'hffffff0, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa50, 32'h2aaaa90, 32'h3800290, 32'h290, 32'h155690, 32'haaaa80, 32'h2aaaa00, 32'h2900000, 32'h2900150, 32'h2955a90, 32'h3eaabc0, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900a80, 32'h2902a00, 32'h2902900, 32'h295a940, 32'h2aaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaac0, 32'h3ffff00, 32'h0, 32'h0, 32'h14, 32'h155a4, 32'haaaa0, 32'h5eaa90, 32'h2902a90, 32'h290aa90, 32'h290e290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h3c00290, 32'h557c0, 32'h2aa900, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h500000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2955540, 32'h2aaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaac0, 32'h3ffff00, 32'h0, 32'h0, 32'h0, 32'h15500, 32'haa900, 32'h5ea950, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h3c00290, 32'h557c0, 32'h2aa900, 32'h3ffc00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900a90, 32'h2902a90, 32'h2902a90, 32'h290aa90, 32'h292a290, 32'h29a8290, 32'h29a4290, 32'h2ab0290, 32'h2ac0290, 32'h3f003c0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h1400014, 32'ha4000a4, 32'ha4000a4, 32'ha4000a4, 32'ha4000a4, 32'ha4054a4, 32'ha42a5a4, 32'ha4aa9a4, 32'ha6b29a4, 32'ha693aa4, 32'haac0ea4, 32'heb003a4, 32'h3c000f0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h2aaaa80, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h3c00000, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2901a80, 32'h290aa00, 32'h292a800, 32'h29a8000, 32'h2aa5000, 32'h2aa9400, 32'h29fa500, 32'h290e950, 32'h2903a90, 32'h2900e90, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h55400, 32'h2aa400, 32'h7aa500, 32'h2902900, 32'h2902900, 32'h3802900, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h56950, 32'h2aaa90, 32'h3fffc0, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa40, 32'heaaa00, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h169540, 32'haaaa40, 32'hffff00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa90, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h3c003c0, 32'h0, 32'h0, 32'h0, 32'h55540, 32'h2aaa50, 32'h7aaa90, 32'h2900290, 32'h2900290, 32'h2901690, 32'h290aa90, 32'h290ea80, 32'h2900000, 32'h2915550, 32'h3caaa90, 32'hfffc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h500000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2955500, 32'h2aaa900, 32'h2aaa800, 32'h2900000, 32'h2900000, 32'h2955550, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h2aaaa80, 32'h2900000, 32'h2900000, 32'h2955500, 32'h2aaa900, 32'h2aaa800, 32'h2900000, 32'h2900000, 32'h2955550, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h555500, 32'h2aaa940, 32'h2aaaa40, 32'h2900a50, 32'h2900e90, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2900ac0, 32'h2955f00, 32'h2aaa400, 32'h3fff000, 32'h0, 32'h0, 32'h0, 32'h55550, 32'h2aaa90, 32'h7aaa80, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900000, 32'h2900150, 32'h3c15a90, 32'haabc0, 32'hffc00, 32'h0, 32'h0, 32'h0, 32'h555540, 32'h2aaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa80, 32'h2aaaa40, 32'h2900a40, 32'h2900a40, 32'h2955a40, 32'h2aaab00, 32'h3fffc00, 32'h0, 32'h0, 32'h0, 32'h500050, 32'h2900290, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa90, 32'h2aaaa90, 32'h2900290, 32'h3c00290, 32'h1556c0, 32'haaaa40, 32'hfeaf00, 32'h3f000, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa40, 32'h2aaaa00, 32'h2915550, 32'h29aaa90, 32'h29aaa90, 32'h29a5690, 32'h29aaa90, 32'h29ffe90, 32'h2900290, 32'h2955690, 32'h3aaaac0, 32'hffff00, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h38000, 32'h0, 32'h1500, 32'ha940, 32'hea50, 32'he90, 32'h290, 32'h155690, 32'haaaa90, 32'hffffc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h50000, 32'h295000, 32'h3a9400, 32'hea540, 32'hea40, 32'h2a40, 32'haa00, 32'h6bc00, 32'h2ac000, 32'haf0000, 32'hf00000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h3aaaa80, 32'h0, 32'h555550, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h140, 32'h1a40, 32'haa00, 32'h6a800, 32'h2a8000, 32'haa5000, 32'hea9400, 32'hfa540, 32'hea40, 32'h3a40, 32'hf00, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h38000, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h38000, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h55540, 32'h2aaa50, 32'h3aaa90, 32'h290, 32'h290, 32'h155690, 32'haaaa90, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h3aaaac0, 32'hffff00, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h2aaaa90, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955690, 32'h3aaaac0, 32'hffff00, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29400, 32'h3a500, 32'he900, 32'h2940, 32'h3a40, 32'ha50, 32'he90, 32'h290, 32'h555690, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa50, 32'h2aaaa90, 32'h2900290, 32'h2900290, 32'h2955680, 32'h2aaaa40, 32'h2aaaa00, 32'h2900000, 32'h2900000, 32'h2955540, 32'h3eaaa40, 32'h3fff00, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa50, 32'heaaa90, 32'h290, 32'h290, 32'h290, 32'h555690, 32'h2aaaa80, 32'h2bfff00, 32'h2900000, 32'h2955550, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h500, 32'h2900, 32'h2900, 32'h2900, 32'h2900, 32'h556950, 32'h2aaaa90, 32'h2aaaa80, 32'h2902900, 32'h2902900, 32'h2902900, 32'h2902900, 32'h3c03c00, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa50, 32'heaaa90, 32'h290, 32'h290, 32'h15690, 32'haaa90, 32'heaa90, 32'h290, 32'h290, 32'h555690, 32'h2aaaac0, 32'h3ffff00, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h3aaaa80, 32'hea5400, 32'h3aa540, 32'h3aa40, 32'h3a50, 32'he90, 32'h290, 32'h555690, 32'h2aaaa90, 32'h3ffffc0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h155540, 32'haaaa40, 32'heaaa00, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h69000, 32'h2a9000, 32'h3e9000, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h55540, 32'h6aaa50, 32'h2aaaa90, 32'h2954290, 32'h2aa5290, 32'h2aa9690, 32'h293a690, 32'h290ea90, 32'h2903e90, 32'h2900290, 32'h3955690, 32'haaaac0, 32'hffff00, 32'h0, 32'h0, 32'h0, 32'h140000, 32'ha50000, 32'he94000, 32'h3a4000, 32'ha5000, 32'he9400, 32'h3a500, 32'he940, 32'h3a40, 32'ha50, 32'he90, 32'h290, 32'h3c0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h38000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h555550, 32'h2aaaa90, 32'h3aaaa80, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h38000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h169540, 32'haaaa40, 32'heaaa00, 32'h29000, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h169150, 32'haa9a90, 32'heaaa80, 32'h1aa950, 32'haaaa90, 32'h2be9e90, 32'h3c293c0, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h14000, 32'ha5000, 32'he9400, 32'h3a400, 32'ha400, 32'ha400, 32'ha400, 32'ha400, 32'ha400, 32'h2b000, 32'hac000, 32'h2b0000, 32'h3c0000, 32'h0, 32'h0, 32'h0, 32'h500, 32'h2900, 32'ha800, 32'h2a000, 32'ha8000, 32'ha4000, 32'ha4000, 32'ha5000, 32'ha9400, 32'hfa500, 32'he900, 32'h2900, 32'h3c00, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h55140, 32'h2a9a40, 32'haaaa40, 32'ha4aa50, 32'h2a6aa90, 32'h3aa9380, 32'h2a8000, 32'h2a5000, 32'h3e9400, 32'h16a400, 32'haaa400, 32'hfff000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h140000, 32'ha50050, 32'he94290, 32'h3a4380, 32'ha5000, 32'he9400, 32'h3a500, 32'he940, 32'h3a40, 32'ha50, 32'h500e90, 32'h2900290, 32'h3c003c0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h169540, 32'haaaa50, 32'heaaa90, 32'h29290, 32'h169690, 32'haaaa80, 32'h2aaaa00, 32'h2929000, 32'h2969550, 32'h3eaaa90, 32'h3ebfc0, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h50140, 32'h290a40, 32'h290a40, 32'h1695a54, 32'haaaaaa4, 32'heaaaaa0, 32'h290a40, 32'h1695a54, 32'haaaaaa4, 32'hfebfaf0, 32'h290a40, 32'h290a40, 32'h3c0f00, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h140140, 32'ha40a40, 32'ha40a40, 32'ha40a40, 32'ha40a40, 32'hf00f00, 32'h0, 32'h0, 32'h0, 32'h5000, 32'h29000, 32'h38000, 32'h0, 32'h5000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h29000, 32'h3c000, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0, 32'h0})) bank_0 (
    .clk(clk),
    .reset(!rst_n),
    .p0_en(bank_0_p0_en),
    .p0_we(1'd0),
    .p0_addr(direct_out_b1_c1_s139_use_e1_exclude_c1_s139[11:0]),
    .p0_be(1'd1),
    .p0_wdata(bank_0_p0_wdata[31:0]),
    .p0_rdata(bank_0_p0_rdata),
    .p1_en(1'd0),
    .p1_we(1'd0),
    .p1_addr(bank_0_p1_addr[11:0]),
    .p1_be(1'd1),
    .p1_wdata(bank_0_p1_wdata[31:0]),
    .p1_rdata(bank_0_p1_rdata)
);

// Registered-read memory load pipeline

// Producer-qualified local completion-value registers
reg [3:0] lreg_b1_c1_s23_23 [0:1];
reg [3:0] lreg_b1_c1_s24_24 [0:1];
reg [5:0] lreg_b1_c1_s26_26 [0:1];
reg [5:0] lreg_b1_c1_s27_27 [0:1];
reg [5:0] lreg_b1_c1_s30_30 [0:1];
reg lreg_b1_c1_s32_32 [0:1];
reg [9:0] lreg_b1_c1_s59_59 [0:1];
reg [5:0] lreg_b1_c1_s91_91 [0:1];
reg [2:0] lreg_b1_c1_s92_92 [0:1];
reg [2:0] lreg_b1_c1_s93_93 [0:1];
reg [5:0] lreg_b1_c1_s103_103 [0:1];
reg [5:0] lreg_b1_c1_s104_104 [0:1];
reg lreg_b1_c1_s135_135;
reg lreg_b1_c1_s159_159;
reg [24:0] lreg_b1_c1_s163_163 [0:2];
reg [23:0] lreg_b1_c1_s168_168 [0:2];
reg lreg_b1_c1_s170_170;
reg [23:0] lreg_b1_c1_s171_171 [0:2];
reg [24:0] lreg_b1_c1_s172_172;
reg lreg_b1_c1_s173_173;
reg lreg_b1_c1_s175_175;
reg lreg_b1_c1_s176_176 [0:2];
reg [20:0] lreg_b1_c1_s183_183;
reg [23:0] lreg_b1_c1_s187_187;
reg [19:0] lreg_b1_c1_s188_188;
reg [24:0] lreg_b1_c2_s7_7 [0:1];
reg [23:0] lreg_b1_c2_s13_13 [0:1];
reg lreg_b1_c3_s37_37;
reg lreg_b1_c3_s38_38;
reg lreg_b1_c3_s39_39;
reg lreg_b1_c3_s44_44;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint0_field1 = stream_pin_endpoint0_ingress1;
assign stream_pin_endpoint0_field2 = stream_pin_endpoint0_ingress2;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = blk1_r0_preparation;
assign stream_pin_endpoint1_enqueue = blk1_r0_c4_selected;
assign stream_pin_endpoint1_release = 3'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_reserved_next = stream_reserved_p1_next;
assign stream_pin_endpoint1_quota_next = blk1_r0_preparation_next;
assign stream_pin_endpoint1_field0 = direct_out_b1_c4_s5_use_e4_exclude_c4_s5;
assign stream_pin_endpoint1_field1 = direct_out_b1_c4_s0_use_e4_exclude_c4_s0;
assign blk1_r0_preparation = (blk1_r0_live & blk1_r0_pending_q);
assign blk1_r0_admit = (((blk1_r0_live & blk1_r0_pending_q) & stream_pin_endpoint1_available) & stream_capture_b1_c0_p0_admission_ready_r0);
assign blk1_r0_preparation_next = (blk1_r0_live_next & blk1_r0_pending_q);
assign direct_out_b1_c1_s0_use_e1_exclude_c1_s0 = (pipeline_b1_v4098_g0_read_e1_w32u >> 16);
assign direct_out_b1_c1_s2_use_e1_exclude_c1_s2 = ({{24{1'b0}}, direct_out_b1_c1_s1_use_e1_exclude_c1_s1} + pipeline_b1_v4100_g0_read_e1_w32u);
assign direct_out_b1_c1_s7_use_e1_exclude_c1_s7 = (pipeline_b1_v4100_g0_read_e1_w32u >> 12);
assign direct_out_b1_c1_s16_use_e1_exclude_c1_s16 = ({{23{1'b0}}, direct_out_b1_c1_s12_use_e1_exclude_c1_s12} + pipeline_b1_v4100_g0_read_e1_w32u);
assign direct_out_b1_c1_s31_use_e1_exclude_c1_s31 = (pipeline_b1_v4098_g0_read_e1_w32u >> 30);
assign direct_out_b1_c1_s52_use_e1_exclude_c1_s52 = ($signed(32'd4294967295) < $signed(pipeline_b1_v4098_g0_read_e1_w32s));
wire [14:0] direct_out_b1_c1_s102_use_e1_exclude_c1_s102 = (pipeline_b1_v4098_g0_read_e1_w32u >> 17);
assign direct_out_b1_c1_s117_use_e1_exclude_c1_s117 = ({{17{1'b0}}, direct_out_b1_c1_s102_use_e1_exclude_c1_s102} + pipeline_b1_v4100_g0_read_e1_w32u);
assign direct_out_b1_c1_s133_use_e1_exclude_c1_s133 = (pipeline_b1_v4098_g0_read_e1_w32u >> 26);
assign direct_out_b1_c1_s134_use_e1_exclude_c1_s134 = (pipeline_b1_v4100_g0_read_e1_w5u ^ 5'd31);
assign direct_out_b1_c1_s136_use_e1_exclude_c1_s136 = ({{4{1'b0}}, pipeline_b1_v4098_g0_read_e1_w28u} << 4);
assign direct_out_b1_c1_s178_use_e1_exclude_c1_s178 = (pipeline_b1_v4098_g0_read_e1_w16u & 16'd65280);
assign direct_out_b1_c1_s180_use_e1_exclude_c1_s180 = (pipeline_b1_v4098_g0_read_e1_w32u >> 10);
assign direct_out_b1_c1_s182_use_e1_exclude_c1_s182 = ({{8{1'b0}}, pipeline_b1_v4100_g0_read_e1_w24u} << 8);
assign direct_out_b1_c1_s184_use_e1_exclude_c1_s184 = (pipeline_b1_v4100_g0_read_e1_w32u >> 2);
wire [23:0] direct_out_b1_c1_s187_use_e1_exclude_c1_s187 = ({{18{1'b0}}, pipeline_b1_v4099_g0_read_e1_w6u} | direct_out_b1_c1_s186_use_e1_exclude_c1_s186);
wire [29:0] direct_out_b1_c2_s0_use_e2_exclude_c2_s0 = (bank_0_p0_rdata >> 2);
assign direct_out_b1_c2_s1_use_e2_exclude_c2_s1 = (lreg_b1_c1_s135_135 ? {{2{1'b0}}, direct_out_b1_c2_s0_use_e2_exclude_c2_s0} : bank_0_p0_rdata);
assign direct_out_b1_c2_s3_use_e2_exclude_c2_s3 = (lreg_b1_c1_s159_159 ? {{4{1'b0}}, direct_out_b1_c2_s2_use_e2_exclude_c2_s2} : direct_out_b1_c2_s1_use_e2_exclude_c2_s1);
assign direct_out_b1_c2_s5_use_e2_exclude_c2_s5 = (lreg_b1_c1_s170_170 ? {{8{1'b0}}, direct_out_b1_c2_s4_use_e2_exclude_c2_s4} : direct_out_b1_c2_s3_use_e2_exclude_c2_s3);
wire [24:0] direct_out_b1_c2_s7_use_e2_exclude_c2_s7 = (lreg_b1_c1_s173_173 ? lreg_b1_c1_s172_172 : {{1{1'b0}}, lreg_b1_c1_s168_168[capture_b1_c1_s168_row_read_e2_age1_r0]});
assign direct_out_b1_c2_s8_use_e2_exclude_c2_s8 = (lreg_b1_c1_s175_175 ? {{16{1'b0}}, direct_out_b1_c2_s6_use_e2_exclude_c2_s6} : direct_out_b1_c2_s5_use_e2_exclude_c2_s5);
wire [20:0] direct_out_b1_c2_s11_use_e2_exclude_c2_s11 = (lreg_b1_c1_s183_183 | {{13{1'b0}}, direct_out_b1_c2_s10_use_e2_exclude_c2_s10});
wire [20:0] direct_out_b1_c2_s12_use_e2_exclude_c2_s12 = ({{1{1'b0}}, lreg_b1_c1_s188_188} | direct_out_b1_c2_s11_use_e2_exclude_c2_s11);
wire [23:0] direct_out_b1_c2_s13_use_e2_exclude_c2_s13 = (lreg_b1_c1_s187_187 | {{3{1'b0}}, direct_out_b1_c2_s12_use_e2_exclude_c2_s12});
assign direct_out_b1_c3_s0_use_e3_exclude_c3_s0 = ({{1{1'b0}}, fu_c0_int_mul__w10__u5__s6__VDSP1_0_y} ^ fu_c0_int_mul__w11__u5__s7__VDSP1_1_y);
assign direct_out_b1_c3_s2_use_e3_exclude_c3_s2 = (fu_c0_int_mul__w11__u5__s7__VDSP1_0_y ^ {{1{1'b0}}, fu_c0_int_mul__w10__u5__s6__VDSP1_1_y});
assign direct_out_b1_c3_s4_use_e3_exclude_c3_s4 = (direct_out_b1_c3_s1_use_e3_exclude_c3_s1 ^ {{2{1'b0}}, lreg_b1_c1_s23_23[capture_b1_c1_s23_row_read_e3_age2_r0]});
assign direct_out_b1_c3_s5_use_e3_exclude_c3_s5 = (direct_out_b1_c3_s3_use_e3_exclude_c3_s3 ^ {{2{1'b0}}, lreg_b1_c1_s24_24[capture_b1_c1_s24_row_read_e3_age2_r0]});
assign direct_out_b1_c3_s6_use_e3_exclude_c3_s6 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s27_27[capture_b1_c1_s27_row_read_e3_age2_r0]}) != $unsigned({{26{1'b0}}, direct_out_b1_c3_s5_use_e3_exclude_c3_s5}));
assign direct_out_b1_c3_s8_use_e3_exclude_c3_s8 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s26_26[capture_b1_c1_s26_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s4_use_e3_exclude_c3_s4}));
assign direct_out_b1_c3_s10_use_e3_exclude_c3_s10 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s30_30[capture_b1_c1_s30_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s5_use_e3_exclude_c3_s5}));
assign direct_out_b1_c3_s11_use_e3_exclude_c3_s11 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s27_27[capture_b1_c1_s27_row_read_e3_age2_r0]}) != $unsigned({{26{1'b0}}, direct_out_b1_c3_s9_use_e3_exclude_c3_s9}));
assign direct_out_b1_c3_s12_use_e3_exclude_c3_s12 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s27_27[capture_b1_c1_s27_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s5_use_e3_exclude_c3_s5}));
assign direct_out_b1_c3_s13_use_e3_exclude_c3_s13 = (direct_out_b1_c3_s8_use_e3_exclude_c3_s8 & lreg_b1_c1_s32_32[capture_b1_c1_s32_row_read_e3_age2_r0]);
assign direct_out_b1_c3_s15_use_e3_exclude_c3_s15 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s26_26[capture_b1_c1_s26_row_read_e3_age2_r0]}) != $unsigned({{26{1'b0}}, direct_out_b1_c3_s4_use_e3_exclude_c3_s4}));
assign direct_out_b1_c3_s16_use_e3_exclude_c3_s16 = (lreg_b1_c1_s32_32[capture_b1_c1_s32_row_read_e3_age2_r0] & direct_out_b1_c3_s12_use_e3_exclude_c3_s12);
assign direct_out_b1_c3_s24_use_e3_exclude_c3_s24 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s27_27[capture_b1_c1_s27_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s9_use_e3_exclude_c3_s9}));
assign direct_out_b1_c3_s26_use_e3_exclude_c3_s26 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s26_26[capture_b1_c1_s26_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s22_use_e3_exclude_c3_s22}));
assign direct_out_b1_c3_s27_use_e3_exclude_c3_s27 = ({{1{1'b0}}, fu_c0_int_mul__w10__u5__s6__VDSP1_2_y} ^ fu_c0_int_mul__w11__u5__s7__VDSP1_2_y);
assign direct_out_b1_c3_s29_use_e3_exclude_c3_s29 = (fu_c0_int_mul__w11__u5__s7__VDSP1_3_y ^ {{1{1'b0}}, lreg_b1_c1_s59_59[capture_b1_c1_s59_row_read_e3_age2_r0]});
assign direct_out_b1_c3_s31_use_e3_exclude_c3_s31 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s91_91[capture_b1_c1_s91_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s4_use_e3_exclude_c3_s4}));
wire [5:0] direct_out_b1_c3_s35_use_e3_exclude_c3_s35 = (direct_out_b1_c3_s28_use_e3_exclude_c3_s28 ^ {{3{1'b0}}, lreg_b1_c1_s92_92[capture_b1_c1_s92_row_read_e3_age2_r0]});
wire [5:0] direct_out_b1_c3_s36_use_e3_exclude_c3_s36 = (direct_out_b1_c3_s30_use_e3_exclude_c3_s30 ^ {{3{1'b0}}, lreg_b1_c1_s93_93[capture_b1_c1_s93_row_read_e3_age2_r0]});
assign direct_out_b1_c3_s40_use_e3_exclude_c3_s40 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s103_103[capture_b1_c1_s103_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s35_use_e3_exclude_c3_s35}));
assign direct_out_b1_c3_s41_use_e3_exclude_c3_s41 = ($unsigned({{26{1'b0}}, lreg_b1_c1_s104_104[capture_b1_c1_s104_row_read_e3_age2_r0]}) == $unsigned({{26{1'b0}}, direct_out_b1_c3_s36_use_e3_exclude_c3_s36}));
assign direct_out_b1_c4_s0_use_e4_exclude_c4_s0 = {{8{1'b0}}, lreg_b1_c2_s13_13[capture_b1_c2_s13_row_read_e4_age2_r0]};
wire direct_out_b1_c4_s1_use_e4_exclude_c4_s1 = (lreg_b1_c3_s37_37 ? lreg_b1_c3_s39_39 : lreg_b1_c3_s38_38);
wire [24:0] direct_out_b1_c4_s2_use_e4_exclude_c4_s2 = (direct_out_b1_c4_s1_use_e4_exclude_c4_s1 ? lreg_b1_c1_s163_163[capture_b1_c1_s163_row_read_e4_age3_r0] : {{1{1'b0}}, lreg_b1_c1_s168_168[capture_b1_c1_s168_row_read_e4_age3_r0]});
wire [24:0] direct_out_b1_c4_s3_use_e4_exclude_c4_s3 = (lreg_b1_c3_s44_44 ? {{1{1'b0}}, lreg_b1_c1_s171_171[capture_b1_c1_s171_row_read_e4_age3_r0]} : direct_out_b1_c4_s2_use_e4_exclude_c4_s2);
assign direct_out_b1_c4_s4_use_e4_exclude_c4_s4 = (lreg_b1_c1_s176_176[capture_b1_c1_s176_row_read_e4_age3_r0] ? direct_out_b1_c4_s3_use_e4_exclude_c4_s3 : lreg_b1_c2_s7_7[capture_b1_c2_s7_row_read_e4_age2_r0]);
assign stream_capture_b1_c0_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
always @(posedge clk) begin
    if (!rst_n) blk1_admission_first_q <= 1'd1;
    else blk1_admission_first_q <= (blk1_r0_admit ? 1'd0 : blk1_admission_first_q);
    if (!rst_n) blk1_token_first_s0 <= 1'd0;
    else blk1_token_first_s0 <= blk1_admission_first;
    if (!rst_n) blk1_token_first_s1 <= 1'd0;
    else blk1_token_first_s1 <= blk1_token_first_s0;
    if (!rst_n) blk1_token_first_s2 <= 1'd0;
    else blk1_token_first_s2 <= blk1_token_first_s1;
    if (!rst_n) blk1_token_first_s3 <= 1'd0;
    else blk1_token_first_s3 <= blk1_token_first_s2;
    if (!rst_n) blk1_token_first_s4 <= 1'd0;
    else blk1_token_first_s4 <= blk1_token_first_s3;
    if (!rst_n) blk1_token_last_token_s0 <= 1'd0;
    else blk1_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk1_token_last_token_s1 <= 1'd0;
    else blk1_token_last_token_s1 <= blk1_token_last_token_s0;
    if (!rst_n) blk1_token_last_token_s2 <= 1'd0;
    else blk1_token_last_token_s2 <= blk1_token_last_token_s1;
    if (!rst_n) blk1_token_last_token_s3 <= 1'd0;
    else blk1_token_last_token_s3 <= blk1_token_last_token_s2;
    if (!rst_n) blk1_token_last_token_s4 <= 1'd0;
    else blk1_token_last_token_s4 <= blk1_token_last_token_s3;
    if (!rst_n) blk1_r0_pending_q <= 1'd1;
    else blk1_r0_pending_q <= (1'd0 ? 1'd1 : blk1_r0_pending_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk1_r0_token_q <= 1'd0;
    else blk1_r0_token_q <= (blk1_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk1_valid_q <= 5'd0;
    else blk1_valid_q <= blk1_valid_next_use_e0;
    if (!rst_n) stream_capture_b1_c0_p0_full_r0 <= 1'd0;
    else stream_capture_b1_c0_p0_full_r0 <= ((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1_r0_admit));
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ((blk1_r0_preparation_next & stream_pin_endpoint1_available_next) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1_r0_admit))));
    if (!rst_n) stream_reserved_p1 <= 3'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!rst_n) capture_b1_c1_s23_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s23_enable_source_r0_next_q <= (capture_b1_c1_s23_enable_source_issue ? (($unsigned(capture_b1_c1_s23_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s23_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s23_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s23_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s23_enable_source_r0_age0_q <= capture_b1_c1_s23_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s23_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s23_enable_source_r0_age1_q <= capture_b1_c1_s23_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s24_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s24_enable_source_r0_next_q <= (capture_b1_c1_s24_enable_source_issue ? (($unsigned(capture_b1_c1_s24_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s24_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s24_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s24_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s24_enable_source_r0_age0_q <= capture_b1_c1_s24_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s24_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s24_enable_source_r0_age1_q <= capture_b1_c1_s24_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s26_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s26_enable_source_r0_next_q <= (capture_b1_c1_s26_enable_source_issue ? (($unsigned(capture_b1_c1_s26_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s26_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s26_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s26_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s26_enable_source_r0_age0_q <= capture_b1_c1_s26_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s26_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s26_enable_source_r0_age1_q <= capture_b1_c1_s26_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s27_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s27_enable_source_r0_next_q <= (capture_b1_c1_s27_enable_source_issue ? (($unsigned(capture_b1_c1_s27_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s27_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s27_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s27_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s27_enable_source_r0_age0_q <= capture_b1_c1_s27_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s27_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s27_enable_source_r0_age1_q <= capture_b1_c1_s27_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s30_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s30_enable_source_r0_next_q <= (capture_b1_c1_s30_enable_source_issue ? (($unsigned(capture_b1_c1_s30_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s30_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s30_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s30_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s30_enable_source_r0_age0_q <= capture_b1_c1_s30_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s30_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s30_enable_source_r0_age1_q <= capture_b1_c1_s30_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s32_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s32_enable_source_r0_next_q <= (capture_b1_c1_s32_enable_source_issue ? (($unsigned(capture_b1_c1_s32_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s32_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s32_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s32_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s32_enable_source_r0_age0_q <= capture_b1_c1_s32_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s32_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s32_enable_source_r0_age1_q <= capture_b1_c1_s32_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s59_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s59_enable_source_r0_next_q <= (capture_b1_c1_s59_enable_source_issue ? (($unsigned(capture_b1_c1_s59_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s59_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s59_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s59_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s59_enable_source_r0_age0_q <= capture_b1_c1_s59_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s59_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s59_enable_source_r0_age1_q <= capture_b1_c1_s59_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s91_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s91_enable_source_r0_next_q <= (capture_b1_c1_s91_enable_source_issue ? (($unsigned(capture_b1_c1_s91_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s91_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s91_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s91_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s91_enable_source_r0_age0_q <= capture_b1_c1_s91_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s91_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s91_enable_source_r0_age1_q <= capture_b1_c1_s91_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s92_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s92_enable_source_r0_next_q <= (capture_b1_c1_s92_enable_source_issue ? (($unsigned(capture_b1_c1_s92_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s92_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s92_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s92_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s92_enable_source_r0_age0_q <= capture_b1_c1_s92_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s92_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s92_enable_source_r0_age1_q <= capture_b1_c1_s92_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s93_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s93_enable_source_r0_next_q <= (capture_b1_c1_s93_enable_source_issue ? (($unsigned(capture_b1_c1_s93_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s93_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s93_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s93_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s93_enable_source_r0_age0_q <= capture_b1_c1_s93_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s93_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s93_enable_source_r0_age1_q <= capture_b1_c1_s93_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s103_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s103_enable_source_r0_next_q <= (capture_b1_c1_s103_enable_source_issue ? (($unsigned(capture_b1_c1_s103_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s103_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s103_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s103_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s103_enable_source_r0_age0_q <= capture_b1_c1_s103_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s103_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s103_enable_source_r0_age1_q <= capture_b1_c1_s103_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s104_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c1_s104_enable_source_r0_next_q <= (capture_b1_c1_s104_enable_source_issue ? (($unsigned(capture_b1_c1_s104_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c1_s104_enable_source_r0_next_q + 1'd1)) : capture_b1_c1_s104_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s104_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c1_s104_enable_source_r0_age0_q <= capture_b1_c1_s104_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s104_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c1_s104_enable_source_r0_age1_q <= capture_b1_c1_s104_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s163_enable_source_r0_next_q <= 2'd0;
    else capture_b1_c1_s163_enable_source_r0_next_q <= (capture_b1_c1_s163_enable_source_issue ? (($unsigned(capture_b1_c1_s163_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b1_c1_s163_enable_source_r0_next_q + 2'd1)) : capture_b1_c1_s163_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s163_enable_source_r0_age0_q <= 2'd0;
    else capture_b1_c1_s163_enable_source_r0_age0_q <= capture_b1_c1_s163_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s163_enable_source_r0_age1_q <= 2'd0;
    else capture_b1_c1_s163_enable_source_r0_age1_q <= capture_b1_c1_s163_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s163_enable_source_r0_age2_q <= 2'd0;
    else capture_b1_c1_s163_enable_source_r0_age2_q <= capture_b1_c1_s163_enable_source_r0_age1_q;
    if (!rst_n) capture_b1_c1_s168_enable_source_r0_next_q <= 2'd0;
    else capture_b1_c1_s168_enable_source_r0_next_q <= (capture_b1_c1_s168_enable_source_issue ? (($unsigned(capture_b1_c1_s168_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b1_c1_s168_enable_source_r0_next_q + 2'd1)) : capture_b1_c1_s168_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s168_enable_source_r0_age0_q <= 2'd0;
    else capture_b1_c1_s168_enable_source_r0_age0_q <= capture_b1_c1_s168_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s168_enable_source_r0_age1_q <= 2'd0;
    else capture_b1_c1_s168_enable_source_r0_age1_q <= capture_b1_c1_s168_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s168_enable_source_r0_age2_q <= 2'd0;
    else capture_b1_c1_s168_enable_source_r0_age2_q <= capture_b1_c1_s168_enable_source_r0_age1_q;
    if (!rst_n) capture_b1_c1_s171_enable_source_r0_next_q <= 2'd0;
    else capture_b1_c1_s171_enable_source_r0_next_q <= (capture_b1_c1_s171_enable_source_issue ? (($unsigned(capture_b1_c1_s171_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b1_c1_s171_enable_source_r0_next_q + 2'd1)) : capture_b1_c1_s171_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s171_enable_source_r0_age0_q <= 2'd0;
    else capture_b1_c1_s171_enable_source_r0_age0_q <= capture_b1_c1_s171_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s171_enable_source_r0_age1_q <= 2'd0;
    else capture_b1_c1_s171_enable_source_r0_age1_q <= capture_b1_c1_s171_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s171_enable_source_r0_age2_q <= 2'd0;
    else capture_b1_c1_s171_enable_source_r0_age2_q <= capture_b1_c1_s171_enable_source_r0_age1_q;
    if (!rst_n) capture_b1_c1_s176_enable_source_r0_next_q <= 2'd0;
    else capture_b1_c1_s176_enable_source_r0_next_q <= (capture_b1_c1_s176_enable_source_issue ? (($unsigned(capture_b1_c1_s176_enable_source_r0_next_q) == $unsigned(2'd2)) ? 2'd0 : (capture_b1_c1_s176_enable_source_r0_next_q + 2'd1)) : capture_b1_c1_s176_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c1_s176_enable_source_r0_age0_q <= 2'd0;
    else capture_b1_c1_s176_enable_source_r0_age0_q <= capture_b1_c1_s176_enable_source_r0_next;
    if (!rst_n) capture_b1_c1_s176_enable_source_r0_age1_q <= 2'd0;
    else capture_b1_c1_s176_enable_source_r0_age1_q <= capture_b1_c1_s176_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c1_s176_enable_source_r0_age2_q <= 2'd0;
    else capture_b1_c1_s176_enable_source_r0_age2_q <= capture_b1_c1_s176_enable_source_r0_age1_q;
    if (!rst_n) capture_b1_c2_s7_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c2_s7_enable_source_r0_next_q <= (capture_b1_c2_s7_enable_source_issue ? (($unsigned(capture_b1_c2_s7_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c2_s7_enable_source_r0_next_q + 1'd1)) : capture_b1_c2_s7_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c2_s7_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c2_s7_enable_source_r0_age0_q <= capture_b1_c2_s7_enable_source_r0_next;
    if (!rst_n) capture_b1_c2_s7_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c2_s7_enable_source_r0_age1_q <= capture_b1_c2_s7_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c2_s13_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c2_s13_enable_source_r0_next_q <= (capture_b1_c2_s13_enable_source_issue ? (($unsigned(capture_b1_c2_s13_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c2_s13_enable_source_r0_next_q + 1'd1)) : capture_b1_c2_s13_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c2_s13_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c2_s13_enable_source_r0_age0_q <= capture_b1_c2_s13_enable_source_r0_next;
    if (!rst_n) capture_b1_c2_s13_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c2_s13_enable_source_r0_age1_q <= capture_b1_c2_s13_enable_source_r0_age0_q;
    pipeline_b1_v4098_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1_write_1_0_4098_data : pipeline_b1_v4098_g0_q);
    pipeline_b1_v4099_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1_write_1_0_4099_data : pipeline_b1_v4099_g0_q);
    pipeline_b1_v4100_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1_write_1_0_4100_data : pipeline_b1_v4100_g0_q);
end

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk1_c1_s140_bank0_en = (blk1_r0_live && blk1_commit[1]);
assign bank_0_p0_en = memory_commands_blk1_c1_s140_bank0_en;

// Architectural write networks (one-hot per context row)

// Local completion-value write enables

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk1_r0_live) begin
        end
    end
end

always @(posedge clk) begin
    if (capture_b1_c1_s23_enable_source_issue) lreg_b1_c1_s23_23[capture_b1_c1_s23_enable_source_allocated] <= direct_out_b1_c1_s23_use_e1_exclude_c1_s23;
    if (capture_b1_c1_s24_enable_source_issue) lreg_b1_c1_s24_24[capture_b1_c1_s24_enable_source_allocated] <= direct_out_b1_c1_s24_use_e1_exclude_c1_s24;
    if (capture_b1_c1_s26_enable_source_issue) lreg_b1_c1_s26_26[capture_b1_c1_s26_enable_source_allocated] <= direct_out_b1_c1_s26_use_e1_exclude_c1_s26;
    if (capture_b1_c1_s27_enable_source_issue) lreg_b1_c1_s27_27[capture_b1_c1_s27_enable_source_allocated] <= direct_out_b1_c1_s27_use_e1_exclude_c1_s27;
    if (capture_b1_c1_s30_enable_source_issue) lreg_b1_c1_s30_30[capture_b1_c1_s30_enable_source_allocated] <= direct_out_b1_c1_s30_use_e1_exclude_c1_s30;
    if (capture_b1_c1_s32_enable_source_issue) lreg_b1_c1_s32_32[capture_b1_c1_s32_enable_source_allocated] <= direct_out_b1_c1_s32_use_e1_exclude_c1_s32;
    if (capture_b1_c1_s59_enable_source_issue) lreg_b1_c1_s59_59[capture_b1_c1_s59_enable_source_allocated] <= direct_out_b1_c1_s59_use_e1_exclude_c1_s59;
    if (capture_b1_c1_s91_enable_source_issue) lreg_b1_c1_s91_91[capture_b1_c1_s91_enable_source_allocated] <= direct_out_b1_c1_s91_use_e1_exclude_c1_s91;
    if (capture_b1_c1_s92_enable_source_issue) lreg_b1_c1_s92_92[capture_b1_c1_s92_enable_source_allocated] <= direct_out_b1_c1_s92_use_e1_exclude_c1_s92;
    if (capture_b1_c1_s93_enable_source_issue) lreg_b1_c1_s93_93[capture_b1_c1_s93_enable_source_allocated] <= direct_out_b1_c1_s93_use_e1_exclude_c1_s93;
    if (capture_b1_c1_s103_enable_source_issue) lreg_b1_c1_s103_103[capture_b1_c1_s103_enable_source_allocated] <= direct_out_b1_c1_s103_use_e1_exclude_c1_s103;
    if (capture_b1_c1_s104_enable_source_issue) lreg_b1_c1_s104_104[capture_b1_c1_s104_enable_source_allocated] <= direct_out_b1_c1_s104_use_e1_exclude_c1_s104;
    lreg_b1_c1_s135_135 <= direct_out_b1_c1_s135_use_e1_exclude_c1_s135;
    lreg_b1_c1_s159_159 <= direct_out_b1_c1_s159_use_e1_exclude_c1_s159;
    if (capture_b1_c1_s163_enable_source_issue) lreg_b1_c1_s163_163[capture_b1_c1_s163_enable_source_allocated] <= direct_out_b1_c1_s163_use_e1_exclude_c1_s163;
    if (capture_b1_c1_s168_enable_source_issue) lreg_b1_c1_s168_168[capture_b1_c1_s168_enable_source_allocated] <= direct_out_b1_c1_s168_use_e1_exclude_c1_s168;
    lreg_b1_c1_s170_170 <= direct_out_b1_c1_s170_use_e1_exclude_c1_s170;
    if (capture_b1_c1_s171_enable_source_issue) lreg_b1_c1_s171_171[capture_b1_c1_s171_enable_source_allocated] <= direct_out_b1_c1_s171_use_e1_exclude_c1_s171;
    lreg_b1_c1_s172_172 <= direct_out_b1_c1_s172_use_e1_exclude_c1_s172;
    lreg_b1_c1_s173_173 <= direct_out_b1_c1_s173_use_e1_exclude_c1_s173;
    lreg_b1_c1_s175_175 <= direct_out_b1_c1_s175_use_e1_exclude_c1_s175;
    if (capture_b1_c1_s176_enable_source_issue) lreg_b1_c1_s176_176[capture_b1_c1_s176_enable_source_allocated] <= direct_out_b1_c1_s176_use_e1_exclude_c1_s176;
    lreg_b1_c1_s183_183 <= direct_out_b1_c1_s183_use_e1_exclude_c1_s183;
    lreg_b1_c1_s187_187 <= direct_out_b1_c1_s187_use_e1_exclude_c1_s187;
    lreg_b1_c1_s188_188 <= direct_out_b1_c1_s188_use_e1_exclude_c1_s188;
    if (capture_b1_c2_s7_enable_source_issue) lreg_b1_c2_s7_7[capture_b1_c2_s7_enable_source_allocated] <= direct_out_b1_c2_s7_use_e2_exclude_c2_s7;
    if (capture_b1_c2_s13_enable_source_issue) lreg_b1_c2_s13_13[capture_b1_c2_s13_enable_source_allocated] <= direct_out_b1_c2_s13_use_e2_exclude_c2_s13;
    lreg_b1_c3_s37_37 <= direct_out_b1_c3_s37_use_e3_exclude_c3_s37;
    lreg_b1_c3_s38_38 <= direct_out_b1_c3_s38_use_e3_exclude_c3_s38;
    lreg_b1_c3_s39_39 <= direct_out_b1_c3_s39_use_e3_exclude_c3_s39;
    lreg_b1_c3_s44_44 <= direct_out_b1_c3_s44_use_e3_exclude_c3_s44;
end

endmodule

module sgames_video__siderix_regfile #(
    parameter integer WORD_W = 32,
    parameter integer ADDR_W = 1,
    parameter integer DEPTH = 1,
    parameter integer PORTS = 1,
    parameter integer READ_LATENCY = 0,
    parameter integer FORWARD_NODES = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES : 1)-1:0] FORWARD_BALANCED = 0,
    parameter [((FORWARD_NODES > 0) ? FORWARD_NODES*32 : 1)-1:0] FORWARD_OLDER = 0, FORWARD_NEWER = 0,
    parameter [PORTS*32-1:0] FORWARD_ROOTS = 0,
    parameter integer FORWARD_PAIRS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS*32 : 1)-1:0] FORWARD_WRITERS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS*32 : 1)-1:0] FORWARD_READERS = 0,
    parameter [((FORWARD_PAIRS > 0) ? FORWARD_PAIRS : 1)-1:0] FORWARD_SAME_WORD = 0,
    parameter integer WRITE_PRIORITIES = 0,
    parameter [((WRITE_PRIORITIES > 0) ? WRITE_PRIORITIES*32 : 1)-1:0] PRIORITY_BEFORE = 0,
    parameter [((WRITE_PRIORITIES > 0) ? WRITE_PRIORITIES*32 : 1)-1:0] PRIORITY_AFTER = 0,
    parameter [((WRITE_PRIORITIES > 0) ? WRITE_PRIORITIES : 1)-1:0] PRIORITY_SAME_WORD = 0,
    parameter integer WRITE_GRANULE_W = WORD_W,
    parameter integer WRITE_LANES = (WORD_W + WRITE_GRANULE_W - 1) / WRITE_GRANULE_W,
    parameter integer READ_ONLY = 0,
    // Packed compiler-authored edges. A FULL port explicitly reaches all rows;
    // otherwise OFFSETS[p..p+1] indexes that port's constant ROWS connections.
    parameter [PORTS-1:0] READ_FULL = {PORTS{1'b1}},
    parameter [PORTS-1:0] WRITE_FULL = {PORTS{1'b1}},
    parameter integer READ_CONNECTIONS = 0,
    parameter integer WRITE_CONNECTIONS = 0,
    parameter [(PORTS+1)*32-1:0] READ_OFFSETS = 0,
    parameter [(PORTS+1)*32-1:0] WRITE_OFFSETS = 0,
    parameter [((READ_CONNECTIONS > 0) ? READ_CONNECTIONS*ADDR_W : 1)-1:0] READ_ROWS = 0,
    parameter [((WRITE_CONNECTIONS > 0) ? WRITE_CONNECTIONS*ADDR_W : 1)-1:0] WRITE_ROWS = 0,
    parameter integer INIT_ENABLE = 0,
    parameter [((INIT_ENABLE != 0) ? (DEPTH*WORD_W) : 1)-1:0] INIT_WORDS = 1'b0
) (
    input  wire                         clk,
    input  wire                         reset,
    input  wire [PORTS-1:0]             en,
    input  wire [PORTS-1:0]             we,
    input  wire [PORTS*ADDR_W-1:0]      addr,
    input  wire [PORTS*ADDR_W-1:0]      read_index,
    input  wire [PORTS*WRITE_LANES-1:0] be,
    input  wire [PORTS*WORD_W-1:0]      wdata,
    output wire [PORTS*WORD_W-1:0]      rdata
);
    (* ram_style = "registers" *) reg [WORD_W-1:0] mem [0:DEPTH-1];
    localparam [DEPTH*WORD_W-1:0] INITIAL_WORDS =
        (INIT_ENABLE != 0) ? INIT_WORDS : {DEPTH*WORD_W{1'b0}};
    function automatic [WORD_W-1:0] initial_word(input integer row);
        initial_word = INITIAL_WORDS[row*WORD_W +: WORD_W];
    endfunction
    integer port_i, other_i;
    reg [PORTS*WRITE_LANES-1:0] commit_be;
    generate if (WRITE_PRIORITIES > 0) begin : gen_write_prio
        integer pair_p, before_p, after_p;
        always @* begin
            commit_be = be;
            for (pair_p = 0; pair_p < WRITE_PRIORITIES; pair_p = pair_p + 1) begin
                before_p = PRIORITY_BEFORE[pair_p*32 +: 32];
                after_p = PRIORITY_AFTER[pair_p*32 +: 32];
                if (en[after_p] && we[after_p] &&
                    (PRIORITY_SAME_WORD[pair_p] || addr[before_p*ADDR_W +: ADDR_W] == addr[after_p*ADDR_W +: ADDR_W]))
                    commit_be[before_p*WRITE_LANES +: WRITE_LANES] =
                        commit_be[before_p*WRITE_LANES +: WRITE_LANES] & ~be[after_p*WRITE_LANES +: WRITE_LANES];
            end
        end
    end else begin : gen_write_direct
        always @* commit_be = be;
    end endgenerate

    // Transpose the authored port-to-row edges at elaboration time.
    function automatic [PORTS-1:0] row_writers(input integer row);
        integer p, e;
        begin
            row_writers = WRITE_FULL;
            for (p = 0; p < PORTS; p = p + 1)
                for (e = WRITE_OFFSETS[p*32 +: 32];
                     e < WRITE_OFFSETS[(p+1)*32 +: 32]; e = e + 1)
                    if (WRITE_ROWS[e*ADDR_W +: ADDR_W] == row)
                        row_writers[p] = 1'b1;
        end
    endfunction
    function automatic integer first_writer(input [PORTS-1:0] writers);
        integer p;
        begin
            first_writer = -1;
            for (p = PORTS-1; p >= 0; p = p - 1)
                if (writers[p]) first_writer = p;
        end
    endfunction

    genvar row_g, lane_g, writer_g;
    generate if (!READ_ONLY) begin : gen_storage
        for (row_g = 0; row_g < DEPTH; row_g = row_g + 1) begin : gen_row
            localparam [PORTS-1:0] WRITERS = row_writers(row_g);
            localparam integer FIRST = first_writer(WRITERS);
            localparam [WORD_W-1:0] INITIAL = initial_word(row_g);
            for (lane_g = 0; lane_g < WRITE_LANES; lane_g = lane_g + 1) begin : gen_lane
                localparam integer LOW = lane_g*WRITE_GRANULE_W;
                localparam integer WIDTH = (WORD_W-LOW < WRITE_GRANULE_W) ? WORD_W-LOW : WRITE_GRANULE_W;
                initial mem[row_g][LOW +: WIDTH] = INITIAL[LOW +: WIDTH];
                if (FIRST >= 0) begin : gen_write
                    wire [PORTS-1:0] enabled;
                    for (writer_g = 0; writer_g < PORTS; writer_g = writer_g + 1) begin : gen_writer
                        if (WRITERS[writer_g]) begin : gen_connected
                            localparam integer FIXED = !WRITE_FULL[writer_g] &&
                                WRITE_OFFSETS[(writer_g+1)*32 +: 32] - WRITE_OFFSETS[writer_g*32 +: 32] == 1;
                            assign enabled[writer_g] = en[writer_g] && we[writer_g] &&
                                commit_be[writer_g*WRITE_LANES + lane_g] &&
                                (FIXED || addr[writer_g*ADDR_W +: ADDR_W] == row_g);
                        end else begin : gen_disconnected
                            assign enabled[writer_g] = 1'b0;
                        end
                    end
                    reg [WIDTH-1:0] data;
                    integer p;
                    always @* begin
                        // CE ignores D while idle; a singleton is a direct wire.
                        data = wdata[FIRST*WORD_W + LOW +: WIDTH];
                        for (p = FIRST+1; p < PORTS; p = p + 1)
                            if (WRITERS[p] && enabled[p]) data = wdata[p*WORD_W + LOW +: WIDTH];
                    end
                    always @(posedge clk)
                        if (reset) mem[row_g][LOW +: WIDTH] <= INITIAL[LOW +: WIDTH];
                        else if (|enabled) mem[row_g][LOW +: WIDTH] <= data;
                end
            end
        end
    end endgenerate

    always @(posedge clk) begin
        if (!reset) begin
            for (port_i = 0; port_i < PORTS; port_i = port_i + 1) begin
`ifndef SYNTHESIS
                if (en[port_i] && addr[port_i*ADDR_W +: ADDR_W] >= DEPTH)
                    $fatal(1, "siderix_regfile: port %0d addr %0d out of range for DEPTH=%0d",
                           port_i, addr[port_i*ADDR_W +: ADDR_W], DEPTH);
                for (other_i = 0; other_i < port_i; other_i = other_i + 1)
                    if (en[port_i] && we[port_i] && en[other_i] && we[other_i] &&
                        addr[port_i*ADDR_W +: ADDR_W] == addr[other_i*ADDR_W +: ADDR_W] &&
                        |(commit_be[port_i*WRITE_LANES +: WRITE_LANES] & commit_be[other_i*WRITE_LANES +: WRITE_LANES]))
                        $fatal(1, "siderix_regfile: ports %0d and %0d write one word", other_i, port_i);
`endif
            end
        end
    end

    genvar port_g;
    generate for (port_g = 0; port_g < PORTS; port_g = port_g + 1) begin : gen_port
        localparam integer FIRST = READ_OFFSETS[port_g*32 +: 32];
        localparam integer LIMIT = READ_OFFSETS[(port_g+1)*32 +: 32];
        wire [WORD_W-1:0] stored_word;
        wire [WORD_W-1:0] word;
        if (READ_FULL[port_g]) begin : gen_full
            assign stored_word = (READ_ONLY ? initial_word(addr[port_g*ADDR_W +: ADDR_W]) : mem[addr[port_g*ADDR_W +: ADDR_W]]);
        end else if (LIMIT == FIRST) begin : gen_none
            assign stored_word = {WORD_W{1'b0}};
        end else if (LIMIT == FIRST + 1) begin : gen_fixed
            assign stored_word = (READ_ONLY ? initial_word(READ_ROWS[FIRST*ADDR_W +: ADDR_W]) : mem[READ_ROWS[FIRST*ADDR_W +: ADDR_W]]);
        end else begin : gen_indexed
            localparam integer CONNECTIONS = LIMIT - FIRST;
            localparam integer INDEX_W = $clog2(CONNECTIONS);
            wire [WORD_W-1:0] slot [0:CONNECTIONS-1];
            genvar slot_g;
            for (slot_g = 0; slot_g < CONNECTIONS; slot_g = slot_g + 1) begin : gen_slot
                localparam integer ROW = READ_ROWS[(FIRST+slot_g)*ADDR_W +: ADDR_W];
                assign slot[slot_g] = READ_ONLY ? initial_word(ROW) : mem[ROW];
            end
            assign stored_word = slot[read_index[port_g*ADDR_W +: INDEX_W]];
        end
        sgames_video__siderix_memory_forward #(.WORD_W(WORD_W), .ADDR_W(ADDR_W), .PORTS(PORTS),
            .WRITE_GRANULE_W(WRITE_GRANULE_W), .READER(port_g),
            .PAIRS(FORWARD_PAIRS), .WRITERS(FORWARD_WRITERS),
            .READERS(FORWARD_READERS), .SAME_WORD(FORWARD_SAME_WORD),
            .NODES(FORWARD_NODES), .OLDER(FORWARD_OLDER), .NEWER(FORWARD_NEWER), .BALANCED(FORWARD_BALANCED),
            .ROOT(FORWARD_ROOTS[port_g*32 +: 32])) bypass (
            .stored_word(stored_word), .en(en & we), .addr(addr), .be(be),
            .wdata(wdata), .word(word));
        if (READ_LATENCY == 0 || (!READ_FULL[port_g] && LIMIT == FIRST)) begin : gen_read_comb
            assign rdata[port_g*WORD_W +: WORD_W] = word;
        end else begin : gen_read_registered
            reg [WORD_W-1:0] pipe [0:READ_LATENCY-1];
            integer stage;
            always @(posedge clk) begin
                if (reset)
                    for (stage = 0; stage < READ_LATENCY; stage = stage + 1)
                        pipe[stage] <= {WORD_W{1'b0}};
                else begin
                    if (en[port_g] && !we[port_g]) pipe[0] <= word;
                    for (stage = 1; stage < READ_LATENCY; stage = stage + 1)
                        pipe[stage] <= pipe[stage-1];
                end
            end
            assign rdata[port_g*WORD_W +: WORD_W] = pipe[READ_LATENCY-1];
        end
    end endgenerate
endmodule

module sgames_video__siderix_operator_f0_d1000000002_service4_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    output [31:0] stream_pin_endpoint0_field1,
    input [31:0] stream_pin_endpoint0_ingress0,
    input [31:0] stream_pin_endpoint0_ingress1,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output [1:0] stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output [1:0] stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    input stream_pin_endpoint1_available_next,
    output [1:0] stream_pin_endpoint1_reserved_next,
    output stream_pin_endpoint1_quota_next,
    output [26:0] stream_pin_endpoint1_field0
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_layer_in;
    string siderix_stream_video_out;
    `endif
    // M14 kernel interface contract:
//   param `layer_in` (in, stream [64b, 2 field(s), 8B storage], axis, data=64b) → stream `layer_in`
//   param `video_out` (out, stream [27b, 1 field(s), 4B storage], axis, data=27b) → stream `video_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk1000001_admission_first_q = 1'd1;
reg blk1000001_token_first_s0 = 1'd0;
reg blk1000001_token_first_s1 = 1'd0;
reg blk1000001_token_first_s2 = 1'd0;
reg blk1000001_token_last_token_s0 = 1'd0;
reg blk1000001_token_last_token_s1 = 1'd0;
reg blk1000001_token_last_token_s2 = 1'd0;
reg blk1000001_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk1000001_r0_token_q = 1'd0;
reg [2:0] blk1000001_valid_q = 3'd0;
reg stream_capture_b1_c0_p0_full_r0 = 1'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg [1:0] stream_reserved_p1 = 2'd0;
reg [31:0] pipeline_b1_v4098_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4099_g0_q = 32'd0;
wire blk1000001_admission_first = blk1000001_admission_first_q;
wire blk1000001_r0_preparation;
wire blk1000001_r0_admit;
wire blk1000001_r0_preparation_next;
wire blk1000001_r0_live = blk1000001_r0_token_q;
wire blk1000001_r0_c1_active = (blk1000001_r0_live & (((blk1000001_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk1000001_r0_c2_active = (blk1000001_r0_live & (((blk1000001_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk1000001_r0_c3_active = (blk1000001_r0_live & (((blk1000001_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk1000001_r0_c0_selected = (blk1000001_r0_admit & blk1000001_r0_live);
wire blk1000001_r0_c1_selected = (blk1000001_r0_c1_active & blk1000001_r0_live);
wire blk1000001_r0_c2_selected = (blk1000001_r0_c2_active & blk1000001_r0_live);
wire blk1000001_r0_c3_selected = (blk1000001_r0_c3_active & blk1000001_r0_live);
wire [3:0] blk1000001_commit = {blk1000001_r0_c3_selected, blk1000001_r0_c2_selected, blk1000001_r0_c1_selected, blk1000001_r0_c0_selected};
wire [25:0] direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0;
wire [19:0] direct_out_b1000001_c1_s1_use_e1_exclude_c1_s1;
wire [3:0] direct_out_b1000001_c1_s2_use_e1_exclude_c1_s2 = direct_out_b1000001_c1_s1_use_e1_exclude_c1_s1[3:0];
wire [27:0] direct_out_b1000001_c1_s3_use_e1_exclude_c1_s3;
wire [27:0] direct_out_b1000001_c1_s4_use_e1_exclude_c1_s4 = (direct_out_b1000001_c1_s3_use_e1_exclude_c1_s3 | {{2{1'b0}}, direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0});
wire direct_out_b1000001_c1_s5_use_e1_exclude_c1_s5 = (!(|{{28{1'b0}}, direct_out_b1000001_c1_s2_use_e1_exclude_c1_s2}));
wire [1:0] direct_out_b1000001_c1_s6_use_e1_exclude_c1_s6 = direct_out_b1000001_c1_s4_use_e1_exclude_c1_s4[1:0];
wire direct_out_b1000001_c1_s7_use_e1_exclude_c1_s7 = (!(|{{30{1'b0}}, direct_out_b1000001_c1_s6_use_e1_exclude_c1_s6}));
wire [21:0] direct_out_b1000001_c1_s8_use_e1_exclude_c1_s8;
wire [5:0] direct_out_b1000001_c1_s9_use_e1_exclude_c1_s9 = ({{2{1'b0}}, direct_out_b1000001_c1_s2_use_e1_exclude_c1_s2} << 2);
wire [7:0] direct_out_b1000001_c1_s10_use_e1_exclude_c1_s10 = (direct_out_b1000001_c1_s8_use_e1_exclude_c1_s8[7:0] & 8'd192);
wire [7:0] direct_out_b1000001_c1_s11_use_e1_exclude_c1_s11 = (direct_out_b1000001_c1_s10_use_e1_exclude_c1_s10 | {{2{1'b0}}, direct_out_b1000001_c1_s9_use_e1_exclude_c1_s9});
wire [5:0] direct_out_b1000001_c1_s12_use_e1_exclude_c1_s12 = (direct_out_b1000001_c1_s11_use_e1_exclude_c1_s11 >> 2);
wire [5:0] direct_out_b1000001_c1_s15_use_e1_exclude_c1_s15;
wire direct_out_b1000001_c1_s17_use_e1_exclude_c1_s17 = (!(|{{26{1'b0}}, direct_out_b1000001_c1_s15_use_e1_exclude_c1_s15}));
wire [31:0] direct_out_b1000001_c1_s18_use_e1_exclude_c1_s18;
wire [27:0] direct_out_b1000001_c1_s19_use_e1_exclude_c1_s19 = (direct_out_b1000001_c1_s17_use_e1_exclude_c1_s17 ? {{2{1'b0}}, direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0} : direct_out_b1000001_c1_s3_use_e1_exclude_c1_s3);
wire [1:0] direct_out_b1000001_c1_s20_use_e1_exclude_c1_s20 = direct_out_b1000001_c1_s19_use_e1_exclude_c1_s19[1:0];
wire [31:0] direct_out_b1000001_c1_s21_use_e1_exclude_c1_s21 = ({{2{(($signed(direct_out_b1000001_c1_s18_use_e1_exclude_c1_s18[29:0]) < 30'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c1_s18_use_e1_exclude_c1_s18[29:0]} << 2);
wire [5:0] direct_out_b1000001_c1_s22_use_e1_exclude_c1_s22 = (direct_out_b1000001_c1_s21_use_e1_exclude_c1_s21[5:0] & 6'd60);
wire [5:0] direct_out_b1000001_c1_s23_use_e1_exclude_c1_s23 = (direct_out_b1000001_c1_s22_use_e1_exclude_c1_s22 | {{4{1'b0}}, direct_out_b1000001_c1_s20_use_e1_exclude_c1_s20});
wire [7:0] direct_out_b1000001_c1_s24_use_e1_exclude_c1_s24 = ({{2{1'b0}}, direct_out_b1000001_c1_s23_use_e1_exclude_c1_s23} | direct_out_b1000001_c1_s10_use_e1_exclude_c1_s10);
wire [31:0] direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26;
wire [15:0] direct_out_b1000001_c1_s27_use_e1_exclude_c1_s27 = (direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26 >> 16);
wire [7:0] direct_out_b1000001_c1_s28_use_e1_exclude_c1_s28 = direct_out_b1000001_c1_s27_use_e1_exclude_c1_s27[7:0];
wire [5:0] direct_out_b1000001_c1_s29_use_e1_exclude_c1_s29 = (direct_out_b1000001_c1_s28_use_e1_exclude_c1_s28 >> 2);
wire [7:0] direct_out_b1000001_c1_s30_use_e1_exclude_c1_s30 = direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26[7:0];
wire [5:0] direct_out_b1000001_c1_s31_use_e1_exclude_c1_s31 = (direct_out_b1000001_c1_s30_use_e1_exclude_c1_s30 >> 2);
wire [23:0] direct_out_b1000001_c1_s32_use_e1_exclude_c1_s32 = (direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26 >> 8);
wire [8:0] direct_out_b1000001_c1_s33_use_e1_exclude_c1_s33 = ({{1{1'b0}}, direct_out_b1000001_c1_s28_use_e1_exclude_c1_s28} - {{3{1'b0}}, direct_out_b1000001_c1_s29_use_e1_exclude_c1_s29});
wire [24:0] direct_out_b1000001_c1_s34_use_e1_exclude_c1_s34 = ({{16{(($signed(direct_out_b1000001_c1_s33_use_e1_exclude_c1_s33) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c1_s33_use_e1_exclude_c1_s33} << 16);
wire [7:0] direct_out_b1000001_c1_s35_use_e1_exclude_c1_s35 = direct_out_b1000001_c1_s32_use_e1_exclude_c1_s32[7:0];
wire [5:0] direct_out_b1000001_c1_s36_use_e1_exclude_c1_s36 = (direct_out_b1000001_c1_s35_use_e1_exclude_c1_s35 >> 2);
wire [8:0] direct_out_b1000001_c1_s37_use_e1_exclude_c1_s37 = ({{1{1'b0}}, direct_out_b1000001_c1_s30_use_e1_exclude_c1_s30} - {{3{1'b0}}, direct_out_b1000001_c1_s31_use_e1_exclude_c1_s31});
wire [13:0] direct_out_b1000001_c1_s38_use_e1_exclude_c1_s38;
wire [8:0] direct_out_b1000001_c1_s39_use_e1_exclude_c1_s39 = ({{1{1'b0}}, direct_out_b1000001_c1_s35_use_e1_exclude_c1_s35} - {{3{1'b0}}, direct_out_b1000001_c1_s36_use_e1_exclude_c1_s36});
wire [16:0] direct_out_b1000001_c1_s40_use_e1_exclude_c1_s40 = ({{8{(($signed(direct_out_b1000001_c1_s39_use_e1_exclude_c1_s39) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c1_s39_use_e1_exclude_c1_s39} << 8);
wire [25:0] direct_out_b1000001_c1_s41_use_e1_exclude_c1_s41 = ({{17{(($signed(direct_out_b1000001_c1_s37_use_e1_exclude_c1_s37) < 9'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c1_s37_use_e1_exclude_c1_s37} | {{1{(($signed(direct_out_b1000001_c1_s34_use_e1_exclude_c1_s34) < 25'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c1_s34_use_e1_exclude_c1_s34});
wire [1:0] direct_out_b1000001_c1_s42_use_e1_exclude_c1_s42 = direct_out_b1000001_c1_s38_use_e1_exclude_c1_s38[1:0];
wire [11:0] direct_out_b1000001_c1_s43_use_e1_exclude_c1_s43;
wire direct_out_b1000001_c1_s44_use_e1_exclude_c1_s44 = direct_out_b1000001_c1_s43_use_e1_exclude_c1_s43[0];
wire [25:0] direct_out_b1000001_c1_s45_use_e1_exclude_c1_s45 = ({{9{(($signed(direct_out_b1000001_c1_s40_use_e1_exclude_c1_s40) < 17'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c1_s40_use_e1_exclude_c1_s40} | direct_out_b1000001_c1_s41_use_e1_exclude_c1_s41);
wire [30:0] direct_out_b1000001_c1_s46_use_e1_exclude_c1_s46 = (direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26 >> 1);
wire [22:0] direct_out_b1000001_c1_s47_use_e1_exclude_c1_s47 = (direct_out_b1000001_c1_s46_use_e1_exclude_c1_s46[22:0] & 23'd8323072);
wire [14:0] direct_out_b1000001_c1_s48_use_e1_exclude_c1_s48 = (direct_out_b1000001_c1_s46_use_e1_exclude_c1_s46[14:0] & 15'd32512);
wire [6:0] direct_out_b1000001_c1_s49_use_e1_exclude_c1_s49 = (direct_out_b1000001_c1_s30_use_e1_exclude_c1_s30 >> 1);
wire [22:0] direct_out_b1000001_c1_s50_use_e1_exclude_c1_s50 = ({{16{1'b0}}, direct_out_b1000001_c1_s49_use_e1_exclude_c1_s49} | direct_out_b1000001_c1_s47_use_e1_exclude_c1_s47);
wire [22:0] direct_out_b1000001_c1_s51_use_e1_exclude_c1_s51 = ({{8{1'b0}}, direct_out_b1000001_c1_s48_use_e1_exclude_c1_s48} | direct_out_b1000001_c1_s50_use_e1_exclude_c1_s50);
wire direct_out_b1000001_c1_s52_use_e1_exclude_c1_s52 = (|{{30{1'b0}}, direct_out_b1000001_c1_s42_use_e1_exclude_c1_s42});
wire direct_out_b1000001_c1_s53_use_e1_exclude_c1_s53 = ($unsigned({{30{1'b0}}, direct_out_b1000001_c1_s42_use_e1_exclude_c1_s42}) == $unsigned(32'd1));
wire direct_out_b1000001_c1_s54_use_e1_exclude_c1_s54 = (direct_out_b1000001_c1_s44_use_e1_exclude_c1_s44 & direct_out_b1000001_c1_s52_use_e1_exclude_c1_s52);
wire [31:0] direct_out_b1000001_c1_s55_use_e1_exclude_c1_s55;
wire direct_out_b1000001_c1_s56_use_e1_exclude_c1_s56 = $unsigned($signed(direct_out_b1000001_c1_s55_use_e1_exclude_c1_s55) >>> 31);
wire [31:0] direct_out_b1000001_c1_s57_use_e1_exclude_c1_s57;
wire [26:0] direct_out_b1000001_c1_s58_use_e1_exclude_c1_s58 = (direct_out_b1000001_c1_s57_use_e1_exclude_c1_s57[26:0] & 27'd100663296);
wire [31:0] direct_out_b1000001_c2_s1_use_e2_exclude_c2_s1;
wire [23:0] direct_out_b1000001_c2_s2_use_e2_exclude_c2_s2 = direct_out_b1000001_c2_s1_use_e2_exclude_c2_s1[23:0];
wire [24:0] direct_out_b1000001_c2_s3_use_e2_exclude_c2_s3 = ({{1{1'b0}}, direct_out_b1000001_c2_s2_use_e2_exclude_c2_s2} | 25'd16777216);
wire [26:0] direct_out_b1000001_c2_s5_use_e2_exclude_c2_s5;
wire [2:0] blk1000001_valid_next_use_e0 = (((blk1000001_valid_q & (3'd7 ^ ({{2{1'b0}}, blk1000001_r0_c2_selected} << 1))) << 1) | {{2{1'b0}}, blk1000001_r0_admit});
wire [31:0] pipeline_b1_v4098_g0_read_e1_w32u = pipeline_b1_v4098_g0_q;
wire [5:0] pipeline_b1_v4098_g0_read_e1_w6u = pipeline_b1_v4098_g0_q;
wire [21:0] pipeline_b1_v4098_g0_read_e1_w22u = pipeline_b1_v4098_g0_q;
wire [28:0] pipeline_b1_v4098_g0_read_e1_w29u = pipeline_b1_v4098_g0_q;
wire [31:0] pipeline_b1_v4099_g0_read_e1_w32u = pipeline_b1_v4099_g0_q;
wire blk1000001_r0_live_next = (blk1000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
wire stream_capture_b1_c0_p0_take_r0;
wire stream_capture_b1_c0_p0_admission_ready_r0 = (stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0);
wire input_capture_p0_next_owner = (((blk1000001_r0_preparation_next & stream_pin_endpoint1_available_next) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1000001_r0_admit)))) ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire [1:0] stream_reserved_p1_next = ((stream_reserved_p1 + {{1{1'b0}}, blk1000001_r0_admit}) - {{1{1'b0}}, blk1000001_r0_c2_selected});
wire [1:0] endpoint1_reserved = stream_reserved_p1;
wire [31:0] blk1000001_write_1_0_4099_data = stream_pin_endpoint0_ingress0[31:0];
wire [31:0] blk1000001_write_1_0_4098_data = stream_pin_endpoint0_ingress1[31:0];
// Stationary architectural register homes (one per
// register x invocation context; never per block).

// bank_3 (64 words × 32 bits)
wire bank_3_p0_en;
wire signed [31:0] bank_3_p0_wdata = 32'd0;
wire signed [31:0] bank_3_p0_rdata;
sgames_video__siderix_regfile #(.WORD_W(32), .ADDR_W(6), .DEPTH(64), .PORTS(1), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .READ_FULL({1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({32'he8eef9, 32'hddd0f7, 32'hf7e4b8, 32'hf7ccd6, 32'hc4f0d9, 32'hc2e8f5, 32'hd2dcf0, 32'hdfe7f5, 32'hd5e0f2, 32'he2eaf7, 32'hd0dcf0, 32'hbdd2f2, 32'hdce5f5, 32'hedf2fa, 32'hd3ddf0, 32'he6ecf7, 32'h61c0f, 32'h8291a, 32'h18360c, 32'hc3626, 32'hb381b, 32'h93326, 32'h6170c, 32'h31008, 32'h71a0e, 32'h41209, 32'h61c0f, 32'h103d23, 32'h82414, 32'h4160b, 32'h10804, 32'h20c06, 32'h1c1005, 32'h291508, 32'h3d2607, 32'h3d1206, 32'h2b1907, 32'h2e1a06, 32'h170d04, 32'h100802, 32'h190e04, 32'h120a03, 32'h1c1005, 32'h3b210a, 32'h221306, 32'h160c04, 32'h80401, 32'hd0702, 32'hd162b, 32'h1d123d, 32'h342308, 32'h380d1b, 32'h92a1c, 32'h82a3b, 32'hb1328, 32'h70d1c, 32'hc172e, 32'h81122, 32'hd1832, 32'h193260, 32'h111e3c, 32'ha1226, 32'h40710, 32'h50814})) bank_3 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_3_p0_en}),
    .we({1'd0}),
    .addr({direct_out_b1000001_c1_s12_use_e1_exclude_c1_s12[5:0]}),
    .read_index({6'd0}),
    .be({1'd1}),
    .wdata({bank_3_p0_wdata[31:0]}),
    .rdata({bank_3_p0_rdata})
);

// bank_7 (256 words × 32 bits)
wire bank_7_p0_en;
wire signed [31:0] bank_7_p0_wdata = 32'd0;
wire signed [31:0] bank_7_p0_rdata;
sgames_video__siderix_regfile #(.WORD_W(32), .ADDR_W(8), .DEPTH(256), .PORTS(1), .READ_LATENCY(0), .WRITE_GRANULE_W(32), .READ_FULL({1'd1}), .READ_CONNECTIONS(0), .READ_OFFSETS({32'd0, 32'd0}), .READ_ROWS(1'b0), .WRITE_FULL({1'd0}), .WRITE_CONNECTIONS(0), .WRITE_OFFSETS({32'd0, 32'd0}), .WRITE_ROWS(1'b0), .READ_ONLY(1), .INIT_ENABLE(1), .INIT_WORDS({32'hae8aff, 32'h6734db, 32'h321470, 32'h0, 32'hd67aff, 32'h9b24d9, 32'h4f0e70, 32'h0, 32'hff7ace, 32'hcf2992, 32'h6b124b, 32'h0, 32'hff7091, 32'hd91e48, 32'h6b0d22, 32'h0, 32'hff9c5e, 32'hde580b, 32'h702a06, 32'h0, 32'hffb84d, 32'hcc7a00, 32'h6b4004, 32'h0, 32'hffd24d, 32'hc99400, 32'h6e5104, 32'h0, 32'h4cd9cc, 32'hb9488, 32'h74740, 32'h0, 32'h99e650, 32'h54a814, 32'h2d590a, 32'h0, 32'h5ce698, 32'hca651, 32'h84f28, 32'h0, 32'h7a97ff, 32'h2648db, 32'h152570, 32'h0, 32'h6eb8ff, 32'h1674db, 32'he3d73, 32'h0, 32'h45c8f5, 32'h88b8, 32'h4b66, 32'h0, 32'h455678, 32'h687a9e, 32'hcdd7e8, 32'h0, 32'h1e2c47, 32'h3d4f70, 32'hc5d0e3, 32'h0, 32'h9101e, 32'h141f36, 32'hb8c4d9, 32'h0, 32'ha3f2c9, 32'h28c778, 32'h93b22, 32'h0, 32'hb8ffe0, 32'h3be89e, 32'hc472e, 32'h0, 32'hccffdd, 32'h6bff9e, 32'h144d28, 32'h0, 32'hc7fff4, 32'h33ffd6, 32'ha4f38, 32'h0, 32'hc2ffb8, 32'h5ce04a, 32'h1a4d14, 32'h0, 32'hdcffa8, 32'h9ee838, 32'h2b4f0a, 32'h0, 32'hf5ffbd, 32'hd9ff4d, 32'h3b590a, 32'h0, 32'h9ef5e0, 32'h12bd95, 32'h64234, 32'h0, 32'he5ffb8, 32'ha8ff33, 32'h24570a, 32'h0, 32'hc2ffcc, 32'h2bff57, 32'h9521b, 32'h0, 32'h99f0c8, 32'h1cc27a, 32'h83d28, 32'h0, 32'hb8ffdb, 32'h26e68a, 32'h74a2b, 32'h0, 32'hb8ffec, 32'h19f0b8, 32'h64d3b, 32'h0, 32'h73bf94, 32'h3a8c5e, 32'h82112, 32'h0, 32'hc2f5d7, 32'h7ed9a4, 32'ha2614, 32'h0, 32'hf2fff7, 32'hd6ffe6, 32'h61c0e, 32'h0, 32'hf5b387, 32'hcc6d2e, 32'h4a2108, 32'h0, 32'hffc79e, 32'he8823a, 32'h542608, 32'h0, 32'hffc9b0, 32'hff7d45, 32'h5c220a, 32'h0, 32'hffb3a3, 32'hff4724, 32'h5c1508, 32'h0, 32'hffc299, 32'hff6b1a, 32'h5e2405, 32'h0, 32'hffe8a3, 32'hffc02e, 32'h613805, 32'h0, 32'hfffad1, 32'hffeb75, 32'h664a08, 32'h0, 32'hf7c97e, 32'hd48b2a, 32'h472907, 32'h0, 32'hfff7cc, 32'hffe066, 32'h614408, 32'h0, 32'hfff0b3, 32'hffcc40, 32'h593906, 32'h0, 32'hffc27a, 32'he67e17, 32'h4a2206, 32'h0, 32'hffd999, 32'hffa224, 32'h522b05, 32'h0, 32'hffe8a8, 32'hffb833, 32'h593005, 32'h0, 32'hbd8548, 32'h8c5a28, 32'h241506, 32'h0, 32'hf5cfa0, 32'hd9a05b, 32'h2e1a07, 32'h0, 32'hfff7e0, 32'hffe8b8, 32'h241405, 32'h0, 32'hd6c2ff, 32'h8c52ff, 32'h31186e, 32'h0, 32'hf0baff, 32'hd238ff, 32'h4d126e, 32'h0, 32'hffc4ea, 32'hff56c2, 32'h66164b, 32'h0, 32'hffb8c9, 32'hff335c, 32'h661024, 32'h0, 32'hffd0a8, 32'hff741a, 32'h6b2b08, 32'h0, 32'hffe6a8, 32'hffb01f, 32'h664106, 32'h0, 32'hfff8bd, 32'hffe03d, 32'h665408, 32'h0, 32'ha8fff5, 32'h15c4b2, 32'h94742, 32'h0, 32'he3ffb8, 32'h9cf536, 32'h2f5e10, 32'h0, 32'hb8ffd6, 32'h22e876, 32'hc4f2b, 32'h0, 32'hafc7ff, 32'h3a6bff, 32'h152b75, 32'h0, 32'hc4eaff, 32'h45b8ff, 32'h114273, 32'h0, 32'hbdfbff, 32'hdff5, 32'h4e66, 32'h0, 32'h8ba0c8, 32'h52658c, 32'h141e33, 32'h0, 32'hdce8ff, 32'h9bb0d4, 32'h1e2b44, 32'h0, 32'hffffff, 32'he8f0ff, 32'h10182b, 32'h0})) bank_7 (
    .clk(clk),
    .reset(1'b0),
    .en({bank_7_p0_en}),
    .we({1'd0}),
    .addr({direct_out_b1000001_c1_s24_use_e1_exclude_c1_s24[7:0]}),
    .read_index({8'd0}),
    .be({1'd1}),
    .wdata({bank_7_p0_wdata[31:0]}),
    .rdata({bank_7_p0_rdata})
);

// Producer-qualified local completion-value registers
reg [31:0] lreg_b1000001_c1_s26_26;
reg [25:0] lreg_b1000001_c1_s45_45;
reg [22:0] lreg_b1000001_c1_s51_51;
reg lreg_b1000001_c1_s53_53;
reg lreg_b1000001_c1_s54_54;
reg lreg_b1000001_c1_s56_56;
reg [26:0] lreg_b1000001_c1_s58_58;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint0_field1 = stream_pin_endpoint0_ingress1;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = blk1000001_r0_preparation;
assign stream_pin_endpoint1_enqueue = blk1000001_r0_c2_selected;
assign stream_pin_endpoint1_release = 2'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_reserved_next = stream_reserved_p1_next;
assign stream_pin_endpoint1_quota_next = blk1000001_r0_preparation_next;
assign stream_pin_endpoint1_field0 = direct_out_b1000001_c2_s5_use_e2_exclude_c2_s5;
assign blk1000001_r0_preparation = (blk1000001_r0_live & blk1000001_r0_pending_q);
assign blk1000001_r0_admit = (((blk1000001_r0_live & blk1000001_r0_pending_q) & stream_pin_endpoint1_available) & stream_capture_b1_c0_p0_admission_ready_r0);
assign blk1000001_r0_preparation_next = (blk1000001_r0_live_next & blk1000001_r0_pending_q);
assign direct_out_b1000001_c1_s0_use_e1_exclude_c1_s0 = (pipeline_b1_v4098_g0_read_e1_w32u >> 6);
assign direct_out_b1000001_c1_s1_use_e1_exclude_c1_s1 = (pipeline_b1_v4098_g0_read_e1_w32u >> 12);
assign direct_out_b1000001_c1_s3_use_e1_exclude_c1_s3 = (pipeline_b1_v4098_g0_read_e1_w32u >> 4);
assign direct_out_b1000001_c1_s8_use_e1_exclude_c1_s8 = (pipeline_b1_v4098_g0_read_e1_w32u >> 10);
wire [31:0] direct_out_b1000001_c1_s14_use_e1_exclude_c1_s14 = (direct_out_b1000001_c1_s5_use_e1_exclude_c1_s5 ? pipeline_b1_v4099_g0_read_e1_w32u : bank_3_p0_rdata);
assign direct_out_b1000001_c1_s15_use_e1_exclude_c1_s15 = (pipeline_b1_v4098_g0_read_e1_w6u & 6'd48);
wire [23:0] direct_out_b1000001_c1_s16_use_e1_exclude_c1_s16 = (pipeline_b1_v4098_g0_read_e1_w32u >> 8);
assign direct_out_b1000001_c1_s18_use_e1_exclude_c1_s18 = (direct_out_b1000001_c1_s17_use_e1_exclude_c1_s17 ? {{8{1'b0}}, direct_out_b1000001_c1_s16_use_e1_exclude_c1_s16} : pipeline_b1_v4098_g0_read_e1_w32u);
assign direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26 = (direct_out_b1000001_c1_s7_use_e1_exclude_c1_s7 ? direct_out_b1000001_c1_s14_use_e1_exclude_c1_s14 : bank_7_p0_rdata);
assign direct_out_b1000001_c1_s38_use_e1_exclude_c1_s38 = (pipeline_b1_v4098_g0_read_e1_w32u >> 18);
assign direct_out_b1000001_c1_s43_use_e1_exclude_c1_s43 = (pipeline_b1_v4098_g0_read_e1_w32u >> 20);
assign direct_out_b1000001_c1_s55_use_e1_exclude_c1_s55 = ({{10{1'b0}}, pipeline_b1_v4098_g0_read_e1_w22u} << 10);
assign direct_out_b1000001_c1_s57_use_e1_exclude_c1_s57 = ({{3{1'b0}}, pipeline_b1_v4098_g0_read_e1_w29u} << 3);
wire [25:0] direct_out_b1000001_c2_s0_use_e2_exclude_c2_s0 = (lreg_b1000001_c1_s53_53 ? lreg_b1000001_c1_s45_45 : {{3{1'b0}}, lreg_b1000001_c1_s51_51});
assign direct_out_b1000001_c2_s1_use_e2_exclude_c2_s1 = (lreg_b1000001_c1_s54_54 ? {{6{(($signed(direct_out_b1000001_c2_s0_use_e2_exclude_c2_s0) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b1000001_c2_s0_use_e2_exclude_c2_s0} : lreg_b1000001_c1_s26_26);
wire [24:0] direct_out_b1000001_c2_s4_use_e2_exclude_c2_s4 = ({{24{lreg_b1000001_c1_s56_56}}, lreg_b1000001_c1_s56_56} & direct_out_b1000001_c2_s3_use_e2_exclude_c2_s3);
assign direct_out_b1000001_c2_s5_use_e2_exclude_c2_s5 = ({{2{1'b0}}, direct_out_b1000001_c2_s4_use_e2_exclude_c2_s4} | lreg_b1000001_c1_s58_58);
assign stream_capture_b1_c0_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
always @(posedge clk) begin
    if (!rst_n) blk1000001_admission_first_q <= 1'd1;
    else blk1000001_admission_first_q <= (blk1000001_r0_admit ? 1'd0 : blk1000001_admission_first_q);
    if (!rst_n) blk1000001_token_first_s0 <= 1'd0;
    else blk1000001_token_first_s0 <= blk1000001_admission_first;
    if (!rst_n) blk1000001_token_first_s1 <= 1'd0;
    else blk1000001_token_first_s1 <= blk1000001_token_first_s0;
    if (!rst_n) blk1000001_token_first_s2 <= 1'd0;
    else blk1000001_token_first_s2 <= blk1000001_token_first_s1;
    if (!rst_n) blk1000001_token_last_token_s0 <= 1'd0;
    else blk1000001_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk1000001_token_last_token_s1 <= 1'd0;
    else blk1000001_token_last_token_s1 <= blk1000001_token_last_token_s0;
    if (!rst_n) blk1000001_token_last_token_s2 <= 1'd0;
    else blk1000001_token_last_token_s2 <= blk1000001_token_last_token_s1;
    if (!rst_n) blk1000001_r0_pending_q <= 1'd1;
    else blk1000001_r0_pending_q <= (1'd0 ? 1'd1 : blk1000001_r0_pending_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk1000001_r0_token_q <= 1'd0;
    else blk1000001_r0_token_q <= (blk1000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk1000001_valid_q <= 3'd0;
    else blk1000001_valid_q <= blk1000001_valid_next_use_e0;
    if (!rst_n) stream_capture_b1_c0_p0_full_r0 <= 1'd0;
    else stream_capture_b1_c0_p0_full_r0 <= ((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1000001_r0_admit));
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= ((blk1000001_r0_preparation_next & stream_pin_endpoint1_available_next) & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk1000001_r0_admit))));
    if (!rst_n) stream_reserved_p1 <= 2'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    pipeline_b1_v4098_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1000001_write_1_0_4098_data : pipeline_b1_v4098_g0_q);
    pipeline_b1_v4099_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk1000001_write_1_0_4099_data : pipeline_b1_v4099_g0_q);
end
// Asynchronous local-memory load data

// Local-memory commands (compiler-authored balanced port networks)
wire [0:0] memory_commands_blk1000001_c1_s13_bank3_en = (blk1000001_r0_live && blk1000001_commit[1]);
wire [0:0] memory_commands_blk1000001_c1_s25_bank7_en = (blk1000001_r0_live && blk1000001_commit[1]);
assign bank_3_p0_en = memory_commands_blk1000001_c1_s13_bank3_en;
assign bank_7_p0_en = memory_commands_blk1000001_c1_s25_bank7_en;

// Architectural write networks (one-hot per context row)

// Local completion-value write enables

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk1000001_r0_live) begin
        end
    end
end

always @(posedge clk) begin
    lreg_b1000001_c1_s26_26 <= direct_out_b1000001_c1_s26_use_e1_exclude_c1_s26;
    lreg_b1000001_c1_s45_45 <= direct_out_b1000001_c1_s45_use_e1_exclude_c1_s45;
    lreg_b1000001_c1_s51_51 <= direct_out_b1000001_c1_s51_use_e1_exclude_c1_s51;
    lreg_b1000001_c1_s53_53 <= direct_out_b1000001_c1_s53_use_e1_exclude_c1_s53;
    lreg_b1000001_c1_s54_54 <= direct_out_b1000001_c1_s54_use_e1_exclude_c1_s54;
    lreg_b1000001_c1_s56_56 <= direct_out_b1000001_c1_s56_use_e1_exclude_c1_s56;
    lreg_b1000001_c1_s58_58 <= direct_out_b1000001_c1_s58_use_e1_exclude_c1_s58;
end

endmodule

module sgames_video__siderix_operator_f0_d1000000006_service5_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [26:0] stream_pin_endpoint0_field0,
    input [26:0] stream_pin_endpoint0_ingress0,
    input stream_pin_endpoint1_available,
    input stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    input stream_pin_endpoint1_drained,
    input stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    output [1:0] stream_pin_endpoint1_reserved,
    output stream_pin_endpoint1_quota,
    output stream_pin_endpoint1_enqueue,
    output [1:0] stream_pin_endpoint1_release,
    output stream_pin_endpoint1_publication,
    output [31:0] stream_pin_endpoint1_field0
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_video_in;
    string siderix_stream_tmds_out;
    `endif
    // M14 kernel interface contract:
//   param `video_in` (in, stream [27b, 1 field(s), 4B storage], axis, data=27b) → stream `video_in`
//   param `tmds_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `tmds_out`
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk7000001_admission_first_q = 1'd1;
reg blk7000001_token_first_s0 = 1'd0;
reg blk7000001_token_first_s1 = 1'd0;
reg blk7000001_token_first_s2 = 1'd0;
reg blk7000001_token_first_s3 = 1'd0;
reg blk7000001_token_last_token_s0 = 1'd0;
reg blk7000001_token_last_token_s1 = 1'd0;
reg blk7000001_token_last_token_s2 = 1'd0;
reg blk7000001_token_last_token_s3 = 1'd0;
reg blk7000001_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk7000001_r0_token_q = 1'd0;
reg [3:0] blk7000001_valid_q = 4'd0;
reg stream_capture_b1_c0_p0_full_r0 = 1'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg [1:0] stream_reserved_p1 = 2'd0;
reg [7:0] pipeline_b1_v4096_g0_q = 8'd0;
reg [7:0] pipeline_b1_v4097_g0_q = 8'd0;
reg [7:0] pipeline_b1_v4098_g0_q = 8'd0;
reg [26:0] pipeline_b1_v4105_g0_q = 27'd0;
wire blk7000001_admission_first = blk7000001_admission_first_q;
wire blk7000001_r0_admit;
wire blk7000001_r0_preparation_next;
wire blk7000001_r0_live = blk7000001_r0_token_q;
wire blk7000001_r0_c2_active = (blk7000001_r0_live & (((blk7000001_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk7000001_r0_c3_active = (blk7000001_r0_live & (((blk7000001_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk7000001_r0_c2_selected = (blk7000001_r0_c2_active & blk7000001_r0_live);
wire blk7000001_r0_c3_selected = (blk7000001_r0_c3_active & blk7000001_r0_live);
wire [6:0] direct_out_b7000001_c1_s1_use_e1_exclude_c1_s1;
wire [6:0] direct_out_b7000001_c1_s3_use_e1_exclude_c1_s3;
wire [6:0] direct_out_b7000001_c1_s4_use_e1_exclude_c1_s4 = (direct_out_b7000001_c1_s3_use_e1_exclude_c1_s3 & 7'd85);
wire [18:0] direct_out_b7000001_c1_s5_use_e1_exclude_c1_s5;
wire [7:0] direct_out_b7000001_c1_s6_use_e1_exclude_c1_s6 = direct_out_b7000001_c1_s5_use_e1_exclude_c1_s5[7:0];
wire [6:0] direct_out_b7000001_c1_s7_use_e1_exclude_c1_s7 = (direct_out_b7000001_c1_s6_use_e1_exclude_c1_s6[6:0] & 7'd85);
wire [6:0] direct_out_b7000001_c1_s9_use_e1_exclude_c1_s9 = (direct_out_b7000001_c1_s6_use_e1_exclude_c1_s6 >> 1);
wire [6:0] direct_out_b7000001_c1_s10_use_e1_exclude_c1_s10 = (direct_out_b7000001_c1_s9_use_e1_exclude_c1_s9 & 7'd85);
wire [10:0] direct_out_b7000001_c1_s11_use_e1_exclude_c1_s11;
wire [7:0] direct_out_b7000001_c1_s12_use_e1_exclude_c1_s12 = direct_out_b7000001_c1_s11_use_e1_exclude_c1_s11[7:0];
wire [6:0] direct_out_b7000001_c1_s13_use_e1_exclude_c1_s13 = (direct_out_b7000001_c1_s12_use_e1_exclude_c1_s12[6:0] & 7'd85);
wire [6:0] direct_out_b7000001_c1_s15_use_e1_exclude_c1_s15 = (direct_out_b7000001_c1_s12_use_e1_exclude_c1_s12 >> 1);
wire [6:0] direct_out_b7000001_c1_s16_use_e1_exclude_c1_s16 = (direct_out_b7000001_c1_s15_use_e1_exclude_c1_s15 & 7'd85);
wire [7:0] direct_out_b7000001_c1_s17_use_e1_exclude_c1_s17 = ({{1{1'b0}}, direct_out_b7000001_c1_s4_use_e1_exclude_c1_s4} + {{1{1'b0}}, direct_out_b7000001_c1_s1_use_e1_exclude_c1_s1});
wire [7:0] direct_out_b7000001_c1_s18_use_e1_exclude_c1_s18 = ({{1{1'b0}}, direct_out_b7000001_c1_s10_use_e1_exclude_c1_s10} + {{1{1'b0}}, direct_out_b7000001_c1_s7_use_e1_exclude_c1_s7});
wire [7:0] direct_out_b7000001_c1_s19_use_e1_exclude_c1_s19 = ({{1{1'b0}}, direct_out_b7000001_c1_s16_use_e1_exclude_c1_s16} + {{1{1'b0}}, direct_out_b7000001_c1_s13_use_e1_exclude_c1_s13});
wire [5:0] direct_out_b7000001_c1_s20_use_e1_exclude_c1_s20 = (direct_out_b7000001_c1_s17_use_e1_exclude_c1_s17[5:0] & 6'd51);
wire [5:0] direct_out_b7000001_c1_s22_use_e1_exclude_c1_s22 = (direct_out_b7000001_c1_s17_use_e1_exclude_c1_s17 >> 2);
wire [5:0] direct_out_b7000001_c1_s23_use_e1_exclude_c1_s23 = (direct_out_b7000001_c1_s22_use_e1_exclude_c1_s22 & 6'd51);
wire [5:0] direct_out_b7000001_c1_s24_use_e1_exclude_c1_s24 = (direct_out_b7000001_c1_s18_use_e1_exclude_c1_s18[5:0] & 6'd51);
wire [5:0] direct_out_b7000001_c1_s26_use_e1_exclude_c1_s26 = (direct_out_b7000001_c1_s18_use_e1_exclude_c1_s18 >> 2);
wire [5:0] direct_out_b7000001_c1_s27_use_e1_exclude_c1_s27 = (direct_out_b7000001_c1_s26_use_e1_exclude_c1_s26 & 6'd51);
wire [5:0] direct_out_b7000001_c1_s28_use_e1_exclude_c1_s28 = (direct_out_b7000001_c1_s19_use_e1_exclude_c1_s19[5:0] & 6'd51);
wire [5:0] direct_out_b7000001_c1_s30_use_e1_exclude_c1_s30 = (direct_out_b7000001_c1_s19_use_e1_exclude_c1_s19 >> 2);
wire [5:0] direct_out_b7000001_c1_s31_use_e1_exclude_c1_s31 = (direct_out_b7000001_c1_s30_use_e1_exclude_c1_s30 & 6'd51);
wire [6:0] direct_out_b7000001_c1_s32_use_e1_exclude_c1_s32 = ({{1{1'b0}}, direct_out_b7000001_c1_s23_use_e1_exclude_c1_s23} + {{1{1'b0}}, direct_out_b7000001_c1_s20_use_e1_exclude_c1_s20});
wire [6:0] direct_out_b7000001_c1_s33_use_e1_exclude_c1_s33 = ({{1{1'b0}}, direct_out_b7000001_c1_s27_use_e1_exclude_c1_s27} + {{1{1'b0}}, direct_out_b7000001_c1_s24_use_e1_exclude_c1_s24});
wire [6:0] direct_out_b7000001_c1_s34_use_e1_exclude_c1_s34 = ({{1{1'b0}}, direct_out_b7000001_c1_s31_use_e1_exclude_c1_s31} + {{1{1'b0}}, direct_out_b7000001_c1_s28_use_e1_exclude_c1_s28});
wire [2:0] direct_out_b7000001_c1_s35_use_e1_exclude_c1_s35 = direct_out_b7000001_c1_s32_use_e1_exclude_c1_s32[2:0];
wire [2:0] direct_out_b7000001_c1_s37_use_e1_exclude_c1_s37 = (direct_out_b7000001_c1_s32_use_e1_exclude_c1_s32 >> 4);
wire [2:0] direct_out_b7000001_c1_s38_use_e1_exclude_c1_s38 = direct_out_b7000001_c1_s33_use_e1_exclude_c1_s33[2:0];
wire [2:0] direct_out_b7000001_c1_s40_use_e1_exclude_c1_s40 = (direct_out_b7000001_c1_s33_use_e1_exclude_c1_s33 >> 4);
wire [2:0] direct_out_b7000001_c1_s41_use_e1_exclude_c1_s41 = direct_out_b7000001_c1_s34_use_e1_exclude_c1_s34[2:0];
wire [2:0] direct_out_b7000001_c1_s43_use_e1_exclude_c1_s43 = (direct_out_b7000001_c1_s34_use_e1_exclude_c1_s34 >> 4);
wire [3:0] direct_out_b7000001_c1_s44_use_e1_exclude_c1_s44 = ({{1{1'b0}}, direct_out_b7000001_c1_s35_use_e1_exclude_c1_s35} + {{1{1'b0}}, direct_out_b7000001_c1_s37_use_e1_exclude_c1_s37});
wire [3:0] direct_out_b7000001_c1_s45_use_e1_exclude_c1_s45 = ({{1{1'b0}}, direct_out_b7000001_c1_s38_use_e1_exclude_c1_s38} + {{1{1'b0}}, direct_out_b7000001_c1_s40_use_e1_exclude_c1_s40});
wire [3:0] direct_out_b7000001_c1_s46_use_e1_exclude_c1_s46 = ({{1{1'b0}}, direct_out_b7000001_c1_s41_use_e1_exclude_c1_s41} + {{1{1'b0}}, direct_out_b7000001_c1_s43_use_e1_exclude_c1_s43});
wire direct_out_b7000001_c1_s49_use_e1_exclude_c1_s49 = direct_out_b7000001_c1_s5_use_e1_exclude_c1_s5[0];
wire direct_out_b7000001_c1_s51_use_e1_exclude_c1_s51 = direct_out_b7000001_c1_s11_use_e1_exclude_c1_s11[0];
wire direct_out_b7000001_c1_s53_use_e1_exclude_c1_s53 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c1_s44_use_e1_exclude_c1_s44}) == $unsigned(32'd4));
wire direct_out_b7000001_c1_s54_use_e1_exclude_c1_s54;
wire direct_out_b7000001_c1_s55_use_e1_exclude_c1_s55 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c1_s45_use_e1_exclude_c1_s45}) == $unsigned(32'd4));
wire direct_out_b7000001_c1_s56_use_e1_exclude_c1_s56 = (!direct_out_b7000001_c1_s49_use_e1_exclude_c1_s49);
wire direct_out_b7000001_c1_s57_use_e1_exclude_c1_s57 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c1_s46_use_e1_exclude_c1_s46}) == $unsigned(32'd4));
wire direct_out_b7000001_c1_s58_use_e1_exclude_c1_s58 = (!direct_out_b7000001_c1_s51_use_e1_exclude_c1_s51);
wire direct_out_b7000001_c1_s59_use_e1_exclude_c1_s59 = (direct_out_b7000001_c1_s53_use_e1_exclude_c1_s53 & direct_out_b7000001_c1_s54_use_e1_exclude_c1_s54);
wire direct_out_b7000001_c1_s60_use_e1_exclude_c1_s60 = (direct_out_b7000001_c1_s55_use_e1_exclude_c1_s55 & direct_out_b7000001_c1_s56_use_e1_exclude_c1_s56);
wire direct_out_b7000001_c1_s61_use_e1_exclude_c1_s61 = (direct_out_b7000001_c1_s57_use_e1_exclude_c1_s57 & direct_out_b7000001_c1_s58_use_e1_exclude_c1_s58);
wire direct_out_b7000001_c1_s62_use_e1_exclude_c1_s62 = ($unsigned(32'd4) < $unsigned({{28{1'b0}}, direct_out_b7000001_c1_s44_use_e1_exclude_c1_s44}));
wire direct_out_b7000001_c1_s63_use_e1_exclude_c1_s63 = ($unsigned(32'd4) < $unsigned({{28{1'b0}}, direct_out_b7000001_c1_s45_use_e1_exclude_c1_s45}));
wire direct_out_b7000001_c1_s64_use_e1_exclude_c1_s64 = ($unsigned(32'd4) < $unsigned({{28{1'b0}}, direct_out_b7000001_c1_s46_use_e1_exclude_c1_s46}));
wire [7:0] direct_out_b7000001_c1_s66_use_e1_exclude_c1_s66 = ({{1{(($signed(direct_out_b7000001_c1_s6_use_e1_exclude_c1_s6[6:0]) < 7'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s6_use_e1_exclude_c1_s6[6:0]} << 1);
wire [7:0] direct_out_b7000001_c1_s67_use_e1_exclude_c1_s67 = ({{1{(($signed(direct_out_b7000001_c1_s12_use_e1_exclude_c1_s12[6:0]) < 7'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s12_use_e1_exclude_c1_s12[6:0]} << 1);
wire direct_out_b7000001_c1_s68_use_e1_exclude_c1_s68 = (direct_out_b7000001_c1_s62_use_e1_exclude_c1_s62 | direct_out_b7000001_c1_s59_use_e1_exclude_c1_s59);
wire [7:0] direct_out_b7000001_c1_s69_use_e1_exclude_c1_s69;
wire direct_out_b7000001_c1_s70_use_e1_exclude_c1_s70 = (direct_out_b7000001_c1_s63_use_e1_exclude_c1_s63 | direct_out_b7000001_c1_s60_use_e1_exclude_c1_s60);
wire [7:0] direct_out_b7000001_c1_s71_use_e1_exclude_c1_s71 = (direct_out_b7000001_c1_s66_use_e1_exclude_c1_s66 ^ direct_out_b7000001_c1_s6_use_e1_exclude_c1_s6);
wire direct_out_b7000001_c1_s72_use_e1_exclude_c1_s72 = (direct_out_b7000001_c1_s64_use_e1_exclude_c1_s64 | direct_out_b7000001_c1_s61_use_e1_exclude_c1_s61);
wire [7:0] direct_out_b7000001_c1_s73_use_e1_exclude_c1_s73 = (direct_out_b7000001_c1_s67_use_e1_exclude_c1_s67 ^ direct_out_b7000001_c1_s12_use_e1_exclude_c1_s12);
wire [7:0] direct_out_b7000001_c1_s74_use_e1_exclude_c1_s74 = ({{2{(($signed(direct_out_b7000001_c1_s69_use_e1_exclude_c1_s69[5:0]) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s69_use_e1_exclude_c1_s69[5:0]} << 2);
wire [7:0] direct_out_b7000001_c1_s75_use_e1_exclude_c1_s75 = ({{2{(($signed(direct_out_b7000001_c1_s71_use_e1_exclude_c1_s71[5:0]) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s71_use_e1_exclude_c1_s71[5:0]} << 2);
wire [7:0] direct_out_b7000001_c1_s76_use_e1_exclude_c1_s76 = ({{2{(($signed(direct_out_b7000001_c1_s73_use_e1_exclude_c1_s73[5:0]) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s73_use_e1_exclude_c1_s73[5:0]} << 2);
wire [7:0] direct_out_b7000001_c1_s77_use_e1_exclude_c1_s77 = (direct_out_b7000001_c1_s74_use_e1_exclude_c1_s74 ^ direct_out_b7000001_c1_s69_use_e1_exclude_c1_s69);
wire [7:0] direct_out_b7000001_c1_s78_use_e1_exclude_c1_s78 = (direct_out_b7000001_c1_s75_use_e1_exclude_c1_s75 ^ direct_out_b7000001_c1_s71_use_e1_exclude_c1_s71);
wire [7:0] direct_out_b7000001_c1_s79_use_e1_exclude_c1_s79 = (direct_out_b7000001_c1_s76_use_e1_exclude_c1_s76 ^ direct_out_b7000001_c1_s73_use_e1_exclude_c1_s73);
wire [7:0] direct_out_b7000001_c1_s80_use_e1_exclude_c1_s80 = ({{4{(($signed(direct_out_b7000001_c1_s77_use_e1_exclude_c1_s77[3:0]) < 4'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s77_use_e1_exclude_c1_s77[3:0]} << 4);
wire [7:0] direct_out_b7000001_c1_s81_use_e1_exclude_c1_s81 = ({{4{(($signed(direct_out_b7000001_c1_s78_use_e1_exclude_c1_s78[3:0]) < 4'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s78_use_e1_exclude_c1_s78[3:0]} << 4);
wire [7:0] direct_out_b7000001_c1_s82_use_e1_exclude_c1_s82 = ({{4{(($signed(direct_out_b7000001_c1_s79_use_e1_exclude_c1_s79[3:0]) < 4'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s79_use_e1_exclude_c1_s79[3:0]} << 4);
wire [7:0] direct_out_b7000001_c1_s83_use_e1_exclude_c1_s83 = (direct_out_b7000001_c1_s80_use_e1_exclude_c1_s80 ^ direct_out_b7000001_c1_s77_use_e1_exclude_c1_s77);
wire [7:0] direct_out_b7000001_c1_s84_use_e1_exclude_c1_s84 = (direct_out_b7000001_c1_s81_use_e1_exclude_c1_s81 ^ direct_out_b7000001_c1_s78_use_e1_exclude_c1_s78);
wire [7:0] direct_out_b7000001_c1_s85_use_e1_exclude_c1_s85 = (direct_out_b7000001_c1_s82_use_e1_exclude_c1_s82 ^ direct_out_b7000001_c1_s79_use_e1_exclude_c1_s79);
wire [7:0] direct_out_b7000001_c1_s86_use_e1_exclude_c1_s86 = (direct_out_b7000001_c1_s68_use_e1_exclude_c1_s68 ? 8'd170 : 8'd0);
wire [7:0] direct_out_b7000001_c1_s87_use_e1_exclude_c1_s87 = (direct_out_b7000001_c1_s70_use_e1_exclude_c1_s70 ? 8'd170 : 8'd0);
wire [7:0] direct_out_b7000001_c1_s88_use_e1_exclude_c1_s88 = (direct_out_b7000001_c1_s72_use_e1_exclude_c1_s72 ? 8'd170 : 8'd0);
wire [7:0] direct_out_b7000001_c1_s89_use_e1_exclude_c1_s89 = (direct_out_b7000001_c1_s86_use_e1_exclude_c1_s86 ^ direct_out_b7000001_c1_s83_use_e1_exclude_c1_s83);
wire [7:0] direct_out_b7000001_c1_s90_use_e1_exclude_c1_s90 = (direct_out_b7000001_c1_s87_use_e1_exclude_c1_s87 ^ direct_out_b7000001_c1_s84_use_e1_exclude_c1_s84);
wire [7:0] direct_out_b7000001_c1_s91_use_e1_exclude_c1_s91 = (direct_out_b7000001_c1_s88_use_e1_exclude_c1_s88 ^ direct_out_b7000001_c1_s85_use_e1_exclude_c1_s85);
wire [6:0] direct_out_b7000001_c1_s92_use_e1_exclude_c1_s92 = (direct_out_b7000001_c1_s83_use_e1_exclude_c1_s83[6:0] & 7'd85);
wire [6:0] direct_out_b7000001_c1_s94_use_e1_exclude_c1_s94 = (direct_out_b7000001_c1_s89_use_e1_exclude_c1_s89 >> 1);
wire [6:0] direct_out_b7000001_c1_s95_use_e1_exclude_c1_s95 = (direct_out_b7000001_c1_s94_use_e1_exclude_c1_s94 & 7'd85);
wire [6:0] direct_out_b7000001_c1_s96_use_e1_exclude_c1_s96 = (direct_out_b7000001_c1_s84_use_e1_exclude_c1_s84[6:0] & 7'd85);
wire [6:0] direct_out_b7000001_c1_s98_use_e1_exclude_c1_s98 = (direct_out_b7000001_c1_s90_use_e1_exclude_c1_s90 >> 1);
wire [6:0] direct_out_b7000001_c1_s99_use_e1_exclude_c1_s99 = (direct_out_b7000001_c1_s98_use_e1_exclude_c1_s98 & 7'd85);
wire [6:0] direct_out_b7000001_c1_s100_use_e1_exclude_c1_s100 = (direct_out_b7000001_c1_s85_use_e1_exclude_c1_s85[6:0] & 7'd85);
wire [6:0] direct_out_b7000001_c1_s102_use_e1_exclude_c1_s102 = (direct_out_b7000001_c1_s91_use_e1_exclude_c1_s91 >> 1);
wire [6:0] direct_out_b7000001_c1_s103_use_e1_exclude_c1_s103 = (direct_out_b7000001_c1_s102_use_e1_exclude_c1_s102 & 7'd85);
wire [7:0] direct_out_b7000001_c1_s104_use_e1_exclude_c1_s104 = ({{1{1'b0}}, direct_out_b7000001_c1_s95_use_e1_exclude_c1_s95} + {{1{1'b0}}, direct_out_b7000001_c1_s92_use_e1_exclude_c1_s92});
wire [7:0] direct_out_b7000001_c1_s105_use_e1_exclude_c1_s105 = ({{1{1'b0}}, direct_out_b7000001_c1_s99_use_e1_exclude_c1_s99} + {{1{1'b0}}, direct_out_b7000001_c1_s96_use_e1_exclude_c1_s96});
wire [7:0] direct_out_b7000001_c1_s106_use_e1_exclude_c1_s106 = ({{1{1'b0}}, direct_out_b7000001_c1_s103_use_e1_exclude_c1_s103} + {{1{1'b0}}, direct_out_b7000001_c1_s100_use_e1_exclude_c1_s100});
wire [5:0] direct_out_b7000001_c1_s107_use_e1_exclude_c1_s107 = (direct_out_b7000001_c1_s104_use_e1_exclude_c1_s104[5:0] & 6'd51);
wire [5:0] direct_out_b7000001_c1_s109_use_e1_exclude_c1_s109 = (direct_out_b7000001_c1_s104_use_e1_exclude_c1_s104 >> 2);
wire [5:0] direct_out_b7000001_c1_s110_use_e1_exclude_c1_s110 = (direct_out_b7000001_c1_s109_use_e1_exclude_c1_s109 & 6'd51);
wire [5:0] direct_out_b7000001_c1_s111_use_e1_exclude_c1_s111 = (direct_out_b7000001_c1_s105_use_e1_exclude_c1_s105[5:0] & 6'd51);
wire [5:0] direct_out_b7000001_c1_s113_use_e1_exclude_c1_s113 = (direct_out_b7000001_c1_s105_use_e1_exclude_c1_s105 >> 2);
wire [5:0] direct_out_b7000001_c1_s114_use_e1_exclude_c1_s114 = (direct_out_b7000001_c1_s113_use_e1_exclude_c1_s113 & 6'd51);
wire [5:0] direct_out_b7000001_c1_s115_use_e1_exclude_c1_s115 = (direct_out_b7000001_c1_s106_use_e1_exclude_c1_s106[5:0] & 6'd51);
wire [5:0] direct_out_b7000001_c1_s117_use_e1_exclude_c1_s117 = (direct_out_b7000001_c1_s106_use_e1_exclude_c1_s106 >> 2);
wire [5:0] direct_out_b7000001_c1_s118_use_e1_exclude_c1_s118 = (direct_out_b7000001_c1_s117_use_e1_exclude_c1_s117 & 6'd51);
wire [6:0] direct_out_b7000001_c1_s119_use_e1_exclude_c1_s119 = ({{1{1'b0}}, direct_out_b7000001_c1_s110_use_e1_exclude_c1_s110} + {{1{1'b0}}, direct_out_b7000001_c1_s107_use_e1_exclude_c1_s107});
wire [2:0] direct_out_b7000001_c1_s120_use_e1_exclude_c1_s120 = direct_out_b7000001_c1_s119_use_e1_exclude_c1_s119[2:0];
wire [2:0] direct_out_b7000001_c1_s122_use_e1_exclude_c1_s122 = (direct_out_b7000001_c1_s119_use_e1_exclude_c1_s119 >> 4);
wire [6:0] direct_out_b7000001_c1_s123_use_e1_exclude_c1_s123 = ({{1{1'b0}}, direct_out_b7000001_c1_s114_use_e1_exclude_c1_s114} + {{1{1'b0}}, direct_out_b7000001_c1_s111_use_e1_exclude_c1_s111});
wire [2:0] direct_out_b7000001_c1_s124_use_e1_exclude_c1_s124 = direct_out_b7000001_c1_s123_use_e1_exclude_c1_s123[2:0];
wire [2:0] direct_out_b7000001_c1_s126_use_e1_exclude_c1_s126 = (direct_out_b7000001_c1_s123_use_e1_exclude_c1_s123 >> 4);
wire [6:0] direct_out_b7000001_c1_s127_use_e1_exclude_c1_s127 = ({{1{1'b0}}, direct_out_b7000001_c1_s118_use_e1_exclude_c1_s118} + {{1{1'b0}}, direct_out_b7000001_c1_s115_use_e1_exclude_c1_s115});
wire [2:0] direct_out_b7000001_c1_s128_use_e1_exclude_c1_s128 = direct_out_b7000001_c1_s127_use_e1_exclude_c1_s127[2:0];
wire [2:0] direct_out_b7000001_c1_s130_use_e1_exclude_c1_s130 = (direct_out_b7000001_c1_s127_use_e1_exclude_c1_s127 >> 4);
wire [3:0] direct_out_b7000001_c1_s131_use_e1_exclude_c1_s131 = ({{1{1'b0}}, direct_out_b7000001_c1_s120_use_e1_exclude_c1_s120} + {{1{1'b0}}, direct_out_b7000001_c1_s122_use_e1_exclude_c1_s122});
wire [3:0] direct_out_b7000001_c1_s132_use_e1_exclude_c1_s132 = ({{1{1'b0}}, direct_out_b7000001_c1_s124_use_e1_exclude_c1_s124} + {{1{1'b0}}, direct_out_b7000001_c1_s126_use_e1_exclude_c1_s126});
wire [3:0] direct_out_b7000001_c1_s133_use_e1_exclude_c1_s133 = ({{1{1'b0}}, direct_out_b7000001_c1_s128_use_e1_exclude_c1_s128} + {{1{1'b0}}, direct_out_b7000001_c1_s130_use_e1_exclude_c1_s130});
wire [26:0] direct_out_b7000001_c1_s134_use_e1_exclude_c1_s134;
wire [27:0] direct_out_b7000001_c1_s135_use_e1_exclude_c1_s135;
wire [7:0] direct_out_b7000001_c1_s136_use_e1_exclude_c1_s136 = (direct_out_b7000001_c1_s89_use_e1_exclude_c1_s89 ^ 8'd255);
wire [7:0] direct_out_b7000001_c1_s137_use_e1_exclude_c1_s137 = (direct_out_b7000001_c1_s90_use_e1_exclude_c1_s90 ^ 8'd255);
wire [7:0] direct_out_b7000001_c1_s138_use_e1_exclude_c1_s138 = (direct_out_b7000001_c1_s91_use_e1_exclude_c1_s91 ^ 8'd255);
wire direct_out_b7000001_c1_s139_use_e1_exclude_c1_s139 = (!(|{{5{(($signed(direct_out_b7000001_c1_s134_use_e1_exclude_c1_s134) < 27'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s134_use_e1_exclude_c1_s134}));
wire [25:0] direct_out_b7000001_c1_s140_use_e1_exclude_c1_s140;
wire direct_out_b7000001_c1_s141_use_e1_exclude_c1_s141 = (!(|{{4{(($signed(direct_out_b7000001_c1_s135_use_e1_exclude_c1_s135) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s135_use_e1_exclude_c1_s135}));
wire [7:0] direct_out_b7000001_c1_s142_use_e1_exclude_c1_s142 = (direct_out_b7000001_c1_s68_use_e1_exclude_c1_s68 ? direct_out_b7000001_c1_s136_use_e1_exclude_c1_s136 : direct_out_b7000001_c1_s83_use_e1_exclude_c1_s83);
wire [7:0] direct_out_b7000001_c1_s143_use_e1_exclude_c1_s143 = (direct_out_b7000001_c1_s70_use_e1_exclude_c1_s70 ? direct_out_b7000001_c1_s137_use_e1_exclude_c1_s137 : direct_out_b7000001_c1_s84_use_e1_exclude_c1_s84);
wire [7:0] direct_out_b7000001_c1_s144_use_e1_exclude_c1_s144 = (direct_out_b7000001_c1_s72_use_e1_exclude_c1_s72 ? direct_out_b7000001_c1_s138_use_e1_exclude_c1_s138 : direct_out_b7000001_c1_s85_use_e1_exclude_c1_s85);
wire direct_out_b7000001_c1_s145_use_e1_exclude_c1_s145 = (!(|{{6{(($signed(direct_out_b7000001_c1_s140_use_e1_exclude_c1_s140) < 26'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c1_s140_use_e1_exclude_c1_s140}));
wire [31:0] direct_out_b7000001_c2_s0_use_e2_exclude_c2_s0;
wire [7:0] direct_out_b7000001_c2_s1_use_e2_exclude_c2_s1 = $unsigned($signed(direct_out_b7000001_c2_s0_use_e2_exclude_c2_s0) >>> 24);
wire [31:0] direct_out_b7000001_c2_s2_use_e2_exclude_c2_s2;
wire [7:0] direct_out_b7000001_c2_s3_use_e2_exclude_c2_s3 = $unsigned($signed(direct_out_b7000001_c2_s2_use_e2_exclude_c2_s2) >>> 24);
wire [31:0] direct_out_b7000001_c2_s4_use_e2_exclude_c2_s4;
wire [7:0] direct_out_b7000001_c2_s5_use_e2_exclude_c2_s5 = $unsigned($signed(direct_out_b7000001_c2_s4_use_e2_exclude_c2_s4) >>> 24);
wire direct_out_b7000001_c2_s6_use_e2_exclude_c2_s6 = ($signed(32'd0) < $signed({{24{(($signed(direct_out_b7000001_c2_s1_use_e2_exclude_c2_s1) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s1_use_e2_exclude_c2_s1}));
wire direct_out_b7000001_c2_s7_use_e2_exclude_c2_s7 = ($signed({{24{(($signed(direct_out_b7000001_c2_s1_use_e2_exclude_c2_s1) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s1_use_e2_exclude_c2_s1}) < $signed(32'd0));
wire direct_out_b7000001_c2_s8_use_e2_exclude_c2_s8 = ($signed(32'd0) < $signed({{24{(($signed(direct_out_b7000001_c2_s3_use_e2_exclude_c2_s3) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s3_use_e2_exclude_c2_s3}));
wire direct_out_b7000001_c2_s9_use_e2_exclude_c2_s9 = ($signed({{24{(($signed(direct_out_b7000001_c2_s3_use_e2_exclude_c2_s3) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s3_use_e2_exclude_c2_s3}) < $signed(32'd0));
wire direct_out_b7000001_c2_s10_use_e2_exclude_c2_s10 = ($signed(32'd0) < $signed({{24{(($signed(direct_out_b7000001_c2_s5_use_e2_exclude_c2_s5) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s5_use_e2_exclude_c2_s5}));
wire direct_out_b7000001_c2_s11_use_e2_exclude_c2_s11 = ($signed({{24{(($signed(direct_out_b7000001_c2_s5_use_e2_exclude_c2_s5) < 8'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s5_use_e2_exclude_c2_s5}) < $signed(32'd0));
wire direct_out_b7000001_c2_s18_use_e2_exclude_c2_s18;
wire direct_out_b7000001_c2_s19_use_e2_exclude_c2_s19;
wire direct_out_b7000001_c2_s20_use_e2_exclude_c2_s20;
wire [3:0] direct_out_b7000001_c2_s21_use_e2_exclude_c2_s21;
wire [3:0] direct_out_b7000001_c2_s22_use_e2_exclude_c2_s22;
wire [3:0] direct_out_b7000001_c2_s23_use_e2_exclude_c2_s23;
wire [4:0] direct_out_b7000001_c2_s24_use_e2_exclude_c2_s24;
wire [4:0] direct_out_b7000001_c2_s25_use_e2_exclude_c2_s25;
wire [4:0] direct_out_b7000001_c2_s26_use_e2_exclude_c2_s26;
wire direct_out_b7000001_c2_s27_use_e2_exclude_c2_s27 = ($unsigned(32'd4) < $unsigned({{28{1'b0}}, direct_out_b7000001_c2_s21_use_e2_exclude_c2_s21}));
wire direct_out_b7000001_c2_s28_use_e2_exclude_c2_s28 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c2_s21_use_e2_exclude_c2_s21}) < $unsigned(32'd4));
wire direct_out_b7000001_c2_s29_use_e2_exclude_c2_s29 = ($unsigned(32'd4) < $unsigned({{28{1'b0}}, direct_out_b7000001_c2_s22_use_e2_exclude_c2_s22}));
wire direct_out_b7000001_c2_s30_use_e2_exclude_c2_s30 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c2_s22_use_e2_exclude_c2_s22}) < $unsigned(32'd4));
wire direct_out_b7000001_c2_s31_use_e2_exclude_c2_s31 = ($unsigned(32'd4) < $unsigned({{28{1'b0}}, direct_out_b7000001_c2_s23_use_e2_exclude_c2_s23}));
wire direct_out_b7000001_c2_s32_use_e2_exclude_c2_s32 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c2_s23_use_e2_exclude_c2_s23}) < $unsigned(32'd4));
wire [1:0] direct_out_b7000001_c2_s33_use_e2_exclude_c2_s33;
wire [1:0] direct_out_b7000001_c2_s34_use_e2_exclude_c2_s34;
wire [1:0] direct_out_b7000001_c2_s35_use_e2_exclude_c2_s35;
wire [5:0] direct_out_b7000001_c2_s36_use_e2_exclude_c2_s36 = ({{1{1'b0}}, direct_out_b7000001_c2_s24_use_e2_exclude_c2_s24} + 6'd56);
wire [5:0] direct_out_b7000001_c2_s37_use_e2_exclude_c2_s37 = ({{1{1'b0}}, direct_out_b7000001_c2_s25_use_e2_exclude_c2_s25} + 6'd56);
wire [5:0] direct_out_b7000001_c2_s38_use_e2_exclude_c2_s38 = ({{1{1'b0}}, direct_out_b7000001_c2_s26_use_e2_exclude_c2_s26} + 6'd56);
wire direct_out_b7000001_c2_s39_use_e2_exclude_c2_s39 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c2_s21_use_e2_exclude_c2_s21}) == $unsigned(32'd4));
wire direct_out_b7000001_c2_s40_use_e2_exclude_c2_s40 = (direct_out_b7000001_c2_s6_use_e2_exclude_c2_s6 & direct_out_b7000001_c2_s27_use_e2_exclude_c2_s27);
wire direct_out_b7000001_c2_s41_use_e2_exclude_c2_s41 = (direct_out_b7000001_c2_s7_use_e2_exclude_c2_s7 & direct_out_b7000001_c2_s28_use_e2_exclude_c2_s28);
wire direct_out_b7000001_c2_s42_use_e2_exclude_c2_s42 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c2_s22_use_e2_exclude_c2_s22}) == $unsigned(32'd4));
wire direct_out_b7000001_c2_s43_use_e2_exclude_c2_s43 = (direct_out_b7000001_c2_s8_use_e2_exclude_c2_s8 & direct_out_b7000001_c2_s29_use_e2_exclude_c2_s29);
wire direct_out_b7000001_c2_s44_use_e2_exclude_c2_s44 = (direct_out_b7000001_c2_s9_use_e2_exclude_c2_s9 & direct_out_b7000001_c2_s30_use_e2_exclude_c2_s30);
wire direct_out_b7000001_c2_s45_use_e2_exclude_c2_s45 = ($unsigned({{28{1'b0}}, direct_out_b7000001_c2_s23_use_e2_exclude_c2_s23}) == $unsigned(32'd4));
wire direct_out_b7000001_c2_s46_use_e2_exclude_c2_s46 = (direct_out_b7000001_c2_s10_use_e2_exclude_c2_s10 & direct_out_b7000001_c2_s31_use_e2_exclude_c2_s31);
wire direct_out_b7000001_c2_s47_use_e2_exclude_c2_s47 = (direct_out_b7000001_c2_s11_use_e2_exclude_c2_s11 & direct_out_b7000001_c2_s32_use_e2_exclude_c2_s32);
wire [7:0] direct_out_b7000001_c2_s48_use_e2_exclude_c2_s48;
wire [5:0] direct_out_b7000001_c2_s49_use_e2_exclude_c2_s49 = ({{4{(($signed(direct_out_b7000001_c2_s33_use_e2_exclude_c2_s33) < 2'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s33_use_e2_exclude_c2_s33} + direct_out_b7000001_c2_s36_use_e2_exclude_c2_s36);
wire [7:0] direct_out_b7000001_c2_s50_use_e2_exclude_c2_s50;
wire [5:0] direct_out_b7000001_c2_s51_use_e2_exclude_c2_s51 = ({{4{(($signed(direct_out_b7000001_c2_s34_use_e2_exclude_c2_s34) < 2'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s34_use_e2_exclude_c2_s34} + direct_out_b7000001_c2_s37_use_e2_exclude_c2_s37);
wire [7:0] direct_out_b7000001_c2_s52_use_e2_exclude_c2_s52;
wire [5:0] direct_out_b7000001_c2_s53_use_e2_exclude_c2_s53 = ({{4{(($signed(direct_out_b7000001_c2_s35_use_e2_exclude_c2_s35) < 2'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s35_use_e2_exclude_c2_s35} + direct_out_b7000001_c2_s38_use_e2_exclude_c2_s38);
wire [4:0] direct_out_b7000001_c2_s54_use_e2_exclude_c2_s54 = (5'd8 - direct_out_b7000001_c2_s24_use_e2_exclude_c2_s24);
wire [4:0] direct_out_b7000001_c2_s55_use_e2_exclude_c2_s55 = (5'd8 - direct_out_b7000001_c2_s25_use_e2_exclude_c2_s25);
wire [4:0] direct_out_b7000001_c2_s56_use_e2_exclude_c2_s56 = (5'd8 - direct_out_b7000001_c2_s26_use_e2_exclude_c2_s26);
wire [7:0] direct_out_b7000001_c2_s57_use_e2_exclude_c2_s57 = ({{3{(($signed(direct_out_b7000001_c2_s54_use_e2_exclude_c2_s54) < 5'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s54_use_e2_exclude_c2_s54} + direct_out_b7000001_c2_s48_use_e2_exclude_c2_s48);
wire [7:0] direct_out_b7000001_c2_s58_use_e2_exclude_c2_s58;
wire [7:0] direct_out_b7000001_c2_s59_use_e2_exclude_c2_s59 = ({{3{(($signed(direct_out_b7000001_c2_s55_use_e2_exclude_c2_s55) < 5'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s55_use_e2_exclude_c2_s55} + direct_out_b7000001_c2_s50_use_e2_exclude_c2_s50);
wire [7:0] direct_out_b7000001_c2_s60_use_e2_exclude_c2_s60;
wire [7:0] direct_out_b7000001_c2_s61_use_e2_exclude_c2_s61 = ({{3{(($signed(direct_out_b7000001_c2_s56_use_e2_exclude_c2_s56) < 5'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s56_use_e2_exclude_c2_s56} + direct_out_b7000001_c2_s52_use_e2_exclude_c2_s52);
wire [7:0] direct_out_b7000001_c2_s62_use_e2_exclude_c2_s62;
wire direct_out_b7000001_c2_s63_use_e2_exclude_c2_s63 = (direct_out_b7000001_c2_s18_use_e2_exclude_c2_s18 | direct_out_b7000001_c2_s39_use_e2_exclude_c2_s39);
wire direct_out_b7000001_c2_s64_use_e2_exclude_c2_s64 = (direct_out_b7000001_c2_s40_use_e2_exclude_c2_s40 | direct_out_b7000001_c2_s41_use_e2_exclude_c2_s41);
wire direct_out_b7000001_c2_s65_use_e2_exclude_c2_s65 = (direct_out_b7000001_c2_s19_use_e2_exclude_c2_s19 | direct_out_b7000001_c2_s42_use_e2_exclude_c2_s42);
wire direct_out_b7000001_c2_s66_use_e2_exclude_c2_s66 = (direct_out_b7000001_c2_s43_use_e2_exclude_c2_s43 | direct_out_b7000001_c2_s44_use_e2_exclude_c2_s44);
wire direct_out_b7000001_c2_s67_use_e2_exclude_c2_s67 = (direct_out_b7000001_c2_s20_use_e2_exclude_c2_s20 | direct_out_b7000001_c2_s45_use_e2_exclude_c2_s45);
wire direct_out_b7000001_c2_s68_use_e2_exclude_c2_s68 = (direct_out_b7000001_c2_s46_use_e2_exclude_c2_s46 | direct_out_b7000001_c2_s47_use_e2_exclude_c2_s47);
wire [31:0] direct_out_b7000001_c2_s70_use_e2_exclude_c2_s70 = ({{31{1'b0}}, direct_out_b7000001_c2_s64_use_e2_exclude_c2_s64} << 31);
wire direct_out_b7000001_c2_s71_use_e2_exclude_c2_s71 = $unsigned($signed(direct_out_b7000001_c2_s70_use_e2_exclude_c2_s70) >>> 31);
wire [31:0] direct_out_b7000001_c2_s73_use_e2_exclude_c2_s73 = ({{31{1'b0}}, direct_out_b7000001_c2_s66_use_e2_exclude_c2_s66} << 31);
wire direct_out_b7000001_c2_s74_use_e2_exclude_c2_s74 = $unsigned($signed(direct_out_b7000001_c2_s73_use_e2_exclude_c2_s73) >>> 31);
wire [31:0] direct_out_b7000001_c2_s76_use_e2_exclude_c2_s76 = ({{31{1'b0}}, direct_out_b7000001_c2_s68_use_e2_exclude_c2_s68} << 31);
wire direct_out_b7000001_c2_s77_use_e2_exclude_c2_s77 = $unsigned($signed(direct_out_b7000001_c2_s76_use_e2_exclude_c2_s76) >>> 31);
wire [7:0] direct_out_b7000001_c2_s78_use_e2_exclude_c2_s78;
wire [7:0] direct_out_b7000001_c2_s80_use_e2_exclude_c2_s80 = (direct_out_b7000001_c2_s64_use_e2_exclude_c2_s64 ? direct_out_b7000001_c2_s57_use_e2_exclude_c2_s57 : direct_out_b7000001_c2_s58_use_e2_exclude_c2_s58);
wire direct_out_b7000001_c2_s81_use_e2_exclude_c2_s81;
wire [7:0] direct_out_b7000001_c2_s84_use_e2_exclude_c2_s84;
wire [7:0] direct_out_b7000001_c2_s86_use_e2_exclude_c2_s86 = (direct_out_b7000001_c2_s66_use_e2_exclude_c2_s66 ? direct_out_b7000001_c2_s59_use_e2_exclude_c2_s59 : direct_out_b7000001_c2_s60_use_e2_exclude_c2_s60);
wire direct_out_b7000001_c2_s87_use_e2_exclude_c2_s87;
wire [7:0] direct_out_b7000001_c2_s88_use_e2_exclude_c2_s88;
wire [7:0] direct_out_b7000001_c2_s90_use_e2_exclude_c2_s90 = (direct_out_b7000001_c2_s68_use_e2_exclude_c2_s68 ? direct_out_b7000001_c2_s61_use_e2_exclude_c2_s61 : direct_out_b7000001_c2_s62_use_e2_exclude_c2_s62);
wire direct_out_b7000001_c2_s91_use_e2_exclude_c2_s91;
wire [8:0] direct_out_b7000001_c2_s92_use_e2_exclude_c2_s92;
wire [7:0] direct_out_b7000001_c2_s93_use_e2_exclude_c2_s93;
wire [7:0] direct_out_b7000001_c2_s94_use_e2_exclude_c2_s94 = (direct_out_b7000001_c2_s63_use_e2_exclude_c2_s63 ? direct_out_b7000001_c2_s78_use_e2_exclude_c2_s78 : direct_out_b7000001_c2_s80_use_e2_exclude_c2_s80);
wire [9:0] direct_out_b7000001_c2_s96_use_e2_exclude_c2_s96 = (direct_out_b7000001_c2_s81_use_e2_exclude_c2_s81 ? 10'd512 : 10'd0);
wire [9:0] direct_out_b7000001_c2_s97_use_e2_exclude_c2_s97;
wire [8:0] direct_out_b7000001_c2_s98_use_e2_exclude_c2_s98;
wire [7:0] direct_out_b7000001_c2_s99_use_e2_exclude_c2_s99;
wire [7:0] direct_out_b7000001_c2_s100_use_e2_exclude_c2_s100 = (direct_out_b7000001_c2_s65_use_e2_exclude_c2_s65 ? direct_out_b7000001_c2_s84_use_e2_exclude_c2_s84 : direct_out_b7000001_c2_s86_use_e2_exclude_c2_s86);
wire [9:0] direct_out_b7000001_c2_s102_use_e2_exclude_c2_s102 = (direct_out_b7000001_c2_s87_use_e2_exclude_c2_s87 ? 10'd512 : 10'd0);
wire [9:0] direct_out_b7000001_c2_s103_use_e2_exclude_c2_s103 = ({{2{1'b0}}, direct_out_b7000001_c2_s99_use_e2_exclude_c2_s99} | direct_out_b7000001_c2_s102_use_e2_exclude_c2_s102);
wire [9:0] direct_out_b7000001_c2_s104_use_e2_exclude_c2_s104 = ({{1{1'b0}}, direct_out_b7000001_c2_s98_use_e2_exclude_c2_s98} | direct_out_b7000001_c2_s103_use_e2_exclude_c2_s103);
wire [8:0] direct_out_b7000001_c2_s105_use_e2_exclude_c2_s105;
wire [7:0] direct_out_b7000001_c2_s106_use_e2_exclude_c2_s106;
wire [7:0] direct_out_b7000001_c2_s107_use_e2_exclude_c2_s107 = (direct_out_b7000001_c2_s67_use_e2_exclude_c2_s67 ? direct_out_b7000001_c2_s88_use_e2_exclude_c2_s88 : direct_out_b7000001_c2_s90_use_e2_exclude_c2_s90);
wire [9:0] direct_out_b7000001_c2_s109_use_e2_exclude_c2_s109 = (direct_out_b7000001_c2_s91_use_e2_exclude_c2_s91 ? 10'd512 : 10'd0);
wire [9:0] direct_out_b7000001_c2_s110_use_e2_exclude_c2_s110 = ({{2{1'b0}}, direct_out_b7000001_c2_s106_use_e2_exclude_c2_s106} | direct_out_b7000001_c2_s109_use_e2_exclude_c2_s109);
wire [9:0] direct_out_b7000001_c2_s111_use_e2_exclude_c2_s111 = ({{1{1'b0}}, direct_out_b7000001_c2_s105_use_e2_exclude_c2_s105} | direct_out_b7000001_c2_s110_use_e2_exclude_c2_s110);
wire [19:0] direct_out_b7000001_c2_s112_use_e2_exclude_c2_s112 = ({{10{1'b0}}, direct_out_b7000001_c2_s104_use_e2_exclude_c2_s104} << 10);
wire [29:0] direct_out_b7000001_c2_s113_use_e2_exclude_c2_s113 = ({{20{1'b0}}, direct_out_b7000001_c2_s111_use_e2_exclude_c2_s111} << 20);
wire [29:0] direct_out_b7000001_c2_s114_use_e2_exclude_c2_s114 = ({{20{1'b0}}, direct_out_b7000001_c2_s97_use_e2_exclude_c2_s97} | 30'd894259200);
wire [9:0] direct_out_b7000001_c2_s115_use_e2_exclude_c2_s115 = (direct_out_b7000001_c2_s96_use_e2_exclude_c2_s96 | {{1{1'b0}}, direct_out_b7000001_c2_s92_use_e2_exclude_c2_s92});
wire [29:0] direct_out_b7000001_c2_s116_use_e2_exclude_c2_s116 = ({{10{1'b0}}, direct_out_b7000001_c2_s112_use_e2_exclude_c2_s112} | direct_out_b7000001_c2_s113_use_e2_exclude_c2_s113);
wire [29:0] direct_out_b7000001_c2_s117_use_e2_exclude_c2_s117 = ({{22{1'b0}}, direct_out_b7000001_c2_s93_use_e2_exclude_c2_s93} | direct_out_b7000001_c2_s116_use_e2_exclude_c2_s116);
wire [29:0] direct_out_b7000001_c2_s118_use_e2_exclude_c2_s118 = ({{20{1'b0}}, direct_out_b7000001_c2_s115_use_e2_exclude_c2_s115} | direct_out_b7000001_c2_s117_use_e2_exclude_c2_s117);
wire [29:0] direct_out_b7000001_c2_s122_use_e2_exclude_c2_s122;
wire [31:0] direct_out_b7000001_c2_s123_use_e2_exclude_c2_s123 = {{2{1'b0}}, direct_out_b7000001_c2_s122_use_e2_exclude_c2_s122};
wire [3:0] blk7000001_valid_next_use_e0 = (((blk7000001_valid_q & (4'd15 ^ ({{3{1'b0}}, blk7000001_r0_c3_selected} << 2))) << 1) | {{3{1'b0}}, blk7000001_r0_admit});
wire [7:0] pipeline_b1_v4096_g0_read_e2_w8s = pipeline_b1_v4096_g0_q;
wire [7:0] pipeline_b1_v4097_g0_read_e2_w8s = pipeline_b1_v4097_g0_q;
wire [7:0] pipeline_b1_v4098_g0_read_e2_w8s = pipeline_b1_v4098_g0_q;
wire [7:0] pipeline_b1_v4105_g0_read_e1_w8u = pipeline_b1_v4105_g0_q;
wire [26:0] pipeline_b1_v4105_g0_read_e1_w27u = pipeline_b1_v4105_g0_q;
wire pipeline_b1_v4105_g0_read_e1_w1u = pipeline_b1_v4105_g0_q;
wire [25:0] pipeline_b1_v4105_g0_read_e1_w26u = pipeline_b1_v4105_g0_q;
wire [24:0] pipeline_b1_v4105_g0_read_e1_w25u = pipeline_b1_v4105_g0_q;
wire blk7000001_r0_live_next = (blk7000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
wire stream_capture_b1_c0_p0_take_r0;
wire stream_capture_b1_c0_p0_admission_ready_r0 = (stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0);
wire input_capture_p0_next_owner = ((blk7000001_r0_preparation_next & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk7000001_r0_admit)))) ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire [1:0] stream_reserved_p1_next = ((stream_reserved_p1 + {{1{1'b0}}, blk7000001_r0_admit}) - {{1{1'b0}}, blk7000001_r0_c2_selected});
wire [1:0] endpoint1_reserved = stream_reserved_p1;
wire [26:0] blk7000001_write_1_0_4105_data = stream_pin_endpoint0_ingress0[26:0];
// Stationary architectural register homes (one per
// register x invocation context; never per block).

// Producer-qualified local completion-value registers
reg lreg_b7000001_c1_s68_68;
reg lreg_b7000001_c1_s70_70;
reg lreg_b7000001_c1_s72_72;
reg [7:0] lreg_b7000001_c1_s89_89;
reg [7:0] lreg_b7000001_c1_s90_90;
reg [7:0] lreg_b7000001_c1_s91_91;
reg [3:0] lreg_b7000001_c1_s131_131;
reg [3:0] lreg_b7000001_c1_s132_132;
reg [3:0] lreg_b7000001_c1_s133_133;
reg lreg_b7000001_c1_s139_139;
reg lreg_b7000001_c1_s141_141;
reg [7:0] lreg_b7000001_c1_s142_142;
reg [7:0] lreg_b7000001_c1_s143_143;
reg [7:0] lreg_b7000001_c1_s144_144;
reg lreg_b7000001_c1_s145_145;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint1_consume = 1'd0;
assign stream_pin_endpoint1_ready = 1'd0;
assign stream_pin_endpoint1_reserved = endpoint1_reserved;
assign stream_pin_endpoint1_quota = 1'd0;
assign stream_pin_endpoint1_enqueue = blk7000001_r0_c2_selected;
assign stream_pin_endpoint1_release = 2'd0;
assign stream_pin_endpoint1_publication = 1'd1;
assign stream_pin_endpoint1_field0 = direct_out_b7000001_c2_s123_use_e2_exclude_c2_s123;
assign blk7000001_r0_admit = ((blk7000001_r0_live & blk7000001_r0_pending_q) & stream_capture_b1_c0_p0_admission_ready_r0);
assign blk7000001_r0_preparation_next = (blk7000001_r0_live_next & blk7000001_r0_pending_q);
assign direct_out_b7000001_c1_s1_use_e1_exclude_c1_s1 = (pipeline_b1_v4105_g0_read_e1_w8u[6:0] & 7'd85);
assign direct_out_b7000001_c1_s3_use_e1_exclude_c1_s3 = (pipeline_b1_v4105_g0_read_e1_w8u >> 1);
assign direct_out_b7000001_c1_s5_use_e1_exclude_c1_s5 = (pipeline_b1_v4105_g0_read_e1_w27u >> 8);
assign direct_out_b7000001_c1_s11_use_e1_exclude_c1_s11 = (pipeline_b1_v4105_g0_read_e1_w27u >> 16);
assign direct_out_b7000001_c1_s54_use_e1_exclude_c1_s54 = (!pipeline_b1_v4105_g0_read_e1_w1u);
wire [7:0] direct_out_b7000001_c1_s65_use_e1_exclude_c1_s65 = ({{1{(($signed(pipeline_b1_v4105_g0_read_e1_w8u[6:0]) < 7'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4105_g0_read_e1_w8u[6:0]} << 1);
assign direct_out_b7000001_c1_s69_use_e1_exclude_c1_s69 = (direct_out_b7000001_c1_s65_use_e1_exclude_c1_s65 ^ pipeline_b1_v4105_g0_read_e1_w8u);
assign direct_out_b7000001_c1_s134_use_e1_exclude_c1_s134 = ({{1{1'b0}}, pipeline_b1_v4105_g0_read_e1_w26u} & 27'd33554432);
assign direct_out_b7000001_c1_s135_use_e1_exclude_c1_s135 = ({{1{1'b0}}, pipeline_b1_v4105_g0_read_e1_w27u} & 28'd67108864);
assign direct_out_b7000001_c1_s140_use_e1_exclude_c1_s140 = ({{1{1'b0}}, pipeline_b1_v4105_g0_read_e1_w25u} & 26'd16777216);
assign direct_out_b7000001_c2_s0_use_e2_exclude_c2_s0 = ({{24{pipeline_b1_v4098_g0_read_e2_w8s[7]}}, pipeline_b1_v4098_g0_read_e2_w8s} << 24);
assign direct_out_b7000001_c2_s2_use_e2_exclude_c2_s2 = ({{24{pipeline_b1_v4097_g0_read_e2_w8s[7]}}, pipeline_b1_v4097_g0_read_e2_w8s} << 24);
assign direct_out_b7000001_c2_s4_use_e2_exclude_c2_s4 = ({{24{pipeline_b1_v4096_g0_read_e2_w8s[7]}}, pipeline_b1_v4096_g0_read_e2_w8s} << 24);
wire [7:0] direct_out_b7000001_c2_s15_use_e2_exclude_c2_s15 = (pipeline_b1_v4098_g0_read_e2_w8s + 8'd2);
wire [7:0] direct_out_b7000001_c2_s16_use_e2_exclude_c2_s16 = (pipeline_b1_v4097_g0_read_e2_w8s + 8'd2);
wire [7:0] direct_out_b7000001_c2_s17_use_e2_exclude_c2_s17 = (pipeline_b1_v4096_g0_read_e2_w8s + 8'd2);
assign direct_out_b7000001_c2_s18_use_e2_exclude_c2_s18 = (!(|{{24{(($signed(pipeline_b1_v4098_g0_read_e2_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4098_g0_read_e2_w8s}));
assign direct_out_b7000001_c2_s19_use_e2_exclude_c2_s19 = (!(|{{24{(($signed(pipeline_b1_v4097_g0_read_e2_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4097_g0_read_e2_w8s}));
assign direct_out_b7000001_c2_s20_use_e2_exclude_c2_s20 = (!(|{{24{(($signed(pipeline_b1_v4096_g0_read_e2_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4096_g0_read_e2_w8s}));
assign direct_out_b7000001_c2_s21_use_e2_exclude_c2_s21 = lreg_b7000001_c1_s131_131;
assign direct_out_b7000001_c2_s22_use_e2_exclude_c2_s22 = lreg_b7000001_c1_s132_132;
assign direct_out_b7000001_c2_s23_use_e2_exclude_c2_s23 = lreg_b7000001_c1_s133_133;
assign direct_out_b7000001_c2_s24_use_e2_exclude_c2_s24 = ({{1{1'b0}}, lreg_b7000001_c1_s131_131} << 1);
assign direct_out_b7000001_c2_s25_use_e2_exclude_c2_s25 = ({{1{1'b0}}, lreg_b7000001_c1_s132_132} << 1);
assign direct_out_b7000001_c2_s26_use_e2_exclude_c2_s26 = ({{1{1'b0}}, lreg_b7000001_c1_s133_133} << 1);
assign direct_out_b7000001_c2_s33_use_e2_exclude_c2_s33 = (lreg_b7000001_c1_s68_68 ? 2'd2 : 2'd0);
assign direct_out_b7000001_c2_s34_use_e2_exclude_c2_s34 = (lreg_b7000001_c1_s70_70 ? 2'd2 : 2'd0);
assign direct_out_b7000001_c2_s35_use_e2_exclude_c2_s35 = (lreg_b7000001_c1_s72_72 ? 2'd2 : 2'd0);
assign direct_out_b7000001_c2_s48_use_e2_exclude_c2_s48 = (lreg_b7000001_c1_s68_68 ? pipeline_b1_v4098_g0_read_e2_w8s : direct_out_b7000001_c2_s15_use_e2_exclude_c2_s15);
assign direct_out_b7000001_c2_s50_use_e2_exclude_c2_s50 = (lreg_b7000001_c1_s70_70 ? pipeline_b1_v4097_g0_read_e2_w8s : direct_out_b7000001_c2_s16_use_e2_exclude_c2_s16);
assign direct_out_b7000001_c2_s52_use_e2_exclude_c2_s52 = (lreg_b7000001_c1_s72_72 ? pipeline_b1_v4096_g0_read_e2_w8s : direct_out_b7000001_c2_s17_use_e2_exclude_c2_s17);
assign direct_out_b7000001_c2_s58_use_e2_exclude_c2_s58 = (pipeline_b1_v4098_g0_read_e2_w8s + {{2{(($signed(direct_out_b7000001_c2_s49_use_e2_exclude_c2_s49) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s49_use_e2_exclude_c2_s49});
assign direct_out_b7000001_c2_s60_use_e2_exclude_c2_s60 = (pipeline_b1_v4097_g0_read_e2_w8s + {{2{(($signed(direct_out_b7000001_c2_s51_use_e2_exclude_c2_s51) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s51_use_e2_exclude_c2_s51});
assign direct_out_b7000001_c2_s62_use_e2_exclude_c2_s62 = (pipeline_b1_v4096_g0_read_e2_w8s + {{2{(($signed(direct_out_b7000001_c2_s53_use_e2_exclude_c2_s53) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s53_use_e2_exclude_c2_s53});
wire [5:0] direct_out_b7000001_c2_s69_use_e2_exclude_c2_s69 = (lreg_b7000001_c1_s68_68 ? {{1{(($signed(direct_out_b7000001_c2_s54_use_e2_exclude_c2_s54) < 5'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s54_use_e2_exclude_c2_s54} : direct_out_b7000001_c2_s36_use_e2_exclude_c2_s36);
wire [5:0] direct_out_b7000001_c2_s72_use_e2_exclude_c2_s72 = (lreg_b7000001_c1_s70_70 ? {{1{(($signed(direct_out_b7000001_c2_s55_use_e2_exclude_c2_s55) < 5'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s55_use_e2_exclude_c2_s55} : direct_out_b7000001_c2_s37_use_e2_exclude_c2_s37);
wire [5:0] direct_out_b7000001_c2_s75_use_e2_exclude_c2_s75 = (lreg_b7000001_c1_s72_72 ? {{1{(($signed(direct_out_b7000001_c2_s56_use_e2_exclude_c2_s56) < 5'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s56_use_e2_exclude_c2_s56} : direct_out_b7000001_c2_s38_use_e2_exclude_c2_s38);
assign direct_out_b7000001_c2_s78_use_e2_exclude_c2_s78 = ({{2{(($signed(direct_out_b7000001_c2_s69_use_e2_exclude_c2_s69) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s69_use_e2_exclude_c2_s69} + pipeline_b1_v4098_g0_read_e2_w8s);
wire [7:0] direct_out_b7000001_c2_s79_use_e2_exclude_c2_s79 = (lreg_b7000001_c1_s89_89 ^ {{7{(($signed(direct_out_b7000001_c2_s71_use_e2_exclude_c2_s71) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s71_use_e2_exclude_c2_s71});
assign direct_out_b7000001_c2_s81_use_e2_exclude_c2_s81 = (direct_out_b7000001_c2_s63_use_e2_exclude_c2_s63 ? lreg_b7000001_c1_s68_68 : direct_out_b7000001_c2_s64_use_e2_exclude_c2_s64);
wire [9:0] direct_out_b7000001_c2_s82_use_e2_exclude_c2_s82 = (lreg_b7000001_c1_s139_139 ? 10'd852 : 10'd171);
wire [9:0] direct_out_b7000001_c2_s83_use_e2_exclude_c2_s83 = (lreg_b7000001_c1_s139_139 ? 10'd340 : 10'd683);
assign direct_out_b7000001_c2_s84_use_e2_exclude_c2_s84 = ({{2{(($signed(direct_out_b7000001_c2_s72_use_e2_exclude_c2_s72) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s72_use_e2_exclude_c2_s72} + pipeline_b1_v4097_g0_read_e2_w8s);
wire [7:0] direct_out_b7000001_c2_s85_use_e2_exclude_c2_s85 = (lreg_b7000001_c1_s90_90 ^ {{7{(($signed(direct_out_b7000001_c2_s74_use_e2_exclude_c2_s74) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s74_use_e2_exclude_c2_s74});
assign direct_out_b7000001_c2_s87_use_e2_exclude_c2_s87 = (direct_out_b7000001_c2_s65_use_e2_exclude_c2_s65 ? lreg_b7000001_c1_s70_70 : direct_out_b7000001_c2_s66_use_e2_exclude_c2_s66);
assign direct_out_b7000001_c2_s88_use_e2_exclude_c2_s88 = ({{2{(($signed(direct_out_b7000001_c2_s75_use_e2_exclude_c2_s75) < 6'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s75_use_e2_exclude_c2_s75} + pipeline_b1_v4096_g0_read_e2_w8s);
wire [7:0] direct_out_b7000001_c2_s89_use_e2_exclude_c2_s89 = (lreg_b7000001_c1_s91_91 ^ {{7{(($signed(direct_out_b7000001_c2_s77_use_e2_exclude_c2_s77) < 1'sd0) ? 1'b1 : 1'b0)}}, direct_out_b7000001_c2_s77_use_e2_exclude_c2_s77});
assign direct_out_b7000001_c2_s91_use_e2_exclude_c2_s91 = (direct_out_b7000001_c2_s67_use_e2_exclude_c2_s67 ? lreg_b7000001_c1_s72_72 : direct_out_b7000001_c2_s68_use_e2_exclude_c2_s68);
assign direct_out_b7000001_c2_s92_use_e2_exclude_c2_s92 = (lreg_b7000001_c1_s68_68 ? 9'd0 : 9'd256);
assign direct_out_b7000001_c2_s93_use_e2_exclude_c2_s93 = (direct_out_b7000001_c2_s63_use_e2_exclude_c2_s63 ? lreg_b7000001_c1_s142_142 : direct_out_b7000001_c2_s79_use_e2_exclude_c2_s79);
assign direct_out_b7000001_c2_s97_use_e2_exclude_c2_s97 = (lreg_b7000001_c1_s141_141 ? direct_out_b7000001_c2_s82_use_e2_exclude_c2_s82 : direct_out_b7000001_c2_s83_use_e2_exclude_c2_s83);
assign direct_out_b7000001_c2_s98_use_e2_exclude_c2_s98 = (lreg_b7000001_c1_s70_70 ? 9'd0 : 9'd256);
assign direct_out_b7000001_c2_s99_use_e2_exclude_c2_s99 = (direct_out_b7000001_c2_s65_use_e2_exclude_c2_s65 ? lreg_b7000001_c1_s143_143 : direct_out_b7000001_c2_s85_use_e2_exclude_c2_s85);
assign direct_out_b7000001_c2_s105_use_e2_exclude_c2_s105 = (lreg_b7000001_c1_s72_72 ? 9'd0 : 9'd256);
assign direct_out_b7000001_c2_s106_use_e2_exclude_c2_s106 = (direct_out_b7000001_c2_s67_use_e2_exclude_c2_s67 ? lreg_b7000001_c1_s144_144 : direct_out_b7000001_c2_s89_use_e2_exclude_c2_s89);
wire [7:0] direct_out_b7000001_c2_s119_use_e2_exclude_c2_s119 = (lreg_b7000001_c1_s145_145 ? 8'd0 : direct_out_b7000001_c2_s94_use_e2_exclude_c2_s94);
wire [7:0] direct_out_b7000001_c2_s120_use_e2_exclude_c2_s120 = (lreg_b7000001_c1_s145_145 ? 8'd0 : direct_out_b7000001_c2_s100_use_e2_exclude_c2_s100);
wire [7:0] direct_out_b7000001_c2_s121_use_e2_exclude_c2_s121 = (lreg_b7000001_c1_s145_145 ? 8'd0 : direct_out_b7000001_c2_s107_use_e2_exclude_c2_s107);
assign direct_out_b7000001_c2_s122_use_e2_exclude_c2_s122 = (lreg_b7000001_c1_s145_145 ? direct_out_b7000001_c2_s114_use_e2_exclude_c2_s114 : direct_out_b7000001_c2_s118_use_e2_exclude_c2_s118);
assign stream_capture_b1_c0_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
always @(posedge clk) begin
    if (!rst_n) blk7000001_admission_first_q <= 1'd1;
    else blk7000001_admission_first_q <= (blk7000001_r0_admit ? 1'd0 : blk7000001_admission_first_q);
    if (!rst_n) blk7000001_token_first_s0 <= 1'd0;
    else blk7000001_token_first_s0 <= blk7000001_admission_first;
    if (!rst_n) blk7000001_token_first_s1 <= 1'd0;
    else blk7000001_token_first_s1 <= blk7000001_token_first_s0;
    if (!rst_n) blk7000001_token_first_s2 <= 1'd0;
    else blk7000001_token_first_s2 <= blk7000001_token_first_s1;
    if (!rst_n) blk7000001_token_first_s3 <= 1'd0;
    else blk7000001_token_first_s3 <= blk7000001_token_first_s2;
    if (!rst_n) blk7000001_token_last_token_s0 <= 1'd0;
    else blk7000001_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk7000001_token_last_token_s1 <= 1'd0;
    else blk7000001_token_last_token_s1 <= blk7000001_token_last_token_s0;
    if (!rst_n) blk7000001_token_last_token_s2 <= 1'd0;
    else blk7000001_token_last_token_s2 <= blk7000001_token_last_token_s1;
    if (!rst_n) blk7000001_token_last_token_s3 <= 1'd0;
    else blk7000001_token_last_token_s3 <= blk7000001_token_last_token_s2;
    if (!rst_n) blk7000001_r0_pending_q <= 1'd1;
    else blk7000001_r0_pending_q <= (1'd0 ? 1'd1 : blk7000001_r0_pending_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk7000001_r0_token_q <= 1'd0;
    else blk7000001_r0_token_q <= (blk7000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk7000001_valid_q <= 4'd0;
    else blk7000001_valid_q <= blk7000001_valid_next_use_e0;
    if (!rst_n) stream_capture_b1_c0_p0_full_r0 <= 1'd0;
    else stream_capture_b1_c0_p0_full_r0 <= ((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk7000001_r0_admit));
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= (blk7000001_r0_preparation_next & (!((stream_capture_b1_c0_p0_full_r0 | stream_capture_b1_c0_p0_take_r0) & (!blk7000001_r0_admit))));
    if (!rst_n) stream_reserved_p1 <= 2'd0;
    else stream_reserved_p1 <= stream_reserved_p1_next;
    if (!rst_n) pipeline_b1_v4096_g0_q <= 8'd0;
    else pipeline_b1_v4096_g0_q <= (blk7000001_r0_c2_selected ? direct_out_b7000001_c2_s121_use_e2_exclude_c2_s121 : pipeline_b1_v4096_g0_q);
    if (!rst_n) pipeline_b1_v4097_g0_q <= 8'd0;
    else pipeline_b1_v4097_g0_q <= (blk7000001_r0_c2_selected ? direct_out_b7000001_c2_s120_use_e2_exclude_c2_s120 : pipeline_b1_v4097_g0_q);
    if (!rst_n) pipeline_b1_v4098_g0_q <= 8'd0;
    else pipeline_b1_v4098_g0_q <= (blk7000001_r0_c2_selected ? direct_out_b7000001_c2_s119_use_e2_exclude_c2_s119 : pipeline_b1_v4098_g0_q);
    pipeline_b1_v4105_g0_q <= (stream_capture_b1_c0_p0_take_r0 ? blk7000001_write_1_0_4105_data : pipeline_b1_v4105_g0_q);
end

// Architectural write networks (one-hot per context row)

// Local completion-value write enables

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk7000001_r0_live) begin
        end
    end
end

always @(posedge clk) begin
    lreg_b7000001_c1_s68_68 <= direct_out_b7000001_c1_s68_use_e1_exclude_c1_s68;
    lreg_b7000001_c1_s70_70 <= direct_out_b7000001_c1_s70_use_e1_exclude_c1_s70;
    lreg_b7000001_c1_s72_72 <= direct_out_b7000001_c1_s72_use_e1_exclude_c1_s72;
    lreg_b7000001_c1_s89_89 <= direct_out_b7000001_c1_s89_use_e1_exclude_c1_s89;
    lreg_b7000001_c1_s90_90 <= direct_out_b7000001_c1_s90_use_e1_exclude_c1_s90;
    lreg_b7000001_c1_s91_91 <= direct_out_b7000001_c1_s91_use_e1_exclude_c1_s91;
    lreg_b7000001_c1_s131_131 <= direct_out_b7000001_c1_s131_use_e1_exclude_c1_s131;
    lreg_b7000001_c1_s132_132 <= direct_out_b7000001_c1_s132_use_e1_exclude_c1_s132;
    lreg_b7000001_c1_s133_133 <= direct_out_b7000001_c1_s133_use_e1_exclude_c1_s133;
    lreg_b7000001_c1_s139_139 <= direct_out_b7000001_c1_s139_use_e1_exclude_c1_s139;
    lreg_b7000001_c1_s141_141 <= direct_out_b7000001_c1_s141_use_e1_exclude_c1_s141;
    lreg_b7000001_c1_s142_142 <= direct_out_b7000001_c1_s142_use_e1_exclude_c1_s142;
    lreg_b7000001_c1_s143_143 <= direct_out_b7000001_c1_s143_use_e1_exclude_c1_s143;
    lreg_b7000001_c1_s144_144 <= direct_out_b7000001_c1_s144_use_e1_exclude_c1_s144;
    lreg_b7000001_c1_s145_145 <= direct_out_b7000001_c1_s145_use_e1_exclude_c1_s145;
end

endmodule

module sgames_video__siderix_operator_f0_d1000000007_service6_start (
    input clk,
    input rst_n,
    input control_pin_launch_level,
    input [31:0] in_param_0,
    input [31:0] in_param_1,
    input [3:0] in_param_2,
    output stream_pin_endpoint0_available,
    output stream_pin_endpoint0_handshake,
    output stream_pin_endpoint0_consume,
    output stream_pin_endpoint0_drained,
    output stream_pin_endpoint0_valid,
    output stream_pin_endpoint0_ready,
    input stream_pin_endpoint0_peer,
    output [31:0] stream_pin_endpoint0_field0,
    input [31:0] stream_pin_endpoint0_ingress0,
    output stream_pin_endpoint1_available,
    output stream_pin_endpoint1_handshake,
    output stream_pin_endpoint1_consume,
    output stream_pin_endpoint1_drained,
    output stream_pin_endpoint1_valid,
    output stream_pin_endpoint1_ready,
    input stream_pin_endpoint1_peer,
    output [31:0] stream_pin_endpoint1_field0,
    input [31:0] stream_pin_endpoint1_ingress0,
    input stream_pin_endpoint2_available,
    input stream_pin_endpoint2_handshake,
    output stream_pin_endpoint2_consume,
    input stream_pin_endpoint2_drained,
    input stream_pin_endpoint2_valid,
    output stream_pin_endpoint2_ready,
    output [1:0] stream_pin_endpoint2_reserved,
    output stream_pin_endpoint2_quota,
    output stream_pin_endpoint2_enqueue,
    output [1:0] stream_pin_endpoint2_release,
    output stream_pin_endpoint2_publication,
    output [31:0] stream_pin_endpoint2_field0,
    input stream_pin_endpoint3_available,
    input stream_pin_endpoint3_handshake,
    output stream_pin_endpoint3_consume,
    input stream_pin_endpoint3_drained,
    input stream_pin_endpoint3_valid,
    output stream_pin_endpoint3_ready,
    output [1:0] stream_pin_endpoint3_reserved,
    output stream_pin_endpoint3_quota,
    output stream_pin_endpoint3_enqueue,
    output [1:0] stream_pin_endpoint3_release,
    output stream_pin_endpoint3_publication,
    output [31:0] stream_pin_endpoint3_field0,
    input stream_pin_endpoint4_available,
    input stream_pin_endpoint4_handshake,
    output stream_pin_endpoint4_consume,
    input stream_pin_endpoint4_drained,
    input stream_pin_endpoint4_valid,
    output stream_pin_endpoint4_ready,
    output [1:0] stream_pin_endpoint4_reserved,
    output stream_pin_endpoint4_quota,
    output stream_pin_endpoint4_enqueue,
    output [1:0] stream_pin_endpoint4_release,
    output stream_pin_endpoint4_publication,
    output [31:0] stream_pin_endpoint4_field0,
    input stream_pin_endpoint5_available,
    input stream_pin_endpoint5_handshake,
    output stream_pin_endpoint5_consume,
    input stream_pin_endpoint5_drained,
    input stream_pin_endpoint5_valid,
    output stream_pin_endpoint5_ready,
    output [1:0] stream_pin_endpoint5_reserved,
    output stream_pin_endpoint5_quota,
    output stream_pin_endpoint5_enqueue,
    output [1:0] stream_pin_endpoint5_release,
    output stream_pin_endpoint5_publication,
    output [31:0] stream_pin_endpoint5_field0,
    input stream_pin_endpoint6_available,
    input stream_pin_endpoint6_handshake,
    output stream_pin_endpoint6_consume,
    input stream_pin_endpoint6_drained,
    input stream_pin_endpoint6_valid,
    output stream_pin_endpoint6_ready,
    output stream_pin_endpoint6_reserved,
    output stream_pin_endpoint6_quota,
    output stream_pin_endpoint6_enqueue,
    output stream_pin_endpoint6_release,
    output stream_pin_endpoint6_publication,
    output [31:0] stream_pin_endpoint6_field0,
    input stream_pin_endpoint7_available,
    input stream_pin_endpoint7_handshake,
    output stream_pin_endpoint7_consume,
    input stream_pin_endpoint7_drained,
    input stream_pin_endpoint7_valid,
    output stream_pin_endpoint7_ready,
    output stream_pin_endpoint7_reserved,
    output stream_pin_endpoint7_quota,
    output stream_pin_endpoint7_enqueue,
    output stream_pin_endpoint7_release,
    output stream_pin_endpoint7_publication,
    output [31:0] stream_pin_endpoint7_field0,
    input stream_pin_endpoint8_available,
    input stream_pin_endpoint8_handshake,
    output stream_pin_endpoint8_consume,
    input stream_pin_endpoint8_drained,
    input stream_pin_endpoint8_valid,
    output stream_pin_endpoint8_ready,
    output [1:0] stream_pin_endpoint8_reserved,
    output stream_pin_endpoint8_quota,
    output stream_pin_endpoint8_enqueue,
    output [1:0] stream_pin_endpoint8_release,
    output stream_pin_endpoint8_publication,
    output [31:0] stream_pin_endpoint8_field0
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    string siderix_input_0;
    string siderix_input_1;
    string siderix_input_2;
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_stat_in;
    string siderix_stream_meta_in;
    string siderix_stream_stat0_out;
    string siderix_stream_stat1_out;
    string siderix_stream_stat2_out;
    string siderix_stream_stat3_out;
    string siderix_stream_perf_out;
    string siderix_stream_board_io_out;
    string siderix_stream_leds_out;
    `endif
    // M14 kernel interface contract:
//   param `stat_in` (in, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `stat_in`
//   param `meta_in` (in, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `meta_in`
//   param `stat0_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `stat0_out`
//   param `stat1_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `stat1_out`
//   param `stat2_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `stat2_out`
//   param `stat3_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `stat3_out`
//   param `perf_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `perf_out`
//   param `board_io_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `board_io_out`
//   param `leds_out` (out, stream [32b, 1 field(s), 4B storage], axis, data=32b) → stream `leds_out`
//   param `key_state_in` (in, scalar [32 bits], axilite subordinate id=`control`, offset=0x18 (stub))
//   param `ctrl_in` (in, scalar [32 bits], axilite subordinate id=`control`, offset=0x20 (stub))
//   param `sw_in` (in, scalar [4 bits], axilite subordinate id=`control`, offset=0x28 (stub))
//   control: ap_ctrl on axilite_subordinate (M14 stub: direct ports)

reg blk6000001_admission_first_q = 1'd1;
reg blk6000001_token_first_s0 = 1'd0;
reg blk6000001_token_first_s1 = 1'd0;
reg blk6000001_token_first_s2 = 1'd0;
reg blk6000001_token_first_s3 = 1'd0;
reg blk6000001_token_last_token_s0 = 1'd0;
reg blk6000001_token_last_token_s1 = 1'd0;
reg blk6000001_token_last_token_s2 = 1'd0;
reg blk6000001_token_last_token_s3 = 1'd0;
reg blk6000001_r0_pending_q = 1'd1;
reg launch_seen_q = 1'd0;
reg blk6000001_r0_token_q = 1'd0;
reg [3:0] blk6000001_valid_q = 4'd0;
reg input_capture_p0_owner_q = 1'd0;
reg endpoint0_ready_q = 1'd0;
reg stream_capture_b1_c0_p1_full_r0 = 1'd0;
reg input_capture_p1_owner_q = 1'd0;
reg endpoint1_ready_q = 1'd0;
reg [1:0] stream_reserved_p2 = 2'd0;
reg [1:0] stream_reserved_p3 = 2'd0;
reg [1:0] stream_reserved_p4 = 2'd0;
reg [1:0] stream_reserved_p5 = 2'd0;
reg stream_reserved_p6 = 1'd0;
reg stream_reserved_p7 = 1'd0;
reg [1:0] stream_reserved_p8 = 2'd0;
reg capture_b1_c0_s3_enable_source_r0_next_q = 1'd0;
reg capture_b1_c0_s3_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c0_s3_enable_source_r0_age1_q = 1'd0;
reg capture_b1_c0_s6_enable_source_r0_next_q = 1'd0;
reg capture_b1_c0_s6_enable_source_r0_age0_q = 1'd0;
reg capture_b1_c0_s6_enable_source_r0_age1_q = 1'd0;
reg [3:0] pipeline_b1_v4096_g0_q = 4'd0;
reg [2:0] pipeline_b1_v4097_g0_q = 3'd0;
reg [31:0] pipeline_b1_v4098_g0_q = 32'd0;
reg [23:0] pipeline_b1_v4099_g0_q = 24'd0;
reg [31:0] pipeline_b1_v4100_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4101_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4102_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4103_g0_q = 32'd0;
reg pipeline_b1_v4104_g0_q = 1'd0;
reg pipeline_b1_v4105_g0_q = 1'd0;
reg [23:0] pipeline_b1_v4106_g0_q = 24'd0;
reg [31:0] pipeline_b1_v4107_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4108_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4109_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4110_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4111_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4112_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4113_g0_q = 32'd0;
reg [7:0] pipeline_b1_v4114_g0_q = 8'd0;
reg [31:0] pipeline_b1_v4149_g0_q = 32'd0;
reg [31:0] pipeline_b1_v4162_g0_q = 32'd0;
wire blk6000001_admission_first = blk6000001_admission_first_q;
wire blk6000001_r0_admit;
wire blk6000001_r0_preparation_next;
wire blk6000001_r0_live = blk6000001_r0_token_q;
wire blk6000001_r0_c1_active = (blk6000001_r0_live & (((blk6000001_valid_q >> 2'd0) & 1'b1) != 1'b0));
wire blk6000001_r0_c2_active = (blk6000001_r0_live & (((blk6000001_valid_q >> 2'd1) & 1'b1) != 1'b0));
wire blk6000001_r0_c3_active = (blk6000001_r0_live & (((blk6000001_valid_q >> 2'd2) & 1'b1) != 1'b0));
wire blk6000001_r0_c4_active = (blk6000001_r0_live & (((blk6000001_valid_q >> 2'd3) & 1'b1) != 1'b0));
wire blk6000001_r0_c0_selected = (blk6000001_r0_admit & blk6000001_r0_live);
wire blk6000001_r0_c1_selected = (blk6000001_r0_c1_active & blk6000001_r0_live);
wire blk6000001_r0_c2_selected = (blk6000001_r0_c2_active & blk6000001_r0_live);
wire blk6000001_r0_c3_selected = (blk6000001_r0_c3_active & blk6000001_r0_live);
wire blk6000001_r0_c4_selected = (blk6000001_r0_c4_active & blk6000001_r0_live);
wire [4:0] blk6000001_commit = {blk6000001_r0_c4_selected, blk6000001_r0_c3_selected, blk6000001_r0_c2_selected, blk6000001_r0_c1_selected, blk6000001_r0_c0_selected};
wire [4:0] direct_out_b6000001_c0_s0_use_e0_exclude_c0_s0;
wire [3:0] direct_out_b6000001_c0_s1_use_e0_exclude_c0_s1 = direct_out_b6000001_c0_s0_use_e0_exclude_c0_s0[3:0];
wire direct_out_b6000001_c0_s3_use_e0_exclude_c0_s3 = in_param_1[0];
wire [3:0] direct_out_b6000001_c0_s4_use_e0_exclude_c0_s4 = (direct_out_b6000001_c0_s3_use_e0_exclude_c0_s3 ? 4'd0 : direct_out_b6000001_c0_s1_use_e0_exclude_c0_s1);
wire direct_out_b6000001_c0_s6_use_e0_exclude_c0_s6 = ($unsigned({{28{1'b0}}, direct_out_b6000001_c0_s4_use_e0_exclude_c0_s4}) < $unsigned(32'd3));
wire [31:0] direct_out_b6000001_c0_s7_use_e0_exclude_c0_s7 = {{28{1'b0}}, in_param_2};
wire [31:0] direct_out_b6000001_c0_s9_use_e0_exclude_c0_s9 = ({{8{(($signed(in_param_0[23:0]) < 24'sd0) ? 1'b1 : 1'b0)}}, in_param_0[23:0]} << 8);
wire [31:0] direct_out_b6000001_c0_s10_use_e0_exclude_c0_s10 = ({{4{(($signed(direct_out_b6000001_c0_s7_use_e0_exclude_c0_s7[27:0]) < 28'sd0) ? 1'b1 : 1'b0)}}, direct_out_b6000001_c0_s7_use_e0_exclude_c0_s7[27:0]} << 4);
wire [5:0] direct_out_b6000001_c0_s11_use_e0_exclude_c0_s11 = (direct_out_b6000001_c0_s10_use_e0_exclude_c0_s10[5:0] & 6'd48);
wire direct_out_b6000001_c1_s1_use_e1_exclude_c1_s1;
wire direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5;
wire direct_out_b6000001_c1_s6_use_e1_exclude_c1_s6;
wire direct_out_b6000001_c1_s7_use_e1_exclude_c1_s7 = (direct_out_b6000001_c1_s6_use_e1_exclude_c1_s6 & direct_out_b6000001_c1_s1_use_e1_exclude_c1_s1);
wire direct_out_b6000001_c1_s8_use_e1_exclude_c1_s8;
wire direct_out_b6000001_c1_s9_use_e1_exclude_c1_s9;
wire [1:0] direct_out_b6000001_c1_s10_use_e1_exclude_c1_s10;
wire direct_out_b6000001_c1_s11_use_e1_exclude_c1_s11 = direct_out_b6000001_c1_s10_use_e1_exclude_c1_s10[0];
wire direct_out_b6000001_c1_s12_use_e1_exclude_c1_s12 = (direct_out_b6000001_c1_s9_use_e1_exclude_c1_s9 ? direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5 : direct_out_b6000001_c1_s11_use_e1_exclude_c1_s11);
wire direct_out_b6000001_c1_s13_use_e1_exclude_c1_s13 = (direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5 & direct_out_b6000001_c1_s8_use_e1_exclude_c1_s8);
wire direct_out_b6000001_c1_s14_use_e1_exclude_c1_s14 = (direct_out_b6000001_c1_s13_use_e1_exclude_c1_s13 & direct_out_b6000001_c1_s12_use_e1_exclude_c1_s12);
wire [30:0] direct_out_b6000001_c1_s15_use_e1_exclude_c1_s15;
wire direct_out_b6000001_c1_s16_use_e1_exclude_c1_s16 = (!(|{{1{1'b0}}, direct_out_b6000001_c1_s15_use_e1_exclude_c1_s15}));
wire direct_out_b6000001_c1_s18_use_e1_exclude_c1_s18 = (!direct_out_b6000001_c1_s7_use_e1_exclude_c1_s7);
wire [7:0] direct_out_b6000001_c1_s21_use_e1_exclude_c1_s21;
wire direct_out_b6000001_c1_s22_use_e1_exclude_c1_s22 = (direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5 & direct_out_b6000001_c1_s18_use_e1_exclude_c1_s18);
wire direct_out_b6000001_c1_s23_use_e1_exclude_c1_s23 = (!direct_out_b6000001_c1_s14_use_e1_exclude_c1_s14);
wire direct_out_b6000001_c1_s25_use_e1_exclude_c1_s25 = (direct_out_b6000001_c1_s13_use_e1_exclude_c1_s13 & direct_out_b6000001_c1_s23_use_e1_exclude_c1_s23);
wire direct_out_b6000001_c1_s26_use_e1_exclude_c1_s26 = (direct_out_b6000001_c1_s12_use_e1_exclude_c1_s12 & direct_out_b6000001_c1_s23_use_e1_exclude_c1_s23);
wire [7:0] direct_out_b6000001_c1_s27_use_e1_exclude_c1_s27 = (direct_out_b6000001_c1_s22_use_e1_exclude_c1_s22 ? direct_out_b6000001_c1_s21_use_e1_exclude_c1_s21 : 8'd0);
wire [23:0] direct_out_b6000001_c1_s28_use_e1_exclude_c1_s28;
wire [31:0] direct_out_b6000001_c1_s29_use_e1_exclude_c1_s29 = {{8{1'b0}}, direct_out_b6000001_c1_s28_use_e1_exclude_c1_s28};
wire [7:0] direct_out_b6000001_c1_s30_use_e1_exclude_c1_s30;
wire [3:0] direct_out_b6000001_c1_s31_use_e1_exclude_c1_s31 = direct_out_b6000001_c1_s30_use_e1_exclude_c1_s30[3:0];
wire [31:0] direct_out_b6000001_c1_s33_use_e1_exclude_c1_s33;
wire [2:0] direct_out_b6000001_c2_s2_use_e2_exclude_c2_s2;
wire [31:0] direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14;
wire [7:0] direct_out_b6000001_c2_s15_use_e2_exclude_c2_s15 = (direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14[7:0] & 8'd128);
wire [31:0] direct_out_b6000001_c2_s16_use_e2_exclude_c2_s16;
wire direct_out_b6000001_c2_s18_use_e2_exclude_c2_s18 = (!(|{{24{1'b0}}, direct_out_b6000001_c2_s15_use_e2_exclude_c2_s15}));
wire [2:0] direct_out_b6000001_c2_s19_use_e2_exclude_c2_s19 = (direct_out_b6000001_c2_s18_use_e2_exclude_c2_s18 ? direct_out_b6000001_c2_s2_use_e2_exclude_c2_s2 : 3'd6);
wire [15:0] direct_out_b6000001_c2_s25_use_e2_exclude_c2_s25 = (direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14 >> 16);
wire [1:0] direct_out_b6000001_c2_s26_use_e2_exclude_c2_s26 = direct_out_b6000001_c2_s25_use_e2_exclude_c2_s25[1:0];
wire direct_out_b6000001_c2_s29_use_e2_exclude_c2_s29 = ($unsigned({{30{1'b0}}, direct_out_b6000001_c2_s26_use_e2_exclude_c2_s26}) != $unsigned(32'd2));
wire direct_out_b6000001_c2_s33_use_e2_exclude_c2_s33 = ($unsigned({{30{1'b0}}, direct_out_b6000001_c2_s26_use_e2_exclude_c2_s26}) == $unsigned(32'd1));
wire [30:0] direct_out_b6000001_c2_s43_use_e2_exclude_c2_s43 = direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14[30:0];
wire [31:0] direct_out_b6000001_c2_s44_use_e2_exclude_c2_s44;
wire [31:0] direct_out_b6000001_c2_s46_use_e2_exclude_c2_s46;
wire [31:0] direct_out_b6000001_c2_s48_use_e2_exclude_c2_s48;
wire [3:0] direct_out_b6000001_c3_s0_use_e3_exclude_c3_s0;
wire direct_out_b6000001_c3_s1_use_e3_exclude_c3_s1 = (!(|{{28{1'b0}}, direct_out_b6000001_c3_s0_use_e3_exclude_c3_s0}));
wire [27:0] direct_out_b6000001_c3_s2_use_e3_exclude_c3_s2;
wire [4:0] direct_out_b6000001_c3_s3_use_e3_exclude_c3_s3 = (direct_out_b6000001_c3_s1_use_e3_exclude_c3_s1 ? 5'd8 : 5'd16);
wire direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4 = direct_out_b6000001_c3_s2_use_e3_exclude_c3_s2[0];
wire [1:0] direct_out_b6000001_c3_s5_use_e3_exclude_c3_s5 = ({{1{1'b0}}, direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4} << 1);
wire [1:0] direct_out_b6000001_c3_s6_use_e3_exclude_c3_s6 = ({{1{1'b0}}, direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4} | direct_out_b6000001_c3_s5_use_e3_exclude_c3_s5);
wire [4:0] direct_out_b6000001_c3_s7_use_e3_exclude_c3_s7 = (direct_out_b6000001_c3_s3_use_e3_exclude_c3_s3 | {{3{1'b0}}, direct_out_b6000001_c3_s6_use_e3_exclude_c3_s6});
wire [2:0] direct_out_b6000001_c3_s8_use_e3_exclude_c3_s8;
wire [4:0] direct_out_b6000001_c3_s9_use_e3_exclude_c3_s9;
wire [4:0] direct_out_b6000001_c3_s10_use_e3_exclude_c3_s10 = (direct_out_b6000001_c3_s7_use_e3_exclude_c3_s7 ^ 5'd1);
wire direct_out_b6000001_c3_s11_use_e3_exclude_c3_s11 = (!(|{{29{1'b0}}, direct_out_b6000001_c3_s8_use_e3_exclude_c3_s8}));
wire direct_out_b6000001_c3_s12_use_e3_exclude_c3_s12 = (!(|{{27{1'b0}}, direct_out_b6000001_c3_s9_use_e3_exclude_c3_s9}));
wire [5:0] direct_out_b6000001_c3_s13_use_e3_exclude_c3_s13;
wire [4:0] direct_out_b6000001_c3_s14_use_e3_exclude_c3_s14 = (direct_out_b6000001_c3_s11_use_e3_exclude_c3_s11 ? direct_out_b6000001_c3_s10_use_e3_exclude_c3_s10 : 5'd27);
wire direct_out_b6000001_c3_s15_use_e3_exclude_c3_s15 = (!(|{{26{1'b0}}, direct_out_b6000001_c3_s13_use_e3_exclude_c3_s13}));
wire [5:0] direct_out_b6000001_c3_s16_use_e3_exclude_c3_s16 = (direct_out_b6000001_c3_s12_use_e3_exclude_c3_s12 ? {{1{1'b0}}, direct_out_b6000001_c3_s14_use_e3_exclude_c3_s14} : 6'd54);
wire [2:0] direct_out_b6000001_c3_s17_use_e3_exclude_c3_s17 = ({{2{1'b0}}, direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4} << 2);
wire [5:0] direct_out_b6000001_c3_s18_use_e3_exclude_c3_s18 = ({{5{1'b0}}, direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4} << 5);
wire [5:0] direct_out_b6000001_c3_s19_use_e3_exclude_c3_s19 = ({{3{1'b0}}, direct_out_b6000001_c3_s17_use_e3_exclude_c3_s17} | direct_out_b6000001_c3_s18_use_e3_exclude_c3_s18);
wire [3:0] direct_out_b6000001_c3_s20_use_e3_exclude_c3_s20 = ({{3{1'b0}}, direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4} << 3);
wire [2:0] direct_out_b6000001_c3_s21_use_e3_exclude_c3_s21;
wire [3:0] direct_out_b6000001_c3_s22_use_e3_exclude_c3_s22 = (direct_out_b6000001_c3_s20_use_e3_exclude_c3_s20 | {{1{1'b0}}, direct_out_b6000001_c3_s21_use_e3_exclude_c3_s21});
wire [5:0] direct_out_b6000001_c3_s23_use_e3_exclude_c3_s23 = (direct_out_b6000001_c3_s15_use_e3_exclude_c3_s15 ? direct_out_b6000001_c3_s16_use_e3_exclude_c3_s16 : direct_out_b6000001_c3_s19_use_e3_exclude_c3_s19);
wire [5:0] direct_out_b6000001_c3_s25_use_e3_exclude_c3_s25;
wire [9:0] direct_out_b6000001_c3_s26_use_e3_exclude_c3_s26 = ({{4{1'b0}}, direct_out_b6000001_c3_s25_use_e3_exclude_c3_s25} << 4);
wire [9:0] direct_out_b6000001_c3_s27_use_e3_exclude_c3_s27 = (direct_out_b6000001_c3_s26_use_e3_exclude_c3_s26 & 10'd1008);
wire [3:0] direct_out_b6000001_c3_s28_use_e3_exclude_c3_s28;
wire [9:0] direct_out_b6000001_c3_s29_use_e3_exclude_c3_s29;
wire [9:0] direct_out_b6000001_c3_s30_use_e3_exclude_c3_s30 = (direct_out_b6000001_c3_s29_use_e3_exclude_c3_s29 | {{6{1'b0}}, direct_out_b6000001_c3_s28_use_e3_exclude_c3_s28});
wire [31:0] direct_out_b6000001_c3_s31_use_e3_exclude_c3_s31 = {{22{1'b0}}, direct_out_b6000001_c3_s30_use_e3_exclude_c3_s30};
wire [3:0] blk6000001_valid_next_use_e0 = (((blk6000001_valid_q & (4'd15 ^ ({{3{1'b0}}, blk6000001_r0_c3_selected} << 2))) << 1) | {{3{1'b0}}, blk6000001_r0_admit});
wire [3:0] pipeline_b1_v4096_g0_read_e0_w4u = pipeline_b1_v4096_g0_q;
wire [2:0] pipeline_b1_v4097_g0_read_e2_w3u = pipeline_b1_v4097_g0_q;
wire [31:0] pipeline_b1_v4098_g0_read_e2_w32s = pipeline_b1_v4098_g0_q;
wire [23:0] pipeline_b1_v4099_g0_read_e1_w24u = pipeline_b1_v4099_g0_q;
wire [31:0] pipeline_b1_v4100_g0_read_e2_w32s = pipeline_b1_v4100_g0_q;
wire [31:0] pipeline_b1_v4101_g0_read_e2_w32s = pipeline_b1_v4101_g0_q;
wire [31:0] pipeline_b1_v4102_g0_read_e2_w32s = pipeline_b1_v4102_g0_q;
wire [31:0] pipeline_b1_v4103_g0_read_e2_w32s = pipeline_b1_v4103_g0_q;
wire pipeline_b1_v4104_g0_read_e1_w1u = pipeline_b1_v4104_g0_q;
wire pipeline_b1_v4105_g0_read_e1_w1u = pipeline_b1_v4105_g0_q;
wire [23:0] pipeline_b1_v4106_g0_read_e1_w24u = pipeline_b1_v4106_g0_q;
wire [31:0] pipeline_b1_v4107_g0_read_e2_w32s = pipeline_b1_v4107_g0_q;
wire [31:0] pipeline_b1_v4108_g0_read_e2_w32s = pipeline_b1_v4108_g0_q;
wire [31:0] pipeline_b1_v4109_g0_read_e2_w32s = pipeline_b1_v4109_g0_q;
wire [31:0] pipeline_b1_v4110_g0_read_e2_w32s = pipeline_b1_v4110_g0_q;
wire [31:0] pipeline_b1_v4111_g0_read_e2_w32s = pipeline_b1_v4111_g0_q;
wire [31:0] pipeline_b1_v4112_g0_read_e2_w32s = pipeline_b1_v4112_g0_q;
wire [31:0] pipeline_b1_v4113_g0_read_e2_w32s = pipeline_b1_v4113_g0_q;
wire [7:0] pipeline_b1_v4114_g0_read_e1_w8s = pipeline_b1_v4114_g0_q;
wire [31:0] pipeline_b1_v4149_g0_read_e1_w32u = pipeline_b1_v4149_g0_q;
wire [30:0] pipeline_b1_v4149_g0_read_e1_w31u = pipeline_b1_v4149_g0_q;
wire [23:0] pipeline_b1_v4149_g0_read_e1_w24u = pipeline_b1_v4149_g0_q;
wire [31:0] pipeline_b1_v4162_g0_read_e2_w32u = pipeline_b1_v4162_g0_q;
wire blk6000001_r0_live_next = (blk6000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
wire stream_capture_b1_c1_p0_take_r0;
wire stream_capture_b1_c1_p0_present = (blk6000001_r0_c1_selected & stream_capture_b1_c1_p0_take_r0);
wire stream_capture_b1_c1_p0_write = (blk6000001_r0_c1_selected | stream_capture_b1_c1_p0_take_r0);
wire input_capture_p0_next_owner = (blk6000001_r0_c0_selected ? 1'd0 : input_capture_p0_owner_q);
wire endpoint0_ready = endpoint0_ready_q;
wire endpoint0_handshake = (stream_pin_endpoint0_peer & endpoint0_ready);
wire stream_capture_b1_c0_p1_take_r0;
wire stream_capture_b1_c0_p1_admission_ready_r0 = (stream_capture_b1_c0_p1_full_r0 | stream_capture_b1_c0_p1_take_r0);
wire input_capture_p1_next_owner = ((blk6000001_r0_preparation_next & (!((stream_capture_b1_c0_p1_full_r0 | stream_capture_b1_c0_p1_take_r0) & (!blk6000001_r0_admit)))) ? 1'd0 : input_capture_p1_owner_q);
wire endpoint1_ready = endpoint1_ready_q;
wire endpoint1_handshake = (stream_pin_endpoint1_peer & endpoint1_ready);
wire [1:0] stream_reserved_p2_next = ((stream_reserved_p2 + {{1{1'b0}}, blk6000001_r0_admit}) - {{1{1'b0}}, blk6000001_r0_c2_selected});
wire [1:0] endpoint2_reserved = stream_reserved_p2;
wire [1:0] stream_reserved_p3_next = ((stream_reserved_p3 + {{1{1'b0}}, blk6000001_r0_admit}) - {{1{1'b0}}, blk6000001_r0_c2_selected});
wire [1:0] endpoint3_reserved = stream_reserved_p3;
wire [1:0] stream_reserved_p4_next = ((stream_reserved_p4 + {{1{1'b0}}, blk6000001_r0_admit}) - {{1{1'b0}}, blk6000001_r0_c2_selected});
wire [1:0] endpoint4_reserved = stream_reserved_p4;
wire [1:0] stream_reserved_p5_next = ((stream_reserved_p5 + {{1{1'b0}}, blk6000001_r0_admit}) - {{1{1'b0}}, blk6000001_r0_c2_selected});
wire [1:0] endpoint5_reserved = stream_reserved_p5;
wire stream_reserved_p6_next = ((stream_reserved_p6 + blk6000001_r0_admit) - blk6000001_r0_c1_selected);
wire endpoint6_reserved = stream_reserved_p6;
wire stream_reserved_p7_next = ((stream_reserved_p7 + blk6000001_r0_admit) - blk6000001_r0_c1_selected);
wire endpoint7_reserved = stream_reserved_p7;
wire [1:0] stream_reserved_p8_next = ((stream_reserved_p8 + {{1{1'b0}}, blk6000001_r0_admit}) - {{1{1'b0}}, blk6000001_r0_c3_selected});
wire [1:0] endpoint8_reserved = stream_reserved_p8;
wire capture_b1_c0_s3_enable_source_issue = blk6000001_commit[0];
wire capture_b1_c0_s3_enable_source_r0_next = capture_b1_c0_s3_enable_source_r0_next_q;
wire capture_b1_c0_s3_row_read_e1_age1_r0 = capture_b1_c0_s3_enable_source_r0_age0_q;
wire capture_b1_c0_s3_row_read_e2_age2_r0 = capture_b1_c0_s3_enable_source_r0_age1_q;
wire capture_b1_c0_s3_enable_source_allocated = (capture_b1_c0_s3_enable_source_issue ? capture_b1_c0_s3_enable_source_r0_next : 1'd0);
wire capture_b1_c0_s6_enable_source_issue = blk6000001_commit[0];
wire capture_b1_c0_s6_enable_source_r0_next = capture_b1_c0_s6_enable_source_r0_next_q;
wire capture_b1_c0_s6_row_read_e2_age2_r0 = capture_b1_c0_s6_enable_source_r0_age1_q;
wire capture_b1_c0_s6_enable_source_allocated = (capture_b1_c0_s6_enable_source_issue ? capture_b1_c0_s6_enable_source_r0_next : 1'd0);
wire [31:0] blk6000001_write_1_0_4149_data = stream_pin_endpoint1_ingress0[31:0];
wire [31:0] blk6000001_write_1_1_4162_data = (stream_capture_b1_c1_p0_take_r0 ? stream_pin_endpoint0_ingress0[31:0] : 32'd0);
// Stationary architectural register homes (one per
// register x invocation context; never per block).

// Producer-qualified local completion-value registers
reg lreg_b6000001_c0_s3_3 [0:1];
reg lreg_b6000001_c0_s6_6 [0:1];
reg [31:0] lreg_b6000001_c0_s9_9;
reg [5:0] lreg_b6000001_c0_s11_11;
reg [7:0] lreg_b6000001_c1_s0_0;
reg lreg_b6000001_c1_s2_2;
reg lreg_b6000001_c1_s5_5;
reg lreg_b6000001_c1_s6_6;
reg lreg_b6000001_c1_s7_7;
reg lreg_b6000001_c1_s14_14;
reg [31:0] lreg_b6000001_c1_s35_35;
// Packed logical bits, high-to-low:
//   [5:0]
reg [5:0] lreg_b6000001_c2_s14_14;
// Packed logical bits, high-to-low:
//   [31:4]
reg [27:0] lreg_b6000001_c2_s16_16;
reg [2:0] lreg_b6000001_c2_s22_22;
reg lreg_b6000001_c2_s32_32;
reg lreg_b6000001_c2_s33_33;
reg lreg_b6000001_c2_s37_37;

assign stream_pin_endpoint0_available = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_handshake = endpoint0_handshake;
assign stream_pin_endpoint0_consume = endpoint0_handshake;
assign stream_pin_endpoint0_drained = 1'd1;
assign stream_pin_endpoint0_valid = stream_pin_endpoint0_peer;
assign stream_pin_endpoint0_ready = endpoint0_ready;
assign stream_pin_endpoint0_field0 = stream_pin_endpoint0_ingress0;
assign stream_pin_endpoint1_available = stream_pin_endpoint1_peer;
assign stream_pin_endpoint1_handshake = endpoint1_handshake;
assign stream_pin_endpoint1_consume = endpoint1_handshake;
assign stream_pin_endpoint1_drained = 1'd1;
assign stream_pin_endpoint1_valid = stream_pin_endpoint1_peer;
assign stream_pin_endpoint1_ready = endpoint1_ready;
assign stream_pin_endpoint1_field0 = stream_pin_endpoint1_ingress0;
assign stream_pin_endpoint2_consume = 1'd0;
assign stream_pin_endpoint2_ready = 1'd0;
assign stream_pin_endpoint2_reserved = endpoint2_reserved;
assign stream_pin_endpoint2_quota = 1'd0;
assign stream_pin_endpoint2_enqueue = blk6000001_r0_c2_selected;
assign stream_pin_endpoint2_release = 2'd0;
assign stream_pin_endpoint2_publication = 1'd1;
assign stream_pin_endpoint2_field0 = direct_out_b6000001_c2_s44_use_e2_exclude_c2_s44;
assign stream_pin_endpoint3_consume = 1'd0;
assign stream_pin_endpoint3_ready = 1'd0;
assign stream_pin_endpoint3_reserved = endpoint3_reserved;
assign stream_pin_endpoint3_quota = 1'd0;
assign stream_pin_endpoint3_enqueue = blk6000001_r0_c2_selected;
assign stream_pin_endpoint3_release = 2'd0;
assign stream_pin_endpoint3_publication = 1'd1;
assign stream_pin_endpoint3_field0 = direct_out_b6000001_c2_s46_use_e2_exclude_c2_s46;
assign stream_pin_endpoint4_consume = 1'd0;
assign stream_pin_endpoint4_ready = 1'd0;
assign stream_pin_endpoint4_reserved = endpoint4_reserved;
assign stream_pin_endpoint4_quota = 1'd0;
assign stream_pin_endpoint4_enqueue = blk6000001_r0_c2_selected;
assign stream_pin_endpoint4_release = 2'd0;
assign stream_pin_endpoint4_publication = 1'd1;
assign stream_pin_endpoint4_field0 = direct_out_b6000001_c2_s48_use_e2_exclude_c2_s48;
assign stream_pin_endpoint5_consume = 1'd0;
assign stream_pin_endpoint5_ready = 1'd0;
assign stream_pin_endpoint5_reserved = endpoint5_reserved;
assign stream_pin_endpoint5_quota = 1'd0;
assign stream_pin_endpoint5_enqueue = blk6000001_r0_c2_selected;
assign stream_pin_endpoint5_release = 2'd0;
assign stream_pin_endpoint5_publication = 1'd1;
assign stream_pin_endpoint5_field0 = direct_out_b6000001_c2_s16_use_e2_exclude_c2_s16;
assign stream_pin_endpoint6_consume = 1'd0;
assign stream_pin_endpoint6_ready = 1'd0;
assign stream_pin_endpoint6_reserved = endpoint6_reserved;
assign stream_pin_endpoint6_quota = 1'd0;
assign stream_pin_endpoint6_enqueue = blk6000001_r0_c1_selected;
assign stream_pin_endpoint6_release = 1'd0;
assign stream_pin_endpoint6_publication = 1'd1;
assign stream_pin_endpoint6_field0 = direct_out_b6000001_c1_s29_use_e1_exclude_c1_s29;
assign stream_pin_endpoint7_consume = 1'd0;
assign stream_pin_endpoint7_ready = 1'd0;
assign stream_pin_endpoint7_reserved = endpoint7_reserved;
assign stream_pin_endpoint7_quota = 1'd0;
assign stream_pin_endpoint7_enqueue = blk6000001_r0_c1_selected;
assign stream_pin_endpoint7_release = 1'd0;
assign stream_pin_endpoint7_publication = 1'd1;
assign stream_pin_endpoint7_field0 = direct_out_b6000001_c1_s33_use_e1_exclude_c1_s33;
assign stream_pin_endpoint8_consume = 1'd0;
assign stream_pin_endpoint8_ready = 1'd0;
assign stream_pin_endpoint8_reserved = endpoint8_reserved;
assign stream_pin_endpoint8_quota = 1'd0;
assign stream_pin_endpoint8_enqueue = blk6000001_r0_c3_selected;
assign stream_pin_endpoint8_release = 2'd0;
assign stream_pin_endpoint8_publication = 1'd1;
assign stream_pin_endpoint8_field0 = direct_out_b6000001_c3_s31_use_e3_exclude_c3_s31;
assign blk6000001_r0_admit = ((blk6000001_r0_live & blk6000001_r0_pending_q) & stream_capture_b1_c0_p1_admission_ready_r0);
assign blk6000001_r0_preparation_next = (blk6000001_r0_live_next & blk6000001_r0_pending_q);
assign direct_out_b6000001_c0_s0_use_e0_exclude_c0_s0 = ({{1{1'b0}}, pipeline_b1_v4096_g0_read_e0_w4u} + 5'd1);
assign direct_out_b6000001_c1_s1_use_e1_exclude_c1_s1 = ($unsigned({{24{(($signed(pipeline_b1_v4114_g0_read_e1_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4114_g0_read_e1_w8s}) == $unsigned(32'd3));
wire direct_out_b6000001_c1_s2_use_e1_exclude_c1_s2 = (!(|{{24{(($signed(pipeline_b1_v4114_g0_read_e1_w8s) < 8'sd0) ? 1'b1 : 1'b0)}}, pipeline_b1_v4114_g0_read_e1_w8s}));
assign direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5 = (!lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e1_age1_r0]);
assign direct_out_b6000001_c1_s6_use_e1_exclude_c1_s6 = (stream_capture_b1_c1_p0_present & direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5);
assign direct_out_b6000001_c1_s8_use_e1_exclude_c1_s8 = (pipeline_b1_v4105_g0_read_e1_w1u | direct_out_b6000001_c1_s7_use_e1_exclude_c1_s7);
assign direct_out_b6000001_c1_s9_use_e1_exclude_c1_s9 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e1_age1_r0] | pipeline_b1_v4104_g0_read_e1_w1u);
assign direct_out_b6000001_c1_s10_use_e1_exclude_c1_s10 = (pipeline_b1_v4149_g0_read_e1_w32u >> 30);
assign direct_out_b6000001_c1_s15_use_e1_exclude_c1_s15 = (pipeline_b1_v4149_g0_read_e1_w31u & 31'd1073741824);
wire [23:0] direct_out_b6000001_c1_s19_use_e1_exclude_c1_s19 = (direct_out_b6000001_c1_s16_use_e1_exclude_c1_s16 ? pipeline_b1_v4106_g0_read_e1_w24u : pipeline_b1_v4149_g0_read_e1_w24u);
wire [23:0] direct_out_b6000001_c1_s20_use_e1_exclude_c1_s20 = (direct_out_b6000001_c1_s14_use_e1_exclude_c1_s14 ? direct_out_b6000001_c1_s19_use_e1_exclude_c1_s19 : pipeline_b1_v4099_g0_read_e1_w24u);
assign direct_out_b6000001_c1_s21_use_e1_exclude_c1_s21 = (pipeline_b1_v4114_g0_read_e1_w8s + {{7{1'b0}}, direct_out_b6000001_c1_s6_use_e1_exclude_c1_s6});
wire [23:0] direct_out_b6000001_c1_s24_use_e1_exclude_c1_s24 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e1_age1_r0] ? 24'd0 : direct_out_b6000001_c1_s19_use_e1_exclude_c1_s19);
assign direct_out_b6000001_c1_s28_use_e1_exclude_c1_s28 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e1_age1_r0] ? 24'd0 : direct_out_b6000001_c1_s20_use_e1_exclude_c1_s20);
assign direct_out_b6000001_c1_s30_use_e1_exclude_c1_s30 = (pipeline_b1_v4149_g0_read_e1_w32u >> 24);
wire [5:0] direct_out_b6000001_c1_s32_use_e1_exclude_c1_s32 = (lreg_b6000001_c0_s11_11 | {{2{1'b0}}, direct_out_b6000001_c1_s31_use_e1_exclude_c1_s31});
assign direct_out_b6000001_c1_s33_use_e1_exclude_c1_s33 = (lreg_b6000001_c0_s9_9 | {{26{1'b0}}, direct_out_b6000001_c1_s32_use_e1_exclude_c1_s32});
wire [31:0] direct_out_b6000001_c1_s35_use_e1_exclude_c1_s35 = (pipeline_b1_v4149_g0_read_e1_w32u & 32'd2147483648);
wire direct_out_b6000001_c2_s1_use_e2_exclude_c2_s1 = (|{{29{1'b0}}, pipeline_b1_v4097_g0_read_e2_w3u});
assign direct_out_b6000001_c2_s2_use_e2_exclude_c2_s2 = (pipeline_b1_v4097_g0_read_e2_w3u - {{2{1'b0}}, direct_out_b6000001_c2_s1_use_e2_exclude_c2_s1});
wire direct_out_b6000001_c2_s3_use_e2_exclude_c2_s3 = ($unsigned({{24{lreg_b6000001_c1_s0_0[7]}}, lreg_b6000001_c1_s0_0}) == $unsigned(32'd1));
wire direct_out_b6000001_c2_s4_use_e2_exclude_c2_s4 = ($unsigned({{24{lreg_b6000001_c1_s0_0[7]}}, lreg_b6000001_c1_s0_0}) == $unsigned(32'd2));
wire direct_out_b6000001_c2_s5_use_e2_exclude_c2_s5 = (lreg_b6000001_c1_s6_6 & lreg_b6000001_c1_s2_2);
wire direct_out_b6000001_c2_s6_use_e2_exclude_c2_s6 = (lreg_b6000001_c1_s6_6 & direct_out_b6000001_c2_s3_use_e2_exclude_c2_s3);
wire direct_out_b6000001_c2_s7_use_e2_exclude_c2_s7 = (lreg_b6000001_c1_s6_6 & direct_out_b6000001_c2_s4_use_e2_exclude_c2_s4);
wire [31:0] direct_out_b6000001_c2_s8_use_e2_exclude_c2_s8 = (direct_out_b6000001_c2_s5_use_e2_exclude_c2_s5 ? pipeline_b1_v4162_g0_read_e2_w32u : pipeline_b1_v4113_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s9_use_e2_exclude_c2_s9 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s8_use_e2_exclude_c2_s8);
wire [31:0] direct_out_b6000001_c2_s10_use_e2_exclude_c2_s10 = (lreg_b6000001_c1_s7_7 ? direct_out_b6000001_c2_s9_use_e2_exclude_c2_s9 : pipeline_b1_v4110_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s11_use_e2_exclude_c2_s11 = (lreg_b6000001_c1_s7_7 ? pipeline_b1_v4162_g0_read_e2_w32u : pipeline_b1_v4107_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s12_use_e2_exclude_c2_s12 = (lreg_b6000001_c1_s14_14 ? direct_out_b6000001_c2_s10_use_e2_exclude_c2_s10 : pipeline_b1_v4103_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s13_use_e2_exclude_c2_s13 = (lreg_b6000001_c1_s14_14 ? direct_out_b6000001_c2_s11_use_e2_exclude_c2_s11 : pipeline_b1_v4100_g0_read_e2_w32s);
assign direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s12_use_e2_exclude_c2_s12);
assign direct_out_b6000001_c2_s16_use_e2_exclude_c2_s16 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s13_use_e2_exclude_c2_s13);
wire direct_out_b6000001_c2_s17_use_e2_exclude_c2_s17 = ($unsigned(direct_out_b6000001_c2_s16_use_e2_exclude_c2_s16) != $unsigned(pipeline_b1_v4098_g0_read_e2_w32s));
wire direct_out_b6000001_c2_s20_use_e2_exclude_c2_s20 = (lreg_b6000001_c1_s5_5 & direct_out_b6000001_c2_s17_use_e2_exclude_c2_s17);
wire [2:0] direct_out_b6000001_c2_s21_use_e2_exclude_c2_s21 = (direct_out_b6000001_c2_s20_use_e2_exclude_c2_s20 ? direct_out_b6000001_c2_s19_use_e2_exclude_c2_s19 : pipeline_b1_v4097_g0_read_e2_w3u);
wire [2:0] direct_out_b6000001_c2_s22_use_e2_exclude_c2_s22 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 3'd0 : direct_out_b6000001_c2_s21_use_e2_exclude_c2_s21);
wire [31:0] direct_out_b6000001_c2_s23_use_e2_exclude_c2_s23 = (direct_out_b6000001_c2_s6_use_e2_exclude_c2_s6 ? pipeline_b1_v4162_g0_read_e2_w32u : pipeline_b1_v4112_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s24_use_e2_exclude_c2_s24 = (direct_out_b6000001_c2_s7_use_e2_exclude_c2_s7 ? pipeline_b1_v4162_g0_read_e2_w32u : pipeline_b1_v4111_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s27_use_e2_exclude_c2_s27 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s23_use_e2_exclude_c2_s23);
wire [31:0] direct_out_b6000001_c2_s28_use_e2_exclude_c2_s28 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s24_use_e2_exclude_c2_s24);
wire [31:0] direct_out_b6000001_c2_s30_use_e2_exclude_c2_s30 = (lreg_b6000001_c1_s7_7 ? direct_out_b6000001_c2_s27_use_e2_exclude_c2_s27 : pipeline_b1_v4109_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s31_use_e2_exclude_c2_s31 = (lreg_b6000001_c1_s7_7 ? direct_out_b6000001_c2_s28_use_e2_exclude_c2_s28 : pipeline_b1_v4108_g0_read_e2_w32s);
wire direct_out_b6000001_c2_s32_use_e2_exclude_c2_s32 = (lreg_b6000001_c1_s5_5 & direct_out_b6000001_c2_s29_use_e2_exclude_c2_s29);
wire [31:0] direct_out_b6000001_c2_s34_use_e2_exclude_c2_s34 = (lreg_b6000001_c1_s14_14 ? direct_out_b6000001_c2_s30_use_e2_exclude_c2_s30 : pipeline_b1_v4102_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s35_use_e2_exclude_c2_s35 = (lreg_b6000001_c1_s14_14 ? direct_out_b6000001_c2_s31_use_e2_exclude_c2_s31 : pipeline_b1_v4101_g0_read_e2_w32s);
wire [31:0] direct_out_b6000001_c2_s36_use_e2_exclude_c2_s36 = (direct_out_b6000001_c2_s20_use_e2_exclude_c2_s20 ? direct_out_b6000001_c2_s13_use_e2_exclude_c2_s13 : pipeline_b1_v4098_g0_read_e2_w32s);
wire direct_out_b6000001_c2_s37_use_e2_exclude_c2_s37 = (lreg_b6000001_c0_s6_6[capture_b1_c0_s6_row_read_e2_age2_r0] & direct_out_b6000001_c2_s32_use_e2_exclude_c2_s32);
wire [31:0] direct_out_b6000001_c2_s38_use_e2_exclude_c2_s38 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s10_use_e2_exclude_c2_s10);
wire [31:0] direct_out_b6000001_c2_s39_use_e2_exclude_c2_s39 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s30_use_e2_exclude_c2_s30);
wire [31:0] direct_out_b6000001_c2_s40_use_e2_exclude_c2_s40 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s31_use_e2_exclude_c2_s31);
wire [31:0] direct_out_b6000001_c2_s41_use_e2_exclude_c2_s41 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s11_use_e2_exclude_c2_s11);
wire [31:0] direct_out_b6000001_c2_s42_use_e2_exclude_c2_s42 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s36_use_e2_exclude_c2_s36);
assign direct_out_b6000001_c2_s44_use_e2_exclude_c2_s44 = ({{1{1'b0}}, direct_out_b6000001_c2_s43_use_e2_exclude_c2_s43} | lreg_b6000001_c1_s35_35);
assign direct_out_b6000001_c2_s46_use_e2_exclude_c2_s46 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s34_use_e2_exclude_c2_s34);
assign direct_out_b6000001_c2_s48_use_e2_exclude_c2_s48 = (lreg_b6000001_c0_s3_3[capture_b1_c0_s3_row_read_e2_age2_r0] ? 32'd0 : direct_out_b6000001_c2_s35_use_e2_exclude_c2_s35);
assign direct_out_b6000001_c3_s0_use_e3_exclude_c3_s0 = lreg_b6000001_c2_s14_14[3:0];
assign direct_out_b6000001_c3_s2_use_e3_exclude_c3_s2 = ({lreg_b6000001_c2_s16_16, {4{1'b0}}} >> 4);
assign direct_out_b6000001_c3_s8_use_e3_exclude_c3_s8 = lreg_b6000001_c2_s22_22;
assign direct_out_b6000001_c3_s9_use_e3_exclude_c3_s9 = ({lreg_b6000001_c2_s14_14[4], {4{1'b0}}} & 5'd16);
assign direct_out_b6000001_c3_s13_use_e3_exclude_c3_s13 = ({lreg_b6000001_c2_s14_14[5], {5{1'b0}}} & 6'd32);
assign direct_out_b6000001_c3_s21_use_e3_exclude_c3_s21 = lreg_b6000001_c2_s14_14[2:0];
wire [3:0] direct_out_b6000001_c3_s24_use_e3_exclude_c3_s24 = (lreg_b6000001_c2_s33_33 ? {{3{1'b0}}, direct_out_b6000001_c3_s4_use_e3_exclude_c3_s4} : direct_out_b6000001_c3_s22_use_e3_exclude_c3_s22);
assign direct_out_b6000001_c3_s25_use_e3_exclude_c3_s25 = (lreg_b6000001_c2_s33_33 ? {{4{1'b0}}, direct_out_b6000001_c3_s5_use_e3_exclude_c3_s5} : direct_out_b6000001_c3_s23_use_e3_exclude_c3_s23);
assign direct_out_b6000001_c3_s28_use_e3_exclude_c3_s28 = (lreg_b6000001_c2_s32_32 ? direct_out_b6000001_c3_s24_use_e3_exclude_c3_s24 : 4'd0);
assign direct_out_b6000001_c3_s29_use_e3_exclude_c3_s29 = (lreg_b6000001_c2_s37_37 ? direct_out_b6000001_c3_s27_use_e3_exclude_c3_s27 : 10'd0);
assign stream_capture_b1_c1_p0_take_r0 = (endpoint0_handshake & (!input_capture_p0_owner_q));
assign stream_capture_b1_c0_p1_take_r0 = (endpoint1_handshake & (!input_capture_p1_owner_q));
always @(posedge clk) begin
    if (!rst_n) blk6000001_admission_first_q <= 1'd1;
    else blk6000001_admission_first_q <= (blk6000001_r0_admit ? 1'd0 : blk6000001_admission_first_q);
    if (!rst_n) blk6000001_token_first_s0 <= 1'd0;
    else blk6000001_token_first_s0 <= blk6000001_admission_first;
    if (!rst_n) blk6000001_token_first_s1 <= 1'd0;
    else blk6000001_token_first_s1 <= blk6000001_token_first_s0;
    if (!rst_n) blk6000001_token_first_s2 <= 1'd0;
    else blk6000001_token_first_s2 <= blk6000001_token_first_s1;
    if (!rst_n) blk6000001_token_first_s3 <= 1'd0;
    else blk6000001_token_first_s3 <= blk6000001_token_first_s2;
    if (!rst_n) blk6000001_token_last_token_s0 <= 1'd0;
    else blk6000001_token_last_token_s0 <= 1'd0;
    if (!rst_n) blk6000001_token_last_token_s1 <= 1'd0;
    else blk6000001_token_last_token_s1 <= blk6000001_token_last_token_s0;
    if (!rst_n) blk6000001_token_last_token_s2 <= 1'd0;
    else blk6000001_token_last_token_s2 <= blk6000001_token_last_token_s1;
    if (!rst_n) blk6000001_token_last_token_s3 <= 1'd0;
    else blk6000001_token_last_token_s3 <= blk6000001_token_last_token_s2;
    if (!rst_n) blk6000001_r0_pending_q <= 1'd1;
    else blk6000001_r0_pending_q <= (1'd0 ? 1'd1 : blk6000001_r0_pending_q);
    if (!rst_n) launch_seen_q <= 1'd0;
    else launch_seen_q <= (launch_seen_q | control_pin_launch_level);
    if (!rst_n) blk6000001_r0_token_q <= 1'd0;
    else blk6000001_r0_token_q <= (blk6000001_r0_token_q | (control_pin_launch_level & (!launch_seen_q)));
    if (!rst_n) blk6000001_valid_q <= 4'd0;
    else blk6000001_valid_q <= blk6000001_valid_next_use_e0;
    if (!rst_n) input_capture_p0_owner_q <= 1'd0;
    else input_capture_p0_owner_q <= input_capture_p0_next_owner;
    if (!rst_n) endpoint0_ready_q <= 1'd0;
    else endpoint0_ready_q <= blk6000001_r0_c0_selected;
    if (!rst_n) stream_capture_b1_c0_p1_full_r0 <= 1'd0;
    else stream_capture_b1_c0_p1_full_r0 <= ((stream_capture_b1_c0_p1_full_r0 | stream_capture_b1_c0_p1_take_r0) & (!blk6000001_r0_admit));
    if (!rst_n) input_capture_p1_owner_q <= 1'd0;
    else input_capture_p1_owner_q <= input_capture_p1_next_owner;
    if (!rst_n) endpoint1_ready_q <= 1'd0;
    else endpoint1_ready_q <= (blk6000001_r0_preparation_next & (!((stream_capture_b1_c0_p1_full_r0 | stream_capture_b1_c0_p1_take_r0) & (!blk6000001_r0_admit))));
    if (!rst_n) stream_reserved_p2 <= 2'd0;
    else stream_reserved_p2 <= stream_reserved_p2_next;
    if (!rst_n) stream_reserved_p3 <= 2'd0;
    else stream_reserved_p3 <= stream_reserved_p3_next;
    if (!rst_n) stream_reserved_p4 <= 2'd0;
    else stream_reserved_p4 <= stream_reserved_p4_next;
    if (!rst_n) stream_reserved_p5 <= 2'd0;
    else stream_reserved_p5 <= stream_reserved_p5_next;
    if (!rst_n) stream_reserved_p6 <= 1'd0;
    else stream_reserved_p6 <= stream_reserved_p6_next;
    if (!rst_n) stream_reserved_p7 <= 1'd0;
    else stream_reserved_p7 <= stream_reserved_p7_next;
    if (!rst_n) stream_reserved_p8 <= 2'd0;
    else stream_reserved_p8 <= stream_reserved_p8_next;
    if (!rst_n) capture_b1_c0_s3_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c0_s3_enable_source_r0_next_q <= (capture_b1_c0_s3_enable_source_issue ? (($unsigned(capture_b1_c0_s3_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c0_s3_enable_source_r0_next_q + 1'd1)) : capture_b1_c0_s3_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c0_s3_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c0_s3_enable_source_r0_age0_q <= capture_b1_c0_s3_enable_source_r0_next;
    if (!rst_n) capture_b1_c0_s3_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c0_s3_enable_source_r0_age1_q <= capture_b1_c0_s3_enable_source_r0_age0_q;
    if (!rst_n) capture_b1_c0_s6_enable_source_r0_next_q <= 1'd0;
    else capture_b1_c0_s6_enable_source_r0_next_q <= (capture_b1_c0_s6_enable_source_issue ? (($unsigned(capture_b1_c0_s6_enable_source_r0_next_q) == $unsigned(1'd1)) ? 1'd0 : (capture_b1_c0_s6_enable_source_r0_next_q + 1'd1)) : capture_b1_c0_s6_enable_source_r0_next_q);
    if (!rst_n) capture_b1_c0_s6_enable_source_r0_age0_q <= 1'd0;
    else capture_b1_c0_s6_enable_source_r0_age0_q <= capture_b1_c0_s6_enable_source_r0_next;
    if (!rst_n) capture_b1_c0_s6_enable_source_r0_age1_q <= 1'd0;
    else capture_b1_c0_s6_enable_source_r0_age1_q <= capture_b1_c0_s6_enable_source_r0_age0_q;
    if (!rst_n) pipeline_b1_v4096_g0_q <= 4'd0;
    else pipeline_b1_v4096_g0_q <= (blk6000001_r0_c0_selected ? direct_out_b6000001_c0_s4_use_e0_exclude_c0_s4 : pipeline_b1_v4096_g0_q);
    if (!rst_n) pipeline_b1_v4097_g0_q <= 3'd0;
    else pipeline_b1_v4097_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s22_use_e2_exclude_c2_s22 : pipeline_b1_v4097_g0_q);
    if (!rst_n) pipeline_b1_v4098_g0_q <= 32'd0;
    else pipeline_b1_v4098_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s42_use_e2_exclude_c2_s42 : pipeline_b1_v4098_g0_q);
    if (!rst_n) pipeline_b1_v4099_g0_q <= 24'd0;
    else pipeline_b1_v4099_g0_q <= (blk6000001_r0_c1_selected ? direct_out_b6000001_c1_s28_use_e1_exclude_c1_s28 : pipeline_b1_v4099_g0_q);
    if (!rst_n) pipeline_b1_v4100_g0_q <= 32'd0;
    else pipeline_b1_v4100_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s16_use_e2_exclude_c2_s16 : pipeline_b1_v4100_g0_q);
    if (!rst_n) pipeline_b1_v4101_g0_q <= 32'd0;
    else pipeline_b1_v4101_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s48_use_e2_exclude_c2_s48 : pipeline_b1_v4101_g0_q);
    if (!rst_n) pipeline_b1_v4102_g0_q <= 32'd0;
    else pipeline_b1_v4102_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s46_use_e2_exclude_c2_s46 : pipeline_b1_v4102_g0_q);
    if (!rst_n) pipeline_b1_v4103_g0_q <= 32'd0;
    else pipeline_b1_v4103_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14 : pipeline_b1_v4103_g0_q);
    if (!rst_n) pipeline_b1_v4104_g0_q <= 1'd0;
    else pipeline_b1_v4104_g0_q <= (blk6000001_r0_c1_selected ? direct_out_b6000001_c1_s26_use_e1_exclude_c1_s26 : pipeline_b1_v4104_g0_q);
    if (!rst_n) pipeline_b1_v4105_g0_q <= 1'd0;
    else pipeline_b1_v4105_g0_q <= (blk6000001_r0_c1_selected ? direct_out_b6000001_c1_s25_use_e1_exclude_c1_s25 : pipeline_b1_v4105_g0_q);
    if (!rst_n) pipeline_b1_v4106_g0_q <= 24'd0;
    else pipeline_b1_v4106_g0_q <= (blk6000001_r0_c1_selected ? direct_out_b6000001_c1_s24_use_e1_exclude_c1_s24 : pipeline_b1_v4106_g0_q);
    if (!rst_n) pipeline_b1_v4107_g0_q <= 32'd0;
    else pipeline_b1_v4107_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s41_use_e2_exclude_c2_s41 : pipeline_b1_v4107_g0_q);
    if (!rst_n) pipeline_b1_v4108_g0_q <= 32'd0;
    else pipeline_b1_v4108_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s40_use_e2_exclude_c2_s40 : pipeline_b1_v4108_g0_q);
    if (!rst_n) pipeline_b1_v4109_g0_q <= 32'd0;
    else pipeline_b1_v4109_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s39_use_e2_exclude_c2_s39 : pipeline_b1_v4109_g0_q);
    if (!rst_n) pipeline_b1_v4110_g0_q <= 32'd0;
    else pipeline_b1_v4110_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s38_use_e2_exclude_c2_s38 : pipeline_b1_v4110_g0_q);
    if (!rst_n) pipeline_b1_v4111_g0_q <= 32'd0;
    else pipeline_b1_v4111_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s28_use_e2_exclude_c2_s28 : pipeline_b1_v4111_g0_q);
    if (!rst_n) pipeline_b1_v4112_g0_q <= 32'd0;
    else pipeline_b1_v4112_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s27_use_e2_exclude_c2_s27 : pipeline_b1_v4112_g0_q);
    if (!rst_n) pipeline_b1_v4113_g0_q <= 32'd0;
    else pipeline_b1_v4113_g0_q <= (blk6000001_r0_c2_selected ? direct_out_b6000001_c2_s9_use_e2_exclude_c2_s9 : pipeline_b1_v4113_g0_q);
    if (!rst_n) pipeline_b1_v4114_g0_q <= 8'd0;
    else pipeline_b1_v4114_g0_q <= (blk6000001_r0_c1_selected ? direct_out_b6000001_c1_s27_use_e1_exclude_c1_s27 : pipeline_b1_v4114_g0_q);
    pipeline_b1_v4149_g0_q <= (stream_capture_b1_c0_p1_take_r0 ? blk6000001_write_1_0_4149_data : pipeline_b1_v4149_g0_q);
    pipeline_b1_v4162_g0_q <= (stream_capture_b1_c1_p0_write ? blk6000001_write_1_1_4162_data : pipeline_b1_v4162_g0_q);
end

`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk6000001_commit[0])) begin
    if (siderix_input_1 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_1, $signed(in_param_1), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_1, $signed(in_param_1), siderix_clock);
end
`endif
`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk6000001_commit[0])) begin
    if (siderix_input_2 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_2, $unsigned(in_param_2), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_2, $unsigned(in_param_2), siderix_clock);
end
`endif
`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk6000001_commit[0])) begin
    if (siderix_input_0 == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_0, $signed(in_param_0), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_input_0, $signed(in_param_0), siderix_clock);
end
`endif
`ifdef SIDERIX_OBSERVE
always @(posedge clk) if (siderix_observe && rst_n && (blk6000001_commit[1])) begin
    if (siderix_stream_stat_in == "") $fatal(1, "live input lost its replay origin");
    $display("INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_stream_stat_in, $unsigned(stream_capture_b1_c1_p0_present), siderix_clock);
    if (siderix_transcript != 0) $fdisplay(siderix_transcript, "INPUT_READ process=%s input=%s value=%0d cycle=%0d", siderix_process, siderix_stream_stat_in, $unsigned(stream_capture_b1_c1_p0_present), siderix_clock);
end
`endif
// Architectural write networks (one-hot per context row)

// Local completion-value write enables
wire [5:0] lreg_b6000001_c2_s14_14_wd = direct_out_b6000001_c2_s14_use_e2_exclude_c2_s14[5:0];
wire [27:0] lreg_b6000001_c2_s16_16_wd = direct_out_b6000001_c2_s16_use_e2_exclude_c2_s16[31:4];

always @(posedge clk) begin
    if (!rst_n) begin
    end else begin
        if (blk6000001_r0_live) begin
        end
    end
end

always @(posedge clk) begin
    if (capture_b1_c0_s3_enable_source_issue) lreg_b6000001_c0_s3_3[capture_b1_c0_s3_enable_source_allocated] <= direct_out_b6000001_c0_s3_use_e0_exclude_c0_s3;
    if (capture_b1_c0_s6_enable_source_issue) lreg_b6000001_c0_s6_6[capture_b1_c0_s6_enable_source_allocated] <= direct_out_b6000001_c0_s6_use_e0_exclude_c0_s6;
    lreg_b6000001_c0_s9_9 <= direct_out_b6000001_c0_s9_use_e0_exclude_c0_s9;
    lreg_b6000001_c0_s11_11 <= direct_out_b6000001_c0_s11_use_e0_exclude_c0_s11;
    lreg_b6000001_c1_s0_0 <= pipeline_b1_v4114_g0_read_e1_w8s;
    lreg_b6000001_c1_s2_2 <= direct_out_b6000001_c1_s2_use_e1_exclude_c1_s2;
    lreg_b6000001_c1_s5_5 <= direct_out_b6000001_c1_s5_use_e1_exclude_c1_s5;
    lreg_b6000001_c1_s6_6 <= direct_out_b6000001_c1_s6_use_e1_exclude_c1_s6;
    lreg_b6000001_c1_s7_7 <= direct_out_b6000001_c1_s7_use_e1_exclude_c1_s7;
    lreg_b6000001_c1_s14_14 <= direct_out_b6000001_c1_s14_use_e1_exclude_c1_s14;
    lreg_b6000001_c1_s35_35 <= direct_out_b6000001_c1_s35_use_e1_exclude_c1_s35;
    lreg_b6000001_c2_s14_14 <= lreg_b6000001_c2_s14_14_wd;
    lreg_b6000001_c2_s16_16 <= lreg_b6000001_c2_s16_16_wd;
    lreg_b6000001_c2_s22_22 <= direct_out_b6000001_c2_s22_use_e2_exclude_c2_s22;
    lreg_b6000001_c2_s32_32 <= direct_out_b6000001_c2_s32_use_e2_exclude_c2_s32;
    lreg_b6000001_c2_s33_33 <= direct_out_b6000001_c2_s33_use_e2_exclude_c2_s33;
    lreg_b6000001_c2_s37_37 <= direct_out_b6000001_c2_s37_use_e2_exclude_c2_s37;
end

endmodule

module sgames_video (
    input clk,
    input rst_n,
    input [31:0] in_param_0,
    input [31:0] in_param_1,
    input [3:0] in_param_2,
    input [3:0] in_param_3,
    input [31:0] ppu_in_tdata,
    input ppu_in_tvalid,
    output ppu_in_tready,
    input [31:0] stat_in_tdata,
    input stat_in_tvalid,
    output stat_in_tready,
    output [31:0] tick_out_tdata,
    output tick_out_tvalid,
    output [31:0] tmds_out_tdata,
    output tmds_out_tvalid,
    output [31:0] stat0_out_tdata,
    output stat0_out_tvalid,
    output [31:0] stat1_out_tdata,
    output stat1_out_tvalid,
    output [31:0] stat2_out_tdata,
    output stat2_out_tvalid,
    output [31:0] stat3_out_tdata,
    output stat3_out_tvalid,
    output [31:0] perf_out_tdata,
    output perf_out_tvalid,
    output [31:0] board_io_out_tdata,
    output board_io_out_tvalid,
    output [31:0] leds_out_tdata,
    output leds_out_tvalid
);
    `ifdef SIDERIX_OBSERVE
    wire siderix_observe;
    wire [64:0] siderix_clock;
    wire [31:0] siderix_transcript;
    string siderix_process;
    function automatic string siderix_channel_origin(input string root, input string owner);
        if (owner == "-") return root;
        return {root, owner.substr(1, owner.len() - 1)};
    endfunction
    string siderix_input_0;
    string siderix_input_1;
    string siderix_input_2;
    string siderix_input_3;
    `endif
    `ifdef SIDERIX_OBSERVE
    string siderix_stream_ppu_in;
    string siderix_stream_stat_in;
    string siderix_stream_tick_out;
    string siderix_stream_tmds_out;
    string siderix_stream_stat0_out;
    string siderix_stream_stat1_out;
    string siderix_stream_stat2_out;
    string siderix_stream_stat3_out;
    string siderix_stream_perf_out;
    string siderix_stream_board_io_out;
    string siderix_stream_leds_out;
    `endif
    wire [31:0] ppu_in_transfer = ppu_in_tdata[31:0];
    wire [31:0] stat_in_transfer = stat_in_tdata[31:0];
    wire [31:0] tick_out_transfer;
    assign tick_out_tdata = tick_out_transfer[31:0];
    wire [31:0] tmds_out_transfer;
    assign tmds_out_tdata = tmds_out_transfer[31:0];
    wire [31:0] stat0_out_transfer;
    assign stat0_out_tdata = stat0_out_transfer[31:0];
    wire [31:0] stat1_out_transfer;
    assign stat1_out_tdata = stat1_out_transfer[31:0];
    wire [31:0] stat2_out_transfer;
    assign stat2_out_tdata = stat2_out_transfer[31:0];
    wire [31:0] stat3_out_transfer;
    assign stat3_out_tdata = stat3_out_transfer[31:0];
    wire [31:0] perf_out_transfer;
    assign perf_out_tdata = perf_out_transfer[31:0];
    wire [31:0] board_io_out_transfer;
    assign board_io_out_tdata = board_io_out_transfer[31:0];
    wire [31:0] leds_out_transfer;
    assign leds_out_tdata = leds_out_transfer[31:0];
    wire [0:0] ret_q;
    (* DONT_TOUCH = "TRUE" *)
    reg service0_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service1_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service2_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service3_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service4_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service5_launch_q = 1'd0;
    (* DONT_TOUCH = "TRUE" *)
    reg service6_launch_q = 1'd0;
    wire reset_ready;
    wire running_q;
    wire done_q;
    wire accept_start;
    wire service0_active;
    wire service1_active;
    wire service2_active;
    wire service3_active;
    wire service4_active;
    wire service5_active;
    wire service6_active;
    wire endpoint0_ready;
    wire endpoint1_ready;
    wire endpoint_i4294967295_p2_c0_valid;
    wire endpoint_i4294967295_p2_c0_available;
    wire endpoint_i4294967295_p2_c0_handshake;
    wire endpoint_i4294967295_p2_c0_enqueue;
    wire endpoint_i4294967295_p2_c0_drained;
    wire [31:0] endpoint_i4294967295_p2_c0_enqueue_field0;
    wire endpoint_i4294967295_p3_c0_valid;
    wire endpoint_i4294967295_p3_c0_available;
    wire endpoint_i4294967295_p3_c0_handshake;
    wire endpoint_i4294967295_p3_c0_enqueue;
    wire endpoint_i4294967295_p3_c0_drained;
    wire [31:0] endpoint_i4294967295_p3_c0_enqueue_field0;
    wire endpoint_i4294967295_p4_c0_valid;
    wire endpoint_i4294967295_p4_c0_available;
    wire endpoint_i4294967295_p4_c0_handshake;
    wire endpoint_i4294967295_p4_c0_enqueue;
    wire endpoint_i4294967295_p4_c0_drained;
    wire [31:0] endpoint_i4294967295_p4_c0_enqueue_field0;
    wire endpoint_i4294967295_p5_c0_valid;
    wire endpoint_i4294967295_p5_c0_available;
    wire endpoint_i4294967295_p5_c0_handshake;
    wire endpoint_i4294967295_p5_c0_enqueue;
    wire endpoint_i4294967295_p5_c0_drained;
    wire [31:0] endpoint_i4294967295_p5_c0_enqueue_field0;
    wire endpoint_i4294967295_p6_c0_valid;
    wire endpoint_i4294967295_p6_c0_available;
    wire endpoint_i4294967295_p6_c0_handshake;
    wire endpoint_i4294967295_p6_c0_enqueue;
    wire endpoint_i4294967295_p6_c0_drained;
    wire [31:0] endpoint_i4294967295_p6_c0_enqueue_field0;
    wire endpoint_i4294967295_p7_c0_valid;
    wire endpoint_i4294967295_p7_c0_available;
    wire endpoint_i4294967295_p7_c0_handshake;
    wire endpoint_i4294967295_p7_c0_enqueue;
    wire endpoint_i4294967295_p7_c0_drained;
    wire [31:0] endpoint_i4294967295_p7_c0_enqueue_field0;
    wire endpoint_i4294967295_p8_c0_valid;
    wire endpoint_i4294967295_p8_c0_available;
    wire endpoint_i4294967295_p8_c0_handshake;
    wire endpoint_i4294967295_p8_c0_enqueue;
    wire endpoint_i4294967295_p8_c0_drained;
    wire [31:0] endpoint_i4294967295_p8_c0_enqueue_field0;
    wire endpoint_i4294967295_p9_c0_valid;
    wire endpoint_i4294967295_p9_c0_available;
    wire endpoint_i4294967295_p9_c0_handshake;
    wire endpoint_i4294967295_p9_c0_enqueue;
    wire endpoint_i4294967295_p9_c0_drained;
    wire [31:0] endpoint_i4294967295_p9_c0_enqueue_field0;
    wire endpoint_i4294967295_p10_c0_valid;
    wire endpoint_i4294967295_p10_c0_available;
    wire endpoint_i4294967295_p10_c0_handshake;
    wire endpoint_i4294967295_p10_c0_enqueue;
    wire endpoint_i4294967295_p10_c0_drained;
    wire [31:0] endpoint_i4294967295_p10_c0_enqueue_field0;
    wire [31:0] endpoint_i4294967295_p2_c0_field0;
    wire endpoint_i4294967295_p2_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint13_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p2_c0_enqueue),
        .pop(endpoint_i4294967295_p2_c0_handshake),
        .din({endpoint_i4294967295_p2_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p2_c0_field0}),
        .occupancy(endpoint_i4294967295_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p2_c0_enqueue && !endpoint_i4294967295_p2_c0_handshake && endpoint_i4294967295_p2_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p2_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p3_c0_field0;
    wire endpoint_i4294967295_p3_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint14_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p3_c0_enqueue),
        .pop(endpoint_i4294967295_p3_c0_handshake),
        .din({endpoint_i4294967295_p3_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p3_c0_field0}),
        .occupancy(endpoint_i4294967295_p3_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p3_c0_enqueue && !endpoint_i4294967295_p3_c0_handshake && endpoint_i4294967295_p3_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p3_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p4_c0_field0;
    wire endpoint_i4294967295_p4_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint15_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p4_c0_enqueue),
        .pop(endpoint_i4294967295_p4_c0_handshake),
        .din({endpoint_i4294967295_p4_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p4_c0_field0}),
        .occupancy(endpoint_i4294967295_p4_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p4_c0_enqueue && !endpoint_i4294967295_p4_c0_handshake && endpoint_i4294967295_p4_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p4_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p5_c0_field0;
    wire endpoint_i4294967295_p5_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint16_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p5_c0_enqueue),
        .pop(endpoint_i4294967295_p5_c0_handshake),
        .din({endpoint_i4294967295_p5_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p5_c0_field0}),
        .occupancy(endpoint_i4294967295_p5_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p5_c0_enqueue && !endpoint_i4294967295_p5_c0_handshake && endpoint_i4294967295_p5_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p5_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p6_c0_field0;
    wire endpoint_i4294967295_p6_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint17_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p6_c0_enqueue),
        .pop(endpoint_i4294967295_p6_c0_handshake),
        .din({endpoint_i4294967295_p6_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p6_c0_field0}),
        .occupancy(endpoint_i4294967295_p6_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p6_c0_enqueue && !endpoint_i4294967295_p6_c0_handshake && endpoint_i4294967295_p6_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p6_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p7_c0_field0;
    wire endpoint_i4294967295_p7_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint18_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p7_c0_enqueue),
        .pop(endpoint_i4294967295_p7_c0_handshake),
        .din({endpoint_i4294967295_p7_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p7_c0_field0}),
        .occupancy(endpoint_i4294967295_p7_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p7_c0_enqueue && !endpoint_i4294967295_p7_c0_handshake && endpoint_i4294967295_p7_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p7_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p8_c0_field0;
    wire endpoint_i4294967295_p8_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint19_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p8_c0_enqueue),
        .pop(endpoint_i4294967295_p8_c0_handshake),
        .din({endpoint_i4294967295_p8_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p8_c0_field0}),
        .occupancy(endpoint_i4294967295_p8_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p8_c0_enqueue && !endpoint_i4294967295_p8_c0_handshake && endpoint_i4294967295_p8_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p8_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p9_c0_field0;
    wire endpoint_i4294967295_p9_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint20_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p9_c0_enqueue),
        .pop(endpoint_i4294967295_p9_c0_handshake),
        .din({endpoint_i4294967295_p9_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p9_c0_field0}),
        .occupancy(endpoint_i4294967295_p9_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p9_c0_enqueue && !endpoint_i4294967295_p9_c0_handshake && endpoint_i4294967295_p9_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p9_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i4294967295_p10_c0_field0;
    wire endpoint_i4294967295_p10_c0_occupancy;
    sgames_video__siderix_fifo #(
        .DATA_W(32),
        .DEPTH(1),
        .SHOW_AHEAD(1),
        .STORAGE_STYLE("registers")
    ) endpoint21_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4294967295_p10_c0_enqueue),
        .pop(endpoint_i4294967295_p10_c0_handshake),
        .din({endpoint_i4294967295_p10_c0_enqueue_field0}),
        .dout({endpoint_i4294967295_p10_c0_field0}),
        .occupancy(endpoint_i4294967295_p10_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4294967295_p10_c0_enqueue && !endpoint_i4294967295_p10_c0_handshake && endpoint_i4294967295_p10_c0_occupancy >= 1) $fatal(1, "endpoint endpoint_i4294967295_p10_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint0_ingress0 = ppu_in_transfer[31:0];
    assign ppu_in_tready = endpoint0_ready;
    wire [31:0] endpoint1_ingress0 = stat_in_transfer[31:0];
    assign stat_in_tready = endpoint1_ready;
    assign tick_out_tvalid = endpoint_i4294967295_p2_c0_valid;
    assign tick_out_transfer = endpoint_i4294967295_p2_c0_field0[31:0];
    assign tmds_out_tvalid = endpoint_i4294967295_p3_c0_valid;
    assign tmds_out_transfer = endpoint_i4294967295_p3_c0_field0[31:0];
    assign stat0_out_tvalid = endpoint_i4294967295_p4_c0_valid;
    assign stat0_out_transfer = endpoint_i4294967295_p4_c0_field0[31:0];
    assign stat1_out_tvalid = endpoint_i4294967295_p5_c0_valid;
    assign stat1_out_transfer = endpoint_i4294967295_p5_c0_field0[31:0];
    assign stat2_out_tvalid = endpoint_i4294967295_p6_c0_valid;
    assign stat2_out_transfer = endpoint_i4294967295_p6_c0_field0[31:0];
    assign stat3_out_tvalid = endpoint_i4294967295_p7_c0_valid;
    assign stat3_out_transfer = endpoint_i4294967295_p7_c0_field0[31:0];
    assign perf_out_tvalid = endpoint_i4294967295_p8_c0_valid;
    assign perf_out_transfer = endpoint_i4294967295_p8_c0_field0[31:0];
    assign board_io_out_tvalid = endpoint_i4294967295_p9_c0_valid;
    assign board_io_out_transfer = endpoint_i4294967295_p9_c0_field0[31:0];
    assign leds_out_tvalid = endpoint_i4294967295_p10_c0_valid;
    assign leds_out_transfer = endpoint_i4294967295_p10_c0_field0[31:0];
    wire [1:0] endpoint_i0_p1_c0_producer_reserved;
    wire endpoint_i0_p1_c0_producer_quota;
    wire endpoint_i0_p1_c0_producer_enqueue;
    wire [31:0] endpoint_i0_p1_c0_producer_field0;
    wire [31:0] endpoint_i0_p1_c0_producer_field1;
    wire [31:0] endpoint_i0_p1_c0_producer_field2;
    wire [1:0] endpoint_i0_p1_c0_producer_reserved_next;
    wire endpoint_i0_p1_c0_producer_quota_next;
    wire [1:0] endpoint_i1_p2_c0_producer_reserved;
    wire endpoint_i1_p2_c0_producer_quota;
    wire endpoint_i1_p2_c0_producer_enqueue;
    wire [31:0] endpoint_i1_p2_c0_producer_field0;
    wire [31:0] endpoint_i1_p2_c0_producer_field1;
    wire [31:0] endpoint_i1_p2_c0_producer_field2;
    wire [31:0] endpoint_i1_p2_c0_producer_field3;
    wire [1:0] endpoint_i1_p2_c0_producer_reserved_next;
    wire endpoint_i1_p2_c0_producer_quota_next;
    wire [1:0] endpoint_i2_p1_c0_producer_reserved;
    wire endpoint_i2_p1_c0_producer_quota;
    wire endpoint_i2_p1_c0_producer_enqueue;
    wire [31:0] endpoint_i2_p1_c0_producer_field0;
    wire [31:0] endpoint_i2_p1_c0_producer_field1;
    wire [31:0] endpoint_i2_p1_c0_producer_field2;
    wire [1:0] endpoint_i2_p1_c0_producer_reserved_next;
    wire endpoint_i2_p1_c0_producer_quota_next;
    wire [2:0] endpoint_i3_p1_c0_producer_reserved;
    wire endpoint_i3_p1_c0_producer_quota;
    wire endpoint_i3_p1_c0_producer_enqueue;
    wire [31:0] endpoint_i3_p1_c0_producer_field0;
    wire [31:0] endpoint_i3_p1_c0_producer_field1;
    wire [2:0] endpoint_i3_p1_c0_producer_reserved_next;
    wire endpoint_i3_p1_c0_producer_quota_next;
    wire [1:0] endpoint_i4_p1_c0_producer_reserved;
    wire endpoint_i4_p1_c0_producer_quota;
    wire endpoint_i4_p1_c0_producer_enqueue;
    wire [26:0] endpoint_i4_p1_c0_producer_field0;
    wire [1:0] endpoint_i4_p1_c0_producer_reserved_next;
    wire endpoint_i4_p1_c0_producer_quota_next;
    wire endpoint_i1_p3_c0_producer_reserved;
    wire endpoint_i1_p3_c0_producer_quota;
    wire endpoint_i1_p3_c0_producer_enqueue;
    wire [31:0] endpoint_i1_p3_c0_producer_field0;
    wire endpoint_i1_p3_c0_producer_reserved_next;
    wire endpoint_i1_p3_c0_producer_quota_next;
    wire endpoint_i0_p1_c0_peer;
    wire endpoint_i1_p2_c0_peer;
    wire endpoint_i2_p1_c0_peer;
    wire endpoint_i3_p1_c0_peer;
    wire endpoint_i4_p1_c0_peer;
    wire endpoint_i1_p3_c0_peer;
    reg endpoint_i0_p1_c0_has_space_q = 1'd1;
    reg endpoint_i1_p2_c0_has_space_q = 1'd1;
    reg endpoint_i2_p1_c0_has_space_q = 1'd1;
    reg endpoint_i3_p1_c0_has_space_q = 1'd1;
    reg endpoint_i4_p1_c0_has_space_q = 1'd1;
    reg endpoint_i1_p3_c0_has_space_q = 1'd1;
    wire endpoint_i0_p1_c0_valid;
    wire endpoint_i0_p1_c0_has_space_next;
    wire endpoint_i0_p1_c0_available;
    wire endpoint_i0_p1_c0_available_next = ((!endpoint_i0_p1_c0_producer_quota_next) | endpoint_i0_p1_c0_has_space_next);
    wire endpoint_i0_p1_c0_handshake;
    wire endpoint_i0_p1_c0_enqueue;
    wire endpoint_i0_p1_c0_drained = (!(|endpoint_i0_p1_c0_producer_reserved));
    wire [31:0] endpoint_i0_p1_c0_enqueue_field0;
    wire [31:0] endpoint_i0_p1_c0_enqueue_field1;
    wire [31:0] endpoint_i0_p1_c0_enqueue_field2;
    wire endpoint_i1_p2_c0_valid;
    wire endpoint_i1_p2_c0_has_space_next;
    wire endpoint_i1_p2_c0_available;
    wire endpoint_i1_p2_c0_available_next = ((!endpoint_i1_p2_c0_producer_quota_next) | endpoint_i1_p2_c0_has_space_next);
    wire endpoint_i1_p2_c0_handshake;
    wire endpoint_i1_p2_c0_enqueue;
    wire endpoint_i1_p2_c0_drained = (!(|endpoint_i1_p2_c0_producer_reserved));
    wire [31:0] endpoint_i1_p2_c0_enqueue_field0;
    wire [31:0] endpoint_i1_p2_c0_enqueue_field1;
    wire [31:0] endpoint_i1_p2_c0_enqueue_field2;
    wire [31:0] endpoint_i1_p2_c0_enqueue_field3;
    wire endpoint_i2_p1_c0_valid;
    wire endpoint_i2_p1_c0_has_space_next;
    wire endpoint_i2_p1_c0_available;
    wire endpoint_i2_p1_c0_available_next = ((!endpoint_i2_p1_c0_producer_quota_next) | endpoint_i2_p1_c0_has_space_next);
    wire endpoint_i2_p1_c0_handshake;
    wire endpoint_i2_p1_c0_enqueue;
    wire endpoint_i2_p1_c0_drained = (!(|endpoint_i2_p1_c0_producer_reserved));
    wire [31:0] endpoint_i2_p1_c0_enqueue_field0;
    wire [31:0] endpoint_i2_p1_c0_enqueue_field1;
    wire [31:0] endpoint_i2_p1_c0_enqueue_field2;
    wire endpoint_i3_p1_c0_valid;
    wire endpoint_i3_p1_c0_has_space_next;
    wire endpoint_i3_p1_c0_available;
    wire endpoint_i3_p1_c0_available_next = ((!endpoint_i3_p1_c0_producer_quota_next) | endpoint_i3_p1_c0_has_space_next);
    wire endpoint_i3_p1_c0_handshake;
    wire endpoint_i3_p1_c0_enqueue;
    wire endpoint_i3_p1_c0_drained = (!(|endpoint_i3_p1_c0_producer_reserved));
    wire [31:0] endpoint_i3_p1_c0_enqueue_field0;
    wire [31:0] endpoint_i3_p1_c0_enqueue_field1;
    wire endpoint_i4_p1_c0_valid;
    wire endpoint_i4_p1_c0_has_space_next;
    wire endpoint_i4_p1_c0_available;
    wire endpoint_i4_p1_c0_available_next = ((!endpoint_i4_p1_c0_producer_quota_next) | endpoint_i4_p1_c0_has_space_next);
    wire endpoint_i4_p1_c0_handshake;
    wire endpoint_i4_p1_c0_enqueue;
    wire endpoint_i4_p1_c0_drained = (!(|endpoint_i4_p1_c0_producer_reserved));
    wire [26:0] endpoint_i4_p1_c0_enqueue_field0;
    wire endpoint_i1_p3_c0_valid;
    wire endpoint_i1_p3_c0_has_space_next;
    wire endpoint_i1_p3_c0_available;
    wire endpoint_i1_p3_c0_available_next = ((!endpoint_i1_p3_c0_producer_quota_next) | endpoint_i1_p3_c0_has_space_next);
    wire endpoint_i1_p3_c0_handshake;
    wire endpoint_i1_p3_c0_enqueue;
    wire endpoint_i1_p3_c0_drained = (!endpoint_i1_p3_c0_producer_reserved);
    wire [31:0] endpoint_i1_p3_c0_enqueue_field0;
    wire [31:0] endpoint_i0_p1_c0_field0;
    wire [31:0] endpoint_i0_p1_c0_field1;
    wire [31:0] endpoint_i0_p1_c0_field2;
    wire [3:0] endpoint_i0_p1_c0_occupancy;
    sgames_video__siderix_fifo_ram #(
        .DATA_W(96),
        .DEPTH(8),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint0_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i0_p1_c0_enqueue),
        .pop(endpoint_i0_p1_c0_handshake),
        .din({endpoint_i0_p1_c0_enqueue_field2, endpoint_i0_p1_c0_enqueue_field1, endpoint_i0_p1_c0_enqueue_field0}),
        .dout({endpoint_i0_p1_c0_field2, endpoint_i0_p1_c0_field1, endpoint_i0_p1_c0_field0}),
        .occupancy(endpoint_i0_p1_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i0_p1_c0_enqueue && !endpoint_i0_p1_c0_handshake && endpoint_i0_p1_c0_occupancy >= 8) $fatal(1, "endpoint endpoint_i0_p1_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i1_p2_c0_field0;
    wire [31:0] endpoint_i1_p2_c0_field1;
    wire [31:0] endpoint_i1_p2_c0_field2;
    wire [31:0] endpoint_i1_p2_c0_field3;
    wire [2:0] endpoint_i1_p2_c0_occupancy;
    sgames_video__siderix_fifo_ram #(
        .DATA_W(128),
        .DEPTH(4),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint1_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i1_p2_c0_enqueue),
        .pop(endpoint_i1_p2_c0_handshake),
        .din({endpoint_i1_p2_c0_enqueue_field3, endpoint_i1_p2_c0_enqueue_field2, endpoint_i1_p2_c0_enqueue_field1, endpoint_i1_p2_c0_enqueue_field0}),
        .dout({endpoint_i1_p2_c0_field3, endpoint_i1_p2_c0_field2, endpoint_i1_p2_c0_field1, endpoint_i1_p2_c0_field0}),
        .occupancy(endpoint_i1_p2_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i1_p2_c0_enqueue && !endpoint_i1_p2_c0_handshake && endpoint_i1_p2_c0_occupancy >= 4) $fatal(1, "endpoint endpoint_i1_p2_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i2_p1_c0_field0;
    wire [31:0] endpoint_i2_p1_c0_field1;
    wire [31:0] endpoint_i2_p1_c0_field2;
    wire [2:0] endpoint_i2_p1_c0_occupancy;
    sgames_video__siderix_fifo_ram #(
        .DATA_W(96),
        .DEPTH(5),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint2_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i2_p1_c0_enqueue),
        .pop(endpoint_i2_p1_c0_handshake),
        .din({endpoint_i2_p1_c0_enqueue_field2, endpoint_i2_p1_c0_enqueue_field1, endpoint_i2_p1_c0_enqueue_field0}),
        .dout({endpoint_i2_p1_c0_field2, endpoint_i2_p1_c0_field1, endpoint_i2_p1_c0_field0}),
        .occupancy(endpoint_i2_p1_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i2_p1_c0_enqueue && !endpoint_i2_p1_c0_handshake && endpoint_i2_p1_c0_occupancy >= 5) $fatal(1, "endpoint endpoint_i2_p1_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i3_p1_c0_field0;
    wire [31:0] endpoint_i3_p1_c0_field1;
    wire [2:0] endpoint_i3_p1_c0_occupancy;
    sgames_video__siderix_fifo_ram #(
        .DATA_W(64),
        .DEPTH(6),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint3_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i3_p1_c0_enqueue),
        .pop(endpoint_i3_p1_c0_handshake),
        .din({endpoint_i3_p1_c0_enqueue_field1, endpoint_i3_p1_c0_enqueue_field0}),
        .dout({endpoint_i3_p1_c0_field1, endpoint_i3_p1_c0_field0}),
        .occupancy(endpoint_i3_p1_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i3_p1_c0_enqueue && !endpoint_i3_p1_c0_handshake && endpoint_i3_p1_c0_occupancy >= 6) $fatal(1, "endpoint endpoint_i3_p1_c0_occupancy overflow");
    `endif
    wire [26:0] endpoint_i4_p1_c0_field0;
    wire [2:0] endpoint_i4_p1_c0_occupancy;
    sgames_video__siderix_fifo_ram #(
        .DATA_W(27),
        .DEPTH(4),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint4_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i4_p1_c0_enqueue),
        .pop(endpoint_i4_p1_c0_handshake),
        .din({endpoint_i4_p1_c0_enqueue_field0}),
        .dout({endpoint_i4_p1_c0_field0}),
        .occupancy(endpoint_i4_p1_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i4_p1_c0_enqueue && !endpoint_i4_p1_c0_handshake && endpoint_i4_p1_c0_occupancy >= 4) $fatal(1, "endpoint endpoint_i4_p1_c0_occupancy overflow");
    `endif
    wire [31:0] endpoint_i1_p3_c0_field0;
    wire [2:0] endpoint_i1_p3_c0_occupancy;
    sgames_video__siderix_fifo_ram #(
        .DATA_W(32),
        .DEPTH(4),
        .READ_LATENCY(0),
        .RAM_STYLE("distributed")
    ) endpoint5_storage (
        .clk(clk),
        .reset(!rst_n),
        .initialize(1'b0),
        .push(endpoint_i1_p3_c0_enqueue),
        .pop(endpoint_i1_p3_c0_handshake),
        .din({endpoint_i1_p3_c0_enqueue_field0}),
        .dout({endpoint_i1_p3_c0_field0}),
        .occupancy(endpoint_i1_p3_c0_occupancy),
        .empty(),
        .full()
    );
    `ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && endpoint_i1_p3_c0_enqueue && !endpoint_i1_p3_c0_handshake && endpoint_i1_p3_c0_occupancy >= 4) $fatal(1, "endpoint endpoint_i1_p3_c0_occupancy overflow");
    `endif
    assign endpoint_i0_p1_c0_valid = (|endpoint_i0_p1_c0_occupancy);
    assign endpoint_i0_p1_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i0_p1_c0_occupancy} + {{4{1'b0}}, endpoint_i0_p1_c0_producer_enqueue}) - {{4{1'b0}}, endpoint_i0_p1_c0_handshake}) + {{3{1'b0}}, endpoint_i0_p1_c0_producer_reserved_next})) < $unsigned(5'd8));
    assign endpoint_i0_p1_c0_available = ((!endpoint_i0_p1_c0_producer_quota) | endpoint_i0_p1_c0_has_space_q);
    assign endpoint_i0_p1_c0_handshake = ((|endpoint_i0_p1_c0_occupancy) & endpoint_i0_p1_c0_peer);
    assign endpoint_i0_p1_c0_enqueue = endpoint_i0_p1_c0_producer_enqueue;
    assign endpoint_i0_p1_c0_enqueue_field0 = endpoint_i0_p1_c0_producer_field0;
    assign endpoint_i0_p1_c0_enqueue_field1 = endpoint_i0_p1_c0_producer_field1;
    assign endpoint_i0_p1_c0_enqueue_field2 = endpoint_i0_p1_c0_producer_field2;
    assign endpoint_i1_p2_c0_valid = (|endpoint_i1_p2_c0_occupancy);
    assign endpoint_i1_p2_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i1_p2_c0_occupancy} + {{3{1'b0}}, endpoint_i1_p2_c0_producer_enqueue}) - {{3{1'b0}}, endpoint_i1_p2_c0_handshake}) + {{2{1'b0}}, endpoint_i1_p2_c0_producer_reserved_next})) < $unsigned(4'd4));
    assign endpoint_i1_p2_c0_available = ((!endpoint_i1_p2_c0_producer_quota) | endpoint_i1_p2_c0_has_space_q);
    assign endpoint_i1_p2_c0_handshake = ((|endpoint_i1_p2_c0_occupancy) & endpoint_i1_p2_c0_peer);
    assign endpoint_i1_p2_c0_enqueue = endpoint_i1_p2_c0_producer_enqueue;
    assign endpoint_i1_p2_c0_enqueue_field0 = endpoint_i1_p2_c0_producer_field0;
    assign endpoint_i1_p2_c0_enqueue_field1 = endpoint_i1_p2_c0_producer_field1;
    assign endpoint_i1_p2_c0_enqueue_field2 = endpoint_i1_p2_c0_producer_field2;
    assign endpoint_i1_p2_c0_enqueue_field3 = endpoint_i1_p2_c0_producer_field3;
    assign endpoint_i2_p1_c0_valid = (|endpoint_i2_p1_c0_occupancy);
    assign endpoint_i2_p1_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i2_p1_c0_occupancy} + {{3{1'b0}}, endpoint_i2_p1_c0_producer_enqueue}) - {{3{1'b0}}, endpoint_i2_p1_c0_handshake}) + {{2{1'b0}}, endpoint_i2_p1_c0_producer_reserved_next})) < $unsigned(4'd5));
    assign endpoint_i2_p1_c0_available = ((!endpoint_i2_p1_c0_producer_quota) | endpoint_i2_p1_c0_has_space_q);
    assign endpoint_i2_p1_c0_handshake = ((|endpoint_i2_p1_c0_occupancy) & endpoint_i2_p1_c0_peer);
    assign endpoint_i2_p1_c0_enqueue = endpoint_i2_p1_c0_producer_enqueue;
    assign endpoint_i2_p1_c0_enqueue_field0 = endpoint_i2_p1_c0_producer_field0;
    assign endpoint_i2_p1_c0_enqueue_field1 = endpoint_i2_p1_c0_producer_field1;
    assign endpoint_i2_p1_c0_enqueue_field2 = endpoint_i2_p1_c0_producer_field2;
    assign endpoint_i3_p1_c0_valid = (|endpoint_i3_p1_c0_occupancy);
    assign endpoint_i3_p1_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i3_p1_c0_occupancy} + {{3{1'b0}}, endpoint_i3_p1_c0_producer_enqueue}) - {{3{1'b0}}, endpoint_i3_p1_c0_handshake}) + {{1{1'b0}}, endpoint_i3_p1_c0_producer_reserved_next})) < $unsigned(4'd6));
    assign endpoint_i3_p1_c0_available = ((!endpoint_i3_p1_c0_producer_quota) | endpoint_i3_p1_c0_has_space_q);
    assign endpoint_i3_p1_c0_handshake = ((|endpoint_i3_p1_c0_occupancy) & endpoint_i3_p1_c0_peer);
    assign endpoint_i3_p1_c0_enqueue = endpoint_i3_p1_c0_producer_enqueue;
    assign endpoint_i3_p1_c0_enqueue_field0 = endpoint_i3_p1_c0_producer_field0;
    assign endpoint_i3_p1_c0_enqueue_field1 = endpoint_i3_p1_c0_producer_field1;
    assign endpoint_i4_p1_c0_valid = (|endpoint_i4_p1_c0_occupancy);
    assign endpoint_i4_p1_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i4_p1_c0_occupancy} + {{3{1'b0}}, endpoint_i4_p1_c0_producer_enqueue}) - {{3{1'b0}}, endpoint_i4_p1_c0_handshake}) + {{2{1'b0}}, endpoint_i4_p1_c0_producer_reserved_next})) < $unsigned(4'd4));
    assign endpoint_i4_p1_c0_available = ((!endpoint_i4_p1_c0_producer_quota) | endpoint_i4_p1_c0_has_space_q);
    assign endpoint_i4_p1_c0_handshake = ((|endpoint_i4_p1_c0_occupancy) & endpoint_i4_p1_c0_peer);
    assign endpoint_i4_p1_c0_enqueue = endpoint_i4_p1_c0_producer_enqueue;
    assign endpoint_i4_p1_c0_enqueue_field0 = endpoint_i4_p1_c0_producer_field0;
    assign endpoint_i1_p3_c0_valid = (|endpoint_i1_p3_c0_occupancy);
    assign endpoint_i1_p3_c0_has_space_next = ($unsigned(((({{1{1'b0}}, endpoint_i1_p3_c0_occupancy} + {{3{1'b0}}, endpoint_i1_p3_c0_producer_enqueue}) - {{3{1'b0}}, endpoint_i1_p3_c0_handshake}) + {{3{1'b0}}, endpoint_i1_p3_c0_producer_reserved_next})) < $unsigned(4'd4));
    assign endpoint_i1_p3_c0_available = ((!endpoint_i1_p3_c0_producer_quota) | endpoint_i1_p3_c0_has_space_q);
    assign endpoint_i1_p3_c0_handshake = ((|endpoint_i1_p3_c0_occupancy) & endpoint_i1_p3_c0_peer);
    assign endpoint_i1_p3_c0_enqueue = endpoint_i1_p3_c0_producer_enqueue;
    assign endpoint_i1_p3_c0_enqueue_field0 = endpoint_i1_p3_c0_producer_field0;
    always @(posedge clk) begin
        if (!rst_n) endpoint_i0_p1_c0_has_space_q <= 1'd1;
        else endpoint_i0_p1_c0_has_space_q <= endpoint_i0_p1_c0_has_space_next;
        if (!rst_n) endpoint_i1_p2_c0_has_space_q <= 1'd1;
        else endpoint_i1_p2_c0_has_space_q <= endpoint_i1_p2_c0_has_space_next;
        if (!rst_n) endpoint_i2_p1_c0_has_space_q <= 1'd1;
        else endpoint_i2_p1_c0_has_space_q <= endpoint_i2_p1_c0_has_space_next;
        if (!rst_n) endpoint_i3_p1_c0_has_space_q <= 1'd1;
        else endpoint_i3_p1_c0_has_space_q <= endpoint_i3_p1_c0_has_space_next;
        if (!rst_n) endpoint_i4_p1_c0_has_space_q <= 1'd1;
        else endpoint_i4_p1_c0_has_space_q <= endpoint_i4_p1_c0_has_space_next;
        if (!rst_n) endpoint_i1_p3_c0_has_space_q <= 1'd1;
        else endpoint_i1_p3_c0_has_space_q <= endpoint_i1_p3_c0_has_space_next;
    end
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i0.siderix_observe = siderix_observe;
    assign u_rr_f0_i0.siderix_clock = siderix_clock;
    assign u_rr_f0_i0.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i0.siderix_process = {siderix_process, "/0"};
    always_comb u_rr_f0_i0.siderix_input_0 = siderix_input_1;
    always_comb u_rr_f0_i0.siderix_input_1 = siderix_input_2;
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i0.siderix_stream_ppu_in = siderix_stream_ppu_in;
    always_comb u_rr_f0_i0.siderix_stream_cmd_out = siderix_channel_origin("channel:0", siderix_process);
    `endif
    wire operator0_endpoint0_available;
    wire operator0_endpoint0_handshake;
    wire operator0_endpoint0_consume;
    wire operator0_endpoint0_drained;
    wire operator0_endpoint0_valid;
    wire operator0_endpoint0_ready;
    wire [31:0] operator0_endpoint0_field0;
    wire operator0_endpoint1_consume;
    wire operator0_endpoint1_ready;
    wire [1:0] operator0_endpoint1_reserved;
    wire operator0_endpoint1_quota;
    wire operator0_endpoint1_enqueue;
    wire [1:0] operator0_endpoint1_release;
    wire operator0_endpoint1_publication;
    wire [1:0] operator0_endpoint1_reserved_next;
    wire operator0_endpoint1_quota_next;
    wire [31:0] operator0_endpoint1_field0;
    wire [31:0] operator0_endpoint1_field1;
    wire [31:0] operator0_endpoint1_field2;
    sgames_video__siderix_operator_f0_d1000000003_service0_start u_rr_f0_i0 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service0_launch_q),
        .in_param_0(in_param_1),
        .in_param_1(in_param_2),
        .stream_pin_endpoint0_available(operator0_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator0_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator0_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator0_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator0_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator0_endpoint0_ready),
        .stream_pin_endpoint0_peer(ppu_in_tvalid),
        .stream_pin_endpoint0_field0(operator0_endpoint0_field0),
        .stream_pin_endpoint0_ingress0(endpoint0_ingress0),
        .stream_pin_endpoint1_available(endpoint_i0_p1_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i0_p1_c0_handshake),
        .stream_pin_endpoint1_consume(operator0_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i0_p1_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i0_p1_c0_valid),
        .stream_pin_endpoint1_ready(operator0_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator0_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator0_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator0_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator0_endpoint1_release),
        .stream_pin_endpoint1_publication(operator0_endpoint1_publication),
        .stream_pin_endpoint1_available_next(endpoint_i0_p1_c0_available_next),
        .stream_pin_endpoint1_reserved_next(operator0_endpoint1_reserved_next),
        .stream_pin_endpoint1_quota_next(operator0_endpoint1_quota_next),
        .stream_pin_endpoint1_field0(operator0_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator0_endpoint1_field1),
        .stream_pin_endpoint1_field2(operator0_endpoint1_field2)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i1.siderix_observe = siderix_observe;
    assign u_rr_f0_i1.siderix_clock = siderix_clock;
    assign u_rr_f0_i1.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i1.siderix_process = {siderix_process, "/1"};
    always_comb u_rr_f0_i1.siderix_input_0 = siderix_input_0;
    always_comb u_rr_f0_i1.siderix_input_1 = siderix_input_1;
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i1.siderix_stream_cmd_in = siderix_channel_origin("channel:0", siderix_process);
    always_comb u_rr_f0_i1.siderix_stream_tick_out = siderix_stream_tick_out;
    always_comb u_rr_f0_i1.siderix_stream_front_out = siderix_channel_origin("channel:1", siderix_process);
    always_comb u_rr_f0_i1.siderix_stream_meta_out = siderix_channel_origin("channel:5", siderix_process);
    `endif
    wire operator1_endpoint0_available;
    wire operator1_endpoint0_handshake;
    wire operator1_endpoint0_consume;
    wire operator1_endpoint0_drained;
    wire operator1_endpoint0_valid;
    wire operator1_endpoint0_ready;
    wire [31:0] operator1_endpoint0_field0;
    wire [31:0] operator1_endpoint0_field1;
    wire [31:0] operator1_endpoint0_field2;
    wire operator1_endpoint1_consume;
    wire operator1_endpoint1_ready;
    wire operator1_endpoint1_reserved;
    wire operator1_endpoint1_quota;
    wire operator1_endpoint1_enqueue;
    wire operator1_endpoint1_release;
    wire operator1_endpoint1_publication;
    wire [31:0] operator1_endpoint1_field0;
    wire operator1_endpoint2_consume;
    wire operator1_endpoint2_ready;
    wire [1:0] operator1_endpoint2_reserved;
    wire operator1_endpoint2_quota;
    wire operator1_endpoint2_enqueue;
    wire [1:0] operator1_endpoint2_release;
    wire operator1_endpoint2_publication;
    wire [1:0] operator1_endpoint2_reserved_next;
    wire operator1_endpoint2_quota_next;
    wire [31:0] operator1_endpoint2_field0;
    wire [31:0] operator1_endpoint2_field1;
    wire [31:0] operator1_endpoint2_field2;
    wire [31:0] operator1_endpoint2_field3;
    wire operator1_endpoint3_consume;
    wire operator1_endpoint3_ready;
    wire operator1_endpoint3_reserved;
    wire operator1_endpoint3_quota;
    wire operator1_endpoint3_enqueue;
    wire operator1_endpoint3_release;
    wire operator1_endpoint3_publication;
    wire operator1_endpoint3_reserved_next;
    wire operator1_endpoint3_quota_next;
    wire [31:0] operator1_endpoint3_field0;
    sgames_video__siderix_operator_f0_d1000000005_service1_start u_rr_f0_i1 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service1_launch_q),
        .in_param_0(in_param_0),
        .in_param_1(in_param_1),
        .stream_pin_endpoint0_available(operator1_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator1_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator1_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator1_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator1_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator1_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i0_p1_c0_valid),
        .stream_pin_endpoint0_field0(operator1_endpoint0_field0),
        .stream_pin_endpoint0_field1(operator1_endpoint0_field1),
        .stream_pin_endpoint0_field2(operator1_endpoint0_field2),
        .stream_pin_endpoint0_ingress0(endpoint_i0_p1_c0_field0),
        .stream_pin_endpoint0_ingress1(endpoint_i0_p1_c0_field1),
        .stream_pin_endpoint0_ingress2(endpoint_i0_p1_c0_field2),
        .stream_pin_endpoint1_available(endpoint_i4294967295_p2_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i4294967295_p2_c0_handshake),
        .stream_pin_endpoint1_consume(operator1_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i4294967295_p2_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i4294967295_p2_c0_valid),
        .stream_pin_endpoint1_ready(operator1_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator1_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator1_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator1_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator1_endpoint1_release),
        .stream_pin_endpoint1_publication(operator1_endpoint1_publication),
        .stream_pin_endpoint1_field0(operator1_endpoint1_field0),
        .stream_pin_endpoint2_available(endpoint_i1_p2_c0_available),
        .stream_pin_endpoint2_handshake(endpoint_i1_p2_c0_handshake),
        .stream_pin_endpoint2_consume(operator1_endpoint2_consume),
        .stream_pin_endpoint2_drained(endpoint_i1_p2_c0_drained),
        .stream_pin_endpoint2_valid(endpoint_i1_p2_c0_valid),
        .stream_pin_endpoint2_ready(operator1_endpoint2_ready),
        .stream_pin_endpoint2_reserved(operator1_endpoint2_reserved),
        .stream_pin_endpoint2_quota(operator1_endpoint2_quota),
        .stream_pin_endpoint2_enqueue(operator1_endpoint2_enqueue),
        .stream_pin_endpoint2_release(operator1_endpoint2_release),
        .stream_pin_endpoint2_publication(operator1_endpoint2_publication),
        .stream_pin_endpoint2_available_next(endpoint_i1_p2_c0_available_next),
        .stream_pin_endpoint2_reserved_next(operator1_endpoint2_reserved_next),
        .stream_pin_endpoint2_quota_next(operator1_endpoint2_quota_next),
        .stream_pin_endpoint2_field0(operator1_endpoint2_field0),
        .stream_pin_endpoint2_field1(operator1_endpoint2_field1),
        .stream_pin_endpoint2_field2(operator1_endpoint2_field2),
        .stream_pin_endpoint2_field3(operator1_endpoint2_field3),
        .stream_pin_endpoint3_available(endpoint_i1_p3_c0_available),
        .stream_pin_endpoint3_handshake(endpoint_i1_p3_c0_handshake),
        .stream_pin_endpoint3_consume(operator1_endpoint3_consume),
        .stream_pin_endpoint3_drained(endpoint_i1_p3_c0_drained),
        .stream_pin_endpoint3_valid(endpoint_i1_p3_c0_valid),
        .stream_pin_endpoint3_ready(operator1_endpoint3_ready),
        .stream_pin_endpoint3_reserved(operator1_endpoint3_reserved),
        .stream_pin_endpoint3_quota(operator1_endpoint3_quota),
        .stream_pin_endpoint3_enqueue(operator1_endpoint3_enqueue),
        .stream_pin_endpoint3_release(operator1_endpoint3_release),
        .stream_pin_endpoint3_publication(operator1_endpoint3_publication),
        .stream_pin_endpoint3_available_next(endpoint_i1_p3_c0_available_next),
        .stream_pin_endpoint3_reserved_next(operator1_endpoint3_reserved_next),
        .stream_pin_endpoint3_quota_next(operator1_endpoint3_quota_next),
        .stream_pin_endpoint3_field0(operator1_endpoint3_field0)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i2.siderix_observe = siderix_observe;
    assign u_rr_f0_i2.siderix_clock = siderix_clock;
    assign u_rr_f0_i2.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i2.siderix_process = {siderix_process, "/2"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i2.siderix_stream_front_in = siderix_channel_origin("channel:1", siderix_process);
    always_comb u_rr_f0_i2.siderix_stream_spr_out = siderix_channel_origin("channel:2", siderix_process);
    `endif
    wire operator2_reset_ready;
    wire operator2_endpoint0_available;
    wire operator2_endpoint0_handshake;
    wire operator2_endpoint0_consume;
    wire operator2_endpoint0_drained;
    wire operator2_endpoint0_valid;
    wire operator2_endpoint0_ready;
    wire [31:0] operator2_endpoint0_field0;
    wire [31:0] operator2_endpoint0_field1;
    wire [31:0] operator2_endpoint0_field2;
    wire [31:0] operator2_endpoint0_field3;
    wire operator2_endpoint1_consume;
    wire operator2_endpoint1_ready;
    wire [1:0] operator2_endpoint1_reserved;
    wire operator2_endpoint1_quota;
    wire operator2_endpoint1_enqueue;
    wire [1:0] operator2_endpoint1_release;
    wire operator2_endpoint1_publication;
    wire [1:0] operator2_endpoint1_reserved_next;
    wire operator2_endpoint1_quota_next;
    wire [31:0] operator2_endpoint1_field0;
    wire [31:0] operator2_endpoint1_field1;
    wire [31:0] operator2_endpoint1_field2;
    sgames_video__siderix_operator_f0_d1000000004_service2_start u_rr_f0_i2 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service2_launch_q),
        .control_pin_reset_ready(operator2_reset_ready),
        .stream_pin_endpoint0_available(operator2_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator2_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator2_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator2_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator2_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator2_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i1_p2_c0_valid),
        .stream_pin_endpoint0_field0(operator2_endpoint0_field0),
        .stream_pin_endpoint0_field1(operator2_endpoint0_field1),
        .stream_pin_endpoint0_field2(operator2_endpoint0_field2),
        .stream_pin_endpoint0_field3(operator2_endpoint0_field3),
        .stream_pin_endpoint0_ingress0(endpoint_i1_p2_c0_field0),
        .stream_pin_endpoint0_ingress1(endpoint_i1_p2_c0_field1),
        .stream_pin_endpoint0_ingress2(endpoint_i1_p2_c0_field2),
        .stream_pin_endpoint0_ingress3(endpoint_i1_p2_c0_field3),
        .stream_pin_endpoint1_available(endpoint_i2_p1_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i2_p1_c0_handshake),
        .stream_pin_endpoint1_consume(operator2_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i2_p1_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i2_p1_c0_valid),
        .stream_pin_endpoint1_ready(operator2_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator2_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator2_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator2_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator2_endpoint1_release),
        .stream_pin_endpoint1_publication(operator2_endpoint1_publication),
        .stream_pin_endpoint1_available_next(endpoint_i2_p1_c0_available_next),
        .stream_pin_endpoint1_reserved_next(operator2_endpoint1_reserved_next),
        .stream_pin_endpoint1_quota_next(operator2_endpoint1_quota_next),
        .stream_pin_endpoint1_field0(operator2_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator2_endpoint1_field1),
        .stream_pin_endpoint1_field2(operator2_endpoint1_field2)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i3.siderix_observe = siderix_observe;
    assign u_rr_f0_i3.siderix_clock = siderix_clock;
    assign u_rr_f0_i3.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i3.siderix_process = {siderix_process, "/3"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i3.siderix_stream_spr_in = siderix_channel_origin("channel:2", siderix_process);
    always_comb u_rr_f0_i3.siderix_stream_layer_out = siderix_channel_origin("channel:3", siderix_process);
    `endif
    wire operator3_endpoint0_available;
    wire operator3_endpoint0_handshake;
    wire operator3_endpoint0_consume;
    wire operator3_endpoint0_drained;
    wire operator3_endpoint0_valid;
    wire operator3_endpoint0_ready;
    wire [31:0] operator3_endpoint0_field0;
    wire [31:0] operator3_endpoint0_field1;
    wire [31:0] operator3_endpoint0_field2;
    wire operator3_endpoint1_consume;
    wire operator3_endpoint1_ready;
    wire [2:0] operator3_endpoint1_reserved;
    wire operator3_endpoint1_quota;
    wire operator3_endpoint1_enqueue;
    wire [2:0] operator3_endpoint1_release;
    wire operator3_endpoint1_publication;
    wire [2:0] operator3_endpoint1_reserved_next;
    wire operator3_endpoint1_quota_next;
    wire [31:0] operator3_endpoint1_field0;
    wire [31:0] operator3_endpoint1_field1;
    sgames_video__siderix_operator_f0_d1000000001_service3_start u_rr_f0_i3 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service3_launch_q),
        .stream_pin_endpoint0_available(operator3_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator3_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator3_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator3_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator3_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator3_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i2_p1_c0_valid),
        .stream_pin_endpoint0_field0(operator3_endpoint0_field0),
        .stream_pin_endpoint0_field1(operator3_endpoint0_field1),
        .stream_pin_endpoint0_field2(operator3_endpoint0_field2),
        .stream_pin_endpoint0_ingress0(endpoint_i2_p1_c0_field0),
        .stream_pin_endpoint0_ingress1(endpoint_i2_p1_c0_field1),
        .stream_pin_endpoint0_ingress2(endpoint_i2_p1_c0_field2),
        .stream_pin_endpoint1_available(endpoint_i3_p1_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i3_p1_c0_handshake),
        .stream_pin_endpoint1_consume(operator3_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i3_p1_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i3_p1_c0_valid),
        .stream_pin_endpoint1_ready(operator3_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator3_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator3_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator3_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator3_endpoint1_release),
        .stream_pin_endpoint1_publication(operator3_endpoint1_publication),
        .stream_pin_endpoint1_available_next(endpoint_i3_p1_c0_available_next),
        .stream_pin_endpoint1_reserved_next(operator3_endpoint1_reserved_next),
        .stream_pin_endpoint1_quota_next(operator3_endpoint1_quota_next),
        .stream_pin_endpoint1_field0(operator3_endpoint1_field0),
        .stream_pin_endpoint1_field1(operator3_endpoint1_field1)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i4.siderix_observe = siderix_observe;
    assign u_rr_f0_i4.siderix_clock = siderix_clock;
    assign u_rr_f0_i4.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i4.siderix_process = {siderix_process, "/4"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i4.siderix_stream_layer_in = siderix_channel_origin("channel:3", siderix_process);
    always_comb u_rr_f0_i4.siderix_stream_video_out = siderix_channel_origin("channel:4", siderix_process);
    `endif
    wire operator4_endpoint0_available;
    wire operator4_endpoint0_handshake;
    wire operator4_endpoint0_consume;
    wire operator4_endpoint0_drained;
    wire operator4_endpoint0_valid;
    wire operator4_endpoint0_ready;
    wire [31:0] operator4_endpoint0_field0;
    wire [31:0] operator4_endpoint0_field1;
    wire operator4_endpoint1_consume;
    wire operator4_endpoint1_ready;
    wire [1:0] operator4_endpoint1_reserved;
    wire operator4_endpoint1_quota;
    wire operator4_endpoint1_enqueue;
    wire [1:0] operator4_endpoint1_release;
    wire operator4_endpoint1_publication;
    wire [1:0] operator4_endpoint1_reserved_next;
    wire operator4_endpoint1_quota_next;
    wire [26:0] operator4_endpoint1_field0;
    sgames_video__siderix_operator_f0_d1000000002_service4_start u_rr_f0_i4 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service4_launch_q),
        .stream_pin_endpoint0_available(operator4_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator4_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator4_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator4_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator4_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator4_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i3_p1_c0_valid),
        .stream_pin_endpoint0_field0(operator4_endpoint0_field0),
        .stream_pin_endpoint0_field1(operator4_endpoint0_field1),
        .stream_pin_endpoint0_ingress0(endpoint_i3_p1_c0_field0),
        .stream_pin_endpoint0_ingress1(endpoint_i3_p1_c0_field1),
        .stream_pin_endpoint1_available(endpoint_i4_p1_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i4_p1_c0_handshake),
        .stream_pin_endpoint1_consume(operator4_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i4_p1_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i4_p1_c0_valid),
        .stream_pin_endpoint1_ready(operator4_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator4_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator4_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator4_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator4_endpoint1_release),
        .stream_pin_endpoint1_publication(operator4_endpoint1_publication),
        .stream_pin_endpoint1_available_next(endpoint_i4_p1_c0_available_next),
        .stream_pin_endpoint1_reserved_next(operator4_endpoint1_reserved_next),
        .stream_pin_endpoint1_quota_next(operator4_endpoint1_quota_next),
        .stream_pin_endpoint1_field0(operator4_endpoint1_field0)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i5.siderix_observe = siderix_observe;
    assign u_rr_f0_i5.siderix_clock = siderix_clock;
    assign u_rr_f0_i5.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i5.siderix_process = {siderix_process, "/5"};
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i5.siderix_stream_video_in = siderix_channel_origin("channel:4", siderix_process);
    always_comb u_rr_f0_i5.siderix_stream_tmds_out = siderix_stream_tmds_out;
    `endif
    wire operator5_endpoint0_available;
    wire operator5_endpoint0_handshake;
    wire operator5_endpoint0_consume;
    wire operator5_endpoint0_drained;
    wire operator5_endpoint0_valid;
    wire operator5_endpoint0_ready;
    wire [26:0] operator5_endpoint0_field0;
    wire operator5_endpoint1_consume;
    wire operator5_endpoint1_ready;
    wire [1:0] operator5_endpoint1_reserved;
    wire operator5_endpoint1_quota;
    wire operator5_endpoint1_enqueue;
    wire [1:0] operator5_endpoint1_release;
    wire operator5_endpoint1_publication;
    wire [31:0] operator5_endpoint1_field0;
    sgames_video__siderix_operator_f0_d1000000006_service5_start u_rr_f0_i5 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service5_launch_q),
        .stream_pin_endpoint0_available(operator5_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator5_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator5_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator5_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator5_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator5_endpoint0_ready),
        .stream_pin_endpoint0_peer(endpoint_i4_p1_c0_valid),
        .stream_pin_endpoint0_field0(operator5_endpoint0_field0),
        .stream_pin_endpoint0_ingress0(endpoint_i4_p1_c0_field0),
        .stream_pin_endpoint1_available(endpoint_i4294967295_p3_c0_available),
        .stream_pin_endpoint1_handshake(endpoint_i4294967295_p3_c0_handshake),
        .stream_pin_endpoint1_consume(operator5_endpoint1_consume),
        .stream_pin_endpoint1_drained(endpoint_i4294967295_p3_c0_drained),
        .stream_pin_endpoint1_valid(endpoint_i4294967295_p3_c0_valid),
        .stream_pin_endpoint1_ready(operator5_endpoint1_ready),
        .stream_pin_endpoint1_reserved(operator5_endpoint1_reserved),
        .stream_pin_endpoint1_quota(operator5_endpoint1_quota),
        .stream_pin_endpoint1_enqueue(operator5_endpoint1_enqueue),
        .stream_pin_endpoint1_release(operator5_endpoint1_release),
        .stream_pin_endpoint1_publication(operator5_endpoint1_publication),
        .stream_pin_endpoint1_field0(operator5_endpoint1_field0)
    );
    `ifdef SIDERIX_OBSERVE
    assign u_rr_f0_i6.siderix_observe = siderix_observe;
    assign u_rr_f0_i6.siderix_clock = siderix_clock;
    assign u_rr_f0_i6.siderix_transcript = siderix_transcript;
    always_comb u_rr_f0_i6.siderix_process = {siderix_process, "/6"};
    always_comb u_rr_f0_i6.siderix_input_0 = siderix_input_0;
    always_comb u_rr_f0_i6.siderix_input_1 = siderix_input_1;
    always_comb u_rr_f0_i6.siderix_input_2 = siderix_input_3;
    `endif
    `ifdef SIDERIX_OBSERVE
    always_comb u_rr_f0_i6.siderix_stream_stat_in = siderix_stream_stat_in;
    always_comb u_rr_f0_i6.siderix_stream_meta_in = siderix_channel_origin("channel:5", siderix_process);
    always_comb u_rr_f0_i6.siderix_stream_stat0_out = siderix_stream_stat0_out;
    always_comb u_rr_f0_i6.siderix_stream_stat1_out = siderix_stream_stat1_out;
    always_comb u_rr_f0_i6.siderix_stream_stat2_out = siderix_stream_stat2_out;
    always_comb u_rr_f0_i6.siderix_stream_stat3_out = siderix_stream_stat3_out;
    always_comb u_rr_f0_i6.siderix_stream_perf_out = siderix_stream_perf_out;
    always_comb u_rr_f0_i6.siderix_stream_board_io_out = siderix_stream_board_io_out;
    always_comb u_rr_f0_i6.siderix_stream_leds_out = siderix_stream_leds_out;
    `endif
    wire operator6_endpoint0_available;
    wire operator6_endpoint0_handshake;
    wire operator6_endpoint0_consume;
    wire operator6_endpoint0_drained;
    wire operator6_endpoint0_valid;
    wire operator6_endpoint0_ready;
    wire [31:0] operator6_endpoint0_field0;
    wire operator6_endpoint1_available;
    wire operator6_endpoint1_handshake;
    wire operator6_endpoint1_consume;
    wire operator6_endpoint1_drained;
    wire operator6_endpoint1_valid;
    wire operator6_endpoint1_ready;
    wire [31:0] operator6_endpoint1_field0;
    wire operator6_endpoint2_consume;
    wire operator6_endpoint2_ready;
    wire [1:0] operator6_endpoint2_reserved;
    wire operator6_endpoint2_quota;
    wire operator6_endpoint2_enqueue;
    wire [1:0] operator6_endpoint2_release;
    wire operator6_endpoint2_publication;
    wire [31:0] operator6_endpoint2_field0;
    wire operator6_endpoint3_consume;
    wire operator6_endpoint3_ready;
    wire [1:0] operator6_endpoint3_reserved;
    wire operator6_endpoint3_quota;
    wire operator6_endpoint3_enqueue;
    wire [1:0] operator6_endpoint3_release;
    wire operator6_endpoint3_publication;
    wire [31:0] operator6_endpoint3_field0;
    wire operator6_endpoint4_consume;
    wire operator6_endpoint4_ready;
    wire [1:0] operator6_endpoint4_reserved;
    wire operator6_endpoint4_quota;
    wire operator6_endpoint4_enqueue;
    wire [1:0] operator6_endpoint4_release;
    wire operator6_endpoint4_publication;
    wire [31:0] operator6_endpoint4_field0;
    wire operator6_endpoint5_consume;
    wire operator6_endpoint5_ready;
    wire [1:0] operator6_endpoint5_reserved;
    wire operator6_endpoint5_quota;
    wire operator6_endpoint5_enqueue;
    wire [1:0] operator6_endpoint5_release;
    wire operator6_endpoint5_publication;
    wire [31:0] operator6_endpoint5_field0;
    wire operator6_endpoint6_consume;
    wire operator6_endpoint6_ready;
    wire operator6_endpoint6_reserved;
    wire operator6_endpoint6_quota;
    wire operator6_endpoint6_enqueue;
    wire operator6_endpoint6_release;
    wire operator6_endpoint6_publication;
    wire [31:0] operator6_endpoint6_field0;
    wire operator6_endpoint7_consume;
    wire operator6_endpoint7_ready;
    wire operator6_endpoint7_reserved;
    wire operator6_endpoint7_quota;
    wire operator6_endpoint7_enqueue;
    wire operator6_endpoint7_release;
    wire operator6_endpoint7_publication;
    wire [31:0] operator6_endpoint7_field0;
    wire operator6_endpoint8_consume;
    wire operator6_endpoint8_ready;
    wire [1:0] operator6_endpoint8_reserved;
    wire operator6_endpoint8_quota;
    wire operator6_endpoint8_enqueue;
    wire [1:0] operator6_endpoint8_release;
    wire operator6_endpoint8_publication;
    wire [31:0] operator6_endpoint8_field0;
    sgames_video__siderix_operator_f0_d1000000007_service6_start u_rr_f0_i6 (
        .clk(clk),
        .rst_n(rst_n),
        .control_pin_launch_level(service6_launch_q),
        .in_param_0(in_param_0),
        .in_param_1(in_param_1),
        .in_param_2(in_param_3),
        .stream_pin_endpoint0_available(operator6_endpoint0_available),
        .stream_pin_endpoint0_handshake(operator6_endpoint0_handshake),
        .stream_pin_endpoint0_consume(operator6_endpoint0_consume),
        .stream_pin_endpoint0_drained(operator6_endpoint0_drained),
        .stream_pin_endpoint0_valid(operator6_endpoint0_valid),
        .stream_pin_endpoint0_ready(operator6_endpoint0_ready),
        .stream_pin_endpoint0_peer(stat_in_tvalid),
        .stream_pin_endpoint0_field0(operator6_endpoint0_field0),
        .stream_pin_endpoint0_ingress0(endpoint1_ingress0),
        .stream_pin_endpoint1_available(operator6_endpoint1_available),
        .stream_pin_endpoint1_handshake(operator6_endpoint1_handshake),
        .stream_pin_endpoint1_consume(operator6_endpoint1_consume),
        .stream_pin_endpoint1_drained(operator6_endpoint1_drained),
        .stream_pin_endpoint1_valid(operator6_endpoint1_valid),
        .stream_pin_endpoint1_ready(operator6_endpoint1_ready),
        .stream_pin_endpoint1_peer(endpoint_i1_p3_c0_valid),
        .stream_pin_endpoint1_field0(operator6_endpoint1_field0),
        .stream_pin_endpoint1_ingress0(endpoint_i1_p3_c0_field0),
        .stream_pin_endpoint2_available(endpoint_i4294967295_p4_c0_available),
        .stream_pin_endpoint2_handshake(endpoint_i4294967295_p4_c0_handshake),
        .stream_pin_endpoint2_consume(operator6_endpoint2_consume),
        .stream_pin_endpoint2_drained(endpoint_i4294967295_p4_c0_drained),
        .stream_pin_endpoint2_valid(endpoint_i4294967295_p4_c0_valid),
        .stream_pin_endpoint2_ready(operator6_endpoint2_ready),
        .stream_pin_endpoint2_reserved(operator6_endpoint2_reserved),
        .stream_pin_endpoint2_quota(operator6_endpoint2_quota),
        .stream_pin_endpoint2_enqueue(operator6_endpoint2_enqueue),
        .stream_pin_endpoint2_release(operator6_endpoint2_release),
        .stream_pin_endpoint2_publication(operator6_endpoint2_publication),
        .stream_pin_endpoint2_field0(operator6_endpoint2_field0),
        .stream_pin_endpoint3_available(endpoint_i4294967295_p5_c0_available),
        .stream_pin_endpoint3_handshake(endpoint_i4294967295_p5_c0_handshake),
        .stream_pin_endpoint3_consume(operator6_endpoint3_consume),
        .stream_pin_endpoint3_drained(endpoint_i4294967295_p5_c0_drained),
        .stream_pin_endpoint3_valid(endpoint_i4294967295_p5_c0_valid),
        .stream_pin_endpoint3_ready(operator6_endpoint3_ready),
        .stream_pin_endpoint3_reserved(operator6_endpoint3_reserved),
        .stream_pin_endpoint3_quota(operator6_endpoint3_quota),
        .stream_pin_endpoint3_enqueue(operator6_endpoint3_enqueue),
        .stream_pin_endpoint3_release(operator6_endpoint3_release),
        .stream_pin_endpoint3_publication(operator6_endpoint3_publication),
        .stream_pin_endpoint3_field0(operator6_endpoint3_field0),
        .stream_pin_endpoint4_available(endpoint_i4294967295_p6_c0_available),
        .stream_pin_endpoint4_handshake(endpoint_i4294967295_p6_c0_handshake),
        .stream_pin_endpoint4_consume(operator6_endpoint4_consume),
        .stream_pin_endpoint4_drained(endpoint_i4294967295_p6_c0_drained),
        .stream_pin_endpoint4_valid(endpoint_i4294967295_p6_c0_valid),
        .stream_pin_endpoint4_ready(operator6_endpoint4_ready),
        .stream_pin_endpoint4_reserved(operator6_endpoint4_reserved),
        .stream_pin_endpoint4_quota(operator6_endpoint4_quota),
        .stream_pin_endpoint4_enqueue(operator6_endpoint4_enqueue),
        .stream_pin_endpoint4_release(operator6_endpoint4_release),
        .stream_pin_endpoint4_publication(operator6_endpoint4_publication),
        .stream_pin_endpoint4_field0(operator6_endpoint4_field0),
        .stream_pin_endpoint5_available(endpoint_i4294967295_p7_c0_available),
        .stream_pin_endpoint5_handshake(endpoint_i4294967295_p7_c0_handshake),
        .stream_pin_endpoint5_consume(operator6_endpoint5_consume),
        .stream_pin_endpoint5_drained(endpoint_i4294967295_p7_c0_drained),
        .stream_pin_endpoint5_valid(endpoint_i4294967295_p7_c0_valid),
        .stream_pin_endpoint5_ready(operator6_endpoint5_ready),
        .stream_pin_endpoint5_reserved(operator6_endpoint5_reserved),
        .stream_pin_endpoint5_quota(operator6_endpoint5_quota),
        .stream_pin_endpoint5_enqueue(operator6_endpoint5_enqueue),
        .stream_pin_endpoint5_release(operator6_endpoint5_release),
        .stream_pin_endpoint5_publication(operator6_endpoint5_publication),
        .stream_pin_endpoint5_field0(operator6_endpoint5_field0),
        .stream_pin_endpoint6_available(endpoint_i4294967295_p8_c0_available),
        .stream_pin_endpoint6_handshake(endpoint_i4294967295_p8_c0_handshake),
        .stream_pin_endpoint6_consume(operator6_endpoint6_consume),
        .stream_pin_endpoint6_drained(endpoint_i4294967295_p8_c0_drained),
        .stream_pin_endpoint6_valid(endpoint_i4294967295_p8_c0_valid),
        .stream_pin_endpoint6_ready(operator6_endpoint6_ready),
        .stream_pin_endpoint6_reserved(operator6_endpoint6_reserved),
        .stream_pin_endpoint6_quota(operator6_endpoint6_quota),
        .stream_pin_endpoint6_enqueue(operator6_endpoint6_enqueue),
        .stream_pin_endpoint6_release(operator6_endpoint6_release),
        .stream_pin_endpoint6_publication(operator6_endpoint6_publication),
        .stream_pin_endpoint6_field0(operator6_endpoint6_field0),
        .stream_pin_endpoint7_available(endpoint_i4294967295_p9_c0_available),
        .stream_pin_endpoint7_handshake(endpoint_i4294967295_p9_c0_handshake),
        .stream_pin_endpoint7_consume(operator6_endpoint7_consume),
        .stream_pin_endpoint7_drained(endpoint_i4294967295_p9_c0_drained),
        .stream_pin_endpoint7_valid(endpoint_i4294967295_p9_c0_valid),
        .stream_pin_endpoint7_ready(operator6_endpoint7_ready),
        .stream_pin_endpoint7_reserved(operator6_endpoint7_reserved),
        .stream_pin_endpoint7_quota(operator6_endpoint7_quota),
        .stream_pin_endpoint7_enqueue(operator6_endpoint7_enqueue),
        .stream_pin_endpoint7_release(operator6_endpoint7_release),
        .stream_pin_endpoint7_publication(operator6_endpoint7_publication),
        .stream_pin_endpoint7_field0(operator6_endpoint7_field0),
        .stream_pin_endpoint8_available(endpoint_i4294967295_p10_c0_available),
        .stream_pin_endpoint8_handshake(endpoint_i4294967295_p10_c0_handshake),
        .stream_pin_endpoint8_consume(operator6_endpoint8_consume),
        .stream_pin_endpoint8_drained(endpoint_i4294967295_p10_c0_drained),
        .stream_pin_endpoint8_valid(endpoint_i4294967295_p10_c0_valid),
        .stream_pin_endpoint8_ready(operator6_endpoint8_ready),
        .stream_pin_endpoint8_reserved(operator6_endpoint8_reserved),
        .stream_pin_endpoint8_quota(operator6_endpoint8_quota),
        .stream_pin_endpoint8_enqueue(operator6_endpoint8_enqueue),
        .stream_pin_endpoint8_release(operator6_endpoint8_release),
        .stream_pin_endpoint8_publication(operator6_endpoint8_publication),
        .stream_pin_endpoint8_field0(operator6_endpoint8_field0)
    );
    assign endpoint_i0_p1_c0_producer_reserved = operator0_endpoint1_reserved;
    assign endpoint_i0_p1_c0_producer_quota = operator0_endpoint1_quota;
    assign endpoint_i0_p1_c0_producer_enqueue = operator0_endpoint1_enqueue;
    assign endpoint_i0_p1_c0_producer_field0 = operator0_endpoint1_field0;
    assign endpoint_i0_p1_c0_producer_field1 = operator0_endpoint1_field1;
    assign endpoint_i0_p1_c0_producer_field2 = operator0_endpoint1_field2;
    assign endpoint_i0_p1_c0_producer_reserved_next = operator0_endpoint1_reserved_next;
    assign endpoint_i0_p1_c0_producer_quota_next = operator0_endpoint1_quota_next;
    assign endpoint_i1_p2_c0_producer_reserved = operator1_endpoint2_reserved;
    assign endpoint_i1_p2_c0_producer_quota = operator1_endpoint2_quota;
    assign endpoint_i1_p2_c0_producer_enqueue = operator1_endpoint2_enqueue;
    assign endpoint_i1_p2_c0_producer_field0 = operator1_endpoint2_field0;
    assign endpoint_i1_p2_c0_producer_field1 = operator1_endpoint2_field1;
    assign endpoint_i1_p2_c0_producer_field2 = operator1_endpoint2_field2;
    assign endpoint_i1_p2_c0_producer_field3 = operator1_endpoint2_field3;
    assign endpoint_i1_p2_c0_producer_reserved_next = operator1_endpoint2_reserved_next;
    assign endpoint_i1_p2_c0_producer_quota_next = operator1_endpoint2_quota_next;
    assign endpoint_i2_p1_c0_producer_reserved = operator2_endpoint1_reserved;
    assign endpoint_i2_p1_c0_producer_quota = operator2_endpoint1_quota;
    assign endpoint_i2_p1_c0_producer_enqueue = operator2_endpoint1_enqueue;
    assign endpoint_i2_p1_c0_producer_field0 = operator2_endpoint1_field0;
    assign endpoint_i2_p1_c0_producer_field1 = operator2_endpoint1_field1;
    assign endpoint_i2_p1_c0_producer_field2 = operator2_endpoint1_field2;
    assign endpoint_i2_p1_c0_producer_reserved_next = operator2_endpoint1_reserved_next;
    assign endpoint_i2_p1_c0_producer_quota_next = operator2_endpoint1_quota_next;
    assign endpoint_i3_p1_c0_producer_reserved = operator3_endpoint1_reserved;
    assign endpoint_i3_p1_c0_producer_quota = operator3_endpoint1_quota;
    assign endpoint_i3_p1_c0_producer_enqueue = operator3_endpoint1_enqueue;
    assign endpoint_i3_p1_c0_producer_field0 = operator3_endpoint1_field0;
    assign endpoint_i3_p1_c0_producer_field1 = operator3_endpoint1_field1;
    assign endpoint_i3_p1_c0_producer_reserved_next = operator3_endpoint1_reserved_next;
    assign endpoint_i3_p1_c0_producer_quota_next = operator3_endpoint1_quota_next;
    assign endpoint_i4_p1_c0_producer_reserved = operator4_endpoint1_reserved;
    assign endpoint_i4_p1_c0_producer_quota = operator4_endpoint1_quota;
    assign endpoint_i4_p1_c0_producer_enqueue = operator4_endpoint1_enqueue;
    assign endpoint_i4_p1_c0_producer_field0 = operator4_endpoint1_field0;
    assign endpoint_i4_p1_c0_producer_reserved_next = operator4_endpoint1_reserved_next;
    assign endpoint_i4_p1_c0_producer_quota_next = operator4_endpoint1_quota_next;
    assign endpoint_i1_p3_c0_producer_reserved = operator1_endpoint3_reserved;
    assign endpoint_i1_p3_c0_producer_quota = operator1_endpoint3_quota;
    assign endpoint_i1_p3_c0_producer_enqueue = operator1_endpoint3_enqueue;
    assign endpoint_i1_p3_c0_producer_field0 = operator1_endpoint3_field0;
    assign endpoint_i1_p3_c0_producer_reserved_next = operator1_endpoint3_reserved_next;
    assign endpoint_i1_p3_c0_producer_quota_next = operator1_endpoint3_quota_next;
    assign endpoint_i0_p1_c0_peer = operator1_endpoint0_ready;
    assign endpoint_i1_p2_c0_peer = operator2_endpoint0_ready;
    assign endpoint_i2_p1_c0_peer = operator3_endpoint0_ready;
    assign endpoint_i3_p1_c0_peer = operator4_endpoint0_ready;
    assign endpoint_i4_p1_c0_peer = operator5_endpoint0_ready;
    assign endpoint_i1_p3_c0_peer = operator6_endpoint1_ready;
    // Architectural write networks (one-hot per context row)

    always @(posedge clk) begin
    end
    assign reset_ready = operator2_reset_ready;
    assign running_q = (rst_n & operator2_reset_ready);
    assign done_q = 0;
    assign accept_start = 0;
    assign service0_active = 1'd1;
    assign service1_active = 1'd1;
    assign service2_active = 1'd1;
    assign service3_active = 1'd1;
    assign service4_active = 1'd1;
    assign service5_active = 1'd1;
    assign service6_active = 1'd1;
    assign endpoint0_ready = operator0_endpoint0_ready;
    assign endpoint1_ready = operator6_endpoint0_ready;
    always @(posedge clk) begin
        if (!rst_n) service0_launch_q <= 1'd0;
        else service0_launch_q <= running_q;
        if (!rst_n) service1_launch_q <= 1'd0;
        else service1_launch_q <= running_q;
        if (!rst_n) service2_launch_q <= 1'd0;
        else service2_launch_q <= running_q;
        if (!rst_n) service3_launch_q <= 1'd0;
        else service3_launch_q <= running_q;
        if (!rst_n) service4_launch_q <= 1'd0;
        else service4_launch_q <= running_q;
        if (!rst_n) service5_launch_q <= 1'd0;
        else service5_launch_q <= running_q;
        if (!rst_n) service6_launch_q <= 1'd0;
        else service6_launch_q <= running_q;
    end
    assign endpoint_i4294967295_p2_c0_valid = endpoint_i4294967295_p2_c0_occupancy;
    assign endpoint_i4294967295_p2_c0_available = 1'd1;
    assign endpoint_i4294967295_p2_c0_handshake = endpoint_i4294967295_p2_c0_occupancy;
    assign endpoint_i4294967295_p2_c0_enqueue = operator1_endpoint1_enqueue;
    assign endpoint_i4294967295_p2_c0_drained = ((!endpoint_i4294967295_p2_c0_occupancy) & (!operator1_endpoint1_reserved));
    assign endpoint_i4294967295_p2_c0_enqueue_field0 = operator1_endpoint1_field0;
    assign endpoint_i4294967295_p3_c0_valid = endpoint_i4294967295_p3_c0_occupancy;
    assign endpoint_i4294967295_p3_c0_available = 1'd1;
    assign endpoint_i4294967295_p3_c0_handshake = endpoint_i4294967295_p3_c0_occupancy;
    assign endpoint_i4294967295_p3_c0_enqueue = operator5_endpoint1_enqueue;
    assign endpoint_i4294967295_p3_c0_drained = ((!endpoint_i4294967295_p3_c0_occupancy) & (!(|operator5_endpoint1_reserved)));
    assign endpoint_i4294967295_p3_c0_enqueue_field0 = operator5_endpoint1_field0;
    assign endpoint_i4294967295_p4_c0_valid = endpoint_i4294967295_p4_c0_occupancy;
    assign endpoint_i4294967295_p4_c0_available = 1'd1;
    assign endpoint_i4294967295_p4_c0_handshake = endpoint_i4294967295_p4_c0_occupancy;
    assign endpoint_i4294967295_p4_c0_enqueue = operator6_endpoint2_enqueue;
    assign endpoint_i4294967295_p4_c0_drained = ((!endpoint_i4294967295_p4_c0_occupancy) & (!(|operator6_endpoint2_reserved)));
    assign endpoint_i4294967295_p4_c0_enqueue_field0 = operator6_endpoint2_field0;
    assign endpoint_i4294967295_p5_c0_valid = endpoint_i4294967295_p5_c0_occupancy;
    assign endpoint_i4294967295_p5_c0_available = 1'd1;
    assign endpoint_i4294967295_p5_c0_handshake = endpoint_i4294967295_p5_c0_occupancy;
    assign endpoint_i4294967295_p5_c0_enqueue = operator6_endpoint3_enqueue;
    assign endpoint_i4294967295_p5_c0_drained = ((!endpoint_i4294967295_p5_c0_occupancy) & (!(|operator6_endpoint3_reserved)));
    assign endpoint_i4294967295_p5_c0_enqueue_field0 = operator6_endpoint3_field0;
    assign endpoint_i4294967295_p6_c0_valid = endpoint_i4294967295_p6_c0_occupancy;
    assign endpoint_i4294967295_p6_c0_available = 1'd1;
    assign endpoint_i4294967295_p6_c0_handshake = endpoint_i4294967295_p6_c0_occupancy;
    assign endpoint_i4294967295_p6_c0_enqueue = operator6_endpoint4_enqueue;
    assign endpoint_i4294967295_p6_c0_drained = ((!endpoint_i4294967295_p6_c0_occupancy) & (!(|operator6_endpoint4_reserved)));
    assign endpoint_i4294967295_p6_c0_enqueue_field0 = operator6_endpoint4_field0;
    assign endpoint_i4294967295_p7_c0_valid = endpoint_i4294967295_p7_c0_occupancy;
    assign endpoint_i4294967295_p7_c0_available = 1'd1;
    assign endpoint_i4294967295_p7_c0_handshake = endpoint_i4294967295_p7_c0_occupancy;
    assign endpoint_i4294967295_p7_c0_enqueue = operator6_endpoint5_enqueue;
    assign endpoint_i4294967295_p7_c0_drained = ((!endpoint_i4294967295_p7_c0_occupancy) & (!(|operator6_endpoint5_reserved)));
    assign endpoint_i4294967295_p7_c0_enqueue_field0 = operator6_endpoint5_field0;
    assign endpoint_i4294967295_p8_c0_valid = endpoint_i4294967295_p8_c0_occupancy;
    assign endpoint_i4294967295_p8_c0_available = 1'd1;
    assign endpoint_i4294967295_p8_c0_handshake = endpoint_i4294967295_p8_c0_occupancy;
    assign endpoint_i4294967295_p8_c0_enqueue = operator6_endpoint6_enqueue;
    assign endpoint_i4294967295_p8_c0_drained = ((!endpoint_i4294967295_p8_c0_occupancy) & (!operator6_endpoint6_reserved));
    assign endpoint_i4294967295_p8_c0_enqueue_field0 = operator6_endpoint6_field0;
    assign endpoint_i4294967295_p9_c0_valid = endpoint_i4294967295_p9_c0_occupancy;
    assign endpoint_i4294967295_p9_c0_available = 1'd1;
    assign endpoint_i4294967295_p9_c0_handshake = endpoint_i4294967295_p9_c0_occupancy;
    assign endpoint_i4294967295_p9_c0_enqueue = operator6_endpoint7_enqueue;
    assign endpoint_i4294967295_p9_c0_drained = ((!endpoint_i4294967295_p9_c0_occupancy) & (!operator6_endpoint7_reserved));
    assign endpoint_i4294967295_p9_c0_enqueue_field0 = operator6_endpoint7_field0;
    assign endpoint_i4294967295_p10_c0_valid = endpoint_i4294967295_p10_c0_occupancy;
    assign endpoint_i4294967295_p10_c0_available = 1'd1;
    assign endpoint_i4294967295_p10_c0_handshake = endpoint_i4294967295_p10_c0_occupancy;
    assign endpoint_i4294967295_p10_c0_enqueue = operator6_endpoint8_enqueue;
    assign endpoint_i4294967295_p10_c0_drained = ((!endpoint_i4294967295_p10_c0_occupancy) & (!(|operator6_endpoint8_reserved)));
    assign endpoint_i4294967295_p10_c0_enqueue_field0 = operator6_endpoint8_field0;
    assign ret_q = 0;
endmodule

