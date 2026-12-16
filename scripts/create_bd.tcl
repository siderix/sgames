# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
# Creates and validates the PYNQ-Z2 SGAMES Vivado Block Design (`pynq_z2_sgames`).

set design_name pynq_z2_sgames

proc sgames_bd_obj {command name} {
    set objects [$command -quiet $name]
    if {[llength $objects] != 1} { error "expected one $command endpoint: $name" }
    return $objects
}

create_bd_design $design_name
current_bd_design $design_name

if {[package vcompare [version -short] {2022.1}] < 0} {
    error "PYNQ-Z2 SGAMES requires Vivado 2022.1 or newer; running [version -short]"
}

set required_ips [list \
    {siderix.io:siderix:sgames_core:1.0} \
    {siderix.io:siderix:sgames_video:1.0} \
    {xilinx.com:ip:axi_gpio:2.0} \
    {xilinx.com:ip:clk_wiz:6.0} \
    {xilinx.com:ip:proc_sys_reset:5.0} \
    {xilinx.com:ip:processing_system7:5.5} \
    {xilinx.com:ip:smartconnect:1.0} \
    {xilinx.com:ip:xlconcat:2.1} \
    {xilinx.com:ip:xlconstant:1.1} \
    {xilinx.com:ip:xlslice:1.0} \
]
set missing_ips [list]
foreach ip_vlnv $required_ips {
    if {[get_ipdefs -all $ip_vlnv] eq ""} { lappend missing_ips $ip_vlnv }
}
if {[llength $missing_ips] != 0} { error "Missing IP definitions: $missing_ips" }

# Top-level board ports
set DDR         [create_bd_intf_port -mode Master -vlnv xilinx.com:interface:ddrx_rtl:1.0 DDR]
set FIXED_IO    [create_bd_intf_port -mode Master -vlnv xilinx.com:display_processing_system7:fixedio_rtl:1.0 FIXED_IO]
set HDMI_CLK_N  [create_bd_port -dir O HDMI_CLK_N]
set HDMI_CLK_P  [create_bd_port -dir O HDMI_CLK_P]
set HDMI_DATA_N [create_bd_port -dir O -from 2 -to 0 HDMI_DATA_N]
set HDMI_DATA_P [create_bd_port -dir O -from 2 -to 0 HDMI_DATA_P]
set LED         [create_bd_port -dir O -from 3 -to 0 LED]
set PB_0        [create_bd_port -dir I PB_0]
set PB_1        [create_bd_port -dir I PB_1]
set PB_2        [create_bd_port -dir I PB_2]
set PB_3        [create_bd_port -dir I PB_3]
set RGBLED      [create_bd_port -dir O -from 5 -to 0 RGBLED]
set SW_0        [create_bd_port -dir I SW_0]
set SW_1        [create_bd_port -dir I SW_1]

# Processing system, MMCM (74.250 MHz / 371.250 MHz), resets, SmartConnect
set ps            [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7:5.5 ps]
set vid_clk       [create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz:6.0 vid_clk]
set sys_rst       [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 sys_rst]
set core_rst_proc [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 core_rst_proc]
set ctrl_ic       [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 ctrl_ic]

# SGAMES kernels + thin physical/CDC leaf modules
set sgames_core    [create_bd_cell -type ip -vlnv siderix.io:siderix:sgames_core:1.0 sgames_core]
set sgames_video   [create_bd_cell -type ip -vlnv siderix.io:siderix:sgames_video:1.0 sgames_video]
set hdmi_serdes    [create_bd_cell -type module -reference sgames_hdmi_serdes hdmi_serdes]
set btn_sync       [create_bd_cell -type module -reference sgames_gpio_sync4 btn_sync]
set sw_sync        [create_bd_cell -type module -reference sgames_gpio_sync4 sw_sync]
set stat0_latch    [create_bd_cell -type module -reference sgames_axis_latch stat0_latch]
set stat1_latch    [create_bd_cell -type module -reference sgames_axis_latch stat1_latch]
set stat2_latch    [create_bd_cell -type module -reference sgames_axis_latch stat2_latch]
set stat3_latch    [create_bd_cell -type module -reference sgames_axis_latch stat3_latch]
set perf_latch     [create_bd_cell -type module -reference sgames_axis_latch perf_latch]
set board_io_latch [create_bd_cell -type module -reference sgames_axis_latch board_io_latch]
set leds_latch     [create_bd_cell -type module -reference sgames_axis_latch leds_latch]

# Standard Xilinx AXI-Lite GPIOs (0x4120_0000 .. 0x4124_FFFF)
set kbd_gpio   [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 kbd_gpio]
set sys_gpio   [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 sys_gpio]
set stat_gpio0 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 stat_gpio0]
set stat_gpio1 [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 stat_gpio1]
set perf_gpio  [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 perf_gpio]

# Constant/slice glue
set ver_const    [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 ver_const]
set zero1        [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 zero1]
set zero31       [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 zero31]
set soft_rst_bit [create_bd_cell -type ip -vlnv xilinx.com:ip:xlslice:1.0 soft_rst_bit]
set soft_rst_pad [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 soft_rst_pad]
set led_slice    [create_bd_cell -type ip -vlnv xilinx.com:ip:xlslice:1.0 led_slice]
set rgbled_slice [create_bd_cell -type ip -vlnv xilinx.com:ip:xlslice:1.0 rgbled_slice]

# Apply TUL PYNQ-Z2 PS7 preset and configure IP blocks
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 -config {apply_board_preset 1} [get_bd_cells ps]
set_property -dict [list \
    CONFIG.PCW_EN_CLK0_PORT {1} \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100.000000} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {0} \
] $ps

set_property -dict [list \
    CONFIG.PRIMITIVE {MMCM} \
    CONFIG.PRIM_SOURCE {No_buffer} \
    CONFIG.PRIM_IN_FREQ {100.000} \
    CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {74.250} \
    CONFIG.CLKOUT2_USED {true} \
    CONFIG.CLKOUT2_REQUESTED_OUT_FREQ {371.250} \
    CONFIG.USE_LOCKED {true} \
    CONFIG.USE_RESET {true} \
    CONFIG.RESET_TYPE {ACTIVE_LOW} \
] $vid_clk

set_property -dict [list CONFIG.C_AUX_RESET_HIGH {1}] $sys_rst
set_property -dict [list CONFIG.C_AUX_RESET_HIGH {1}] $core_rst_proc
set_property -dict [list CONFIG.NUM_CLKS {1} CONFIG.NUM_MI {5} CONFIG.NUM_SI {1}] $ctrl_ic

set_property -dict [list CONFIG.FREQ_HZ {74250000}] $btn_sync
set_property -dict [list CONFIG.FREQ_HZ {74250000}] $sw_sync
foreach c [list $stat0_latch $stat1_latch $stat2_latch $stat3_latch $perf_latch $board_io_latch] {
    set_property -dict [list CONFIG.DATA_BITS {32} CONFIG.OUT_BITS {32}] $c
}
set_property -dict [list CONFIG.DATA_BITS {32} CONFIG.OUT_BITS {10}] $leds_latch

set_property -dict [list \
    CONFIG.C_IS_DUAL {1} CONFIG.C_GPIO_WIDTH {32} CONFIG.C_GPIO2_WIDTH {32} \
    CONFIG.C_ALL_OUTPUTS {1} CONFIG.C_ALL_OUTPUTS_2 {1} \
    CONFIG.C_DOUT_DEFAULT {0x00000000} CONFIG.C_DOUT_DEFAULT_2 {0x00000000} \
] $kbd_gpio
foreach g [list $sys_gpio $stat_gpio0 $stat_gpio1] {
    set_property -dict [list \
        CONFIG.C_IS_DUAL {1} CONFIG.C_GPIO_WIDTH {32} CONFIG.C_GPIO2_WIDTH {32} \
        CONFIG.C_ALL_INPUTS {1} CONFIG.C_ALL_INPUTS_2 {1} \
    ] $g
}
set_property -dict [list CONFIG.C_IS_DUAL {0} CONFIG.C_GPIO_WIDTH {32} CONFIG.C_ALL_INPUTS {1}] $perf_gpio

set_property -dict [list CONFIG.CONST_VAL {1397166208} CONFIG.CONST_WIDTH {32}] $ver_const
set_property -dict [list CONFIG.CONST_VAL {0} CONFIG.CONST_WIDTH {1}] $zero1
set_property -dict [list CONFIG.CONST_VAL {0} CONFIG.CONST_WIDTH {31}] $zero31
set_property -dict [list CONFIG.DIN_FROM {0} CONFIG.DIN_TO {0} CONFIG.DIN_WIDTH {32}] $soft_rst_bit
set_property -dict [list CONFIG.IN0_WIDTH {1} CONFIG.IN1_WIDTH {31} CONFIG.NUM_PORTS {2}] $soft_rst_pad
set_property -dict [list CONFIG.DIN_FROM {3} CONFIG.DIN_TO {0} CONFIG.DIN_WIDTH {10}] $led_slice
set_property -dict [list CONFIG.DIN_FROM {9} CONFIG.DIN_TO {4} CONFIG.DIN_WIDTH {10}] $rgbled_slice

# Interface connections (AXI-Lite + inter-kernel AXI4-Stream)
connect_bd_intf_net -intf_net ps_M_AXI_GP0 [sgames_bd_obj get_bd_intf_pins ps/M_AXI_GP0] [sgames_bd_obj get_bd_intf_pins ctrl_ic/S00_AXI]
connect_bd_intf_net -intf_net ic_m00 [sgames_bd_obj get_bd_intf_pins ctrl_ic/M00_AXI] [sgames_bd_obj get_bd_intf_pins kbd_gpio/S_AXI]
connect_bd_intf_net -intf_net ic_m01 [sgames_bd_obj get_bd_intf_pins ctrl_ic/M01_AXI] [sgames_bd_obj get_bd_intf_pins sys_gpio/S_AXI]
connect_bd_intf_net -intf_net ic_m02 [sgames_bd_obj get_bd_intf_pins ctrl_ic/M02_AXI] [sgames_bd_obj get_bd_intf_pins stat_gpio0/S_AXI]
connect_bd_intf_net -intf_net ic_m03 [sgames_bd_obj get_bd_intf_pins ctrl_ic/M03_AXI] [sgames_bd_obj get_bd_intf_pins stat_gpio1/S_AXI]
connect_bd_intf_net -intf_net ic_m04 [sgames_bd_obj get_bd_intf_pins ctrl_ic/M04_AXI] [sgames_bd_obj get_bd_intf_pins perf_gpio/S_AXI]

connect_bd_intf_net -intf_net video_tick_to_core [sgames_bd_obj get_bd_intf_pins sgames_video/tick_out] [sgames_bd_obj get_bd_intf_pins sgames_core/tick_in]
connect_bd_intf_net -intf_net core_ppu_to_video  [sgames_bd_obj get_bd_intf_pins sgames_core/ppu_out]   [sgames_bd_obj get_bd_intf_pins sgames_video/ppu_in]
connect_bd_intf_net -intf_net core_stat_to_video [sgames_bd_obj get_bd_intf_pins sgames_core/stat_out]  [sgames_bd_obj get_bd_intf_pins sgames_video/stat_in]
connect_bd_intf_net -intf_net video_tmds_serdes  [sgames_bd_obj get_bd_intf_pins sgames_video/tmds_out] [sgames_bd_obj get_bd_intf_pins hdmi_serdes/s_axis]
connect_bd_intf_net -intf_net video_stat0_latch  [sgames_bd_obj get_bd_intf_pins sgames_video/stat0_out]    [sgames_bd_obj get_bd_intf_pins stat0_latch/s_axis]
connect_bd_intf_net -intf_net video_stat1_latch  [sgames_bd_obj get_bd_intf_pins sgames_video/stat1_out]    [sgames_bd_obj get_bd_intf_pins stat1_latch/s_axis]
connect_bd_intf_net -intf_net video_stat2_latch  [sgames_bd_obj get_bd_intf_pins sgames_video/stat2_out]    [sgames_bd_obj get_bd_intf_pins stat2_latch/s_axis]
connect_bd_intf_net -intf_net video_stat3_latch  [sgames_bd_obj get_bd_intf_pins sgames_video/stat3_out]    [sgames_bd_obj get_bd_intf_pins stat3_latch/s_axis]
connect_bd_intf_net -intf_net video_perf_latch   [sgames_bd_obj get_bd_intf_pins sgames_video/perf_out]     [sgames_bd_obj get_bd_intf_pins perf_latch/s_axis]
connect_bd_intf_net -intf_net video_bio_latch    [sgames_bd_obj get_bd_intf_pins sgames_video/board_io_out] [sgames_bd_obj get_bd_intf_pins board_io_latch/s_axis]
connect_bd_intf_net -intf_net video_leds_latch   [sgames_bd_obj get_bd_intf_pins sgames_video/leds_out]     [sgames_bd_obj get_bd_intf_pins leds_latch/s_axis]

# Clocks and resets (single 74.250 MHz PL domain + 371.250 MHz 5x DDR SERDES clock)
connect_bd_net -net ps_fclk0   [sgames_bd_obj get_bd_pins ps/FCLK_CLK0] [sgames_bd_obj get_bd_pins vid_clk/clk_in1]
connect_bd_net -net ps_rstn0   [sgames_bd_obj get_bd_pins ps/FCLK_RESET0_N] [sgames_bd_obj get_bd_pins vid_clk/resetn] [sgames_bd_obj get_bd_pins sys_rst/ext_reset_in] [sgames_bd_obj get_bd_pins core_rst_proc/ext_reset_in]
connect_bd_net -net vid_locked [sgames_bd_obj get_bd_pins vid_clk/locked] [sgames_bd_obj get_bd_pins sys_rst/dcm_locked] [sgames_bd_obj get_bd_pins core_rst_proc/dcm_locked]
connect_bd_net -net pix_clk \
    [sgames_bd_obj get_bd_pins vid_clk/clk_out1] [sgames_bd_obj get_bd_pins ps/M_AXI_GP0_ACLK] \
    [sgames_bd_obj get_bd_pins sys_rst/slowest_sync_clk] [sgames_bd_obj get_bd_pins core_rst_proc/slowest_sync_clk] \
    [sgames_bd_obj get_bd_pins ctrl_ic/aclk] [sgames_bd_obj get_bd_pins kbd_gpio/s_axi_aclk] \
    [sgames_bd_obj get_bd_pins sys_gpio/s_axi_aclk] [sgames_bd_obj get_bd_pins stat_gpio0/s_axi_aclk] \
    [sgames_bd_obj get_bd_pins stat_gpio1/s_axi_aclk] [sgames_bd_obj get_bd_pins perf_gpio/s_axi_aclk] \
    [sgames_bd_obj get_bd_pins btn_sync/clk] [sgames_bd_obj get_bd_pins sw_sync/clk] \
    [sgames_bd_obj get_bd_pins sgames_core/clk] [sgames_bd_obj get_bd_pins sgames_video/clk] \
    [sgames_bd_obj get_bd_pins hdmi_serdes/clk_pix] \
    [sgames_bd_obj get_bd_pins stat0_latch/clk] [sgames_bd_obj get_bd_pins stat1_latch/clk] \
    [sgames_bd_obj get_bd_pins stat2_latch/clk] [sgames_bd_obj get_bd_pins stat3_latch/clk] \
    [sgames_bd_obj get_bd_pins perf_latch/clk] [sgames_bd_obj get_bd_pins board_io_latch/clk] \
    [sgames_bd_obj get_bd_pins leds_latch/clk]
connect_bd_net -net ser_clk [sgames_bd_obj get_bd_pins vid_clk/clk_out2] [sgames_bd_obj get_bd_pins hdmi_serdes/clk_ser]
connect_bd_net -net sys_aresetn \
    [sgames_bd_obj get_bd_pins sys_rst/peripheral_aresetn] [sgames_bd_obj get_bd_pins ctrl_ic/aresetn] \
    [sgames_bd_obj get_bd_pins kbd_gpio/s_axi_aresetn] [sgames_bd_obj get_bd_pins sys_gpio/s_axi_aresetn] \
    [sgames_bd_obj get_bd_pins stat_gpio0/s_axi_aresetn] [sgames_bd_obj get_bd_pins stat_gpio1/s_axi_aresetn] \
    [sgames_bd_obj get_bd_pins perf_gpio/s_axi_aresetn] \
    [sgames_bd_obj get_bd_pins btn_sync/rst_n] [sgames_bd_obj get_bd_pins sw_sync/rst_n] \
    [sgames_bd_obj get_bd_pins sgames_video/rst_n] \
    [sgames_bd_obj get_bd_pins stat0_latch/rst_n] [sgames_bd_obj get_bd_pins stat1_latch/rst_n] \
    [sgames_bd_obj get_bd_pins stat2_latch/rst_n] [sgames_bd_obj get_bd_pins stat3_latch/rst_n] \
    [sgames_bd_obj get_bd_pins perf_latch/rst_n] [sgames_bd_obj get_bd_pins board_io_latch/rst_n] \
    [sgames_bd_obj get_bd_pins leds_latch/rst_n]
connect_bd_net -net sys_rst_hi   [sgames_bd_obj get_bd_pins sys_rst/peripheral_reset] [sgames_bd_obj get_bd_pins hdmi_serdes/rst]
connect_bd_net -net core_aresetn [sgames_bd_obj get_bd_pins core_rst_proc/peripheral_aresetn] [sgames_bd_obj get_bd_pins sgames_core/rst_n]
connect_bd_net -net core_rst_hi  [sgames_bd_obj get_bd_pins core_rst_proc/peripheral_reset] [sgames_bd_obj get_bd_pins soft_rst_pad/In0]

# Control, telemetry, board I/O, and HDMI nets
connect_bd_net -net const_zero1    [sgames_bd_obj get_bd_pins zero1/dout] [sgames_bd_obj get_bd_pins sys_rst/aux_reset_in] [sgames_bd_obj get_bd_pins sys_rst/mb_debug_sys_rst] [sgames_bd_obj get_bd_pins core_rst_proc/mb_debug_sys_rst] [sgames_bd_obj get_bd_pins sw_sync/in_2] [sgames_bd_obj get_bd_pins sw_sync/in_3]
connect_bd_net -net const_zero31   [sgames_bd_obj get_bd_pins zero31/dout] [sgames_bd_obj get_bd_pins soft_rst_pad/In1]
connect_bd_net -net key_state_w    [sgames_bd_obj get_bd_pins kbd_gpio/gpio_io_o] [sgames_bd_obj get_bd_pins sgames_video/in_param_0]
connect_bd_net -net ctrl_reg_w     [sgames_bd_obj get_bd_pins kbd_gpio/gpio2_io_o] [sgames_bd_obj get_bd_pins soft_rst_bit/Din]
connect_bd_net -net soft_rst_req   [sgames_bd_obj get_bd_pins soft_rst_bit/Dout] [sgames_bd_obj get_bd_pins core_rst_proc/aux_reset_in]
connect_bd_net -net core_soft_rst  [sgames_bd_obj get_bd_pins soft_rst_pad/dout] [sgames_bd_obj get_bd_pins sgames_video/in_param_1]
connect_bd_net -net ver_w          [sgames_bd_obj get_bd_pins ver_const/dout] [sgames_bd_obj get_bd_pins sys_gpio/gpio_io_i]
connect_bd_net -net board_io_w     [sgames_bd_obj get_bd_pins board_io_latch/data_out] [sgames_bd_obj get_bd_pins sys_gpio/gpio2_io_i]
connect_bd_net -net stat0_w        [sgames_bd_obj get_bd_pins stat0_latch/data_out] [sgames_bd_obj get_bd_pins stat_gpio0/gpio_io_i]
connect_bd_net -net stat1_w        [sgames_bd_obj get_bd_pins stat1_latch/data_out] [sgames_bd_obj get_bd_pins stat_gpio0/gpio2_io_i]
connect_bd_net -net stat2_w        [sgames_bd_obj get_bd_pins stat2_latch/data_out] [sgames_bd_obj get_bd_pins stat_gpio1/gpio_io_i]
connect_bd_net -net stat3_w        [sgames_bd_obj get_bd_pins stat3_latch/data_out] [sgames_bd_obj get_bd_pins stat_gpio1/gpio2_io_i]
connect_bd_net -net perf_w         [sgames_bd_obj get_bd_pins perf_latch/data_out] [sgames_bd_obj get_bd_pins perf_gpio/gpio_io_i]
connect_bd_net -net pb0            [sgames_bd_obj get_bd_ports PB_0] [sgames_bd_obj get_bd_pins btn_sync/in_0]
connect_bd_net -net pb1            [sgames_bd_obj get_bd_ports PB_1] [sgames_bd_obj get_bd_pins btn_sync/in_1]
connect_bd_net -net pb2            [sgames_bd_obj get_bd_ports PB_2] [sgames_bd_obj get_bd_pins btn_sync/in_2]
connect_bd_net -net pb3            [sgames_bd_obj get_bd_ports PB_3] [sgames_bd_obj get_bd_pins btn_sync/in_3]
connect_bd_net -net btn_val        [sgames_bd_obj get_bd_pins btn_sync/value] [sgames_bd_obj get_bd_pins sgames_video/in_param_2]
connect_bd_net -net sw0            [sgames_bd_obj get_bd_ports SW_0] [sgames_bd_obj get_bd_pins sw_sync/in_0]
connect_bd_net -net sw1            [sgames_bd_obj get_bd_ports SW_1] [sgames_bd_obj get_bd_pins sw_sync/in_1]
connect_bd_net -net sw_val         [sgames_bd_obj get_bd_pins sw_sync/value] [sgames_bd_obj get_bd_pins sgames_video/in_param_3]
connect_bd_net -net leds_packed    [sgames_bd_obj get_bd_pins leds_latch/data_out] [sgames_bd_obj get_bd_pins led_slice/Din] [sgames_bd_obj get_bd_pins rgbled_slice/Din]
connect_bd_net -net led_out        [sgames_bd_obj get_bd_pins led_slice/Dout] [sgames_bd_obj get_bd_ports LED]
connect_bd_net -net rgbled_out     [sgames_bd_obj get_bd_pins rgbled_slice/Dout] [sgames_bd_obj get_bd_ports RGBLED]
connect_bd_net -net hdmi_cp        [sgames_bd_obj get_bd_pins hdmi_serdes/hdmi_clk_p] [sgames_bd_obj get_bd_ports HDMI_CLK_P]
connect_bd_net -net hdmi_cn        [sgames_bd_obj get_bd_pins hdmi_serdes/hdmi_clk_n] [sgames_bd_obj get_bd_ports HDMI_CLK_N]
connect_bd_net -net hdmi_dp        [sgames_bd_obj get_bd_pins hdmi_serdes/hdmi_data_p] [sgames_bd_obj get_bd_ports HDMI_DATA_P]
connect_bd_net -net hdmi_dn        [sgames_bd_obj get_bd_pins hdmi_serdes/hdmi_data_n] [sgames_bd_obj get_bd_ports HDMI_DATA_N]

# AXI-Lite register address map (matches `sw/sgames_kbd.py` `.hwh` schema)
assign_bd_address -offset 0x41200000 -range 0x10000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs kbd_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0x41210000 -range 0x10000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs sys_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0x41220000 -range 0x10000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs stat_gpio0/S_AXI/Reg] -force
assign_bd_address -offset 0x41230000 -range 0x10000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs stat_gpio1/S_AXI/Reg] -force
assign_bd_address -offset 0x41240000 -range 0x10000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs perf_gpio/S_AXI/Reg] -force

validate_bd_design
save_bd_design
