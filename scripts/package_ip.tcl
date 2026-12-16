# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
# Packages `rtl/sgames_core.v` and `rtl/sgames_video.v` as Vivado IP blocks
# (`siderix.io:siderix:sgames_core:1.0` and `siderix.io:siderix:sgames_video:1.0`)
# inside `$build_dir/ip_repo`.

if {![info exists repo_root]} {
    set script_dir [file dirname [file normalize [info script]]]
    set repo_root  [file normalize "$script_dir/.."]
}
if {![info exists build_dir]} {
    set build_dir [file normalize "$repo_root/build/pynq_z2"]
}

proc sgames_add_port_map {bus logical physical} {
    set map [ipx::add_port_map $logical $bus]
    set_property physical_name $physical $map
}

proc sgames_add_bus_param {bus name value} {
    set param [ipx::add_bus_parameter $name $bus]
    set_property value $value $param
}

proc sgames_add_axis {core name mode has_tready} {
    set bus [ipx::add_bus_interface $name $core]
    set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $bus
    set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $bus
    set_property interface_mode $mode $bus
    sgames_add_bus_param $bus TDATA_NUM_BYTES 4
    sgames_add_port_map $bus TDATA  "${name}_tdata"
    sgames_add_port_map $bus TVALID "${name}_tvalid"
    if {$has_tready} {
        sgames_add_port_map $bus TREADY "${name}_tready"
    }
}

proc sgames_package_kernel {repo_root build_dir name assoc_busif axis_specs} {
    set ip_root [file join $build_dir ip_repo $name]
    set ip_proj [file join $build_dir ip_packager_project $name]
    if {[file exists $ip_root]} { file delete -force $ip_root }
    if {[file exists $ip_proj]} { file delete -force $ip_proj }

    create_project "package_${name}" $ip_proj -part xc7z020clg400-1 -force
    set_property target_language Verilog [current_project]

    set ooc_xdc [file join $ip_proj "${name}_ooc.xdc"]
    set fd [open $ooc_xdc w]
    puts $fd {create_clock -name clk -period 13.468013468 [get_ports clk]}
    close $fd
    add_files -fileset constrs_1 -norecurse $ooc_xdc
    set_property USED_IN {synthesis implementation out_of_context} [get_files $ooc_xdc]

    set kernel_rtl [file join $repo_root rtl "${name}.v"]
    add_files -norecurse $kernel_rtl
    set_property file_type SystemVerilog [get_files $kernel_rtl]
    set_property top $name [current_fileset]
    update_compile_order -fileset sources_1

    ipx::package_project -root_dir $ip_root -vendor siderix.io -library siderix -taxonomy /Siderix -import_files -force
    set core [ipx::current_core]
    set_property name $name $core
    set_property version 1.0 $core
    set_property display_name "SGAMES $name" $core

    set clk_bus [ipx::add_bus_interface clk $core]
    set_property abstraction_type_vlnv xilinx.com:signal:clock_rtl:1.0 $clk_bus
    set_property bus_type_vlnv xilinx.com:signal:clock:1.0 $clk_bus
    set_property interface_mode slave $clk_bus
    sgames_add_port_map $clk_bus CLK clk
    sgames_add_bus_param $clk_bus FREQ_HZ 74250000
    sgames_add_bus_param $clk_bus ASSOCIATED_BUSIF $assoc_busif
    sgames_add_bus_param $clk_bus ASSOCIATED_RESET rst_n

    set rst_bus [ipx::add_bus_interface rst_n $core]
    set_property abstraction_type_vlnv xilinx.com:signal:reset_rtl:1.0 $rst_bus
    set_property bus_type_vlnv xilinx.com:signal:reset:1.0 $rst_bus
    set_property interface_mode slave $rst_bus
    sgames_add_port_map $rst_bus RST rst_n
    sgames_add_bus_param $rst_bus POLARITY ACTIVE_LOW

    foreach spec $axis_specs {
        lassign $spec bname bmode has_rdy
        sgames_add_axis $core $bname $bmode $has_rdy
    }

    ipx::update_checksums $core
    ipx::check_integrity $core
    ipx::save_core $core
    close_project
    puts "Packaged IP: $ip_root/component.xml"
}

sgames_package_kernel $repo_root $build_dir sgames_core \
    {ppu_out:stat_out:tick_in} \
    {
        {ppu_out  master 1}
        {stat_out master 1}
        {tick_in  slave  1}
    }

sgames_package_kernel $repo_root $build_dir sgames_video \
    {tick_out:tmds_out:stat0_out:stat1_out:stat2_out:stat3_out:perf_out:board_io_out:leds_out:ppu_in:stat_in} \
    {
        {tick_out     master 0}
        {tmds_out     master 0}
        {stat0_out    master 0}
        {stat1_out    master 0}
        {stat2_out    master 0}
        {stat3_out    master 0}
        {perf_out     master 0}
        {board_io_out master 0}
        {leds_out     master 0}
        {ppu_in       slave  1}
        {stat_in      slave  1}
    }
