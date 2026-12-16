# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
# Standalone Vivado build script for SGAMES on TUL PYNQ-Z2 (`xc7z020clg400-1`).
#
# Usage (via `./scripts/run_build.sh`):
#   vivado -mode batch -nojournal -source scripts/build_bitstream.tcl \
#       -tclargs [output_dir] [validate|synth|route|bitstream]

set script_dir [file dirname [file normalize [info script]]]
set repo_root  [file normalize "$script_dir/.."]

set build_dir [lindex $argv 0]
if {$build_dir eq ""} { set build_dir [file normalize "$repo_root/build/pynq_z2"] }
set build_dir [file normalize $build_dir]

set stage [lindex $argv 1]
if {$stage eq ""} { set stage bitstream }
if {$stage ni {validate synth route bitstream}} {
    error "Unsupported Vivado build stage '$stage' (expected: validate, synth, route, bitstream)"
}

set artifacts_dir [file join $build_dir artifacts]
file mkdir $artifacts_dir
set bd_name pynq_z2_sgames
set project_name sgames_pynq_z2
foreach ext {bit hwh xsa} { file delete -force [file join $artifacts_dir "sgames_pynq_z2.$ext"] }

set vivado_jobs 8
if {[info exists ::env(VIVADO_JOBS)] && $::env(VIVADO_JOBS) ne ""} {
    set vivado_jobs $::env(VIVADO_JOBS)
}
set_param general.maxThreads $vivado_jobs

# Optional TUL PYNQ-Z2 board repository path (if not preinstalled in Vivado)
if {[info exists ::env(PYNQ_Z2_BOARD_REPO)] && $::env(PYNQ_Z2_BOARD_REPO) ne ""} {
    set_param board.repoPaths [list [file normalize $::env(PYNQ_Z2_BOARD_REPO)]]
}

# 1. Package `sgames_core` and `sgames_video` IP blocks
source [file join $script_dir package_ip.tcl]

# 2. Create project targeting TUL PYNQ-Z2 (`xc7z020clg400-1`)
set project_dir [file join $build_dir vivado_project $project_name]
if {[file exists $project_dir]} { file delete -force $project_dir }
create_project $project_name $project_dir -part xc7z020clg400-1 -force
set_property BOARD_PART tul.com.tw:pynq-z2:part0:1.0 [current_project]
set_property target_language Verilog [current_project]
set_property XPM_LIBRARIES {XPM_CDC XPM_FIFO XPM_MEMORY} [current_project]
set_property ip_repo_paths [list [file join $build_dir ip_repo]] [current_project]
update_ip_catalog

foreach xdc_file [lsort [glob -nocomplain [file join $repo_root constraints *.xdc]]] {
    add_files -fileset constrs_1 -norecurse $xdc_file
}
foreach leaf_rtl [list sgames_hdmi_serdes.v sgames_axis_latch.v sgames_gpio_sync4.v] {
    add_files -norecurse [file join $repo_root rtl $leaf_rtl]
}
update_compile_order -fileset sources_1

# 3. Build and validate the Block Design
source [file join $script_dir create_bd.tcl]
if {$stage eq "validate"} {
    puts "SGAMES BD validation complete."
    return
}

set bd_file [get_files -quiet "*${bd_name}.bd"]
if {$bd_file eq ""} { error "Block design file for ${bd_name} was not created." }
generate_target all $bd_file
set wrapper_file [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper_file
set wrapper_top "${bd_name}_wrapper"
set_property top $wrapper_top [current_fileset]
update_compile_order -fileset sources_1

proc report_stage {stage_name} {
    global artifacts_dir
    set dir [file join $artifacts_dir $stage_name]
    file mkdir $dir
    write_checkpoint -force [file join $dir design.dcp]
    report_utilization -hierarchical -file [file join $dir utilization.rpt]
    report_timing_summary -report_unconstrained -check_timing_verbose -file [file join $dir timing_summary.rpt]
    report_cdc -details -file [file join $dir cdc.rpt]
    report_drc -file [file join $dir drc.rpt]
    report_clocks -file [file join $dir clocks.rpt]
    report_clock_interaction -file [file join $dir clock_interaction.rpt]
    set boxes [get_cells -hier -quiet -filter {IS_BLACKBOX == 1}]
    set f [open [file join $dir blackboxes.txt] w]
    puts $f $boxes
    close $f
    if {[llength $boxes]} { error "Unresolved black boxes after $stage_name: $boxes" }
}

# 4. Synthesis
launch_runs synth_1 -jobs $vivado_jobs
wait_on_run synth_1
set synth_status [get_property STATUS [get_runs synth_1]]
if {[string first "synth_design Complete" $synth_status] == -1} { error "synth_1 failed: $synth_status" }
open_run synth_1
report_stage synth
if {$stage eq "synth"} {
    puts "SGAMES synthesis complete."
    return
}
close_design

# 5. Implementation (opt, place, phys_opt, route)
launch_runs impl_1 -to_step route_design -jobs $vivado_jobs
wait_on_run impl_1
set impl_status [get_property STATUS [get_runs impl_1]]
if {[string first "route_design Complete" $impl_status] == -1} { error "impl_1 failed: $impl_status" }
open_run impl_1
report_stage route
if {$stage eq "route"} {
    puts "SGAMES route complete."
    return
}

# Enforce strict timing closure before generating bitstream
set setup_paths [get_timing_paths -delay_type max -max_paths 1]
set hold_paths  [get_timing_paths -delay_type min -max_paths 1]
foreach paths [list $setup_paths $hold_paths] {
    if {[llength $paths] == 0} { error "Timing closure failed: no timing paths found." }
    foreach path $paths {
        set slack [get_property SLACK $path]
        if {![string is double -strict $slack] || $slack < 0} {
            error "Timing closure failed: setup/hold slack $slack ns."
        }
    }
}

# 6. Bitstream, HWH, and XSA export
launch_runs impl_1 -to_step write_bitstream -jobs $vivado_jobs
wait_on_run impl_1
set bit_status [get_property STATUS [get_runs impl_1]]
if {[string first "write_bitstream Complete" $bit_status] == -1} { error "write_bitstream failed: $bit_status" }

set bit_file [file join $project_dir "${project_name}.runs" impl_1 "${wrapper_top}.bit"]
set hwh_file [file join $project_dir "${project_name}.gen" sources_1 bd $bd_name hw_handoff "${bd_name}.hwh"]
if {![file isfile $hwh_file] || [file size $hwh_file] == 0} { error "Hardware handoff (.hwh) missing." }

file copy -force $bit_file [file join $artifacts_dir sgames_pynq_z2.bit]
file copy -force $hwh_file [file join $artifacts_dir sgames_pynq_z2.hwh]
write_hw_platform -fixed -include_bit -force -file [file join $artifacts_dir sgames_pynq_z2.xsa]

puts "SGAMES PYNQ-Z2 build complete:"
puts "  Bitstream: [file join $artifacts_dir sgames_pynq_z2.bit]"
puts "  HWH:       [file join $artifacts_dir sgames_pynq_z2.hwh]"
puts "  XSA:       [file join $artifacts_dir sgames_pynq_z2.xsa]"
