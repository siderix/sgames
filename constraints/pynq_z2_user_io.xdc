# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
# TUL PYNQ-Z2 onboard switches and pushbuttons (synchronized by ASYNC_REG 2-FF chains)

set_property -dict {PACKAGE_PIN M20 IOSTANDARD LVCMOS33} [get_ports SW_0]
set_property -dict {PACKAGE_PIN M19 IOSTANDARD LVCMOS33} [get_ports SW_1]
set_property -dict {PACKAGE_PIN D19 IOSTANDARD LVCMOS33} [get_ports PB_0]
set_property -dict {PACKAGE_PIN D20 IOSTANDARD LVCMOS33} [get_ports PB_1]
set_property -dict {PACKAGE_PIN L20 IOSTANDARD LVCMOS33} [get_ports PB_2]
set_property -dict {PACKAGE_PIN L19 IOSTANDARD LVCMOS33} [get_ports PB_3]
set_false_path -from [get_ports {SW_0 SW_1 PB_0 PB_1 PB_2 PB_3}]
