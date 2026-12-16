#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
# Standalone SGAMES RTL simulation runner (Vivado Xsim or Icarus Verilog).
#
# Usage:
#   ./sim/run_sim.sh                  # Full 1920x1080p30 frame via Vivado xsim
#   ./sim/run_sim.sh smoke            # Fast 4-line smoke check via Vivado xsim
#   ./sim/run_sim.sh iverilog         # Fast 4-line smoke check via Icarus Verilog
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MODE="${1:-full}"
WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/sgames_sim.XXXXXX")"
trap 'rm -rf "${WORK_DIR}"' EXIT

RTL_SRCS=(
    "${REPO_ROOT}/rtl/sgames_core.v"
    "${REPO_ROOT}/rtl/sgames_video.v"
    "${REPO_ROOT}/rtl/sgames_axis_latch.v"
    "${REPO_ROOT}/rtl/sgames_gpio_sync4.v"
    "${SCRIPT_DIR}/tb_sgames_standalone.sv"
)

cd "${WORK_DIR}"

case "${MODE}" in
    full|smoke)
        if ! command -v xvlog >/dev/null 2>&1; then
            echo "Error: Vivado 'xvlog' not found on PATH. Source Vivado settings64.sh or run './sim/run_sim.sh iverilog'." >&2
            exit 1
        fi
        xvlog -sv "${RTL_SRCS[@]}" > xvlog.log 2>&1
        xelab -mt 4 -O2 -relax tb_sgames_standalone -s snap_standalone > xelab.log 2>&1
        EXTRA_ARGS=()
        if [[ "${MODE}" == "smoke" ]]; then
            EXTRA_ARGS+=(-testplusarg "FAST_SMOKE=1")
        fi
        xsim snap_standalone -R -onerror quit "${EXTRA_ARGS[@]}" </dev/null | tee xsim.log
        if [[ "${MODE}" == "smoke" ]]; then
            grep -q "PASS SGAMES_STANDALONE_SMOKE" xsim.log
        else
            grep -q "PASS SGAMES_STANDALONE_1080P30" xsim.log
        fi
        ;;
    iverilog)
        if ! command -v iverilog >/dev/null 2>&1; then
            echo "Error: 'iverilog' not found on PATH." >&2
            exit 1
        fi
        iverilog -g2012 -o sim.vvp "${RTL_SRCS[@]}"
        vvp sim.vvp +FAST_SMOKE=1 | tee iverilog.log
        grep -q "PASS SGAMES_STANDALONE_SMOKE" iverilog.log
        ;;
    *)
        echo "Usage: $0 [full|smoke|iverilog]" >&2
        exit 1
        ;;
esac
