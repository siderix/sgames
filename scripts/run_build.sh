#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
# Standalone Vivado build wrapper for SGAMES on TUL PYNQ-Z2 (`xc7z020clg400-1`).
#
# Usage:
#   ./scripts/run_build.sh [output_dir] [validate|synth|route|bitstream]
#
# Environment variables:
#   VIVADO_BIN          Path to Vivado executable (default: 'vivado' on PATH)
#   VIVADO_JOBS         Parallel Vivado jobs/threads (default: 8)
#   PYNQ_Z2_BOARD_REPO  Directory containing TUL PYNQ-Z2 Vivado board files
#                       (`tul.com.tw:pynq-z2:part0:1.0`) if not installed in Vivado
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
OUT_DIR="${1:-${REPO_ROOT}/build/pynq_z2}"
STAGE="${2:-bitstream}"
VIVADO="${VIVADO_BIN:-vivado}"

if ! command -v "${VIVADO}" >/dev/null 2>&1; then
    echo "Error: Vivado binary '${VIVADO}' not found. Source settings64.sh or set VIVADO_BIN." >&2
    exit 1
fi

mkdir -p "${OUT_DIR}"
OUT_DIR="$(cd "${OUT_DIR}" && pwd)"

echo "Building SGAMES PYNQ-Z2 (stage=${STAGE}, out=${OUT_DIR})"
cd "${OUT_DIR}"
exec "${VIVADO}" -mode batch -nojournal -log "${OUT_DIR}/vivado_build.log" \
    -source "${SCRIPT_DIR}/build_bitstream.tcl" \
    -tclargs "${OUT_DIR}" "${STAGE}"
