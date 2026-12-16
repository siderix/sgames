# Contributing to SGAMES

Thank you for your interest in contributing to **SGAMES** (*Siderix Games*).

## Licensing of Contributions

- **Outbound repository license:** RTL, testbenches, build scripts, constraints, host utilities, and documentation are distributed under **`GPL-3.0-or-later`** (see [LICENSE](LICENSE)).
- **Clean-room policy:** Keep all game titles, pixel art, fonts, and identifiers clean-room and free of third-party trademarks or copyrighted game assets.
- **Headers:** Every authored source file must include:
  - `SPDX-License-Identifier: GPL-3.0-or-later`
  - `Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>`
- **Inbound contributions:** Include a [DCO 1.1](https://developercertificate.org/) `Signed-off-by` trailer (`git commit -s`) certifying your right to submit the contribution.
- **No generated binary blobs:** Do not commit Vivado `.bit`, `.hwh`, `.xsa`, `.dcp` artifacts, proprietary AMD/Xilinx generated IP netlists, or personal workstation paths.

## Before Opening a Pull Request

1. Run the repository hygiene and license checker:
   ```bash
   python3 scripts/check_repo.py
   ```
2. Run the standalone RTL simulation (Vivado Xsim, or Icarus Verilog smoke check):
   ```bash
   ./sim/run_sim.sh
   ```
3. If modifying build scripts, constraints, or top-level wiring, verify the Vivado project and block design cleanly:
   ```bash
   ./scripts/run_build.sh /tmp/sgames_build validate
   ```
4. Preserve all timing and CDC invariants: keep the PL fabric in the single `74.250 MHz` pixel-clock domain (`371.250 MHz` 5x DDR `OSERDESE2` clock) with `ASYNC_REG` synchronizers on external buttons/switches and zero blanket `set_clock_groups -asynchronous`.
