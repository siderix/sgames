# SGAMES: Open-Source 1080p FPGA Arcade Console Compiled with Siderix

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg" alt="License: GPL-3.0-or-later"></a>
  <img src="https://img.shields.io/badge/Board-PYNQ--Z2_(XC7Z020)-D55E00.svg" alt="PYNQ-Z2 XC7Z020">
  <img src="https://img.shields.io/badge/Video-1920x1080_%40_30_Hz_HDMI-009E73.svg" alt="1920x1080 @ 30 Hz HDMI">
  <img src="https://img.shields.io/badge/Input-USB_Keyboard-0072B2.svg" alt="USB Keyboard">
  <a href="https://siderix.io"><img src="https://img.shields.io/badge/Compiled_with-Siderix-black.svg" alt="Compiled with Siderix"></a>
</p>

**SGAMES** (*Siderix Games*) is an open-source, standalone **1920×1080 @ 30 Hz HDMI FPGA arcade console** for the **TUL PYNQ-Z2 (`xc7z020clg400-1`)** board, played with a standard USB keyboard. Compiled from Rust with **[Siderix](https://siderix.io)**, the Arcade OS, menus, live hardware settings, high-score storage, physics, AI opponents, tilemap/sprite PPU, and 3-lane DVI 1.0 TMDS encoder execute autonomously in FPGA programmable logic with zero game logic on the ARM Cortex-A9 processor.

SGAMES was agentically generated and tested in hours with the **Google Gemini Neon** model in **Antigravity**.

<p align="center">
  <img src="docs/assets/menu_home.png" alt="SGAMES 1920x1080 Arcade OS home dashboard" width="92%">
  <br>
  <em>Native 1920×1080 capture of the <strong>SGAMES</strong> Arcade OS home dashboard (decoded directly from Vivado Xsim HDMI TMDS output).</em>
</p>

## Live Hardware Settings

All console settings run directly in FPGA programmable logic with instant frame-boundary updates and no software intervention: four hardware RGB888 color palettes (`Cyber Neon`, `Amber CRT`, `Emerald Matrix`, `Solar Light`), hardware CRT scanline dimming (`Off` / `Subtle` / `Classic`), background effects (`Parallax Stars` / `Neon Grid` / `Clean`), difficulty, game speed, starting lives, arena border mode, ghost piece guide, key repeat (DAS) timing, and reactive board LED modes.

<p align="center">
  <img src="docs/assets/settings_amber_crt.png" alt="SGAMES Settings tab showing live Amber CRT theme, subtle scanlines, and 16 crystal palette swatches" width="92%">
  <br>
  <em><strong>[2] Settings</strong> tab (native 1920×1080 Xsim TMDS capture): live Amber CRT palette with subtle CRT scanlines and 16 beveled crystal color swatches.</em>
</p>

## Arcade Roster and OS Views

All six games, fonts, and `16×16` beveled tiles/sprites are clean-room implementations authored specifically for SGAMES. Every screenshot below is a native `1920×1080` capture decoded from Vivado 2025.2 Xsim HDMI TMDS output.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/neon_serpent.png" alt="Neon Serpent 1920x1080 gameplay" width="100%">
      <br><sub><strong>1. Neon Serpent</strong>: 56×50 arena, buffered 2-deep turns, ruby &amp; golden orbs, walls or wrap</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/prism_stack.png" alt="Prism Stack 1920x1080 gameplay" width="100%">
      <br><sub><strong>2. Prism Stack</strong>: 10×20 well (48×48 px cells), 7-shape bag, wall kicks, ghost guide, hard drop</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/opal_volley.png" alt="Opal Volley 1920x1080 gameplay" width="100%">
      <br><sub><strong>3. Opal Volley</strong>: multi-tier armored crystal wall, offset-angle paddle, motion-trailed orb</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/void_swarm.png" alt="Void Swarm 1920x1080 gameplay" width="100%">
      <br><sub><strong>4. Void Swarm</strong>: 5×11 marching geometric drones, destructible hex shields, bonus mothership</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/rally.png" alt="Rally 1920x1080 gameplay" width="100%">
      <br><sub><strong>5. Rally (1P AI / 2P Local)</strong>: spin physics, rally speed-up, motion trail, first to 9</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/grid_racer.png" alt="Grid Racer 1920x1080 gameplay" width="100%">
      <br><sub><strong>6. Grid Racer (1P AI / 2P Local)</strong>: 112×54 beam-trail arena, lookahead AI, boost gauges</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/system_key_test.png" alt="System and Live USB Key Test 1920x1080 view" width="100%">
      <br><sub><strong>[3] System / Key Test</strong>: live FPGA telemetry, uptime, and real-time USB keycap matrix</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/pause_overlay.png" alt="In-game Pause Overlay 1920x1080 view" width="100%">
      <br><sub><strong>In-Game Pause Overlay</strong>: resume, restart, quick-cycle theme &amp; scanlines, or return home</sub>
    </td>
  </tr>
</table>

## Hardware Architecture

SGAMES runs in a single **`74.250 MHz`** PL pixel-clock domain paired with a **`371.250 MHz`** 5× DDR serialization clock (`clk_wiz:6.0` MMCM from Zynq `FCLK_CLK0 = 100 MHz`), eliminating inter-clock CDC crossings inside the FPGA fabric:

- **`rtl/sgames_core.v`** (`module sgames_core`, Vivado IP `siderix.io:siderix:sgames_core:1.0`): Siderix-compiled persistent Arcade OS and 6-game engine with a single unified `632`-word `game_ram` (`1 RAMB36`) shared mutually exclusively across all six games and the live Top-3 scoreboard. Triggered on every `30 Hz` VBLANK pulse, it finishes frame logic and emits a sparse PPU command packet (`1.45k–11.4k` words) in `4,869–30,766` pixel clocks (`0.066–0.414 ms` out of the `33.333 ms` frame period).
- **`rtl/sgames_video.v`** (`module sgames_video`, Vivado IP `siderix.io:siderix:sgames_video:1.0`): Siderix-compiled `II = 1` continuous video pipeline containing the command unpacker, 4-button hardware debouncer with pair-chord suppression, tear-free double-buffered `120×68` `16×16` 4-shade tilemap with active-video write-page pre-clear, `48` 1-pixel hardware sprites with alternating self-clearing line buffers, procedural 1080p background, 4-theme RGB888 palette + CRT scanlines, 3-lane DVI 1.0 8b/10b TMDS encoder, and atomic 0-skew telemetry + reactive PWM LED controller.
- **Minimal Physical/CDC Leaf Modules:** `rtl/sgames_hdmi_serdes.v` (70-line Xilinx `8× OSERDESE2` + `4× OBUFDS TMDS_33` pad leaf), `rtl/sgames_gpio_sync4.v` (`ASYNC_REG` 2-FF synchronizers for `PB[3:0]` and `SW[1:0]`), and `rtl/sgames_axis_latch.v` (registered holding latches feeding 5 standard Xilinx `axi_gpio:2.0` blocks at `0x4120_0000..0x4124_FFFF`).
- **Thin USB HID Forwarder (`sw/sgames_kbd.py`):** Because PYNQ-Z2 routes the USB-A Host port strictly to Zynq PS USB0 (`MIO 28..39`), ARM runs only a Python stdlib Linux `evdev` forwarder that writes the raw 32-bit `KEY_STATE` bitmask to PL `kbd_gpio` (with automatic USB hot-plug reconnect and `--tty` SSH fallback).

## Verified Silicon and Simulation Results

All silicon metrics below come from Vivado 2025.2 post-route signoff on `xc7z020clg400-1` (full routed reports in [`docs/reports/`](docs/reports/)):

| Metric | Verified Result | Report |
| :--- | :--- | :--- |
| **Video Standard** | Native `1920×1080 @ 30.00 Hz` CTA-861 VIC 34 (`clk_pix = 74.250 MHz`, `clk_ser = 371.250 MHz`) | [`timing_summary.rpt`](docs/reports/timing_summary.rpt) |
| **Slice LUTs** | `21,718 / 53,200` (`40.82%`: `sgames_core` `17,166`, `sgames_video` `3,111`, PS/AXI/glue `1,441`) | [`utilization.rpt`](docs/reports/utilization.rpt) |
| **Slice Registers (FFs)** | `16,588 / 106,400` (`15.59%`, `0` latches; `sgames_core` `10,961`, `sgames_video` `2,306`) | [`utilization.rpt`](docs/reports/utilization.rpt) |
| **Block RAM Tiles** | `17.0 / 140` (`12.14%`: `13` RAMB36E1 + `8` RAMB18E1; `sgames_core` `3.5`, `sgames_video` `13.5`) | [`utilization.rpt`](docs/reports/utilization.rpt) |
| **DSPs** | `0 / 220` (`0.00%`) | [`utilization.rpt`](docs/reports/utilization.rpt) |
| **Timing Closure** | `WNS = +0.403 ns` (`Fmax = 76.540 MHz`), `WHS = +0.011 ns`, `WPWS = +0.538 ns` (`0` failing endpoints across `36,818` timing + `17,589` pulse-width paths) | [`timing_summary.rpt`](docs/reports/timing_summary.rpt) |
| **DRC / CDC / Blackboxes** | `0` DRC errors/criticals (`1` standard Xilinx SmartConnect `RTSTAT-10` warning), `0` unsafe CDCs (`6` `CDC-3 Info` `ASYNC_REG` inputs), `0` blackboxes | [`drc.rpt`](docs/reports/drc.rpt), [`cdc.rpt`](docs/reports/cdc.rpt) |
| **Per-Frame FPGA Latency** | `4,869–30,766` pixel clocks (`0.066–0.414 ms` out of `33.333 ms` frame period) | Verified on PYNQ-Z2 + Xsim |
| **RTL Cosimulation** | Vivado 2025.2 Xsim: `186/186` core frames + `31/31` full `1920×1080p30` frames (`64,281,600` TMDS-decoded RGB pixels, `0` `II = 1` bubbles) + 2-frame zero-reset continuity (`4,950,000` clocks) + standalone `sim/run_sim.sh` (`TMDS_CRC = 0xcd3d442b`) + Icarus Verilog smoke | [`sim/run_sim.sh`](sim/run_sim.sh) |
| **Physical Hardware** | Verified live on TUL PYNQ-Z2 (`1920×1080 @ 30.00 Hz` HDMI OUT + USB keyboard via `sgames.service`, `VERSION = 0x53471080`) | [`sw/sgames_kbd.py`](sw/sgames_kbd.py) |

## Deploying on PYNQ-Z2

1. Copy `sgames_pynq_z2.bit`, `sgames_pynq_z2.hwh` (either from a release archive or built locally via `./scripts/run_build.sh`), and [`sw/sgames_kbd.py`](sw/sgames_kbd.py) onto your PYNQ-Z2 board (for example `/opt/sgames/`).
2. Connect an HDMI cable to **HDMI OUT** and a standard **USB keyboard** to the PYNQ-Z2 **USB-A Host** port.
3. Run the thin USB HID forwarder (Python stdlib + preinstalled `pynq` only):
   ```bash
   sudo /usr/local/share/pynq-venv/bin/python3 /opt/sgames/sgames_kbd.py --status
   ```
   - Attach without reloading an active bitstream: `--no-load --hwh /opt/sgames/sgames_pynq_z2.hwh --status`
   - SSH/serial keyboard input mode: `--tty --status`
   - Optional boot persistence: install [`sw/sgames.service`](sw/sgames.service) into `/etc/systemd/system/`, run `sudo systemctl daemon-reload && sudo systemctl enable --now sgames.service`.

### Controls

| Input | Action |
| :--- | :--- |
| `Arrows` / `WASD` | Navigate menus, adjust settings, steer / move |
| `Tab` | Switch OS tabs (`Games` / `Settings` / `System`) or toggle `1P AI` / `2P Local` in Rally & Grid Racer |
| `Enter` / `Space` / `1`–`6` | Launch selected game (`1`–`6` hotkeys), hard drop (Prism Stack), fire / launch (Void Swarm, Opal Volley) |
| `Up`/`X` and `Z` | Rotate clockwise / counter-clockwise (Prism Stack) |
| `Left Shift` / `Space` / `Right Shift` | Boost (Grid Racer: P1 `WASD + LShift`, P2 `Arrows + Space/RShift`) |
| `P` or `Esc` | Open in-game pause menu / return to home menu |
| `R` | Restart active game |
| Onboard `BTN[0..3]` | Standalone fallback: `Up`/`Down`/`Left`/`Right`, `BTN[2]+BTN[3]` = `Space`/`Enter`, `BTN[0]+BTN[1]` = `Esc` |

## Rebuilding and Simulating Standalone

This repository is self-contained and rebuilds directly with Vivado (2022.1+, verified with 2025.2).

### Standalone RTL Simulation

Compiles `rtl/sgames_core.v`, `rtl/sgames_video.v`, `rtl/sgames_axis_latch.v`, and `rtl/sgames_gpio_sync4.v` together in a single compilation unit with zero proprietary IP netlists:

```bash
# Full 1920x1080p30 frame verification via Vivado Xsim (bit-exact TMDS decode + CRC)
./sim/run_sim.sh

# Fast 4-line smoke simulation via Vivado Xsim or Icarus Verilog
./sim/run_sim.sh smoke
./sim/run_sim.sh iverilog
```

### Standalone Vivado Bitstream Build

Obtain the TUL PYNQ-Z2 Vivado board files (`tul.com.tw:pynq-z2:part0:1.0`) and point `PYNQ_Z2_BOARD_REPO` at their parent directory (if not already installed in Vivado):

```bash
PYNQ_Z2_BOARD_REPO=/path/to/pynq-z2-board-files ./scripts/run_build.sh build/pynq_z2 bitstream
```

Supported stages: `validate`, `synth`, `route`, and `bitstream` (default). Outputs are written to `build/pynq_z2/artifacts/sgames_pynq_z2.{bit,hwh,xsa}` alongside `artifacts/route/*.rpt`.

### Repository Hygiene Check

```bash
python3 scripts/check_repo.py
```

## Repository Layout

```text
sgames/
├── rtl/                  # Siderix-compiled sgames_core.v & sgames_video.v + 3 thin leaf modules
├── constraints/          # PYNQ-Z2 HDMI TMDS_33, pushbutton/switch, and LED XDC constraints
├── scripts/              # Standalone Vivado IP packaging, BD creation, build wrapper, hygiene gate
├── sim/                  # Standalone single-unit RTL testbench and Xsim / Icarus Verilog runner
├── sw/                   # PYNQ-Z2 USB HID-to-AXI forwarder (sgames_kbd.py) and systemd unit
├── docs/assets/          # Native 1920x1080 Vivado Xsim TMDS screenshots
├── docs/reports/         # Post-route Vivado 2025.2 utilization, timing, DRC, and CDC reports
├── LICENSE               # GNU General Public License v3 (GPL-3.0-or-later)
├── THIRD-PARTY-NOTICES.md
├── CONTRIBUTING.md
└── SECURITY.md
```

## License and Related Links

Copyright (c) 2026 Wuqiong Zhao `<wqzhao@ucsd.edu>`. Licensed under **GPL-3.0-or-later** — see [LICENSE](LICENSE) and [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).

- **Interactive Showcase (GitHub Pages):** [https://siderix.github.io/sgames/](https://siderix.github.io/sgames/)
- **Siderix:** [https://siderix.io](https://siderix.io)
- **SORU (5G O-RU Compiled with Siderix):** [https://github.com/siderix/soru](https://github.com/siderix/soru)
