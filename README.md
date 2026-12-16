# SGAMES: An Open-Source 1080p FPGA Arcade Console Compiled with Siderix

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPL--3.0-blue.svg" alt="License: GPL-3.0"></a>
  <img src="https://img.shields.io/badge/Board-PYNQ--Z2_(XC7Z020)-D55E00.svg" alt="PYNQ-Z2 XC7Z020">
  <img src="https://img.shields.io/badge/Video-1920x1080_%40_30_Hz_HDMI-009E73.svg" alt="1920x1080 @ 30 Hz HDMI">
  <img src="https://img.shields.io/badge/Input-USB_Keyboard-0072B2.svg" alt="USB Keyboard">
  <img src="https://img.shields.io/badge/Status-Code_Coming_Soon-E69F00.svg" alt="Status: Code Coming Soon">
  <a href="https://siderix.io"><img src="https://img.shields.io/badge/Compiled_with-Siderix-black.svg" alt="Compiled with Siderix"></a>
</p>

> **Note:** Code and prebuilt PYNQ-Z2 bitstreams will be published here soon.

**SGAMES** (*Siderix Games*) is an open-source, standalone **1920×1080 @ 30 Hz HDMI FPGA arcade console** targeting the **TUL PYNQ-Z2 (`xc7z020clg400-1`)** board, played with a standard USB keyboard. Compiled from Rust with **[Siderix](https://siderix.io)**, the Arcade OS, menus, settings, high-score storage, game physics, AI opponents, and Full-HD graphics execute directly in FPGA programmable logic with no ARM CPU game logic.

<p align="center">
  <img src="docs/assets/menu_home.png" alt="SGAMES 1920x1080 Arcade OS home dashboard preview" width="92%">
  <br>
  <em>Early 1920×1080 preview of the <strong>SGAMES</strong> Arcade OS dashboard (decoded from Vivado Xsim HDMI TMDS simulation). Some UI details are still being refined.</em>
</p>

## Preview Gallery

*Note: Screenshots below are native `1920×1080` captures from an early build. Some UI details are still being refined.*

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/opal_volley.png" alt="Opal Volley 1920x1080 gameplay preview" width="100%">
      <br><sub><strong>Opal Volley</strong>: multi-tier crystal breaker with motion-trailed orb</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/prism_stack.png" alt="Prism Stack 1920x1080 gameplay preview" width="100%">
      <br><sub><strong>Prism Stack</strong>: falling crystal stacker with ghost guide and next-piece preview</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/void_swarm.png" alt="Void Swarm 1920x1080 gameplay preview" width="100%">
      <br><sub><strong>Void Swarm</strong>: wave-based alien defense with destructible shields</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/grid_racer.png" alt="Grid Racer 1920x1080 gameplay preview" width="100%">
      <br><sub><strong>Grid Racer (1P / 2P)</strong>: high-speed arena trails with boost gauges and lookahead AI</sub>
    </td>
  </tr>
</table>

<p align="center">
  <img src="docs/assets/settings_amber_crt.png" alt="SGAMES Settings tab showing live Amber CRT hardware theme and color swatches" width="76%">
  <br>
  <em><strong>Settings</strong> tab (Vivado Xsim TMDS capture): live hardware color theme switcher (Amber CRT shown), CRT scanlines, background effects, difficulty, speed, and key-repeat tuning.</em>
</p>

## Highlights

| Category | Specification |
| :--- | :--- |
| **Target Board** | TUL **PYNQ-Z2** (`xc7z020clg400-1`), standalone HDMI output + USB-A keyboard |
| **Video Mode** | Native **`1920×1080 @ 30.00 Hz`** (CTA-861 VIC 34, `74.25 MHz` pixel clock) |
| **Graphics Engine** | `120×68` native `16×16` 4-shade tilemap + `48` 1-pixel hardware sprites, double-buffered tear-free swap |
| **Arcade OS** | 3-tab console UI (`Games`, `Settings`, `System / Key Test`), in-game pause overlay, live Top-3 FPGA high scores |
| **Original Games (6)** | **Neon Serpent**, **Prism Stack**, **Opal Volley**, **Void Swarm**, **Rally** (1P/2P), **Grid Racer** (1P/2P) |
| **FPGA Execution** | Compiled from Rust with [Siderix](https://siderix.io) (`0.17–0.96 ms` per `33.33 ms` frame; zero ARM game logic) |
| **Input** | USB keyboard forwarded from Linux `evdev` (plus onboard PYNQ-Z2 buttons) |
| **Verification** | Vivado 2025.2 Xsim (`64,281,600` TMDS-decoded pixels bit-exact) + PYNQ-Z2 timing closure (`+0.470 ns` WNS, `59%` LUTs, `0` DRC/unsafe CDC) |

## Related Links

- **Siderix:** [https://siderix.io](https://siderix.io)
- **SORU (5G O-RU Compiled with Siderix):** [https://github.com/siderix/soru](https://github.com/siderix/soru)
