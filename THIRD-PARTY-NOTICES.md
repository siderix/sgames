# Third-Party Notices and Component Licensing

**SGAMES** (*Siderix Games*) is distributed under the **GNU General Public License, version 3 (`GPL-3.0-or-later`)** — see [LICENSE](LICENSE) for the full text.

## License Matrix

| Path / Component | License (SPDX) | Copyright / Origin |
| :--- | :--- | :--- |
| `rtl/sgames_core.v`, `rtl/sgames_video.v` | `GPL-3.0-or-later` | Copyright (c) 2026 Wuqiong Zhao `<wqzhao@ucsd.edu>` (compiled from clean-room Rust with Siderix) |
| `rtl/sgames_hdmi_serdes.v`, `rtl/sgames_axis_latch.v`, `rtl/sgames_gpio_sync4.v` | `GPL-3.0-or-later` | Copyright (c) 2026 Wuqiong Zhao `<wqzhao@ucsd.edu>` |
| `constraints/`, `scripts/`, `sim/`, `sw/`, `docs/` | `GPL-3.0-or-later` | Copyright (c) 2026 Wuqiong Zhao `<wqzhao@ucsd.edu>` |

## Clean-Room Game Assets

All six arcade games (**Neon Serpent**, **Prism Stack**, **Opal Volley**, **Void Swarm**, **Rally**, and **Grid Racer**), the Arcade OS interface, the `16x16` bitmap font, and all tile/sprite pixel art are clean-room implementations authored specifically for SGAMES. No third-party game ROMs, copyrighted sprite sets, or third-party fonts are included.

## External Build-Time and Runtime Dependencies (Not Bundled)

- **AMD/Xilinx Vivado (2022.1+, verified with 2025.2):** Standard Xilinx IP cores (`processing_system7:5.5`, `clk_wiz:6.0`, `proc_sys_reset:5.0`, `smartconnect:1.0`, `axi_gpio:2.0`, `xlconcat`, `xlconstant`, `xlslice`) and 7-Series primitives (`OSERDESE2`, `OBUFDS`, `XPM_MEMORY`) are instantiated locally by Vivado at build time and are not redistributed in this repository.
- **TUL PYNQ-Z2 Vivado Board Files (`tul.com.tw:pynq-z2:part0:1.0`):** Obtained separately by the user (for example from <https://github.com/cathalmccabe/pynq-z2_board_files> or <https://github.com/Xilinx/PYNQ>) and referenced via `PYNQ_Z2_BOARD_REPO` at Vivado build time.
- **PYNQ Python Runtime (`pynq`):** Preinstalled on the official PYNQ-Z2 Linux SD card image (<https://github.com/Xilinx/PYNQ>, `BSD-3-Clause`). `sw/sgames_kbd.py` uses only the Python standard library plus the preinstalled `pynq` package on the board.
