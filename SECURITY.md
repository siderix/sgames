# Security Policy

## Reporting a Vulnerability

Please report security issues responsibly via GitHub Security Advisories at <https://github.com/siderix/sgames/security/advisories> or by emailing `wqzhao@ucsd.edu`. Include reproduction steps and affected file paths rather than posting exploit details in a public issue.

## Deployment Notes

- `sw/sgames_kbd.py` opens `/dev/input/event*` (read-only) and `/dev/mem` via `pynq.Overlay` to write only the 32-bit `KEY_STATE` and soft-reset control words to the FPGA AXI-Lite GPIO peripheral.
- Before issuing any MMIO write, `sw/sgames_kbd.py` validates the `.hwh` hardware handoff schema (5 non-overlapping `axi_gpio` instances, channel widths/directions, `sgames_core`/`sgames_video`, active-high `sys_rst` `C_AUX_RESET_HIGH == 1`), confirms `/sys/class/fpga_manager/fpga0/state == "operating"`, and verifies the hardware read-only signature `VERSION_REG == 0x53471080`.
- On PYNQ-Z2 boards connected to a network, change the default `xilinx` password before exposing SSH or Jupyter services.
