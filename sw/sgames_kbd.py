#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Wuqiong Zhao <wqzhao@ucsd.edu>
"""SGAMES PYNQ-Z2 Thin USB Keyboard HID-to-AXI Forwarder (ZERO ARM Game Logic!).

Physically on PYNQ-Z2, the USB-A Host port wires only to Zynq PS USB0
(MIO 28..39). This minimal script runs ZERO game logic on ARM:
  1. Loads `sgames_pynq_z2.bit` via `pynq.Overlay` (or validates the exact
     `.hwh` GPIO layout, channel directions/widths, non-overlapping ranges,
     `/sys/class/fpga_manager/fpga0/state == "operating"`, and PL
     `VERSION_REG == 0x53471080` BEFORE issuing any MMIO write!).
  2. Auto-discovers USB keyboards on Linux `/dev/input/event*` using Python
     stdlib ONLY (zero external pip packages!) with `EVIOCGKEY` attach/resync,
     `SYN_DROPPED` recovery, per-device short-tap preservation, and hot-plug
     retry, OR accepts SSH/serial terminal input via `--tty`.
  3. Writes ONLY the raw 32-bit `KEY_STATE` bitmask to PL `kbd_gpio` (standard
     Xilinx `axi_gpio:2.0` block).
  4. Handles `SIGINT`, `SIGTERM`, and `SIGHUP` cleanly to restore terminal
     settings, clear `KEY_STATE`, and release `CTRL_REG` on exit.
"""

from __future__ import annotations

import argparse
import errno
import fcntl
import glob
import os
import select
import signal
import struct
import sys
import termios
import time
import tty
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_BIT = HERE / "sgames_pynq_z2.bit"

# Standard Xilinx `axi_gpio:2.0` Data Register Offsets
GPIO_CH1_DATA = 0x00
GPIO_CH2_DATA = 0x08

EXPECTED_VERSION = 0x53471080
EXPECTED_MIN_RANGE = 0x1000
REQUIRED_KERNELS = ("sgames_core", "sgames_video")

# Exact expected Xilinx `axi_gpio:2.0` parameter contract per instance
GPIO_SPEC: dict[str, dict[str, str]] = {
    "kbd_gpio": {
        "C_IS_DUAL": "1",
        "C_GPIO_WIDTH": "32",
        "C_GPIO2_WIDTH": "32",
        "C_ALL_OUTPUTS": "1",
        "C_ALL_OUTPUTS_2": "1",
        "C_ALL_INPUTS": "0",
        "C_ALL_INPUTS_2": "0",
    },
    "sys_gpio": {
        "C_IS_DUAL": "1",
        "C_GPIO_WIDTH": "32",
        "C_GPIO2_WIDTH": "32",
        "C_ALL_INPUTS": "1",
        "C_ALL_INPUTS_2": "1",
        "C_ALL_OUTPUTS": "0",
        "C_ALL_OUTPUTS_2": "0",
    },
    "stat_gpio0": {
        "C_IS_DUAL": "1",
        "C_GPIO_WIDTH": "32",
        "C_GPIO2_WIDTH": "32",
        "C_ALL_INPUTS": "1",
        "C_ALL_INPUTS_2": "1",
        "C_ALL_OUTPUTS": "0",
        "C_ALL_OUTPUTS_2": "0",
    },
    "stat_gpio1": {
        "C_IS_DUAL": "1",
        "C_GPIO_WIDTH": "32",
        "C_GPIO2_WIDTH": "32",
        "C_ALL_INPUTS": "1",
        "C_ALL_INPUTS_2": "1",
        "C_ALL_OUTPUTS": "0",
        "C_ALL_OUTPUTS_2": "0",
    },
    "perf_gpio": {
        "C_IS_DUAL": "0",
        "C_GPIO_WIDTH": "32",
        "C_ALL_INPUTS": "1",
        "C_ALL_OUTPUTS": "0",
    },
}
REQUIRED_GPIOS = tuple(GPIO_SPEC.keys())

# Linux evdev keycode -> SGAMES 32-bit KEY_STATE bitmask (matches src/abi.rs)
EVDEV_KEYMAP = {
    103: 1 << 0,   # KEY_UP
    108: 1 << 1,   # KEY_DOWN
    105: 1 << 2,   # KEY_LEFT
    106: 1 << 3,   # KEY_RIGHT
    17:  1 << 4,   # KEY_W
    31:  1 << 5,   # KEY_S
    30:  1 << 6,   # KEY_A
    32:  1 << 7,   # KEY_D
    57:  1 << 8,   # KEY_SPACE
    28:  1 << 9,   # KEY_ENTER
    96:  1 << 9,   # KEY_KPENTER
    1:   1 << 10,  # KEY_ESC
    25:  1 << 11,  # KEY_P
    19:  1 << 12,  # KEY_R
    44:  1 << 13,  # KEY_Z
    45:  1 << 14,  # KEY_X
    15:  1 << 15,  # KEY_TAB
    42:  1 << 16,  # KEY_LEFTSHIFT
    54:  1 << 17,  # KEY_RIGHTSHIFT
    2:   1 << 18,  # KEY_1
    3:   1 << 19,  # KEY_2
    4:   1 << 20,  # KEY_3
    5:   1 << 21,  # KEY_4
    6:   1 << 22,  # KEY_5
    7:   1 << 23,  # KEY_6
}

GAME_NAMES = ["MENU", "NEON SERPENT", "PRISM STACK", "OPAL VOLLEY", "VOID SWARM", "RALLY", "GRID RACER"]
THEME_NAMES = ["CYBER NEON", "AMBER CRT", "EMERALD MATRIX", "SOLAR LIGHT"]
SCAN_NAMES = ["OFF", "SUBTLE", "CLASSIC"]

# Linux input_event struct format (32-bit ARM PYNQ-Z2 = 'llHHi' = 16 bytes; 64-bit = 24 bytes)
EVENT_FMT = "llHHi"
EVENT_SIZE = struct.calcsize(EVENT_FMT)
EV_SYN = 0x00
EV_KEY = 0x01
SYN_REPORT = 0
SYN_DROPPED = 3
EVIOCGNAME = 0x80804506      # _IOR('E', 0x06, 128)
EVIOCGKEY = 0x80604518       # _IOR('E', 0x18, 96)
EVIOCGBIT_EV = 0x80084520    # _IOR('E', 0x20, 8)
EVIOCGBIT_KEY = 0x80604521   # _IOR('E', 0x21, 96)

# Hold short press+release taps for at least ~1.4 video frames @ 30 Hz so no tap is dropped
TAP_LATCH_SEC = 0.045


class _ShutdownRequested(BaseException):
    """Raised on SIGINT/SIGTERM/SIGHUP so `finally:` blocks always unwind cleanly."""


def install_shutdown_signals() -> None:
    def _handler(signum, _frame):
        raise _ShutdownRequested(f"signal {signum}")

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _handler)


class SgamesRegBank:
    """Thin validated register interface over the 5 Xilinx `axi_gpio:2.0` blocks."""

    def __init__(self, mmios: dict[str, object]) -> None:
        self.kbd = mmios["kbd_gpio"]
        self.sys = mmios["sys_gpio"]
        self.stat0 = mmios["stat_gpio0"]
        self.stat1 = mmios["stat_gpio1"]
        self.perf = mmios["perf_gpio"]

    def read_version(self) -> int:
        return int(self.sys.read(GPIO_CH1_DATA))

    def read_board_io(self) -> int:
        return int(self.sys.read(GPIO_CH2_DATA))

    def write_keys(self, mask: int) -> None:
        self.kbd.write(GPIO_CH1_DATA, mask & 0xFFFF_FFFF)

    def write_ctrl(self, val: int) -> None:
        self.kbd.write(GPIO_CH2_DATA, val & 0xFFFF_FFFF)

    def read_coherent_telemetry(self, retries: int = 5) -> tuple[int, int, int, int, int, bool]:
        """Read coherent atomic FPGA telemetry snapshot; reports `coherent=False` on retry exhaustion."""
        st = sc = hi = fc1 = cyc = 0
        for _ in range(max(1, retries)):
            fc0 = int(self.stat1.read(GPIO_CH2_DATA))
            st = int(self.stat0.read(GPIO_CH1_DATA))
            sc = int(self.stat0.read(GPIO_CH2_DATA))
            hi = int(self.stat1.read(GPIO_CH1_DATA))
            cyc = int(self.perf.read(GPIO_CH1_DATA))
            fc1 = int(self.stat1.read(GPIO_CH2_DATA))
            if fc0 == fc1:
                return st, sc, hi, fc1, cyc, True
        return st, sc, hi, fc1, cyc, False


def _validate_non_overlapping_ranges(addrs: dict[str, tuple[int, int]], source: str) -> None:
    """Ensure all 5 AXI GPIO ranges are valid, aligned, and strictly pairwise disjoint."""
    if set(addrs.keys()) != set(REQUIRED_GPIOS):
        raise SystemExit(f"[ERROR] Incomplete SGAMES GPIO map from {source}: {sorted(addrs.keys())}")
    ordered = sorted(((base, base + size, name, size) for name, (base, size) in addrs.items()))
    prev_end = -1
    prev_name = ""
    for base, end, name, size in ordered:
        if base <= 0 or size < EXPECTED_MIN_RANGE or (base & 0xFFF) != 0:
            raise SystemExit(
                f"[ERROR] Invalid MMIO window for '{name}' in {source}: base=0x{base:08X} size=0x{size:X}"
            )
        if base < prev_end:
            raise SystemExit(
                f"[ERROR] Overlapping AXI MMIO windows in {source}: "
                f"'{prev_name}' ends at 0x{prev_end:08X} vs '{name}' base 0x{base:08X}"
            )
        prev_end = end
        prev_name = name


def _validate_gpio_params(inst: str, params: dict[str, str], source: str) -> None:
    expected = GPIO_SPEC[inst]
    for key, want in expected.items():
        got = params.get(key)
        if got is None or str(got).strip() != want:
            raise SystemExit(
                f"[ERROR] GPIO '{inst}' parameter mismatch in {source}: "
                f"{key}={got!r}, expected {want!r}"
            )


def query_pressed_codes(fd: int) -> set[int]:
    """Query live kernel pressed-key bitmask via EVIOCGKEY (attach & SYN_DROPPED recovery)."""
    state = bytearray(96)
    fcntl.ioctl(fd, EVIOCGKEY, state)
    pressed: set[int] = set()
    for code in EVDEV_KEYMAP:
        byte_idx = code // 8
        if byte_idx < len(state) and (state[byte_idx] & (1 << (code % 8))):
            pressed.add(code)
    return pressed


def is_keyboard_evdev(path: str) -> tuple[bool, str]:
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    except OSError:
        return False, ""
    try:
        ev_bits = bytearray(8)
        fcntl.ioctl(fd, EVIOCGBIT_EV, ev_bits)
        if not (ev_bits[0] & (1 << EV_KEY)):
            return False, ""
        key_bits = bytearray(96)
        fcntl.ioctl(fd, EVIOCGBIT_KEY, key_bits)
        has_a = bool(key_bits[30 // 8] & (1 << (30 % 8)))
        has_spc = bool(key_bits[57 // 8] & (1 << (57 % 8)))
        if not (has_a and has_spc):
            return False, ""
        name_buf = bytearray(128)
        try:
            fcntl.ioctl(fd, EVIOCGNAME, name_buf)
            name = name_buf.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
        except OSError:
            name = path
        return True, name
    except OSError:
        return False, ""
    finally:
        os.close(fd)


def open_keyboards() -> tuple[dict[str, int], dict[str, set[int]]]:
    fds: dict[str, int] = {}
    pressed_by_dev: dict[str, set[int]] = {}
    for path in sorted(glob.glob("/dev/input/event*")):
        ok, name = is_keyboard_evdev(path)
        if ok:
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                try:
                    pressed_by_dev[path] = query_pressed_codes(fd)
                except OSError:
                    pressed_by_dev[path] = set()
                fds[path] = fd
                print(f"[USB-KBD] Attached: {path} ({name})", flush=True)
            except OSError:
                pass
    return fds, pressed_by_dev


def format_telemetry(regs: SgamesRegBank) -> str:
    st, sc, hi, fc, cyc, coherent = regs.read_coherent_telemetry()
    gid = st & 0xF
    gname = GAME_NAMES[gid] if gid < len(GAME_NAMES) else f"G{gid}"
    paused = " PAUSED" if (st & (1 << 4)) else ""
    theme = THEME_NAMES[(st >> 18) & 3]
    scan = SCAN_NAMES[(st >> 20) & 3] if ((st >> 20) & 3) < 3 else "?"
    p1, p2 = sc & 0xFFFF, (sc >> 16) & 0xFFFF
    hi_act = hi & 0xFFFF
    ms = cyc / 74250.0
    warn = "" if coherent else " [SNAPSHOT_RETRY_EXHAUSTED]"
    return (
        f"[FPGA PL] game={gname}{paused} score={p1}/{p2} hi={hi_act} "
        f"theme={theme} scan={scan} frame={fc} core_exec={cyc}cc ({ms:.3f}ms / 33.33ms){warn}"
    )


def print_telemetry(regs: SgamesRegBank, raw_tty: bool = False) -> None:
    line = format_telemetry(regs)
    if raw_tty:
        sys.stdout.write(line + "\r\n")
        sys.stdout.flush()
    else:
        print(line, flush=True)


def resolve_from_hwh(hwh_path: Path) -> dict[str, tuple[int, int]]:
    """Extract and strictly validate all 5 SGAMES Xilinx `axi_gpio` blocks, kernels, and reset polarity from `.hwh`."""
    if not hwh_path.is_file():
        raise SystemExit(
            f"[ERROR] Missing hardware handoff metadata: {hwh_path}. "
            "Provide --hwh <sgames_pynq_z2.hwh> alongside --no-load."
        )
    tree = ET.parse(hwh_path)
    root = tree.getroot()

    seen_kernels: set[str] = set()
    mod_params: dict[str, dict[str, str]] = {}
    sys_rst_aux_high: str | None = None

    for mod in root.findall(".//MODULE"):
        inst = mod.attrib.get("INSTANCE", "")
        vlnv = mod.attrib.get("VLNV", "")
        modtype = mod.attrib.get("MODTYPE", "")
        params = {
            p.attrib.get("NAME", ""): p.attrib.get("VALUE", "")
            for p in mod.findall("./PARAMETERS/PARAMETER")
        }
        if inst in REQUIRED_KERNELS and (modtype == inst or inst in vlnv):
            seen_kernels.add(inst)
        elif inst == "sys_rst" and modtype == "proc_sys_reset":
            sys_rst_aux_high = params.get("C_AUX_RESET_HIGH")
        elif inst in REQUIRED_GPIOS:
            if "xilinx.com:ip:axi_gpio:" not in vlnv or modtype != "axi_gpio":
                raise SystemExit(f"[ERROR] Unexpected IP type for {inst} in {hwh_path}: VLNV={vlnv!r} MODTYPE={modtype!r}")
            if inst in mod_params:
                raise SystemExit(f"[ERROR] Duplicate module instance '{inst}' in {hwh_path}")
            _validate_gpio_params(inst, params, str(hwh_path))
            mod_params[inst] = params

    for kern in REQUIRED_KERNELS:
        if kern not in seen_kernels:
            raise SystemExit(f"[ERROR] HWH {hwh_path} is not an SGAMES hardware design (missing '{kern}')")
    if sys_rst_aux_high != "1":
        raise SystemExit(
            f"[ERROR] HWH {hwh_path} has unsafe sys_rst C_AUX_RESET_HIGH={sys_rst_aux_high!r} (expected '1')"
        )

    ranges: dict[str, set[tuple[int, int]]] = {k: set() for k in REQUIRED_GPIOS}
    for mem in root.findall(".//MEMRANGE"):
        inst = mem.attrib.get("INSTANCE", "")
        if inst in REQUIRED_GPIOS:
            base = int(mem.attrib["BASEVALUE"], 0)
            high = int(mem.attrib["HIGHVALUE"], 0)
            size = (high - base) + 1
            ranges[inst].add((base, size))

    out: dict[str, tuple[int, int]] = {}
    for inst in REQUIRED_GPIOS:
        if inst not in mod_params:
            raise SystemExit(f"[ERROR] Missing required SGAMES IP '{inst}' in {hwh_path}")
        hits = sorted(ranges[inst])
        if len(hits) != 1:
            raise SystemExit(f"[ERROR] Expected 1 AXI range for '{inst}' in {hwh_path}, found {hits}")
        out[inst] = hits[0]

    _validate_non_overlapping_ranges(out, str(hwh_path))
    return out


def resolve_from_overlay(ol, expected_hwh: Path | None = None) -> dict[str, tuple[int, int]]:
    """Require exact, validated, non-overlapping Xilinx `axi_gpio` entries in Overlay `ip_dict`."""
    hwh_addrs = resolve_from_hwh(expected_hwh) if expected_hwh is not None else None
    out: dict[str, tuple[int, int]] = {}
    for inst in REQUIRED_GPIOS:
        matches = []
        for name, info in ol.ip_dict.items():
            if name == inst or name.endswith("/" + inst):
                ip_type = str(info.get("type", ""))
                if "xilinx.com:ip:axi_gpio:" not in ip_type:
                    raise SystemExit(f"[ERROR] Invalid/missing IP type for '{name}' in overlay ip_dict: {ip_type!r}")
                params = info.get("parameters")
                if not isinstance(params, dict):
                    raise SystemExit(f"[ERROR] Missing hardware parameters for '{name}' in overlay ip_dict")
                _validate_gpio_params(inst, {str(k): str(v) for k, v in params.items()}, f"overlay:{name}")
                base = int(info["phys_addr"])
                size = int(info.get("addr_range", 0))
                matches.append((base, size))
        if len(matches) != 1:
            raise SystemExit(
                f"[ERROR] Expected unique '{inst}' in overlay ip_dict, found {len(matches)} matches"
            )
        out[inst] = matches[0]

    _validate_non_overlapping_ranges(out, "overlay ip_dict")
    if hwh_addrs is not None and out != hwh_addrs:
        raise SystemExit(
            f"[ERROR] Overlay ip_dict address map does not match companion HWH {expected_hwh}: "
            f"overlay={out} vs hwh={hwh_addrs}"
        )
    return out


def verify_fpga_active_and_version(
    regs: SgamesRegBank,
    check_sysfs: bool,
    fpga_state_path: Path = Path("/sys/class/fpga_manager/fpga0/state"),
) -> int:
    """Strictly verify PL programming state and VERSION_REG == 0x53471080 BEFORE any MMIO write."""
    if check_sysfs:
        if not fpga_state_path.is_file():
            raise SystemExit(
                f"[ERROR] Missing {fpga_state_path}; cannot confirm PL is programmed in --no-load mode. "
                "Refusing MMIO access."
            )
        state = fpga_state_path.read_text(encoding="utf-8", errors="replace").strip()
        if state != "operating":
            raise SystemExit(f"[ERROR] PL fpga0 is not programmed (state={state!r}); refusing MMIO access.")
    ver = regs.read_version()
    if ver != EXPECTED_VERSION:
        raise SystemExit(
            f"[ERROR] SGAMES VERSION_REG mismatch: read 0x{ver:08X}, expected 0x{EXPECTED_VERSION:08X}. "
            "Refusing to write to unidentified peripheral!"
        )
    return ver


def run_tty_loop(regs: SgamesRegBank, show_status: bool) -> None:
    print("[TTY] Direct SSH/Serial keyboard mode active (Ctrl-C or EOF to exit).", flush=True)
    print("      Keys: WASD/Arrows, Space, Enter, Tab, Z, X, P, R, Esc, 1-6", flush=True)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    last_stat = time.monotonic()
    last_mask = -1
    held: dict[int, float] = {}
    esc_buf = b""
    esc_since = 0.0
    tty_single = {
        "w": 1 << 4, "W": 1 << 4, "s": 1 << 5, "S": 1 << 5,
        "a": 1 << 6, "A": 1 << 6, "d": 1 << 7, "D": 1 << 7,
        " ": 1 << 8, "\r": 1 << 9, "\n": 1 << 9,
        "p": 1 << 11, "P": 1 << 11, "r": 1 << 12, "R": 1 << 12,
        "z": 1 << 13, "Z": 1 << 13, "x": 1 << 14, "X": 1 << 14,
        "\t": 1 << 15,
        "1": 1 << 18, "2": 1 << 19, "3": 1 << 20,
        "4": 1 << 21, "5": 1 << 22, "6": 1 << 23,
    }
    csi_map = {
        b"\x1b[A": 1 << 0, b"\x1b[B": 1 << 1, b"\x1b[D": 1 << 2, b"\x1b[C": 1 << 3,
        b"\x1bOA": 1 << 0, b"\x1bOB": 1 << 1, b"\x1bOD": 1 << 2, b"\x1bOC": 1 << 3,
    }
    try:
        tty.setraw(fd)
        while True:
            rlist, _, _ = select.select([fd], [], [], 0.015)
            now = time.monotonic()
            if rlist:
                ch = os.read(fd, 32)
                if not ch:
                    break
                if b"\x03" in ch:
                    break
                data = esc_buf + ch
                esc_buf = b""
                i = 0
                n = len(data)
                while i < n:
                    b0 = data[i:i + 1]
                    if b0 == b"\x1b":
                        rem = data[i:]
                        if len(rem) < 3 and (len(rem) == 1 or rem[1:2] in (b"[", b"O")):
                            esc_buf = rem
                            esc_since = now
                            break
                        seq3 = data[i:i + 3]
                        if seq3 in csi_map:
                            held[csi_map[seq3]] = now + 0.14
                            i += 3
                        else:
                            held[1 << 10] = now + 0.10
                            i += 1
                    else:
                        sym = chr(data[i])
                        if sym in tty_single:
                            held[tty_single[sym]] = now + 0.12
                        i += 1

            if esc_buf and (now - esc_since) >= 0.025:
                if esc_buf == b"\x1b":
                    held[1 << 10] = now + 0.10
                esc_buf = b""

            mask = 0
            expired = []
            for bit, deadline in held.items():
                if now < deadline:
                    mask |= bit
                else:
                    expired.append(bit)
            for bit in expired:
                del held[bit]

            if mask != last_mask:
                regs.write_keys(mask)
                last_mask = mask

            if show_status and (now - last_stat) >= 1.5:
                print_telemetry(regs, raw_tty=True)
                last_stat = now
    except (KeyboardInterrupt, _ShutdownRequested):
        pass
    finally:
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        finally:
            try:
                regs.write_keys(0)
            except Exception:
                pass


def run_evdev_loop(regs: SgamesRegBank, show_status: bool) -> None:
    fds, pressed_by_dev = open_keyboards()
    if not fds:
        print("[USB-KBD] No USB keyboard found yet — waiting for hot-plug (board BTN[3:0] also active)...", flush=True)
    resync_dev: dict[str, bool] = {path: False for path in fds}
    tap_deadlines_by_dev: dict[str, dict[int, float]] = {path: {} for path in fds}
    last_scan = time.monotonic()
    last_stat = time.monotonic()
    last_mask = -1
    try:
        while True:
            now = time.monotonic()
            if (now - last_scan) >= 2.0:
                for path in sorted(glob.glob("/dev/input/event*")):
                    if path not in fds:
                        ok, name = is_keyboard_evdev(path)
                        if ok:
                            try:
                                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                                fds[path] = fd
                                try:
                                    pressed_by_dev[path] = query_pressed_codes(fd)
                                except OSError:
                                    pressed_by_dev[path] = set()
                                resync_dev[path] = False
                                tap_deadlines_by_dev[path] = {}
                                print(f"[USB-KBD] Hot-plugged: {path} ({name})", flush=True)
                            except OSError:
                                pass
                last_scan = now

            if fds:
                rlist, _, _ = select.select(list(fds.values()), [], [], 0.02)
            else:
                time.sleep(0.05)
                rlist = []

            now = time.monotonic()
            dead_paths = []
            for path, fd in list(fds.items()):
                if fd not in rlist:
                    continue
                try:
                    buf = os.read(fd, EVENT_SIZE * 64)
                except BlockingIOError:
                    continue
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        continue
                    dead_paths.append(path)
                    continue
                if not buf:
                    dead_paths.append(path)
                    continue

                dev_set = pressed_by_dev.setdefault(path, set())
                dev_taps = tap_deadlines_by_dev.setdefault(path, {})
                for off in range(0, len(buf) - EVENT_SIZE + 1, EVENT_SIZE):
                    _, _, ev_type, code, value = struct.unpack_from(EVENT_FMT, buf, off)
                    if ev_type == EV_SYN:
                        if code == SYN_DROPPED:
                            resync_dev[path] = True
                            dev_taps.clear()
                        elif code == SYN_REPORT and resync_dev.get(path, False):
                            try:
                                pressed_by_dev[path] = query_pressed_codes(fd)
                                dev_set = pressed_by_dev[path]
                                dev_taps.clear()
                            except OSError:
                                dead_paths.append(path)
                                break
                            resync_dev[path] = False
                    elif not resync_dev.get(path, False) and ev_type == EV_KEY and code in EVDEV_KEYMAP:
                        if value == 0:
                            dev_set.discard(code)
                        else:
                            dev_set.add(code)
                            if value == 1:
                                dev_taps[EVDEV_KEYMAP[code]] = now + TAP_LATCH_SEC

            for path in dead_paths:
                print(f"[USB-KBD] Detached: {path}", flush=True)
                fd_dead = fds.pop(path, None)
                if fd_dead is not None:
                    try:
                        os.close(fd_dead)
                    except OSError:
                        pass
                pressed_by_dev.pop(path, None)
                resync_dev.pop(path, None)
                tap_deadlines_by_dev.pop(path, None)

            mask = 0
            for dev_set in pressed_by_dev.values():
                for code in dev_set:
                    mask |= EVDEV_KEYMAP[code]
            for dev_taps in tap_deadlines_by_dev.values():
                expired_taps = []
                for bit, deadline in dev_taps.items():
                    if now < deadline:
                        mask |= bit
                    else:
                        expired_taps.append(bit)
                for bit in expired_taps:
                    del dev_taps[bit]

            if mask != last_mask:
                regs.write_keys(mask)
                last_mask = mask

            if show_status and (now - last_stat) >= 2.0:
                print_telemetry(regs)
                last_stat = now
    except (KeyboardInterrupt, _ShutdownRequested):
        pass
    finally:
        try:
            regs.write_keys(0)
        finally:
            for fd in fds.values():
                try:
                    os.close(fd)
                except OSError:
                    pass


def main() -> None:
    install_shutdown_signals()
    ap = argparse.ArgumentParser(description="SGAMES PYNQ-Z2 thin USB keyboard to FPGA AXI-Lite forwarder")
    ap.add_argument("--bit", type=Path, default=DEFAULT_BIT, help="Path to sgames_pynq_z2.bit")
    ap.add_argument("--hwh", type=Path, default=None, help="Path to sgames_pynq_z2.hwh (used with --no-load)")
    ap.add_argument("--no-load", action="store_true", help="Attach to already-loaded overlay using verified .hwh + VERSION")
    ap.add_argument("--tty", action="store_true", help="Use local SSH/serial terminal instead of USB evdev")
    ap.add_argument("--status", action="store_true", help="Periodically print read-only FPGA telemetry")
    ap.add_argument("--reset", action="store_true", help="Pulse soft reset on sgames_core before starting")
    args = ap.parse_args()

    from pynq import MMIO, Overlay

    if args.no_load:
        hwh_path = args.hwh if args.hwh is not None else args.bit.with_suffix(".hwh")
        addrs = resolve_from_hwh(hwh_path)
        regs = SgamesRegBank({k: MMIO(base, size) for k, (base, size) in addrs.items()})
        ver = verify_fpga_active_and_version(regs, check_sysfs=True)
    else:
        if not args.bit.is_file():
            raise SystemExit(f"[ERROR] Missing bitstream: {args.bit}")
        companion_hwh = args.hwh if args.hwh is not None else args.bit.with_suffix(".hwh")
        if not companion_hwh.is_file():
            raise SystemExit(f"[ERROR] Missing companion HWH metadata: {companion_hwh}")
        print(f"[SGAMES] Programming PYNQ-Z2 PL: {args.bit.name} ...", flush=True)
        ol = Overlay(str(args.bit))
        addrs = resolve_from_overlay(ol, expected_hwh=companion_hwh)
        regs = SgamesRegBank({k: MMIO(base, size) for k, (base, size) in addrs.items()})
        ver = verify_fpga_active_and_version(regs, check_sysfs=False)

    kbd_base, _ = addrs["kbd_gpio"]
    print(
        f"[SGAMES] Verified FPGA Online (kbd_gpio @ 0x{kbd_base:08X}) VERSION=0x{ver:08X} "
        "(1920x1080 @ 30.00 Hz HDMI, ZERO ARM game logic)",
        flush=True,
    )
    try:
        if args.reset:
            regs.write_keys(0)
            regs.write_ctrl(1)
            try:
                time.sleep(0.05)
            finally:
                regs.write_ctrl(0)
        print_telemetry(regs)

        if args.tty:
            run_tty_loop(regs, args.status)
        else:
            run_evdev_loop(regs, args.status)
    except (KeyboardInterrupt, _ShutdownRequested):
        pass
    finally:
        try:
            regs.write_keys(0)
            regs.write_ctrl(0)
        except Exception:
            pass


if __name__ == "__main__":
    main()
