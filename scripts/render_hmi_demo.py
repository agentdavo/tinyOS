#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""
render_hmi_demo.py — Reproducible 60.0-second miniOS CNC HMI demo generator.

Boots the live riscv64 miniOS kernel inside QEMU (`qemu-system-riscv64`), drives
real operator workflows via UART CLI + QMP virtio-input, captures native
1080x1920 RLE framebuffer snapshots (`ui_dump 1 rle`), composites smooth
crossfades and crisp burned-in subtitles, and muxes the SubRip track from
`docs/minios_hmi_demo_60s.srt` into an H.264 MP4 (`yuv420p`, 30 fps, 60.0s).

Usage:
    python scripts/render_hmi_demo.py --output path/to/minios_hmi_demo_60s.mp4
    python scripts/render_hmi_demo.py --output out.mp4 --reuse-captures tmp_frames
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from PIL import Image, ImageDraw, ImageFont


WIDTH = 1080
HEIGHT = 1920
FPS = 30
TOTAL_DURATION = 60.0
TOTAL_FRAMES = int(round(TOTAL_DURATION * FPS))  # 1800 frames exact

PROMPT = b"miniOS> "
RLE_RE = re.compile(rb"UI_DUMP_RLE\s+(\d+)\s+(\d+)\s+(\d+)\n")


@dataclass(frozen=True)
class Segment:
    key: str
    duration: float
    xfade: float = 0.25  # smooth crossfade INTO this segment from previous


@dataclass(frozen=True)
class SubtitleCue:
    index: int
    start: float
    end: float
    badge: str
    line1: str
    line2: str


# Exact 60.000s storyboard timeline (sum of durations == 60.0s).
SEGMENTS: List[Segment] = [
    # 0:00.0 - 0:06.0 — Hero Operator Dashboard
    Segment("dash_hero_1", 3.0, xfade=0.0),
    Segment("dash_hero_2", 3.0, xfade=0.25),

    # 0:06.0 - 0:15.0 — Live 5-Axis default-5axis 3D Machine Simulation (12 real poses)
    Segment("mv_00_home", 1.2, xfade=0.25),
    Segment("mv_01_tilt1", 0.6, xfade=0.10),
    Segment("mv_02_tilt2", 0.6, xfade=0.10),
    Segment("mv_03_rot90", 0.6, xfade=0.10),
    Segment("mv_04_x150", 0.6, xfade=0.10),
    Segment("mv_05_z110", 0.6, xfade=0.10),
    Segment("mv_06_a30", 0.6, xfade=0.10),
    Segment("mv_07_a35", 0.6, xfade=0.10),
    Segment("mv_08_xneg", 0.6, xfade=0.10),
    Segment("mv_09_y100", 0.6, xfade=0.10),
    Segment("mv_10_ret", 0.6, xfade=0.10),
    Segment("mv_11_clear", 1.8, xfade=0.12),

    # 0:15.0 - 0:22.0 — Program Browser, 3D Toolpath Preview & Mid-Program Restart
    Segment("prog_facing", 1.9, xfade=0.25),
    Segment("prog_pocket", 1.9, xfade=0.20),
    Segment("prog_restart_modal", 3.2, xfade=0.25),

    # 0:22.0 - 0:28.0 — Manual Jog & Live Motion Telemetry
    Segment("jog_1", 3.0, xfade=0.25),
    Segment("jog_2", 3.0, xfade=0.20),

    # 0:28.0 - 0:33.0 — MDI Console
    Segment("mdi_1", 2.5, xfade=0.25),
    Segment("mdi_2", 2.5, xfade=0.20),

    # 0:33.0 - 0:38.0 — Work & Tool Offsets
    Segment("offsets_1", 2.5, xfade=0.25),
    Segment("offsets_2", 2.5, xfade=0.20),

    # 0:38.0 - 0:46.0 — Tabbed TSV Easy Setup & EtherCAT Commissioning
    Segment("setup_service", 2.0, xfade=0.25),
    Segment("setup_ethercat", 2.5, xfade=0.25),
    Segment("setup_homing", 1.8, xfade=0.25),
    Segment("setup_network", 1.7, xfade=0.25),

    # 0:46.0 - 0:54.0 — Two-Tier Calibration, Probing & Lights-Out Automation
    Segment("cal_pec", 1.3, xfade=0.25),
    Segment("cal_geometry", 1.3, xfade=0.25),
    Segment("cal_sphere", 1.4, xfade=0.25),
    Segment("auto_probe", 1.4, xfade=0.25),
    Segment("auto_macros", 1.3, xfade=0.25),
    Segment("auto_lights_out", 1.3, xfade=0.25),

    # 0:54.0 - 0:60.0 — Axis Diagnostics / Alarms -> Final Hero Dashboard
    Segment("diag_axis", 1.8, xfade=0.25),
    Segment("diag_alarms", 1.6, xfade=0.25),
    Segment("dash_closing", 2.6, xfade=0.25),
]

SUBTITLES: List[SubtitleCue] = [
    SubtitleCue(1, 0.0, 3.0, "01  DASHBOARD",
                "miniOS CNC — Freestanding C++20 Bare-Metal OS",
                "Live 5-axis XYZBC DRO, homed badges, Cycle & isolated E-Stop"),
    SubtitleCue(2, 3.0, 6.0, "01  LIVE TELEMETRY",
                "Real-Time Spindle, Load & Program Progress",
                "Active G54/T01 tool-work strip and one-tap Quick Actions"),
    SubtitleCue(3, 6.0, 10.5, "02  RVV 3D SHADED SIM",
                "RV64GCBV VLEN=128 — Shaded 3D 5-Axis (X Y Z B C)",
                "RVV-accelerated GLES1: B trunnion cradle & C rotary table"),
    SubtitleCue(4, 10.5, 15.0, "02  STUDIO 3D & KINEMATICS",
                "Live B/C Trunnion: SHADED+EDGES & Smooth SHADED",
                "Synchronized X/Y/Z linear & tilting B / rotating C kinematics"),
    SubtitleCue(5, 15.0, 18.8, "03  PROGRAM BROWSER",
                "FAT32 G-Code Browser & Shaded 3D Toolpath Preview",
                "Dry-run WCS geometry for FACING.NGC, POCKET.NGC & DRILL.NGC"),
    SubtitleCue(6, 18.8, 22.0, "03  MID-PROGRAM RESTART",
                "Safe Mid-Program Restart Confirmation Modal",
                "Reconstructs Tool, WCS, Feed, Spindle & Coolant before start"),
    SubtitleCue(7, 22.0, 28.0, "04  MANUAL JOG",
                "Manual Jog & Live Closed-Loop Motion Telemetry",
                "Step increments, S-curve moves & feed/spindle override sliders"),
    SubtitleCue(8, 28.0, 33.0, "05  MDI CONSOLE",
                "Manual Data Input (MDI) G-Code Console",
                "Execute live G-code blocks with queue depth & status readback"),
    SubtitleCue(9, 33.0, 38.0, "06  WORK & TOOL OFFSETS",
                "Work (G54-G59) & 8-Tool Offset Tables",
                "Dark-slate inline editors with instant active-row highlight"),
    SubtitleCue(10, 38.0, 40.0, "07  EASY SETUP",
                "Tabbed TSV Easy Setup & Commissioning Hub",
                "Single-tap switching across Service, EtherCAT, Homing & Net"),
    SubtitleCue(11, 40.0, 42.5, "07  ETHERCAT RT",
                "Hard Real-Time EtherCAT Master (250 us / 4 kHz)",
                "Live OP state, WKC=3/3, CiA-402 drives & DC SYNC0 health"),
    SubtitleCue(12, 42.5, 46.0, "07  HOMING & NETWORK",
                "Guided CiA-402 Homing & UDP HMI Networking",
                "Touch, Index & Hardstop strategies plus live DHCP & ping diag"),
    SubtitleCue(13, 46.0, 50.0, "08  2-TIER CALIBRATION",
                "Pitch Error, Squareness & 21-Error Volumetric Comp",
                "Two-tier TSV comp_tabs with live sphere-fit computation"),
    SubtitleCue(14, 50.0, 54.0, "08  PROBING & BATCH",
                "Renishaw Probing, 17 TSV Macros & Lights-Out Batch",
                "Guided metrology cycles and 4-pallet unattended job scheduler"),
    SubtitleCue(15, 54.0, 57.4, "09  DIAGNOSTICS",
                "Per-Axis CiA-402 Diagnostics & Alarm History",
                "Following error, status/control words & live kernel log tail"),
    SubtitleCue(16, 57.4, 60.0, "10  MINIOS CNC",
                "miniOS — Freestanding C++20 RV64GCBV CNC OS",
                "Zero-dependency kernel, EtherCAT RT, RVV GLES1 3D & TSV HMI"),
]


def _find_tool(name: str, win_fallbacks: Sequence[str]) -> str:
    found = shutil.which(name)
    if found:
        return found
    for fb in win_fallbacks:
        if os.path.isfile(fb):
            return fb
    raise FileNotFoundError(f"Could not locate required tool '{name}'")


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _fmt_srt_ts(sec: float) -> str:
    ms = int(round(sec * 1000))
    h = ms // 3_600_000
    ms %= 3_600_000
    m = ms // 60_000
    ms %= 60_000
    s = ms // 1000
    ms %= 1000
    return f"{h:02d}:{m:02d}:{s:02d},{ms:03d}"


def write_srt(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    lines: List[str] = []
    for cue in SUBTITLES:
        lines.append(str(cue.index))
        lines.append(f"{_fmt_srt_ts(cue.start)} --> {_fmt_srt_ts(cue.end)}")
        lines.append(cue.line1)
        lines.append(cue.line2)
        lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def decode_rle_image(width: int, height: int, payload: bytes) -> Image.Image:
    out = bytearray()
    for i in range(0, len(payload) - 3, 4):
        out += payload[i + 1 : i + 4] * payload[i]
    expected = width * height * 3
    if len(out) != expected:
        raise RuntimeError(f"RLE decoded {len(out)} bytes, expected {expected}")
    return Image.frombytes("RGB", (width, height), bytes(out))


class QemuLiveSession:
    """Drives miniOS riscv64 in QEMU via UART CLI + QMP virtio-input."""

    def __init__(self, qemu_bin: str, elf: Path, sdcard: Path) -> None:
        self.ec_port = _free_port()
        self.qmp_port = _free_port()
        cmd = [
            qemu_bin,
            "-M", "virt",
            "-cpu", "rv64,b=true,v=true,vlen=128",
            "-smp", "4",
            "-m", "128M",
            "-bios", "none",
            "-global", "virtio-mmio.force-legacy=false",
            "-netdev", "user,id=n0",
            "-device", "virtio-net-device,netdev=n0",
            "-netdev", f"socket,id=n1,listen=:{self.ec_port}",
            "-device", "virtio-net-device,netdev=n1",
            "-netdev", f"socket,id=n2,connect=127.0.0.1:{self.ec_port}",
            "-device", "virtio-net-device,netdev=n2",
            "-device", "virtio-gpu-device",
            "-device", "virtio-keyboard-device",
            "-device", "virtio-tablet-device",
            "-drive", f"if=none,file={sdcard},format=raw,snapshot=on,id=miniosblk",
            "-device", "virtio-blk-device,drive=miniosblk",
            "-display", "none",
            "-serial", "stdio",
            "-qmp", f"tcp:127.0.0.1:{self.qmp_port},server,nowait",
            "-kernel", str(elf),
        ]
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=0,
        )
        self.q: "queue.Queue[bytes]" = queue.Queue()
        self.buf = bytearray()
        self._stop = False
        threading.Thread(target=self._reader, daemon=True).start()
        self.qmp_sock: Optional[socket.socket] = None
        self.qmp_f = None

    def _reader(self) -> None:
        assert self.proc.stdout is not None
        fd = self.proc.stdout.fileno()
        while not self._stop:
            try:
                chunk = os.read(fd, 65536)
            except OSError:
                break
            if not chunk:
                break
            self.q.put(chunk)

    def _pump(self, timeout: float = 0.05) -> None:
        try:
            self.buf.extend(self.q.get(timeout=timeout))
            while True:
                self.buf.extend(self.q.get_nowait())
        except queue.Empty:
            pass

    def read_until(self, needle: bytes, timeout: float = 30.0) -> bytes:
        end = time.monotonic() + timeout
        while True:
            idx = self.buf.find(needle)
            if idx != -1:
                cut = idx + len(needle)
                out = bytes(self.buf[:cut])
                del self.buf[:cut]
                return out
            rem = end - time.monotonic()
            if rem <= 0:
                tail = bytes(self.buf[-300:])
                raise TimeoutError(f"Timeout waiting for {needle!r}; tail={tail!r}")
            self._pump(min(0.08, rem))

    def drain(self, settle: float = 0.35, max_wait: float = 1.0) -> None:
        now = time.monotonic()
        end = now + settle
        hard_end = now + max(settle, max_wait)
        while time.monotonic() < end and time.monotonic() < hard_end:
            before = len(self.buf)
            self._pump(0.06)
            if len(self.buf) > before:
                end = min(hard_end, time.monotonic() + settle)
        self.buf.clear()

    def _tx_line_paced(self, text: str) -> None:
        assert self.proc.stdin is not None
        # Fixed byte-level UART pacing: immune to asynchronous kernel log lines
        # (e.g. periodic `[ec0] dc_drift`) that would otherwise spoof echo checks,
        # while keeping well below the NS16550A RX FIFO rate under QEMU TCG.
        for b in text.encode("ascii"):
            self.proc.stdin.write(bytes([b]))
            self.proc.stdin.flush()
            time.sleep(0.015)
        self.proc.stdin.write(b"\n")
        self.proc.stdin.flush()
        time.sleep(0.025)

    def cmd(self, text: str, timeout: float = 20.0, retries: int = 6) -> str:
        for attempt in range(retries):
            self._pump(0.01)
            self.buf.clear()
            self._tx_line_paced(text)
            try:
                out = self.read_until(PROMPT, timeout=timeout).decode("utf-8", "replace")
            except TimeoutError:
                print(f"  [retry {attempt+1}] UART timeout on '{text}', clearing line...", flush=True)
                assert self.proc.stdin is not None
                self.proc.stdin.write(b"\x15\n")
                self.proc.stdin.flush()
                try:
                    self.read_until(PROMPT, timeout=8.0)
                except TimeoutError:
                    pass
                time.sleep(0.15)
                continue
            if "unknown command:" not in out:
                return out
            print(f"  [retry {attempt+1}] UART glitch on '{text}', retrying...", flush=True)
            assert self.proc.stdin is not None
            self.proc.stdin.write(b"\x15\n")
            self.proc.stdin.flush()
            try:
                self.read_until(PROMPT, timeout=5.0)
            except TimeoutError:
                pass
            time.sleep(0.10)
        raise RuntimeError(f"CLI command failed after {retries} attempts: {text}")

    def capture_frame(self, out_path: Path, retries: int = 3) -> Image.Image:
        for attempt in range(retries):
            self._pump(0.01)
            self.buf.clear()
            self._tx_line_paced("ui_dump 1 rle")
            end = time.monotonic() + 90.0
            match = None
            while time.monotonic() < end:
                match = RLE_RE.search(self.buf)
                if match:
                    break
                if b"unknown command:" in self.buf:
                    break
                self._pump(0.05)
            if not match:
                print(f"  [retry {attempt+1}] ui_dump header miss, retrying...", flush=True)
                self.drain(0.2)
                continue
            w = int(match.group(1))
            h = int(match.group(2))
            sz = int(match.group(3))
            payload_start = match.end()
            needed = payload_start + sz
            while len(self.buf) < needed and time.monotonic() < end:
                self._pump(0.04)
            if len(self.buf) < needed:
                raise RuntimeError(f"Short RLE payload: {len(self.buf)-payload_start}/{sz}")
            payload = bytes(self.buf[payload_start:needed])
            del self.buf[:needed]
            # Wait for trailing prompt cleanly.
            self.read_until(PROMPT, timeout=30.0)
            img = decode_rle_image(w, h, payload)
            if img.size != (WIDTH, HEIGHT):
                img = img.resize((WIDTH, HEIGHT), Image.Resampling.LANCZOS)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            img.save(out_path)
            return img
        raise RuntimeError(f"Failed to capture {out_path.name}")

    def connect_qmp(self) -> None:
        self.qmp_sock = socket.create_connection(("127.0.0.1", self.qmp_port), timeout=5)
        self.qmp_sock.settimeout(5.0)
        self.qmp_f = self.qmp_sock.makefile("rwb", buffering=0)
        self.qmp_f.readline()  # greeting
        self.qmp_f.write(b'{"execute":"qmp_capabilities"}\n')
        self.qmp_f.readline()

    def _qmp(self, obj: dict) -> None:
        assert self.qmp_f is not None
        self.qmp_f.write((json.dumps(obj) + "\n").encode("ascii"))
        self.qmp_f.readline()

    def click(self, x: int, y: int) -> None:
        ax = int(x * 32767 / WIDTH)
        ay = int(y * 32767 / HEIGHT)
        self._qmp({"execute": "input-send-event", "arguments": {"events": [
            {"type": "abs", "data": {"axis": "x", "value": ax}},
            {"type": "abs", "data": {"axis": "y", "value": ay}},
        ]}})
        time.sleep(0.05)
        self._qmp({"execute": "input-send-event", "arguments": {"events": [
            {"type": "btn", "data": {"down": True, "button": "left"}},
        ]}})
        time.sleep(0.06)
        self._qmp({"execute": "input-send-event", "arguments": {"events": [
            {"type": "btn", "data": {"down": False, "button": "left"}},
        ]}})
        time.sleep(0.20)

    def send_key(self, qcode: str, shift: bool = False) -> None:
        events = []
        if shift:
            events.append({"type": "key", "data": {"down": True, "key": {"type": "qcode", "data": "shift"}}})
        events.append({"type": "key", "data": {"down": True, "key": {"type": "qcode", "data": qcode}}})
        self._qmp({"execute": "input-send-event", "arguments": {"events": events}})
        time.sleep(0.025)
        events_up = [{"type": "key", "data": {"down": False, "key": {"type": "qcode", "data": qcode}}}]
        if shift:
            events_up.append({"type": "key", "data": {"down": False, "key": {"type": "qcode", "data": "shift"}}})
        self._qmp({"execute": "input-send-event", "arguments": {"events": events_up}})
        time.sleep(0.03)

    def type_text(self, text: str, press_enter: bool = False) -> None:
        # Send unshifted keys so miniOS's virtio-keyboard decoder never emits
        # shift-prefix artefacts; G-code parser is case-insensitive.
        for ch in text.lower():
            if ch == " ":
                self.send_key("spc")
            elif ch == ".":
                self.send_key("dot")
            elif ch == "-":
                self.send_key("minus")
            elif "a" <= ch <= "z" or "0" <= ch <= "9":
                self.send_key(ch)
        if press_enter:
            self.send_key("ret")
        time.sleep(0.25)

    def close(self) -> None:
        self._stop = True
        if self.qmp_sock:
            try:
                self.qmp_sock.close()
            except Exception:
                pass
        try:
            self.proc.terminate()
            self.proc.wait(timeout=5)
        except Exception:
            self.proc.kill()


def capture_all_live_frames(qemu_bin: str, elf: Path, sdcard: Path, cap_dir: Path) -> None:
    """Boot miniOS riscv64 in QEMU and capture every storyboard frame live."""
    cap_dir.mkdir(parents=True, exist_ok=True)
    sess = QemuLiveSession(qemu_bin, elf, sdcard)

    def snap(key: str, settle: float = 0.25) -> Image.Image:
        if settle > 0:
            time.sleep(settle)
        print(f"  [capture] {key}.png", flush=True)
        return sess.capture_frame(cap_dir / f"{key}.png")

    try:
        print("[1/4] Booting miniOS riscv64 in QEMU...", flush=True)
        sess.read_until(b"miniOS CLI ready.", timeout=60.0)
        sess.read_until(PROMPT, timeout=30.0)
        # Allow DHCP lease + EtherCAT OP bring-up + virtio-gpu initial flush.
        time.sleep(3.0)
        sess.drain(0.4)
        sess.connect_qmp()

        # Prepare rich, realistic CNC machine state before first capture.
        # Note: motion counts map at 100 counts/mm (10 um/count), so 12450 -> 124.500 mm.
        print("[2/4] Capturing live HMI storyboard frames...", flush=True)
        sess.cmd("ec_clear_fault")
        sess.cmd("program_select FACING.NGC")
        sess.cmd("program_sim FACING.NGC")
        sess.cmd("offset_select g54")
        sess.cmd("move 0 12450")
        sess.cmd("move 1 -6825")
        sess.cmd("move 2 18500")
        sess.cmd("move 3 1500")
        sess.cmd("move 4 4500")
        time.sleep(0.6)

        # --- Scene 1: Hero Operator Dashboard ---
        sess.cmd("ui_page dashboard")
        # Clear any boot-time alarm via RESET (x=906, y=546), then HOME (x=906, y=670)
        sess.cmd("ec_clear_fault")
        sess.click(906, 546)  # RESET
        sess.click(906, 670)  # HOME
        time.sleep(0.30)
        snap("dash_hero_1", settle=0.20)

        # Update spindle, feed override & motion for live telemetry shift
        sess.cmd("ec_clear_fault")
        sess.click(906, 546)  # RESET so spindle isn't alarm-gated
        sess.cmd("spindle 12000")
        sess.cmd("override 0 feed 1150")
        sess.cmd("move 0 16240")
        sess.cmd("move 1 -4120")
        sess.cmd("move 2 14200")
        sess.cmd("move 3 -2250")
        sess.cmd("move 4 9000")
        time.sleep(0.6)
        snap("dash_hero_2", settle=0.20)

        # --- Scene 2: Live 5-Axis default-5axis 3D Machine Simulation (12 poses) ---
        # Showcase both SHADED+EDGES (crisp CAD creases) and smooth studio SHADED mode.
        sess.cmd("view_shade shaded_edges")
        sess.cmd("ui_page machine_view")
        sess.cmd("kin clear")
        snap("mv_00_home", settle=0.35)

        poses: List[Tuple[str, List[str]]] = [
            ("mv_01_tilt1", ["kin B -20", "kin C 25"]),
            ("mv_02_tilt2", ["kin B -35", "kin C 45"]),
            ("mv_03_rot90", ["kin B -35", "kin C 90", "kin X 80"]),
            ("mv_04_x150",  ["kin B -15", "kin C 120", "kin X 150", "kin Y -60"]),
            ("mv_05_z110",  ["kin B 10",  "kin C 165", "kin X 150", "kin Y -100", "kin Z 110"]),
            ("mv_06_a30",   ["view_shade shaded", "kin B 30",  "kin C 210", "kin X 70",  "kin Y -100", "kin Z 180"]),
            ("mv_07_a35",   ["kin B 35",  "kin C 255", "kin X -80", "kin Y -40",  "kin Z 160"]),
            ("mv_08_xneg",  ["kin B 20",  "kin C 300", "kin X -150","kin Y 60",   "kin Z 90"]),
            ("mv_09_y100",  ["kin B -10", "kin C 330", "kin X -70", "kin Y 100",  "kin Z 45"]),
            ("mv_10_ret",   ["view_shade shaded_edges", "kin B -25", "kin C 350", "kin X 40",  "kin Y 30",   "kin Z 15"]),
            ("mv_11_clear", ["kin clear"]),
        ]
        for key, kcmds in poses:
            for kc in kcmds:
                sess.cmd(kc)
            # Trigger redraw on machine_view via ui_page before dumping.
            sess.cmd("ui_page machine_view")
            snap(key, settle=0.18)

        # --- Scene 3: Program Browser, 3D Toolpath Preview & Mid-Program Restart ---
        sess.cmd("program_select FACING.NGC")
        sess.cmd("program_sim FACING.NGC")
        sess.cmd("ui_page program")
        snap("prog_facing", settle=0.25)

        sess.cmd("program_select POCKET.NGC")
        sess.cmd("program_sim POCKET.NGC")
        sess.cmd("ui_page program")
        snap("prog_pocket", settle=0.25)

        # Trigger GOTO LINE -> restart_confirm modal via QMP input
        sess.click(410, 1212)  # restart_line input box
        sess.send_key("backspace")
        sess.type_text("4", press_enter=True)
        time.sleep(0.35)
        img_modal = snap("prog_restart_modal", settle=0.20)
        # Verify modal dialog rendered (border at x=40..1040, y=140 is #38BDF8 cyan);
        # if QMP input didn't open it, invoke it cleanly via CLI `ui_page restart_confirm`.
        r, g, b = img_modal.getpixel((540, 140))
        if not (b > 160 and g > 130):
            print("  [info] Opening restart_confirm via ui_page fallback...", flush=True)
            sess.cmd("ui_page restart_confirm")
            snap("prog_restart_modal", settle=0.25)
        # Dismiss modal cleanly via CANCEL button (x=773, y=1300)
        sess.click(773, 1300)
        time.sleep(0.25)

        # --- Scene 4: Manual Jog & Live Motion Telemetry ---
        sess.cmd("ec_clear_fault")
        sess.cmd("override 0 feed 1150")
        sess.cmd("override 0 spindle 950")
        sess.cmd("spindle 10500")
        sess.cmd("ui_page jog")
        sess.click(672, 1080)  # RESET button on jog page
        snap("jog_1", settle=0.25)

        sess.cmd("move 0 21500")
        sess.cmd("move 1 -9250")
        sess.cmd("move 2 8400")
        sess.cmd("move 3 3000")
        sess.cmd("move 4 13500")
        sess.click(667, 494)  # Select Z axis button (5-axis bar: X Y Z B C)
        sess.click(781, 590)  # Select 0.100 step
        time.sleep(0.6)
        snap("jog_2", settle=0.25)

        # --- Scene 5: MDI Console ---
        sess.cmd("ui_page mdi")
        sess.click(540, 305)  # CLEAR
        sess.click(540, 184)  # MDI input field
        sess.type_text("g01 x45 y20 f600", press_enter=False)
        snap("mdi_1", settle=0.20)
        sess.send_key("ret")  # Submit block via Enter
        time.sleep(0.45)
        sess.click(540, 305)  # CLEAR input before typing next block
        sess.click(540, 184)
        sess.type_text("g00 z50 m03 s9000", press_enter=False)
        snap("mdi_2", settle=0.25)

        # --- Scene 6: Work & Tool Offsets ---
        sess.cmd("offset_select g54")
        sess.cmd("ui_page offsets")
        snap("offsets_1", settle=0.25)

        sess.cmd("offset_select g55")
        sess.click(120, 1038)  # Tap T3 row button
        time.sleep(0.25)
        snap("offsets_2", settle=0.25)

        # --- Scene 7: Tabbed TSV Easy Setup & EtherCAT Commissioning ---
        sess.cmd("ec_clear_fault")
        sess.cmd("ui_page service")
        snap("setup_service", settle=0.25)

        sess.cmd("ec_clear_fault")
        sess.cmd("ui_page ethercat")
        snap("setup_ethercat", settle=0.20)

        sess.cmd("ui_page homing")
        sess.click(880, 491)  # Select INDEX MARK strategy
        snap("setup_homing", settle=0.25)

        sess.cmd("ui_page network")
        snap("setup_network", settle=0.25)

        # --- Scene 8: Two-Tier Calibration, Probing & Lights-Out Automation ---
        sess.cmd("cal_clear 0")
        sess.cmd("cal_add 0 0 0")
        sess.cmd("cal_add 0 50000 12")
        sess.cmd("cal_add 0 100000 -8")
        sess.cmd("cal_add 0 150000 15")
        sess.cmd("cal_add 0 200000 -5")
        sess.cmd("cal_enable 0 1")
        sess.cmd("ui_page pec")
        snap("cal_pec", settle=0.25)

        sess.cmd("cal_geometry xy 18")
        sess.cmd("cal_geometry xz -12")
        sess.cmd("cal_geometry yz 9")
        sess.cmd("cal_geo_enable 1")
        sess.cmd("ui_page geometry")
        snap("cal_geometry", settle=0.25)

        sess.cmd("sphere_clear")
        sess.cmd("sphere_config 20 3000")
        sess.cmd("sphere_add 100000 0 0 100018 4 -2")
        sess.cmd("sphere_add -100000 0 0 -99984 -3 2")
        sess.cmd("sphere_add 0 100000 0 6 100014 -3")
        sess.cmd("sphere_add 0 -100000 0 -5 -99988 2")
        sess.cmd("sphere_add 0 0 100000 -2 3 100011")
        sess.cmd("sphere_add 70710 70710 70710 70724 70719 70717")
        sess.cmd("sphere_add -70710 70710 70710 -70698 70721 70716")
        sess.cmd("sphere_compute")
        sess.cmd("sphere_enable 1")
        sess.cmd("ui_page sphere")
        snap("cal_sphere", settle=0.25)

        sess.cmd("ui_page probe")
        sess.click(540, 407)  # Select BORE CENTER cycle
        snap("auto_probe", settle=0.25)

        sess.cmd("ui_page macros")
        snap("auto_macros", settle=0.25)

        sess.cmd("pallet_assign P01 FACING.NGC 0")
        sess.cmd("pallet_assign P02 POCKET.NGC 1")
        sess.cmd("pallet_assign P03 DRILL.NGC 2")
        sess.cmd("pallet_status P01 cutting")
        sess.cmd("pallet_status P02 loaded")
        sess.cmd("pallet_status P03 loaded")
        sess.cmd("ui_page lights_out")
        snap("auto_lights_out", settle=0.25)

        # --- Scene 9: Axis Diagnostics / Alarms -> Final Hero Dashboard ---
        sess.cmd("ui_page axis_status")
        snap("diag_axis", settle=0.25)

        sess.cmd("ui_page alarms")
        snap("diag_alarms", settle=0.25)

        sess.cmd("ec_clear_fault")
        sess.cmd("program_select FACING.NGC")
        sess.cmd("offset_select g54")
        sess.cmd("ui_page dashboard")
        sess.click(906, 546)  # RESET for clean closing hero banner
        snap("dash_closing", settle=0.25)

    finally:
        sess.close()


def _load_fonts() -> Tuple[ImageFont.FreeTypeFont, ImageFont.FreeTypeFont, ImageFont.FreeTypeFont]:
    bold_candidates = [
        r"C:\Windows\Fonts\segoeuib.ttf",
        r"C:\Windows\Fonts\arialbd.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ]
    reg_candidates = [
        r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]

    def pick(paths: Sequence[str], size: int) -> ImageFont.FreeTypeFont:
        for p in paths:
            if os.path.isfile(p):
                return ImageFont.truetype(p, size)
        return ImageFont.load_default()

    return (
        pick(bold_candidates, 17),  # badge
        pick(bold_candidates, 29),  # line 1 headline
        pick(reg_candidates, 23),   # line 2 detail
    )


def build_subtitle_overlay(
    cue: SubtitleCue,
    progress: float,
    alpha_scale: float,
    fonts: Tuple[ImageFont.FreeTypeFont, ImageFont.FreeTypeFont, ImageFont.FreeTypeFont],
) -> Image.Image:
    """Render a crisp, semi-transparent industrial dark-slate subtitle pill."""
    font_badge, font_h1, font_h2 = fonts
    overlay = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    # Positioned cleanly just above the persistent bottom_nav (y=1736..1920),
    # keeping top headers, setup_tabs, 3D machine viewport (y=122..1382),
    # 3D live DRO strip (y=1398..1524), restart_confirm modal (y=140..1580),
    # and bottom_nav (y=1736..1920) 100% unobstructed.
    x0, y0, x1, y1 = 36, 1592, 1044, 1722
    radius = 16

    def a(val: int) -> int:
        return max(0, min(255, int(round(val * alpha_scale))))

    # Subtle outer drop shadow for visual separation
    draw.rounded_rectangle(
        (x0 - 4, y0 - 2, x1 + 4, y1 + 6),
        radius=radius + 3,
        fill=(2, 6, 14, a(145)),
    )

    # Main frosted dark-slate pill
    draw.rounded_rectangle(
        (x0, y0, x1, y1),
        radius=radius,
        fill=(8, 14, 28, a(234)),
        outline=(56, 189, 248, a(215)),
        width=2,
    )

    # Left cyan accent bar
    draw.rounded_rectangle(
        (x0 + 10, y0 + 14, x0 + 18, y1 - 14),
        radius=4,
        fill=(56, 189, 248, a(255)),
    )

    # Chapter tag badge (top-left inside pill)
    bx0, by0 = x0 + 34, y0 + 12
    bbox = draw.textbbox((0, 0), cue.badge, font=font_badge)
    bw = bbox[2] - bbox[0]
    draw.rounded_rectangle(
        (bx0, by0, bx0 + bw + 20, by0 + 25),
        radius=6,
        fill=(14, 116, 144, a(210)),
        outline=(56, 189, 248, a(230)),
        width=1,
    )
    draw.text((bx0 + 10, by0 + 2), cue.badge, font=font_badge, fill=(224, 242, 254, a(255)))

    # Right-aligned timestamp indicator inside pill header
    def _mmss(sec: float) -> str:
        s_int = int(sec + 0.001)
        return f"{s_int // 60}:{s_int % 60:02d}"

    ts_str = f"{_mmss(cue.start)} - {_mmss(cue.end)}  |  60s DEMO"
    tbbox = draw.textbbox((0, 0), ts_str, font=font_badge)
    tw = tbbox[2] - tbbox[0]
    draw.text((x1 - 24 - tw, by0 + 2), ts_str, font=font_badge, fill=(148, 163, 184, a(225)))

    # Headline (Line 1) & Detail (Line 2)
    draw.text((x0 + 34, y0 + 44), cue.line1, font=font_h1, fill=(248, 250, 252, a(255)))
    draw.text((x0 + 34, y0 + 82), cue.line2, font=font_h2, fill=(203, 213, 225, a(245)))

    # Crisp 3px timeline progress bar along bottom edge of pill
    bar_x0, bar_x1 = x0 + 18, x1 - 18
    bar_y0, bar_y1 = y1 - 7, y1 - 4
    draw.rectangle((bar_x0, bar_y0, bar_x1, bar_y1), fill=(30, 41, 59, a(220)))
    fill_x = bar_x0 + int(round((bar_x1 - bar_x0) * max(0.0, min(1.0, progress))))
    if fill_x > bar_x0:
        draw.rectangle((bar_x0, bar_y0, fill_x, bar_y1), fill=(56, 189, 248, a(255)))

    return overlay


def composite_and_encode(
    cap_dir: Path,
    srt_path: Path,
    out_mp4: Path,
    ffmpeg_bin: str,
) -> None:
    """Render exact 60.0s (1800 frames @ 30fps) H.264 MP4 with burned + soft subs."""
    print("[3/4] Loading captured frames & compositing 60.0s timeline...", flush=True)
    total_seg_dur = sum(s.duration for s in SEGMENTS)
    if abs(total_seg_dur - TOTAL_DURATION) > 1e-6:
        raise ValueError(f"Storyboard sums to {total_seg_dur:.3f}s, expected {TOTAL_DURATION:.3f}s")

    images = {}
    for seg in SEGMENTS:
        if seg.key not in images:
            p = cap_dir / f"{seg.key}.png"
            if not p.is_file():
                raise FileNotFoundError(f"Missing captured frame: {p}")
            images[seg.key] = Image.open(p).convert("RGB")

    # Build frame-exact segment schedule
    seg_ranges: List[Tuple[int, int, Segment, Optional[Segment]]] = []
    cur_t = 0.0
    prev_seg: Optional[Segment] = None
    for idx, seg in enumerate(SEGMENTS):
        f_start = int(round(cur_t * FPS))
        cur_t += seg.duration
        f_end = TOTAL_FRAMES if idx == len(SEGMENTS) - 1 else int(round(cur_t * FPS))
        seg_ranges.append((f_start, f_end, seg, prev_seg))
        prev_seg = seg

    fonts = _load_fonts()
    out_mp4.parent.mkdir(parents=True, exist_ok=True)

    ff_cmd = [
        ffmpeg_bin,
        "-y",
        "-f", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{WIDTH}x{HEIGHT}",
        "-r", str(FPS),
        "-i", "pipe:0",
        "-i", str(srt_path),
        "-map", "0:v:0",
        "-map", "1:s:0",
        "-c:v", "libx264",
        "-preset", "medium",
        "-crf", "18",
        "-pix_fmt", "yuv420p",
        "-c:s", "mov_text",
        "-metadata:s:s:0", "language=eng",
        "-metadata:s:s:0", "title=English",
        "-metadata", "title=miniOS CNC HMI 60-Second Live Showcase",
        "-movflags", "+faststart",
        str(out_mp4),
    ]
    print(f"[4/4] Encoding {TOTAL_FRAMES} frames -> {out_mp4} ...", flush=True)
    proc = subprocess.Popen(
        ff_cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    assert proc.stdin is not None

    def find_cue(t: float) -> Optional[SubtitleCue]:
        for c in SUBTITLES:
            if c.start <= t < c.end:
                return c
        return SUBTITLES[-1]

    # Pre-cache static base + static subtitle overlay where possible to keep
    # encoding super fast while smoothly animating crossfades + progress bar.
    fade_sec = 0.14
    seg_idx = 0
    for f in range(TOTAL_FRAMES):
        while seg_idx + 1 < len(seg_ranges) and f >= seg_ranges[seg_idx][1]:
            seg_idx += 1
        f_start, f_end, seg, prev_seg = seg_ranges[seg_idx]
        t = f / FPS

        xfade_frames = int(round(seg.xfade * FPS))
        if prev_seg is not None and xfade_frames > 0 and (f - f_start) < xfade_frames:
            alpha = (f - f_start + 1) / (xfade_frames + 1)
            base_img = Image.blend(images[prev_seg.key], images[seg.key], alpha)
        else:
            base_img = images[seg.key]

        cue = find_cue(t)
        if cue is not None:
            dt_in = t - cue.start
            dt_out = cue.end - t
            a_in = min(1.0, dt_in / fade_sec) if cue.index > 1 else 1.0
            a_out = min(1.0, dt_out / fade_sec) if cue.index < len(SUBTITLES) else 1.0
            sub_alpha = max(0.0, min(a_in, a_out))
            ov = build_subtitle_overlay(cue, t / TOTAL_DURATION, sub_alpha, fonts)
            frame_rgba = base_img.convert("RGBA")
            frame_rgba.alpha_composite(ov)
            frame_rgb = frame_rgba.convert("RGB")
        else:
            frame_rgb = base_img

        proc.stdin.write(frame_rgb.tobytes())
        if (f + 1) % 300 == 0:
            print(f"  encoded {f+1}/{TOTAL_FRAMES} frames ({(f+1)/FPS:.1f}s)...", flush=True)

    proc.stdin.close()
    _, err = proc.communicate()
    if proc.returncode != 0:
        raise RuntimeError(f"ffmpeg failed (rc={proc.returncode}):\n{err.decode('utf-8', 'replace')}")
    print(f"Rendered successfully: {out_mp4} ({out_mp4.stat().st_size:,} bytes)", flush=True)


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description="Capture & render 60s miniOS HMI demo video")
    ap.add_argument("--elf", type=Path, default=repo_root / "build/riscv64/miniOS_kernel_riscv64.elf")
    ap.add_argument("--sdcard", type=Path, default=repo_root / "sdcard.img")
    ap.add_argument("--srt", type=Path, default=repo_root / "docs/minios_hmi_demo_60s.srt")
    ap.add_argument("--output", type=Path, required=True, help="Output MP4 path")
    ap.add_argument("--capture-dir", type=Path, default=None, help="Directory to store raw live PNG captures")
    ap.add_argument("--reuse-captures", action="store_true", help="Skip QEMU capture and reuse existing PNGs in --capture-dir")
    args = ap.parse_args()

    write_srt(args.srt)
    print(f"Wrote SubRip subtitles: {args.srt}", flush=True)

    ffmpeg_bin = _find_tool("ffmpeg", [r"C:\msys64\ucrt64\bin\ffmpeg.exe"])

    tmp_ctx = None
    if args.capture_dir is None:
        tmp_ctx = tempfile.TemporaryDirectory(prefix="minios_hmi_demo_")
        cap_dir = Path(tmp_ctx.name)
    else:
        cap_dir = args.capture_dir

    try:
        if not args.reuse_captures:
            if not args.elf.is_file():
                raise FileNotFoundError(
                    f"riscv64 ELF not found: {args.elf}. Build first with `make -j8`."
                )
            qemu_bin = _find_tool("qemu-system-riscv64", [r"C:\msys64\ucrt64\bin\qemu-system-riscv64.exe"])
            capture_all_live_frames(qemu_bin, args.elf, args.sdcard, cap_dir)
        composite_and_encode(cap_dir, args.srt, args.output, ffmpeg_bin)
    finally:
        if tmp_ctx is not None:
            tmp_ctx.cleanup()

    return 0


if __name__ == "__main__":
    sys.exit(main())
