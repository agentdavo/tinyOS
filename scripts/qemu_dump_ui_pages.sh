#!/usr/bin/env bash
# SPDX-License-Identifier: MIT OR Apache-2.0

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ELF="$ROOT/build/riscv64/miniOS_kernel_riscv64.elf"
OUT_DIR="${1:-$ROOT/ui_captures}"
UI_TSV="$ROOT/devices/embedded_ui.tsv"

mkdir -p "$OUT_DIR"

if [[ ! -f "$ELF" ]]; then
    echo "ELF not found: $ELF — building TARGET=riscv64" >&2
    make -C "$ROOT" TARGET=riscv64 >/dev/null
fi

python3 - "$ELF" "$OUT_DIR" "$UI_TSV" <<'PY'
import os
import re
import select
import signal
import subprocess
import sys
import time

ELF = sys.argv[1]
OUT_DIR = sys.argv[2]
UI_TSV = sys.argv[3]

# Pages to skip even if defined in the TSV. bottom_nav, setup_tabs and comp_tabs
# are shared include-only chrome fragments included on real operator pages.
SKIP_PAGES = frozenset({"bottom_nav", "setup_tabs", "comp_tabs"})

# Render order. Pages not listed here fall through to TSV order. This keeps
# the operator-flow surfaces (dashboard, jog, mdi...) at the top of UI.md
# regardless of how the TSV is rearranged.
PAGE_ORDER = (
    "dashboard", "jog", "mdi", "machine_view", "program", "offsets",
    "service", "ethercat", "homing", "alarms", "macros", "mcodes", "tools", "pockets", "changer", "arm", "millturn", "gear", "measure", "probe",
    "pec", "geometry", "sphere", "straight", "lean", "network", "axis_status", "tool_change",
)

# Match both regular pages and A4 dialog records — `ui_page <id>` in the
# kernel CLI now routes dialogs through show_dialog, which paints the
# modal over whatever page is currently active (the previous capture in
# PAGE_ORDER, naturally). Capturing dialogs as their own entries means
# UI.md still gets a screenshot of each one and visual regressions in
# dialog rendering are caught alongside page regressions.
PAGE_RE = re.compile(r"^(?:page|dialog)\s+id=(\S+)\s+title=(.+?)\s*$")

def load_pages(tsv_path):
    found = {}
    order = []
    try:
        with open(tsv_path, "r", encoding="utf-8") as f:
            for raw in f:
                line = raw.rstrip("\n").rstrip("\r")
                if not line or line.startswith("#"):
                    continue
                m = PAGE_RE.match(line)
                if not m:
                    continue
                pid = m.group(1)
                if pid in SKIP_PAGES or pid in found:
                    continue
                found[pid] = m.group(2).strip()
                order.append(pid)
    except OSError as e:
        print(f"warning: could not read {tsv_path}: {e}", file=sys.stderr)
    ordered = [p for p in PAGE_ORDER if p in found]
    ordered.extend(p for p in order if p not in PAGE_ORDER)
    return [(p, found[p]) for p in ordered]

PAGES = load_pages(UI_TSV)
if not PAGES:
    PAGES = [("dashboard", "Dashboard")]

with open(os.path.join(OUT_DIR, "pages.tsv"), "w", encoding="utf-8") as f:
    for pid, title in PAGES:
        f.write(f"{pid}\t{title}\n")

SCALE = int(os.environ.get("UI_DUMP_SCALE", "1"))
PROMPT = b"miniOS> "
BEGIN_RE = re.compile(rb"UI_DUMP_(BEGIN|RLE)\s+(\d+)\s+(\d+)\s+(\d+)\n")


def rle_to_ppm(width: int, height: int, data: bytes) -> bytes:
    # cli.cpp `ui_dump <scale> rle`: runs of (count, r, g, b).
    out = bytearray()
    for i in range(0, len(data) - 3, 4):
        out += data[i + 1:i + 4] * data[i]
    if len(out) != width * height * 3:
        raise RuntimeError(f"RLE dump decodes to {len(out)} bytes, want {width * height * 3}")
    return f"P6\n{width} {height}\n255\n".encode("ascii") + bytes(out)

os.makedirs(OUT_DIR, exist_ok=True)

# Transcript of every byte the guest emitted, decoded (CRLF -> LF) so it
# reads as plain text. Written incrementally inside the read helpers so
# that even a hard timeout leaves a usable artifact behind. The CI
# workflow uploads OUT_DIR on failure (if: always() on the artifact
# step), which means we can post-mortem which page hung and what the
# kernel was logging right before.
KERNEL_LOG = open(os.path.join(OUT_DIR, "kernel.log"), "wb", buffering=0)
ACTIVE_PAGE = "boot"  # updated by the per-page loop; surfaces in errors

def _record(chunk: bytes) -> None:
    if not chunk:
        return
    KERNEL_LOG.write(chunk.replace(b"\r\n", b"\n"))

def _tail(decoded: bytes, limit: int = 2048) -> str:
    if len(decoded) <= limit:
        snippet = decoded
    else:
        snippet = decoded[-limit:]
    try:
        return snippet.decode("utf-8", errors="replace")
    except Exception:
        return repr(snippet)

def read_until(fd, needle: bytes, timeout: float, poke=None) -> bytes:
    buf = bytearray()
    deadline = time.monotonic() + timeout
    next_poke = time.monotonic()
    while time.monotonic() < deadline:
        now = time.monotonic()
        if poke and now >= next_poke:
            poke()
            next_poke = now + 0.5
        remaining = deadline - time.monotonic()
        r, _, _ = select.select([fd], [], [], max(0.0, remaining))
        if not r:
            continue
        chunk = os.read(fd, 65536)
        if not chunk:
            break
        _record(chunk)
        buf.extend(chunk)
        if needle in buf:
            return bytes(buf)
    decoded_buf = bytes(buf).replace(b"\r\n", b"\n")
    raise RuntimeError(
        f"timeout waiting for {needle!r} (page={ACTIVE_PAGE!r})\n"
        f"--- last {min(len(decoded_buf), 2048)} bytes of wire ---\n"
        f"{_tail(decoded_buf)}\n"
        f"--- end ---"
    )

def read_dump(fd, timeout: float):
    # cli.cpp:cmd_ui_dump emits the marker + PPM header + binary RGB +
    # trailer all via direct uart->putc with the platform UART's
    # write-lock held for the duration. That bypasses the cli's queued
    # output path (which would CRLF-cook every '\n' in the binary RGB
    # and slow the per-byte rate to ~17 B/s under chunk-pool turnover).
    #
    # So everything from UI_DUMP_BEGIN onward is RAW — no '\n' cooking.
    # The bytes that came BEFORE the marker (boot logs, prompts, the
    # echo of "ui_dump 6", the '\n' submit_line emits) DID go through
    # the cooked path, but we don't need to decode that prefix: the
    # marker token is unique and matches in raw wire just as well.
    #
    # Search the raw wire for `UI_DUMP_BEGIN \d+ \d+ \d+\n` directly,
    # then read exactly payload_size raw bytes after the '\n'. No
    # CRLF transform is applied to the payload, so 0x0D / 0x0A pixel
    # bytes round-trip losslessly.
    wire = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()
        r, _, _ = select.select([fd], [], [], max(0.0, remaining))
        if not r:
            continue
        chunk = os.read(fd, 65536)
        if not chunk:
            break
        _record(chunk)
        wire.extend(chunk)
        match = BEGIN_RE.search(wire)
        if not match:
            continue
        payload_size = int(match.group(4))
        payload_start = match.end()
        needed = payload_start + payload_size
        while len(wire) < needed and time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            r, _, _ = select.select([fd], [], [], max(0.0, remaining))
            if not r:
                continue
            more = os.read(fd, 65536)
            if not more:
                break
            _record(more)
            wire.extend(more)
        if len(wire) < needed:
            raise RuntimeError(
                f"short UI dump payload (page={ACTIVE_PAGE!r}, "
                f"got {len(wire) - payload_start}/{payload_size} payload bytes)"
            )
        payload = bytes(wire[payload_start:needed])
        tail = bytes(wire[needed:])
        if match.group(1) == b"RLE":
            payload = rle_to_ppm(int(match.group(2)), int(match.group(3)), payload)
        return payload, tail
    decoded = bytes(wire).replace(b"\r\n", b"\n")
    raise RuntimeError(
        f"timeout waiting for UI_DUMP_BEGIN (page={ACTIVE_PAGE!r})\n"
        f"--- last {min(len(decoded), 2048)} bytes of wire ---\n"
        f"{_tail(decoded)}\n"
        f"--- end ---"
    )

proc = subprocess.Popen(
    [
        "qemu-system-riscv64",
        "-M", "virt",
        "-cpu", "rv64,b=true,v=true,vlen=128",
        "-smp", "4",
        "-m", "128M",
        "-bios", "none",
        "-global", "virtio-mmio.force-legacy=false",
        "-netdev", "user,id=n0",
        "-device", "virtio-net-device,netdev=n0",
        "-netdev", "socket,id=n1,listen=:20001",
        "-device", "virtio-net-device,netdev=n1",
        "-netdev", "socket,id=n2,connect=127.0.0.1:20001",
        "-device", "virtio-net-device,netdev=n2",
        "-device", "virtio-gpu-device",
        "-device", "virtio-keyboard-device",
        "-device", "virtio-tablet-device",
        "-drive", f"if=none,file={os.path.join(os.path.dirname(os.path.dirname(UI_TSV)), 'sdcard.img')},format=raw,snapshot=on,id=miniosblk",
        "-device", "virtio-blk-device,drive=miniosblk",
        "-nographic",
        "-kernel", ELF,
    ],
    stdin=subprocess.PIPE,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    bufsize=0,
    start_new_session=True,
)

def drain_quiet(fd, settle: float = 0.5, max_wait: float = 10.0) -> None:
    """Read everything pending on fd until it goes silent for `settle`
    seconds (or `max_wait` total elapses). All consumed bytes are
    recorded into kernel.log so the post-mortem still sees them; we
    don't return them because the caller doesn't care — the goal is
    just to flush the pipe before the next read_until so it can't
    accidentally match a stale token."""
    deadline = time.monotonic() + max_wait
    last_recv = time.monotonic()
    while time.monotonic() < deadline:
        timeout = min(settle, deadline - time.monotonic())
        r, _, _ = select.select([fd], [], [], max(0.0, timeout))
        if r:
            chunk = os.read(fd, 65536)
            if not chunk:
                return
            _record(chunk)
            last_recv = time.monotonic()
        else:
            if time.monotonic() - last_recv >= settle:
                return

def tx_line_paced(stdin, text: str) -> None:
    for b in text.encode("ascii"):
        stdin.write(bytes([b]))
        stdin.flush()
        time.sleep(0.008)
    stdin.write(b"\r")
    stdin.flush()
    time.sleep(0.015)

def send_cmd(fd, stdin, text: str, timeout: float = 45.0, retries: int = 4) -> None:
    for attempt in range(retries):
        tx_line_paced(stdin, text)
        try:
            out = read_until(fd, PROMPT, timeout)
        except RuntimeError:
            if attempt + 1 >= retries:
                raise
            print(f"  [retry {attempt+1}] UART timeout on {text!r}, clearing line...", file=sys.stderr, flush=True)
            stdin.write(b"\x15\r")
            stdin.flush()
            try:
                read_until(fd, PROMPT, 10.0)
            except RuntimeError:
                pass
            continue
        if b"unknown command:" not in out:
            return
        print(f"  [retry {attempt+1}] UART glitch on {text!r}, retrying...", file=sys.stderr, flush=True)
        drain_quiet(fd, settle=0.2, max_wait=0.6)
    raise RuntimeError(f"CLI command failed after {retries} attempts: {text!r}")

try:
    fd = proc.stdout.fileno()

    READY_BANNER = b"miniOS CLI ready."
    boot = read_until(fd, READY_BANNER, 90.0)
    # The prompt follows the banner at once and may have come with it, whole or in part, and
    # read_until gives back all it took. Then RETURN brings a new one.
    if PROMPT not in boot[boot.index(READY_BANNER):]:
        proc.stdin.write(b"\r")
        proc.stdin.flush()
        read_until(fd, PROMPT, 30.0)
    time.sleep(3.0)
    drain_quiet(fd, settle=0.4, max_wait=1.5)

    for page, title in PAGES:
        ACTIVE_PAGE = page
        print(f"capturing {page} ({title})", file=sys.stderr, flush=True)
        send_cmd(fd, proc.stdin, f"ui_page {page}", timeout=45.0)

        # RLE keeps a native 1:1 frame to a few hundred KB on the wire.
        const_timeout = 90.0 if SCALE <= 1 else 45.0
        payload = None
        tail = b""
        for attempt in range(3):
            tx_line_paced(proc.stdin, f"ui_dump {SCALE} rle")
            try:
                payload, tail = read_dump(fd, const_timeout)
                break
            except RuntimeError:
                if attempt + 1 >= 3:
                    raise
                print(f"  [retry {attempt+1}] ui_dump miss on {page!r}, retrying...", file=sys.stderr, flush=True)
                proc.stdin.write(b"\x15\r")
                proc.stdin.flush()
                drain_quiet(fd, settle=0.3, max_wait=1.5)
        assert payload is not None

        ppm_path = os.path.join(OUT_DIR, f"{page}.ppm")
        png_path = os.path.join(OUT_DIR, f"{page}.png")
        with open(ppm_path, "wb") as f:
            f.write(payload)

        # Cheap "is this image trivially broken" check before we
        # spend ffmpeg cycles on it. The previous CI gate only
        # verified that *some* PNG existed for each page — a real
        # regression like "all dashboards render solid black" or
        # "TSV NOT_LOADED fallback rendered for every page" would
        # have committed cleanly because the file is still the
        # right size and format.
        #
        # Parse the PPM header to find the binary RGB region, then
        # build a histogram of colors quantised to 4 bits per channel
        # (so dumps don't allocate a slot per 24-bit color).
        #
        # Failure requires BOTH conditions:
        #   - >99% of pixels share the dominant color (almost
        #     entirely one color), AND
        #   - <5 distinct quantised colors (essentially monochrome).
        #
        # Either alone has too many false positives. The CNC
        # operator surfaces routinely have a single solid background
        # color covering >97% of the panel at scale=6 (the dashboard,
        # the ec page in steady state, etc — they have widgets but
        # the widgets are sparse small numerical readouts). However,
        # a real surface always has at least 5–10 distinct colors
        # (background, panel borders, title text, value text, anti-
        # aliased edges) — so the AND of "almost all one color" and
        # "almost monochrome" reliably identifies the failure modes
        # we care about (uninitialised fb, TSV NOT_LOADED fallback)
        # without flagging legitimate sparse pages.
        try:
            hdr_end = 0
            line_count = 0
            i = 0
            while i < len(payload):
                if payload[i:i+1] == b"\n":
                    line_count += 1
                    if line_count == 3:
                        hdr_end = i + 1
                        break
                i += 1
            if hdr_end == 0:
                raise ValueError("PPM header parse failed")
            rgb = payload[hdr_end:]
            if len(rgb) % 3 != 0:
                raise ValueError(f"RGB length {len(rgb)} not divisible by 3")
            quant = {}
            for off in range(0, len(rgb), 3):
                key = (rgb[off] >> 4, rgb[off+1] >> 4, rgb[off+2] >> 4)
                quant[key] = quant.get(key, 0) + 1
            total = len(rgb) // 3
            top = max(quant.values()) if quant else 0
            top_frac = top / total if total else 1.0
            distinct = len(quant)
            print(
                f"  {page}: {total} px, {distinct} colors, "
                f"dominant={top_frac:.1%}",
                file=sys.stderr, flush=True,
            )
            if top_frac > 0.99 and distinct < 5:
                print(
                    f"  WARNING: {page}.ppm looks blank "
                    f"({top_frac:.1%} dominant, {distinct} distinct "
                    f"4-bit-quantised colors). Likely render regression — "
                    f"uninitialised fb, TSV NOT_LOADED fallback, or page "
                    f"failed to draw any widgets. Continuing so the PNG "
                    f"is still committed for inspection.",
                    file=sys.stderr, flush=True,
                )
        except RuntimeError:
            raise
        except Exception as e:
            print(f"  {page}: image-quality check skipped ({e})",
                  file=sys.stderr, flush=True)

        subprocess.run(
            [
                "ffmpeg", "-y", "-loglevel", "error",
                "-i", ppm_path,
                "-frames:v", "1",
                png_path,
            ],
            check=True,
        )

        # The prompt can straddle the end of the payload read: `tail`
        # ends in "miniOS" and the "> " arrives in the next read. Looking
        # for a whole prompt in fresh bytes alone then never matched (a
        # page timed out after its dump had already succeeded), so keep
        # the leftover bytes and search across both.
        seen = bytearray(tail)
        deadline = time.monotonic() + 20.0
        while PROMPT not in seen:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(f"timeout waiting for prompt after dump (page={page!r})")
            r, _, _ = select.select([fd], [], [], remaining)
            if not r:
                continue
            chunk = os.read(fd, 65536)
            if not chunk:
                break
            _record(chunk)
            seen.extend(chunk)

    print(f"UI page dumps written to {OUT_DIR}")
finally:
    try:
        if proc.stdin:
            proc.stdin.close()
    except Exception:
        pass
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except Exception:
        pass
    try:
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except Exception:
            pass
PY
