#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""
Ask a running miniOS for its state over the HMI's UDP port (read-only).

    python3 scripts/hmi_udp_probe.py --port 5000 discover
    python3 scripts/hmi_udp_probe.py --port 5000 status
    python3 scripts/hmi_udp_probe.py --port 5000 get door_closed

The message layout mirrors RawMessageHeader, StatusPayload and SymbolPayload
in hmi/hmi_service.cpp. Exit code: 0 answered, 1 refused, 2 no valid answer.
"""

import argparse
import ipaddress
import socket
import struct
import sys

MAGIC = 0x4D484D49
VERSION = 1
HEADER = struct.Struct("<IBBBBHH")          # magic, version, opcode, status, -, length, sequence
STATUS = struct.Struct("<BBBxHHIIIII24s")
SYMBOL = struct.Struct("<B3xi32s")          # type, value, name
OPCODES = {"discover": 1, "status": 2, "get": 3}
ERRORS = {1: "bad frame", 2: "unsupported", 3: "not found", 4: "not writable"}


def text(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("ascii", "replace")


def ask(host: str, port: int, timeout: float, opcode: int, payload: bytes) -> tuple[int, bytes]:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout)
        s.connect((host, port))
        s.send(HEADER.pack(MAGIC, VERSION, opcode, 0, 0, len(payload), 0) + payload)
        data = s.recv(2048)
    if len(data) < HEADER.size:
        raise ValueError("answer is too short")
    magic, version, got, status, _, length, _ = HEADER.unpack_from(data)
    body = data[HEADER.size:HEADER.size + length]
    if magic != MAGIC or version != VERSION or got != opcode or len(body) != length:
        raise ValueError("answer is not a miniOS HMI message")
    return status, body


def main() -> int:
    p = argparse.ArgumentParser(description="Query a running miniOS over UDP (read-only).")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--timeout", type=float, default=2.0, help="seconds to wait for the answer")
    p.add_argument("command", choices=OPCODES)
    p.add_argument("name", nargs="?", help="symbol name, for get")
    args = p.parse_args()

    payload = b""
    if args.command == "get":
        name = (args.name or "").encode("ascii", "replace")
        if not 0 < len(name) <= 32:
            p.error("get needs a symbol name of 1 to 32 characters")
        payload = SYMBOL.pack(0, 0, name)

    try:
        status, body = ask(args.host, args.port, args.timeout, OPCODES[args.command], payload)
        if status:
            print(f"{args.command}: refused, {ERRORS.get(status, status)}", file=sys.stderr)
            return 1
        if args.command == "discover":
            print(text(body))
        elif args.command == "status":
            a, b, _, na, nb, ca, cb, ip, mask, gw, page = STATUS.unpack(body)
            ip, mask, gw = (ipaddress.IPv4Address(v) for v in (ip, mask, gw))
            print(f"status ec_a: state={a} slaves={na} cycles={ca} "
                  f"ec_b: state={b} slaves={nb} cycles={cb} "
                  f"ip={ip} mask={mask} gw={gw} page={text(page)}")
        else:
            _, value, name = SYMBOL.unpack(body)
            print(f"{text(name)}={value}")
    except (OSError, ValueError, struct.error) as e:
        print(f"{args.command}: no valid answer from {args.host}:{args.port} ({e})", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
