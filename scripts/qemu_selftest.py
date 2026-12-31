#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Drive a single QEMU test or wall-clock probe, bounded in host time by qemu_run.sh."""

import re
import subprocess
import sys
import time


def run(command, probe):
    cli = bus = sent = stopped = False
    timing = set()
    failed = False
    operational = wire = False
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT) as guest:
        try:
            for line in guest.stdout:
                sys.stdout.buffer.write(line)
                sys.stdout.buffer.flush()
                cli |= b"miniOS CLI ready" in line
                bus |= b"[bus_config m0/eth1] all slaves OK" in line
                wire |= b"[rv64] test wire" in line
                if not sent and cli and bus:
                    if wire == probe:
                        print("Wrong kernel for the selected network test", file=sys.stderr)
                        return 1
                    if probe:
                        # Sample several seconds of live socket traffic after configuration.
                        time.sleep(5)
                    guest.stdin.write(b"ec\nec_hist\n" if probe else b"test all\n")
                    guest.stdin.flush()
                    sent = True
                if not sent:
                    continue

                if probe:
                    match = re.search(rb"ec0 nic=1 state=OP .* wkc=([1-9]\d*)/(\d+)", line)
                    if match:
                        operational = match[1] == match[2]
                    if b"ec1:wait:" in line:
                        if not operational:
                            print("VirtIO master did not report OP with matching WKC", file=sys.stderr)
                            return 1
                        return 0
                    continue

                # The synthetic ec9 rig intentionally trips both watchdogs.
                # Live masters must not lose the bus, even if RESET recovers.
                if re.search(rb"\[ec[01]\] FAULT TRIPPED .*?(deadline miss|no reply from the bus)", line):
                    failed = True
                match = re.search(rb"stop (ec[01]) misses=(\d+) .*overrun_trips=(\d+)", line)
                if match:
                    timing.add(match[1])
                    failed |= int(match[2]) != 0 or int(match[3]) != 0
                if re.search(rb"stop test: [1-9]\d* checks, 0 failed, 0 attempts repeated => PASSED", line):
                    stopped = True
                summary = re.search(rb"Tests completed: ([1-9]\d*), (\d+) failed", line)
                if summary:
                    if failed or not stopped or len(timing) != 2:
                        print("Missing or unclean stop / EtherCAT timing result", file=sys.stderr)
                        return 1
                    return 0 if summary[2] == b"0" else 1
            print("QEMU exited before the test summary", file=sys.stderr)
            return 1
        finally:
            if guest.poll() is None:
                guest.kill()


if __name__ == "__main__":
    sys.exit(run(sys.argv[2:], sys.argv[1] == "--probe"))
