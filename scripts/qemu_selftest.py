#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Drive a single QEMU test or wall-clock probe, bounded in host time by qemu_run.sh."""

import re
import subprocess
import sys
import time


class TimingProbe:
    """Separate the transport regression guard from real-time acceptance."""

    def __init__(self):
        self.status = self.timing = self.cycle = False
        self.fault = False

    def observe(self, line):
        if b"[ec0] FAULT TRIPPED" in line:
            self.fault = True
        if b"ec0 nic=1 state=OP " in line:
            self.status = all(field in line.split() for field in (
                b"period=250us", b"wkc_err=0", b"trips=0", b"dl_fault=ok"))
        if b"ec0 misses=" in line:
            self.timing = all(field in line.split() for field in (
                b"misses=0", b"overrun_trips=0", b"overrun_streaks=0"))
        sample = re.search(rb"ec0:cycle: n=(\d+) .* max=(\d+)us", line)
        if sample:
            self.cycle = int(sample[1]) > 0 and int(sample[2]) < 250

    def clean(self):
        return self.status and self.timing and self.cycle and not self.fault


def run(command, probe, strict=False):
    rt = TimingProbe()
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
                if probe:
                    rt.observe(line)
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
                        if not rt.clean():
                            print("EtherCAT RT target not met or unverified "
                                  "(250 us period, max work <250 us, zero misses, WKC errors "
                                  "and trips)", file=sys.stderr)
                            if strict:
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
    sys.exit(run(sys.argv[2:], sys.argv[1] in ("--probe", "--probe-rt"),
                 strict=sys.argv[1] == "--probe-rt"))
