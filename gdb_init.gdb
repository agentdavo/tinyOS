# SPDX-License-Identifier: MIT OR Apache-2.0
# Used by `make debug`: attach to the QEMU it started, which is paused at reset.
set confirm off
set pagination off
set architecture riscv:rv64
target remote 127.0.0.1:1234
tbreak kernel_main_rv64
echo \nPaused at reset. Type "continue" to run to kernel_main_rv64.\n
echo Harts show up as threads: "info threads", "thread 2".\n
