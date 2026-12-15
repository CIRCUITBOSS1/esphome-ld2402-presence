#!/usr/bin/env sh
# Builds the LD2402 driver test harness with the ESP32-C6 compiler (RISC-V) and runs the checks.
# The compiler comes with ESPHome: build the firmware once for the ESP32-C6, or point RISCV_BIN
# at the folder that holds riscv32-esp-elf-g++.
set -e
cd "$(dirname "$0")"
if [ -z "$RISCV_BIN" ]; then
  compiler=$(find "$HOME/.cache/esphome" "$HOME/.platformio" "$HOME/.espressif" -name riscv32-esp-elf-g++ -type f 2>/dev/null | head -n 1)
  if [ -z "$compiler" ]; then
    echo "RISC-V compiler not found. Build the firmware once with ESPHome, or set RISCV_BIN."
    exit 1
  fi
  RISCV_BIN=$(dirname "$compiler")
fi
"$RISCV_BIN/riscv32-esp-elf-g++" -march=rv32im -mabi=ilp32 -Os -std=gnu++20 -ffreestanding -fno-exceptions -fno-rtti \
  -fno-threadsafe-statics -mno-relax -nostdlib -nostartfiles -Wall -Wextra \
  -Wl,--no-relax,-Ttext=0x10000,-e,h_init harness.cpp -o harness.elf
"$RISCV_BIN/riscv32-esp-elf-objcopy" -O binary harness.elf harness.bin
"$RISCV_BIN/riscv32-esp-elf-nm" harness.elf > harness.sym
python3 run_tests.py
