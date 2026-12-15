@echo off
rem Builds the LD2402 driver test harness with the ESP32-C6 compiler (RISC-V) and runs the checks.
rem The compiler comes with ESPHome: build the firmware once for the ESP32-C6 and it is in
rem %LOCALAPPDATA%\esphome\Cache\idf\tools\riscv32-esp-elf. Or point RISCV_BIN at its bin folder.
setlocal
cd /d "%~dp0"
if not defined RISCV_BIN (
  for /d %%D in ("%LOCALAPPDATA%\esphome\Cache\idf\tools\riscv32-esp-elf\*") do set "RISCV_BIN=%%D\riscv32-esp-elf\bin"
)
if not exist "%RISCV_BIN%\riscv32-esp-elf-g++.exe" (
  echo RISC-V compiler not found. Build the firmware once with ESPHome, or set RISCV_BIN.
  exit /b 1
)
"%RISCV_BIN%\riscv32-esp-elf-g++.exe" -march=rv32im -mabi=ilp32 -Os -std=gnu++20 -ffreestanding -fno-exceptions -fno-rtti ^
  -fno-threadsafe-statics -mno-relax -nostdlib -nostartfiles -Wall -Wextra ^
  "-Wl,--no-relax,-Ttext=0x10000,-e,h_init" harness.cpp -o harness.elf || exit /b 1
"%RISCV_BIN%\riscv32-esp-elf-objcopy.exe" -O binary harness.elf harness.bin || exit /b 1
"%RISCV_BIN%\riscv32-esp-elf-nm.exe" harness.elf > harness.sym || exit /b 1
where python >nul 2>&1
if errorlevel 1 (py -3 run_tests.py) else (python run_tests.py)
exit /b %errorlevel%
