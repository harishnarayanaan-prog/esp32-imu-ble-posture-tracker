# Firmware Testing (PlatformIO / Embedded)

This directory contains test suites for firmware-level execution.

## Host & Native Testing Notes
- In a CI/CD environment with `platformio` installed and a native GCC/Clang compiler available, PlatformIO native tests (`pio test -e native`) can be executed on host machines.
- When an ESP32 board is connected via USB-UART bridge, embedded Unity test suites (`pio test -e esp32dev`) can execute directly on hardware to test actual I2C register interactions.
- Because physical hardware is not attached in this environment (and PlatformIO is not globally installed in PATH), Day 4 verification is performed via the Python simulation and verification harness in `tests/` and `simulation/`.
