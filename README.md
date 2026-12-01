# ESP32 IMU BLE Posture Tracker

[![Firmware Architecture](https://img.shields.io/badge/Architecture-PlatformIO%20%2F%20ESP32-blue.svg)](#system-architecture)
[![Python Tests](https://img.shields.io/badge/Python%20Tests-111%20Passed-brightgreen.svg)](#testing-instructions)
[![C++ Protocol](https://img.shields.io/badge/C%2B%2B%20BLE%20Vectors-Verified%20(Host)-success.svg)](#testing-instructions)
[![Phase](https://img.shields.io/badge/Milestone-Day%209%20Portfolio%20Release-success.svg)](#project-milestones)
[![Simulation Status](https://img.shields.io/badge/Telemetry-Simulation%20Verified%20(No%20HW)-orange.svg)](#known-limitations--honest-verification-status)

An end-to-end embedded systems, sensor fusion, wireless BLE telemetry, real-time web/mobile visualization, and low-power analytical profiling platform engineered around the **ESP32** microcontroller and **InvenSense MPU6050 6-DoF IMU**.

This repository completes the **ESP32 Wearable Posture Tracker** track (Days 4–9 of the *21-Day Embedded & IoT Systems Engineering Portfolio Plan*), building on earlier edge IMU machine learning work (Days 1–3).

---

## Table of Contents
1. [Portfolio Summary (For Engineering & Internship Applications)](#portfolio-summary)
2. [Key Features](#key-features)
3. [System Architecture](#system-architecture)
4. [Technology Stack](#technology-stack)
5. [Repository Structure](#repository-structure)
6. [Hardware Wiring & Sensor Configuration](#hardware-wiring--sensor-configuration)
7. [BLE GATT Telemetry Protocol Specification](#ble-gatt-telemetry-protocol-specification)
8. [Setup & Local Startup Instructions](#setup--local-startup-instructions)
9. [Simulation, BLE & Power Profiler Usage](#simulation-ble--power-profiler-usage)
10. [Testing Instructions](#testing-instructions)
11. [Known Limitations & Honest Verification Status](#known-limitations--honest-verification-status)
12. [Documentation Index](#documentation-index)

---

## Portfolio Summary

Designed and implemented a full-stack wearable thoracic posture monitor combining bare-metal-style zero-heap C++ firmware, a deterministic 50 Hz physics simulation backend (FastAPI + WebSockets), a React 19 + TypeScript live monitoring dashboard, a dual-mode native Android Jetpack Compose BLE/WebSocket app, and a 7-state analytical energy/battery profiler. Across **111 automated Python tests** and a **compiled C++17 host protocol verifier**, validated Welford $O(1)$ calibration, complementary pitch/roll sensor fusion, hysteresis + 1500 ms dwell posture classification, step-cadence walking alert suppression, byte-exact 14-byte cross-language BLE packet decoding, and datasheet-grounded battery longevity modeling across five duty-cycled sleep profiles.

---

## Key Features

- **50 Hz IMU Driver & $O(1)$ Stationary Calibration (`firmware/src/imu/`, `calibration/`):** Synchronous 14-byte I2C burst reads, configurable ranges ($\pm 4g$, $\pm 500^\circ/\text{s}$, $44\ \text{Hz}$ DLPF), WHO_AM_I verification, and single-pass Welford variance motion-gating.
- **Complementary Sensor Fusion & Posture State Machine:** Fuses gyroscope rates and gravity vectors ($\alpha = 0.96$) with dynamic acceleration rejection ($0.25g\text{–}2.20g$) and hysteresis + $1500\ \text{ms}$ dwell filtering across `NEUTRAL`, `FORWARD_SLOUCH`, `LEFT_LEAN`, `RIGHT_LEAN`, and `UNKNOWN`.
- **Walking Detection & Motion-Aware Biofeedback Suppression:** Extracts dynamic acceleration peaks ($1.0\text{–}3.0\ \text{Hz}$ step cadence) to suppress slouch alerts while walking, resets dwell timers upon stopping, enforces a $3000\ \text{ms}$ anti-alert cooldown, and escalates sustained stationary slouching ($\ge 5000\ \text{ms}$) to `DUAL` (2700 Hz buzzer + haptic vibration) state machines.
- **Cross-Language Binary BLE Protocol:** Deterministic little-endian 14-byte Telemetry (`19B10001-...`) and 6-byte Device Status (`19B10002-...`) payloads verified with shared test vectors (`tests/fixtures/ble_protocol_vectors.json`) across C++, Python, and Kotlin.
- **FastAPI Backend & React 19 Web Dashboard (`dashboard/`):** Real-time 10 Hz WebSocket streaming, 12 interactive deterministic test scenarios, live pitch/roll/cadence charts, actuator monitors, stale telemetry banners, and JSON/CSV power report exports.
- **Native Android Dual-Mode Client (`mobile/android/`):** Jetpack Compose Material 3 app supporting both **Simulation Mode** (configurable WebSocket host/LAN IP) and **Real BLE Mode** (runtime permissions, BLE scanning, serialized GATT CCCD subscription, duplicate-connection guard, stale warning).
- **Low-Power Analytical Profiler (`simulation/power_profiler.py`, `power_config.json`):** Models 7 power states on a documented `REGULATED_3V3_RAIL` measurement boundary across 5 operating profiles, estimating 4.4 hours (continuous streaming) to 80.5 hours (deep-sleep dominated) on a 350 mAh wearable LiPo cell.

---

## System Architecture

```mermaid
flowchart TB
    subgraph Firmware ["ESP32 Firmware / 50 Hz Physics Core"]
        IMU["MPU6050 6-DoF IMU (400 kHz I2C / 50 Hz)"]
        CAL["Welford Stationary Calibrator"]
        FUS["Complementary Filter (Pitch & Roll)"]
        CLS["Posture Classifier (Hysteresis + 1500ms Dwell)"]
        MOT["Walking Detector (1.0-3.0 Hz Cadence)"]
        ALT["Alert Manager & Actuator Drivers (Buzzer/Haptic)"]
        GATT["BLE GATT Server (14B Telemetry / 6B Status @ 10 Hz)"]
        IMU --> CAL --> FUS --> CLS --> ALT
        CAL --> MOT --> ALT
        CLS --> GATT
        CAL --> GATT
    end

    subgraph Backend ["FastAPI Backend & Analytical Power Engine"]
        SIM["50 Hz Deterministic Simulator (12 Scenarios)"]
        PWR["7-State Low-Power Profiler (3.3V Rail Model)"]
        API["FastAPI REST + WebSocket (/ws/telemetry @ 10 Hz)"]
        SIM --> API
        PWR --> API
    end

    subgraph Clients ["Monitoring Clients"]
        WEB["React 19 + TypeScript Web Dashboard"]
        AND["Android Jetpack Compose Client (Dual Mode)"]
    end

    API <-->|"WebSocket + REST JSON/CSV"| WEB
    API <-->|"WebSocket (10.0.2.2 or LAN IP)"| AND
    GATT -.->|"BLE GATT Notify (Hardware Unverified)"| AND
```

---

## Technology Stack

| Layer | Technologies |
| :--- | :--- |
| **Embedded Firmware** | C++17 / Arduino-ESP32, PlatformIO, Wire (I2C), ESP32 BLE GATT |
| **Simulation & Power Model** | Python 3.14, NumPy, SciPy, JSON configuration, analytical energy modeling |
| **Backend API** | FastAPI, Uvicorn, Pydantic v2, WebSockets |
| **Web Frontend** | React 19, TypeScript, Vite, Tailwind CSS, Recharts, Lucide Icons |
| **Mobile Client** | Kotlin, Jetpack Compose Material 3, Android BluetoothLeScanner/GATT, OkHttp WebSockets |
| **Verification** | Pytest (111 tests), MinGW-w64 GCC 16.1.0 C++17 Host Verifier, JUnit4 (authored), TypeScript `tsc` |

---

## Repository Structure

```text
esp32-imu-ble-posture-tracker/
├── dashboard/
│   ├── backend/
│   │   ├── adapters/ble_adapter.py         # 14B/6B BLE packet adapter
│   │   ├── api/{routes.py, websocket.py}   # REST & 10 Hz WS endpoints
│   │   ├── models/telemetry.py             # Pydantic schemas
│   │   ├── services/{alert_history.py, simulation_service.py, telemetry_service.py}
│   │   └── main.py                         # FastAPI entrypoint
│   └── frontend/
│       ├── src/{App.tsx, types.ts, ...}    # React 19 + TS monitoring UI
│       └── package.json
├── data/sample/                            # 4 deterministic 50 Hz CSV datasets
├── docs/
│   ├── final_project_report.md             # Complete 17-section Day 9 engineering report
│   ├── verification_matrix.md              # Feature-by-feature verification ledger
│   ├── architecture.md, hardware_setup.md
│   └── day4..day8_implementation.md
├── firmware/
│   ├── include/{config.h, types.h}         # Hardware pins, thresholds & packed BLE structs
│   ├── src/{main.cpp, imu/, calibration/, orientation/, posture/, motion/, alert/, actuator/, ble/}
│   ├── test/test_ble_protocol_vectors.cpp  # Host C++17 cross-language protocol verifier
│   └── platformio.ini
├── mobile/android/                         # Native Android Kotlin + Compose BLE/WS client
│   ├── build.gradle.kts, settings.gradle.kts, gradle.properties
│   └── app/src/{main/, test/}
├── simulation/
│   ├── imu_pipeline.py                     # Full 50 Hz Python reference pipeline & BLE codec
│   ├── power_profiler.py                   # 7-state analytical low-power engine
│   ├── power_config.json                   # Documented datasheet current & profile config
│   ├── generate_imu_data.py
│   └── replay_sensor_data.py
└── tests/
    ├── fixtures/ble_protocol_vectors.json  # Shared cross-language BLE binary vectors
    └── test_*.py                           # 111 automated pytest cases
```

---

## Hardware Wiring & Sensor Configuration

- **I2C Bus (400 kHz):** `GPIO 21` (SDA), `GPIO 22` (SCL), `3V3`, `GND`, `AD0 -> GND` (`0x68` primary, `0x69` fallback).
- **Actuators:** `GPIO 25` (2700 Hz piezo buzzer), `GPIO 26` (haptic motor driver).
- **MPU6050 Config:** `PWR_MGMT_1 = 0x01`, `ACCEL_CONFIG = 0x08` ($\pm 4g$), `GYRO_CONFIG = 0x08` ($\pm 500^\circ/\text{s}$), `CONFIG = 0x03` (44 Hz DLPF), `SMPLRT_DIV = 19` ($50\ \text{Hz}$).
- **Posture Thresholds (Prototype Benchmarks):** Forward slouch enter $>15.0^\circ$ / exit $<10.0^\circ$; Lateral lean enter $|\text{roll}| > 12.0^\circ$ / exit $< 8.0^\circ$; Dwell filter $1500\ \text{ms}$; Alert cooldown $3000\ \text{ms}$; Dual escalation $\ge 5000\ \text{ms}$.

---

## BLE GATT Telemetry Protocol Specification

- **Service UUID:** `19B10000-E8F2-537E-4F6C-D104768A1214`
- **Telemetry Char (Notify / Read):** `19B10001-E8F2-537E-4F6C-D104768A1214` (**14 bytes**, little-endian)
  `[0] version (0x01)` | `[1..4] uint32 timestamp_ms` | `[5..6] int16 pitch_centi_deg` | `[7..8] int16 roll_centi_deg` | `[9] uint8 posture_state` | `[10] uint8 sensor_valid` | `[11] uint8 calibration_status` | `[12..13] uint16 sequence_id`
- **Device Status Char (Read / Notify):** `19B10002-E8F2-537E-4F6C-D104768A1214` (**6 bytes**, little-endian)
  `[0] version (0x01)` | `[1] device_ready` | `[2] calibration_status` | `[3] imu_connected` | `[4] current_posture_state` | `[5] ble_client_connected`

---

## Setup & Local Startup Instructions

### 1. Python Environment Setup (Isolated on Drive D)
```powershell
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker'
# Activate existing isolated virtual environment
.\.venv\Scripts\Activate.ps1
# If recreating from scratch:
# python -m venv .venv
# .\.venv\Scripts\pip.exe install -r requirements.txt
```

### 2. Backend Server Startup (FastAPI + 10 Hz WebSocket)
```powershell
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker'
.\.venv\Scripts\python.exe -m uvicorn dashboard.backend.main:app --host 0.0.0.0 --port 8000
```
- API Docs: `http://localhost:8000/docs`
- Health Check: `http://localhost:8000/api/health`
- WebSocket Stream: `ws://localhost:8000/ws/telemetry`

### 3. Frontend Web Dashboard Startup (React 19 + Vite)
```powershell
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker\dashboard\frontend'
npm install
npm run dev       # Development server (http://localhost:5173)
# Or build production static bundle served directly by FastAPI:
npm run build
```

### 4. Android Application Build & LAN Configuration
Open `mobile/android/` in **Android Studio (JDK 17+, Android SDK Platform 34)** or run Gradle where Android tooling is installed:
```bash
cd mobile/android
./gradlew testDebugUnitTest assembleDebug
```
**Connecting to Simulation Backend from Android:**
- **Android Emulator:** Keep default host `10.0.2.2` and port `8000` (maps automatically to host PC `127.0.0.1:8000`).
- **Physical Android Phone (Same Wi-Fi LAN):** Do **not** use `localhost`. Find your PC's local IPv4 address (`ipconfig`, e.g., `192.168.1.42`), enter it in the Android app's **Settings -> Simulation Backend Host** card (`Apply Host`), ensure FastAPI is listening on `0.0.0.0:8000`, and permit TCP port `8000` in Windows Firewall.

---

## Simulation, BLE & Power Profiler Usage

### Deterministic Simulation & Dataset Replay
```powershell
# Generate the 4 deterministic 50 Hz CSV datasets
.\.venv\Scripts\python.exe simulation\generate_imu_data.py

# Replay a session through the Python firmware reference pipeline
.\.venv\Scripts\python.exe simulation\replay_sensor_data.py --file data\sample\simulated_end_to_end_session_50hz.csv
```

### Real BLE Mode (Android Client)
1. Ensure the ESP32 firmware is flashed and advertising `"ESP32-PostureTracker"` (`19B10000-...`). *(Note: physical ESP32 hardware is not yet verified in this release.)*
2. On the Android app, switch **Operating Mode -> Real BLE Device**, tap **BLE Device -> Scan ESP32 BLE**, grant `BLUETOOTH_SCAN`/`BLUETOOTH_CONNECT` (or `ACCESS_FINE_LOCATION` on Android $\le 11$), and connect.

### Low-Power Profiler CLI / API Usage
- Inspect/edit datasheet assumptions in [simulation/power_config.json](simulation/power_config.json).
- Query REST API while backend runs:
  - `GET /api/power/comparison?duration_hours=24`
  - `GET /api/power/report?profile_id=deep_sleep_dominated`
  - `GET /api/power/report/csv?profile_id=deep_sleep_dominated`
- Or click **Export JSON** / **Export CSV** in the web dashboard's **Low-Power Profiling & Battery Life Analysis** section.

---

## Testing Instructions

### 1. Python Automated Test Suite (111 Tests)
```powershell
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker'
.\.venv\Scripts\python.exe -m pytest -v
```

### 2. C++17 Host BLE Protocol Verifier (GCC / MinGW-w64)
```powershell
$env:PATH = "D:\mingw64\bin;$env:PATH"
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker'
c++.exe -std=c++17 -static -Wall -Wextra -Werror firmware/test/test_ble_protocol_vectors.cpp -o .pio/test_ble_protocol_vectors.exe
.\.pio\test_ble_protocol_vectors.exe tests/fixtures/ble_protocol_vectors.json
```

### 3. Frontend Type Check & Production Build
```powershell
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker\dashboard\frontend'
npm run build
```

### 4. Android Unit Tests (Requires JDK 17+ & Android SDK)
```bash
cd mobile/android
./gradlew testDebugUnitTest
```

---

## Known Limitations & Honest Verification Status

This repository strictly separates **software/simulation verification** from **unperformed physical hardware validation**:

1. **No Physical Hardware Tested:** No ESP32 DevKit, MPU6050 IMU, piezo buzzer, haptic motor, or physical Android-to-ESP32 BLE connection has been connected or measured.
2. **Windows PlatformIO Cross-Compile Blocker:** Running `xtensa-esp-elf-g++.exe` inside the Windows execution environment fails with `OSError [WinError 623] {Illegal System DLL Relocation}`. ESP32 target `.elf`/`.bin` compilation must be performed on Linux or native non-sandboxed Windows. (C++ BLE protocol struct layout & encoding were compiled and verified on host GCC 16.1.0 MinGW-w64.)
3. **Android Build & JUnit Tests Not Executed Locally:** The local Windows environment lacks JDK 17+, Gradle, Android SDK, and an Android emulator; therefore APK compilation and `BleProtocolCodecTest.kt` / `BleLifecycleAndSimulationTest.kt` have been authored and audited statically, but **not executed**.
4. **Analytical Power Estimates Only:** Battery life (e.g., 4.4 h continuous vs. 80.5 h deep sleep) is derived analytically on a `REGULATED_3V3_RAIL` boundary from component datasheets (`simulation/power_config.json`), not measured with a Nordic PPK2 or multimeter. Standard USB DevKits add ~10–15 mA regulator/bridge idle draw unless bypassed on a custom PCB.
5. **Simulated Sensor Acquisition:** The 50 Hz live backend telemetry stream (`SIMULATION MODE`) runs synthetic waveforms, not physical MEMS data.

---

## Documentation Index

- **[Final Engineering Project Report](docs/final_project_report.md)** — Full 17-section architectural & technical report.
- **[Verification Matrix](docs/verification_matrix.md)** — Subsystem-by-subsystem test, build, and hardware verification ledger.
- **[Hardware Setup & Pinout](docs/hardware_setup.md)** — ESP32-to-MPU6050 wiring and I2C hardware guide.
- **Milestone Logs:** [Day 4](docs/day4_implementation.md) | [Day 5](docs/day5_implementation.md) | [Day 6](docs/day6_implementation.md) | [Day 7](docs/day7_implementation.md) | [Day 8](docs/day8_implementation.md)
