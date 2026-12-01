# ESP32 IMU BLE Posture Tracker — Final Engineering Project Report

- **Project Name:** `esp32-imu-ble-posture-tracker`
- **Repository:** `https://github.com/harishnarayanaan-prog/esp32-imu-ble-posture-tracker`
- **Branch:** `main`
- **Workspace:** `D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker`
- **Completion Milestone:** Day 9 (Final Integration, Validation & Portfolio Release)

---

## 1. Project Overview

The **ESP32 IMU BLE Posture Tracker** is a modular embedded systems, sensor fusion, wireless telemetry, full-stack visualization, and wearable power-modeling platform designed around an **ESP32 microcontroller** and an **InvenSense MPU6050 6-DoF IMU**. Over a structured multi-phase engineering progression (Days 1–9), the platform evolved from machine-learning IMU foundations (UCI HAR signal processing and quantized ONNX edge models in the companion research track) into a full wearable monitoring ecosystem spanning:
- Zero-heap C++ ESP32 firmware architecture with 50 Hz IMU acquisition and 10 Hz non-blocking BLE GATT telemetry.
- Deterministic 50 Hz Python physics reference simulation engine (`simulation/imu_pipeline.py`) with 12 interactive scenarios.
- Cross-language binary BLE telemetry protocol (14-byte telemetry, 6-byte device status) verified via shared test vectors across C++, Python, and Kotlin.
- FastAPI telemetry backend with REST endpoints and 10 Hz WebSocket streaming.
- React 19 + TypeScript real-time web dashboard with spinal inclination visualization, biofeedback actuator state displays, and energy breakdown tables.
- Native Android Jetpack Compose Material 3 client with Dual Modes (`SIMULATION` via WebSocket and `REAL BLE` via Android BluetoothLeScanner/GATT).
- Datasheet-grounded 7-state analytical low-power profiling framework (`simulation/power_profiler.py`) and documented JSON configuration (`simulation/power_config.json`).

---

## 2. Problem Statement

Prolonged forward kyphotic slouching and sustained asymmetrical lateral leaning contribute to chronic musculoskeletal strain. Existing mechanical posture braces restrict muscle activation, while simplistic accelerometer-only alert wearables fail due to:
1. **Gyroscope drift and uncalibrated biases** causing steady-state angle error.
2. **False alarms during walking and transient motions** (reaching, coughing, standing up) when orientation thresholds alone trigger buzzers immediately.
3. **Opaque telemetry and unquantified battery longevity** when operating continuously with an active wireless radio vs. duty-cycled sleep states.

This project engineers an end-to-end deterministic solution addressing sensor bias, walking artifact suppression, hysteresis + dwell-time filtering, multi-client BLE/WebSocket telemetry, and analytical power profiling.

---

## 3. System Architecture

```mermaid
flowchart TB
    subgraph Device_Firmware ["Embedded / Simulated Wearable Layer (50 Hz)"]
        IMU["MPU6050 6-DoF IMU (I2C 400 kHz / 50 Hz)"]
        CAL["Welford Stationary Calibrator (O(1) Space)"]
        ORI["Complementary Filter (alpha = 0.96, Pitch & Roll)"]
        POS["Hysteresis & 1500ms Dwell Posture Classifier"]
        MOT["Thoracic Walking & Cadence Detector (1.0-3.0 Hz)"]
        ALR["Motion-Aware Alert Manager (3000ms Cooldown)"]
        ACT["Buzzer (2700 Hz) & Haptic State Machines"]
        BLE["BLE GATT Server (14B Telemetry / 6B Status @ 10 Hz)"]
        IMU --> CAL --> ORI --> POS --> ALR --> ACT
        CAL --> MOT --> ALR
        POS --> BLE
        CAL --> BLE
    end

    subgraph Cross_Protocol ["Shared Binary BLE Protocol (tests/fixtures/ble_protocol_vectors.json)"]
        VEC["14-Byte Telemetry + 6-Byte Status (Little-Endian, Ver 0x01)"]
    end

    subgraph Backend_Web ["Host Telemetry Backend & Web Dashboard"]
        SIM["50 Hz Deterministic Physics Simulator (12 Scenarios)"]
        PWR["7-State Low-Power Analytical Profiler (power_config.json)"]
        API["FastAPI Backend (REST + /ws/telemetry @ 10 Hz)"]
        WEB["React 19 + TypeScript + Recharts Web Dashboard"]
        SIM --> API
        PWR --> API
        API <-->|JSON / WebSocket| WEB
    end

    subgraph Mobile_Android ["Android Jetpack Compose Client (mobile/android/)"]
        KOT["BleProtocolCodec.kt + BleManager.kt"]
        SIMC["SimulationClient.kt (Configurable Host/LAN IP)"]
        UI["Jetpack Compose Material 3 Dual-Mode UI"]
        KOT --> UI
        SIMC --> UI
    end

    BLE -.->|"Real BLE GATT (Unverified on HW)"| KOT
    BLE --- VEC
    API <-->|"WebSocket (Emulator 10.0.2.2 / LAN IP)"| SIMC
```

---

## 4. Hardware-Oriented Architecture

Target embedded bill of materials documented in `docs/hardware_setup.md` and `firmware/include/config.h`:
- **MCU:** ESP32 DevKit (`ESP32-WROOM-32`, 160/240 MHz Xtensa dual-core, 520 KB SRAM, integrated BLE 4.2/5.0).
- **Sensor:** InvenSense MPU6050 6-axis IMU (`GPIO 21` SDA, `GPIO 22` SCL, 400 kHz Fast-Mode I2C, primary address `0x68` with fallback `0x69`).
- **Actuators:** 2700 Hz piezo buzzer (`GPIO 25`) and haptic coin vibration motor driver (`GPIO 26`), backed by deterministic `SimulatedActuatorHardware` when running without physical pins.
- **Memory Discipline:** Critical 50 Hz loop avoids dynamic heap allocation (`malloc`/`std::vector`/`std::string`), using static state structs and fixed C++ classes.

---

## 5. Machine Learning Pipeline (Days 1–3 Foundation)

Before building the ESP32 embedded pipeline, Days 1–3 of the 21-day portfolio progression developed IMU machine learning capabilities in a separate sibling project (`imu-human-activity-recognition-ml`, untouched during Day 4–9):
- **Dataset & Preprocessing:** UCI Human Activity Recognition dataset segmented into sliding time windows at 50 Hz.
- **Model Benchmarking:** Random Forest, SVM, and 1D CNN evaluated using strict subject-wise cross-validation to prevent data leakage.
- **Edge Deployment Prep:** ONNX export with FP16 and INT8 quantization validated alongside a 50 Hz streaming emulator.

On Days 4–9, those timing assumptions (50 Hz sampling rate, thoracic dynamic acceleration features, step cadence envelopes) directly informed the deterministic firmware pipeline in `esp32-imu-ble-posture-tracker`.

---

## 6. IMU Processing & Calibration

- **Burst Acquisition:** Continuous 14-byte I2C register burst (`0x3B..0x48`: accel XYZ, temperature, gyro XYZ) prevents inter-axis phase skew (`MPU6050_BURST_READ_LEN = 14`).
- **Configured Scales:** Accelerometer $\pm 4g$ ($8192\ \text{LSB}/g$), gyroscope $\pm 500^\circ/\text{s}$ ($65.5\ \text{LSB}/(^\circ/\text{s})$), DLPF $44\ \text{Hz}$ (`SMPLRT_DIV = 19` yielding $1000 / 20 = 50\ \text{Hz}$).
- **Welford Single-Pass Calibration (`calibration.cpp`):** Computes per-axis mean and sample variance across 200 samples (2.0s) in $O(1)$ space. Rejects calibration with `ERR_MOTION_DETECTED` if acceleration variance exceeds $0.35\ (\text{m/s}^2)^2$ or gyroscope variance exceeds $4.0\ (^\circ/\text{s})^2$.
- **Complementary Filter (`orientation_estimator.cpp`):**
  $$\theta_t = 0.96 \times (\theta_{t-1} + \omega_{\text{pitch}} \Delta t) + 0.04 \times \theta_{\text{acc}}$$
  Includes dynamic acceleration rejection ($\|\mathbf{a}\| < 0.25g$ or $\|\mathbf{a}\| > 2.20g$) and timestamp gap guard ($\Delta t > 0.50\ \text{s}$ re-seeds from accelerometer).

---

## 7. Posture Classification

Implemented in `posture_classifier.cpp` and `simulation/imu_pipeline.py`:
- **States:** `NEUTRAL (0)`, `FORWARD_SLOUCH (1)`, `LEFT_LEAN (2)`, `RIGHT_LEAN (3)`, `UNKNOWN (4)`.
- **Hysteresis Windows:**
  - Forward Slouch: Enter $\text{pitch} > 15.0^\circ$, Exit $\text{pitch} < 10.0^\circ$ ($5^\circ$ hysteresis).
  - Lateral Lean: Enter $|\text{roll}| > 12.0^\circ$, Exit $|\text{roll}| < 8.0^\circ$ ($4^\circ$ hysteresis).
- **Dwell Filtering:** Candidate transitions must persist uninterrupted for $\ge 1500\ \text{ms}$ (75 samples @ 50 Hz) to filter out brief nods, coughs, or reaching motions.

---

## 8. Motion Detection & Alert Suppression

Implemented in `motion_detector.cpp`, `alert_manager.cpp`, and `actuator_controller.cpp`:
- **Walking Detection:** Monitors dynamic acceleration norm $(\|\mathbf{a}\| - g)$ against step peak threshold $1.80\ \text{m/s}^2$ within step intervals $330\text{–}1200\ \text{ms}$ ($0.83\text{–}3.03\ \text{Hz}$). Two consecutive rhythmic steps confirm `WALKING`; $1800\ \text{ms}$ inactivity returns to `STATIONARY`; high rolling variance ($> 18.0$) enters `MOTION_UNCERTAIN`.
- **Walking Suppression & Dwell Reset:** Alerts are strictly suppressed while `WALKING` or `MOTION_UNCERTAIN`. Returning to `STATIONARY` resets the slouch dwell timer so residual posture angles from gait do not fire premature alerts.
- **Biofeedback Actuators:** Triggers buzzer (2700 Hz, 200 ms) or haptic (300 ms) feedback with a `3000 ms` anti-alert storm cooldown and escalation to `DUAL` after `5000 ms` sustained stationary slouching.

---

## 9. Cross-Language BLE Protocol

- **Service UUID:** `19B10000-E8F2-537E-4F6C-D104768A1214`
- **Telemetry Char (Notify, Read):** `19B10001-E8F2-537E-4F6C-D104768A1214` — **14 bytes**, little-endian:
  - `[0]` `uint8` `version` (`0x01`)
  - `[1..4]` `uint32` `timestamp_ms`
  - `[5..6]` `int16` `pitch_centi_deg` ($\text{deg} \times 100$)
  - `[7..8]` `int16` `roll_centi_deg` ($\text{deg} \times 100$)
  - `[9]` `uint8` `posture_state`
  - `[10]` `uint8` `sensor_valid`
  - `[11]` `uint8` `calibration_status`
  - `[12..13]` `uint16` `sequence_id`
- **Device Status Char (Read, Notify):** `19B10002-E8F2-537E-4F6C-D104768A1214` — **6 bytes**, little-endian:
  - `[0]` `version`, `[1]` `device_ready`, `[2]` `calibration_status`, `[3]` `imu_connected`, `[4]` `current_posture_state`, `[5]` `ble_client_connected`.
- **Cross-Language Vectors:** Stored in `tests/fixtures/ble_protocol_vectors.json` covering 8 valid telemetry packets, 2 valid status packets, 5 invalid telemetry packets, and 3 invalid status packets.

---

## 10. FastAPI Backend (`dashboard/backend/`)

- **Engine:** Advances the 50 Hz physics simulator 5 ticks per 100 ms cycle and broadcasts downsampled 10 Hz frames over `/ws/telemetry`.
- **REST Endpoints:**
  - `GET /api/health`, `GET /api/device`, `GET /api/telemetry/latest`, `GET /api/telemetry/history`, `GET /api/alerts`, `GET /api/config`
  - `GET /api/simulation/scenarios`, `POST /api/simulation/scenario`, `POST /api/simulation/start`, `POST /api/simulation/stop`
  - `GET /api/power/status`, `GET /api/power/profiles`, `GET /api/power/report`, `GET /api/power/report/csv`, `GET /api/power/comparison`, `POST /api/power/profile`
- **Memory Safety:** Bounded deques (`maxlen=500` telemetry history, `maxlen=200` alerts).

---

## 11. Web Dashboard (`dashboard/frontend/`)

Built with React 19, TypeScript, Tailwind CSS, Recharts, and Lucide Icons:
- Explicit top-level mode badges (`SIMULATION MODE (NOT PHYSICAL HARDWARE)` vs `REAL BLE MODE`).
- Stale telemetry & WebSocket disconnect warning banner (>3s timeout or closed socket).
- Real-time spinal inclination chart (Pitch/Roll), Dynamic Acceleration & Cadence chart (bounded to 40 points), Simulated Biofeedback Actuator status, 12-Scenario selector, deduplicated bounded Event Log, and Low-Power Analysis panel with JSON & CSV export.

---

## 12. Android Application (`mobile/android/`)

Native Kotlin + Jetpack Compose Material 3 mobile client featuring:
- **Dual Operating Modes:** `SimulationClient.kt` (OkHttp WebSocket with configurable host/LAN IP and port, emulator default `10.0.2.2:8000`) and `BleManager.kt` (Android `BluetoothLeScanner` + serialized GATT discovery/CCCD subscription/status read).
- **BleProtocolCodec.kt:** Strict 14-byte telemetry and 6-byte status decoder matching `BleProtocolCodec` test vectors (including protocol version validation and unsigned `uint16` / `uint32` masking).
- **Safety & UX:** Android 12+ runtime permission checks (`BLUETOOTH_SCAN`, `BLUETOOTH_CONNECT`), duplicate connection prevention, 3-second stale telemetry detection banner, bounded 50-entry alert list, and explicit `SIMULATION MODE` vs `REAL BLE MODE` labels.

---

## 13. Power Profiling Model (`simulation/power_profiler.py`, `simulation/power_config.json`)

- **Measurement Boundary:** **Regulated 3.3 V System Rail (`REGULATED_3V3_RAIL`)** supplying ESP32-WROOM-32 + MPU6050 on a custom low-power wearable PCB (excluding USB-UART bridge and AMS1117 losses common on USB DevKits).
- **Equations:**
  $$I_{\text{avg}} = \sum_{i} (D_i \times I_i), \quad E_{\text{mAh}} = I_{\text{avg}} \times T_{\text{hours}}, \quad E_{\text{mWh}} = E_{\text{mAh}} \times 3.3\text{ V}, \quad T_{\text{hours}} = \frac{350\text{ mAh} \times 0.85}{I_{\text{avg}}}$$
- **Comparative 24h Results (Analytical Estimates, 350 mAh LiPo, 297.5 mAh Usable):**

| Operating Profile | Average Current ($I_{\text{avg}}$) | 24h Charge ($E_{\text{mAh}}$) | 24h Energy (@ 3.3V) | Est. Battery Life |
|:---|:---:|:---:|:---:|:---:|
| `continuous_streaming` | 67.35 mA | 1,616.40 mAh | 5,334.12 mWh | 4.4 hrs (0.18 days) |
| `ble_connected_reduced` | 24.48 mA | 587.40 mAh | 1,938.42 mWh | 12.2 hrs (0.51 days) |
| `intermittent_sensor_sampling` | 13.96 mA | 335.10 mAh | 1,105.83 mWh | 21.3 hrs (0.89 days) |
| `advertising_periodic_wakeup` | 9.01 mA | 216.24 mAh | 713.59 mWh | 33.0 hrs (1.38 days) |
| `deep_sleep_dominated` | 3.70 mA | 88.72 mAh | 292.76 mWh | 80.5 hrs (3.35 days) |

> **Mandatory Disclaimer:** All current, energy, and battery-life numbers are analytical datasheet-based estimates (`is_simulated = True`), not physical bench or PPK2 measurements.

---

## 14. Testing Strategy

1. **Python Unit & Integration Tests (`pytest`):** Sensor scaling, Welford calibration, complementary fusion, hysteresis posture classification, step cadence detection, alert suppression/escalation, BLE binary codec + adapter, backend API/power reports/JSON/CSV, and deterministic 13-scenario end-to-end validation.
2. **C++ Protocol Layout & Vector Test (`firmware/test/test_ble_protocol_vectors.cpp`):** Compiled natively with GCC 16.1.0 against `firmware/include/types.h` and `config.h`, verifying `sizeof`, `offsetof`, UUIDs, and all shared JSON binary vectors.
3. **Kotlin Unit Tests (`mobile/android/app/src/test/...`):** Cross-language vector tests (`BleProtocolCodecTest.kt`) and mocked GATT / SimulationClient lifecycle tests (`BleLifecycleAndSimulationTest.kt`).
4. **Build & Runtime Smoke Checks:** TypeScript type check (`tsc -b`), Vite production bundle (`npm run build`), and live Uvicorn FastAPI + WebSocket startup check.

---

## 15. Actual Verification Results

- **Python Test Suite (`.\.venv\Scripts\python.exe -m pytest -v`):** **111 passed, 0 failed, 0 skipped** (in 3.77s).
- **C++ BLE Protocol Verifier (MinGW-w64 `c++.exe` 16.1.0):** Compiled cleanly with `-Wall -Wextra -Werror` and **PASSED** (8 telemetry vectors, 2 device status vectors, exact struct sizes and field offsets verified).
- **Frontend Production Build (`tsc -b` + `vite build`):** **PASSED** (`dist/index.html`, CSS, JS generated cleanly with zero TypeScript errors).
- **Backend Live Startup & WebSocket Probe (`uvicorn`):** **PASSED** (`/api/health`, `/api/power/status`, `/api/power/report/csv`, and `/ws/telemetry` initial frame verified).
- **Kotlin Android Build & Unit Tests:** Source tests implemented (`BleProtocolCodecTest.kt`, `BleLifecycleAndSimulationTest.kt`), **NOT EXECUTED** due to absence of JDK 17+, Android SDK, and Gradle on the Windows workstation.
- **PlatformIO ESP32 Firmware Compile:** **BLOCKED** on Windows sandbox due to Xtensa GCC `WinError 623` (Illegal System DLL Relocation).

---

## 16. Known Limitations

1. **No Physical Hardware Validation:** No physical ESP32, MPU6050, buzzer, haptic motor, or Android BLE peripheral connection has been tested on real hardware.
2. **Analytical Power Model Only:** No physical DC current profiler (PPK2 / oscilloscope shunt / multimeter) measured real device sleep or active TX transients.
3. **Windows ESP32 Toolchain Blocker:** Xtensa GCC cross-compiler failed under Windows environment ASLR (`WinError 623`), leaving `.cpp` firmware compilation for `esp32dev` unverified on hardware.
4. **Android SDK/JDK Absence:** Local Windows host lacked JDK 17+, Gradle, and Android SDK; APK assembly and Android JUnit execution were not run locally.
5. **Simulated IMU Data:** The 50 Hz backend physics engine generates deterministic synthetic waveforms, not live physical MEMS measurements.

---

## 17. Future Improvements

1. Compile and flash ESP32 firmware on Linux CI / native non-sandboxed Windows host and run physical hardware bench tests (`WHO_AM_I`, I2C oscilloscope capture, vibration/buzzer response).
2. Execute Android Gradle build and unit/instrumentation tests (`./gradlew testDebugUnitTest assembleDebug`) in CI or Android Studio, and verify real GATT notifications from an ESP32 DevKit.
3. Measure actual rail & battery currents across all 7 power states using a Nordic PPK2 or precision current-sense amplifier and calibrate `simulation/power_config.json`.
4. Add Bluetooth Low Energy adaptive connection interval negotiation and MPU6050 hardware Wake-on-Motion (`INT` GPIO) deep-sleep wake firmware support.
5. Integrate quantized Day 1–3 HAR activity classification alongside heuristic cadence detection for richer posture/activity context.
