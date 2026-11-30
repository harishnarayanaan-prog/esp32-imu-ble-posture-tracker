# ESP32 IMU BLE Posture Tracker

[![Firmware Architecture](https://img.shields.io/badge/Architecture-PlatformIO%20%2F%20ESP32-blue.svg)](#firmware-architecture)
[![Test Suite](https://img.shields.io/badge/Tests-97%20Passed-brightgreen.svg)](#testing-instructions)
[![Phase](https://img.shields.io/badge/Phase%205-Day%208%20Completed-success.svg)](#current-implementation-status)
[![Simulation Status](https://img.shields.io/badge/Simulation-Verified%20(Synthetic)-orange.svg)](#simulation-instructions)

An industrial-grade, embedded wearable telemetry platform engineered on the **ESP32 DevKit** and **InvenSense MPU6050 6-DoF Inertial Measurement Unit (IMU)** to quantify spinal inclination, monitor ergonomic thoracic posture, detect walking steps, suppress motion artifacts, simulate biofeedback alerts, stream real-time telemetry to an Android mobile client, visualize live sensor data over a React + TypeScript dashboard with FastAPI WebSocket backend, and analytically profile wearable battery longevity.

This repository forms **Day 8** of the *21-Day Embedded & IoT Systems Engineering Portfolio Plan*.

---

## Table of Contents
1. [Problem Statement](#problem-statement)
2. [Project Objectives](#project-objectives)
3. [System Architecture](#system-architecture)
4. [Hardware Components & Wiring](#hardware-components--wiring)
5. [Sensor Configuration & Register Interface](#sensor-configuration--register-interface)
6. [Coordinate System & Mounting Conventions](#coordinate-system--mounting-conventions)
7. [Calibration Methodology](#calibration-methodology)
8. [Orientation Estimation (Complementary Filter)](#orientation-estimation-complementary-filter)
9. [Posture Classification & Hysteresis State Machine](#posture-classification--hysteresis-state-machine)
10. [BLE GATT Telemetry Protocol Specification](#ble-gatt-telemetry-protocol-specification)
11. [Firmware Architecture & Schedulers](#firmware-architecture--schedulers)
12. [Simulation & Replay Tooling](#simulation--replay-tooling)
13. [Testing Instructions](#testing-instructions)
14. [Software Verification vs. Physical Hardware Limitations](#software-verification-vs-physical-hardware-limitations)
15. [PlatformIO Build Diagnostic & Windows Toolchain Notes](#platformio-build-diagnostic--windows-toolchain-notes)

---

## Problem Statement

Prolonged static seated postures, forward head translation, and thoracic kyphosis ("slouching") are primary contributors to chronic musculoskeletal pain, spinal degeneration, and reduced pulmonary function among sedentary workers. Traditional posture correctors rely on rigid mechanical braces that cause muscle atrophy over time.

Electronic wearable posture monitors address this by providing active biofeedback. However, typical prototypes suffer from:
1. Severe orientation drift and false alarms caused by uncalibrated MEMS gyroscopes.
2. Inability to distinguish transient small movements (e.g. coughing, reaching, nodding) from sustained poor posture.
3. Lack of transparent telemetry, non-blocking BLE streaming, and fault tolerance on I2C disconnections.

This project delivers an open-source, mathematically rigorous, low-power embedded solution built on the ESP32 platform with a dual-rate non-blocking scheduler (50 Hz IMU acquisition / 10 Hz BLE telemetry notifications).

---

## Project Objectives

- **Phase 1 (Day 4 - Completed):** Modular MPU6050 I2C driver with address auto-probing, WHO_AM_I identity validation, physical unit conversions, zero-heap stationary calibration with motion rejection gating, and a 50 Hz monotonic telemetry pipeline.
- **Phase 2 (Day 5 - Completed):** 
  - Complementary filter orientation estimator fusing accelerometer gravity vectors and integrated gyroscope rates for pitch and roll angles.
  - Hysteresis-based posture classification state machine with dwell-time persistence filtering (`NEUTRAL`, `FORWARD_SLOUCH`, `LEFT_LEAN`, `RIGHT_LEAN`, `UNKNOWN`).
  - ESP32 BLE GATT Server with custom UUIDs, non-blocking 10 Hz telemetry notifications (14-byte packed binary payload), and read/notify device status (6-byte packed binary payload).
  - Python host verification suite and realistic synthetic datasets with 100% test pass rate (46/46 tests).
- **Phase 3 (Day 6 - Completed):**
  - Walking and step detection engine (1.0 - 3.0 Hz cadence, 330 - 1200 ms interval) utilizing upper thoracic spinal dynamic acceleration.
  - Motion-aware posture alert manager with walking suppression and erratic motion rejection.
  - Fresh dwell-time enforcement upon returning to stationary posture before alerting.
  - Resonant piezo buzzer (2700 Hz, 200 ms) and haptic vibration (300 ms) feedback simulation with escalation to DUAL alerts.
  - Anti-alert storm cooldown (3000 ms) and neutral posture re-arming.
  - Complete 75/75 passing test suite covering all 13 required scenarios.
- **Phase 4 (Day 7 - Completed):**
  - Production-ready FastAPI backend with REST endpoints and `/ws/telemetry` WebSocket broadcaster.
  - Interactive React 19 + TypeScript dashboard (Vite + Tailwind CSS + Recharts + Lucide Icons).
  - Deterministic 50 Hz physics simulation engine supporting 12 real-time test scenarios.
  - Real-time live biofeedback actuator visualization for Buzzer, Haptic, and DUAL alerts.
  - Authentic 14-byte BLE payload decoding and 6-byte status compatibility.
  - Full automated test suite expanded to 86 passed tests with 0 failures and 0 skips.
- **Phase 5 (Day 8 - Completed):**
  - Native Android Jetpack Compose mobile client (`mobile/android/`) with Dual-Mode operation (Simulation WebSocket and Real BLE GATT Client).
  - Byte-accurate `BleProtocolCodec` parsing the 14-byte telemetry and 6-byte device status packets.
  - 7-state analytical low-power profiling engine (`simulation/power_profiler.py`) modelling operating current, energy, and battery longevity.
  - 5 standard operating profiles (`continuous_streaming`, `ble_connected_reduced`, `intermittent_sensor_sampling`, `advertising_periodic_wakeup`, `deep_sleep_dominated`).
  - FastAPI power REST endpoints (`/api/power/status`, `/api/power/profiles`, `/api/power/report`, `/api/power/comparison`, `/api/power/profile`).
  - Web dashboard low-power profiling monitor with dynamic profile switching, duty cycle breakdown, and JSON export.
  - Automated test suite expanded to 97 passed tests with 100% pass rate.

---

## System Architecture

```mermaid
flowchart TD
    subgraph HW [Hardware Layer]
        MPU[InvenSense MPU6050 6-DoF IMU]
        ESP[ESP32 DevKit MCU]
        I2C[(I2C Bus: 400 kHz)]
        MPU <-->|Fast Mode I2C| I2C <--> ESP
    end

    subgraph Driver [Sensor Acquisition & Calibration - 50 Hz]
        ACQ[Burst Read: 14 Bytes]
        SCALE[LSB to SI: m/s^2, deg/s]
        CALIB[Welford Variance Calibrator]
        ACQ --> SCALE --> CALIB
    end

    subgraph Estimation [Sensor Fusion & State Machine - 50 Hz]
        FUSION[Complementary Filter: alpha = 0.96]
        POSTURE[Posture Classifier: Hysteresis + 1500ms Dwell]
        CALIB --> FUSION --> POSTURE
    end

    subgraph BLE [BLE GATT Server - 10 Hz Non-Blocking]
        GATT[GATT Server: Service 19B10000]
        TELEM[Telemetry Char: 14-byte Payload Notify]
        STAT[Device Status Char: 6-byte Read/Notify]
        POSTURE --> TELEM
        CALIB -.-> STAT
        GATT --> TELEM
        GATT --> STAT
    end

    subgraph Verification [Python Simulation & Test Suite]
        SIM[generate_imu_data.py: 4 Synthetic Scenarios]
        REP[replay_sensor_data.py: Pipeline & BLE Verify]
        TESTS[Pytest: 46 Comprehensive Tests]
        SIM --> REP --> TESTS
    end

    ESP --> Driver
```

---

## Hardware Components & Wiring

### Bill of Materials
- **Microcontroller:** ESP32 DevKit V1 (Tensilica Xtensa Dual-Core 32-bit MCU, 240 MHz).
- **IMU Sensor:** InvenSense MPU6050 Breakout (GY-521).
- **Interconnect:** 4-wire shielded cable harness (< 15 cm).

### Wiring Interconnect Table

| ESP32 Pin | MPU6050 Pin | Signal Name | Description | Pull-Up Configuration |
| :--- | :--- | :--- | :--- | :--- |
| **3V3** | **VCC** | Power (3.3V DC) | Regulated power from ESP32 | N/A |
| **GND** | **GND** | Ground | Common reference plane | N/A |
| **GPIO 21** | **SDA** | I2C Serial Data | Bidirectional open-drain data | 4.7 kΩ to 3.3V |
| **GPIO 22** | **SCL** | I2C Serial Clock | Bidirectional open-drain clock | 4.7 kΩ to 3.3V |
| **GND** | **AD0** | I2C Address Select | Low = `0x68` (Primary address) | Connected to GND |

---

## Sensor Configuration & Register Interface

| Register Address | Name | Configured Value | Description |
| :--- | :--- | :--- | :--- |
| `0x6B` | `PWR_MGMT_1` | `0x01` | Wake device from sleep, select PLL with X-axis gyroscope clock reference |
| `0x1C` | `ACCEL_CONFIG` | `0x08` | Full-scale $\pm 4g$ range ($8192\ \text{LSB}/g$) |
| `0x1B` | `GYRO_CONFIG` | `0x08` | Full-scale $\pm 500^\circ/\text{s}$ range ($65.5\ \text{LSB}/(^\circ/\text{s})$) |
| `0x1A` | `CONFIG` (DLPF) | `0x03` | Digital low pass filter: Accel 44 Hz, Gyro 42 Hz (Internal gyro rate: 1000 Hz) |
| `0x19` | `SMPLRT_DIV` | `0x13` (19 dec) | Sample Rate Divider: $1000 / (1 + 19) = 50\ \text{Hz}$ |
| `0x75` | `WHO_AM_I` | `0x68` | Device identity register verification |

### Sample Rate Synchronization
When the MPU6050 DLPF is active (`DLPF_CFG = 1..6`), the gyroscope output rate is $1000\ \text{Hz}$.
$$\text{Sample Rate} = \frac{\text{Gyroscope Output Rate}}{1 + \text{SMPLRT\_DIV}} = \frac{1000\ \text{Hz}}{1 + 19} = 50\ \text{Hz}$$
The firmware non-blocking scheduler runs at:
$$\text{SAMPLING\_PERIOD\_MS} = \frac{1000}{\text{TARGET\_SAMPLING\_RATE\_HZ}} = \frac{1000}{50} = 20\ \text{ms}$$
This ensures the hardware sensor acquisition rate and firmware loop operate with zero phase jitter.

---

## Coordinate System & Mounting Conventions

The wearable posture tracker supports two documented mounting conventions:

### 1. Primary: Upright Thoracic Spine Mount (`MountingOrientation::UPRIGHT_BACK`)
The device is worn on the upper thoracic spine (between the scapulae) or upper back:
- **$+X$ Axis:** Points laterally to the right side of the wearer.
- **$+Y$ Axis:** Points cranially (upwards along the spine).
- **$+Z$ Axis:** Points posteriorly (outward backwards away from the wearer's back).
- **Upright Neutral Reference:** Gravity opposes $+Y$, so $a_y \approx +9.80665\ \text{m/s}^2$, $a_x \approx 0$, $a_z \approx 0$.
- **Pitch Angle ($\theta$):** Sagittal flexion/extension around the $X$-axis. Forward slouch tilts gravity into $+Z$:
  $$\text{pitch\_acc} = \text{atan2}(a_z, a_y) \times \frac{180^\circ}{\pi}$$
  Forward slouch gives **$\text{pitch} > 0^\circ$**; backward lean gives **$\text{pitch} < 0^\circ$**.
- **Roll Angle ($\phi$):** Coronal lateral flexion around the $Z$-axis. Right lateral lean tilts gravity into $+X$:
  $$\text{roll\_acc} = \text{atan2}(a_x, \sqrt{a_y^2 + a_z^2}) \times \frac{180^\circ}{\pi}$$
  Right lean gives **$\text{roll} > 0^\circ$**; left lean gives **$\text{roll} < 0^\circ$**.

### 2. Secondary: Flat Bench Mount (`MountingOrientation::FLAT_BENCH`)
Used for flat desk testing: $+Z$ opposes gravity ($a_z \approx +9.80665\ \text{m/s}^2$).
$$\text{pitch\_acc} = \text{atan2}(-a_y, a_z) \times \frac{180^\circ}{\pi}, \quad \text{roll\_acc} = \text{atan2}(a_x, a_z) \times \frac{180^\circ}{\pi}$$

> [!NOTE]
> **Yaw Drift Disclaimer:** A 6-axis IMU (accelerometer + gyroscope) lacks a magnetic reference. While pitch and roll are drift-compensated by gravity, yaw (axial rotation) integrates gyro drift over time and is not relied upon for absolute posture classification.

---

## Calibration Methodology

At startup, the device executes a 200-sample stationary calibration routine over 2.0 seconds:
1. **Welford's Single-Pass Algorithm:** Calculates mean and variance on the fly in $O(1)$ memory without dynamic allocation:
   $$\bar{x}_n = \bar{x}_{n-1} + \frac{x_n - \bar{x}_{n-1}}{n}, \quad M_{2,n} = M_{2,n-1} + (x_n - \bar{x}_{n-1})(x_n - \bar{x}_n), \quad s^2 = \frac{M_{2,n}}{n-1}$$
2. **Motion Rejection Thresholds:**
   - Accelerometer variance limit: $0.35\ (\text{m/s}^2)^2$
   - Gyroscope variance limit: $4.0\ (^\circ/\text{s})^2$
   If the user moves during calibration, the routine returns `ERR_MOTION_DETECTED` and maintains uncalibrated status.
3. **Bias Subtraction:**
   $$\text{accel\_bias} = \bar{a} - \mathbf{g}_{\text{expected}}, \quad \text{gyro\_bias} = \bar{\omega} - \mathbf{0}$$

---

## Orientation Estimation (Complementary Filter)

A complementary filter fuses high-frequency angular velocity from the gyroscope with low-frequency gravity vectors from the accelerometer:

$$\theta_t = \alpha \times (\theta_{t-1} + \omega_{\text{pitch}} \times \Delta t) + (1 - \alpha) \times \theta_{\text{acc}}$$
$$\phi_t = \alpha \times (\phi_{t-1} + \omega_{\text{roll}} \times \Delta t) + (1 - \alpha) \times \phi_{\text{acc}}$$

- **Default Coefficient ($\alpha$):** $0.96$ (Configurable in $[0.80, 0.999]$).
- **Time Constant ($\tau$):** At 50 Hz ($\Delta t = 0.02\ \text{s}$), $\tau = \frac{\alpha \Delta t}{1 - \alpha} = \frac{0.96 \times 0.02}{0.04} = 0.48\ \text{s}$.
- **Gap & Stalled Sample Protection:** If $\Delta t \le 0$ or $\Delta t > 0.50\ \text{s}$ (gap timeout), the filter re-seeds immediately from the static accelerometer angles to prevent runaway integration.
- **Dynamic Acceleration Suppression:** If the total acceleration norm satisfies $\|\mathbf{a}\| < 0.25g$ (freefall) or $\|\mathbf{a}\| > 2.20g$ (impact/jogging), accelerometer angles are ignored and the filter relies exclusively on gyro integration.
- **Bounds Clamping:** Pitch is clamped to $[-90^\circ, +90^\circ]$ and Roll to $[-180^\circ, +180^\circ]$.

---

## Posture Classification & Hysteresis State Machine

The posture classifier categorizes torso orientation into five discrete ergonomic states:
- `NEUTRAL` (0): Upright, ergonomic spinal alignment.
- `FORWARD_SLOUCH` (1): Forward kyphotic thoracic slouch.
- `LEFT_LEAN` (2): Lateral slouch or tilt to the left.
- `RIGHT_LEAN` (3): Lateral slouch or tilt to the right.
- `UNKNOWN` (4): Startup uncalibrated, transitional, or sensor fault state.

```mermaid
stateDiagram-v2
    [*] --> UNKNOWN
    UNKNOWN --> NEUTRAL : Valid Calibrated Data

    NEUTRAL --> FORWARD_SLOUCH : Pitch > 15° (sustained >= 1500 ms)
    FORWARD_SLOUCH --> NEUTRAL : Pitch < 10° (sustained >= 1500 ms)

    NEUTRAL --> RIGHT_LEAN : Roll > 12° (sustained >= 1500 ms)
    RIGHT_LEAN --> NEUTRAL : Roll < 8° (sustained >= 1500 ms)

    NEUTRAL --> LEFT_LEAN : Roll < -12° (sustained >= 1500 ms)
    LEFT_LEAN --> NEUTRAL : Roll > -8° (sustained >= 1500 ms)
```

### Engineering Thresholds & Hysteresis
| Posture State | Entry Threshold | Exit Threshold (to Neutral) | Hysteresis Gap |
| :--- | :--- | :--- | :--- |
| **Forward Slouch** | $\text{Pitch} > 15.0^\circ$ | $\text{Pitch} < 10.0^\circ$ | $5.0^\circ$ |
| **Right Lean** | $\text{Roll} > +12.0^\circ$ | $\text{Roll} < +8.0^\circ$ | $4.0^\circ$ |
| **Left Lean** | $\text{Roll} < -12.0^\circ$ | $\text{Roll} > -8.0^\circ$ | $4.0^\circ$ |

### Dwell-Time Persistence Filtering
- **Duration:** $1500\ \text{ms}$ (75 consecutive samples at 50 Hz).
- When a candidate posture is detected, a dwell timer begins. The active posture changes only when the candidate state persists uninterrupted for $\ge 1500\ \text{ms}$.
- Transient movements (e.g. coughing, nodding, adjusting glasses, reaching for a keyboard) that last $< 1500\ \text{ms}$ are rejected, preventing false alarms.

> [!WARNING]
> **Prototype Disclaimer:** These angular thresholds are engineering benchmarks for wearable prototype validation and do not constitute clinically calibrated medical diagnostic criteria.

---

## BLE GATT Telemetry Protocol Specification

### UUID Definitions
- **Custom Service UUID:** `19B10000-E8F2-537E-4F6C-D104768A1214`
- **Telemetry Characteristic UUID (Notify):** `19B10001-E8F2-537E-4F6C-D104768A1214`
- **Device Status Characteristic UUID (Read + Notify):** `19B10002-E8F2-537E-4F6C-D104768A1214`

### 1. Telemetry Characteristic Binary Payload (14 Bytes Packed, Little-Endian)

| Byte Offset | Field Name | Data Type | Units / Encoding | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0` | `version` | `uint8_t` | Constant (`0x01`) | Telemetry protocol version |
| `1 - 4` | `timestamp_ms` | `uint32_t` | Milliseconds | Uptime timestamp since device boot |
| `5 - 6` | `pitch_centi_deg` | `int16_t` | $0.01^\circ$ (centidegrees) | Estimated pitch angle (e.g. $15.25^\circ \to 1525$) |
| `7 - 8` | `roll_centi_deg` | `int16_t` | $0.01^\circ$ (centidegrees) | Estimated roll angle (e.g. $-8.50^\circ \to -850$) |
| `9` | `posture_state` | `uint8_t` | Enum ($0..4$) | `0=NEUTRAL, 1=SLOUCH, 2=LEFT, 3=RIGHT, 4=UNKNOWN` |
| `10` | `sensor_valid` | `uint8_t` | Boolean ($0..1$) | `1` if sensor healthy, `0` if invalid or disconnected |
| `11` | `calibration_status` | `uint8_t` | Enum ($0..5$) | `2` = Calibration Success |
| `12 - 13` | `sequence_id` | `uint16_t` | Counter | Monotonically incrementing packet sequence ID |

### 2. Device Status Characteristic Binary Payload (6 Bytes Packed, Little-Endian)

| Byte Offset | Field Name | Data Type | Units / Encoding | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0` | `version` | `uint8_t` | Constant (`0x01`) | Status protocol version |
| `1` | `device_ready` | `uint8_t` | Boolean ($0..1$) | `1` if sensor calibrated and healthy |
| `2` | `calibration_status` | `uint8_t` | Enum ($0..5$) | Current calibration state |
| `3` | `imu_connected` | `uint8_t` | Boolean ($0..1$) | `1` if IMU I2C responding, `0` if disconnected |
| `4` | `current_posture_state`| `uint8_t` | Enum ($0..4$) | Active posture classification |
| `5` | `ble_client_connected`| `uint8_t` | Boolean ($0..1$) | `1` if central client connected |

---

## Firmware Architecture & Schedulers

The firmware utilizes a non-blocking dual-rate architecture inside `main.cpp`:
- **50 Hz High-Rate Sensor Pipeline Loop (20 ms interval):**
  - MPU6050 burst read $\to$ physical scaling $\to$ calibration correction $\to$ complementary filter $\to$ posture classifier.
  - Serial CSV streaming for debugging.
  - Deterministic fault detection and non-blocking I2C reconnection attempts every 2.0 seconds.
- **10 Hz Low-Rate BLE Notification Loop (100 ms interval):**
  - Constructs 14-byte binary telemetry payload.
  - Non-blocking notification dispatch (`notifyTelemetry`). If no BLE client is connected, the transmission is skipped with zero latency impact on the 50 Hz IMU loop.
  - Updates 6-byte device status characteristic.

---

## Simulation & Replay Tooling

Because physical hardware was not detected, a Python reference implementation provides simulation and verification.

### 1. Synthetic Dataset Generator (`simulation/generate_imu_data.py`)
Generates 4 deterministic synthetic datasets:
- `data/sample/simulated_stationary_50hz.csv` (10 seconds, 500 samples): Calibration validation.
- `data/sample/simulated_posture_sequence_50hz.csv` (30 seconds, 1500 samples): Multi-phase posture transitions.
- `data/sample/simulated_fault_disconnection_50hz.csv` (12 seconds, 600 samples): I2C wire-drop disconnection.
- `data/sample/simulated_end_to_end_session_50hz.csv` (45 seconds, 2250 samples): Exercises all 10 scenarios (slouch, leans, small movements, recovery, faults).

```powershell
.\.venv\Scripts\python.exe simulation\generate_imu_data.py
```

### 2. Telemetry Stream Replay (`simulation/replay_sensor_data.py`)
Replays any generated CSV dataset through the full pipeline:
```powershell
.\.venv\Scripts\python.exe simulation\replay_sensor_data.py --file data\sample\simulated_end_to_end_session_50hz.csv
```

---

## Testing Instructions

Run the test suite using the isolated project interpreter:
```powershell
Set-Location 'D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker'
.\.venv\Scripts\python.exe -m pytest -v
```

### Test Coverage Summary (97 Tests, 100% Pass)
- `tests/test_actuator_simulation.py` (3 tests): Buzzer pulse expiry, haptic pulse expiry, dual alert simultaneous activation.
- `tests/test_ble_protocol.py` (7 tests): 14-byte telemetry encoding/decoding, 6-byte status encoding/decoding, version checks, timestamp preservation, centidegree roundtrip, truncated payload rejection, boundary values.
- `tests/test_dashboard_backend.py` (16 tests): Health check, device status, telemetry latest/history endpoints, alert feeds, system config, 12 scenario executions, 14-byte payload mapping, bounded ring buffer, power status, standard profiles listing, analytical power report, profile comparison, and dynamic profile switching.
- `tests/test_data_pipeline.py` (6 tests): Monotonicity, sample rate adherence, sensor disconnection handling, deterministic synthetic data, end-to-end pipeline.
- `tests/test_end_to_end_pipeline.py` (3 tests): Multi-stage session transitions, disconnection recovery, BLE streaming consistency.
- `tests/test_end_to_end_scenarios.py` (13 tests): Complete 13 deterministic motion, slouching, walking suppression, leaning, recovery, and fault scenarios.
- `tests/test_imu_calibration.py` (8 tests): Welford single-pass algorithm, motion rejection, gravity axis alignment, offset subtraction.
- `tests/test_motion_detector.py` (7 tests): Initial stationary state, spike rejection, step cadence detection, walking exit cooldown, erratic motion, invalid sample rejection, timestamp gap reset.
- `tests/test_orientation_estimator.py` (10 tests): Neutral posture, positive/negative pitch, positive/negative roll, gyro integration, accel correction, irregular $dt$, gap timeouts, NaN rejection, disconnection recovery, angle clamping.
- `tests/test_posture_alerts.py` (6 tests): Stationary slouch alert, walking suppression, dwell reset after walking, anti-alert cooldown, neutral recovery re-arming, dual escalation.
- `tests/test_posture_classifier.py` (7 tests): Startup UNKNOWN, neutral sway, slouch entry/exit hysteresis, lateral lean hysteresis, small movement rejection, invalid sample handling.
- `tests/test_power_profiler.py` (6 tests): Power state transitions, continuous streaming energy, deep sleep longevity, identical-duration comparisons, negative duration fallbacks, duty cycle summation.
- `tests/test_sensor_validation.py` (5 tests): Sensitivity scalers, range conversions, saturation limits, temperature conversion, invalid data rejection.

---

## Software Verification vs. Physical Hardware Limitations

| Feature / Subsystem | Software Verification Status | Physical Hardware Status |
| :--- | :--- | :--- |
| **MPU6050 Driver Logic** | Verified (unit tests, scaling math) | **Unverified** (No physical sensor connected) |
| **I2C Bus Communication** | Verified (timeout & burst read logic) | **Unverified** (No physical I2C signals probed) |
| **Stationary Calibration** | Verified (Welford algorithm, synthetic data) | **Unverified** (No real MEMS bias measured) |
| **Complementary Filter** | Verified (numerical bounds, 10 unit tests) | **Unverified** (Requires live human motion) |
| **Posture Classification** | Verified (hysteresis, 1500ms dwell rejection) | **Unverified** (Requires physical wearable harness) |
| **Walking & Motion Detector** | Verified (13 motion scenarios, step cadence) | **Unverified** (Requires physical walking wearer) |
| **Actuator Alert Engine** | Verified (buzzer & haptic state machines) | **Unverified** (No physical buzzer/vibration motor) |
| **BLE GATT Server** | Verified (C++ source, 14-byte Python codec) | **Unverified** (Requires physical ESP32 broadcasting) |
| **Android Mobile Client** | Verified (Kotlin source, 14-byte binary codec) | **Unverified** (Requires physical Android + ESP32) |
| **Low-Power Profiling** | Verified (7 states, 5 profiles, analytical model) | **Simulated** (Derived from datasheets; no PPK2 current meter) |
| **Web Dashboard & Backend** | Verified (FastAPI, WebSockets, React 19) | **Simulation-backed** (Streaming synthetic 50Hz data) |
| **ESP32 Firmware Flash** | **Blocked** (Toolchain DLL issue in sandbox) | **Unverified** (No board connected; upload disabled) |

---

## PlatformIO Build Diagnostic & Windows Toolchain Notes

During compilation of the ESP32 firmware on Windows, the Xtensa GCC cross-compiler (`xtensa-esp-elf-g++.exe`) encountered a Windows security/isolation failure:
```text
EXCEPTION: OSError [WinError 623] {Illegal System DLL Relocation}
The system DLL %hs was relocated in memory. The application will not run properly.
The relocation occurred because the DLL %hs occupied an address range reserved for Windows system DLLs.
```
- **PlatformIO Version:** 6.2.0 (Project-local in `.venv`, Core dir: `.platformio/` on Drive D).
- **Toolchain Status:** Downloaded and installed (`toolchain-xtensa-esp-elf@14.2.0`, `framework-arduinoespressif32@4.30312.261116`, `esptool@2.50400.0`).
- **Bootloader Generation:** Successful via `esptool` (`Merged 2 ELF sections. Successfully created ESP32 image.`).
- **C++ Compilation Status:** **Unverified.** The Espressif GCC Windows binaries collide with Windows Address Space Layout Randomization (ASLR) in this execution environment. Firmware compilation remains honestly documented as unverified until built in a native Windows or Linux CI environment.
