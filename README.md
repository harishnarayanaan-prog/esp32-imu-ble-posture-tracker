# ESP32 IMU BLE Posture Tracker

[![Firmware Architecture](https://img.shields.io/badge/Architecture-PlatformIO%20%2F%20ESP32-blue.svg)](#firmware-architecture)
[![Test Suite](https://img.shields.io/badge/Tests-19%20Passed-brightgreen.svg)](#testing-instructions)
[![Phase](https://img.shields.io/badge/Phase%201-Day%204%20Completed-success.svg)](#current-implementation-status)
[![Simulation Status](https://img.shields.io/badge/Simulation-Verified%20(Synthetic)-orange.svg)](#simulation-instructions)

An industrial-grade, embedded wearable telemetry platform engineered on the **ESP32 DevKit** and **InvenSense MPU6050 6-DoF Inertial Measurement Unit (IMU)** to quantify spinal inclination, monitor ergonomic thoracic posture, and stream real-time biofeedback over Bluetooth Low Energy (BLE).

This repository forms **Day 4** of the *21-Day Embedded & IoT Systems Engineering Portfolio Plan*.

---

## Table of Contents
1. [Problem Statement](#problem-statement)
2. [Project Objectives](#project-objectives)
3. [System Architecture](#system-architecture)
4. [Hardware Components & Wiring](#hardware-components--wiring)
5. [Firmware Architecture](#firmware-architecture)
6. [Sensor Calibration Methodology](#sensor-calibration-methodology)
7. [Sensor Data Pipeline & Telemetry Format](#sensor-data-pipeline--telemetry-format)
8. [Simulation & Replay Tooling](#simulation--replay-tooling)
9. [Testing Instructions](#testing-instructions)
10. [Current Implementation Status](#current-implementation-status)
11. [Known Engineering Limitations](#known-engineering-limitations)
12. [Planned Roadmap (Day 5–Day 7)](#planned-roadmap-day-5day-7)

---

## Problem Statement

Prolonged static seated postures, forward head translation, and thoracic kyphosis ("slouching") are primary contributors to chronic musculoskeletal pain, spinal degeneration, and reduced pulmonary function among sedentary desk workers. Traditional posture correctors rely on rigid mechanical braces that induce muscle atrophy.

Electronic wearable posture monitors address this by providing active biofeedback. However, many consumer devices suffer from:
1. High sensor drift and false alarms caused by uncalibrated MEMS gyroscopes.
2. Inability to distinguish active walking or body movements from genuine seated postural slouching.
3. Lack of transparent telemetry and fault tolerance on I2C bus disconnections.

This project delivers an open-source, mathematically rigorous, low-power embedded solution built on the ESP32 platform.

---

## Project Objectives

- **Phase 1 (Day 4 - Completed):** Modular MPU6050 I2C driver with address auto-probing, WHO_AM_I identity validation, physical unit conversions, zero-heap stationary calibration with motion rejection gating, and a 50 Hz monotonic telemetry pipeline.
- **Phase 2 (Day 5 - Planned):** Sensor fusion filter (Complementary Filter / Madgwick AHRS) for real-time Pitch and Roll orientation estimation.
- **Phase 3 (Day 6 - Planned):** Posture classification state machine (Upright, Slouching, Lateral Leaning, Walking rejection).
- **Phase 4 (Day 7 - Planned):** Low-power Bluetooth Low Energy (BLE) GATT profile, notifications, and smartphone telemetry streaming.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Sensors [Sensing & Hardware Layer]
        MPU[InvenSense MPU6050 6-DoF IMU]
        ESP[ESP32 DevKit MCU]
        I2C[(I2C Bus: 400 kHz)]
        MPU <-->|Fast Mode I2C| I2C <--> ESP
    end

    subgraph Firmware [Firmware Layer - Arduino/PlatformIO]
        HAL[ImuDriver: 14-byte Burst Read]
        SCAL[Physical Unit Scaling: m/s^2, deg/s]
        CALIB[Welford's Single-Pass Calibrator]
        PIPE[50 Hz Monotonic Telemetry Engine]
        
        HAL --> SCAL --> CALIB --> PIPE
    end

    subgraph Host_Harness [Verification & Simulation Harness]
        GEN[generate_imu_data.py]
        REP[replay_sensor_data.py]
        TEST[Pytest Suite: 19 Tests]
        
        GEN --> REP --> TEST
    end
```

---

## Hardware Components & Wiring

### Bill of Materials
- **Microcontroller:** ESP32 DevKit V1 (Tensilica Xtensa Dual-Core 32-bit MCU, 240 MHz).
- **IMU Sensor:** InvenSense MPU6050 Breakout (GY-521).
- **Interconnect:** 4-wire shielded cable harness (< 15 cm).

### Wiring Interconnect Table

| ESP32 Pin | MPU6050 (GY-521) Pin | Signal Name | Description | Pull-Up Configuration |
| :--- | :--- | :--- | :--- | :--- |
| **3V3** | **VCC** | Power (3.3V DC) | Regulated power from ESP32 | N/A |
| **GND** | **GND** | Ground | Common reference plane | N/A |
| **GPIO 21** | **SDA** | I2C Serial Data | Bidirectional open-drain data | 4.7 kΩ to 3.3V |
| **GPIO 22** | **SCL** | I2C Serial Clock | Bidirectional open-drain clock | 4.7 kΩ to 3.3V |
| **GND** | **AD0** | I2C Address Select | Low = `0x68` (Primary address) | Connected to GND |

> [!NOTE]
> If **AD0** is pulled HIGH to 3.3V, the I2C address becomes `0x69`. The driver probes `0x68` first and automatically falls back to `0x69` if no ACK is received.

---

## Firmware Architecture

The firmware is located in `firmware/` and follows standard PlatformIO project conventions:

```
firmware/
├── platformio.ini         # PlatformIO build configuration for esp32dev
├── include/
│   ├── config.h           # Pins, register map, thresholds, and pipeline constants
│   └── types.h            # Typed enums, raw/scaled/calibrated data structures
├── src/
│   ├── imu/
│   │   ├── imu_driver.h   # MPU6050 driver class definition
│   │   └── imu_driver.cpp # I2C burst read, register configuration, unit scaling
│   ├── calibration/
│   │   ├── calibration.h  # Calibration engine interface
│   │   └── calibration.cpp# Welford variance/mean, motion rejection logic
│   └── main.cpp           # 50 Hz monotonic scheduler & serial telemetry
└── test/
    └── README.md          # Embedded Unity / PlatformIO testing documentation
```

### Key Firmware Engineering Highlights
1. **Zero Dynamic Allocation:** Critical sampling loop and calibration methods operate with zero heap allocation (`malloc`, `new`, dynamic vectors), ensuring predictable real-time execution.
2. **Synchronous 14-Byte Burst Acquisition:** Reads all 6 inertial axes and temperature in a single continuous I2C burst starting at register `0x3B`, avoiding inter-axis sampling skew.
3. **Hardware Fault Detection:** Tracks consecutive transaction errors. If errors exceed 5 frames, the driver flags `ERR_DISCONNECTED` and emits explicit invalid data flags rather than masking faults with zeros.

---

## Sensor Calibration Methodology

MEMS sensors possess inherent manufacturing tolerances and thermal biases. During initial device boot, the wearer maintains a stationary reference posture:

```mermaid
sequenceDiagram
    participant U as Wearer (Stationary)
    participant F as Firmware Calibrator
    participant S as MPU6050 IMU

    U->>F: Device Boot / Stationary Reference
    loop 200 Samples (2.0s @ 10ms)
        F->>S: Burst Read Accel & Gyro
        S-->>F: Raw Sample
        F->>F: Update Welford's Mean & Variance
    end
    alt Sample Variance < Thresholds
        F->>F: Isolate Gravity (+9.81 m/s^2 on Z-axis)
        F->>F: Compute Biases: b_accel = mean - g_ref, b_gyro = mean - 0
        F-->>U: Calibration SUCCESSFUL
    else Sample Variance > Thresholds (Motion Detected)
        F-->>U: Calibration REJECTED (Motion Detected)
        F->>F: Fallback to UNCALIBRATED mode
    end
```

### Welford's Algorithm (Zero-Heap Mean & Variance)
For each sample $k = 1 \dots N$:
$$\bar{x}_k = \bar{x}_{k-1} + \frac{x_k - \bar{x}_{k-1}}{k}$$
$$M_{2,k} = M_{2,k-1} + (x_k - \bar{x}_{k-1})(x_k - \bar{x}_k)$$
$$\text{Var}(x) = \frac{M_{2,N}}{N - 1}$$

- **Motion Rejection Gate:** If acceleration sample variance exceeds $0.35\ (\text{m/s}^2)^2$ or gyroscope variance exceeds $4.0\ (^\circ/\text{s})^2$, calibration is rejected.

---

## Sensor Data Pipeline & Telemetry Format

The sampling pipeline runs at a target frequency of **50 Hz (20 ms interval)**.

### Structured Telemetry Output (CSV Stream)
```csv
timestamp_ms,ax_mps2,ay_mps2,az_mps2,gx_dps,gy_dps,gz_dps,temp_c,cal_status,valid
```

| Field | Type | Units | Description |
| :--- | :--- | :--- | :--- |
| `timestamp_ms` | `uint32` | Milliseconds | Monotonic system timestamp |
| `ax_mps2` | `float` | $\text{m/s}^2$ | Calibrated lateral acceleration |
| `ay_mps2` | `float` | $\text{m/s}^2$ | Calibrated anterior-posterior acceleration |
| `az_mps2` | `float` | $\text{m/s}^2$ | Calibrated vertical acceleration (opposes gravity) |
| `gx_dps` | `float` | $^\circ/\text{s}$ | Calibrated pitch angular velocity |
| `gy_dps` | `float` | $^\circ/\text{s}$ | Calibrated roll angular velocity |
| `gz_dps` | `float` | $^\circ/\text{s}$ | Calibrated yaw angular velocity |
| `temp_c` | `float` | $^\circ\text{C}$ | Sensor die temperature ($-999.0$ sentinel if invalid) |
| `cal_status` | `uint8` | Enum (0–5) | Calibration status ($2 = \text{SUCCESS}$) |
| `valid` | `uint8` | Boolean (0/1) | Data frame validity flag |

---

## Simulation & Replay Tooling

Because physical hardware was not connected in this development environment, host-side deterministic simulation tooling was developed:

1. **`simulation/generate_imu_data.py`:** Generates deterministic synthetic datasets for:
   - Stationary reference posture (`simulated_stationary_50hz.csv`).
   - Multi-phase posture motion sequence with slumping and leaning (`simulated_posture_sequence_50hz.csv`).
   - I2C bus disconnection and hardware fault injection (`simulated_fault_disconnection_50hz.csv`).
2. **`simulation/replay_sensor_data.py`:** Replays synthetic telemetry through the calibration and validation engine at physical 50 Hz pacing or high-speed batch execution.

### Generating Synthetic Data
```bash
python simulation/generate_imu_data.py
```

### Replaying Telemetry Stream
```bash
python simulation/replay_sensor_data.py --file data/sample/simulated_posture_sequence_50hz.csv
```

---

## Testing Instructions

The project test suite is built on **pytest** and tests the exact algorithms implemented in firmware.

### Running Pytest
```bash
# Using the local project virtual environment on Drive D:
.\.venv\Scripts\pytest -v
```

### Verification Coverage (19 Passed Tests)
```
tests/test_data_pipeline.py::test_timestamp_monotonicity_acceptance PASSED
tests/test_data_pipeline.py::test_timestamp_non_monotonic_rejection PASSED
tests/test_data_pipeline.py::test_sample_rate_configuration PASSED
tests/test_data_pipeline.py::test_sensor_disconnection_handling PASSED
tests/test_data_pipeline.py::test_deterministic_synthetic_data_generation PASSED
tests/test_data_pipeline.py::test_full_data_pipeline_end_to_end PASSED
tests/test_imu_calibration.py::test_stationary_calibration_acceptance PASSED
tests/test_imu_calibration.py::test_accelerometer_offset_calculation PASSED
tests/test_imu_calibration.py::test_gyroscope_bias_calculation PASSED
tests/test_imu_calibration.py::test_moving_sensor_accel_rejection PASSED
tests/test_imu_calibration.py::test_moving_sensor_gyro_rejection PASSED
tests/test_imu_calibration.py::test_insufficient_samples_timeout PASSED
tests/test_imu_calibration.py::test_gravity_reference_axis_alignment PASSED
tests/test_imu_calibration.py::test_calibration_bias_subtraction PASSED
tests/test_sensor_validation.py::test_accelerometer_range_conversions PASSED
tests/test_sensor_validation.py::test_gyroscope_range_conversions PASSED
tests/test_sensor_validation.py::test_temperature_conversion PASSED
tests/test_sensor_validation.py::test_invalid_sensor_data_rejection PASSED
tests/test_sensor_validation.py::test_range_saturation_boundaries PASSED
```

---

## Current Implementation Status

| Feature / Module | Status | Evidence / Notes |
| :--- | :--- | :--- |
| **MPU6050 Driver C++** | **Implemented** | `firmware/src/imu/` contains complete register definitions, burst reads, conversions. |
| **Stationary Calibration C++** | **Implemented** | `firmware/src/calibration/` implements Welford algorithm and motion gating. |
| **50 Hz Telemetry Engine C++** | **Implemented** | `firmware/src/main.cpp` enforces monotonic 20 ms loop schedule. |
| **Python Simulation Harness** | **Simulated** | Deterministic generators produce synthetic data; clearly labelled as simulated. |
| **Unit Test Suite** | **Verified** | 19 / 19 tests passed under pytest 9.2.0. |
| **Physical Hardware Execution** | **Not Tested** | No physical ESP32 or MPU6050 detected on host COM ports. No fabricated measurements. |
| **BLE GATT Service** | **Planned (Day 7)** | Scheduled for Phase 4. |

---

## Known Engineering Limitations

1. **Stationary Bias Calibration Only:** Single-axis stationary calibration estimates zero-rate gyro bias and accelerometer offset along the gravity axis. It does not calibrate cross-axis sensitivity, non-orthogonality, or non-linear scale factor errors.
2. **Thermal Drift:** Gyroscope bias drifts with ambient temperature. Dynamic continuous bias correction will be addressed in Day 5.
3. **No Absolute Heading:** The MPU6050 lacks a 3-axis magnetometer. Yaw will slowly drift over long operating periods; however, spinal posture tracking relies almost entirely on Pitch (slouch) and Roll (lean), which are referenced to absolute gravity.

---

## Planned Roadmap (Day 5–Day 7)

- **Day 5 (Phase 2):** Sensor Fusion Implementation — Complementary Filter and Madgwick AHRS quaternion orientation tracking.
- **Day 6 (Phase 3):** Ergonomic Posture Classifier — Slouching detection state machine with hysteresis, debounce, and walking movement rejection.
- **Day 7 (Phase 4):** Bluetooth Low Energy (BLE) Integration — Custom GATT service, battery level service, and mobile posture notifications.
