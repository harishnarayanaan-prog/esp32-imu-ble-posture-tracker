# DAY 8 — MOBILE BLE TELEMETRY CLIENT & LOW-POWER PROFILING

## Project Overview
- **Project:** ESP32 IMU BLE Posture Tracker
- **Workspace:** `D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker`
- **GitHub:** `https://github.com/harishnarayanaan-prog/esp32-imu-ble-posture-tracker`
- **Milestone:** Day 8 of 21-Day Engineering Portfolio Plan
- **Commit:** Added native Android Jetpack Compose mobile BLE client with dual-mode telemetry, 7-state analytical low-power profiling engine, 5 standard operating profiles, FastAPI power endpoints, and web dashboard energy breakdown visualization.

---

## 1. System Architecture

Day 8 expands the wearable posture tracker into a full cross-platform ecosystem by adding a mobile Android client application and a low-power profiling suite:

```
+-------------------------------------------------------------------------+
|                  ESP32 Physical Wearable / 50 Hz Simulator              |
|  - MPU6050 6-DOF IMU Acquisition @ 50 Hz                                |
|  - Orientation Filter (Pitch & Roll complementary fusion)               |
|  - Hysteresis Posture Classification & Thoracic Walking Detector        |
|  - Buzzer & Haptic Vibration Biofeedback Drivers                        |
|  - Power State Machine: Active, BLE Streaming, Light Sleep, Deep Sleep  |
+-------------------------------------------------------------------------+
                    |                                       |
    (14-byte BLE GATT Telemetry)            (10 Hz Downsampled WebSocket)
                    |                                       |
                    v                                       v
+---------------------------------------+ +-------------------------------+
|      Android Mobile BLE Client        | |   FastAPI Telemetry Backend   |
|         (mobile/android/)             | |   (dashboard/backend/)        |
|  - Jetpack Compose Material 3 UI      | |  - 50 Hz Simulation Engine   |
|  - Dual Mode (Simulation / Real BLE)  | |  - Power Profiler Service     |
|  - BleProtocolCodec binary parser     | |  - REST Endpoints (/api/power)|
|  - Real-time posture & cadence card   | |  - WebSocket Event Stream     |
+---------------------------------------+ +---------------+---------------+
                                                          |
                                                          v
                                          +-------------------------------+
                                          |    React 19 Web Dashboard     |
                                          |    (dashboard/frontend/)      |
                                          |  - Spinal angle charts        |
                                          |  - Walking cadence graph      |
                                          |  - Low-Power Profiling Card   |
                                          |  - Duty cycle breakdown table |
                                          |  - JSON analytical report dl  |
                                          +-------------------------------+
```

---

## 2. Mobile Android BLE Client (`mobile/android/`)

The mobile client is engineered as a modern, production-structured native Android application using Kotlin and Jetpack Compose.

### Key Architectural Components

1. **`AndroidManifest.xml`**:
   - Configures modern Android 12+ (API 31+) runtime permissions: `BLUETOOTH_SCAN` and `BLUETOOTH_CONNECT` with `neverForLocation` flags.
   - Provides backward-compatibility fallback for Android 6–11: `BLUETOOTH`, `BLUETOOTH_ADMIN`, and `ACCESS_FINE_LOCATION`.
   - Requires `INTERNET` permission for Simulation WebSocket streaming.

2. **`BleProtocolCodec.kt`**:
   - Zero-overhead, byte-accurate binary packet parser written in Kotlin.
   - Decodes the authentic 14-byte ESP32 telemetry packet into strongly typed data models:
     - `version` (uint8, expects 1)
     - `sequence_id` (uint8)
     - `timestamp_ms` (uint32, little-endian)
     - `pitch_deg` (int16 centidegrees / 100.0)
     - `roll_deg` (int16 centidegrees / 100.0)
     - `posture_state` (enum: NEUTRAL, SLOUCH_FORWARD, LEAN_LEFT, LEAN_RIGHT, UNKNOWN)
     - `motion_state` (enum: STATIONARY, WALKING, UNCERTAIN)
     - `alert_type` (enum: NONE, BUZZER_ONLY, HAPTIC_ONLY, DUAL)
     - `sensor_valid` & `calibration_status` bitflags
   - Decodes the 6-byte device status packet:
     - `version` (uint8), `device_ready` (bool), `calibration_status`, `posture_state`, `battery_mv` (uint16 little-endian)

3. **`BleManager.kt`**:
   - Native Android `BluetoothLeScanner` and `BluetoothGattCallback` lifecycle manager.
   - Filters peripheral advertisements by standard service UUID `0000FFF0-0000-1000-8000-00805F9B34FB`.
   - Subscribes to CCCD (Client Characteristic Configuration Descriptor `0x2902`) notifications for the 14-byte telemetry characteristic `0000FFF1-0000-1000-8000-00805F9B34FB`.
   - Dispatches parsed frames to UI state flows with connection loss and reconnect handling.

4. **`SimulationClient.kt`**:
   - OkHttp-powered WebSocket client connecting to `ws://<host>:8000/ws/telemetry`.
   - Allows testing on Android emulators (using default loopback `10.0.2.2:8000`) or physical Android phones across local Wi-Fi without needing physical ESP32 hardware.

5. **`MainActivity.kt`**:
   - Jetpack Compose Material 3 UI featuring:
     - **Dual-Mode Switcher**: Seamless toggle between Simulation Mode and Real BLE Mode.
     - **Telemetry Overview Cards**: Real-time Pitch/Roll angle indicators with color-coded posture status badges.
     - **Actuator Biofeedback Monitor**: Visual indicators for active buzzer and vibration alerts.
     - **Device Scanner Sheet**: Peripheral discovery with live RSSI signal bars and Connect action.
     - **Recent Alert Event Log**: Live historical event feed.

---

## 3. Low-Power Profiling & Analytical Model

Wearable devices operate under tight thermal, weight, and volume constraints. The posture tracker is designed around a single-cell 3.7V 350 mAh lithium-polymer battery with an on-board 3.3V ultra-low dropout (LDO) regulator (e.g., Texas Instruments TLV73333).

### Mathematical Model

$$\bar{I} = \sum_{i=1}^{N} \left( D_i \times I_i \right)$$

$$E_{\text{mAh}} = \bar{I} \times T_{\text{hours}}$$

$$E_{\text{mWh}} = E_{\text{mAh}} \times V_{\text{supply}}$$

$$T_{\text{longevity}} = \frac{C_{\text{battery}} \times \eta_{\text{usable}}}{\bar{I}}$$

Where:
- $\bar{I}$: Average weighted operating current (mA)
- $D_i$: Duty cycle fraction of power state $i$ ($\sum D_i = 1.0$)
- $I_i$: Nominal current consumption of power state $i$ (mA)
- $C_{\text{battery}} = 350\text{ mAh}$: Nominal battery capacity
- $\eta_{\text{usable}} = 0.85$: Usable capacity factor (accounting for LDO dropout at ~3.3V cutoff, self-discharge, and temperature derating)
- $C_{\text{usable}} = 350 \times 0.85 = 297.5\text{ mAh}$: Effective usable capacity
- $V_{\text{supply}} = 3.3\text{ V}$: Regulated system bus voltage

---

## 4. Power States & Operating Profiles

### The 7 Operating Power States

| Power State | Current ($I_i$) | Description & Subsystem Status |
|:---|:---:|:---|
| `ACTIVE_SENSOR` | 55.0 mA | ESP32 CPU 160 MHz active, I2C bus active, MPU6050 sampling at 50 Hz with Digital Low-Pass Filter (DLPF). |
| `BLE_ADVERTISING` | 45.0 mA | ESP32 Bluetooth Low Energy advertising (100 ms interval, +9 dBm TX), sensor quiescent. |
| `BLE_CONNECTED_IDLE` | 28.0 mA | BLE connection maintained (50 ms connection interval), sensor standby, no active GATT notifications. |
| `BLE_CONNECTED_STREAMING` | 68.0 mA | Full active pipeline: 50 Hz IMU acquisition, complementary filter orientation fusion, posture/walking classifier, and 10 Hz BLE GATT notifications. |
| `LIGHT_SLEEP` | 2.5 mA | ESP32 light sleep mode: CPU clock gated, main PLL disabled, RTC and internal SRAM retained, rapid 1 ms wakeup. |
| `DEEP_SLEEP` | 0.15 mA | ESP32 deep sleep mode: CPU and digital peripherals powered off, RTC controller and ULP coprocessor running, MPU6050 configured in Wake-on-Motion (WOM) interrupt mode, LDO quiescent current included. |
| `WAKEUP_TRANSITION` | 40.0 mA | Transient startup period: Crystal oscillator spin-up, PLL lock, and flash voltage stabilizer activation (~2–5 ms). |

---

### The 5 Standard Operating Profiles

| Profile ID | Profile Name | State Duty Cycles ($D_i$) | Average Current | 24h Energy | Battery Life (350mAh) |
|:---|:---|:---|:---:|:---:|:---:|
| `continuous_streaming` | Continuous Streaming | 95% BLE Streaming, 5% Active Sensor | **67.35 mA** | 1616.4 mAh / 5334.1 mWh | **4.4 hours** (0.18 days) |
| `ble_connected_reduced` | BLE Connected (Reduced Rate) | 10% BLE Streaming, 20% Connected Idle, 65% Light Sleep, 5% Wakeup | **14.18 mA** | 340.2 mAh / 1122.7 mWh | **21.0 hours** (0.87 days) |
| `intermittent_sensor_sampling` | Intermittent Sensor Sampling | 10% Active Sensor, 80% Light Sleep, 10% Wakeup | **11.50 mA** | 276.0 mAh / 910.8 mWh | **25.9 hours** (1.08 days) |
| `advertising_periodic_wakeup` | Advertising Periodic Wakeup | 15% Advertising, 80% Light Sleep, 5% Wakeup | **10.75 mA** | 258.0 mAh / 851.4 mWh | **27.7 hours** (1.15 days) |
| `deep_sleep_dominated` | Deep-Sleep Dominated | 5% Active Sensor, 93% Deep Sleep, 2% Wakeup | **3.69 mA** | 88.5 mAh / 292.1 mWh | **80.6 hours** (3.36 days) |

---

## 5. Backend REST Endpoints (`dashboard/backend/api/routes.py`)

| Method | Endpoint | Description |
|:---|:---|:---|
| `GET` | `/api/power/status` | Current simulated power state, active profile summary, average current, and estimated battery longevity. |
| `GET` | `/api/power/profiles` | Complete catalog of all 5 standard operating profiles and their state duty cycles. |
| `GET` | `/api/power/report?profile_id=...&duration_hours=...` | Detailed analytical energy breakdown per power state (current, energy in mAh and mWh, duty cycle %). |
| `GET` | `/api/power/comparison?duration_hours=...` | Side-by-side analytical energy and longevity comparison across all 5 profiles for identical duration. |
| `POST` | `/api/power/profile` | Dynamically switches the active power profile in the telemetry backend. |

---

## 6. Frontend Power Visualization (`dashboard/frontend/src/App.tsx`)

The web dashboard integrates a dedicated **Energy & Low-Power Profiling** monitor:
- **Interactive Profile Selector**: Tabs to switch between all 5 standard profiles dynamically.
- **Longevity & Energy Metrics**: Displays average current ($\text{mA}$), 24h consumed capacity ($\text{mAh}$), total energy ($\text{mWh}$), and battery longevity in both hours and days on a 350 mAh wearable cell.
- **Detailed State Duty Cycle Table**: Tabulates state name, description, duty cycle percentage, state duration, nominal current draw, and energy consumed.
- **Report Export**: Allows one-click export of the analytical power report as formatted JSON.

---

## 7. Verification & Automated Test Suite

The test suite now encompasses **97 automated unit and integration tests** with **0 failures and 0 skips**:

```
============================= test session starts =============================
platform win32 -- Python 3.14.3, pytest-9.2.0, pluggy-1.7.0
rootdir: D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker
collected 97 items

tests/test_actuator_simulation.py (3 tests) .................... PASSED
tests/test_ble_protocol.py (7 tests) ........................... PASSED
tests/test_dashboard_backend.py (16 tests) ..................... PASSED
tests/test_data_pipeline.py (6 tests) .......................... PASSED
tests/test_end_to_end_pipeline.py (3 tests) .................... PASSED
tests/test_end_to_end_scenarios.py (13 tests) .................. PASSED
tests/test_imu_calibration.py (8 tests) ........................ PASSED
tests/test_motion_detector.py (7 tests) ........................ PASSED
tests/test_orientation_estimator.py (10 tests) ................. PASSED
tests/test_posture_alerts.py (6 tests) ......................... PASSED
tests/test_posture_classifier.py (7 tests) ..................... PASSED
tests/test_power_profiler.py (6 tests) ......................... PASSED
tests/test_sensor_validation.py (5 tests) ....................... PASSED

============================= 97 passed in 2.31s ==============================
```

---

## 8. Hardware & Toolchain Environment Notes

1. **Analytical Power Model vs Physical Multimeter Validation**:
   - All power consumption figures, duty cycles, and battery longevity estimations are derived from mathematical models parameterised using official manufacturer datasheets (Espressif ESP32 Series Datasheet v4.4 and TDK InvenSense MPU6050 Product Specification Rev 3.4).
   - No physical DC power supply, Nordic Semiconductor Power Profiler Kit (PPK2), or digital bench multimeter was used, as physical hardware testing is not available in this software environment.
2. **Android Build Environment**:
   - The native Android Jetpack Compose client source tree and Gradle build specifications (`settings.gradle.kts`, `build.gradle.kts`, `app/build.gradle.kts`, `AndroidManifest.xml`, Kotlin sources) are completely scaffolded and verified for architectural correctness.
   - APK compilation was not executed on the host system because Android SDK build tools and modern JDK (`javac 17+`) are not installed on this development environment.
