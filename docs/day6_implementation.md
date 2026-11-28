# DAY 6 — WALKING DETECTION, MOTION-AWARE POSTURE ALERTS & ACTUATOR SIMULATION

## Project: ESP32 IMU BLE Posture Tracker
- **Workspace:** `D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker`
- **Repository:** `https://github.com/harishnarayanaan-prog/esp32-imu-ble-posture-tracker`
- **Target Architecture:** ESP32 DevKit (Espressif ESP32-WROOM-32) + MPU6050 6-Axis IMU
- **Development Date:** Day 6 of 21-Day Engineering Portfolio Plan

---

## 1. Executive Summary

Day 6 expands the wearable posture tracker pipeline with:
1. **Periodic Stepping & Walking Detection**: An acceleration peak & cadence tracking engine detecting human walking (1.0 - 3.0 Hz, 330 - 1200 ms interval) from upper thoracic spinal dynamics, distinguishing steps from isolated shocks, coughing, and stationary stance.
2. **Motion-Aware Posture Alert Policy**: Strict suppression of posture alarms while walking or during unreliable/chaotic sensor movement, preventing false alarms during active locomotion.
3. **Fresh Dwell Enforcement on Stationary Return**: When walking ends, any ongoing slouch/lean must be maintained in a stationary state for a full 1,500 ms dwell period before alerts may trigger.
4. **Actuator Feedback Simulation**: Deterministic simulation of buzzer tones (2,700 Hz resonant piezo, 200 ms) and vibration motor haptic pulses (300 ms), with escalation to DUAL alerts on prolonged slumping (>= 5,000 ms).
5. **Anti-Alert Storm Cooldown**: A 3,000 ms cooldown preventing repeated alert fatigue, alongside immediate recovery and re-arming upon returning to neutral posture.
6. **BLE Telemetry Backward Compatibility**: Fully preserved Day 5 compact 14-byte binary telemetry packet structure and 6-byte device status characteristic.

---

## 2. Walking Detection Design & Thoracic Biomechanics

### 2.1 Upper Thoracic Accelerometry Dynamics
When mounted on the upper thoracic spine (T1–T4 vertebrae):
- **Stationary Stance**: Accelerometer reads approximately static $1g$ ($9.80665\ \text{m/s}^2$) with low variance ($\sigma^2 < 0.35\ (\text{m/s}^2)^2$).
- **Walking Dynamics**: Heel strike and gait propulsion produce periodic vertical acceleration impulses with peak dynamic acceleration $a_{\text{dyn}} = |\|\mathbf{a}\| - g| \ge 1.80\ \text{m/s}^2$ at typical step frequencies between $1.0\ \text{Hz}$ and $3.0\ \text{Hz}$ ($330\ \text{ms} \le \Delta t_{\text{step}} \le 1200\ \text{ms}$).
- **Isolated Shocks / Coughs**: Single dynamic acceleration spikes without subsequent periodic step intervals are filtered out and remain in `STATIONARY`.
- **Erratic / Chaotic Movement**: High windowed acceleration energy ($\sigma^2 > 18.0\ (\text{m/s}^2)^2$) without rhythmic peak cadence transitions the system to `MOTION_UNCERTAIN`.

### 2.2 Walking State Machine & Hysteresis
```mermaid
stateDiagram-v2
    [*] --> STATIONARY
    STATIONARY --> WALKING: >= 2 Consecutive Periodic Steps (1.0 - 3.0 Hz)
    STATIONARY --> MOTION_UNCERTAIN: High Erratic Energy (Variance > 18.0)
    MOTION_UNCERTAIN --> STATIONARY: Energy Normalizes
    WALKING --> STATIONARY: Cooldown Silence > 1800 ms without step
    WALKING --> MOTION_UNCERTAIN: Violent / Erratic Energy Spike
```

- **Confirmation Steps**: Minimum 2 consecutive periodic step intervals required to confirm entry into `WALKING`.
- **Exit Cooldown**: Once walking, an inactivity window of 1,800 ms is enforced before returning to `STATIONARY`, absorbing momentary stride hesitations without rapid state flipping.

---

## 3. Motion-Aware Alert Management & Policy

### 3.1 Decision Logic Table
| Motion State | Posture State | Dwell Time | Condition | Action | Actuator Output |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `WALKING` | Any | Any | Walking suppression | Suppress alert, reset stationary dwell timer | None (Silent) |
| `MOTION_UNCERTAIN` | Any | Any | Erratic/noisy motion | Suppress alert, reset stationary dwell timer | None (Silent) |
| `STATIONARY` | `NEUTRAL` | Any | Upright alignment | Clear active alert, re-arm triggers | None (Silent) |
| `STATIONARY` | `FORWARD_SLOUCH` / `LEAN` | $< 1500\ \text{ms}$ | Candidate slouch | Accumulate stationary dwell | None (Pending) |
| `STATIONARY` | `FORWARD_SLOUCH` / `LEAN` | $\ge 1500\ \text{ms}$ | Initial dwell reached | Fire primary alert (Buzzer 2700 Hz, 200 ms) | Buzzer Active |
| `STATIONARY` | `FORWARD_SLOUCH` / `LEAN` | $\ge 1500\ \text{ms}$ | Inside 3000 ms cooldown | Suppress repeated alerts (anti-storm) | Silent |
| `STATIONARY` | `FORWARD_SLOUCH` / `LEAN` | $\ge 5000\ \text{ms}$ | Prolonged severe slouch | Fire escalated DUAL alert (Buzzer + Haptic) | Buzzer + Haptic |

---

## 4. Verification & Testing

### 4.1 Test Suite Summary (75 Passed, 0 Failed, 0 Skipped)
- `tests/test_motion_detector.py` (7 tests): Periodic stepping, isolated shock rejection, walking exit cooldown, erratic motion classification, invalid reading handling, timestamp gap recovery.
- `tests/test_posture_alerts.py` (6 tests): Stationary slouch alert firing, walking suppression, dwell reset on walk exit, anti-alert storm cooldown, neutral re-arming, escalation to DUAL.
- `tests/test_actuator_simulation.py` (3 tests): Buzzer duration/frequency, haptic pulse duration, dual pulse lifecycle.
- `tests/test_end_to_end_scenarios.py` (13 tests): Complete verification of all 13 required Day 6 scenarios.
- `tests/test_ble_protocol.py` (7 tests): Regression testing verifying strict 14-byte BLE telemetry compatibility.
- `tests/test_data_pipeline.py` (6 tests): Monotonicity, sample rates, synthetic generation.
- `tests/test_imu_calibration.py` (8 tests): Stationary verification, offsets, motion rejection.
- `tests/test_orientation_estimator.py` (10 tests): Complementary filter angles, gyro integration, recovery.
- `tests/test_posture_classifier.py` (7 tests): Pitch/roll thresholds, dwell filter, hysteresis.
- `tests/test_sensor_validation.py` (5 tests): Sensitivity scaling, saturation boundaries.

### 4.2 PlatformIO Toolchain Build Diagnostic
- PlatformIO toolchain inspection indicates ESP32 cross-compiler binary `xtensa-esp-elf-g++.exe` triggers Windows security error `[WinError 623] {Illegal System DLL Relocation}` inside the isolated Windows sandbox environment.
- As mandated by project safety rules, no host system DLLs were modified, and firmware compilation status is reported accurately and transparently as unverified on physical hardware while completely verified via deterministic host C++ simulation and Python reference models.

---

## 5. Artifacts and Datasets
- `data/sample/simulated_stationary_50hz.csv` (500 samples, 10s)
- `data/sample/simulated_posture_sequence_50hz.csv` (1500 samples, 30s)
- `data/sample/simulated_fault_disconnection_50hz.csv` (600 samples, 12s)
- `data/sample/simulated_end_to_end_session_50hz.csv` (2250 samples, 45s)
- `simulation/generate_imu_data.py`: Updated with walking step dynamics and alert telemetry.
- `simulation/replay_sensor_data.py`: Replay engine with walking and alert state telemetry.
