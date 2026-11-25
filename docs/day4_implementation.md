# Day 4 Implementation Report: IMU Acquisition & Calibration

## 1. Environment & Hardware Audit Summary

Prior to implementation, an exhaustive audit of the host environment and connected hardware was conducted:

| Parameter | Observed State | Engineering Assessment |
| :--- | :--- | :--- |
| **Project Workspace** | `D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker` | Non-negotiable Drive D requirement strictly enforced. |
| **Python Environment** | Python 3.14.3 (`C:\Python314\python.exe`) | Modern Python environment available. Project-specific venv created on Drive D. |
| **Git Toolchain** | git version 2.56.1.windows.1 | Git active with local identity `harishnarayanaan-prog`. |
| **PlatformIO CLI** | Not present in host `PATH` | Embedded firmware authored following PlatformIO structure; host testing performed via Python harness. |
| **COM / Serial Devices** | COM5, COM6, COM7 detected | Registry inspection (`HKLM:\HARDWARE\DEVICEMAP\SERIALCOMM`) shows all three map to `\Device\BthModem*` (Bluetooth virtual modem ports). |
| **Physical ESP32 / MPU6050** | **NOT DETECTED** | No USB-to-UART bridge (CP210x, CH340, FTDI) detected. Physical hardware testing was **not fabricated**. |

---

## 2. IMU Driver Implementation Details

The MPU6050 driver (`firmware/src/imu/imu_driver.h`, `.cpp`) implements robust, production-grade embedded patterns:

### 2.1 I2C Initialization & Device Discovery
- **Configurable Pins:** Default SDA = GPIO 21, SCL = GPIO 22, Frequency = 400 kHz.
- **Address Auto-Detection:** Automatically probes `0x68` (AD0=GND), falling back to `0x69` (AD0=VCC).
- **Identity Verification:** Validates `WHO_AM_I` register (`0x75`), requiring `0x68`. Returns `ImuStatus::ERR_INVALID_WHO_AM_I` on mismatch.
- **Power Management:** Performs soft reset via bit 7 of register `0x6B` (`PWR_MGMT_1`), settles for 100 ms, then selects the low-noise PLL with X-axis gyroscope clock reference (`CLKSEL = 0x01`).

### 2.2 Range Configuration & Sensitivity Scales

| Parameter | Configured Option | Register Value | Sensitivity |
| :--- | :--- | :--- | :--- |
| **Accelerometer Full Scale** | $\pm 4g$ (`RANGE_4G`) | `0x08` (`ACCEL_CONFIG`) | $8192\ \text{LSB}/g$ |
| **Gyroscope Full Scale** | $\pm 500^\circ/\text{s}$ (`RANGE_500_DPS`) | `0x08` (`GYRO_CONFIG`) | $65.5\ \text{LSB}/(^\circ/\text{s})$ |
| **Digital Low Pass Filter (DLPF)** | $44\ \text{Hz}$ (`DLPF_44HZ`) | `0x03` (`CONFIG`) | Delay: $4.9\ \text{ms}$, bandwidth suitable for biomechanics |
| **Internal Sample Rate Divider** | Divider = 19 | `0x13` (`SMPLRT_DIV`) | Internal rate: $1\ \text{kHz} / (1 + 19) = 50\ \text{Hz}$ |

### 2.3 Physical SI Conversions
1. **Acceleration ($a_i$ in $\text{m/s}^2$):**
   $$a_i = \left(\frac{\text{raw}_i}{\text{Sensitivity}_{\text{accel}}}\right) \times 9.80665\ \text{m/s}^2$$
2. **Angular Velocity ($\omega_i$ in $\text{deg/s}$):**
   $$\omega_i = \frac{\text{raw}_i}{\text{Sensitivity}_{\text{gyro}}}$$
3. **Die Temperature ($T$ in $^\circ\text{C}$):**
   $$T = \left(\frac{\text{raw}_{\text{temp}}}{340.0}\right) + 36.53^\circ\text{C}$$

### 2.4 Error & Disconnection Handling
- A 14-byte synchronous burst read retrieves all axes simultaneously without phase distortion.
- If an I2C transaction fails, an internal consecutive error counter increments.
- If errors reach `SENSOR_DISCONNECT_FAIL_LIMIT = 5`, the sensor is flagged as disconnected.
- Crucially, invalid samples set `valid = false` and set temperature to a sentinel `-999.0^\circ\text{C}`. **No invalid readings are silently replaced with zero.**

---

## 3. Calibration Methodology & Motion Rejection

### 3.1 Stationary Reference Calibration
During initial startup, the user rests stationary in an optimal upright reference posture:
1. **Sample Collection:** Collects $N = 200$ samples over $2.0\ \text{seconds}$ ($10\ \text{ms}$ interval).
2. **Welford's Single-Pass Computation:**
   For each sample $k = 1 \dots N$:
   $$\bar{x}_k = \bar{x}_{k-1} + \frac{x_k - \bar{x}_{k-1}}{k}$$
   $$M_{2,k} = M_{2,k-1} + (x_k - \bar{x}_{k-1})(x_k - \bar{x}_k)$$
   $$\text{Var}(x) = \frac{M_{2,N}}{N - 1}$$
   This computes exact sample variance and mean with **zero heap allocation and $O(1)$ memory**.

3. **Motion Rejection Thresholds:**
   - If $\text{Var}(a) > 0.35\ (\text{m/s}^2)^2$ on any axis, or $\text{Var}(\omega) > 4.0\ (^\circ/\text{s})^2$, calibration is **rejected** with `ERR_MOTION_DETECTED`.
   - The device notifies the user and continues in `UNCALIBRATED` mode rather than locking in corrupted bias values.

4. **Bias Estimation:**
   - Gyroscope zero-rate bias: $b_g = \bar{\omega} - 0.0$
   - Accelerometer offset: $b_a = \bar{a} - g_{\text{ref}}$ (where $g_{\text{ref}} = [0, 0, +9.80665]\ \text{m/s}^2$ for `AXIS_Z_POS`).

---

## 4. Test Verification Matrix

All 19 unit and integration tests passed under `pytest` with 100% pass rate:

| Test Identifier | Test Function | Verified Property | Status |
| :--- | :--- | :--- | :--- |
| **TEST-01** | `test_accelerometer_range_conversions` | Raw-to-SI conversion for $\pm 2g, \pm 4g, \pm 8g, \pm 16g$ | **PASSED** |
| **TEST-02** | `test_gyroscope_range_conversions` | Raw-to-SI conversion for $\pm 250, \pm 500, \pm 1000, \pm 2000^\circ/\text{s}$ | **PASSED** |
| **TEST-03** | `test_temperature_conversion` | MPU6050 datasheet temperature formula & roundtrip | **PASSED** |
| **TEST-04** | `test_invalid_sensor_data_rejection` | Invalid samples rejected; no zero substitution | **PASSED** |
| **TEST-05** | `test_range_saturation_boundaries` | 16-bit boundary safety ($-32768, +32767$) | **PASSED** |
| **TEST-06** | `test_stationary_calibration_acceptance` | Stationarity condition accepted | **PASSED** |
| **TEST-07** | `test_accelerometer_offset_calculation` | Bias isolated within noise tolerance ($\pm 0.05\ \text{m/s}^2$) | **PASSED** |
| **TEST-08** | `test_gyroscope_bias_calculation` | Zero-rate bias isolated within $\pm 0.10^\circ/\text{s}$ | **PASSED** |
| **TEST-09** | `test_moving_sensor_accel_rejection` | Motion detected on accel rejects calibration | **PASSED** |
| **TEST-10** | `test_moving_sensor_gyro_rejection` | Motion detected on gyro rejects calibration | **PASSED** |
| **TEST-11** | `test_insufficient_samples_timeout` | Rejects sample count $< 10$ | **PASSED** |
| **TEST-12** | `test_gravity_reference_axis_alignment` | Configurable gravity alignment (`AXIS_Y_POS`, `AXIS_Z_POS`) | **PASSED** |
| **TEST-13** | `test_calibration_bias_subtraction` | Live samples correctly calibrated via `apply()` | **PASSED** |
| **TEST-14** | `test_timestamp_monotonicity_acceptance` | Strictly monotonic timestamps accepted | **PASSED** |
| **TEST-15** | `test_timestamp_non_monotonic_rejection` | Duplicate or retrograde timestamps rejected | **PASSED** |
| **TEST-16** | `test_sample_rate_configuration` | 50 Hz ($20\ \text{ms}$) and 100 Hz ($10\ \text{ms}$) validation | **PASSED** |
| **TEST-17** | `test_sensor_disconnection_handling` | Disconnection triggered after consecutive faults | **PASSED** |
| **TEST-18** | `test_deterministic_synthetic_data_generation` | Bitwise reproducibility with fixed seed | **PASSED** |
| **TEST-19** | `test_full_data_pipeline_end_to_end` | Complete 1500-sample end-to-end replay pipeline | **PASSED** |

---

## 5. Limitations & Future Phases

1. **Stationary Calibration Limitations:**
   - Single-orientation calibration only estimates offsets along the reference axis; it does not estimate cross-axis sensitivity, non-orthogonality, or non-linear scale factor errors.
   - Gyroscope zero-rate bias drifts over operating temperature fluctuations. Continuous online bias estimation (or EKF filter) will be implemented in Day 5.
2. **Planned Day 5–7 Roadmap:**
   - **Day 5:** Sensor Fusion (Complementary Filter / Madgwick AHRS) for real-time Pitch and Roll inclination tracking.
   - **Day 6:** Posture Classification State Machine (Good posture, mild slouch, severe slouch, lateral lean, walking/dynamic rejection).
   - **Day 7:** Bluetooth Low Energy (BLE) GATT Profile, Environmental Sensing Service, real-time wireless posture biofeedback streaming.
