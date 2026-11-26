# Day 5 Implementation: Posture Estimation, Sensor Fusion & BLE Telemetry

## Overview
Day 5 introduces the complete orientation estimation and posture monitoring software pipeline:
1. **Complementary Filter:** Real-time sensor fusion combining accelerometer pitch and roll with integrated gyroscope angular rates.
2. **Posture Classification State Machine:** Hysteresis-based angular thresholding with 1500 ms dwell-time persistence filtering.
3. **BLE GATT Server:** Custom 128-bit UUID service streaming a compact 14-byte binary telemetry packet at 10 Hz and exposing a 6-byte device status characteristic.
4. **Dual-Rate Non-Blocking Scheduler:** 50 Hz IMU sensor loop decoupled from 10 Hz BLE notification loop.
5. **Python Verification & Simulation:** Deterministic synthetic datasets, protocol codec, and full unit test coverage (46 tests).

---

## 1. Orientation Estimation Algorithm
The `OrientationEstimator` implements a complementary filter:
- **Filter equation:**
  $$\theta_t = \alpha (\theta_{t-1} + \omega_{\text{pitch}} \Delta t) + (1 - \alpha) \theta_{\text{acc}}$$
  $$\phi_t = \alpha (\phi_{t-1} + \omega_{\text{roll}} \Delta t) + (1 - \alpha) \phi_{\text{acc}}$$
- **Mounting Convention:** `MountingOrientation::UPRIGHT_BACK` (Thoracic spine mount)
  - $+Y$ Cranial (upwards along spine)
  - $+Z$ Posterior (pointing backwards)
  - $+X$ Lateral Right
  - Accelerometer angles:
    $$\theta_{\text{acc}} = \text{atan2}(a_z, a_y) \times \frac{180^\circ}{\pi}, \quad \phi_{\text{acc}} = \text{atan2}(a_x, \sqrt{a_y^2 + a_z^2}) \times \frac{180^\circ}{\pi}$$
- **Time Constant & Tuning:** $\alpha = 0.96 \implies \tau \approx 0.48\ \text{s}$ at 50 Hz.
- **Robustness Protections:**
  - Dynamic acceleration gating: ignores accelerometer gravity vector if $\|\mathbf{a}\| < 0.25g$ or $\|\mathbf{a}\| > 2.20g$.
  - Gap timeout: if $\Delta t > 0.50\ \text{s}$, re-seeds orientation to prevent runaway integration.
  - Clamping: Pitch $[-90^\circ, +90^\circ]$, Roll $[-180^\circ, +180^\circ]$.

---

## 2. Posture Classification State Machine
The `PostureClassifier` categorizes user posture into:
- `NEUTRAL`: Upright sitting/standing.
- `FORWARD_SLOUCH`: Pitch $> 15.0^\circ$ (exit $< 10.0^\circ$).
- `RIGHT_LEAN`: Roll $> +12.0^\circ$ (exit $< +8.0^\circ$).
- `LEFT_LEAN`: Roll $< -12.0^\circ$ (exit $> -8.0^\circ$).
- `UNKNOWN`: Startup uncalibrated, transitional, or sensor fault.

### Dwell-Time Filtering
- Candidate postures must be maintained continuously for $\ge 1500\ \text{ms}$ before active state transitions.
- Transient small movements (head nods, coughing, arm reaching) are filtered out, preventing biofeedback fatigue.

---

## 3. BLE GATT Telemetry Protocol
### Service & Characteristic UUIDs
- **Service UUID:** `19B10000-E8F2-537E-4F6C-D104768A1214`
- **Telemetry Characteristic (Notify, 10 Hz):** `19B10001-E8F2-537E-4F6C-D104768A1214`
- **Device Status Characteristic (Read + Notify):** `19B10002-E8F2-537E-4F6C-D104768A1214`

### Telemetry Binary Payload (14 Bytes Packed)
```
[0]     version (uint8_t = 0x01)
[1-4]   timestamp_ms (uint32_t)
[5-6]   pitch_centi_deg (int16_t, deg * 100)
[7-8]   roll_centi_deg (int16_t, deg * 100)
[9]     posture_state (uint8_t, 0..4)
[10]    sensor_valid (uint8_t, 0..1)
[11]    calibration_status (uint8_t, 0..5)
[12-13] sequence_id (uint16_t)
```

---

## 4. Verification & Testing
- Total Unit & Integration Tests: **46** (100% Pass)
- Datasets Generated in `data/sample/`:
  - `simulated_stationary_50hz.csv` (500 samples)
  - `simulated_posture_sequence_50hz.csv` (1500 samples)
  - `simulated_fault_disconnection_50hz.csv` (600 samples)
  - `simulated_end_to_end_session_50hz.csv` (2250 samples)
