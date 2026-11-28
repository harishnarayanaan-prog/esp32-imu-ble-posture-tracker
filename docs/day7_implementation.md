# DAY 7 — REAL-TIME WEARABLE MONITORING DASHBOARD & BLE TELEMETRY VISUALIZATION

## Project Overview
- **Project:** ESP32 IMU BLE Posture Tracker
- **Workspace:** `D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker`
- **GitHub:** `https://github.com/harishnarayanaan-prog/esp32-imu-ble-posture-tracker`
- **Milestone:** Day 7 of 21-Day Engineering Portfolio Plan
- **Commit:** Added real-time FastAPI telemetry backend, WebSocket event broadcaster, React + TypeScript dashboard, deterministic 12-scenario simulation engine, and comprehensive automated test suite.

---

## 1. System Architecture

The Day 7 platform introduces an end-to-end telemetry and monitoring stack bridging embedded firmware / deterministic simulation and rich web visualization:

```
+-------------------------------------------------------------+
|               ESP32 Firmware / Simulated Device             |
|    - 50 Hz IMU acquisition (MPU6050)                        |
|    - Complementary Filter Orientation (Pitch, Roll)         |
|    - Hysteresis & Dwell Posture Classifier                  |
|    - Thoracic Walking & Step Cadence Detector               |
|    - Piezo Buzzer & Haptic Actuator Driver                  |
+-------------------------------------------------------------+
                              |
                              v  (14-byte Telemetry / 6-byte Status)
+-------------------------------------------------------------+
|                BLE Telemetry Protocol Adapter               |
|    - Decodes authentic 14-byte packed binary telemetry      |
|    - Decodes authentic 6-byte packed device status          |
|    - Maps raw integer centidegrees and status enums         |
+-------------------------------------------------------------+
                              |
                              v
+-------------------------------------------------------------+
|               FastAPI Telemetry Backend Service             |
|    - Deterministic 50 Hz Simulation Engine (12 Scenarios)   |
|    - Downsamples to 10 Hz for smooth web dashboard updates   |
|    - REST Endpoints (/api/health, /api/device, /api/alerts) |
|    - Bounded in-memory event & alert history ring buffer    |
+-------------------------------------------------------------+
                              |
                              v  (WebSocket /ws/telemetry)
+-------------------------------------------------------------+
|            React + TypeScript Dashboard (Vite)              |
|    - Live spinal inclination angle chart (Pitch & Roll)     |
|    - Dynamic acceleration & stepping cadence chart          |
|    - Real-time biofeedback actuator visualizer              |
|    - 12-Scenario interactive test steering selector         |
|    - Stale telemetry detection & reconnection logic         |
+-------------------------------------------------------------+
```

### Dual Operating Modes:
1. **Simulation Mode (Default & Active)**:
   - Employs the authentic Python `imu_pipeline.py` pipeline at 50 Hz.
   - Generates deterministic, mathematically sound spinal dynamics without requiring physical hardware.
   - Clearly flags all streamed data as `SIMULATION` in headers and packet metadata.
2. **BLE Adapter Mode (Interface Ready)**:
   - Features the `BleProtocolAdapter` interface for future live ESP32 BLE GATT client connection (via Web Bluetooth or bleak backend adapter).

---

## 2. 12 Deterministic Simulation Scenarios

The backend simulation engine implements all 12 required test scenarios using authentic physics:

| # | Scenario ID | Description & Mechanics | Expected Posture | Expected Motion | Expected Biofeedback |
|---|:---|:---|:---|:---|:---|
| 1 | `upright_stationary_sitting` | Pitch ~0°, Roll ~0°, micro breathing movement | `NEUTRAL` | `STATIONARY` | None |
| 2 | `upright_standing` | Pitch ~2°, Roll ~0°, gentle postural sway | `NEUTRAL` | `STATIONARY` | None |
| 3 | `forward_slouch` | Smooth ramp to Pitch 22°, sustained > 1.5s | `FORWARD_SLOUCH` | `STATIONARY` | Piezo Buzzer (2700 Hz, 200 ms) |
| 4 | `left_lateral_lean` | Smooth ramp to Roll -16°, sustained > 1.5s | `LEFT_LEAN` | `STATIONARY` | Piezo Buzzer (2700 Hz, 200 ms) |
| 5 | `right_lateral_lean` | Smooth ramp to Roll +16°, sustained > 1.5s | `RIGHT_LEAN` | `STATIONARY` | Piezo Buzzer (2700 Hz, 200 ms) |
| 6 | `walking_while_upright` | Upright stance + 2.0 Hz vertical step impulses | `NEUTRAL` | `WALKING` | None (Suppressed) |
| 7 | `walking_while_slouching` | Slouched posture + 2.0 Hz vertical step impulses | `FORWARD_SLOUCH` | `WALKING` | None (Walking Suppression) |
| 8 | `walk_to_stationary_slouch` | Walking ends at t=4s; slouch maintained stationary | `FORWARD_SLOUCH` | Transition | Fresh 1500 ms dwell enforced |
| 9 | `irregular_movement` | Rapid oscillations & random jars (var > 18.0) | Fluctuating | `MOTION_UNCERTAIN` | None (Suppressed) |
| 10 | `sensor_disconnection` | Hardware bus fault, valid flag drops to 0 | `UNKNOWN` | `MOTION_UNCERTAIN` | Disconnected state |
| 11 | `invalid_imu_readings` | Out-of-bounds readings & NaN saturation | `UNKNOWN` | `MOTION_UNCERTAIN` | Disconnected state |
| 12 | `repeated_slouch_escalation`| Sustained slumping > 5000 ms beyond cooldown | `FORWARD_SLOUCH` | `STATIONARY` | Escalates to `DUAL` Alert |

---

## 3. BLE Telemetry Protocol Compatibility

The backend and frontend strictly preserve the original 14-byte binary telemetry packet structure:

```
Offset  Field               Type     Units / Scale
--------------------------------------------------
0x00    version             uint8    0x01
0x01    timestamp_ms        uint32   Milliseconds
0x05    pitch_centi_deg     int16    Degrees * 100
0x07    roll_centi_deg      int16    Degrees * 100
0x09    posture_state       uint8    PostureState (0..4)
0x0A    sensor_valid        uint8    1 = Valid, 0 = Fault
0x0B    calibration_status  uint8    CalibrationStatus (0..5)
0x0C    sequence_id         uint16   Monotonic Packet Counter
Total Size: 14 Bytes
```

Fields not carried in the 14-byte BLE payload (e.g. stepping cadence, dynamic acceleration, actuator pulses) are transmitted as clearly identified derived telemetry over WebSockets and REST JSON, without modifying the underlying binary BLE characteristic contract.

---

## 4. REST API & WebSocket Specifications

### REST Endpoints
- `GET /api/health`: Backend service status, operating mode, and active scenario.
- `GET /api/device/status`: Device connection, calibration status, and active posture.
- `GET /api/telemetry/latest`: Most recent telemetry frame.
- `GET /api/telemetry/history?limit=100`: Ring buffer of recent telemetry points.
- `GET /api/alerts?limit=50`: History of fired, suppressed, or escalated alert events.
- `GET /api/config`: Hardware thresholds, sampling rates, and filter parameters.
- `GET /api/simulation/scenarios`: Map of the 12 available test scenarios.
- `POST /api/simulation/start`: Starts the 50 Hz physics and 10 Hz streaming loop.
- `POST /api/simulation/stop`: Pauses simulation loop.
- `POST /api/simulation/scenario`: Sets active scenario (`{"scenario_id": "forward_slouch"}`).

### WebSocket Stream (`ws://localhost:8000/ws/telemetry`)
- Delivers 10 Hz telemetry notifications to all subscribed clients.
- Initial frame delivers immediate device snapshot upon connection.
- Cleanly handles client disconnections and stale data detection without blocking the event loop.

---

## 5. Automated Test Suite (86 Passed, 0 Failed, 0 Skipped)

The test suite now encompasses 86 comprehensive automated tests:
```
tests/test_dashboard_backend.py:
  - test_get_health_handler                       PASSED
  - test_get_device_status_handler                PASSED
  - test_get_latest_telemetry_handler             PASSED
  - test_get_telemetry_history_handler            PASSED
  - test_get_alerts_feed_handler                  PASSED
  - test_get_system_config_handler                PASSED
  - test_simulation_scenarios_listing             PASSED
  - test_simulation_scenario_switching            PASSED
  - test_all_12_simulation_scenarios             PASSED
  - test_ble_14_byte_payload_compatibility        PASSED
  - test_bounded_history_ring_buffer              PASSED

tests/test_end_to_end_scenarios.py (13 Scenarios) PASSED
tests/test_motion_detector.py (7 Tests)           PASSED
tests/test_posture_alerts.py (6 Tests)            PASSED
tests/test_actuator_simulation.py (3 Tests)       PASSED
tests/test_ble_protocol.py (7 Tests)              PASSED
tests/test_orientation_estimator.py (10 Tests)    PASSED
tests/test_posture_classifier.py (7 Tests)        PASSED
tests/test_imu_calibration.py (8 Tests)           PASSED
tests/test_data_pipeline.py (6 Tests)             PASSED
tests/test_sensor_validation.py (5 Tests)         PASSED

Total: 86 passed in 2.81s
```

---

## 6. How to Run the Complete Platform

### 1. Start the Backend API & WebSocket Server
```powershell
cd D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker
.\.venv\Scripts\python.exe -m uvicorn dashboard.backend.main:app --host 127.0.0.1 --port 8000 --reload
```
API Documentation will be accessible at: `http://127.0.0.1:8000/docs`

### 2. Start the React + TypeScript Frontend
```powershell
cd D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker\dashboard\frontend
npm run dev
```
Dashboard UI will be accessible at: `http://localhost:5173`
*(Note: Production assets are also pre-built in `dashboard/frontend/dist` and automatically served by FastAPI root at `http://127.0.0.1:8000/`)*

### 3. Run the Automated Tests
```powershell
cd D:\Projects\Wearable-Sensor-Platform\esp32-imu-ble-posture-tracker
.\.venv\Scripts\python.exe -m pytest -v
```

---

## 7. Known Limitations & Distinctions
- **Simulation Environment**: All telemetry generated by default uses the verified 50 Hz mathematical sensor model. It does not fabricate physical ESP32 BLE hardware connections.
- **Actuator Simulation**: Buzzer and vibration motors are simulated via software state machines; no physical GPIO pins are toggled on host.
