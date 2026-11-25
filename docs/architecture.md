# System Architecture: ESP32 IMU BLE Posture Tracker

## 1. Executive Overview

The **ESP32 IMU BLE Posture Tracker** is an embedded biomedical and ergonomic monitoring platform engineered to quantify spinal tilt, track thoracic alignment, and deliver real-time postural biofeedback. Phase 1 (Day 4) establishes the foundation: an industrial-grade MPU6050 6-axis IMU driver, zero-heap stationary calibration with motion rejection, and a deterministic telemetry validation pipeline.

```mermaid
flowchart TD
    subgraph Hardware_Layer [Hardware Layer]
        ESP32[ESP32 DevKit - Tensilica Xtensa Dual-Core]
        MPU6050[InvenSense MPU6050 6-DoF IMU]
        I2C_BUS[I2C Bus: GPIO 21 SDA / GPIO 22 SCL - 400kHz]
        ESP32 <-->|I2C Master/Slave| MPU6050
    end

    subgraph Firmware_Layer [Firmware Architecture]
        DRV[ImuDriver: Burst Read 14 Bytes, Range Config, Fault Detection]
        CONV[Unit Scaling: LSB to m/s^2, deg/s, deg C]
        CAL[Calibrator: Welford Single-Pass Mean/Variance, Motion Gate]
        PIPE[Telemetry Pipeline: 50Hz Monotonic Sampling Loop]
        
        MPU6050 --> DRV
        DRV --> CONV
        CONV --> CAL
        CAL --> PIPE
    end

    subgraph Host_Simulation_Layer [Host & Verification Layer]
        SYNTH[generate_imu_data.py: Deterministic Synthetic Stream]
        REPLAY[replay_sensor_data.py: Telemetry Stream Replay]
        TESTS[Pytest Suite: 19 Unit & Integration Tests]
        
        SYNTH --> REPLAY
        REPLAY --> TESTS
    end
```

---

## 2. Layered Architectural Decomposition

### 2.1 Hardware Layer
- **Processing Core:** ESP32-WROOM-32 (240 MHz clock, 520 KB SRAM, integrated 2.4 GHz Wi-Fi & Bluetooth 4.2 / BLE).
- **Inertial Measurement Unit:** MPU6050 6-DoF sensor comprising a 3-axis MEMS accelerometer and 3-axis MEMS gyroscope with an internal 16-bit ADC per channel.
- **Interconnect:** I2C interface running in Fast-Mode at 400 kHz with configurable hardware pull-up resistors (2.2 kΩ - 4.7 kΩ to 3.3V).
- **Address Resolution:** Automatic primary address probe (`0x68` when AD0 pin is grounded) with fallback scanning to secondary address (`0x69` when AD0 pin is pulled to 3.3V).

### 2.2 Firmware Driver & Processing Layer
The firmware is structured in high-reliability C++ following modern embedded guidelines:
1. **Zero Dynamic Allocation:** No runtime `malloc()`, `calloc()`, `new`, or standard dynamic heap structures (`std::vector`, `std::string`) in the critical sampling path. All buffers and state machines use static or stack-allocated memory.
2. **Synchronous 14-Byte Burst Acquisition:** Reads accelerometer (X, Y, Z), internal bandgap temperature, and gyroscope (X, Y, Z) in a single continuous I2C transaction (`MPU6050_BURST_READ_LEN = 14`), reducing bus turnaround overhead and eliminating inter-axis phase jitter.
3. **Robust Fault Detection:** Consecutive I2C communication failures are tracked. Exceeding `SENSOR_DISCONNECT_FAIL_LIMIT = 5` marks the driver as disconnected and flags subsequent frames as invalid (`valid = false`) rather than masking faults with zeros.
4. **Welford's Single-Pass Calibration:** Computes running mean and variance for all 6 sensor channels with $O(1)$ space and $O(N)$ time complexity, completely eliminating large array allocations on the ESP32 stack.

### 2.3 Posture Tracking Reference Coordinate Frame
The device adopts the Right-Handed Body-Fixed Coordinate System:
- **+X Axis:** Transverse axis pointing towards the wearer's right shoulder.
- **+Y Axis:** Sagittal axis pointing forward from the chest plate.
- **+Z Axis:** Longitudinal / vertical axis pointing upward along the spinal column.

When the wearer is standing or sitting upright with the sensor mounted flat on the upper thoracic spine (interscapular region):
- Gravitational acceleration $g \approx 9.80665\ \text{m/s}^2$ aligns with the vertical axis.
- **Forward Slumping (Kyphosis):** Produces a pitch rotation around the Y-axis, rotating gravity into the X/Z plane.
- **Lateral Leaning (Scoliotic Lean):** Produces a roll rotation around the X-axis, shifting gravity into the Y/Z plane.

---

## 3. Data Pipeline & Timing Model

The sampling loop runs at **50 Hz (20 ms period)**, matching clinical biomechanical telemetry standards:
1. Non-blocking timing checked via high-resolution monotonic timer `millis()`.
2. Raw 16-bit big-endian registers unpacked to signed integers.
3. Scale factor applied based on configured dynamic range (default $\pm 4g$ accel, $\pm 500^\circ/\text{s}$ gyro).
4. Sensor bias offsets subtracted from active measurements.
5. Monotonic timestamp verification prevents clock rollback or buffer corruption.
