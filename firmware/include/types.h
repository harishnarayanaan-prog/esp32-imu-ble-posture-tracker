#pragma once

#include <stdint.h>
#include <stdbool.h>

/**
 * @file types.h
 * @brief Common data structures, status enums, and range definitions for IMU pipeline.
 */

// ==============================================================================
// 1. SENSOR STATUS & ERROR CODES
// ==============================================================================
enum class ImuStatus : uint8_t {
    OK = 0,
    ERR_DEVICE_NOT_FOUND,     // Sensor did not ACK on I2C address
    ERR_INVALID_WHO_AM_I,     // Device ID did not match 0x68
    ERR_COMMUNICATION_TIMEOUT,// I2C read/write timed out
    ERR_BURST_READ_FAILED,    // Failed to read full 14-byte payload
    ERR_DISCONNECTED,         // Excessive consecutive read errors
    ERR_INVALID_CONFIGURATION // Bad range or DLPF setting passed
};

enum class CalibrationStatus : uint8_t {
    UNCALIBRATED = 0,
    IN_PROGRESS,
    SUCCESS,
    ERR_MOTION_DETECTED,      // Sensor moved during stationary calibration window
    ERR_SENSOR_TIMEOUT,       // Sampling took too long or sensor stopped responding
    ERR_HARDWARE_FAULT        // Sensor produced invalid or frozen readings
};

// ==============================================================================
// 2. CONFIGURABLE RANGES AND FILTERS
// ==============================================================================
enum class AccelRange : uint8_t {
    RANGE_2G  = 0x00,  // ±2g  (16384 LSB/g)
    RANGE_4G  = 0x08,  // ±4g  (8192 LSB/g)
    RANGE_8G  = 0x10,  // ±8g  (4096 LSB/g)
    RANGE_16G = 0x18   // ±16g (2048 LSB/g)
};

enum class GyroRange : uint8_t {
    RANGE_250_DPS  = 0x00, // ±250  deg/s (131.0 LSB/(deg/s))
    RANGE_500_DPS  = 0x08, // ±500  deg/s (65.5  LSB/(deg/s))
    RANGE_1000_DPS = 0x10, // ±1000 deg/s (32.8  LSB/(deg/s))
    RANGE_2000_DPS = 0x18  // ±2000 deg/s (16.4  LSB/(deg/s))
};

enum class DlpfFilter : uint8_t {
    DLPF_260HZ = 0x00, // Accel 260Hz, Gyro 256Hz (delay 0.98ms)
    DLPF_184HZ = 0x01, // Accel 184Hz, Gyro 188Hz (delay 2.0ms)
    DLPF_94HZ  = 0x02, // Accel 94Hz,  Gyro 98Hz  (delay 3.0ms)
    DLPF_44HZ  = 0x03, // Accel 44Hz,  Gyro 42Hz  (delay 4.9ms)
    DLPF_21HZ  = 0x04, // Accel 21Hz,  Gyro 20Hz  (delay 8.5ms)
    DLPF_10HZ  = 0x05, // Accel 10Hz,  Gyro 10Hz  (delay 13.8ms)
    DLPF_5HZ   = 0x06  // Accel 5Hz,   Gyro 5Hz   (delay 19.0ms)
};

// Axis expected to oppose gravity (+1g) when wearer is standing/sitting in calibration reference posture
enum class GravityReferenceAxis : uint8_t {
    AXIS_Z_POS = 0, // +Z aligns with gravity (+1g on Z, e.g. device flat on table or chest plate horizontal)
    AXIS_Z_NEG,     // -Z aligns with gravity
    AXIS_Y_POS,     // +Y aligns with gravity (+1g on Y, e.g. device upright on vertical torso)
    AXIS_Y_NEG,     // -Y aligns with gravity
    AXIS_X_POS,     // +X aligns with gravity
    AXIS_X_NEG      // -X aligns with gravity
};

// ==============================================================================
// 3. DATA STRUCTURES
// ==============================================================================

/**
 * @brief Raw 16-bit 2's complement sensor readings from MPU6050 burst registers.
 */
struct ImuRawData {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp_raw;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    uint32_t timestamp_ms;
    bool valid;
};

/**
 * @brief Scaled sensor readings in standard physical units.
 * Units:
 *   Acceleration: m/s^2 (also convertible to g)
 *   Angular velocity: deg/s (also convertible to rad/s)
 *   Temperature: degrees Celsius (deg C)
 */
struct ImuScaledData {
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float gx_deg_s;
    float gy_deg_s;
    float gz_deg_s;
    float temp_c;
    uint32_t timestamp_ms;
    bool valid;
};

/**
 * @brief Calibrated sensor data with biases subtracted and gravity compensation.
 */
struct ImuCalibratedData {
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float gx_deg_s;
    float gy_deg_s;
    float gz_deg_s;
    float temp_c;
    uint32_t timestamp_ms;
    bool valid;
    CalibrationStatus calibration_status;
};

/**
 * @brief Calibration biases and statistical diagnostics computed during stationary window.
 */
struct CalibrationOffsets {
    float accel_bias_mps2[3]; // [x, y, z] accelerometer zero/gravity biases in m/s^2
    float gyro_bias_deg_s[3]; // [x, y, z] gyroscope zero-rate biases in deg/s
    float accel_var_mps4[3];  // Sample variance across calibration window
    float gyro_var_deg2s2[3]; // Sample variance across calibration window
    bool is_calibrated;       // True if calibration passed motion criteria
};

// ==============================================================================
// 4. POSTURE STATES & ORIENTATION STRUCTURES
// ==============================================================================

/**
 * @brief Posture classification states.
 */
enum class PostureState : uint8_t {
    NEUTRAL = 0,        // Upright, ergonomically aligned posture
    FORWARD_SLOUCH = 1, // Significant forward spinal flexion
    LEFT_LEAN = 2,      // Lateral flexion to the left
    RIGHT_LEAN = 3,     // Lateral flexion to the right
    UNKNOWN = 4         // Startup uncalibrated, transition, or sensor fault
};

/**
 * @brief Estimated orientation angles in degrees.
 */
struct OrientationAngles {
    float pitch_deg;        // Forward (>0) / backward (<0) tilt in degrees
    float roll_deg;         // Right (>0) / left (<0) tilt in degrees
    uint32_t timestamp_ms;  // Timestamp of the estimate
    bool valid;             // True if orientation estimate is reliable
};

/**
 * @brief Complete classified posture reading with dwell and angle telemetry.
 */
struct PostureReading {
    PostureState state;     // Active classified state
    float pitch_deg;        // Estimated pitch
    float roll_deg;         // Estimated roll
    uint32_t timestamp_ms;  // Current sample timestamp
    uint32_t dwell_time_ms; // Duration active state has been sustained
    bool valid;             // Validity flag
};

// ==============================================================================
// 5. BLE TELEMETRY BINARY PAYLOADS (PACKED, DETERMINISTIC)
// ==============================================================================

#pragma pack(push, 1)

/**
 * @brief 14-byte compact binary telemetry payload transmitted via BLE notification.
 */
struct BleTelemetryPayload {
    uint8_t  version;             // Protocol version (0x01)
    uint32_t timestamp_ms;        // System timestamp in milliseconds
    int16_t  pitch_centi_deg;     // Pitch in centidegrees (deg * 100)
    int16_t  roll_centi_deg;      // Roll in centidegrees (deg * 100)
    uint8_t  posture_state;       // PostureState (0..4)
    uint8_t  sensor_valid;        // 1 if sensor healthy, 0 if fault
    uint8_t  calibration_status;  // CalibrationStatus enum
    uint16_t sequence_id;         // Monotonic telemetry packet sequence counter
};

/**
 * @brief 6-byte compact binary device status payload.
 */
struct BleDeviceStatusPayload {
    uint8_t version;              // Protocol version (0x01)
    uint8_t device_ready;         // 1 if initialized and calibrated
    uint8_t calibration_status;   // CalibrationStatus enum
    uint8_t imu_connected;        // 1 if IMU responding, 0 if disconnected
    uint8_t current_posture_state;// Current active PostureState
    uint8_t ble_client_connected; // 1 if central client connected
};

#pragma pack(pop)

// ==============================================================================
// 6. DAY 6: MOTION DETECTION, ALERTS & ACTUATOR STATES
// ==============================================================================

/**
 * @brief Motion classification states.
 */
enum class MotionState : uint8_t {
    STATIONARY = 0,       // Wearer stationary (sitting / standing still)
    WALKING = 1,          // Periodic rhythmic stepping detected
    MOTION_UNCERTAIN = 2  // Erratic motion, sensor artifact, or insufficient cadence
};

/**
 * @brief Output from motion detection processing.
 */
struct MotionReading {
    MotionState state;        // Current motion classification
    float dyn_accel_mps2;     // Dynamic acceleration ||a|| - g (m/s^2)
    float step_cadence_hz;    // Stepping cadence in Hz (0.0 if not walking)
    uint32_t steps_detected;  // Cumulative steps counted
    uint32_t timestamp_ms;    // Timestamp
    float motion_energy;      // Windowed variance/energy of acceleration
};

/**
 * @brief Posture alert types.
 */
enum class AlertType : uint8_t {
    NONE = 0,
    BUZZER = 1,
    HAPTIC = 2,
    DUAL = 3
};

/**
 * @brief Event record emitted by PostureAlertManager.
 */
struct AlertEvent {
    uint32_t timestamp_ms;
    AlertType alert_type;
    PostureState posture_state;
    uint32_t dwell_time_ms;
    bool suppressed;
    const char* reason;
};

/**
 * @brief Hardware actuator output states.
 */
struct ActuatorState {
    bool buzzer_active;
    uint32_t buzzer_end_time_ms;
    uint16_t buzzer_freq_hz;
    bool haptic_active;
    uint32_t haptic_end_time_ms;
    uint32_t total_buzzer_activations;
    uint32_t total_haptic_activations;
};


