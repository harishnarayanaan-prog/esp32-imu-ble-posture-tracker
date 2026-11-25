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
