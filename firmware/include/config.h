#pragma once

#include <stdint.h>

/**
 * @file config.h
 * @brief System hardware pin definitions, sensor register constants, and pipeline parameters.
 * 
 * Wearable Posture Tracker - Phase 1: IMU Acquisition & Calibration
 */

// ==============================================================================
// 1. I2C & PIN ASSIGNMENTS (Configurable for ESP32 DevKit)
// ==============================================================================
#ifndef CONFIG_I2C_SDA_PIN
#define CONFIG_I2C_SDA_PIN 21
#endif

#ifndef CONFIG_I2C_SCL_PIN
#define CONFIG_I2C_SCL_PIN 22
#endif

#ifndef CONFIG_I2C_FREQ_HZ
#define CONFIG_I2C_FREQ_HZ 400000  // Fast-mode I2C: 400 kHz
#endif

#ifndef CONFIG_I2C_TIMEOUT_MS
#define CONFIG_I2C_TIMEOUT_MS 50   // I2C bus transaction timeout in milliseconds
#endif

// ==============================================================================
// 2. MPU6050 I2C ADDRESSES & REGISTER MAP
// ==============================================================================
#define MPU6050_I2C_ADDR_PRIMARY   0x68  // AD0 pin tied to GND
#define MPU6050_I2C_ADDR_SECONDARY 0x69  // AD0 pin tied to VCC

#define MPU6050_REG_SMPLRT_DIV     0x19  // Sample rate divider
#define MPU6050_REG_CONFIG         0x1A  // DLPF configuration
#define MPU6050_REG_GYRO_CONFIG    0x1B  // Gyroscope configuration
#define MPU6050_REG_ACCEL_CONFIG   0x1C  // Accelerometer configuration
#define MPU6050_REG_FIFO_EN        0x23  // FIFO enable
#define MPU6050_REG_INT_PIN_CFG    0x37  // Interrupt pin / bypass configuration
#define MPU6050_REG_INT_ENABLE     0x38  // Interrupt enable
#define MPU6050_REG_INT_STATUS     0x3A  // Interrupt status
#define MPU6050_REG_ACCEL_XOUT_H   0x3B  // Accelerometer X high byte (start of burst read)
#define MPU6050_REG_TEMP_OUT_H     0x41  // Temperature high byte
#define MPU6050_REG_GYRO_XOUT_H    0x43  // Gyroscope X high byte
#define MPU6050_REG_PWR_MGMT_1     0x6B  // Power management 1 (Sleep/Clock source)
#define MPU6050_REG_PWR_MGMT_2     0x6C  // Power management 2
#define MPU6050_REG_WHO_AM_I       0x75  // Device identification register
#define MPU6050_WHO_AM_I_VAL       0x68  // Expected identity for MPU6050 / MPU6000

// Total burst read size: 6 accel bytes + 2 temp bytes + 6 gyro bytes = 14 bytes
#define MPU6050_BURST_READ_LEN     14

// ==============================================================================
// 3. PHYSICAL CONSTANTS & CONVERSIONS
// ==============================================================================
#define GRAVITY_STANDARD_MPS2      9.80665f      // Standard gravitational acceleration in m/s^2
#define DEG_TO_RAD_FACTOR          0.0174532925f // pi / 180
#define RAD_TO_DEG_FACTOR          57.295779513f // 180 / pi

// MPU6050 Temperature Formula: Temp_degC = (raw_temp / 340.0) + 36.53
#define MPU6050_TEMP_SENSITIVITY   340.0f
#define MPU6050_TEMP_OFFSET_DEG_C  36.53f

// ==============================================================================
// 4. SAMPLING PIPELINE CONFIGURATION & SAMPLE RATE DIVIDER
// ==============================================================================
// When MPU6050 DLPF is enabled (DLPF_CFG = 1..6), the internal Gyroscope Output Rate is 1000 Hz (1 kHz).
// Formula: Sample Rate = Gyroscope Output Rate / (1 + SMPLRT_DIV)
// To achieve 50 Hz internal sampling: 1000 / (1 + 19) = 50 Hz.
#define MPU6050_DLPF_INTERNAL_SAMPLE_RATE_HZ 1000
#define MPU6050_DEFAULT_SMPLRT_DIV           19

#ifndef TARGET_SAMPLING_RATE_HZ
#define TARGET_SAMPLING_RATE_HZ    50    // Target loop frequency: 50 Hz
#endif

#define SAMPLING_PERIOD_MS         (1000 / TARGET_SAMPLING_RATE_HZ) // 20 ms interval

// Consecutive failure threshold before reporting sensor disconnection
#define SENSOR_DISCONNECT_FAIL_LIMIT 5

// ==============================================================================
// 5. CALIBRATION CONSTANTS
// ==============================================================================
#ifndef CALIBRATION_SAMPLE_COUNT
#define CALIBRATION_SAMPLE_COUNT   200   // Number of samples collected during stationary calibration
#endif

#ifndef CALIBRATION_INTERVAL_MS
#define CALIBRATION_INTERVAL_MS    10    // 10 ms interval -> 2.0s duration total
#endif

// Motion rejection thresholds (Stationary verification)
// Variance in acceleration (m/s^2)^2 during calibration window.
// If user or sensor is moving, variance spikes well above 0.25 (m/s^2)^2 (std dev > ~0.5 m/s^2)
#define CALIB_MAX_ACCEL_VAR_MPS4   0.35f 

// Variance in angular velocity (deg/s)^2 during calibration window.
// If moving, variance exceeds 4.0 (deg/s)^2 (std dev > 2.0 deg/s)
#define CALIB_MAX_GYRO_VAR_DEG2S2  4.0f

// ==============================================================================
// 6. ORIENTATION ESTIMATION PARAMETERS (COMPLEMENTARY FILTER)
// ==============================================================================
#define COMPLEMENTARY_FILTER_ALPHA_DEFAULT 0.96f
#define COMPLEMENTARY_FILTER_ALPHA_MIN     0.80f
#define COMPLEMENTARY_FILTER_ALPHA_MAX     0.999f
#define ORIENTATION_MAX_DT_SEC             0.50f  // Guard against runaway integration after gaps (>500ms)
#define ACCEL_MAGNITUDE_MIN_G              0.25f  // Freefall boundary: ignore accel angle if below
#define ACCEL_MAGNITUDE_MAX_G              2.20f  // Dynamic acceleration boundary: ignore accel angle if above

// ==============================================================================
// 7. POSTURE CLASSIFICATION THRESHOLDS & HYSTERESIS (DEGREES & MS)
// ==============================================================================
// Prototype engineering thresholds (Not medical assessments)
#define POSTURE_SLOUCH_ENTER_DEG           15.0f // Pitch threshold to enter forward slouch
#define POSTURE_SLOUCH_EXIT_DEG            10.0f // Pitch threshold to return to neutral (5 deg hysteresis)
#define POSTURE_LEAN_ENTER_DEG             12.0f // Roll threshold (+/-) to enter lateral lean
#define POSTURE_LEAN_EXIT_DEG              8.0f  // Roll threshold (+/-) to return to neutral (4 deg hysteresis)
#define POSTURE_DWELL_TIME_MS              1500  // Must sustain candidate posture for 1.5s before state changes

// ==============================================================================
// 8. BLE GATT SERVER & TELEMETRY CONFIGURATION
// ==============================================================================
#define BLE_DEVICE_NAME                    "ESP32-PostureTracker"
#define BLE_SERVICE_UUID                   "19B10000-E8F2-537E-4F6C-D104768A1214"
#define BLE_CHAR_TELEMETRY_UUID            "19B10001-E8F2-537E-4F6C-D104768A1214"
#define BLE_CHAR_STATUS_UUID               "19B10002-E8F2-537E-4F6C-D104768A1214"

#define BLE_TELEMETRY_RATE_HZ              10    // 10 Hz telemetry notifications
#define BLE_TELEMETRY_PERIOD_MS            (1000 / BLE_TELEMETRY_RATE_HZ) // 100 ms interval
#define BLE_PROTOCOL_VERSION               0x01

// ==============================================================================
// 9. DAY 6: MOTION & WALKING DETECTION CONFIGURATION
// ==============================================================================
#define MOTION_STEP_ACCEL_THRESH_MPS2      1.80f // Peak dynamic acceleration threshold for step
#define MOTION_MIN_STEP_INTERVAL_MS        330   // Min interval between steps (~3.0 Hz max cadence)
#define MOTION_MAX_STEP_INTERVAL_MS        1200  // Max interval between steps (~0.83 Hz min cadence)
#define MOTION_CONFIRM_STEPS               2     // Number of rhythmic steps to enter WALKING
#define MOTION_COOLDOWN_MS                 1800  // Inactivity cooldown to exit WALKING -> STATIONARY
#define MOTION_ENERGY_UNCERTAIN_THRESH     18.0f // Variance threshold for erratic/uncertain motion
#define MOTION_ENERGY_WINDOW_SIZE          25    // 25 samples = 500 ms rolling window at 50 Hz

// ==============================================================================
// 10. DAY 6: POSTURE ALERT & ACTUATOR TIMING CONFIGURATION
// ==============================================================================
#define ALERT_SLOUCH_DWELL_MS              1500  // Dwell required in slouch/lean before firing alert
#define ALERT_COOLDOWN_MS                  3000  // Min cooldown between repeated alerts (anti-storm)
#define ALERT_ESCALATION_DWELL_MS          5000  // Escalate to DUAL alert after 5000 ms sustained slouch
#define ALERT_BUZZER_FREQ_HZ               2700  // Resonant buzzer audio frequency (Hz)
#define ALERT_BUZZER_DURATION_MS           200   // Tone pulse duration (ms)
#define ALERT_HAPTIC_DURATION_MS           300   // Vibration pulse duration (ms)

// Hardware GPIO pin definitions (for physical target; simulated when mocked)
#define PIN_BUZZER                         25
#define PIN_HAPTIC                         26


