/**
 * @file main.cpp
 * @brief ESP32 IMU Wearable Posture Tracker - Day 5 Phase 2 Entry Point
 * 
 * Integrated Architecture:
 *   1. MPU6050 50 Hz Hardware Acquisition (I2C SDA=21, SCL=22)
 *   2. Startup Stationary Calibration with Motion Rejection
 *   3. Complementary Filter Orientation Estimation (Pitch & Roll)
 *   4. Hysteresis & Dwell-Time Posture Classification (NEUTRAL, FORWARD_SLOUCH, LEFT/RIGHT_LEAN)
 *   5. Dual-Rate Non-Blocking Scheduling: 50 Hz IMU Pipeline + 10 Hz BLE GATT Telemetry Notifications
 */

#include <Arduino.h>
#include "config.h"
#include "types.h"
#include "imu/imu_driver.h"
#include "calibration/calibration.h"
#include "orientation/orientation_estimator.h"
#include "posture/posture_classifier.h"
#include "motion/motion_detector.h"
#include "actuator/actuator_controller.h"
#include "alert/alert_manager.h"
#include "ble/ble_service.h"

// Core pipeline modules
static ImuDriver imu;
static Calibrator calibrator(CALIBRATION_SAMPLE_COUNT, CALIBRATION_INTERVAL_MS, GravityReferenceAxis::AXIS_Z_POS);
static OrientationEstimator estimator(COMPLEMENTARY_FILTER_ALPHA_DEFAULT, MountingOrientation::UPRIGHT_BACK);
static PostureClassifier classifier;
static MotionDetector motion_detector;
static SimulatedActuatorHardware actuator_hw;
static ActuatorController actuator_ctrl(&actuator_hw);
static PostureAlertManager alert_mgr(&actuator_ctrl);
static BleServiceManager ble_mgr;

// Timing variables for non-blocking dual-rate schedulers
static uint32_t last_imu_sample_time_ms = 0;
static uint32_t last_ble_telemetry_time_ms = 0;
static uint32_t sample_counter = 0;

// Shared latest pipeline state
static OrientationAngles latest_angles = {0.0f, 0.0f, 0, false};
static PostureReading latest_posture = {PostureState::UNKNOWN, 0.0f, 0.0f, 0, 0, false};
static MotionReading latest_motion = {MotionState::STATIONARY, 0.0f, 0.0f, 0, 0, 0.0f};
static AlertEvent latest_alert_event = {0, AlertType::NONE, PostureState::UNKNOWN, 0, false, ""};
static bool imu_healthy = false;

void printBanner() {
    Serial.println();
    Serial.println(F("=============================================================="));
    Serial.println(F("  ESP32 IMU BLE POSTURE TRACKER - PHASE 2 (DAY 5)"));
    Serial.println(F("  Posture Estimation, Sensor Fusion & BLE GATT Telemetry"));
    Serial.println(F("=============================================================="));
    Serial.printf("Target IMU Sampling: %d Hz (Period: %lu ms)\n", TARGET_SAMPLING_RATE_HZ, (unsigned long)SAMPLING_PERIOD_MS);
    Serial.printf("Target BLE Telemetry: %d Hz (Period: %lu ms)\n", BLE_TELEMETRY_RATE_HZ, (unsigned long)BLE_TELEMETRY_PERIOD_MS);
    Serial.printf("Configured Pins: SDA=GPIO%d, SCL=GPIO%d\n", CONFIG_I2C_SDA_PIN, CONFIG_I2C_SCL_PIN);
    Serial.printf("BLE Device Name: %s\n", BLE_DEVICE_NAME);
    Serial.printf("BLE Service UUID: %s\n", BLE_SERVICE_UUID);
    Serial.println(F("--------------------------------------------------------------"));
}

void setup() {
    Serial.begin(115200);
    delay(1000); // Allow USB-UART bridge to settle

    printBanner();

    // 1. Initialize MPU6050
    Serial.println(F("[INIT] Initializing MPU6050 on I2C bus..."));
    ImuStatus init_status = imu.init(
        CONFIG_I2C_SDA_PIN,
        CONFIG_I2C_SCL_PIN,
        CONFIG_I2C_FREQ_HZ,
        AccelRange::RANGE_4G,
        GyroRange::RANGE_500_DPS,
        DlpfFilter::DLPF_44HZ,
        MPU6050_DEFAULT_SMPLRT_DIV
    );

    if (init_status != ImuStatus::OK) {
        Serial.printf("[ERROR] IMU initialization failed with code: %d\n", static_cast<int>(init_status));
        Serial.println(F("[DIAGNOSTIC] Check wiring: SDA->GPIO21, SCL->GPIO22, VCC->3V3, GND->GND"));
        imu_healthy = false;
    } else {
        imu_healthy = true;
        Serial.printf("[INIT] MPU6050 detected at address 0x%02X. Device identity verified.\n", imu.getI2CAddress());
        Serial.println(F("[INIT] Accelerometer Range: +/-4g (8192 LSB/g)"));
        Serial.println(F("[INIT] Gyroscope Range: +/-500 deg/s (65.5 LSB/(deg/s))"));
        Serial.println(F("[INIT] DLPF Filter: 44 Hz (DLPF_CFG = 3, Internal Gyro Rate = 1000 Hz)"));
        Serial.printf("[INIT] SMPLRT_DIV: %d -> Configured Sample Rate: %d Hz (1000 / (1 + %d))\n",
                      MPU6050_DEFAULT_SMPLRT_DIV,
                      MPU6050_DLPF_INTERNAL_SAMPLE_RATE_HZ / (1 + MPU6050_DEFAULT_SMPLRT_DIV),
                      MPU6050_DEFAULT_SMPLRT_DIV);

        // 2. Perform Startup Stationary Calibration
        Serial.println(F("[CALIB] Starting stationary calibration..."));
        Serial.printf("[CALIB] Collecting %d samples over ~%d ms. Keep sensor still!\n",
                      CALIBRATION_SAMPLE_COUNT, CALIBRATION_SAMPLE_COUNT * CALIBRATION_INTERVAL_MS);

        CalibrationStatus cal_status = calibrator.calibrate(imu);

        if (cal_status == CalibrationStatus::SUCCESS) {
            const CalibrationOffsets& off = calibrator.getOffsets();
            Serial.println(F("[CALIB] Calibration SUCCESSFUL!"));
            Serial.printf("[CALIB] Accel Biases (m/s^2): X=%.4f, Y=%.4f, Z=%.4f\n",
                          off.accel_bias_mps2[0], off.accel_bias_mps2[1], off.accel_bias_mps2[2]);
            Serial.printf("[CALIB] Gyro Biases (deg/s):   X=%.4f, Y=%.4f, Z=%.4f\n",
                          off.gyro_bias_deg_s[0], off.gyro_bias_deg_s[1], off.gyro_bias_deg_s[2]);
        } else if (cal_status == CalibrationStatus::ERR_MOTION_DETECTED) {
            Serial.println(F("[CALIB] ERROR: Motion detected during calibration window! Calibration rejected."));
            Serial.println(F("[CALIB] Operating in UNCALIBRATED mode. Re-run calibration while stationary."));
        } else {
            Serial.printf("[CALIB] ERROR: Calibration failed with status code: %d\n", static_cast<int>(cal_status));
        }
    }

    // 3. Initialize BLE GATT Server
    Serial.println(F("[BLE] Initializing BLE GATT Server and characteristics..."));
    if (ble_mgr.init(BLE_DEVICE_NAME)) {
        Serial.println(F("[BLE] BLE GATT Server active and advertising."));
    } else {
        Serial.println(F("[BLE] WARNING: BLE initialization failed or not supported in current host build."));
    }

    // Update initial Device Status
    BleDeviceStatusPayload initial_status = {
        BLE_PROTOCOL_VERSION,
        static_cast<uint8_t>(calibrator.getStatus() == CalibrationStatus::SUCCESS ? 1 : 0),
        static_cast<uint8_t>(calibrator.getStatus()),
        static_cast<uint8_t>(imu_healthy ? 1 : 0),
        static_cast<uint8_t>(PostureState::UNKNOWN),
        0
    };
    ble_mgr.updateDeviceStatus(initial_status, false);

    Serial.println(F("--------------------------------------------------------------"));
    Serial.println(F("Serial Telemetry CSV Format:"));
    Serial.println(F("timestamp_ms,ax,ay,az,gx,gy,gz,pitch_deg,roll_deg,posture,dwell_ms,ble_conn,valid"));
    Serial.println(F("--------------------------------------------------------------"));

    last_imu_sample_time_ms = millis();
    last_ble_telemetry_time_ms = millis();
}

void loop() {
    uint32_t current_time_ms = millis();

    // Service BLE background polling (reconnection / advertising management)
    ble_mgr.poll();

    // =========================================================================
    // 1. FAST NON-BLOCKING 50 HZ IMU SENSOR PIPELINE (every 20 ms)
    // =========================================================================
    if (current_time_ms - last_imu_sample_time_ms >= SAMPLING_PERIOD_MS) {
        last_imu_sample_time_ms = current_time_ms;
        sample_counter++;

        // A. Read raw sensor registers and convert to scaled SI units
        ImuScaledData scaled_data;
        ImuStatus status = imu.readScaled(scaled_data);
        imu_healthy = (status == ImuStatus::OK && scaled_data.valid);

        // B. Apply calibration bias subtraction
        ImuCalibratedData calibrated_data;
        calibrator.apply(scaled_data, calibrated_data);

        // C. Update orientation estimation (Complementary Filter)
        latest_angles = estimator.update(calibrated_data);

        // D. Update posture classification (Hysteresis & Dwell-Time Filter)
        latest_posture = classifier.update(latest_angles);

        // E. Day 6: Update walking & motion detector
        latest_motion = motion_detector.update(calibrated_data);

        // F. Day 6: Motion-aware posture alert manager & actuator control
        bool is_calibrated = (calibrator.getStatus() == CalibrationStatus::SUCCESS);
        alert_mgr.update(latest_posture, latest_motion, is_calibrated, &latest_alert_event);

        // G. Stream CSV telemetry to Serial
        Serial.printf("%lu,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%s,%lu,%d,%d,%d,%d\n",
                      (unsigned long)calibrated_data.timestamp_ms,
                      calibrated_data.ax_mps2,
                      calibrated_data.ay_mps2,
                      calibrated_data.az_mps2,
                      calibrated_data.gx_deg_s,
                      calibrated_data.gy_deg_s,
                      calibrated_data.gz_deg_s,
                      latest_posture.pitch_deg,
                      latest_posture.roll_deg,
                      PostureClassifier::stateToString(latest_posture.state),
                      (unsigned long)latest_posture.dwell_time_ms,
                      static_cast<int>(latest_motion.state),
                      static_cast<int>(alert_mgr.getCurrentAlertType()),
                      ble_mgr.isClientConnected() ? 1 : 0,
                      latest_posture.valid ? 1 : 0);

        // H. Deterministic fault recovery
        if (status == ImuStatus::ERR_DISCONNECTED) {
            if (sample_counter % (50 * 2) == 0) {
                Serial.println(F("[FAULT] Sensor disconnected. Attempting I2C recovery..."));
                imu.init();
                estimator.reset();
                classifier.reset();
                motion_detector.reset();
                alert_mgr.reset();
            }
        }
    }

    // =========================================================================
    // 2. NON-BLOCKING 10 HZ BLE GATT TELEMETRY NOTIFICATION (every 100 ms)
    // =========================================================================
    if (current_time_ms - last_ble_telemetry_time_ms >= BLE_TELEMETRY_PERIOD_MS) {
        last_ble_telemetry_time_ms = current_time_ms;

        // Build 14-byte packed binary telemetry payload
        BleTelemetryPayload telem_payload;
        telem_payload.version            = BLE_PROTOCOL_VERSION;
        telem_payload.timestamp_ms       = latest_posture.timestamp_ms;
        telem_payload.pitch_centi_deg    = static_cast<int16_t>(roundf(latest_posture.pitch_deg * 100.0f));
        telem_payload.roll_centi_deg     = static_cast<int16_t>(roundf(latest_posture.roll_deg * 100.0f));
        telem_payload.posture_state      = static_cast<uint8_t>(latest_posture.state);
        telem_payload.sensor_valid       = latest_posture.valid ? 1 : 0;
        telem_payload.calibration_status = static_cast<uint8_t>(calibrator.getStatus());
        telem_payload.sequence_id        = ble_mgr.getNextSequenceId();

        // Transmit notification if BLE client is connected and subscribed
        ble_mgr.notifyTelemetry(telem_payload);

        // Update 6-byte device status characteristic
        BleDeviceStatusPayload status_payload;
        status_payload.version               = BLE_PROTOCOL_VERSION;
        status_payload.device_ready          = (calibrator.getStatus() == CalibrationStatus::SUCCESS && imu_healthy) ? 1 : 0;
        status_payload.calibration_status    = static_cast<uint8_t>(calibrator.getStatus());
        status_payload.imu_connected         = imu_healthy ? 1 : 0;
        status_payload.current_posture_state = static_cast<uint8_t>(latest_posture.state);
        status_payload.ble_client_connected  = ble_mgr.isClientConnected() ? 1 : 0;

        ble_mgr.updateDeviceStatus(status_payload, false);
    }
}
