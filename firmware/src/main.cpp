/**
 * @file main.cpp
 * @brief ESP32 IMU Wearable Posture Tracker - Day 4 Phase 1 Entry Point
 * 
 * Implements I2C sensor initialization, startup calibration with stationarity validation,
 * 50 Hz monotonic sampling loop, and structured telemetry reporting.
 */

#include <Arduino.h>
#include "config.h"
#include "types.h"
#include "imu/imu_driver.h"
#include "calibration/calibration.h"

// Hardware driver and calibration objects
static ImuDriver imu;
static Calibrator calibrator(CALIBRATION_SAMPLE_COUNT, CALIBRATION_INTERVAL_MS, GravityReferenceAxis::AXIS_Z_POS);

// Loop timing variables
static uint32_t last_sample_time_ms = 0;
static uint32_t sample_counter = 0;

void printBanner() {
    Serial.println();
    Serial.println(F("=============================================================="));
    Serial.println(F("  ESP32 IMU BLE POSTURE TRACKER - PHASE 1 (DAY 4)"));
    Serial.println(F("  Wearable Sensor Platform: IMU Acquisition & Calibration"));
    Serial.println(F("=============================================================="));
    Serial.printf("Target Frequency: %d Hz (Interval: %lu ms)\n", TARGET_SAMPLING_RATE_HZ, (unsigned long)SAMPLING_PERIOD_MS);
    Serial.printf("Configured Pins: SDA=GPIO%d, SCL=GPIO%d\n", CONFIG_I2C_SDA_PIN, CONFIG_I2C_SCL_PIN);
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
        Serial.println(F("[DIAGNOSTIC] If AD0 is high, address 0x69 will be probed automatically."));
        // Stay in loop but report error
    } else {
        Serial.printf("[INIT] MPU6050 detected at address 0x%02X. Device identity verified.\n", imu.getI2CAddress());
        Serial.println(F("[INIT] Accelerometer Range: +/-4g (8192 LSB/g)"));
        Serial.println(F("[INIT] Gyroscope Range: +/-500 deg/s (65.5 LSB/(deg/s))"));
        Serial.println(F("[INIT] DLPF Filter: 44 Hz (DLPF_CFG = 3, Internal Gyro Rate = 1000 Hz)"));
        Serial.printf("[INIT] SMPLRT_DIV: %d -> Configured Sample Rate: %d Hz (1000 / (1 + %d))\n",
                      MPU6050_DEFAULT_SMPLRT_DIV,
                      MPU6050_DLPF_INTERNAL_SAMPLE_RATE_HZ / (1 + MPU6050_DEFAULT_SMPLRT_DIV),
                      MPU6050_DEFAULT_SMPLRT_DIV);

        // 2. Perform Startup Calibration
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
            Serial.printf("[CALIB] Accel Variances:      X=%.5f, Y=%.5f, Z=%.5f\n",
                          off.accel_var_mps4[0], off.accel_var_mps4[1], off.accel_var_mps4[2]);
            Serial.printf("[CALIB] Gyro Variances:       X=%.5f, Y=%.5f, Z=%.5f\n",
                          off.gyro_var_deg2s2[0], off.gyro_var_deg2s2[1], off.gyro_var_deg2s2[2]);
        } else if (cal_status == CalibrationStatus::ERR_MOTION_DETECTED) {
            Serial.println(F("[CALIB] ERROR: Motion detected during calibration window! Calibration rejected."));
            Serial.println(F("[CALIB] Operating in UNCALIBRATED mode. Re-run calibration while stationary."));
        } else {
            Serial.printf("[CALIB] ERROR: Calibration failed with status code: %d\n", static_cast<int>(cal_status));
        }
    }

    Serial.println(F("--------------------------------------------------------------"));
    Serial.println(F("Telemetry format: timestamp_ms,ax_mps2,ay_mps2,az_mps2,gx_dps,gy_dps,gz_dps,temp_c,cal_status,valid"));
    Serial.println(F("--------------------------------------------------------------"));
    last_sample_time_ms = millis();
}

void loop() {
    uint32_t current_time_ms = millis();

    // Enforce strict 50 Hz monotonic sampling schedule (20 ms period)
    if (current_time_ms - last_sample_time_ms >= SAMPLING_PERIOD_MS) {
        last_sample_time_ms = current_time_ms;
        sample_counter++;

        ImuScaledData scaled_data;
        ImuStatus status = imu.readScaled(scaled_data);

        ImuCalibratedData calibrated_data;
        calibrator.apply(scaled_data, calibrated_data);

        // Stream structured telemetry line
        Serial.printf("%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%d,%d\n",
                      (unsigned long)calibrated_data.timestamp_ms,
                      calibrated_data.ax_mps2,
                      calibrated_data.ay_mps2,
                      calibrated_data.az_mps2,
                      calibrated_data.gx_deg_s,
                      calibrated_data.gy_deg_s,
                      calibrated_data.gz_deg_s,
                      calibrated_data.temp_c,
                      static_cast<int>(calibrated_data.calibration_status),
                      calibrated_data.valid ? 1 : 0);

        if (status == ImuStatus::ERR_DISCONNECTED) {
            // Heartbeat check for disconnected sensor: attempt reinitialization every 2 seconds
            if (sample_counter % (50 * 2) == 0) {
                Serial.println(F("[FAULT] Sensor disconnected. Attempting I2C recovery..."));
                imu.init();
            }
        }
    }
}
