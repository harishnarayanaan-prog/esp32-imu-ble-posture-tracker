#pragma once

#include "config.h"
#include "types.h"
#include "imu/imu_driver.h"

/**
 * @class Calibrator
 * @brief Manages stationary calibration routine for accelerometer and gyroscope.
 * 
 * Computes zero-rate biases for the gyroscope and offset biases for the accelerometer
 * while isolating 1.0g gravity along a selected reference axis.
 * Validates that the device was truly stationary during the entire sampling window
 * by calculating sample variances; rejects calibration if motion is detected.
 */
class Calibrator {
public:
    Calibrator(uint16_t sample_count = CALIBRATION_SAMPLE_COUNT,
               uint16_t interval_ms = CALIBRATION_INTERVAL_MS,
               GravityReferenceAxis ref_axis = GravityReferenceAxis::AXIS_Z_POS);

    /**
     * @brief Execute stationary calibration sequence.
     * @param imu Active ImuDriver instance to sample from.
     * @return CalibrationStatus SUCCESS if calibrated, or error code on failure.
     */
    CalibrationStatus calibrate(ImuDriver& imu);

    /**
     * @brief Apply calibrated biases to incoming scaled IMU sample.
     * @param in Input uncalibrated scaled data.
     * @param[out] out Output calibrated data with biases removed.
     */
    void apply(const ImuScaledData& in, ImuCalibratedData& out) const;

    /**
     * @brief Get active calibration offsets and variances.
     */
    const CalibrationOffsets& getOffsets() const;

    /**
     * @brief Manually set calibration offsets (e.g. loaded from NVS/flash).
     */
    void setOffsets(const CalibrationOffsets& offsets);

    /**
     * @brief Set expected gravity reference axis for calibration posture.
     */
    void setGravityReferenceAxis(GravityReferenceAxis axis);

    /**
     * @brief Set motion rejection thresholds.
     * @param max_accel_var Max allowable acceleration variance in (m/s^2)^2
     * @param max_gyro_var Max allowable angular velocity variance in (deg/s)^2
     */
    void setMotionThresholds(float max_accel_var, float max_gyro_var);

    /**
     * @brief Get current calibration state.
     */
    CalibrationStatus getStatus() const;

private:
    uint16_t _sample_count;
    uint16_t _interval_ms;
    GravityReferenceAxis _ref_axis;
    float _max_accel_var;
    float _max_gyro_var;

    CalibrationOffsets _offsets;
    CalibrationStatus _status;

    void getExpectedGravityVector(float grav[3]) const;
};
