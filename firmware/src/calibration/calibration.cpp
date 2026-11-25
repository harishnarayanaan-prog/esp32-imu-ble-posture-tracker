#include "calibration.h"
#include <Arduino.h>

Calibrator::Calibrator(uint16_t sample_count,
                       uint16_t interval_ms,
                       GravityReferenceAxis ref_axis)
    : _sample_count(sample_count),
      _interval_ms(interval_ms),
      _ref_axis(ref_axis),
      _max_accel_var(CALIB_MAX_ACCEL_VAR_MPS4),
      _max_gyro_var(CALIB_MAX_GYRO_VAR_DEG2S2),
      _status(CalibrationStatus::UNCALIBRATED) {
    _offsets = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, false};
}

CalibrationStatus Calibrator::calibrate(ImuDriver& imu) {
    if (!imu.isConnected()) {
        _status = CalibrationStatus::ERR_SENSOR_TIMEOUT;
        return _status;
    }

    _status = CalibrationStatus::IN_PROGRESS;

    // Use Welford's algorithm for numerically stable, single-pass computation of
    // mean and variance with zero dynamic memory allocation.
    double mean_a[3] = {0.0, 0.0, 0.0};
    double M2_a[3]   = {0.0, 0.0, 0.0};
    double mean_g[3] = {0.0, 0.0, 0.0};
    double M2_g[3]   = {0.0, 0.0, 0.0};

    uint16_t valid_samples = 0;

    for (uint16_t i = 0; i < _sample_count; ++i) {
        ImuScaledData sample;
        ImuStatus read_status = imu.readScaled(sample);

        if (read_status != ImuStatus::OK || !sample.valid) {
            _status = CalibrationStatus::ERR_HARDWARE_FAULT;
            return _status;
        }

        valid_samples++;
        double a_val[3] = {sample.ax_mps2, sample.ay_mps2, sample.az_mps2};
        double g_val[3] = {sample.gx_deg_s, sample.gy_deg_s, sample.gz_deg_s};

        for (int axis = 0; axis < 3; ++axis) {
            // Welford update for acceleration
            double delta_a = a_val[axis] - mean_a[axis];
            mean_a[axis] += delta_a / valid_samples;
            double delta2_a = a_val[axis] - mean_a[axis];
            M2_a[axis] += delta_a * delta2_a;

            // Welford update for gyroscope
            double delta_g = g_val[axis] - mean_g[axis];
            mean_g[axis] += delta_g / valid_samples;
            double delta2_g = g_val[axis] - mean_g[axis];
            M2_g[axis] += delta_g * delta2_g;
        }

        delay(_interval_ms);
    }

    if (valid_samples < 10) {
        _status = CalibrationStatus::ERR_SENSOR_TIMEOUT;
        return _status;
    }

    // Compute sample variances: s^2 = M2 / (N - 1)
    float accel_var[3];
    float gyro_var[3];
    bool excessive_motion = false;

    for (int axis = 0; axis < 3; ++axis) {
        accel_var[axis] = static_cast<float>(M2_a[axis] / (valid_samples - 1));
        gyro_var[axis]  = static_cast<float>(M2_g[axis] / (valid_samples - 1));

        _offsets.accel_var_mps4[axis] = accel_var[axis];
        _offsets.gyro_var_deg2s2[axis] = gyro_var[axis];

        if (accel_var[axis] > _max_accel_var || gyro_var[axis] > _max_gyro_var) {
            excessive_motion = true;
        }
    }

    // Motion detection check: if sensor moved, reject calibration
    if (excessive_motion) {
        _status = CalibrationStatus::ERR_MOTION_DETECTED;
        _offsets.is_calibrated = false;
        return _status;
    }

    // Stationary test passed. Determine expected gravity vector based on orientation.
    float expected_gravity[3] = {0.0f, 0.0f, 0.0f};
    getExpectedGravityVector(expected_gravity);

    // Compute accelerometer offset: measured_mean - expected_gravity
    // Compute gyroscope zero-rate bias: measured_mean - 0.0
    for (int axis = 0; axis < 3; ++axis) {
        _offsets.accel_bias_mps2[axis] = static_cast<float>(mean_a[axis]) - expected_gravity[axis];
        _offsets.gyro_bias_deg_s[axis] = static_cast<float>(mean_g[axis]);
    }

    _offsets.is_calibrated = true;
    _status = CalibrationStatus::SUCCESS;
    return _status;
}

void Calibrator::apply(const ImuScaledData& in, ImuCalibratedData& out) const {
    out.timestamp_ms = in.timestamp_ms;
    out.valid = in.valid;
    out.calibration_status = _status;
    out.temp_c = in.temp_c;

    if (!in.valid) {
        out.ax_mps2 = 0.0f;
        out.ay_mps2 = 0.0f;
        out.az_mps2 = 0.0f;
        out.gx_deg_s = 0.0f;
        out.gy_deg_s = 0.0f;
        out.gz_deg_s = 0.0f;
        return;
    }

    if (_offsets.is_calibrated) {
        out.ax_mps2 = in.ax_mps2 - _offsets.accel_bias_mps2[0];
        out.ay_mps2 = in.ay_mps2 - _offsets.accel_bias_mps2[1];
        out.az_mps2 = in.az_mps2 - _offsets.accel_bias_mps2[2];
        out.gx_deg_s = in.gx_deg_s - _offsets.gyro_bias_deg_s[0];
        out.gy_deg_s = in.gy_deg_s - _offsets.gyro_bias_deg_s[1];
        out.gz_deg_s = in.gz_deg_s - _offsets.gyro_bias_deg_s[2];
    } else {
        // Fall back to uncalibrated data if calibration has not been performed
        out.ax_mps2 = in.ax_mps2;
        out.ay_mps2 = in.ay_mps2;
        out.az_mps2 = in.az_mps2;
        out.gx_deg_s = in.gx_deg_s;
        out.gy_deg_s = in.gy_deg_s;
        out.gz_deg_s = in.gz_deg_s;
    }
}

const CalibrationOffsets& Calibrator::getOffsets() const {
    return _offsets;
}

void Calibrator::setOffsets(const CalibrationOffsets& offsets) {
    _offsets = offsets;
    if (_offsets.is_calibrated) {
        _status = CalibrationStatus::SUCCESS;
    }
}

void Calibrator::setGravityReferenceAxis(GravityReferenceAxis axis) {
    _ref_axis = axis;
}

void Calibrator::setMotionThresholds(float max_accel_var, float max_gyro_var) {
    _max_accel_var = max_accel_var;
    _max_gyro_var = max_gyro_var;
}

CalibrationStatus Calibrator::getStatus() const {
    return _status;
}

void Calibrator::getExpectedGravityVector(float grav[3]) const {
    grav[0] = 0.0f;
    grav[1] = 0.0f;
    grav[2] = 0.0f;

    switch (_ref_axis) {
        case GravityReferenceAxis::AXIS_Z_POS:
            grav[2] = GRAVITY_STANDARD_MPS2;
            break;
        case GravityReferenceAxis::AXIS_Z_NEG:
            grav[2] = -GRAVITY_STANDARD_MPS2;
            break;
        case GravityReferenceAxis::AXIS_Y_POS:
            grav[1] = GRAVITY_STANDARD_MPS2;
            break;
        case GravityReferenceAxis::AXIS_Y_NEG:
            grav[1] = -GRAVITY_STANDARD_MPS2;
            break;
        case GravityReferenceAxis::AXIS_X_POS:
            grav[0] = GRAVITY_STANDARD_MPS2;
            break;
        case GravityReferenceAxis::AXIS_X_NEG:
            grav[0] = -GRAVITY_STANDARD_MPS2;
            break;
    }
}
