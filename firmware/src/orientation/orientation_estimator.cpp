#include "orientation_estimator.h"
#include <math.h>

static inline bool isFiniteFloat(float val) {
    return !isnan(val) && !isinf(val);
}

static inline float clampAngle(float angle, float min_val, float max_val) {
    if (angle < min_val) return min_val;
    if (angle > max_val) return max_val;
    return angle;
}

OrientationEstimator::OrientationEstimator(float alpha, MountingOrientation orientation)
    : _alpha(alpha),
      _orientation(orientation),
      _pitch_deg(0.0f),
      _roll_deg(0.0f),
      _last_timestamp_ms(0),
      _initialized(false),
      _last_valid(false) {
    if (_alpha < COMPLEMENTARY_FILTER_ALPHA_MIN || _alpha > COMPLEMENTARY_FILTER_ALPHA_MAX) {
        _alpha = COMPLEMENTARY_FILTER_ALPHA_DEFAULT;
    }
}

void OrientationEstimator::reset() {
    _pitch_deg = 0.0f;
    _roll_deg = 0.0f;
    _last_timestamp_ms = 0;
    _initialized = false;
    _last_valid = false;
}

bool OrientationEstimator::setAlpha(float alpha) {
    if (alpha >= COMPLEMENTARY_FILTER_ALPHA_MIN && alpha <= COMPLEMENTARY_FILTER_ALPHA_MAX) {
        _alpha = alpha;
        return true;
    }
    return false;
}

float OrientationEstimator::getAlpha() const {
    return _alpha;
}

void OrientationEstimator::setMountingOrientation(MountingOrientation orientation) {
    _orientation = orientation;
    reset();
}

MountingOrientation OrientationEstimator::getMountingOrientation() const {
    return _orientation;
}

bool OrientationEstimator::isInitialized() const {
    return _initialized;
}

OrientationAngles OrientationEstimator::getAngles() const {
    return {_pitch_deg, _roll_deg, _last_timestamp_ms, _initialized && _last_valid};
}

void OrientationEstimator::computeAccelAngles(float ax, float ay, float az, float& pitch_deg, float& roll_deg) const {
    if (_orientation == MountingOrientation::UPRIGHT_BACK) {
        // Vertical spine mounting: +Y cranial (up), +Z posterior (back), +X right lateral.
        // Standing neutral: ax=0, ay=+g, az=0 -> pitch=0, roll=0.
        // Forward slouch (flexion): torso tilts forward -> gravity tilts into +Z -> az > 0, pitch > 0.
        pitch_deg = atan2f(az, ay) * RAD_TO_DEG_FACTOR;
        // Lateral tilt: right lean -> ax > 0, roll > 0; left lean -> ax < 0, roll < 0.
        float norm_yz = sqrtf(ay * ay + az * az);
        roll_deg = atan2f(ax, norm_yz) * RAD_TO_DEG_FACTOR;
    } else {
        // Flat bench mounting: +Z opposing gravity (up), +Y forward, +X right.
        // Flat neutral: ax=0, ay=0, az=+g -> pitch=0, roll=0.
        pitch_deg = atan2f(-ay, az) * RAD_TO_DEG_FACTOR;
        roll_deg  = atan2f(ax, az) * RAD_TO_DEG_FACTOR;
    }
}

void OrientationEstimator::reinitialize(const ImuCalibratedData& sample) {
    if (!sample.valid ||
        !isFiniteFloat(sample.ax_mps2) || !isFiniteFloat(sample.ay_mps2) || !isFiniteFloat(sample.az_mps2)) {
        return;
    }
    computeAccelAngles(sample.ax_mps2, sample.ay_mps2, sample.az_mps2, _pitch_deg, _roll_deg);
    _last_timestamp_ms = sample.timestamp_ms;
    _initialized = true;
    _last_valid = true;
}

OrientationAngles OrientationEstimator::update(const ImuCalibratedData& sample) {
    OrientationAngles result;
    result.timestamp_ms = sample.timestamp_ms;
    result.pitch_deg = _pitch_deg;
    result.roll_deg = _roll_deg;
    result.valid = false;

    // 1. Validate sample integrity
    if (!sample.valid ||
        !isFiniteFloat(sample.ax_mps2) || !isFiniteFloat(sample.ay_mps2) || !isFiniteFloat(sample.az_mps2) ||
        !isFiniteFloat(sample.gx_deg_s) || !isFiniteFloat(sample.gy_deg_s) || !isFiniteFloat(sample.gz_deg_s)) {
        _last_valid = false;
        return result;
    }

    // 2. Compute static accelerometer angle references
    float accel_pitch = 0.0f;
    float accel_roll = 0.0f;
    computeAccelAngles(sample.ax_mps2, sample.ay_mps2, sample.az_mps2, accel_pitch, accel_roll);

    // 3. Handle initialization or post-disconnection recovery
    if (!_initialized) {
        _pitch_deg = accel_pitch;
        _roll_deg = accel_roll;
        _last_timestamp_ms = sample.timestamp_ms;
        _initialized = true;
        _last_valid = true;
        result.pitch_deg = _pitch_deg;
        result.roll_deg = _roll_deg;
        result.valid = true;
        return result;
    }

    // 4. Calculate elapsed time dt and guard against negative/overflow or large gaps
    float dt = 0.0f;
    if (sample.timestamp_ms >= _last_timestamp_ms) {
        dt = static_cast<float>(sample.timestamp_ms - _last_timestamp_ms) / 1000.0f;
    } else {
        // Timer wrapped or non-monotonic
        dt = 0.0f;
    }

    // Gap protection: if sampling stalled (> 500 ms) or backwards, re-seed filter
    if (dt <= 0.0f || dt > ORIENTATION_MAX_DT_SEC) {
        _pitch_deg = accel_pitch;
        _roll_deg = accel_roll;
        _last_timestamp_ms = sample.timestamp_ms;
        _last_valid = true;
        result.pitch_deg = _pitch_deg;
        result.roll_deg = _roll_deg;
        result.valid = true;
        return result;
    }

    _last_timestamp_ms = sample.timestamp_ms;

    // 5. Select axis angular velocities based on mounting convention
    float gyro_pitch_rate = 0.0f;
    float gyro_roll_rate = 0.0f;

    if (_orientation == MountingOrientation::UPRIGHT_BACK) {
        // Pitch: rotation around lateral X-axis. Forward flexion is +gx.
        gyro_pitch_rate = sample.gx_deg_s;
        // Roll: lateral tilt around sagittal/posterior Z-axis. Right tilt is +gz.
        gyro_roll_rate = sample.gz_deg_s;
    } else {
        // Flat bench: pitch rate is gx, roll rate is gy.
        gyro_pitch_rate = sample.gx_deg_s;
        gyro_roll_rate = sample.gy_deg_s;
    }

    // 6. Check total acceleration magnitude to suppress linear acceleration disturbances
    float accel_norm_sq = (sample.ax_mps2 * sample.ax_mps2 +
                           sample.ay_mps2 * sample.ay_mps2 +
                           sample.az_mps2 * sample.az_mps2);
    float accel_mag_g = sqrtf(accel_norm_sq) / GRAVITY_STANDARD_MPS2;

    // Complementary filter fusion
    if (accel_mag_g < ACCEL_MAGNITUDE_MIN_G || accel_mag_g > ACCEL_MAGNITUDE_MAX_G) {
        // Significant dynamic acceleration (freefall or impact): rely purely on gyro integration
        _pitch_deg += gyro_pitch_rate * dt;
        _roll_deg += gyro_roll_rate * dt;
    } else {
        // Normal condition: fuse high-frequency gyro with low-frequency gravity vector
        _pitch_deg = _alpha * (_pitch_deg + gyro_pitch_rate * dt) + (1.0f - _alpha) * accel_pitch;
        _roll_deg  = _alpha * (_roll_deg + gyro_roll_rate * dt) + (1.0f - _alpha) * accel_roll;
    }

    // 7. Numerical bounds clamping and sanity checks
    if (!isFiniteFloat(_pitch_deg) || !isFiniteFloat(_roll_deg)) {
        _pitch_deg = accel_pitch;
        _roll_deg = accel_roll;
    }

    _pitch_deg = clampAngle(_pitch_deg, -90.0f, 90.0f);
    _roll_deg  = clampAngle(_roll_deg, -180.0f, 180.0f);

    _last_valid = true;
    result.pitch_deg = _pitch_deg;
    result.roll_deg = _roll_deg;
    result.valid = true;
    return result;
}
