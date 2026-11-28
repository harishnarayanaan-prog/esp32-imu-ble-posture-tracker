#include "motion_detector.h"

MotionDetector::MotionDetector(const MotionConfig& config)
    : _config(config) {
    reset();
}

void MotionDetector::reset() {
    _state = MotionState::STATIONARY;
    _total_steps = 0;
    _consecutive_steps = 0;
    _last_step_time_ms = 0;
    _has_last_step_time = false;
    _last_timestamp_ms = 0;
    _has_last_timestamp = false;
    _cadence_hz = 0.0f;
    _prev_dyn_accel = 0.0f;
    _prev_prev_dyn_accel = 0.0f;
    _last_sample_time_ms = 0;
    _has_last_sample_time = false;
    _energy_head = 0;
    _energy_count = 0;
    for (uint8_t i = 0; i < MOTION_ENERGY_WINDOW_SIZE; ++i) {
        _energy_window[i] = 0.0f;
    }
}

MotionReading MotionDetector::update(const ImuCalibratedData& imu_reading) {
    uint32_t t_ms = imu_reading.timestamp_ms;

    if (!imu_reading.valid) {
        return {
            MotionState::MOTION_UNCERTAIN,
            0.0f,
            0.0f,
            _total_steps,
            t_ms,
            0.0f
        };
    }

    // Gap protection
    if (_has_last_timestamp && (t_ms > _last_timestamp_ms) && 
        (t_ms - _last_timestamp_ms > _config.timestamp_gap_thresh_ms)) {
        _consecutive_steps = 0;
        _has_last_step_time = false;
        _state = MotionState::STATIONARY;
        _cadence_hz = 0.0f;
        _energy_count = 0;
        _energy_head = 0;
    }

    _last_timestamp_ms = t_ms;
    _has_last_timestamp = true;

    // Dynamic acceleration: ||a|| - g
    float norm_a = sqrtf(imu_reading.ax_mps2 * imu_reading.ax_mps2 +
                         imu_reading.ay_mps2 * imu_reading.ay_mps2 +
                         imu_reading.az_mps2 * imu_reading.az_mps2);
    float dyn_accel = fabsf(norm_a - _config.gravity_mps2);

    // Rolling variance / energy
    _energy_window[_energy_head] = dyn_accel;
    _energy_head = (_energy_head + 1) % MOTION_ENERGY_WINDOW_SIZE;
    if (_energy_count < MOTION_ENERGY_WINDOW_SIZE) {
        _energy_count++;
    }

    float mean_energy = 0.0f;
    for (uint8_t i = 0; i < _energy_count; ++i) {
        mean_energy += _energy_window[i];
    }
    mean_energy /= (float)_energy_count;

    float var_energy = 0.0f;
    for (uint8_t i = 0; i < _energy_count; ++i) {
        float diff = _energy_window[i] - mean_energy;
        var_energy += diff * diff;
    }
    var_energy /= (float)_energy_count;

    // Peak detection
    if (_prev_dyn_accel > _config.step_accel_threshold &&
        _prev_dyn_accel >= _prev_prev_dyn_accel &&
        _prev_dyn_accel >= dyn_accel) {
        
        uint32_t peak_time_ms = _has_last_sample_time ? _last_sample_time_ms : t_ms;

        if (!_has_last_step_time) {
            _consecutive_steps = 1;
            _last_step_time_ms = peak_time_ms;
            _has_last_step_time = true;
            _total_steps++;
        } else {
            uint32_t interval_ms = (peak_time_ms >= _last_step_time_ms)
                                   ? (peak_time_ms - _last_step_time_ms)
                                   : 0;

            if (interval_ms >= _config.min_step_interval_ms && interval_ms <= _config.max_step_interval_ms) {
                _consecutive_steps++;
                _total_steps++;
                if (interval_ms > 0) {
                    _cadence_hz = 1000.0f / (float)interval_ms;
                }
                _last_step_time_ms = peak_time_ms;
            } else if (interval_ms > _config.max_step_interval_ms) {
                _consecutive_steps = 1;
                _total_steps++;
                _last_step_time_ms = peak_time_ms;
            }
        }
    }

    // State transition logic
    if (_consecutive_steps >= _config.confirm_steps) {
        if (_has_last_step_time && (t_ms >= _last_step_time_ms) &&
            (t_ms - _last_step_time_ms > _config.cooldown_ms)) {
            _state = MotionState::STATIONARY;
            _cadence_hz = 0.0f;
            _consecutive_steps = 0;
        } else {
            _state = MotionState::WALKING;
        }
    } else {
        if (var_energy > _config.motion_energy_uncertain_thresh) {
            _state = MotionState::MOTION_UNCERTAIN;
        } else {
            _state = MotionState::STATIONARY;
            _cadence_hz = 0.0f;
        }
    }

    _prev_prev_dyn_accel = _prev_dyn_accel;
    _prev_dyn_accel = dyn_accel;
    _last_sample_time_ms = t_ms;
    _has_last_sample_time = true;

    return {
        _state,
        dyn_accel,
        (_state == MotionState::WALKING) ? _cadence_hz : 0.0f,
        _total_steps,
        t_ms,
        var_energy
    };
}
