#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "../include/types.h"
#include "../include/config.h"

/**
 * @file motion_detector.h
 * @brief Walking and motion detection engine for upper thoracic IMU.
 */

struct MotionConfig {
    float gravity_mps2 = GRAVITY_STANDARD_MPS2;
    float step_accel_threshold = MOTION_STEP_ACCEL_THRESH_MPS2;
    uint32_t min_step_interval_ms = MOTION_MIN_STEP_INTERVAL_MS;
    uint32_t max_step_interval_ms = MOTION_MAX_STEP_INTERVAL_MS;
    uint8_t confirm_steps = MOTION_CONFIRM_STEPS;
    uint32_t cooldown_ms = MOTION_COOLDOWN_MS;
    float motion_energy_uncertain_thresh = MOTION_ENERGY_UNCERTAIN_THRESH;
    uint32_t timestamp_gap_thresh_ms = 500;
};

class MotionDetector {
public:
    explicit MotionDetector(const MotionConfig& config = MotionConfig());

    void reset();
    MotionReading update(const ImuCalibratedData& imu_reading);

    MotionState getState() const { return _state; }
    uint32_t getTotalSteps() const { return _total_steps; }
    float getCadenceHz() const { return (_state == MotionState::WALKING) ? _cadence_hz : 0.0f; }

private:
    MotionConfig _config;
    MotionState _state;
    uint32_t _total_steps;
    uint8_t _consecutive_steps;
    uint32_t _last_step_time_ms;
    bool _has_last_step_time;
    uint32_t _last_timestamp_ms;
    bool _has_last_timestamp;
    float _cadence_hz;

    // Peak tracking
    float _prev_dyn_accel;
    float _prev_prev_dyn_accel;
    uint32_t _last_sample_time_ms;
    bool _has_last_sample_time;

    // Rolling energy buffer
    float _energy_window[MOTION_ENERGY_WINDOW_SIZE];
    uint8_t _energy_head;
    uint8_t _energy_count;
};
