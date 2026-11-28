#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../include/types.h"
#include "../include/config.h"
#include "../actuator/actuator_controller.h"

/**
 * @file alert_manager.h
 * @brief Motion-aware posture alert manager with walking suppression and cooldowns.
 */

struct AlertManagerConfig {
    uint32_t slouch_alert_dwell_ms = ALERT_SLOUCH_DWELL_MS;
    uint32_t alert_cooldown_ms = ALERT_COOLDOWN_MS;
    uint32_t escalation_dwell_ms = ALERT_ESCALATION_DWELL_MS;
    AlertType default_alert_type = AlertType::BUZZER;
    bool enabled = true;
};

class PostureAlertManager {
public:
    explicit PostureAlertManager(ActuatorController* actuator, const AlertManagerConfig& config = AlertManagerConfig());

    void reset();
    bool update(const PostureReading& posture, const MotionReading& motion, bool calibrated, AlertEvent* out_event = nullptr);

    AlertType getCurrentAlertType() const { return _current_alert_type; }
    uint32_t getLastAlertTimeMs() const { return _last_alert_time_ms; }
    static bool isAbnormal(PostureState state);

private:
    ActuatorController* _actuator;
    AlertManagerConfig _config;
    uint32_t _last_alert_time_ms;
    bool _has_last_alert_time;
    AlertType _current_alert_type;
    MotionState _last_motion_state;
    uint32_t _stationary_slouch_start_ms;
    bool _has_stationary_slouch_start;
};
