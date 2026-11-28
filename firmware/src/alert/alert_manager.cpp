#include "alert_manager.h"

PostureAlertManager::PostureAlertManager(ActuatorController* actuator, const AlertManagerConfig& config)
    : _actuator(actuator), _config(config) {
    reset();
}

void PostureAlertManager::reset() {
    _last_alert_time_ms = 0;
    _has_last_alert_time = false;
    _current_alert_type = AlertType::NONE;
    _last_motion_state = MotionState::STATIONARY;
    _stationary_slouch_start_ms = 0;
    _has_stationary_slouch_start = false;
}

bool PostureAlertManager::isAbnormal(PostureState state) {
    return (state == PostureState::FORWARD_SLOUCH ||
            state == PostureState::LEFT_LEAN ||
            state == PostureState::RIGHT_LEAN);
}

bool PostureAlertManager::update(
    const PostureReading& posture,
    const MotionReading& motion,
    bool calibrated,
    AlertEvent* out_event
) {
    uint32_t t_ms = posture.timestamp_ms;
    if (_actuator) {
        _actuator->updateTimers(t_ms);
    }

    // Fail-safe: uncalibrated, disabled, or invalid sensor reading
    if (!calibrated || !_config.enabled || !posture.valid) {
        _current_alert_type = AlertType::NONE;
        _has_stationary_slouch_start = false;
        return false;
    }

    // Walking detected: strictly suppress and reset dwell
    if (motion.state == MotionState::WALKING) {
        _has_stationary_slouch_start = false;
        _last_motion_state = motion.state;
        if (out_event && isAbnormal(posture.state)) {
            out_event->timestamp_ms = t_ms;
            out_event->alert_type = AlertType::NONE;
            out_event->posture_state = posture.state;
            out_event->dwell_time_ms = posture.dwell_time_ms;
            out_event->suppressed = true;
            out_event->reason = "Walking detected: alert suppressed";
            return true;
        }
        return false;
    }

    // Motion uncertain: suppress
    if (motion.state == MotionState::MOTION_UNCERTAIN) {
        _has_stationary_slouch_start = false;
        _last_motion_state = motion.state;
        if (out_event && isAbnormal(posture.state)) {
            out_event->timestamp_ms = t_ms;
            out_event->alert_type = AlertType::NONE;
            out_event->posture_state = posture.state;
            out_event->dwell_time_ms = posture.dwell_time_ms;
            out_event->suppressed = true;
            out_event->reason = "Uncertain motion: alert suppressed";
            return true;
        }
        return false;
    }

    // User is STATIONARY
    _last_motion_state = MotionState::STATIONARY;

    if (!isAbnormal(posture.state)) {
        // Upright / neutral: clear active alert, reset dwell
        _current_alert_type = AlertType::NONE;
        _has_stationary_slouch_start = false;
        return false;
    }

    // Abnormal posture while stationary
    if (!_has_stationary_slouch_start) {
        _stationary_slouch_start_ms = t_ms;
        _has_stationary_slouch_start = true;
    }

    uint32_t stationary_dwell = (t_ms >= _stationary_slouch_start_ms)
                                ? (t_ms - _stationary_slouch_start_ms)
                                : 0;

    // Check dwell requirement
    if (stationary_dwell < _config.slouch_alert_dwell_ms) {
        return false;
    }

    // Anti-storm cooldown check
    if (_has_last_alert_time) {
        uint32_t time_since_last = (t_ms >= _last_alert_time_ms)
                                   ? (t_ms - _last_alert_time_ms)
                                   : 0;
        if (time_since_last < _config.alert_cooldown_ms) {
            return false;
        }
    }

    // Escalation to DUAL if dwell >= escalation threshold
    AlertType firing_type = (stationary_dwell >= _config.escalation_dwell_ms)
                            ? AlertType::DUAL
                            : _config.default_alert_type;

    _last_alert_time_ms = t_ms;
    _has_last_alert_time = true;
    _current_alert_type = firing_type;

    if (_actuator) {
        _actuator->trigger(firing_type, t_ms);
    }

    if (out_event) {
        out_event->timestamp_ms = t_ms;
        out_event->alert_type = firing_type;
        out_event->posture_state = posture.state;
        out_event->dwell_time_ms = stationary_dwell;
        out_event->suppressed = false;
        out_event->reason = "Stationary abnormal posture dwell exceeded";
    }

    return true;
}
