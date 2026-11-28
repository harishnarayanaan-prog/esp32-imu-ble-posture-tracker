#include "actuator_controller.h"

ActuatorController::ActuatorController(IActuatorHardware* hw)
    : _hw(hw) {
    _state.buzzer_active = false;
    _state.buzzer_end_time_ms = 0;
    _state.buzzer_freq_hz = 0;
    _state.haptic_active = false;
    _state.haptic_end_time_ms = 0;
    _state.total_buzzer_activations = 0;
    _state.total_haptic_activations = 0;
}

void ActuatorController::trigger(AlertType type, uint32_t timestamp_ms) {
    if (type == AlertType::BUZZER || type == AlertType::DUAL) {
        _state.buzzer_active = true;
        _state.buzzer_end_time_ms = timestamp_ms + ALERT_BUZZER_DURATION_MS;
        _state.buzzer_freq_hz = ALERT_BUZZER_FREQ_HZ;
        _state.total_buzzer_activations++;
        if (_hw) {
            _hw->setBuzzer(true, ALERT_BUZZER_FREQ_HZ);
        }
    }

    if (type == AlertType::HAPTIC || type == AlertType::DUAL) {
        _state.haptic_active = true;
        _state.haptic_end_time_ms = timestamp_ms + ALERT_HAPTIC_DURATION_MS;
        _state.total_haptic_activations++;
        if (_hw) {
            _hw->setHaptic(true);
        }
    }
}

void ActuatorController::updateTimers(uint32_t current_time_ms) {
    if (_state.buzzer_active && current_time_ms >= _state.buzzer_end_time_ms) {
        _state.buzzer_active = false;
        _state.buzzer_freq_hz = 0;
        if (_hw) {
            _hw->setBuzzer(false, 0);
        }
    }

    if (_state.haptic_active && current_time_ms >= _state.haptic_end_time_ms) {
        _state.haptic_active = false;
        if (_hw) {
            _hw->setHaptic(false);
        }
    }
}
