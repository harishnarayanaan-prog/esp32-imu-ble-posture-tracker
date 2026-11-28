"""Unit tests for Actuator Simulation (Buzzer & Haptic)."""

import pytest
from simulation.imu_pipeline import (
    AlertType,
    AlertConfig,
    ActuatorController
)


def test_buzzer_pulse_activation_and_expiry():
    actuator = ActuatorController(AlertConfig(buzzer_duration_ms=200, buzzer_freq_hz=2700))
    t = 1000

    actuator.trigger(AlertType.BUZZER, t)
    assert actuator.state.buzzer_active is True
    assert actuator.state.buzzer_freq_hz == 2700
    assert actuator.state.buzzer_end_time_ms == 1200
    assert actuator.state.haptic_active is False
    assert actuator.state.total_buzzer_activations == 1

    # Timer update mid-pulse
    actuator.update_timers(1100)
    assert actuator.state.buzzer_active is True

    # Timer update after pulse end
    actuator.update_timers(1200)
    assert actuator.state.buzzer_active is False
    assert actuator.state.buzzer_freq_hz == 0


def test_haptic_pulse_activation_and_expiry():
    actuator = ActuatorController(AlertConfig(haptic_duration_ms=300))
    t = 2000

    actuator.trigger(AlertType.HAPTIC, t)
    assert actuator.state.haptic_active is True
    assert actuator.state.haptic_end_time_ms == 2300
    assert actuator.state.buzzer_active is False
    assert actuator.state.total_haptic_activations == 1

    actuator.update_timers(2150)
    assert actuator.state.haptic_active is True

    actuator.update_timers(2300)
    assert actuator.state.haptic_active is False


def test_dual_alert_activates_both():
    actuator = ActuatorController(AlertConfig(buzzer_duration_ms=200, haptic_duration_ms=300))
    t = 3000

    actuator.trigger(AlertType.DUAL, t)
    assert actuator.state.buzzer_active is True
    assert actuator.state.haptic_active is True
    assert actuator.state.total_buzzer_activations == 1
    assert actuator.state.total_haptic_activations == 1

    # At 3200ms, buzzer expires, haptic remains
    actuator.update_timers(3200)
    assert actuator.state.buzzer_active is False
    assert actuator.state.haptic_active is True

    # At 3300ms, haptic expires
    actuator.update_timers(3300)
    assert actuator.state.haptic_active is False
