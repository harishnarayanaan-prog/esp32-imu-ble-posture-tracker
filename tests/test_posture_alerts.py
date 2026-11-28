"""Unit tests for Motion-Aware Posture Alert Manager."""

import pytest
from simulation.imu_pipeline import (
    PostureState,
    PostureReading,
    MotionState,
    MotionReading,
    AlertType,
    AlertConfig,
    ActuatorController,
    PostureAlertManager
)


def make_posture(state: PostureState, timestamp_ms: int, dwell_ms: int = 0, valid: bool = True):
    return PostureReading(
        state=state,
        pitch_deg=20.0 if state == PostureState.FORWARD_SLOUCH else 0.0,
        roll_deg=0.0,
        timestamp_ms=timestamp_ms,
        dwell_time_ms=dwell_ms,
        valid=valid
    )


def make_motion(state: MotionState, timestamp_ms: int):
    return MotionReading(
        state=state,
        dyn_accel=0.0,
        step_cadence_hz=2.0 if state == MotionState.WALKING else 0.0,
        steps_detected=10 if state == MotionState.WALKING else 0,
        timestamp_ms=timestamp_ms,
        motion_energy=0.0
    )


def test_stationary_slouch_alert_firing():
    """Stationary slouch exceeding dwell fires an alert."""
    mgr = PostureAlertManager()
    t = 0
    # Neutral initially
    assert mgr.update(make_posture(PostureState.NEUTRAL, t), make_motion(MotionState.STATIONARY, t)) is None

    # Enter slouch at t=1000
    t = 1000
    assert mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t), make_motion(MotionState.STATIONARY, t)) is None

    # Hold slouch for 1400 ms (<1500 ms dwell) -> no alert
    t = 2400
    assert mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=1400), make_motion(MotionState.STATIONARY, t)) is None

    # Hold slouch for 1500 ms (>= 1500 ms dwell) -> ALERT FIRES
    t = 2500
    event = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=1500), make_motion(MotionState.STATIONARY, t))
    assert event is not None
    assert event.alert_type == AlertType.BUZZER
    assert event.suppressed is False
    assert mgr.actuator.state.buzzer_active is True


def test_walking_suppresses_posture_alert():
    """Walking strictly suppresses posture alerts and resets stationary dwell start."""
    mgr = PostureAlertManager()
    t = 1000

    # User is in slouch but WALKING
    for _ in range(100):
        t += 20
        event = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=2000), make_motion(MotionState.WALKING, t))
        assert event is None
        assert mgr.current_alert_type == AlertType.NONE
        assert mgr.actuator.state.buzzer_active is False

    assert len(mgr.suppressed_events) > 0


def test_dwell_timer_reset_after_walking():
    """When walking ends, returning to STATIONARY requires a fresh full 1500ms dwell before alerting."""
    mgr = PostureAlertManager()
    t = 0

    # Slouch for 1000ms while stationary
    t = 1000
    mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t), make_motion(MotionState.STATIONARY, t))

    # Start walking for 2000ms
    for _ in range(100):
        t += 20
        mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t), make_motion(MotionState.WALKING, t))

    # Stop walking, back to STATIONARY, still slouching
    # At t+20 (immediate return), must NOT fire
    t += 20
    assert mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t), make_motion(MotionState.STATIONARY, t)) is None

    # After 1000ms in stationary, must NOT fire yet
    t += 1000
    assert mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t), make_motion(MotionState.STATIONARY, t)) is None

    # After full 1500ms in stationary, MUST FIRE
    t += 500
    event = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t), make_motion(MotionState.STATIONARY, t))
    assert event is not None
    assert event.alert_type == AlertType.BUZZER


def test_anti_alert_storm_cooldown():
    """Once an alert fires, repeated alerts are suppressed during the 3000ms cooldown window."""
    mgr = PostureAlertManager()
    t = 0

    # Trigger initial alert
    mgr.update(make_posture(PostureState.FORWARD_SLOUCH, 0), make_motion(MotionState.STATIONARY, 0))
    t = 1500
    event = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=1500), make_motion(MotionState.STATIONARY, t))
    assert event is not None

    # Continue slouching during cooldown (e.g. 1000ms later = 2500ms)
    t = 2500
    assert mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=2500), make_motion(MotionState.STATIONARY, t)) is None

    # Still in cooldown at 4000ms (2500ms since last alert < 3000ms)
    t = 4000
    assert mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=4000), make_motion(MotionState.STATIONARY, t)) is None

    # After cooldown expires (t = 4500ms, 3000ms since last alert)
    t = 4500
    event2 = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, t, dwell_ms=4500), make_motion(MotionState.STATIONARY, t))
    assert event2 is not None


def test_neutral_posture_recovery_and_rearm():
    """Returning to neutral immediately clears active alert and rearms trigger."""
    mgr = PostureAlertManager()
    t = 0

    # Trigger alert
    mgr.update(make_posture(PostureState.FORWARD_SLOUCH, 0), make_motion(MotionState.STATIONARY, 0))
    event = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, 1500), make_motion(MotionState.STATIONARY, 1500))
    assert event is not None
    assert mgr.current_alert_type == AlertType.BUZZER

    # Return to neutral
    mgr.update(make_posture(PostureState.NEUTRAL, 1600), make_motion(MotionState.STATIONARY, 1600))
    assert mgr.current_alert_type == AlertType.NONE
    assert mgr.stationary_slouch_start_ms is None


def test_escalation_to_dual_alert():
    """Prolonged continuous stationary slouch (>= 5000ms) escalates to DUAL alert."""
    mgr = PostureAlertManager(alert_config=AlertConfig(alert_cooldown_ms=1000))
    t = 0
    mgr.update(make_posture(PostureState.FORWARD_SLOUCH, 0), make_motion(MotionState.STATIONARY, 0))

    # Alert at 1500ms
    mgr.update(make_posture(PostureState.FORWARD_SLOUCH, 1500), make_motion(MotionState.STATIONARY, 1500))

    # Advance to 5000ms continuous dwell
    event = mgr.update(make_posture(PostureState.FORWARD_SLOUCH, 5000), make_motion(MotionState.STATIONARY, 5000))
    assert event is not None
    assert event.alert_type == AlertType.DUAL
    assert mgr.actuator.state.buzzer_active is True
    assert mgr.actuator.state.haptic_active is True
