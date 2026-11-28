"""Comprehensive Unit Tests for all 13 Required Day 6 Scenarios.

Scenarios tested:
1. Normal stationary sitting / standing
2. Sustained forward slouch while stationary
3. Forward slouch during walking
4. Walking while upright
5. Returning to stationary after walking while slouching
6. Posture returning to neutral after slouching
7. Lateral leaning while stationary
8. Lateral leaning while walking
9. Short slouch (< dwell threshold)
10. Rapid transition between postures
11. Disconnection / invalid IMU data
12. Low-cadence vs high-cadence walking
13. Repeated slouch alerts without correction
"""

import pytest
from simulation.imu_pipeline import (
    PostureState,
    PostureReading,
    MotionState,
    MotionReading,
    AlertType,
    AlertConfig,
    PostureConfig,
    PostureClassifier,
    MotionDetector,
    ActuatorController,
    PostureAlertManager,
    ImuCalibratedSample,
    CalibrationStatus,
    GRAVITY_STANDARD_MPS2
)


def make_imu(t_ms: int, ax: float = 0.0, ay: float = GRAVITY_STANDARD_MPS2, az: float = 0.0, valid: bool = True):
    return ImuCalibratedSample(
        timestamp_ms=t_ms,
        ax_mps2=ax,
        ay_mps2=ay,
        az_mps2=az,
        gx_deg_s=0.0,
        gy_deg_s=0.0,
        gz_deg_s=0.0,
        temp_c=28.0,
        valid=valid,
        calibration_status=CalibrationStatus.SUCCESS
    )


# Scenario 1: Normal stationary sitting / standing
def test_scenario_01_stationary_neutral():
    mgr = PostureAlertManager()
    posture = PostureReading(PostureState.NEUTRAL, 0.0, 0.0, 1000, 1000, True)
    motion = MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1000, 0.0)
    event = mgr.update(posture, motion)
    assert event is None
    assert mgr.current_alert_type == AlertType.NONE
    assert mgr.actuator.state.buzzer_active is False


# Scenario 2: Sustained forward slouch while stationary
def test_scenario_02_sustained_stationary_slouch():
    mgr = PostureAlertManager()
    mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 0, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 0, 0.0))
    event = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 1500, 1500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1500, 0.0))
    assert event is not None
    assert event.alert_type == AlertType.BUZZER
    assert event.suppressed is False


# Scenario 3: Forward slouch during walking
def test_scenario_03_slouch_during_walking():
    mgr = PostureAlertManager()
    event = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 3000, 3000, True), MotionReading(MotionState.WALKING, 2.0, 2.0, 10, 3000, 2.0))
    assert event is None
    assert mgr.current_alert_type == AlertType.NONE
    assert mgr.actuator.state.buzzer_active is False


# Scenario 4: Walking while upright
def test_scenario_04_walking_while_upright():
    mgr = PostureAlertManager()
    event = mgr.update(PostureReading(PostureState.NEUTRAL, 0.0, 0.0, 2000, 2000, True), MotionReading(MotionState.WALKING, 2.0, 2.0, 5, 2000, 1.5))
    assert event is None
    assert mgr.current_alert_type == AlertType.NONE


# Scenario 5: Returning to stationary after walking while slouching
def test_scenario_05_return_to_stationary_fresh_dwell():
    mgr = PostureAlertManager()
    t = 0
    # Walk while slouching
    for _ in range(50):
        t += 20
        mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, t, 1000, True), MotionReading(MotionState.WALKING, 2.0, 2.0, 10, t, 2.0))

    # Stop walking -> stationary at t=1020ms
    t += 20
    assert mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, t, 2000, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 10, t, 0.0)) is None

    # At t + 1400ms (< 1500ms since walking stopped) -> no alert
    t += 1400
    assert mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, t, 3400, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 10, t, 0.0)) is None

    # At t + 100ms (total 1500ms in stationary) -> FIRES
    t += 100
    event = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, t, 3500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 10, t, 0.0))
    assert event is not None
    assert event.alert_type == AlertType.BUZZER


# Scenario 6: Posture returning to neutral after slouching
def test_scenario_06_posture_recovery_to_neutral():
    mgr = PostureAlertManager()
    mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 0, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 0, 0.0))
    mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 1500, 1500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1500, 0.0))
    assert mgr.current_alert_type == AlertType.BUZZER

    # Recover to neutral
    mgr.update(PostureReading(PostureState.NEUTRAL, 0.0, 0.0, 1600, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1600, 0.0))
    assert mgr.current_alert_type == AlertType.NONE
    assert mgr.stationary_slouch_start_ms is None


# Scenario 7: Lateral leaning while stationary
def test_scenario_07_lateral_leaning_stationary():
    mgr = PostureAlertManager()
    mgr.update(PostureReading(PostureState.LEFT_LEAN, 0.0, -18.0, 0, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 0, 0.0))
    event = mgr.update(PostureReading(PostureState.LEFT_LEAN, 0.0, -18.0, 1500, 1500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1500, 0.0))
    assert event is not None
    assert event.alert_type == AlertType.BUZZER
    assert event.posture_state == PostureState.LEFT_LEAN


# Scenario 8: Lateral leaning while walking
def test_scenario_08_lateral_leaning_walking():
    mgr = PostureAlertManager()
    event = mgr.update(PostureReading(PostureState.RIGHT_LEAN, 0.0, 18.0, 2000, 2000, True), MotionReading(MotionState.WALKING, 2.0, 1.8, 8, 2000, 1.5))
    assert event is None
    assert mgr.current_alert_type == AlertType.NONE


# Scenario 9: Short slouch (< dwell threshold)
def test_scenario_09_short_slouch_no_alert():
    mgr = PostureAlertManager()
    mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 0, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 0, 0.0))
    # 800ms dwell only
    event = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 800, 800, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 800, 0.0))
    assert event is None
    # Return to neutral
    mgr.update(PostureReading(PostureState.NEUTRAL, 0.0, 0.0, 1000, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1000, 0.0))
    assert mgr.current_alert_type == AlertType.NONE


# Scenario 10: Rapid transition between postures
def test_scenario_10_rapid_transition_between_postures():
    mgr = PostureAlertManager()
    # Left lean for 700ms then quick switch to Right lean for 700ms
    mgr.update(PostureReading(PostureState.LEFT_LEAN, 0.0, -16.0, 0, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 0, 0.0))
    mgr.update(PostureReading(PostureState.LEFT_LEAN, 0.0, -16.0, 700, 700, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 700, 0.0))
    mgr.update(PostureReading(PostureState.RIGHT_LEAN, 0.0, 16.0, 800, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 800, 0.0))
    event = mgr.update(PostureReading(PostureState.RIGHT_LEAN, 0.0, 16.0, 1400, 600, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1400, 0.0))
    assert event is None, "Rapid switching without sustained single dwell should not alert prematurely"


# Scenario 11: Disconnection / invalid IMU data
def test_scenario_11_invalid_data_fail_safe():
    mgr = PostureAlertManager()
    posture = PostureReading(PostureState.UNKNOWN, 0.0, 0.0, 1000, 0, False)
    motion = MotionReading(MotionState.MOTION_UNCERTAIN, 0.0, 0.0, 0, 1000, 0.0)
    event = mgr.update(posture, motion)
    assert event is None
    assert mgr.current_alert_type == AlertType.NONE


# Scenario 12: Low-cadence vs high-cadence walking
def test_scenario_12_low_and_high_cadence_walking():
    detector = MotionDetector()
    t = 0
    # Low cadence ~1.0 Hz (1000ms step interval)
    for _ in range(3):
        t += 20
        detector.update(make_imu(t, ay=GRAVITY_STANDARD_MPS2 + 2.5))
        for _ in range(49):
            t += 20
            r = detector.update(make_imu(t))
    assert r.state == MotionState.WALKING
    assert 0.8 <= r.step_cadence_hz <= 1.2

    detector.reset()
    t = 0
    # High cadence ~2.5 Hz (400ms step interval)
    for _ in range(4):
        t += 20
        detector.update(make_imu(t, ay=GRAVITY_STANDARD_MPS2 + 2.5))
        for _ in range(19):
            t += 20
            r = detector.update(make_imu(t))
    assert r.state == MotionState.WALKING
    assert 2.0 <= r.step_cadence_hz <= 2.8


# Scenario 13: Repeated slouch alerts without correction
def test_scenario_13_repeated_slouch_alerts_without_correction():
    mgr = PostureAlertManager(alert_config=AlertConfig(alert_cooldown_ms=3000, escalation_dwell_ms=5000))
    t = 0
    mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 0, 0, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 0, 0.0))

    # Alert 1 at 1500ms
    e1 = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 1500, 1500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 1500, 0.0))
    assert e1 is not None
    assert e1.alert_type == AlertType.BUZZER

    # In cooldown at 3000ms
    assert mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 3000, 3000, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 3000, 0.0)) is None

    # Alert 2 at 4500ms (1500ms + 3000ms cooldown)
    e2 = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 4500, 4500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 4500, 0.0))
    assert e2 is not None

    # Alert 3 at 7500ms (escalated to DUAL because continuous dwell 7500ms >= 5000ms)
    e3 = mgr.update(PostureReading(PostureState.FORWARD_SLOUCH, 20.0, 0.0, 7500, 7500, True), MotionReading(MotionState.STATIONARY, 0.0, 0.0, 0, 7500, 0.0))
    assert e3 is not None
    assert e3.alert_type == AlertType.DUAL
