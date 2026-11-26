"""Unit tests for Hysteresis-Based Posture Classifier.

Covers:
- Startup UNKNOWN state transition
- Sustained neutral posture detection
- Forward slouch entry and exit with hysteresis
- Left lean and right lean lateral tilt detection
- Dwell-time filtering (must sustain candidate state for 1500 ms)
- Rejection of small/transient movements (< dwell duration)
- Sensor fault / invalid data handling
- Configurable angular thresholds
"""

import pytest

from simulation.imu_pipeline import (
    PostureState,
    PostureConfig,
    PostureClassifier,
    OrientationAngles
)


def make_angles(pitch: float, roll: float, ts_ms: int, valid: bool = True) -> OrientationAngles:
    return OrientationAngles(pitch_deg=pitch, roll_deg=roll, timestamp_ms=ts_ms, valid=valid)


def test_startup_unknown_and_initial_transition():
    """Classifier should begin in UNKNOWN and transition on first valid orientation."""
    classifier = PostureClassifier()
    assert classifier.getState() == PostureState.UNKNOWN

    # First valid sample with 0 pitch/roll -> immediate transition to NEUTRAL
    reading = classifier.update(make_angles(0.0, 0.0, ts_ms=100))
    assert reading.valid
    assert reading.state == PostureState.NEUTRAL
    assert classifier.getState() == PostureState.NEUTRAL


def test_sustained_neutral_posture():
    """Angles within neutral threshold window should maintain NEUTRAL state."""
    classifier = PostureClassifier()
    classifier.update(make_angles(0.0, 0.0, ts_ms=0))

    for step in range(1, 20):
        # Small natural postural sway (pitch: 2 to 5 deg, roll: -3 to 3 deg)
        reading = classifier.update(make_angles(pitch=4.0, roll=-2.5, ts_ms=step * 20))
        assert reading.state == PostureState.NEUTRAL
        assert reading.dwell_time_ms == step * 20


def test_forward_slouch_entry_and_dwell():
    """Forward slouch must exceed enter threshold (15 deg) AND sustain for dwell time (1500 ms)."""
    classifier = PostureClassifier(PostureConfig(slouch_enter_deg=15.0, dwell_time_ms=1500))
    classifier.update(make_angles(0.0, 0.0, ts_ms=0))

    # Tilt forward to 20 deg at t=100 ms
    # t=100 to t=1500: candidate is FORWARD_SLOUCH, but active state remains NEUTRAL
    for ts in range(100, 1500, 100):
        reading = classifier.update(make_angles(pitch=20.0, roll=0.0, ts_ms=ts))
        assert reading.state == PostureState.NEUTRAL
        assert classifier.getCandidateState() == PostureState.FORWARD_SLOUCH

    # At t=1600 ms (duration 1500 ms elapsed), official transition to FORWARD_SLOUCH occurs
    reading_trans = classifier.update(make_angles(pitch=20.0, roll=0.0, ts_ms=1600))
    assert reading_trans.state == PostureState.FORWARD_SLOUCH
    assert classifier.getState() == PostureState.FORWARD_SLOUCH


def test_slouch_hysteresis_exit():
    """Leaving slouch requires pitch to drop below exit threshold (10 deg), not just entry threshold (15 deg)."""
    classifier = PostureClassifier(PostureConfig(slouch_enter_deg=15.0, slouch_exit_deg=10.0, dwell_time_ms=1000))
    classifier.update(make_angles(0.0, 0.0, ts_ms=0))

    # Enter slouch at t=1100
    classifier.update(make_angles(pitch=20.0, roll=0.0, ts_ms=100))
    classifier.update(make_angles(pitch=20.0, roll=0.0, ts_ms=1200))
    assert classifier.getState() == PostureState.FORWARD_SLOUCH

    # Pitch drops to 13 deg (below 15 enter, but above 10 exit): must stay FORWARD_SLOUCH
    for ts in range(1300, 2500, 100):
        reading = classifier.update(make_angles(pitch=13.0, roll=0.0, ts_ms=ts))
        assert reading.state == PostureState.FORWARD_SLOUCH

    # Pitch drops to 8 deg (below 10 exit) and sustains for dwell time (1000 ms)
    classifier.update(make_angles(pitch=8.0, roll=0.0, ts_ms=2600))
    classifier.update(make_angles(pitch=8.0, roll=0.0, ts_ms=3700))
    assert classifier.getState() == PostureState.NEUTRAL


def test_left_and_right_lean_hysteresis():
    """Lateral lean states must obey sign conventions and dwell duration."""
    classifier = PostureClassifier(PostureConfig(lean_enter_deg=12.0, lean_exit_deg=8.0, dwell_time_ms=1000))
    classifier.update(make_angles(0.0, 0.0, ts_ms=0))

    # Right lean (roll > +12 deg)
    classifier.update(make_angles(pitch=0.0, roll=15.0, ts_ms=100))
    classifier.update(make_angles(pitch=0.0, roll=15.0, ts_ms=1200))
    assert classifier.getState() == PostureState.RIGHT_LEAN

    # Return to neutral (roll < 8 deg)
    classifier.update(make_angles(pitch=0.0, roll=5.0, ts_ms=1300))
    classifier.update(make_angles(pitch=0.0, roll=5.0, ts_ms=2400))
    assert classifier.getState() == PostureState.NEUTRAL

    # Left lean (roll < -12 deg)
    classifier.update(make_angles(pitch=0.0, roll=-15.0, ts_ms=2500))
    classifier.update(make_angles(pitch=0.0, roll=-15.0, ts_ms=3600))
    assert classifier.getState() == PostureState.LEFT_LEAN


def test_small_movement_rejection():
    """A transient flexion (e.g. cough, nod, or glance down for 600 ms) should be rejected."""
    classifier = PostureClassifier(PostureConfig(slouch_enter_deg=15.0, dwell_time_ms=1500))
    classifier.update(make_angles(0.0, 0.0, ts_ms=0))

    # Brief slouch spike to 20 deg for 600 ms (t=100 to t=700)
    for ts in range(100, 700, 50):
        reading = classifier.update(make_angles(pitch=20.0, roll=0.0, ts_ms=ts))
        assert reading.state == PostureState.NEUTRAL  # Held in neutral by dwell filter

    # Returns to upright at t=750 ms
    for ts in range(750, 2000, 100):
        reading = classifier.update(make_angles(pitch=2.0, roll=0.0, ts_ms=ts))
        assert reading.state == PostureState.NEUTRAL
        assert classifier.getCandidateState() == PostureState.NEUTRAL


def test_invalid_sensor_reading_handling():
    """Invalid readings should be flagged without corrupting the state machine or falsely reporting neutral."""
    classifier = PostureClassifier(PostureConfig(slouch_enter_deg=15.0, dwell_time_ms=1000))
    classifier.update(make_angles(0.0, 0.0, ts_ms=0))

    # Transition to FORWARD_SLOUCH
    classifier.update(make_angles(20.0, 0.0, ts_ms=100))
    classifier.update(make_angles(20.0, 0.0, ts_ms=1200))
    assert classifier.getState() == PostureState.FORWARD_SLOUCH

    # Sensor disconnects
    inv_reading = classifier.update(make_angles(0.0, 0.0, ts_ms=1300, valid=False))
    assert not inv_reading.valid
    assert inv_reading.state == PostureState.FORWARD_SLOUCH  # Does not falsely report neutral!
