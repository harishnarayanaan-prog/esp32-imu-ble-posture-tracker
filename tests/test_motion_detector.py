"""Unit tests for Walking and Motion Detection Engine."""

import pytest
import math
from simulation.imu_pipeline import (
    MotionState,
    MotionConfig,
    MotionDetector,
    MotionReading,
    ImuCalibratedSample,
    CalibrationStatus,
    GRAVITY_STANDARD_MPS2
)


def make_imu_sample(timestamp_ms: int, ax: float = 0.0, ay: float = GRAVITY_STANDARD_MPS2, az: float = 0.0, valid: bool = True):
    return ImuCalibratedSample(
        timestamp_ms=timestamp_ms,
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


def test_initial_stationary_state():
    detector = MotionDetector()
    sample = make_imu_sample(0)
    reading = detector.update(sample)
    assert reading.state == MotionState.STATIONARY
    assert reading.step_cadence_hz == 0.0
    assert reading.steps_detected == 0


def test_isolated_spike_remains_stationary():
    """An isolated acceleration spike without subsequent rhythmic cadence must NOT trigger WALKING."""
    detector = MotionDetector()
    t = 0
    # Baseline stationary
    for _ in range(20):
        t += 20
        reading = detector.update(make_imu_sample(t))
        assert reading.state == MotionState.STATIONARY

    # Single isolated spike (e.g. cough / jar)
    t += 20
    reading = detector.update(make_imu_sample(t, ay=GRAVITY_STANDARD_MPS2 + 2.5))
    t += 20
    reading = detector.update(make_imu_sample(t, ay=GRAVITY_STANDARD_MPS2))

    # Followed by quiet stationary
    for _ in range(50):
        t += 20
        reading = detector.update(make_imu_sample(t))
        assert reading.state == MotionState.STATIONARY, "Single isolated spike must not trigger WALKING"


def test_periodic_steps_transition_to_walking():
    """Periodic steps between 1.0 and 3.0 Hz (e.g. 500ms interval = 2.0 Hz) confirm WALKING."""
    detector = MotionDetector()
    t = 0

    # Feed 4 consecutive rhythmic steps at 500 ms interval (25 samples per step)
    for step_idx in range(4):
        for s in range(25):
            t += 20
            # Create a clean peak at sample 12
            if s == 12:
                ay = GRAVITY_STANDARD_MPS2 + 2.2
            elif s in (11, 13):
                ay = GRAVITY_STANDARD_MPS2 + 1.2
            else:
                ay = GRAVITY_STANDARD_MPS2
            reading = detector.update(make_imu_sample(t, ay=ay))

    assert reading.state == MotionState.WALKING
    assert reading.steps_detected >= 3
    assert 1.5 <= reading.step_cadence_hz <= 2.5


def test_walking_exit_cooldown_to_stationary():
    """Stopping walking returns to STATIONARY after the 1800 ms cooldown period."""
    detector = MotionDetector()
    t = 0

    # Feed rhythmic steps to enter WALKING
    for step_idx in range(4):
        for s in range(25):
            t += 20
            ay = GRAVITY_STANDARD_MPS2 + (2.5 if s == 12 else 0.0)
            reading = detector.update(make_imu_sample(t, ay=ay))

    assert reading.state == MotionState.WALKING

    # Now hold stationary for 1000 ms (less than 1800 ms cooldown) -> remains WALKING
    for _ in range(50):
        t += 20
        reading = detector.update(make_imu_sample(t))
    assert reading.state == MotionState.WALKING, "Must remain in WALKING during exit cooldown"

    # Hold stationary for another 1000 ms (total 2000 ms > 1800 ms cooldown) -> returns to STATIONARY
    for _ in range(50):
        t += 20
        reading = detector.update(make_imu_sample(t))
    assert reading.state == MotionState.STATIONARY, "Must return to STATIONARY after cooldown expires"
    assert reading.step_cadence_hz == 0.0


def test_erratic_motion_enters_uncertain():
    """High erratic acceleration energy without rhythmic step cadence triggers MOTION_UNCERTAIN."""
    detector = MotionDetector(MotionConfig(motion_energy_uncertain_thresh=8.0))
    t = 0

    # Feed rapid high-variance chaotic noise with variance > 8.0
    import numpy as np
    np.random.seed(42)
    for _ in range(50):
        t += 20
        noisy_ay = GRAVITY_STANDARD_MPS2 + np.random.uniform(-10.0, 10.0)
        reading = detector.update(make_imu_sample(t, ay=noisy_ay))

    assert reading.motion_energy > 8.0
    assert reading.state == MotionState.MOTION_UNCERTAIN


def test_invalid_reading_handling():
    detector = MotionDetector()
    sample = make_imu_sample(100, valid=False)
    reading = detector.update(sample)
    assert reading.state == MotionState.MOTION_UNCERTAIN


def test_timestamp_gap_resets_detector():
    """A large gap in timestamps (>500ms) resets rhythm counter and cadence."""
    detector = MotionDetector()
    t = 0

    # Step 1
    t += 20
    detector.update(make_imu_sample(t, ay=GRAVITY_STANDARD_MPS2 + 2.5))
    t += 20
    detector.update(make_imu_sample(t))

    # Large 1000 ms gap
    t += 1000
    reading = detector.update(make_imu_sample(t))
    assert detector.consecutive_steps == 0
    assert reading.state == MotionState.STATIONARY
