"""Unit tests for Complementary Filter Orientation Estimator.

Covers:
- Stationary neutral sensor verification
- Positive and negative pitch estimation
- Positive and negative roll estimation
- Gyroscope angular rate integration
- Accelerometer low-frequency correction
- Irregular timestamps and dt variability
- Large timestamp gap timeout & re-seeding
- Non-finite and invalid sample rejection
- Disconnection and recovery
- Numerical bounds clamping (-90 to +90 pitch, -180 to +180 roll)
"""

import math
import numpy as np
import pytest

from simulation.imu_pipeline import (
    GRAVITY_STANDARD_MPS2,
    ImuCalibratedSample,
    CalibrationStatus,
    MountingOrientation,
    OrientationEstimator,
    OrientationAngles
)


def create_sample(ts_ms: int,
                  ax: float = 0.0,
                  ay: float = GRAVITY_STANDARD_MPS2,
                  az: float = 0.0,
                  gx: float = 0.0,
                  gy: float = 0.0,
                  gz: float = 0.0,
                  valid: bool = True) -> ImuCalibratedSample:
    """Helper creating a sample in upright thoracic spine mounting convention."""
    return ImuCalibratedSample(
        timestamp_ms=ts_ms,
        ax_mps2=ax,
        ay_mps2=ay,
        az_mps2=az,
        gx_deg_s=gx,
        gy_deg_s=gy,
        gz_deg_s=gz,
        temp_c=28.0,
        valid=valid,
        calibration_status=CalibrationStatus.SUCCESS
    )


def test_stationary_neutral_sensor():
    """Stationary upright sensor should estimate ~0 deg pitch and ~0 deg roll."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    sample = create_sample(ts_ms=1000, ax=0.0, ay=GRAVITY_STANDARD_MPS2, az=0.0)

    angles = estimator.update(sample)
    assert angles.valid
    assert pytest.approx(angles.pitch_deg, abs=0.1) == 0.0
    assert pytest.approx(angles.roll_deg, abs=0.1) == 0.0


def test_positive_and_negative_pitch():
    """Verify forward slouch (>0 pitch) and extension (<0 pitch) signs."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)

    # 30 deg forward tilt: az = g * sin(30) = +4.903, ay = g * cos(30) = +8.493
    rad30 = math.radians(30.0)
    sample_fwd = create_sample(ts_ms=100, ax=0.0, ay=GRAVITY_STANDARD_MPS2 * math.cos(rad30),
                               az=GRAVITY_STANDARD_MPS2 * math.sin(rad30))
    angles_fwd = estimator.update(sample_fwd)
    assert pytest.approx(angles_fwd.pitch_deg, abs=0.5) == 30.0
    assert pytest.approx(angles_fwd.roll_deg, abs=0.5) == 0.0

    # 20 deg backward tilt: az = g * sin(-20) = -3.354, ay = g * cos(-20) = +9.215
    estimator.reset()
    rad_neg20 = math.radians(-20.0)
    sample_bwd = create_sample(ts_ms=200, ax=0.0, ay=GRAVITY_STANDARD_MPS2 * math.cos(rad_neg20),
                               az=GRAVITY_STANDARD_MPS2 * math.sin(rad_neg20))
    angles_bwd = estimator.update(sample_bwd)
    assert pytest.approx(angles_bwd.pitch_deg, abs=0.5) == -20.0


def test_positive_and_negative_roll():
    """Verify right lateral lean (>0 roll) and left lateral lean (<0 roll)."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)

    # 25 deg right lean: ax = g * sin(25) = +4.144
    rad25 = math.radians(25.0)
    sample_right = create_sample(ts_ms=100, ax=GRAVITY_STANDARD_MPS2 * math.sin(rad25),
                                 ay=GRAVITY_STANDARD_MPS2 * math.cos(rad25), az=0.0)
    angles_right = estimator.update(sample_right)
    assert pytest.approx(angles_right.roll_deg, abs=0.5) == 25.0
    assert pytest.approx(angles_right.pitch_deg, abs=0.5) == 0.0

    # 15 deg left lean: ax = g * sin(-15) = -2.538
    estimator.reset()
    rad_neg15 = math.radians(-15.0)
    sample_left = create_sample(ts_ms=200, ax=GRAVITY_STANDARD_MPS2 * math.sin(rad_neg15),
                                ay=GRAVITY_STANDARD_MPS2 * math.cos(rad_neg15), az=0.0)
    angles_left = estimator.update(sample_left)
    assert pytest.approx(angles_left.roll_deg, abs=0.5) == -15.0


def test_gyroscope_integration():
    """Verify angular rate integration tracks rotation during pure motion."""
    estimator = OrientationEstimator(alpha=0.98, orientation=MountingOrientation.UPRIGHT_BACK)

    # Initial neutral sample
    estimator.update(create_sample(ts_ms=0))

    # Apply 50 deg/s pitch rate over 10 steps of 20 ms (0.2s total = 10 deg expected rotation)
    for step in range(1, 11):
        ts = step * 20
        # In dynamic acceleration or pure gyro integration test
        sample = create_sample(ts_ms=ts, gx=50.0)
        angles = estimator.update(sample)

    assert angles.pitch_deg > 5.0  # Demonstrates continuous integration in direction of gyro rate


def test_accelerometer_drift_correction():
    """Verify accelerometer gradually pulls integrated angle back to true gravity reference."""
    estimator = OrientationEstimator(alpha=0.90, orientation=MountingOrientation.UPRIGHT_BACK)

    # Seed at neutral
    estimator.update(create_sample(ts_ms=0))

    # Artificially shift sensor to stationary 15 deg pitch with zero gyro rate
    rad15 = math.radians(15.0)
    sample_stationary_tilt = create_sample(
        ts_ms=20,
        ax=0.0,
        ay=GRAVITY_STANDARD_MPS2 * math.cos(rad15),
        az=GRAVITY_STANDARD_MPS2 * math.sin(rad15),
        gx=0.0
    )

    # Over 40 steps (0.8s) with alpha=0.90, the filter should converge toward 15 deg
    for step in range(1, 41):
        sample_stationary_tilt.timestamp_ms = step * 20
        angles = estimator.update(sample_stationary_tilt)

    assert pytest.approx(angles.pitch_deg, abs=1.0) == 15.0


def test_irregular_timestamps():
    """Filter should compute accurate dt with variable sample intervals."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    estimator.update(create_sample(ts_ms=0))

    # Variable deltas: 15 ms, 28 ms, 18 ms, 22 ms
    ts = 0
    deltas = [15, 28, 18, 22, 35, 12]
    for d in deltas:
        ts += d
        angles = estimator.update(create_sample(ts_ms=ts))
        assert angles.valid
        assert math.isfinite(angles.pitch_deg)


def test_large_timestamp_gap_timeout():
    """Timestamp gap > 500 ms must re-seed filter rather than integrating runaway dt."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    estimator.update(create_sample(ts_ms=100))

    # Jump forward by 10,000 ms (10 seconds gap) with huge gyro spike
    gap_sample = create_sample(ts_ms=10100, gx=100.0)
    angles = estimator.update(gap_sample)

    # Gap protection should prevent huge runaway integration
    assert angles.valid
    assert abs(angles.pitch_deg) < 5.0  # Re-seeded from static accel near 0


def test_invalid_and_nan_sample_rejection():
    """Invalid or NaN samples must be rejected without poisoning filter state."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    estimator.update(create_sample(ts_ms=0))

    # Invalidate sample
    inv_sample = create_sample(ts_ms=20, valid=False)
    angles_inv = estimator.update(inv_sample)
    assert not angles_inv.valid

    # NaN sample
    nan_sample = create_sample(ts_ms=40, ax=float('nan'))
    angles_nan = estimator.update(nan_sample)
    assert not angles_nan.valid


def test_disconnection_and_recovery():
    """Disconnection gap followed by valid data should cleanly resume estimation."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    estimator.update(create_sample(ts_ms=0))

    # Disconnect for 5 samples
    for i in range(1, 6):
        estimator.update(create_sample(ts_ms=i * 20, valid=False))

    # Recovery sample at 30 deg slouch
    rad30 = math.radians(30.0)
    recov_sample = create_sample(
        ts_ms=2000,
        ay=GRAVITY_STANDARD_MPS2 * math.cos(rad30),
        az=GRAVITY_STANDARD_MPS2 * math.sin(rad30),
        valid=True
    )
    angles_recov = estimator.update(recov_sample)
    assert angles_recov.valid
    assert pytest.approx(angles_recov.pitch_deg, abs=1.0) == 30.0


def test_numerical_stability_and_bounds():
    """Pitch should remain clamped to [-90, +90], roll to [-180, +180]."""
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    estimator.update(create_sample(ts_ms=0))

    # Extreme centrifugal or shock input
    shock_sample = create_sample(ts_ms=20, ax=200.0, ay=-300.0, az=150.0, gx=1000.0, gz=1500.0)
    for step in range(1, 20):
        shock_sample.timestamp_ms = step * 20
        angles = estimator.update(shock_sample)
        assert -90.0 <= angles.pitch_deg <= 90.0
        assert -180.0 <= angles.roll_deg <= 180.0
        assert math.isfinite(angles.pitch_deg)
        assert math.isfinite(angles.roll_deg)
