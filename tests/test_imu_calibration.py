"""Unit tests for IMU calibration routines and motion detection.

Covers:
- Accelerometer offset calculation
- Gyroscope zero-rate bias calculation
- Stationary calibration acceptance
- Moving-sensor calibration rejection (accel and gyro variance)
- Insufficient samples error handling
- Gravity reference axis orientation handling
- Offset application to active telemetry samples
"""

import pytest
import numpy as np
import sys
from pathlib import Path

# Add simulation package to sys.path
sys.path.insert(0, str(Path(__file__).parent.parent / "simulation"))

from imu_pipeline import (
    ImuScaledSample,
    ImuCalibrator,
    CalibrationStatus,
    GravityReferenceAxis,
    GRAVITY_STANDARD_MPS2
)


@pytest.fixture
def stationary_samples():
    """Generates 200 synthetic stationary samples with known biases."""
    np.random.seed(123)
    samples = []
    known_ax_bias = 0.20
    known_ay_bias = -0.15
    known_az_bias = 0.30
    known_gx_bias = 1.20
    known_gy_bias = -0.80
    known_gz_bias = 0.50

    for i in range(200):
        s = ImuScaledSample(
            timestamp_ms=i * 20,
            ax_mps2=known_ax_bias + np.random.normal(0, 0.03),
            ay_mps2=known_ay_bias + np.random.normal(0, 0.03),
            az_mps2=GRAVITY_STANDARD_MPS2 + known_az_bias + np.random.normal(0, 0.03),
            gx_deg_s=known_gx_bias + np.random.normal(0, 0.15),
            gy_deg_s=known_gy_bias + np.random.normal(0, 0.15),
            gz_deg_s=known_gz_bias + np.random.normal(0, 0.15),
            temp_c=25.0,
            valid=True
        )
        samples.append(s)
    return samples, (known_ax_bias, known_ay_bias, known_az_bias), (known_gx_bias, known_gy_bias, known_gz_bias)


@pytest.fixture
def moving_accel_samples():
    """Generates samples with severe linear motion (high variance)."""
    np.random.seed(456)
    samples = []
    for i in range(200):
        # Sine wave acceleration simulating shaking or body walking
        s = ImuScaledSample(
            timestamp_ms=i * 20,
            ax_mps2=3.0 * np.sin(i * 0.1) + np.random.normal(0, 0.2),
            ay_mps2=0.0,
            az_mps2=GRAVITY_STANDARD_MPS2,
            gx_deg_s=0.0,
            gy_deg_s=0.0,
            gz_deg_s=0.0,
            temp_c=25.0,
            valid=True
        )
        samples.append(s)
    return samples


@pytest.fixture
def moving_gyro_samples():
    """Generates samples with rapid rotational motion (high gyro variance)."""
    np.random.seed(789)
    samples = []
    for i in range(200):
        s = ImuScaledSample(
            timestamp_ms=i * 20,
            ax_mps2=0.0,
            ay_mps2=0.0,
            az_mps2=GRAVITY_STANDARD_MPS2,
            gx_deg_s=35.0 * np.sin(i * 0.2),
            gy_deg_s=0.0,
            gz_deg_s=0.0,
            temp_c=25.0,
            valid=True
        )
        samples.append(s)
    return samples


def test_stationary_calibration_acceptance(stationary_samples):
    """Test 5: Stationary calibration must be accepted when variances are below threshold."""
    samples, expected_a_bias, expected_g_bias = stationary_samples
    calibrator = ImuCalibrator(ref_axis=GravityReferenceAxis.AXIS_Z_POS)

    status = calibrator.calibrate(samples)
    assert status == CalibrationStatus.SUCCESS
    assert calibrator.offsets.is_calibrated is True


def test_accelerometer_offset_calculation(stationary_samples):
    """Test 3: Accelerometer offset must match injected biases within noise tolerance."""
    samples, expected_a_bias, _ = stationary_samples
    calibrator = ImuCalibrator(ref_axis=GravityReferenceAxis.AXIS_Z_POS)
    calibrator.calibrate(samples)

    est_bias = calibrator.offsets.accel_bias_mps2
    # Tolerances are within statistical noise margin (+/- 0.05 m/s^2)
    assert pytest.approx(expected_a_bias[0], abs=0.05) == est_bias[0]
    assert pytest.approx(expected_a_bias[1], abs=0.05) == est_bias[1]
    assert pytest.approx(expected_a_bias[2], abs=0.05) == est_bias[2]


def test_gyroscope_bias_calculation(stationary_samples):
    """Test 4: Gyroscope zero-rate bias must match injected biases within noise tolerance."""
    samples, _, expected_g_bias = stationary_samples
    calibrator = ImuCalibrator(ref_axis=GravityReferenceAxis.AXIS_Z_POS)
    calibrator.calibrate(samples)

    est_bias = calibrator.offsets.gyro_bias_deg_s
    assert pytest.approx(expected_g_bias[0], abs=0.10) == est_bias[0]
    assert pytest.approx(expected_g_bias[1], abs=0.10) == est_bias[1]
    assert pytest.approx(expected_g_bias[2], abs=0.10) == est_bias[2]


def test_moving_sensor_accel_rejection(moving_accel_samples):
    """Test 6a: Calibration must reject when excessive acceleration motion is detected."""
    calibrator = ImuCalibrator()
    status = calibrator.calibrate(moving_accel_samples)

    assert status == CalibrationStatus.ERR_MOTION_DETECTED
    assert calibrator.offsets.is_calibrated is False


def test_moving_sensor_gyro_rejection(moving_gyro_samples):
    """Test 6b: Calibration must reject when excessive rotational motion is detected."""
    calibrator = ImuCalibrator()
    status = calibrator.calibrate(moving_gyro_samples)

    assert status == CalibrationStatus.ERR_MOTION_DETECTED
    assert calibrator.offsets.is_calibrated is False


def test_insufficient_samples_timeout():
    """Calibration must fail if fewer than 10 valid samples are received."""
    calibrator = ImuCalibrator()
    short_sample_list = [
        ImuScaledSample(timestamp_ms=i*20, ax_mps2=0, ay_mps2=0, az_mps2=9.8, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=25, valid=True)
        for i in range(5)
    ]
    status = calibrator.calibrate(short_sample_list)
    assert status == CalibrationStatus.ERR_SENSOR_TIMEOUT
    assert calibrator.offsets.is_calibrated is False


def test_gravity_reference_axis_alignment():
    """Calibration must isolate gravity along chosen reference orientation."""
    calibrator_y = ImuCalibrator(ref_axis=GravityReferenceAxis.AXIS_Y_POS)
    # Sensor upright where Y-axis opposes gravity (+9.80665 m/s^2)
    samples = [
        ImuScaledSample(timestamp_ms=i*20, ax_mps2=0.05, ay_mps2=GRAVITY_STANDARD_MPS2 + 0.10, az_mps2=-0.02,
                        gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=25, valid=True)
        for i in range(50)
    ]
    status = calibrator_y.calibrate(samples)
    assert status == CalibrationStatus.SUCCESS
    assert pytest.approx(0.10, abs=0.05) == calibrator_y.offsets.accel_bias_mps2[1]
    assert pytest.approx(0.05, abs=0.05) == calibrator_y.offsets.accel_bias_mps2[0]


def test_calibration_bias_subtraction(stationary_samples):
    """Active sampling must subtract calculated biases from calibrated outputs."""
    samples, _, _ = stationary_samples
    calibrator = ImuCalibrator()
    calibrator.calibrate(samples)

    test_sample = ImuScaledSample(
        timestamp_ms=5000,
        ax_mps2=calibrator.offsets.accel_bias_mps2[0],
        ay_mps2=calibrator.offsets.accel_bias_mps2[1],
        az_mps2=GRAVITY_STANDARD_MPS2 + calibrator.offsets.accel_bias_mps2[2],
        gx_deg_s=calibrator.offsets.gyro_bias_deg_s[0],
        gy_deg_s=calibrator.offsets.gyro_bias_deg_s[1],
        gz_deg_s=calibrator.offsets.gyro_bias_deg_s[2],
        temp_c=26.0,
        valid=True
    )
    calibrated = calibrator.apply(test_sample)

    assert calibrated.valid is True
    assert pytest.approx(0.0, abs=1e-4) == calibrated.ax_mps2
    assert pytest.approx(0.0, abs=1e-4) == calibrated.ay_mps2
    assert pytest.approx(GRAVITY_STANDARD_MPS2, abs=1e-4) == calibrated.az_mps2
    assert pytest.approx(0.0, abs=1e-4) == calibrated.gx_deg_s
    assert pytest.approx(0.0, abs=1e-4) == calibrated.gy_deg_s
    assert pytest.approx(0.0, abs=1e-4) == calibrated.gz_deg_s
