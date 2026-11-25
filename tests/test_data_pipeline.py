"""Unit tests for sensor data pipeline, rate validation, and fault handling.

Covers:
- Timestamp monotonicity verification
- Detection and rejection of non-monotonic timestamps
- 50 Hz sample rate interval adherence
- Sensor disconnection detection threshold
- Deterministic synthetic generator reproducibility
- Full end-to-end telemetry pipeline validation
"""

import pytest
import sys
from pathlib import Path
import numpy as np

# Add simulation package to sys.path
sys.path.insert(0, str(Path(__file__).parent.parent / "simulation"))

from imu_pipeline import (
    ImuScaledSample,
    ImuDataPipeline,
    ImuCalibrator,
    CalibrationStatus
)
from generate_imu_data import (
    generate_stationary_dataset,
    generate_posture_sequence,
    generate_fault_disconnection_dataset
)


def test_timestamp_monotonicity_acceptance():
    """Test 8a: Strictly monotonic timestamps must be accepted by pipeline."""
    pipeline = ImuDataPipeline(target_rate_hz=50)

    for i in range(10):
        sample = ImuScaledSample(
            timestamp_ms=1000 + i * 20,
            ax_mps2=0, ay_mps2=0, az_mps2=9.8,
            gx_deg_s=0, gy_deg_s=0, gz_deg_s=0,
            temp_c=25.0,
            valid=True
        )
        accepted, msg = pipeline.process(sample)
        assert accepted is True
        assert msg == "OK"


def test_timestamp_non_monotonic_rejection():
    """Test 8b: Duplicate or retrograde timestamps must be detected and rejected."""
    pipeline = ImuDataPipeline(target_rate_hz=50)

    s1 = ImuScaledSample(timestamp_ms=1000, ax_mps2=0, ay_mps2=0, az_mps2=9.8, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=25, valid=True)
    accepted, msg = pipeline.process(s1)
    assert accepted is True

    # Duplicate timestamp
    s2 = ImuScaledSample(timestamp_ms=1000, ax_mps2=0, ay_mps2=0, az_mps2=9.8, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=25, valid=True)
    accepted, msg = pipeline.process(s2)
    assert accepted is False
    assert "NON_MONOTONIC_TIMESTAMP" in msg

    # Retrograde (time going backwards)
    s3 = ImuScaledSample(timestamp_ms=980, ax_mps2=0, ay_mps2=0, az_mps2=9.8, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=25, valid=True)
    accepted, msg = pipeline.process(s3)
    assert accepted is False
    assert "NON_MONOTONIC_TIMESTAMP" in msg


def test_sample_rate_configuration():
    """Test 9: Verify 50 Hz target sampling rate corresponds to 20 ms delta."""
    pipeline_50hz = ImuDataPipeline(target_rate_hz=50)
    assert pipeline_50hz.target_rate_hz == 50
    assert pipeline_50hz.expected_interval_ms == 20

    pipeline_100hz = ImuDataPipeline(target_rate_hz=100)
    assert pipeline_100hz.target_rate_hz == 100
    assert pipeline_100hz.expected_interval_ms == 10


def test_sensor_disconnection_handling():
    """Test 10: After threshold consecutive invalid samples, pipeline flags disconnected state."""
    disconnect_limit = 5
    pipeline = ImuDataPipeline(target_rate_hz=50, disconnect_threshold=disconnect_limit)

    # Initial valid sample
    s_valid = ImuScaledSample(timestamp_ms=100, ax_mps2=0, ay_mps2=0, az_mps2=9.8, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=25, valid=True)
    pipeline.process(s_valid)
    assert pipeline.is_connected is True

    # Send 4 invalid samples (below threshold)
    for i in range(1, disconnect_limit):
        s_inv = ImuScaledSample(timestamp_ms=100 + i*20, ax_mps2=0, ay_mps2=0, az_mps2=0, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=-999, valid=False)
        accepted, msg = pipeline.process(s_inv)
        assert accepted is False
        assert msg == "INVALID_SAMPLE"
        assert pipeline.is_connected is True

    # 5th invalid sample hits disconnect threshold
    s_inv_final = ImuScaledSample(timestamp_ms=100 + disconnect_limit*20, ax_mps2=0, ay_mps2=0, az_mps2=0, gx_deg_s=0, gy_deg_s=0, gz_deg_s=0, temp_c=-999, valid=False)
    accepted, msg = pipeline.process(s_inv_final)
    assert accepted is False
    assert msg == "SENSOR_DISCONNECTED"
    assert pipeline.is_connected is False


def test_deterministic_synthetic_data_generation():
    """Test 11: Fixed random seed must generate strictly bitwise reproducible datasets."""
    df1 = generate_stationary_dataset(duration_s=2.0, sample_rate_hz=50, random_seed=42)
    df2 = generate_stationary_dataset(duration_s=2.0, sample_rate_hz=50, random_seed=42)
    df_diff = generate_stationary_dataset(duration_s=2.0, sample_rate_hz=50, random_seed=999)

    # df1 and df2 must be identical
    np.testing.assert_array_equal(df1['ax_mps2'].values, df2['ax_mps2'].values)
    np.testing.assert_array_equal(df1['az_mps2'].values, df2['az_mps2'].values)
    np.testing.assert_array_equal(df1['gx_deg_s'].values, df2['gx_deg_s'].values)

    # Different seed must differ
    assert not np.array_equal(df1['ax_mps2'].values, df_diff['ax_mps2'].values)


def test_full_data_pipeline_end_to_end():
    """Test 12: End-to-end replay of posture sequence through calibration and pipeline."""
    df_seq = generate_posture_sequence(duration_s=10.0, sample_rate_hz=50, random_seed=42)
    
    calibrator = ImuCalibrator()
    pipeline = ImuDataPipeline(target_rate_hz=50)

    # Collect calibration samples from first 200 samples (4 seconds)
    calib_samples = []
    for i in range(200):
        row = df_seq.iloc[i]
        calib_samples.append(ImuScaledSample(
            timestamp_ms=int(row['timestamp_ms']),
            ax_mps2=float(row['ax_mps2']),
            ay_mps2=float(row['ay_mps2']),
            az_mps2=float(row['az_mps2']),
            gx_deg_s=float(row['gx_deg_s']),
            gy_deg_s=float(row['gy_deg_s']),
            gz_deg_s=float(row['gz_deg_s']),
            temp_c=float(row['temp_c']),
            valid=True
        ))

    status = calibrator.calibrate(calib_samples)
    assert status == CalibrationStatus.SUCCESS

    # Feed all samples into pipeline
    accepted_count = 0
    for _, row in df_seq.iterrows():
        sample = ImuScaledSample(
            timestamp_ms=int(row['timestamp_ms']),
            ax_mps2=float(row['ax_mps2']),
            ay_mps2=float(row['ay_mps2']),
            az_mps2=float(row['az_mps2']),
            gx_deg_s=float(row['gx_deg_s']),
            gy_deg_s=float(row['gy_deg_s']),
            gz_deg_s=float(row['gz_deg_s']),
            temp_c=float(row['temp_c']),
            valid=bool(row['valid'])
        )
        accepted, _ = pipeline.process(sample)
        if accepted:
            accepted_count += 1
            calibrated = calibrator.apply(sample)
            assert calibrated.valid is True

    assert accepted_count == len(df_seq)
    assert pipeline.valid_samples == len(df_seq)
