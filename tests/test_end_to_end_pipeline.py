"""End-to-End Integration Tests for Wearable Posture Pipeline.

Validates the full pipeline:
Synthetic IMU Samples -> Stationary Calibration -> Monotonic Pipeline Validation ->
Orientation Estimation -> Posture Classification -> BLE Telemetry Notification Encoding.
"""

import pytest
import numpy as np

from simulation.imu_pipeline import (
    GRAVITY_STANDARD_MPS2,
    ImuScaledSample,
    ImuCalibratedSample,
    ImuCalibrator,
    ImuDataPipeline,
    CalibrationStatus,
    MountingOrientation,
    OrientationEstimator,
    PostureClassifier,
    PostureState,
    PostureConfig,
    BlePayloadCodec
)
from simulation.generate_imu_data import generate_comprehensive_session


def test_full_pipeline_multi_stage_transitions():
    """Verify that a full multi-stage session transitions through states correctly."""
    # 45-second session generated deterministically exercising all posture states
    df = generate_comprehensive_session(duration_s=45.0, sample_rate_hz=50, random_seed=42)

    assert len(df) == 2250
    assert 'estimated_pitch_deg' in df.columns
    assert 'estimated_roll_deg' in df.columns
    assert 'classified_posture' in df.columns
    assert 'ble_pkt_valid' in df.columns

    # Verify that all BLE packets were validly encoded
    assert df['ble_pkt_valid'].sum() == len(df)

    # Verify distinct posture states occurred
    observed_states = set(df['classified_posture'].unique())
    assert 'NEUTRAL' in observed_states
    assert 'FORWARD_SLOUCH' in observed_states
    assert 'LEFT_LEAN' in observed_states
    assert 'RIGHT_LEAN' in observed_states


def test_end_to_end_disconnection_and_recovery():
    """Verify end-to-end behavior when sensor drops out and recovers."""
    pipeline = ImuDataPipeline(target_rate_hz=50, disconnect_threshold=5)
    calibrator = ImuCalibrator()
    estimator = OrientationEstimator(alpha=0.96)
    classifier = PostureClassifier(PostureConfig(dwell_time_ms=500))

    # Phase 1: 50 healthy samples
    for i in range(50):
        sample = ImuScaledSample(
            timestamp_ms=i * 20,
            ax_mps2=0.0,
            ay_mps2=GRAVITY_STANDARD_MPS2,
            az_mps2=0.0,
            gx_deg_s=0.0,
            gy_deg_s=0.0,
            gz_deg_s=0.0,
            temp_c=28.0,
            valid=True
        )
        ok, msg = pipeline.process(sample)
        assert ok
        cal = calibrator.apply(sample)
        angles = estimator.update(cal)
        reading = classifier.update(angles)
        assert reading.valid
        assert reading.state == PostureState.NEUTRAL

    # Phase 2: Disconnection for 10 samples
    for i in range(50, 60):
        inv_sample = ImuScaledSample(
            timestamp_ms=i * 20,
            ax_mps2=0.0, ay_mps2=0.0, az_mps2=0.0,
            gx_deg_s=0.0, gy_deg_s=0.0, gz_deg_s=0.0,
            temp_c=-999.0,
            valid=False
        )
        ok, msg = pipeline.process(inv_sample)
        cal = calibrator.apply(inv_sample)
        angles = estimator.update(cal)
        reading = classifier.update(angles)
        assert not reading.valid

    assert not pipeline.is_connected

    # Phase 3: Recovery with forward tilt at t=5000 ms (gap of ~3.8 seconds)
    import math
    rad20 = math.radians(20.0)
    for i in range(50):
        recov_sample = ImuScaledSample(
            timestamp_ms=5000 + i * 20,
            ax_mps2=0.0,
            ay_mps2=GRAVITY_STANDARD_MPS2 * math.cos(rad20),
            az_mps2=GRAVITY_STANDARD_MPS2 * math.sin(rad20),
            gx_deg_s=0.0, gy_deg_s=0.0, gz_deg_s=0.0,
            temp_c=28.0,
            valid=True
        )
        ok, msg = pipeline.process(recov_sample)
        assert ok
        cal = calibrator.apply(recov_sample)
        angles = estimator.update(cal)
        reading = classifier.update(angles)

    assert pipeline.is_connected
    assert reading.valid
    # Sustained 20 deg tilt for 1.0s (50 samples * 20ms) with 500ms dwell should reach FORWARD_SLOUCH
    assert reading.state == PostureState.FORWARD_SLOUCH


def test_ble_telemetry_streaming_payload_consistency():
    """Verify that decoded BLE telemetry matches orientation and classifier state."""
    estimator = OrientationEstimator(alpha=0.96)
    classifier = PostureClassifier()

    sample = ImuCalibratedSample(
        timestamp_ms=12000,
        ax_mps2=0.0,
        ay_mps2=GRAVITY_STANDARD_MPS2,
        az_mps2=0.0,
        gx_deg_s=0.0, gy_deg_s=0.0, gz_deg_s=0.0,
        temp_c=28.5,
        valid=True,
        calibration_status=CalibrationStatus.SUCCESS
    )

    angles = estimator.update(sample)
    reading = classifier.update(angles)

    payload = BlePayloadCodec.encode_telemetry(
        timestamp_ms=reading.timestamp_ms,
        pitch_deg=reading.pitch_deg,
        roll_deg=reading.roll_deg,
        posture_state=reading.state,
        sensor_valid=reading.valid,
        calibration_status=CalibrationStatus.SUCCESS,
        sequence_id=105
    )

    decoded = BlePayloadCodec.decode_telemetry(payload)
    assert decoded['version'] == 1
    assert decoded['timestamp_ms'] == 12000
    assert decoded['posture_state'] == PostureState.NEUTRAL
    assert decoded['sensor_valid'] is True
    assert decoded['sequence_id'] == 105
