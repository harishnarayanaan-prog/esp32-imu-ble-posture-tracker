"""Unit tests for BLE GATT Binary Telemetry and Status Protocol Codec.

Covers:
- 14-byte telemetry payload encoding and decoding
- 6-byte device status payload encoding and decoding
- Protocol version field validation (0x01)
- Timestamp preservation and resolution
- Centidegree fixed-point conversion and roundtrip accuracy
- PostureState enum mapping
- Truncated and oversized payload rejection
- Malformed header / invalid protocol version rejection
- Boundary values: extreme angles and sequence ID wrap-around
"""

import pytest
import struct

from simulation.imu_pipeline import (
    PostureState,
    CalibrationStatus,
    BlePayloadCodec
)


def test_telemetry_payload_size():
    """Telemetry payload must be strictly 14 bytes."""
    assert BlePayloadCodec.TELEMETRY_SIZE == 14
    assert BlePayloadCodec.STATUS_SIZE == 6


def test_telemetry_encode_decode_roundtrip():
    """Verify perfect lossless roundtrip of normal telemetry packet."""
    ts = 12345678
    pitch = 18.45
    roll = -7.32
    state = PostureState.FORWARD_SLOUCH
    valid = True
    cal = CalibrationStatus.SUCCESS
    seq = 42

    payload = BlePayloadCodec.encode_telemetry(
        timestamp_ms=ts,
        pitch_deg=pitch,
        roll_deg=roll,
        posture_state=state,
        sensor_valid=valid,
        calibration_status=cal,
        sequence_id=seq
    )

    assert len(payload) == 14
    decoded = BlePayloadCodec.decode_telemetry(payload)

    assert decoded['version'] == 0x01
    assert decoded['timestamp_ms'] == ts
    assert pytest.approx(decoded['pitch_deg'], abs=0.01) == pitch
    assert pytest.approx(decoded['roll_deg'], abs=0.01) == roll
    assert decoded['posture_state'] == PostureState.FORWARD_SLOUCH
    assert decoded['sensor_valid'] is True
    assert decoded['calibration_status'] == CalibrationStatus.SUCCESS
    assert decoded['sequence_id'] == 42


def test_device_status_roundtrip():
    """Verify 6-byte device status characteristic encoding and decoding."""
    payload = BlePayloadCodec.encode_status(
        device_ready=True,
        calibration_status=CalibrationStatus.SUCCESS,
        imu_connected=True,
        current_posture_state=PostureState.RIGHT_LEAN,
        ble_client_connected=True
    )

    assert len(payload) == 6
    decoded = BlePayloadCodec.decode_status(payload)

    assert decoded['version'] == 0x01
    assert decoded['device_ready'] is True
    assert decoded['calibration_status'] == CalibrationStatus.SUCCESS
    assert decoded['imu_connected'] is True
    assert decoded['current_posture_state'] == PostureState.RIGHT_LEAN
    assert decoded['ble_client_connected'] is True


def test_truncated_payload_rejection():
    """Payloads shorter than expected length must raise ValueError."""
    # 13 bytes instead of 14
    truncated = b"\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"
    with pytest.raises(ValueError, match="Invalid telemetry payload length"):
        BlePayloadCodec.decode_telemetry(truncated)

    # Status truncated
    with pytest.raises(ValueError, match="Invalid status payload length"):
        BlePayloadCodec.decode_status(b"\x01\x00\x00")


def test_oversized_payload_rejection():
    """Payloads longer than expected length must raise ValueError."""
    oversized = b"\x00" * 16
    with pytest.raises(ValueError, match="Invalid telemetry payload length"):
        BlePayloadCodec.decode_telemetry(oversized)


def test_unsupported_protocol_version():
    """Payload with mismatched version byte must raise ValueError."""
    # Build payload with version = 0x02
    raw = bytearray(BlePayloadCodec.encode_telemetry(
        timestamp_ms=1000,
        pitch_deg=0.0,
        roll_deg=0.0,
        posture_state=PostureState.NEUTRAL,
        sensor_valid=True,
        calibration_status=CalibrationStatus.SUCCESS,
        sequence_id=1
    ))
    raw[0] = 0x99  # Unsupported version

    with pytest.raises(ValueError, match="Unsupported protocol version"):
        BlePayloadCodec.decode_telemetry(bytes(raw))


def test_boundary_values_and_rollover():
    """Check extreme pitch/roll angles and sequence ID wrap-around."""
    payload = BlePayloadCodec.encode_telemetry(
        timestamp_ms=0xFFFFFFFF,
        pitch_deg=-89.99,
        roll_deg=179.99,
        posture_state=PostureState.UNKNOWN,
        sensor_valid=False,
        calibration_status=CalibrationStatus.ERR_HARDWARE_FAULT,
        sequence_id=0x1FFFF  # 17 bits -> should truncate to 16 bits
    )

    decoded = BlePayloadCodec.decode_telemetry(payload)
    assert decoded['timestamp_ms'] == 0xFFFFFFFF
    assert pytest.approx(decoded['pitch_deg'], abs=0.02) == -89.99
    assert pytest.approx(decoded['roll_deg'], abs=0.02) == 179.99
    assert decoded['sequence_id'] == (0x1FFFF & 0xFFFF)
    assert decoded['sensor_valid'] is False
    assert decoded['posture_state'] == PostureState.UNKNOWN
