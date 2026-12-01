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

import json
from pathlib import Path
import pytest
import struct

from simulation.imu_pipeline import (
    PostureState,
    CalibrationStatus,
    BlePayloadCodec
)
from dashboard.backend.adapters.ble_adapter import BleProtocolAdapter
from dashboard.backend.models.telemetry import PostureStateEnum, CalibrationStatusEnum


VECTORS_PATH = Path(__file__).parent / "fixtures" / "ble_protocol_vectors.json"


def _load_vectors():
    with open(VECTORS_PATH, "r", encoding="utf-8") as f:
        return json.load(f)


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


def test_shared_protocol_spec_uuids_and_sizes():
    """Verify Python codec matches shared protocol specification UUIDs and sizes."""
    vectors = _load_vectors()
    spec = vectors["protocol_spec"]
    assert BlePayloadCodec.SERVICE_UUID == spec["service_uuid"]
    assert BlePayloadCodec.TELEMETRY_CHAR_UUID == spec["telemetry_char_uuid"]
    assert BlePayloadCodec.STATUS_CHAR_UUID == spec["status_char_uuid"]
    assert BlePayloadCodec.TELEMETRY_SIZE == spec["telemetry_size_bytes"]
    assert BlePayloadCodec.STATUS_SIZE == spec["status_size_bytes"]
    assert BlePayloadCodec.PROTOCOL_VERSION == spec["expected_version"]


def test_shared_valid_telemetry_vectors():
    """Verify Python BlePayloadCodec and BleProtocolAdapter against shared telemetry test vectors."""
    vectors = _load_vectors()
    for vec in vectors["telemetry_valid_vectors"]:
        raw_bytes = bytes.fromhex(vec["hex"])
        exp = vec["expected"]

        decoded = BlePayloadCodec.decode_telemetry(raw_bytes)
        assert decoded["version"] == exp["version"], vec["name"]
        assert decoded["timestamp_ms"] == exp["timestamp_ms"], vec["name"]
        assert decoded["pitch_deg"] == pytest.approx(exp["pitch_deg"], abs=1e-4), vec["name"]
        assert decoded["roll_deg"] == pytest.approx(exp["roll_deg"], abs=1e-4), vec["name"]
        assert decoded["posture_state"] == PostureState[exp["posture_state"]], vec["name"]
        assert decoded["sensor_valid"] is exp["sensor_valid"], vec["name"]
        assert decoded["calibration_status"] == CalibrationStatus[exp["calibration_status"]], vec["name"]
        assert decoded["sequence_id"] == exp["sequence_id"], vec["name"]

        # Re-encode roundtrip must produce byte-identical hex
        reencoded = BlePayloadCodec.encode_telemetry(
            timestamp_ms=exp["timestamp_ms"],
            pitch_deg=exp["pitch_deg"],
            roll_deg=exp["roll_deg"],
            posture_state=PostureState[exp["posture_state"]],
            sensor_valid=exp["sensor_valid"],
            calibration_status=CalibrationStatus[exp["calibration_status"]],
            sequence_id=exp["sequence_id"]
        )
        assert reencoded.hex() == vec["hex"], f"Re-encode mismatch for {vec['name']}"

        # Also validate BleProtocolAdapter
        model = BleProtocolAdapter.decode_telemetry(raw_bytes)
        assert model.timestamp_ms == exp["timestamp_ms"]
        assert model.pitch_deg == pytest.approx(exp["pitch_deg"], abs=1e-4)
        assert model.roll_deg == pytest.approx(exp["roll_deg"], abs=1e-4)
        assert model.posture_state == PostureStateEnum[exp["posture_state"]]
        assert model.sensor_valid is exp["sensor_valid"]
        assert model.calibration_status == CalibrationStatusEnum[exp["calibration_status"]]
        assert model.sequence_id == exp["sequence_id"]


def test_shared_valid_status_vectors():
    """Verify Python BlePayloadCodec and BleProtocolAdapter against shared device status test vectors."""
    vectors = _load_vectors()
    for vec in vectors["status_valid_vectors"]:
        raw_bytes = bytes.fromhex(vec["hex"])
        exp = vec["expected"]

        decoded = BlePayloadCodec.decode_status(raw_bytes)
        assert decoded["version"] == exp["version"], vec["name"]
        assert decoded["device_ready"] is exp["device_ready"], vec["name"]
        assert decoded["calibration_status"] == CalibrationStatus[exp["calibration_status"]], vec["name"]
        assert decoded["imu_connected"] is exp["imu_connected"], vec["name"]
        assert decoded["current_posture_state"] == PostureState[exp["current_posture_state"]], vec["name"]
        assert decoded["ble_client_connected"] is exp["ble_client_connected"], vec["name"]

        reencoded = BlePayloadCodec.encode_status(
            device_ready=exp["device_ready"],
            calibration_status=CalibrationStatus[exp["calibration_status"]],
            imu_connected=exp["imu_connected"],
            current_posture_state=PostureState[exp["current_posture_state"]],
            ble_client_connected=exp["ble_client_connected"]
        )
        assert reencoded.hex() == vec["hex"], f"Status re-encode mismatch for {vec['name']}"

        model = BleProtocolAdapter.decode_device_status(raw_bytes)
        assert model.version == exp["version"]
        assert model.device_ready is exp["device_ready"]
        assert model.calibration_status == CalibrationStatusEnum[exp["calibration_status"]]
        assert model.imu_connected is exp["imu_connected"]
        assert model.current_posture_state == PostureStateEnum[exp["current_posture_state"]]
        assert model.ble_client_connected is exp["ble_client_connected"]


def test_shared_invalid_vectors_rejection():
    """Verify Python BlePayloadCodec rejects all shared invalid telemetry and status vectors."""
    vectors = _load_vectors()
    for vec in vectors["telemetry_invalid_vectors"]:
        raw_bytes = bytes.fromhex(vec["hex"])
        with pytest.raises(ValueError):
            BlePayloadCodec.decode_telemetry(raw_bytes)

    for vec in vectors["status_invalid_vectors"]:
        raw_bytes = bytes.fromhex(vec["hex"])
        with pytest.raises(ValueError):
            BlePayloadCodec.decode_status(raw_bytes)

