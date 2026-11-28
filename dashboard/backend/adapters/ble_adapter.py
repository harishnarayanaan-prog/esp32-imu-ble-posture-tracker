"""BLE Protocol Adapter for parsing Day 5/6 packed binary characteristics.

Faithfully unpacks:
- 14-byte packed binary telemetry:
    version (uint8)
    timestamp_ms (uint32)
    pitch_centi_deg (int16)
    roll_centi_deg (int16)
    posture_state (uint8)
    sensor_valid (uint8)
    calibration_status (uint8)
    sequence_id (uint16)
- 6-byte packed binary device status:
    version (uint8)
    device_ready (uint8)
    calibration_status (uint8)
    imu_connected (uint8)
    current_posture_state (uint8)
    ble_client_connected (uint8)
"""

import struct
from typing import Dict, Any, Optional
from simulation.imu_pipeline import BlePayloadCodec, PostureState, CalibrationStatus
from dashboard.backend.models.telemetry import (
    TelemetryDataPoint,
    DeviceStatusModel,
    PostureStateEnum,
    MotionStateEnum,
    AlertTypeEnum,
    CalibrationStatusEnum,
    TelemetrySource,
    ActuatorStatusModel
)


class BleProtocolAdapter:
    """Decodes raw binary BLE characteristics into structured Python/Pydantic models."""

    @staticmethod
    def decode_telemetry(payload: bytes, source: TelemetrySource = TelemetrySource.BLE_DEVICE) -> TelemetryDataPoint:
        """Parses the authentic 14-byte BLE telemetry packet using BlePayloadCodec."""
        raw = BlePayloadCodec.decode_telemetry(payload)

        # Map to PostureStateEnum safely
        posture_val = raw['posture_state']
        try:
            posture_enum = PostureStateEnum[posture_val.name]
        except (KeyError, AttributeError):
            posture_enum = PostureStateEnum.UNKNOWN

        # Map to CalibrationStatusEnum safely
        cal_val = raw['calibration_status']
        try:
            cal_enum = CalibrationStatusEnum[cal_val.name]
        except (KeyError, AttributeError):
            cal_enum = CalibrationStatusEnum.UNCALIBRATED

        return TelemetryDataPoint(
            timestamp_ms=raw['timestamp_ms'],
            sequence_id=raw['sequence_id'],
            pitch_deg=raw['pitch_deg'],
            roll_deg=raw['roll_deg'],
            posture_state=posture_enum,
            sensor_valid=raw['sensor_valid'],
            calibration_status=cal_enum,
            # Supplementary defaults for fields not carried in 14-byte BLE payload
            motion_state=MotionStateEnum.STATIONARY,
            step_cadence_hz=0.0,
            steps_detected=0,
            dyn_accel_mps2=0.0,
            accel_magnitude_mps2=9.81,
            dwell_time_ms=0,
            alert_type=AlertTypeEnum.NONE,
            actuator_state=ActuatorStatusModel(),
            device_connected=True,
            telemetry_source=source
        )

    @staticmethod
    def decode_device_status(payload: bytes, source: TelemetrySource = TelemetrySource.BLE_DEVICE) -> DeviceStatusModel:
        """Parses the authentic 6-byte BLE device status packet."""
        raw = BlePayloadCodec.decode_device_status(payload)

        posture_val = raw['current_posture_state']
        try:
            posture_enum = PostureStateEnum[posture_val.name]
        except (KeyError, AttributeError):
            posture_enum = PostureStateEnum.UNKNOWN

        cal_val = raw['calibration_status']
        try:
            cal_enum = CalibrationStatusEnum[cal_val.name]
        except (KeyError, AttributeError):
            cal_enum = CalibrationStatusEnum.UNCALIBRATED

        return DeviceStatusModel(
            version=raw['version'],
            device_ready=raw['device_ready'],
            calibration_status=cal_enum,
            imu_connected=raw['imu_connected'],
            current_posture_state=posture_enum,
            ble_client_connected=raw['ble_client_connected'],
            telemetry_source=source,
            last_update_ms=0
        )
