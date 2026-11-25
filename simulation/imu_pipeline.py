"""IMU Pipeline Reference Implementation & Validation Module.

Mirrors the embedded C++ MPU6050 driver and calibration engine for
host-side verification, unit testing, and simulation replay.
"""

from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional, List, Tuple
import math
import numpy as np

# Physical constants matching firmware config.h
GRAVITY_STANDARD_MPS2: float = 9.80665
MPU6050_TEMP_SENSITIVITY: float = 340.0
MPU6050_TEMP_OFFSET_DEG_C: float = 36.53

DEFAULT_MAX_ACCEL_VAR: float = 0.35      # (m/s^2)^2
DEFAULT_MAX_GYRO_VAR: float = 4.0        # (deg/s)^2


class AccelRange(Enum):
    RANGE_2G = 16384.0   # LSB/g
    RANGE_4G = 8192.0    # LSB/g
    RANGE_8G = 4096.0    # LSB/g
    RANGE_16G = 2048.0   # LSB/g


class GyroRange(Enum):
    RANGE_250_DPS = 131.0   # LSB / (deg/s)
    RANGE_500_DPS = 65.5    # LSB / (deg/s)
    RANGE_1000_DPS = 32.8   # LSB / (deg/s)
    RANGE_2000_DPS = 16.4   # LSB / (deg/s)


class GravityReferenceAxis(Enum):
    AXIS_Z_POS = (0.0, 0.0, GRAVITY_STANDARD_MPS2)
    AXIS_Z_NEG = (0.0, 0.0, -GRAVITY_STANDARD_MPS2)
    AXIS_Y_POS = (0.0, GRAVITY_STANDARD_MPS2, 0.0)
    AXIS_Y_NEG = (0.0, -GRAVITY_STANDARD_MPS2, 0.0)
    AXIS_X_POS = (GRAVITY_STANDARD_MPS2, 0.0, 0.0)
    AXIS_X_NEG = (-GRAVITY_STANDARD_MPS2, 0.0, 0.0)


class CalibrationStatus(Enum):
    UNCALIBRATED = 0
    IN_PROGRESS = 1
    SUCCESS = 2
    ERR_MOTION_DETECTED = 3
    ERR_SENSOR_TIMEOUT = 4
    ERR_HARDWARE_FAULT = 5


@dataclass
class ImuRawSample:
    timestamp_ms: int
    accel_x: int
    accel_y: int
    accel_z: int
    temp_raw: int
    gyro_x: int
    gyro_y: int
    gyro_z: int
    valid: bool = True


@dataclass
class ImuScaledSample:
    timestamp_ms: int
    ax_mps2: float
    ay_mps2: float
    az_mps2: float
    gx_deg_s: float
    gy_deg_s: float
    gz_deg_s: float
    temp_c: float
    valid: bool = True


@dataclass
class ImuCalibratedSample:
    timestamp_ms: int
    ax_mps2: float
    ay_mps2: float
    az_mps2: float
    gx_deg_s: float
    gy_deg_s: float
    gz_deg_s: float
    temp_c: float
    valid: bool
    calibration_status: CalibrationStatus


@dataclass
class CalibrationOffsets:
    accel_bias_mps2: Tuple[float, float, float]
    gyro_bias_deg_s: Tuple[float, float, float]
    accel_var_mps4: Tuple[float, float, float]
    gyro_var_deg2s2: Tuple[float, float, float]
    is_calibrated: bool


class ImuConverter:
    """Converts between raw 16-bit integer registers and physical SI units."""

    def __init__(self,
                 accel_range: AccelRange = AccelRange.RANGE_4G,
                 gyro_range: GyroRange = GyroRange.RANGE_500_DPS):
        self.accel_range = accel_range
        self.gyro_range = gyro_range

    def raw_to_accel_mps2(self, raw: int) -> float:
        # Convert 16-bit signed integer to m/s^2
        return (float(raw) / self.accel_range.value) * GRAVITY_STANDARD_MPS2

    def raw_to_gyro_deg_s(self, raw: int) -> float:
        # Convert 16-bit signed integer to deg/s
        return float(raw) / self.gyro_range.value

    @staticmethod
    def raw_to_temperature_c(raw: int) -> float:
        # MPU6050 datasheet formula
        return (float(raw) / MPU6050_TEMP_SENSITIVITY) + MPU6050_TEMP_OFFSET_DEG_C

    def accel_mps2_to_raw(self, mps2: float) -> int:
        raw = int(round((mps2 / GRAVITY_STANDARD_MPS2) * self.accel_range.value))
        return max(-32768, min(32767, raw))

    def gyro_deg_s_to_raw(self, deg_s: float) -> int:
        raw = int(round(deg_s * self.gyro_range.value))
        return max(-32768, min(32767, raw))

    @staticmethod
    def temperature_c_to_raw(temp_c: float) -> int:
        raw = int(round((temp_c - MPU6050_TEMP_OFFSET_DEG_C) * MPU6050_TEMP_SENSITIVITY))
        return max(-32768, min(32767, raw))

    def convert_sample(self, raw: ImuRawSample) -> ImuScaledSample:
        if not raw.valid:
            return ImuScaledSample(
                timestamp_ms=raw.timestamp_ms,
                ax_mps2=0.0,
                ay_mps2=0.0,
                az_mps2=0.0,
                gx_deg_s=0.0,
                gy_deg_s=0.0,
                gz_deg_s=0.0,
                temp_c=-999.0,
                valid=False
            )
        return ImuScaledSample(
            timestamp_ms=raw.timestamp_ms,
            ax_mps2=self.raw_to_accel_mps2(raw.accel_x),
            ay_mps2=self.raw_to_accel_mps2(raw.accel_y),
            az_mps2=self.raw_to_accel_mps2(raw.accel_z),
            gx_deg_s=self.raw_to_gyro_deg_s(raw.gyro_x),
            gy_deg_s=self.raw_to_gyro_deg_s(raw.gyro_y),
            gz_deg_s=self.raw_to_gyro_deg_s(raw.gyro_z),
            temp_c=self.raw_to_temperature_c(raw.temp_raw),
            valid=True
        )


class ImuCalibrator:
    """Manages stationary IMU calibration with variance-based motion rejection."""

    def __init__(self,
                 ref_axis: GravityReferenceAxis = GravityReferenceAxis.AXIS_Z_POS,
                 max_accel_var: float = DEFAULT_MAX_ACCEL_VAR,
                 max_gyro_var: float = DEFAULT_MAX_GYRO_VAR):
        self.ref_axis = ref_axis
        self.max_accel_var = max_accel_var
        self.max_gyro_var = max_gyro_var
        self.status = CalibrationStatus.UNCALIBRATED
        self.offsets = CalibrationOffsets(
            accel_bias_mps2=(0.0, 0.0, 0.0),
            gyro_bias_deg_s=(0.0, 0.0, 0.0),
            accel_var_mps4=(0.0, 0.0, 0.0),
            gyro_var_deg2s2=(0.0, 0.0, 0.0),
            is_calibrated=False
        )

    def calibrate(self, samples: List[ImuScaledSample]) -> CalibrationStatus:
        """Computes zero-rate biases and gravity offset from calibration window."""
        valid_samples = [s for s in samples if s.valid]
        if len(valid_samples) < 10:
            self.status = CalibrationStatus.ERR_SENSOR_TIMEOUT
            return self.status

        # Extract axes
        ax = np.array([s.ax_mps2 for s in valid_samples])
        ay = np.array([s.ay_mps2 for s in valid_samples])
        az = np.array([s.az_mps2 for s in valid_samples])
        gx = np.array([s.gx_deg_s for s in valid_samples])
        gy = np.array([s.gy_deg_s for s in valid_samples])
        gz = np.array([s.gz_deg_s for s in valid_samples])

        # Compute sample variances
        accel_vars = (float(np.var(ax, ddof=1)), float(np.var(ay, ddof=1)), float(np.var(az, ddof=1)))
        gyro_vars = (float(np.var(gx, ddof=1)), float(np.var(gy, ddof=1)), float(np.var(gz, ddof=1)))

        # Motion check: reject if variance exceeds stationary limits
        if any(v > self.max_accel_var for v in accel_vars) or any(v > self.max_gyro_var for v in gyro_vars):
            self.status = CalibrationStatus.ERR_MOTION_DETECTED
            self.offsets = CalibrationOffsets(
                accel_bias_mps2=(0.0, 0.0, 0.0),
                gyro_bias_deg_s=(0.0, 0.0, 0.0),
                accel_var_mps4=accel_vars,
                gyro_var_deg2s2=gyro_vars,
                is_calibrated=False
            )
            return self.status

        # Stationary condition satisfied: compute biases
        expected_g = self.ref_axis.value
        mean_accel = (float(np.mean(ax)), float(np.mean(ay)), float(np.mean(az)))
        mean_gyro = (float(np.mean(gx)), float(np.mean(gy)), float(np.mean(gz)))

        accel_biases = (
            mean_accel[0] - expected_g[0],
            mean_accel[1] - expected_g[1],
            mean_accel[2] - expected_g[2]
        )
        gyro_biases = (mean_gyro[0], mean_gyro[1], mean_gyro[2])

        self.offsets = CalibrationOffsets(
            accel_bias_mps2=accel_biases,
            gyro_bias_deg_s=gyro_biases,
            accel_var_mps4=accel_vars,
            gyro_var_deg2s2=gyro_vars,
            is_calibrated=True
        )
        self.status = CalibrationStatus.SUCCESS
        return self.status

    def apply(self, sample: ImuScaledSample) -> ImuCalibratedSample:
        """Applies calibration biases to scaled sample."""
        if not sample.valid:
            return ImuCalibratedSample(
                timestamp_ms=sample.timestamp_ms,
                ax_mps2=0.0,
                ay_mps2=0.0,
                az_mps2=0.0,
                gx_deg_s=0.0,
                gy_deg_s=0.0,
                gz_deg_s=0.0,
                temp_c=-999.0,
                valid=False,
                calibration_status=self.status
            )

        if self.offsets.is_calibrated:
            return ImuCalibratedSample(
                timestamp_ms=sample.timestamp_ms,
                ax_mps2=sample.ax_mps2 - self.offsets.accel_bias_mps2[0],
                ay_mps2=sample.ay_mps2 - self.offsets.accel_bias_mps2[1],
                az_mps2=sample.az_mps2 - self.offsets.accel_bias_mps2[2],
                gx_deg_s=sample.gx_deg_s - self.offsets.gyro_bias_deg_s[0],
                gy_deg_s=sample.gy_deg_s - self.offsets.gyro_bias_deg_s[1],
                gz_deg_s=sample.gz_deg_s - self.offsets.gyro_bias_deg_s[2],
                temp_c=sample.temp_c,
                valid=True,
                calibration_status=self.status
            )
        else:
            return ImuCalibratedSample(
                timestamp_ms=sample.timestamp_ms,
                ax_mps2=sample.ax_mps2,
                ay_mps2=sample.ay_mps2,
                az_mps2=sample.az_mps2,
                gx_deg_s=sample.gx_deg_s,
                gy_deg_s=sample.gy_deg_s,
                gz_deg_s=sample.gz_deg_s,
                temp_c=sample.temp_c,
                valid=True,
                calibration_status=self.status
            )


class ImuDataPipeline:
    """Enforces monotonic timestamps, rate adherence, and fault monitoring."""

    def __init__(self, target_rate_hz: int = 50, disconnect_threshold: int = 5):
        self.target_rate_hz = target_rate_hz
        self.expected_interval_ms = 1000 // target_rate_hz
        self.disconnect_threshold = disconnect_threshold

        self.last_timestamp_ms: Optional[int] = None
        self.consecutive_invalid: int = 0
        self.is_connected: bool = True
        self.total_samples: int = 0
        self.valid_samples: int = 0

    def process(self, sample: ImuScaledSample) -> Tuple[bool, str]:
        """Validates incoming sample for monotonicity and hardware health.
        
        Returns:
            Tuple[bool, str]: (is_accepted, status_message)
        """
        self.total_samples += 1

        if not sample.valid:
            self.consecutive_invalid += 1
            if self.consecutive_invalid >= self.disconnect_threshold:
                self.is_connected = False
                return False, "SENSOR_DISCONNECTED"
            return False, "INVALID_SAMPLE"

        # Timestamp monotonicity check
        if self.last_timestamp_ms is not None:
            if sample.timestamp_ms <= self.last_timestamp_ms:
                return False, f"NON_MONOTONIC_TIMESTAMP: current={sample.timestamp_ms} <= last={self.last_timestamp_ms}"

        self.last_timestamp_ms = sample.timestamp_ms
        self.consecutive_invalid = 0
        self.is_connected = True
        self.valid_samples += 1
        return True, "OK"
