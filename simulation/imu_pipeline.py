"""IMU Pipeline Reference Implementation & Validation Module.

Mirrors the embedded C++ MPU6050 driver and calibration engine for
host-side verification, unit testing, and simulation replay.
"""

from dataclasses import dataclass
from enum import Enum, IntEnum, auto
import enum
from typing import Optional, List, Tuple, Dict, Any
import math
import struct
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


# ==============================================================================
# DAY 5: ORIENTATION ESTIMATION, POSTURE CLASSIFICATION & BLE CODEC
# ==============================================================================

class MountingOrientation(Enum):
    UPRIGHT_BACK = 0  # +Y up, +Z back, +X right
    FLAT_BENCH = 1    # +Z up against gravity, +Y forward, +X right


class PostureState(Enum):
    NEUTRAL = 0
    FORWARD_SLOUCH = 1
    LEFT_LEAN = 2
    RIGHT_LEAN = 3
    UNKNOWN = 4


@dataclass
class OrientationAngles:
    pitch_deg: float
    roll_deg: float
    timestamp_ms: int
    valid: bool


@dataclass
class PostureConfig:
    slouch_enter_deg: float = 15.0
    slouch_exit_deg: float = 10.0
    lean_enter_deg: float = 12.0
    lean_exit_deg: float = 8.0
    dwell_time_ms: int = 1500


@dataclass
class PostureReading:
    state: PostureState
    pitch_deg: float
    roll_deg: float
    timestamp_ms: int
    dwell_time_ms: int
    valid: bool


class OrientationEstimator:
    """Complementary filter orientation estimator fusing accelerometer & gyroscope."""

    def __init__(self,
                 alpha: float = 0.96,
                 orientation: MountingOrientation = MountingOrientation.UPRIGHT_BACK,
                 max_dt_sec: float = 0.50):
        self.alpha = float(np.clip(alpha, 0.80, 0.999))
        self.orientation = orientation
        self.max_dt_sec = max_dt_sec

        self.pitch_deg: float = 0.0
        self.roll_deg: float = 0.0
        self.last_timestamp_ms: Optional[int] = None
        self.initialized: bool = False
        self.last_valid: bool = False

    def reset(self) -> None:
        self.pitch_deg = 0.0
        self.roll_deg = 0.0
        self.last_timestamp_ms = None
        self.initialized = False
        self.last_valid = False

    def compute_accel_angles(self, ax: float, ay: float, az: float) -> Tuple[float, float]:
        if self.orientation == MountingOrientation.UPRIGHT_BACK:
            # Upright back mounting: +Y cranial, +Z posterior, +X right
            pitch = math.atan2(az, ay) * (180.0 / math.pi)
            norm_yz = math.sqrt(ay * ay + az * az)
            roll = math.atan2(ax, norm_yz) * (180.0 / math.pi)
            return pitch, roll
        else:
            # Flat bench mounting: +Z up against gravity, +Y forward, +X right
            pitch = math.atan2(-ay, az) * (180.0 / math.pi)
            roll = math.atan2(ax, az) * (180.0 / math.pi)
            return pitch, roll

    def update(self, sample: ImuCalibratedSample) -> OrientationAngles:
        if not sample.valid or not np.all(np.isfinite([
            sample.ax_mps2, sample.ay_mps2, sample.az_mps2,
            sample.gx_deg_s, sample.gy_deg_s, sample.gz_deg_s
        ])):
            self.last_valid = False
            return OrientationAngles(
                pitch_deg=self.pitch_deg,
                roll_deg=self.roll_deg,
                timestamp_ms=sample.timestamp_ms,
                valid=False
            )

        accel_pitch, accel_roll = self.compute_accel_angles(
            sample.ax_mps2, sample.ay_mps2, sample.az_mps2
        )

        if not self.initialized:
            self.pitch_deg = accel_pitch
            self.roll_deg = accel_roll
            self.last_timestamp_ms = sample.timestamp_ms
            self.initialized = True
            self.last_valid = True
            return OrientationAngles(self.pitch_deg, self.roll_deg, sample.timestamp_ms, True)

        dt = 0.0
        if self.last_timestamp_ms is not None and sample.timestamp_ms >= self.last_timestamp_ms:
            dt = (sample.timestamp_ms - self.last_timestamp_ms) / 1000.0

        if dt <= 0.0 or dt > self.max_dt_sec:
            # Gap protection: re-seed filter
            self.pitch_deg = accel_pitch
            self.roll_deg = accel_roll
            self.last_timestamp_ms = sample.timestamp_ms
            self.last_valid = True
            return OrientationAngles(self.pitch_deg, self.roll_deg, sample.timestamp_ms, True)

        self.last_timestamp_ms = sample.timestamp_ms

        if self.orientation == MountingOrientation.UPRIGHT_BACK:
            gyro_pitch_rate = sample.gx_deg_s
            gyro_roll_rate = sample.gz_deg_s
        else:
            gyro_pitch_rate = sample.gx_deg_s
            gyro_roll_rate = sample.gy_deg_s

        accel_norm_g = math.sqrt(
            sample.ax_mps2**2 + sample.ay_mps2**2 + sample.az_mps2**2
        ) / GRAVITY_STANDARD_MPS2

        if accel_norm_g < 0.25 or accel_norm_g > 2.20:
            # Dynamic movement / freefall: pure gyro integration
            self.pitch_deg += gyro_pitch_rate * dt
            self.roll_deg += gyro_roll_rate * dt
        else:
            self.pitch_deg = self.alpha * (self.pitch_deg + gyro_pitch_rate * dt) + (1.0 - self.alpha) * accel_pitch
            self.roll_deg = self.alpha * (self.roll_deg + gyro_roll_rate * dt) + (1.0 - self.alpha) * accel_roll

        if not math.isfinite(self.pitch_deg) or not math.isfinite(self.roll_deg):
            self.pitch_deg = accel_pitch
            self.roll_deg = accel_roll

        self.pitch_deg = float(np.clip(self.pitch_deg, -90.0, 90.0))
        self.roll_deg = float(np.clip(self.roll_deg, -180.0, 180.0))
        self.last_valid = True

        return OrientationAngles(self.pitch_deg, self.roll_deg, sample.timestamp_ms, True)


class PostureClassifier:
    """Hysteresis state machine with dwell-time filter for posture classification."""

    def __init__(self, config: Optional[PostureConfig] = None):
        self.config = config if config is not None else PostureConfig()
        self.active_state = PostureState.UNKNOWN
        self.candidate_state = PostureState.UNKNOWN
        self.state_entry_time_ms: int = 0
        self.candidate_start_time_ms: int = 0
        self.last_timestamp_ms: int = 0
        self.has_valid_orientation: bool = False

    def reset(self) -> None:
        self.active_state = PostureState.UNKNOWN
        self.candidate_state = PostureState.UNKNOWN
        self.state_entry_time_ms = 0
        self.candidate_start_time_ms = 0
        self.last_timestamp_ms = 0
        self.has_valid_orientation = False

    def getState(self) -> PostureState:
        return self.active_state

    def getCandidateState(self) -> PostureState:
        return self.candidate_state

    def evaluate_instantaneous_candidate(self, pitch_deg: float, roll_deg: float) -> PostureState:
        if self.active_state == PostureState.FORWARD_SLOUCH:
            if pitch_deg < self.config.slouch_exit_deg:
                if roll_deg > self.config.lean_enter_deg:
                    return PostureState.RIGHT_LEAN
                if roll_deg < -self.config.lean_enter_deg:
                    return PostureState.LEFT_LEAN
                return PostureState.NEUTRAL
            return PostureState.FORWARD_SLOUCH

        elif self.active_state == PostureState.RIGHT_LEAN:
            if roll_deg < self.config.lean_exit_deg:
                if pitch_deg > self.config.slouch_enter_deg:
                    return PostureState.FORWARD_SLOUCH
                if roll_deg < -self.config.lean_enter_deg:
                    return PostureState.LEFT_LEAN
                return PostureState.NEUTRAL
            return PostureState.RIGHT_LEAN

        elif self.active_state == PostureState.LEFT_LEAN:
            if roll_deg > -self.config.lean_exit_deg:
                if pitch_deg > self.config.slouch_enter_deg:
                    return PostureState.FORWARD_SLOUCH
                if roll_deg > self.config.lean_enter_deg:
                    return PostureState.RIGHT_LEAN
                return PostureState.NEUTRAL
            return PostureState.LEFT_LEAN

        else:  # NEUTRAL or UNKNOWN
            if pitch_deg > self.config.slouch_enter_deg:
                return PostureState.FORWARD_SLOUCH
            if roll_deg > self.config.lean_enter_deg:
                return PostureState.RIGHT_LEAN
            if roll_deg < -self.config.lean_enter_deg:
                return PostureState.LEFT_LEAN
            return PostureState.NEUTRAL

    def update(self, angles: OrientationAngles) -> PostureReading:
        self.last_timestamp_ms = angles.timestamp_ms

        if not angles.valid:
            return PostureReading(
                state=self.active_state,
                pitch_deg=angles.pitch_deg,
                roll_deg=angles.roll_deg,
                timestamp_ms=angles.timestamp_ms,
                dwell_time_ms=0,
                valid=False
            )

        self.has_valid_orientation = True
        instantaneous = self.evaluate_instantaneous_candidate(angles.pitch_deg, angles.roll_deg)

        if self.active_state == PostureState.UNKNOWN:
            self.active_state = instantaneous
            self.candidate_state = instantaneous
            self.state_entry_time_ms = angles.timestamp_ms
            self.candidate_start_time_ms = angles.timestamp_ms
            return PostureReading(
                state=self.active_state,
                pitch_deg=angles.pitch_deg,
                roll_deg=angles.roll_deg,
                timestamp_ms=angles.timestamp_ms,
                dwell_time_ms=0,
                valid=True
            )

        if self.last_timestamp_ms is not None and (angles.timestamp_ms - self.last_timestamp_ms) > 500:
            # Timestamp gap protection: reset dwell reference across gaps
            self.candidate_start_time_ms = angles.timestamp_ms
            self.state_entry_time_ms = angles.timestamp_ms

        if instantaneous != self.active_state:
            if instantaneous != self.candidate_state:
                self.candidate_state = instantaneous
                self.candidate_start_time_ms = angles.timestamp_ms

            candidate_duration = max(0, angles.timestamp_ms - self.candidate_start_time_ms)
            if candidate_duration >= self.config.dwell_time_ms:
                self.active_state = self.candidate_state
                self.state_entry_time_ms = self.candidate_start_time_ms
        else:
            self.candidate_state = self.active_state
            self.candidate_start_time_ms = angles.timestamp_ms

        active_dwell = max(0, angles.timestamp_ms - self.state_entry_time_ms)
        return PostureReading(
            state=self.active_state,
            pitch_deg=angles.pitch_deg,
            roll_deg=angles.roll_deg,
            timestamp_ms=angles.timestamp_ms,
            dwell_time_ms=active_dwell,
            valid=True
        )

    @staticmethod
    def state_to_string(state: PostureState) -> str:
        return state.name


class BlePayloadCodec:
    """Encodes and decodes 14-byte BLE telemetry and 6-byte device status binary payloads."""

    SERVICE_UUID = "19B10000-E8F2-537E-4F6C-D104768A1214"
    TELEMETRY_CHAR_UUID = "19B10001-E8F2-537E-4F6C-D104768A1214"
    STATUS_CHAR_UUID = "19B10002-E8F2-537E-4F6C-D104768A1214"

    PROTOCOL_VERSION = 0x01
    TELEMETRY_FORMAT = "<BIhhBBB H"  # 1+4+2+2+1+1+1+2 = 14 bytes
    TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FORMAT)

    STATUS_FORMAT = "<BBBBBB"  # 6 bytes
    STATUS_SIZE = struct.calcsize(STATUS_FORMAT)

    @classmethod
    def encode_telemetry(cls,
                         timestamp_ms: int,
                         pitch_deg: float,
                         roll_deg: float,
                         posture_state: PostureState,
                         sensor_valid: bool,
                         calibration_status: CalibrationStatus,
                         sequence_id: int) -> bytes:
        pitch_centi = int(round(pitch_deg * 100.0))
        pitch_centi = max(-32768, min(32767, pitch_centi))

        roll_centi = int(round(roll_deg * 100.0))
        roll_centi = max(-32768, min(32767, roll_centi))

        seq = sequence_id & 0xFFFF

        return struct.pack(
            cls.TELEMETRY_FORMAT,
            cls.PROTOCOL_VERSION,
            timestamp_ms & 0xFFFFFFFF,
            pitch_centi,
            roll_centi,
            posture_state.value,
            1 if sensor_valid else 0,
            calibration_status.value,
            seq
        )

    @classmethod
    def decode_telemetry(cls, payload: bytes) -> Dict[str, Any]:
        if len(payload) != cls.TELEMETRY_SIZE:
            raise ValueError(f"Invalid telemetry payload length: {len(payload)} bytes (expected {cls.TELEMETRY_SIZE})")

        version, ts, pitch_centi, roll_centi, posture_val, valid_val, calib_val, seq = struct.unpack(
            cls.TELEMETRY_FORMAT, payload
        )

        if version != cls.PROTOCOL_VERSION:
            raise ValueError(f"Unsupported protocol version: {version} (expected {cls.PROTOCOL_VERSION})")

        try:
            posture_state = PostureState(posture_val)
        except ValueError:
            posture_state = PostureState.UNKNOWN

        try:
            calib_status = CalibrationStatus(calib_val)
        except ValueError:
            calib_status = CalibrationStatus.UNCALIBRATED

        return {
            "version": version,
            "timestamp_ms": ts,
            "pitch_deg": pitch_centi / 100.0,
            "roll_deg": roll_centi / 100.0,
            "posture_state": posture_state,
            "sensor_valid": bool(valid_val),
            "calibration_status": calib_status,
            "sequence_id": seq
        }

    @classmethod
    def encode_status(cls,
                      device_ready: bool,
                      calibration_status: CalibrationStatus,
                      imu_connected: bool,
                      current_posture_state: PostureState,
                      ble_client_connected: bool) -> bytes:
        return struct.pack(
            cls.STATUS_FORMAT,
            cls.PROTOCOL_VERSION,
            1 if device_ready else 0,
            calibration_status.value,
            1 if imu_connected else 0,
            current_posture_state.value,
            1 if ble_client_connected else 0
        )

    @classmethod
    def decode_status(cls, payload: bytes) -> Dict[str, Any]:
        if len(payload) != cls.STATUS_SIZE:
            raise ValueError(f"Invalid status payload length: {len(payload)} bytes (expected {cls.STATUS_SIZE})")

        version, ready, calib_val, imu_conn, posture_val, ble_conn = struct.unpack(
            cls.STATUS_FORMAT, payload
        )

        if version != cls.PROTOCOL_VERSION:
            raise ValueError(f"Unsupported protocol version: {version} (expected {cls.PROTOCOL_VERSION})")

        try:
            posture_state = PostureState(posture_val)
        except ValueError:
            posture_state = PostureState.UNKNOWN

        try:
            calib_status = CalibrationStatus(calib_val)
        except ValueError:
            calib_status = CalibrationStatus.UNCALIBRATED

        return {
            "version": version,
            "device_ready": bool(ready),
            "calibration_status": calib_status,
            "imu_connected": bool(imu_conn),
            "current_posture_state": posture_state,
            "ble_client_connected": bool(ble_conn)
        }


# ============================================================================
# Day 6 Additions: Motion Detection, Actuator Simulation & Posture Alert Manager
# ============================================================================

class MotionState(enum.IntEnum):
    """Motion classification states."""
    STATIONARY = 0
    WALKING = 1
    MOTION_UNCERTAIN = 2


@dataclass
class MotionReading:
    """Output from motion detection processing."""
    state: MotionState
    dyn_accel: float          # Dynamic acceleration magnitude: ||a|| - g (m/s^2)
    step_cadence_hz: float    # Estimated stepping cadence (Hz), 0.0 if not walking
    steps_detected: int       # Total cumulative steps detected
    timestamp_ms: int         # Milliseconds
    motion_energy: float = 0.0  # Windowed variance / energy of acceleration


@dataclass
class MotionConfig:
    """Configurable thresholds for walking and motion detection."""
    sample_rate_hz: float = 50.0
    gravity_mps2: float = 9.80665
    step_accel_threshold: float = 1.8       # Peak dynamic accel threshold for step (m/s^2)
    min_step_interval_ms: int = 330         # Maximum ~3.0 Hz cadence (333 ms)
    max_step_interval_ms: int = 1200        # Minimum ~0.83 Hz cadence (1200 ms)
    confirm_steps: int = 2                  # Consecutive rhythmic steps required to enter WALKING
    cooldown_ms: int = 1800                 # Silence duration without step to exit WALKING -> STATIONARY
    motion_energy_uncertain_thresh: float = 18.0  # High erratic energy threshold -> MOTION_UNCERTAIN
    timestamp_gap_thresh_ms: int = 500      # Gap duration resetting detector state


class MotionDetector:
    """Detects periodic stepping (walking) and distinguishes from stationary stance or erratic motion.
    
    Mounted on the upper thoracic spine, walking exhibits periodic vertical/resultant acceleration
    peaks between 1.0 and 3.0 Hz (approx. 330 ms to 1200 ms interval).
    """

    def __init__(self, config: Optional[MotionConfig] = None):
        self.config = config or MotionConfig()
        self.state = MotionState.STATIONARY
        self.total_steps = 0
        self.consecutive_steps = 0
        self.last_step_time_ms: Optional[int] = None
        self.last_timestamp_ms: Optional[int] = None
        self.cadence_hz = 0.0
        
        # Peak detection tracking
        self.prev_dyn_accel = 0.0
        self.prev_prev_dyn_accel = 0.0
        self.last_sample_time_ms: Optional[int] = None
        
        # Energy window (rolling variance approximation)
        self.energy_window: List[float] = []
        self.window_size = 25  # 0.5 s at 50 Hz

    def reset(self) -> None:
        self.state = MotionState.STATIONARY
        self.total_steps = 0
        self.consecutive_steps = 0
        self.last_step_time_ms = None
        self.last_timestamp_ms = None
        self.cadence_hz = 0.0
        self.prev_dyn_accel = 0.0
        self.prev_prev_dyn_accel = 0.0
        self.last_sample_time_ms = None
        self.energy_window.clear()

    def update(self, imu_reading: CalibratedReading) -> MotionReading:
        t_ms = imu_reading.timestamp_ms

        if not imu_reading.valid:
            return MotionReading(
                state=MotionState.MOTION_UNCERTAIN,
                dyn_accel=0.0,
                step_cadence_hz=0.0,
                steps_detected=self.total_steps,
                timestamp_ms=t_ms,
                motion_energy=0.0
            )

        # Gap detection
        if self.last_timestamp_ms is not None and (t_ms - self.last_timestamp_ms) > self.config.timestamp_gap_thresh_ms:
            self.consecutive_steps = 0
            self.last_step_time_ms = None
            self.state = MotionState.STATIONARY
            self.cadence_hz = 0.0
            self.energy_window.clear()

        self.last_timestamp_ms = t_ms

        # Compute dynamic acceleration: ||a|| - g
        ax = getattr(imu_reading, 'ax_mps2', getattr(imu_reading, 'ax', 0.0))
        ay = getattr(imu_reading, 'ay_mps2', getattr(imu_reading, 'ay', 0.0))
        az = getattr(imu_reading, 'az_mps2', getattr(imu_reading, 'az', 0.0))
        norm_a = math.sqrt(ax**2 + ay**2 + az**2)
        dyn_accel = abs(norm_a - self.config.gravity_mps2)

        # Track motion energy (variance in rolling window)
        self.energy_window.append(dyn_accel)
        if len(self.energy_window) > self.window_size:
            self.energy_window.pop(0)

        mean_energy = sum(self.energy_window) / len(self.energy_window)
        var_energy = sum((x - mean_energy) ** 2 for x in self.energy_window) / len(self.energy_window)

        # Peak detection: local maximum above threshold
        step_detected = False
        if self.prev_dyn_accel > self.config.step_accel_threshold and \
           self.prev_dyn_accel >= self.prev_prev_dyn_accel and \
           self.prev_dyn_accel >= dyn_accel:
            # Candidate peak at previous sample
            peak_time_ms = self.last_sample_time_ms if self.last_sample_time_ms is not None else t_ms
            
            if self.last_step_time_ms is None:
                # First isolated peak
                self.consecutive_steps = 1
                self.last_step_time_ms = peak_time_ms
                self.total_steps += 1
                step_detected = True
            else:
                interval_ms = peak_time_ms - self.last_step_time_ms
                if self.config.min_step_interval_ms <= interval_ms <= self.config.max_step_interval_ms:
                    # Rhythmic step within valid walking interval
                    self.consecutive_steps += 1
                    self.total_steps += 1
                    self.cadence_hz = 1000.0 / interval_ms
                    self.last_step_time_ms = peak_time_ms
                    step_detected = True
                elif interval_ms > self.config.max_step_interval_ms:
                    # Too much time elapsed: restart rhythmic cadence counting
                    self.consecutive_steps = 1
                    self.total_steps += 1
                    self.last_step_time_ms = peak_time_ms
                    step_detected = True
                else:
                    # Sub-interval bounce / artifact: ignore
                    pass

        # Update state based on rhythm, energy & cooldown
        if var_energy > self.config.motion_energy_uncertain_thresh:
            # High chaotic/erratic energy overrides rhythmic stepping
            self.state = MotionState.MOTION_UNCERTAIN
            self.cadence_hz = 0.0
            self.consecutive_steps = 0
        elif self.consecutive_steps >= self.config.confirm_steps:
            # Check if cooldown has expired
            if self.last_step_time_ms is not None and (t_ms - self.last_step_time_ms) > self.config.cooldown_ms:
                self.state = MotionState.STATIONARY
                self.cadence_hz = 0.0
                self.consecutive_steps = 0
            else:
                self.state = MotionState.WALKING
        else:
            self.state = MotionState.STATIONARY
            self.cadence_hz = 0.0

        # Shift history
        self.prev_prev_dyn_accel = self.prev_dyn_accel
        self.prev_dyn_accel = dyn_accel
        self.last_sample_time_ms = t_ms

        return MotionReading(
            state=self.state,
            dyn_accel=dyn_accel,
            step_cadence_hz=self.cadence_hz if self.state == MotionState.WALKING else 0.0,
            steps_detected=self.total_steps,
            timestamp_ms=t_ms,
            motion_energy=var_energy
        )


class AlertType(enum.IntEnum):
    """Posture alert escalation types."""
    NONE = 0
    BUZZER = 1
    HAPTIC = 2
    DUAL = 3


@dataclass
class AlertEvent:
    """Record of an emitted posture alert event."""
    timestamp_ms: int
    alert_type: AlertType
    posture_state: PostureState
    dwell_time_ms: int
    suppressed: bool = False
    reason: str = ""


@dataclass
class AlertConfig:
    """Timing and escalation thresholds for posture alerts."""
    slouch_alert_dwell_ms: int = 1500     # Dwell time required in slouch before alert fires
    alert_cooldown_ms: int = 3000          # Min interval between repeated alerts (anti-storm)
    buzzer_freq_hz: int = 2700             # Resonant buzzer frequency
    buzzer_duration_ms: int = 200          # Tone duration
    haptic_duration_ms: int = 300          # Vibration pulse duration
    escalation_dwell_ms: int = 5000        # Escalation from single to DUAL after 5s continuous slouch
    default_alert_type: AlertType = AlertType.BUZZER
    enabled: bool = True                   # Master alert enable


class ActuatorState:
    """Internal state tracking of simulated buzzer and haptic feedback."""
    def __init__(self):
        self.buzzer_active = False
        self.buzzer_end_time_ms = 0
        self.buzzer_freq_hz = 0
        self.haptic_active = False
        self.haptic_end_time_ms = 0
        self.total_buzzer_activations = 0
        self.total_haptic_activations = 0


class ActuatorController:
    """Simulates hardware GPIO buzzer and haptic vibration motors."""

    def __init__(self, config: Optional[AlertConfig] = None):
        self.config = config or AlertConfig()
        self.state = ActuatorState()
        self.history: List[Dict[str, Any]] = []

    def trigger(self, alert_type: AlertType, timestamp_ms: int) -> None:
        if alert_type in (AlertType.BUZZER, AlertType.DUAL):
            self.state.buzzer_active = True
            self.state.buzzer_end_time_ms = timestamp_ms + self.config.buzzer_duration_ms
            self.state.buzzer_freq_hz = self.config.buzzer_freq_hz
            self.state.total_buzzer_activations += 1

        if alert_type in (AlertType.HAPTIC, AlertType.DUAL):
            self.state.haptic_active = True
            self.state.haptic_end_time_ms = timestamp_ms + self.config.haptic_duration_ms
            self.state.total_haptic_activations += 1

        self.history.append({
            "timestamp_ms": timestamp_ms,
            "alert_type": alert_type.name,
            "buzzer_active": self.state.buzzer_active,
            "haptic_active": self.state.haptic_active
        })

    def update_timers(self, current_time_ms: int) -> None:
        if self.state.buzzer_active and current_time_ms >= self.state.buzzer_end_time_ms:
            self.state.buzzer_active = False
            self.state.buzzer_freq_hz = 0
        if self.state.haptic_active and current_time_ms >= self.state.haptic_end_time_ms:
            self.state.haptic_active = False


class PostureAlertManager:
    """Motion-aware posture alert manager with suppression during walking and cooldowns.
    
    Enforces the following safety and UX rules:
    1. Alerts are only fired when motion_state == STATIONARY and posture is abnormal (SLOUCH/LEAN).
    2. While WALKING or MOTION_UNCERTAIN, alerts are strictly suppressed.
    3. Transition to WALKING resets posture alert dwell timers.
    4. Upon returning to STATIONARY, the user must maintain abnormal posture for full dwell before alerting.
    5. Anti-alert storm: Once alerted, enforces alert_cooldown_ms before re-alerting unless resolved.
    6. Escalate to DUAL alert if slouching persists beyond escalation_dwell_ms.
    7. Neutral posture immediately resolves alert state and re-arms triggers.
    """

    def __init__(self, alert_config: Optional[AlertConfig] = None, actuator: Optional[ActuatorController] = None):
        self.config = alert_config or AlertConfig()
        self.actuator = actuator or ActuatorController(self.config)
        self.last_alert_time_ms: Optional[int] = None
        self.current_alert_type = AlertType.NONE
        self.alert_events: List[AlertEvent] = []
        self.suppressed_events: List[AlertEvent] = []
        self.last_motion_state = MotionState.STATIONARY
        self.stationary_slouch_start_ms: Optional[int] = None

    def reset(self) -> None:
        self.last_alert_time_ms = None
        self.current_alert_type = AlertType.NONE
        self.alert_events.clear()
        self.suppressed_events.clear()
        self.last_motion_state = MotionState.STATIONARY
        self.stationary_slouch_start_ms = None

    def update(
        self,
        posture: PostureReading,
        motion: MotionReading,
        calibrated: bool = True
    ) -> Optional[AlertEvent]:
        t_ms = posture.timestamp_ms
        self.actuator.update_timers(t_ms)

        # Uncalibrated or master disabled fail-safe
        if not calibrated or not self.config.enabled or not posture.valid:
            self.current_alert_type = AlertType.NONE
            self.stationary_slouch_start_ms = None
            return None

        # Check motion state transition: walking resets stationary dwell timer
        if motion.state == MotionState.WALKING:
            self.stationary_slouch_start_ms = None
            if self.is_abnormal(posture.state):
                event = AlertEvent(
                    timestamp_ms=t_ms,
                    alert_type=AlertType.NONE,
                    posture_state=posture.state,
                    dwell_time_ms=posture.dwell_time_ms,
                    suppressed=True,
                    reason="Walking detected: alert suppressed"
                )
                self.suppressed_events.append(event)
            self.last_motion_state = motion.state
            return None

        if motion.state == MotionState.MOTION_UNCERTAIN:
            self.stationary_slouch_start_ms = None
            if self.is_abnormal(posture.state):
                event = AlertEvent(
                    timestamp_ms=t_ms,
                    alert_type=AlertType.NONE,
                    posture_state=posture.state,
                    dwell_time_ms=posture.dwell_time_ms,
                    suppressed=True,
                    reason="Uncertain motion: alert suppressed"
                )
                self.suppressed_events.append(event)
            self.last_motion_state = motion.state
            return None

        # Motion is STATIONARY here
        self.last_motion_state = MotionState.STATIONARY

        if not self.is_abnormal(posture.state):
            # User is upright/neutral: resolve alert, reset timers
            self.current_alert_type = AlertType.NONE
            self.stationary_slouch_start_ms = None
            return None

        # Abnormal posture while STATIONARY
        if self.stationary_slouch_start_ms is None:
            self.stationary_slouch_start_ms = t_ms

        stationary_dwell = t_ms - self.stationary_slouch_start_ms

        # Check if dwell requirement met
        if stationary_dwell < self.config.slouch_alert_dwell_ms:
            return None

        # Check anti-storm cooldown
        if self.last_alert_time_ms is not None:
            time_since_last_alert = t_ms - self.last_alert_time_ms
            if time_since_last_alert < self.config.alert_cooldown_ms:
                return None

        # Determine alert type (escalation if continuous dwell >= escalation_dwell_ms)
        if stationary_dwell >= self.config.escalation_dwell_ms:
            firing_type = AlertType.DUAL
        else:
            firing_type = self.config.default_alert_type

        # Fire alert
        self.last_alert_time_ms = t_ms
        self.current_alert_type = firing_type
        self.actuator.trigger(firing_type, t_ms)

        event = AlertEvent(
            timestamp_ms=t_ms,
            alert_type=firing_type,
            posture_state=posture.state,
            dwell_time_ms=stationary_dwell,
            suppressed=False,
            reason=f"Stationary {posture.state.name} dwell {stationary_dwell}ms >= {self.config.slouch_alert_dwell_ms}ms"
        )
        self.alert_events.append(event)
        return event

    @staticmethod
    def is_abnormal(state: PostureState) -> bool:
        return state in (PostureState.FORWARD_SLOUCH, PostureState.LEFT_LEAN, PostureState.RIGHT_LEAN)


