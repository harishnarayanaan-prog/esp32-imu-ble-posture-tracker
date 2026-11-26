"""IMU Pipeline Reference Implementation & Validation Module.

Mirrors the embedded C++ MPU6050 driver and calibration engine for
host-side verification, unit testing, and simulation replay.
"""

from dataclasses import dataclass
from enum import Enum, auto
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

        if instantaneous != self.active_state:
            if instantaneous != self.candidate_state:
                self.candidate_state = instantaneous
                self.candidate_start_time_ms = angles.timestamp_ms

            candidate_duration = max(0, angles.timestamp_ms - self.candidate_start_time_ms)
            if candidate_duration >= self.config.dwell_time_ms:
                self.active_state = self.candidate_state
                self.state_entry_time_ms = angles.timestamp_ms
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

