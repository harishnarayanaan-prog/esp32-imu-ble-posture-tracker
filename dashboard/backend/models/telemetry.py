"""Pydantic data models for wearable telemetry, device status, and alert history."""

from enum import Enum
from typing import Optional, List, Dict, Any
from pydantic import BaseModel, Field


class TelemetrySource(str, Enum):
    SIMULATION = "SIMULATION"
    BLE_DEVICE = "BLE_DEVICE"


class PostureStateEnum(str, Enum):
    NEUTRAL = "NEUTRAL"
    FORWARD_SLOUCH = "FORWARD_SLOUCH"
    LEFT_LEAN = "LEFT_LEAN"
    RIGHT_LEAN = "RIGHT_LEAN"
    UNKNOWN = "UNKNOWN"


class MotionStateEnum(str, Enum):
    STATIONARY = "STATIONARY"
    WALKING = "WALKING"
    MOTION_UNCERTAIN = "MOTION_UNCERTAIN"


class AlertTypeEnum(str, Enum):
    NONE = "NONE"
    BUZZER = "BUZZER"
    HAPTIC = "HAPTIC"
    DUAL = "DUAL"


class CalibrationStatusEnum(str, Enum):
    UNCALIBRATED = "UNCALIBRATED"
    IN_PROGRESS = "IN_PROGRESS"
    SUCCESS = "SUCCESS"
    ERR_MOTION_DETECTED = "ERR_MOTION_DETECTED"
    ERR_SENSOR_TIMEOUT = "ERR_SENSOR_TIMEOUT"
    ERR_HARDWARE_FAULT = "ERR_HARDWARE_FAULT"


class ActuatorStatusModel(BaseModel):
    buzzer_active: bool = False
    buzzer_freq_hz: int = 0
    haptic_active: bool = False
    total_buzzer_activations: int = 0
    total_haptic_activations: int = 0


class TelemetryDataPoint(BaseModel):
    timestamp_ms: int = Field(..., description="Sensor millisecond timestamp")
    sequence_id: int = Field(..., description="Monotonic sequence counter from BLE packet (0-65535)")
    pitch_deg: float = Field(..., description="Estimated pitch angle in degrees")
    roll_deg: float = Field(..., description="Estimated roll angle in degrees")
    posture_state: PostureStateEnum = Field(..., description="Classified posture state")
    sensor_valid: bool = Field(..., description="IMU hardware health flag")
    calibration_status: CalibrationStatusEnum = Field(..., description="Calibration engine state")

    # Derived and supplementary parameters (Clearly separated from 14-byte BLE payload)
    motion_state: MotionStateEnum = Field(default=MotionStateEnum.STATIONARY, description="Derived walking / motion state")
    step_cadence_hz: float = Field(default=0.0, description="Derived walking cadence in Hz")
    steps_detected: int = Field(default=0, description="Cumulative steps counted")
    dyn_accel_mps2: float = Field(default=0.0, description="Dynamic acceleration magnitude ||a|| - g")
    accel_magnitude_mps2: float = Field(default=9.81, description="Total acceleration norm ||a||")
    dwell_time_ms: int = Field(default=0, description="Posture state dwell duration in ms")
    alert_type: AlertTypeEnum = Field(default=AlertTypeEnum.NONE, description="Active posture alert feedback type")
    actuator_state: ActuatorStatusModel = Field(default_factory=ActuatorStatusModel, description="Actuator status")
    device_connected: bool = Field(default=True, description="Physical/simulated device connection status")
    telemetry_source: TelemetrySource = Field(default=TelemetrySource.SIMULATION, description="Origin of telemetry stream")


class DeviceStatusModel(BaseModel):
    version: int = 1
    device_ready: bool = True
    calibration_status: CalibrationStatusEnum = CalibrationStatusEnum.SUCCESS
    imu_connected: bool = True
    current_posture_state: PostureStateEnum = PostureStateEnum.NEUTRAL
    ble_client_connected: bool = True
    telemetry_source: TelemetrySource = TelemetrySource.SIMULATION
    last_update_ms: int = 0
    battery_pct: Optional[int] = 100


class AlertRecordModel(BaseModel):
    timestamp_ms: int
    alert_type: AlertTypeEnum
    posture_state: PostureStateEnum
    dwell_time_ms: int
    suppressed: bool = False
    reason: str = ""


class ScenarioChangeRequest(BaseModel):
    scenario_id: str = Field(..., description="Identifier of the scenario to execute")


class SimulationControlRequest(BaseModel):
    scenario_id: Optional[str] = "upright_stationary_sitting"
    update_rate_hz: Optional[float] = 10.0


# ==============================================================================
# Day 8: Power Profiling Schemas
# ==============================================================================

class PowerStateBreakdownItem(BaseModel):
    state: str
    duty_cycle_pct: float
    duration_hours: float
    current_mA: float
    energy_mAh: float
    energy_mWh: float
    description: str


class PowerReportModel(BaseModel):
    profile_id: str
    profile_name: str
    simulation_duration_hours: float
    battery_capacity_mAh: float
    usable_capacity_factor: float
    usable_capacity_mAh: float
    supply_voltage_V: float
    average_current_mA: float
    total_energy_mAh: float
    total_energy_mWh: float
    estimated_battery_life_hours: Optional[float]
    estimated_battery_life_days: Optional[float]
    state_breakdown: List[PowerStateBreakdownItem]
    measurement_boundary: str = "REGULATED_3V3_RAIL"
    regulator_efficiency: float = 0.892
    is_simulated: bool = True
    notice: str = "SIMULATED POWER ESTIMATES — NOT PHYSICAL CURRENT MEASUREMENTS"


class PowerProfileChangeRequest(BaseModel):
    profile_id: str = Field(..., description="Identifier of operating profile to activate")
    duration_hours: Optional[float] = Field(default=24.0, ge=0.1, le=720.0)


class PowerStatusModel(BaseModel):
    current_state: str
    active_profile_id: str
    active_profile_name: str
    average_current_mA: float
    estimated_battery_life_hours: Optional[float]
    battery_capacity_mAh: float
    measurement_boundary: str = "REGULATED_3V3_RAIL"
    is_simulated: bool = True
    notice: str = "SIMULATED POWER ESTIMATES — NOT PHYSICAL CURRENT MEASUREMENTS"


class SystemConfigModel(BaseModel):
    sensor_sample_rate_hz: int = 50
    dashboard_update_rate_hz: int = 10
    ble_payload_size_bytes: int = 14
    device_status_size_bytes: int = 6
    slouch_enter_deg: float = 15.0
    slouch_exit_deg: float = 10.0
    lean_enter_deg: float = 12.0
    lean_exit_deg: float = 8.0
    slouch_alert_dwell_ms: int = 1500
    alert_cooldown_ms: int = 3000
    escalation_dwell_ms: int = 5000
    buzzer_freq_hz: int = 2700
    active_source: TelemetrySource = TelemetrySource.SIMULATION
