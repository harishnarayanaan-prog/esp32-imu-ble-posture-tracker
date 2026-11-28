"""Deterministic 50 Hz Sensor Simulation Engine with 12 Scenarios.

Uses the authentic Python pipeline:
- ImuCalibrator (stationary calibration)
- OrientationEstimator (Complementary Filter, alpha=0.96)
- PostureClassifier (Hysteresis & 1500 ms dwell filter)
- MotionDetector (Thoracic periodic stepping cadence & dynamic accel)
- ActuatorController (Resonant buzzer & haptic simulation)
- PostureAlertManager (Walking suppression, 3000 ms cooldown, escalation)
- BlePayloadCodec (14-byte BLE payload encoding & verification)
"""

import math
import time
import asyncio
import numpy as np
from typing import Dict, Any, Optional, List, Tuple
from collections import deque

from simulation.imu_pipeline import (
    GRAVITY_STANDARD_MPS2,
    ImuCalibratedSample,
    CalibrationStatus,
    MountingOrientation,
    OrientationEstimator,
    PostureClassifier,
    PostureConfig,
    PostureState,
    MotionDetector,
    MotionConfig,
    MotionState,
    ActuatorController,
    AlertConfig,
    AlertType,
    PostureAlertManager,
    BlePayloadCodec
)
from dashboard.backend.models.telemetry import (
    TelemetryDataPoint,
    PostureStateEnum,
    MotionStateEnum,
    AlertTypeEnum,
    CalibrationStatusEnum,
    TelemetrySource,
    ActuatorStatusModel
)
from dashboard.backend.services.alert_history import AlertHistoryManager


SCENARIOS_DESC = {
    "upright_stationary_sitting": "1. Upright stationary sitting (Pitch ~0 deg, Roll ~0 deg, Stationary)",
    "upright_standing": "2. Upright standing (Pitch ~2 deg, Roll ~0 deg, Slight postural sway)",
    "forward_slouch": "3. Forward slouch (Pitch ~20 deg, Dwell > 1.5s -> Alert firing)",
    "left_lateral_lean": "4. Left lateral lean (Roll ~-16 deg, Dwell > 1.5s -> Alert firing)",
    "right_lateral_lean": "5. Right lateral lean (Roll ~+16 deg, Dwell > 1.5s -> Alert firing)",
    "walking_while_upright": "6. Walking while upright (2 Hz step rhythm, alerts suppressed)",
    "walking_while_slouching": "7. Walking while slouching (Slouched posture + Walking -> Alerts suppressed)",
    "walk_to_stationary_slouch": "8. Walking to stationary while slouching (Fresh 1.5s dwell enforced on stop)",
    "irregular_movement": "9. Irregular chaotic movement (Rapid random jars -> MOTION_UNCERTAIN)",
    "sensor_disconnection": "10. Sensor disconnection (Hardware fault, readings drop, valid=False)",
    "invalid_imu_readings": "11. Invalid IMU readings (NaN / extreme saturation values)",
    "repeated_slouch_escalation": "12. Repeated slouch and alert escalation (Sustained > 5.0s -> DUAL alert)"
}


class SimulationEngine:
    """Simulates 50 Hz sensor dynamics and yields downsampled 10 Hz dashboard telemetry."""

    def __init__(self, alert_history: Optional[AlertHistoryManager] = None):
        self.alert_history = alert_history or AlertHistoryManager()
        self.active_scenario = "upright_stationary_sitting"
        self.is_running = False
        self.seed = 42
        self.rng = np.random.default_rng(self.seed)

        # Core pipeline instances
        self.estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
        self.classifier = PostureClassifier()
        self.motion_detector = MotionDetector()
        self.actuator = ActuatorController()
        self.alert_mgr = PostureAlertManager(actuator=self.actuator)

        # Simulation state
        self.sim_time_ms = 0
        self.sequence_id = 0
        self.step_counter = 0

        # Ring buffer of latest telemetry (up to 500 points = 50 seconds at 10 Hz)
        self.history_buffer: deque = deque(maxlen=500)
        self.latest_telemetry: Optional[TelemetryDataPoint] = None

    def reset(self, scenario_id: Optional[str] = None):
        if scenario_id and scenario_id in SCENARIOS_DESC:
            self.active_scenario = scenario_id
        self.sim_time_ms = 0
        self.step_counter = 0
        self.estimator.reset()
        self.classifier.reset()
        self.motion_detector.reset()
        self.alert_mgr.reset()

    def set_scenario(self, scenario_id: str) -> bool:
        if scenario_id in SCENARIOS_DESC:
            self.active_scenario = scenario_id
            self.sim_time_ms = 0
            self.step_counter = 0
            self.estimator.reset()
            self.classifier.reset()
            self.motion_detector.reset()
            self.alert_mgr.reset()
            return True
        return False

    def generate_single_sample(self, delta_ms: int = 20) -> ImuCalibratedSample:
        """Generates realistic 50 Hz IMU physical quantities for the current scenario."""
        self.sim_time_ms += delta_ms
        t_sec = self.sim_time_ms / 1000.0

        target_pitch = 0.0
        target_roll = 0.0
        step_impulse = 0.0
        valid = True
        is_disconnected = False

        scenario = self.active_scenario

        if scenario == "upright_stationary_sitting":
            # Upright sitting with tiny breathing micro-movement
            target_pitch = 0.5 * math.sin(2 * math.pi * 0.25 * t_sec)
            target_roll = 0.2 * math.cos(2 * math.pi * 0.2 * t_sec)

        elif scenario == "upright_standing":
            # Upright standing with gentle postural sway
            target_pitch = 2.0 + 0.8 * math.sin(2 * math.pi * 0.3 * t_sec)
            target_roll = 0.6 * math.sin(2 * math.pi * 0.15 * t_sec)

        elif scenario == "forward_slouch":
            # Ramp into forward slouch (22 deg) within first 2 seconds, then sustain
            ramp = min(1.0, t_sec / 2.0)
            target_pitch = 22.0 * ramp
            target_roll = 0.0

        elif scenario == "left_lateral_lean":
            # Ramp into left lean (-16 deg) within 2s, then sustain
            ramp = min(1.0, t_sec / 2.0)
            target_pitch = 0.0
            target_roll = -16.0 * ramp

        elif scenario == "right_lateral_lean":
            # Ramp into right lean (+16 deg) within 2s, then sustain
            ramp = min(1.0, t_sec / 2.0)
            target_pitch = 0.0
            target_roll = 16.0 * ramp

        elif scenario == "walking_while_upright":
            # Upright posture (~2 deg) with 2 Hz periodic walking vertical acceleration
            target_pitch = 2.0 + 1.0 * math.sin(2 * math.pi * 2.0 * t_sec)
            target_roll = 1.2 * math.sin(2 * math.pi * 1.0 * t_sec)
            # Dynamic vertical step impulse at 2 Hz
            step_phase = math.sin(2 * math.pi * 2.0 * t_sec)
            step_impulse = 2.2 * max(0.0, step_phase)

        elif scenario == "walking_while_slouching":
            # Slouched posture (20 deg) + 2 Hz walking steps
            target_pitch = 20.0 + 1.0 * math.sin(2 * math.pi * 2.0 * t_sec)
            target_roll = 0.0
            step_phase = math.sin(2 * math.pi * 2.0 * t_sec)
            step_impulse = 2.2 * max(0.0, step_phase)

        elif scenario == "walk_to_stationary_slouch":
            # First 4 seconds: walking while slouching. At t >= 4s, stop walking abruptly while staying slouched.
            target_pitch = 20.0
            if t_sec < 4.0:
                step_phase = math.sin(2 * math.pi * 2.0 * t_sec)
                step_impulse = 2.2 * max(0.0, step_phase)
            else:
                step_impulse = 0.0

        elif scenario == "irregular_movement":
            # Chaotic rapid movements (high variance noise)
            target_pitch = 10.0 * math.sin(2 * math.pi * 3.5 * t_sec)
            target_roll = 10.0 * math.cos(2 * math.pi * 2.8 * t_sec)
            step_impulse = float(self.rng.uniform(-5.0, 5.0))

        elif scenario == "sensor_disconnection":
            # At t >= 2s, sensor disconnects
            if t_sec >= 2.0:
                valid = False
                is_disconnected = True

        elif scenario == "invalid_imu_readings":
            # Invalidate data with NaN or extreme values
            if t_sec >= 1.0:
                valid = False

        elif scenario == "repeated_slouch_escalation":
            # Continuous stationary slouch for > 6 seconds to trigger initial alert and escalate to DUAL
            target_pitch = 22.0
            target_roll = 0.0

        # Physical accelerations and rates
        pitch_rad = math.radians(target_pitch)
        roll_rad = math.radians(target_roll)

        if not valid or is_disconnected:
            ax = 0.0
            ay = 0.0
            az = 0.0
            gx = 0.0
            gy = 0.0
            gz = 0.0
            temp = -999.0
        else:
            # Gravity vector decomposition on upright back mount (Y opposes gravity +1g)
            ax = GRAVITY_STANDARD_MPS2 * math.sin(roll_rad) + float(self.rng.normal(0, 0.03))
            ay = (GRAVITY_STANDARD_MPS2 * math.cos(pitch_rad) * math.cos(roll_rad) +
                  step_impulse + float(self.rng.normal(0, 0.03)))
            az = GRAVITY_STANDARD_MPS2 * math.sin(pitch_rad) + float(self.rng.normal(0, 0.03))

            # Gyro rates
            gx = float(self.rng.normal(0, 0.2))
            gy = float(self.rng.normal(0, 0.2))
            gz = float(self.rng.normal(0, 0.2))
            temp = 28.5

        return ImuCalibratedSample(
            timestamp_ms=self.sim_time_ms,
            ax_mps2=ax,
            ay_mps2=ay,
            az_mps2=az,
            gx_deg_s=gx,
            gy_deg_s=gy,
            gz_deg_s=gz,
            temp_c=temp,
            valid=valid,
            calibration_status=CalibrationStatus.SUCCESS
        )

    def step(self) -> TelemetryDataPoint:
        """Advances simulation by 1 sample (20 ms at 50 Hz), runs pipeline, and produces telemetry."""
        sample = self.generate_single_sample(delta_ms=20)
        self.sequence_id = (self.sequence_id + 1) & 0xFFFF

        # 1. Orientation estimation
        angles = self.estimator.update(sample)

        # 2. Posture classification
        posture = self.classifier.update(angles)

        # 3. Walking / motion detection
        motion = self.motion_detector.update(sample)

        # 4. Posture alert manager & actuators
        calibrated = (sample.calibration_status == CalibrationStatus.SUCCESS)
        alert_event = self.alert_mgr.update(posture, motion, calibrated=calibrated)

        # Record alert event in history buffer if fired
        if alert_event and not alert_event.suppressed:
            try:
                alert_enum = AlertTypeEnum[alert_event.alert_type.name]
            except KeyError:
                alert_enum = AlertTypeEnum.NONE

            try:
                posture_enum = PostureStateEnum[alert_event.posture_state.name]
            except KeyError:
                posture_enum = PostureStateEnum.UNKNOWN

            self.alert_history.record_event(
                timestamp_ms=alert_event.timestamp_ms,
                alert_type=alert_enum,
                posture_state=posture_enum,
                dwell_time_ms=alert_event.dwell_time_ms,
                suppressed=alert_event.suppressed,
                reason=alert_event.reason
            )

        # 5. Pack and verify 14-byte BLE payload roundtrip
        ble_pkt = BlePayloadCodec.encode_telemetry(
            timestamp_ms=sample.timestamp_ms,
            pitch_deg=posture.pitch_deg,
            roll_deg=posture.roll_deg,
            posture_state=posture.state,
            sensor_valid=sample.valid,
            calibration_status=sample.calibration_status,
            sequence_id=self.sequence_id
        )
        # Verify decoding
        _ = BlePayloadCodec.decode_telemetry(ble_pkt)

        # Map enums to Pydantic models
        try:
            posture_pydantic = PostureStateEnum[posture.state.name]
        except KeyError:
            posture_pydantic = PostureStateEnum.UNKNOWN

        try:
            motion_pydantic = MotionStateEnum[motion.state.name]
        except KeyError:
            motion_pydantic = MotionStateEnum.STATIONARY

        try:
            alert_pydantic = AlertTypeEnum[self.alert_mgr.current_alert_type.name]
        except KeyError:
            alert_pydantic = AlertTypeEnum.NONE

        try:
            cal_pydantic = CalibrationStatusEnum[sample.calibration_status.name]
        except KeyError:
            cal_pydantic = CalibrationStatusEnum.UNCALIBRATED

        norm_a = math.sqrt(sample.ax_mps2**2 + sample.ay_mps2**2 + sample.az_mps2**2) if sample.valid else 0.0

        act_state = ActuatorStatusModel(
            buzzer_active=self.actuator.state.buzzer_active,
            buzzer_freq_hz=self.actuator.state.buzzer_freq_hz,
            haptic_active=self.actuator.state.haptic_active,
            total_buzzer_activations=self.actuator.state.total_buzzer_activations,
            total_haptic_activations=self.actuator.state.total_haptic_activations
        )

        data_point = TelemetryDataPoint(
            timestamp_ms=sample.timestamp_ms,
            sequence_id=self.sequence_id,
            pitch_deg=round(posture.pitch_deg, 2),
            roll_deg=round(posture.roll_deg, 2),
            posture_state=posture_pydantic,
            sensor_valid=sample.valid,
            calibration_status=cal_pydantic,
            motion_state=motion_pydantic,
            step_cadence_hz=round(motion.step_cadence_hz, 2),
            steps_detected=motion.steps_detected,
            dyn_accel_mps2=round(motion.dyn_accel, 2),
            accel_magnitude_mps2=round(norm_a, 2),
            dwell_time_ms=posture.dwell_time_ms,
            alert_type=alert_pydantic,
            actuator_state=act_state,
            device_connected=sample.valid,
            telemetry_source=TelemetrySource.SIMULATION
        )

        self.latest_telemetry = data_point
        self.history_buffer.append(data_point)
        return data_point
