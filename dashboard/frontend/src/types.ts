export type PostureState = 'NEUTRAL' | 'FORWARD_SLOUCH' | 'LEFT_LEAN' | 'RIGHT_LEAN' | 'UNKNOWN';
export type MotionState = 'STATIONARY' | 'WALKING' | 'MOTION_UNCERTAIN';
export type AlertType = 'NONE' | 'BUZZER' | 'HAPTIC' | 'DUAL';
export type CalibrationStatus = 'UNCALIBRATED' | 'IN_PROGRESS' | 'SUCCESS' | 'ERR_MOTION_DETECTED' | 'ERR_SENSOR_TIMEOUT' | 'ERR_HARDWARE_FAULT';
export type TelemetrySource = 'SIMULATION' | 'BLE_DEVICE';

export interface ActuatorState {
  buzzer_active: boolean;
  buzzer_freq_hz: number;
  haptic_active: boolean;
  total_buzzer_activations: number;
  total_haptic_activations: number;
}

export interface TelemetryDataPoint {
  timestamp_ms: number;
  sequence_id: number;
  pitch_deg: number;
  roll_deg: number;
  posture_state: PostureState;
  sensor_valid: boolean;
  calibration_status: CalibrationStatus;
  motion_state: MotionState;
  step_cadence_hz: number;
  steps_detected: number;
  dyn_accel_mps2: number;
  accel_magnitude_mps2: number;
  dwell_time_ms: number;
  alert_type: AlertType;
  actuator_state: ActuatorState;
  device_connected: boolean;
  telemetry_source: TelemetrySource;
}

export interface DeviceStatus {
  version: number;
  device_ready: boolean;
  calibration_status: CalibrationStatus;
  imu_connected: boolean;
  current_posture_state: PostureState;
  ble_client_connected: boolean;
  telemetry_source: TelemetrySource;
  last_update_ms: number;
  battery_pct?: number;
}

export interface AlertRecord {
  timestamp_ms: number;
  alert_type: AlertType;
  posture_state: PostureState;
  dwell_time_ms: number;
  suppressed: boolean;
  reason: string;
}

export interface ScenariosMap {
  [id: string]: string;
}
