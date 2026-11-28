#!/usr/bin/env python3
"""IMU Telemetry Replay & Pipeline Verification Tool.

Reads recorded or synthetic CSV telemetry datasets, feeds them into the
IMU calibration, orientation estimation, and posture classification pipeline,
validates BLE telemetry payload encoding/decoding, and outputs statistical diagnostics.

NOTICE: Replay operates on synthetic datasets. Outputs are strictly labelled
as SIMULATED.
"""

import sys
import time
import argparse
from pathlib import Path
import pandas as pd
import numpy as np

# Ensure local imports work regardless of execution location
script_dir = Path(__file__).resolve().parent
if str(script_dir) not in sys.path:
    sys.path.insert(0, str(script_dir))

from imu_pipeline import (
    ImuScaledSample,
    ImuCalibratedSample,
    ImuCalibrator,
    ImuDataPipeline,
    CalibrationStatus,
    GravityReferenceAxis,
    MountingOrientation,
    OrientationEstimator,
    PostureClassifier,
    PostureState,
    BlePayloadCodec,
    MotionState,
    MotionDetector,
    AlertType,
    AlertConfig,
    ActuatorController,
    PostureAlertManager
)


def load_telemetry_csv(filepath: Path) -> pd.DataFrame:
    """Loads CSV dataset ignoring metadata comment lines."""
    if not filepath.exists():
        raise FileNotFoundError(f"Telemetry file not found: {filepath}")
    return pd.read_csv(filepath, comment='#')


def run_pipeline_replay(csv_path: Path,
                        calib_samples: int = 200,
                        realtime: bool = False,
                        verbose: bool = True) -> dict:
    """Executes pipeline replay over dataset."""
    df = load_telemetry_csv(csv_path)

    calibrator = ImuCalibrator(ref_axis=GravityReferenceAxis.AXIS_Y_POS)
    pipeline = ImuDataPipeline(target_rate_hz=50, disconnect_threshold=5)
    estimator = OrientationEstimator(alpha=0.96, orientation=MountingOrientation.UPRIGHT_BACK)
    classifier = PostureClassifier()
    motion_detector = MotionDetector()
    actuator = ActuatorController()
    alert_mgr = PostureAlertManager(actuator=actuator)

    samples = []
    for _, row in df.iterrows():
        sample = ImuScaledSample(
            timestamp_ms=int(row['timestamp_ms']),
            ax_mps2=float(row['ax_mps2']),
            ay_mps2=float(row['ay_mps2']),
            az_mps2=float(row['az_mps2']),
            gx_deg_s=float(row['gx_deg_s']),
            gy_deg_s=float(row['gy_deg_s']),
            gz_deg_s=float(row['gz_deg_s']),
            temp_c=float(row.get('temp_c', 28.0)),
            valid=bool(int(row['valid']))
        )
        samples.append(sample)

    if verbose:
        print(f"\n==================================================================")
        print(f"REPLAYING DATASET: {csv_path.name}")
        print(f"TOTAL SAMPLES: {len(samples)} | DURATION: {len(samples)/50.0:.2f} s")
        print(f"SIMULATION ENVIRONMENT: Physical Hardware = NOT DETECTED (Synthetic Stream)")
        print(f"==================================================================")

    # 1. Calibration Phase (First N samples)
    calib_slice = samples[:calib_samples]
    cal_status = calibrator.calibrate(calib_slice)

    if verbose:
        print(f"[CALIBRATION STATUS]: {cal_status.name}")
        if cal_status == CalibrationStatus.SUCCESS:
            off = calibrator.offsets
            print(f"  Accel Biases (m/s^2): X={off.accel_bias_mps2[0]:.4f}, Y={off.accel_bias_mps2[1]:.4f}, Z={off.accel_bias_mps2[2]:.4f}")
            print(f"  Gyro Biases (deg/s):   X={off.gyro_bias_deg_s[0]:.4f}, Y={off.gyro_bias_deg_s[1]:.4f}, Z={off.gyro_bias_deg_s[2]:.4f}")
        else:
            print(f"  Operating with uncalibrated baseline (or reference orientation).")

    # 2. Pipeline Streaming Phase
    accepted_samples = 0
    fault_events = []
    pitch_angles = []
    roll_angles = []
    posture_counts = {p.name: 0 for p in PostureState}
    ble_valid_count = 0

    start_wall_time = time.time()
    for i, sample in enumerate(samples):
        accepted, msg = pipeline.process(sample)
        if accepted:
            accepted_samples += 1
            cal = calibrator.apply(sample)
            angles = estimator.update(cal)
            reading = classifier.update(angles)
            motion = motion_detector.update(cal)
            alert = alert_mgr.update(reading, motion, calibrated=(cal_status == CalibrationStatus.SUCCESS))

            pitch_angles.append(reading.pitch_deg)
            roll_angles.append(reading.roll_deg)
            posture_counts[reading.state.name] += 1

            # BLE packet encode/decode check
            pkt = BlePayloadCodec.encode_telemetry(
                timestamp_ms=reading.timestamp_ms,
                pitch_deg=reading.pitch_deg,
                roll_deg=reading.roll_deg,
                posture_state=reading.state,
                sensor_valid=reading.valid,
                calibration_status=cal_status,
                sequence_id=i
            )
            decoded = BlePayloadCodec.decode_telemetry(pkt)
            if decoded['sequence_id'] == (i & 0xFFFF):
                ble_valid_count += 1
        else:
            fault_events.append((sample.timestamp_ms, msg))

        if realtime:
            time.sleep(0.02)  # 50 Hz pacing

    replay_duration = time.time() - start_wall_time

    summary = {
        'total_samples': len(samples),
        'accepted_samples': accepted_samples,
        'rejected_samples': len(samples) - accepted_samples,
        'fault_events_count': len(fault_events),
        'cal_status': cal_status.name,
        'mean_pitch_deg': float(np.mean(pitch_angles)) if pitch_angles else 0.0,
        'max_pitch_deg': float(np.max(pitch_angles)) if pitch_angles else 0.0,
        'mean_roll_deg': float(np.mean(roll_angles)) if roll_angles else 0.0,
        'max_roll_deg': float(np.max(roll_angles)) if roll_angles else 0.0,
        'posture_distribution': posture_counts,
        'ble_verified_packets': ble_valid_count,
        'replay_duration_s': replay_duration
    }

    if verbose:
        print(f"\n[STREAMING SUMMARY]")
        print(f"  Accepted Samples:     {accepted_samples} / {len(samples)} ({accepted_samples/len(samples)*100:.1f}%)")
        print(f"  BLE Valid Packets:    {ble_valid_count} / {accepted_samples}")
        print(f"  Fault Events:         {len(fault_events)}")
        print(f"  Max Pitch (Slump):    {summary['max_pitch_deg']:.2f} deg")
        print(f"  Max Roll (Lean):      {summary['max_roll_deg']:.2f} deg")
        print(f"  Posture Distribution: {posture_counts}")
        print(f"  Execution Time:       {replay_duration:.3f} s")
        print(f"==================================================================\n")

    return summary


def main():
    parser = argparse.ArgumentParser(description="Replay and Validate IMU Telemetry Stream")
    parser.add_argument("--file", type=str, default="data/sample/simulated_end_to_end_session_50hz.csv",
                        help="Path to CSV dataset to replay")
    parser.add_argument("--calib-samples", type=int, default=200,
                        help="Number of initial samples dedicated to stationary calibration")
    parser.add_argument("--realtime", action="store_true",
                        help="Pace replay at physical 50 Hz rate (20ms/sample)")
    args = parser.parse_args()

    csv_path = Path(args.file)
    run_pipeline_replay(csv_path, calib_samples=args.calib_samples, realtime=args.realtime, verbose=True)


if __name__ == "__main__":
    main()
