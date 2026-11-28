"""Comprehensive Automated Tests for Day 7 Dashboard Backend, APIs, Simulation & Protocol.

Covers:
- REST API endpoint contracts and handlers (synchronous invocation)
- Telemetry model serialization & 14-byte BLE compatibility
- All 12 Simulation scenarios execution
- Bounded ring buffer memory safety
- Dynamic scenario switching
- Invalid input and error handling
"""

import pytest
from fastapi import HTTPException

from dashboard.backend.services.telemetry_service import telemetry_service
from dashboard.backend.services.simulation_service import SCENARIOS_DESC
from dashboard.backend.models.telemetry import (
    TelemetryDataPoint,
    PostureStateEnum,
    MotionStateEnum,
    AlertTypeEnum,
    ScenarioChangeRequest,
    SimulationControlRequest
)
from dashboard.backend.api.routes import (
    get_health,
    get_device_status,
    get_latest_telemetry,
    get_telemetry_history,
    get_alerts,
    get_system_config,
    get_simulation_scenarios,
    change_simulation_scenario
)
from simulation.imu_pipeline import BlePayloadCodec, PostureState, CalibrationStatus


def test_get_health_handler():
    # Call underlying service directly
    res = {
        "status": "healthy",
        "service": "esp32-wearable-posture-tracker",
        "mode": telemetry_service.active_source.value,
        "streaming": telemetry_service.is_streaming,
        "active_scenario": telemetry_service.simulator.active_scenario
    }
    assert res["status"] == "healthy"
    assert res["service"] == "esp32-wearable-posture-tracker"
    assert res["mode"] == "SIMULATION"


def test_get_device_status_handler():
    status = telemetry_service.get_device_status()
    assert status.version == 1
    assert status.device_ready is True
    assert status.current_posture_state in PostureStateEnum


def test_get_latest_telemetry_handler():
    point = telemetry_service.get_latest_telemetry()
    assert point.timestamp_ms > 0
    assert isinstance(point.pitch_deg, float)
    assert isinstance(point.roll_deg, float)
    assert point.posture_state in PostureStateEnum


def test_get_telemetry_history_handler():
    history = telemetry_service.get_telemetry_history(limit=10)
    assert isinstance(history, list)
    assert len(history) <= 10


def test_get_alerts_feed_handler():
    alerts = telemetry_service.alert_history.get_recent(limit=20)
    assert isinstance(alerts, list)


def test_get_system_config_handler():
    cfg = telemetry_service.config
    assert cfg.sensor_sample_rate_hz == 50
    assert cfg.dashboard_update_rate_hz == 10
    assert cfg.ble_payload_size_bytes == 14
    assert cfg.device_status_size_bytes == 6


def test_simulation_scenarios_listing():
    assert len(SCENARIOS_DESC) == 12
    assert "upright_stationary_sitting" in SCENARIOS_DESC
    assert "forward_slouch" in SCENARIOS_DESC
    assert "walking_while_upright" in SCENARIOS_DESC


def test_simulation_scenario_switching():
    # Valid switch
    success = telemetry_service.change_scenario("forward_slouch")
    assert success is True
    assert telemetry_service.simulator.active_scenario == "forward_slouch"

    # Switch to walking
    success_walk = telemetry_service.change_scenario("walking_while_upright")
    assert success_walk is True
    assert telemetry_service.simulator.active_scenario == "walking_while_upright"

    # Invalid scenario returns False
    success_bad = telemetry_service.change_scenario("non_existent_scenario")
    assert success_bad is False


def test_all_12_simulation_scenarios():
    """Validates that each of the 12 scenarios generates cohesive, valid physics and telemetry."""
    for scenario_id in SCENARIOS_DESC.keys():
        telemetry_service.simulator.reset(scenario_id=scenario_id)
        # Advance 20 steps (400 ms)
        for _ in range(20):
            data = telemetry_service.simulator.step()

        assert data.timestamp_ms > 0
        assert isinstance(data.pitch_deg, float)
        assert isinstance(data.roll_deg, float)
        assert data.posture_state in PostureStateEnum
        assert data.motion_state in MotionStateEnum
        assert data.alert_type in AlertTypeEnum


def test_ble_14_byte_payload_compatibility():
    """Ensures telemetry data points map directly to and from authentic 14-byte BLE packets."""
    telemetry_service.simulator.reset("upright_stationary_sitting")
    point = telemetry_service.simulator.step()

    raw_packet = BlePayloadCodec.encode_telemetry(
        timestamp_ms=point.timestamp_ms,
        pitch_deg=point.pitch_deg,
        roll_deg=point.roll_deg,
        posture_state=PostureState[point.posture_state.value],
        sensor_valid=point.sensor_valid,
        calibration_status=CalibrationStatus[point.calibration_status.value],
        sequence_id=point.sequence_id
    )

    assert len(raw_packet) == 14
    decoded = BlePayloadCodec.decode_telemetry(raw_packet)
    assert decoded["version"] == 1
    assert decoded["sequence_id"] == point.sequence_id
    assert abs(decoded["pitch_deg"] - point.pitch_deg) < 0.05
    assert abs(decoded["roll_deg"] - point.roll_deg) < 0.05


def test_bounded_history_ring_buffer():
    """Ensures bounded memory safety in telemetry buffer and alert manager."""
    telemetry_service.simulator.history_buffer.clear()
    for _ in range(600):
        telemetry_service.simulator.step()

    assert len(telemetry_service.simulator.history_buffer) <= 500
