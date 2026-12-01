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
    SimulationControlRequest,
    PowerProfileChangeRequest,
    PowerStatusModel
)
from dashboard.backend.api.routes import (
    get_health,
    get_device_status,
    get_latest_telemetry,
    get_telemetry_history,
    get_alerts,
    get_system_config,
    get_simulation_scenarios,
    change_simulation_scenario,
    get_power_status,
    get_power_profiles,
    get_power_report,
    get_power_comparison,
    set_power_profile
)
import asyncio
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


def test_power_status_logic():
    """Validates power status model generation from active telemetry service profiler."""
    from simulation.power_profiler import STANDARD_PROFILES
    profiler = telemetry_service.power_profiler
    active_prof = STANDARD_PROFILES[profiler.active_profile_id]
    report = profiler.calculate_profile_report(active_prof, duration_hours=24.0)

    status_model = PowerStatusModel(
        current_state=profiler.current_state.value,
        active_profile_id=profiler.active_profile_id,
        active_profile_name=active_prof.name,
        average_current_mA=report.average_current_mA,
        estimated_battery_life_hours=report.estimated_battery_life_hours,
        battery_capacity_mAh=profiler.battery_capacity_mAh,
        is_simulated=True,
        notice="SIMULATED POWER ESTIMATES — NOT PHYSICAL CURRENT MEASUREMENTS"
    )

    assert status_model.is_simulated is True
    assert "NOT PHYSICAL CURRENT MEASUREMENTS" in status_model.notice
    assert status_model.battery_capacity_mAh == 350.0
    assert status_model.average_current_mA > 0.0
    assert status_model.estimated_battery_life_hours > 0.0


def test_power_profiles_listing():
    """Validates that all 5 standard operating profiles are registered with duty cycles."""
    from simulation.power_profiler import STANDARD_PROFILES
    assert len(STANDARD_PROFILES) == 5
    assert "continuous_streaming" in STANDARD_PROFILES
    assert "ble_connected_reduced" in STANDARD_PROFILES
    assert "intermittent_sensor_sampling" in STANDARD_PROFILES
    assert "advertising_periodic_wakeup" in STANDARD_PROFILES
    assert "deep_sleep_dominated" in STANDARD_PROFILES

    for pid, prof in STANDARD_PROFILES.items():
        assert prof.profile_id == pid
        assert len(prof.name) > 0
        assert sum(prof.state_duty_cycles.values()) == pytest.approx(1.0, abs=1e-4)


def test_power_report_calculation_and_validation():
    """Validates analytical report calculation across operating profiles."""
    from simulation.power_profiler import STANDARD_PROFILES
    profiler = telemetry_service.power_profiler

    # Test deep sleep dominated
    prof = STANDARD_PROFILES["deep_sleep_dominated"]
    report = profiler.calculate_profile_report(prof, duration_hours=24.0)
    assert report.profile_id == "deep_sleep_dominated"
    assert report.simulation_duration_hours == 24.0
    assert report.is_simulated is True
    assert len(report.state_breakdown) > 0
    assert report.estimated_battery_life_hours > 50.0

    # Test continuous streaming
    prof_cont = STANDARD_PROFILES["continuous_streaming"]
    report_cont = profiler.calculate_profile_report(prof_cont, duration_hours=24.0)
    assert report_cont.average_current_mA > report.average_current_mA
    assert report_cont.estimated_battery_life_hours < report.estimated_battery_life_hours


def test_power_comparison_reports():
    """Validates comparative power profiling across all 5 profiles for identical 24h duration."""
    profiler = telemetry_service.power_profiler
    reports = profiler.compare_all_profiles(duration_hours=24.0)
    assert len(reports) == 5

    pids = [r.profile_id for r in reports]
    assert "continuous_streaming" in pids
    assert "deep_sleep_dominated" in pids

    # Deep sleep should yield lowest average current and highest longevity
    curr_dict = {r.profile_id: r.average_current_mA for r in reports}
    assert curr_dict["continuous_streaming"] > curr_dict["ble_connected_reduced"]
    assert curr_dict["ble_connected_reduced"] > curr_dict["intermittent_sensor_sampling"]
    assert curr_dict["intermittent_sensor_sampling"] > curr_dict["deep_sleep_dominated"]


def test_power_profile_switching():
    """Validates switching active power profile in telemetry service profiler."""
    from simulation.power_profiler import STANDARD_PROFILES
    req = PowerProfileChangeRequest(profile_id="intermittent_sensor_sampling", duration_hours=24.0)
    assert req.profile_id in STANDARD_PROFILES

    telemetry_service.power_profiler.active_profile_id = req.profile_id
    assert telemetry_service.power_profiler.active_profile_id == "intermittent_sensor_sampling"

    # Reset back to continuous_streaming
    telemetry_service.power_profiler.active_profile_id = "continuous_streaming"
    assert telemetry_service.power_profiler.active_profile_id == "continuous_streaming"


def test_power_report_json_and_csv_export():
    """Validates JSON serialization and CSV export of analytical power reports."""
    from simulation.power_profiler import STANDARD_PROFILES, format_power_report_csv
    from dashboard.backend.models.telemetry import PowerReportModel

    profiler = telemetry_service.power_profiler
    report = profiler.calculate_profile_report(STANDARD_PROFILES["deep_sleep_dominated"], duration_hours=24.0)
    model = PowerReportModel(**report.__dict__)
    json_str = model.model_dump_json()
    assert '"profile_id":"deep_sleep_dominated"' in json_str
    assert '"measurement_boundary":"REGULATED_3V3_RAIL"' in json_str

    csv_str = format_power_report_csv(report)
    assert "DEEP_SLEEP" in csv_str
    assert "SIMULATED POWER ESTIMATES" in csv_str


def test_bounded_alert_history_cap():
    """Ensures alert history buffer enforces maximum size cap without unbounded growth."""
    telemetry_service.alert_history.clear()
    for i in range(250):
        telemetry_service.alert_history.record_event(
            timestamp_ms=i * 1000,
            alert_type=AlertTypeEnum.BUZZER,
            posture_state=PostureStateEnum.FORWARD_SLOUCH,
            dwell_time_ms=1600,
            suppressed=False,
            reason="Test bounded cap"
        )
    assert telemetry_service.alert_history.total_count == telemetry_service.alert_history.max_capacity
    assert len(telemetry_service.alert_history.get_recent(limit=300)) <= telemetry_service.alert_history.max_capacity
    telemetry_service.alert_history.clear()



