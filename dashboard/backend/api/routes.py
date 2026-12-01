"""REST API endpoints for the wearable posture monitoring dashboard."""

from fastapi import APIRouter, HTTPException, Query, Response, status
from typing import List, Dict, Any, Optional

from dashboard.backend.models.telemetry import (
    TelemetryDataPoint,
    DeviceStatusModel,
    AlertRecordModel,
    ScenarioChangeRequest,
    SimulationControlRequest,
    SystemConfigModel,
    PowerStatusModel,
    PowerReportModel,
    PowerProfileChangeRequest
)
from dashboard.backend.services.telemetry_service import telemetry_service
from dashboard.backend.services.simulation_service import SCENARIOS_DESC
from simulation.power_profiler import STANDARD_PROFILES, format_power_report_csv

router = APIRouter()


@router.get("/health", status_code=status.HTTP_200_OK)
async def get_health():
    """Health check endpoint confirming backend service operational status."""
    return {
        "status": "healthy",
        "service": "esp32-wearable-posture-tracker",
        "mode": telemetry_service.active_source.value,
        "streaming": telemetry_service.is_streaming,
        "active_scenario": telemetry_service.simulator.active_scenario
    }


@router.get("/device/status", response_model=DeviceStatusModel)
async def get_device_status():
    """Returns current device status, calibration, connection, and health."""
    return telemetry_service.get_device_status()


@router.get("/telemetry/latest", response_model=TelemetryDataPoint)
async def get_latest_telemetry():
    """Returns the most recent real-time telemetry data point."""
    return telemetry_service.get_latest_telemetry()


@router.get("/telemetry/history", response_model=List[TelemetryDataPoint])
async def get_telemetry_history(limit: int = Query(default=100, ge=1, le=500)):
    """Returns historical telemetry data points from the rolling ring buffer."""
    return telemetry_service.get_telemetry_history(limit=limit)


@router.get("/alerts", response_model=List[AlertRecordModel])
async def get_alerts(limit: int = Query(default=50, ge=1, le=200)):
    """Returns recent posture alert activations, escalations, and suppression events."""
    return telemetry_service.alert_history.get_recent(limit=limit)


@router.post("/simulation/start")
async def start_simulation(request: Optional[SimulationControlRequest] = None):
    """Starts the 50 Hz simulation engine and 10 Hz WebSocket streaming."""
    if request and request.scenario_id:
        telemetry_service.change_scenario(request.scenario_id)
    await telemetry_service.start_streaming()
    return {
        "status": "started",
        "streaming": telemetry_service.is_streaming,
        "active_scenario": telemetry_service.simulator.active_scenario,
        "update_rate_hz": telemetry_service.update_rate_hz
    }


@router.post("/simulation/stop")
async def stop_simulation():
    """Pauses or stops the simulation loop."""
    await telemetry_service.stop_streaming()
    return {
        "status": "stopped",
        "streaming": telemetry_service.is_streaming
    }


@router.post("/simulation/scenario")
async def change_simulation_scenario(req: ScenarioChangeRequest):
    """Switches the deterministic simulation scenario dynamically."""
    if req.scenario_id not in SCENARIOS_DESC:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Unknown scenario ID '{req.scenario_id}'. Available scenarios: {list(SCENARIOS_DESC.keys())}"
        )
    telemetry_service.change_scenario(req.scenario_id)
    return {
        "status": "success",
        "scenario_id": req.scenario_id,
        "description": SCENARIOS_DESC[req.scenario_id]
    }


@router.get("/simulation/scenarios")
async def get_simulation_scenarios():
    """Lists all available deterministic simulation scenarios."""
    return {
        "active_scenario": telemetry_service.simulator.active_scenario,
        "scenarios": SCENARIOS_DESC
    }


@router.get("/config", response_model=SystemConfigModel)
async def get_system_config():
    """Returns hardware thresholds, BLE packet sizes, and filter parameters."""
    return telemetry_service.config


# ==============================================================================
# Day 8: Power Profiling REST Endpoints
# ==============================================================================

@router.get("/power/status", response_model=PowerStatusModel)
async def get_power_status():
    """Returns the current simulated power state and active profile summary."""
    profiler = telemetry_service.power_profiler
    active_prof = STANDARD_PROFILES.get(profiler.active_profile_id, list(STANDARD_PROFILES.values())[0])
    report = profiler.calculate_profile_report(active_prof, duration_hours=24.0)

    return PowerStatusModel(
        current_state=profiler.current_state.value,
        active_profile_id=profiler.active_profile_id,
        active_profile_name=active_prof.name,
        average_current_mA=report.average_current_mA,
        estimated_battery_life_hours=report.estimated_battery_life_hours,
        battery_capacity_mAh=profiler.battery_capacity_mAh,
        measurement_boundary=profiler.measurement_boundary,
        is_simulated=True,
        notice="SIMULATED POWER ESTIMATES — NOT PHYSICAL CURRENT MEASUREMENTS"
    )


@router.get("/power/profiles")
async def get_power_profiles():
    """Returns all 5 standard operating profiles and their state duty cycles."""
    return {
        "active_profile_id": telemetry_service.power_profiler.active_profile_id,
        "profiles": {
            pid: {
                "profile_id": p.profile_id,
                "name": p.name,
                "description": p.description,
                "state_duty_cycles": {s.value: v for s, v in p.state_duty_cycles.items()}
            }
            for pid, p in STANDARD_PROFILES.items()
        }
    }


@router.get("/power/report", response_model=PowerReportModel)
async def get_power_report(
    profile_id: Optional[str] = Query(default=None),
    duration_hours: float = Query(default=24.0, ge=0.1, le=720.0)
):
    """Calculates detailed analytical energy consumption and battery life."""
    profiler = telemetry_service.power_profiler
    target_id = profile_id or profiler.active_profile_id

    if target_id not in STANDARD_PROFILES:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Unknown profile ID '{target_id}'. Available: {list(STANDARD_PROFILES.keys())}"
        )

    profile = STANDARD_PROFILES[target_id]
    report = profiler.calculate_profile_report(profile, duration_hours=duration_hours)
    return report


@router.get("/power/report/csv")
async def get_power_report_csv(
    profile_id: Optional[str] = Query(default=None),
    duration_hours: float = Query(default=24.0, ge=0.1, le=720.0)
):
    """Exports detailed analytical energy consumption report as CSV."""
    profiler = telemetry_service.power_profiler
    target_id = profile_id or profiler.active_profile_id

    if target_id not in STANDARD_PROFILES:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Unknown profile ID '{target_id}'. Available: {list(STANDARD_PROFILES.keys())}"
        )

    profile = STANDARD_PROFILES[target_id]
    report = profiler.calculate_profile_report(profile, duration_hours=duration_hours)
    csv_body = format_power_report_csv(report)
    return Response(
        content=csv_body,
        media_type="text/csv",
        headers={"Content-Disposition": f"attachment; filename=power_report_{target_id}_{int(duration_hours)}h.csv"}
    )


@router.get("/power/comparison")
async def get_power_comparison(duration_hours: float = Query(default=24.0, ge=0.1, le=720.0)):
    """Returns a comparative report across all 5 operating profiles for identical duration."""
    profiler = telemetry_service.power_profiler
    reports = profiler.compare_all_profiles(duration_hours=duration_hours)
    return {
        "duration_hours": duration_hours,
        "battery_capacity_mAh": profiler.battery_capacity_mAh,
        "reports": reports
    }


@router.post("/power/profile")
async def set_power_profile(req: PowerProfileChangeRequest):
    """Switches the active power operating profile."""
    if req.profile_id not in STANDARD_PROFILES:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Unknown profile ID '{req.profile_id}'. Available: {list(STANDARD_PROFILES.keys())}"
        )

    telemetry_service.power_profiler.active_profile_id = req.profile_id
    profile = STANDARD_PROFILES[req.profile_id]
    report = telemetry_service.power_profiler.calculate_profile_report(profile, duration_hours=req.duration_hours or 24.0)

    return {
        "status": "success",
        "active_profile_id": req.profile_id,
        "profile_name": profile.name,
        "report": report
    }

