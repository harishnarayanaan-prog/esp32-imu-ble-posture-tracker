"""REST API endpoints for the wearable posture monitoring dashboard."""

from fastapi import APIRouter, HTTPException, Query, status
from typing import List, Dict, Any, Optional

from dashboard.backend.models.telemetry import (
    TelemetryDataPoint,
    DeviceStatusModel,
    AlertRecordModel,
    ScenarioChangeRequest,
    SimulationControlRequest,
    SystemConfigModel
)
from dashboard.backend.services.telemetry_service import telemetry_service
from dashboard.backend.services.simulation_service import SCENARIOS_DESC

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
