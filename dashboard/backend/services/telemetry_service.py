"""Central Telemetry Service orchestrating Simulation/BLE sources and WebSocket broadcast."""

import asyncio
import json
import logging
from typing import List, Dict, Any, Optional, Set
from fastapi import WebSocket, WebSocketDisconnect

from dashboard.backend.models.telemetry import (
    TelemetryDataPoint,
    DeviceStatusModel,
    TelemetrySource,
    PostureStateEnum,
    CalibrationStatusEnum,
    SystemConfigModel
)
from dashboard.backend.services.simulation_service import SimulationEngine, SCENARIOS_DESC
from dashboard.backend.services.alert_history import AlertHistoryManager
from simulation.power_profiler import PowerProfiler, STANDARD_PROFILES, PowerState, PowerReport

logger = logging.getLogger("telemetry_service")


class WebSocketConnectionManager:
    """Manages active WebSocket connections with non-blocking broadcasting and disconnect handling."""

    def __init__(self):
        self.active_connections: Set[WebSocket] = set()

    async def connect(self, websocket: WebSocket):
        await websocket.accept()
        self.active_connections.add(websocket)
        logger.info(f"WebSocket client connected. Active connections: {len(self.active_connections)}")

    def disconnect(self, websocket: WebSocket):
        self.active_connections.discard(websocket)
        logger.info(f"WebSocket client disconnected. Active connections: {len(self.active_connections)}")

    async def broadcast(self, message: dict):
        if not self.active_connections:
            return

        dead_connections = set()
        for connection in list(self.active_connections):
            try:
                await connection.send_json(message)
            except Exception as e:
                logger.warning(f"Failed to send to client: {e}")
                dead_connections.add(connection)

        for dead in dead_connections:
            self.disconnect(dead)


class TelemetryService:
    """Coordinates telemetry sources, downsampling (50 Hz -> 10 Hz), and WebSocket streaming."""

    def __init__(self):
        self.ws_manager = WebSocketConnectionManager()
        self.alert_history = AlertHistoryManager()
        self.simulator = SimulationEngine(alert_history=self.alert_history)
        self.power_profiler = PowerProfiler()

        self.active_source: TelemetrySource = TelemetrySource.SIMULATION
        self.is_streaming = False
        self._stream_task: Optional[asyncio.Task] = None
        self.update_rate_hz = 10.0  # 10 Hz dashboard refresh rate
        self.config = SystemConfigModel()

        # Seed initial data
        self.simulator.reset()
        self.latest_telemetry = self.simulator.step()

    async def start_streaming(self):
        if self.is_streaming:
            return
        self.is_streaming = True
        self._stream_task = asyncio.create_task(self._streaming_loop())
        logger.info("Telemetry streaming loop started.")

    async def stop_streaming(self):
        if not self.is_streaming:
            return
        self.is_streaming = False
        if self._stream_task:
            self._stream_task.cancel()
            try:
                await self._stream_task
            except asyncio.CancelledError:
                pass
            self._stream_task = None
        logger.info("Telemetry streaming loop stopped.")

    async def _streaming_loop(self):
        """Runs 50 Hz physics steps under the hood and broadcasts at 10 Hz."""
        while self.is_streaming:
            try:
                start_time = asyncio.get_event_loop().time()

                # At 10 Hz dashboard rate, advance sensor physics by 5 steps (5 * 20ms = 100ms)
                # to strictly preserve 50 Hz sampling semantics
                for _ in range(5):
                    data_point = self.simulator.step()

                self.latest_telemetry = data_point

                # Broadcast latest downsampled frame to WebSockets
                payload = {
                    "type": "telemetry",
                    "data": data_point.model_dump(),
                    "source": self.active_source.value,
                    "active_scenario": self.simulator.active_scenario,
                    "connected_clients": len(self.ws_manager.active_connections)
                }
                await self.ws_manager.broadcast(payload)

                # Maintain 10 Hz cadence (100 ms)
                elapsed = asyncio.get_event_loop().time() - start_time
                delay = max(0.005, (1.0 / self.update_rate_hz) - elapsed)
                await asyncio.sleep(delay)

            except asyncio.CancelledError:
                break
            except Exception as e:
                logger.error(f"Error in streaming loop: {e}", exc_info=True)
                await asyncio.sleep(0.1)

    def get_latest_telemetry(self) -> TelemetryDataPoint:
        if self.latest_telemetry:
            return self.latest_telemetry
        return self.simulator.step()

    def get_telemetry_history(self, limit: int = 100) -> List[TelemetryDataPoint]:
        return list(self.simulator.history_buffer)[-limit:]

    def get_device_status(self) -> DeviceStatusModel:
        telem = self.get_latest_telemetry()
        return DeviceStatusModel(
            version=1,
            device_ready=telem.sensor_valid,
            calibration_status=telem.calibration_status,
            imu_connected=telem.device_connected,
            current_posture_state=telem.posture_state,
            ble_client_connected=len(self.ws_manager.active_connections) > 0 or self.active_source == TelemetrySource.SIMULATION,
            telemetry_source=self.active_source,
            last_update_ms=telem.timestamp_ms
        )

    def change_scenario(self, scenario_id: str) -> bool:
        success = self.simulator.set_scenario(scenario_id)
        if success:
            logger.info(f"Active simulation scenario changed to: {scenario_id}")
            # Emit immediate step
            self.latest_telemetry = self.simulator.step()
        return success


# Global singleton
telemetry_service = TelemetryService()
