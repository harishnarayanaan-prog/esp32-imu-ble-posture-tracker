"""WebSocket router handling live telemetry subscription connections."""

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
import logging
from dashboard.backend.services.telemetry_service import telemetry_service

logger = logging.getLogger("websocket_route")
ws_router = APIRouter()


@ws_router.websocket("/ws/telemetry")
async def websocket_telemetry_endpoint(websocket: WebSocket):
    """Subscribes client to 10 Hz telemetry notifications with automatic connection management."""
    await telemetry_service.ws_manager.connect(websocket)

    # Automatically ensure background streaming is running if clients are connected
    if not telemetry_service.is_streaming:
        await telemetry_service.start_streaming()

    # Send initial snapshot immediately upon connect
    try:
        latest = telemetry_service.get_latest_telemetry()
        await websocket.send_json({
            "type": "initial_state",
            "data": latest.model_dump(),
            "source": telemetry_service.active_source.value,
            "active_scenario": telemetry_service.simulator.active_scenario,
            "connected_clients": len(telemetry_service.ws_manager.active_connections)
        })
    except Exception as e:
        logger.warning(f"Failed to deliver initial snapshot: {e}")

    try:
        while True:
            # Client can send control messages over WebSocket if desired
            data = await websocket.receive_text()
            # Respond to ping
            if data == "ping":
                await websocket.send_text("pong")
    except WebSocketDisconnect:
        telemetry_service.ws_manager.disconnect(websocket)
    except Exception as e:
        logger.error(f"WebSocket client error: {e}")
        telemetry_service.ws_manager.disconnect(websocket)
