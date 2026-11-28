"""FastAPI Application Entry Point for Wearable Posture Tracker Dashboard."""

import os
import sys
from pathlib import Path
from contextlib import asynccontextmanager

# Ensure project root is in sys.path
backend_dir = Path(__file__).resolve().parent
project_root = backend_dir.parent.parent
if str(project_root) not in sys.path:
    sys.path.insert(0, str(project_root))

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles

from dashboard.backend.api.routes import router as api_router
from dashboard.backend.api.websocket import ws_router
from dashboard.backend.services.telemetry_service import telemetry_service


@asynccontextmanager
async def lifespan(app: FastAPI):
    # Only start background loop when explicitly running as server, not under test client
    if os.environ.get("ENV") != "testing":
        await telemetry_service.start_streaming()
    yield
    if os.environ.get("ENV") != "testing":
        await telemetry_service.stop_streaming()


app = FastAPI(
    title="ESP32 IMU Posture Tracker Telemetry API",
    description="Real-Time Wearable Monitoring Dashboard Backend & Telemetry Visualization",
    version="1.0.0",
    lifespan=lifespan
)

# Enable CORS for React Vite frontend development server
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Register REST and WebSocket routers
app.include_router(api_router, prefix="/api")
app.include_router(ws_router)

# Mount frontend production build if present
frontend_dist = project_root / "dashboard" / "frontend" / "dist"
if frontend_dist.exists():
    app.mount("/", StaticFiles(directory=str(frontend_dist), html=True), name="frontend")


if __name__ == "__main__":
    import uvicorn
    uvicorn.run("dashboard.backend.main:app", host="0.0.0.0", port=8000, reload=False)
