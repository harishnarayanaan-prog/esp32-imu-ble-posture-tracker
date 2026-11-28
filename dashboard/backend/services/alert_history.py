"""Bounded in-memory ring buffer for alert and event records."""

from typing import List, Dict, Any, Optional
from collections import deque
from dashboard.backend.models.telemetry import AlertRecordModel, AlertTypeEnum, PostureStateEnum


class AlertHistoryManager:
    """Stores alert activations, escalations, clearing, and motion events in a bounded ring buffer."""

    def __init__(self, max_capacity: int = 200):
        self.max_capacity = max_capacity
        self._history: deque = deque(maxlen=max_capacity)

    def record_event(
        self,
        timestamp_ms: int,
        alert_type: AlertTypeEnum,
        posture_state: PostureStateEnum,
        dwell_time_ms: int,
        suppressed: bool = False,
        reason: str = ""
    ) -> AlertRecordModel:
        record = AlertRecordModel(
            timestamp_ms=timestamp_ms,
            alert_type=alert_type,
            posture_state=posture_state,
            dwell_time_ms=dwell_time_ms,
            suppressed=suppressed,
            reason=reason
        )
        self._history.appendleft(record)
        return record

    def get_recent(self, limit: int = 50) -> List[AlertRecordModel]:
        return list(self._history)[:limit]

    def clear(self) -> None:
        self._history.clear()

    @property
    def total_count(self) -> int:
        return len(self._history)
