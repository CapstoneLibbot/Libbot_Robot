from __future__ import annotations

from enum import Enum
import threading
from typing import Optional


class RobotMode(str, Enum):
    IDLE = "IDLE"
    MAPPING = "MAPPING"
    MANUAL = "MANUAL"
    READY = "READY"
    NAVIGATING = "NAVIGATING"
    EXECUTING_JOB = "EXECUTING_JOB"
    CHARGING = "CHARGING"
    ERROR = "ERROR"


_ALLOWED_TRANSITIONS: dict[RobotMode, set[RobotMode]] = {
    RobotMode.IDLE: {
        RobotMode.IDLE,
        RobotMode.MAPPING,
        RobotMode.MANUAL,
        RobotMode.READY,
        RobotMode.EXECUTING_JOB,
        RobotMode.CHARGING,
        RobotMode.ERROR,
    },
    RobotMode.MAPPING: {
        RobotMode.IDLE,
        RobotMode.MAPPING,
        RobotMode.MANUAL,
        RobotMode.ERROR,
    },
    RobotMode.MANUAL: {
        RobotMode.IDLE,
        RobotMode.READY,
        RobotMode.MAPPING,
        RobotMode.MANUAL,
        RobotMode.ERROR,
    },
    RobotMode.READY: {
        RobotMode.IDLE,
        RobotMode.MAPPING,
        RobotMode.MANUAL,
        RobotMode.READY,
        RobotMode.NAVIGATING,
        RobotMode.EXECUTING_JOB,
        RobotMode.CHARGING,
        RobotMode.ERROR,
    },
    RobotMode.NAVIGATING: {
        RobotMode.IDLE,
        RobotMode.MAPPING,
        RobotMode.MANUAL,
        RobotMode.READY,
        RobotMode.NAVIGATING,
        RobotMode.CHARGING,
        RobotMode.ERROR,
    },
    RobotMode.EXECUTING_JOB: {
        RobotMode.IDLE,
        RobotMode.MAPPING,
        RobotMode.MANUAL,
        RobotMode.READY,
        RobotMode.EXECUTING_JOB,
        RobotMode.CHARGING,
        RobotMode.ERROR,
    },
    RobotMode.CHARGING: {
        RobotMode.IDLE,
        RobotMode.READY,
        RobotMode.MANUAL,
        RobotMode.CHARGING,
        RobotMode.ERROR,
    },
    RobotMode.ERROR: {
        RobotMode.IDLE,
        RobotMode.READY,
        RobotMode.MANUAL,
        RobotMode.MAPPING,
        RobotMode.ERROR,
    },
}


class RobotModeMachine:
    """Thread-safe central state machine for high-level robot operating modes."""

    def __init__(self, initial_mode: RobotMode = RobotMode.IDLE) -> None:
        self._lock = threading.RLock()
        self._mode = initial_mode
        self._previous_mode: Optional[RobotMode] = None
        self._reason: Optional[str] = None

    @property
    def mode(self) -> RobotMode:
        with self._lock:
            return self._mode

    @property
    def previous_mode(self) -> Optional[RobotMode]:
        with self._lock:
            return self._previous_mode

    @property
    def reason(self) -> Optional[str]:
        with self._lock:
            return self._reason

    def can_transition(self, target: RobotMode) -> bool:
        with self._lock:
            return target in _ALLOWED_TRANSITIONS.get(self._mode, set())

    def transition(self, target: RobotMode, *, reason: Optional[str] = None, force: bool = False) -> RobotMode:
        with self._lock:
            if not force and target not in _ALLOWED_TRANSITIONS.get(self._mode, set()):
                raise ValueError(f"Invalid mode transition: {self._mode.value} -> {target.value}")
            if target != self._mode:
                self._previous_mode = self._mode
                self._mode = target
            self._reason = reason
            return self._mode

    def snapshot(self) -> dict[str, Optional[str]]:
        with self._lock:
            return {
                "mode": self._mode.value,
                "previous_mode": self._previous_mode.value if self._previous_mode else None,
                "reason": self._reason,
            }
