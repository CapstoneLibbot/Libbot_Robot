from __future__ import annotations

import threading
from typing import Any, Callable, Dict, Optional


class Nav2Client:
    """Thread-safe wrapper around Nav2 NavigateToPose action lifecycle & timeouts."""

    def __init__(self, action_client: Any = None) -> None:
        self._action_client = action_client
        self._lock = threading.RLock()
        self._active_goal_id: Optional[str] = None
        self._active_goal_handle: Any = None
        self._generation = 0
        self._submission_timer: Optional[threading.Timer] = None
        self._goal_timer: Optional[threading.Timer] = None

    def bind_action_client(self, action_client: Any) -> None:
        with self._lock:
            self._action_client = action_client

    def server_is_ready(self) -> bool:
        with self._lock:
            if self._action_client is None:
                return False
            try:
                return bool(self._action_client.server_is_ready())
            except Exception:
                return False

    @property
    def active_goal_id(self) -> Optional[str]:
        with self._lock:
            return self._active_goal_id

    def clear_timers(self) -> None:
        with self._lock:
            if self._submission_timer is not None:
                self._submission_timer.cancel()
                self._submission_timer = None
            if self._goal_timer is not None:
                self._goal_timer.cancel()
                self._goal_timer = None

    def start_goal_tracking(
        self,
        goal_id: str,
        *,
        submission_timeout_sec: float = 10.0,
        on_submission_timeout: Optional[Callable[[str, int], None]] = None,
    ) -> int:
        with self._lock:
            self.clear_timers()
            self._generation += 1
            generation = self._generation
            self._active_goal_id = goal_id
            self._active_goal_handle = None
            if on_submission_timeout is not None and submission_timeout_sec > 0.0:
                timer = threading.Timer(
                    submission_timeout_sec,
                    on_submission_timeout,
                    args=(goal_id, generation),
                )
                timer.daemon = True
                timer.start()
                self._submission_timer = timer
            return generation

    def set_goal_handle(self, handle: Any, generation: int) -> bool:
        with self._lock:
            if generation != self._generation:
                return False
            if self._submission_timer is not None:
                self._submission_timer.cancel()
                self._submission_timer = None
            self._active_goal_handle = handle
            return True

    def cancel_active(self) -> bool:
        with self._lock:
            self.clear_timers()
            handle = self._active_goal_handle
            self._active_goal_id = None
            self._active_goal_handle = None
            self._generation += 1
        if handle is not None and hasattr(handle, "cancel_goal_async"):
            try:
                handle.cancel_goal_async()
                return True
            except Exception:
                return False
        return False
