from __future__ import annotations

import json
import threading
import time
from typing import Any, Dict, Optional
from urllib import request


class MapPublisher:
    """Publishes OccupancyGrid snapshots to Backend via MQTT (with HTTP fallback) and retries."""

    def __init__(
        self,
        mqtt_transport: Any,
        *,
        backend_url: str = "",
        runtime_id: str = "real",
        retry_interval_sec: float = 5.0,
    ) -> None:
        self._mqtt_transport = mqtt_transport
        self._backend_url = backend_url.rstrip("/")
        self._runtime_id = runtime_id
        self._retry_interval_sec = retry_interval_sec
        self._lock = threading.Lock()
        self._latest_grid: Optional[Dict[str, Any]] = None
        self._last_post_monotonic = 0.0
        self._last_error_log = 0.0
        self._running = False

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        threading.Thread(target=self._retry_loop, daemon=True).start()

    def stop(self) -> None:
        self._running = False

    def publish(self, grid: Dict[str, Any]) -> None:
        now = time.monotonic()
        with self._lock:
            self._latest_grid = dict(grid)
            self._last_post_monotonic = now
        self._deliver(grid)

    def _deliver(self, grid: Dict[str, Any]) -> None:
        if self._mqtt_transport is not None:
            self._mqtt_transport.publish_map(grid)
            return
        if not self._backend_url:
            return
        body = json.dumps(grid).encode("utf-8")
        req = request.Request(
            f"{self._backend_url}/api/robot-runtimes/{self._runtime_id}/map",
            data=body,
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with request.urlopen(req, timeout=2.0):
            pass

    def retry_once(self) -> None:
        now = time.monotonic()
        with self._lock:
            if self._latest_grid is None or now - self._last_post_monotonic < self._retry_interval_sec:
                return
            grid = dict(self._latest_grid)
            self._last_post_monotonic = now
        try:
            self._deliver(grid)
        except Exception as exc:
            if now - self._last_error_log >= 5.0:
                print(f"Map delivery retry failed: {exc}", flush=True)
                self._last_error_log = now

    def _retry_loop(self) -> None:
        while self._running:
            self.retry_once()
            time.sleep(1.0)
