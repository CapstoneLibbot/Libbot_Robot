from __future__ import annotations

from datetime import datetime, timezone
import json
import threading
import time
from typing import Any, Callable, Dict, Optional
from urllib import request


class TelemetryPublisher:
    """Collects robot telemetry state and publishes it at a steady rate (~5 Hz)."""

    def __init__(
        self,
        mqtt_transport: Any,
        state_provider: Callable[[float], Dict[str, Any]],
        *,
        telemetry_hz: float = 5.0,
        backend_url: str = "",
        runtime_id: str = "real",
    ) -> None:
        self._mqtt_transport = mqtt_transport
        self._state_provider = state_provider
        self._telemetry_hz = max(0.5, float(telemetry_hz))
        self._backend_url = backend_url.rstrip("/")
        self._runtime_id = runtime_id
        self._running = False
        self._last_error_log = 0.0

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self) -> None:
        self._running = False

    def publish_once(self) -> None:
        now = time.monotonic()
        payload = self._state_provider(now)
        if "timestamp" not in payload:
            payload["timestamp"] = datetime.now(timezone.utc).isoformat()
        if self._mqtt_transport is not None:
            self._mqtt_transport.publish_telemetry(payload)
            return
        if not self._backend_url:
            return
        body = json.dumps(payload).encode("utf-8")
        req = request.Request(
            f"{self._backend_url}/api/robot-runtimes/{self._runtime_id}/telemetry",
            data=body,
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with request.urlopen(req, timeout=2.0):
            pass

    def _loop(self) -> None:
        interval = 1.0 / self._telemetry_hz
        while self._running:
            started = time.monotonic()
            try:
                self.publish_once()
            except Exception as exc:
                now = time.monotonic()
                if now - self._last_error_log >= 5.0:
                    print(f"Telemetry delivery failed: {exc}", flush=True)
                    self._last_error_log = now
            time.sleep(max(0.0, interval - (time.monotonic() - started)))
