from __future__ import annotations

import os
import threading
import time
from typing import Any, Dict, Optional
from urllib import request


class CameraStreamService:
    """Streams JPEG frames from the local IMX500 snapshot server to MQTT."""

    def __init__(self, mqtt_transport: Any) -> None:
        self._mqtt_transport = mqtt_transport
        self._stop_event: Optional[threading.Event] = None
        self._lock = threading.Lock()

    def is_streaming(self) -> bool:
        with self._lock:
            return self._stop_event is not None and not self._stop_event.is_set()

    def start(self, fps: int = 10) -> Dict[str, Any]:
        if self._mqtt_transport is None:
            return {"status": "error", "error": "MQTT transport is not configured."}
        clamped_fps = max(1, min(int(fps), 15))
        with self._lock:
            if self._stop_event is not None and not self._stop_event.is_set():
                return {"status": "accepted", "streaming": True}
            stop_ev = threading.Event()
            self._stop_event = stop_ev
        threading.Thread(
            target=self._worker,
            args=(stop_ev, clamped_fps),
            daemon=True,
        ).start()
        return {"status": "accepted", "streaming": True, "fps": clamped_fps}

    def stop(self) -> Dict[str, Any]:
        with self._lock:
            if self._stop_event is not None:
                self._stop_event.set()
        return {"status": "accepted", "streaming": False}

    def _worker(self, stop_ev: threading.Event, fps: int) -> None:
        port = int(os.getenv("LIBOT_CAMERA_STREAM_PORT", "9012"))
        token = os.getenv("LIBOT_CAMERA_STREAM_TOKEN", "").strip()
        url = f"http://127.0.0.1:{port}/snapshot.jpg"
        interval = 1.0 / fps
        while not stop_ev.is_set():
            started = time.monotonic()
            try:
                req = request.Request(url, method="GET")
                if token:
                    req.add_header("Authorization", f"Bearer {token}")
                with request.urlopen(req, timeout=2.0) as resp:
                    jpeg = resp.read()
                if jpeg and self._mqtt_transport is not None:
                    self._mqtt_transport.publish_camera_frame(jpeg)
            except Exception:
                time.sleep(0.5)
            elapsed = time.monotonic() - started
            if elapsed < interval:
                stop_ev.wait(interval - elapsed)
