from __future__ import annotations

import base64
import math
import threading
import time
import uuid
from datetime import datetime, timezone
from typing import Any, Callable, Optional

from hardware.barcode_scanner import BarcodeScanner
from hardware.patrol_evidence import PatrolEvidenceUploader


class PatrolObstacleMonitor:
    """Pause for a confirmed obstacle, record evidence, and let Nav2 replan."""

    BLOCKED_AFTER_SEC = 5.0
    POLL_INTERVAL_SEC = 0.2

    def __init__(
        self,
        *,
        scanner_device: str,
        backend_base_url: str,
        job_id: str,
        runtime_id: str,
        execution_id: str,
        path_id: str,
        waypoint: Any,
        runtime_gateway: Any,
        on_blocked: Optional[Callable[[], bool]] = None,
        incident_latch: Optional[dict] = None,
        deadline: Optional[float] = None,
        media_token_provider: Optional[Callable[[], str]] = None,
    ) -> None:
        self.scanner = BarcodeScanner({"device": scanner_device})
        self.uploader = PatrolEvidenceUploader(
            backend_base_url, job_id, runtime_id, execution_id, timeout_sec=55.0,
            media_token_provider=media_token_provider,
        )
        self.job_id = job_id
        self.path_id = path_id
        self.waypoint = waypoint
        self.runtime_gateway = runtime_gateway
        self.on_blocked = on_blocked
        self.incident_latch = incident_latch if incident_latch is not None else {}
        self.deadline = deadline
        self._stop = threading.Event()
        self._abort = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.interrupted_event = threading.Event()
        self.last_error: Optional[str] = None
        self._saw_ready = False
        self._last_unavailable_reason: Optional[str] = None

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._run,
            name="patrol-obstacle-monitor",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        # Finish the stop-and-evidence phase before a canceled goal is retried.
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        if not self._saw_ready and not self.last_error and not self._abort.is_set():
            self.last_error = self._last_unavailable_reason or "LiDAR obstacle monitoring did not become ready."

    def abort(self) -> None:
        """Allow an operator's workflow cancellation to interrupt the wait."""
        self._abort.set()

    def _run(self) -> None:
        blocked_since = None
        evidence_id = None
        initial_state = None
        cancel_requested = False
        recorded = False
        next_cancel_at = 0.0
        unavailable_since = None
        while not self._abort.is_set():
            state = self.runtime_gateway.get_patrol_obstacle_state()
            now = time.monotonic()
            if self.deadline is not None and now >= self.deadline:
                self.last_error = self.last_error or "Patrol obstacle monitoring exceeded the MOVE deadline."
                return
            if initial_state is None:
                if not state.get("ready", True):
                    self._last_unavailable_reason = state.get("reason") or "LiDAR obstacle monitoring unavailable."
                    unavailable_since = unavailable_since or now
                    if now - unavailable_since >= 3.0:
                        self.last_error = self._last_unavailable_reason
                else:
                    self._saw_ready = True
                    unavailable_since = None
                point = state.get("point")
                if state.get("confirmed") and isinstance(point, dict):
                    prior = self.incident_latch.setdefault("points", [])
                    if any(math.hypot(point["x"] - item["x"], point["y"] - item["y"]) <= 0.5 for item in prior):
                        if self._stop.is_set():
                            return
                        self._abort.wait(self.POLL_INTERVAL_SEC)
                        continue
                    evidence_id = str(uuid.uuid4())
                    initial_state = dict(state)
                else:
                    if self._stop.is_set():
                        return
                    self._abort.wait(self.POLL_INTERVAL_SEC)
                    continue
            if self.on_blocked is not None and (not cancel_requested or not state.get("stopped")) and now >= next_cancel_at:
                try:
                    accepted = bool(self.on_blocked())
                    cancel_requested = cancel_requested or accepted
                    next_cancel_at = now + 1.0
                    if accepted:
                        self.interrupted_event.set()
                        prior = self.incident_latch.setdefault("points", [])
                        point = initial_state["point"]
                        if not any(math.hypot(point["x"] - item["x"], point["y"] - item["y"]) <= 0.5 for item in prior):
                            prior.append(dict(point))
                except Exception as exc:
                    self.last_error = f"Could not pause navigation for patrol obstruction: {exc}"
            if self._stop.is_set() and not cancel_requested:
                return
            if cancel_requested and state.get("stopped") and blocked_since is None:
                blocked_since = now
            if blocked_since is not None and now - blocked_since >= self.BLOCKED_AFTER_SEC:
                if not recorded:
                    try:
                        self._record_obstruction(evidence_id, initial_state or {})
                    except Exception as exc:
                        self.last_error = f"Patrol obstruction report failed: {exc}"
                    recorded = True
                    state = self.runtime_gateway.get_patrol_obstacle_state()
                # Do not reissue a goal while all relevant sensor data is stale.
                if state.get("fresh"):
                    return
            self._abort.wait(self.POLL_INTERVAL_SEC)

    def _record_obstruction(self, evidence_id: str, state: Optional[dict] = None) -> None:
        state = state or {}
        observed_at = datetime.now(timezone.utc).isoformat()
        image: Optional[bytes] = None
        label = None
        confidence = None
        error = None
        try:
            remaining = 12.0 if self.deadline is None else max(0.5, min(12.0, self.deadline - time.monotonic()))
            capture = self.scanner.patrol_command("capture_obstacle", timeout_sec=remaining)
            if capture.get("status") != "captured":
                raise RuntimeError(str(capture.get("message") or "Camera capture failed"))
            image = base64.b64decode(capture.get("image_base64", ""), validate=True)
            error = capture.get("model_error")
        except Exception as exc:
            error = f"Camera capture failed ({type(exc).__name__})."
        name = label or "không xác định"
        self.uploader.timeout_sec = 12.0 if self.deadline is None else max(0.5, min(12.0, self.deadline - time.monotonic()))
        result = self.uploader.upload_and_record(
            evidence_id=evidence_id, evidence_type="OBSERVATION", path_id=self.path_id,
            image=image, observed_at_utc=observed_at, category="OBSTACLE", severity="HIGH",
            message=f"Robot gặp vật cản: {name}.", notify_librarian=True,
            object_label=label, confidence=confidence, sensor_sources=state.get("sources") or [],
            robot_pose=state.get("pose"), classification_error=error,
        )
        if result.get("upload_status") != "UPLOADED":
            self.last_error = str(result.get("upload_error") or "Patrol image was not stored.")

    @staticmethod
    def _endpoint_id(waypoint: Any) -> Optional[str]:
        if isinstance(waypoint, dict):
            value = waypoint.get("endpoint_id", waypoint.get("id"))
            return None if value is None else str(value)
        return None
