from __future__ import annotations

import base64
import threading
import time
import uuid
from datetime import datetime, timezone
from typing import Any, Callable, Optional

from hardware.barcode_scanner import BarcodeScanner
from hardware.patrol_evidence import PatrolEvidenceUploader


class PatrolObstacleMonitor:
    """Stop a patrol for a directional sonar obstacle and report persistent blocks."""

    BLOCKED_AFTER_SEC = 10.0
    STALL_BEFORE_CHECK_SEC = 2.0
    POLL_INTERVAL_SEC = 0.2
    RETRY_INTERVAL_SEC = 10.0
    REPORT_ATTEMPTS = 3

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
        on_detour: Optional[Callable[[tuple[str, ...]], Any]] = None,
        require_command: bool = False,
    ) -> None:
        self.scanner = BarcodeScanner({"device": scanner_device})
        self.uploader = PatrolEvidenceUploader(
            backend_base_url, job_id, runtime_id, execution_id, timeout_sec=55.0,
        )
        self.job_id = job_id
        self.path_id = path_id
        self.waypoint = waypoint
        self.runtime_gateway = runtime_gateway
        self.on_blocked = on_blocked
        self.on_detour = on_detour
        self.require_command = require_command
        self._stop = threading.Event()
        self._abort = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.interrupted_event = threading.Event()
        self.detour_event = threading.Event()
        self.detour_path = None
        self._capture_complete = threading.Event()
        self._report_thread: Optional[threading.Thread] = None
        self.last_error: Optional[str] = None

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._run,
            name="patrol-obstacle-monitor",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        # A canceled Nav2 goal must not be resumed while an obstacle remains.
        self._stop.set()
        if self._thread is not None:
            self._thread.join()

    def abort(self) -> None:
        """Allow an operator's workflow cancellation to interrupt the wait."""
        self._abort.set()

    def _run(self) -> None:
        blocked_since: Optional[float] = None
        stall_since: Optional[float] = None
        plan_blocked = False
        directions: Optional[tuple[str, ...]] = None
        reported = False
        evidence_id: Optional[str] = None
        retry_at = 0.0
        cancel_requested = False
        next_cancel_at = 0.0
        next_detour_at = 0.0
        while not self._abort.is_set():
            state = self.runtime_gateway.get_patrol_obstacle_state(
                directions, require_command=self.require_command,
            )
            now = time.monotonic()
            if directions is None:
                if state.get("active"):
                    if state.get("fresh") and not state.get("stopped") and not state.get("emergency"):
                        stall_since = None
                        if self._stop.is_set():
                            return
                        self._abort.wait(self.POLL_INTERVAL_SEC)
                        continue
                    if state.get("fresh") and not state.get("emergency"):
                        stall_since = stall_since or now
                        if now - stall_since < self.STALL_BEFORE_CHECK_SEC:
                            if self._stop.is_set():
                                return
                            self._abort.wait(self.POLL_INTERVAL_SEC)
                            continue
                    directions = tuple(state.get("directions") or ())
                    evidence_id = str(uuid.uuid4())
                else:
                    stall_since = None
                    if self._stop.is_set():
                        return
                    self._abort.wait(self.POLL_INTERVAL_SEC)
                    continue
            if self.on_blocked is not None and (not cancel_requested or not state.get("stopped")) \
                    and now >= next_cancel_at:
                try:
                    accepted = bool(self.on_blocked())
                    cancel_requested = cancel_requested or accepted
                    next_cancel_at = now + 1.0
                    if accepted:
                        self.interrupted_event.set()
                except Exception as exc:
                    self.last_error = f"Could not pause navigation for patrol obstruction: {exc}"
            if self._stop.is_set() and not cancel_requested:
                return
            if cancel_requested and state.get("stopped") and blocked_since is None:
                blocked_since = now
            waited = blocked_since is not None and now - blocked_since >= self.BLOCKED_AFTER_SEC
            if waited and state.get("fresh") and not state.get("active"):
                if self._stop.is_set():
                    return
                directions = None
                blocked_since = None
                stall_since = None
                plan_blocked = False
                reported = False
                evidence_id = None
                retry_at = 0.0
                cancel_requested = False
                next_cancel_at = 0.0
                next_detour_at = 0.0
                self._capture_complete.clear()
                self._abort.wait(self.POLL_INTERVAL_SEC)
                continue
            confirmed = state.get("confirmed", state.get("fresh") and state.get("active"))
            if waited and confirmed and plan_blocked and not reported and now >= retry_at \
                    and (self._report_thread is None or not self._report_thread.is_alive()):
                def report_once(current_id=evidence_id or str(uuid.uuid4())):
                    nonlocal reported
                    try:
                        self._record_obstruction(current_id)
                        if current_id == evidence_id:
                            reported = True
                        self.last_error = None
                    except Exception as exc:
                        self.last_error = f"Patrol obstruction report failed: {exc}"
                        print(self.last_error, flush=True)
                        self._capture_complete.set()
                self._report_thread = threading.Thread(target=report_once, daemon=True)
                self._report_thread.start()
                retry_at = now + self.RETRY_INTERVAL_SEC
            if self._stop.is_set() and state.get("stopped") and confirmed and self.on_detour is not None \
                    and not self.detour_event.is_set() and now >= next_detour_at:
                try:
                    path = self.on_detour(directions)
                    plan_blocked = path is None
                    if path is not None and path is not False and not self._abort.is_set():
                        self.detour_path = path
                        self.detour_event.set()
                except Exception as exc:
                    plan_blocked = False
                    self.last_error = f"Patrol detour planning failed: {exc}"
                next_detour_at = time.monotonic() + 5.0
            if self.detour_event.is_set() and self._stop.is_set():
                return
            self._abort.wait(self.POLL_INTERVAL_SEC)

    def _record_obstruction(self, evidence_id: str) -> None:
        observed_at = datetime.now(timezone.utc).isoformat()
        image: Optional[bytes] = None
        try:
            capture = self.scanner.patrol_command("capture", timeout_sec=10.0)
            if capture.get("status") == "captured":
                encoded = capture.get("image_base64")
                if isinstance(encoded, str):
                    image = base64.b64decode(encoded, validate=True)
        except Exception:
            image = None

        # Capture is attempted while the robot is still stopped. Upload may be
        # slow or unavailable and should not prevent a separately checked detour.
        self._capture_complete.set()

        last_error = None
        for attempt in range(self.REPORT_ATTEMPTS):
            try:
                result = self.uploader.upload_and_record(
                    evidence_id=evidence_id,
                    evidence_type="OBSERVATION",
                    path_id=self.path_id,
                    image=image,
                    observed_at_utc=observed_at,
                    category="OBSTACLE",
                    severity="HIGH",
                    endpoint_id=self._endpoint_id(self.waypoint),
                    message="Robot gặp vật cản trong 10 giây khi tuần tra và đang tìm đường vòng an toàn.",
                    notify_librarian=True,
                )
                if result.get("upload_status") == "UPLOADED":
                    return
                last_error = str(result.get("upload_error") or "Patrol image was not stored in R2.")
            except Exception as exc:
                last_error = str(exc)
            if attempt + 1 < self.REPORT_ATTEMPTS:
                time.sleep(self.RETRY_INTERVAL_SEC)
        raise RuntimeError(last_error or "Patrol obstacle report failed.")

    @staticmethod
    def _endpoint_id(waypoint: Any) -> Optional[str]:
        if isinstance(waypoint, dict):
            value = waypoint.get("endpoint_id", waypoint.get("id"))
            return None if value is None else str(value)
        return None
