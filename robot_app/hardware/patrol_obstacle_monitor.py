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
    """Reports a continuous Nav2 collision-monitor episode during patrol."""

    BLOCKED_AFTER_SEC = 30.0
    POLL_INTERVAL_SEC = 0.2
    RETRY_INTERVAL_SEC = 10.0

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
        ignore_active_until_clear: bool = False,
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
        self.ignore_active_until_clear = ignore_active_until_clear
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.interrupted_event = threading.Event()
        self.last_error: Optional[str] = None

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._run,
            name="patrol-obstacle-monitor",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        # Stop polling after the current blocked episode clears or its 30-second
        # evidence attempt finishes. This prevents MOVE from advancing the patrol
        # before an already-active obstruction has had time to be reported.
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=self.BLOCKED_AFTER_SEC + 70.0)

    def _run(self) -> None:
        blocked_since: Optional[float] = None
        reported = False
        evidence_id: Optional[str] = None
        retry_at = 0.0
        cancel_requested = False
        while True:
            state = self.runtime_gateway.get_collision_monitor_state()
            now = time.monotonic()
            # RuntimeGateway marks both STOP and APPROACH as active. The robot's
            # Collision Monitor is configured with APPROACH, so checking only
            # the STOP action type would continually reset this timer.
            if not state.get("active"):
                blocked_since = None
                reported = False
                evidence_id = None
                retry_at = 0.0
                cancel_requested = False
                self.ignore_active_until_clear = False
                if self._stop.is_set():
                    return
                self._stop.wait(self.POLL_INTERVAL_SEC)
                continue

            if self.ignore_active_until_clear:
                if self._stop.is_set():
                    return
                self._stop.wait(self.POLL_INTERVAL_SEC)
                continue

            if blocked_since is None:
                blocked_since = now
                evidence_id = str(uuid.uuid4())
            if self.on_blocked is not None and not cancel_requested:
                try:
                    cancel_requested = bool(self.on_blocked())
                    if cancel_requested:
                        self.interrupted_event.set()
                except Exception as exc:
                    self.last_error = f"Could not pause navigation for patrol obstruction: {exc}"
            finish_requested = self._stop.is_set()
            if now - blocked_since >= self.BLOCKED_AFTER_SEC and not reported \
                    and (now >= retry_at or finish_requested):
                try:
                    self._record_obstruction(evidence_id or str(uuid.uuid4()))
                    reported = True
                    self.last_error = None
                except Exception as exc:
                    self.last_error = f"Patrol obstruction report failed: {exc}"
                    if self._stop.is_set():
                        return
                    retry_at = now + self.RETRY_INTERVAL_SEC
                if self._stop.is_set():
                    return
            if self._stop.is_set() and reported:
                return
            if finish_requested:
                time.sleep(self.POLL_INTERVAL_SEC)
            else:
                self._stop.wait(self.POLL_INTERVAL_SEC)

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

        result = self.uploader.upload_and_record(
            evidence_id=evidence_id,
            evidence_type="OBSERVATION",
            path_id=self.path_id,
            image=image,
            observed_at_utc=observed_at,
            category="OBSTACLE",
            severity="HIGH",
            endpoint_id=self._endpoint_id(self.waypoint),
            message="Robot gặp vật cản liên tục hơn 30 giây khi tuần tra; Nav2 đang dừng hoặc tiếp cận an toàn.",
            notify_librarian=True,
        )
        if result.get("upload_status") != "UPLOADED":
            raise RuntimeError(str(result.get("upload_error") or "Patrol image was not stored in R2."))

    @staticmethod
    def _endpoint_id(waypoint: Any) -> Optional[str]:
        if isinstance(waypoint, dict):
            value = waypoint.get("endpoint_id", waypoint.get("id"))
            return None if value is None else str(value)
        return None
