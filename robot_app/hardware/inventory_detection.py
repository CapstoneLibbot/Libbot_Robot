from __future__ import annotations

import json
import threading
import time
from typing import Any, Dict, Optional
from urllib import request

from hardware.barcode_scanner import BarcodeScanner


class InventoryDetectionReporter:
    """Runs the patrol camera detector during one shelf's QR scan and stores evidence."""

    def __init__(
        self,
        scanner_device: str,
        backend_base_url: str,
        job_id: str,
        execution_id: str,
        shelf_id: str,
        shelf_code: str,
        threshold: float = 0.70,
        mqtt_transport: Any = None,
    ) -> None:
        self.scanner = BarcodeScanner({"device": scanner_device})
        self.backend_base_url = backend_base_url.rstrip("/")
        self.job_id = job_id
        self.execution_id = execution_id
        self.shelf_id = shelf_id
        self.shelf_code = shelf_code
        self.threshold = threshold
        self.mqtt_transport = mqtt_transport
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._finish_lock = threading.Lock()
        self.last_error: Optional[str] = None
        self._had_error = False
        self._detection_count = 0
        self.started = False
        self._finished_result: Optional[Dict[str, Any]] = None

    def start(self) -> bool:
        if not all((self.backend_base_url, self.job_id, self.execution_id, self.shelf_id)):
            self._record_error("Inventory evidence upload requires backend, job, execution, and shelf identifiers.")
            return False
        try:
            result = self.scanner.patrol_command("patrol_begin", threshold=self.threshold)
            if result.get("status") != "ready":
                self._record_error(str(result.get("message") or "Inventory visual detector did not become ready."))
                return False
        except Exception as exc:
            self._record_error(f"Could not start camera inventory detection: {exc}")
            return False

        self.started = True
        self._thread = threading.Thread(target=self._run, name="inventory-detection-uploader", daemon=True)
        self._thread.start()
        return True

    def finish(self, sweep_completed: bool) -> Dict[str, Any]:
        with self._finish_lock:
            if self._finished_result is not None:
                return dict(self._finished_result)

            if self.started:
                try:
                    stop_result = self.scanner.patrol_command("patrol_end")
                    if stop_result.get("status") != "ok":
                        self._record_error(str(stop_result.get("message") or "Camera inventory detector did not stop cleanly."))
                except Exception as exc:
                    self._record_error(f"Could not stop camera inventory detection: {exc}")
                self._stop.set()
                if self._thread is not None:
                    self._thread.join(timeout=14.0)
                self.started = False

            if not self._had_error and sweep_completed and self._thread is not None:
                status = "COMPLETED"
            elif self._thread is not None:
                status = "PARTIAL"
            else:
                status = "UNAVAILABLE"

            result = {
                "shelf_id": self.shelf_id,
                "shelf_code": self.shelf_code,
                "status": status,
                "detection_count": self._detection_count,
                "error": self.last_error,
            }
            try:
                self._post("inventory/visual-checks", {
                    "jobId": self.job_id,
                    "runtimeId": "real",
                    "executionId": self.execution_id,
                    "shelfId": self.shelf_id,
                    "shelfCode": self.shelf_code,
                    "status": status,
                    "message": self.last_error[:500] if self.last_error else None,
                })
            except Exception as exc:
                self._record_error(f"Could not upload inventory visual-check status: {exc}")
                result["status"] = "PARTIAL" if self._thread is not None else "UNAVAILABLE"
                result["error"] = self.last_error

            self._finished_result = result
            return dict(result)

    def _run(self) -> None:
        drain_deadline: Optional[float] = None
        while True:
            if self._stop.is_set() and drain_deadline is None:
                drain_deadline = time.monotonic() + 3.0
            if drain_deadline is not None and time.monotonic() >= drain_deadline:
                return
            try:
                result = self.scanner.patrol_command("patrol_detection")
                if result.get("status") == "error":
                    self._record_error(str(result.get("message") or "Camera inventory inference failed."))
                    self._stop.wait(0.3)
                    continue
                detection = result.get("detection")
                if not isinstance(detection, dict):
                    if self._stop.is_set():
                        return
                    self._stop.wait(0.2)
                    continue

                payload = {
                    "jobId": self.job_id,
                    "runtimeId": "real",
                    "executionId": self.execution_id,
                    "shelfId": self.shelf_id,
                    "shelfCode": self.shelf_code,
                    "observationId": detection.get("observation_id"),
                    "confidence": detection.get("confidence"),
                    "tiltDegrees": detection.get("tilt_degrees"),
                    "observedAtUtc": detection.get("observed_at_utc"),
                    "imageBase64": detection.get("image_base64"),
                }
                self._post("inventory/evidence", payload)
                self.scanner.patrol_command("patrol_detection_ack", observation_id=detection.get("observation_id"))
                self._detection_count += 1
            except Exception as exc:
                self._record_error(f"Could not upload inventory detection evidence: {exc}")
                self._stop.wait(0.5)

    def _post(self, route: str, payload: Dict[str, Any]) -> None:
        if route == "inventory/visual-checks" and self.mqtt_transport is not None:
            self.mqtt_transport.request_http(
                "POST",
                f"{self.backend_base_url}/api/workflow-data/{route}",
                payload,
                timeout=12.0,
            )
            return
        body = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        req = request.Request(
            f"{self.backend_base_url}/api/workflow-data/{route}",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        if self.mqtt_transport is not None:
            req.add_header("Authorization", f"Bearer {self.mqtt_transport.media_access_token()}")
        with request.urlopen(req, timeout=12.0) as response:
            if not 200 <= response.status < 300:
                raise RuntimeError(f"Inventory evidence API returned HTTP {response.status}.")

    def _record_error(self, message: str) -> None:
        self.last_error = message
        self._had_error = True


def finish_inventory_detection(context: Any, sweep_completed: bool) -> Optional[Dict[str, Any]]:
    reporter = context.get("_inventory_detection_reporter")
    if reporter is None:
        return None
    try:
        result = reporter.finish(sweep_completed)
    except Exception as exc:
        result = {
            "shelf_id": getattr(reporter, "shelf_id", None),
            "shelf_code": getattr(reporter, "shelf_code", None),
            "status": "UNAVAILABLE",
            "detection_count": 0,
            "error": str(exc),
        }
    checks = context.get("inventory_visual_checks")
    if not isinstance(checks, dict):
        checks = {}
    if result.get("shelf_id"):
        checks[str(result["shelf_id"])] = result
        context.set("inventory_visual_checks", checks)
    context.set("_inventory_detection_reporter", None)
    return result
