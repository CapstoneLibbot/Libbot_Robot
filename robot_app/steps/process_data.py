from __future__ import annotations

import json
import hashlib
import math
import os
import base64
import uuid
from datetime import datetime, timezone
from typing import Any, Dict, Optional
from urllib import parse, request
from urllib.error import HTTPError

from core.context import RobotContext
from steps.base_step import BaseStep
from steps.inventory_actions import INVENTORY_ACTIONS, InventoryActionClient


class ProcessDataStep(BaseStep):
    """Step Type: PROCESS_DATA"""

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        super().__init__(config)
        self.operation = str(self.config.get("action", self.config.get("operation", "identity"))).upper()
        self.payload = self.config.get("payload", {})
        self.backend_base_url = self.config.get("backend_base_url")
        self.timeout_sec = float(self.config.get("timeout_sec", 10))

    def execute(self, context: RobotContext) -> Any:
        payload = self.resolve(context, self.payload)
        runtime_id = str(
            payload.get("runtime_id")
            or context.get("runtime_id")
            or os.getenv("LIBOT_RUNTIME_ID")
            or "real"
        ).strip().lower()
        base_url = self._resolve_backend_base_url(context)
        action_metadata: Dict[str, Any] = {}
        try:
            if self.operation == "SEARCH_BOOK":
                self._require_base_url(base_url)
                query = parse.urlencode({"query": payload.get("query", ""), "matchMode": payload.get("match_mode", "FUZZY")})
                search_route = "/api/workflow-data/simulation/books/search" if runtime_id == "sim" else "/api/book-guidance/search"
                data = self._json_request(f"{base_url}{search_route}?{query}")
            elif self.operation == "GET_BOOK_DETAIL":
                self._require_base_url(base_url)
                book_id = parse.quote(str(payload.get("book_id", "")), safe="")
                detail_route = "/api/workflow-data/simulation/books" if runtime_id == "sim" else "/api/book-guidance/books"
                data = self._json_request(f"{base_url}{detail_route}/{book_id}")
                copies = data.get("bookItems", []) if isinstance(data, dict) else []
                selected_item_id = context.get("book_item_id") or payload.get("book_item_id")
                if selected_item_id:
                    selected_item = next(
                        (item for item in copies if str(item.get("id", "")).lower() == str(selected_item_id).lower()),
                        None,
                    )
                else:
                    selected_item = next((item for item in copies
                        if str(item.get("status", "")).lower() == "available"
                        and isinstance(item.get("location"), dict)
                        and isinstance(item["location"].get("endpoint"), dict)), None)
                if selected_item is None or str(selected_item.get("status", "")).lower() != "available":
                    raise ValueError("No available copy of this book has a navigation endpoint.")
                location = selected_item.get("location")
                endpoint = location.get("endpoint") if isinstance(location, dict) else None
                if not isinstance(endpoint, dict):
                    raise ValueError("The selected book copy has no navigation endpoint.")
                try:
                    pose = [float(endpoint[key]) for key in ("x", "y", "theta")]
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError("The selected book copy has an invalid navigation endpoint.") from exc
                if not all(math.isfinite(value) for value in pose):
                    raise ValueError("The selected book copy has an invalid navigation endpoint.")
                data = dict(data)
                data["location"] = location
                data["selectedBookItem"] = selected_item
            elif self.operation == "SAVE_RATING":
                if runtime_id == "sim":
                    data = {"status": "simulated", "rating": int(payload.get("rating"))}
                else:
                    self._require_base_url(base_url)
                    data = self._json_request(
                        f"{base_url}/api/book-guidance/feedback",
                        method="POST",
                        body={"taskId": payload.get("task_id"), "rating": int(payload.get("rating"))},
                    )
            elif self.operation == "SEARCH_FACILITY":
                self._require_base_url(base_url)
                query = parse.urlencode({"query": payload.get("query", ""), "matchMode": payload.get("match_mode", "FUZZY")})
                search_route = "/api/workflow-data/simulation/facilities/search" if runtime_id == "sim" else "/api/facility-guidance/search"
                data = self._json_request(f"{base_url}{search_route}?{query}")
            elif self.operation == "GET_FACILITY_DETAIL":
                self._require_base_url(base_url)
                facility_id = parse.quote(str(payload.get("facility_id", "")), safe="")
                detail_route = "/api/workflow-data/simulation/facilities" if runtime_id == "sim" else "/api/facility-guidance/facilities"
                data = self._json_request(f"{base_url}{detail_route}/{facility_id}")
            elif self.operation == "SAVE_FACILITY_RATING":
                if runtime_id == "sim":
                    data = {"status": "simulated", "rating": int(payload.get("rating"))}
                else:
                    self._require_base_url(base_url)
                    data = self._json_request(
                        f"{base_url}/api/facility-guidance/feedback",
                        method="POST",
                        body={"taskId": payload.get("task_id"), "rating": int(payload.get("rating"))},
                    )
            elif self.operation == "RECORD_INVENTORY":
                self._require_base_url(base_url)
                data = self._json_request(
                    f"{base_url}/api/workflow-data/inventory/scan",
                    method="POST",
                    body={
                        "jobId": payload.get("job_id") or context.get("job_id"),
                        "runtimeId": payload.get("runtime_id") or runtime_id,
                        "barcode": payload.get("barcode"),
                        "shelfCode": payload.get("shelf_code"),
                    },
                )
            elif self.operation == "FINALIZE_INVENTORY":
                self._require_base_url(base_url)
                data = self._json_request(
                    f"{base_url}/api/workflow-data/inventory/reports",
                    method="POST",
                    body={
                        "jobId": payload.get("job_id") or context.get("job_id"),
                        "runtimeId": payload.get("runtime_id") or runtime_id,
                        "shelfCode": payload.get("shelf_code"),
                        "scopeType": payload.get("scope_type", "SHELF"),
                        "reportType": payload.get("report_type", "INVENTORY"),
                    },
                )
            elif self.operation in INVENTORY_ACTIONS:
                inventory_result = InventoryActionClient(self._json_request, self._idempotency_key).execute(
                    self.operation,
                    payload if isinstance(payload, dict) else {},
                    context,
                    runtime_id,
                    base_url,
                )
                context.set("processed_data", inventory_result)
                return inventory_result
            elif self.operation == "RECORD_PATROL_OBSERVATION":
                self._require_base_url(base_url)
                data = self._json_request(
                    f"{base_url}/api/workflow-data/patrol/observations",
                    method="POST",
                    body={
                        "jobId": payload.get("job_id") or context.get("job_id"),
                        "runtimeId": payload.get("runtime_id") or runtime_id,
                        "observation": payload.get("observation"),
                    },
                )
            elif self.operation == "CAPTURE_PATROL_ENDPOINT":
                data = self._capture_patrol_endpoint(payload, runtime_id, base_url, context)
            elif self.operation == "FINALIZE_PATROL":
                self._require_base_url(base_url)
                data = self._json_request(
                    f"{base_url}/api/workflow-data/patrol/reports",
                    method="POST",
                    body={
                        "jobId": payload.get("job_id") or context.get("job_id"),
                        "runtimeId": payload.get("runtime_id") or runtime_id,
                    },
                )
            elif self.operation in {
                "PATROL_SCOPE",
                "BUILD_PATROL_COVERAGE_PLAN",
                "CLASSIFY_PATROL_OBSERVATIONS",
                "UPDATE_PATH_COVERAGE",
                "GENERATE_PATROL_REPORT",
            }:
                self._require_base_url(base_url)
                action_payload = payload if isinstance(payload, dict) else {}
                action_response = self._json_request(
                    f"{base_url}/api/workflow-data/patrol/actions",
                    method="POST",
                    body={
                        "jobId": action_payload.get("job_id") or context.get("job_id"),
                        "runtimeId": action_payload.get("runtime_id") or runtime_id,
                        "action": self.operation,
                        "payload": action_payload,
                        "idempotencyKey": self._idempotency_key(action_payload, context),
                    },
                )
                if not isinstance(action_response, dict) or str(action_response.get("action_status", "")).upper() != "SUCCEEDED":
                    raise ValueError("Patrol action returned an invalid response.")
                data = action_response.get("data")
                action_metadata = {
                    "action_status": action_response.get("action_status"),
                    "request_id": action_response.get("request_id"),
                    "affected_records": action_response.get("affected_records", 0),
                }
            elif self.operation in {"IDENTITY", ""}:
                data = payload
            else:
                return self._error(f"Unsupported PROCESS_DATA action: {self.operation}")
        except (OSError, TypeError, ValueError, json.JSONDecodeError) as exc:
            return self._error(str(exc))

        result = {"status": "processed", "type": "PROCESS_DATA", "action": self.operation, "data": data, **action_metadata}
        context.set("processed_data", result)
        return result

    def _capture_patrol_endpoint(
        self,
        payload: Any,
        runtime_id: str,
        base_url: str,
        context: RobotContext,
    ) -> Dict[str, Any]:
        values = payload if isinstance(payload, dict) else {}
        job_id = str(values.get("job_id") or context.get("job_id") or context.get("task_id") or "")
        execution_id = str(values.get("execution_id") or context.get("execution_id") or "")
        path_id = str(values.get("path_id") or "")
        endpoint_id = str(values.get("endpoint_id") or "")
        endpoint_name = str(values.get("endpoint_name") or "")
        evidence_id = str(uuid.uuid4())
        waypoint = values.get("waypoint")
        if runtime_id == "sim":
            self._require_base_url(base_url)
            result = self._json_request(
                f"{base_url}/api/workflow-data/patrol/captures/simulation",
                method="POST",
                body={
                    "jobId": job_id,
                    "executionId": execution_id,
                    "pathId": path_id,
                    "evidenceId": evidence_id,
                    "endpointId": endpoint_id,
                    "endpointName": endpoint_name,
                },
            )
            return {"capture_status": "SIMULATED", "evidence_id": evidence_id, **(result if isinstance(result, dict) else {})}

        self._require_base_url(base_url)
        from hardware.barcode_scanner import BarcodeScanner
        from hardware.patrol_evidence import PatrolEvidenceUploader

        detector = self.config.get("_patrol_capture")
        detector = detector if isinstance(detector, dict) else {}
        scanner = BarcodeScanner({"device": detector.get("device") or self.config.get("device")})
        captured_at = datetime.now(timezone.utc).isoformat()
        image: Optional[bytes] = None
        category = None
        confidence = None
        tilt_degrees = None
        message = None
        if str(values.get("move_status", "")).upper() == "COMPLETED":
            try:
                capture = scanner.patrol_command("patrol_inspect", timeout_sec=45.0)
                if capture.get("status") == "captured" and capture.get("image_base64"):
                    image = base64.b64decode(str(capture["image_base64"]), validate=True)
                    captured_at = str(capture.get("observed_at_utc") or captured_at)
                    detection = capture.get("detection")
                    if isinstance(detection, dict):
                        category = "LEANING_BOOK_PRESENT"
                        confidence = float(detection.get("confidence", 0))
                        tilt_degrees = float(detection.get("tilt_degrees", 0))
                else:
                    message = str(capture.get("message") or "Camera did not return a JPEG frame.")
            except (OSError, ValueError, TypeError) as exc:
                message = f"Endpoint camera capture failed ({type(exc).__name__})."
        else:
            message = str(values.get("move_status") or "Robot did not reach the endpoint.")

        uploader = PatrolEvidenceUploader(base_url, job_id, runtime_id, execution_id)
        upload = uploader.upload_and_record(
            evidence_id=evidence_id,
            evidence_type="ENDPOINT_CAPTURE",
            path_id=path_id,
            image=image,
            observed_at_utc=captured_at,
            category=category,
            severity="MEDIUM" if category else None,
            confidence=confidence,
            tilt_degrees=tilt_degrees,
            endpoint_id=endpoint_id,
            endpoint_name=endpoint_name,
            waypoint=waypoint,
            message=message,
            notify_librarian=category is not None,
        )
        capture_status = "CAPTURED" if upload.get("upload_status") == "UPLOADED" else "FAILED"
        return {
            "capture_status": capture_status,
            "evidence_id": evidence_id,
            "endpoint_id": endpoint_id,
            "object_key": upload.get("object_key"),
            "category": category,
            "message": message or upload.get("upload_error"),
        }

    def _json_request(self, url: str, method: str = "GET", body: Any = None) -> Any:
        payload = None if body is None else json.dumps(body).encode("utf-8")
        http_request = request.Request(url, data=payload, method=method)
        http_request.add_header("Accept", "application/json")
        if payload is not None:
            http_request.add_header("Content-Type", "application/json")
        try:
            with request.urlopen(http_request, timeout=self.timeout_sec) as response:
                return json.loads(response.read().decode("utf-8"))
        except HTTPError as exc:
            response_body = exc.read().decode("utf-8", errors="replace")
            try:
                error_payload = json.loads(response_body)
            except json.JSONDecodeError:
                error_payload = {}
            detail = error_payload.get("message") or error_payload.get("detail") or response_body.strip()
            raise ValueError(f"Backend returned HTTP {exc.code}: {detail or exc.reason}") from exc

    def _require_base_url(self, base_url: str) -> None:
        if not base_url:
            raise ValueError("backend_base_url is required for this PROCESS_DATA action.")

    def _idempotency_key(self, payload: Dict[str, Any], context: RobotContext) -> str:
        canonical_payload = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
        fingerprint = hashlib.sha256(canonical_payload.encode("utf-8")).hexdigest()
        execution_id = str(context.get("execution_id") or "legacy")
        job_id = str(context.get("job_id") or "job")
        return f"{job_id}:{execution_id}:{self.operation}:{fingerprint}"

    def _resolve_backend_base_url(self, context: RobotContext) -> str:
        # The API request host may be `localhost`, which refers to the robot
        # container when the simulation runs in Docker. Prefer the URL configured
        # for robot-to-backend traffic, then fall back to the workflow context.
        for candidate in (
            self.backend_base_url,
            os.getenv("LIBOT_BACKEND_URL"),
            context.get("backend_base_url"),
        ):
            if candidate is not None and str(candidate).strip():
                return str(candidate).strip().rstrip("/")
        return ""

    def _error(self, message: str) -> Dict[str, Any]:
        return {"status": "error", "type": "PROCESS_DATA", "action": self.operation, "message": message}
