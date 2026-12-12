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
        self.timeout_sec = float(self.config.get("timeout_sec", 30))
        self.mqtt_transport = self.config.get("_mqtt_transport")

    def execute(self, context: RobotContext) -> Any:
        payload = self.resolve(context, self.payload)
        execution_mode = str(context.get("execution_mode") or self.config.get("_execution_mode") or "real").strip().lower()
        base_url = self._resolve_backend_base_url(context)
        action_metadata: Dict[str, Any] = {}
        try:
            if self.operation == "SEARCH_BOOK":
                self._require_base_url(base_url)
                query = parse.urlencode({"query": payload.get("query", ""), "matchMode": payload.get("match_mode", "FUZZY")})
                search_route = "/api/workflow-data/simulation/books/search" if execution_mode == "sim" else "/api/book-guidance/search"
                data = self._json_request(f"{base_url}{search_route}?{query}")
            elif self.operation == "GET_BOOK_DETAIL":
                self._require_base_url(base_url)
                book_id = parse.quote(str(payload.get("book_id", "")), safe="")
                detail_route = "/api/workflow-data/simulation/books" if execution_mode == "sim" else "/api/book-guidance/books"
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
                if execution_mode == "sim":
                    data = {"status": "simulated", "rating": int(payload.get("rating"))}
                else:
                    self._require_base_url(base_url)
                    data = self._json_request(
                        f"{base_url}/api/book-guidance/feedback",
                        method="POST",
                        body={"jobId": payload.get("job_id") or context.get("job_id"), "rating": int(payload.get("rating"))},
                    )
            elif self.operation == "SEARCH_FACILITY":
                self._require_base_url(base_url)
                query = parse.urlencode({"query": payload.get("query", ""), "matchMode": payload.get("match_mode", "FUZZY")})
                search_route = "/api/workflow-data/simulation/facilities/search" if execution_mode == "sim" else "/api/facility-guidance/search"
                data = self._json_request(f"{base_url}{search_route}?{query}")
            elif self.operation == "GET_FACILITY_DETAIL":
                self._require_base_url(base_url)
                facility_id = parse.quote(str(payload.get("facility_id", "")), safe="")
                detail_route = "/api/workflow-data/simulation/facilities" if execution_mode == "sim" else "/api/facility-guidance/facilities"
                data = self._json_request(f"{base_url}{detail_route}/{facility_id}")
            elif self.operation == "SAVE_FACILITY_RATING":
                if execution_mode == "sim":
                    data = {"status": "simulated", "rating": int(payload.get("rating"))}
                else:
                    self._require_base_url(base_url)
                    data = self._json_request(
                        f"{base_url}/api/facility-guidance/feedback",
                        method="POST",
                        body={"jobId": payload.get("job_id") or context.get("job_id"), "rating": int(payload.get("rating"))},
                    )
            elif self.operation == "RECORD_INVENTORY":
                self._require_base_url(base_url)
                data = self._json_request(
                    f"{base_url}/api/workflow-data/inventory/scan",
                    method="POST",
                    body={
                        "jobId": payload.get("job_id") or context.get("job_id"),
                        "execution_mode": execution_mode,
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
                        "execution_mode": execution_mode,
                        "shelfCode": payload.get("shelf_code"),
                        "scopeType": payload.get("scope_type", "SHELF"),
                        "reportType": payload.get("report_type", "INVENTORY"),
                    },
                )
            elif self.operation == "ADVANCE_PATROL_ENDPOINT":
                endpoints = payload.get("target_endpoints") if isinstance(payload, dict) else None
                if not isinstance(endpoints, list) or not endpoints:
                    raise ValueError("target_endpoints must be a non-empty list.")
                if any(not isinstance(endpoint, dict) or not all(key in endpoint for key in ("endpoint_id", "x", "y", "theta")) for endpoint in endpoints):
                    raise ValueError("Each patrol endpoint must contain endpoint_id, x, y and theta.")
                with context.lock:
                    visit_id = context.metadata.get("step_visit_id")
                    if visit_id is not None and context.metadata.get("patrol_endpoint_visit_id") == visit_id:
                        index = int(context.metadata["patrol_endpoint_index"])
                    else:
                        index = int(context.metadata.get("patrol_endpoint_index", -1)) + 1
                        context.metadata["patrol_endpoint_index"] = index
                        context.metadata["patrol_endpoint_visit_id"] = visit_id
                data = {"selected_endpoint": endpoints[index] if index < len(endpoints) else None,
                        "has_next": index < len(endpoints)}
            elif self.operation == "ADVANCE_INVENTORY_SCOPE":
                shelves = payload.get("shelves") if isinstance(payload, dict) else None
                mapping = self.config.get("output_mapping") or {}
                legacy_mapping = isinstance(mapping, dict) and "data.current_shelf" in mapping
                if isinstance(payload, dict) and "current_shelf_index" not in payload and not legacy_mapping:
                    if not isinstance(shelves, list):
                        raise ValueError("Inventory shelves must be a list.")
                    with context.lock:
                        context.metadata["inventory_local_scope"] = True
                        visit_id = context.metadata.get("step_visit_id")
                        if visit_id is not None and context.metadata.get("selected_shelf_visit_id") == visit_id:
                            idx = int(context.metadata["selected_shelf_index"])
                        else:
                            idx = int(context.metadata.get("selected_shelf_index", -1)) + 1
                            context.metadata["selected_shelf_index"] = idx
                            context.metadata["selected_shelf_visit_id"] = visit_id
                    data = {"selected_shelf": shelves[idx] if idx < len(shelves) else None,
                            "has_next": idx < len(shelves)}
                else:
                    shelves = shelves if isinstance(shelves, list) else (context.get("inventory_shelves") or [])
                    raw_idx = payload.get("current_shelf_index") if isinstance(payload, dict) else None
                    idx = -1 if raw_idx is None else int(raw_idx)
                    next_idx = idx + 1
                    has_next = 0 <= next_idx < len(shelves)
                    current_shelf = shelves[next_idx] if has_next else None
                    data = {
                        "current_shelf": current_shelf,
                        "current_shelf_index": next_idx,
                        "has_next": has_next,
                        "remaining_count": max(0, len(shelves) - next_idx),
                    }
            elif self.operation in INVENTORY_ACTIONS:
                inventory_result = InventoryActionClient(self._json_request, self._idempotency_key).execute(
                    self.operation,
                    payload if isinstance(payload, dict) else {},
                    context,
                    execution_mode,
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
                        "execution_mode": execution_mode,
                        "observation": payload.get("observation"),
                    },
                )
            elif self.operation == "CAPTURE_PATROL_ENDPOINT":
                data = self._capture_patrol_endpoint(payload, execution_mode, base_url, context)
            elif self.operation == "FINALIZE_PATROL":
                self._require_base_url(base_url)
                data = self._json_request(
                    f"{base_url}/api/workflow-data/patrol/reports",
                    method="POST",
                    body={
                        "jobId": payload.get("job_id") or context.get("job_id"),
                        "execution_mode": execution_mode,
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
                action_payload = dict(payload) if isinstance(payload, dict) else {}
                if self.operation == "UPDATE_PATH_COVERAGE":
                    action_payload["status"] = "AUTO"
                    action_payload["move_status"] = context.get("move_status")
                    action_payload["move_message"] = context.get("move_message")
                if self.operation == "GENERATE_PATROL_REPORT":
                    action_payload.setdefault("target_endpoints", context.get("target_endpoints"))
                action_response = self._json_request(
                    f"{base_url}/api/workflow-data/patrol/actions",
                    method="POST",
                    body={
                        "jobId": action_payload.get("job_id") or context.get("job_id"),
                        "execution_mode": execution_mode,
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
        execution_mode: str,
        base_url: str,
        context: RobotContext,
    ) -> Dict[str, Any]:
        values = payload if isinstance(payload, dict) else {}
        job_id = str(values.get("job_id") or context.get("job_id") or "")
        path_id = str(values.get("path_id") or "")
        endpoint_id = str(values.get("endpoint_id") or "")
        endpoint_name = str(values.get("endpoint_name") or "")
        evidence_id = str(uuid.uuid4())
        if execution_mode == "sim":
            self._require_base_url(base_url)
            result = self._json_request(
                f"{base_url}/api/workflow-data/patrol/captures/simulation",
                method="POST",
                body={
                    "jobId": job_id,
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
        message = None
        move_status = values.get("move_status") or context.get("move_status")
        if str(move_status or "").upper() == "COMPLETED":
            try:
                capture = scanner.patrol_command("capture", timeout_sec=10.0)
                if capture.get("status") == "captured" and capture.get("image_base64"):
                    image = base64.b64decode(str(capture["image_base64"]), validate=True)
                else:
                    message = str(capture.get("message") or "Camera did not return a JPEG frame.")
            except (OSError, ValueError, TypeError) as exc:
                message = f"Endpoint camera capture failed ({type(exc).__name__})."
        else:
            message = str(move_status or "Robot did not reach the endpoint.")

        uploader = PatrolEvidenceUploader(
            base_url, job_id, execution_mode, timeout_sec=self.timeout_sec,
            media_token_provider=(self.mqtt_transport.media_access_token if self.mqtt_transport is not None else None),
        )
        upload = uploader.upload_and_record(
            evidence_id=evidence_id,
            evidence_type="ENDPOINT_CAPTURE",
            path_id=path_id,
            image=image,
            observed_at_utc=captured_at,
            endpoint_id=endpoint_id,
            endpoint_name=endpoint_name,
            message=message,
            notify_librarian=False,
        )
        capture_status = "CAPTURED" if upload.get("upload_status") == "UPLOADED" else "FAILED"
        return {
            "capture_status": capture_status,
            "evidence_id": evidence_id,
            "endpoint_id": endpoint_id,
            "object_key": upload.get("object_key"),
            "message": message or upload.get("upload_error"),
        }

    def _json_request(self, url: str, method: str = "GET", body: Any = None) -> Any:
        if self.mqtt_transport is not None:
            return self.mqtt_transport.request_http(method, url, body, timeout=self.timeout_sec)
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
        job_id = str(context.get("job_id") or "job")
        return f"{job_id}:{self.operation}:{fingerprint}"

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
