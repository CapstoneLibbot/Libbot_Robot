from __future__ import annotations

import base64
import json
import os
import urllib.error
import urllib.request
from typing import Any, Callable, Dict, Optional


class PatrolEvidenceUploader:
    """Sends JPEG evidence to the backend, which stores it in the private R2 bucket."""

    def __init__(
        self,
        backend_base_url: str,
        job_id: str,
        timeout_sec: float = 12.0,
        media_token_provider: Optional[Callable[[], str]] = None,
        robot_auth_headers: Optional[Dict[str, str]] = None,
    ):
        self.backend_base_url = backend_base_url.rstrip("/")
        self.job_id = job_id
        self.timeout_sec = max(float(timeout_sec), 1.0)
        self.media_token_provider = media_token_provider
        self.robot_auth_headers = dict(robot_auth_headers or {})

    def upload_and_record(
        self,
        *,
        evidence_id: str,
        evidence_type: str,
        path_id: Optional[str],
        image: Optional[bytes],
        observed_at_utc: str,
        category: Optional[str] = None,
        severity: Optional[str] = None,
        endpoint_id: Optional[str] = None,
        endpoint_name: Optional[str] = None,
        sequence: Optional[int] = None,
        message: Optional[str] = None,
        notify_librarian: bool = False,
        object_label: Optional[str] = None,
        confidence: Optional[float] = None,
        sensor_sources: Optional[list[str]] = None,
        robot_pose: Optional[Dict[str, Any]] = None,
        classification_error: Optional[str] = None,
    ) -> Dict[str, Any]:
        if not self.backend_base_url or not self.job_id:
            raise ValueError("Patrol evidence requires backend and job identifiers.")

        upload_status = "UPLOADED" if image is not None else "FAILED"
        metadata = {
            "jobId": self.job_id,
            "pathId": path_id,
            "evidenceId": evidence_id,
            "evidenceType": evidence_type,
            "endpointId": endpoint_id,
            "endpointName": endpoint_name,
            "sequence": sequence,
            "category": category,
            "severity": severity,
            "observedAtUtc": observed_at_utc,
            "uploadStatus": upload_status,
            "imageBase64": base64.b64encode(image).decode("ascii") if image is not None else None,
            "message": message,
            "notifyLibrarian": notify_librarian,
            "objectLabel": object_label,
            "confidence": confidence,
            "sensorSources": sensor_sources,
            "robotPose": robot_pose,
            "classificationError": classification_error,
        }
        recorded = self._json_request(
            f"{self.backend_base_url}/api/workflow-data/patrol/evidence",
            method="POST",
            body=metadata,
        )
        object_key = recorded.get("objectKey") if isinstance(recorded, dict) else None
        recorded_status = recorded.get("uploadStatus") if isinstance(recorded, dict) else None
        return {
            "evidence_id": evidence_id,
            "object_key": object_key,
            "upload_status": str(recorded_status or upload_status).upper(),
            "upload_error": recorded.get("message") if isinstance(recorded, dict) else None,
            "recorded": isinstance(recorded, dict),
        }

    def _json_request(self, url: str, method: str = "GET", body: Any = None) -> Any:
        encoded = None if body is None else json.dumps(body, separators=(",", ":")).encode("utf-8")
        req = urllib.request.Request(url, data=encoded, method=method)
        req.add_header("Accept", "application/json")
        if encoded is not None:
            req.add_header("Content-Type", "application/json")
        if self.robot_auth_headers:
            for key, value in self.robot_auth_headers.items():
                if value:
                    req.add_header(key, value)
        elif os.getenv("LIBOT_ROBOT_ID") and os.getenv("LIBOT_ROBOT_SECRET"):
            req.add_header("X-Robot-Id", str(os.getenv("LIBOT_ROBOT_ID")))
            req.add_header("X-Robot-Secret", str(os.getenv("LIBOT_ROBOT_SECRET")))
        elif self.media_token_provider is not None:
            req.add_header("Authorization", f"Bearer {self.media_token_provider()}")
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_sec) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = exc.read(1024).decode("utf-8", errors="replace")
            raise RuntimeError(f"Patrol evidence API returned HTTP {exc.code}: {detail}") from exc
