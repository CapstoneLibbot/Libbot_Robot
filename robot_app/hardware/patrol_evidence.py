from __future__ import annotations

import json
import urllib.error
import urllib.request
from typing import Any, Dict, Optional


class PatrolEvidenceUploader:
    """Uploads JPEG evidence directly to a private R2 bucket using backend tickets."""

    def __init__(self, backend_base_url: str, job_id: str, runtime_id: str, execution_id: str):
        self.backend_base_url = backend_base_url.rstrip("/")
        self.job_id = job_id
        self.runtime_id = runtime_id
        self.execution_id = execution_id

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
        confidence: Optional[float] = None,
        tilt_degrees: Optional[float] = None,
        endpoint_id: Optional[str] = None,
        endpoint_name: Optional[str] = None,
        waypoint: Any = None,
        message: Optional[str] = None,
        notify_librarian: bool = False,
    ) -> Dict[str, Any]:
        if not self.backend_base_url or not self.job_id or not self.execution_id:
            raise ValueError("Patrol evidence requires backend, job and execution identifiers.")

        object_key = None
        upload_status = "FAILED"
        upload_error = None
        if image is not None:
            try:
                ticket = self._json_request(
                    f"{self.backend_base_url}/api/workflow-data/patrol/evidence/upload-url",
                    method="POST",
                    body={
                        "jobId": self.job_id,
                        "runtimeId": self.runtime_id,
                        "executionId": self.execution_id,
                        "evidenceId": evidence_id,
                        "contentType": "image/jpeg",
                    },
                )
                upload_request = urllib.request.Request(
                    str(ticket["uploadUrl"]),
                    data=image,
                    headers={"Content-Type": "image/jpeg"},
                    method="PUT",
                )
                with urllib.request.urlopen(upload_request, timeout=20.0) as response:
                    if not 200 <= response.status < 300:
                        raise RuntimeError(f"R2 upload returned HTTP {response.status}.")
                object_key = str(ticket["objectKey"])
                upload_status = "UPLOADED"
            except Exception as exc:
                upload_error = f"Image upload failed: {type(exc).__name__}."

        record_message = message
        if upload_error:
            record_message = f"{message} {upload_error}" if message else upload_error
        metadata = {
            "jobId": self.job_id,
            "runtimeId": self.runtime_id,
            "executionId": self.execution_id,
            "pathId": path_id,
            "evidenceId": evidence_id,
            "evidenceType": evidence_type,
            "endpointId": endpoint_id,
            "endpointName": endpoint_name,
            "category": category,
            "severity": severity,
            "confidence": confidence,
            "tiltDegrees": tilt_degrees,
            "observedAtUtc": observed_at_utc,
            "waypoint": waypoint,
            "objectKey": object_key,
            "uploadStatus": upload_status,
            "message": record_message,
            "notifyLibrarian": notify_librarian,
        }
        recorded = self._json_request(
            f"{self.backend_base_url}/api/workflow-data/patrol/evidence",
            method="POST",
            body=metadata,
        )
        return {
            "evidence_id": evidence_id,
            "object_key": object_key,
            "upload_status": upload_status,
            "upload_error": upload_error,
            "recorded": isinstance(recorded, dict),
        }

    def _json_request(self, url: str, method: str = "GET", body: Any = None) -> Any:
        encoded = None if body is None else json.dumps(body, separators=(",", ":")).encode("utf-8")
        req = urllib.request.Request(url, data=encoded, method=method)
        req.add_header("Accept", "application/json")
        if encoded is not None:
            req.add_header("Content-Type", "application/json")
        try:
            with urllib.request.urlopen(req, timeout=12.0) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = exc.read(1024).decode("utf-8", errors="replace")
            raise RuntimeError(f"Patrol evidence API returned HTTP {exc.code}: {detail}") from exc
