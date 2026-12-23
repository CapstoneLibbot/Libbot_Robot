from __future__ import annotations

import os
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Optional
from urllib import error, request

from core.context import RobotContext
from steps.base_step import BaseStep


def _camera_snapshot_request() -> request.Request:
    port = int(os.getenv("LIBOT_CAMERA_STREAM_PORT", "9012"))
    token = os.getenv("LIBOT_CAMERA_STREAM_TOKEN", "").strip()
    req = request.Request(f"http://127.0.0.1:{port}/snapshot.jpg", method="GET")
    if token:
        req.add_header("Authorization", f"Bearer {token}")
    return req


class OpenCameraStep(BaseStep):
    """Step Type: OPEN_CAMERA"""

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        super().__init__(config)
        self.fps = int(self.config.get("fps", 10))

    def execute(self, context: RobotContext) -> Dict[str, Any]:
        gateway = self.config.get("_runtime_gateway")
        if gateway is not None and hasattr(gateway, "_start_camera_stream"):
            result = gateway._start_camera_stream({"fps": self.fps})
            if not isinstance(result, dict) or str(result.get("status", "")).lower() not in {"ok", "accepted"}:
                return {
                    "status": "error",
                    "type": "OPEN_CAMERA",
                    "error": str((result or {}).get("message") or "Unable to start camera stream."),
                }

        try:
            with request.urlopen(_camera_snapshot_request(), timeout=2.0) as resp:
                jpeg = resp.read()
            if not jpeg:
                return {
                    "status": "error",
                    "type": "OPEN_CAMERA",
                    "error": "Camera snapshot returned empty payload.",
                }
        except (OSError, error.URLError, error.HTTPError) as exc:
            return {
                "status": "error",
                "type": "OPEN_CAMERA",
                "error": f"Camera stream unavailable: {exc}",
            }

        return {
            "status": "opened",
            "type": "OPEN_CAMERA",
            "streaming": True,
            "fps": self.fps,
            "delivery": "delivered",
        }


class CaptureImageStep(BaseStep):
    """Step Type: CAPTURE_IMAGE"""

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        super().__init__(config)
        self.output_dir = str(self.config.get("output_dir", "logs/captures"))
        self.filename_prefix = str(self.config.get("filename_prefix", "capture"))

    def execute(self, context: RobotContext) -> Dict[str, Any]:
        captured_at = datetime.now(timezone.utc).isoformat()

        gateway = self.config.get("_runtime_gateway")
        try:
            with request.urlopen(_camera_snapshot_request(), timeout=3.0) as resp:
                jpeg = resp.read()
        except (OSError, error.URLError, error.HTTPError):
            if gateway is not None and hasattr(gateway, "_start_camera_stream"):
                gateway._start_camera_stream({"fps": int(self.config.get("fps", 10))})
            try:
                with request.urlopen(_camera_snapshot_request(), timeout=3.0) as resp:
                    jpeg = resp.read()
            except (OSError, error.URLError, error.HTTPError) as exc:
                return {
                    "status": "error",
                    "type": "CAPTURE_IMAGE",
                    "error": f"Unable to capture camera image: {exc}",
                }

        if not jpeg:
            return {
                "status": "error",
                "type": "CAPTURE_IMAGE",
                "error": "Captured image payload is empty.",
            }

        target_dir = Path(self.output_dir)
        target_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        safe_prefix = "".join(ch if ch.isalnum() or ch in {"-", "_"} else "_" for ch in self.filename_prefix) or "capture"
        target_path = target_dir / f"{safe_prefix}_{stamp}.jpg"
        target_path.write_bytes(jpeg)
        context.set("last_captured_image", str(target_path))

        upload_info: Dict[str, Any] = {}
        base_url = str(
            self.config.get("backend_base_url")
            or context.get("backend_base_url")
            or os.getenv("LIBOT_BACKEND_URL", "")
        ).strip()
        job_id = str(context.get("job_id") or "").strip()
        endpoint = context.get("selected_endpoint")
        if isinstance(endpoint, dict) and (not base_url or not job_id):
            upload_info = {"upload_status": "FAILED", "upload_error": "Patrol image upload requires backend and job identifiers."}
        if base_url and job_id:
            try:
                from hardware.patrol_evidence import PatrolEvidenceUploader

                robot_auth_headers: Dict[str, str] = {}
                identity = self.config.get("_device_identity") or getattr(self.config.get("_runtime_gateway"), "device_identity", None)
                if identity is not None:
                    robot_auth_headers = {
                        "X-Robot-Id": str(getattr(identity, "robot_id", "") or ""),
                        "X-Robot-Secret": str(getattr(identity, "mqtt_secret", "") or ""),
                    }
                elif os.getenv("LIBOT_ROBOT_ID") and os.getenv("LIBOT_ROBOT_SECRET"):
                    robot_auth_headers = {
                        "X-Robot-Id": str(os.getenv("LIBOT_ROBOT_ID")),
                        "X-Robot-Secret": str(os.getenv("LIBOT_ROBOT_SECRET")),
                    }

                uploader = PatrolEvidenceUploader(
                    base_url,
                    job_id,
                    robot_auth_headers=robot_auth_headers,
                )
                evidence_id = str(uuid.uuid4())
                pose = context.get("current_pose")
                endpoint = endpoint if isinstance(endpoint, dict) else {}
                endpoint_id = self.resolve(context, self.config.get("endpoint_id")) or endpoint.get("endpoint_id")
                endpoint_name = (
                    self.resolve(context, self.config.get("endpoint_name"))
                    or endpoint.get("name")
                    or endpoint.get("endpoint_name")
                )
                raw_seq = self.resolve(context, self.config.get("sequence"))
                if raw_seq is None:
                    raw_seq = endpoint.get("sequence")
                sequence = int(raw_seq) if raw_seq is not None else None
                upload_info = uploader.upload_and_record(
                    evidence_id=evidence_id,
                    evidence_type="ENDPOINT_CAPTURE",
                    path_id=None,
                    image=jpeg,
                    observed_at_utc=captured_at,
                    endpoint_id=str(endpoint_id) if endpoint_id is not None else None,
                    endpoint_name=str(endpoint_name) if endpoint_name is not None else None,
                    sequence=sequence,
                    robot_pose=pose if isinstance(pose, dict) else None,
                    notify_librarian=False,
                )
            except Exception as exc:
                upload_info = {"upload_status": "FAILED", "upload_error": str(exc)}

        if upload_info.get("upload_status") == "FAILED":
            return {
                "status": "error",
                "type": "CAPTURE_IMAGE",
                "error": str(upload_info.get("upload_error") or "Unable to upload captured image."),
                "file_path": str(target_path),
                "bytes": len(jpeg),
                "captured_at": captured_at,
                **upload_info,
            }

        return {
            "status": "captured",
            "type": "CAPTURE_IMAGE",
            "file_path": str(target_path),
            "bytes": len(jpeg),
            "captured_at": captured_at,
            "delivery": "delivered",
            **upload_info,
        }
