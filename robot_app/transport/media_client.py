from __future__ import annotations

import json
from typing import Any, Dict, Optional
from urllib import request


class BackendMediaClient:
    """Uploads evidence media and JSON metadata to Backend using short-lived JWT tokens."""

    def __init__(self, mqtt_transport: Any, backend_url: str) -> None:
        self._mqtt_transport = mqtt_transport
        self._backend_url = backend_url.rstrip("/")

    def get_bearer_token(self) -> Optional[str]:
        if self._mqtt_transport is None:
            return None
        return str(self._mqtt_transport.media_access_token())

    def post_json(self, route: str, payload: Dict[str, Any], *, timeout_sec: float = 10.0) -> Any:
        url = f"{self._backend_url}/{route.lstrip('/')}"
        headers = {"Content-Type": "application/json"}
        token = self.get_bearer_token()
        if token:
            headers["Authorization"] = f"Bearer {token}"
        body = json.dumps(payload).encode("utf-8")
        req = request.Request(url, data=body, method="POST", headers=headers)
        with request.urlopen(req, timeout=timeout_sec) as resp:
            raw = resp.read().decode("utf-8")
            return json.loads(raw) if raw else {}

    def post_bytes(
        self,
        route: str,
        data: bytes,
        *,
        content_type: str = "application/octet-stream",
        extra_headers: Optional[Dict[str, str]] = None,
        timeout_sec: float = 15.0,
    ) -> Any:
        url = f"{self._backend_url}/{route.lstrip('/')}"
        headers = {"Content-Type": content_type}
        if extra_headers:
            headers.update(extra_headers)
        token = self.get_bearer_token()
        if token:
            headers["Authorization"] = f"Bearer {token}"
        req = request.Request(url, data=data, method="POST", headers=headers)
        with request.urlopen(req, timeout=timeout_sec) as resp:
            raw = resp.read().decode("utf-8")
            return json.loads(raw) if raw else {}
