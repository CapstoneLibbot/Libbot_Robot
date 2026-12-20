from __future__ import annotations

import json
import socket
import time
from typing import Any, Dict, Optional
from urllib.parse import urlparse


def parse_imx500_address(device: str) -> tuple[str, int]:
    """Parse an `imx500-tcp://host:port` URI into `(host, port)`."""
    parsed = urlparse(device)
    if parsed.scheme != "imx500-tcp" or not parsed.hostname or parsed.port is None:
        raise ValueError("Expected imx500-tcp://host:port scanner URL.")
    return parsed.hostname, parsed.port


def send_imx500_command(
    device: str,
    payload: Dict[str, Any],
    *,
    timeout_sec: Optional[float] = 12.0,
    connect_timeout_sec: float = 5.0,
    max_response_bytes: Optional[int] = None,
) -> Dict[str, Any]:
    """Send a newline-delimited JSON command to the IMX500 scanner TCP server."""
    host, port = parse_imx500_address(device)
    effective_connect_timeout = min(connect_timeout_sec, timeout_sec) if timeout_sec is not None else connect_timeout_sec
    deadline = time.monotonic() + timeout_sec if timeout_sec is not None else None
    chunks: list[bytes] = []
    total_bytes = 0

    with socket.create_connection((host, port), timeout=effective_connect_timeout) as connection:
        connection.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        while True:
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("IMX500 command timed out.")
                connection.settimeout(min(12.0, remaining))
            else:
                connection.settimeout(12.0)

            chunk = connection.recv(65536)
            if not chunk:
                break
            chunks.append(chunk)
            total_bytes += len(chunk)
            if b"\n" in chunk:
                break
            if max_response_bytes is not None and total_bytes >= max_response_bytes:
                break

    raw = b"".join(chunks).decode("utf-8").strip()
    if max_response_bytes is not None:
        raw = raw[:max_response_bytes]
    data = json.loads(raw) if raw else {}
    return data if isinstance(data, dict) else {}
