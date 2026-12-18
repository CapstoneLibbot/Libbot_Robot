from __future__ import annotations

import hmac
import html
import json
import os
import shutil
import subprocess
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Dict, Optional

from core.device_config import (
    DeviceIdentity,
    atomic_write_device_json,
    get_device_json_path,
    get_var_dir,
    load_device_identity,
    wipe_robot_state_for_factory_reset,
)

SETUP_AP_SSID = "LIBBOT-SETUP"
AP_CONNECTION_NAME = "libbot-ap"
AP_IP_CIDR = "192.168.4.1/24"


class NetworkManagerController:
    """Manages Wi-Fi AP hotspot (LIBBOT-SETUP / LIBBOT-XXXX) and library Wi-Fi via nmcli."""

    def __init__(self, wifi_interface: Optional[str] = None) -> None:
        self.wifi_interface = wifi_interface or os.getenv("LIBOT_WIFI_IFACE", "wlan0")

    @staticmethod
    def _has_nmcli() -> bool:
        return shutil.which("nmcli") is not None

    def _run(self, args: list[str]) -> tuple[bool, str]:
        if not self._has_nmcli():
            return False, "nmcli not available"
        try:
            proc = subprocess.run(
                ["nmcli", *args],
                capture_output=True,
                text=True,
                timeout=20,
                check=False,
            )
            output = (proc.stdout or proc.stderr or "").strip()
            return proc.returncode == 0, output
        except (OSError, subprocess.SubprocessError) as exc:
            return False, str(exc)

    def has_wifi_connection(self) -> bool:
        ok, out = self._run(["-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"])
        if not ok:
            return False
        for line in out.splitlines():
            parts = line.split(":")
            if len(parts) >= 4 and parts[1] == "wifi" and parts[2] == "connected" and parts[3] != AP_CONNECTION_NAME:
                return True
        return False

    def start_ap(self, ssid: str) -> tuple[bool, str]:
        if not self._has_nmcli():
            return False, "nmcli not available (skipped in dev)"
        self._run(["connection", "delete", AP_CONNECTION_NAME])
        ok, out = self._run([
            "device", "wifi", "hotspot",
            "ifname", self.wifi_interface,
            "con-name", AP_CONNECTION_NAME,
            "ssid", ssid,
        ])
        if ok:
            self._run(["connection", "modify", AP_CONNECTION_NAME, "ipv4.addresses", AP_IP_CIDR])
            self._run(["connection", "up", AP_CONNECTION_NAME])
        return ok, out

    def stop_ap(self) -> None:
        if not self._has_nmcli():
            return
        self._run(["connection", "down", AP_CONNECTION_NAME])

    def connect_wifi(self, ssid: str, password: str) -> tuple[bool, str]:
        if not self._has_nmcli():
            return False, "nmcli not available (skipped in dev)"
        self.stop_ap()
        args = ["device", "wifi", "connect", ssid, "ifname", self.wifi_interface]
        if password:
            args.extend(["password", password])
        ok, out = self._run(args)
        if not ok:
            # Fallback: restore AP if Wi-Fi connection failed
            identity = load_device_identity()
            ap_ssid = ap_ssid_for_identity(identity)
            self.start_ap(ap_ssid)
        return ok, out

    def forget_saved_wifi(self) -> None:
        if not self._has_nmcli():
            return
        ok, out = self._run(["-t", "-f", "UUID,TYPE,NAME", "connection", "show"])
        if not ok:
            return
        for line in out.splitlines():
            parts = line.split(":", 2)
            if len(parts) == 3 and parts[1] == "802-11-wireless" and parts[2] != AP_CONNECTION_NAME:
                self._run(["connection", "delete", "uuid", parts[0]])


def ap_ssid_for_identity(identity: Optional[DeviceIdentity]) -> str:
    if identity is None:
        return SETUP_AP_SSID
    suffix = identity.serial_number.strip()[-4:] or "0000"
    return f"LIBBOT-{suffix.upper()}"


def verify_setup_pin(provided_pin: str) -> tuple[bool, int, str]:
    expected = os.getenv("LIBBOT_FACTORY_SETUP_PIN", "").strip()
    if not expected:
        return False, HTTPStatus.SERVICE_UNAVAILABLE, "LIBBOT_FACTORY_SETUP_PIN is not configured on robot."
    if not provided_pin or not hmac.compare_digest(provided_pin.strip(), expected):
        return False, HTTPStatus.UNAUTHORIZED, "Invalid factory setup PIN."
    return True, HTTPStatus.OK, ""


class SetupPortalServer:
    """Local HTTP portal at http://192.168.4.1 for Way 2 provisioning, Wi-Fi setup & Factory Reset."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: Optional[int] = None,
        device_path: Optional[Path] = None,
        var_dir: Optional[Path] = None,
        nm: Optional[NetworkManagerController] = None,
        on_provisioned: Optional[Callable[[DeviceIdentity], None]] = None,
        on_factory_reset: Optional[Callable[[], None]] = None,
    ) -> None:
        self.host = host
        self.port = port if port is not None else int(os.getenv("LIBOT_SETUP_PORT", "8088"))
        self.device_path = device_path or get_device_json_path()
        self.var_dir = var_dir or get_var_dir()
        self.nm = nm or NetworkManagerController()
        self.on_provisioned = on_provisioned
        self.on_factory_reset = on_factory_reset
        self._lock = threading.Lock()
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._server is not None:
            return
        portal = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                return

            def do_GET(self) -> None:
                if self.path == "/api/status":
                    identity = load_device_identity(portal.device_path)
                    payload = {
                        "provisioned": identity is not None,
                        "upload_locked": identity is not None,
                        "serial_number": identity.serial_number if identity else None,
                        "robot_id": identity.robot_id if identity else None,
                        "ap_ssid": ap_ssid_for_identity(identity),
                    }
                    self._send_json(HTTPStatus.OK, payload)
                    return

                if self.path in {"/", "/index.html"}:
                    identity = load_device_identity(portal.device_path)
                    self._send_html(HTTPStatus.OK, portal._render_html(identity))
                    return

                self._send_json(HTTPStatus.NOT_FOUND, {"message": "Not found"})

            def do_POST(self) -> None:
                length = int(self.headers.get("Content-Length", "0") or "0")
                raw = self.rfile.read(min(length, 256 * 1024))
                try:
                    body = json.loads(raw.decode("utf-8")) if raw else {}
                except (UnicodeDecodeError, json.JSONDecodeError):
                    self._send_json(HTTPStatus.BAD_REQUEST, {"message": "Invalid JSON body."})
                    return

                if self.path == "/api/provision":
                    portal._handle_provision(self, body)
                elif self.path == "/api/wifi":
                    portal._handle_wifi(self, body)
                elif self.path == "/api/factory-reset":
                    portal._handle_factory_reset(self, body)
                else:
                    self._send_json(HTTPStatus.NOT_FOUND, {"message": "Not found"})

            def _send_json(self, status: int, data: Dict[str, Any]) -> None:
                encoded = json.dumps(data, ensure_ascii=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(encoded)))
                self.end_headers()
                self.wfile.write(encoded)

            def _send_html(self, status: int, page: str) -> None:
                encoded = page.encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(encoded)))
                self.end_headers()
                self.wfile.write(encoded)

        self._server = ThreadingHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
            self._thread = None

    def _handle_provision(self, handler: Any, body: Dict[str, Any]) -> None:
        with self._lock:
            if load_device_identity(self.device_path) is not None:
                handler._send_json(HTTPStatus.FORBIDDEN, {
                    "message": "Robot already provisioned. Endpoint is locked; use Factory Reset first.",
                })
                return

            pin = str(handler.headers.get("X-Setup-Pin") or body.get("pin") or "")
            ok, status, err = verify_setup_pin(pin)
            if not ok:
                handler._send_json(status, {"message": err})
                return

            device_payload = body.get("device_json") if isinstance(body.get("device_json"), dict) else body
            try:
                identity = atomic_write_device_json(device_payload, self.device_path)
            except (ValueError, OSError) as exc:
                handler._send_json(HTTPStatus.BAD_REQUEST, {"message": str(exc)})
                return

            new_ap = ap_ssid_for_identity(identity)
            self.nm.start_ap(new_ap)

        if self.on_provisioned is not None:
            self.on_provisioned(identity)

        handler._send_json(HTTPStatus.OK, {
            "status": "ok",
            "robot_id": identity.robot_id,
            "serial_number": identity.serial_number,
            "ap_ssid": new_ap,
            "upload_locked": True,
        })

    def _handle_wifi(self, handler: Any, body: Dict[str, Any]) -> None:
        ssid = str(body.get("ssid") or "").strip()
        password = str(body.get("password") or "")
        if not ssid:
            handler._send_json(HTTPStatus.BAD_REQUEST, {"message": "Wi-Fi SSID is required."})
            return
        ok, msg = self.nm.connect_wifi(ssid, password)
        if ok:
            handler._send_json(HTTPStatus.OK, {"status": "ok", "message": f"Connected to {ssid}."})
        else:
            handler._send_json(HTTPStatus.BAD_GATEWAY, {"status": "error", "message": msg or "Failed to connect Wi-Fi."})

    def _handle_factory_reset(self, handler: Any, body: Dict[str, Any]) -> None:
        with self._lock:
            pin = str(handler.headers.get("X-Setup-Pin") or body.get("pin") or "")
            ok, status, err = verify_setup_pin(pin)
            if not ok:
                handler._send_json(status, {"message": err})
                return

            wipe_robot_state_for_factory_reset(self.device_path, self.var_dir)
            self.nm.forget_saved_wifi()
            self.nm.start_ap(SETUP_AP_SSID)

        if self.on_factory_reset is not None:
            self.on_factory_reset()

        handler._send_json(HTTPStatus.OK, {
            "status": "ok",
            "ap_ssid": SETUP_AP_SSID,
            "upload_locked": False,
        })

    @staticmethod
    def _render_html(identity: Optional[DeviceIdentity]) -> str:
        if identity is None:
            return """<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>LIBBOT-SETUP</title>
<style>body{font-family:system-ui,sans-serif;max-width:520px;margin:2rem auto;padding:0 1rem;background:#f8fafc;color:#0f172a}
.card{background:#fff;border:1px solid #e2e8f0;border-radius:10px;padding:1.25rem}
label{display:block;font-size:.85rem;font-weight:600;margin:.75rem 0 .25rem}
input,textarea,button{width:100%;box-sizing:border-box;padding:.55rem;border-radius:6px;border:1px solid #cbd5e1;font-size:.9rem}
button{margin-top:1rem;background:#0f172a;color:#fff;border:0;font-weight:600;cursor:pointer}
pre{background:#f1f5f9;padding:.6rem;border-radius:6px;font-size:.8rem;overflow:auto}</style></head>
<body><div class="card"><h2>LIBBOT-SETUP — Nạp device.json</h2>
<p>Nhập mã PIN (<code>LIBBOT_FACTORY_SETUP_PIN</code>) và chọn hoặc dán nội dung <code>device.json</code>.</p>
<label>Mã PIN</label><input id="pin" type="password" placeholder="Nhập Factory Setup PIN">
<label>Chọn file device.json</label><input id="file" type="file" accept=".json,application/json">
<label>Hoặc dán JSON</label><textarea id="json" rows="7" placeholder='{"robot_id":"..."}'></textarea>
<button onclick="submitProvision()">Nạp device.json</button>
<pre id="out"></pre></div>
<script>
document.getElementById('file').addEventListener('change', async (e) => {
  const f = e.target.files[0]; if (f) document.getElementById('json').value = await f.text();
});
async function submitProvision() {
  const out = document.getElementById('out');
  try {
    const res = await fetch('/api/provision', {
      method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-Setup-Pin': document.getElementById('pin').value},
      body: JSON.stringify({device_json: JSON.parse(document.getElementById('json').value)})
    });
    out.textContent = await res.text();
    if (res.ok) setTimeout(() => location.reload(), 800);
  } catch (err) { out.textContent = String(err); }
}
</script></body></html>"""

        serial = html.escape(identity.serial_number)
        rid = html.escape(identity.robot_id)
        ap = html.escape(ap_ssid_for_identity(identity))
        return f"""<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{ap}</title>
<style>body{{font-family:system-ui,sans-serif;max-width:520px;margin:2rem auto;padding:0 1rem;background:#f8fafc;color:#0f172a}}
.card{{background:#fff;border:1px solid #e2e8f0;border-radius:10px;padding:1.25rem;margin-bottom:1rem}}
label{{display:block;font-size:.85rem;font-weight:600;margin:.75rem 0 .25rem}}
input,button{{width:100%;box-sizing:border-box;padding:.55rem;border-radius:6px;border:1px solid #cbd5e1;font-size:.9rem}}
button{{margin-top:1rem;background:#0f172a;color:#fff;border:0;font-weight:600;cursor:pointer}}
button.danger{{background:#b91c1c}}
pre{{background:#f1f5f9;padding:.6rem;border-radius:6px;font-size:.8rem;overflow:auto}}</style></head>
<body>
<div class="card"><h2>{ap} — Đã cấp phát</h2>
<p><strong>Serial Number:</strong> <code>{serial}</code><br><strong>Robot ID:</strong> <code>{rid}</code></p>
<label>Wi-Fi SSID thư viện</label><input id="ssid" placeholder="Library_WiFi">
<label>Mật khẩu Wi-Fi</label><input id="pwd" type="password" placeholder="••••••••">
<button onclick="connectWifi()">Kết nối Wi-Fi</button></div>
<div class="card"><h3>Factory Reset tại chỗ</h3>
<label>Mã PIN (LIBBOT_FACTORY_SETUP_PIN)</label><input id="rpin" type="password">
<button class="danger" onclick="factoryReset()">Xóa device.json &amp; về LIBBOT-SETUP</button>
<pre id="out"></pre></div>
<script>
async function connectWifi() {{
  const res = await fetch('/api/wifi', {{
    method: 'POST', headers: {{'Content-Type': 'application/json'}},
    body: JSON.stringify({{ssid: document.getElementById('ssid').value, password: document.getElementById('pwd').value}})
  }});
  document.getElementById('out').textContent = await res.text();
}}
async function factoryReset() {{
  const res = await fetch('/api/factory-reset', {{
    method: 'POST',
    headers: {{'Content-Type': 'application/json', 'X-Setup-Pin': document.getElementById('rpin').value}},
    body: JSON.stringify({{}})
  }});
  document.getElementById('out').textContent = await res.text();
  if (res.ok) setTimeout(() => location.reload(), 800);
}}
</script></body></html>"""
