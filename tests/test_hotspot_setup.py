from __future__ import annotations

import importlib.util
import json
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from urllib import request
from urllib.error import HTTPError

ROBOT_APP_DIR = Path(__file__).resolve().parents[1] / "robot_app"
core_pkg = types.ModuleType("core")
core_pkg.__path__ = [str(ROBOT_APP_DIR / "core")]
sys.modules.setdefault("core", core_pkg)


def _load(name: str, file_path: Path):
    spec = importlib.util.spec_from_file_location(name, file_path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


device_config = _load("core.device_config", ROBOT_APP_DIR / "core" / "device_config.py")
hotspot_setup = _load("core.hotspot_setup", ROBOT_APP_DIR / "core" / "hotspot_setup.py")
load_device_identity = device_config.load_device_identity
NetworkManagerController = hotspot_setup.NetworkManagerController
SetupPortalServer = hotspot_setup.SetupPortalServer


class _FakeNm(NetworkManagerController):
    def __init__(self) -> None:
        super().__init__(wifi_interface="wlan0")
        self.started_aps: list[str] = []
        self.forgot_wifi = False

    def start_ap(self, ssid: str) -> tuple[bool, str]:
        self.started_aps.append(ssid)
        return True, "ok"

    def forget_saved_wifi(self) -> None:
        self.forgot_wifi = True


class HotspotSetupTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.device_path = Path(self.tmp.name) / "etc" / "device.json"
        self.var_dir = Path(self.tmp.name) / "var"
        self.nm = _FakeNm()
        os.environ["LIBBOT_FACTORY_SETUP_PIN"] = "246810"
        self.portal = SetupPortalServer(
            host="127.0.0.1",
            port=0,
            device_path=self.device_path,
            var_dir=self.var_dir,
            nm=self.nm,
        )
        self.portal.start()
        self.port = self.portal._server.server_address[1]
        self.base = f"http://127.0.0.1:{self.port}"

    def tearDown(self) -> None:
        self.portal.stop()
        os.environ.pop("LIBBOT_FACTORY_SETUP_PIN", None)
        self.tmp.cleanup()

    def _post(self, path: str, body: dict, pin: str | None = None) -> tuple[int, dict]:
        headers = {"Content-Type": "application/json"}
        if pin is not None:
            headers["X-Setup-Pin"] = pin
        req = request.Request(
            f"{self.base}{path}",
            method="POST",
            data=json.dumps(body).encode("utf-8"),
            headers=headers,
        )
        try:
            with request.urlopen(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except HTTPError as err:
            return err.code, json.loads(err.read().decode("utf-8"))

    def test_provision_requires_pin_writes_atomically_locks_403_and_factory_resets(self) -> None:
        payload = {
            "device_json": {
                "robot_id": "3fa85f64-5717-4562-b3fc-2c963f66afa6",
                "serial_number": "LIBBOT-M1-0042",
                "mqtt_secret": "super-secret-value",
                "broker_host": "mqtt.libbot.local",
                "broker_port": 8883,
                "broker_use_tls": True,
                "api_base_url": "https://api.libbot.local",
            }
        }

        # Wrong PIN -> 401
        status, _ = self._post("/api/provision", payload, pin="000000")
        self.assertEqual(status, 401)
        self.assertFalse(self.device_path.exists())

        # Correct PIN -> 200, writes device.json (0600) & switches AP to LIBBOT-0042
        status, data = self._post("/api/provision", payload, pin="246810")
        self.assertEqual(status, 200)
        self.assertEqual(data["ap_ssid"], "LIBBOT-0042")
        self.assertTrue(data["upload_locked"])
        self.assertEqual(self.nm.started_aps[-1], "LIBBOT-0042")
        identity = load_device_identity(self.device_path)
        self.assertIsNotNone(identity)
        self.assertEqual(identity.serial_number, "LIBBOT-M1-0042")

        # Subsequent upload -> 403 Forbidden
        status, _ = self._post("/api/provision", payload, pin="246810")
        self.assertEqual(status, 403)

        # Factory Reset -> wipes device.json, unlocks upload, restarts LIBBOT-SETUP
        status, reset_data = self._post("/api/factory-reset", {}, pin="246810")
        self.assertEqual(status, 200)
        self.assertEqual(reset_data["ap_ssid"], "LIBBOT-SETUP")
        self.assertFalse(reset_data["upload_locked"])
        self.assertFalse(self.device_path.exists())
        self.assertTrue(self.nm.forgot_wifi)
        self.assertEqual(self.nm.started_aps[-1], "LIBBOT-SETUP")


if __name__ == "__main__":
    unittest.main()
