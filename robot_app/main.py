from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path
from typing import Any, Dict

from core.device_config import (
    fetch_device_config_with_backoff,
    load_device_identity,
    wipe_robot_state_for_factory_reset,
)
from core.hotspot_setup import (
    NetworkManagerController,
    SETUP_AP_SSID,
    SetupPortalServer,
    ap_ssid_for_identity,
)
from core.mqtt_transport import RobotMqttTransport
from core.workflow_engine import WorkflowEngine
from runtime_gateway import RobotRuntimeGateway

ROOT = Path(__file__).resolve().parent
CONFIG_PATH = ROOT / "config" / "settings.json"


def load_settings() -> dict:
    with CONFIG_PATH.open("r", encoding="utf-8") as file:
        return json.load(file)


def apply_device_config(
    config: Dict[str, Any],
    runtime_gateway: RobotRuntimeGateway,
    workflow: WorkflowEngine,
) -> None:
    effective = config.get("effective_params") or {}
    if isinstance(effective, dict):
        if "telemetry_hz" in effective:
            runtime_gateway.telemetry_hz = max(1.0, min(float(effective["telemetry_hz"]), 10.0))
        if "amcl_localization_timeout_sec" in effective:
            runtime_gateway.AMCL_LOCALIZATION_TIMEOUT_SEC = float(effective["amcl_localization_timeout_sec"])
        if "max_linear_speed" in effective:
            runtime_gateway.max_linear_speed = float(effective["max_linear_speed"])
        if "max_angular_speed" in effective:
            runtime_gateway.max_angular_speed = float(effective["max_angular_speed"])
        if "book_detect_conf_threshold" in effective:
            runtime_gateway.book_detect_conf_threshold = float(effective["book_detect_conf_threshold"])
        if "shelf_clearance_m" in effective:
            clearance = float(effective["shelf_clearance_m"])
            runtime_gateway.shelf_clearance_m = clearance
            hardware_cfg = workflow.settings.setdefault("hardware", {})
            inv_scan = hardware_cfg.setdefault("inventory_scan", {})
            if isinstance(inv_scan, dict):
                inv_scan["shelf_clearance_m"] = clearance

    capabilities = config.get("capabilities") or {}
    if isinstance(capabilities, dict):
        setattr(runtime_gateway, "capabilities", capabilities)
        setattr(workflow, "capabilities", capabilities)


def main() -> None:
    settings = load_settings()
    nm = NetworkManagerController()
    provisioned_event = threading.Event()
    reset_event = threading.Event()

    portal = SetupPortalServer(
        nm=nm,
        on_provisioned=lambda _identity: provisioned_event.set(),
        on_factory_reset=lambda: reset_event.set(),
    )
    if os.getenv("LIBOT_ENABLE_SETUP_PORTAL", "1").strip().lower() not in {"0", "false", "no"}:
        portal.start()

    try:
        while True:
            reset_event.clear()
            identity = load_device_identity()
            if identity is None:
                provisioned_event.clear()
                nm.start_ap(SETUP_AP_SSID)
                print(f"[startup] No device.json found. Started AP {SETUP_AP_SSID}; waiting for Way 2 provisioning...")
                while not provisioned_event.wait(timeout=1.0):
                    if load_device_identity() is not None:
                        break
                identity = load_device_identity()
                if identity is None:
                    continue

            if not nm.has_wifi_connection():
                nm.start_ap(ap_ssid_for_identity(identity))

            runtime_settings = {**settings, "runtime": {**settings.get("runtime", {}), "backend_url": identity.api_base_url}}

            mqtt_transport = RobotMqttTransport(runtime_settings, device_identity=identity)
            runtime_gateway = RobotRuntimeGateway(runtime_settings, mqtt_transport=mqtt_transport)
            runtime_gateway.device_identity = identity
            workflow = WorkflowEngine(runtime_settings, runtime_gateway, mqtt_transport=mqtt_transport)

            synced = fetch_device_config_with_backoff(identity)
            if synced is not None:
                apply_device_config(synced, runtime_gateway, workflow)

            def handle_request(payload: object) -> object:
                if isinstance(payload, dict) and payload.get("command") == "sync_config":
                    refreshed = fetch_device_config_with_backoff(identity, delays=(2.0, 5.0))
                    if refreshed is not None:
                        apply_device_config(refreshed, runtime_gateway, workflow)
                        return {"status": "ok", "message": "Device config synchronized."}
                    return {"status": "error", "message": "Failed to fetch device config."}

                if isinstance(payload, dict) and payload.get("command") == "factory_reset":
                    wipe_robot_state_for_factory_reset()
                    nm.forget_saved_wifi()
                    nm.start_ap(SETUP_AP_SSID)
                    reset_event.set()
                    return {"status": "ok", "message": "Factory reset executed; returning to LIBBOT-SETUP."}

                runtime_response = runtime_gateway.handle_request(payload)
                return runtime_response if runtime_response is not None else workflow.handle_request(payload)

            mqtt_transport.set_command_handler(handle_request)
            workflow.load_default_workflow()

            try:
                mqtt_transport.start()
                runtime_gateway.start()
                if synced and isinstance(synced.get("desired_active_map"), dict):
                    runtime_gateway.handle_request({
                        "command": "activate_map",
                        **synced["desired_active_map"],
                    })
                while not reset_event.is_set():
                    time.sleep(1.0)
            finally:
                runtime_gateway.stop()
                mqtt_transport.stop()
    except KeyboardInterrupt:
        pass
    finally:
        portal.stop()


if __name__ == "__main__":
    main()
