from __future__ import annotations

import json
import os
import shutil
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional
from urllib import request
from urllib.error import HTTPError, URLError

DEFAULT_DEVICE_JSON_PATH = "/etc/libot/device.json"
DEFAULT_VAR_DIR = "/var/lib/libot"
REQUIRED_DEVICE_FIELDS = ("robot_id", "serial_number", "mqtt_secret", "broker_host", "api_base_url")


@dataclass(frozen=True)
class DeviceIdentity:
    robot_id: str
    serial_number: str
    mqtt_secret: str
    broker_host: str
    broker_port: int
    broker_use_tls: bool
    api_base_url: str


def get_device_json_path() -> Path:
    override = os.getenv("LIBOT_DEVICE_CONFIG_PATH")
    return Path(override) if override else Path(DEFAULT_DEVICE_JSON_PATH)


def get_var_dir() -> Path:
    override = os.getenv("LIBOT_VAR_DIR")
    return Path(override) if override else Path(DEFAULT_VAR_DIR)


def validate_device_json_dict(data: Any) -> DeviceIdentity:
    if not isinstance(data, dict):
        raise ValueError("device.json must contain a JSON object.")

    missing = [key for key in REQUIRED_DEVICE_FIELDS if not str(data.get(key) or "").strip()]
    if missing:
        raise ValueError(f"device.json is missing required fields: {', '.join(missing)}")

    return DeviceIdentity(
        robot_id=str(data["robot_id"]).strip(),
        serial_number=str(data["serial_number"]).strip(),
        mqtt_secret=str(data["mqtt_secret"]).strip(),
        broker_host=str(data["broker_host"]).strip(),
        broker_port=int(data.get("broker_port", 8883)),
        broker_use_tls=bool(data.get("broker_use_tls", True)),
        api_base_url=str(data["api_base_url"]).strip().rstrip("/"),
    )


def load_device_identity(path: Optional[Path] = None) -> Optional[DeviceIdentity]:
    target = path or get_device_json_path()
    if not target.is_file():
        return None

    with target.open("r", encoding="utf-8") as file:
        data = json.load(file)

    return validate_device_json_dict(data)


def atomic_write_device_json(data: Dict[str, Any], path: Optional[Path] = None) -> DeviceIdentity:
    identity = validate_device_json_dict(data)
    target = path or get_device_json_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = target.parent / f".{target.name}.{os.getpid()}.tmp"

    normalized = {
        "robot_id": identity.robot_id,
        "serial_number": identity.serial_number,
        "mqtt_secret": identity.mqtt_secret,
        "broker_host": identity.broker_host,
        "broker_port": identity.broker_port,
        "broker_use_tls": identity.broker_use_tls,
        "api_base_url": identity.api_base_url,
    }

    with tmp_path.open("w", encoding="utf-8") as file:
        json.dump(normalized, file, indent=2)
        file.flush()
        os.fsync(file.fileno())

    os.chmod(tmp_path, 0o600)
    os.replace(tmp_path, target)
    os.chmod(target, 0o600)
    return identity


def save_device_config_cache(config: Dict[str, Any], var_dir: Optional[Path] = None) -> None:
    root = var_dir or get_var_dir()
    root.mkdir(parents=True, exist_ok=True)
    cache_path = root / "device_config_cache.json"
    tmp_path = root / f".device_config_cache.{os.getpid()}.tmp"
    with tmp_path.open("w", encoding="utf-8") as file:
        json.dump(config, file, indent=2)
    os.replace(tmp_path, cache_path)


def load_device_config_cache(var_dir: Optional[Path] = None) -> Optional[Dict[str, Any]]:
    root = var_dir or get_var_dir()
    cache_path = root / "device_config_cache.json"
    if not cache_path.is_file():
        return None
    try:
        with cache_path.open("r", encoding="utf-8") as file:
            data = json.load(file)
        return data if isinstance(data, dict) else None
    except (OSError, json.JSONDecodeError):
        return None


def wipe_robot_state_for_factory_reset(
    device_path: Optional[Path] = None,
    var_dir: Optional[Path] = None,
) -> None:
    target_device = device_path or get_device_json_path()
    if target_device.exists():
        target_device.unlink()

    root = var_dir or get_var_dir()
    for rel in ("device_config_cache.json", "last_pose.json"):
        candidate = root / rel
        if candidate.exists():
            candidate.unlink()

    maps_cache = root / "maps"
    if maps_cache.exists():
        shutil.rmtree(maps_cache, ignore_errors=True)


def fetch_device_config(identity: DeviceIdentity, timeout: float = 10.0) -> Dict[str, Any]:
    url = f"{identity.api_base_url}/api/device/config"
    req = request.Request(
        url,
        method="GET",
        headers={
            "Accept": "application/json",
            "X-Robot-Id": identity.robot_id,
            "X-Robot-Secret": identity.mqtt_secret,
        },
    )
    with request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8")
        parsed = json.loads(raw)
        if not isinstance(parsed, dict):
            raise ValueError("GET /api/device/config did not return a JSON object.")
        save_device_config_cache(parsed)
        return parsed


def fetch_device_config_with_backoff(
    identity: DeviceIdentity,
    delays: tuple[float, ...] = (5.0, 10.0, 30.0),
    timeout: float = 10.0,
) -> Optional[Dict[str, Any]]:
    attempts = (0.0,) + delays
    for idx, delay in enumerate(attempts):
        if delay > 0:
            time.sleep(delay)
        try:
            return fetch_device_config(identity, timeout=timeout)
        except (HTTPError, URLError, TimeoutError, ValueError, OSError) as exc:
            if idx == len(attempts) - 1:
                print(f"[device_config] Failed to sync GET /api/device/config after {len(attempts)} attempts: {exc}")
                return load_device_config_cache()
    return load_device_config_cache()
