from __future__ import annotations

import json
import os
import ssl
import threading
import time
import uuid
from datetime import datetime, timezone
from typing import Any, Callable, Dict, Optional
from urllib import parse

import paho.mqtt.client as mqtt


class RobotMqttError(OSError):
    pass


class RobotMqttTransport:
    """Persistent MQTT link for robot commands, telemetry and backend RPC."""

    ROOT = "libot/v1"

    def __init__(self, settings: Dict[str, Any], runtime_id: str):
        mqtt_settings = settings.get("mqtt", {}) if isinstance(settings.get("mqtt"), dict) else {}
        self.runtime_id = runtime_id.strip().lower()
        if self.runtime_id not in {"real", "sim"}:
            raise ValueError("MQTT runtime id must be 'real' or 'sim'.")
        self.host = os.getenv("LIBOT_MQTT_HOST", str(mqtt_settings.get("host", "127.0.0.1")))
        self.port = int(os.getenv("LIBOT_MQTT_PORT", mqtt_settings.get("port", 8883)))
        self.username = os.getenv("LIBOT_MQTT_USERNAME", str(mqtt_settings.get("username", "")))
        self.password = os.getenv("LIBOT_MQTT_PASSWORD", str(mqtt_settings.get("password", "")))
        self.use_tls = self._bool_env("LIBOT_MQTT_TLS", mqtt_settings.get("use_tls", True))
        self.ca_cert = os.getenv("LIBOT_MQTT_CA_CERT", str(mqtt_settings.get("ca_cert", "")))
        self.keepalive = int(mqtt_settings.get("keepalive_seconds", 30))
        self._client_id = os.getenv("LIBOT_MQTT_CLIENT_ID", f"libot-{self.runtime_id}")
        self._client = self._build_mqtt_client(self._client_id)
        self._camera_client = self._build_mqtt_client(f"{self._client_id}-cam", max_queued=2)
        self._ready = threading.Event()
        self._camera_ready = threading.Event()
        self._camera_wake = threading.Event()
        self._camera_stop = threading.Event()
        self._camera_lock = threading.Lock()
        self._latest_camera_frame: Optional[bytes] = None
        self._camera_thread: Optional[threading.Thread] = None
        self._lock = threading.RLock()
        self._pending: Dict[str, Dict[str, Any]] = {}
        self._completed_commands: Dict[str, Dict[str, Any]] = {}
        self._inflight_commands: set[str] = set()
        self._command_handler: Optional[Callable[[Any], Any]] = None
        self._media_token: Optional[str] = None
        self._media_token_expires = 0.0
        self._started = False
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message = self._on_message
        self._client.will_set(self._topic("robot/status"), payload=self._status_payload("offline"), qos=1, retain=True)
        self._camera_client.on_connect = self._on_camera_connect
        self._camera_client.on_disconnect = self._on_camera_disconnect

    def _build_mqtt_client(self, client_id: str, max_queued: int = 0) -> mqtt.Client:
        client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
            protocol=mqtt.MQTTv311,
            clean_session=True,
        )
        if max_queued > 0:
            client.max_queued_messages_set(max_queued)
        if self.username:
            client.username_pw_set(self.username, self.password)
        if self.use_tls:
            client.tls_set(
                ca_certs=self.ca_cert or None,
                cert_reqs=ssl.CERT_REQUIRED,
                tls_version=ssl.PROTOCOL_TLS_CLIENT,
            )
        return client

    def set_command_handler(self, handler: Callable[[Any], Any]) -> None:
        self._command_handler = handler

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        self._camera_stop.clear()
        self._client.connect_async(self.host, self.port, self.keepalive)
        self._client.loop_start()
        self._camera_client.connect_async(self.host, self.port, self.keepalive)
        self._camera_client.loop_start()
        self._camera_thread = threading.Thread(target=self._camera_publish_loop, name="mqtt-camera-pub", daemon=True)
        self._camera_thread.start()

    def stop(self) -> None:
        if not self._started:
            return
        self._started = False
        self._camera_stop.set()
        self._camera_wake.set()
        try:
            if self._camera_client.is_connected():
                self._camera_client.disconnect()
        except Exception:
            pass
        try:
            if self._client.is_connected():
                self.publish_json(self._topic("robot/status"), {"status": "offline", "runtimeId": self.runtime_id}, qos=1, retain=True)
                self._client.disconnect()
        finally:
            self._camera_client.loop_stop()
            self._client.loop_stop()

    def wait_ready(self, timeout: float = 10.0) -> bool:
        return self._ready.wait(max(0.0, timeout))

    def publish_telemetry(self, telemetry: Dict[str, Any]) -> None:
        self.publish_json(self._topic("robot/telemetry"), self._envelope("telemetry", telemetry), qos=0)

    def publish_map(self, occupancy_grid: Dict[str, Any]) -> None:
        self.publish_json(self._topic("robot/map"), self._envelope("map", occupancy_grid), qos=1)

    def publish_camera_frame(self, jpeg_bytes: bytes) -> None:
        if not self._camera_ready.is_set() or not jpeg_bytes:
            return
        with self._camera_lock:
            self._latest_camera_frame = jpeg_bytes
        self._camera_wake.set()

    def _camera_publish_loop(self) -> None:
        topic = self._topic("robot/camera")
        while not self._camera_stop.is_set():
            self._camera_wake.wait(timeout=0.5)
            self._camera_wake.clear()
            if self._camera_stop.is_set() or not self._camera_ready.is_set():
                continue
            with self._camera_lock:
                frame = self._latest_camera_frame
                self._latest_camera_frame = None
            if not frame:
                continue
            try:
                self._camera_client.publish(topic, frame, qos=0, retain=False)
            except Exception:
                continue

    def _on_camera_connect(self, client: mqtt.Client, userdata: Any, flags: Any, reason_code: Any, properties: Any) -> None:
        if not reason_code.is_failure:
            self._camera_ready.set()

    def _on_camera_disconnect(self, client: mqtt.Client, userdata: Any, disconnect_flags: Any, reason_code: Any, properties: Any) -> None:
        self._camera_ready.clear()

    def request_operation(self, operation: str, payload: Dict[str, Any], timeout: float = 10.0) -> Any:
        return self._request(operation, payload, timeout, "robot/rpc-request")

    def publish_event(self, operation: str, payload: Dict[str, Any], timeout: float = 10.0) -> Any:
        return self._request(operation, payload, timeout, "robot/event")

    def media_access_token(self) -> str:
        with self._lock:
            if self._media_token and time.time() < self._media_token_expires - 30:
                return self._media_token
        response = self.request_operation("media.upload-token", {}, timeout=10.0)
        if not isinstance(response, dict) or not response.get("accessToken"):
            raise RobotMqttError("Backend did not issue an HTTP media token.")
        expires_text = str(response.get("expiresAtUtc") or "")
        try:
            expires = datetime.fromisoformat(expires_text.replace("Z", "+00:00")).timestamp()
        except ValueError:
            expires = time.time() + 240
        with self._lock:
            self._media_token = str(response["accessToken"])
            self._media_token_expires = expires
            return self._media_token

    def request_http(self, method: str, url: str, body: Any = None, timeout: float = 10.0) -> Any:
        """Translate known legacy robot API routes into named MQTT RPC operations."""
        parsed = parse.urlsplit(url)
        route = parsed.path.rstrip("/")
        query = parse.parse_qs(parsed.query)
        payload: Dict[str, Any] = body if isinstance(body, dict) else {}
        operation: Optional[str] = None
        normalized_method = method.upper()

        if route == "/api/robot-runtimes/real/maps/latest" and normalized_method == "GET":
            operation = "maps.latest"
        elif route.startswith("/api/maps/"):
            parts = route.split("/")
            if len(parts) == 4 and normalized_method == "GET":
                operation, payload = "maps.get", {"id": parts[3]}
            elif len(parts) == 5 and normalized_method == "GET" and parts[4] in {"zones", "endpoints"}:
                operation, payload = f"maps.{parts[4]}", {"id": parts[3]}
        elif route == "/api/book-guidance/search" and normalized_method == "GET":
            operation, payload = "books.search", {
                "query": query.get("query", [""])[0],
                "matchMode": query.get("matchMode", ["FUZZY"])[0],
            }
        elif route.startswith("/api/book-guidance/books/") and normalized_method == "GET":
            operation, payload = "books.get", {"id": route.rsplit("/", 1)[-1]}
        elif route == "/api/book-guidance/feedback" and normalized_method == "POST":
            operation = "books.feedback"
        elif route == "/api/facility-guidance/search" and normalized_method == "GET":
            operation, payload = "facilities.search", {
                "query": query.get("query", [""])[0],
                "matchMode": query.get("matchMode", ["FUZZY"])[0],
            }
        elif route.startswith("/api/facility-guidance/facilities/") and normalized_method == "GET":
            operation, payload = "facilities.get", {"id": route.rsplit("/", 1)[-1]}
        elif route == "/api/facility-guidance/feedback" and normalized_method == "POST":
            operation = "facilities.feedback"
        elif route.startswith("/api/workflow-data/simulation/books/search") and normalized_method == "GET":
            operation, payload = "simulation.books.search", {"query": query.get("query", [""])[0]}
        elif route.startswith("/api/workflow-data/simulation/books/") and normalized_method == "GET":
            operation, payload = "simulation.books.get", {"id": route.rsplit("/", 1)[-1]}
        elif route.startswith("/api/workflow-data/simulation/facilities/search") and normalized_method == "GET":
            operation, payload = "simulation.facilities.search", {"query": query.get("query", [""])[0]}
        elif route.startswith("/api/workflow-data/simulation/facilities/") and normalized_method == "GET":
            operation, payload = "simulation.facilities.get", {"id": route.rsplit("/", 1)[-1]}
        elif route == "/api/workflow-data/inventory/scan" and normalized_method == "POST":
            operation = "inventory.scan"
        elif route == "/api/workflow-data/inventory/reports" and normalized_method == "POST":
            operation = "inventory.report"
        elif route == "/api/workflow-data/inventory/actions" and normalized_method == "POST":
            operation = "inventory.action"
        elif route == "/api/workflow-data/inventory/visual-checks" and normalized_method == "POST":
            operation = "inventory.visual-check"
        elif route == "/api/workflow-data/patrol/observations" and normalized_method == "POST":
            operation = "patrol.observation"
        elif route == "/api/workflow-data/patrol/reports" and normalized_method == "POST":
            operation = "patrol.report"
        elif route == "/api/workflow-data/patrol/actions" and normalized_method == "POST":
            operation = "patrol.action"
        elif route == "/api/workflow-data/patrol/captures/simulation" and normalized_method == "POST":
            operation = "patrol.capture-simulation"
        elif route.endswith("/execution/events/state") and normalized_method == "POST":
            operation, payload = "job.execution.state", {"jobId": route.split("/")[-4], **payload}
        elif route.endswith("/execution/completed") and normalized_method == "POST":
            operation, payload = "job.execution.completed", {"jobId": route.split("/")[-3], **payload}

        if not operation:
            raise RobotMqttError(f"Robot MQTT RPC does not allow {normalized_method} {route}.")
        return self.request_operation(operation, payload, timeout)

    def publish_json(self, topic: str, payload: Dict[str, Any], qos: int = 1, retain: bool = False) -> None:
        if not self._ready.is_set():
            raise RobotMqttError("MQTT broker is disconnected.")
        result = self._client.publish(topic, json.dumps(payload, separators=(",", ":"), ensure_ascii=False), qos=qos, retain=retain)
        if result.rc != mqtt.MQTT_ERR_SUCCESS:
            raise RobotMqttError(f"MQTT publish failed with result {result.rc}.")

    def _request(self, operation: str, payload: Dict[str, Any], timeout: float, topic_suffix: str) -> Any:
        if not self._ready.wait(max(0.1, timeout)):
            raise RobotMqttError("MQTT broker connection timed out.")
        correlation_id = uuid.uuid4().hex
        result: Dict[str, Any] = {"event": threading.Event()}
        with self._lock:
            self._pending[correlation_id] = result
        envelope = self._envelope(operation, payload)
        envelope["correlationId"] = correlation_id
        envelope["expiresAtUtc"] = datetime.fromtimestamp(time.time() + timeout, timezone.utc).isoformat()
        try:
            self.publish_json(self._topic(topic_suffix), envelope, qos=1)
            if not result["event"].wait(max(0.1, timeout)):
                raise TimeoutError(f"MQTT RPC {operation} timed out.")
            reply = result.get("reply", {})
            if not reply.get("success", False):
                raise RobotMqttError(str(reply.get("error") or f"Backend RPC {operation} failed."))
            return reply.get("payload")
        finally:
            with self._lock:
                self._pending.pop(correlation_id, None)

    def _on_connect(self, client: mqtt.Client, userdata: Any, flags: Any, reason_code: Any, properties: Any) -> None:
        if reason_code.is_failure:
            return
        client.subscribe(self._topic("backend/command"), qos=1)
        client.subscribe(self._topic("backend/rpc-reply"), qos=1)
        self._ready.set()
        self.publish_json(self._topic("robot/status"), {"status": "online", "runtimeId": self.runtime_id}, qos=1, retain=True)

    def _on_disconnect(self, client: mqtt.Client, userdata: Any, disconnect_flags: Any, reason_code: Any, properties: Any) -> None:
        self._ready.clear()

    def _on_message(self, client: mqtt.Client, userdata: Any, message: mqtt.MQTTMessage) -> None:
        try:
            envelope = json.loads(message.payload.decode("utf-8"))
            if envelope.get("runtimeId") != self.runtime_id:
                return
            if message.topic == self._topic("backend/rpc-reply"):
                correlation_id = str(envelope.get("correlationId") or "")
                with self._lock:
                    pending = self._pending.get(correlation_id)
                if pending is not None:
                    pending["reply"] = envelope
                    pending["event"].set()
            elif message.topic == self._topic("backend/command"):
                threading.Thread(target=self._handle_command, args=(envelope,), daemon=True).start()
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
            return

    def _handle_command(self, envelope: Dict[str, Any]) -> None:
        correlation_id = str(envelope.get("correlationId") or envelope.get("messageId") or "")
        if not correlation_id:
            return
        with self._lock:
            cached = self._completed_commands.get(correlation_id)
            if cached is not None:
                reply = dict(cached)
                self._publish_command_reply(reply)
                return
            if correlation_id in self._inflight_commands:
                return
            self._inflight_commands.add(correlation_id)

        try:
            expires = envelope.get("expiresAtUtc")
            if expires and datetime.fromisoformat(str(expires).replace("Z", "+00:00")) < datetime.now(timezone.utc):
                result: Any = {"status": "error", "message": "Command expired before execution."}
            elif self._command_handler is None:
                result = {"status": "error", "message": "No robot command handler is configured."}
            else:
                result = self._command_handler(envelope.get("payload"))
            succeeded = isinstance(result, dict) and str(result.get("status", "")).lower() in {"ok", "accepted"}
            reply = {
                "messageId": uuid.uuid4().hex,
                "correlationId": correlation_id,
                "runtimeId": self.runtime_id,
                "operation": envelope.get("operation", "command"),
                "sentAtUtc": datetime.now(timezone.utc).isoformat(),
                "success": succeeded,
                "payload": result if succeeded else None,
                "error": None if succeeded else str((result or {}).get("message", "Robot command failed.")),
            }
            with self._lock:
                self._completed_commands[correlation_id] = reply
                if len(self._completed_commands) > 256:
                    self._completed_commands.pop(next(iter(self._completed_commands)))
            self._publish_command_reply(reply)
        except Exception as exc:
            self._publish_command_reply({
                "messageId": uuid.uuid4().hex,
                "correlationId": correlation_id,
                "runtimeId": self.runtime_id,
                "operation": envelope.get("operation", "command"),
                "sentAtUtc": datetime.now(timezone.utc).isoformat(),
                "success": False,
                "error": str(exc),
            })
        finally:
            with self._lock:
                self._inflight_commands.discard(correlation_id)

    def _publish_command_reply(self, reply: Dict[str, Any]) -> None:
        try:
            self.publish_json(self._topic("robot/command-reply"), reply, qos=1)
        except RobotMqttError:
            pass

    def _envelope(self, operation: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "messageId": uuid.uuid4().hex,
            "runtimeId": self.runtime_id,
            "operation": operation,
            "sentAtUtc": datetime.now(timezone.utc).isoformat(),
            "payload": payload,
        }

    def _status_payload(self, status: str) -> str:
        return json.dumps(
            {"status": status, "runtimeId": self.runtime_id},
            separators=(",", ":"),
            ensure_ascii=False,
        )

    def _topic(self, suffix: str) -> str:
        return f"{self.ROOT}/{self.runtime_id}/{suffix}"

    @staticmethod
    def _bool_env(name: str, default: Any) -> bool:
        value = os.getenv(name)
        if value is None:
            return bool(default)
        return value.strip().lower() in {"1", "true", "yes", "on"}
