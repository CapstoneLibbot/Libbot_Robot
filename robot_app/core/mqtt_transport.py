from __future__ import annotations

import json
import logging
import os
import ssl
import threading
import time
import uuid
from datetime import datetime, timedelta, timezone
from typing import Any, Callable, Dict, Optional
from urllib import parse

import paho.mqtt.client as mqtt

logger = logging.getLogger(__name__)


class RobotMqttError(OSError):
    pass


class RobotMqttTransport:
    """Persistent MQTT link for robot commands, telemetry and backend RPC."""

    ROOT = "libot/v1"

    def __init__(self, settings: Dict[str, Any], execution_mode: str = "", device_identity: Any = None):
        mqtt_settings = settings.get("mqtt", {}) if isinstance(settings.get("mqtt"), dict) else {}
        self.device_identity = device_identity
        self.robot_id: Optional[str] = getattr(device_identity, "robot_id", None) if device_identity is not None else None
        if not self.robot_id:
            raise ValueError("RobotMqttTransport requires device_identity with a valid robot_id.")
        self.execution_mode = self.robot_id
        self.host = str(device_identity.broker_host)
        self.port = int(device_identity.broker_port)
        self.username = str(device_identity.robot_id)
        self.password = str(device_identity.mqtt_secret)
        self.use_tls = bool(device_identity.broker_use_tls)
        self.ca_cert = os.getenv("LIBOT_MQTT_CA_CERT", str(mqtt_settings.get("ca_cert", "")))
        self.keepalive = int(mqtt_settings.get("keepalive_seconds", 30))
        client_id = f"libot-{self.robot_id}"
        self._client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
            protocol=mqtt.MQTTv311,
            clean_session=True,
        )
        if self.username:
            self._client.username_pw_set(self.username, self.password)
        if self.use_tls:
            self._client.tls_set(
                ca_certs=self.ca_cert or None,
                cert_reqs=ssl.CERT_REQUIRED,
                tls_version=ssl.PROTOCOL_TLS_CLIENT,
            )
        self._ready = threading.Event()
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

    def set_command_handler(self, handler: Callable[[Any], Any]) -> None:
        self._command_handler = handler

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        self._client.connect_async(self.host, self.port, self.keepalive)
        self._client.loop_start()

    def stop(self) -> None:
        if not self._started:
            return
        self._started = False
        try:
            if self._client.is_connected():
                self.publish_json(self._topic("robot/status"), {"status": "offline"}, qos=1, retain=True)
                self._client.disconnect()
        finally:
            self._client.loop_stop()

    def wait_ready(self, timeout: float = 10.0) -> bool:
        return self._ready.wait(max(0.0, timeout))

    def publish_telemetry(self, telemetry: Dict[str, Any]) -> None:
        self.publish_json(self._topic("robot/telemetry"), self._envelope("telemetry", telemetry), qos=0)

    def publish_map(self, occupancy_grid: Dict[str, Any]) -> None:
        self.publish_json(self._topic("robot/map"), self._envelope("map", occupancy_grid), qos=1)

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

    _LEGACY_POST_RPC_OPERATIONS: Dict[str, str] = {
        "/api/book-guidance/feedback": "books.feedback",
        "/api/facility-guidance/feedback": "facilities.feedback",
        "/api/workflow-data/inventory/scan": "inventory.scan",
        "/api/workflow-data/inventory/reports": "inventory.report",
        "/api/workflow-data/inventory/actions": "inventory.action",
        "/api/workflow-data/inventory/visual-checks": "inventory.visual-check",
        "/api/workflow-data/patrol/observations": "patrol.observation",
        "/api/workflow-data/patrol/reports": "patrol.report",
        "/api/workflow-data/patrol/actions": "patrol.action",
    }
    _LEGACY_SEARCH_RPC_OPERATIONS: Dict[str, str] = {
        "/api/book-guidance/search": "books.search",
        "/api/facility-guidance/search": "facilities.search",
    }
    _LEGACY_DETAIL_RPC_PREFIXES: tuple[tuple[str, str], ...] = (
        ("/api/book-guidance/books/", "books.get"),
        ("/api/facility-guidance/facilities/", "facilities.get"),
    )

    @classmethod
    def _resolve_legacy_http_rpc(
        cls,
        method: str,
        route: str,
        query: Dict[str, list[str]],
        body: Dict[str, Any],
    ) -> tuple[str, Dict[str, Any]]:
        if method == "POST":
            if route in cls._LEGACY_POST_RPC_OPERATIONS:
                return cls._LEGACY_POST_RPC_OPERATIONS[route], body
            if route.endswith("/execution/events/state"):
                return "job.execution.state", {"jobId": route.split("/")[-4], **body}
            if route.endswith("/execution/completed"):
                return "job.execution.completed", {"jobId": route.split("/")[-3], **body}
        elif method == "GET":
            if route in cls._LEGACY_SEARCH_RPC_OPERATIONS:
                return cls._LEGACY_SEARCH_RPC_OPERATIONS[route], {
                    "query": query.get("query", [""])[0],
                    "matchMode": query.get("matchMode", ["FUZZY"])[0],
                }
            if route.startswith("/api/maps/"):
                parts = route.split("/")
                if len(parts) == 4:
                    return "maps.get", {"id": parts[3]}
                if len(parts) == 5 and parts[4] in {"zones", "endpoints"}:
                    return f"maps.{parts[4]}", {"id": parts[3]}
            for prefix, operation in cls._LEGACY_DETAIL_RPC_PREFIXES:
                if route.startswith(prefix):
                    return operation, {"id": route.rsplit("/", 1)[-1]}

        raise RobotMqttError(f"Robot MQTT RPC does not allow {method} {route}.")

    def request_http(self, method: str, url: str, body: Any = None, timeout: float = 10.0) -> Any:
        """Translate known legacy robot API routes into named MQTT RPC operations."""
        parsed = parse.urlsplit(url)
        route = parsed.path.rstrip("/")
        query = parse.parse_qs(parsed.query)
        payload: Dict[str, Any] = body if isinstance(body, dict) else {}
        operation, resolved_payload = self._resolve_legacy_http_rpc(method.upper(), route, query, payload)
        return self.request_operation(operation, resolved_payload, timeout)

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
        self.publish_json(self._topic("robot/status"), {"status": "online", "execution_mode": self.execution_mode}, qos=1, retain=True)

    def _on_disconnect(self, client: mqtt.Client, userdata: Any, disconnect_flags: Any, reason_code: Any, properties: Any) -> None:
        self._ready.clear()

    def _on_message(self, client: mqtt.Client, userdata: Any, message: mqtt.MQTTMessage) -> None:
        try:
            envelope = json.loads(message.payload.decode("utf-8"))
            if message.topic == self._topic("backend/rpc-reply"):
                correlation_id = str(envelope.get("correlationId") or "")
                with self._lock:
                    pending = self._pending.get(correlation_id)
                if pending is not None:
                    pending["reply"] = envelope
                    pending["event"].set()
            elif message.topic == self._topic("backend/command"):
                threading.Thread(target=self._handle_command, args=(envelope,), daemon=True).start()
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as exc:
            logger.warning(
                "Ignoring malformed MQTT payload on topic %s: %s",
                getattr(message, "topic", "<unknown>"),
                exc,
            )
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
            is_expired = self._is_command_expired(envelope)

            if is_expired:
                result: Any = {"status": "error", "message": "Command expired before execution."}
            elif self._command_handler is None:
                result = {"status": "error", "message": "No robot command handler is configured."}
            else:
                payload = envelope.get("payload")
                if envelope.get("command") and isinstance(payload, dict) and "command" not in payload:
                    payload = {**payload, "command": envelope.get("command")}
                result = self._command_handler(payload)
            succeeded = isinstance(result, dict) and str(result.get("status", "")).lower() in {"ok", "accepted"}
            reply = {
                "messageId": uuid.uuid4().hex,
                "correlationId": correlation_id,
                "execution_mode": self.execution_mode,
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
                "execution_mode": self.execution_mode,
                "operation": envelope.get("operation", "command"),
                "sentAtUtc": datetime.now(timezone.utc).isoformat(),
                "success": False,
                "error": str(exc),
            })
        finally:
            with self._lock:
                self._inflight_commands.discard(correlation_id)

    @staticmethod
    def _is_command_expired(envelope: Dict[str, Any]) -> bool:
        now = datetime.now(timezone.utc)
        expires = envelope.get("expiresAtUtc")
        if expires:
            try:
                return datetime.fromisoformat(str(expires).replace("Z", "+00:00")) < now
            except ValueError:
                pass

        ttl_seconds = envelope.get("ttl_seconds")
        if ttl_seconds is not None:
            try:
                ttl = float(ttl_seconds)
            except (TypeError, ValueError):
                return False
            if ttl <= 0:
                return True
            sent_at = envelope.get("sentAtUtc")
            if sent_at:
                try:
                    sent_dt = datetime.fromisoformat(str(sent_at).replace("Z", "+00:00"))
                    return sent_dt + timedelta(seconds=ttl) < now
                except ValueError:
                    return False
        return False

    def _publish_command_reply(self, reply: Dict[str, Any]) -> None:
        try:
            self.publish_json(self._topic("robot/command-reply"), reply, qos=1)
        except RobotMqttError:
            pass

    def _envelope(self, operation: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "messageId": uuid.uuid4().hex,
            "robot_id": self.robot_id,
            "operation": operation,
            "sentAtUtc": datetime.now(timezone.utc).isoformat(),
            "payload": payload,
        }

    def _status_payload(self, status: str) -> str:
        return json.dumps(
            {"status": status},
            separators=(",", ":"),
            ensure_ascii=False,
        )

    def _topic(self, suffix: str) -> str:
        return f"{self.ROOT}/robots/{self.robot_id}/{suffix}"

    @staticmethod
    def _bool_env(name: str, default: Any) -> bool:
        value = os.getenv(name)
        if value is None:
            return bool(default)
        return value.strip().lower() in {"1", "true", "yes", "on"}
