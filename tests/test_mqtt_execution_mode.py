import json
import threading
from types import SimpleNamespace

import pytest

pytest.importorskip("paho.mqtt.client")
from core.mqtt_transport import RobotMqttTransport


def test_mqtt_uses_execution_mode_for_messages_and_rejects_wrong_mode():
    transport = RobotMqttTransport({"mqtt": {"use_tls": False}}, "sim")
    assert transport._envelope("test", {})["execution_mode"] == "sim"
    assert json.loads(transport._status_payload("online"))["execution_mode"] == "sim"

    event = threading.Event()
    transport._pending["request"] = {"event": event}
    topic = transport._topic("backend/rpc-reply")
    def deliver(mode):
        message = SimpleNamespace(topic=topic, payload=json.dumps({
            "execution_mode": mode, "correlationId": "request", "success": True,
        }).encode())
        transport._on_message(None, None, message)

    deliver("real")
    assert not event.is_set()
    deliver("sim")
    assert event.is_set()
    assert transport._pending["request"]["reply"]["execution_mode"] == "sim"

    replies = []
    transport._command_handler = lambda _: {"status": "ok"}
    transport._publish_command_reply = replies.append
    transport._handle_command({"correlationId": "command", "payload": {}})
    assert replies[0]["execution_mode"] == "sim"
