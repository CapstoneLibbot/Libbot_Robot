import json
import threading
import unittest
from types import SimpleNamespace

from core.device_config import DeviceIdentity
from core.mqtt_transport import RobotMqttTransport


class MqttTransportIdentityTests(unittest.TestCase):
    def _identity(self, robot_id: str = "3fa85f64-5717-4562-b3fc-2c963f66afa6") -> DeviceIdentity:
        return DeviceIdentity(
            robot_id=robot_id,
            serial_number="LIBBOT-M1-0001",
            mqtt_secret="secret",
            broker_host="127.0.0.1",
            broker_port=1883,
            broker_use_tls=False,
            api_base_url="http://127.0.0.1:5205",
        )

    def test_requires_device_identity(self):
        with self.assertRaises(ValueError):
            RobotMqttTransport({"mqtt": {"use_tls": False}})

    def test_uses_robot_id_topic_namespace_and_correlates_replies(self):
        transport = RobotMqttTransport({"mqtt": {"use_tls": False}}, device_identity=self._identity())
        self.assertEqual(
            transport._topic("robot/telemetry"),
            "libot/v1/robots/3fa85f64-5717-4562-b3fc-2c963f66afa6/robot/telemetry",
        )
        self.assertEqual(json.loads(transport._status_payload("online")), {"status": "online"})

        event = threading.Event()
        transport._pending["request"] = {"event": event}
        topic = transport._topic("backend/rpc-reply")
        message = SimpleNamespace(
            topic=topic,
            payload=json.dumps({"correlationId": "request", "success": True}).encode(),
        )
        transport._on_message(None, None, message)
        self.assertTrue(event.is_set())


if __name__ == "__main__":
    unittest.main()
