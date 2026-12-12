from __future__ import annotations

import json
import os
import time
from pathlib import Path

from core.workflow_engine import WorkflowEngine
from core.mqtt_transport import RobotMqttTransport
from runtime_gateway import RobotRuntimeGateway

ROOT = Path(__file__).resolve().parent
CONFIG_PATH = ROOT / "config" / "settings.json"


def load_settings() -> dict:
    with CONFIG_PATH.open("r", encoding="utf-8") as file:
        return json.load(file)


def main() -> None:
    settings = load_settings()

    execution_mode = str(os.getenv("LIBOT_EXECUTION_MODE") or settings.get("runtime", {}).get("id", "real")).lower()
    mqtt_transport = RobotMqttTransport(settings, execution_mode)

    runtime_gateway = RobotRuntimeGateway(settings, mqtt_transport=mqtt_transport)
    workflow = WorkflowEngine(settings, runtime_gateway, mqtt_transport=mqtt_transport)

    def handle_request(payload: object) -> object:
        runtime_response = runtime_gateway.handle_request(payload)
        return runtime_response if runtime_response is not None else workflow.handle_request(payload)

    mqtt_transport.set_command_handler(handle_request)

    workflow.load_default_workflow()
    try:
        mqtt_transport.start()
        runtime_gateway.start()
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        runtime_gateway.stop()
        mqtt_transport.stop()


if __name__ == "__main__":
    main()
