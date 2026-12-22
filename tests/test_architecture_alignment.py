from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

from core.context import RobotContext
from core.mqtt_transport import RobotMqttTransport
from core.workflow_engine import WorkflowEngine
from runtime_gateway import RobotRuntimeGateway
from steps.notify import NotifyStep


def test_command_ttl_expiration_checks_sent_at_utc():
    now = datetime.now(timezone.utc)
    fresh = {
        "sentAtUtc": (now - timedelta(seconds=1)).isoformat(),
        "ttl_seconds": 30,
    }
    stale = {
        "sentAtUtc": (now - timedelta(seconds=10)).isoformat(),
        "ttl_seconds": 1,
    }
    zero_ttl = {"ttl_seconds": 0}
    expired_at = {"expiresAtUtc": (now - timedelta(seconds=1)).isoformat()}

    assert RobotMqttTransport._is_command_expired(fresh) is False
    assert RobotMqttTransport._is_command_expired(stale) is True
    assert RobotMqttTransport._is_command_expired(zero_ttl) is True
    assert RobotMqttTransport._is_command_expired(expired_at) is True


def test_notify_skips_speaker_tts_when_capability_disabled():
    step = NotifyStep({
        "channel": "SPEAKER_TTS",
        "content": "Hello",
        "_capabilities": {"has_speaker": False},
    })
    result = step.execute(RobotContext())

    assert result["status"] == "notified"
    assert result["delivery"] == "skipped"


def test_preflight_requires_localized_state():
    gateway = SimpleNamespace(
        _node=object(),
        error=None,
        localization_state="UNLOCALIZED",
        navigation_ready=lambda timeout_sec=2.0: True,
        capabilities={"has_camera": False, "has_speaker": False},
    )
    engine = WorkflowEngine({}, gateway)
    result = engine._preflight(require_hardware=False)

    assert result["status"] == "error"
    assert result["code"] == "PREFLIGHT_FAILED"
    assert "LOCALIZED" in result["message"]


def test_preflight_respects_disabled_capabilities():
    gateway = SimpleNamespace(
        _node=object(),
        error=None,
        localization_state="LOCALIZED",
        navigation_ready=lambda timeout_sec=2.0: True,
        capabilities={"has_camera": False, "has_speaker": False},
    )
    engine = WorkflowEngine({}, gateway)
    result = engine._preflight(require_hardware=True, require_robot_ui=False)

    assert result["status"] == "ok"
    assert result["checks"]["scanner"] == "disabled_by_capability"
    assert result["checks"]["speaker"] == "disabled_by_capability"


def test_stop_navigation_for_mapping_clears_active_map_and_nav_state():
    class DummyProcess:
        def poll(self):
            return None

    gateway = RobotRuntimeGateway({})
    gateway._navigation_process = DummyProcess()
    gateway._active_map_id = "map-1"
    gateway._navigation_map_id = "map-1"
    gateway._navigation_map_path = "/tmp/map.yaml"
    gateway.localization_state = "LOCALIZED"
    gateway.navigation_ready_state = True
    gateway.navigation_mode_state = "READY"
    terminated = []
    gateway._terminate_process = lambda proc: terminated.append(proc)

    gateway._stop_navigation_for_mapping()

    assert len(terminated) == 1
    assert gateway._navigation_process is None
    assert gateway._active_map_id is None
    assert gateway._navigation_map_id is None
    assert gateway._navigation_map_path is None
    assert gateway.localization_state == "UNLOCALIZED"
    assert gateway.navigation_ready_state is False
    assert gateway.navigation_mode_state == "STOPPED"
