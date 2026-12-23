from __future__ import annotations

import base64
import io
import json
from types import SimpleNamespace

from core.context import RobotContext
from core.workflow_engine import WorkflowEngine
from steps.camera import CaptureImageStep
from steps.move import MoveStep
from steps.process_data import ProcessDataStep
from steps.scan import ScanStep


class _FakeHttpResponse:
    def __init__(self, payload: dict):
        self._raw = json.dumps(payload).encode("utf-8")

    def read(self) -> bytes:
        return self._raw

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return False


def test_move_step_passes_max_speed_and_validates_positive_float():
    captured_goals = []
    step = MoveStep({"target": {"x": 1.0, "y": 2.0, "theta": 0.0, "endpoint_id": "ep-1"}, "max_speed": 0.35})
    step.navigation.navigate = lambda goal: (
        captured_goals.append(goal)
        or {"move_status": "COMPLETED", "final_pose": {"x": 1.0, "y": 2.0, "theta": 0.0}, "nav2_result_code": "SUCCEEDED", "duration_ms": 10}
    )
    res = step.execute(RobotContext())
    assert res["status"] == "ok"
    assert res["max_speed"] == 0.35
    assert captured_goals[0]["max_speed"] == 0.35

    bad = MoveStep({"target": {"x": 1.0, "y": 2.0}, "max_speed": -0.2})
    bad_res = bad.execute(RobotContext())
    assert bad_res["status"] == "error"
    assert "max_speed" in bad_res["message"]


def test_workflow_engine_does_not_expand_inventory_and_sets_last_error(monkeypatch):
    engine = WorkflowEngine({}, SimpleNamespace(
        navigation_zone_blocking_action=lambda *_a, **_kw: None,
        device_identity=SimpleNamespace(robot_id="robot-1", mqtt_secret="secret-1"),
    ))
    assert not hasattr(WorkflowEngine, "_expand_inventory_workflow")

    posted = []

    def fake_urlopen(req, timeout=10):
        posted.append((req.full_url, dict(req.header_items()), json.loads(req.data.decode("utf-8"))))
        return _FakeHttpResponse({"actionStatus": "SUCCEEDED", "data": {"recorded": True}})

    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen)

    steps = [
        {
            "id": "s1",
            "type": "MOVE",
            "name": "MOVE_TO_SHELF",
            "params": {"target": {"x": 999, "y": 999}},
            "output_mapping": {},
            "policy": {},
            "transitions": {"on_success": "s2", "on_error": "s_fail", "on_timeout": "s_fail"},
        },
        {
            "id": "s_fail",
            "type": "PROCESS_DATA",
            "name": "RECORD_SHELF_FAILURE",
            "params": {
                "action": "RECORD_SHELF_FAILURE",
                "backend_base_url": "http://be.local",
                "payload": {"shelf_id": "sh-1", "reason": "${last_error}"},
            },
            "output_mapping": {},
            "policy": {},
            "transitions": {"on_success": "s2", "on_error": "s2"},
        },
        {
            "id": "s2",
            "type": "END",
            "name": "FINISH",
            "params": {"workflow_status": "SUCCEEDED"},
            "output_mapping": {},
            "policy": {},
            "transitions": {},
        },
    ]

    monkeypatch.setattr(
        "hardware.navigation.NavigationController.navigate",
        lambda self, goal: {"move_status": "FAILED", "nav2_result_code": "ABORTED", "message": "Path blocked"},
    )
    engine.context.set("job_id", "job-123")
    res = engine.run_steps(steps, fail_fast=False, job_id=None)
    assert res["completed_count"] == 3, res
    assert len(posted) == 1
    url, headers, body = posted[0]
    assert url == "http://be.local/api/workflow-data/inventory/actions"
    assert headers["X-robot-id"] == "robot-1"
    assert headers["X-robot-secret"] == "secret-1"
    assert body["action"] == "RECORD_SHELF_FAILURE"
    assert body["payload"]["reason"] == "Path blocked"


def test_scan_step_remote_vision_uses_robot_auth_and_expected_levels(monkeypatch):
    requests_seen = []

    def fake_imx(device, cmd, timeout_sec=None):
        assert cmd["command"] == "capture"
        return {"status": "ok", "image_base64": base64.b64encode(b"fakejpeg").decode("ascii"), "sequence": 7}

    def fake_urlopen(req, timeout=10):
        requests_seen.append((req.full_url, dict(req.header_items()), json.loads(req.data.decode("utf-8"))))
        return _FakeHttpResponse({
            "status": "ok",
            "tiers": {"expected_levels": 3, "detected_levels": 3, "coverage_complete": True},
            "books": [
                {"qr_code": "BK-001", "level_number": 1, "is_tilted": False, "status": "OK"},
                {"qr_code": None, "level_number": 3, "is_tilted": True, "status": "MISSING_QR"},
            ],
        })

    monkeypatch.setattr("hardware.imx500_client.send_imx500_command", fake_imx)
    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen)

    ctx = RobotContext()
    ctx.set("selected_shelf", {
        "shelf_id": "sh-1",
        "shelf_code": "A1",
        "expected_levels": 3,
        "start_endpoint": {"endpoint_id": "ep-s", "x": 0.0, "y": 0.0, "theta": 0.0},
        "end_endpoint": {"endpoint_id": "ep-s", "x": 0.0, "y": 0.0, "theta": 0.0},
    })

    step = ScanStep({
        "sensor": "qr_code",
        "sweep_shelf": True,
        "vision_mode": "remote",
        "backend_base_url": "http://be.local",
        "threshold": 0.55,
        "_device_identity": SimpleNamespace(robot_id="robot-9", mqtt_secret="sec-9"),
    })
    res = step.execute(ctx)
    assert res["status"] == "scanned", res
    assert res["scanned_items"] == [{"qr_code": "BK-001", "level_number": 1, "is_tilted": False}]
    assert ctx.get("missing_qr_books") == [{"level_number": 3, "is_tilted": True, "segment": 1}]
    assert "tilt_angle_deg" not in str(res)

    url, headers, body = requests_seen[0]
    assert url == "http://be.local/api/workflow-data/inventory/inspect-frame"
    assert headers["X-robot-id"] == "robot-9"
    assert headers["X-robot-secret"] == "sec-9"
    assert body["expected_levels"] == 3
    assert body["threshold"] == 0.55
    assert body["include_missing_qr"] is True


def test_capture_image_step_sends_sequence_and_robot_auth(monkeypatch, tmp_path):
    posted = []

    def fake_urlopen(req, timeout=10):
        if req.data is None:
            class _JpegResp:
                def read(self):
                    return b"\xff\xd8\xff\xe0jpeg"
                def __enter__(self):
                    return self
                def __exit__(self, *_a):
                    return False
            return _JpegResp()
        posted.append((req.full_url, dict(req.header_items()), json.loads(req.data.decode("utf-8"))))
        return _FakeHttpResponse({"uploadStatus": "UPLOADED", "objectKey": "patrol/2026-12-23/job-1/02-gate_ev.jpg"})

    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen)

    ctx = RobotContext()
    ctx.set("job_id", "job-1")
    ctx.set("backend_base_url", "http://be.local")
    ctx.set("current_pose", {"x": 1.2, "y": 3.4, "theta": 0.5})

    step = CaptureImageStep({
        "output_dir": str(tmp_path),
        "image_base64": base64.b64encode(b"\xff\xd8\xff\xe0jpeg").decode("ascii"),
        "sequence": 2,
        "endpoint_id": "ep-gate",
        "endpoint_name": "Main Gate",
        "_device_identity": SimpleNamespace(robot_id="robot-2", mqtt_secret="sec-2"),
    })
    res = step.execute(ctx)
    assert res["status"] == "captured"
    assert res["upload_status"] == "UPLOADED"
    url, headers, body = posted[0]
    assert url == "http://be.local/api/workflow-data/patrol/evidence"
    assert headers["X-robot-id"] == "robot-2"
    assert headers["X-robot-secret"] == "sec-2"
    assert body["sequence"] == 2
    assert body["endpointId"] == "ep-gate"
    assert body["endpointName"] == "Main Gate"
    assert body["notifyLibrarian"] is False


def test_process_data_record_patrol_failure_uses_robot_auth(monkeypatch):
    posted = []

    def fake_urlopen(req, timeout=10):
        posted.append((req.full_url, dict(req.header_items()), json.loads(req.data.decode("utf-8"))))
        return _FakeHttpResponse({"actionStatus": "SUCCEEDED", "data": {"recorded": True}})

    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen)

    ctx = RobotContext()
    ctx.set("job_id", "job-77")
    ctx.set("last_error", "Nav2 aborted")
    step = ProcessDataStep({
        "action": "RECORD_PATROL_FAILURE",
        "backend_base_url": "http://be.local",
        "payload": {"sequence": 1, "endpoint_id": "ep-1", "endpoint_name": "Zone A", "reason": "${last_error}"},
        "_device_identity": SimpleNamespace(robot_id="robot-7", mqtt_secret="sec-7"),
    })
    res = step.execute(ctx)
    assert res["status"] == "processed"
    url, headers, body = posted[0]
    assert url == "http://be.local/api/workflow-data/patrol/actions"
    assert headers["X-robot-id"] == "robot-7"
    assert headers["X-robot-secret"] == "sec-7"
    assert body["action"] == "RECORD_PATROL_FAILURE"
    assert body["payload"]["reason"] == "Nav2 aborted"
