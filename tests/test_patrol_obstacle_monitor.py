import base64
import math
import threading
import time

from hardware.patrol_obstacle_monitor import PatrolObstacleMonitor
from runtime_gateway import RobotRuntimeGateway
from core.context import RobotContext
from steps.move import MoveStep


def wait_for(predicate, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("condition did not become true")


class FakeGateway:
    def __init__(self):
        self.active = True
        self.fresh = True
        self.stopped = True
        self.queries = []

    def get_patrol_obstacle_state(self, directions, require_command=False):
        self.queries.append(directions)
        return {"active": self.active, "fresh": self.fresh, "stopped": self.stopped,
                "directions": ("front",) if self.active else ()}


def make_monitor(gateway):
    m = PatrolObstacleMonitor(
        scanner_device="", backend_base_url="", job_id="j", runtime_id="real",
        execution_id="e", path_id="p", waypoint={}, runtime_gateway=gateway,
        on_blocked=lambda: True,
    )
    m.BLOCKED_AFTER_SEC = 0.15
    m.POLL_INTERVAL_SEC = 0.01
    return m


def test_persistent_sonar_reports_once_and_waits_for_clear():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = reports.append
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        wait_for(lambda: len(reports) == 1)
        time.sleep(0.2)
        assert len(reports) == 1
        assert m._thread.is_alive(), "must not resume while the obstruction remains"
        assert ("front",) in gateway.queries, "direction must remain latched after cancellation"
        m._stop.set()
        gateway.active = False
        wait_for(lambda: not m._thread.is_alive())
    finally:
        m.abort()
        m.stop()


def test_cleared_before_deadline_waits_without_reporting():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = reports.append
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        gateway.active = False
        m._stop.set()
        time.sleep(0.04)
        assert m._thread.is_alive(), "wait the requested interval before resuming"
        wait_for(lambda: not m._thread.is_alive())
        assert not reports
    finally:
        m.abort()
        m.stop()


def test_invalid_sonar_cannot_report_or_resume_and_cancel_unblocks():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = reports.append
    m.start()
    wait_for(m.interrupted_event.is_set)
    gateway.active, gateway.fresh = False, False
    m._stop.set()
    time.sleep(0.25)
    assert m._thread.is_alive()
    assert not reports
    m.abort()
    m.stop()


def test_wait_starts_only_after_odometry_confirms_stop():
    gateway = FakeGateway()
    gateway.stopped = False
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = reports.append
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        time.sleep(0.22)
        assert not reports
        gateway.stopped = True
        wait_for(lambda: len(reports) == 1)
    finally:
        m.abort()
        m.stop()


def test_persistent_report_captures_image_and_records_obstacle():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    calls = []
    m.scanner.patrol_command = lambda *args, **kwargs: {
        "status": "captured", "image_base64": base64.b64encode(b"jpeg").decode()
    }
    m.uploader.upload_and_record = lambda **kwargs: calls.append(kwargs) or {"upload_status": "UPLOADED"}
    m._record_obstruction("evidence-1")
    assert calls[0]["image"] == b"jpeg"
    assert calls[0]["category"] == "OBSTACLE"
    assert calls[0]["evidence_id"] == "evidence-1"
    assert calls[0]["notify_librarian"] is True


def test_report_retry_reuses_same_capture_and_evidence(monkeypatch):
    m = make_monitor(FakeGateway())
    captures, uploads = [], []
    m.scanner.patrol_command = lambda *args, **kwargs: captures.append(True) or {
        "status": "captured", "image_base64": base64.b64encode(b"first-frame").decode()
    }

    def upload(**kwargs):
        uploads.append(kwargs)
        if len(uploads) == 1:
            raise OSError("backend offline")
        return {"upload_status": "UPLOADED"}

    m.uploader.upload_and_record = upload
    monkeypatch.setattr("hardware.patrol_obstacle_monitor.time.sleep", lambda _: None)
    m._record_obstruction("same-evidence")
    assert len(captures) == 1 and len(uploads) == 2
    assert all(item["image"] == b"first-frame" and item["evidence_id"] == "same-evidence"
               for item in uploads)


def test_persistent_obstacle_resumes_only_after_checked_detour_even_if_upload_slow():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    release_upload = threading.Event()
    checks = []

    def report(_evidence_id):
        m._capture_complete.set()
        release_upload.wait(2)

    def detour(directions):
        checks.append(directions)
        return True

    m._record_obstruction = report
    m.on_detour = detour
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        m._stop.set()
        wait_for(m.detour_event.is_set)
        m.stop()
        assert gateway.active and checks == [("front",)]
        assert not release_upload.is_set(), "slow upload must not block the checked detour"
    finally:
        release_upload.set()
        m.abort()
        m.stop()


def test_no_detour_keeps_patrol_stopped():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    m._record_obstruction = lambda _eid: m._capture_complete.set()
    checked = []
    m.on_detour = lambda directions: checked.append(directions) or False
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        m._stop.set()
        wait_for(lambda: bool(checked))
        assert m._thread.is_alive() and not m.detour_event.is_set()
    finally:
        m.abort()
        m.stop()


def test_directional_ranges_use_latched_direction_and_reject_invalid():
    gateway = RobotRuntimeGateway({})
    now = time.monotonic()
    gateway._patrol_command = (0.1, 0.0, 0.0)
    gateway._patrol_command_at = now
    gateway._last_odom_monotonic = now
    gateway._patrol_range_samples = {
        "front": (0.3, 0.02, now), "rear": (0.1, 0.02, now),
        "left": (0.5, 0.02, now), "right": (0.5, 0.02, now),
    }
    state = gateway.get_patrol_obstacle_state()
    assert state["directions"] == ("front",) and state["active"]
    gateway._patrol_command_at = None
    assert gateway.get_patrol_obstacle_state(("front",))["active"]
    gateway._patrol_range_samples["front"] = (math.nan, 0.02, time.monotonic())
    assert not gateway.get_patrol_obstacle_state(("front",))["fresh"]


def test_patrol_does_not_resubmit_goal_while_sonar_is_blocked(monkeypatch):
    gateway = FakeGateway()
    gateway.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    context = RobotContext()
    context.set("current_pose", {"x": 0.0, "y": 0.0})
    context.set("runtime_id", "real")
    step = MoveStep({"target": {"x": 1.0, "y": 0.0}, "speed_mode": "PATROL",
                     "obstacle_policy": "WAIT_RESUME", "_runtime_gateway": gateway})
    cancelled = threading.Event()
    calls = []
    reports = []

    class Navigation:
        def stop(self):
            cancelled.set()
            return True

        def navigate(self, goal):
            calls.append(goal)
            if len(calls) == 1:
                assert cancelled.wait(2)
                return {"move_status": "FAILED", "nav2_result_code": "CANCELED"}
            return {"move_status": "COMPLETED", "nav2_result_code": "SUCCEEDED"}

    step.navigation = Navigation()
    monkeypatch.setattr(PatrolObstacleMonitor, "BLOCKED_AFTER_SEC", 0.15)
    monkeypatch.setattr(PatrolObstacleMonitor, "POLL_INTERVAL_SEC", 0.01)
    monkeypatch.setattr(PatrolObstacleMonitor, "_record_obstruction", lambda self, eid: reports.append(eid))
    results = []
    worker = threading.Thread(target=lambda: results.append(step.execute(context)))
    worker.start()
    try:
        wait_for(lambda: len(reports) == 1)
        assert len(calls) == 1, "goal must not be resubmitted while obstacle remains"
        gateway.active = False
        worker.join(2)
        assert not worker.is_alive()
        assert len(calls) == 2
        assert results[0]["move_status"] == "COMPLETED"
    finally:
        if worker.is_alive():
            step.stop()
            worker.join(2)


def test_patrol_executes_exact_checked_detour(monkeypatch):
    class DetourGateway(FakeGateway):
        pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}

        def get_patrol_obstacle_state(self, directions, require_command=False):
            if require_command and directions is None:
                return {"active": False, "fresh": True, "directions": (), "stopped": True}
            return super().get_patrol_obstacle_state(directions)

        def find_patrol_detour(self, target, directions):
            assert directions == ("front",)
            return checked_path

        def reset_patrol_command(self):
            pass

    gateway = DetourGateway()
    checked_path = object()
    context = RobotContext()
    context.set("current_pose", {"x": 0.0, "y": 0.0})
    context.set("runtime_id", "real")
    step = MoveStep({"target": {"x": 1.0, "y": 0.0}, "speed_mode": "PATROL",
                     "obstacle_policy": "WAIT_RESUME", "_runtime_gateway": gateway})
    cancelled = threading.Event()
    calls = []

    class Navigation:
        def stop(self):
            cancelled.set()
            return True

        def navigate(self, goal):
            calls.append("navigate")
            assert cancelled.wait(2)
            return {"move_status": "FAILED", "nav2_result_code": "CANCELED"}

        def follow_checked_path(self, path, goal):
            assert path is checked_path
            calls.append("follow_checked_path")
            return {"move_status": "COMPLETED", "nav2_result_code": "SUCCEEDED"}

    step.navigation = Navigation()
    monkeypatch.setattr(PatrolObstacleMonitor, "BLOCKED_AFTER_SEC", 0.15)
    monkeypatch.setattr(PatrolObstacleMonitor, "POLL_INTERVAL_SEC", 0.01)
    monkeypatch.setattr(PatrolObstacleMonitor, "_record_obstruction", lambda self, eid: self._capture_complete.set())
    result = step.execute(context)
    assert result["move_status"] == "COMPLETED"
    assert calls == ["navigate", "follow_checked_path"]
