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

    def get_patrol_obstacle_state(self, directions):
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


def test_persistent_sonar_reports_once_then_allows_replanning():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = lambda eid, state: reports.append(eid)
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        wait_for(lambda: len(reports) == 1)
        wait_for(lambda: not m._thread.is_alive())
        assert len(reports) == 1
        assert ("front",) in gateway.queries
    finally:
        m.abort()
        m.stop()


def test_cleared_before_deadline_is_still_reported():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = lambda eid, state: reports.append(eid)
    m.start()
    try:
        wait_for(m.interrupted_event.is_set)
        gateway.active = False
        m._stop.set()
        time.sleep(0.04)
        assert m._thread.is_alive(), "wait the requested interval before resuming"
        wait_for(lambda: not m._thread.is_alive())
        assert len(reports) == 1
    finally:
        m.abort()
        m.stop()


def test_invalid_sonar_cannot_report_or_resume_and_cancel_unblocks():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = lambda eid, state: reports.append(eid)
    m.start()
    wait_for(m.interrupted_event.is_set)
    gateway.active, gateway.fresh = False, False
    m._stop.set()
    time.sleep(0.25)
    assert m._thread.is_alive()
    assert len(reports) == 1
    m.abort()
    m.stop()


def test_wait_starts_only_after_odometry_confirms_stop():
    gateway = FakeGateway()
    gateway.stopped = False
    m = make_monitor(gateway)
    reports = []
    m._record_obstruction = lambda eid, state: reports.append(eid)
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


def test_patrol_replans_once_while_sonar_is_blocked(monkeypatch):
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
    monkeypatch.setattr(PatrolObstacleMonitor, "_record_obstruction", lambda self, eid, state: reports.append(eid))
    results = []
    worker = threading.Thread(target=lambda: results.append(step.execute(context)))
    worker.start()
    try:
        wait_for(lambda: len(reports) == 1)
        worker.join(2)
        assert not worker.is_alive()
        assert len(calls) == 2
        assert results[0]["move_status"] == "COMPLETED"
    finally:
        if worker.is_alive():
            step.stop()
            worker.join(2)


def test_lidar_front_detects_obstacle_and_rejects_stale_scan():
    gateway = RobotRuntimeGateway({})
    now = time.monotonic()
    gateway._patrol_command = (0.1, 0.0, 0.0)
    gateway._patrol_command_at = now
    gateway._patrol_lidar_samples = {"front": (0.3, now)}
    state = gateway.get_patrol_obstacle_state()
    assert state["confirmed"] and state["sources"] == ["LiDAR"]
    gateway._patrol_lidar_samples = {"front": (0.3, now - 2)}
    state = gateway.get_patrol_obstacle_state()
    assert not state["confirmed"] and not state["fresh"]


def test_front_detection_is_recorded_with_image_and_classification():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    calls = []
    m.scanner.patrol_command = lambda *args, **kwargs: {
        "status": "captured", "width": 1280, "image_base64": base64.b64encode(b"jpeg").decode(),
        "detections": [{"label": "chair", "confidence": 0.92, "box": [400, 100, 400, 400]}],
    }
    m.uploader.upload_and_record = lambda **kwargs: calls.append(kwargs) or {"upload_status": "UPLOADED"}
    m._record_obstruction("id", {"directions": ("front",), "sources": ["LiDAR"]})
    assert calls[0]["object_label"] == "chair" and calls[0]["confidence"] == 0.92
    m._record_obstruction("id-2", {"directions": ("rear",)})
    assert calls[1]["object_label"] is None


def test_camera_failure_still_records_unknown_obstacle():
    m = make_monitor(FakeGateway())
    calls = []
    m.scanner.patrol_command = lambda *args, **kwargs: {"status": "error"}
    m.uploader.upload_and_record = lambda **kwargs: calls.append(kwargs) or {"upload_status": "FAILED"}
    m._record_obstruction("id", {"directions": ("front",), "sources": ["HC-SR04"]})
    assert calls[0]["image"] is None and calls[0]["object_label"] is None
    assert calls[0]["classification_error"] and m.last_error


def test_scan_sectors_use_valid_returns_and_infinity_as_clear():
    from types import SimpleNamespace
    gateway = RobotRuntimeGateway({})
    scan = SimpleNamespace(ranges=[float("inf"), 0.3, float("nan"), 2.0],
                           angle_min=-math.pi / 2, angle_increment=math.pi / 2,
                           range_min=0.12, range_max=10.0, header=None)
    gateway._on_scan(scan)
    assert gateway._patrol_lidar_samples["front"][0] == 0.3
    assert gateway._patrol_lidar_samples["right"][0] == 10.0
    assert "left" not in gateway._patrol_lidar_samples


def test_incident_latch_rearms_after_clear():
    gateway = FakeGateway()
    m = make_monitor(gateway)
    m.incident_latch["directions"] = ("front",)
    reports = []
    m._record_obstruction = lambda eid, state: reports.append(eid)
    m.start()
    try:
        time.sleep(0.05)
        assert not m.interrupted_event.is_set()
        gateway.active = False
        wait_for(lambda: not m.incident_latch)
        gateway.active = True
        wait_for(lambda: len(reports) == 1)
    finally:
        m.abort()
        m.stop()
