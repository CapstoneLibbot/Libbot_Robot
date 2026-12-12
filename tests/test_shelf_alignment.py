import math
import json
import sys
import threading
import types
from pathlib import Path
from collections import deque

import pytest

from core.context import RobotContext
from hardware.shelf_motion import ShelfMotionController, shift_scan_path, _consistent_shelf_window
from steps.move import MoveStep


def test_shifted_path_preserves_endpoint_metadata_and_database_values():
    start = {"endpoint_id": "a", "x": 0.0, "y": 1.0, "theta": 0.0}
    end = {"endpoint_id": "b", "x": 0.0, "y": 2.0, "theta": 0.0}
    context = RobotContext()
    context.set("inventory_scan_start", start)
    context.set("inventory_scan_end", end)
    shift_scan_path(context, 0.1, -0.02)
    assert context.get("inventory_scan_start") == {**start, "x": 0.1, "y": 1.0}
    assert context.get("inventory_scan_end") == {**end, "x": 0.1, "y": 2.0}
    assert start["x"] == end["x"] == 0.0


def test_recorded_foreign_shelf_high_outliers_do_not_reset_every_window():
    faces = json.loads((Path(__file__).parent / "fixtures" / "foreign_shelf_face_samples.json").read_text())
    window = deque(maxlen=9)
    clusters = []
    for face in faces:
        window.append(face)
        cluster = _consistent_shelf_window(window)
        if cluster:
            clusters.append(cluster)
    assert clusters
    assert all(max(face["clearance_m"] for face in cluster) < 0.40 for cluster in clusters)


def test_consistent_window_rejects_unexplained_nearer_return():
    faces = [{"clearance_m": 0.44, "normal_y": 0.0} for _ in range(8)]
    faces.append({"clearance_m": 0.32, "normal_y": 0.0})
    assert _consistent_shelf_window(faces) == []


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("offset", [-0.04, 0.04])
def test_scan_motion_reduces_drift_without_exceeding_limit(monkeypatch, direction, offset):
    import hardware.shelf_motion as module

    clock = VirtualClock()
    monkeypatch.setattr(module, "time", clock)
    state = types.SimpleNamespace(x=offset, y=0.0, vx=0.0, vy=0.0, max_x=abs(offset), commands=[])

    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0, y=0.0)
            self.angular = types.SimpleNamespace(z=0.0)

    class Publisher:
        def publish(self, msg):
            state.vx, state.vy = msg.linear.x, msg.linear.y
            state.commands.append((state.vx, state.vy))

    class Future:
        def done(self): return True
        def result(self): return types.SimpleNamespace(current_state=types.SimpleNamespace(label="active"))

    class Node:
        def create_publisher(self, *args): return Publisher()
        def create_client(self, *args):
            return types.SimpleNamespace(wait_for_service=lambda **_: True, call_async=lambda _: Future())
        def destroy_node(self): pass

    class Buffer:
        def lookup_transform(self, *_):
            stamp = types.SimpleNamespace(sec=int(clock.now), nanosec=int((clock.now % 1) * 1e9))
            pose = types.SimpleNamespace(translation=types.SimpleNamespace(x=state.x, y=state.y),
                                         rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
            return types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp), transform=pose)

    def spin_once(_, timeout_sec):
        clock.now += timeout_sec
        # Simulate a sideways tracking bias whenever the robot is traversing.
        state.x += (state.vx + (0.012 if state.vy else 0.0)) * timeout_sec
        state.y += state.vy * timeout_sec
        state.max_x = max(state.max_x, abs(state.x))

    ros = types.ModuleType("rclpy")
    ros.create_node, ros.spin_once = lambda *_: Node(), spin_once
    ros_time = types.ModuleType("rclpy.time")
    ros_time.Time = type("Time", (), {})
    geometry = types.ModuleType("geometry_msgs.msg")
    geometry.Twist = Twist
    lifecycle = types.ModuleType("lifecycle_msgs.srv")
    lifecycle.GetState = type("GetState", (), {"Request": type("Request", (), {})})
    for name, value in (("rclpy", ros), ("rclpy.time", ros_time), ("geometry_msgs", types.ModuleType("geometry_msgs")),
                        ("geometry_msgs.msg", geometry), ("lifecycle_msgs", types.ModuleType("lifecycle_msgs")),
                        ("lifecycle_msgs.srv", lifecycle)):
        monkeypatch.setitem(sys.modules, name, value)

    class Gateway:
        localization_state = "LOCALIZED"
        _tf_buffer = Buffer()
        _node = types.SimpleNamespace(get_clock=lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=int(clock.now * 1e9))))
        @property
        def _last_scan_monotonic(self): return clock.now
        def navigation_zone_blocking_action(self, *_): return None

    controller = ShelfMotionController(Gateway(), {"speed_mps": 0.12, "segment_timeout_sec": 20})
    checks = []
    monkeypatch.setattr(controller, "_correct_scan_clearance", lambda *_: checks.append(True) and False)
    ctx = RobotContext()
    ctx.update_variables({"_inventory_alignment_active": True,
                          "inventory_scan_start": {"x": 0.0, "y": 0.0},
                          "inventory_scan_end": {"x": 0.0, "y": direction * 0.5}})
    controller.move_to({"x": 0.0, "y": direction * 0.5, "theta": 0.0}, ctx)
    assert checks and any(abs(vx) > 0 for vx, _ in state.commands)
    assert abs(state.x) < abs(offset)
    assert state.max_x < 0.08
    assert state.vx == state.vy == 0.0


class VirtualClock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class World:
    def __init__(self, gap):
        self.gap = gap
        self.x = 0.0
        self.sequence = 0
        self.velocity = 0.0
        self.max_command = 0.0
        self.stopped = False
        self._lock = threading.RLock()
        self._last_odom_monotonic = 100.0
        self.twist = {"linearX": 0.0, "linearY": 0.0, "angularZ": 0.0}
        self.localization_state = "LOCALIZED"

    def navigation_zone_blocking_action(self, *_):
        return None

    def _publish_stop(self):
        self.velocity = 0.0
        self.stopped = True


def setup_virtual_ros(monkeypatch, gap, scan_every=1):
    import hardware.shelf_motion as module
    clock, world = VirtualClock(), World(gap)
    monkeypatch.setattr(module, "time", clock)

    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0, y=0.0)
            self.angular = types.SimpleNamespace(z=0.0)

    class Publisher:
        def publish(self, message):
            world.velocity = message.linear.x
            world.max_command = max(world.max_command, abs(world.velocity))
            if not world.velocity:
                world.stopped = True

    class Future:
        def done(self): return True
        def result(self): return types.SimpleNamespace(current_state=types.SimpleNamespace(label="active"))

    class Client:
        def wait_for_service(self, timeout_sec): return True
        def call_async(self, request): return Future()

    class Node:
        def create_publisher(self, *args): return Publisher()
        def create_client(self, *args): return Client()
        def destroy_node(self): pass

    spin_count = 0
    def spin_once(node, timeout_sec):
        nonlocal spin_count
        clock.now += timeout_sec
        world.x += world.velocity * timeout_sec
        world.gap -= world.velocity * timeout_sec
        world.twist["linearX"] = world.velocity
        world._last_odom_monotonic = clock.now
        spin_count += 1
        if spin_count % scan_every == 0:
            world.sequence += 1

    rclpy = types.ModuleType("rclpy")
    rclpy.create_node = lambda *_: Node()
    rclpy.spin_once = spin_once
    geometry = types.ModuleType("geometry_msgs")
    geometry_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msg.Twist = Twist
    lifecycle = types.ModuleType("lifecycle_msgs")
    lifecycle_srv = types.ModuleType("lifecycle_msgs.srv")
    lifecycle_srv.GetState = type("GetState", (), {"Request": type("Request", (), {})})
    for name, value in (("rclpy", rclpy), ("geometry_msgs", geometry), ("geometry_msgs.msg", geometry_msg),
                        ("lifecycle_msgs", lifecycle), ("lifecycle_msgs.srv", lifecycle_srv)):
        monkeypatch.setitem(sys.modules, name, value)
    controller = ShelfMotionController(world)
    monkeypatch.setattr(controller, "wait_stopped", lambda _: None)
    monkeypatch.setattr(controller, "_fresh_map_pose", lambda: {"x": world.x, "y": 0.0, "yaw": 0.0})
    monkeypatch.setattr(controller, "_read_shelf_face", lambda *_: (world.sequence, {"clearance_m": world.gap,
                                                                                "normal_x": 1.0, "normal_y": 0.0,
                                                                                "line_distance_m": world.gap + 0.165}))
    return controller, world


@pytest.mark.parametrize("initial", [0.30, 0.40, 0.60])
def test_alignment_reaches_target_and_respects_speed(monkeypatch, initial):
    controller, world = setup_virtual_ros(monkeypatch, initial)
    result = controller.align_to_shelf(RobotContext())
    assert abs(result["clearance_m"] - 0.40) <= 0.03
    assert world.max_command <= 0.05
    assert world.velocity == 0 and world.stopped


def test_alignment_rejects_excessive_travel_and_missing_face(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.75)
    with pytest.raises(RuntimeError, match="travel limit"):
        controller.align_to_shelf(RobotContext())
    assert world.velocity == 0
    controller, world = setup_virtual_ros(monkeypatch, 0.60)
    monkeypatch.setattr(controller, "_read_shelf_face", lambda *_: (_ for _ in ()).throw(RuntimeError("missing face")))
    with pytest.raises(RuntimeError, match="missing face"):
        controller.align_to_shelf(RobotContext())
    assert world.velocity == 0


def test_alignment_waits_for_consistent_face_after_ambiguous_frames(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.40)
    read_face = controller._read_shelf_face
    attempts = []
    def sometimes_ambiguous(*_):
        attempts.append(world.sequence)
        if len(attempts) <= 2:
            raise RuntimeError("Multiple possible shelf faces")
        return read_face()
    monkeypatch.setattr(controller, "_read_shelf_face", sometimes_ambiguous)
    assert controller.align_to_shelf(RobotContext())["clearance_m"] == pytest.approx(0.4)
    assert len(attempts) >= 5 and world.velocity == 0


def test_alignment_keeps_command_between_fresh_scans(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.45, scan_every=4)
    controller.settings["shelf_adjust_timeout_sec"] = 6.0
    result = controller.align_to_shelf(RobotContext())
    assert result["clearance_m"] <= 0.43
    assert world.max_command <= 0.05 and world.velocity == 0


def test_alignment_makes_progress_with_intermittent_far_outliers(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.35)
    controller.settings["shelf_adjust_timeout_sec"] = 15.0
    def noisy_face(*_):
        outlier = world.sequence % 4 == 0
        return world.sequence, {"clearance_m": world.gap + (0.08 if outlier else 0.0),
                                "normal_x": 1.0, "normal_y": -0.05 if outlier else 0.12,
                                "line_distance_m": world.gap + 0.165}
    monkeypatch.setattr(controller, "_read_shelf_face", noisy_face)
    result = controller.align_to_shelf(RobotContext())
    assert abs(result["clearance_m"] - 0.40) <= 0.03
    assert world.x < 0 and world.max_command <= 0.05 and world.velocity == 0


def test_alignment_uses_multiple_samples_at_tolerance_boundary(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.43)
    controller.settings["shelf_adjust_timeout_sec"] = 4.0
    def noisy_face(*_):
        gap = 0.429 if world.sequence % 5 < 3 else 0.431
        return world.sequence, {"clearance_m": gap, "normal_x": 1.0, "normal_y": 0.0,
                                "line_distance_m": gap + 0.165}
    monkeypatch.setattr(controller, "_read_shelf_face", noisy_face)
    result = controller.align_to_shelf(RobotContext())
    assert result["clearance_m"] <= 0.43
    assert world.velocity == 0


def test_alignment_rechecks_if_final_verification_is_ambiguous(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.40)
    read_face = controller._read_shelf_face
    waits, rejected = [], []
    monkeypatch.setattr(controller, "wait_stopped", lambda _: waits.append(True))
    def occasionally_ambiguous(*_):
        if len(waits) == 2 and not rejected:
            rejected.append(True)
            raise RuntimeError("Multiple possible shelf faces")
        return read_face()
    monkeypatch.setattr(controller, "_read_shelf_face", occasionally_ambiguous)
    assert controller.align_to_shelf(RobotContext())["clearance_m"] == pytest.approx(0.40)
    assert rejected and len(waits) >= 3 and world.velocity == 0


def test_alignment_stops_when_ambiguity_persists(monkeypatch):
    controller, world = setup_virtual_ros(monkeypatch, 0.40)
    def ambiguous(*_):
        raise RuntimeError("Multiple possible shelf faces")
    monkeypatch.setattr(controller, "_read_shelf_face", ambiguous)
    with pytest.raises(RuntimeError, match="Multiple possible shelf faces"):
        controller.align_to_shelf(RobotContext())
    assert world.velocity == 0


def test_segment_completion_uses_corrected_temporary_route(monkeypatch):
    context = RobotContext()
    context.update_variables({"inventory_scan_start": {"x": 0.0, "y": 0.0, "theta": 0.0, "endpoint_id": "a"},
                              "inventory_scan_end": {"x": 0.0, "y": 0.3, "theta": 0.0, "endpoint_id": "b"},
                              "inventory_scan_segments": 2, "inventory_scan_index": 0})
    class Gateway:
        def _lookup_map_pose(self): return {"x": 0.1, "y": 0.15, "yaw": 0.0}
    class Motion:
        def move_to(self, target, ctx): assert target["y"] == pytest.approx(0.15)
        def wait_stopped(self, ctx): pass
        def align_and_shift_path(self, ctx):
            shift_scan_path(ctx, 0.1, 0.0)
            return {"clearance_m": 0.4, "shift_x": 0.1, "shift_y": 0.0}
    step = MoveStep({"movement_mode": "MOVE_ALONG_SHELF"})
    step.runtime_gateway = Gateway()
    step.shelf_motion = Motion()
    result = step._move_inventory_segment(context)
    assert result["move_status"] == "COMPLETED" and result["target"]["x"] == pytest.approx(0.1)
    assert context.get("inventory_scan_start")["endpoint_id"] == "a"
    assert context.get("inventory_scan_end")["endpoint_id"] == "b"
    assert context.get("inventory_scan_index") == 1


@pytest.mark.parametrize("converges", [True, False])
def test_final_segment_checks_stopped_position_before_completion(converges):
    context = RobotContext()
    context.update_variables({"inventory_scan_start": {"x": 0.0, "y": 0.0, "theta": 0.0},
                              "inventory_scan_end": {"x": 0.0, "y": 0.3, "theta": 0.0},
                              "inventory_scan_segments": 2, "inventory_scan_index": 1})
    class Gateway:
        pose = {"x": 0.0, "y": 0.15, "yaw": 0.0}
        def _lookup_map_pose(self): return dict(self.pose)
        def _publish_stop(self): pass
    gateway = Gateway()
    class Motion:
        calls = 0
        def move_to(self, target, ctx):
            self.calls += 1
            gateway.pose["y"] = 0.29 if converges and self.calls >= 2 else 0.26
        def wait_stopped(self, ctx): pass
        def align_and_shift_path(self, ctx): return {"clearance_m": 0.4, "shift_x": 0.0, "shift_y": 0.0}
        def stop(self): pass
    step = MoveStep({"movement_mode": "MOVE_ALONG_SHELF"})
    step.runtime_gateway, step.shelf_motion = gateway, Motion()
    result = step._move_inventory_segment(context)
    assert step.shelf_motion.calls == (2 if converges else 3)
    assert result["move_status"] == ("COMPLETED" if converges else "FAILED")
    assert context.get("inventory_scan_index") == (2 if converges else 1)


def test_deviation_stops_then_realigns_and_updates_target(monkeypatch):
    controller = ShelfMotionController(None)
    context = RobotContext()
    context.set("_inventory_alignment_active", True)
    target = {"x": 1.0, "y": 2.0}
    actions = []
    monkeypatch.setattr(controller, "_read_shelf_face", lambda *_: (1, {"clearance_m": 0.50}))
    monkeypatch.setattr(controller, "_check_shelf_reference", lambda *_: None)
    monkeypatch.setattr(controller, "wait_stopped", lambda _: actions.append("stationary"))
    monkeypatch.setattr(controller, "align_and_shift_path", lambda _: (actions.append("align") or
                                                                       {"shift_x": 0.08, "shift_y": -0.01}))
    assert controller._correct_scan_clearance(context, target, lambda: actions.append("stop"))
    assert actions == ["stop", "stationary", "align"]
    assert target == {"x": 1.08, "y": 1.99}


def test_reference_tracks_shelf_as_robot_moves_and_rejects_back_panel(monkeypatch):
    controller = ShelfMotionController(None)
    context = RobotContext()
    front = {"normal_x": 1.0, "normal_y": 0.0, "line_distance_m": 0.565}
    controller._remember_shelf_face(context, front, {"x": 1.0, "y": 2.0, "yaw": 0.0})
    context.set("_inventory_alignment_active", True)
    monkeypatch.setattr(controller, "_fresh_map_pose", lambda: {"x": 1.05, "y": 2.15, "yaw": 0.0})
    controller._check_shelf_reference(context, {**front, "line_distance_m": 0.515})
    with pytest.raises(RuntimeError, match="Multiple possible shelf faces"):
        controller._check_shelf_reference(context, {**front, "line_distance_m": 0.665})


def test_reference_accounts_for_robot_rotation(monkeypatch):
    controller = ShelfMotionController(None)
    context = RobotContext()
    front = {"normal_x": 1.0, "normal_y": 0.0, "line_distance_m": 0.565}
    controller._remember_shelf_face(context, front, {"x": 1.0, "y": 2.0, "yaw": 0.0})
    context.set("_inventory_alignment_active", True)
    yaw = 0.1
    monkeypatch.setattr(controller, "_fresh_map_pose", lambda: {"x": 1.0, "y": 2.0, "yaw": yaw})
    rotated = {"normal_x": math.cos(yaw), "normal_y": -math.sin(yaw), "line_distance_m": 0.565}
    controller._check_shelf_reference(context, rotated)
    with pytest.raises(RuntimeError, match="Multiple possible shelf faces"):
        controller._check_shelf_reference(context, {**rotated, "normal_y": 0.5})


def test_shelf_reference_remains_fixed_during_scan():
    controller = ShelfMotionController(None)
    context = RobotContext()
    pose = {"x": 1.0, "y": 2.0, "yaw": 0.0}
    controller._remember_shelf_face(context, {"normal_x": 1.0, "normal_y": 0.0,
                                               "line_distance_m": 0.565}, pose)
    reference = dict(context.get("_inventory_shelf_reference"))
    context.set("_inventory_alignment_active", True)
    controller._remember_shelf_face(context, {"normal_x": 1.0, "normal_y": 0.0,
                                               "line_distance_m": 0.600}, pose)
    assert context.get("_inventory_shelf_reference") == reference


def test_ambiguous_face_stops_sweep_before_realigning(monkeypatch):
    controller = ShelfMotionController(None)
    context = RobotContext()
    context.set("_inventory_alignment_active", True)
    target = {"x": 1.0, "y": 2.0}
    actions = []
    def ambiguous(*_):
        raise RuntimeError("Multiple possible shelf faces")
    monkeypatch.setattr(controller, "_read_shelf_face", ambiguous)
    monkeypatch.setattr(controller, "wait_stopped", lambda _: actions.append("stationary"))
    monkeypatch.setattr(controller, "align_and_shift_path", lambda _: (actions.append("align") or
                                                                       {"shift_x": 0.0, "shift_y": 0.0}))
    assert controller._correct_scan_clearance(context, target, lambda: actions.append("stop"))
    assert actions == ["stop", "stationary", "align"]
